/* The UARTs of the ESP32-C3 and ESP32-S3. See docs/design/state/esp32c3-uart.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stddef.h>
#include <stdlib.h>

#define TX_DEPTH 1024U
#define RX_DEPTH 512U
#define FIFO_BLOCK 128U
#define IRQ_MASK 0xfffffU
#define CORE_ENABLE (1U << 22)
#define CORE_RESET (1U << 23)
#define TX_ENABLE (1U << 24)
#define RX_ENABLE (1U << 25)
#define TX_RESET (1U << 26)
#define RX_RESET (1U << 27)

enum {
	CLKDIV, RX_FILT, CONF0, CONF1, FLOW_CONF, SLEEP_CONF, SWFC_CONF0, SWFC_CONF1,
	TXBRK_CONF, IDLE_CONF, RS485_CONF, AT_CMD_PRECNT, AT_CMD_POSTCNT, AT_CMD_GAPTOUT,
	AT_CMD_CHAR, MEM_CONF, CLK_CONF, DATE, ID, REGISTER_COUNT
};

typedef struct {
	uint32 offset, writable, reset;
} Register;

/* Table K */
static const Register esp32c3_registers[REGISTER_COUNT] = {
	[CLKDIV]         = {0x14, 0x00f00fff, 0x2b6},
	[RX_FILT]        = {0x18, 0x000001ff, 0x8},
	[CONF0]          = {0x20, 0x1fffffff, 0x1000001c},
	[CONF1]          = {0x24, 0x003fffff, 0xc060},
	[FLOW_CONF]      = {0x34, 0x0000003f, 0},
	[SLEEP_CONF]     = {0x38, 0x000003ff, 0xf0},
	[SWFC_CONF0]     = {0x3c, 0x0001ffff, 0x26e0},
	[SWFC_CONF1]     = {0x40, 0x0001ffff, 0x2200},
	[TXBRK_CONF]     = {0x44, 0x000000ff, 0xa},
	[IDLE_CONF]      = {0x48, 0x000fffff, 0x40100},
	[RS485_CONF]     = {0x4c, 0x000003ff, 0},
	[AT_CMD_PRECNT]  = {0x50, 0x0000ffff, 0x901},
	[AT_CMD_POSTCNT] = {0x54, 0x0000ffff, 0x901},
	[AT_CMD_GAPTOUT] = {0x58, 0x0000ffff, 0xb},
	[AT_CMD_CHAR]    = {0x5c, 0x0000ffff, 0x32b},
	[MEM_CONF]       = {0x60, 0x0ffffffe, 0xa0012},
	[CLK_CONF]       = {0x78, 0x0fffffff, 0x3701000},
	[DATE]           = {0x7c, UINT32_MAX, 0x2008270},
	[ID]             = {0x80, 0x7fffffff, 0x40000500}
};

static const Register esp32s3_registers[REGISTER_COUNT] = {
	[CLKDIV]         = {0x14, 0x00f00fff, 0x2b6},
	[RX_FILT]        = {0x18, 0x000001ff, 0x8},
	[CONF0]          = {0x20, 0x1fffffff, 0x1000001c},
	[CONF1]          = {0x24, 0x00ffffff, 0x18060},
	[FLOW_CONF]      = {0x34, 0x0000003f, 0},
	[SLEEP_CONF]     = {0x38, 0x000003ff, 0xf0},
	[SWFC_CONF0]     = {0x3c, 0x0003ffff, 0x4ce0},
	[SWFC_CONF1]     = {0x40, 0x0003ffff, 0x4400},
	[TXBRK_CONF]     = {0x44, 0x000000ff, 0xa},
	[IDLE_CONF]      = {0x48, 0x000fffff, 0x40100},
	[RS485_CONF]     = {0x4c, 0x000003ff, 0},
	[AT_CMD_PRECNT]  = {0x50, 0x0000ffff, 0x901},
	[AT_CMD_POSTCNT] = {0x54, 0x0000ffff, 0x901},
	[AT_CMD_GAPTOUT] = {0x58, 0x0000ffff, 0xb},
	[AT_CMD_CHAR]    = {0x5c, 0x0000ffff, 0x32b},
	[MEM_CONF]       = {0x60, 0x1ffffffe, 0x140012},
	[CLK_CONF]       = {0x78, 0x0fffffff, 0x3701000},
	[DATE]           = {0x7c, UINT32_MAX, 0x2008270},
	[ID]             = {0x80, 0x7fffffff, 0x40000500}
};

typedef struct {
	const Register *registers;
	uint32 tx_most, rx_most;	/* the largest limits that a node may give */
	uint32 threshold_bits;		/* CONF1: the receiver's threshold, then the transmitter's */
	uint32 timeout_enable;		/* CONF1 */
	uint32 timeout_shift;		/* MEM_CONF */
	uint32 mem_rx_status;
	std_bool writes_only;		/* only a write and a reset end the batch */
} Chip;

static const Chip esp32c3 = {esp32c3_registers, 512U, 256U, 9U, 1U << 21, 16U, 0x80100U, FALSE};
static const Chip esp32s3 = {esp32s3_registers, 1024U, 512U, 10U, 1U << 23, 17U, 0x100200U, TRUE};

typedef struct {
	const Chip *chip;
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	void (*stable_read)(void *target);	/* NULL: the target does not ask */
	uint64 base;
	uint32 frequencies[3];
	uint32 tx_most, rx_most;
	std_bool has_channel, has_line;
	std_bool (*console_read)(void *target, uint32 channel, uint64 since, uint8 *data);
	uint32 channel;
	AthrillDeviceIrqLine line;

	uint32 ena, raw, reg[REGISTER_COUNT];
	uint32 tx_head, tx_count, rx_head, rx_count;
	uint8 tx[TX_DEPTH], rx[RX_DEPTH];
	std_bool busy, quiet, irq;
	uint8 out;
	uint64 tx_end, quiet_at;
	uint64 since, next_in;
} Uart;

static uint32 source(const Uart *u)
{
	uint32 select = (u->reg[CLK_CONF] >> 20) & 3U;

	return select ? u->frequencies[select - 1U] : 0U;
}

static std_bool sends(const Uart *u)
{
	uint32 clock = u->reg[CLK_CONF];

	return source(u) && (clock & (CORE_ENABLE | TX_ENABLE | CORE_RESET | TX_RESET)) == (CORE_ENABLE | TX_ENABLE);
}

static std_bool receives(const Uart *u)
{
	uint32 clock = u->reg[CLK_CONF];

	return source(u) && (clock & (CORE_ENABLE | RX_ENABLE | CORE_RESET | RX_RESET)) == (CORE_ENABLE | RX_ENABLE);
}

static std_bool listening(const Uart *u)
{
	return receives(u) && !(u->reg[CONF0] & (1U << 17));
}

static std_bool rx_full(const Uart *u)
{
	uint32 room = FIFO_BLOCK * ((u->reg[MEM_CONF] >> 1) & 7U);

	return u->rx_count >= room || u->rx_count >= u->rx_most;
}

static std_bool can_fetch(const Uart *u)
{
	return u->console_read && listening(u) && !rx_full(u);
}

static uint64 clocks(const Uart *u, uint32 half_bits)
{
	uint32 clock = u->reg[CLK_CONF];
	uint32 divider = u->reg[CLKDIV];
	uint32 d = (divider & 0xfffU) * 16U + (divider >> 20);
	uint32 n = (clock >> 12) & 0xffU;
	uint32 a = (clock >> 6) & 63U;
	uint32 b = clock & 63U;
	uint64 rate = u->ops->time_frequency_hz(u->target);
	uint64 hz = source(u);

	if (!a) {
		a = 1U;
		b = 0U;
	}
	/* Split before multiplying by rate. Even for 1023 bits the whole
	 * part is below 2^31 and the remainder is below 32 * 63. */
	uint64 units = (uint64)half_bits * (d ? d : 1U) * (a * (n + 1U) + b);
	uint32 scale = 32U * a;
	uint64 fraction = (units % scale) * rate;
	uint64 cycles = (units / scale) * rate + fraction / scale;
	uint64 result = cycles / hz + (cycles % hz || fraction % scale);

	return result ? result : 1U;
}

static uint64 character(const Uart *u)
{
	static const uint32 stop[] = {2, 2, 3, 4};
	uint32 format = u->reg[CONF0];
	uint32 bits = 6U + ((format >> 2) & 3U) + ((format >> 1) & 1U);

	return clocks(u, 2U * bits + stop[(format >> 4) & 3U]);
}

static uint64 deadline(uint64 now, uint64 delay)
{
	return delay > UINT64_MAX - now ? UINT64_MAX : now + delay;
}

static void tell(Uart *u)
{
	std_bool level = (u->raw & u->ena) != 0U;

	if (level != u->irq) {
		u->irq = level;
		if (u->has_line) {
			(void)u->ops->irq_set(u->target, u->line, level);
		}
	}
	if (!u->chip->writes_only) {
		u->ops->end_batch(u->target);
	}
}

static void update(Uart *u)
{
	uint32 bits = u->chip->threshold_bits;
	uint32 most = (1U << bits) - 1U;

	if (u->rx_count > (u->reg[CONF1] & most)) {
		u->raw |= 1U;
	}
	if (u->tx_count < ((u->reg[CONF1] >> bits) & most)) {
		u->raw |= 2U;
	}
	tell(u);
}

static void begin(Uart *u, uint64 now)
{
	if (sends(u) && !u->busy && u->tx_count) {
		u->out = u->tx[u->tx_head];
		u->tx_head = (u->tx_head + 1U) % TX_DEPTH;
		u->tx_count--;
		u->busy = TRUE;
		u->tx_end = deadline(now, character(u));
	}
}

static void enqueue(Uart *u, uint8 data, uint64 now)
{
	uint32 timeout = (u->reg[MEM_CONF] >> u->chip->timeout_shift) & 0x3ffU;

	u->rx[(u->rx_head + u->rx_count) % RX_DEPTH] = data;
	u->rx_count++;
	u->quiet = TRUE;
	u->quiet_at = deadline(now, clocks(u, 2U * timeout));
}

static sint32 receive(void *instance, uint8 data)
{
	Uart *u = instance;

	if (!listening(u)) {
		return -1;
	}
	if (rx_full(u)) {
		u->raw |= 1U << 4;
		update(u);
		return -1;
	}
	enqueue(u, data, u->ops->time_now(u->target));
	u->resources->request_tick(u->context);
	update(u);
	return 0;
}

static std_bool valid(const Uart *u, uint64 address, uint32 size)
{
	uint64 offset = address - u->base;

	return size == 4U && offset <= 0x80U && !(offset & 3U);
}

static uint32 read_register(Uart *u, uint32 offset)
{
	switch (offset) {
	case 0x00: {
		uint8 data = 0;

		if (u->rx_count) {
			std_bool full = rx_full(u);

			data = u->rx[u->rx_head];
			u->rx_head = (u->rx_head + 1U) % RX_DEPTH;
			u->rx_count--;
			if (full && can_fetch(u)) {
				u->resources->request_tick(u->context);
				if (u->chip->writes_only) {
					u->ops->end_batch(u->target);
				}
			}
		}
		if (!u->rx_count) {
			u->quiet = FALSE;
		}
		update(u);
		return data;
	}
	case 0x04:
		return u->raw;
	case 0x08:
		return u->raw & u->ena;
	case 0x0c:
		return u->ena;
	case 0x1c:
		return 0xe000c000U | (u->tx_count << 16) | u->rx_count;
	case 0x28:
	case 0x2c:
	case 0x70:
	case 0x74:
		return 0xfffU;
	case 0x68:
		return u->chip->mem_rx_status;
	case 0x6c:
		return u->busy ? 0x10U : 0U;
	default:
		for (uint32 i = 0; i < REGISTER_COUNT; i++) {
			if (u->chip->registers[i].offset == offset) {
				return u->reg[i];
			}
		}
		return 0U;
	}
}

/* RAW, STATUS, the FIFOs' counts and the transmitter's state. Only a write, or an event that tick() has
 * reported, changes them. */
static std_bool is_state(uint32 offset)
{
	return offset == 0x04U || offset == 0x08U || offset == 0x1cU || offset == 0x6cU;
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Uart *u = instance;

	if (!value || !valid(u, address, size)) {
		return -1;
	}
	uint32 offset = (uint32)(address - u->base);
	*value = read_register(u, offset);
	if (u->stable_read && is_state(offset)) {
		u->stable_read(u->target);
	}
	return 0;
}

static void write_register(Uart *u, uint32 offset, uint32 value)
{
	switch (offset) {
	case 0x00: {
		uint32 room = FIFO_BLOCK * ((u->reg[MEM_CONF] >> 4) & 7U);

		if (u->tx_count < room && u->tx_count < u->tx_most && !(u->reg[CONF0] & (1U << 18))) {
			u->tx[(u->tx_head + u->tx_count) % TX_DEPTH] = (uint8)value;
			u->tx_count++;
		}
		break;
	}
	case 0x04:
	case 0x10:
		u->raw &= ~value;
		break;
	case 0x0c:
		u->ena = value & IRQ_MASK;
		break;
	default:
		for (uint32 i = 0; i < REGISTER_COUNT; i++) {
			if (u->chip->registers[i].offset == offset) {
				u->reg[i] = value & u->chip->registers[i].writable;
				break;
			}
		}
	}
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Uart *u = instance;

	if (!valid(u, address, size)) {
		return -1;
	}
	uint32 offset = (uint32)(address - u->base);
	std_bool running = sends(u);
	std_bool was_listening = u->console_read && listening(u);
	std_bool had_room = was_listening && !rx_full(u);
	write_register(u, offset, (uint32)value);
	if (offset == u->chip->registers[CONF0].offset) {
		if (u->reg[CONF0] & (1U << 18)) {
			u->tx_count = 0U;
		}
		if (u->reg[CONF0] & (1U << 17)) {
			u->rx_count = 0U;
			u->quiet = FALSE;
		}
	}
	if (offset == u->chip->registers[CLK_CONF].offset && (u->reg[CLK_CONF] & (CORE_RESET | TX_RESET))) {
		u->busy = FALSE;
	}
	if (offset == 0U || offset == u->chip->registers[CLK_CONF].offset) {
		uint64 now = u->ops->time_now(u->target);
		std_bool scheduled = running && u->busy;

		if (!running && sends(u) && u->busy) {
			u->tx_end = deadline(now, character(u));
		}
		begin(u, now);
		if (!scheduled && u->busy && sends(u)) {
			u->resources->request_tick(u->context);
		}
	}
	if (u->console_read && !was_listening && listening(u)) {
		u->since = u->ops->time_now(u->target);
		u->next_in = u->since;
		u->resources->request_tick(u->context);
	} else if (was_listening && !had_room && can_fetch(u)) {
		u->resources->request_tick(u->context);
	}
	update(u);
	if (u->chip->writes_only) {
		u->ops->end_batch(u->target);
	}
	return 0;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Uart *u = instance;
	uint8 data;

	if (u->busy && sends(u) && now >= u->tx_end) {
		if (u->has_channel) {
			(void)u->ops->console_write(u->target, u->channel, u->out);
		}
		u->busy = FALSE;
		if (!u->tx_count) {
			u->raw |= 1U << 14;
		}
		begin(u, now);
		update(u);
	}
	if (u->quiet && now >= u->quiet_at) {
		u->quiet = FALSE;
		if (u->reg[CONF1] & u->chip->timeout_enable) {
			u->raw |= 1U << 8;
		}
		update(u);
	}
	if (can_fetch(u) && now >= u->next_in && u->console_read(u->target, u->channel, u->since, &data)) {
		enqueue(u, data, now);
		u->next_in = deadline(now, character(u));
		update(u);
	}
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	if (u->busy && sends(u)) {
		result->next_event_interval = u->tx_end - now;
	}
	if (u->quiet && u->quiet_at - now < result->next_event_interval) {
		result->next_event_interval = u->quiet_at - now;
	}
	if (can_fetch(u) && u->next_in > now && u->next_in - now < result->next_event_interval) {
		result->next_event_interval = u->next_in - now;
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, const Chip *chip, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const char *clocks_name = "athrill,clock-frequencies";
	const char *limits_name = "athrill,fifo-limits";
	const char *channel_name = "athrill,console-channel";
	const void *data;
	uint32 length;
	uint64 size;
	Uart *u = calloc(1U, sizeof(*u));

	if (!u) {
		return -1;
	}
	u->chip = chip;
	u->ops = args->target_ops;
	if (u->ops->abi_minor >= 35 &&
	    u->ops->struct_size >= offsetof(AthrillDeviceTargetOps, stable_read) + sizeof(u->ops->stable_read)) {
		u->stable_read = u->ops->stable_read;
	}
	u->target = args->target;
	if (node->ops->get_reg(node->context, 0U, &u->base, &size) != 0 || size < 0x84U ||
	    node->ops->get_property(node->context, clocks_name, &data, &length) != 0 || length != 12U) {
		free(u);
		return -1;
	}
	for (uint32 i = 0; i < 3U; i++) {
		if (node->ops->get_u32(node->context, clocks_name, i, &u->frequencies[i]) != 0 || !u->frequencies[i]) {
			free(u);
			return -1;
		}
	}
	if (node->ops->get_property(node->context, limits_name, &data, &length) != 0 || length != 8U ||
	    node->ops->get_u32(node->context, limits_name, 0U, &u->tx_most) != 0 ||
	    node->ops->get_u32(node->context, limits_name, 1U, &u->rx_most) != 0 ||
	    !u->tx_most || u->tx_most > chip->tx_most || u->tx_most % FIFO_BLOCK ||
	    !u->rx_most || u->rx_most > chip->rx_most || u->rx_most % FIFO_BLOCK) {
		free(u);
		return -1;
	}
	u->has_channel = node->ops->get_property(node->context, channel_name, &data, &length) == 0;
	if (u->has_channel && (length != 4U || node->ops->get_u32(node->context, channel_name, 0U, &u->channel) != 0)) {
		free(u);
		return -1;
	}
	if (u->has_channel && u->ops->abi_minor >= 25U &&
	    u->ops->struct_size >= offsetof(AthrillDeviceTargetOps, console_read) + sizeof(u->console_read)) {
		u->console_read = u->ops->console_read;
	}
	u->has_line = node->ops->get_property(node->context, "interrupts", &data, &length) == 0;
	*instance = u;
	return 0;
}

static sint32 create_esp32c3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, &esp32c3, instance);
}

static sint32 create_esp32s3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, &esp32s3, instance);
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Uart *u = instance;

	u->resources = args->resources;
	u->context = args->context;
	if (u->has_line && u->resources->get_interrupt(u->context, NULL, 0U, &u->line) != 0) {
		return -1;
	}
	if (u->has_channel) {
		return u->resources->console_listen(u->context, u->channel, receive, u);
	}
	return 0;
}

static sint32 reset(void *instance)
{
	Uart *u = instance;

	u->ena = 0U;
	u->raw = 2U;
	for (uint32 i = 0; i < REGISTER_COUNT; i++) {
		u->reg[i] = u->chip->registers[i].reset;
	}
	u->tx_count = 0U;
	u->rx_count = 0U;
	u->busy = FALSE;
	u->quiet = FALSE;
	u->since = u->console_read ? u->ops->time_now(u->target) : 0U;
	u->next_in = u->since;
	tell(u);
	if (u->chip->writes_only) {
		u->ops->end_batch(u->target);
	}
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceMmioOps),
	read_mmio, write_mmio
};

static void uart_fields(void *instance, const AthrillStateIo *io)
{
	Uart *u = instance;

	ATHRILL_STATE_U32(io, u, ena, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, raw, UINT32_MAX);
	for (uint32 i = 0; i < REGISTER_COUNT; i++) {
		ATHRILL_STATE_U32(io, u, reg[i], UINT32_MAX);
	}
	uint32 tx_count = ATHRILL_STATE_U32(io, u, tx_count, u->tx_most);
	uint32 rx_count = ATHRILL_STATE_U32(io, u, rx_count, u->rx_most);
	if (io->mode == ATHRILL_STATE_LOAD) {
		u->tx_head = 0U;
		u->rx_head = 0U;
	}
	for (uint32 i = 0; i < tx_count; i++) {
		ATHRILL_STATE_U8(io, u, tx[(u->tx_head + i) % TX_DEPTH], UINT8_MAX);
	}
	for (uint32 i = 0; i < rx_count; i++) {
		ATHRILL_STATE_U8(io, u, rx[(u->rx_head + i) % RX_DEPTH], UINT8_MAX);
	}
	ATHRILL_STATE_BOOL(io, u, busy);
	ATHRILL_STATE_U8(io, u, out, UINT8_MAX);
	ATHRILL_STATE_U64(io, u, tx_end);
	ATHRILL_STATE_BOOL(io, u, quiet);
	ATHRILL_STATE_U64(io, u, quiet_at);
	ATHRILL_STATE_BOOL(io, u, irq);
	ATHRILL_STATE_U64(io, u, since);
	ATHRILL_STATE_U64(io, u, next_in);
}

static const AthrillDeviceStateOps esp32c3_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "espressif,esp32c3-uart", 2, NULL, uart_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_esp32c3_uart_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32c3-uart", "1", NULL,
	create_esp32c3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &esp32c3_state
};

static const AthrillDeviceStateOps esp32s3_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "espressif,esp32s3-uart", 1, NULL, uart_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_esp32s3_uart_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32s3-uart", "1", NULL,
	create_esp32s3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &esp32s3_state
};
