/* ESP32-C3 and ESP32-S3 I2C master. See docs/design/state/esp32-i2c.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_clock_rate.h"

#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	LOW, CTR, TIMEOUT, SLAVE, FIFO_CONF, SDA_HOLD, SDA_SAMPLE, HIGH,
	START_HOLD, START_SETUP, STOP_HOLD, STOP_SETUP, FILTER, CLK_CONF,
	ST_TIMEOUT, MAIN_TIMEOUT, SP_CONF, STRETCH, DATE, KEPT
};

static const struct {
	uint32 offset, mask, reset;
} registers[KEPT] = {
	[LOW] = {0x00, 0x1ff, 0},
	[CTR] = {0x04, 0x73df, 0x20b},
	[TIMEOUT] = {0x0c, 0x3f, 0x10},
	[SLAVE] = {0x10, 0x80007fff, 0},
	[FIFO_CONF] = {0x18, 0x7fff, 0x408b},
	[SDA_HOLD] = {0x30, 0x1ff, 0},
	[SDA_SAMPLE] = {0x34, 0x1ff, 0},
	[HIGH] = {0x38, 0xffff, 0},
	[START_HOLD] = {0x40, 0x1ff, 8},
	[START_SETUP] = {0x44, 0x1ff, 8},
	[STOP_HOLD] = {0x48, 0x1ff, 8},
	[STOP_SETUP] = {0x4c, 0x1ff, 8},
	[FILTER] = {0x50, 0x3ff, 0x300},
	[CLK_CONF] = {0x54, 0x3fffff, 0x200000},
	[ST_TIMEOUT] = {0x78, 0x1f, 0x10},
	[MAIN_TIMEOUT] = {0x7c, 0x1f, 0x10},
	[SP_CONF] = {0x80, 0xfe, 0},
	[STRETCH] = {0x84, 0x37ff, 0},
	[DATE] = {0xf8, UINT32_MAX, 0x20070201}
};

enum {
	SR = 0x08, FIFO_ST = 0x14, DATA = 0x1c, RAW = 0x20, CLR = 0x24, ENA = 0x28,
	STATUS = 0x2c, COMD = 0x58, TX = 0x100, RX = 0x180, RAM = 32, COMMANDS = 8
};

enum { IDLE, RUN, NACK };
enum { WRITE = 1, STOP = 2, READ = 3, END = 4, RSTART = 6 };
#define DONE (1U << 31)
#define CMD_MASK 0x80003fffU
#define INT_MASK 0x3ffffU
#define ACTIVE (1U << 21)
#define NONFIFO (1U << 10)

typedef struct {
	const AthrillDeviceI2cPeripheralOps *ops;
	void *instance;
} Chip;

typedef struct {
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	Chip chips[128];
	uint64 base, size;
	uint32 src[2];
	AthrillClockRate rate;
	AthrillDeviceIrqLine line;
	std_bool has_line;

	uint32 kept[KEPT], cmd[COMMANDS], raw, ena;
	uint8 tx[RAM], rx[RAM], tx_r, rx_r, tx_n, rx_n;
	std_bool resp, busy;
	uint8 state, at, moved;
	uint64 due;
	std_bool held, addr;
	uint8 chip;		/* address plus one, zero for nobody */
	std_bool reading, irq;
} Esp32I2c;

static Chip lookup(const Esp32I2c *i, uint8 address)
{
	return address && address <= 128U ? i->chips[address - 1U] : (Chip){0};
}

static uint32 watermark(const Esp32I2c *i)
{
	uint32 conf = i->kept[FIFO_CONF];

	if (!(conf & 0x4000U)) {
		return 0;
	}
	return (i->rx_n > (conf & 31U)) | ((i->tx_n < ((conf >> 5) & 31U)) << 1);
}

static std_bool interrupt(Esp32I2c *i)
{
	i->raw |= watermark(i);
	std_bool high = (i->raw & i->ena) != 0;

	if (high == i->irq) {
		return FALSE;
	}
	i->irq = high;
	if (i->has_line) {
		(void)i->ops->irq_set(i->target, i->line, high);
	}
	return TRUE;
}

static uint32 operation(const Esp32I2c *i)
{
	return (i->cmd[i->at] >> 11) & 7U;
}

static uint32 length(const Esp32I2c *i)
{
	const uint32 *k = i->kept;
	uint32 op = operation(i);

	if (i->state == NACK || op == STOP) {
		return k[STOP_SETUP] + k[STOP_HOLD] + 2U;
	}
	if (op == RSTART) {
		return k[START_SETUP] + k[START_HOLD] + 2U;
	}
	if (op == READ || op == WRITE) {
		return 9U * (k[LOW] + (k[HIGH] >> 9) + (k[HIGH] & 511U) + 3U);
	}
	return op == END ? k[LOW] + 1U : 1U;
}

/* Keep the fraction through the whole step and round only at its end. */
static uint64 clocks(const Esp32I2c *i)
{
	uint32 conf = i->kept[CLK_CONF];
	uint32 b = (conf >> 14) & 63U;
	uint32 a = b ? (conf >> 8) & 63U : 0;
	uint64 counts = length(i) * (((conf & 255U) + 1U) * (b ? b : 1U) + a);
	uint64 hz = (uint64)i->src[(conf >> 20) & 1U] * (b ? b : 1U);

	if (counts <= UINT64_MAX / i->rate.hz) {
		return athrill_clocks_of_counts_up(i->rate, counts, hz);
	}
	/* Split a large target rate before multiplying. */
	uint64 whole = i->rate.hz / hz;
	uint64 part = athrill_clocks_of_counts_up((AthrillClockRate){i->rate.hz % hz}, counts, hz);

	return whole > (UINT64_MAX - part) / counts ? UINT64_MAX : whole * counts + part;
}

static void schedule(Esp32I2c *i, uint64 start)
{
	i->held = !(i->kept[CLK_CONF] & ACTIVE);
	i->due = 0;
	if (!i->held) {
		uint64 delay = clocks(i);

		i->due = delay > UINT64_MAX - start ? UINT64_MAX : start + delay;
	}
}

static void idle(Esp32I2c *i)
{
	i->state = IDLE;
	i->at = 0;
	i->moved = 0;
	i->due = 0;
	i->held = FALSE;
}

static void tell_stop(Chip old)
{
	if (old.ops) {
		old.ops->stop(old.instance);
	}
}

/* Leave the bus before calling the chip. A listener can start another list. */
static Chip release(Esp32I2c *i, std_bool complete)
{
	Chip old = lookup(i, i->chip);

	idle(i);
	i->chip = 0;
	i->reading = FALSE;
	i->busy = FALSE;
	i->addr = FALSE;
	if (complete) {
		i->raw |= 1U << 7;
	}
	return old;
}

static Chip next(Esp32I2c *i, uint64 s)
{
	i->cmd[i->at] |= DONE;
	i->moved = 0;
	if (i->at == COMMANDS - 1U) {
		return release(i, FALSE);
	}
	i->at++;
	schedule(i, s);
	return (Chip){0};
}

static Chip address(Esp32I2c *i, uint8 data)
{
	uint8 number = (data >> 1) + 1U;
	uint8 before = i->chip;
	Chip old = lookup(i, before);
	Chip c = lookup(i, number);

	i->addr = FALSE;
	i->chip = 0;
	i->reading = FALSE;
	if (old.ops && before != number) {
		tell_stop(old);
	}
	if (!i->held) {
		return (Chip){0};
	}
	std_bool answered = c.ops && c.ops->start(c.instance, data & 1U);

	if (!i->held) {
		return answered ? c : (Chip){0};
	}
	i->resp = !answered;
	if (answered) {
		i->chip = number;
		i->reading = data & 1U;
	}
	return !answered && before == number ? old : (Chip){0};
}

static void transmit(Esp32I2c *i, uint64 s)
{
	std_bool direct = (i->kept[FIFO_CONF] & NONFIFO) != 0;
	uint32 cmd = i->cmd[i->at];

	if (!direct && !i->tx_n) {
		i->raw |= 1U << 6;
		tell_stop(release(i, FALSE));
		return;
	}
	uint8 data = i->tx[i->tx_r];
	Chip write = {0};
	Chip stop = {0};

	i->tx_r = (i->tx_r + 1U) % RAM;
	if (!direct) {
		i->tx_n--;
	}
	i->raw |= 1U << 4;
	i->moved++;
	if (i->addr) {
		stop = address(i, data);
		if (!i->held) {
			tell_stop(stop);
			return;
		}
	} else {
		Chip c = lookup(i, i->chip);

		i->resp = !c.ops || i->reading;
		if (!i->resp) {
			write = c;
		}
	}
	if ((cmd & 0x100U) && i->resp != ((cmd >> 9) & 1U)) {
		i->raw |= 1U << 10;
		i->cmd[i->at] |= DONE;
		if (i->busy) {
			i->state = NACK;
			i->at = 0;
			i->moved = 0;
			schedule(i, s);
		} else {
			stop = release(i, FALSE);
		}
	} else if (i->moved >= (cmd & 255U)) {
		Chip last = next(i, s);

		if (last.ops) {
			stop = last;
		}
	} else {
		schedule(i, s);
	}
	if (write.ops) {
		write.ops->write_byte(write.instance, data);
	}
	tell_stop(stop);
}

static void receive(Esp32I2c *i, uint64 s)
{
	Chip c = lookup(i, i->chip);
	uint8 data = c.ops && i->reading ? c.ops->read_byte(c.instance) : 0xff;

	if (!i->held) {
		return;
	}
	i->raw |= 1U << 4;
	if (i->kept[FIFO_CONF] & NONFIFO) {
		i->rx[i->rx_r] = data;
		i->rx_r = (i->rx_r + 1U) % RAM;
	} else if (i->rx_n < RAM) {
		i->rx[(i->rx_r + i->rx_n) % RAM] = data;
		i->rx_n++;
	} else {
		i->raw |= 1U << 2;
	}
	i->moved++;
	if (i->moved >= (i->cmd[i->at] & 255U)) {
		tell_stop(next(i, s));
	} else {
		schedule(i, s);
	}
}

static void step(Esp32I2c *i, uint64 s)
{
	if (i->state == NACK) {
		tell_stop(release(i, TRUE));
		return;
	}
	switch (operation(i)) {
	case RSTART:
		i->raw |= (1U << 15) | (1U << 9);
		i->busy = TRUE;
		i->addr = TRUE;
		tell_stop(next(i, s));
		break;
	case WRITE:
		transmit(i, s);
		break;
	case READ:
		receive(i, s);
		break;
	case STOP:
		i->cmd[i->at] |= DONE;
		tell_stop(release(i, TRUE));
		break;
	case END:
		i->raw |= 1U << 3;
		i->cmd[i->at] |= DONE;
		idle(i);
		break;
	default:
		tell_stop(release(i, FALSE));
		break;
	}
}

static std_bool advance(Esp32I2c *i, uint64 now)
{
	while (i->due && i->due <= now) {
		uint64 s = i->due;

		/* A callback must never run this step a second time. */
		i->due = 0;
		i->held = TRUE;
		step(i, s);
	}
	return interrupt(i);
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Esp32I2c *i = instance;

	advance(i, now);
	result->next_event_interval = i->due ? i->due - now : ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	return 0;
}

static uint32 kept_index(uint64 offset)
{
	for (uint32 k = 0; k < KEPT; k++) {
		if (registers[k].offset == offset) {
			return k;
		}
	}
	return KEPT;
}

static std_bool valid(const Esp32I2c *i, uint64 address, uint32 size)
{
	return size == 4U && !(address & 3U) && address >= i->base && address - i->base <= i->size - 4U;
}

static uint32 read_data(Esp32I2c *i)
{
	uint8 value = 0;

	if (i->kept[FIFO_CONF] & NONFIFO) {
		return 0;
	}
	if (i->rx_n) {
		value = i->rx[i->rx_r];
		i->rx_r = (i->rx_r + 1U) % RAM;
		i->rx_n--;
	} else {
		i->raw |= 1U << 12;
	}
	interrupt(i);
	return value;
}

static uint32 read_word(Esp32I2c *i, uint64 offset)
{
	uint32 k = kept_index(offset);

	if (k != KEPT) {
		return i->kept[k];
	}
	if (offset >= COMD && offset < COMD + 4U * COMMANDS) {
		return i->cmd[(offset - COMD) / 4U];
	}
	if (offset >= TX && offset < RX) {
		return i->tx[(offset - TX) / 4U];
	}
	if (offset >= RX && offset < RX + 4U * RAM) {
		return i->rx[(offset - RX) / 4U];
	}
	switch (offset) {
	case SR:
		return i->resp | (i->busy << 4) | (i->rx_n << 8) | 0xc000U | (i->tx_n << 18);
	case FIFO_ST:
		return i->rx_r | (((i->rx_r + i->rx_n) % RAM) << 5) |
			(i->tx_r << 10) | (((i->tx_r + i->tx_n) % RAM) << 15);
	case DATA:
		return read_data(i);
	case RAW:
		return i->raw;
	case ENA:
		return i->ena;
	case STATUS:
		return i->raw & i->ena;
	default:
		return 0;
	}
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Esp32I2c *i = instance;

	if (!valid(i, address, size)) {
		return -1;
	}
	*value = read_word(i, address - i->base);
	return 0;
}

static void control(Esp32I2c *i, uint32 value, uint64 now)
{
	static atomic_flag warned = ATOMIC_FLAG_INIT;
	Chip stop = {0};

	if (value & 0x400U) {
		stop = release(i, FALSE);
	}
	if (value & 0x20U) {
		if (!(value & 0x10U)) {
			if (!atomic_flag_test_and_set(&warned)) {
				fprintf(stderr, "esp32-i2c: no slave mode support\n");
			}
		} else if (i->state == IDLE) {
			i->state = RUN;
			schedule(i, now);
		}
	}
	tell_stop(stop);
}

static void write_word(Esp32I2c *i, uint64 offset, uint32 value, uint64 now)
{
	uint32 k = kept_index(offset);

	if (k != KEPT) {
		i->kept[k] = value & registers[k].mask;
		if (k == CTR) {
			control(i, value, now);
		} else if (k == FIFO_CONF) {
			if (value & 0x1000U) {
				i->rx_r = 0;
				i->rx_n = 0;
			}
			if (value & 0x2000U) {
				i->tx_r = 0;
				i->tx_n = 0;
			}
		} else if (k == CLK_CONF && i->held && (value & ACTIVE)) {
			schedule(i, now);
		}
	} else if (offset == DATA && !(i->kept[FIFO_CONF] & NONFIFO)) {
		if (i->tx_n < RAM) {
			i->tx[(i->tx_r + i->tx_n) % RAM] = (uint8)value;
			i->tx_n++;
		} else {
			i->raw |= 1U << 11;
		}
	} else if (offset >= TX && offset < RX) {
		i->tx[(offset - TX) / 4U] = (uint8)value;
	} else if (offset >= COMD && offset < COMD + 4U * COMMANDS) {
		i->cmd[(offset - COMD) / 4U] = value & CMD_MASK;
	} else if (offset == ENA) {
		i->ena = value & INT_MASK;
	} else if (offset == CLR) {
		i->raw &= ~value;
	}
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Esp32I2c *i = instance;

	if (!valid(i, address, size)) {
		return -1;
	}
	uint64 now = i->ops->time_now(i->target);
	uint64 before = i->due;
	std_bool changed = advance(i, now);

	write_word(i, address - i->base, (uint32)value, now);
	if (interrupt(i) || changed) {
		i->ops->end_batch(i->target);
	}
	if (i->due != before) {
		i->resources->request_tick(i->context);
	}
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_mmio, write_mmio
};

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceNodeOps *ops = node->ops;
	const char *clocks_name = "athrill,clock-frequencies";
	const void *data;
	uint32 length, src[2];
	uint64 base, size;

	if (!args->target_ops || !args->target_ops->time_now || !args->target_ops->time_frequency_hz ||
	    !args->target_ops->end_batch || !ops->get_reg || !ops->get_property || !ops->get_u32 ||
	    ops->get_reg(node->context, 0, &base, &size) != 0 || size < 0x200U || (base & 3U) ||
	    ops->get_property(node->context, clocks_name, &data, &length) != 0 || length != 8U) {
		return -1;
	}
	for (uint32 n = 0; n < 2; n++) {
		if (ops->get_u32(node->context, clocks_name, n, &src[n]) != 0 || !src[n]) {
			return -1;
		}
	}
	uint64 hz = args->target_ops->time_frequency_hz(args->target);
	std_bool has_line = ops->get_property(node->context, "interrupts", &data, &length) == 0;

	if (!hz || (has_line && !args->target_ops->irq_set)) {
		return -1;
	}
	Esp32I2c *i = calloc(1, sizeof(*i));

	if (!i) {
		return -1;
	}
	i->ops = args->target_ops;
	i->target = args->target;
	i->base = base;
	i->size = size;
	i->src[0] = src[0];
	i->src[1] = src[1];
	i->rate.hz = hz;
	i->has_line = has_line;
	*instance = i;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Esp32I2c *i = instance;
	const AthrillDeviceResourceOps *ops = args->resources;
	AthrillDeviceIrqLine extra;

	if (!ops->get_i2c_peripheral || !ops->request_tick ||
	    (i->has_line && (!ops->get_interrupt || ops->get_interrupt(args->context, NULL, 0, &i->line) != 0 ||
	     ops->get_interrupt(args->context, NULL, 1, &extra) == 0))) {
		return -1;
	}
	i->resources = ops;
	i->context = args->context;
	for (uint32 n = 0; n < 128; n++) {
		Chip c = {0};

		if (ops->get_i2c_peripheral(i->context, n, &c.ops, &c.instance) == 0 &&
		    c.ops && c.ops->start && c.ops->write_byte && c.ops->read_byte && c.ops->stop) {
			i->chips[n] = c;
		}
	}
	return 0;
}

static sint32 reset(void *instance)
{
	Esp32I2c *i = instance;

	for (uint32 k = 0; k < KEPT; k++) {
		i->kept[k] = registers[k].reset;
	}
	memset(i->cmd, 0, sizeof(i->cmd));
	memset(i->tx, 0, sizeof(i->tx));
	memset(i->rx, 0, sizeof(i->rx));
	i->tx_r = 0;
	i->rx_r = 0;
	i->tx_n = 0;
	i->rx_n = 0;
	i->raw = 2;
	i->ena = 0;
	i->resp = FALSE;
	tell_stop(release(i, FALSE));
	interrupt(i);
	return 0;
}

static void validate(const Esp32I2c *i, const AthrillStateIo *io)
{
	if ((i->raw & watermark(i)) != watermark(i)) {
		io->refuse(io->context, "missing I2C watermark");
	}
	if (i->irq != ((i->raw & i->ena) != 0)) {
		io->refuse(io->context, "I2C interrupt disagrees with status");
	}
	if (i->state == IDLE ? i->due || i->held || i->at || i->moved : i->held == (i->due != 0)) {
		io->refuse(io->context, "inconsistent I2C deadline");
	}
	if ((!i->busy && (i->state == NACK || i->addr || i->chip)) || (!i->chip && i->reading)) {
		io->refuse(io->context, "inconsistent I2C bus");
	}
	if (i->state != RUN && i->moved) {
		io->refuse(io->context, "I2C bytes outside a command");
	}
	if (i->chip && !lookup(i, i->chip).ops) {
		io->refuse(io->context, "missing I2C chip");
	}
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Esp32I2c *i = instance;
	Esp32I2c saved = *i;

	for (uint32 k = 0; k < KEPT; k++) {
		saved.kept[k] = ATHRILL_STATE_U32(io, i, kept[k], registers[k].mask);
		if (saved.kept[k] & ~registers[k].mask) {
			io->refuse(io->context, "reserved I2C register bits");
		}
	}
	for (uint32 n = 0; n < COMMANDS; n++) {
		saved.cmd[n] = ATHRILL_STATE_U32(io, i, cmd[n], CMD_MASK);
		if (saved.cmd[n] & ~CMD_MASK) {
			io->refuse(io->context, "reserved I2C command bits");
		}
	}
	saved.raw = ATHRILL_STATE_U32(io, i, raw, INT_MASK);
	saved.ena = ATHRILL_STATE_U32(io, i, ena, INT_MASK);
	for (uint32 n = 0; n < RAM; n++) {
		ATHRILL_STATE_U8(io, i, tx[n], UINT8_MAX);
		ATHRILL_STATE_U8(io, i, rx[n], UINT8_MAX);
	}
	saved.tx_r = ATHRILL_STATE_U8(io, i, tx_r, RAM - 1U);
	saved.rx_r = ATHRILL_STATE_U8(io, i, rx_r, RAM - 1U);
	saved.tx_n = ATHRILL_STATE_U8(io, i, tx_n, RAM);
	saved.rx_n = ATHRILL_STATE_U8(io, i, rx_n, RAM);
	saved.resp = ATHRILL_STATE_BOOL(io, i, resp);
	saved.busy = ATHRILL_STATE_BOOL(io, i, busy);
	saved.state = ATHRILL_STATE_U8(io, i, state, NACK);
	saved.at = ATHRILL_STATE_U8(io, i, at, COMMANDS - 1U);
	saved.moved = ATHRILL_STATE_U8(io, i, moved, UINT8_MAX);
	saved.due = ATHRILL_STATE_U64(io, i, due);
	saved.held = ATHRILL_STATE_BOOL(io, i, held);
	saved.addr = ATHRILL_STATE_BOOL(io, i, addr);
	saved.chip = ATHRILL_STATE_U8(io, i, chip, 128);
	saved.reading = ATHRILL_STATE_BOOL(io, i, reading);
	saved.irq = ATHRILL_STATE_BOOL(io, i, irq);
	validate(&saved, io);
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "espressif,esp32c3-i2c", 1, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_esp32_i2c_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32-i2c", "1", NULL,
	create, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state
};
