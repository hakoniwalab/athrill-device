/* docs/design/state/esp32c3-uart.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 *
 * esp32s3_uart.c includes this file for the ESP32-S3, with ESP32S3 defined.
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { READ, WRITE, INPUT, TICK, RESET };
enum { FIFO = 0, RAW = 4, ST = 8, ENA = 12, CLR = 16, DIV = 20, STATUS = 28,
	CONF0 = 32, CONF1 = 36, MEM = 96, FSM = 108, CLOCK = 120, ID = 128 };
enum { PORT, PLAIN, EXTREME, OTHER, TYPED, CONFIG_COUNT };
#define BASE 0x60000000U
#define APB 0x3500000U
#define XTAL 0x3700000U
#define DONE 0x4000U
#define TIMEOUT 0x100U

static const uint32 hz[CONFIG_COUNT][3] = {
	{80000000, 17500000, 40000000},
	{80000000, 17500000, 40000000},
	{1, 1000000000, 999999937},
	{80000000, 17500000, 40000000},
	{80000000, 17500000, 40000000}
};
#ifdef ESP32S3
enum { TX_MOST = 1024, RX_MOST = 512, OTHER_TX = 768, OTHER_RX = 256 };	/* the other one is UART2 */
enum { THRESHOLD_BITS = 10, TIMEOUT_BIT = 23, TIMEOUT_SHIFT = 17 };
#define MODEL athrill_device_esp32s3_uart_model
#define CONF1_RESET 0x18060
#define SWFC0_RESET 0x4ce0
#define SWFC1_RESET 0x4400
#define SWFC_MASK 0x3ffff
#define MEM_MASK 0x1ffffffe
#define MEM_RX_VALUE 0x100200
/* What a read, a tick or a character tells beside the rest: nothing. See I02. */
#define ENDS ""
#define AND_ENDS ""
#else
enum { TX_MOST = 512, RX_MOST = 256, OTHER_TX = 384, OTHER_RX = 128 };
enum { THRESHOLD_BITS = 9, TIMEOUT_BIT = 21, TIMEOUT_SHIFT = 16 };
#define MODEL athrill_device_esp32c3_uart_model
#define CONF1_RESET 0xc060
#define SWFC0_RESET 0x26e0
#define SWFC1_RESET 0x2200
#define SWFC_MASK 0x1ffff
#define MEM_MASK 0xffffffe
#define MEM_RX_VALUE 0x80100
#define ENDS "e0"
#define AND_ENDS " e0"
#endif
/* What the size fields of MEM_CONF can ask for at most */
#define ROOM(most) ((most) < 7 * 128 ? (most) : 7 * 128)
#define CONF1_MASK (2U * (1U << TIMEOUT_BIT) - 1U)
#define TIMEOUT_ON (1U << TIMEOUT_BIT)
#define MEMORY(timeout, sizes) ((uint32)(timeout) << TIMEOUT_SHIFT | (sizes))

static const uint32 fifo_limits[CONFIG_COUNT][2] = {
	{TX_MOST, RX_MOST}, {TX_MOST, RX_MOST}, {TX_MOST, RX_MOST}, {OTHER_TX, OTHER_RX}, {TX_MOST, RX_MOST}
};
static const uint64 rates[] = {160000000, 160000000, 1000000000, 160000000, 160000000};
static const AthrillDeviceModelOps *const model = &MODEL;

typedef struct {
	void *uart;
	uint64 clock;
	unsigned config;
	sint32 (*input)(void *, uint8);
	const PartEvent *tick;
} World;

/* A tick can present a stamped byte from the target. The target supplies
 * the same input to both instances, including after a restore. */
static std_bool console_read(void *context, uint32 channel, uint64 since, uint8 *data)
{
	World *w = context;

	part_touch();
	if (channel != 2U || !w->tick) {
		part_fail("wrong console read");
	}
	if (!w->tick->b || w->tick->a < since) {
		return FALSE;
	}
	*data = (uint8)w->tick->b;
	return TRUE;
}

static uint64 now(void *context)
{
	part_touch();
	return ((World *)context)->clock;
}

static uint64 rate(void *context)
{
	part_touch();
	return rates[((World *)context)->config];
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	part_output(line.value == 7U ? 'i' : 'x', level);
	return 0;
}

static sint32 send_byte(void *context, uint32 channel, uint8 value)
{
	(void)context;
	part_output(channel == 2U ? 'c' : 'x', value);
	return 0;
}

static void end_batch(void *context)
{
	(void)context;
	part_output('e', 0);
}

static void stable_read(void *context)
{
	(void)context;
	part_output('e', 1);
}

static void wake(void *context)
{
	(void)context;
	part_wake();
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = BASE;
	*size = 0x84;
	return index ? -1 : 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	World *w = context;

	if (!strcmp(name, "athrill,clock-frequencies")) {
		*data = hz[w->config];
		*size = 12;
		return 0;
	}
	if (!strcmp(name, "athrill,fifo-limits")) {
		*data = fifo_limits[w->config];
		*size = 8;
		return 0;
	}
	if (w->config != PLAIN && (!strcmp(name, "athrill,console-channel") || !strcmp(name, "interrupts"))) {
		*data = hz[w->config];
		*size = 4;
		return 0;
	}
	return -1;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	World *w = context;

	if (!strcmp(name, "athrill,clock-frequencies") && index < 3U) {
		*value = hz[w->config][index];
		return 0;
	}
	if (!strcmp(name, "athrill,fifo-limits") && index < 2U) {
		*value = fifo_limits[w->config][index];
		return 0;
	}
	if (!strcmp(name, "athrill,console-channel") && !index && w->config != PLAIN) {
		*value = 2U;
		return 0;
	}
	return -1;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	World *w = context;

	line->value = 7U;
	return name || index || w->config == PLAIN ? -1 : 0;
}

static sint32 listen(void *context, uint32 channel, sint32 (*input)(void *, uint8), void *instance)
{
	World *w = context;

	w->input = input;
	return channel == 2U && instance == w->uart && w->config != PLAIN ? 0 : -1;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node_ops = {
		.struct_size = sizeof(node_ops), .get_reg = get_reg, .get_property = property, .get_u32 = cell
	};
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(target), .time_now = now, .time_frequency_hz = rate, .irq_set = irq_set,
		.console_write = send_byte, .end_batch = end_batch, .stable_read = stable_read
	};
	static const AthrillDeviceTargetOps typed = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(typed), .time_now = now, .time_frequency_hz = rate, .irq_set = irq_set,
		.console_write = send_byte, .end_batch = end_batch, .console_read = console_read, .stable_read = stable_read
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .console_listen = listen, .request_tick = wake
	};
	World *w = calloc(1, sizeof(*w));
	AthrillDeviceNode node = {.path = "/uart", .ops = &node_ops, .context = w};
	AthrillDeviceCreateArgs create = {config == TYPED ? &typed : &target, w, &node};
	AthrillDeviceConnectArgs connect = {&resources, w};

	(void)restoring;
	if (!w) {
		part_fail("no memory");
	}
	w->config = config;
	if (model->create(&create, &w->uart) || model->connect(w->uart, &connect) || model->reset(w->uart)) {
		part_fail("the model does not start");
	}
	if ((w->input != NULL) != (config != PLAIN)) {
		part_fail("wrong console connection");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->uart);
	free(world);
}

static void *instance(void *world)
{
	return ((World *)world)->uart;
}

#define ACCESS(offset, size) ((uint32)(offset) | ((uint64)(size) << 32))

static uint64 call(void *world, const PartEvent *event, uint64 clock)
{
	World *w = world;
	uint64 address = BASE + (int32_t)event->a;
	uint32 size = (uint32)(event->a >> 32);
	uint64 result;
	AthrillDeviceTickResult tick = {0};

	w->clock = clock;
	switch (event->op) {
	case READ:
		return model->mmio->read(w->uart, address, size, &result) ? UINT64_MAX : result;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->uart, address, size, event->b);
	case INPUT:
		return w->input && !w->input(w->uart, (uint8)event->a) ? 0U : UINT64_MAX;
	case RESET:
		return (uint64)(int64_t)model->reset(w->uart);
	default:
		w->tick = event;
		if (model->tick(w->uart, clock, &tick) || tick.contract != ATHRILL_DEVICE_TICK_DEADLINE || !tick.can_skip) {
			part_fail("a wrong tick");
		}
		w->tick = NULL;
		return tick.next_event_interval;
	}
}

#define STABLE(offset) ((offset) == RAW || (offset) == ST || (offset) == STATUS || (offset) == FSM)
#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) X(Q07) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) \
	X(R01) X(R02) X(R03) X(R04) X(R05) X(T01) X(T02) X(T03) X(T04) X(T05) X(I01) X(I02)
PART_LINES(LINES);

/* F uses word addresses and sequences, with the oldest byte first. */
typedef struct {
	uint32 ena, raw, word[33];
	uint8 tx[TX_MOST], rx[RX_MOST], out;
	uint32 ntx, nrx;
	std_bool busy, quiet, irq;
	uint64 tx_end, quiet_at, since, next_in;
	uint64 clock;
	unsigned config;
} F;

static const uint32 resets[33] = {
	[5] = 0x2b6, [6] = 8, [8] = 0x1000001c, [9] = CONF1_RESET, [14] = 0xf0,
	[15] = SWFC0_RESET, [16] = SWFC1_RESET, [17] = 10, [18] = 0x40100, [20] = 0x901,
	[21] = 0x901, [22] = 11, [23] = 0x32b, [24] = MEMORY(10, 0x12), [30] = 0x3701000,
	[31] = 0x2008270, [32] = 0x40000500
};

static const uint32 masks[33] = {
	[5] = 0xf00fff, [6] = 0x1ff, [8] = 0x1fffffff, [9] = CONF1_MASK,
	[13] = 0x3f, [14] = 0x3ff, [15] = SWFC_MASK, [16] = SWFC_MASK,
	[17] = 0xff, [18] = 0xfffff, [19] = 0x3ff, [20] = 0xffff, [21] = 0xffff,
	[22] = 0xffff, [23] = 0xffff, [24] = MEM_MASK, [30] = 0xfffffff,
	[31] = UINT32_MAX, [32] = 0x7fffffff
};

static uint32 bits(uint32 word, unsigned high, unsigned low)
{
	return (word >> low) & ((1U << (high - low + 1U)) - 1U);
}

static uint32 source(const F *f)
{
	uint32 select = bits(f->word[30], 21, 20);

	return select ? hz[f->config][select - 1U] : 0U;
}

static std_bool sends(uint32 clock)
{
	return bits(clock, 21, 20) && bits(clock, 22, 22) && bits(clock, 24, 24)
		&& !bits(clock, 23, 23) && !bits(clock, 26, 26);
}

static std_bool receives(uint32 clock)
{
	return bits(clock, 21, 20) && bits(clock, 22, 22) && bits(clock, 25, 25)
		&& !bits(clock, 23, 23) && !bits(clock, 27, 27);
}

static uint64 bit(const F *f, uint32 n)
{
	uint32 div = f->word[5];
	uint32 clk = f->word[30];
	uint32 d = 16U * bits(div, 11, 0) + bits(div, 23, 20);
	uint32 a = bits(clk, 11, 6);
	uint32 b = bits(clk, 5, 0);
	uint32 N = bits(clk, 19, 12);

	if (!a) {
		a = 1;
		b = 0;
	}
	if (!d) {
		d = 1;
	}
	/* Divide n * d * rate first. Only the remainder needs rounding up. */
	uint64 base = n * d * rates[f->config];
	uint64 denominator = 32ULL * a * source(f);
	uint64 factor = a * (N + 1U) + b;
	uint64 length = (base / denominator) * factor + ((base % denominator) * factor + denominator - 1U) / denominator;

	return length ? length : 1U;
}

static uint64 character(const F *f)
{
	static const uint32 stop[] = {2, 2, 3, 4};
	uint32 format = f->word[8];

	return bit(f, 2U * (6U + bits(format, 3, 2) + bits(format, 1, 1)) + stop[bits(format, 5, 4)]);
}

static void tell(F *f)
{
	L(I02);
	std_bool old = f->irq;
	f->irq = (f->raw & f->ena) != 0;
	if (old != f->irq && f->config != PLAIN) {
		part_output('i', f->irq);
	}
#ifndef ESP32S3
	part_output('e', 0);
#endif
}

/* After a write, a reset and a read that makes room for a typed character */
static void end_of_change(void)
{
#ifdef ESP32S3
	L(I02);
	part_output('e', 0);
#endif
}

static void thresholds(F *f)
{
	L(I01);
	if (f->nrx > bits(f->word[9], THRESHOLD_BITS - 1, 0)) {
		f->raw |= 1U;
	}
	if (f->ntx < bits(f->word[9], 2 * THRESHOLD_BITS - 1, THRESHOLD_BITS)) {
		f->raw |= 2U;
	}
	tell(f);
}

static void reset(F *f)
{
	L(Z01);
	f->ena = 0;
	f->raw = 2;
	memcpy(f->word, resets, sizeof(resets));
	f->ntx = 0;
	f->nrx = 0;
	f->busy = FALSE;
	f->quiet = FALSE;
	if (f->config == TYPED) {
		f->since = f->next_in = f->clock;
	}
	tell(f);
	end_of_change();
}

static void start(void *context, unsigned config)
{
	F *f = context;

	f->config = config;
	reset(f);
}

static uint8 take(uint8 *queue, uint32 *count)
{
	uint8 value = queue[0];

	(*count)--;
	memmove(queue, queue + 1, *count);
	return value;
}

static void shift(F *f, uint64 t)
{
	L(T03);
	if (sends(f->word[30]) && !f->busy && f->ntx) {
		f->out = take(f->tx, &f->ntx);
		f->busy = TRUE;
		f->tx_end = t + character(f);
	}
}

static std_bool listening(const F *f)
{
	return f->config == TYPED && receives(f->word[30]) && !bits(f->word[8], 17, 17);
}

static std_bool room(const F *f)
{
	return f->nrx < 128U * bits(f->word[24], 3, 1) && f->nrx < fifo_limits[f->config][1];
}

static uint32 read_word(F *f, uint32 offset)
{
	switch (offset) {
	case FIFO: {
		L(Q01);
		std_bool full = !room(f);
		uint8 data = f->nrx ? take(f->rx, &f->nrx) : 0;

		if (full && listening(f) && room(f)) {
			end_of_change();	/* the next typed character may come at once */
		}

		if (!f->nrx) {
			f->quiet = FALSE;
		}
		thresholds(f);
		return data;
	}
	case RAW:
	case ST:
	case ENA:
	case CLR:
		L(Q02);
		if (offset == RAW) {
			return f->raw;
		}
		if (offset == ST) {
			return f->raw & f->ena;
		}
		return offset == ENA ? f->ena : 0;
	case STATUS:
		L(Q03);
		return 0xe000c000U + f->nrx + 65536U * f->ntx;
	case 0x28:
	case 0x2c:
	case 0x30:
	case 0x64:
	case 0x68:
	case 0x70:
	case 0x74:
		L(Q04);
		if (offset == 0x68) {
			return MEM_RX_VALUE;
		}
		return offset == 0x30 || offset == 0x64 ? 0 : 0xfff;
	case FSM:
		L(Q05);
		return f->busy ? 16U : 0;
	default:
		L(Q06);
		return f->word[offset / 4U];
	}
}

static void write_word(F *f, uint32 offset, uint32 w, uint64 t)
{
	uint32 index = offset / 4U;
	uint32 old = f->word[index];
	std_bool was_listening = listening(f);

	if (masks[index]) {
		f->word[index] = w & masks[index];
	}
	switch (offset) {
	case FIFO: {
		L(W01);
		uint32 room = 128U * bits(f->word[24], 6, 4);

		if (room > fifo_limits[f->config][0]) {
			room = fifo_limits[f->config][0];
		}
		if (f->ntx < room && !bits(f->word[8], 18, 18)) {
			f->tx[f->ntx++] = (uint8)w;
		}
		shift(f, t);
		break;
	}
	case RAW:
	case CLR:
		L(W02);
		f->raw &= ~w;
		break;
	case ENA:
		L(W03);
		f->ena = bits(w, 19, 0);
		break;
	case CONF0:
		L(W04);
		if (bits(w, 18, 18)) {
			f->ntx = 0;
		}
		if (bits(w, 17, 17)) {
			f->nrx = 0;
			f->quiet = FALSE;
		}
		break;
	case CLOCK:
		L(W05);
		if (bits(w, 23, 23) || bits(w, 26, 26)) {
			f->busy = FALSE;
		}
		if (!sends(old) && sends(w) && f->busy) {
			f->tx_end = t + character(f);
		}
		shift(f, t);
		break;
	default:
		if (masks[index]) {
			L(W06);
		} else {
			L(W07);
		}
	}
	if (!was_listening && listening(f)) {
		L(R04);
		f->since = f->next_in = t;
	}
	L(W08);
	thresholds(f);
	end_of_change();
}

static uint64 input(F *f, uint8 byte, uint64 t)
{
	if (f->config == PLAIN) {
		return UINT64_MAX;
	}
	if (!receives(f->word[30]) || bits(f->word[8], 17, 17)) {
		L(R01);
		return UINT64_MAX;
	}
	if (!room(f)) {
		L(R02);
		f->raw |= 16U;
		thresholds(f);
		return UINT64_MAX;
	}
	L(R03);
	f->rx[f->nrx++] = byte;
	f->quiet = TRUE;
	f->quiet_at = t + bit(f, 2U * bits(f->word[24], TIMEOUT_SHIFT + 9, TIMEOUT_SHIFT));
	thresholds(f);
	return 0;
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 tx = f->busy && sends(f->word[30]) ? f->tx_end : PART_NO_CLOCK;
	uint64 rx = f->quiet ? f->quiet_at : PART_NO_CLOCK;

	uint64 next = tx < rx ? tx : rx;
	if (listening(f) && room(f) && f->next_in > f->clock && f->next_in < next) {
		L(T05);
		return f->next_in;
	}
	return next;
}

static uint64 tick(F *f, uint64 t, const PartEvent *event)
{
	if (f->busy && sends(f->word[30]) && t >= f->tx_end) {
		L(T01);
		if (f->config != PLAIN) {
			part_output('c', f->out);
		}
		f->busy = FALSE;
		if (!f->ntx) {
			f->raw |= DONE;
		}
		shift(f, t);
		thresholds(f);
	}
	if (f->quiet && t >= f->quiet_at) {
		L(T02);
		f->quiet = FALSE;
		if (bits(f->word[9], TIMEOUT_BIT, TIMEOUT_BIT)) {
			f->raw |= TIMEOUT;
		}
		thresholds(f);
	}
	if (listening(f) && room(f) && t >= f->next_in && event->b && event->a >= f->since) {
		L(R05);
		input(f, (uint8)event->b, t);
		f->next_in = t + character(f);
	}
	L(T04);
	uint64 next = due(f);
	return next == PART_NO_CLOCK ? next : next - t;
}

static uint64 formula(void *context, const PartEvent *event, uint64 t, unsigned known)
{
	F *f = context;
	uint32 offset = (uint32)event->a;

	(void)known;
	f->clock = t;
	switch (event->op) {
	case TICK:
		return tick(f, t, event);
	case INPUT:
		return input(f, (uint8)event->a, t);
	case RESET:
		reset(f);
		return 0;
	}
	if (event->a >> 32 != 4U || offset % 4U || offset > ID) {
		L(A01);
		return UINT64_MAX;
	}
	if (event->op == READ) {
		if (STABLE(offset)) {
			L(Q07);
			part_output('e', 1);
		}
		return read_word(f, offset);
	}
	write_word(f, offset, (uint32)event->b, t);
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	part_x(to, "ena", f->ena);
	part_x(to, "raw", f->raw);
	for (unsigned i = 0; i < PART_COUNT(masks); i++) {
		if (masks[i]) {
			part_x(to, "reg", f->word[i]);
		}
	}
	part_x(to, "tx_count", f->ntx);
	part_x(to, "rx_count", f->nrx);
	for (uint32 i = 0; i < f->ntx; i++) {
		part_x(to, "tx", f->tx[i]);
	}
	for (uint32 i = 0; i < f->nrx; i++) {
		part_x(to, "rx", f->rx[i]);
	}
	part_x(to, "busy", f->busy);
	if (f->busy) {
		part_x(to, "out", f->out);
		part_x(to, "tx_end", f->tx_end);
	} else {
		part_x_any(to, "out");
		part_x_any(to, "tx_end");
	}
	part_x(to, "quiet", f->quiet);
	if (f->quiet) {
		part_x(to, "quiet_at", f->quiet_at);
	} else {
		part_x_any(to, "quiet_at");
	}
	part_x(to, "irq", f->irq);
	part_x(to, "since", f->since);
	part_x(to, "next_in", f->next_in);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 tx = part_value(saved, "tx_count");
	uint64 rx = part_value(saved, "rx_count");
	uint64 raw = part_value(saved, "raw");
	uint32 format = (uint32)part_value(saved, "reg[2]");
	uint32 limits = (uint32)part_value(saved, "reg[3]");
	uint32 clk = (uint32)part_value(saved, "reg[16]");
	std_bool busy = part_value(saved, "busy") != 0;

	PART_CHECK(part_value(saved, "irq") == ((raw & part_value(saved, "ena")) != 0), "C01");
	PART_CHECK(tx <= fifo_limits[f->config][0] && rx <= fifo_limits[f->config][1], "C02");
	PART_CHECK((rx <= bits(limits, THRESHOLD_BITS - 1, 0) || (raw & 1U)) && (tx >= bits(limits, 2 * THRESHOLD_BITS - 1, THRESHOLD_BITS) || (raw & 2U)), "C03");
	PART_CHECK(!busy || !sends(clk) || part_value(saved, "tx_end") >= clock, "C04");
	PART_CHECK(!part_value(saved, "quiet") || (rx && part_value(saved, "quiet_at") >= clock), "C05");
	PART_CHECK((!bits(format, 18, 18) || !tx) && (!bits(format, 17, 17) || !rx), "C06");
	PART_CHECK((!sends(clk) || busy || !tx) && (!busy || (!bits(clk, 23, 23) && !bits(clk, 26, 26))), "C07");
	uint64 since = part_value(saved, "since");
	uint64 next_in = part_value(saved, "next_in");
	PART_CHECK(f->config == TYPED ? since <= clock && next_in >= since : !since && !next_in, "C08");
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 clocks[] = {
		APB, XTAL, 0x3600000, 0x3400000, 0x2500000, 0x1500000, 0x3d00000, 0x7500000, 0xb500000,
		0x35fffff, 0x35000bf, 0x350003f, 0x3500000
	};
	static const uint32 formats[] = {0, 0x1c, 0x2e, 0x3e, 0x2001c, 0x4001c, 0x6001c};
	static const uint32 dividers[] = {0, 1, 0x7002b6, 0xd00056, 0xf00fff};
	static const uint32 memory[] = {0, 0x12, 0x22, 0x44, 0x7e, MEMORY(1, 0x12), MEMORY(1023, 0x7e)};
	static const uint32 sizes[] = {1, 2, 4, 4, 4, 4, 8};
	const F *f = context;
	uint32 choice = part_random(random, 100);

	if (choice < 20) {
		return (PartEvent){WRITE, ACCESS(FIFO, 4), part_random(random, 1024)};
	}
	if (choice < 37 && f->config != PLAIN) {
		return (PartEvent){INPUT, part_random(random, 256), 0};
	}
	if (choice < 47) {
		return (PartEvent){READ, ACCESS(FIFO, 4), 0};
	}
	if (choice < 55) {
		return (PartEvent){WRITE, ACCESS(CLOCK, 4), PART_PICK(random, clocks)};
	}
	if (choice < 60) {
		return (PartEvent){WRITE, ACCESS(CONF0, 4), PART_PICK(random, formats)};
	}
	if (choice < 65) {
		return (PartEvent){WRITE, ACCESS(DIV, 4), PART_PICK(random, dividers)};
	}
	if (choice < 70) {
		return (PartEvent){WRITE, ACCESS(MEM, 4), PART_PICK(random, memory)};
	}
	if (choice < 75) {
		return (PartEvent){WRITE, ACCESS(CONF1, 4), part_random(random, CONF1_MASK + 1U)};
	}
	if (choice < 85) {
		uint32 offset = RAW + 4U * part_random(random, 4);

		return (PartEvent){WRITE, ACCESS(offset, 4), part_random(random, 0x100000)};
	}
	if (choice < 96) {
		uint32 offset = part_random(random, 36) * 4U;
		uint32 size = PART_PICK(random, sizes);
		unsigned op = part_random(random, 2) ? WRITE : READ;

		return (PartEvent){op, ACCESS(offset, size), part_random(random, UINT32_MAX)};
	}
	if (choice < 99 && f->config == TYPED) {
		return (PartEvent){TICK, f->clock, 1U + part_random(random, 255)};
	}
	return (PartEvent){choice == 99 ? RESET : TICK, 0, 0};
}

#define W(offset, value) {0, {WRITE, ACCESS(offset, 4), value}, 0, "e0"}
#define WI(offset, value, outputs) {0, {WRITE, ACCESS(offset, 4), value}, 0, outputs}
#define R(offset, value) {0, {READ, ACCESS(offset, 4), 0}, value, STABLE(offset) ? "e1" : ""}
#define GET(value) {0, {READ, ACCESS(FIFO, 4), 0}, value, ENDS}
#define IN(value) {0, {INPUT, value, 0}, 0, ENDS}
#define LOST(value, outputs) {0, {INPUT, value, 0}, -1, outputs}
#define T(wait, next, outputs) {wait, {TICK, 0, 0}, next, outputs}
#define BAD(op, offset, size) {0, {op, ACCESS(offset, size), 1}, -1, ""}
#define RESET_STEP {0, {RESET, 0, 0}, 0, "e0"}

static const PartStep f01[] = {
	W(FIFO, 1), IN(2), RESET_STEP, GET(0), R(RAW, 2), R(ST, 0), R(ENA, 0), R(CLR, 0),
	R(DIV, 0x2b6), R(0x18, 8), R(STATUS, 0xe000c000), R(CONF0, 0x1000001c), R(CONF1, CONF1_RESET),
	R(0x28, 0xfff), R(0x2c, 0xfff), R(0x30, 0), R(0x34, 0), R(0x38, 0xf0), R(0x3c, SWFC0_RESET),
	R(0x40, SWFC1_RESET), R(0x44, 10), R(0x48, 0x40100), R(0x4c, 0), R(0x50, 0x901), R(0x54, 0x901),
	R(0x58, 11), R(0x5c, 0x32b), R(MEM, MEMORY(10, 0x12)), R(0x64, 0), R(0x68, MEM_RX_VALUE), R(FSM, 0),
	R(0x70, 0xfff), R(0x74, 0xfff), R(CLOCK, 0x3701000), R(0x7c, 0x2008270), R(ID, 0x40000500),
	BAD(READ, 0, 0), BAD(READ, 0, 1), BAD(WRITE, 0, 2), BAD(READ, 0, 3), BAD(WRITE, 0, 8),
	BAD(READ, 1, 4), BAD(WRITE, 2, 4), BAD(READ, 3, 4), BAD(READ, -4, 4), BAD(WRITE, 0x84, 4),
	BAD(READ, 0x100, 4), T(0, -1, "")
};

static const PartStep f02[] = {
	W(FIFO, UINT32_MAX), W(RAW, UINT32_MAX), R(RAW, 2), W(ST, UINT32_MAX), R(ST, 0),
	WI(ENA, UINT32_MAX, "i1 e0"), R(ENA, 0xfffff), W(CLR, UINT32_MAX), R(CLR, 0),
	W(DIV, UINT32_MAX), R(DIV, 0xf00fff), W(0x18, UINT32_MAX), R(0x18, 0x1ff),
	W(STATUS, UINT32_MAX), R(STATUS, 0xe000c000), W(CONF0, UINT32_MAX), R(CONF0, 0x1fffffff),
	W(CONF1, UINT32_MAX), R(CONF1, CONF1_MASK), W(0x28, UINT32_MAX), R(0x28, 0xfff),
	W(0x2c, UINT32_MAX), R(0x2c, 0xfff), W(0x30, UINT32_MAX), R(0x30, 0),
	W(0x34, UINT32_MAX), R(0x34, 0x3f), W(0x38, UINT32_MAX), R(0x38, 0x3ff),
	W(0x3c, UINT32_MAX), R(0x3c, SWFC_MASK), W(0x40, UINT32_MAX), R(0x40, SWFC_MASK),
	W(0x44, UINT32_MAX), R(0x44, 0xff), W(0x48, UINT32_MAX), R(0x48, 0xfffff),
	W(0x4c, UINT32_MAX), R(0x4c, 0x3ff), W(0x50, UINT32_MAX), R(0x50, 0xffff),
	W(0x54, UINT32_MAX), R(0x54, 0xffff), W(0x58, UINT32_MAX), R(0x58, 0xffff),
	W(0x5c, UINT32_MAX), R(0x5c, 0xffff), W(MEM, UINT32_MAX), R(MEM, MEM_MASK),
	W(0x64, UINT32_MAX), R(0x64, 0), W(0x68, UINT32_MAX), R(0x68, MEM_RX_VALUE),
	W(FSM, UINT32_MAX), R(FSM, 0x10), W(0x70, UINT32_MAX), R(0x70, 0xfff),
	W(0x74, UINT32_MAX), R(0x74, 0xfff), W(CLOCK, UINT32_MAX), R(CLOCK, 0xfffffff),
	W(0x7c, UINT32_MAX), R(0x7c, UINT32_MAX), W(ID, UINT32_MAX), R(ID, 0x7fffffff),
	R(FSM, 0), WI(ENA, 0, "i0 e0")
};

static const PartStep f03[] = {
	W(CLOCK, APB), W(DIV, 0x7002b6), W(FIFO, 65), T(0, 13889, ""), T(13888, 1, ""),
	R(FSM, 16), T(1, -1, "c65" AND_ENDS), R(FSM, 0), R(RAW, 0x4002), W(CLR, DONE),
	W(CLOCK, XTAL), W(DIV, 0x40015b), W(FIFO, 66), T(13889, 1, ""), R(FSM, 16),
	T(1, -1, "c66" AND_ENDS), R(FSM, 0), R(RAW, 0x4002)
};

static const PartStep f04[] = {
	W(CLOCK, APB), W(DIV, 1), W(FIFO, 0x141), W(FIFO, 66), W(FIFO, 67),
	R(STATUS, 0xe002c000), T(10, 10, ""), T(10, 20, "c65" AND_ENDS), R(STATUS, 0xe001c000),
	T(20, 20, "c66" AND_ENDS), R(STATUS, 0xe000c000), R(RAW, 2), T(20, -1, "c67" AND_ENDS), R(RAW, 0x4002)
};

static const PartStep f05[] = {
	W(CLOCK, APB), W(DIV, 1), W(CONF0, 0), W(FIFO, 1), T(14, -1, "c1" AND_ENDS),
	W(CONF0, 4), W(FIFO, 2), T(16, -1, "c2" AND_ENDS), W(CONF0, 8), W(FIFO, 3), T(18, -1, "c3" AND_ENDS),
	W(CONF0, 0x1c), W(FIFO, 4), T(20, -1, "c4" AND_ENDS), W(CONF0, 0x2e), W(FIFO, 5), T(23, -1, "c5" AND_ENDS),
	W(CONF0, 0x3e), W(FIFO, 6), T(24, -1, "c6" AND_ENDS), W(CONF0, 0x1c), W(DIV, 0x800002),
	W(FIFO, 7), T(50, -1, "c7" AND_ENDS), W(CLOCK, APB + 0x10c1), W(FIFO, 8), T(0, 117, ""),
	T(117, -1, "c8" AND_ENDS), W(CLOCK, APB + 63), W(DIV, 0), W(FIFO, 9), T(1, 1, ""), T(1, -1, "c9" AND_ENDS),
	W(CLOCK, 0x3600000), W(DIV, 1), W(FIFO, 10), T(92, -1, "c10" AND_ENDS)
};

/* The long scripts exercise the full queues, including the byte beyond each limit. */
static PartStep f06[136], f07[ROOM(TX_MOST) + RX_MOST + 16], f07_other[ROOM(OTHER_TX) + OTHER_RX + 16], f10[136], f19[136];

static void fill_f07(PartStep *steps, uint32 tx, uint32 rx)
{
	unsigned step = 0;
	uint32 full = 0xe000c000U | (tx << 16) | rx;

	steps[step++] = (PartStep)W(CLOCK, 0x2500000);
	steps[step++] = (PartStep)W(MEM, 0x7e);
	for (unsigned i = 0; i <= tx; i++) {
		steps[step++] = (PartStep)W(FIFO, i);
	}
	for (unsigned i = 0; i < rx; i++) {
		steps[step++] = (PartStep)IN(i);
	}
	steps[step++] = (PartStep)LOST(1, ENDS);
	steps[step++] = (PartStep)R(STATUS, full);
	steps[step++] = (PartStep)W(MEM, 0x12);
	steps[step++] = (PartStep)R(STATUS, full);
	steps[step++] = (PartStep)W(CONF0, 0x6001c);
	steps[step++] = (PartStep)W(CONF0, 0x1c);
	steps[step++] = (PartStep)W(MEM, 0);
	steps[step++] = (PartStep)W(FIFO, 43);
	steps[step++] = (PartStep)LOST(44, ENDS);
	steps[step++] = (PartStep)R(STATUS, 0xe000c000);
	steps[step++] = (PartStep)R(FSM, 0);
	steps[step++] = (PartStep)R(RAW, 0x13);
	steps[step++] = (PartStep)T(1, -1, "");
}

static void fill_scripts(void)
{
	unsigned step = 0;

	for (unsigned i = 0; i < 130; i++) {
		f06[step++] = (PartStep)W(FIFO, i);
	}
	f06[step++] = (PartStep)R(STATUS, 0xe080c000);
	f06[step++] = (PartStep)T(55520, 55520, "c0" AND_ENDS);
	f06[step++] = (PartStep)R(STATUS, 0xe07fc000);
	f06[step++] = (PartStep)W(FIFO, 130);
	f06[step++] = (PartStep)R(STATUS, 0xe080c000);
	f06[step++] = (PartStep)T(55520, 55520, "c1" AND_ENDS);

	fill_f07(f07, ROOM(TX_MOST), RX_MOST);
	fill_f07(f07_other, ROOM(OTHER_TX), OTHER_RX);

	step = 0;
	for (unsigned i = 0; i < 128; i++) {
		f10[step++] = (PartStep)IN(i);
	}
	f10[step++] = (PartStep)LOST(128, ENDS);
	f10[step++] = (PartStep)R(STATUS, 0xe000c080);
	f10[step++] = (PartStep)R(RAW, 0x13);
	f10[step++] = (PartStep)GET(0);
	f10[step++] = (PartStep)IN(129);
	f10[step++] = (PartStep)GET(1);
	f10[step++] = (PartStep)W(CLR, 16);
	f10[step++] = (PartStep)R(RAW, 3);

	/* A read that makes room for a typed character ends the batch on both chips. */
	memcpy(f19, f10, sizeof(f19));
	f19[131] = (PartStep){0, {READ, ACCESS(FIFO, 4), 0}, 0, "e0"};
	f19[133] = (PartStep){0, {READ, ACCESS(FIFO, 4), 0}, 1, "e0"};
}

static const PartStep f08[] = {
	W(CLOCK, 0x2500000), W(CONF1, 2U << THRESHOLD_BITS), WI(ENA, 2, "i1 e0"), W(FIFO, 1), W(CLR, 2),
	R(ST, 2), W(FIFO, 2), WI(RAW, 2, "i0 e0"), R(ST, 0), W(FIFO, 3), W(CLR, 2), R(RAW, 0),
	W(DIV, 1), W(CLOCK, APB), R(ST, 0), T(20, 20, "c1 i1" AND_ENDS), R(ST, 2), T(20, 20, "c2" AND_ENDS),
	T(20, -1, "c3" AND_ENDS), R(RAW, 0x4002)
};

static const PartStep f09[] = {
	W(CONF1, 2), W(CLR, 2), W(ENA, 1), IN(1), IN(2), R(RAW, 0),
	{0, {INPUT, 3, 0}, 0, "i1" AND_ENDS}, R(ST, 1), W(CLR, 1), R(ST, 1), GET(1),
	WI(CLR, 1, "i0 e0"), R(ST, 0), GET(2), GET(3), GET(0), T(0, -1, "")
};

static const PartStep f11[] = {
	W(CLOCK, APB), W(DIV, 1), W(MEM, MEMORY(10, 0x12)), W(CONF1, TIMEOUT_ON | 0x60), W(ENA, TIMEOUT),
	IN(65), T(19, 1, ""), T(1, -1, "i1" AND_ENDS), R(RAW, 0x102), WI(CLR, TIMEOUT, "i0 e0"),
	T(20, -1, ""), IN(66), T(10, 10, ""), IN(67), T(10, 10, ""), GET(65),
	T(10, -1, "i1" AND_ENDS), WI(CLR, TIMEOUT, "i0 e0"), GET(66), GET(67), IN(68), GET(68),
	T(20, -1, ""), W(CONF1, 0x60), IN(69), T(20, -1, ENDS), R(RAW, 2), W(CONF1, TIMEOUT_ON | 0x60),
	T(20, -1, ""), W(FIFO, 70), IN(71), T(20, -1, "c70" AND_ENDS " i1" AND_ENDS), R(RAW, 0x4102),
	WI(CLR, TIMEOUT, "i0 e0"), W(MEM, 0x12), IN(72), T(1, -1, "i1" AND_ENDS)
};

static const PartStep f12[] = {
	W(CLOCK, APB), W(DIV, 1), W(FIFO, 65), W(FIFO, 66), IN(67), W(CONF0, 0x6001c),
	R(STATUS, 0xe000c000), R(FSM, 16), W(FIFO, 68), LOST(69, ""), T(20, -1, "c65" AND_ENDS),
	W(FIFO, 70), LOST(71, ""), R(STATUS, 0xe000c000), W(CONF0, 0x1c), W(FIFO, 72), IN(73),
	R(STATUS, 0xe000c001), GET(73), T(20, -1, "c72" AND_ENDS)
};

static const PartStep f13[] = {
	W(CLOCK, APB), W(DIV, 1), W(FIFO, 65), W(FIFO, 66), T(5, 15, ""), W(CLOCK, APB | 0x800000),
	R(FSM, 0), R(STATUS, 0xe001c000), LOST(67, ""), T(40, -1, ""), W(CLOCK, APB), T(5, 15, ""),
	W(CLOCK, 0x2500000), R(FSM, 16), T(30, -1, ""), W(CLOCK, APB), T(19, 1, ""),
	T(1, -1, "c66" AND_ENDS), W(FIFO, 68), W(FIFO, 69), W(CLOCK, APB | 0x4000000), R(FSM, 0),
	W(CLOCK, APB), T(20, -1, "c69" AND_ENDS), W(FIFO, 70), W(CLOCK, 0x3400000), LOST(71, ""),
	T(40, -1, ""), W(CLOCK, XTAL), T(40, -1, "c70" AND_ENDS)
};

static const PartStep f14[] = {
	W(CLOCK, APB), W(DIV, 1), W(FIFO, 65), T(20, -1, "c65" AND_ENDS), R(RAW, 0x4002),
	WI(ENA, DONE, "i1 e0"), R(ST, DONE), WI(RAW, DONE, "i0 e0"), R(RAW, 2), WI(ENA, 2, "i1 e0"),
	W(CLR, 2), R(ST, 2), WI(ENA, 0, "i0 e0"), W(CONF1, 0), W(CLR, 2), R(RAW, 0),
	W(ENA, 1), {0, {INPUT, 66, 0}, 0, "i1" AND_ENDS}, R(ST, 1), GET(66), WI(CLR, 1, "i0 e0")
};

static const PartStep f15[] = {
	W(CLOCK, APB), W(DIV, 1), W(ENA, DONE), W(FIFO, 65), T(20, -1, ENDS), R(ST, DONE),
	W(CLR, DONE), R(ST, 0), LOST(66, ""), GET(0)
};

static const PartStep f16[] = {
	W(ID, 0x80000000), R(ID, 0), W(ID, 0x92345678), R(ID, 0x12345678), W(ID, 0x40000500), R(ID, 0x40000500)
};

static const PartStep f17[] = {
	W(CLOCK, APB), W(DIV, 1), W(MEM, MEMORY(20, 0x12)),
	{10, {TICK, 10, 'a'}, 20, ENDS}, {19, {TICK, 10, 'b'}, 1, ""},
	{1, {TICK, 10, 'b'}, 20, ENDS}, {20, {TICK, 10, 'c'}, 20, ENDS},
	GET('a'), GET('b'), GET('c'), T(20, -1, "")
};

static const PartStep f18[] = {
	W(CLOCK, APB), W(DIV, 1), W(CONF0, 0x2001cU), T(10, -1, ""), W(CONF0, 0x1c),
	{0, {TICK, 9, 'x'}, -1, ""}, {0, {TICK, 10, 'a'}, 20, ENDS}, GET('a'),
	T(5, 15, ""), RESET_STEP, {0, {TICK, 10, 'x'}, -1, ""}
};

static const PartStep longest[] = {
	W(CLOCK, 0x35fffff), W(DIV, 0xf00fff), W(MEM, MEMORY(1023, 0x12)), IN(1), T(0, 1076867024062500000ULL, ""),
	W(CLOCK, 0x3600000), W(DIV, 0), W(FIFO, 1), T(1, 1076867024062499999ULL, "c1" AND_ENDS), GET(1), T(0, -1, "")
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", PORT, f01), PART_SCRIPT("F02", PORT, f02), PART_SCRIPT("F03", PORT, f03),
	PART_SCRIPT("F04", PORT, f04), PART_SCRIPT("F05", PORT, f05), PART_SLOW_SCRIPT("F06", PORT, f06),
	PART_SLOW_SCRIPT("F07", PORT, f07), PART_SLOW_SCRIPT("F07 other", OTHER, f07_other),
	PART_SCRIPT("F08", PORT, f08), PART_SCRIPT("F09", PORT, f09),
	PART_SLOW_SCRIPT("F10", PORT, f10), PART_SCRIPT("F11", PORT, f11), PART_SCRIPT("F12", PORT, f12),
	PART_SCRIPT("F13", PORT, f13), PART_SCRIPT("F14", PORT, f14), PART_SCRIPT("F15", PLAIN, f15),
	PART_SCRIPT("F16", PORT, f16), PART_SCRIPT("F17", TYPED, f17), PART_SCRIPT("F18", TYPED, f18), PART_SCRIPT("F19", TYPED, f19),
	PART_SCRIPT("Longest timeout", EXTREME, longest)
};

static std_bool s01(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	return last->op == TICK && f->busy && !f->ntx && sends(f->word[30]) && t + 1U == f->tx_end;
}

static std_bool s02(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	return last->op == TICK && f->busy && f->ntx && sends(f->word[30]) && t < f->tx_end;
}

static std_bool s03(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return f->busy && !sends(f->word[30]);
}

static std_bool s04(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return f->ntx && bits(f->word[30], 23, 23);
}

static std_bool s05(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)t;
	return last->op == INPUT && f->nrx == 128 && (f->raw & 16U);
}

static std_bool s06(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	return f->quiet && t < f->quiet_at;
}

static std_bool s07(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return !f->quiet && f->nrx && (f->raw & TIMEOUT);
}

static std_bool s08(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return f->irq && (f->raw & ~f->ena);
}

static std_bool s09(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	(void)last;
	(void)t;
	return f->ntx > 128 && f->nrx > 128;
}

static std_bool s10(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	return last->op == TICK && f->config == TYPED && f->next_in > t;
}

static std_bool s11(const void *context, const PartEvent *last, uint64 t)
{
	const F *f = context;

	return last->op == WRITE && listening(f) && f->since == t && t > 0;
}

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05},
	{"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}, {"S10", s10}, {"S11", s11}
};

static std_bool idle(const void *context)
{
	const F *f = context;

	return !f->irq && !f->busy && !f->nrx && !f->ntx && bits(f->word[9], 2 * THRESHOLD_BITS - 1, THRESHOLD_BITS);
}

static std_bool transmitting(const void *context)
{
	const F *f = context;

	return f->busy && sends(f->word[30]) && f->clock > 0;
}

static std_bool waiting(const void *context)
{
	const F *f = context;

	return f->quiet && f->nrx;
}

static std_bool queued(const void *context)
{
	const F *f = context;

	return f->ntx && !bits(f->word[8], 18, 18);
}

static std_bool other_idle(const void *context)
{
	const F *f = context;

	return f->config == OTHER && idle(f);
}

static const PartBad bad[] = {
	{"C01", "irq", 1, idle},
	{"C02", "tx_count", UINT32_MAX, idle},
	{"C02", "rx_count", UINT32_MAX, idle},
	{"C02", "tx_count", OTHER_TX + 1, other_idle},
	{"C02", "rx_count", OTHER_RX + 1, other_idle},
	{"C03", "raw", 0, idle},
	{"C04", "tx_end", 0, transmitting},
	{"C05", "rx_count", 0, waiting},
	{"C06", "reg[2]", 0x4001c, queued},
	{"C07", "reg[16]", APB | 0x800000, transmitting}
};

int main(int argc, char **argv)
{
	static const char *const each[] = {"reg", NULL};
	static const uint32 waits[] = {0, 1, 10, 20, 100, 13889, 55520, 1000000};
	const PartCheck check = {
#ifndef ESP32S3
		.name = "esp32c3-uart",
#else
		.name = "esp32s3-uart",
#endif
		.state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x,
		.due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event,
		.tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each
	};

	fill_scripts();
	return part_check_main(&check, argc, argv);
}
