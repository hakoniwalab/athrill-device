/* docs/design/state/esp32-i2c.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "test_check.h"

#include <string.h>

enum { C3, S3, POLLED };
enum { READ, WRITE, TICK, RESET, REFUSE };
enum { IDLE, RUN, NACK };
enum { START = 0x3000, SEND = 0x800, GET = 0x1800, STOP = 0x1000, END = 0x2000 };
enum { A = 0x20, B = 0x21, WHOLE = 0x22, MISSING = 0x23 };
#define BASE 0x60013000U
#define ACCESS(offset, size) ((uint32)(offset) | ((uint64)(size) << 32))
#define WORD(offset) ACCESS(offset, 4)
#define CMD(n) (0x58 + 4 * (n))
#define LINES(X) X(Z01) X(A01) X(A02) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) X(N01) X(G01) X(L01) \
	X(T01) X(E02) X(I01) X(T02)
PART_LINES(LINES);

static const AthrillDeviceModelOps *const model = &athrill_device_esp32_i2c_model;
static const uint64 rates[] = {160000000, 240000000, 100000000};
static const uint32 sources[] = {40000000, 17500000};

typedef struct {
	uint8 address, byte;
	std_bool refuses;
	void *listener;
} Chip;

typedef struct {
	void *controller;
	unsigned config;
	uint64 now;
	AthrillDeviceNode node;
	Chip chips[2];
} World;

static uint64 clock_now(void *context)
{
	part_touch();
	return ((World *)context)->now;
}

static uint64 rate(void *context)
{
	return rates[((World *)context)->config];
}

static sint32 reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	*address = BASE;
	*size = ((World *)context)->config == S3 ? 0x1000 : 0x200;
	return index ? -1 : 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	World *w = context;

	*data = context;
	if (!strcmp(name, "athrill,clock-frequencies")) {
		*size = 8;
	} else if (!strcmp(name, "interrupts") && w->config != POLLED) {
		*size = 4;
	} else {
		return -1;
	}
	return 0;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (strcmp(name, "athrill,clock-frequencies") || index >= 2) {
		return -1;
	}
	*value = sources[index];
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	line->value = 7;
	return name || index ? -1 : 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	World *w = context;
	uint64 value;

	TEST_CHECK(line.value == 7 && w->config != POLLED);
	TEST_CHECK(!model->mmio->read(w->controller, BASE + 0x2c, 4, &value) && (value != 0) == high);
	part_output('i', high);
	return 0;
}

static void batch(void *context)
{
	(void)context;
	part_output('e', 0);
}

static void wake(void *context)
{
	(void)context;
	part_wake();
	part_output('k', 0);
}

static std_bool chip_start(void *context, std_bool read)
{
	Chip *c = context;

	part_output('s', 2U * c->address + read);
	return !c->refuses;
}

static void chip_write(void *context, uint8 data)
{
	Chip *c = context;

	part_output('w', data);
	if (c->listener) {
		uint64 value;

		TEST_CHECK(!model->mmio->read(c->listener, BASE + CMD(1), 4, &value));
		TEST_CHECK(value == 0x80000802);
		TEST_CHECK(!model->mmio->write(c->listener, BASE + 4, 4, 0x400));
	}
}

static uint8 chip_read(void *context)
{
	Chip *c = context;

	part_output('r', c->address);
	return c->byte++;
}

static void chip_stop(void *context)
{
	part_output('p', ((Chip *)context)->address);
}

static sint32 whole(void *context, AthrillDeviceI2cMessage *messages, uint32 count)
{
	(void)context;
	(void)messages;
	(void)count;
	part_fail("a whole message");
	return -1;
}

static sint32 get_chip(void *context, uint16 address, const AthrillDeviceI2cPeripheralOps **ops, void **instance)
{
	static const AthrillDeviceI2cPeripheralOps bytes = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(bytes), NULL,
		chip_start, chip_write, chip_read, chip_stop
	};
	static const AthrillDeviceI2cPeripheralOps messages = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(messages), whole
	};
	World *w = context;

	part_touch();
	if (address < A || address > WHOLE) {
		return -1;
	}
	*ops = address == WHOLE ? &messages : &bytes;
	*instance = &w->chips[address == B];
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = reg, .get_property = property, .get_u32 = cell
	};
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .time_now = clock_now, .time_frequency_hz = rate,
		.irq_set = irq_set, .end_batch = batch
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .get_i2c_peripheral = get_chip,
		.request_tick = wake
	};
	World *w = calloc(1, sizeof(*w));

	(void)restoring;
	TEST_CHECK(w);
	w->config = config;
	w->node = (AthrillDeviceNode){.path = "/i2c", .ops = &node, .context = w};
	w->chips[0] = (Chip){.address = A, .byte = 0x80};
	w->chips[1] = (Chip){.address = B, .byte = 0x40};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};

	TEST_CHECK(!model->create(&create, &w->controller));
	TEST_CHECK(!model->connect(w->controller, &connect));
	TEST_CHECK(!model->reset(w->controller));
	return w;
}

static void close_world(void *world)
{
	World *w = world;

	model->destroy(w->controller);
	free(w);
}

static void *instance(void *world)
{
	return ((World *)world)->controller;
}

static void carry(void *from, void *to)
{
	World *a = from;
	World *b = to;

	memcpy(b->chips, a->chips, sizeof(b->chips));
}

static uint64 call(void *world, const PartEvent *event, uint64 clock)
{
	World *w = world;
	uint64 address = BASE + (int32_t)event->a;
	uint32 size = event->a >> 32;
	uint64 value;
	AthrillDeviceTickResult tick = {0};

	w->now = clock;
	switch (event->op) {
	case READ:
		return model->mmio->read(w->controller, address, size, &value) ? UINT64_MAX : value;
	case WRITE:
		return (uint64)model->mmio->write(w->controller, address, size, event->b);
	case RESET:
		return (uint64)model->reset(w->controller);
	case REFUSE:
		w->chips[1].refuses = event->a != 0;
		return 0;
	default:
		TEST_CHECK(!model->tick(w->controller, clock, &tick));
		TEST_CHECK(tick.can_skip && tick.contract == ATHRILL_DEVICE_TICK_DEADLINE);
		return tick.next_event_interval;
	}
}

/* F uses a word for every place in the window, including the two RAMs. */
typedef struct {
	unsigned config;
	uint32 word[128];
	uint32 tx_r, rx_r, tx_n, rx_n, resp, busy, state, at, moved, held, addr, chip, reading, irq;
	uint64 due;
	uint8 bytes[2];
	std_bool refuses;
} F;

static const uint32 kept[] = {
	0, 4, 12, 16, 24, 48, 52, 56, 64, 68, 72, 76, 80, 84, 120, 124, 128, 132, 248
};

static uint32 mask(uint32 offset)
{
	switch (offset) {
	case 0:
	case 48:
	case 52:
	case 64:
	case 68:
	case 72:
	case 76:
		return 511;
	case 4:
		return 0x73df;
	case 12:
		return 63;
	case 16:
		return 0x80007fff;
	case 24:
		return 32767;
	case 56:
		return 65535;
	case 80:
		return 1023;
	case 84:
		return 4194303;
	case 120:
	case 124:
		return 31;
	case 128:
		return 254;
	case 132:
		return 0x37ff;
	case 248:
		return UINT32_MAX;
	default:
		return 0;
	}
}

static uint32 wm(uint32 config, uint32 rx, uint32 tx)
{
	if (!(config & 16384)) {
		return 0;
	}
	return (rx > config % 32) + 2 * (tx < config / 32 % 32);
}

static std_bool notify_part(F *f)
{
	L(I01);
	f->word[8] |= wm(f->word[6], f->rx_n, f->tx_n);
	uint32 level = (f->word[8] & f->word[10]) != 0;

	if (f->irq == level) {
		return FALSE;
	}
	f->irq = level;
	if (f->config != POLLED) {
		part_output('i', level);
	}
	return TRUE;
}

static void reset(F *f)
{
	L(Z01);
	F old = *f;

	*f = (F){.config = old.config, .refuses = old.refuses, .bytes = {old.bytes[0], old.bytes[1]}};
	f->word[1] = 0x20b;
	f->word[3] = 16;
	f->word[6] = 0x408b;
	f->word[8] = 2;
	f->word[16] = 8;
	f->word[17] = 8;
	f->word[18] = 8;
	f->word[19] = 8;
	f->word[20] = 768;
	f->word[21] = 2097152;
	f->word[30] = 16;
	f->word[31] = 16;
	f->word[62] = 0x20070201;
	if (old.chip) {
		part_output('p', old.chip);
	}
	if (old.irq && f->config != POLLED) {
		part_output('i', 0);
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;

	f->config = config;
	f->bytes[0] = 0x80;
	f->bytes[1] = 0x40;
	reset(f);
}

static uint32 op(const F *f)
{
	return f->word[22 + f->at] / 2048 % 8;
}

static uint64 length(const F *f)
{
	const uint32 *r = f->word;

	if (f->state == NACK || op(f) == 2) {
		return 1 + r[19] + 1 + r[18];
	}
	switch (op(f)) {
	case 6:
		return 1 + r[17] + 1 + r[16];
	case 1:
	case 3:
		return 9 * ((r[0] + 1) + (r[14] / 512 + 1) + (r[14] % 512 + 1));
	case 4:
		return r[0] + 1;
	default:
		return 1;
	}
}

static void begin(F *f, uint64 s)
{
	L(L01);
	uint32 clock = f->word[21];

	f->held = clock < 2097152;
	f->due = 0;
	if (!f->held) {
		uint64 n = length(f);
		uint64 whole = clock % 256 + 1;
		uint64 a = clock / 256 % 64;
		uint64 b = clock / 16384 % 64;
		uint64 src = sources[clock / 1048576 % 2];

		if (!b) {
			a = 0;
			b = 1;
		}
		uint64 numerator = n * (whole * b + a) * rates[f->config];
		uint64 denominator = src * b;

		f->due = s + (numerator + denominator - 1) / denominator;
	}
}

static void idle(F *f)
{
	f->state = IDLE;
	f->at = 0;
	f->moved = 0;
	f->due = 0;
	f->held = 0;
}

static void stop(F *f)
{
	if (f->chip) {
		part_output('p', f->chip);
	}
	f->chip = 0;
	f->reading = 0;
	f->busy = 0;
	f->addr = 0;
}

static void abort_bus(F *f)
{
	L(N01);
	stop(f);
	idle(f);
}

static void complete(F *f)
{
	L(E02);
	stop(f);
	f->word[8] |= 128;
	idle(f);
}

static void next(F *f, uint64 s)
{
	f->word[22 + f->at] |= 0x80000000U;
	f->moved = 0;
	if (f->at == 7) {
		abort_bus(f);
	} else {
		f->at++;
		begin(f, s);
	}
}

static void write_byte(F *f, uint32 data)
{
	if (!f->addr) {
		f->resp = !f->chip || f->reading;
		if (!f->resp) {
			part_output('w', data);
		}
		return;
	}
	f->addr = 0;
	uint32 address = data / 2;
	uint32 previous = f->chip;

	if (previous && address != previous) {
		part_output('p', previous);
	}
	f->chip = 0;
	f->reading = 0;
	f->resp = 1;
	if (address == A || address == B) {
		part_output('s', data);
		if (address != B || !f->refuses) {
			f->chip = address;
			f->reading = data % 2;
			f->resp = 0;
		} else if (address == previous) {
			part_output('p', address);
		}
	}
}

static void read_byte(F *f)
{
	uint32 data = 255;

	if (f->chip && f->reading) {
		part_output('r', f->chip);
		data = f->bytes[f->chip == B]++;
	}
	f->word[8] |= 16;
	if (f->word[6] & 1024) {
		f->word[96 + f->rx_r] = data;
		f->rx_r = (f->rx_r + 1) % 32;
	} else if (f->rx_n == 32) {
		f->word[8] |= 4;
	} else {
		f->word[96 + (f->rx_r + f->rx_n) % 32] = data;
		f->rx_n++;
	}
	f->moved++;
}

static void step(F *f, uint64 s)
{
	uint32 *cmd = &f->word[22 + f->at];

	if (f->state == NACK) {
		complete(f);
		return;
	}
	switch (op(f)) {
	case 6:
		f->word[8] |= 0x8200;
		f->busy = 1;
		f->addr = 1;
		next(f, s);
		return;
	case 1:
		if (!(f->word[6] & 1024) && !f->tx_n) {
			f->word[8] |= 64;
			abort_bus(f);
			return;
		}
		write_byte(f, f->word[64 + f->tx_r]);
		f->tx_r = (f->tx_r + 1) % 32;
		if (!(f->word[6] & 1024)) {
			f->tx_n--;
		}
		f->word[8] |= 16;
		f->moved++;
		if ((*cmd & 256) && f->resp != *cmd / 512 % 2) {
			f->word[8] |= 1024;
			*cmd |= 0x80000000U;
			if (f->busy) {
				f->state = NACK;
				f->at = 0;
				f->moved = 0;
				begin(f, s);
			} else {
				abort_bus(f);
			}
			return;
		}
		break;
	case 3:
		read_byte(f);
		break;
	case 2:
		complete(f);
		*cmd |= 0x80000000U;
		return;
	case 4:
		f->word[8] |= 8;
		*cmd |= 0x80000000U;
		idle(f);
		return;
	default:
		abort_bus(f);
		return;
	}
	if (f->moved >= *cmd % 256) {
		next(f, s);
	} else {
		begin(f, s);
	}
}

static std_bool advance(F *f, uint64 t)
{
	L(T01);
	while (f->state != IDLE && !f->held && f->due <= t) {
		step(f, f->due);
	}
	return notify_part(f);
}

static uint32 read_word(F *f, uint32 offset)
{
	if (offset == 8) {
		L(Q02);
		return f->resp + 16 * f->busy + 256 * f->rx_n + 49152 + 262144 * f->tx_n;
	}
	if (offset == 20) {
		L(Q03);
		return f->rx_r + 32 * ((f->rx_r + f->rx_n) % 32) +
			1024 * f->tx_r + 32768 * ((f->tx_r + f->tx_n) % 32);
	}
	if (offset == 28) {
		L(Q04);
		if (f->word[6] & 1024) {
			return 0;
		}
		uint32 data = 0;

		if (f->rx_n) {
			data = f->word[96 + f->rx_r];
			f->rx_r = (f->rx_r + 1) % 32;
			f->rx_n--;
		} else {
			f->word[8] |= 4096;
		}
		notify_part(f);
		return data;
	}
	if (offset >= 256 && offset < 512) {
		L(Q05);
		return f->word[offset / 4];
	}
	L(Q01);
	if (offset == 44) {
		return f->word[8] & f->word[10];
	}
	return offset < 512 ? f->word[offset / 4] : 0;
}

static void write_word(F *f, uint32 offset, uint32 v, uint64 t)
{
	if (mask(offset)) {
		L(W01);
		f->word[offset / 4] = v & mask(offset);
		if (offset == 4) {
			L(W02);
			if (v & 1024) {
				abort_bus(f);
			}
			if (v & 32) {
				L(G01);
				if ((v & 16) && f->state == IDLE) {
					f->at = 0;
					f->moved = 0;
					f->state = RUN;
					begin(f, t);
				}
			}
		} else if (offset == 24) {
			L(W03);
			if (v & 4096) {
				f->rx_r = 0;
				f->rx_n = 0;
			}
			if (v & 8192) {
				f->tx_r = 0;
				f->tx_n = 0;
			}
		} else if (offset == 84) {
			L(W07);
			if (f->held && (v & 2097152)) {
				begin(f, t);
			}
		}
	} else if (offset == 28) {
		L(W04);
		if (!(f->word[6] & 1024)) {
			if (f->tx_n < 32) {
				f->word[64 + (f->tx_r + f->tx_n) % 32] = v % 256;
				f->tx_n++;
			} else {
				f->word[8] |= 2048;
			}
		}
	} else if (offset >= 256 && offset < 384) {
		L(W05);
		f->word[offset / 4] = v % 256;
	} else if (offset == 36 || offset == 40 || (offset >= 88 && offset < 120)) {
		L(W06);
		if (offset == 36) {
			f->word[8] &= ~v;
		} else {
			f->word[offset / 4] = v & (offset == 40 ? 0x3ffffU : 0x80003fffU);
		}
	} else {
		L(W08);
	}
}

static uint64 due(const void *context)
{
	const F *f = context;

	return f->due ? f->due : PART_NO_CLOCK;
}

static uint64 formula(void *context, const PartEvent *event, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 offset = event->a;
	uint32 window = f->config == S3 ? 4096 : 512;

	(void)known;
	if (event->op == RESET) {
		reset(f);
		return 0;
	}
	if (event->op == REFUSE) {
		f->refuses = event->a != 0;
		return 0;
	}
	if (event->op == TICK) {
		advance(f, clock);
		L(T02);
		return f->due ? f->due - clock : PART_NO_CLOCK;
	}
	if (event->a >> 32 != 4 || offset % 4 || offset >= window) {
		L(A01);
		return UINT64_MAX;
	}
	if (event->op == READ) {
		return read_word(f, offset);
	}
	L(A02);
	uint64 before = f->due;
	std_bool changed = advance(f, clock);

	write_word(f, offset, event->b, clock);
	if (notify_part(f) || changed) {
		part_output('e', 0);
	}
	L(T02);
	if (before != f->due) {
		part_output('k', 0);
	}
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	for (uint32 n = 0; n < PART_COUNT(kept); n++) {
		part_x(to, "kept", f->word[kept[n] / 4]);
	}
	for (uint32 n = 0; n < 8; n++) {
		part_x(to, "cmd", f->word[22 + n]);
	}
	part_x(to, "raw", f->word[8]);
	part_x(to, "ena", f->word[10]);
	for (uint32 n = 0; n < 32; n++) {
		part_x(to, "tx", f->word[64 + n]);
		part_x(to, "rx", f->word[96 + n]);
	}
	part_x(to, "tx_r", f->tx_r);
	part_x(to, "rx_r", f->rx_r);
	part_x(to, "tx_n", f->tx_n);
	part_x(to, "rx_n", f->rx_n);
	part_x(to, "resp", f->resp);
	part_x(to, "busy", f->busy);
	part_x(to, "state", f->state);
	part_x(to, "at", f->at);
	part_x(to, "moved", f->moved);
	part_x(to, "due", f->due);
	part_x(to, "held", f->held);
	part_x(to, "addr", f->addr);
	part_x(to, "chip", f->chip ? f->chip + 1 : 0);
	part_x(to, "reading", f->reading);
	part_x(to, "irq", f->irq);
}

static uint64 indexed(const PartX *saved, const char *name, uint32 index)
{
	char field[24];

	snprintf(field, sizeof(field), "%s[%u]", name, index);
	return part_value(saved, field);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	(void)clock;
	uint64 raw = part_value(saved, "raw");
	uint64 ena = part_value(saved, "ena");
	uint64 tx = part_value(saved, "tx_n");
	uint64 rx = part_value(saved, "rx_n");
	uint64 state = part_value(saved, "state");
	uint64 at = part_value(saved, "at");
	uint64 moved = part_value(saved, "moved");
	uint64 held = part_value(saved, "held");
	uint64 deadline = part_value(saved, "due");
	uint64 busy = part_value(saved, "busy");
	uint64 addr = part_value(saved, "addr");
	uint64 chip = part_value(saved, "chip");
	uint64 reading = part_value(saved, "reading");
	uint64 irq = part_value(saved, "irq");

	for (uint32 n = 0; n < PART_COUNT(kept); n++) {
		PART_CHECK(!(indexed(saved, "kept", n) & ~(uint64)mask(kept[n])), "C01");
	}
	for (uint32 n = 0; n < 8; n++) {
		PART_CHECK(!(indexed(saved, "cmd", n) & ~0x80003fffULL), "C01");
	}
	for (uint32 n = 0; n < 32; n++) {
		PART_CHECK(indexed(saved, "tx", n) <= 255 && indexed(saved, "rx", n) <= 255, "C01");
	}
	PART_CHECK(tx <= 32 && rx <= 32 && part_value(saved, "tx_r") < 32 && part_value(saved, "rx_r") < 32, "C01");
	PART_CHECK(raw <= 0x3ffff && ena <= 0x3ffff && state <= NACK && at < 8 && moved <= 255 && chip <= 128, "C01");
	PART_CHECK(part_value(saved, "resp") <= 1 && busy <= 1 && held <= 1 && addr <= 1 && reading <= 1 && irq <= 1, "C01");
	uint32 want = wm(indexed(saved, "kept", 4), rx, tx);

	PART_CHECK((raw & want) == want, "C02");
	PART_CHECK(irq == ((raw & ena) != 0), "C03");
	PART_CHECK(state != IDLE || (!deadline && !at && !moved && !held), "C04");
	PART_CHECK(state == IDLE || (held + (deadline != 0) == 1), "C04");
	PART_CHECK(state != NACK || busy, "C05");
	PART_CHECK(busy || (!chip && !addr), "C05");
	PART_CHECK(chip || !reading, "C05");
	PART_CHECK(state == RUN || !moved, "C06");
	PART_CHECK(!chip || chip == A + 1 || chip == B + 1, "C07");
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 offsets[] = {0, 4, 8, 20, 24, 28, 32, 36, 40, 44, 56, 64, 68, 72, 76, 84, 248, 256, 384, 508};
	static const uint32 controls[] = {0x30, 0x30, 0x30, 0x30, 0x10, 0x400, 0x430, 0x20};
	static const uint32 commands[] = {
		START, START, SEND, SEND | 1, SEND | 0x101, SEND | 0x302, SEND | 3, GET, GET | 1,
		GET | 2, GET | 0x401, GET | 33, END, STOP, 0, 0x2800, 0x3800
	};
	static const uint32 data[] = {64, 65, 66, 67, 68, 70, 0, 0xff};
	static const uint32 fifo[] = {0, 0x408b, 0x4001, 0x4000, 0x2000, 0x1000, 0x400, 0x4400};
	static const uint32 clocks[] = {0, 0x200000, 0x200000, 0x300000, 0x208101, 0x200300, 0x3fffff};
	const F *f = context;
	uint32 choice = part_random(random, 100);
	uint32 value = part_random(random, UINT32_MAX);
	uint32 offset = PART_PICK(random, offsets);

	if (choice < 12) {
		return (PartEvent){READ, WORD(offset), 0};
	}
	if (choice < 17) {
		return (PartEvent){READ, WORD(28), 0};
	}
	if (choice < 20) {
		uint32 size = part_random(random, 9);

		offset = part_random(random, 520);
		return (PartEvent){WRITE, ACCESS(offset, size), value};
	}
	if (choice < 35) {
		return (PartEvent){WRITE, WORD(28), PART_PICK(random, data)};
	}
	if (choice < 50) {
		uint32 n = part_random(random, 3) ? f->at + part_random(random, 3) : part_random(random, 8);

		return (PartEvent){WRITE, WORD(CMD(n % 8)), PART_PICK(random, commands)};
	}
	if (choice < 62) {
		return (PartEvent){WRITE, WORD(4), PART_PICK(random, controls)};
	}
	if (choice < 68) {
		return (PartEvent){WRITE, WORD(24), PART_PICK(random, fifo)};
	}
	if (choice < 74) {
		return (PartEvent){WRITE, WORD(84), PART_PICK(random, clocks)};
	}
	if (choice < 82) {
		return (PartEvent){WRITE, WORD(choice < 78 ? 36 : 40), value};
	}
	if (choice < 90) {
		return (PartEvent){WRITE, WORD(offset), value};
	}
	if (choice < 93) {
		return (PartEvent){REFUSE, value & 1, 0};
	}
	return (PartEvent){choice == 99 ? RESET : TICK, 0, 0};
}

#define W(offset, value) {0, {WRITE, WORD(offset), value}, 0, NULL}
#define R(offset, value) {0, {READ, WORD(offset), 0}, value, ""}
#define BAD(op, offset, size) {0, {op, ACCESS(offset, size), 1}, -1, ""}
#define T(wait, interval, outputs) {wait, {TICK, 0, 0}, interval, outputs}
#define Z {0, {RESET, 0, 0}, 0, NULL}
#define GO W(4, 0x30)
#define D(value) W(28, value)
#define C(n, value) W(CMD(n), value)

static PartStep f01_c3[140];
static PartStep f01_s3[1036];
static PartStep f02[256];
static PartStep f08[80];
static PartStep f11[2][7][12];

static void fill_scripts(void)
{
	for (uint32 board = 0; board < 2; board++) {
		PartStep *steps = board == S3 ? f01_s3 : f01_c3;
		uint32 window = board == S3 ? 4096 : 512;
		uint32 k = 0;

		steps[k++] = (PartStep)D(123);
		steps[k++] = (PartStep)Z;
		steps[k++] = (PartStep)BAD(READ, 0, 0);
		steps[k++] = (PartStep)BAD(WRITE, 0, 1);
		steps[k++] = (PartStep)BAD(READ, 0, 2);
		steps[k++] = (PartStep)BAD(WRITE, 0, 3);
		steps[k++] = (PartStep)BAD(READ, 0, 8);
		steps[k++] = (PartStep)BAD(WRITE, 1, 4);
		steps[k++] = (PartStep)BAD(READ, -4, 4);
		steps[k++] = (PartStep)BAD(WRITE, window, 4);
		steps[k++] = (PartStep)BAD(READ, window, 4);
		steps[k++] = (PartStep)T(0, -1, "");
		for (uint32 offset = 0; offset < window; offset += 4) {
			steps[k++] = (PartStep)R(offset, PART_ANY);
		}
		TEST_CHECK(k == 12 + window / 4);
	}
	uint32 k = 0;

	for (uint32 offset = 0; offset < 512; offset += 4) {
		f02[k++] = (PartStep)W(offset, UINT32_MAX);
		f02[k++] = (PartStep)R(offset, mask(offset) ? mask(offset) : PART_ANY);
	}
	TEST_CHECK(k == PART_COUNT(f02));
	k = 0;
	for (uint32 n = 0; n < 33; n++) {
		f08[k++] = (PartStep)D(n + 1);
	}
	f08[k++] = (PartStep)R(32, 0x802);
	f08[k++] = (PartStep)W(24, 0x2000);
	f08[k++] = (PartStep)C(0, GET | 33);
	f08[k++] = (PartStep)C(1, STOP);
	f08[k++] = (PartStep)GO;
	f08[k++] = (PartStep)T(33 * 108 + 72, -1, "");
	f08[k++] = (PartStep)R(32, 0x896);
	for (uint32 n = 0; n < 32; n++) {
		f08[k++] = (PartStep)R(28, 255);
	}
	f08[k++] = (PartStep)R(28, 0);
	f08[k++] = (PartStep)R(32, 0x1896);
	f08[k++] = (PartStep)R(20, 0);
	f08[k++] = (PartStep)W(36, UINT32_MAX);
	f08[k++] = (PartStep)C(0, SEND | 1);
	f08[k++] = (PartStep)GO;
	f08[k++] = (PartStep)T(108, -1, "");
	f08[k++] = (PartStep)R(32, 64);
	TEST_CHECK(k == PART_COUNT(f08));
	/* Start each kind of step with a chip already selected. */
	static const uint32 commands[] = {START, SEND | 2, GET | 2, STOP, END, 0, SEND | 0x301};

	for (uint32 z = 0; z < 2; z++) {
		for (uint32 n = 0; n < PART_COUNT(commands); n++) {
			PartStep *steps = f11[z][n];

			steps[0] = (PartStep)D(64);
			steps[1] = (PartStep)D(12);
			steps[2] = (PartStep)C(0, START);
			steps[3] = (PartStep)C(1, SEND | 1);
			steps[4] = (PartStep)C(2, commands[n]);
			steps[5] = (PartStep)C(3, STOP);
			steps[6] = (PartStep)GO;
			steps[7] = (PartStep)T(180, PART_ANY, "s64");
			steps[8] = (PartStep)T(n == 6 ? 108 : 0, PART_ANY, n == 6 ? "w12" : "");
			steps[9] = z ? (PartStep)Z : (PartStep)W(4, 0x400);
			steps[9].outputs = z ? "p32" : "p32 k0";
			steps[10] = (PartStep)T(1, -1, "");
			steps[11] = (PartStep)R(8, z || n == 6 ? 0xc000 : 0x4c000);
		}
	}
}

/* A divider of 2 + 1/2, with 160 or 40 SCLK counts in one bit. */
static const PartStep f03[] = {
	W(84, 0x208101), W(0, 79), W(56, 78), D(64), D(1), D(2), D(3),
	C(0, START), C(1, SEND | 0x104), C(2, STOP), W(40, 128), GO,
	T(179, 1, ""), T(1, 14400, ""), T(14400, 14400, "s64"), T(14400, 14400, "w1"),
	T(14400, 14400, "w2"), T(14400, 180, "w3"), T(180, -1, "p32 i1"),
	R(44, 128), R(32, 0x8292), R(8, 0xc000), R(20, 0x21000), W(36, 128),
	W(0, 19), W(56, 18), D(64), D(4), D(5), D(6), GO,
	T(180, 3600, ""), T(3600, 3600, "s64"), T(3600, 3600, "w4"),
	T(3600, 3600, "w5"), T(3600, 180, "w6"), T(180, -1, "p32 i1")
};

static const PartStep f03_s3[] = {
	W(84, 0x208101), W(0, 79), W(56, 78), D(64), D(1), D(2), D(3),
	C(0, START), C(1, SEND | 0x104), C(2, STOP), GO,
	T(270, 21600, ""), T(21600, 21600, "s64"), T(21600, 21600, "w1"),
	T(21600, 21600, "w2"), T(21600, 270, "w3"), T(270, -1, "p32"),
	W(0, 19), W(56, 18), D(64), D(4), D(5), D(6), GO,
	T(270, 5400, ""), T(5400, 5400, "s64"), T(5400, 5400, "w4"),
	T(5400, 5400, "w5"), T(5400, 270, "w6"), T(270, -1, "p32")
};

static const PartStep f04[] = {
	D(64), D(5), D(65), C(0, START), C(1, SEND | 0x102), C(2, START), C(3, SEND | 0x101),
	C(4, GET | 5), C(5, GET | 0x401), C(6, STOP), GO,
	T(72, 108, ""), T(108, 108, "s64"), T(108, 72, "w5"), T(72, 108, ""),
	T(108, 108, "s65"), T(108, 108, "r32"), T(108, 108, "r32"), T(108, 108, "r32"),
	T(108, 108, "r32"), T(108, 108, "r32"), T(108, 72, "r32"), T(72, -1, "p32"),
	R(8, 0xc600), R(28, 128), R(28, 129), R(28, 130), R(28, 131), R(28, 132), R(28, 133)
};

static const PartStep f05[] = {
	D(70), D(8), C(0, START), C(1, SEND | 0x102), C(2, STOP), W(40, 0x400), GO,
	T(180, 72, "i1"), R(8, 0x4c011), R(CMD(1), 0x80000902), T(71, 1, ""), T(1, -1, ""),
	R(32, 0x8692), W(36, UINT32_MAX), W(24, 0x2000), D(68), D(9), C(1, SEND | 2), GO,
	T(288, 72, ""), T(72, -1, ""), R(32, 0x8292), R(8, 0xc001),
	D(64), C(1, SEND | 0x301), GO, T(180, 72, "s64 i1"), T(72, -1, "p32"),
	Z, D(2), C(0, SEND | 0x101), GO, T(108, -1, ""), R(32, 0x412),
	D(66), C(0, START), C(1, SEND | 0x101), C(2, START), C(3, SEND | 0x101), D(67), GO,
	T(180, 72, "s66"), {0, {REFUSE, 1, 0}, 0, ""}, T(180, 72, "s67 p33"), T(72, -1, "")
};

static const PartStep f06[] = {
	D(64), D(1), D(2), D(3), D(4), D(5), D(6), D(7), D(8), D(9), D(10), D(11), D(12),
	D(13), D(14), D(15), D(16), D(17), D(18), D(19), D(20), D(21), D(22), D(23), D(24),
	D(25), D(26), D(27), D(28), D(29), D(30), D(31), C(0, START), C(1, SEND | 0x120), C(2, END), GO,
	T(72 + 32 * 108, 4, "s64 w1 w2 w3 w4 w5 w6 w7 w8 w9 w10 w11 w12 w13 w14 w15 w16 "
		"w17 w18 w19 w20 w21 w22 w23 w24 w25 w26 w27 w28 w29 w30 w31"),
	T(4, -1, ""), R(32, 0x821a), R(8, 0xc010),
	D(32), D(33), D(34), D(35), D(36), D(37), D(38), D(39), D(40), C(0, SEND | 0x109), C(1, STOP), GO,
	T(9 * 108 + 72, -1, "w32 w33 w34 w35 w36 w37 w38 w39 w40 p32"), R(32, 0x829a)
};

static const PartStep f07[] = {
	D(64), D(65), D(66), C(0, START), C(1, SEND | 1), C(2, START), C(3, SEND | 1),
	C(4, START), C(5, SEND | 1), C(6, STOP), GO,
	T(180, 72, "s64"), T(180, 72, "s65"), T(180, 72, "p32 s66"), T(72, -1, "p33"),
	D(64), D(65), D(66), D(67), C(6, START), C(7, SEND | 1), GO,
	T(4 * 180, -1, "s64 s65 p32 s66 s67 p33")
};

static const PartStep f09[] = {
	W(40, 3), R(44, 2), W(36, 2), R(32, 2), D(1), D(2), D(3), D(4), W(36, 2), R(32, 0),
	W(24, 0x4001), C(0, GET | 2), C(1, STOP), GO, T(216, 72, "i1"), W(36, 1), R(44, 1),
	R(28, 255), W(36, 1), R(44, 0), T(72, -1, ""), W(24, 0x6001), R(44, 0),
	W(24, 0x408b), R(44, 2), W(24, 0), W(36, 2), R(44, 0)
};

static const PartStep f10[] = {
	D(1), W(0x100, 0x141), W(0x104, 0x142), W(0x180, 0x42), R(0x180, 0), R(0x100, 65),
	W(24, 0x400), D(9), R(28, 0), C(0, START), C(1, SEND | 1), C(2, GET | 2), C(3, STOP),
	GO, T(468, -1, "s65 r32 r32 p32"), R(0x180, 128), R(0x184, 129), R(20, 0x10442),
	R(8, 0x4c000), R(28, 0), R(32, 0x8292), W(24, 0x1000), R(20, 0x10400),
	W(24, 0x2000), R(20, 0), R(0x180, 128), R(0x104, 66)
};

static const PartStep f12[] = {
	W(84, 0), C(0, START), C(1, SEND | 1), C(2, STOP), D(64), GO,
	T(1000, -1, ""), W(84, 0x300000), T(164, 1, ""), T(1, 247, ""),
	W(84, 0), T(247, -1, "s64"), W(84, 0x200100), T(72, -1, "p32"),
	W(84, 0x20c100), GO, T(96, 144, ""), T(144, -1, "")
};

static const PartStep f13[] = {
	D(64), C(0, START), C(1, SEND), C(2, GET), C(3, GET), C(4, GET), C(5, GET), C(6, GET), C(7, GET),
	GO, T(72 + 7 * 108, -1, "s64 p32"), R(8, 0xc600), R(CMD(7), 0x80001800),
	C(0, 0x2800), GO, T(4, -1, ""), R(CMD(0), 0x2800),
	C(0, 0x3800), GO, T(4, -1, ""), C(0, 0), GO, T(4, -1, ""),
	D(64), C(0, START), C(1, SEND | 2), GO, T(288, -1, "s64 p32"), R(32, 0x8252)
};

static const PartStep f14[] = {
	C(0, START), C(1, STOP), W(4, 0x20), T(1, -1, ""), W(4, 0x20), GO,
	T(50, 22, ""), GO, T(22, 72, ""), GO, T(72, -1, ""),
	C(0, START), GO, T(72, 72, ""), W(4, 0x430), T(72, 72, ""), T(72, -1, ""),
	W(40, 0x1000), {0, {READ, WORD(28), 0}, 0, "i1"}, W(36, 0x1000), W(40, 2), Z
};

static const PartStep f15[] = {
	D(64), D(9), C(0, START), C(1, SEND | 2), C(2, STOP), W(40, 0x80), GO,
	T(300, 132, "s64"), T(300, -1, "w9 p32 i1"), W(36, 0x80), D(64), D(9), GO,
	{540, {READ, WORD(8), 0}, 0x8c000, ""},
	{0, {WRITE, WORD(36), 0x80}, 0, "s64 w9 p32 i1 i0 e0 k0"},
	T(0, -1, ""), R(44, 0), W(0x200, 42), R(0x200, 0), R(0xffc, 0)
};

static const PartStep polled[] = {
	W(40, 2), R(44, 2), W(36, 2), W(24, 0), W(36, 2), R(44, 0),
	C(0, START), C(1, STOP), W(40, 128), GO, T(45, 45, ""), T(45, -1, ""), R(44, 128)
};

static std_bool writing(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->state == RUN && op(f) == 1 && f->moved && f->chip;
}

static std_bool reading(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->state == RUN && op(f) == 3 && f->moved && f->reading;
}

static std_bool stopping(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->state == RUN && op(f) == 2 && f->chip;
}

static std_bool ended(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->state == IDLE && f->chip && (f->word[8] & 8);
}

static std_bool nack(const void *context, const PartEvent *last, uint64 clock)
{
	(void)last;
	(void)clock;
	return ((const F *)context)->state == NACK;
}

static std_bool waiting(const void *context, const PartEvent *last, uint64 clock)
{
	(void)last;
	(void)clock;
	return ((const F *)context)->held;
}

static std_bool high(const void *context, const PartEvent *last, uint64 clock)
{
	(void)last;
	(void)clock;
	return ((const F *)context)->irq;
}

static std_bool repeated(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->addr && f->chip;
}

static std_bool initial(const void *context)
{
	const F *f = context;

	return !f->busy && !f->irq && !f->word[10] && f->state == IDLE && wm(f->word[6], f->rx_n, f->tx_n);
}

static std_bool active(const void *context)
{
	const F *f = context;

	return f->state == RUN && f->due;
}

static std_bool selected(const void *context)
{
	return ((const F *)context)->chip != 0;
}

static std_bool stopped(const void *context)
{
	return ((const F *)context)->state == IDLE;
}

static std_bool missing_ack(const void *context)
{
	return ((const F *)context)->state == NACK;
}

static void reentrant(void)
{
	World *w = open_world(C3, FALSE);
	static const PartStep setup[] = {
		D(64), D(12), C(0, START), C(1, SEND | 2), C(2, STOP), GO
	};
	const PartEvent tick = {TICK, 0, 0};

	for (uint32 n = 0; n < PART_COUNT(setup); n++) {
		TEST_CHECK(!call(w, &setup[n].event, 0));
	}
	w->chips[0].listener = w->controller;
	TEST_CHECK(call(w, &tick, 288) == PART_NO_CLOCK);
	PartX *saved = part_save(w);

	TEST_CHECK(!part_value(saved, "busy") && !part_value(saved, "chip"));
	TEST_CHECK(!part_value(saved, "due") && part_value(saved, "state") == IDLE);
	part_free(saved);
	close_world(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 4, 80, 300, 20000};
	static const char *const each[] = {"kept", "cmd", "tx", "rx", NULL};
	static const PartMoment moments[] = {
		{"Writing", writing}, {"Reading", reading}, {"Before STOP", stopping}, {"END", ended},
		{"NACK", nack}, {"Clock off", waiting}, {"Interrupt high", high}, {"Repeated START", repeated}
	};
	static const PartBad bad[] = {
		{"C01", "tx_n", 33, initial}, {"C01", "rx_n", 33, initial}, {"C01", "cmd[0]", 0x4000, initial},
		{"C01", "kept[1]", 0x20, initial}, {"C02", "raw", 0, initial}, {"C03", "irq", 1, initial},
		{"C04", "due", 1, stopped}, {"C04", "held", 1, active}, {"C04", "due", 0, active},
		{"C05", "busy", 0, missing_ack}, {"C05", "addr", 1, initial}, {"C05", "reading", 1, initial},
		{"C06", "moved", 1, missing_ack}, {"C07", "chip", WHOLE + 1, selected}
	};
	static const PartNeedless needless[] = {
		{"limit kept", "only the defined bits take effect"},
		{"limit cmd", "the operation and count are masked"},
		{"limit raw", "only interrupt bits are used"}, {"limit ena", "only interrupt bits are used"},
		{"limit tx_n", "the write position wraps"}, {"limit rx_n", "the read position wraps"},
		{"limit state", "only the three named states have a meaning"},
		{"limit chip", "the lookup checks the address"},
		{"refuse reserved I#C register bits", "reserved bits affect readback"},
		{"refuse reserved I#C command bits", "reserved bits affect readback"},
		{"refuse missing I#C watermark", "a request could be lost"},
		{"refuse I#C interrupt disagrees with status", "the line would differ from the controller"},
		{"refuse inconsistent I#C deadline", "a step could be lost"},
		{"refuse inconsistent I#C bus", "a chip could be left selected"},
		{"refuse I#C bytes outside a command", "the count is meaningful only during a command"},
		{"refuse missing I#C chip", "the lookup handles a missing chip"}
	};
	static const PartScript scripts[] = {
		PART_SLOW_SCRIPT("F01 C3", C3, f01_c3), PART_SLOW_SCRIPT("F01 S3", S3, f01_s3),
		PART_SLOW_SCRIPT("F02 C3", C3, f02), PART_SLOW_SCRIPT("F02 S3", S3, f02),
		PART_SCRIPT("F03 C3", C3, f03), PART_SCRIPT("F03 S3", S3, f03_s3),
		PART_SCRIPT("F04", C3, f04), PART_SCRIPT("F05", C3, f05), PART_SCRIPT("F06", C3, f06),
		PART_SCRIPT("F07", C3, f07), PART_SCRIPT("F08", C3, f08), PART_SCRIPT("F09", C3, f09),
		PART_SCRIPT("F10", C3, f10),
		PART_SCRIPT("F11 FSM START", C3, f11[0][0]), PART_SCRIPT("F11 reset START", C3, f11[1][0]),
		PART_SCRIPT("F11 FSM WRITE", C3, f11[0][1]), PART_SCRIPT("F11 reset WRITE", C3, f11[1][1]),
		PART_SCRIPT("F11 FSM READ", C3, f11[0][2]), PART_SCRIPT("F11 reset READ", C3, f11[1][2]),
		PART_SCRIPT("F11 FSM STOP", C3, f11[0][3]), PART_SCRIPT("F11 reset STOP", C3, f11[1][3]),
		PART_SCRIPT("F11 FSM END", C3, f11[0][4]), PART_SCRIPT("F11 reset END", C3, f11[1][4]),
		PART_SCRIPT("F11 FSM unknown", C3, f11[0][5]), PART_SCRIPT("F11 reset unknown", C3, f11[1][5]),
		PART_SCRIPT("F11 FSM NACK", C3, f11[0][6]), PART_SCRIPT("F11 reset NACK", C3, f11[1][6]),
		PART_SCRIPT("F12", C3, f12), PART_SCRIPT("F13", C3, f13), PART_SCRIPT("F14", C3, f14),
		PART_SCRIPT("F15", S3, f15), PART_SCRIPT("No line", POLLED, polled)
	};
	const PartCheck check = {
		.name = "esp32-i2c", .state = model->state, .configs = 3, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .needless = needless, .needless_count = PART_COUNT(needless),
		.more = reentrant
	};

	fill_scripts();
	return part_check_main(&check, argc, argv);
}
