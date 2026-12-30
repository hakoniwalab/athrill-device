/* docs/design/state/esp32-adc.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "test_check.h"

#include <stdlib.h>
#include <string.h>

enum { C3, S3, C3_FAST, S3_FAST, POLLED };
enum { READ, WRITE, TICK, RESET, VOLTAGE };
#define BASE 0x60040000U
#define ACCESS(offset, size) ((uint32)(offset) | ((uint64)(size) << 32))
#define WORD(offset) ACCESS(offset, 4)
#define LINES(X) X(Z01) X(A01) X(A02) X(Q01) X(W01) X(W02) X(W03) X(W04) X(G01) X(T01) X(I01) X(T02)
PART_LINES(LINES);

static std_bool sens(unsigned config)
{
	return config == S3 || config == S3_FAST;
}

static const AthrillDeviceModelOps *model(unsigned config)
{
	return sens(config) ? &athrill_device_esp32s3_sens_adc_model : &athrill_device_esp32c3_saradc_model;
}

static uint64 speed(unsigned config)
{
	return config == C3_FAST || config == S3_FAST ? 240000000 : 160000000;
}

static uint32 window(unsigned config)
{
	return sens(config) ? 0x40 : 0x400;
}

static const uint32 initial[] = {
	275000, 0, 550000, 825000, 1100000, 825000, 0, 0, 0, 1100000,
	825000, 0, 0, 0, 0, 0, 0, 0, 0, 550000
};

typedef struct {
	void *adc;
	unsigned config;
	uint64 clock;
	AthrillDeviceNode node;
	uint32 voltage[20];
	std_bool reenter;
} World;

static sint32 reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	*base = BASE;
	*size = window(((World *)context)->config);
	return index ? -1 : 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	World *w = context;

	*data = context;
	if (!strcmp(name, "athrill,clock-frequencies")) {
		*size = sens(w->config) ? 4 : 8;
	} else if (!strcmp(name, "interrupts") && w->config != POLLED && !sens(w->config)) {
		*size = 4;
	} else if (!strcmp(name, "athrill,full-scale-microvolt") && w->config == C3_FAST) {
		*size = 16;
	} else {
		return -1;
	}
	return 0;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	World *w = context;

	if (!strcmp(name, "athrill,full-scale-microvolt") && index < 4) {
		*value = 700001 + 400000 * index;
		return 0;
	}
	if (strcmp(name, "athrill,clock-frequencies") || index >= 2) {
		return -1;
	}
	*value = sens(w->config) ? 17500000 : index ? 240000000 : 80000000;
	return 0;
}

static uint64 clock_now(void *context)
{
	part_touch();
	return ((World *)context)->clock;
}

static uint64 rate(void *context)
{
	return speed(((World *)context)->config);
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

	TEST_CHECK(line.value == 7 && !sens(w->config) && w->config != POLLED);
	part_output('i', high);
	if (w->reenter) {
		const AthrillDeviceMmioOps *mmio = model(w->config)->mmio;
		uint64 value;

		w->reenter = FALSE;
		TEST_CHECK(high && !mmio->read(w->adc, BASE + 0x48, 4, &value) && value == 0xc0000000);
		TEST_CHECK(!mmio->read(w->adc, BASE + 0x2c, 4, &value) && value == 1024);
		TEST_CHECK(!mmio->read(w->adc, BASE + 0x30, 4, &value) && value == 3072);
		TEST_CHECK(!mmio->write(w->adc, BASE + 0x4c, 4, 0xc0000000));
	}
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
}

static sint32 voltage(void *context, uint32 channel, uint32 *value)
{
	World *w = context;

	TEST_CHECK(channel < PART_COUNT(w->voltage));
	part_output('v', channel);
	*value = w->voltage[channel];
	return channel == 3 ? -1 : 0;
}

static sint32 input(void *context, uint32 slot, uint32 *channel,
	const AthrillDeviceAnalogInputOps **ops, void **instance)
{
	static const AthrillDeviceAnalogInputOps source = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(source), voltage
	};
	World *w = context;

	if (slot >= (sens(w->config) ? 20U : 6U)) {
		return 1;
	}
	*channel = slot;
	*ops = slot == 1 ? NULL : &source;
	*instance = slot == 1 ? NULL : w;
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
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources), .get_interrupt = interrupt,
		.request_tick = wake, .get_analog_channel = input
	};
	World *w = calloc(1, sizeof(*w));
	const AthrillDeviceModelOps *ops = model(config);

	(void)restoring;
	TEST_CHECK(w);
	w->config = config;
	memcpy(w->voltage, initial, sizeof(initial));
	w->node = (AthrillDeviceNode){.path = "/adc", .ops = &node, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};

	TEST_CHECK(!ops->create(&create, &w->adc));
	TEST_CHECK(!ops->connect(w->adc, &connect));
	TEST_CHECK(!ops->reset(w->adc));
	return w;
}

static void close_world(void *world)
{
	World *w = world;

	model(w->config)->destroy(w->adc);
	free(w);
}

static void *instance(void *world)
{
	return ((World *)world)->adc;
}

static void carry(void *from, void *to)
{
	World *a = from;
	World *b = to;

	memcpy(b->voltage, a->voltage, sizeof(a->voltage));
}

static uint64 call(void *world, const PartEvent *event, uint64 clock)
{
	World *w = world;
	const AthrillDeviceModelOps *ops = model(w->config);
	uint64 address = BASE + (int32_t)event->a;
	uint32 size = event->a >> 32;
	uint64 value;
	AthrillDeviceTickResult tick = {0};

	w->clock = clock;
	switch (event->op) {
	case READ:
		return ops->mmio->read(w->adc, address, size, &value) ? UINT64_MAX : value;
	case WRITE:
		return (uint64)ops->mmio->write(w->adc, address, size, event->b);
	case VOLTAGE:
		w->voltage[event->a] = event->b;
		return 0;
	case RESET:
		return (uint64)ops->reset(w->adc);
	default:
		TEST_CHECK(!ops->tick(w->adc, clock, &tick) && tick.can_skip && tick.contract == ATHRILL_DEVICE_TICK_DEADLINE);
		return tick.next_event_interval;
	}
}

/* F uses a register image indexed by byte offset. The inputs belong to P. */
typedef struct {
	unsigned config;
	uint32 word[0x400 / 4], voltage[20];
	uint32 raw, ena, data[2], done[2], chan[2], att[2], irq;
	uint64 due[2];
	std_bool unread[2];
} F;

static uint32 mask(const F *f, uint32 offset)
{
	if (sens(f->config)) {
		switch (offset) {
		case 0:
			return 3U << 28 | 0x1ffU << 18 | 255;
		case 8:
			return 255U << 24;
		case 0xc:
		case 0x30:
			return UINT32_MAX << 17;
		case 0x10:
			return 1U << 31;
		case 0x14:
		case 0x18:
		case 0x38:
			return UINT32_MAX;
		case 0x1c:
			return 0xffffU << 16 | 127;
		case 0x20:
			return UINT32_MAX >> 4;
		case 0x24:
			return 3U << 29 | 0x1ffU << 18 | 3U << 16 | 255;
		case 0x2c:
			return ~7U;
		case 0x34:
			return 15U << 28;
		case 0x3c:
			return 7U << 29;
		default:
			return 0;
		}
	}
	switch (offset) {
	case 0:
		return 3U << 30 | 3U << 27 | 1U << 23 | 0x7ffU << 7 | 0x43;
	case 4:
		return 0x1ffffffU & ~(1U << 11);
	case 8:
		return 63U << 26;
	case 0xc:
	case 0x18:
	case 0x1c:
		return 0xffffff;
	case 0x20:
		return UINT32_MAX << 23;
	case 0x24:
		return 0x1fff & ~3U;
	case 0x28:
		return 1U << 31 | 255U << 18;
	case 0x34:
	case 0x38:
		return 0x7fffffff & ~16U;
	case 0x3c:
		return 3U << 30 | 1U << 27;
	case 0x50:
		return 3U << 30 | 65535;
	case 0x54:
		return (1U << 23) - 1;
	case 0x58:
		return 1023U << 13;
	case 0x5c:
		return 65535;
	case 0x60:
		return 131071;
	case 0x3fc:
		return UINT32_MAX;
	default:
		return 0;
	}
}

static void reset(F *f)
{
	L(Z01);
	F fresh = {.config = f->config};

	memcpy(fresh.voltage, f->voltage, sizeof(f->voltage));
	if (sens(f->config)) {
		fresh.word[0] = 2 | 1U << 18 | 1U << 29;
		fresh.word[0x18 / 4] = 10 | 10U << 16;
		fresh.word[0x1c / 4] = 10U << 16;
		fresh.word[0x20 / 4] = 0x7338f3;
		fresh.word[0x24 / 4] = 2 | 1U << 16 | 1U << 18 | 1U << 30;
		fresh.word[0x2c / 4] = 0x7020200;
		fresh.word[0x14 / 4] = UINT32_MAX;
		fresh.word[0x38 / 4] = UINT32_MAX;
	} else {
		fresh.word[0] = 0x40038240;
		fresh.word[1] = 0xa1fe;
		fresh.word[3] = 0xff0808;
		fresh.word[0x20 / 4] = 0x1a000000;
		fresh.word[0x24 / 4] = 0x900;
		fresh.word[0x28 / 4] = 0x3740000;
		fresh.word[0x34 / 4] = 0x3ffed;
		fresh.word[0x38 / 4] = 0x3ffed;
		fresh.word[0x50 / 4] = 255;
		fresh.word[0x54 / 4] = 4;
		fresh.word[0x58 / 4] = 0x18000;
		fresh.word[0x5c / 4] = 0x4002;
		fresh.word[0x60 / 4] = 0x8000;
		fresh.word[0x3fc / 4] = 0x2007171;
	}
	if (f->irq && f->config != POLLED) {
		part_output('i', 0);
	}
	*f = fresh;
}

static void start(void *context, unsigned config)
{
	F *f = context;

	f->config = config;
	memcpy(f->voltage, initial, sizeof(initial));
	reset(f);
}

static uint64 length(const F *f, uint32 u)
{
	uint64 numerator = 25 * speed(f->config);
	uint64 denominator = 17500000;
	uint32 div = f->word[9 * u] % 256;

	if (!sens(f->config)) {
		div = f->word[0] / 128 % 256;
		uint32 d = f->word[0x54 / 4];

		denominator = 80000000;
		if (d / (1U << 21) == 1) {
			uint32 a = d / 16384 % 64;
			uint32 b = d / 256 % 64;

			denominator = 240000000;
			numerator *= 1 + d % 256;
			if (a) {
				numerator = numerator * a + 25 * speed(f->config) * b;
				denominator *= a;
			}
		}
	}
	numerator *= div < 2 ? 2 : div;
	return (numerator + denominator - 1) / denominator;
}

static void begin(F *f, uint32 u, uint32 channel, uint32 attenuation, uint64 now)
{
	L(G01);
	f->chan[u] = channel;
	f->att[u] = attenuation;
	f->done[u] = 0;
	f->due[u] = now + length(f, u);
	if (f->due[u] < now) {
		f->due[u] = UINT64_MAX;
	}
}

static uint32 code(const F *f, uint32 u)
{
	static const uint32 full[] = {1100000, 1466667, 2200000, 4400000};
	uint32 c = f->chan[u];
	std_bool s3 = sens(f->config);
	uint32 slot = c + u * (s3 ? 10 : 5);
	uint32 uv = 0;
	std_bool inverted = s3 ? (f->word[9 * u] >> (28 + u)) & 1 : (f->word[1] >> (9 + u)) & 1;

	if (c < (s3 ? 10U : u ? 1U : 5U) && slot != 1) {
		part_output('v', slot);
		if (slot != 3) {
			uv = f->voltage[slot];
		}
	}
	uint32 span = f->config == C3_FAST ? 700001 + 400000 * f->att[u] : full[f->att[u]];
	uint32 reading = uv >= span ? 4095 : (uint64)uv * 4096 / span;

	return inverted ? 4095 - reading : reading;
}

static std_bool line(F *f)
{
	L(I01);
	uint32 level = (f->raw & f->ena) != 0;

	if (level == f->irq) {
		return FALSE;
	}
	f->irq = level;
	if (f->config == POLLED) {
		return FALSE;
	}
	part_output('i', level);
	return TRUE;
}

static std_bool finish(F *f, uint64 now)
{
	for (uint32 u = 0; u < 2; u++) {
		if (f->due[u] && f->due[u] <= now) {
			L(T01);
			f->data[u] = code(f, u);
			f->unread[u] = TRUE;
			f->due[u] = 0;
			f->chan[u] = 0;
			f->att[u] = 0;
			if (sens(f->config)) {
				f->done[u] = 1;
			} else {
				f->raw |= 0x80000000U >> u;
			}
		}
	}
	return line(f);
}

static uint32 read_word(F *f, uint32 offset)
{
	L(Q01);
	uint32 value = f->word[offset / 4];

	if (sens(f->config)) {
		if (offset == 0xc || offset == 0x30) {
			uint32 u = offset == 0x30;

			f->unread[u] = FALSE;
			value += 65536 * f->done[u] + f->data[u];
		}
	} else if (offset == 0x40) {
		return f->ena;
	} else if (offset == 0x44) {
		return f->raw;
	} else if (offset == 0x48) {
		return f->ena & f->raw;
	} else if (offset == 0x2c || offset == 0x30) {
		uint32 u = offset == 0x30;

		f->unread[u] = FALSE;
		return f->data[u];
	}
	return value;
}

static void write_word(F *f, uint32 offset, uint32 value, uint64 clock)
{
	uint32 bits = mask(f, offset);
	uint32 old = f->word[offset / 4];

	if (bits) {
		L(W01);
		f->word[offset / 4] = value & bits;
	}
	if (!sens(f->config)) {
		if (offset == 0x20 && !(old & 0x20000000) && (value & 0x20000000)) {
			L(W02);
			for (uint32 u = 0; u < 2; u++) {
				if (value >> (31 - u) & 1) {
					begin(f, u, value / (1U << 25) % 16, value / (1U << 23) % 4, clock);
				}
			}
		}
		if (offset == 0x40) {
			L(W04);
			f->ena = value & 0xfc000000;
		}
		if (offset == 0x4c) {
			L(W04);
			f->raw &= ~value;
		}
	} else if ((offset == 0xc || offset == 0x30) && !(old & 0x20000) && (value & 0x60000) == 0x60000) {
		L(W03);
		uint32 u = offset == 0x30;
		uint32 c = 0;
		uint32 pads = value / (1U << 19) % 4096;

		while (c < 12 && !(pads & (1U << c))) {
			c++;
		}
		if (c == 12) {
			c = 15;
		}
		begin(f, u, c, f->word[5 + u * 9] / (1U << (2 * c)) % 4, clock);
	}
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 first = PART_NO_CLOCK;

	for (uint32 u = 0; u < 2; u++) {
		if (f->due[u] && f->due[u] < first) {
			first = f->due[u];
		}
	}
	return first;
}

static uint64 formula(void *context, const PartEvent *event, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 offset = event->a;

	(void)known;
	if (event->op == VOLTAGE) {
		f->voltage[offset] = event->b;
		return 0;
	}
	if (event->op == RESET) {
		reset(f);
		return 0;
	}
	if (event->op == TICK) {
		finish(f, clock);
		L(T02);
		return f->due[0] || f->due[1] ? due(f) - clock : PART_NO_CLOCK;
	}
	if (event->a >> 32 != 4 || offset % 4 || offset >= window(f->config)) {
		L(A01);
		return UINT64_MAX;
	}
	L(A02);
	std_bool changed = finish(f, clock);

	if (event->op == READ) {
		return read_word(f, offset);
	}
	write_word(f, offset, event->b, clock);
	if (line(f) || changed) {
		part_output('e', 0);
	}
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	for (uint32 offset = 0; offset < window(f->config); offset += 4) {
		if (mask(f, offset)) {
			part_x(to, "kept", f->word[offset / 4]);
		}
	}
	part_x(to, "raw", f->raw);
	part_x(to, "ena", f->ena);
	for (uint32 u = 0; u < 2; u++) {
		part_x(to, "data", f->data[u]);
		part_x(to, "done", f->done[u]);
		part_x(to, "due", f->due[u]);
		part_x(to, "chan", f->chan[u]);
		part_x(to, "att", f->att[u]);
	}
	part_x(to, "irq", f->irq);
}

static uint64 value(const PartX *saved, const char *name, uint32 index)
{
	char field[32];

	snprintf(field, sizeof(field), "%s[%u]", name, index);
	return part_value(saved, field);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 raw = part_value(saved, "raw");
	uint64 ena = part_value(saved, "ena");
	uint64 irq = part_value(saved, "irq");
	uint32 k = 0;

	(void)clock;
	for (uint32 offset = 0; offset < window(f->config); offset += 4) {
		uint32 bits = mask(f, offset);

		if (bits) {
			PART_CHECK(!(value(saved, "kept", k) & ~bits), "C01");
			k++;
		}
	}
	PART_CHECK(!((raw | ena) & ~0xfc000000U) && irq <= 1, "C01");
	PART_CHECK(irq == ((raw & ena) != 0), "C02");
	for (uint32 u = 0; u < 2; u++) {
		uint64 channel = value(saved, "chan", u);
		uint64 a = value(saved, "att", u);
		uint64 done = value(saved, "done", u);

		PART_CHECK(value(saved, "data", u) <= 4095 && channel <= 15 && a <= 3 && done <= 1, "C01");
		PART_CHECK(value(saved, "due", u) ? !done : (!channel && !a), "C03");
		PART_CHECK(sens(f->config) ? !(raw | ena) : !done, "C04");
	}
}

static PartEvent event(PartRandom *random, const void *context)
{
	const F *f = context;
	static const uint32 c3_words[] = {0, 4, 0x20, 0x2c, 0x30, 0x40, 0x44, 0x48, 0x4c, 0x54};
	static const uint32 s3_words[] = {0, 0xc, 0x14, 0x24, 0x30, 0x38};
	static const uint32 sizes[] = {1, 2, 4, 8};
	uint32 choice = part_random(random, 100);
	uint32 word = part_random(random, UINT32_MAX);
	uint32 u = part_random(random, 2);
	uint32 offset;

	if (choice < 5) {
		return (PartEvent){RESET, 0, 0};
	}
	if (choice < 15) {
		return (PartEvent){VOLTAGE, u ? 5 : 0, word % 5000000};
	}
	if (choice < 25) {
		uint32 size = PART_PICK(random, sizes);

		offset = part_random(random, window(f->config) + 4);
		return (PartEvent){word & 1 ? READ : WRITE, ACCESS(offset, size), word};
	}
	if (choice < 55) {
		if (sens(f->config)) {
			offset = u ? 0x30 : 0xc;
			word &= 0xfffe0000;
			if (choice < 35) {
				word = 0x60000 | (1U << (19 + word % 12));
			}
		} else {
			offset = 0x20;
			if (choice < 35) {
				word |= 0xe0000000;
			}
		}
		if (choice >= 45) {
			word &= sens(f->config) ? ~0x20000U : ~0x20000000U;
		}
		return (PartEvent){WRITE, WORD(offset), word};
	}
	if (sens(f->config)) {
		offset = PART_PICK(random, s3_words);
	} else {
		offset = PART_PICK(random, c3_words);
		if (offset == 4) {
			word &= ~0x1000000U;
		}
	}
	return (PartEvent){choice < 80 ? WRITE : READ, WORD(offset), word};
}

#define W(o, v) {0, {WRITE, WORD(o), v}, 0, NULL}
#define R(o, v) {0, {READ, WORD(o), 0}, v, ""}
#define V(slot, uv) {0, {VOLTAGE, slot, uv}, 0, ""}
#define T(wait, next, output) {wait, {TICK, 0, 0}, next, output}
#define Z {0, {RESET, 0, 0}, 0, NULL}
#define BAD(op, offset, size) {0, {op, ACCESS(offset, size), 1}, -1, ""}

static PartStep f01[2][3 * 256 + 12];
static PartStep f02[2][4 * 2 * (2 + 4 * 5)];

static void registers(unsigned config)
{
	F f = {.config = config};
	uint32 k = 0;

	reset(&f);
	f01[config][k++] = (PartStep)W(0, 7);
	f01[config][k++] = (PartStep)Z;
	f01[config][k++] = (PartStep)BAD(READ, 0, 0);
	f01[config][k++] = (PartStep)BAD(WRITE, 0, 1);
	f01[config][k++] = (PartStep)BAD(READ, 0, 2);
	f01[config][k++] = (PartStep)BAD(WRITE, 0, 3);
	f01[config][k++] = (PartStep)BAD(READ, 0, 8);
	f01[config][k++] = (PartStep)BAD(WRITE, 1, 4);
	f01[config][k++] = (PartStep)BAD(READ, 2, 4);
	f01[config][k++] = (PartStep)BAD(READ, -4, 4);
	f01[config][k++] = (PartStep)BAD(WRITE, window(config), 4);
	f01[config][k++] = (PartStep)BAD(READ, 0x1000, 4);
	for (uint32 offset = 0; offset < window(config); offset += 4) {
		f01[config][k++] = (PartStep)R(offset, f.word[offset / 4]);
	}
	for (uint32 offset = 0; offset < window(config); offset += 4) {
		uint32 bits = mask(&f, offset);

		if (config == C3 && offset == 0x40) {
			bits = 0xfc000000;
		}
		f01[config][k++] = (PartStep)W(offset, UINT32_MAX);
		f01[config][k++] = (PartStep)R(offset, bits);
	}
	TEST_CHECK(k == 12 + 3 * window(config) / 4);
}

static void voltages(unsigned config)
{
	static const uint32 spans[] = {1100000, 1466667, 2200000, 4400000};
	uint32 k = 0;

	for (uint32 a = 0; a < 4; a++) {
		uint32 uv[] = {0, spans[a] / 2, spans[a], UINT32_MAX};
		uint32 expected[] = {0, a == 1 ? 2047 : 2048, 4095, 4095};

		for (uint32 invert = 0; invert < 2; invert++) {
			uint32 control = config == C3 ? 0x20 : 0xc;
			uint32 start = config == C3 ? 0xa0000000 | a << 23 : 0xe0000;

			f02[config][k++] = (PartStep)W(config == C3 ? 4 : 0, invert << (config == C3 ? 9 : 28));
			f02[config][k++] = (PartStep)W(config == C3 ? 0 : 0x14, config == C3 ? 256 : a);
			for (uint32 i = 0; i < PART_COUNT(uv); i++) {
				uint32 result = invert ? 4095 - expected[i] : expected[i];

				f02[config][k++] = (PartStep)V(0, uv[i]);
				f02[config][k++] = (PartStep)W(control, 0);
				f02[config][k++] = (PartStep)W(control, start);
				f02[config][k++] = (PartStep)T(config == C3 ? 100 : 458, -1, "v0");
				f02[config][k++] = (PartStep)R(config == C3 ? 0x2c : 0xc, config == C3 ? result : 0xf0000 | result);
			}
		}
	}
	TEST_CHECK(k == PART_COUNT(f02[config]));
}

static PartStep f03[4][3 * 7];

static void timing(unsigned config)
{
	static const uint32 delays[][3] = {
		{100, 384, 17000}, {458, 1600, 58286}, {150, 575, 25500}, {686, 2400, 87429}
	};
	static const uint32 div[] = {0, 7, 255};
	static const uint32 clock[] = {0x600003, 0x21c202, 0x203f03};
	uint32 k = 0;
	uint32 control = sens(config) ? 0xc : 0x20;

	for (uint32 i = 0; i < 3; i++) {
		uint32 delay = delays[config][i];

		f03[config][k++] = (PartStep)W(0, sens(config) ? div[i] : div[i] << 7);
		f03[config][k++] = (PartStep)W(sens(config) ? 0x14 : 0x54, sens(config) ? 0 : clock[i]);
		f03[config][k++] = (PartStep)W(control, 0);
		f03[config][k++] = (PartStep)W(control, sens(config) ? 0xe0000 : 0xa0000000);
		f03[config][k++] = (PartStep)T(0, delay, "");
		f03[config][k++] = (PartStep)T(delay - 1, 1, "");
		f03[config][k++] = (PartStep)T(1, -1, "v0");
	}
	TEST_CHECK(k == PART_COUNT(f03[config]));
}

static const PartStep f04_c3[] = {
	W(0, 2 << 7),
	W(0x20, 0xe0000000), T(100, -1, "v0 v5"), R(0x2c, 1024), R(0x30, 3072), R(0x44, 0xc0000000),
	W(0x20, 0), W(0x20, 0xe2000000), T(100, -1, ""), R(0x2c, 0), R(0x30, 0),
	W(0x20, 0), W(0x20, 0xaa000000), T(100, -1, ""), R(0x2c, 0),
	W(0x20, 0), W(0x20, 0xa6000000), T(100, -1, "v3"), R(0x2c, 0),
	W(0x20, 0), W(0x20, 0xa8000000), T(100, -1, "v4"), R(0x2c, 4095)
};

static const PartStep f04_s3[] = {
	W(0x14, 0), W(0x38, 0), W(0xc, 0x260000), W(0x30, 0x10060000),
	T(458, -1, "v2 v19"), R(0xc, 0x270800), R(0x30, 0x10070800),
	W(0xc, 0), W(0xc, 0x160000), W(0x30, 0), W(0x30, 0x20060000),
	T(458, -1, ""), R(0xc, 0x170000), R(0x30, 0x20070000),
	W(0xc, 0), W(0xc, 0x60000), T(458, -1, ""), R(0xc, 0x70000),
	W(0xc, 0), W(0xc, 0x80060000), T(458, -1, ""), R(0xc, 0x80070000),
	W(0xc, 0), W(0xc, 0x81260000), T(458, -1, "v2"), R(0xc, 0x81270800),
	W(0xc, 0), W(0xc, 0x10060000), T(458, -1, "v9"), R(0xc, 0x10070fff)
};

static const PartStep f05_c3[] = {
	W(0, 2 << 7),
	W(0x20, 0xa0000000), T(10, 90, ""), W(0x20, 0xe4000000), T(20, 70, ""),
	W(0x20, 0x84000000), W(0x20, 0xa4000000), T(70, 30, ""), R(0x44, 0),
	T(30, -1, "v2"), R(0x2c, 2048), R(0x30, 0), W(0x20, 0), W(0x20, 0x20000000), T(100, -1, "")
};

static const PartStep f05_s3[] = {
	W(0x14, 0), W(0xc, 0xa0000), W(0xc, 0xe0000), T(458, -1, ""), R(0xc, 0xe0000),
	W(0xc, 0), W(0xc, 0xe0000), T(30, 428, ""), W(0xc, 0x260000), T(10, 418, ""),
	W(0xc, 0), W(0xc, 0x260000), T(418, 40, ""), R(0xc, 0x260000),
	T(40, -1, "v2"), R(0xc, 0x270800), W(0xc, 0), R(0xc, 0x10800)
};

static const PartStep f06_c3[] = {
	W(0, 2 << 7),
	W(0x20, 0xa0800000), T(99, 1, ""), V(0, 1466667), W(0x20, 0x84000000),
	W(0, 255 << 7), W(4, 0x200), T(1, -1, "v0"), R(0x2c, 0),
	W(0, 128), W(0x20, 0xa1000000), V(0, 1100000), T(100, -1, "v0"), R(0x2c, 2047)
};

static const PartStep f06_s3[] = {
	W(0x14, 2), W(0xc, 0xe0000), T(457, 1, ""), V(0, 1100000), W(0x14, 0),
	W(0, 0x100000ff), T(1, -1, "v0"), R(0xc, 0xf07ff),
	W(0x24, 0x20000002), W(0x38, 0), W(0x30, 0xe0000), V(10, 550000),
	T(458, -1, "v10"), R(0x30, 0xf07ff)
};

static const PartStep f07[] = {
	W(0, 2 << 7),
	W(0x20, 0xe0000000), T(100, -1, "v0 v5"), R(0x44, 0xc0000000), R(0x48, 0),
	{0, {WRITE, WORD(0x40), UINT32_MAX}, 0, "i1 e0"}, R(0x40, 0xfc000000),
	W(0x4c, 0x40000000), R(0x48, 0x80000000),
	{0, {WRITE, WORD(0x4c), 0x80000000}, 0, "i0 e0"}, R(0x48, 0),
	W(0x20, 0), W(0x20, 0xa0000000),
	{100, {WRITE, WORD(0x4c), UINT32_MAX}, 0, "v0 i1 i0 e0"},
	W(0x20, 0), W(0x20, 0xa0000000), T(100, -1, "v0 i1"),
	{0, {RESET, 0, 0}, 0, "i0"}, R(0x40, 0)
};

static const PartStep f07_plain[] = {
	W(0, 2 << 7),
	W(0x40, 0xc0000000), W(0x20, 0xe0000000), T(100, -1, "v0 v5"), R(0x48, 0xc0000000),
	{0, {WRITE, WORD(0x4c), UINT32_MAX}, 0, ""}, R(0x48, 0)
};

static const PartStep f08_c3[] = {
	W(0, 2 << 7),
	W(0x40, 0x80000000), W(0x20, 0xa0000000), T(150, -1, "v0 i1"), R(0x2c, 1024),
	W(0x4c, UINT32_MAX), W(0x20, 0), W(0x20, 0xa0000000),
	{100, {READ, WORD(0x2c), 0}, 1024, "v0 i1"}, T(50, -1, ""), R(0x2c, 1024)
};

static const PartStep f08_s3[] = {
	W(0xc, 0xe0000), T(500, -1, "v0"), R(0xc, 0xf0100), W(0xc, 0), W(0xc, 0xe0000),
	{458, {READ, WORD(0xc), 0}, 0xf0100, "v0"}, T(42, -1, ""), R(0xc, 0xf0100)
};

static const PartStep f09_c3[] = {
	W(0x20, 0xe1800000), T(50, 150, ""), Z, T(150, -1, ""), R(0x44, 0), R(0x2c, 0), R(0x30, 0)
};

static const PartStep f09_s3[] = {
	W(0xc, 0xe0000), W(0x30, 0x10060000), T(50, 408, ""), Z, T(408, -1, ""), R(0xc, 0), R(0x30, 0)
};

static const PartStep staggered[] = {
	W(0x24, 3), W(0xc, 0xe0000), W(0x30, 0x10060000), T(458, 228, "v0"),
	R(0x30, 0x10060000), T(228, -1, "v19"), R(0x30, 0x10070200),
	W(0xc, 0), W(0x30, 0), W(0x30, 0x10060000), W(0xc, 0xe0000), T(458, 228, "v0"),
	T(228, -1, "v19"), R(0xc, 0xf0100)
};

static const PartStep boundary[] = {
	{UINT64_MAX - 20, {WRITE, WORD(0x20), 0xa0000000}, 0, ""},
	T(0, 20, ""), T(19, 1, ""), T(1, -1, "v0")
};

static std_bool single(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return (!!f->due[0] + !!f->due[1]) == 1;
}

static std_bool both(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->due[0] && f->due[1];
}

static std_bool unread(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->unread[0] || f->unread[1];
}

static std_bool asserted(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->irq && f->config != POLLED;
}

static std_bool c3(const void *context)
{
	const F *f = context;

	return !sens(f->config);
}

static std_bool s3(const void *context)
{
	return !c3(context);
}

static std_bool idle(const void *context)
{
	const F *f = context;

	return !f->due[0] && !f->irq;
}

static std_bool running(const void *context)
{
	const F *f = context;

	return f->due[0] != 0;
}

static std_bool running_s3(const void *context)
{
	return s3(context) && running(context);
}

static void reentrant(void)
{
	World *w = open_world(C3, FALSE);
	const AthrillDeviceMmioOps *mmio = model(C3)->mmio;
	uint64 value;

	TEST_CHECK(!mmio->write(w->adc, BASE + 0x40, 4, 0xc0000000));
	TEST_CHECK(!mmio->write(w->adc, BASE + 0x20, 4, 0xe0000000));
	w->reenter = TRUE;
	w->clock = 200;
	TEST_CHECK(!mmio->read(w->adc, BASE + 0x44, 4, &value) && !value && !w->reenter);
	PartX *saved = part_save(w);

	TEST_CHECK(!part_value(saved, "irq") && !part_value(saved, "due[0]") && !part_value(saved, "due[1]"));
	part_free(saved);
	close_world(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 25, 100, 458, 700, 20000, 1000000};
	static const char *const each[] = {"kept", "data", "done", "due", "chan", "att", NULL};
	static const PartScript scripts[] = {
		PART_SLOW_SCRIPT("F01 C3", C3, f01[C3]),
		{"F01 S3", S3, f01[S3], 12 + 3 * 16, TRUE, FALSE},
		PART_SCRIPT("F02 C3", C3, f02[C3]), PART_SCRIPT("F02 S3", S3, f02[S3]),
		PART_SCRIPT("F03 C3 160", C3, f03[C3]), PART_SCRIPT("F03 S3 160", S3, f03[S3]),
		PART_SCRIPT("F03 C3 240", C3_FAST, f03[C3_FAST]), PART_SCRIPT("F03 S3 240", S3_FAST, f03[S3_FAST]),
		PART_SCRIPT("F04 C3", C3, f04_c3), PART_SCRIPT("F04 S3", S3, f04_s3),
		PART_SCRIPT("F05 C3", C3, f05_c3), PART_SCRIPT("F05 S3", S3, f05_s3),
		PART_SCRIPT("F06 C3", C3, f06_c3), PART_SCRIPT("F06 S3", S3, f06_s3),
		PART_SCRIPT("F07 C3", C3, f07), PART_SCRIPT("F07 polled", POLLED, f07_plain),
		PART_SCRIPT("F08 C3", C3, f08_c3), PART_SCRIPT("F08 S3", S3, f08_s3),
		PART_SCRIPT("F09 C3", C3, f09_c3), PART_SCRIPT("F09 S3", S3, f09_s3),
		PART_SCRIPT("Separate deadlines", S3, staggered), PART_SCRIPT("Last clock", C3, boundary)
	};
	static const PartMoment moments[] = {
		{"One converter under way", single}, {"Both converters under way", both},
		{"Unread result", unread}, {"Interrupt high", asserted}
	};
	static const PartBad bad[] = {
		{"C01", "kept[0]", 4, c3}, {"C01", "kept[0]", 256, s3},
		{"C01", "raw", 1, c3}, {"C01", "ena", 1, c3},
		{"C01", "data[0]", 4096, idle}, {"C01", "chan[0]", 16, running},
		{"C01", "att[0]", 4, running}, {"C02", "irq", 1, idle},
		{"C03", "chan[0]", 1, idle}, {"C03", "att[0]", 1, idle},
		{"C03", "done[0]", 1, running_s3},
		{"C04", "done[0]", 1, c3}, {"C04", "raw", 0x80000000, s3}, {"C04", "ena", 0x40000000, s3}
	};
	static const PartNeedless needless[] = {
		{"limit kept", "register fields are masked before use"},
		{"limit raw", "only status and the line use these bits"},
		{"limit ena", "only status and the line use these bits"},
		{"limit data", "the result is only read back"},
		{"limit chan", "the channel is checked before looking up an input"},
		{"refuse reserved ADC register bits", "reserved bits would appear on reads"},
		{"refuse reserved ADC interrupt bits", "a reserved bit could raise the line"},
		{"refuse inconsistent ADC conversion", "a busy converter could report completion"},
		{"refuse ADC state belongs to the other chip", "the two chips have different result flags"},
		{"refuse ADC interrupt disagrees with status", "the line would differ from the controller"}
	};
	const PartCheck check = {
		.name = "esp32-adc", .state = model(C3)->state, .configs = 5,
		.open = open_world, .close = close_world, .instance = instance, .model = call, .carry = carry,
		.formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due, .conditions = conditions,
		.lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad),
		.each = each, .needless = needless, .needless_count = PART_COUNT(needless), .more = reentrant,
		.runs = 15, .steps = 200
	};

	TEST_CHECK(model(C3)->state->version == 1 && model(S3)->state->version == 1);
	TEST_CHECK(model(C3)->state->fields == model(S3)->state->fields);
	registers(C3);
	registers(S3);
	voltages(C3);
	voltages(S3);
	for (unsigned config = C3; config <= S3_FAST; config++) {
		timing(config);
	}
	return part_check_main(&check, argc, argv);
}
