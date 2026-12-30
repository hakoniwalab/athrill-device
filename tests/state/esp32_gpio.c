/* docs/design/state/esp32-gpio.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { C3, S3, S3_CPU };
enum { READ, WRITE, RESET, DRIVE, SIGNAL, TICK };
#define BASE 0x60004000U
#define MUX 0x1000U
#define PIN(p) (0x74U + 4U * (p))
#define PAD(p) (MUX + 4U + 4U * (p))
#define SEL(p) (0x554U + 4U * (p))
#define ACCESS(offset, size) ((uint32)(offset) | ((uint64)(size) << 32))
#define WORD(offset) ACCESS(offset, 4U)
#define LINES(X) X(Z01) X(A01) X(A02) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) \
	X(W01) X(W02) X(W03) X(E01) X(E02) X(S01) X(T01)
PART_LINES(LINES);

static const AthrillDeviceModelOps *const models[] = {
	&athrill_device_esp32c3_gpio_model, &athrill_device_esp32s3_gpio_model, &athrill_device_esp32s3_gpio_model
};

typedef struct {
	void *gpio;
	unsigned config;
	AthrillDeviceNode node;
	AthrillDeviceGpioEdge drive[49], signal[2];
	void *pins[49], *signals[2];
	std_bool reenter;
} World;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = BASE + index * MUX;
	*size = index ? 0x100 : 0x1000;
	return index < 2 ? 0 : -1;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	*data = context;
	if (!strcmp(name, "#gpio-cells")) {
		*size = 4;
	} else if (!strcmp(name, "athrill,output-signals")) {
		*size = 8;
	} else if (!strcmp(name, "athrill,output-gpios")) {
		*size = 24;
	} else {
		return -1;
	}
	return 0;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	World *w = context;

	if (!strcmp(name, "#gpio-cells") && !index) {
		*value = 2;
		return 0;
	}
	if (!strcmp(name, "athrill,output-signals") && index < 2) {
		*value = index ? (w->config == C3 ? 127 : 255) : 45;
		return 0;
	}
	return -1;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	World *w = context;

	(void)name;
	line->value = index;
	return index < (w->config == S3 ? 2U : 1U) ? 0 : -1;
}

static sint32 resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	World *w = context;
	uint32 p = spec->cells[0];

	TEST_CHECK(spec->provider == 1 && spec->cell_count == 2 && !spec->cells[1]);
	TEST_CHECK(p < 22 || (w->config != C3 && p >= 26 && p < 49));
	line->value = p;
	return 0;
}

static sint32 subscribe(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *pin)
{
	World *w = context;

	TEST_CHECK(!w->drive[line.value]);
	w->drive[line.value] = edge;
	w->pins[line.value] = pin;
	return 0;
}

static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)context;
	TEST_CHECK(!strcmp(name, "athrill,output-gpios"));
	line->value = index;
	return index < 2 ? 0 : -1;
}

static sint32 watch(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *signal)
{
	World *w = context;

	TEST_CHECK(line.value < 2 && !w->signal[line.value]);
	w->signal[line.value] = edge;
	w->signals[line.value] = signal;
	return 0;
}

static sint32 publish(void *context, const AthrillDeviceGpioLine *lines, uint32 count, uint32 levels)
{
	World *w = context;

	TEST_CHECK(count && count <= 32);
	part_output('p', count);
	for (uint32 i = 0; i < count; i++) {
		TEST_CHECK(lines[i].value < 49 && lines[i].value / 32 == lines[0].value / 32);
		part_output((levels >> i) & 1 ? 'h' : 'l', lines[i].value);
	}
	if (w->reenter) {
		uint64 value;
		const AthrillDeviceMmioOps *mmio = models[w->config]->mmio;

		w->reenter = FALSE;
		TEST_CHECK(count == 2 && levels == 3);
		TEST_CHECK(!mmio->read(w->gpio, BASE + 0x3c, 4, &value) && (value & 3) == 3);
		TEST_CHECK(!mmio->read(w->gpio, BASE + 0x44, 4, &value) && (value & 3) == 3);
		w->drive[2](w->pins[2], TRUE);
	}
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	part_output(line.value ? 'n' : 'i', high);
	return 0;
}

static void end_batch(void *context)
{
	(void)context;
	part_output('e', 0);
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node_ops = {
		.struct_size = sizeof(node_ops), .get_reg = get_reg, .get_property = property, .get_u32 = cell
	};
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .irq_set = irq_set, .end_batch = end_batch
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .gpio_resolve = resolve,
		.gpio_subscribe = subscribe, .publish_gpio_outputs = publish, .get_gpio = get_gpio, .watch_gpio = watch
	};
	World *w = calloc(1, sizeof(*w));
	const AthrillDeviceModelOps *model = models[config];

	(void)restoring;
	TEST_CHECK(w);
	w->config = config;
	w->node = (AthrillDeviceNode){.id = 1, .path = "/gpio", .matched_compatible = model->state->type,
		.ops = &node_ops, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};

	TEST_CHECK(!model->create(&create, &w->gpio));
	TEST_CHECK(!model->connect(w->gpio, &connect));
	TEST_CHECK(!model->reset(w->gpio));
	return w;
}

static void close_world(void *world)
{
	World *w = world;

	models[w->config]->destroy(w->gpio);
	free(w);
}

static void *instance(void *world)
{
	return ((World *)world)->gpio;
}

static uint64 call(void *world, const PartEvent *event, uint64 clock)
{
	World *w = world;
	const AthrillDeviceModelOps *model = models[w->config];
	uint64 address = BASE + (int32_t)event->a;
	uint32 size = event->a >> 32;
	uint64 value;
	AthrillDeviceTickResult tick = {0};

	switch (event->op) {
	case READ:
		return model->mmio->read(w->gpio, address, size, &value) ? UINT64_MAX : value;
	case WRITE:
		return (uint64)model->mmio->write(w->gpio, address, size, event->b);
	case RESET:
		return (uint64)model->reset(w->gpio);
	case DRIVE:
		w->drive[event->a](w->pins[event->a], event->b);
		return 0;
	case SIGNAL:
		w->signal[event->a](w->signals[event->a], event->b);
		return 0;
	default:
		TEST_CHECK(!model->tick(w->gpio, clock, &tick) && tick.can_skip && tick.contract == ATHRILL_DEVICE_TICK_NONE);
		return tick.next_event_interval;
	}
}

/* F uses the two windows as an address space and a level per physical pin. */
typedef struct {
	unsigned config;
	uint32 reg[0x1100 / 4];
	uint32 outside[49], level[49], signal[2], irq[2];
	std_bool open;
} F;

static uint32 pins(const F *f)
{
	return f->config == C3 ? 22 : 49;
}

static uint32 signals(const F *f)
{
	return f->config == C3 ? 128 : 256;
}

static uint32 banks(const F *f)
{
	return f->config == C3 ? 1 : 2;
}

static std_bool real_pin(const F *f, uint32 p)
{
	return p < pins(f) && (p < 22 || p > 25);
}

static uint32 bit(uint32 word, uint32 pos)
{
	return word >> (pos % 32) & 1U;
}

static uint32 pad_reset(const F *f, uint32 p)
{
	uint32 value = 0x800;

	if (f->config == C3) {
		if (p == 6 || p == 9 || (p >= 12 && p <= 17) || p == 20) {
			value |= 0x300;
		}
		if ((p >= 2 && p <= 5) || p == 7 || p == 8 || p == 10) {
			value |= 0x200;
		}
		if (p == 21) {
			value |= 0x100;
		}
		if (p == 18 || p == 19) {
			value |= 0x400;
		}
	} else {
		if (!p || (p >= 26 && p <= 32) || p == 39 || p == 44) {
			value |= 0x300;
		}
		if (p == 45 || p == 46) {
			value |= 0x280;
		}
		if ((p >= 1 && p <= 3) || (p >= 9 && p <= 14) || p == 17 || p == 18 ||
		    (p >= 33 && p <= 38) || (p >= 40 && p <= 42) || p == 47 || p == 48) {
			value |= 0x200;
		}
		if (p == 43) {
			value |= 0x100;
		}
		if (p == 19 || p == 20) {
			value |= 0x400;
		}
	}
	return value;
}

static std_bool matrix(const F *f, uint32 p)
{
	uint32 function = f->reg[PAD(p) / 4] / 4096 % 8;

	if (function != 0) {
		return function == 1;
	}
	if (f->config == C3) {
		return p <= 3 || (p >= 8 && p <= 11) || p == 18 || p == 19;
	}
	return p <= 21 || (p >= 33 && p <= 38) || p == 45 || p == 46;
}

static uint32 level(const F *f, uint32 p)
{
	uint32 route = f->reg[SEL(p) / 4];
	uint32 simple = signals(f);
	uint32 sel = route % (2 * simple);
	uint32 flags = route / (2 * simple);
	uint32 enabled = bit(f->reg[0x20 / 4 + 3 * (p / 32)], p);
	uint32 data = bit(f->reg[0x04 / 4 + 3 * (p / 32)], p);
	std_bool connected = sel == 45 || sel == simple - 1;

	if (connected) {
		data = f->signal[sel != 45];
		if (!bit(flags, 1)) {
			enabled = 1;
		}
	}
	data ^= bit(flags, 0);
	enabled ^= bit(flags, 2);
	if (matrix(f, p) && (sel == simple || connected) && enabled && !(bit(f->reg[PIN(p) / 4], 2) && data)) {
		return data;
	}
	return f->outside[p] ? f->outside[p] - 1 : bit(f->reg[PAD(p) / 4], 8);
}

static uint32 input(const F *f, uint32 p)
{
	return f->level[p] * bit(f->reg[PAD(p) / 4], 9);
}

static uint32 type(const F *f, uint32 p)
{
	return f->reg[PIN(p) / 4] / 128 % 8;
}

static uint32 want(const F *f, uint32 p)
{
	return (type(f, p) == 4 && !input(f, p)) || (type(f, p) == 5 && input(f, p));
}

static uint32 straps(const F *f)
{
	if (f->config == C3) {
		return f->level[2] + 4 * f->level[8] + 8 * f->level[9];
	}
	return 4 * f->level[46] + 8 * f->level[0] + 16 * f->level[45] + 32 * f->level[3];
}

static uint32 bits(const F *f, uint32 bank, uint32 offset)
{
	uint32 result = 0;

	for (uint32 p = bank * 32; p < bank * 32 + 32; p++) {
		if (!real_pin(f, p)) {
			continue;
		}
		uint32 value = input(f, p);

		if (offset == 0x14c) {
			value = want(f, p);
		} else if (offset == 0x5c || offset == 0x60) {
			value = bit(f->reg[0x44 / 4 + bank * 3], p) * bit(f->reg[PIN(p) / 4], offset == 0x5c ? 13 : 14);
		} else if (offset == 0) {
			value = f->level[p];
		}
		result |= value << (p % 32);
	}
	return result;
}

static uint32 irq(const F *f, uint32 line)
{
	uint32 offset = line ? 0x60 : 0x5c;

	return bits(f, 0, offset) || (banks(f) == 2 && bits(f, 1, offset));
}

static void notify_part(F *f, const F *old, const PartEvent *event)
{
	std_bool changed = FALSE;

	for (uint32 b = 0; b < banks(f); b++) {
		uint32 count = 0;
		uint32 first = b * 32;
		uint32 last = b ? pins(f) : 32;

		for (uint32 p = first; p < last; p++) {
			count += real_pin(f, p) && (f->level[p] != old->level[p] || event->op == RESET ||
				(event->op == DRIVE && event->a == p));
		}
		if (count) {
			part_output('p', count);
			for (uint32 p = first; p < last; p++) {
				if (real_pin(f, p) && (f->level[p] != old->level[p] || event->op == RESET ||
				    (event->op == DRIVE && event->a == p))) {
					part_output(f->level[p] ? 'h' : 'l', p);
				}
			}
		}
	}
	for (uint32 i = 0; i < (f->config == S3 ? 2U : 1U); i++) {
		f->irq[i] = irq(f, i);
		if (old->irq[i] != f->irq[i]) {
			part_output(i ? 'n' : 'i', f->irq[i]);
			changed = TRUE;
		}
	}
	if (changed && event->op == WRITE) {
		part_output('e', 0);
	}
}

static void reset(F *f)
{
	L(Z01);
	memset(f->reg, 0, sizeof(f->reg));
	f->open = TRUE;
	f->reg[0x62c / 4] = 1;
	f->reg[0x6fc / 4] = f->config == C3 ? 0x2006130 : 0x1907040;
	f->reg[0xf28 / 4] = f->config == C3 ? 0x2006230 : 0x1802260;
	f->reg[MUX / 4] = f->config == C3 ? 0x7ff : 0x2000;
	f->reg[(MUX + 0xfc) / 4] = f->config == C3 ? 0x2006050 : 0x1907160;
	for (uint32 i = 0; i < (f->config == C3 ? 4U : 8U); i++) {
		f->reg[0xf00 / 4 + i] = 0xff00;
	}
	for (uint32 p = 0; p < pins(f); p++) {
		f->reg[SEL(p) / 4] = signals(f);
		if (real_pin(f, p)) {
			f->reg[PAD(p) / 4] = pad_reset(f, p);
			f->level[p] = level(f, p);
		}
	}
	f->reg[0x38 / 4] = straps(f);
}

static void start(void *context, unsigned config)
{
	F *f = context;

	f->config = config;
	reset(f);
}

static uint32 bank_mask(const F *f, uint32 b)
{
	return b ? 0x003fffffU : f->config == C3 ? 0x03ffffffU : UINT32_MAX;
}

static uint32 register_mask(const F *f, uint32 offset)
{
	if (offset >= PIN(0) && offset < PIN(pins(f))) {
		return 0x3ff9f;
	}
	if (offset >= 0x154 && offset < 0x154 + 4 * signals(f)) {
		return signals(f) - 1;
	}
	if (offset >= SEL(0) && offset < SEL(pins(f))) {
		return f->config == C3 ? 0x7ff : 0xfff;
	}
	if (offset >= PAD(0) && offset < PAD(49) && real_pin(f, (offset - PAD(0)) / 4)) {
		return 0xffff;
	}
	if (offset >= 0xf00 && offset < (f->config == C3 ? 0xf10U : 0xf20U)) {
		return 0xffff;
	}
	switch (offset) {
	case 0:
		return UINT32_MAX;
	case 0x1c:
		return 0xff;
	case 0x62c:
		return 1;
	case 0x6fc:
	case 0xf28:
	case MUX + 0xfc:
		return 0xfffffff;
	case 0xf20:
		return 0x80000000;
	case 0xf24:
		return 0xc0000000;
	case MUX:
		return f->config == C3 ? 0xfff : 0xffff;
	default:
		return 0;
	}
}

static uint32 read_word(const F *f, uint32 offset)
{
	for (uint32 b = 0; b < banks(f); b++) {
		if (offset == 0x04 + 12 * b || offset == 0x20 + 12 * b || offset == 0x44 + 12 * b) {
			L(Q01);
			return f->reg[offset / 4];
		}
		if (offset == 0x3c + 4 * b) {
			L(Q02);
			return bits(f, b, 0x3c);
		}
		if (offset == 0x5c + 12 * b || offset == 0x60 + 12 * b) {
			L(Q03);
			return bits(f, b, offset - 12 * b);
		}
		if (offset == 0x14c + 4 * b) {
			L(Q03);
			return bits(f, b, 0x14c);
		}
	}
	if (offset == 0x38) {
		L(Q02);
		return f->reg[offset / 4];
	}
	if (register_mask(f, offset)) {
		L(Q04);
		return f->reg[offset / 4];
	}
	L(Q05);
	return 0;
}

static void write_word(F *f, uint32 offset, uint32 value)
{
	static const uint32 bases[] = {0x04, 0x20, 0x44};

	for (uint32 b = 0; b < banks(f); b++) {
		for (uint32 i = 0; i < PART_COUNT(bases); i++) {
			uint32 address = bases[i] + b * 12;
			uint32 *word = &f->reg[address / 4];

			if (offset >= address && offset <= address + 8) {
				L(W01);
				value &= bank_mask(f, b);
				if (offset == address) {
					*word = value;
				} else if (offset == address + 4) {
					*word |= value;
				} else {
					*word &= ~value;
				}
				return;
			}
		}
	}
	uint32 mask = register_mask(f, offset);

	if (mask) {
		L(W02);
		f->reg[offset / 4] = value & mask;
	} else {
		L(W03);
	}
}

static uint64 formula(void *context, const PartEvent *event, uint64 clock, unsigned known)
{
	F *f = context;
	F old = *f;
	uint32 offset = event->a;

	(void)clock;
	(void)known;
	if (event->op == TICK) {
		L(T01);
		return PART_NO_CLOCK;
	}
	if (event->op == RESET) {
		reset(f);
		notify_part(f, &old, event);
		return 0;
	}
	if (event->op == DRIVE) {
		L(E01);
		f->outside[offset] = 1 + event->b;
	} else if (event->op == SIGNAL) {
		L(E02);
		f->signal[offset] = event->b;
	} else {
		if (event->a >> 32 != 4 || offset % 4 || offset >= 0x1100) {
			L(A01);
			return UINT64_MAX;
		}
		L(A02);
		f->open = FALSE;
		if (event->op == READ) {
			return read_word(f, offset);
		}
		write_word(f, offset, event->b);
	}
	L(S01);
	for (uint32 p = 0; p < pins(f); p++) {
		if (!real_pin(f, p)) {
			continue;
		}
		f->level[p] = level(f, p);
		uint32 before = input(&old, p);
		uint32 after = input(f, p);
		uint32 mode = type(f, p);

		if ((mode == 1 && after > before) || (mode == 2 && after < before) ||
		    (mode == 3 && before != after) || want(f, p)) {
			f->reg[0x44 / 4 + 3 * (p / 32)] |= 1U << (p % 32);
		}
	}
	if (f->open) {
		f->reg[0x38 / 4] = straps(f);
	}
	notify_part(f, &old, event);
	return 0;
}

static const uint32 kept[] = {
	0, 0x1c, 0x62c, 0x6fc, 0xf20, 0xf24, 0xf28, MUX, MUX + 0xfc,
	0xf00, 0xf04, 0xf08, 0xf0c, 0xf10, 0xf14, 0xf18, 0xf1c
};

static void x(const void *context, PartX *to)
{
	const F *f = context;

	for (uint32 b = 0; b < banks(f); b++) {
		part_x(to, "out", f->reg[0x04 / 4 + 3 * b]);
		part_x(to, "enable", f->reg[0x20 / 4 + 3 * b]);
		part_x(to, "status", f->reg[0x44 / 4 + 3 * b]);
		part_x(to, "level", bits(f, b, 0));
	}
	for (uint32 p = 0; p < pins(f); p++) {
		part_x(to, "pin", f->reg[PIN(p) / 4]);
		part_x(to, "out_sel", f->reg[SEL(p) / 4]);
		if (real_pin(f, p)) {
			part_x(to, "mux", f->reg[PAD(p) / 4]);
			part_x(to, "outside", f->outside[p]);
		}
	}
	for (uint32 s = 0; s < signals(f); s++) {
		part_x(to, "in_sel", f->reg[0x154 / 4 + s]);
	}
	for (uint32 i = 0; i < (f->config == C3 ? 13U : 17U); i++) {
		part_x(to, "kept", f->reg[kept[i] / 4]);
	}
	part_x(to, "signal", f->signal[0]);
	part_x(to, "signal", f->signal[1]);
	part_x(to, "strap", f->reg[0x38 / 4]);
	part_x(to, "irq", f->irq[0]);
	if (f->config == S3) {
		part_x(to, "irq", f->irq[1]);
	}
	part_x(to, "open", f->open);
}

static uint32 value(const PartX *saved, const char *name, uint32 index)
{
	char field[32];

	snprintf(field, sizeof(field), "%s[%u]", name, index);
	return (uint32)part_value(saved, field);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *original = context;
	F f = {.config = original->config};
	uint32 index = 0;

	(void)clock;
	for (uint32 b = 0; b < banks(&f); b++) {
		uint32 out = value(saved, "out", b);
		uint32 enable = value(saved, "enable", b);
		uint32 status = value(saved, "status", b);
		uint32 levels = value(saved, "level", b);

		PART_CHECK(!((out | enable | status) & ~bank_mask(&f, b)), "C01");
		f.reg[0x04 / 4 + 3 * b] = out;
		f.reg[0x20 / 4 + 3 * b] = enable;
		f.reg[0x44 / 4 + 3 * b] = status;
		for (uint32 p = b * 32; p < b * 32 + 32; p++) {
			if (real_pin(&f, p)) {
				f.level[p] = bit(levels, p);
			} else {
				PART_CHECK(!bit(levels, p), "C01");
			}
		}
	}
	for (uint32 p = 0; p < pins(&f); p++) {
		f.reg[PIN(p) / 4] = value(saved, "pin", p);
		f.reg[SEL(p) / 4] = value(saved, "out_sel", p);
		PART_CHECK(!(f.reg[PIN(p) / 4] & ~0x3ff9fU), "C01");
		PART_CHECK(f.reg[SEL(p) / 4] <= register_mask(&f, SEL(p)), "C01");
		if (real_pin(&f, p)) {
			f.reg[PAD(p) / 4] = value(saved, "mux", index);
			f.outside[p] = value(saved, "outside", index);
			PART_CHECK(f.reg[PAD(p) / 4] <= 0xffff && f.outside[p] <= 2, "C01");
			index++;
		}
	}
	for (uint32 s = 0; s < signals(&f); s++) {
		PART_CHECK(value(saved, "in_sel", s) < signals(&f), "C01");
	}
	for (uint32 i = 0; i < (f.config == C3 ? 13U : 17U); i++) {
		PART_CHECK(!(value(saved, "kept", i) & ~register_mask(&f, kept[i])), "C01");
	}
	for (uint32 i = 0; i < 2; i++) {
		f.signal[i] = value(saved, "signal", i);
		PART_CHECK(f.signal[i] <= 1, "C01");
	}
	for (uint32 p = 0; p < pins(&f); p++) {
		if (real_pin(&f, p)) {
			PART_CHECK(f.level[p] == level(&f, p), "C02");
			PART_CHECK(!want(&f, p) || bit(f.reg[0x44 / 4 + 3 * (p / 32)], p), "C03");
		}
	}
	uint32 strap = part_value(saved, "strap");
	uint32 mask = f.config == C3 ? 13U : 60U;

	PART_CHECK(!(strap & ~mask) && part_value(saved, "open") <= 1, "C01");
	PART_CHECK(!part_value(saved, "open") || strap == straps(&f), "C04");
	for (uint32 i = 0; i < (f.config == S3 ? 2U : 1U); i++) {
		PART_CHECK(value(saved, "irq", i) == irq(&f, i), "C05");
	}
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 sizes[] = {1, 2, 4, 4, 4, 8};
	static const uint32 pads[] = {0, 0x100, 0x200, 0x300, 0x380, 0x1200, 0x1300, 0x2200};
	static const uint32 words[] = {0x04, 0x20, 0x44};
	static const uint32 probes[] = {0x38, 0x3c, 0x40, 0x5c, 0x60, 0x68, 0x6c, 0x14c, 0x150};
	const F *f = context;
	uint32 p = part_random(random, pins(f));
	uint32 choice = part_random(random, 100);
	uint32 value = part_random(random, UINT32_MAX);
	uint32 offset;

	if (!real_pin(f, p)) {
		p += 4;
	}
	if (choice < 15) {
		return (PartEvent){DRIVE, p, value & 1U};
	}
	if (choice < 22) {
		return (PartEvent){SIGNAL, part_random(random, 2), value & 1U};
	}
	if (choice < 38) {
		offset = PIN(p);
		value &= 0x6384;
	} else if (choice < 52) {
		offset = PAD(p);
		value = PART_PICK(random, pads);
	} else if (choice < 66) {
		uint32 routes[] = {45, signals(f) - 1, signals(f), 7};

		offset = SEL(p);
		value = PART_PICK(random, routes);
		value += 2 * signals(f) * part_random(random, 8);
	} else if (choice < 85) {
		offset = PART_PICK(random, words);
		offset += 12 * part_random(random, banks(f));
		offset += 4 * part_random(random, 3);
	} else if (choice < 90) {
		return (PartEvent){READ, WORD(PART_PICK(random, probes)), 0};
	} else if (choice < 94) {
		offset = PART_PICK(random, kept);
	} else if (choice < 98) {
		uint32 size = PART_PICK(random, sizes);

		offset = part_random(random, 0x1200);
		return (PartEvent){value & 1U ? READ : WRITE, ACCESS(offset, size), value};
	} else {
		return (PartEvent){choice == 98 ? RESET : TICK, 0, 0};
	}
	return (PartEvent){part_random(random, 5) ? WRITE : READ, WORD(offset), value};
}

#define W(offset, value) {0, {WRITE, WORD(offset), value}, 0, NULL}
#define R(offset, value) {0, {READ, WORD(offset), 0}, value, ""}
#define D(pin, value) {0, {DRIVE, pin, value}, 0, NULL}
#define S(index, value) {0, {SIGNAL, index, value}, 0, NULL}
#define BAD(op, offset, size) {0, {op, ACCESS(offset, size), 1}, -1, ""}
#define Z {0, {RESET, 0, 0}, 0, NULL}
#define T {0, {TICK, 0, 0}, -1, ""}

static PartStep f01[2][0x1100 / 4 + 14];
static PartStep f02[2][0x1100 / 2];
static PartStep f03[2][2 * 45 + 12];

static void fill_scripts(unsigned config)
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
	f01[config][k++] = (PartStep)BAD(READ, MUX, 8);
	f01[config][k++] = (PartStep)BAD(WRITE, 1, 4);
	f01[config][k++] = (PartStep)BAD(READ, MUX + 2, 4);
	f01[config][k++] = (PartStep)BAD(READ, -4, 4);
	f01[config][k++] = (PartStep)BAD(WRITE, 0x1100, 4);
	f01[config][k++] = (PartStep)BAD(READ, 0x2000, 4);
	f01[config][k++] = (PartStep)T;
	f01[config][k++] = (PartStep)R(0x38, 8);
	for (uint32 offset = 0; offset < 0x1100; offset += 4) {
		f01[config][k++] = (PartStep)R(offset, PART_ANY);
	}
	TEST_CHECK(k == PART_COUNT(f01[config]));
	k = 0;
	for (uint32 offset = 0; offset < 0x1100; offset += 4) {
		uint32 mask = register_mask(&f, offset);

		for (uint32 b = 0; b < banks(&f); b++) {
			if (offset == 0x04 + 12 * b || offset == 0x20 + 12 * b || offset == 0x44 + 12 * b) {
				mask = bank_mask(&f, b);
			}
		}
		f02[config][k++] = (PartStep)W(offset, UINT32_MAX);
		f02[config][k++] = (PartStep)R(offset, mask ? mask : PART_ANY);
	}
	k = 0;
	for (uint32 p = 0; p < pins(&f); p++) {
		if (real_pin(&f, p)) {
			f03[config][k++] = (PartStep)W(PAD(p), 0x1200);
		}
	}
	for (uint32 b = 0; b < banks(&f); b++) {
		uint32 mask = b ? 0x1ffffU : config == C3 ? 0x3fffffU : 0xfc3fffffU;

		f03[config][k++] = (PartStep)W(0x24 + b * 12, mask);
		f03[config][k++] = (PartStep)W(0x08 + b * 12, mask);
		f03[config][k++] = (PartStep)R(0x3c + b * 4, mask);
		f03[config][k++] = (PartStep)W(0x0c + b * 12, mask);
		f03[config][k++] = (PartStep)R(0x3c + b * 4, 0);
		f03[config][k++] = (PartStep)W(0x28 + b * 12, mask);
	}
	/* Each external drive must survive independently of the other pins. */
	for (uint32 p = 0; p < pins(&f); p++) {
		if (real_pin(&f, p)) {
			f03[config][k++] = (PartStep)D(p, 1);
		}
	}
	while (k < PART_COUNT(f03[config])) {
		f03[config][k++] = (PartStep)T;
	}
}

static const PartStep f04_c3[] = {
	W(PAD(0), 0x200), W(PAD(4), 0x200), W(0x24, 17), W(0x08, 17),
	W(PAD(0), 0x2200), W(PAD(4), 0x2200), W(PAD(0), 0x1200), W(PAD(4), 0x1200),
	W(PAD(0), 0x200), W(PAD(4), 0x200)
};

static const PartStep f04_s3[] = {
	W(PAD(0), 0x200), W(PAD(26), 0x200), W(0x24, 0x4000001), W(0x08, 0x4000001),
	W(PAD(0), 0x2200), W(PAD(26), 0x2200), W(PAD(0), 0x1200), W(PAD(26), 0x1200),
	W(PAD(0), 0x200), W(PAD(26), 0x200)
};

static const PartStep f05[] = {
	W(PAD(0), 0x1200), W(PIN(0), 4), W(0x24, 1), W(0x08, 1), W(0x0c, 1),
	W(PAD(0), 0x1300), W(0x08, 1), W(0x0c, 1), W(0x08, 1),
	D(0, 0), D(0, 1), W(0x0c, 1), W(0x08, 1), D(0, 0), W(PIN(0), 0)
};

static PartStep f06[2][57];

static void fill_routes(unsigned config)
{
	uint32 simple = config == C3 ? 128 : 256;
	uint32 routes[] = {simple, 45, 7};
	uint32 k = 0;

	f06[config][k++] = (PartStep)W(PAD(0), 0x1200);
	f06[config][k++] = (PartStep)W(0x08, 1);
	f06[config][k++] = (PartStep)S(0, 1);
	for (uint32 enable = 0; enable < 2; enable++) {
		f06[config][k++] = (PartStep)W(0x20, enable);
		for (uint32 i = 0; i < PART_COUNT(routes); i++) {
			for (uint32 flags = 0; flags < 8; flags++) {
				f06[config][k++] = (PartStep)W(SEL(0), routes[i] + flags * 2 * simple);
			}
		}
	}
	f06[config][k++] = (PartStep)S(1, 1);
	f06[config][k++] = (PartStep)W(SEL(0), simple - 1);
	f06[config][k++] = (PartStep)S(1, 0);
	f06[config][k++] = (PartStep)W(PAD(0), 0x2300);
	TEST_CHECK(k == PART_COUNT(f06[config]));
}

static const PartStep f07[] = {
	W(PAD(0), 0x1200), W(PAD(1), 0x1200), W(PAD(2), 0x1200),
	W(SEL(0), 45), W(SEL(1), 45), W(SEL(2), 45), S(0, 1), S(1, 1), S(0, 0), S(0, 1),
	W(SEL(0), 7), W(SEL(1), 7), W(SEL(2), 7), S(0, 0), S(0, 1), Z, W(SEL(0), 45)
};

static const PartStep f08[] = {
	W(PAD(0), 0), W(PAD(0), 0x100), W(PAD(0), 0x80), W(PAD(0), 0x180),
	W(PAD(0), 0x380), W(PAD(0), 0x180), W(PAD(0), 0x100), W(PAD(0), 0)
};

static PartStep f09[8 * 17];

static void fill_edges(void)
{
	uint32 k = 0;

	for (uint32 mode = 0; mode < 8; mode++) {
		f09[k++] = (PartStep)W(PIN(1), mode * 128);
		f09[k++] = (PartStep)W(PAD(1), 0x1200);
		f09[k++] = (PartStep)W(0x4c, 2);
		f09[k++] = (PartStep)D(1, 1);
		f09[k++] = (PartStep)W(0x4c, 2);
		f09[k++] = (PartStep)D(1, 0);
		f09[k++] = (PartStep)W(0x24, 2);
		f09[k++] = (PartStep)W(0x4c, 2);
		f09[k++] = (PartStep)W(0x08, 2);
		f09[k++] = (PartStep)W(0x4c, 2);
		f09[k++] = (PartStep)W(PAD(1), 0x1000);
		f09[k++] = (PartStep)W(0x4c, 2);
		f09[k++] = (PartStep)W(PAD(1), 0x1200);
		f09[k++] = (PartStep)W(0x4c, 2);
		f09[k++] = (PartStep)W(0x0c, 2);
		f09[k++] = (PartStep)W(0x28, 2);
		f09[k++] = (PartStep)W(0x4c, 2);
	}
	TEST_CHECK(k == PART_COUNT(f09));
}

static const PartStep f10[] = {
	W(PAD(1), 0x200), W(PIN(1), 0x2200), R(0x14c, 2), W(0x4c, 2), R(0x44, 2),
	D(1, 1), R(0x14c, 0), W(0x4c, 2), R(0x44, 0), W(PIN(1), 0x2280),
	W(0x44, 0), R(0x44, 2), D(1, 0), W(0x4c, 2), R(0x44, 0)
};

static const PartStep f11[] = {
	W(0x48, 1), W(PIN(0), 0x2000), R(0x5c, 1), R(0x60, 0), W(PIN(0), 0x6000),
	R(0x5c, 1), R(0x60, 1), W(PIN(0), 0x4000), R(0x5c, 0), R(0x60, 1),
	W(0x4c, 1), W(0x48, 1), Z
};

static const PartStep f12[] = {
	W(PAD(0), 0x1300), W(0x08, 1), W(0x24, 1), D(0, 0), D(0, 0), W(0x28, 1),
	W(0x24, 1), W(0x0c, 1), D(0, 1), W(0x28, 1)
};

static const PartStep f13_c3[] = {
	R(0x38, 8), Z, BAD(READ, 0, 2), D(2, 1), D(9, 0), R(0x38, 1), D(8, 1), R(0x38, 1),
	Z, R(0x38, 5), Z, W(0xffc, 0), D(2, 0), R(0x38, 5), Z, R(0x38, 4)
};

static const PartStep f13_s3[] = {
	R(0x38, 8), Z, BAD(WRITE, 0, 2), D(46, 1), D(0, 0), R(0x38, 4), D(45, 1), R(0x38, 4),
	Z, R(0x38, 20), Z, R(0x100, 0), D(3, 1), R(0x38, 20), Z, R(0x38, 52)
};

static const PartStep f14[] = {
	W(PAD(32), 0x1200), W(PAD(48), 0x1200), W(PIN(32), 0x6080), W(PIN(48), 0x2100),
	W(0x30, 0x10001), W(0x14, 0x10001), R(0x40, 0x11081), R(0x68, 1), R(0x6c, 1),
	W(0x18, 0x10001), R(0x50, 0x10001), R(0x68, 0x10001), W(0x58, 0x10001), R(0x50, 0),
	W(PAD(22), 0xffff), W(PAD(23), 0xffff), W(PAD(24), 0xffff), W(PAD(25), 0xffff),
	R(PAD(22), 0), R(PAD(23), 0), R(PAD(24), 0), R(PAD(25), 0),
	W(0x48, 0x3c00000), W(PIN(22), 0x6000), W(PIN(25), 0x6000), R(0x5c, 0), R(0x60, 0),
	W(SEL(32), 45), W(SEL(0), 45), S(0, 1), S(0, 0), S(1, 1), W(SEL(48), 255), S(1, 0)
};

static const PartStep f15[] = {
	W(0x62c, 0), R(0x62c, 0),
	W(PAD(0), 0x1200), W(PIN(0), 0x2180), W(0x24, 1),
	{0, {WRITE, WORD(0x08), 1}, 0, "p1 h0 i1 e0"},
	R(0x5c, 1), W(0x08, 1), W(0x0c, 1),
	{0, {WRITE, WORD(0x4c), 1}, 0, "i0 e0"},
	W(0x28, 1), {0, {DRIVE, 0, 1}, 0, "p1 h0 i1"}, R(0x44, 1),
	{0, {WRITE, WORD(0x4c), 1}, 0, "i0 e0"}, W(PIN(0), 0x2080), W(SEL(0), 45),
	{0, {SIGNAL, 0, 1}, 0, "p1 h0 i1"}, Z
};

static std_bool high_irq(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->irq[0];
}

static std_bool hidden(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->outside[0] == 1 && f->level[0];
}

static std_bool pulled(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->level[0] && !f->outside[0] && f->reg[PAD(0) / 4] == 0x100;
}

static std_bool routed(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->signal[0] && f->signal[1] && f->reg[SEL(0) / 4] == 45 && f->level[0] &&
		f->reg[SEL(1) / 4] == 45 && f->reg[SEL(2) / 4] == 45;
}

static std_bool strapping(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->open && f->outside[f->config == C3 ? 2 : 46] == 2;
}

static std_bool always(const void *context)
{
	(void)context;
	return TRUE;
}

static std_bool empty_bank(const void *context)
{
	const F *f = context;

	return f->config != C3 && !bits(f, 0, 0);
}

static std_bool low(const void *context)
{
	const F *f = context;

	return !f->level[0];
}

static std_bool requesting(const void *context)
{
	return want(context, 1);
}

static std_bool open_strap(const void *context)
{
	const F *f = context;

	return f->open && f->reg[0x38 / 4] != 0;
}

static std_bool idle(const void *context)
{
	const F *f = context;

	return !f->irq[0];
}

static void reentrant(void)
{
	World *w = open_world(C3, FALSE);
	const AthrillDeviceMmioOps *mmio = models[C3]->mmio;
	uint64 value;

	TEST_CHECK(!mmio->write(w->gpio, BASE + PAD(0), 4, 0x1200));
	TEST_CHECK(!mmio->write(w->gpio, BASE + PAD(1), 4, 0x1200));
	TEST_CHECK(!mmio->write(w->gpio, BASE + PIN(0), 4, 0x80));
	TEST_CHECK(!mmio->write(w->gpio, BASE + PIN(1), 4, 0x80));
	TEST_CHECK(!mmio->write(w->gpio, BASE + PIN(2), 4, 0x2080));
	TEST_CHECK(!mmio->write(w->gpio, BASE + 0x24, 4, 3));
	w->reenter = TRUE;
	TEST_CHECK(!mmio->write(w->gpio, BASE + 0x08, 4, 3) && !w->reenter);
	TEST_CHECK(!mmio->read(w->gpio, BASE + 0x44, 4, &value) && value == 7);
	TEST_CHECK(!mmio->read(w->gpio, BASE + 0x5c, 4, &value) && value == 4);
	PartX *saved = part_save(w);

	TEST_CHECK(part_value(saved, "irq") == 1);
	part_free(saved);
	close_world(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 32};
	static const char *const each[] = {
		"out", "enable", "status", "level", "pin", "out_sel", "mux", "outside", "in_sel", "kept", "signal", "irq", NULL
	};
	static const PartScript scripts[] = {
		PART_SLOW_SCRIPT("F02 S3", S3, f02[S3]), PART_SLOW_SCRIPT("F02 C3", C3, f02[C3]),
		PART_SLOW_SCRIPT("F01 C3", C3, f01[C3]), PART_SLOW_SCRIPT("F01 S3", S3, f01[S3]),
		PART_SCRIPT("F03 C3", C3, f03[C3]), PART_SCRIPT("F03 S3", S3, f03[S3]),
		PART_SCRIPT("F04 C3", C3, f04_c3), PART_SCRIPT("F04 S3", S3, f04_s3),
		PART_SCRIPT("F05 C3", C3, f05), PART_SCRIPT("F05 S3", S3, f05),
		PART_SCRIPT("F06 C3", C3, f06[C3]), PART_SCRIPT("F06 S3", S3, f06[S3]),
		PART_SCRIPT("F07 C3", C3, f07), PART_SCRIPT("F07 S3", S3, f07),
		PART_SCRIPT("F08 C3", C3, f08), PART_SCRIPT("F08 S3", S3, f08),
		PART_SCRIPT("F09 C3", C3, f09), PART_SCRIPT("F09 S3", S3, f09),
		PART_SCRIPT("F10 C3", C3, f10), PART_SCRIPT("F10 S3", S3, f10),
		PART_SCRIPT("F11 C3", C3, f11), PART_SCRIPT("F11 S3", S3, f11),
		PART_SCRIPT("F11 S3 CPU only", S3_CPU, f11),
		PART_SCRIPT("F12 C3", C3, f12), PART_SCRIPT("F12 S3", S3, f12),
		PART_SCRIPT("F13 C3", C3, f13_c3), PART_SCRIPT("F13 S3", S3, f13_s3),
		PART_SCRIPT("F14 S3", S3, f14), PART_SCRIPT("F15 C3", C3, f15), PART_SCRIPT("F15 S3", S3, f15)
	};
	static const PartMoment moments[] = {
		{"Interrupt high", high_irq}, {"Hidden low", hidden}, {"Pull alone", pulled},
		{"Routed and unused signals", routed}, {"Open straps", strapping}
	};
	static const PartBad bad[] = {
		{"C01", "outside[0]", 3, always}, {"C01", "pin[0]", 0x20, always},
		{"C01", "level[0]", 1U << 22, empty_bank},
		{"C02", "level[0]", 1, low}, {"C03", "status[0]", 0, requesting},
		{"C04", "strap", 0, open_strap}, {"C05", "irq[0]", 1, idle}
	};
	static const PartNeedless needless[] = {
		{"limit out", "only real pins are sampled"}, {"limit enable", "only real pins are sampled"},
		{"limit status", "only real pins are routed"}, {"limit level", "only real pins are sampled"},
		{"limit pin", "only individual bits are used"}, {"limit out_sel", "the signal search is bounded"},
		{"limit outside", "compared with constants"}, {"limit in_sel", "only read back"},
		{"limit kept", "only read back"}, {"limit strap", "only read back"},
		{"refuse level outside GPIO pins", "only real pins are sampled"},
		{"refuse reserved GPIO pin bits", "reserved bits affect only readback"},
		{"refuse GPIO level disagrees with its drivers", "a wrong level can trigger an edge"},
		{"refuse missing GPIO level interrupt", "the interrupt would be lost"},
		{"refuse GPIO straps disagree with pins", "a wrong strap could be read"},
		{"refuse GPIO interrupt disagrees with status", "the line would differ from the controller"},
		{"refuse reserved GPIO register bits", "reserved bits affect only readback"},
		{"refuse reserved GPIO strap bits", "reserved bits affect only readback"}
	};
	const PartCheck check = {
		.name = "esp32-gpio", .state = models[C3]->state, .configs = 3, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .needless = needless,
		.needless_count = PART_COUNT(needless), .more = reentrant, .runs = 6, .steps = 120
	};

	TEST_CHECK(models[C3]->state->version == 1 && models[S3]->state->version == 1);
	TEST_CHECK(models[C3]->state->fields == models[S3]->state->fields);
	fill_scripts(C3);
	fill_scripts(S3);
	fill_routes(C3);
	fill_routes(S3);
	fill_edges();
	return part_check_main(&check, argc, argv);
}
