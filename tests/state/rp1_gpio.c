/* docs/design/state/rp1-gpio.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "rp1_gpio.h"

#include <stdlib.h>

enum { TICK, READ, WRITE, LINE, RESET };
#define WORD(offset) ((uint64)(offset) | (4ULL << 32))
#define LINES(X) X(Z01) X(A01) X(H01) X(H02) X(H03) X(H04) X(E01) X(E02) X(E03) \
	X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(W01) X(W02) X(W03) X(W04) X(W05)
PART_LINES(LINES);

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = calloc(1U, sizeof(*w));

	(void)config;
	(void)restoring;
	TEST_CHECK(w);
	w->output = part_output;
	setup(w);
	return w;
}

static void close_world(void *world)
{
	World *w = world;

	model->destroy(w->gpio);
	free(w);
}

static void *instance(void *world)
{
	return ((World *)world)->gpio;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 address = BASE + (uint32)e->a;
	uint32 size = (uint32)(e->a >> 32);
	AthrillDeviceTickResult tick = {0};
	uint64 value;

	switch (e->op) {
	case TICK:
		TEST_CHECK(model->tick(w->gpio, clock, &tick) == 0 && tick.can_skip);
		return tick.next_event_interval;
	case RESET:
		return (uint64)model->reset(w->gpio);
	case LINE:
		drive(w, (uint32)e->a, e->b != 0U);
		return 0U;
	case READ:
		return model->mmio->read(w->gpio, address, size, &value) == 0 ? value : UINT64_MAX;
	default:
		return (uint64)model->mmio->write(w->gpio, address, size, e->b);
	}
}

typedef struct {
	uint32 ctrl[PINS], pad[PINS], edges[PINS], outside[PINS], level[PINS];
	uint32 out[3], oe[3], voltage[3], enable[3][3], force[3][3];
} F;

static uint32 width(uint32 b)
{
	return starts[b + 1U] - starts[b];
}

static uint32 bit(uint32 word, uint32 n)
{
	return (word >> n) & 1U;
}

static uint32 over(uint32 value, uint32 mode)
{
	static const uint32 table[4][2] = { {0U, 1U}, {1U, 0U}, {0U, 0U}, {1U, 1U} };

	return table[mode & 3U][value];
}

static uint32 signals(const F *f, uint32 b, uint32 n)
{
	uint32 c = f->ctrl[starts[b] + n];
	uint32 out = (c % 32U == 5U) ? bit(f->out[b], n) : 0U;
	uint32 oe = (c % 32U == 5U) ? bit(f->oe[b], n) : 0U;

	return 0x100U * out + 0x200U * over(out, c >> 12) + 0x1000U * oe + 0x2000U * over(oe, c >> 14);
}

static uint32 level(const F *f, uint32 b, uint32 n)
{
	uint32 p = starts[b] + n;
	uint32 s = signals(f, b, n);

	if (bit(s, 13U) && !bit(f->pad[p], 7U)) {
		L(H01);
		return bit(s, 9U);
	}
	if (f->outside[p]) {
		L(H02);
		return f->outside[p] - 1U;
	}
	if ((f->pad[p] & 12U) == 12U) {
		L(H03);
		return f->level[p];
	}
	L(H04);
	return (f->pad[p] & 12U) == 8U;
}

static uint32 input(const F *f, uint32 p)
{
	return bit(f->pad[p], 6U) * f->level[p];
}

static uint32 status(const F *f, uint32 b, uint32 n)
{
	uint32 p = starts[b] + n;
	uint32 in = input(f, p);
	uint32 c = f->ctrl[p];
	uint32 events = in ? 0x08800000U : 0x04400000U;

	if (f->edges[p] & 1U) {
		events |= 0x01100000U;
	}
	if (f->edges[p] & 2U) {
		events |= 0x02200000U;
	}
	uint32 combined = (events & c) != 0U;

	return signals(f, b, n) | (in * 0x60000U) | (over(in, c >> 16) << 19) | events |
		(combined << 28) | (over(combined, c >> 30) << 29);
}

static uint32 bits(const F *f, uint32 b, uint32 pos)
{
	uint32 result = 0U;

	for (uint32 n = 0U; n < width(b); n++) {
		result |= bit(status(f, b, n), pos) << n;
	}
	return result;
}

static uint32 irq(const F *f, uint32 b)
{
	return (bits(f, b, 29U) & f->enable[b][2]) != 0U || f->force[b][2] != 0U;
}

static void reset(F *f)
{
	L(Z01);
	for (uint32 b = 0U; b < 3U; b++) {
		if (irq(f, b)) {
			part_output('j', b);
		}
		f->out[b] = 0U;
		f->oe[b] = 0U;
		f->voltage[b] = 0U;
		for (uint32 d = 0U; d < 3U; d++) {
			f->enable[b][d] = 0U;
			f->force[b][d] = 0U;
		}
		for (uint32 n = 0U; n < width(b); n++) {
			uint32 p = starts[b] + n;

			f->ctrl[p] = 0x9FU;
			f->pad[p] = p < 9U ? 0x9AU : 0x96U;
			f->edges[p] = 0U;
			f->level[p] = level(f, b, n);
			part_output(f->level[p] ? 'h' : 'l', p);
		}
	}
}

static void start(void *context, unsigned config)
{
	(void)config;
	reset(context);
}

static uint32 read_word(const F *f, uint32 w, uint32 b, uint32 reg)
{
	if (w == IO && reg < 8U * width(b)) {
		L(Q01);
		return reg % 8U ? f->ctrl[starts[b] + reg / 8U] : status(f, b, reg / 8U);
	}
	if (w == IO && reg >= 0x100U && reg <= 0x124U) {
		L(Q02);
		if (reg == 0x100U) {
			return bits(f, b, 29U);
		}
		uint32 d = (reg - 0x104U) / 12U;

		if (reg == 0x104U + 12U * d) {
			return f->enable[b][d];
		}
		if (reg == 0x108U + 12U * d) {
			return f->force[b][d];
		}
		return (bits(f, b, 29U) & f->enable[b][d]) | f->force[b][d];
	}
	if (w == RIO && reg < 16U) {
		L(Q03);
		if (reg == 0U) {
			return f->out[b];
		}
		return reg == 4U ? f->oe[b] : bits(f, b, 19U);
	}
	if (w == PADS && reg <= width(b) * 4U) {
		L(Q04);
		return reg == 0U ? f->voltage[b] : f->pad[starts[b] + reg / 4U - 1U];
	}
	L(Q05);
	return 0U;
}

static void write_word(F *f, uint32 w, uint32 b, uint32 reg, uint32 alias, uint32 value)
{
	uint32 old = read_word(f, w, b, reg);
	uint32 mask = (1U << width(b)) - 1U;
	uint32 word = value;

	if (alias == XOR) {
		word ^= old;
	} else if (alias == SET) {
		word |= old;
	} else if (alias == CLEAR) {
		word = old & ~value;
	}
	if (w == IO && reg < 8U * width(b) && reg % 8U) {
		uint32 p = starts[b] + reg / 8U;

		L(W01);
		if (alias != CLEAR && bit(value, 28U)) {
			f->edges[p] = 0U;
		}
		f->ctrl[p] = word & 0xCFF3FFFFU;
	} else if (w == IO && reg >= 0x104U && reg < 0x124U && reg % 12U != 4U) {
		uint32 d = (reg - 0x104U) / 12U;

		L(W02);
		if (reg == 0x104U + 12U * d) {
			f->enable[b][d] = word & mask;
		} else {
			f->force[b][d] = word & mask;
		}
	} else if (w == RIO && reg <= 4U) {
		L(W03);
		if (reg == 0U) {
			f->out[b] = word & mask;
		} else {
			f->oe[b] = word & mask;
		}
	} else if (w == PADS && reg <= 4U * width(b)) {
		L(W04);
		if (reg == 0U) {
			f->voltage[b] = word & 1U;
		} else {
			f->pad[starts[b] + reg / 4U - 1U] = word & 255U;
		}
	} else {
		L(W05);
	}
}

static void update(F *f, const F *old, uint32 b, const PartEvent *e)
{
	for (uint32 n = 0U; n < width(b); n++) {
		uint32 p = starts[b] + n;

		f->level[p] = level(f, b, n);
		if (input(old, p) != input(f, p)) {
			L(E02);
			f->edges[p] |= input(f, p) ? 2U : 1U;
		}
		if (old->level[p] != f->level[p] || (e->op == LINE && e->a == p)) {
			part_output(f->level[p] ? 'h' : 'l', p);
		}
	}
	if (irq(f, b) != irq(old, b)) {
		L(E03);
		part_output(irq(f, b) ? 'i' : 'j', b);
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	F old = *f;
	uint32 offset = (uint32)e->a;
	uint32 w = offset & 0xFFFF0000U;
	uint32 b = (offset >> 14) & 3U;
	uint32 reg = offset & 0xFFFU;

	(void)clock;
	(void)known;
	if (e->op == TICK) {
		return PART_NO_CLOCK;
	}
	if (e->op == RESET) {
		reset(f);
		return 0U;
	}
	if (e->op == LINE) {
		L(E01);
		b = offset < 28U ? 0U : offset < 34U ? 1U : 2U;
		if (f->outside[offset] == (e->b ? 2U : 1U) && f->level[offset] == e->b) {
			return 0U;
		}
		f->outside[offset] = e->b ? 2U : 1U;
	} else {
		if ((e->a >> 32) != 4U || w > PADS || b >= 3U || reg % 4U) {
			L(A01);
			return UINT64_MAX;
		}
		if (e->op == READ) {
			return read_word(f, w, b, reg);
		}
		write_word(f, w, b, reg, offset & 0x3000U, (uint32)e->b);
	}
	update(f, &old, b, e);
	return 0U;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	for (uint32 b = 0U; b < 3U; b++) {
		part_x(to, "out", f->out[b]);
		part_x(to, "oe", f->oe[b]);
		part_x(to, "voltage", f->voltage[b]);
		for (uint32 d = 0U; d < 3U; d++) {
			part_x(to, "inte", f->enable[b][d]);
			part_x(to, "intf", f->force[b][d]);
		}
		for (uint32 p = starts[b]; p < starts[b + 1U]; p++) {
			part_x(to, "pins.ctrl", f->ctrl[p]);
			part_x(to, "pins.pad", f->pad[p]);
			part_x(to, "pins.edges", f->edges[p]);
			part_x(to, "pins.outside", f->outside[p]);
			part_x(to, "pins.level", f->level[p]);
		}
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;

	(void)clock;
	PART_CHECK(part_value(saved, "out[1]") < 64U, "C01");
	PART_CHECK((part_value(saved, "pins.ctrl[0]") & ~0xCFF3FFFFU) == 0U, "C02");
	PART_CHECK(part_value(saved, "pins.edges[0]") <= 3U && part_value(saved, "pins.outside[0]") <= 2U, "C03");
	PART_CHECK(part_value(saved, "pins.level[0]") == level(f, 0U, 0U), "C04");
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 sizes[] = {4U, 4U, 4U, 4U, 1U, 2U, 8U};
	uint32 b = part_random(random, 3U);
	uint32 n = part_random(random, width(b));
	uint32 choice = part_random(random, 100U);
	uint32 offset = BANK(b) + XOR * part_random(random, 4U);
	uint32 value = part_random(random, UINT32_MAX);

	(void)context;
	if (choice < 20U) {
		return (PartEvent){ LINE, starts[b] + n, value & 1U };
	}
	if (choice < 40U) {
		offset += CTRL(n);
	} else if (choice < 60U) {
		offset += PADS + PAD(n);
	} else if (choice < 75U) {
		offset += RIO + 4U * part_random(random, 4U);
	} else if (choice < 90U) {
		offset += 0x100U + 4U * part_random(random, 10U);
	} else if (choice < 98U) {
		offset += part_random(random, 0x1000U);
		return (PartEvent){ READ, offset | ((uint64)PART_PICK(random, sizes) << 32), 0U };
	} else {
		return (PartEvent){ choice == 98U ? RESET : TICK, 0U, 0U };
	}
	return (PartEvent){ part_random(random, 4U) ? WRITE : READ, WORD(offset), value };
}

#define W(offset, value) { 0U, { WRITE, WORD(offset), value }, 0, NULL }
#define R(offset, value) { 0U, { READ, WORD(offset), 0U }, value, "" }
#define IN(pin, value) { 0U, { LINE, pin, value }, 0, NULL }

static const PartStep edge[] = {
	R(CTRL(0U), 0x9FU), R(PADS + PAD(0U), 0x9AU), R(STATUS(0U), 0x04400000U),
	W(CTRL(0U), 0x200005U), W(RIO + 4U, 1U), W(PADS + PAD(0U), 0x40U),
	W(0x11CU, 1U), W(RIO + SET, 1U), R(0x124U, 1U), R(STATUS(0U), 0x3AAE3300U),
	W(RIO + CLEAR, 1U), R(STATUS(0U), 0x37703000U), W(CTRL(0U) + SET, 0x10000000U),
	R(0x124U, 0U), R(STATUS(0U), 0x04403000U), W(0x124U, 1U), R(0x124U, 0U),
	{ 0U, { READ, 2ULL << 32, 0U }, -1, "" }, { 0U, { RESET, 0U, 0U }, 0, NULL }
};

static const PartStep keeper[] = {
	W(PADS + PAD(12U), 0x48U), R(RIO + 8U, 4096U), W(PADS + PAD(12U), 0x4CU),
	W(CTRL(12U) + XOR, 0x10000000U), R(STATUS(12U), 0x088E0000U),
	W(PADS + PAD(12U), 0x44U), R(STATUS(12U), 0x05500000U), W(PADS + PAD(12U), 0x4CU),
	R(RIO + 12U, 0U), W(PADS + PAD(12U), 0x48U), IN(12U, 0U), R(RIO + 8U, 0U)
};

/* Change each pin away from reset, then expose the latched edges and the
 * hidden drive in separate steps. Each bank also exercises all three routes.
 */
static PartStep all[3U * 18U + PINS * 10U];

static void fill_script(void)
{
	uint32 k = 0U;

	for (uint32 b = 0U; b < 3U; b++) {
		uint32 base = BANK(b);
		uint32 mask = (1U << width(b)) - 1U;

		all[k++] = (PartStep)W(PADS + base, 1U);
		all[k++] = (PartStep)W(RIO + base, mask);
		all[k++] = (PartStep)W(RIO + base + 4U, mask);
		for (uint32 d = 0U; d < 3U; d++) {
			all[k++] = (PartStep)W(base + 0x104U + 12U * d, mask);
			all[k++] = (PartStep)W(base + 0x108U + 12U * d, 1U);
			all[k++] = (PartStep)R(base + 0x104U + 12U * d, mask);
			all[k++] = (PartStep)R(base + 0x108U + 12U * d, 1U);
		}
		all[k++] = (PartStep)R(PADS + base, 1U);
		all[k++] = (PartStep)R(RIO + base, mask);
		all[k++] = (PartStep)R(RIO + base + 4U, mask);
		for (uint32 n = 0U; n < width(b); n++) {
			uint32 pin = starts[b] + n;
			uint32 ctrl = base + CTRL(n);
			uint32 pad = PADS + base + PAD(n);

			all[k++] = (PartStep)W(pad, 0x40U);
			all[k++] = (PartStep)W(ctrl, 0x200005U);
			all[k++] = (PartStep)IN(pin, 0U);
			all[k++] = (PartStep)W(ctrl, 0x203005U);
			all[k++] = (PartStep)W(ctrl, 0x202005U);
			all[k++] = (PartStep)W(ctrl, 0x200005U);
			all[k++] = (PartStep)W(pad, 0x4CU);
			all[k++] = (PartStep)R(ctrl, 0x200005U);
			all[k++] = (PartStep)R(ctrl - 4U, 0x3BBE3300U);
			all[k++] = (PartStep)W(ctrl, 0x208005U);
		}
	}
	TEST_CHECK(k == PART_COUNT(all));
}

static std_bool latched(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return (f->edges[0] & 2U) && irq(f, 0U);
}

static std_bool hidden_low(const void *context)
{
	const F *f = context;

	return f->outside[0] == 1U && f->level[0] && bit(signals(f, 0U, 0U), 13U);
}

static std_bool driven(const void *context, const PartEvent *last, uint64 clock)
{
	(void)last;
	(void)clock;
	return hidden_low(context);
}

static std_bool pulled(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->pad[12] == 0x48U && !f->outside[12] && f->level[12];
}

static std_bool always(const void *context)
{
	(void)context;
	return TRUE;
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0U, 1U};
	static const char *const each[] = {
		"out", "oe", "voltage", "inte", "intf", "pins.ctrl", "pins.pad", "pins.edges", "pins.outside",
		"pins.level", NULL
	};
	static const PartScript scripts[] = {
		PART_SCRIPT("F01", 0U, edge), PART_SCRIPT("F02", 0U, keeper), PART_SLOW_SCRIPT("F03", 0U, all)
	};
	static const PartMoment moments[] = { {"S01", latched}, {"S02", driven}, {"S03", pulled} };
	static const PartBad bad[] = {
		{"C01", "out[1]", 64U, always}, {"C02", "pins.ctrl[0]", 0x10000000U, always},
		{"C03", "pins.edges[0]", 4U, always}, {"C03", "pins.outside[0]", 3U, always},
		{"C04", "pins.level[0]", 0U, hidden_low}
	};
	static const PartNeedless needless[] = {
		{"limit out", "only real pins are sampled"}, {"limit oe", "only real pins are sampled"},
		{"limit voltage", "only read back"}, {"limit inte", "only used as a mask"},
		{"limit intf", "only used as a mask"}, {"limit pins.ctrl", "only bit fields are used"},
		{"limit pins.edges", "only used in STATUS"}, {"limit pins.outside", "only compared with constants"},
		{"refuse invalid GPIO control bits", "reserved bits affect only readback"},
		{"refuse GPIO level disagrees with its drivers", "a wrong level can cause a spurious edge"}
	};
	const PartCheck check = {
		.name = "rp1-gpio", .state = model->state, .configs = 1U, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = { TICK, 0U, 0U }, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .needless = needless,
		.needless_count = PART_COUNT(needless), .runs = 4U, .steps = 120U
	};

	fill_script();
	return part_check_main(&check, argc, argv);
}
