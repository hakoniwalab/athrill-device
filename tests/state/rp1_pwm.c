/* docs/design/state/rp1-pwm.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "rp1_pwm.h"

#include <stdlib.h>

enum { TICK, READ, WRITE, RESET };
#define RATE 216000000U
#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) \
	X(E01) X(E02) X(E03) X(E04) X(D01)
PART_LINES(LINES);

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = calloc(1U, sizeof(*w));

	(void)config;
	(void)restoring;
	TEST_CHECK(w);
	w->rate = RATE;
	setup(w);
	w->edge = part_output;
	return w;
}

static void close_world(void *world)
{
	World *w = world;

	model->destroy(w->pwm);
	free(w);
}

static void *instance(void *world)
{
	return ((World *)world)->pwm;
}

static void carry(void *from, void *to)
{
	((World *)to)->levels = ((World *)from)->levels;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceTickResult tick = {0};
	uint64 value;

	w->clock = clock;
	switch (e->op) {
	case TICK:
		TEST_CHECK(model->tick(w->pwm, clock, &tick) == 0 && tick.can_skip);
		return tick.next_event_interval;
	case RESET:
		return (uint64)model->reset(w->pwm);
	case READ:
		return model->mmio->read(w->pwm, BASE + e->a, 4U, &value) == 0 ? value : UINT64_MAX;
	default:
		return (uint64)model->mmio->write(w->pwm, BASE + e->a, 4U, e->b);
	}
}

typedef struct {
	uint32 active, period, mark;
	std_bool high;
	uint64 start;
} Wave;

typedef struct {
	uint32 reg[25], enabled, warnings, levels;
	uint64 now;
	Wave wave[4];
} F;

static std_bool runs(const F *f, uint32 i)
{
	return (f->enabled & (1U << i)) && (f->wave[i].active & 0x77U) == 1U;
}

static std_bool moves(const F *f, uint32 i)
{
	const Wave *c = &f->wave[i];

	return runs(f, i) && c->mark && c->mark < c->period;
}

static void show(F *f, uint32 i)
{
	const Wave *c = &f->wave[i];
	uint32 level = (runs(f, i) && c->high) ^ ((c->active >> 3) & 1U);

	L(E01);
	if (((f->levels >> i) & 1U) != level) {
		f->levels ^= 1U << i;
		part_output((char)('a' + i), level);
	}
}

static void begin(F *f, uint32 i, uint64 start)
{
	Wave *c = &f->wave[i];

	L(E02);
	c->start = start;
	c->period = f->reg[RANGE(i) / 4U];
	c->mark = f->reg[DUTY(i) / 4U];
	c->high = c->period && c->mark;
}

/* The reference keeps the start in units of 1/HZ of a target clock. */
static uint64 edge(const Wave *c)
{
	uint64 counts = c->high ? c->mark : c->period;

	return (c->start + counts * RATE + HZ - 1U) / HZ;
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 next = PART_NO_CLOCK;

	for (uint32 i = 0U; i < 4U; i++) {
		if (moves(f, i) && edge(&f->wave[i]) < next) {
			next = edge(&f->wave[i]);
		}
	}
	return next;
}

static void advance(F *f)
{
	for (uint32 i = 0U; i < 4U; i++) {
		Wave *c = &f->wave[i];

		while (moves(f, i) && edge(c) <= f->now) {
			if (c->high) {
				L(E03);
				c->high = FALSE;
			} else {
				L(E04);
				begin(f, i, c->start + (uint64)c->period * RATE);
			}
			show(f, i);
		}
	}
}

static void reset(F *f)
{
	uint32 warnings = f->warnings;

	L(Z01);
	for (uint32 i = 0U; i < 4U; i++) {
		f->wave[i].active = 0U;
		f->enabled = 0U;
		show(f, i);
	}
	memset(f, 0, sizeof(*f));
	f->warnings = warnings;
	f->reg[1] = 0x20000U;
	for (uint32 i = 0U; i < 4U; i++) {
		f->reg[CTRL(i) / 4U] = 0x100U;
		f->wave[i].active = 0x100U;
	}
}

static void start(void *context, unsigned config)
{
	(void)config;
	reset(context);
}

static void update(F *f)
{
	uint32 previous = f->enabled;

	L(W02);
	f->enabled = f->reg[0];
	for (uint32 i = 0U; i < 4U; i++) {
		Wave *c = &f->wave[i];
		std_bool was = (previous & (1U << i)) && (c->active & 0x77U) == 1U;

		c->active = f->reg[CTRL(i) / 4U];
		if (f->enabled & (1U << i)) {
			uint32 mode = c->active & 7U;

			if (mode > 1U) {
				f->warnings |= 1U << mode;
			}
			f->warnings |= (c->active & 0x70U) << 4;
			if (f->reg[PHASE(i) / 4U]) {
				f->warnings |= 0x800U;
			}
		}
		if (!was && runs(f, i)) {
			begin(f, i, f->now * HZ);
		}
		show(f, i);
	}
}

static void write_word(F *f, uint32 r, uint32 v)
{
	if (r == 0U) {
		L(W01);
		f->reg[0] = v & 15U;
		if (v & UPDATE) {
			update(f);
		}
	} else if (r == 4U || r == 8U || r == 12U) {
		L(W03);
		f->reg[r / 4U] = r == 4U ? v & 0x801FF820U : v;
	} else if (r == 16U) {
		L(W04);
		f->warnings |= 0x1000U;
	} else if (r < 0x54U) {
		uint32 i = (r - 20U) / 16U;

		L(W05);
		f->reg[r / 4U] = r == CTRL(i) ? v & 0xFFFFF1FFU : v;
		if (r == PHASE(i) && v && (f->enabled & (1U << i))) {
			f->warnings |= 0x800U;
		}
		if ((r == RANGE(i) || r == DUTY(i)) && runs(f, i) && !moves(f, i)) {
			begin(f, i, f->now * HZ);
			show(f, i);
		}
	} else if (r == 0x58U || r == 0x5CU) {
		L(W06);
		f->reg[r / 4U] = v & 511U;
		if (v & 511U) {
			f->warnings |= r == 0x58U ? 0x2000U : 0x4000U;
		}
	} else {
		L(W07);
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint64 next;

	(void)known;
	f->now = clock;
	if (e->op == RESET) {
		reset(f);
		return 0U;
	}
	if (e->op == TICK) {
		L(D01);
		advance(f);
		next = due(f);
		return next == PART_NO_CLOCK ? next : next - clock;
	}
	if (e->a >= 0x100U || e->a % 4U) {
		L(A01);
		return UINT64_MAX;
	}
	if (e->op == READ) {
		if (e->a < 0x64U) {
			L(Q01);
			return f->reg[e->a / 4U];
		}
		L(Q02);
		return 0U;
	}
	if (e->a < 0x64U) {
		advance(f);
		write_word(f, (uint32)e->a, (uint32)e->b);
	}
	return 0U;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	part_x(to, "enables", f->reg[0]);
	part_x(to, "active_enables", f->enabled);
	part_x(to, "fifo_ctrl", f->reg[1]);
	part_x(to, "common_range", f->reg[2]);
	part_x(to, "common_duty", f->reg[3]);
	part_x(to, "inte", f->reg[22]);
	part_x(to, "intf", f->reg[23]);
	part_x(to, "warnings", f->warnings);
	for (uint32 i = 0U; i < 4U; i++) {
		const Wave *c = &f->wave[i];

		part_x(to, "ctrl", f->reg[CTRL(i) / 4U]);
		part_x(to, "active", c->active);
		part_x(to, "phase", f->reg[PHASE(i) / 4U]);
		part_x(to, "wave.rng", f->reg[RANGE(i) / 4U]);
		part_x(to, "wave.dat", f->reg[DUTY(i) / 4U]);
		part_x(to, "wave.period", c->period);
		part_x(to, "wave.mark", c->mark);
		part_x(to, "wave.high", c->high);
		part_x(to, "wave.start", c->start / HZ);
		part_x(to, "wave.start_fraction", c->start % HZ);
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	uint64 mark = part_value(saved, "wave.mark[0]");
	uint64 period = part_value(saved, "wave.period[0]");
	uint64 high = part_value(saved, "wave.high[0]");

	(void)context;
	PART_CHECK(!(part_value(saved, "ctrl[0]") & ~0xFFFFF1FFU), "C01");
	PART_CHECK(high ? mark && period : !period || !mark || mark < period, "C02");
	PART_CHECK(part_value(saved, "wave.start_fraction[0]") < HZ, "C03");
	PART_CHECK(part_value(saved, "wave.start[0]") <= clock, "C04");
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 values[] = { 0U, 1U, 2U, 3U, 5U, 7U, 9U, 15U, 17U, 33U, 65U, UINT32_MAX };
	uint32 word = part_random(random, 27U);
	uint32 value = PART_PICK(random, values);
	uint32 choice = part_random(random, 20U);

	(void)context;
	if (choice == 0U) {
		return (PartEvent){ RESET, 0U, 0U };
	}
	if (choice < 5U) {
		return (PartEvent){ READ, word * 4U, 0U };
	}
	if (choice < 9U) {
		return (PartEvent){ WRITE, 0U, value | UPDATE };
	}
	if (choice < 12U) {
		return (PartEvent){ WRITE, CTRL(word % 4U), value };
	}
	return (PartEvent){ WRITE, word * 4U, value };
}

#define W(reg, value) { 0U, { WRITE, reg, value }, 0, NULL }
#define R(reg, value) { 0U, { READ, reg, 0U }, value, "" }
#define T(wait, next) { wait, { TICK, 0U, 0U }, next, NULL }

static const PartStep pulse[] = {
	W(CTRL(0U), 1U), W(RANGE(0U), 10U), W(DUTY(0U), 3U), W(0U, UPDATE | 1U),
	T(0U, 13), T(9U, 4), W(0U, 0U), W(CTRL(0U), 9U), W(DUTY(0U), 5U),
	T(4U, 31), W(0U, UPDATE | 1U), T(31U, 21), T(21U, 22), T(22U, 21),
	W(0U, UPDATE), T(0U, -1)
};

static const PartStep registers[] = {
	W(4U, UINT32_MAX), W(8U, 20U), W(12U, 12U), W(16U, 0U), W(0x58U, 1U), W(0x5CU, 3U),
	W(0x54U, 2U), R(0x54U, 0), R(0x60U, 0), R(0x64U, 0), R(1U, -1), R(0x100U, -1),
	W(CTRL(3U), 0x79U), W(PHASE(3U), 2U), W(0U, UPDATE | 8U), T(0U, -1),
	W(CTRL(3U), 1U), W(0U, UPDATE | 8U), W(RANGE(3U), 3U), W(DUTY(3U), 3U), T(0U, -1)
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", 0U, pulse), PART_SCRIPT("F02", 0U, registers)
};

static const char *const checks[] = { "warnings", NULL };

static const PartNeedless needless[] = {
	{"limit enables", "only four enable bits are read"},
	{"limit active_enables", "only four enable bits are used"},
	{"limit fifo_ctrl", "readback only"},
	{"limit inte", "readback only"},
	{"limit intf", "readback only"},
	{"limit warnings", "only suppresses messages"},
	{"limit ctrl", "only individual bits are used"},
	{"limit active", "only individual bits are used"},
	{"refuse invalid PWM bits", "reserved bits affect readback and warnings"},
	{"refuse invalid PWM channel", "the generator handles a steady channel without advancing it"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = { 0U, 1U, 3U, 5U, 8U, 13U, 20U };
	const PartCheck check = {
		.name = "rp1-pwm", .state = model->state, .configs = 1U,
		.open = open_world, .close = close_world, .instance = instance, .model = call, .carry = carry,
		.formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event,
		.tick = { TICK, 0U, 0U }, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .checks = checks,
		.needless = needless, .needless_count = PART_COUNT(needless)
	};

	return part_check_main(&check, argc, argv);
}
