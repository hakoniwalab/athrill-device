/* docs/design/state/bcm2835-pm.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, RESET };
enum { RSTC = 0x1c, RSTS = 0x20, WDOG = 0x24, SPARE = 0x10c, LAST = 0x110, END = 0x114 };
enum { N1 = 1 };
#define BASE 0x3f100000U
#define PASSWORD 0x5a000000U
#define RUN (PASSWORD | 0x122U)
#define STOP (PASSWORD | 0x102U)
#define OFF (PASSWORD | 0x555U)

/* P */
typedef struct {
	uint64 rate;
	unsigned abi_minor;
	std_bool reset_hook;
} P;

enum { PLAIN, BOARD, SLOW, OLD, NO_RESET, CONFIG_COUNT };
static const P parameters[] = {
	{6553600, 23, TRUE}, {300000000, ATHRILL_DEVICE_ABI_MINOR, TRUE}, {100000, 23, TRUE}, {6553600, 22, TRUE}, {6553600, 23, FALSE}
};

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_bcm2835_pm_model;

typedef struct {
	P p;
	void *pm;
	uint64 clock, size;
	AthrillDeviceNode node;
	AthrillDeviceTargetOps target;
} World;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static uint64 time_now(void *context) { return world_of(context)->clock; }
static uint64 frequency(void *context) { return world_of(context)->p.rate; }

static void end_batch(void *context)
{
	(void)context;
	part_output('e', 0);
}

static void request_reset(void *context, uint32 reason)
{
	(void)context;
	part_output('r', reason);
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	*address = BASE;
	*size = ((World *)context)->size;
	return index == 0U ? 0 : -1;
}

static World *create_world(const P *p, uint64 size)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_reg = get_reg };
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->p = *p;
	w->size = size;
	w->node = (AthrillDeviceNode){ .path = "/power", .ops = &node, .context = w };
	w->target = (AthrillDeviceTargetOps){
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = p->abi_minor, .struct_size = sizeof(w->target),
		.time_now = time_now, .time_frequency_hz = frequency, .end_batch = end_batch,
		.request_system_reset = p->reset_hook ? request_reset : NULL
	};
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = create_world(&parameters[config], END);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs connect = {NULL, NULL};
	(void)restoring;
	if (model->create(&create, &w->pm) != 0 || model->connect(w->pm, &connect) != 0 || model->reset(w->pm) != 0) {
		part_fail("cannot create the power manager");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->pm);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->pm; }

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0;
	AthrillDeviceTickResult result = { .can_skip = FALSE };
	w->clock = clock;
	switch (e->op) {
	case TICK:
		if (model->tick(w->pm, clock, &result) != 0 || !result.can_skip) {
			part_fail("the tick fails");
		}
		return result.next_event_interval;
	case READ:
		return model->mmio->read(w->pm, BASE + offset_of(e), size_of(e), &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->pm, BASE + offset_of(e), size_of(e), e->b);
	default:
		return (uint64)(int64_t)model->reset(w->pm);
	}
}

/* F */

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(Q03) X(W01) X(W02) X(W03) X(W04) X(W05) X(D01) X(D02) X(D03) X(D04)
PART_LINES(LINES);

typedef struct {
	P p;
	uint32 reg[END / 4];
	std_bool runs;
	uint64 due, now;
} F;

static void reset(F *f)
{
	L(Z01);
	memset(f->reg, 0, sizeof(f->reg));
	f->reg[RSTC / 4] = 0x102;
	f->runs = FALSE;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->p = parameters[config];
	reset(f);
}

static uint64 left(const F *f, unsigned known)
{
	uint64 clocks = f->due > f->now ? f->due - f->now : 0U;
	if (known & N1) {
		uint64 count = f->p.rate / 65536U;
		return clocks / (count != 0U ? count : 1U);
	}
	return (clocks * 65536U + f->p.rate - 1U) / f->p.rate;
}

static uint64 write(F *f, uint32 offset, uint32 value)
{
	if (value >> 24 != 0x5aU) {
		L(W01);
		return 0;
	}
	L(W02);
	f->reg[offset / 4U] = value & 0xffffffU;
	if ((f->reg[RSTC / 4] >> 4 & 3U) != 2U) {
		L(W03);
		f->runs = FALSE;
	} else if (offset == WDOG || (offset == RSTC && !f->runs)) {
		L(W04);
		f->runs = TRUE;
		f->due = f->now + (f->reg[WDOG / 4] & 0xfffffU) * f->p.rate / 65536U;
	}
	if (offset == WDOG || offset == RSTC) {
		L(W05);
		part_output('e', 0);
	}
	return 0;
}

static uint64 tick(F *f)
{
	if (f->runs && f->now >= f->due) {
		L(D02);
		f->runs = FALSE;
		if (f->p.abi_minor < 23U || !f->p.reset_hook) {
			L(D03);		/* the note itself is not looked at here */
		} else {
			L(D04);
			part_output('r', (f->reg[RSTS / 4] & 0x555U) == 0x555U);
		}
	}
	L(D01);
	return f->runs ? f->due - f->now : UINT64_MAX;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint64 offset = offset_of(e);
	f->now = clock;
	if (e->op == TICK) {
		return tick(f);
	}
	if (e->op == RESET) {
		reset(f);
		return 0;
	}
	if (size_of(e) != 4U || offset >= END || offset % 4U != 0U) {
		L(A01);
		return UINT64_MAX;
	}
	if (e->op == WRITE) {
		return write(f, (uint32)offset, (uint32)e->b);
	}
	if (offset != WDOG) {
		L(Q01);
		return f->reg[offset / 4U];
	}
	if (!f->runs) {
		L(Q02);
		return f->reg[WDOG / 4] & 0xfffffU;
	}
	L(Q03);
	return left(f, known);
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (uint32 i = 0; i < END / 4U; i++) {
		part_x(to, "registers", f->reg[i]);
	}
	part_x(to, "runs", f->runs);
	if (f->runs) {
		part_x(to, "deadline", f->due);
	} else {
		part_x_any(to, "deadline");
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	(void)clock;
	PART_CHECK(!part_value(saved, "runs") || (part_value(saved, "registers[7]") >> 4 & 3U) == 2U, "C01");
	for (uint32 i = 0; i < END / 4U; i++) {
		char name[24];
		snprintf(name, sizeof(name), "registers[%u]", (unsigned)i);
		PART_CHECK(part_value(saved, name) <= 0xffffffU, "C02");
	}
}

static uint64 due(const void *context)
{
	const F *f = context;
	return f->runs && f->due > f->now ? f->due : PART_NO_CLOCK;
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 offsets[] = {RSTC, RSTS, WDOG, WDOG, 0, SPARE, LAST, END, 0x1e, (uint32)-4}, sizes[] = {4, 4, 4, 4, 2, 1, 8};
	static const uint32 values[] = {RUN, RUN, STOP, OFF, 0x122, PASSWORD | 0x132};
	uint32 what = part_random(random, 40);
	(void)context;
	if (what < 10U) {
		return (PartEvent){READ, AT_SIZE(PART_PICK(random, offsets), PART_PICK(random, sizes)), 0};
	}
	if (what < 20U) {
		return (PartEvent){WRITE, AT_SIZE(RSTC, 4), PART_PICK(random, values)};
	}
	if (what < 28U) {
		return (PartEvent){WRITE, AT_SIZE(WDOG, 4), PASSWORD | part_random(random, part_random(random, 4) ? 5 : 0x1000000)};
	}
	if (what < 34U) {
		return (PartEvent){WRITE, AT_SIZE(PART_PICK(random, offsets), PART_PICK(random, sizes)), PART_PICK(random, values)};
	}
	return (PartEvent){what == 34U ? RESET : TICK, 0, 0};
}

/* What is said for F01 to F08 in the document */
#define W(wait, offset, value, outputs) {wait, {WRITE, AT_SIZE(offset, 4), value}, 0, outputs}
#define R(wait, offset, result) {wait, {READ, AT_SIZE(offset, 4), 0}, result, ""}
#define T(wait, result, outputs) {wait, {TICK, 0, 0}, result, outputs}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), PASSWORD}, -1, ""}
#define NONE -1
#define COUNTS(n) W(0, WDOG, PASSWORD | (n), "e0")

static const PartStep f01[] = {
	R(0, RSTC, 0x102), R(0, RSTS, 0), R(0, WDOG, 0), T(0, NONE, ""), W(0, SPARE, PASSWORD | 0x1041, ""), R(0, SPARE, 0x1041),
	{0, {RESET, 0, 0}, 0, ""}, R(0, SPARE, 0), R(0, RSTC, 0x102)
};
static const PartStep f02[] = {
	W(0, RSTS, 0x55, ""), W(0, RSTC, 0x122, ""), W(0, WDOG, 0x5b000007, ""), R(0, RSTS, 0), R(0, RSTC, 0x102), R(0, WDOG, 0)
};
static const PartStep f03[] = {
	BAD(READ, RSTC, 2), BAD(WRITE, RSTC, 2), BAD(READ, 0x1e, 4), BAD(READ, END, 4), BAD(WRITE, END, 4), BAD(READ, -4, 4),
	W(0, LAST, PASSWORD | 3, ""), R(0, LAST, 3)
};
static const PartStep f04[] = {
	W(0, WDOG, PASSWORD | 0xffffff, "e0"), T(0, NONE, ""), R(0, WDOG, 0xfffff), COUNTS(10), W(0, RSTC, RUN, "e0"), T(0, 1000, ""),
	R(400, WDOG, 6), W(0, RSTC, RUN, "e0"), T(500, 100, ""), COUNTS(10), T(900, 100, ""), W(0, RSTC, STOP, "e0"), R(0, WDOG, 10),
	T(1200, NONE, "")
};
static const PartStep f05[] = {
	COUNTS(10), W(0, RSTC, RUN, "e0"), T(999, 1, ""), T(1, NONE, "r0"), T(1, NONE, ""), R(0, WDOG, 10), W(0, RSTC, RUN, "e0"), T(0, 1000, "")
};
static const PartStep f06[] = {W(0, RSTS, OFF, ""), COUNTS(10), W(0, RSTC, RUN, "e0"), T(1000, NONE, "r1")};
static const PartStep f06_restart[] = {W(0, RSTS, PASSWORD | 0x554, ""), COUNTS(10), W(0, RSTC, RUN, "e0"), T(1000, NONE, "r0")};
static const PartStep f07[] = {COUNTS(10), W(0, RSTC, RUN, "e0"), T(1000, NONE, ""), T(1, NONE, "")};
static const PartStep f08_board[] = {
	COUNTS(0xfffff), W(0, RSTC, RUN, "e0"), R(0, WDOG, 0xfffff), T(0, 4799995422, ""), R(2400000000, WDOG, 0x7ffff)
};
static const PartStep f08_slow[] = {COUNTS(65536), W(0, RSTC, RUN, "e0"), T(0, 100000, ""), R(50000, WDOG, 32768)};
static const PartScript scripts[] = {
	PART_SCRIPT("F01", PLAIN, f01), PART_SCRIPT("F02", PLAIN, f02), PART_SCRIPT("F03", PLAIN, f03), PART_SCRIPT("F04", PLAIN, f04),
	PART_SCRIPT("F05", PLAIN, f05), PART_SCRIPT("F06", PLAIN, f06), PART_SCRIPT("F06 restart", PLAIN, f06_restart),
	PART_SCRIPT("F07 old", OLD, f07), PART_SCRIPT("F07 no hook", NO_RESET, f07),
	PART_SCRIPT("F08 board", BOARD, f08_board), PART_SCRIPT("F08 slow", SLOW, f08_slow)
};
/* Filled in by main(): each register has a value, and is read back */
static PartStep each_register[2 * END / 4];

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->runs && t < f->due)
AT(s02, f->runs && t >= f->due)
AT(s03, !f->runs && (f->reg[RSTC / 4] >> 4 & 3U) == 2U && last->op == TICK)
AT(s04, last->op == WRITE && (uint32)last->a == LAST)
static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}};
static const PartKnown known[] = {{"N1", "draft 39"}};

static std_bool running(const void *context) { return ((const F *)context)->runs; }
static const PartBad bad[] = {{"C01", "registers[7]", 0x102, running}, {"C02", "registers[9]", 0x1000000, running}};

static void more(void)
{
	World *w = create_world(&parameters[PLAIN], END - 1U);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	if (model->create(&create, &w->pm) == 0) {
		part_fail("a short window is taken");
	}
	free(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 50, 100, 5000, 70000};
	static const char *const each[] = {"registers", NULL};
	PartScript all[PART_COUNT(scripts) + 1];
	for (uint32 i = 0; i < END / 4U; i++) {
		uint32 value = i * 4U == RSTC ? 0x102U : 0x1000U + i;
		each_register[i] = (PartStep){0, {WRITE, AT_SIZE(4U * i, 4), PASSWORD | value}, 0, NULL};
		each_register[END / 4U + i] = (PartStep)R(0, 4U * i, value);
	}
	memcpy(all, scripts, sizeof(scripts));
	all[PART_COUNT(scripts)] = (PartScript)PART_SCRIPT("F01 each", PLAIN, each_register);
	const PartCheck check = {
		.name = "bcm2835-pm", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = all, .script_count = PART_COUNT(all),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .more = more, .runs = 2 * CONFIG_COUNT, .steps = 200
	};
	return part_check_main(&check, argc, argv);
}
