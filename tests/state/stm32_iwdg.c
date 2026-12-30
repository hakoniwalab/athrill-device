/* docs/design/state/stm32-iwdg.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, READ, READ_NULL, WRITE, RESET };
enum { KR = 0, PR = 4, RLR = 8, SR = 12, WINR = 16, LAST = 0x3ff };
enum { UNLOCK = 0x5555, START = 0xcccc, FEED = 0xaaaa };
enum { N1 = 1, N2 = 2, N3 = 4 };

#define UNTOUCHED 0x123456789abcdef0U

/* P. hz 0: the node does not say it. */
typedef struct {
	uint64 base, size, rate;
	uint32 hz;
	std_bool tick_hook, reset_hook;
	const char *setting;
	unsigned abi_minor;
} P;

enum { PLAIN, BOARD, SILENT, NO_RESET, OLD, SLOW, LOW, SHORT, WINDOW, NO_TICK, WRAP, CONFIG_COUNT };

static const P parameters[] = {
	{0x40003000, 0x400, 32000, 32000, TRUE, TRUE, "1", 23},
	{0x58004800, 0x400, 216000000, 0, TRUE, TRUE, "1", ATHRILL_DEVICE_ABI_MINOR},
	{0x40003000, 0x400, 32000, 0, TRUE, TRUE, "0", 23},
	{0x40003000, 0x400, 32000, 0, TRUE, FALSE, "1", 23},
	{0x40003000, 0x400, 32000, 0, TRUE, TRUE, "1", 22},
	{0x58004800, 0x400, 2, 3, TRUE, TRUE, "1", 23},
	{0x58004800, 0x400, 1, 100, TRUE, TRUE, "1", 23},
	{0x40003000, 0x10, 32000, 0, TRUE, TRUE, NULL, 23},
	{0x40003000, 0x14, 32000, 0, TRUE, TRUE, NULL, 23},
	{0x40003000, 0x400, 32000, 0, FALSE, TRUE, NULL, 23},
	{0x40003000, 0x400, 1ULL << 50, 1, TRUE, TRUE, "1", 23}
};

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_stm32_iwdg_model;

typedef struct {
	P p;
	void *watchdog;
	uint64 clock;
	std_bool no_rate;
	AthrillDeviceNode node;
	AthrillDeviceTargetOps target;
	AthrillDeviceResourceOps resources;
} World;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static uint64 time_now(void *context) { return world_of(context)->clock; }

static uint64 frequency(void *context)
{
	World *w = world_of(context);
	return w->no_rate ? 0 : w->p.rate;
}

static void request_tick(void *context)
{
	(void)context;
	part_wake();
	part_output('t', 0);
}

static void request_reset(void *context, uint32 reason)
{
	(void)context;
	part_output('r', reason);
}

static sint32 host_value(void *context, const char *name, const char **value)
{
	*value = world_of(context)->p.setting;
	return *value != NULL && strcmp(name, "DEVICE_CONFIG_IWDG_RESET") == 0 ? 0 : -1;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	*address = world_of(context)->p.base;
	*size = world_of(context)->p.size;
	return index == 0U ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	*value = world_of(context)->p.hz;
	return *value != 0U && index == 0U && strcmp(name, "clock-frequency") == 0 ? 0 : -1;
}

static World *create_world(const P *p)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = get_reg, .get_u32 = get_u32
	};
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->p = *p;
	w->node = (AthrillDeviceNode){ .path = "/watchdog", .ops = &node, .context = w };
	w->target = (AthrillDeviceTargetOps){
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = p->abi_minor, .struct_size = sizeof(w->target),
		.time_now = time_now, .time_frequency_hz = frequency, .host_value = host_value,
		.request_system_reset = p->reset_hook ? request_reset : NULL
	};
	w->resources = (AthrillDeviceResourceOps){
		.struct_size = sizeof(w->resources), .request_tick = p->tick_hook ? request_tick : NULL
	};
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	(void)restoring;
	World *w = create_world(&parameters[config]);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&w->resources, w};
	if (model->create(&create, &w->watchdog) != 0 || model->connect(w->watchdog, &connect) != 0 ||
			model->reset(w->watchdog) != 0) {
		part_fail("cannot create the watchdog");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->watchdog);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->watchdog; }

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 address = w->p.base + offset_of(e);
	uint64 slot = UNTOUCHED;
	AthrillDeviceTickResult result = { .contract = ATHRILL_DEVICE_TICK_NONE, .can_skip = (std_bool)e->a };
	w->clock = clock;
	switch (e->op) {
	case TICK:
		if (model->tick(w->watchdog, clock, &result) != 0) {
			part_fail("the tick fails");
		}
		part_output('d', result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
		part_output('s', (uint64)result.can_skip);
		return result.next_event_interval;
	case READ:
	case READ_NULL:
		if (model->mmio->read(w->watchdog, address, size_of(e), e->op == READ ? &slot : NULL) == 0) {
			return slot;
		}
		if (slot != UNTOUCHED) {
			part_fail("a failed read gives a value");
		}
		return UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->watchdog, address, size_of(e), e->b);
	default:
		w->no_rate = e->a == 0U;
		return (uint64)(int64_t)model->reset(w->watchdog);
	}
}

/* F */

#define LINES(X) X(Z01) X(Z02) X(A01) X(A02) X(A03) X(Q01) X(Q02) X(W01) X(W02) \
	X(K01) X(K02) X(K03) X(K04) X(H01) X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) \
	X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(D07) X(D08)
PART_LINES(LINES);

typedef struct {
	P p;
	uint64 hz;
	std_bool can_reset;
	uint32 pr, r, w;
	std_bool open, enabled, fired;
	uint64 due, now;
} F;

static std_bool live(const F *f) { return f->enabled && !f->fired; }
static uint64 divider(uint32 pr) { return 4U << (pr < 6U ? pr : 6U); }

static void reset(F *f)
{
	f->pr = 0;
	f->r = f->w = 4095;
	f->open = f->enabled = f->fired = FALSE;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->p = parameters[config];
	f->hz = f->p.hz != 0U ? f->p.hz : 32000U;
	f->can_reset = f->p.setting != NULL && f->p.setting[0] == '1' && f->p.abi_minor >= 23U && f->p.reset_hook;
	reset(f);
}

static void load(F *f, uint64 n)
{
	L(H01);
	uint64 span = (n + 1U) * divider(f->pr) * f->p.rate / f->hz;
	f->due = f->now + (span != 0U ? span : 1U);
}

static std_bool access(const F *f, const PartEvent *e)
{
	uint64 address = f->p.base + offset_of(e);
	uint32 size = size_of(e);
	L(A01);
	if ((size != 1U && size != 2U && size != 4U) || e->op == READ_NULL) {
		return FALSE;
	}
	L(A02);
	if (address < f->p.base || address + size > f->p.base + f->p.size) {
		return FALSE;
	}
	L(A03);
	return TRUE;
}

static uint64 read(const F *f, uint64 offset)
{
	if (offset == PR || offset == RLR || offset == WINR) {
		L(Q01);
		return offset == PR ? f->pr : offset == RLR ? f->r : f->w;
	}
	L(Q02);
	return 0;
}

static void write_key(F *f, uint64 value, unsigned known)
{
	uint64 key = value & 0xffffU;
	L(K01);
	f->open = key == UNLOCK;
	if (key == START && !f->enabled) {
		L(K02);
		f->enabled = TRUE;
		load(f, known & N1 ? f->r : 4095U);
	} else if (key == START) {
		L(K03);
		f->fired = FALSE;
		load(f, f->r);
	} else if (key == FEED) {
		L(K04);
		if (live(f)) {
			load(f, f->r);
		}
	}
}

static void write_setting(F *f, uint64 offset, uint64 value, unsigned known)
{
	L(V01);
	if (!f->open) {
		return;
	}
	if (offset == PR) {
		L(V02);
		uint64 before = divider(f->pr);
		f->pr = value & 7U;
		if (live(f) && f->now < f->due && divider(f->pr) != before) {
			L(V03);
			uint64 step = before * f->p.rate;
			uint64 left = ((f->due - f->now) * f->hz + step - 1U) / step;
			if (!(known & N2)) {
				load(f, (left < 4096U ? left : 4096U) - 1U);
			}
		}
	} else if (offset == RLR) {
		L(V04);
		f->r = value & 0xfffU;
	} else if (offset == WINR) {
		L(V05);
		std_bool changed = f->w != (value & 0xfffU);
		f->w = value & 0xfffU;
		if (changed && live(f)) {
			L(V06);
			if (!(known & N3)) {
				load(f, f->r);
			}
		}
	}
}

static uint64 tick(F *f, const PartEvent *e)
{
	uint64 interval;
	L(D01);
	if (!live(f)) {
		L(D02);
		interval = UINT64_MAX;
	} else if (f->now < f->due) {
		L(D03);
		interval = f->due - f->now;
	} else {
		L(D04);
		f->fired = TRUE;
		if (f->can_reset) {
			L(D05);	/* the note itself is not looked at here */
			L(D06);
			part_output('r', 0);
		}
		L(D07);
		interval = UINT64_MAX;
	}
	L(D08);
	part_output('d', 1);
	part_output('s', e->a);
	return interval;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	f->now = clock;
	if (e->op == TICK) {
		return tick(f, e);
	}
	if (e->op == RESET) {
		L(Z01);
		if (e->a == 0U) {
			return UINT64_MAX;
		}
		L(Z02);
		reset(f);
		return 0;
	}
	if (!access(f, e)) {
		return UINT64_MAX;
	}
	if (e->op == READ) {
		return read(f, offset_of(e));
	}
	L(W01);
	if (f->p.tick_hook) {
		part_output('t', 0);
	}
	L(W02);
	if (offset_of(e) == KR) {
		write_key(f, e->b, known);
	} else {
		write_setting(f, offset_of(e), e->b, known);
	}
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "pr", f->pr);
	part_x(to, "rlr", f->r);
	part_x(to, "winr", f->w);
	part_x(to, "access", f->open);
	part_x(to, "enabled", f->enabled);
	part_x(to, "fired", f->fired);
	if (live(f)) {
		part_x(to, "deadline", f->due);
	} else {
		part_x_any(to, "deadline");
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	(void)clock;
	PART_CHECK(part_value(saved, "enabled") || !part_value(saved, "fired"), "C01");
	PART_CHECK(part_value(saved, "pr") <= 7U && part_value(saved, "rlr") <= 4095U &&
		part_value(saved, "winr") <= 4095U, "C02");
}

static uint64 due(const void *context)
{
	const F *f = context;
	return live(f) && f->due > f->now ? f->due : PART_NO_CLOCK;
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 keys[] = {UNLOCK, UNLOCK, UNLOCK, UNLOCK, START, FEED, FEED, 0, 0xffff5555U, 0xffffU};
	static const uint32 settings[] = {PR, RLR, RLR, WINR};
	static const uint32 offsets[] = {KR, PR, RLR, SR, WINR, WINR, 0x14, 2, 9, 0x3fc, LAST, 0x400, (uint32)-4};
	static const uint32 sizes[] = {4, 4, 4, 2, 1, 0, 3, 8};
	(void)context;
	switch (part_random(r, 40)) {
	case 0:
		return (PartEvent){RESET, 1, 0};
	case 1: case 2: case 3: case 4: case 5: {
		unsigned op = part_random(r, 9) ? READ : READ_NULL;
		uint32 offset = PART_PICK(r, offsets);
		return (PartEvent){op, AT_SIZE(offset, PART_PICK(r, sizes)), 0};
	}
	case 6: case 7: {
		uint32 offset = PART_PICK(r, offsets);
		uint32 size = PART_PICK(r, sizes);
		return (PartEvent){WRITE, AT_SIZE(offset, size), part_random(r, 0x10000)};
	}
	case 8: case 9: case 10: case 11: case 12: case 13: case 14:
		return (PartEvent){TICK, part_random(r, 2), 0};
	case 15: case 16: case 17: case 18: case 19: case 20: case 21: case 22: case 23: case 24: case 25: case 26: {
		uint32 size = part_random(r, 2) ? 4 : 2;
		return (PartEvent){WRITE, AT_SIZE(KR, size), PART_PICK(r, keys)};
	}
	default: {
		uint32 offset = PART_PICK(r, settings);
		return (PartEvent){WRITE, AT_SIZE(offset, 4), part_random(r, part_random(r, 3) ? 9 : 0x10000)};
	}
	}
}

/* The table of the specification. The time is what passes before the step. */

#define NONE -1
#define W(wait, offset, value) {wait, {WRITE, AT_SIZE(offset, 4), value}, 0, "t0"}
#define KEY(wait, key) W(wait, KR, key)
#define R(offset, value) {0, {READ, AT_SIZE(offset, 4), 0}, value, ""}
#define T(wait, interval) {wait, {TICK, 1, 0}, interval, "d1 s1"}
#define HIT(wait) {wait, {TICK, 1, 0}, NONE, "r0 d1 s1"}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 1}, -1, ""}
#define FED KEY(0, START), KEY(0, UNLOCK), W(0, RLR, 7), KEY(0, FEED)	/* 32 clocks to go */

static const PartStep f01[] = {
	R(KR, 0), R(PR, 0), R(RLR, 4095), R(SR, 0), R(WINR, 4095), {9, {TICK, 0, 0}, NONE, "d1 s0"}
};
static const PartStep f02[] = {
	KEY(0, START), KEY(0, UNLOCK), W(0, PR, 5), W(0, RLR, 6), W(0, WINR, 7), {0, {RESET, 0, 0}, -1, ""},
	R(PR, 5), R(RLR, 6), R(WINR, 7), {0, {RESET, 1, 0}, 0, ""}, R(PR, 0), R(RLR, 4095), R(WINR, 4095), T(9, NONE),
	KEY(1, START), T(0, 16384)
};
static const PartStep f03[] = {
	BAD(READ_NULL, PR, 4), BAD(READ, PR, 0), BAD(READ, PR, 3), BAD(READ, PR, 8), BAD(READ, -4, 4), BAD(READ, LAST, 4),
	BAD(WRITE, PR, 0), BAD(WRITE, PR, 3), BAD(WRITE, PR, 8), BAD(WRITE, -4, 4), BAD(WRITE, LAST, 4),
	{0, {READ, AT_SIZE(LAST, 1), 0}, 0, ""}, {0, {WRITE, AT_SIZE(LAST, 1), 1}, 0, "t0"}
};
static const PartStep f04[] = {
	W(0, PR, 1), W(0, RLR, 1), W(0, WINR, 1), R(PR, 0), R(RLR, 4095), R(WINR, 4095),
	{0, {WRITE, AT_SIZE(KR, 2), UNLOCK}, 0, "t0"}, W(0, PR, 0xfffe), W(0, RLR, 0xf123), W(0, WINR, 0xf456),
	R(PR, 6), R(RLR, 0x123), R(WINR, 0x456), W(0, SR, 7), R(SR, 0), R(KR, 0), KEY(0, 0), W(0, PR, 1), R(PR, 6)
};
static const PartStep f05[] = {KEY(0, START), T(3, 16381), T(16380, 1), HIT(1), T(1, NONE)};
static const PartStep f06[] = {
	KEY(0, UNLOCK), KEY(0, FEED), W(0, RLR, 1), R(RLR, 4095), T(50000, NONE), KEY(0, START), T(1, 16383)
};
static const PartStep f07[] = {KEY(0, UNLOCK), W(0, RLR, 7), KEY(0, START), T(0, 16384), KEY(5, FEED), T(1, 31)};
#define F08(pr, interval) KEY(1, UNLOCK), W(0, PR, pr), R(PR, pr), W(0, RLR, 1), KEY(5, FEED), T(0, interval)
static const PartStep f08[] = {
	KEY(0, START), F08(0, 8), F08(1, 16), F08(2, 32), F08(3, 64), F08(4, 128), F08(5, 256), F08(6, 512), F08(7, 512)
};
static const PartStep f09[] = {
	FED, KEY(0, UNLOCK), W(4, RLR, 1), T(0, 28), W(4, PR, 1), T(0, 48), KEY(2, FEED), T(0, 16)
};
static const PartStep f09_alone[] = {
	FED, KEY(0, UNLOCK), W(4, RLR, 1), W(4, PR, 1), T(24, 24), HIT(24)
};
static const PartStep f10[] = {
	FED, KEY(0, UNLOCK), W(8, WINR, 3), W(1, WINR, 3), T(0, 31), R(WINR, 3), KEY(1, FEED), T(0, 32), W(0, PR, 1), R(PR, 0)
};
static const PartStep f10_alone[] = {FED, KEY(0, UNLOCK), W(8, WINR, 3), T(24, 8), HIT(8)};
static const PartStep f11[] = {
	KEY(0, START), HIT(16384), KEY(1, FEED), T(1, NONE), KEY(1, START), KEY(1, START), HIT(16384)
};
static const PartStep f12[] = {FED, T(35, NONE), KEY(1, FEED), T(1, NONE), KEY(1, START), T(1, 31)};
static const PartStep f13_key[] = {FED, KEY(32, FEED), T(0, 32), T(1, 31)};
static const PartStep f13_tick[] = {FED, HIT(32), KEY(0, FEED), T(1, NONE)};
static const PartStep f13_late[] = {FED, {32, {READ, AT_SIZE(PR, 4), 0}, 0, ""}, HIT(3)};
static const PartStep f14_slow[] = {
	KEY(0, START), KEY(0, UNLOCK), W(0, RLR, 0), KEY(4, FEED), T(0, 2), HIT(2),
	KEY(0, UNLOCK), W(0, RLR, 1), KEY(0, START), T(0, 5)
};
static const PartStep f14_low[] = {KEY(0, START), KEY(0, UNLOCK), W(0, RLR, 0), KEY(4, FEED), T(0, 1), HIT(1)};
static const PartStep f15[] = {
	KEY(0, UNLOCK), W(0, RLR, 0xabc), {0, {READ, AT_SIZE(RLR, 1), 0}, 0xabc, ""}, {0, {READ, AT_SIZE(9, 1), 0}, 0, ""},
	{0, {WRITE, AT_SIZE(2, 2), FEED}, 0, "t0"}, {0, {WRITE, AT_SIZE(RLR, 1), 5}, 0, "t0"}, R(RLR, 5)
};
static const PartStep f15_no_tick[] = {
	{0, {WRITE, AT_SIZE(KR, 4), UNLOCK}, 0, ""}, {0, {WRITE, AT_SIZE(RLR, 1), 5}, 0, ""}, R(RLR, 5)
};
static const PartStep f16_short[] = {BAD(READ, WINR, 4), BAD(WRITE, WINR, 4), R(SR, 0)};
static const PartStep f16_window[] = {R(WINR, 4095), KEY(0, UNLOCK), W(0, WINR, 1), R(WINR, 1), BAD(READ, 0x14, 4)};
static const PartStep f17[] = {KEY(UINT64_MAX - 9U, START), HIT(0)};
static const PartStep f17_wrap[] = {KEY(0, START), T(0, 1), HIT(1)};
static const PartStep f18[] = {
	KEY(0, UNLOCK), W(0, RLR, 7), KEY(0, START), T(215999, 110376001), KEY(0, FEED), T(1, 215999), HIT(215999)
};
static const PartStep f18_divided[] = {KEY(0, UNLOCK), W(0, PR, 3), KEY(0, START), T(0, 884736000)};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", PLAIN, f01), PART_SCRIPT("F02", PLAIN, f02), PART_SCRIPT("F03", PLAIN, f03),
	PART_SCRIPT("F04", PLAIN, f04), PART_SCRIPT("F05", PLAIN, f05), PART_SCRIPT("F06", PLAIN, f06),
	PART_SCRIPT("F07", PLAIN, f07), PART_SCRIPT("F08", PLAIN, f08), PART_SCRIPT("F09", PLAIN, f09),
	PART_SCRIPT("F09 without the feed", PLAIN, f09_alone), PART_SCRIPT("F10", PLAIN, f10),
	PART_SCRIPT("F10 without the feed", PLAIN, f10_alone), PART_SCRIPT("F11", PLAIN, f11),
	PART_SCRIPT("F12 off", SILENT, f12), PART_SCRIPT("F12 no hook", NO_RESET, f12), PART_SCRIPT("F12 old", OLD, f12),
	PART_SCRIPT("F13 key first", PLAIN, f13_key), PART_SCRIPT("F13 tick first", PLAIN, f13_tick),
	PART_SCRIPT("F13 late", PLAIN, f13_late),
	PART_SCRIPT("F14 2/3", SLOW, f14_slow), PART_SCRIPT("F14 1/100", LOW, f14_low),
	PART_SCRIPT("F15", PLAIN, f15), PART_SCRIPT("F15 no tick hook", NO_TICK, f15_no_tick),
	PART_SCRIPT("F16 short", SHORT, f16_short), PART_SCRIPT("F16 window", WINDOW, f16_window),
	PART_SCRIPT("F17", PLAIN, f17), PART_SCRIPT("F17 product", WRAP, f17_wrap),
	PART_SCRIPT("F18", BOARD, f18), PART_SCRIPT("F18 divided", BOARD, f18_divided)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
#define WROTE(offset) (last->op == WRITE && last->a == AT_SIZE(offset, 4))
AT(s01, f->open && WROTE(KR))
AT(s02, live(f) && f->pr == 3 && f->r == 1 && f->open && WROTE(RLR))
AT(s03, live(f) && f->w == 3 && f->open && WROTE(WINR))
AT(s04, live(f) && f->pr != 0 && f->open && WROTE(PR))
AT(s05, live(f) && f->due - t == 1 && last->op == TICK)
AT(s06, f->fired && !f->can_reset && last->op == TICK)
AT(s07, live(f) && t >= f->due)
AT(s08, !f->enabled && WROTE(KR) && last->b == FEED)
AT(s09, f->fired && WROTE(KR) && last->b == FEED)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08},
	{"S09", s09}
};

static const PartKnown known[] = {{"N1", "#322"}, {"N2", "#322"}, {"N3", "#322"}};

static std_bool off(const void *context) { return !((const F *)context)->enabled; }
static std_bool counting(const void *context) { return live(context); }

static const PartBad bad[] = {
	{"C01", "fired", 1, off}, {"C02", "pr", 8, counting}, {"C02", "rlr", 4096, counting},
	{"C02", "rlr", UINT32_MAX, counting}, {"C02", "winr", 4096, counting}
};

/* F16: a window that ends before SR does */
static void more(void)
{
	P p = parameters[PLAIN];
	p.size = 0x0f;
	World *w = create_world(&p);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	if (model->create(&create, &w->watchdog) == 0) {
		part_fail("a short window is taken");
	}
	free(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 3, 20, 500, 40000};
	const PartCheck check = {
		.name = "stm32-iwdg", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 1, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad), .more = more,
		.runs = 5 * CONFIG_COUNT
	};
	return part_check_main(&check, argc, argv);
}
