/* docs/design/state/am1808-timer.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, READ_BYTE, WRITE_BYTE, READ_HALF, WRITE_HALF, READ_THREE, READ_NULL, RESET };
enum { TIM = 4, PRD = 6, TCR = 8, TGCR = 9, WD = 10, REL = 13, CAP = 15, CTL = 17, CMP = 24 };
enum { WIDE, SPLIT, DOG, CHAIN };
enum { N1 = 1, N2 = 2, N3 = 4, N4 = 8, N5 = 16, N6 = 32, N7 = 64, N8 = 128, N9 = 256, N10 = 512,
	N11 = 1024, N12 = 2048, N13 = 4096, N14 = 8192, N33 = 16384 };

#define REVID 0x4472020cU
#define ARM 0xa5c64000U
#define START 0xda7e4000U
#define BAD_KEY 0x12344000U
#define M UINT64_MAX
#define U UINT32_MAX

/* P. N28: the fast clocks use small counts and limits. Full turns and
 * long distances use equal clocks. The clock products fit in uint64. */
typedef struct {
	uint64 hz, machine_hz;
	std_bool combined;
	unsigned compares;
	std_bool reset_hook, tick_hook, watchdog;
} P;

enum { PLAIN, FOUR, SHARED, SLOW, THREE, SIX, NO_RESET, NO_TICK, TWO, FAST, GP, FIVE, SEVEN, EIGHT, UNWIRED,
	BOARD, PULSE, CLOCK, HELD, RELOAD, CONFIG_COUNT };

static const P parameters[] = {
	{1, 1, 0, 0, 1, 1, 1}, {1, 1, 0, 4, 1, 1, 1}, {1, 1, 1, 0, 1, 1, 1}, {2, 5, 0, 0, 1, 1, 1},
	{3, 1, 0, 0, 1, 1, 1}, {6, 1, 0, 0, 1, 1, 1}, {1, 1, 0, 0, 0, 1, 1}, {1, 1, 0, 0, 1, 0, 1},
	{1, 1, 0, 2, 1, 1, 1}, {4, 1, 0, 0, 1, 1, 1}, {1, 1, 0, 0, 1, 1, 0}, {5, 1, 0, 0, 1, 1, 1},
	{7, 1, 0, 0, 1, 1, 1}, {1, 1, 0, 8, 1, 1, 1}, {1, 1, 0, 0, 1, 1, 1}, {150000000, 300000000, 1, 1, 1, 1, 1},
	{1, 1, 0, 0, 1, 1, 1}, {1, 1, 0, 0, 1, 1, 1}, {1, 1, 0, 0, 1, 1, 1}, {1, 1, 0, 0, 1, 1, 1}
};

/* The model and what is around it */

typedef struct {
	P p;
	void *timer;
	uint64 clock;
	AthrillDeviceNode node;
	AthrillDeviceTargetOps target;
	AthrillDeviceResourceOps resources;
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_am1808_timer_model;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static uint64 time_now(void *context) { return world_of(context)->clock; }
static uint64 frequency(void *context) { return world_of(context)->p.machine_hz; }

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	part_output('i', 2U * line.value + (level != 0));
	return 0;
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

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = *size = 0x1000;
	return index == 0U ? 0 : -1;
}

static sint32 get_string(void *context, const char *name, uint32 index, const char **value)
{
	if (index != 0U || strcmp(name, "interrupt-names") != 0 || !world_of(context)->p.combined) {
		return -1;
	}
	*value = "combined";
	return 0;
}

static sint32 get_clock(void *context, uint32 index, uint64 *value)
{
	*value = world_of(context)->p.hz;
	return index == 0U ? 0 : -1;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)name;
	const P *p = &world_of(context)->p;
	unsigned first = p->combined ? 1U : 2U;
	if (index >= first + p->compares) {
		return -1;
	}
	line->value = index < first ? index + 1U : index - first + 3U;
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = get_reg, .get_string = get_string
	};
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->p = parameters[config];
	w->node = (AthrillDeviceNode){ .path = "/timer", .ops = &node, .context = w };
	w->target = (AthrillDeviceTargetOps){
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(w->target),
		.time_now = time_now, .time_frequency_hz = frequency, .irq_set = irq_set,
		.request_system_reset = w->p.reset_hook ? request_reset : NULL
	};
	w->resources = (AthrillDeviceResourceOps){
		.struct_size = sizeof(w->resources), .get_fixed_clock = get_clock, .get_interrupt = get_interrupt,
		.request_tick = w->p.tick_hook ? request_tick : NULL
	};
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&w->resources, w};
	if (model->create(&create, &w->timer) != 0 || model->connect(w->timer, &connect) != 0 ||
			model->reset(w->timer) != 0) {
		part_fail("the model does not start");
	}
	(void)restoring;
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->timer);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->timer; }

static void carry(void *from, void *to)
{
	((World *)to)->clock = ((World *)from)->clock;
}

static unsigned size(unsigned op)
{
	return op == READ_BYTE || op == WRITE_BYTE ? 1U : op == READ_HALF || op == WRITE_HALF ? 2U :
		op == READ_THREE ? 3U : 4U;
}

static std_bool writing(unsigned op)
{
	return op == WRITE || op == WRITE_BYTE || op == WRITE_HALF;
}

static uint64 apply(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 address = 0x1000U + e->a, value = 0;
	w->clock = clock;
	if (e->op == RESET) {
		return (uint64)model->reset(w->timer);
	}
	if (e->op == TICK) {
		AthrillDeviceTickResult result = {0};
		if (model->tick(w->timer, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_DEADLINE) {
			part_fail("expected DEADLINE");
		}
		return result.next_event_interval;
	}
	if (writing(e->op)) {
		return (uint64)model->mmio->write(w->timer, address, size(e->op), e->b);
	}
	sint32 rc = model->mmio->read(w->timer, address, size(e->op), e->op == READ_NULL ? NULL : &value);
	return rc != 0 ? (uint64)rc : value;
}

/* F, line by line */

#define LINES(X) X(B01) X(B02) X(B03) X(B04) X(B05) X(B06) X(B07) X(B08) X(B09) X(B10) X(B11) \
	X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(D07) X(D08) X(D09) \
	X(A01) X(A02) X(A03) X(A04) X(A05) X(A06) X(A07) X(A08) X(A09) X(A10) X(A11) X(A12) \
	X(N01) X(N02) X(N03) X(N04) X(N05) X(N06) X(N07) \
	X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) X(R07) X(R08) X(R09) X(R10) X(R11) X(R12) X(R13) X(R14) \
	X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07) X(V08) X(V09) X(V10) X(V11) X(V12) X(V13) X(V14) X(V15) X(V16) \
	X(K01) X(K02) X(K03) X(K04) X(K05) X(K06) X(K07) X(K08) X(K09) X(W01) X(W02) X(W03) X(Z01) X(Z02)
PART_LINES(LINES);

typedef struct {
	uint64 last;
	uint32 reg[32];
	std_bool key;
	/* F only */
	uint32 cap[2], high;
	std_bool sampled, pre, lock;
	unsigned wave;
	/* not X */
	P p;
	unsigned known, config, step;
	uint64 clock, enabled;
} F;

#define MODE(f) (((f)->reg[TGCR] >> 2) & 3U)
#define PLUS(f) (((f)->reg[TGCR] & 16U) != 0U)
#define CP(f) (((f)->reg[TCR] & 8U) != 0U)
#define WDEN(f) (((f)->reg[WD] & 0x4000U) != 0U)

static std_bool pair(const F *f) { return MODE(f) == WIDE || MODE(f) == DOG; }
static unsigned halves(const F *f) { return MODE(f) == SPLIT ? 2U : 1U; }
static uint64 maximum(const F *f) { return pair(f) ? M : U; }

static uint64 word(const F *f, unsigned i, unsigned h)
{
	return pair(f) ? ((uint64)f->reg[i+1] << 32) | f->reg[i] : f->reg[i+h];
}

static void put(const F *f, uint32 *words, unsigned h, uint64 value)
{
	words[h] = (uint32)value;
	if (pair(f)) {
		words[1] = (uint32)(value >> 32);
	}
}

static uint64 edges(const F *f, uint64 T)
{
	return T * f->p.hz / f->p.machine_hz;
}

static uint64 at(const F *f, uint64 k)
{
	uint64 n = (k % f->p.hz) * f->p.machine_hz;
	return k / f->p.hz * f->p.machine_hz + n / f->p.hz + (n % f->p.hz != 0U);
}

static unsigned enable(const F *f, unsigned h)
{
	if (MODE(f) == DOG) {
		return WDEN(f) && !f->pre;
	}
	if (h) {
		return MODE(f) == SPLIT && (f->reg[TGCR] & 2U) ? (f->reg[TCR] >> 22) & 3U : 0;
	}
	return (f->reg[TGCR] & 1U) && (MODE(f) == SPLIT || (f->reg[TGCR] & 2U)) && !(f->reg[TCR] & 0x100U) ?
		(f->reg[TCR] >> 6) & 3U : 0;
}

static std_bool go(const F *f, unsigned h)
{
	uint64 n = word(f, TIM, h), p = word(f, PRD, h);
	unsigned e = enable(f, h);
	return e && (n != p || (p && e != 1U));
}

static std_bool busy(const F *f)
{
	return WDEN(f) || go(f, 0) || (MODE(f) == SPLIT && go(f, 1));
}

static unsigned route(const F *f, unsigned h) { return f->p.combined ? 1U : h + 1U; }

static unsigned active(const F *f)
{
	unsigned lines = 0;
	for (unsigned h = 0; h < 2; h++) {
		if (PLUS(f) && ((f->reg[CTL] >> (16 * h)) & 3U) == 3U) {
			lines |= 1U << route(f, h);
		}
	}
	return lines;
}

/* i carries the line and level. The low bit is the level. */
static void pulse(unsigned line)
{
	part_output('i', 2U * line + 1U);
	part_output('i', 2U * line);
}

static void drive(const F *f)
{
	unsigned lines = active(f);
	for (unsigned line = 1; line <= route(f, 1); line++) {
		part_output('i', 2U * line + ((lines >> line) & 1U));
	}
}

static void request(const F *f)
{
	if (f->p.tick_hook) {
		part_output('t', 0);
	}
}

static void W(F *f)
{
	L(W01);
	f->reg[WD] = 0x8000;
	f->key = f->pre = FALSE;
	f->lock = !(f->known & N12);
	put(f, &f->reg[TIM], 0, 0);
	if (f->p.reset_hook) {
		L(W02);
		part_output('r', 0);
	} else {
		L(W03);		/* The model prints this diagnostic on stderr. */
	}
}

static void K(F *f, uint32 v, uint32 clear)
{
	if (((f->known & N33) ? v : clear) & 0x8000U) {
		L(K01);
		f->reg[WD] &= ~0x8000U;
	}
	if ((!f->p.watchdog && !(f->known & N13)) || MODE(f) != DOG || (f->reg[TGCR] & 3U) != 3U || f->lock) {
		L(K02);
		return;
	}
	L(K03);
	unsigned k = v >> 16;
	if (!WDEN(f)) {
		if (!(v & 0x4000U) || k != 0xa5c6U) {
			L(K04);
			return;
		}
		L(K05);
		f->reg[WD] = 0x4000;
		f->pre = !(f->known & N11);
	}
	if (k == 0xa5c6U) {
		L(K06);
		f->key = TRUE;
		return;
	}
	if (k == 0xda7eU && f->key && (!f->pre || (v & 0x4000U))) {
		L(K07);
		f->key = f->pre = FALSE;
		put(f, &f->reg[TIM], 0, 0);
		return;
	}
	if (f->pre && k == 0xda7eU) {
		L(K08);
		return;
	}
	L(K09); W(f);
}

typedef struct {
	unsigned hits, matches;
} Marks;

static void emit(const F *f, Marks marks)
{
	for (unsigned i = 0; i < f->p.compares; i++) {
		if (marks.matches & (1U << i)) {
			L(D08);
			pulse(3U + i);
		}
	}
	unsigned sent = 0;
	for (unsigned h = 0; h < 2; h++) {
		if (!(marks.hits & (1U << h))) {
			continue;
		}
		L(D09);
		unsigned line = route(f, h);
		if (PLUS(f) && (f->known & N8)) {
			drive(f);
		} else if (!PLUS(f) || ((f->reg[CTL] & (1U << (16 * h))) && !(sent & (1U << line)))) {
			pulse(line);
			sent |= 1U << line;
		}
	}
}

static void reload(F *f, unsigned h)
{
	put(f, &f->reg[PRD], h, word(f, REL, h));
	if (MODE(f) == CHAIN) {
		f->reg[PRD+1] = f->reg[REL+1];
	}
}

static void hit(F *f, unsigned h, Marks *marks)
{
	if (MODE(f) == DOG) {
		L(A08); W(f);
		return;
	}
	L(A09); marks->hits |= 1U << h;
	if (PLUS(f)) {
		L(A10);
		f->reg[CTL] |= 2U << (16 * h);
		if (!(f->known & N2)) {
			put(f, f->cap, h, word(f, TIM, h));
		}
	}
	if (!h && !CP(f) && !(f->known & N4)) {
		L(A11);
		f->wave = ((f->reg[TCR] >> 4) & 3U) + 1U;
	}
	if (enable(f, h) == 1U) {
		L(A12);
	}
}

static void match(const F *f, uint64 n, Marks *marks)
{
	for (unsigned i = 0; i < 8; i++) {
		if (f->reg[CMP+i] == n) {
			marks->matches |= 1U << i;
		}
	}
}

static void A(F *f, unsigned h, Marks *marks)
{
	uint64 n = word(f, TIM, h), p = word(f, PRD, h);
	if (n == p) {
		L(A01);
		put(f, &f->reg[TIM], h, 0);
		if (enable(f, h) == 3U) {
			reload(f, h);
		}
		if (!h && CP(f) && !(f->known & N4)) {
			L(A02);
			f->wave = 1U - f->wave;
		}
		if (!h && MODE(f) == SPLIT && PLUS(f) && (f->known & N7)) {
			match(f, 0, marks);
		}
		L(A03);
		return;
	}
	L(A04);
	n = (n + 1U) & maximum(f);
	put(f, &f->reg[TIM], h, n);
	if (!h && CP(f) && !n && !(f->known & N4)) {
		L(A05);
		f->wave = 1U - f->wave;
	}
	if (!h && MODE(f) == SPLIT && PLUS(f) && (n || (f->known & N7))) {
		L(A06);
		match(f, n, marks);
	}
	if (n != p) {
		L(A07);
		return;
	}
	hit(f, h, marks);
}

static void divider(F *f, unsigned h, uint64 a)
{
	if (MODE(f) == CHAIN) {
		f->reg[TIM+1] = (uint32)a;
	} else if (h) {
		f->reg[TGCR] = (f->reg[TGCR] & 0xfffU) | ((uint32)a << 12);
	}
}

static void D(F *f)
{
	L(D01);
	Marks marks = {0};
	std_bool due12 = go(f, 0), due34 = MODE(f) == SPLIT && go(f, 1);
	if (!CP(f) && f->wave) {
		L(D02);
		f->wave--;
	}
	if (due12 && MODE(f) != CHAIN) {
		L(D03); A(f, 0, &marks);
	} else if (due12 && f->reg[TIM+1] != f->reg[PRD+1]) {
		L(D04);
		f->reg[TIM+1]++;
	} else if (due12) {
		L(D05);
		f->reg[TIM+1] = 0;
		A(f, 0, &marks);
	}
	if (due34) {
		unsigned a = f->reg[TGCR] >> 12, p = (f->reg[TGCR] >> 8) & 15U;
		if (a != p) {
			L(D06);
			divider(f, 1, (a + 1U) & 15U);
		} else {
			L(D07);
			divider(f, 1, 0);
			A(f, 1, &marks);
		}
	}
	emit(f, marks);
}

/* N28. Zero distance stands for a whole 64-bit turn. */
static uint64 distance(const F *f, uint64 n, uint64 p, uint64 x)
{
	L(N02);
	if (x > n) {
		return x - n;
	}
	return n <= p ? p - n + 1U + x : maximum(f) - n + 1U + x;
}

static std_bool compares(const F *f, unsigned h, uint64 n, uint64 p, unsigned i)
{
	uint32 x = f->reg[CMP+i];
	return MODE(f) == SPLIT && !h && PLUS(f) && (x || (f->known & N7)) && (x <= p || (n > p && x > n));
}

typedef struct {
	uint64 q, a, full;
} Scale;

static Scale scale(const F *f, unsigned h)
{
	L(N05);
	if (MODE(f) == CHAIN) {
		return (Scale){(uint64)f->reg[PRD+1] + 1U, f->reg[TIM+1], UINT64_C(1) << 32};
	}
	if (h) {
		return (Scale){((f->reg[TGCR] >> 8) & 15U) + 1U, f->reg[TGCR] >> 12, 16};
	}
	return (Scale){1, 0, 1};
}

static uint64 N(const F *f, uint64 T)
{
	uint64 interval = M;
	for (unsigned h = 0; h < halves(f); h++) {
		if (!go(f, h)) {
			continue;
		}
		L(N01);
		uint64 n = word(f, TIM, h), p = word(f, PRD, h);
		L(N03);
		uint64 j = enable(f, h) == 3U && n == p ? 1U : distance(f, n, p, p);
		if (MODE(f) == SPLIT && !h && PLUS(f)) {
			L(N04);
			for (unsigned i = 0; i < f->p.compares; i++) {
				if (compares(f, h, n, p, i)) {
					uint64 d = distance(f, n, p, f->reg[CMP+i]);
					if (d < j) {
						j = d;
					}
				}
			}
		}
		Scale s = scale(f, h);
		L(N06);
		if (!j || j > M / s.q) {
			continue;
		}
		uint64 delta = j * s.q - s.a;
		if (!(f->known & N9) && s.a >= s.q) {
			delta += s.full;
		}
		uint64 horizon = M;
		if (f->p.hz < f->p.machine_hz) {
			horizon = (M / f->p.machine_hz) * f->p.hz + (M % f->p.machine_hz) * f->p.hz / f->p.machine_hz;
		}
		if (!delta || delta > horizon - f->last) {
			continue;
		}
		L(N07);
		uint64 due = at(f, f->last + delta);
		if (due - T < interval) {
			interval = due - T;
		}
	}
	return interval;
}

/* N10. A late call takes one span per half, with the old period for all
 * compares. The new divisor takes effect after the old cycle ends. */
static void span_wave(F *f, uint64 n, uint64 p, unsigned e, uint64 steps, Scale s, uint64 clocks, uint64 limit)
{
	if (MODE(f) == DOG) {
		return;
	}
	if (!CP(f)) {
		if (limit && steps >= limit) {
			uint64 when = limit * s.q - s.a;
			if (!(f->known & N9) && s.a >= s.q) {
				when += s.full;
			}
			uint64 age = clocks - (when ? when : 1U);
			unsigned width = ((f->reg[TCR] >> 4) & 3U) + 1U;
			f->wave = age < width ? width - (unsigned)age : 0;
		}
		return;
	}
	if (n > p) {
		if (steps > maximum(f) - n) {
			f->wave ^= 1U;
		}
		if (steps <= limit) {
			return;
		}
		steps -= limit;
		n = p;
	}
	if (steps <= p - n) {
		return;
	}
	f->wave ^= 1U;
	steps -= p - n + 1U;
	if (e == 3U) {
		p = word(f, REL, 0);
		if (MODE(f) == CHAIN) {
			steps = (steps * s.q + f->reg[TIM+1]) / ((uint64)f->reg[REL+1] + 1U);
		}
	}
	if (p && p != M) {
		f->wave ^= (unsigned)(steps / (p+1U)) & 1U;
	}
}

static void span(F *f, uint64 clocks)
{
	if (!CP(f)) {
		f->wave = clocks < f->wave ? f->wave - (unsigned)clocks : 0;
	}
	for (unsigned h = 0; h < halves(f); h++) {
		if (!go(f, h)) {
			continue;
		}
		uint64 n = word(f, TIM, h), p = word(f, PRD, h);
		unsigned e = enable(f, h);
		Scale s = scale(f, h);
		uint64 scaled = clocks + s.a;
		if (!(f->known & N9) && s.a >= s.q) {
			if (scaled < s.full) {
				divider(f, h, scaled);
				continue;
			}
			scaled -= s.full;
		}
		uint64 steps = scaled / s.q, rest = scaled % s.q;
		divider(f, h, rest);
		if (!steps) {
			continue;
		}
		uint64 limit = distance(f, n, p, p);
		if (e == 1U && limit && steps >= limit) {
			if (steps > limit || !(f->known & N14)) {
				divider(f, h, 0);
			}
			steps = limit;
		}
		if (!h && !(f->known & N4)) {
			span_wave(f, n, p, e, steps, s, clocks, limit);
		}
		Marks marks = {0};
		for (unsigned i = 0; i < f->p.compares; i++) {
			uint32 x = f->reg[CMP+i];
			if (!h && MODE(f) == SPLIT && PLUS(f) && (x || (f->known & N7)) && (n > p || x <= p) &&
					distance(f, n, p, x) <= steps) {
				marks.matches |= 1U << i;
			}
		}
		if (limit && steps >= limit) {
			put(f, &f->reg[TIM], h, p);
			hit(f, h, &marks);
		}
		emit(f, marks);
		if (limit && steps == limit) {
			continue;
		}
		if (limit && steps > limit) {
			n = p;
			steps -= limit;
		}
		if (n <= p && steps > p - n) {
			steps -= p - n + 1U;
			n = 0;
			if (e == 3U) {
				reload(f, h);
				p = word(f, PRD, h);
				if (MODE(f) == CHAIN) {
					uint64 q = scale(f, h).q;
					scaled = steps * s.q + rest;
					steps = scaled / q;
					divider(f, h, scaled % q);
				}
			}
			if (p != M) {
				steps %= p + 1U;
			}
		}
		put(f, &f->reg[TIM], h, (n + steps) & maximum(f));
	}
}

/* F28. Skip straight increments only. D still takes the boundary edge. */
static uint64 quiet(F *f, uint64 remaining)
{
	if (f->wave || MODE(f) == CHAIN || (MODE(f) == SPLIT && go(f, 1))) {
		return 0;
	}
	if (!go(f, 0)) {
		return remaining;
	}
	uint64 n = word(f, TIM, 0), p = word(f, PRD, 0);
	if (n == p) {
		return 0;
	}
	uint64 count = maximum(f) - n, d = distance(f, n, p, p);
	if (d && d <= count) {
		count = d - 1U;
	}
	for (unsigned i = 0; i < f->p.compares; i++) {
		if (compares(f, 0, n, p, i)) {
			d = distance(f, n, p, f->reg[CMP+i]);
			if (d <= count) {
				count = d - 1U;
			}
		}
	}
	if (remaining < count) {
		count = remaining;
	}
	put(f, &f->reg[TIM], 0, n + count);
	return count;
}

static void edges_in_order(F *f, uint64 remaining)
{
	unsigned saved = 2;
	uint64 rest = 0;
	for (unsigned h = 0; h < halves(f); h++) {
		if (!(f->known & N14) || !go(f, h) || (!h && MODE(f) != CHAIN) || enable(f, h) != 1U) {
			continue;
		}
		Scale s = scale(f, h);
		uint64 n = word(f, TIM, h), p = word(f, PRD, h);
		uint64 scaled = s.a + remaining - (s.a >= s.q ? s.full : 0);
		if (scaled / s.q == distance(f, n, p, p)) {
			saved = h;
			rest = scaled % s.q;
		}
	}
	while (remaining) {
		uint64 count = remaining > 1024U ? quiet(f, remaining) : 0;
		if (count) {
			remaining -= count;
		} else {
			D(f);
			remaining--;
		}
	}
	if (saved < 2) {
		divider(f, saved, rest);
	}
}

static uint32 R(F *f, unsigned i)
{
	if (!i) {
		L(R01);
		return REVID;
	}
	if (i == TIM && MODE(f) == WIDE) {
		L(R02);
		if (!(f->known & N1)) {
			f->high = f->reg[TIM+1];
			f->sampled = TRUE;
		}
		return f->reg[TIM];
	}
	if (i == TIM+1 && MODE(f) == WIDE) {
		L(R03);
		return f->sampled ? f->high : f->reg[TIM+1];
	}
	if (i == TIM || i == TIM+1) {
		L(R04);
		unsigned h = i - TIM;
		uint32 value = f->reg[i];
		if (MODE(f) == SPLIT && (PLUS(f) || (f->known & N3)) && (f->reg[TCR] & (0x400U << (16 * h)))) {
			L(R05);
			f->reg[i] = 0;
			unsigned e = enable(f, h);
			if (e >= 2U && PLUS(f)) {
				L(R06);
				if (!(f->known & N2)) {
					f->cap[h] = value;
				}
				if (e == 3U && !(f->known & N3)) {
					f->reg[PRD+h] = f->reg[REL+h];
				}
			}
			L(R07); request(f);
		}
		return value;
	}
	if (i == PRD || i == PRD+1) {
		L(R08);
		return f->reg[i];
	}
	if (i == TCR || i == TGCR || i == WD || i == CTL) {
		L(R09);
		return f->reg[i] | (i == TCR && f->wave != 0U);
	}
	if (i == REL || i == REL+1) {
		L(R10);
		return f->reg[i];
	}
	if (i == CAP || i == CAP+1) {
		L(R11);
		return PLUS(f) ? f->cap[i-CAP] : 0;
	}
	if (i >= CMP && i < 32) {
		L(R12);
		return f->reg[i];
	}
	if (i < TIM) {
		L(R13);
		return f->reg[i];
	}
	L(R14);
	return 0;
}

static void V(F *f, unsigned i, uint32 v, uint32 clear)
{
	std_bool protect = busy(f) && !(f->known & N5);
	if (i == TIM || i == TIM+1) {
		L(V01);
		if (!protect && !WDEN(f)) {
			f->reg[i] = v;
		}
	} else if (i == PRD || i == PRD+1) {
		L(V02);
		if (!protect && !WDEN(f)) {
			f->reg[i] = v;
		}
	} else if (i == TCR) {
		L(V03);
		if (WDEN(f)) {
			return;
		}
		uint32 mask = protect ? 0x00c000c0U : 0x04c03ffeU;
		if (!(f->reg[i] & 0xc0U) && (v & 0xc0U)) {
			f->enabled = f->clock;
		}
		L(V04); f->reg[i] = (f->reg[i] & ~mask) | (v & mask);
		if (CP(f)) {
			L(V05);
			f->wave = f->wave != 0;
		}
	} else if (i == TGCR) {
		L(V06);
		if (WDEN(f)) {
			return;
		}
		L(V07);
		uint32 mask = protect ? 3U : 0xff1fU;
		L(V08); f->reg[i] = (f->reg[i] & ~mask) | (v & mask);
		for (unsigned h = 0; h < 2; h++) {
			if (!(f->reg[i] & (1U << h))) {
				L(V09);
				if (f->known & N6) {
					f->reg[TIM+h] = 0;
				}
				f->reg[TCR] &= ~(0xc0U << (16 * h));
				if (h) {
					f->reg[TGCR] &= 0xfffU;
				}
			}
		}
	} else if (i == WD) {
		L(V10); K(f, v, clear);
	} else if (i == REL || i == REL+1) {
		L(V11);
		if (!WDEN(f)) {
			f->reg[i] = v;
		}
	} else if (i == CAP || i == CAP+1) {
		L(V12);
		if (!WDEN(f) && PLUS(f) && !(f->known & N2)) {
			f->cap[i-CAP] = v;
		}
	} else if (i == CTL) {
		L(V13); f->reg[i] = (v & 0x50005U) | (f->reg[i] & 0x20002U & ~clear);
	} else if (i >= CMP) {
		L(V14);
		if (!WDEN(f)) {
			f->reg[i] = v;
		}
	} else if (i < TIM) {
		L(V15);
		if (!WDEN(f)) {
			f->reg[i] = v;
		}
	} else {
		L(V16);
	}
}

static void start(void *context, unsigned config)
{
	*(F *)context = (F){ .p = parameters[config], .config = config, .reg = {REVID} };
}

static uint64 formula(void *context, const PartEvent *e, uint64 T, unsigned known)
{
	F *f = context;
	f->known = known;
	f->step++;
	f->clock = T;
	if (e->op == RESET) {
		L(Z01);
		*f = (F){ .p = f->p, .known = known, .config = f->config, .step = f->step, .clock = T,
			.last = edges(f, T), .reg = {REVID} };
		L(Z02); drive(f);
		return 0;
	}
	unsigned s = size(e->op);
	if (e->op != TICK && (e->a >= 0x1000U || s == 3U || (e->a & 3U) + s > 4U || e->op == READ_NULL)) {
		L(B01);
		return M;
	}
	uint64 end = edges(f, T);
	if (end > f->last) {
		L(B02);
		if (known & N10) {
			span(f, end - f->last);
		} else {
			edges_in_order(f, end - f->last);
		}
	}
	L(B03); f->last = end;
	if (e->op == TICK) {
		L(B04);
		return N(f, T);
	}
	L(B05);
	unsigned i = (unsigned)e->a / 4U, b = (unsigned)(e->a & 3U) * 8U;
	uint32 mask = (U >> (32U - 8U * s)) << b;
	if (!writing(e->op)) {
		L(B06);
		return (R(f, i) & mask) >> b;
	}
	L(B07);
	uint32 clear = ((uint32)e->b << b) & mask;
	if (!i || i >= 32) {
		L(B08);
		return 0;
	}
	uint32 old = f->reg[i] | (i == TCR && f->wave != 0U);
	if (i == CAP || i == CAP+1) {
		old = PLUS(f) ? f->cap[i-CAP] : 0;
	}
	uint32 v = (old & ~mask) | clear;
	L(B09);
	unsigned before = active(f);
	V(f, i, v, clear);
	if (i == TGCR || i == CTL) {
		L(B10);
		if (known & N8) {
			if (i != TGCR || !WDEN(f)) {
				drive(f);
			}
		} else {
			unsigned rising = active(f) & ~before;
			for (unsigned line = 1; line <= route(f, 1); line++) {
				if (rising & (1U << line)) {
					pulse(line);
				}
			}
		}
	}
	L(B11); request(f);
	return 0;
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 interval = N(f, f->clock);
	/* The checker can jump to one clock before a deadline. Keep those
	 * jumps in the range of the waits, even for a 64-bit counter. */
	return interval > 9U ? PART_NO_CLOCK : f->clock + interval;
}

static void conditions(const PartX *saved, const void *context, uint64 T)
{
	F s = *(const F *)context;
	for (unsigned i = 0; i < PART_COUNT(s.reg); i++) {
		char name[16];
		snprintf(name, sizeof(name), "reg[%u]", i);
		s.reg[i] = (uint32)part_value(saved, name);
	}
	s.key = part_value(saved, "service_key") != 0U;
	s.last = part_value(saved, "last");
	const F *f = &s;
	PART_CHECK(f->reg[0] == REVID, "C01");
	PART_CHECK(!(f->reg[TCR] & ~0x04c03ffeU) && !(f->reg[TGCR] & ~0xff1fU), "C01");
	PART_CHECK(!(f->reg[CTL] & ~0x70007U), "C01");
	PART_CHECK(f->reg[WD] == 0 || f->reg[WD] == 0x4000 || f->reg[WD] == 0x8000, "C01");
	PART_CHECK(!f->key || WDEN(f), "C02");
	PART_CHECK(!WDEN(f) || (MODE(f) == DOG && (f->reg[TGCR] & 3U) == 3U), "C02");
	PART_CHECK((!f->pre || f->key) && (!f->lock || !WDEN(f)), "C02");
	/* C03 allows any count and divider. */
	PART_CHECK(f->wave <= (CP(f) ? 1U : 4U), "C04");
	PART_CHECK(f->last <= edges(f, T), "C05");
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "last", f->last);
	for (unsigned i = 0; i < 32; i++) {
		part_x(to, "reg", f->reg[i]);
	}
	part_x(to, "service_key", f->key);
}

/* F01 to F35. The waits are differences between the clocks in the table. */
#define W_(wait, r, v) {wait, {WRITE, 4U*(r), v}, 0, "t0"}
#define G_(v) {0, {WRITE, 4U*TGCR, v}, 0, "t0"}
#define I_(v) {0, {WRITE, 4U*CTL, v}, 0, "t0"}
#define R_(wait, r, v) {wait, {READ, 4U*(r), 0}, v, ""}
#define T_(wait, v, out) {wait, {TICK, 0, 0}, v, out}
#define Z_(wait) {wait, {RESET, 0, 0}, 0, "i2 i4"}
#define BAD(op, a) {0, {op, a, 1}, -1, ""}
#define P12 "i3 i2"
#define P34 "i5 i4"
#define SPLIT_RUN(p) G_(7), W_(0, PRD, p), W_(0, TCR, 0x80)
#define DOG_SETUP G_(11), W_(0, PRD, 5), W_(0, TIM, 2)
#define FIRST W_(0, WD, ARM)
#define SECOND W_(0, WD, START)

static const PartStep f01[] = {Z_(9), R_(0, 0, REVID), R_(0, 1, 0), R_(0, 2, 0), R_(0, 3, 0), R_(0, 4, 0), R_(0, 5, 0),
	R_(0, 6, 0), R_(0, 7, 0), R_(0, 8, 0), R_(0, 9, 0), R_(0, 10, 0), R_(0, 11, 0), R_(0, 12, 0), R_(0, 13, 0),
	R_(0, 14, 0), R_(0, 15, 0), R_(0, 16, 0), R_(0, 17, 0), R_(0, 18, 0), R_(0, 19, 0), R_(0, 20, 0), R_(0, 21, 0),
	R_(0, 22, 0), R_(0, 23, 0), R_(0, 24, 0), R_(0, 25, 0), R_(0, 26, 0), R_(0, 27, 0), R_(0, 28, 0), R_(0, 29, 0),
	R_(0, 30, 0), R_(0, 31, 0), R_(0, 32, 0), {0, {WRITE, 0, U}, 0, ""}, W_(0, 11, U), W_(0, 12, U), W_(0, 18, U),
	W_(0, 23, U), {0, {WRITE, 0x80, U}, 0, ""}, R_(0, 0, REVID), R_(0, 11, 0), R_(0, 12, 0), R_(0, 18, 0), R_(0, 23, 0),
	BAD(READ_THREE, 0x10), BAD(READ_HALF, 0x13), BAD(READ, 0x1000), BAD(READ_NULL, 0x10), T_(0, -1, ""),
	{1, {READ, M-3U, 0}, -1, ""}, BAD(WRITE_HALF, 0x13), T_(0, -1, "")};
static const PartStep f02[] = {G_(3), W_(0, PRD, 2), W_(0, TCR, 0x80), T_(0, 2, ""), T_(1, 1, ""), R_(0, TIM, 1),
	T_(1, 3, P12), R_(0, TIM, 2), R_(0, TCR, 0x81), T_(1, 2, ""), R_(0, TIM, 0), R_(0, TCR, 0x80)};
static const PartStep f03[] = {G_(3), W_(0, TIM, U-1U), W_(0, TIM+1, 7), W_(0, PRD+1, 9), W_(0, TCR, 0x80),
	R_(1, TIM, U), T_(1, 4294967296LL, ""), R_(0, TIM+1, 7), R_(0, TIM+1, 7), R_(0, TIM, 0), R_(0, TIM+1, 8)};
static const PartStep f04[] = {G_(0x1f), W_(0, TIM, 3), W_(0, TIM+1, 200), W_(0, PRD, 4), W_(0, PRD+1, 202),
	W_(0, TCR, 0x80), T_(0, 3, ""), R_(1, TIM+1, 201), R_(0, TIM, 3), T_(1, 1, ""), R_(0, TIM+1, 202), R_(0, TIM, 3),
	T_(1, 1015, ""), R_(0, TIM+1, 0), R_(0, TIM, 4)};
static const PartStep f05[] = {G_(0x1207), W_(0, TIM+1, 15), W_(0, PRD+1, 16), W_(0, TCR, 0x800000), T_(0, 2, ""),
	R_(1, TGCR, 0x2207), T_(1, 51, P34), R_(0, TIM+1, 16), R_(0, TGCR, 0x207), R_(1, TGCR, 0x1207),
	R_(1, TGCR, 0x2207), R_(1, TGCR, 0x207), R_(0, TIM+1, 0)};
#define F06_SETUP G_(0x17), W_(0, PRD, 3), W_(0, CMP, 2), W_(0, CMP+2, 2), W_(0, CMP+3, 3), I_(1), W_(0, TCR, 0x80)
static const PartStep f06[] = {F06_SETUP, T_(0, 2, ""), T_(1, 1, ""), T_(1, 1, "i7 i6 i11 i10"), R_(0, CTL, 1),
	T_(1, 3, "i13 i12 " P12), R_(0, CTL, 3), R_(0, CAP, 3), T_(1, 2, "")};
#define BOTH G_(0x17), W_(0, PRD, 2), W_(0, PRD+1, 2), I_(0x10001), W_(0, TCR, 0x800080)
static const PartStep f07[] = {BOTH, T_(2, 3, P12), R_(0, CTL, 0x30003), R_(0, CAP, 2), R_(0, CAP+1, 2), I_(0x10003),
	R_(0, CTL, 0x30001), T_(3, 3, P12), R_(0, CTL, 0x30003)};
static const PartStep f08[] = {G_(0x17), W_(0, PRD, 3), I_(1), W_(0, TCR, 0xc0), W_(1, REL, 5), R_(0, REL, 5),
	T_(2, 1, P12), R_(0, TIM, 3), R_(0, PRD, 3), T_(1, 5, ""), R_(0, TIM, 0), R_(0, PRD, 5), T_(5, 1, P12)};
static const PartStep f09[] = {G_(0x17), W_(0, PRD, 3), I_(1), W_(0, TCR, 0x4c0), W_(1, REL, 5),
	{1, {READ, 0x10, 0}, 2, "t0"}, R_(0, CAP, 2), R_(0, PRD, 5), T_(0, 5, ""), T_(5, 1, P12)};
static const PartStep f10[] = {G_(7), W_(0, TIM, U-1U), W_(0, PRD, 1), W_(0, TCR, 0x48), T_(0, 3, ""),
	T_(1, 2, ""), R_(0, TIM, U), T_(1, 1, ""), R_(0, TIM, 0), R_(0, TCR, 0x49), T_(1, -1, P12), R_(0, TIM, 1),
	T_(1, -1, ""), R_(0, TIM, 1)};
static const PartStep f11[] = {G_(0x17), W_(0, CAP+1, 6), W_(0, CMP+7, 9), R_(0, CAP+1, 6), R_(0, CMP+7, 9),
	W_(0, PRD, 5), W_(0, TCR, 0x80), W_(1, TIM, 8), W_(0, PRD, 9), W_(0, TCR, 0xb0), G_(3), R_(0, TIM, 1),
	R_(0, PRD, 5), R_(0, TCR, 0x80), R_(0, TGCR, 0x17), G_(0x16), R_(0, TGCR, 0x16), R_(0, TCR, 0),
	R_(1, TIM, 1), G_(0x17), W_(0, TCR, 0x80), R_(1, TIM, 2)};
static const PartStep f12[] = {G_(7), W_(0, PRD, 5), W_(0, TCR, 0xa0), T_(5, 6, P12), R_(0, TCR, 0xa1),
	R_(1, TCR, 0xa1), R_(1, TCR, 0xa1), R_(1, TCR, 0xa0), T_(3, 6, P12), Z_(0), G_(7), W_(0, PRD, 5), W_(0, TCR, 0x88),
	T_(5, 6, P12), R_(0, TCR, 0x88), R_(1, TCR, 0x89), R_(1, TCR, 0x89), T_(4, 6, P12), R_(1, TCR, 0x88)};
static const PartStep f13[] = {SPLIT_RUN(2), T_(0, 5, ""), R_(0, TIM, 0), R_(1, TIM, 0), R_(1, TIM, 0), R_(1, TIM, 1),
	R_(1, TIM, 1), T_(0, 1, ""), {1, {READ, 0x10, 0}, 2, P12}, T_(0, 8, ""), R_(1, TIM, 2), R_(1, TIM, 2),
	R_(1, TIM, 0), R_(1, TIM, 0), R_(1, TIM, 1), R_(1, TIM, 1), R_(1, TIM, 1), {1, {READ, 0x10, 0}, 2, P12}};
static const PartStep f14[] = {F06_SETUP, T_(0, 3, ""), T_(2, 1, ""), T_(1, 4, P12), R_(0, CAP, 3), R_(0, CMP, 2),
	Z_(0), G_(0x17), W_(0, PRD, 3), W_(0, CMP, 2), I_(1), W_(0, TCR, 0x80), T_(0, 3, ""), T_(2, 1, ""),
	T_(1, 4, P12), R_(0, CAP, 3), R_(0, CMP, 2)};
static const PartStep f15[] = {G_(3), W_(0, TCR, 0x80), T_(0, -1, ""), T_(4, -1, ""), R_(0, TIM, 0), Z_(0), G_(1),
	W_(0, PRD, 4), W_(0, TCR, 0x80), T_(0, -1, ""), T_(4, -1, ""), R_(0, TIM, 0)};
static const PartStep f16[] = {SPLIT_RUN(2), T_(1, 1, P12), R_(0, TIM, 0), T_(1, 1, P12), R_(0, TIM, 0)};
static const PartStep f16_six[] = {SPLIT_RUN(2), T_(1, 1, P12 " " P12), R_(0, TIM, 0), T_(1, 1, P12 " " P12), R_(0, TIM, 0)};
static const PartStep f17[] = {G_(0x17), W_(0, PRD, 2), W_(0, PRD+1, 2), I_(0x10000), W_(0, TCR, 0x800080),
	T_(2, 3, P34), R_(0, CTL, 0x30002), {0, {WRITE, 0x44, 0x10001}, 0, P12 " t0"}, R_(0, CTL, 0x30003),
	I_(0x30003), R_(0, CTL, 0x10001)};
static const PartStep f18[] = {G_(0x3107), W_(0, PRD+1, 2), W_(0, TCR, 0x800000), T_(0, 17, ""), T_(1, 16, ""),
	T_(11, 5, ""), R_(0, TGCR, 0xf107), R_(1, TGCR, 0x107), R_(1, TGCR, 0x1107), R_(1, TGCR, 0x107), R_(0, TIM+1, 1),
	T_(2, 6, P34), Z_(0), G_(0x217), W_(0, PRD+1, 4), W_(0, REL+1, 2), I_(0x10000), W_(0, TCR, 0x4c00000),
	{4, {READ, 0x14, 0}, 1, "t0"}, R_(0, CAP+1, 1), R_(0, PRD+1, 2), R_(0, TGCR, 0x1217), T_(0, 5, ""), T_(5, 3, P34)};
static const PartStep f19[] = {G_(0x1f), W_(0, PRD, 1), W_(0, PRD+1, 1), W_(0, REL, 2), W_(0, REL+1, 2), W_(0, TCR, 0xc0),
	T_(2, 2, ""), W_(1, REL+1, 2), T_(1, 6, ""), R_(0, TIM, 0), R_(0, TIM+1, 0), R_(0, PRD, 2), R_(0, PRD+1, 2),
	T_(3, 3, ""), R_(0, TIM, 1), T_(3, 3, ""), R_(0, CTL, 2)};
static const PartStep f20[] = {W_(0, 1, 0x11223344), W_(0, 2, 0x11223344), W_(0, 3, 0x11223344),
	R_(0, 1, 0x11223344), R_(0, 2, 0x11223344), R_(0, 3, 0x11223344), {0, {WRITE_HALF, 5, 0xabcd}, 0, "t0"},
	{0, {READ_BYTE, 6, 0}, 0xab, ""}, R_(0, 1, 0x11abcd44), R_(0, 2, 0x11223344), R_(0, 3, 0x11223344)};
static const PartStep f20_byte[] = {BOTH, T_(2, 3, P12), {0, {WRITE_BYTE, 0x44, 3}, 0, "t0"}, R_(0, CTL, 0x30001)};
static const PartStep f21[] = {DOG_SETUP, FIRST, G_(3), W_(0, TIM, 8), W_(0, PRD, 9), T_(4, -1, ""), R_(0, TIM, 2),
	R_(0, TGCR, 11), R_(0, PRD, 5), SECOND, R_(0, TIM, 0), W_(2, WD, ARM), W_(1, WD, ARM), R_(1, TIM, 4),
	SECOND, R_(0, TIM, 0), R_(0, WD, 0x4000), T_(0, 5, "")};
#define ACTIVATE DOG_SETUP, W_(4, WD, ARM), SECOND
#define EXPIRED R_(0, TIM, 0), R_(0, WD, 0x8000), Z_(1), R_(0, WD, 0)
static const PartStep f22[] = {ACTIVATE, T_(5, -1, "r0"), EXPIRED};
static const PartStep f22_bad[] = {ACTIVATE, {2, {WRITE, 0x28, BAD_KEY}, 0, "r0 t0"}, EXPIRED};
static const PartStep f22_lone[] = {ACTIVATE, {2, {WRITE, 0x28, START}, 0, "r0 t0"}, EXPIRED};
static const PartStep f22_no_hook[] = {ACTIVATE, T_(5, -1, ""), EXPIRED};
static const PartStep f22_no_hook_bad[] = {G_(11), W_(0, PRD, 5), FIRST, SECOND, W_(2, WD, BAD_KEY), EXPIRED};
static const PartStep f23[] = {G_(3), FIRST, R_(0, WD, 0), G_(9), FIRST, R_(0, WD, 0), G_(11), W_(0, WD, 0), R_(0, WD, 0),
	FIRST, W_(0, WD, 0xda7e0000), R_(0, WD, 0x4000), T_(0, -1, ""), {0, {WRITE, 0x28, BAD_KEY}, 0, "r0 t0"},
	W_(0, WD, 0x8000), R_(0, WD, 0), FIRST, R_(0, WD, 0), R_(0, TIM, 0)};
static const PartStep f23_half[] = {G_(11), FIRST, {0, {WRITE, 0x28, BAD_KEY}, 0, "r0 t0"},
	{0, {WRITE_HALF, 0x2a, 0x1234}, 0, "t0"}, R_(0, WD, 0x8000)};
static const PartStep f24[] = {G_(7), W_(0, PRD, 1), W_(0, PRD+1, 1), W_(0, TCR, 0x800080), T_(1, 2, P12 " " P12),
	{0, {RESET, 0, 0}, 0, "i2"}, G_(7), W_(0, PRD, 2), W_(0, TCR, 0x88), T_(2, 3, P12), W_(1, TCR, 8), R_(0, TIM, 0), R_(0, TCR, 9),
	W_(0, TCR, 0), R_(0, TCR, 1), R_(1, TCR, 0)};
static const PartStep f25[] = {G_(0x13), W_(0, TIM, 1), W_(0, TIM+1, 1), W_(0, PRD, 2), W_(0, PRD+1, 1),
	W_(0, REL, 3), W_(0, REL+1, 2), W_(0, TCR, 0xc0), R_(0, TIM+1, 1), R_(0, TIM, 1), T_(1, 1, ""),
	R_(0, CAP, 2), R_(0, CAP+1, 1), T_(1, 8589934595LL, ""), R_(0, TIM, 0), R_(0, TIM+1, 0), R_(0, PRD, 3),
	R_(0, PRD+1, 2), Z_(0), G_(7), W_(0, PRD, 4), W_(0, TCR, 0x480), R_(1, TIM, 1), R_(0, TIM, 1)};
static const PartStep f26[] = {G_(3), W_(0, PRD, U), W_(0, PRD+1, U), W_(0, TIM, U-1U), W_(0, TIM+1, U),
	W_(0, TCR, 0x80), T_(0, 1, ""), T_(1, -1, P12)};
static const PartStep f26_chain[] = {G_(0x1f), W_(0, PRD, U), W_(0, PRD+1, U), W_(0, TCR, 0x80),
	T_(0, -4294967296LL, ""), T_(1, -4294967297LL, "")};
static const PartStep f27[] = {G_(0x17), W_(0, PRD, 4), W_(0, TCR, 0x480), {2, {READ_BYTE, 0x10, 0}, 2, "t0"},
	R_(0, CAP, 2), BAD(READ, 0x11), T_(0, 4, "")};
static const PartStep f27_no_hook[] = {{0, {WRITE, 0x24, 0x17}, 0, ""}, {0, {WRITE, 0x18, 4}, 0, ""},
	{0, {WRITE, 0x20, 0x480}, 0, ""}, {2, {READ_BYTE, 0x10, 0}, 2, ""}, R_(0, CAP, 2), BAD(READ, 0x11), T_(0, 4, "")};
static const PartStep f28[] = {G_(0x17), W_(0, TIM, 8), W_(0, PRD, 3), W_(0, CMP, 9), W_(0, CMP+1, 6), W_(0, TCR, 0x80),
	T_(0, 1, ""), T_(1, 4294967290LL, "i7 i6"), T_(4294967290U, 4, ""), R_(0, TIM, 3)};
static const PartStep f29[] = {G_(0x17), W_(0, PRD, 1), W_(0, PRD+1, 1), I_(0x10001), W_(0, TCR, 0xc000c0),
	T_(1, 1, P12 " " P34), R_(0, CTL, 0x30003), T_(1, -1, ""), R_(0, TIM, 0), R_(0, TIM+1, 0), R_(0, PRD, 0),
	R_(0, PRD+1, 0), T_(1, -1, "")};
/* S17. A refused call lets the clock reach 2 without settling the timer. */
static const PartStep f30[] = {SPLIT_RUN(4), T_(0, 4, ""), {2, {READ, 0x11, 0}, -1, ""}, R_(0, TIM, 2),
	T_(0, 2, ""), T_(2, 5, P12)};
static const PartStep f30_ticks[] = {SPLIT_RUN(4), T_(0, 4, ""), T_(1, 3, ""), T_(1, 2, ""), R_(0, TIM, 2), T_(2, 5, P12)};
static const PartStep f31[] = {G_(7), W_(0, PRD, 3), W_(0, PRD+1, 1), W_(0, TCR, 0x800080),
	T_(1, 1, P34 " " P12 " " P34), R_(0, TIM, 0), R_(0, TIM+1, 0), T_(1, 1, P34 " " P12 " " P34)};
static const PartStep f32[] = {G_(11), W_(0, PRD, 2), FIRST, SECOND, T_(2, -1, ""), R_(0, WD, 0), R_(0, TIM, 0)};
static const PartStep f33[] = {G_(0x17), W_(0, TIM, 3), W_(0, TCR, 0x400), {0, {READ, 0x10, 0}, 3, "t0"},
	R_(0, CAP, 0), T_(0, -1, ""), Z_(0), G_(0x17), W_(0, TIM, 3), W_(0, PRD, 5), W_(0, TCR, 0x440),
	{0, {READ, 0x10, 0}, 3, "t0"}, R_(0, CAP, 0), T_(0, 5, "")};
static const PartStep f34[] = {G_(0x207), W_(0, PRD+1, 1), W_(0, TCR, 0x400000), T_(1, -1, P34),
	R_(0, TIM+1, 1), R_(0, TGCR, 0x207), T_(1, -1, "")};
static const PartStep f35[] = {G_(0x1f), W_(0, TIM, U), W_(0, TIM+1, U), W_(0, PRD, U), W_(0, PRD+1, U),
	W_(0, TCR, 0x80), T_(0, -1, ""), Z_(0), G_(0x3007), W_(0, PRD+1, 2), W_(0, TCR, 0x800000), T_(0, 15, ""),
	T_(15, 3, P34)};

/* The other schedules of S15 and S18. */
/* With F21's start of 2 the code counts from the first key by N11, so it reaches 5 at 7 and resets there. */
static const PartStep keys[] = {DOG_SETUP, W_(4, WD, ARM), FIRST, R_(2, TIM, 2), W_(1, WD, START), R_(0, TIM, 0),
	R_(0, WD, 0x4000), T_(0, 5, "")};
#define COMPARE(i, out) W_(0, CMP+i, 2), R_(0, CMP+i, 2), T_(2, 1, out), W_(0, CMP+i, 0), T_(2, 3, P12)
#define COMPARES(a,b,c,d,e,f,g,h) G_(0x17), W_(0, PRD, 3), W_(0, TCR, 0x80), I_(1), \
	COMPARE(0, a), COMPARE(1, b), COMPARE(2, c), COMPARE(3, d), COMPARE(4, e), COMPARE(5, f), COMPARE(6, g), COMPARE(7, h)
static const PartStep wired[] = {COMPARES("i7 i6", "i9 i8", "i11 i10", "i13 i12", "i15 i14", "i17 i16", "i19 i18", "i21 i20")};
static const PartStep unwired[] = {COMPARES("", "", "", "", "", "", "", "")};

/* Late calls of N10, including the two sides of a reload. */
static const PartStep late[] = {G_(0x17), W_(0, PRD, 2), W_(0, REL, 3), W_(0, TCR, 0xc0), T_(8, 2, ""),
	R_(0, TIM, 1), Z_(0), G_(0x1f), W_(0, PRD, 2), W_(0, PRD+1, 1), W_(0, REL, 3), W_(0, REL+1, 4),
	W_(0, TCR, 0xc0), T_(19, 2, ""), R_(0, TIM, 2), R_(0, TIM+1, 3)};
static const PartStep late_cmp[] = {G_(0x17), W_(0, TIM, U), W_(0, PRD, 1), W_(0, CMP, 2), W_(0, TCR, 0x80),
	T_(3, 1, ""), Z_(0), G_(0x17), W_(0, PRD, 1), W_(0, REL, 3), W_(0, CMP, 2), W_(0, TCR, 0xc0),
	T_(4, 1, "i7 i6"), Z_(0), G_(0x17), W_(0, TIM, 3), W_(0, PRD, 3), W_(0, REL, 1), W_(0, CMP, 2), W_(0, TCR, 0xc0),
	T_(3, 1, "")};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", PLAIN, f01), PART_SCRIPT("F02", PLAIN, f02), PART_SCRIPT("F03", PLAIN, f03),
	PART_SCRIPT("F04", PLAIN, f04), PART_SCRIPT("F05", PLAIN, f05), PART_SCRIPT("F06", FOUR, f06),
	PART_SCRIPT("F07", SHARED, f07), PART_SCRIPT("F08", PLAIN, f08), PART_SCRIPT("F09", PLAIN, f09),
	PART_SCRIPT("F10", PLAIN, f10), PART_SCRIPT("F11", PLAIN, f11), PART_SCRIPT("F12", PLAIN, f12),
	PART_SCRIPT("F13", SLOW, f13), PART_SCRIPT("F14", PLAIN, f14), PART_SCRIPT("F15", PLAIN, f15),
	PART_SCRIPT("F16, 3", THREE, f16), PART_SCRIPT("F16, 6", SIX, f16_six), PART_SCRIPT("F17", PLAIN, f17),
	PART_SCRIPT("F18", PLAIN, f18), PART_SCRIPT("F19", PLAIN, f19), PART_SCRIPT("F20", PLAIN, f20),
	PART_SCRIPT("F20, byte", SHARED, f20_byte), PART_SCRIPT("F21", PLAIN, f21), PART_SCRIPT("F22", PLAIN, f22),
	PART_SCRIPT("F22, bad key", PLAIN, f22_bad), PART_SCRIPT("F22, DA7E", PLAIN, f22_lone),
	PART_SCRIPT("F22, no hook", NO_RESET, f22_no_hook), PART_SCRIPT("F22, bad key without hook", NO_RESET, f22_no_hook_bad),
	PART_SCRIPT("F23", PLAIN, f23),
	PART_SCRIPT("F23, halfword", PLAIN, f23_half), PART_SCRIPT("F24", SHARED, f24), PART_SCRIPT("F25", PLAIN, f25),
	PART_SCRIPT("F26", PLAIN, f26), PART_SCRIPT("F26, chain", PLAIN, f26_chain), PART_SCRIPT("F27", PLAIN, f27),
	PART_SCRIPT("F27, no hook", NO_TICK, f27_no_hook), PART_SCRIPT("F28", TWO, f28), PART_SCRIPT("F29", PLAIN, f29),
	PART_SCRIPT("F30", PLAIN, f30), PART_SCRIPT("F30, ticks", PLAIN, f30_ticks), PART_SCRIPT("F31", FAST, f31),
	PART_SCRIPT("F32", GP, f32), PART_SCRIPT("F33", PLAIN, f33), PART_SCRIPT("F34, 5", FIVE, f34),
	PART_SCRIPT("F34, 7", SEVEN, f34), PART_SCRIPT("F35", PLAIN, f35), PART_SCRIPT("S15", PLAIN, keys),
	PART_SCRIPT("S18", EIGHT, wired), PART_SCRIPT("S18, no lines", UNWIRED, unwired),
	PART_SCRIPT("N10, reload", PLAIN, late), PART_SCRIPT("N10, compares", TWO, late_cmp)
};

/* S01 to S20 */
#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01, MODE(f) == WIDE && f->reg[TIM+1] == 8 && last->op == TICK)
AT(s02, MODE(f) == CHAIN && f->reg[TIM] == 3 && f->reg[TIM+1] == 202 && f->reg[PRD+1] == 202)
AT(s03, MODE(f) == SPLIT && f->reg[TGCR] == 0x2207 && f->reg[TIM+1] == 15 && go(f, 1))
AT(s04_before, f->p.compares == 4 && f->reg[CMP] == 2 && f->reg[CMP+2] == 2 && f->reg[TIM] == 1)
AT(s04_after, f->p.compares == 4 && f->reg[CMP] == 2 && f->reg[CMP+2] == 2 && f->reg[TIM] == 2)
AT(s05_before, f->p.combined && f->reg[CTL] == 0x30003 && last->op == TICK)
AT(s05_after, f->p.combined && f->reg[CTL] == 0x30001 && last->op == WRITE && last->a == 0x44)
AT(s06, enable(f, 0) == 3 && f->reg[TIM] == 3 && f->reg[PRD] == 3 && f->reg[REL] == 5)
AT(s07, last->op == READ && last->a == 0x10 && f->reg[TCR] == 0x4c0 && !f->reg[TIM])
AT(s08, enable(f, 0) == 1 && f->reg[TIM] == 1 && f->reg[PRD] == 1 && !go(f, 0))
AT(s09_pulse, f->reg[TCR] == 0xa0 && f->reg[PRD] == 5 && !f->reg[TIM])
AT(s09_clock, f->reg[TCR] == 0x88 && f->reg[PRD] == 5 && f->reg[TIM] == 1)
AT(s10_before, f->p.machine_hz == 5 && T == f->enabled + 4 && f->reg[TIM] == 1)
AT(s10_after, f->p.machine_hz == 5 && T == f->enabled + 5 && f->reg[TIM] == 2)
AT(s11, f->reg[TGCR] == 0x16 && last->op == READ && last->a == 0x10)
AT(s12, MODE(f) == WIDE && f->reg[REL] == 3 && f->reg[REL+1] == 2 && last->a == 0x38)
AT(s13, (f->p.hz == 3 || f->p.hz == 6) && T == f->enabled + 1 && last->op == TICK && !f->reg[TIM])
AT(s14, f->reg[1] == 0x11223344 && f->reg[2] == f->reg[1] && f->reg[3] == f->reg[1])
AT(s15, f->key && last->op == WRITE && last->b == ARM)
AT(s15_wait, f->key && last->op == READ && last->a == 0x10)
AT(s16, f->reg[WD] == 0x8000)
AT(s16_clear, !f->reg[WD] && last->op == WRITE && last->a == 0x28 && last->b == 0x8000)
AT(s17, f->last < edges(f, T) && go(f, 0) && !f->reg[TIM])
AT(s18, last->op == WRITE && last->a >= 0x60 && last->a < 0x80 && last->b == 2 && !f->reg[TIM])
AT(s19, WDEN(f) && !f->key && last->op == WRITE && last->b == START)
AT(s20_both, f->p.hz == 4 && last->op == TICK && !f->reg[TIM] && !f->reg[TIM+1] && go(f, 1))
AT(s20_once, enable(f, 1) == 1 && !go(f, 1) && f->reg[TIM+1] == 1 && f->reg[PRD+1] == 1)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04, before", s04_before}, {"S04, after", s04_after},
	{"S05, before", s05_before}, {"S05, after", s05_after}, {"S06", s06}, {"S07", s07}, {"S08", s08},
	{"S09, pulse", s09_pulse}, {"S09, clock", s09_clock}, {"S10, before", s10_before}, {"S10, after", s10_after},
	{"S11", s11}, {"S12", s12}, {"S13", s13}, {"S14", s14}, {"S15", s15}, {"S15, waiting", s15_wait},
	{"S16", s16}, {"S16, clear", s16_clear}, {"S17", s17}, {"S18", s18}, {"S19", s19}, {"S20, both", s20_both},
	{"S20, one shot", s20_once}
};

#define ISSUE "hakoniwalab/athrill-device: Timer64P, not opened yet"
static const PartKnown known[] = {
	{"N1", ISSUE}, {"N2", ISSUE}, {"N3", ISSUE}, {"N4", ISSUE}, {"N5", ISSUE}, {"N6", ISSUE}, {"N7", ISSUE},
	{"N8", ISSUE}, {"N9", ISSUE}, {"N10", ISSUE}, {"N11", ISSUE}, {"N12", ISSUE}, {"N13", ISSUE}, {"N14", ISSUE},
	{"N33", ISSUE}
};

/* What the conditions have to see */
#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(off, !WDEN(f))
WHEN(always, f != NULL)

static const PartBad bad[] = {
	{"C01", "reg[0]", 0, always},
	{"C01", "reg[8]", 1, always},
	{"C02", "service_key", 1, off},
	{"C05", "last", M, always}
};

/* Start each run in one of the modes. Waits, ticks at a deadline and
 * the later accesses are random, including calls past a match. */
#define SET(r, v) {WRITE, 4U*(r), v}
#define GET(r) {READ, 4U*(r), 0}
static const PartEvent setup[CONFIG_COUNT][10] = {
	[PLAIN] = {SET(TGCR, 3), SET(TIM, U-1U), SET(TIM+1, 7), SET(PRD+1, 9), SET(TCR, 0x80), GET(TIM),
		{TICK, 0, 0}, GET(TIM+1)},
	[FOUR] = {SET(TGCR, 0x17), SET(PRD, 3), SET(CMP, 2), SET(CMP+2, 2), SET(CMP+3, 3), SET(CTL, 1), SET(TCR, 0x80)},
	[SHARED] = {SET(TGCR, 0x17), SET(PRD, 2), SET(PRD+1, 2), SET(CTL, 0x10001), SET(TCR, 0x800080)},
	[SLOW] = {SET(TGCR, 7), SET(PRD, 2), SET(TCR, 0x80)},
	[THREE] = {SET(TGCR, 7), SET(PRD, 2), SET(TCR, 0x80)},
	[SIX] = {SET(TGCR, 7), SET(PRD, 2), SET(TCR, 0x80)},
	[NO_RESET] = {SET(TGCR, 11), SET(PRD, 5), SET(WD, ARM), SET(WD, 0xda7e0000), SET(WD, START), SET(WD, BAD_KEY)},
	[NO_TICK] = {SET(TGCR, 0x17), SET(PRD, 3), SET(REL, 5), SET(TCR, 0x4c0), GET(TIM), GET(PRD), GET(REL)},
	[TWO] = {SET(TGCR, 7), SET(TIM, U-1U), SET(PRD, 1), SET(TCR, 0x48)},
	[FAST] = {SET(TGCR, 7), SET(PRD, 3), SET(PRD+1, 1), SET(TCR, 0x800080)},
	[GP] = {SET(TGCR, 11), SET(PRD, 5), SET(WD, ARM), SET(WD, START), SET(WD, ARM), GET(TIM), SET(WD, START)},
	[FIVE] = {SET(TGCR, 0x207), SET(PRD+1, 1), SET(TCR, 0x400000)},
	[SEVEN] = {SET(TGCR, 0x1207), SET(TIM+1, 15), SET(PRD+1, 16), SET(TCR, 0x800000)},
	[EIGHT] = {SET(TGCR, 0x17), SET(PRD, 3), SET(CMP, 2), SET(TCR, 0x80)},
	[UNWIRED] = {SET(TGCR, 0x1f), SET(TIM, 3), SET(TIM+1, 200), SET(PRD, 4), SET(PRD+1, 202), SET(TCR, 0x80)},
	[BOARD] = {SET(1, 0x11223344), SET(2, 0x11223344), SET(3, 0x11223344), GET(1), GET(2), GET(3)},
	[PULSE] = {SET(TGCR, 7), SET(PRD, 5), SET(TCR, 0xa0)},
	[CLOCK] = {SET(TGCR, 7), SET(PRD, 5), SET(TCR, 0x88)},
	[HELD] = {SET(TGCR, 0x17), SET(PRD, 5), SET(TCR, 0x80), SET(TGCR, 0x16), GET(TIM)},
	[RELOAD] = {SET(TGCR, 0x13), SET(REL, 3), SET(REL+1, 2), SET(PRD, 3), SET(TCR, 0xc0)}
};

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned reads[] = {0x10, 0x14, 0x20, 0x24, 0x28, 0x44, 0x3c, 0x40, 0x1000, 0x11, 0x80, 0x30, 0};
	static const unsigned writes[] = {4, 8, 12, 0x10, 0x14, 0x18, 0x1c, 0x20, 0x20, 0x24, 0x24, 0x34, 0x38, 0x3c, 0x40,
		0x44, 0x44, 0x2c, 0, 0x80};
	static const unsigned widths[] = {READ, READ, READ, READ_BYTE, READ_HALF, READ_THREE};
	static const unsigned sizes[] = {WRITE, WRITE, WRITE, WRITE, WRITE_BYTE, WRITE_HALF};
	static const PartEvent keys[] = {{WRITE, 0x28, ARM}, {WRITE, 0x28, START}, {WRITE, 0x28, BAD_KEY}, {WRITE, 0x28, 0x8000},
		{WRITE, 0x28, 0xda7e0000}, {WRITE_BYTE, 0x29, 0x40}, {WRITE_HALF, 0x2a, 0xda7e}, {WRITE_HALF, 0x2a, 0x1234}};
	static const uint32 values[] = {0, 1, 2, 3, 5, U, U-1U};
	static const uint32 controls[] = {0, 0x80, 0xc0, 0x480, 0x88, 0x800080, 0xc004c0, 0x400000, 0x4c00000, 0x48};
	static const uint32 global[] = {3, 7, 0x17, 0x1f, 0xb, 0x16, 0x15, 0x3107, 0x1207, 0x207};
	static const uint32 flags[] = {1, 0x10001, 0x30003, 0x10000, 3};
	const F *f = context;
	if (f->p.combined && f->reg[CTL] == 0x30003 && f->reg[TIM] == 2 && f->reg[TIM+1] == 2) {
		return (PartEvent)SET(CTL, 0x10003);
	}
	if (f->step < PART_COUNT(setup[0])) {
		PartEvent e = setup[f->config][f->step];
		if (e.op || e.a || e.b) {
			if (e.a == 0x60 && f->p.compares == 8) {
				e.a += 4U * part_random(random, 8);
			}
			return e;
		}
	}
	unsigned kind = part_random(random, 100);
	if (kind < 35U) {
		return (PartEvent){TICK, 0, 0};
	}
	if (kind < 55U) {
		unsigned a = part_random(random, 8) ? PART_PICK(random, reads) : 0x60 + 4U * part_random(random, 8);
		return (PartEvent){PART_PICK(random, widths), a, 0};
	}
	if (kind < 57U) {
		return (PartEvent){RESET, 0, 0};
	}
	if (kind < 66U) {
		return PART_PICK(random, keys);
	}
	unsigned a = part_random(random, 8) ? PART_PICK(random, writes) : 0x60 + 4U * part_random(random, 8);
	uint32 v = part_random(random, 8) ? PART_PICK(random, values) : part_random(random, U);
	if (a == 0x20) {
		v = PART_PICK(random, controls);
	} else if (a == 0x24) {
		v = PART_PICK(random, global);
	} else if (a == 0x44) {
		v = PART_PICK(random, flags);
	} else if (a >= 0x10 && a <= 0x1c && f->p.hz > f->p.machine_hz) {
		v = part_random(random, 6);
	}
	unsigned op = PART_PICK(random, sizes);
	return (PartEvent){op, a + part_random(random, 5U-size(op)), v};
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 1, 1, 2, 2, 3, 5, 9};
	static const char *const each[] = {"reg", NULL};
	static const char *const checks[] = {"reg[0]", "reg[11]", "reg[12]", "reg[15]", "reg[16]", "reg[18]", "reg[19]",
		"reg[20]", "reg[21]", "reg[22]", "reg[23]", NULL};
	static const PartCheck check = {
		.name = "am1808-timer", .configs = CONFIG_COUNT, .open = open_world, .close = close_world, .instance = instance,
		.model = apply, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .checks = checks, .runs = 60, .steps = 48
	};
	PartCheck with_state = check;
	with_state.state = model->state;
	return part_check_main(&with_state, argc, argv);
}
