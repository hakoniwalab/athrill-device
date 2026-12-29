/* am1808-ehrpwm.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "am1808_pwm.h"

#include <stdlib.h>
#include <stdio.h>
#include <string.h>

enum { TICK, READ, WRITE, RB, WB, RH, WH, BAD_SIZE, BAD_WRITE, NULL_READ, ROUTE, WATCH, SAMPLE, HIGH, BOUNDARY,
	NULL_SAMPLE, NULL_HIGH, NULL_BOUNDARY, RESET, SETUP, PAIR, REGISTERS, FEATURES };
enum { CHANNELS = 2, LIMIT = 0x2000, MODULES = 2 };
enum { B1 = 1, B2 = 2, B3 = 4, B4 = 8, B5 = 16, B6 = 32, X1 = 64 };
enum { TBCTL, TBSTS = 2, TBPHSHR = 4, TBPHS = 6, TBCNT = 8, TBPRD = 10, CMPCTL = 14,
	CMPAHR = 16, CMPA = 18, CMPB = 20, AQCTLA = 22, AQCTLB = 24, AQSFRC = 26, AQCSFRC = 28,
	DBCTL = 30, DBRED = 32, DBFED = 34, TZSEL = 36, TZCTL = 40, TZEINT = 42, TZFLG = 44, TZCLR = 46,
	TZFRC = 48, ETSEL = 50, ETPS = 52, ETFLG = 54, ETCLR = 56, ETFRC = 58, PCCTL = 60, HRCNFG = 0x1040 };
enum { UP, DOWN, BOTH, STOP };
enum { Z, TOP, CAU, CAD, CBU, CBD };

/* P */
typedef struct {
	uint64 base;
	uint32 clock, irq, mux[CHANNELS][3];
	unsigned route, watch, source;
} P;

static P parameters(unsigned config)
{
	static const uint32 clocks[] = {1, 3, 2, 5};
	unsigned i = config % MODULES;
	P p = { .base = 0x01f00000U + i * 0x2000U, .clock = clocks[config / MODULES % PART_COUNT(clocks)],
		.irq = 63U + 2U * i, .route = 7, .source = config / MODULES % 3U };
	for (unsigned x = 0; x < CHANNELS; x++) {
		p.mux[x][0] = 3U + i * 2U;
		p.mux[x][1] = x;
		p.mux[x][2] = 2;
	}
	return p;
}

/* The model and its neighbours */
typedef struct {
	P p;
	uint64 clock;
	AthrillDeviceNode node;
	Am1808Pwm *pwm;
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_am1808_ehrpwm_model;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static uint64 time_now(void *context) { return world_of(context)->clock; }
static uint64 frequency(void *context) { return world_of(context)->p.clock * 1000000ULL; }

static sint32 get_reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	World *w = world_of(context);
	if (index != 0U) {
		return -1;
	}
	*base = w->p.base;
	*size = LIMIT;
	return 0;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	World *w = world_of(context);
	if (strcmp(name, "athrill,pinmux") != 0) {
		return -1;
	}
	*data = w->p.mux;
	*size = sizeof(w->p.mux);
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	World *w = world_of(context);
	if (!strcmp(name, "athrill,pinmux") && index < 3U * CHANNELS) {
		*value = w->p.mux[index / 3U][index % 3U];
	} else if (!strcmp(name, "clock-frequency") && index == 0U && w->p.source == 0U) {
		*value = 1000000;
	} else {
		return -1;
	}
	return 0;
}

static sint32 fixed_clock(void *context, uint32 index, uint64 *hz)
{
	if (world_of(context)->p.source != 1U || index != 0U) {
		return -1;
	}
	*hz = 1000000;
	return 0;
}

static sint32 clock_frequency(void *context, AthrillDeviceNodeId node, const char *name, uint64 *hz)
{
	World *w = world_of(context);
	if (w->p.source != 2U || node != w->node.id || name != NULL) {
		return -1;
	}
	*hz = 1000000;
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	World *w = world_of(context);
	if (name != NULL || index >= CHANNELS) {
		return -1;
	}
	line->value = w->p.irq + index;
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)world_of(context);
	part_output('i', 2U * line.value + (level != 0));
	return 0;
}

static void request_tick(void *context)
{
	(void)world_of(context);
	part_wake();
	part_output('k', 1);
}

static void tell(AthrillDevicePwmSample sample)
{
	part_output('e', sample.enabled);
	part_output('p', sample.period_clocks);
	part_output('h', sample.high_clocks);
}

static void change(void *context, uint32 channel, uint64 time, const AthrillDevicePwmSample *sample)
{
	(void)world_of(context);
	part_output('w', channel);
	part_output('t', time);
	tell(*sample);
}

/* SYSCFG sends the register image, including the two fields in one word. */
static void route(World *w, unsigned bits)
{
	uint32 reg[0x184 / 4] = {0};
	reg[0x180 / 4] = bits & 4U ? 0x1000 : 0;
	for (unsigned i = 0; i < CHANNELS; i++) {
		const uint32 *m = w->p.mux[i];
		if (bits & (1U << i)) {
			reg[0x120 / 4 + m[0]] |= m[2] << (4U * m[1]);
		}
	}
	w->p.route = bits;
	am1808_pwm_syscfg(w->pwm, reg);
}

/* The standalone model has no SYSCFG instance to attach to. */
int am1808_syscfg_attach(void *syscfg, Am1808Pwm *pwm)
{
	(void)syscfg;
	(void)pwm;
	return -1;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .time_frequency_hz = frequency, .clock_frequency_hz = clock_frequency, .irq_set = irq_set
	};
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = get_reg, .get_property = get_property, .get_u32 = get_u32
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .get_fixed_clock = fixed_clock,
		.request_tick = request_tick
	};
	(void)restoring;
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->p = parameters(config);
	w->node = (AthrillDeviceNode){ .path = "/ehrpwm", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	void *instance;
	if (model->create(&create, &instance) != 0 || model->connect(instance, &connect) != 0) {
		part_fail("the model does not start");
	}
	w->pwm = instance;
	route(w, w->p.route);
	model->reset(instance);
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->pwm);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->pwm; }

static void carry(void *from, void *to)
{
	World *old = from, *w = to;
	route(w, old->p.route);
	w->clock = old->clock;
	w->p.watch = old->p.watch;
	for (unsigned i = 0; i < CHANNELS; i++) {
		if (w->p.watch & (1U << i)) {
			model->pwm->watch_changes(w->pwm, i + 1U, change, w);
		}
	}
}

static unsigned size(unsigned op)
{
	static const unsigned sizes[] = {0, 4, 4, 1, 1, 2, 2, 3, 0, 4};
	return sizes[op];
}

static std_bool writing(unsigned op)
{
	return op == WRITE || op == WB || op == WH || op == BAD_WRITE;
}

/* A read of the whole register bank and repeated writes to the four
 * stored-only features are made at a single clock. */
static const PartEvent features[] = {
	{WH, HRCNFG, 3}, {WH, DBCTL, 3}, {WH, PCCTL, 1}, {WH, TZSEL, 1}
};

/* Initial register settings at one clock, before the first edge. */
static unsigned setup(const PartEvent *e, PartEvent writes[7])
{
	unsigned dir = (unsigned)e->a & 3U, p = (unsigned)(e->a >> 2) & 0xffffU;
	writes[0] = (PartEvent){WH, TBCTL, 8U | dir};
	writes[1] = (PartEvent){WH, TBPRD, p};
	if (e->b == UINT64_MAX) {
		return 2;
	}
	writes[2] = (PartEvent){WH, CMPCTL, 0x50};
	writes[3] = (PartEvent){WH, CMPA, e->b & 0xffffU};
	writes[4] = (PartEvent){WH, CMPB, (e->b >> 16) & 0xffffU};
	if (e->a >> 18) {
		writes[5] = (PartEvent){WH, AQCTLA, (e->a >> 18) & 0xfffU};
		writes[6] = (PartEvent){WH, AQCTLB, e->a >> 30};
		return 7;
	}
	return 5;
}

static uint64 apply(void *world, const PartEvent *e, uint64 T)
{
	World *w = world;
	w->clock = T;
	if (e->op == REGISTERS) {
		for (unsigned r = 0; r < 64U; r += 4) {
			uint64 word;
			if (model->mmio->read(w->pwm, w->p.base + r, 4, &word) != 0) {
				return (uint64)-1;
			}
			part_output('r', word);
		}
		return 0;
	}
	if (e->op == FEATURES) {
		for (unsigned i = 0; i < PART_COUNT(features); i++) {
			if (model->mmio->write(w->pwm, w->p.base + features[i].a, 2, features[i].b) != 0) {
				return (uint64)-1;
			}
		}
		return 0;
	}
	if (e->op == PAIR) {
		for (uint32 x = 1; x <= 2; x++) {
			uint64 high;
			if (model->pwm->high_time_at_boundary(w->pwm, x, e->a, e->b, &high) != 0) {
				return (uint64)-1;
			}
			part_output(x == 1 ? 'a' : 'b', high);
		}
		return 0;
	}
	if (e->op == SETUP) {
		PartEvent writes[7];
		unsigned count = setup(e, writes);
		for (unsigned i = 0; i < count; i++) {
			if (model->mmio->write(w->pwm, w->p.base + writes[i].a, 2, writes[i].b) != 0) {
				return (uint64)-1;
			}
		}
		return 0;
	}
	uint64 value = UINT64_MAX;
	unsigned channel = (unsigned)e->a;
	sint32 rc;
	if (e->op == TICK) {
		AthrillDeviceTickResult tick = {0};
		if (model->tick(w->pwm, T, &tick) != 0 || tick.contract != ATHRILL_DEVICE_TICK_DEADLINE) {
			part_fail("no deadline");
		}
		return tick.next_event_interval;
	}
	if (e->op <= NULL_READ) {
		uint64 address = w->p.base + e->a;
		if (writing(e->op)) {
			return (uint64)model->mmio->write(w->pwm, address, size(e->op), e->b);
		}
		rc = model->mmio->read(w->pwm, address, size(e->op), e->op == NULL_READ ? NULL : &value);
	} else if (e->op == ROUTE) {
		route(w, channel);
		return 0;
	} else if (e->op == RESET) {
		return (uint64)model->reset(w->pwm);
	} else if (e->op == WATCH) {
		rc = model->pwm->watch_changes(w->pwm, channel, e->b ? change : NULL, w);
		if (!rc) {
			w->p.watch &= ~(1U << (channel - 1U));
			w->p.watch |= (e->b != 0U) << (channel - 1U);
		}
		return (uint64)rc;
	} else if (e->op == SAMPLE || e->op == NULL_SAMPLE) {
		AthrillDevicePwmSample sample = {FALSE, UINT64_MAX, UINT64_MAX};
		rc = model->pwm->sample(w->pwm, channel, e->op == SAMPLE ? &sample : NULL);
		if (!rc) {
			tell(sample);
		} else if (sample.enabled || sample.period_clocks != UINT64_MAX || sample.high_clocks != UINT64_MAX) {
			part_fail("failed sample wrote a result");
		}
		return (uint64)rc;
	} else {
		uint64 from = e->b >> 32, to = (uint32)e->b;
		if (e->op == HIGH || e->op == NULL_HIGH) {
			rc = model->pwm->high_time(w->pwm, channel, from, to, e->op == HIGH ? &value : NULL);
		} else {
			rc = model->pwm->high_time_at_boundary(w->pwm, channel, from, to, e->op == BOUNDARY ? &value : NULL);
		}
	}
	if (rc && value != UINT64_MAX) {
		part_fail("failed call wrote a result");
	}
	return rc ? (uint64)rc : value;
}

#define LINES(X) X(U01) X(U02) X(U03) X(U04) X(U05) X(U06) X(B01) X(B02) X(B03) X(B04) X(B05) \
	X(H01) X(H02) X(H03) X(H04) X(H05) X(H06) X(E01) X(E02) X(I01) X(J01) X(D01) \
	X(D02) X(D03) X(D04) X(D05) X(D06) X(D07) X(D08) X(D09) X(D10) X(D11) X(D12) \
	X(D13) X(D14) X(L01) X(L02) X(L03) X(L04) X(A01) X(A02) X(A03) X(A04) X(A05) \
	X(A06) X(A07) X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) X(R07) X(R08) X(R09) \
	X(R10) X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07) X(V08) X(V09) X(V10) \
	X(V11) X(V12) X(V13) X(V14) X(V15) X(V16) X(V17) X(V18) X(V19) X(V20) X(V21) \
	X(V22) X(V23) X(Z01)
PART_LINES(LINES);

/* The high clocks in a span. Actions are in order from the first edge. */
typedef struct {
	uint64 start, first, step, length, origin;
	unsigned count;
	struct { uint64 at; unsigned action[CHANNELS]; } edge[6];
	std_bool base[CHANNELS], selected[CHANNELS], running, inverted;
} Span;

typedef struct {
	uint16 tb, phase, n, period, sp, c[2], sc[2], aq[2], extra[32], hr;
	uint8 cc, full, sf, force, sh, shot[2], sel, k, m, warn;
	std_bool sync, up, max, ei, fresh, delay, spill;
	uint8 tf;
	std_bool ti, cycle;
	std_bool first, started, released;
	Span span;
	unsigned oldest, count;
	uint64 reset_time, next, due;
	std_bool q[CHANNELS];
	P p;
	unsigned known;
	uint64 T;
	unsigned step;
	Span past[AM1808_PWM_HISTORY];
} F;

static uint64 distance(const Span *s, uint64 phase)
{
	return (phase + s->length - s->origin) % s->length;
}

static void action(Span *s, unsigned x, uint64 phase, unsigned code)
{
	if (!code) {
		return;
	}
	uint64 d = distance(s, phase);
	unsigned i = 0;
	while (i < s->count && s->edge[i].at < d) {
		i++;
	}
	if (i == s->count || s->edge[i].at != d) {
		memmove(s->edge + i + 1, s->edge + i, (s->count - i) * sizeof(s->edge[0]));
		memset(s->edge + i, 0, sizeof(s->edge[0]));
		s->edge[i].at = d;
		s->count++;
	}
	s->edge[i].action[x] = code;
}

static std_bool act(unsigned code, std_bool q)
{
	return code == 0U ? q : code == 3U ? !q : code == 2U;
}

static uint64 pass(const Span *s, unsigned x, uint64 clocks, std_bool *q)
{
	uint64 high = 0, last = 0;
	for (unsigned i = 0; i < s->count; i++) {
		uint64 at = s->edge[i].at * s->step;
		if (at >= clocks) {
			break;
		}
		high += *q ? at - last : 0;
		*q = act(s->edge[i].action[x], *q);
		last = at;
	}
	return high + (*q ? clocks - last : 0);
}

static uint64 high_to(const Span *s, unsigned x, uint64 end)
{
	if (!s->selected[x]) {
		return 0;
	}
	std_bool q = s->base[x];
	uint64 clocks = end - s->start, high = q ? clocks : 0;
	if (s->running && end > s->first) {
		uint64 period = s->length * s->step, left = end - s->first;
		high = q ? s->first - s->start : 0;
		if (left >= period) {
			high += pass(s, x, period, &q);
			left -= period;
			if (left >= period) {
				std_bool start = q;
				uint64 one = pass(s, x, period, &q);
				uint64 times = left / period;
				if (start == q) {
					high += times * one;
				} else {
					high += times / 2U * period + (times & 1U) * one;
					q = times & 1U ? q : start;
				}
				left %= period;
			}
		}
		high += pass(s, x, left, &q);
	}
	return s->inverted ? clocks - high : high;
}

static AthrillDevicePwmSample sample(const Span *s, unsigned x)
{
	if (!s->running || !s->selected[x]) {
		L(H03);
		return (AthrillDevicePwmSample){0};
	}
	L(H04);
	std_bool q = s->base[x];
	uint64 period = s->length * s->step;
	pass(s, x, period, &q);
	std_bool start = q;
	uint64 high = pass(s, x, period, &q);
	if (q != start) {
		high += pass(s, x, period, &q);
		period *= 2;
	}
	return (AthrillDevicePwmSample){TRUE, period, s->inverted ? period - high : high};
}

static const Span *past(const F *f, unsigned i)
{
	return &f->past[(f->oldest + i) % AM1808_PWM_HISTORY];
}

static uint64 high_time(const F *f, unsigned x, uint64 from, uint64 to)
{
	L(H06);
	uint64 oldest = f->count ? past(f, 0)->start : f->span.start;
	if (from < oldest || to < from || f->due < to) {
		return (uint64)-1;
	}
	uint64 high = 0;
	for (unsigned i = 0; i <= f->count && from < to; i++) {
		const Span *s = i == f->count ? &f->span : past(f, i);
		uint64 end = i < f->count ? (i + 1U < f->count ? past(f, i + 1U)->start : f->span.start) : to;
		if (end > from) {
			if (end > to) {
				end = to;
			}
			high += high_to(s, x, end) - high_to(s, x, from);
			from = end;
		}
	}
	return high;
}

static void hit(F *f, uint64 phase, unsigned cycles)
{
	Span *s = &f->span;
	uint64 d = distance(s, phase) + cycles * s->length;
	if (d <= (UINT64_MAX - f->next) / s->step) {
		uint64 time = f->next + d * s->step;
		if (time < f->due) {
			f->due = time;
		}
	}
}

static unsigned mode(const F *f) { return f->tb & 3U; }
static unsigned div_clock(const F *f)
{
	static const unsigned fast[] = {1, 2, 4, 6, 8, 10, 12, 14};
	return fast[(f->tb >> 7) & 7U] << ((f->tb >> 10) & 7U);
}

static unsigned field(unsigned v, unsigned x) { return (v >> (2U * x)) & 3U; }
static unsigned aq(const F *f, unsigned x, unsigned e) { return field(f->aq[x], e); }
static std_bool direct(const F *f, unsigned x) { return (f->cc & (0x10U << (2U * x))) != 0; }
static std_bool forced(const F *f, unsigned x) { return field(f->force, x) == 1U || field(f->force, x) == 2U; }
static std_bool loaded(unsigned j, std_bool z, std_bool p)
{
	return (z && (j == 0U || j == 2U)) || (p && (j == 1U || j == 2U));
}

static unsigned mark(const F *f, unsigned x)
{
	unsigned bits = 1U << x;
	if (!(f->known & B2)) {
		for (unsigned y = 0; y < 2; y++) {
			if (aq(f, y, CAU + 2U * x) || aq(f, y, CAD + 2U * x)) {
				bits |= 1U << y;
			}
		}
	}
	return bits;
}

static unsigned length(const F *f)
{
	return mode(f) == BOTH && f->period ? 2U * f->period : f->period + 1U;
}

static unsigned compare_phase(const F *f, unsigned x, std_bool down)
{
	unsigned v = f->c[x] > f->period ? f->period : f->c[x];
	if (mode(f) == DOWN) {
		return f->period - v;
	}
	return down && v ? 2U * f->period - v : v;
}

static int pick(const F *f)
{
	unsigned e = f->sel & 7U;
	if (e == 1U || e == 2U) {
		return (mode(f) == DOWN) == (e == 1U) ? f->period : 0;
	}
	if (e < 4U) {
		return -1;
	}
	unsigned x = (e - 4U) / 2U;
	std_bool down = e & 1U;
	if ((mode(f) == DOWN && !down) || (mode(f) == UP && down) ||
			(f->c[x] > f->period && (mode(f) == UP || !(f->known & B3)))) {
		return -1;
	}
	return (int)compare_phase(f, x, down);
}

/* A trip changes the drive, leaving the action qualifier underneath it. */
static std_bool tripped(const F *f) { return f->cycle || (f->tf & 4U); }
static unsigned drive(const F *f, unsigned x)
{
	return tripped(f) ? field(f->extra[TZCTL / 2], x) : 3U;
}
static void plan(F *f);
static void interrupt(F *f);

static void B(F *f, uint64 t, unsigned changed)
{
	Span old = f->span, *s = &f->span;
	if (t > old.start) {
		L(B01);
		if (f->count == AM1808_PWM_HISTORY) {
			f->oldest = (f->oldest + 1U) % AM1808_PWM_HISTORY;
			f->count--;
		}
		f->past[(f->oldest + f->count++) % AM1808_PWM_HISTORY] = old;
	}
	L(B02);
	*s = (Span){ .start = t, .step = f->p.clock * div_clock(f), .running = (f->p.route & 4U) && mode(f) != STOP };
	if (s->running && (!old.running || s->step != old.step)) {
		f->next = t + s->step;
	}
	s->first = f->next;
	L(B03);
	f->due = PART_NO_CLOCK;
	for (unsigned x = 0; x < CHANNELS; x++) {
		s->base[x] = f->q[x];
		s->selected[x] = (f->p.route & (1U << x)) != 0U;
	}
	plan(f);
	for (unsigned x = 0; x < CHANNELS; x++) {
		unsigned bit = 1U << x;
		if ((f->p.watch & bit) && (s->selected[x] != old.selected[x] ||
				(s->selected[x] && (s->running != old.running || (s->running && (changed & bit)))))) {
			L(B04);
			part_output('w', x + 1U);
			part_output('t', t);
			tell(sample(s, x));
		}
	}
	L(B05);
	part_output('k', 1);
}

static void load_due(F *f, unsigned j)
{
	if (loaded(j, TRUE, FALSE)) {
		hit(f, mode(f) == DOWN ? f->period : 0, 0);
	}
	if (loaded(j, FALSE, TRUE)) {
		hit(f, mode(f) == DOWN ? 0 : f->period, 0);
	}
}

/* A06. Install the actions in increasing priority, including both signs at turns. */
static void actions(const F *f, Span *s, unsigned x)
{
	unsigned p = f->period, dir = mode(f);
	if (forced(f, x)) {
		return;
	}
	if (dir == BOTH) {
		for (unsigned y = 0; y < 2; y++) {
			if (!f->c[y]) {
				L(A05); action(s, x, 0, aq(f, x, CAD + 2U * y));
			}
			if (f->c[y] >= p) {
				L(A04); action(s, x, p, aq(f, x, CAU + 2U * y));
			}
		}
	}
	action(s, x, 0, aq(f, x, dir == DOWN ? TOP : Z));
	if (dir == BOTH) {
		action(s, x, p, aq(f, x, TOP));
	}
	for (unsigned y = 0; y < 2; y++) {
		if (dir == UP && f->c[y] > p) {
			L(A02);
		}
		if (dir == DOWN && f->c[y] >= p) {
			L(A03);
		}
		if (dir != DOWN && f->c[y] <= p && (dir != BOTH || f->c[y] < p)) {
			action(s, x, compare_phase(f, y, FALSE), aq(f, x, CAU + 2U * y));
		}
		if (dir != UP && (dir != BOTH || f->c[y])) {
			action(s, x, compare_phase(f, y, TRUE), aq(f, x, CAD + 2U * y));
		}
	}
	if (dir != BOTH) {
		action(s, x, p, aq(f, x, dir == DOWN ? Z : TOP));
	}
}

static void plan(F *f)
{
	Span *s = &f->span;
	f->spill = FALSE;
	f->fresh = !f->n && !f->started;
	if (s->running && f->fresh) {
		f->first = TRUE;
	}
	for (unsigned x = 0; x < 2; x++) {
		if (drive(f, x) != 3U) {
			s->base[x] = drive(f, x) == 1U;
		}
	}
	if (!s->running) {
		return;
	}
	unsigned dir = mode(f);
	f->spill = f->n > f->period;
	s->length = f->spill ? 65536 : length(f);
	unsigned pos = dir == DOWN ? (unsigned)s->length - 1U - f->n :
		dir == BOTH && !f->up && f->n && !f->spill ? (unsigned)s->length - f->n : f->n;
	s->origin = f->fresh ? 0 : (pos + 1U) % s->length;
	if (f->spill) {
		/* X1. The code measures from n instead of the first edge, n + 1. */
		if (dir != DOWN && (f->known & X1)) {
			hit(f, 0, 0);
		} else {
			hit(f, dir == DOWN ? 0 : 65535, 0);
		}
	}
	if (f->sync || f->delay || f->shot[0] || f->shot[1]) {
		hit(f, s->origin, 0);
	}
	if (!(f->tb & 8U) && f->period != f->sp) {
		load_due(f, 0);
	}
	for (unsigned x = 0; x < 2; x++) {
		if (drive(f, x) == 3U) {
			actions(f, s, x);
		}
		if ((f->full & (1U << x)) && !direct(f, x)) {
			load_due(f, field(f->cc, x));
		}
	}
	if (!f->delay && f->force != f->sh) {
		load_due(f, f->sf >> 6);
	}
	if (f->cycle) {
		load_due(f, 0);
	}
	int a = pick(f);
	if (a >= 0 && f->k && (f->sel & 8U) && !f->ei) {
		hit(f, (unsigned)a, f->k > f->m ? f->k - f->m - 1U : 0U);
	}
}

static void pulse(const F *f, unsigned line)
{
	part_output('i', 2U * (f->p.irq + line) + 1U);
	part_output('i', 2U * (f->p.irq + line));
}

static void interrupt(F *f)
{
	if (f->k && f->m >= f->k && (f->sel & 8U) && !f->ei) {
		L(I01);
		f->m = 0;
		f->ei = TRUE;
		pulse(f, 0);
	}
}

static void trip(F *f)
{
	if ((f->tf & f->extra[TZEINT / 2]) && !f->ti) {
		L(J01);
		f->ti = TRUE;
		pulse(f, 1);
	}
}

static unsigned load(F *f, std_bool z, std_bool p)
{
	unsigned changed = 0;
	if (z && !(f->tb & 8U)) {
		L(L01);
		if (f->period != f->sp) {
			f->period = f->sp;
			if (mode(f) == DOWN && p) {
				f->n = f->period;
			}
			changed = 3;
		}
	}
	for (unsigned x = 0; x < 2; x++) {
		if (!direct(f, x) && loaded(field(f->cc, x), z, p)) {
			L(L02);
			f->full &= ~(1U << x);
			if (f->c[x] != f->sc[x]) {
				f->c[x] = f->sc[x];
				changed |= mark(f, x);
			}
		}
	}
	if (f->delay) {
		L(L03);
		f->force = f->sh;
		f->delay = FALSE;
		changed = 3;
	}
	if (loaded(f->sf >> 6, z, p)) {
		L(L04); f->delay = f->force != f->sh;
	}
	return changed;
}

static unsigned edge(F *f, std_bool deadline)
{
	const Span *s = &f->span;
	unsigned dir = mode(f);
	unsigned a = (unsigned)((s->origin + (f->next - s->first) / s->step) % s->length);
	/* Q02. The phase still describes the old span after a long count
	 * has come back below the top. */
	if (f->fresh) {
		L(D02);
		f->n = dir == DOWN ? f->period : 0;
		f->fresh = FALSE;
	} else if (dir == UP) {
		L(D03); f->n = (uint16)a;
	} else if (dir == DOWN) {
		L(D04); f->n = (uint16)(s->length - 1U - a);
	} else {
		L(D05); f->n = (uint16)(a && a >= f->period ? s->length - a : a);
	}
	f->first = FALSE;
	f->started = TRUE;
	L(D06);
	f->up = dir == UP || (dir == BOTH && (!a || a < f->period));
	if ((f->known & B1) ? s->length == 65536 && a == (dir == DOWN ? 0U : 65535U) : f->n == UINT16_MAX) {
		L(D07); f->max = TRUE;
	}
	L(D08);
	int event = pick(f);
	if (event >= 0 && (unsigned)event == a) {
		L(D09);
		if (f->k) {
			L(E01); f->m = f->m < f->k ? f->m + 1U : f->k;
		}
		L(E02); interrupt(f);
	}
	if (f->sync) {
		L(D10);
		f->sync = FALSE;
		f->n = f->phase;
		f->up = dir == UP || (dir == BOTH && (f->tb & 0x2000U));
		return 3;
	}
	std_bool z = !f->n, p = f->n == f->period;
	f->released = z && f->cycle;
	if (z) {
		L(D11); f->cycle = FALSE;
	}
	L(D12);
	unsigned changed = deadline ? load(f, z, p) : 0;
	Span replay = {0};
	if (changed) {
		replay.length = length(f);
		replay.origin = dir == DOWN ? (unsigned)(f->period - f->n) : f->n;
		for (unsigned x = 0; x < 2; x++) {
			actions(f, &replay, x);
		}
		s = &replay;
	}
	L(A01);
	uint64 d = changed ? 0 : distance(s, a);
	for (unsigned x = 0; x < 2; x++) {
		std_bool old = f->q[x];
		L(A06);
		for (unsigned i = 0; i < s->count; i++) {
			if (s->edge[i].at == d && s->edge[i].action[x]) {
				L(A07); f->q[x] = act(s->edge[i].action[x], old);
			}
		}
		if (f->shot[x]) {
			L(D13); f->q[x] = act(f->shot[x], old);
			f->shot[x] = 0;
			changed |= 1U << x;
		}
		if (forced(f, x)) {
			L(D14); f->q[x] = field(f->force, x) - 1U;
		}
	}
	L(V23);
	return changed;
}

static void advance(F *f, uint64 T)
{
	L(U03);
	if (!f->span.running) {
		L(D01);
		return;
	}
	while (f->next <= T) {
		/* A long count with no actions or events has only its last edge and CTRMAX to keep. */
		Span *s = &f->span;
		uint64 left = (T - f->next) / s->step;
		if (left > 8U && !f->spill && !s->count && !f->sel && !f->cycle && !f->sync && !f->delay &&
				!f->shot[0] && !f->shot[1]) {
			uint64 a = (s->origin + (f->next - s->first) / s->step) % s->length;
			uint64 mark = mode(f) == DOWN ? 0U : 65535U;
			if (((f->known & B1) ? s->length == 65536 : f->period == 65535) &&
					(mark + s->length - a) % s->length < left) {
				L(D07); f->max = TRUE;
			}
			f->next += left * s->step;
			f->fresh = FALSE;
		}
		uint64 t = f->next;
		unsigned changed = edge(f, t == f->due);
		f->next += f->span.step;
		if (t == f->due || f->released) {
			B(f, t, changed);
		}
	}
}

static void U(F *f, uint64 T)
{
	L(U02);
	while (f->due != PART_NO_CLOCK && f->due <= T) {
		advance(f, f->due);
	}
	advance(f, T);
}

static uint16 read_half(const F *f, unsigned r)
{
	switch (r) {
	case TBCTL: L(R01); return f->tb;
	case TBSTS: L(R01); return f->up | (f->max << 2);
	case TBPHS: L(R01); return f->phase;
	case TBCNT: L(R01); return f->n;
	case TBPRD: L(R02); return f->tb & 8U ? f->period : f->sp;
	case CMPCTL: L(R03); return f->cc | (f->full << 8);
	case CMPA: case CMPB: {
		L(R04);
		unsigned x = (r - CMPA) / 2U;
		return direct(f, x) ? f->c[x] : f->sc[x];
	}
	case AQCTLA: case AQCTLB: L(R05); return f->aq[(r - AQCTLA) / 2U];
	case AQSFRC: L(R05); return f->sf;
	case AQCSFRC: L(R06); return f->sh;
	case TZCTL: case TZEINT: L(R07); return f->extra[r / 2U];
	case TZFLG: L(R07); return f->known & B4 ? f->extra[r / 2U] : f->tf | f->ti;
	case ETSEL: L(R08); return f->sel;
	case ETPS: L(R08); return f->k | (f->m << 2);
	case ETFLG: L(R08); return f->ei;
	case TZCLR: case TZFRC: L(R09); return f->known & B4 ? f->extra[r / 2U] : 0;
	case ETCLR: case ETFRC: L(R09); return 0;
	case HRCNFG: L(R10); return f->hr;
	default: L(R10); return r < 64U ? f->extra[r / 2U] : 0;
	}
}

static uint32 read_word(const F *f, unsigned r)
{
	return read_half(f, r) | ((uint32)read_half(f, r + 2U) << 16);
}

static void warning(F *f, unsigned bit)
{
	if (!(f->warn & bit)) {
		L(V22);
		f->warn |= bit;
	}
}

static void extra(F *f, unsigned r, uint16 v)
{
	static const uint16 masks[32] = {
		[TBPHSHR / 2] = 0xff00, [CMPAHR / 2] = 0xff00, [DBCTL / 2] = 0x3f, [DBRED / 2] = 0x3ff,
		[DBFED / 2] = 0x3ff, [TZSEL / 2] = 0x101, [PCCTL / 2] = 0x7ff,
		[6] = 0xffff, [19] = 0xffff, [31] = 0xffff
	};
	L(V21);
	if (r == HRCNFG) {
		f->hr = f->known & B5 ? v : v & 15U;
		if (v & 3U) {
			warning(f, 1);
		}
	} else if (r < 64U) {
		f->extra[r / 2U] = f->known & B5 ? v : v & masks[r / 2U];
		if (r == DBCTL && (v & 3U)) {
			warning(f, 2);
		} else if (r == PCCTL && (v & 1U)) {
			warning(f, 4);
		} else if (r == TZSEL && v) {
			warning(f, 8);
		}
	}
}

static unsigned write_half(F *f, unsigned r, uint16 v)
{
	unsigned changed = 0;
	switch (r) {
	case TBCTL:
		L(V01);
		changed = (f->tb ^ v) & 0x1f83U ? 3 : 0;
		f->tb = v & 0xffbfU;
		if ((v & 0x74U) == 0x44U) {
			f->sync = TRUE;
		}
		break;
	case TBSTS:
		L(V02);
		if (v & 4U) {
			f->max = FALSE;
		}
		break;
	case TBPHS: L(V03); f->phase = v; break;
	case TBCNT:
		L(V04); f->n = v;
		f->started = f->span.running;
		f->first = FALSE;
		changed = 3;
		break;
	case TBPRD:
		L(V05);
		if (f->tb & 8U) {
			changed = f->period != v ? 3 : 0;
			f->period = v;
		} else {
			f->sp = v;
		}
		break;
	case CMPCTL: L(V06); f->cc = v & 0x5fU; break;
	case CMPA: case CMPB: {
		L(V07);
		unsigned x = (r - CMPA) / 2U;
		if (direct(f, x)) {
			changed = f->c[x] != v ? mark(f, x) : 0;
			f->c[x] = v;
		} else {
			f->sc[x] = v;
			f->full |= 1U << x;
		}
		break;
	}
	case AQCTLA: case AQCTLB: {
		L(V08);
		unsigned x = (r - AQCTLA) / 2U;
		uint16 value = v & 0xfffU;
		if (f->aq[x] != (f->known & B6 ? v : value)) {
			changed = 1U << x;
		}
		f->aq[x] = value;
		break;
	}
	case AQSFRC:
		L(V09); f->sf = v & 0xdbU;
		for (unsigned x = 0; x < 2; x++) {
			if (v & (4U << (3U * x))) {
				L(V10); f->shot[x] = (v >> (3U * x)) & 3U;
			}
		}
		break;
	case AQCSFRC:
		L(V11); f->sh = v & 15U;
		if ((f->sf >> 6) == 3U) {
			f->delay = f->force != f->sh;
		}
		break;
	case ETSEL: L(V12); f->sel = v & 15U; interrupt(f); break;
	case ETPS: L(V13); f->k = v & 3U; interrupt(f); break;
	case ETCLR:
		L(V14);
		if (v & 1U) {
			f->ei = FALSE;
		}
		interrupt(f);
		break;
	case ETFRC:
		L(V15);
		if ((v & 1U) && f->k) {
			f->ei = TRUE;
			if (f->sel & 8U) {
				pulse(f, 0);
			}
		}
		break;
	case TZCTL:
		L(V16); f->extra[r / 2U] = f->known & B5 ? v : v & 15U;
		break;
	case TZEINT:
		L(V17); f->extra[r / 2U] = f->known & B5 ? v : v & 6U;
		if (v) {
			warning(f, 8);
		}
		trip(f);
		break;
	case TZFRC:
		L(V18);
		if (v) {
			warning(f, 8);
		}
		if (f->known & B4) {
			f->extra[r / 2U] = v;
		} else {
			f->tf |= v & 6U;
			f->cycle |= (v & 2U) != 0;
			trip(f);
		}
		break;
	case TZCLR:
		L(V19);
		if (f->known & B4) {
			f->extra[r / 2U] = v;
		} else {
			f->tf &= ~v;
			if (v & 1U) {
				f->ti = FALSE;
			}
			trip(f);
		}
		break;
	case TZFLG:
		if (f->known & B4) {
			f->extra[r / 2U] = v;
		}
		/* fall through */
	case ETFLG: L(V20); break;
	default: extra(f, r, v); break;
	}
	return changed;
}

static void write_word(F *f, unsigned r, uint32 v, uint32 mask, uint64 T)
{
	unsigned changed = 0, a = drive(f, 0), b = drive(f, 1);
	if (mask & 0xffffU) {
		changed |= write_half(f, r, (uint16)v);
	}
	if (mask >> 16) {
		changed |= write_half(f, r + 2U, (uint16)(v >> 16));
	}
	L(V23);
	changed |= (a != drive(f, 0)) | ((b != drive(f, 1)) << 1);
	B(f, T, changed);
}

static void reset(F *f, uint64 T)
{
	L(Z01);
	uint8 warn = f->warn;
	P p = f->p;
	unsigned known = f->known, step = f->step;
	memset(f, 0, offsetof(F, past));
	f->p = p;
	f->known = known;
	f->step = step;
	f->T = f->span.start = f->reset_time = f->next = T;
	f->warn = warn;
	f->tb = 0x83;
	f->up = f->fresh = TRUE;
	part_output('i', 2U * p.irq);
	B(f, T, 0);
	part_output('i', 2U * (p.irq + 1U));
}

static uint64 formula(void *context, const PartEvent *e, uint64 T, unsigned known)
{
	F *f = context;
	f->known = known;
	f->T = T;
	f->step++;
	if (e->op == TICK) {
		L(U01);
		if (f->due <= T) {
			U(f, T);
		}
		return f->due == PART_NO_CLOCK ? PART_NO_CLOCK : f->due - T;
	}
	if (e->op == REGISTERS) {
		for (unsigned r = 0; r < 64U; r += 4) {
			part_output('r', formula(f, &(PartEvent){READ, r, 0}, T, known));
		}
		return 0;
	}
	if (e->op == FEATURES) {
		for (unsigned i = 0; i < PART_COUNT(features); i++) {
			formula(f, &features[i], T, known);
		}
		return 0;
	}
	if (e->op == PAIR) {
		L(H01);
		part_output('a', high_time(f, 0, e->a, e->b));
		part_output('b', high_time(f, 1, e->a, e->b));
		return 0;
	}
	if (e->op == SETUP) {
		PartEvent writes[7];
		unsigned count = setup(e, writes);
		for (unsigned i = 0; i < count; i++) {
			formula(f, &writes[i], T, known);
		}
		return 0;
	}
	if (e->op == RESET) {
		reset(f, T);
		return 0;
	}
	if (e->op == ROUTE) {
		L(U06);
		if (f->p.route != e->a) {
			U(f, T);
			f->p.route = (unsigned)e->a;
			B(f, T, 0);
		}
		return 0;
	}
	if (e->op <= NULL_READ) {
		L(U04);
		unsigned bytes = size(e->op), a = (unsigned)e->a;
		if (e->a >= LIMIT || e->op == NULL_READ || !bytes || bytes == 3U || (a & 3U) + bytes > 4U) {
			return (uint64)-1;
		}

		U(f, T);
		L(U05);
		unsigned r = a & ~3U, shift = 8U * (a & 3U);
		uint32 mask = (UINT32_MAX >> (32U - 8U * bytes)) << shift;
		uint32 word = read_word(f, r);
		if (!writing(e->op)) {
			return (word & mask) >> shift;
		}
		word = (word & ~mask) | (((uint32)e->b << shift) & mask);
		write_word(f, r, word, mask, T);
		return 0;
	}
	unsigned channel = (unsigned)e->a;
	L(H01);
	if (!channel || channel > CHANNELS || e->op >= NULL_SAMPLE) {
		return (uint64)-1;
	}
	unsigned x = channel - 1U;
	if (e->op == WATCH) {
		L(H02);
		U(f, T);
		f->p.watch &= ~(1U << x);
		f->p.watch |= (e->b != 0U) << x;
		return 0;
	}
	if (e->op == SAMPLE) {
		U(f, T);
		tell(sample(&f->span, x));
		return 0;
	}
	uint64 from = e->b >> 32, to = (uint32)e->b;
	if (e->op == HIGH) {
		L(H05);
		if (to > T) {
			return (uint64)-1;
		}
		U(f, T);
	}
	return high_time(f, x, from, to);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->p = parameters(config);
	reset(f, 0);
}

static uint64 due(const void *context) { return ((const F *)context)->due; }

static void conditions(const PartX *saved, const void *context, uint64 T)
{
#define V(name) part_value(saved, name)
	const F *f = context;
	uint64 start = V("start"), first = V("first"), next = V("next"), step = V("step");
	uint64 due = V("due"), period = V("period"), ticks = V("ticks");
	std_bool running = V("running") != 0;
	uint64 count = V("history_count"), previous = V("reset_time");
	PART_CHECK(start <= T && count <= AM1808_PWM_HISTORY && count == f->count, "past");
	for (unsigned i = 0; i < count && i < f->count; i++) {
		char name[32];
		snprintf(name, sizeof(name), "start[%u]", i + 1U);
		uint64 time = V(name);
		PART_CHECK(time >= previous && (!i || time > previous), "past");
		previous = time;
	}
	PART_CHECK(count ? start > previous : start == previous, "past");
	PART_CHECK(running == (V("running[1]") != 0) && step == V("step[1]") && V("count") <= 6, "time");
	if (running) {
		PART_CHECK(step && period && period <= UINT64_MAX / step && V("phase") < period, "time");
		PART_CHECK(first > start && first - start <= step, "time");
		PART_CHECK(step && next >= first && (next - first) % step == 0 && (next - first) / step == ticks, "time");
		PART_CHECK(next == first || (next >= step && next - step <= T), "time");
	}
	PART_CHECK(due == PART_NO_CLOCK || (running && due >= next && due >= T), "time");
	/* The spans have a period too. The active word of the register comes after them. */
	char word[32];
	snprintf(word, sizeof(word), "period[%u]", (unsigned)f->count + 1U);
	uint64 active = V(word), mode = V("reg[0]") & 3U;
	if (running) {
		PART_CHECK(period == (f->spill ? 65536U : mode == BOTH && active ? 2U * active : active + 1U), "C04");
	}
	PART_CHECK(!(V("reg[0]") & 0x40U), "C02");
	PART_CHECK(mode != BOTH || !active || V("reg[4]") || !running || (V("reg[1]") & 1U), "C02");
	uint64 limit = V("reg[26]") & 3U, events = V("reg[26]") >> 2;
	PART_CHECK(!limit || events < limit || (V("reg[27]") & 1U) || !(V("reg[25]") & 8U), "C03");
	PART_CHECK(V("one_shot[0]") <= 3U && V("one_shot[1]") <= 3U, "C03");
	PART_CHECK(!(V("reg[7]") & ~0x35fU) && !(V("reg[11]") & ~0xfffU) && !(V("reg[12]") & ~0xfffU) &&
		!(V("reg[13]") & ~0xdbU) && V("reg[14]") <= 15U && V("reg[25]") <= 15U && V("reg[26]") <= 15U &&
		V("reg[27]") <= 1U && V("warned") <= 15U && V("force") <= 15U, "range");
#undef V
}

static void span_x(const Span *s, PartX *to)
{
	part_x(to, "start", s->start);
	part_x(to, "first", s->first);
	part_x(to, "step", s->step);
	part_x(to, "period", s->length);
	part_x(to, "phase", s->origin);
	part_x(to, "count", s->count);
	for (unsigned i = 0; i < s->count; i++) {
		part_x(to, "edges.phase", s->edge[i].at);
		for (unsigned x = 0; x < 2; x++) {
			part_x(to, "edges.action", x < CHANNELS ? s->edge[i].action[x] : 0);
		}
	}
	for (unsigned x = 0; x < 2; x++) {
		part_x(to, "level", x < CHANNELS && s->base[x]);
		part_x(to, "selected", x < CHANNELS && s->selected[x]);
	}
	part_x(to, "running", s->running);
	part_x(to, "inverted", s->inverted);
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	const Span *s = &f->span;
	part_x(to, "gate", (f->p.route >> 2) & 1U);
	for (unsigned i = 0; i < 2; i++) {
		part_x(to, "selected", (f->p.route >> i) & 1U);
		part_x(to, "level", i < CHANNELS && f->q[i]);
		part_x_any(to, "before");	/* scratch at a deadline */
	}
	part_x(to, "running", s->running);
	part_x(to, "next", f->next);
	part_x(to, "step", s->step);
	part_x(to, "due", f->due);
	part_x(to, "ticks", s->running ? (f->next - s->first) / s->step : 0);
	part_x(to, "reset_time", f->reset_time);
	span_x(s, to);
	part_x(to, "history_count", f->count);
	for (unsigned i = 0; i < f->count; i++) {
		span_x(past(f, i), to);
	}
	for (unsigned r = 0; r < 64; r += 2) {
		uint16 v = read_half(f, r);
		if (r == TBPRD) {
			v = f->sp;
		} else if (r == CMPA || r == CMPB) {
			v = f->sc[(r - CMPA) / 2U];
		}
		part_x(to, "reg", v);
	}
	part_x(to, "high_resolution", f->hr);
	part_x(to, "period", f->period);
	part_x(to, "force", f->force);
	part_x(to, "warned", f->warn);
	for (unsigned i = 0; i < 2; i++) {
		part_x(to, "compare", f->c[i]);
		part_x(to, "one_shot", f->shot[i]);
	}
	part_x(to, "down", !f->up);
	part_x(to, "sync", f->sync);
	part_x(to, "first", f->first);
	part_x(to, "force_pending", f->delay);
	part_x(to, "started", f->started);
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned regs[] = {TBCTL, TBCTL, TBSTS, TBPHS, TBCNT, TBPRD, CMPCTL, CMPA, CMPB, AQCTLA, AQCTLB,
		AQSFRC, AQCSFRC, ETSEL, ETPS, ETFLG, ETCLR, ETFRC, TZCTL, TZEINT, TZFLG, TZCLR, TZFRC, HRCNFG, 0x3e,
		TBPHSHR, CMPAHR, DBCTL, DBRED, DBFED, TZSEL, PCCTL, 0x0c, 0x26};
	static const unsigned tb[] = {0, 1, 2, 3, 8, 9, 10, 0x4e, 0x8a, 0x2046, 0x1f8a};
	static const unsigned count[] = {0, 1, 2, 3, 4, 5, 7, 65530, 65535};
	static const unsigned aq[] = {0, 3, 0x12, 0x32, 0x102, 0x90, 0x802, 0x555, 0xaaa, 0x8012};
	static const unsigned force[] = {0, 5, 6, 0x38, 0xc0, 0x3e, 0x40, 0x80, 0xff};
	const F *f = context;
	unsigned kind = part_random(random, 100), channel = 1U + part_random(random, 2);
	if (!f->step) {
		unsigned dir = part_random(random, 3);
		unsigned p = 3U + part_random(random, 4);
		unsigned a = part_random(random, 7), b = part_random(random, 7);
		return (PartEvent){SETUP, 4U * p + dir + ((uint64)PART_PICK(random, aq) << 18), a | (b << 16)};
	}
	if (kind < 10U) {
		return (PartEvent){TICK, 0, 0};
	}
	if (kind < 15U) {
		return (PartEvent){ROUTE, part_random(random, 8), 0};
	}
	if (kind < 20U) {
		return (PartEvent){WATCH, channel, part_random(random, 2)};
	}
	if (kind < 25U) {
		return (PartEvent){SAMPLE, channel, 0};
	}
	if (kind < 35U) {
		uint64 from = part_random(random, 2) ? f->span.start : f->reset_time;
		return (PartEvent){kind < 30U ? HIGH : BOUNDARY, channel, from << 32 | (f->T + part_random(random, 3))};
	}
	if (kind < 37U) {
		return (PartEvent){RESET, 0, 0};
	}
	unsigned r = PART_PICK(random, regs);
	unsigned v = r == TBCTL ? PART_PICK(random, tb) : r == AQCTLA || r == AQCTLB ? PART_PICK(random, aq) :
		r == AQSFRC ? PART_PICK(random, force) : r == CMPCTL ? part_random(random, 128) :
		r == TBPHS || r == TBCNT || r == TBPRD || r == CMPA || r == CMPB ? PART_PICK(random, count) : part_random(random, 16);
	if (kind < 53U) {
		return (PartEvent){RH, r, 0};
	}
	if (kind < 60U) {
		return (PartEvent){WB, r + part_random(random, 2), v};
	}
	if (kind < 65U) {
		return (PartEvent){WRITE, r & ~3U, v | (part_random(random, 65536) << 16)};
	}
	return (PartEvent){WH, r, v};
}

/* The scripts. A pulse gives the two levels of its line. */
#define W(t, r, v) {t, {WH, r, v}, 0, "k1"}
#define R(t, r, v) {t, {RH, r, 0}, v, ""}
#define V(t, r, v, out) {t, {WH, r, v}, 0, out}
#define Q(t, r, v, out) {t, {RH, r, 0}, v, out}
#define TICK_(t, v, out) {t, {TICK, 0, 0}, v, out}
#define WATCH_(x) {0, {WATCH, x, 1}, 0, ""}
#define SAMPLE_(x, p, h) {0, {SAMPLE, x, 0}, 0, "e1 p" #p " h" #h}
#define RANGE(a, b) (((uint64)(a) << 32) | (b))
#define HIGH_(t, x, a, b, h) {t, {HIGH, x, RANGE(a, b)}, h, ""}
#define AT_(x, a, b, h) {0, {BOUNDARY, x, RANGE(a, b)}, h, ""}
#define ROUTE_(t, bits, out) {t, {ROUTE, bits, 0}, 0, out}
#define FAIL(op, a, b) {0, {op, a, b}, -1, ""}
#define OFF "e0 p0 h0"
#define W4(t, r, lo, hi) {t, {WRITE, r, (lo) | ((uint32)(hi) << 16)}, 0, "k1"}
#define R4(t, r, lo, hi) {t, {READ, r, 0}, (lo) | ((uint32)(hi) << 16), ""}
#define RUN_(dir, p, a, b) {0, {SETUP, (p) * 4U + (dir), (a) | ((uint32)(b) << 16)}, 0, "k1 k1 k1 k1 k1"}
#define TIMER(dir, p) {0, {SETUP, (p) * 4U + (dir), UINT64_MAX}, 0, "k1 k1"}
#define START RUN_(UP, 4, 2, 3)
#define PULSE "i127 i126"
#define TRIP "i129 i128"
#define RESET_ {0, {RESET, 0, 0}, 0, "i126 k1 i128"}
#define CALL(x, t, p, h) "w" #x " t" #t " e1 p" #p " h" #h
#define N(v) R(1, TBCNT, v)
#define PIN(x, t, h) AT_(x, t, (t)+1, h)
#define AB(t, a, b) {0, {PAIR, t, (t)+1}, 0, "a" #a " b" #b}
static const PartStep f01[] = {ROUTE_(0, 3, "k1"), RESET_, TICK_(3, -1, ""),
	{0, {REGISTERS, 0, 0}, 0, "r65667 r0 r0 r0 r0 r0 r0 r0 r0 r0 r0 r0 r0 r0 r0 r0"}, R(0, HRCNFG, 0)};
static const PartStep f02[] = {TIMER(UP, 4), N(0), N(1), N(2), N(3), N(4), N(0), RESET_, TIMER(DOWN, 4),
	N(4), N(3), N(2), N(1), N(0), N(4), RESET_, TIMER(BOTH, 4), N(0), R(0, TBSTS, 1), N(1), N(2),
	N(3), N(4), R(0, TBSTS, 0), N(3), N(2), N(1), N(0), R(0, TBSTS, 1)};
static const PartStep freeze[] = {TIMER(UP, 4), W(3, TBCTL, 11), R(6, TBCNT, 2)};
static const PartStep f03[] = {ROUTE_(0, 3, "k1"), W(0, TBCTL, 0x988), W(0, TBPRD, 4), ROUTE_(0, 7, "k1"),
	R(23, TBCNT, 0), N(0), R(24, TBCNT, 1), ROUTE_(2, 3, "k1"), ROUTE_(5, 7, "k1"), R(23, TBCNT, 1), N(2)};
static const PartStep divider[] = {W(0, TBCTL, 0x1f88), W(0, TBPRD, 4), R(5375, TBCNT, 0), N(0), R(5376, TBCNT, 1)};
#define SYNC_(v) TIMER(BOTH, 5), W(0, TBPHS, 3), W(0, TBCTL, v), R(0, TBCTL, (v) & ~0x40)
static const PartStep f04[] = {SYNC_(0x4e), Q(1, TBCNT, 3, "k1"), N(2), RESET_, SYNC_(0x204e),
	Q(1, TBCNT, 3, "k1"), N(4), RESET_, SYNC_(0x5e), N(0), N(1)};
static const PartStep f05[] = {TIMER(UP, 0xffff), W(0, TBCNT, 0xfffe), N(0xffff), R(0, TBSTS, 5), N(0),
	R(0, TBSTS, 5), W(0, TBSTS, 4), R(0, TBSTS, 1)};
static const PartStep f06[] = {RUN_(DOWN, 4, 1, 3), W(0, TBCTL, DOWN), W(0, CMPCTL, 1), W(0, TBPRD, 6),
	W(0, CMPA, 2), W(0, CMPA, 3), W(0, CMPB, 2), R(0, TBPRD, 6), R(0, CMPA, 3), R(0, CMPB, 2),
	R(0, CMPCTL, 0x301), Q(1, CMPCTL, 0x201, "k1"), N(3), N(2), N(1), Q(1, CMPCTL, 1, "k1"),
	N(6), R(3, TBCNT, 3), N(2)};
static const PartStep f07[] = {RUN_(UP, 4, 1, 3), W(0, CMPCTL, 0xb), W(0, CMPA, 1), W(0, CMPB, 3),
	R(0, CMPCTL, 0x30b), Q(1, CMPCTL, 0x10b, "k1"), W(1, CMPCTL, 0xa), R(2, CMPCTL, 0x10a),
	Q(1, CMPCTL, 0xa, "k1")};
#define PINS(dir, p, a, b, aa, ab) {0, {SETUP, (p) * 4U + (dir) + ((uint64)(aa) << 18) + ((uint64)(ab) << 30), \
	(a) | ((uint32)(b) << 16)}, 0, "k1 k1 k1 k1 k1 k1 k1"}
#define WAVE PINS(UP, 4, 2, 3, 0x102, 0x32)
static const PartStep f08[] = {WAVE, SAMPLE_(1, 5, 3), SAMPLE_(2, 5, 2), HIGH_(6, 1, 1, 6, 3),
	HIGH_(0, 2, 1, 6, 2), AB(1, 1, 1), AB(2, 1, 1), AB(3, 1, 0), AB(4, 0, 0), AB(5, 0, 0)};
static const PartStep f09[] = {PINS(UP, 4, 0, 0, 0x122, 0x32), N(0), AB(1, 0, 1)};
static const PartStep f09_1[] = {PINS(UP, 4, 4, 4, 0x12a, 0x3a), R(5, TBCNT, 4), AB(5, 1, 1)};
static const PartStep f09_2[] = {PINS(DOWN, 4, 0, 0, 0x442, 0x442), R(5, TBCNT, 0), AB(5, 1, 1)};
#define SLOPE(c, h) PINS(BOTH, 4, c, 4, 0x90, 0), SAMPLE_(1, 8, h)
static const PartStep f10[] = {SLOPE(0, 0)};
static const PartStep f10_1[] = {SLOPE(2, 4), R(3, TBCNT, 2), R(4, TBCNT, 2), R(9, TBCNT, 1),
	PIN(1, 9, 1), PIN(1, 10, 1), PIN(1, 11, 0), PIN(1, 12, 0), PIN(1, 13, 0), PIN(1, 14, 0),
	PIN(1, 15, 1), PIN(1, 16, 1)};
static const PartStep f10_2[] = {SLOPE(4, 8), W(0, AQCTLB, 0x600), R(5, TBCNT, 4), PIN(2, 5, 0)};
static const PartStep f10_3[] = {PINS(BOTH, 4, 0, 4, 0x80, 0), N(0), PIN(1, 1, 1)};
#define EVENT_(sel, k) W(0, ETSEL, sel), W(0, ETPS, k)
#define ABOVE(dir, sel) PINS(dir, 4, 7, 7, 0x20, 0x80), EVENT_(sel, 1)
static const PartStep f11[] = {ABOVE(UP, 12), R(5, ETFLG, 0), AB(5, 0, 0)};
static const PartStep f11_1[] = {ABOVE(DOWN, 13), R(1, ETFLG, 0),
	AB(1, 0, 1)};
static const PartStep f11_2[] = {ABOVE(BOTH, 12), R(5, ETFLG, 0), AB(5, 1, 1)};
static const PartStep f11_3[] = {ABOVE(BOTH, 13), R(5, ETFLG, 0)};
#define SHOTS TIMER(UP, 4), W(0, AQSFRC, 0x35), Q(1, AQSFRC, 0x11, "k1"), AB(1, 0, 1), W(0, AQSFRC, 0x3e), \
	Q(1, AQSFRC, 0x1a, "k1"), AB(2, 1, 0)
#define FORCE_(v) W(0, AQSFRC, v), W(0, AQCSFRC, 9), R(0, AQCSFRC, 9)
static const PartStep f12[] = {SHOTS, FORCE_(0xc0), TICK_(1, -1, "k1"), AB(3, 0, 1)};
static const PartStep f12_1[] = {SHOTS, FORCE_(0x40), TICK_(3, 1, "k1"), AB(5, 1, 0), TICK_(1, -1, "k1"), AB(6, 0, 1),
	W(0, AQCTLA, 2), W(0, AQCTLB, 1), R(5, TBCNT, 0), AB(11, 0, 1)};
static const PartStep f13[] = {TIMER(UP, 4), W(2, AQCSFRC, 9), TICK_(4, 1, "k1"), TICK_(1, -1, "k1"), AB(7, 0, 1)};
static const PartStep f13_1[] = {TIMER(UP, 4), W(2, AQSFRC, 0x80), W(0, AQCSFRC, 9), TICK_(3, 1, "k1"), TICK_(1, -1, "k1")};
static const PartStep f13_2[] = {PINS(UP, 4, 2, 3, 0x12, 0), W(0, AQSFRC, 0xc0), W(0, AQCSFRC, 0), HIGH_(6, 1, 1, 6, 2),
	W(0, AQCSFRC, 3), TICK_(1, -1, "k1"), HIGH_(4, 1, 6, 11, 2), W(0, AQSFRC, 7), W(0, AQSFRC, 4),
	N(1), PIN(1, 12, 1)};
/* Q03. The second write replaces the word, even though it now equals f. */
static const PartStep pending_force[] = {TIMER(UP, 4), W(0, AQSFRC, 0xc0), W(0, AQCSFRC, 9),
	W(0, AQSFRC, 0), W(0, AQCSFRC, 0), TICK_(1, -1, "k1"), AB(1, 0, 0)};
static const PartStep f14[] = {TIMER(UP, 4), EVENT_(9, 3), R(1, ETPS, 7), R(5, ETPS, 11), Q(5, ETPS, 3, PULSE " k1"),
	R(5, ETPS, 7), R(5, ETPS, 11), R(5, ETPS, 15), R(5, ETPS, 15), V(0, ETCLR, 1, PULSE " k1"),
	R4(0, ETPS, 3, 1)};
static const PartStep f15[] = {RUN_(BOTH, 4, 2, 3), EVENT_(5, 2), R(7, ETPS, 6), R(8, ETPS, 10),
	R(8, ETPS, 10), V(1, ETSEL, 13, PULSE " k1"), R(0, ETPS, 2)};
static const PartStep f16[] = {TIMER(UP, 4), W(0, ETFRC, 1), R(0, ETFLG, 0), EVENT_(9, 2),
	V(0, ETFRC, 1, PULSE " k1"), V(0, ETFRC, 1, PULSE " k1"), R4(0, ETPS, 2, 1),
	W(0, ETSEL, 1), W(0, ETCLR, 1), W(0, ETFRC, 1), R(0, ETFLG, 1), R(0, ETFRC, 0)};
static const PartStep f17[] = {TIMER(UP, 4), W4(0, TZCTL, 6, 6), V(0, TZFRC, 6, TRIP " k1"),
	R(0, TZFLG, 7), AB(0, 0, 1), V(0, TZCLR, 1, TRIP " k1"), Q(6, TZFLG, 7, "k1"), AB(6, 0, 1),
	W(0, TZCLR, 7), R4(0, TZFLG, 0, 0), R(0, TZFRC, 0)};
#define CBC_ PINS(UP, 4, 0, 0, 2, 2), W(0, TZCTL, 10), W(2, TZFRC, 2)
static const PartStep f18[] = {CBC_, W(1, TZCLR, 2), Q(3, TZFLG, 0, "k1"), {0, {PAIR, 2, 6}, 0, "a0 b0"},
	AB(6, 1, 1)};
static const PartStep f18_1[] = {CBC_, Q(4, TZFLG, 2, "k1"), AB(6, 1, 1)};
static const PartStep f19[] = {PINS(UP, 4, 0, 0, 2, 2), W(0, TZCTL, 12), W(1, TZFRC, 4), W(0, TZFLG, 7),
	R(0, TZFLG, 4), V(0, TZEINT, 4, TRIP " k1"), R(0, TZFLG, 5), AB(1, 0, 1), ROUTE_(1, 5, "k1"),
	AB(2, 0, 0), ROUTE_(1, 7, "k1"), AB(3, 0, 1)};
static const PartStep f20[] = {START, W(2, TBCTL, 11), W(0, TBCNT, 3), W(0, CMPA, 1), W(0, CMPB, 4),
	R(0, TBCNT, 3), R(8, TBCNT, 3), R(0, CMPA, 1), R(0, CMPB, 4)};
static const PartStep f21[] = {PINS(UP, 4, 2, 2, 0x120, 0x30), EVENT_(12, 1), Q(3, TBCNT, 2, PULSE " k1"),
	AB(3, 0, 1), R(0, ETFLG, 1)};
static const PartStep f22[] = {PINS(UP, 5, 2, 3, 0x12, 0x102), W(2, TBCTL, UP), W(0, CMPCTL, 0),
	W(0, TBPRD, 7), W(0, CMPA, 4), W(0, CMPB, 1), R(0, CMPCTL, 0x300), N(2), AB(3, 0, 1), N(3), AB(4, 0, 0),
	R(2, TBCNT, 5), Q(1, CMPCTL, 0, "k1"), N(1), AB(8, 1, 0), R(3, TBCNT, 4), AB(11, 0, 0), R(3, TBCNT, 7)};
#define EXTRA(r, v) W(0, r, v), R(0, r, v)
#define WARN_ {0, {FEATURES, 0, 0}, 0, "k1 k1 k1 k1"}
static const PartStep f23[] = {EXTRA(TBPHSHR, 0x2300), EXTRA(CMPAHR, 0x4500), W4(0, DBRED, 0x123, 0x321),
	R4(0, DBRED, 0x123, 0x321), WARN_, R(0, HRCNFG, 3), R(0, DBCTL, 3), R(0, PCCTL, 1), R(0, TZSEL, 1), WARN_, RESET_, WARN_, {0, {WRITE, CMPAHR, 0x00031200}, 0, "k1"},
	R4(0, CMPAHR, 0x1200, 3), R(0, CMPCTL, 0x100), {0, {WB, CMPAHR+1, 0xab}, 0, "k1"},
	R(0, CMPAHR, 0xab00), R(0, CMPCTL, 0x100)};
static const PartStep f24[] = {FAIL(BAD_SIZE, 0, 0), FAIL(RH, 3, 0), FAIL(WH, 3, 0), FAIL(READ, LIMIT, 0),
	FAIL(NULL_READ, 0, 0), FAIL(NULL_SAMPLE, 1, 0), FAIL(NULL_HIGH, 1, 0), FAIL(NULL_BOUNDARY, 1, 0),
	FAIL(SAMPLE, 0, 0), FAIL(WATCH, 3, 1), FAIL(HIGH, 3, 0), FAIL(BOUNDARY, 0, 0), FAIL(HIGH, 1, RANGE(1, 0)),
	FAIL(HIGH, 1, RANGE(0, 1)), WATCH_(1), {0, {WATCH, 1, 0}, 0, ""}, {0, {WRITE, TBCTL, 0x00040008}, 0, "k1"},
	R4(0, TBCTL, 8, 1)};
static const PartStep f25[] = {W(0, TBCTL, 11), W(0, TBPRD, 4), W(0, AQCTLA, 3), WATCH_(1), WATCH_(2),
	V(0, TBCTL, 8, CALL(1, 0, 10, 5) " " CALL(2, 0, 5, 0) " k1"), R(6, TBCNT, 0), HIGH_(4, 1, 0, 10, 5),
	ROUTE_(1, 6, "w1 t11 " OFF " k1"), HIGH_(0, 1, 1, 11, 5)};
static const PartStep f26[] = {PINS(UP, 4, 2, 3, 0x12, 0), WATCH_(1), W(2, CMPCTL, 0), W(0, CMPA, 3),
	AT_(1, 0, 6, 2), AT_(1, 0, 7, -1), TICK_(6, -1, CALL(1, 6, 5, 3) " k1"), R(0, TBCNT, 2),
	HIGH_(0, 1, 0, 8, 4)};
static const PartStep f27[] = {TIMER(BOTH, 32768), R(65536, TBCNT, 1), R(0, TBSTS, 0),
	RESET_, TIMER(BOTH, 65535), R(65536, TBCNT, 65535), R(0, TBSTS, 4)};
static const PartStep f28[] = {WAVE, WATCH_(2), V(1, CMPA, 3, CALL(2, 1, 5, 3) " k1"), SAMPLE_(2, 5, 3)};
/* Saving every prefix of the full ring is quadratic in the number of
 * saved fields per prefix. Keep the full script available for a long run. */
#ifdef FULL_HISTORY
#define PHASE(i) W(1, TBPHS, i)
#define PHASES2(i) PHASE(i), PHASE((i) + 1)
#define PHASES4(i) PHASES2(i), PHASES2((i) + 2)
#define PHASES16(i) PHASES4(i), PHASES4((i) + 4), PHASES4((i) + 8), PHASES4((i) + 12)
#define PHASES64(i) PHASES16(i), PHASES16((i) + 16), PHASES16((i) + 32), PHASES16((i) + 48)
#define PHASES256(i) PHASES64(i), PHASES64((i) + 64), PHASES64((i) + 128), PHASES64((i) + 192)
#define PHASES1024(i) PHASES256(i), PHASES256((i) + 256), PHASES256((i) + 512), PHASES256((i) + 768)
static const PartStep f29[] = {PHASES1024(1), PHASES1024(1025), PHASES1024(2049), PHASES1024(3073),
	PHASE(4097), AT_(1, 0, 1, -1), AT_(1, 1, 4097, 0), AT_(1, 4097, 4097, 0),
	PHASE(4098), AT_(1, 1, 2, -1), AT_(1, 2, 4098, 0)};
#else
static const PartStep f29[] = {W(1, TBPHS, 1), W(1, TBPHS, 2), W(1, TBPHS, 3), AT_(1, 0, 1, 0),
	AT_(1, 1, 3, 0), AT_(1, 3, 3, 0)};
#endif
#define PENDING TIMER(UP, 4), EVENT_(1, 3), R(6, ETPS, 11), W(0, ETPS, 0), R(0, ETPS, 8), W(0, ETSEL, 9)
static const PartStep f30[] = {PENDING, V(0, ETPS, 2, PULSE " k1"), R(0, ETPS, 2), RESET_, PENDING,
	V(0, ETPS, 1, PULSE " k1"), R(0, ETPS, 1)};
#define LOAD_ START, W(0, AQCTLA, 0x12), W(2, CMPCTL, 0), W(0, CMPA, 0), EVENT_(9, 1)
static const PartStep f31[] = {LOAD_, Q(4, CMPCTL, 0, PULSE " k1"), PIN(1, 6, 0), RESET_, LOAD_,
	W(3, TBPHS, 3), W(0, TBCTL, 0x4c), Q(1, TBCNT, 3, PULSE " k1"), R(0, CMPCTL, 0x100), PIN(1, 6, 0)};
static const PartStep f32[] = {W4(0, TZCTL, 1, 6), W4(0, TZFLG, 7, 1),
	V(0, TZFRC, 6, TRIP " k1"), W(0, TZSEL, 1), R4(0, TZCTL, 1, 6), R4(0, TZFLG, 7, 0), R(0, TZFRC, 0), R(0, TZSEL, 1), W(0, DBRED, 0xffff), W(0, HRCNFG, 0xffff),
	R(0, DBRED, 0x3ff), R(0, HRCNFG, 15)};
static const PartStep f33[] = {EXTRA(0xc, 0x1234), EXTRA(0x26, 0x1234), EXTRA(0x3e, 0x1234), WAVE,
	WATCH_(1), W(0, AQCTLA, 0x8102), R(0, AQCTLA, 0x102)};
static const PartStep f34[] = {RUN_(BOTH, 4, 0, 2), EVENT_(13, 1), Q(1, ETFLG, 1, PULSE " k1"),
	RESET_, RUN_(BOTH, 4, 4, 2), EVENT_(12, 1), Q(5, ETFLG, 1, PULSE " k1")};
static const PartStep select_both[] = {WAVE, ROUTE_(2, 4, "k1"), ROUTE_(0, 7, "k1"), AB(2, 1, 1), N(2),
	AB(3, 1, 0), N(3), AB(4, 0, 0)};
static const PartStep restart[] = {WAVE, W(2, TBCNT, 0), W(0, TBCTL, 11), W(0, TBCTL, 8), N(1),
	W(0, TBCTL, 11), W(0, TBCNT, 0), W(0, TBCTL, 8), N(0)};
static const PartStep spill[] = {TIMER(BOTH, 4), W(0, TBCNT, 65530), R(2, TBCNT, 4), R(0, TBSTS, 0),
	SAMPLE_(1, 65536, 0), N(3), N(2), Q(1, TBCNT, 1, "k1"), N(0)};
static const PartStep cbc[] = {TIMER(UP, 4), W(0, TZEINT, 2), V(1, TZFRC, 2, TRIP " k1"), W(1, TZCLR, 2),
	R(0, TZFLG, 1), Q(4, TZFLG, 1, "k1"), W(0, TZCLR, 1), R(0, TZFLG, 0)};
static const PartStep slow[] = {PINS(UP, 4, 0, 3, 0, 2), W(4, AQCTLB, 0x10), R(6, TBCNT, 2),
	HIGH_(0, 2, 4, 10, 6)};

#ifdef FULL_HISTORY
#define HISTORY_TEST "F29"
#else
#define HISTORY_TEST "F29, short history"
#endif
static const PartScript scripts[] = {
	PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", 0, f03),
	PART_SCRIPT("F04", 0, f04), PART_SCRIPT("F05", 0, f05), PART_SCRIPT("F06", 0, f06),
	PART_SCRIPT("F07", 0, f07), PART_SCRIPT("F08", 0, f08), PART_SCRIPT("F09", 0, f09),
	PART_SCRIPT("F09, 2", 0, f09_1),
	PART_SCRIPT("F09, 3", 0, f09_2),
	PART_SCRIPT("F10", 0, f10),
	PART_SCRIPT("F10, 2", 0, f10_1),
	PART_SCRIPT("F10, 3", 0, f10_2),
	PART_SCRIPT("F10, 4", 0, f10_3), PART_SCRIPT("F11", 0, f11),
	PART_SCRIPT("F11, 2", 0, f11_1),
	PART_SCRIPT("F11, 3", 0, f11_2),
	PART_SCRIPT("F11, 4", 0, f11_3), PART_SCRIPT("F12", 0, f12),
	PART_SCRIPT("F12, 2", 0, f12_1),
	PART_SCRIPT("F13", 0, f13),
	PART_SCRIPT("F13, 2", 0, f13_1),
	PART_SCRIPT("F13, 3", 0, f13_2), PART_SCRIPT("F14", 0, f14), PART_SCRIPT("F15", 0, f15),
	PART_SCRIPT("F16", 0, f16), PART_SCRIPT("F17", 0, f17), PART_SCRIPT("F18", 0, f18),
	PART_SCRIPT("F18, 2", 0, f18_1),
	PART_SCRIPT("F19", 0, f19), PART_SCRIPT("F20", 0, f20), PART_SCRIPT("F21", 0, f21),
	PART_SCRIPT("F22", 0, f22), PART_SCRIPT("F23", 0, f23), PART_SCRIPT("F24", 0, f24),
	PART_SCRIPT("F25", 0, f25), PART_SCRIPT("F26", 0, f26), PART_SCRIPT("F27", 0, f27),
	PART_SCRIPT("F28", 0, f28), PART_SCRIPT(HISTORY_TEST, 0, f29), PART_SCRIPT("F30", 0, f30),
	PART_SCRIPT("F31", 0, f31), PART_SCRIPT("F32", 0, f32), PART_SCRIPT("F33", 0, f33),
	PART_SCRIPT("F34", 0, f34),
	PART_SCRIPT("F02, freeze", 0, freeze), PART_SCRIPT("F03, divider", 2, divider),
	PART_SCRIPT("Q03, pending force", 0, pending_force), PART_SCRIPT("S11", 0, select_both), PART_SCRIPT("S14", 0, restart), PART_SCRIPT("S15", 0, spill),
	PART_SCRIPT("S19", 0, cbc), PART_SCRIPT("S20", 2, slow)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01, f->span.step == 24 && f->next == T + 1 && f->fresh)
AT(s02_up, mode(f) == BOTH && f->n == 2 && f->up && f->period == 4)
AT(s02_down, mode(f) == BOTH && f->n == 2 && !f->up && f->period == 4)
AT(s03_before, mode(f) == DOWN && f->full == 3 && f->sp == 6)
AT(s03_between, mode(f) == DOWN && f->full == 2 && f->sp == 6)
AT(s04, f->full == 3 && f->cc == 11 && f->c[0] == f->sc[0] && f->c[1] == f->sc[1])
AT(s05_write, f->sh == 9 && f->sf == 0x40 && !f->delay && !f->force)
AT(s05_delay, f->sh == 9 && f->sf == 0x40 && f->delay)
AT(s05_force, f->force == 9 && f->sf == 0x40)
AT(s06_two, f->m == 2 && f->k == 3 && !f->ei)
AT(s06_full, f->m == 3 && f->ei)
AT(s07, f->m == 2 && f->k == 2 && !(f->sel & 8U))
AT(s08_before, f->extra[TZFRC / 2] == 2 && f->n == 2)
AT(s08_after, f->extra[TZFRC / 2] == 2 && !f->n && f->started)
AT(s09, f->extra[TZFRC / 2] == 6 && f->extra[TZEINT / 2] == 6 && !f->extra[TZCLR / 2])
AT(s10, f->sync && f->phase == 3 && f->fresh)
AT(s11_off, f->p.route == 4 && f->q[0] && f->q[1])
AT(s11_on, last->op == ROUTE && f->p.route == 7 && f->q[0] && f->q[1])
AT(s12, f->max && f->n == 0 && f->period == UINT16_MAX)
AT(s13, f->shot[0] == 2 && f->shot[1] == 3 && !f->q[0] && f->q[1])
AT(s14_run, last->op == WH && last->a == TBCTL && f->span.running && !f->n && f->started)
AT(s14_stop, last->op == WH && last->a == TBCNT && !f->span.running && !f->n && !f->started)
AT(s15, f->spill && f->n == 4 && !f->up && f->next == T + 1)
AT(s16, f->aq[0] == 3 && f->n == 0 && f->next == f->span.first + 6)
#ifdef FULL_HISTORY
AT(s17, f->count == AM1808_PWM_HISTORY && past(f, 0)->start == 1)
#else
AT(s17, !f->span.running && f->count == 3 && f->phase == 3)
#endif
AT(s18_before, f->warn == 15 && f->hr == 3)
AT(s18_after, last->op == RESET && f->warn == 15)
AT(s19, f->extra[TZFRC / 2] == 2 && f->extra[TZCLR / 2] == 2 && f->extra[TZEINT / 2] == 2)
AT(s20, f->span.step == 3 && f->span.base[1] && f->n == 2 && f->next == f->span.first + 6)

static const PartMoment moments[] = {
	{"S01", s01},
	{"S02, up", s02_up},
	{"S02, down", s02_down},
	{"S03, before", s03_before},
	{"S03, between", s03_between},
	{"S04", s04},
	{"S05, write", s05_write},
	{"S05, delay", s05_delay},
	{"S05, force", s05_force},
	{"S06, two", s06_two},
	{"S06, full", s06_full},
	{"S07", s07},
	{"S08, before", s08_before},
	{"S08, after", s08_after},
	{"S09", s09},
	{"S10", s10},
	{"S11, off", s11_off},
	{"S11, on", s11_on},
	{"S12", s12},
	{"S13", s13},
	{"S14, running", s14_run},
	{"S14, stopped", s14_stop},
	{"S15", s15},
	{"S16", s16},
#ifdef FULL_HISTORY
	{"S17, eviction", s17},
#else
	{"S17, retained spans", s17},
#endif
	{"S18, before", s18_before},
	{"S18, after", s18_after},
	{"S19", s19},
	{"S20", s20},
};

static const PartKnown known[] = {
	{"B1", "not opened yet"},
	{"B2", "not opened yet"},
	{"B3", "not opened yet"},
	{"B4", "not opened yet"},
	{"B5", "not opened yet"},
	{"B6", "not opened yet"},
	{"X1", "not opened yet"},
};

static const PartNeedless needless[] = {
	{"limit one_shot", "am1808_pwm_action treats unknown actions as low"},
	{"limit edges.action", "am1808_pwm_action treats unknown actions as low"},
	{"refuse invalid PWM history order", "the backwards walk can use the empty zeroed slots before the oldest span"},
	{"refuse invalid PWM history start", "the oldest start bounds the walk and unused slots start at zero"}
};

#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(always, f != NULL)
WHEN(running, f->span.running)
WHEN(stopped, !f->span.running)
WHEN(later, f->span.running && f->span.start > 0)
WHEN(history, f->count > 0)
WHEN(due_now, f->due != PART_NO_CLOCK)
WHEN(divided, f->span.running && f->span.step > 1U)
WHEN(both, mode(f) == BOTH && f->period && !f->n)
WHEN(no_enable, f->k && f->m >= f->k && !f->ei)
WHEN(spilled, f->spill)
WHEN(normal, f->span.running && !f->spill && f->span.length != 65536)

static const PartBad bad[] = {
	{"past", "history_count", 4097, always},
	{"past", "start", 0, history},
	{"past", "reset_time", UINT64_MAX, always},
	{"time", "running", 0, running},
	{"time", "step", 0, running},
	{"time", "period", 0, running},
	{"time", "period", UINT64_MAX, divided},
	{"time", "due", 0, stopped},
	{"time", "due", 0, running},
	{"time", "first", 0, later},
	{"time", "next", 0, due_now},
	{"time", "next", UINT64_MAX, due_now},
	{"time", "ticks", UINT64_MAX, running},
	{"time", "phase", UINT64_MAX, running},
	{"time", "count", 7, always},
	{"C02", "reg[0]", 0x40, always},
	{"C02", "reg[1]", 0, both},
	{"C03", "reg[25]", 9, no_enable},
	{"C03", "one_shot[0]", 4, always},
	{"C04", "period", 65536, normal},
	{"C04", "period", 8, spilled},
	{"range", "reg[7]", 0x80, always},
	{"range", "reg[11]", 0x1000, always},
	{"range", "reg[13]", 4, always},
	{"range", "reg[14]", 16, always},
	{"range", "reg[26]", 16, always},
	{"range", "reg[27]", 2, always},
	{"range", "warned", 16, always},
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 1, 1, 2, 3, 5, 7};
	static const char *const each[] = {"reg", "compare", "one_shot", NULL};
	static const char *const checks[] = {
		/* The active period shares its name with the waveform lengths. */
		"gate", "selected", "before", "running", "step", "ticks", "due", "period", "phase", "count",
		"edges.phase", "edges.action", "inverted", "reset_time", "reg[28]", "reg[29]", "warned", "down", NULL
	};
	static const PartCheck check = {
		.name = "am1808-ehrpwm", .configs = 8, .open = open_world, .close = close_world, .instance = instance,
		.model = apply, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .needless = needless,
		.needless_count = PART_COUNT(needless), .checks = checks, .runs = 4, .steps = 16
	};
	PartCheck with_state = check;
	with_state.state = model->state;
	return part_check_main(&with_state, argc, argv);
}
