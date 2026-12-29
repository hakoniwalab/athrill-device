/* am1808-ecap.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "am1808_pwm.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, RB, WB, RH, WH, BAD_SIZE, BAD_WRITE, NULL_READ, ROUTE, WATCH, SAMPLE, HIGH, BOUNDARY,
	NULL_SAMPLE, NULL_HIGH, NULL_BOUNDARY, RESET };
enum { CHANNELS = 1, LIMIT = 0x1000, MODULES = 3 };
enum { B1 = 1, B2 = 2, B3 = 4 };
enum { TSCTR = 0, CTRPHS = 4, CAP1 = 8, CAP2 = 12, CAP3 = 16, CAP4 = 20,
	ECCTL1 = 0x28, ECCTL2 = 0x2a, ECEINT = 0x2c, ECFLG = 0x2e, ECCLR = 0x30, ECFRC = 0x32, REVID = 0x5c };
enum { RUN = 0x10, SYNC = 0x20, SW = 0x100, APWM = 0x200, POL = 0x400, O = 0x20, P_MATCH = 0x40, C = 0x80 };

/* P */
typedef struct {
	uint64 base;
	uint32 clock, irq, mux[CHANNELS][3];
	unsigned route, watch, source;
} P;

static P parameters(unsigned config)
{
	static const uint32 clocks[] = {1, 3, 2, 5};
	unsigned i = (config + 1U) % MODULES;
	P p = { .base = 0x01f06000U + i * 0x1000U, .clock = clocks[config / MODULES % PART_COUNT(clocks)],
		.irq = 69U + i, .route = 1, .source = config / MODULES % 3U };
	p.mux[0][0] = i == 0U ? 2U : 1U;
	p.mux[0][1] = i == 2U ? 0U : 7U;
	p.mux[0][2] = i == 0U ? 2U : 4U;
	return p;
}

/* The model and its neighbours */
typedef struct {
	P p;
	uint64 clock;
	AthrillDeviceNode node;
	Am1808Pwm *pwm;
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_am1808_ecap_model;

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
	w->node = (AthrillDeviceNode){ .path = "/ecap", .ops = &node, .context = w };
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

static uint64 apply(void *world, const PartEvent *e, uint64 T)
{
	World *w = world;
	w->clock = T;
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
	X(H01) X(H02) X(H03) X(H04) X(H05) X(H06) X(I01) X(D01) X(D02) X(D03) X(D04) \
	X(D05) X(D06) X(D07) X(D08) X(D09) X(R01) X(R02) X(R03) X(R04) X(V01) X(V02) \
	X(V03) X(V04) X(V05) X(V06) X(V07) X(V08) X(V09) X(V10) X(V11) X(V12) X(V13) \
	X(V14) X(V15) X(V16) X(V17) X(Z01)
PART_LINES(LINES);

/* The high clocks in a span. Actions are in order from the first edge. */
typedef struct {
	uint64 start, first, step, length, origin;
	unsigned count;
	struct { uint64 at; unsigned action[CHANNELS]; } edge[2];
	std_bool base[CHANNELS], selected[CHANNELS], running, inverted;
} Span;

typedef struct {
	uint32 n, phase, period, compare, sp, sc;
	uint16 ctl1, ctl2;
	uint8 en, flags;
	std_bool cleared, irq, wrap, warn;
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
	*s = (Span){ .start = t, .step = f->p.clock, .running = (f->ctl2 & RUN) != 0 };
	if (s->running && (!old.running || s->step != old.step)) {
		f->next = t + s->step;
	}
	s->first = f->next;
	L(B03);
	f->due = PART_NO_CLOCK;
	for (unsigned x = 0; x < CHANNELS; x++) {
		s->base[x] = f->q[x];
		s->selected[x] = (f->p.route & (1U << x)) != 0U && (f->ctl2 & APWM);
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

#define FULL (1ULL << 32)
#define PWM(f) ((f)->ctl2 & APWM)

static void plan(F *f)
{
	Span *s = &f->span;
	s->inverted = (f->ctl2 & POL) != 0;
	if (!s->running) {
		return;
	}
	s->length = PWM(f) && (f->wrap || f->n <= f->period) ? (uint64)f->period + 1U : FULL;
	s->origin = f->wrap ? 0 : ((uint64)f->n + 1U) % s->length;
	unsigned enabled = f->irq ? 0 : f->en;
	if (PWM(f)) {
		action(s, 0, 0, f->compare ? 2 : 1);
		if (f->compare && f->compare <= f->period) {
			action(s, 0, f->compare, 1);
		}
		if (f->n > f->period && !f->wrap) {
			hit(f, 0, 0);
		}
		if (f->period != f->sp || f->compare != f->sc || (enabled & P_MATCH)) {
			hit(f, f->period, 0);
		}
		if ((enabled & C) && f->compare <= f->period) {
			hit(f, f->compare, 0);
		}
	}
	if (s->length == FULL && (enabled & O)) {
		hit(f, 0, 0);
	}
}

static void interrupt(F *f)
{
	f->cleared = FALSE;
	if (!f->irq && (f->flags & f->en)) {
		L(I01);
		f->irq = TRUE;
		part_output('i', 2U * f->p.irq + 1U);
		part_output('i', 2U * f->p.irq);
	}
}

static unsigned edge(F *f, std_bool deadline)
{
	L(D02);
	uint32 old = f->n;
	std_bool last = PWM(f) && (f->wrap || old == f->period);
	L(D03);
	f->n = last ? 0 : old + 1U;
	f->wrap = FALSE;
	unsigned flags = 0;
	/* Q02. The long span also covers a count above CAP1. */
	if (f->span.length == FULL && !f->n) {
		L(D04); flags |= O;
	}
	if (PWM(f) && !f->n) {
		L(D05); f->q[0] = f->compare != 0;
	}
	if (PWM(f) && f->n == f->compare && f->compare <= f->period) {
		L(D06); f->q[0] = FALSE;
		flags |= C;
	}
	if (PWM(f) && f->n == f->period) {
		L(D07); flags |= P_MATCH;
		f->wrap = deadline;
	}
	if (flags) {
		L(D08);
		f->flags |= flags;
		interrupt(f);
	}
	if (flags & P_MATCH) {
		L(D09);
		unsigned changed = f->period != f->sp || f->compare != f->sc;
		f->period = f->sp;
		f->compare = f->sc;
		return changed;
	}
	return 0;
}

static void advance(F *f, uint64 T)
{
	L(U03);
	if (!f->span.running) {
		L(D01);
		return;
	}
	/* Skip whole cycles, then go straight to the last edge before a hit. */
	while (f->next <= T) {
		Span *s = &f->span;
		uint64 left = (T - f->next) / s->step + 1U;
		uint64 phase = (s->origin + (f->next - s->first) / s->step) % s->length;
		uint64 skip = (s->length - phase) % s->length;
		if (PWM(f)) {
			uint64 top = (f->period + s->length - phase) % s->length;
			uint64 compare = ((uint64)f->compare + s->length - phase) % s->length;
			if (top < skip) {
				skip = top;
			}
			if (f->compare <= f->period && compare < skip) {
				skip = compare;
			}
		}
		if (skip && left > 1U) {
			if (skip >= left) {
				skip = left - 1U;
			}
			f->n = (uint32)(phase + skip - 1U);
			f->wrap = FALSE;
			f->next += skip * s->step;
		}
		uint64 t = f->next;
		unsigned changed = edge(f, t == f->due);
		f->next += f->span.step;
		if (t == f->due) {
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

static uint32 read_word(const F *f, unsigned r)
{
	switch (r) {
	case TSCTR: L(R01); return f->n;
	case CTRPHS: L(R01); return f->phase;
	case CAP1: L(R01); return f->period;
	case CAP2: L(R01); return f->compare;
	case CAP3: L(R01); return f->sp;
	case CAP4: L(R01); return f->sc;
	case ECCTL1: L(R02); return f->ctl1 | ((uint32)f->ctl2 << 16);
	case ECEINT: L(R02); return f->en | ((uint32)(f->flags | f->irq) << 16);
	case ECCLR: L(R03); return 0;
	case REVID: L(R04); return 0x44d22100;
	default: return 0;
	}
}

static void control(F *f, unsigned r, uint16 v)
{
	switch (r) {
	case ECCTL1:
		L(V07); f->ctl1 = (f->known & B2) ? v & 0xc1ffU : v;
		break;
	case ECCTL2:
		L(V08); f->ctl2 = v & 0x06f7U;
		if ((v & SW) && (f->ctl2 & SYNC)) {
			f->n = f->phase;
			f->wrap = FALSE;
		}
		break;
	case ECEINT:
		L(V09); f->en = v & 0xfeU;
		interrupt(f);
		break;
	case ECFLG:
		L(V12);
		break;
	case ECCLR:
		L(V10); f->flags &= ~v;
		if (v & 1U) {
			f->irq = FALSE;
			f->cleared = (f->flags & f->en) != 0;
		}
		f->cleared &= (f->flags & f->en) != 0;
		if (!(f->known & B3)) {
			interrupt(f);
		}
		break;
	case ECFRC:
		L(V11); f->flags |= v & 0xfeU;
		interrupt(f);
		break;
	}
}

static void write_word(F *f, unsigned r, uint32 v, uint32 mask, uint64 T)
{
	unsigned old = f->ctl2, changed = 0;
	switch (r) {
	case TSCTR: L(V01); f->n = v; f->wrap = FALSE; break;
	case CTRPHS: L(V02); f->phase = v; break;
	case CAP1:
		L(V03); changed = f->period != v;
		f->period = v;
		if (PWM(f)) {
			f->sp = v;
		}
		break;
	case CAP2:
		L(V04); changed = f->compare != v;
		f->compare = v;
		if (PWM(f)) {
			f->sc = v;
		}
		break;
	case CAP3: L(V05); f->sp = v; break;
	case CAP4: L(V06); f->sc = v; break;
	default:
		if (mask & 0xffffU) {
			control(f, r, (uint16)v);
		}
		if (mask >> 16) {
			control(f, r + 2U, (uint16)(v >> 16));
		}
	}
	if (!PWM(f)) {
		L(V13); f->wrap = FALSE;
		if (((f->ctl2 & RUN) || (f->ctl1 & 0x100U)) && !f->warn) {
			L(V16); f->warn = TRUE;
		}
	} else {
		if (!(old & APWM)) {
			L(V14); f->sp = f->period;
			f->sc = f->compare;
		}
		if (!(old & APWM) || r == TSCTR || (r == ECCTL1 && ((v >> 16) & SW)) || (r == CAP2 && !f->n)) {
			L(V15); f->q[0] = f->n < f->compare;
		}
	}
	L(V17);
	B(f, T, PWM(f) && (changed || ((old ^ f->ctl2) & (APWM | POL))));
}

static void reset(F *f, uint64 T)
{
	L(Z01);
	std_bool warn = f->warn;
	P p = f->p;
	unsigned known = f->known, step = f->step;
	memset(f, 0, offsetof(F, past));
	f->p = p;
	f->known = known;
	f->step = step;
	f->T = f->span.start = f->reset_time = f->next = T;
	f->warn = warn;
	f->ctl2 = known & B1 ? 0 : 2;
	part_output('i', 2U * p.irq);
	B(f, T, 0);
}

static uint64 formula(void *context, const PartEvent *e, uint64 T, unsigned known)
{
	F *f = context;
	if (!f->step && (known & B1)) {
		f->ctl2 = 0;
	}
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
		if (writing(e->op) && a >= 0x34) {
			if ((a & ~3U) == REVID) {
				L(V12);
			}
			return 0;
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
	uint64 control = V("reg[10]"), ctl2 = control >> 16;
	uint64 en = V("reg[11]") & 0xffffU, flags = V("reg[11]") >> 16;
	PART_CHECK(!(control & 0x3e00U), "ctl1");
	PART_CHECK(!(ctl2 & ~0x6f7U), "ctl2");
	PART_CHECK(!(en & ~0xfeU), "en");
	PART_CHECK(!(flags & ~0xffU), "flags");
	PART_CHECK(V("reg[23]") == 0x44d22100, "REVID");
	/* B3 clears INT without another interrupt check. */
	PART_CHECK(!(flags & en) || (flags & 1U) || f->cleared, "flags");
	PART_CHECK(running == ((ctl2 & RUN) != 0) && step == f->p.clock, "time");
	PART_CHECK(!V("wrap") || ((ctl2 & APWM) && (!running || first == next)), "wrap");
	if (running) {
		uint64 length = (ctl2 & APWM) && (V("wrap") || V("reg[0]") <= V("reg[2]")) ?
			V("reg[2]") + 1U : FULL;
		PART_CHECK(period == length && (V("phase") + ticks) % length == (V("wrap") ? 0 : (V("reg[0]") + 1U) % length),
			"worked out");
	}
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
	part_x(to, "gate", TRUE);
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
	for (unsigned r = 0; r <= REVID; r += 4) {
		part_x(to, "reg", read_word(f, r));
	}
	part_x(to, "warned", f->warn);
	part_x(to, "wrap", f->wrap);
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned regs[] = {TSCTR, CTRPHS, CAP1, CAP2, CAP3, CAP4, ECCTL1, ECCTL2, ECEINT, ECFLG,
		ECCLR, ECFRC, 0x20, REVID, LIMIT};
	static const unsigned controls[] = {0, RUN, APWM, APWM | RUN, APWM | RUN, 0x610, 0x330, 0x110, 0xffff};
	static const uint32 counts[] = {0, 1, 2, 3, 4, 7, UINT32_MAX, UINT32_MAX - 1U};
	static const unsigned flags[] = {1, 4, 0xfe, 0xc0, 0x81, 0x41, 0xff, O, C};
	const F *f = context;
	/* Start some runs near a transfer, others at overflow or with a pending flag. */
	static const PartEvent setup[][7] = {
		{{WH, ECCTL2, APWM}, {WRITE, CAP1, 4}, {WRITE, CAP2, 2}, {WH, ECCTL2, APWM | RUN},
			{WRITE, CAP3, 6}, {WRITE, CAP4, 3}, {READ, TSCTR, 0}},
		{{WH, ECCTL2, APWM}, {WRITE, CAP1, 4}, {WRITE, CAP2, 2}, {WRITE, CAP3, 1},
			{WRITE, CAP4, 0}, {WH, ECCTL2, APWM | RUN}, {READ, TSCTR, 0}},
		{{WH, ECEINT, O}, {WRITE, TSCTR, UINT32_MAX - 1U}, {WH, ECCTL2, RUN},
			{READ, TSCTR, 0}, {READ, TSCTR, 0}, {WH, ECCLR, 1}, {RESET, 0, 0}},
		{{WH, ECFRC, 0xfe}, {WH, ECEINT, 4}, {WH, ECCLR, 0xfe}, {WH, ECFRC, 4},
			{WH, ECCLR, 1}, {WRITE, CTRPHS, 17}, {WH, ECCTL2, SYNC | SW}},
		{{WH, ECCTL2, APWM}, {WRITE, CAP1, 4}, {WRITE, CAP2, 2}, {WH, ECEINT, 0xc0},
			{WATCH, 1, 1}, {WH, ECCTL2, APWM | RUN}, {READ, TSCTR, 0}},
		{{WH, ECCTL2, APWM}, {WRITE, CAP1, 4}, {WRITE, CAP2, 2}, {WH, ECCTL2, APWM | RUN},
			{WRITE, CAP2, 1}, {READ, TSCTR, 0}, {WH, ECCTL2, APWM}}
	};
	if (f->step < PART_COUNT(setup[0])) {
		return setup[f->p.source * 2U + ((f->p.irq - 69U) & 1U)][f->step];
	}
	unsigned kind = part_random(random, 100);
	if (kind < 12U) {
		return (PartEvent){TICK, 0, 0};
	}
	if (kind < 17U) {
		return (PartEvent){ROUTE, part_random(random, 2), 0};
	}
	if (kind < 20U) {
		return (PartEvent){WATCH, 1, part_random(random, 2)};
	}
	if (kind < 24U) {
		return (PartEvent){SAMPLE, 1, 0};
	}
	if (kind < 36U) {
		uint64 from = part_random(random, 2) ? f->span.start : f->reset_time;
		return (PartEvent){kind < 30U ? HIGH : BOUNDARY, 1, from << 32 | (f->T + part_random(random, 3))};
	}
	if (kind < 39U) {
		return (PartEvent){RESET, 0, 0};
	}
	unsigned r = PART_PICK(random, regs);
	unsigned op = r < ECCTL1 || r == REVID ? WRITE : WH;
	uint32 v = r == ECCTL2 ? PART_PICK(random, controls) : r >= ECEINT ? PART_PICK(random, flags) :
		r == ECCTL1 ? part_random(random, 65536) : PART_PICK(random, counts);
	if (kind < 56U) {
		op = op == WRITE ? READ : RH;
	} else if (kind < 62U) {
		op = WB;
		r += part_random(random, 2);
	}
	return (PartEvent){op, r, v};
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
#define W4(t, r, v) {t, {WRITE, r, v}, 0, "k1"}
#define R4(t, r, v) {t, {READ, r, 0}, v, ""}
#define SET(p, c) W(0, ECCTL2, APWM), W4(0, CAP1, p), W4(0, CAP2, c)
#define GO W(0, ECCTL2, APWM | RUN)
#define START SET(4, 2), GO
#define PULSE "i141 i140"
#define RESET_ {0, {RESET, 0, 0}, 0, "i140 k1"}
#define CALL(t, p, h) "w1 t" #t " e1 p" #p " h" #h " k1"
#define CAPS(p, c, sp, sc) R4(0, CAP1, p), R4(0, CAP2, c), R4(0, CAP3, sp), R4(0, CAP4, sc)

static const PartStep f01[] = {RESET_, TICK_(2, -1, ""), W(0, ECFLG, 0xffff), {0, {WRITE, REVID, UINT32_MAX}, 0, ""},
	R4(0, TSCTR, 0), R4(0, CTRPHS, 0), CAPS(0, 0, 0, 0), R(0, ECCTL1, 0), R(0, ECCTL2, 2),
	R(0, ECEINT, 0), R(0, ECFLG, 0), R(0, ECCLR, 0), R(0, ECFRC, 0), R4(0, REVID, 0x44d22100),
	{0, {SAMPLE, 1, 0}, 0, OFF}};
static const PartStep f02[] = {W4(0, CAP1, 2), W4(0, CAP2, 1), W4(0, CAP3, 7), W4(0, CAP4, 5),
	W(0, ECCTL1, 0x3e00), R(0, ECCTL1, 0x3e00), W(0, ECCTL2, RUN), R4(1, TSCTR, 1), R4(1, TSCTR, 2),
	R4(1, TSCTR, 3), R4(1, TSCTR, 4), CAPS(2, 1, 7, 5), R(0, ECFLG, 0), HIGH_(0, 1, 0, 4, 0),
	RESET_, W(0, ECCTL1, 0x101), R(0, ECCTL1, 0x101), W(0, ECCTL2, RUN), R4(4, TSCTR, 4), R(0, ECFLG, 0)};
static const PartStep f03[] = {W(0, ECEINT, O), W4(0, TSCTR, 0xfffffffe), W(0, ECCTL2, RUN),
	R4(1, TSCTR, UINT32_MAX), R(0, ECFLG, 0), {1, {READ, TSCTR, 0}, 0, PULSE " k1"}, R(0, ECFLG, 0x21)};
#define TRACE(c, pol, h, a, b, d, e, g, flags) SET(4, c), W(0, ECCTL2, APWM | RUN | pol), {0, {SAMPLE, 1, 0}, 0, "e1 p5 h" #h}, \
	HIGH_(1, 1, 0, 1, a), HIGH_(1, 1, 1, 2, b), HIGH_(1, 1, 2, 3, d), HIGH_(1, 1, 3, 4, e), \
	HIGH_(1, 1, 4, 5, g), R(0, ECFLG, flags)
static const PartStep f04_0[] = {TRACE(0, 0, 0, 0, 0, 0, 0, 0, 0xc0)};
static const PartStep f04_0i[] = {TRACE(0, POL, 5, 1, 1, 1, 1, 1, 0xc0)};
static const PartStep f04_1[] = {TRACE(1, 0, 1, 1, 0, 0, 0, 0, 0xc0)};
static const PartStep f04_1i[] = {TRACE(1, POL, 4, 0, 1, 1, 1, 1, 0xc0)};
static const PartStep f04_2[] = {TRACE(2, 0, 2, 1, 1, 0, 0, 0, 0xc0)};
static const PartStep f04_2i[] = {TRACE(2, POL, 3, 0, 0, 1, 1, 1, 0xc0)};
static const PartStep f04_4[] = {TRACE(4, 0, 4, 1, 1, 1, 1, 0, 0xc0)};
static const PartStep f04_4i[] = {TRACE(4, POL, 1, 0, 0, 0, 0, 1, 0xc0)};
static const PartStep f04_5[] = {TRACE(5, 0, 5, 1, 1, 1, 1, 1, 0x40)};
static const PartStep f04_5i[] = {TRACE(5, POL, 0, 0, 0, 0, 0, 0, 0x40)};
static const PartStep f04_6[] = {TRACE(6, 0, 5, 1, 1, 1, 1, 1, 0x40)};
static const PartStep f04_6i[] = {TRACE(6, POL, 0, 0, 0, 0, 0, 0, 0x40)};
static const PartStep f05[] = {START, W4(1, CAP3, 6), W4(0, CAP4, 3), WATCH_(1), TICK_(3, -1, CALL(4, 7, 3)),
	R4(0, TSCTR, 4), R(0, ECFLG, 0xc0), CAPS(6, 3, 6, 3), R4(1, TSCTR, 0), R4(3, TSCTR, 3),
	HIGH_(4, 1, 5, 8, 3), HIGH_(0, 1, 8, 12, 0)};
static const PartStep f06[] = {W(0, ECCTL2, APWM), W4(0, CAP3, 9), W4(0, CAP4, 8), W4(0, CAP1, 5),
	W4(0, CAP2, 3), CAPS(5, 3, 5, 3), W(0, CAP2 + 2, 0x1234), {0, {WB, CAP2, 0xab}, 0, "k1"},
	CAPS(5, 0x123400ab, 5, 0x123400ab)};
static const PartStep f07[] = {START, W(0, ECEINT, 0xc0), Q(2, ECFLG, 0x81, PULSE " k1"), R(2, ECFLG, 0xc1),
	V(0, ECCLR, 0x81, PULSE " k1"), R(0, ECFLG, 0x41), W(0, ECCLR, 0x41), R(0, ECFLG, 0)};
static const PartStep f08[] = {W(0, ECFRC, 0xfe), R(0, ECFLG, 0xfe), V(0, ECEINT, 4, PULSE " k1"),
	R(0, ECFLG, 0xff), W(0, ECCLR, 4), R(0, ECFLG, 0xfb), W(0, ECFRC, C), R(0, ECFLG, 0xfb),
	W(0, ECCLR, 0xff), R(0, ECFLG, 0), R(0, ECCLR, 0), R(0, ECFRC, 0), R4(1, TSCTR, 0)};
static const PartStep f09[] = {W(0, ECEINT, 0xc0), V(0, ECFRC, 0xc0, PULSE " k1"), R(0, ECFLG, 0xc1),
	V(0, ECCLR, 1, PULSE " k1"), R(0, ECFLG, 0xc1), V(0, ECCLR, 1, PULSE " k1"), R(0, ECFLG, 0xc1),
	W(0, ECCLR, 0xc1), R(0, ECFLG, 0)};
static const PartStep f10[] = {ROUTE_(0, 0, "k1"), START, WATCH_(1), ROUTE_(1, 1, CALL(1, 5, 2)),
	ROUTE_(1, 0, "w1 t2 " OFF " k1"), R(0, ECFLG, C), ROUTE_(1, 1, CALL(3, 5, 2)), HIGH_(2, 1, 0, 5, 1),
	HIGH_(1, 1, 5, 6, 1)};
static const PartStep f11[] = {W4(0, CTRPHS, 17), W(0, ECCTL2, SW), R4(0, TSCTR, 0), R(0, ECCTL2, 0),
	W(0, ECCTL2, SW | SYNC), R4(0, TSCTR, 17), R(0, ECCTL2, SYNC)};
static const PartStep f12[] = {START, W(1, ECCTL2, APWM), R4(3, TSCTR, 1), {0, {SAMPLE, 1, 0}, 0, OFF},
	HIGH_(0, 1, 1, 4, 3), GO, R4(1, TSCTR, 2), HIGH_(1, 1, 5, 6, 0), HIGH_(0, 1, 0, 6, 5)};
static const PartStep f13[] = {START, W(0, ECEINT, C), TICK_(2, 4, ""), AT_(1, 0, 6, 6), AT_(1, 0, 7, -1),
	R4(2, TSCTR, 1), TICK_(2, -1, PULSE " k1"), R4(2, TSCTR, 2), HIGH_(0, 1, 0, 8, 6)};
static const PartStep f14[] = {W4(0, CAP1, 4), W4(0, CAP2, 2), W4(0, CAP3, 7), W4(0, CAP4, 5), GO,
	CAPS(4, 2, 4, 2), W4(1, CAP2, 1), W4(1, CAP2, 3), AT_(1, 1, 2, 1), AT_(1, 2, 3, 1),
	W4(0, TSCTR, 1), AT_(1, 2, 3, 1), W(0, ECCTL2, APWM | RUN | POL), AT_(1, 2, 3, 0)};
static const PartStep hold[] = {START, W4(1, CAP2, 4), W4(1, CAP2, 1), SAMPLE_(1, 5, 1),
	W(0, ECCTL2, APWM), HIGH_(1, 1, 2, 3, 1)};
static const PartStep f15[] = {FAIL(BAD_WRITE, 0, 0), FAIL(BAD_SIZE, 0, 0), FAIL(RH, 3, 0), FAIL(WH, 3, 0),
	FAIL(READ, LIMIT, 0), FAIL(NULL_READ, 0, 0), FAIL(NULL_SAMPLE, 1, 0), FAIL(NULL_HIGH, 1, 0),
	FAIL(NULL_BOUNDARY, 1, 0), FAIL(SAMPLE, 0, 0), FAIL(WATCH, 2, 1), FAIL(HIGH, 2, 0), FAIL(BOUNDARY, 0, 0),
	FAIL(HIGH, 1, RANGE(1, 0)), FAIL(HIGH, 1, RANGE(0, 1)), WATCH_(1), {0, {WATCH, 1, 0}, 0, ""},
	W4(0, ECCTL1, 0x02103e00), R(0, ECCTL1, 0x3e00), R(0, ECCTL2, 0x210)};
/* Saving every prefix of the full ring is quadratic in the number of
 * saved fields per prefix. Keep the full script available for a long run. */
#ifdef FULL_HISTORY
#define PHASE(i) W4(1, CTRPHS, i)
#define PHASES2(i) PHASE(i), PHASE((i) + 1)
#define PHASES4(i) PHASES2(i), PHASES2((i) + 2)
#define PHASES16(i) PHASES4(i), PHASES4((i) + 4), PHASES4((i) + 8), PHASES4((i) + 12)
#define PHASES64(i) PHASES16(i), PHASES16((i) + 16), PHASES16((i) + 32), PHASES16((i) + 48)
#define PHASES256(i) PHASES64(i), PHASES64((i) + 64), PHASES64((i) + 128), PHASES64((i) + 192)
#define PHASES1024(i) PHASES256(i), PHASES256((i) + 256), PHASES256((i) + 512), PHASES256((i) + 768)
static const PartStep f16[] = {SET(4, 2), PHASES1024(1), PHASES1024(1025), PHASES1024(2049), PHASES1024(3073),
	PHASE(4097), AT_(1, 0, 1, -1), AT_(1, 1, 4097, 4096), AT_(1, 4097, 4097, 0),
	RESET_, AT_(1, 1, 2, -1)};
#else
static const PartStep f16[] = {SET(4, 2), W4(1, CTRPHS, 1), W4(1, CTRPHS, 2), W4(1, CTRPHS, 3),
	AT_(1, 0, 1, 1), AT_(1, 1, 3, 2), AT_(1, 3, 3, 0), RESET_, AT_(1, 1, 2, -1)};
#endif
#define MAX_RUN SET(UINT32_MAX, 1), W4(0, TSCTR, 0xfffffffe), GO
static const PartStep f17[] = {MAX_RUN, W(0, ECEINT, 0x60), Q(1, ECFLG, 0x41, PULSE " k1"), R4(0, TSCTR, UINT32_MAX),
	R4(1, TSCTR, 0), R(0, ECFLG, 0x61), RESET_, MAX_RUN, W(0, ECEINT, O), R4(1, TSCTR, UINT32_MAX),
	Q(1, ECFLG, 0x61, PULSE " k1")};
static const PartStep f18[] = {W(0, ECEINT, P_MATCH), V(0, ECFRC, P_MATCH, PULSE " k1"), W(0, ECCLR, 0xff),
	R(0, ECFLG, 0), SET(4, 2), W4(0, TSCTR, UINT32_MAX), GO, {1, {READ, TSCTR, 0}, 0, "k1"},
	R(0, ECFLG, O), AT_(1, 1, 2, 1), W(0, ECCTL2, 0), CAPS(4, 2, 4, 2)};
static const PartStep f19[] = {START, W4(1, CAP3, 1), W4(0, CAP4, 0), WATCH_(1), TICK_(7, -1, CALL(4, 2, 0)),
	R4(0, TSCTR, 1), HIGH_(0, 1, 0, 8, 2)};
static const PartStep counts[] = {START, W4(1, CAP3, 1), W4(0, CAP4, 0), {3, {READ, TSCTR, 0}, 4, "k1"},
	R4(1, TSCTR, 0), R4(1, TSCTR, 1), R4(1, TSCTR, 0), R4(1, TSCTR, 1)};
static const PartStep f20[] = {SET(4, 2), W4(0, TSCTR, 7), W(0, ECEINT, O), GO, R4(1, TSCTR, 8), AT_(1, 1, 2, 0),
	SAMPLE_(1, 4294967296, 2), W4(0, TSCTR, UINT32_MAX), {1, {READ, TSCTR, 0}, 0, PULSE " k1"},
	AT_(1, 2, 3, 1), R(0, ECFLG, 0x21)};
/* Replan between a short transfer and the following zero. */
static const PartStep replan[] = {START, W4(1, CAP3, 1), W4(0, CAP4, 0),
	{3, {READ, TSCTR, 0}, 4, "k1"}, W4(0, CTRPHS, 17), R4(1, TSCTR, 0), R4(1, TSCTR, 1)};
static const PartStep cleared[] = {W(0, ECFRC, 0xfe), V(0, ECEINT, 4, PULSE " k1"), W(0, ECCLR, 0xfe),
	R(0, ECFLG, 1), W(0, ECFRC, 4), V(0, ECCLR, 1, PULSE " k1"), R(0, ECFLG, 5)};
static const PartStep skipped[] = {START, W4(3, CAP2, 1), R4(6, TSCTR, 3), HIGH_(0, 1, 3, 9, 6)};

#ifdef FULL_HISTORY
#define HISTORY_TEST "F16"
#else
#define HISTORY_TEST "F16, short history"
#endif
static const PartScript scripts[] = {
	PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", 0, f03),
	PART_SCRIPT("F04, c = 0", 0, f04_0),
	PART_SCRIPT("F04, c = 0, inverted", 0, f04_0i), PART_SCRIPT("F04, c = 1", 0, f04_1),
	PART_SCRIPT("F04, c = 1, inverted", 0, f04_1i), PART_SCRIPT("F04, c = 2", 0, f04_2),
	PART_SCRIPT("F04, c = 2, inverted", 0, f04_2i),
	PART_SCRIPT("F04, c = 4", 0, f04_4),
	PART_SCRIPT("F04, c = 4, inverted", 0, f04_4i), PART_SCRIPT("F04, c = 5", 0, f04_5),
	PART_SCRIPT("F04, c = 5, inverted", 0, f04_5i), PART_SCRIPT("F04, c = 6", 0, f04_6),
	PART_SCRIPT("F04, c = 6, inverted", 0, f04_6i),
	PART_SCRIPT("F05", 0, f05), PART_SCRIPT("F06", 0, f06), PART_SCRIPT("F07", 0, f07),
	PART_SCRIPT("F08", 0, f08), PART_SCRIPT("F09", 0, f09), PART_SCRIPT("F10", 0, f10),
	PART_SCRIPT("F11", 0, f11), PART_SCRIPT("F12", 0, f12), PART_SCRIPT("F13", 3, f13),
	PART_SCRIPT("F14", 0, f14), PART_SCRIPT("F15", 0, f15), PART_SCRIPT(HISTORY_TEST, 0, f16),
	PART_SCRIPT("F17", 0, f17), PART_SCRIPT("F18", 0, f18), PART_SCRIPT("F19", 0, f19),
	PART_SCRIPT("F20", 0, f20),
	PART_SCRIPT("F14, hold", 0, hold), PART_SCRIPT("F19, counts", 0, counts),
	PART_SCRIPT("S02, replan", 0, replan), PART_SCRIPT("S06", 0, cleared), PART_SCRIPT("S14", 3, skipped)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01_p, f->n == 1 && f->period == 4 && f->sp == 6 && f->sc == 2 && f->compare == 2)
AT(s01_c, f->n == 1 && f->period == 4 && f->sp == 6 && f->sc == 3 && f->compare == 2)
AT(s02, f->wrap && f->n == 4 && f->period == 1 && f->compare == 0)
AT(s03, f->n == UINT32_MAX && f->en == O && f->due == T + 1)
AT(s04_c, f->n == 2 && f->en == 0xc0 && f->irq && f->flags == C)
AT(s04_p, f->n == 4 && f->en == 0xc0 && f->irq && f->flags == 0xc0)
AT(s05, f->flags == 0xfe && !f->en)
AT(s06, f->irq && !f->flags && f->en == 4)
AT(s07, last->op == ROUTE && f->span.selected[0] && f->n == 3 && f->count >= 3)
AT(s08_stop, !f->span.running && f->span.selected[0] && f->q[0] && f->n == 1)
AT(s08_run, f->span.running && f->span.selected[0] && f->q[0] && f->n == 1 && f->span.first == T + 1)
AT(s09, last->op == WRITE && last->a == CTRPHS && f->phase == 17)
AT(s10, f->span.step == 3 && f->n == 1 && f->next == f->span.first + 3 && f->due == f->next)
#ifdef FULL_HISTORY
AT(s11, f->count == AM1808_PWM_HISTORY && past(f, 0)->start == 1)
#else
AT(s11, f->count == 3 && !f->span.running && f->span.selected[0])
#endif
AT(s11_reset, last->op == RESET && T > 0 && f->reset_time == T && !f->count)
AT(s12, f->warn && !PWM(f) && f->span.running)
AT(s13, !f->span.running && f->span.selected[0] && f->q[0] && f->n == 2 && f->compare == 1)
AT(s14, f->span.step == 3 && f->span.base[0] && f->n == 3 && f->compare == 1 && f->next == f->span.first + 6)

static const PartMoment moments[] = {
	{"S01, CAP3", s01_p},
	{"S01, CAP4", s01_c},
	{"S02", s02},
	{"S03", s03},
	{"S04, compare", s04_c},
	{"S04, period", s04_p},
	{"S05", s05},
	{"S06", s06},
	{"S07", s07},
	{"S08, stopped", s08_stop},
	{"S08, running", s08_run},
	{"S09", s09},
	{"S10", s10},
#ifdef FULL_HISTORY
	{"S11, eviction", s11},
#else
	{"S11, retained spans", s11},
#endif
	{"S11, reset", s11_reset},
	{"S12", s12},
	{"S13", s13},
	{"S14", s14},
};

#define ISSUE "hakoniwalab/athrill-device#289"
static const PartKnown known[] = {
	{"B1", ISSUE}, {"B2", ISSUE}, {"B3", ISSUE}
};

#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(always, f != NULL)
WHEN(running, f->span.running)
WHEN(stopped, !f->span.running)
WHEN(later, f->span.running && f->span.start > 0)
WHEN(history, f->count > 0)
WHEN(due_now, f->due != PART_NO_CLOCK)
WHEN(divided, f->span.running && f->span.step > 1U)
WHEN(capture, !PWM(f))
WHEN(advanced, f->span.running && f->next > f->span.first)
WHEN(quiet, !f->irq && !f->flags && !f->cleared)
WHEN(nonzero, f->span.running && f->n && !f->wrap && f->span.length > 1)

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
	{"wrap", "wrap", 1, capture},
	{"wrap", "wrap", 1, advanced},
	{"ctl1", "reg[10]", 0x200, always},
	{"ctl2", "reg[10]", 0x1000000, always},
	{"flags", "reg[11]", 0x1000000, always},
	{"en", "reg[11]", 1, always},
	{"REVID", "reg[23]", 0, always},
	{"flags", "reg[11]", 0x400040, quiet},
	{"time", "reg[10]", 0, running},
	{"worked out", "reg[0]", 0, nonzero},
};

static const PartNeedless needless[] = {
	{"limit edges.action", "am1808_pwm_action treats unknown actions as low"},
	{"refuse invalid PWM history order", "the backwards walk can use the empty zeroed slots before the oldest span"},
	{"refuse invalid PWM history start", "the oldest start bounds the walk and unused slots start at zero"},
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 1, 1, 2, 3, 5, 7};
	static const char *const each[] = {"reg", NULL};
	static const char *const checks[] = {
		"gate", "selected", "before", "running", "step", "ticks", "due", "period", "phase", "count",
		"edges.phase", "edges.action", "inverted", "reset_time", "warned", "reg[6]", "reg[7]", "reg[8]", "reg[9]",
		"reg[12]", "reg[13]", "reg[14]",
		"reg[15]", "reg[16]", "reg[17]", "reg[18]", "reg[19]", "reg[20]", "reg[21]", "reg[22]", "reg[23]", NULL
	};
	static const PartCheck check = {
		.name = "am1808-ecap", .configs = 12, .open = open_world, .close = close_world, .instance = instance,
		.model = apply, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.bad = bad, .bad_count = PART_COUNT(bad), .needless = needless,
		.needless_count = PART_COUNT(needless), .each = each, .checks = checks, .runs = 12, .steps = 38
	};
	PartCheck with_state = check;
	with_state.state = model->state;
	return part_check_main(&with_state, argc, argv);
}
