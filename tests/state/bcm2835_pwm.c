/* docs/design/state/bcm2835-pwm.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, RESET };
enum { CTL = 0, STA = 4, DMAC = 8, RNG1 = 0x10, DAT1 = 0x14, FIFO = 0x18, RNG2 = 0x20, DAT2 = 0x24, END = 0x28 };
/* Places in the second window */
enum { CM_CTL = 0x100, CM_DIV = 0x104, CM_END = 0x108 };
#define BASE 0x3f20c000U
#define CLOCK_BASE 0x3f1010a0U
#define PASSWORD 0x5a000000U
#define SOURCE_A 1U		/* 54 MHz */
#define SOURCE_B 6U		/* 750 MHz */
#define ON (PASSWORD | 0x10U)
#define DIV(whole, fraction) (PASSWORD | (whole) << 12 | (fraction))

/* P */
typedef struct {
	uint64 rate;
	std_bool can_ask;		/* for a tick */
} P;

enum { PLAIN, BOARD, SLOW, OLD, CONFIG_COUNT };
static const P parameters[] = {{54000000, TRUE}, {300000000, TRUE}, {1000000, TRUE}, {54000000, FALSE}};
static const uint32 sources[] = {SOURCE_A, 54000000, SOURCE_B, 750000000};

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_bcm2835_pwm_model;

typedef struct {
	P p;
	void *pwm;
	uint64 clock, size, clock_size;
	uint32 source_cells;
	uint32 level[2];		/* the pins keep it */
	uint32 edges;			/* in one call */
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
static uint64 frequency(void *context) { return world_of(context)->p.rate; }

static void request_tick(void *context)
{
	(void)context;
	part_wake();
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	const World *w = context;
	*address = index == 0U ? BASE : CLOCK_BASE;
	*size = index == 0U ? w->size : w->clock_size;
	return index < 2U ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	const World *w = context;
	if (strcmp(name, "athrill,clock-sources") != 0 || index >= w->source_cells) {
		return -1;
	}
	*value = sources[index];
	return 0;
}

static sint32 gpio_resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	(void)context;
	line->value = spec->cells[0];
	return 0;
}

static sint32 publish(void *context, const AthrillDeviceGpioLine *lines, uint32 count, uint32 levels)
{
	World *w = world_of(context);
	if (count != 1U || lines->value > 1U || levels > 1U) {
		part_fail("a level of no channel");
	}
	if (w->level[lines->value] != levels) {
		w->level[lines->value] = levels;
		if (++w->edges > 40U) {
			return 0;	/* only a part that lost its state has so many */
		}
		part_output(lines->value == 0U ? 'a' : 'b', levels);
	}
	return 0;
}

static World *create_world(const P *p, uint64 size, uint64 clock_size, uint32 source_cells)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = get_u32, .get_reg = get_reg };
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->p = *p;
	w->size = size;
	w->clock_size = clock_size;
	w->source_cells = source_cells;
	w->node = (AthrillDeviceNode){ .path = "/pwm", .ops = &node, .context = w };
	w->target = (AthrillDeviceTargetOps){
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(w->target),
		.time_now = time_now, .time_frequency_hz = frequency
	};
	w->resources = (AthrillDeviceResourceOps){
		.struct_size = p->can_ask ? sizeof(w->resources) : offsetof(AthrillDeviceResourceOps, request_tick),
		.gpio_resolve = gpio_resolve, .publish_gpio_outputs = publish, .request_tick = request_tick
	};
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = create_world(&parameters[config], END, 8, PART_COUNT(sources));
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&w->resources, w};
	(void)restoring;
	if (model->create(&create, &w->pwm) != 0 || model->connect(w->pwm, &connect) != 0 || model->reset(w->pwm) != 0) {
		part_fail("cannot create the PWM");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->pwm);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->pwm; }
static void carry(void *from, void *to) { memcpy(((World *)to)->level, ((World *)from)->level, sizeof(((World *)to)->level)); }

/* a of an access: the place, which can be negative, and above it the size */
#define AT_SIZE(place, size) ((uint64)(uint32)(place) | (uint64)(size) << 32)
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }
static uint64 address_of(const PartEvent *e)
{
	int32_t place = (int32_t)(uint32)e->a;
	return place >= CM_CTL ? CLOCK_BASE + (uint64)(place - CM_CTL) : (uint64)((int64_t)BASE + place);
}

/* The note goes to stderr. That it was made is seen in what is saved. */
static std_bool told(World *w)
{
	PartX *saved = part_save(w);
	std_bool value = saved != NULL && part_value(saved, "told_unsupported") != 0U;	/* NULL: a broken state cannot be saved */
	part_free(saved);
	return value;
}

static uint64 write_model(World *w, const PartEvent *e)
{
	std_bool before = told(w);
	uint64 result = (uint64)(int64_t)model->mmio->write(w->pwm, address_of(e), size_of(e), e->b);
	if (told(w) && !before) {
		part_output('n', 1);
	}
	return result;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0;
	AthrillDeviceTickResult result = { .can_skip = FALSE };
	w->clock = clock;
	w->edges = 0;
	switch (e->op) {
	case TICK:
		if (model->tick(w->pwm, clock, &result) != 0 || !result.can_skip) {
			part_fail("the tick fails");
		}
		return result.next_event_interval;
	case READ:
		return model->mmio->read(w->pwm, address_of(e), size_of(e), &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		return write_model(w, e);
	default:
		return (uint64)(int64_t)model->reset(w->pwm);
	}
}

/* F */

#define LINES(X) X(Z01) X(A01) X(G01) X(G02) X(G03) X(G04) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(W01) X(W02) X(W03) X(W04) \
	X(W05) X(W06) X(W07) X(E01) X(E02) X(E03) X(E04) X(E05) X(D01)
PART_LINES(LINES);

typedef struct {
	uint32 rng, dat;
	uint32 length, mark;	/* of the period under way */
	std_bool high;
	uint64 begin, counts;	/* it started so many PWM clocks after begin */
} Channel;

typedef struct {
	P p;
	uint32 ctl, dmac, cm, div;
	std_bool told;
	Channel c[2];
	uint32 level[2];
	uint64 now;
} F;

/* PWM clocks in a second */
static uint64 hertz(const F *f)
{
	uint64 source = (f->cm & 15U) == SOURCE_A ? 54000000U : (f->cm & 15U) == SOURCE_B ? 750000000U : 0U;
	uint32 divisor = f->div;
	if ((f->cm & 0x30U) != 0x10U) {
		L(G01);
		return 0;
	}
	if ((f->cm >> 9 & 3U) == 0U) {
		L(G02);
		divisor = divisor >> 12 << 12;
	}
	if (divisor < 4096U) {
		L(G03);
		return 0;
	}
	L(G04);
	return source * 4096U / divisor;
}

static uint32 control(const F *f, uint32 i) { return f->ctl >> (8U * i) & 0xffU; }
static std_bool sends(const F *f, uint32 i) { return (control(f, i) & 0xa3U) == 0x81U; }
static std_bool constant(const Channel *c) { return c->mark == 0U || c->mark >= c->length; }

/* The first clock at which so many PWM clocks of the period are over */
static uint64 edge(const F *f, const Channel *c, uint32 counts)
{
	uint64 hz = hertz(f);
	return c->begin + ((c->counts + counts) * f->p.rate + hz - 1U) / hz;
}

static void show(F *f, uint32 i)
{
	uint32 bits = control(f, i), level;
	if (sends(f, i)) {
		L(E01);
		level = (uint32)(f->c[i].high != 0) ^ (bits >> 4 & 1U);
	} else {
		L(E02);
		level = bits >> 3 & 1U;
	}
	if (level != f->level[i]) {
		f->level[i] = level;
		part_output(i == 0U ? 'a' : 'b', level);
	}
}

static void begin_period(Channel *c)
{
	c->length = c->rng;
	c->mark = c->dat;
	c->high = c->length != 0U && c->mark != 0U;
}

static void start_channel(F *f, uint32 i)
{
	L(E03);
	f->c[i].begin = f->now;
	f->c[i].counts = 0;
	begin_period(&f->c[i]);
	show(f, i);
}

static std_bool moves(const F *f, uint32 i) { return hertz(f) != 0U && sends(f, i) && !constant(&f->c[i]); }

static uint64 next_edge(const F *f, uint32 i) { return edge(f, &f->c[i], f->c[i].high ? f->c[i].mark : f->c[i].length); }

static void until_now(F *f)
{
	for (uint32 i = 0; i < 2U; i++) {
		Channel *c = &f->c[i];
		while (moves(f, i) && next_edge(f, i) <= f->now) {
			if (c->high) {
				L(E04);
				c->high = FALSE;
			} else {
				L(E05);
				c->counts += c->length;
				begin_period(c);
			}
			show(f, i);
		}
	}
}

static void reset(F *f)
{
	L(Z01);
	f->ctl = f->cm = f->div = 0;
	f->dmac = 0x707;
	for (uint32 i = 0; i < 2U; i++) {
		f->c[i].rng = 0x20;
		f->c[i].dat = 0;
		show(f, i);
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->p = parameters[config];
	reset(f);
}

static uint64 read_place(const F *f, uint32 place)
{
	switch (place) {
	case CTL:
		L(Q01);
		return f->ctl;
	case STA:
		L(Q02);
		return 2U | (hertz(f) != 0U ? (uint32)(sends(f, 0) != 0) << 9 | (uint32)(sends(f, 1) != 0) << 10 : 0U);
	case DMAC:
		L(Q01);
		return f->dmac;
	case RNG1:
	case RNG2:
		L(Q01);
		return f->c[place == RNG2].rng;
	case DAT1:
	case DAT2:
		L(Q01);
		return f->c[place == DAT2].dat;
	case CM_CTL:
		L(Q03);
		return f->cm | ((f->cm & 0x30U) == 0x10U ? 0x80U : 0U);
	case CM_DIV:
		L(Q04);
		return f->div;
	default:
		L(Q05);
		return 0;
	}
}

static void value_written(F *f, uint32 i)
{
	if (sends(f, i) && constant(&f->c[i])) {
		L(W04);
		start_channel(f, i);
	}
}

static void write_place(F *f, uint32 place, uint32 value)
{
	uint64 before = hertz(f);
	uint32 sent = (uint32)(sends(f, 0) != 0) | (uint32)(sends(f, 1) != 0) << 1;
	switch (place) {
	case CTL:
		L(W01);
		f->ctl = value & 0xbfbfU;
		for (uint32 i = 0; i < 2U; i++) {
			if ((control(f, i) & 1U) && !sends(f, i)) {
				L(W02);
				f->told = TRUE;
			}
			if (sends(f, i) && !(sent >> i & 1U)) {
				start_channel(f, i);
			} else {
				show(f, i);
			}
		}
		break;
	case DMAC:
		L(W03);
		f->dmac = value;
		break;
	case RNG1:
	case RNG2:
		L(W03);
		f->c[place == RNG2].rng = value;
		value_written(f, place == RNG2);
		break;
	case DAT1:
	case DAT2:
		L(W03);
		f->c[place == DAT2].dat = value;
		value_written(f, place == DAT2);
		break;
	case CM_CTL:
	case CM_DIV:
		if (value >> 24 != 0x5aU) {
			L(W05);
			break;
		}
		L(W06);
		if (place == CM_CTL) {
			f->cm = value & 0x73fU;
		} else {
			f->div = value & 0xffffffU;
		}
		if (hertz(f) != 0U && hertz(f) != before) {
			L(W07);
			for (uint32 i = 0; i < 2U; i++) {
				if (sends(f, i)) {
					start_channel(f, i);
				}
			}
		}
		break;
	default:
		break;
	}
}

static uint64 next(const F *f)
{
	uint64 first = PART_NO_CLOCK;
	for (uint32 i = 0; i < 2U; i++) {
		if (moves(f, i) && next_edge(f, i) < first) {
			first = next_edge(f, i);
		}
	}
	return first;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 place = (uint32)e->a;
	std_bool told;
	(void)known;
	f->now = clock;
	if (e->op == RESET) {
		reset(f);
		return 0;
	}
	if (e->op == TICK) {
		uint64 first;
		L(D01);
		until_now(f);
		first = next(f);
		return first == PART_NO_CLOCK ? UINT64_MAX : first - clock;
	}
	if (size_of(e) != 4U || place % 4U != 0U || !(place < END || (place >= CM_CTL && place < CM_END))) {
		L(A01);
		if (e->op == WRITE && size_of(e) == 4U && place % 4U == 0U) {
			until_now(f);
		}
		return UINT64_MAX;
	}
	if (e->op == READ) {
		return read_place(f, place);
	}
	until_now(f);
	told = f->told;
	write_place(f, place, (uint32)e->b);
	if (f->told != told) {
		part_output('n', 1);
	}
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	uint64 hz = hertz(f);
	part_x(to, "ctl", f->ctl);
	part_x(to, "dmac", f->dmac);
	part_x(to, "clock_ctl", f->cm);
	part_x(to, "clock_div", f->div);
	part_x(to, "told_unsupported", f->told);
	for (uint32 i = 0; i < 2U; i++) {
		const Channel *c = &f->c[i];
		part_x(to, "rng", c->rng);
		part_x(to, "dat", c->dat);
		if (sends(f, i)) {
			part_x(to, "period", c->length);
			part_x(to, "mark", c->mark);
			part_x(to, "high", c->high);
		} else {
			part_x_any(to, "period");
			part_x_any(to, "mark");
			part_x_any(to, "high");
		}
		if (moves(f, i)) {
			part_x(to, "start", c->begin + c->counts * f->p.rate / hz);
			part_x(to, "start_fraction", c->counts * f->p.rate % hz);
		} else {
			part_x_any(to, "start");
			part_x_any(to, "start_fraction");
		}
	}
}

static uint64 saved_of(const PartX *saved, const char *name, uint32 i)
{
	char full[32];
	snprintf(full, sizeof(full), "%s[%u]", name, (unsigned)i);
	return part_value(saved, full);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	for (uint32 i = 0; i < 2U; i++) {
		uint64 mark = saved_of(saved, "mark", i), period = saved_of(saved, "period", i);
		if (sends(f, i)) {
			PART_CHECK(!saved_of(saved, "high", i) || (mark != 0U && period != 0U), "C01");
			PART_CHECK(saved_of(saved, "high", i) || mark < period || mark == 0U || period == 0U, "C02");
		}
		if (moves(f, i)) {
			PART_CHECK(saved_of(saved, "start", i) <= clock, "C03");
			PART_CHECK(saved_of(saved, "start_fraction", i) < hertz(f), "C04");
		}
	}
	PART_CHECK((part_value(saved, "ctl") & ~0xbfbfULL) == 0U && (part_value(saved, "clock_ctl") & ~0x73fULL) == 0U
		&& part_value(saved, "clock_div") <= 0xffffffU, "C05");
}

static uint64 due(const void *context) { return next(context); }

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 places[] = {CTL, STA, DMAC, RNG1, DAT1, FIFO, RNG2, DAT2, CM_CTL, CM_DIV, END, 0x1c, 2, (uint32)-4, CM_END};
	static const uint32 controls[] = {0x8181, 0x8181, 0x81, 0x8100, 0x91, 0x9189, 0, 8, 0x0808, 0x83, 0xa1, 1, 0xffffffff};
	static const uint32 clocks[] = {ON | SOURCE_A, ON | SOURCE_A, ON | SOURCE_B, ON | 0x200 | SOURCE_A, PASSWORD | SOURCE_A, ON | 0x20 | SOURCE_A,
		0x11, ON};
	static const uint32 divisors[] = {DIV(1U, 0U), DIV(2U, 0U), DIV(2U, 0x800U), DIV(27U, 0x123U), DIV(0U, 0xfffU), 0x2000};
	static const uint32 lengths[] = {0, 1, 2, 5, 10, 100, 0x20}, marks[] = {0, 1, 3, 5, 50, 100, 200};
	uint32 what = part_random(random, 60), scale = ((const F *)context)->p.rate == parameters[SLOW].rate ? 200U : 1U;
	if (what < 10U) {
		uint32 place = PART_PICK(random, places);
		return (PartEvent){READ, AT_SIZE(place, part_random(random, 9) ? 4 : 2), 0};
	}
	if (what < 16U) {
		return (PartEvent){WRITE, AT_SIZE(CTL, 4), PART_PICK(random, controls)};
	}
	if (what < 20U) {
		return (PartEvent){WRITE, AT_SIZE(CM_CTL, 4), PART_PICK(random, clocks)};
	}
	if (what < 23U) {
		return (PartEvent){WRITE, AT_SIZE(CM_DIV, 4), PART_PICK(random, divisors)};
	}
	if (what < 31U) {
		uint32 place = part_random(random, 2) ? RNG1 : RNG2;
		return (PartEvent){WRITE, AT_SIZE(place, 4), scale * PART_PICK(random, lengths)};
	}
	if (what < 39U) {
		uint32 place = part_random(random, 2) ? DAT1 : DAT2;
		return (PartEvent){WRITE, AT_SIZE(place, 4), scale * PART_PICK(random, marks)};
	}
	if (what == 39U) {
		uint32 place = PART_PICK(random, places);
		uint32 size = part_random(random, 4) ? 4 : 8;
		return (PartEvent){WRITE, AT_SIZE(place, size), part_random(random, 0x10000)};
	}
	return (PartEvent){what == 40U ? RESET : TICK, 0, 0};
}

/* What is said for F01 to F14 in the document */
#define W(wait, place, value, outputs) {wait, {WRITE, AT_SIZE(place, 4), value}, 0, outputs}
#define R(wait, place, result) {wait, {READ, AT_SIZE(place, 4), 0}, result, ""}
#define T(wait, result, outputs) {wait, {TICK, 0, 0}, result, outputs}
#define BAD(op, place, size) {0, {op, AT_SIZE(place, size), 0x81}, -1, ""}
#define NONE -1
#define CLOCK_1 W(0, CM_DIV, DIV(1U, 0U), ""), W(0, CM_CTL, ON | SOURCE_A, "")

static const PartStep f01[] = {
	R(0, CTL, 0), R(0, STA, 2), R(0, DMAC, 0x707), R(0, RNG1, 0x20), R(0, DAT1, 0), R(0, RNG2, 0x20), R(0, DAT2, 0), R(0, FIFO, 0),
	R(0, CM_CTL, 0), R(0, CM_DIV, 0), T(0, NONE, ""), W(0, CTL, 0x808, "a1 b1"), {0, {RESET, 0, 0}, 0, "a0 b0"}, R(0, CTL, 0)
};
static const PartStep f02[] = {
	BAD(READ, CTL, 2), BAD(WRITE, CTL, 8), BAD(READ, 2, 4), BAD(READ, END, 4), BAD(WRITE, END, 4), BAD(READ, -4, 4), BAD(READ, CM_END, 4),
	BAD(WRITE, CM_END, 4), W(0, DMAC, 0x80000102, ""), R(0, DMAC, 0x80000102), W(0, CTL, 0x4040, ""), R(0, CTL, 0), W(0, FIFO, 5, ""),
	W(0, STA, 0xffffffff, ""), R(0, STA, 2), W(0, 0x1c, 5, ""), R(0, 0x1c, 0)
};
static const PartStep f03[] = {	/* 3 of 10 clocks */
	CLOCK_1, W(0, RNG1, 10, ""), W(0, DAT1, 3, ""), W(0, CTL, 0x81, "a1"), R(0, STA, 0x202), T(0, 3, ""), T(2, 1, ""), T(1, 7, "a0"), T(6, 1, ""),
	T(1, 3, "a1"), T(3, 7, "a0")
};
static const PartStep f04[] = {	/* new values wait for the end of a period */
	CLOCK_1, W(0, RNG2, 10, ""), W(0, DAT2, 3, ""), W(0, CTL, 0x8100, "b1"), W(1, RNG2, 6, ""), W(0, DAT2, 2, ""), R(0, RNG2, 6), R(0, DAT2, 2),
	T(2, 7, "b0"), T(7, 2, "b1"), T(2, 4, "b0"), T(4, 2, "b1")
};
static const PartStep f05[] = {	/* a level that does not change: at once */
	CLOCK_1, W(0, CTL, 0x81, ""), T(0, NONE, ""), W(7, DAT1, 0x20, "a1"), T(0, NONE, ""), W(5, DAT1, 8, ""), T(0, 8, ""), T(8, 24, "a0"),
	W(0, DAT1, 0, ""), T(24, NONE, ""), W(0, RNG1, 0, ""), W(0, DAT1, 5, ""), T(0, NONE, ""), W(3, RNG1, 10, "a1"), T(0, 5, "")
};
static const PartStep f06[] = {	/* POLA and SBIT */
	CLOCK_1, W(0, RNG1, 10, ""), W(0, DAT1, 3, ""), W(0, CTL, 0x91, ""), T(3, 7, "a1"), W(1, CTL, 0x81, "a0"), T(0, 6, ""), W(0, CTL, 0x89, ""),
	W(0, CTL, 8, "a1"), T(0, NONE, ""), W(0, CTL, 0x18, ""), W(0, CTL, 0, "a0")
};
static const PartStep f07[] = {	/* the clock stops and starts */
	CLOCK_1, W(0, RNG1, 10, ""), W(0, DAT1, 3, ""), W(0, CTL, 0x81, "a1"), W(1, CM_CTL, PASSWORD | SOURCE_A, ""), R(0, STA, 2), R(0, CM_CTL, 1),
	T(100, NONE, ""), W(0, CM_CTL, ON | SOURCE_A, ""), R(0, CM_CTL, 0x91), T(0, 3, ""), T(3, 7, "a0"), W(2, CM_CTL, ON | SOURCE_A, ""), T(0, 5, ""),
	W(0, CM_DIV, DIV(2U, 0U), "a1"), T(0, 6, ""), W(0, CM_CTL, ON | 0x20 | SOURCE_A, ""), T(0, NONE, ""), R(0, CM_CTL, 0x31)
};
static const PartStep f08[] = {	/* the password, bits that are not there, and no source */
	W(0, CM_CTL, 0x11, ""), R(0, CM_CTL, 0), W(0, CM_DIV, 0x5b001000, ""), R(0, CM_DIV, 0), W(0, CM_CTL, PASSWORD | 0xffff2f, ""), R(0, CM_CTL, 0x72f),
	W(0, CM_DIV, PASSWORD | 0xffffff, ""), R(0, CM_DIV, 0xffffff), W(0, CM_DIV, DIV(1U, 0U), ""), W(0, CTL, 0x81, ""), W(0, DAT1, 1, "a1"),
	W(0, CM_CTL, ON | 2U, ""), T(0, NONE, ""), R(0, STA, 2), W(0, CM_DIV, DIV(0U, 0xfffU), ""), W(0, CM_CTL, ON | 0x200U | SOURCE_A, ""), T(0, NONE, "")
};
static const PartStep f09[] = {	/* 54 MHz / 2.5 with MASH: 21.6 MHz, a period of 5 is 12.5 clocks; without it 27 MHz */
	W(0, CM_DIV, DIV(2U, 0x800U), ""), W(0, CM_CTL, ON | 0x200U | SOURCE_A, ""), W(0, RNG1, 5, ""), W(0, DAT1, 1, ""), W(0, CTL, 0x81, "a1"), T(0, 3, ""),
	T(3, 10, "a0"), T(10, 2, "a1"), T(2, 10, "a0"), T(10, 3, "a1"), W(0, CM_CTL, ON | SOURCE_A, ""), T(0, 2, "")
};
static const PartStep f10[] = {	/* other modes */
	CLOCK_1, W(0, DAT1, 5, ""), W(0, DAT2, 5, ""), W(0, CTL, 1, "n1"), R(0, STA, 2), W(0, CTL, 0x83, ""), W(0, CTL, 0xa1, ""), W(0, CTL, 0x80, ""),
	W(0, CTL, 0x8100, "b1"), W(0, CTL, 0x0108, "a1 b0"), T(0, NONE, ""), R(0, CTL, 0x108)
};
static const PartStep f11[] = {	/* both at once */
	CLOCK_1, W(0, RNG1, 10, ""), W(0, DAT1, 5, ""), W(0, RNG2, 5, ""), W(0, DAT2, 4, ""), W(0, CTL, 0x8181, "a1 b1"), R(0, STA, 0x602), T(0, 4, ""),
	T(4, 1, "b0"), T(1, 4, "a0 b1"), T(4, 1, "b0"), T(1, 4, "a1 b1")
};
static const PartStep f12[] = {	/* 750 MHz / 2 on a clock of 1 MHz: many edges at one clock, and what is left of a clock */
	W(0, CM_DIV, DIV(2U, 0U), ""), W(0, CM_CTL, ON | SOURCE_B, ""), W(0, RNG1, 500, ""), W(0, DAT1, 200, ""), W(0, CTL, 0x81, "a1"), T(0, 1, ""),
	T(1, 1, "a0"), T(1, 1, "a1 a0"), T(1, 1, "a1"), T(1, 1, "a0 a1"), T(1, 1, "a0"), T(1, 1, "a1 a0"), T(1, 1, "a1")
};
static const PartStep f13[] = {	/* a write before the tick at the clock of an edge */
	CLOCK_1, W(0, RNG1, 10, ""), W(0, DAT1, 3, ""), W(0, CTL, 0x81, "a1"), W(3, DAT1, 4, "a0"), T(0, 7, ""), W(7, DAT1, 0, "a1"), T(0, 4, ""),
	T(4, 6, "a0"), T(6, NONE, "")
};
static const PartStep f14[] = {	/* the longest period */
	CLOCK_1, W(0, RNG1, 0xffffffff, ""), W(0, DAT1, 0xfffffffe, ""), W(0, CTL, 0x81, "a1"), T(0, 23860929412, ""), T(23860929412, 5, "a0"),
	T(5, 23860929411, "a1")
};
static const PartScript scripts[] = {
	PART_SCRIPT("F01", PLAIN, f01), PART_SCRIPT("F02", PLAIN, f02), PART_SCRIPT("F03", PLAIN, f03), PART_SCRIPT("F04", PLAIN, f04),
	PART_SCRIPT("F05", PLAIN, f05), PART_SCRIPT("F06", PLAIN, f06), PART_SCRIPT("F07", PLAIN, f07), PART_SCRIPT("F08", PLAIN, f08),
	PART_SCRIPT("F09", PLAIN, f09), PART_SCRIPT("F10", PLAIN, f10), PART_SCRIPT("F11", PLAIN, f11), PART_SCRIPT("F12", SLOW, f12),
	PART_SCRIPT("F13", PLAIN, f13), PART_SCRIPT("F13 old", OLD, f13), PART_SCRIPT("F14", BOARD, f14)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, moves(f, 0) && f->c[0].high && t < next_edge(f, 0))
AT(s02, moves(f, 1) && !f->c[1].high && t < next_edge(f, 1))
AT(s03, next(f) == t)
AT(s04, moves(f, 0) && (f->c[0].rng != f->c[0].length || f->c[0].dat != f->c[0].mark))
AT(s05, hertz(f) == 0U && sends(f, 0) && f->c[0].high && !constant(&f->c[0]))
AT(s06, moves(f, 0) && f->c[0].counts * f->p.rate % hertz(f) != 0U)
AT(s07, hertz(f) != 0U && sends(f, 0) && constant(&f->c[0]) && f->c[0].high)
AT(s08, moves(f, 0) && moves(f, 1))
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}
};

static std_bool moving(const void *context) { return moves(context, 0); }
static std_bool full(const void *context) { const F *f = context; return sends(f, 0) && f->c[0].high && f->c[0].mark >= f->c[0].length; }
static const PartBad bad[] = {
	{"C01", "mark", 0, full}, {"C02", "high", 0, full}, {"C03", "start", UINT64_MAX, moving},
	{"C04", "start_fraction", 1000000000, moving}, {"C05", "clock_div", 0x1000000, moving}
};

static void refused(uint64 size, uint64 clock_size, uint32 cells)
{
	World *w = create_world(&parameters[PLAIN], size, clock_size, cells);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	if (model->create(&create, &w->pwm) == 0) {
		part_fail("a wrong node is taken");
	}
	free(w);
}

static void more(void)
{
	refused(END - 1U, 8, 4);
	refused(END, 7, 4);
	refused(END, 8, 0);
	refused(END, 8, 3);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 2, 3, 7, 30, 1000};
	const PartCheck check = {
		.name = "bcm2835-pwm", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad), .more = more
	};
	return part_check_main(&check, argc, argv);
}
