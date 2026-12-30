/* docs/design/state/stm32-exti.md
 * SPDX-License-Identifier: MIT
 */
#include "stm32_exti_world.h"

enum { TICK, RESET, READ, READ_NULL, WRITE,	/* the EXTI's own registers */
	READ_ROUTE, WRITE_ROUTE,		/* EXTICR through the EXTI */
	READ_SYSCFG, WRITE_SYSCFG, RESET_SYSCFG,	/* through the SYSCFG */
	DRIVEN, FOLLOWED, SERVED };		/* a pin changes from outside, by the port itself; a handler begins or ends */
enum { F7, H7, CONFIG_COUNT };
enum { PINS = 16, PORTS = 11, IRQS = 7, WORDS = 43 };
#define LINES25 0x01ffffffU

typedef struct { uint32 exti, syscfg, gpio; } Bases;
static const Bases bases[] = {{0x40013c00, 0x40013800, 0x40020000}, {0x58000000, 0x58000400, 0x58020000}};

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_stm32_exti_model;

typedef struct {
	Bases bases;
	Part exti, syscfg;
	struct Stm32ExtiFabric *fabrics;
	struct { AthrillDeviceGpioEdge call; void *context; } driven[PORTS * PINS], followed[PORTS * PINS];
	uint32 served;
	std_bool taken;		/* somebody else follows the outputs */
	AthrillDeviceTargetOps target;
	AthrillDeviceResourceOps resources;
} World;

static sint32 irq_set(void *context, AthrillDeviceIrqLine irq, std_bool level)
{
	(void)context;
	part_output(level ? 'h' : 'l', irq.value);
	return 0;
}

static std_bool irq_is_active(void *context, AthrillDeviceIrqLine irq)
{
	part_touch();
	return ((((World *)context)->served >> irq.value) & 1U) != 0U;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	static const char *const names[IRQS] = {"line0", "line1", "line2", "line3", "line4", "line5-9", "line10-15"};
	(void)context;
	part_touch();
	for (uint32 i = 0; i < IRQS; i++) {
		if (index == 0U && strcmp(name, names[i]) == 0) {
			line->value = i;
			return 0;
		}
	}
	return -1;
}

static sint32 resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	unsigned base;
	part_touch();
	if (sscanf(spec->provider_path, "/gpio@%x", &base) != 1) {
		return -1;
	}
	line->value = (base - ((World *)context)->bases.gpio) / 0x400U * PINS + spec->cells[0];
	return line->value < PORTS * PINS ? 0 : -1;
}

static sint32 subscribe(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge call, void *input)
{
	World *w = context;
	part_touch();
	w->driven[line.value].call = call;
	w->driven[line.value].context = input;
	return 0;
}

sint32 test_follow_output(const AthrillDeviceNode *node, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge call, void *input)
{
	World *w = (World *)((char *)node->context - offsetof(World, exti));
	part_touch();
	w->followed[line.value].call = call;
	w->followed[line.value].context = input;
	return w->taken ? -1 : 0;
}

static void request_tick(void *context)
{
	(void)context;
	part_wake();
}

static World *create_world(unsigned config)
{
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->bases = bases[config];
	w->target = (AthrillDeviceTargetOps){ .struct_size = sizeof(w->target), .irq_set = irq_set, .irq_is_active = irq_is_active };
	w->resources = (AthrillDeviceResourceOps){
		.struct_size = sizeof(w->resources), .get_interrupt = get_interrupt, .gpio_resolve = resolve,
		.gpio_subscribe = subscribe, .request_tick = request_tick
	};
	return w;
}

static sint32 connect(World *w)
{
	AthrillDeviceConnectArgs args = {&w->resources, w};
	return part_create(&w->exti, model, w->bases.exti, &w->fabrics, &w->target, w) != 0 ||
		part_create(&w->syscfg, &athrill_device_stm32_syscfg_model, w->bases.syscfg, &w->fabrics, &w->target, w) != 0 ?
		-1 : model->connect(w->exti.instance, &args);
}

static void *open_world(unsigned config, std_bool restoring)
{
	(void)restoring;
	World *w = create_world(config);
	if (connect(w) != 0 || model->reset(w->exti.instance) != 0 || w->syscfg.model->reset(w->syscfg.instance) != 0) {
		part_fail("cannot create the part");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->exti.instance);
	w->syscfg.model->destroy(w->syscfg.instance);
	if (w->fabrics != NULL) {
		part_fail("the shared words are left behind");
	}
	free(w);
}

static void *instance(void *world) { return ((World *)world)->exti.instance; }

static void carry(void *from, void *to) { ((World *)to)->served = ((World *)from)->served; }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceTickResult result = {0};
	switch (e->op) {
	case TICK:
		if (model->tick(w->exti.instance, clock, &result) != 0 || result.next_event_interval != 0U || result.can_skip) {
			part_fail("the tick tells of an event");
		}
		return result.contract;
	case RESET:
		return (uint64)(int64_t)model->reset(w->exti.instance);
	case READ:
	case READ_NULL:
		return part_read(&w->exti, w->bases.exti, e, e->op == READ);
	case WRITE:
		return part_write(&w->exti, w->bases.exti, e);
	case READ_ROUTE:
		return part_read(&w->exti, w->bases.syscfg + 8U, e, TRUE);
	case WRITE_ROUTE:
		return part_write(&w->exti, w->bases.syscfg + 8U, e);
	case READ_SYSCFG:
		return part_read(&w->syscfg, w->bases.syscfg + 8U, e, TRUE);
	case WRITE_SYSCFG:
		return part_write(&w->syscfg, w->bases.syscfg + 8U, e);
	case RESET_SYSCFG:
		return (uint64)(int64_t)w->syscfg.model->reset(w->syscfg.instance);
	case DRIVEN:
		w->driven[e->a].call(w->driven[e->a].context, e->b != 0U);
		return 0;
	case FOLLOWED:
		if (w->followed[e->a].call != NULL) {
			w->followed[e->a].call(w->followed[e->a].context, e->b != 0U);
		}
		return 0;
	default:
		w->served = (uint32)e->b;
		return 0;
	}
}

/* F */

#define LINES(X) X(Z01) X(Z02) X(Z03) X(A01) X(A02) X(A03) X(A04) X(A05) X(Q01) X(Q02) X(Q03) \
	X(P01) X(P02) X(M01) X(M02) X(T01) X(T02) X(T03) X(W01) X(W02) X(W03) X(W04) X(W05) \
	X(E01) X(E02) X(E03) X(E04) X(I01) X(I02) X(I03) X(D01) X(D02)
PART_LINES(LINES);

typedef struct {
	std_bool f7;
	uint32 rise, fall, im, em, pend, sw;
	uint32 extra[WORDS];
	uint32 route[4];
	uint32 served;		/* P: which interrupts the CPU handles now */
} F;

typedef struct { unsigned im, em, rise, fall, sw, pend; } Places;
static const Places places[] = {{0x80, 0x84, 0x00, 0x04, 0x08, 0x88}, {0x00, 0x04, 0x08, 0x0c, 0x10, 0x14}};

static uint32 raised_now(const F *f)
{
	uint32 live = f->pend & f->im, high = 0;
	for (unsigned n = 0; n < PINS; n++) {
		if ((live >> n) & 1U) {
			high |= 1U << (n < 5U ? n : n < 10U ? 5U : 6U);
		}
	}
	return high;
}

static void tell(const F *f, uint32 was)
{
	uint32 high = raised_now(f);
	L(I01);
	for (unsigned g = 0; g < IRQS; g++) {
		if ((high >> g) & 1U && (!((was >> g) & 1U) || !((f->served >> g) & 1U))) {
			L(I02);
			part_output('h', g);
		} else if (!((high >> g) & 1U) && (was >> g) & 1U) {
			L(I03);
			part_output('l', g);
		}
	}
}

static void reset(F *f)
{
	L(Z02);
	f->rise = f->fall = f->em = f->pend = f->sw = 0;
	memset(f->extra, 0, sizeof(f->extra));
	f->im = f->f7 ? 0U : 0xffc00000U;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	L(Z01);
	f->f7 = config == F7;
	reset(f);
}

static uint32 *word_at(F *f, uint32 r)
{
	const Places *at = &places[f->f7];
	return r == at->im ? &f->im : r == at->em ? &f->em : r == at->rise ? &f->rise : r == at->fall ? &f->fall :
		r == at->pend ? &f->pend : r == at->sw ? &f->sw : &f->extra[r / 4U];
}

/* The word and the bytes of it that an access of the CPU changes */
static uint32 lanes_of(const F *f, const PartEvent *e, uint32 *lanes)
{
	uint32 size = size_of(e), shift = 8U * ((uint32)e->a & 3U);
	uint32 all = (uint32)(((uint64)1 << (8U * size)) - 1U), v = 0;
	if (f->f7 || size == 4U) {
		L(A04);
		*lanes = UINT32_MAX;
		for (uint32 at = 0; at < 4U; at += size) {
			v |= ((uint32)e->b & all) << (8U * at);
		}
		return v;
	}
	L(A05);
	*lanes = all << shift;
	return ((uint32)e->b << shift) & *lanes;
}

static void write(F *f, const PartEvent *e)
{
	uint32 lanes, r = (uint32)offset_of(e) & ~3U, v = lanes_of(f, e, &lanes), was = raised_now(f);
	uint32 *word = word_at(f, r);
	uint32 merged = (*word & ~lanes) | v;
	if (word == &f->im || word == &f->em) {
		if (word == &f->im) {
			L(M01);
		} else {
			L(M02);
		}
		*word = f->f7 ? merged & LINES25 : merged;
	} else if (word == &f->rise || word == &f->fall) {
		L(T01);
		uint32 changed = *word ^ (merged & LINES25);
		*word = merged & LINES25;
		if (f->f7) {
			L(T02);
			return;
		}
		L(T03);
		f->pend &= ~changed;
	} else if (word == &f->sw) {
		L(W01);
		uint32 fresh = v & LINES25;
		if (f->f7) {
			L(W02);
			fresh &= ~f->sw;
			f->sw |= fresh;
		}
		L(W03);
		f->pend |= fresh;
	} else if (word == &f->pend) {
		L(W04);
		f->pend &= ~v;
		L(W05);
		f->sw &= ~v;
	} else {
		L(P02);
		*word = merged & LINES25;
		return;
	}
	tell(f, was);
}

static void edge(F *f, const PartEvent *e)
{
	unsigned port = (unsigned)e->a / PINS, n = (unsigned)e->a % PINS;
	L(E01);
	if (((f->route[n / 4U] >> (4U * (n % 4U))) & 15U) != port) {
		return;
	}
	L(E02);
	if ((((e->b ? f->rise : f->fall) >> n) & 1U) == 0U) {
		return;
	}
	L(E03);
	uint32 was = raised_now(f);
	f->pend |= 1U << n;
	tell(f, was);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 was = raised_now(f), lanes;
	uint64 offset = offset_of(e);
	uint32 size = size_of(e);
	(void)clock;
	(void)known;
	switch (e->op) {
	case TICK:
		if (was != 0U) {
			L(D01);
			tell(f, was);
			return ATHRILL_DEVICE_TICK_EVERY;
		}
		L(D02);
		return ATHRILL_DEVICE_TICK_DEADLINE;
	case RESET:
		reset(f);
		tell(f, was);
		return 0;
	case RESET_SYSCFG:
		L(Z03);
		memset(f->route, 0, sizeof(f->route));
		return 0;
	case SERVED:
		f->served = (uint32)e->b;
		return 0;
	case FOLLOWED:
		L(E04);
		if (!f->f7) {
			edge(f, e);
		}
		return 0;
	case DRIVEN:
		edge(f, e);
		return 0;
	default:
		break;
	}
	std_bool own = e->op == READ || e->op == READ_NULL || e->op == WRITE;
	L(A01);
	if (offset >= (own ? 0xacU : 16U) || (size != 1U && size != 2U && size != 4U) || e->op == READ_NULL) {
		return UINT64_MAX;
	}
	L(A02);
	L(A03);
	uint32 r = (uint32)offset & ~3U, shift = 8U * ((uint32)offset & 3U);
	switch (e->op) {
	case WRITE:
		write(f, e);
		return 0;
	case WRITE_ROUTE:
	case WRITE_SYSCFG: {
		uint32 v = lanes_of(f, e, &lanes);
		L(P01);
		f->route[r / 4U] = ((f->route[r / 4U] & ~lanes) | v) & 0xffffU;
		return 0;
	}
	case READ:
		L(Q01);
		L(Q02);
		return *word_at(f, r) >> shift;
	default:
		L(Q03);
		return f->route[r / 4U] >> shift;
	}
}

static void x(const void *context, PartX *to)
{
	F f = *(const F *)context;
	for (uint32 i = 0; i < WORDS; i++) {
		part_x(to, "regs", *word_at(&f, 4U * i));
	}
	for (uint32 i = 0; i < 4U; i++) {
		part_x(to, "syscfg", f.route[i]);
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)clock;
	for (uint32 i = 0; i < WORDS; i++) {
		char name[16];
		const Places *at = &places[f->f7];
		(void)snprintf(name, sizeof(name), "regs[%u]", (unsigned)i);
		PART_CHECK(part_value(saved, name) <= LINES25 || (!f->f7 && (4U * i == at->im || 4U * i == at->em)), "C01");
	}
	for (uint32 i = 0; i < 4U; i++) {
		char name[16];
		(void)snprintf(name, sizeof(name), "syscfg[%u]", (unsigned)i);
		PART_CHECK(part_value(saved, name) <= 0xffffU, "C01");
	}
	if (f->f7) {
		PART_CHECK((part_value(saved, "regs[4]") & ~part_value(saved, "regs[5]")) == 0U, "C02");
	} else {
		PART_CHECK(part_value(saved, "regs[2]") == 0U, "C03");
	}
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 odd[] = {0xac, (uint32)-4, 0xa9};
	static const uint32 sizes[] = {4, 4, 4, 4, 4, 2, 1, 3, 0, 8};
	const F *f = context;
	const Places *at = &places[f->f7];
	const uint32 used[] = {at->im, at->im, at->em, at->rise, at->rise, at->fall, at->fall, at->sw, at->pend, at->pend};
	uint32 kind = part_random(r, 100);
	uint32 line = part_random(r, PINS);
	if (kind == 0U) {
		return (PartEvent){part_random(r, 2) ? RESET : RESET_SYSCFG, 0, 0};
	}
	if (kind < 8U) {
		return (PartEvent){TICK, 0, 0};
	}
	if (kind < 20U) {
		return (PartEvent){SERVED, 0, part_random(r, 3) ? raised_now(f) : part_random(r, 128)};
	}
	if (kind < 45U) {
		uint32 port = part_random(r, 5) ? (f->route[line / 4U] >> (4U * (line % 4U))) & 15U : part_random(r, PORTS);
		unsigned op = part_random(r, 2) ? DRIVEN : FOLLOWED;
		return (PartEvent){op, (port < PORTS ? port : 0U) * PINS + line, part_random(r, 2)};
	}
	uint64 size = PART_PICK(r, sizes);
	if (kind < 55U) {
		uint32 offset = 16U;
		if (part_random(r, 12)) {
			offset = 4U * part_random(r, 4);
			offset += size == 4U ? 0U : part_random(r, 4);
		}
		unsigned op = READ_ROUTE + part_random(r, 2);
		return (PartEvent){op, AT_SIZE(offset, size), part_random(r, 0x10000)};
	}
	if (kind < 60U) {
		unsigned op = READ_SYSCFG + part_random(r, 2);
		uint32 offset = 4U * part_random(r, 4);
		return (PartEvent){op, AT_SIZE(offset, 4), part_random(r, 0x10000)};
	}
	uint32 offset = part_random(r, 30) == 0U ? PART_PICK(r, odd) : part_random(r, 6) == 0U ? 4U * part_random(r, WORDS) :
		used[part_random(r, PART_COUNT(used))];
	offset += size == 4U ? 0U : part_random(r, 4);
	if (kind < 75U) {
		return (PartEvent){part_random(r, 12) ? READ : READ_NULL, AT_SIZE(offset, size), 0};
	}
	uint32 value = part_random(r, UINT32_MAX);
	return (PartEvent){WRITE, AT_SIZE(offset, size), part_random(r, 2) ? value : value & part_random(r, UINT32_MAX)};
}

/* The table of the specification. IMR, EMR, RTSR, FTSR, SWIER and PR of the F7 and of the H7. */

enum { FIM = 0, FEM = 4, FRI = 8, FFA = 12, FSW = 16, FPR = 20, HRI = 0, HFA = 4, HSW = 8, HIM = 0x80, HEM = 0x84, HPR = 0x88 };
#define W(offset, value, told) {1, {WRITE, AT_SIZE(offset, 4), value}, 0, told}
#define WS(offset, size, value, told) {1, {WRITE, AT_SIZE(offset, size), value}, 0, told}
#define R(offset, value) {1, {READ, AT_SIZE(offset, 4), 0}, value, ""}
#define ROUTE(word, value) {1, {WRITE_ROUTE, AT_SIZE(4 * (word), 4), value}, 0, ""}
#define ROUTE_IS(word, value) {1, {READ_ROUTE, AT_SIZE(4 * (word), 4), 0}, value, ""}
#define PIN(port, n, level, told) {1, {DRIVEN, (port) * PINS + (n), level}, 0, told}
#define OUTPUT(port, n, level, told) {1, {FOLLOWED, (port) * PINS + (n), level}, 0, told}
#define HANDLES(irqs) {1, {SERVED, 0, irqs}, 0, ""}
#define T_EVERY(told) {1, {TICK, 0, 0}, ATHRILL_DEVICE_TICK_EVERY, told}
#define T_QUIET {1, {TICK, 0, 0}, ATHRILL_DEVICE_TICK_DEADLINE, ""}
#define RESET_TELLS(told) {1, {RESET, 0, 0}, 0, told}
#define BAD(op, offset, size) {1, {op, AT_SIZE(offset, size), 1}, -1, ""}

#define F01(IM, EM, RI, FA, SW, PR, reset) R(IM, reset), R(EM, 0), R(RI, 0), R(FA, 0), R(SW, 0), R(PR, 0), T_QUIET, \
	W(IM, ~0U, NULL), W(EM, ~0U, NULL), W(RI, ~0U, NULL), W(FA, ~0U, NULL), W(SW, ~0U, "h0 h1 h2 h3 h4 h5 h6"), ROUTE(3, 0x1234), \
	RESET_TELLS("l0 l1 l2 l3 l4 l5 l6"), R(IM, reset), R(EM, 0), R(RI, 0), R(FA, 0), R(SW, 0), R(PR, 0), ROUTE_IS(3, 0x1234)
static const PartStep f01_f7[] = {F01(FIM, FEM, FRI, FFA, FSW, FPR, 0)};
static const PartStep f01_h7[] = {F01(HIM, HEM, HRI, HFA, HSW, HPR, 0xffc00000)};
#define F02(IM, RI, FA, PR) ROUTE(1, 0x20), W(RI, 0x20, NULL), W(IM, 0x20, NULL), PIN(1, 5, 1, ""), R(PR, 0), \
	PIN(2, 5, 1, "h5"), R(PR, 0x20), PIN(2, 5, 0, ""), HANDLES(0x20), W(PR, 0x20, "l5"), HANDLES(0), T_QUIET, \
	W(RI, 0, ""), W(FA, 0x20, ""), PIN(2, 5, 1, ""), R(PR, 0), PIN(2, 5, 0, "h5"), R(PR, 0x20)
static const PartStep f02_f7[] = {F02(FIM, FRI, FFA, FPR)};
static const PartStep f02_h7[] = {F02(HIM, HRI, HFA, HPR)};
#define F03(IM, EM, RI, PR) W(RI, 4, NULL), PIN(0, 2, 1, ""), R(PR, 4), T_QUIET, W(EM, 4, ""), W(IM, 4, "h2"), W(IM, 0, "l2"), \
	W(IM, 4, "h2"), W(PR, 4, "l2"), R(PR, 0)
static const PartStep f03_f7[] = {F03(FIM, FEM, FRI, FPR)};
static const PartStep f03_h7[] = {F03(HIM, HEM, HRI, HPR)};
/* Two lines of one interrupt: it stays high, and rises again when its handler has ended */
#define F04(IM, SW, PR, soft, soft9) W(IM, 0x220, NULL), W(SW, 0x220, "h5"), R(SW, soft), HANDLES(0x20), T_EVERY(""), W(PR, 0x20, ""), \
	R(PR, 0x200), R(SW, soft9), T_EVERY(""), HANDLES(0), T_EVERY("h5"), HANDLES(0x20), W(PR, 0x200, "l5"), R(SW, 0), T_QUIET
static const PartStep f04_f7[] = {F04(FIM, FSW, FPR, 0x220, 0x200)};
static const PartStep f04_h7[] = {F04(HIM, HSW, HPR, 0, 0)};
/* Software asks: on the F7 the bit has to be cleared through PR first */
static const PartStep f05_f7[] = {
	W(FSW, 8, ""), R(FPR, 8), R(FSW, 8), W(FIM, 8, "h3"), HANDLES(8), W(FSW, 8, ""), W(FSW, 0, ""), R(FSW, 8),
	W(FPR, 8, "l3"), R(FSW, 0), W(FSW, 8, "h3"), W(FPR, 8, "l3"), W(FRI, 8, ""), PIN(0, 3, 1, "h3"), R(FSW, 0),
	W(FSW, 8, ""), R(FSW, 8)
};
static const PartStep f05_h7[] = {
	W(HSW, 8, ""), R(HPR, 8), R(HSW, 0), W(HIM, 8, "h3"), HANDLES(8), W(HSW, 0, ""), W(HPR, 8, "l3"), W(HSW, 8, "h3")
};
/* Another choice of the edge */
static const PartStep f06_f7[] = {W(FIM, 2, ""), W(FRI, 2, ""), PIN(0, 1, 1, "h1"), HANDLES(2), W(FRI, 2, ""), W(FFA, 3, ""), R(FPR, 2)};
static const PartStep f06_h7[] = {
	W(HIM, 2, ""), W(HRI, 2, ""), PIN(0, 1, 1, "h1"), HANDLES(2), W(HRI, 2, ""), W(HFA, 1, ""), R(HPR, 2), W(HFA, 3, "l1"), R(HPR, 0)
};
/* What the port itself drives */
static const PartStep f07_f7[] = {W(FIM, 1, ""), W(FRI, 1, ""), OUTPUT(0, 0, 1, ""), R(FPR, 0)};
static const PartStep f07_h7[] = {W(HIM, 1, ""), W(HRI, 1, ""), OUTPUT(0, 0, 1, "h0"), R(HPR, 1), HANDLES(1), W(HPR, 1, "l0"),
	OUTPUT(1, 0, 1, ""), OUTPUT(0, 0, 0, "")};
#define F08(IM, RI, PR) W(IM, 0xffff, NULL), W(RI, 0xffff, NULL), {1, {WRITE_SYSCFG, AT_SIZE(12, 4), 0x1000}, 0, ""}, \
	ROUTE_IS(3, 0x1000), PIN(1, 15, 1, "h6"), HANDLES(0x40), {1, {RESET_SYSCFG, 0, 0}, 0, ""}, R(PR, 0x8000), \
	{1, {READ_SYSCFG, AT_SIZE(12, 4), 0}, 0, ""}, W(PR, 0x8000, "l6"), PIN(1, 15, 1, ""), PIN(0, 15, 1, "h6"), \
	ROUTE(2, 0xf), PIN(10, 8, 1, ""), ROUTE(2, 0xa), PIN(10, 8, 1, "h5")
static const PartStep f08_f7[] = {F08(FIM, FRI, FPR)};
static const PartStep f08_h7[] = {F08(HIM, HRI, HPR)};
static const PartStep f09_f7[] = {
	WS(9, 1, 1, ""), R(FRI, 0x01010101), WS(14, 2, 0x204, ""), R(FFA, 0x40204), W(FIM, ~0U, ""), R(FIM, LINES25),
	{1, {WRITE_ROUTE, AT_SIZE(1, 1), 0x21}, 0, ""}, ROUTE_IS(0, 0x2121), W(FSW, 0x20000, ""), R(FPR, 0x20000), T_QUIET
};
static const PartStep f09_h7[] = {
	WS(1, 1, 1, ""), R(HRI, 0x100), WS(6, 2, 0x4, ""), R(HFA, 0x40000), W(HIM, 0x80000000, ""), R(HIM, 0x80000000),
	W(HEM, 0x80000000, ""), R(HEM, 0x80000000), ROUTE(0, 0xffffabcd), {1, {WRITE_ROUTE, AT_SIZE(1, 1), 0x21}, 0, ""},
	ROUTE_IS(0, 0x21cd), {1, {READ_ROUTE, AT_SIZE(1, 1), 0}, 0x21, ""}, W(HSW, 0x20000, ""), R(HPR, 0x20000), T_QUIET
};
static const PartStep f10[] = {
	BAD(READ, 0, 3), BAD(READ, 0, 0), BAD(READ_NULL, 0, 4), BAD(WRITE, 0, 8), BAD(READ, 0xac, 4), BAD(WRITE, 0xac, 4),
	BAD(READ, -4, 4), BAD(WRITE, -4, 4), BAD(READ_ROUTE, 16, 4), BAD(WRITE_ROUTE, 16, 4), BAD(WRITE_ROUTE, 0, 3), R(FIM, 0)
};
#define W1(i) W(4 * (i), 0x1000U + (i), NULL)
#define R1(i) R(4 * (i), 0x1000U + (i))
#define EACH(X) X(6), X(7), X(8), X(9), X(10), X(11), X(12), X(13), X(14), X(15), X(16), X(17), X(18), X(19), X(20), X(21), X(22), \
	X(23), X(24), X(25), X(26), X(27), X(28), X(29), X(30), X(31)
#define LAST(X) X(35), X(36), X(37), X(38), X(39), X(40), X(41), X(42)
static const PartStep f11_f7[] = {EACH(W1), W1(32), W1(33), W1(34), LAST(W1), EACH(R1), R1(32), R1(33), R1(34), LAST(R1),
	W(0xa8, ~0U, ""), R(0xa8, LINES25)};
static const PartStep f11_h7[] = {W1(3), W1(4), W1(5), EACH(W1), LAST(W1), R1(3), R1(4), R1(5), EACH(R1), LAST(R1)};

#define BOTH(name, steps) PART_SCRIPT(name " F7", F7, steps##_f7), PART_SCRIPT(name " H7", H7, steps##_h7)
static const PartScript scripts[] = {
	BOTH("F01", f01), BOTH("F02", f02), BOTH("F03", f03), BOTH("F04", f04), BOTH("F05", f05), BOTH("F06", f06),
	BOTH("F07", f07), BOTH("F08", f08), BOTH("F09", f09), PART_SCRIPT("F10", F7, f10), BOTH("F11", f11)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; uint32 high = raised_now(f); (void)last; (void)t; (void)high; return (condition); }
AT(s01, last->op == DRIVEN && (f->pend & ~f->im & 0xffffU) != 0)
AT(s02, (high & f->served) != 0)
AT(s03, last->op == SERVED && (high & ~f->served) != 0)
AT(s04, last->op == WRITE && f->sw != 0 && (f->pend & ~f->sw) != 0)
AT(s05, !f->f7 && f->im >> 25 != 0 && f->em >> 25 != 0)
AT(s06, last->op == WRITE_ROUTE && f->route[0] != 0 && f->pend != 0 && f->rise != 0)
AT(s07, (f->pend & f->im & 0x3e0U) == 0x220U)
AT(s08, last->op == RESET_SYSCFG && high != 0)
AT(s09, last->op == RESET)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}
};

/* Z01: what a start refuses */
static void more(void)
{
	World *w = create_world(F7);
	w->bases.exti = 0x40013800;
	if (part_create(&w->exti, model, w->bases.exti, &w->fabrics, &w->target, w) == 0) {
		part_fail("a wrong base is taken");
	}
	free(w);
	for (unsigned i = 0; i < 3U; i++) {
		w = create_world(i == 2U ? H7 : F7);
		if (i == 0U) {
			w->target.irq_set = NULL;
		} else if (i == 1U) {
			w->target.irq_is_active = NULL;
		} else {
			w->taken = TRUE;
		}
		if (connect(w) == 0) {
			part_fail("an EXTI starts without what it needs");
		}
		close_world(w);
	}
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 100};
	static const char *const each[] = {"regs", "syscfg", NULL};
	const PartCheck check = {
		.name = "stm32-exti", .state = &exti_state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.more = more, .each = each, .runs = 20
	};
	return part_check_main(&check, argc, argv);
}
