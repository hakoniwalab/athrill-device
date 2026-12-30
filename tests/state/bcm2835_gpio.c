/* docs/design/state/bcm2835-gpio.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, RESET, LINE, SIGNAL };
enum { FSEL = 0, SET = 0x1c, CLR = 0x28, LEV = 0x34, EDS = 0x40, EVENTS = 0x4c, PUD = 0x94, PULL = 0xe4 };
enum { REN = 0x4c, FEN = 0x58, HEN = 0x64, LEN = 0x70, AREN = 0x7c, AFEN = 0x88 };
enum { ZERO, PI4, NO_IRQ, CONFIG_COUNT };
enum { PINS = 58, SIGNALS = 2, IRQS = 4 };
#define BASE 0x3f200000U

typedef struct {
	const char *compatible;
	uint32 pins, end, irqs, signals;
} P;
static const P parameters[] = {
	{"brcm,bcm2835-gpio", 54, 0xa0, IRQS, SIGNALS}, {"brcm,bcm2711-gpio", 58, 0xf4, IRQS, 0}, {"brcm,bcm2835-gpio", 54, 0xa0, 0, 0}
};
/* A pin and the function that gives it the signal of another part */
static const uint32 alternates[SIGNALS][2] = {{12, 4}, {33, 5}};

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_bcm2835_gpio_model;

typedef struct {
	const P *p;
	void *gpio;
	uint64 size;
	uint32 signals;		/* lines of athrill,alternate-gpios */
	std_bool running;
	struct { AthrillDeviceGpioEdge call; void *context; } inputs[PINS], watched[SIGNALS];
	AthrillDeviceNode node;
	AthrillDeviceTargetOps target;
	AthrillDeviceResourceOps resources;
} World;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	*address = BASE;
	*size = ((World *)context)->size;
	return index == 0U ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	const World *w = context;
	if (strcmp(name, "athrill,alternate-pins") != 0 || index >= 2U * w->p->signals) {
		return -1;
	}
	*value = alternates[index / 2U][index % 2U];
	return 0;
}

static sint32 resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	(void)context;
	line->value = 100U + spec->cells[0];
	return 0;
}

static sint32 subscribe(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge call, void *input)
{
	World *w = context;
	w->inputs[line.value - 100U].call = call;
	w->inputs[line.value - 100U].context = input;
	return 0;
}

static sint32 get_gpio(void *context, const char *property, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)property;
	line->value = 200U + index;
	return index < ((World *)context)->signals ? 0 : -1;
}

static sint32 watch(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge call, void *input)
{
	World *w = context;
	w->watched[line.value - 200U].call = call;
	w->watched[line.value - 200U].context = input;
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)name;
	line->value = index;
	return index < ((World *)context)->p->irqs ? 0 : -1;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	part_touch();
	part_output(level ? 'i' : 'j', line.value);
	return 0;
}

/* Whoever is told can read the levels at once. */
static sint32 publish(void *context, const AthrillDeviceGpioLine *lines, uint32 count, uint32 values)
{
	World *w = context;
	part_touch();
	for (uint32 i = 0; i < count; i++) {
		part_output((values >> i) & 1U ? 'h' : 'l', lines[i].value - 100U);
	}
	for (uint32 bank = 0; bank < 2U && w->running; bank++) {
		uint64 level = 0;
		(void)model->mmio->read(w->gpio, BASE + LEV + 4U * bank, 4, &level);
		part_output('v', level);
	}
	return 0;
}

static World *create_world(const P *p, uint64 size, uint32 signals)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_reg = get_reg, .get_u32 = get_u32 };
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->p = p;
	w->size = size;
	w->signals = signals;
	w->node = (AthrillDeviceNode){ .path = "/gpio", .matched_compatible = p->compatible, .ops = &node, .context = w };
	w->target = (AthrillDeviceTargetOps){ .struct_size = sizeof(w->target), .irq_set = irq_set };
	w->resources = (AthrillDeviceResourceOps){
		.struct_size = sizeof(w->resources), .gpio_resolve = resolve, .gpio_subscribe = subscribe, .get_gpio = get_gpio,
		.watch_gpio = watch, .publish_gpio_outputs = publish, .get_interrupt = get_interrupt
	};
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = create_world(&parameters[config], parameters[config].end, SIGNALS);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&w->resources, w};
	(void)restoring;
	if (model->create(&create, &w->gpio) != 0 || model->connect(w->gpio, &connect) != 0 || model->reset(w->gpio) != 0) {
		part_fail("cannot create the controller");
	}
	w->running = TRUE;
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->gpio);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->gpio; }

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

/* The note on stderr shows here: it comes once. */
static std_bool told(World *w)
{
	PartX *saved = part_save(w);
	std_bool value = saved != NULL && part_value(saved, "told_events") != 0U;	/* NULL: a broken state cannot be saved */
	part_free(saved);
	return value;
}

static uint64 enable_event(World *w, const PartEvent *e)
{
	std_bool before = told(w);
	uint64 result = (uint64)(int64_t)model->mmio->write(w->gpio, BASE + offset_of(e), size_of(e), e->b);
	if (told(w) && !before) {
		part_output('w', 0);
	}
	return result;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0;
	AthrillDeviceTickResult result = {0};
	switch (e->op) {
	case TICK:
		if (model->tick(w->gpio, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_NONE || !result.can_skip) {
			part_fail("the tick does something");
		}
		return result.next_event_interval;
	case READ:
		return model->mmio->read(w->gpio, BASE + offset_of(e), size_of(e), &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		if (w->p->irqs == 0U && offset_of(e) >= EVENTS && offset_of(e) <= AFEN + 4) {
			return enable_event(w, e);
		}
		return (uint64)(int64_t)model->mmio->write(w->gpio, BASE + offset_of(e), size_of(e), e->b);
	case LINE:
		if (e->a < w->p->pins) {
			w->inputs[e->a].call(w->inputs[e->a].context, e->b != 0U);
		}
		return 0;
	case SIGNAL:
		if (e->a < w->p->signals) {
			w->watched[e->a].call(w->watched[e->a].context, e->b != 0U);
		}
		return 0;
	default:
		return (uint64)(int64_t)model->reset(w->gpio);
	}
}

/* F, pin by pin */

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) \
	X(H01) X(H02) X(H03) X(H04) X(E01) X(E02) X(E03) X(E04) X(E05) X(G01) X(G02)
PART_LINES(LINES);

typedef struct {
	const P *p;
	uint32 fsel[6], set[2], in[2], seen[2], enable[17], pud[3], pull[4];
	std_bool irq[IRQS], told, signal[SIGNALS];
} F;

static std_bool bit(const uint32 *words, uint32 pin) { return (words[pin / 32U] >> (pin % 32U)) & 1U; }

/* What drives a pin: 0 outside, 1 the set bit, 2 and above a signal */
static uint32 driver(const F *f, uint32 pin)
{
	uint32 function = f->fsel[pin / 10U] >> (3U * (pin % 10U)) & 7U;
	for (uint32 i = 0; i < f->p->signals; i++) {
		if (alternates[i][0] == pin && alternates[i][1] == function) {
			L(H03);
			return 2U + i;
		}
	}
	if (function == 1U) {
		L(H02);
		return 1U;
	}
	L(H01);
	return 0U;
}

static std_bool level(const F *f, uint32 pin)
{
	uint32 from = driver(f, pin);
	return from == 0U ? bit(f->in, pin) : from == 1U ? bit(f->set, pin) : f->signal[from - 2U];
}

static uint32 levels(const F *f, uint32 bank)
{
	uint32 value = 0;
	for (uint32 pin = 32U * bank; pin < f->p->pins && pin < 32U * (bank + 1U); pin++) {
		value |= (uint32)level(f, pin) << (pin % 32U);
	}
	return value;
}

static void show(const F *f)
{
	part_output('v', levels(f, 0));
	part_output('v', levels(f, 1));
}

static void publish_bank(const F *f, uint32 bank)
{
	std_bool any = FALSE;
	L(H04);
	for (uint32 pin = 32U * bank; pin < f->p->pins && pin < 32U * (bank + 1U); pin++) {
		if (driver(f, pin) != 0U) {
			part_output(level(f, pin) ? 'h' : 'l', pin);
			any = TRUE;
		}
	}
	if (any) {
		show(f);
	}
}

static uint32 enabled(const F *f, uint32 event, uint32 bank) { return f->enable[(event - EVENTS) / 4U + bank]; }

static void interrupts(F *f)
{
	static const uint32 first[IRQS] = {0, 28, 46, 0}, last[IRQS] = {27, 45, 63, 63};
	for (uint32 bank = 0; bank < 2U; bank++) {
		L(E03);
		uint32 now = levels(f, bank);
		uint32 there = bank == 0U ? UINT32_MAX : (1U << (f->p->pins - 32U)) - 1U;
		f->seen[bank] |= (enabled(f, HEN, bank) & now) | (enabled(f, LEN, bank) & ~now & there);
	}
	for (uint32 i = 0; i < f->p->irqs; i++) {
		std_bool on = FALSE;
		L(E04);
		for (uint32 pin = first[i]; pin <= last[i]; pin++) {
			on |= bit(f->seen, pin);
		}
		if (on != f->irq[i]) {
			f->irq[i] = on;
			part_output(on ? 'i' : 'j', i);
		}
	}
}

/* An output has its events too, as long as its level lasts */
static void events_of_levels(F *f)
{
	L(E05);
	if (f->p->irqs != 0U) {
		interrupts(f);
	}
}

static uint64 read(const F *f, uint32 offset)
{
	uint32 n = offset % 4U == 0U ? offset / 4U : 0U;
	if (offset < 0x18U) {
		L(Q01);
		return f->fsel[n];
	}
	if (offset == LEV || offset == LEV + 4) {
		L(Q02);
		return levels(f, n - LEV / 4U);
	}
	if (offset == EDS || offset == EDS + 4) {
		L(Q03);
		return f->seen[n - EDS / 4U];
	}
	if (offset >= EVENTS && offset <= AFEN + 4) {
		L(Q04);
		return f->enable[n - EVENTS / 4U];
	}
	if (f->p->pins == 54U && offset >= PUD) {
		L(Q05);
		return f->pud[n - PUD / 4U];
	}
	if (offset >= PULL) {
		L(Q05);
		return f->pull[n - PULL / 4U];
	}
	L(Q06);
	return 0;
}

static void write(F *f, uint32 offset, uint32 value)
{
	uint32 n = offset / 4U;
	if (offset < 0x18U) {
		L(W01);
		f->fsel[n] = value & 0x3fffffffU;
		if (n <= 3U) {
			publish_bank(f, 0);
		}
		if (n >= 3U) {
			publish_bank(f, 1);
		}
		events_of_levels(f);
	} else if (offset == SET || offset == SET + 4) {
		L(W02);
		f->set[n - SET / 4U] |= value;
		publish_bank(f, n - SET / 4U);
		events_of_levels(f);
	} else if (offset == CLR || offset == CLR + 4) {
		L(W03);
		f->set[n - CLR / 4U] &= ~value;
		publish_bank(f, n - CLR / 4U);
		events_of_levels(f);
	} else if (offset == EDS || offset == EDS + 4) {
		L(W04);
		f->seen[n - EDS / 4U] &= ~value;
		interrupts(f);
	} else if (offset >= EVENTS && offset <= AFEN + 4) {
		L(W05);
		f->enable[n - EVENTS / 4U] = value;
		if (f->p->irqs != 0U) {
			interrupts(f);
		} else if (value != 0U && !f->told) {
			L(W06);
			f->told = TRUE;
			part_output('w', 0);
		}
	} else if (f->p->pins == 54U && offset >= PUD) {
		L(W07);
		f->pud[n - PUD / 4U] = value;
	} else if (offset >= PULL) {
		L(W07);
		f->pull[n - PULL / 4U] = value;
	}
}

static void line(F *f, uint32 pin, std_bool now)
{
	uint32 bank = pin / 32U, mask = 1U << (pin % 32U);
	std_bool before = level(f, pin), after;
	L(E01);
	if (bit(f->in, pin) == now) {
		return;
	}
	f->in[bank] ^= mask;
	if (f->p->irqs == 0U) {
		return;
	}
	after = level(f, pin);
	if (after != before) {
		L(E02);
		f->seen[bank] |= mask & (after ? enabled(f, REN, bank) | enabled(f, AREN, bank) : enabled(f, FEN, bank) | enabled(f, AFEN, bank));
	}
	interrupts(f);
}

static void reset(F *f)
{
	static const uint32 pull[] = {0xaaa95555, 0xa0aaaaaa, 0x50aaa95a, 0x55555};
	L(Z01);
	memset(f->fsel, 0, sizeof(f->fsel));
	memset(f->set, 0, sizeof(f->set));
	memset(f->seen, 0, sizeof(f->seen));
	memset(f->enable, 0, sizeof(f->enable));
	memset(f->pud, 0, sizeof(f->pud));
	memset(f->signal, 0, sizeof(f->signal));
	memcpy(f->pull, pull, sizeof(pull));
	interrupts(f);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->p = &parameters[config];
	reset(f);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint64 offset = offset_of(e);
	(void)clock;
	(void)known;
	switch (e->op) {
	case TICK:
		return UINT64_MAX;
	case RESET:
		reset(f);
		return 0;
	case LINE:
		if (e->a < f->p->pins) {
			line(f, (uint32)e->a, e->b != 0U);
		}
		return 0;
	case SIGNAL:
		if (e->a < f->p->signals) {
			uint32 pin = alternates[e->a][0];
			L(G01);
			f->signal[e->a] = e->b != 0U;
			if (driver(f, pin) == 2U + e->a) {
				L(G02);
				part_output(e->b != 0U ? 'h' : 'l', pin);
				show(f);
				events_of_levels(f);
			}
		}
		return 0;
	default:
		break;
	}
	if (size_of(e) != 4U || offset >= f->p->end || offset % 4U != 0U) {
		L(A01);
		return UINT64_MAX;
	}
	if (e->op == READ) {
		return read(f, (uint32)offset);
	}
	write(f, (uint32)offset, (uint32)e->b);
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (uint32 i = 0; i < 6U; i++) {
		part_x(to, "fsel", f->fsel[i]);
	}
	for (uint32 i = 0; i < 2U; i++) {
		part_x(to, "set", f->set[i]);
		part_x(to, "driven", f->in[i]);
		part_x(to, "detected", f->seen[i]);
	}
	for (uint32 i = 0; i < 17U; i++) {
		part_x(to, "events", f->enable[i]);
	}
	for (uint32 i = 0; i < f->p->irqs; i++) {
		part_x(to, "irq_levels", f->irq[i]);
	}
	for (uint32 i = 0; i < 3U; i++) {
		part_x(to, "pud", f->pud[i]);
	}
	for (uint32 i = 0; i < 4U; i++) {
		part_x(to, "pull", f->pull[i]);
	}
	part_x(to, "told_events", f->told);
	for (uint32 i = 0; i < f->p->signals; i++) {
		part_x(to, "signals.level", f->signal[i]);
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)clock;
	for (uint32 i = 0; i < 6U; i++) {
		char name[16] = "fsel[0]";
		name[5] = (char)('0' + i);
		PART_CHECK(part_value(saved, name) <= 0x3fffffffU, "C01");
	}
	PART_CHECK(part_value(saved, "driven[1]") >> (f->p->pins - 32U) == 0U, "C02");
	if (f->p->irqs != 0U) {
		PART_CHECK((part_value(saved, "irq_levels[3]") != 0U) ==
			((part_value(saved, "detected[0]") | part_value(saved, "detected[1]")) != 0U), "C03");
	}
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 pins[] = {0, 12, 12, 31, 33, 33, 45, 46, 53, 57};
	static const uint32 functions[] = {0, 1, 1, 4, 5, 5, 2};
	static const uint32 events[] = {REN, FEN, HEN, LEN, AREN, AFEN}, sizes[] = {4, 4, 4, 4, 2, 1, 8};
	uint32 pin = PART_PICK(random, pins), bank = 4U * (pin / 32U), mask = 1U << (pin % 32U), what = part_random(random, 100);
	(void)context;
	if (what < 25U) {
		return (PartEvent){LINE, pin, part_random(random, 2)};
	}
	if (what < 35U) {
		uint32 signal = part_random(random, 2);
		return (PartEvent){SIGNAL, signal, part_random(random, 2)};
	}
	if (what < 50U) {
		return (PartEvent){WRITE, AT_SIZE(4U * (pin / 10U), 4), (uint64)PART_PICK(random, functions) << (3U * (pin % 10U))};
	}
	if (what < 60U) {
		uint32 offset = (part_random(random, 2) ? SET : CLR) + bank;
		return (PartEvent){WRITE, AT_SIZE(offset, 4), part_random(random, 4) ? mask : UINT32_MAX};
	}
	if (what < 72U) {
		uint32 offset = PART_PICK(random, events) + bank;
		return (PartEvent){WRITE, AT_SIZE(offset, 4), part_random(random, 3) ? mask : 0U};
	}
	if (what < 80U) {
		return (PartEvent){WRITE, AT_SIZE(EDS + bank, 4), part_random(random, 2) ? mask : UINT32_MAX};
	}
	if (what < 98U) {
		uint32 offset = part_random(random, 0x100);
		offset &= part_random(random, 8) ? ~3U : ~0U;
		uint32 size = PART_PICK(random, sizes);
		return (PartEvent){what < 84U ? WRITE : READ, AT_SIZE(offset, size), part_random(random, 0x10000)};
	}
	return (PartEvent){what == 98U ? RESET : TICK, 0, 0};
}

/* What is said for F01 to F10 in the document */
#define W(offset, value, outputs) {0, {WRITE, AT_SIZE(offset, 4), value}, 0, outputs}
#define R(offset, result) {0, {READ, AT_SIZE(offset, 4), 0}, result, ""}
#define IN(pin, level, outputs) {0, {LINE, pin, level}, 0, outputs}
#define SIG(i, level, outputs) {0, {SIGNAL, i, level}, 0, outputs}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 0}, -1, ""}
#define DO_RESET(outputs) {0, {RESET, 0, 0}, 0, outputs}

static const PartStep f01[] = {
	R(FSEL, 0), R(SET, 0), R(CLR, 0), R(LEV, 0), R(EDS, 0), R(REN, 0), R(PUD, 0), BAD(READ, LEV, 2), BAD(WRITE, LEV, 1), BAD(READ, 2, 4),
	BAD(READ, 0xa0, 4), BAD(WRITE, -4, 4), W(LEV, 0xffffffff, ""), W(0x18, 1, ""), R(LEV, 0), R(0x18, 0), {0, {TICK, 0, 0}, -1, ""}
};
static const PartStep f01_pi4[] = {
	R(PULL, 0xaaa95555), R(PULL + 4, 0xa0aaaaaa), R(PULL + 8, 0x50aaa95a), R(PULL + 12, 0x55555), R(PUD, 0), W(PUD, 1, ""), R(PUD, 0),
	W(PULL, 5, ""), R(PULL, 5), BAD(READ, 0xf4, 4), DO_RESET(""), R(PULL, 0xaaa95555)
};
static const PartStep f02[] = {
	W(SET, 0x2000000, ""), R(LEV, 0), W(FSEL + 8, 0x8000, "h25 v33554432 v0"), R(LEV, 0x2000000), W(CLR, 0x2000000, "l25 v0 v0"), R(LEV, 0),
	W(FSEL + 8, 0xffffffff, ""), R(FSEL + 8, 0x3fffffff)
};
static const PartStep f03[] = {
	W(SET, 0x80000000, ""), W(SET + 4, 1, ""), W(FSEL + 12, 0x48, "h31 v2147483648 v1 h32 v2147483648 v1"), W(CLR + 4, 1, "l32 v2147483648 v0")
};
static const PartStep f04[] = {
	SIG(0, 1, ""), R(LEV, 0), W(FSEL + 4, 4 << 6, "h12 v4096 v0"), SIG(0, 0, "l12 v0 v0"), W(SET, 1 << 12, "l12 v0 v0"), SIG(0, 1, "h12 v4096 v0"),
	W(FSEL + 4, 1 << 6, "h12 v4096 v0"), SIG(0, 0, ""), W(FSEL + 4, 0, ""), R(LEV, 0), SIG(1, 1, ""), W(FSEL + 12, 5 << 9, "h33 v0 v2")
};
static const PartStep f05[] = {
	W(REN, 1, ""), IN(0, 1, "i0 i3"), R(EDS, 1), IN(0, 0, ""), R(EDS, 1), W(EDS, 1, "j0 j3"), W(FEN, 1, ""), IN(0, 1, "i0 i3"), W(EDS, 1, "j0 j3"),
	IN(0, 0, "i0 i3"), IN(0, 0, ""), W(EDS, 2, ""), DO_RESET("j0 j3"), R(REN, 0)
};
static const PartStep f05_async[] = {W(AREN + 4, 2, ""), IN(33, 1, "i1 i3"), W(EDS + 4, 2, "j1 j3"), W(AFEN + 4, 2, ""), IN(33, 0, "i1 i3")};
static const PartStep f06[] = {
	IN(46, 1, ""), W(HEN + 4, 1 << 14, "i2 i3"), W(EDS + 4, 1 << 14, ""), IN(46, 0, ""), W(EDS + 4, 1 << 14, "j2 j3"), W(LEN + 4, 1 << 14, "i2 i3"),
	W(LEN + 4, 0, ""), W(EDS + 4, 1 << 14, "j2 j3")
};
static const PartStep f07[] = {
	W(REN, 1, ""), W(FSEL, 1, "l0 v0 v0"), IN(0, 1, ""), R(LEV, 0), R(EDS, 0), W(FSEL, 0, ""), R(LEV, 1), R(EDS, 0)
};
static const PartStep f08[] = {
	IN(5, 1, ""), DO_RESET(""), R(LEV, 0x20), SIG(1, 1, ""), DO_RESET(""), W(FSEL + 12, 5 << 9, "l33 v32 v0"), SIG(1, 1, "h33 v32 v2")
};
static const PartStep f09[] = {W(REN, 1, "w0"), IN(0, 1, ""), R(EDS, 0), W(FEN, 1, ""), R(REN, 1)};
static const PartStep f10[] = {
	W(PUD, 1, ""), W(PUD + 4, 2, ""), W(PUD + 8, 3, ""), R(PUD, 1), R(PUD + 4, 2), R(PUD + 8, 3), W(0x54, 9, ""), R(0x54, 9)
};
static const PartStep f11[] = {	/* the levels of outputs, by hand and by a signal */
	W(HEN, 1 << 12, ""), W(FSEL + 4, 1 << 6, "l12 v0 v0"), W(SET, 1 << 12, "h12 v4096 v0 i0 i3"), W(CLR, 1 << 12, "l12 v0 v0"), W(EDS, 1 << 12, "j0 j3"),
	W(SET, 1 << 12, "h12 v4096 v0 i0 i3"), W(HEN, 0, ""), W(EDS, 1 << 12, "j0 j3"), W(LEN, 1 << 12, ""), W(CLR, 1 << 12, "l12 v0 v0 i0 i3"),
	W(LEN, 0, ""), W(EDS, 1 << 12, "j0 j3"), W(HEN, 1 << 12, ""), W(FSEL + 4, 4 << 6, "l12 v0 v0"), SIG(0, 1, "h12 v4096 v0 i0 i3")
};
static const PartStep f12[] = {W(LEN + 4, 0xffc00000, ""), R(EDS + 4, 0), W(LEN + 4, 0xffe00000, "i2 i3"), R(EDS + 4, 0x200000)};
/* Filled in by main(): a value in each register that keeps one, and it is read back */
static PartStep keeps[2 * (6 + 17)], keeps_pi4[8];

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->set[0] != 0U && f->fsel[2] == 0U && last->op == WRITE)
AT(s02, f->irq[3] && last->op == LINE)
AT(s03, f->p->signals != 0U && f->signal[0] && f->fsel[1] == 0U)
AT(s04, f->in[0] != 0U && driver(f, 0) == 1U)
AT(s05, f->told)
static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}};

static std_bool always(const void *context) { return ((const F *)context)->p->pins == 54U; }
static std_bool quiet(const void *context)
{
	const F *f = context;
	return f->p->irqs != 0U && !f->irq[3];
}
static const PartBad bad[] = {
	{"C01", "fsel[0]", 0x40000000, always}, {"C02", "driven[1]", 0x400000, always}, {"C03", "irq_levels[3]", 1, quiet}
};

static void refused(const P *p, uint64 size, uint32 signals, const char *what)
{
	World *w = create_world(p, size, signals);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&w->resources, w};
	if (model->create(&create, &w->gpio) == 0) {
		if (model->connect(w->gpio, &connect) == 0) {
			part_fail("%s is taken", what);
		}
		model->destroy(w->gpio);
	}
	free(w);
}

static void more(void)
{
	refused(&parameters[ZERO], 0x9c, SIGNALS, "a short window");
	refused(&parameters[ZERO], 0xa0, 1, "a signal without a line");
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1};
	static const char *const each[] = {"fsel", "set", "driven", "detected", "events", "irq_levels", "pud", "pull", "signals.level", NULL};
	static const PartScript scripts[] = {
		PART_SCRIPT("F01", ZERO, f01), PART_SCRIPT("F01 Pi 4", PI4, f01_pi4), PART_SCRIPT("F02", ZERO, f02), PART_SCRIPT("F03", ZERO, f03),
		PART_SCRIPT("F04", ZERO, f04), PART_SCRIPT("F05", ZERO, f05), PART_SCRIPT("F05 async", PI4, f05_async), PART_SCRIPT("F06", ZERO, f06),
		PART_SCRIPT("F07", ZERO, f07), PART_SCRIPT("F08", ZERO, f08), PART_SCRIPT("F09", NO_IRQ, f09), PART_SCRIPT("F10", ZERO, f10),
		PART_SCRIPT("F11", ZERO, f11), PART_SCRIPT("F12", ZERO, f12), PART_SCRIPT("F10 each", NO_IRQ, keeps), PART_SCRIPT("F10 Pi 4", PI4, keeps_pi4)
	};
	const PartCheck check = {
		.name = "bcm2835-gpio", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad), .each = each,
		.more = more, .runs = 6 * CONFIG_COUNT, .steps = 300
	};
	for (uint32 i = 0; i < 23U; i++) {
		uint32 offset = i < 6U ? 4U * i : EVENTS + 4U * (i - 6U), value = i < 6U ? 2U : 0x100U + i;
		keeps[i] = (PartStep){0, {WRITE, AT_SIZE(offset, 4), value}, 0, NULL};
		keeps[23U + i] = (PartStep)R(offset, value);
	}
	for (uint32 i = 0; i < 4U; i++) {
		keeps_pi4[i] = (PartStep)W(PULL + 4U * i, i, "");
		keeps_pi4[4U + i] = (PartStep)R(PULL + 4U * i, i);
	}
	return part_check_main(&check, argc, argv);
}
