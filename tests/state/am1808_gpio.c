/* docs/design/state/am1808-gpio.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { READ, WRITE, DRIVE, ROUTE, WATCH, SAMPLE, STOP, START, PSC_RESET, SOFTWARE, RESET, RELEASE, NULL_WATCH, NULL_READ };
enum { N1 = 1, N2 = 2, N3 = 4, O2 = 8 };
enum { BANKS = 9, PAIRS = 5, PINS = 144, BASE = 0x1000, UP = 1, CODE = 2 };

static const AthrillDeviceModelOps *const model = &athrill_device_am1808_gpio_model;

static uint32 mask(unsigned q) { return q == 4 ? 0xffffU : UINT32_MAX; }
static uint32 bit(unsigned p) { return 1U << (p % 32); }

/* The connection keeps its own levels, including the last publication. */
typedef struct {
	AthrillDeviceGpioEdge driven;
	void *pin;
	unsigned number;
	std_bool line, published, watching, output, value;
} Link;

typedef struct {
	void *gpio;
	AthrillDeviceNode node;
	Link links[PINS];
	unsigned config, resolved, subscribed, read, pulls, irqs, calls, batches;
	unsigned levels, raw;
	std_bool fail_link, bad_pull;
} World;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static sint32 reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	world_of(context);
	if (index != 0) {
		return -1;
	}
	*address = BASE;
	*size = 0x1000;
	return 0;
}

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	World *w = world_of(context);
	if (strcmp(name, "athrill,pull-up") || index != 0 || !(w->config & UP)) {
		return -1;
	}
	*value = w->bad_pull ? 144 : 143;
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	World *w = world_of(context);
	if (name || index != w->irqs || index >= BANKS) {
		return -1;
	}
	w->irqs++;
	line->value = 42 + index;
	return 0;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	World *w = world_of(context);
	unsigned b = (unsigned)line.value - 42;
	if (b >= BANKS) {
		return -1;
	}
	w->calls++;
	if (high) {
		w->raw |= 1U << b;
		w->levels |= 1U << b;
	} else {
		w->levels &= ~(1U << b);
	}
	part_output('i', 2 * b + high);
	return 0;
}

static sint32 resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	World *w = world_of(context);
	unsigned p = spec->cells[0];
	if (spec->provider != w->node.id || spec->cell_count != 2 || spec->cells[1] || p >= PINS ||
			p != w->resolved || p != w->read || (w->fail_link && p == 1)) {
		return -1;
	}
	w->resolved++;
	line->value = p;
	return 0;
}

static sint32 subscribe(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge driven, void *pin)
{
	World *w = world_of(context);
	if (line.value >= w->resolved || line.value != w->subscribed || !driven) {
		return -1;
	}
	Link *l = &w->links[w->subscribed++];
	l->driven = driven;
	l->pin = pin;
	return 0;
}

static sint32 read_line(void *context, AthrillDeviceGpioLine line, std_bool *high)
{
	World *w = world_of(context);
	if (line.value >= w->subscribed || line.value != w->read) {
		return -1;
	}
	*high = w->links[w->read++].line;
	return 0;
}

static void drive(Link *l, std_bool high)
{
	if (l->line != high) {
		l->line = high;
		l->driven(l->pin, high);
	}
}

static sint32 pull(void *context, AthrillDeviceGpioLine line, std_bool high)
{
	World *w = world_of(context);
	if (line.value >= w->read || !high) {
		return -1;
	}
	w->pulls++;
	drive(&w->links[line.value], high);
	return 0;
}

static sint32 publish(void *context, const AthrillDeviceGpioLine *lines, uint32 count, uint32 values)
{
	World *w = world_of(context);
	if (!count || count > 32) {
		return -1;
	}
	w->batches++;
	for (unsigned i = 0; i < count; i++) {
		uint64 p = lines[i].value;
		if (p >= PINS || (i && p <= lines[i - 1].value)) {
			return -1;
		}
		Link *l = &w->links[p];
		l->line = (values >> i) & 1U;
		if (l->published != l->line) {
			l->published = l->line;
			part_output('e', 2 * p + l->line);
		}
		part_output('p', 2 * p + l->line);
	}
	return 0;
}

static void changed(void *context, std_bool output, std_bool value)
{
	Link *l = context;
	l->watching = TRUE;
	l->output = output;
	l->value = value;
	part_output('w', 4 * l->number + 2 * output + value);
}

static sint32 watch(World *w, unsigned p, std_bool null)
{
	return am1808_gpio_watch(w->gpio, p, null ? NULL : changed, p < PINS ? &w->links[p] : NULL);
}

static sint32 connect(World *w)
{
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .gpio_resolve = resolve,
		.gpio_subscribe = subscribe, .gpio_read = read_line, .gpio_drive = pull, .publish_gpio_outputs = publish
	};
	AthrillDeviceConnectArgs args = {&resources, w};
	return model->connect(w->gpio, &args);
}

static World *create(unsigned config)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.irq_set = irq
	};
	static const AthrillDeviceNodeOps node = {.struct_size = sizeof(node), .get_reg = reg, .get_u32 = property};
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	w->config = config;
	w->node = (AthrillDeviceNode){.path = "/gpio", .ops = &node, .context = w};
	for (unsigned p = 0; p < PINS; p++) {
		w->links[p].number = p;
	}
	AthrillDeviceCreateArgs args = {&target, w, &w->node};
	if (model->create(&args, &w->gpio) != 0) {
		part_fail("create");
	}
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = create(config);
	(void)restoring;
	if (connect(w) || model->reset(w->gpio) || w->irqs != BANKS || w->read != PINS ||
			w->pulls != (config & UP) || w->calls != BANKS + (config & UP) || w->levels || w->batches) {
		part_fail("connect or reset");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->gpio);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->gpio; }

static void carry(void *from, void *to)
{
	const World *a = from;
	World *b = to;
	b->levels = a->levels;
	b->raw = a->raw;
	for (unsigned p = 0; p < PINS; p++) {
		const Link *old = &a->links[p];
		Link *l = &b->links[p];
		if (old->watching && watch(b, p, FALSE)) {
			part_fail("watch on restore");
		}
		l->line = old->line;
		l->published = old->published;
		l->output = old->output;
		l->value = old->value;
	}
}

static uint64 apply(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0;
	unsigned p = (unsigned)e->a, size = (unsigned)(e->b >> 32);
	switch (e->op) {
	case READ:
	case NULL_READ:
		if (model->mmio->read(w->gpio, BASE + e->a, size, e->op == READ ? &value : NULL)) {
			return (uint64)-1;
		}
		return value;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->gpio, BASE + e->a, size, (uint32)e->b);
	case DRIVE:
		drive(&w->links[p], (std_bool)e->b);
		break;
	case WATCH:
	case NULL_WATCH:
		return (uint64)(int64_t)watch(w, p, e->op == NULL_WATCH);
	case SAMPLE: {
		AthrillDeviceTickResult tick = {0};
		if (model->tick(w->gpio, clock, &tick) || tick.contract != ATHRILL_DEVICE_TICK_NONE) {
			part_fail("tick");
		}
		break;
	}
	case RESET:
		return (uint64)(int64_t)model->reset(w->gpio);
	default:
		break;
	}
	return 0;
}

/* F, line by line */

#define LINES(X) X(J01) X(J02) X(Z01) X(Z02) X(Z03) X(A01) X(A02) X(R01) X(R02) X(R03) X(R04) X(R05) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) X(W09) X(W10) X(D01) X(D02) \
	X(G01) X(G02) X(G03) X(G04) X(P01) X(P02) X(I01) X(K01) X(K02) X(K03) X(K04)
PART_LINES(LINES);

typedef struct {
	uint32 dir, out, in, rise, fall, pend;
	uint32 seen, route, driven, ext, up, watching, line, published, delivered;
} Pair;

typedef struct {
	Pair pairs[PAIRS];
	uint32 en;
	unsigned known;
	std_bool run, code;
} F;

static uint32 drives(const Pair *a) { return ~a->dir & a->route; }
static uint32 pin(const Pair *a)
{
	uint32 d = drives(a);
	return (a->out & d) | (((a->ext & a->driven) | (a->up & ~a->driven)) & ~d);
}

static uint32 data(const F *f, const Pair *a)
{
	uint32 d = drives(a);
	return (a->out & d) | (((f->known & O2) ? a->in : a->seen) & ~d);
}

static void I(const F *f, unsigned q)
{
	for (unsigned b = 2 * q; b < 2 * q + 2 && b < BANKS; b++) {
		L(I01);
		uint32 bits = f->pairs[q].pend >> (16 * (b % 2));
		part_output('i', 2 * b + ((f->en & (1U << b)) && (bits & 0xffffU)));
	}
}

static void report(const Pair *a, unsigned p)
{
	std_bool output = (drives(a) & bit(p)) != 0;
	part_output('w', 4 * p + 2 * output + (output && (a->out & bit(p))));
}

static void K04_publish(F *f, unsigned q, uint32 changed)
{
	L(K04);
	Pair *a = &f->pairs[q];
	uint32 levels = data(f, a);
	for (unsigned p = q * 32; p < PINS && p < q * 32 + 32; p++) {
		if (changed & a->watching & bit(p)) {
			report(a, p);
		}
	}
	for (unsigned p = q * 32; p < PINS && p < q * 32 + 32; p++) {
		uint32 b = bit(p);
		if (changed & b) {
			unsigned level = (levels & b) != 0;
			if ((levels ^ a->published) & b) {
				part_output('e', 2 * p + level);
			}
			part_output('p', 2 * p + level);
		}
	}
	a->line = (a->line & ~changed) | (levels & changed);
	a->published = (a->published & ~changed) | (levels & changed);
}

static void K03_edges(F *f, unsigned q, uint32 old)
{
	L(K03);
	Pair *a = &f->pairs[q];
	uint32 now = data(f, a);
	if (f->run) {
		a->pend |= (a->rise & now & ~old) | (a->fall & old & ~now);
	}
	I(f, q);
}

static void changed_drives(F *f, unsigned q, const Pair *old)
{
	Pair *a = &f->pairs[q];
	uint32 changed = (drives(old) ^ drives(a)) | ((old->out ^ a->out) & drives(a));
	if (f->known & O2) {
		K04_publish(f, q, changed);
	} else {
		for (unsigned p = q * 32; p < PINS && p < q * 32 + 32; p++) {
			if (changed & bit(p)) {
				part_output('d', 3 * p + ((drives(a) & bit(p)) ? (a->out & bit(p)) != 0 : 2));
				if (a->watching & bit(p)) {
					report(a, p);
				}
			}
		}
	}
}

static void reset(F *f)
{
	L(Z01); f->en = 0;
	for (unsigned q = 0; q < PAIRS; q++) {
		Pair *a = &f->pairs[q], old = *a;
		a->dir = mask(q);
		a->out = a->rise = a->fall = a->pend = 0;
		L(Z02); a->seen = 0;
		I(f, q);
		changed_drives(f, q, &old);
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;
	*f = (F){.run = TRUE, .code = (config & CODE) != 0};
	L(J01);
	for (unsigned q = 0; q < PAIRS; q++) {
		f->pairs[q].dir = f->pairs[q].route = mask(q);
	}
	if (config & UP) {
		L(J02);
		Pair *a = &f->pairs[4];
		a->up = a->line = a->in = a->delivered = bit(143);
	}
	reset(f);
}

static uint32 read_word(const F *f, unsigned r)
{
	if (r == 0 || r == 8) {
		L(R01);
		return r == 0 ? 0x44830105 : f->en;
	}
	if (r < 0x10 || r >= 0xd8) {
		return 0;
	}
	const Pair *a = &f->pairs[(r - 0x10) / 0x28];
	switch ((r - 0x10) % 0x28) {
	case 0:
	case 0x10:
	case 0x24:
		L(R02);
		return r % 0x28 == 0x10 ? a->dir : r % 0x28 == 0x20 ? data(f, a) : a->pend;
	case 4:
	case 8:
	case 12:
		L(R03); return a->out;
	case 0x14:
	case 0x18:
		L(R04); return a->rise;
	default:
		L(R05); return a->fall;
	}
}

static void write_word(F *f, unsigned r, uint32 m, uint32 v)
{
	if (r == 8) {
		L(W01);
		f->en = ((f->en & ~m) | v) & 0x1ff;
		for (unsigned q = 0; q < PAIRS; q++) {
			I(f, q);
		}
		return;
	}
	if (r == 0) {
		L(W09); return;
	}
	if (r < 0x10 || r >= 0xd8) {
		return;
	}
	unsigned q = (r - 0x10) / 0x28, offset = (r - 0x10) % 0x28;
	Pair *a = &f->pairs[q], old = *a;
	m &= mask(q);
	if (offset >= 4 && offset <= 12) {
		if (f->known & N1) {
			L(K02);
		} else {
			m &= ~a->dir;
		}
	}
	v &= m;
	switch (offset) {
	case 0: L(W02); a->dir = (a->dir & ~m) | v; break;
	case 4: L(W03); a->out = (a->out & ~m) | v; break;
	case 8: L(W04); a->out |= v; break;
	case 12: L(W05); a->out &= ~v; break;
	case 0x14: L(W06); a->rise |= v; break;
	case 0x18: L(W06); a->rise &= ~v; break;
	case 0x1c: L(W07); a->fall |= v; break;
	case 0x20: L(W07); a->fall &= ~v; break;
	case 0x24: L(W08); a->pend &= ~v; break;
	default: L(W09); return;
	}
	L(W10);
	if (f->known & O2) {
		L(K02); K03_edges(f, q, data(f, &old));
	} else {
		I(f, q);
	}
	changed_drives(f, q, &old);
}

static void D(F *f, unsigned p, unsigned op, std_bool high)
{
	L(D01);
	unsigned q = p / 32;
	Pair *a = &f->pairs[q], old = *a;
	uint32 b = bit(p);
	if (op == ROUTE) {
		if (f->known & N3) {
			return;
		}
		a->route = (a->route & ~b) | (high ? b : 0);
	} else if (op == RELEASE) {
		a->driven &= ~b;
		if (f->known & O2) {
			return;		/* O3, no release callback */
		}
		a->in &= ~b;
	} else {
		a->driven |= b;
		a->ext = (a->ext & ~b) | (high ? b : 0);
		if (f->known & O2) {
			if (((a->line & b) != 0) == high) {
				return;
			}
			L(K01);
			a->line = (a->line & ~b) | (high ? b : 0);
		}
		a->in = (a->in & ~b) | (high ? b : 0);
		a->delivered = a->in;
	}
	if ((f->known & O2) && data(f, a) != data(f, &old)) {
		K03_edges(f, q, data(f, &old));
	}
	if (op == ROUTE) {
		changed_drives(f, q, &old);
	}
}

static void sample(F *f)
{
	if (!f->run) {
		L(G01); return;
	}
	if (f->known & O2) {
		return;
	}
	for (unsigned q = 0; q < PAIRS; q++) {
		Pair *a = &f->pairs[q];
		L(G02);
		uint32 now = pin(a), hit = (a->rise & now & ~a->seen) | (a->fall & a->seen & ~now);
		L(G03); a->seen = now; a->pend |= hit;
		L(G04); I(f, q);
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	unsigned p = (unsigned)e->a, size = (unsigned)(e->b >> 32);
	(void)clock;
	f->known = known | (f->code ? O2 : 0);
	switch (e->op) {
	case READ:
	case WRITE:
	case NULL_READ: {
		if (p >= 0x1000 || (size != 1 && size != 2 && size != 4) || (p & 3U) + size > 4 || e->op == NULL_READ) {
			L(A01); return (uint64)-1;
		}
		L(A02);
		unsigned shift = (p & 3U) * 8;
		uint32 m = UINT32_MAX >> (32 - 8 * size);
		if (e->op == READ) {
			return (read_word(f, p & ~3U) >> shift) & m;
		}
		write_word(f, p & ~3U, m << shift, (uint32)e->b << shift);
		break;
	}
	case WATCH:
	case NULL_WATCH:
		L(D02);
		if (p >= PINS || e->op == NULL_WATCH || (f->pairs[p / 32].watching & bit(p))) {
			return (uint64)-1;
		}
		f->pairs[p / 32].watching |= bit(p);
		report(&f->pairs[p / 32], p);
		break;
	case DRIVE:
	case RELEASE:
	case ROUTE:
		D(f, p, e->op, (std_bool)e->b);
		break;
	case SAMPLE:
		sample(f);
		break;
	case STOP:
	case START:
		L(P01);
		if (!(known & N2)) {
			f->run = e->op == START;
		}
		break;
	case PSC_RESET:
		L(P02);
		if (!(known & N2)) {
			reset(f);
			f->run = TRUE;
		}
		break;
	case SOFTWARE:
		L(Z03); break;
	case RESET:
		reset(f);
		break;
	}
	return 0;
}

static uint64 due(const void *context) { (void)context; return PART_NO_CLOCK; }

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (unsigned q = 0; q < PAIRS; q++) {
		const Pair *a = &f->pairs[q];
		part_x(to, "pairs.direction", a->dir);
		part_x(to, "pairs.output", a->out);
		part_x(to, "pairs.input", a->in);
		part_x(to, "pairs.rising", a->rise);
		part_x(to, "pairs.falling", a->fall);
		part_x(to, "pairs.status", a->pend);
	}
	part_x(to, "bank_enable", f->en);
}

#define UNCHECKED " accepted by the state function"
#define WORD(member, q) part_value(saved, "pairs." #member "[" #q "]")
static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)clock;
	PART_CHECK((WORD(direction, 4) | WORD(output, 4) | WORD(input, 4) | WORD(rising, 4) |
		WORD(falling, 4) | WORD(status, 4)) <= 0xffff && part_value(saved, "bank_enable") <= 0x1ff, "C01");
	static const char *const inputs[] = {"pairs.input[0]", "pairs.input[1]", "pairs.input[2]", "pairs.input[3]", "pairs.input[4]"};
	for (unsigned q = 0; q < PAIRS; q++) {
		const Pair *a = &f->pairs[q];
		PART_CHECK(!((part_value(saved, inputs[q]) ^ a->delivered) & a->dir), "C03" UNCHECKED);
	}
	/* C02 allows any status. C04 uses the one input word. */
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned ops[] = {READ, WRITE, WRITE, WRITE, WRITE, DRIVE, DRIVE, WATCH, ROUTE, SAMPLE, STOP, START,
		PSC_RESET, SOFTWARE, RESET, RELEASE, NULL_READ, NULL_WATCH};
	static const unsigned registers[] = {0, 4, 8, 0x10, 0x10, 0x14, 0x18, 0x1c, 0x20, 0x24, 0x28, 0x2c, 0x30, 0x34, 0xd8};
	static const unsigned sizes[] = {1, 2, 4, 4, 4, 4, 4, 4, 3};
	static const uint32 patterns[] = {0, 1, 0x10001, 0xffff, 0x80008000, UINT32_MAX};
	const F *f = context;
	unsigned p = part_random(random, PINS), op = PART_PICK(random, ops);
	if (part_random(random, 2)) {
		p = 32 * (p / 32) + part_random(random, 2) * 15;
	}
	if (part_random(random, 2)) {
		op = part_random(random, 2) ? DRIVE : WRITE;
	}
	if (op == DRIVE || op == ROUTE) {
		uint32 old = op == DRIVE ? f->pairs[p / 32].line : f->pairs[p / 32].route;
		return (PartEvent){op, p, !(old & bit(p))};
	}
	if (op != WRITE && op != READ && op != NULL_READ) {
		return (PartEvent){op, p, 0};
	}
	unsigned r = PART_PICK(random, registers), size = PART_PICK(random, sizes);
	if (r >= 0x10 && r < 0xd8) {
		r += 0x28 * (p / 32);
	}
	if (size != 4) {
		r += part_random(random, 4);
	}
	uint32 v = part_random(random, 2) ? PART_PICK(random, patterns) : part_random(random, UINT32_MAX);
	return (PartEvent){op, r, (uint64)size << 32 | v};
}

/* F01 to F18. i, w, p and d include the bank or pin number. */
#define R(r, v) {0, {READ, r, 4ULL << 32}, v, ""}
#define W(r, v) {0, {WRITE, r, 4ULL << 32 | (v)}, 0, NULL}
#define B(r, v) {0, {WRITE, r, 1ULL << 32 | (v)}, 0, NULL}
#define D(p, v) {0, {DRIVE, p, v}, 0, NULL}
#define G {0, {SAMPLE, 0, 0}, 0, NULL}
#define Z {0, {RESET, 0, 0}, 0, NULL}
#define A(p, v, out) {0, {WATCH, p, 0}, v, out}
#define I0 "i0 i2 i4 i6 i8 i10 i12 i14 i16"
#define I8 "i0 i2 i4 i6 i8 i10 i12 i14 i17"
#define I01 "i1 i3 i4 i6 i8 i10 i12 i14 i16"
#define F04 W(8, 3), W(0x24, 0x10001), W(0x2c, 0x10001), D(0, 1), D(16, 1), \
	{0, {SAMPLE, 0, 0}, 0, I01}, R(0x34, 0x10001), W(0x28, 1), W(0x30, 0x10000), \
	R(0x24, 0x10000), R(0x28, 0x10000), R(0x2c, 1), R(0x30, 1)
#define F06 W(8, 0x100), W(0xc4, 0x8000), W(0xcc, 0x8000), W(0xb0, 0xffff7fff), R(0xb0, 0x7fff), \
	W(0xb8, 0xffff8000), R(0xc0, 0x8000), {0, {SAMPLE, 0, 0}, 0, I8}, R(0xd4, 0x8000), \
	{0, {WRITE, 0xd4, 0x400008000ULL}, 0, "i16"}, W(0xbc, 0x8000), {0, {SAMPLE, 0, 0}, 0, I8}, R(0xd4, 0x8000)

static const PartStep f01[] = {R(0, 0x44830105), R(8, 0), R(0x10, 0xffffffff), R(0xb0, 0xffff),
	W(0, 0xffffffff), W(0xc0, 0xffffffff), R(0, 0x44830105), R(0xc0, 0)};
static const PartStep f02[] = {W(0x14, 3), W(0x18, 3), W(0x1c, 3), R(0x14, 0),
	{0, {WRITE, 0x10, 0x4fffffffeULL}, 0, "i0 i2 d0"}, {0, {WRITE, 0x14, 0x400000003ULL}, 0, "i0 i2 d1"},
	R(0x14, 1), R(0x18, 1), R(0x1c, 1), R(0x20, 1), {0, {WRITE, 0x1c, 0x400000001ULL}, 0, "i0 i2 d0"}};
static const PartStep f03[] = {G, R(0xc0, 0x8000), D(143, 0), G, R(0xc0, 0),
	{0, {WRITE, 0xb0, 0x400007fffULL}, 0, "i16 d429"}, {0, {WRITE, 0xb8, 0x400008000ULL}, 0, "i16 d430"},
	D(143, 1), G, R(0xc0, 0x8000), {0, {WRITE, 0xb0, 0x40000ffffULL}, 0, "i16 d431"}, G, R(0xc0, 0x8000), R(0xb4, 0x8000)};
static const PartStep f04[] = {F04};
static const PartStep f05[] = {F04, W(0x24, 2), D(1, 1), G, W(0x34, 1), R(0x34, 0x10002),
	{0, {WRITE, 0x34, 0x400010000ULL}, 0, "i1 i2"}, R(0x34, 2), {0, {WRITE, 0x34, 0x400000002ULL}, 0, "i0 i2"}, R(0x34, 0)};
static const PartStep f06[] = {F06};
static const PartStep f07[] = {W(0x4c, 1), D(32, 1), G, R(0x5c, 1),
	{0, {WRITE, 8, 0x400000004ULL}, 0, "i0 i2 i5 i6 i8 i10 i12 i14 i16"}, R(0x5c, 1),
	{0, {WRITE, 8, 0x400000000ULL}, 0, I0}, R(0x5c, 1),
	{0, {WRITE, 8, 0x400000004ULL}, 0, "i0 i2 i5 i6 i8 i10 i12 i14 i16"}, R(0x5c, 1)};
static const PartStep f08[] = {W(8, 1), W(0x24, 1), W(0x2c, 1), D(0, 1), D(0, 0), G, R(0x34, 0), W(0x34, 1),
	D(0, 1), G, R(0x34, 1), W(0x34, 1), D(0, 0), G, R(0x34, 1)};
static const PartStep f09[] = {F06, {0, {STOP, 0, 0}, 0, ""}, G, R(0xd4, 0x8000),
	{0, {START, 0, 0}, 0, ""}, G, R(0xd4, 0x8000), {0, {SOFTWARE, 0, 0}, 0, ""}, R(0xd4, 0x8000),
	{0, {PSC_RESET, 0, 0}, 0, "i0 i2 i4 i6 i8 i10 i12 i14 i16 d431"}, R(0xd4, 0)};
static const PartStep f10[] = {D(64, 0), W(0x60, 0xfffffffe), W(0x68, 1), R(0x70, 1),
	{0, {ROUTE, 64, 0}, 0, "d194"}, G, R(0x70, 0), R(0x64, 1), {0, {ROUTE, 64, 1}, 0, "d193"}, R(0x70, 1), R(0x64, 1)};
static const PartStep f11[] = {{0, {READ, 1, 1ULL << 32}, 1, ""}, R(4, 0), {0, {READ, 0xb2, 1ULL << 32}, 0, ""},
	B(9, 0xff), B(0x10, 0xfe), B(0x18, 1), R(8, 0x100), R(0x10, 0xfffffffe), R(0x20, 1),
	{0, {READ, 0x13, 2ULL << 32}, -1, ""}, {0, {WRITE, 0x10, 3ULL << 32}, -1, ""}, {0, {READ, 0x1000, 4ULL << 32}, -1, ""},
	{0, {NULL_READ, 0, 4ULL << 32}, -1, ""}};
static const PartStep f12[] = {G, R(0xc0, 0x8000), A(143, 0, "w572"), A(143, -1, ""), A(144, -1, ""),
	{0, {WRITE, 0xb0, 0x400007fffULL}, 0, "i16 w574 p286"}, {0, {WRITE, 0xb8, 0x400008000ULL}, 0, "i16 w575 e287 p287"},
	{0, {WRITE, 0xb0, 0x40000ffffULL}, 0, "i16 w572 p287"}};
static const PartStep f13[] = {W(0x14, 1), R(0x14, 0), Z, W(0x18, 1), R(0x1c, 0), W(0x10, 0xfffffffe), W(0x18, 1),
	W(0x10, 0xffffffff), W(0x1c, 1), R(0x14, 1)};
static const PartStep f14[] = {{0, {START, 0, 0}, 0, ""}, W(0x24, 1), {0, {STOP, 0, 0}, 0, ""}, D(0, 1), R(0x34, 0),
	{0, {START, 0, 0}, 0, ""}, G, R(0x34, 1), {0, {PSC_RESET, 0, 0}, 0, I0}, R(0x34, 0), R(0x24, 0)};
static const PartStep f15[] = {D(0, 0), W(0x10, 0xfffffffe), W(0x18, 1), D(0, 0), D(0, 1),
	{0, {WRITE, 0x10, 0x4ffffffffULL}, 0, "i0 i2 p1"}, R(0x34, 0), W(0x24, 1), W(0x2c, 1), W(8, 1),
	{0, {DRIVE, 0, 0}, 0, "i1 i2"}, R(0x34, 1)};
static const PartStep f16[] = {A(0, 0, "w0"), A(16, 0, "w64"), W(0x24, 0x10001), W(0x2c, 0x10001), W(8, 3),
	W(0x10, 0xfffefffe), {0, {WRITE, 0x18, 0x400010001ULL}, 0, "i1 i3 w3 w67 e1 p1 e33 p33"},
	{0, {WRITE, 0x34, 0x400010001ULL}, 0, "i0 i2"}};
static const PartStep f17[] = {{0, {NULL_WATCH, 1, 0}, -1, ""}, D(1, 0), A(1, 0, "w4"),
	{0, {WRITE, 0x10, 0x4fffffffdULL}, 0, "i0 i2 w6 p2"}, {0, {RESET, 0, 0}, 0, "i0 i2 w4 p2 i4 i6 i8 i10 i12 i14 i16"}};
static const PartStep f18[] = {W(0x10, 0xfffffffe), W(0x18, 1), B(0x15, 0xff), R(0x14, 1), R(0x20, 1), B(0x1c, 1),
	R(0x14, 0), R(0x20, 0)};

static const PartStep s01_steps[] = {D(143, 0), G, W(0xb0, 0x7fff), W(0xb8, 0x8000), W(0xb0, 0xffff), R(0xc0, 0),
	D(143, 1), G, R(0xc0, 0x8000), R(0xb4, 0x8000)};
static const PartStep s06_steps[] = {W(0x18, 1), W(0x10, 0xfffffffe), R(0x20, 0)};
static const PartStep s07_steps[] = {D(0, 1), G, W(0x10, 0xfffffffe), W(0x10, 0xffffffff), R(0x20, 1)};
static const PartStep s08_steps[] = {W(8, 3), W(0x24, 0x10001), W(0x10, 0xfffefffe), W(0x18, 0x10001),
	{0, {WRITE, 0x34, 0x400000001ULL}, 0, "i0 i3"}};
static const PartStep last_pair[] = {W(0xb0, 0), W(0xb8, 0xffffffff), W(0xb0, 0xffffffff), W(0xb0, 0), W(0xbc, 0xffffffff)};

/* First and last pins in every pair. Repeat with the two ends of each bank. */
#define ENDS(r, p, bits, dirs) W((r) + 0x14, bits), W((r) + 0x1c, bits), D(p, 1), D((p) + 15, 1), \
	G, W((r) + 0x24, bits), D(p, 0), D((p) + 15, 0), G, W((r) + 0x24, bits), W(r, dirs), \
	W((r) + 8, bits), W((r) + 0x24, bits), W((r) + 12, bits), D(p, 1), D((p) + 15, 1), W(r, 0xffffffff)
#define BOTH(r, p) ENDS(r, p, 0x8001, 0xffff7ffe), ENDS(r, (p) + 16, 0x80010000, 0x7ffeffff)
static const PartStep ends[] = {W(8, 0x1ff), BOTH(0x10, 0), BOTH(0x38, 32), BOTH(0x60, 64), BOTH(0x88, 96),
	ENDS(0xb0, 128, 0x8001, 0x7ffe)};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", UP, f03), PART_SCRIPT("F04", 0, f04),
	PART_SCRIPT("F05", 0, f05), PART_SCRIPT("F06", 0, f06), PART_SCRIPT("F07", 0, f07), PART_SCRIPT("F08", 0, f08),
	PART_SCRIPT("F09", 0, f09), PART_SCRIPT("F10", 0, f10), PART_SCRIPT("F11", 0, f11), PART_SCRIPT("F12", UP | CODE, f12),
	PART_SCRIPT("F13", 0, f13), PART_SCRIPT("F14", 0, f14), PART_SCRIPT("F15", CODE, f15), PART_SCRIPT("F16", CODE, f16),
	PART_SCRIPT("F17", CODE, f17), PART_SCRIPT("F18", 0, f18), PART_SCRIPT("S01", UP, s01_steps),
	PART_SCRIPT("S06", 0, s06_steps), PART_SCRIPT("S07", 0, s07_steps), PART_SCRIPT("S08", CODE, s08_steps),
	PART_SCRIPT("last pair", 0, last_pair), PART_SLOW_SCRIPT("each bank", 0, ends)
};

/* S01 to S08 */
#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01, last->op == WRITE && last->a == 0xb8 && (f->pairs[4].out & 0x8000) && !(f->pairs[4].in & 0x8000))
AT(s02, (f->en & 3) == 3 && (f->pairs[0].pend & 0x10001) == 0x10001 && (f->pairs[0].dir & 0x10001) == 0x10001)
AT(s03, !(f->en & 4) && (f->pairs[1].pend & 1))
AT(s04, last->op == WRITE && last->a == 0x34 && (f->pairs[0].in & f->pairs[0].fall & 1) && !(f->pairs[0].pend & 1))
AT(s05, last->op == WRITE && last->a == 0xb8 && (f->pairs[4].out & f->pairs[4].pend & 0x8000))
AT(s06, last->op == WRITE && last->a == 0x18 && (f->pairs[0].out & f->pairs[0].dir & 1))
AT(s07, (f->pairs[0].in & 1) && !((f->pairs[0].out | f->pairs[0].dir) & 1))
AT(s08, last->op == WRITE && last->a == 0x18 && (f->pairs[0].pend & 0x10001) == 0x10001 && !(f->pairs[0].dir & 0x10001))

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}
};

static const PartKnown known[] = {
	{"N1", "hakoniwalab/athrill-device#304"}, {"N2", "hakoniwalab/athrill-device#304"}, {"N3", "hakoniwalab/athrill-device#304"},
	{"O2", "immediate changes, K01-K04"}
};

static std_bool always(const void *context) { return context != NULL; }
static std_bool input(const void *context)
{
	const Pair *a = &((const F *)context)->pairs[0];
	return (a->dir & ~a->in) != 0;
}

#define TOP(member) {"C01", "pairs." #member "[4]", 0xffffffff, always}, {"C01", "pairs." #member "[4]", 0x10000, always}
static const PartBad bad[] = {
	TOP(direction), TOP(output), TOP(input), TOP(rising), TOP(falling), TOP(status),
	{"C01", "bank_enable", 0x200, always}, {"C01", "bank_enable", 0xffffffff, always},
	{"C03" UNCHECKED, "pairs.input[0]", 0xffffffff, input}
};

#define NO_HARM "no harm: the loops stop at pin 143 and bank 8. Keep the readback limit"
static const PartNeedless needless[] = {
	{"limit pairs.direction", NO_HARM}, {"limit pairs.output", NO_HARM}, {"limit pairs.input", NO_HARM},
	{"limit pairs.rising", NO_HARM}, {"limit pairs.falling", NO_HARM}, {"limit pairs.status", NO_HARM},
	{"limit bank_enable", NO_HARM}
};

/* F17, before there is an instance to save */
static void more(void)
{
	World *w = create(0);
	w->fail_link = TRUE;
	L(J01);
	if (connect(w) != -1 || w->read != 1) {
		part_fail("failed link");
	}
	close_world(w);
	w = create(UP);
	w->bad_pull = TRUE;
	L(J02);
	if (connect(w) != -1 || w->read != PINS || w->pulls) {
		part_fail("pull-up 144");
	}
	close_world(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1};
	static const PartStep begin[] = {W(0x18, 1), W(0x1c, 1), W(0x4c, 1), D(32, 1), W(8, 0x1ff),
		W(0x24, 0x10001), W(0x2c, 0x10001), D(0, 1), D(16, 1), W(0x34, 1), W(0x10, 0xfffefffe),
		W(0x18, 0x10001), W(0xc4, 0x8000), D(143, 0), W(0xb0, 0x7fff), W(0xb8, 0x8000)};
	static const char *const each[] = {"pairs.direction", "pairs.output", "pairs.input", "pairs.rising", "pairs.falling",
		"pairs.status", NULL};
	static const PartCheck check = {
		.name = "am1808-gpio", .configs = 2, .open = open_world, .close = close_world, .instance = instance,
		.model = apply, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {SAMPLE, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .begin = begin, .begin_count = PART_COUNT(begin),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless), .each = each, .more = more, .runs = 20, .steps = 100, .broken = 800
	};
	PartCheck with_state = check;
	with_state.state = model->state;
	return part_check_main(&with_state, argc, argv);
}
