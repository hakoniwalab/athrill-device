/* docs/design/state/stm32-gpio.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, RESET, READ, READ_NULL, WRITE, INPUT };
enum { MODER = 0, OTYPER = 4, OSPEEDR = 8, PUPDR = 12, IDR = 16, ODR = 20, BSRR = 24, LCKR = 28, AFRL = 32, AFRH = 36 };
enum { F7_A, F7_B, F7_C, H7_A, H7_B, H7_K, CONFIG_COUNT };
enum { N1 = 1, N2 = 2, PINS = 16 };

static const uint32 bases[] = {0x40020000, 0x40020400, 0x40020800, 0x58020000, 0x58020400, 0x58022800};

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_stm32_gpio_model;

typedef struct {
	uint32 base;
	void *port;
	std_bool running;
	unsigned resolved;
	unsigned failing;	/* the line that cannot be resolved, from 1 */
	struct { AthrillDeviceGpioEdge call; void *context; } inputs[PINS];
	AthrillDeviceNode node;
	AthrillDeviceTargetOps target;
	AthrillDeviceResourceOps resources;
} World;

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	part_touch();
	*value = ((World *)context)->base;
	return index == 0U && strcmp(name, "reg") == 0 ? 0 : -1;
}

static sint32 resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	World *w = context;
	part_touch();
	line->value = 100U + spec->cells[0];
	return spec->cells[0] != w->resolved++ || w->resolved == w->failing ? -1 : 0;
}

static sint32 subscribe(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge call, void *input)
{
	World *w = context;
	part_touch();
	w->inputs[line.value - 100U].call = call;
	w->inputs[line.value - 100U].context = input;
	return 0;
}

/* Whoever is told can read the port at once. */
static sint32 publish(void *context, const AthrillDeviceGpioLine *lines, uint32 count, uint32 values)
{
	World *w = context;
	uint64 idr = 0;
	part_output('n', count);
	for (uint32 i = 0; i < count; i++) {
		part_output((values >> i) & 1U ? 'h' : 'l', lines[i].value - 100U);
	}
	if (w->running) {
		(void)model->mmio->read(w->port, (uint64)w->base + IDR, 4, &idr);
		part_output('i', idr);
	}
	return 0;
}

static World *create_world(uint32 base)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = get_u32 };
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->base = base;
	w->node = (AthrillDeviceNode){ .path = "/gpio", .ops = &node, .context = w };
	w->target = (AthrillDeviceTargetOps){ .struct_size = sizeof(w->target) };
	w->resources = (AthrillDeviceResourceOps){
		.struct_size = sizeof(w->resources), .gpio_resolve = resolve, .gpio_subscribe = subscribe,
		.publish_gpio_outputs = publish
	};
	return w;
}

static sint32 connect(World *w)
{
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs args = {&w->resources, w};
	return model->create(&create, &w->port) != 0 ? -1 : model->connect(w->port, &args);
}

static void *open_world(unsigned config, std_bool restoring)
{
	(void)restoring;
	World *w = create_world(bases[config]);
	if (model->validate(&w->node, NULL, 0) != 0 || connect(w) != 0 || model->reset(w->port) != 0) {
		part_fail("cannot create the port");
	}
	w->running = TRUE;
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->port);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->port; }

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 address = w->base + offset_of(e), slot = 0;
	AthrillDeviceTickResult result = {0};
	switch (e->op) {
	case TICK:
		if (model->tick(w->port, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_NONE || !result.can_skip) {
			part_fail("the tick does something");
		}
		return result.next_event_interval;
	case RESET:
		return (uint64)(int64_t)model->reset(w->port);
	case READ:
	case READ_NULL:
		return model->mmio->read(w->port, address, size_of(e), e->op == READ ? &slot : NULL) == 0 ? slot : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->port, address, size_of(e), e->b);
	default:
		w->inputs[e->a].call(w->inputs[e->a].context, e->b != 0U);
		return 0;
	}
}

/* F */

#define LINES(X) X(Z01) X(Z02) X(Z03) X(Z04) X(I01) X(A01) X(A02) X(A03) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) X(W09) X(W10) X(W11) X(W12) X(W13) X(W14) \
	X(Q01) X(Q02) X(Q03) X(Q04) X(N01)
PART_LINES(LINES);

typedef struct {
	unsigned config;
	std_bool fresh;
	uint32 mode, kind, speed, pull, lock, out, in;
	uint32 af[2];
} F;

static unsigned mode_of(const F *f, unsigned n) { return (f->mode >> (2U * n)) & 3U; }

static uint32 drives(const F *f)
{
	uint32 pins = 0;
	for (unsigned n = 0; n < PINS; n++) {
		pins |= (uint32)(mode_of(f, n) == 1U) << n;
	}
	return pins;
}

static uint32 pin(const F *f, unsigned n) { return ((mode_of(f, n) == 1U ? f->out : f->in) >> n) & 1U; }

static uint32 idr(const F *f)
{
	uint32 word = 0;
	for (unsigned n = 0; n < PINS; n++) {
		word |= (mode_of(f, n) == 3U ? 0U : pin(f, n)) << n;
	}
	return word;
}

static void tell(const F *f, uint32 pins)
{
	unsigned count = 0;
	for (unsigned n = 0; n < PINS; n++) {
		count += (pins >> n) & 1U;
	}
	if (count == 0U) {
		return;
	}
	L(N01);
	part_output('n', count);
	for (unsigned n = 0; n < PINS; n++) {
		if ((pins >> n) & 1U) {
			part_output(pin(f, n) ? 'h' : 'l', n);
		}
	}
	part_output('i', idr(f));
}

static void rows(F *f, unsigned known)
{
	static const uint32 modes[] = {0xa8000000, 0x280, 0, 0xabffffff, 0xfffffebf, 0xffffffff};
	unsigned port = f->config % 3U;
	f->mode = modes[known & N1 ? port : f->config];
	f->speed = port == 0U && !(known & N2) ? 0x0c000000 : port == 1U ? 0xc0 : 0;
	f->pull = port == 0U ? 0x64000000 : port == 1U ? 0x100 : 0;
	f->kind = f->out = f->lock = f->af[0] = f->af[1] = 0;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	f->fresh = TRUE;
}

static uint32 *word_at(F *f, uint32 r)
{
	switch (r) {
	case MODER: return &f->mode;
	case OTYPER: return &f->kind;
	case OSPEEDR: return &f->speed;
	case PUPDR: return &f->pull;
	case ODR: return &f->out;
	case LCKR: return &f->lock;
	case AFRL: return &f->af[0];
	case AFRH: return &f->af[1];
	default: return NULL;
	}
}

static void write(F *f, uint32 r, uint32 v, uint32 lanes)
{
	uint32 drove = drives(f), had = f->out;
	uint32 *word = word_at(f, r);
	if (word != NULL) {
		*word = (*word & ~lanes) | v;
	}
	switch (r) {
	case MODER:
		L(W01);
		L(W14);
		tell(f, drove ^ drives(f));
		return;
	case OTYPER: L(W02); return;
	case OSPEEDR: L(W03); return;
	case PUPDR: L(W04); return;
	case IDR: L(W05); return;
	case ODR:
		L(W06);
		f->out &= 0xffffU;
		break;
	case BSRR:
		L(W07);
		L(W08);
		f->out = (f->out & ~(v >> 16)) | (v & 0xffffU);
		break;
	case LCKR: L(W09); return;
	case AFRL: L(W10); return;
	case AFRH: L(W11); return;
	default: L(W12); return;
	}
	L(W13);
	tell(f, (had ^ f->out) & drove);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	if (f->fresh) {	/* only here is known what the code does */
		L(Z01);
		rows(f, known);
		f->fresh = FALSE;
	}
	uint32 drove = drives(f);
	(void)clock;
	switch (e->op) {
	case TICK:
		L(Z04);
		return UINT64_MAX;
	case RESET:
		L(Z02);
		rows(f, known);
		L(Z03);
		tell(f, drove);
		return 0;
	case INPUT:
		L(I01);
		f->in = (f->in & ~(1U << e->a)) | (uint32)(e->b != 0U) << e->a;
		return 0;
	default:
		break;
	}
	uint64 offset = offset_of(e);
	uint32 size = size_of(e);
	L(A01);
	if (offset >= 0x400U || (size != 1U && size != 2U && size != 4U) || e->op == READ_NULL) {
		return UINT64_MAX;
	}
	L(A02);
	uint32 r = (uint32)offset & ~3U, shift = 8U * ((uint32)offset & 3U);
	uint32 lanes = (uint32)((((uint64)1 << (8U * size)) - 1U) << shift);
	if (e->op == WRITE) {
		L(A03);
		write(f, r, ((uint32)e->b << shift) & lanes, lanes);
		return 0;
	}
	uint32 y = 0;
	if (r == IDR) {
		L(Q01);
		y = idr(f);
	} else if (word_at(f, r) == NULL) {
		L(Q02);
	} else {
		L(Q03);
		y = *word_at(f, r);
	}
	L(Q04);
	return y >> shift;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	const uint32 words[] = {f->mode, f->kind, f->speed, f->pull, f->out, f->lock, f->af[0], f->af[1]};
	for (size_t i = 0; i < PART_COUNT(words); i++) {
		part_x(to, "gpio.regs", words[i]);
	}
	part_x(to, "gpio.inputs", f->in);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	(void)clock;
	PART_CHECK(part_value(saved, "gpio.regs[4]") <= 0xffffU && part_value(saved, "gpio.inputs") <= 0xffffU, "C01");
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 offsets[] = {MODER, MODER, OTYPER, OSPEEDR, PUPDR, IDR, IDR, ODR, ODR, ODR, BSRR, BSRR, BSRR, LCKR,
		AFRL, AFRH, 0x28, 0x3fc};
	static const uint32 odd[] = {0x400, (uint32)-4, 0x3ff};
	static const uint32 sizes[] = {4, 4, 4, 4, 2, 1, 1, 3, 0, 8};
	(void)context;
	uint32 kind = part_random(r, 40);
	if (kind == 0U) {
		return (PartEvent){RESET, 0, 0};
	}
	if (kind == 1U) {
		return (PartEvent){TICK, 0, 0};
	}
	if (kind < 12U) {
		uint32 pin = part_random(r, PINS);
		return (PartEvent){INPUT, pin, part_random(r, 2)};
	}
	uint32 offset;
	if (part_random(r, 20)) {
		offset = PART_PICK(r, offsets);
		offset += part_random(r, 3) ? 0U : part_random(r, 4);
	} else {
		offset = PART_PICK(r, odd);
	}
	uint64 at = AT_SIZE(offset, PART_PICK(r, sizes));
	if (kind < 24U) {
		return (PartEvent){part_random(r, 10) ? READ : READ_NULL, at, 0};
	}
	uint64 value = part_random(r, UINT32_MAX);
	return (PartEvent){WRITE, at, value >> part_random(r, 24)};
}

/* The table of the specification */

#define W(offset, value, told) {1, {WRITE, AT_SIZE(offset, 4), value}, 0, told}
#define WS(offset, size, value, told) {1, {WRITE, AT_SIZE(offset, size), value}, 0, told}
#define R(offset, value) {1, {READ, AT_SIZE(offset, 4), 0}, value, ""}
#define IN(pin, level) {1, {INPUT, pin, level}, 0, ""}
#define RESET_TELLS(told) {1, {RESET, 0, 0}, 0, told}
#define BAD(op, offset, size) {1, {op, AT_SIZE(offset, size), 1}, -1, ""}
#define ROW(mode, speed, pull) R(MODER, mode), R(OTYPER, 0), R(OSPEEDR, speed), R(PUPDR, pull), R(ODR, 0), R(BSRR, 0), \
	R(LCKR, 0), R(AFRL, 0), R(AFRH, 0)
#define F01(mode, speed, pull) ROW(mode, speed, pull), W(MODER, 0x5555aaaa, NULL), W(OTYPER, ~0U, ""), W(OSPEEDR, ~0U, ""), \
	W(PUPDR, ~0U, ""), W(ODR, ~0U, NULL), W(LCKR, ~0U, ""), W(AFRL, ~0U, ""), W(AFRH, ~0U, ""), \
	RESET_TELLS("n8 l8 l9 l10 l11 l12 l13 l14 l15 i0"), ROW(mode, speed, pull), {1, {TICK, 0, 0}, -1, ""}

static const PartStep f01_a[] = {F01(0xa8000000, 0x0c000000, 0x64000000)};
static const PartStep f01_b[] = {F01(0x280, 0xc0, 0x100)};
static const PartStep f01_c[] = {F01(0, 0, 0)};
static const PartStep f01_h7_a[] = {F01(0xabffffff, 0x0c000000, 0x64000000)};
static const PartStep f01_h7_b[] = {F01(0xfffffebf, 0xc0, 0x100)};
static const PartStep f01_h7_k[] = {F01(0xffffffff, 0, 0)};
static const PartStep f02[] = {IN(3, 1), IN(11, 1), R(IDR, 0x808), RESET_TELLS(""), R(IDR, 0x808), W(MODER, 0x40, "n1 l3 i2048"), R(IDR, 0x800)};
static const PartStep f02_h7[] = {IN(3, 1), IN(11, 1), R(IDR, 0), RESET_TELLS(""), R(IDR, 0), W(MODER, 0, ""), R(IDR, 0x808)};
static const PartStep f03[] = {
	W(ODR, 8, ""), W(IDR, 8, ""), R(ODR, 8), R(IDR, 0), W(MODER, 0x40, "n1 h3 i8"), R(IDR, 8), W(MODER, 0x40, "")
};
static const PartStep f04[] = {
	W(MODER, 0x55, "n4 l0 l1 l2 l3 i0"), W(ODR, 5, "n2 h0 h2 i5"), W(BSRR, 0x00070006, "n2 l0 h1 i6"), R(ODR, 6), R(BSRR, 0),
	W(BSRR, 0x00070006, ""), W(BSRR, 0x00040000, "n1 l2 i2")
};
static const PartStep f05[] = {
	W(MODER, 0x40000000, "n1 l15 i0"), W(BSRR, 0x80008000, "n1 h15 i32768"), W(BSRR, 0x80008000, ""),
	W(BSRR, 0x80000000, "n1 l15 i0")
};
static const PartStep f06[] = {
	W(OTYPER, 1, ""), W(OSPEEDR, 3, ""), W(PUPDR, 9, ""), R(OTYPER, 1), R(OSPEEDR, 3), R(PUPDR, 9), IN(1, 1), R(IDR, 2),
	W(ODR, 1, ""), R(IDR, 2), W(MODER, 1, "n1 h0 i3"), R(IDR, 3)
};
static const PartStep f07[] = {
	W(LCKR, 0x10001, ""), W(LCKR, 1, ""), W(LCKR, 0x10001, ""), R(LCKR, 0x10001), R(LCKR, 0x10001),
	W(MODER, 1, "n1 l0 i0"), W(LCKR, 0, ""), R(LCKR, 0)
};
static const PartStep f08[] = {
	W(AFRL, 0x70000000, ""), W(AFRH, 9, ""), W(MODER, 0x28000, ""), IN(7, 1), IN(8, 1), R(AFRL, 0x70000000), R(AFRH, 9),
	R(IDR, 0x180), W(MODER, 0x38000, ""), R(IDR, 0x80)
};
static const PartStep f09[] = {
	W(MODER, 4, "n1 l1 i0"), IN(1, 1), R(IDR, 0), W(MODER, 0, "n1 h1 i2"), R(IDR, 2), IN(1, 0), R(IDR, 0)
};
static const PartStep f10[] = {
	W(MODER, 1, "n1 l0 i0"), IN(5, 1), W(ODR, 1, "n1 h0 i33"), R(IDR, 0x21), IN(5, 0), R(IDR, 1)
};
static const PartStep f11[] = {
	W(MODER, 1, "n1 l0 i0"), W(ODR, 1, "n1 h0 i1"), RESET_TELLS("n1 l0 i0"), R(ODR, 0), IN(0, 1), W(MODER, 1, "n1 l0 i0"),
	RESET_TELLS("n1 h0 i1"), RESET_TELLS("")
};
static const PartStep f12[] = {
	BAD(READ, MODER, 3), BAD(READ, MODER, 0), BAD(READ_NULL, MODER, 4), BAD(READ, 0x400, 4), BAD(READ, -4, 4),
	BAD(WRITE, MODER, 3), BAD(WRITE, MODER, 8), BAD(WRITE, 0x400, 4), BAD(WRITE, -4, 4), R(MODER, 0),
	W(OTYPER, 0x12345678, ""), WS(5, 1, 0xab, ""), R(OTYPER, 0x1234ab78), {1, {READ, AT_SIZE(5, 1), 0}, 0x1234ab, ""},
	W(LCKR, 0x80000001, ""), R(LCKR, 0x80000001), W(0x28, 1, ""), R(0x28, 0), W(0x3fc, 1, ""), R(0x3fc, 0)
};
static const PartStep f13[] = {
	W(ODR, 0x1234, ""), WS(0x15, 1, 0x56, ""), R(ODR, 0x5634), WS(0x1a, 2, 0x10, ""), R(ODR, 0x5624),
	WS(0x17, 2, 0xabcd, ""), R(ODR, 0x5624), W(ODR, 0xffff0001, ""), R(ODR, 1)
};
static const PartStep settings[] = {W(MODER, 0x5555, NULL), IN(2, 1), IN(9, 1), W(AFRL, 0x12345678, ""), W(AFRH, 0x9abcdef0, ""),
	W(OTYPER, 0x8001, ""), W(OSPEEDR, 0xc0000003, ""), W(PUPDR, 0x40000001, ""), W(ODR, 0x8001, NULL), R(IDR, 0x201)};

static const PartScript scripts[] = {
	PART_SCRIPT("F01 A", F7_A, f01_a), PART_SCRIPT("F01 B", F7_B, f01_b), PART_SCRIPT("F01 C", F7_C, f01_c),
	PART_SCRIPT("F01 H7 A", H7_A, f01_h7_a), PART_SCRIPT("F01 H7 B", H7_B, f01_h7_b), PART_SCRIPT("F01 H7 K", H7_K, f01_h7_k),
	PART_SCRIPT("F02", F7_C, f02), PART_SCRIPT("F02 H7", H7_K, f02_h7), PART_SCRIPT("F03", F7_C, f03),
	PART_SCRIPT("F04", F7_C, f04), PART_SCRIPT("F05", F7_C, f05), PART_SCRIPT("F06", F7_C, f06),
	PART_SCRIPT("F07", F7_C, f07), PART_SCRIPT("F08", F7_C, f08), PART_SCRIPT("F09", F7_C, f09),
	PART_SCRIPT("F10", F7_C, f10), PART_SCRIPT("F11", F7_C, f11), PART_SCRIPT("F12", F7_C, f12),
	PART_SCRIPT("F13", F7_C, f13), PART_SCRIPT("settings", F7_C, settings)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
#define WROTE(offset) (last->op == WRITE && last->a == AT_SIZE(offset, 4))
AT(s01, WROTE(ODR) && (f->out & ~drives(f)) != 0)
AT(s02, WROTE(BSRR) && drives(f) != 0 && last->b >> 16 != 0)
AT(s03, f->kind != 0 && f->speed != 0 && f->pull != 0)
AT(s04, WROTE(LCKR) && f->lock != 0)
AT(s05, f->af[0] != 0 && f->af[1] != 0 && (f->mode & 0xaaaaaaaaU & ~(f->mode << 1)) != 0)
AT(s06, last->op == INPUT && ((f->in ^ f->out) & drives(f)) != 0)
AT(s07, last->op == RESET && f->in != 0)
AT(s08, f->kind >> 16 != 0 || f->lock >> 17 != 0)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}
};

static const PartKnown known[] = {{"N1", "#283"}, {"N2", "#326"}};

/* Z01: what a start refuses */
static void more(void)
{
	static const uint32 wrong[] = {0x4001fc00, 0x40020200, 0x40022c00, 0x5801fc00, 0x58022c00};
	char error[64];
	for (size_t i = 0; i < PART_COUNT(wrong); i++) {
		World *w = create_world(wrong[i]);
		if (model->validate(&w->node, error, sizeof(error)) == 0) {
			part_fail("0x%x is taken as a port", (unsigned)wrong[i]);
		}
		free(w);
	}
	World *silent = create_world(bases[F7_C]);
	silent->resources.publish_gpio_outputs = NULL;
	World *unlinked = create_world(bases[F7_C]);
	unlinked->failing = PINS;
	if (connect(silent) == 0 || connect(unlinked) == 0) {
		part_fail("a port without its lines starts");
	}
	close_world(silent);
	close_world(unlinked);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 100};
	static const char *const each[] = {"gpio.regs", NULL};
	const PartCheck check = {
		.name = "stm32-gpio", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .more = more,
		.each = each
	};
	return part_check_main(&check, argc, argv);
}
