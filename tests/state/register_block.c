/* docs/design/state/register-block.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { READ, WRITE, RESET, SELECT, FAIL, NULL_READ, LINKS };
enum { N1 = 1 };
enum { INIT, COPY, FOLLOW, CLEAR, SET, INVERT, RANDOM, SEED, ADC, LISTS };
enum { PLAIN, F01, F02, F03, F04, F05, USB, DMA, F07, F08, H7, NO_LADDER, F10, F12, F13, LIMITS, IRQ33, F18,
	ALL_ONES, LONG, CONFIGS };

static const AthrillDeviceModelOps *const model = &athrill_device_register_block_model;

/* P */
typedef struct {
	const uint32 *cells;
	unsigned count;
} List;

typedef struct {
	uint32 offset, size;
} Window;

typedef struct {
	uint64 base;
	Window win[5];
	unsigned windows, irqs;
	List lists[LISTS];
	std_bool selector;
} P;

static const char *const names[] = {
	"athrill,reset-values", "athrill,read-copy", "athrill,read-follow", "athrill,read-clear", "athrill,read-set",
	"athrill,read-invert", "athrill,read-random", "athrill,random-seed", "athrill,adc-channel-values"
};
static const unsigned widths[] = {2, 5, 4, 2, 2, 2, 1, 1, 3};

/* The node owns these lists for the life of a part. */
static const uint32 first[] = {0x100, 0x12345678};
static const uint32 copy2[] = {4, 0, 1, 3, 4};
static const uint32 copy3[] = {4, 0, 0, 2, 0};
static const uint32 follow3[] = {8, 4, 0x1f, 2, 8, 0, 2, UINT32_MAX};
static const uint32 copy4[] = {4, 0, 0, 2, 2};
static const uint32 follow4[] = {4, 0, 1, 4};
static const uint32 clear4[] = {4, 0x18}, set4[] = {4, 0x10}, invert4[] = {4, 0x14};
static const uint32 clear5[] = {0, UINT32_MAX}, copy5[] = {0x100, 0, 8, 8, 16};
static const uint32 usb[] = {4, 1};
static const uint32 dma_clear[] = {0, UINT32_MAX, 4, UINT32_MAX, 0x100, UINT32_MAX, 0x120, UINT32_MAX};
static const uint32 dma_set[] = {0, 0x40003b00, 4, 0x212};
static const uint32 draws[] = {0, 4}, zero[] = {0}, ones[] = {UINT32_MAX};
static const uint32 follow_h7[] = {0, 8, 1, 0, 0, 8, 4, 0, 0, 8, 4, 1};
static const uint32 clear_h7[] = {8, 0x80000002, 0x40, UINT32_MAX};
static const uint32 adc[] = {14, 0x1234, 0x5678, 15, 0xabcd, 0xef01};
static const uint32 init12[] = {0, 1, 0, 5}, copy12[] = {4, 0, 0, 32, 0, 4, 0, 1, 2, 0};
static const uint32 follow12[] = {8, 0x80, 0xff, 1}, draw13[] = {0x40, 0x40};
static const uint32 init18[] = {0, 0x11223344, 3, 0x12345678, 0x1f, 0};

#define LIST(a) (List){a, PART_COUNT(a)}
static P parameters(unsigned config)
{
	static const uint32 rules[65] = {0}, resets[130] = {0}, triples[63] = {0};
	P p = {.base = 0x1000, .win = {{0, 0x20}, {0x100, 0x20}}, .windows = 2};
	switch (config) {
	case LONG: p.win[0].size = 0x44; break;
	case F01: p.lists[INIT] = LIST(first); break;
	case F02: p.lists[COPY] = LIST(copy2); break;
	case F03: p.lists[COPY] = LIST(copy3); p.lists[FOLLOW] = LIST(follow3); break;
	case F04:
		p.lists[COPY] = LIST(copy4);
		p.lists[FOLLOW] = LIST(follow4);
		p.lists[CLEAR] = LIST(clear4);
		p.lists[SET] = LIST(set4);
		p.lists[INVERT] = LIST(invert4);
		break;
	case F05: p.lists[CLEAR] = LIST(clear5); p.lists[COPY] = LIST(copy5); break;
	case USB:
		p.base = 0x01e00000;
		p.windows = 1;
		p.irqs = 1;
		p.lists[CLEAR] = LIST(usb);
		break;
	case DMA:
		p.base = 0x01c08000;
		p.win[1].size = 0x24;
		p.irqs = 1;
		p.lists[CLEAR] = LIST(dma_clear);
		p.lists[SET] = LIST(dma_set);
		break;
	case F07: p.lists[RANDOM] = LIST(draws); break;
	case F08: p.lists[RANDOM] = LIST(zero); p.lists[SEED] = LIST(zero); break;
	case H7:
	case NO_LADDER:
	case F13:
	case ALL_ONES:
		p.win[0].size = 0x44;
		p.lists[FOLLOW] = LIST(follow_h7);
		p.lists[CLEAR] = LIST(clear_h7);
		if (config != NO_LADDER) {
			p.selector = TRUE;
			p.lists[ADC] = LIST(adc);
		}
		if (config == F13) {
			p.lists[SEED] = LIST(zero);
			p.lists[RANDOM] = LIST(draw13);
		}
		if (config == ALL_ONES) {
			p.lists[SEED] = LIST(ones);
			p.lists[COPY] = LIST(copy2);
			p.lists[SET] = LIST(set4);
			p.lists[INVERT] = LIST(invert4);
			p.lists[RANDOM] = LIST(draws);
		}
		break;
	case F10: p.lists[FOLLOW] = LIST(follow4); break;
	case F12: p.lists[INIT] = LIST(init12); p.lists[COPY] = LIST(copy12); p.lists[FOLLOW] = LIST(follow12); break;
	case LIMITS:
		p.windows = 4;
		for (unsigned i = 0; i < 4; i++) {
			p.win[i] = (Window){0x100 * i, 4};
		}
		p.lists[RANDOM] = (List){rules, 64};
		p.lists[INIT] = (List){resets, 128};
		p.lists[ADC] = (List){triples, 60};
		p.selector = TRUE;
		p.irqs = 2;
		break;
	case IRQ33: p.irqs = 33; break;
	case F18: p.lists[INIT] = LIST(init18); break;
	default: break;
	}
	return p;
}

/* The node, its selector and the target */
typedef struct {
	P p;
	void *block;
	AthrillDeviceNode node;
	unsigned config, windows, links, queries, selectors, reads, batches;
	std_bool high, fail;
} World;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static sint32 reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	World *w = world_of(context);
	if (index >= w->p.windows || index != w->windows) {
		return -1;
	}
	w->windows++;
	*address = w->p.base + w->p.win[index].offset;
	*size = w->p.win[index].size;
	return 0;
}

static List property_of(const World *w, const char *name)
{
	for (unsigned i = 0; i < LISTS; i++) {
		if (!strcmp(name, names[i])) {
			return w->p.lists[i];
		}
	}
	return (List){0};
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	List a = property_of(world_of(context), name);
	if (!a.count) {
		return -1;
	}
	*data = a.cells;
	*size = a.count * sizeof(uint32);
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	List a = property_of(world_of(context), name);
	if (index >= a.count) {
		return -1;
	}
	*value = a.cells[index];
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	World *w = world_of(context);
	w->queries++;
	if (name || index >= w->p.irqs || index != w->links) {
		return -1;
	}
	w->links++;
	line->value = w->config == DMA ? 13 : w->config == USB ? 58 : index;
	return 0;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	world_of(context);
	part_output('i', 2 * line.value + level);
	part_fail("IRQ call");
	return -1;
}

static sint32 selector(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	World *w = world_of(context);
	if (strcmp(name, "athrill,adc-select-gpios") || index || !w->p.selector) {
		return -1;
	}
	w->selectors++;
	line->value = 7;
	return 0;
}

static sint32 read_gpio(void *context, AthrillDeviceGpioLine line, std_bool *high)
{
	World *w = world_of(context);
	w->reads++;
	if (line.value != 7 || w->fail) {
		part_output('g', 2);
		return -1;
	}
	*high = w->high;
	part_output('g', w->high);
	return 0;
}

static void batch(void *context)
{
	world_of(context)->batches++;
	part_output('b', 0);
}

static sint32 setup(World *w, std_bool hook)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.end_batch = batch, .irq_set = irq
	};
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = reg, .get_property = property, .get_u32 = get_u32
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_gpio = selector, .gpio_read = read_gpio, .get_interrupt = interrupt
	};
	static const AthrillDeviceResourceOps no_read = {
		.struct_size = sizeof(no_read), .get_gpio = selector, .get_interrupt = interrupt
	};
	w->node = (AthrillDeviceNode){.path = "/block", .ops = &node, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {hook ? &resources : &no_read, w};
	if (model->create(&create, &w->block)) {
		return -1;
	}
	return model->connect(w->block, &connect);
}

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	w->p = parameters(config);
	w->config = config;
	(void)restoring;
	if (setup(w, TRUE) || model->reset(w->block) || w->windows != w->p.windows ||
			w->selectors != (unsigned)w->p.selector || w->reads || w->batches ||
			w->queries != w->links + (w->links < 32)) {
		part_fail("connect or reset");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->block);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->block; }

static void carry(void *from, void *to)
{
	World *a = from, *b = to;
	b->high = a->high;
	b->fail = a->fail;
}

static uint64 apply(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0, address = w->p.base + e->a;
	uint32 size = (uint32)(e->b >> 32);
	(void)clock;
	switch (e->op) {
	case READ:
	case NULL_READ:
		if (model->mmio->read(w->block, address, size, e->op == READ ? &value : NULL)) {
			return (uint64)-1;
		}
		return value;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->block, address, size, (uint32)e->b);
	case RESET:
		return (uint64)(int64_t)model->reset(w->block);
	case SELECT:
		w->high = (std_bool)e->a;
		w->fail = FALSE;
		break;
	case FAIL:
		w->fail = TRUE;
		break;
	case LINKS:
		return w->links;
	}
	return 0;
}

/* F, line by line */

#define LINES(X) X(J01) X(J02) X(J03) X(J04) X(Z01) X(Z02) X(A01) X(W01) X(W02) \
	X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) X(R07) X(R08) X(R09)
PART_LINES(LINES);

typedef struct {
	P p;
	uint8 store[0x64];
	uint32 x;
	std_bool high, fail;
	unsigned config, draws, events;
} F;

static uint8 *bytes(F *f, uint32 offset, unsigned size)
{
	unsigned at = 0;
	for (unsigned i = 0; i < f->p.windows; i++) {
		Window w = f->p.win[i];
		if (offset >= w.offset && (uint64)offset + size <= (uint64)w.offset + w.size) {
			return f->store + at + (offset - w.offset);
		}
		at += w.size;
	}
	return NULL;
}

static uint32 stored(F *f, uint32 offset)
{
	const uint8 *b = bytes(f, offset & ~3U, 4);
	uint32 word = 0;
	if (b) {
		for (unsigned i = 0; i < 4; i++) {
			word |= (uint32)b[i] << (8 * i);
		}
	}
	return word;
}

static void put(uint8 *b, unsigned size, uint32 value)
{
	for (unsigned i = 0; i < size; i++) {
		b[i] = (uint8)(value >> (8 * i));
	}
}

static void Z(F *f)
{
	L(Z01);
	memset(f->store, 0, sizeof(f->store));
	List a = f->p.lists[INIT];
	for (unsigned i = 0; i < a.count; i += 2) {
		uint8 *b = bytes(f, a.cells[i], 4);
		if (b) {
			put(b, 4, a.cells[i + 1]);
		}
	}
	L(Z02);
	f->x = f->p.lists[SEED].count ? f->p.lists[SEED].cells[0] : 0x7436c001;
	f->draws = 0;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	*f = (F){.config = config, .p = parameters(config)};
	L(J01);
	L(J02);
	if (f->p.lists[ADC].count) {
		L(J03);
	}
	L(J04);
	Z(f);
}

static uint32 field(unsigned n) { return n >= 32 ? UINT32_MAX : (1U << n) - 1U; }

static uint32 shift(uint32 v, uint32 s)
{
	return s < 32 ? v << s : v >> (0U - s);
}

static uint32 ladder(F *f, uint32 offset, uint32 y)
{
	static const unsigned bits[] = {16, 14, 12, 10, 16, 16, 16, 8};
	List a = f->p.lists[ADC];
	if (offset != 0x40 || !a.count || !(stored(f, 8) & 4)) {
		return y;
	}
	part_output('g', f->fail ? 2 : f->high);
	if (f->fail) {
		return y;
	}
	unsigned c = (stored(f, 0x30) >> 6) & 31;
	for (unsigned i = 0; i < a.count; i += 3) {
		if (a.cells[i] == c) {
			L(R08);
			uint32 v = a.cells[i + (f->high ? 1 : 2)];
			unsigned res = bits[(stored(f, 0x0c) >> 2) & 7];
			return (v >> (16 - res)) << (stored(f, 0x10) >> 28);
		}
	}
	return y;
}

static uint32 read_word(F *f, uint32 o)
{
	L(R01);
	uint32 y = stored(f, o);
	for (unsigned kind = COPY; kind <= RANDOM; kind++) {
		List a = f->p.lists[kind];
		for (unsigned i = 0; i < a.count; i += widths[kind]) {
			const uint32 *r = a.cells + i;
			if (r[0] != o) {
				continue;
			}
			switch (kind) {
			case COPY: {
				L(R02);
				uint32 m = field(r[3]);
				y = (y & ~(m << r[4])) | (((stored(f, r[1]) >> r[2]) & m) << r[4]);
				break;
			}
			case FOLLOW:
				L(R03); y |= shift(stored(f, r[1]) & r[2], r[3]); break;
			case CLEAR:
				L(R04); y &= ~r[1]; break;
			case SET:
				L(R05); y |= r[1]; break;
			case INVERT:
				L(R06); y ^= r[1]; break;
			case RANDOM:
				L(R07);
				f->x = 1664525U * f->x + 1013904223U;
				f->draws++;
				y = f->x;
				break;
			}
		}
	}
	return ladder(f, o, y);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 o = (uint32)e->a, size = (uint32)(e->b >> 32);
	(void)clock;
	f->events++;
	switch (e->op) {
	case LINKS:
		L(J04);
		return (known & N1) && f->p.irqs > 32 ? 32 : f->p.irqs;
	case SELECT:
		f->high = (std_bool)e->a;
		f->fail = FALSE;
		return 0;
	case FAIL:
		f->fail = TRUE;
		return 0;
	case RESET:
		Z(f);
		return 0;
	}
	uint8 *b = bytes(f, o, size);
	if (!b || (size != 1 && size != 2 && size != 4) || e->op == NULL_READ) {
		L(A01); return (uint64)-1;
	}
	if (e->op == WRITE) {
		L(W01); put(b, size, (uint32)e->b);
		L(W02); part_output('b', 0);
		return 0;
	}
	uint32 y = read_word(f, o & ~3U);
	L(R09);
	return (y >> (8 * (o & 3))) & field(8 * size);
}

static uint64 due(const void *context) { (void)context; return PART_NO_CLOCK; }

static void x(const void *context, PartX *to)
{
	const F *f = context;
	unsigned n = 0;
	for (unsigned i = 0; i < f->p.windows; i++) {
		n += f->p.win[i].size;
	}
	for (unsigned i = 0; i < n; i++) {
		part_x(to, "windows.data", f->store[i]);
	}
	part_x(to, "random", f->x);
}

#define UNCHECKED " accepted by the state function"
static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)clock;
	/* C01 and C03: the node supplies the windows, sizes and rules. C02: see x() after each read. */
	PART_CHECK(part_value(saved, "windows.data[0]") <= 255, "byte");
	uint32 seed = f->p.lists[SEED].count ? f->p.lists[SEED].cells[0] : 0x7436c001;
	for (unsigned i = 0; i < f->draws; i++) {
		seed = 1664525U * seed + 1013904223U;
	}
	PART_CHECK(part_value(saved, "random") == seed, "C04" UNCHECKED);
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned ops[] = {READ, READ, READ, WRITE, WRITE, WRITE, RESET, SELECT, FAIL, NULL_READ, LINKS};
	static const unsigned sizes[] = {1, 2, 4, 4, 4, 3, 0};
	static const uint32 offsets[] = {0, 4, 8, 0xc, 0x10, 0x1f, 0x20, 0x30, 0x40, 0x41, 0x100, 0x120};
	static const uint32 values[] = {0, 1, 5, 8, 0x380, 0x3c0, 0x30000000, UINT32_MAX};
	const F *f = context;
	/* Start runs at the interesting boundaries, then vary all the accesses. */
	if (!f->events && f->config == F01) {
		return (PartEvent){WRITE, 0x101, 0x20000abcdULL};
	}
	if (!f->events && f->config == F05) {
		return (PartEvent){WRITE, 1, 0x10000005aULL};
	}
	if (f->config == F07 && f->events < 2) {
		return (PartEvent){READ, 4 * f->events, 4ULL << 32};
	}
	if (f->config == PLAIN && !f->events) {
		return (PartEvent){WRITE, 3, 0x20000abcdULL};
	}
	if ((f->config == H7 || f->config == F13) && f->events < 6) {
		static const PartEvent first_reads[] = {
			{WRITE, 8, 0x400000005ULL}, {SELECT, 1, 0}, {WRITE, 0x30, 0x4000003c0ULL},
			{SELECT, 0, 0}, {WRITE, 0xc, 0x400000008ULL}, {WRITE, 0x10, 0x430000000ULL}
		};
		if (f->config == F13 && f->events == 3) {
			return (PartEvent){READ, 0x40, 4ULL << 32};
		}
		return first_reads[f->events];
	}
	unsigned op = PART_PICK(random, ops);
	if (op == SELECT) {
		return (PartEvent){SELECT, part_random(random, 2), 0};
	}
	if (op != READ && op != WRITE && op != NULL_READ) {
		return (PartEvent){op, 0, 0};
	}
	Window w = f->p.win[part_random(random, f->p.windows)];
	unsigned o = part_random(random, 2) ? PART_PICK(random, offsets) : w.offset + part_random(random, w.size);
	unsigned size = PART_PICK(random, sizes);
	uint32 v = part_random(random, 2) ? PART_PICK(random, values) : part_random(random, UINT32_MAX);
	return (PartEvent){op, o, (uint64)size << 32 | v};
}

/* F01 to F18 */
#define R(o, v) {0, {READ, o, 4ULL << 32}, v, ""}
#define B(o, v) {0, {READ, o, 1ULL << 32}, v, ""}
#define W_(o, size, v) {0, {WRITE, o, (uint64)(size) << 32 | (v)}, 0, "b0"}
#define W(o, v) W_(o, 4, v)
#define Z_ {0, {RESET, 0, 0}, 0, ""}
#define S(high) {0, {SELECT, high, 0}, 0, ""}
#define DR(v, out) {0, {READ, 0x40, 4ULL << 32}, v, out}
#define BAD(op, o, size) {0, {op, o, (uint64)(size) << 32}, -1, ""}

static const PartStep f01[] = {R(0, 0), R(0x100, 0x12345678), W_(0x101, 2, 0xabcd), W_(0x103, 1, 0xef),
	R(0x100, 0xefabcd78), Z_, R(0x100, 0x12345678)};
static const PartStep f02[] = {W(0, 0xa5), W(4, 0xff), R(4, 0xaf), W(0, 0), R(4, 0x8f)};
static const PartStep f03[] = {W(0, 3), W(4, 0x10), W(8, 0), R(4, 0x13), R(8, 0x41)};
static const PartStep f04[] = {W(0, 3), W(4, 0), R(4, 0)};
static const PartStep f05[] = {W_(1, 1, 0x5a), R(0, 0), R(0x100, 0x005a0000), B(0x102, 0x5a)};
static const PartStep f06_usb[] = {W(4, 0xffffffff), R(4, 0xfffffffe)};
static const PartStep f06_dma[] = {W(0, 0xffffffff), W(4, 0xffffffff), W(0x100, 0xffffffff), W(0x120, 0xffffffff),
	R(0, 0x40003b00), R(4, 0x212), R(0x100, 0), R(0x120, 0)};
static const PartStep f07[] = {R(0, 0xb3d0196c), R(4, 0xc3ad45db), R(0, 0x0873c17e), Z_, R(0, 0xb3d0196c)};
static const PartStep f08[] = {B(1, 0xf3), R(0, 0x47502932)};
static const PartStep f09[] = {W(8, 5), W(0x30, 0x380), R(0, 0xd), S(1), DR(0x1234, "g1"), S(0), DR(0x5678, "g0"),
	S(1), W(0x30, 0x3c0), R(0, 0xd), DR(0xabcd, "g1"), S(0), DR(0xef01, "g0"), R(0, 0xd)};
static const PartStep no_ladder[] = {W(8, 5), W(0x30, 0x380), R(0, 0xd), S(1), DR(0, ""), S(0), DR(0, ""),
	W(0x30, 0x3c0), R(0, 0xd), S(1), DR(0, ""), S(0), DR(0, ""), R(0, 0xd)};
static const PartStep f10[] = {W(4, 0x10), W(0, 0), R(4, 0x10), W(4, 0), W(0, 1), R(4, 0x10)};
static const PartStep f11[] = {W(0, 0x11223344), W(4, 0x55667788), W_(3, 2, 0xabcd), R(0, 0xcd223344), R(4, 0x556677ab),
	{0, {READ, 3, 2ULL << 32}, 0x00cd, ""}, BAD(READ, 0, 3), BAD(WRITE, 0, 3), BAD(READ, 0x20, 4), BAD(WRITE, 0x20, 4),
	BAD(READ, 0x1f, 2), BAD(WRITE, 0x1f, 2), BAD(NULL_READ, 0, 4)};
static const PartStep f12[] = {R(4, 6), R(8, 0)};
static const PartStep f13[] = {W(8, 5), W(0x30, 0x3c0), S(1), DR(0xabcd, "g1"), W(8, 1), DR(0xaaf95334, "")};
static const PartStep f14[] = {W(8, 5), W(0x30, 0x3c0), S(0), W(0xc, 8), W(0x10, 0x30000000),
	DR(0x7780, "g0"), {0, {READ, 0x41, 1ULL << 32}, 0x77, "g0"}, W(8, 1), DR(0, ""), W(8, 5),
	W(0x30, 0x400), DR(0, "g0"), W(0x30, 0x3c0), {0, {FAIL, 0, 0}, 0, ""}, DR(0, "g2")};
static const PartStep f15[] = {{0, {LINKS, 0, 0}, 2, ""}, R(0x300, 0)};
static const PartStep f16[] = {{0, {LINKS, 0, 0}, 33, ""}};
static const PartStep f17[] = {W(8, 5), W(0x30, 0x380), S(1), W(0xc, 0), DR(0x1234, "g1"), W(0xc, 4), DR(0x48d, "g1"),
	W(0xc, 8), DR(0x123, "g1"), W(0xc, 0xc), DR(0x48, "g1"), W(0xc, 0x10), DR(0x1234, "g1"),
	W(0xc, 0x14), DR(0x1234, "g1"), W(0xc, 0x18), DR(0x1234, "g1"), W(0xc, 0x1c), DR(0x12, "g1")};
static const PartStep f18[] = {R(0, 0x78223344), R(4, 0x00123456)};
static const PartStep s04_steps[] = {W(8, 5), S(1), W(0x30, 0x3c0), S(0), DR(0xef01, "g0")};

/* Each byte can be read in a plain window. */
#define WORD(o) W(o, 0xffffffff), R(o, 0xffffffff)
#define BLOCK(o) WORD(o), WORD((o) + 4), WORD((o) + 8), WORD((o) + 12), WORD((o) + 16), WORD((o) + 20), \
	WORD((o) + 24), WORD((o) + 28)
static const PartStep plain[] = {BLOCK(0), BLOCK(0x100)};
static const PartStep extended[] = {BLOCK(0), BLOCK(0x20), WORD(0x40), BLOCK(0x100)};

#define F_SCRIPT(n, config) PART_SCRIPT(#config, config, n)
static const PartScript scripts[] = {
	F_SCRIPT(f01, F01), F_SCRIPT(f02, F02), F_SCRIPT(f03, F03), F_SCRIPT(f04, F04), F_SCRIPT(f05, F05),
	PART_SCRIPT("F06 USB", USB, f06_usb), PART_SCRIPT("F06 DMA", DMA, f06_dma), F_SCRIPT(f07, F07), F_SCRIPT(f08, F08),
	PART_SCRIPT("F09", H7, f09), PART_SCRIPT("F09, no ladder", NO_LADDER, no_ladder), F_SCRIPT(f10, F10), PART_SCRIPT("F11", PLAIN, f11),
	F_SCRIPT(f12, F12), F_SCRIPT(f13, F13), PART_SCRIPT("F14", H7, f14), PART_SCRIPT("F15", LIMITS, f15), PART_SCRIPT("F16", IRQ33, f16),
	PART_SCRIPT("F17", H7, f17), F_SCRIPT(f18, F18), PART_SCRIPT("S04", H7, s04_steps),
	PART_SLOW_SCRIPT("plain words", PLAIN, plain), PART_SLOW_SCRIPT("extended window", LONG, extended)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01, f->config == F01 && last->op == WRITE && last->a == 0x101)
AT(s02, f->config == F05 && last->op == WRITE && last->a == 1 && f->store[1] == 0x5a)
AT(s03_first, f->config == F07 && f->draws == 1)
AT(s03_second, f->config == F07 && f->draws == 2)
AT(s04, f->config == H7 && f->high && last->op == WRITE && last->a == 0x30 && f->store[0x30] == 0xc0 && f->store[0x31] == 3)
AT(s05, f->config == H7 && !f->high && last->op == WRITE && last->a == 0x10 && f->store[0xc] == 8 && f->store[0x13] == 0x30)
AT(s06, f->config == F13 && f->draws == 2 && f->high && f->store[8] == 5 && f->store[0x31] == 3)
AT(s07, f->config == PLAIN && last->op == WRITE && last->a == 3 && last->b == 0x20000abcdULL)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03, first", s03_first}, {"S03, second", s03_second},
	{"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}
};

static const PartKnown known[] = {{"N1", "hakoniwalab/athrill-device#307"}};

static std_bool before_draw(const void *context)
{
	const F *f = context;
	return f->config == F07 && !f->draws;
}

static std_bool drawn(const void *context)
{
	const F *f = context;
	return f->config == F13 && f->draws == 2;
}

static const PartBad bad[] = {
	{"C04" UNCHECKED, "random", UINT32_MAX, before_draw}, {"C04" UNCHECKED, "random", 0, drawn}
};

/* F15. The node is rejected before there is any state to save. */
static void refused(P p, std_bool hook)
{
	World w = {.p = p};
	if (setup(&w, hook) != -1) {
		part_fail("bad node accepted");
	}
	if (w.block) {
		model->destroy(w.block);
	}
}

static void limits(void)
{
	P p = parameters(LIMITS), bad_node = p;
	bad_node.windows = 5;
	bad_node.win[4] = (Window){0x400, 4};
	refused(bad_node, TRUE);
	bad_node = p;
	bad_node.win[0].size = 3;
	refused(bad_node, TRUE);
	bad_node.win[0].size = 0;
	refused(bad_node, TRUE);
	bad_node = p;
	bad_node.windows = 0;
	refused(bad_node, TRUE);
	bad_node = p;
	bad_node.lists[RANDOM].count++;
	refused(bad_node, TRUE);
	bad_node = p;
	bad_node.lists[INIT].count += 2;
	refused(bad_node, TRUE);
	bad_node = p;
	bad_node.lists[ADC].count += 3;
	refused(bad_node, TRUE);
	bad_node = p;
	bad_node.lists[INIT].count--;
	refused(bad_node, TRUE);
	bad_node = p;
	bad_node.lists[ADC].count--;
	refused(bad_node, TRUE);
	bad_node = p;
	bad_node.lists[ADC] = (List){(const uint32[]){20, 1, 1}, 3};
	refused(bad_node, TRUE);
	bad_node.lists[ADC] = (List){(const uint32[]){19, 0x10000, 1}, 3};
	refused(bad_node, TRUE);
	bad_node.lists[ADC] = (List){(const uint32[]){19, 1, 0x10000}, 3};
	refused(bad_node, TRUE);
	bad_node = p;
	bad_node.selector = FALSE;
	refused(bad_node, TRUE);
	refused(p, FALSE);
	for (unsigned i = COPY; i <= INVERT; i++) {
		bad_node = parameters(F04);
		bad_node.lists[i].count--;
		refused(bad_node, TRUE);
	}
}

/* F06 uses the full board windows here. The scripts use just the addressed words. */
static void board_window(unsigned config, unsigned size, const PartStep *steps, size_t count)
{
	World w = {.p = parameters(config), .config = config};
	w.p.windows = 1;
	w.p.win[0].size = size;
	if (setup(&w, TRUE) || model->reset(w.block) || w.links != 1) {
		part_fail("board setup");
	}
	World other = {.p = w.p, .config = config};
	if (setup(&other, TRUE) || model->reset(other.block)) {
		part_fail("board restore");
	}
	for (size_t i = 0; i < count; i++) {
		if (steps[i].event.op == READ) {
			PartX *saved = part_save(&w);
			part_load(&other, saved);
			part_free(saved);
			if (apply(&other, &steps[i].event, 0) != (uint64)steps[i].result) {
				part_fail("F06 restored, offset %x", (unsigned)steps[i].event.a);
			}
		}
		unsigned before = w.batches;
		if (apply(&w, &steps[i].event, 0) != (uint64)steps[i].result ||
				w.batches - before != (unsigned)(steps[i].event.op == WRITE)) {
			part_fail("F06, offset %x", (unsigned)steps[i].event.a);
		}
	}
	model->destroy(other.block);
	model->destroy(w.block);
}

/* Every byte and the stream at their largest values, before any draw. */
static void all_ones(void)
{
	World *w = open_world(ALL_ONES, FALSE), *other = open_world(ALL_ONES, TRUE);
	for (unsigned i = 0; i < w->p.windows; i++) {
		Window a = w->p.win[i];
		for (unsigned j = 0; j < a.size; j += 4) {
			apply(w, &(PartEvent){WRITE, a.offset + j, 0x4ffffffffULL}, 0);
		}
	}
	PartX *saved = part_save(w);
	if (!saved || part_value(saved, "random") != UINT32_MAX) {
		part_fail("all ones");
	}
	part_load(other, saved);
	part_free(saved);
	for (unsigned i = 0; i < w->p.windows; i++) {
		Window a = w->p.win[i];
		for (unsigned j = 0; j < a.size; j += 4) {
			PartEvent e = {READ, a.offset + j, 4ULL << 32};
			if (apply(w, &e, 0) != apply(other, &e, 0)) {
				part_fail("all ones at %x", a.offset + j);
			}
		}
		PartEvent last = {READ, a.offset + a.size - 1, 1ULL << 32};
		if (apply(other, &last, 0) != (i == 0 ? 0 : 0xff)) {
			part_fail("last byte");
		}
	}
	close_world(other);
	close_world(w);
}

/* F04, each prefix of the rules on the same two words. */
static void rule_order(void)
{
	static const uint32 expected[] = {0xc, 0x1c, 4, 0x14, 0};
	for (unsigned i = 0; i < PART_COUNT(expected); i++) {
		World w = {.p = parameters(F04)};
		for (unsigned j = COPY + i + 1; j <= INVERT; j++) {
			w.p.lists[j] = (List){0};
		}
		if (setup(&w, TRUE) || model->reset(w.block)) {
			part_fail("F04 setup");
		}
		apply(&w, &f04[0].event, 0);
		apply(&w, &f04[1].event, 0);
		if (apply(&w, &f04[2].event, 0) != expected[i]) {
			part_fail("F04, rule %u", i);
		}
		model->destroy(w.block);
	}
}

/* Single-bit witnesses for the words affected by rules. Read the destination
 * with the source at reset, then with one bit changed and restored. */
static void live_bits(void)
{
	static const struct {
		unsigned config, source, dest;
		uint32 mask;
	} cases[] = {
		{F02, 0, 4, 0xe}, {F02, 4, 4, 0xffffff8f}, {F03, 0, 4, 3}, {F03, 0, 8, 2},
		{F03, 4, 8, 0x1f}, {F03, 4, 4, 0xfffffffc}, {F03, 8, 8, UINT32_MAX},
		{F04, 0, 4, 1}, {F04, 4, 4, 0xffffffe3}, {F05, 0, 0x100, 0xff00}, {F05, 0x100, 0x100, 0xff00ffff},
		{USB, 4, 4, 0xfffffffe}, {F10, 0, 4, 1}, {F10, 4, 4, UINT32_MAX},
		{F12, 0, 0, 1}, {F12, 0, 4, 0xfffffffe}, {F12, 8, 8, UINT32_MAX}, {H7, 0, 0, UINT32_MAX},
		{H7, 8, 8, 0x7ffffffd}, {H7, 8, 0, 5}, {H7, 0xc, 0xc, UINT32_MAX},
		{H7, 0x10, 0x10, UINT32_MAX}, {H7, 0x30, 0x30, UINT32_MAX}
	};
	for (unsigned i = 0; i < PART_COUNT(cases); i++) {
		World *w = open_world(cases[i].config, FALSE), *other = open_world(cases[i].config, TRUE);
		PartEvent read = {READ, cases[i].dest, 4ULL << 32};
		uint64 before = apply(w, &read, 0);
		uint32 initial = cases[i].config == F12 && !cases[i].source ? 5 : 0;
		for (unsigned j = 0; j < 32; j++) {
			uint32 bit = 1U << j;
			if (!(bit & cases[i].mask)) {
				continue;
			}
			PartEvent write = {WRITE, cases[i].source, 4ULL << 32 | (initial ^ bit)};
			apply(w, &write, 0);
			PartX *saved = part_save(w);
			part_load(other, saved);
			part_free(saved);
			uint64 after = apply(w, &read, 0);
			if (after == before || after != apply(other, &read, 0)) {
				part_fail("live bit %u of %x, config %u", j, cases[i].source, cases[i].config);
			}
			model->reset(w->block);
		}
		close_world(other);
		close_world(w);
	}
}

/* O5: setup accepts the fields. Do not evaluate an undefined shift. */
static void unchecked_shifts(void)
{
	static const uint32 shifts[] = {32, 0xffffffe0, 0x80000000};
	for (unsigned i = 0; i < PART_COUNT(shifts); i++) {
		World w = {.p = parameters(F03)};
		uint32 follow[] = {8, 4, 0x1f, shifts[i]};
		uint32 copy[] = {4, 0, 32, 1, 32};
		w.p.lists[FOLLOW] = LIST(follow);
		w.p.lists[COPY] = LIST(copy);
		if (setup(&w, TRUE)) {
			part_fail("O5 setup");
		}
		model->destroy(w.block);
	}
}

static void more(void)
{
	limits();
	unchecked_shifts();
	rule_order();
	live_bits();
	board_window(USB, 0x10000, f06_usb, PART_COUNT(f06_usb));
	board_window(DMA, 0x400, f06_dma, PART_COUNT(f06_dma));
	all_ones();
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0};
	static const char *const each[] = {"windows.data", NULL};
	static const PartCheck check = {
		.name = "register-block", .configs = CONFIGS, .open = open_world, .close = close_world, .instance = instance,
		.model = apply, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {READ, 0, 4ULL << 32},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .more = more, .runs = 20, .steps = 10, .broken = 800
	};
	PartCheck with_state = check;
	with_state.state = model->state;
	return part_check_main(&with_state, argc, argv);
}
