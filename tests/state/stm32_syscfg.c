/* docs/design/state/stm32-syscfg.md
 * SPDX-License-Identifier: MIT
 */
#include "stm32_exti_world.h"

enum { TICK, RESET, READ, READ_NULL, WRITE };
enum { F7, H7, CONFIG_COUNT };
enum { WORDS = 256 };

typedef struct {
	Part part;
	struct Stm32ExtiFabric *fabrics;
	AthrillDeviceTargetOps target;
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_stm32_syscfg_model;

sint32 test_follow_output(const AthrillDeviceNode *node, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge call, void *input)
{
	(void)node;
	(void)line;
	(void)call;
	(void)input;
	return -1;	/* only for an EXTI */
}

static void *open_world(unsigned config, std_bool restoring)
{
	(void)restoring;
	World *w = calloc(1, sizeof(*w));
	if (w == NULL || part_create(&w->part, model, config == F7 ? 0x40013800 : 0x58000400, &w->fabrics, &w->target, w) != 0 ||
	    model->reset(w->part.instance) != 0) {
		part_fail("cannot create the part");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->part.instance);
	if (w->fabrics != NULL) {
		part_fail("the shared words are left behind");
	}
	free(w);
}

static void *instance(void *world) { return ((World *)world)->part.instance; }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceTickResult result = {0};
	switch (e->op) {
	case TICK:
		if (model->tick(w->part.instance, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_NONE ||
		    !result.can_skip) {
			part_fail("the tick does something");
		}
		return result.next_event_interval;
	case RESET:
		return (uint64)(int64_t)model->reset(w->part.instance);
	case WRITE:
		return part_write(&w->part, w->part.base, e);
	default:
		return part_read(&w->part, w->part.base, e, e->op == READ);
	}
}

/* F */

#define LINES(X) X(Z01) X(Z02) X(A01) X(A02) X(A03) X(A04) X(P01) X(P02) X(Q01)
PART_LINES(LINES);

typedef struct {
	std_bool f7;
	uint32 word[WORDS];
} F;

static void start(void *context, unsigned config) { ((F *)context)->f7 = config == F7; }

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)clock;
	(void)known;
	if (e->op == TICK) {
		L(Z02);
		return UINT64_MAX;
	}
	if (e->op == RESET) {
		L(Z01);
		memset(f->word, 0, sizeof(f->word));
		return 0;
	}
	uint64 offset = offset_of(e);
	uint32 size = size_of(e);
	L(A01);
	if (offset >= 4U * WORDS || (size != 1U && size != 2U && size != 4U) || e->op == READ_NULL) {
		return UINT64_MAX;
	}
	L(A02);
	uint32 r = (uint32)offset / 4U, shift = 8U * ((uint32)offset % 4U);
	uint32 all = (uint32)(((uint64)1 << (8U * size)) - 1U);
	if (e->op == READ) {
		L(Q01);
		return f->word[r] >> shift;
	}
	uint32 lanes = all << shift, v = ((uint32)e->b << shift) & lanes;
	if (f->f7 || size == 4U) {
		L(A03);
		lanes = UINT32_MAX;
		v = 0;
		for (uint32 at = 0; at < 4U; at += size) {
			v |= ((uint32)e->b & all) << (8U * at);
		}
	}
	L(A04);
	L(P01);
	f->word[r] = (f->word[r] & ~lanes) | v;
	if (r >= 2U && r < 6U) {
		L(P02);
		f->word[r] &= 0xffffU;
	}
	return 0;
}

static void x(const void *context, PartX *to)
{
	for (unsigned i = 0; i < WORDS; i++) {
		part_x(to, "syscfg", ((const F *)context)->word[i]);
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	(void)clock;
	PART_CHECK(part_value(saved, "syscfg[2]") <= 0xffffU && part_value(saved, "syscfg[3]") <= 0xffffU &&
		part_value(saved, "syscfg[4]") <= 0xffffU && part_value(saved, "syscfg[5]") <= 0xffffU, "C01");
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 sizes[] = {4, 4, 4, 4, 2, 1, 3, 0, 8};
	static const uint32 odd[] = {0x400, (uint32)-4, 0x3ff};
	(void)context;
	uint32 kind = part_random(r, 200);
	if (kind < 2U) {
		return (PartEvent){kind == 0U ? RESET : TICK, 0, 0};
	}
	uint32 offset = part_random(r, 30) == 0U ? PART_PICK(r, odd) :
		part_random(r, 2) ? 4U + part_random(r, 24) : part_random(r, 4U * WORDS);
	uint32 place = part_random(r, 2) ? offset & ~3U : offset;
	uint64 at = AT_SIZE(place, PART_PICK(r, sizes));
	if (kind < 80U) {
		return (PartEvent){kind < 5U ? READ_NULL : READ, at, 0};
	}
	return (PartEvent){WRITE, at, part_random(r, UINT32_MAX)};
}

#define W(offset, size, value) {1, {WRITE, AT_SIZE(offset, size), value}, 0, ""}
#define R(offset, size, value) {1, {READ, AT_SIZE(offset, size), 0}, value, ""}
#define BAD(op, offset, size) {1, {op, AT_SIZE(offset, size), 1}, -1, ""}
#define ROUTES W(8, 4, 0xffff3210), W(12, 4, 0x7654), W(16, 4, 0xa98), W(20, 4, 0xfedc), \
	R(8, 4, 0x3210), R(12, 4, 0x7654), R(16, 4, 0xa98), R(20, 4, 0xfedc), {1, {RESET, 0, 0}, 0, ""}, \
	R(8, 4, 0), R(20, 4, 0), {1, {TICK, 0, 0}, -1, ""}
static const PartStep f01[] = {ROUTES};
static const PartStep f02_f7[] = {W(8, 1, 0x21), R(8, 4, 0x2121), W(14, 2, 0x4321), R(12, 4, 0x4321), W(0, 1, 5), R(0, 4, 0x05050505)};
static const PartStep f02_h7[] = {W(8, 4, 0x1234abcd), W(9, 1, 0x21), R(8, 4, 0x21cd), W(10, 2, 0xffff), R(8, 4, 0x21cd),
	W(0, 4, 0x11223344), W(3, 2, 0xabcd), R(0, 4, 0xcd223344), W(1, 4, 5), R(0, 4, 5)};
static const PartStep f03[] = {
	W(0x3fc, 4, 0xdeadbeef), R(0x3fc, 4, 0xdeadbeef), R(0x3fd, 1, 0xdeadbe), BAD(WRITE, 0x400, 4), BAD(READ, 0x400, 4),
	BAD(WRITE, -4, 4), BAD(READ, -4, 4), BAD(READ, 0, 3), BAD(WRITE, 0, 0), BAD(WRITE, 0, 8), BAD(READ_NULL, 0, 4), R(0, 4, 0)
};
#define W1(i) W(4 * (i), 4, 0x1000U + (i))
#define W4(i) W1(i), W1((i) + 1), W1((i) + 2), W1((i) + 3)
#define W16(i) W4(i), W4((i) + 4), W4((i) + 8), W4((i) + 12)
#define W64(i) W16(i), W16((i) + 16), W16((i) + 32), W16((i) + 48)
#define R1(i) R(4 * (i), 4, 0x1000U + (i))
#define R4(i) R1(i), R1((i) + 1), R1((i) + 2), R1((i) + 3)
#define R16(i) R4(i), R4((i) + 4), R4((i) + 8), R4((i) + 12)
#define R64(i) R16(i), R16((i) + 16), R16((i) + 32), R16((i) + 48)
static const PartStep f04[] = {W64(0), W64(64), W64(128), W64(192), R64(0), R64(64), R64(128), R64(192)};
static const PartScript scripts[] = {
	PART_SCRIPT("F01 F7", F7, f01), PART_SCRIPT("F01 H7", H7, f01), PART_SCRIPT("F02 F7", F7, f02_f7),
	PART_SCRIPT("F02 H7", H7, f02_h7), PART_SCRIPT("F03", F7, f03), PART_SLOW_SCRIPT("F04", H7, f04)
};

static std_bool s01(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;
	(void)clock;
	return last->op == WRITE && f->word[2] != 0U && f->word[5] != 0U;
}

static const PartMoment moments[] = {{"S01", s01}};

/* Z01: what a start refuses */
static void more(void)
{
	static const uint32 wrong[] = {0x40013c00, 0x58000000};
	static const AthrillDeviceTargetOps target = {0};
	for (size_t i = 0; i < PART_COUNT(wrong); i++) {
		struct Stm32ExtiFabric *fabrics = NULL;
		Part p;
		if (part_create(&p, model, wrong[i], &fabrics, &target, NULL) == 0) {
			part_fail("0x%x is taken as a SYSCFG", (unsigned)wrong[i]);
		}
	}
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {1, 100};
	static const char *const each[] = {"syscfg", NULL};
	const PartCheck check = {
		.name = "stm32-syscfg", .state = &syscfg_state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.more = more, .each = each, .runs = 6, .steps = 100
	};
	return part_check_main(&check, argc, argv);
}
