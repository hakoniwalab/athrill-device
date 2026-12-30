/* docs/design/state/brcmstb-reset.md
 * SPDX-License-Identifier: MIT
 */
#include "bcm2712_words.h"

#define SIZE 0x30U
static const AthrillDeviceModelOps *const model = &athrill_device_brcmstb_reset_model;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = BASE;
	*size = SIZE;
	return index == 0U ? 0 : -1;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps ops = { .struct_size = sizeof(ops), .get_reg = get_reg };
	static const AthrillDeviceNode node = { .path = "/reset", .ops = &ops };
	AthrillDeviceCreateArgs args = { .node = &node };
	void *dev;

	(void)config;
	(void)restoring;
	if (model->create(&args, &dev) != 0 || model->reset(dev) != 0) {
		part_fail("cannot create the reset controller");
	}
	return dev;
}

static void *instance(void *world)
{
	return world;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	return access_word(model, world, e, clock);
}

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(W01) X(W02) X(W03)
PART_LINES(LINES);

typedef struct {
	uint32 asserted[2];
} F;

static void start(void *context, unsigned config)
{
	(void)config;
	L(Z01);
	*(F *)context = (F){0};
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint64 offset = offset_of(e);
	uint32 *lines;

	(void)clock;
	(void)known;
	if (e->op == TICK) {
		return PART_NO_CLOCK;
	}
	if (e->op == RESET) {
		start(f, 0U);
		return 0U;
	}
	if ((e->a >> 32) != 4U || offset >= SIZE || offset % 4U != 0U) {
		L(A01);
		return UINT64_MAX;
	}
	lines = &f->asserted[offset / 0x18U];
	offset %= 0x18U;
	if (e->op == WRITE) {
		if (offset == 0U) {
			L(W01);
			*lines |= (uint32)e->b;
		} else if (offset == 4U) {
			L(W02);
			*lines &= ~(uint32)e->b;
		} else {
			L(W03);
		}
		return 0U;
	}
	if (offset == 8U) {
		L(Q01);
		return *lines;
	}
	L(Q02);
	return 0U;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	part_x(to, "asserted", f->asserted[0]);
	part_x(to, "asserted", f->asserted[1]);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)saved;
	(void)context;
	(void)clock;
}

static PartEvent event(PartRandom *random, const void *context)
{
	(void)context;
	return word_event(random, SIZE);
}

static const PartStep f01[] = {
	R(0U, 0U), R(4U, 0U), R(8U, 0U), R(12U, 0U), DO_TICK,
	BAD(READ, -4, 4U), BAD(WRITE, SIZE, 4U), BAD(READ, 2U, 4U), BAD(WRITE, 0U, 1U)
};
static const PartStep f02[] = {
	W(0U, 0x80000000U, ""), W(0U, 3U, ""), W(0x18U, 5U, ""), R(8U, 0x80000003U), R(0x20U, 5U),
	W(4U, 2U, ""), W(0x1CU, 1U, ""), R(8U, 0x80000001U), R(0x20U, 4U), R(0U, 0U), R(4U, 0U)
};
static const PartStep f03[] = {
	W(0U, 1U, ""), W(0x18U, 2U, ""), W(8U, 0U, ""), W(12U, 1U, ""), W(16U, 2U, ""), W(20U, 3U, ""),
	R(8U, 1U), R(12U, 0U), R(16U, 0U), R(20U, 0U), DO_RESET, R(8U, 0U), R(0x20U, 0U)
};

static std_bool asserted(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->asserted[0] != 0U && f->asserted[1] != 0U;
}

int main(int argc, char **argv)
{
	static const PartScript scripts[] = {
		PART_SCRIPT("F01", 0U, f01), PART_SCRIPT("F02", 0U, f02), PART_SCRIPT("F03", 0U, f03)
	};
	static const PartMoment moments[] = { {"S01", asserted} };
	static const char *const each[] = { "asserted", NULL };
	const PartCheck check = {
		.name = "brcmstb-reset", .state = model->state, .configs = 1U, .open = open_world, .close = model->destroy,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = { TICK, 0U, 0U }, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.each = each, .runs = 6U, .steps = 300U
	};

	return part_check_main(&check, argc, argv);
}
