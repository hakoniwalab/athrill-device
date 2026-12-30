/* docs/design/state/brcmstb-rescal.md
 * SPDX-License-Identifier: MIT
 */
#include "bcm2712_words.h"

#define SIZE 0x10U
static const AthrillDeviceModelOps *const model = &athrill_device_brcmstb_rescal_model;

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
	static const AthrillDeviceNode node = { .path = "/rescal", .ops = &ops };
	AthrillDeviceCreateArgs args = { .node = &node };
	void *dev;

	(void)config;
	(void)restoring;
	if (model->create(&args, &dev) != 0 || model->reset(dev) != 0) {
		part_fail("cannot create the rescal controller");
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

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(Q03) X(W01) X(W02)
PART_LINES(LINES);

typedef struct {
	uint32 start, ctrl;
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
	if (e->op == WRITE) {
		if (offset < 8U) {
			L(W01);
			if (offset == 0U) {
				f->start = (uint32)e->b;
			} else {
				f->ctrl = (uint32)e->b;
			}
		} else {
			L(W02);
		}
		return 0U;
	}
	if (offset < 8U) {
		L(Q01);
		return offset == 0U ? f->start : f->ctrl;
	}
	if (offset == 8U) {
		L(Q02);
		return f->start % 2U;
	}
	L(Q03);
	return 0U;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	part_x(to, "start", f->start);
	part_x(to, "ctrl", f->ctrl);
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
	W(4U, 0xFEDCBA98U, ""), W(0U, 0x80000001U, ""), R(8U, 1U), W(8U, 0U, ""), R(8U, 1U),
	R(0U, 0x80000001U), R(4U, 0xFEDCBA98U), W(0U, 0x80000000U, ""), R(8U, 0U), R(0U, 0x80000000U)
};
static const PartStep f03[] = {
	W(8U, 1U, ""), W(12U, UINT32_MAX, ""), R(8U, 0U), R(12U, 0U),
	W(4U, 1U, ""), W(0U, 1U, ""), DO_RESET, R(0U, 0U), R(4U, 0U), R(8U, 0U)
};

static std_bool running(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return (f->start & 1U) != 0U && f->ctrl != 0U;
}

int main(int argc, char **argv)
{
	static const PartScript scripts[] = {
		PART_SCRIPT("F01", 0U, f01), PART_SCRIPT("F02", 0U, f02), PART_SCRIPT("F03", 0U, f03)
	};
	static const PartMoment moments[] = { {"S01", running} };
	const PartCheck check = {
		.name = "brcmstb-rescal", .state = model->state, .configs = 1U, .open = open_world, .close = model->destroy,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = { TICK, 0U, 0U }, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.runs = 6U, .steps = 300U
	};

	return part_check_main(&check, argc, argv);
}
