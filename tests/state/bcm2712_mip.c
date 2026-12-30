/* docs/design/state/bcm2712-mip.md
 * SPDX-License-Identifier: MIT
 */
#include "bcm2712_words.h"

#include <string.h>

#define SIZE 0xC0U
#define FIRST 100U
#define OFFSET 30U
#define END 64U

static const AthrillDeviceModelOps *const model = &athrill_device_bcm2712_mip_model;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = BASE;
	*size = SIZE;
	return index == 0U ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	static const uint32 range[] = { 7U, 0U, FIRST, 1U, END - OFFSET };

	(void)context;
	if (strcmp(name, "msi-ranges") == 0 && index < PART_COUNT(range)) {
		*value = range[index];
		return 0;
	}
	if (strcmp(name, "brcm,msi-offset") == 0 && index == 0U) {
		*value = OFFSET;
		return 0;
	}
	return -1;
}

static sint32 resolve(void *context, uint32 phandle, const uint32 *cells,
	uint32 cell_count, AthrillDeviceIrqLine *line)
{
	(void)context;
	if (phandle != 7U || cell_count != 3U || cells[0] != 0U || cells[2] != 1U) {
		return -1;
	}
	line->value = cells[1];
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	part_touch();
	part_output(level ? 'h' : 'l', line.value - FIRST);
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps ops = {
		.struct_size = sizeof(ops), .get_reg = get_reg, .get_u32 = get_u32
	};
	static const AthrillDeviceNode node = { .path = "/mip", .ops = &ops };
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .irq_set = irq_set
	};
	AthrillDeviceCreateArgs create = { .node = &node, .target_ops = &target };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .resolve_interrupt = resolve
	};
	AthrillDeviceConnectArgs connect = { &resources, NULL };
	void *dev;

	(void)config;
	(void)restoring;
	if (model->create(&create, &dev) != 0 || model->connect(dev, &connect) != 0 || model->reset(dev) != 0) {
		part_fail("cannot create the MSI controller");
	}
	return dev;
}

static void *instance(void *world)
{
	return world;
}

static std_bool warned(void *world)
{
	PartX *saved = part_save(world);
	/* A broken state can be refused on saving. */
	std_bool told = saved != NULL && part_value(saved, "told_invalid") != 0U;

	if (saved != NULL) {
		part_free(saved);
	}
	return told;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	std_bool command = e->op == WRITE && (offset_of(e) == 0U || offset_of(e) == 0x10U);
	std_bool before = command && warned(world);
	uint64 result = access_word(model, world, e, clock);

	if (command && !before && warned(world)) {
		part_output('w', 0U);
	}
	return result;
}

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(Q03) X(Q04) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) \
	X(H01) X(H02) X(H03)
PART_LINES(LINES);

typedef struct {
	uint32 words[6];
	uint32 pending[2];
	std_bool high[END];
	std_bool told;
} F;

static void drive(F *f, uint32 i)
{
	uint32 half = i / 32U;
	uint32 bit = 1U << (i % 32U);
	std_bool active = (f->pending[half] & bit) != 0U && (f->words[2U + half] & bit) == 0U;
	std_bool edge = (f->words[half] & bit) != 0U;

	if (f->high[i] && (!active || edge)) {
		L(H01);
		f->high[i] = FALSE;
		part_output('l', i);
	}
	if (active && edge) {
		L(H02);
		f->pending[half] &= ~bit;
		part_output('h', i);
		part_output('l', i);
	} else if (active && !f->high[i]) {
		L(H03);
		f->high[i] = TRUE;
		part_output('h', i);
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;

	(void)config;
	L(Z01);
	for (uint32 i = 0U; i < 6U; i++) {
		f->words[i] = i < 2U ? 0U : UINT32_MAX;
	}
	f->pending[0] = 0U;
	f->pending[1] = 0U;
	for (uint32 i = OFFSET; i < END; i++) {
		drive(f, i);
	}
}

static void write(F *f, uint32 reg, uint32 value)
{
	if (reg < 2U) {
		if (value < OFFSET || value >= END) {
			L(W01);
			if (!f->told) {
				f->told = TRUE;
				part_output('w', 0U);
			}
			return;
		}
		uint32 bit = 1U << (value % 32U);

		if (reg == 0U) {
			L(W02);
			f->pending[value / 32U] |= bit;
		} else {
			L(W03);
			f->pending[value / 32U] &= ~bit;
		}
		drive(f, value);
	} else if (reg < 6U) {
		L(W04);
		f->words[reg - 2U] = value;
		for (uint32 i = OFFSET; i < END; i++) {
			drive(f, i);
		}
	} else if (reg < 8U) {
		L(W05);
		f->words[reg - 2U] = value;
	} else {
		L(W06);
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint64 offset = offset_of(e);
	uint32 reg;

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
	reg = (uint32)(offset / 0x10U);
	if (offset % 0x10U != 0U) {
		reg = 12U;
	}
	if (e->op == WRITE) {
		write(f, reg, (uint32)e->b);
		return 0U;
	}
	if (reg >= 2U && reg < 8U) {
		L(Q01);
		return f->words[reg - 2U];
	}
	if (reg == 8U || reg == 9U) {
		L(Q02);
		return f->pending[reg - 8U];
	}
	if (reg == 10U || reg == 11U) {
		L(Q03);
		return f->pending[reg - 10U] & ~f->words[reg - 6U];
	}
	L(Q04);
	return 0U;
}

static uint64 pair(const uint32 *words)
{
	return words[0] | ((uint64)words[1] << 32);
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	part_x(to, "cfg", pair(f->words));
	part_x(to, "mask_host", pair(&f->words[2]));
	part_x(to, "mask_vpu", pair(&f->words[4]));
	part_x(to, "pending", pair(f->pending));
	part_x(to, "told_invalid", f->told);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	uint64 pending = part_value(saved, "pending");

	(void)context;
	(void)clock;
	PART_CHECK((pending & ((1ULL << OFFSET) - 1U)) == 0U, "C01");
	PART_CHECK((pending & part_value(saved, "cfg") & ~part_value(saved, "mask_host")) == 0U, "C02");
}

static PartEvent event(PartRandom *random, const void *context)
{
	uint32 what = part_random(random, 100U);
	uint32 value = part_random(random, UINT32_MAX);

	(void)context;
	if (what < 40U) {
		uint32 number = OFFSET - 1U + part_random(random, END - OFFSET + 2U);

		return (PartEvent){ WRITE, AT_SIZE(what < 30U ? 0U : 0x10U, 4U), number };
	}
	if (what < 75U) {
		return (PartEvent){ WRITE, AT_SIZE(0x20U + 0x10U * part_random(random, 6U), 4U), value };
	}
	return word_event(random, SIZE);
}

static const PartStep f01[] = {
	R(0U, 0U), R(0x10U, 0U), R(0x20U, 0U), R(0x30U, 0U), R(0x40U, UINT32_MAX), R(0x50U, UINT32_MAX),
	R(0x60U, UINT32_MAX), R(0x70U, UINT32_MAX), R(0x80U, 0U), R(0x90U, 0U), DO_TICK,
	BAD(READ, -4, 4U), BAD(WRITE, SIZE, 4U), BAD(READ, 2U, 4U), BAD(WRITE, 0U, 8U),
	W(0x04U, 31U, ""), W(0xBCU, 1U, ""), W(0x80U, UINT32_MAX, ""), R(0x80U, 0U), R(0xBCU, 0U)
};
static const PartStep f02[] = {
	W(0x20U, 0x80000000U, ""), W(0U, 31U, ""), W(0U, 31U, ""), R(0x80U, 0x80000000U),
	R(0xA0U, 0U), W(0x60U, 0U, ""), R(0xA0U, 0x80000000U), W(0x40U, 0U, "h31 l31"),
	R(0x80U, 0U), R(0xA0U, 0U), W(0x40U, 0U, ""), W(0U, 31U, "h31 l31"), R(0x80U, 0U)
};
static const PartStep f03[] = {
	W(0x50U, 0U, ""), W(0U, 32U, "h32"), W(0U, 32U, ""), R(0x90U, 1U),
	W(0x50U, 1U, "l32"), R(0x90U, 1U), W(0x50U, 0U, "h32"), W(0x10U, 32U, "l32"),
	R(0x90U, 0U), W(0U, 63U, "h63"), { 0U, { RESET, 0U, 0U }, 0, "l63" }, R(0x90U, 0U)
};
static const PartStep f04[] = {
	W(0x30U, 0x80000001U, ""), W(0U, 63U, ""), W(0U, 32U, ""), R(0x90U, 0x80000001U),
	W(0x10U, 32U, ""), W(0x70U, 0U, ""), R(0xB0U, 0x80000000U), W(0x50U, 0U, "h63 l63"),
	W(0U, 32U, "h32 l32"), W(0x30U, 0U, ""), W(0U, 32U, "h32"), W(0x30U, 1U, "l32 h32 l32"),
	R(0x90U, 0U)
};
static const PartStep f05[] = {
	W(0U, 29U, "w0"), W(0U, 64U, ""), W(0x10U, UINT32_MAX, ""), DO_RESET, W(0U, 1U, ""),
	R(0x80U, 0U), R(0x90U, 0U)
};

static std_bool masked(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return (f->pending[0] & f->words[0] & f->words[2]) != 0U;
}

static std_bool held(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->high[32];
}

static std_bool told(const void *context, const PartEvent *last, uint64 clock)
{
	(void)last;
	(void)clock;
	return ((const F *)context)->told;
}

static std_bool always(const void *context)
{
	(void)context;
	return TRUE;
}

static std_bool edge_enabled(const void *context)
{
	const F *f = context;

	return (f->words[0] & ~f->words[2] & 0x80000000U) != 0U;
}

int main(int argc, char **argv)
{
	static const PartScript scripts[] = {
		PART_SCRIPT("F01", 0U, f01), PART_SCRIPT("F02", 0U, f02), PART_SCRIPT("F03", 0U, f03),
		PART_SCRIPT("F04", 0U, f04), PART_SCRIPT("F05", 0U, f05)
	};
	static const PartMoment moments[] = { {"S01", masked}, {"S02", held}, {"S03", told} };
	static const PartBad bad[] = {
		{"C01", "pending", 1U, always}, {"C02", "pending", 0x80000000U, edge_enabled}
	};
	static const PartNeedless needless[] = {
		{"refuse an impossible pending MSI", "the line walk is bounded by the node even with impossible bits"}
	};
	const PartCheck check = {
		.name = "bcm2712-mip", .state = model->state, .configs = 1U, .open = open_world, .close = model->destroy,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = { TICK, 0U, 0U }, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .needless = needless, .needless_count = PART_COUNT(needless),
		.runs = 6U, .steps = 300U
	};

	return part_check_main(&check, argc, argv);
}
