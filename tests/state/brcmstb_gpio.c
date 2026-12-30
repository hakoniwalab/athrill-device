/* docs/design/state/brcmstb-gpio.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BASE 0x100000000ULL
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | ((uint64)(size) << 32))
enum { TICK, READ, WRITE, RESET, LINE };
enum { DATA = 4U, IODIR = 8U, MASK = 0x14U, STAT = 0x1CU };
enum { BANKS = 2U, PINS = 64U };
static const uint32 widths[BANKS] = { 3U, 32U };
static const AthrillDeviceModelOps *const model = &athrill_device_brcmstb_gpio_model;

typedef struct {
	void *gpio;
	AthrillDeviceGpioEdge edges[PINS];
	void *inputs[PINS];
} World;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = BASE;
	*size = 0x40U;
	return index == 0U ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (strcmp(name, "#gpio-cells") == 0 && index == 0U) {
		*value = 2U;
		return 0;
	}
	if (strcmp(name, "brcm,gpio-bank-widths") != 0 || index >= BANKS) {
		return -1;
	}
	*value = widths[index];
	return 0;
}

static sint32 resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	(void)context;
	line->value = spec->cells[0];
	return 0;
}

static sint32 subscribe(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *input)
{
	World *w = context;

	if (line.value >= PINS) {
		return -1;
	}
	w->edges[line.value] = edge;
	w->inputs[line.value] = input;
	return 0;
}

static sint32 publish(void *context, const AthrillDeviceGpioLine *lines, uint32 count, uint32 levels)
{
	World *w = context;
	uint64 value;

	part_touch();
	for (uint32 i = 0U; i < count; i++) {
		part_output((levels >> i) & 1U ? 'h' : 'l', lines[i].value);
	}
	/* A listener can read DATA during the call. */
	if (model->mmio->read(w->gpio, BASE + 0x20U * (lines[0].value / 32U) + DATA, 4U, &value) != 0) {
		part_fail("cannot read DATA");
	}
	part_output('v', value);
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps ops = {
		.struct_size = sizeof(ops), .get_reg = get_reg, .get_u32 = get_u32
	};
	static const AthrillDeviceNode node = {
		.path = "/gpio", .matched_compatible = "brcm,brcmstb-gpio", .ops = &ops
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .gpio_resolve = resolve, .gpio_subscribe = subscribe,
		.publish_gpio_outputs = publish
	};
	World *w = calloc(1U, sizeof(*w));
	AthrillDeviceCreateArgs create = { .node = &node };
	AthrillDeviceConnectArgs connect = { .resources = &resources, .context = w };

	(void)config;
	(void)restoring;
	if (w == NULL || model->create(&create, &w->gpio) != 0 || model->connect(w->gpio, &connect) != 0 ||
	    model->reset(w->gpio) != 0) {
		part_fail("cannot create the controller");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;

	model->destroy(w->gpio);
	free(w);
}

static void *instance(void *world)
{
	return ((World *)world)->gpio;
}

static uint64 offset_of(const PartEvent *e)
{
	return (uint64)(int64_t)(int32_t)(uint32)e->a;
}

static std_bool told(World *w)
{
	PartX *saved = part_save(w);
	std_bool value = saved != NULL && part_value(saved, "told_events") != 0U;

	part_free(saved);
	return value;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 offset = offset_of(e);
	uint32 size = (uint32)(e->a >> 32);
	uint64 value;
	AthrillDeviceTickResult result = {0};
	std_bool before;
	sint32 rc;

	switch (e->op) {
	case TICK:
		if (model->tick(w->gpio, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_NONE ||
		    !result.can_skip) {
			part_fail("the tick does something");
		}
		return result.next_event_interval;
	case RESET:
		return (uint64)model->reset(w->gpio);
	case LINE:
		w->edges[e->a](w->inputs[e->a], e->b != 0U);
		return 0U;
	case READ:
		return model->mmio->read(w->gpio, BASE + offset, size, &value) == 0 ? value : UINT64_MAX;
	default:
		before = told(w);
		rc = model->mmio->write(w->gpio, BASE + offset, size, e->b);
		if (!before && told(w)) {
			part_output('w', 0U);
		}
		return (uint64)rc;
	}
}

#define LINES(X) X(Z01) X(A01) X(E01) X(H01) X(H02) X(H03) X(Q01) X(Q02) X(Q03) \
	X(W01) X(W02) X(W03) X(W04) X(W05)
PART_LINES(LINES);

typedef struct {
	uint32 words[BANKS][8];
	uint32 outside[BANKS];
	std_bool told;
} F;

static uint32 valid(uint32 bank)
{
	return (uint32)((1ULL << widths[bank]) - 1U);
}

static void reset(F *f)
{
	L(Z01);
	memset(f->words, 0, sizeof(f->words));
	for (uint32 i = 0U; i < BANKS; i++) {
		f->words[i][IODIR / 4U] = valid(i);
	}
}

static void start(void *context, unsigned config)
{
	(void)config;
	reset(context);
}

static uint32 levels(const F *f, uint32 bank)
{
	const uint32 *words = f->words[bank];
	uint32 result = 0U;

	for (uint32 i = 0U; i < widths[bank]; i++) {
		uint32 bit = 1U << i;

		if ((words[IODIR / 4U] & bit) != 0U) {
			L(H01);
			result |= f->outside[bank] & bit;
		} else {
			L(H02);
			result |= words[DATA / 4U] & bit;
		}
	}
	return result;
}

static void publish_bank(const F *f, uint32 bank)
{
	std_bool any = FALSE;
	uint32 value = levels(f, bank);

	L(H03);
	for (uint32 i = 0U; i < widths[bank]; i++) {
		if ((f->words[bank][IODIR / 4U] & (1U << i)) == 0U) {
			part_output((value >> i) & 1U ? 'h' : 'l', 32U * bank + i);
			any = TRUE;
		}
	}
	if (any) {
		part_output('v', value);
	}
}

static void write(F *f, uint32 bank, uint32 offset, uint32 value)
{
	uint32 *word = &f->words[bank][offset / 4U];

	L(W01);
	value &= valid(bank);
	if (offset == STAT) {
		L(W02);
		return;
	}
	if (offset == DATA || offset == IODIR) {
		L(W03);
		if (*word != value) {
			*word = value;
			publish_bank(f, bank);
		}
		return;
	}
	L(W04);
	*word = value;
	if (offset == MASK && value != 0U && !f->told) {
		L(W05);
		f->told = TRUE;
		part_output('w', 0U);
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint64 distance = offset_of(e);
	uint32 bank;
	uint32 offset;

	(void)clock;
	(void)known;
	if (e->op == TICK) {
		return PART_NO_CLOCK;
	}
	if (e->op == RESET) {
		reset(f);
		return 0U;
	}
	if (e->op == LINE) {
		uint32 bit = 1U << (e->a % 32U);

		L(E01);
		bank = (uint32)(e->a / 32U);
		f->outside[bank] &= ~bit;
		if (e->b != 0U) {
			f->outside[bank] |= bit;
		}
		return 0U;
	}
	if ((e->a >> 32) != 4U || distance >= 0x40U || distance % 4U != 0U) {
		L(A01);
		return UINT64_MAX;
	}
	bank = (uint32)(distance / 0x20U);
	offset = (uint32)(distance % 0x20U);
	if (e->op == WRITE) {
		write(f, bank, offset, (uint32)e->b);
		return 0U;
	}
	if (offset == DATA) {
		L(Q01);
		return levels(f, bank);
	}
	if (offset == STAT) {
		L(Q02);
		return 0U;
	}
	L(Q03);
	return f->words[bank][offset / 4U];
}

static const char *const each[] = {
	"banks.word0", "banks.latch", "banks.driven", "banks.direction",
	"banks.ec", "banks.ei", "banks.mask", "banks.level", NULL
};

static void x(const void *context, PartX *to)
{
	const F *f = context;

	for (uint32 i = 0U; i < BANKS; i++) {
		part_x(to, "banks.word0", f->words[i][0]);
		part_x(to, "banks.latch", f->words[i][1]);
		part_x(to, "banks.driven", f->outside[i]);
		part_x(to, "banks.direction", f->words[i][2]);
		part_x(to, "banks.ec", f->words[i][3]);
		part_x(to, "banks.ei", f->words[i][4]);
		part_x(to, "banks.mask", f->words[i][5]);
		part_x(to, "banks.level", f->words[i][6]);
	}
	part_x(to, "told_events", f->told);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	(void)clock;
	for (uint32 i = 0U; i < BANKS; i++) {
		for (uint32 j = 0U; each[j] != NULL; j++) {
			char name[32];

			snprintf(name, sizeof(name), "%s[%u]", each[j], i);
			PART_CHECK((part_value(saved, name) & ~valid(i)) == 0U, "C01");
		}
		PART_CHECK(part_value(saved, "told_events") || !part_value(saved, i ? "banks.mask[1]" : "banks.mask[0]"),
			"C02");
	}
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 sizes[] = { 4U, 4U, 4U, 4U, 1U, 2U, 8U };
	uint32 what = part_random(random, 100U);
	uint32 bank = part_random(random, BANKS);
	uint32 offset = 4U * part_random(random, 16U);
	uint32 value = part_random(random, UINT32_MAX);

	(void)context;
	if (what < 25U) {
		uint32 line = 32U * bank + part_random(random, widths[bank]);
		uint32 level = part_random(random, 2U);
		return (PartEvent){ LINE, line, level };
	}
	if (what < 45U) {
		offset = 0x20U * bank + (what < 35U ? DATA : IODIR);
	}
	if (what < 70U) {
		return (PartEvent){ WRITE, AT_SIZE(offset, 4U), value };
	}
	if (what < 90U) {
		return (PartEvent){ READ, AT_SIZE(offset, 4U), 0U };
	}
	if (what < 98U) {
		uint32 byte = part_random(random, 4U);
		uint32 size = PART_PICK(random, sizes);
		return (PartEvent){ WRITE, AT_SIZE(offset + byte, size), value };
	}
	return (PartEvent){ what == 98U ? RESET : TICK, 0U, 0U };
}

#define W(offset, value, outputs) { 0U, { WRITE, AT_SIZE(offset, 4U), value }, 0, outputs }
#define R(offset, result) { 0U, { READ, AT_SIZE(offset, 4U), 0U }, result, "" }
#define IN(pin, level) { 0U, { LINE, pin, level }, 0, "" }
#define BAD(op, offset, size) { 0U, { op, AT_SIZE(offset, size), 0U }, -1, "" }
#define DO_RESET { 0U, { RESET, 0U, 0U }, 0, "" }

static const PartStep f01[] = {
	R(0U, 0U), R(DATA, 0U), R(IODIR, 7U), R(0x28U, UINT32_MAX), R(0x3CU, 0U),
	BAD(READ, -4, 4U), BAD(WRITE, 0x40U, 4U), BAD(READ, 2U, 4U), BAD(WRITE, DATA, 2U),
	{ 0U, { TICK, 0U, 0U }, -1, "" }
};
static const PartStep f02[] = {
	W(DATA, 5U, ""), R(DATA, 0U), W(IODIR, 2U, "h0 h2 v5"), IN(1U, 1U), R(DATA, 7U),
	W(DATA, 4U, "l0 h2 v6"), W(DATA, 0xFFFFFFFCU, ""), W(IODIR, 0xFFFFFFFAU, ""), R(IODIR, 2U)
};
static const PartStep f03[] = {
	W(IODIR, 6U, "l0 v0"), IN(0U, 1U), R(DATA, 0U), W(IODIR, 7U, ""), R(DATA, 1U),
	W(DATA, 2U, ""), DO_RESET, R(DATA, 1U), W(IODIR, 5U, "l1 v1")
};
static const PartStep f04[] = {
	W(0x24U, 0x80000001U, ""), W(0x28U, 0x7FFFFFFEU, "h32 h63 v2147483649"),
	IN(33U, 1U), R(0x24U, 0x80000003U), R(DATA, 0U), W(0x24U, 1U, "h32 l63 v3")
};
static const PartStep f05[] = {
	W(0U, 0xFFFFFFFFU, ""), W(0x0CU, 9U, ""), W(0x10U, 2U, ""), W(0x18U, 4U, ""),
	W(MASK, 8U, ""), R(MASK, 0U), W(MASK, 1U, "w0"), IN(0U, 1U), R(STAT, 0U),
	W(STAT, UINT32_MAX, ""), R(STAT, 0U), R(0U, 7U), R(0x0CU, 1U), R(0x10U, 2U), R(0x18U, 4U),
	W(MASK, 0U, ""), W(0x34U, 1U, ""), DO_RESET, R(MASK, 0U), W(MASK, 2U, "")
};
static const PartStep f06[] = {
	W(0x20U, 0x1234U, ""), W(0x2CU, 1U, ""), W(0x30U, 2U, ""), W(0x34U, 4U, "w0"),
	W(0x38U, 8U, ""), R(0x20U, 0x1234U), R(0x2CU, 1U), R(0x30U, 2U), R(0x34U, 4U), R(0x38U, 8U)
};

static std_bool pending(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->words[0][1] == 5U && f->words[0][2] == 7U;
}

static std_bool hidden(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->outside[0] == 1U && f->words[0][2] == 6U;
}

static std_bool warned(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->told && f->words[0][5] == 0U && f->words[1][5] == 0U;
}

static std_bool enabled(const void *context)
{
	return ((const F *)context)->words[0][5] != 0U;
}

static std_bool always(const void *context)
{
	(void)context;
	return TRUE;
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = { 0U, 1U };
	static const PartScript scripts[] = {
		PART_SCRIPT("F01", 0U, f01), PART_SCRIPT("F02", 0U, f02), PART_SCRIPT("F03", 0U, f03),
		PART_SCRIPT("F04", 0U, f04), PART_SCRIPT("F05", 0U, f05), PART_SCRIPT("F06", 0U, f06)
	};
	static const PartMoment moments[] = { {"S01", pending}, {"S02", hidden}, {"S03", warned} };
	static const PartBad bad[] = {
		{"C01", "banks.latch[0]", 8U, always}, {"C02", "told_events", 0U, enabled}
	};
	const PartCheck check = {
		.name = "brcmstb-gpio", .state = model->state, .configs = 1U, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = { TICK, 0U, 0U }, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .runs = 6U, .steps = 300U
	};

	return part_check_main(&check, argc, argv);
}
