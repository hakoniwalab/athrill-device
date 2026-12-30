/* docs/design/state/esp32c3-system.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { READ, WRITE, RESET };
#ifndef ESP32S3
#define MODEL athrill_device_esp32c3_system_model
#define BASE 0x600c0000U
#define END 0x1000U
#define LAST (END - 4U)
#define LAST_VALUE 0x2007150U
#define MISC_VALUE 512U
#define FASTEST 0U
#else
#define MODEL athrill_device_esp32s3_system_model
#define BASE 0x600c0008U
#define END 0xff8U
#define LAST (END - 4U)
#define LAST_VALUE 0x2101220U
#define MISC_VALUE 0x600U
#define FASTEST 240000000U
#endif
#define ACCESS(offset, size) ((uint32)(offset) | ((uint64)(size) << 32))

static const AthrillDeviceModelOps *const model = &MODEL;
static const uint32 clocks[] = {40000000, 17500000};

typedef struct {
	void *device;
	std_bool restoring;
} World;

static void clock_changed(void *context, uint64 hz)
{
	/* The restore notification happens between events. The runtime test checks it. */
	if (!((World *)context)->restoring) {
		part_output('c', hz);
	}
}

static void batch(void *context)
{
	(void)context;
	part_output('e', 0);
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = index ? BASE + 0x38 : BASE;
	*size = index ? END - 0x38 : 0x28;
	return index < 2 ? 0 : -1;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)context;
	*data = clocks;
	*size = sizeof(clocks);
	return strcmp(name, "athrill,clock-frequencies");
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (index >= 2 || strcmp(name, "athrill,clock-frequencies")) {
		return -1;
	}
	*value = clocks[index];
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node_ops = {
		.struct_size = sizeof(node_ops), .get_reg = get_reg, .get_property = property, .get_u32 = cell
	};
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .set_cpu_clock = clock_changed, .end_batch = batch
	};
	AthrillDeviceNode node = {.path = "/system", .ops = &node_ops};
	World *world = calloc(1, sizeof(*world));
	AthrillDeviceCreateArgs args = {&ops, world, &node};

	(void)config;
	if (!world) {
		part_fail("no memory");
	}
	world->restoring = restoring;
	if (model->create(&args, &world->device) || model->reset(world->device)) {
		part_fail("the model does not start");
	}
	return world;
}

static void close_world(void *context)
{
	World *world = context;
	model->destroy(world->device);
	free(world);
}

static void *instance(void *context)
{
	return ((World *)context)->device;
}

static uint64 call(void *context, const PartEvent *event, uint64 clock)
{
	World *world = context;
	uint64 address = BASE + (uint32)event->a;
	uint32 size = event->a >> 32;
	uint64 value;

	(void)clock;
	world->restoring = FALSE;
	if (event->op == RESET) {
		return model->reset(world->device);
	}
	if (event->op == WRITE) {
		return (uint64)(int64_t)model->mmio->write(world->device, address, size, event->b);
	}
	return model->mmio->read(world->device, address, size, &value) ? UINT64_MAX : value;
}

#define LINES(X) X(Z01) X(A01) X(Q01) X(W01) X(W02) X(W03) X(W04)
PART_LINES(LINES);

typedef struct {
	uint32 reg[1024], hz;
} F;

static void start(void *context, unsigned config)
{
	F *f = context;

	(void)config;
	*f = (F){{[1] = 192, [2] = 12, [3] = 1, [4] = 0xf9c1e06f, [5] = MISC_VALUE, [7] = 510,
		[8] = 255, [9] = 0x2001001, [14] = 1, [15] = 1, [16] = 5, [18] = 0x7ff00000,
		[21] = 1, [22] = 1, [23] = 3, [24] = 3, [25] = 3, [26] = 3, [LAST / 4] = LAST_VALUE},
		20000000};
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static uint32 rate(uint32 sys, uint32 cpu, uint32 previous)
{
	static const uint32 pll[] = {80000000, 160000000, 0, 0, 80000000, 160000000, FASTEST, 0};
	uint32 divisor = 1 + sys % 1024;
	switch (sys / 1024) {
	case 0: return clocks[0] / divisor;
	case 1: return pll[cpu % 8] ? pll[cpu % 8] : previous;
	case 2: return clocks[1] / divisor;
	default: return previous;
	}
}

static uint64 formula(void *context, const PartEvent *event, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 offset = event->a, size = event->a >> 32;

	(void)clock;
	(void)known;
	if (event->op == RESET) {
		L(Z01);
		start(f, 0);
		part_output('c', f->hz);
		return 0;
	}
	if ((size != 1 && size != 2 && size != 4) || offset + (uint64)size > END ||
	    (offset < 56 && offset + size > 40)) {
		L(A01);
		return UINT64_MAX;
	}
	if (event->op == READ) {
		L(Q01);
		uint32 value = f->reg[offset / 4] >> (8 * (offset % 4));
		return value % (1ULL << (8 * size));
	}
	L(W01);
	for (unsigned i = 0; i < size; i++) {
		uint32 *word = &f->reg[(offset + i) / 4];
		uint32 factor = 1U << (8 * ((offset + i) % 4));
		*word -= (*word / factor % 256) * factor;
		*word += (event->b >> (8 * i) & 255) * factor;
	}
	L(W02);
	f->reg[22] %= 4096;
	uint32 next = rate(f->reg[22], f->reg[2], f->hz);
	if (next != f->hz) {
		L(W03);
		f->hz = next;
		part_output('c', next);
		part_output('e', 0);
	} else {
		L(W04);
	}
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (unsigned i = 0; i < END / 4; i++) {
		if (i < 10 || i >= 14) {
			part_x(to, "reg", f->reg[i]);
		}
	}
	part_x(to, "hz", f->hz);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	(void)context;
	(void)clock;
	uint32 sys = part_value(saved, "reg[18]");
	uint32 cpu = part_value(saved, "reg[2]");
	uint32 hz = part_value(saved, "hz");

	PART_CHECK(sys < 4096, "C01");
	PART_CHECK(hz == rate(sys, cpu, hz), "C02");
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 offsets[] = {7, 8, 9, 0x24, 0x27, 0x28, 0x38, 0x57, 0x58, 0x59, 0x5a, LAST, END - 1};
	static const uint32 sizes[] = {1, 2, 4};
	(void)context;
	unsigned choice = part_random(random, 20);
	if (!choice) {
		return (PartEvent){RESET, 0, 0};
	}
	uint32 offset = choice < 4 ? part_random(random, 4096) : PART_PICK(random, offsets);
	uint32 size = PART_PICK(random, sizes);
	return (PartEvent){choice < 7 ? READ : WRITE, ACCESS(offset, size), part_random(random, UINT32_MAX)};
}

#define W(offset, size, value, output) {0, {WRITE, ACCESS(offset, size), value}, 0, output}
#define R(offset, value) {0, {READ, ACCESS(offset, 4), 0}, value, ""}
static const PartStep switches[] = {
	{0, {RESET, 0, 0}, 0, "c20000000"}, R(8, 12), R(0x58, 1),
	W(0x58, 4, 0x400, "c80000000 e0"), W(8, 1, 1, "c160000000 e0"),
	W(0x58, 1, 2, ""), W(0x59, 1, 0xf0, "c13333333 e0"), R(0x58, 2),
	W(0x58, 2, 0x801, "c8750000 e0"), W(0x58, 2, 0xc00, ""), R(0x58, 0xc00),
	W(8, 1, 3, ""), W(0x58, 2, 0x400, ""), W(8, 1, 0, "c80000000 e0"),
	/* 240 MHz, from the PLL's 480 only */
#ifndef ESP32S3
	W(8, 1, 6, ""), W(8, 1, 2, "")
#else
	W(8, 1, 6, "c240000000 e0"), W(8, 1, 2, ""), W(8, 1, 1, "c160000000 e0"), W(8, 1, 2, "")
#endif
};
static const PartStep accesses[] = {
	W(0x38, 4, 0x12345678, ""), R(0x38, 0x12345678),
	W(0x57, 4, 0xfff80100, "c8750000 e0"), R(0x58, 0x801),
	W(END - 1, 1, 0xab, ""), R(LAST, 0xab000000U | (LAST_VALUE & 0xffffffU)),
	{0, {READ, ACCESS(0x28, 4), 0}, -1, ""}, {0, {WRITE, ACCESS(0x26, 4), 0}, -1, ""}
};

static std_bool valid_clock(const void *context)
{
	const F *f = context;
	return f->reg[22] < 0x400 || (f->reg[22] < 0x800 && (f->reg[2] % 4 < 2 || (FASTEST && f->reg[2] % 8 == 6))) ||
	       (f->reg[22] >= 0x800 && f->reg[22] < 0xc00);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1};
	static const PartScript scripts[] = {
		PART_SCRIPT("F01 clock changes", 0, switches), PART_SCRIPT("F02 windows and lanes", 0, accesses)
	};
	static const PartBad bad[] = {
		{"C02", "hz", 1, valid_clock}
	};
	static const PartNeedless needless[] = {
		{"refuse read-only SYSCLK_CONF bits", "the selector uses only two bits"},
		{"refuse inconsistent CPU clock", "the frequency is an output only"}
	};
	const PartCheck check = {
#ifndef ESP32S3
		.name = "esp32c3-system",
#else
		.name = "esp32s3-system",
#endif
		.state = model->state, .configs = 1, .open = open_world,
		.close = close_world, .instance = instance, .model = call, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts,
		.script_count = PART_COUNT(scripts), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless)
	};
	return part_check_main(&check, argc, argv);
}
