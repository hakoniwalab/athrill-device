/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

enum { BASE = 0x01c00000, SINGLE = 0x01e30000, PARAM = 0x4000, STATIC = 8,
	COMPLETE = 1 << 20, CHAIN = 1 << 22 };

typedef struct {
	uint8 memory[256];
	unsigned calls, pulses;
	uint32 trace[128];
} Bus;

typedef struct {
	void *edma;
	const AthrillDeviceDmaProviderOps *provider;
	AthrillDeviceNode node;
	uint32 base;
	std_bool loading;
	Bus bus;
} Target;

static const AthrillDeviceModelOps *model = &athrill_device_am1808_edma_model;

static Target *target(void *context)
{
	Target *t = context;
	TEST_CHECK(!t->loading);
	return t;
}

static void record(Target *t, uint32 call)
{
	TEST_CHECK(t->bus.calls < sizeof(t->bus.trace) / sizeof(t->bus.trace[0]));
	t->bus.trace[t->bus.calls++] = call;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	Target *t = target(context);
	record(t, 0x10000 | (line.value << 1) | high);
	t->bus.pulses += high;
	return 0;
}

static sint32 read_memory(void *context, uint64 address, void *data, uint32 size)
{
	Target *t = target(context);
	TEST_CHECK(address + size <= sizeof(t->bus.memory));
	record(t, (address << 4) | size);
	memcpy(data, t->bus.memory + address, size);
	return 0;
}

static sint32 write_memory(void *context, uint64 address, const void *data, uint32 size)
{
	Target *t = target(context);
	TEST_CHECK(address + size <= sizeof(t->bus.memory));
	record(t, 0x20000 | (address << 4) | size);
	memcpy(t->bus.memory + address, data, size);
	return 0;
}

static sint32 window(void *context, uint32 index, uint64 *address, uint64 *size)
{
	TEST_CHECK(index == 0);
	*address = target(context)->base;
	*size = 0x8000;
	return 0;
}

static sint32 get_irq(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)target(context);
	(void)name;
	if (index >= 3) {
		return -1;
	}
	line->value = index;
	return 0;
}

static sint32 provide(void *context, const AthrillDeviceDmaProviderOps *ops, void *instance)
{
	Target *t = target(context);
	TEST_CHECK(instance == t->edma);
	t->provider = ops;
	return 0;
}

static void start(Target *t, uint32 base)
{
	static const AthrillDeviceNodeOps node_ops = { .get_reg = window };
	static const AthrillDeviceTargetOps ops = {
		.irq_set = irq, .memory_read = read_memory, .memory_write = write_memory
	};
	static const AthrillDeviceResourceOps resources = {
		.get_interrupt = get_irq, .dma_provide = provide
	};
	t->node = (AthrillDeviceNode){ .ops = &node_ops, .context = t };
	AthrillDeviceCreateArgs create = { &ops, t, &t->node };
	AthrillDeviceConnectArgs connect = { &resources, t };
	t->base = base;
	TEST_CHECK(model->create(&create, &t->edma) == 0);
	TEST_CHECK(model->connect(t->edma, &connect) == 0);
	TEST_CHECK(model->reset(t->edma) == 0);
	for (unsigned i = 0; i < 64; i++) {
		t->bus.memory[i] = i + 1;
	}
}

static uint32 read_reg(Target *t, unsigned offset)
{
	uint64 value;
	TEST_CHECK(model->mmio->read(t->edma, t->base + offset, 4, &value) == 0);
	return value;
}

static void write_reg(Target *t, unsigned offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(t->edma, t->base + offset, 4, value) == 0);
}

static void compare(Target *a, Target *b)
{
	TEST_CHECK(a->bus.calls == b->bus.calls && a->bus.pulses == b->bus.pulses);
	TEST_CHECK(!memcmp(a->bus.trace, b->bus.trace, a->bus.calls * sizeof(uint32)));
	TEST_CHECK(!memcmp(a->bus.memory, b->bus.memory, sizeof(a->bus.memory)));
	for (unsigned i = 0x400; i < 0x480; i += 4) {
		TEST_CHECK(read_reg(a, i) == read_reg(b, i));
	}
	for (unsigned i = 0x600; i <= 0x604; i += 4) {
		TEST_CHECK(read_reg(a, i) == read_reg(b, i));
	}
	for (unsigned i = 0x1000; i < 0x1100; i += 4) {
		TEST_CHECK(read_reg(a, i) == read_reg(b, i));
	}
	for (unsigned i = PARAM; i < 0x5000; i += 4) {
		TEST_CHECK(read_reg(a, i) == read_reg(b, i));
	}
}

static uint64 bad_queue(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
{
	(void)context;
	(void)type;
	(void)field;
	(void)most;
	if (!strcmp(name, "state.queues[i].bypass")) {
		return TRUE;
	}
	return !strcmp(name, "state.queues[i].direct") ? 0xc8 : 0;
}

static void refuse(void *context, const char *reason)
{
	TEST_CHECK(reason && *reason);
	*(std_bool *)context = TRUE;
}

/* The first channel chains to itself. Eight others wait for it to yield. */
static const struct {
	enum { WRITE, READ, LINE, SET } op;
	unsigned offset;
	uint32 value;
} steps[] = {
	{WRITE, 0x340, 0x600}, {WRITE, 0x348, 0x800}, {WRITE, 0x380, 0x80},
	{WRITE, 0x284, 0x12}, {WRITE, 0x620, 0x410},
	{WRITE, 0x240, 0x11111110}, {WRITE, 0x244, 1},
	{SET, 1, 0}, {SET, 2, 0}, {SET, 3, 0}, {SET, 4, 0}, {SET, 5, 0}, {SET, 6, 0}, {SET, 7, 0}, {SET, 8, 0},
	{WRITE, 0x1010, 0x1fe}, {WRITE, 0x31c, 2},
	{WRITE, PARAM, STATIC | CHAIN}, {WRITE, PARAM + 8, 0x10000},
	{WRITE, 0x1010, 0x1ff}, {READ, 0x318, 0x10002},
	{WRITE, PARAM, STATIC}, {READ, 0x1068, 0},
	{WRITE, 0x31c, 0x10002}, {READ, 0x318, 0},
	{WRITE, PARAM + 9 * 32, COMPLETE | (9 << 12)},
	{WRITE, PARAM + 9 * 32 + 4, 32}, {WRITE, PARAM + 9 * 32 + 8, 0x20004},
	{WRITE, PARAM + 9 * 32 + 12, 128}, {WRITE, PARAM + 9 * 32 + 16, 0x40004},
	{WRITE, PARAM + 9 * 32 + 20, 0xffff}, {WRITE, PARAM + 9 * 32 + 28, 1},
	{LINE, 9, 1}, {LINE, 9, 1}, {LINE, 9, 0}, {LINE, 9, 1}, {READ, 0x300, 0x200},
	{WRITE, 0x308, 0x200}, {WRITE, 0x1030, 0x200}, {LINE, 9, 1}, {LINE, 9, 0},
	{LINE, 9, 1}, {LINE, 9, 0}, {READ, 0x1068, 0x200}, {READ, 0x1050, 0},
	{WRITE, 0x2060, 0x200}, {WRITE, 0x2070, 0x200},
	{SET, 127, 0}, {WRITE, 0x21c, (127 << 5) | (7 << 2)}, {WRITE, 0x260, 1U << 28},
	{WRITE, 0x208c, 0x80}, {WRITE, 0x4ffc, 1}, {READ, 0x1084, 0x80},
	{WRITE, PARAM + 8, 0}, {WRITE, 0x21c, 0}, {WRITE, PARAM, 0}, {READ, 0x310, 0x80},
	{WRITE, 0x314, 0x80}, {WRITE, 0x2094, 0x80}, {READ, 0x1090, 0}
};

static void step(Target *t, unsigned i)
{
	unsigned offset = steps[i].offset;
	uint32 value = steps[i].value;
	switch (steps[i].op) {
	case WRITE:
		write_reg(t, offset, value);
		break;
	case READ:
		if (offset == 0x318 && t->base == SINGLE) {
			value &= ~2U;
		}
		TEST_CHECK(read_reg(t, offset) == value);
		break;
	case LINE: {
		AthrillDeviceDmaRequestLine line = { .cell_count = 1, .cells = { offset } };
		TEST_CHECK(t->provider->request(t->edma, &line, value) == 0);
		break;
	}
	case SET: {
		unsigned base = PARAM + 32 * offset;
		write_reg(t, base, STATIC);
		write_reg(t, base + 4, offset % 64);
		write_reg(t, base + 8, 0x10001);
		write_reg(t, base + 12, 64 + offset);
		write_reg(t, base + 28, 1);
		break;
	}
	}
}

static void run(uint32 base)
{
	unsigned count = sizeof(steps) / sizeof(steps[0]);
	for (unsigned cut = 0; cut <= count; cut++) {
		Target a = {0}, b = {0};
		start(&a, base);
		for (unsigned i = 0; i < cut; i++) {
			step(&a, i);
		}
		start(&b, base);
		b.bus = a.bus;
		a.loading = b.loading = TRUE;
		if (!cut) {
			std_bool refused = FALSE;
			AthrillStateIo io = {
				.mode = ATHRILL_STATE_CHECK, .context = &refused, .value = bad_queue, .refuse = refuse
			};
			model->state->fields(b.edma, &io);
			TEST_CHECK(refused);
		}
		state_check(model->state, a.edma, b.edma);
		a.loading = b.loading = FALSE;
		compare(&a, &b);
		for (unsigned i = cut; i < count; i++) {
			step(&a, i);
			step(&b, i);
			compare(&a, &b);
		}
		TEST_CHECK(!memcmp(a.bus.memory + 128, a.bus.memory + 32, 8));
		TEST_CHECK(a.bus.memory[191] == 64 && a.bus.memory[72] == 9);
		TEST_CHECK(a.bus.pulses == (base == SINGLE ? 4U : 5U));
		model->destroy(a.edma);
		model->destroy(b.edma);
	}
}

int main(void)
{
	run(BASE);
	run(SINGLE);
	return 0;
}
