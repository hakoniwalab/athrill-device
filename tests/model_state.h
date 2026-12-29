/* Common target for the AM1808 and register block state tests.
 * SPDX-License-Identifier: MIT
 */
#ifndef TEST_MODEL_STATE_H
#define TEST_MODEL_STATE_H

#include "athrill_aintc.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

#define BASE 0x01c20000U
#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef struct {
	const AthrillDeviceModelOps *model;
	AthrillDeviceNode node;
	void *device;
	std_bool restoring, checking;
	uint64 clock;
	AthrillAintc irq;
	std_bool levels[144];
	AthrillDeviceGpioEdge edges[144];
	void *pins[144];
	uint64 calls[64][4];
	unsigned count;
} Target;

static Target *target(void *context)
{
	Target *t = context;
	TEST_CHECK(!t->checking);
	return t;
}

static void record(Target *t, uint64 op, uint64 index, uint64 value)
{
	TEST_CHECK(t->count < COUNT(t->calls));
	uint64 *call = t->calls[t->count++];
	call[0] = t->clock;
	call[1] = op;
	call[2] = index;
	call[3] = value;
}

static std_bool restoring(void *context)
{
	return target(context)->restoring;
}

static inline sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)target(context);
	if (index != 0) {
		return -1;
	}
	*address = BASE;
	*size = 0x1000;
	return 0;
}

static inline sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	Target *t = target(context);
	record(t, 'I', line.value, high);
	athrill_aintc_set_line(&t->irq, (uint32)line.value, high);
	return 0;
}

static void start(Target *t, const AthrillDeviceModelOps *model, const char *name,
	const AthrillDeviceNodeOps *node, const AthrillDeviceTargetOps *ops,
	const AthrillDeviceResourceOps *resources, std_bool restore)
{
	t->restoring = restore;
	t->model = model;
	t->node = (AthrillDeviceNode){ .path = "/test", .matched_compatible = name, .ops = node, .context = t };
	athrill_aintc_reset(&t->irq);
	AthrillDeviceCreateArgs create = {ops, t, &t->node};
	AthrillDeviceConnectArgs connect = {resources, t};
	TEST_CHECK(model->create(&create, &t->device) == 0);
	TEST_CHECK(model->connect(t->device, &connect) == 0);
	TEST_CHECK(model->reset(t->device) == 0);
}

static uint64 read_reg(Target *t, uint32 offset, uint32 size)
{
	uint64 value;
	TEST_CHECK(t->model->mmio->read(t->device, BASE + offset, size, &value) == 0);
	return value;
}

static void write_reg(Target *t, uint32 offset, uint32 size, uint32 value)
{
	TEST_CHECK(t->model->mmio->write(t->device, BASE + offset, size, value) == 0);
}

static void restore(Target *a, Target *b)
{
	b->clock = a->clock;
	b->irq = a->irq;
	memcpy(b->levels, a->levels, sizeof(b->levels));
	a->checking = b->checking = TRUE;
	state_check(a->model->state, a->device, b->device);
	a->checking = b->checking = b->restoring = FALSE;
}

static void compare_calls(const Target *a, const Target *b)
{
	TEST_CHECK(a->count == b->count);
	TEST_CHECK(memcmp(a->calls, b->calls, a->count * sizeof(a->calls[0])) == 0);
	TEST_CHECK(memcmp(a->irq.levels, b->irq.levels, sizeof(a->irq.levels)) == 0);
	TEST_CHECK(memcmp(a->irq.raw, b->irq.raw, sizeof(a->irq.raw)) == 0);
	TEST_CHECK(memcmp(a->levels, b->levels, sizeof(a->levels)) == 0);
}

typedef struct {
	enum { WRITE, READ, WRITE_BYTE, TICK, DRIVE, ACK, CHECK_IRQ, SELECT } op;
	uint32 offset;
	uint64 value, clock;
} Step;

static void open_model(Target *t, const char *name, std_bool restoring);
static void step(Target *t, const Step *s);
static void compare(const Target *a, const Target *b);

static void run(const char *name, const Step *steps, size_t count)
{
	for (size_t cut = 0; cut <= count; cut++) {
		Target a = {0}, b = {0};
		open_model(&a, name, FALSE);
		for (size_t i = 0; i < cut; i++) {
			a.count = 0;
			step(&a, &steps[i]);
		}
		open_model(&b, name, TRUE);
		a.count = b.count = 0;
		restore(&a, &b);
		compare(&a, &b);
		for (size_t i = cut; i < count; i++) {
			a.count = b.count = 0;
			step(&a, &steps[i]);
			step(&b, &steps[i]);
			compare_calls(&a, &b);
			compare(&a, &b);
		}
		a.model->destroy(a.device);
		b.model->destroy(b.device);
	}
}

#endif
