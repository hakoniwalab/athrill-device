/* SPDX-License-Identifier: MIT */
#include "athrill_device_if.h"
#include "athrill_clock_rate.h"
#include "../test_check.h"

#include <string.h>

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef struct {
	uint64 machine, hz;
} Config;

typedef struct {
	uint64 base, size, clock, fixed;
	Config config;
	AthrillDeviceNode node;
	const AthrillDeviceModelOps *model;
	void *instance;
	std_bool busy, high, missing_irq, use_fixed;
	uint32 calls, requests;
	uint64 interval;
} World;

static sint32 region(void *ctx, uint32 index, uint64 *base, uint64 *size)
{
	World *w = ctx;
	TEST_CHECK(!index);
	*base = w->base;
	*size = w->size;
	return 0;
}

static sint32 property(void *ctx, const char *name, uint32 index, uint32 *value)
{
	World *w = ctx;
	if (strcmp(name, "clock-frequency") || index || w->use_fixed) {
		return -1;
	}
	*value = (uint32)w->config.hz;
	return 0;
}

static sint32 fixed_clock(void *ctx, uint32 index, uint64 *value)
{
	World *w = ctx;
	TEST_CHECK(!index);
	*value = w->fixed;
	return w->fixed ? 0 : -1;
}

static sint32 interrupt(void *ctx, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	World *w = ctx;
	TEST_CHECK(!name && !index);
	line->value = 17;
	return w->missing_irq ? -1 : 0;
}

static sint32 irq(void *ctx, AthrillDeviceIrqLine line, std_bool high)
{
	World *w = ctx;
	TEST_CHECK(line.value == 17);
	w->high = high;
	w->calls++;
	return 0;
}

static std_bool active(void *ctx, AthrillDeviceIrqLine line)
{
	TEST_CHECK(line.value == 17);
	return ((World *)ctx)->busy;
}

static void request(void *ctx)
{
	((World *)ctx)->requests++;
}

static uint64 now(void *ctx)
{
	return ((World *)ctx)->clock;
}

static uint64 frequency(void *ctx)
{
	return ((World *)ctx)->config.machine;
}

static const AthrillDeviceTargetOps target = {
	.irq_set = irq, .irq_is_active = active, .time_now = now, .time_frequency_hz = frequency
};
static const AthrillDeviceResourceOps resources = {
	.struct_size = sizeof(resources), .get_interrupt = interrupt, .get_fixed_clock = fixed_clock,
	.request_tick = request
};

static sint32 open_timer(World *w, const AthrillDeviceModelOps *model)
{
	static const AthrillDeviceNodeOps node = { .get_reg = region, .get_u32 = property };
	w->node = (AthrillDeviceNode){ 9, "/timer", model->state->type, &node, w };
	w->model = model;
	const AthrillDeviceCreateArgs create = { &target, w, &w->node };
	const AthrillDeviceConnectArgs connect = { &resources, w };
	if (model->create(&create, &w->instance)) {
		return -1;
	}
	if (model->connect(w->instance, &connect)) {
		model->destroy(w->instance);
		return -1;
	}
	TEST_CHECK(!model->reset(w->instance));
	return 0;
}

static uint32 read_word(World *w, uint32 offset)
{
	uint64 value = UINT64_MAX;
	TEST_CHECK(!w->model->mmio->read(w->instance, w->base + offset, 4, &value));
	TEST_CHECK(value <= UINT32_MAX);
	return (uint32)value;
}

static void write_word(World *w, uint32 offset, uint32 value)
{
	TEST_CHECK(!w->model->mmio->write(w->instance, w->base + offset, 4, value));
}

static uint64 tick(World *w)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!w->model->tick(w->instance, w->clock, &result));
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	TEST_CHECK(result.next_event_interval);
	w->interval = result.next_event_interval;
	return w->interval;
}
