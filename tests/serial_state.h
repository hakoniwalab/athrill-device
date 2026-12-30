/* SPDX-License-Identifier: MIT */
#ifndef SERIAL_STATE_H
#define SERIAL_STATE_H

#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>

typedef struct {
	uint64 clock;
	unsigned call, value;
} Event;

typedef struct {
	void *chip;
	AthrillDeviceNode node;
	std_bool restoring, checking;
	uint64 clock;
	Event events[2048];
	unsigned count;
} Target;

static Target *target(void *context)
{
	Target *t = context;
	TEST_CHECK(!t->checking);
	return t;
}

static void record(Target *t, unsigned call, unsigned value)
{
	TEST_CHECK(t->count < sizeof(t->events) / sizeof(t->events[0]));
	t->events[t->count++] = (Event){t->clock, call, value};
}

static std_bool restoring(void *context)
{
	return target(context)->restoring;
}

static uint64 time_now(void *context)
{
	return target(context)->clock;
}

static uint64 frequency(void *context)
{
	(void)target(context);
	return 24000000;
}

static void wake(void *context)
{
	record(target(context), 'W', 0);
}

static void start(Target *t, const AthrillDeviceModelOps *model, const AthrillDeviceTargetOps *ops,
	const AthrillDeviceNode *node, const AthrillDeviceResourceOps *resources)
{
	AthrillDeviceCreateArgs create = {ops, t, node};
	AthrillDeviceConnectArgs connect = {resources, t};
	TEST_CHECK(model->create(&create, &t->chip) == 0);
	TEST_CHECK(model->connect(t->chip, &connect) == 0);
}

static uint64 tick_at(const AthrillDeviceModelOps *model, Target *t)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(model->tick(t->chip, t->clock, &result) == 0);
	TEST_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}

static void restore(const AthrillDeviceModelOps *model, Target *a, Target *b)
{
	b->clock = a->clock;
	b->count = a->count;
	memcpy(b->events, a->events, a->count * sizeof(Event));
	a->checking = b->checking = TRUE;
	state_check(model->state, a->chip, b->chip);
	a->checking = b->checking = b->restoring = FALSE;
}

static void compare_calls(const Target *a, const Target *b)
{
	TEST_CHECK(a->clock == b->clock && a->count == b->count);
	TEST_CHECK(!memcmp(a->events, b->events, a->count * sizeof(Event)));
}

#endif
