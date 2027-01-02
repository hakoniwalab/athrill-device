/* SPDX-License-Identifier: MIT */
#include "test_check.h"
#include <stdlib.h>

static unsigned allocations, releases;
static int fail;

static void *counted_calloc(size_t count, size_t size)
{
	allocations++;
	return fail ? NULL : calloc(count, size);
}

static void counted_free(void *object)
{
	releases++;
	free(object);
}

#define calloc counted_calloc
#define free counted_free
#include "athrill_timer_common_impl.h"
#undef calloc
#undef free

#include "timer/timer_world.h"

static void init(void *object)
{
	((AthrillTimerBase *)object)->asserted = TRUE;
}

static void lifetime(void)
{
	World w = { .base = 4, .size = 32, .config = {25, 16} };
	const AthrillDeviceNodeOps ops = { .get_reg = region, .get_u32 = property };
	w.node = (AthrillDeviceNode){ 9, "/timer", "timer", &ops, &w };
	AthrillDeviceTargetOps callbacks = target;
	const AthrillDeviceCreateArgs args = { &callbacks, &w, &w.node };
	void *object = NULL;
	callbacks.time_now = NULL;
	TEST_CHECK(athrill_timer_create(&args, &object, sizeof(AthrillTimerBase), 32, 0, init) == -1);
	callbacks = target;
	callbacks.time_frequency_hz = NULL;
	TEST_CHECK(athrill_timer_create(&args, &object, sizeof(AthrillTimerBase), 32, 0, init) == -1);
	callbacks = target;
	callbacks.irq_set = NULL;
	TEST_CHECK(athrill_timer_create(&args, &object, sizeof(AthrillTimerBase), 32, 0, init) == -1);
	callbacks = target;
	callbacks.irq_is_active = NULL;
	TEST_CHECK(athrill_timer_create(&args, &object, sizeof(AthrillTimerBase), 32, 0, init) == -1);
	callbacks = target;
	TEST_CHECK(!allocations && !releases);
	fail = 1;
	TEST_CHECK(athrill_timer_create(&args, &object, sizeof(AthrillTimerBase), 32, 0, init) == -1);
	TEST_CHECK(!object && allocations == 1 && !releases);
	fail = 0;
	w.size = 31;
	TEST_CHECK(athrill_timer_create(&args, &object, sizeof(AthrillTimerBase), 32, 0, init) == -1);
	TEST_CHECK(!object && allocations == 2 && releases == 1);
	w.size = 32;
	w.base = 5;
	TEST_CHECK(athrill_timer_create(&args, &object, sizeof(AthrillTimerBase), 32, 0, init) == -1);
	TEST_CHECK(!object && allocations == 3 && releases == 2);
	w.base = 4;
	TEST_CHECK(!athrill_timer_create(&args, &object, sizeof(AthrillTimerBase), 32, 0, init));
	AthrillTimerBase *timer = object;
	TEST_CHECK(timer->asserted && timer->base == 4);
	AthrillDeviceResourceOps links = resources;
	const AthrillDeviceConnectArgs connect = { &links, &w };
	links.get_interrupt = NULL;
	TEST_CHECK(athrill_timer_connect(timer, &connect) == -1);
	links = resources;
	links.request_tick = NULL;
	TEST_CHECK(athrill_timer_connect(timer, &connect) == -1);
	links = resources;
	TEST_CHECK(!athrill_timer_connect(timer, &connect));
	TEST_CHECK(timer->hz == 16 && timer->irq.value == 17);
	TEST_CHECK(athrill_timer_access(timer, 34, 2, 2, 32));
	TEST_CHECK(!athrill_timer_access(timer, 35, 2, 2, 32));
	TEST_CHECK(!athrill_timer_access(timer, 36, 2, 2, 32));
	TEST_CHECK(!athrill_timer_access(timer, 4, 4, 2, 32));
	TEST_CHECK(!athrill_timer_access(timer, 2, 2, 2, 32));
	athrill_timer_destroy(object);
	TEST_CHECK(allocations == 4 && releases == 3);
}

static void time_steps(void)
{
	AthrillTimerBase timer = { .rate = {25}, .hz = 16 };
	uint64 last = 0;
	TEST_CHECK(athrill_timer_elapsed(&timer, 7, &last) == 4);
	TEST_CHECK(!athrill_timer_elapsed(&timer, 6, &last) && last == 4);
	TEST_CHECK(athrill_timer_elapsed(&timer, 11, &last) == 3);
	uint32 phase = 1;
	TEST_CHECK(athrill_timer_steps(3, 2, &phase) == 2 && !phase);
	phase = 127;
	TEST_CHECK(athrill_timer_steps(UINT64_MAX, 128, &phase) == (1ULL << 57) && phase == 126);
	TEST_CHECK(athrill_timer_due(&timer, 11, 2, 4, 1) == 11);
	TEST_CHECK(athrill_timer_due(&timer, 11, UINT64_MAX, 1, 0) == ATHRILL_DEVICE_NO_EVENT);
	timer.rate.hz = 1ULL << 32;
	timer.hz = 1;
	TEST_CHECK(athrill_timer_due(&timer, 0, 1ULL << 32, 1, 0) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(athrill_timer_due(&timer, 0, UINT32_MAX, 1, 0) == (uint64)UINT32_MAX << 32);
	TEST_CHECK(athrill_timer_due(&timer, 0, (1ULL << 32) + 1, 1, 0) == ATHRILL_DEVICE_NO_EVENT);
	timer.rate.hz++;
	TEST_CHECK(athrill_timer_due(&timer, 0, 1, 1, 0) == timer.rate.hz);
	timer.rate.hz = 1ULL << 40;
	timer.hz = 16;
	TEST_CHECK(athrill_timer_due(&timer, 0, 1ULL << 28, 1, 0) == ATHRILL_DEVICE_NO_EVENT);
	timer.rate.hz = timer.hz = 10;
	TEST_CHECK(athrill_timer_due(&timer, UINT64_MAX - 1, 1, 1, 0) == 1);
	TEST_CHECK(athrill_timer_due(&timer, UINT64_MAX - 1, 2, 1, 0) == ATHRILL_DEVICE_NO_EVENT);
}

int main(void)
{
	lifetime();
	time_steps();
	return 0;
}
