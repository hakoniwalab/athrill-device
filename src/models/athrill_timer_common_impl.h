/* SPDX-License-Identifier: MIT */
#ifndef ATHRILL_TIMER_COMMON_IMPL_H
#define ATHRILL_TIMER_COMMON_IMPL_H

#include "athrill_clock_rate.h"
#include "athrill_part.h"

#include <stddef.h>
#include <stdlib.h>

typedef struct {
	AthrillDeviceCreateArgs create;
	AthrillDeviceConnectArgs connection;
	AthrillDeviceIrqLine irq;
	AthrillClockRate rate;
	uint64 base, hz;
	std_bool asserted;
} AthrillTimerBase;

static inline void athrill_timer_destroy(void *instance)
{
	free(instance);
}

static inline sint32 athrill_timer_create(const AthrillDeviceCreateArgs *args, void **instance,
	size_t bytes, uint32 minimum, size_t offset, void (*init)(void *))
{
	const AthrillDeviceTargetOps *ops = args->target_ops;
	if (!ops || !ops->time_now || !ops->time_frequency_hz || !ops->irq_set || !ops->irq_is_active) {
		return -1;
	}
	void *object = calloc(1U, bytes);
	if (!object) {
		return -1;
	}
	AthrillTimerBase *t = (AthrillTimerBase *)((unsigned char *)object + offset);
	t->create = *args;
	t->rate.hz = ops->time_frequency_hz(args->target);
	if (!t->rate.hz || athrill_part_region(args->node, "timer", minimum, &t->base)) {
		athrill_timer_destroy(object);
		return -1;
	}
	init(object);
	*instance = object;
	return 0;
}

static inline sint32 athrill_timer_connect(AthrillTimerBase *t, const AthrillDeviceConnectArgs *args)
{
	const AthrillDeviceNode *node = t->create.node;
	const AthrillDeviceResourceOps *ops = args->resources;
	uint32 hz;
	if (!ops || !ops->get_interrupt || !ops->request_tick ||
	    ops->get_interrupt(args->context, NULL, 0U, &t->irq)) {
		return -1;
	}
	if (node->ops->get_u32 && !node->ops->get_u32(node->context, "clock-frequency", 0U, &hz)) {
		t->hz = hz;
	} else if (ops->struct_size < offsetof(AthrillDeviceResourceOps, get_fixed_clock) + sizeof(ops->get_fixed_clock) ||
	    !ops->get_fixed_clock || ops->get_fixed_clock(args->context, 0U, &t->hz)) {
		return -1;
	}
	if (!t->hz || t->hz > 4000000000U) {
		return -1;
	}
	t->connection = *args;
	return 0;
}

static inline uint64 athrill_timer_now(const AthrillTimerBase *t)
{
	return t->create.target_ops->time_now(t->create.target);
}

static inline uint64 athrill_timer_elapsed(const AthrillTimerBase *t, uint64 clock, uint64 *last)
{
	uint64 input = athrill_clock_to_units(t->rate, clock, t->hz);
	uint64 elapsed = input > *last ? input - *last : 0U;
	*last += elapsed;
	return elapsed;
}

static inline uint64 athrill_timer_steps(uint64 elapsed, uint32 divisor, uint32 *phase)
{
	/* Split before adding the phase, even for a full 64-bit interval. */
	uint64 partial = *phase + elapsed % divisor;
	uint64 steps = elapsed / divisor + partial / divisor;
	*phase = (uint32)(partial % divisor);
	return steps;
}

static inline uint64 athrill_timer_due(const AthrillTimerBase *t, uint64 clock,
	uint64 steps, uint32 divisor, uint32 phase)
{
	if (steps == UINT64_MAX) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	/* Measure from the start of this second, preserving the fractional input clock. */
	uint64 within = clock % t->rate.hz;
	uint64 units = athrill_clock_to_units(t->rate, within, t->hz) + steps * divisor - phase;
	if (units / t->hz > UINT64_MAX / t->rate.hz) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	uint64 due = athrill_clock_at_units_up(t->rate, units, t->hz);
	return due > within && due - within <= UINT64_MAX - clock ? due - within : ATHRILL_DEVICE_NO_EVENT;
}

static inline void athrill_timer_irq(AthrillTimerBase *t, std_bool tick,
	std_bool (*asked)(const void *), const void *instance)
{
	const AthrillDeviceTargetOps *ops = t->create.target_ops;
	void *target = t->create.target;
	std_bool repeat = tick && asked(instance) && !ops->irq_is_active(target, t->irq);
	std_bool high = asked(instance);
	if (high != t->asserted || (repeat && high)) {
		t->asserted = high;
		(void)ops->irq_set(target, t->irq, high);
	}
}

static inline void athrill_timer_result(AthrillDeviceTickResult *result, uint64 interval)
{
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = interval;
}

static inline std_bool athrill_timer_access(const AthrillTimerBase *t, uint64 address,
	uint32 size, uint32 width, uint32 window)
{
	return size == width && !(address % width) && address >= t->base && address - t->base < window;
}

#endif
