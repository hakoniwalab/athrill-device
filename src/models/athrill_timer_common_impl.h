/* SPDX-License-Identifier: MIT */
/* Shaped by one part so far. */
#ifndef ATHRILL_TIMER_COMMON_IMPL_H
#define ATHRILL_TIMER_COMMON_IMPL_H

#include "athrill_clock_rate.h"
#include "athrill_part.h"

#include <stddef.h>
#include <stdlib.h>

typedef struct {
	uint32 window, control_offset, reset, clear_mask, clear_value;
	uint32 run_mask, run_value, prescaler_mask;
	uint32 channels, flags[4], rollover;
} AthrillTimerLayout;

typedef struct {
	const AthrillTimerLayout *layout;
	uint32 *control, *prescaler, *enable, *status, *compare[4];
	AthrillDeviceCreateArgs create;
	AthrillDeviceConnectArgs connection;
	AthrillDeviceIrqLine irq;
	AthrillClockRate rate;
	uint64 base, hz;
	std_bool asserted;
	uint32 count, phase;
	uint64 last;
} AthrillTimer;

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
	AthrillTimer *t = (AthrillTimer *)((unsigned char *)object + offset);
	t->create = *args;
	t->rate.hz = ops->time_frequency_hz(args->target);
	if (!t->rate.hz || athrill_part_region(args->node, "timer", minimum, &t->base)) {
		free(object);
		return -1;
	}
	init(object);
	*instance = object;
	return 0;
}

static inline sint32 athrill_timer_connect(AthrillTimer *t, const AthrillDeviceConnectArgs *args)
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

static inline uint64 athrill_timer_now(const AthrillTimer *t)
{
	return t->create.target_ops->time_now(t->create.target);
}

static inline std_bool athrill_timer_running(const AthrillTimer *t)
{
	return (*t->control & t->layout->run_mask) == t->layout->run_value;
}

static inline uint32 athrill_timer_divisor(const AthrillTimer *t)
{
	return (*t->prescaler & t->layout->prescaler_mask) + 1U;
}

/* A match at the current count is a full turn away. */
static inline uint64 athrill_timer_distance(uint32 count, uint32 match)
{
	uint32 delta = match - count;
	return delta ? delta : (1ULL << 32);
}

static inline void athrill_timer_irq(AthrillTimer *t, std_bool tick)
{
	const AthrillDeviceTargetOps *ops = t->create.target_ops;
	void *target = t->create.target;
	std_bool repeat = tick && (*t->status & *t->enable) && !ops->irq_is_active(target, t->irq);
	std_bool high = (*t->status & *t->enable) != 0U;
	if (high != t->asserted || (repeat && high)) {
		t->asserted = high;
		(void)ops->irq_set(target, t->irq, high);
	}
}

static inline void athrill_timer_advance(AthrillTimer *t, uint64 clock, std_bool tick)
{
	const AthrillTimerLayout *layout = t->layout;
	uint64 input = athrill_clock_to_units(t->rate, clock, t->hz);
	uint64 elapsed = input > t->last ? input - t->last : 0U;	/* an earlier clock is no time */
	t->last += elapsed;
	if (athrill_timer_running(t)) {
		uint32 divisor = athrill_timer_divisor(t);
		/* Split before adding the phase, even for a full 64-bit interval. */
		uint32 partial = t->phase + (uint32)(elapsed % divisor);
		uint64 steps = elapsed / divisor + partial / divisor;
		t->phase = partial % divisor;
		for (uint32 i = 0; i < layout->channels; i++) {
			if (steps >= athrill_timer_distance(t->count, *t->compare[i])) {
				*t->status |= layout->flags[i];
			}
		}
		if (steps >= athrill_timer_distance(t->count, 0U)) {
			*t->status |= layout->rollover;
		}
		t->count += (uint32)steps;
	}
	athrill_timer_irq(t, tick);
}

static inline uint64 athrill_timer_interval(const AthrillTimer *t, uint64 clock)
{
	const AthrillTimerLayout *layout = t->layout;
	if (*t->status & *t->enable) {
		return 1U;
	}
	if (!athrill_timer_running(t)) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	uint64 steps = (*t->enable & layout->rollover) ? athrill_timer_distance(t->count, 0U) : UINT64_MAX;
	for (uint32 i = 0; i < layout->channels; i++) {
		uint64 distance = athrill_timer_distance(t->count, *t->compare[i]);
		if ((*t->enable & layout->flags[i]) && distance < steps) {
			steps = distance;
		}
	}
	if (steps == UINT64_MAX) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	/* Measure from the start of this second, preserving the fractional input clock. */
	uint64 within = clock % t->rate.hz;
	uint64 units = athrill_clock_to_units(t->rate, within, t->hz) + steps * athrill_timer_divisor(t) - t->phase;
	if (units / t->hz > UINT64_MAX / t->rate.hz) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	uint64 due = athrill_clock_at_units_up(t->rate, units, t->hz);
	return due > within && due - within <= UINT64_MAX - clock ? due - within : ATHRILL_DEVICE_NO_EVENT;
}

static inline void athrill_timer_tick(AthrillTimer *t, uint64 clock, AthrillDeviceTickResult *result)
{
	athrill_timer_advance(t, clock, TRUE);
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = athrill_timer_interval(t, clock);
}

static inline void athrill_timer_reset(AthrillTimer *t, uint64 clock)
{
	t->count = t->phase = 0U;
	t->last = athrill_clock_to_units(t->rate, clock, t->hz);
	athrill_timer_irq(t, FALSE);
}

static inline std_bool athrill_timer_access(const AthrillTimer *t, uint64 address, uint32 size)
{
	return size == 4U && !(address & 3U) && address >= t->base && address - t->base < t->layout->window;
}

static inline sint32 athrill_timer_read(AthrillTimer *t, uint64 address, uint32 size, uint64 *result,
	void *instance, uint32 (*read)(void *, uint32))
{
	if (!result || !athrill_timer_access(t, address, size)) {
		return -1;
	}
	athrill_timer_advance(t, athrill_timer_now(t), FALSE);
	*result = read(instance, (uint32)(address - t->base));
	return 0;
}

static inline sint32 athrill_timer_write(AthrillTimer *t, uint64 address, uint32 size, uint64 data,
	void *instance, void (*write)(void *, uint32, uint32), void (*reset)(void *))
{
	if (!athrill_timer_access(t, address, size)) {
		return -1;
	}
	uint64 clock = athrill_timer_now(t);
	athrill_timer_advance(t, clock, FALSE);
	const AthrillTimerLayout *layout = t->layout;
	uint32 offset = (uint32)(address - t->base);
	uint32 word = (uint32)data;
	if (offset == layout->control_offset && (word & layout->reset)) {
		reset(instance);
		athrill_timer_reset(t, clock);
	} else {
		uint32 divisor = athrill_timer_divisor(t);
		write(instance, offset, word);
		if (divisor != athrill_timer_divisor(t)) {
			t->phase = 0U;
		}
		if ((*t->control & layout->clear_mask) == layout->clear_value) {
			t->count = t->phase = 0U;
		}
		athrill_timer_irq(t, FALSE);
	}
	t->connection.resources->request_tick(t->connection.context);
	return 0;
}

static inline void athrill_timer_check_bits(const AthrillStateIo *io, uint32 word, uint32 mask, const char *reason)
{
	if (word & ~mask) {
		io->refuse(io->context, reason);
	}
}

static inline void athrill_timer_state(AthrillTimer *t, const AthrillStateIo *io, uint32 control, uint32 prescaler)
{
	uint32 count = ATHRILL_STATE_U32(io, t, count, UINT32_MAX);
	uint32 phase = ATHRILL_STATE_U32(io, t, phase, prescaler & t->layout->prescaler_mask);
	ATHRILL_STATE_U64(io, t, last);
	if ((control & t->layout->clear_mask) == t->layout->clear_value && (count || phase)) {
		io->refuse(io->context, "disabled counter must be at zero");
	}
}

static inline void athrill_timer_loaded(AthrillTimer *t)
{
	t->asserted = (*t->status & *t->enable) != 0U;
}

#endif
