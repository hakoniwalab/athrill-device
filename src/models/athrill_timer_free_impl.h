/* SPDX-License-Identifier: MIT */
/* Shaped by one part so far. */
#ifndef ATHRILL_TIMER_FREE_IMPL_H
#define ATHRILL_TIMER_FREE_IMPL_H

#include "athrill_timer_common_impl.h"

typedef struct {
	uint32 window, control_offset, reset, clear_mask, clear_value;
	uint32 run_mask, run_value, prescaler_mask;
	uint32 channels, flags[4], rollover;
} AthrillTimerLayout;

typedef struct {
	const AthrillTimerLayout *layout;
	uint32 *control, *prescaler, *enable, *status, *compare[4];
	AthrillTimerBase base;
	uint64 last;
	uint32 count, phase;
} AthrillTimer;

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

static inline std_bool athrill_timer_asked(const void *instance)
{
	const AthrillTimer *t = instance;
	return (*t->status & *t->enable) != 0U;
}

static inline void athrill_timer_advance(AthrillTimer *t, uint64 clock, std_bool tick)
{
	const AthrillTimerLayout *layout = t->layout;
	uint64 elapsed = athrill_timer_elapsed(&t->base, clock, &t->last);
	if (athrill_timer_running(t)) {
		uint32 divisor = athrill_timer_divisor(t);
		uint64 steps = athrill_timer_steps(elapsed, divisor, &t->phase);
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
	athrill_timer_irq(&t->base, tick, athrill_timer_asked, t);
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
	return athrill_timer_due(&t->base, clock, steps, athrill_timer_divisor(t), t->phase);
}

static inline void athrill_timer_tick(AthrillTimer *t, uint64 clock, AthrillDeviceTickResult *result)
{
	athrill_timer_advance(t, clock, TRUE);
	athrill_timer_result(result, athrill_timer_interval(t, clock));
}

static inline void athrill_timer_reset(AthrillTimer *t, uint64 clock)
{
	t->count = t->phase = 0U;
	t->last = athrill_clock_to_units(t->base.rate, clock, t->base.hz);
	athrill_timer_irq(&t->base, FALSE, athrill_timer_asked, t);
}

static inline sint32 athrill_timer_read(AthrillTimer *t, uint64 address, uint32 size, uint64 *result,
	void *instance, uint32 (*read)(void *, uint32))
{
	if (!result || !athrill_timer_access(&t->base, address, size, 4U, t->layout->window)) {
		return -1;
	}
	athrill_timer_advance(t, athrill_timer_now(&t->base), FALSE);
	*result = read(instance, (uint32)(address - t->base.base));
	return 0;
}

static inline sint32 athrill_timer_write(AthrillTimer *t, uint64 address, uint32 size, uint64 data,
	void *instance, void (*write)(void *, uint32, uint32), void (*reset)(void *))
{
	if (!athrill_timer_access(&t->base, address, size, 4U, t->layout->window)) {
		return -1;
	}
	uint64 clock = athrill_timer_now(&t->base);
	athrill_timer_advance(t, clock, FALSE);
	const AthrillTimerLayout *layout = t->layout;
	uint32 offset = (uint32)(address - t->base.base);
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
		athrill_timer_irq(&t->base, FALSE, athrill_timer_asked, t);
	}
	t->base.connection.resources->request_tick(t->base.connection.context);
	return 0;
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
	t->base.asserted = athrill_timer_asked(t);
}

#endif
