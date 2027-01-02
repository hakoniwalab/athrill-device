/* SPDX-License-Identifier: MIT */
/* Shaped by one part so far. */
#ifndef ATHRILL_TIMER_RELOAD_IMPL_H
#define ATHRILL_TIMER_RELOAD_IMPL_H

#include "athrill_timer_common_impl.h"

#define ATHRILL_RELOAD_CHANNELS(count, i, ...) \
	do { \
		for (uint32 i = 0; i < (count); i++) { \
			__VA_ARGS__ \
		} \
	} while (0)

typedef struct {
	uint32 window, stride, channels, enable_offset, enable_mask, enable_reset;
	uint16 mode, source, direction, once, length, output, polarity, pin;
	uint16 overflow, overflow_ie, match, match_ie, first, first_ie, second, second_ie;
	uint16 load_first, load_second;
} AthrillReloadLayout;

typedef struct {
	uint16 *ctrl, *load, *comp1, *comp2, *cmpld1, *cmpld2, *sctrl, *csctrl;
	uint16 count;
	uint32 phase;
	uint8 oflag, matched;
} AthrillReloadCounter;

typedef struct {
	AthrillTimerBase base;
	uint64 last;
	const AthrillReloadLayout *layout;
	AthrillReloadCounter counters[4];
	uint16 enbl;
} AthrillTimerReload;

typedef struct {
	uint16 count, comp1, comp2, sctrl, csctrl;
	uint8 oflag, matched;
} AthrillReloadState;

static inline uint32 athrill_reload_field(uint16 word, uint16 mask)
{
	return (word & mask) / (mask & (0U - mask));
}

static inline uint32 athrill_reload_divisor(const AthrillReloadLayout *l, uint16 ctrl)
{
	uint32 source = athrill_reload_field(ctrl, l->source);
	return source < 8U ? 1U : 1U << (source - 8U);
}

static inline std_bool athrill_reload_running(const AthrillTimerReload *t, uint32 i)
{
	const AthrillReloadLayout *l = t->layout;
	uint16 ctrl = *t->counters[i].ctrl;
	return (t->enbl & (1U << i)) && athrill_reload_field(ctrl, l->mode) == 1U &&
		athrill_reload_field(ctrl, l->source) >= 8U && !(ctrl & (l->direction | l->once));
}

static inline std_bool athrill_reload_high(const AthrillReloadLayout *l, uint16 s, uint16 cs)
{
	return ((s & l->overflow) && (s & l->overflow_ie)) || ((s & l->match) && (s & l->match_ie)) ||
		((cs & l->first) && (cs & l->first_ie)) || ((cs & l->second) && (cs & l->second_ie));
}

static inline std_bool athrill_reload_asked(const void *instance)
{
	const AthrillTimerReload *t = instance;
	for (uint32 i = 0; i < t->layout->channels; i++) {
		const AthrillReloadCounter *c = &t->counters[i];
		if (athrill_reload_high(t->layout, *c->sctrl, *c->csctrl)) {
			return TRUE;
		}
	}
	return FALSE;
}

static inline AthrillReloadState athrill_reload_copy(const AthrillReloadCounter *c)
{
	return (AthrillReloadState){ c->count, *c->comp1, *c->comp2, *c->sctrl, *c->csctrl,
		c->oflag, c->matched };
}

static inline void athrill_reload_match(const AthrillReloadLayout *l, const AthrillReloadCounter *c,
	AthrillReloadState *s, uint32 mode, uint32 which)
{
	s->matched = 1U;
	s->sctrl |= l->match;
	s->csctrl |= which == 1U ? l->first : l->second;
	if (mode == 3U || mode == 4U) {
		s->oflag ^= 1U;
	}
	if (athrill_reload_field(s->csctrl, l->load_first) == which) {
		s->comp1 = *c->cmpld1;
	}
	if (athrill_reload_field(s->csctrl, l->load_second) == which) {
		s->comp2 = *c->cmpld2;
	}
}

/* A restart consumes one step. Otherwise the next boundary is the first
 * compare or wrap, including a full turn back to the same compare. */
static inline uint32 athrill_reload_boundary(const AthrillReloadLayout *l, const AthrillReloadCounter *c,
	AthrillReloadState *s, uint64 remaining)
{
	uint32 mode = athrill_reload_field(*c->ctrl, l->output);
	uint32 which = mode == 4U && s->oflag ? 2U : 1U;
	uint16 compare = which == 1U ? s->comp1 : s->comp2;
	uint32 distance = 1U;
	if (s->matched && (*c->ctrl & l->length)) {
		s->count = *c->load;
	} else {
		uint32 wrap = 65536U - s->count;
		distance = compare > s->count ? compare - s->count : wrap;
		if (remaining < distance) {
			distance = (uint32)remaining;
		}
		s->count += (uint16)distance;
		if (!s->count) {
			s->sctrl |= l->overflow;
		}
	}
	s->matched = 0U;
	if (s->count == compare) {
		athrill_reload_match(l, c, s, mode, which);
	}
	return distance;
}

static inline std_bool athrill_reload_same(const AthrillReloadState *a, const AthrillReloadState *b)
{
	return a->count == b->count && a->oflag == b->oflag && a->comp1 == b->comp1 &&
		a->comp2 == b->comp2 && a->sctrl == b->sctrl && a->csctrl == b->csctrl;
}

/* Only matches need checkpoints. Each preload changes its word at most
 * once, flags only accumulate, and after two matches the same selection
 * and output return. A wrap between matches cannot repeat on its own. */
static inline uint64 athrill_reload_walk(const AthrillReloadLayout *l, const AthrillReloadCounter *c,
	AthrillReloadState *s, uint64 remaining, std_bool seek)
{
	AthrillReloadState checkpoint = *s;
	uint64 at = remaining;
	while (remaining) {
		remaining -= athrill_reload_boundary(l, c, s, remaining);
		if (seek && athrill_reload_high(l, s->sctrl, s->csctrl)) {
			return UINT64_MAX - remaining;
		}
		if (s->matched && (!checkpoint.matched || s->oflag == checkpoint.oflag)) {
			if (checkpoint.matched && athrill_reload_same(s, &checkpoint)) {
				if (seek) {
					return UINT64_MAX;
				}
				remaining %= at - remaining;
			}
			checkpoint = *s;
			at = remaining;
		}
	}
	return UINT64_MAX;
}

static inline void athrill_reload_advance(AthrillTimerReload *t, uint64 clock)
{
	uint64 elapsed = athrill_timer_elapsed(&t->base, clock, &t->last);
	for (uint32 i = 0; i < t->layout->channels; i++) {
		if (!athrill_reload_running(t, i)) {
			continue;
		}
		AthrillReloadCounter *c = &t->counters[i];
		uint32 divisor = athrill_reload_divisor(t->layout, *c->ctrl);
		uint64 steps = athrill_timer_steps(elapsed, divisor, &c->phase);
		AthrillReloadState state = athrill_reload_copy(c);
		athrill_reload_walk(t->layout, c, &state, steps, FALSE);
		c->count = state.count;
		c->matched = state.matched;
		c->oflag = state.oflag;
		*c->comp1 = state.comp1;
		*c->comp2 = state.comp2;
		*c->sctrl = state.sctrl;
		*c->csctrl = state.csctrl;
	}
}

static inline uint64 athrill_reload_interval(const AthrillTimerReload *t, uint64 clock)
{
	if (athrill_reload_asked(t)) {
		return 1U;
	}
	uint64 next = ATHRILL_DEVICE_NO_EVENT;
	for (uint32 i = 0; i < t->layout->channels; i++) {
		if (!athrill_reload_running(t, i)) {
			continue;
		}
		const AthrillReloadCounter *c = &t->counters[i];
		AthrillReloadState state = athrill_reload_copy(c);
		uint64 steps = athrill_reload_walk(t->layout, c, &state, UINT64_MAX, TRUE);
		uint32 divisor = athrill_reload_divisor(t->layout, *c->ctrl);
		uint64 due = athrill_timer_due(&t->base, clock, steps, divisor, c->phase);
		if (due < next) {
			next = due;
		}
	}
	return next;
}

static inline void athrill_reload_tick(AthrillTimerReload *t, uint64 clock, AthrillDeviceTickResult *result)
{
	athrill_reload_advance(t, clock);
	athrill_timer_irq(&t->base, TRUE, athrill_reload_asked, t);
	athrill_timer_result(result, athrill_reload_interval(t, clock));
}

static inline void athrill_reload_reset(AthrillTimerReload *t, uint64 clock)
{
	t->last = athrill_clock_to_units(t->base.rate, clock, t->base.hz);
	t->enbl = t->layout->enable_reset;
	for (uint32 i = 0; i < t->layout->channels; i++) {
		AthrillReloadCounter *c = &t->counters[i];
		c->count = c->phase = c->oflag = c->matched = 0U;
	}
	athrill_timer_irq(&t->base, FALSE, athrill_reload_asked, t);
}

static inline sint32 athrill_reload_read(AthrillTimerReload *t, uint64 address, uint32 size, uint64 *result,
	void *instance, uint32 (*read)(void *, uint32, uint32))
{
	const AthrillReloadLayout *l = t->layout;
	if (!result || !athrill_timer_access(&t->base, address, size, 2U, l->window)) {
		return -1;
	}
	athrill_reload_advance(t, athrill_timer_now(&t->base));
	athrill_timer_irq(&t->base, FALSE, athrill_reload_asked, t);
	uint32 offset = (uint32)(address - t->base.base);
	*result = 0U;
	if (offset == l->enable_offset) {
		*result = t->enbl;
	} else if (offset / l->stride < l->channels) {
		*result = read(instance, offset / l->stride, offset % l->stride);
	}
	return 0;
}

static inline sint32 athrill_reload_write(AthrillTimerReload *t, uint64 address, uint32 size, uint64 data,
	void *instance, std_bool (*write)(void *, uint32, uint32, uint32))
{
	const AthrillReloadLayout *l = t->layout;
	if (!athrill_timer_access(&t->base, address, size, 2U, l->window)) {
		return -1;
	}
	athrill_reload_advance(t, athrill_timer_now(&t->base));
	uint32 offset = (uint32)(address - t->base.base);
	uint32 i = offset / l->stride;
	if (offset == l->enable_offset) {
		t->enbl = data & l->enable_mask;
	} else if (i < l->channels) {
		AthrillReloadCounter *c = &t->counters[i];
		uint32 divisor = athrill_reload_divisor(l, *c->ctrl);
		if (write(instance, i, offset % l->stride, (uint16)data)) {
			c->count = (uint16)data;
			c->matched = 0U;
		}
		if (divisor != athrill_reload_divisor(l, *c->ctrl)) {
			c->phase = 0U;
		}
	}
	athrill_timer_irq(&t->base, FALSE, athrill_reload_asked, t);
	t->base.connection.resources->request_tick(t->base.connection.context);
	return 0;
}

static inline uint64 athrill_reload_round(const AthrillTimerBase *base, uint32 inputs)
{
	uint64 whole = base->rate.hz / base->hz;
	uint64 fraction = base->rate.hz % base->hz;
	return whole * inputs + (fraction * inputs + base->hz / 2U) / base->hz;
}

static inline sint32 athrill_reload_sample(const AthrillTimerReload *t, uint32 i, AthrillDevicePwmSample *out)
{
	const AthrillReloadLayout *l = t->layout;
	if (!out || i >= l->channels) {
		return -1;
	}
	uint64 clock = athrill_timer_now(&t->base);
	const AthrillReloadCounter *c = &t->counters[i];
	uint32 mode = athrill_reload_field(*c->ctrl, l->output);
	*out = (AthrillDevicePwmSample){0};
	if (!athrill_reload_running(t, i) || !(*c->sctrl & l->pin) || (mode != 3U && mode != 4U)) {
		return 0;
	}
	uint64 last = t->last;
	AthrillReloadState state = athrill_reload_copy(c);
	uint32 phase = c->phase;
	uint32 divisor = athrill_reload_divisor(l, *c->ctrl);
	uint64 steps = athrill_timer_steps(athrill_timer_elapsed(&t->base, clock, &last), divisor, &phase);
	athrill_reload_walk(l, c, &state, steps, FALSE);
	uint32 low = 65536U, high = 65536U;
	if (*c->ctrl & l->length) {
		low = (uint16)(state.comp1 - *c->load) + 1U;
		high = mode == 4U ? (uint16)(state.comp2 - *c->load) + 1U : low;
	} else if (mode == 4U && state.comp1 != state.comp2) {
		high = (uint16)(state.comp2 - state.comp1);
		low = 65536U - high;
	}
	out->enabled = TRUE;
	out->period_clocks = athrill_reload_round(&t->base, (low + high) * divisor);
	if (*c->sctrl & l->polarity) {
		high = low;
	}
	out->high_clocks = athrill_reload_round(&t->base, high * divisor);
	return 0;
}

static inline void athrill_reload_state(AthrillReloadCounter *c, const AthrillStateIo *io,
	const AthrillReloadLayout *layout, uint16 ctrl)
{
	ATHRILL_STATE_U16(io, c, count, UINT16_MAX);
	ATHRILL_STATE_U32(io, c, phase, athrill_reload_divisor(layout, ctrl) - 1U);
	ATHRILL_STATE_U8(io, c, oflag, 1U);
	ATHRILL_STATE_U8(io, c, matched, 1U);
}

static inline void athrill_reload_loaded(AthrillTimerReload *t)
{
	t->base.asserted = athrill_reload_asked(t);
}

#endif
