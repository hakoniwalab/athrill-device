/* Timer64P, SPRUH82C 30.1.5-6, 30.1.11 and 30.2.
 * SPDX-License-Identifier: MIT
 */
#include "am1808.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { TIM = 4, PRD = 6, TCR = 8, TGCR = 9, WDTCR = 10, REL = 13, INTCTLSTAT = 17, CMP = 24 };
enum { GENERAL, UNCHAINED, WATCHDOG, CHAINED };
enum { STOP, ONCE, CONTINUOUS, RELOAD };

typedef struct {
	Am1808Device device;
	AthrillClockRate rate;
	uint64 hz, last;
	uint32 reg[32];
	AthrillDeviceIrqLine period[2], compare[8];
	unsigned compare_count;
	std_bool combined, service_key;
} Timer;

static unsigned mode(const Timer *t)
{
	return (t->reg[TGCR] >> 2) & 3U;
}

static unsigned enable(const Timer *t, unsigned half)
{
	if (mode(t) == WATCHDOG) {
		return (t->reg[WDTCR] & 0x4000) ? ONCE : STOP;
	}
	unsigned reset = mode(t) == UNCHAINED ? 1U << half : 3U;
	if ((t->reg[TGCR] & reset) != reset || (!half && (t->reg[TCR] & 0x100))) {
		return STOP;
	}
	return (t->reg[TCR] >> (6 + 16 * half)) & 3U;
}

static uint64 counter_word(const Timer *t, unsigned offset, unsigned half)
{
	if (mode(t) == GENERAL || mode(t) == WATCHDOG) {
		return t->reg[offset] | ((uint64)t->reg[offset + 1] << 32);
	}
	return t->reg[offset + half];
}

static void set_counter_word(Timer *t, unsigned offset, unsigned half, uint64 value)
{
	t->reg[offset + half] = (uint32)value;
	if (mode(t) == GENERAL || mode(t) == WATCHDOG) {
		t->reg[offset + 1] = (uint32)(value >> 32);
	}
}

/* The prescaler ticks its counter on the clock following its own match. */
static uint64 divisor(const Timer *t, unsigned half)
{
	if (mode(t) == CHAINED) {
		return (uint64)t->reg[PRD + 1] + 1;
	}
	return half ? ((t->reg[TGCR] >> 8) & 15U) + 1 : 1;
}

static uint64 prescale(const Timer *t, unsigned half)
{
	if (mode(t) == CHAINED) {
		return t->reg[TIM + 1];
	}
	return half ? t->reg[TGCR] >> 12 : 0;
}

static void set_prescale(Timer *t, unsigned half, uint64 count)
{
	if (mode(t) == CHAINED) {
		t->reg[TIM + 1] = (uint32)count;
	} else if (half) {
		t->reg[TGCR] = (t->reg[TGCR] & 0xfffU) | ((uint32)count << 12);
	}
}

static void drive(Timer *t, AthrillDeviceIrqLine line, std_bool active)
{
	t->device.target_ops->irq_set(t->device.target, line, active);
}

static void pulse(Timer *t, AthrillDeviceIrqLine line)
{
	drive(t, line, TRUE);
	drive(t, line, FALSE);
}

static void update_irqs(Timer *t)
{
	uint32 status = t->reg[INTCTLSTAT];
	uint32 active = (t->reg[TGCR] & 16U) ? status & (status >> 1) : 0;
	if (t->combined) {
		drive(t, t->period[0], (active & 0x10001U) != 0);
	} else {
		drive(t, t->period[0], (active & 1U) != 0);
		drive(t, t->period[1], (active & 0x10000U) != 0);
	}
}

static void watchdog_timeout(Timer *t)
{
	const AthrillDeviceTargetOps *ops = t->device.target_ops;
	t->reg[WDTCR] = 0x8000;
	t->reg[TIM] = t->reg[TIM + 1] = 0;
	t->service_key = FALSE;
	if (ops->abi_minor >= 23 && ops->struct_size >= offsetof(AthrillDeviceTargetOps, request_system_reset)
	    + sizeof(ops->request_system_reset) && ops->request_system_reset) {
		ops->request_system_reset(t->device.target, 0);
	} else {
		fprintf(stderr, "AM1808 watchdog timed out without a target reset hook\n");
	}
}

static void watchdog_write(Timer *t, uint32 word)
{
	if (word & 0x8000) {
		t->reg[WDTCR] &= ~0x8000U;
	}
	if (mode(t) != WATCHDOG || (t->reg[TGCR] & 3U) != 3U) {
		return;
	}
	unsigned key = word >> 16;
	if (!(t->reg[WDTCR] & 0x4000)) {
		if (!(word & 0x4000) || key != 0xa5c6) {
			return;
		}
		t->reg[WDTCR] = 0x4000;
	}
	if (key == 0xa5c6) {
		t->service_key = TRUE;
	} else if (key == 0xda7e && t->service_key) {
		t->service_key = FALSE;
		set_counter_word(t, TIM, 0, 0);
	} else {
		watchdog_timeout(t);
	}
}

/* Distance to the next equality, including the wrap after a smaller PRD
 * is programmed. Zero denotes a full 64-bit turn, beyond any deadline. */
static uint64 distance(const Timer *t, uint64 count, uint64 period, uint64 match)
{
	if (count <= period) {
		if (match > period) {
			return 0;
		}
		return match > count ? match - count : period - count + 1 + match;
	}
	if (match > count) {
		return match - count;
	}
	return mode(t) == UNCHAINED || mode(t) == CHAINED ?
		(UINT64_C(1) << 32) - count + match : match - count;
}

static std_bool compares(const Timer *t, unsigned half)
{
	return !half && mode(t) == UNCHAINED && (t->reg[TGCR] & 16U);
}

static void period_event(Timer *t, unsigned half)
{
	if (mode(t) == WATCHDOG) {
		watchdog_timeout(t);
	} else if (t->reg[TGCR] & 16U) {
		t->reg[INTCTLSTAT] |= 2U << (half * 16);
		update_irqs(t);
	} else {
		pulse(t, t->period[t->combined ? 0 : half]);
	}
}

/* The reload takes effect on the counter clock following the match.
 * Finish the old period before applying a new chained prescaler. */
static void reload(Timer *t, unsigned half)
{
	set_counter_word(t, PRD, half, counter_word(t, REL, half));
	set_counter_word(t, TIM, half, 0);
	if (mode(t) == CHAINED) {
		t->reg[PRD + 1] = t->reg[REL + 1];
	}
}

static void compare_events(Timer *t, uint64 count, uint64 period, uint64 ticks)
{
	for (unsigned i = 0; i < t->compare_count; i++) {
		uint64 next = distance(t, count, period, t->reg[CMP + i]);
		if (next && next <= ticks) {
			pulse(t, t->compare[i]);
		}
	}
}

/* A timer can advance across whole revolutions without visiting each count. */
static void advance_half(Timer *t, unsigned half, uint64 clocks)
{
	unsigned running = enable(t, half);
	uint64 period = counter_word(t, PRD, half);
	uint64 count = counter_word(t, TIM, half);
	if (!running || (!period && !count) || (running == ONCE && count == period)) {
		return;
	}
	uint64 divide = divisor(t, half);
	uint64 scaled = prescale(t, half) + clocks;
	uint64 ticks = scaled / divide;
	set_prescale(t, half, scaled % divide);
	if (!ticks) {
		return;
	}
	uint64 until = distance(t, count, period, period);
	if (running == ONCE && until && ticks > until) {
		ticks = until;
		set_prescale(t, half, 0);
	}
	if (compares(t, half)) {
		compare_events(t, count, period, ticks);
	}
	if (until && ticks >= until) {
		set_counter_word(t, TIM, half, period);
		period_event(t, half);
		if (running == ONCE || ticks == until) {
			return;
		}
		ticks -= until;
		count = period;
	}
	if (count <= period && ticks > period - count) {
		ticks -= period - count + 1;
		count = 0;
		if (running == RELOAD) {
			reload(t, half);
			period = counter_word(t, PRD, half);
			if (mode(t) == CHAINED) {
				scaled = ticks * divide + prescale(t, half);
				divide = divisor(t, half);
				ticks = scaled / divide;
				set_prescale(t, half, scaled % divide);
			}
		}
		if (period != UINT64_MAX) {
			ticks %= period + 1;
		}
	}
	set_counter_word(t, TIM, half, count + ticks);
}

static void advance(Timer *t, uint64 now)
{
	uint64 elapsed = athrill_clock_to_units(t->rate, now, t->hz);
	if (elapsed > t->last) {
		uint64 clocks = elapsed - t->last;
		t->last = elapsed;
		advance_half(t, 0, clocks);
		if (mode(t) == UNCHAINED) {
			advance_half(t, 1, clocks);
		}
	}
}

static uint64 next_match(const Timer *t, unsigned half)
{
	unsigned running = enable(t, half);
	uint64 count = counter_word(t, TIM, half);
	uint64 period = counter_word(t, PRD, half);
	if (!running || (!period && !count) || (running == ONCE && count == period)) {
		return 0;
	}
	uint64 next = distance(t, count, period, period);
	if (running == RELOAD && count == period) {
		next = 1;
	}
	if (compares(t, half)) {
		for (unsigned i = 0; i < t->compare_count; i++) {
			uint64 match = distance(t, count, period, t->reg[CMP + i]);
			if (match && (!next || match < next)) {
				next = match;
			}
		}
	}
	uint64 divide = divisor(t, half);
	if (next > UINT64_MAX / divide) {
		return 0;
	}
	return next ? next * divide - prescale(t, half) : 0;
}

static sint32 timer_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Timer *t = instance;
	advance(t, now);
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	for (unsigned half = 0; half < (mode(t) == UNCHAINED ? 2U : 1U); half++) {
		uint64 ticks = next_match(t, half);
		if (ticks && ticks <= athrill_clock_to_units(t->rate, UINT64_MAX, t->hz) - t->last) {
			uint64 due = athrill_clock_at_units_up(t->rate, t->last + ticks, t->hz);
			if (due - now < result->next_event_interval) {
				result->next_event_interval = due - now;
			}
		}
	}
	return 0;
}

static sint32 timer_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Timer *t = instance;
	if (!value || !am1808_access(&t->device, address, size, 0x1000)) {
		return -1;
	}
	advance(t, t->device.target_ops->time_now(t->device.target));
	unsigned index = (unsigned)(address - t->device.base) / 4;
	*value = index < 32 ? am1808_extract(t->reg[index], address, size) : 0;
	if (mode(t) == UNCHAINED && (index == TIM || index == TIM + 1) &&
	    (t->reg[TCR] & (0x400U << (16 * (index - TIM))))) {
		t->reg[index] = 0;
		am1808_reschedule(&t->device);
	}
	return 0;
}

static void write_global(Timer *t, uint32 word)
{
	if (t->reg[WDTCR] & 0x4000) {
		return;
	}
	t->reg[TGCR] = word & 0xff1fU;
	for (unsigned i = 0; i < 2; i++) {
		if (!(word & (1U << i))) {
			t->reg[TIM + i] = 0;
			t->reg[TCR] &= ~(0xc0U << (16 * i));
			if (i) {
				t->reg[TGCR] &= 0xfff;
			}
		}
	}
	update_irqs(t);
}

static sint32 timer_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Timer *t = instance;
	if (!am1808_access(&t->device, address, size, 0x1000)) {
		return -1;
	}
	advance(t, t->device.target_ops->time_now(t->device.target));
	unsigned index = (unsigned)(address - t->device.base) / 4;
	if (!index || index >= 32) {
		return 0;
	}
	uint32 word = am1808_merge(t->reg[index], address, size, (uint32)value);
	if (index == TGCR) {
		write_global(t, word);
	} else if (index == WDTCR) {
		watchdog_write(t, word);
	} else if (index == INTCTLSTAT) {
		uint32 clear = am1808_merge(0, address, size, (uint32)value);
		t->reg[index] = (word & 0x50005U) | (t->reg[index] & 0xa000aU & ~clear);
		update_irqs(t);
	} else if (!(t->reg[WDTCR] & 0x4000) && (index <= TCR || index == REL ||
		   index == REL + 1 || index >= CMP)) {
		t->reg[index] = index == TCR ? word & 0x04c03ffeU : word;
	}
	am1808_reschedule(&t->device);
	return 0;
}

static sint32 timer_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Timer *t = calloc(1, sizeof(*t));
	if (!t || am1808_init(&t->device, args, 0x80) != 0) {
		free(t);
		return -1;
	}
	*instance = t;
	return 0;
}

static sint32 timer_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Timer *t = instance;
	am1808_connect(&t->device, args);
	t->hz = am1808_frequency(&t->device);
	if (!t->hz || args->resources->get_interrupt(args->context, NULL, 0, &t->period[0]) != 0) {
		return -1;
	}
	const AthrillDeviceNode *node = t->device.node;
	const char *name;
	t->combined = node->ops->get_string && node->ops->get_string(node->context,
		"interrupt-names", 0, &name) == 0 && strcmp(name, "combined") == 0;
	unsigned first = t->combined ? 1 : 2;
	if (!t->combined && args->resources->get_interrupt(args->context, NULL, 1, &t->period[1]) != 0) {
		return -1;
	}
	while (t->compare_count < 8 && args->resources->get_interrupt(args->context, NULL,
	       first + t->compare_count, &t->compare[t->compare_count]) == 0) {
		t->compare_count++;
	}
	return 0;
}

static sint32 timer_reset(void *instance)
{
	Timer *t = instance;
	t->rate.hz = t->device.target_ops->time_frequency_hz(t->device.target);
	if (!t->rate.hz) {
		return -1;
	}
	t->last = athrill_clock_to_units(t->rate, t->device.target_ops->time_now(t->device.target), t->hz);
	memset(t->reg, 0, sizeof(t->reg));
	t->reg[0] = 0x4472020c;
	t->service_key = FALSE;
	update_irqs(t);
	return 0;
}

static void timer_fields(void *instance, const AthrillStateIo *io)
{
	Timer *t = instance;

	/* The last accounted input clock can be behind the machine clock. */
	ATHRILL_STATE_U64(io, t, last);
	for (unsigned i = 0; i < sizeof(t->reg) / sizeof(t->reg[0]); i++) {
		ATHRILL_STATE_U32(io, t, reg[i], UINT32_MAX);
	}
	ATHRILL_STATE_BOOL(io, t, service_key);
}

static const AthrillDeviceStateOps timer_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "ti,da830-timer", 1, NULL, timer_fields, NULL, NULL
};

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), timer_read, timer_write
};

const AthrillDeviceModelOps athrill_device_am1808_timer_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "am1808-timer", "1", NULL,
	timer_create, free, &mmio, NULL, NULL, NULL, timer_connect, timer_reset, timer_tick, NULL, NULL, &timer_state
};
