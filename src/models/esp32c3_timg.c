/* Timer group of the ESP32-C3 and ESP32-S3. See docs/design/state/esp32c3-timg.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "esp32c3_clock.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

enum {
	CONFIG = 0x00, LO = 0x04, HI = 0x08, UPDATE = 0x0c,
	ALARM_LO = 0x10, ALARM_HI = 0x14, LOAD_LO = 0x18, LOAD_HI = 0x1c, LOAD = 0x20, TIMER_SIZE = 0x24,
	WCONFIG = 0x48, PRESCALE = 0x4c, HOLD0 = 0x50, HOLD1 = 0x54, HOLD2 = 0x58, HOLD3 = 0x5c,
	FEED = 0x60, PROTECT = 0x64, CALI = 0x68, CALI1 = 0x6c,
	INT_ENA = 0x70, INT_RAW = 0x74, INT_ST = 0x78, INT_CLR = 0x7c, CALI2 = 0x80,
	DATE = 0xf8, REGCLK = 0xfc
};

#define COUNT_MASK ((1ULL << 54) - 1U)
#define HALF_RANGE (1ULL << 53)
#define RUN (1U << 31)
#define UP (1U << 30)
#define RELOAD (1U << 29)
#define ALARM_ON (1U << 10)
#define TIMER_CLOCK (1U << 30)
#define WATCHDOG_CLOCK (1U << 29)
#define BOOT_PROTECT (1U << 14)
#define UNLOCK 0x50d83aa1U
#define REPEAT (1U << 12)
/* What the running count depends on: run, direction, divider and clock. */
#define COUNT_BITS 0xdfffe200U
#define VALUE_MASK 0x1ffffffU
#define TIMERS 2U

typedef struct {
	const char *name;
	uint32 timers;
	uint32 divider_reset;		/* a bit of T0CONFIG, or 0 */
	uint32 wconf_bits;
	uint32 clocks;			/* the bits of REGCLK that switch clocks. Without one the clock is always there */
	uint32 clk_bits, clk, date;	/* REGCLK and the date after a reset */
} Chip;

static const Chip esp32c3 = {
	"esp32c3-timg", 1, 1U << 12, 0xffbff000U, TIMER_CLOCK | WATCHDOG_CLOCK, 0xe0000000U, 0x60000000U, 0x2006191U
};
static const Chip esp32s3 = {
	"esp32s3-timg", 2, 0, 0xff9ff000U, 0, 0x80000000U, 0, 0x2003071U
};

typedef struct {
	uint32 conf;
	uint64 val, at, kept, alarm, load;
} Timer;

typedef struct {
	const Chip *chip;
	const AthrillDeviceTargetOps *ops;
	void *machine;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base, size, rate;
	uint32 clocks[5];
	std_bool boot, has_lines, warned;
	AthrillDeviceIrqLine lines[TIMERS + 1U];
	AthrillDeviceResetController controller;
	uint32 causes[2];

	Timer timer[TIMERS];
	uint32 wconf, pre, hold[4], key, stage;
	uint64 from;
	std_bool waiting;
	uint32 past, cali, limit, value;
	uint64 ends;
	uint32 mode, ena, raw, clk, date, irq;
} Timg;

/* Divide by the rate first, then by the prescaler. Only the low 54
 * bits of the whole groups matter to the timer. */
static uint64 counts(const Timg *s, uint64 elapsed, uint32 hz, uint32 divider)
{
	uint64 seconds = elapsed / s->rate;
	uint64 rest;
	uint64 part = (seconds % divider) * hz + esp32c3_fraction(elapsed % s->rate, hz, s->rate, &rest);
	uint64 groups = seconds / divider;

	if (groups > (UINT64_MAX - part / divider) / hz) {
		/* Only the low 54 bits of a timer count survive a wrap. */
		uint64 low = (uint32)groups * (uint64)hz;
		uint64 high = ((groups >> 32) & 0x3fffffU) * hz;

		return (low & COUNT_MASK) + ((high & 0x3fffffU) << 32) + part / divider;
	}
	return groups * hz + part / divider;
}

/* The first clock with k counts. Split k * divider into seconds and
 * a fraction of a second before converting to target clocks. */
static uint64 crossing(const Timg *s, uint64 since, uint64 k, uint32 hz, uint32 divider)
{
	uint64 part = (k % hz) * divider;

	if (k / hz > (UINT64_MAX - part / hz) / divider) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	uint64 seconds = (k / hz) * divider + part / hz;
	uint64 rest;
	uint64 extra = esp32c3_fraction(s->rate % hz, part % hz, hz, &rest);
	extra += rest != 0;

	extra += (s->rate / hz) * (part % hz);
	if (extra > UINT64_MAX - since || seconds > (UINT64_MAX - since - extra) / s->rate) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	return since + seconds * s->rate + extra;
}

static std_bool has_clock(const Timg *s, uint32 clock)
{
	return !(s->chip->clocks & clock) || (s->clk & clock);
}

static std_bool runs(const Timg *s, const Timer *t)
{
	return (t->conf & RUN) && has_clock(s, TIMER_CLOCK);
}

static uint32 timer_hz(const Timg *s, const Timer *t)
{
	return s->clocks[(t->conf >> 9) & 1U];
}

static uint32 timer_divider(const Timer *t)
{
	uint32 divider = (t->conf >> 13) & 0xffffU;

	if (!divider) {
		return 65536;
	}
	return divider == 1 ? 2 : divider;
}

static uint64 count(const Timg *s, const Timer *t, uint64 now)
{
	if (!runs(s, t) || now < t->at) {
		return t->val;
	}
	uint64 delta = counts(s, now - t->at, timer_hz(s, t), timer_divider(t));

	return (t->val + ((t->conf & UP) ? delta : -delta)) & COUNT_MASK;
}

static uint64 distance(const Timer *t, uint64 value)
{
	return ((t->conf & UP) ? t->alarm - value : value - t->alarm) & COUNT_MASK;
}

static uint64 alarm_time(const Timg *s, const Timer *t, uint64 now)
{
	uint64 remaining = distance(t, count(s, t, now));
	uint32 hz = timer_hz(s, t);
	uint32 divider = timer_divider(t);

	if (!remaining || remaining > HALF_RANGE) {
		/* The alarm was already due at the start of this run, or
		 * the tick arrived after the crossing. */
		uint64 initial = distance(t, t->val);

		return initial > HALF_RANGE ? t->at : crossing(s, t->at, initial, hz, divider);
	}
	/* A whole group of divider seconds advances the timer by hz
	 * counts. Keep the phase even after the counter wraps. */
	uint64 elapsed = now - t->at;
	uint64 groups = elapsed / s->rate / divider;
	uint64 start = t->at + groups * divider * s->rate;
	uint64 partial = counts(s, now - start, hz, divider);

	return crossing(s, start, partial + remaining, hz, divider);
}

/* What depends on the clock has to be worked out before the clock changes. */
static void hold_count(const Timg *s, Timer *t, uint64 now)
{
	t->val = count(s, t, now);
	t->at = now;
}

static std_bool wruns(const Timg *s)
{
	return !s->waiting && has_clock(s, WATCHDOG_CLOCK) &&
	       ((s->wconf & RUN) || (s->boot && (s->wconf & BOOT_PROTECT)));
}

static uint32 watchdog_hz(const Timg *s)
{
	return s->clocks[(s->wconf >> 21) & 1U];
}

static uint32 prescaler(const Timg *s)
{
	return s->pre ? s->pre : 65536;
}

static uint32 action(const Timg *s, unsigned stage)
{
	if (!stage && s->boot && (s->wconf & BOOT_PROTECT) && !(s->wconf & RUN)) {
		return 3;
	}
	return (s->wconf >> (29 - 2 * stage)) & 3U;
}

static uint32 hold(const Timg *s, unsigned stage)
{
	return s->hold[stage] ? s->hold[stage] : 1;
}

static void feed(Timg *s, uint64 now)
{
	s->stage = 0;
	s->past = 0;
	s->from = now;
}

static void configure_watchdog(Timg *s, uint64 offset, uint32 value, uint64 now)
{
	std_bool running = wruns(s);

	if (running && now >= s->from) {
		/* A full stage is consumed at this write, even if the old
		 * clock had already counted more than a 32-bit hold. */
		uint32 room = UINT32_MAX - s->past;

		if (crossing(s, s->from, room, watchdog_hz(s), prescaler(s)) <= now) {
			s->past = UINT32_MAX;
		} else {
			s->past += counts(s, now - s->from, watchdog_hz(s), prescaler(s));
		}
	}
	s->from = now;
	if (offset == WCONFIG) {
		s->wconf = value & s->chip->wconf_bits;
	} else if (offset == PRESCALE) {
		s->pre = value >> 16;
	} else {
		s->clk = value & s->chip->clk_bits;
	}
	if (!running && wruns(s)) {
		feed(s, now);
	}
}

static uint64 stage_time(const Timg *s, uint64 start, unsigned stage, uint32 past)
{
	uint32 length = hold(s, stage);

	if (past >= length) {
		return start;
	}
	return crossing(s, start, length - past, watchdog_hz(s), prescaler(s));
}

static void request_reset(Timg *s)
{
	if (s->ops->abi_minor >= 23U &&
	    s->ops->struct_size >= offsetof(AthrillDeviceTargetOps, request_system_reset) +
	                           sizeof(s->ops->request_system_reset) &&
	    s->ops->request_system_reset) {
		s->ops->request_system_reset(s->machine, 0);
		return;
	}
	if (!s->warned) {
		fprintf(stderr, "%s: target cannot reset on watchdog timeout\n", s->chip->name);
		s->warned = TRUE;
	}
}

static std_bool watchdog(Timg *s, uint64 now)
{
	if (!wruns(s)) {
		return FALSE;
	}
	uint64 end = stage_time(s, s->from, s->stage, s->past);
	uint64 start = end;
	unsigned stages = 0;
	std_bool reset = FALSE;

	while (end <= now && end != ATHRILL_DEVICE_NO_EVENT) {
		uint32 act = action(s, s->stage);

		if (act == 1) {
			s->raw |= 1U << s->chip->timers;
		} else if (act >= 2) {
			if (s->controller.ops) {
				/* Only the first reset counts, even on a late tick. After a
				 * reset of the CPU alone the next stage begins. The other
				 * reset comes to this group too, which waits for it. */
				s->waiting = act == 3;
				if (!s->controller.ops->request(s->controller.instance, s->causes[act - 2])) {
					if (act == 2) {
						s->from = now;
						s->past = 0;
						s->stage = (s->stage + 1) % 4;
					}
					return TRUE;
				}
				s->waiting = FALSE;
			} else {
				reset = TRUE;
			}
		}
		s->from = end;
		s->past = 0;
		s->stage = (s->stage + 1) % 4;
		/* After a full lap the others bring nothing new: one interrupt
		 * and one reset stand for all. A program can leave 2^32 stages
		 * behind with one write, when it shortens a long one. */
		if (++stages == 5) {
			uint64 lap = end - start;

			if (lap) {
				s->from += (now - end) / lap * lap;
			}
		}
		end = stage_time(s, s->from, s->stage, 0);
	}
	if (reset) {
		request_reset(s);
	}
	return FALSE;
}

static uint64 calibration(const Timg *s)
{
	unsigned source = (s->cali >> 13) & 3U;
	uint32 periods = (s->cali >> 16) & 0x7fffU;

	if (source == 3 || !s->clocks[source + 2]) {
		return 0;
	}
	return (uint64)periods * s->clocks[1] / s->clocks[source + 2];
}

static void configure_calibration(Timg *s, uint32 value, uint64 now)
{
	uint32 old = s->cali;

	s->cali = value & 0xffff7000U;
	if ((s->cali & RUN) && !(old & RUN)) {
		uint64 cycles = calibration(s);
		uint32 limit = s->limit >> 7;

		s->mode = 1;
		if (!cycles || cycles > limit) {
			s->value = 0;
			cycles = limit;
		} else {
			s->value = cycles;
		}
		s->ends = crossing(s, now, cycles, s->clocks[1], 1);
	} else if (!(s->cali & RUN)) {
		s->mode = (s->cali & REPEAT) ? 2 : 0;
		if (s->mode == 2) {
			s->value = calibration(s) & VALUE_MASK;
		}
	}
}

static void tell(Timg *s)
{
	uint32 level = s->raw & s->ena;
	uint32 changed = s->irq ^ level;

	s->irq = level;
	if (s->has_lines) {
		for (unsigned i = 0; i <= s->chip->timers; i++) {
			if (changed & (1U << i)) {
				(void)s->ops->irq_set(s->machine, s->lines[i], (level & (1U << i)) != 0);
			}
		}
	}
}

static void update_timer(Timg *s, Timer *t, uint32 bit, uint64 now, std_bool new_alarm)
{
	if (runs(s, t) && (t->conf & ALARM_ON)) {
		uint64 remaining = distance(t, count(s, t, now));

		if (!remaining || remaining > HALF_RANGE) {
			s->raw |= bit;
			t->conf &= ~ALARM_ON;
			if (t->conf & RELOAD) {
				t->at = new_alarm ? now : alarm_time(s, t, now);
				t->val = t->load;
			}
		}
	}
}

/* new_alarms: a bit for each timer whose alarm was switched on or changed just now */
static std_bool update(Timg *s, uint64 now, uint32 new_alarms)
{
	for (unsigned i = 0; i < s->chip->timers; i++) {
		update_timer(s, &s->timer[i], 1U << i, now, (new_alarms & (1U << i)) != 0U);
	}
	std_bool requested = watchdog(s, now);
	if (s->mode == 1 && now >= s->ends) {
		s->mode = s->value ? 2 : 3;
	}
	tell(s);
	return requested;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Timg *s = instance;
	uint64 next = ATHRILL_DEVICE_NO_EVENT;

	update(s, now, 0);
	for (unsigned i = 0; i < s->chip->timers; i++) {
		const Timer *t = &s->timer[i];

		if (runs(s, t) && (t->conf & ALARM_ON)) {
			uint64 alarm = alarm_time(s, t, now);

			if (alarm < next) {
				next = alarm;
			}
		}
	}
	if (wruns(s)) {
		uint64 end = s->from;

		for (unsigned i = 0; i < 4; i++) {
			unsigned stage = (s->stage + i) % 4;

			end = stage_time(s, end, stage, i ? 0 : s->past);
			if (action(s, stage)) {
				if (end < next) {
					next = end;
				}
				break;
			}
		}
	}
	if (s->mode == 1 && s->ends < next) {
		next = s->ends;
	}
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = next == ATHRILL_DEVICE_NO_EVENT ? next : next - now;
	return 0;
}

static std_bool valid(const Timg *s, uint64 address, uint32 size)
{
	return size == 4 && !(address & 3U) && address >= s->base && address - s->base <= s->size - 4;
}

static uint32 read_timer(const Timer *t, uint64 offset)
{
	switch (offset) {
	case CONFIG:
		return t->conf;
	case LO:
		return t->kept;
	case HI:
		return t->kept >> 32;
	case ALARM_LO:
		return t->alarm;
	case ALARM_HI:
		return t->alarm >> 32;
	case LOAD_LO:
		return t->load;
	case LOAD_HI:
		return t->load >> 32;
	default:
		return 0;
	}
}

static uint32 read_register(const Timg *s, uint64 offset)
{
	if (offset < (uint64)s->chip->timers * TIMER_SIZE) {
		return read_timer(&s->timer[offset / TIMER_SIZE], offset % TIMER_SIZE);
	}
	switch (offset) {
	case WCONFIG:
		return s->wconf;
	case PRESCALE:
		return s->pre << 16;
	case HOLD0:
	case HOLD1:
	case HOLD2:
	case HOLD3:
		return s->hold[(offset - HOLD0) / 4];
	case PROTECT:
		return s->key;
	case CALI:
		return s->cali | (s->mode == 2 ? 0x8000U : 0);
	case CALI1:
		return (s->value << 7) | (s->mode == 2 && (s->cali & REPEAT));
	case CALI2:
		return s->limit | (s->mode == 3);
	case INT_ENA:
		return s->ena;
	case INT_RAW:
		return s->raw;
	case INT_ST:
		return s->raw & s->ena;
	case DATE:
		return s->date;
	case REGCLK:
		return s->clk;
	default:
		return 0;
	}
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Timg *s = instance;

	if (!value || !valid(s, address, size)) {
		return -1;
	}
	*value = read_register(s, address - s->base);
	return 0;
}

static uint64 replace_half(uint64 old, uint64 offset, uint32 value)
{
	if (offset & 4U) {
		return ((uint64)(value & 0x3fffffU) << 32) | (uint32)old;
	}
	return (old & ~((uint64)UINT32_MAX)) | value;
}

static void write_timer(const Timg *s, Timer *t, uint64 offset, uint32 value, uint64 now)
{
	switch (offset) {
	case CONFIG:
		/* The divider goes on when only the alarm is switched on again. */
		if ((value & s->chip->divider_reset) || ((value ^ t->conf) & COUNT_BITS)) {
			hold_count(s, t, now);
		}
		t->conf = value & 0xffffe600U;
		break;
	case UPDATE:
		t->kept = count(s, t, now);
		break;
	case LOAD:
		t->val = t->load;
		t->at = now;
		break;
	case ALARM_LO:
	case ALARM_HI:
		t->alarm = replace_half(t->alarm, offset, value);
		break;
	case LOAD_LO:
	case LOAD_HI:
		t->load = replace_half(t->load, offset, value);
		break;
	default:
		break;
	}
}

static void write_register(Timg *s, uint64 offset, uint32 value, uint64 now)
{
	switch (offset) {
	case REGCLK:
		if ((value ^ s->clk) & s->chip->clocks & TIMER_CLOCK) {
			for (unsigned i = 0; i < s->chip->timers; i++) {
				hold_count(s, &s->timer[i], now);
			}
		}
		if (s->key != UNLOCK || !s->chip->clocks) {
			s->clk = value & s->chip->clk_bits;
			break;
		}
		configure_watchdog(s, offset, value, now);
		break;
	case WCONFIG:
	case PRESCALE:
		if (s->key == UNLOCK) {
			configure_watchdog(s, offset, value, now);
		}
		break;
	case HOLD0:
	case HOLD1:
	case HOLD2:
	case HOLD3:
		if (s->key == UNLOCK) {
			s->hold[(offset - HOLD0) / 4] = value;
		}
		break;
	case FEED:
		if (s->key == UNLOCK) {
			feed(s, now);
		}
		break;
	case PROTECT:
		s->key = value;
		break;
	case CALI:
		configure_calibration(s, value, now);
		break;
	case CALI2:
		s->limit = value & 0xfffffff8U;
		if ((s->mode == 1 || (s->cali & REPEAT)) && calibration(s) > (s->limit >> 7)) {
			s->mode = 3;
		}
		break;
	case INT_ENA:
		s->ena = value & ((2U << s->chip->timers) - 1U);
		break;
	case INT_CLR:
		s->raw &= ~value;
		break;
	case DATE:
		s->date = value & 0xfffffffU;
		break;
	default:
		break;
	}
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Timg *s = instance;

	if (!valid(s, address, size)) {
		return -1;
	}
	uint64 offset = address - s->base;
	uint64 now = s->ops->time_now(s->machine);
	uint32 new_alarms = 0;

	if (offset < (uint64)s->chip->timers * TIMER_SIZE) {
		unsigned i = (unsigned)(offset / TIMER_SIZE);
		Timer *t = &s->timer[i];
		uint64 old_alarm = t->alarm;
		std_bool was_on = (t->conf & ALARM_ON) != 0U;

		write_timer(s, t, offset % TIMER_SIZE, value, now);
		if (old_alarm != t->alarm || (!was_on && (t->conf & ALARM_ON))) {
			new_alarms = 1U << i;
		}
	} else {
		write_register(s, offset, value, now);
	}
	if (!update(s, now, new_alarms)) {
		s->ops->end_batch(s->machine);
	}
	s->resources->request_tick(s->context);
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, const Chip *chip, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const char *frequencies = "athrill,clock-frequencies";
	const void *data;
	uint32 length;
	Timg *s = calloc(1, sizeof(*s));

	if (!s) {
		return -1;
	}
	s->chip = chip;
	s->ops = args->target_ops;
	s->machine = args->target;
	if (!s->ops || !s->ops->time_now || !s->ops->time_frequency_hz || !s->ops->end_batch ||
	    node->ops->get_reg(node->context, 0, &s->base, &s->size) || s->size < 0x100 ||
	    node->ops->get_property(node->context, frequencies, &data, &length) || length != 20) {
		free(s);
		return -1;
	}
	for (unsigned i = 0; i < 5; i++) {
		if (node->ops->get_u32(node->context, frequencies, i, &s->clocks[i]) ||
		    (i < 2 && !s->clocks[i])) {
			free(s);
			return -1;
		}
	}
	s->rate = s->ops->time_frequency_hz(s->machine);
	s->boot = node->ops->get_property(node->context, "athrill,flash-boot-protection", &data, &length) == 0;
	if (!s->rate || (s->boot && length)) {
		free(s);
		return -1;
	}
	s->has_lines = node->ops->get_property(node->context, "interrupts", &data, &length) == 0;
	if (s->has_lines && (!s->ops->irq_set || length != 4U * (chip->timers + 1U))) {
		free(s);
		return -1;
	}
	std_bool linked = node->ops->get_property(node->context, "athrill,reset-controller", &data, &length) == 0;
	if (linked && length != 4) {
		free(s);
		return -1;
	}
	std_bool causes = node->ops->get_property(node->context, "athrill,reset-causes", &data, &length) == 0;
	if (linked != causes || (causes && (length != 8 ||
	    node->ops->get_u32(node->context, "athrill,reset-causes", 0, &s->causes[0]) ||
	    node->ops->get_u32(node->context, "athrill,reset-causes", 1, &s->causes[1]) ||
	    !s->causes[0] || !s->causes[1]))) {
		free(s);
		return -1;
	}
	*instance = s;
	return 0;
}

static sint32 create_esp32c3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, &esp32c3, instance);
}

static sint32 create_esp32s3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, &esp32s3, instance);
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Timg *s = instance;

	s->resources = args->resources;
	s->context = args->context;
	const AthrillDeviceResourceOps *ops = s->resources;

	if (s->causes[0] && (ops->abi_minor < 38U ||
	    ops->struct_size < offsetof(AthrillDeviceResourceOps, get_reset_controller) +
	                       sizeof(ops->get_reset_controller) ||
	    !ops->get_reset_controller ||
	    ops->get_reset_controller(s->context, "athrill,reset-controller", &s->controller))) {
		return -1;
	}
	if (s->has_lines) {
		for (unsigned i = 0; i <= s->chip->timers; i++) {
			if (s->resources->get_interrupt(s->context, NULL, i, &s->lines[i])) {
				return -1;
			}
		}
	}
	return 0;
}

static sint32 reset(void *instance)
{
	Timg *s = instance;

	for (unsigned i = 0; i < TIMERS; i++) {
		s->timer[i] = (Timer){.conf = 0x60002000U};
	}
	s->wconf = 0x4c000U;
	s->pre = 1;
	s->hold[0] = 0x18cba80U;
	s->hold[1] = 0x7ffffffU;
	s->hold[2] = 0xfffffU;
	s->hold[3] = 0xfffffU;
	s->key = UNLOCK;
	s->waiting = FALSE;
	feed(s, s->ops->time_now(s->machine));
	s->cali = 0x13000U;
	s->limit = 0xffffff98U;
	s->mode = 2;
	s->value = calibration(s) & VALUE_MASK;
	s->ends = 0;
	s->ena = 0;
	s->raw = 0;
	s->clk = s->chip->clk;
	s->date = s->chip->date;
	tell(s);
	s->ops->end_batch(s->machine);
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceMmioOps),
	read_mmio, write_mmio
};

static void timg_fields(void *instance, const AthrillStateIo *io)
{
	Timg *s = instance;

	for (unsigned i = 0; i < s->chip->timers; i++) {
		Timer *t = &s->timer[i];

		ATHRILL_STATE_U32(io, t, conf, UINT32_MAX);
		ATHRILL_STATE_U64(io, t, val);
		ATHRILL_STATE_U64(io, t, at);
		ATHRILL_STATE_U64(io, t, kept);
		ATHRILL_STATE_U64(io, t, alarm);
		ATHRILL_STATE_U64(io, t, load);
	}
	ATHRILL_STATE_U32(io, s, wconf, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, pre, UINT32_MAX);
	for (unsigned i = 0; i < 4; i++) {
		ATHRILL_STATE_U32(io, s, hold[i], UINT32_MAX);
	}
	ATHRILL_STATE_U32(io, s, key, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, stage, 3);
	ATHRILL_STATE_U64(io, s, from);
	ATHRILL_STATE_U32(io, s, past, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, cali, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, limit, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, value, UINT32_MAX);
	ATHRILL_STATE_U64(io, s, ends);
	ATHRILL_STATE_U32(io, s, mode, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, ena, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, raw, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, clk, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, date, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, irq, UINT32_MAX);
	if (ATHRILL_STATE_BOOL(io, s, waiting) && !s->controller.ops) {
		io->refuse(io->context, "watchdog waiting without a reset controller");
	}
}

static const AthrillDeviceStateOps esp32c3_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "espressif,esp32c3-timg", 2, NULL,
	timg_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_esp32c3_timg_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32c3-timg", "1", NULL,
	create_esp32c3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &esp32c3_state
};

static const AthrillDeviceStateOps esp32s3_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "espressif,esp32s3-timg", 1, NULL,
	timg_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_esp32s3_timg_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32s3-timg", "1", NULL,
	create_esp32s3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &esp32s3_state
};
