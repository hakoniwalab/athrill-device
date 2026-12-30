/* System timer of the ESP32-C3 and ESP32-S3. See docs/design/state/esp32c3-systimer.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_clock_rate.h"

#include <stdlib.h>
#include <string.h>

enum {
	CONF = 0x00, UNIT_OP = 0x04, LOAD_HI = 0x0c, TARGET_HI = 0x1c,
	TARGET_CONF = 0x34, VALUE_HI = 0x40, COMP_LOAD = 0x50, UNIT_LOAD = 0x5c,
	INT_ENA = 0x64, INT_RAW = 0x68, INT_CLR = 0x6c, INT_ST = 0x70, REAL_TARGET = 0x74, REAL_TARGET_END = 0x8c,
	DATE = 0xfc
};

#define COUNT_MASK ((1ULL << 52) - 1U)
#define DUE_LIMIT ((1ULL << 51) - 1U)
#define PERIOD_MODE (1U << 30)
#define PERIOD_MASK 0x3ffffffU

typedef struct {
	uint32 date;
	std_bool real_targets;		/* registers with the counts that the comparators wait for */
} Chip;

static const Chip esp32c3 = {0x2006171U, FALSE};
static const Chip esp32s3 = {0x2012251U, TRUE};

typedef struct {
	const Chip *chip;
	const AthrillDeviceTargetOps *ops;
	void *machine;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base, size;
	AthrillClockRate rate;
	uint32 hz;
	std_bool has_lines;
	AthrillDeviceIrqLine lines[3];

	uint32 conf;
	uint64 load[2], kept[2], off[2];
	uint64 target[3], alarm[3];
	uint32 tconf[3], step[3];
	std_bool armed[3];
	uint32 ena, raw, date, irq;
} Systimer;

static uint64 ticks(const Systimer *s, uint64 now)
{
	return athrill_clock_to_units(s->rate, now, s->hz) & COUNT_MASK;
}

static uint32 run_bit(unsigned n)
{
	return 1U << (30U - n);
}

static uint32 work_bit(unsigned x)
{
	return 1U << (24U - x);
}

static uint64 count(const Systimer *s, unsigned n, uint64 time)
{
	return (s->off[n] + ((s->conf & run_bit(n)) ? time : 0U)) & COUNT_MASK;
}

static void begin(Systimer *s, unsigned x, uint64 time)
{
	if (s->tconf[x] & PERIOD_MODE) {
		uint64 current = count(s, s->tconf[x] >> 31, time);

		s->alarm[x] = (current + s->step[x]) & COUNT_MASK;
		s->armed[x] = s->step[x] != 0U;
	}
}

static void tell(Systimer *s)
{
	uint32 level = s->raw & s->ena;
	uint32 changed = s->irq ^ level;

	s->irq = level;
	if (s->has_lines) {
		for (unsigned x = 0; x < 3; x++) {
			if (changed & (1U << x)) {
				(void)s->ops->irq_set(s->machine, s->lines[x], (level & (1U << x)) != 0U);
			}
		}
	}
}

static void update(Systimer *s, uint64 time)
{
	for (unsigned x = 0; x < 3; x++) {
		if (!s->armed[x] || !(s->conf & work_bit(x))) {
			continue;
		}
		uint64 current = count(s, s->tconf[x] >> 31, time);
		uint64 passed = (current - s->alarm[x]) & COUNT_MASK;

		if (passed < DUE_LIMIT) {
			s->raw |= 1U << x;
			if (s->tconf[x] & PERIOD_MODE) {
				/* Keep the original grid even if several periods passed. */
				s->alarm[x] = (current + s->step[x] - passed % s->step[x]) & COUNT_MASK;
			} else {
				s->armed[x] = FALSE;
			}
		}
	}
	tell(s);
}

/* The first clock with distance more counts. The last count needs only
 * the part of a count left at now. Split the rest before multiplying. */
static uint64 clocks_until(const Systimer *s, uint64 now, uint64 distance)
{
	uint64 rate = s->rate.hz;
	uint64 phase = ((now % rate) * s->hz) % rate;
	uint64 whole = (distance - 1U) / s->hz;
	uint64 part = ((distance - 1U) % s->hz) * rate + (rate - phase);
	uint64 extra = part / s->hz + (part % s->hz != 0U);

	if (whole > (UINT64_MAX - now) / rate || extra > UINT64_MAX - now - whole * rate) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	return whole * rate + extra;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Systimer *s = instance;
	uint64 time = ticks(s, now);

	update(s, time);
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	for (unsigned x = 0; x < 3; x++) {
		unsigned n = s->tconf[x] >> 31;

		if (s->armed[x] && (s->conf & work_bit(x)) && (s->conf & run_bit(n))) {
			uint64 distance = (s->alarm[x] - count(s, n, time)) & COUNT_MASK;
			uint64 delay = clocks_until(s, now, distance);

			if (delay < result->next_event_interval) {
				result->next_event_interval = delay;
			}
		}
	}
	return 0;
}

static std_bool valid(const Systimer *s, uint64 address, uint32 size)
{
	return size == 4U && !(address & 3U) && address >= s->base && address - s->base <= s->size - 4U;
}

static uint32 half(uint64 number, uint64 offset)
{
	return (uint32)((offset & 4U) ? number : number >> 32);
}

static uint64 replace_half(uint64 number, uint64 offset, uint32 value)
{
	if (offset & 4U) {
		return (number & ~((uint64)UINT32_MAX)) | value;
	}
	return ((uint64)(value & 0xfffffU) << 32) | (uint32)number;
}

static uint32 read_register(const Systimer *s, uint64 offset)
{
	switch (offset) {
	case CONF:
		return s->conf;
	case UNIT_OP:
	case UNIT_OP + 4:
		return 1U << 29;
	case INT_ENA:
		return s->ena;
	case INT_RAW:
		return s->raw;
	case INT_ST:
		return s->raw & s->ena;
	case DATE:
		return s->date;
	default:
		break;
	}
	if (offset >= LOAD_HI && offset < TARGET_HI) {
		return half(s->load[(offset - LOAD_HI) / 8U], offset - LOAD_HI);
	}
	if (offset >= TARGET_HI && offset < TARGET_CONF) {
		return half(s->target[(offset - TARGET_HI) / 8U], offset - TARGET_HI);
	}
	if (offset >= TARGET_CONF && offset < VALUE_HI) {
		return s->tconf[(offset - TARGET_CONF) / 4U];
	}
	if (offset >= VALUE_HI && offset < COMP_LOAD) {
		return half(s->kept[(offset - VALUE_HI) / 8U], offset - VALUE_HI);
	}
	if (s->chip->real_targets && offset >= REAL_TARGET && offset < REAL_TARGET_END) {
		uint64 place = offset - REAL_TARGET;

		return half(s->alarm[place / 8U], place ^ 4U);	/* the low half comes first */
	}
	return 0U;
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Systimer *s = instance;

	if (!value || !valid(s, address, size)) {
		return -1;
	}
	*value = read_register(s, address - s->base);
	return 0;
}

static void configure(Systimer *s, uint32 value, uint64 time)
{
	uint32 old = s->conf;

	s->conf = value & 0xffc00001U;
	for (unsigned n = 0; n < 2; n++) {
		if ((old ^ s->conf) & run_bit(n)) {
			uint64 change = (s->conf & run_bit(n)) ? -time : time;

			s->off[n] = (s->off[n] + change) & COUNT_MASK;
		}
	}
	for (unsigned x = 0; x < 3; x++) {
		if ((s->conf & ~old) & work_bit(x)) {
			begin(s, x, time);
		}
	}
}

static void configure_target(Systimer *s, unsigned x, uint32 value, uint64 time)
{
	uint32 old = s->tconf[x];

	s->tconf[x] = value & 0xc3ffffffU;
	if ((old ^ value) & PERIOD_MODE) {
		if (value & PERIOD_MODE) {
			begin(s, x, time);
		} else {
			s->alarm[x] = s->target[x];
			s->armed[x] = FALSE;
		}
	}
}

static void write_register(Systimer *s, uint64 offset, uint32 value, uint64 time)
{
	switch (offset) {
	case CONF:
		configure(s, value, time);
		break;
	case UNIT_OP:
	case UNIT_OP + 4: {
		unsigned n = (offset - UNIT_OP) / 4U;

		if (value & (1U << 30)) {
			s->kept[n] = count(s, n, time);
		}
		break;
	}
	case UNIT_LOAD:
	case UNIT_LOAD + 4: {
		unsigned n = (offset - UNIT_LOAD) / 4U;

		if (value & 1U) {
			s->off[n] = (s->load[n] - ((s->conf & run_bit(n)) ? time : 0U)) & COUNT_MASK;
		}
		break;
	}
	case INT_ENA:
		s->ena = value & 7U;
		break;
	case INT_RAW:
	case INT_CLR:
		s->raw &= ~value;
		break;
	case DATE:
		s->date = value;
		break;
	default:
		if (offset >= LOAD_HI && offset < TARGET_HI) {
			unsigned n = (offset - LOAD_HI) / 8U;

			s->load[n] = replace_half(s->load[n], offset - LOAD_HI, value);
		} else if (offset >= TARGET_HI && offset < TARGET_CONF) {
			unsigned x = (offset - TARGET_HI) / 8U;

			s->target[x] = replace_half(s->target[x], offset - TARGET_HI, value);
		} else if (offset >= TARGET_CONF && offset < VALUE_HI) {
			configure_target(s, (offset - TARGET_CONF) / 4U, value, time);
		} else if (offset >= COMP_LOAD && offset < UNIT_LOAD && (value & 1U)) {
			unsigned x = (offset - COMP_LOAD) / 4U;

			s->step[x] = s->tconf[x] & PERIOD_MASK;
			s->alarm[x] = s->target[x];
			s->armed[x] = TRUE;
			begin(s, x, time);
		}
	}
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Systimer *s = instance;

	if (!valid(s, address, size)) {
		return -1;
	}
	uint64 offset = address - s->base;
	uint64 time = ticks(s, s->ops->time_now(s->machine));

	write_register(s, offset, (uint32)value, time);
	update(s, time);
	s->ops->end_batch(s->machine);
	if (offset == CONF || (offset >= TARGET_CONF && offset < VALUE_HI) ||
	    (offset >= COMP_LOAD && offset < INT_ENA && (value & 1U))) {
		s->resources->request_tick(s->context);
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, const Chip *chip, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const void *data;
	uint32 length;
	Systimer *s = calloc(1U, sizeof(*s));

	if (!s) {
		return -1;
	}
	s->chip = chip;
	s->ops = args->target_ops;
	s->machine = args->target;
	if (!s->ops->time_now || !s->ops->time_frequency_hz || !s->ops->end_batch ||
	    node->ops->get_reg(node->context, 0U, &s->base, &s->size) != 0 || s->size < 0x100U ||
	    node->ops->get_property(node->context, "clock-frequency", &data, &length) != 0 || length != 4U ||
	    node->ops->get_u32(node->context, "clock-frequency", 0U, &s->hz) != 0 || !s->hz) {
		free(s);
		return -1;
	}
	s->rate.hz = s->ops->time_frequency_hz(s->machine);
	s->has_lines = node->ops->get_property(node->context, "interrupts", &data, &length) == 0;
	if (!s->rate.hz || (s->has_lines && !s->ops->irq_set)) {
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
	Systimer *s = instance;

	s->resources = args->resources;
	s->context = args->context;
	if (s->has_lines) {
		for (unsigned x = 0; x < 3; x++) {
			if (s->resources->get_interrupt(s->context, NULL, x, &s->lines[x]) != 0) {
				return -1;
			}
		}
	}
	return 0;
}

static sint32 reset(void *instance)
{
	Systimer *s = instance;

	s->conf = 0x46000000U;
	s->date = s->chip->date;
	memset(s->load, 0, sizeof(s->load));
	memset(s->kept, 0, sizeof(s->kept));
	memset(s->off, 0, sizeof(s->off));
	memset(s->target, 0, sizeof(s->target));
	memset(s->tconf, 0, sizeof(s->tconf));
	memset(s->alarm, 0, sizeof(s->alarm));
	memset(s->step, 0, sizeof(s->step));
	memset(s->armed, 0, sizeof(s->armed));
	s->ena = 0U;
	s->raw = 0U;
	tell(s);
	s->ops->end_batch(s->machine);
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceMmioOps),
	read_mmio, write_mmio
};

static void systimer_fields(void *instance, const AthrillStateIo *io)
{
	Systimer *s = instance;

	ATHRILL_STATE_U32(io, s, conf, UINT32_MAX);
	for (unsigned n = 0; n < 2; n++) {
		ATHRILL_STATE_U64(io, s, load[n]);
		ATHRILL_STATE_U64(io, s, kept[n]);
		ATHRILL_STATE_U64(io, s, off[n]);
	}
	for (unsigned x = 0; x < 3; x++) {
		ATHRILL_STATE_U64(io, s, target[x]);
		uint32 mode = ATHRILL_STATE_U32(io, s, tconf[x], UINT32_MAX);
		ATHRILL_STATE_U64(io, s, alarm[x]);
		uint32 step = ATHRILL_STATE_U32(io, s, step[x], UINT32_MAX);
		std_bool armed = ATHRILL_STATE_BOOL(io, s, armed[x]);

		if (armed && (mode & PERIOD_MODE) && !step) {
			io->refuse(io->context, "armed comparator with zero period");
		}
	}
	ATHRILL_STATE_U32(io, s, ena, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, raw, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, date, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, irq, UINT32_MAX);
}

static const AthrillDeviceStateOps esp32c3_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "espressif,esp32c3-systimer", 1, NULL,
	systimer_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_esp32c3_systimer_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32c3-systimer", "1", NULL,
	create_esp32c3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &esp32c3_state
};

static const AthrillDeviceStateOps esp32s3_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "espressif,esp32s3-systimer", 1, NULL,
	systimer_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_esp32s3_systimer_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32s3-systimer", "1", NULL,
	create_esp32s3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &esp32s3_state
};
