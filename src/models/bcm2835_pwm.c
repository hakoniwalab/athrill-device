/*
 * The Raspberry Pi's PWM controller with its two channels (brcm,bcm2835-pwm,
 * the same in the BCM2711), as documented in Broadcom's "BCM2711 ARM
 * Peripherals", chapter 8, and the clock that it runs from (chapter 5.4 of the
 * same: CM_PWMCTL and CM_PWMDIV of the clock manager).
 *
 * There is what motors and buzzers use: the mark-space mode (MSEN), in which a
 * channel is high for DAT clocks of each period of RNG clocks, with POLA and
 * SBIT. A message tells when firmware chooses something else: the other PWM
 * mode, the serialiser and the FIFO, with which a channel sends nothing.
 *
 * What the manual does not say, and is chosen here: a channel takes new values
 * of RNG and DAT when a period ends, or at once if its level does not change
 * (DAT is 0, or not less than RNG); a start of the clock starts a period.
 *
 * The edges come at the exact time, rounded up to the target's clock.
 *
 * Node: reg has two windows: the controller, and CM_PWMCTL and CM_PWMDIV.
 *   athrill,clock-sources = <number Hz>...    the clock's sources (SRC)
 *   #gpio-cells = <2>                         the outputs are the lines 0 and 1
 * A GPIO controller brings them to its pins (athrill,alternate-gpios).
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_clock_rate.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PWM_CTL 0x00U
#define PWM_STA 0x04U
#define PWM_DMAC 0x08U
#define PWM_RNG1 0x10U
#define PWM_DAT1 0x14U
#define PWM_RNG2 0x20U
#define PWM_DAT2 0x24U
#define PWM_REGISTERS 0x28U

/* The bits of one channel in CTL */
#define CTL_PWEN (1U << 0)
#define CTL_MODE (1U << 1)
#define CTL_SBIT (1U << 3)
#define CTL_POLA (1U << 4)
#define CTL_USEF (1U << 5)
#define CTL_MSEN (1U << 7)
#define CTL_CHANNEL_SHIFT 8U
#define CTL_KEPT 0xBFBFU		/* CLRF1 (6) is an action, and 14 is not there */

#define STA_EMPT1 (1U << 1)
#define STA_STA1_SHIFT 9U

#define RNG_RESET 0x20U
#define DMAC_RESET 0x707U

#define CM_CTL 0x0U
#define CM_DIV 0x4U
#define CM_REGISTERS 0x8U
#define CM_PASSWORD 0x5A000000U
#define CM_PASSWORD_MASK 0xFF000000U
#define CM_CTL_KEPT 0x73FU
#define CM_SRC 0xFU
#define CM_ENAB (1U << 4)
#define CM_KILL (1U << 5)
#define CM_BUSY (1U << 7)
#define CM_MASH (3U << 9)
#define CM_DIV_FRACTION_BITS 12U
#define CM_SOURCES 16U

#define CHANNELS 2U

typedef struct {
	uint32 rng;			/* as written */
	uint32 dat;
	uint32 period;			/* of the period under way */
	uint32 mark;
	std_bool sending;
	std_bool high;			/* before POLA */
	uint64 start;			/* of the period under way, in the target's clocks */
	uint64 start_fraction;		/* and this many parts of a clock_hz-th */
	AthrillDeviceGpioLine line;
} Channel;

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	const AthrillDeviceResourceOps *resources;
	void *resource_context;
	uint64 base;
	uint64 clock_base;
	uint32 source_hz[CM_SOURCES];
	uint32 ctl;
	uint32 dmac;
	uint32 clock_ctl;
	uint32 clock_div;
	uint64 clock_hz;		/* 0: stopped */
	std_bool told_unsupported;
	std_bool restored;		/* and has not done anything yet */
	Channel channels[CHANNELS];
} Bcm2835Pwm;

static uint32 channel_control(const Bcm2835Pwm *p, uint32 index)
{
	return (p->ctl >> (index * CTL_CHANNEL_SHIFT)) & 0xFFU;
}

/* The channel's pin follows its state. */
static void output(Bcm2835Pwm *p, uint32 index)
{
	const Channel *c = &p->channels[index];
	uint32 control = channel_control(p, index);
	uint32 level;

	if (c->sending) {
		level = c->high ? 1U : 0U;
		if ((control & CTL_POLA) != 0U) {
			level ^= 1U;
		}
	} else {
		level = ((control & CTL_SBIT) != 0U) ? 1U : 0U;
	}
	(void)p->resources->publish_gpio_outputs(p->resource_context, &c->line, 1U, level);
}

/* The level does not change during a period. */
static std_bool is_constant(const Channel *c)
{
	return (c->mark == 0U) || (c->mark >= c->period);
}

/* The target's clock when so many clocks of the period under way are over */
static uint64 time_of(const Bcm2835Pwm *p, const Channel *c, uint32 clocks)
{
	AthrillClockRate rate = { p->target_ops->time_frequency_hz(p->target) };
	uint64_t rest = c->start_fraction;
	uint64 whole = athrill_clocks_of_counts_rest(rate, clocks, p->clock_hz, &rest);

	return c->start + whole + ((rest != 0U) ? 1U : 0U);
}

/* A period starts, with the values as they are now. */
static void begin_period(Channel *c)
{
	c->period = c->rng;
	c->mark = c->dat;
	c->high = ((c->mark != 0U) && (c->period != 0U)) ? TRUE : FALSE;
}

/* The next period starts where this one ends. */
static void next_period(const Bcm2835Pwm *p, Channel *c)
{
	AthrillClockRate rate = { p->target_ops->time_frequency_hz(p->target) };
	uint64_t rest = c->start_fraction;

	c->start += athrill_clocks_of_counts_rest(rate, c->period, p->clock_hz, &rest);
	c->start_fraction = rest;
	begin_period(c);
}

/* A channel sends what is due until now. */
static void advance_channel(Bcm2835Pwm *p, uint32 index, uint64 now)
{
	Channel *c = &p->channels[index];

	while (c->sending && !is_constant(c)) {
		if (c->high) {
			if (now < time_of(p, c, c->mark)) {
				return;
			}
			c->high = FALSE;
		} else {
			if (now < time_of(p, c, c->period)) {
				return;
			}
			next_period(p, c);
		}
		output(p, index);
	}
}

/* A period of a broken snapshot can lie far away. It starts now, as all periods since then would take too long. */
static void check_start(const Bcm2835Pwm *p, Channel *c, uint64 now)
{
	if (c->sending && !is_constant(c) && ((c->start > now) || ((now - c->start) >
	    (time_of(p, c, c->period) - c->start + p->target_ops->time_frequency_hz(p->target))))) {
		c->start = now;
	}
}

static void advance(Bcm2835Pwm *p, uint64 now)
{
	uint32 i;

	if (p->restored) {
		p->restored = FALSE;
		for (i = 0U; i < CHANNELS; i++) {
			check_start(p, &p->channels[i], now);
		}
	}
	for (i = 0U; i < CHANNELS; i++) {
		advance_channel(p, i, now);
	}
}

static void start_channel(Bcm2835Pwm *p, uint32 index, uint64 now)
{
	Channel *c = &p->channels[index];

	c->start = now;
	c->start_fraction = 0U;
	begin_period(c);
	output(p, index);
}

static std_bool is_sending(const Bcm2835Pwm *p, uint32 index)
{
	return ((channel_control(p, index) & (CTL_PWEN | CTL_MSEN | CTL_MODE | CTL_USEF)) == (CTL_PWEN | CTL_MSEN)) ? TRUE : FALSE;
}

/* Which channels send, after a change of CTL or of the clock */
static void update_channels(Bcm2835Pwm *p, uint64 now, std_bool clock_started)
{
	uint32 i;

	for (i = 0U; i < CHANNELS; i++) {
		Channel *c = &p->channels[i];
		std_bool was_sending = c->sending;

		c->sending = is_sending(p, i);
		if (!c->sending && ((channel_control(p, i) & CTL_PWEN) != 0U) && !p->told_unsupported) {
			p->told_unsupported = TRUE;
			fprintf(stderr, "WARNING: %s: firmware uses a mode that this model does not have; only MSEN without MODE and USEF sends\n", p->node->path);
		}
		if (c->sending && (!was_sending || clock_started)) {
			start_channel(p, i, now);
		} else {
			output(p, i);
		}
	}
}

/* Without a clock nothing moves on: a level stays as it is. */
static uint64 clock_frequency(const Bcm2835Pwm *p)
{
	uint64 source = p->source_hz[p->clock_ctl & CM_SRC];
	uint32 divisor = p->clock_div;

	if (((p->clock_ctl & CM_ENAB) == 0U) || ((p->clock_ctl & CM_KILL) != 0U)) {
		return 0U;
	}
	if ((p->clock_ctl & CM_MASH) == 0U) {
		divisor &= ~((1U << CM_DIV_FRACTION_BITS) - 1U);	/* no fraction */
	}
	if (divisor < (1U << CM_DIV_FRACTION_BITS)) {
		return 0U;
	}
	return (source << CM_DIV_FRACTION_BITS) / divisor;
}

static void write_clock(Bcm2835Pwm *p, uint32 offset, uint32 value, uint64 now)
{
	uint64 before = p->clock_hz;

	if ((value & CM_PASSWORD_MASK) != CM_PASSWORD) {
		return;
	}
	if (offset == CM_CTL) {
		p->clock_ctl = value & CM_CTL_KEPT;
	} else {
		p->clock_div = value & ~CM_PASSWORD_MASK;
	}
	p->clock_hz = clock_frequency(p);
	if ((p->clock_hz != before) && (p->clock_hz != 0U)) {
		update_channels(p, now, TRUE);
	}
}

static uint32 read_clock(const Bcm2835Pwm *p, uint32 offset)
{
	uint32 value;

	if (offset == CM_DIV) {
		return p->clock_div;
	}
	value = p->clock_ctl;
	if (((value & CM_ENAB) != 0U) && ((value & CM_KILL) == 0U)) {
		value |= CM_BUSY;
	}
	return value;
}

/* New values for a channel whose level does not change apply at once. */
static void values_changed(Bcm2835Pwm *p, uint32 index, uint64 now)
{
	Channel *c = &p->channels[index];

	if (c->sending && is_constant(c)) {
		start_channel(p, index, now);
	}
}

static void write_register(Bcm2835Pwm *p, uint32 offset, uint32 value, uint64 now)
{
	switch (offset) {
	case PWM_CTL:
		p->ctl = value & CTL_KEPT;
		update_channels(p, now, FALSE);
		break;
	case PWM_DMAC:
		p->dmac = value;
		break;
	case PWM_RNG1:
	case PWM_RNG2:
		p->channels[(offset - PWM_RNG1) / 0x10U].rng = value;
		values_changed(p, (offset - PWM_RNG1) / 0x10U, now);
		break;
	case PWM_DAT1:
	case PWM_DAT2:
		p->channels[(offset - PWM_DAT1) / 0x10U].dat = value;
		values_changed(p, (offset - PWM_DAT1) / 0x10U, now);
		break;
	default:
		break;		/* STA has only errors to clear; there is no FIFO */
	}
}

static uint32 read_register(const Bcm2835Pwm *p, uint32 offset)
{
	uint32 value;
	uint32 i;

	switch (offset) {
	case PWM_CTL:
		return p->ctl;
	case PWM_STA:
		value = STA_EMPT1;
		for (i = 0U; i < CHANNELS; i++) {
			if (p->channels[i].sending && (p->clock_hz != 0U)) {
				value |= 1U << (STA_STA1_SHIFT + i);
			}
		}
		return value;
	case PWM_DMAC:
		return p->dmac;
	case PWM_RNG1:
	case PWM_RNG2:
		return p->channels[(offset - PWM_RNG1) / 0x10U].rng;
	case PWM_DAT1:
	case PWM_DAT2:
		return p->channels[(offset - PWM_DAT1) / 0x10U].dat;
	default:
		return 0U;
	}
}

static std_bool is_in(uint64 address, uint64 base, uint32 registers)
{
	return (address >= base) && (address < (base + registers));
}

static sint32 pwm_mmio_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	const Bcm2835Pwm *p = instance;

	if ((size != 4U) || ((address & 3U) != 0U)) {
		return -1;
	}
	if (is_in(address, p->base, PWM_REGISTERS)) {
		*value = read_register(p, (uint32)(address - p->base));
		return 0;
	}
	if (is_in(address, p->clock_base, CM_REGISTERS)) {
		*value = read_clock(p, (uint32)(address - p->clock_base));
		return 0;
	}
	return -1;
}

static sint32 pwm_mmio_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Bcm2835Pwm *p = instance;
	uint64 now = p->target_ops->time_now(p->target);

	if ((size != 4U) || ((address & 3U) != 0U)) {
		return -1;
	}
	if (p->clock_hz != 0U) {
		advance(p, now);
	}
	if (is_in(address, p->base, PWM_REGISTERS)) {
		write_register(p, (uint32)(address - p->base), (uint32)value, now);
	} else if (is_in(address, p->clock_base, CM_REGISTERS)) {
		write_clock(p, (uint32)(address - p->clock_base), (uint32)value, now);
	} else {
		return -1;
	}
	if ((p->resources->struct_size >= (offsetof(AthrillDeviceResourceOps, request_tick) + sizeof(void *))) &&
	    (p->resources->request_tick != NULL)) {
		p->resources->request_tick(p->resource_context);
	}
	return 0;
}

static const AthrillDeviceMmioOps pwm_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), pwm_mmio_read, pwm_mmio_write
};

static sint32 read_clock_sources(Bcm2835Pwm *p)
{
	const AthrillDeviceNode *node = p->node;
	uint32 number;
	uint32 i;

	for (i = 0U; node->ops->get_u32(node->context, "athrill,clock-sources", i, &number) == 0; i += 2U) {
		if ((number >= CM_SOURCES) ||
		    (node->ops->get_u32(node->context, "athrill,clock-sources", i + 1U, &p->source_hz[number]) != 0)) {
			return -1;
		}
	}
	return (i != 0U) ? 0 : -1;
}

static sint32 pwm_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	Bcm2835Pwm *p;
	uint64 size = 0U;
	uint64 clock_size = 0U;

	if ((ops == NULL) || (ops->time_now == NULL) || (ops->time_frequency_hz == NULL) ||
	    (node->ops->struct_size < sizeof(AthrillDeviceNodeOps)) || (node->ops->get_reg == NULL)) {
		return -1;
	}
	p = calloc(1U, sizeof(*p));
	if (p == NULL) {
		return -1;
	}
	p->target_ops = ops;
	p->target = args->target;
	p->node = node;
	if ((node->ops->get_reg(node->context, 0U, &p->base, &size) != 0) || (size < PWM_REGISTERS) ||
	    (node->ops->get_reg(node->context, 1U, &p->clock_base, &clock_size) != 0) || (clock_size < CM_REGISTERS) ||
	    (read_clock_sources(p) != 0)) {
		fprintf(stderr, "%s: needs reg with the controller and its clock, and athrill,clock-sources\n", node->path);
		free(p);
		return -1;
	}
	*instance = p;
	return 0;
}

static sint32 pwm_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Bcm2835Pwm *p = instance;
	uint32 i;

	p->resources = args->resources;
	p->resource_context = args->context;
	for (i = 0U; i < CHANNELS; i++) {
		AthrillDeviceSpecifier spec;

		memset(&spec, 0, sizeof(spec));
		spec.provider = p->node->id;
		spec.provider_path = p->node->path;
		spec.provider_compatible = p->node->matched_compatible;
		spec.cell_count = 2U;
		spec.cells[0] = i;
		if (args->resources->gpio_resolve(args->context, &spec, &p->channels[i].line) != 0) {
			return -1;
		}
	}
	return 0;
}

static sint32 pwm_reset(void *instance)
{
	Bcm2835Pwm *p = instance;
	uint32 i;

	p->ctl = 0U;
	p->dmac = DMAC_RESET;
	p->clock_ctl = 0U;
	p->clock_div = 0U;
	p->clock_hz = 0U;
	for (i = 0U; i < CHANNELS; i++) {
		p->channels[i].rng = RNG_RESET;
		p->channels[i].dat = 0U;
		p->channels[i].sending = FALSE;
		output(p, i);
	}
	return 0;
}

static sint32 pwm_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Bcm2835Pwm *p = instance;
	uint32 i;

	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	if (p->clock_hz == 0U) {
		return 0;
	}
	advance(p, now);
	for (i = 0U; i < CHANNELS; i++) {
		const Channel *c = &p->channels[i];

		if (c->sending && !is_constant(c)) {
			uint64 interval = time_of(p, c, c->high ? c->mark : c->period) - now;

			if (interval < result->next_event_interval) {
				result->next_event_interval = interval;
			}
		}
	}
	return 0;
}

static void channel_fields(Channel *c, const AthrillStateIo *io)
{
	ATHRILL_STATE_U32(io, c, rng, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, dat, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, period, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, mark, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, c, high);
	ATHRILL_STATE_U64(io, c, start);
	ATHRILL_STATE_U64(io, c, start_fraction);
}

static void pwm_fields(void *instance, const AthrillStateIo *io)
{
	Bcm2835Pwm *p = instance;
	uint32 i;

	ATHRILL_STATE_U32(io, p, ctl, UINT32_MAX);
	ATHRILL_STATE_U32(io, p, dmac, UINT32_MAX);
	ATHRILL_STATE_U32(io, p, clock_ctl, UINT32_MAX);
	ATHRILL_STATE_U32(io, p, clock_div, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, p, told_unsupported);
	for (i = 0U; i < CHANNELS; i++) {
		channel_fields(&p->channels[i], io);
	}
}

static void pwm_loaded(void *instance)
{
	Bcm2835Pwm *p = instance;
	uint32 i;

	p->clock_hz = clock_frequency(p);
	for (i = 0U; i < CHANNELS; i++) {
		p->channels[i].sending = is_sending(p, i);
	}
	p->restored = TRUE;
}

static const AthrillDeviceStateOps pwm_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2835-pwm", 1, NULL, pwm_fields, pwm_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_bcm2835_pwm_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2835-pwm", "1", NULL,
	pwm_create, free, &pwm_mmio, NULL, NULL, NULL,
	pwm_connect, pwm_reset, pwm_tick, NULL, NULL, &pwm_state
};
