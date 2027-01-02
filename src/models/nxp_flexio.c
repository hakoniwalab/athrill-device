/* SPDX-License-Identifier: MIT */
/* NXP FlexIO of the i.MX RT as eight transmitters that each put the words of a buffer on a pin, as for DShot.
 * Specification: docs/design/state/nxp-flexio.md, whose numbers stand in the comments here. */
#include "models.h"
#include "athrill_part.h"

#include <stdlib.h>
#include <string.h>

enum { UNITS = 8, PINS = 16, MINIMUM_REGION = 0x7a0 };

enum {
	VERID = 0x00, PARAM = 0x04, CTRL = 0x08, SHIFTSTAT = 0x10, SHIFTERR = 0x14, TIMSTAT = 0x18,
	SHIFTSIEN = 0x20, SHIFTEIEN = 0x24, TIMIEN = 0x28, SHIFTSDEN = 0x30, SHIFTSTATE = 0x40,
	SHIFTCTL = 0x080, SHIFTCFG = 0x100, SHIFTBUF = 0x200, TIMCTL = 0x400, TIMCFG = 0x480, TIMCMP = 0x500
};

enum { FLEXEN = 0x1, SWRST = 0x2 };
static const uint32 ctrl_keep = 0xc0000007U, flags_keep = 0xffU;

/* The registers that each unit has: a shifter and its timer. */
enum { R_SHIFTCTL, R_SHIFTCFG, R_SHIFTBUF, R_TIMCTL, R_TIMCFG, R_TIMCMP, UNIT_REGS };
static const struct { uint32 at, keep; } unit_regs[UNIT_REGS] = {
	{SHIFTCTL, 0x07831f87U}, {SHIFTCFG, 0x001f0133U}, {SHIFTBUF, 0xffffffffU},
	{TIMCTL, 0x3fc31f83U}, {TIMCFG, 0x03377732U}, {TIMCMP, 0x0000ffffU}
};

enum { LEVEL_IDLE, LEVEL_HIGH, LEVEL_LOW, LEVELS };

typedef struct {
	uint32 regs[UNIT_REGS];
	std_bool shifting;
	uint32 word;		/* on its way out, the lowest bit first */
	uint64 begun;
	uint32 level;		/* of the last pulse. IDLE: it is over, and the listener knows */
	uint64 rise, fall;
} Unit;

typedef struct {
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillDeviceIrqLine line;
	uint64 base;
	uint32 clock_hz;
	uint32 ctrl, shiftstat, timstat, shiftsien, shifteien, timien;
	Unit units[UNITS];
	struct { AthrillDevicePwmPeriodCallback callback; void *listener; } pins[PINS];	/* who listens */
	std_bool irq_told;
} NxpFlexio;

static uint32 pin_of(const Unit *u) { return u->regs[R_SHIFTCTL] >> 8 & 0x1fU; }
static std_bool timer_on(const uint32 *regs) { return (regs[R_TIMCTL] & 3U) != 0U; }
static std_bool shifter_on(const uint32 *regs) { return (regs[R_SHIFTCTL] & 7U) != 0U; }
static uint32 bits_of(const Unit *u) { return ((u->regs[R_TIMCMP] >> 8) + 1U) / 2U; }

/* C01: what one unit may be set to. */
static std_bool settings_ok(const uint32 *regs, uint32 n)
{
	uint32 halves = (regs[R_TIMCMP] >> 8) + 1U;
	if (shifter_on(regs) &&
	    ((regs[R_SHIFTCTL] & ~0x1f00U) != (n << 24 | 0x00030002U) || (regs[R_SHIFTCTL] >> 8 & 0x1fU) >= PINS ||
	     regs[R_SHIFTCFG] != 0x20U)) {
		return FALSE;
	}
	return !timer_on(regs) ||
		(shifter_on(regs) && (regs[R_TIMCTL] & ~0x1f80U) == ((4U * n + 1U) << 24 | 0x00c00001U) &&
		 regs[R_TIMCFG] == 0x2200U && halves % 2U == 0U && halves <= 64U);
}

/* T02: when a bit of the word begins, in clocks of the target. */
static uint64 bit_time(const NxpFlexio *f, const Unit *u, uint32 bit)
{
	uint64 clocks = (uint64)bit * 2U * ((u->regs[R_TIMCMP] & 0xffU) + 1U);
	return u->begun + (clocks * f->ops->time_frequency_hz(f->target) + f->clock_hz - 1U) / f->clock_hz;
}

/* L01: the pulse is over at the next rise, or when the pin goes idle. */
static void pulse_over(NxpFlexio *f, Unit *u, uint64 now, std_bool idle)
{
	uint32 pin = pin_of(u);
	AthrillDevicePwmSample sample = {TRUE, now - u->rise, (u->level == LEVEL_HIGH ? now : u->fall) - u->rise};
	if (u->level == LEVEL_IDLE) {
		return;
	}
	u->level = LEVEL_IDLE;
	if (!f->pins[pin].callback) {
		return;
	}
	f->pins[pin].callback(f->pins[pin].listener, pin, u->rise, 1U, &sample);
	if (idle) {
		sample = (AthrillDevicePwmSample){FALSE, 0U, 0U};
		f->pins[pin].callback(f->pins[pin].listener, pin, now, 1U, &sample);
	}
}

/* L01: what the pin did since the word began, for the bits that began before this time. */
static void bits_out(NxpFlexio *f, Unit *u, uint64 until)
{
	uint32 bits = bits_of(u);
	for (uint32 bit = 0; bit < bits; bit++) {
		uint64 at = bit_time(f, u, bit);
		std_bool high = (u->word >> bit & 1U) != 0U;
		if (at >= until) {
			return;
		}
		if (high && u->level != LEVEL_HIGH) {
			pulse_over(f, u, at, FALSE);
			u->rise = at;
			u->level = LEVEL_HIGH;
		} else if (!high && u->level == LEVEL_HIGH) {
			u->fall = at;
			u->level = LEVEL_LOW;
		}
	}
}

/* N01: a full buffer goes out as soon as the shifter is free. */
static std_bool next_word(NxpFlexio *f, uint32 n, uint64 now)
{
	Unit *u = &f->units[n];
	if (u->shifting || (f->ctrl & (FLEXEN | SWRST)) != FLEXEN || !timer_on(u->regs) || (f->shiftstat >> n & 1U)) {
		return FALSE;
	}
	u->word = u->regs[R_SHIFTBUF];
	u->begun = now;
	u->shifting = TRUE;
	f->shiftstat |= 1U << n;
	if (f->resources) {
		f->resources->request_tick(f->context);
	}
	return TRUE;
}

/* N02: a word that is cut. */
static void cut(NxpFlexio *f, uint32 n, uint64 now)
{
	Unit *u = &f->units[n];
	if (u->shifting) {
		bits_out(f, u, now);
		pulse_over(f, u, now, TRUE);
		u->shifting = FALSE;
	}
}

/* The unit whose word is over first. UNITS: none goes out. */
static uint32 first_over(const NxpFlexio *f, uint64 *due)
{
	uint32 first = UNITS;
	for (uint32 n = 0; n < UNITS; n++) {
		const Unit *u = &f->units[n];
		if (u->shifting) {
			uint64 at = bit_time(f, u, bits_of(u));
			if (first == UNITS || at < *due) {
				first = n;
				*due = at;
			}
		}
	}
	return first;
}

/* H01 */
static void settle(NxpFlexio *f, uint64 now)
{
	uint64 due = 0;
	for (uint32 n = first_over(f, &due); n < UNITS && due <= now; n = first_over(f, &due)) {
		Unit *u = &f->units[n];
		bits_out(f, u, UINT64_MAX);		/* all, also those that take no whole clock */
		u->shifting = FALSE;
		f->timstat |= 1U << n;
		if (!next_word(f, n, due)) {
			pulse_over(f, u, due, TRUE);
		}
	}
}

static std_bool wants_irq(const NxpFlexio *f)
{
	return ((f->shiftstat & f->shiftsien) | (f->timstat & f->timien)) != 0U;
}

static void report(NxpFlexio *f)
{
	std_bool irq = wants_irq(f);
	if (f->resources && irq != f->irq_told) {
		f->irq_told = irq;
		if (irq) {
			f->resources->request_tick(f->context);
		}
		(void)f->ops->irq_set(f->target, f->line, irq);
	}
}

static void clear(NxpFlexio *f, uint64 now)
{
	for (uint32 n = 0; n < UNITS; n++) {
		cut(f, n, now);
		memset(f->units[n].regs, 0, sizeof(f->units[n].regs));
	}
	f->shiftstat = f->timstat = f->shiftsien = f->shifteien = f->timien = 0U;
}

/* A register of a unit: which one, and whose. */
static std_bool unit_register(uint32 offset, uint32 *reg, uint32 *n)
{
	for (uint32 r = 0; r < UNIT_REGS; r++) {
		if (offset - unit_regs[r].at < 4U * UNITS) {
			*reg = r;
			*n = (offset - unit_regs[r].at) / 4U;
			return TRUE;
		}
	}
	return FALSE;
}

/* W05 W06 */
static sint32 unit_write(NxpFlexio *f, uint32 reg, uint32 n, uint32 value, uint64 now)
{
	Unit *u = &f->units[n];
	uint32 regs[UNIT_REGS];
	memcpy(regs, u->regs, sizeof(regs));
	regs[reg] = value & unit_regs[reg].keep;
	if (!settings_ok(regs, n) || (value & ~unit_regs[reg].keep)) {
		return -1;
	}
	if (reg == R_SHIFTBUF) {
		f->shiftstat &= ~(1U << n);
	} else if (regs[reg] != u->regs[reg] && u->shifting) {
		if (timer_on(regs)) {
			return -1;
		}
		cut(f, n, now);
	}
	if (reg == R_SHIFTCTL && shifter_on(regs) != shifter_on(u->regs)) {
		f->shiftstat = (f->shiftstat & ~(1U << n)) | (uint32)shifter_on(regs) << n;
	}
	memcpy(u->regs, regs, sizeof(regs));
	return 0;
}

/* A01 */
static std_bool access_at(const NxpFlexio *f, uint64 address, uint32 size, uint32 *offset)
{
	static const uint32 single[] = {
		VERID, PARAM, CTRL, SHIFTSTAT, SHIFTERR, TIMSTAT, SHIFTSIEN, SHIFTEIEN, TIMIEN, SHIFTSDEN, SHIFTSTATE
	};
	uint32 reg, n;
	if (address < f->base || address - f->base >= MINIMUM_REGION || size != 4U) {
		return FALSE;
	}
	*offset = (uint32)(address - f->base);
	for (n = 0; n < sizeof(single) / sizeof(single[0]); n++) {
		if (*offset == single[n]) {
			return TRUE;
		}
	}
	return *offset % 4U == 0U && unit_register(*offset, &reg, &n);
}

static sint32 flexio_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	NxpFlexio *f = instance;
	uint32 offset, reg, n, value = 0;
	if (!result || !access_at(f, address, size, &offset)) {
		return -1;
	}
	settle(f, f->ops->time_now(f->target));
	report(f);
	if (unit_register(offset, &reg, &n)) {
		*result = f->units[n].regs[reg];
		return 0;
	}
	switch (offset) {
	case VERID: value = 0x01010001U; break;
	case PARAM: value = 0x02100808U; break;
	case CTRL: value = f->ctrl; break;
	case SHIFTSTAT: value = f->shiftstat; break;
	case TIMSTAT: value = f->timstat; break;
	case SHIFTSIEN: value = f->shiftsien; break;
	case SHIFTEIEN: value = f->shifteien; break;
	case TIMIEN: value = f->timien; break;
	default: break;			/* the others read as 0 */
	}
	*result = value;
	return 0;
}

static sint32 flexio_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	NxpFlexio *f = instance;
	uint64 now = f->ops->time_now(f->target);
	uint32 offset, reg, n, value = (uint32)data;
	if (!access_at(f, address, size, &offset)) {
		return -1;
	}
	settle(f, now);
	report(f);
	if (offset == CTRL) {
		if (!(value & FLEXEN) || (value & SWRST)) {
			for (n = 0; n < UNITS; n++) {
				cut(f, n, now);
			}
		}
		f->ctrl = value & ctrl_keep;
		if (value & SWRST) {
			clear(f, now);
		}
	} else if (f->ctrl & SWRST) {
		return 0;
	} else if (unit_register(offset, &reg, &n)) {
		if (unit_write(f, reg, n, value, now)) {
			return -1;
		}
	} else {
		switch (offset) {
		case SHIFTSTAT: f->shiftstat &= ~value; break;
		case TIMSTAT: f->timstat &= ~value; break;
		case SHIFTSIEN: f->shiftsien = value & flags_keep; break;
		case SHIFTEIEN: f->shifteien = value & flags_keep; break;
		case TIMIEN: f->timien = value & flags_keep; break;
		case SHIFTSDEN: case SHIFTSTATE:
			if (value) {
				return -1;
			}
			break;
		default: break;			/* VERID, PARAM, SHIFTERR: no effect */
		}
	}
	for (n = 0; n < UNITS; n++) {
		(void)next_word(f, n, now);
	}
	report(f);
	return 0;
}

/* I01 */
static sint32 flexio_tick(void *instance, uint64 cycle, AthrillDeviceTickResult *result)
{
	NxpFlexio *f = instance;
	uint64 due = 0;
	settle(f, cycle);
	report(f);
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = first_over(f, &due) < UNITS ? due - cycle : ATHRILL_DEVICE_NO_EVENT;
	if (f->irq_told) {
		if (!f->ops->irq_is_active(f->target, f->line)) {
			(void)f->ops->irq_set(f->target, f->line, TRUE);
		}
		result->next_event_interval = 1U;
	}
	return 0;
}

static sint32 flexio_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	NxpFlexio *f = calloc(1U, sizeof(*f));
	if (!f || !args->target_ops || athrill_part_region(args->node, "FlexIO", MINIMUM_REGION, &f->base)) {
		free(f);
		return -1;
	}
	f->ops = args->target_ops;
	f->target = args->target;
	f->clock_hz = athrill_part_number(args->node, "clock-frequency", 0U);
	if (!f->clock_hz) {
		fprintf(stderr, "FlexIO %s: needs clock-frequency\n", args->node->path ? args->node->path : "");
		free(f);
		return -1;
	}
	*instance = f;
	return 0;
}

static sint32 flexio_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	NxpFlexio *f = instance;
	if (args->resources->get_interrupt(args->context, NULL, 0U, &f->line)) {
		return -1;
	}
	f->resources = args->resources;
	f->context = args->context;
	return 0;
}

static sint32 flexio_reset(void *instance)
{
	NxpFlexio *f = instance;
	clear(f, f->ops->time_now(f->target));
	f->ctrl = 0U;
	report(f);
	return 0;
}

/* The pins carry words and no steady period. */
static sint32 flexio_sample(void *instance, uint32 channel, AthrillDevicePwmSample *sample)
{
	(void)instance;
	(void)channel;
	(void)sample;
	return -1;
}

static sint32 flexio_watch(void *instance, uint32 channel, AthrillDevicePwmPeriodCallback callback, void *listener)
{
	NxpFlexio *f = instance;
	if (channel >= PINS) {
		return -1;
	}
	f->pins[channel].callback = callback;
	f->pins[channel].listener = listener;
	return 0;
}

static void flexio_unit_fields(Unit *u, const AthrillStateIo *io, uint32 n, std_bool enabled)
{
	uint32 regs[UNIT_REGS];
	for (uint32 at = 0; at < UNIT_REGS; at++) {
		regs[at] = ATHRILL_STATE_U32(io, u, regs[at], UINT32_MAX);
		athrill_part_check_bits(io, regs[at], unit_regs[at].keep, "Invalid register");
	}
	if (!settings_ok(regs, n)) {
		io->refuse(io->context, "Settings that are not supported");
	}
	if (ATHRILL_STATE_BOOL(io, u, shifting)) {
		ATHRILL_STATE_U32(io, u, word, UINT32_MAX);
		uint64 begun = ATHRILL_STATE_U64(io, u, begun), rise = begun, fall = begun;
		uint32 level = ATHRILL_STATE_U32(io, u, level, LEVELS - 1U);
		if (level != LEVEL_IDLE) {
			rise = ATHRILL_STATE_U64(io, u, rise);
		}
		if (level == LEVEL_LOW) {
			fall = ATHRILL_STATE_U64(io, u, fall);
		}
		if (!enabled || !timer_on(regs)) {
			io->refuse(io->context, "Nothing can be on its way out");
		}
		if (rise > fall || fall > begun) {
			io->refuse(io->context, "The last pulse is not before the word");
		}
	}
}

/* C02 */
static void flexio_fields(void *instance, const AthrillStateIo *io)
{
	NxpFlexio *f = instance;
	uint32 ctrl = ATHRILL_STATE_U32(io, f, ctrl, UINT32_MAX);
	athrill_part_check_bits(io, ctrl, ctrl_keep, "Invalid register");
	ATHRILL_STATE_U32(io, f, shiftstat, flags_keep);
	ATHRILL_STATE_U32(io, f, timstat, flags_keep);
	ATHRILL_STATE_U32(io, f, shiftsien, flags_keep);
	ATHRILL_STATE_U32(io, f, shifteien, flags_keep);
	ATHRILL_STATE_U32(io, f, timien, flags_keep);
	for (uint32 n = 0; n < UNITS; n++) {
		flexio_unit_fields(&f->units[n], io, n, (ctrl & (FLEXEN | SWRST)) == FLEXEN);
	}
}

/* B01 */
static void flexio_loaded(void *instance)
{
	NxpFlexio *f = instance;
	for (uint32 n = 0; n < UNITS; n++) {
		if (!f->units[n].shifting) {
			f->units[n].level = LEVEL_IDLE;
		}
	}
	f->irq_told = wants_irq(f);
}

static const AthrillDevicePwmProviderOps flexio_pwm = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDevicePwmProviderOps), flexio_sample, flexio_watch, NULL, NULL, NULL
};

static const AthrillDeviceMmioOps flexio_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), flexio_read, flexio_write
};

static const AthrillDeviceStateOps flexio_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "nxp,imx-flexio", 1, NULL, flexio_fields, flexio_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_nxp_flexio_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "nxp-flexio", "1", NULL,
	flexio_create, free, &flexio_mmio, NULL, NULL, NULL,
	flexio_connect, flexio_reset, flexio_tick, &flexio_pwm, NULL, &flexio_state
};
