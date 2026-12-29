/* AM1808 eCAP, SPRUH82C 15.2.2, 15.4. SPDX-License-Identifier: MIT */
#include "am1808_pwm.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	TSCTR = 0, CTRPHS = 4, CAP1 = 8, CAP2 = 12, CAP3 = 16, CAP4 = 20,
	ECCTL1 = 0x28, ECCTL2 = 0x2a, ECEINT = 0x2c, ECFLG = 0x2e,
	ECCLR = 0x30, ECFRC = 0x32, REVID = 0x5c,
	RUN = 0x10, SYNC_ENABLE = 0x20, SYNC = 0x100, APWM = 0x200, INVERT = 0x400,
	OVERFLOW = 0x20, PERIOD = 0x40, COMPARE = 0x80
};

typedef struct {
	Am1808Pwm pwm;
	uint32 reg[0x60 / 4];
	std_bool warned, wrap;
} Ecap;

static uint32 half(const Ecap *c, unsigned offset)
{
	return am1808_extract(c->reg[offset / 4], offset, 2);
}

static void set_half(Ecap *c, unsigned offset, uint32 value)
{
	c->reg[offset / 4] = am1808_merge(c->reg[offset / 4], offset, 2, value);
}

static void interrupt(Ecap *c, unsigned flags)
{
	uint32 status = half(c, ECFLG) | flags;
	if (!(status & 1) && (status & half(c, ECEINT))) {
		set_half(c, ECFLG, status | 1);
		am1808_pwm_pulse(&c->pwm);
	} else {
		set_half(c, ECFLG, status);
	}
}

static void plan(Am1808Pwm *p)
{
	Ecap *c = (Ecap *)p;
	uint32 control = half(c, ECCTL2);
	uint32 period = c->reg[CAP1 / 4];
	uint32 compare = c->reg[CAP2 / 4];
	uint32 counter = c->reg[TSCTR / 4];
	std_bool apwm = (control & APWM) != 0;
	am1808_pwm_start(p, (control & RUN) != 0, p->clock);
	p->wave.selected[0] &= apwm;
	p->wave.inverted = (control & INVERT) != 0;
	if (!p->running) {
		return;
	}
	PwmWave *w = &p->wave;
	w->period = apwm && (c->wrap || counter <= period) ? (uint64)period + 1 : 1ULL << 32;
	w->phase = c->wrap ? 0 : ((uint64)counter + 1) % w->period;
	uint32 enabled = half(c, ECFLG) & 1 ? 0 : half(c, ECEINT);
	if (apwm) {
		am1808_pwm_edge(p, 0, 0, compare ? PWM_HIGH : PWM_LOW);
		if (compare && compare <= period) {
			am1808_pwm_edge(p, compare, 0, PWM_LOW);
		}
		if (counter > period && !c->wrap) {
			am1808_pwm_deadline(p, am1808_pwm_distance(p, 0));
		}
		if (period != c->reg[CAP3 / 4] || compare != c->reg[CAP4 / 4]) {
			am1808_pwm_deadline(p, am1808_pwm_distance(p, period));
		}
		if (enabled & PERIOD) {
			am1808_pwm_deadline(p, am1808_pwm_distance(p, period));
		}
		if ((enabled & COMPARE) && compare <= period) {
			am1808_pwm_deadline(p, am1808_pwm_distance(p, compare));
		}
	}
	if ((enabled & OVERFLOW) && w->period == (1ULL << 32)) {
		am1808_pwm_deadline(p, am1808_pwm_distance(p, 0));
	}
}

static void advance(Am1808Pwm *p, uint64 ticks)
{
	Ecap *c = (Ecap *)p;
	uint32 period = c->reg[CAP1 / 4];
	uint32 compare = c->reg[CAP2 / 4];
	uint64 start = p->wave.phase + p->ticks;
	uint64 length = p->wave.period;
	uint64 phase = start % length;
	uint32 flags = 0;
	if (half(c, ECCTL2) & APWM) {
		if ((period + length - phase) % length < ticks) {
			flags |= PERIOD;
		}
		if (compare <= period && (compare + length - phase) % length < ticks) {
			flags |= COMPARE;
		}
	}
	if (length == (1ULL << 32) && (length - phase) % length < ticks) {
		flags |= OVERFLOW;
	}
	c->reg[TSCTR / 4] = (start + ticks - 1) % length;
	c->wrap = FALSE;
	if (flags) {
		interrupt(c, flags);
	}
}

static unsigned transfer(Am1808Pwm *p)
{
	Ecap *c = (Ecap *)p;
	if (!(half(c, ECCTL2) & APWM) || c->reg[TSCTR / 4] != c->reg[CAP1 / 4]) {
		return 0;
	}
	/* 15.2.2.7. The match loads CAP1/2, with the final tick of the
	 * old period still on the pin. Zero follows on the next clock. */
	c->wrap = TRUE;
	unsigned changed = c->reg[CAP1 / 4] != c->reg[CAP3 / 4] ||
		c->reg[CAP2 / 4] != c->reg[CAP4 / 4];
	c->reg[CAP1 / 4] = c->reg[CAP3 / 4];
	c->reg[CAP2 / 4] = c->reg[CAP4 / 4];
	return changed;
}

static const PwmFunctions functions = { plan, advance, transfer };

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Ecap *c = calloc(1, sizeof(*c));
	if (!c || am1808_pwm_init(&c->pwm, args, 1, &functions) != 0) {
		free(c);
		return -1;
	}
	*instance = c;
	return 0;
}

static sint32 reset(void *instance)
{
	Ecap *c = instance;
	memset(c->reg, 0, sizeof(c->reg));
	c->wrap = FALSE;
	c->reg[REVID / 4] = 0x44d22100;
	am1808_pwm_reset(&c->pwm);
	return 0;
}

static sint32 read_register(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Ecap *c = instance;
	Am1808Pwm *p = &c->pwm;
	if (!value || !am1808_access(&p->device, address, size, 0x1000)) {
		return -1;
	}
	am1808_pwm_update(p, am1808_pwm_now(p));
	uint32 offset = address - p->device.base;
	*value = offset < sizeof(c->reg) ? am1808_extract(c->reg[offset / 4], address, size) : 0;
	return 0;
}

static void write_control(Ecap *c, uint32 offset, uint32 value)
{
	switch (offset) {
	case ECCTL1:
		set_half(c, offset, value & 0xc1ff);
		break;
	case ECCTL2:
		set_half(c, offset, value & 0x6f7);
		if ((value & (SYNC | SYNC_ENABLE)) == (SYNC | SYNC_ENABLE)) {
			c->reg[TSCTR / 4] = c->reg[CTRPHS / 4];
			c->wrap = FALSE;
		}
		break;
	case ECEINT:
		set_half(c, offset, value & 0xfe);
		interrupt(c, 0);
		break;
	case ECCLR:
		set_half(c, ECFLG, half(c, ECFLG) & ~value);
		break;
	case ECFRC:
		interrupt(c, value & 0xfe);
		break;
	}
}

static sint32 write_register(void *instance, uint64 address, uint32 size, uint64 value)
{
	Ecap *c = instance;
	Am1808Pwm *p = &c->pwm;
	if (!am1808_access(&p->device, address, size, 0x1000)) {
		return -1;
	}
	uint32 offset = (address - p->device.base) & ~3U;
	if (offset > ECFLG + 2) {
		return 0;
	}
	uint64 now = am1808_pwm_now(p);
	am1808_pwm_update(p, now);
	uint32 old = c->reg[offset / 4];
	uint32 word = am1808_merge(old, address, size, value);
	uint32 mask = am1808_merge(0, address, size, UINT32_MAX);
	uint32 previous = half(c, ECCTL2);
	unsigned changed = 0;
	if (offset <= CAP4) {
		c->reg[offset / 4] = word;
		if (offset == TSCTR) {
			c->wrap = FALSE;
		}
		if (offset == CAP1 || offset == CAP2) {
			if (previous & APWM) {
				c->reg[offset / 4 + 2] = word;
				changed = old != word;
			}
		}
	} else if (offset >= ECCTL1) {
		if (mask & 0xffff) {
			write_control(c, offset, word & 0xffff);
		}
		if (mask >> 16) {
			write_control(c, offset + 2, word >> 16);
		}
	}
	uint32 control = half(c, ECCTL2);
	if (!(control & APWM) && !c->warned && ((control & RUN) || (half(c, ECCTL1) & 0x100))) {
		fprintf(stderr, "%s: eCAP capture events are not modeled\n", p->device.node->path);
		c->warned = TRUE;
	}
	if (control & APWM) {
		if (!(previous & APWM)) {
			c->reg[CAP3 / 4] = c->reg[CAP1 / 4];
			c->reg[CAP4 / 4] = c->reg[CAP2 / 4];
		}
		if (offset == TSCTR || (offset == ECCTL1 && (word >> 16 & SYNC)) ||
		    !(previous & APWM) || (offset == CAP2 && c->reg[TSCTR / 4] == 0)) {
			p->level[0] = c->reg[TSCTR / 4] < c->reg[CAP2 / 4];
		}
		if ((previous ^ control) & (APWM | INVERT)) {
			changed = PWM_A;
		}
	} else {
		c->wrap = FALSE;
	}
	am1808_pwm_commit(p, now, changed);
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), read_register, write_register
};

static void fields(void *instance, const AthrillStateIo *io)
{
	Ecap *c = instance;
	am1808_pwm_state(&c->pwm, io);
	for (unsigned i = 0; i < sizeof(c->reg) / sizeof(c->reg[0]); i++) {
		ATHRILL_STATE_U32(io, c, reg[i], UINT32_MAX);
	}
	ATHRILL_STATE_BOOL(io, c, warned);
	ATHRILL_STATE_BOOL(io, c, wrap);
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "ti,am1808-ecap", 1, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_am1808_ecap_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "am1808-ecap", .model_version = "1",
	.create = create, .destroy = am1808_pwm_destroy, .mmio = &mmio,
	.connect = am1808_pwm_connect, .reset = reset, .tick = am1808_pwm_tick,
	.pwm = &am1808_pwm_ops, .state = &state
};
