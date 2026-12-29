/* AM1808 eHRPWM, SPRUH82C 16.2.3-16.2.5, 16.4. SPDX-License-Identifier: MIT */
#include "am1808_pwm.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	TBCTL = 0, TBSTS = 2, TBPHS = 6, TBCNT = 8, TBPRD = 10,
	CMPCTL = 14, CMPA = 18, CMPB = 20, AQCTLA = 22, AQCTLB = 24,
	AQSFRC = 26, AQCSFRC = 28, DBCTL = 30, TZSEL = 0x24, TZEINT = 0x2a,
	TZFRC = 0x30, ETSEL = 0x32, ETPS = 0x34, ETFLG = 0x36, ETCLR = 0x38,
	ETFRC = 0x3a, PCCTL = 0x3c, HRCNFG = 0x1040,
	UP = 0, DOWN = 1, UP_DOWN = 2, STOP = 3,
	ZERO = 0, TOP = 1, A_UP = 2, A_DOWN = 3, B_UP = 4, B_DOWN = 5
};

typedef struct {
	Am1808Pwm pwm;
	AthrillDeviceIrqLine trip_irq;
	uint16 reg[0x40 / 2], high_resolution;
	uint16 period, compare[2], force;
	unsigned warned, one_shot[2];
	std_bool down, sync, first, force_pending, started;
} Ehrpwm;

static unsigned mode(const Ehrpwm *e)
{
	return e->reg[TBCTL / 2] & 3;
}

static unsigned divisor(const Ehrpwm *e)
{
	unsigned control = e->reg[TBCTL / 2];
	unsigned fast = (control >> 7) & 7;
	return (fast ? 2 * fast : 1) << ((control >> 10) & 7);
}

static unsigned action(const Ehrpwm *e, unsigned channel, unsigned event)
{
	return (e->reg[AQCTLA / 2 + channel] >> (event * 2)) & 3;
}

static unsigned forced(const Ehrpwm *e, unsigned channel)
{
	unsigned value = (e->force >> (channel * 2)) & 3;
	return value == PWM_TOGGLE ? PWM_KEEP : value;
}

static unsigned compare_phase(const Ehrpwm *e, unsigned channel, std_bool down)
{
	unsigned value = e->compare[channel];
	if (value > e->period) {
		value = e->period;
	}
	if (mode(e) == DOWN) {
		return e->period - value;
	}
	return down && value ? 2 * e->period - value : value;
}

static unsigned zero_phase(const Ehrpwm *e)
{
	return mode(e) == DOWN ? e->period : 0;
}

static unsigned top_phase(const Ehrpwm *e)
{
	return mode(e) == DOWN ? 0 : e->period;
}

static void add_action(Ehrpwm *e, unsigned channel, unsigned phase, unsigned event)
{
	am1808_pwm_edge(&e->pwm, phase, channel, action(e, channel, event));
}

/* 16.2.5.3. Add lower priorities first. At the turning points the
 * outgoing direction wins, including coincident A and B matches. */
static void qualifiers(Ehrpwm *e, unsigned channel)
{
	unsigned period = e->period;
	unsigned direction = mode(e);
	if (forced(e, channel)) {
		return;
	}
	if (direction == UP_DOWN) {
		for (unsigned i = 0; i < 2; i++) {
			if (!e->compare[i]) {
				add_action(e, channel, 0, A_DOWN + 2 * i);
			}
			if (e->compare[i] >= period) {
				add_action(e, channel, period, A_UP + 2 * i);
			}
		}
	}
	add_action(e, channel, direction == DOWN ? 0 : zero_phase(e),
		direction == DOWN ? TOP : ZERO);
	if (direction == UP_DOWN) {
		add_action(e, channel, period, TOP);
	}
	for (unsigned i = 0; i < 2; i++) {
		if (direction != DOWN && e->compare[i] <= period &&
		    (direction != UP_DOWN || e->compare[i] < period)) {
			add_action(e, channel, compare_phase(e, i, FALSE), A_UP + 2 * i);
		}
		if (direction != UP && (direction != UP_DOWN || e->compare[i])) {
			add_action(e, channel, compare_phase(e, i, TRUE), A_DOWN + 2 * i);
		}
	}
	if (direction != UP_DOWN) {
		add_action(e, channel, period, direction == DOWN ? ZERO : TOP);
	}
}

static void load_deadline(Ehrpwm *e, unsigned load)
{
	Am1808Pwm *p = &e->pwm;
	if (load == 0 || load == 2) {
		am1808_pwm_deadline(p, am1808_pwm_distance(p, zero_phase(e)));
	}
	if (load == 1 || load == 2) {
		am1808_pwm_deadline(p, am1808_pwm_distance(p, top_phase(e)));
	}
}

static int interrupt_phase(const Ehrpwm *e)
{
	unsigned event = e->reg[ETSEL / 2] & 7;
	if (event == 1) {
		return zero_phase(e);
	}
	if (event == 2) {
		return top_phase(e);
	}
	if (event < 4) {
		return -1;
	}
	unsigned channel = (event - 4) / 2;
	std_bool down = event & 1;
	if ((down && mode(e) == UP) || (!down && mode(e) == DOWN) ||
	    (mode(e) == UP && e->compare[channel] > e->period)) {
		return -1;
	}
	return compare_phase(e, channel, down);
}

static void plan(Am1808Pwm *p)
{
	Ehrpwm *e = (Ehrpwm *)p;
	unsigned direction = mode(e);
	std_bool run = p->gate && direction != STOP;
	if (run && !e->started && !e->reg[TBCNT / 2]) {
		e->first = TRUE;
	}
	am1808_pwm_start(p, run, p->clock * divisor(e));
	if (!run) {
		return;
	}
	PwmWave *w = &p->wave;
	unsigned count = e->reg[TBCNT / 2];
	w->period = direction == UP_DOWN && e->period ? 2 * e->period : e->period + 1;
	if (count > e->period) {
		w->period = 65536;
		w->phase = direction == DOWN ? 65535 - count : count;
		am1808_pwm_deadline(p, direction == DOWN ? count : 65535 - count);
	} else if (direction == DOWN) {
		w->phase = e->period - count;
	} else if (direction == UP_DOWN && e->down && count) {
		w->phase = w->period - count;
	} else {
		w->phase = count;
	}
	if (e->first && direction == DOWN) {
		w->phase = 0;
	} else if (!e->first) {
		w->phase = (w->phase + 1) % w->period;
	}
	if (e->sync || e->force_pending || e->one_shot[0] || e->one_shot[1]) {
		am1808_pwm_deadline(p, 0);
	}
	if (!(e->reg[TBCTL / 2] & 8) && e->period != e->reg[TBPRD / 2]) {
		load_deadline(e, 0);
	}
	unsigned compare = e->reg[CMPCTL / 2];
	for (unsigned i = 0; i < 2; i++) {
		qualifiers(e, i);
		if ((compare & (0x100 << i)) && !(compare & (0x10 << (2 * i)))) {
			load_deadline(e, (compare >> (2 * i)) & 3);
		}
	}
	if (!e->force_pending && e->force != e->reg[AQCSFRC / 2]) {
		load_deadline(e, e->reg[AQSFRC / 2] >> 6);
	}
	unsigned prescale = e->reg[ETPS / 2] & 3;
	int phase = interrupt_phase(e);
	if (phase >= 0 && prescale && (e->reg[ETSEL / 2] & 8) && !e->reg[ETFLG / 2]) {
		unsigned count = e->reg[ETPS / 2] >> 2;
		unsigned remaining = count < prescale ? prescale - count : 0;
		am1808_pwm_deadline(p, am1808_pwm_distance(p, phase) +
			(remaining ? remaining - 1 : 0) * w->period);
	}
}

static void interrupt(Ehrpwm *e)
{
	unsigned prescale = e->reg[ETPS / 2] & 3;
	if (prescale && (e->reg[ETPS / 2] >> 2) >= prescale &&
	    (e->reg[ETSEL / 2] & 8) && !e->reg[ETFLG / 2]) {
		e->reg[ETPS / 2] = prescale;
		e->reg[ETFLG / 2] = 1;
		am1808_pwm_pulse(&e->pwm);
	}
}

static void advance(Am1808Pwm *p, uint64 ticks)
{
	Ehrpwm *e = (Ehrpwm *)p;
	uint64 length = p->wave.period;
	uint64 start = (p->wave.phase + p->ticks) % length;
	uint64 phase = (start + ticks - 1) % length;
	unsigned direction = mode(e);
	e->first = FALSE;
	e->started = TRUE;
	e->down = direction == DOWN || (direction == UP_DOWN && phase >= e->period && phase);
	unsigned counter = phase;
	if (direction == DOWN) {
		counter = length - 1 - phase;
	} else if (e->down) {
		counter = length - phase;
	}
	e->reg[TBCNT / 2] = counter;
	if (length == 65536 && (direction == DOWN ? start == 0 || ticks > length - start :
	    65535 - start < ticks)) {
		e->reg[TBSTS / 2] |= 4;
	}
	e->reg[TBSTS / 2] = (e->reg[TBSTS / 2] & ~1U) | !e->down;
	int event = interrupt_phase(e);
	unsigned prescale = e->reg[ETPS / 2] & 3;
	if (event >= 0 && prescale) {
		uint64 distance = (event + length - start) % length;
		if (distance < ticks) {
			uint64 count = (e->reg[ETPS / 2] >> 2) + 1 + (ticks - distance - 1) / length;
			e->reg[ETPS / 2] = prescale | ((count < prescale ? count : prescale) << 2);
			interrupt(e);
		}
	}
}

static std_bool load_at(unsigned load, std_bool zero, std_bool top)
{
	return (zero && (load == 0 || load == 2)) || (top && (load == 1 || load == 2));
}

static unsigned transfer(Am1808Pwm *p)
{
	Ehrpwm *e = (Ehrpwm *)p;
	unsigned changed = 0;
	unsigned count = e->reg[TBCNT / 2];
	std_bool zero = count == 0;
	std_bool top = count == e->period;
	if (e->sync) {
		e->sync = FALSE;
		e->reg[TBCNT / 2] = e->reg[TBPHS / 2];
		e->down = mode(e) == DOWN || (mode(e) == UP_DOWN && !(e->reg[TBCTL / 2] & 0x2000));
		e->reg[TBSTS / 2] = (e->reg[TBSTS / 2] & ~1U) | !e->down;
		memcpy(p->level, p->before, sizeof(p->level));
		return PWM_BOTH;
	}
	if (zero && !(e->reg[TBCTL / 2] & 8) && e->period != e->reg[TBPRD / 2]) {
		e->period = e->reg[TBPRD / 2];
		if (mode(e) == DOWN && top) {
			count = e->period;
			e->reg[TBCNT / 2] = count;
		}
		changed = PWM_BOTH;
	}
	unsigned control = e->reg[CMPCTL / 2];
	for (unsigned i = 0; i < 2; i++) {
		if (!(control & (0x10 << (2 * i))) && load_at((control >> (2 * i)) & 3, zero, top)) {
			e->reg[CMPCTL / 2] &= ~(0x100 << i);
			if (e->compare[i] != e->reg[CMPA / 2 + i]) {
				e->compare[i] = e->reg[CMPA / 2 + i];
				changed |= 1U << i;
			}
		}
	}
	if (e->force_pending) {
		e->force = e->reg[AQCSFRC / 2];
		changed |= PWM_BOTH;
		e->force_pending = FALSE;
	}
	if (load_at(e->reg[AQSFRC / 2] >> 6, zero, top)) {
		e->force_pending = e->force != e->reg[AQCSFRC / 2];
	}
	if (changed) {
		/* Resolve a match at the transfer edge with the newly active values. */
		PwmWave old = p->wave;
		p->wave = (PwmWave){ .period = mode(e) == UP_DOWN && e->period ?
			2 * e->period : e->period + 1 };
		p->wave.phase = mode(e) == DOWN ? e->period - count : count;
		for (unsigned i = 0; i < 2; i++) {
			qualifiers(e, i);
			p->level[i] = p->before[i];
			if (p->wave.count && !p->wave.edges[0].phase) {
				p->level[i] = am1808_pwm_action(p->level[i], p->wave.edges[0].action[i]);
			}
		}
		p->wave = old;
	}
	for (unsigned i = 0; i < 2; i++) {
		if (e->one_shot[i]) {
			p->level[i] = am1808_pwm_action(p->before[i], e->one_shot[i]);
			e->one_shot[i] = 0;
			changed |= 1U << i;
		}
		if (forced(e, i)) {
			p->level[i] = forced(e, i) == PWM_HIGH;
		}
	}
	return changed;
}

static const PwmFunctions functions = { plan, advance, transfer };

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Ehrpwm *e = calloc(1, sizeof(*e));
	if (!e || am1808_pwm_init(&e->pwm, args, 2, &functions) != 0) {
		free(e);
		return -1;
	}
	*instance = e;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Ehrpwm *e = instance;
	if (am1808_pwm_connect(instance, args) != 0) {
		return -1;
	}
	return args->resources->get_interrupt(args->context, NULL, 1, &e->trip_irq);
}

static sint32 reset(void *instance)
{
	Ehrpwm *e = instance;
	memset(e->reg, 0, sizeof(e->reg));
	e->reg[TBCTL / 2] = 0x83;
	e->reg[TBSTS / 2] = 1;
	e->high_resolution = e->period = e->force = 0;
	e->compare[0] = e->compare[1] = 0;
	e->one_shot[0] = e->one_shot[1] = 0;
	e->first = e->sync = e->down = e->force_pending = e->started = FALSE;
	am1808_pwm_reset(&e->pwm);
	e->pwm.device.target_ops->irq_set(e->pwm.device.target, e->trip_irq, FALSE);
	return 0;
}

static uint16 read_half(const Ehrpwm *e, unsigned offset)
{
	if (offset == HRCNFG) {
		return e->high_resolution;
	}
	if (offset >= sizeof(e->reg)) {
		return 0;
	}
	if (offset == TBPRD && (e->reg[TBCTL / 2] & 8)) {
		return e->period;
	}
	if ((offset == CMPA || offset == CMPB) && (e->reg[CMPCTL / 2] & (offset == CMPA ? 16 : 64))) {
		return e->compare[(offset - CMPA) / 2];
	}
	return e->reg[offset / 2];
}

static sint32 read_register(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Ehrpwm *e = instance;
	Am1808Pwm *p = &e->pwm;
	if (!value || !am1808_access(&p->device, address, size, 0x2000)) {
		return -1;
	}
	am1808_pwm_update(p, am1808_pwm_now(p));
	unsigned offset = (address - p->device.base) & ~3U;
	uint32 word = read_half(e, offset) | ((uint32)read_half(e, offset + 2) << 16);
	*value = am1808_extract(word, address, size);
	return 0;
}

static void warn_once(Ehrpwm *e, unsigned bit, const char *feature)
{
	if (!(e->warned & bit)) {
		fprintf(stderr, "%s: eHRPWM %s is stored only\n", e->pwm.device.node->path, feature);
		e->warned |= bit;
	}
}

static unsigned write_half(Ehrpwm *e, unsigned offset, uint16 value)
{
	uint16 *r = e->reg;
	unsigned changed = 0;
	if (offset == HRCNFG) {
		e->high_resolution = value;
		if (value & 3) {
			warn_once(e, 1, "high resolution");
		}
		return 0;
	}
	if (offset >= sizeof(e->reg)) {
		return 0;
	}
	switch (offset) {
	case TBCTL:
		if ((value & 0x74) == 0x44) {
			e->sync = TRUE;
		}
		if ((r[0] ^ value) & 0x1f83) {
			changed = PWM_BOTH;
		}
		r[0] = value & ~0x40;
		break;
	case TBSTS:
		r[offset / 2] &= ~(value & 6);
		break;
	case TBCNT:
		r[offset / 2] = value;
		e->started = e->pwm.running;
		e->first = FALSE;
		changed = PWM_BOTH;
		break;
	case TBPRD:
		if (r[0] & 8) {
			changed = e->period != value ? PWM_BOTH : 0;
			e->period = value;
		} else {
			r[offset / 2] = value;
		}
		break;
	case CMPCTL:
		r[offset / 2] = (r[offset / 2] & 0x300) | (value & 0x5f);
		break;
	case CMPA:
	case CMPB: {
		unsigned i = (offset - CMPA) / 2;
		if (r[CMPCTL / 2] & (0x10 << (2 * i))) {
			changed = e->compare[i] != value ? 1U << i : 0;
			e->compare[i] = value;
		} else {
			r[offset / 2] = value;
			r[CMPCTL / 2] |= 0x100 << i;
		}
		break;
	}
	case AQCTLA:
	case AQCTLB:
		changed = r[offset / 2] != value ? 1U << ((offset - AQCTLA) / 2) : 0;
		r[offset / 2] = value & 0xfff;
		break;
	case AQSFRC:
		r[offset / 2] = value & 0xdb;
		for (unsigned i = 0; i < 2; i++) {
			if (value & (4 << (i * 3))) {
				e->one_shot[i] = (value >> (i * 3)) & 3;
			}
		}
		break;
	case AQCSFRC:
		r[offset / 2] = value & 15;
		if ((r[AQSFRC / 2] >> 6) == 3) {
			e->force_pending = e->force != r[offset / 2];
		}
		break;
	case ETSEL:
		r[offset / 2] = value & 15;
		interrupt(e);
		break;
	case ETPS:
		r[offset / 2] = (r[offset / 2] & 12) | (value & 3);
		interrupt(e);
		break;
	case ETCLR:
		r[ETFLG / 2] &= ~(value & 1);
		interrupt(e);
		break;
	case ETFRC:
		if ((value & 1) && (r[ETPS / 2] & 3)) {
			r[ETFLG / 2] = 1;
			if (r[ETSEL / 2] & 8) {
				am1808_pwm_pulse(&e->pwm);
			}
		}
		break;
	case ETFLG:
		break;
	default:
		r[offset / 2] = value;
		if (offset == DBCTL && (value & 3)) {
			warn_once(e, 2, "dead band");
		} else if (offset == PCCTL && (value & 1)) {
			warn_once(e, 4, "chopper");
		} else if ((offset == TZSEL || offset == TZEINT || offset == TZFRC) && value) {
			warn_once(e, 8, "trip zone");
		}
		break;
	}
	return changed;
}

static sint32 write_register(void *instance, uint64 address, uint32 size, uint64 value)
{
	Ehrpwm *e = instance;
	Am1808Pwm *p = &e->pwm;
	if (!am1808_access(&p->device, address, size, 0x2000)) {
		return -1;
	}
	uint64 now = am1808_pwm_now(p);
	am1808_pwm_update(p, now);
	unsigned offset = (address - p->device.base) & ~3U;
	uint32 word = read_half(e, offset) | ((uint32)read_half(e, offset + 2) << 16);
	word = am1808_merge(word, address, size, value);
	uint32 mask = am1808_merge(0, address, size, UINT32_MAX);
	unsigned changed = 0;
	if (mask & 0xffff) {
		changed |= write_half(e, offset, word);
	}
	if (mask >> 16) {
		changed |= write_half(e, offset + 2, word >> 16);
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
	Ehrpwm *e = instance;
	am1808_pwm_state(&e->pwm, io);
	for (unsigned i = 0; i < sizeof(e->reg) / sizeof(e->reg[0]); i++) {
		ATHRILL_STATE_U16(io, e, reg[i], UINT16_MAX);
	}
	ATHRILL_STATE_U16(io, e, high_resolution, UINT16_MAX);
	ATHRILL_STATE_U16(io, e, period, UINT16_MAX);
	ATHRILL_STATE_U16(io, e, force, UINT16_MAX);
	ATHRILL_STATE_U32(io, e, warned, UINT32_MAX);
	for (unsigned i = 0; i < 2; i++) {
		ATHRILL_STATE_U16(io, e, compare[i], UINT16_MAX);
		ATHRILL_STATE_U32(io, e, one_shot[i], PWM_TOGGLE);
	}
	ATHRILL_STATE_BOOL(io, e, down);
	ATHRILL_STATE_BOOL(io, e, sync);
	ATHRILL_STATE_BOOL(io, e, first);
	ATHRILL_STATE_BOOL(io, e, force_pending);
	ATHRILL_STATE_BOOL(io, e, started);
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "ti,am1808-ehrpwm", 1, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_am1808_ehrpwm_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "am1808-ehrpwm", .model_version = "1",
	.create = create, .destroy = am1808_pwm_destroy, .mmio = &mmio,
	.connect = connect, .reset = reset, .tick = am1808_pwm_tick,
	.pwm = &am1808_pwm_ops, .state = &state
};
