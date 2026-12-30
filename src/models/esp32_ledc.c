/* LED PWM controller. See docs/design/state/esp32-ledc.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_clock_rate.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	TIMERS = 4, CHANNELS = 8, TIMER = 0xa0, RAW = 0xc0, STATUS = 0xc4,
	ENABLE = 0xc8, CLEAR = 0xcc, CONF = 0xd0, DATE = 0xfc,
	ON = 4, IDLE = 8, UPDATE = 16, COUNT_EN = 0x8000, COUNT_RESET = 0x10000,
	PAUSE = 0x400000, RESET = 0x800000, TIMER_UPDATE = 0x2000000,
	DUTY_MASK = 0x7ffff, POINT_MASK = 0x3fff, DIV_MASK = 0x3ffff
};

typedef struct {
	uint32 channels, mask, interrupts, date;
} Chip;

static const Chip chips[] = {
	{6, 0xffef, 0xffff, 0x19061700},
	{8, 0x2ffef, 0xfffff, 0x19040200}
};

typedef struct {
	void (*callback)(void *, uint32, uint64, const AthrillDevicePwmSample *);
	void *context;
} Listener;

typedef struct {
	const Chip *chip;
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base, size;
	AthrillClockRate rate;
	uint32 src[4];
	std_bool has_irq;
	AthrillDeviceIrqLine line;
	AthrillDeviceGpioLine lines[CHANNELS];
	Listener listeners[CHANNELS];
	std_bool restored;

	uint32 conf0[CHANNELS], hpoint[CHANNELS], duty[CHANNELS], conf1[CHANNELS];
	uint32 tconf[TIMERS], raw, ena, conf, date;
	uint32 res[TIMERS], div[TIMERS];
	std_bool tnew[TIMERS];
	uint64 start[TIMERS], rest[TIMERS];
	uint32 cursor[TIMERS], stood[TIMERS];
	std_bool new[CHANNELS];
	uint32 sel[CHANNELS];
	std_bool on[CHANNELS];
	uint32 h[CHANNELS], now[CHANNELS];
	std_bool fade[CHANNELS];
	uint32 cycles[CHANNELS], steps[CHANNELS], turn[CHANNELS], count[CHANNELS];
	std_bool high[CHANNELS], level[CHANNELS], irq, told;
} Esp32Ledc;

static uint64 hz(const Esp32Ledc *p)
{
	return 256ULL * p->src[p->conf & 3U];
}

static std_bool runs(const Esp32Ledc *p, uint32 t)
{
	return hz(p) && !(p->tconf[t] & (PAUSE | RESET)) &&
		p->res[t] && p->res[t] <= 14 && p->div[t] >= 256;
}

static uint32 period(const Esp32Ledc *p, uint32 t)
{
	return 1U << p->res[t];
}

/* Work in parts of a target clock. Only the conversion of one count
 * needs the clock rate, even when skipping a long run of periods. */
__extension__ typedef unsigned __int128 Parts;

static Parts stride(const Esp32Ledc *p, uint32 t)
{
	uint64_t rest = 0;
	uint64 frequency = hz(p);
	uint64 clocks = athrill_clocks_of_counts_rest(p->rate, p->div[t], frequency, &rest);

	return (Parts)clocks * frequency + rest;
}

static uint64 when(const Esp32Ledc *p, uint32 t, uint32 c)
{
	uint64 frequency = hz(p);
	Parts parts = stride(p, t) * c + p->rest[t];

	return p->start[t] + (uint64)((parts + frequency - 1) / frequency);
}

static Parts elapsed(const Esp32Ledc *p, uint32 t, uint64 m)
{
	Parts parts = (Parts)(m - p->start[t]) * hz(p);

	return parts < p->rest[t] ? 0 : parts - p->rest[t];
}

static uint32 counter(const Esp32Ledc *p, uint32 t, uint64 m)
{
	if (!runs(p, t)) {
		return p->stood[t];
	}
	return (uint32)(elapsed(p, t, m) / stride(p, t) % period(p, t));
}

static uint32 width(const Esp32Ledc *p, uint32 n)
{
	return (p->now[n] >> 4) + (p->turn[n] < (p->now[n] & 15));
}

static std_bool tells(const Esp32Ledc *p, uint32 t)
{
	return !runs(p, t) || stride(p, t) * period(p, t) >= 100U * hz(p);
}

static std_bool output(const Esp32Ledc *p, uint32 n)
{
	return p->on[n] ? p->high[n] : (p->conf0[n] & IDLE) != 0;
}

static sint32 sample(void *instance, uint32 n, AthrillDevicePwmSample *s)
{
	const Esp32Ledc *p = instance;

	if (n >= p->chip->channels || !s) {
		return -1;
	}
	*s = (AthrillDevicePwmSample){0};
	uint32 t = p->sel[n];

	if (p->on[n] && runs(p, t)) {
		uint32 length = period(p, t);
		uint32 available = p->h[n] < length ? length - p->h[n] : 0;
		uint32 high = width(p, n);

		if (high > available) {
			high = available;
		}
		s->period_clocks = (uint64)(stride(p, t) * length / hz(p));
		s->high_clocks = (uint64)(stride(p, t) * high / hz(p));
		s->enabled = s->period_clocks != 0;
	}
	return 0;
}

static sint32 watch_changes(void *instance, uint32 n, AthrillDevicePwmChangeCallback callback, void *context)
{
	Esp32Ledc *p = instance;

	if (n >= p->chip->channels) {
		return -1;
	}
	p->listeners[n] = (Listener){callback, context};
	return 0;
}

static const AthrillDevicePwmProviderOps pwm = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(pwm), .sample = sample, .watch_changes = watch_changes
};

/* Keep the order of changes within one event, including a transfer
 * followed by the comparison at zero. Callouts see the finished state. */
typedef struct {
	uint8 edges[4 * CHANNELS];
	uint32 used, changed;
	std_bool warn;
} Notice;

static void show(Esp32Ledc *p, uint32 n, Notice *notice)
{
	std_bool visible = tells(p, p->sel[n]);
	std_bool value = visible && output(p, n);

	if (!visible && !p->told) {
		p->told = TRUE;
		notice->warn = TRUE;
	}
	if (value != p->level[n]) {
		p->level[n] = value;
		notice->edges[notice->used++] = (uint8)(2 * n + value);
	}
}

static void finish(Esp32Ledc *p, Notice *notice, uint64 time, std_bool write)
{
	std_bool irq = (p->ena & p->raw) != 0;
	std_bool changed = irq != p->irq;
	AthrillDevicePwmSample samples[CHANNELS];

	p->irq = irq;
	for (uint32 n = 0; n < p->chip->channels; n++) {
		if (notice->changed & (1U << n)) {
			sample(p, n, &samples[n]);
		}
	}
	if (notice->warn) {
		fprintf(stderr, "WARNING: %s: LEDC periods below 100 clocks have no GPIO edges\n", p->node->path);
	}
	for (uint32 i = 0; i < notice->used; i++) {
		uint32 edge = notice->edges[i];

		p->resources->publish_gpio_outputs(p->context, &p->lines[edge / 2], 1, edge & 1);
	}
	if (changed && p->has_irq && p->irq == irq) {
		p->ops->irq_set(p->target, p->line, irq);
		if (write) {
			p->ops->end_batch(p->target);
		}
	}
	for (uint32 n = 0; n < p->chip->channels; n++) {
		Listener listener = p->listeners[n];

		if ((notice->changed & (1U << n)) && listener.callback) {
			listener.callback(listener.context, n, time, &samples[n]);
		}
	}
}

static void end_fade(Esp32Ledc *p, uint32 n)
{
	p->fade[n] = FALSE;
	p->cycles[n] = 0;
	p->steps[n] = 0;
	p->conf1[n] &= 0x7fffffffU;
	p->raw |= 1U << (4 + n);
}

static uint32 cycles(const Esp32Ledc *p, uint32 n)
{
	uint32 value = (p->conf1[n] >> 10) & 1023;

	return value ? value : 1;
}

static void latch_channel(Esp32Ledc *p, uint32 n, Notice *notice)
{
	uint32 steps = (p->conf1[n] >> 20) & 1023;
	std_bool start = p->conf1[n] >> 31;

	p->new[n] = FALSE;
	p->sel[n] = p->conf0[n] & 3;
	p->on[n] = (p->conf0[n] & ON) != 0;
	p->h[n] = p->hpoint[n];
	p->now[n] = p->duty[n];
	p->fade[n] = start && steps;
	p->cycles[n] = p->fade[n] ? cycles(p, n) : 0;
	p->steps[n] = p->fade[n] ? steps : 0;
	if (start && !steps) {
		end_fade(p, n);
	}
	notice->changed |= 1U << n;
	show(p, n, notice);
}

static void compare(Esp32Ledc *p, uint32 t, uint32 c, Notice *notice)
{
	for (uint32 n = 0; n < p->chip->channels; n++) {
		if (p->sel[n] != t || !p->on[n]) {
			continue;
		}
		uint32 length = width(p, n);

		if (c == p->h[n] && length) {
			p->high[n] = TRUE;
			show(p, n, notice);
		} else if (c == p->h[n] + length) {
			p->high[n] = FALSE;
			show(p, n, notice);
		}
	}
}

static void latch_timer(Esp32Ledc *p, uint32 t)
{
	p->tnew[t] = FALSE;
	p->res[t] = p->tconf[t] & 15;
	p->div[t] = (p->tconf[t] >> 4) & DIV_MASK;
}

/* A new clock starts the current count again. The virtual zero can
 * precede clock zero, so the subtraction is in unsigned clocks. */
static void restart(Esp32Ledc *p, uint32 t, uint32 c, uint64 m)
{
	p->rest[t] = 0;
	p->start[t] = 0;
	p->cursor[t] = 0;
	p->stood[t] = 0;
	if (p->tconf[t] & RESET) {
		c = 0;
	}
	if (!runs(p, t)) {
		p->stood[t] = c;
		return;
	}
	if (c >= period(p, t)) {
		c = 0;
	}
	Parts parts = stride(p, t) * c;
	uint64 frequency = hz(p);

	p->start[t] = m - (uint64)((parts + frequency - 1) / frequency);
	p->rest[t] = (uint64)((frequency - parts % frequency) % frequency);
	p->cursor[t] = c;
}

static void update_timer(Esp32Ledc *p, uint32 t, Notice *notice)
{
	for (uint32 n = 0; n < p->chip->channels; n++) {
		if (p->sel[n] == t) {
			notice->changed |= 1U << n;
			show(p, n, notice);
		}
	}
}

static void change_clock(Esp32Ledc *p, uint32 t, uint32 c, uint64 m, Notice *notice)
{
	if (!runs(p, t)) {
		for (uint32 n = 0; n < p->chip->channels; n++) {
			if (p->new[n] && (p->conf0[n] & 3) == t) {
				latch_channel(p, n, notice);
			}
		}
		if (p->tnew[t]) {
			latch_timer(p, t);
		}
	}
	restart(p, t, c, m);
	update_timer(p, t, notice);
	if (runs(p, t)) {
		compare(p, t, p->cursor[t], notice);
	}
}

static void step_fade(Esp32Ledc *p, uint32 n)
{
	if (!p->fade[n] || !p->cycles[n] || --p->cycles[n]) {
		return;
	}
	uint32 delta = (p->conf1[n] & 1023) << 4;

	if (p->conf1[n] & 0x40000000U) {
		p->now[n] += delta;
	} else {
		p->now[n] -= delta;
	}
	p->now[n] &= DUTY_MASK;
	p->cycles[n] = cycles(p, n);
	if (!p->steps[n] || --p->steps[n] == 0) {
		end_fade(p, n);
	}
}

static void overflow_channel(Esp32Ledc *p, uint32 n, uint32 t, Notice *notice)
{
	uint32 control = p->conf0[n];

	if (p->sel[n] == t && (control & COUNT_EN)) {
		if (p->count[n] == ((control >> 5) & 1023)) {
			p->raw |= 1U << (4 + p->chip->channels + n);
			p->count[n] = 0;
		} else {
			p->count[n] = (p->count[n] + 1) & 1023;
		}
	}
	if (p->new[n]) {
		latch_channel(p, n, notice);
		p->turn[n] = 0;
	} else {
		uint32 before = width(p, n);

		p->turn[n] = (p->turn[n] + 1) & 15;
		step_fade(p, n);
		if (width(p, n) != before) {
			notice->changed |= 1U << n;
		}
	}
	if (!p->on[n]) {
		p->high[n] = FALSE;
		show(p, n, notice);
	}
}

static void roll(Esp32Ledc *p, uint32 t, Parts periods)
{
	Parts parts = stride(p, t) * period(p, t) * periods + p->rest[t];

	p->start[t] += (uint64)(parts / hz(p));
	p->rest[t] = (uint64)(parts % hz(p));
	p->cursor[t] = 0;
}

static void overflow(Esp32Ledc *p, uint32 t, Notice *notice)
{
	roll(p, t, 1);
	p->raw |= 1U << t;
	if (p->tnew[t]) {
		latch_timer(p, t);
		if (!runs(p, t)) {
			p->start[t] = 0;
			p->rest[t] = 0;
		}
		update_timer(p, t, notice);
	}
	for (uint32 n = 0; n < p->chip->channels; n++) {
		if (p->sel[n] == t || (p->new[n] && (p->conf0[n] & 3) == t)) {
			overflow_channel(p, n, t, notice);
		}
	}
	if (runs(p, t)) {
		compare(p, t, 0, notice);
	}
}

static std_bool quiet(const Esp32Ledc *p, uint32 t)
{
	if (p->tnew[t] || !(p->raw & (1U << t))) {
		return FALSE;
	}
	for (uint32 n = 0; n < p->chip->channels; n++) {
		if (p->sel[n] == t && (p->on[n] || p->fade[n] || p->new[n] || (p->conf0[n] & COUNT_EN))) {
			return FALSE;
		}
		if (p->new[n] && (p->conf0[n] & 3) == t) {
			return FALSE;
		}
	}
	return TRUE;
}

static void skip_idle(Esp32Ledc *p, uint32 t, uint64 m)
{
	Parts periods = elapsed(p, t, m) / (stride(p, t) * period(p, t));

	if (!periods) {
		return;
	}
	roll(p, t, periods);
	for (uint32 n = 0; n < p->chip->channels; n++) {
		if (p->sel[n] == t) {
			p->turn[n] = (p->turn[n] + (uint32)periods) & 15;
			p->high[n] = FALSE;
		}
	}
}

static uint32 next_count(const Esp32Ledc *p, uint32 t)
{
	uint32 next = period(p, t);
	uint32 after = p->cursor[t];

	for (uint32 n = 0; n < p->chip->channels; n++) {
		if (p->sel[n] == t && p->on[n]) {
			uint32 h = p->h[n];
			uint32 low = h + width(p, n);

			if (h != low && h > after && h < next) {
				next = h;
			}
			if (low > after && low < next) {
				next = low;
			}
		}
	}
	return next;
}

/* A damaged snapshot can place an active timer arbitrarily far back.
 * A real active timer is at most one period and one late tick behind. */
static void check_start(Esp32Ledc *p, uint64 m)
{
	p->restored = FALSE;
	for (uint32 t = 0; t < TIMERS; t++) {
		if (runs(p, t) && !quiet(p, t) && elapsed(p, t, m) > stride(p, t) * period(p, t) &&
		    m - when(p, t, period(p, t)) > p->rate.hz / 1000) {
			restart(p, t, 0, m);
		}
	}
}

static uint64 advance(Esp32Ledc *p, uint64 m, std_bool write)
{
	if (p->restored) {
		check_start(p, m);
	}
	for (;;) {
		uint64 first = ATHRILL_DEVICE_NO_EVENT;
		uint32 timer = TIMERS;
		uint32 count = 0;

		for (uint32 t = 0; t < TIMERS; t++) {
			if (!runs(p, t) || quiet(p, t)) {
				continue;
			}
			uint32 c = next_count(p, t);
			uint64 time = when(p, t, c);

			if (time < first) {
				first = time;
				timer = t;
				count = c;
			}
		}
		uint64 until = first < m ? first : m;

		for (uint32 t = 0; t < TIMERS; t++) {
			if (runs(p, t) && quiet(p, t)) {
				skip_idle(p, t, until);
			}
		}
		if (timer == TIMERS || first > m) {
			return timer == TIMERS ? ATHRILL_DEVICE_NO_EVENT : first - m;
		}
		Notice notice = {0};

		if (count == period(p, timer)) {
			overflow(p, timer, &notice);
		} else {
			p->cursor[timer] = count;
			compare(p, timer, count, &notice);
		}
		finish(p, &notice, first, write);
	}
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = advance(instance, now, FALSE);
	return 0;
}

static std_bool valid(const Esp32Ledc *p, uint64 address, uint32 size)
{
	return size == 4 && !(address & 3) && address - p->base < p->size;
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Esp32Ledc *p = instance;

	if (!valid(p, address, size)) {
		return -1;
	}
	uint64 offset = address - p->base;

	*value = 0;
	if (offset < 20U * p->chip->channels) {
		uint32 n = offset / 20;
		uint32 words[] = {p->conf0[n], p->hpoint[n], p->duty[n], p->conf1[n], p->now[n]};

		*value = words[offset % 20 / 4];
	} else if (offset >= TIMER && offset < RAW) {
		uint32 t = (offset - TIMER) / 8;

		*value = offset & 4 ? counter(p, t, p->ops->time_now(p->target)) : p->tconf[t];
	} else if (offset == RAW) {
		*value = p->raw;
	} else if (offset == STATUS) {
		*value = p->raw & p->ena;
	} else if (offset == ENABLE) {
		*value = p->ena;
	} else if (offset == CONF) {
		*value = p->conf;
	} else if (offset == DATE) {
		*value = p->date;
	}
	return 0;
}

static void write_channel(Esp32Ledc *p, uint32 offset, uint32 v, Notice *notice)
{
	uint32 n = offset / 20;

	switch (offset % 20) {
	case 0:
		p->conf0[n] = v & p->chip->mask;
		if (v & COUNT_RESET) {
			p->count[n] = 0;
		}
		show(p, n, notice);
		if (v & UPDATE) {
			p->new[n] = TRUE;
		}
		if (p->new[n] && !runs(p, v & 3)) {
			latch_channel(p, n, notice);
		}
		break;
	case 4:
		p->hpoint[n] = v & POINT_MASK;
		break;
	case 8:
		p->duty[n] = v & DUTY_MASK;
		break;
	case 12:
		p->conf1[n] = v;
		break;
	}
}

static void write_timer(Esp32Ledc *p, uint32 t, uint32 v, uint64 m, Notice *notice)
{
	std_bool running = runs(p, t);
	uint32 c = counter(p, t, m);

	p->tconf[t] = v & 0x1ffffff;
	if (running != runs(p, t) || (v & RESET)) {
		change_clock(p, t, c, m, notice);
	}
	if (v & TIMER_UPDATE) {
		p->tnew[t] = TRUE;
	}
	if (p->tnew[t] && !runs(p, t)) {
		latch_timer(p, t);
		change_clock(p, t, p->stood[t], m, notice);
	}
}

static void write_conf(Esp32Ledc *p, uint32 v, uint64 m, Notice *notice)
{
	uint32 counts[TIMERS];
	uint64 before = hz(p);

	for (uint32 t = 0; t < TIMERS; t++) {
		counts[t] = counter(p, t, m);
	}
	p->conf = v & 0x80000003U;
	if (hz(p) != before) {
		for (uint32 t = 0; t < TIMERS; t++) {
			change_clock(p, t, counts[t], m, notice);
		}
	}
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Esp32Ledc *p = instance;

	if (!valid(p, address, size)) {
		return -1;
	}
	uint64 offset = address - p->base;
	uint64 time = p->ops->time_now(p->target);
	uint32 v = (uint32)value;
	Notice notice = {0};

	advance(p, time, TRUE);
	if (offset < 20U * p->chip->channels) {
		write_channel(p, (uint32)offset, v, &notice);
	} else if (offset >= TIMER && offset < RAW && !(offset & 4)) {
		write_timer(p, (offset - TIMER) / 8, v, time, &notice);
	} else if (offset == RAW || offset == CLEAR) {
		p->raw &= ~v;
	} else if (offset == ENABLE) {
		p->ena = v & p->chip->interrupts;
	} else if (offset == CONF) {
		write_conf(p, v, time, &notice);
	} else if (offset == DATE) {
		p->date = v;
	}
	finish(p, &notice, time, TRUE);
	p->resources->request_tick(p->context);
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_mmio, write_mmio
};

static std_bool cells(const AthrillDeviceNode *node, const char *name, uint32 expected)
{
	const void *data;
	uint32 length, value;

	return !node->ops->get_property(node->context, name, &data, &length) && length == 4 &&
		!node->ops->get_u32(node->context, name, 0, &value) && value == expected;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance, const Chip *chip)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceNodeOps *ops = node->ops;
	const char *frequencies = "athrill,clock-frequencies";
	const void *data;
	uint32 length;
	uint64 base, size, extra, unused;
	uint32 src[4] = {0};

	if (!args->target_ops || !args->target_ops->time_now || !args->target_ops->time_frequency_hz ||
	    !args->target_ops->end_batch || !ops->get_property || !ops->get_u32 || !ops->get_reg ||
	    ops->get_reg(node->context, 0, &base, &size) || size < 0x100 || (base & 3) ||
	    !ops->get_reg(node->context, 1, &extra, &unused) ||
	    !cells(node, "#gpio-cells", 2) || !cells(node, "#pwm-cells", 3) ||
	    ops->get_property(node->context, frequencies, &data, &length) || length != 12) {
		return -1;
	}
	for (uint32 i = 0; i < 3; i++) {
		if (ops->get_u32(node->context, frequencies, i, &src[i + 1]) || !src[i + 1]) {
			return -1;
		}
	}
	uint64 rate = args->target_ops->time_frequency_hz(args->target);
	std_bool irq = !ops->get_property(node->context, "interrupts", &data, &length);

	if (!rate || (irq && (!length || !args->target_ops->irq_set))) {
		return -1;
	}
	Esp32Ledc *p = calloc(1, sizeof(*p));

	if (!p) {
		return -1;
	}
	p->chip = chip;
	p->node = node;
	p->ops = args->target_ops;
	p->target = args->target;
	p->base = base;
	p->size = size;
	p->rate.hz = rate;
	p->has_irq = irq;
	memcpy(p->src, src, sizeof(src));
	*instance = p;
	return 0;
}

static sint32 create_c3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, instance, &chips[0]);
}

static sint32 create_s3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, instance, &chips[1]);
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Esp32Ledc *p = instance;
	const AthrillDeviceResourceOps *ops = args->resources;
	AthrillDeviceIrqLine extra;
	AthrillDeviceSpecifier spec = {
		.provider = p->node->id, .provider_path = p->node->path,
		.provider_compatible = p->node->matched_compatible, .cell_count = 2
	};

	p->resources = ops;
	p->context = args->context;
	if (!ops->request_tick || !ops->gpio_resolve || !ops->publish_gpio_outputs ||
	    (p->has_irq && (!ops->get_interrupt || ops->get_interrupt(p->context, NULL, 0, &p->line) ||
	     !ops->get_interrupt(p->context, NULL, 1, &extra)))) {
		return -1;
	}
	for (uint32 n = 0; n < p->chip->channels; n++) {
		spec.cells[0] = n;
		if (ops->gpio_resolve(p->context, &spec, &p->lines[n])) {
			return -1;
		}
	}
	return 0;
}

static sint32 reset(void *instance)
{
	Esp32Ledc *p = instance;
	Notice notice = {0};

	for (uint32 n = 0; n < p->chip->channels; n++) {
		if (p->level[n]) {
			notice.edges[notice.used++] = (uint8)(2 * n);
		}
	}
	std_bool was_high = p->irq;

	memset(p->conf0, 0, sizeof(*p) - offsetof(Esp32Ledc, conf0));
	p->irq = was_high;
	p->restored = FALSE;
	p->date = p->chip->date;
	for (uint32 n = 0; n < p->chip->channels; n++) {
		p->conf1[n] = 0x40000000;
	}
	for (uint32 t = 0; t < TIMERS; t++) {
		p->tconf[t] = RESET;
	}
	finish(p, &notice, 0, FALSE);
	return 0;
}

static void validate(const Esp32Ledc *p, const AthrillStateIo *io)
{
	if (p->irq != ((p->raw & p->ena) != 0)) {
		io->refuse(io->context, "LEDC interrupt disagrees with status");
	}
	for (uint32 t = 0; t < TIMERS; t++) {
		if (runs(p, t)) {
			if (p->stood[t] || p->rest[t] >= hz(p) || p->cursor[t] >= period(p, t)) {
				io->refuse(io->context, "invalid running LEDC timer");
			}
		} else if (p->start[t] || p->rest[t] || p->cursor[t] || p->tnew[t]) {
			io->refuse(io->context, "invalid stopped LEDC timer");
		}
	}
	for (uint32 n = 0; n < p->chip->channels; n++) {
		if (p->conf0[n] & ~p->chip->mask) {
			io->refuse(io->context, "reserved LEDC channel bits");
		}
		if (p->level[n] != (tells(p, p->sel[n]) && output(p, n))) {
			io->refuse(io->context, "LEDC line disagrees with channel");
		}
		if (p->fade[n] ? !p->cycles[n] || !p->steps[n] : p->cycles[n] || p->steps[n]) {
			io->refuse(io->context, "invalid LEDC fade");
		}
		if (p->new[n] && !runs(p, p->conf0[n] & 3)) {
			io->refuse(io->context, "LEDC channel waits for stopped timer");
		}
	}
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Esp32Ledc *p = instance;
	Esp32Ledc saved = *p;

	saved.raw = ATHRILL_STATE_U32(io, p, raw, p->chip->interrupts);
	saved.ena = ATHRILL_STATE_U32(io, p, ena, p->chip->interrupts);
	saved.conf = ATHRILL_STATE_U32(io, p, conf, 0x80000003U);
	if (saved.conf & ~0x80000003U) {
		io->refuse(io->context, "reserved LEDC clock bits");
	}
	ATHRILL_STATE_U32(io, p, date, UINT32_MAX);
	saved.irq = ATHRILL_STATE_BOOL(io, p, irq);
	ATHRILL_STATE_BOOL(io, p, told);
	for (uint32 t = 0; t < TIMERS; t++) {
		saved.tconf[t] = ATHRILL_STATE_U32(io, p, tconf[t], 0x1ffffff);
		saved.res[t] = ATHRILL_STATE_U32(io, p, res[t], 15);
		saved.div[t] = ATHRILL_STATE_U32(io, p, div[t], DIV_MASK);
		saved.tnew[t] = ATHRILL_STATE_BOOL(io, p, tnew[t]);
		saved.start[t] = ATHRILL_STATE_U64(io, p, start[t]);
		saved.rest[t] = ATHRILL_STATE_U64(io, p, rest[t]);
		saved.cursor[t] = ATHRILL_STATE_U32(io, p, cursor[t], POINT_MASK);
		saved.stood[t] = ATHRILL_STATE_U32(io, p, stood[t], POINT_MASK);
	}
	for (uint32 n = 0; n < p->chip->channels; n++) {
		saved.conf0[n] = ATHRILL_STATE_U32(io, p, conf0[n], p->chip->mask);
		ATHRILL_STATE_U32(io, p, hpoint[n], POINT_MASK);
		ATHRILL_STATE_U32(io, p, duty[n], DUTY_MASK);
		ATHRILL_STATE_U32(io, p, conf1[n], UINT32_MAX);
		saved.new[n] = ATHRILL_STATE_BOOL(io, p, new[n]);
		saved.sel[n] = ATHRILL_STATE_U32(io, p, sel[n], 3);
		saved.on[n] = ATHRILL_STATE_BOOL(io, p, on[n]);
		saved.h[n] = ATHRILL_STATE_U32(io, p, h[n], POINT_MASK);
		saved.now[n] = ATHRILL_STATE_U32(io, p, now[n], DUTY_MASK);
		saved.fade[n] = ATHRILL_STATE_BOOL(io, p, fade[n]);
		saved.cycles[n] = ATHRILL_STATE_U32(io, p, cycles[n], 1023);
		saved.steps[n] = ATHRILL_STATE_U32(io, p, steps[n], 1023);
		ATHRILL_STATE_U32(io, p, turn[n], 15);
		ATHRILL_STATE_U32(io, p, count[n], 1023);
		saved.high[n] = ATHRILL_STATE_BOOL(io, p, high[n]);
		saved.level[n] = ATHRILL_STATE_BOOL(io, p, level[n]);
	}
	validate(&saved, io);
}

static void loaded(void *instance)
{
	Esp32Ledc *p = instance;

	p->restored = TRUE;
}

static const AthrillDeviceStateOps state_c3 = {
	ATHRILL_STATE_ABI, sizeof(state_c3), "espressif,esp32c3-ledc", 1, NULL, fields, loaded, NULL
};

static const AthrillDeviceStateOps state_s3 = {
	ATHRILL_STATE_ABI, sizeof(state_s3), "espressif,esp32s3-ledc", 1, NULL, fields, loaded, NULL
};

const AthrillDeviceModelOps athrill_device_esp32c3_ledc_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32c3-ledc", "1", NULL,
	create_c3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, &pwm, NULL, &state_c3
};

const AthrillDeviceModelOps athrill_device_esp32s3_ledc_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32s3-ledc", "1", NULL,
	create_s3, free, &mmio, NULL, NULL, NULL, connect, reset, tick, &pwm, NULL, &state_s3
};
