/* docs/design/state/esp32-ledc.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "test_check.h"

#include <stdlib.h>
#include <string.h>

enum { C3, S3, C3_FAST, S3_FAST, SLOW };
enum { READ, WRITE, TICK, RESET, SAMPLE };
#define BASE 0x60019000U
#define ACCESS(offset, size) ((uint32)(offset) | ((uint64)(size) << 32))
#define WORD(offset) ACCESS(offset, 4)
#define LINES(X) X(Z01) X(A01) X(A02) X(Q01) X(Q02) X(W01) X(W02) X(W03) X(W04) \
	X(V01) X(U01) X(U02) X(T01) X(E01) X(O01) X(I01) X(T02) X(R01)
PART_LINES(LINES);

static const AthrillDeviceModelOps *model(unsigned config)
{
	return config == S3 || config == S3_FAST ? &athrill_device_esp32s3_ledc_model :
		&athrill_device_esp32c3_ledc_model;
}

static uint32 channels(unsigned config)
{
	return config == S3 || config == S3_FAST ? 8 : 6;
}

static uint64 speed(unsigned config)
{
	return config == SLOW ? 1000000 : config >= C3_FAST ? 240000000 : 160000000;
}

typedef struct {
	void *ledc;
	unsigned config;
	uint64 clock;
	AthrillDeviceNode node;
	std_bool reenter;
} World;

static sint32 reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	(void)context;
	*base = BASE;
	*size = 0x100;
	return index ? -1 : 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	*data = context;
	*size = !strcmp(name, "athrill,clock-frequencies") ? 12 : 4;
	return 0;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	static const uint32 frequencies[] = {80000000, 17500000, 40000000};

	(void)context;
	if (!strcmp(name, "athrill,clock-frequencies") && index < 3) {
		*value = frequencies[index];
	} else if (!index && !strcmp(name, "#gpio-cells")) {
		*value = 2;
	} else if (!index && !strcmp(name, "#pwm-cells")) {
		*value = 3;
	} else {
		return -1;
	}
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	line->value = 7;
	return index ? -1 : 0;
}

static sint32 resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	World *w = context;

	TEST_CHECK(spec->provider == 1 && spec->cell_count == 2 && !spec->cells[1]);
	TEST_CHECK(spec->cells[0] < channels(w->config));
	line->value = spec->cells[0];
	return 0;
}

static sint32 publish(void *context, const AthrillDeviceGpioLine *lines, uint32 count, uint32 levels)
{
	World *w = context;

	TEST_CHECK(count == 1 && lines[0].value < channels(w->config) && levels <= 1);
	part_output(levels ? 'h' : 'l', lines[0].value);
	if (w->reenter) {
		const AthrillDeviceMmioOps *mmio = model(w->config)->mmio;
		uint64 value;

		w->reenter = FALSE;
		TEST_CHECK(!mmio->read(w->ledc, BASE + 0x24, 4, &value) && value == 256);
		TEST_CHECK(!mmio->read(w->ledc, BASE + 0xc4, 4, &value) && value == 1);
		TEST_CHECK(!mmio->write(w->ledc, BASE + 0xfc, 4, 42));
	}
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	TEST_CHECK(line.value == 7);
	part_output('i', high);
	return 0;
}

static void batch(void *context)
{
	(void)context;
	part_output('e', 0);
}

static void wake(void *context)
{
	(void)context;
	part_wake();
}

static uint64 time_now(void *context)
{
	part_touch();
	return ((World *)context)->clock;
}

static uint64 rate(void *context)
{
	part_touch();
	return speed(((World *)context)->config);
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node_ops = {
		.struct_size = sizeof(node_ops), .get_reg = reg, .get_property = property, .get_u32 = cell
	};
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .irq_set = irq_set, .end_batch = batch,
		.time_now = time_now, .time_frequency_hz = rate
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .gpio_resolve = resolve,
		.publish_gpio_outputs = publish, .request_tick = wake
	};
	World *w = calloc(1, sizeof(*w));

	(void)restoring;
	TEST_CHECK(w);
	w->config = config;
	w->node = (AthrillDeviceNode){.id = 1, .path = "/ledc", .matched_compatible = model(config)->state->type,
		.ops = &node_ops, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};

	TEST_CHECK(!model(config)->create(&create, &w->ledc));
	TEST_CHECK(!model(config)->connect(w->ledc, &connect));
	TEST_CHECK(!model(config)->reset(w->ledc));
	return w;
}

static void close_world(void *world)
{
	World *w = world;

	model(w->config)->destroy(w->ledc);
	free(w);
}

static void *instance(void *world)
{
	return ((World *)world)->ledc;
}

static std_bool warned(World *w)
{
	PartX *saved = part_save(w);
	std_bool value = saved && part_value(saved, "told");

	if (saved) {
		part_free(saved);
	}
	return value;
}

static uint64 call(void *world, const PartEvent *event, uint64 clock)
{
	World *w = world;
	const AthrillDeviceModelOps *ops = model(w->config);
	uint64 address = BASE + (int32_t)event->a;
	uint32 size = event->a >> 32;
	uint64 value;
	AthrillDeviceTickResult tick = {0};
	AthrillDevicePwmSample s;

	w->clock = clock;
	if (event->op == READ) {
		return ops->mmio->read(w->ledc, address, size, &value) ? UINT64_MAX : value;
	}
	if (event->op == SAMPLE) {
		if (ops->pwm->sample(w->ledc, event->a, &s)) {
			return UINT64_MAX;
		}
		part_output('p', s.period_clocks);
		part_output('h', s.high_clocks);
		return s.enabled;
	}
	if (event->op == RESET) {
		return ops->reset(w->ledc);
	}
	std_bool before = warned(w);

	if (event->op == WRITE) {
		value = ops->mmio->write(w->ledc, address, size, event->b);
	} else {
		TEST_CHECK(!ops->tick(w->ledc, clock, &tick) && tick.can_skip && tick.contract == ATHRILL_DEVICE_TICK_DEADLINE);
		value = tick.next_event_interval;
	}
	if (!before && warned(w)) {
		part_output('w', 1);
	}
	return value;
}

/* F keeps a register image and calculates comparison times directly
 * in the units of the formula. */
typedef __uint128_t Wide;

typedef struct {
	uint32 res, div, pending, stood, cursor;
	uint64 start, rest;
} Timer;

typedef struct {
	uint32 new, sel, on, h, now, fade, cycles, steps, turn, count, high, level;
} Channel;

typedef struct {
	unsigned config;
	uint32 r[64], irq, told;
	Timer timers[4];
	Channel ch[8];
} F;

static uint32 nchan(const F *f)
{
	return channels(f->config);
}

static uint32 control(const F *f, uint32 n)
{
	return f->r[5 * n];
}

static uint64 frequency(const F *f)
{
	static const uint32 source[] = {0, 80000000, 17500000, 40000000};

	return 256ULL * source[f->r[52] % 4];
}

static std_bool running(const F *f, uint32 t)
{
	const Timer *a = &f->timers[t];

	return frequency(f) && !(f->r[40 + 2 * t] & 0xc00000) && a->res >= 1 && a->res <= 14 && a->div >= 256;
}

static uint32 length(const Timer *a)
{
	return 1U << a->res;
}

static Wide units(const F *f, const Timer *a, uint32 count)
{
	return (Wide)count * a->div * speed(f->config);
}

static uint64 edge_time(const F *f, const Timer *a, uint32 count)
{
	Wide parts = units(f, a, count) + a->rest;
	uint64 hz = frequency(f);

	return a->start + (uint64)(parts / hz) + (parts % hz != 0);
}

static Wide position(const F *f, const Timer *a, uint64 clock)
{
	Wide parts = (Wide)(clock - a->start) * frequency(f);

	return parts < a->rest ? 0 : parts - a->rest;
}

static uint32 count_at(const F *f, uint32 t, uint64 clock)
{
	const Timer *a = &f->timers[t];

	if (!running(f, t)) {
		return a->stood;
	}
	return (uint32)(position(f, a, clock) / units(f, a, 1) % length(a));
}

static uint32 low(const Channel *c)
{
	return c->h + c->now / 16 + (c->turn < c->now % 16);
}

static std_bool visible(const F *f, uint32 t)
{
	const Timer *a = &f->timers[t];

	return !running(f, t) || units(f, a, length(a)) >= 100 * frequency(f);
}

static uint32 level(const F *f, uint32 n)
{
	const Channel *c = &f->ch[n];

	return visible(f, c->sel) && (c->on ? c->high : control(f, n) / 8 % 2);
}

static void show(F *f, uint32 n)
{
	L(O01);
	Channel *c = &f->ch[n];
	uint32 last = c->level;

	c->level = level(f, n);
	if (!visible(f, c->sel)) {
		f->told = 1;
	}
	if (last != c->level) {
		part_output(c->level ? 'h' : 'l', n);
	}
}

static void interrupt_line(F *f, std_bool write)
{
	L(I01);
	uint32 active = (f->r[48] & f->r[50]) != 0;

	if (active != f->irq) {
		f->irq = active;
		part_output('i', active);
		if (write) {
			part_output('e', 0);
		}
	}
}

static void reset(F *f)
{
	L(Z01);
	F old = *f;

	memset(f, 0, sizeof(*f));
	f->config = old.config;
	f->r[63] = nchan(f) == 6 ? 0x19061700 : 0x19040200;
	for (uint32 n = 0; n < nchan(f); n++) {
		f->r[5 * n + 3] = 0x40000000;
		if (old.ch[n].level) {
			part_output('l', n);
		}
	}
	for (uint32 t = 0; t < 4; t++) {
		f->r[40 + 2 * t] = 0x800000;
	}
	if (old.irq) {
		part_output('i', 0);
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;

	f->config = config;
	reset(f);
}

static void end(F *f, uint32 n)
{
	L(E01);
	Channel *c = &f->ch[n];

	c->fade = 0;
	c->cycles = 0;
	c->steps = 0;
	f->r[5 * n + 3] &= 0x7fffffff;
	f->r[48] |= 1U << (4 + n);
}

static uint32 cycle_count(const F *f, uint32 n)
{
	uint32 field = f->r[5 * n + 3] / 1024 % 1024;

	return field > 1 ? field : 1;
}

static void transfer(F *f, uint32 n)
{
	L(U01);
	Channel *c = &f->ch[n];
	uint32 word = f->r[5 * n + 3];

	c->new = 0;
	c->sel = control(f, n) % 4;
	c->on = control(f, n) / 4 % 2;
	c->h = f->r[5 * n + 1];
	c->now = f->r[5 * n + 2];
	c->fade = 0;
	c->cycles = 0;
	c->steps = 0;
	if (word >> 31) {
		if (word / 1048576 % 1024 == 0) {
			end(f, n);
		} else {
			c->fade = 1;
			c->cycles = cycle_count(f, n);
			c->steps = word / 1048576 % 1024;
		}
	}
	show(f, n);
}

static void load_timer(F *f, uint32 t)
{
	L(U02);
	Timer *a = &f->timers[t];
	uint32 word = f->r[40 + t * 2];

	a->pending = 0;
	a->res = word % 16;
	a->div = word / 16 % 262144;
}

static void edges(F *f, uint32 t, uint32 count)
{
	for (uint32 n = 0; n < nchan(f); n++) {
		Channel *c = &f->ch[n];

		if (!c->on || c->sel != t) {
			continue;
		}
		if (count == c->h && count < low(c)) {
			c->high = 1;
			show(f, n);
		}
		if (count == low(c)) {
			c->high = 0;
			show(f, n);
		}
	}
}

static void show_timer(F *f, uint32 t)
{
	for (uint32 n = 0; n < nchan(f); n++) {
		if (f->ch[n].sel == t) {
			show(f, n);
		}
	}
}

static void move(F *f, uint32 t, uint32 count, uint64 m)
{
	L(V01);
	Timer *a = &f->timers[t];

	if (!running(f, t)) {
		for (uint32 n = 0; n < nchan(f); n++) {
			if (f->ch[n].new && control(f, n) % 4 == t) {
				transfer(f, n);
			}
		}
		if (a->pending) {
			load_timer(f, t);
		}
	}
	if (f->r[40 + 2 * t] & 0x800000) {
		count = 0;
	}
	a->start = 0;
	a->rest = 0;
	a->cursor = 0;
	a->stood = count;
	if (running(f, t)) {
		if (count >= length(a)) {
			count = 0;
		}
		Wide parts = units(f, a, count);
		uint64 hz = frequency(f);

		a->stood = 0;
		a->cursor = count;
		a->start = m - (uint64)(parts / hz);
		if (parts % hz) {
			a->start--;
			a->rest = hz - (uint64)(parts % hz);
		}
	}
	show_timer(f, t);
	if (running(f, t)) {
		edges(f, t, count);
	}
}

static void advance_periods(F *f, uint32 t, Wide periods)
{
	Timer *a = &f->timers[t];
	Wide boundary = a->rest + periods * units(f, a, length(a));

	a->start += (uint64)(boundary / frequency(f));
	a->rest = (uint64)(boundary % frequency(f));
	a->cursor = 0;
}

static void overflow(F *f, uint32 t)
{
	Timer *a = &f->timers[t];

	advance_periods(f, t, 1);
	f->r[48] |= 1U << t;
	if (a->pending) {
		load_timer(f, t);
		if (!running(f, t)) {
			a->start = 0;
			a->rest = 0;
		}
		show_timer(f, t);
	}
	for (uint32 n = 0; n < nchan(f); n++) {
		Channel *c = &f->ch[n];
		uint32 word = control(f, n);

		if (c->sel != t && !(c->new && word % 4 == t)) {
			continue;
		}
		if (c->sel == t && (word & 0x8000)) {
			if (c->count == word / 32 % 1024) {
				f->r[48] |= 1U << (4 + nchan(f) + n);
				c->count = 0;
			} else {
				c->count = (c->count + 1) % 1024;
			}
		}
		if (c->new) {
			transfer(f, n);
			c->turn = 0;
		} else {
			c->turn = (c->turn + 1) % 16;
			if (c->fade) {
				c->cycles--;
				if (c->cycles == 0) {
					uint32 fade = f->r[5 * n + 3];
					uint32 delta = 16 * (fade % 1024);

					c->now = (c->now + ((fade & 0x40000000) ? delta : 524288 - delta)) % 524288;
					c->steps--;
					c->cycles = cycle_count(f, n);
					if (!c->steps) {
						end(f, n);
					}
				}
			}
		}
		if (!c->on) {
			c->high = 0;
			show(f, n);
		}
	}
	if (running(f, t)) {
		edges(f, t, 0);
	}
}

static std_bool idle(const F *f, uint32 t)
{
	if (!(f->r[48] & (1U << t)) || f->timers[t].pending) {
		return FALSE;
	}
	for (uint32 n = 0; n < nchan(f); n++) {
		const Channel *c = &f->ch[n];

		if (c->new && (c->sel == t || control(f, n) % 4 == t)) {
			return FALSE;
		}
		if (c->sel == t && (c->on || c->fade || control(f, n) / 32768 % 2)) {
			return FALSE;
		}
	}
	return TRUE;
}

static uint32 next(const F *f, uint32 t)
{
	const Timer *a = &f->timers[t];
	uint32 first = length(a);

	for (uint32 n = 0; n < nchan(f); n++) {
		const Channel *c = &f->ch[n];

		if (c->on && c->sel == t) {
			uint32 comparisons[] = {low(c), c->h};

			for (uint32 i = 0; i < 2; i++) {
				if (comparisons[i] > a->cursor && comparisons[i] < first) {
					first = comparisons[i];
				}
			}
		}
	}
	return first;
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 earliest = PART_NO_CLOCK;

	for (uint32 t = 0; t < 4; t++) {
		if (running(f, t) && !idle(f, t)) {
			uint64 clock = edge_time(f, &f->timers[t], next(f, t));

			if (clock < earliest) {
				earliest = clock;
			}
		}
	}
	return earliest;
}

static void pass_periods(F *f, uint64 clock)
{
	for (uint32 t = 0; t < 4; t++) {
		Timer *a = &f->timers[t];

		if (!running(f, t) || !idle(f, t)) {
			continue;
		}
		Wide periods = position(f, a, clock) / units(f, a, length(a));

		if (periods) {
			advance_periods(f, t, periods);
			for (uint32 n = 0; n < nchan(f); n++) {
				Channel *c = &f->ch[n];

				if (c->sel == t) {
					c->turn = (c->turn + (uint32)periods) % 16;
					c->high = 0;
				}
			}
		}
	}
}

static uint64 advance(F *f, uint64 clock, std_bool write)
{
	uint64 time = due(f);

	while (time <= clock && time != PART_NO_CLOCK) {
		L(T01);
		pass_periods(f, time);
		for (uint32 t = 0; t < 4; t++) {
			Timer *a = &f->timers[t];

			if (!running(f, t) || idle(f, t)) {
				continue;
			}
			uint32 count = next(f, t);

			if (edge_time(f, a, count) != time) {
				continue;
			}
			if (count < length(a)) {
				a->cursor = count;
				edges(f, t, count);
			} else {
				overflow(f, t);
			}
			interrupt_line(f, write);
			break;
		}
		time = due(f);
	}
	pass_periods(f, clock);
	return time == PART_NO_CLOCK ? time : time - clock;
}

static uint32 read_word(const F *f, uint32 i, uint64 clock)
{
	if (i < nchan(f) * 5 && i % 5 == 4) {
		L(Q02);
		return f->ch[i / 5].now;
	}
	if (i >= 40 && i < 48 && i % 2) {
		L(Q02);
		return count_at(f, (i - 40) / 2, clock);
	}
	if (i == 49) {
		L(Q02);
		return f->r[48] & f->r[50];
	}
	if (i < 5 * nchan(f) || (i >= 40 && i <= 48) || i == 50 || i == 52 || i == 63) {
		L(Q01);
		return f->r[i];
	}
	L(Q02);
	return 0;
}

static void write_word(F *f, uint32 i, uint32 value, uint64 clock)
{
	if (i < 5 * nchan(f) && !(i % 5)) {
		L(W01);
		uint32 n = i / 5;
		Channel *c = &f->ch[n];

		f->r[i] = value & (nchan(f) == 6 ? 0xffef : 0x2ffef);
		if (value & 65536) {
			c->count = 0;
		}
		show(f, n);
		if (value & 16) {
			c->new = 1;
		}
		if (c->new && !running(f, value % 4)) {
			transfer(f, n);
		}
	} else if (i >= 40 && i < 48 && !(i % 2)) {
		L(W03);
		uint32 t = (i - 40) / 2;
		Timer *a = &f->timers[t];
		uint32 count = count_at(f, t, clock);
		std_bool was = running(f, t);

		f->r[i] = value & 0x1ffffff;
		if (was != running(f, t) || (value & 0x800000)) {
			move(f, t, count, clock);
		}
		if (value & 0x2000000) {
			a->pending = 1;
		}
		if (a->pending && !running(f, t)) {
			load_timer(f, t);
			move(f, t, a->stood, clock);
		}
	} else if (i == 52) {
		L(W04);
		uint64 before = frequency(f);
		uint32 counts[4];

		for (uint32 t = 0; t < 4; t++) {
			counts[t] = count_at(f, t, clock);
		}
		f->r[i] = value & 0x80000003;
		if (frequency(f) != before) {
			for (uint32 t = 0; t < 4; t++) {
				move(f, t, counts[t], clock);
			}
		}
	} else {
		L(W02);
		if (i < 5 * nchan(f) && i % 5 != 4) {
			static const uint32 bits[] = {0, 0x3fff, 0x7ffff, UINT32_MAX};

			f->r[i] = value & bits[i % 5];
		} else if (i == 48 || i == 51) {
			f->r[48] &= ~value;
		} else if (i == 50) {
			f->r[i] = value & ((1U << (4 + 2 * nchan(f))) - 1);
		} else if (i == 63) {
			f->r[i] = value;
		}
	}
}

static uint64 sample(const F *f, uint32 n)
{
	L(R01);
	if (n >= nchan(f)) {
		return UINT64_MAX;
	}
	const Channel *c = &f->ch[n];
	const Timer *a = &f->timers[c->sel];
	uint64 period = 0;
	uint64 high = 0;

	if (c->on && running(f, c->sel)) {
		uint32 end = low(c);

		if (end > length(a)) {
			end = length(a);
		}
		period = (uint64)(units(f, a, length(a)) / frequency(f));
		if (end > c->h) {
			high = (uint64)(units(f, a, end - c->h) / frequency(f));
		}
	}
	part_output('p', period);
	part_output('h', high);
	return period != 0;
}

static uint64 formula(void *context, const PartEvent *event, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 offset = event->a;
	uint32 before = f->told;
	uint64 result = 0;

	(void)known;
	if (event->op == RESET) {
		reset(f);
		return 0;
	}
	if (event->op == SAMPLE) {
		return sample(f, offset);
	}
	if (event->op == TICK) {
		L(T02);
		result = advance(f, clock, FALSE);
	} else {
		if (offset >= 256 || offset % 4 || event->a >> 32 != 4) {
			L(A01);
			return UINT64_MAX;
		}
		if (event->op == READ) {
			return read_word(f, offset / 4, clock);
		}
		L(A02);
		advance(f, clock, TRUE);
		write_word(f, offset / 4, event->b, clock);
		interrupt_line(f, TRUE);
	}
	if (!before && f->told) {
		part_output('w', 1);
	}
	return result;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;

	part_x(to, "raw", f->r[48]);
	part_x(to, "ena", f->r[50]);
	part_x(to, "conf", f->r[52]);
	part_x(to, "date", f->r[63]);
	part_x(to, "irq", f->irq);
	part_x(to, "told", f->told);
	for (uint32 t = 0; t < 4; t++) {
		const Timer *a = &f->timers[t];

		part_x(to, "tconf", f->r[40 + t * 2]);
		part_x(to, "res", a->res);
		part_x(to, "div", a->div);
		part_x(to, "tnew", a->pending);
		part_x(to, "start", a->start);
		part_x(to, "rest", a->rest);
		part_x(to, "cursor", a->cursor);
		part_x(to, "stood", a->stood);
	}
	for (uint32 n = 0; n < nchan(f); n++) {
		const Channel *c = &f->ch[n];

		part_x(to, "conf0", control(f, n));
		part_x(to, "hpoint", f->r[n * 5 + 1]);
		part_x(to, "duty", f->r[n * 5 + 2]);
		part_x(to, "conf1", f->r[n * 5 + 3]);
		part_x(to, "new", c->new);
		part_x(to, "sel", c->sel);
		part_x(to, "on", c->on);
		part_x(to, "h", c->h);
		part_x(to, "now", c->now);
		part_x(to, "fade", c->fade);
		part_x(to, "cycles", c->cycles);
		part_x(to, "steps", c->steps);
		part_x(to, "turn", c->turn);
		part_x(to, "count", c->count);
		part_x(to, "high", c->high);
		part_x(to, "level", c->level);
	}
}

static uint64 field(const PartX *saved, const char *name, uint32 index)
{
	char label[32];

	snprintf(label, sizeof(label), "%s[%u]", name, index);
	return part_value(saved, label);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *original = context;
	F f = {.config = original->config};
	uint32 mask = nchan(&f) == 6 ? 0xffff : 0xfffff;
	uint64 raw = part_value(saved, "raw");
	uint64 ena = part_value(saved, "ena");

	(void)clock;
	f.r[52] = part_value(saved, "conf");
	PART_CHECK(!((raw | ena) & ~mask) && !(f.r[52] & ~0x80000003U), "C01");
	PART_CHECK(part_value(saved, "irq") <= 1 && part_value(saved, "told") <= 1, "C01");
	PART_CHECK(part_value(saved, "irq") == ((raw & ena) != 0), "C02");
	for (uint32 t = 0; t < 4; t++) {
		Timer *a = &f.timers[t];

		f.r[40 + 2 * t] = field(saved, "tconf", t);
		a->res = field(saved, "res", t);
		a->div = field(saved, "div", t);
		a->pending = field(saved, "tnew", t);
		a->start = field(saved, "start", t);
		a->rest = field(saved, "rest", t);
		a->stood = field(saved, "stood", t);
		a->cursor = field(saved, "cursor", t);
		PART_CHECK(f.r[40 + 2 * t] < 0x2000000 && a->res < 16 && a->div < 262144 && a->pending <= 1, "C01");
		PART_CHECK(a->stood < 16384 && a->cursor < 16384, "C01");
		if (running(&f, t)) {
			PART_CHECK(!a->stood && a->rest < frequency(&f) && a->cursor < length(a), "C03");
		} else {
			PART_CHECK(!a->start && !a->rest && !a->cursor && a->stood < 16384, "C03");
			PART_CHECK(!a->pending, "C05");
		}
	}
	for (uint32 n = 0; n < nchan(&f); n++) {
		Channel *c = &f.ch[n];

		f.r[n * 5] = field(saved, "conf0", n);
		c->new = field(saved, "new", n);
		c->sel = field(saved, "sel", n);
		c->on = field(saved, "on", n);
		c->h = field(saved, "h", n);
		c->now = field(saved, "now", n);
		c->fade = field(saved, "fade", n);
		c->cycles = field(saved, "cycles", n);
		c->steps = field(saved, "steps", n);
		c->turn = field(saved, "turn", n);
		c->count = field(saved, "count", n);
		c->high = field(saved, "high", n);
		c->level = field(saved, "level", n);
		PART_CHECK(!(control(&f, n) & ~(nchan(&f) == 6 ? 0xffefU : 0x2ffefU)), "C01");
		PART_CHECK(field(saved, "hpoint", n) < 16384 && field(saved, "duty", n) < 524288, "C01");
		PART_CHECK(c->new <= 1 && c->sel < 4 && c->on <= 1 && c->h < 16384 && c->now < 524288, "C01");
		PART_CHECK(c->fade <= 1 && c->cycles < 1024 && c->steps < 1024 && c->count < 1024, "C01");
		PART_CHECK(c->turn < 16 && c->high <= 1 && c->level <= 1, "C01");
		PART_CHECK(c->level == level(&f, n), "C02");
		PART_CHECK(c->fade ? c->cycles && c->steps : !c->cycles && !c->steps, "C04");
		PART_CHECK(!c->new || running(&f, control(&f, n) % 4), "C05");
	}
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 dividers[] = {0, 255, 256, 259, 396, 400, 512, 12500, 262143};
	static const uint32 bits[] = {0, 1, 5, 6, 7, 8, 13, 14, 15};
	static const uint32 duties[] = {0, 1, 15, 16, 32, 257, 512, 1024, 16000, 524287};
	static const uint32 offsets[] = {0xc0, 0xc4, 0xc8, 0xcc, 0xd0, 0xfc};
	const F *f = context;
	uint32 n = part_random(random, nchan(f));
	uint32 t = part_random(random, 4);
	uint32 choice = part_random(random, 100);
	uint32 v = part_random(random, UINT32_MAX);
	uint32 offset = 20 * n;

	if (choice < 17) {
		v &= 0x3001f;
		v |= 16;
		v |= 0x8000 | (v & 0x60);
	} else if (choice < 24) {
		offset += 4;
		v %= 80;
	} else if (choice < 32) {
		offset += 8;
		v = PART_PICK(random, duties);
	} else if (choice < 40) {
		offset += 12;
		v &= 0xc0700c1f;
	} else if (choice < 57) {
		offset = 0xa0 + 8 * t;
		uint32 divider = PART_PICK(random, dividers);
		uint32 resolution = PART_PICK(random, bits);

		v = (v & 0x3c00000) | (divider << 4) | resolution;
	} else if (choice < 65) {
		offset = 0xd0;
		v &= 0x80000003;
	} else if (choice < 74) {
		offset = PART_PICK(random, offsets);
	} else if (choice < 84) {
		return (PartEvent){READ, WORD(v % 64 * 4), 0};
	} else if (choice < 90) {
		return (PartEvent){SAMPLE, n, 0};
	} else if (choice < 95) {
		return (PartEvent){WRITE, ACCESS(v % 260, v % 9), v};
	} else {
		return (PartEvent){choice == 99 ? RESET : TICK, 0, 0};
	}
	return (PartEvent){WRITE, WORD(offset), v};
}

#define W(offset, value) {0, {WRITE, WORD(offset), value}, 0, NULL}
#define R(offset, value) {0, {READ, WORD(offset), 0}, value, ""}
#define BAD(op, offset, size) {0, {op, ACCESS(offset, size), 1}, -1, ""}
#define T(wait, interval, text) {wait, {TICK, 0, 0}, interval, text}
#define S(n, enabled, text) {0, {SAMPLE, n, 0}, enabled, text}
#define Z {0, {RESET, 0, 0}, 0, NULL}
#define TIMER(div, res) (0x2000000U | ((div) << 4) | (res))
#define FADE(inc, num, cycles, scale) (0x80000000U | ((inc) << 30) | ((num) << 20) | ((cycles) << 10) | (scale))

static PartStep f01[2][3 * 64 + 10];
static void registers(unsigned config)
{
	uint32 k = 0;

	f01[config][k++] = (PartStep)Z;
	f01[config][k++] = (PartStep)BAD(READ, -4, 4);
	f01[config][k++] = (PartStep)BAD(WRITE, 0x100, 4);
	f01[config][k++] = (PartStep)BAD(WRITE, 1, 4);
	f01[config][k++] = (PartStep)BAD(READ, 2, 4);
	f01[config][k++] = (PartStep)BAD(WRITE, 0, 0);
	f01[config][k++] = (PartStep)BAD(READ, 0, 1);
	f01[config][k++] = (PartStep)BAD(WRITE, 0, 2);
	f01[config][k++] = (PartStep)BAD(READ, 0, 3);
	f01[config][k++] = (PartStep)BAD(WRITE, 0, 8);
	for (uint32 i = 0; i < 64; i++) {
		f01[config][k++] = (PartStep)R(4 * i, PART_ANY);
	}
	for (uint32 i = 0; i < 64; i++) {
		f01[config][k++] = (PartStep)W(4 * i, UINT32_MAX);
		f01[config][k++] = (PartStep)R(4 * i, PART_ANY);
	}
	TEST_CHECK(k == PART_COUNT(f01[config]));
}

static const PartStep f03[] = {
	W(0xd0, 1), W(0xa0, TIMER(256, 6)), W(0, 20), T(128, 128, ""), S(0, 1, "p128 h0"),
	W(8, 16), W(0, 20), T(128, 2, "h0"), S(0, 1, "p128 h2"), T(2, 126, "l0"),
	W(8, 512), W(0, 20), T(126, 64, "h0"), S(0, 1, "p128 h64"), T(64, 64, "l0"),
	W(8, 1024), W(0, 20), T(64, 128, "h0"), S(0, 1, "p128 h128"),
	W(8, 2048), W(0, 20), T(128, 128, ""), S(0, 1, "p128 h128"),
	W(8, 0), W(0, 20), T(128, 128, "l0"),
	W(4, 32), W(8, 16), W(0, 20), T(128, 64, ""), T(64, 2, "h0"), T(2, 62, "l0"),
	W(4, 73), W(0, 20), T(62, 128, ""), S(0, 1, "p128 h0"),
	W(4, 60), W(8, 512), W(0, 20), T(128, 120, ""), S(0, 1, "p128 h8"), T(120, 8, "h0"),
	W(0, 16), T(8, -1, "l0"), S(0, 0, "p0 h0")
};

static PartStep f04[3][4 + 3 * 16];

static void fractions(void)
{
	static const uint32 fractions[] = {1, 5, 15};

	for (uint32 i = 0; i < 3; i++) {
		uint32 k = 0;

		f04[i][k++] = (PartStep)W(0xd0, 1);
		f04[i][k++] = (PartStep)W(0xa0, TIMER(256, 6));
		f04[i][k++] = (PartStep)W(8, 16 + fractions[i]);
		f04[i][k++] = (PartStep)W(0, 20);
		uint32 wait = 128;

		for (uint32 j = 0; j < 16; j++) {
			uint32 high = j < fractions[i] ? 4 : 2;

			f04[i][k++] = (PartStep)T(wait, high, "h0");
			f04[i][k++] = (PartStep)S(0, 1, high == 4 ? "p128 h4" : "p128 h2");
			f04[i][k++] = (PartStep)T(high, 128 - high, "l0");
			wait = 128 - high;
		}
	}
}

static const PartStep f05[] = {
	W(0xd0, 1), W(0xa0, TIMER(256, 6)), W(0xa8, TIMER(512, 6)),
	W(8, 512), W(0, 20), T(128, 64, "h0"), W(4, 16), W(8, 256), W(0, 1),
	T(64, 64, "l0"), T(64, 64, "h0"), R(16, 512), S(0, 1, "p128 h64"),
	W(0, 21), T(64, 64, "l0"), T(64, 128, "h0 l0"), R(16, 256), S(0, 1, "p256 h64"),
	T(128, 64, ""), T(64, 64, "h0"), T(64, 128, "l0"), W(0, 17), T(128, -1, ""), S(0, 0, "p0 h0")
};

static const PartStep f06[] = {
	W(0, 8), W(4, 2), W(8, 33), W(0, 20), R(16, 33), S(0, 0, "p0 h0"),
	W(0xa0, TIMER(256, 6)), W(0xd0, 1), T(4, 6, "h0"), W(0xa0, 0x400000),
	W(0, 24), T(10, -1, ""), R(0xa4, 2), W(0, 0), W(0, 8), Z
};

static const PartStep f07[] = {
	W(0xd0, 1), W(0xa0, TIMER(256, 6)), W(0xc8, 16), W(8, 160), W(12, FADE(1, 3, 2, 5)),
	W(0, 20), T(128, 20, "h0"), R(16, 160), T(128, 20, "l0 h0"), R(16, 160),
	T(128, 30, "l0 h0"), R(16, 240), T(128, 30, "l0 h0"), R(16, 240),
	T(128, 40, "l0 h0"), R(16, 320), T(128, 40, "l0 h0"), R(16, 320),
	T(128, 50, "l0 h0 i1"), R(16, 400), R(12, 0x40300805), W(0xcc, 16),
	W(8, 80), W(12, FADE(0, 3, 0, 5)), W(0, 20), T(128, 10, "l0 h0"),
	T(128, 128, "l0"), R(16, 0), T(128, 128, "h0"), R(16, 524208),
	W(12, FADE(1, 2, 1, 1)), W(8, 16), W(0, 20), T(128, 2, ""), R(16, 16),
	W(12, FADE(1, 0, 1, 1)), W(0, 20), T(128, 2, "l0 h0 i1"), R(16, 16), R(0xc4, 16), Z
};

static const PartStep f08[] = {
	W(0xd0, 1), W(0xa0, TIMER(259, 6)), W(8, 512), W(0, 20),
	T(130, 65, "h0"), W(0xa0, TIMER(512, 6)), S(0, 1, "p129 h64"),
	T(65, 64, "l0"), T(64, 128, "h0"), S(0, 1, "p256 h128"),
	W(0xa0, TIMER(0, 6)), T(256, -1, "l0"), S(0, 0, "p0 h0")
};

static const PartStep f09[] = {
	W(0xd0, 1), W(0xa0, TIMER(256, 6)), T(21, 107, ""), R(0xa4, 10),
	W(0xa0, 0x400000), T(7, -1, ""), R(0xa4, 10), W(0xa0, 0), T(2, 106, ""), R(0xa4, 11),
	W(0xd0, 0), T(20, -1, ""), R(0xa4, 11), W(0xd0, 3), T(4, 208, ""), R(0xa4, 12),
	W(0xa0, 0x800000), R(0xa4, 0), W(0xa0, 0), T(4, 252, ""), R(0xa4, 1),
	W(0xa0, TIMER(256, 6)), W(0, 20), W(0xa0, 0x400002), W(0xa0, TIMER(256, 1) | 0x400000),
	W(0xa0, 0), T(0, 4, ""), R(0xa4, 1), W(0xd0, 2), T(1, 9, ""), R(0xa4, 1)
};

static const PartStep f10[] = {
	W(0xd0, 1), W(0xa0, TIMER(256, 6)), W(0, 0x8000), T(128, 128, ""),
	R(0xc0, 0x401), W(0xc0, 0x401), W(0, 0x8080), T(512, 128, ""), R(0xc0, 1),
	T(128, 128, ""), R(0xc0, 0x401), W(0xcc, 0x401), T(256, 128, ""),
	W(0, 0x18080), T(512, 128, ""), R(0xc0, 1), T(128, 128, ""), R(0xc0, 0x401),
	W(0xc8, 0x400), R(0xc4, 0x400), W(0xcc, 0x400), W(0, 0), T(0, -1, "")
};

static const PartStep f11[] = {
	W(0xd0, 1), W(0xa0, TIMER(259, 6)), T(130, -1, ""),
	{160000000, {READ, WORD(0xa4), 0}, PART_ANY, ""},
	T(0, -1, ""), W(8, 512), W(0, 20), T(0, PART_ANY, ""), T(130, PART_ANY, "h0")
};

static const PartStep f12[] = {
	W(0xd0, 1), W(0xa0, TIMER(396, 5)), W(8, 256), W(0, 20),
	T(99, 50, ""), S(0, 1, "p99 h49"), T(50, 49, ""), T(49, 50, ""),
	W(0xa0, TIMER(400, 5)), T(99, 50, "h0"), T(50, 50, "l0"), S(0, 1, "p100 h50"),
	W(0xa0, TIMER(396, 5)), T(50, 50, ""), Z
};

static const PartStep f13[] = {
	W(0xd0, 1), W(0xa0, TIMER(256, 6)), W(0xa8, TIMER(512, 6)),
	W(8, 512), W(28, 256), W(0, 20), W(20, 20), T(128, 32, "h0 h1"),
	T(32, 32, "l1"), T(32, 64, "l0"), T(64, 32, "h0 h1"),
	W(20, 21), T(128, 64, "l1 l0 h0"), S(1, 1, "p256 h64"),
	T(128, 64, "l0 h0 h1"), T(64, 64, "l0 l1"), W(20, 20), T(64, 32, "h0 h1")
};

static const PartStep f14[] = {
	S(0, 0, "p0 h0"), S(8, -1, ""), W(0xd0, 1), W(0xa0, TIMER(500, 13)),
	W(8, 32768), W(0, 20), T(32000, 8000, "h0"), S(0, 1, "p32000 h8000"),
	W(0xd0, 3), W(0xa0, TIMER(12500, 14)), W(8, 131072), W(0, 20),
	T(64000, 1600000, "l0 h0"), S(0, 1, "p3200000 h1600000")
};

static const PartStep f15[] = {
	W(0xd0, 1), W(0xa0, TIMER(259, 6)), W(8, 512), W(0, 20), W(0xc8, 1),
	T(520, 63, "h0 i1 l0 h0 l0 h0 l0 h0"), R(0xa4, 0), W(0xcc, 1),
	{63, {WRITE, WORD(0xfc), 42}, 0, "l0"}, T(0, 65, ""),
	{65, {WRITE, WORD(0xc8), 0}, 0, "h0 i1 e0 i0 e0"}, Z
};

/* The six periods here are in quarter clocks, so each
 * expected edge is rounded independently from the original zero. */
static PartStep f02[6][2005];

static void drift(uint32 index, uint32 source, uint32 divider, uint32 bits, uint64 quarters)
{
	PartStep *steps = f02[index];
	uint32 length = 1U << bits;
	uint64 previous = 0;

	steps[0] = (PartStep)W(0xd0, source);
	steps[1] = (PartStep)W(0xa0, TIMER(divider, bits));
	steps[2] = (PartStep)W(8, length * 8);
	steps[3] = (PartStep)W(0, 20);
	for (uint32 j = 1; j <= 1000; j++) {
		uint64 rise = (j * quarters + 3) / 4;
		uint64 fall = ((2 * j + 1) * quarters + 7) / 8;
		uint64 next = ((j + 1) * quarters + 3) / 4;

		steps[2 * j + 2] = (PartStep)T(rise - previous, fall - rise, "h0");
		steps[2 * j + 3] = (PartStep)T(fall - rise, next - fall, "l0");
		previous = fall;
	}
	steps[2004] = (PartStep)S(0, 1, NULL);
}

static const PartStep f02_slow[] = {
	W(0xd0, 1), W(0xa0, TIMER(256, 1)), W(8, 16), W(0, 20),
	T(1, 1, ""), S(0, 0, "p0 h0"), T(1, 1, ""), W(0, 16), T(1, -1, "")
};

static const PartStep f10_s3[] = {
	W(140, 0x28013), W(0xd0, 1), W(0xb8, TIMER(256, 6)), W(0xc8, 0x80000),
	T(128, 128, "i1"), R(0xc0, 0x80008), R(0xc4, 0x80000), W(0xcc, 0x80000),
	W(152, 0x80000000), W(140, 0x8013), T(128, 128, "i1"), R(0xc0, 0x80808)
};

static const PartStep f13_idle[] = {
	W(0xd0, 1), W(0xa0, TIMER(256, 6)), W(0xa8, TIMER(512, 6)),
	T(256, -1, ""), W(0, 21), T(0, 128, ""), T(128, 128, ""), R(0xa4, 0),
	W(0, 20), T(128, 128, ""), W(0, 21), T(128, 128, ""), W(0xa8, 0x400000),
	W(0, 20), W(0xa0, 0x400000), T(0, -1, "")
};

static PartStep all[2][96];

static void all_channels(unsigned config)
{
	PartStep *steps = all[config];
	uint32 k = 0;

	for (uint32 n = 0; n < channels(config); n++) {
		steps[k++] = (PartStep)W(20 * n, 16 | (n % 4));
	}
	steps[k++] = (PartStep)W(0xd0, 1);
	for (uint32 t = 0; t < 4; t++) {
		steps[k++] = (PartStep)W(0xa0 + t * 8, TIMER(259, 6));
	}
	for (uint32 n = 0; n < channels(config); n++) {
		steps[k++] = (PartStep)W(20 * n + 4, 3);
		steps[k++] = (PartStep)W(20 * n + 8, 257);
		steps[k++] = (PartStep)W(20 * n + 12, FADE(1, 3, 2, 1));
		steps[k++] = (PartStep)W(20 * n, 0x8034 | (n % 4));
	}
	steps[k++] = (PartStep)T(130, 6, NULL);
	steps[k++] = (PartStep)T(6, 34, NULL);
	steps[k++] = (PartStep)T(34, 89, NULL);
	steps[k++] = (PartStep)T(89, 7, NULL);
	steps[k++] = (PartStep)R(0xc0, config == C3 ? 0xfc0f : 0xff00f);
	steps[k++] = (PartStep)T(7, 32, NULL);
	for (uint32 t = 0; t < 4; t++) {
		steps[k++] = (PartStep)W(0xa0 + t * 8, TIMER(512, 6));
	}
	for (uint32 n = 0; n < channels(config); n++) {
		steps[k++] = (PartStep)W(20 * n, 0x8034 | (n % 4));
	}
	steps[k++] = (PartStep)T(32, 91, NULL);
	steps[k++] = (PartStep)T(91, 12, NULL);
	steps[k++] = (PartStep)T(12, 68, NULL);
	for (uint32 t = 0; t < 4; t++) {
		steps[k++] = (PartStep)W(0xa0 + t * 8, 0x400000);
	}
	for (uint32 t = 0; t < 4; t++) {
		steps[k++] = (PartStep)R(0xa4 + t * 8, 3);
	}
	for (uint32 t = 0; t < 4; t++) {
		steps[k++] = (PartStep)W(0xa0 + t * 8, 0);
	}
	for (uint32 n = 0; n < channels(config); n++) {
		steps[k++] = (PartStep)W(20 * n, 0x8024 | (n % 4));
	}
	while (k < PART_COUNT(all[config])) {
		steps[k++] = (PartStep)T(256, PART_ANY, NULL);
	}
}

static std_bool pulse(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->ch[0].on && f->ch[0].high && running(f, f->ch[0].sel);
}

static std_bool fading(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->ch[0].fade && f->ch[0].cycles == 1 && f->ch[0].steps > 1;
}

static std_bool waiting(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->ch[0].new && f->timers[0].pending;
}

static std_bool stopped(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->timers[0].stood != 0;
}

static std_bool fraction(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->timers[0].rest != 0;
}

static std_bool high_irq(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->irq;
}

static std_bool turning(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)last;
	(void)clock;
	return f->ch[0].now % 16 && f->ch[0].turn == 8;
}

static std_bool always(const void *context)
{
	(void)context;
	return TRUE;
}

static std_bool off(const void *context)
{
	const F *f = context;

	return !running(f, 0) && !f->ch[0].level && !f->irq && !f->ch[0].fade && control(f, 0) % 4 == 0;
}

static std_bool active(const void *context)
{
	return running(context, 0);
}

static std_bool fading_now(const void *context)
{
	const F *f = context;

	return f->ch[0].fade;
}

static void reentrant(void)
{
	World *w = open_world(C3, FALSE);
	const AthrillDeviceMmioOps *mmio = model(C3)->mmio;
	AthrillDeviceTickResult result;
	uint64 value;

	TEST_CHECK(!mmio->write(w->ledc, BASE + 0xd0, 4, 1));
	TEST_CHECK(!mmio->write(w->ledc, BASE + 0xa0, 4, TIMER(256, 6)));
	TEST_CHECK(!mmio->write(w->ledc, BASE + 0xc8, 4, 1));
	TEST_CHECK(!mmio->write(w->ledc, BASE + 8, 4, 512));
	TEST_CHECK(!mmio->write(w->ledc, BASE + 28, 4, 256));
	TEST_CHECK(!mmio->write(w->ledc, BASE, 4, 20));
	TEST_CHECK(!mmio->write(w->ledc, BASE + 20, 4, 20));
	w->clock = 128;
	w->reenter = TRUE;
	TEST_CHECK(!model(C3)->tick(w->ledc, w->clock, &result) && !w->reenter);
	TEST_CHECK(!mmio->read(w->ledc, BASE + 0xfc, 4, &value) && value == 42);
	TEST_CHECK(result.next_event_interval == 32);
	close_world(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 2, 11, 64, 129, 4096};
	static const PartStep begin[] = {
		W(0xd0, 1), W(0xa0, TIMER(259, 6)), W(0xa8, TIMER(512, 6)), W(0xb0, TIMER(256, 7)),
		W(0xb8, TIMER(256, 6)), W(0xc8, 0xfffff), W(8, 257), W(12, FADE(1, 3, 2, 5)),
		W(0, 0x8094), W(28, 512), W(20, 21), W(40, 0x8012), W(60, 0x8013)
	};
	static const char *const each[] = {
		"tconf", "res", "div", "tnew", "start", "rest", "cursor", "stood", "conf0", "hpoint", "duty",
		"conf1", "new", "sel", "on", "h", "now", "fade", "cycles", "steps", "turn", "count", "high", "level", NULL
	};
	static const PartScript scripts[] = {
		PART_SCRIPT("F01 C3", C3, f01[C3]), PART_SCRIPT("F01 S3", S3, f01[S3]),
		PART_SLOW_SCRIPT("F02 APB 160", C3, f02[0]), PART_SLOW_SCRIPT("F02 APB 240", S3_FAST, f02[1]),
		PART_SLOW_SCRIPT("F02 crystal 160", S3, f02[2]), PART_SLOW_SCRIPT("F02 crystal 240", C3_FAST, f02[3]),
		PART_SLOW_SCRIPT("F02 fraction 160", C3, f02[4]), PART_SLOW_SCRIPT("F02 fraction 240", S3_FAST, f02[5]),
		PART_SCRIPT("F03", C3, f03), PART_SCRIPT("F04 1", C3, f04[0]),
		PART_SCRIPT("F04 5", S3, f04[1]), PART_SCRIPT("F04 15", C3, f04[2]),
		PART_SCRIPT("F05", S3, f05), PART_SCRIPT("F06", C3, f06), PART_SCRIPT("F07", S3, f07),
		PART_SCRIPT("F08", C3, f08), PART_SCRIPT("F09", S3, f09), PART_SCRIPT("F10 C3", C3, f10),
		PART_SCRIPT("F10 S3", S3, f10_s3), PART_SCRIPT("F11", C3, f11), PART_SCRIPT("F12", S3, f12),
		PART_SCRIPT("F13", C3, f13), PART_SCRIPT("F13 idle", S3, f13_idle),
		PART_SCRIPT("F14", C3, f14), PART_SCRIPT("F14 below one clock", SLOW, f02_slow),
		PART_SCRIPT("F15", S3, f15), PART_SCRIPT("All channels C3", C3, all[C3]),
		PART_SCRIPT("All channels S3", S3, all[S3])
	};
	static const PartMoment moments[] = {
		{"In a pulse", pulse}, {"Fading", fading}, {"Waiting for overflow", waiting},
		{"Stopped at a count", stopped}, {"Fractional start", fraction},
		{"Interrupt high", high_irq}, {"Middle of sixteen", turning}
	};
	static const PartBad bad[] = {
		{"C01", "conf0[0]", 16, always}, {"C01", "sel[0]", 4, always},
		{"C01", "res[0]", 16, always}, {"C01", "turn[0]", 16, always},
		{"C02", "irq", 1, off}, {"C02", "level[0]", 1, off},
		{"C03", "rest[0]", UINT64_MAX, active}, {"C03", "stood[0]", 1, active},
		{"C03", "start[0]", 1, off}, {"C03", "cursor[0]", 16383, off},
		{"C04", "steps[0]", 0, fading_now}, {"C04", "cycles[0]", 1, off},
		{"C05", "new[0]", 1, off}, {"C05", "tnew[0]", 1, off}
	};
	static const PartNeedless needless[] = {
		{"limit raw", "only interrupt bits are tested"}, {"limit ena", "only interrupt bits are tested"},
		{"limit conf", "the clock index uses only two bits"}, {"limit tconf", "only individual bits are used"},
		{"limit res", "the running test checks the shift"}, {"limit div", "a wider divider only slows the timer"},
		{"limit cursor", "the period bounds the search"}, {"limit stood", "the count is checked at restart"},
		{"limit conf0", "the timer index uses only two bits"}, {"limit hpoint", "only compared with counts"},
		{"limit duty", "the comparator uses unsigned arithmetic"}, {"limit h", "only compared with counts"},
		{"limit now", "the comparator uses unsigned arithmetic"}, {"limit cycles", "only counts down"},
		{"limit steps", "only counts down"}, {"limit turn", "the next turn wraps at sixteen"},
		{"limit count", "the next count wraps at 1024"},
		{"refuse reserved LEDC channel bits", "reserved bits affect readback"},
		{"refuse reserved LEDC clock bits", "reserved bits affect readback"},
		{"refuse LEDC interrupt disagrees with status", "the interrupt could be lost"},
		{"refuse LEDC line disagrees with channel", "the pin could hold the wrong level"},
		{"refuse invalid running LEDC timer", "the first deadline is checked before advancing"},
		{"refuse invalid stopped LEDC timer", "the timer restarts from a bounded count"},
		{"refuse invalid LEDC fade", "a broken fade could miss a step"},
		{"refuse LEDC channel waits for stopped timer", "a transfer could be missed"}
	};
	const PartCheck check = {
		.name = "esp32-ledc", .state = model(C3)->state, .configs = 4, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad),
		.each = each, .needless = needless, .needless_count = PART_COUNT(needless), .more = reentrant,
		.runs = 12, .steps = 180, .broken = 400
	};

	TEST_CHECK(model(C3)->state->fields == model(S3)->state->fields);
	registers(C3);
	registers(S3);
	all_channels(C3);
	all_channels(S3);
	fractions();
	drift(0, 1, 500, 13, 128000);
	drift(1, 1, 500, 13, 192000);
	drift(2, 3, 12500, 14, 12800000);
	drift(3, 3, 12500, 14, 19200000);
	drift(4, 1, 259, 6, 518);
	drift(5, 1, 259, 6, 777);
	return part_check_main(&check, argc, argv);
}
