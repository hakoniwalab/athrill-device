/* SPDX-License-Identifier: MIT */
/* A pressure chip on I2C: registers chosen by a first byte, measurements that take time, raw values with coefficients. */
/* Shaped by one part so far. */
#ifndef ATHRILL_PRESSURE_IMPL_H
#define ATHRILL_PRESSURE_IMPL_H

#include "athrill_device_if.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { ATHRILL_PRESSURE_REGS = 128, ATHRILL_PRESSURE_BYTES = 21, ATHRILL_PRESSURE_RAW = 0xffffff };
enum { ATHRILL_PRESSURE_SLEEP, ATHRILL_PRESSURE_ONCE, ATHRILL_PRESSURE_ONCE_TOO, ATHRILL_PRESSURE_AGAIN };

typedef struct {
	uint32 id, revision, error, status, data, power, times, rate, filter, checksum, coefficients, command;
	uint32 command_ready, pressure_ready, temperature_ready, command_error, setting_error;
	uint32 pressure_on, temperature_on, mode, pressure_times, temperature_times;
	uint32 most_times, most_rate, start_us, sample_us, period_us, restart;
	sint32 least_degrees, most_degrees;
	sint32 t1, t2, t3, p1, p2, p3, p4, p5, p6, p7, p8, p9, p10, p11;
	uint32 reset[ATHRILL_PRESSURE_REGS], keep[ATHRILL_PRESSURE_REGS], refuse[ATHRILL_PRESSURE_REGS];
} AthrillPressureLayout;

typedef struct {
	const AthrillPressureLayout *layout;
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceNode *node;
	AthrillDeviceValueSource source;
	uint8 coefficients[ATHRILL_PRESSURE_BYTES];
	uint8 checksum;
	uint8 regs[ATHRILL_PRESSURE_REGS];
	uint8 pointer;
	std_bool address_next;
	uint8 ready, error;		/* the bits of the status and of the error register */
	uint8 shown[6];			/* pressure, temperature: the lowest byte first */
	std_bool measuring;
	uint64 ready_at;
	uint8 measured[6];		/* shown from ready_at on */
} AthrillPressure;

/* In 1/65536 degrees. The coefficients and the limits of a table keep all of this within 64 bits. */
static inline long long athrill_pressure_degrees(const AthrillPressureLayout *l, uint32 raw)
{
	long long d = (long long)raw - 256LL * l->t1;
	return (l->t2 * d * 262144 + l->t3 * (d * d)) / 4294967296LL;
}

/* In 1/100 Pa: a cubic of the raw value, whose first two coefficients are cubics of the temperature. */
static inline long long athrill_pressure_pascals(const AthrillPressureLayout *l, long long t, uint32 raw)
{
	long long r = raw, t2 = t * t, t3 = t2 / 64 * t / 256;
	long long offset = l->p5 * (1LL << 47) + l->p6 * t * (1LL << 22) + l->p7 * t2 * 16 + l->p8 * t3 / 32;
	long long slope = (l->p1 - 16384) * (1LL << 46) + (l->p2 - 16384) * t * (1LL << 21) + l->p3 * t2 * 4 + l->p4 * t3 / 32;
	long long square = (l->p10 * t + l->p9 * 65536LL) * r / 8192 * r / 512;
	long long cube = l->p11 * (r * r) / 65536 * r / 128;
	return (offset / 4 + slope / (1LL << 24) * r + square + cube) / (1LL << 20) * 25 / (1LL << 20);
}

/* The lowest raw value that gives at least what is wanted. */
static inline uint32 athrill_pressure_search(const AthrillPressureLayout *l, std_bool pressure, long long t, long long wanted)
{
	uint32 low = 0, high = ATHRILL_PRESSURE_RAW;
	while (low < high) {
		uint32 middle = (low + high) / 2U;
		long long found = pressure ? athrill_pressure_pascals(l, t, middle) : athrill_pressure_degrees(l, middle);
		if (found < wanted) {
			low = middle + 1U;
		} else {
			high = middle;
		}
	}
	return low;
}

static inline void athrill_pressure_take(const AthrillPressure *c, uint8 *bytes)
{
	const AthrillPressureLayout *l = c->layout;
	static const AthrillDeviceSensorSample usual = { .pressure_hpa = 1013.25F, .temperature_c = 20.0F };
	AthrillDeviceSensorSample sample = usual;
	double degrees;
	uint32 raw[2];
	if (c->source.ops && c->source.ops->sensor_sample(c->source.instance, &sample)) {
		sample = usual;
	}
	degrees = fmin(fmax((double)sample.temperature_c, l->least_degrees), l->most_degrees);
	raw[1] = athrill_pressure_search(l, FALSE, 0, llround(degrees * 65536.0));
	raw[0] = athrill_pressure_search(l, TRUE, athrill_pressure_degrees(l, raw[1]),
		llround((double)sample.pressure_hpa * 10000.0));
	for (uint32 n = 0; n < 6U; n++) {
		bytes[n] = (uint8)(raw[n / 3U] >> (n % 3U * 8U));
	}
}

static inline uint32 athrill_pressure_field(const AthrillPressure *c, uint32 at, uint32 mask)
{
	return (c->regs[at] & mask) / (mask & (0U - mask));
}

static inline uint64 athrill_pressure_clocks(const AthrillPressure *c, uint64 us)
{
	return c->ops->time_frequency_hz(c->target) * us / 1000000U;
}

static inline uint64 athrill_pressure_length(const AthrillPressure *c)
{
	const AthrillPressureLayout *l = c->layout;
	uint64 us = l->start_us;
	if (c->regs[l->power] & l->pressure_on) {
		us += (uint64)l->sample_us << athrill_pressure_field(c, l->times, l->pressure_times);
	}
	if (c->regs[l->power] & l->temperature_on) {
		us += (uint64)l->sample_us << athrill_pressure_field(c, l->times, l->temperature_times);
	}
	return us;
}

static inline uint64 athrill_pressure_period(const AthrillPressure *c)
{
	return (uint64)c->layout->period_us << c->regs[c->layout->rate];
}

static inline void athrill_pressure_begin(AthrillPressure *c)
{
	const AthrillPressureLayout *l = c->layout;
	uint32 mode = athrill_pressure_field(c, l->power, l->mode);
	c->measuring = FALSE;
	if (mode == ATHRILL_PRESSURE_SLEEP) {
		return;
	}
	if (athrill_pressure_field(c, l->times, l->pressure_times) > l->most_times ||
	    athrill_pressure_field(c, l->times, l->temperature_times) > l->most_times ||
	    (mode == ATHRILL_PRESSURE_AGAIN &&
	     (c->regs[l->rate] > l->most_rate || athrill_pressure_length(c) > athrill_pressure_period(c)))) {
		c->error |= (uint8)l->setting_error;
		return;
	}
	athrill_pressure_take(c, c->measured);
	c->ready_at = c->ops->time_now(c->target) + athrill_pressure_clocks(c, athrill_pressure_length(c));
	c->measuring = TRUE;
}

static inline void athrill_pressure_show(AthrillPressure *c, uint32 on, uint32 ready, uint32 first)
{
	if (c->regs[c->layout->power] & on) {
		memcpy(&c->shown[first], &c->measured[first], 3U);
		c->ready |= (uint8)ready;
	}
}

/* Without a tick: what a finished measurement gives is put in place before the next access. */
static inline void athrill_pressure_finish(AthrillPressure *c)
{
	const AthrillPressureLayout *l = c->layout;
	uint64 now = c->ops->time_now(c->target);
	if (!c->measuring || now < c->ready_at) {
		return;
	}
	if (athrill_pressure_field(c, l->power, l->mode) == ATHRILL_PRESSURE_AGAIN) {
		uint64 period = athrill_pressure_clocks(c, athrill_pressure_period(c));
		c->ready_at += ((now - c->ready_at) / period + 1U) * period;
		athrill_pressure_take(c, c->measured);	/* of the last one that is over */
	} else {
		c->measuring = FALSE;
		c->regs[l->power] &= (uint8)~l->mode;
	}
	athrill_pressure_show(c, l->pressure_on, l->pressure_ready, 0U);
	athrill_pressure_show(c, l->temperature_on, l->temperature_ready, 3U);
}

static inline void athrill_pressure_clear(AthrillPressure *c)
{
	for (uint32 n = 0; n < ATHRILL_PRESSURE_REGS; n++) {
		c->regs[n] = (uint8)c->layout->reset[n];
	}
	memset(c->shown, 0, sizeof(c->shown));
	c->ready = 0;
	c->error = 0;
	c->measuring = FALSE;
}

static inline void athrill_pressure_store(AthrillPressure *c, uint8 value)
{
	const AthrillPressureLayout *l = c->layout;
	uint32 at = c->pointer;
	athrill_pressure_finish(c);
	if (at == l->command) {
		if (value == l->restart) {
			athrill_pressure_clear(c);
		} else {
			c->error |= (uint8)l->command_error;
		}
		return;
	}
	if (at >= ATHRILL_PRESSURE_REGS || !(l->keep[at] | l->refuse[at]) || (value & l->refuse[at])) {
		fprintf(stderr, "%s: 0x%02x in register 0x%02x is not supported\n", c->node->path ? c->node->path : "", value, at);
		return;
	}
	c->regs[at] = value & (uint8)l->keep[at];
	if (at == l->power || ((at == l->times || at == l->rate) &&
	    athrill_pressure_field(c, l->power, l->mode) == ATHRILL_PRESSURE_AGAIN)) {
		athrill_pressure_begin(c);
	}
}

static inline uint8 athrill_pressure_load(AthrillPressure *c, uint32 at)
{
	const AthrillPressureLayout *l = c->layout;
	uint8 value;
	athrill_pressure_finish(c);
	if (at - l->data < sizeof(c->shown)) {
		c->ready &= (uint8)~(at - l->data < 3U ? l->pressure_ready : l->temperature_ready);
		return c->shown[at - l->data];
	}
	if (at - l->coefficients < ATHRILL_PRESSURE_BYTES) {
		return c->coefficients[at - l->coefficients];
	}
	if (at == l->status) {
		return (uint8)(c->ready | l->command_ready);
	}
	if (at == l->error) {
		value = c->error;
		c->error = 0;
		return value;
	}
	if (at == l->checksum) {
		return c->checksum;
	}
	return at < ATHRILL_PRESSURE_REGS ? c->regs[at] : 0U;
}

static inline std_bool athrill_pressure_start(AthrillPressure *c, std_bool read)
{
	c->address_next = !read;
	return TRUE;
}

/* A register and its value, and then the next register. */
static inline void athrill_pressure_write_byte(AthrillPressure *c, uint8 data)
{
	if (c->address_next) {
		c->pointer = data;
	} else {
		athrill_pressure_store(c, data);
	}
	c->address_next = !c->address_next;
}

static inline uint8 athrill_pressure_read_byte(AthrillPressure *c)
{
	return athrill_pressure_load(c, c->pointer++);
}

static inline void athrill_pressure_stop(AthrillPressure *c)
{
	(void)c;
}

static inline sint32 athrill_pressure_transfer(AthrillPressure *c, AthrillDeviceI2cMessage *messages, uint32 count)
{
	if (!messages && count) {
		return -1;
	}
	for (uint32 i = 0; i < count; i++) {
		AthrillDeviceI2cMessage *m = &messages[i];
		if (m->size && !m->data) {
			return -1;
		}
		(void)athrill_pressure_start(c, m->read);
		for (uint32 n = 0; n < m->size; n++) {
			if (m->read) {
				m->data[n] = athrill_pressure_read_byte(c);
			} else {
				athrill_pressure_write_byte(c, m->data[n]);
			}
		}
	}
	return 0;
}

static inline void athrill_pressure_place(uint8 **to, sint32 value, uint32 bytes)
{
	for (uint32 n = 0; n < bytes; n++) {
		*(*to)++ = (uint8)((uint32)value >> (n * 8U));
	}
}

/* The coefficients as a driver reads them, and the CRC-8 (0x1d, from 0xff, inverted) over them. */
static inline void athrill_pressure_describe(AthrillPressure *c)
{
	const AthrillPressureLayout *l = c->layout;
	const sint32 values[14] = { l->t1, l->t2, l->t3, l->p1, l->p2, l->p3, l->p4, l->p5, l->p6, l->p7, l->p8, l->p9, l->p10, l->p11 };
	static const uint8 sizes[14] = { 2, 2, 1, 2, 2, 1, 1, 2, 2, 1, 1, 2, 1, 1 };
	uint8 *to = c->coefficients;
	uint32 crc = 0xffU;
	for (uint32 n = 0; n < 14U; n++) {
		athrill_pressure_place(&to, values[n], sizes[n]);
	}
	for (uint32 n = 0; n < ATHRILL_PRESSURE_BYTES; n++) {
		crc ^= c->coefficients[n];
		for (uint32 bit = 0; bit < 8U; bit++) {
			crc = (crc << 1) ^ (crc & 0x80U ? 0x11dU : 0U);
		}
	}
	c->checksum = (uint8)~crc;
}

static inline sint32 athrill_pressure_create(const AthrillDeviceCreateArgs *args, void **instance, size_t size,
	const AthrillPressureLayout *layout)
{
	AthrillPressure *c;
	if (!args->target_ops || !args->target_ops->time_now || !args->target_ops->time_frequency_hz) {
		return -1;
	}
	c = calloc(1U, size);
	if (!c) {
		return -1;
	}
	c->layout = layout;
	c->ops = args->target_ops;
	c->target = args->target;
	c->node = args->node;
	athrill_pressure_describe(c);
	*instance = c;
	return 0;
}

static inline sint32 athrill_pressure_connect(AthrillPressure *c, const AthrillDeviceConnectArgs *args)
{
	return athrill_device_connect_value_source(c->node, args, &c->source);
}

static inline sint32 athrill_pressure_reset(AthrillPressure *c)
{
	athrill_pressure_clear(c);
	c->pointer = 0;
	c->address_next = FALSE;
	return 0;
}

static inline sint32 athrill_pressure_tick(AthrillPressure *c, uint64 cycle, AthrillDeviceTickResult *result)
{
	(void)c;
	(void)cycle;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	result->can_skip = TRUE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	return 0;
}

static inline void athrill_pressure_state_arrays(AthrillPressure *c, const AthrillStateIo *io)
{
	const AthrillPressureLayout *l = c->layout;
	uint32 rate = 0, mode = ATHRILL_PRESSURE_SLEEP;
	uint8 ready, error;
	for (uint32 n = 0; n < ATHRILL_PRESSURE_REGS; n++) {
		if (l->keep[n]) {
			uint8 kept = ATHRILL_STATE_U8(io, c, regs[n], UINT8_MAX);
			rate = n == l->rate ? kept : rate;
			mode = n == l->power ? kept & l->mode : mode;
			if (kept & ~l->keep[n]) {
				io->refuse(io->context, "Invalid register");
			}
		}
	}
	ATHRILL_STATE_U8(io, c, pointer, UINT8_MAX);
	ATHRILL_STATE_BOOL(io, c, address_next);
	ready = ATHRILL_STATE_U8(io, c, ready, UINT8_MAX);
	error = ATHRILL_STATE_U8(io, c, error, UINT8_MAX);
	if ((ready & ~(l->pressure_ready | l->temperature_ready)) || (error & ~(l->command_error | l->setting_error))) {
		io->refuse(io->context, "Invalid flags");
	}
	ATHRILL_STATE_BYTES(io, c, shown);
	if (ATHRILL_STATE_BOOL(io, c, measuring)) {
		ATHRILL_STATE_U64(io, c, ready_at);
		ATHRILL_STATE_BYTES(io, c, measured);
		if ((rate > l->most_rate && mode == l->mode) || mode == ATHRILL_PRESSURE_SLEEP) {
			io->refuse(io->context, "Nothing can be measured");
		}
	}
}

#endif
