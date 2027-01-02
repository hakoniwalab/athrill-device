/* SPDX-License-Identifier: MIT */
/* An accelerometer, a gyroscope or both on SPI: registers of a byte, samples at the rate that the registers ask for,
 * a FIFO of samples, and an interrupt pin that follows it. What a chip has is in its AthrillImuLayout.
 * A sample is worked out for its own time, when somebody looks: a tick takes none. */
#ifndef ATHRILL_IMU_IMPL_H
#define ATHRILL_IMU_IMPL_H

#include "models.h"
#include "athrill_part.h"
#include "chip_rates.h"
#include "imu_filter.h"
#include "mount_rotation.h"
#include "tick_request.h"

#include <stdlib.h>
#include <string.h>

enum { ATHRILL_IMU_REGS = 128, ATHRILL_IMU_SENSORS = 2, ATHRILL_IMU_AXES = 6, ATHRILL_IMU_ROOM = 2048 };
enum { ATHRILL_IMU_COMMAND, ATHRILL_IMU_GAP, ATHRILL_IMU_DATA };
enum { ATHRILL_IMU_NOT_ENDED, ATHRILL_IMU_ENDED, ATHRILL_IMU_END_SAID };
/* What a byte of an answer is: itself below 0x100, else one of these and a place. */
enum { ATHRILL_IMU_SAMPLE = 0x100, ATHRILL_IMU_SHOWN = 0x200, ATHRILL_IMU_LOST = 0x300, ATHRILL_IMU_PLACE = 0xff };
/* What writing a register also does. */
enum { ATHRILL_IMU_RESTARTS = 1, ATHRILL_IMU_EMPTIES = 2 };
enum { ATHRILL_IMU_RESET_ALL = 1, ATHRILL_IMU_EMPTY_FIFO = 2 };
/* What the chip puts into bits of a register. */
enum {
	ATHRILL_IMU_READY, ATHRILL_IMU_ERROR, ATHRILL_IMU_ENOUGH, ATHRILL_IMU_ANY_LOST, ATHRILL_IMU_COUNT,
	ATHRILL_IMU_LENGTH_LOW, ATHRILL_IMU_LENGTH_HIGH, ATHRILL_IMU_EMPTY, ATHRILL_IMU_FLAGS
};

typedef struct { uint8 at, mask; } AthrillImuField;
typedef struct { uint8 at, mask, value; std_bool other; } AthrillImuIs;		/* other: anything but the value */
typedef struct { uint32 count; AthrillImuIs is[6]; } AthrillImuWhen;		/* all of them. True without any */
typedef struct { uint32 length; uint16 items[24]; } AthrillImuPiece;
typedef struct { uint8 at, value, does; } AthrillImuCommand;

typedef struct {
	uint32 kind;			/* ImuFilterKind */
	AthrillImuField rate, range, width, over;
	uint32 rate_mhz[32];		/* 0: this number cannot be set. So for the others */
	float32 counts[16];		/* for 1 g, or for 1 degree/s */
	float32 width_hz[16][32];	/* by over, then by width */
	AthrillImuWhen unfiltered;
	uint32 unfiltered_mhz;		/* 0: there is no such way */
} AthrillImuSensor;

typedef struct {
	const char *name;
	uint8 reset[ATHRILL_IMU_REGS], keep[ATHRILL_IMU_REGS], ones[ATHRILL_IMU_REGS], does[ATHRILL_IMU_REGS];
	uint16 supplies[ATHRILL_IMU_REGS];	/* a bit for each flag, whose place is in flags */
	uint8 flags[ATHRILL_IMU_FLAGS];
	uint16 shows[ATHRILL_IMU_REGS];		/* 0, or ATHRILL_IMU_SHOWN and a place */
	std_bool gap, sleeps, part_goes, quiet_while_read;
	uint8 fifo;
	uint32 sensor_count;			/* the last one gives the rate of the FIFO */
	AthrillImuSensor sensors[ATHRILL_IMU_SENSORS];
	AthrillImuWhen measures, stores, stops, never, pin, high, marks;
	AthrillImuCommand commands[2];
	AthrillImuPiece sample, lost, end, empty;
	uint32 room_stops, room_drops, most_lost;
	AthrillImuField mark_low, mark_high;
	std_bool mark_bytes;
	uint32 shown, time_at, time_hz, temperature_at, temperature_shift;
	float32 temperature_zero, temperature_counts;
	sint32 temperature_most;
} AthrillImuLayout;

typedef struct {
	const AthrillImuLayout *layout;
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	const AthrillDeviceNode *node;
	AthrillDeviceValueSource source;
	const AthrillDeviceSamplePeriodOps *period_ops;
	void *period_instance;
	AthrillDeviceGpioLine pin;
	AthrillMountRotation rotation;
	std_bool ideal;
	uint64 hz, step;		/* clocks in a second, and from one sample in the FIFO to the next */

	uint8 regs[ATHRILL_IMU_REGS];
	std_bool error;
	uint64 next;			/* when the next sample is there. 0: the chip does not measure */
	uint8 frames[ATHRILL_IMU_ROOM];
	uint32 head, count;		/* in samples */
	uint8 lost, phase, address, pos, ended;
	std_bool reading, spi, taken;
	uint8 shown[ATHRILL_IMU_SENSORS * ATHRILL_IMU_AXES + 5];
	uint64 told[ATHRILL_IMU_SENSORS];
	std_bool line;
	ImuFilterStream filter[ATHRILL_IMU_SENSORS];
} AthrillImu;

static inline uint64 athrill_imu_now(const AthrillImu *c) { return c->ops->time_now(c->target); }

static inline uint32 athrill_imu_field(const uint8 *regs, AthrillImuField f)
{
	return f.mask ? (uint32)(regs[f.at] & f.mask) / (uint32)(f.mask & (0U - f.mask)) : 0U;
}

static inline std_bool athrill_imu_holds(const AthrillImuWhen *when, const uint8 *regs)
{
	for (uint32 n = 0; n < when->count; n++) {
		const AthrillImuIs *is = &when->is[n];
		if (((regs[is->at] & is->mask) == is->value) == is->other) {
			return FALSE;
		}
	}
	return TRUE;
}

static inline uint32 athrill_imu_room(const AthrillImuLayout *l, const uint8 *regs)
{
	return athrill_imu_holds(&l->stops, regs) ? l->room_stops : l->room_drops;
}

static inline uint32 athrill_imu_bytes(const AthrillImuLayout *l) { return l->sensor_count * ATHRILL_IMU_AXES; }

static inline uint32 athrill_imu_place(const AthrillImu *c, uint32 n)
{
	const AthrillImuLayout *l = c->layout;
	uint32 slots = l->room_stops > l->room_drops ? l->room_stops : l->room_drops;
	return (c->head + n) % slots * athrill_imu_bytes(l);
}

static inline uint8 *athrill_imu_frame(AthrillImu *c, uint32 n) { return &c->frames[athrill_imu_place(c, n)]; }

static inline float32 athrill_imu_width(const AthrillImuSensor *s, const uint8 *regs)
{
	return s->width_hz[athrill_imu_field(regs, s->over)][athrill_imu_field(regs, s->width)];
}

static inline std_bool athrill_imu_unfiltered(const AthrillImuSensor *s, const uint8 *regs)
{
	return s->unfiltered_mhz && athrill_imu_holds(&s->unfiltered, regs);
}

static inline uint64 athrill_imu_rate(const AthrillImuSensor *s, const uint8 *regs)
{
	return athrill_imu_unfiltered(s, regs) ? s->unfiltered_mhz : s->rate_mhz[athrill_imu_field(regs, s->rate)];
}

static inline std_bool athrill_imu_settings_ok(const AthrillImuLayout *l, const uint8 *regs)
{
	for (uint32 n = 0; n < l->sensor_count; n++) {
		const AthrillImuSensor *s = &l->sensors[n];
		if (!s->rate_mhz[athrill_imu_field(regs, s->rate)] || s->counts[athrill_imu_field(regs, s->range)] <= 0.0F ||
		    athrill_imu_width(s, regs) <= 0.0F) {
			return FALSE;
		}
	}
	for (uint32 at = 0; at < ATHRILL_IMU_REGS; at++) {
		if (~regs[at] & l->ones[at]) {
			return FALSE;
		}
	}
	return !l->never.count || !athrill_imu_holds(&l->never, regs);
}

static inline void athrill_imu_set_up(AthrillImu *c, uint64 now)
{
	const AthrillImuLayout *l = c->layout;
	for (uint32 n = 0; n < l->sensor_count; n++) {
		const AthrillImuSensor *s = &l->sensors[n];
		uint8 order = athrill_imu_unfiltered(s, c->regs) ? 0U : 2U;
		float32 width = athrill_imu_width(s, c->regs);
		uint64 rate = athrill_imu_rate(s, c->regs);
		c->step = chip_rate_clocks(c->hz, rate);
		if (!c->step) {
			c->step = 1U;
		}
		imu_filter_configure(&c->filter[n], now, c->step, (float32)rate / 1000.0F, &order, &width, 1U);
	}
}

static inline void athrill_imu_start_over(AthrillImu *c, uint64 now)
{
	athrill_imu_set_up(c, now);
	c->next = athrill_imu_holds(&c->layout->measures, c->regs) ? now + c->step : 0U;
}

static inline void athrill_imu_empty(AthrillImu *c)
{
	c->head = c->count = 0U;
	c->lost = 0U;
}

static inline sint32 athrill_imu_rounded(float32 value, sint32 low, sint32 high)
{
	if (value >= (float32)high) {
		return high;
	}
	if (!(value > (float32)low)) {		/* also what is not a number */
		return low;
	}
	return (sint32)(value < 0.0F ? value - 0.5F : value + 0.5F);
}

/* x, y, z of each sensor, the low byte first. The source has forward, right, down; the chips have forward, left, up. */
static inline void athrill_imu_sample(AthrillImu *c, uint64 time, uint8 *to)
{
	const AthrillImuLayout *l = c->layout;
	for (uint32 n = 0; n < l->sensor_count; n++) {
		const AthrillImuSensor *s = &l->sensors[n];
		std_bool accel = s->kind == IMU_FILTER_ACCEL;
		float32 body[3], axes[3], scale = s->counts[athrill_imu_field(c->regs, s->range)];
		if (c->ideal) {
			AthrillDeviceSensorSample sample;
			imu_filter_source_sample(&c->source, time, &sample);
			memcpy(body, accel ? sample.acceleration : sample.angular_velocity, sizeof(body));
		} else {
			imu_filter_sample(&c->filter[n], &c->source, time, (ImuFilterKind)s->kind, body);
		}
		athrill_mount_rotation_to_sensor(&c->rotation, body, axes);
		scale = accel ? scale / 9.80665F : scale * 57.29577951F;
		for (uint32 axis = 0; axis < 3U; axis++) {
			sint32 value = athrill_imu_rounded((axis ? -axes[axis] : axes[axis]) * scale, INT16_MIN, INT16_MAX);
			*to++ = (uint8)value;
			*to++ = (uint8)((uint32)value >> 8);
		}
	}
}

static inline uint64 athrill_imu_due(const AthrillImu *c, uint64 now)
{
	return c->next && now >= c->next ? (now - c->next) / c->step + 1U : 0U;
}

static inline void athrill_imu_drop(AthrillImu *c, uint32 samples)
{
	const AthrillImuLayout *l = c->layout;
	c->head = (c->head + samples) % (l->room_stops > l->room_drops ? l->room_stops : l->room_drops);
	c->count -= samples;
}

/* The samples up to now go into the FIFO. */
static inline void athrill_imu_settle(AthrillImu *c, uint64 now)
{
	const AthrillImuLayout *l = c->layout;
	uint64 due = athrill_imu_due(c, now), first = c->next, taken, lost;
	uint32 most = athrill_imu_room(l, c->regs);
	if (!due) {
		return;
	}
	c->next += due * c->step;
	if (!athrill_imu_holds(&l->stores, c->regs)) {
		return;
	}
	if (athrill_imu_holds(&l->stops, c->regs)) {
		taken = due < most - c->count ? due : most - c->count;
		lost = due - taken;
	} else {
		uint32 dropped;
		taken = due < most ? due : most;
		dropped = c->count + (uint32)taken > most ? c->count + (uint32)taken - most : 0U;
		athrill_imu_drop(c, dropped);
		first += (due - taken) * c->step;
		lost = due - taken + dropped;
	}
	for (uint32 n = 0; n < taken; n++) {
		athrill_imu_sample(c, first + n * c->step, athrill_imu_frame(c, c->count));
		c->count++;
	}
	lost += c->lost;
	c->lost = (uint8)(lost > l->most_lost ? l->most_lost : lost);
}

static inline std_bool athrill_imu_reads_fifo(const AthrillImu *c)
{
	return c->phase == ATHRILL_IMU_DATA && c->reading && c->address == c->layout->fifo;
}

/* How many samples the FIFO interrupt waits for. */
static inline uint32 athrill_imu_needed(const AthrillImu *c)
{
	const AthrillImuLayout *l = c->layout;
	uint32 needed = athrill_imu_room(l, c->regs);
	if (athrill_imu_holds(&l->marks, c->regs)) {
		needed = athrill_imu_field(c->regs, l->mark_low) + 256U * athrill_imu_field(c->regs, l->mark_high);
		if (l->mark_bytes) {
			needed = (needed + l->sample.length - 1U) / l->sample.length;
		}
	}
	return needed ? needed : 1U;
}

static inline std_bool athrill_imu_pin_in_use(const AthrillImu *c)
{
	const AthrillImuLayout *l = c->layout;
	return athrill_imu_holds(&l->pin, c->regs) && athrill_imu_holds(&l->stores, c->regs) &&
		!(l->quiet_while_read && athrill_imu_reads_fifo(c));
}

static inline std_bool athrill_imu_enough(const AthrillImu *c, uint64 now)
{
	uint64 waiting = c->count + athrill_imu_due(c, now);
	uint32 most = athrill_imu_room(c->layout, c->regs);
	return (waiting < most ? waiting : most) >= athrill_imu_needed(c);
}

static inline std_bool athrill_imu_level(const AthrillImu *c, uint64 now)
{
	std_bool active = athrill_imu_pin_in_use(c) && athrill_imu_enough(c, now);
	return active == athrill_imu_holds(&c->layout->high, c->regs);
}

static inline void athrill_imu_tell_pin(AthrillImu *c, std_bool level)
{
	c->line = level;
	(void)c->resources->gpio_drive(c->context, c->pin, level);
}

static inline void athrill_imu_report(AthrillImu *c, uint64 now)
{
	std_bool level = athrill_imu_level(c, now);
	if (c->resources && level != c->line) {
		athrill_imu_tell_pin(c, level);
	}
}

static inline void athrill_imu_reset_all(AthrillImu *c, uint64 now)
{
	memcpy(c->regs, c->layout->reset, sizeof(c->regs));
	c->error = FALSE;
	athrill_imu_empty(c);
	athrill_imu_start_over(c, now);
}

static inline void athrill_imu_new_transaction(AthrillImu *c)
{
	c->phase = ATHRILL_IMU_COMMAND;
	c->address = c->pos = 0U;
	c->ended = ATHRILL_IMU_NOT_ENDED;
	c->reading = c->taken = FALSE;
	memset(c->shown, 0, sizeof(c->shown));
}

static inline void athrill_imu_cannot(const AthrillImu *c, uint32 at, uint8 value)
{
	fprintf(stderr, "%s %s: register 0x%02x cannot be set to 0x%02x\n", c->layout->name, c->node->path ? c->node->path : "",
		at, value);
}

static inline void athrill_imu_keep(AthrillImu *c, uint32 at, uint8 value, uint64 now)
{
	const AthrillImuLayout *l = c->layout;
	uint8 regs[ATHRILL_IMU_REGS];
	memcpy(regs, c->regs, sizeof(regs));
	value |= l->ones[at];
	regs[at] = value & l->keep[at];
	if (regs[at] != value) {
		athrill_imu_cannot(c, at, value);
	}
	if (!athrill_imu_settings_ok(l, regs)) {
		c->error = l->flags[ATHRILL_IMU_ERROR] != 0U;
		if (regs[at] == value) {
			athrill_imu_cannot(c, at, value);
		}
		return;
	}
	if (l->does[at] & ATHRILL_IMU_EMPTIES) {
		athrill_imu_empty(c);
	}
	if (regs[at] == c->regs[at]) {
		return;
	}
	c->regs[at] = regs[at];
	if (l->does[at] & ATHRILL_IMU_RESTARTS) {
		athrill_imu_start_over(c, now);
	}
}

static inline void athrill_imu_tell_periods(AthrillImu *c)
{
	const AthrillImuLayout *l = c->layout;
	if (!c->period_ops || !c->next || !athrill_imu_holds(&l->stores, c->regs)) {
		return;
	}
	for (uint32 n = 0; n < l->sensor_count; n++) {
		uint64 period = chip_rate_period_ns(athrill_imu_rate(&l->sensors[n], c->regs));
		if (period != c->told[n]) {
			c->told[n] = period;
			(void)c->period_ops->sample_period(c->period_instance,
				l->sensors[n].kind == IMU_FILTER_ACCEL ? ATHRILL_DEVICE_SAMPLE_ACCEL : ATHRILL_DEVICE_SAMPLE_GYRO, period);
		}
	}
}

static inline uint32 athrill_imu_command(const AthrillImuLayout *l, uint32 at, uint8 value)
{
	for (uint32 n = 0; n < 2U; n++) {
		if (l->commands[n].does && l->commands[n].at == at && l->commands[n].value == value) {
			return l->commands[n].does;
		}
	}
	return 0U;
}

static inline void athrill_imu_store(AthrillImu *c, uint32 at, uint8 value)
{
	uint64 now = athrill_imu_now(c);
	uint32 command = athrill_imu_command(c->layout, at, value);
	athrill_imu_settle(c, now);
	if (command == ATHRILL_IMU_RESET_ALL) {
		athrill_imu_reset_all(c, now);
	} else if (command == ATHRILL_IMU_EMPTY_FIFO) {
		athrill_imu_empty(c);
	} else if (c->layout->keep[at]) {
		athrill_imu_keep(c, at, value, now);
	} else if (value) {
		athrill_imu_cannot(c, at, value);
	}
	athrill_imu_tell_periods(c);
}

static inline void athrill_imu_take_time(AthrillImu *c)
{
	const AthrillImuLayout *l = c->layout;
	uint64 now = athrill_imu_now(c);
	uint64 ticks = now / c->hz * l->time_hz + now % c->hz * l->time_hz / c->hz;
	for (uint32 n = 0; l->time_hz && n < 3U; n++) {
		c->shown[l->time_at + n] = (uint8)(ticks >> (8U * n));
	}
}

static inline void athrill_imu_take_temperature(AthrillImu *c)
{
	const AthrillImuLayout *l = c->layout;
	sint32 value = -l->temperature_most - 1;
	if (!l->temperature_most) {
		return;
	}
	if (c->next) {
		AthrillDeviceSensorSample sample;
		imu_filter_source_sample(&c->source, c->next - c->step, &sample);
		value = athrill_imu_rounded((sample.temperature_c - l->temperature_zero) * l->temperature_counts,
			-l->temperature_most, l->temperature_most);
	}
	c->shown[l->temperature_at] = (uint8)((uint32)value << l->temperature_shift >> 8);
	c->shown[l->temperature_at + 1U] = (uint8)((uint32)value << l->temperature_shift);
}

/* The first byte of these that a transaction reads takes all of them. */
static inline uint8 athrill_imu_shown(AthrillImu *c, uint32 place)
{
	if (!c->taken) {
		c->taken = TRUE;
		athrill_imu_take_time(c);
		athrill_imu_take_temperature(c);
		if (c->next) {
			athrill_imu_sample(c, c->next - c->step, c->shown);
		}
	}
	return c->shown[place];
}

/* The piece of the FIFO that is being read. */
static inline const AthrillImuPiece *athrill_imu_piece(const AthrillImuLayout *l, uint32 lost, uint32 count, uint32 ended)
{
	return lost && l->lost.length ? &l->lost : count ? &l->sample : ended == ATHRILL_IMU_ENDED ? &l->end : &l->empty;
}

static inline uint8 athrill_imu_fifo_byte(AthrillImu *c)
{
	const AthrillImuLayout *l = c->layout;
	const AthrillImuPiece *piece = athrill_imu_piece(l, c->lost, c->count, c->ended);
	uint32 item = piece->items[c->pos++], place = item & ATHRILL_IMU_PLACE;
	uint8 byte = item >= ATHRILL_IMU_LOST ? c->lost : item >= ATHRILL_IMU_SHOWN ? c->shown[place] :
		item >= ATHRILL_IMU_SAMPLE ? athrill_imu_frame(c, 0U)[place] : (uint8)item;
	if (c->pos < piece->length) {
		return byte;
	}
	c->pos = 0U;
	if (piece == &l->lost) {
		c->lost = 0U;
	} else if (piece == &l->end) {
		c->ended = ATHRILL_IMU_END_SAID;
	} else if (piece == &l->sample) {
		athrill_imu_drop(c, 1U);
		if (!c->count && l->end.length) {
			c->ended = ATHRILL_IMU_ENDED;
			athrill_imu_take_time(c);
		}
	}
	return byte;
}

static inline uint8 athrill_imu_supplied(const AthrillImu *c, uint32 supplies)
{
	const AthrillImuLayout *l = c->layout;
	uint32 length = c->count * l->sample.length, value = 0U;
	const uint32 now[ATHRILL_IMU_FLAGS] = {
		c->next != 0U, c->error,
		athrill_imu_holds(&l->stores, c->regs) && c->count >= athrill_imu_needed(c),
		c->lost != 0U, c->count, length, length >> 8, !c->count
	};
	for (uint32 n = 0; n < ATHRILL_IMU_FLAGS; n++) {
		if (supplies & (1U << n)) {
			value |= (now[n] * (l->flags[n] & (0U - l->flags[n]))) & l->flags[n];
		}
	}
	return (uint8)value;
}

static inline uint8 athrill_imu_load(AthrillImu *c, uint32 at)
{
	const AthrillImuLayout *l = c->layout;
	if (at == l->fifo) {
		return athrill_imu_fifo_byte(c);
	}
	if (l->shows[at]) {
		return athrill_imu_shown(c, l->shows[at] & ATHRILL_IMU_PLACE);
	}
	return l->supplies[at] ? c->regs[at] | athrill_imu_supplied(c, l->supplies[at]) : c->regs[at];
}

static inline void athrill_imu_select(AthrillImu *c, std_bool selected)
{
	if (c->pos && c->layout->part_goes && c->count) {
		athrill_imu_drop(c, 1U);
	}
	athrill_imu_new_transaction(c);
	c->spi = c->spi || !selected;
	athrill_imu_report(c, athrill_imu_now(c));
	if (athrill_imu_pin_in_use(c)) {
		athrill_model_request_tick(c->resources, c->context);
	}
}

static inline uint8 athrill_imu_exchange(AthrillImu *c, uint8 mosi)
{
	uint8 miso = 0;
	if (!c->spi) {
		return 0xffU;
	}
	if (c->phase == ATHRILL_IMU_COMMAND) {
		athrill_imu_settle(c, athrill_imu_now(c));
		c->reading = (mosi & 0x80U) != 0U;
		c->address = mosi & 0x7fU;
		c->phase = c->reading && c->layout->gap ? ATHRILL_IMU_GAP : ATHRILL_IMU_DATA;
	} else if (c->phase == ATHRILL_IMU_GAP) {
		c->phase = ATHRILL_IMU_DATA;
	} else {
		if (c->reading) {
			miso = athrill_imu_load(c, c->address);
		} else {
			athrill_imu_store(c, c->address, mosi);
		}
		if (c->address != c->layout->fifo) {
			c->address = (c->address + 1U) & 0x7fU;
		}
	}
	athrill_imu_report(c, athrill_imu_now(c));
	return miso;
}

/* The next event is the sample that makes the pin active. */
static inline sint32 athrill_imu_tick(AthrillImu *c, uint64 cycle, AthrillDeviceTickResult *result)
{
	uint32 needed = athrill_imu_needed(c);
	athrill_imu_report(c, cycle);
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	if (c->next && athrill_imu_pin_in_use(c) && !athrill_imu_enough(c, cycle) &&
	    needed <= athrill_imu_room(c->layout, c->regs)) {
		result->next_event_interval = c->next + (needed - c->count - 1U) * c->step - cycle;
	}
	return 0;
}

static inline sint32 athrill_imu_create(const AthrillDeviceCreateArgs *args, void **instance, size_t size,
	const AthrillImuLayout *layout)
{
	AthrillImu *c = calloc(1U, size);
	if (!c || !args->target_ops || !args->target_ops->time_now || !args->target_ops->time_frequency_hz ||
	    athrill_mount_rotation_parse(args->node, &c->rotation)) {
		free(c);
		return -1;
	}
	c->layout = layout;
	c->ops = args->target_ops;
	c->target = args->target;
	c->node = args->node;
	c->ideal = athrill_part_has(args->node, "athrill,ideal-filters");
	c->hz = c->ops->time_frequency_hz(c->target);
	if (!c->hz) {
		free(c);
		return -1;
	}
	athrill_imu_reset_all(c, 0U);
	*instance = c;
	return 0;
}

static inline sint32 athrill_imu_connect(AthrillImu *c, const AthrillDeviceConnectArgs *args)
{
	const AthrillDeviceResourceOps *r = args->resources;
	if (athrill_device_connect_value_source(c->node, args, &c->source) ||
	    r->get_gpio(args->context, "int-gpios", 0U, &c->pin)) {
		return -1;
	}
	c->resources = r;
	c->context = args->context;
	if (r->struct_size < offsetof(AthrillDeviceResourceOps, get_sample_period) + sizeof(r->get_sample_period) ||
	    !r->get_sample_period || r->get_sample_period(args->context, "value-source", &c->period_ops, &c->period_instance)) {
		c->period_ops = NULL;
	}
	return 0;
}

static inline sint32 athrill_imu_reset(AthrillImu *c)
{
	uint64 now = athrill_imu_now(c);
	athrill_imu_new_transaction(c);
	memset(c->told, 0, sizeof(c->told));
	c->spi = !c->layout->sleeps;
	athrill_imu_reset_all(c, now);
	athrill_imu_tell_pin(c, athrill_imu_level(c, now));
	return 0;
}

static inline void athrill_imu_check_transaction(const AthrillStateIo *io, const AthrillImuLayout *l, uint32 phase,
	std_bool reading, uint32 address, std_bool taken, uint32 pos, uint32 ended, uint32 lost, uint32 count)
{
	std_bool data = phase == ATHRILL_IMU_DATA && reading, fifo = data && address == l->fifo;
	if ((phase == ATHRILL_IMU_GAP && (!reading || !l->gap)) || (taken && !data) || ((pos || ended) && !fifo)) {
		io->refuse(io->context, "Not in this transaction");
	}
	if (pos && pos >= athrill_imu_piece(l, lost, count, ended)->length) {
		io->refuse(io->context, "Outside what is being read");
	}
	if (ended && (count || !l->end.length)) {
		io->refuse(io->context, "The FIFO is not empty");
	}
}

static inline void athrill_imu_state_arrays(AthrillImu *c, const AthrillStateIo *io)
{
	const AthrillImuLayout *l = c->layout;
	uint8 regs[ATHRILL_IMU_REGS];
	memcpy(regs, l->reset, sizeof(regs));
	for (uint32 n = 0; n < ATHRILL_IMU_REGS; n++) {
		if (l->keep[n]) {
			regs[n] = ATHRILL_STATE_U8(io, c, regs[n], UINT8_MAX);
			athrill_part_check_bits(io, regs[n], l->keep[n], "Invalid register");
		}
	}
	if (!athrill_imu_settings_ok(l, regs)) {
		io->refuse(io->context, "Settings that cannot be");
	}
	std_bool error = ATHRILL_STATE_BOOL(io, c, error);
	if ((ATHRILL_STATE_U64(io, c, next) != 0U) != athrill_imu_holds(&l->measures, regs)) {
		io->refuse(io->context, "The next sample does not fit the power mode");
	}
	uint32 count = ATHRILL_STATE_U32(io, c, count, athrill_imu_room(l, regs));
	if (io->mode == ATHRILL_STATE_LOAD) {
		c->head = 0U;
	}
	for (uint32 n = 0; n < count; n++) {
		io->bytes(io->context, "frames[at]", &c->frames[athrill_imu_place(c, n)], athrill_imu_bytes(l));
	}
	uint32 lost = ATHRILL_STATE_U8(io, c, lost, l->most_lost);
	uint32 phase = ATHRILL_STATE_U8(io, c, phase, ATHRILL_IMU_DATA);
	std_bool reading = ATHRILL_STATE_BOOL(io, c, reading);
	uint32 address = ATHRILL_STATE_U8(io, c, address, 0x7fU);
	std_bool spi = ATHRILL_STATE_BOOL(io, c, spi);
	uint32 pos = ATHRILL_STATE_U8(io, c, pos, UINT8_MAX);
	uint32 ended = ATHRILL_STATE_U8(io, c, ended, ATHRILL_IMU_END_SAID);
	std_bool taken = ATHRILL_STATE_BOOL(io, c, taken);
	athrill_imu_check_transaction(io, l, phase, reading, address, taken, pos, ended, lost, count);
	if ((error && !l->flags[ATHRILL_IMU_ERROR]) || (!spi && !l->sleeps)) {
		io->refuse(io->context, "Not of this chip");
	}
	io->bytes(io->context, "shown", c->shown, l->shown);
	for (uint32 n = 0; n < l->sensor_count; n++) {
		ATHRILL_STATE_U64(io, c, told[n]);
	}
	ATHRILL_STATE_BOOL(io, c, line);
	if (io->mode == ATHRILL_STATE_LOAD && athrill_imu_settings_ok(l, c->regs)) {
		athrill_imu_set_up(c, 0U);	/* what the filters work with. What they hold follows */
	}
	for (uint32 n = 0; n < l->sensor_count; n++) {
		imu_filter_state(&c->filter[n], io);
	}
}

#endif
