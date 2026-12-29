/* What the IMUs have in common: the source of their values, and the filters of docs/design/state/imu-filter.md.
 * A test that has lines for the filters defines IMU_LINE(id) before.
 * SPDX-License-Identifier: MIT
 */
#ifndef IMU_FORMULA_H
#define IMU_FORMULA_H

#include "part_check.h"
#include "models.h"

#include <math.h>
#include <string.h>

#ifndef IMU_LINE
#define IMU_LINE(id) ((void)0)
#endif

static inline uint64 bits_of(float32 value)
{
	uint32 bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}

/* The source. It belongs to neither the model nor F, and all of its values follow from the clock. */
enum { AIR_STILL, AIR_ODD, AIR_STEP, AIR_NOISE, AIR_LOUD, AIR_HARD, AIR_KINDS };
typedef struct {
	unsigned kind;
	uint64 at;		/* AIR_STEP: when the values begin */
	uint64 now, keep;	/* it knows the last clocks. 0: nothing */
	std_bool simple;	/* it has only the latest value */
} Air;

static inline float32 air_noise(uint64 t, unsigned part)
{
	uint64 v = (t + 1U) * 0x9e3779b97f4a7c15U + part * 0xd6e8feb86659fd93U;
	v = (v ^ v >> 32) * 0xd6e8feb86659fd93U;
	return (float32)((v ^ v >> 29) & 0xffffU) / 32768.0F - 1.0F;
}

static inline void air_value(const Air *a, uint64 t, AthrillDeviceSensorSample *s)
{
	memset(s, 0, sizeof(*s));
	s->temperature_c = 25.0F;
	t = t < a->now ? t : a->now;
	if (a->kind == AIR_STILL || a->kind == AIR_ODD) {
		s->acceleration[0] = 9.80665F * (a->kind == AIR_STILL ? 1.0F : 1.0F + 1.0F / 8192.0F);
		s->angular_velocity[1] = 0.5F;
	} else if (a->kind == AIR_STEP) {
		s->acceleration[0] = t >= a->at ? 9.80665F : 0.0F;
		s->acceleration[1] = t >= a->at ? -4.903325F : 0.0F;
		s->angular_velocity[2] = t >= a->at ? 1.0F : 0.0F;
		s->temperature_c = t >= a->at ? 20.0F : 25.0F;
	} else if (a->kind == AIR_HARD) {
		for (unsigned i = 0; i < 3U; i++) {
			s->acceleration[i] = -10000.0F;
			s->angular_velocity[i] = -1000.0F;
		}
		s->temperature_c = 1000.0F;
	} else {
		float32 most = a->kind == AIR_LOUD ? 100.0F : 1.0F;
		for (unsigned i = 0; i < 3U; i++) {
			s->acceleration[i] = air_noise(t, i) * 20.0F * most;
			s->angular_velocity[i] = air_noise(t, 3U + i) * 4.0F * most;
		}
		s->temperature_c = 25.0F + air_noise(t, 6U) * 60.0F * most;
	}
}

static inline sint32 air_history(const Air *a, uint64 t, AthrillDeviceSensorSample *s)
{
	part_output('h', t);
	if (a->keep == 0U || (t < a->now && a->now - t > a->keep)) {
		return -1;
	}
	air_value(a, t, s);
	return 0;
}

static inline sint32 air_latest(const Air *a, AthrillDeviceSensorSample *s)
{
	part_output('l', a->now);
	air_value(a, a->now, s);
	return 0;
}

/* What a chip and F get from the source: its table and the periods that it is told */
static inline void told_period(uint32 kind, uint64 ns)
{
	part_output(kind == ATHRILL_DEVICE_SAMPLE_GYRO ? 'g' : 'a', ns);
}

/* A number of a chip: rounded, and within its bits */
static inline int32_t counts_of(float32 value, float32 low, float32 high)
{
	return (int32_t)(value >= high ? high : !(value > low) ? low : value < 0 ? value - 0.5F : value + 0.5F);
}

/* The filters */

enum { FILTER_ROUNDS = 1 };	/* a known bug: the filter begins at the next step instead of the oldest value */

typedef struct {
	float32 b0, b1, b2, a1, a2;
	float32 x1[3], x2[3], y1[3], y2[3];
} Section;

typedef struct {
	uint64 step, begin, reached;
	std_bool primed;
	unsigned count;
	Section section[4];
} Filter;

static inline void first_order(Section *s, float32 k)
{
	float32 n = 1.0F / (1.0F + k);
	*s = (Section){.b0 = k * n, .b1 = k * n, .a1 = (k - 1.0F) * n};
}

static inline void second_order(Section *s, float32 k, float32 q)
{
	float32 n = 1.0F / (1.0F + k / q + k * k), b = k * k * n;
	*s = (Section){.b0 = b, .b1 = 2.0F * b, .b2 = b, .a1 = 2.0F * (k * k - 1.0F) * n, .a2 = (1.0F - k / q + k * k) * n};
}

static inline void filter_clear(Filter *f)
{
	IMU_LINE(D03);
	f->primed = FALSE;
	f->reached = 0;
	for (unsigned i = 0; i < f->count; i++) {
		memset(f->section[i].x1, 0, sizeof(f->section[i].x1));
		memset(f->section[i].x2, 0, sizeof(f->section[i].x2));
		memset(f->section[i].y1, 0, sizeof(f->section[i].y1));
		memset(f->section[i].y2, 0, sizeof(f->section[i].y2));
	}
}

/* order and cutoff of each stage */
static inline void filter_design(Filter *f, uint64 t, uint64 step, float32 rate, unsigned stages, const uint8 *order,
	const float32 *cutoff)
{
	IMU_LINE(D01);
	memset(f, 0, sizeof(*f));
	f->begin = t;
	f->step = step;
	for (unsigned i = 0; i < stages; i++) {
		if (order[i] == 0U || !(cutoff[i] > 0) || !(rate > 0)) {
			continue;
		}
		IMU_LINE(D02);
		float32 k = tanf(3.14159265358979323846F * (cutoff[i] >= rate * 0.5F ? rate * 0.499F : cutoff[i]) / rate);
		if (order[i] != 2U) {
			first_order(&f->section[f->count++], k);
		}
		if (order[i] != 1U) {
			second_order(&f->section[f->count++], k, order[i] == 2U ? 0.70710678118F : 1.0F);
		}
	}
}

static inline const float32 *part_of(const AthrillDeviceSensorSample *s, std_bool gyro)
{
	return gyro ? s->angular_velocity : s->acceleration;
}

/* The value of the source, without a filter */
static inline void source_at(const Air *a, uint64 t, AthrillDeviceSensorSample *s)
{
	IMU_LINE(H01);
	if (a->simple || air_history(a, t, s) != 0) {
		IMU_LINE(H02);
		(void)air_latest(a, s);
	}
}

static inline std_bool filter_restart(Filter *f, const Air *a, uint64 t, std_bool gyro, unsigned known)
{
	AthrillDeviceSensorSample s;
	uint64 oldest = f->begin, too_old = f->begin;
	filter_clear(f);
	IMU_LINE(P01);
	if (air_history(a, t, &s) != 0) {
		return FALSE;
	}
	IMU_LINE(P02);
	if (air_history(a, oldest, &s) != 0) {
		IMU_LINE(P03);
		for (oldest = t; too_old + 1U < oldest;) {
			uint64 middle = too_old + (oldest - too_old) / 2U;
			*(air_history(a, middle, &s) == 0 ? &oldest : &too_old) = middle;
		}
		(void)air_history(a, oldest, &s);
	}
	if (known & FILTER_ROUNDS) {
		uint64 next = oldest <= f->begin ? f->begin : f->begin + (oldest - f->begin + f->step - 1U) / f->step * f->step;
		if (next <= t && air_history(a, next, &s) == 0) {
			oldest = next;
		}
	}
	IMU_LINE(P04);
	for (unsigned i = 0; i < f->count; i++) {
		Section *n = &f->section[i];
		memcpy(n->x1, part_of(&s, gyro), sizeof(n->x1));
		memcpy(n->x2, n->x1, sizeof(n->x1));
		memcpy(n->y1, n->x1, sizeof(n->x1));
		memcpy(n->y2, n->x1, sizeof(n->x1));
	}
	f->reached = oldest;
	f->primed = TRUE;
	return TRUE;
}

static inline void filter_step(Filter *f, const float32 *in)
{
	for (unsigned axis = 0; axis < 3U; axis++) {
		float32 x = in[axis];
		for (unsigned i = 0; i < f->count; i++) {
			Section *n = &f->section[i];
			IMU_LINE(Q01);
			float32 y = n->b0 * x + n->b1 * n->x1[axis] + n->b2 * n->x2[axis] - n->a1 * n->y1[axis] - n->a2 * n->y2[axis];
			IMU_LINE(Q02);
			n->x2[axis] = n->x1[axis];
			n->x1[axis] = x;
			n->y2[axis] = n->y1[axis];
			n->y1[axis] = y;
			x = y;
		}
	}
	f->reached += f->step;
}

static inline void filter_read(Filter *f, const Air *a, uint64 t, std_bool gyro, float32 *out, unsigned known)
{
	AthrillDeviceSensorSample s;
	std_bool ready = f->count > 0U && f->step > 0U && !a->simple;
	IMU_LINE(R01);
	if (ready && (!f->primed || t < f->reached)) {
		IMU_LINE(R02);
		ready = filter_restart(f, a, t, gyro, known);
	}
	if (ready && f->reached + f->step <= t && air_history(a, f->reached + f->step, &s) != 0) {
		IMU_LINE(R03);
		ready = filter_restart(f, a, t, gyro, known);
	}
	if (!ready) {
		IMU_LINE(R04);
		source_at(a, t, &s);
		memcpy(out, part_of(&s, gyro), 3U * sizeof(float32));
		return;
	}
	while (f->reached + f->step <= t && air_history(a, f->reached + f->step, &s) == 0) {
		IMU_LINE(R05);
		filter_step(f, part_of(&s, gyro));
	}
	IMU_LINE(R06);
	memcpy(out, f->section[f->count - 1U].y1, 3U * sizeof(float32));
}

/* X, in the order of imu_filter_state() */
static inline void filter_x(const Filter *f, PartX *to)
{
	part_x(to, "anchor", f->begin);
	part_x(to, "initialized", f->primed);
	part_x(to, "reached", f->reached);
	for (unsigned i = 0; i < f->count; i++) {
		const Section *n = &f->section[i];
		for (unsigned axis = 0; axis < 3U; axis++) {
			part_x(to, "x1", bits_of(n->x1[axis]));
			part_x(to, "x2", bits_of(n->x2[axis]));
			part_x(to, "y1", bits_of(n->y1[axis]));
			part_x(to, "y2", bits_of(n->y2[axis]));
		}
	}
}

#endif
