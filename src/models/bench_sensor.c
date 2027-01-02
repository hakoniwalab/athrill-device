/*
 * The bench sensor source (athrill,bench-sensor-source): the values the
 * sensor, GPS and actuator models take through value-source when no
 * simulator feeds them. Ported from athrill-target-stm32's
 * src/device/sensor/sensor_source.c (hakoniwalab/athrill-device#13 step
 * 4-8c), its values and noise unchanged:
 *
 * Without DEVICE_CONFIG_STM32_SENSOR_BENCH the chips report constant values
 * (PX4 takes them as stale, so in SIH they stay out of its data path) and
 * there is no GPS fix. With DEVICE_CONFIG_STM32_SENSOR_BENCH 1, a bench: a
 * vehicle at rest, level, facing north, at Tokyo Station (35.681236 N,
 * 139.767125 E, 40 m), with the Earth's field there (about 0.47 gauss,
 * inclination 49 degrees, declination -7.5 degrees) and a GPS fix.
 * Gaussian-like noise from a fixed-seed integer generator stands in for the
 * sensors' own noise (PX4 takes a sensor whose value never changes as
 * stale): RMS 0.02 m/s^2, 0.003 rad/s and 0.003 gauss, drawn in the order
 * the chips ask for samples, so runs stay identical. Actuator outputs are
 * taken and dropped.
 *
 * athrill,acceleration-mm-per-s2 = <x y z> sets another acceleration, as an
 * accelerometer of the vehicle at rest shows it (body axes: forward, right,
 * down), so that the vehicle is tilted. The field stays as it is.
 * athrill,magnetic-field-microgauss = <x y z> sets another field, in the same
 * axes, athrill,pressure-pa = <p> another pressure and
 * athrill,temperature-millicelsius = <t> another temperature.
 * athrill,pressure-noise-millipascal = <rms> gives the pressure of the bench
 * a noise too; without it the pressure is constant.
 *
 * What changed with the move: a Devicetree node the chips name as their
 * value-source (before, the chips fell back to the target's sensor
 * operations); the CPU clock from time_frequency_hz. The target's source
 * could also read a memory-mapped external sensor device (memory.txt DEV);
 * no example maps one, so that path did not move.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_clock_rate.h"

#include <stdlib.h>
#include <string.h>

#define BENCH_LAT	356812360	/* degE7 */
#define BENCH_LON	1397671250
#define BENCH_ALT	40000		/* mm */
#define BENCH_ACC_NOISE		0.02F	/* m/s^2, RMS */
#define BENCH_GYRO_NOISE	0.003F	/* rad/s */
#define BENCH_MAG_NOISE		0.003F	/* gauss */

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	AthrillClockRate rate;
	std_bool bench;
	float32 acceleration[3];
	std_bool has_field, has_pressure, has_temperature;	/* the node says them */
	float32 field[3], pressure_hpa, temperature_c;
	float32 pressure_noise_hpa;
	std_bool has_pressure_noise;
	uint64 noise_state;
} BenchSensor;

/*
 * An approximately standard normal value: the sum of 12 uniform values minus
 * 6 (Irwin-Hall), in integers on xorshift64, so it is the same bit for bit
 * on every host (no libm).
 */
static float32 bench_noise(BenchSensor *b)
{
	uint64 sum = 0U;
	uint32 k;

	for (k = 0U; k < 12U; k++) {
		b->noise_state ^= b->noise_state << 13;
		b->noise_state ^= b->noise_state >> 7;
		b->noise_state ^= b->noise_state << 17;
		sum += b->noise_state >> 48;	/* 16 bits */
	}
	return (float32)(((long long)sum - (6LL << 16)) / 65536.0);
}

/* What the node says in place of the values of the bench. */
static void bench_replace(const BenchSensor *b, AthrillDeviceSensorSample *sample)
{
	if (b->has_field) {
		memcpy(sample->magnetic_field, b->field, sizeof(b->field));
	}
	if (b->has_pressure) {
		sample->pressure_hpa = b->pressure_hpa;
	}
	if (b->has_temperature) {
		sample->temperature_c = b->temperature_c;
	}
}

static sint32 sensor_sample(void *instance, AthrillDeviceSensorSample *sample)
{
	BenchSensor *b = instance;
	uint32 k;

	if (sample == NULL) {
		return -1;
	}
	memset(sample, 0, sizeof(*sample));
	memcpy(sample->acceleration, b->acceleration, sizeof(b->acceleration));
	if (!b->bench) {
		sample->magnetic_field[0] = 0.21F;
		sample->magnetic_field[2] = 0.43F;
		sample->pressure_hpa = 1013.25F;
		sample->temperature_c = 20.0F;
		bench_replace(b, sample);
		return 0;
	}
	sample->magnetic_field[0] = 0.307F;
	sample->magnetic_field[1] = -0.040F;
	sample->magnetic_field[2] = 0.355F;
	sample->pressure_hpa = 1012.77F;	/* 40 m above sea level */
	sample->temperature_c = 20.0F;
	bench_replace(b, sample);
	for (k = 0U; k < 3U; k++) {
		sample->acceleration[k] += BENCH_ACC_NOISE * bench_noise(b);
		sample->angular_velocity[k] = BENCH_GYRO_NOISE * bench_noise(b);
		sample->magnetic_field[k] += BENCH_MAG_NOISE * bench_noise(b);
	}
	if (b->has_pressure_noise) {
		sample->pressure_hpa += b->pressure_noise_hpa * bench_noise(b);
	}
	return 0;
}

static sint32 gps_sample(void *instance, AthrillDeviceGpsSample *gps)
{
	BenchSensor *b = instance;

	if (gps == NULL || !b->bench) {
		return -1;
	}
	memset(gps, 0, sizeof(*gps));
	gps->time_usec = athrill_clock_to_usec(b->rate, b->target_ops->time_now(b->target)) + 1U;
	gps->latitude_deg_e7 = BENCH_LAT;
	gps->longitude_deg_e7 = BENCH_LON;
	gps->altitude_mm = BENCH_ALT;
	gps->horizontal_accuracy_cm = 100U;
	gps->vertical_accuracy_cm = 150U;
	gps->course_cdeg = 0U;
	gps->fix_type = 3U;
	gps->satellites = 12U;
	return 0;
}

static sint32 actuator_output(void *instance, const float32 *values, uint32 count)
{
	(void)instance;
	(void)count;
	return values != NULL ? 0 : -1;
}

static const AthrillDeviceValueProviderOps bench_values = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceValueProviderOps), sensor_sample, gps_sample, actuator_output
};

/* The numbers of a property, each divided by over. there: the node has the property. -1: it has too few numbers. */
static sint32 bench_numbers(const AthrillDeviceNode *node, const char *property, uint32 count, float32 over, float32 *values,
	std_bool *there)
{
	uint32 value;

	*there = node != NULL && node->ops->get_u32 != NULL && node->ops->get_u32(node->context, property, 0U, &value) == 0;
	for (uint32 k = 0U; *there && k < count; k++) {
		if (node->ops->get_u32(node->context, property, k, &value) != 0) {
			return -1;
		}
		values[k] = (float32)(sint32)value / over;
	}
	return 0;
}

/* Level if the node says nothing. */
static sint32 bench_node(BenchSensor *b, const AthrillDeviceNode *node)
{
	std_bool tilted;

	b->acceleration[2] = -9.80665F;
	if (bench_numbers(node, "athrill,acceleration-mm-per-s2", 3U, 1000.0F, b->acceleration, &tilted) != 0 ||
	    bench_numbers(node, "athrill,magnetic-field-microgauss", 3U, 1000000.0F, b->field, &b->has_field) != 0 ||
	    bench_numbers(node, "athrill,pressure-pa", 1U, 100.0F, &b->pressure_hpa, &b->has_pressure) != 0 ||
	    bench_numbers(node, "athrill,pressure-noise-millipascal", 1U, 100000.0F, &b->pressure_noise_hpa,
		    &b->has_pressure_noise) != 0) {
		return -1;
	}
	return bench_numbers(node, "athrill,temperature-millicelsius", 1U, 1000.0F, &b->temperature_c, &b->has_temperature);
}

static sint32 bench_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	BenchSensor *b = calloc(1U, sizeof(*b));

	if (b == NULL || args->target_ops == NULL || args->target_ops->time_now == NULL ||
	    args->target_ops->time_frequency_hz == NULL ||
	    bench_node(b, args->node) != 0) {
		free(b);
		return -1;
	}
	b->target_ops = args->target_ops;
	b->target = args->target;
	*instance = b;
	return 0;
}

static void bench_destroy(void *instance)
{
	free(instance);
}

static sint32 bench_reset(void *instance)
{
	BenchSensor *b = instance;
	const char *text = NULL;

	b->rate.hz = b->target_ops->time_frequency_hz(b->target);
	if (b->rate.hz < ATHRILL_USEC_PER_SECOND) {
		b->rate.hz = ATHRILL_USEC_PER_SECOND;
	}
	b->bench = (b->target_ops->host_value != NULL &&
		b->target_ops->host_value(b->target, "DEVICE_CONFIG_STM32_SENSOR_BENCH", &text) == 0 &&
		text != NULL && strtoul(text, NULL, 0) != 0U) ? TRUE : FALSE;
	b->noise_state = 0x2545F4914F6CDD1DULL;
	return 0;
}

static void bench_fields(void *instance, const AthrillStateIo *io)
{
	BenchSensor *b = instance;
	ATHRILL_STATE_U64(io, b, noise_state);
}

static const AthrillDeviceStateOps bench_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "athrill,bench-sensor-source", 1, NULL, bench_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_bench_sensor_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bench-sensor-source", "1", NULL,
	bench_create, bench_destroy, NULL, NULL, NULL, NULL,
	NULL, bench_reset, NULL, NULL, &bench_values, &bench_state
};
