/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#include "athrill_device_if.h"
#include "athrill_clock_rate.h"
#include "hako_sensor_device.h"
#include "hako_sensor_registers_model.h"
#include "hako_sensor_instance_model.h"
#include "hako_sensor_history.h"

#ifndef ATHRILL_HAKONIWA_PASSIVE
#include "hako_sensor_device_link.h"
#ifdef HAKO_SENSOR_DEVICE_INPROC
#include "hako_sensor_physics_module.h"
#endif
#ifdef HAKO_SENSOR_DEVICE_MOTOR_STATUS
#include "hako_sensor_device_publish.h"
#include "hako_sensor_rotor_fault.h"
#endif
#endif

#include <inttypes.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <pthread.h>
#endif
#ifndef ATHRILL_HAKONIWA_PASSIVE
#include <unistd.h>
#ifdef _WIN32
/* Windows has no usleep: the waits below are 1 ms polls and short yields. */
#define usleep(us) (Sleep((DWORD)((us) / 1000U)), 0)
#endif
#endif

#define HAKO_ACTUATOR_ARMED 0x80U
#define BENCH_LAT 356812360
#define BENCH_LON 1397671250
#define BENCH_ALT 40000
#define BENCH_ACC_NOISE 0.02F
#define BENCH_GYRO_NOISE 0.003F
#define BENCH_MAG_NOISE 0.003F

#define HAKO_MOTOR_STATUS_MAX 16U
/* the sensor host's instances a board can wire (hakoniwa,sensor-instance) */
#define HAKO_SENSOR_INSTANCE_MAX 16U

typedef struct {
	HakoSensorSample sensor;
	HakoGpsSample gps;
	bool has_gps;
} HakoInstanceValue;

#ifndef ATHRILL_HAKONIWA_PASSIVE
/* All that comes with one sample of the link, before its time has come */
typedef struct {
	HakoSensorSample sensor;
	HakoGpsSample gps;
	bool has_gps;
	HakoMotorStatusSample motors[HAKO_MOTOR_STATUS_MAX];	/* ABI 1.21 */
	uint32 motor_count;
	HakoInstanceValue instances[HAKO_SENSOR_INSTANCE_MAX];
	uint32 instance_count;
	HakoVehiclePoseSample pose;
	std_bool has_pose;
} HakoPendingSample;
#endif

typedef struct HakoSensorModel {
	struct HakoSensorModel *next;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	AthrillDeviceSensorSample sample;
	AthrillDeviceGpsSample gps;
	std_bool has_gps;
	HakoActuatorSample actuator;
	FILE *trace;
	std_bool output_failed;
	std_bool bench;
	uint64 noise_state;
	AthrillClockRate rate;
	HakoSensorHistory history;
	HakoSensorHistory instance_history[HAKO_SENSOR_INSTANCE_MAX];
#ifndef ATHRILL_HAKONIWA_PASSIVE
	std_bool linked;
	HakoSensorLink *link;
	std_bool has_pending;
	std_bool has_time_offset;
	HakoPendingSample pending;
#ifdef HAKO_SENSOR_DEVICE_INPROC
	/* athrill3 --physics: the samples up to the end of the cycle, the oldest first */
	HakoPendingSample *ahead;
	uint32 ahead_count;
	uint32 ahead_room;
	uint64 ahead_last_usec;		/* of the last sample taken from the link */
#endif
	uint64 last_time_usec;
	uint64 time_offset_usec;
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
	uint64 extension_next_usec;
#endif
	/* ABI 1.21: the motors with the latched sample */
	HakoMotorStatusSample motors[HAKO_MOTOR_STATUS_MAX];
	uint32 motor_count;
	/* the sensor instances' values with the latched sample */
	HakoInstanceValue instances[HAKO_SENSOR_INSTANCE_MAX];
	uint32 instance_count;
	std_bool instance_has_gps[HAKO_SENSOR_INSTANCE_MAX];
	AthrillDeviceGpsSample instance_gps[HAKO_SENSOR_INSTANCE_MAX];
#ifdef HAKO_SENSOR_DEVICE_MOTOR_STATUS
	/* the visual state output when Athrill is the Hakoniwa asset */
	HakoVisualStateOutput visual;
	std_bool publish;
	uint32 sequence;
	/* rotor faults from outside (a Disturbance PDU, or a file), for the ESC fault hook */
	HakoVisualStateOutput fault_input;
	float fault_scale[HAKO_MOTOR_STATUS_MAX];
	uint32 fault_count;
	const char *fault_file;
	uint64 fault_file_next_usec;
	/* the flight trace: the vehicle's truth pose, rotor speeds and duty over virtual time */
	FILE *flight;
	uint64 flight_period_usec;
	uint64 flight_next_usec;
	std_bool flight_started;
#endif
#endif
} HakoSensorModel;

#ifndef ATHRILL_HAKONIWA_PASSIVE
static uint32 float_bits(float32 value)
{
	uint32 bits;
	memcpy(&bits, &value, sizeof(bits));
	return bits;
}
#endif

static const char *host_value(void *context, const char *key)
{
	HakoSensorModel *model = context;
	const char *value = NULL;
	if (model->target_ops->host_value == NULL ||
	    model->target_ops->host_value(model->target, key, &value) != 0) {
		return NULL;
	}
	return value;
}

static uint32 host_u32(HakoSensorModel *model, const char *key,
	uint32 fallback)
{
	const char *value = host_value(model, key);
	char *end;
	unsigned long parsed;
	if (value == NULL) {
		return fallback;
	}
	parsed = strtoul(value, &end, 0);
	return end != value && *end == 0 && parsed <= UINT32_MAX ?
		(uint32)parsed : fallback;
}

static float32 bench_noise(HakoSensorModel *model)
{
	uint64 sum = 0U;
	uint32 i;
	for (i = 0U; i < 12U; i++) {
		model->noise_state ^= model->noise_state << 13;
		model->noise_state ^= model->noise_state >> 7;
		model->noise_state ^= model->noise_state << 17;
		sum += model->noise_state >> 48;
	}
	return (float32)(((int64_t)sum - (6LL << 16)) / 65536.0);
}

static void bench_sample(HakoSensorModel *model,
	AthrillDeviceSensorSample *sample)
{
	uint32 i;
	memset(sample, 0, sizeof(*sample));
	sample->acceleration[2] = -9.80665F;
	sample->magnetic_field[0] = 0.307F;
	sample->magnetic_field[1] = -0.040F;
	sample->magnetic_field[2] = 0.355F;
	for (i = 0U; i < 3U; i++) {
		sample->acceleration[i] += BENCH_ACC_NOISE * bench_noise(model);
		sample->angular_velocity[i] = BENCH_GYRO_NOISE * bench_noise(model);
		sample->magnetic_field[i] += BENCH_MAG_NOISE * bench_noise(model);
	}
	sample->pressure_hpa = 1012.77F;
	sample->temperature_c = 20.0F;
}

static void set_default_sample(HakoSensorModel *model)
{
	memset(&model->sample, 0, sizeof(model->sample));
	model->sample.acceleration[2] = -9.80665F;
	model->sample.magnetic_field[0] = 0.21F;
	model->sample.magnetic_field[2] = 0.43F;
	model->sample.pressure_hpa = 1013.25F;
	model->sample.temperature_c = 20.0F;
}

#ifndef ATHRILL_HAKONIWA_PASSIVE
static void trace_sensor(HakoSensorModel *model,
	const HakoSensorSample *sample, uint64 time_usec)
{
	if (model->trace == NULL) {
		return;
	}
	fprintf(model->trace,
		"sensor time=%" PRIu64
		" acc=%08" PRIx32 ",%08" PRIx32 ",%08" PRIx32
		" gyro=%08" PRIx32 ",%08" PRIx32 ",%08" PRIx32
		" mag=%08" PRIx32 ",%08" PRIx32 ",%08" PRIx32
		" abs_pressure=%08" PRIx32 " diff_pressure=%08" PRIx32
		" pressure_alt=%08" PRIx32 " temperature=%08" PRIx32
		" fields_updated=%08" PRIx32 " id=%02" PRIx8 "\n",
		time_usec,
		float_bits(sample->acc[0]), float_bits(sample->acc[1]),
		float_bits(sample->acc[2]), float_bits(sample->gyro[0]),
		float_bits(sample->gyro[1]), float_bits(sample->gyro[2]),
		float_bits(sample->mag[0]), float_bits(sample->mag[1]),
		float_bits(sample->mag[2]), float_bits(sample->abs_pressure),
		float_bits(sample->diff_pressure), float_bits(sample->pressure_alt),
		float_bits(sample->temperature), sample->fields_updated, sample->id);
}

static void trace_gps(HakoSensorModel *model, const HakoGpsSample *gps,
	uint64 time_usec)
{
	if (model->trace == NULL) {
		return;
	}
	fprintf(model->trace,
		"gps time=%" PRIu64 " lat=%" PRId32 " lon=%" PRId32
		" alt=%" PRId32 " eph=%" PRIu16 " epv=%" PRIu16
		" vel=%" PRIu16 " vn=%" PRId16 " ve=%" PRId16
		" vd=%" PRId16 " cog=%" PRIu16
		" satellites_visible=%" PRIu8 " id=%" PRIu8
		" yaw=%" PRIu8 " fix_type=%" PRIu8 "\n",
		time_usec, gps->lat, gps->lon, gps->alt, gps->eph, gps->epv,
		gps->vel, gps->vn, gps->ve, gps->vd, gps->cog,
		gps->satellites_visible, gps->id, gps->yaw, gps->fix_type);
}

static void trace_actuator(HakoSensorModel *model, uint64 time_usec)
{
	uint32 i;
	if (model->trace == NULL) {
		return;
	}
	fprintf(model->trace, "actuator time=%" PRIu64 " controls=", time_usec);
	for (i = 0U; i < HAKO_ACTUATOR_CHANNELS; i++) {
		fprintf(model->trace, "%s%08" PRIx32, i == 0U ? "" : ",",
			float_bits(model->actuator.controls[i]));
	}
	fprintf(model->trace, " mode=%02" PRIx8 " flags=%016" PRIx64 "\n",
		model->actuator.mode, model->actuator.flags);
}
#endif

#ifndef ATHRILL_HAKONIWA_PASSIVE
/* TRUE when no sample can come any more (the link stopped, or a physics step
 * failed), after saying why (#165): the tick then fails and the run ends
 * instead of waiting forever. */
static std_bool link_ended(HakoSensorModel *model)
{
	const char *reason = NULL;
	const HakoSensorLinkState state = hako_sensor_link_state(model->link, &reason);

	if (state == HAKO_SENSOR_LINK_RUNNING) {
		return FALSE;
	}
	printf("ERROR: hako_sensor_device: no more sensor samples, the link %s: %s\n",
		(state == HAKO_SENSOR_LINK_FAILED) ? "failed" : "stopped",
		(reason != NULL) ? reason : "no reason given");
	(void)fflush(stdout);
	return TRUE;
}

/* Takes the physics on to the link's next sample, and all of it; FALSE when there is none. */
static std_bool read_sample(HakoSensorModel *model, uint64 last_time_usec, HakoPendingSample *sample)
{
	uint32 i;

	if (!hako_sensor_link_advance(model->link, last_time_usec) ||
	    !hako_sensor_link_read(model->link, last_time_usec, &sample->sensor, &sample->gps, &sample->has_gps)) {
		return FALSE;
	}
	for (i = 0U; i < HAKO_MOTOR_STATUS_MAX; i++) {
		if (!hako_sensor_link_read_motor_status(model->link, i, &sample->motors[i])) {
			break;
		}
	}
	sample->motor_count = i;
	for (i = 0U; i < HAKO_SENSOR_INSTANCE_MAX; i++) {
		HakoInstanceValue *value = &sample->instances[i];
		if (!hako_sensor_link_read_instance(model->link, i, &value->sensor, &value->gps, &value->has_gps)) {
			break;
		}
	}
	sample->instance_count = i;
	sample->has_pose = hako_sensor_link_read_pose(model->link, &sample->pose) ? TRUE : FALSE;
	return TRUE;
}

/* TRUE with the next sample pending; FALSE when none can come (link_ended). */
static std_bool wait_for_sample(HakoSensorModel *model)
{
	while (!model->has_pending) {
		if (!hako_sensor_link_poll_events(model->link)) {
			if (link_ended(model)) {
				return FALSE;
			}
			(void)usleep(1000);
			continue;
		}
		if (read_sample(model, model->last_time_usec, &model->pending)) {
			model->has_pending = TRUE;
		} else {
			if (link_ended(model)) {
				return FALSE;
			}
			(void)usleep(20);
		}
	}
	return TRUE;
}

#ifdef HAKO_SENSOR_DEVICE_INPROC
/* The next sample that the conductor's physics left, as the pending one; FALSE when there is none yet. */
static std_bool take_ahead(HakoSensorModel *model)
{
	if (model->ahead_count == 0U) {
		return FALSE;
	}
	model->pending = model->ahead[0];
	model->ahead_count--;
	memmove(model->ahead, model->ahead + 1, model->ahead_count * sizeof(*model->ahead));
	model->has_pending = TRUE;
	return TRUE;
}

/* When a sample is due, in the time of the machine. */
static uint64 due_usec(const HakoSensorModel *model, const HakoPendingSample *sample)
{
	return sample->sensor.time_usec - model->time_offset_usec;
}

/*
 * Takes this vehicle's world on from begin to end, with its command as it is now. A step
 * begins at the time of the sample before it, as when the device takes the world on itself.
 * All machines wait.
 */
static void take_on(HakoSensorModel *model, uint64 begin_usec, uint64 end_usec)
{
	HakoPendingSample *sample;

	/* The machine has reached begin: what it has not taken by now, it never will (it has ended). */
	while (model->ahead_count > 0U && due_usec(model, &model->ahead[0]) < begin_usec) {
		model->ahead_count--;
		memmove(model->ahead, model->ahead + 1, model->ahead_count * sizeof(*model->ahead));
	}
	if (model->has_time_offset) {
		(void)hako_sensor_link_write_actuator(model->link, &model->actuator);
	}
	while (!model->has_time_offset || model->ahead_last_usec - model->time_offset_usec < end_usec) {
		if (model->ahead_count == model->ahead_room) {
			sample = realloc(model->ahead, (model->ahead_room + 4U) * sizeof(*model->ahead));
			if (sample == NULL) {
				return;
			}
			model->ahead = sample;
			model->ahead_room += 4U;
		}
		sample = &model->ahead[model->ahead_count];
		if (!read_sample(model, model->ahead_last_usec, sample)) {
			return;		/* failed: the tick that needs this sample tells why */
		}
		if (!model->has_time_offset) {
			/* the state at the start, before any command */
			model->time_offset_usec = sample->sensor.time_usec - begin_usec;
			model->has_time_offset = TRUE;
			(void)hako_sensor_link_write_actuator(model->link, &model->actuator);
		}
		model->ahead_last_usec = sample->sensor.time_usec;
		model->ahead_count++;
	}
}
#endif

static void gps_from_hil(const HakoGpsSample *gps, AthrillDeviceGpsSample *out)
{
	out->latitude_deg_e7 = gps->lat;
	out->longitude_deg_e7 = gps->lon;
	out->altitude_mm = gps->alt;
	out->horizontal_accuracy_cm = gps->eph;
	out->vertical_accuracy_cm = gps->epv;
	out->speed_cm_s = gps->vel;
	out->velocity_north_cm_s = gps->vn;
	out->velocity_east_cm_s = gps->ve;
	out->velocity_down_cm_s = gps->vd;
	out->course_cdeg = gps->cog;
	out->fix_type = gps->fix_type;
	out->satellites = gps->satellites_visible;
	out->time_usec = gps->time_usec;
}

static void sensor_from_hil(const HakoSensorSample *source,
	AthrillDeviceSensorSample *sample)
{
	uint32 i;
	for (i = 0U; i < 3U; i++) {
		sample->acceleration[i] = source->acc[i];
		sample->angular_velocity[i] = source->gyro[i];
		sample->magnetic_field[i] = source->mag[i];
	}
	sample->pressure_hpa = source->abs_pressure;
	sample->temperature_c = source->temperature;
}

static void latch_sample(HakoSensorModel *model, uint64 time)
{
	const HakoSensorSample *source = &model->pending.sensor;
	uint32 i;
	memcpy(model->motors, model->pending.motors, sizeof(model->motors));
	model->motor_count = model->pending.motor_count;
	memcpy(model->instances, model->pending.instances, sizeof(model->instances));
	model->instance_count = model->pending.instance_count;
	for (i = 0U; i < model->instance_count; i++) {
		AthrillDeviceSensorSample instance_sample;
		sensor_from_hil(&model->instances[i].sensor, &instance_sample);
		hako_sensor_history_latch(&model->instance_history[i], time,
			&instance_sample);
		if (model->instances[i].has_gps) {
			gps_from_hil(&model->instances[i].gps, &model->instance_gps[i]);
			model->instance_has_gps[i] = TRUE;
		}
	}
	sensor_from_hil(source, &model->sample);
	hako_sensor_history_latch(&model->history, time, &model->sample);
	if (model->pending.has_gps) {
		gps_from_hil(&model->pending.gps, &model->gps);
		model->has_gps = TRUE;
	}
}

#ifdef HAKO_SENSOR_DEVICE_MOTOR_STATUS
/*
 * One flight-trace line, at most every flight_period_usec of virtual time:
 *   flight time=<usec> pose=<x>,<y>,<z>,<roll>,<pitch>,<yaw> rpm=<r0>,... duty=<d0>,...
 * The pose is the aircraft's truth in Hakoniwa's world frame (ROS: x north,
 * y west, z up; rad); rpm the rotors' speeds; duty the actuator values the
 * motors run with. For viewers and video, not for exact comparison.
 */
static void trace_flight(HakoSensorModel *model, uint64 time_usec)
{
	uint32 i;
	uint32 count;
	const HakoVehiclePoseSample *pose = &model->pending.pose;
	if (model->flight == NULL || !model->pending.has_pose) {
		return;
	}
	if (model->flight_started && time_usec < model->flight_next_usec) {
		return;
	}
	model->flight_started = TRUE;
	model->flight_next_usec = time_usec + model->flight_period_usec;
	fprintf(model->flight, "flight time=%" PRIu64 " pose=%.5f,%.5f,%.5f,%.6f,%.6f,%.6f rpm=",
		time_usec, pose->x, pose->y, pose->z, pose->roll, pose->pitch, pose->yaw);
	for (i = 0U; i < model->motor_count; i++) {
		fprintf(model->flight, "%s%.1f", i == 0U ? "" : ",", (double)model->motors[i].rpm);
	}
	count = (model->motor_count != 0U) ? model->motor_count : 4U;
	if (count > HAKO_ACTUATOR_CHANNELS) {
		count = HAKO_ACTUATOR_CHANNELS;
	}
	fprintf(model->flight, " duty=");
	for (i = 0U; i < count; i++) {
		fprintf(model->flight, "%s%.4f", i == 0U ? "" : ",", (double)model->actuator.controls[i]);
	}
	fprintf(model->flight, "\n");
}
#endif

#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
static uint64 extension_deadline(HakoSensorModel *model, uint64 now, uint64 sample_clock)
{
	uint64 clock = athrill_clock_at_usec_up(model->rate, model->extension_next_usec);
	return clock > now && clock < sample_clock ? clock : sample_clock;
}
#endif

static sint32 linked_tick(HakoSensorModel *model, uint64 now,
	AthrillDeviceTickResult *result)
{
	/* Keep the unsigned product when the time relative to the first sample wraps. */
	const uint64 clocks_per_usec = athrill_clock_at_usec_up(model->rate, 1U);

	for (;;) {
#ifdef HAKO_SENSOR_DEVICE_INPROC
		if (hako_sensor_physics_cycle_usec() != 0U && !model->has_pending && !take_ahead(model)) {
			const uint64 cycle = hako_sensor_physics_cycle_usec() * clocks_per_usec;
			if (link_ended(model)) {
				return -1;
			}
			/* A vehicle made while the machines run starts with the next cycle. */
			result->next_event_interval = cycle - now % cycle;
			return 0;
		}
#endif
		uint64 async_period = hako_sensor_link_async_sample_period_usec(model->link);
		uint64 next;
		if (!model->has_pending && model->has_time_offset &&
		    async_period != 0U) {
			next = (model->last_time_usec + async_period -
				model->time_offset_usec) * clocks_per_usec;
			if (now < next) {
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
				next = extension_deadline(model, now, next);
#endif
				result->next_event_interval = next - now;
				result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
				return 0;
			}
		}
		if (!wait_for_sample(model)) {
			return -1;	/* the target ends the run (a failed device tick) */
		}
		if (!model->has_time_offset) {
			model->time_offset_usec = model->pending.sensor.time_usec -
				athrill_clock_to_usec(model->rate, now);
			model->has_time_offset = TRUE;
		}
		next = (model->pending.sensor.time_usec - model->time_offset_usec) * clocks_per_usec;
		if (now < next) {
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
			next = extension_deadline(model, now, next);
#endif
			result->next_event_interval = next - now;
			/* the sample is here already: nothing happens before its time */
			result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
			return 0;
		}
		latch_sample(model, next);
		trace_sensor(model, &model->pending.sensor,
			model->pending.sensor.time_usec - model->time_offset_usec);
		if (model->pending.has_gps) {
			trace_gps(model, &model->pending.gps,
				model->pending.gps.time_usec - model->time_offset_usec);
		}
		model->last_time_usec = model->pending.sensor.time_usec;
#ifdef HAKO_SENSOR_DEVICE_MOTOR_STATUS
		/* the vehicle as it is with this sample, the duty as the motors run */
		if (model->publish && model->pending.has_pose) {
			uint32 count = (model->motor_count != 0U) ? model->motor_count : 4U;
			if (count > HAKO_ACTUATOR_CHANNELS) {
				count = HAKO_ACTUATOR_CHANNELS;
			}
			(void)hako_sensor_publish_visual_state(&model->visual, &model->pending.pose,
				model->actuator.controls, count, model->sequence++);
		}
		if (model->fault_file != NULL) {
			/* the file, read every 20 ms of virtual time */
			if (model->last_time_usec >= model->fault_file_next_usec) {
				uint32_t faults = 0U;
				if (hako_sensor_read_rotor_fault_file(model->fault_file, model->fault_scale,
					HAKO_MOTOR_STATUS_MAX, &faults)) {
					model->fault_count = faults;
				}
				model->fault_file_next_usec = model->last_time_usec + 20000U;
			}
		} else if (model->publish) {
			uint32 faults = 0U;
			if (hako_sensor_read_rotor_fault(&model->fault_input, model->fault_scale,
				HAKO_MOTOR_STATUS_MAX, &faults)) {
				model->fault_count = faults;
			}
		}
		trace_flight(model, model->last_time_usec - model->time_offset_usec);
#endif
		model->has_pending = FALSE;
		model->actuator.time_usec = model->last_time_usec;
		trace_actuator(model, model->last_time_usec - model->time_offset_usec);
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
		if (!hako_sensor_link_before_actuator(model->link, model->last_time_usec -
			model->time_offset_usec, &model->extension_next_usec)) {
			return -1;
		}
		if (model->extension_next_usec > UINT64_MAX / clocks_per_usec) {
			model->extension_next_usec = 0U;
		}
#endif
#ifdef HAKO_SENSOR_DEVICE_INPROC
		if (hako_sensor_physics_cycle_usec() != 0U) {
			continue;	/* the next cycle takes the command */
		}
#endif
		(void)hako_sensor_link_write_actuator(model->link, &model->actuator);
		hako_sensor_link_notify_time(model->link, model->last_time_usec -
			model->time_offset_usec);
	}
}
#endif

/* Sensor instances bind to their own board's model once, during creation. */
static HakoSensorModel *devices;
#ifdef _WIN32
static SRWLOCK devices_mutex = SRWLOCK_INIT;
#define devices_lock() AcquireSRWLockExclusive(&devices_mutex)
#define devices_unlock() ReleaseSRWLockExclusive(&devices_mutex)
#else
static pthread_mutex_t devices_mutex = PTHREAD_MUTEX_INITIALIZER;
#define devices_lock() pthread_mutex_lock(&devices_mutex)
#define devices_unlock() pthread_mutex_unlock(&devices_mutex)
#endif

void *hako_sensor_device_for_target(void *target)
{
	HakoSensorModel *model;
	devices_lock();
	for (model = devices; model != NULL && model->target != target; model = model->next) {
	}
	devices_unlock();
	return model;
}

#if defined(HAKO_SENSOR_DEVICE_INPROC) && !defined(ATHRILL_HAKONIWA_PASSIVE)
/* All machines wait: no device is made or removed meanwhile. */
uint32 hako_sensor_device_take_on(uint64 begin_usec, uint64 end_usec)
{
	HakoSensorModel *model;
	uint32 count = 0U;

	for (model = devices; model != NULL; model = model->next) {
		if (model->linked) {
			count++;
			if (begin_usec < end_usec) {
				take_on(model, begin_usec, end_usec);
			}
		}
	}
	return count;
}
#endif

#ifndef ATHRILL_HAKONIWA_PASSIVE
HakoSensorLink *hako_sensor_device_model_link(void *instance)
{
	HakoSensorModel *model = instance;
	return model != NULL ? model->link : NULL;
}
#endif

#ifdef HAKO_SENSOR_DEVICE_DRONE
static bool stop_requested(void *context)
{
	const char *value = host_value(context, ATHRILL_DEVICE_STOP_REQUESTED_HOST_VALUE);
	return value != NULL && strcmp(value, "1") == 0;
}
#endif

static std_bool restoring(const HakoSensorModel *model)
{
	const AthrillDeviceTargetOps *ops = model->target_ops;
	return ops->abi_minor >= 36U && ops->struct_size >= sizeof(*ops) &&
		ops->restoring != NULL && ops->restoring(model->target);
}

static std_bool open_trace(FILE **file, const char *path)
{
	*file = fopen(path, "w");
	if (*file == NULL) {
		perror(path);
		return FALSE;
	}
	(void)setvbuf(*file, NULL, _IOLBF, 0U);
	return TRUE;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	HakoSensorModel *model = calloc(1U, sizeof(*model));
	const char *trace_path;
	if (model == NULL || args->target_ops->time_frequency_hz == NULL) {
		free(model);
		return -1;
	}
	model->target_ops = args->target_ops;
	model->target = args->target;
	model->rate.hz = args->target_ops->time_frequency_hz(args->target);
	if (!athrill_clock_is_whole_mhz(model->rate)) {
		free(model);
		return -1;
	}
	model->bench = host_u32(model, "DEVICE_CONFIG_STM32_SENSOR_BENCH",
		0U) != 0U;
	set_default_sample(model);
	const std_bool restore = restoring(model);
	trace_path = NULL;
	if (!restore && args->target_ops->host_value != NULL &&
	    args->target_ops->host_value(args->target,
		"HAKO_SENSOR_DEVICE_TRACE_PATH", &trace_path) == 0 && !open_trace(&model->trace, trace_path)) {
		free(model);
		return -1;
	}
#ifndef ATHRILL_HAKONIWA_PASSIVE
	{
		HakoSensorLinkConfig link;
		const char *path;
		memset(&link, 0, sizeof(link));
		link.restoring = restore;
#ifdef HAKO_SENSOR_DEVICE_INPROC
		path = host_value(model, "HAKO_AIRCRAFT_CONFIG_PATH");
		if (path != NULL) {
			link.aircraft_config_path = path;
#ifdef HAKO_SENSOR_DEVICE_DRONE
			{
				const char *index = host_value(model, "HAKO_AIRCRAFT_INDEX");
				if (index == NULL) {
					index = host_value(model, ATHRILL_DEVICE_MACHINE_INDEX_HOST_VALUE);
				}
				if (!hako_sensor_link_parse_index(index, &link.aircraft_index)) {
					if (model->trace != NULL) {
						fclose(model->trace);
					}
					free(model);
					return -1;
				}
			}
			link.independent_machine = host_u32(model, ATHRILL_DEVICE_INDEPENDENT_HOST_VALUE, 0U) != 0U;
			if (link.independent_machine) {
				link.stop_requested = stop_requested;
				link.stop_context = model;
				const char *keys[] = {"HAKO_SENSOR_DEVICE_TRUTH_LOG", "HAKO_SENSOR_DEVICE_SENSORS",
					"HAKO_SENSOR_DEVICE_PUBLISH_ASSET"};
				uint32 i;
				for (i = 0; i < sizeof(keys) / sizeof(keys[0]); ++i) {
					if (host_value(model, keys[i]) != NULL) {
						fprintf(stderr, "ERROR: %s is unavailable for multiple machines\n", keys[i]);
						if (model->trace != NULL) {
							fclose(model->trace);
						}
						free(model);
						return -1;
					}
				}
			}
#endif
#ifdef HAKO_SENSOR_DEVICE_PHYSICS
			/* Hakoniwa's output belongs to a process that is one Hakoniwa asset. */
			if (host_u32(model, ATHRILL_DEVICE_INDEPENDENT_HOST_VALUE, 0U) != 0U &&
			    host_value(model, "HAKO_SENSOR_DEVICE_PUBLISH_ASSET") != NULL) {
				fprintf(stderr, "ERROR: HAKO_SENSOR_DEVICE_PUBLISH_ASSET is unavailable for multiple machines\n");
				if (model->trace != NULL) {
					fclose(model->trace);
				}
				free(model);
				return -1;
			}
#endif
			link.aircraft_worker = host_u32(model,
				"HAKO_AIRCRAFT_WORKER", 1U) != 0U;
			link.wind = host_value(model, "HAKO_AIRCRAFT_WIND");
			link.conductor_steps = hako_sensor_physics_cycle_usec() != 0U;
			link.worker_spin_usec = host_u32(model, "HAKO_AIRCRAFT_WORKER_SPIN_USEC", 0U);
			{
				const char *step = host_value(model, "HAKO_AIRCRAFT_PHYSICS_STEP_USEC");
				link.physics_step_usec = (step == NULL) ? 0U : strtoull(step, NULL, 0);
			}
			link.truth_log_path = host_value(model, "HAKO_SENSOR_DEVICE_TRUTH_LOG");
			link.sensors_config_path = host_value(model, "HAKO_SENSOR_DEVICE_SENSORS");
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
			link.host_value = host_value;
			link.host_context = model;
#endif
			model->linked = hako_sensor_link_initialize(&link, &model->link);
		}
#else
		path = host_value(model, "HAKO_SENSOR_DEVICE_ASSET");
		if (path != NULL) {
			link.asset_name = path;
			link.robot_name = host_value(model, "HAKO_SENSOR_DEVICE_ROBOT");
			link.sensor_channel = host_u32(model,
				"HAKO_SENSOR_DEVICE_SENSOR_CHANNEL", UINT32_MAX);
			link.gps_channel = host_u32(model,
				"HAKO_SENSOR_DEVICE_GPS_CHANNEL", UINT32_MAX);
			link.actuator_channel = host_u32(model,
				"HAKO_SENSOR_DEVICE_ACTUATOR_CHANNEL", UINT32_MAX);
			if (link.robot_name != NULL && link.sensor_channel != UINT32_MAX &&
			    link.gps_channel != UINT32_MAX &&
			    link.actuator_channel != UINT32_MAX) {
				model->linked = hako_sensor_link_initialize(&link, &model->link);
			}
		}
#endif
#ifdef HAKO_SENSOR_DEVICE_MOTOR_STATUS
		/* athrill3 --hakoniwa <asset>: write the visual state to its PDU channel */
		model->visual.asset_name = host_value(model, "HAKO_SENSOR_DEVICE_PUBLISH_ASSET");
		model->visual.robot_name = host_value(model, "HAKO_SENSOR_DEVICE_VISUAL_ROBOT");
		if (model->visual.robot_name == NULL) {
			model->visual.robot_name = "DroneVisualStatePublisher";
		}
		model->visual.channel_id = host_u32(model, "HAKO_SENSOR_DEVICE_VISUAL_CHANNEL", 0U);
		model->visual.pdu_size = host_u32(model, "HAKO_SENSOR_DEVICE_VISUAL_PDU_SIZE", 32768U);
		model->publish = (model->visual.asset_name != NULL) ? TRUE : FALSE;
		model->fault_input.asset_name = model->visual.asset_name;
		model->fault_input.robot_name = host_value(model, "HAKO_SENSOR_DEVICE_FAULT_ROBOT");
		if (model->fault_input.robot_name == NULL) {
			model->fault_input.robot_name = "Drone";
		}
		model->fault_input.channel_id = host_u32(model, "HAKO_SENSOR_DEVICE_FAULT_CHANNEL", 3U);
		model->fault_input.pdu_size = host_u32(model, "HAKO_SENSOR_DEVICE_FAULT_PDU_SIZE", 256U);
		/* rotor faults from a file instead (no Hakoniwa runtime needed), e.g. Athrill Studio */
		model->fault_file = host_value(model, "HAKO_SENSOR_DEVICE_ROTOR_FAULT_FILE");
		model->fault_file_next_usec = 0U;
		{
			const char *flight_path = host_value(model, "HAKO_SENSOR_DEVICE_FLIGHT_TRACE_PATH");
			if (flight_path != NULL) {
				if (!restore && !open_trace(&model->flight, flight_path)) {
					if (model->linked) hako_sensor_link_cleanup(model->link);
					if (model->trace != NULL) {
						fclose(model->trace);
					}
					free(model);
					return -1;
				}
				model->flight_period_usec = host_u32(model,
					"HAKO_SENSOR_DEVICE_FLIGHT_TRACE_USEC", 10000U);
			}
		}
#endif
		if (path != NULL && !model->linked) {
			if (model->trace != NULL) fclose(model->trace);
#ifdef HAKO_SENSOR_DEVICE_MOTOR_STATUS
			if (model->flight != NULL) fclose(model->flight);
#endif
			free(model);
			return -1;
		}
	}
#endif
	devices_lock();
	model->next = devices;
	devices = model;
	devices_unlock();
	*instance = model;
	return 0;
}

static void destroy(void *instance)
{
	HakoSensorModel *model = instance;
	HakoSensorModel **entry;
	devices_lock();
	for (entry = &devices; *entry != NULL; entry = &(*entry)->next) {
		if (*entry == model) {
			*entry = model->next;
			break;
		}
	}
	devices_unlock();
#ifndef ATHRILL_HAKONIWA_PASSIVE
	if (model->linked) {
		hako_sensor_link_cleanup(model->link);
	}
#ifdef HAKO_SENSOR_DEVICE_INPROC
	free(model->ahead);
#endif
#endif
	if (model->trace != NULL) {
		(void)fclose(model->trace);
	}
#if !defined(ATHRILL_HAKONIWA_PASSIVE) && defined(HAKO_SENSOR_DEVICE_MOTOR_STATUS)
	if (model->flight != NULL) {
		(void)fclose(model->flight);
	}
#endif
	free(model);
}

static sint32 reset(void *instance)
{
	HakoSensorModel *model = instance;
	set_default_sample(model);
	memset(&model->gps, 0, sizeof(model->gps));
	memset(&model->actuator, 0, sizeof(model->actuator));
	model->has_gps = FALSE;
	model->noise_state = 0x2545F4914F6CDD1DULL;
	memset(&model->history, 0, sizeof(model->history));
	memset(model->instance_history, 0, sizeof(model->instance_history));
#ifndef ATHRILL_HAKONIWA_PASSIVE
#ifdef HAKO_SENSOR_DEVICE_INPROC
	if (hako_sensor_physics_cycle_usec() == 0U)	/* the conductor's world and its time go on */
#endif
	{
		model->has_pending = FALSE;
		model->pending.has_gps = FALSE;
		model->has_time_offset = FALSE;
		model->last_time_usec = 0U;
		model->time_offset_usec = 0U;
	}
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
	model->extension_next_usec = 0U;
#endif
	model->pending.motor_count = 0U;
	model->motor_count = 0U;
#ifdef HAKO_SENSOR_DEVICE_MOTOR_STATUS
	model->flight_started = FALSE;
#endif
#endif
	return 0;
}

static sint32 tick(void *instance, uint64 now,
	AthrillDeviceTickResult *result)
{
	HakoSensorModel *model = instance;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	if (model->output_failed) {
		return -1;
	}
#ifndef ATHRILL_HAKONIWA_PASSIVE
	if (model->linked) {
		return linked_tick(model, now, result);
	}
#else
	(void)model;
	(void)now;
#endif
	return 0;
}

static sint32 sensor_sample(void *instance, AthrillDeviceSensorSample *sample);
static sint32 sensor_sample_at(void *instance, uint64 time,
	AthrillDeviceSensorSample *sample);
static sint32 gps_sample(void *instance, AthrillDeviceGpsSample *sample);

sint32 hako_sensor_device_sensor_sample(void *device, AthrillDeviceSensorSample *sample)
{
	return (device == NULL) ? -1 : sensor_sample(device, sample);
}

sint32 hako_sensor_device_gps_sample(void *device, AthrillDeviceGpsSample *sample)
{
	return (device == NULL) ? -1 : gps_sample(device, sample);
}

/* Sensor instance index's value with the latched sample; the device's own on the bench. */
sint32 hako_sensor_device_instance_sample(void *device, uint32 index, AthrillDeviceSensorSample *sample)
{
#ifndef ATHRILL_HAKONIWA_PASSIVE
	HakoSensorModel *model = device;
	const HakoSensorSample *source;
	uint32 i;
	if (model == NULL || sample == NULL) {
		return -1;
	}
	if (model->bench) {
		return sensor_sample(model, sample);
	}
	if (index >= model->instance_count) {
		return -1;
	}
	source = &model->instances[index].sensor;
	for (i = 0U; i < 3U; i++) {
		sample->acceleration[i] = source->acc[i];
		sample->angular_velocity[i] = source->gyro[i];
		sample->magnetic_field[i] = source->mag[i];
	}
	sample->pressure_hpa = source->abs_pressure;
	sample->temperature_c = source->temperature;
	return 0;
#else
	(void)index;
	return hako_sensor_device_sensor_sample(device, sample);
#endif
}

/* [ADV-FIFO-007] The instance sample at target time, interpolated between latches. */
sint32 hako_sensor_device_instance_sample_at(void *device, uint32 index, uint64 time,
	AthrillDeviceSensorSample *sample)
{
#ifndef ATHRILL_HAKONIWA_PASSIVE
	HakoSensorModel *model = device;
	if (model == NULL || sample == NULL) {
		return -1;
	}
	if (model->bench) {
		return sensor_sample(model, sample);
	}
	if (index >= HAKO_SENSOR_INSTANCE_MAX) {
		return -1;
	}
	return hako_sensor_history_sample_at(&model->instance_history[index],
		time, sample);
#else
	(void)index;
	return (device == NULL) ? -1 : sensor_sample_at(device, time, sample);
#endif
}

sint32 hako_sensor_device_instance_gps_sample(void *device, uint32 index, AthrillDeviceGpsSample *sample)
{
#ifndef ATHRILL_HAKONIWA_PASSIVE
	HakoSensorModel *model = device;
	if (model == NULL || sample == NULL) {
		return -1;
	}
	if (model->bench) {
		return gps_sample(model, sample);
	}
	if (index >= model->instance_count || !model->instance_has_gps[index]) {
		return -1;
	}
	*sample = model->instance_gps[index];
	return 0;
#else
	(void)index;
	return hako_sensor_device_gps_sample(device, sample);
#endif
}

static sint32 sensor_sample(void *instance, AthrillDeviceSensorSample *sample)
{
	HakoSensorModel *model = instance;
	if (sample == NULL) {
		return -1;
	}
	if (model->bench) {
		bench_sample(model, sample);
	} else {
		*sample = model->sample;
	}
	return 0;
}

static sint32 sensor_sample_at(void *instance, uint64 time,
	AthrillDeviceSensorSample *sample)
{
	HakoSensorModel *model = instance;
	if (model->bench) {
		return sensor_sample(model, sample);
	}
	return hako_sensor_history_sample_at(&model->history, time, sample);
}

static sint32 gps_sample(void *instance, AthrillDeviceGpsSample *sample)
{
	HakoSensorModel *model = instance;
	if (sample == NULL) {
		return -1;
	}
	if (model->bench) {
		memset(sample, 0, sizeof(*sample));
		sample->time_usec = athrill_clock_to_usec(model->rate, model->target_ops->time_now(model->target)) + 1U;
		sample->latitude_deg_e7 = BENCH_LAT;
		sample->longitude_deg_e7 = BENCH_LON;
		sample->altitude_mm = BENCH_ALT;
		sample->horizontal_accuracy_cm = 100U;
		sample->vertical_accuracy_cm = 150U;
		sample->fix_type = 3U;
		sample->satellites = 12U;
		return 0;
	}
	if (!model->has_gps) {
		return -1;
	}
	*sample = model->gps;
	return 0;
}

static sint32 actuator_output(void *instance, const float32 *values,
	uint32 count)
{
	HakoSensorModel *model = instance;
	uint32 copied = count < HAKO_ACTUATOR_CHANNELS ? count :
		HAKO_ACTUATOR_CHANNELS;
	if (values == NULL) {
		return -1;
	}
	memset(model->actuator.controls, 0, sizeof(model->actuator.controls));
	memcpy(model->actuator.controls, values,
		copied * sizeof(model->actuator.controls[0]));
	model->actuator.mode = HAKO_ACTUATOR_ARMED;
	return 0;
}

static const AthrillDeviceValueProviderOps value_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceValueProviderOps), sensor_sample, gps_sample,
	actuator_output, sensor_sample_at
};

#if defined(HAKO_SENSOR_DEVICE_MOTOR_STATUS) && !defined(ATHRILL_HAKONIWA_PASSIVE)
/* ABI 1.21: the aircraft's motors with the latched sample, for an ESC */
static sint32 motor_status(void *instance, uint32 motor, AthrillDeviceMotorStatus *status)
{
	HakoSensorModel *model = instance;
	const HakoMotorStatusSample *m;
	if (status == NULL || motor >= model->motor_count) {
		return -1;
	}
	m = &model->motors[motor];
	status->rpm = m->rpm;
	status->current_a = m->current_a;
	status->voltage_v = m->voltage_v;
	status->duty = m->duty;
	status->has_current = m->has_current ? TRUE : FALSE;
	return 0;
}

static const AthrillDeviceMotorStatusOps motor_status_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMotorStatusOps), motor_status
};

/*
 * ABI 1.20: the rotor faults from outside as an ESC fault model (the ESC's
 * fault-model names this node): scale 0 stops the motor (value 0, its
 * telemetry request kept), a scale between 0 and 1 scales its throttle.
 */
static sint32 fault_command(void *instance, uint32 motor, uint64 time,
	AthrillDeviceEscCommand *command, AthrillDeviceEscFaultAction *action)
{
	HakoSensorModel *model = instance;
	float scale;
	(void)time;
	if (command == NULL || action == NULL) {
		return -1;
	}
	*action = ATHRILL_DEVICE_ESC_FAULT_PASS;
	if (!command->valid || motor >= model->fault_count) {
		return 0;
	}
	scale = model->fault_scale[motor];
	if (!(scale < 1.0F) || command->value < 48U) {
		return 0;
	}
	command->value = (scale <= 0.0F) ? 0U :
		(uint16)(48U + (uint32)((float)(command->value - 48U) * scale));
	*action = ATHRILL_DEVICE_ESC_FAULT_REPLACE;
	return 0;
}

static sint32 fault_telemetry(void *instance, uint32 motor, uint64 time,
	AthrillDeviceEscTelemetry *telemetry, AthrillDeviceEscFaultAction *action)
{
	(void)instance;
	(void)motor;
	(void)time;
	(void)telemetry;
	*action = ATHRILL_DEVICE_ESC_FAULT_PASS;	/* the physics reports the motor */
	return 0;
}

static const AthrillDeviceEscFaultOps esc_fault_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceEscFaultOps), fault_command, fault_telemetry
};

static sint32 connect_model(void *instance, const AthrillDeviceConnectArgs *args)
{
	const AthrillDeviceResourceOps *r = args->resources;
	if (r == NULL || r->struct_size < offsetof(AthrillDeviceResourceOps, motor_status_provide) +
	    sizeof(r->motor_status_provide) || r->motor_status_provide == NULL) {
		return 0;	/* an older runtime: no motor state, no fault hook offered */
	}
	if (r->esc_fault_provide(args->context, &esc_fault_ops, instance) != 0) {
		return -1;
	}
	return r->motor_status_provide(args->context, &motor_status_ops, instance);
}
#define HAKO_SENSOR_CONNECT connect_model
#else
#define HAKO_SENSOR_CONNECT NULL
#endif

static void gps_fields(const AthrillStateIo *io, AthrillDeviceGpsSample *gps)
{
	ATHRILL_STATE_S32(io, gps, latitude_deg_e7);
	ATHRILL_STATE_S32(io, gps, longitude_deg_e7);
	ATHRILL_STATE_S32(io, gps, altitude_mm);
	ATHRILL_STATE_U32(io, gps, horizontal_accuracy_cm, UINT32_MAX);
	ATHRILL_STATE_U32(io, gps, vertical_accuracy_cm, UINT32_MAX);
	ATHRILL_STATE_U32(io, gps, speed_cm_s, UINT32_MAX);
	ATHRILL_STATE_S32(io, gps, velocity_north_cm_s);
	ATHRILL_STATE_S32(io, gps, velocity_east_cm_s);
	ATHRILL_STATE_S32(io, gps, velocity_down_cm_s);
	ATHRILL_STATE_U32(io, gps, course_cdeg, UINT32_MAX);
	ATHRILL_STATE_U32(io, gps, fix_type, UINT32_MAX);
	ATHRILL_STATE_U32(io, gps, satellites, UINT32_MAX);
	ATHRILL_STATE_U64(io, gps, time_usec);
}

#ifndef ATHRILL_HAKONIWA_PASSIVE
/* A C bool, like a C++ bool, is smaller than the host's int. */
static bool state_bool(const AthrillStateIo *io, const char *name, bool *field)
{
	int flag = io->mode == ATHRILL_STATE_ASK || io->mode == ATHRILL_STATE_SAVE ? *field : 0;
	uint64 bits = io->value(io->context, name, ATHRILL_STATE_TYPE_BOOL, &flag, 1U);
	if (io->mode == ATHRILL_STATE_LOAD) {
		*field = flag != 0;
	}
	return bits != 0U;
}

#define SENSOR_BOOL(io, object, member) state_bool(io, #member, &(object)->member)

static void hil_sensor_fields(const AthrillStateIo *io, HakoSensorSample *sample)
{
	ATHRILL_STATE_U64(io, sample, time_usec);
	for (uint32 i = 0U; i < 3U; ++i) {
		ATHRILL_STATE_F32(io, sample, acc[i]);
		ATHRILL_STATE_F32(io, sample, gyro[i]);
		ATHRILL_STATE_F32(io, sample, mag[i]);
	}
	ATHRILL_STATE_F32(io, sample, abs_pressure);
	ATHRILL_STATE_F32(io, sample, diff_pressure);
	ATHRILL_STATE_F32(io, sample, pressure_alt);
	ATHRILL_STATE_F32(io, sample, temperature);
	ATHRILL_STATE_U32(io, sample, fields_updated, UINT32_MAX);
	ATHRILL_STATE_U8(io, sample, id, UINT8_MAX);
}

static void hil_gps_fields(const AthrillStateIo *io, HakoGpsSample *gps)
{
	ATHRILL_STATE_U64(io, gps, time_usec);
	ATHRILL_STATE_S32(io, gps, lat);
	ATHRILL_STATE_S32(io, gps, lon);
	ATHRILL_STATE_S32(io, gps, alt);
	ATHRILL_STATE_U16(io, gps, eph, UINT16_MAX);
	ATHRILL_STATE_U16(io, gps, epv, UINT16_MAX);
	ATHRILL_STATE_U16(io, gps, vel, UINT16_MAX);
	/* The interface has no signed 16-bit type. Keep the bits. */
	ATHRILL_STATE_U16(io, gps, vn, UINT16_MAX);
	ATHRILL_STATE_U16(io, gps, ve, UINT16_MAX);
	ATHRILL_STATE_U16(io, gps, vd, UINT16_MAX);
	ATHRILL_STATE_U16(io, gps, cog, UINT16_MAX);
	ATHRILL_STATE_U8(io, gps, satellites_visible, UINT8_MAX);
	ATHRILL_STATE_U8(io, gps, id, UINT8_MAX);
	ATHRILL_STATE_U8(io, gps, yaw, UINT8_MAX);
	ATHRILL_STATE_U8(io, gps, fix_type, UINT8_MAX);
}

static void motor_fields(const AthrillStateIo *io, HakoMotorStatusSample *motor)
{
	ATHRILL_STATE_F32(io, motor, rpm);
	ATHRILL_STATE_F32(io, motor, current_a);
	ATHRILL_STATE_F32(io, motor, voltage_v);
	ATHRILL_STATE_F32(io, motor, duty);
	SENSOR_BOOL(io, motor, has_current);
}

static void instance_fields(const AthrillStateIo *io, HakoInstanceValue *value)
{
	hil_sensor_fields(io, &value->sensor);
	if (SENSOR_BOOL(io, value, has_gps)) {
		hil_gps_fields(io, &value->gps);
	}
}

static void pending_fields(const AthrillStateIo *io, HakoPendingSample *sample)
{
	hil_sensor_fields(io, &sample->sensor);
	if (SENSOR_BOOL(io, sample, has_gps)) {
		hil_gps_fields(io, &sample->gps);
	}
	uint32 motors = ATHRILL_STATE_U32(io, sample, motor_count, HAKO_MOTOR_STATUS_MAX);
	for (uint32 i = 0U; i < motors; ++i) {
		motor_fields(io, &sample->motors[i]);
	}
	uint32 instances = ATHRILL_STATE_U32(io, sample, instance_count, HAKO_SENSOR_INSTANCE_MAX);
	for (uint32 i = 0U; i < instances; ++i) {
		instance_fields(io, &sample->instances[i]);
	}
	if (ATHRILL_STATE_BOOL(io, sample, has_pose)) {
		ATHRILL_STATE_F64(io, sample, pose.x);
		ATHRILL_STATE_F64(io, sample, pose.y);
		ATHRILL_STATE_F64(io, sample, pose.z);
		ATHRILL_STATE_F64(io, sample, pose.roll);
		ATHRILL_STATE_F64(io, sample, pose.pitch);
		ATHRILL_STATE_F64(io, sample, pose.yaw);
	}
}

#ifdef HAKO_SENSOR_DEVICE_INPROC
static void ahead_fields(const AthrillStateIo *io, HakoSensorModel *model)
{
	uint32 count = ATHRILL_STATE_U32(io, model, ahead_count, 65536U);
	ATHRILL_STATE_U64(io, model, ahead_last_usec);
	if (io->mode == ATHRILL_STATE_LOAD && count > model->ahead_room) {
		HakoPendingSample *ahead = realloc(model->ahead, count * sizeof(*ahead));
		if (ahead == NULL) {
			model->ahead_count = 0U;
			io->refuse(io->context, "cannot allocate the samples ahead");
			return;
		}
		model->ahead = ahead;
		model->ahead_room = count;
	}
	HakoPendingSample scratch = {0};
	for (uint32 i = 0U; i < count; ++i) {
		pending_fields(io, io->mode == ATHRILL_STATE_CHECK ? &scratch : &model->ahead[i]);
	}
}
#endif
#endif

static void sensor_ask(void *instance, const AthrillStateIo *io)
{
	HakoSensorModel *model = instance;
	if (model->output_failed) {
		io->refuse(io->context, "a trace could not be opened");
	}
#ifndef ATHRILL_HAKONIWA_PASSIVE
#ifndef HAKO_SENSOR_DEVICE_SNAPSHOT
	if (model->linked) {
		io->refuse(io->context, "this build's link to the vehicle has no save and restore");
	}
#endif
#ifdef HAKO_SENSOR_DEVICE_MOTOR_STATUS
	if (model->publish) {
		io->refuse(io->context, "Hakoniwa's shared memory is in use");
	}
	if (model->fault_file != NULL && io->outside != NULL) {
		io->outside(io->context, "file", model->fault_file);
	}
#endif
#endif
}

static void sensor_fields(void *instance, const AthrillStateIo *io)
{
	HakoSensorModel *model = instance;
#ifndef ATHRILL_HAKONIWA_PASSIVE
	int linked = model->linked;
	if (io->value(io->context, "linked", ATHRILL_STATE_TYPE_BOOL, &linked, 1U) != (uint64)model->linked) {
		io->refuse(io->context, "the link to the vehicle differs");
	}
#ifdef HAKO_SENSOR_DEVICE_INPROC
	uint64 cycle = hako_sensor_physics_cycle_usec();
	if (io->value(io->context, "physics_cycle_usec", ATHRILL_STATE_TYPE_U64, &cycle, UINT64_MAX)
	    != hako_sensor_physics_cycle_usec()) {
		io->refuse(io->context, "the physics cycle differs");
	}
#endif
#endif
	hako_sensor_sample_fields(io, &model->sample);
	if (ATHRILL_STATE_BOOL(io, model, has_gps)) {
		gps_fields(io, &model->gps);
	}
	ATHRILL_STATE_U64(io, model, actuator.time_usec);
	for (uint32 i = 0U; i < HAKO_ACTUATOR_CHANNELS; ++i) {
		ATHRILL_STATE_F32(io, model, actuator.controls[i]);
	}
	ATHRILL_STATE_U8(io, model, actuator.mode, UINT8_MAX);
	ATHRILL_STATE_U64(io, model, actuator.flags);
	ATHRILL_STATE_U64(io, model, noise_state);
	hako_sensor_history_fields(io, &model->history);
	for (uint32 i = 0U; i < HAKO_SENSOR_INSTANCE_MAX; ++i) {
		hako_sensor_history_fields(io, &model->instance_history[i]);
	}
#ifndef ATHRILL_HAKONIWA_PASSIVE
	if (ATHRILL_STATE_BOOL(io, model, has_pending)) {
		pending_fields(io, &model->pending);
	}
#ifdef HAKO_SENSOR_DEVICE_INPROC
	ahead_fields(io, model);
#endif
	ATHRILL_STATE_BOOL(io, model, has_time_offset);
	ATHRILL_STATE_U64(io, model, time_offset_usec);
	ATHRILL_STATE_U64(io, model, last_time_usec);
#ifdef HAKO_SENSOR_DEVICE_AIRCRAFT_EXTENSION_NAME
	ATHRILL_STATE_U64(io, model, extension_next_usec);
#endif
	uint32 motors = ATHRILL_STATE_U32(io, model, motor_count, HAKO_MOTOR_STATUS_MAX);
	for (uint32 i = 0U; i < motors; ++i) {
		motor_fields(io, &model->motors[i]);
	}
	uint32 instances = ATHRILL_STATE_U32(io, model, instance_count, HAKO_SENSOR_INSTANCE_MAX);
	for (uint32 i = 0U; i < instances; ++i) {
		instance_fields(io, &model->instances[i]);
	}
	for (uint32 i = 0U; i < HAKO_SENSOR_INSTANCE_MAX; ++i) {
		if (ATHRILL_STATE_BOOL(io, model, instance_has_gps[i])) {
			gps_fields(io, &model->instance_gps[i]);
		}
	}
#ifdef HAKO_SENSOR_DEVICE_MOTOR_STATUS
	ATHRILL_STATE_U32(io, model, sequence, UINT32_MAX);
	uint32 faults = ATHRILL_STATE_U32(io, model, fault_count, HAKO_MOTOR_STATUS_MAX);
	for (uint32 i = 0U; i < faults; ++i) {
		ATHRILL_STATE_F32(io, model, fault_scale[i]);
	}
	ATHRILL_STATE_U64(io, model, fault_file_next_usec);
	ATHRILL_STATE_BOOL(io, model, flight_started);
	ATHRILL_STATE_U64(io, model, flight_next_usec);
#endif
#endif
}

static void sensor_loaded(void *instance)
{
	HakoSensorModel *model = instance;
	const char *path = host_value(model, "HAKO_SENSOR_DEVICE_TRACE_PATH");
	if (path != NULL && !open_trace(&model->trace, path)) {
		model->output_failed = TRUE;
	}
#if !defined(ATHRILL_HAKONIWA_PASSIVE) && defined(HAKO_SENSOR_DEVICE_MOTOR_STATUS)
	path = host_value(model, "HAKO_SENSOR_DEVICE_FLIGHT_TRACE_PATH");
	if (path != NULL && !open_trace(&model->flight, path)) {
		model->output_failed = TRUE;
	}
#endif
}

static void sensor_parts(void *instance, const AthrillStateParts *parts)
{
#if defined(HAKO_SENSOR_DEVICE_SNAPSHOT) && !defined(ATHRILL_HAKONIWA_PASSIVE)
	HakoSensorModel *model = instance;
	if (model->linked && hako_sensor_physics_cycle_usec() == 0U) {
		hako_sensor_link_state_parts(model->link, parts);
	}
#else
	(void)instance;
	(void)parts;
#endif
}

#if defined(HAKO_SENSOR_DEVICE_SNAPSHOT) && !defined(ATHRILL_HAKONIWA_PASSIVE)
void hako_sensor_device_state(const AthrillStateParts *parts)
{
	HakoSensorModel *linked = NULL;
	for (HakoSensorModel *model = devices; model != NULL; model = model->next) {
		if (!model->linked) {
			continue;
		}
		if (linked != NULL) {
			parts->refuse(parts->context, "link", "", "more than one linked sensor device");
			return;
		}
		linked = model;
	}
	if (linked != NULL) {
		hako_sensor_link_state_parts(linked->link, parts);
	}
}
#endif

static const AthrillDeviceStateOps sensor_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps),
#ifdef ATHRILL_HAKONIWA_PASSIVE
	"hakoniwa,sensor-device",
#elif defined(HAKO_SENSOR_DEVICE_MOTOR_STATUS)
	"hakoniwa,sensor-device-motor",
#else
	"hakoniwa,sensor-device-linked",
#endif
	1, sensor_ask, sensor_fields, sensor_loaded, sensor_parts
};

static const AthrillDeviceModelOps model_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "hakoniwa-sensor-device", "2", NULL,
	create, destroy, NULL, NULL, NULL, NULL, HAKO_SENSOR_CONNECT, reset, tick, NULL,
	&value_ops, &sensor_state
};

static const char *const compatibles[] = { "hakoniwa,sensor-device" };
static const char *const register_compatibles[] = { "hakoniwa,sensor-registers" };
static const char *const instance_compatibles[] = { "hakoniwa,sensor-instance" };
static const AthrillDeviceModelRegistration registrations[] = {
	{compatibles, 1U, &model_ops},
	{register_compatibles, 1U, &hako_sensor_registers_model_ops},
	{instance_compatibles, 1U, &hako_sensor_instance_model_ops}
};

#if defined(_WIN32)
#define ATHRILL_PLUGIN_EXPORT __declspec(dllexport)
#else
#define ATHRILL_PLUGIN_EXPORT __attribute__((visibility("default")))
#endif

ATHRILL_PLUGIN_EXPORT const AthrillDevicePlugin athrill_device_plugin_v1 = {
	ATHRILL_DEVICE_PLUGIN_MAGIC, ATHRILL_DEVICE_ABI_MAJOR,
	ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDevicePlugin),
	"hakoniwa-sensor-device", "2", registrations, 3U
};

#if defined(HAKO_SENSOR_DEVICE_DRONE) || defined(HAKO_SENSOR_DEVICE_PHYSICS)
/* Optional plugin entry points, independent of the ABI 1.x structures. The Gazebo link and the
 * link to an IPhysics have one vehicle for the process: it may belong to any one of the machines. */
ATHRILL_PLUGIN_EXPORT const uint32 athrill_device_plugin_multi_instance_v1 = 1U;
ATHRILL_PLUGIN_EXPORT const uint32 athrill_device_plugin_process_state_v1 = 1U;
#endif

#ifdef HAKO_SENSOR_DEVICE_DRONE
ATHRILL_PLUGIN_EXPORT void athrill_device_plugin_finish_v1(const AthrillDeviceModelOps *ops, void *instance)
{
	if (ops == &model_ops) {
		HakoSensorModel *model = instance;
		hako_sensor_link_finish(model->link);
	}
	else if (ops == &hako_sensor_registers_model_ops) {
		hako_sensor_registers_finish(instance);
	}
}
#endif
