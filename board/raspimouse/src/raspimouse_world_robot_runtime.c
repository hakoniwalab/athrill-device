/*
 * The Raspberry Pi Mouse's world in the Hakoniwa Robot Runtime
 * (https://github.com/hakoniwalab/hakoniwa-robot-runtime): its embedded C API
 * runs the physics (MuJoCo) in Athrill's process, in the caller's thread.
 *
 * The manifest has two velocity actuators, left_wheel and right_wheel, whose
 * positive speed is forward. It may have four range sensors: ls, lf, rf and rs
 * (left, left front, right front, right). For the trace it may have the state of
 * a body body_state/base_footprint. Host values:
 *   DEVICE_CONFIG_RASPIMOUSE_MANIFEST         the manifest's path
 *   DEVICE_CONFIG_RASPIMOUSE_SENSOR_LIBRARY   optional: a library that brings the
 *   DEVICE_CONFIG_RASPIMOUSE_SENSOR_FUNCTION  sensor implementations which the
 *                                             manifest names, and its function
 *                                             int32_t f(void) that registers them
 *   DEVICE_CONFIG_RASPIMOUSE_TRACE_FILE       optional: a line for each step
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "raspimouse_world.h"

#include <hakoniwa/robot_runtime/embedded/runtime.h>

#include <dlfcn.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static const char *const wheel_names[RASPIMOUSE_WHEELS] = { "left_wheel", "right_wheel" };
static const char *const sensor_names[RASPIMOUSE_SENSORS] = { "ls", "lf", "rf", "rs" };

struct RaspimouseWorld {
	HakoRobotRuntime *runtime;
	const HakoRobotRuntimeTypedIo *commands[RASPIMOUSE_WHEELS];
	const HakoRobotRuntimeTypedIo *wheels[RASPIMOUSE_WHEELS];
	const HakoRobotRuntimeTypedIo *sensors[RASPIMOUSE_SENSORS];	/* NULL: the manifest has no such sensor */
	const HakoRobotRuntimeTypedIo *body;	/* NULL: the manifest has none */
	uint32 step_usec;
	FILE *trace;
};

static const char *host_value(const AthrillDeviceTargetOps *target_ops, void *target, const char *key)
{
	const char *value = NULL;

	return (target_ops->host_value(target, key, &value) == 0) ? value : NULL;
}

static sint32 runtime_failed(const char *what)
{
	fprintf(stderr, "ERROR: Raspberry Pi Mouse: %s: %s\n", what, hako_robot_runtime_last_error());
	return -1;
}

/* The library stays loaded: the runtime uses what it has registered. */
static sint32 register_sensors(const char *path, const char *name)
{
	int32_t (*function)(void);
	void *library;

	if (path == NULL) {
		return 0;
	}
	library = dlopen(path, RTLD_NOW | RTLD_LOCAL);
	if (library == NULL) {
		fprintf(stderr, "ERROR: DEVICE_CONFIG_RASPIMOUSE_SENSOR_LIBRARY: %s\n", dlerror());
		return -1;
	}
	*(void **)&function = (name != NULL) ? dlsym(library, name) : NULL;
	if (function == NULL) {
		fprintf(stderr, "ERROR: DEVICE_CONFIG_RASPIMOUSE_SENSOR_FUNCTION: %s is not in %s\n", (name != NULL) ? name : "(none)", path);
		return -1;
	}
	return (function() == HAKO_ROBOT_RUNTIME_OK) ? 0 : runtime_failed(name);
}

static sint32 bind(RaspimouseWorld *world, HakoRobotRuntimeIoKind kind, const char *name,
	HakoRobotRuntimeIoDirection direction, HakoRobotRuntimeDataType type, size_t size,
	const HakoRobotRuntimeTypedIo **typed)
{
	const HakoRobotRuntimeIo *io = NULL;

	if ((hako_robot_runtime_find_io(world->runtime, kind, name, &io) != HAKO_ROBOT_RUNTIME_OK) ||
	    (hako_robot_runtime_bind_io(world->runtime, io, direction, type, HAKO_ROBOT_RUNTIME_DATA_FIXED, size, typed) != HAKO_ROBOT_RUNTIME_OK)) {
		return -1;
	}
	return 0;
}

static sint32 bind_wheels(RaspimouseWorld *world)
{
	uint32 i;

	for (i = 0U; i < RASPIMOUSE_WHEELS; i++) {
		if ((bind(world, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND, wheel_names[i], HAKO_ROBOT_RUNTIME_IO_WRITE,
			HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, sizeof(HakoRobotRuntimeActuatorCommandV1), &world->commands[i]) != 0) ||
		    (bind(world, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_STATE, wheel_names[i], HAKO_ROBOT_RUNTIME_IO_READ,
			HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, sizeof(HakoRobotRuntimeActuatorStateV1), &world->wheels[i]) != 0)) {
			return runtime_failed(wheel_names[i]);
		}
	}
	return 0;
}

static void bind_sensors(RaspimouseWorld *world)
{
	uint32 i;

	for (i = 0U; i < RASPIMOUSE_SENSORS; i++) {
		(void)bind(world, HAKO_ROBOT_RUNTIME_IO_SENSOR, sensor_names[i], HAKO_ROBOT_RUNTIME_IO_READ,
			HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1, sizeof(HakoRobotRuntimeRangeV1), &world->sensors[i]);
	}
}

static sint32 open_trace(RaspimouseWorld *world, const char *path)
{
	if (path == NULL) {
		return 0;
	}
	(void)bind(world, HAKO_ROBOT_RUNTIME_IO_BODY_STATE, "body_state/base_footprint", HAKO_ROBOT_RUNTIME_IO_READ,
		HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1, sizeof(HakoRobotRuntimeBodyStateV1), &world->body);
	world->trace = fopen(path, "w");
	if (world->trace == NULL) {
		fprintf(stderr, "ERROR: DEVICE_CONFIG_RASPIMOUSE_TRACE_FILE: cannot write %s\n", path);
		return -1;
	}
	fprintf(world->trace, "time_usec,left_command_rad_s,right_command_rad_s,left_wheel_rad,right_wheel_rad,x_m,y_m,yaw_rad,"
		"left_m,left_front_m,right_front_m,right_m\n");
	return 0;
}

RaspimouseWorld *raspimouse_world_open(const AthrillDeviceTargetOps *target_ops, void *target)
{
	const char *manifest = host_value(target_ops, target, "DEVICE_CONFIG_RASPIMOUSE_MANIFEST");
	RaspimouseWorld *world;
	uint64_t now = 0U;
	uint64_t step = 0U;

	if (manifest == NULL) {
		fprintf(stderr, "ERROR: the Raspberry Pi Mouse's body needs DEVICE_CONFIG_RASPIMOUSE_MANIFEST\n");
		return NULL;
	}
	if (hako_robot_runtime_abi_version() != HAKO_ROBOT_RUNTIME_EMBEDDED_ABI_VERSION) {
		fprintf(stderr, "ERROR: the Robot Runtime has another ABI version than this library was built for\n");
		return NULL;
	}
	if (register_sensors(host_value(target_ops, target, "DEVICE_CONFIG_RASPIMOUSE_SENSOR_LIBRARY"),
		host_value(target_ops, target, "DEVICE_CONFIG_RASPIMOUSE_SENSOR_FUNCTION")) != 0) {
		return NULL;
	}
	world = calloc(1U, sizeof(*world));
	if (world == NULL) {
		return NULL;
	}
	if ((hako_robot_runtime_create(manifest, &world->runtime) != HAKO_ROBOT_RUNTIME_OK) ||
	    (hako_robot_runtime_get_time(world->runtime, &now, &step) != HAKO_ROBOT_RUNTIME_OK)) {
		(void)runtime_failed(manifest);
		raspimouse_world_close(world);
		return NULL;
	}
	world->step_usec = (uint32)step;
	bind_sensors(world);
	if ((bind_wheels(world) != 0) ||
	    (open_trace(world, host_value(target_ops, target, "DEVICE_CONFIG_RASPIMOUSE_TRACE_FILE")) != 0)) {
		raspimouse_world_close(world);
		return NULL;
	}
	return world;
}

void raspimouse_world_close(RaspimouseWorld *world)
{
	if (world->trace != NULL) {
		(void)fclose(world->trace);
	}
	hako_robot_runtime_destroy(world->runtime);
	free(world);
}

uint32 raspimouse_world_step_usec(const RaspimouseWorld *world)
{
	return world->step_usec;
}

sint32 raspimouse_world_reset(RaspimouseWorld *world)
{
	return (hako_robot_runtime_reset(world->runtime, 0U) == HAKO_ROBOT_RUNTIME_OK) ? 0 : runtime_failed("reset");
}

sint32 raspimouse_world_distance(RaspimouseWorld *world, uint32 sensor, double *distance)
{
	HakoRobotRuntimeRangeV1 range;
	int32_t result;

	if (world->sensors[sensor] == NULL) {
		return -1;
	}
	result = hako_robot_runtime_read_typed(world->runtime, world->sensors[sensor], &range, sizeof(range));
	if (result == HAKO_ROBOT_RUNTIME_NOT_READY) {
		*distance = INFINITY;		/* before its first sample */
		return 0;
	}
	if (result != HAKO_ROBOT_RUNTIME_OK) {
		return runtime_failed(sensor_names[sensor]);
	}
	*distance = range.range_m;
	return 0;
}

static double yaw(const HakoRobotRuntimeBodyStateV1 *body)
{
	const double *q = body->orientation_xyzw;

	return atan2(2.0 * ((q[3] * q[2]) + (q[0] * q[1])), 1.0 - (2.0 * ((q[1] * q[1]) + (q[2] * q[2]))));
}

static sint32 write_trace(RaspimouseWorld *world, const double speeds[RASPIMOUSE_WHEELS])
{
	HakoRobotRuntimeActuatorStateV1 wheels[RASPIMOUSE_WHEELS];
	HakoRobotRuntimeBodyStateV1 body = { 0 };
	uint32 i;

	for (i = 0U; i < RASPIMOUSE_WHEELS; i++) {
		if (hako_robot_runtime_read_typed(world->runtime, world->wheels[i], &wheels[i], sizeof(wheels[i])) != HAKO_ROBOT_RUNTIME_OK) {
			return runtime_failed(wheel_names[i]);
		}
	}
	if ((world->body != NULL) &&
	    (hako_robot_runtime_read_typed(world->runtime, world->body, &body, sizeof(body)) != HAKO_ROBOT_RUNTIME_OK)) {
		return runtime_failed("body_state");
	}
	fprintf(world->trace, "%llu,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", (unsigned long long)wheels[0].sample_time_usec,
		speeds[RASPIMOUSE_LEFT], speeds[RASPIMOUSE_RIGHT], wheels[RASPIMOUSE_LEFT].position_rad, wheels[RASPIMOUSE_RIGHT].position_rad,
		body.position_m[0], body.position_m[1], yaw(&body));
	for (i = 0U; i < RASPIMOUSE_SENSORS; i++) {
		double distance = INFINITY;

		if ((world->sensors[i] != NULL) && (raspimouse_world_distance(world, i, &distance) != 0)) {
			return -1;
		}
		fprintf(world->trace, ",%.17g", distance);
	}
	fprintf(world->trace, "\n");
	return 0;
}

sint32 raspimouse_world_step(RaspimouseWorld *world, const double speeds[RASPIMOUSE_WHEELS])
{
	HakoRobotRuntimeActuatorCommandV1 command;
	uint32 i;

	command.command_type = HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY;
	for (i = 0U; i < RASPIMOUSE_WHEELS; i++) {
		command.value = speeds[i];
		if (hako_robot_runtime_write_typed(world->runtime, world->commands[i], &command, sizeof(command)) != HAKO_ROBOT_RUNTIME_OK) {
			return runtime_failed(wheel_names[i]);
		}
	}
	if (hako_robot_runtime_step(world->runtime, 1U) != HAKO_ROBOT_RUNTIME_OK) {
		return runtime_failed("step");
	}
	return (world->trace != NULL) ? write_trace(world, speeds) : 0;
}
