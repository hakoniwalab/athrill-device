/*
 * The link (hako_sensor_device_link.h) to a robot's world in the Hakoniwa Robot
 * Runtime (https://github.com/hakoniwalab/hakoniwa-robot-runtime): its embedded
 * C API runs the physics (MuJoCo) in Athrill's process, in the caller's thread.
 *
 * aircraft_config_path is the runtime's manifest. Each step of the physics is a
 * sample. Here are the functions of the link that a robot without a flight
 * controller needs: its sensors and actuators have names, and there is no IMU
 * sample for the whole vehicle.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "hako_sensor_device_link_robot_runtime.h"

#include <dlfcn.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define WHEELS_MAX 16U
#define RANGES_MAX 16U
#define REASON_SIZE 256U
#define LIBRARIES_MAX 8U

typedef struct {
	const HakoRobotRuntimeTypedIo *command;
	const HakoRobotRuntimeTypedIo *state;
} Wheel;

typedef struct {
	HakoRobotRuntime *runtime;
	uint64_t time_usec;		/* of the last step */
	uint32_t step_usec;
	uint32_t wheel_count;
	uint32_t range_count;
	Wheel wheels[WHEELS_MAX];
	const HakoRobotRuntimeTypedIo *ranges[RANGES_MAX];
	const HakoRobotRuntimeTypedIo *body;	/* NULL: the manifest has none */
	bool failed;
	char reason[REASON_SIZE];
} RobotLink;

static bool runtime_failed(const char *what)
{
	fprintf(stderr, "ERROR: hako_sensor_device: Robot Runtime: %s: %s\n", what, hako_robot_runtime_last_error());
	return false;
}

typedef int32_t (*RegisterFunction)(void);

/* Calls it for the first of the process's worlds only: the runtime takes an implementation once. */
static bool register_once(RegisterFunction function, const char *name)
{
	static pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
	static RegisterFunction registered[LIBRARIES_MAX];
	static uint32_t count;
	uint32_t i = 0U;
	bool result = true;

	(void)pthread_mutex_lock(&mutex);
	while ((i < count) && (registered[i] != function)) {
		i++;
	}
	if (i == LIBRARIES_MAX) {
		fprintf(stderr, "ERROR: hako_sensor_device: more than %u libraries of sensors\n", LIBRARIES_MAX);
		result = false;
	} else if (i == count) {
		result = (function() == HAKO_ROBOT_RUNTIME_OK) ? true : runtime_failed(name);
		if (result) {
			registered[count] = function;
			count++;
		}
	}
	(void)pthread_mutex_unlock(&mutex);
	return result;
}

/* The library stays loaded: the runtime uses what it has registered. */
static bool register_sensors(const char *path, const char *name)
{
	RegisterFunction function;
	void *library;

	if (path == NULL) {
		return true;
	}
	library = dlopen(path, RTLD_NOW | RTLD_LOCAL);
	if (library == NULL) {
		fprintf(stderr, "ERROR: hako_sensor_device: the library of the sensors: %s\n", dlerror());
		return false;
	}
	*(void **)&function = (name != NULL) ? dlsym(library, name) : NULL;
	if (function == NULL) {
		fprintf(stderr, "ERROR: hako_sensor_device: %s is not in %s\n",
			(name != NULL) ? name : "(no function's name)", path);
		return false;
	}
	return register_once(function, name);
}

static bool bind(RobotLink *link, HakoRobotRuntimeIoKind kind, const char *name, HakoRobotRuntimeIoDirection direction,
	HakoRobotRuntimeDataType type, size_t size, const HakoRobotRuntimeTypedIo **typed)
{
	const HakoRobotRuntimeIo *io = NULL;

	return (hako_robot_runtime_find_io(link->runtime, kind, name, &io) == HAKO_ROBOT_RUNTIME_OK) &&
		(hako_robot_runtime_bind_io(link->runtime, io, direction, type, HAKO_ROBOT_RUNTIME_DATA_FIXED,
			size, typed) == HAKO_ROBOT_RUNTIME_OK);
}

bool hako_sensor_link_initialize(const HakoSensorLinkConfig *config, HakoSensorLink **handle)
{
	RobotLink *link;
	uint64_t step = 0U;

	*handle = NULL;
	if (hako_robot_runtime_abi_version() != HAKO_ROBOT_RUNTIME_EMBEDDED_ABI_VERSION) {
		fprintf(stderr, "ERROR: the Robot Runtime has another ABI version than this library was built for\n");
		return false;
	}
	if (!register_sensors(config->sensor_library_path, config->sensor_library_function)) {
		return false;
	}
	link = calloc(1U, sizeof(*link));
	if (link == NULL) {
		return false;
	}
	if ((hako_robot_runtime_create(config->aircraft_config_path, &link->runtime) != HAKO_ROBOT_RUNTIME_OK) ||
	    (hako_robot_runtime_get_time(link->runtime, &link->time_usec, &step) != HAKO_ROBOT_RUNTIME_OK)) {
		(void)runtime_failed(config->aircraft_config_path);
		hako_sensor_link_cleanup(link);
		return false;
	}
	link->step_usec = (uint32_t)step;
	if (config->pose_body != NULL) {
		(void)bind(link, HAKO_ROBOT_RUNTIME_IO_BODY_STATE, config->pose_body, HAKO_ROBOT_RUNTIME_IO_READ,
			HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1, sizeof(HakoRobotRuntimeBodyStateV1), &link->body);
	}
	*handle = link;
	return true;
}

void hako_sensor_link_cleanup(HakoSensorLink *handle)
{
	RobotLink *link = handle;

	hako_robot_runtime_destroy(link->runtime);
	free(link);
}

HakoRobotRuntime *hako_sensor_link_robot_runtime(HakoSensorLink *handle)
{
	RobotLink *link = handle;

	return link->runtime;
}

bool hako_sensor_link_advance(HakoSensorLink *handle, uint64_t last_time_usec)
{
	RobotLink *link = handle;
	uint64_t step = 0U;

	if (link->failed) {
		return false;
	}
	while (link->time_usec <= last_time_usec) {
		if ((hako_robot_runtime_step(link->runtime, 1U) != HAKO_ROBOT_RUNTIME_OK) ||
		    (hako_robot_runtime_get_time(link->runtime, &link->time_usec, &step) != HAKO_ROBOT_RUNTIME_OK)) {
			(void)snprintf(link->reason, sizeof(link->reason), "Robot Runtime: %s", hako_robot_runtime_last_error());
			link->failed = true;
			return false;
		}
	}
	return true;
}

/* Only the time: the values are those of the wheels and the distance sensors. */
bool hako_sensor_link_read(HakoSensorLink *handle, uint64_t last_time_usec, HakoSensorSample *sensor, HakoGpsSample *gps, bool *has_gps)
{
	RobotLink *link = handle;

	(void)gps;
	if (link->time_usec <= last_time_usec) {
		return false;
	}
	memset(sensor, 0, sizeof(*sensor));
	sensor->time_usec = link->time_usec;
	*has_gps = false;
	return true;
}

HakoSensorLinkState hako_sensor_link_state(HakoSensorLink *handle, const char **reason)
{
	RobotLink *link = handle;

	if (!link->failed) {
		return HAKO_SENSOR_LINK_RUNNING;
	}
	if (reason != NULL) {
		*reason = link->reason;
	}
	return HAKO_SENSOR_LINK_FAILED;
}

/* In Hakoniwa's world frame, which is the runtime's too. */
bool hako_sensor_link_read_pose(HakoSensorLink *handle, HakoVehiclePoseSample *pose)
{
	RobotLink *link = handle;
	HakoRobotRuntimeBodyStateV1 body;
	const double *q = body.orientation_xyzw;
	double sine;

	if ((link->body == NULL) ||
	    (hako_robot_runtime_read_typed(link->runtime, link->body, &body, sizeof(body)) != HAKO_ROBOT_RUNTIME_OK)) {
		return false;
	}
	pose->x = body.position_m[0];
	pose->y = body.position_m[1];
	pose->z = body.position_m[2];
	sine = 2.0 * ((q[3] * q[1]) - (q[2] * q[0]));
	pose->roll = atan2(2.0 * ((q[3] * q[0]) + (q[1] * q[2])), 1.0 - (2.0 * ((q[0] * q[0]) + (q[1] * q[1]))));
	pose->pitch = asin(fmax(-1.0, fmin(1.0, sine)));
	pose->yaw = atan2(2.0 * ((q[3] * q[2]) + (q[0] * q[1])), 1.0 - (2.0 * ((q[1] * q[1]) + (q[2] * q[2]))));
	return true;
}

uint32_t hako_sensor_link_step_usec(HakoSensorLink *handle)
{
	const RobotLink *link = handle;

	return link->step_usec;
}

bool hako_sensor_link_find_wheel(HakoSensorLink *handle, const char *name, uint32_t *index)
{
	RobotLink *link = handle;
	Wheel *wheel = &link->wheels[link->wheel_count];

	if (link->wheel_count == WHEELS_MAX) {
		return false;
	}
	if (!bind(link, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND, name, HAKO_ROBOT_RUNTIME_IO_WRITE,
		HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, sizeof(HakoRobotRuntimeActuatorCommandV1), &wheel->command) ||
	    !bind(link, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_STATE, name, HAKO_ROBOT_RUNTIME_IO_READ,
		HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, sizeof(HakoRobotRuntimeActuatorStateV1), &wheel->state)) {
		return runtime_failed(name);
	}
	*index = link->wheel_count++;
	return true;
}

bool hako_sensor_link_write_wheel(HakoSensorLink *handle, uint32_t index, double speed)
{
	RobotLink *link = handle;
	HakoRobotRuntimeActuatorCommandV1 command;

	command.command_type = HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY;
	command.value = speed;
	if (index >= link->wheel_count) {
		return false;
	}
	if (hako_robot_runtime_write_typed(link->runtime, link->wheels[index].command, &command,
		sizeof(command)) != HAKO_ROBOT_RUNTIME_OK) {
		return runtime_failed("the speed of a wheel");
	}
	return true;
}

bool hako_sensor_link_read_wheel(HakoSensorLink *handle, uint32_t index, double *angle)
{
	RobotLink *link = handle;
	HakoRobotRuntimeActuatorStateV1 state;

	if ((index >= link->wheel_count) ||
	    (hako_robot_runtime_read_typed(link->runtime, link->wheels[index].state, &state,
		sizeof(state)) != HAKO_ROBOT_RUNTIME_OK)) {
		return false;
	}
	*angle = state.position_rad;
	return true;
}

bool hako_sensor_link_find_range(HakoSensorLink *handle, const char *name, uint32_t *index)
{
	RobotLink *link = handle;

	if ((link->range_count == RANGES_MAX) ||
	    !bind(link, HAKO_ROBOT_RUNTIME_IO_SENSOR, name, HAKO_ROBOT_RUNTIME_IO_READ,
		HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1, sizeof(HakoRobotRuntimeRangeV1), &link->ranges[link->range_count])) {
		return false;
	}
	*index = link->range_count++;
	return true;
}

bool hako_sensor_link_read_range(HakoSensorLink *handle, uint32_t index, double *distance)
{
	RobotLink *link = handle;
	HakoRobotRuntimeRangeV1 range;
	int32_t result;

	if (index >= link->range_count) {
		return false;
	}
	result = hako_robot_runtime_read_typed(link->runtime, link->ranges[index], &range, sizeof(range));
	if (result == HAKO_ROBOT_RUNTIME_NOT_READY) {
		*distance = INFINITY;		/* before its first sample */
		return true;
	}
	if (result != HAKO_ROBOT_RUNTIME_OK) {
		return runtime_failed("a distance sensor");
	}
	*distance = range.range_m;
	return true;
}
