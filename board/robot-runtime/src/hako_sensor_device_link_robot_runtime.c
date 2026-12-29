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
#include "input_list.h"

#ifdef HAKO_ROBOT_RUNTIME_LINK
#include <hakoniwa/robot_runtime/embedded/link.h>
#endif

#ifdef HAKO_SENSOR_DEVICE_SNAPSHOT
#include "hako_runtime_state.h"
#endif

#include <ctype.h>
#include <dlfcn.h>
#include <errno.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define WHEELS_MAX 16U
#define SENSORS_MAX 16U
#define REASON_SIZE 256U
#define LIBRARIES_MAX 8U

typedef struct {
	const HakoRobotRuntimeTypedIo *command;
	const HakoRobotRuntimeTypedIo *state;
} Wheel;

typedef struct {
	uint64_t time_usec;
	const HakoRobotRuntimeTypedIo *port;
	HakoRobotRuntimeActuatorCommandV1 command;
} ScriptCommand;

typedef struct {
	HakoRobotRuntime *runtime;
#ifdef HAKO_ROBOT_RUNTIME_LINK
	HakoRobotRuntimeLink *outputs;
#endif
	const char *command_list;	/* the setting */
	ScriptCommand *commands;
	size_t command_count, next_command;
	uint64_t time_usec;		/* of the last step */
	uint32_t step_usec;
	uint32_t wheel_count;
	uint32_t sensor_count;
	Wheel wheels[WHEELS_MAX];
	const HakoRobotRuntimeTypedIo *sensors[SENSORS_MAX];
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

static bool bind_actuator(RobotLink *link, const char *name, HakoRobotRuntimeCommandType type,
	const HakoRobotRuntimeTypedIo **port)
{
	const HakoRobotRuntimeIo *io;
	HakoRobotRuntimeIoInfoV1 info;
	return hako_robot_runtime_find_io(link->runtime, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND, name, &io)
			== HAKO_ROBOT_RUNTIME_OK &&
		hako_robot_runtime_get_io_info(link->runtime, io, &info, sizeof(info)) == HAKO_ROBOT_RUNTIME_OK &&
		info.command_type == type &&
		hako_robot_runtime_bind_io(link->runtime, io, HAKO_ROBOT_RUNTIME_IO_WRITE,
			HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_DATA_FIXED,
			sizeof(HakoRobotRuntimeActuatorCommandV1), port) == HAKO_ROBOT_RUNTIME_OK;
}

static bool parse_command(RobotLink *link, char *entry, ScriptCommand *command)
{
	char *end;
	errno = 0;
	unsigned long long ms = strtoull(entry, &end, 10);
	if (!isdigit((unsigned char)*entry) || *end != ':' || errno || ms > UINT64_MAX / 1000) {
		return false;
	}
	command->time_usec = ms * 1000;
	char *name = end + 1;
	char *type = strchr(name, ':');
	if (!type || type == name) {
		return false;
	}
	*type = 0;
	type++;
	char *value = strchr(type, ':');
	if (!value || !value[1] || isspace((unsigned char)value[1])) {
		return false;
	}
	*value = 0;
	value++;
	if (!strcmp(type, "position")) {
		command->command.command_type = HAKO_ROBOT_RUNTIME_COMMAND_POSITION;
	} else if (!strcmp(type, "velocity")) {
		command->command.command_type = HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY;
	} else if (!strcmp(type, "effort")) {
		command->command.command_type = HAKO_ROBOT_RUNTIME_COMMAND_EFFORT;
	} else {
		return false;
	}
	errno = 0;
	command->command.value = strtod(value, &end);
	if (*end || errno || !isfinite(command->command.value)) {
		return false;
	}
	return bind_actuator(link, name, command->command.command_type, &command->port);
}

static bool load_commands(RobotLink *link, const char *text)
{
	if (!text) {
		return true;
	}
	size_t count = 1;
	for (const char *p = text; *p; p++) {
		count += *p == ',';
	}
	link->command_list = text;
	link->commands = calloc(count, sizeof(*link->commands));
	char *copy = malloc(strlen(text) + 1);
	if (!copy || !link->commands) {
		free(copy);
		return false;
	}
	strcpy(copy, text);
	char *entry = copy;
	uint64_t previous = 0;
	for (size_t i = 0; i < count; i++) {
		char *next = strchr(entry, ',');
		if (next) {
			*next = 0;
			next++;
		}
		ScriptCommand *command = &link->commands[i];
		if (!parse_command(link, entry, command) || command->time_usec < previous) {
			fprintf(stderr, "ERROR: DEVICE_CONFIG_ROBOT_RUNTIME_COMMANDS: invalid entry %zu (%.*s)\n",
				i + 1, (int)strcspn(text, ","), text);
			free(copy);
			return false;
		}
		previous = command->time_usec;
		if (next) {
			text += next - entry;
		}
		entry = next;
	}
	free(copy);
	link->command_count = count;
	return true;
}

static bool open_outputs(RobotLink *link, const HakoSensorLinkConfig *config)
{
	const char *send = config->runtime_send;
	if (!send || !strcmp(send, "0")) {
		return true;
	}
#ifdef HAKO_ROBOT_RUNTIME_LINK
	/* Any other value is a manifest whose endpoint replaces the robot's own */
	const char *manifest = strcmp(send, "1") ? send : config->aircraft_config_path;
	if (hako_robot_runtime_link_open(link->runtime, manifest, &link->outputs) != HAKO_ROBOT_RUNTIME_OK) {
		fprintf(stderr, "ERROR: DEVICE_CONFIG_ROBOT_RUNTIME_SEND: cannot send with %s: %s\n",
			manifest, hako_robot_runtime_link_last_error());
		return false;
	}
	return true;
#else
	(void)link;
	fprintf(stderr, "ERROR: DEVICE_CONFIG_ROBOT_RUNTIME_SEND needs hakoniwa_robot_runtime_link\n");
	return false;
#endif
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
	if (!step || step > UINT32_MAX) {
		fprintf(stderr, "ERROR: Robot Runtime: invalid physics step\n");
		hako_sensor_link_cleanup(link);
		return false;
	}
	link->step_usec = (uint32_t)step;
	if (!load_commands(link, config->runtime_commands) || !open_outputs(link, config)) {
		hako_sensor_link_cleanup(link);
		return false;
	}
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

#ifdef HAKO_ROBOT_RUNTIME_LINK
	if (link->outputs) {
		hako_robot_runtime_link_close(link->outputs);
	}
#endif
	free(link->commands);
	hako_robot_runtime_destroy(link->runtime);
	free(link);
}

HakoRobotRuntime *hako_sensor_link_robot_runtime(HakoSensorLink *handle)
{
	RobotLink *link = handle;

	return link->runtime;
}

static bool write_commands(RobotLink *link)
{
	while (link->next_command < link->command_count) {
		const ScriptCommand *command = &link->commands[link->next_command];
		if (command->time_usec > link->time_usec) {
			break;
		}
		if (hako_robot_runtime_write_typed(link->runtime, command->port, &command->command,
		    sizeof(command->command)) != HAKO_ROBOT_RUNTIME_OK) {
			return false;
		}
		link->next_command++;
	}
	return true;
}

bool hako_sensor_link_advance(HakoSensorLink *handle, uint64_t last_time_usec)
{
	RobotLink *link = handle;
	uint64_t step = 0U;

	if (link->failed) {
		return false;
	}
	while (link->time_usec <= last_time_usec) {
		if (!write_commands(link) ||
		    (hako_robot_runtime_step(link->runtime, 1U) != HAKO_ROBOT_RUNTIME_OK) ||
		    (hako_robot_runtime_get_time(link->runtime, &link->time_usec, &step) != HAKO_ROBOT_RUNTIME_OK)) {
			(void)snprintf(link->reason, sizeof(link->reason), "Robot Runtime: %s", hako_robot_runtime_last_error());
			link->failed = true;
			return false;
		}
#ifdef HAKO_ROBOT_RUNTIME_LINK
		if (link->outputs && hako_robot_runtime_link_send(link->outputs) != HAKO_ROBOT_RUNTIME_OK) {
			(void)snprintf(link->reason, sizeof(link->reason), "Robot Runtime link: %s",
				hako_robot_runtime_link_last_error());
			link->failed = true;
			return false;
		}
#endif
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

uint64_t hako_sensor_link_time_usec(HakoSensorLink *handle)
{
	const RobotLink *link = handle;
	return link->time_usec;
}

void hako_sensor_link_fields(HakoSensorLink *handle, const AthrillStateIo *io)
{
	RobotLink *link = handle;
	if (link->failed) {
		io->refuse(io->context, link->reason);
	}
	/* The commands until the last step are made or due with the next one. */
	input_list_state(io, "DEVICE_CONFIG_ROBOT_RUNTIME_COMMANDS", link->command_list, link->time_usec);
	uint64_t next = link->next_command;
	next = io->value(io->context, "next_command", ATHRILL_STATE_TYPE_U64, &next, UINT64_MAX);
	if (io->mode == ATHRILL_STATE_LOAD) {
		link->next_command = (size_t)next;
	}
}

#ifdef HAKO_SENSOR_DEVICE_SNAPSHOT
void hako_sensor_link_state_parts(HakoSensorLink *handle, const AthrillStateParts *parts)
{
	RobotLink *link = handle;
	HakoRuntimeState bridge;
	uint64_t step;
	hako_runtime_state_begin(&bridge, parts);
	if (hako_robot_runtime_state(link->runtime, &bridge.parts) != HAKO_ROBOT_RUNTIME_OK ||
	    (parts->mode == ATHRILL_STATE_LOADED &&
	     hako_robot_runtime_get_time(link->runtime, &link->time_usec, &step) != HAKO_ROBOT_RUNTIME_OK)) {
		parts->refuse(parts->context, "runtime", "", hako_robot_runtime_last_error());
	}
}
#endif

bool hako_sensor_link_has_pose(HakoSensorLink *handle)
{
	const RobotLink *link = handle;
	return link->body != NULL;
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

	if (link->wheel_count == WHEELS_MAX) {
		return false;
	}
	Wheel *wheel = &link->wheels[link->wheel_count];
	if (!bind_actuator(link, name, HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, &wheel->command)) {
		fprintf(stderr, "ERROR: Robot Runtime: %s needs a velocity actuator\n", name);
		return false;
	}
	if (!bind(link, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_STATE, name, HAKO_ROBOT_RUNTIME_IO_READ,
		HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, sizeof(HakoRobotRuntimeActuatorStateV1), &wheel->state)) {
		return runtime_failed(name);
	}
	*index = link->wheel_count++;
	return true;
}

bool hako_sensor_link_try_write_wheel(HakoSensorLink *handle, uint32_t index, double speed, const char **error)
{
	RobotLink *link = handle;
	HakoRobotRuntimeActuatorCommandV1 command = { 0 };

	command.command_type = HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY;
	command.value = speed;
	if (index >= link->wheel_count) {
		return false;
	}
	if (hako_robot_runtime_write_typed(link->runtime, link->wheels[index].command, &command,
		sizeof(command)) != HAKO_ROBOT_RUNTIME_OK) {
		if (!error) {
			return runtime_failed("the speed of a wheel");
		}
		*error = hako_robot_runtime_last_error();
		return false;
	}
	return true;
}

bool hako_sensor_link_write_wheel(HakoSensorLink *handle, uint32_t index, double speed)
{
	return hako_sensor_link_try_write_wheel(handle, index, speed, NULL);
}

bool hako_sensor_link_read_wheel_state(HakoSensorLink *handle, uint32_t index, double *angle, double *speed)
{
	RobotLink *link = handle;
	HakoRobotRuntimeActuatorStateV1 state;

	if ((index >= link->wheel_count) ||
	    (hako_robot_runtime_read_typed(link->runtime, link->wheels[index].state, &state,
		sizeof(state)) != HAKO_ROBOT_RUNTIME_OK)) {
		return false;
	}
	*angle = state.position_rad;
	*speed = state.velocity_rad_per_sec;
	return true;
}

bool hako_sensor_link_read_wheel(HakoSensorLink *handle, uint32_t index, double *angle)
{
	double speed;
	return hako_sensor_link_read_wheel_state(handle, index, angle, &speed);
}

static bool find_sensor(RobotLink *link, const char *name, HakoRobotRuntimeDataType type, size_t size, uint32_t *index)
{
	if (link->sensor_count == SENSORS_MAX ||
	    !bind(link, HAKO_ROBOT_RUNTIME_IO_SENSOR, name, HAKO_ROBOT_RUNTIME_IO_READ,
		type, size, &link->sensors[link->sensor_count])) {
		return false;
	}
	*index = link->sensor_count++;
	return true;
}

static int32_t read_sensor(RobotLink *link, uint32_t index, void *record, size_t size)
{
	if (index >= link->sensor_count) {
		return HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT;
	}
	return hako_robot_runtime_read_typed(link->runtime, link->sensors[index], record, size);
}

bool hako_sensor_link_find_range(HakoSensorLink *handle, const char *name, uint32_t *index)
{
	return find_sensor(handle, name, HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1, sizeof(HakoRobotRuntimeRangeV1), index);
}

int32_t hako_sensor_link_read_range_sample(HakoSensorLink *handle, uint32_t index, HakoRobotRuntimeRangeV1 *sample)
{
	return read_sensor(handle, index, sample, sizeof(*sample));
}

bool hako_sensor_link_find_touch(HakoSensorLink *handle, const char *name, uint32_t *index)
{
	return find_sensor(handle, name, HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1, sizeof(HakoRobotRuntimeTouchV1), index);
}

int32_t hako_sensor_link_read_touch(HakoSensorLink *handle, uint32_t index, HakoRobotRuntimeTouchV1 *sample)
{
	return read_sensor(handle, index, sample, sizeof(*sample));
}

bool hako_sensor_link_find_rgb_images(HakoSensorLink *handle, const char *name, uint32_t *index)
{
	return find_sensor(handle, name, HAKO_ROBOT_RUNTIME_TYPE_RGB_IMAGES_V1, sizeof(HakoRobotRuntimeRgbImagesV1), index);
}

int32_t hako_sensor_link_read_rgb_images(HakoSensorLink *handle, uint32_t index, HakoRobotRuntimeRgbImagesV1 *sample)
{
	return read_sensor(handle, index, sample, sizeof(*sample));
}

bool hako_sensor_link_find_imu(HakoSensorLink *handle, const char *name, uint32_t *index)
{
	return find_sensor(handle, name, HAKO_ROBOT_RUNTIME_TYPE_IMU_V1, sizeof(HakoRobotRuntimeImuV1), index);
}

int32_t hako_sensor_link_read_imu(HakoSensorLink *handle, uint32_t index, HakoRobotRuntimeImuV1 *sample)
{
	return read_sensor(handle, index, sample, sizeof(*sample));
}

bool hako_sensor_link_read_range(HakoSensorLink *handle, uint32_t index, double *distance)
{
	HakoRobotRuntimeRangeV1 range;
	int32_t result = hako_sensor_link_read_range_sample(handle, index, &range);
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
