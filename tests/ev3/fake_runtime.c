/* SPDX-License-Identifier: MIT */
#include "fake_runtime.h"
#include "../test_check.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

FakeRuntime world;
int32_t (*fake_step_hook)(unsigned step);
struct HakoRobotRuntime {
	double targets[3], position, effort;
};
struct HakoRobotRuntimeIo {
	const char *name;
	HakoRobotRuntimeDataType type;
	HakoRobotRuntimeCommandType command;
	unsigned index;
};
struct HakoRobotRuntimeTypedIo {
	const HakoRobotRuntimeIo *io;
};
static HakoRobotRuntime runtime;
static const HakoRobotRuntimeIo ports[] = {
	{ "left_wheel", HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, 0 },
	{ "right_wheel", HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, 2 },
	{ "left_wheel", HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, 0, 0 },
	{ "right_wheel", HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, 0, 2 },
	{ "left", HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, 0 },
	{ "middle", HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, 1 },
	{ "right", HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY, 2 },
	{ "arm", HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_COMMAND_POSITION, 0 },
	{ "load", HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_COMMAND_EFFORT, 0 },
	{ "left", HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, 0, 0 },
	{ "middle", HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, 0, 1 },
	{ "right", HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1, 0, 2 },
	{ "bumper", HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1, 0, 0 },
	{ "rear", HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1, 0, 1 },
	{ "camera", HAKO_ROBOT_RUNTIME_TYPE_RGB_IMAGES_V1, 0, 0 },
	{ "sonar", HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1, 0, 0 },
	{ "imu", HAKO_ROBOT_RUNTIME_TYPE_IMU_V1, 0, 0 },
	{ "chassis", HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1, 0, 0 }
};
static HakoRobotRuntimeTypedIo bindings[sizeof(ports) / sizeof(ports[0])];
static bool sending;

uint32_t hako_robot_runtime_abi_version(void)
{
	return HAKO_ROBOT_RUNTIME_EMBEDDED_ABI_VERSION;
}

const char *hako_robot_runtime_last_error(void)
{
	return "unknown or incompatible port";
}

int32_t hako_robot_runtime_create(const char *path, HakoRobotRuntime **out)
{
	TEST_CHECK(!strcmp(path, "fake.json") || !strcmp(path, "bad.json"));
	memset(&world, 0, sizeof(world));
	memset(&runtime, 0, sizeof(runtime));
	*out = &runtime;
	return HAKO_ROBOT_RUNTIME_OK;
}

void hako_robot_runtime_destroy(HakoRobotRuntime *handle)
{
	TEST_CHECK(handle == &runtime && !sending);
}

int32_t hako_robot_runtime_get_time(const HakoRobotRuntime *handle, uint64_t *time, uint64_t *step)
{
	TEST_CHECK(handle == &runtime);
	*time = world.steps * 1000;
	*step = 1000;
	return HAKO_ROBOT_RUNTIME_OK;
}

int32_t hako_robot_runtime_find_io(const HakoRobotRuntime *handle, HakoRobotRuntimeIoKind kind,
	const char *name, const HakoRobotRuntimeIo **out)
{
	TEST_CHECK(handle == &runtime);
	for (size_t i = 0; i < sizeof(ports) / sizeof(ports[0]); i++) {
		const HakoRobotRuntimeIo *port = &ports[i];
		if (!strcmp(name, port->name) &&
		    (kind == HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND) == (port->command != 0)) {
			*out = port;
			return HAKO_ROBOT_RUNTIME_OK;
		}
	}
	return HAKO_ROBOT_RUNTIME_NOT_FOUND;
}

int32_t hako_robot_runtime_get_io_info(const HakoRobotRuntime *handle, const HakoRobotRuntimeIo *io,
	HakoRobotRuntimeIoInfoV1 *out, size_t size)
{
	TEST_CHECK(handle == &runtime && size == sizeof(*out));
	*out = (HakoRobotRuntimeIoInfoV1){ .command_type = io->command };
	return HAKO_ROBOT_RUNTIME_OK;
}

int32_t hako_robot_runtime_bind_io(HakoRobotRuntime *handle, const HakoRobotRuntimeIo *io,
	HakoRobotRuntimeIoDirection direction, HakoRobotRuntimeDataType type,
	HakoRobotRuntimeDataLayout layout, size_t size, const HakoRobotRuntimeTypedIo **out)
{
	TEST_CHECK(handle == &runtime && layout == HAKO_ROBOT_RUNTIME_DATA_FIXED && size);
	TEST_CHECK(direction == (io->command ? HAKO_ROBOT_RUNTIME_IO_WRITE : HAKO_ROBOT_RUNTIME_IO_READ));
	if (type != io->type) {
		return HAKO_ROBOT_RUNTIME_TYPE_MISMATCH;
	}
	HakoRobotRuntimeTypedIo *binding = &bindings[io - ports];
	binding->io = io;
	*out = binding;
	return HAKO_ROBOT_RUNTIME_OK;
}

int32_t hako_robot_runtime_write_typed(HakoRobotRuntime *handle, const HakoRobotRuntimeTypedIo *port,
	const void *data, size_t size)
{
	const HakoRobotRuntimeActuatorCommandV1 *command = data;
	TEST_CHECK(handle == &runtime && size == sizeof(*command) && command->command_type == port->io->command);
	if (command->command_type == HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY) {
		if (world.fail_wheel_write) {
			return HAKO_ROBOT_RUNTIME_ERROR;
		}
		runtime.targets[port->io->index] = command->value;
	} else if (command->command_type == HAKO_ROBOT_RUNTIME_COMMAND_POSITION) {
		runtime.position = command->value;
		world.writes++;
	} else {
		runtime.effort = command->value;
		world.writes++;
	}
	return HAKO_ROBOT_RUNTIME_OK;
}

int32_t hako_robot_runtime_step(HakoRobotRuntime *handle, uint32_t count)
{
	TEST_CHECK(handle == &runtime && count == 1 && world.steps < STEPS);
	if (fake_step_hook) {
		int32_t result = fake_step_hook(world.steps);
		if (result != HAKO_ROBOT_RUNTIME_OK) {
			return result;
		}
	}
	unsigned step = world.steps++;
	memcpy(world.targets[step], runtime.targets, sizeof(runtime.targets));
	world.position[step] = runtime.position;
	world.effort[step] = runtime.effort;
	return HAKO_ROBOT_RUNTIME_OK;
}

static void camera_sample(HakoRobotRuntimeRgbImagesV1 *images)
{
	static uint8_t pixels[5 * 3 * 3];
	static const HakoRobotRuntimeRgbCameraImageV1 cameras[] = {
		{ .width = 5, .height = 3, .rgb = pixels, .rgb_byte_count = sizeof(pixels) }, { 0 }
	};
	/* Change the backing buffer even on repeated timestamps to check caching. */
	memset(pixels, 255, sizeof(pixels));
	for (unsigned i = 0; i < 15; i++) {
		if (i % 5 > 0 && i % 5 < 4) {
			pixels[3 * i] = world.steps % 100;
			pixels[3 * i + 1] = 51;
			pixels[3 * i + 2] = 153;
		}
	}
	*images = (HakoRobotRuntimeRgbImagesV1){ (world.steps + 1) / 2 * 2000, cameras, 2 };
}

int32_t hako_robot_runtime_read_typed(const HakoRobotRuntime *handle, const HakoRobotRuntimeTypedIo *port,
	void *data, size_t size)
{
	TEST_CHECK(handle == &runtime);
	unsigned step = world.steps;
	if (port->io->type == HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1) {
		HakoRobotRuntimeActuatorStateV1 *state = data;
		TEST_CHECK(size == sizeof(*state));
		*state = (HakoRobotRuntimeActuatorStateV1){
			.position_rad = world.angle[step] * (3.14159265358979323846 / 180),
			.velocity_rad_per_sec = 2 + port->io->index + step
		};
		return HAKO_ROBOT_RUNTIME_OK;
	}
	if (!step) {
		return HAKO_ROBOT_RUNTIME_NOT_READY;
	}
	switch (port->io->type) {
	case HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1: {
		HakoRobotRuntimeTouchV1 *touch = data;
		TEST_CHECK(size == sizeof(*touch));
		*touch = (HakoRobotRuntimeTouchV1){ .pressed = (step + port->io->index) % 2 };
		break;
	}
	case HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1: {
		HakoRobotRuntimeRangeV1 *range = data;
		TEST_CHECK(size == sizeof(*range));
		const double values[] = { 0.25, 2.55, 2.56, NAN, INFINITY };
		*range = (HakoRobotRuntimeRangeV1){ .range_m = values[step <= 5 ? step - 1 : 0] };
		break;
	}
	case HAKO_ROBOT_RUNTIME_TYPE_RGB_IMAGES_V1:
		TEST_CHECK(size == sizeof(HakoRobotRuntimeRgbImagesV1));
		camera_sample(data);
		break;
	case HAKO_ROBOT_RUNTIME_TYPE_IMU_V1: {
		HakoRobotRuntimeImuV1 *imu = data;
		TEST_CHECK(size == sizeof(*imu));
		*imu = (HakoRobotRuntimeImuV1){
			.sample_time_usec = step / 2 * 2000,
			.angular_velocity_rad_per_sec = { 1, 2, -3.14159265358979323846 }
		};
		break;
	}
	case HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1: {
		HakoRobotRuntimeBodyStateV1 *pose = data;
		TEST_CHECK(size == sizeof(*pose));
		*pose = (HakoRobotRuntimeBodyStateV1){ .position_m = { 1, 2, 3 }, .orientation_xyzw = { 0, 0, 0, 1 } };
		break;
	}
	default:
		return HAKO_ROBOT_RUNTIME_ERROR;
	}
	return HAKO_ROBOT_RUNTIME_OK;
}

#ifdef HAKO_ROBOT_RUNTIME_LINK
#include <hakoniwa/robot_runtime/embedded/link.h>

struct HakoRobotRuntimeLink {
	unsigned step;
};
static HakoRobotRuntimeLink outputs;

int32_t hako_robot_runtime_link_open(const HakoRobotRuntime *handle, const char *path, HakoRobotRuntimeLink **out)
{
	TEST_CHECK(handle == &runtime && !world.steps);
	if (strcmp(path, "fake.json") && strcmp(path, "window/other.json")) {
		*out = NULL;
		return HAKO_ROBOT_RUNTIME_ERROR;
	}
	snprintf(world.destination, sizeof(world.destination), "%s", path);
	sending = true;
	*out = &outputs;
	return HAKO_ROBOT_RUNTIME_OK;
}

int32_t hako_robot_runtime_link_send(HakoRobotRuntimeLink *link)
{
	TEST_CHECK(link == &outputs && world.steps == world.sent + 1);
	link->step = ++world.sent;
	return HAKO_ROBOT_RUNTIME_OK;
}

void hako_robot_runtime_link_close(HakoRobotRuntimeLink *link)
{
	TEST_CHECK(link == &outputs && world.sent == world.steps);
	sending = false;
}

const char *hako_robot_runtime_link_last_error(void)
{
	return "missing endpoint";
}
#endif
