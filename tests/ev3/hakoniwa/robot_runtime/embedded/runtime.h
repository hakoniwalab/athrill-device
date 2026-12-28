/* Minimal test doubles for standalone builds without the installed Runtime.
 * These declarations are private to the fake and are not a binary interface.
 * SPDX-License-Identifier: MIT */
#ifndef TEST_RUNTIME_H
#define TEST_RUNTIME_H

#include <stddef.h>
#include <stdint.h>

#define HAKO_ROBOT_RUNTIME_EMBEDDED_ABI_VERSION 2U

typedef struct HakoRobotRuntime HakoRobotRuntime;
typedef struct HakoRobotRuntimeIo HakoRobotRuntimeIo;
typedef struct HakoRobotRuntimeTypedIo HakoRobotRuntimeTypedIo;
typedef unsigned HakoRobotRuntimeIoKind;
typedef unsigned HakoRobotRuntimeIoDirection;
typedef unsigned HakoRobotRuntimeDataLayout;
typedef unsigned HakoRobotRuntimeDataType;
typedef unsigned HakoRobotRuntimeCommandType;

enum {
	HAKO_ROBOT_RUNTIME_OK, HAKO_ROBOT_RUNTIME_INVALID_ARGUMENT, HAKO_ROBOT_RUNTIME_NOT_FOUND,
	HAKO_ROBOT_RUNTIME_NOT_READY, HAKO_ROBOT_RUNTIME_ERROR, HAKO_ROBOT_RUNTIME_TYPE_MISMATCH
};
enum {
	HAKO_ROBOT_RUNTIME_IO_ACTUATOR_COMMAND, HAKO_ROBOT_RUNTIME_IO_ACTUATOR_STATE,
	HAKO_ROBOT_RUNTIME_IO_SENSOR, HAKO_ROBOT_RUNTIME_IO_BODY_STATE
};
enum { HAKO_ROBOT_RUNTIME_IO_READ, HAKO_ROBOT_RUNTIME_IO_WRITE, HAKO_ROBOT_RUNTIME_DATA_FIXED };
enum {
	HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1,
	HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1, HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1,
	HAKO_ROBOT_RUNTIME_TYPE_IMU_V1, HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1, HAKO_ROBOT_RUNTIME_TYPE_RGB_IMAGES_V1
};
enum {
	HAKO_ROBOT_RUNTIME_COMMAND_POSITION = 1, HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY,
	HAKO_ROBOT_RUNTIME_COMMAND_EFFORT
};

typedef struct {
	HakoRobotRuntimeCommandType command_type;
} HakoRobotRuntimeIoInfoV1;
typedef struct {
	HakoRobotRuntimeCommandType command_type;
	double value;
} HakoRobotRuntimeActuatorCommandV1;
typedef struct {
	double position_rad, velocity_rad_per_sec;
} HakoRobotRuntimeActuatorStateV1;
typedef struct {
	double position_m[3], orientation_xyzw[4];
} HakoRobotRuntimeBodyStateV1;
typedef struct {
	uint8_t pressed;
} HakoRobotRuntimeTouchV1;
typedef struct {
	double range_m;
} HakoRobotRuntimeRangeV1;
typedef struct {
	uint64_t sample_time_usec;
	double angular_velocity_rad_per_sec[3];
} HakoRobotRuntimeImuV1;
typedef struct {
	uint32_t width, height;
	const uint8_t *rgb;
	size_t rgb_byte_count;
} HakoRobotRuntimeRgbCameraImageV1;
typedef struct {
	uint64_t sample_time_usec;
	const HakoRobotRuntimeRgbCameraImageV1 *cameras;
	size_t camera_count;
} HakoRobotRuntimeRgbImagesV1;

uint32_t hako_robot_runtime_abi_version(void);
const char *hako_robot_runtime_last_error(void);
int32_t hako_robot_runtime_create(const char *, HakoRobotRuntime **);
void hako_robot_runtime_destroy(HakoRobotRuntime *);
int32_t hako_robot_runtime_step(HakoRobotRuntime *, uint32_t);
int32_t hako_robot_runtime_get_time(const HakoRobotRuntime *, uint64_t *, uint64_t *);
int32_t hako_robot_runtime_find_io(const HakoRobotRuntime *, HakoRobotRuntimeIoKind, const char *,
	const HakoRobotRuntimeIo **);
int32_t hako_robot_runtime_get_io_info(const HakoRobotRuntime *, const HakoRobotRuntimeIo *,
	HakoRobotRuntimeIoInfoV1 *, size_t);
int32_t hako_robot_runtime_bind_io(HakoRobotRuntime *, const HakoRobotRuntimeIo *, HakoRobotRuntimeIoDirection,
	HakoRobotRuntimeDataType, HakoRobotRuntimeDataLayout, size_t, const HakoRobotRuntimeTypedIo **);
int32_t hako_robot_runtime_read_typed(const HakoRobotRuntime *, const HakoRobotRuntimeTypedIo *, void *, size_t);
int32_t hako_robot_runtime_write_typed(HakoRobotRuntime *, const HakoRobotRuntimeTypedIo *, const void *, size_t);

#endif
