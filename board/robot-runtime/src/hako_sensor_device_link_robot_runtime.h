/*
 * What the link to the Hakoniwa Robot Runtime has beyond hako_sensor_device_link.h.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef HAKO_SENSOR_DEVICE_LINK_ROBOT_RUNTIME_H
#define HAKO_SENSOR_DEVICE_LINK_ROBOT_RUNTIME_H

#include "athrill_state.h"
#include "hako_sensor_device_link.h"

#include <hakoniwa/robot_runtime/embedded/runtime.h>

/*
 * The link's runtime, for a robot that registers I/O adapters of its own and
 * reads and writes their data types. It stays the link's: valid until
 * hako_sensor_link_cleanup, and only hako_sensor_link_advance makes its steps.
 */
HakoRobotRuntime *hako_sensor_link_robot_runtime(HakoSensorLink *handle);

/* Of the last step */
uint64_t hako_sensor_link_time_usec(HakoSensorLink *handle);
/* What the link keeps beside the world, within the caller's part. hako_sensor_link_state_parts gives the world. */
void hako_sensor_link_fields(HakoSensorLink *handle, const AthrillStateIo *io);

/* A named body is optional for the mouse. A board requiring it can check the binding. */
bool hako_sensor_link_has_pose(HakoSensorLink *handle);
/* Let a caller defer reporting a write error until the step is published. */
bool hako_sensor_link_try_write_wheel(HakoSensorLink *handle, uint32_t index, double speed, const char **error);
bool hako_sensor_link_read_wheel_state(HakoSensorLink *handle, uint32_t index, double *angle, double *speed);

/* The sensor index belongs to the link. Reads return the Runtime status, including
 * NOT_READY before the first sample. RGB views last until the next step, reset or cleanup. */
bool hako_sensor_link_find_touch(HakoSensorLink *handle, const char *name, uint32_t *index);
bool hako_sensor_link_find_rgb_images(HakoSensorLink *handle, const char *name, uint32_t *index);
bool hako_sensor_link_find_imu(HakoSensorLink *handle, const char *name, uint32_t *index);
int32_t hako_sensor_link_read_touch(HakoSensorLink *handle, uint32_t index, HakoRobotRuntimeTouchV1 *touch);
int32_t hako_sensor_link_read_rgb_images(HakoSensorLink *handle, uint32_t index, HakoRobotRuntimeRgbImagesV1 *images);
int32_t hako_sensor_link_read_imu(HakoSensorLink *handle, uint32_t index, HakoRobotRuntimeImuV1 *imu);
int32_t hako_sensor_link_read_range_sample(HakoSensorLink *handle, uint32_t index, HakoRobotRuntimeRangeV1 *range);

#endif
