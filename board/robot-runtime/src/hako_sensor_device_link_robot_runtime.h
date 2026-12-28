/*
 * What the link to the Hakoniwa Robot Runtime has beyond hako_sensor_device_link.h.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef HAKO_SENSOR_DEVICE_LINK_ROBOT_RUNTIME_H
#define HAKO_SENSOR_DEVICE_LINK_ROBOT_RUNTIME_H

#include "hako_sensor_device_link.h"

#include <hakoniwa/robot_runtime/embedded/runtime.h>

/*
 * The link's runtime, for a robot that registers I/O adapters of its own and
 * reads and writes their data types. It stays the link's: valid until
 * hako_sensor_link_cleanup, and only hako_sensor_link_advance makes its steps.
 */
HakoRobotRuntime *hako_sensor_link_robot_runtime(HakoSensorLink *handle);

#endif
