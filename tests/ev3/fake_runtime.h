/* SPDX-License-Identifier: MIT */
#ifndef FAKE_RUNTIME_H
#define FAKE_RUNTIME_H

#include "hako_sensor_device_link_robot_runtime.h"

enum { STEPS = 8192 };
typedef struct {
	double angle[STEPS + 1];
	double targets[STEPS][3];
	unsigned steps, sent, writes;
	bool fail_wheel_write;
	double position[STEPS], effort[STEPS];
	char destination[32];
} FakeRuntime;

extern FakeRuntime world;
extern int32_t (*fake_step_hook)(unsigned step);

#endif
