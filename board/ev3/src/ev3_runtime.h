/* SPDX-License-Identifier: MIT */
#ifndef EV3_RUNTIME_H
#define EV3_RUNTIME_H

#include "ev3_motors.h"
#include "hako_sensor_device_link_robot_runtime.h"

#include <stdio.h>

typedef struct {
	uint32 index;
	double angle, speed, target;
} Ev3Wheel;

typedef struct {
	uint32 index;
	uint64 time_usec;
	std_bool sampled;
	double angle, rgb[3];
} Ev3Sensor;

typedef struct {
	HakoSensorLink *link;
	Ev3Config config;
	Ev3Wheel wheels[EV3_PORTS];
	Ev3Sensor sensors[EV3_PORTS];
	uint64 time_usec;
	FILE *trace;
	const char *error;
	char sensor_error[64];
} Ev3Runtime;

sint32 ev3_runtime_open(Ev3Runtime *runtime, const AthrillDeviceCreateArgs *args);
void ev3_runtime_close(Ev3Runtime *runtime);
sint32 ev3_runtime_reset(Ev3Runtime *runtime, AthrillDeviceEv3Sample *sample);
sint32 ev3_runtime_step(Ev3Runtime *runtime, const Ev3Drive drives[], AthrillDeviceEv3Sample *sample);

#endif
