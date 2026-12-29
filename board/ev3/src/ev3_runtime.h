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
	FILE *trace;
} Ev3Runtime;

enum { EV3_ERROR_SIZE = 320 };

sint32 ev3_runtime_open(Ev3Runtime *runtime, const AthrillDeviceCreateArgs *args);
void ev3_runtime_close(Ev3Runtime *runtime);
sint32 ev3_runtime_reset(Ev3Runtime *runtime, AthrillDeviceEv3Sample *sample);
sint32 ev3_runtime_step(Ev3Runtime *runtime, const Ev3Drive drives[], AthrillDeviceEv3Sample *sample,
	char error[EV3_ERROR_SIZE]);
/* The trace of DEVICE_CONFIG_EV3_TRACE_FILE. On a restore it begins when everything has its state. */
sint32 ev3_runtime_open_trace(Ev3Runtime *runtime, const AthrillDeviceCreateArgs *args);
void ev3_sample_fields(AthrillDeviceEv3Sample *sample, const AthrillStateIo *io);
void ev3_runtime_fields(Ev3Runtime *runtime, const AthrillStateIo *io);

#endif
