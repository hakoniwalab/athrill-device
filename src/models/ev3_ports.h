/* SPDX-License-Identifier: MIT */
#ifndef EV3_PORTS_H
#define EV3_PORTS_H

#include "models.h"

typedef enum {
	OPEN_PORT, TOUCH_1, TOUCH_2, COLOUR, GYRO, ULTRASONIC
} SensorKind;

typedef struct {
	const AthrillDeviceEv3InputOps *ops;
	void *instance;
} Ev3Source;

sint32 ev3_sensor_kind(const AthrillDeviceCreateArgs *args, unsigned port, SensorKind *kind);
sint32 ev3_source(const AthrillDeviceConnectArgs *args, Ev3Source *source);

#endif
