/* SPDX-License-Identifier: MIT */
#ifndef EV3_CONFIG_H
#define EV3_CONFIG_H

#include "athrill_device_if.h"

enum { EV3_PORTS = 4, EV3_WATCHDOG_MS = 1000 };
typedef enum { OPEN_PORT, TOUCH_1, TOUCH_2, COLOUR, GYRO, ULTRASONIC } SensorKind;
typedef enum { NO_MOTOR, LARGE, MEDIUM } MotorKind;

typedef struct {
	SensorKind sensors[EV3_PORTS];
	MotorKind motors[EV3_PORTS];
	const char *sensor_names[EV3_PORTS], *motor_names[EV3_PORTS];
	uint32 battery_mv;
} Ev3Config;

const char *ev3_setting(const AthrillDeviceCreateArgs *args, const char *key);
sint32 ev3_configure(const AthrillDeviceCreateArgs *args, Ev3Config *config, std_bool robot);

#endif
