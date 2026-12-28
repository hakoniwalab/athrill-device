/* SPDX-License-Identifier: MIT */
#ifndef EV3_BODY_H
#define EV3_BODY_H

#include "ev3_world.h"

/* Pass the body model's instance. Motors are indexed A=0 through D=3.
 * Sensor ports use their printed numbers, 1 through 4. The kind selects
 * the member of Ev3SensorValue. An empty port returns EV3_SENSOR_NONE. */
typedef struct {
	Ev3MotorKind (*motor_kind)(const void *body, uint32 motor);
	uint32 (*battery_mv)(const void *body);
	Ev3SensorKind (*sensor)(const void *body, uint32 port, Ev3SensorValue *value);
} Ev3BodyValues;

extern const Ev3BodyValues ev3_body_values;

#endif
