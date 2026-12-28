/* Minimal world interface for the fake when the robot package is absent.
 * SPDX-License-Identifier: MIT */
#ifndef EV3_WORLD_H
#define EV3_WORLD_H

#include "athrill_device_if.h"

enum { EV3_MOTOR_PORTS = 4 };
typedef enum { EV3_MOTOR_NONE, EV3_MOTOR_LARGE, EV3_MOTOR_MEDIUM } Ev3MotorKind;
typedef enum { EV3_STOP_FLOAT, EV3_STOP_BRAKE } Ev3StopMode;
typedef struct {
	double duty;
	int32_t stop, reserved;
} Ev3MotorCommandV1;

typedef enum {
	EV3_SENSOR_NONE, EV3_SENSOR_TOUCH_1, EV3_SENSOR_TOUCH_2,
	EV3_SENSOR_COLOUR, EV3_SENSOR_GYRO, EV3_SENSOR_ULTRASONIC
} Ev3SensorKind;

typedef union {
	struct { int32_t pressed, reserved; } touch;
	struct { double reflected, ambient, rgb[3]; } colour;
	struct { double angle_deg, rate_dps; } gyro;
	struct { double distance_m; } ultrasonic;
} Ev3SensorValue;

typedef struct Ev3World Ev3World;
Ev3World *ev3_world_open(const AthrillDeviceTargetOps *ops, void *target);
void ev3_world_close(Ev3World *world);
uint32 ev3_world_step_usec(const Ev3World *world);
uint32 ev3_world_battery_mv(const Ev3World *world);
Ev3MotorKind ev3_world_motor_kind(const Ev3World *world, uint32 motor);
Ev3SensorKind ev3_world_sensor_kind(const Ev3World *world, uint32 port);
sint32 ev3_world_step(Ev3World *world, const Ev3MotorCommandV1 commands[EV3_MOTOR_PORTS]);
sint32 ev3_world_read_motor(Ev3World *world, uint32 motor, double *angle, double *speed);
sint32 ev3_world_read_sensor(Ev3World *world, uint32 port, Ev3SensorValue *value);

#endif
