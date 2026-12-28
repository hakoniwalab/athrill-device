/* SPDX-License-Identifier: MIT */
#include "fake_world.h"
#include "../test_check.h"

#include <math.h>
#include <string.h>

Ev3World world;
Ev3SensorKind touch_kind = EV3_SENSOR_TOUCH_2;
static const double radians = 3.14159265358979323846 / 180;

Ev3World *ev3_world_open(const AthrillDeviceTargetOps *ops, void *target)
{
	(void)ops;
	(void)target;
	memset(&world, 0, sizeof(world));
	return &world;
}

void ev3_world_close(Ev3World *w)
{
	TEST_CHECK(w == &world);
}

uint32 ev3_world_step_usec(const Ev3World *w)
{
	TEST_CHECK(w == &world);
	return 1000;
}

uint32 ev3_world_battery_mv(const Ev3World *w)
{
	TEST_CHECK(w == &world);
	return 9000;
}

Ev3MotorKind ev3_world_motor_kind(const Ev3World *w, uint32 motor)
{
	TEST_CHECK(w == &world);
	return motor == 3 ? EV3_MOTOR_NONE : motor == 1 ? EV3_MOTOR_MEDIUM : EV3_MOTOR_LARGE;
}

Ev3SensorKind ev3_world_sensor_kind(const Ev3World *w, uint32 port)
{
	TEST_CHECK(w == &world);
	const Ev3SensorKind kinds[] = {
		EV3_SENSOR_ULTRASONIC, touch_kind, EV3_SENSOR_COLOUR, EV3_SENSOR_GYRO
	};
	return kinds[port];
}

sint32 ev3_world_step(Ev3World *w, const Ev3MotorCommandV1 commands[4])
{
	TEST_CHECK(w == &world && w->steps < STEPS);
	memcpy(w->commands[w->steps], commands, sizeof(w->commands[0]));
	w->steps++;
	return 0;
}

sint32 ev3_world_read_motor(Ev3World *w, uint32 motor, double *angle, double *speed)
{
	TEST_CHECK(w == &world && motor < 3);
	*angle = w->angle[w->steps] * radians;
	*speed = 0;
	return 0;
}

sint32 ev3_world_read_sensor(Ev3World *w, uint32 port, Ev3SensorValue *value)
{
	TEST_CHECK(w == &world);
	switch (port) {
	case 1:
		value->touch.pressed = w->steps % 2;
		break;
	case 2:
		value->colour.reflected = w->steps % 100;
		value->colour.ambient = 2;
		value->colour.rgb[0] = 0.25;
		value->colour.rgb[1] = 0.5;
		value->colour.rgb[2] = 0.75;
		break;
	case 0:
		value->ultrasonic.distance_m = w->steps ? 0.25 : INFINITY;
		break;
	case 3:
		value->gyro.angle_deg = w->steps;
		value->gyro.rate_dps = -5;
		break;
	default:
		return -1;
	}
	return 0;
}
