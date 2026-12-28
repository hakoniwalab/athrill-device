/* SPDX-License-Identifier: MIT */
#ifndef FAKE_WORLD_H
#define FAKE_WORLD_H

#include <ev3_world.h>

enum { STEPS = 4096 };
struct Ev3World {
	Ev3MotorCommandV1 commands[STEPS][4];
	double angle[STEPS + 1];
	unsigned steps;
};

extern Ev3World world;
extern Ev3SensorKind touch_kind;

#endif
