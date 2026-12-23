/*
 * The world that the Raspberry Pi Mouse's body (raspimouse_body.c) moves in:
 * two wheels that turn, distance sensors, and time that goes on in steps of a
 * fixed length.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef RASPIMOUSE_WORLD_H
#define RASPIMOUSE_WORLD_H

#include "athrill_device_if.h"

#define RASPIMOUSE_LEFT 0U
#define RASPIMOUSE_RIGHT 1U
#define RASPIMOUSE_WHEELS 2U

/* The distance sensors, in the order of the inputs of the mouse's A/D converter */
#define RASPIMOUSE_SENSOR_LEFT 0U
#define RASPIMOUSE_SENSOR_LEFT_FRONT 1U
#define RASPIMOUSE_SENSOR_RIGHT_FRONT 2U
#define RASPIMOUSE_SENSOR_RIGHT 3U
#define RASPIMOUSE_SENSORS 4U

typedef struct RaspimouseWorld RaspimouseWorld;

/* NULL, with a message, when there is none; the configuration is the target's host values. */
RaspimouseWorld *raspimouse_world_open(const AthrillDeviceTargetOps *target_ops, void *target);
void raspimouse_world_close(RaspimouseWorld *world);
uint32 raspimouse_world_step_usec(const RaspimouseWorld *world);
/* Back to the start, at time 0; 0 when it worked */
sint32 raspimouse_world_reset(RaspimouseWorld *world);
/* One step with these speeds of the wheels in rad/s, positive forward; 0 when it worked */
sint32 raspimouse_world_step(RaspimouseWorld *world, const double speeds[RASPIMOUSE_WHEELS]);
/* What a sensor sees, in m, INFINITY for nothing; 0 when the world has this sensor */
sint32 raspimouse_world_distance(RaspimouseWorld *world, uint32 sensor, double *distance);

#endif
