/*
 * athrill3 --physics with the library of the sensor device (include/athrill_physics.h).
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef HAKO_SENSOR_PHYSICS_MODULE_H
#define HAKO_SENSOR_PHYSICS_MODULE_H

#include "athrill_device_if.h"

#ifdef __cplusplus
extern "C" {
#endif

/* The conductor's cycle; 0 without --physics: then the device takes the physics on itself. */
uint64 hako_sensor_physics_cycle_usec(void);

/* Takes the worlds of all vehicles on. Returns their number; does no more when begin is end. */
uint32 hako_sensor_device_take_on(uint64 begin_usec, uint64 end_usec);

#ifdef HAKO_SENSOR_DEVICE_SNAPSHOT
void hako_sensor_device_state(const AthrillStateParts *parts);
#endif

#ifdef __cplusplus
}
#endif

#endif
