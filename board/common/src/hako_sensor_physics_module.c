/*
 * athrill3 --physics: the conductor takes the physics on, for one cycle at a time, and the
 * sensor device only hands out the samples when their time comes. The physics itself is
 * behind hako_sensor_device_link.h, the same as without --physics.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "hako_sensor_physics_module.h"

#include "athrill_physics.h"

#include <stdio.h>

static uint64 cycle_usec;

uint64 hako_sensor_physics_cycle_usec(void)
{
	return cycle_usec;
}

static int open_physics(uint64_t cycle_ns)
{
	cycle_usec = cycle_ns / 1000U;
	return 1;
}

static int ready(void)
{
	if (hako_sensor_device_take_on(0U, 0U) == 0U) {
		fprintf(stderr, "ERROR: --physics: no machine has a vehicle in this library's world: one needs its "
			"device (such as hakoniwa,sensor-device with HAKO_AIRCRAFT_CONFIG_PATH), from the same path of the library\n");
		return 0;
	}
	return 1;
}

static void work(AthrillSimTime begin)
{
	const uint64 begin_usec = begin.ns / 1000U;

	(void)hako_sensor_device_take_on(begin_usec, begin_usec + cycle_usec);
}

static void close_physics(void)
{
	cycle_usec = 0U;
}

static const AthrillPhysicsModule module = {
	ATHRILL_PHYSICS_MODULE_MAGIC, ATHRILL_PHYSICS_MODULE_ABI, open_physics, ready, work, close_physics
};

#if defined(__GNUC__)
__attribute__((visibility("default")))
#endif
#ifdef _WIN32
__declspec(dllexport)
#endif
const AthrillPhysicsModule *athrill_physics_module(void);

const AthrillPhysicsModule *athrill_physics_module(void)
{
	return &module;
}
