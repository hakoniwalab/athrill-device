/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#include "hako_sensor_physics_module.h"

/* With --physics the vehicle takes no step before work(), even on a restore. */
#if defined(__GNUC__)
__attribute__((visibility("default")))
#endif
#ifdef _WIN32
__declspec(dllexport)
#endif
void athrill_physics_state(const AthrillStateParts *parts)
{
	hako_sensor_device_state(parts);
}
