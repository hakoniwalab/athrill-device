/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#ifndef HAKO_SENSOR_REGISTERS_MODEL_H
#define HAKO_SENSOR_REGISTERS_MODEL_H

#include "athrill_device_if.h"

/* hakoniwa,sensor-registers: the sensor device's registers (hako_sensor_registers_model.c). */
extern const AthrillDeviceModelOps hako_sensor_registers_model_ops;

#ifdef HAKO_SENSOR_DEVICE_DRONE
void hako_sensor_registers_finish(void *instance);
#endif

#endif
