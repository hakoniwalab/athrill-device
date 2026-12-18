/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#ifndef HAKO_SENSOR_INSTANCE_MODEL_H
#define HAKO_SENSOR_INSTANCE_MODEL_H

#include "athrill_device_if.h"
#include "hako_sensor_device_link.h"

void *hako_sensor_device_for_target(void *target);
#ifndef ATHRILL_HAKONIWA_PASSIVE
HakoSensorLink *hako_sensor_device_model_link(void *instance);
#endif

/* hakoniwa,sensor-instance: one sensor instance of the sensor host (hako_sensor_instance_model.c). */
extern const AthrillDeviceModelOps hako_sensor_instance_model_ops;

/* The board's sensor device's current values (hako_sensor_device_model.c); -1 without one. */
sint32 hako_sensor_device_sensor_sample(void *device, AthrillDeviceSensorSample *sample);
sint32 hako_sensor_device_gps_sample(void *device, AthrillDeviceGpsSample *sample);
/* Sensor instance index's values with the device's latched sample; -1 without them. */
sint32 hako_sensor_device_instance_sample(void *device, uint32 index, AthrillDeviceSensorSample *sample);
sint32 hako_sensor_device_instance_sample_at(void *device, uint32 index, uint64 time,
	AthrillDeviceSensorSample *sample);
sint32 hako_sensor_device_instance_gps_sample(void *device, uint32 index, AthrillDeviceGpsSample *sample);

#endif
