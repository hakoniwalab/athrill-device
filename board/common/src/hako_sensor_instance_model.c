/*
 * hakoniwa,sensor-instance: one sensor of the sensor host (docs/sensor-host.md), a value
 * source a chip's value-source can name. The node's name is the instance's name in the
 * sensor host's configuration (HAKO_SENSOR_DEVICE_SENSORS), which gives its type, its
 * adapter and its mount; a node without an entry there is an error.
 *
 * Its ordinary sample is the instance value the sensor device latched last. Its
 * time-resolved sample is unchanged at a latch time and interpolated between retained
 * latches: what the instance's adapter measured at its mount. In a build without the
 * sensor host (the passive reference plugin) it hands the sensor device's own values, so
 * that a board wired to instances can still be built and checked.
 *
 * The node may also name a LiDAR of the world. It then offers its scans, and may be in
 * any machine of the process: the vehicle can belong to another one, made before.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "hako_sensor_instance_model.h"
#include "hako_sensor_device_link.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
	void *target;
	void *device;
	const char *path;
	const char *type;
	uint32 index;
	const char *name;
} HakoSensorInstance;

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	HakoSensorInstance *sensor = calloc(1U, sizeof(*sensor));
	if (sensor == NULL) {
		return -1;
	}
	sensor->target = args->target;
	sensor->path = args->node->path;
	*instance = sensor;
	return 0;
}

static void destroy(void *instance)
{
	free(instance);
}

static sint32 sensor_sample(void *instance, AthrillDeviceSensorSample *sample)
{
	HakoSensorInstance *sensor = instance;
	return hako_sensor_device_instance_sample(sensor->device, sensor->index, sample);
}

static sint32 sensor_sample_at(void *instance, uint64 time,
	AthrillDeviceSensorSample *sample)
{
	HakoSensorInstance *sensor = instance;
	return hako_sensor_device_instance_sample_at(sensor->device, sensor->index, time, sample);
}

static sint32 gps_sample(void *instance, AthrillDeviceGpsSample *sample)
{
	HakoSensorInstance *sensor = instance;
	return hako_sensor_device_instance_gps_sample(sensor->device, sensor->index, sample);
}

/* A sensor drives no actuators: the motors are the sensor device's. */
static sint32 actuator_output(void *instance, const float32 *values, uint32 count)
{
	(void)instance;
	(void)values;
	(void)count;
	return -1;
}

/* ABI 1.22: the chips' sample periods go to the sensor host, which checks them against
 * the instance's adapter. Without the sensor host there is nothing to check. */
static sint32 sample_period(void *instance, uint32 kind, uint64 period_ns)
{
#ifdef ATHRILL_HAKONIWA_PASSIVE
	(void)instance;
	(void)kind;
	(void)period_ns;
	return -1;
#else
	HakoSensorInstance *sensor = instance;
	return hako_sensor_link_instance_sample_period(hako_sensor_device_model_link(sensor->device),
		sensor->index, kind, period_ns) ? 0 : -1;
#endif
}

static const AthrillDeviceSamplePeriodOps sample_period_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceSamplePeriodOps), sample_period
};

#ifndef ATHRILL_HAKONIWA_PASSIVE
static sint32 range_scan(void *instance, uint64 sequence, AthrillDeviceRangeScan *scan,
	float32 *ranges, uint32 capacity)
{
	const HakoSensorInstance *sensor = instance;
	HakoRangeScan source;
	const int result = hako_sensor_link_read_range_scan(sensor->name, sequence, &source, ranges, capacity);

	if (result != 1) {
		return result;
	}
	scan->sequence = source.sequence;
	scan->sample_time_ns = source.sample_time_ns;
	scan->horizontal_count = source.horizontal_count;
	scan->vertical_count = source.vertical_count;
	scan->angle_min = source.angle_min;
	scan->angle_increment = source.angle_increment;
	scan->vertical_angle_min = source.vertical_angle_min;
	scan->vertical_angle_increment = source.vertical_angle_increment;
	scan->range_min = source.range_min;
	scan->range_max = source.range_max;
	return 1;
}

static const AthrillDeviceRangeScanOps range_scan_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceRangeScanOps), range_scan
};

/* The value comes from the world, and not from the sensor device of this machine. */
static sint32 connect_range_scan(HakoSensorInstance *sensor, const AthrillDeviceConnectArgs *args)
{
	const AthrillDeviceResourceOps *r = args->resources;

	sensor->device = NULL;
	if (r == NULL || r->struct_size < offsetof(AthrillDeviceResourceOps, range_scan_provide) +
	    sizeof(r->range_scan_provide) || r->range_scan_provide == NULL) {
		printf("ERROR: hako_sensor_device: %s is a LiDAR, which needs a newer Athrill\n", sensor->path);
		return -1;
	}
	return r->range_scan_provide(args->context, &range_scan_ops, sensor);
}
#endif

static sint32 connect_model(void *instance, const AthrillDeviceConnectArgs *args)
{
	const AthrillDeviceResourceOps *r = args->resources;
	HakoSensorInstance *sensor = instance;
	/* All models have now been created, irrespective of their DT node order. */
	sensor->device = hako_sensor_device_for_target(sensor->target);
#ifdef ATHRILL_HAKONIWA_PASSIVE
	sensor->type = "device";
#else
	const char *name = strrchr(sensor->path, '/');

	sensor->name = name != NULL ? name + 1 : sensor->path;
	if (hako_sensor_link_has_range_scan(sensor->name)) {
		return connect_range_scan(sensor, args);
	}
	if (sensor->device == NULL) {
		printf("ERROR: hako_sensor_device: %s: no LiDAR of this name; the machine with the vehicle must come first\n",
			sensor->path);
		return -1;
	}
	if (!hako_sensor_link_sensor_instance(hako_sensor_device_model_link(sensor->device), sensor->name,
		&sensor->type, &sensor->index)) {
		printf("ERROR: hako_sensor_device: %s has no entry in HAKO_SENSOR_DEVICE_SENSORS\n", sensor->path);
		return -1;
	}
#endif
	if (r == NULL || r->struct_size < offsetof(AthrillDeviceResourceOps, sample_period_provide) +
	    sizeof(r->sample_period_provide) || r->sample_period_provide == NULL) {
		return 0;	/* an older runtime: no chip periods */
	}
	return r->sample_period_provide(args->context, &sample_period_ops, instance);
}

static const AthrillDeviceValueProviderOps value_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceValueProviderOps), sensor_sample, gps_sample,
	actuator_output, sensor_sample_at
};

static const AthrillDeviceStateOps instance_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "hakoniwa,sensor-instance", 0
};

const AthrillDeviceModelOps hako_sensor_instance_model_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "hakoniwa-sensor-instance", "1", NULL,
	create, destroy, NULL, NULL, NULL, NULL, connect_model, NULL, NULL, NULL,
	&value_ops, &instance_state
};
