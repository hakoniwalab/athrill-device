/*
 * The Raspberry Pi Mouse's wheels and distance sensors in a world behind
 * hako_sensor_device_link.h, today the Hakoniwa Robot Runtime's
 * (board/robot-runtime).
 *
 * The world has two velocity actuators, left_wheel and right_wheel, whose
 * positive speed is forward. It may have four range sensors: ls, lf, rf and rs
 * (left, left front, right front, right). For the trace it may have the state of
 * a body body_state/base_footprint. Host values:
 *   DEVICE_CONFIG_RASPIMOUSE_MANIFEST         the manifest's path
 *   DEVICE_CONFIG_RASPIMOUSE_SENSOR_LIBRARY   optional: a library that brings the
 *   DEVICE_CONFIG_RASPIMOUSE_SENSOR_FUNCTION  sensor implementations which the
 *                                             manifest names, and its function
 *                                             int32_t f(void) that registers them
 *   DEVICE_CONFIG_RASPIMOUSE_TRACE_FILE       optional: a line for each step
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "raspimouse_world.h"

#include "hako_sensor_device_link.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static const char *const wheel_names[RASPIMOUSE_WHEELS] = { "left_wheel", "right_wheel" };
static const char *const sensor_names[RASPIMOUSE_SENSORS] = { "ls", "lf", "rf", "rs" };

struct RaspimouseWorld {
	HakoSensorLink *link;
	uint64_t time_usec;		/* of the last step */
	uint32_t wheels[RASPIMOUSE_WHEELS];
	std_bool has_sensor[RASPIMOUSE_SENSORS];
	uint32_t sensors[RASPIMOUSE_SENSORS];
	FILE *trace;
};

static const char *host_value(const AthrillDeviceTargetOps *target_ops, void *target, const char *key)
{
	const char *value = NULL;

	return (target_ops->host_value(target, key, &value) == 0) ? value : NULL;
}

static sint32 open_trace(RaspimouseWorld *world, const char *path)
{
	if (path == NULL) {
		return 0;
	}
	world->trace = fopen(path, "w");
	if (world->trace == NULL) {
		fprintf(stderr, "ERROR: DEVICE_CONFIG_RASPIMOUSE_TRACE_FILE: cannot write %s\n", path);
		return -1;
	}
	fprintf(world->trace, "time_usec,left_command_rad_s,right_command_rad_s,left_wheel_rad,right_wheel_rad,x_m,y_m,yaw_rad,"
		"left_m,left_front_m,right_front_m,right_m\n");
	return 0;
}

RaspimouseWorld *raspimouse_world_open(const AthrillDeviceTargetOps *target_ops, void *target)
{
	HakoSensorLinkConfig config = { 0 };
	RaspimouseWorld *world;
	uint32 i;

	config.aircraft_config_path = host_value(target_ops, target, "DEVICE_CONFIG_RASPIMOUSE_MANIFEST");
	config.sensor_library_path = host_value(target_ops, target, "DEVICE_CONFIG_RASPIMOUSE_SENSOR_LIBRARY");
	config.sensor_library_function = host_value(target_ops, target, "DEVICE_CONFIG_RASPIMOUSE_SENSOR_FUNCTION");
	config.runtime_commands = host_value(target_ops, target, "DEVICE_CONFIG_ROBOT_RUNTIME_COMMANDS");
	config.runtime_send = host_value(target_ops, target, "DEVICE_CONFIG_ROBOT_RUNTIME_SEND");
	config.pose_body = "body_state/base_footprint";
	if (config.aircraft_config_path == NULL) {
		fprintf(stderr, "ERROR: the Raspberry Pi Mouse's body needs DEVICE_CONFIG_RASPIMOUSE_MANIFEST\n");
		return NULL;
	}
	world = calloc(1U, sizeof(*world));
	if (world == NULL) {
		return NULL;
	}
	if (!hako_sensor_link_initialize(&config, &world->link)) {
		free(world);
		return NULL;
	}
	for (i = 0U; i < RASPIMOUSE_SENSORS; i++) {
		world->has_sensor[i] = hako_sensor_link_find_range(world->link, sensor_names[i], &world->sensors[i]) ? TRUE : FALSE;
	}
	for (i = 0U; i < RASPIMOUSE_WHEELS; i++) {
		if (!hako_sensor_link_find_wheel(world->link, wheel_names[i], &world->wheels[i])) {
			raspimouse_world_close(world);
			return NULL;
		}
	}
	if (open_trace(world, host_value(target_ops, target, "DEVICE_CONFIG_RASPIMOUSE_TRACE_FILE")) != 0) {
		raspimouse_world_close(world);
		return NULL;
	}
	return world;
}

void raspimouse_world_close(RaspimouseWorld *world)
{
	if (world->trace != NULL) {
		(void)fclose(world->trace);
	}
	hako_sensor_link_cleanup(world->link);
	free(world);
}

uint32 raspimouse_world_step_usec(const RaspimouseWorld *world)
{
	return hako_sensor_link_step_usec(world->link);
}

sint32 raspimouse_world_distance(RaspimouseWorld *world, uint32 sensor, double *distance)
{
	if (!world->has_sensor[sensor]) {
		return -1;
	}
	return hako_sensor_link_read_range(world->link, world->sensors[sensor], distance) ? 0 : -1;
}

static sint32 write_trace(RaspimouseWorld *world, const double speeds[RASPIMOUSE_WHEELS])
{
	HakoVehiclePoseSample pose = { 0 };
	double angles[RASPIMOUSE_WHEELS];
	uint32 i;

	for (i = 0U; i < RASPIMOUSE_WHEELS; i++) {
		if (!hako_sensor_link_read_wheel(world->link, world->wheels[i], &angles[i])) {
			return -1;
		}
	}
	(void)hako_sensor_link_read_pose(world->link, &pose);
	fprintf(world->trace, "%llu,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g,%.17g", (unsigned long long)world->time_usec,
		speeds[RASPIMOUSE_LEFT], speeds[RASPIMOUSE_RIGHT], angles[RASPIMOUSE_LEFT], angles[RASPIMOUSE_RIGHT],
		pose.x, pose.y, pose.yaw);
	for (i = 0U; i < RASPIMOUSE_SENSORS; i++) {
		double distance = INFINITY;

		if (world->has_sensor[i] && (raspimouse_world_distance(world, i, &distance) != 0)) {
			return -1;
		}
		fprintf(world->trace, ",%.17g", distance);
	}
	fprintf(world->trace, "\n");
	return 0;
}

sint32 raspimouse_world_step(RaspimouseWorld *world, const double speeds[RASPIMOUSE_WHEELS])
{
	HakoSensorSample sample;
	HakoGpsSample gps;
	bool has_gps = false;
	const char *reason = "no sample";
	uint32 i;

	for (i = 0U; i < RASPIMOUSE_WHEELS; i++) {
		if (!hako_sensor_link_write_wheel(world->link, world->wheels[i], speeds[i])) {
			return -1;
		}
	}
	if (!hako_sensor_link_advance(world->link, world->time_usec) ||
	    !hako_sensor_link_read(world->link, world->time_usec, &sample, &gps, &has_gps)) {
		(void)hako_sensor_link_state(world->link, &reason);
		fprintf(stderr, "ERROR: Raspberry Pi Mouse: the world cannot go on: %s\n", reason);
		return -1;
	}
	world->time_usec = sample.time_usec;
	return (world->trace != NULL) ? write_trace(world, speeds) : 0;
}
