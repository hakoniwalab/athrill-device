/* SPDX-License-Identifier: MIT */
#include "ev3_config.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

const char *ev3_setting(const AthrillDeviceCreateArgs *args, const char *key)
{
	const char *text;
	if (args->target_ops->host_value && args->target_ops->host_value(args->target, key, &text) == 0) {
		return text;
	}
	return NULL;
}

static int port_kind(const AthrillDeviceCreateArgs *args, const char *key, std_bool robot,
	const char *const kinds[], unsigned count, const char **name)
{
	const char *text = ev3_setting(args, key);
	*name = NULL;
	if (!text || (!robot && !strcmp(text, "none"))) {
		return 0;
	}
	const char *separator = strchr(text, '=');
	if (robot && separator && separator[1] && !strchr(separator + 1, '=')) {
		*name = separator + 1;
	}
	if (robot ? *name != NULL : !separator) {
		size_t length = separator ? (size_t)(separator - text) : strlen(text);
		for (unsigned i = 1; i < count; i++) {
			if (strlen(kinds[i]) == length && !strncmp(kinds[i], text, length)) {
				return (int)i;
			}
		}
	}
	return -1;
}

sint32 ev3_configure(const AthrillDeviceCreateArgs *args, Ev3Config *config, std_bool robot)
{
	static const char *const sensors[] = { NULL, "touch", "colour", "gyro", "ultrasonic" };
	static const SensorKind sensor_kinds[] = { OPEN_PORT, TOUCH_1, COLOUR, GYRO, ULTRASONIC };
	static const char *const motors[] = { NULL, "large", "medium" };
	unsigned touches = 0;
	char key[32];
	for (unsigned i = 0; i < EV3_PORTS; i++) {
		snprintf(key, sizeof(key), "DEVICE_CONFIG_EV3_SENSOR_%u", i + 1);
		int kind = port_kind(args, key, robot, sensors, 5, &config->sensor_names[i]);
		if (kind == 1) {
			touches++;
		}
		if (kind < 0 || touches > 2) {
			fprintf(stderr, "ev3: invalid %s\n", key);
			return -1;
		}
		config->sensors[i] = kind == 1 && touches == 2 ? TOUCH_2 : sensor_kinds[kind];
		snprintf(key, sizeof(key), "DEVICE_CONFIG_EV3_MOTOR_%c", 'A' + i);
		kind = port_kind(args, key, robot, motors, 3, &config->motor_names[i]);
		if (kind < 0) {
			fprintf(stderr, "ev3: invalid %s\n", key);
			return -1;
		}
		config->motors[i] = (MotorKind)kind;
	}
	const char *text = ev3_setting(args, "DEVICE_CONFIG_EV3_BATTERY_MV");
	config->battery_mv = 8000;
	if (text) {
		char *end;
		errno = 0;
		unsigned long mv = strtoul(text, &end, 10);
		if (*text < '0' || *text > '9' || *end || errno || mv > UINT32_MAX / 500) {
			fprintf(stderr, "ev3: invalid DEVICE_CONFIG_EV3_BATTERY_MV\n");
			return -1;
		}
		config->battery_mv = (uint32)mv;
	}
	return 0;
}
