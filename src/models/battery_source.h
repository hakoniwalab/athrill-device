/* SPDX-License-Identifier: MIT */
#ifndef ATHRILL_DEVICE_BATTERY_SOURCE_H
#define ATHRILL_DEVICE_BATTERY_SOURCE_H

#include "athrill_device_if.h"

#include <stdint.h>

typedef struct {
	const AthrillDeviceMotorStatusOps *motor_state;
	void *motor_instance;
	uint32 bus_uv;
	sint32 current_ua;
} BatterySource;

std_bool battery_source_read_cell(const AthrillDeviceNode *node, const char *name,
	uint32 *value, std_bool required);
sint32 battery_source_read(BatterySource *battery, const AthrillDeviceNode *node,
	std_bool require_bus);
sint32 battery_source_connect(BatterySource *battery, const AthrillDeviceNode *node,
	const AthrillDeviceConnectArgs *args);
void battery_source_sample(const BatterySource *battery, int64_t *bus_uv, int64_t *current_ua);

#endif
