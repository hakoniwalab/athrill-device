/* SPDX-License-Identifier: MIT */
#include "battery_source.h"

#include <math.h>
#include <stddef.h>
#include <stdio.h>

enum { MAX_MOTORS = 16 };

/* A property that is present has to be exactly one cell. An absent one
 * leaves value as it is. */
std_bool battery_source_read_cell(const AthrillDeviceNode *node, const char *name,
	uint32 *value, std_bool required)
{
	const void *data;
	uint32 size;
	uint32 second;
	if (node->ops->get_property == NULL) {
		if (node->ops->get_u32(node->context, name, 1U, &second) == 0) {
			return FALSE;
		}
	} else if (node->ops->get_property(node->context, name, &data, &size) == 0 &&
	    size != sizeof(uint32)) {
		return FALSE;
	}
	return node->ops->get_u32(node->context, name, 0U, value) == 0 || !required;
}

/* [ADV-CHIP-INA228-004] [ADV-ADC-004] */
sint32 battery_source_read(BatterySource *battery, const AthrillDeviceNode *node,
	std_bool require_bus)
{
	const char *bus = "athrill,bus-microvolt";
	const char *current = "athrill,current-microamp";
	uint32 value = 0U;

	if (!battery_source_read_cell(node, bus, &battery->bus_uv, require_bus) ||
	    battery->bus_uv > 85000000U) {
		fprintf(stderr, "%s: missing or invalid %s\n", node->path, bus);
		return -1;
	}
	if (!battery_source_read_cell(node, current, &value, FALSE)) {
		fprintf(stderr, "%s: missing or invalid %s\n", node->path, current);
		return -1;
	}
	battery->current_ua = (sint32)value;
	return 0;
}

static std_bool has_source(const AthrillDeviceNode *node)
{
	const void *property;
	uint32 size;
	uint32 phandle;
	if (node->ops->get_property != NULL &&
	    node->ops->get_property(node->context, "value-source", &property, &size) == 0) {
		return TRUE;
	}
	return node->ops->get_u32(node->context, "value-source", 0U, &phandle) == 0;
}

/* [ADV-CHIP-INA228-004] [ADV-ADC-004] */
sint32 battery_source_connect(BatterySource *battery, const AthrillDeviceNode *node,
	const AthrillDeviceConnectArgs *args)
{
	const AthrillDeviceResourceOps *r = args->resources;
	AthrillDeviceValueSource source;

	if (!has_source(node)) {
		return 0;
	}
	if (r->struct_size >= offsetof(AthrillDeviceResourceOps, get_motor_status) +
		sizeof(r->get_motor_status) &&
	    r->get_motor_status != NULL &&
	    r->get_motor_status(args->context, "value-source", &battery->motor_state,
		&battery->motor_instance) == 0) {
		return 0;
	}
	battery->motor_state = NULL;
	if (r->get_value_source == NULL ||
	    r->get_value_source(args->context, "value-source", &source) != 0) {
		return -1;
	}
	fprintf(stderr, "%s: value-source has no motor status, using fixed values\n", node->path);
	return 0;
}

/* [ADV-CHIP-INA228-004] Leave room for the fixed current, all motors and
 * the largest shunt in the signed product used for VSHUNT. */
static int64_t micro_units(float32 value)
{
	const int64_t limit = INT64_MAX / 1000000 / (MAX_MOTORS + 1);
	if (!isfinite(value)) {
		return 0;
	}
	double scaled = (double)value * 1000000.0;
	if (scaled > limit) {
		return limit;
	}
	if (scaled < -limit) {
		return -limit;
	}
	return (int64_t)round(scaled);
}

/* [ADV-CHIP-INA228-004] [ADV-ADC-004] */
void battery_source_sample(const BatterySource *battery, int64_t *bus_uv, int64_t *current_ua)
{
	std_bool have_voltage = FALSE;
	*bus_uv = battery->bus_uv;
	*current_ua = battery->current_ua;
	if (battery->motor_state == NULL) {
		return;
	}
	for (uint32 i = 0U; i < MAX_MOTORS; i++) {
		AthrillDeviceMotorStatus status = { 0 };
		if (battery->motor_state->motor_status(battery->motor_instance, i, &status) != 0) {
			break;
		}
		if (!have_voltage && isfinite(status.voltage_v) && status.voltage_v > 0.0F) {
			*bus_uv = micro_units(status.voltage_v);
			have_voltage = TRUE;
		}
		if (status.has_current) {
			*current_ua += micro_units(status.current_a);
		}
	}
}
