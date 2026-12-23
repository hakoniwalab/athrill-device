/*
 * The four distance sensors of the Raspberry Pi Mouse
 * (athrill,raspimouse-light-sensors): each is an infrared LED on a GPIO and a
 * phototransistor on an input of the A/D converter. The voltage of an input is
 * that of the light around, and more while its LED is on, by the light that an
 * obstacle sends back; the mouse's driver takes the difference.
 *
 *   led-gpios                     the LED of each input
 *   athrill,ambient-microvolt     each input's voltage with the LED off
 *   athrill,reflection-microvolt  what the LED adds
 *
 * The voltages are fixed: there is no world with obstacles yet.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>

#define SENSORS 4U

typedef struct {
	uint32 ambient;
	uint32 reflection;
	std_bool led;
} LightSensor;

typedef struct {
	const AthrillDeviceNode *node;
	LightSensor sensors[SENSORS];
} LightSensors;

static sint32 analog_input(void *instance, uint32 channel, uint32 *microvolts)
{
	const LightSensors *l = instance;
	const LightSensor *sensor;

	if (channel >= SENSORS) {
		return -1;
	}
	sensor = &l->sensors[channel];
	*microvolts = sensor->ambient;
	if (sensor->led) {
		*microvolts += sensor->reflection;
	}
	return 0;
}

static const AthrillDeviceAnalogInputOps analog_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceAnalogInputOps), analog_input
};

static void led_changed(void *instance, std_bool level)
{
	LightSensor *sensor = instance;

	sensor->led = level;
}

static sint32 light_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	LightSensors *l = calloc(1U, sizeof(*l));
	uint32 i;

	if (l == NULL) {
		return -1;
	}
	l->node = node;
	for (i = 0U; i < SENSORS; i++) {
		if ((node->ops->get_u32(node->context, "athrill,ambient-microvolt", i, &l->sensors[i].ambient) != 0) ||
		    (node->ops->get_u32(node->context, "athrill,reflection-microvolt", i, &l->sensors[i].reflection) != 0)) {
			fprintf(stderr, "%s: needs the voltages of %u sensors\n", node->path, SENSORS);
			free(l);
			return -1;
		}
	}
	*instance = l;
	return 0;
}

static sint32 light_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	LightSensors *l = instance;
	const AthrillDeviceResourceOps *resources = args->resources;
	uint32 i;

	if ((resources->struct_size < (offsetof(AthrillDeviceResourceOps, get_analog_input) + sizeof(resources->get_analog_input))) ||
	    (resources->analog_input_provide(args->context, &analog_ops, l) != 0)) {
		return -1;
	}
	for (i = 0U; i < SENSORS; i++) {
		AthrillDeviceGpioLine line;

		if ((resources->get_gpio(args->context, "led-gpios", i, &line) != 0) ||
		    (resources->watch_gpio(args->context, line, led_changed, &l->sensors[i]) != 0)) {
			fprintf(stderr, "%s: needs the led-gpios of %u sensors\n", l->node->path, SENSORS);
			return -1;
		}
	}
	return 0;
}

static sint32 light_reset(void *instance)
{
	LightSensors *l = instance;
	uint32 i;

	for (i = 0U; i < SENSORS; i++) {
		l->sensors[i].led = FALSE;
	}
	return 0;
}

static sint32 light_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	return 0;
}

const AthrillDeviceModelOps athrill_device_raspimouse_light_sensors_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "raspimouse-light-sensors", "1", NULL,
	light_create, free, NULL, NULL, NULL, NULL,
	light_connect, light_reset, light_tick
};
