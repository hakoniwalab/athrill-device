/*
 * The four distance sensors of the Raspberry Pi Mouse
 * (athrill,raspimouse-light-sensors): each is an infrared LED on a GPIO and a
 * phototransistor on an input of the A/D converter. The voltage of an input is
 * that of the light around, and more while its LED is on, by the light that an
 * obstacle sends back; the mouse's driver takes the difference.
 *
 *   led-gpios                     the LED of each input
 *   athrill,ambient-microvolt     each input's voltage with the LED off
 *   athrill,reflection-microvolt  what the LED adds, always the same; or
 *   value-source                  the node whose analog inputs 0 to 3 give it,
 *                                 at each time, as obstacles come and go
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
	std_bool has_source;
	const AthrillDeviceAnalogInputOps *source;
	void *source_instance;
} LightSensors;

static sint32 analog_input(void *instance, uint32 channel, uint32 *microvolts)
{
	const LightSensors *l = instance;
	const LightSensor *sensor;
	uint32 reflection;

	if (channel >= SENSORS) {
		return -1;
	}
	sensor = &l->sensors[channel];
	*microvolts = sensor->ambient;
	if (!sensor->led) {
		return 0;
	}
	reflection = sensor->reflection;
	if (l->has_source && (l->source->analog_input(l->source_instance, channel, &reflection) != 0)) {
		return -1;
	}
	*microvolts += reflection;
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
	uint32 source;
	uint32 i;

	if (l == NULL) {
		return -1;
	}
	l->node = node;
	l->has_source = (node->ops->get_u32(node->context, "value-source", 0U, &source) == 0) ? TRUE : FALSE;
	for (i = 0U; i < SENSORS; i++) {
		if ((node->ops->get_u32(node->context, "athrill,ambient-microvolt", i, &l->sensors[i].ambient) != 0) ||
		    (!l->has_source &&
		     (node->ops->get_u32(node->context, "athrill,reflection-microvolt", i, &l->sensors[i].reflection) != 0))) {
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
	if (l->has_source &&
	    (resources->get_analog_input(args->context, "value-source", &l->source, &l->source_instance) != 0)) {
		fprintf(stderr, "%s: the value-source has no analog inputs\n", l->node->path);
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

static void light_fields(void *instance, const AthrillStateIo *io)
{
	LightSensors *l = instance;
	uint32 i;

	for (i = 0U; i < SENSORS; i++) {
		ATHRILL_STATE_BOOL(io, l, sensors[i].led);
	}
}

static const AthrillDeviceStateOps light_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "athrill,raspimouse-light-sensors", 1, NULL, light_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_raspimouse_light_sensors_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "raspimouse-light-sensors", "1", NULL,
	light_create, free, NULL, NULL, NULL, NULL,
	light_connect, light_reset, light_tick, NULL, NULL, &light_state
};
