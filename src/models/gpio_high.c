/*
 * Input lines that the board holds high (athrill,gpio-high), such as a power
 * switch's fault output while there is no fault. gpios lists the lines. The
 * level is that of the pin, whatever the active flag of the entry says.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stdio.h>
#include <stdlib.h>

enum { MAX_LINES = 16 };

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillDeviceGpioLine lines[MAX_LINES];
	uint32 count;
} GpioHigh;

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	GpioHigh *high = calloc(1U, sizeof(*high));
	if (high == NULL) {
		return -1;
	}
	high->node = args->node;
	*instance = high;
	return 0;
}

/* [ADV-GPIO-003] An entry has three cells: the port, the pin and the flags. */
static sint32 connect_model(void *instance, const AthrillDeviceConnectArgs *args)
{
	GpioHigh *high = instance;
	const AthrillDeviceNode *node = high->node;
	const uint32 entry = 3U * sizeof(uint32);
	const void *data;
	uint32 size;

	high->resources = args->resources;
	high->context = args->context;
	if (node->ops->get_property(node->context, "gpios", &data, &size) != 0 ||
	    size == 0U || size % entry != 0U || size / entry > MAX_LINES) {
		fprintf(stderr, "%s: gpios needs 1 to %d <port pin flags> entries\n", node->path, MAX_LINES);
		return -1;
	}
	high->count = size / entry;
	for (uint32 i = 0U; i < high->count; i++) {
		if (args->resources->get_gpio(args->context, "gpios", i, &high->lines[i]) != 0) {
			fprintf(stderr, "%s: gpios entry %u is not a GPIO line\n", node->path, i);
			return -1;
		}
	}
	return 0;
}

/* [ADV-GPIO-003] By now every GPIO port listens to its lines. */
static sint32 reset(void *instance)
{
	GpioHigh *high = instance;
	for (uint32 i = 0U; i < high->count; i++) {
		if (high->resources->gpio_drive(high->context, high->lines[i], TRUE) != 0) {
			return -1;
		}
	}
	return 0;
}

static const AthrillDeviceStateOps high_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "athrill,gpio-high", 0
};

const AthrillDeviceModelOps athrill_device_gpio_high_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "gpio-high",
	.model_version = "1",
	.create = create,
	.destroy = free,
	.connect = connect_model,
	.reset = reset,
	.state = &high_state
};
