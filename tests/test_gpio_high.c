/* SPDX-License-Identifier: MIT */
/* Lines that the board holds high, read back through the STM32 GPIO model. */
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

static const AthrillDeviceModelOps *model = &athrill_device_gpio_high_model;
static const AthrillDeviceModelOps *gpio = &athrill_device_stm32_gpio_model;
static uint32 size;
static uint32 good_entries;
static struct {
	AthrillDeviceGpioEdge callback;
	void *instance;
} pins[16];

static sint32 get_property(void *context, const char *name, const void **data, uint32 *bytes)
{
	static const uint8 cells[17 * 12];
	(void)context;
	*data = cells;
	*bytes = 12U; /* Not to be used after a failure */
	if (size == 0xffffffffU || strcmp(name, "gpios") != 0) {
		return -1;
	}
	*bytes = size;
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (strcmp(name, "reg") != 0 || index != 0U) {
		return -1;
	}
	*value = 0x40021000U;
	return 0;
}

static const AthrillDeviceNodeOps node_ops = {
	.struct_size = sizeof(AthrillDeviceNodeOps), .get_property = get_property, .get_u32 = get_u32
};
static AthrillDeviceNode node = { 0U, "/power-good", NULL, &node_ops, NULL };

/* Entry 0 is pin 3, entry 1 pin 11. */
static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)context;
	TEST_CHECK(strcmp(name, "gpios") == 0);
	if (index >= good_entries) {
		return -1;
	}
	line->value = 3U + 8U * index;
	return 0;
}

static sint32 resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	(void)context;
	line->value = spec->cells[0];
	return 0;
}

static sint32 subscribe(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge callback, void *instance)
{
	(void)context;
	pins[line.value].callback = callback;
	pins[line.value].instance = instance;
	return 0;
}

static sint32 drive(void *context, AthrillDeviceGpioLine line, std_bool level)
{
	(void)context;
	TEST_CHECK(line.value < 16U && pins[line.value].callback != NULL);
	pins[line.value].callback(pins[line.value].instance, level);
	return 0;
}

static sint32 publish(void *context, const AthrillDeviceGpioLine *lines, uint32 count, uint32 levels)
{
	(void)context;
	(void)lines;
	(void)count;
	(void)levels;
	return 0;
}

static const AthrillDeviceResourceOps resources = {
	.struct_size = sizeof(AthrillDeviceResourceOps), .get_gpio = get_gpio, .gpio_resolve = resolve,
	.gpio_subscribe = subscribe, .gpio_drive = drive, .publish_gpio_outputs = publish
};
static const AthrillDeviceConnectArgs connect_args = { .resources = &resources };

/* [ADV-GPIO-003.T1] */
static void held(void)
{
	AthrillDeviceCreateArgs args = { .node = &node };
	void *port;
	void *high;
	uint64 idr;

	size = 24U;
	good_entries = 2U;
	TEST_CHECK(gpio->create(&args, &port) == 0);
	TEST_CHECK(model->create(&args, &high) == 0);
	/* The board's node may be connected before the port. */
	TEST_CHECK(model->connect(high, &connect_args) == 0);
	TEST_CHECK(gpio->connect(port, &connect_args) == 0);
	for (unsigned i = 0; i < 2U; i++) {
		TEST_CHECK(model->reset(high) == 0);
		TEST_CHECK(gpio->reset(port) == 0);
		TEST_CHECK(gpio->mmio->read(port, 0x40021010U, 4U, &idr) == 0);
		TEST_CHECK(idr == 0x0808U);
	}
	/* Pin 3 as an output reads its own level, not the board's. */
	TEST_CHECK(gpio->mmio->write(port, 0x40021000U, 4U, 0x40U) == 0);
	TEST_CHECK(gpio->mmio->read(port, 0x40021010U, 4U, &idr) == 0);
	TEST_CHECK(idr == 0x0800U);
	model->destroy(high);
	gpio->destroy(port);
}

/* [ADV-GPIO-003.T2] */
static void refused(void)
{
	static const struct {
		uint32 size;
		uint32 good;
		sint32 result;
	} cases[] = {
		{ 0xffffffffU, 16U, -1 }, { 0U, 16U, -1 }, { 8U, 16U, -1 }, { 16U, 16U, -1 },
		{ 17U * 12U, 1000U, -1 }, { 24U, 1U, -1 }, { 16U * 12U, 16U, 0 }
	};
	AthrillDeviceCreateArgs args = { .node = &node };
	void *high;
	for (unsigned i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		size = cases[i].size;
		good_entries = cases[i].good;
		TEST_CHECK(model->create(&args, &high) == 0);
		TEST_CHECK(model->connect(high, &connect_args) == cases[i].result);
		model->destroy(high);
	}
}

int main(int argc, char **argv)
{
	TEST_CHECK(argc == 2);
	if (strcmp(argv[1], "held") == 0) {
		held();
	} else {
		TEST_CHECK(strcmp(argv[1], "refused") == 0);
		refused();
	}
	return 0;
}
