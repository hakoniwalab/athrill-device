/*
 * The Raspberry Pi Mouse's distance sensors (src/models/mcp3204.c and
 * raspimouse_light_sensors.c). Expected values are worked out from the
 * MCP3204's data sheet DS21298 (figures 5-1, 6-1 and equation 4-2), not from
 * running the models.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

static const AthrillDeviceModelOps *adc = &athrill_device_mcp3204_model;
static const AthrillDeviceModelOps *light = &athrill_device_raspimouse_light_sensors_model;
static void *adc_dev;
static void *light_dev;
static const AthrillDeviceAnalogInputOps *offered;
static void *offered_instance;
static AthrillDeviceGpioEdge edges[4];
static void *edge_instances[4];
static uint32 vref = 3300000U;
/* 0xABC, 0x800, the last one below 1, and the reference itself */
static uint32 ambient[4] = { 2213965U, 1650000U, 805U, 3300000U };
static uint32 reflection[4] = { 100000U, 825000U, 1U, 5000000U };
static std_bool has_source;
static uint32 source_microvolts;
static uint32 source_channel;
static sint32 source_result;

static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	(void)c;
	if ((strcmp(name, "athrill,vref-microvolt") == 0) && (index == 0U)) {
		*value = vref;
		return 0;
	}
	if ((strcmp(name, "athrill,ambient-microvolt") == 0) && (index < 4U)) {
		*value = ambient[index];
		return 0;
	}
	if ((strcmp(name, "value-source") == 0) && has_source) {
		*value = 7U;
		return 0;
	}
	if ((strcmp(name, "athrill,reflection-microvolt") == 0) && !has_source && (index < 4U)) {
		*value = reflection[index];
		return 0;
	}
	return -1;
}
static const AthrillDeviceNodeOps node_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
	NULL, get_u32, NULL, NULL, NULL
};
static sint32 get_gpio(void *c, const char *property, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)c;
	TEST_CHECK(strcmp(property, "led-gpios") == 0);
	line->value = index;
	return 0;
}
static sint32 watch_gpio(void *c, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge callback, void *instance)
{
	(void)c;
	edges[line.value] = callback;
	edge_instances[line.value] = instance;
	return 0;
}
static sint32 analog_input_provide(void *c, const AthrillDeviceAnalogInputOps *ops, void *instance)
{
	(void)c;
	offered = ops;
	offered_instance = instance;
	return 0;
}
static sint32 source_input(void *instance, uint32 channel, uint32 *microvolts)
{
	TEST_CHECK(instance == &source_microvolts);
	source_channel = channel;
	*microvolts = source_microvolts;
	return source_result;
}
static const AthrillDeviceAnalogInputOps source_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceAnalogInputOps), source_input
};
static std_bool source_exists;
/* `c` is NULL for the converter and not for the sensors */
static sint32 get_analog_input(void *c, const char *property, const AthrillDeviceAnalogInputOps **ops, void **instance)
{
	TEST_CHECK(strcmp(property, "value-source") == 0);
	if (c != NULL) {
		*ops = &source_ops;
		*instance = &source_microvolts;
		return source_exists ? 0 : -1;
	}
	if (offered == NULL) {
		return -1;
	}
	*ops = offered;
	*instance = offered_instance;
	return 0;
}

static void led(uint32 sensor, std_bool level)
{
	edges[sensor](edge_instances[sensor], level);
}
static uint8 byte(uint8 mosi)
{
	return adc->spi->exchange_byte(adc_dev, mosi);
}
/* as the mouse's driver does it */
static uint32 mouse_reads(uint32 channel)
{
	uint32 value;

	adc->spi->set_chip_select(adc_dev, TRUE);
	TEST_CHECK(byte(0x06U) == 0U);
	value = byte((uint8)(channel << 6));
	TEST_CHECK((value & 0xF0U) == 0U);
	value = (value << 8) | byte(0U);
	adc->spi->set_chip_select(adc_dev, FALSE);
	return value;
}

static void test_frames(void)
{
	TEST_CHECK(mouse_reads(0U) == 0xABCU);
	/* Linux's driver has the start bit in another place, and one byte less */
	adc->spi->set_chip_select(adc_dev, TRUE);
	TEST_CHECK(byte(0x60U) == 0U);
	TEST_CHECK(byte(0U) == 0xABU);
	TEST_CHECK(byte(0U) == 0xC7U);		/* bits 3 to 0, then 1 to 4 */
	/* a new conversion needs the chip select */
	TEST_CHECK(byte(0x60U) == 0xAAU);	/* bits 5 to 11: 1 0 1 0 1 0 1 */
	adc->spi->set_chip_select(adc_dev, FALSE);
}

static void test_repeated_result(void)
{
	adc->spi->set_chip_select(adc_dev, TRUE);
	TEST_CHECK(byte(0U) == 0U);		/* no start bit yet */
	(void)byte(0x06U);
	TEST_CHECK(byte(0U) == 0x0AU);
	TEST_CHECK(byte(0U) == 0xBCU);
	TEST_CHECK(byte(0xFFU) == 0x7AU);	/* bits 1 to 8 */
	TEST_CHECK(byte(0xFFU) == 0xA0U);	/* bits 9 to 11 */
	TEST_CHECK(byte(0xFFU) == 0U);
	adc->spi->set_chip_select(adc_dev, FALSE);
	TEST_CHECK(mouse_reads(0U) == 0xABCU);
}

static void test_conversion(void)
{
	TEST_CHECK(mouse_reads(1U) == 0x800U);
	TEST_CHECK(mouse_reads(2U) == 0U);
	TEST_CHECK(mouse_reads(3U) == 0xFFFU);	/* the highest code */
	/* D2 is not used */
	adc->spi->set_chip_select(adc_dev, TRUE);
	(void)byte(0x07U);
	TEST_CHECK(byte(0x40U) == 0x08U);
	adc->spi->set_chip_select(adc_dev, FALSE);
}

static uint32 differential(uint32 code)
{
	uint32 value;

	adc->spi->set_chip_select(adc_dev, TRUE);
	(void)byte(0x04U);
	value = byte((uint8)(code << 6));
	value = (value << 8) | byte(0U);
	adc->spi->set_chip_select(adc_dev, FALSE);
	return value;
}

static void test_differential(void)
{
	TEST_CHECK(differential(0U) == 700U);	/* 563965 uV * 4096 / 3.3 V = 700.0002 */
	TEST_CHECK(differential(1U) == 0U);
	TEST_CHECK(differential(2U) == 0U);
	TEST_CHECK(differential(3U) == 4095U);	/* 3299195 uV: 4095.0008 */
}

static void test_leds(void)
{
	led(1U, TRUE);
	TEST_CHECK(mouse_reads(1U) == 0xC00U);	/* 1.65 V + 0.825 V */
	TEST_CHECK(mouse_reads(0U) == 0xABCU);
	led(2U, TRUE);
	TEST_CHECK(mouse_reads(2U) == 1U);
	led(3U, TRUE);
	TEST_CHECK(mouse_reads(3U) == 0xFFFU);
	led(1U, FALSE);
	TEST_CHECK(mouse_reads(1U) == 0x800U);
	TEST_CHECK(light->reset(light_dev) == 0);
	TEST_CHECK(mouse_reads(2U) == 0U);
}

/* The reflections come from another node, at the time of each conversion. */
static void test_source(const AthrillDeviceCreateArgs *create, AthrillDeviceConnectArgs *connect)
{
	const AthrillDeviceAnalogInputOps *inputs;
	void *inputs_instance;
	uint32 microvolts = 0U;

	has_source = TRUE;
	light->destroy(light_dev);
	TEST_CHECK(light->create(create, &light_dev) == 0);
	connect->context = &source_exists;
	TEST_CHECK(light->connect(light_dev, connect) != 0);	/* the node has no analog inputs */
	source_exists = TRUE;
	TEST_CHECK(light->connect(light_dev, connect) == 0);
	inputs = offered;
	inputs_instance = offered_instance;
	TEST_CHECK(inputs->analog_input(inputs_instance, 1U, &microvolts) == 0 && microvolts == 1650000U);
	led(1U, TRUE);
	source_microvolts = 1000U;
	TEST_CHECK(inputs->analog_input(inputs_instance, 1U, &microvolts) == 0 && microvolts == 1651000U && source_channel == 1U);
	source_microvolts = 2000U;
	TEST_CHECK(inputs->analog_input(inputs_instance, 1U, &microvolts) == 0 && microvolts == 1652000U);
	source_result = -1;
	TEST_CHECK(inputs->analog_input(inputs_instance, 1U, &microvolts) != 0);
	led(1U, FALSE);
	TEST_CHECK(inputs->analog_input(inputs_instance, 1U, &microvolts) == 0 && microvolts == 1650000U);
	source_result = 0;
}

int main(void)
{
	static AthrillDeviceNode node;
	static AthrillDeviceResourceOps resources;
	AthrillDeviceCreateArgs create;
	AthrillDeviceConnectArgs connect;
	uint32 none;

	node.path = "/sensors";
	node.ops = &node_ops;
	memset(&create, 0, sizeof(create));
	create.node = &node;
	resources.struct_size = sizeof(resources);
	resources.get_gpio = get_gpio;
	resources.watch_gpio = watch_gpio;
	resources.analog_input_provide = analog_input_provide;
	resources.get_analog_input = get_analog_input;
	memset(&connect, 0, sizeof(connect));
	connect.resources = &resources;

	vref = 0U;
	TEST_CHECK(adc->create(&create, &adc_dev) != 0);
	vref = 3300000U;
	TEST_CHECK(adc->create(&create, &adc_dev) == 0);
	TEST_CHECK(adc->connect(adc_dev, &connect) != 0);	/* nothing on its inputs */
	TEST_CHECK(light->create(&create, &light_dev) == 0);
	resources.struct_size = 8U;				/* a runtime before ABI 1.26 */
	TEST_CHECK(light->connect(light_dev, &connect) != 0);
	resources.struct_size = sizeof(resources);
	TEST_CHECK(light->connect(light_dev, &connect) == 0);
	TEST_CHECK(adc->connect(adc_dev, &connect) == 0);
	TEST_CHECK(light->reset(light_dev) == 0);
	TEST_CHECK(adc->reset(adc_dev) == 0);
	TEST_CHECK(offered->analog_input(offered_instance, 4U, &none) != 0);

	test_frames();
	test_repeated_result();
	test_conversion();
	test_differential();
	test_leds();
	test_source(&create, &connect);
	adc->destroy(adc_dev);
	light->destroy(light_dev);
	printf("test_raspimouse_sensors: PASS\n");
	return 0;
}
