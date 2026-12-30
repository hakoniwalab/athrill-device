/* The BCM2712 GPIO registers and the lines of the SD slot.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define BASE 0x100000000ULL
#define DATA 0x04U
#define IODIR 0x08U
#define MASK 0x14U
#define STAT 0x1CU

static const AthrillDeviceModelOps *const model = &athrill_device_brcmstb_gpio_model;
static void *dev;
static uint32 widths[] = { 3U, 32U, 1U };
static uint32 count = 3U;
static uint32 cells = 2U;
static uint64 size = 0x80U;
static AthrillDeviceGpioEdge edges[96];
static void *inputs[96];
static uint32 publications;
static uint32 published[96];

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *length)
{
	(void)context;
	TEST_CHECK(index == 0U);
	*address = BASE;
	*length = size;
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (strcmp(name, "#gpio-cells") == 0) {
		*value = cells;
		return 0;
	}
	TEST_CHECK(strcmp(name, "brcm,gpio-bank-widths") == 0);
	if (index >= count) {
		return -1;
	}
	*value = widths[index];
	return 0;
}

static sint32 resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	(void)context;
	TEST_CHECK(spec->provider == 7U && strcmp(spec->provider_path, "/gpio") == 0);
	TEST_CHECK(strcmp(spec->provider_compatible, "brcm,brcmstb-gpio") == 0);
	TEST_CHECK(spec->cell_count == 2U && spec->cells[1] == 0U);
	line->value = 100U + spec->cells[0];
	return 0;
}

static sint32 subscribe(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *input)
{
	uint64 pin = line.value - 100U;

	(void)context;
	TEST_CHECK(pin < 96U && edges[pin] == NULL);
	edges[pin] = edge;
	inputs[pin] = input;
	return 0;
}

static sint32 publish(void *context, const AthrillDeviceGpioLine *lines, uint32 n, uint32 levels)
{
	(void)context;
	TEST_CHECK(n > 0U && n <= 32U);
	publications++;
	for (uint32 i = 0U; i < n; i++) {
		uint64 pin = lines[i].value - 100U;

		TEST_CHECK(pin < 96U && edges[pin] != NULL);
		published[pin] = (levels >> i) & 1U;
	}
	return 0;
}

static sint32 create(void)
{
	static const AthrillDeviceNodeOps ops = {
		.struct_size = sizeof(ops), .get_reg = get_reg, .get_u32 = get_u32
	};
	static const AthrillDeviceNode node = {
		.id = 7U, .path = "/gpio", .matched_compatible = "brcm,brcmstb-gpio", .ops = &ops
	};
	AthrillDeviceCreateArgs args = { .node = &node };

	return model->create(&args, &dev);
}

static void test_configuration(void)
{
	count = 0U;
	TEST_CHECK(create() == -1);
	count = 3U;
	widths[0] = 0U;
	TEST_CHECK(create() == -1);
	widths[0] = 33U;
	TEST_CHECK(create() == -1);
	widths[0] = 3U;
	size = 0x5FU;
	TEST_CHECK(create() == -1);
	size = 0x80U;
	cells = 1U;
	TEST_CHECK(create() == -1);
	cells = 2U;
}

static uint32 rd(uint32 offset)
{
	uint64 value;

	TEST_CHECK(model->mmio->read(dev, BASE + offset, 4U, &value) == 0);
	return (uint32)value;
}

static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(dev, BASE + offset, 4U, value) == 0);
}

static void test_accesses(void)
{
	static const uint64 addresses[] = { BASE - 4U, BASE + 1U, BASE + 0x60U, BASE + 0x100000000ULL };
	static const uint32 sizes[] = { 0U, 1U, 2U, 8U };
	uint64 value;

	for (uint32 i = 0U; i < 4U; i++) {
		TEST_CHECK(model->mmio->read(dev, addresses[i], 4U, &value) == -1);
		TEST_CHECK(model->mmio->write(dev, addresses[i], 4U, 0U) == -1);
		TEST_CHECK(model->mmio->read(dev, BASE, sizes[i], &value) == -1);
		TEST_CHECK(model->mmio->write(dev, BASE, sizes[i], 0U) == -1);
	}
	for (uint32 i = 0U; i < 0x60U; i += 4U) {
		static const uint32 valid[] = { 7U, UINT32_MAX, 1U };

		TEST_CHECK(rd(i) == (i % 0x20U == IODIR ? valid[i / 0x20U] : 0U));
	}
}

static void test_pins(void)
{
	/* The card detect input is low while the power output is high. */
	wr(DATA, 5U);
	TEST_CHECK(rd(DATA) == 0U && publications == 0U);
	wr(IODIR, 2U);
	TEST_CHECK(rd(DATA) == 5U && published[0] == 1U && published[2] == 1U);
	TEST_CHECK(published[1] == UINT32_MAX);
	edges[1](inputs[1], TRUE);
	edges[0](inputs[0], TRUE);
	wr(DATA, 4U);
	TEST_CHECK(rd(DATA) == 6U && published[0] == 0U);
	wr(DATA, 0xFFFFFFFCU);
	wr(IODIR, 0xFFFFFFFAU);
	TEST_CHECK(publications == 2U);
	wr(IODIR, 7U);
	TEST_CHECK(rd(DATA) == 3U);
	wr(IODIR, 0U);
	TEST_CHECK(rd(DATA) == 4U && published[1] == 0U);

	/* The last bit of a full bank and the first of the next have consecutive pin numbers. */
	wr(0x20U + IODIR, 0U);
	wr(0x20U + DATA, 0x80000001U);
	wr(0x40U + DATA, UINT32_MAX);
	wr(0x40U + IODIR, 0U);
	TEST_CHECK(published[32] == 1U && published[63] == 1U && published[64] == 1U);
	TEST_CHECK(rd(0x24U) == 0x80000001U && rd(0x44U) == 1U && rd(DATA) == 4U);
}

static void test_events(void)
{
	wr(0x40U + MASK, 2U);
	TEST_CHECK(rd(0x40U + MASK) == 0U);
	for (uint32 i = 0U; i <= STAT; i += 4U) {
		if (i != DATA && i != IODIR) {
			wr(i, UINT32_MAX);
			TEST_CHECK(rd(i) == (i == STAT ? 0U : 7U));
		}
	}
	edges[1](inputs[1], FALSE);
	TEST_CHECK(rd(STAT) == 0U);
	TEST_CHECK(model->reset(dev) == 0);
	TEST_CHECK(rd(DATA) == 1U && rd(IODIR) == 7U && rd(MASK) == 0U);
	TEST_CHECK(rd(0x24U) == 0U && rd(0x28U) == UINT32_MAX);
	wr(0x40U + MASK, 1U);
	TEST_CHECK(rd(0x40U + MASK) == 1U);
}

int main(void)
{
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .gpio_resolve = resolve, .gpio_subscribe = subscribe,
		.publish_gpio_outputs = publish
	};
	AthrillDeviceConnectArgs args = { .resources = &resources };

	test_configuration();
	TEST_CHECK(create() == 0);
	TEST_CHECK(model->connect(dev, &args) == 0);
	for (uint32 i = 0U; i < 96U; i++) {
		TEST_CHECK((edges[i] != NULL) == (i % 32U < widths[i / 32U]));
		published[i] = UINT32_MAX;
	}
	TEST_CHECK(model->reset(dev) == 0);
	test_accesses();
	test_pins();
	test_events();
	model->destroy(dev);
	printf("test_brcmstb_gpio: PASS\n");
	return 0;
}
