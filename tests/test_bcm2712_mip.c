/* The BCM2712 MSI registers and their GIC lines.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define BASE 0x100000000ULL
#define FIRST 100U

static const AthrillDeviceModelOps *const model = &athrill_device_bcm2712_mip_model;
static void *dev;
static uint32 range[] = { 9U, 0U, FIRST, 1U, 64U };
static uint32 cells = 5U;
static uint32 offset;
static std_bool has_offset;
static uint64 size = 0xC0U;
static uint32 resolved;
static uint32 rises[64];
static uint32 falls[64];
static std_bool high[64];
static std_bool fail_resolve;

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
	if (strcmp(name, "brcm,msi-offset") == 0) {
		if (!has_offset || index != 0U) {
			return -1;
		}
		*value = offset;
		return 0;
	}
	TEST_CHECK(strcmp(name, "msi-ranges") == 0);
	if (index >= cells) {
		return -1;
	}
	*value = range[index];
	return 0;
}

static sint32 resolve(void *context, uint32 phandle, const uint32 *cells,
	uint32 cell_count, AthrillDeviceIrqLine *line)
{
	(void)context;
	TEST_CHECK(phandle == 9U && cell_count == 3U);
	TEST_CHECK(cells[0] == 0U && cells[1] == FIRST + offset + resolved && cells[2] == 1U);
	line->value = 1000U + cells[1];
	resolved++;
	return fail_resolve ? -1 : 0;
}

static sint32 set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	uint64 number = line.value - 1000U - FIRST;

	(void)context;
	TEST_CHECK(number >= offset && number < offset + range[4]);
	TEST_CHECK(high[number] != level);
	high[number] = level;
	if (level) {
		rises[number]++;
	} else {
		falls[number]++;
	}
	return 0;
}

static sint32 create(void)
{
	static const AthrillDeviceNodeOps ops = {
		.struct_size = sizeof(ops), .get_reg = get_reg, .get_u32 = get_u32
	};
	static const AthrillDeviceNode node = { .path = "/mip", .ops = &ops };
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .irq_set = set
	};
	AthrillDeviceCreateArgs args = { .node = &node, .target_ops = &target };

	resolved = 0U;
	return model->create(&args, &dev);
}

static const AthrillDeviceResourceOps resources = {
	.struct_size = sizeof(resources), .resolve_interrupt = resolve
};
static const AthrillDeviceConnectArgs args = { &resources, NULL };

static void test_configuration(void)
{
	size = 0xB0U;
	TEST_CHECK(create() == -1);
	size = 0xC0U;
	cells = 4U;
	TEST_CHECK(create() == -1);
	cells = 5U;
	range[1] = 1U;
	TEST_CHECK(create() == -1);
	range[1] = 0U;
	range[3] = 4U;
	TEST_CHECK(create() == -1);
	range[3] = 1U;
	range[4] = 0U;
	TEST_CHECK(create() == -1);
	range[4] = 65U;
	TEST_CHECK(create() == -1);
	range[4] = 64U;
	has_offset = TRUE;
	offset = 1U;
	TEST_CHECK(create() == -1);
	offset = UINT32_MAX;
	TEST_CHECK(create() == -1);
	offset = 63U;
	range[4] = 1U;
	range[2] = UINT32_MAX;
	TEST_CHECK(create() == -1);
	range[2] = FIRST;
	TEST_CHECK(create() == 0);
	fail_resolve = TRUE;
	TEST_CHECK(model->connect(dev, &args) == -1);
	model->destroy(dev);
	fail_resolve = FALSE;
}

static uint32 rd(uint32 reg)
{
	uint64 value;

	TEST_CHECK(model->mmio->read(dev, BASE + reg, 4U, &value) == 0);
	return (uint32)value;
}

static void wr(uint32 reg, uint32 value)
{
	TEST_CHECK(model->mmio->write(dev, BASE + reg, 4U, value) == 0);
}

static void test_registers(void)
{
	uint64 value;

	TEST_CHECK(model->mmio->read(dev, BASE - 4U, 4U, &value) == -1);
	TEST_CHECK(model->mmio->write(dev, BASE + size, 4U, 0U) == -1);
	TEST_CHECK(model->mmio->read(dev, BASE + 1U, 4U, &value) == -1);
	TEST_CHECK(model->mmio->write(dev, BASE, 2U, 0U) == -1);
	for (uint32 i = 0U; i < size; i += 4U) {
		uint32 expected = i >= 0x40U && i <= 0x70U && i % 0x10U == 0U ? UINT32_MAX : 0U;

		TEST_CHECK(rd(i) == expected);
		if (i % 0x10U != 0U || i >= 0x80U) {
			wr(i, UINT32_MAX);
			TEST_CHECK(rd(i) == 0U);
		}
	}
	wr(0x20U, 1U);
	wr(0x30U, 0x80000000U);
	wr(0U, 0U);
	wr(0U, 63U);
	wr(0U, 63U);
	TEST_CHECK(rd(0U) == 0U && rd(0x80U) == 1U && rd(0x90U) == 0x80000000U);
	TEST_CHECK(rd(0xA0U) == 0U && rd(0xB0U) == 0U);
	wr(0x70U, 0U);
	TEST_CHECK(rd(0xB0U) == 0x80000000U && rises[63] == 0U);
	wr(0x50U, 0U);
	wr(0x40U, 0U);
	TEST_CHECK(rises[63] == 1U && falls[63] == 1U && rises[0] == 1U && falls[0] == 1U);
	TEST_CHECK(rd(0x80U) == 0U && rd(0x90U) == 0U && rd(0xB0U) == 0U);
	wr(0U, 63U);
	TEST_CHECK(rises[63] == 2U && falls[63] == 2U);
	wr(0U, 32U);
	wr(0U, 32U);
	TEST_CHECK(high[32] && rises[32] == 1U && rd(0x90U) == 1U);
	wr(0x50U, 1U);
	TEST_CHECK(!high[32] && rd(0x90U) == 1U);
	wr(0x50U, 0U);
	TEST_CHECK(high[32] && rises[32] == 2U);
	wr(0x10U, 32U);
	TEST_CHECK(!high[32] && rd(0x10U) == 0U && rd(0x90U) == 0U);
	wr(0U, 31U);
	TEST_CHECK(high[31]);
	TEST_CHECK(model->reset(dev) == 0);
	TEST_CHECK(!high[31] && rd(0x80U) == 0U && rd(0x20U) == 0U && rd(0x40U) == UINT32_MAX);
}

int main(void)
{
	test_configuration();
	has_offset = FALSE;
	offset = 0U;
	range[4] = 64U;
	TEST_CHECK(create() == 0 && model->connect(dev, &args) == 0 && resolved == 64U);
	TEST_CHECK(model->reset(dev) == 0);
	test_registers();
	model->destroy(dev);

	has_offset = TRUE;
	offset = 30U;
	range[4] = 3U;
	TEST_CHECK(create() == 0 && model->connect(dev, &args) == 0 && resolved == 3U);
	TEST_CHECK(model->reset(dev) == 0);
	wr(0x40U, 0U);
	wr(0x50U, 0U);
	wr(0U, 29U);
	wr(0U, 33U);
	wr(0x10U, UINT32_MAX);
	TEST_CHECK(rd(0x80U) == 0U && rd(0x90U) == 0U);
	wr(0U, 30U);
	wr(0U, 32U);
	TEST_CHECK(high[30] && high[32] && rd(0x80U) == 0x40000000U && rd(0x90U) == 1U);
	wr(0x10U, 30U);
	TEST_CHECK(!high[30] && high[32]);
	TEST_CHECK(model->reset(dev) == 0 && !high[32]);
	model->destroy(dev);
	printf("test_bcm2712_mip: PASS\n");
	return 0;
}
