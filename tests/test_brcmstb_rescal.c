/* The BCM2712 PCIe and SATA calibration.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdio.h>

#define BASE 0x100000000ULL

static const AthrillDeviceModelOps *const model = &athrill_device_brcmstb_rescal_model;
static void *dev;
static uint64 size;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *length)
{
	(void)context;
	TEST_CHECK(index == 0U);
	*address = BASE;
	*length = size;
	return 0;
}

static sint32 create(uint64 length)
{
	static const AthrillDeviceNodeOps ops = { .struct_size = sizeof(ops), .get_reg = get_reg };
	static const AthrillDeviceNode node = { .path = "/rescal", .ops = &ops };
	AthrillDeviceCreateArgs args = { .node = &node };

	size = length;
	return model->create(&args, &dev);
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

int main(void)
{
	uint64 value;

	TEST_CHECK(create(0U) == -1);
	TEST_CHECK(create(0x14U) == -1);
	TEST_CHECK(create(0x10U) == 0);
	TEST_CHECK(model->reset(dev) == 0);
	TEST_CHECK(model->mmio->read(dev, BASE - 4U, 4U, &value) == -1);
	TEST_CHECK(model->mmio->write(dev, BASE + size, 4U, 1U) == -1);
	TEST_CHECK(model->mmio->read(dev, BASE + 1U, 4U, &value) == -1);
	TEST_CHECK(model->mmio->write(dev, BASE, 8U, 1U) == -1);
	TEST_CHECK(rd(0U) == 0U && rd(4U) == 0U && rd(8U) == 0U);
	wr(4U, 0xFEDCBA98U);
	wr(0U, 0xFFFFFFFEU);
	TEST_CHECK(rd(0U) == 0xFFFFFFFEU && rd(8U) == 0U);
	wr(0U, UINT32_MAX);
	wr(8U, 0U);
	wr(12U, UINT32_MAX);
	TEST_CHECK(rd(0U) == UINT32_MAX && rd(4U) == 0xFEDCBA98U);
	TEST_CHECK(rd(8U) == 1U && rd(12U) == 0U);
	wr(0U, rd(0U) & ~1U);
	wr(8U, UINT32_MAX);
	TEST_CHECK(rd(8U) == 0U);
	wr(0U, 1U);
	TEST_CHECK(model->reset(dev) == 0);
	TEST_CHECK(rd(0U) == 0U && rd(4U) == 0U && rd(8U) == 0U);
	model->destroy(dev);
	printf("test_brcmstb_rescal: PASS\n");
	return 0;
}
