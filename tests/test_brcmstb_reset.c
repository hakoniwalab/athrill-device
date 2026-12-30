/* The BCM2712 reset banks.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdio.h>

#define BASE 0x100000000ULL

static const AthrillDeviceModelOps *const model = &athrill_device_brcmstb_reset_model;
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
	static const AthrillDeviceNode node = { .path = "/reset", .ops = &ops };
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
	TEST_CHECK(create(0x20U) == -1);
	TEST_CHECK(create(0x48U) == 0);
	TEST_CHECK(model->reset(dev) == 0);
	TEST_CHECK(model->mmio->read(dev, BASE - 4U, 4U, &value) == -1);
	TEST_CHECK(model->mmio->write(dev, BASE + size, 4U, 1U) == -1);
	TEST_CHECK(model->mmio->read(dev, BASE + 1U, 4U, &value) == -1);
	TEST_CHECK(model->mmio->write(dev, BASE, 8U, 1U) == -1);
	for (uint32 i = 0U; i < size; i += 4U) {
		TEST_CHECK(rd(i) == 0U);
	}
	wr(0U, 0x80000000U);
	wr(0U, 3U);
	wr(0x18U, UINT32_MAX);
	wr(0x30U, 1U);
	wr(4U, 2U);
	wr(0x1CU, 0x80000001U);
	TEST_CHECK(rd(8U) == 0x80000001U && rd(0x20U) == 0x7FFFFFFEU && rd(0x38U) == 1U);
	TEST_CHECK(rd(0U) == 0U && rd(4U) == 0U);
	for (uint32 i = 8U; i < 0x18U; i += 4U) {
		wr(i, UINT32_MAX);
		TEST_CHECK(rd(i) == (i == 8U ? 0x80000001U : 0U));
	}
	TEST_CHECK(model->reset(dev) == 0);
	TEST_CHECK(rd(8U) == 0U && rd(0x20U) == 0U && rd(0x38U) == 0U);
	model->destroy(dev);
	printf("test_brcmstb_reset: PASS\n");
	return 0;
}
