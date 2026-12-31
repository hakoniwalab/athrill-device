/* SPDX-License-Identifier: MIT */
#include "sdio_card.h"
#include "models.h"
#include "test_check.h"

#include <string.h>

static SdioCard card;
static SdioCard *active = &card;

static uint32 cmd(uint32 index, uint32 arg)
{
	AthrillSdResponse response = {0};
	TEST_CHECK(sdio_card_ops.command(active, index, arg, &response) == 0);
	return response.words[0];
}

static uint32 read_byte(uint32 address)
{
	return cmd(52, address << 9);
}

static uint32 write_byte(uint32 address, uint32 value)
{
	return cmd(52, 0x88000000 | (address << 9) | value);
}

static void cis(uint32 fn, uint32 block, uint32 id)
{
	uint32 base = fn * 256;
	uint32 at = read_byte(base + 9) | read_byte(base + 10) << 8 | read_byte(base + 11) << 16;
	uint32 seen = 0;
	TEST_CHECK(at >= 0x1000 && at < 0x1300);
	for (uint32 i = 0; i < 8; i++) {
		uint32 type = read_byte(at++);
		if (type == 0xff) {
			TEST_CHECK(seen == 3);
			return;
		}
		uint32 length = read_byte(at++);
		TEST_CHECK(length <= 42);
		if (type == 0x20) {
			TEST_CHECK(length == 4);
			TEST_CHECK(read_byte(at) == 0xd0 && read_byte(at + 1) == 2);
			TEST_CHECK((read_byte(at + 2) | (read_byte(at + 3) << 8)) == id);
			seen |= 1;
		} else {
			TEST_CHECK(type == 0x22 && length == (fn ? 42 : 4));
			uint32 pos = at + (fn ? 12 : 1);
			TEST_CHECK((read_byte(pos) | read_byte(pos + 1) << 8) == block);
			seen |= 2;
		}
		at += length;
	}
	TEST_CHECK(0);
}

static uint64 frequency(void *context)
{
	(void)context;
	return 1000000U;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	if (strcmp(name, "athrill,chip") != 0) {
		return -1;
	}
	*data = context;
	*size = 4U;
	return 0;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	if (strcmp(name, "athrill,chip") || index) {
		return -1;
	}
	*value = *(const uint32 *)context;
	return 0;
}

static void chips(void)
{
	const AthrillDeviceModelOps *model = &athrill_device_sdio_card_model;
	AthrillDeviceNodeOps ops = {.get_property = property, .get_u32 = cell};
	AthrillDeviceTargetOps target = {.time_frequency_hz = frequency};
	uint32 number = 123U;
	AthrillDeviceNode node = {.ops = &ops, .context = &number, .path = "/card"};
	AthrillDeviceCreateArgs args = {.target_ops = &target, .node = &node};
	void *instance = NULL;
	TEST_CHECK(model->create(&args, &instance) != 0 && !instance);
	number = 43430U;
	TEST_CHECK(model->create(&args, &instance) == 0);
	model->destroy(instance);
	number = 43455U;
	TEST_CHECK(model->create(&args, &instance) == 0);
	active = instance;
	TEST_CHECK(model->reset(active) == 0);
	TEST_CHECK(cmd(7U, 0x10000U) == 0x900U);
	cis(0, 32U, 0x4345U);
	cis(1, 64U, 0x4345U);
	cis(2, 512U, 0x4345U);
	model->destroy(active);
	active = &card;
}

int main(void)
{
	sdio_card_reset(&card);
	TEST_CHECK(cmd(5, 0) == 0x20ff8000);
	TEST_CHECK(cmd(5, 0x100000) == 0xa0ff8000);
	TEST_CHECK(cmd(3, 0) == 0x10500);
	TEST_CHECK(cmd(7, 0x10000) == 0x900);
	cis(0, 32, 0xa9a6U);
	TEST_CHECK(write_byte(0xf1, 2) == 2 && read_byte(0xf1) == 2);
	cis(1, 64, 0xa9a6U);
	cis(2, 512, 0xa9a6U);
	TEST_CHECK(read_byte(0x100) == 0 && read_byte(0x200) == 0);
	TEST_CHECK(write_byte(2, 0xff) == 6 && read_byte(3) == 2);
	TEST_CHECK(write_byte(7, 2) == 2 && write_byte(0x13, 2) == 3);
	TEST_CHECK(write_byte(0x110, 64) == 64 && write_byte(0x211, 2) == 2);
	TEST_CHECK(write_byte(0x110, 65) == 0x100 && read_byte(0x110) == 64);
	TEST_CHECK(cmd(52, 0x30000000) == 0x200 && read_byte(0x1ffff) == 0x100);
	TEST_CHECK(write_byte(6, 8) == 0 && read_byte(2) == 0x800);
	TEST_CHECK(cmd(7, 0x10000) == 0x900 && read_byte(2) == 0 && read_byte(0x110) == 0);
	chips();
	return 0;
}
