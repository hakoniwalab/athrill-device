/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "test_check.h"

#include <string.h>

enum { STATUS, TX, TX_READY, RX_LENGTH, RX, SENT, WORD0, WORD1, WORD2, WORD3 };
static const uint64 base = 0x600f0000U;
static const AthrillDeviceModelOps *const model = &athrill_device_esp32_vhci_model;
static void *chip;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = base;
	*size = 0x28U;
	return index ? -1 : 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	if (strcmp(name, "local-bd-address") || !context) {
		return -1;
	}
	*data = context;
	*size = 6U;
	return 0;
}

static uint64 frequency(void *context) { (void)context; return 160000000U; }
static void wake(void *context) { (void)context; }

static uint32 read_word(uint32 reg)
{
	uint64 value;

	TEST_CHECK(model->mmio->read(chip, base + 4U * reg, 4U, &value) == 0);
	return (uint32)value;
}

static void write_word(uint32 reg, uint32 value)
{
	TEST_CHECK(model->mmio->write(chip, base + 4U * reg, 4U, value) == 0);
}

static void registers(void)
{
	uint64 value;

	for (uint32 size = 1; size <= 8; size *= 2) {
		if (size != 4U) {
			TEST_CHECK(model->mmio->read(chip, base, size, &value) < 0);
			TEST_CHECK(model->mmio->write(chip, base, size, 1U) < 0);
		}
	}
	const uint64 invalid[] = {base - 4U, base + 1U, base + 0x28U, base + 0x100U};
	for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
		TEST_CHECK(model->mmio->read(chip, invalid[i], 4U, &value) < 0);
		TEST_CHECK(model->mmio->write(chip, invalid[i], 4U, 1U) < 0);
	}
	TEST_CHECK(model->mmio->read(chip, base + 4U, 4U, &value) < 0);
	for (uint32 reg = TX_READY; reg <= RX; reg++) {
		TEST_CHECK(model->mmio->write(chip, base + 4U * reg, 4U, 1U) < 0);
	}
	for (uint32 reg = WORD0; reg <= WORD3; reg++) {
		TEST_CHECK(read_word(reg) == 0U);
		write_word(reg, 0x80000000U + reg);
	}
	write_word(STATUS, 2);
	TEST_CHECK(read_word(STATUS) == 0U && !read_word(TX_READY));
	write_word(TX, 1);
	write_word(STATUS, 1);
	write_word(STATUS, 3);
	TEST_CHECK(read_word(STATUS) == 1U && !read_word(TX_READY));
	write_word(TX, 1);
	write_word(STATUS, 2);
	write_word(STATUS, 0);
	write_word(STATUS, 3);
	TEST_CHECK(read_word(STATUS) == 2U && read_word(TX_READY));
	TEST_CHECK(!read_word(RX_LENGTH) && !read_word(RX) && !read_word(SENT));
}

static void command(uint16 opcode)
{
	const uint8 bytes[] = {1, (uint8)opcode, (uint8)(opcode >> 8), 0};

	TEST_CHECK(read_word(TX_READY));
	for (uint32 i = 0; i < sizeof(bytes); i++) {
		write_word(TX, 0x100U | bytes[i]);
		TEST_CHECK(read_word(SENT) == (i == 3U));
	}
	write_word(SENT, 2);
	TEST_CHECK(read_word(SENT));
	write_word(SENT, 1);
	TEST_CHECK(!read_word(SENT));
}

static void reply(uint16 opcode, uint8 *data, uint32 size)
{
	const uint8 header[] = {4, 14, (uint8)(4U + size), 1, (uint8)opcode, (uint8)(opcode >> 8), 0};

	for (uint32 i = 0; i < sizeof(header) + size; i++) {
		TEST_CHECK(read_word(RX_LENGTH) == sizeof(header) + size - i);
		uint32 byte = read_word(RX);
		if (i < sizeof(header)) {
			TEST_CHECK(byte == header[i]);
		}
		else {
			data[i - sizeof(header)] = (uint8)byte;
		}
	}
}

static void run(const uint8 *address, uint8 random[16])
{
	const AthrillDeviceNodeOps node_ops = {.get_reg = get_reg, .get_property = property};
	const AthrillDeviceNode node = {.ops = &node_ops, .context = (void *)address};
	const AthrillDeviceTargetOps target = {.time_frequency_hz = frequency};
	const AthrillDeviceResourceOps resources = {.request_tick = wake};
	const AthrillDeviceCreateArgs args = {.node = &node, .target_ops = &target};
	const AthrillDeviceConnectArgs connect = {.resources = &resources};
	uint8 own[6];

	TEST_CHECK(model->create(&args, &chip) == 0);
	TEST_CHECK(model->connect(chip, &connect) == 0 && model->reset(chip) == 0);
	registers();
	command(0x0c03);
	command(0x1009);
	reply(0x0c03, NULL, 0);
	reply(0x1009, own, sizeof(own));
	for (uint32 i = 0; i < 6U; i++) {
		TEST_CHECK(own[i] == address[5U - i]);
	}
	TEST_CHECK(!read_word(RX_LENGTH) && !read_word(RX));
	for (unsigned i = 0; i < 2U; i++) {
		command(0x2018);
		reply(0x2018, random + 8U * i, 8);
	}
	TEST_CHECK(memcmp(random, random + 8, 8) != 0);
	for (unsigned i = 0; i < 16U; i++) {
		command(0x0c14);
	}
	TEST_CHECK(!read_word(TX_READY));
	for (unsigned i = 0; i < 255U; i++) {
		(void)read_word(RX);
	}
	TEST_CHECK(read_word(TX_READY));
	write_word(TX, 1);
	write_word(STATUS, 1);
	TEST_CHECK(!read_word(RX_LENGTH) && !read_word(TX_READY));
	write_word(STATUS, 2);
	command(0x0c03);
	reply(0x0c03, NULL, 0);
	write_word(STATUS, 1);
	for (uint32 reg = WORD0; reg <= WORD3; reg++) {
		TEST_CHECK(read_word(reg) == 0x80000000U + reg);
	}
	write_word(STATUS, 0);
	TEST_CHECK(!read_word(STATUS));
	for (uint32 reg = WORD0; reg <= WORD3; reg++) {
		TEST_CHECK(!read_word(reg));
	}
	write_word(WORD3, 33);
	TEST_CHECK(model->reset(chip) == 0 && !read_word(WORD3));
	model->destroy(chip);
}

int main(void)
{
	const uint8 address[] = {2, 1, 2, 3, 4, 5};
	uint8 first[16], second[16];

	run(address, first);
	run(address, second);
	TEST_CHECK(!memcmp(first, second, sizeof(first)));
	run((uint8[]){2, 1, 2, 3, 4, 6}, second);
	TEST_CHECK(memcmp(first, second, sizeof(first)) != 0);
	return 0;
}
