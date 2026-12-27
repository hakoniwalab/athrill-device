/* SPDX-License-Identifier: MIT */
#include "sdio_card.h"
#include "test_check.h"

#include <string.h>

static SdioCard card;
static AthrillSdProtocol *bus;
static AthrillSdResponse response;
static uint8 data[1024];
static uint8 result[1024];
static std_bool irq;

static void set_irq(void *context, std_bool level)
{
	(void)context;
	irq = level;
}

static uint32 cmd(uint32 index, uint32 arg)
{
	TEST_CHECK(athrill_sd_command(bus, index, arg, &response) == 0);
	return response.words[0];
}

static uint32 wr(uint32 address, uint8 value)
{
	return cmd(52, 0x80000000 | (address << 9) | value);
}

static void check(uint32 count, uint32 size, std_bool block, std_bool increment)
{
	uint32 arg = 0x10000000 | (block << 27) | (increment << 26) | (0x100 << 9) | count;
	for (uint32 i = 0; i < size; i++) {
		data[i] = (uint8)(1 + i);
	}
	TEST_CHECK(cmd(53, arg | 0x80000000) == 0 && response.data == ATHRILL_SD_DATA_WRITE);
	TEST_CHECK(athrill_sd_write(bus, data, size + 1) != 0);
	TEST_CHECK(athrill_sd_write(bus, data, size) == 0);
	TEST_CHECK(athrill_sd_transfer_done(bus) == 0);
	TEST_CHECK(cmd(53, arg) == 0 && response.data == ATHRILL_SD_DATA_READ);
	memset(result, 0, sizeof(result));
	TEST_CHECK(athrill_sd_read(bus, result, size) == 0);
	TEST_CHECK(athrill_sd_transfer_done(bus) == 0);
	for (uint32 i = 0; i < size; i++) {
		TEST_CHECK(result[i] == data[increment ? i : size - 1]);
	}
	TEST_CHECK(result[size] == 0);
}

int main(void)
{
	sdio_card_reset(&card);
	sdio_card_irq(&card, set_irq, NULL);
	TEST_CHECK(athrill_sd_protocol_create(&sdio_card_ops, &card, &bus) == 0);
	cmd(7, 0x10000);
	TEST_CHECK(cmd(53, 0x10000001) == 0x800);
	wr(2, 6);
	wr(0x110, 3);
	for (uint32 inc = 0; inc <= 1; inc++) {
		check(1, 1, FALSE, inc);
		check(3, 3, FALSE, inc);
		check(64, 64, FALSE, inc);
		check(511, 511, FALSE, inc);
		check(0, 512, FALSE, inc);
		check(171, 513, TRUE, inc);
		check(3, 9, TRUE, inc);
	}
	TEST_CHECK(cmd(53, 0x14000003) == 0);
	TEST_CHECK(wr(6, 1) == 1);
	TEST_CHECK(athrill_sd_read(bus, result, 3) != 0);
	TEST_CHECK(cmd(53, 0x18000000) == 0x100);
	TEST_CHECK(cmd(53, 0x17ffff02) == 0x100);
	TEST_CHECK(cmd(53, 0x30000001) == 0x200);
	TEST_CHECK(cmd(53, 0x04001203) == 0);
	TEST_CHECK(athrill_sd_read(bus, result, 3) == 0 && result[1] == 0x10);
	TEST_CHECK(athrill_sd_transfer_done(bus) == 0);
	sdio_card_pending(&card, 6);
	TEST_CHECK(!irq && cmd(52, 5 << 9) == 6);
	wr(4, 3);
	TEST_CHECK(irq);
	sdio_card_pending(&card, 4);
	TEST_CHECK(!irq);
	wr(4, 7);
	TEST_CHECK(irq);
	wr(4, 6);
	TEST_CHECK(!irq);
	wr(4, 7);
	TEST_CHECK(irq);
	sdio_card_pending(&card, 0);
	TEST_CHECK(!irq);
	athrill_sd_protocol_destroy(bus);
	return 0;
}
