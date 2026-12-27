/* SPDX-License-Identifier: MIT */
#include "sdio_card.h"
#include "test_check.h"

#include <string.h>

static SdioCard card;
static std_bool irq;

static void set_irq(void *context, std_bool level)
{
	(void)context;
	irq = level;
}

static uint8 byte(uint32 address, std_bool write, uint8 value)
{
	TEST_CHECK(brcm_backplane_byte(&card.chip, address, write, &value) == 0);
	return value;
}

static void window(uint32 address)
{
	for (uint32 i = 1; i < 4; i++) {
		byte(0x10009 + i, TRUE, (uint8)(address >> (8 * i)));
	}
}

static void cpu(uint8 reset)
{
	window(0x18100000);
	byte(0xa800, TRUE, reset);
}

static uint32 cccr(uint32 offset, uint8 value)
{
	AthrillSdResponse response;
	TEST_CHECK(sdio_card_ops.command(&card, 52, 0x88000000 | (offset << 9) | value, &response) == 0);
	return response.words[0];
}

static void download(uint32 skip, uint32 overlap, uint8 inverse)
{
	static const uint8 vars[] = {'x', '=', '1', 0, 0, 0, 0, 0, 2, 0, 0xfd, 0xff};
	sdio_card_reset(&card);
	AthrillSdResponse response;
	TEST_CHECK(sdio_card_ops.command(&card, 7, 0x10000, &response) == 0);
	cpu(1);
	for (uint32 i = 0; i < 3 * 0x8000; i++) {
		if (!(i % 0x8000)) {
			window(i);
		}
		if (!skip || i != skip) {
			byte(i % 0x8000, TRUE, (uint8)(i + 1));
		}
		if (overlap && i == overlap) {
			byte(i % 0x8000, TRUE, (uint8)(i + 1));
		}
	}
	for (uint32 i = 0; i < 3 * 0x8000; i++) {
		if (!(i % 0x8000)) {
			window(i);
		}
		if (!skip || i != skip) {
			TEST_CHECK(byte(i % 0x8000, FALSE, 0) == (uint8)(i + 1));
		}
	}
	window(BRCM_RAM_SIZE - 1);
	for (uint32 i = 0; i < sizeof(vars); i++) {
		byte(0x8000 - sizeof(vars) + i, TRUE, i == 10 ? inverse : vars[i]);
	}
	cpu(0);
	cccr(2, 6);
}

static void packet(void)
{
	AthrillSdResponse response;
	uint8 request[48] = {48, 0, 207, 255, 255, 0, 0, 12};
	uint8 reply[128];
	request[12] = 6;
	request[13] = 1;
	request[16] = 20;
	request[22] = 4;
	memcpy(request + 28, "cur_etheraddr", 14);
	sdio_card_irq(&card, set_irq, NULL);
	cccr(4, 3);
	TEST_CHECK(!irq);
	TEST_CHECK(sdio_card_ops.command(&card, 53, 0xa5000030, &response) == 0);
	TEST_CHECK(response.data == ATHRILL_SD_DATA_WRITE);
	TEST_CHECK(sdio_card_ops.write(&card, request, sizeof(request)) == 0);
	TEST_CHECK(sdio_card_ops.transfer_done(&card) == 0);
	TEST_CHECK(irq && card.chip.status == 0x40);
	window(0x18000000);
	byte(0x9020, TRUE, 0x40);
	cccr(4, 3);
	TEST_CHECK(!irq);
	for (uint32 i = 0; i < 2; i++) {
		TEST_CHECK(sdio_card_ops.command(&card, 53, 0x21000040, &response) == 0);
		TEST_CHECK(response.data == ATHRILL_SD_DATA_READ);
		TEST_CHECK(sdio_card_ops.read(&card, reply + i * 64, 64) == 0);
		TEST_CHECK(sdio_card_ops.transfer_done(&card) == 0);
	}
	TEST_CHECK(reply[22] == 4 && reply[28] == 2 && reply[33] == 3);
	TEST_CHECK(!memcmp(reply + 64, (uint8[64]){0}, 64));
}

int main(void)
{
	download(1, 0, 0xfd);
	TEST_CHECK(!card.chip.boot.ready && card.cccr[3] == 2);
	download(20, 0, 0xfd);
	TEST_CHECK(!card.chip.boot.ready && card.cccr[3] == 2);
	download(0, 20, 0xfd);
	TEST_CHECK(!card.chip.boot.ready && card.cccr[3] == 2);
	download(0, 0, 0xfc);
	TEST_CHECK(!card.chip.boot.ready && card.cccr[3] == 2);
	download(0, 0, 0xfd);
	TEST_CHECK(card.chip.boot.ready && card.cccr[3] == 6);
	TEST_CHECK(card.chip.status == 0x80 && card.chip.host_mailbox == 0x40008);
	byte(0x10008, TRUE, 8);
	TEST_CHECK(byte(0x10008, FALSE, 0) == 8);
	byte(0x1001e, TRUE, 2);
	TEST_CHECK(byte(0x1001e, FALSE, 0) == 2);
	byte(0x1000e, TRUE, 0x10);
	TEST_CHECK(byte(0x1000e, FALSE, 0) == 0xd0);
	window(0x18000000);
	byte(0x9024, TRUE, 0xf0);
	TEST_CHECK(byte(0x9024, FALSE, 0) == 0xf0);
	byte(0x904a, TRUE, 4);
	TEST_CHECK(byte(0x904a, FALSE, 0) == 4);
	TEST_CHECK(byte(0x904e, FALSE, 0) == 4);
	byte(0x9020, TRUE, 0x80);
	cpu(0);
	cccr(2, 6);
	TEST_CHECK(card.chip.status == 0);
	packet();
	cccr(2, 2);
	TEST_CHECK(card.cccr[3] == 2 && !irq && !card.port.synchronized);
	cccr(2, 6);
	TEST_CHECK(card.cccr[3] == 6 && irq);
	return 0;
}
