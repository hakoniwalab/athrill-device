/* SPDX-License-Identifier: MIT */
#include "sdio_card.h"
#include "test_check.h"

#include <string.h>

static SdioCard card;
static uint8 bytes[1600];
static const uint8 group[] = {1, 0, 94, 0, 0, 1};

static void chunk(std_bool write, uint32 address, uint8 *data, uint32 size)
{
	AthrillSdResponse response;
	uint32 arg = 0x24000000 | (address << 9) | (write ? 0x80000000 : 0);
	if (size >= 512) {
		arg |= 0x08000000 | (size / 512);
	} else {
		arg |= size & 511;
	}
	TEST_CHECK(!sdio_card_ops.command(&card, 53, arg, &response) && !response.words[0]);
	if (write) {
		TEST_CHECK(!sdio_card_ops.write(&card, data, size));
	} else {
		TEST_CHECK(!sdio_card_ops.read(&card, data, size));
	}
	TEST_CHECK(!sdio_card_ops.transfer_done(&card));
}

static void transfer(std_bool write, uint32 size)
{
	chunk(write, 0x8000, bytes, size);
}

static void header(uint32 size, uint8 channel)
{
	memset(bytes, 0, sizeof(bytes));
	bytes[0] = (uint8)size;
	bytes[1] = (uint8)(size >> 8);
	bytes[2] = (uint8)~bytes[0];
	bytes[3] = (uint8)~bytes[1];
	bytes[4] = card.port.tx_sequence;
	bytes[5] = channel;
	bytes[7] = 12;
}

static void sizes(void)
{
	const uint32 lengths[] = {13, 14, 60, 1514, 1518, 1519};
	for (uint32 i = 0; i < sizeof(lengths) / sizeof(lengths[0]); i++) {
		uint32 size = lengths[i];
		std_bool valid = size >= 14 && size <= 1518;
		memset(bytes, 0x73, sizeof(bytes));
		bytes[0] = 0x20;
		bytes[2] = 0;
		bytes[3] = 2;
		memcpy(bytes + 12, card.fmac.mac, 6);
		SdpcmPacket packet = {SDPCM_DATA, bytes, size + 12};
		const uint8 *frame = NULL;
		TEST_CHECK(brcm_data_tx(&card.fmac, &packet, &frame) == (valid ? size : 0));
		TEST_CHECK(!brcm_data_rx(&card.fmac, &card.port, bytes + 12, size));
		TEST_CHECK(card.port.count == valid);
		if (valid) {
			uint8 received[1600];
			TEST_CHECK(frame == bytes + 12);
			sdpcm_read(&card.port, received, sizeof(received));
			TEST_CHECK(received[5] == SDPCM_DATA && received[12] == 0x20 && !received[15]);
			TEST_CHECK(!memcmp(received + 16, frame, size) && !received[size + 16]);
		}
	}
	SdpcmPacket packet = {SDPCM_DATA, bytes, 64};
	const uint8 *frame = NULL;
	bytes[3] = 255;
	TEST_CHECK(!brcm_data_tx(&card.fmac, &packet, &frame));
	bytes[3] = 0;
	bytes[2] = 1;
	TEST_CHECK(!brcm_data_tx(&card.fmac, &packet, &frame));
	bytes[2] = 0;
	bytes[0] = 0x10;
	TEST_CHECK(!brcm_data_tx(&card.fmac, &packet, &frame));
	packet.size = 3;
	TEST_CHECK(!brcm_data_tx(&card.fmac, &packet, &frame));
}

static void split(std_bool write, uint8 *data, uint32 size)
{
	uint32 blocks = size / 512 * 512;
	if (blocks) {
		uint32 sent = card.fmac.tx_packets;
		chunk(write, 0x8000, data, blocks);
		if (blocks < size) {
			TEST_CHECK(card.fmac.tx_packets == sent);
		}
	}
	if (blocks < size) {
		chunk(write, 0x8000 + blocks, data + blocks, size - blocks);
	}
}

static void packets(void)
{
	uint8 frame[ETHERNET_FRAME_MAX];
	for (uint32 i = 0; i < sizeof(frame); i++) {
		frame[i] = (uint8)(i * 31 + i / 256);
	}
	memcpy(frame, card.fmac.mac, 6);
	for (uint32 size = 14; size <= sizeof(frame); size++) {
		uint32 length = size + 18;
		header(length, SDPCM_DATA);
		bytes[7] = 14;
		bytes[14] = 0x20;
		memcpy(bytes + 18, frame, size);
		uint32 sent = card.fmac.tx_packets;
		uint64 total = card.fmac.tx_bytes;
		split(TRUE, bytes, (length + 3) & ~3U);
		TEST_CHECK(card.fmac.tx_packets == sent + 1 && !card.port.incoming.length);
		TEST_CHECK(card.fmac.tx_bytes == total + size);
		TEST_CHECK(!memcmp(card.port.incoming.bytes + 18, frame, size));
		if (card.port.count) {
			transfer(FALSE, 64);
			TEST_CHECK(bytes[0] == SDPCM_HEADER && !card.port.count);
		}
		TEST_CHECK(!brcm_data_rx(&card.fmac, &card.port, frame, size));
		transfer(FALSE, 64);
		length = size + 16;
		TEST_CHECK((bytes[0] | bytes[1] << 8) == length);
		TEST_CHECK(bytes[5] == SDPCM_DATA && bytes[7] == 12 && bytes[12] == 0x20);
		uint32 padded = length <= 64 ? 64 : (length + 3) & ~3U;
		if (padded > 64) {
			split(FALSE, bytes + 64, padded - 64);
		}
		TEST_CHECK(!card.port.count && !memcmp(bytes + 16, frame, size));
		for (uint32 i = length; i < padded; i++) {
			TEST_CHECK(!bytes[i]);
		}
		if (size == 1514) {
			TEST_CHECK(!brcm_data_rx(&card.fmac, &card.port, frame, size));
			transfer(FALSE, 64);
			chunk(FALSE, 0x8000, bytes + 64, 1536);
			TEST_CHECK(!card.port.count && !memcmp(bytes + 16, frame, size));
			TEST_CHECK(!memcmp(bytes + length, (uint8[70]){0}, 70));
		}
	}
	sdpcm_reset(&card.port);
}

static uint32 reg(uint32 fn, uint32 address, std_bool write, uint8 value)
{
	AthrillSdResponse response;
	uint32 arg = (address << 9) | (fn << 28);
	if (write) {
		arg |= 0x88000000 | value;
	}
	TEST_CHECK(!sdio_card_ops.command(&card, 52, arg, &response));
	return response.words[0];
}

static uint32 counter(uint32 address)
{
	return reg(1, address, FALSE, 0) | (reg(1, address + 1, FALSE, 0) << 8);
}

static void recovery(void)
{
	uint8 frame[600] = {0};
	memcpy(frame, card.fmac.mac, 6);
	for (uint32 abort = 0; abort < 2; abort++) {
		sdpcm_reset(&card.port);
		uint32 sent = card.fmac.tx_packets;
		header(616, SDPCM_DATA);
		bytes[12] = 0x20;
		transfer(TRUE, 512);
		TEST_CHECK(counter(0x10019) == 512 && card.fmac.tx_packets == sent);
		TEST_CHECK(!reg(abort ? 0 : 1, abort ? 6 : 0x1000d, TRUE, 2));
		TEST_CHECK(!counter(0x10019) && !reg(1, 0x1000d, FALSE, 0));
		header(76, SDPCM_DATA);
		bytes[12] = 0x20;
		transfer(TRUE, 76);
		TEST_CHECK(card.fmac.tx_packets == sent + 1);
		TEST_CHECK(!brcm_data_rx(&card.fmac, &card.port, frame, sizeof(frame)));
		TEST_CHECK(!brcm_data_rx(&card.fmac, &card.port, frame, 60));
		transfer(FALSE, 64);
		TEST_CHECK(counter(0x1001b) == 552);
		TEST_CHECK(!reg(abort ? 0 : 1, abort ? 6 : 0x1000d, TRUE, abort ? 2 : 1));
		TEST_CHECK(!counter(0x1001b) && card.port.count == 1);
		transfer(FALSE, 76);
		TEST_CHECK(bytes[0] == 76 && !memcmp(bytes + 16, frame, 60));
	}
	sdpcm_reset(&card.port);
}

static void boundaries(void)
{
	for (uint32 cut = 1; cut < SDPCM_HEADER; cut++) {
		sdpcm_reset(&card.port);
		header(76, SDPCM_DATA);
		bytes[12] = 0x20;
		transfer(TRUE, cut);
		TEST_CHECK(!card.port.synchronized);
		chunk(TRUE, 0x8000 + cut, bytes + cut, 76 - cut);
		TEST_CHECK(card.port.tx_sequence == 1);
	}
	sdpcm_reset(&card.port);
	header(75, SDPCM_DATA);
	bytes[12] = 0x20;
	memcpy(bytes + 76, bytes, 75);
	bytes[80] = 1;
	uint32 sent = card.fmac.tx_packets;
	transfer(TRUE, 152);
	TEST_CHECK(card.fmac.tx_packets == sent + 2 && card.port.tx_sequence == 2);
	header(SDPCM_HEADER + SDPCM_MAX_PAYLOAD + 1, SDPCM_DATA);
	AthrillSdResponse response;
	TEST_CHECK(!sdio_card_ops.command(&card, 53, 0xa5000004, &response) && !response.words[0]);
	TEST_CHECK(sdio_card_ops.write(&card, bytes, 4) < 0 && !card.port.incoming.length);
	TEST_CHECK(!sdio_card_ops.command(&card, 53, 0xa6000004, &response) && response.words[0] == 0x100);
	sdpcm_reset(&card.port);
}

static void filter(void)
{
	uint8 frame[60] = {0};
	memcpy(frame, card.fmac.mac, 6);
	frame[5]++;
	TEST_CHECK(!brcm_data_rx(&card.fmac, &card.port, frame, sizeof(frame)) && !card.port.count);
	memcpy(frame, group, 6);
	TEST_CHECK(!brcm_data_rx(&card.fmac, &card.port, frame, sizeof(frame)) && !card.port.count);
	card.fmac.multicast[0] = 1;
	memcpy(card.fmac.multicast + 4, group, 6);
	card.fmac.multicast_size = 10;
	TEST_CHECK(!brcm_data_rx(&card.fmac, &card.port, frame, sizeof(frame)) && card.port.count == 1);
	frame[5]++;
	TEST_CHECK(!brcm_data_rx(&card.fmac, &card.port, frame, sizeof(frame)) && card.port.count == 1);
	memset(frame, 255, 6);
	TEST_CHECK(!brcm_data_rx(&card.fmac, &card.port, frame, sizeof(frame)) && card.port.count == 2);
	card.fmac.joined = FALSE;
	TEST_CHECK(!brcm_data_rx(&card.fmac, &card.port, frame, sizeof(frame)) && card.port.count == 2);
	SdpcmPacket packet = {SDPCM_DATA, bytes, 64};
	const uint8 *out;
	bytes[0] = 0x20;
	bytes[2] = 0;
	bytes[3] = 0;
	TEST_CHECK(!brcm_data_tx(&card.fmac, &packet, &out));
	card.fmac.joined = TRUE;
	sdpcm_reset(&card.port);
}

static void credits(void)
{
	uint8 limit = SDPCM_QUEUE;
	uint8 sequence = 0;
	for (uint32 i = 0; i < 600; i++) {
		TEST_CHECK((uint8)i != limit);
		header(76, SDPCM_DATA);
		bytes[12] = 0x20;
		transfer(TRUE, 76);
		if (card.port.count) {
			TEST_CHECK(card.chip.status & 0x40);
			transfer(FALSE, 64);
			TEST_CHECK(bytes[0] == 12 && bytes[4] == sequence++ && bytes[5] == SDPCM_DATA);
			limit = bytes[9];
			TEST_CHECK(limit == (uint8)(i + 1 + SDPCM_QUEUE));
		}
	}
	TEST_CHECK(card.port.tx_sequence == (uint8)600);
}

static void control(uint8 command)
{
	header(32, SDPCM_CONTROL);
	bytes[12] = command;
	bytes[16] = 4;
	bytes[20] = command == 3 ? 2 : 0;
	transfer(TRUE, 32);
}

static void full(void)
{
	uint8 frame[60] = {0};
	memcpy(frame, card.fmac.mac, 6);
	for (uint32 i = 0; i < SDPCM_QUEUE - 1; i++) {
		frame[59] = (uint8)i;
		TEST_CHECK(!brcm_data_rx(&card.fmac, &card.port, frame, sizeof(frame)));
	}
	TEST_CHECK(brcm_data_rx(&card.fmac, &card.port, frame, sizeof(frame)) < 0);
	control(12);
	TEST_CHECK(card.port.count == SDPCM_QUEUE);
	for (uint32 i = 0; i < SDPCM_QUEUE - 1; i++) {
		transfer(FALSE, 64);
		TEST_CHECK(bytes[5] == SDPCM_DATA);
		transfer(FALSE, 64);
		TEST_CHECK(bytes[11] == i);
	}
	transfer(FALSE, 64);
	TEST_CHECK(bytes[5] == SDPCM_CONTROL && bytes[12] == 12 && bytes[28] == 108);
	TEST_CHECK(!card.port.count);
	TEST_CHECK(!brcm_data_rx(&card.fmac, &card.port, frame, sizeof(frame)));
	control(3);
	TEST_CHECK(!card.fmac.joined && card.port.count == 1);
	transfer(FALSE, 64);
	TEST_CHECK(bytes[5] == SDPCM_CONTROL && bytes[12] == 3);
}

int main(void)
{
	sdio_card_reset(&card);
	card.selected = TRUE;
	card.chip.boot.ready = TRUE;
	card.cccr[2] = 6;
	card.cccr[3] = 6;
	card.block_size[2] = 512;
	card.fmac.up = TRUE;
	card.fmac.joined = TRUE;
	sizes();
	filter();
	packets();
	recovery();
	boundaries();
	credits();
	full();
	card.fmac.joined = TRUE;
	AthrillSdResponse response;
	TEST_CHECK(!sdio_card_ops.command(&card, 52, 0x80000402, &response));
	TEST_CHECK(!card.fmac.joined && !card.fmac.up && !card.port.count);
	return 0;
}
