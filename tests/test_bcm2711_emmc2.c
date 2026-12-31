/*
 * The SD controllers of the Raspberry Pi 4 and 5. Register values and descriptor
 * layouts follow the SD Host Controller Simplified Specification 3.00.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_protocol_sd.h"
#include "sdio_card.h"
#include "test_check.h"

#include <string.h>
#include <unistd.h>

#define BASE 0xFE340000U
#define CONFIG 0x100034000ULL
#define HIGH_RAM 0x50000000U
#define BUS 0xC0000000U
#define R1 0x1AU
#define R1B 0x1BU
#define R2 0x09U
#define DATA 0x20U
#define ABORT 0xC0U
#define DMA 1U
#define COUNT 2U
#define AUTO12 4U
#define AUTO23 8U
#define READ 16U
#define MULTI 32U

static const AthrillDeviceModelOps *host = &athrill_device_bcm2711_emmc2_model;
static void *dev;
static std_bool irq;
static const void *card_ops;
static void *card_instance;
static char image[] = TEST_TMP_DIR "/athrill-emmc2-XXXXXX";
static uint8 memory[0x40000];
static uint8 disk[0x24000];
static uint32 memory_reads, memory_writes;
static uint64 last_write;
static uint32 commands, last_command, last_arg, first_command, first_arg;
static uint32 block_size, position, completed, fail_command;
static SdioCard sdio;

static sint32 get_reg(void *ctx, uint32 index, uint64 *base, uint64 *size)
{
	(void)ctx;
	if (host == &athrill_device_bcm2712_sdhci_model && index == 1U) {
		*base = CONFIG;
		*size = 0x200U;
		return 0;
	}
	TEST_CHECK(index == 0U);
	*base = BASE;
	*size = host == &athrill_device_bcm2712_sdhci_model ? 0x260U : 0x100U;
	return 0;
}

static sint32 get_interrupt(void *ctx, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)ctx;
	TEST_CHECK(name == NULL && index == 0U);
	line->value = 42U;
	return 0;
}

static sint32 irq_set(void *ctx, AthrillDeviceIrqLine line, std_bool level)
{
	(void)ctx;
	TEST_CHECK(line.value == 42U && level != irq);
	irq = level;
	return 0;
}

static sint32 memory_read(void *ctx, uint64 address, void *data, uint32 size)
{
	(void)ctx;
	TEST_CHECK(address < 0x40000000U && size > 0U && size <= 65536U);
	memory_reads++;
	if (address + size > sizeof(memory)) {
		return -1;
	}
	memcpy(data, memory + address, size);
	return 0;
}

static sint32 memory_write(void *ctx, uint64 address, const void *data, uint32 size)
{
	(void)ctx;
	TEST_CHECK(size > 0U && size <= 65536U);
	last_write = address;
	if (host == &athrill_device_bcm2712_sdhci_model) {
		address -= HIGH_RAM;
	} else {
		TEST_CHECK(address < 0x40000000U);
	}
	memory_writes++;
	if (address >= sizeof(memory) || size > sizeof(memory) - address) {
		return -1;
	}
	memcpy(memory + address, data, size);
	return 0;
}

static sint32 command(void *ctx, uint32 index, uint32 arg, AthrillSdResponse *r)
{
	(void)ctx;
	if (commands == 0U) {
		first_command = index;
		first_arg = arg;
	}
	commands++;
	last_command = index;
	last_arg = arg;
	if (index == fail_command) {
		return -1;
	}
	if (index == 0U || index == 55U) {
		return 0;
	}
	r->kind = ATHRILL_SD_RESPONSE_SHORT;
	r->has_index = TRUE;
	r->words[0] = arg;
	if (index == 2U) {
		r->kind = ATHRILL_SD_RESPONSE_LONG;
		r->has_index = FALSE;
		r->words[0] = 0x01234567U;
		r->words[1] = 0x89ABCDEFU;
		r->words[2] = 0xFEDCBA98U;
		r->words[3] = 0x76543210U;
	} else if (index == 12U) {
		r->words[0] = 0xAABBCCDDU;
	} else if (index == 17U || index == 18U || index == 24U || index == 25U) {
		r->data = index < 24U ? ATHRILL_SD_DATA_READ : ATHRILL_SD_DATA_WRITE;
		position = arg * block_size;
	}
	return 0;
}

static sint32 read_card(void *ctx, uint8 *data, uint32 size)
{
	(void)ctx;
	TEST_CHECK(size == block_size && position + size <= sizeof(disk));
	memcpy(data, disk + position, size);
	return 0;
}

static sint32 write_card(void *ctx, const uint8 *data, uint32 size)
{
	(void)ctx;
	TEST_CHECK(size == block_size && position + size <= sizeof(disk));
	memcpy(disk + position, data, size);
	return 0;
}

static sint32 done(void *ctx)
{
	(void)ctx;
	completed++;
	return 0;
}

static const AthrillSdCardOps fake = {command, read_card, write_card, done};

static sint32 provide_card(void *ctx, const void *ops, void *card)
{
	(void)ctx;
	card_ops = ops;
	card_instance = card;
	return 0;
}

static sint32 get_card(void *ctx, const void **ops, void **card)
{
	(void)ctx;
	*ops = card_ops;
	*card = card_instance;
	return card_ops == NULL ? -1 : 0;
}

static sint32 host_value(void *ctx, const char *key, const char **value)
{
	(void)ctx;
	TEST_CHECK(strcmp(key, "DEVICE_CONFIG_SDCARD_IMAGE") == 0);
	*value = image;
	return 0;
}

static uint32 read_reg(uint32 offset, uint32 size)
{
	uint64 value;
	TEST_CHECK(host->mmio->read(dev, BASE + offset, size, &value) == 0);
	return (uint32)value;
}

static void write_reg(uint32 offset, uint32 size, uint32 value)
{
	TEST_CHECK(host->mmio->write(dev, BASE + offset, size, value) == 0);
}

static uint32 rd(uint32 offset)
{
	return read_reg(offset, 4U);
}

static void wr(uint32 offset, uint32 value)
{
	write_reg(offset, 4U, value);
}

static void send(uint32 index, uint32 flags, uint32 mode)
{
	wr(0x0C, (index << 24) | (flags << 16) | mode);
}

static void setup(uint32 size, uint32 count)
{
	write_reg(0x2F, 1U, 1U);
	wr(0x34, 0xFFFFFFFFU);
	wr(0x38, 0xFFFFFFFFU);
	wr(0x04, (count << 16) | size);
	block_size = size;
	commands = 0U;
	completed = 0U;
	memory_reads = 0U;
	memory_writes = 0U;
	fail_command = 64U;
}

static void registers(void)
{
	AthrillDeviceTickResult result;
	uint64 value;

	TEST_CHECK(host->tick(dev, 123U, &result) == 0);
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	TEST_CHECK(result.next_event_interval == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(rd(0x40) == 0x45EE6432U && rd(0x44) == 0xA525U);
	TEST_CHECK(rd(0xFC) == 0x10020000U && rd(0x24) == 0x01F80000U);
	TEST_CHECK(read_reg(0xFF, 1U) == 0x10U);
	for (uint32 size = 1U; size <= 4U; size *= 2U) {
		for (uint32 offset = 0U; offset < 0x100U; offset += size) {
			write_reg(offset, size, 0U);
			(void)read_reg(offset, size);
		}
	}
	TEST_CHECK(host->mmio->read(dev, BASE - 1U, 1U, &value) == -1);
	TEST_CHECK(host->mmio->read(dev, BASE + 0x100U, 4U, &value) == -1);
	TEST_CHECK(host->mmio->read(dev, BASE + 3U, 2U, &value) == -1);
	TEST_CHECK(host->mmio->write(dev, BASE + 2U, 4U, 0U) == -1);
	TEST_CHECK(host->mmio->write(dev, BASE, 8U, 0U) == -1);
	TEST_CHECK(host->mmio->write(dev, BASE, 3U, 0U) == -1);
	wr(8, 0x12345678U);
	write_reg(9, 1U, 0xABU);
	write_reg(10, 2U, 0xCDEFU);
	TEST_CHECK(rd(8) == 0xCDEFAB78U && read_reg(9, 1U) == 0xABU);
	write_reg(4, 2U, 0x4200U);
	write_reg(6, 2U, 0x1234U);
	TEST_CHECK(rd(4) == 0x12344200U);
	wr(0x28, 0x12345678U);
	TEST_CHECK(read_reg(0x29, 1U) == 0x56U && read_reg(0x2A, 2U) == 0x1234U);
	wr(0x2C, 0x000E0105U);
	TEST_CHECK(rd(0x2C) == 0x000E0107U);
	write_reg(0x2C, 1U, 2U);
	TEST_CHECK(rd(0x2C) == 0x000E0100U);
	wr(0x3C, 0xABCDFFFFU);
	TEST_CHECK(rd(0x3C) == 0xABCD0000U);
	wr(0x5C, 0xFFFFFFFFU);
	TEST_CHECK(rd(0x5C) == 0U);
	for (uint32 offset = 0x60U; offset < 0xFCU; offset += 4U) {
		wr(offset, 0xFFFFFFFFU);
		TEST_CHECK(rd(offset) == 0U);
	}
	wr(0x40, 0U);
	wr(0xFC, 0U);
	TEST_CHECK(rd(0x40) == 0x45EE6432U && rd(0xFC) == 0x10020000U);
	send(0, 0, 0);
	TEST_CHECK(rd(0x30) == 0U);
	write_reg(0x36, 2U, 1U);
	send(0, 0, 0);
	TEST_CHECK(rd(0x30) == 0x18000U && !irq);
	send(8, R1, 0);
	TEST_CHECK(rd(0x30) == 0x18000U && !irq);
	write_reg(0x3A, 1U, 1U);
	TEST_CHECK(irq && rd(0xFC) == 0x10020001U);
	write_reg(0x31, 1U, 0x80U);
	TEST_CHECK(rd(0x30) == 0x18000U && irq);
	write_reg(0x32, 1U, 1U);
	TEST_CHECK(rd(0x30) == 0U && !irq);
	wr(0x34, 0x01020000U);
	wr(0x50, 0x00030002U);
	TEST_CHECK(rd(0x50) == 0U && rd(0x3C) == 0xABCD0002U);
	TEST_CHECK(rd(0x30) == 0x01028000U && !irq);
	wr(0x38, 0x01000000U);
	TEST_CHECK(irq);
	write_reg(0x32, 1U, 2U);
	TEST_CHECK(irq && rd(0x30) == 0x01008000U);
	write_reg(0x33, 1U, 1U);
	TEST_CHECK(!irq && rd(0x30) == 0U);
	write_reg(0x2F, 1U, 1U);
	TEST_CHECK(rd(0x2C) == 0U && rd(0x34) == 0U && rd(0x3C) == 0U);
}

static void responses(void)
{
	setup(512, 1);
	TEST_CHECK(rd(0x24) == 0x01FF0000U);
	wr(8, 0x12345678U);
	write_reg(0x0C, 2U, 0x32U);
	write_reg(0x0E, 1U, R1);
	TEST_CHECK(commands == 0U);
	write_reg(0x0F, 1U, 13U);
	TEST_CHECK(commands == 1U && last_command == 13U && last_arg == 0x12345678U);
	TEST_CHECK(rd(0x0C) == 0x0D1A0032U && rd(0x10) == 0x12345678U);
	TEST_CHECK(rd(0x30) == 1U && irq);
	write_reg(0x30, 1U, 1U);
	TEST_CHECK(!irq);
	write_reg(0x0E, 2U, 0x071BU);
	TEST_CHECK(commands == 2U && last_command == 7U && rd(0x30) == 3U);
	wr(0x30, 1U);
	TEST_CHECK(irq && rd(0x30) == 2U);
	wr(0x30, 2U);
	send(2, R2, 0);
	TEST_CHECK(commands == 3U && rd(0x30) == 1U);
	TEST_CHECK(rd(0x10) == 0x98765432U && rd(0x14) == 0xEFFEDCBAU);
	TEST_CHECK(rd(0x18) == 0x6789ABCDU && rd(0x1C) == 0x00012345U);
	wr(0x30, 1U);
	send(55, R1, 0);
	TEST_CHECK(rd(0x30) == 0x18000U);
	wr(0x30, 0xFFFFFFFFU);
	send(0, 0, 0);
	TEST_CHECK(rd(0x30) == 1U);
	wr(0x30, 1U);
	write_reg(0x34, 2U, 0U);
	send(7, R1B, 0);
	TEST_CHECK(rd(0x30) == 0U && !irq);
	write_reg(0x34, 2U, 1U);
	send(7, R1B, 0);
	TEST_CHECK(rd(0x30) == 1U && irq);
}

static void pio(void)
{
	setup(7, 1);
	wr(8, 3U);
	send(24, R1 | DATA, 0);
	TEST_CHECK(rd(0x24) == 0x01FF0506U && rd(0x30) == 0x11U);
	write_reg(0x20, 1U, 0x11U);
	write_reg(0x20, 2U, 0x3322U);
	TEST_CHECK(completed == 0U);
	wr(0x20, 0x77665544U);
	TEST_CHECK(rd(0x24) == 0x01FF0000U && completed == 1U);
	TEST_CHECK(rd(0x30) == 0x13U && disk[21] == 0x11U && disk[27] == 0x77U);
	wr(0x30, 0x13U);
	send(17, R1 | DATA, READ);
	TEST_CHECK(rd(0x24) == 0x01FF0A06U && rd(0x30) == 0x21U);
	TEST_CHECK(read_reg(0x20, 2U) == 0x2211U);
	TEST_CHECK(read_reg(0x20, 1U) == 0x33U);
	TEST_CHECK(rd(0x20) == 0x77665544U && completed == 2U);
	TEST_CHECK(rd(0x30) == 0x23U && rd(0x20) == 0U);

	setup(3, 2);
	send(25, R1 | DATA, MULTI | COUNT);
	wr(0x30, 0x11U);
	wr(0x20, 0xFFCCBBAAU);
	TEST_CHECK(completed == 1U && rd(0x30) == 0x10U && read_reg(6, 2U) == 1U);
	TEST_CHECK(disk[0] == 0xAAU && disk[2] == 0xCCU && disk[3] != 0xFFU);
	wr(0x30, 0x10U);
	wr(0x20, 0x00665544U);
	TEST_CHECK(completed == 2U && rd(0x30) == 2U && read_reg(6, 2U) == 0U);
	wr(0x30, 2U);
	write_reg(6, 2U, 2U);
	send(18, R1 | DATA, MULTI | COUNT | READ);
	wr(0x30, 0x21U);
	TEST_CHECK(rd(0x20) == 0xCCBBAAU && rd(0x30) == 0x20U);
	wr(0x30, 0x20U);
	TEST_CHECK(rd(0x20) == 0x665544U && rd(0x30) == 2U && completed == 4U);

	setup(512, 0);
	send(18, R1 | DATA, READ | COUNT | MULTI);
	TEST_CHECK(rd(0x30) == 3U && completed == 0U && rd(0x24) == 0x01FF0000U);
	wr(0x30, 3U);
	send(17, R1 | DATA, READ | COUNT | DMA);
	TEST_CHECK(rd(0x30) == 3U && memory_writes == 0U);
}

static void stopping(void)
{
	setup(4, 0);
	memcpy(disk, "\xAA\xBB\xCC\x44\x55\x66", 6U);
	send(18, R1 | DATA, READ | MULTI);
	TEST_CHECK(rd(0x20) == 0x44CCBBAAU);
	TEST_CHECK(read_reg(0x20, 2U) == 0x6655U);
	TEST_CHECK(completed == 1U && rd(0x30) == 0x21U);
	wr(0x30, 0x21U);
	send(12, R1B | ABORT, 0);
	TEST_CHECK(rd(0x10) == 0xAABBCCDDU && rd(0x30) == 3U);
	TEST_CHECK(rd(0x24) == 0x01FF0000U && rd(0x20) == 0U && completed == 1U);

	setup(4, 2);
	send(25, R1 | DATA, MULTI | COUNT);
	write_reg(0x20, 2U, 0x1234U);
	write_reg(0x2F, 1U, 2U);
	TEST_CHECK(rd(0x30) == 0x10U && rd(0x24) == 0x01FF0506U);
	write_reg(0x20, 2U, 0x5678U);
	TEST_CHECK(completed == 1U && disk[0] == 0x34U && disk[3] == 0x56U);
	write_reg(0x20, 1U, 0x99U);
	write_reg(0x2F, 1U, 4U);
	wr(0x20, 0U);
	TEST_CHECK(rd(0x30) == 0U && !irq && completed == 1U && disk[4] == 0x55U);
	TEST_CHECK(rd(0x24) == 0x01FF0000U && read_reg(0x2F, 1U) == 0U);
	send(18, R1 | DATA, READ | MULTI);
	write_reg(0x2F, 1U, 1U);
	TEST_CHECK(rd(0x30) == 0U && rd(0x20) == 0U && rd(0x24) == 0x01FF0000U);
}

static void automatic(void)
{
	setup(4, 2);
	wr(8, 7U);
	send(18, R1 | DATA, READ | MULTI | COUNT | AUTO12);
	(void)rd(0x20);
	TEST_CHECK(last_command == 18U);
	(void)rd(0x20);
	TEST_CHECK(last_command == 12U && last_arg == 0U && completed == 2U);
	TEST_CHECK(rd(0x10) == 7U && rd(0x1C) == 0xAABBCCDDU && rd(0x30) == 0x23U);
	setup(4, 2);
	wr(0, 0x12340002U);
	send(25, R1 | DATA, MULTI | COUNT | AUTO23);
	TEST_CHECK(first_command == 23U && first_arg == 0x12340002U && last_command == 25U);
	wr(0x20, 0x12345678U);
	wr(0x20, 0xFEDCBA98U);
	TEST_CHECK(last_command == 25U && completed == 2U && rd(0x30) == 0x13U);
	setup(4, 2);
	fail_command = 23U;
	send(18, R1 | DATA, READ | MULTI | COUNT | AUTO23);
	TEST_CHECK(commands == 1U && rd(0x3C) == 2U && rd(0x30) == 0x01008000U);
	setup(4, 1);
	fail_command = 12U;
	send(18, R1 | DATA, READ | MULTI | COUNT | AUTO12);
	(void)rd(0x20);
	TEST_CHECK(rd(0x3C) == 2U && rd(0x30) == 0x01008021U);
}

static void sdma(void)
{
	setup(512, 3);
	wr(4, 0x00031200U);		/* 8 KiB boundary */
	wr(0, BUS + 0x1F01U);
	send(18, R1 | DATA, DMA | READ | MULTI | COUNT);
	TEST_CHECK(rd(0x30) == 9U && rd(0) == BUS + 0x2000U && completed == 0U);
	TEST_CHECK(rd(0x24) == 0x01FF0206U && memory_writes == 1U);
	TEST_CHECK(memcmp(memory + 0x1F01, disk, 255U) == 0);
	wr(0x30, 9U);
	wr(0, 0x3000U);
	TEST_CHECK(rd(0x30) == 2U && completed == 3U && rd(0) == 0x3501U);
	TEST_CHECK(memcmp(memory + 0x3000, disk + 255, 1281U) == 0);
	TEST_CHECK(memory_writes == 4U && rd(0x24) == 0x01FF0000U);

	setup(512, 2);
	for (uint32 i = 0U; i < 1024U; i++) {
		memory[0x3EFFU + i] = (uint8)(i ^ 0x55U);
	}
	wr(0, 0x3EFFU);
	wr(8, 4U);
	send(25, R1 | DATA, DMA | MULTI | COUNT);
	TEST_CHECK(rd(0x30) == 9U && completed == 0U && rd(0) == 0x4000U);
	wr(0x30, 9U);
	wr(0, BUS + 0x4100U);
	TEST_CHECK(rd(0x30) == 2U && completed == 2U && memory_reads == 3U);
	TEST_CHECK(memcmp(disk + 2048, memory + 0x3EFF, 257U) == 0);
	TEST_CHECK(memcmp(disk + 2305, memory + 0x4100, 767U) == 0);

	setup(512, 2);
	wr(0, 0xE00U);
	send(25, R1 | DATA, DMA | MULTI | COUNT);
	TEST_CHECK(rd(0x30) == 9U && completed == 1U && rd(0) == 0x1000U);
	write_reg(0x2F, 1U, 4U);
	wr(0, 0x1000U);
	TEST_CHECK(rd(0x30) == 1U && completed == 1U && memory_reads == 1U);

	setup(512, 0);
	wr(0, 0x5000U);
	send(18, R1 | DATA, DMA | MULTI | READ);
	TEST_CHECK(rd(0x30) == 9U && completed == 8U && rd(0) == 0x6000U);
	wr(0x30, 9U);
	send(12, R1B | ABORT, 0);
	wr(0, 0x6000U);
	TEST_CHECK(rd(0x30) == 3U && completed == 8U && rd(0x24) == 0x01FF0000U);

	setup(512, 1);
	wr(0, 0x40000000U);
	send(17, R1 | DATA, DMA | READ);
	TEST_CHECK(rd(0x30) == 0x02008001U && memory_writes == 0U);
	setup(512, 1);
	wr(0, 0x80000U);
	send(24, R1 | DATA, DMA);
	TEST_CHECK(rd(0x30) == 0x02008001U && memory_reads == 1U && completed == 0U);
}

static void entry(uint32 offset, uint32 attr, uint32 length, uint32 address)
{
	memory[offset] = (uint8)attr;
	memory[offset + 1U] = (uint8)(attr >> 8);
	memory[offset + 2U] = (uint8)length;
	memory[offset + 3U] = (uint8)(length >> 8);
	for (uint32 i = 0U; i < 4U; i++) {
		memory[offset + 4U + i] = (uint8)(address >> (8U * i));
	}
}

static void adma_setup(uint32 size, uint32 count, uint32 table)
{
	setup(size, count);
	write_reg(0x28, 1U, 0x10U);
	wr(0x58, table);
}

static void adma(void)
{
	entry(0x100, 0x01, 0, 0x40000000U);
	entry(0x108, 0x11, 0, 0x80000000U);
	entry(0x110, 0x21, 3, BUS + 0x1001U);
	entry(0x118, 0x31, 0, 0x200U);
	entry(0x200, 0x25, 514, 0x2003U);
	entry(0x208, 0x23, 507, BUS + 0x3005U);
	adma_setup(512, 2, BUS + 0x100U);
	send(18, R1 | DATA, DMA | READ | MULTI | COUNT);
	TEST_CHECK(rd(0x30) == 0x0BU && completed == 2U && rd(0x54) == 0U);
	TEST_CHECK(memory_reads == 6U && memory_writes == 4U);
	TEST_CHECK(memcmp(memory + 0x1001, disk, 3U) == 0);
	TEST_CHECK(memcmp(memory + 0x2003, disk + 3, 514U) == 0);
	TEST_CHECK(memcmp(memory + 0x3005, disk + 517, 507U) == 0);
	adma_setup(512, 2, 0x100U);
	entry(0x118, 0x31, 0, BUS + 0x200U);
	wr(8, 2U);
	send(25, R1 | DATA, DMA | MULTI | COUNT);
	TEST_CHECK(rd(0x30) == 0x0BU && completed == 2U && memory_reads == 10U);
	TEST_CHECK(memcmp(disk + 1024, disk, 1024U) == 0);
}

static void bad_table(uint32 address, uint32 state)
{
	adma_setup(512, 1, address);
	send(17, R1 | DATA, DMA | READ);
	TEST_CHECK(rd(0x30) == 0x02008001U && rd(0x54) == state);
	TEST_CHECK(rd(0x24) == 0x01FF0000U && irq);
}

static void adma_errors(void)
{
	bad_table(0x80000000U, 1U);
	TEST_CHECK(memory_reads == 0U);
	bad_table(0x40000U, 1U);
	entry(0x100, 0x22, 512, 0x800U);
	bad_table(0x100U, 1U);
	entry(0x100, 0x23, 512, 0x40000000U);
	bad_table(0x100U, 3U);
	entry(0x100, 0x23, 512, 0x40000U);
	bad_table(0x100U, 3U);
	entry(0x100, 0x23, 511, 0x800U);
	bad_table(0x100U, 4U);
	entry(0x100, 0x23, 513, 0x800U);
	bad_table(0x100U, 7U);
	entry(0x100, 0x21, 512, 0x800U);
	entry(0x108, 0x23, 1, 0xA00U);
	bad_table(0x100U, 7U);
	TEST_CHECK(completed == 1U && memory_writes == 1U);
	entry(0x100, 0x31, 0, 0x100U);
	bad_table(0x100U, 1U);
	TEST_CHECK(memory_reads == 65536U && completed == 0U);
}

static void large_transfer(void)
{
	entry(0x100, 0x21, 0, 0x10000U);
	entry(0x108, 0x23, 2048, BUS + 0x20000U);
	adma_setup(2048, 33, 0x100U);
	send(18, R1 | DATA, DMA | READ | MULTI | COUNT);
	TEST_CHECK(rd(0x30) == 3U && completed == 33U && memory_writes == 33U);
	TEST_CHECK(memcmp(memory + 0x10000, disk, 67584U) == 0);
	adma_setup(2048, 33, 0x100U);
	wr(8, 33U);
	send(25, R1 | DATA, DMA | MULTI | COUNT);
	TEST_CHECK(rd(0x30) == 3U && completed == 33U && memory_reads == 35U);
	TEST_CHECK(memcmp(disk + 67584, disk, 67584U) == 0);
}

static void bcm2712_registers(void)
{
	uint64 value;

	TEST_CHECK(rd(0x40) == 0x05EAC832U && rd(0x44) == 0x80002570U);
	TEST_CHECK(rd(0xFC) == 0x10020000U);
	for (uint32 size = 1U; size <= 4U; size *= 2U) {
		for (uint32 offset = 0x100U; offset < 0x260U; offset += size) {
			write_reg(offset, size, UINT32_MAX);
			TEST_CHECK(read_reg(offset, size) == 0U);
		}
	}
	TEST_CHECK(host->mmio->read(dev, BASE + 0x260U, 1U, &value) == -1);
	TEST_CHECK(host->mmio->write(dev, BASE + 0x260U, 4U, 0U) == -1);
	TEST_CHECK(host->mmio->read(dev, BASE + 0x101U, 2U, &value) == -1);
	TEST_CHECK(host->mmio->write(dev, BASE + 0x25EU, 4U, 0U) == -1);
	TEST_CHECK(host->mmio->read(dev, CONFIG - 4U, 4U, &value) == -1);
	TEST_CHECK(host->mmio->write(dev, CONFIG + 0x200U, 4U, 0U) == -1);
	TEST_CHECK(host->mmio->read(dev, CONFIG + 1U, 4U, &value) == -1);
	TEST_CHECK(host->mmio->write(dev, CONFIG + 2U, 4U, 0U) == -1);
	for (uint32 size = 1U; size <= 8U; size *= 2U) {
		if (size != 4U) {
			TEST_CHECK(host->mmio->read(dev, CONFIG, size, &value) == -1);
			TEST_CHECK(host->mmio->write(dev, CONFIG, size, 0U) == -1);
		}
	}
	for (uint32 offset = 0U; offset < 0x200U; offset += 4U) {
		TEST_CHECK(host->mmio->read(dev, CONFIG + offset, 4U, &value) == 0 && value == 0U);
		TEST_CHECK(host->mmio->write(dev, CONFIG + offset, 4U, 0xC0000001U | offset) == 0);
	}
	wr(0x2C, 1U << 24);
	for (uint32 offset = 0U; offset < 0x200U; offset += 4U) {
		TEST_CHECK(host->mmio->read(dev, CONFIG + offset, 4U, &value) == 0);
		TEST_CHECK(value == (0xC0000001U | offset));
	}
	TEST_CHECK(rd(0x24) == 0x01FF0000U);
	TEST_CHECK(host->reset(dev) == 0);
	for (uint32 offset = 0U; offset < 0x200U; offset += 4U) {
		TEST_CHECK(host->mmio->read(dev, CONFIG + offset, 4U, &value) == 0 && value == 0U);
	}
}

static void bcm2712_dma(void)
{
	setup(512U, 1U);
	wr(0, HIGH_RAM + 0x100U);
	send(17, R1 | DATA, DMA | READ);
	TEST_CHECK(rd(0x30) == 3U && completed == 1U && memory_writes == 1U);
	TEST_CHECK(last_write == HIGH_RAM + 0x100U && memcmp(memory + 0x100U, disk, 512U) == 0);
	setup(512U, 1U);
	wr(0, BUS);
	send(17, R1 | DATA, DMA | READ);
	TEST_CHECK(last_write == BUS && memory_writes == 1U && completed == 0U);
	TEST_CHECK(rd(0x30) == 0x02008001U && rd(0x54) == 3U);
}

static void real_card(const AthrillDeviceTargetOps *target, const AthrillDeviceResourceOps *resources)
{
	const AthrillDeviceModelOps *card = &athrill_device_sdcard_model;
	AthrillDeviceCreateArgs create = {.target_ops = target};
	AthrillDeviceConnectArgs connect = {.resources = resources};
	void *instance;
	int fd = mkstemp(image);

	TEST_CHECK(fd >= 0 && close(fd) == 0);
	FILE *f = fopen(image, "wb");
	TEST_CHECK(f != NULL);
	for (uint32 i = 0U; i < 1024U; i++) {
		TEST_CHECK(fwrite(disk, 512U, 1U, f) == 1U);
	}
	TEST_CHECK(fclose(f) == 0);
	TEST_CHECK(card->create(&create, &instance) == 0);
	TEST_CHECK(card->connect(instance, &connect) == 0);
	TEST_CHECK(card->reset(instance) == 0);
	TEST_CHECK(host->reset(dev) == 0);
	setup(512, 2);
	send(0, 0, 0);
	send(2, R2, 0);
	/* CID: MID 0, OID "AT", PNM "ATHRL", PRV 1.0, PSN 1, November 2026. */
	TEST_CHECK(rd(0x10) == 0x000101ABU && rd(0x14) == 0x4C100000U);
	TEST_CHECK(rd(0x18) == 0x41544852U && rd(0x1C) == 0x00004154U);
	send(3, R1, 0);
	TEST_CHECK(rd(0x10) == 0x12340500U);
	wr(8, 0x12340000U);
	send(9, R2, 0);
	/* CSD 2.0: 512 KiB (C_SIZE 0), 512-byte blocks, CCC 0x595, 25 MHz. */
	TEST_CHECK(rd(0x10) == 0x800A4000U && rd(0x14) == 0x0000007FU);
	TEST_CHECK(rd(0x18) == 0x32595900U && rd(0x1C) == 0x00400E00U);
	send(7, R1B, 0);
	TEST_CHECK(rd(0x30) == 3U);
	setup(512, 2);
	send(13, R1, 0);
	TEST_CHECK(rd(0x10) == 0x900U);	/* still selected after a controller reset */
	wr(8, 12U);
	send(25, R1 | DATA, MULTI | COUNT | AUTO12);
	for (uint32 i = 0U; i < 256U; i++) {
		wr(0x20, 0xABCD0000U + i);
	}
	TEST_CHECK(rd(0x30) == 0x13U && rd(0x1C) == 0xD00U);
	wr(0x30, 0x13U);
	write_reg(6, 2U, 2U);
	send(18, R1 | DATA, READ | MULTI | COUNT | AUTO12);
	for (uint32 i = 0U; i < 256U; i++) {
		TEST_CHECK(rd(0x20) == 0xABCD0000U + i);
	}
	TEST_CHECK(rd(0x30) == 0x23U && rd(0x1C) == 0xB00U);
	host->destroy(dev);
	card->destroy(instance);
	TEST_CHECK(unlink(image) == 0);
}

static uint32 cmd52(uint32 address, uint32 value)
{
	wr(8U, (address << 9) | value);
	send(52U, R1, 0U);
	return rd(0x10U);
}

static void card_interrupt(void)
{
	TEST_CHECK(cmd52(4U, 0x80000007U) == 7U);
	sdio_card_pending(&sdio, 6U);
	TEST_CHECK(!irq && rd(0x30U) == 0U);
	wr(0x34U, 0x100U);
	TEST_CHECK(!irq && rd(0x30U) == 0x100U);
	wr(0x38U, 0x100U);
	TEST_CHECK(irq);
	wr(0x30U, 0x100U);
	write_reg(0x2FU, 1U, 6U);
	TEST_CHECK(irq && rd(0x30U) == 0x100U);
	wr(0x34U, 0U);
	TEST_CHECK(!irq && rd(0x30U) == 0U);
	wr(0x34U, 0x100U);
	TEST_CHECK(irq);
	write_reg(0x2FU, 1U, 1U);
	TEST_CHECK(!irq && rd(0x30U) == 0U);
	wr(0x34U, 0x100U);
	wr(0x38U, 0x100U);
	TEST_CHECK(irq);
	sdio_card_pending(&sdio, 0U);
	TEST_CHECK(!irq && rd(0x30U) == 0U);
}

/* Function 1, incrementing from 0x100. Its block size is eight bytes. */
static void cmd53(uint32 count, uint32 mode)
{
	uint32 arg = 0x14020000U | (count ? 0x08000000U | count : 8U);
	wr(8U, arg | (mode & READ ? 0U : 0x80000000U));
	send(53U, R1 | DATA, mode);
	TEST_CHECK(rd(0x10U) == 0U);
}

static void sdio_port(uint32 count, uint32 mode)
{
	uint32 blocks = count ? count : 1U;
	setup(8U, count);
	cmd53(count, mode);
	for (uint32 i = 0U; i < blocks; i++) {
		uint32 ready = mode & READ ? 0x20U : 0x10U;
		TEST_CHECK(rd(0x30U) == ready + (i == 0U));
		TEST_CHECK(rd(4U) >> 16 == (count ? blocks - i : 0U));
		TEST_CHECK(sdio.transfer.size == (mode & READ ? 0U : blocks * 8U));
		wr(0x30U, 0xFFFFFFFFU);
		for (uint32 j = 0U; j < 2U; j++) {
			uint32 word = 0xABCDEF00U + 2U * i + j;
			if (mode & READ) {
				TEST_CHECK(rd(0x20U) == word);
			} else {
				wr(0x20U, word);
			}
		}
	}
	TEST_CHECK(rd(0x30U) == 2U && rd(4U) == 8U && sdio.transfer.size == 0U);
}

static void sdio_dma(uint32 count, std_bool table)
{
	uint32 length = count ? 24U : 8U;
	uint32 mode = DMA | (count ? MULTI | COUNT : 0U);
	uint32 first = 0xFFDU;
	uint32 second = 0x2000U;

	for (uint32 i = 0U; i < length; i++) {
		memory[i < 3U ? first + i : second + i - 3U] = (uint8)(i + 1U);
	}
	for (uint32 direction = 0U; direction <= READ; direction += READ) {
		setup(8U, count);
		if (table) {
			entry(0U, 0x21U, 3U, first);
			entry(8U, 0x23U, length - 3U, second);
			wr(0x28U, 0x10U);
			wr(0x58U, 0U);
		} else {
			wr(0U, first);
		}
		cmd53(count, mode | direction);
		if (!table) {
			TEST_CHECK(rd(0x30U) == 9U && rd(0U) == 0x1000U);
			TEST_CHECK(sdio.transfer.size == (direction ? 0U : length));
			wr(0x30U, 9U);
			wr(0U, second);
		}
		TEST_CHECK(rd(0x30U) == (table ? 3U : 2U) && rd(4U) == 8U && sdio.transfer.size == 0U);
		for (uint32 i = 0U; i < length; i++) {
			uint8 *byte = &memory[i < 3U ? first + i : second + i - 3U];
			TEST_CHECK(*byte == i + 1U);
			*byte = 0U;
		}
	}
}

static void sdio_errors(void)
{
	setup(8U, 3U);
	cmd53(3U, MULTI | READ);
	TEST_CHECK(rd(0x30U) == 0x108001U);
	setup(4U, 3U);
	cmd53(3U, MULTI | COUNT | READ);
	TEST_CHECK(rd(0x30U) == 0x108001U);
	setup(4U, 3U);
	cmd53(3U, MULTI | COUNT);
	wr(0x20U, 1U);
	wr(0x20U, 2U);
	wr(0x20U, 3U);
	TEST_CHECK(rd(0x30U) == 0x108011U && !(rd(0x24U) & 2U));
	setup(8U, 3U);
	cmd53(3U, MULTI | COUNT);
	wr(0x20U, 0xFFFFFFFFU);
	write_reg(0x2FU, 1U, 4U);
	TEST_CHECK(!(rd(0x24U) & 2U) && rd(0x30U) == 1U);
	sdio_port(3U, MULTI | COUNT | READ);
	setup(8U, 3U);
	cmd53(3U, MULTI | COUNT | READ);
	(void)rd(0x20U);
	TEST_CHECK(host->reset(dev) == 0 && !(rd(0x24U) & 2U));
}

static void sdio_card_test(void)
{
	card_ops = &sdio_card_ops;
	card_instance = &sdio;
	sdio_card_reset(&sdio);
	TEST_CHECK(host->reset(dev) == 0);
	wr(8U, 0x10000U);
	send(7U, R1B, 0U);
	card_interrupt();
	TEST_CHECK(cmd52(2U, 0x80000006U) == 6U);
	TEST_CHECK(cmd52(0x110U, 0x80000008U) == 8U);
	TEST_CHECK(cmd52(0x110U, 0U) == 8U);
	sdio_port(0U, 0U);
	sdio_port(0U, READ);
	sdio_port(3U, MULTI | COUNT);
	sdio_port(3U, MULTI | COUNT | READ);
	sdio_errors();
	sdio_dma(0U, FALSE);
	sdio_dma(3U, FALSE);
	sdio_dma(0U, TRUE);
	sdio_dma(3U, TRUE);
}

int main(void)
{
	AthrillDeviceNodeOps node_ops = {.struct_size = sizeof(node_ops), .get_reg = get_reg};
	AthrillDeviceNode node = {.ops = &node_ops};
	AthrillDeviceTargetOps target = {
		.irq_set = irq_set, .memory_read = memory_read, .memory_write = memory_write,
		.host_value = host_value
	};
	AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt,
		.get_sd_card = get_card, .sd_card_provide = provide_card
	};
	AthrillDeviceCreateArgs create = {.node = &node, .target_ops = &target};
	AthrillDeviceConnectArgs connect = {.resources = &resources};

	TEST_CHECK(host->create(&create, &dev) == 0);
	TEST_CHECK(host->connect(dev, &connect) == 0);
	TEST_CHECK(host->reset(dev) == 0);
	registers();
	card_ops = &fake;
	TEST_CHECK(host->reset(dev) == 0);
	for (uint32 i = 0U; i < sizeof(disk); i++) {
		disk[i] = (uint8)(i ^ (i >> 8) ^ (i >> 16));
	}
	responses();
	pio();
	stopping();
	automatic();
	sdma();
	adma();
	adma_errors();
	large_transfer();
	sdio_card_test();
	real_card(&target, &resources);
	card_ops = &fake;
	card_instance = NULL;
	irq = FALSE;
	host = &athrill_device_bcm2712_sdhci_model;
	node.matched_compatible = "brcm,bcm2712-sdhci";
	TEST_CHECK(strcmp(host->state->type, node.matched_compatible) == 0 && host->state->version == 1U);
	TEST_CHECK(host->create(&create, &dev) == 0);
	TEST_CHECK(host->connect(dev, &connect) == 0);
	TEST_CHECK(host->reset(dev) == 0);
	bcm2712_registers();
	bcm2712_dma();
	card_ops = &sdio_card_ops;
	card_instance = &sdio;
	TEST_CHECK(host->reset(dev) == 0);
	sdio_port(3U, MULTI | COUNT);
	sdio_port(3U, MULTI | COUNT | READ);
	host->destroy(dev);
	return 0;
}
