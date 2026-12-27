/*
 * The Raspberry Pi's SD card controller (src/models/bcm2835_sdhost.c) and its
 * DMA controller (bcm2835_dma.c), with the card (sdcard.c) on an image file.
 * Expected values are worked out from Broadcom's "BCM2711 ARM Peripherals"
 * chapter 4, the SD specification and the models' descriptions.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define SD 0x3F202000ULL
#define CMD 0x00U
#define ARG 0x04U
#define RSP(n) (0x10U + (4U * (n)))
#define HSTS 0x20U
#define EDM 0x34U
#define HCFG 0x38U
#define HBCT 0x3CU
#define DATA 0x40U
#define HBLC 0x50U
#define NEW 0x8000U
#define FAIL 0x4000U
#define BUSYWAIT 0x800U
#define NO_RESPONSE 0x400U
#define LONG 0x200U
#define WRITE 0x80U
#define READ 0x40U
#define BUSY_EN 0x400U
#define BLOCK_EN 0x100U
#define DATA_EN 0x10U
#define LEVEL(edm) (((edm) >> 4) & 31U)

#define DMA 0x3F007000ULL
#define CH(n) (0x100U * (n))
#define ACTIVE 1U
#define END 2U
#define INT 4U
#define ERROR 0x100U
#define TI_READ ((13U << 16) | (1U << 10) | (1U << 4) | 1U)	/* from the card, asked by it, to the memory, interrupt */
#define TI_WRITE ((13U << 16) | (1U << 8) | (1U << 6) | 1U)
#define SD_BUS (0x7E202000U + DATA)

#define BLOCKS 1024U				/* 512 KB, the smallest card */

static const AthrillDeviceModelOps *sd = &athrill_device_bcm2835_sdhost_model;
static const AthrillDeviceModelOps *dma = &athrill_device_bcm2835_dma_model;
static const AthrillDeviceModelOps *card = &athrill_device_sdcard_model;
static void *sd_dev, *dma_dev, *card_dev;
static uint8 memory[0x10000];
static uint32 irqs;				/* bit 24: the card's, 16 on: the DMA's */
static const void *card_ops;
static void *card_instance;
static const AthrillDeviceDmaProviderOps *dma_lines;
static std_bool with_dma;
static char image[] = TEST_TMP_DIR "/athrill-sdhost-XXXXXX";
static std_bool has_image = TRUE;
static uint32 classes;				/* the command classes in the card's CSD */

static uint32 rd(uint64 address)
{
	uint64 value = 0xDEADU;
	const AthrillDeviceModelOps *m = (address >= SD) ? sd : dma;
	TEST_CHECK(m->mmio->read((address >= SD) ? sd_dev : dma_dev, address, 4U, &value) == 0);
	return (uint32)value;
}
static void wr(uint64 address, uint32 value)
{
	const AthrillDeviceModelOps *m = (address >= SD) ? sd : dma;
	TEST_CHECK(m->mmio->write((address >= SD) ? sd_dev : dma_dev, address, 4U, value) == 0);
}
static sint32 memory_read(void *t, uint64 address, void *data, uint32 size)
{
	(void)t;
	if (address >= DMA) {
		uint32 value;
		TEST_CHECK(size == 4U);
		value = rd(address);
		memcpy(data, &value, 4U);
		return 0;
	}
	if ((address + size) > sizeof(memory)) {
		return -1;
	}
	memcpy(data, &memory[address], size);
	return 0;
}
static sint32 memory_write(void *t, uint64 address, const void *data, uint32 size)
{
	(void)t;
	if (address >= DMA) {
		uint32 value;
		TEST_CHECK(size == 4U);
		memcpy(&value, data, 4U);
		wr(address, value);
		return 0;
	}
	if ((address + size) > sizeof(memory)) {
		return -1;
	}
	memcpy(&memory[address], data, size);
	return 0;
}
static sint32 irq_set(void *t, AthrillDeviceIrqLine line, std_bool asserted)
{
	uint32 bit = 1U << line.value;
	(void)t;
	TEST_CHECK(((irqs & bit) != 0U) != (asserted != FALSE));
	irqs ^= bit;
	return 0;
}
static sint32 host_value(void *t, const char *key, const char **value)
{
	(void)t;
	*value = image;
	return (has_image && (strcmp(key, "DEVICE_CONFIG_SDCARD_IMAGE") == 0)) ? 0 : -1;
}
/* the context is the model's node: 0 the SD controller, 1 the DMA controller */
static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)index;
	*address = (c == NULL) ? SD : DMA;
	*size = (c == NULL) ? 0x100U : 0x1000U;
	return 0;
}
static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	(void)c; (void)index;
	*value = 13U;
	return (with_dma && (strcmp(name, "dmas") == 0)) ? 0 : -1;
}
static sint32 get_interrupt(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)name;
	if (c == NULL) {
		line->value = 24U;
		return 0;
	}
	line->value = 16U + ((index < 2U) ? index : 2U);	/* all from the channel 2 on share a line */
	return (index < 5U) ? 0 : -1;
}
static sint32 sd_card_provide(void *c, const void *ops, void *instance)
{
	(void)c;
	card_ops = ops;
	card_instance = instance;
	return 0;
}
static sint32 get_sd_card(void *c, const void **ops, void **instance)
{
	(void)c;
	*ops = card_ops;
	*instance = card_instance;
	return 0;
}
static sint32 dma_provide(void *c, const AthrillDeviceDmaProviderOps *ops, void *instance)
{
	(void)c;
	TEST_CHECK(instance == dma_dev);
	dma_lines = ops;
	return 0;
}
static sint32 dma_request(void *c, const char *name, std_bool asserted)
{
	AthrillDeviceDmaRequestLine line;
	(void)c;
	TEST_CHECK(strcmp(name, "rx-tx") == 0);
	memset(&line, 0, sizeof(line));
	line.cell_count = 1U;
	line.cells[0] = 0x2000000DU;		/* the driver's flags are above the number */
	return dma_lines->request(dma_dev, &line, asserted);
}

static uint32 command(uint32 cmd, uint32 arg)
{
	uint32 result;
	wr(SD + ARG, arg);
	wr(SD + CMD, NEW | cmd);
	result = rd(SD + CMD);
	TEST_CHECK((result & NEW) == 0U);
	return result & FAIL;
}
static void app(uint32 cmd, uint32 arg)
{
	TEST_CHECK(command(55U, 0x12340000U) == 0U && command(cmd, arg) == 0U);
}
static void expect(uint32 block, uint32 word, uint32 value)
{
	TEST_CHECK(value == ((block << 16) | word));	/* what the image has */
}

static void start_card(void)
{
	wr(SD + HSTS, 0x7F8U);
	TEST_CHECK(command(NO_RESPONSE | 0U, 0U) == 0U);
	TEST_CHECK(command(8U, 0x1AAU) == 0U && rd(SD + RSP(0)) == 0x1AAU);
	TEST_CHECK(command(5U, 0U) != 0U && (rd(SD + HSTS) & 0x40U) != 0U);	/* not an SDIO card: time out */
	wr(SD + HSTS, 0x40U);
	TEST_CHECK((rd(SD + HSTS) & 0x40U) == 0U);
	app(41U, 0x40300000U);
	TEST_CHECK((rd(SD + RSP(0)) >> 30) == 3U);	/* ready, by blocks */
	TEST_CHECK(command(LONG | 2U, 0U) == 0U && (rd(SD + RSP(3)) & 0xFFFFFFU) == 0x415441U);	/* "ATA" */
	TEST_CHECK(command(3U, 0U) == 0U && (rd(SD + RSP(0)) >> 16) == 0x1234U);
	TEST_CHECK(command(LONG | 9U, 0x12340000U) == 0U && (rd(SD + RSP(3)) >> 30) == 1U);
	classes = rd(SD + RSP(2)) >> 20;
	wr(SD + HCFG, BUSY_EN);
	TEST_CHECK(command(BUSYWAIT | 7U, 0x12340000U) == 0U);
	TEST_CHECK((irqs & (1U << 24)) != 0U && (rd(SD + HSTS) & 0x400U) != 0U);
	wr(SD + HSTS, 0x400U);
	TEST_CHECK(irqs == 0U);
}

/* The card has the commands of the classes that it tells of: erase is class 5 (CMD32, CMD33, CMD38) */
static void test_command_classes(void)
{
	static const uint32 erase[] = { 32U, 33U, 38U };
	std_bool tells = (classes & (1U << 5)) != 0U;
	uint32 i;

	TEST_CHECK((classes | (1U << 5)) == 0x5B5U);	/* the others are an SDHC card's */
	for (i = 0U; i < 3U; i++) {
		std_bool answers = command(erase[i], 0U) == 0U;

		TEST_CHECK(answers == tells);
		wr(SD + HSTS, 0x7F8U);
	}
}

/* CMD6 asks and chooses: 64 bytes, of which 13 has the speeds and 16 the chosen one */
static uint32 switch_function(uint32 arg)
{
	uint8 status[64];
	uint32 i;

	wr(SD + HBCT, 64U);
	wr(SD + HBLC, 1U);
	TEST_CHECK(command(READ | 6U, arg) == 0U);
	for (i = 0U; i < 16U; i++) {
		uint32 word = rd(SD + DATA);
		memcpy(&status[4U * i], &word, 4U);
	}
	TEST_CHECK(status[13] == 3U && status[11] == 1U && status[3] == 1U && status[17] == 0U);
	return status[16];
}

static void test_registers(void)
{
	uint64 value;
	uint32 word;

	wr(SD + HBCT, 8U);
	wr(SD + HBLC, 1U);
	TEST_CHECK(command(55U, 0x12340000U) == 0U && command(READ | 51U, 0U) == 0U);
	TEST_CHECK(LEVEL(rd(SD + EDM)) == 2U && (rd(SD + EDM) & 15U) == 2U);
	word = rd(SD + DATA);
	TEST_CHECK((word & 0xFFU) == 2U);	/* the first byte of the SCR: version 2 */
	(void)rd(SD + DATA);
	TEST_CHECK((rd(SD + EDM) & 0x1FFU) == 1U && rd(SD + HBLC) == 0U && (rd(SD + HSTS) & 1U) == 0U);
	TEST_CHECK(switch_function(0x00FFFFFFU) == 0U && switch_function(0x00FFFFF1U) == 1U && switch_function(0x00FFFFFFU) == 0U);
	TEST_CHECK(switch_function(0x80FFFFF1U) == 1U && switch_function(0x00FFFFFFU) == 1U);
	TEST_CHECK(switch_function(0x80FFFF12U) == 0xFFU && switch_function(0x00FFFFFFU) == 1U);	/* neither is there */
	TEST_CHECK(sd->mmio->read(sd_dev, SD + DATA, 1U, &value) != 0);
	TEST_CHECK(sd->mmio->read(sd_dev, SD + 0x54U, 4U, &value) != 0);
	TEST_CHECK(sd->mmio->write(sd_dev, SD + 2U, 4U, 0U) != 0);
}

/* By the CPU, as a driver does it: each interrupt is a block. */
static void test_without_dma(void)
{
	uint32 i;

	wr(SD + HCFG, DATA_EN | BUSY_EN);
	wr(SD + HBCT, 512U);
	wr(SD + HBLC, 2U);
	TEST_CHECK(command(READ | 18U, 7U) == 0U && irqs == (1U << 24));
	for (i = 0U; i < 256U; i++) {
		TEST_CHECK(irqs == (1U << 24) && LEVEL(rd(SD + EDM)) == ((i <= 240U) ? 16U : (256U - i)));
		expect(7U + (i / 128U), i % 128U, rd(SD + DATA));
		TEST_CHECK(rd(SD + HBLC) == ((i < 127U) ? 2U : ((i < 255U) ? 1U : 0U)));
	}
	TEST_CHECK(irqs == 0U && (rd(SD + HSTS) & 0x3F9U) == 0U);
	TEST_CHECK(command(BUSYWAIT | 12U, 0U) == 0U);
	wr(SD + HSTS, 0x400U);

	/* a write, with the interrupt after each block from the first on */
	wr(SD + HBLC, 2U);
	TEST_CHECK(command(WRITE | 25U, 20U) == 0U && irqs == (1U << 24));
	wr(SD + HCFG, BLOCK_EN | BUSY_EN);
	TEST_CHECK(irqs == 0U && (rd(SD + EDM) & 15U) == 3U);
	for (i = 0U; i < 256U; i++) {
		wr(SD + DATA, 0xA5000000U + i);
		TEST_CHECK(irqs == (((i % 128U) == 127U) ? (1U << 24) : 0U));
		wr(SD + HSTS, 0x200U);
	}
	TEST_CHECK(command(12U, 0U) == 0U);
	wr(SD + HCFG, 0U);
	wr(SD + HBLC, 1U);
	TEST_CHECK(command(READ | 17U, 21U) == 0U && irqs == 0U);
	for (i = 0U; i < 128U; i++) {
		TEST_CHECK(rd(SD + DATA) == 0xA5000000U + 128U + i);
	}
	/* a command ends a transfer that is not complete, and so does the force to the data mode */
	wr(SD + HBLC, 1U);
	TEST_CHECK(command(READ | 17U, 1U) == 0U && (rd(SD + HSTS) & 1U) == 1U && command(13U, 0x12340000U) == 0U);
	TEST_CHECK((rd(SD + HSTS) & 1U) == 0U);
	wr(SD + HBLC, 1U);
	TEST_CHECK(command(READ | 17U, 1U) == 0U);
	wr(SD + EDM, (1U << 19) | 0x2200U);
	TEST_CHECK(rd(SD + EDM) == 0x2201U);
}

static void block(uint32 at, uint32 ti, uint32 source, uint32 destination, uint32 length, uint32 next)
{
	const uint32 b[8] = { ti, source, destination, length, 0U, next, 0U, 0U };
	memcpy(&memory[at], b, sizeof(b));
}

static void test_with_dma(void)
{
	uint32 word, i;

	/* two blocks from the card into two places, all but the last three words */
	block(0x100U, TI_READ & ~1U, SD_BUS, 0xC0001000U, 512U, 0xC0000120U);
	block(0x120U, TI_READ, SD_BUS, 0xC0002000U, 500U, 0U);
	wr(DMA + CH(0U) + 4U, 0xC0000100U);
	wr(DMA + CH(0U), ACTIVE);
	TEST_CHECK((rd(DMA + CH(0U)) & 0x1FU) == ACTIVE && irqs == 0U);	/* nobody asks */
	wr(SD + HBCT, 512U);
	wr(SD + HBLC, 2U);
	TEST_CHECK(command(READ | 18U, 3U) == 0U);
	TEST_CHECK(irqs == (1U << 16) && (rd(DMA + CH(0U)) & 0x107U) == (END | INT) && rd(DMA + CH(0U) + 4U) == 0U);
	TEST_CHECK(rd(DMA + 0xFE0U) == 1U);
	for (i = 0U; i < 253U; i++) {
		memcpy(&word, &memory[((i < 128U) ? 0x1000U : 0x2000U) + (4U * (i % 128U))], 4U);
		expect(3U + (i / 128U), i % 128U, word);
	}
	TEST_CHECK(LEVEL(rd(SD + EDM)) == 3U);
	for (i = 125U; i < 128U; i++) {
		expect(4U, i, rd(SD + DATA));
	}
	wr(DMA + CH(0U), INT | END | ACTIVE);	/* without a block it does not become active */
	TEST_CHECK(irqs == 0U && (rd(DMA + CH(0U)) & 7U) == 0U);
	TEST_CHECK(command(12U, 0U) == 0U);

	/* a write: the channel starts after the card has asked */
	for (i = 0U; i < 512U; i++) {
		memory[0x3000U + i] = (uint8)(i * 3U);
	}
	block(0x100U, TI_WRITE, 0xC0003000U, SD_BUS, 512U, 0U);
	wr(SD + HBLC, 1U);
	TEST_CHECK(command(WRITE | 24U, 30U) == 0U);
	wr(DMA + CH(1U) + 4U, 0xC0000100U);
	wr(DMA + CH(1U), ACTIVE);
	TEST_CHECK(irqs == (1U << 17) && (rd(SD + HSTS) & 1U) == 0U);
	wr(DMA + CH(1U), INT);
	block(0x100U, TI_READ, SD_BUS, 0x4000U, 512U, 0U);
	wr(DMA + CH(1U) + 4U, 0x100U);
	wr(DMA + CH(1U), ACTIVE);
	wr(SD + HBLC, 1U);
	TEST_CHECK(command(READ | 17U, 30U) == 0U && memcmp(&memory[0x3000], &memory[0x4000], 512U) == 0);
	wr(DMA + CH(1U), INT);
	TEST_CHECK(irqs == 0U);
}

/* From memory to memory, the channels with one line, errors, and the reset */
static void test_dma_alone(void)
{
	uint32 i;

	block(0x100U, 0x111U, 0x3001U, 0x5000U, 7U, 0U);
	memory[0x5007] = 0xEEU;
	for (i = 2U; i < 4U; i++) {
		wr(DMA + CH(i) + 4U, 0x100U);
		wr(DMA + CH(i), ACTIVE);
	}
	TEST_CHECK(memcmp(&memory[0x3001], &memory[0x5000], 7U) == 0 && memory[0x5007] == 0xEEU);
	TEST_CHECK(irqs == (1U << 18) && rd(DMA + 0xFE0U) == 0xCU);
	wr(DMA + CH(2U), INT);
	TEST_CHECK(irqs == (1U << 18));
	wr(DMA + CH(3U), 1U << 31);
	TEST_CHECK(irqs == 0U && (rd(DMA + CH(3U)) & 7U) == 0U);
	block(0x100U, 0x911U, 0U, 0x5000U, 8U, 0U);	/* zeros instead of a source */
	wr(DMA + CH(2U) + 4U, 0x100U);
	wr(DMA + CH(2U), ACTIVE);
	TEST_CHECK(memory[0x5000] == 0U && memory[0x5007] == 0U);
	wr(DMA + CH(2U), INT);
	block(0x100U, 0x111U, 0x20000U, 0x5000U, 8U, 0U);	/* nothing is there */
	wr(DMA + CH(2U) + 4U, 0x100U);
	wr(DMA + CH(2U), ACTIVE);
	TEST_CHECK((rd(DMA + CH(2U)) & (ACTIVE | ERROR)) == ERROR && irqs == 0U);
	wr(DMA + CH(2U), 1U << 31);
	block(0x100U, 0x113U, 0x3000U, 0x5000U, 8U, 0U);	/* 2D */
	wr(DMA + CH(2U) + 4U, 0x100U);
	wr(DMA + CH(2U), ACTIVE);
	TEST_CHECK((rd(DMA + CH(2U)) & (ACTIVE | ERROR)) == ERROR);
	/* a stopped channel goes on where it was; an aborted one with the next block */
	block(0x100U, TI_READ, SD_BUS, 0x5000U, 512U, 0U);
	wr(DMA + CH(0U) + 4U, 0x100U);
	wr(DMA + CH(0U), ACTIVE);
	wr(DMA + CH(0U), 0U);
	TEST_CHECK((rd(DMA + CH(0U)) & ACTIVE) == 0U && rd(DMA + CH(0U) + 4U) == 0x100U);
	wr(DMA + CH(0U), ACTIVE);
	TEST_CHECK((rd(DMA + CH(0U)) & ACTIVE) != 0U);
	wr(DMA + CH(0U), 1U << 30);
	TEST_CHECK((rd(DMA + CH(0U)) & ACTIVE) == 0U && rd(DMA + CH(0U) + 4U) == 0U);
}

static void make_image(void)
{
	int fd = mkstemp(image);
	FILE *f;
	uint32 b, i;

	TEST_CHECK(fd >= 0);
	close(fd);
	f = fopen(image, "wb");
	TEST_CHECK(f != NULL);
	for (b = 0U; b < BLOCKS; b++) {
		for (i = 0U; i < 128U; i++) {
			uint32 word = (b << 16) | i;
			TEST_CHECK(fwrite(&word, 4U, 1U, f) == 1U);
		}
	}
	TEST_CHECK(fclose(f) == 0);
}

int main(void)
{
	static AthrillDeviceNodeOps node_ops = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
		NULL, NULL, NULL, NULL, get_reg
	};
	static AthrillDeviceTargetOps target;
	static AthrillDeviceNode sd_node, dma_node;
	static AthrillDeviceResourceOps resources;
	AthrillDeviceCreateArgs create;
	AthrillDeviceConnectArgs connect;
	static int one;

	make_image();
	target.memory_read = memory_read;
	target.memory_write = memory_write;
	target.irq_set = irq_set;
	target.host_value = host_value;
	node_ops.get_u32 = get_u32;
	sd_node.path = "/mmc";
	sd_node.ops = &node_ops;
	dma_node.path = "/dma";
	dma_node.ops = &node_ops;
	dma_node.context = &one;
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	resources.sd_card_provide = sd_card_provide;
	resources.get_sd_card = get_sd_card;
	resources.dma_provide = dma_provide;
	resources.dma_request = dma_request;
	memset(&create, 0, sizeof(create));
	create.target_ops = &target;
	memset(&connect, 0, sizeof(connect));
	connect.resources = &resources;

	create.node = &dma_node;
	TEST_CHECK(dma->create(&create, &dma_dev) == 0);
	connect.context = &one;
	TEST_CHECK(dma->connect(dma_dev, &connect) == 0 && dma->reset(dma_dev) == 0);
	create.node = &sd_node;
	connect.context = NULL;
	TEST_CHECK(card->create(&create, &card_dev) == 0 && card->connect(card_dev, &connect) == 0 && card->reset(card_dev) == 0);
	TEST_CHECK(sd->create(&create, &sd_dev) == 0);
	TEST_CHECK(sd->connect(sd_dev, &connect) == 0 && sd->reset(sd_dev) == 0);
	start_card();
	test_command_classes();
	test_registers();
	test_without_dma();
	with_dma = TRUE;
	TEST_CHECK(sd->connect(sd_dev, &connect) == 0 && sd->reset(sd_dev) == 0);
	test_with_dma();
	test_dma_alone();

	/* an empty slot */
	has_image = FALSE;
	TEST_CHECK(card->reset(card_dev) == 0 && sd->reset(sd_dev) == 0);
	TEST_CHECK(command(NO_RESPONSE | 0U, 0U) == 0U && command(8U, 0x1AAU) != 0U);
	sd->destroy(sd_dev);
	dma->destroy(dma_dev);
	card->destroy(card_dev);
	TEST_CHECK(unlink(image) == 0);
	printf("test_bcm2835_sdhost: PASS\n");
	return 0;
}
