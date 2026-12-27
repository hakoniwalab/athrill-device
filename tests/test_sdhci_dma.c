/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "sdio_card.h"
#include "test_check.h"

#include <string.h>

#define BASE 0x3f300000U
#define DMA 0x3f007000U
#define DATA 0x7e300020U
#define READ (11U << 16 | 1U << 10 | 1U << 4)
#define WRITE (11U << 16 | 1U << 8 | 1U << 6)

static const AthrillDeviceModelOps *host = &athrill_device_bcm2835_sdhci_model;
static const AthrillDeviceModelOps *dma = &athrill_device_bcm2835_dma_model;
static void *h, *d;
static const AthrillDeviceDmaProviderOps *lines;
static SdioCard card;
static uint8 ram[4096];
static std_bool requested;

static uint32 rd(uint32 address)
{
	uint64 value;
	TEST_CHECK((address >= BASE ? host : dma)->mmio->read(address >= BASE ? h : d, address, 4, &value) == 0);
	return (uint32)value;
}

static void wr(uint32 address, uint32 value)
{
	TEST_CHECK((address >= BASE ? host : dma)->mmio->write(address >= BASE ? h : d, address, 4, value) == 0);
}

static sint32 read_memory(void *ctx, uint64 address, void *data, uint32 size)
{
	(void)ctx;
	if (address == BASE + 0x20) {
		TEST_CHECK(size == 4 && requested);
		uint32 word = rd((uint32)address);
		memcpy(data, &word, size);
		return 0;
	}
	TEST_CHECK(address < sizeof(ram) && size <= sizeof(ram) - address);
	memcpy(data, ram + address, size);
	return 0;
}

static sint32 write_memory(void *ctx, uint64 address, const void *data, uint32 size)
{
	(void)ctx;
	if (address == BASE + 0x20) {
		TEST_CHECK(size == 4 && requested);
		uint32 word;
		memcpy(&word, data, size);
		wr((uint32)address, word);
		return 0;
	}
	TEST_CHECK(address < sizeof(ram) && size <= sizeof(ram) - address);
	memcpy(ram + address, data, size);
	return 0;
}

static sint32 get_reg(void *ctx, uint32 index, uint64 *base, uint64 *size)
{
	(void)index;
	*base = ctx ? DMA : BASE;
	*size = ctx ? 0x1000 : 0x100;
	return 0;
}

static sint32 get_clock(void *ctx, uint32 index, uint64 *hz)
{
	(void)ctx;
	(void)index;
	*hz = 200000000;
	return 0;
}

static uint64 now(void *ctx)
{
	(void)ctx;
	return 0;
}

static sint32 get_interrupt(void *ctx, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)ctx;
	(void)name;
	line->value = index;
	return 0;
}

static sint32 irq(void *ctx, AthrillDeviceIrqLine line, std_bool level)
{
	(void)ctx;
	(void)line;
	(void)level;
	return 0;
}

static sint32 get_card(void *ctx, const void **ops, void **instance)
{
	(void)ctx;
	*ops = &sdio_card_ops;
	*instance = &card;
	return 0;
}

static sint32 provide(void *ctx, const AthrillDeviceDmaProviderOps *ops, void *instance)
{
	(void)ctx;
	TEST_CHECK(instance == d);
	lines = ops;
	return 0;
}

static sint32 request(void *ctx, const char *name, std_bool level)
{
	(void)ctx;
	TEST_CHECK(!strcmp(name, "rx-tx") && requested != level);
	AthrillDeviceDmaRequestLine line = {.cell_count = 1, .cells = {11}};
	requested = level;
	return lines->request(d, &line, level);
}

static sint32 get_u32(void *ctx, const char *name, uint32 index, uint32 *value)
{
	(void)ctx;
	(void)index;
	*value = 11;
	return strcmp(name, "dmas");
}

static void setup(void)
{
	static AthrillDeviceNodeOps node_ops = {.struct_size = sizeof(node_ops), .get_reg = get_reg, .get_u32 = get_u32};
	static AthrillDeviceNode nodes[2] = {{.ops = &node_ops}, {.ops = &node_ops, .context = &nodes[1]}};
	static AthrillDeviceTargetOps target = {.memory_read = read_memory, .memory_write = write_memory,
		.irq_set = irq, .time_now = now, .time_frequency_hz = now};
	static AthrillDeviceResourceOps resources = {.struct_size = sizeof(resources), .get_interrupt = get_interrupt,
		.get_sd_card = get_card, .get_fixed_clock = get_clock, .dma_provide = provide, .dma_request = request};
	AthrillDeviceCreateArgs create = {.target_ops = &target, .node = &nodes[1]};
	AthrillDeviceConnectArgs connect = {.resources = &resources};
	TEST_CHECK(dma->create(&create, &d) == 0 && dma->connect(d, &connect) == 0 && dma->reset(d) == 0);
	create.node = &nodes[0];
	sdio_card_reset(&card);
	TEST_CHECK(host->create(&create, &h) == 0 && host->connect(h, &connect) == 0 && host->reset(h) == 0);
	wr(BASE + 0x34, 0xffffffff);
	wr(BASE + 8, 0x10000);
	wr(BASE + 12, 0x071b0000);
	wr(BASE + 8, 0x80000402);
	wr(BASE + 12, 0x341a0000);
	wr(BASE + 8, 0x80022040);
	wr(BASE + 12, 0x341a0000);
	wr(BASE + 0x30, 0xffffffff);
}

static void block(uint32 at, uint32 ti, uint32 src, uint32 dst, uint32 length, uint32 next)
{
	uint32 words[8] = {ti, src, dst, length, 0, next};
	memcpy(ram + at, words, sizeof(words));
}

static void transfer(std_bool read)
{
	wr(BASE + 4, 0x30040);
	wr(BASE + 8, (read ? 0x1c000003 : 0x9c000003) | 0x20000);
	wr(BASE + 12, 0x353a0023 | (read ? 16 : 0));
}

int main(void)
{
	setup();
	for (uint32 i = 0; i < 192; i++) {
		ram[0x400 + i] = (uint8)(i + 1);
	}
	block(0x100, WRITE, 0x400, DATA, 64, 0x120);
	block(0x120, WRITE, 0x440, DATA, 128, 0);
	block(0x140, READ + (2U << 16), DATA, 0x800, 4, 0);
	wr(DMA + 0x104, 0x140);
	wr(DMA + 0x100, 1);
	wr(DMA + 4, 0x100);
	wr(DMA, 1);
	TEST_CHECK(rd(DMA) & 1);
	transfer(FALSE);
	TEST_CHECK(!requested && (rd(DMA) & 3) == 2 && (rd(DMA + 0x100) & 1));
	TEST_CHECK(rd(BASE + 0x30) == 3);
	wr(BASE + 0x30, 3);
	block(0x160, READ, DATA, 0x600, 192, 0);
	transfer(TRUE);
	TEST_CHECK(requested && !(rd(BASE + 0x30) & 2));
	wr(DMA + 4, 0x160);
	wr(DMA, 1);
	TEST_CHECK(!requested && (rd(DMA) & 3) == 2 && rd(BASE + 0x30) == 3);
	TEST_CHECK(!memcmp(ram + 0x400, ram + 0x600, 192) && !ram[0x6c0]);
	wr(BASE + 0x30, 3);
	transfer(TRUE);
	TEST_CHECK(requested);
	wr(BASE + 0x2c, 0x04000000);
	TEST_CHECK(!requested && !(rd(BASE + 0x30) & 2));
	wr(BASE + 0x30, 0xffffffff);
	block(0x180, READ, DATA, 0x900, 3, 0);
	wr(DMA + 4, 0x180);
	wr(DMA, 1);
	wr(BASE + 4, 0x10003);
	wr(BASE + 8, 0x14020003);
	wr(BASE + 12, 0x353a0013);
	TEST_CHECK(!requested && rd(BASE + 0x30) == 3);
	TEST_CHECK(!memcmp(ram + 0x400, ram + 0x900, 3) && !ram[0x903]);
	host->destroy(h);
	dma->destroy(d);
	return 0;
}
