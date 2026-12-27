/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "test_check.h"
#include "sdio_card.h"

#include <string.h>

#define BASE 0x3f300000U

static const AthrillDeviceModelOps *host = &athrill_device_bcm2835_sdhci_model;
static void *dev;
static uint64 now;
static std_bool irq;

static sint32 get_reg(void *ctx, uint32 index, uint64 *base, uint64 *size)
{
	(void)ctx;
	(void)index;
	*base = BASE;
	*size = 0x100;
	return 0;
}

static sint32 get_interrupt(void *ctx, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)ctx;
	(void)name;
	(void)index;
	line->value = 30;
	return 0;
}

static sint32 irq_set(void *ctx, AthrillDeviceIrqLine line, std_bool level)
{
	(void)ctx;
	TEST_CHECK(line.value == 30 && irq != level);
	irq = level;
	return 0;
}

static uint64 time_now(void *ctx)
{
	(void)ctx;
	return now;
}

static uint64 time_hz(void *ctx)
{
	(void)ctx;
	return 300000000;
}

static sint32 clock_hz(void *ctx, uint32 index, uint64 *hz)
{
	(void)ctx;
	TEST_CHECK(index == 0);
	*hz = 200000000;
	return 0;
}

static uint8 data[2048];
static uint32 completed;
static std_bool attached;
static SdioCard sdio_device;
static std_bool sdio;

static sint32 command(void *ctx, uint32 index, uint32 arg, AthrillSdResponse *response)
{
	(void)ctx;
	response->kind = ATHRILL_SD_RESPONSE_SHORT;
	response->has_index = TRUE;
	response->words[0] = arg;
	if (index == 53) {
		response->data = arg ? ATHRILL_SD_DATA_WRITE : ATHRILL_SD_DATA_READ;
	}
	return 0;
}

static sint32 read_card(void *ctx, uint8 *to, uint32 size)
{
	(void)ctx;
	TEST_CHECK(size <= sizeof(data));
	memcpy(to, data, size);
	return 0;
}

static sint32 write_card(void *ctx, const uint8 *from, uint32 size)
{
	(void)ctx;
	TEST_CHECK(size <= sizeof(data));
	memcpy(data, from, size);
	return 0;
}

static sint32 done(void *ctx)
{
	(void)ctx;
	completed++;
	return 0;
}

static sint32 get_card(void *ctx, const void **ops, void **card)
{
	(void)ctx;
	static const AthrillSdCardOps fake = {command, read_card, write_card, done};
	if (sdio) {
		*ops = &sdio_card_ops;
		*card = &sdio_device;
		return 0;
	}
	*ops = &fake;
	*card = NULL;
	return attached ? 0 : -1;
}

static uint32 rd(uint32 offset)
{
	uint64 value;
	TEST_CHECK(host->mmio->read(dev, BASE + offset, 4, &value) == 0);
	return (uint32)value;
}

static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(host->mmio->write(dev, BASE + offset, 4, value) == 0);
}

static uint64 tick(void)
{
	AthrillDeviceTickResult result;
	TEST_CHECK(host->tick(dev, now, &result) == 0);
	TEST_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}

static void pio(uint32 size, uint32 blocks)
{
	uint32 start = completed;
	uint32 bytes = size * blocks;
	memset(data, 0, sizeof(data));
	wr(4, blocks << 16 | size);
	wr(8, 1);
	wr(12, 0x353a0002);
	TEST_CHECK(rd(0x30) == 0x11 && rd(0x10) == 1);
	for (uint32 i = 0; i < blocks; i++) {
		TEST_CHECK(rd(0x24) & 0x400);
		wr(0x30, 0x11);
		for (uint32 j = 0; j < size; j += 4) {
			wr(0x20, 0xabababab);
		}
	}
	TEST_CHECK(rd(0x30) == 2 && completed == start + 1 && !(rd(0x24) & 2));
	for (uint32 i = 0; i < bytes; i++) {
		TEST_CHECK(data[i] == 0xab);
	}
	TEST_CHECK(data[bytes] == 0);
	wr(0x30, 2);
	wr(8, 0);
	wr(12, 0x353a0012);
	TEST_CHECK(rd(0x30) == 0x21);
	for (uint32 i = 0; i < blocks; i++) {
		TEST_CHECK(rd(0x24) & 0x800);
		wr(0x30, 0x21);
		for (uint32 j = 0; j < size; j += 4) {
			uint32 left = size - j;
			uint32 mask = left >= 4 ? 0xffffffff : (1U << (left * 8)) - 1;
			TEST_CHECK(rd(0x20) == (0xabababab & mask));
		}
	}
	TEST_CHECK(rd(0x30) == 2 && completed == start + 2 && !(rd(0x24) & 2));
	wr(0x30, 2);
}

int main(void)
{
	AthrillDeviceNodeOps node_ops = {.struct_size = sizeof(node_ops), .get_reg = get_reg};
	AthrillDeviceNode node = {.ops = &node_ops};
	AthrillDeviceTargetOps target = {.irq_set = irq_set, .time_now = time_now, .time_frequency_hz = time_hz};
	AthrillDeviceCreateArgs create = {.node = &node, .target_ops = &target};
	AthrillDeviceResourceOps resources = {.struct_size = sizeof(resources), .get_interrupt = get_interrupt,
		.get_fixed_clock = clock_hz, .get_sd_card = get_card};
	AthrillDeviceConnectArgs connect = {.resources = &resources};
	TEST_CHECK(host->create(&create, &dev) == 0);
	TEST_CHECK(host->connect(dev, &connect) == 0);
	TEST_CHECK(host->reset(dev) == 0);
	TEST_CHECK(rd(0xfc) == 0x99020000 && (rd(0x24) & 0x10000));
	TEST_CHECK((rd(0x40) >> 8 & 255) == 200);
	TEST_CHECK(host->mmio->write(dev, BASE + 2, 4, 0) != 0);
	TEST_CHECK(host->mmio->write(dev, BASE, 2, 0) != 0);
	TEST_CHECK(host->mmio->write(dev, BASE + 256, 4, 0) != 0);
	wr(0x2c, 5);
	TEST_CHECK(rd(0x2c) == 7);
	wr(0x34, 0xffffffff);
	wr(0x0c, 0x05020000);
	TEST_CHECK(rd(0x24) & 1);
	now += tick();
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(!irq && rd(0x30) == 0x18000 && !(rd(0x24) & 1));
	wr(0x38, 0x10000);
	TEST_CHECK(irq);
	wr(0x30, 0x10000);
	TEST_CHECK(!irq && rd(0x30) == 0);
	wr(0x0c, 0x05020000);
	wr(0x2c, 0x02000005);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT && !(rd(0x24) & 1));
	wr(0x38, 1);
	wr(0x0c, 0);
	TEST_CHECK(irq);
	wr(0x2c, 0x01000000);
	TEST_CHECK(!irq && !rd(0x30) && !rd(0x34) && !rd(0x2c));
	attached = TRUE;
	TEST_CHECK(host->reset(dev) == 0);
	wr(0x34, 0xffffffff);
	wr(0x38, 0xffffffff);
	wr(8, 0x12340000);
	wr(12, 0x071b0000);
	TEST_CHECK(rd(0x30) == 3 && irq && rd(0x10) == 0x12340000);
	wr(0x30, 1);
	TEST_CHECK(irq);
	wr(0x30, 2);
	TEST_CHECK(!irq);
	for (uint32 size = 1; size <= 1024; size++) {
		pio(size, 1);
	}
	pio(3, 4);
	pio(512, 2);
	wr(4, 0x10008);
	wr(8, 1);
	wr(12, 0x353a0002);
	wr(0x20, 0x12345678);
	wr(0x2c, 0x04000000);
	TEST_CHECK(!(rd(0x24) & 2) && rd(0x30) == 1);
	wr(0x30, 1);
	wr(4, 0);
	wr(12, 0x353a0002);
	TEST_CHECK(rd(0x30) == 0x108001);
	sdio = TRUE;
	sdio_card_reset(&sdio_device);
	TEST_CHECK(host->reset(dev) == 0);
	wr(0x34, 0x100);
	wr(0x38, 0);
	wr(8, 0x10000);
	wr(12, 0x071b0000);
	wr(8, 0x80000807);
	wr(12, 0x341a0000);
	sdio_card_pending(&sdio_device, 6);
	TEST_CHECK(!irq && rd(0x30) == 0x100);
	wr(0x38, 0x100);
	TEST_CHECK(irq);
	wr(0x30, 0x100);
	TEST_CHECK(irq);
	sdio_card_pending(&sdio_device, 4);
	TEST_CHECK(irq);
	wr(0x34, 0);
	TEST_CHECK(!irq);
	wr(0x34, 0x100);
	TEST_CHECK(irq);
	sdio_card_pending(&sdio_device, 0);
	TEST_CHECK(!irq && rd(0x30) == 0);
	host->destroy(dev);
	return 0;
}
