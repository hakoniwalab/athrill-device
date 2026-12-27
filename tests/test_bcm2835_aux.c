/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "test_check.h"
#include <string.h>

#define BASE 0x3f215000U

static const AthrillDeviceModelOps *model = &athrill_device_bcm2835_aux_model;
static void *dev;
static uint64 clock_now;
static std_bool irq;
static uint8 output[8];
static uint32 count;
static sint32 (*input)(void *, uint8);

static sint32 reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	(void)context;
	(void)index;
	*base = BASE;
	*size = 0x80U;
	return 0;
}

static sint32 frequency(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	(void)index;
	TEST_CHECK(strcmp(name, "clock-frequency") == 0);
	*value = 250000000U;
	return 0;
}

static uint64 now(void *target)
{
	(void)target;
	return clock_now;
}

static uint64 rate(void *target)
{
	(void)target;
	return 250000000U;
}

static void wake(void *target)
{
	(void)target;
}

static sint32 set_irq(void *target, AthrillDeviceIrqLine line, std_bool level)
{
	(void)target;
	TEST_CHECK(line.value == 29U);
	irq = level;
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	(void)index;
	line->value = 29U;
	return 0;
}

static sint32 listen(void *context, uint32 channel, sint32 (*receive)(void *, uint8), void *instance)
{
	(void)context;
	TEST_CHECK(channel == 0U && instance == dev);
	input = receive;
	return 0;
}

static sint32 transmit(void *target, uint32 channel, uint8 data)
{
	(void)target;
	TEST_CHECK(channel == 0U && count < sizeof(output));
	output[count++] = data;
	return 0;
}

static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(dev, BASE + offset, 4U, value) == 0);
}

static uint32 rd(uint32 offset)
{
	uint64 value;

	TEST_CHECK(model->mmio->read(dev, BASE + offset, 4U, &value) == 0);
	return (uint32)value;
}

static uint64 tick(uint64 clock)
{
	AthrillDeviceTickResult result = {0};

	clock_now = clock;
	TEST_CHECK(model->tick(dev, clock, &result) == 0);
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}

int main(void)
{
	AthrillDeviceNodeOps node_ops = {.get_reg = reg, .get_u32 = frequency};
	AthrillDeviceNode node = {.ops = &node_ops};
	AthrillDeviceTargetOps ops = {.time_now = now, .time_frequency_hz = rate, .irq_set = set_irq,
		.console_write = transmit, .end_batch = wake};
	AthrillDeviceResourceOps resources = {.get_interrupt = interrupt, .console_listen = listen,
		.request_tick = wake};
	AthrillDeviceCreateArgs args = {.node = &node, .target_ops = &ops};
	AthrillDeviceConnectArgs connect = {.resources = &resources};

	TEST_CHECK(model->create(&args, &dev) == 0);
	TEST_CHECK(model->connect(dev, &connect) == 0);
	TEST_CHECK(model->reset(dev) == 0);
	wr(0x40, 1);
	TEST_CHECK(input(dev, 0) < 0 && rd(0x54) == 0);
	wr(4, 1);
	wr(0x4c, 0x83);
	wr(0x40, 14);
	wr(0x44, 1);
	TEST_CHECK(rd(0x68) == 270 && rd(0x44) == 1 && rd(0x40) == 14);
	wr(0x4c, 3);
	wr(0x44, 3);
	TEST_CHECK(irq && rd(0x48) == 0xc2 && rd(0) == 1);
	for (uint8 i = 0; i < 8; i++) {
		wr(0x40, i);
	}
	TEST_CHECK(!irq && rd(0x54) == 0 && tick(0) == 21680);
	wr(0x40, 9);
	TEST_CHECK(tick(21679) == 1 && count == 0);
	for (uint8 i = 0; i < 8; i++) {
		tick(21680U * (i + 1U));
		TEST_CHECK(count == i + 1U && output[i] == i);
	}
	TEST_CHECK(irq && rd(0x54) == 0x60);
	for (uint8 i = 0; i < 8; i++) {
		TEST_CHECK(input(dev, i) == 0);
	}
	TEST_CHECK(input(dev, 9) < 0 && rd(0x48) == 0xc4 && rd(0x54) == 0x63);
	TEST_CHECK(rd(0x54) == 0x61);
	wr(0x44, 1);
	for (uint8 i = 0; i < 8; i++) {
		TEST_CHECK(rd(0x40) == i);
	}
	TEST_CHECK(!irq && rd(0) == 0 && rd(0x48) == 0xc1);
	wr(0x44, 2);
	wr(4, 0);
	TEST_CHECK(!irq);
	model->destroy(dev);
	return 0;
}
