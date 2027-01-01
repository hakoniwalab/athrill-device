/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "uart_flow.h"
#include "test_check.h"

#include <string.h>

#define BASE 0x3f201000U
#define LENGTH 4096U
static const AthrillDeviceModelOps *model = &athrill_device_pl011_uart_model;
static void *dev;
static UartFlow *flow;
static sint32 (*send_byte)(void *, uint8);
static uint64 clock_now;
static uint32 received;
static std_bool irq;

static uint64 now(void *target)
{
	(void)target;
	return clock_now;
}

static uint64 rate(void *target)
{
	(void)target;
	return 48000000U;
}

static void wake(void *target)
{
	(void)target;
}

static sint32 set_irq(void *target, AthrillDeviceIrqLine line, std_bool level)
{
	(void)target;
	(void)line;
	irq = level;
	return 0;
}

static sint32 console(void *target, uint32 channel, uint8 data)
{
	(void)target;
	(void)channel;
	(void)data;
	TEST_CHECK(0);
	return -1;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	(void)index;
	line->value = 25U;
	return 0;
}

static sint32 reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	(void)context;
	(void)index;
	*base = BASE;
	*size = 0x200U;
	return 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)context;
	(void)data;
	(void)size;
	return strcmp(name, "athrill,private-uart");
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	(void)index;
	*value = strcmp(name, "clock-frequency") == 0 ? 48000000U : 0x00241011U;
	return 0;
}

static void bind(void *child, UartFlow *link)
{
	(void)child;
	flow = link;
}

static sint32 receive(void *child, uint8 data)
{
	(void)child;
	TEST_CHECK(data == (uint8)received);
	received++;
	return 0;
}

static sint32 peripheral(void *context, uint32 index, const AthrillDeviceUartPeripheralOps **ops, void **child)
{
	static const UartFlowOps endpoint = {
		{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(UartFlowOps), receive},
		bind, wake
	};

	(void)context;
	if (index != 0U) {
		return -1;
	}
	*ops = &endpoint.uart;
	*child = &received;
	return 0;
}

static sint32 listen(void *context, sint32 (*callback)(void *, uint8), void *instance)
{
	(void)context;
	TEST_CHECK(instance == dev);
	send_byte = callback;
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

static uint64 tick(uint64 elapsed)
{
	AthrillDeviceTickResult result = {0};

	clock_now += elapsed;
	TEST_CHECK(model->tick(dev, clock_now, &result) == 0);
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}

static void transfer(uint32 divisor)
{
	uint32 duration = (divisor * 10U + 3U) / 4U;
	uint32 sent = 0U;

	TEST_CHECK(model->reset(dev) == 0);
	received = 0U;
	wr(0x24, divisor / 64U);
	wr(0x28, divisor % 64U);
	wr(0x2c, 0x70U);
	wr(0x30, 0xc301U);
	wr(0x38, 0x72U);
	TEST_CHECK(flow->baud == 192000000U / divisor && flow->rts);
	while (sent < 16U) {
		wr(0, sent++);
	}
	TEST_CHECK((rd(0x18) & 0xa9U) == 0x28U);
	TEST_CHECK(tick(duration * 10U) == ATHRILL_DEVICE_NO_EVENT && !received);
	flow->set_cts(dev, TRUE);
	TEST_CHECK(irq && (rd(0x18) & 1U));
	wr(0x44, 2U);
	TEST_CHECK(!irq && tick(duration - 1U) == 1U);
	for (uint32 i = 0; i < LENGTH; i++) {
		tick(i ? duration : 1U);
		TEST_CHECK(received == i + 1U);
		if (sent < LENGTH) {
			wr(0, sent++);
		}
		if (i == 30U) {
			flow->set_cts(dev, FALSE);
			tick(duration);
			TEST_CHECK(received == 32U);
			tick(duration * 6U);
			TEST_CHECK(received == 32U);
			flow->set_cts(dev, TRUE);
			wr(0x44, 2U);
			i++;
			wr(0, sent++);
		}
	}
	TEST_CHECK(irq && (rd(0x18) & 0xa8U) == 0x80U);
	wr(0x44, 0x20U);
	for (uint32 i = 0; i < LENGTH; i += 8U) {
		for (uint32 j = 0; j < 8U; j++) {
			TEST_CHECK(flow->rts && send_byte(dev, (uint8)(i + j)) == 0);
		}
		TEST_CHECK(!flow->rts && irq);
		for (uint32 j = 0; j < 8U; j++) {
			TEST_CHECK(rd(0) == (uint8)(i + j));
		}
		TEST_CHECK(flow->rts && !irq);
	}
	TEST_CHECK(send_byte(dev, 42U) == 0);
	TEST_CHECK(tick(divisor * 8U - 1U) == 1U && !irq);
	tick(1U);
	TEST_CHECK(irq && rd(0x40) == 0x40U && rd(0) == 42U && !irq);
	TEST_CHECK(tick(1U) == ATHRILL_DEVICE_NO_EVENT);
	for (uint32 i = 0; i < 16U; i++) {
		TEST_CHECK(send_byte(dev, 0U) == 0);
	}
	TEST_CHECK(send_byte(dev, 0U) < 0 && (rd(4) & 8U));
}

int main(void)
{
	AthrillDeviceNodeOps node_ops = {.struct_size = sizeof(node_ops), .get_reg = reg,
		.get_property = property, .get_u32 = get_u32};
	AthrillDeviceNode node = {.ops = &node_ops};
	AthrillDeviceTargetOps ops = {.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .time_now = now, .time_frequency_hz = rate, .irq_set = set_irq,
		.console_write = console, .end_batch = wake};
	AthrillDeviceResourceOps resources = {.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources), .get_interrupt = interrupt,
		.get_uart_peripheral = peripheral, .uart_listen = listen, .request_tick = wake};
	AthrillDeviceCreateArgs args = {.node = &node, .target_ops = &ops};
	AthrillDeviceConnectArgs connect = {.resources = &resources};

	TEST_CHECK(model->create(&args, &dev) == 0);
	TEST_CHECK(model->connect(dev, &connect) == 0);
	transfer(1666U);
	transfer(64U);
	model->destroy(dev);
	return 0;
}
