/*
 * DWC2 host and HID input, through the registers and DMA buffers only.
 * Register fields from RM0410 section 41.15, requests and descriptors from
 * USB 2.0 chapter 9, HID 1.11 sections 6, 7 and appendix B, and the HID
 * Usage Tables. The Pi's core ID and FIFO depth are the board parameters.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "net.h"
#include "screen_vnc.h"
#include "test_check.h"

#include <string.h>
#ifndef _WIN32
#include <errno.h>
#include <sys/socket.h>
#endif

#define USB 0x3F980000ULL
#define CH(n) (0x500U + 0x20U * (n))
#define ENABLE (1U << 31)
#define DISABLE (1U << 30)
#define IN (1U << 15)
#define INTERRUPT (3U << 18)
#define DATA1 (2U << 29)
#define SETUP (3U << 29)
#define PACKETS(n) ((n) << 19)
#define SOF 8U
#define PORT_IRQ (1U << 24)
#define CHANNEL_IRQ (1U << 25)
#define DONE 1U
#define HALTED 2U
#define STALL 8U
#define NAK 16U
#define ACK 32U
#define POWER 0x1000U
#define RESET 0x100U
#define BUS 0xC0000000U
#define REQUEST 0x100U
#define DATA 0x200U
#define ADDRESS 5U
#define HZ 1000003U

static const AthrillDeviceModelOps *model = &athrill_device_bcm2835_usb_model;
static void *dev;
static uint8 memory[4096];
static uint64 now;
static std_bool irq;
static std_bool attached;
static std_bool requested;
static const AthrillDeviceInputOps *input;
static void *input_instance;

static uint64 time_now(void *target)
{
	(void)target;
	return now;
}

static uint64 frequency(void *target)
{
	(void)target;
	return HZ;
}

static sint32 memory_read(void *target, uint64 address, void *data, uint32 size)
{
	(void)target;
	if (address + size > sizeof(memory)) {
		return -1;
	}
	memcpy(data, &memory[address], size);
	return 0;
}

static sint32 memory_write(void *target, uint64 address, const void *data, uint32 size)
{
	(void)target;
	if (address + size > sizeof(memory)) {
		return -1;
	}
	memcpy(&memory[address], data, size);
	return 0;
}

static sint32 irq_set(void *target, AthrillDeviceIrqLine line, std_bool level)
{
	(void)target;
	TEST_CHECK(line.value == 9U && irq != level);
	irq = level;
	return 0;
}

static sint32 get_reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	(void)context;
	TEST_CHECK(index == 0U);
	*base = USB;
	*size = 0x10000U;
	return 0;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)context;
	TEST_CHECK(strcmp(name, "athrill,usb-input") == 0);
	*data = "";
	*size = 0U;
	return attached ? 0 : -1;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	TEST_CHECK(name == NULL && index == 0U);
	line->value = 9U;
	return 0;
}

static void request_tick(void *context)
{
	(void)context;
	requested = TRUE;
}

static sint32 input_provide(void *context, const AthrillDeviceInputOps *ops, void *instance)
{
	(void)context;
	TEST_CHECK(attached && input == NULL && instance != NULL);
	TEST_CHECK(ops->abi_major == ATHRILL_DEVICE_ABI_MAJOR && ops->abi_minor == ATHRILL_DEVICE_ABI_MINOR);
	TEST_CHECK(ops->struct_size == sizeof(*ops) && ops->key != NULL && ops->pointer != NULL);
	input = ops;
	input_instance = instance;
	return 0;
}

static void make(std_bool with_input)
{
	static AthrillDeviceTargetOps target;
	static AthrillDeviceNodeOps ops;
	static AthrillDeviceNode node;
	static AthrillDeviceResourceOps resources;
	AthrillDeviceCreateArgs create = { &target, NULL, &node };
	AthrillDeviceConnectArgs connect = { &resources, NULL };

	attached = with_input;
	input = NULL;
	input_instance = NULL;
	now = 0U;
	target.time_now = time_now;
	target.time_frequency_hz = frequency;
	target.irq_set = irq_set;
	target.memory_read = memory_read;
	target.memory_write = memory_write;
	ops.struct_size = sizeof(ops);
	ops.get_reg = get_reg;
	ops.get_property = get_property;
	node.ops = &ops;
	node.path = "/usb@3f980000";
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	resources.request_tick = request_tick;
	resources.input_provide = input_provide;
	TEST_CHECK(model->create(&create, &dev) == 0);
	TEST_CHECK(model->connect(dev, &connect) == 0 && model->reset(dev) == 0);
	TEST_CHECK((input != NULL) == with_input);
}

static uint32 rd(uint32 offset)
{
	uint64 value;

	TEST_CHECK(model->mmio->read(dev, USB + offset, 4U, &value) == 0);
	return (uint32)value;
}

static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(dev, USB + offset, 4U, value) == 0);
}

static uint64 tick(uint64 clock)
{
	AthrillDeviceTickResult result = { 0 };

	now = clock;
	requested = FALSE;
	TEST_CHECK(model->tick(dev, now, &result) == 0);
	TEST_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}

static void test_registers(void)
{
	uint64 value;

	TEST_CHECK(rd(0x40U) == 0x4F54280AU && rd(0x44U) == 0U);
	TEST_CHECK((rd(0x48U) & 7U) == 0U && ((rd(0x48U) >> 3) & 3U) == 2U);
	TEST_CHECK(((rd(0x48U) >> 6) & 3U) == 1U && ((rd(0x48U) >> 14) & 15U) == 7U);
	TEST_CHECK((rd(0x4CU) >> 16) == 4096U && (rd(0x50U) >> 30) == 0U);
	TEST_CHECK(rd(0x10U) == 0x80000000U && (rd(0x14U) & 1U) == 1U);
	TEST_CHECK(rd(0x408U) == 0x3FFFU && rd(0x418U) == 0U);
	wr(0x40U, 0U);
	TEST_CHECK(rd(0x40U) == 0x4F54280AU);
	wr(0x418U, 0xFFFFU);
	TEST_CHECK(rd(0x418U) == 0xFFU);
	wr(0x10U, 0x430U);			/* flush both FIFOs */
	TEST_CHECK(rd(0x10U) == 0x80000400U);
	wr(0x10U, 1U);
	TEST_CHECK(rd(0x10U) == 0x80000000U && rd(0x418U) == 0U);
	TEST_CHECK(model->mmio->read(dev, USB + 0x10000U, 4U, &value) != 0);
	TEST_CHECK(model->mmio->read(dev, USB + 1U, 4U, &value) != 0);
	TEST_CHECK(model->mmio->write(dev, USB, 2U, 0U) != 0);
}

static void reset_port(void)
{
	wr(0x440U, POWER | RESET);
	TEST_CHECK((rd(0x440U) & 0x104U) == RESET);
	wr(0x440U, POWER);
	TEST_CHECK((rd(0x440U) & 0x2010DU) == 0x2000DU);
}

static void test_port(void)
{
	TEST_CHECK(rd(0x440U) == 0x20003U);
	wr(0x18U, PORT_IRQ);
	TEST_CHECK(!irq && (rd(0x14U) & PORT_IRQ));
	wr(0x08U, 0x21U);
	TEST_CHECK(irq);
	wr(0x14U, PORT_IRQ);
	TEST_CHECK(irq);
	wr(0x440U, POWER | 2U);
	TEST_CHECK(!irq && rd(0x440U) == 0x21001U);
	reset_port();
	TEST_CHECK(irq);
	wr(0x440U, POWER | 8U);
	TEST_CHECK(!irq && rd(0x440U) == 0x21005U);
	wr(0x440U, POWER | 4U);			/* writing 1 disables the port */
	TEST_CHECK(irq && rd(0x440U) == 0x21009U);
	wr(0x440U, POWER | 8U);
	reset_port();
	wr(0x440U, POWER | 8U);
	TEST_CHECK(!irq);
}

static void test_frames(void)
{
	TEST_CHECK(tick(0U) == ATHRILL_DEVICE_NO_EVENT);
	wr(0x18U, SOF);
	TEST_CHECK(requested && tick(0U) == 1001U);
	TEST_CHECK(tick(1000U) == 1U && !irq && (rd(0x408U) & 0xFFFFU) == 0U);
	TEST_CHECK(tick(1001U) == 1000U && irq && (rd(0x408U) & 0xFFFFU) == 1U);
	wr(0x14U, SOF);
	TEST_CHECK(!irq && tick(2000U) == 1U);
	wr(0x18U, 0U);
	TEST_CHECK(tick(2001U) == ATHRILL_DEVICE_NO_EVENT && !irq);
	TEST_CHECK(tick(HZ) == ATHRILL_DEVICE_NO_EVENT && (rd(0x408U) & 0xFFFFU) == 1000U);
	TEST_CHECK((rd(0x14U) & SOF) != 0U);
	wr(0x14U, SOF);
	wr(0x18U, SOF);
	TEST_CHECK(!irq && tick(HZ) == 1001U);
	wr(0x08U, 0x20U);
	TEST_CHECK(tick(HZ + 1001U) == ATHRILL_DEVICE_NO_EVENT && !irq);
	wr(0x08U, 0x21U);
	TEST_CHECK(irq);
	wr(0x14U, SOF);
	wr(0x400U, 1U);			/* 48 MHz PHY, 24000 clocks per frame */
	wr(0x404U, 24000U);
	TEST_CHECK(rd(0x408U) == ((24000U << 16) | 1001U));
	TEST_CHECK(tick(now) == 501U && !irq);
	TEST_CHECK(tick(now + 501U) == 500U && irq && (rd(0x408U) & 0xFFFFU) == 1002U);
	wr(0x10U, 4U);
	TEST_CHECK((rd(0x408U) & 0xFFFFU) == 0U);
	wr(0x400U, 0U);
	wr(0x404U, 60000U);
	wr(0x18U, 0U);
	wr(0x14U, SOF);
	TEST_CHECK(!irq);
}

static void start(uint32 channel, uint32 character, uint32 transfer, uint32 buffer)
{
	uint32 base = CH(channel);

	wr(base + 8U, 0xFFFFFFFFU);
	wr(base + 0x10U, transfer);
	wr(base + 0x14U, BUS + buffer);
	wr(base, ENABLE | character);
	TEST_CHECK((rd(base) & (ENABLE | DISABLE)) == 0U);
}

static void test_masks(void)
{
	uint32 base = CH(7U);

	wr(0x18U, CHANNEL_IRQ);
	wr(0x418U, 0x80U);
	wr(base, ENABLE | DISABLE);
	TEST_CHECK(rd(base + 8U) == HALTED && rd(0x414U) == 0U && !irq);
	wr(base + 12U, HALTED);
	TEST_CHECK(rd(0x414U) == 0x80U && (rd(0x14U) & CHANNEL_IRQ) && irq);
	wr(0x14U, CHANNEL_IRQ);
	TEST_CHECK(irq);
	wr(0x418U, 0U);
	TEST_CHECK(!irq && rd(0x414U) == 0x80U && !(rd(0x14U) & CHANNEL_IRQ));
	wr(0x418U, 0x80U);
	wr(0x08U, 0x20U);
	TEST_CHECK(!irq && (rd(0x14U) & CHANNEL_IRQ));
	wr(0x08U, 0x21U);
	TEST_CHECK(irq);
	wr(CH(6U) + 12U, HALTED);
	wr(CH(6U), ENABLE | DISABLE);
	wr(0x418U, 0xC0U);
	TEST_CHECK(rd(0x414U) == 0xC0U);
	wr(base + 8U, HALTED);
	TEST_CHECK(irq && rd(0x414U) == 0x40U);
	wr(CH(6U) + 8U, HALTED);
	TEST_CHECK(!irq);
	wr(0x18U, 0U);
}

static void setup(uint32 address, uint8 type, uint8 request, uint16 value, uint16 index, uint16 length)
{
	uint8 data[8] = { type, request, (uint8)value, (uint8)(value >> 8),
		(uint8)index, (uint8)(index >> 8), (uint8)length, (uint8)(length >> 8) };

	memcpy(&memory[REQUEST], data, sizeof(data));
	start(0U, (address << 22) | 8U, SETUP | PACKETS(1U) | 8U, REQUEST);
	TEST_CHECK(rd(CH(0U) + 8U) == (ACK | HALTED | DONE));
	TEST_CHECK(rd(CH(0U) + 0x10U) == DATA1 && rd(CH(0U) + 0x14U) == BUS + REQUEST + 8U);
}

static void status(uint32 address, uint32 direction)
{
	start(0U, (address << 22) | direction | 8U, DATA1 | PACKETS(1U), 0U);
	TEST_CHECK((rd(CH(0U) + 8U) & ~ACK) == (HALTED | DONE));
	TEST_CHECK(rd(CH(0U) + 0x10U) == 0U);
}

static void control_read(uint32 address, uint8 type, uint8 request, uint16 value, uint16 index,
	uint16 length, uint32 expected)
{
	uint32 packets = (length + 7U) / 8U;
	uint32 received = expected / 8U + 1U;
	uint32 pid;

	if (expected == length) {
		received = packets;
	}
	pid = (received & 1U) ? 0U : DATA1;
	setup(address, type, request, value, index, length);
	memset(&memory[DATA], 0xCC, length + 1U);
	start(0U, (address << 22) | IN | 8U, DATA1 | PACKETS(packets) | length, DATA);
	TEST_CHECK(rd(CH(0U) + 8U) == (HALTED | DONE));
	TEST_CHECK(rd(CH(0U) + 0x10U) == (pid | PACKETS(packets - received) | (length - expected)));
	TEST_CHECK(rd(CH(0U) + 0x14U) == BUS + DATA + expected && memory[DATA + expected] == 0xCCU);
	status(address, 0U);
}

static void control_write(uint8 type, uint8 request, uint16 value, uint16 index)
{
	setup(ADDRESS, type, request, value, index, 0U);
	status(ADDRESS, IN);
}

static void enumerate(void)
{
	const uint8 *d = &memory[DATA];

	control_read(0U, 0x80U, 6U, 0x0100U, 0U, 8U, 8U);
	TEST_CHECK(d[0] == 18U && d[1] == 1U && d[2] == 0U && d[3] == 2U && d[7] == 8U);
	setup(0U, 0U, 5U, ADDRESS, 0U, 0U);
	start(1U, (ADDRESS << 22) | IN | 8U, DATA1 | PACKETS(1U), 0U);
	TEST_CHECK(rd(CH(1U) + 8U) == (HALTED | 0x80U));
	status(0U, IN);
	control_read(ADDRESS, 0x80U, 6U, 0x0100U, 0U, 64U, 18U);
	TEST_CHECK(d[17] == 1U);
	control_read(ADDRESS, 0x80U, 6U, 0x0200U, 0U, 9U, 9U);
	TEST_CHECK(d[1] == 2U && d[2] == 59U && d[3] == 0U && d[4] == 2U && d[5] == 1U);
	control_read(ADDRESS, 0x80U, 6U, 0x0200U, 0U, 64U, 59U);
	TEST_CHECK(memcmp(d + 9, "\x09\x04\x00\x00\x01\x03\x01\x01", 8U) == 0);
	TEST_CHECK(memcmp(d + 18, "\x09\x21\x11\x01\x00\x01\x22\x40\x00", 9U) == 0);
	TEST_CHECK(memcmp(d + 27, "\x07\x05\x81\x03\x08\x00\x0a", 7U) == 0);
	TEST_CHECK(memcmp(d + 34, "\x09\x04\x01\x00\x01\x03\x00\x00", 8U) == 0);
	TEST_CHECK(memcmp(d + 43, "\x09\x21\x11\x01\x00\x01\x22\x3f\x00", 9U) == 0);
	TEST_CHECK(memcmp(d + 52, "\x07\x05\x82\x03\x06\x00\x0a", 7U) == 0);
	control_write(0U, 9U, 1U, 0U);
	control_read(ADDRESS, 0x80U, 8U, 0U, 0U, 1U, 1U);
	TEST_CHECK(d[0] == 1U);
	control_read(ADDRESS, 0x81U, 6U, 0x2100U, 1U, 9U, 9U);
	TEST_CHECK(d[1] == 0x21U && d[7] == 63U);
	control_read(ADDRESS, 0x81U, 6U, 0x2200U, 0U, 72U, 64U);
	TEST_CHECK(memcmp(d, "\x05\x01\x09\x06\xa1\x01\x05\x07\x19\xe0\x29\xe7", 12U) == 0);
	TEST_CHECK(d[63] == 0xC0U);
	control_read(ADDRESS, 0x81U, 6U, 0x2200U, 1U, 64U, 63U);
	TEST_CHECK(memcmp(d, "\x05\x01\x09\x02\xa1\x01\x09\x01", 8U) == 0);
	TEST_CHECK(memcmp(d + 34, "\x09\x30\x09\x31\x15\x00\x26\xff\x7f", 9U) == 0);
	TEST_CHECK(d[49] == 0x09U && d[50] == 0x38U && d[60] == 6U);
}

static uint32 poll(uint32 endpoint, uint32 pid)
{
	uint32 channel = endpoint + 1U;
	uint32 size = endpoint == 1U ? 8U : 6U;

	start(channel, (ADDRESS << 22) | INTERRUPT | IN | (endpoint << 11) | size,
		pid | PACKETS(1U) | size, DATA);
	return rd(CH(channel) + 8U);
}

static void test_hid(void)
{
	const uint8 *d = &memory[DATA];

	control_write(0x21U, 10U, 0U, 0U);
	TEST_CHECK(poll(1U, 0U) == (NAK | HALTED));
	TEST_CHECK(rd(CH(2U) + 0x10U) == (PACKETS(1U) | 8U) && rd(CH(2U) + 0x14U) == BUS + DATA);
	input->key(input_instance, 0xE1U, TRUE);
	input->key(input_instance, 4U, TRUE);
	input->key(input_instance, 4U, FALSE);
	TEST_CHECK(poll(1U, 0U) == (DONE | HALTED) && d[0] == 2U && d[2] == 0U);
	TEST_CHECK(rd(CH(2U) + 0x10U) == DATA1);
	TEST_CHECK(poll(1U, DATA1) == (DONE | HALTED));
	TEST_CHECK(memcmp(d, "\x02\x00\x04\x00\x00\x00\x00\x00", 8U) == 0);
	TEST_CHECK(poll(1U, 0U) == (DONE | HALTED) && d[2] == 0U);
	TEST_CHECK(poll(1U, DATA1) == (NAK | HALTED));
	control_read(ADDRESS, 0xA1U, 1U, 0x0100U, 0U, 8U, 8U);
	TEST_CHECK(d[0] == 2U && d[2] == 0U);
	setup(ADDRESS, 0x21U, 9U, 0x0200U, 0U, 1U);
	memory[DATA] = 5U;
	start(0U, (ADDRESS << 22) | 8U, DATA1 | PACKETS(1U) | 1U, DATA);
	TEST_CHECK(rd(CH(0U) + 8U) == (ACK | HALTED | DONE));
	status(ADDRESS, IN);
	control_read(ADDRESS, 0xA1U, 1U, 0x0200U, 0U, 1U, 1U);
	TEST_CHECK(d[0] == 5U);
	control_write(0x21U, 11U, 0U, 0U);
	control_read(ADDRESS, 0xA1U, 3U, 0U, 0U, 1U, 1U);
	TEST_CHECK(d[0] == 0U && poll(1U, DATA1) == (HALTED | DONE));
	control_write(0x21U, 11U, 1U, 0U);
	TEST_CHECK(poll(1U, 0U) == (HALTED | NAK));

	wr(CH(3U) + 4U, 0x8001C081U);		/* complete split, all, hub 1 port 1 */
	TEST_CHECK(rd(CH(3U) + 4U) == 0x8001C081U);
	input->pointer(input_instance, 0x1234, 32768, 5U, -2);
	TEST_CHECK(poll(2U, 0U) == (HALTED | DONE));
	TEST_CHECK(memcmp(d, "\x05\x34\x12\xff\x7f\xfe", 6U) == 0);
	TEST_CHECK(poll(2U, DATA1) == (HALTED | NAK));
	control_write(0x21U, 10U, 0x0100U, 1U);
	control_read(ADDRESS, 0xA1U, 2U, 0U, 1U, 1U, 1U);
	TEST_CHECK(d[0] == 1U);
	(void)tick(now + 3000U);
	TEST_CHECK(poll(2U, DATA1) == (HALTED | NAK));
	(void)tick(now + 1001U);
	TEST_CHECK(poll(2U, DATA1) == (HALTED | DONE) && d[5] == 0U);
}

static void test_pointer_burst(void)
{
	const uint8 *d = &memory[DATA];
	uint32 i;

	control_write(0x21U, 10U, 0U, 1U);
	for (i = 0U; i < 100U; i++) {
		input->pointer(input_instance, (sint32)i, 0, 5U, 0);
	}
	input->pointer(input_instance, 100, 0, 1U, 0);
	input->pointer(input_instance, 101, 0, 1U, 1);
	input->pointer(input_instance, 102, 0, 1U, 0);
	input->pointer(input_instance, 103, 0, 0U, 0);
	TEST_CHECK(poll(2U, 0U) == (HALTED | DONE) && d[0] == 5U && d[1] == 99U && d[5] == 0U);
	TEST_CHECK(poll(2U, DATA1) == (HALTED | DONE) && d[0] == 1U && d[1] == 100U && d[5] == 0U);
	TEST_CHECK(poll(2U, 0U) == (HALTED | DONE) && d[0] == 1U && d[1] == 101U && d[5] == 1U);
	TEST_CHECK(poll(2U, DATA1) == (HALTED | DONE) && d[0] == 1U && d[1] == 102U && d[5] == 0U);
	TEST_CHECK(poll(2U, 0U) == (HALTED | DONE) && d[0] == 0U && d[1] == 103U && d[5] == 0U);
	TEST_CHECK(poll(2U, DATA1) == (HALTED | NAK));
}

static void test_packets(void)
{
	uint32 key;
	uint32 base = CH(2U);

	/* A single report followed by NAK leaves the second packet outstanding. */
	input->key(input_instance, 4U, TRUE);
	wr(base + 12U, HALTED);
	wr(0x418U, 4U);
	wr(0x18U, CHANNEL_IRQ);
	start(2U, (ADDRESS << 22) | INTERRUPT | IN | (1U << 11) | 8U, PACKETS(2U) | 16U, DATA);
	TEST_CHECK(irq && rd(base + 8U) == (HALTED | NAK) && rd(0x414U) == 4U);
	TEST_CHECK(rd(base + 0x10U) == (DATA1 | PACKETS(1U) | 8U));
	TEST_CHECK(rd(base + 0x14U) == BUS + DATA + 8U && memory[DATA + 2U] == 4U);
	wr(base + 8U, HALTED);
	TEST_CHECK(!irq && rd(base + 8U) == NAK);
	wr(base + 12U, NAK);
	TEST_CHECK(irq);
	wr(base + 8U, NAK);
	TEST_CHECK(!irq);
	wr(0x18U, 0U);

	for (key = 5U; key <= 10U; key++) {
		input->key(input_instance, (uint8)key, TRUE);
	}
	wr(base, rd(base) | ENABLE);
	TEST_CHECK(rd(base + 8U) == (DONE | HALTED) && memory[DATA + 11U] == 5U);
	TEST_CHECK(rd(base + 0x10U) == 0U && rd(base + 0x14U) == BUS + DATA + 16U);
	for (key = 6U; key <= 10U; key++) {
		TEST_CHECK(poll(1U, (key & 1U) ? DATA1 : 0U) == (HALTED | DONE));
	}
	TEST_CHECK(memcmp(&memory[DATA], "\x02\x00\x01\x01\x01\x01\x01\x01", 8U) == 0);
	input->key(input_instance, 4U, FALSE);
	TEST_CHECK(poll(1U, DATA1) == (HALTED | DONE));
	TEST_CHECK(memcmp(&memory[DATA], "\x02\x00\x05\x06\x07\x08\x09\x0a", 8U) == 0);
}

static void test_errors(void)
{
	uint32 i;

	setup(ADDRESS, 0x80U, 6U, 0x0600U, 0U, 10U);	/* no high-speed qualifier */
	start(0U, (ADDRESS << 22) | IN | 8U, DATA1 | PACKETS(2U) | 10U, DATA);
	TEST_CHECK(rd(CH(0U) + 8U) == (HALTED | STALL));
	control_write(2U, 3U, 0U, 0x81U);
	control_read(ADDRESS, 0x82U, 0U, 0U, 0x81U, 2U, 2U);
	TEST_CHECK(memory[DATA] == 1U && poll(1U, 0U) == (HALTED | STALL));
	control_write(2U, 1U, 0U, 0x81U);
	TEST_CHECK(poll(1U, 0U) == (HALTED | NAK));
	start(4U, (ADDRESS << 22) | (2U << 18) | IN | (3U << 11) | 64U, PACKETS(1U) | 64U, DATA);
	TEST_CHECK(rd(CH(4U) + 8U) == (HALTED | STALL));	/* no bulk endpoint */
	start(4U, (ADDRESS << 22) | 8U, SETUP | PACKETS(1U) | 8U, sizeof(memory));
	TEST_CHECK(rd(CH(4U) + 8U) == (HALTED | 4U));
	for (i = 0U; i < 2U; i++) {
		start(4U, (ADDRESS << 22) | (1U << 18) | IN | 8U, PACKETS(1U) | 8U, DATA);
		TEST_CHECK(rd(CH(4U) + 8U) == (HALTED | 0x80U));
		wr(0x08U, 1U);
		start(4U, (ADDRESS << 22) | 8U, SETUP | PACKETS(1U) | 8U, REQUEST);
		TEST_CHECK(rd(CH(4U) + 8U) == (HALTED | 0x80U));
		wr(0x08U, 0x21U);
	}
	reset_port();
	TEST_CHECK(poll(1U, 0U) == (HALTED | 0x80U));
	control_read(0U, 0x80U, 8U, 0U, 0U, 1U, 1U);
	TEST_CHECK(memory[DATA] == 0U);
}

static void test_empty(void)
{
	make(FALSE);
	wr(0x08U, 0x21U);
	wr(0x18U, PORT_IRQ);
	wr(0x440U, POWER | RESET);
	wr(0x440U, POWER);
	TEST_CHECK(rd(0x440U) == POWER && !irq && tick(0U) == ATHRILL_DEVICE_NO_EVENT);
	start(0U, 8U, SETUP | PACKETS(1U) | 8U, REQUEST);
	TEST_CHECK(rd(CH(0U) + 8U) == (HALTED | 0x80U));
	model->destroy(dev);
}

static void test_instances(void)
{
	void *first;
	void *keyboard;

	make(TRUE);
	wr(0x08U, 0x21U);
	reset_port();
	enumerate();
	first = dev;
	keyboard = input_instance;
	make(TRUE);
	wr(0x08U, 0x21U);
	reset_port();
	enumerate();
	input->key(keyboard, 4U, TRUE);
	TEST_CHECK(poll(1U, 0U) == (HALTED | NAK));
	model->destroy(dev);
	dev = first;
	TEST_CHECK(poll(1U, 0U) == (HALTED | DONE) && memory[DATA + 2U] == 4U);
	model->destroy(dev);
}

static sint32 register_mmio(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	(void)size;
	token->value = address;
	if (address == USB) {
		TEST_CHECK(ops == model->mmio);
		dev = instance;
	} else {
		TEST_CHECK(ops == athrill_device_bcm2835_mailbox_model.mmio);
		*(void **)target = instance;
	}
	return 0;
}

static void unregister_mmio(void *target, AthrillDeviceMmioToken token)
{
	(void)target;
	(void)token;
}

static sint32 resolve_irq(void *target, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)target;
	line->value = spec->cells[0];
	return 0;
}

static char port[6];

static sint32 host_value(void *target, const char *name, const char **value)
{
	(void)target;
	if ((port[0] == 0) || (strcmp(name, "DEVICE_CONFIG_SCREEN_VNC_PORT") != 0)) {
		return -1;
	}
	*value = port;
	return 0;
}

static NetSocket connect_viewer(AthrillDeviceRuntime **runtime)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(target), .mmio_register = register_mmio,
		.mmio_unregister = unregister_mmio, .irq_resolve = resolve_irq, .irq_set = irq_set,
		.time_now = time_now, .time_frequency_hz = frequency, .host_value = host_value,
		.memory_read = memory_read, .memory_write = memory_write
	};
	AthrillDeviceBuildOptions options = { .dtb_path = TEST_DTB_DIR "/screen-input.dtb" };
	NetAddr address = { NET_LOOPBACK, 0U };
	NetSocket socket;
	static void *mailbox;

	TEST_CHECK(net_init() == NET_OK);
	if (net_tcp_listen(&address, 1, &socket) == NET_OK) {
		net_close(&socket);
		snprintf(port, sizeof(port), "%u", address.port);
	}
#ifndef _WIN32
	if (address.port == 0U) {
		TEST_CHECK(net_last_os_error() == EPERM || net_last_os_error() == EACCES);
	}
#endif
	dev = NULL;
	TEST_CHECK(athrill_device_build(&options, &target, &mailbox, runtime) == 0);
	TEST_CHECK(dev != NULL && mailbox != NULL);
#ifndef _WIN32
	if (address.port == 0U) {
		int pair[2];

		TEST_CHECK(socketpair(AF_UNIX, SOCK_STREAM, 0, pair) == 0);
		TEST_CHECK(mailbox_test_open_screen(mailbox, (NetSocket){ (uintptr_t)pair[1] }) == 0);
		return (NetSocket){ (uintptr_t)pair[0] };
	}
#endif
	TEST_CHECK(net_tcp_connect(&address, NET_TCP_NODELAY, &socket) == NET_OK);
	return socket;
}

static void receive(NetSocket socket, uint32 size)
{
	uint8 data[31];
	uint32 count = 0U;

	while (count < size) {
		long got;

		TEST_CHECK(net_wait_readable(socket, 1000U) == 1);
		got = net_recv(socket, data + count, size - count);
		TEST_CHECK(got > 0);
		count += (uint32)got;
	}
}

static void test_viewer(void)
{
	static const uint8 messages[] = {
		4, 1, 0, 0, 0, 0, 0xFF, 0xE1,	/* Shift */
		4, 1, 0, 0, 0, 0, 0, '!',
		4, 0, 0, 0, 0, 0, 0, '1',
		4, 1, 0, 0, 0, 0, 0, 0xE9,
		5, 10, 0, 4, 0, 1,		/* middle, wheel up */
		5, 10, 0, 4, 0, 1,
		5, 4, 0, 0, 0, 2,		/* right */
		5, 21, 0, 0, 0, 2,		/* left and right, wheel down */
		255				/* end the session */
	};
	AthrillDeviceRuntime *runtime;
	AthrillDeviceTickResult result;
	NetSocket socket = connect_viewer(&runtime);
	const uint8 *d = &memory[DATA];
	uint8 byte;

	wr(0x08U, 0x21U);
	reset_port();
	enumerate();
	control_write(0x21U, 10U, 0U, 0U);
	receive(socket, 12U);
	TEST_CHECK(net_send(socket, "RFB 003.008\n", 12U) == 12);
	receive(socket, 2U);
	TEST_CHECK(net_send(socket, "\1", 1U) == 1);
	receive(socket, 4U);
	TEST_CHECK(net_send(socket, "\1", 1U) == 1);
	receive(socket, 31U);
	TEST_CHECK(net_send(socket, messages, sizeof(messages)) == sizeof(messages));
	TEST_CHECK(net_wait_readable(socket, 1000U) == 1 && net_recv(socket, &byte, 1U) == 0);
	net_close(&socket);
	TEST_CHECK(poll(1U, 0U) == (HALTED | NAK) && poll(2U, 0U) == (HALTED | NAK));
	TEST_CHECK(athrill_device_tick(runtime, now, &result) == 0);
	TEST_CHECK(poll(1U, 0U) == (HALTED | DONE) && d[0] == 2U && d[2] == 0U);
	TEST_CHECK(poll(1U, DATA1) == (HALTED | DONE) && d[0] == 2U && d[2] == 0x1EU);
	TEST_CHECK(poll(1U, 0U) == (HALTED | DONE) && d[0] == 2U && d[2] == 0U);
	TEST_CHECK(poll(1U, DATA1) == (HALTED | DONE) && d[0] == 0U && d[2] == 0U);
	TEST_CHECK(poll(1U, 0U) == (HALTED | NAK));
	TEST_CHECK(poll(2U, 0U) == (HALTED | DONE) && memcmp(d, "\x04\xff\x7f\xff\x3f\x01", 6U) == 0);
	TEST_CHECK(poll(2U, DATA1) == (HALTED | DONE) && memcmp(d, "\x02\x00\x00\xff\x7f\x00", 6U) == 0);
	TEST_CHECK(poll(2U, 0U) == (HALTED | DONE) && d[0] == 3U && d[5] == 0xFFU);
	TEST_CHECK(poll(2U, DATA1) == (HALTED | DONE) && d[0] == 0U && d[5] == 0U);
	TEST_CHECK(poll(2U, 0U) == (HALTED | NAK));
	athrill_device_destroy(runtime);
	net_fini();
}

int main(void)
{
	make(TRUE);
	test_registers();
	test_port();
	test_frames();
	test_masks();
	enumerate();
	test_hid();
	test_pointer_burst();
	test_packets();
	test_errors();
	model->destroy(dev);
	test_empty();
	test_instances();
	test_viewer();
	printf("test_bcm2835_usb: PASS\n");
	return 0;
}
