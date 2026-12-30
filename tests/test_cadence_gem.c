/*
 * The Ethernet MAC (src/models/cadence_gem.c), its PHY (ethernet_phy.c) and its cable
 * (ethernet_link.c). The test is the driver, with rings in a memory of its own, and the
 * client at the other end of the cable. Registers, descriptors and the order of the
 * steps are those of AMD's UG1087 and UG585; the check sequence is the well-known one
 * of IEEE 802.3.
 * SPDX-License-Identifier: MIT
 */
#include "ethernet_link.h"
#include "models.h"
#include "net.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define BASE 0x40100000ULL
#define FREQUENCY 100000000U
#define POLL 10000U			/* clocks in 100 us */
#define MEMORY 0x1000000000ULL		/* above 4 GiB: the upper halves matter */
#define MEMORY_SIZE 0x20000U
#define RX_RING 0x1000U
#define TX_RING 0x2000U
#define RX_DATA 0x8000U
#define TX_DATA 0x4000U
#define RX_SIZE 1536U
#define SLOTS 4U
#define USED_TX (1U << 31)
#define WRAP_TX (1U << 30)
#define LAST_TX (1U << 15)
#define RECEIVE (1U << 2)
#define TRANSMIT (1U << 3)
#define MDIO (1U << 4)
#define START (1U << 9)

static const AthrillDeviceModelOps *m = &athrill_device_cadence_gem_model;
static void *dev;
static uint64 now;
static sint32 irq_level = -1;
static uint32 batches_ended;
static uint8 memory[MEMORY_SIZE];
static char port_text[16];
static NetSocket client;

static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	(void)c; (void)name; (void)index; (void)value;
	return -1;
}
static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)c;
	*address = BASE;
	*size = 0x4000U;
	return (index == 0U) ? 0 : -1;
}
static uint64 time_frequency_hz(void *t) { (void)t; return FREQUENCY; }
static void end_batch(void *t) { (void)t; batches_ended++; }
static sint32 irq_set(void *t, AthrillDeviceIrqLine line, std_bool asserted)
{
	(void)t;
	TEST_CHECK(line.value == 6U);
	irq_level = asserted ? 1 : 0;
	return 0;
}
static std_bool in_memory(uint64 address, uint32 size)
{
	return (address >= MEMORY) && ((address - MEMORY + size) <= MEMORY_SIZE);
}
static sint32 memory_read(void *t, uint64 address, void *data, uint32 size)
{
	(void)t;
	if (!in_memory(address, size)) {
		return -1;
	}
	memcpy(data, &memory[address - MEMORY], size);
	return 0;
}
static sint32 memory_write(void *t, uint64 address, const void *data, uint32 size)
{
	(void)t;
	if (!in_memory(address, size)) {
		return -1;
	}
	memcpy(&memory[address - MEMORY], data, size);
	return 0;
}
static sint32 host_value(void *t, const char *key, const char **value)
{
	(void)t;
	TEST_CHECK(strcmp(key, "DEVICE_CONFIG_ETHERNET_TCP_PORT") == 0);
	*value = port_text;
	return 0;
}
static sint32 get_interrupt(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)c; (void)name;
	line->value = 6U;
	return (index == 0U) ? 0 : -1;
}

static uint32 rd(uint32 offset)
{
	uint64 value = 0U;
	TEST_CHECK(m->mmio->read(dev, BASE + offset, 4U, &value) == 0);
	return (uint32)value;
}
static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(m->mmio->write(dev, BASE + offset, 4U, value) == 0);
}
/* Lets the device look at its cable. */
static void poll(void)
{
	AthrillDeviceTickResult result;
	memset(&result, 0, sizeof(result));
	now += POLL;
	TEST_CHECK(m->tick(dev, now, &result) == 0);
	TEST_CHECK(result.next_event_interval == POLL);
}
static uint32 get(uint32 at)
{
	return (uint32)memory[at] | ((uint32)memory[at + 1U] << 8U) | ((uint32)memory[at + 2U] << 16U) | ((uint32)memory[at + 3U] << 24U);
}
static void put(uint32 at, uint32 value)
{
	uint32 i;
	for (i = 0U; i < 4U; i++) {
		memory[at + i] = (uint8)(value >> (8U * i));
	}
}

static uint32 phy_read(uint32 phy, uint32 number)
{
	wr(0x034U, 0x60020000U | (phy << 23U) | (number << 18U));
	TEST_CHECK((rd(0x008U) & 4U) != 0U);	/* the PHY is ready again */
	return rd(0x034U) & 0xFFFFU;
}
static void phy_write(uint32 number, uint32 value)
{
	wr(0x034U, 0x50020000U | (1U << 23U) | (number << 18U) | value);
}

static void give_rx(uint32 slot)
{
	put(RX_RING + (16U * slot) + 8U, (uint32)(MEMORY >> 32U));
	put(RX_RING + (16U * slot) + 4U, 0U);
	put(RX_RING + (16U * slot), (RX_DATA + (slot * RX_SIZE)) | ((slot == (SLOTS - 1U)) ? 2U : 0U));
}
static void give_tx(uint32 slot, uint32 at, uint32 flags)
{
	put(TX_RING + (16U * slot) + 8U, (uint32)(MEMORY >> 32U));
	put(TX_RING + (16U * slot), at);
	put(TX_RING + (16U * slot) + 4U, flags | ((slot == (SLOTS - 1U)) ? WRAP_TX : 0U));
}
/* As a driver starts the MAC. The station is 02:00:00:00:00:07. */
static void start(void)
{
	uint32 slot;

	wr(0x000U, 0U);
	wr(0x02CU, 0xFFFFFFFFU);
	wr(0x014U, 0xFFFFFFFFU);
	wr(0x020U, 0xFFFFFFFFU);
	wr(0x024U, 0xFFFFFFFFU);
	memset(memory, 0, sizeof(memory));
	for (slot = 0U; slot < SLOTS; slot++) {
		give_rx(slot);
		give_tx(slot, 0U, USED_TX);
	}
	wr(0x018U, RX_RING);
	wr(0x4D4U, (uint32)(MEMORY >> 32U));
	wr(0x01CU, TX_RING);
	wr(0x4C8U, (uint32)(MEMORY >> 32U));
	wr(0x010U, (1U << 30) | ((RX_SIZE / 64U) << 16U));
	wr(0x004U, (1U << 8) | 2U);
	wr(0x088U, 0x00000002U);
	wr(0x08CU, 0x00000700U);
	wr(0x000U, MDIO | RECEIVE | TRANSMIT);
	wr(0x028U, (1U << 1) | (1U << 2) | (1U << 7));
	TEST_CHECK(irq_level == 0);
}

static void wait_link(uint32 up)
{
	uint32 i;
	for (i = 0U; (i < 5000U) && (((phy_read(1U, 25U) >> 2U) & 1U) != up); i++) {
		net_sleep_us(1000U);
		poll();
	}
	TEST_CHECK(((phy_read(1U, 25U) >> 2U) & 1U) == up);
}
static void client_connect(void)
{
	NetAddr to = { NET_LOOPBACK, 0U };
	unsigned number = 0U;
	TEST_CHECK(sscanf(port_text, "%u", &number) == 1);
	to.port = (uint16_t)number;
	TEST_CHECK(net_tcp_connect(&to, NET_TCP_NODELAY, &client) == NET_OK);
	wait_link(1U);
}
/* A frame to `to` (6 bytes), then bytes that count up */
static void client_send(const uint8 *to, uint32 size, uint8 first)
{
	uint8 data[4U + ETHERNET_FRAME_MAX];
	uint32 sent = 0U;
	uint32 i;

	data[0] = 0U;
	data[1] = 0U;
	data[2] = (uint8)(size >> 8U);
	data[3] = (uint8)size;
	for (i = 0U; i < size; i++) {
		data[4U + i] = (i < 6U) ? to[i] : (uint8)(first + i);
	}
	while (sent < (4U + size)) {
		long result = net_send(client, &data[sent], 4U + size - sent);
		TEST_CHECK(result > 0);
		sent += (uint32)result;
	}
}
static void client_receive(uint8 *data, uint32 size)
{
	uint32 have = 0U;
	while (have < size) {
		long result;
		TEST_CHECK(net_wait_readable(client, 5000U) == 1);
		result = net_recv(client, &data[have], size - have);
		TEST_CHECK(result > 0);
		have += (uint32)result;
	}
}
static void wait_rx(uint32 slot)
{
	uint32 i;
	for (i = 0U; (i < 5000U) && ((get(RX_RING + (16U * slot)) & 1U) == 0U); i++) {
		net_sleep_us(1000U);
		poll();
	}
	TEST_CHECK((get(RX_RING + (16U * slot)) & 1U) != 0U);
}

static const uint8 station[6] = { 0x02U, 0U, 0U, 0U, 0U, 7U };
static const uint8 broadcast[6] = { 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU };
static const uint8 stranger[6] = { 0x02U, 0U, 0U, 0U, 0U, 8U };

static void test_registers(void)
{
	uint64 value;

	TEST_CHECK(rd(0x0FCU) == 0x00070109U);		/* the RP1's */
	TEST_CHECK((rd(0x284U) & 0x00300000U) == 0U);	/* no packet buffers */
	TEST_CHECK((rd(0x294U) & 0x00800000U) != 0U && (rd(0x294U) & 0xFFFFU) == 0U);	/* 64 bits, one queue */
	TEST_CHECK(rd(0x030U) == 0x3FFFFFFFU);
	TEST_CHECK(m->mmio->read(dev, BASE, 2U, &value) != 0);
	TEST_CHECK(m->mmio->read(dev, BASE + 0x4000U, 4U, &value) != 0);
}

/* A driver looks for its PHY, negotiates, and reads what came out. */
static void test_phy(void)
{
	wr(0x000U, MDIO);
	TEST_CHECK(phy_read(0U, 2U) == 0xFFFFU && phy_read(2U, 2U) == 0xFFFFU);
	TEST_CHECK(phy_read(1U, 2U) == 0x600DU && phy_read(1U, 3U) == 0x84A2U);
	TEST_CHECK((phy_read(1U, 1U) & 0x0124U) == 0x0100U);	/* no link yet */
	TEST_CHECK((phy_read(1U, 15U) & 0x2000U) != 0U);	/* 1000 Mbit/s, full duplex */
	client_connect();
	phy_write(0U, 0x8000U);
	TEST_CHECK((phy_read(1U, 0U) & 0x8000U) == 0U);	/* the reset is over */
	phy_write(9U, 0x0200U);
	phy_write(0U, 0x1200U);
	(void)phy_read(1U, 1U);				/* the link went down in between */
	TEST_CHECK((phy_read(1U, 1U) & 0x0024U) == 0x0024U);
	TEST_CHECK((phy_read(1U, 10U) & 0x0800U) != 0U);	/* the partner can do 1000, full duplex */
}

static void test_transmit(void)
{
	uint8 data[4U + 100U];
	uint32 i;
	uint32 round;

	start();
	for (i = 0U; i < 100U; i++) {
		memory[TX_DATA + i] = (uint8)(0x40U + i);
	}
	/* Two pieces go out as one frame. */
	give_tx(1U, TX_DATA + 33U, LAST_TX | 67U);
	give_tx(0U, TX_DATA, 33U);
	batches_ended = 0U;
	wr(0x000U, rd(0x000U) | START);
	TEST_CHECK(irq_level == 1 && batches_ended == 1U && rd(0x024U) == (1U << 7));
	TEST_CHECK((get(TX_RING + 4U) & USED_TX) != 0U && (get(TX_RING + 16U + 4U) & USED_TX) == 0U);
	TEST_CHECK((rd(0x014U) & (1U << 5)) != 0U && rd(0x01CU) == (TX_RING + 32U));
	client_receive(data, 4U + 100U);
	TEST_CHECK(data[0] == 0U && data[1] == 0U && data[2] == 0U && data[3] == 100U);
	for (i = 0U; i < 100U; i++) {
		TEST_CHECK(data[4U + i] == (uint8)(0x40U + i));
	}
	wr(0x024U, 1U << 7);
	TEST_CHECK(irq_level == 0);
	/* A short one is filled up to 60 bytes, and the ring goes around. */
	give_tx(1U, 0U, USED_TX);
	for (round = 0U; round < 10U; round++) {
		uint32 slot = (2U + round) % SLOTS;

		give_tx(slot, TX_DATA + round, LAST_TX | 20U);
		wr(0x000U, rd(0x000U) | START);
		client_receive(data, 4U + 60U);
		TEST_CHECK(data[3] == 60U && data[4] == (uint8)(0x40U + round) && data[4U + 19U] == (uint8)(0x53U + round));
		for (i = 20U; i < 60U; i++) {
			TEST_CHECK(data[4U + i] == 0U);
		}
	}
	TEST_CHECK(rd(0x108U) == 11U && rd(0x108U) == 0U);
}

static void test_receive(void)
{
	/* The CRC-32 over data and its own check sequence always leaves this. */
	const uint32 residue = 0xDEBB20E3U;
	uint32 crc = 0xFFFFFFFFU;
	uint32 i;
	uint32 bit;

	start();
	client_send(stranger, 60U, 1U);		/* not for this station */
	client_send(station, 1514U, 7U);
	client_send(broadcast, 14U, 9U);
	wait_rx(1U);
	TEST_CHECK(irq_level == 1 && (rd(0x024U) & 2U) != 0U && (rd(0x020U) & 2U) != 0U);
	TEST_CHECK(get(RX_RING + 4U) == ((1U << 27) | (1U << 15) | (1U << 14) | 1518U));
	TEST_CHECK(get(RX_RING + 16U + 4U) == ((1U << 31) | (1U << 15) | (1U << 14) | 64U));
	for (i = 6U; i < 1514U; i++) {
		TEST_CHECK(memory[RX_DATA + i] == (uint8)(7U + i));
	}
	for (i = 0U; i < 1518U; i++) {
		crc ^= memory[RX_DATA + i];
		for (bit = 0U; bit < 8U; bit++) {
			crc = (crc >> 1U) ^ (((crc & 1U) != 0U) ? 0xEDB88320U : 0U);
		}
	}
	TEST_CHECK(crc == residue);
	TEST_CHECK(memory[RX_DATA + 1518U] == 0U);
	TEST_CHECK(rd(0x158U) == 2U);
}

/* None is lost when the driver is slow, and the order stays. */
static void test_many_frames(void)
{
	uint32 i;

	start();
	for (i = 0U; i < 600U; i++) {
		client_send(station, 100U, (uint8)(i % 251U));	/* not in step with a queue of 256 */
	}
	for (i = 0U; i < 600U; i++) {
		uint32 slot = i % SLOTS;

		wait_rx(slot);
		TEST_CHECK(memory[RX_DATA + (slot * RX_SIZE) + 6U] == (uint8)((i % 251U) + 6U));
		give_rx(slot);
	}
	TEST_CHECK(rd(0x158U) == 600U);
}

static void test_link(void)
{
	start();
	(void)phy_read(1U, 1U);
	net_close(&client);
	wait_link(0U);
	client_connect();
	/* The status tells of the break once. */
	TEST_CHECK((phy_read(1U, 1U) & 4U) == 0U && (phy_read(1U, 1U) & 4U) != 0U);
}

int main(void)
{
	static AthrillDeviceNodeOps node_ops;
	static AthrillDeviceTargetOps target_ops;
	static AthrillDeviceResourceOps resources;
	static AthrillDeviceNode node;
	AthrillDeviceCreateArgs create_args = { &target_ops, NULL, &node };
	AthrillDeviceConnectArgs connect_args = { &resources, NULL };
	NetSocket listener;
	NetAddr address = { NET_LOOPBACK, 0U };

	node_ops.struct_size = sizeof(node_ops);
	node_ops.get_u32 = get_u32;
	node_ops.get_reg = get_reg;
	target_ops.struct_size = sizeof(target_ops);
	target_ops.time_frequency_hz = time_frequency_hz;
	target_ops.irq_set = irq_set;
	target_ops.end_batch = end_batch;
	target_ops.memory_read = memory_read;
	target_ops.memory_write = memory_write;
	target_ops.host_value = host_value;
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	node.path = "/ethernet";
	node.ops = &node_ops;

	/* a port that is free */
	TEST_CHECK(net_init() == NET_OK);
	TEST_CHECK(net_tcp_listen(&address, 1, &listener) == NET_OK);
	net_close(&listener);
	(void)snprintf(port_text, sizeof(port_text), "%u", (unsigned)address.port);
	TEST_CHECK(m->create(&create_args, &dev) == 0 && m->connect(dev, &connect_args) == 0 && m->reset(dev) == 0);
	TEST_CHECK(irq_level == 0);
	test_registers();
	test_phy();
	test_transmit();
	test_receive();
	test_many_frames();
	test_link();
	TEST_CHECK(m->reset(dev) == 0 && rd(0x000U) == 0U);
	net_close(&client);
	m->destroy(dev);
	printf("test_cadence_gem: PASS\n");
	return 0;
}
