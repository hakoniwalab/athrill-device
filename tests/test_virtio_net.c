/*
 * The network card (src/models/virtio_net.c) and its cable (ethernet_link.c).
 * The test is the driver, with queues in a memory of its own, and the client at
 * the other end of the cable. Expected values are worked out from the VIRTIO 1.2
 * specification, sections 2.7, 4.2 and 5.1, not from running the model.
 * SPDX-License-Identifier: MIT
 */
#include "ethernet_link.h"
#include "models.h"
#include "net.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define BASE 0x0A003E00ULL
#define FREQUENCY 100000000U
#define POLL 10000U			/* clocks in 100 us */
#define MEMORY 0x40000000ULL
#define MEMORY_SIZE 0x20000U
#define DESC(q) (MEMORY + 0x1000U + ((q) * 0x4000U))
#define DRIVER(q) (DESC(q) + 0x1000U)
#define DEVICE(q) (DESC(q) + 0x2000U)
#define BUFFERS (MEMORY + 0x10000U)
#define NUM 4U
#define ACKNOWLEDGE 1U
#define DRIVER_BIT 2U
#define DRIVER_OK 4U
#define FEATURES_OK 8U
#define NEEDS_RESET 64U
#define NEXT 1U
#define WRITE 2U

static const AthrillDeviceModelOps *m = &athrill_device_virtio_net_model;
static void *dev;
static uint64 now;
static sint32 irq_level = -1;
static uint8 memory[MEMORY_SIZE];
static char port_text[16];
static const char *port;
static const uint8 *mac;
static uint32 mac_size;
static std_bool always_up;
static uint64 reg_size = 0x200U;
static NetSocket client;

static sint32 get_property(void *c, const char *name, const void **data, uint32 *size)
{
	(void)c;
	if (always_up && (strcmp(name, "athrill,link-always-up") == 0)) {
		*data = NULL;
		*size = 0U;
		return 0;
	}
	if ((mac == NULL) || (strcmp(name, "local-mac-address") != 0)) {
		return -1;
	}
	*data = mac;
	*size = mac_size;
	return 0;
}
static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)c;
	*address = BASE;
	*size = reg_size;
	return (index == 0U) ? 0 : -1;
}
static const AthrillDeviceNodeOps node_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
	get_property, NULL, NULL, NULL, get_reg
};
static uint64 time_frequency_hz(void *t) { (void)t; return FREQUENCY; }
static void end_batch(void *t) { (void)t; }
static sint32 irq_set(void *t, AthrillDeviceIrqLine line, std_bool asserted)
{
	(void)t;
	TEST_CHECK(line.value == 3U);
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
	*value = port;
	return (port != NULL) ? 0 : -1;
}
static sint32 get_interrupt(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)c; (void)name;
	line->value = 3U;
	return (index == 0U) ? 0 : -1;
}

static AthrillDeviceTargetOps target_ops;
static AthrillDeviceResourceOps resources;
static AthrillDeviceNode node;

static sint32 create(void)
{
	AthrillDeviceCreateArgs args = { &target_ops, NULL, &node };
	return m->create(&args, &dev);
}
static sint32 connect_model(void)
{
	AthrillDeviceConnectArgs args = { &resources, NULL };
	return m->connect(dev, &args);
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
static uint64 tick(void)
{
	AthrillDeviceTickResult result;
	memset(&result, 0, sizeof(result));
	TEST_CHECK(m->tick(dev, now, &result) == 0);
	return result.next_event_interval;
}
/* Lets the device look at its cable. */
static void poll(void)
{
	now += POLL;
	(void)tick();
}

static uint32 get(uint64 address, uint32 size)
{
	uint32 value = 0U;
	uint32 i;
	for (i = 0U; i < size; i++) {
		value |= (uint32)memory[address - MEMORY + i] << (8U * i);
	}
	return value;
}
static void put(uint64 address, uint32 size, uint64 value)
{
	uint32 i;
	for (i = 0U; i < size; i++) {
		memory[address - MEMORY + i] = (uint8)(value >> (8U * i));
	}
}
static void descriptor(uint32 q, uint32 index, uint64 address, uint32 length, uint32 flags, uint32 next)
{
	uint64 at = DESC(q) + (16U * index);
	put(at, 8U, address);
	put(at + 8U, 4U, length);
	put(at + 12U, 2U, flags);
	put(at + 14U, 2U, next);
}
/* Makes the buffer that starts at the descriptor `head` available. */
static void offer(uint32 q, uint32 head)
{
	uint32 index = get(DRIVER(q) + 2U, 2U);
	put(DRIVER(q) + 4U + (2U * (index % NUM)), 2U, head);
	put(DRIVER(q) + 2U, 2U, index + 1U);
}
static uint32 used(uint32 q)
{
	return get(DEVICE(q) + 2U, 2U);
}

static void set_queue(uint32 q)
{
	wr(0x030U, q);
	TEST_CHECK(rd(0x034U) >= NUM && rd(0x044U) == 0U);
	wr(0x038U, NUM);
	wr(0x080U, (uint32)DESC(q));
	wr(0x084U, 0U);
	wr(0x090U, (uint32)DRIVER(q));
	wr(0x094U, 0U);
	wr(0x0A0U, (uint32)DEVICE(q));
	wr(0x0A4U, 0U);
	wr(0x044U, 1U);
	TEST_CHECK(rd(0x044U) == 1U);
}
/* As a driver starts the device (3.1.1) */
static void start(void)
{
	wr(0x070U, 0U);
	memset(memory, 0, sizeof(memory));
	wr(0x070U, ACKNOWLEDGE);
	wr(0x070U, ACKNOWLEDGE | DRIVER_BIT);
	wr(0x024U, 0U);
	wr(0x020U, (1U << 5) | (1U << 16));
	wr(0x024U, 1U);
	wr(0x020U, 1U);
	wr(0x070U, ACKNOWLEDGE | DRIVER_BIT | FEATURES_OK);
	TEST_CHECK(rd(0x070U) == (ACKNOWLEDGE | DRIVER_BIT | FEATURES_OK));
	set_queue(0U);
	set_queue(1U);
	wr(0x070U, ACKNOWLEDGE | DRIVER_BIT | FEATURES_OK | DRIVER_OK);
}

static void client_connect(void)
{
	NetAddr to = { NET_LOOPBACK, 0U };
	uint32 i;
	unsigned number = 0U;
	TEST_CHECK(sscanf(port_text, "%u", &number) == 1);
	to.port = (uint16_t)number;
	TEST_CHECK(net_tcp_connect(&to, NET_TCP_NODELAY, &client) == NET_OK);
	for (i = 0U; (i < 5000U) && ((rd(0x104U) >> 16U) != 1U); i++) {
		net_sleep_us(1000U);
		poll();
	}
	TEST_CHECK((rd(0x104U) >> 16U) == 1U);
}
static void client_disconnect(void)
{
	uint32 i;
	net_close(&client);
	for (i = 0U; (i < 5000U) && ((rd(0x104U) >> 16U) != 0U); i++) {
		net_sleep_us(1000U);
		poll();
	}
	TEST_CHECK((rd(0x104U) >> 16U) == 0U);
}
static void client_send_bytes(const uint8 *data, uint32 size)
{
	uint32 sent = 0U;
	while (sent < size) {
		long result = net_send(client, &data[sent], size - sent);
		TEST_CHECK(result > 0);
		sent += (uint32)result;
	}
}
static void client_send(uint32 size, uint8 first)
{
	uint8 data[4U + 2000U];
	uint32 i;
	data[0] = 0U;
	data[1] = 0U;
	data[2] = (uint8)(size >> 8U);
	data[3] = (uint8)size;
	for (i = 0U; i < size; i++) {
		data[4U + i] = (uint8)(first + i);
	}
	client_send_bytes(data, 4U + size);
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
static void wait_used(uint32 q, uint32 count)
{
	uint32 i;
	for (i = 0U; (i < 5000U) && (used(q) != count); i++) {
		net_sleep_us(1000U);
		poll();
	}
	TEST_CHECK(used(q) == count);
}

static void test_registers(void)
{
	static const uint8 expected[6] = { 0x02U, 0U, 0U, 0U, 0U, 1U };
	uint64 value;
	uint32 i;

	TEST_CHECK(rd(0x000U) == 0x74726976U && rd(0x004U) == 2U && rd(0x008U) == 1U);
	wr(0x014U, 0U);
	TEST_CHECK(rd(0x010U) == ((1U << 5) | (1U << 16)));
	wr(0x014U, 1U);
	TEST_CHECK(rd(0x010U) == 1U);
	wr(0x014U, 2U);
	TEST_CHECK(rd(0x010U) == 0U);
	wr(0x030U, 2U);
	TEST_CHECK(rd(0x034U) == 0U);		/* there are two queues */
	wr(0x038U, 4U);
	wr(0x044U, 1U);
	TEST_CHECK(rd(0x044U) == 0U);
	for (i = 0U; i < 6U; i++) {
		TEST_CHECK(m->mmio->read(dev, BASE + 0x100U + i, 1U, &value) == 0 && value == expected[i]);
	}
	TEST_CHECK(m->mmio->read(dev, BASE + 0x106U, 2U, &value) == 0 && value == 0U);
	TEST_CHECK(m->mmio->read(dev, BASE + 0x000U, 2U, &value) != 0);
	TEST_CHECK(m->mmio->read(dev, BASE + 0x200U, 4U, &value) != 0);
	TEST_CHECK(m->mmio->read(dev, BASE + 0x002U, 4U, &value) != 0);
	TEST_CHECK(m->mmio->write(dev, BASE + 0x100U, 1U, 0xFFU) == 0);
	TEST_CHECK(m->mmio->read(dev, BASE + 0x100U, 1U, &value) == 0 && value == 0x02U);
}

static void test_negotiation(void)
{
	wr(0x070U, 0U);
	wr(0x024U, 0U);
	wr(0x020U, 1U << 5);
	wr(0x070U, FEATURES_OK);
	TEST_CHECK((rd(0x070U) & FEATURES_OK) == 0U);	/* without VERSION_1 */
	wr(0x024U, 1U);
	wr(0x020U, 1U);
	wr(0x070U, FEATURES_OK);
	TEST_CHECK((rd(0x070U) & FEATURES_OK) != 0U);
	wr(0x024U, 0U);
	wr(0x020U, 1U << 0);
	wr(0x070U, FEATURES_OK);
	TEST_CHECK((rd(0x070U) & FEATURES_OK) == 0U);	/* checksums are not offered */
	wr(0x070U, 0U);
	wr(0x030U, 0U);
	wr(0x038U, 3U);
	wr(0x044U, 1U);
	TEST_CHECK(rd(0x044U) == 0U);			/* not a power of two */
	wr(0x038U, 512U);
	wr(0x044U, 1U);
	TEST_CHECK(rd(0x044U) == 0U);
}

/* A header and a frame in two buffers go out as one frame. */
static void test_transmit(void)
{
	uint8 data[104];
	uint32 i;

	start();
	for (i = 0U; i < 100U; i++) {
		memory[BUFFERS - MEMORY + 0x100U + i] = (uint8)(0x40U + i);
	}
	descriptor(1U, 2U, BUFFERS, 12U, NEXT, 0U);
	descriptor(1U, 0U, BUFFERS + 0x100U, 60U, NEXT, 3U);
	descriptor(1U, 3U, BUFFERS + 0x100U + 60U, 40U, 0U, 0U);
	offer(1U, 2U);
	TEST_CHECK(used(1U) == 0U);
	wr(0x050U, 1U);
	TEST_CHECK(used(1U) == 1U && get(DEVICE(1U) + 4U, 4U) == 2U);
	TEST_CHECK(irq_level == 1 && rd(0x060U) == 1U);
	wr(0x064U, 1U);
	TEST_CHECK(irq_level == 0 && rd(0x060U) == 0U);
	client_receive(data, sizeof(data));
	TEST_CHECK(data[0] == 0U && data[1] == 0U && data[2] == 0U && data[3] == 100U);
	for (i = 0U; i < 100U; i++) {
		TEST_CHECK(data[4U + i] == (uint8)(0x40U + i));
	}
	/* The driver does not want an interrupt now. The ring goes around. */
	put(DRIVER(1U), 2U, 1U);
	for (i = 0U; i < 6U; i++) {
		offer(1U, 2U);
		wr(0x050U, 1U);
		client_receive(data, sizeof(data));
	}
	TEST_CHECK(used(1U) == 7U && irq_level == 0);
	/* Nothing is written behind the used ring. */
	for (i = 0U; i < 64U; i++) {
		TEST_CHECK(memory[DEVICE(1U) - MEMORY + 4U + (8U * NUM) + i] == 0U);
	}
}

static void test_receive(void)
{
	uint32 i;

	start();
	/* A frame waits as long as there is no buffer. */
	client_send(1514U, 7U);
	client_send(60U, 9U);
	for (i = 0U; i < 50U; i++) {
		net_sleep_us(1000U);
		poll();
	}
	TEST_CHECK(used(0U) == 0U && irq_level == 0);
	descriptor(0U, 1U, BUFFERS, 12U, NEXT | WRITE, 2U);
	descriptor(0U, 2U, BUFFERS + 0x100U, 1514U, WRITE, 0U);
	offer(0U, 1U);
	wait_used(0U, 1U);
	TEST_CHECK(irq_level == 1 && rd(0x060U) == 1U);
	TEST_CHECK(get(DEVICE(0U) + 4U, 4U) == 1U && get(DEVICE(0U) + 8U, 4U) == 1526U);
	for (i = 0U; i < 12U; i++) {
		TEST_CHECK(memory[BUFFERS - MEMORY + i] == ((i == 10U) ? 1U : 0U));
	}
	for (i = 0U; i < 1514U; i++) {
		TEST_CHECK(memory[BUFFERS - MEMORY + 0x100U + i] == (uint8)(7U + i));
	}
	offer(0U, 1U);
	wait_used(0U, 2U);
	TEST_CHECK(get(DEVICE(0U) + 12U, 4U) == 1U && get(DEVICE(0U) + 16U, 4U) == 72U);
	TEST_CHECK(memory[BUFFERS - MEMORY + 0x100U] == 9U);
}

/* More frames than the queue of the cable has: none is lost, and the order stays. */
static void test_many_frames(void)
{
	uint32 i;
	uint32 taken = 0U;

	start();
	descriptor(0U, 0U, BUFFERS, 1526U, WRITE, 0U);
	for (i = 0U; i < 600U; i++) {
		client_send(100U, (uint8)(i % 251U));	/* not in step with a queue of 256 */
	}
	for (i = 0U; i < 600U; i++) {
		offer(0U, 0U);
		taken++;
		wait_used(0U, taken);
		TEST_CHECK(memory[BUFFERS - MEMORY + 12U] == (uint8)(i % 251U));
	}
}

/* Frames that came before the driver was there are lost. */
static void test_not_ready(void)
{
	uint32 i;

	wr(0x070U, 0U);
	client_send(60U, 1U);
	for (i = 0U; i < 50U; i++) {
		net_sleep_us(1000U);
		poll();
	}
	start();
	descriptor(0U, 0U, BUFFERS, 1526U, WRITE, 0U);
	offer(0U, 0U);
	client_send(60U, 2U);
	wait_used(0U, 1U);
	TEST_CHECK(memory[BUFFERS - MEMORY + 12U] == 2U);
}

static void expect_need_of_reset(uint32 q)
{
	uint32 i;

	offer(q, 0U);
	if (q == 1U) {
		wr(0x050U, 1U);
	} else {
		client_send(60U, 3U);
	}
	for (i = 0U; (i < 5000U) && ((rd(0x070U) & NEEDS_RESET) == 0U); i++) {
		net_sleep_us(1000U);
		poll();
	}
	TEST_CHECK((rd(0x070U) & NEEDS_RESET) != 0U && (rd(0x060U) & 2U) != 0U && used(q) == 0U);
	/* Only a reset ends it. */
	wr(0x070U, ACKNOWLEDGE | DRIVER_BIT | FEATURES_OK | DRIVER_OK);
	TEST_CHECK((rd(0x070U) & NEEDS_RESET) != 0U);
}
static void test_wrong_buffers(void)
{
	start();
	descriptor(1U, 0U, BUFFERS, 100U, NEXT, 0U);		/* a circle */
	expect_need_of_reset(1U);
	start();
	descriptor(1U, 0U, BUFFERS, 100U, WRITE, 0U);
	expect_need_of_reset(1U);
	start();
	descriptor(1U, 0U, BUFFERS, 100U, 4U, 0U);		/* indirect */
	expect_need_of_reset(1U);
	start();
	descriptor(1U, 0U, 0x1000U, 100U, 0U, 0U);		/* no memory */
	expect_need_of_reset(1U);
	start();
	descriptor(1U, 0U, BUFFERS, 11U, 0U, 0U);
	expect_need_of_reset(1U);
	start();
	descriptor(1U, 0U, BUFFERS, 100U, NEXT, NUM);
	expect_need_of_reset(1U);
	start();
	descriptor(0U, 0U, BUFFERS, 71U, WRITE, 0U);		/* one byte too small */
	expect_need_of_reset(0U);
	start();
	descriptor(0U, 0U, BUFFERS, 1526U, 0U, 0U);
	expect_need_of_reset(0U);
	start();
}

static void test_link(void)
{
	uint32 generation;
	static const uint8 too_long[4] = { 0U, 0U, 0x05U, 0xEFU };	/* 1519 */
	uint32 i;

	start();
	generation = rd(0x0FCU);
	client_disconnect();
	TEST_CHECK(rd(0x060U) == 2U && irq_level == 1 && rd(0x0FCU) != generation);
	wr(0x064U, 2U);
	TEST_CHECK(irq_level == 0);
	/* Transmitting works without a client, too. */
	descriptor(1U, 0U, BUFFERS, 100U, 0U, 0U);
	offer(1U, 0U);
	wr(0x050U, 1U);
	TEST_CHECK(used(1U) == 1U);
	wr(0x064U, 1U);
	client_connect();
	TEST_CHECK(rd(0x060U) == 2U);
	client_send_bytes(too_long, sizeof(too_long));
	for (i = 0U; (i < 5000U) && ((rd(0x104U) >> 16U) != 0U); i++) {
		net_sleep_us(1000U);
		poll();
	}
	TEST_CHECK((rd(0x104U) >> 16U) == 0U);
	net_close(&client);
	client_connect();
}

static void test_without_cable(void)
{
	port = NULL;
	TEST_CHECK(create() == 0 && connect_model() == 0 && m->reset(dev) == 0);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK((rd(0x104U) >> 16U) == 0U);
	start();
	descriptor(1U, 0U, BUFFERS, 100U, 0U, 0U);
	offer(1U, 0U);
	wr(0x050U, 1U);
	TEST_CHECK(used(1U) == 1U);
	m->destroy(dev);
}

/* The link is up before a client comes and after it has left, and the driver is not told. */
static void test_always_up(void)
{
	uint32 generation;
	uint32 i;

	always_up = TRUE;
	TEST_CHECK(create() == 0 && connect_model() == 0 && m->reset(dev) == 0);
	TEST_CHECK((rd(0x104U) >> 16U) == 1U);
	start();
	generation = rd(0x0FCU);
	poll();
	client_connect();
	client_send(60U, 9U);
	descriptor(0U, 1U, BUFFERS, 1526U, WRITE, 0U);
	offer(0U, 1U);
	wait_used(0U, 1U);
	TEST_CHECK(rd(0x060U) == 1U && memory[BUFFERS - MEMORY + 12U] == 9U);
	wr(0x064U, 1U);
	net_close(&client);
	for (i = 0U; i < 50U; i++) {
		net_sleep_us(1000U);
		poll();
	}
	TEST_CHECK((rd(0x104U) >> 16U) == 1U && rd(0x0FCU) == generation && rd(0x060U) == 0U);
	m->destroy(dev);
	always_up = FALSE;
}

static void test_settings(void)
{
	static const uint8 own[6] = { 0x02U, 0x11U, 0x22U, 0x33U, 0x44U, 0x55U };
	static const uint8 group[6] = { 0x01U, 0U, 0U, 0U, 0U, 1U };
	static const char *const wrong[] = { "", "0", "65536", "12x", "x" };
	uint32 i;

	reg_size = 0x100U;
	TEST_CHECK(create() == -1);
	reg_size = 0x200U;
	mac = group;
	mac_size = 6U;
	TEST_CHECK(create() == -1);
	mac = own;
	mac_size = 5U;
	TEST_CHECK(create() == -1);
	mac_size = 6U;
	TEST_CHECK(create() == 0);
	TEST_CHECK(rd(0x100U) == 0x33221102U && (rd(0x104U) & 0xFFFFU) == 0x5544U);
	for (i = 0U; i < (sizeof(wrong) / sizeof(wrong[0])); i++) {
		port = wrong[i];
		TEST_CHECK(connect_model() == -1);
	}
	m->destroy(dev);
	mac = NULL;
}

int main(void)
{
	NetSocket listener;
	NetAddr address = { NET_LOOPBACK, 0U };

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
	port = port_text;
	TEST_CHECK(create() == 0 && connect_model() == 0 && m->reset(dev) == 0);
	TEST_CHECK(irq_level == 0 && tick() == POLL);
	test_registers();
	test_negotiation();
	client_connect();
	test_transmit();
	test_receive();
	test_many_frames();
	test_not_ready();
	test_wrong_buffers();
	test_link();
	TEST_CHECK(m->reset(dev) == 0 && rd(0x070U) == 0U);
	net_close(&client);
	m->destroy(dev);
	test_always_up();
	test_without_cable();
	test_settings();
	printf("test_virtio_net: PASS\n");
	return 0;
}
