/*
 * The Ethernet chip on SPI (src/models/w5500.c) and its cable (ethernet_link.c).
 * Expected values are worked out from WIZnet's W5500 data sheet, version 1.1.0,
 * not from running the model. The other end of the cable is a TCP client here.
 * SPDX-License-Identifier: MIT
 */
#include "ethernet_link.h"
#include "models.h"
#include "net.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define COMMON 0U
#define SOCKET(n) ((4U * (n)) + 1U)
#define TX 2U
#define RX 3U
#define POLL 100U			/* clocks: 100 us of a clock with 1 MHz */

static const AthrillDeviceModelOps *m = &athrill_device_w5500_model;
static const AthrillDeviceSpiPeripheralOps *spi;
static void *dev;
static uint64 now;
static sint32 pin = -1;
static const char *port;
static char port_text[16];
static NetSocket client;
static std_bool has_pin = TRUE;

static uint64 frequency(void *t)
{
	(void)t;
	return 1000000U;
}
static sint32 host_value(void *t, const char *key, const char **value)
{
	(void)t;
	TEST_CHECK(strcmp(key, "DEVICE_CONFIG_W5500_TCP_PORT") == 0);
	*value = port;
	return (port != NULL) ? 0 : -1;
}
static sint32 get_gpio(void *c, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)c;
	TEST_CHECK(strcmp(name, "int-gpios") == 0 && index == 0U);
	memset(line, 0, sizeof(*line));
	return has_pin ? 0 : -1;
}
static sint32 gpio_drive(void *c, AthrillDeviceGpioLine line, std_bool level)
{
	(void)c; (void)line;
	TEST_CHECK(pin != (level ? 1 : 0));	/* only changes are told */
	pin = level ? 1 : 0;
	return 0;
}
static sint32 make(void)
{
	static AthrillDeviceTargetOps target;
	static AthrillDeviceResourceOps resources;
	static AthrillDeviceNode node;
	AthrillDeviceCreateArgs create = { &target, NULL, &node };
	AthrillDeviceConnectArgs connect = { &resources, NULL };

	target.time_frequency_hz = frequency;
	target.host_value = host_value;
	resources.struct_size = sizeof(resources);
	resources.get_gpio = get_gpio;
	resources.gpio_drive = gpio_drive;
	node.path = "/spi/ethernet@0";
	TEST_CHECK(m->create(&create, &dev) == 0);
	return m->connect(dev, &connect);
}

/* A frame with the length that the chip select gives */
static void transfer(uint32 address, uint32 block, std_bool write, uint8 *data, uint32 size)
{
	uint32 i;

	spi->set_chip_select(dev, TRUE);
	TEST_CHECK(spi->exchange_byte(dev, (uint8)(address >> 8)) == 1U);
	TEST_CHECK(spi->exchange_byte(dev, (uint8)address) == 2U);
	TEST_CHECK(spi->exchange_byte(dev, (uint8)((block << 3) | (write ? 4U : 0U))) == 3U);
	for (i = 0U; i < size; i++) {
		uint8 value = spi->exchange_byte(dev, write ? data[i] : 0U);
		if (!write) {
			data[i] = value;
		}
	}
	spi->set_chip_select(dev, FALSE);
}
static uint32 rd(uint32 address, uint32 block, uint32 size)
{
	uint8 b[2] = { 0U, 0U };
	transfer(address, block, FALSE, b, size);
	return (size == 1U) ? b[0] : (((uint32)b[0] << 8) | b[1]);
}
static void wr(uint32 address, uint32 block, uint32 size, uint32 value)
{
	uint8 b[2];
	b[0] = (uint8)((size == 1U) ? value : (value >> 8));
	b[1] = (uint8)value;
	transfer(address, block, TRUE, b, size);
}
static uint64 tick(void)
{
	AthrillDeviceTickResult result;
	memset(&result, 0, sizeof(result));
	TEST_CHECK(m->tick(dev, now, &result) == 0);
	return result.next_event_interval;
}
static void poll(void)
{
	now += POLL;
	(void)tick();
}

static void test_reset_values(void)
{
	TEST_CHECK(pin == 1);
	TEST_CHECK(rd(0x39U, COMMON, 1U) == 4U && rd(0x00U, COMMON, 1U) == 0U);
	TEST_CHECK(rd(0x19U, COMMON, 2U) == 0x07D0U && rd(0x1BU, COMMON, 1U) == 8U);
	TEST_CHECK((rd(0x2EU, COMMON, 1U) & 0xB9U) == 0xB8U);		/* no cable */
	TEST_CHECK(rd(0x1EU, SOCKET(0U), 2U) == 0x0202U && rd(0x2CU, SOCKET(7U), 1U) == 0xFFU);
	TEST_CHECK(rd(0x03U, SOCKET(0U), 1U) == 0U && rd(0x20U, SOCKET(0U), 2U) == 0x800U);
	TEST_CHECK(rd(0x50U, COMMON, 1U) == 0U && rd(0x40U, SOCKET(0U), 1U) == 0U);
}

static void test_spi_frames(void)
{
	uint8 mac[6] = { 2U, 1U, 2U, 3U, 4U, 5U };
	uint8 back[6];
	uint32 i;

	transfer(0x09U, COMMON, TRUE, mac, 6U);
	transfer(0x09U, COMMON, FALSE, back, 6U);
	TEST_CHECK(memcmp(mac, back, 6U) == 0);
	/* the fixed length of two bytes: what follows is not of the frame */
	spi->set_chip_select(dev, TRUE);
	(void)spi->exchange_byte(dev, 0U);
	(void)spi->exchange_byte(dev, 9U);
	(void)spi->exchange_byte(dev, 0x06U);
	for (i = 0U; i < 4U; i++) {
		(void)spi->exchange_byte(dev, 0x77U);
	}
	spi->set_chip_select(dev, FALSE);
	TEST_CHECK(rd(0x09U, COMMON, 2U) == 0x7777U && rd(0x0BU, COMMON, 2U) == 0x0203U);
	wr(0x39U, COMMON, 1U, 9U);			/* the version cannot be written */
	TEST_CHECK(rd(0x39U, COMMON, 1U) == 4U);
	wr(0x00U, COMMON, 1U, 0x80U);			/* the software reset */
	TEST_CHECK(rd(0x09U, COMMON, 2U) == 0U && rd(0x00U, COMMON, 1U) == 0U);
	transfer(0x09U, COMMON, TRUE, mac, 6U);
}

static void open_socket(uint32 mode)
{
	wr(0x1EU, SOCKET(0U), 2U, 0x1010U);		/* 16 KB each */
	wr(0x00U, SOCKET(0U), 1U, mode);
	wr(0x01U, SOCKET(0U), 1U, 1U);
	TEST_CHECK(rd(0x01U, SOCKET(0U), 1U) == 0U && rd(0x03U, SOCKET(0U), 1U) == 0x42U);
	wr(0x18U, COMMON, 1U, 1U);
}

static void fill(uint8 *frame, uint32 size, uint8 first)
{
	uint32 i;
	for (i = 0U; i < size; i++) {
		frame[i] = (uint8)(first + (i * 7U));
	}
}

/* Each frame has its size (4 bytes, big endian) before it on the TCP connection. */
static void client_send(const uint8 *frame, uint32 size)
{
	uint8 out[4U + ETHERNET_FRAME_MAX] = { 0U, 0U, (uint8)(size >> 8), (uint8)size };
	uint32 sent = 0U;

	memcpy(&out[4], frame, size);
	while (sent < (size + 4U)) {
		long n = net_send(client, &out[sent], size + 4U - sent);
		TEST_CHECK(n > 0);
		sent += (uint32)n;
	}
}
static void client_expect(const uint8 *frame, uint32 size)
{
	uint8 in[4U + ETHERNET_FRAME_MAX];
	uint32 got = 0U;

	while (got < (size + 4U)) {
		long n = net_recv(client, &in[got], size + 4U - got);
		TEST_CHECK(n > 0);
		got += (uint32)n;
	}
	TEST_CHECK(in[0] == 0U && in[1] == 0U && in[2] == (uint8)(size >> 8) && in[3] == (uint8)size);
	TEST_CHECK(memcmp(&in[4], frame, size) == 0);
}

static void transmit(uint32 size, uint8 first)
{
	uint8 frame[ETHERNET_FRAME_MAX];
	uint32 at = rd(0x24U, SOCKET(0U), 2U);

	fill(frame, size, first);
	transfer(at, TX, TRUE, frame, size);
	wr(0x24U, SOCKET(0U), 2U, at + size);
	TEST_CHECK(rd(0x20U, SOCKET(0U), 2U) == (0x4000U - size));
	wr(0x01U, SOCKET(0U), 1U, 0x20U);
	TEST_CHECK(pin == 0 && rd(0x02U, SOCKET(0U), 1U) == 0x10U && rd(0x17U, COMMON, 1U) == 1U);
	TEST_CHECK(rd(0x20U, SOCKET(0U), 2U) == 0x4000U && rd(0x22U, SOCKET(0U), 2U) == ((at + size) & 0xFFFFU));
	wr(0x02U, SOCKET(0U), 1U, 0x10U);
	TEST_CHECK(pin == 1 && rd(0x02U, SOCKET(0U), 1U) == 0U);
}

static void wait_received(uint32 size)
{
	uint32 i;
	for (i = 0U; (i < 5000U) && (rd(0x26U, SOCKET(0U), 2U) < size); i++) {
		net_sleep_us(1000U);
		poll();
	}
	TEST_CHECK(rd(0x26U, SOCKET(0U), 2U) == size);
}
static void take(const uint8 *frame, uint32 size)
{
	uint8 in[ETHERNET_FRAME_MAX];
	uint32 at = rd(0x28U, SOCKET(0U), 2U);

	TEST_CHECK(rd(at, RX, 2U) == (size + 2U));
	transfer((at + 2U) & 0xFFFFU, RX, FALSE, in, size);
	TEST_CHECK(memcmp(in, frame, size) == 0);
	wr(0x28U, SOCKET(0U), 2U, at + 2U + size);
	wr(0x01U, SOCKET(0U), 1U, 0x40U);
}

static void test_receive(void)
{
	uint8 wanted[1514];
	uint8 other[60];
	uint8 broadcast[60];
	uint32 i;

	fill(wanted, sizeof(wanted), 3U);
	memcpy(wanted, "\x02\x01\x02\x03\x04\x05", 6U);
	fill(other, sizeof(other), 4U);			/* to another station */
	fill(broadcast, sizeof(broadcast), 5U);
	memset(broadcast, 0xFF, 6U);
	client_send(other, sizeof(other));
	client_send(wanted, sizeof(wanted));
	client_send(broadcast, sizeof(broadcast));
	wait_received(sizeof(wanted) + 2U + sizeof(broadcast) + 2U);
	TEST_CHECK(pin == 0 && rd(0x02U, SOCKET(0U), 1U) == 4U);
	wr(0x18U, COMMON, 1U, 0U);			/* masked */
	TEST_CHECK(pin == 1);
	wr(0x18U, COMMON, 1U, 1U);
	TEST_CHECK(pin == 0);
	wr(0x02U, SOCKET(0U), 1U, 4U);
	TEST_CHECK(pin == 1);
	take(wanted, sizeof(wanted));
	TEST_CHECK(rd(0x26U, SOCKET(0U), 2U) == (sizeof(broadcast) + 2U));
	take(broadcast, sizeof(broadcast));

	/* more than the buffer holds: what has no room waits in the cable */
	for (i = 0U; i < 12U; i++) {
		wanted[20] = (uint8)i;
		client_send(wanted, sizeof(wanted));
	}
	wait_received(10U * 1516U);			/* 16384 bytes have no room for one more */
	for (i = 0U; i < 12U; i++) {
		wait_received(((12U - i) > 10U) ? (10U * 1516U) : ((12U - i) * 1516U));
		wanted[20] = (uint8)i;
		take(wanted, sizeof(wanted));
	}
	TEST_CHECK(rd(0x26U, SOCKET(0U), 2U) == 0U);
}

static void test_cable(void)
{
	uint8 frame[ETHERNET_FRAME_MAX];
	NetAddr to = { NET_LOOPBACK, 0U };
	NetSocket probe;
	unsigned number = 0U;
	uint32 i;

	/* a free port */
	TEST_CHECK(net_tcp_listen(&to, 1, &probe) == NET_OK);
	net_close(&probe);
	snprintf(port_text, sizeof(port_text), "%u", (unsigned)to.port);
	port = port_text;
	TEST_CHECK(sscanf(port_text, "%u", &number) == 1);
	pin = -1;
	TEST_CHECK(make() == 0 && m->reset(dev) == 0);
	TEST_CHECK(tick() == POLL);
	TEST_CHECK((rd(0x2EU, COMMON, 1U) & 1U) == 0U);
	TEST_CHECK(net_tcp_connect(&to, NET_TCP_NODELAY, &client) == NET_OK);
	for (i = 0U; (i < 5000U) && ((rd(0x2EU, COMMON, 1U) & 1U) == 0U); i++) {
		net_sleep_us(1000U);
		poll();
	}
	TEST_CHECK((rd(0x2EU, COMMON, 1U) & 7U) == 7U);
	wr(0x09U, COMMON, 2U, 0x0201U);
	wr(0x0BU, COMMON, 2U, 0x0203U);
	wr(0x0DU, COMMON, 2U, 0x0405U);
	open_socket(0x84U);
	for (i = 0U; i < 12U; i++) {			/* past the end of the buffer */
		transmit(1514U, (uint8)i);
		fill(frame, 1514U, (uint8)i);
		client_expect(frame, 1514U);
	}
	test_receive();
	wr(0x01U, SOCKET(0U), 1U, 0x10U);
	TEST_CHECK(rd(0x03U, SOCKET(0U), 1U) == 0U);
	net_close(&client);
	m->destroy(dev);
}

int main(void)
{
	TEST_CHECK(net_init() == NET_OK);
	spi = m->spi;
	has_pin = FALSE;
	TEST_CHECK(make() != 0);
	m->destroy(dev);
	has_pin = TRUE;
	port = "70000";
	TEST_CHECK(make() != 0);
	m->destroy(dev);
	port = NULL;
	TEST_CHECK(make() == 0 && m->reset(dev) == 0);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	test_reset_values();
	test_spi_frames();
	/* TCP is not there, nor is another socket */
	wr(0x00U, SOCKET(0U), 1U, 1U);
	wr(0x01U, SOCKET(0U), 1U, 1U);
	wr(0x00U, SOCKET(1U), 1U, 4U);
	wr(0x01U, SOCKET(1U), 1U, 1U);
	TEST_CHECK(rd(0x03U, SOCKET(0U), 1U) == 0U && rd(0x03U, SOCKET(1U), 1U) == 0U);
	open_socket(4U);
	transmit(60U, 1U);				/* without a cable it is lost */
	m->destroy(dev);
	test_cable();
	printf("test_w5500: PASS\n");
	return 0;
}
