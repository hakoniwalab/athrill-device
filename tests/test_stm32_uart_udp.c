/* SPDX-License-Identifier: MIT */
#include "net.h"
#include "stm32_uart_udp.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <time.h>
#endif

enum {
	WAIT_LIMIT_MS = 2000,
	LARGE_DATAGRAM_SIZE = 3000,
	TRUNCATED_SIZE = 2048,
	TX_SIZE = 4096,	/* the link's output buffer, as in stm32_uart_udp.c */
	QUIET_MS = 100,
	QUIET_CLOCKS = 216000	/* 1 ms at 216 MHz, the shortest quiet time */
};

static uint64 test_clock;	/* the guest clock the tests pass to poll */

static void poll_at(UartUdp *link, uint64 now);

static const char *test_name;

static void check(int passed, const char *expr, int line)
{
	if (!passed) {
		fprintf(stderr, "%s, line %d: %s (last socket OS error %d)\n",
			test_name, line, expr, net_last_os_error());
		exit(EXIT_FAILURE);
	}
}

#define CHECK(expr) check((expr), #expr, __LINE__)

static uint64_t monotonic_ms(void)
{
#ifdef _WIN32
	return GetTickCount64();
#else
	struct timespec now;
	CHECK(clock_gettime(CLOCK_MONOTONIC, &now) == 0);
	return (uint64_t)now.tv_sec * 1000U + (uint64_t)now.tv_nsec / 1000000U;
#endif
}

static NetSocket open_peer(NetAddr *addr)
{
	NetSocket peer;
	CHECK(net_udp_open(NULL, &peer) == NET_OK);
	CHECK(net_local_addr(peer, addr) == NET_OK);
	CHECK(addr->ip == NET_LOOPBACK && addr->port != 0U);
	return peer;
}

static Stm32UartLinkDestination loopback_peer(uint16_t port)
{
	return (Stm32UartLinkDestination){ { 127U, 0U, 0U, 1U }, port };
}

static Stm32UartLink udp_config(uint16_t peer_port)
{
	Stm32UartLink config = {
		.kind = STM32_UART_LINK_UDP,
		.udp_destination_count = 1U
	};
	config.udp_destinations[0] = loopback_peer(peer_port);
	return config;
}

static UartUdp *open_link(uint32 number, const Stm32UartLink *config)
{
	UartUdp *link = stm32_uart_udp_open(NULL, number, config);
	CHECK(link != NULL);
	return link;
}

static NetAddr link_addr(const UartUdp *link)
{
	int port = stm32_uart_udp_local_port(link);
	CHECK(port > 0 && port <= UINT16_MAX);
	return (NetAddr){ NET_LOOPBACK, (uint16_t)port };
}

typedef struct {
	uint8 bytes[LARGE_DATAGRAM_SIZE];
	size_t count;
} Input;

static sint32 collect_byte(void *context, uint8 data)
{
	Input *input = context;
	CHECK(input->count < sizeof(input->bytes));
	input->bytes[input->count++] = data;
	return 0;
}

static void poll_at(UartUdp *link, uint64 now)
{
	Input input = {0};

	stm32_uart_udp_poll(link, collect_byte, &input, now, QUIET_CLOCKS);
	if (now > test_clock) {
		test_clock = now;
	}
}

static void transmit(UartUdp *link, const char *data)
{
	for (; *data != '\0'; data++) {
		stm32_uart_udp_transmit(link, (uint8)*data);
	}
	poll_at(link, test_clock);	/* bytes came: wait */
	poll_at(link, test_clock + QUIET_CLOCKS);	/* quiet: flush */
}

static void expect_nothing(NetSocket peer)
{
	CHECK(net_wait_readable(peer, QUIET_MS) == -NET_ETIMEDOUT);
}

static void expect_size(NetSocket peer, size_t size, char fill)
{
	static char buffer[TX_SIZE + 1];
	NetAddr from;
	int truncated = -1;

	CHECK(net_wait_readable(peer, WAIT_LIMIT_MS) == 1);
	CHECK(net_recvfrom(peer, buffer, sizeof(buffer), &from, &truncated) == (long)size);
	CHECK(truncated == 0);
	for (size_t i = 0U; i < size; i++) {
		CHECK(buffer[i] == fill);
	}
}

static void expect_datagram(NetSocket peer, NetAddr sender, const char *data, size_t size)
{
	char buffer[32];
	NetAddr from;
	int truncated = -1;

	CHECK(net_wait_readable(peer, WAIT_LIMIT_MS) == 1);
	CHECK(net_recvfrom(peer, buffer, sizeof(buffer), &from, &truncated) == (long)size);
	CHECK(truncated == 0);
	CHECK(from.ip == sender.ip && from.port == sender.port);
	CHECK(memcmp(buffer, data, size) == 0);
	CHECK(net_wait_readable(peer, 0) == -NET_ETIMEDOUT);
}

static void expect_input(UartUdp *link, const char *data, size_t size)
{
	Input input = {0};
	uint64_t deadline = monotonic_ms() + WAIT_LIMIT_MS;

	do {
		stm32_uart_udp_poll(link, collect_byte, &input, test_clock, QUIET_CLOCKS);
		if (input.count >= size) {
			break;
		}
		net_sleep_us(1000);
	} while (monotonic_ms() < deadline);

	CHECK(input.count == size);
	CHECK(memcmp(input.bytes, data, size) == 0);
}

/* UDP-01 */
static void test_out(void)
{
	NetAddr first_addr, second_addr;
	NetSocket first = open_peer(&first_addr);
	NetSocket second = open_peer(&second_addr);
	Stm32UartLink config = udp_config(first_addr.port);
	config.udp_destinations[1] = loopback_peer(second_addr.port);
	config.udp_destination_count = 2U;
	UartUdp *link = open_link(1U, &config);
	NetAddr sender = link_addr(link);

	CHECK(stm32_uart_udp_open(link, 1U, &config) == link);
	config.udp_destinations[1] = loopback_peer(first_addr.port);
	CHECK(stm32_uart_udp_open(link, 1U, &config) == NULL);
	transmit(link, "hello");
	expect_datagram(first, sender, "hello", 5U);
	expect_datagram(second, sender, "hello", 5U);
	net_close(&second);
	net_close(&first);
	stm32_uart_udp_close(link);
}

/* UDP-02 */
static void test_in(void)
{
	NetAddr peer_addr;
	NetSocket peer = open_peer(&peer_addr);
	Stm32UartLink config = udp_config(peer_addr.port);
	UartUdp *link = open_link(2U, &config);
	NetAddr addr = link_addr(link);

	CHECK(net_sendto(peer, "abc", 3U, &addr) == 3);
	expect_input(link, "abc", 3U);
	net_close(&peer);
	stm32_uart_udp_close(link);
}

/* UDP-03 */
static void test_closed_peer(void)
{
	NetAddr peer_addr, absent_addr;
	NetSocket peer = open_peer(&peer_addr);
	NetSocket absent = open_peer(&absent_addr);
	Stm32UartLink config = udp_config(absent_addr.port);
	UartUdp *link = open_link(3U, &config);
	NetAddr addr = link_addr(link);

	/* Hold the future closed port until the link has its own ephemeral port. */
	net_close(&absent);
	transmit(link, "probe");
	CHECK(net_sendto(peer, "x", 1U, &addr) == 1);
	expect_input(link, "x", 1U);
	net_close(&peer);
	stm32_uart_udp_close(link);
}

/* UDP-04 */
static void test_one_closed_destination(void)
{
	NetAddr peer_addr, absent_addr;
	NetSocket peer = open_peer(&peer_addr);
	NetSocket absent = open_peer(&absent_addr);
	Stm32UartLink config = udp_config(absent_addr.port);
	config.udp_destinations[1] = loopback_peer(peer_addr.port);
	config.udp_destination_count = 2U;
	UartUdp *link = open_link(4U, &config);
	NetAddr sender = link_addr(link);

	net_close(&absent);
	transmit(link, "ok");
	expect_datagram(peer, sender, "ok", 2U);
	net_close(&peer);
	stm32_uart_udp_close(link);
}

/* UDP-05 */
static void test_listen_port(void)
{
	NetAddr peer_addr, listen_addr;
	NetSocket peer = open_peer(&peer_addr);
	NetSocket reservation = open_peer(&listen_addr);
	Stm32UartLink config = udp_config(peer_addr.port);
	config.udp_listen_port = listen_addr.port;

	net_close(&reservation);
	UartUdp *link = open_link(5U, &config);
	CHECK(stm32_uart_udp_local_port(link) == listen_addr.port);
	CHECK(net_sendto(peer, "listen", 6U, &listen_addr) == 6);
	expect_input(link, "listen", 6U);
	net_close(&peer);
	stm32_uart_udp_close(link);
}

/* UDP-06 */
static void test_port_taken(void)
{
	NetAddr occupied_addr;
	NetSocket occupied = open_peer(&occupied_addr);
	Stm32UartLink config = udp_config(occupied_addr.port);
	config.udp_listen_port = occupied_addr.port;

	CHECK(stm32_uart_udp_open(NULL, 6U, &config) == NULL);
	net_close(&occupied);
}

/* UDP-07 */
static void test_large_datagram(void)
{
	NetAddr peer_addr;
	NetSocket peer = open_peer(&peer_addr);
	Stm32UartLink config = udp_config(peer_addr.port);
	UartUdp *link = open_link(7U, &config);
	NetAddr addr = link_addr(link);
	char payload[LARGE_DATAGRAM_SIZE];

	memset(payload, 'a', TRUNCATED_SIZE);
	memset(payload + TRUNCATED_SIZE, 'b', sizeof(payload) - TRUNCATED_SIZE);
	CHECK(net_sendto(peer, payload, sizeof(payload), &addr) == (long)sizeof(payload));
	expect_input(link, payload, TRUNCATED_SIZE);
	CHECK(net_sendto(peer, "next", 4U, &addr) == 4);
	expect_input(link, "next", 4U);
	net_close(&peer);
	stm32_uart_udp_close(link);
}

/* UDP-08 */
static void test_grouping(void)
{
	NetAddr first_addr, second_addr;
	NetSocket first = open_peer(&first_addr);
	NetSocket second = open_peer(&second_addr);
	Stm32UartLink config = udp_config(first_addr.port);
	config.udp_destinations[1] = loopback_peer(second_addr.port);
	config.udp_destination_count = 2U;
	UartUdp *link = open_link(8U, &config);
	NetAddr sender = link_addr(link);

	/* Bytes that keep coming stay in the buffer. */
	stm32_uart_udp_transmit(link, 'a');
	stm32_uart_udp_transmit(link, 'b');
	poll_at(link, 1000000U);
	stm32_uart_udp_transmit(link, 'c');
	poll_at(link, 1000050U);
	poll_at(link, 1000050U + QUIET_CLOCKS - 1U);
	expect_nothing(first);
	expect_nothing(second);
	/* The line goes quiet: one datagram, the same at both destinations. */
	poll_at(link, 1000050U + QUIET_CLOCKS);
	expect_datagram(first, sender, "abc", 3U);
	expect_datagram(second, sender, "abc", 3U);
	poll_at(link, 2000000U);
	expect_nothing(first);
	/* A full buffer leaves at once, without a poll. */
	for (int i = 0; i < TX_SIZE; i++) {
		stm32_uart_udp_transmit(link, 'x');
	}
	expect_size(first, TX_SIZE, 'x');
	expect_size(second, TX_SIZE, 'x');
	stm32_uart_udp_transmit(link, 'y');
	poll_at(link, 3000000U);
	poll_at(link, 3000000U + QUIET_CLOCKS - 1U);
	expect_nothing(first);
	poll_at(link, 3000000U + QUIET_CLOCKS);
	expect_datagram(first, sender, "y", 1U);
	expect_datagram(second, sender, "y", 1U);
	net_close(&second);
	net_close(&first);
	stm32_uart_udp_close(link);
}

int main(void)
{
	const struct {
		const char *name;
		void (*run)(void);
	} cases[] = {
		{ "UDP-01 sends to both peers", test_out },
		{ "UDP-02 delivers bytes in order", test_in },
		{ "UDP-03 receives after sending to a closed port", test_closed_peer },
		{ "UDP-04 sends past a closed destination", test_one_closed_destination },
		{ "UDP-05 receives on a configured port", test_listen_port },
		{ "UDP-06 rejects an occupied port", test_port_taken },
		{ "UDP-07 truncates a large datagram", test_large_datagram },
		{ "UDP-08 sends a datagram when the line goes quiet", test_grouping }
	};

	test_name = "net_init";
	CHECK(net_init() == NET_OK);
	for (size_t i = 0U; i < sizeof(cases) / sizeof(cases[0]); i++) {
		test_name = cases[i].name;
		cases[i].run();
	}
	net_fini();
	puts("UDP-01 through UDP-08 passed");
	return EXIT_SUCCESS;
}
