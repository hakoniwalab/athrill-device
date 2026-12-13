/* SPDX-License-Identifier: MIT */
#include "net.h"
#include "net_test.h"

#include <errno.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

enum {
	WAIT_SLICE_MS = 100,
	WAIT_LIMIT_MS = 2000
};

static const char *test_name;
static const NetAddr loopback = { NET_LOOPBACK, 0 };
static const char oversized_datagram[70000];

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
	return (uint64_t)now.tv_sec * 1000u + (uint64_t)now.tv_nsec / 1000000u;
#endif
}

static uint32_t remaining_ms(uint64_t deadline)
{
	uint64_t now = monotonic_ms();
	return now < deadline ? (uint32_t)(deadline - now) : 0;
}

static void expect_readable(NetSocket s)
{
	uint64_t deadline = monotonic_ms() + WAIT_LIMIT_MS;
	uint32_t remaining = remaining_ms(deadline);
	while (remaining != 0) {
		uint32_t slice = remaining < WAIT_SLICE_MS ? remaining : WAIT_SLICE_MS;
		int result = net_wait_readable(s, slice);
		if (result == 1) {
			return;
		}
		CHECK(result == -NET_ETIMEDOUT);
		remaining = remaining_ms(deadline);
	}
	CHECK(remaining != 0);
}

static NetSocket open_udp(NetAddr *addr)
{
	*addr = loopback;
	NetSocket s;
	CHECK(net_udp_open(addr, &s) == NET_OK);
	CHECK(addr->ip == NET_LOOPBACK && addr->port != 0);
	return s;
}

static void expect_datagram(NetSocket receiver, const NetAddr *sender,
	const char *expected, size_t size)
{
	char buffer[32];
	NetAddr from;
	int truncated = -1;
	CHECK(size <= sizeof(buffer));
	expect_readable(receiver);
	CHECK(net_recvfrom(receiver, buffer, sizeof(buffer), &from, &truncated) == (long)size);
	CHECK(truncated == 0);
	CHECK(from.ip == sender->ip && from.port == sender->port);
	CHECK(memcmp(buffer, expected, size) == 0);
}

/* NET-01 */
static void test_udp_closed_port(void)
{
	NetAddr a;
	NetAddr closed;
	NetSocket receiver = open_udp(&a);
	NetSocket temporary = open_udp(&closed);
	net_close(&temporary);
	CHECK(net_sendto(receiver, "x", 1, &closed) == 1);
	CHECK(net_wait_readable(receiver, 300) == -NET_ETIMEDOUT);

	NetAddr b;
	NetSocket sender = open_udp(&b);
	CHECK(net_sendto(sender, "y", 1, &a) == 1);
	expect_datagram(receiver, &b, "y", 1);
	net_close(&sender);
	net_close(&receiver);
}

/* NET-02 */
static void test_udp_duplicate(void)
{
	NetAddr a;
	NetSocket receiver = open_udp(&a);
	NetAddr duplicate = a;
	NetSocket other;
	CHECK(net_udp_open(&duplicate, &other) == -NET_EADDRINUSE);
	CHECK(!net_socket_valid(other));

	NetAddr b;
	NetSocket sender = open_udp(&b);
	CHECK(net_sendto(sender, "x", 1, &a) == 1);
	expect_datagram(receiver, &b, "x", 1);
	net_close(&sender);
	net_close(&receiver);
}

/* NET-03 */
static void test_udp_wildcard(void)
{
	NetAddr a;
	NetSocket first = open_udp(&a);
	NetAddr any = { NET_ANY, a.port };
	NetSocket second;
	CHECK(net_udp_open(&any, &second) == -NET_EADDRINUSE);
	CHECK(!net_socket_valid(second));
	net_close(&first);
}

/* NET-04 */
static void test_tcp_duplicate(void)
{
	NetAddr a = loopback;
	NetSocket listener;
	NetSocket second;
	CHECK(net_tcp_listen(&a, 1, &listener) == NET_OK);
	CHECK(a.port != 0);
	NetAddr duplicate = a;
	CHECK(net_tcp_listen(&duplicate, 1, &second) == -NET_EADDRINUSE);
	CHECK(!net_socket_valid(second));
	net_close(&listener);
}

typedef struct {
	NetSocket listener;
	NetSocket client;
	NetSocket server;
	NetAddr addr;
} TcpPair;

static TcpPair connect_loopback(unsigned flags)
{
	TcpPair pair;
	pair.addr = loopback;
	CHECK(net_tcp_listen(&pair.addr, 1, &pair.listener) == NET_OK);
	CHECK(pair.addr.port != 0);
	CHECK(net_tcp_connect(&pair.addr, flags, &pair.client) == NET_OK);
	expect_readable(pair.listener);
	CHECK(net_accept(pair.listener, flags, &pair.server) == NET_OK);
	return pair;
}

static void close_pair(TcpPair *pair)
{
	net_close(&pair->client);
	net_close(&pair->server);
	net_close(&pair->listener);
}

/* NET-05 */
static void test_tcp_rebind(void)
{
	TcpPair pair = connect_loopback(0);
	char byte;
	CHECK(net_send(pair.client, "a", 1) == 1);
	expect_readable(pair.server);
	CHECK(net_recv(pair.server, &byte, 1) == 1 && byte == 'a');
	CHECK(net_send(pair.server, "b", 1) == 1);
	expect_readable(pair.client);
	CHECK(net_recv(pair.client, &byte, 1) == 1 && byte == 'b');

	net_close(&pair.server);
	expect_readable(pair.client);
	CHECK(net_recv(pair.client, &byte, 1) == 0);
	net_close(&pair.client);
	net_close(&pair.listener);

	CHECK(net_tcp_listen(&pair.addr, 1, &pair.listener) == NET_OK);
	net_close(&pair.listener);
}

/* NET-06 */
static void test_udp_truncation(void)
{
	NetAddr a;
	NetAddr b;
	NetSocket receiver = open_udp(&a);
	NetSocket sender = open_udp(&b);
	char payload[2000];
	char buffer[1024];
	memset(payload, 'x', sizeof(payload));
	CHECK(net_sendto(sender, payload, sizeof(payload), &a) == (long)sizeof(payload));
	expect_readable(receiver);
	int truncated = 0;
	CHECK(net_recvfrom(receiver, buffer, sizeof(buffer), NULL, &truncated) == (long)sizeof(buffer));
	CHECK(truncated == 1);
	CHECK(memcmp(buffer, payload, sizeof(buffer)) == 0);

	CHECK(net_sendto(sender, "next", 4, &a) == 4);
	expect_readable(receiver);
	CHECK(net_recvfrom(receiver, buffer, sizeof(buffer), NULL, &truncated) == 4);
	CHECK(truncated == 0);
	CHECK(memcmp(buffer, "next", 4) == 0);
	net_close(&sender);
	net_close(&receiver);
}

/* NET-07 */
static void test_udp_oversize(void)
{
	NetAddr a;
	NetSocket s = open_udp(&a);
	CHECK(net_sendto(s, oversized_datagram, sizeof(oversized_datagram), &a) == -NET_EMSGSIZE);
	net_close(&s);
}

#ifdef _WIN32
/* The Windows pthread shim supplies threads and mutexes. Use their native
 * condition variable and join counterparts here for test synchronization. */
typedef CONDITION_VARIABLE TestCondition;
typedef uint64_t TestDeadline;
#define TEST_CONDITION_INITIALIZER CONDITION_VARIABLE_INIT

static TestDeadline condition_deadline(void)
{
	return monotonic_ms() + WAIT_LIMIT_MS;
}

static void wait_condition(TestCondition *cond, pthread_mutex_t *mutex, const TestDeadline *deadline)
{
	DWORD remaining = remaining_ms(*deadline);
	CHECK(SleepConditionVariableSRW(cond, mutex, remaining, 0));
}

static void signal_condition(TestCondition *cond)
{
	WakeConditionVariable(cond);
}

static void join_thread(pthread_t thread)
{
	CHECK(WaitForSingleObject(thread, WAIT_LIMIT_MS) == WAIT_OBJECT_0);
	CHECK(CloseHandle(thread));
}
#else
typedef pthread_cond_t TestCondition;
typedef struct timespec TestDeadline;
#define TEST_CONDITION_INITIALIZER PTHREAD_COND_INITIALIZER

static TestDeadline condition_deadline(void)
{
	struct timespec deadline;
	CHECK(clock_gettime(CLOCK_REALTIME, &deadline) == 0);
	deadline.tv_sec += WAIT_LIMIT_MS / 1000;
	return deadline;
}

static void wait_condition(TestCondition *cond, pthread_mutex_t *mutex, const TestDeadline *deadline)
{
	CHECK(pthread_cond_timedwait(cond, mutex, deadline) == 0);
}

static void signal_condition(TestCondition *cond)
{
	CHECK(pthread_cond_signal(cond) == 0);
}

static void join_thread(pthread_t thread)
{
	CHECK(pthread_join(thread, NULL) == 0);
}
#endif

typedef struct {
	NetSocket socket;
	pthread_mutex_t mutex;
	TestCondition changed;
	int waiting;
	int stop;
	int done;
} Waiter;

static void *wait_until_stopped(void *arg)
{
	Waiter *waiter = arg;
	CHECK(pthread_mutex_lock(&waiter->mutex) == 0);
	waiter->waiting = 1;
	signal_condition(&waiter->changed);
	do {
		CHECK(pthread_mutex_unlock(&waiter->mutex) == 0);
		CHECK(net_wait_readable(waiter->socket, WAIT_SLICE_MS) == -NET_ETIMEDOUT);
		CHECK(pthread_mutex_lock(&waiter->mutex) == 0);
	} while (!waiter->stop);
	waiter->done = 1;
	signal_condition(&waiter->changed);
	CHECK(pthread_mutex_unlock(&waiter->mutex) == 0);
	return NULL;
}

static void expect_bounded_stop(NetSocket s)
{
	Waiter waiter = {
		.socket = s,
		.mutex = PTHREAD_MUTEX_INITIALIZER,
		.changed = TEST_CONDITION_INITIALIZER
	};
	pthread_t thread;
	CHECK(pthread_create(&thread, NULL, wait_until_stopped, &waiter) == 0);
	CHECK(pthread_mutex_lock(&waiter.mutex) == 0);
	TestDeadline deadline = condition_deadline();
	while (!waiter.waiting) {
		wait_condition(&waiter.changed, &waiter.mutex, &deadline);
	}

	uint64_t stop_deadline = monotonic_ms() + WAIT_LIMIT_MS;
	deadline = condition_deadline();
	waiter.stop = 1;
	while (!waiter.done) {
		wait_condition(&waiter.changed, &waiter.mutex, &deadline);
	}
	CHECK(pthread_mutex_unlock(&waiter.mutex) == 0);
	join_thread(thread);
	CHECK(remaining_ms(stop_deadline) != 0);
#ifndef _WIN32
	CHECK(pthread_cond_destroy(&waiter.changed) == 0);
	CHECK(pthread_mutex_destroy(&waiter.mutex) == 0);
#endif
}

/* NET-08 */
static void test_stop_udp_wait(void)
{
	NetAddr a;
	NetSocket s = open_udp(&a);
	expect_bounded_stop(s);
	net_close(&s);
}

/* NET-09 */
static void test_stop_tcp_wait(void)
{
	NetSocket listener;
	CHECK(net_tcp_listen(NULL, 1, &listener) == NET_OK);
	expect_bounded_stop(listener);
	net_close(&listener);
}

/* NET-10 */
static void test_tcp_send_after_close(void)
{
	TcpPair pair = connect_loopback(0);
	CHECK(net_send(pair.server, "x", 1) == 1);
	expect_readable(pair.client);
	net_close(&pair.client);

	char byte;
	expect_readable(pair.server);
	CHECK(net_recv(pair.server, &byte, 1) <= 0);
	uint64_t deadline = monotonic_ms() + WAIT_LIMIT_MS;
	long sent;
	do {
		sent = net_send(pair.server, "y", 1);
	} while (sent >= 0 && remaining_ms(deadline) != 0);
	CHECK(sent < 0 && remaining_ms(deadline) != 0);
	close_pair(&pair);
}

/* NET-11 */
static void test_tcp_eof(void)
{
	TcpPair pair = connect_loopback(0);
	net_close(&pair.client);
	expect_readable(pair.server);
	char byte;
	CHECK(net_recv(pair.server, &byte, 1) == 0);
	close_pair(&pair);
}

/* NET-12 */
static void test_tcp_nodelay(void)
{
	TcpPair pair = connect_loopback(NET_TCP_NODELAY);
	CHECK(net_test_get_nodelay(pair.server) == 1);
	CHECK(net_test_get_nodelay(pair.client) == 1);
	close_pair(&pair);
}

/* NET-13 */
static void test_numeric_address(void)
{
	NetAddr a;
	CHECK(net_addr_parse("localhost", 5760, &a) == -NET_EINVAL);
	CHECK(net_addr_parse("127.0.0.1", 5760, &a) == NET_OK);
	CHECK(a.ip == NET_LOOPBACK && a.port == 5760);
	char text[32];
	net_addr_format(&a, text, sizeof(text));
	CHECK(strcmp(text, "127.0.0.1:5760") == 0);
	CHECK(net_addr_parse("1.2.3", 5760, &a) == -NET_EINVAL);
}

/* NET-14 runs first and net_fini runs once all cases have completed. */
static void test_repeated_init(void)
{
	CHECK(net_init() == NET_OK);
	CHECK(net_init() == NET_OK);
	CHECK(net_init() == NET_OK);

	NetSocket s;
	CHECK(net_udp_open(NULL, &s) == NET_OK);
	NetAddr a;
	CHECK(net_local_addr(s, &a) == NET_OK);
	CHECK(a.ip == NET_LOOPBACK && a.port != 0);
	CHECK(net_set_rcvbuf(s, 256 * 1024) == NET_OK);
	CHECK(net_sendto(s, "x", 1, &a) == 1);
	expect_datagram(s, &a, "x", 1);
	net_close(&s);
	CHECK(!net_socket_valid(s));
	net_close(&s);
}

typedef struct {
	NetSocket socket;
	NetAddr addr;
	int os_error;
} ThreadError;

static void *cause_thread_error(void *arg)
{
	ThreadError *failure = arg;
	CHECK(net_last_os_error() == 0);
	CHECK(net_sendto(failure->socket, oversized_datagram, sizeof(oversized_datagram),
		&failure->addr) == -NET_EMSGSIZE);
	failure->os_error = net_last_os_error();
	return NULL;
}

/* NET-15 */
static void test_error_reporting(void)
{
	for (int error = NET_OK; error <= NET_EOTHER; ++error) {
		const char *text = net_strerror(-error);
		CHECK(text != NULL && *text != '\0');
	}

	ThreadError failure;
	failure.socket = open_udp(&failure.addr);
	NetAddr duplicate = failure.addr;
	NetSocket second;
	CHECK(net_udp_open(&duplicate, &second) == -NET_EADDRINUSE);
	int main_error = net_last_os_error();
	CHECK(main_error != 0);

	pthread_t thread;
	CHECK(pthread_create(&thread, NULL, cause_thread_error, &failure) == 0);
	join_thread(thread);
	CHECK(failure.os_error != 0 && failure.os_error != main_error);
	CHECK(net_last_os_error() == main_error);
	CHECK(net_local_addr(failure.socket, &duplicate) == NET_OK);
	CHECK(net_last_os_error() == main_error);
	net_close(&failure.socket);
}

int main(void)
{
	const struct {
		const char *name;
		void (*run)(void);
	} cases[] = {
		{ "NET-14 repeated initialization", test_repeated_init },
		{ "NET-01 UDP after sending to a closed port", test_udp_closed_port },
		{ "NET-02 duplicate UDP bind", test_udp_duplicate },
		{ "NET-03 conflicting wildcard bind", test_udp_wildcard },
		{ "NET-04 duplicate TCP listen", test_tcp_duplicate },
		{ "NET-05 TCP rebind", test_tcp_rebind },
		{ "NET-06 truncated UDP datagram", test_udp_truncation },
		{ "NET-07 oversized UDP datagram", test_udp_oversize },
		{ "NET-08 bounded UDP wait", test_stop_udp_wait },
		{ "NET-09 bounded TCP accept wait", test_stop_tcp_wait },
		{ "NET-10 TCP send after peer close", test_tcp_send_after_close },
		{ "NET-11 TCP end of stream", test_tcp_eof },
		{ "NET-12 TCP_NODELAY", test_tcp_nodelay },
		{ "NET-13 numeric address parsing", test_numeric_address },
		{ "NET-15 per-thread error reporting", test_error_reporting }
	};
	for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
		test_name = cases[i].name;
		cases[i].run();
	}
	net_fini();
	puts("NET-01 through NET-15 passed");
	return EXIT_SUCCESS;
}
