/*
 * A client for the screen server. Wire values follow RFC 6143, with
 * the guest pixels and their order from the mailbox property interface.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "screen_input.h"
#include "net.h"
#include "test_check.h"

#include <stdatomic.h>
#include <string.h>
#include <time.h>

#ifdef _WIN32
#include <windows.h>
#else
#include <errno.h>
#include <sys/socket.h>
#endif

static ScreenVnc *screen;
static NetSocket client;
static NetAddr address = { NET_LOOPBACK, 0U };
static uint8 ram[128];
static uint32 reads;
static uint64 last_picture;
static atomic_int events;
static ScreenFrame frame = {
	.width = 3U, .height = 3U, .virtual_width = 4U, .virtual_height = 4U,
	.depth = 32U, .order = 1U, .alpha = 2U, .pitch = 16U, .x = 1U, .y = 1U, .address = 0x1000U
};

static uint64 milliseconds(void)
{
#ifdef _WIN32
	return GetTickCount64();
#else
	struct timespec now;

	TEST_CHECK(clock_gettime(CLOCK_MONOTONIC, &now) == 0);
	return (uint64)now.tv_sec * 1000U + (uint64)now.tv_nsec / 1000000U;
#endif
}

static sint32 read_memory(void *target, uint64 at, void *data, uint32 size)
{
	(void)target;
	TEST_CHECK(at >= 0x1000U && at + size <= 0x1000U + sizeof(ram));
	if ((reads % 3U) == 0U) {
		uint64 now = milliseconds();

		TEST_CHECK((reads == 0U) || (now - last_picture >= 49U));
		last_picture = now;
	}
	reads++;
	memcpy(data, &ram[at - 0x1000U], size);
	return 0;
}

static void tick(void)
{
	static const AthrillDeviceTargetOps ops = { .memory_read = read_memory };

	screen_vnc_tick(screen, &frame, &ops, NULL);
}

static void input(void *context, const ScreenEvent *event)
{
	(void)context;
	if (event == NULL) {
		return;
	}
	if (event->key) {
		TEST_CHECK(event->keysym == 0xFF0DU && event->down);
	} else {
		TEST_CHECK(event->buttons == 5U && event->x == 2U && event->y == 1U);
	}
	atomic_fetch_add(&events, 1);
}

static void send_data(const void *data, uint32 size)
{
	const uint8 *p = data;

	while (size != 0U) {
		long sent = net_send(client, p, size);

		TEST_CHECK(sent > 0);
		size -= (uint32)sent;
		p += sent;
	}
}

static void expect(const void *expected, uint32 size)
{
	uint8 data[128];
	uint32 have = 0U;
	uint32 waits = 0U;

	TEST_CHECK(size <= sizeof(data));
	while (have < size) {
		long got;
		int ready;

		tick();
		ready = net_wait_readable(client, 2U);
		if (ready == -NET_ETIMEDOUT) {
			TEST_CHECK(++waits < 1000U);
			continue;
		}
		TEST_CHECK(ready == 1);
		got = net_recv(client, &data[have], size - have);
		TEST_CHECK(got > 0);
		have += (uint32)got;
	}
	TEST_CHECK(memcmp(data, expected, size) == 0);
}

static void connect_client(void)
{
	static const uint8 init[] = {
		0U, 3U, 0U, 3U, 32U, 24U, 0U, 1U,
		0U, 255U, 0U, 255U, 0U, 255U, 16U, 8U, 0U, 0U, 0U, 0U,
		0U, 0U, 0U, 7U, 'A', 't', 'h', 'r', 'i', 'l', 'l'
	};

#ifndef _WIN32
	if (address.port == 0U) {
		int sockets[2];

		screen_vnc_close(screen);
		TEST_CHECK(socketpair(AF_UNIX, SOCK_STREAM, 0, sockets) == 0);
		client.h = (uintptr_t)sockets[0];
		screen = screen_vnc_test_open((NetSocket){ (uintptr_t)sockets[1] }, 3U, 3U, input, NULL);
		TEST_CHECK(screen != NULL);
	} else
#endif
	{
		TEST_CHECK(net_tcp_connect(&address, NET_TCP_NODELAY, &client) == NET_OK);
	}
	expect("RFB 003.008\n", 12U);
	send_data("RFB 003.", 8U);
	send_data("008\n", 4U);
	expect("\1\1", 2U);
	send_data("\1", 1U);
	expect("\0\0\0\0", 4U);
	send_data("\1", 1U);
	expect(init, sizeof(init));
}

static void request(uint8 incremental, uint8 x, uint8 y, uint8 width, uint8 height)
{
	uint8 data[] = { 3U, incremental, 0U, x, 0U, y, 0U, width, 0U, height };

	send_data(data, sizeof(data));
}

static void rectangle(uint8 x, uint8 y, uint8 width, uint8 height)
{
	uint8 header[] = { 0U, 0U, 0U, 1U, 0U, x, 0U, y, 0U, width, 0U, height, 0U, 0U, 0U, 0U };

	expect(header, sizeof(header));
}

static void test_first_picture(void)
{
	static const uint8 messages[] = {
		2U, 0U, 0U, 2U, 0U, 0U, 0U, 1U, 0U, 0U, 0U, 0U,
		6U, 0U, 0U, 0U, 0U, 0U, 0U, 3U, 'a', 'b', 'c',
		4U, 1U, 0U, 0U, 0U, 0U, 255U, 13U,
		5U, 5U, 0U, 2U, 0U, 1U
	};
	static const uint8 pixels[] = {
		0U, 0U, 255U, 0U, 0U, 255U, 0U, 0U, 255U, 0U, 0U, 0U,
		0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U,
		0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U
	};

	ram[20] = 255U;
	ram[25] = 255U;
	ram[30] = 255U;
	send_data(messages, sizeof(messages));
	TEST_CHECK(net_wait_readable(client, 70U) == -NET_ETIMEDOUT);
	tick();
	TEST_CHECK(reads == 0U);
	request(0U, 0U, 0U, 3U, 3U);
	rectangle(0U, 0U, 3U, 3U);
	expect(pixels, sizeof(pixels));
	TEST_CHECK(atomic_load(&events) == 2 && reads == 3U);
}

static void test_changes(void)
{
	static const uint8 row[] = { 0U, 0U, 0U, 0U, 51U, 34U, 17U, 0U, 0U, 0U, 0U, 0U };
	uint32 i;

	request(1U, 0U, 0U, 3U, 3U);
	for (i = 0U; i < 1000U && reads == 3U; i++) {
		tick();
		net_sleep_us(1000U);
	}
	TEST_CHECK(reads == 6U);
	TEST_CHECK(net_wait_readable(client, 15U) == -NET_ETIMEDOUT);
	ram[40] = 17U;
	ram[41] = 34U;
	ram[42] = 51U;
	rectangle(0U, 1U, 3U, 1U);
	expect(row, sizeof(row));
	TEST_CHECK(reads == 9U);
	ram[20] = 0U;
	ram[52] = 255U;
	request(1U, 0U, 0U, 1U, 3U);
	expect("\0\0\0\2", 4U);
	expect("\0\0\0\0\0\1\0\1\0\0\0\0\0\0\0\0", 16U);
	expect("\0\0\0\2\0\1\0\1\0\0\0\0\0\0\377\0", 16U);
}

static void test_formats(void)
{
	static const uint8 rgb32[] = {
		0U, 0U, 0U, 0U, 32U, 24U, 1U, 1U, 0U, 255U, 0U, 255U, 0U, 255U, 0U, 8U, 16U, 0U, 0U, 0U
	};
	static const uint8 rgb565[] = {
		0U, 0U, 0U, 0U, 16U, 16U, 1U, 1U, 0U, 31U, 0U, 63U, 0U, 31U, 11U, 5U, 0U, 0U, 0U, 0U
	};
	static const uint8 rgb332[] = {
		0U, 0U, 0U, 0U, 8U, 8U, 0U, 1U, 0U, 7U, 0U, 7U, 0U, 3U, 5U, 2U, 0U, 0U, 0U, 0U
	};

	frame.alpha = 1U;
	memcpy(&ram[20], "\377\0\0\0\0\377\0\377\0\0\377\200", 12U);
	send_data(rgb32, sizeof(rgb32));
	request(0U, 0U, 0U, 3U, 1U);
	rectangle(0U, 0U, 3U, 1U);
	expect("\0\0\0\0\0\0\377\0\0\200\0\0", 12U);
	frame.depth = 24U;
	frame.pitch = 12U;
	frame.order = 0U;
	memcpy(&ram[15], "\0\0\377\0\377\0\377\0\0", 9U);
	send_data(rgb565, sizeof(rgb565));
	request(0U, 0U, 0U, 3U, 1U);
	rectangle(0U, 0U, 3U, 1U);
	expect("\370\0\7\340\0\37", 6U);
	frame.depth = 16U;
	frame.pitch = 8U;
	frame.order = 1U;
	memcpy(&ram[10], "\0\370\340\7\37\0", 6U);
	send_data(rgb332, sizeof(rgb332));
	request(0U, 0U, 0U, 3U, 1U);
	rectangle(0U, 0U, 3U, 1U);
	expect("\340\34\3", 3U);
	frame.blank = TRUE;
	request(1U, 0U, 0U, 3U, 1U);
	rectangle(0U, 0U, 3U, 1U);
	expect("\0\0\0", 3U);
}

static void rejected(const uint8 *data, uint32 size)
{
	uint8 byte;

	send_data(data, size);
	TEST_CHECK(net_wait_readable(client, 1000U) == 1);
	TEST_CHECK(net_recv(client, &byte, 1U) <= 0);
	net_close(&client);
	connect_client();
}

static void test_invalid(void)
{
	static const uint8 text[] = { 6U, 0U, 0U, 0U, 255U, 255U, 255U, 255U };
	static const uint8 encodings[] = { 2U, 0U, 255U, 255U };
	static const uint8 outside[] = { 3U, 0U, 255U, 255U, 0U, 0U, 0U, 2U, 0U, 1U };
	static const uint8 bad_shift[] = {
		0U, 0U, 0U, 0U, 32U, 24U, 0U, 1U, 0U, 255U, 0U, 255U, 0U, 255U, 32U, 8U, 0U, 0U, 0U, 0U
	};

	rejected(text, sizeof(text));
	rejected(encodings, sizeof(encodings));
	rejected(outside, sizeof(outside));
	rejected(bad_shift, sizeof(bad_shift));
	request(1U, 1U, 1U, 1U, 1U);
	rectangle(1U, 1U, 1U, 1U);
	expect("\0\0\0\0", 4U);
}

typedef struct {
	uint8 usage;
	std_bool down;
	uint32 keys;
	uint32 moves;
	uint32 changes;
	uint8 buttons;
	sint32 x;
	sint32 y;
} Reports;

static void report_key(void *instance, uint8 usage, std_bool down)
{
	Reports *r = instance;

	r->usage = usage;
	r->down = down;
	r->keys++;
}

static void report_pointer(void *instance, sint32 x, sint32 y, uint8 buttons, sint32 wheel)
{
	Reports *r = instance;

	TEST_CHECK(wheel == 0);
	r->moves++;
	if (buttons != r->buttons) {
		r->changes++;
	}
	r->buttons = buttons;
	r->x = x;
	r->y = y;
}

static void test_keys(ScreenInputQueue *queue, Reports *r)
{
	static const struct {
		uint32 keysym;
		uint8 usage;
	} keys[] = {
		{ 'A', 4 }, { 'z', 29 }, { '?', 0x38 }, { '/', 0x38 }, { '~', 0x35 },
		{ 0xFF08, 0x2A }, { 0xFF0D, 0x28 }, { 0xFE20, 0x2B }, { 0xFFFF, 0x4C },
		{ 0xFF50, 0x4A }, { 0xFF51, 0x50 }, { 0xFF54, 0x51 }, { 0xFF63, 0x49 },
		{ 0xFFBE, 0x3A }, { 0xFFC9, 0x45 }, { 0xFFCA, 0x68 }, { 0xFFD5, 0x73 },
		{ 0xFF8D, 0x58 }, { 0xFF95, 0x5F }, { 0xFFB7, 0x5F }, { 0xFFAF, 0x54 },
		{ 0xFFE3, 0xE0 }, { 0xFFE4, 0xE4 }, { 0xFFEA, 0xE6 }, { 0xFFEC, 0xE7 }
	};
	uint32 i;

	for (i = 0U; i < sizeof(keys) / sizeof(keys[0]); i++) {
		ScreenEvent event = { .key = TRUE, .keysym = keys[i].keysym, .down = TRUE };

		screen_input_event(queue, &event);
		screen_input_tick(queue);
		TEST_CHECK(r->keys == 2U * i + 1U && r->usage == keys[i].usage && r->down);
		event.down = FALSE;
		screen_input_event(queue, &event);
		screen_input_tick(queue);
		TEST_CHECK(r->keys == 2U * i + 2U && !r->down);
	}
}

static void test_queue(void)
{
	static const AthrillDeviceInputOps ops = { .key = report_key, .pointer = report_pointer };
	Reports reports = { 0 };
	ScreenInputQueue queue = { .ops = &ops, .instance = &reports, .width = 101U, .height = 1U };
	ScreenEvent key = { .key = TRUE, .keysym = 'a', .down = TRUE };
	ScreenEvent move = { .buttons = 1U, .y = 42U };

	TEST_CHECK(pthread_mutex_init(&queue.mutex, NULL) == 0);
	atomic_init(&queue.pending, 0);
	atomic_init(&queue.ends, 0);
	test_keys(&queue, &reports);
	reports = (Reports){ 0 };
	screen_input_event(&queue, &key);
	screen_input_event(&queue, &move);
	screen_input_tick(&queue);
	TEST_CHECK(reports.down && reports.buttons == 1U);
	for (move.x = 1U; move.x <= 100U; move.x++) {
		screen_input_event(&queue, &move);
	}
	key.down = FALSE;
	screen_input_event(&queue, &key);
	move.buttons = 4U;
	screen_input_event(&queue, &move);
	screen_input_event(&queue, NULL);
	screen_input_tick(&queue);
	TEST_CHECK(reports.keys == 2U && !reports.down);
	TEST_CHECK(reports.changes == 3U && reports.buttons == 0U);
	TEST_CHECK(reports.moves < 100U && reports.x == 32767 && reports.y == 0);
	TEST_CHECK(pthread_mutex_destroy(&queue.mutex) == 0);
}

/* The picture is larger than what the sockets keep. */
static void test_slow_viewer(void)
{
	static const uint8 answers[] = { 1U, 1U };
	static const uint8 whole[] = { 3U, 0U, 0U, 0U, 0U, 0U, 8U, 0U, 8U, 0U };
	static uint8 data[65536];
	uint32 left = 12U + 2U + 4U + 24U + 7U + 4U + 12U + (2048U * 2048U * 4U);
	uint32 ticks;
	NetSocket quiet;

	TEST_CHECK(net_udp_open(NULL, &quiet) == NET_OK);
	address.port = 0U;
	screen = screen_vnc_open(&address.port, 2048U, 2048U, NULL, NULL);
	if (screen == NULL) {
		return;				/* told above */
	}
	TEST_CHECK(net_tcp_connect(&address, NET_TCP_NODELAY, &client) == NET_OK);
	send_data("RFB 003.008\n", 12U);
	send_data(answers, sizeof(answers));
	send_data(whole, sizeof(whole));
	for (ticks = 0U; ticks < 30U; ticks++) {	/* 300 ms without reading */
		screen_vnc_tick(screen, NULL, &(AthrillDeviceTargetOps){ .memory_read = read_memory }, NULL);
		TEST_CHECK(net_wait_readable(quiet, 10U) == -NET_ETIMEDOUT);
	}
	while (left != 0U) {
		long got;

		TEST_CHECK(net_wait_readable(client, 5000U) == 1);
		got = net_recv(client, data, (left < sizeof(data)) ? left : sizeof(data));
		TEST_CHECK(got > 0);
		left -= (uint32)got;
	}
	screen_vnc_close(screen);
	net_close(&client);
	net_close(&quiet);
}

int main(void)
{
	test_queue();
	screen = screen_vnc_open(&address.port, 3U, 3U, input, NULL);
#ifndef _WIN32
	if ((screen == NULL) && ((net_last_os_error() == EPERM) || (net_last_os_error() == EACCES))) {
		fprintf(stderr, "test_screen_vnc: TCP unavailable, testing RFB over a local socket pair\n");
	} else
#endif
	{
		TEST_CHECK(screen != NULL && address.port != 0U);
	}
	connect_client();
	test_first_picture();
	test_changes();
	test_formats();
	test_invalid();
	send_data("\6", 1U);		/* stop during a partial header */
	screen_vnc_close(screen);
	net_close(&client);
	test_slow_viewer();
	net_fini();
	printf("test_screen_vnc: PASS\n");
	return 0;
}
