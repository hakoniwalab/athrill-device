/* Issue 297: the W5500, and the display that waits for a viewer. SPDX-License-Identifier: MIT */
#define main w5500_test_main
#include "../test_w5500.c"
#undef main
#include "repro.h"
#include "screen_vnc.h"

#include <pthread.h>

static NetAddr free_address(void)
{
	NetAddr to = { NET_LOOPBACK, 0U };
	NetSocket probe;

	TEST_CHECK(net_init() == NET_OK && net_tcp_listen(&to, 1, &probe) == NET_OK);
	net_close(&probe);
	return to;
}

/* As test_cable() does it */
static void set_up(std_bool cable)
{
	uint32 i;

	spi = m->spi;
	if (cable) {
		NetAddr to = free_address();

		(void)snprintf(port_text, sizeof(port_text), "%u", (unsigned)to.port);
		port = port_text;
		TEST_CHECK(make() == 0 && m->reset(dev) == 0);
		TEST_CHECK(net_tcp_connect(&to, NET_TCP_NODELAY, &client) == NET_OK);
		for (i = 0U; (i < 5000U) && ((rd(0x2EU, COMMON, 1U) & 1U) == 0U); i++) {
			net_sleep_us(1000U);
			poll();
		}
		TEST_CHECK((rd(0x2EU, COMMON, 1U) & 1U) == 1U);
	} else {
		TEST_CHECK(make() == 0 && m->reset(dev) == 0);
	}
	open_socket(4U);
}

/* SEND of size bytes, and the interrupt flags after it */
static uint32 send_size(uint32 size)
{
	uint32 at = rd(0x24U, SOCKET(0U), 2U);

	wr(0x24U, SOCKET(0U), 2U, at + size);
	wr(0x01U, SOCKET(0U), 1U, 0x20U);
	return rd(0x02U, SOCKET(0U), 1U);
}

static int tcp_stops(void)
{
	uint32 i;

	set_up(TRUE);
	for (i = 0U; i < 20000U; i++) {
		repro_limit(5U);
		(void)send_size(1514U);
		repro_count = i + 1U;
	}
	return repro_result(0, "%u frames without a wait", i);
}

static int no_link(void)
{
	uint32 flags;

	set_up(FALSE);
	flags = send_size(60U);
	return repro_result((flags & 0x10U) != 0U, "PHYCFGR says link %u, Sn_IR 0x%x after SEND (0x10: SEND_OK)",
		rd(0x2EU, COMMON, 1U) & 1U, flags);
}

static int too_long(void)
{
	uint32 flags;
	int came;

	set_up(TRUE);
	flags = send_size(2000U);
	came = net_wait_readable(client, 500U);
	return repro_result((flags & 0x10U) != 0U && came != 1, "Sn_IR 0x%x after SEND of 2000 bytes, the client has %s", flags,
		(came == 1) ? "something" : "nothing");
}

/* The client goes away; until the thread sees it the link is up and the send fails. */
static int client_gone(void)
{
	uint32 flags = 0U;
	uint32 i;

	set_up(TRUE);
	net_close(&client);
	net_sleep_us(300000U);
	for (i = 0U; i < 3U; i++) {
		flags = send_size(60U);
		if ((flags & 0x10U) == 0U) {
			break;
		}
		wr(0x02U, SOCKET(0U), 1U, 0x10U);
	}
	return repro_result(i == 3U, "link %u, Sn_IR 0x%x for each of 3 SENDs after the client has gone",
		rd(0x2EU, COMMON, 1U) & 1U, flags);
}

/* A buffer of 3 KB: bytes on both sides of the 64 KB wrap of the pointers go where the frame is read from? */
static int size_3k(void)
{
	uint8 frame[1024];
	uint8 in[4U + 1024U];
	uint32 at = 0U;
	uint32 i;
	uint32 wrong = 0U;
	uint32 first = 0U;

	set_up(TRUE);
	wr(0x1FU, SOCKET(0U), 1U, 3U);
	for (i = 0U; i < 65U; i++) {		/* the last ones are across 0x10000 */
		uint32 k;
		uint32 got = 0U;
		uint32 size = (i == 0U) ? 512U : 1024U;

		for (k = 0U; k < size; k++) {
			frame[k] = (uint8)((i * 31U) + k + (k >> 8U));
		}
		TEST_CHECK(rd(0x24U, SOCKET(0U), 2U) == at);
		transfer(at, TX, TRUE, frame, size);
		(void)send_size(size);
		while (got < (size + 4U)) {
			long n = net_recv(client, &in[got], size + 4U - got);

			TEST_CHECK(n > 0);
			got += (uint32)n;
		}
		if (memcmp(&in[4], frame, size) != 0) {
			if (wrong == 0U) {
				first = at;
			}
			wrong++;
		}
		at = (at + size) & 0xFFFFU;
	}
	return repro_result(wrong != 0U, "%u of 65 frames are not what was written, the first at Sn_TX_WR 0x%04x", wrong, first);
}

static NetAddr vnc_address;
static void *silent_viewer(void *unused)
{
	NetSocket viewer;

	(void)unused;
	while (net_tcp_connect(&vnc_address, NET_TCP_NODELAY, &viewer) != NET_OK) {
		net_sleep_us(10000U);
	}
	repro_count = 1U;		/* connected; it sends nothing */
	for (;;) {
		net_sleep_us(100000U);
	}
	return NULL;
}

static int viewer_says_nothing(void)
{
	pthread_t thread;
	uint16 vnc_port;

	vnc_address = free_address();
	vnc_port = vnc_address.port;
	TEST_CHECK(pthread_create(&thread, NULL, silent_viewer, NULL) == 0);
	repro_limit(5U);
	(void)screen_vnc_open(&vnc_port, TRUE, 640U, 480U, NULL, NULL);
	return repro_result(0, "screen_vnc_open() is back");
}

static const ReproCase cases[] = {
	{ "tcp-stops", tcp_stops }, { "no-link", no_link }, { "too-long", too_long }, { "client-gone", client_gone },
	{ "size-3k", size_3k }, { "viewer-says-nothing", viewer_says_nothing }
};
REPRO_MAIN(cases)
