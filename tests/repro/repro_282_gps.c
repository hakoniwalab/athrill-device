/* Issue 282: the u-blox receiver. SPDX-License-Identifier: MIT */
static signed int uart_send(void *context, unsigned char data);
#define uart_send(c, d) uart_send_all(c, d)
#define main ublox_test_main
#include "../test_ublox.c"
#undef main
#undef uart_send
#include "repro.h"

static uint8 want_pvt[3] = { 0x01U, 0x07U, 1U };

/* 4 November + 27 days */
static int date(void)
{
	AthrillDeviceTickResult result = {0};
	uint64 clock = 27ULL * 86400U * CPU_HZ;
	uint8 cls, id;
	const uint8 *p;
	uint32 len;

	create_gps();
	host_send(0x06U, 0x01U, want_pvt, sizeof(want_pvt));
	(void)model->tick(gps, clock, &result);
	out_len = 0U;
	(void)model->tick(gps, clock + CPU_HZ, &result);
	if (!frame(0U, &cls, &id, &p, &len) || (id != 0x07U)) {
		return 2;
	}
	return repro_result((p[6] != 12U) || (p[7] != 1U), "27 days after 2026-11-04: %u-%02u-%02u, 2026-12-01 expected",
		p[4] | (p[5] << 8), p[6], p[7]);
}

/* B5, then a correct frame */
static int sync_twice(void)
{
	uint32 answer, after;

	create_gps();
	host_send(0x0AU, 0x04U, NULL, 0U);
	answer = out_len;
	out_len = 0U;
	(void)model->uart->receive_byte(gps, 0xB5U);
	host_send(0x0AU, 0x04U, NULL, 0U);
	after = out_len;
	return repro_result((answer != 0U) && (after == 0U), "MON-VER: %u bytes of answer, after one more B5 before it: %u bytes", answer, after);
}

/* The UART takes 1024 characters while its port is closed: what is in it are whole frames. */
static uint32 room = 1024U;
static sint32 uart_send(void *context, uint8 data)
{
	if (room == 0U) {
		return -1;
	}
	room--;
	return uart_send_all(context, data);
}
static int full_queue(void)
{
	AthrillDeviceTickResult result = {0};
	uint64 clock;

	create_gps();
	host_send(0x06U, 0x01U, want_pvt, sizeof(want_pvt));
	out_len = 0U;
	room = 1024U;
	for (clock = 1U; clock < 20ULL * CPU_HZ; clock += CPU_HZ) {
		(void)model->tick(gps, clock, &result);
	}
	return repro_result((out_len % 100U) != 0U, "NAV-PVT of 100 bytes into a queue of 1024: %u whole frames and %u bytes of the next",
		out_len / 100U, out_len % 100U);
}

static const ReproCase cases[] = { { "date", date }, { "sync-twice", sync_twice }, { "full-queue", full_queue } };
REPRO_MAIN(cases)
