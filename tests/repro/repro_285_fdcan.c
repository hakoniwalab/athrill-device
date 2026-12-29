/* Issue 285: the FDCAN. SPDX-License-Identifier: MIT */
#define main fdcan_test_main
#include "../test_stm32_fdcan.c"
#undef main
#include "athrill_can_frame.h"
#include "repro.h"

static uint64 frame_start;
static uint64 bus_frame_start(void *c) { (void)c; return frame_start; }

/* As main() of the test */
static void set_up(void)
{
	kernel_hz = 16000000U;
	target_ops.struct_size = sizeof(target_ops);
	target_ops.time_now = time_now;
	target_ops.time_frequency_hz = time_frequency_hz;
	target_ops.irq_set = irq_set;
	target_ops.irq_is_active = irq_is_active;
	target_ops.memory_read = memory_read;
	target_ops.memory_write = memory_write;
	node_ops.struct_size = sizeof(node_ops);
	node_ops.get_u32 = get_u32;
	node_ops.get_reg = get_reg;
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	resources.get_fixed_clock = get_fixed_clock;
	resources.request_tick = request_tick;
	resources.bus_connect = bus_connect;
	resources.bus_submit = bus_submit;
	resources.bus_set_state = bus_set_state;
	resources.bus_cancel = bus_cancel;
	resources.bus_frame_start = bus_frame_start;
}

/* The timestamp of a frame that starts 1000 bits after TSCV = 0 and is given late by some bits */
static uint32 stamp(uint32 late)
{
	const uint8_t data[1] = { 0x55 };
	const AthrillDeviceBusFrame frame = frame_of(0x123U, FALSE, data, 1U);
	const uint64 length = athrill_can_frame_ns(&frame, 1000000U, 0U) / 1000U * BIT;

	configure(TRUE);
	wr(TSCC, 1U);
	go(0U);
	wr(TSCV, 0U);
	frame_start = now + (1000U * BIT);
	now = frame_start + length + (late * BIT);
	can.listener->received(can.instance, now, &frame);
	TEST_CHECK((rd(RXFS(0)) & 0x7FU) == 1U);
	return ram_word(AT_FIFO0 + 4U) & 0xFFFFU;
}
static int late_delivery(void)
{
	uint32 in_time, late;

	set_up();
	in_time = stamp(0U);
	late = stamp(500U);
	TEST_CHECK(in_time == 1000U);
	return repro_result(late != 1000U, "the frame starts at 1000: timestamp %u, and %u when it is given 500 bits late", in_time, late);
}

/* ID 0 and DLC 0: with ESI 0 there are five equal bits after the reserved bit, with ESI 1 there are not. */
static int esi_length(void)
{
	uint32 bits[2];
	uint32 i;

	set_up();
	for (i = 0U; i < 2U; i++) {
		configure(TRUE);
		go(FDOE);
		send(0U, STANDARD(0) | ((i != 0U) ? (1U << 31U) : 0U), DLC(0) | FDF);
		TEST_CHECK(can.submitted == 1U && can.frame[1].as.can.fd);
		bits[i] = (uint32)(can.clocks[1] / BIT);
	}
	return repro_result(bits[1] == bits[0], "%u bits with ESI 0 and %u with ESI 1 in the element (1 stuff bit fewer is right)", bits[0], bits[1]);
}

static int without_cce(uint32 offset, uint32 value)
{
	uint32 before, kept;

	set_up();
	configure(TRUE);
	wr(TSCC, 1U);
	go(0U);
	now += 1000U * BIT;
	before = rd(TSCV);
	kept = rd(offset);
	wr(offset, value);
	TEST_CHECK(before >= 1000U && rd(offset) == kept);	/* the write itself is refused */
	return repro_result(rd(TSCV) != before, "the register keeps 0x%x, TSCV goes from %u to %u", kept, before, rd(TSCV));
}
static int nbtp(void) { return without_cce(NBTP, 0x06000A03U); }
static int tscc(void) { return without_cce(TSCC, 2U); }

static int ram_failure(void)
{
	uint32 status;

	set_up();
	configure(TRUE);
	go(0U);
	ram_fails = TRUE;
	receive_id(1U, FALSE);
	TEST_CHECK((rd(IR) & 0x20000U) != 0U);			/* MRAF */
	status = rd(RXFS(0));
	return repro_result((status & 0x7FU) != 0U, "RXF0S 0x%08x: fill level %u, put index %u; the element in the RAM is 0x%08x",
		status, status & 0x7FU, (status >> 16) & 0x3FU, ram_word(AT_FIFO0));
}

/* Without a bus: a cancelled frame, and INIT before its end */
static int cancel_then_init(void)
{
	uint32 errors;

	set_up();
	configure(FALSE);
	go(0U);
	send(0U, STANDARD(1), DLC(1));
	now += 5U * BIT;
	wr(TXBCR, 1U);
	wr(CCCR, INIT);
	now += 1000U * BIT;
	(void)tick(NULL);
	printf("REPRO in INIT: TXBRP %u, TXBCF %u, TXBCR %u, TEC %u\n", rd(TXBRP), rd(TXBCF), rd(TXBCR), rd(ECR) & 0xFFU);
	errors = rd(ECR) & 0xFFU;
	wr(CCCR, 0U);
	now += SYNC;
	(void)tick(NULL);
	now += 1000U * BIT;
	(void)tick(NULL);
	return repro_result((rd(ECR) & 0xFFU) != errors, "in normal mode again the frame goes on the line: TEC %u -> %u, then TXBCF %u",
		errors, rd(ECR) & 0xFFU, rd(TXBCF));
}

static const ReproCase cases[] = {
	{ "late-delivery", late_delivery }, { "esi-length", esi_length }, { "nbtp-without-cce", nbtp },
	{ "tscc-without-cce", tscc }, { "ram-failure", ram_failure }, { "cancel-then-init", cancel_then_init }
};
REPRO_MAIN(cases)
