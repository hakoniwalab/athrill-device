/* Issue 285: RESET in MCR while a frame is on the bus. SPDX-License-Identifier: MIT */
#define main bxcan_test_main
#include "../test_stm32_bxcan.c"
#undef main
#include "repro.h"

static int reset_with(std_bool cancel, AthrillDeviceBusEventKind kind)
{
	uint32 before;

	with_bus = TRUE;
	make(&can1, CAN1, 0U);
	start(&can1, 0U, 0U);
	put(&can1, 0U, STANDARD(0x123U), 1U);
	TEST_CHECK(can1.submitted == 1U);
	answer(&can1, 1U, ATHRILL_DEVICE_BUS_STARTED);
	if (cancel) {
		wr(&can1, TSR, ABRQ(0U));
	}
	wr(&can1, MCR, 0x8000U);
	answer(&can1, 1U, kind);
	before = can1.submitted;
	start(&can1, 0U, 0U);
	return repro_result(can1.submitted != before, "after RESET the mailbox is %s; in normal mode again %u frame is sent, id 0x%x",
		is_empty(&can1, 0U) ? "empty" : "still pending", can1.submitted - before, (unsigned)can1.frame[1].as.can.id);
}
/* ABRQ, RESET, and the bus takes the request back */
static int reset_cancelled(void) { return reset_with(TRUE, ATHRILL_DEVICE_BUS_CANCELLED); }
/* The frame is on the line, and all of it is sent. */
static int reset_on_line(void) { return reset_with(FALSE, ATHRILL_DEVICE_BUS_SENT); }

static const ReproCase cases[] = { { "reset-cancelled", reset_cancelled }, { "reset-on-line", reset_on_line } };
REPRO_MAIN(cases)
