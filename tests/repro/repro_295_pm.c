/* Issue 295: the watchdog's time at 1 GHz. SPDX-License-Identifier: MIT */
#define frequency test_frequency
#define main pm_test_main
#include "../test_bcm2835_pm.c"
#undef main
#undef frequency
#include "repro.h"

static uint64 one_ghz(void *t) { (void)t; return 1000000000U; }

static int time_left(void)
{
	static AthrillDeviceNodeOps node_ops = {.struct_size = sizeof(node_ops), .get_reg = get_reg};
	static AthrillDeviceNode node = {.path = "/pm", .ops = &node_ops};
	static AthrillDeviceTargetOps target = {.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(target), .time_now = time_now, .time_frequency_hz = one_ghz, .end_batch = end_batch,
		.request_system_reset = request_system_reset};
	AthrillDeviceCreateArgs create = {.node = &node, .target_ops = &target};
	uint32 left;

	TEST_CHECK(m->create(&create, &dev) == 0 && m->reset(dev) == 0);
	wr(WDOG, PASSWORD | 0xFFFFFU);
	wr(RSTC, RUN);
	left = rd(WDOG);
	return repro_result(left != 0xFFFFFU, "WDOG reads 0x%x (%u) at once after 0xfffff (%u) was started", left, left, 0xFFFFFU);
}

static const ReproCase cases[] = { { "time-left", time_left } };
REPRO_MAIN(cases)
