/* Issue 298: the EMMC2 of the BCM2711. SPDX-License-Identifier: MIT */
#define main emmc2_test_main
#include "../test_bcm2711_emmc2.c"
#undef main
#include "repro.h"

static int auto_error_stays(void)
{
	static AthrillDeviceNodeOps node_ops = {.struct_size = sizeof(node_ops), .get_reg = get_reg};
	static AthrillDeviceNode node = {.ops = &node_ops};
	static AthrillDeviceTargetOps target = {.irq_set = irq_set, .memory_read = memory_read,
		.memory_write = memory_write, .host_value = host_value};
	static AthrillDeviceResourceOps resources = {.struct_size = sizeof(resources), .get_interrupt = get_interrupt,
		.get_sd_card = get_card, .sd_card_provide = provide_card};
	AthrillDeviceCreateArgs create = {.node = &node, .target_ops = &target};
	AthrillDeviceConnectArgs connect = {.resources = &resources};
	uint32 failed;
	uint32 cleared;
	uint32 status;

	card_ops = &fake;
	TEST_CHECK(host->create(&create, &dev) == 0 && host->connect(dev, &connect) == 0 && host->reset(dev) == 0);
	setup(4U, 2U);
	fail_command = 23U;
	send(18U, R1 | DATA, READ | MULTI | COUNT | AUTO23);
	failed = rd(0x3CU) & 0xFFFFU;
	TEST_CHECK(failed == 2U);
	fail_command = 64U;
	wr(0x30U, 0xFFFFFFFFU);
	cleared = rd(0x3CU) & 0xFFFFU;
	send(18U, R1 | DATA, READ | MULTI | COUNT | AUTO23);
	(void)rd(0x20U);
	(void)rd(0x20U);
	status = rd(0x30U);
	TEST_CHECK((status & 0x8003U) == 3U);		/* done, without an error */
	return repro_result((rd(0x3CU) & 0xFFFFU) != 0U,
		"AUTO_ERROR 0x%x after the error, 0x%x after STATUS is cleared, 0x%x after a good transfer (STATUS 0x%x)",
		failed, cleared, rd(0x3CU) & 0xFFFFU, status);
}

static const ReproCase cases[] = { { "auto-error-stays", auto_error_stays } };
REPRO_MAIN(cases)
