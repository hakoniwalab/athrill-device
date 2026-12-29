/* Issue 296: the SDHCI of the Raspberry Pi. SPDX-License-Identifier: MIT */
#define main sdhci_test_main
#include "../test_bcm2835_sdhci.c"
#undef main
#include "repro.h"

#define INTERRUPT 0x30U
#define CMD_TIMEOUT 0x10000U
#define CMD_INDEX 0x80000U

static void set_up(void)
{
	static AthrillDeviceNodeOps node_ops = {.struct_size = sizeof(node_ops), .get_reg = get_reg};
	static AthrillDeviceNode node = {.ops = &node_ops};
	static AthrillDeviceTargetOps target = {.irq_set = irq_set, .time_now = time_now, .time_frequency_hz = time_hz};
	static AthrillDeviceResourceOps resources = {.struct_size = sizeof(resources), .get_interrupt = get_interrupt,
		.get_fixed_clock = clock_hz, .get_sd_card = get_card};
	AthrillDeviceCreateArgs create = {.node = &node, .target_ops = &target};
	AthrillDeviceConnectArgs connect = {.resources = &resources};

	TEST_CHECK(host->create(&create, &dev) == 0 && host->connect(dev, &connect) == 0 && host->reset(dev) == 0);
	wr(0x34, 0xffffffff);
}

/* CMD13 between the words of a block: the card may be asked for its status at any time. */
static int command_in_transfer(void)
{
	uint32 answered;

	attached = TRUE;
	set_up();
	wr(4, 1U << 16 | 8U);
	wr(8, 1);
	wr(12, 0x353a0002);
	TEST_CHECK(rd(INTERRUPT) == 0x11);
	wr(0x20, 0x11111111);
	wr(INTERRUPT, 0xffffffff);
	wr(8, 0);
	wr(12, 0x0d1a0000);
	answered = rd(INTERRUPT);
	wr(INTERRUPT, 0xffffffff);
	wr(0x20, 0x22222222);
	return repro_result(rd(INTERRUPT) != 2U, "INTERRUPT 0x%x after CMD13, 0x%x at the end of the data (2: done)", answered,
		rd(INTERRUPT));
}

/* The errors at once, and after the time of tick() */
static int ask(uint32 cmd, const char *what)
{
	uint32 at_once;
	uint32 later;
	uint64 interval;

	wr(8, 0x1aa);
	wr(12, cmd);
	at_once = rd(INTERRUPT);
	interval = tick();
	if (interval != ATHRILL_DEVICE_NO_EVENT) {
		now += interval;
		(void)tick();
	}
	later = rd(INTERRUPT);
	return repro_result((later & CMD_TIMEOUT) == 0U, "%s: INTERRUPT 0x%x at once, 0x%x later (timeout 0x%x, index 0x%x)", what,
		at_once, later, CMD_TIMEOUT, CMD_INDEX);
}

static int no_card(void)
{
	attached = FALSE;
	set_up();
	return ask(0x081a0000, "CMD8 without a card");
}

static int unknown_command_sdio(void)
{
	sdio = TRUE;
	sdio_card_reset(&sdio_device);
	set_up();
	return ask(0x081a0000, "CMD8 to the SDIO card, which does not have it");
}

static const ReproCase cases[] = {
	{ "command-in-transfer", command_in_transfer }, { "no-card", no_card }, { "unknown-command-sdio", unknown_command_sdio }
};
REPRO_MAIN(cases)
