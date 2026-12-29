/* Issue 295: the GPIO of the Raspberry Pi, with the lines of the device runtime. SPDX-License-Identifier: MIT */
#define main gpio_test_main
#include "../test_bcm2835_gpio.c"
#undef main
#include "repro.h"

static void set_up(void)
{
	window = 0xA0U;
	target.irq_set = irq_set;
	interrupts = get_interrupt;
	make("brcm,bcm2835-gpio", 0);
}

/* HIGH detect of an input that is low; the program makes it a high output. */
static int level_event(void)
{
	uint32 before;

	set_up();
	wr(0x64U, 1U << 4);			/* GPHEN0 */
	TEST_CHECK(rd(GPEDS0) == 0U);
	wr(GPSET(0U), 1U << 4);
	wr(GPFSEL(0U), 1U << 12);
	TEST_CHECK(rd(GPLEV(0U)) == (1U << 4));
	before = rd(GPEDS0);
	wr(GPEDS0, 0U);				/* any write looks at the levels again */
	return repro_result(before == 0U && rd(GPEDS0) != 0U,
		"GPLEV0 0x%x with GPHEN0 0x10: GPEDS0 0x%x, and 0x%x after a write of 0 to it", rd(GPLEV(0U)), before, rd(GPEDS0));
}

static int pins_above_53(void)
{
	uint32 irq_before = irqs;

	set_up();
	irq_before = irqs;
	wr(0x74U, 0xFFC00000U);			/* GPLEN1: the pins 54 to 63 */
	return repro_result(rd(GPEDS0 + 4U) != 0U, "GPEDS1 0x%x, interrupts 0x%x (before 0x%x)", rd(GPEDS0 + 4U), irqs, irq_before);
}

static const ReproCase cases[] = { { "level-event", level_event }, { "pins-above-53", pins_above_53 } };
REPRO_MAIN(cases)
