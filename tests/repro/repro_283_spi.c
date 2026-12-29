/* Issue 283: the interrupts of the F7's SPI. SPDX-License-Identifier: MIT */
#define main spi_test_main
#include "../test_stm32_spi.c"
#undef main
#include "repro.h"

static int f7_interrupt(void)
{
	make(&athrill_device_stm32_spi_model, 0x40013400U);
	wr(F7_CR2, 4U, (7U << 8) | (1U << 12) | (1U << 7) | (1U << 6));	/* TXEIE, RXNEIE */
	wr(F7_CR1, 4U, (1U << 6) | (1U << 2));
	wr(F7_DR, 1U, 0x12U);
	if (m->tick != NULL) {
		AthrillDeviceTickResult result = {0};

		TEST_CHECK(m->tick(dev, clock_now, &result) == 0);
	}
	return repro_result(raised[36] == 0U, "TXEIE and RXNEIE 1, SR 0x%x (TXE 0x2, RXNE 0x1): %u interrupts", rd(F7_SR, 4U), raised[36]);
}

static const ReproCase cases[] = { { "f7-interrupt", f7_interrupt } };
REPRO_MAIN(cases)
