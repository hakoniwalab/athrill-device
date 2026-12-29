/* Issue 284: the ADIS16470. SPDX-License-Identifier: MIT */
#define main adis16470_test_main
#include "../test_adis16470.c"
#undef main
#include "repro.h"

/* Bit 7 of the high byte is bit 15 of GLOB_CMD; the software reset is bit 7. */
static int high_byte(void)
{
	Fixture f;
	uint16 before, after;

	setup(&f);
	TEST_CHECK(athrill_device_adis16470_model.reset(f.chip) == 0);
	write_register(&f, REG_DEC_RATE, 3U);
	before = read_register(&f, REG_DEC_RATE);
	write_byte(&f, REG_GLOB_CMD + 1U, 0x80U);
	after = read_register(&f, REG_DEC_RATE);
	return repro_result(after != before, "DEC_RATE %u, 0x80 written to the high byte of GLOB_CMD: DEC_RATE %u (0: a reset)", before, after);
}

static const ReproCase cases[] = { { "high-byte", high_byte } };
REPRO_MAIN(cases)
