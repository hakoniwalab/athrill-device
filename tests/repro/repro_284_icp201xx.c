/* Issue 284: the ICP-201xx. SPDX-License-Identifier: MIT */
#define main icp201xx_test_main
#include "../test_icp201xx.c"
#undef main
#include "repro.h"

static void on(Fixture *f)
{
	setup(f, 0xB2U);
	TEST_CHECK(athrill_device_icp201xx_model.reset(f->chip) == 0);
	write_register(f, REG_MODE_SELECT, MODE2_CONTINUOUS);
}

/* The FIFO is empty; the first frame comes after 3 of the 6 bytes. */
static int empty_read(void)
{
	const AthrillDeviceI2cPeripheralOps *i2c = athrill_device_icp201xx_model.i2c;
	Fixture f;
	uint8 data[6];
	uint32 i, left;

	on(&f);
	(void)i2c->start(f.chip, FALSE);
	i2c->write_byte(f.chip, REG_FIFO_BASE);
	(void)i2c->start(f.chip, TRUE);
	for (i = 0U; i < 6U; i++) {
		if (i == 3U) {
			f.harness.now += SAMPLE_CLOCKS;
		}
		data[i] = i2c->read_byte(f.chip);
	}
	i2c->stop(f.chip);
	left = read_register(&f, REG_FIFO_FILL) & 0x1FU;
	return repro_result(left == 0U, "a frame comes in the middle of a read of the empty FIFO: %02x %02x %02x %02x %02x %02x, then %u frames are left (1 wanted)",
		data[0], data[1], data[2], data[3], data[4], data[5], left);
}

/* 20 frames into a FIFO of 16 */
static int interrupt_status(void)
{
	Fixture f;
	uint8 first, second;

	on(&f);
	f.harness.now += 20U * SAMPLE_CLOCKS;
	first = read_register(&f, REG_INTERRUPT_STATUS);
	(void)read_register(&f, REG_FIFO_FILL);
	second = read_register(&f, REG_INTERRUPT_STATUS);
	return repro_result(first != second, "20 frames into 16: the interrupt status 0x%02x, after a read of FIFO_FILL 0x%02x (overflow 0x01)", first, second);
}

static const ReproCase cases[] = { { "empty-read", empty_read }, { "interrupt-status", interrupt_status } };
REPRO_MAIN(cases)
