/* Issue 284: the ICM-45686. SPDX-License-Identifier: MIT */
#define main icm45686_test_main
#include "../test_icm45686.c"
#undef main
#include "repro.h"

static void start(Fixture *f)
{
	setup(f, SOURCE_CONSTANT, NULL);
	px4_start(f);
	TEST_CHECK(fifo_count(f) == 0U);
}

/* A record is made between the two bytes of the count: 255, then 256 packets */
static int count_bytes(void)
{
	Fixture f;
	uint8 low, high;
	uint32 count;

	start(&f);
	f.harness.now += 255U * SAMPLE_CLOCKS;
	TEST_CHECK(fifo_count(&f) == 255U);
	athrill_device_icm45686_model.spi->set_chip_select(f.chip, TRUE);
	(void)spi_exchange(&f, 0x80U | REG_FIFO_COUNT_0);
	low = spi_exchange(&f, 0U);
	f.harness.now += SAMPLE_CLOCKS;
	high = spi_exchange(&f, 0U);
	athrill_device_icm45686_model.spi->set_chip_select(f.chip, FALSE);
	count = low | ((uint32)high << 8);
	return repro_result((count != 255U) && (count != 256U), "255 packets, then 256 between the two bytes: the count reads %u", count);
}

/* A watermark of 4 packets; the status is read each 3 packets. */
static int watermark(void)
{
	Fixture f;
	uint8 status = 0U;
	uint32 i;

	start(&f);
	write_register(&f, REG_FIFO_CONFIG2, 0U);	/* FIFO_WR_WM_GT_TH 0 */
	write_register(&f, REG_FIFO_CONFIG1_0, 4U * FIFO_PACKET_BYTES);
	(void)read_register(&f, REG_INT1_STATUS0);
	for (i = 0U; i < 3U; i++) {
		f.harness.now += 3U * SAMPLE_CLOCKS;
		status |= read_register(&f, REG_INT1_STATUS0);
	}
	return repro_result((status & INT_FIFO_THS) == 0U, "a watermark of 4, looked at with 3, 6 and 9 packets: %u packets, status 0x%02x (FIFO_THS 0x02)",
		fifo_count(&f), status);
}

static int smaller_depth(void)
{
	Fixture f;
	uint16 before, after;

	start(&f);
	f.harness.now += 200U * SAMPLE_CLOCKS;
	before = fifo_count(&f);
	write_register(&f, REG_FIFO_CONFIG0, 0x87U);	/* 2 KiB: 102 packets */
	after = fifo_count(&f);
	return repro_result(after > 102U, "%u packets, then a depth of 102: %u packets", before, after);
}

static const ReproCase cases[] = { { "count", count_bytes }, { "watermark", watermark }, { "smaller-depth", smaller_depth } };
REPRO_MAIN(cases)
