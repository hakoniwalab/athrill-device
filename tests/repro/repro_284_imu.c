/* Issue 284: the IMUs with a slow clock and without a history. SPDX-License-Identifier: MIT */
#include "models.h"

static uint64 clock_hz = 8000000U;
static uint64 time_frequency(void *target) { (void)target; return clock_hz; }
#define time_frequency(x) time_frequency_base(x)
#define main imu_test_main
#include "../test_imu_filters.c"
#undef main
#undef time_frequency
#include "test_check.h"
#include "repro.h"

/* The machine's clock is slower than the sample rate. */
static int period_0(FilterKind kind)
{
	Fixture f;
	uint8 count[2] = {0};

	(void)time_frequency_base;
	clock_hz = 100U;
	TEST_CHECK(setup_fixture(&f, kind, FALSE) == 0);
	f.harness.now = 100U;
	if (kind == FILTER_BMI_ACCEL) {
		spi_write(&f, 0x3EU, 0x40U);
	} else if (kind == FILTER_ICM42688_ACCEL) {
		spi_write(&f, 0x4EU, 0x0FU);
		spi_write(&f, 0x16U, 0x40U);
		spi_write(&f, 0x5FU, 0x03U);
	} else {
		spi_write(&f, 0x6BU, 0x00U);
		spi_write(&f, 0x23U, 0xF8U);
		spi_write(&f, 0x6AU, 0x40U);
	}
	f.harness.now = 200U;
	printf("REPRO clock: 100 Hz, the FIFO is on; now its count is read\n");
	spi_read(&f, (kind == FILTER_BMI_ACCEL) ? 0x0EU : (kind == FILTER_ICM42688_ACCEL) ? 0x2EU : 0x72U, count, 2U);
	return repro_result(0, "count 0x%02x%02x", count[0], count[1]);
}

/* What is on the stack is not the value of the read before: 1000 in all of it */
static __attribute__((noinline)) void fill_stack(void)
{
	volatile float32 values[4096];
	uint32 i;

	for (i = 0U; i < 4096U; i++) {
		values[i] = 1000.0F;
	}
}

/* A first read with a history; then the source has none any more, and only the latest value (4 m/s2) */
static int no_history(FilterKind kind, uint32 item)
{
	Fixture f;
	int16_t first, second;

	TEST_CHECK(cases[item].kind == kind && setup_fixture(&f, kind, FALSE) == 0);
	f.harness.constant = TRUE;
	cases[item].configure(&f);
	f.harness.now = CPU_HZ;
	first = direct_value(&f);
	f.harness.now += CPU_HZ / 10U;
	f.harness.oldest = ~0ULL;
	fill_stack();
	second = direct_value(&f);
	return repro_result(abs(second - first) > 2, "%d with a history, then %d without (the same value is wanted)", first, second);
}
static int a1(void) { return period_0(FILTER_ICM20689_ACCEL); }
static int a2(void) { return period_0(FILTER_ICM42688_ACCEL); }
static int a3(void) { return period_0(FILTER_BMI_ACCEL); }
static int b1(void) { return no_history(FILTER_ICM20689_ACCEL, 7U); }
static int b2(void) { return no_history(FILTER_ICM42688_ACCEL, 3U); }
static int b3(void) { return no_history(FILTER_BMI_ACCEL, 0U); }

static const ReproCase repro_cases[] = {
	{ "period-0-icm20689", a1 }, { "period-0-icm42688p", a2 }, { "period-0-bmi055", a3 },
	{ "no-history-icm20689", b1 }, { "no-history-icm42688p", b2 }, { "no-history-bmi055", b3 }
};
REPRO_MAIN(repro_cases)
