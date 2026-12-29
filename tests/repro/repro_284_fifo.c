/* Issue 284: the FIFOs of the ICM-20689, the ICM-42688-P and the BMI055. SPDX-License-Identifier: MIT */
#include "models.h"

static sint32 gpio_drive(void *context, AthrillDeviceGpioLine line, std_bool asserted);
#define gpio_drive(...) gpio_drive_base(__VA_ARGS__)
#define main imu_test_main
#include "../test_imu_filters.c"
#undef main
#undef gpio_drive
#include "test_check.h"
#include "repro.h"

static uint32 drives;
static sint32 gpio_drive(void *context, AthrillDeviceGpioLine line, std_bool asserted)
{
	(void)gpio_drive_base;
	(void)context; (void)line; (void)asserted;
	drives++;
	return 0;
}

static uint32 count_of(Fixture *f)
{
	uint8 b[2];

	if (f->model == &athrill_device_bmi055_model) {
		spi_read(f, 0x0EU, b, 1U);
		return b[0] & 0x7FU;
	}
	if (f->model == &athrill_device_icm42688p_model) {
		spi_read(f, 0x2EU, b, 2U);
		return b[0] | ((uint32)b[1] << 8);
	}
	spi_read(f, 0x72U, b, 2U);
	return ((uint32)b[0] << 8) | b[1];
}

/* The first time from `from` on at which the interrupt line pulses: idle, active, idle */
static uint64 first_pulse(Fixture *f, uint64 from)
{
	uint64 t;

	for (t = from; t < from + CPU_HZ / 10U; t += 100U) {
		AthrillDeviceTickResult result = {0};

		f->harness.now = t;
		drives = 0U;
		TEST_CHECK(f->model->tick(f->chip, t, &result) == 0);
		if (drives == 3U) {
			return t;
		}
	}
	return 0U;
}

/* 8 kHz: one record of 14 bytes each 1000 clocks */
static void icm20689_on(Fixture *f, uint64 at)
{
	TEST_CHECK(setup_fixture(f, FILTER_ICM20689_ACCEL, FALSE) == 0);
	f->harness.constant = TRUE;
	f->harness.now = at;
	spi_write(f, 0x6BU, 0x00U);
	spi_write(f, 0x38U, 0x01U);		/* data-ready interrupt */
	spi_write(f, 0x23U, 0xF8U);
	spi_write(f, 0x6AU, 0x40U);
}
/* 1 kHz: one record of 16 bytes each 8000 clocks; watermark 8 records */
static void icm42688_on(Fixture *f, uint64 at)
{
	TEST_CHECK(setup_fixture(f, FILTER_ICM42688_ACCEL, FALSE) == 0);
	f->harness.constant = TRUE;
	f->harness.now = at;
	spi_write(f, 0x4EU, 0x0FU);
	spi_write(f, 0x60U, 128U);
	spi_write(f, 0x65U, 0x04U);		/* watermark to INT1 */
	spi_write(f, 0x5FU, 0x03U);
	spi_write(f, 0x16U, 0x40U);
}
/* The accelerometer, watermark 8 frames */
static void bmi_on(Fixture *f, uint64 at)
{
	TEST_CHECK(setup_fixture(f, FILTER_BMI_ACCEL, FALSE) == 0);
	f->harness.constant = TRUE;
	f->harness.now = at;
	spi_write(f, 0x17U, 0x40U);
	spi_write(f, 0x1AU, 0x02U);
	spi_write(f, 0x30U, 8U);
	spi_write(f, 0x3EU, 0x40U);
}

static int early(Fixture *f, uint32 record_bytes, uint32 watermark)
{
	uint64 start = f->harness.now, at = first_pulse(f, start);
	uint32 records = count_of(f) / record_bytes;

	if (at == 0U) {
		return 2;
	}
	return repro_result(records < watermark, "FIFO on at %llu, first interrupt at %llu: %u records are there (%u wanted)",
		(unsigned long long)start, (unsigned long long)at, records, watermark);
}
static int early_icm20689(void) { Fixture f; icm20689_on(&f, 100500U); return early(&f, 14U, 1U); }
static int early_icm42688p(void) { Fixture f; icm42688_on(&f, 60000U); return early(&f, 16U, 8U); }
static int early_bmi055(void) { Fixture f; bmi_on(&f, 30000U); return early(&f, 1U, 8U); }

static void read_all(Fixture *f)
{
	uint8 b[14];

	while (count_of(f) != 0U) {
		spi_read(f, 0x74U, b, 14U);
	}
}

/* 8 kHz for 1 s, all read; then 1 kHz */
static int slower(void)
{
	Fixture f;
	uint64 t;

	icm20689_on(&f, 0U);
	f.harness.now = CPU_HZ;
	read_all(&f);
	spi_write(&f, 0x1AU, 0x01U);
	for (t = CPU_HZ; (count_of(&f) == 0U) && (t < 20U * CPU_HZ); t += CPU_HZ / 1000U) {
		f.harness.now = t;
	}
	return repro_result(f.harness.now > CPU_HZ + CPU_HZ / 100U, "8 kHz for 1 s, all read, then 1 kHz: the next record comes after %llu ms (1 wanted)",
		(unsigned long long)((f.harness.now - CPU_HZ) / (CPU_HZ / 1000U)));
}

/* 1 kHz for 1 s, all read; then 8 kHz */
static int faster(void)
{
	Fixture f;
	uint32 count;

	icm20689_on(&f, 0U);
	spi_write(&f, 0x1AU, 0x01U);
	f.harness.now = CPU_HZ;
	read_all(&f);
	spi_write(&f, 0x1AU, 0x00U);
	count = count_of(&f);
	return repro_result(count != 0U, "1 kHz for 1 s, all read, then 8 kHz: at the same moment %u bytes are in the FIFO", count);
}

static int en_icm20689(void)
{
	Fixture f;
	uint32 before, after;

	icm20689_on(&f, 0U);
	f.harness.now = 4000U;
	before = count_of(&f);
	spi_write(&f, 0x23U, 0x08U);		/* the accelerometer only: 6 bytes */
	after = count_of(&f);
	return repro_result(after != before, "4 records unread, FIFO_EN changed: %u bytes before, %u after", before, after);
}
static int en_icm42688p(void)
{
	Fixture f;
	uint32 before, after;

	icm42688_on(&f, 0U);
	f.harness.now = 32000U;
	before = count_of(&f);
	spi_write(&f, 0x5FU, 0x13U);		/* 20-bit records: 20 bytes */
	after = count_of(&f);
	return repro_result(after != before, "4 records unread, FIFO_CONFIG1 changed: %u bytes before, %u after", before, after);
}

/* The rate changes after the first bytes of a record. The source is constant, so the record itself does not change. */
static int mid(void (*on)(Fixture *f, uint64 at), uint64 now, uint8 data, uint32 taken, uint8 rate_register, uint8 rate)
{
	Fixture f;
	uint8 whole[16], first[16], next;

	on(&f, CPU_HZ);
	f.harness.now = CPU_HZ + now;
	spi_read(&f, data, whole, 14U);
	on(&f, CPU_HZ);
	f.harness.now = CPU_HZ + now;
	spi_read(&f, data, first, taken);
	spi_write(&f, rate_register, rate);
	spi_read(&f, data, &next, 1U);
	TEST_CHECK(first[0] == whole[0] && whole[0] != whole[taken]);
	return repro_result(next != whole[taken], "%u bytes of a record read, then a new rate: the next byte is 0x%02x (0x%02x is byte %u, 0x%02x byte 0)",
		taken, next, whole[taken], taken, whole[0]);
}
static int mid_icm20689(void) { return mid(icm20689_on, 4000U, 0x74U, 2U, 0x1AU, 0x01U); }
static int mid_icm42688p(void) { return mid(icm42688_on, 32000U, 0x30U, 1U, 0x4FU, 0x05U); }

/* A record is made between the two bytes of the count: 15, then 16 records */
static int count_icm42688p(void)
{
	Fixture f;
	uint8 low, high;
	uint32 count;

	icm42688_on(&f, 0U);
	f.harness.now = 15U * 8000U;
	f.model->spi->set_chip_select(f.chip, TRUE);
	(void)spi_exchange(&f, 0x80U | 0x2EU);
	low = spi_exchange(&f, 0U);
	f.harness.now += 8000U;
	high = spi_exchange(&f, 0U);
	f.model->spi->set_chip_select(f.chip, FALSE);
	count = low | ((uint32)high << 8);
	return repro_result((count != 240U) && (count != 256U), "240 bytes, then 256 between the two bytes: the count reads %u", count);
}

static int reset_done(void)
{
	Fixture f;
	uint8 first, second;

	icm42688_on(&f, 0U);
	spi_read(&f, 0x2DU, &first, 1U);
	spi_read(&f, 0x2DU, &second, 1U);
	return repro_result((second & 0x10U) != 0U, "INT_STATUS read twice: 0x%02x, 0x%02x (RESET_DONE 0x10)", first, second);
}

/* The FIFO is full with 32 frames; one more comes after 3 bytes of the oldest. */
static int bmi055_overflow(void)
{
	Fixture f;
	uint64 period;
	uint32 i, full, left;

	bmi_on(&f, 0U);
	for (period = 0U; count_of(&f) == 0U; period += 100U) {
		f.harness.now = period + 100U;
	}
	f.harness.now = 32U * period;
	full = count_of(&f);
	f.model->spi->set_chip_select(f.chip, TRUE);
	(void)spi_exchange(&f, 0x80U | 0x3FU);
	for (i = 0U; i < 6U; i++) {
		if (i == 3U) {
			f.harness.now += period;
		}
		(void)spi_exchange(&f, 0U);
	}
	f.model->spi->set_chip_select(f.chip, FALSE);
	left = count_of(&f);
	return repro_result(left != 32U, "%u frames, 1 read, 1 made during the read: %u left (32 wanted)", full, left);
}

static const ReproCase repro_cases[] = {
	{ "early-icm20689", early_icm20689 }, { "early-icm42688p", early_icm42688p }, { "early-bmi055", early_bmi055 },
	{ "slower-rate", slower }, { "faster-rate", faster }, { "contents-icm20689", en_icm20689 }, { "contents-icm42688p", en_icm42688p },
	{ "in-a-record-icm20689", mid_icm20689 }, { "in-a-record-icm42688p", mid_icm42688p }, { "count-icm42688p", count_icm42688p },
	{ "reset-done", reset_done }, { "bmi055-overflow", bmi055_overflow },
};
REPRO_MAIN(repro_cases)
