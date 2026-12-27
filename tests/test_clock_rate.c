/*
 * athrill_clock_rate.h gives what the devices calculated on their own before. Each old expression is written down here
 * as it was, with the file it came from.
 * SPDX-License-Identifier: MIT
 */
#include "athrill_clock_rate.h"
#include "test_check.h"

/* Every frequency a target gives: a whole number of MHz. */
static const uint64_t cpu_mhz[] = { 1U, 24U, 54U, 100U, 168U, 180U, 216U, 400U, 480U, 1000U, 1500U };

#define COUNT_OF(array) (sizeof(array) / sizeof((array)[0]))

/* Numbers without a pattern, the same at every run (xorshift64) */
static uint64_t number(uint64_t below)
{
	static uint64_t state = 88172645463325252ULL;

	state ^= state << 13;
	state ^= state >> 7;
	state ^= state << 17;
	return state % below;
}

/* A clock in the first 10 seconds, or up to 100 days */
static uint64_t some_clock(uint64_t hz)
{
	return number(((number(2U) == 0U) ? 10U : 8640000U) * hz);
}

static void check_time(AthrillClockRate rate)
{
	const uint64_t hz = rate.hz;
	const uint64_t mhz = hz / 1000000U;
	const uint64_t clock = some_clock(hz);
	const uint64_t usec = number(8640000000000ULL);
	const AthrillSimTime time = { number(8640000000000000ULL) };

	/* bus_ports.c */
	TEST_CHECK(athrill_clock_to_time(rate, clock).ns ==
		((clock / hz) * 1000000000U) + (((clock % hz) * 1000000000U) / hz));
	TEST_CHECK(athrill_clock_at_time_up(rate, time) == ((time.ns / 1000000000U) * hz) +
		((((time.ns % 1000000000U) * hz) + 999999999U) / 1000000000U));
	/* the clock found for a time does not begin before it, also when rounded to a nanosecond */
	TEST_CHECK(athrill_clock_to_time(rate, athrill_clock_at_time_up(rate, time)).ns >= time.ns);
	/* the last clock for a time does not begin after it, but the next one does */
	TEST_CHECK(athrill_clock_to_time(rate, athrill_clock_at_time(rate, time)).ns <= time.ns);
	TEST_CHECK(athrill_clock_to_time(rate, athrill_clock_at_time(rate, time) + 1U).ns > time.ns);
	/* a clock comes back from its time, unless several begin in one nanosecond */
	TEST_CHECK((mhz > 1000U) || (athrill_clock_at_time_up(rate, athrill_clock_to_time(rate, clock)) == clock));
	/* crsf_receiver.c, mavlink_scenario.c */
	TEST_CHECK(athrill_clock_to_usec(rate, clock) ==
		((clock / hz) * 1000000U) + (((clock % hz) * 1000000U) / hz));
	TEST_CHECK(athrill_clock_at_usec_up(rate, usec) ==
		((usec / 1000000U) * hz) + ((((usec % 1000000U) * hz) + 999999U) / 1000000U));
	/* bench_sensor.c, pwm_actuator.c, the sensor device */
	TEST_CHECK(athrill_clock_to_usec(rate, clock) == clock / mhz);
	TEST_CHECK(athrill_clock_at_usec_up(rate, usec) == usec * mhz);
	/* dshot_esc.c (timeout), stm32_uart.c and esc_fault_schedule.c in milliseconds */
	TEST_CHECK(athrill_clock_at_usec_up(rate, (usec / 1000U) * 1000U) == (usec / 1000U) * (hz / 1000U));
	/* ublox_m8.c */
	TEST_CHECK(athrill_clock_to_msec(rate, clock) == (clock * 1000U) / hz);
	/* dshot_esc.c (consumption) */
	TEST_CHECK(athrill_clock_seconds(rate, clock) == (float)clock / (float)hz);
}

static void check_counts(AthrillClockRate rate)
{
	const uint64_t hz = rate.hz;
	const uint64_t counts_hz = 1U + number(500000000U);
	const uint64_t counts = number(1U << 24);
	const uint32_t baud = (uint32_t)(300U + number(12000000U));
	const uint64_t bits = 7U + number(6U);
	const uint64_t rate_mhz = 1U + number(32000000U);
	const uint64_t kbits = 150U << number(4U);
	const uint64_t clocks = 1U + number(1000000U);

	/* stm32_iwdg.c, wdt_timer.c, stm32_sdmmc.c, stm32h7_sdmmc.c, virtio_net.c, stm32_uart.c (peer line) */
	TEST_CHECK(athrill_clocks_of_counts(rate, counts, counts_hz) == (counts * hz) / counts_hz);
	TEST_CHECK(athrill_clocks_of_counts(rate, 1U, 1000U) == hz / 1000U);
	/* chip_rates.c, with a rate in thousandths of Hz */
	TEST_CHECK(athrill_clocks_of_counts(rate, 1000U, rate_mhz) == (hz * 1000U) / rate_mhz);
	/* dshot_esc.c: a thousand bits */
	TEST_CHECK(athrill_clocks_of_counts(rate, 1000U, kbits * 1000U) == hz / kbits);
	/* ublox_m8.c: a period in milliseconds */
	TEST_CHECK(athrill_clocks_of_counts(rate, counts, 1000U) == (hz / 1000U) * counts);
	/* protocol_uart.c */
	TEST_CHECK(athrill_clocks_of_counts_up(rate, bits, baud) ==
		((hz * bits) / baud) + ((((hz * bits) % baud) != 0U) ? 1U : 0U));
	/* pl011_uart.c: bits of 16 * (divisor / 64) clocks of the UART */
	TEST_CHECK(athrill_clocks_of_counts(rate, bits * (counts & 0x3FFFFFU), 4U * 24000000U) ==
		(bits * (counts & 0x3FFFFFU) * hz) / (4U * 24000000U));
	/* stm32_uart.c, line_settings() */
	TEST_CHECK(athrill_clock_counts_hz(rate, 2U, clocks) == (2U * hz) / clocks);
}

/* What is left over is kept: a long run in steps gives the same as one step. */
static void check_rest(AthrillClockRate rate)
{
	const uint64_t hz = rate.hz;
	const uint64_t counts_hz = 1U + number(54000000U);
	uint64_t clock = 0U;
	uint64_t counts = 0U;
	uint64_t rest = 0U;
	uint64_t start = 0U;
	uint64_t fraction = 0U;
	uint64_t all = 0U;

	for (int i = 0; i < 50; i++) {
		const uint64_t step = number(100000U);
		const uint64_t ahead = 1U + number(100000U);
		uint64_t until;

		clock += step;
		counts += athrill_counts_of_clocks_rest(rate, step, counts_hz, &rest);
		/* riscv_mtimer.c, advance_to() */
		TEST_CHECK(counts == (clock * counts_hz) / hz && rest == (clock * counts_hz) % hz);
		/* and its next event: the first clock with so many counts more, not one earlier */
		until = athrill_clocks_until_counts_up(rate, ahead, counts_hz, rest);
		TEST_CHECK(until == (((ahead * hz) - rest) + counts_hz - 1U) / counts_hz);
		TEST_CHECK(((clock + until) * counts_hz) / hz >= counts + ahead);
		TEST_CHECK(((clock + until - 1U) * counts_hz) / hz < counts + ahead);

		/* bcm2835_pwm.c, next_period() and time_of() */
		{
			const uint64_t period = number(4096U);
			uint64_t copy = fraction;
			const uint64_t inside = athrill_clocks_of_counts_rest(rate, period, counts_hz, &copy);

			TEST_CHECK(inside + ((copy != 0U) ? 1U : 0U) ==
				(fraction + (period * hz) + counts_hz - 1U) / counts_hz);
			start += athrill_clocks_of_counts_rest(rate, period, counts_hz, &fraction);
			all += period;
			TEST_CHECK(start == (all * hz) / counts_hz && fraction == (all * hz) % counts_hz);
		}
	}
	TEST_CHECK(athrill_clocks_until_counts_up(rate, UINT64_MAX, counts_hz, rest) == UINT64_MAX);
}

int main(void)
{
	for (size_t i = 0U; i < COUNT_OF(cpu_mhz); i++) {
		const AthrillClockRate rate = { cpu_mhz[i] * 1000000U };

		TEST_CHECK(athrill_clock_is_whole_mhz(rate));
		for (int j = 0; j < 100000; j++) {
			check_time(rate);
			check_counts(rate);
		}
		for (int j = 0; j < 1000; j++) {
			check_rest(rate);
		}
	}
	TEST_CHECK(!athrill_clock_is_whole_mhz((AthrillClockRate){ 999999U }));
	TEST_CHECK(!athrill_clock_is_whole_mhz((AthrillClockRate){ 1500001U }));
	puts("Clock rate: the same as the expressions it replaces");
	return 0;
}
