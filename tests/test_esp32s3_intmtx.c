/*
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_esp32s3_core1.h"
#include "athrill_esp32s3_intmtx.h"
#include "test_check.h"

static AthrillEsp32s3Intmtx m;

static void write_reg(uint32_t window, uint32_t offset, uint32_t value)
{
	TEST_CHECK(athrill_esp32s3_intmtx_write(&m, window, offset, 4, value) == 0);
}

static uint32_t read_reg(uint32_t offset)
{
	uint32_t value;
	TEST_CHECK(athrill_esp32s3_intmtx_read(&m, 0, offset, 4, &value) == 0);
	return value;
}

/* UART0 to core 0, the first comparator of the system timer to core 1, and an interrupt from one core to the other */
static void sources_of_a_program(void)
{
	athrill_esp32s3_intmtx_reset(&m);
	write_reg(0, 4 * 27, 12);
	write_reg(0, 0x800 + 4 * 57, 13);
	write_reg(0, 0x800 + 4 * 80, 14);
	athrill_esp32s3_intmtx_set_source(&m, 27, 1);
	athrill_esp32s3_intmtx_set_source(&m, 57, 1);
	write_reg(1, 4, 1);
	TEST_CHECK(athrill_esp32s3_intmtx_lines(&m, 0) == 1U << 12);
	TEST_CHECK(athrill_esp32s3_intmtx_lines(&m, 1) == (1U << 13 | 1U << 14));
	TEST_CHECK(read_reg(0x18c) == 1U << 27);
	TEST_CHECK(read_reg(0x98c + 4) == 1U << 25);
	TEST_CHECK(read_reg(0x98c + 8) == 1U << 16);
	write_reg(1, 4, 0);
	TEST_CHECK(athrill_esp32s3_intmtx_lines(&m, 1) == 1U << 13);
}

/* Parts cannot move the sources that belong to the program, or one that is not there. */
static void foreign_sources(void)
{
	athrill_esp32s3_intmtx_reset(&m);
	for (uint32_t s = 0; s < 99; s++) {
		write_reg(0, 4 * s, 1);
	}
	for (uint32_t s = 79; s < 83; s++) {
		athrill_esp32s3_intmtx_set_source(&m, s, 1);
	}
	athrill_esp32s3_intmtx_set_source(&m, 99, 1);
	athrill_esp32s3_intmtx_set_source(&m, UINT32_MAX, 1);
	TEST_CHECK(athrill_esp32s3_intmtx_lines(&m, 0) == 0);
	write_reg(1, 0, 1);
	athrill_esp32s3_intmtx_set_source(&m, 79, 0);
	TEST_CHECK(athrill_esp32s3_intmtx_lines(&m, 0) == 2);
}

static void start_of_core_1(void)
{
	AthrillEsp32s3Core1 c;
	athrill_esp32s3_core1_reset(&c);
	TEST_CHECK(athrill_esp32s3_core1_mode(&c) == ATHRILL_ESP32S3_CORE1_RESET);
	TEST_CHECK(athrill_esp32s3_core1_write(&c, 0, 4, 6) == 0);
	TEST_CHECK(athrill_esp32s3_core1_mode(&c) == ATHRILL_ESP32S3_CORE1_RESET);
	TEST_CHECK(athrill_esp32s3_core1_write(&c, 0, 4, 2) == 0);
	TEST_CHECK(athrill_esp32s3_core1_mode(&c) == ATHRILL_ESP32S3_CORE1_RUNS);
	TEST_CHECK(athrill_esp32s3_core1_write(&c, 0, 4, 3) == 0);
	TEST_CHECK(athrill_esp32s3_core1_mode(&c) == ATHRILL_ESP32S3_CORE1_STANDS);
}

int main(void)
{
	sources_of_a_program();
	foreign_sources();
	start_of_core_1();
	return 0;
}
