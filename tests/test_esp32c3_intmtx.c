/*
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_esp32c3_intmtx.h"
#include "test_check.h"

static AthrillEsp32c3Intmtx c;

static void write_reg(uint32_t offset, uint32_t value)
{
	TEST_CHECK(athrill_esp32c3_intmtx_write(&c, 0, offset, 4, value) == 0);
}

static uint32_t read_reg(uint32_t offset)
{
	uint32_t value;
	TEST_CHECK(athrill_esp32c3_intmtx_read(&c, 0, offset, 4, &value) == 0);
	return value;
}

static void check_offer(uint32_t chosen, uint32_t pending)
{
	TEST_CHECK(athrill_esp32c3_intmtx_chosen(&c) == chosen);
	TEST_CHECK(read_reg(0x110) == pending);
}

static void accesses(void)
{
	athrill_esp32c3_intmtx_reset(&c);
	TEST_CHECK(read_reg(0x100) == 1);
	TEST_CHECK(read_reg(0x7fc) == 0x2007210);
	write_reg(0x7fc, UINT32_MAX);
	TEST_CHECK(read_reg(0x7fc) == 0xfffffff);
	write_reg(0x198, UINT32_MAX);
	TEST_CHECK(read_reg(0x198) == 0);
	write_reg(0, 31);
	uint32_t value;
	TEST_CHECK(athrill_esp32c3_intmtx_read(&c, 2, 0, 4, &value) == -1);
	TEST_CHECK(athrill_esp32c3_intmtx_read(&c, 0, UINT32_MAX, 4, &value) == -1);
	TEST_CHECK(athrill_esp32c3_intmtx_write(&c, 0, 0, 2, 0) == -1);
	TEST_CHECK(athrill_esp32c3_intmtx_write(&c, 0, 1, 4, 0) == -1);
	TEST_CHECK(athrill_esp32c3_intmtx_write(&c, 0, 0x800, 4, 0) == -1);
	TEST_CHECK(athrill_esp32c3_intmtx_write(&c, 1, 16, 4, 1) == -1);
	TEST_CHECK(read_reg(0) == 31);
}

static void shared_input(void)
{
	athrill_esp32c3_intmtx_reset(&c);
	write_reg(0, 31);
	write_reg(4 * 61, 31);
	write_reg(0x190, 15);
	write_reg(0x194, 15);
	write_reg(0x104, UINT32_MAX);
	write_reg(0x100, 0);
	athrill_esp32c3_intmtx_set_source(&c, 61, 1);
	athrill_esp32c3_intmtx_set_source(&c, 0, 1);
	TEST_CHECK(read_reg(0xf8) == 1);
	TEST_CHECK(read_reg(0xfc) == (1U << 29));
	check_offer(31, 1U << 31);
	athrill_esp32c3_intmtx_set_source(&c, 61, 0);
	check_offer(31, 1U << 31);
	write_reg(0x108, 1U << 31);
	check_offer(0, 0);
	athrill_esp32c3_intmtx_set_source(&c, 61, 1);
	check_offer(0, 0);
	athrill_esp32c3_intmtx_set_source(&c, 0, 0);
	athrill_esp32c3_intmtx_set_source(&c, 61, 0);
	athrill_esp32c3_intmtx_set_source(&c, 0, 1);
	check_offer(31, 1U << 31);
	write_reg(0x10c, 1U << 31);
	write_reg(0x10c, 0);
	athrill_esp32c3_intmtx_set_source(&c, 0, 1);
	check_offer(0, 0);
}

static void software_interrupts(void)
{
	athrill_esp32c3_intmtx_reset(&c);
	write_reg(0x104, 0x1e);
	for (unsigned n = 0; n < 4; n++) {
		write_reg(4 * (50 + n), n + 1);
		write_reg(0x114 + 4 * (n + 1), 7);
		athrill_esp32c3_intmtx_set_source(&c, 50 + n, 1);
		TEST_CHECK(read_reg(0xfc) == ((1U << n) - 1) << 18);
		TEST_CHECK(athrill_esp32c3_intmtx_write(&c, 1, 4 * n, 4, 3) == 0);
	}
	TEST_CHECK(read_reg(0xfc) == 0x3c0000);
	check_offer(1, 0x1e);
	write_reg(0x124, 8);
	check_offer(4, 0x1e);
	write_reg(0x194, 8);
	check_offer(4, 0x10);
	TEST_CHECK(athrill_esp32c3_intmtx_write(&c, 1, 12, 4, 2) == 0);
	check_offer(0, 0);
	athrill_esp32c3_intmtx_reset(&c);
	check_offer(0, 0);
	TEST_CHECK(read_reg(0xfc) == 0);
}

int main(void)
{
	accesses();
	shared_input();
	software_interrupts();
	return EXIT_SUCCESS;
}
