/* SPDX-License-Identifier: MIT */
#include "athrill_aintc.h"
#include "test_check.h"

static AthrillAintc a;

static void write_reg(uint32_t offset, uint32_t value)
{
	athrill_aintc_write(&a, offset, 4, value);
}

static uint32_t read_reg(uint32_t offset)
{
	return athrill_aintc_read(&a, offset, 4);
}

static void priorities(void)
{
	athrill_aintc_reset(&a);
	TEST_CHECK(read_reg(0x80) == 0x80000000 && !athrill_aintc_irq(&a));
	write_reg(0x404, 0x05030205);
	athrill_aintc_write(&a, 0x405, 1, 3);
	TEST_CHECK(read_reg(0x404) == 0x05030305);
	TEST_CHECK(athrill_aintc_read(&a, 0x406, 1) == 3);
	write_reg(0x464, 0xffffffff);
	TEST_CHECK(read_reg(0x464) == 31);
	write_reg(0x200, 0xf0);
	TEST_CHECK(read_reg(0x200) == 0xf0 && read_reg(0x280) == 0);
	write_reg(0x300, 0xf0);
	TEST_CHECK(read_reg(0x904) == 5);
	write_reg(0x34, 1);
	TEST_CHECK(!athrill_aintc_irq(&a));
	write_reg(0x10, 1);
	TEST_CHECK(athrill_aintc_irq(&a) && !athrill_aintc_fiq(&a));
	write_reg(0x280, 1U << 5);
	TEST_CHECK(read_reg(0x80) == 6);
	write_reg(0x380, 1U << 6);
	TEST_CHECK(read_reg(0x904) == 4 && read_reg(0x380) == 0xb0);
	write_reg(0x28, 6);
	TEST_CHECK(read_reg(0x904) == 6);
	write_reg(0x2c, 6);
	write_reg(0x24, 4);
	TEST_CHECK(read_reg(0x904) == 7);
	write_reg(0x30c, UINT32_MAX);
	write_reg(0x20c, UINT32_MAX);
	TEST_CHECK(read_reg(0x30c) == 31 && read_reg(0x20c) == 31);
	write_reg(0x1500, 3);
	TEST_CHECK(athrill_aintc_fiq(&a) && athrill_aintc_irq(&a));
	TEST_CHECK(read_reg(0x900) == 96 && read_reg(0x80) == 96);
	write_reg(0x38, 0);
	TEST_CHECK(!athrill_aintc_fiq(&a) && athrill_aintc_irq(&a));
	write_reg(0x28, 101);
	TEST_CHECK(read_reg(0x30c) == 31);
}

static void pulses(void)
{
	athrill_aintc_reset(&a);
	write_reg(0x10, 1);
	write_reg(0x1500, 2);
	athrill_aintc_write(&a, 0x435, 1, 7);
	athrill_aintc_set_line(&a, 53, 1);
	athrill_aintc_set_line(&a, 53, 0);
	TEST_CHECK(read_reg(0x204) == (1U << 21) && !athrill_aintc_irq(&a));
	write_reg(0x28, 53);
	TEST_CHECK(athrill_aintc_irq(&a));
	athrill_aintc_set_line(&a, 53, 1);
	write_reg(0x24, 53);
	athrill_aintc_set_line(&a, 53, 1);
	TEST_CHECK(!athrill_aintc_irq(&a) && read_reg(0x204) == 0);
	athrill_aintc_set_line(&a, 53, 0);
	athrill_aintc_set_line(&a, 53, 1);
	TEST_CHECK(athrill_aintc_irq(&a));
	write_reg(0x284, 1U << 21);
	write_reg(0x20, 53);
	TEST_CHECK(athrill_aintc_irq(&a));
}

static void nesting(void)
{
	athrill_aintc_reset(&a);
	write_reg(0x10, 1);
	write_reg(0x1500, 3);
	write_reg(0x400, 0x01030707);
	write_reg(0x300, 15);
	write_reg(4, 0x14);
	write_reg(0x50, 0x1000);
	write_reg(0x54, 2);
	write_reg(0x58, 0x1234);
	TEST_CHECK(read_reg(0x84) == 0x1234 && read_reg(0x1104) == 0x100);
	write_reg(0x20, 1);
	TEST_CHECK(read_reg(0x904) == 1 && read_reg(0x1104) == 7);
	TEST_CHECK(!athrill_aintc_irq(&a));
	write_reg(0x1104, 0x80000007);
	write_reg(0x20, 0);
	TEST_CHECK(!athrill_aintc_irq(&a));
	write_reg(0x20, 2);
	TEST_CHECK(athrill_aintc_irq(&a) && read_reg(0x80) == 2);
	TEST_CHECK(read_reg(0x1604) == 0x1010 && read_reg(0x904) == 1);
	write_reg(0x904, 0);
	TEST_CHECK(read_reg(0x1604) == 0x1020);
	write_reg(0x24, 2);
	TEST_CHECK(read_reg(0x904) == 2 && !athrill_aintc_irq(&a));
	write_reg(0x1104, 0);
	TEST_CHECK(read_reg(0x1104) == 3);
	write_reg(0x1604, 0);
	write_reg(0x1104, 0x80000100);
	TEST_CHECK(athrill_aintc_irq(&a) && read_reg(0x904) == 0);
	write_reg(0x24, 0);
	write_reg(0x34, 1);
	TEST_CHECK(read_reg(0x904) == 1);
	write_reg(0x24, 1);
	write_reg(0x38, 1);
	TEST_CHECK(read_reg(0x904) == 0x80000000);
	write_reg(0x20, 3);
	TEST_CHECK(athrill_aintc_fiq(&a));
	write_reg(0x20, 2);
	write_reg(0x1500, 3);
	TEST_CHECK(read_reg(0x904) == 2);
	write_reg(0x1104, 0x80000100);
	write_reg(4, 8);
	TEST_CHECK(read_reg(0x900) == 3 && read_reg(0x1c) == 1);
	TEST_CHECK(!athrill_aintc_irq(&a));
	write_reg(0x1c, 0x80000100);
	TEST_CHECK(athrill_aintc_irq(&a));
	write_reg(0x1c, 0);
	TEST_CHECK(!athrill_aintc_irq(&a));
	write_reg(0x24, 3);
	TEST_CHECK(athrill_aintc_irq(&a) && read_reg(0x1c) == 0x100);
}

int main(void)
{
	priorities();
	pulses();
	nesting();
	return 0;
}
