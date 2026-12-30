/* SPDX-License-Identifier: MIT */
#include "brcm_backplane.h"
#include "test_check.h"

static BrcmBackplane chip;

static uint8 rd(uint32 address)
{
	uint8 byte = 0;
	TEST_CHECK(brcm_backplane_byte(&chip, address, FALSE, &byte) == 0);
	return byte;
}

static void wr(uint32 address, uint8 value)
{
	TEST_CHECK(brcm_backplane_byte(&chip, address, TRUE, &value) == 0);
}

static void window(uint32 address)
{
	wr(0x1000a, (uint8)(address >> 8));
	wr(0x1000b, (uint8)(address >> 16));
	wr(0x1000c, (uint8)(address >> 24));
	TEST_CHECK(chip.window == (address & 0xffff8000U));
}

static uint32 word(uint32 address)
{
	uint32 value = 0;
	for (uint32 i = 0; i < 4; i++) {
		value |= (uint32)rd(0x8000 | ((address + i) & 0x7fff)) << (8 * i);
	}
	return value;
}

static void write_word(uint32 address, uint32 value)
{
	for (uint32 i = 0; i < 4U; i++) {
		wr(0x8000U | ((address + i) & 0x7fffU), (uint8)(value >> (8U * i)));
	}
}

static void outside(uint32 address)
{
	uint8 value = 0;
	window(address);
	TEST_CHECK(brcm_backplane_byte(&chip, address & 0x7fffU, FALSE, &value) != 0);
	TEST_CHECK(brcm_backplane_byte(&chip, address & 0x7fffU, TRUE, &value) != 0);
}

static void cr4(void)
{
	static const uint32 ids[] = {0x800U, 0x829U, 0x83eU, 0x812U};
	static const uint32 revisions[] = {40U, 12U, 7U, 48U};
	chip.model = brcm_chip(43455U);
	brcm_backplane_reset(&chip);
	window(0x18000000U);
	TEST_CHECK(word(0) == 0x10064345U);
	uint32 erom = word(0xfcU);
	window(erom);
	for (uint32 i = 0; i < 4U; i++) {
		uint32 at = erom + 16U * i;
		TEST_CHECK((word(at) >> 8 & 0xfffU) == ids[i]);
		TEST_CHECK(word(at + 4U) == (revisions[i] << 24 | 0x80201U));
		TEST_CHECK(word(at + 8U) == 0x18000005U + i * 4096U);
		TEST_CHECK(word(at + 12U) == 0x18100085U + i * 4096U);
	}
	TEST_CHECK(word(erom + 64U) == 15U);
	outside(0x18104408U);
	window(0x18002000U);
	uint32 banks = word(0x2004U);
	TEST_CHECK(banks == 4U);
	uint32 size = 0;
	for (uint32 i = 0; i < banks; i++) {
		write_word(0x2040U, i);
		TEST_CHECK(word(0x2040U) == i && word(0x2044U) == 24U);
		size += (word(0x2044U) + 1U) * 8192U;
	}
	TEST_CHECK(size == 0xc8000U);
	uint8 bad = 4U;
	TEST_CHECK(brcm_backplane_byte(&chip, 0x2040U, TRUE, &bad) != 0);
	TEST_CHECK(word(0x2040U) == 3U);
	uint32 base = 0x198000U;
	outside(base - 1U);
	outside(base + size);
	window(base);
	write_word(base, 0x12345678U);
	window(base + size - 1U);
	wr(0xffffU, 0xabU);
	TEST_CHECK(rd(0x7fffU) == 0xabU);
	window(base);
	TEST_CHECK(word(base) == 0x12345678U);
	window(0);
	write_word(0, 0x78563412U);
	TEST_CHECK(word(0) == 0x78563412U);
	outside(4U);
}

static void chip_control(void)
{
	window(0x18000000U);
	TEST_CHECK(word(0x650U) == 0U);
	for (uint32 i = 0; i < 8U; i++) {
		write_word(0x650U, i);
		TEST_CHECK(word(0x650U) == i && word(0x654U) == 0U);
		write_word(0x654U, 0x12345678U + i);
	}
	uint8 bad = 8U;
	TEST_CHECK(brcm_backplane_byte(&chip, 0x650U, TRUE, &bad) != 0);
	for (uint32 i = 0; i < 8U; i++) {
		write_word(0x650U, i);
		TEST_CHECK(word(0x654U) == 0x12345678U + i);
	}
	brcm_backplane_reset(&chip);
	window(0x18000000U);
	TEST_CHECK(word(0x650U) == 0U && word(0x654U) == 0U);
}

int main(void)
{
	static const uint32 ids[] = {0x800, 0x829, 0x82a, 0x80e, 0x812};
	brcm_backplane_reset(&chip);
	wr(0x1001f, 1);
	TEST_CHECK(rd(0x1001f) == 3);
	wr(0x1001f, 0);
	TEST_CHECK(rd(0x1001f) == 0);
	wr(0x1000e, 0x28);
	TEST_CHECK(rd(0x1000e) == 0x68);
	wr(0x1000e, 0);
	TEST_CHECK(rd(0x1000e) == 0);
	window(0x18000000);
	TEST_CHECK(word(0) == 0x1002a9a6 && rd(0) == 0xa6);
	wr(0x8600, 0x12);
	TEST_CHECK(word(0x600) == 0x12 && word(0x604) == 17);
	uint32 erom = word(0xfc);
	window(erom);
	for (uint32 i = 0; i < 5; i++) {
		uint32 addr = erom + 16 * i;
		TEST_CHECK((word(addr) >> 8 & 0xfff) == ids[i]);
		TEST_CHECK((word(addr + 4) & 0x80201) == 0x80201);
		TEST_CHECK(word(addr + 8) == 0x18000005 + i * 4096);
		TEST_CHECK(word(addr + 12) == 0x18100085 + i * 4096);
	}
	TEST_CHECK(word(erom + 80) == 15);
	window(0x18100000);
	wr(0xa800, 1);
	TEST_CHECK(word(0x2800) == 1);
	window(0);
	wr(0x8000, 1);
	TEST_CHECK(rd(0) == 1);
	window(0x18100000);
	wr(0xa800, 0);
	TEST_CHECK(word(0x2800) == 0);
	TEST_CHECK(!chip.boot.ready);
	window(0x18003000);
	uint32 banks = word(0x3000) >> 4;
	wr(0xb010, 3);
	wr(0xb044, 1);
	TEST_CHECK(word(0x3044) == 1);
	wr(0xb010, 0);
	TEST_CHECK(word(0x3044) == 0);
	uint32 bytes = 0;
	for (uint32 i = 0; i < banks; i++) {
		wr(0xb010, (uint8)i);
		TEST_CHECK(word(0x3010) == i);
		bytes += (word(0x3040) + 1) * 8192;
	}
	TEST_CHECK(bytes == BRCM_RAM_SIZE);
	uint8 value = (uint8)banks;
	TEST_CHECK(brcm_backplane_byte(&chip, 0xb010, TRUE, &value) != 0);
	window(bytes - 1);
	wr(0xffff, 0x12);
	TEST_CHECK(rd(0x7fff) == 0x12);
	window(bytes);
	TEST_CHECK(brcm_backplane_byte(&chip, 0x8000, FALSE, &value) != 0);
	TEST_CHECK(brcm_backplane_byte(&chip, 0x1ffff, TRUE, &value) != 0);
	cr4();
	chip_control();
	return 0;
}
