/* SPDX-License-Identifier: MIT */
/* The functions of boards/nxp-imxrt/rom/rom.c, called as software does: through the table. */
#include "test_check.h"

#include <stdint.h>
#include <string.h>

static uint32_t space[0x402000U / 4U];	/* the flash, and a sector before and after it */
#define FLASH	((uintptr_t)space + 0x1000U)
#define TABLE
#define BEFORE	(0x1000U / 4U)

#include "../boards/nxp-imxrt/rom/rom.c"

typedef int32_t (*Init)(uint32_t, void *);
typedef int32_t (*Program)(uint32_t, void *, uint32_t, const uint32_t *);
typedef int32_t (*Erase)(uint32_t, void *, uint32_t, uint32_t);
typedef void (*Clear)(uint32_t);
typedef int32_t (*Other)(void);

static const void *const *functions;
static uint32_t expected[sizeof(space) / 4U];

static void same(void)
{
	TEST_CHECK(memcmp(space, expected, sizeof(space)) == 0);
}

/* What the flash is before each check: no two words alike, no word all ones. */
static void fill(void)
{
	uint32_t i;

	for (i = 0U; i < sizeof(space) / 4U; i++) {
		space[i] = expected[i] = (i * 0x9e3779b1U) & 0xfffffffeU;
	}
}

static void erases(uint32_t start, uint32_t length, uint32_t first, uint32_t sectors)
{
	fill();
	memset(&expected[BEFORE + first / 4U], 0xff, sectors * 4096U);
	TEST_CHECK(((Erase)functions[4])(1U, NULL, start, length) == 0);
	same();
}

static void programs(uint32_t to)
{
	uint32_t from[65], i;

	fill();
	for (i = 0U; i < 65U; i++) {
		from[i] = ~(i * 0x01234567U);
	}
	for (i = 0U; i < 64U; i++) {
		expected[BEFORE + to / 4U + i] &= from[i];
	}
	TEST_CHECK(((Program)functions[2])(1U, NULL, to, from) == 0);
	same();
}

int main(void)
{
	uint32_t data[64] = {0}, i;
	const void *const *tree = table[7];

	functions = tree[4];
	TEST_CHECK(tree[2] != NULL && (uintptr_t)functions[0] == 0x56010400U);
	fill();
	TEST_CHECK(((Init)functions[1])(1U, data) == 0);
	((Clear)functions[6])(1U);
	same();
	/* a function that is not there fails */
	for (i = 3U; i < 10U; i++) {
		if (i != 4U && i != 6U) {
			TEST_CHECK(((Other)functions[i])() == 1);
		}
	}
	same();
	programs(0U);
	programs(0x100U);
	programs(0x3fff00U);
	erases(0U, 0x1000U, 0U, 1U);
	erases(0x1000U, 0x2000U, 0x1000U, 2U);
	erases(0x3ff000U, 0x1000U, 0x3ff000U, 1U);
	erases(0xfffU, 2U, 0U, 2U);
	erases(0U, SIZE, 0U, SIZE / SECTOR);
	/* nothing to erase */
	erases(0x2000U, 0U, 0x2000U, 0U);
	erases(0x2010U, 0U, 0x2000U, 0U);
	/* not this flash, not a page, and past the end: fail, and nothing changes */
	fill();
	for (i = 0U; i < 3U; i += 2U) {
		TEST_CHECK(((Program)functions[2])(i, NULL, 0U, data) == 1);
		TEST_CHECK(((Erase)functions[4])(i, NULL, 0U, 0x1000U) == 1);
	}
	for (i = 1U; i < 256U; i <<= 1) {
		TEST_CHECK(((Program)functions[2])(1U, NULL, i, data) == 1);
	}
	TEST_CHECK(((Program)functions[2])(1U, NULL, SIZE, data) == 1);
	TEST_CHECK(((Program)functions[2])(1U, NULL, 0x80000000U, data) == 1);
	TEST_CHECK(((Erase)functions[4])(1U, NULL, SIZE, 0U) == 1);
	TEST_CHECK(((Erase)functions[4])(1U, NULL, SIZE - 0x1000U, 0x1001U) == 1);
	TEST_CHECK(((Erase)functions[4])(1U, NULL, 0x1000U, 0xffffffffU) == 1);
	same();
	return 0;
}
