/* SPDX-License-Identifier: MIT */
/*
 * A stand-in for the boot ROM of an i.MX RT1064: only the table that software finds through 0x0020001c, and our own
 * functions for the flash. Nothing of the ROM of the chip is used. The form of the table is that of PX4's imxrt_romapi.c
 * (BSD-3-Clause).
 */
#include <stdint.h>

enum { OK = 0, FAIL = 1 };

/* The flash inside the chip. The memory map must let software write where it stores data. */
#ifndef FLASH
#define FLASH	0x70000000U
#define TABLE	__attribute__((section(".table"), used))
#endif
#define SIZE	0x00400000U
#define PAGE	256U
#define SECTOR	4096U

static int32_t prepared(uint32_t instance, void *config)
{
	(void)instance;
	(void)config;
	return OK;
}

/* One page. As in real flash, a bit only goes from 1 to 0. */
static int32_t program(uint32_t instance, void *config, uint32_t to, const uint32_t *from)
{
	volatile uint32_t *d = (volatile uint32_t *)(FLASH + to);
	uint32_t i;

	(void)config;
	if (instance != 1U || to % PAGE != 0U || to >= SIZE) {
		return FAIL;
	}
	for (i = 0U; i < PAGE / 4U; i++) {
		d[i] &= from[i];
	}
	return OK;
}

/* Each sector that the range touches becomes all ones. */
static int32_t erase(uint32_t instance, void *config, uint32_t start, uint32_t length)
{
	volatile uint32_t *d = (volatile uint32_t *)(FLASH + start / SECTOR * SECTOR);
	volatile uint32_t *end = (volatile uint32_t *)(FLASH + (start + length + SECTOR - 1U) / SECTOR * SECTOR);

	(void)config;
	if (instance != 1U || start >= SIZE || length > SIZE - start) {
		return FAIL;
	}
	while (length != 0U && d != end) {
		*d++ = 0xffffffffU;
	}
	return OK;
}

static void cache_cleared(uint32_t instance)
{
	(void)instance;
}

/* A function that is not there fails. It does not say that it has done its work. */
static int32_t missing(void)
{
	return FAIL;
}

static void halt(void)
{
	for (;;) {
	}
}

static const void *const flash[10] = {
	[0] = (void *)0x56010400, [1] = prepared, [2] = program, [3] = missing, [4] = erase, [5] = missing,
	[6] = cache_cleared, [7] = missing, [8] = missing, [9] = missing
};
static const void *const tree[9] = { [2] = halt, [4] = flash };
TABLE static const void *const table[8] = { [7] = tree };
