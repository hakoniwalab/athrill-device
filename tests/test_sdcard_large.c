/*
 * Images of SD cards (src/models/sdcard_card.c) of 2 GiB and more: the size,
 * and that each block is read from and written to its own place in the file.
 * The file is looked at without the model. It is sparse and takes little room.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#if !defined(_WIN32) && !defined(_FILE_OFFSET_BITS)
#define _FILE_OFFSET_BITS 64
#endif

#include "sdcard_card.h"
#include "test_check.h"

#include <stdint.h>
#include <string.h>
#ifdef _WIN32
#include <windows.h>
#include <winioctl.h>
#define seek_file _fseeki64
#define close_file _close
#else
#include <unistd.h>
#define seek_file fseeko
#define close_file close
#endif

#define GIB 0x40000000ULL
#define HALF_MIB 0x80000ULL
#define BLOCK SDCARD_BLOCK

static char image[] = TEST_TMP_DIR "/athrill-sdcard-XXXXXX";
static SdcardType card = { .fd = -1 };

static void cleanup(void)
{
	sdcard_open(&card, NULL);
	remove(image);
}

static void size_image(int fd, uint64 size)
{
#ifdef _WIN32
	HANDLE file = (HANDLE)_get_osfhandle(fd);
	LARGE_INTEGER end = { .QuadPart = (LONGLONG)size };
	DWORD bytes;

	TEST_CHECK(DeviceIoControl(file, FSCTL_SET_SPARSE, NULL, 0, NULL, 0, &bytes, NULL));
	TEST_CHECK(SetFilePointerEx(file, end, NULL, FILE_BEGIN) && SetEndOfFile(file));
#else
	TEST_CHECK(ftruncate(fd, (off_t)size) == 0);
#endif
}

/* The size that a driver works out from the CSD. */
static uint64 capacity(void)
{
	SdcardResponse r;

	sdcard_command(&card, 9U, 0U, &r);
	TEST_CHECK(r.kind == SDCARD_RESP_LONG);
	return ((((uint64)(r.resp[1] & 0x3FU) << 16) | (r.resp[2] >> 16)) + 1U) * HALF_MIB;
}

static void fill(uint8 *data, uint32 blocks, uint8 seed)
{
	uint32 i;

	for (i = 0U; i < (blocks * BLOCK); i++) {
		data[i] = (uint8)(seed + (i * 7U) + (i / BLOCK));
	}
}

static void in_file(uint64 at, uint8 *data, const uint8 *new_data)
{
	FILE *file = fopen(image, (new_data != NULL) ? "r+b" : "rb");

	TEST_CHECK(file != NULL && seek_file(file, (int64_t)at, SEEK_SET) == 0);
	if (new_data != NULL) {
		TEST_CHECK(fwrite(new_data, 1U, BLOCK, file) == BLOCK);
	} else {
		TEST_CHECK(fread(data, 1U, BLOCK, file) == BLOCK);
	}
	TEST_CHECK(fclose(file) == 0);
}

static void test_size(int fd, uint64 size)
{
	size_image(fd, size);
	sdcard_open(&card, image);
	TEST_CHECK(sdcard_present(&card) && card.size == (size / HALF_MIB) * HALF_MIB && capacity() == card.size);
}

/* Two blocks before the border and two behind it, block after block as a controller does. */
static void test_border(uint64 border, uint8 seed)
{
	uint8 expected[4U * BLOCK];
	uint8 data[4U * BLOCK];
	uint64 first = border - (2U * BLOCK);
	SdcardResponse r;
	uint32 i;

	fill(expected, 4U, seed);
	sdcard_command(&card, 25U, (uint32)(first / BLOCK), &r);
	TEST_CHECK(r.data == SDCARD_DATA_WRITE);
	for (i = 0U; i < 4U; i++) {
		sdcard_write(&card, &expected[i * BLOCK], BLOCK);
	}
	sdcard_command(&card, 12U, 0U, &r);
	for (i = 0U; i < 4U; i++) {
		in_file(first + (i * BLOCK), data, NULL);
		TEST_CHECK(memcmp(data, &expected[i * BLOCK], BLOCK) == 0);
	}

	/* other data, put there without the model */
	fill(expected, 4U, (uint8)(seed + 100U));
	for (i = 0U; i < 4U; i++) {
		in_file(first + (i * BLOCK), NULL, &expected[i * BLOCK]);
	}
	sdcard_command(&card, 18U, (uint32)(first / BLOCK), &r);
	TEST_CHECK(r.data == SDCARD_DATA_READ);
	for (i = 0U; i < 4U; i++) {
		sdcard_read(&card, &data[i * BLOCK], BLOCK);
	}
	sdcard_command(&card, 12U, 0U, &r);
	TEST_CHECK(memcmp(data, expected, sizeof(data)) == 0);
}

int main(void)
{
	uint8 start[BLOCK];
	uint8 data[BLOCK];
	int fd = mkstemp(image);

	TEST_CHECK(fd >= 0 && atexit(cleanup) == 0);
	fill(start, 1U, 1U);
	test_size(fd, (2U * GIB) - BLOCK);
	test_size(fd, 2U * GIB);
	test_size(fd, (4U * GIB) - HALF_MIB);
	test_size(fd, 4U * GIB);
	test_size(fd, (4U * GIB) + HALF_MIB);
	TEST_CHECK(close_file(fd) == 0);

	/* A place cut to 32 bits would be here. */
	in_file(0U, NULL, start);
	in_file(BLOCK, NULL, start);
	test_border(2U * GIB, 20U);
	test_border(4U * GIB, 40U);
	in_file(0U, data, NULL);
	TEST_CHECK(memcmp(data, start, BLOCK) == 0);
	in_file(BLOCK, data, NULL);
	TEST_CHECK(memcmp(data, start, BLOCK) == 0);
	return 0;
}
