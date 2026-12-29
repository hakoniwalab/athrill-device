/* Issue 283: the F-RAM. SPDX-License-Identifier: MIT */
#define main fram_test_main
#include "../test_fm25v02.c"
#undef main
#include "repro.h"

#include <sys/stat.h>

static const char *path = "repro_283_fram.bin";
static uint32 to_fail;
ssize_t __real_pwrite(int fd, const void *data, size_t size, off_t offset);
ssize_t __wrap_pwrite(int fd, const void *data, size_t size, off_t offset);
ssize_t __wrap_pwrite(int fd, const void *data, size_t size, off_t offset)
{
	if (to_fail != 0U) {
		to_fail--;
		return -1;
	}
	return __real_pwrite(fd, data, size, offset);
}

static void write_enable(void *fram)
{
	const uint8 wren = 0x06U;

	transfer(fram, &wren, NULL, 1U);
}
static void write_byte(void *fram, uint8 data)
{
	const uint8 write[4] = { 0x02U, 0x00U, 0x10U, data };

	write_enable(fram);
	transfer(fram, write, NULL, 4U);
}
static uint8 read_byte(void *fram)
{
	const uint8 read[4] = { 0x03U, 0x00U, 0x10U, 0U };
	uint8 back[4];

	transfer(fram, read, back, 4U);
	return back[3];
}

/* BP1 and BP0: the whole memory is protected. */
static int protected_all(void)
{
	const uint8 wrsr[2] = { 0x01U, 0x0CU }, rdsr[2] = { 0x05U, 0U };
	uint8 status[2];
	void *fram = create_fram(NULL);

	write_byte(fram, 0x11U);
	write_enable(fram);
	transfer(fram, wrsr, NULL, 2U);
	transfer(fram, rdsr, status, 2U);
	write_byte(fram, 0x22U);
	return repro_result(read_byte(fram) != 0x11U, "status 0x%02x (BP 0x0c), 0x22 written over 0x11: 0x%02x", status[1], read_byte(fram));
}

/* One write to the file fails; more transactions and the end follow. */
static int write_failed(void)
{
	FILE *file;
	int in_file;
	uint8 in_chip;
	void *fram;

	(void)remove(path);
	fram = create_fram(path);
	to_fail = 1U;
	write_byte(fram, 0x33U);
	in_chip = read_byte(fram);
	model->destroy(fram);
	file = fopen(path, "rb");
	if ((file == NULL) || (fseek(file, 0x10L, SEEK_SET) != 0)) {
		return 2;
	}
	in_file = fgetc(file);
	(void)fclose(file);
	(void)remove(path);
	return repro_result(in_file != in_chip, "one write to the file failed: the chip has 0x%02x, the file at the end 0x%02x", in_chip, (unsigned)in_file);
}

static int longer_file(void)
{
	struct stat before, after;
	FILE *file = fopen(path, "wb");
	uint32 i;
	void *fram;

	for (i = 0U; i < 40000U; i++) {
		(void)fputc(0x5A, file);
	}
	(void)fclose(file);
	if (stat(path, &before) != 0) {
		return 2;
	}
	fram = create_fram(path);
	model->destroy(fram);
	if (stat(path, &after) != 0) {
		return 2;
	}
	(void)remove(path);
	return repro_result(after.st_size != before.st_size, "a file of %ld bytes, opened and closed: %ld bytes", (long)before.st_size, (long)after.st_size);
}

/* 0x00 is a command that is not known: what follows in the same transaction is not one. */
static int first_byte_00(void)
{
	const uint8 out[11] = { 0x00U, 0x9FU };
	uint8 in[11];
	void *fram = create_fram(NULL);

	transfer(fram, out, in, 11U);
	return repro_result(in[8] == 0xC2U, "00 9f in one transaction: %02x %02x %02x at the end (c2 22 08 is the ID)", in[8], in[9], in[10]);
}

static const ReproCase cases[] = {
	{ "protected", protected_all }, { "write-failed", write_failed }, { "longer-file", longer_file }, { "first-byte-00", first_byte_00 },
};
REPRO_MAIN(cases)
