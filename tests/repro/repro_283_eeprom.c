/* Issue 283: the EEPROM. SPDX-License-Identifier: MIT */
#define _FILE_OFFSET_BITS 64
#define main eeprom_test_main
#include "../test_eeprom_24lc64.c"
#undef main
#include "repro.h"

static uint32 to_fail;
ssize_t __real_pwrite64(int fd, const void *data, size_t size, off_t offset);
ssize_t __wrap_pwrite64(int fd, const void *data, size_t size, off_t offset);
ssize_t __wrap_pwrite64(int fd, const void *data, size_t size, off_t offset)
{
	if (to_fail != 0U) {
		to_fail--;
		return -1;
	}
	return __real_pwrite64(fd, data, size, offset);
}

/* One write to the file fails; a write to another page and the end follow. */
static int write_failed(void)
{
	static const char *path = "repro_283_eeprom.bin";
	Properties props = { .address = 0x50U, .name = "a" };
	FILE *file;
	uint8 in_chip;
	int in_file;
	void *chip;

	(void)remove(path);
	values[0].key = "DEVICE_CONFIG_EEPROM_a";
	values[0].value = path;
	chip = open_chip(&props);
	to_fail = 1U;
	write_one(chip, 0x10U, 0x33U);
	write_one(chip, 0x100U, 0x44U);
	set_address(chip, 0x10U);
	in_chip = current_read(chip);
	model->destroy(chip);
	file = fopen(path, "rb");
	if ((file == NULL) || (fseek(file, 0x10L, SEEK_SET) != 0)) {
		return 2;
	}
	in_file = fgetc(file);
	(void)fclose(file);
	(void)remove(path);
	return repro_result(in_file != in_chip, "one write to the file failed: the chip has 0x%02x, the file at the end 0x%02x", in_chip, (unsigned)in_file);
}

static const ReproCase cases[] = { { "write-failed", write_failed } };
REPRO_MAIN(cases)
