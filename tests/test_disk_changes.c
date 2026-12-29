/* Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "disk_changes.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>
#include <sys/stat.h>
#include <utime.h>
#ifdef _WIN32
#include <direct.h>
#define rmdir _rmdir
#endif

enum { UNIT = 4096, UNITS = 4 };
static const char *image = "changes-image";
static const char *setting = "disk";
static char directory[] = "changes-XXXXXX";
static int refused;
static const char *first;

static void refuse(void *context, const char *reason)
{
	(void)context;
	TEST_CHECK(*reason);
	if (!refused) {
		first = reason;
	}
	refused = 1;
}

static void state(DiskChanges *disk, StateBuffer *buffer, AthrillStateMode mode, int error)
{
	AthrillStateIo io = state_io(buffer, mode);
	io.refuse = refuse;
	buffer->expect_refusal = error;
	refused = 0;
	disk_changes_state(disk, &io, setting, image);
	TEST_CHECK((refused || buffer->refused) == error);
}

static uint64_t number(const uint8_t *data)
{
	uint64_t n = 0;
	for (unsigned i = 0; i < 8; i++) {
		n |= (uint64_t)data[i] << (i * 8);
	}
	return n;
}

static void damaged(DiskChanges *disk, StateBuffer *buffer, size_t at, uint8_t value)
{
	uint8_t old = buffer->data[at];
	buffer->data[at] = value;
	state(disk, buffer, ATHRILL_STATE_CHECK, 1);
	buffer->data[at] = old;
}

static void write_image(const uint8_t *data)
{
	FILE *file = fopen(image, "wb");
	TEST_CHECK(file && fwrite(data, 1, UNIT * UNITS, file) == UNIT * UNITS && !fclose(file));
}

int main(void)
{
#ifdef _WIN32
	TEST_CHECK(!_mktemp_s(directory, sizeof(directory)) && !_mkdir(directory));
#else
	TEST_CHECK(mkdtemp(directory));
#endif
	uint8_t original[UNIT * UNITS] = {0}, data[UNIT * UNITS];
	memset(original, 1, UNIT);
	memset(original + UNIT, 2, UNIT);
	write_image(original);
	struct stat before, after;
	TEST_CHECK(!stat(image, &before));
	uint64_t size;
	DiskChanges *disk = disk_changes_open(image, directory, setting, &size);
	TEST_CHECK(disk && size == sizeof(original));
	TEST_CHECK(!disk_changes_open(image, directory, setting, &size));

	uint8_t last = 9;
	disk_changes_write(disk, size - 1, &last, 1);
	disk_changes_write(disk, UNIT, original + UNIT, UNIT);
	disk_changes_read(disk, UNIT - 1, data, 2);
	TEST_CHECK(data[0] == 1 && data[1] == 2);
	disk_changes_write(disk, 2 * UNIT, original + 2 * UNIT, UNIT);
	disk_changes_read(disk, 0, data, sizeof(data));
	TEST_CHECK(!memcmp(data, original, sizeof(data) - 1) && data[size - 1] == last);
	StateBuffer saved = {0};
	state(disk, &saved, ATHRILL_STATE_ASK, 0);
	state(disk, &saved, ATHRILL_STATE_SAVE, 0);
	TEST_CHECK(saved.size == 8 + 3 * (8 + UNIT) && number(saved.data) == 3);
	for (unsigned i = 0; i < 3; i++) {
		const uint8_t *unit = saved.data + 8 + i * (8 + UNIT);
		TEST_CHECK(number(unit) == i + 1 && !memcmp(unit + 8, data + (i + 1) * UNIT, UNIT));
	}
	state(disk, &saved, ATHRILL_STATE_CHECK, 0);
	damaged(disk, &saved, 0, UNITS + 1);
	damaged(disk, &saved, 8, UNITS);
	damaged(disk, &saved, 8 + 8 + UNIT, 1);
	damaged(disk, &saved, 8 + 8 + UNIT, 0);
	TEST_CHECK(!stat(image, &after) && before.st_mtime == after.st_mtime);
	FILE *file = fopen(image, "rb");
	TEST_CHECK(file && fread(data, 1, sizeof(data), file) == sizeof(data) && !fclose(file));
	TEST_CHECK(!memcmp(original, data, sizeof(data)));

	char changes[64];
	snprintf(changes, sizeof(changes), "%s/%s", directory, setting);
	TEST_CHECK(!stat(changes, &after) && after.st_size == sizeof(original));
#ifndef _WIN32
	TEST_CHECK((after.st_mode & 0777) == 0600);
	TEST_CHECK(!truncate(changes, 0));
	state(disk, &saved, ATHRILL_STATE_SAVE, 1);
	TEST_CHECK(!rename(image, "previous-image"));
	write_image(original);
	state(disk, &saved, ATHRILL_STATE_ASK, 1);
	TEST_CHECK(!rename("previous-image", image));
#endif
	struct utimbuf earlier = {before.st_atime, before.st_mtime - 10};
	TEST_CHECK(!utime(image, &earlier));
	state(disk, &saved, ATHRILL_STATE_ASK, 1);
	disk_changes_close(disk);
	free(saved.data);
	TEST_CHECK(!remove(changes));
#ifndef _WIN32
	/* A short first read must leave this unit unmarked. */
	disk = disk_changes_open(image, directory, setting, &size);
	TEST_CHECK(disk && !truncate(image, 0));
	disk_changes_write(disk, 0, &last, 1);
	write_image(original);
	disk_changes_read(disk, 0, data, 1);
	TEST_CHECK(data[0] == original[0]);
	/* The program thinks it wrote. */
	saved = (StateBuffer){0};
	state(disk, &saved, ATHRILL_STATE_ASK, 1);
	TEST_CHECK(strstr(first, "failed in this run"));
	disk_changes_close(disk);
	TEST_CHECK(!remove(changes));
#endif
	TEST_CHECK(!rmdir(directory) && !remove(image));
	return 0;
}
