/* Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#if !defined(_WIN32) && !defined(_FILE_OFFSET_BITS)
#define _FILE_OFFSET_BITS 64
#endif

#include "disk_changes.h"
#include <fcntl.h>
#include <stdio.h>
#include <stdatomic.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#ifdef _WIN32
#include <windows.h>
#include <winioctl.h>
typedef BY_HANDLE_FILE_INFORMATION Image;
#else
#ifndef O_BINARY
#define O_BINARY 0
#endif
typedef struct stat Image;
#endif

enum { UNIT = 4096 };

struct DiskChanges {
	int image, changes;
	int failed;		/* what the program saw is not in the files any more */
	Image opened;
	uint64_t size, units, count;
	uint8_t marks[];
};

static int identify(int fd, Image *image, uint64_t *size)
{
#ifdef _WIN32
	if (!GetFileInformationByHandle((HANDLE)_get_osfhandle(fd), image)) {
		return 0;
	}
	*size = (uint64_t)image->nFileSizeHigh << 32 | image->nFileSizeLow;
#else
	if (fstat(fd, image) != 0 || !S_ISREG(image->st_mode)) {
		return 0;
	}
	*size = image->st_size;
#endif
	return 1;
}

static int unchanged(const Image *a, const Image *b)
{
#ifdef _WIN32
	return a->dwVolumeSerialNumber == b->dwVolumeSerialNumber &&
		a->nFileIndexHigh == b->nFileIndexHigh && a->nFileIndexLow == b->nFileIndexLow &&
		a->nFileSizeHigh == b->nFileSizeHigh && a->nFileSizeLow == b->nFileSizeLow &&
		CompareFileTime(&a->ftLastWriteTime, &b->ftLastWriteTime) == 0;
#else
#ifdef __APPLE__
#define st_mtim st_mtimespec
#endif
	return a->st_dev == b->st_dev && a->st_ino == b->st_ino && a->st_size == b->st_size &&
		a->st_mtim.tv_sec == b->st_mtim.tv_sec && a->st_mtim.tv_nsec == b->st_mtim.tv_nsec;
#endif
}

DiskChanges *disk_changes_open(const char *image, const char *directory, const char *setting, uint64_t *size)
{
	Image opened;
	int fd = open(image, O_RDONLY | O_BINARY);
	if (fd < 0) {
		return NULL;
	}
	if (!identify(fd, &opened, size)) {
		close(fd);
		return NULL;
	}
	uint64_t units = (*size + UNIT - 1) / UNIT;
	uint64_t bytes = (units + 7) / 8;
	size_t length = strlen(directory) + strlen(setting) + 2;
	char *path = malloc(length);
	DiskChanges *disk = bytes <= SIZE_MAX - sizeof(*disk) ? calloc(1, sizeof(*disk) + (size_t)bytes) : NULL;
	if (!path || !disk) {
		free(path);
		free(disk);
		close(fd);
		return NULL;
	}
	disk->image = fd;
	disk->opened = opened;
	disk->size = *size;
	disk->units = units;
	snprintf(path, length, "%s/%s", directory, setting);
	disk->changes = open(path, O_RDWR | O_CREAT | O_EXCL | O_BINARY, 0600);
	free(path);
	if (disk->changes < 0) {
		disk_changes_close(disk);
		return NULL;
	}
#ifdef _WIN32
	DWORD result;
	if (!DeviceIoControl((HANDLE)_get_osfhandle(disk->changes), FSCTL_SET_SPARSE, NULL, 0, NULL, 0, &result, NULL)) {
		disk_changes_close(disk);
		return NULL;
	}
#endif
	static atomic_flag announced = ATOMIC_FLAG_INIT;
	if (!atomic_flag_test_and_set(&announced)) {
		fprintf(stderr, "INFO: snapshot: %s is only read in this run; the snapshots have what the program writes\n",
			setting);
	}
	return disk;
}

void disk_changes_close(DiskChanges *disk)
{
	if (disk) {
		close(disk->image);
		if (disk->changes >= 0) {
			close(disk->changes);
		}
		free(disk);
	}
}

static int marked(const DiskChanges *disk, uint64_t unit)
{
	return disk->marks[unit / 8] & (1U << (unit % 8));
}

static void mark(DiskChanges *disk, uint64_t unit)
{
	disk->marks[unit / 8] |= 1U << (unit % 8);
	disk->count++;
}

static uint32_t chunk(const DiskChanges *disk, uint64_t offset, uint32_t length)
{
	uint32_t left = UNIT - offset % UNIT;
	if (left > disk->size - offset) {
		left = (uint32_t)(disk->size - offset);
	}
	return length < left ? length : left;
}

void disk_changes_read(DiskChanges *disk, uint64_t offset, uint8_t *data, uint32_t length)
{
	while (length && offset < disk->size) {
		uint32_t n = chunk(disk, offset, length);
		int fd = marked(disk, offset / UNIT) ? disk->changes : disk->image;
		if (disk_read(fd, data, n, offset) != (int64_t)n) {
			disk->failed = 1;
			printf("WARNING: disk read failed at %llu\n", (unsigned long long)offset);
			memset(data, 0, n);
		}
		offset += n;
		data += n;
		length -= n;
	}
	memset(data, 0, length);
}

static int copy_unit(DiskChanges *disk, uint64_t unit)
{
	uint8_t data[UNIT];
	uint64_t offset = unit * UNIT;
	uint32_t n = chunk(disk, offset, UNIT);
	memset(data + n, 0, UNIT - n);
	if (disk_read(disk->image, data, n, offset) != (int64_t)n ||
	    disk_write(disk->changes, data, UNIT, offset) != UNIT) {
		return 0;
	}
	mark(disk, unit);
	return 1;
}

void disk_changes_write(DiskChanges *disk, uint64_t offset, const uint8_t *data, uint32_t length)
{
	while (length && offset < disk->size) {
		uint64_t unit = offset / UNIT;
		uint32_t n = chunk(disk, offset, length);
		if ((!marked(disk, unit) && !copy_unit(disk, unit)) ||
		    disk_write(disk->changes, data, n, offset) != (int64_t)n) {
			disk->failed = 1;
			printf("WARNING: disk write failed at %llu\n", (unsigned long long)offset);
		}
		offset += n;
		data += n;
		length -= n;
	}
}

void disk_changes_state(DiskChanges *disk, const AthrillStateIo *io, const char *setting, const char *image)
{
	if (setting) {
		io->disk(io->context, setting, image);
	}
	if (!disk && setting) {
		io->refuse(io->context, "cannot open image or changes file");
	}
	if (disk && disk->failed) {
		io->refuse(io->context, "a read or write of the disk failed in this run");
	}
	if (disk && io->mode != ATHRILL_STATE_LOAD) {
		Image named;
		uint64_t size;
		int fd = open(image, O_RDONLY | O_BINARY);
		if (fd < 0 || !identify(fd, &named, &size) || !unchanged(&disk->opened, &named)) {
			io->refuse(io->context, "disk image replaced or modified since opening");
		}
		if (fd >= 0) {
			close(fd);
		}
	}
	if (io->mode == ATHRILL_STATE_ASK) {
		return;
	}
	uint64_t count = disk ? disk->count : 0;
	uint64_t units = disk ? disk->units : 0;
	count = io->value(io->context, "count", ATHRILL_STATE_TYPE_U64, &count, units);
	if (count > units) {
		io->refuse(io->context, "too many disk units");
		return;
	}
	uint64_t next = 0;
	uint8_t data[UNIT];
	for (uint64_t i = 0; i < count; i++) {
		uint64_t unit = next;
		if (io->mode == ATHRILL_STATE_SAVE) {
			while (!marked(disk, unit)) {
				unit++;
			}
		}
		unit = io->value(io->context, "unit", ATHRILL_STATE_TYPE_U64, &unit, disk->units - 1);
		if (unit < next || unit >= disk->units) {
			io->refuse(io->context, "invalid disk unit order or number");
			return;
		}
		next = unit + 1;
		if (io->mode == ATHRILL_STATE_SAVE && disk_read(disk->changes, data, UNIT, unit * UNIT) != UNIT) {
			io->refuse(io->context, "cannot read disk changes");
			return;
		}
		io->bytes(io->context, "data", io->mode == ATHRILL_STATE_CHECK ? NULL : data, UNIT);
		if (io->mode == ATHRILL_STATE_LOAD) {
			if (disk_write(disk->changes, data, UNIT, unit * UNIT) != UNIT) {
				io->refuse(io->context, "cannot write disk changes");
				return;
			}
			mark(disk, unit);
		}
	}
}
