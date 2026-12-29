/* Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DISK_CHANGES_H
#define ATHRILL_DISK_CHANGES_H

#include "athrill_state.h"

typedef struct DiskChanges DiskChanges;

/* The image is read-only. The directory belongs to the machine. */
DiskChanges *disk_changes_open(const char *image, const char *directory, const char *setting, uint64_t *size);
void disk_changes_close(DiskChanges *disk);
void disk_changes_read(DiskChanges *disk, uint64_t offset, uint8_t *data, uint32_t length);
void disk_changes_write(DiskChanges *disk, uint64_t offset, const uint8_t *data, uint32_t length);
void disk_changes_state(DiskChanges *disk, const AthrillStateIo *io, const char *setting, const char *image);

/* Both paths need 64-bit offsets, also on Windows. */
#ifdef _WIN32
#include <stdio.h>
#include <io.h>
static inline int disk_read(int fd, void *data, uint32_t length, int64_t offset)
{
	return _lseeki64(fd, offset, SEEK_SET) < 0 ? -1 : _read(fd, data, length);
}

static inline int disk_write(int fd, const void *data, uint32_t length, int64_t offset)
{
	return _lseeki64(fd, offset, SEEK_SET) < 0 ? -1 : _write(fd, data, length);
}
#else
#include <unistd.h>
#define disk_read pread
#define disk_write pwrite
#endif

#endif
