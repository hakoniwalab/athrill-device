/* A file that is typed into a UART, for snapshots.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DEVICE_INPUT_FILE_H
#define ATHRILL_DEVICE_INPUT_FILE_H

#include "athrill_device_if.h"

#include <stdio.h>

/* FNV-1a of the first bytes, as many as were read of it. 0: the file is shorter. */
static inline uint64 input_file_beginning(FILE *file, uint64 size)
{
	uint64 hash = 14695981039346656037ULL;
	if (file == NULL) {
		return size == 0U ? hash : 0U;
	}
	long position = ftell(file);
	rewind(file);
	for (uint64 i = 0U; i < size && hash != 0U; i++) {
		int c = fgetc(file);
		hash = c == EOF ? 0U : (hash ^ (uint8)c) * 1099511628211ULL;
	}
	(void)fseek(file, position, SEEK_SET);
	return hash;
}

#endif
