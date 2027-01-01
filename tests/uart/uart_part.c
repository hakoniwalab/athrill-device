/* SPDX-License-Identifier: MIT */
/* The part, with what it holds counted: blocks of memory and open files. */
#include "uart_world.h"

#include <stdio.h>
#include <stdlib.h>

size_t part_holds;
std_bool no_memory;

static void *take(size_t count, size_t size)
{
	void *memory = no_memory ? NULL : calloc(count, size);
	part_holds += memory != NULL;
	return memory;
}

static void give(void *memory)
{
	part_holds -= memory != NULL;
	free(memory);
}

static FILE *open_file(const char *path, const char *mode)
{
	FILE *file = fopen(path, mode);
	part_holds += file != NULL;
	return file;
}

static int close_file(FILE *file)
{
	part_holds--;
	return fclose(file);
}

#define calloc take
#define free give
#define fopen open_file
#define fclose close_file
#include MODEL
