/*
 * Native Windows (MSVC) only: opendir/readdir/closedir over FindFirstFile,
 * enough for listing the bindings directory (src/bindings.c).
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DEVICE_COMPAT_DIRENT_H
#define ATHRILL_DEVICE_COMPAT_DIRENT_H

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef S_ISDIR
#define S_ISDIR(mode) (((mode) & _S_IFMT) == _S_IFDIR)
#endif

struct dirent {
	char d_name[MAX_PATH];
};

typedef struct {
	HANDLE find;
	WIN32_FIND_DATAA data;
	int first;
	struct dirent entry;
} DIR;

static __inline DIR *opendir(const char *path)
{
	char pattern[MAX_PATH + 3];
	DIR *dir;
	if ((size_t)snprintf(pattern, sizeof(pattern), "%s\\*", path) >= sizeof(pattern)) {
		return NULL;
	}
	dir = (DIR *)malloc(sizeof(*dir));
	if (dir == NULL) {
		return NULL;
	}
	dir->find = FindFirstFileA(pattern, &dir->data);
	if (dir->find == INVALID_HANDLE_VALUE) {
		free(dir);
		return NULL;
	}
	dir->first = 1;
	return dir;
}

static __inline struct dirent *readdir(DIR *dir)
{
	if (!dir->first && !FindNextFileA(dir->find, &dir->data)) {
		return NULL;
	}
	dir->first = 0;
	(void)snprintf(dir->entry.d_name, sizeof(dir->entry.d_name), "%s", dir->data.cFileName);
	return &dir->entry;
}

static __inline int closedir(DIR *dir)
{
	(void)FindClose(dir->find);
	free(dir);
	return 0;
}

#endif /* ATHRILL_DEVICE_COMPAT_DIRENT_H */
