/*
 * Native Windows (MSVC) only: the dlopen family over LoadLibrary, enough for
 * the plugin loading in src/athrill_device.c. CMake puts compat/windows on the
 * include path only when building for Windows.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DEVICE_COMPAT_DLFCN_H
#define ATHRILL_DEVICE_COMPAT_DLFCN_H

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <stdio.h>

#define RTLD_LAZY	0x0001
#define RTLD_NOW	0x0002
#define RTLD_GLOBAL	0x0100
#define RTLD_LOCAL	0x0000

static __inline void *dlopen(const char *path, int mode)
{
	(void)mode;
	return (void *)LoadLibraryA(path);
}

static __inline void *dlsym(void *handle, const char *name)
{
	return (void *)GetProcAddress((HMODULE)handle, name);
}

static __inline int dlclose(void *handle)
{
	return FreeLibrary((HMODULE)handle) ? 0 : -1;
}

static __inline char *dlerror(void)
{
	static char message[64];
	(void)snprintf(message, sizeof(message), "Windows error %lu", (unsigned long)GetLastError());
	return message;
}

#endif /* ATHRILL_DEVICE_COMPAT_DLFCN_H */
