/*
 * Native Windows (MSVC) only: the few pthread calls the models use (mutex,
 * create, join, detach, once) over SRWLOCK and CreateThread.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DEVICE_COMPAT_PTHREAD_H
#define ATHRILL_DEVICE_COMPAT_PTHREAD_H

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <errno.h>
#include <stdlib.h>

typedef HANDLE pthread_t;
typedef INIT_ONCE pthread_once_t;
#define PTHREAD_ONCE_INIT INIT_ONCE_STATIC_INIT
typedef SRWLOCK pthread_mutex_t;
typedef int pthread_attr_t;
typedef int pthread_mutexattr_t;

#define PTHREAD_MUTEX_INITIALIZER SRWLOCK_INIT

typedef struct {
	void *(*start)(void *);
	void *arg;
} AthrillDevicePthreadStart;

static __inline DWORD WINAPI athrill_device_pthread_trampoline(LPVOID param)
{
	AthrillDevicePthreadStart start = *(AthrillDevicePthreadStart *)param;
	free(param);
	(void)start.start(start.arg);
	return 0;
}

static __inline int pthread_create(pthread_t *thread, const pthread_attr_t *attr,
	void *(*start)(void *), void *arg)
{
	AthrillDevicePthreadStart *param = (AthrillDevicePthreadStart *)malloc(sizeof(*param));
	(void)attr;
	if (param == NULL) {
		return ENOMEM;
	}
	param->start = start;
	param->arg = arg;
	*thread = CreateThread(NULL, 0, athrill_device_pthread_trampoline, param, 0, NULL);
	if (*thread == NULL) {
		free(param);
		return EAGAIN;
	}
	return 0;
}

static __inline BOOL CALLBACK athrill_device_pthread_once(PINIT_ONCE once, PVOID param, PVOID *context)
{
	void (*init)(void) = *(void (**)(void))param;
	(void)once;
	(void)context;
	init();
	return TRUE;
}

static __inline int pthread_once(pthread_once_t *once, void (*init)(void))
{
	return InitOnceExecuteOnce(once, athrill_device_pthread_once, &init, NULL) ? 0 : EINVAL;
}

static __inline int pthread_detach(pthread_t thread)
{
	return CloseHandle(thread) ? 0 : EINVAL;
}

static __inline int pthread_join(pthread_t thread, void **result)
{
	if (WaitForSingleObject(thread, INFINITE) != WAIT_OBJECT_0) {
		return EINVAL;
	}
	if (result != NULL) {
		*result = NULL;
	}
	return CloseHandle(thread) ? 0 : EINVAL;
}

static __inline int pthread_mutex_destroy(pthread_mutex_t *mutex)
{
	(void)mutex; /* SRWLOCK requires no deallocation. */
	return 0;
}

static __inline int pthread_mutex_init(pthread_mutex_t *mutex, const pthread_mutexattr_t *attr)
{
	(void)attr;
	InitializeSRWLock(mutex);
	return 0;
}

static __inline int pthread_mutex_lock(pthread_mutex_t *mutex)
{
	AcquireSRWLockExclusive(mutex);
	return 0;
}

static __inline int pthread_mutex_unlock(pthread_mutex_t *mutex)
{
	ReleaseSRWLockExclusive(mutex);
	return 0;
}

#endif /* ATHRILL_DEVICE_COMPAT_PTHREAD_H */
