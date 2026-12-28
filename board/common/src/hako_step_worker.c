/* SPDX-License-Identifier: MIT */
#include "hako_step_worker.h"

#include <stdlib.h>
#ifdef _WIN32
#include <windows.h>
#else
#include <pthread.h>
#endif

struct HakoStepWorker {
#ifdef _WIN32
	HANDLE thread;
	SRWLOCK mutex;
	CONDITION_VARIABLE ready, done;
#else
	pthread_t thread;
	pthread_mutex_t mutex;
	pthread_cond_t ready, done;
#endif
	HakoStepFunction function;
	void *context;
	int result;
	int stopping;
};

#ifdef _WIN32
#define lock(worker) AcquireSRWLockExclusive(&(worker)->mutex)
#define unlock(worker) ReleaseSRWLockExclusive(&(worker)->mutex)
#define wait_for(worker, condition) SleepConditionVariableSRW(&(worker)->condition, &(worker)->mutex, INFINITE, 0)
#define signal_condition(worker, condition) WakeConditionVariable(&(worker)->condition)
static DWORD WINAPI run(void *context)
#else
#define lock(worker) pthread_mutex_lock(&(worker)->mutex)
#define unlock(worker) pthread_mutex_unlock(&(worker)->mutex)
#define wait_for(worker, condition) pthread_cond_wait(&(worker)->condition, &(worker)->mutex)
#define signal_condition(worker, condition) pthread_cond_signal(&(worker)->condition)
static void *run(void *context)
#endif
{
	HakoStepWorker *worker = context;
	lock(worker);
	for (;;) {
		while (!worker->function && !worker->stopping) {
			wait_for(worker, ready);
		}
		if (!worker->function) {
			break;
		}
		unlock(worker);
		int result = worker->function(worker->context);
		lock(worker);
		worker->result = result;
		worker->function = NULL;
		signal_condition(worker, done);
	}
	unlock(worker);
	return 0;
}

HakoStepWorker *hako_step_worker_create(void)
{
	HakoStepWorker *worker = calloc(1, sizeof(*worker));
	if (!worker) {
		return NULL;
	}
#ifdef _WIN32
	InitializeSRWLock(&worker->mutex);
	InitializeConditionVariable(&worker->ready);
	InitializeConditionVariable(&worker->done);
	worker->thread = CreateThread(NULL, 0, run, worker, 0, NULL);
	if (worker->thread) {
		return worker;
	}
#else
	if (pthread_mutex_init(&worker->mutex, NULL) != 0) {
		goto failed;
	}
	if (pthread_cond_init(&worker->ready, NULL) != 0) {
		goto destroy_mutex;
	}
	if (pthread_cond_init(&worker->done, NULL) != 0) {
		goto destroy_ready;
	}
	if (pthread_create(&worker->thread, NULL, run, worker) == 0) {
		return worker;
	}
	pthread_cond_destroy(&worker->done);
destroy_ready:
	pthread_cond_destroy(&worker->ready);
destroy_mutex:
	pthread_mutex_destroy(&worker->mutex);
failed:
#endif
	free(worker);
	return NULL;
}

void hako_step_worker_start(HakoStepWorker *worker, HakoStepFunction function, void *context)
{
	lock(worker);
	worker->function = function;
	worker->context = context;
	signal_condition(worker, ready);
	unlock(worker);
}

int hako_step_worker_wait(HakoStepWorker *worker)
{
	lock(worker);
	while (worker->function) {
		wait_for(worker, done);
	}
	int result = worker->result;
	unlock(worker);
	return result;
}

void hako_step_worker_destroy(HakoStepWorker *worker)
{
	if (!worker) {
		return;
	}
	lock(worker);
	worker->stopping = 1;
	signal_condition(worker, ready);
	unlock(worker);
#ifdef _WIN32
	WaitForSingleObject(worker->thread, INFINITE);
	CloseHandle(worker->thread);
#else
	pthread_join(worker->thread, NULL);
	pthread_cond_destroy(&worker->done);
	pthread_cond_destroy(&worker->ready);
	pthread_mutex_destroy(&worker->mutex);
#endif
	free(worker);
}
