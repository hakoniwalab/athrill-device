/* SPDX-License-Identifier: MIT */
#ifndef HAKO_STEP_WORKER_H
#define HAKO_STEP_WORKER_H

typedef struct HakoStepWorker HakoStepWorker;
typedef int (*HakoStepFunction)(void *context);

/* One caller, at most capacity starts without a matching wait. */
HakoStepWorker *hako_step_worker_create(unsigned capacity);
void hako_step_worker_start(HakoStepWorker *worker, HakoStepFunction function, void *context);
int hako_step_worker_wait(HakoStepWorker *worker);
/* Until all started steps have ended. Their results stay for hako_step_worker_wait. */
void hako_step_worker_settle(HakoStepWorker *worker);
void hako_step_worker_destroy(HakoStepWorker *worker);

#endif
