/* SPDX-License-Identifier: MIT */
#ifndef HAKO_STEP_WORKER_H
#define HAKO_STEP_WORKER_H

typedef struct HakoStepWorker HakoStepWorker;
typedef int (*HakoStepFunction)(void *context);

/* One caller submits one step at a time. Wait before submitting another. */
HakoStepWorker *hako_step_worker_create(void);
void hako_step_worker_start(HakoStepWorker *worker, HakoStepFunction function, void *context);
int hako_step_worker_wait(HakoStepWorker *worker);
void hako_step_worker_destroy(HakoStepWorker *worker);

#endif
