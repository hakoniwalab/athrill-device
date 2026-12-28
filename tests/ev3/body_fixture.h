/* SPDX-License-Identifier: MIT */
#ifndef EV3_BODY_FIXTURE_H
#define EV3_BODY_FIXTURE_H

#include "athrill_device_if.h"
#include "fake_runtime.h"

enum { STEP = 3000 };
enum { IN0, IN1, DET };
extern const AthrillDeviceModelOps *model;
extern void *body;
extern uint64 clock_now;
extern unsigned reset_step, duty;
extern const char *parallel, *runtime_send, *trace;
extern uint64 edges[4][STEPS * 4];
extern unsigned edge_count[4];

void start(void);
void input(unsigned motor, unsigned pin, int level);
void until(uint64 end);
void check_sample(uint64 clock, unsigned step, uint64 next);
void check_command(unsigned step, unsigned motor, double duty, double coast);
void rejected(std_bool with_input, const char *message);
void test_parallel(void);

#endif
