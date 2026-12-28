/* SPDX-License-Identifier: MIT */
#ifndef TEST_LINK_H
#define TEST_LINK_H

#include "runtime.h"

typedef struct HakoRobotRuntimeLink HakoRobotRuntimeLink;
int32_t hako_robot_runtime_link_open(const HakoRobotRuntime *, const char *, HakoRobotRuntimeLink **);
int32_t hako_robot_runtime_link_send(HakoRobotRuntimeLink *);
void hako_robot_runtime_link_close(HakoRobotRuntimeLink *);
const char *hako_robot_runtime_link_last_error(void);

#endif
