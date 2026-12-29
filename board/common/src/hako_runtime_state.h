/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#ifndef HAKO_RUNTIME_STATE_H
#define HAKO_RUNTIME_STATE_H

#include "athrill_state.h"
#include "hakoniwa/robot_runtime/embedded/state.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
	HakoRobotRuntimeStateParts parts;
	const AthrillStateParts *host;
	HakoRobotRuntimeStateIo io;
} HakoRuntimeState;

void hako_runtime_state_begin(HakoRuntimeState *state, const AthrillStateParts *host);

#ifdef __cplusplus
}
#endif

#endif
