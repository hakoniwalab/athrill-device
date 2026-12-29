/* Minimal test double, as in runtime.h. SPDX-License-Identifier: MIT */
#ifndef TEST_RUNTIME_STATE_H
#define TEST_RUNTIME_STATE_H

#include "runtime.h"

#define HAKO_ROBOT_RUNTIME_STATE_ABI 1U

typedef enum {
	HAKO_ROBOT_RUNTIME_STATE_ASK, HAKO_ROBOT_RUNTIME_STATE_SAVE, HAKO_ROBOT_RUNTIME_STATE_CHECK,
	HAKO_ROBOT_RUNTIME_STATE_LOAD, HAKO_ROBOT_RUNTIME_STATE_LOADED
} HakoRobotRuntimeStateMode;

typedef enum {
	HAKO_ROBOT_RUNTIME_STATE_U8, HAKO_ROBOT_RUNTIME_STATE_U16, HAKO_ROBOT_RUNTIME_STATE_U32,
	HAKO_ROBOT_RUNTIME_STATE_U64, HAKO_ROBOT_RUNTIME_STATE_S32, HAKO_ROBOT_RUNTIME_STATE_S64,
	HAKO_ROBOT_RUNTIME_STATE_F32, HAKO_ROBOT_RUNTIME_STATE_F64, HAKO_ROBOT_RUNTIME_STATE_BOOL
} HakoRobotRuntimeStateType;

typedef struct {
	uint32_t abi, struct_size;
	HakoRobotRuntimeStateMode mode;
	void *context;
	uint64_t (*value)(void *, const char *, HakoRobotRuntimeStateType, void *, uint64_t);
	void (*bytes)(void *, const char *, void *, uint64_t);
	void (*refuse)(void *, const char *);
} HakoRobotRuntimeStateIo;

typedef struct {
	uint32_t abi, struct_size;
	HakoRobotRuntimeStateMode mode;
	void *context;
	const HakoRobotRuntimeStateIo *(*begin)(void *, const char *, const char *, const char *, uint32_t);
	void (*end)(void *);
	void (*refuse)(void *, const char *, const char *, const char *);
} HakoRobotRuntimeStateParts;

int32_t hako_robot_runtime_state(HakoRobotRuntime *, const HakoRobotRuntimeStateParts *);

#endif
