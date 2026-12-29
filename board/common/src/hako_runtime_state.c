/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#include "hako_runtime_state.h"

#include <stddef.h>

static uint64_t value(void *context, const char *name, HakoRobotRuntimeStateType type, void *field, uint64_t most)
{
	const AthrillStateIo *io = context;
	AthrillStateType mapped;
	switch (type) {
	case HAKO_ROBOT_RUNTIME_STATE_U8: mapped = ATHRILL_STATE_TYPE_U8; break;
	case HAKO_ROBOT_RUNTIME_STATE_U16: mapped = ATHRILL_STATE_TYPE_U16; break;
	case HAKO_ROBOT_RUNTIME_STATE_U32: mapped = ATHRILL_STATE_TYPE_U32; break;
	case HAKO_ROBOT_RUNTIME_STATE_U64: mapped = ATHRILL_STATE_TYPE_U64; break;
	case HAKO_ROBOT_RUNTIME_STATE_S32: mapped = ATHRILL_STATE_TYPE_S32; break;
	case HAKO_ROBOT_RUNTIME_STATE_S64: mapped = ATHRILL_STATE_TYPE_S64; break;
	case HAKO_ROBOT_RUNTIME_STATE_F32: mapped = ATHRILL_STATE_TYPE_F32; break;
	case HAKO_ROBOT_RUNTIME_STATE_F64: mapped = ATHRILL_STATE_TYPE_F64; break;
	case HAKO_ROBOT_RUNTIME_STATE_BOOL: mapped = ATHRILL_STATE_TYPE_BOOL; break;
	default:
		io->refuse(io->context, "unknown Runtime state type");
		return 0U;
	}
	if (mapped == ATHRILL_STATE_TYPE_BOOL && field != NULL) {
		uint8_t *byte = field;
		int flag = io->mode == ATHRILL_STATE_ASK || io->mode == ATHRILL_STATE_SAVE ? *byte : 0;
		uint64_t bits = io->value(io->context, name, mapped, &flag, most);
		if (io->mode == ATHRILL_STATE_LOAD) {
			*byte = (uint8_t)flag;
		}
		return bits;
	}
	return io->value(io->context, name, mapped, field, most);
}

static void bytes(void *context, const char *name, void *data, uint64_t size)
{
	const AthrillStateIo *io = context;
	io->bytes(io->context, name, data, size);
}

static void refuse(void *context, const char *reason)
{
	const AthrillStateIo *io = context;
	io->refuse(io->context, reason);
}

static const HakoRobotRuntimeStateIo *begin(void *context, const char *kind, const char *name,
	const char *type, uint32_t version)
{
	HakoRuntimeState *state = context;
	const AthrillStateParts *host = state->host;
	state->io.context = NULL;
	if (version == 0U) {
		return NULL;
	}
	const AthrillStateIo *io = host->begin(host->context, kind, name, type, version);
	if (io == NULL) {
		return NULL;
	}
	state->io.context = (void *)io;
	return &state->io;
}

/* The Runtime ends every part, and Athrill only those that it began. */
static void end(void *context)
{
	HakoRuntimeState *state = context;
	if (state->io.context != NULL) {
		state->host->end(state->host->context);
	}
}

static void refuse_part(void *context, const char *kind, const char *name, const char *reason)
{
	HakoRuntimeState *state = context;
	state->host->refuse(state->host->context, kind, name, reason);
}

void hako_runtime_state_begin(HakoRuntimeState *state, const AthrillStateParts *host)
{
	HakoRobotRuntimeStateMode mode;
	switch (host->mode) {
	case ATHRILL_STATE_ASK: mode = HAKO_ROBOT_RUNTIME_STATE_ASK; break;
	case ATHRILL_STATE_SAVE: mode = HAKO_ROBOT_RUNTIME_STATE_SAVE; break;
	case ATHRILL_STATE_CHECK: mode = HAKO_ROBOT_RUNTIME_STATE_CHECK; break;
	case ATHRILL_STATE_LOAD: mode = HAKO_ROBOT_RUNTIME_STATE_LOAD; break;
	case ATHRILL_STATE_LOADED: mode = HAKO_ROBOT_RUNTIME_STATE_LOADED; break;
	default:
		host->refuse(host->context, "runtime", "", "unknown host state mode");
		*state = (HakoRuntimeState){0};
		return;
	}
	state->host = host;
	state->parts = (HakoRobotRuntimeStateParts){
		HAKO_ROBOT_RUNTIME_STATE_ABI, sizeof(state->parts), mode, state, begin, end, refuse_part
	};
	state->io = (HakoRobotRuntimeStateIo){
		HAKO_ROBOT_RUNTIME_STATE_ABI, sizeof(state->io), mode, NULL, value, bytes, refuse
	};
}
