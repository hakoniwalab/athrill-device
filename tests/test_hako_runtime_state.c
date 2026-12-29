/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#include "hako_runtime_state.h"
#include "test_check.h"

#include <string.h>

typedef struct {
	AthrillStateIo io;
	unsigned begins, ends, values, bytes, refused, rejected;
	AthrillStateType expected;
	void *field;
} Host;

static uint64_t value(void *context, const char *name, AthrillStateType type, void *field, uint64_t most)
{
	Host *host = context;
	TEST_CHECK(strcmp(name, "field") == 0 && type == host->expected && most == 7U);
	host->values++;
	if (type == ATHRILL_STATE_TYPE_BOOL && host->field != NULL) {
		TEST_CHECK(field != host->field && field != NULL);
		if (host->io.mode == ATHRILL_STATE_LOAD) {
			*(int *)field = 0;
		} else {
			TEST_CHECK(*(int *)field == (host->io.mode == ATHRILL_STATE_ASK || host->io.mode == ATHRILL_STATE_SAVE));
		}
	} else {
		TEST_CHECK(field == host->field);
	}
	return type == ATHRILL_STATE_TYPE_F32 || type == ATHRILL_STATE_TYPE_F64 ||
		host->io.mode == ATHRILL_STATE_LOAD ? 0U : 1U;
}

static void bytes(void *context, const char *name, void *field, uint64_t size)
{
	Host *host = context;
	TEST_CHECK(strcmp(name, "bytes") == 0 && field == host->field && size == 8U);
	host->bytes++;
}

static void refuse(void *context, const char *reason)
{
	Host *host = context;
	TEST_CHECK(strcmp(reason, "reason") == 0 || strcmp(reason, "unknown Runtime state type") == 0);
	host->refused++;
}

static void reject(void *context, const char *kind, const char *name, const char *reason)
{
	Host *host = context;
	if (!strcmp(kind, "runtime")) {
		TEST_CHECK(!strcmp(name, "") && !strcmp(reason, "unknown host state mode"));
	} else {
		TEST_CHECK(!strcmp(kind, "kind") && !strcmp(name, "name") && !strcmp(reason, "reason"));
	}
	host->rejected++;
}

static const AthrillStateIo *begin(void *context, const char *kind, const char *name, const char *type,
	uint32_t version)
{
	Host *host = context;
	TEST_CHECK(strcmp(kind, "kind") == 0 && strcmp(name, "name") == 0 && strcmp(type, "type") == 0);
	host->begins++;
	return version == 1U ? &host->io : NULL;
}

static void end(void *context)
{
	Host *host = context;
	host->ends++;
}

static void check(AthrillStateMode mode, HakoRobotRuntimeStateMode expected)
{
	Host host = { .io = {ATHRILL_STATE_ABI, sizeof(AthrillStateIo), mode, &host, value, bytes, refuse} };
	AthrillStateParts parts = {ATHRILL_STATE_ABI, sizeof(parts), mode, &host, begin, end, NULL, reject};
	HakoRuntimeState state;
	hako_runtime_state_begin(&state, &parts);
	HakoRobotRuntimeStateParts *p = &state.parts;
	TEST_CHECK(p->mode == expected && p->abi == HAKO_ROBOT_RUNTIME_STATE_ABI);
	TEST_CHECK(p->begin(p->context, "kind", "name", "type", 0U) == NULL && host.begins == 0U);
	p->end(p->context); /* The Runtime ends every part. */
	TEST_CHECK(p->begin(p->context, "kind", "name", "type", 2U) == NULL && host.begins == 1U);
	p->end(p->context);
	TEST_CHECK(host.ends == 0);
	const HakoRobotRuntimeStateIo *io = p->begin(p->context, "kind", "name", "type", 1U);
	TEST_CHECK(io != NULL && io->mode == expected && io->abi == HAKO_ROBOT_RUNTIME_STATE_ABI);
	uint64_t word = 1U;
	uint8_t flag[] = {1, 1, 1};
	for (unsigned i = 0; i <= HAKO_ROBOT_RUNTIME_STATE_BOOL; ++i) {
		host.expected = (AthrillStateType)i;
		host.field = i == HAKO_ROBOT_RUNTIME_STATE_BOOL ? (void *)&flag[1] : (void *)&word;
		uint64_t bits = io->value(io->context, "field", (HakoRobotRuntimeStateType)i, host.field, 7U);
		TEST_CHECK(bits == (mode != ATHRILL_STATE_LOAD && i != HAKO_ROBOT_RUNTIME_STATE_F32 &&
			i != HAKO_ROBOT_RUNTIME_STATE_F64));
		host.field = NULL;
		io->value(io->context, "field", (HakoRobotRuntimeStateType)i, NULL, 7U);
	}
	TEST_CHECK(flag[0] == 1 && flag[2] == 1 && flag[1] == (mode != ATHRILL_STATE_LOAD));
	io->bytes(io->context, "bytes", NULL, 8U);
	host.field = &word;
	io->bytes(io->context, "bytes", &word, 8U);
	io->refuse(io->context, "reason");
	io->value(io->context, "field", (HakoRobotRuntimeStateType)99, NULL, 7U);
	p->end(p->context);
	p->refuse(p->context, "kind", "name", "reason");
	TEST_CHECK(host.begins == 2 && host.ends == 1 && host.rejected == 1 && host.refused == 2);
	TEST_CHECK(host.values == 18 && host.bytes == 2);
}

int main(void)
{
	check(ATHRILL_STATE_ASK, HAKO_ROBOT_RUNTIME_STATE_ASK);
	check(ATHRILL_STATE_SAVE, HAKO_ROBOT_RUNTIME_STATE_SAVE);
	check(ATHRILL_STATE_CHECK, HAKO_ROBOT_RUNTIME_STATE_CHECK);
	check(ATHRILL_STATE_LOAD, HAKO_ROBOT_RUNTIME_STATE_LOAD);
	check(ATHRILL_STATE_LOADED, HAKO_ROBOT_RUNTIME_STATE_LOADED);
	Host host = {0};
	AthrillStateParts parts = {.mode = (AthrillStateMode)99, .context = &host, .refuse = reject};
	HakoRuntimeState state;
	hako_runtime_state_begin(&state, &parts);
	TEST_CHECK(host.rejected == 1 && state.parts.begin == NULL);
	return 0;
}
