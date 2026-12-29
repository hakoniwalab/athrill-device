/* SPDX-License-Identifier: MIT */
#include "state_check.h"
#include "test_check.h"

#include <string.h>

static void bytes(void *context, const char *name, void *data, uint64 size)
{
	StateBuffer *b = context;
	(void)name;
	if (b->mode == ATHRILL_STATE_ASK || size == 0U) {
		return;
	}
	TEST_CHECK(size <= SIZE_MAX - b->position);
	size_t end = b->position + (size_t)size;
	if (b->mode == ATHRILL_STATE_SAVE) {
		TEST_CHECK(data != NULL);
		b->data = realloc(b->data, end);
		TEST_CHECK(b->data != NULL);
		memcpy(b->data + b->position, data, (size_t)size);
		b->size = end;
	} else {
		TEST_CHECK(end <= b->size);
		if (b->mode == ATHRILL_STATE_LOAD && data != NULL) {
			memcpy(data, b->data + b->position, (size_t)size);
		}
	}
	b->position = end;
}

static uint64 value(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
{
	static const unsigned widths[] = {1, 2, 4, 8, 4, 8, 4, 8, 1};
	StateBuffer *b = context;
	uint64 bits = 0U;
	uint8 encoded[8];
	TEST_CHECK((unsigned)type < sizeof(widths) / sizeof(widths[0]));
	unsigned width = widths[type];
	if (b->mode == ATHRILL_STATE_SAVE || b->mode == ATHRILL_STATE_ASK) {
		TEST_CHECK(field != NULL);
		if (type == ATHRILL_STATE_TYPE_BOOL) {
			bits = (unsigned)*(int *)field;
		} else if (width == 1U) {
			bits = *(uint8 *)field;
		} else if (width == 2U) {
			uint16 word;
			memcpy(&word, field, sizeof(word));
			bits = word;
		} else if (width == 4U) {
			uint32 word;
			memcpy(&word, field, sizeof(word));
			bits = word;
		} else {
			memcpy(&bits, field, sizeof(bits));
		}
		for (unsigned i = 0; i < width; i++) {
			encoded[i] = (uint8)(bits >> (8U * i));
		}
		bytes(b, name, encoded, width);
	} else {
		TEST_CHECK(width <= b->size - b->position);
		for (unsigned i = 0; i < width; i++) {
			bits |= (uint64)b->data[b->position++] << (8U * i);
		}
	}
	if (bits > most) {
		TEST_CHECK(b->expect_refusal);
		b->refused = 1;
		return 0;
	}
	if (b->mode == ATHRILL_STATE_LOAD && field != NULL) {
		if (type == ATHRILL_STATE_TYPE_BOOL) {
			*(int *)field = (int)bits;
		} else if (width == 1U) {
			*(uint8 *)field = (uint8)bits;
		} else if (width == 2U) {
			uint16 word = (uint16)bits;
			memcpy(field, &word, sizeof(word));
		} else if (width == 4U) {
			uint32 word = (uint32)bits;
			memcpy(field, &word, sizeof(word));
		} else {
			memcpy(field, &bits, sizeof(bits));
		}
	}
	return type == ATHRILL_STATE_TYPE_F32 || type == ATHRILL_STATE_TYPE_F64 ? 0U : bits;
}

static void refuse(void *context, const char *reason)
{
	(void)context;
	fprintf(stderr, "Snapshot refused: %s\n", reason);
	exit(EXIT_FAILURE);
}

static void outside(void *context, const char *kind, const char *need)
{
	(void)context;
	TEST_CHECK(kind && need);
}

static void disk(void *context, const char *setting, const char *path)
{
	(void)context;
	TEST_CHECK(setting && path);
}

static void own_setting(void *context, const char *setting)
{
	(void)context;
	TEST_CHECK(setting && *setting);
}

AthrillStateIo state_io(StateBuffer *buffer, AthrillStateMode mode)
{
	buffer->position = 0U;
	buffer->refused = 0;
	buffer->mode = mode;
	if (mode == ATHRILL_STATE_SAVE) {
		buffer->size = 0U;
	}
	return (AthrillStateIo){ATHRILL_STATE_ABI, sizeof(AthrillStateIo), mode, buffer,
		value, bytes, refuse, outside, disk, own_setting};
}

void state_check(const AthrillDeviceStateOps *state, void *original, void *restored)
{
	StateBuffer first = {0}, second = {0};
	AthrillStateIo io = state_io(&first, ATHRILL_STATE_ASK);
	if (state->ask != NULL) {
		state->ask(original, &io);
	}
	state->fields(original, &io);
	io = state_io(&first, ATHRILL_STATE_SAVE);
	state->fields(original, &io);
	io = state_io(&first, ATHRILL_STATE_CHECK);
	state->fields(restored, &io);
	TEST_CHECK(!first.refused && first.position == first.size);
	io = state_io(&first, ATHRILL_STATE_LOAD);
	state->fields(restored, &io);
	TEST_CHECK(!first.refused && first.position == first.size);
	if (state->loaded != NULL) {
		state->loaded(restored);
	}
	io = state_io(&second, ATHRILL_STATE_SAVE);
	state->fields(restored, &io);
	TEST_CHECK(!second.refused && first.size == second.size);
	TEST_CHECK(first.size == 0U || memcmp(first.data, second.data, first.size) == 0);
	free(first.data);
	free(second.data);
}
