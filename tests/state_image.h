/* SPDX-License-Identifier: MIT */
/* What a model saves, as a list of names and values that a test can look at and change. */
#ifndef STATE_IMAGE_H
#define STATE_IMAGE_H

#include "athrill_device_if.h"
#include "test_check.h"

#include <string.h>

typedef struct {
	uint64 words[512];
	char names[512][32];
	uint32 cursor;
	std_bool refused;
	AthrillStateMode mode;
} StateImage;

static uint64 state_image_value(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
{
	StateImage *image = context;
	uint32 size = type == ATHRILL_STATE_TYPE_U8 ? 1U : type == ATHRILL_STATE_TYPE_U16 ? 2U :
		type == ATHRILL_STATE_TYPE_U64 ? 8U : 4U;
	TEST_CHECK(image->cursor < sizeof(image->words) / sizeof(image->words[0]) && strlen(name) < sizeof(image->names[0]));
	uint64 *word = &image->words[image->cursor];
	if (image->mode == ATHRILL_STATE_SAVE) {
		*word = 0;
		memcpy(word, field, size);
	}
	strcpy(image->names[image->cursor++], name);
	if (*word > most) {
		image->refused = TRUE;
		return 0;
	}
	if (image->mode == ATHRILL_STATE_LOAD) {
		memcpy(field, word, size);
	}
	return *word;
}

static void state_image_bytes(void *context, const char *name, void *field, uint64 size)
{
	for (uint64 n = 0; n < size; n++) {
		(void)state_image_value(context, name, ATHRILL_STATE_TYPE_U8, (uint8 *)field + n, UINT8_MAX);
	}
}

static void state_image_refuse(void *context, const char *reason)
{
	TEST_CHECK(reason && *reason);
	((StateImage *)context)->refused = TRUE;
}

static AthrillStateIo state_image_io(StateImage *image, AthrillStateMode mode)
{
	image->mode = mode;
	image->refused = FALSE;
	image->cursor = 0;
	return (AthrillStateIo){ATHRILL_STATE_ABI, sizeof(AthrillStateIo), mode, image, state_image_value, state_image_bytes,
		state_image_refuse};
}

/* FALSE: the model does not take these values. */
static inline std_bool state_image_pass(const AthrillDeviceModelOps *model, void *instance, StateImage *image, AthrillStateMode mode)
{
	AthrillStateIo io = state_image_io(image, mode);
	model->state->fields(instance, &io);
	if (mode == ATHRILL_STATE_LOAD && model->state->loaded) {
		model->state->loaded(instance);
	}
	return !image->refused;
}

typedef struct {
	const char *name;
	uint32 always;
	uint64 mask;	/* 0: others depend on it */
} StateField;

/* The names and their order, and each bit of what nothing else depends on. allowed: what a kind refuses besides bits. */
static inline void state_image_fields(const AthrillDeviceModelOps *model, void *instance, const StateField *fields,
	uint32 count, std_bool (*allowed)(const StateImage *image))
{
	StateImage image = {0};
	uint32 row = 0;
	TEST_CHECK(state_image_pass(model, instance, &image, ATHRILL_STATE_SAVE));
	for (uint32 at = 0; at < image.cursor; at++) {
		for (; row < count && strcmp(image.names[at], fields[row].name); row++) {
			TEST_CHECK(!fields[row].always || (at && !strcmp(image.names[at - 1U], fields[row].name)));
		}
		TEST_CHECK(row < count);
		uint64 old = image.words[at], mask = fields[row].mask;
		for (uint32 b = 0; mask && b < 64U; b++) {
			image.words[at] = old ^ (1ULL << b);
			std_bool ok = !(image.words[at] & ~mask) && allowed(&image);
			TEST_CHECK(state_image_pass(model, instance, &image, ATHRILL_STATE_CHECK) == ok);
			if (ok) {
				StateImage again = {0};
				TEST_CHECK(state_image_pass(model, instance, &image, ATHRILL_STATE_LOAD));
				TEST_CHECK(state_image_pass(model, instance, &again, ATHRILL_STATE_SAVE));
				TEST_CHECK(again.cursor == image.cursor && !memcmp(again.words, image.words, sizeof(image.words)));
			}
		}
		image.words[at] = old;
		row += strstr(fields[row].name, "[at]") ? 0U : 1U;
	}
	for (; row < count; row++) {
		TEST_CHECK(!fields[row].always);
	}
	TEST_CHECK(state_image_pass(model, instance, &image, ATHRILL_STATE_LOAD));
}

/* The place of the n-th value with this name. */
static inline uint32 state_image_find(const StateImage *image, const char *name, uint32 n)
{
	for (uint32 at = 0; at < image->cursor; at++) {
		if (!strcmp(image->names[at], name) && !n--) {
			return at;
		}
	}
	fprintf(stderr, "%s %u: ", name, n);
	TEST_CHECK(!"no such value");
	return 0;
}

#endif
