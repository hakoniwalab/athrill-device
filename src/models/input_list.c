/* Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "input_list.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* FNV-1a of the entries until then */
static uint64_t entries_until(const char *text, uint64_t usec)
{
	uint64_t hash = 14695981039346656037ULL;
	while (text != NULL && *text != '\0' && strtoull(text, NULL, 10) <= usec / 1000U) {
		size_t length = strcspn(text, ",");
		for (size_t i = 0; i < length; i++) {
			hash = (hash ^ (uint8_t)text[i]) * 1099511628211ULL;
		}
		hash = (hash ^ ',') * 1099511628211ULL;
		text += length + (text[length] == ',');
	}
	return hash;
}

void input_list_state(const AthrillStateIo *io, const char *setting, const char *text, uint64_t now_usec)
{
	io->own_setting(io->context, setting);
	uint64_t until = io->value(io->context, "input_list.until", ATHRILL_STATE_TYPE_U64, &now_usec, UINT64_MAX);
	uint64_t mine = entries_until(text, until);
	uint64_t entries = io->value(io->context, "input_list.entries", ATHRILL_STATE_TYPE_U64, &mine, UINT64_MAX);
	if (entries != mine) {
		char reason[160];
		snprintf(reason, sizeof(reason), "%s: the entries until %" PRIu64 " ms have to be the same, later ones can differ",
			setting, until / 1000U);
		io->refuse(io->context, reason);
	}
}
