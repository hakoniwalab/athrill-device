/* Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef INPUT_LIST_H
#define INPUT_LIST_H

#include "athrill_state.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * A device setting "ms:...,ms:...", sorted by time, that gives a part its inputs. After a restore the entries until the
 * saved time have to be the same, so that none is made too late. Later ones can differ.
 * text: the valid list, or NULL. now_usec: of the clock that the part compares the entries with.
 */
void input_list_state(const AthrillStateIo *io, const char *setting, const char *text, uint64_t now_usec);

#ifdef __cplusplus
}
#endif

#endif
