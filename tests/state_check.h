/* SPDX-License-Identifier: MIT */
#ifndef ATHRILL_DEVICE_STATE_CHECK_H
#define ATHRILL_DEVICE_STATE_CHECK_H

#include "athrill_device_if.h"

typedef struct {
	uint8 *data;
	size_t size;
	size_t position;
	AthrillStateMode mode;
	int expect_refusal, refused;
} StateBuffer;

/* Start with a zeroed buffer. Free its data when done. */
AthrillStateIo state_io(StateBuffer *buffer, AthrillStateMode mode);
/* The second instance has been started for a restore. */
void state_check(const AthrillDeviceStateOps *state, void *original, void *restored);

#endif
