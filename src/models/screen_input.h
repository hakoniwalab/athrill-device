/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#ifndef ATHRILL_DEVICE_SCREEN_INPUT_H
#define ATHRILL_DEVICE_SCREEN_INPUT_H

#include "screen_vnc.h"

#include <pthread.h>
#include <stdatomic.h>

#define SCREEN_INPUT_EVENTS 64U

typedef struct {
	uint8 usage;
	std_bool down;
	uint16 x;
	uint16 y;
	uint8 buttons;
	sint32 wheel;
	std_bool move;
} ScreenInputEvent;

typedef struct {
	const AthrillDeviceInputOps *ops;
	void *instance;
	uint32 width;
	uint32 height;
	atomic_int ends;
	atomic_int pending;
	pthread_mutex_t mutex;
	uint32 count;
	ScreenInputEvent events[SCREEN_INPUT_EVENTS];
	/* Only the server thread tracks the viewer's held keys and buttons. */
	std_bool held[0xE8];
	uint32 buttons;
	uint16 x;
	uint16 y;
} ScreenInputQueue;

void screen_input_event(void *context, const ScreenEvent *event);
void screen_input_tick(ScreenInputQueue *input);

#endif
