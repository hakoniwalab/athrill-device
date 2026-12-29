/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#ifndef ATHRILL_DEVICE_SCREEN_INPUT_H
#define ATHRILL_DEVICE_SCREEN_INPUT_H

#include "screen_vnc.h"

#include <pthread.h>
#include <stdatomic.h>

#define SCREEN_INPUT_EVENTS 64U
#define SCREEN_INPUT_USAGES 0xE8U
/* A restore releases all keys and buttons, also behind a full queue. */
#define SCREEN_INPUT_ROOM (SCREEN_INPUT_EVENTS + SCREEN_INPUT_USAGES + 1U)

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
	ScreenInputEvent events[SCREEN_INPUT_ROOM];
	/* What the viewer holds. The server's thread changes it, with the mutex held. */
	std_bool held[SCREEN_INPUT_USAGES];
	uint32 buttons;
	uint16 x;
	uint16 y;
	std_bool restored;	/* and what is held was not released yet */
} ScreenInputQueue;

sint32 screen_input_init(ScreenInputQueue *input);
sint32 screen_input_connect(ScreenInputQueue *input, const AthrillDeviceNode *node,
	const AthrillDeviceConnectArgs *args, uint32 width, uint32 height);
void screen_input_close(ScreenInputQueue *input, ScreenVnc *screen);
void screen_input_event(void *context, const ScreenEvent *event);
void screen_input_tick(ScreenInputQueue *input);
void screen_input_state(ScreenInputQueue *input, const AthrillStateIo *io);
void screen_input_loaded(ScreenInputQueue *input);

#endif
