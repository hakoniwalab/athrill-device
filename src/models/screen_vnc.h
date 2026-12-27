/*
 * A view of the Raspberry Pi's framebuffer (screen_vnc.c).
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DEVICE_SCREEN_VNC_H
#define ATHRILL_DEVICE_SCREEN_VNC_H

#include "athrill_device_if.h"

typedef struct ScreenVnc ScreenVnc;

typedef struct {
	uint32 width;
	uint32 height;
	uint32 virtual_width;
	uint32 virtual_height;
	uint32 depth;
	uint32 order;
	uint32 alpha;
	uint32 pitch;
	uint32 x;
	uint32 y;
	uint32 overscan[4];		/* top, bottom, left, right */
	uint32 address;			/* Arm address, without the GPU alias */
	std_bool blank;
} ScreenFrame;

typedef struct {
	std_bool key;
	uint32 keysym;
	std_bool down;
	uint32 buttons;
	uint32 x;
	uint32 y;
} ScreenEvent;

/* Called on the server thread. A NULL event ends the viewer's session. */
typedef void (*ScreenInput)(void *context, const ScreenEvent *event);

/* The desktop has a fixed size. A zero port lets the OS choose one. */
ScreenVnc *screen_vnc_open(uint16 *port, uint32 width, uint32 height, ScreenInput input, void *context);
void screen_vnc_close(ScreenVnc *screen);
/* Only the CPU thread calls this. The frame is NULL until allocated. */
void screen_vnc_tick(ScreenVnc *screen, const ScreenFrame *frame, const AthrillDeviceTargetOps *ops, void *target);

#if defined(ATHRILL_DEVICE_NET_TESTING) && !defined(_WIN32)
#include "net.h"
ScreenVnc *screen_vnc_test_open(NetSocket socket, uint32 width, uint32 height, ScreenInput input, void *context);
sint32 mailbox_test_open_screen(void *instance, NetSocket socket);
#endif

#endif
