/*
 * A view of a board's display (screen_vnc.c).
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
	const uint8 *pixels;		/* model storage, or NULL for Arm memory */
	uint32 scale;			/* integer enlargement, zero means one */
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

/* Missing settings give zero. */
sint32 screen_vnc_port(const AthrillDeviceTargetOps *ops, void *target, const char *path, uint16 *port, std_bool *wait);

/* The desktop has a fixed size. A zero port lets the OS choose one. */
ScreenVnc *screen_vnc_open(uint16 *port, std_bool wait, uint32 width, uint32 height, ScreenInput input, void *context);
void screen_vnc_close(ScreenVnc *screen);
/* Only the CPU thread calls this. The frame is NULL until allocated. */
void screen_vnc_tick(ScreenVnc *screen, const ScreenFrame *frame, const AthrillDeviceTargetOps *ops, void *target);

#if defined(ATHRILL_DEVICE_NET_TESTING) && !defined(_WIN32)
#include "net.h"
ScreenVnc *screen_vnc_test_open(NetSocket socket, uint32 width, uint32 height, ScreenInput input, void *context);
ScreenVnc *screen_vnc_test_open_wait(NetSocket first, NetSocket retry, uint32 width, uint32 height);
sint32 athrill_device_test_open_panel(AthrillDeviceRuntime *runtime, NetSocket socket);
sint32 st7586s_test_open_screen(void *instance, NetSocket socket);
sint32 mailbox_test_open_screen(void *instance, NetSocket socket);
#endif

#endif
