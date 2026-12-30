/* A small computer on an Ethernet that lives in the simulation: docs/design/state/echo-host.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ECHO_HOST_H
#define ECHO_HOST_H

#include "athrill_clock_rate.h"
#include "athrill_device_if.h"

enum { ECHO_HOST_CONNECTIONS = 4, ECHO_HOST_ROOM = 4096, ECHO_HOST_FRAME_MAX = 1514 };

/* One TCP connection to port 7 */
typedef struct {
	std_bool used;
	std_bool syn;		/* our SYN is not acknowledged */
	std_bool ending;	/* the other end sends no more */
	std_bool fin;		/* our FIN is sent */
	uint32 port;		/* of the other end */
	uint32 una;		/* our first byte that is not acknowledged */
	uint32 next;		/* the byte that we want next */
	uint32 window;		/* what the other end takes */
	uint32 mss;
	uint32 count;		/* bytes in data, from una on */
	uint32 sent;		/* of them sent */
	uint32 tries;
	uint64 due;		/* when we send again, 0: nothing is under way */
	uint8 data[ECHO_HOST_ROOM];
} EchoConnection;

typedef struct {
	AthrillClockRate rate;
	void (*send)(void *context, const uint8 *frame, uint32 size);
	void *context;

	uint8 guest[6];		/* who spoke last */
	uint32 packets;		/* sent, the identification of the next one */
	EchoConnection connections[ECHO_HOST_CONNECTIONS];
} EchoHost;

void echo_host_reset(EchoHost *host);
/* A frame without its check sequence */
void echo_host_hear(EchoHost *host, const uint8 *frame, uint32 size, uint64 now);
/* The clock at which it has something to do, or ATHRILL_DEVICE_NO_EVENT */
uint64 echo_host_due(const EchoHost *host);
void echo_host_tick(EchoHost *host, uint64 now);
void echo_host_state(EchoHost *host, const AthrillStateIo *io);

#endif
