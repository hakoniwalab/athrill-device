/* One connection of Bluetooth LE: its events, the packets in both directions and LL Control (Bluetooth Core, Vol 6 Part B).
 * SPDX-License-Identifier: MIT
 */
#ifndef LE_CONNECTION_H
#define LE_CONNECTION_H

#include "le_port.h"

enum {
	LE_HANDLE = 0x40,
	LE_LOCAL_FEATURES = 1U << 3,	/* Peripheral-initiated Features Exchange */
	LE_PACKET_MAX = 27,		/* without the data length extension */
	LE_ACL_PACKETS = 8,		/* the host may have that many here */
	LE_QUEUE = 16			/* they, and LL Control. A power of two */
};

typedef struct {
	uint16 interval;		/* 1.25 ms */
	uint16 latency;
	uint16 timeout;			/* 10 ms */
} LeTiming;

typedef struct {
	uint8 kind;			/* 1 the rest of a packet of L2CAP, 2 its beginning, 3 LL Control */
	uint8 length;
	uint8 bytes[LE_PACKET_MAX];
} LePacket;

typedef struct {
	std_bool sent, known, asked;
	uint8 status;
	uint8 value[8];
} LeExchange;

typedef struct {
	std_bool open;
	uint8 role;			/* 0 central, 1 peripheral */
	uint32 access;			/* tells the connections on the air apart */
	LeAddress peer;
	LeTiming timing;

	uint64 base;			/* the anchor of event base_event. The others are counted from it. */
	uint16 base_event;
	uint16 event;			/* the next one */
	uint64 anchor;
	std_bool heard;
	uint64 heard_at;

	/* [first, next) were sent and are not acknowledged, [next, end) wait. */
	LePacket queue[LE_QUEUE];
	uint8 first, next, end;
	uint8 silent_events;		/* since the last acknowledgement */
	uint8 expected;			/* the number of the peer's next packet */

	std_bool ending;		/* the host asked for the end */
	uint8 ended;			/* the peer ended it, for this reason */
	LeExchange version, features;
	std_bool changing;
	uint16 instant;
	LeTiming change;
} LeConnection;

/* The first event is at the clock anchor. */
void le_connection_open(LeConnection *connection, const LePort *port, uint8 role, const LeAddress *peer, uint32 access,
	const LeTiming *timing, uint64 anchor);
std_bool le_timing_is_valid(const LeTiming *timing);
/* From the host. FALSE: not possible now. */
std_bool le_connection_send(LeConnection *connection, const uint8 *acl, uint32 size);
std_bool le_connection_end(LeConnection *connection, const LePort *port, uint8 reason);
std_bool le_connection_change(LeConnection *connection, const LeTiming *timing);
void le_connection_ask(LeConnection *connection, const LePort *port, LeExchange *what);
/* A frame of the kind connection that started at the clock start. FALSE: it is not valid. */
std_bool le_connection_receive(LeConnection *connection, const LePort *port, uint64 start, const uint8 *frame, uint32 size);
uint64 le_connection_tick(LeConnection *connection, const LePort *port, uint64 now);
void le_connection_state(LeConnection *connection, const AthrillStateIo *io);

#endif
