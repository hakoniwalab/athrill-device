/* The link layer of Bluetooth LE: advertising, scanning and the way into a connection (Bluetooth Core, Vol 6 Part B).
 * The frames on the air are in docs/bluetooth.md.
 * SPDX-License-Identifier: MIT
 */
#ifndef LE_LINK_H
#define LE_LINK_H

#include "le_connection.h"

#define LE_DATA_MAX 31U
#define LE_SEEN_MAX 32U

typedef struct {
	uint8 length;
	uint8 bytes[LE_DATA_MAX];
} LeData;

typedef struct {
	uint16 interval;		/* 625 us */
	uint8 type;			/* as in LE Set Advertising Parameters */
	uint8 own_type;
	uint8 channels;
	LeData data, response;
	std_bool enabled;
	uint64 next;
	uint32 random;
} LeAdvertiser;

typedef struct {
	LeAddress address;
	uint8 event;
} LeSeen;

/* Listens at the beginning of each interval, on one channel after the other */
typedef struct {
	uint16 interval, window;	/* 625 us */
	uint64 since;
} LeListening;

typedef struct {
	LeListening listening;
	uint8 active;
	uint8 own_type;
	std_bool enabled;
	std_bool filter;
	LeSeen seen[LE_SEEN_MAX];
	uint32 seen_count;
} LeScanner;

typedef struct {
	std_bool enabled;
	std_bool cancelled;
	LeListening listening;
	uint8 own_type;
	LeAddress peer;
	LeTiming timing;
	uint32 connections;		/* so far. Each one has another access address. */
} LeInitiator;

typedef struct {
	LePort port;
	uint8 public_address[6];
	uint8 random_address[6];
	uint32 rand_state;
	uint8 event_mask[8];
	LeAdvertiser advertiser;
	LeScanner scanner;
	LeInitiator initiator;
	LeConnection connection;
	uint32 lost_reports;
	uint32 bad_frames;
} LeLink;

/* Everything but the port and the public address */
void le_link_reset(LeLink *link);
uint32 le_random(uint32 *state);
void le_link_advertise(LeLink *link, std_bool enable);
void le_link_scan(LeLink *link, std_bool enable, std_bool filter);
/* Connects to the initiator's peer when it advertises. */
void le_link_connect(LeLink *link);
/* FALSE: there is nothing to cancel. */
std_bool le_link_cancel(LeLink *link);
/* A frame that started at the clock start */
void le_link_receive(LeLink *link, uint64 start, const uint8 *frame, uint32 size);
/* Does what is due. Returns the clock of the next thing to do, or ATHRILL_DEVICE_NO_EVENT. */
uint64 le_link_tick(LeLink *link, uint64 now);
void le_link_state(LeLink *link, const AthrillStateIo *io);

#endif
