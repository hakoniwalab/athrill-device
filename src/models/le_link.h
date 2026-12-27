/* The link layer of Bluetooth LE: advertising and scanning (Bluetooth Core, Vol 6 Part B).
 * The frames on the air are in docs/bluetooth.md.
 * SPDX-License-Identifier: MIT
 */
#ifndef LE_LINK_H
#define LE_LINK_H

#include "athrill_clock_rate.h"
#include "athrill_device_if.h"

#define LE_DATA_MAX 31U
#define LE_SEEN_MAX 32U

/* What the controller needs from the chip around it */
typedef struct {
	uint64 (*now)(void *context);
	/* The next frame of this radio, not before now. It is on the air for usec. */
	void (*send)(void *context, const uint8 *frame, uint32 size, uint32 usec);
	/* An event for the host: code, length, parameters. FALSE: no room, it is lost. */
	std_bool (*event)(void *context, const uint8 *event, uint32 size);
	/* le_link_tick has a new deadline. */
	void (*wake)(void *context);
} LePortOps;

typedef struct {
	const LePortOps *ops;
	void *context;
	AthrillClockRate rate;
} LePort;

typedef struct {
	uint8 type;			/* 0 public, 1 random */
	uint8 value[6];
} LeAddress;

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

typedef struct {
	uint16 interval, window;	/* 625 us */
	uint8 active;
	uint8 own_type;
	std_bool enabled;
	std_bool filter;
	uint64 since;
	LeSeen seen[LE_SEEN_MAX];
	uint32 seen_count;
} LeScanner;

typedef struct {
	LePort port;
	uint8 public_address[6];
	uint8 random_address[6];
	uint8 event_mask[8];
	LeAdvertiser advertiser;
	LeScanner scanner;
	uint32 lost_reports;
	uint32 bad_frames;
} LeLink;

/* Everything but the port and the public address */
void le_link_reset(LeLink *link);
void le_link_advertise(LeLink *link, std_bool enable);
void le_link_scan(LeLink *link, std_bool enable, std_bool filter);
/* A frame that started at the clock start */
void le_link_receive(LeLink *link, uint64 start, const uint8 *frame, uint32 size);
/* Does what is due. Returns the clock of the next thing to do, or ATHRILL_DEVICE_NO_EVENT. */
uint64 le_link_tick(LeLink *link, uint64 now);

#endif
