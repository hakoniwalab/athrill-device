/* What the link layer needs from the chip around it, and the frames on the air (docs/bluetooth.md).
 * SPDX-License-Identifier: MIT
 */
#ifndef LE_PORT_H
#define LE_PORT_H

#include "athrill_clock_rate.h"
#include "athrill_device_if.h"

typedef struct {
	uint64 (*now)(void *context);
	/* A frame at the clock now, or after this radio's last one. It is on the air for usec. Returns the clock of its end. */
	uint64 (*send)(void *context, const uint8 *frame, uint32 size, uint32 usec);
	/* A packet for the host: 4 an event (code, length, parameters), 2 data. FALSE: no room.
	 * One that may be lost leaves room for the others. */
	std_bool (*to_host)(void *context, uint8 type, const uint8 *packet, uint32 size, std_bool may_be_lost);
	/* The tick has a new deadline. */
	void (*wake)(void *context);
} LePortOps;

typedef struct {
	const LePortOps *ops;
	void *context;
	AthrillClockRate rate;
	const uint8 *event_mask;	/* of the LE events */
} LePort;

typedef struct {
	uint8 type;			/* 0 public, 1 random */
	uint8 value[6];
} LeAddress;

enum {
	LE_FRAME_VERSION = 1,
	LE_FRAME_ADVERTISING = 1,
	LE_FRAME_CONNECT = 2,
	LE_FRAME_CONNECTION = 3
};

static inline uint64 le_clocks(const LePort *port, uint64 usec)
{
	return athrill_clocks_of_counts_up(port->rate, usec, ATHRILL_USEC_PER_SECOND);
}

static inline uint16 le_get16(const uint8 *data)
{
	return (uint16)(data[0] | (data[1] << 8U));
}

static inline void le_put16(uint8 *data, uint16 value)
{
	data[0] = (uint8)value;
	data[1] = (uint8)(value >> 8U);
}

/* packet: code, length, parameters. An event that must not be lost. */
void le_event(const LePort *port, const uint8 *packet);
/* The same for an LE event, with its number at packet[2], if the host wants it */
void le_meta_event(const LePort *port, const uint8 *packet);

#endif
