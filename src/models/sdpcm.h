/* SPDX-License-Identifier: MIT */
#ifndef SDPCM_H
#define SDPCM_H

#include "athrill_device_if.h"

enum { SDPCM_CONTROL, SDPCM_EVENT, SDPCM_DATA };

#define SDPCM_HEADER 12U
#define SDPCM_MAX_PAYLOAD 8192U
#define SDPCM_QUEUE 4U

typedef struct {
	uint8 bytes[SDPCM_HEADER + SDPCM_MAX_PAYLOAD];
	uint32 length;
} SdpcmFrame;

typedef struct {
	SdpcmFrame frames[SDPCM_QUEUE];
	SdpcmFrame incoming;
	uint32 head;
	uint32 count;
	uint32 position;
	uint8 rx_sequence;
	uint8 tx_sequence;
	uint8 tx_limit;
	std_bool synchronized;
} Sdpcm;

typedef struct {
	uint8 channel;
	const uint8 *data;
	uint32 size;
} SdpcmPacket;

void sdpcm_reset(Sdpcm *port);
void sdpcm_abort_read(Sdpcm *port);
sint32 sdpcm_write(Sdpcm *port, const uint8 *data, uint32 size, SdpcmPacket *packet);
sint32 sdpcm_receive(Sdpcm *port, const uint8 *data, uint32 size, SdpcmPacket *packet);
sint32 sdpcm_send(Sdpcm *port, uint8 channel, const uint8 *data, uint32 size);
std_bool sdpcm_room(const Sdpcm *port);
void sdpcm_credit(Sdpcm *port);
void sdpcm_drop_data(Sdpcm *port);
void sdpcm_read(Sdpcm *port, uint8 *data, uint32 size);
void sdpcm_state(Sdpcm *port, const AthrillStateIo *io);

#endif
