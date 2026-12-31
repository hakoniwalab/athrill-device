/* SPDX-License-Identifier: MIT */
#ifndef H4_H
#define H4_H

#include "hci.h"

enum {
	H4_REPLY = 1 + 2 + 255,
	H4_OUTPUT = 4096,
	H4_SPARE = 1024		/* for what must not be lost */
};

typedef struct {
	uint8 packet[259];
	uint32 used, needed;
	uint8 output[H4_OUTPUT];
	uint32 head, count;
} H4;

typedef struct {
	void (*command)(void *context, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply);
	/* A packet with data: handle, length, bytes */
	void (*data)(void *context, const uint8 *packet, uint32 size);
} H4Host;

/* A packet for the host: 4 an event, 2 data. It leaves room for the replies to two commands, and one that may be lost
 * leaves more. FALSE: there is no room. */
std_bool h4_to_host(H4 *h4, uint8 type, const uint8 *bytes, uint32 size, std_bool may_be_lost);
/* There is room for the largest reply. */
std_bool h4_ready(const H4 *h4);
/* TRUE on the last byte of a packet. */
std_bool h4_receive(H4 *h4, uint8 data, const H4Host *host, void *context);
/* Returns how many bytes wait for the host. */
uint32 h4_state(H4 *h4, const AthrillStateIo *io);

#endif
