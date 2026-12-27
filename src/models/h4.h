/* SPDX-License-Identifier: MIT */
#ifndef H4_H
#define H4_H

#include "hci.h"

enum {
	H4_REPLY = 1 + 2 + 255,
	H4_OUTPUT = 4096
};

typedef struct {
	uint8 packet[259];
	uint32 used, needed;
	uint8 output[H4_OUTPUT];
	uint32 head, count;
} H4;

typedef void (*H4Command)(void *context, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply);

/* An event for the host: code, length, parameters. It leaves room for the replies to two commands.
 * FALSE: there is no room. */
std_bool h4_event(H4 *h4, const uint8 *event, uint32 size);
void h4_receive(H4 *h4, uint8 data, H4Command command, void *context);

#endif
