/* SPDX-License-Identifier: MIT */
#ifndef H4_H
#define H4_H

#include "hci.h"

typedef struct {
	uint8 packet[259];
	uint32 used, needed;
	uint8 output[2 * 258];
	uint32 head, count;
} H4;

typedef void (*H4Command)(void *context, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply);

void h4_receive(H4 *h4, uint8 data, H4Command command, void *context);

#endif
