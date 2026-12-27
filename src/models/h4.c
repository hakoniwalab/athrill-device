/* Bluetooth Core, Vol 4 Part A. Consume unsupported data packets to their end.
 * SPDX-License-Identifier: MIT
 */
#include "h4.h"

#include <stdio.h>
#include <string.h>

/* Moves the packets to the start of the buffer. Returns the place after them. */
static uint8 *output_end(H4 *h4)
{
	if (h4->head) {
		memmove(h4->output, h4->output + h4->head, h4->count);
		h4->head = 0U;
	}
	return h4->output + h4->count;
}

std_bool h4_event(H4 *h4, const uint8 *event, uint32 size)
{
	uint8 *packet;

	if (h4->count + 1U + size > sizeof(h4->output) - 2U * H4_REPLY) {
		return FALSE;
	}
	packet = output_end(h4);
	packet[0] = 4U;
	memcpy(packet + 1, event, size);
	h4->count += 1U + size;
	return TRUE;
}

static void complete(H4 *h4, H4Command command, void *context)
{
	const uint8 *packet = h4->packet;
	uint16 opcode = (uint16)(packet[1] | (packet[2] << 8U));
	HciReply reply = {0};
	uint8 *event;

	if (h4->count > sizeof(h4->output) - H4_REPLY) {
		fprintf(stderr, "INFO: Bluetooth command with no credit\n");
		return;
	}
	command(context, opcode, packet + 4U, packet[3], &reply);
	event = output_end(h4);
	event[0] = 4U;
	event[1] = 0x0eU;
	event[2] = (uint8)(4U + reply.length);
	event[3] = 1U;
	event[4] = packet[1];
	event[5] = packet[2];
	event[6] = reply.status;
	memcpy(event + 7U, reply.data, reply.length);
	h4->count += 7U + reply.length;
}

static uint32 payload(const uint8 *packet)
{
	switch (packet[0]) {
	case 1:
	case 3:
		return packet[3];
	case 2:
		return packet[3] | (packet[4] << 8U);
	case 5:
		return packet[3] | ((packet[4] & 0x3fU) << 8U);
	default:
		return packet[2];
	}
}

void h4_receive(H4 *h4, uint8 data, H4Command command, void *context)
{
	static const uint8 sizes[] = {0, 4, 5, 4, 3, 5};

	if (!h4->used) {
		if (!data || data >= sizeof(sizes)) {
			fprintf(stderr, "INFO: Bluetooth unknown H4 type %02x\n", data);
			return;
		}
		h4->needed = sizes[data];
	}
	if (h4->used < sizeof(h4->packet)) {
		h4->packet[h4->used] = data;
	}
	h4->used++;
	if (h4->used == sizes[h4->packet[0]]) {
		h4->needed += payload(h4->packet);
	}
	if (h4->used == h4->needed) {
		if (h4->packet[0] == 1U) {
			complete(h4, command, context);
		}
		else {
			fprintf(stderr, "INFO: Bluetooth unexpected H4 packet %02x\n", h4->packet[0]);
		}
		h4->used = 0U;
	}
}
