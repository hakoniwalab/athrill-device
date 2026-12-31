/* Bluetooth Core, Vol 4 Part A. Consume unsupported packets to their end.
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

std_bool h4_to_host(H4 *h4, uint8 type, const uint8 *bytes, uint32 size, std_bool may_be_lost)
{
	uint8 *packet;

	if (h4->count + 1U + size > sizeof(h4->output) - 2U * H4_REPLY - (may_be_lost ? H4_SPARE : 0U)) {
		return FALSE;
	}
	packet = output_end(h4);
	packet[0] = type;
	memcpy(packet + 1, bytes, size);
	h4->count += 1U + size;
	return TRUE;
}

std_bool h4_ready(const H4 *h4)
{
	return h4->count <= sizeof(h4->output) - H4_REPLY;
}

static void complete(H4 *h4, const H4Host *host, void *context)
{
	const uint8 *packet = h4->packet;
	uint16 opcode = (uint16)(packet[1] | (packet[2] << 8U));
	HciReply reply = {0};
	uint8 *event;

	if (!h4_ready(h4)) {
		fprintf(stderr, "INFO: Bluetooth command with no credit\n");
		return;
	}
	host->command(context, opcode, packet + 4U, packet[3], &reply);
	event = output_end(h4);
	event[0] = 4U;
	if (reply.only_status) {
		memcpy(event + 1, (uint8[]){0x0f, 4, reply.status, 1, packet[1], packet[2]}, 6);
		h4->count += 7U;
		return;
	}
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

std_bool h4_receive(H4 *h4, uint8 data, const H4Host *host, void *context)
{
	static const uint8 sizes[] = {0, 4, 5, 4, 3, 5};

	if (!h4->used) {
		if (!data || data >= sizeof(sizes)) {
			fprintf(stderr, "INFO: Bluetooth unknown H4 type %02x\n", data);
			return FALSE;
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
			complete(h4, host, context);
		}
		else if (h4->packet[0] == 2U && h4->used <= sizeof(h4->packet)) {
			host->data(context, h4->packet + 1, h4->used - 1U);
		}
		else {
			fprintf(stderr, "INFO: Bluetooth unexpected H4 packet %02x\n", h4->packet[0]);
		}
		h4->used = 0U;
		return TRUE;
	}
	return FALSE;
}

/* The packets for the host begin at the start of the buffer after a restore. */
uint32 h4_state(H4 *h4, const AthrillStateIo *io)
{
	uint32 used = ATHRILL_STATE_U32(io, h4, used, UINT32_MAX);

	if (used) {
		const uint32 kept = used < sizeof(h4->packet) ? used : sizeof(h4->packet);

		ATHRILL_STATE_U32(io, h4, needed, UINT32_MAX);
		(void)ATHRILL_STATE_U8(io, h4, packet[0], 5U);
		io->bytes(io->context, "packet", h4->packet + 1, kept - 1U);
	}
	uint32 count = ATHRILL_STATE_U32(io, h4, count, sizeof(h4->output));

	if (io->mode == ATHRILL_STATE_LOAD) {
		h4->head = 0U;
	}
	io->bytes(io->context, "output", h4->output + h4->head, count);
	return count;
}
