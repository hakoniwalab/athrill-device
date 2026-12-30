/* SPDX-License-Identifier: MIT */
#include "sdpcm.h"

#include <string.h>

void sdpcm_reset(Sdpcm *port)
{
	port->head = 0;
	port->count = 0;
	port->position = 0;
	port->incoming.length = 0;
	port->rx_sequence = 0;
	port->tx_sequence = 0;
	port->tx_limit = SDPCM_QUEUE;
	port->synchronized = FALSE;
}

static uint32 frame_length(const uint8 *data)
{
	uint32 length = data[0] | (data[1] << 8);
	uint32 inverse = data[2] | (data[3] << 8);
	return (length ^ inverse) == 0xffff ? length : 0;
}

static uint32 append(SdpcmFrame *frame, const uint8 *data, uint32 size, uint32 limit)
{
	uint32 space = limit - frame->length;
	uint32 copied = size < space ? size : space;
	memcpy(frame->bytes + frame->length, data, copied);
	frame->length += copied;
	return copied;
}

/* Return the bytes consumed by one packet, or zero while waiting for more. */
sint32 sdpcm_write(Sdpcm *port, const uint8 *data, uint32 size, SdpcmPacket *packet)
{
	SdpcmFrame *frame = &port->incoming;
	uint32 used = 0;
	if (frame->length < 4) {
		used = append(frame, data, size, 4);
		if (frame->length < 4) {
			return 0;
		}
	}
	uint32 length = frame_length(frame->bytes);
	if (length < SDPCM_HEADER || length > sizeof(frame->bytes) || frame->length > length) {
		frame->length = 0;
		return -1;
	}
	used += append(frame, data + used, size - used, length);
	if (frame->length < length) {
		return 0;
	}
	frame->length = 0;
	if (sdpcm_receive(port, frame->bytes, length, packet)) {
		return -1;
	}
	/* A further header can follow immediately or on a word boundary.
	 * Otherwise the rest of this transfer is padding. */
	if (size - used >= 4 && frame_length(data + used)) {
		return (sint32)used;
	}
	uint32 padding = (4 - length % 4) % 4;
	if (padding && size - used >= padding + 4 && frame_length(data + used + padding)) {
		return (sint32)(used + padding);
	}
	return (sint32)size;
}

sint32 sdpcm_receive(Sdpcm *port, const uint8 *data, uint32 size, SdpcmPacket *packet)
{
	if (size < SDPCM_HEADER || port->tx_sequence == port->tx_limit) {
		return -1;
	}
	uint32 length = frame_length(data);
	uint32 offset = data[7];
	uint8 channel = data[5] & 15;
	if (length > size || offset < SDPCM_HEADER ||
	    offset > length || length - offset > SDPCM_MAX_PAYLOAD ||
	    channel > SDPCM_DATA || (port->synchronized && data[4] != port->tx_sequence)) {
		return -1;
	}
	packet->channel = channel;
	packet->data = data + offset;
	packet->size = length - offset;
	port->synchronized = TRUE;
	port->tx_sequence = data[4] + 1;
	return 0;
}

std_bool sdpcm_room(const Sdpcm *port)
{
	return port->count < SDPCM_QUEUE - 1;
}

sint32 sdpcm_send(Sdpcm *port, uint8 channel, const uint8 *data, uint32 size)
{
	if (channel > SDPCM_DATA || size > SDPCM_MAX_PAYLOAD || port->count == SDPCM_QUEUE) {
		return -1;
	}
	SdpcmFrame *frame = &port->frames[(port->head + port->count) % SDPCM_QUEUE];
	frame->length = SDPCM_HEADER + size;
	uint8 *header = frame->bytes;
	memset(header, 0, SDPCM_HEADER);
	header[0] = (uint8)frame->length;
	header[1] = (uint8)(frame->length >> 8);
	header[2] = (uint8)~header[0];
	header[3] = (uint8)~header[1];
	header[4] = port->rx_sequence++;
	header[5] = channel;
	header[7] = SDPCM_HEADER;
	port->tx_limit = port->tx_sequence + SDPCM_QUEUE;
	header[9] = port->tx_limit;
	if (size) {
		memcpy(header + SDPCM_HEADER, data, size);
	}
	port->count++;
	return 0;
}

void sdpcm_credit(Sdpcm *port)
{
	/* The host reads the window from every header, including an empty frame. */
	if (port->count && (port->count > 1 || !port->position)) {
		uint32 last = (port->head + port->count - 1) % SDPCM_QUEUE;
		port->tx_limit = port->tx_sequence + SDPCM_QUEUE;
		port->frames[last].bytes[9] = port->tx_limit;
	} else if ((uint8)(port->tx_limit - port->tx_sequence) <= SDPCM_QUEUE / 2) {
		sdpcm_send(port, SDPCM_DATA, NULL, 0);
	}
}

void sdpcm_drop_data(Sdpcm *port)
{
	uint32 kept = 0;
	for (uint32 i = 0; i < port->count; i++) {
		SdpcmFrame *frame = &port->frames[(port->head + i) % SDPCM_QUEUE];
		if (frame->bytes[5] == SDPCM_DATA && frame->length > SDPCM_HEADER &&
		    (i || !port->position)) {
			port->rx_sequence--;
			continue;
		}
		if (kept != i) {
			SdpcmFrame *dest = &port->frames[(port->head + kept) % SDPCM_QUEUE];
			*dest = *frame;
			dest->bytes[4] -= (uint8)(i - kept);
		}
		kept++;
	}
	port->count = kept;
}

void sdpcm_abort_read(Sdpcm *port)
{
	if (port->position) {
		port->position = 0;
		port->head = (port->head + 1) % SDPCM_QUEUE;
		port->count--;
	}
}

void sdpcm_read(Sdpcm *port, uint8 *data, uint32 size)
{
	/* A block may include padding after a frame. The next header always
	 * starts on a new transfer, even if another packet is queued. */
	memset(data, 0, size);
	if (!port->count) {
		return;
	}
	SdpcmFrame *frame = &port->frames[port->head];
	uint32 remaining = frame->length - port->position;
	uint32 copied = remaining < size ? remaining : size;
	memcpy(data, frame->bytes + port->position, copied);
	port->position += copied;
	if (port->position == frame->length) {
		sdpcm_abort_read(port);
	}
}

/* What was read of the first frame does not matter any more, nor which place in the ring it has. */
void sdpcm_state(Sdpcm *port, const AthrillStateIo *io)
{
	uint32 count = ATHRILL_STATE_U32(io, port, count, SDPCM_QUEUE);
	uint32 position = ATHRILL_STATE_U32(io, port, position, UINT32_MAX);

	if (io->mode == ATHRILL_STATE_LOAD) {
		port->head = 0;
	}
	if (!count && position) {
		io->refuse(io->context, "a part of no Wi-Fi frame was read");
	}
	for (uint32 i = 0; i < count; i++) {
		SdpcmFrame *frame = &port->frames[(port->head + i) % SDPCM_QUEUE];
		uint32 length = ATHRILL_STATE_U32(io, frame, length, sizeof(frame->bytes));
		uint32 start = i ? 0 : position;
		if (start >= length) {
			io->refuse(io->context, "an impossible Wi-Fi frame");
			return;
		}
		io->bytes(io->context, "bytes", frame->bytes + start, length - start);
	}
	uint32 arrived = ATHRILL_STATE_U32(io, port, incoming.length, sizeof(port->incoming.bytes));
	io->bytes(io->context, "incoming.bytes", port->incoming.bytes, arrived);
	ATHRILL_STATE_U8(io, port, rx_sequence, UINT8_MAX);
	ATHRILL_STATE_U8(io, port, tx_sequence, UINT8_MAX);
	ATHRILL_STATE_U8(io, port, tx_limit, UINT8_MAX);
	ATHRILL_STATE_BOOL(io, port, synchronized);
}
