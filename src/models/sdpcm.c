/* SPDX-License-Identifier: MIT */
#include "sdpcm.h"

#include <string.h>

void sdpcm_reset(Sdpcm *port)
{
	port->head = 0;
	port->count = 0;
	port->position = 0;
	port->rx_sequence = 0;
	port->tx_sequence = 0;
	port->tx_limit = SDPCM_QUEUE;
	port->synchronized = FALSE;
}

sint32 sdpcm_receive(Sdpcm *port, const uint8 *data, uint32 size, SdpcmPacket *packet)
{
	if (size < SDPCM_HEADER || port->tx_sequence == port->tx_limit) {
		return -1;
	}
	uint32 length = data[0] | (data[1] << 8);
	uint32 inverse = data[2] | (data[3] << 8);
	uint32 offset = data[7];
	uint8 channel = data[5] & 15;
	if ((length ^ inverse) != 0xffff || length > size || offset < SDPCM_HEADER ||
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
	memcpy(header + SDPCM_HEADER, data, size);
	port->count++;
	return 0;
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
		port->position = 0;
		port->head = (port->head + 1) % SDPCM_QUEUE;
		port->count--;
	}
}
