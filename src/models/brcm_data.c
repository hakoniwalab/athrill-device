/* SPDX-License-Identifier: MIT */
#include "brcm_data.h"

#include <string.h>

enum { BDC_HEADER = 4, BDC_VERSION = 0x20 };

static std_bool valid_size(uint32 size)
{
	return size >= ETHERNET_FRAME_MIN && size <= ETHERNET_FRAME_MAX;
}

uint32 brcm_data_tx(BrcmFmac *fmac, const SdpcmPacket *packet, const uint8 **frame)
{
	const uint8 *data = packet->data;
	if (!fmac->joined || packet->channel != SDPCM_DATA || packet->size < BDC_HEADER ||
	    (data[0] & 0xf0) != BDC_VERSION || (data[2] & 15)) {
		return 0;
	}
	uint32 offset = BDC_HEADER + data[3] * 4;
	if (offset > packet->size || !valid_size(packet->size - offset)) {
		return 0;
	}
	*frame = data + offset;
	fmac->tx_packets++;
	fmac->tx_bytes += packet->size - offset;
	return packet->size - offset;
}

static std_bool accepts(const BrcmFmac *fmac, const uint8 *address)
{
	if (!(address[0] & 1)) {
		return !memcmp(address, fmac->mac, 6);
	}
	if (!memcmp(address, (uint8[]){255, 255, 255, 255, 255, 255}, 6) || fmac->allmulti) {
		return TRUE;
	}
	for (uint32 i = 4; i + 6 <= fmac->multicast_size; i += 6) {
		if (!memcmp(address, fmac->multicast + i, 6)) {
			return TRUE;
		}
	}
	return FALSE;
}

sint32 brcm_data_rx(BrcmFmac *fmac, Sdpcm *port, const uint8 *frame, uint32 size)
{
	if (!fmac->joined || !valid_size(size) || !accepts(fmac, frame)) {
		return 0;
	}
	if (!sdpcm_room(port)) {
		return -1;
	}
	uint8 data[BDC_HEADER + ETHERNET_FRAME_MAX] = {BDC_VERSION};
	memcpy(data + BDC_HEADER, frame, size);
	if (sdpcm_send(port, SDPCM_DATA, data, BDC_HEADER + size)) {
		return -1;
	}
	fmac->rx_packets++;
	fmac->rx_bytes += size;
	if (frame[0] & 1) {
		fmac->rx_multicast++;
	}
	return 0;
}
