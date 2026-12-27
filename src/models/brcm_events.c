/* SPDX-License-Identifier: MIT */
#include "brcm_events.h"

#include <string.h>

static void le16(uint8 *p, uint16 value)
{
	p[0] = (uint8)value;
	p[1] = (uint8)(value >> 8);
}

static void le32(uint8 *p, uint32 value)
{
	le16(p, (uint16)value);
	le16(p + 2, (uint16)(value >> 16));
}

static void be16(uint8 *p, uint16 value)
{
	p[0] = (uint8)(value >> 8);
	p[1] = (uint8)value;
}

static void be32(uint8 *p, uint32 value)
{
	be16(p, (uint16)(value >> 16));
	be16(p + 2, (uint16)value);
}

static uint32 bss_info(uint8 *bss, const VirtualAp *ap)
{
	const uint16 fixed = 128;
	uint32 length = fixed + ap->element_size;
	le32(bss, 109);
	le32(bss + 4, length);
	memcpy(bss + 8, ap->bssid, 6);
	le16(bss + 14, 100);
	le16(bss + 16, 1);
	bss[18] = ap->length;
	memcpy(bss + 19, ap->ssid, ap->length);
	le32(bss + 52, sizeof(ap->rates));
	memcpy(bss + 56, ap->rates, sizeof(ap->rates));
	le16(bss + 72, 0x1000 | ap->channel);
	bss[76] = 1;
	le16(bss + 78, (uint16)ap->signal);
	bss[88] = ap->channel;
	le16(bss + 116, fixed);
	le32(bss + 120, ap->element_size);
	memcpy(bss + fixed, ap->elements, ap->element_size);
	return length;
}

sint32 brcm_scan_event(Sdpcm *port, const uint8 *mask, const uint8 *mac,
                       uint16 sync, uint8 status, const VirtualAp *ap)
{
	if (!(mask[BRCM_ESCAN / 8] & (1U << (BRCM_ESCAN % 8)))) {
		return 0;
	}
	enum { BCDC = 4, ETHERNET = 14, VENDOR = 10, EVENT = 48, ESCAN = 12 };
	uint8 frame[BCDC + ETHERNET + VENDOR + EVENT + ESCAN + 128 + sizeof(ap->elements) + 2] = {0};
	uint8 *eth = frame + BCDC;
	uint8 *vendor = eth + ETHERNET;
	uint8 *event = vendor + VENDOR;
	uint8 *scan = event + EVENT;
	uint32 length = ESCAN;
	if (status == SCAN_PARTIAL) {
		length += bss_info(scan + ESCAN, ap);
		le16(scan + 10, 1);
	}
	le32(scan, length);
	le32(scan + 4, 1);
	le16(scan + 8, sync);

	frame[0] = 0x20;
	memcpy(eth, mac, 6);
	memcpy(eth + 6, mac, 6);
	eth[6] ^= 2;
	be16(eth + 12, 0x886c);
	be16(vendor, 0x8001);
	be16(vendor + 2, VENDOR - 4 + EVENT + length + 2);
	vendor[6] = 0x10;
	vendor[7] = 0x18;
	be16(vendor + 8, 1);
	be16(event, 2);
	be32(event + 4, BRCM_ESCAN);
	be32(event + 8, status);
	be32(event + 20, length);
	memcpy(event + 24, mac, 6);
	memcpy(event + 30, "wlan0", 5);
	return sdpcm_send(port, SDPCM_EVENT, frame, BCDC + ETHERNET + VENDOR + EVENT + length + 2);
}
