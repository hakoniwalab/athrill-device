/* SPDX-License-Identifier: MIT */
#include "virtual_ap.h"

#include <string.h>

static void element(VirtualAp *ap, uint8 type, const uint8 *data, uint8 size)
{
	uint8 *out = ap->elements + ap->element_size;
	out[0] = type;
	out[1] = size;
	memcpy(out + 2, data, size);
	ap->element_size += 2 + size;
}

sint32 virtual_ap_init(VirtualAp *ap, const uint8 *ssid, uint32 length)
{
	if (!ssid || !length || length > sizeof(ap->ssid)) {
		return -1;
	}
	*ap = (VirtualAp){
		.bssid = {0x02, 0, 0, 0, 0, 6},
		.channel = 6,
		.signal = -50,
		.rates = {0x82, 0x84, 0x8b, 0x96, 12, 18, 24, 36, 48, 72, 96, 108}
	};
	ap->length = (uint8)length;
	memcpy(ap->ssid, ssid, length);
	element(ap, 0, ap->ssid, ap->length);
	element(ap, 1, ap->rates, 8);
	element(ap, 3, &ap->channel, 1);
	element(ap, 5, (uint8[]){0, 1, 0, 0}, 4);
	element(ap, 50, ap->rates + 8, 4);
	return 0;
}

void virtual_ap_tune(VirtualAp *ap, uint8 channel)
{
	uint32 at = 0;

	ap->channel = channel;
	while (ap->elements[at] != 3) {
		at += 2U + ap->elements[at + 1];
	}
	ap->elements[at + 2] = channel;
}

std_bool virtual_ap_join(const VirtualAp *ap, const uint8 *ssid, uint32 length,
                         const uint8 *bssid, const uint8 *channels, uint32 count)
{
	const uint8 broadcast[] = {255, 255, 255, 255, 255, 255};
	if (!length || !virtual_ap_matches(ap, ssid, length) ||
	    (bssid && memcmp(bssid, broadcast, 6) && memcmp(bssid, ap->bssid, 6))) {
		return FALSE;
	}
	for (uint32 i = 0; i < count; i++) {
		if (channels[2 * i] == ap->channel && channels[2 * i + 1] == 0x10) {
			return TRUE;
		}
	}
	return !count;
}

std_bool virtual_ap_matches(const VirtualAp *ap, const uint8 *ssid, uint32 length)
{
	return !length || (length == ap->length && !memcmp(ap->ssid, ssid, length));
}
