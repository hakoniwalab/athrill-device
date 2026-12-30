/* SPDX-License-Identifier: MIT */
#ifndef VIRTUAL_AP_H
#define VIRTUAL_AP_H

#include "athrill_device_if.h"

typedef struct {
	uint8 ssid[32];
	uint8 length;
	uint8 bssid[6];
	uint8 channel;
	int16_t signal;
	uint8 rates[12];
	uint8 elements[64];
	uint8 element_size;
} VirtualAp;

sint32 virtual_ap_init(VirtualAp *ap, const uint8 *ssid, uint32 length);
/* The same on another channel, 1 to 13 */
void virtual_ap_tune(VirtualAp *ap, uint8 channel);
std_bool virtual_ap_join(const VirtualAp *ap, const uint8 *ssid, uint32 length,
                         const uint8 *bssid, const uint8 *channels, uint32 count);
std_bool virtual_ap_matches(const VirtualAp *ap, const uint8 *ssid, uint32 length);

#endif
