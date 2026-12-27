/* SPDX-License-Identifier: MIT */
#ifndef BRCM_EVENTS_H
#define BRCM_EVENTS_H

#include "virtual_ap.h"
#include "sdpcm.h"

enum { BRCM_ESCAN = 69, SCAN_SUCCESS = 0, SCAN_ABORT = 4, SCAN_PARTIAL = 8 };

enum { BRCM_SET_SSID = 0, BRCM_AUTH = 3, BRCM_ASSOC = 7, BRCM_DISASSOC = 11, BRCM_LINK = 16 };

typedef struct {
	uint8 type;
	uint8 status;
	uint32 reason;
	std_bool link;
} BrcmEvent;

uint32 brcm_bss_info(uint8 *bss, const VirtualAp *ap);
sint32 brcm_link_event(Sdpcm *port, const uint8 *mask, const uint8 *mac,
                       const uint8 *bssid, BrcmEvent event);
sint32 brcm_scan_event(Sdpcm *port, const uint8 *mask, const uint8 *mac,
                       uint16 sync, uint8 status, const VirtualAp *ap);

#endif
