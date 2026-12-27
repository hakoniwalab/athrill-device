/* SPDX-License-Identifier: MIT */
#ifndef BRCM_EVENTS_H
#define BRCM_EVENTS_H

#include "virtual_ap.h"
#include "sdpcm.h"

enum { BRCM_ESCAN = 69, SCAN_SUCCESS = 0, SCAN_ABORT = 4, SCAN_PARTIAL = 8 };

sint32 brcm_scan_event(Sdpcm *port, const uint8 *mask, const uint8 *mac,
                       uint16 sync, uint8 status, const VirtualAp *ap);

#endif
