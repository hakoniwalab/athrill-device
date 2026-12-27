/* SPDX-License-Identifier: MIT */
#ifndef BRCM_DATA_H
#define BRCM_DATA_H

#include "brcm_fmac.h"
#include "ethernet_link.h"

uint32 brcm_data_tx(BrcmFmac *fmac, const SdpcmPacket *packet, const uint8 **frame);
sint32 brcm_data_rx(BrcmFmac *fmac, Sdpcm *port, const uint8 *frame, uint32 size);

#endif
