/* SPDX-License-Identifier: MIT */
#ifndef BCM_BT_PATCH_H
#define BCM_BT_PATCH_H

#include "hci.h"

#define RAM_BASE 0x200000U
#define RAM_SIZE 0x40000U

typedef struct {
	uint8 ram[RAM_SIZE];
	uint32 bytes, records, first, end;
	std_bool loading, launched;
} BcmPatch;

uint8 bcm_patch_command(BcmPatch *patch, uint16 opcode, const uint8 *data, uint8 length);
void bcm_patch_state(BcmPatch *patch, const AthrillStateIo *io);

#endif
