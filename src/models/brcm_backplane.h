/* SPDX-License-Identifier: MIT */
#ifndef BRCM_BACKPLANE_H
#define BRCM_BACKPLANE_H

#include "athrill_device_if.h"
#include "brcm_boot.h"

#define BRCM_BANKS 8U
#define BRCM_BANK_SIZE 65536U
#define BRCM_RAM_SIZE (BRCM_BANKS * BRCM_BANK_SIZE)

typedef struct {
	BrcmBoot boot;
	uint32 status;
	uint32 mask;
	uint32 mailbox;
	uint32 host_mailbox;
	uint8 watermark;
	uint8 wakeup;
	uint32 sr_control;
	uint32 window;
	uint8 clock;
	uint8 device_control;
	uint8 pulls;
	uint8 sleep;
	uint32 pmu_control;
	uint32 bank_pda[BRCM_BANKS];
	uint8 bank;
	uint32 io[5];
	uint32 reset[5];
	uint8 ram[BRCM_RAM_SIZE];
} BrcmBackplane;

void brcm_backplane_reset(BrcmBackplane *chip);
sint32 brcm_backplane_byte(BrcmBackplane *chip, uint32 address, std_bool write, uint8 *value);
void brcm_backplane_state(BrcmBackplane *chip, const AthrillStateIo *io);

#endif
