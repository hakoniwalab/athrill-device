/* Driver behaviour from OpenBSD sys/dev/ic/bwfm.c, sys/dev/ic/bwfmreg.h
 * and sys/dev/sdmmc/if_bwfm_sdio.c (ISC).
 * SPDX-License-Identifier: MIT
 */
#ifndef BRCM_BOOT_H
#define BRCM_BOOT_H

#include "athrill_device_if.h"

typedef struct {
	uint32 image_size;
	uint32 variables;
	uint32 end;
	std_bool invalid;
	std_bool ready;
} BrcmBoot;

void brcm_boot_write(BrcmBoot *boot, uint32 address);
void brcm_boot_release(BrcmBoot *boot, uint8 *ram, uint32 size, uint32 base, const uint32 *vector);

#endif
