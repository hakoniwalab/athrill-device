/* SPDX-License-Identifier: MIT */
#include "brcm_boot.h"

#include <stdio.h>
#include <string.h>

/* The host writes the image from zero, then the packed variables at
 * the top of RAM. Reads to verify either range do not advance it. */
void brcm_boot_write(BrcmBoot *boot, uint32 address)
{
	if (!boot->variables && address == boot->image_size) {
		boot->image_size++;
		return;
	}
	if (!boot->variables && address > boot->image_size) {
		boot->variables = address;
		boot->end = address;
	}
	if (address != boot->end || !boot->variables) {
		boot->invalid = TRUE;
		return;
	}
	boot->end++;
}

static std_bool valid(const BrcmBoot *boot, const uint8 *ram, uint32 size)
{
	if (boot->invalid || boot->image_size < 4 || boot->end != size ||
	    !boot->variables || boot->variables > size || size - boot->variables < 8) {
		return FALSE;
	}
	const uint8 *token = ram + size - 4;
	uint32 words = token[0] | (token[1] << 8);
	uint32 inverse = token[2] | (token[3] << 8);
	return (words ^ inverse) == 0xffff && words * 4 == size - boot->variables - 4 &&
	       token[-1] == 0;
}

void brcm_boot_release(BrcmBoot *boot, uint8 *ram, uint32 size)
{
	boot->ready = valid(boot, ram, size);
	if (!boot->ready) {
		fprintf(stderr, "INFO: Wi-Fi download has invalid coverage or NVRAM length\n");
		return;
	}
	/* Once the variables have been consumed, the last word points to
	 * the SDPCM shared area. No console or trap record is present. */
	uint32 shared = (boot->image_size + 3) & ~3U;
	if (boot->variables - shared >= 64) {
		memset(ram + shared, 0, 64);
		ram[shared] = 3;
		for (uint32 i = 0; i < 4; i++) {
			ram[size - 4 + i] = (uint8)(shared >> (8 * i));
		}
	}
}
