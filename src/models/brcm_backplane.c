/* Broadcom AI enumeration and the SDIO function 1 backplane aperture.
 * SPDX-License-Identifier: MIT
 */
#include "brcm_backplane.h"

#include <string.h>

#define CHIPCOMMON 0x18000000U
#define EROM 0x18010000U
#define WRAPPERS 0x18100000U
#define PAGE 0x1000U
#define WINDOW 0x8000U

enum { COMMON, SDIO, CPU, RAM, D11 };

static const struct {
	uint32 id;
	uint32 revision;
} cores[] = {
	{0x800, 40}, {0x829, 12}, {0x82a, 7}, {0x80e, 23}, {0x812, 48}
};

void brcm_backplane_reset(BrcmBackplane *chip)
{
	memset(chip, 0, sizeof(*chip));
	chip->io[COMMON] = 1;
	chip->io[SDIO] = 1;
	chip->io[CPU] = 1;
	chip->io[RAM] = 1;
	chip->io[D11] = 1;
}

static uint32 descriptor(uint32 index)
{
	uint32 core = index / 4;
	if (core >= sizeof(cores) / sizeof(cores[0])) {
		return 0xf;
	}
	switch (index % 4) {
	case 0:
		return 0x4bf00001U | (cores[core].id << 8);
	case 1:
		return (cores[core].revision << 24) | (1U << 19) | (1U << 9) | 1;
	case 2:
		return (CHIPCOMMON + core * PAGE) | 5U;
	default:
		return (WRAPPERS + core * PAGE) | 0x85U;
	}
}

static sint32 local(BrcmBackplane *chip, uint32 address, std_bool write, uint8 *value)
{
	if (address >= 0x1000a && address <= 0x1000c) {
		uint32 shift = 8 * (address - 0x10009);
		if (write) {
			chip->window &= ~(0xffU << shift);
			chip->window |= ((uint32)*value << shift) & 0xffff8000U;
		}
		*value = (uint8)(chip->window >> shift);
		return 0;
	}
	if (address == 0x1000e) {
		if (write) {
			chip->clock = *value & 0x3f;
			if (*value & 0x09) {
				chip->clock |= 0x40;
			}
			if (*value & 0x12) {
				chip->clock |= 0xc0;
			}
		}
		*value = chip->clock;
		return 0;
	}
	if (address == 0x1001f) {
		if (write) {
			chip->sleep = (*value & 1) ? 3 : 0;
		}
		*value = chip->sleep;
		return 0;
	}
	if (address == 0x1000f) {
		if (write) {
			chip->pulls = *value;
		}
		*value = chip->pulls;
		return 0;
	}
	if (address == 0x10009) {
		if (write) {
			chip->device_control = *value;
		}
		*value = chip->device_control;
		return 0;
	}
	if (address == 0x10008) {
		if (write) {
			chip->watermark = *value;
		}
		*value = chip->watermark;
		return 0;
	}
	if (address == 0x1001e) {
		if (write) {
			chip->wakeup = *value;
		}
		*value = chip->wakeup;
		return 0;
	}
	return -1;
}

static sint32 wrapper(BrcmBackplane *chip, uint32 core, uint32 offset, std_bool write, uint8 *value)
{
	uint32 *reg;
	if ((offset & ~3U) == 0x408) {
		reg = &chip->io[core];
	} else if ((offset & ~3U) == 0x800) {
		reg = &chip->reset[core];
	} else if (offset >= 0x804 && offset < 0x808 && !write) {
		*value = 0;
		return 0;
	} else {
		return -1;
	}
	uint32 shift = (offset & 3U) * 8;
	if (write) {
		uint32 previous = *reg;
		*reg = (*reg & ~(0xffU << shift)) | ((uint32)*value << shift);
		if (core == CPU && reg == &chip->reset[CPU] && ((previous ^ *reg) & 1)) {
			if (*reg & 1) {
				chip->boot = (BrcmBoot){0};
				chip->status = 0;
			} else {
				brcm_boot_release(&chip->boot, chip->ram, BRCM_RAM_SIZE);
			}
		}
	}
	*value = (uint8)(*reg >> shift);
	return 0;
}

static sint32 sdio_register(BrcmBackplane *chip, uint32 offset, std_bool write, uint8 *value)
{
	uint32 shift = (offset & 3U) * 8;
	uint32 data = (uint32)*value << shift;
	uint32 *reg;
	switch (offset & ~3U) {
	case 0x20:
		if (write) {
			chip->status &= ~data;
		}
		reg = &chip->status;
		break;
	case 0x24:
		reg = &chip->mask;
		break;
	case 0x40:
		if (write && (data & 2)) {
			chip->status &= ~0x80U;
		}
		*value = 0;
		return 0;
	case 0x48:
		reg = &chip->mailbox;
		break;
	case 0x4c:
		reg = &chip->host_mailbox;
		break;
	default:
		return -1;
	}
	if (write && reg != &chip->status) {
		*reg = (*reg & ~(0xffU << shift)) | data;
	}
	*value = (uint8)(*reg >> shift);
	return 0;
}

static sint32 core_read(BrcmBackplane *chip, uint32 core, uint32 reg, uint32 *word)
{
	if (core == COMMON) {
		switch (reg) {
		case 0:
			*word = 0x1002a9a6;
			return 0;
		case 4:
			*word = 0x10000000;
			return 0;
		case 0xac:
			*word = 0;
			return 0;
		case 0xfc:
			*word = EROM;
			return 0;
		case 0x508:
			*word = chip->sr_control;
			return 0;
		case 0x600:
			*word = chip->pmu_control;
			return 0;
		case 0x604:
			*word = 17;
			return 0;
		}
	}
	if (core == RAM) {
		switch (reg) {
		case 0:
			*word = BRCM_BANKS << 4;
			return 0;
		case 0x10:
			*word = chip->bank;
			return 0;
		case 0x44:
			*word = chip->bank_pda[chip->bank];
			return 0;
		case 0x40:
			*word = BRCM_BANK_SIZE / 8192 - 1;
			return 0;
		}
	}
	return -1;
}

sint32 brcm_backplane_byte(BrcmBackplane *chip, uint32 address, std_bool write, uint8 *value)
{
	if (address >= 0x10000) {
		return local(chip, address, write, value);
	}
	uint32 physical = chip->window | (address & (WINDOW - 1));
	if (physical < BRCM_RAM_SIZE) {
		if (write) {
			if (chip->reset[CPU] & 1) {
				brcm_boot_write(&chip->boot, physical);
			}
			chip->ram[physical] = *value;
		}
		*value = chip->ram[physical];
		return 0;
	}
	uint32 offset = physical & (PAGE - 1);
	uint32 core = (physical - CHIPCOMMON) / PAGE;
	uint32 word;
	if (core == SDIO) {
		return sdio_register(chip, offset, write, value);
	}
	if (physical >= WRAPPERS && physical < WRAPPERS + 5 * PAGE) {
		return wrapper(chip, (physical - WRAPPERS) / PAGE, offset, write, value);
	}
	if (physical >= EROM && physical < EROM + PAGE && !write) {
		word = descriptor(offset / 4);
	} else if (core == COMMON && (offset & ~3U) == 0x508 && write) {
		uint32 shift = (offset & 3U) * 8;
		chip->sr_control = (chip->sr_control & ~(0xffU << shift)) | ((uint32)*value << shift);
		return 0;
	} else if (core == COMMON && (offset & ~3U) == 0x600 && write) {
		uint32 shift = (offset & 3U) * 8;
		chip->pmu_control = (chip->pmu_control & ~(0xffU << shift)) | ((uint32)*value << shift);
		return 0;
	} else if (core == RAM && (offset & ~3U) == 0x44 && write) {
		uint32 shift = (offset & 3U) * 8U;
		uint32 *pda = &chip->bank_pda[chip->bank];
		*pda = (*pda & ~(0xffU << shift)) | ((uint32)*value << shift);
		return 0;
	} else if (core == RAM && (offset & ~3U) == 0x10 && write) {
		if ((offset & 3U) ? *value != 0 : *value >= BRCM_BANKS) {
			return -1;
		}
		if (!(offset & 3U)) {
			chip->bank = *value;
		}
		return 0;
	} else if (write || core_read(chip, core, offset & ~3U, &word) != 0) {
		return -1;
	}
	*value = (uint8)(word >> (8 * (offset & 3U)));
	return 0;
}

static void brcm_boot_state(BrcmBackplane *chip, const AthrillStateIo *io)
{
	uint32 image = ATHRILL_STATE_U32(io, chip, boot.image_size, UINT32_MAX);
	uint32 variables = ATHRILL_STATE_U32(io, chip, boot.variables, UINT32_MAX);

	ATHRILL_STATE_U32(io, chip, boot.end, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, chip, boot.invalid);
	ATHRILL_STATE_BOOL(io, chip, boot.ready);
	if (variables && image >= variables) {
		io->refuse(io->context, "the Wi-Fi image and its variables overlap");
	}
}

void brcm_backplane_state(BrcmBackplane *chip, const AthrillStateIo *io)
{
	brcm_boot_state(chip, io);
	ATHRILL_STATE_U32(io, chip, status, UINT32_MAX);
	ATHRILL_STATE_U32(io, chip, mask, UINT32_MAX);
	ATHRILL_STATE_U32(io, chip, mailbox, UINT32_MAX);
	ATHRILL_STATE_U32(io, chip, host_mailbox, UINT32_MAX);
	ATHRILL_STATE_U8(io, chip, watermark, UINT8_MAX);
	ATHRILL_STATE_U8(io, chip, wakeup, UINT8_MAX);
	ATHRILL_STATE_U32(io, chip, sr_control, UINT32_MAX);
	ATHRILL_STATE_U32(io, chip, window, UINT32_MAX);
	ATHRILL_STATE_U8(io, chip, clock, UINT8_MAX);
	ATHRILL_STATE_U8(io, chip, device_control, UINT8_MAX);
	ATHRILL_STATE_U8(io, chip, pulls, UINT8_MAX);
	ATHRILL_STATE_U8(io, chip, sleep, UINT8_MAX);
	ATHRILL_STATE_U32(io, chip, pmu_control, UINT32_MAX);
	for (uint32 i = 0; i < BRCM_BANKS; i++) {
		ATHRILL_STATE_U32(io, chip, bank_pda[i], UINT32_MAX);
	}
	ATHRILL_STATE_U8(io, chip, bank, BRCM_BANKS - 1U);
	for (uint32 i = 0; i < 5; i++) {
		ATHRILL_STATE_U32(io, chip, io[i], UINT32_MAX);
		ATHRILL_STATE_U32(io, chip, reset[i], UINT32_MAX);
	}
	ATHRILL_STATE_BYTES(io, chip, ram);
}
