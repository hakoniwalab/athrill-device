/* Broadcom AI enumeration and the SDIO function 1 backplane aperture.
 * Driver behaviour from OpenBSD sys/dev/ic/bwfm.c, sys/dev/ic/bwfmreg.h
 * and sys/dev/sdmmc/if_bwfm_sdio.c (ISC).
 * SPDX-License-Identifier: MIT
 */
#include "brcm_backplane.h"

#include <string.h>

#define CHIPCOMMON 0x18000000U
#define EROM 0x18010000U
#define WRAPPERS 0x18100000U
#define PAGE 0x1000U
#define WINDOW 0x8000U

enum { COMMON, SDIO, CPU, RAM };

static const BrcmChip chips[] = {
	{
		.number = 43430U, .chip_id = 0x1002a9a6U, .card_id = 0xa9a6U, .revision = 2U, .part = 43430U,
		.version = "Athrill BCM43430 simulation 1.0\n",
		.core_count = 5U,
		.cores = {{0x800U, 40U}, {0x829U, 12U}, {0x82aU, 7U}, {0x80eU, 23U}, {0x812U, 48U}},
		.ram_size = BRCM_RAM_SIZE, .banks = BRCM_BANKS
	},
	{
		.number = 43455U, .chip_id = 0x15264345U, .card_id = 0x4345U, .revision = 6U, .part = 0x4345U,
		.version = "Athrill BCM43455 simulation 1.0\n",
		.core_count = 4U,
		.cores = {{0x800U, 40U}, {0x829U, 12U}, {0x83eU, 7U}, {0x812U, 48U}},
		.ram_base = 0x198000U, .ram_size = 0xc8000U, .banks = 4U, .halt_mask = 0x20U
	}
};

const BrcmChip *brcm_chip(uint32 number)
{
	for (uint32 i = 0; i < sizeof(chips) / sizeof(chips[0]); i++) {
		if (chips[i].number == number) {
			return &chips[i];
		}
	}
	return NULL;
}

void brcm_backplane_reset(BrcmBackplane *chip)
{
	const BrcmChip *model = chip->model;
	memset(chip, 0, sizeof(*chip));
	chip->model = model ? model : &chips[0];
	for (uint32 i = 0; i < chip->model->core_count; i++) {
		chip->io[i] = 1U;
	}
}

static uint32 descriptor(const BrcmChip *model, uint32 index)
{
	uint32 core = index / 4U;
	if (core >= model->core_count) {
		return 0xfU;
	}
	switch (index % 4) {
	case 0:
		return 0x4bf00001U | (model->cores[core].id << 8);
	case 1:
		return (model->cores[core].revision << 24) | (1U << 19) | (1U << 9) | 1;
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

static std_bool running(const BrcmBackplane *chip)
{
	return !(chip->reset[CPU] & 1U) && !(chip->io[CPU] & chip->model->halt_mask);
}

static void cpu_changed(BrcmBackplane *chip, std_bool was_running)
{
	if (was_running == running(chip)) {
		return;
	}
	if (was_running) {
		chip->boot = (BrcmBoot){0};
		chip->status = 0;
	} else {
		const BrcmChip *model = chip->model;
		brcm_boot_release(&chip->boot, chip->ram, model->ram_size, model->ram_base,
		                  model->halt_mask ? &chip->vector : NULL);
	}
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
		std_bool was_running = running(chip);
		*reg = (*reg & ~(0xffU << shift)) | ((uint32)*value << shift);
		if (core == CPU) {
			cpu_changed(chip, was_running);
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
			*word = chip->model->chip_id;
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
		case 0x604:
			*word = 17;
			return 0;
		}
	}
	if (core == CPU && chip->model->halt_mask) {
		switch (reg) {
		case 4U:
			*word = chip->model->banks;
			return 0;
		case 0x44U:
			*word = chip->model->ram_size / chip->model->banks / 8192U - 1U;
			return 0;
		}
	}
	if (core == RAM && !chip->model->halt_mask) {
		switch (reg) {
		case 0:
			*word = chip->model->banks << 4;
			return 0;
		case 0x40:
			*word = BRCM_BANK_SIZE / 8192 - 1;
			return 0;
		}
	}
	return -1;
}

static sint32 register_byte(uint32 *reg, uint32 offset, std_bool write, uint8 *value)
{
	uint32 shift = (offset & 3U) * 8U;
	if (write) {
		*reg = (*reg & ~(0xffU << shift)) | ((uint32)*value << shift);
	}
	*value = (uint8)(*reg >> shift);
	return 0;
}

static sint32 index_byte(uint8 *index, uint32 count, uint32 offset, std_bool write, uint8 *value)
{
	if (offset & 3U) {
		if (write && *value) {
			return -1;
		}
		*value = 0;
	} else if (write) {
		if (*value >= count) {
			return -1;
		}
		*index = *value;
	} else {
		*value = *index;
	}
	return 0;
}

static sint32 core_byte(BrcmBackplane *chip, uint32 core, uint32 offset, std_bool write, uint8 *value)
{
	uint32 reg = offset & ~3U;
	std_bool cr4 = chip->model->halt_mask != 0U;
	if (core == SDIO) {
		return sdio_register(chip, offset, write, value);
	}
	if (core == COMMON) {
		switch (reg) {
		case 0x508U:
			return register_byte(&chip->sr_control, offset, write, value);
		case 0x600U:
			return register_byte(&chip->pmu_control, offset, write, value);
		case 0x650U:
			if (cr4) {
				return index_byte(&chip->control_index, 8U, offset, write, value);
			}
			break;
		case 0x654U:
			if (cr4) {
				return register_byte(&chip->control[chip->control_index], offset, write, value);
			}
			break;
		}
	}
	if ((cr4 && core == CPU && reg == 0x40U) || (!cr4 && core == RAM && reg == 0x10U)) {
		return index_byte(&chip->bank, chip->model->banks, offset, write, value);
	}
	if (!cr4 && core == RAM && reg == 0x44U) {
		return register_byte(&chip->bank_pda[chip->bank], offset, write, value);
	}
	uint32 word;
	if (write || core_read(chip, core, reg, &word) != 0) {
		return -1;
	}
	return register_byte(&word, offset, FALSE, value);
}

sint32 brcm_backplane_byte(BrcmBackplane *chip, uint32 address, std_bool write, uint8 *value)
{
	if (address >= 0x10000U) {
		return local(chip, address, write, value);
	}
	const BrcmChip *model = chip->model;
	uint32 physical = chip->window | (address & (WINDOW - 1U));
	uint32 at = physical - model->ram_base;
	if (at < model->ram_size) {
		if (write) {
			if (!running(chip)) {
				brcm_boot_write(&chip->boot, at);
			}
			chip->ram[at] = *value;
		}
		*value = chip->ram[at];
		return 0;
	}
	if (model->halt_mask && physical < 4U) {
		return register_byte(&chip->vector, physical, write, value);
	}
	uint32 offset = physical & (PAGE - 1U);
	if (physical >= WRAPPERS && physical < WRAPPERS + model->core_count * PAGE) {
		return wrapper(chip, (physical - WRAPPERS) / PAGE, offset, write, value);
	}
	if (physical >= EROM && physical < EROM + PAGE && !write) {
		uint32 word = descriptor(model, offset / 4U);
		return register_byte(&word, offset, FALSE, value);
	}
	return core_byte(chip, (physical - CHIPCOMMON) / PAGE, offset, write, value);
}

static std_bool brcm_boot_state(BrcmBackplane *chip, const AthrillStateIo *io)
{
	uint32 image = ATHRILL_STATE_U32(io, chip, boot.image_size, UINT32_MAX);
	uint32 variables = ATHRILL_STATE_U32(io, chip, boot.variables, UINT32_MAX);

	uint32 end = ATHRILL_STATE_U32(io, chip, boot.end, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, chip, boot.invalid);
	std_bool ready = ATHRILL_STATE_BOOL(io, chip, boot.ready);
	if (chip->model->halt_mask && (image > chip->model->ram_size || end > chip->model->ram_size ||
	    (variables && end <= variables) || (!variables && end))) {
		io->refuse(io->context, "invalid Wi-Fi download offsets");
	}
	if (variables && image >= variables) {
		io->refuse(io->context, "the Wi-Fi image and its variables overlap");
	}
	return ready;
}

void brcm_backplane_state(BrcmBackplane *chip, const AthrillStateIo *io)
{
	std_bool ready = brcm_boot_state(chip, io);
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
	if (!chip->model->halt_mask) {
		for (uint32 i = 0; i < BRCM_BANKS; i++) {
			ATHRILL_STATE_U32(io, chip, bank_pda[i], UINT32_MAX);
		}
	}
	ATHRILL_STATE_U8(io, chip, bank, chip->model->banks - 1U);
	for (uint32 i = 0; i < chip->model->core_count; i++) {
		uint32 control = ATHRILL_STATE_U32(io, chip, io[i], UINT32_MAX);
		uint32 reset = ATHRILL_STATE_U32(io, chip, reset[i], UINT32_MAX);
		if (chip->model->halt_mask && i == CPU && ready && ((control & chip->model->halt_mask) || (reset & 1U))) {
			io->refuse(io->context, "the Wi-Fi processor is halted");
		}
	}
	if (chip->model->halt_mask) {
		ATHRILL_STATE_U32(io, chip, vector, UINT32_MAX);
		ATHRILL_STATE_U8(io, chip, control_index, 7U);
		for (uint32 i = 0; i < 8U; i++) {
			ATHRILL_STATE_U32(io, chip, control[i], UINT32_MAX);
		}
	}
	io->bytes(io->context, "ram", chip->ram, chip->model->ram_size);
}
