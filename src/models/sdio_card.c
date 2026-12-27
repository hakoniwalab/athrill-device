/* SDIO Simplified Specification 3.00, chapters 3–6.
 * SPDX-License-Identifier: MIT
 */
#include "sdio_card.h"
#include "models.h"
#include "tick_request.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RCA 0x00010000U
#define OCR 0x00ff8000U
#define R5_FUNCTION 0x200U
#define R5_RANGE 0x100U
#define R5_ERROR 0x800U
#define CIS_BASE 0x1000U
#define CIS_STEP 0x100U

static const uint16 max_block[] = {32, 64, 512};
static const uint8 default_address[] = {2, 0, 0, 0, 0, 3};

static void update_irq(SdioCard *card)
{
	if (card->chip.boot.ready) {
		card->cccr[5] = (card->chip.status & card->chip.mask) ? 2 : 0;
	}
	uint8 enabled = card->cccr[4];
	if (card->irq) {
		card->irq(card->irq_context, (enabled & 1) && (enabled & card->cccr[5]));
	}
}

static void reset_fmac(SdioCard *card)
{
	VirtualAp ap = card->fmac.ap;
	brcm_fmac_reset(&card->fmac, card->address);
	if (ap.length) {
		card->fmac.ap = ap;
	}
}

static void update_ready(SdioCard *card)
{
	uint8 ready = card->cccr[2] & (card->chip.boot.ready ? 6 : 2);
	if ((ready ^ card->cccr[3]) & 4) {
		sdpcm_reset(&card->port);
		reset_fmac(card);
		if (ready & 4) {
			card->chip.host_mailbox = (4U << 16) | 8U;
			card->chip.status |= 0x80;
		} else {
			card->chip.status = 0;
			card->cccr[5] = 0;
		}
	}
	card->cccr[3] = ready;
	update_irq(card);
}

void sdio_card_irq(SdioCard *card, SdioIrq irq, void *context)
{
	card->irq = irq;
	card->irq_context = context;
	update_irq(card);
}

void sdio_card_pending(SdioCard *card, uint8 pending)
{
	card->cccr[5] = pending & 6;
	update_irq(card);
}

void sdio_card_reset(SdioCard *card)
{
	SdioIrq irq = card->irq;
	void *context = card->irq_context;
	uint8 address[6];
	memcpy(address, card->address, sizeof(address));
	if (!memcmp(address, (uint8[6]){0}, 6)) {
		memcpy(address, default_address, sizeof(address));
	}
	card->transfer = (SdioTransfer){0};
	memset(card->cccr, 0, sizeof(card->cccr));
	memset(card->block_size, 0, sizeof(card->block_size));
	card->selected = FALSE;
	card->card_control = 0;
	memcpy(card->address, address, sizeof(address));
	reset_fmac(card);
	brcm_backplane_reset(&card->chip);
	sdpcm_reset(&card->port);
	sdio_card_irq(card, irq, context);
	card->cccr[0] = 0x22;
	card->cccr[1] = 0x02;
	card->cccr[8] = 0x02;
	card->cccr[0x13] = 1;
}

static uint8 cis_byte(uint32 fn, uint32 offset)
{
	static const uint8 manfid[] = {0x20, 4, 0xd0, 0x02, 0xa6, 0xa9};
	static const uint8 common[] = {0x22, 4, 0, 32, 0, 0x32};
	if (offset < sizeof(manfid)) {
		return manfid[offset];
	}
	offset -= sizeof(manfid);
	if (!fn) {
		return offset < sizeof(common) ? common[offset] : 0xff;
	}
	switch (offset) {
	case 0:
		return 0x22;
	case 1:
		return 42;
	case 2:
		return 1;
	case 3:
		return 1;
	case 14:
		return (uint8)max_block[fn];
	case 15:
		return (uint8)(max_block[fn] >> 8);
	case 30:
		return 100;
	default:
		return offset < 44 ? 0 : 0xff;
	}
}

static uint32 write_cccr(SdioCard *card, uint32 reg, uint8 value)
{
	switch (reg) {
	case 2:
		card->cccr[2] = value & 6;
		update_ready(card);
		break;
	case 4:
		card->cccr[4] = value & 7;
		update_irq(card);
		break;
	case 6:
		if (value & 8) {
			sdio_card_reset(card);
		} else if ((value & 7) > 2) {
			return R5_FUNCTION;
		} else if ((value & 7) == card->transfer.fn) {
			card->transfer = (SdioTransfer){0};
		}
		break;
	case 7:
		if ((value & 3) != 0 && (value & 3) != 2) {
			return R5_ERROR;
		}
		card->cccr[7] = value & 0x83;
		break;
	case 0x13:
		card->cccr[0x13] = 1 | (value & 2);
		break;
	default:
		return R5_ERROR;
	}
	return 0;
}

static uint32 function_zero(SdioCard *card, uint32 address, std_bool write, uint8 value)
{
	uint32 fn = address / 256;
	uint32 reg = address % 256;
	if (fn < 3 && (reg == 0x10 || reg == 0x11)) {
		uint32 shift = (reg - 0x10) * 8;
		if (write) {
			uint32 size = (card->block_size[fn] & ~(0xffU << shift)) | ((uint32)value << shift);
			if (size > max_block[fn]) {
				return R5_RANGE;
			}
			card->block_size[fn] = (uint16)size;
		}
		return (card->block_size[fn] >> shift) & 0xff;
	}
	if (fn < 3 && reg >= 9 && reg <= 11) {
		uint32 pointer = CIS_BASE + fn * CIS_STEP;
		return write ? R5_ERROR : (pointer >> ((reg - 9) * 8)) & 0xff;
	}
	if (address == 0xf1) {
		if (write) {
			card->card_control = value;
		}
		return card->card_control;
	}
	if (fn == 0 && reg < sizeof(card->cccr)) {
		if (write) {
			uint32 error = write_cccr(card, reg, value);
			if (error) {
				return error;
			}
		}
		return card->cccr[reg];
	}
	if (address >= CIS_BASE && address < CIS_BASE + 3 * CIS_STEP) {
		return write ? R5_ERROR : cis_byte((address - CIS_BASE) / CIS_STEP, reg);
	}
	if (fn < 3 && !write) {
		return 0;
	}
	return R5_RANGE;
}

static uint32 access_byte(SdioCard *card, uint32 fn, uint32 address, std_bool write, uint8 value)
{
	if (!fn) {
		return function_zero(card, address, write, value);
	}
	if (!(card->cccr[3] & (1U << fn))) {
		return R5_ERROR;
	}
	if (fn != 1 || brcm_backplane_byte(&card->chip, address, write, &value) != 0) {
		return R5_RANGE;
	}
	return value;
}

static uint32 extended(SdioCard *card, uint32 arg)
{
	uint32 fn = (arg >> 28) & 7;
	uint32 address = (arg >> 9) & 0x1ffff;
	uint32 count = arg & 511;
	std_bool increment = (arg & (1U << 26)) != 0;
	std_bool blocks = (arg & (1U << 27)) != 0;
	if (fn > 2) {
		return R5_FUNCTION;
	}
	if (!card->selected || (fn && !(card->cccr[3] & (1U << fn)))) {
		return R5_ERROR;
	}
	if (blocks && (!count || !card->block_size[fn])) {
		return R5_RANGE;
	}
	uint32 size = blocks ? count * card->block_size[fn] : (count ? count : 512);
	if (increment && size > 0x20000 - address) {
		return R5_RANGE;
	}
	if (fn == 2 && address != 0x8000 && address != 0) {
		return R5_RANGE;
	}
	if (fn == 1 && increment && address < 0x10000 && size > 0x10000 - address) {
		return R5_RANGE;
	}
	card->transfer.fn = fn;
	card->transfer.address = address;
	card->transfer.increment = increment;
	card->transfer.size = size;
	card->transfer.write = (arg >> 31) != 0;
	return 0;
}

static sint32 packet_port(SdioCard *card, uint8 *to, const uint8 *from, uint32 size)
{
	if (to) {
		uint32 count = card->port.count;
		sdpcm_read(&card->port, to, size);
		if (card->fmac.scan.running && card->port.count < count) {
			athrill_model_request_tick(card->resources, card->context);
		}
		return 0;
	}
	SdpcmPacket packet;
	if (card->port.count == SDPCM_QUEUE ||
	    sdpcm_receive(&card->port, from, size, &packet) != 0 ||
	    packet.channel != SDPCM_CONTROL) {
		return -1;
	}
	uint8 reply[SDPCM_MAX_PAYLOAD];
	uint32 length = bcdc_exchange(packet.data, packet.size, reply, sizeof(reply),
	                              brcm_fmac_request, &card->fmac);
	if (!length || sdpcm_send(&card->port, SDPCM_CONTROL, reply, length) != 0) {
		return -1;
	}
	card->chip.status |= 0x40;
	if (card->fmac.scan.running) {
		athrill_model_request_tick(card->resources, card->context);
	}
	return 0;
}

static sint32 transfer_bytes(SdioCard *card, uint8 *to, const uint8 *from, uint32 size)
{
	SdioTransfer *t = &card->transfer;
	for (uint32 i = 0; i < size; i++) {
		uint32 address = t->address + (t->increment ? i : 0);
		uint32 result = access_byte(card, t->fn, address, t->write, from ? from[i] : 0);
		if (result > 255) {
			fprintf(stderr, "INFO: SDIO function %u address %#x failed with R5 %#x\n", t->fn, address, result);
			return -1;
		}
		if (to) {
			to[i] = (uint8)result;
		}
	}
	return 0;
}

static sint32 transfer(SdioCard *card, uint8 *to, const uint8 *from, uint32 size)
{
	SdioTransfer *t = &card->transfer;
	if (!size || size != t->size || t->moved || (from != NULL) != t->write) {
		return -1;
	}
	sint32 status = t->fn == 2 ? packet_port(card, to, from, size) : transfer_bytes(card, to, from, size);
	if (status != 0) {
		return status;
	}
	t->moved = TRUE;
	update_ready(card);
	return 0;
}

static sint32 read_data(void *context, uint8 *data, uint32 size)
{
	return transfer(context, data, NULL, size);
}

static sint32 write_data(void *context, const uint8 *data, uint32 size)
{
	return transfer(context, NULL, data, size);
}

static sint32 done(void *context)
{
	SdioCard *card = context;
	if (!card->transfer.moved) {
		return -1;
	}
	card->transfer = (SdioTransfer){0};
	return 0;
}

static uint32 direct(SdioCard *card, uint32 arg)
{
	uint32 fn = (arg >> 28) & 7;
	uint32 address = (arg >> 9) & 0x1ffff;
	std_bool write = (arg >> 31) != 0;
	uint8 value = (uint8)arg;
	if (fn > 2) {
		return R5_FUNCTION;
	}
	if (!card->selected && (fn || address != 6)) {
		return R5_ERROR;
	}
	uint32 result = access_byte(card, fn, address, write, value);
	if (result < 256 && write && !(arg & (1U << 27))) {
		return value;
	}
	return result;
}

static sint32 command(void *context, uint32 index, uint32 arg, AthrillSdResponse *response)
{
	SdioCard *card = context;
	*response = (AthrillSdResponse){0};
	if (index != 52) {
		card->transfer = (SdioTransfer){0};
	}
	response->kind = ATHRILL_SD_RESPONSE_SHORT;
	response->has_index = TRUE;
	switch (index) {
	case 0:
		sdio_card_reset(card);
		response->kind = ATHRILL_SD_RESPONSE_NONE;
		break;
	case 5:
		response->has_index = FALSE;
		response->words[0] = 0x20000000U | OCR;
		if (arg & OCR) {
			response->words[0] |= 0x80000000U;
		}
		break;
	case 3:
		response->words[0] = RCA | 0x500;
		break;
	case 7:
		card->selected = (arg & 0xffff0000U) == RCA;
		if (!card->selected) {
			return -1;
		}
		response->words[0] = 0x900;
		break;
	case 53:
		response->words[0] = extended(card, arg);
		if (response->words[0]) {
			fprintf(stderr, "INFO: SDIO CMD53 %#x failed with R5 %#x\n", arg, response->words[0]);
		} else {
			response->data = card->transfer.write ? ATHRILL_SD_DATA_WRITE : ATHRILL_SD_DATA_READ;
		}
		break;
	case 52:
		response->words[0] = direct(card, arg);
		if (response->words[0] > 255) {
			fprintf(stderr, "INFO: SDIO CMD52 %#x failed with R5 %#x\n", arg, response->words[0]);
		}
		break;
	default:
		fprintf(stderr, "INFO: SDIO CMD%u has no response\n", index);
		return -1;
	}
	return 0;
}

const AthrillSdCardOps sdio_card_ops = {command, read_data, write_data, done};

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	SdioCard *card = calloc(1, sizeof(*card));
	if (!card) {
		return -1;
	}
	const AthrillDeviceNode *node = args->node;
	if (!args->target_ops || !args->target_ops->time_frequency_hz ||
	    !(card->hz = args->target_ops->time_frequency_hz(args->target))) {
		free(card);
		return -1;
	}
	const void *ssid;
	uint32 length;
	if (node->ops->get_property(node->context, "athrill,ssid", &ssid, &length) == 0) {
		if (length < 2 || length > 33 || ((const uint8 *)ssid)[length - 1] ||
		    memchr(ssid, 0, length - 1) || virtual_ap_init(&card->fmac.ap, ssid, length - 1)) {
			free(card);
			return -1;
		}
	}
	const void *address;
	uint32 size;
	if (node->ops->get_property(node->context, "local-mac-address", &address, &size) == 0) {
		if (size != sizeof(card->address) || (*(const uint8 *)address & 1)) {
			free(card);
			return -1;
		}
		memcpy(card->address, address, size);
	}
	*instance = card;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	SdioCard *card = instance;
	card->resources = args->resources;
	card->context = args->context;
	return args->resources->sd_card_provide(args->context, &sdio_card_ops, instance);
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	SdioCard *card = instance;
	uint32 count = card->port.count;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->next_event_interval = brcm_fmac_tick(&card->fmac, &card->port, now, card->hz);
	if (card->port.count != count) {
		card->chip.status |= 0x40;
		update_irq(card);
	}
	return 0;
}

static sint32 reset(void *instance)
{
	sdio_card_reset(instance);
	return 0;
}

const AthrillDeviceModelOps athrill_device_sdio_card_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "sdio-card", "1", NULL,
	create, free, NULL, NULL, NULL, NULL, connect, reset, tick
};
