/* SDIO Simplified Specification 3.00, chapters 3–6.
 * Driver behaviour from OpenBSD sys/dev/ic/bwfm.c, sys/dev/ic/bwfmreg.h
 * and sys/dev/sdmmc/if_bwfm_sdio.c (ISC).
 * SPDX-License-Identifier: MIT
 */
#include "sdio_card.h"
#include "models.h"
#include "tick_request.h"
#include "athrill_clock_rate.h"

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
#define FRAME_CONTROL 0x1000dU
#define WRITE_COUNT 0x10019U
#define READ_COUNT 0x1001bU
#define CABLE_KEY "DEVICE_CONFIG_WIFI_TCP_PORT"

enum { TERMINATE_READ = 1, TERMINATE_WRITE = 2 };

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
	card->fmac.model = card->chip.model;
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
	card->next_check = 0;
	card->selected = FALSE;
	card->card_control = 0;
	memcpy(card->address, address, sizeof(address));
	brcm_backplane_reset(&card->chip);
	reset_fmac(card);
	sdpcm_reset(&card->port);
	sdio_card_irq(card, irq, context);
	card->cccr[0] = 0x22;
	card->cccr[1] = 0x02;
	card->cccr[8] = 0x02;
	card->cccr[0x13] = 1;
}

static uint8 cis_byte(const BrcmChip *model, uint32 fn, uint32 offset)
{
	const uint8 manfid[] = {0x20, 4, 0xd0, 0x02, (uint8)model->card_id, (uint8)(model->card_id >> 8)};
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

static void finish_read(SdioCard *card, uint32 count)
{
	if (card->port.count < count && (card->fmac.scan.running || card->fmac.pending_count ||
	    (card->link && count >= SDPCM_QUEUE - 1))) {
		card->next_check = 0;
		athrill_model_request_tick(card->resources, card->context);
	}
}

static void terminate(SdioCard *card, uint8 flags)
{
	if (flags & TERMINATE_WRITE) {
		card->port.incoming.length = 0;
	}
	if (flags & TERMINATE_READ) {
		uint32 count = card->port.count;
		sdpcm_abort_read(&card->port);
		finish_read(card, count);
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
		} else {
			if ((value & 7) == 2) {
				terminate(card, TERMINATE_READ | TERMINATE_WRITE);
			}
			if ((value & 7) == card->transfer.fn) {
				card->transfer = (SdioTransfer){0};
			}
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
		return write ? R5_ERROR : cis_byte(card->chip.model, (address - CIS_BASE) / CIS_STEP, reg);
	}
	if (fn < 3 && !write) {
		return 0;
	}
	return R5_RANGE;
}

static uint32 frame_register(SdioCard *card, uint32 address, std_bool write, uint8 value)
{
	if (address == FRAME_CONTROL) {
		if (write) {
			terminate(card, value);
		}
		return 0;
	}
	if (write) {
		return R5_ERROR;
	}
	uint32 count = card->port.incoming.length;
	if (address >= READ_COUNT) {
		count = card->port.position;
		if (count) {
			count = card->port.frames[card->port.head].length - count;
		}
	}
	return address == WRITE_COUNT || address == READ_COUNT ? count & 255 : count >> 8;
}

static uint32 access_byte(SdioCard *card, uint32 fn, uint32 address, std_bool write, uint8 value)
{
	if (!fn) {
		return function_zero(card, address, write, value);
	}
	if (!(card->cccr[3] & (1U << fn))) {
		return R5_ERROR;
	}
	if (fn == 1 && (address == FRAME_CONTROL || (address >= WRITE_COUNT && address <= READ_COUNT + 1))) {
		return frame_register(card, address, write, value);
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
	if (fn == 2 && (address >= 0x10000 || (increment && size > 0x10000 - address))) {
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

static void receive(SdioCard *card)
{
	if (!card->link) {
		return;
	}
	uint8 frame[ETHERNET_FRAME_MAX];
	for (uint32 i = 0; i < 256 && (!card->fmac.joined || sdpcm_room(&card->port)); i++) {
		uint32 size = ethernet_link_receive(card->link, frame);
		if (!size) {
			break;
		}
		brcm_data_rx(&card->fmac, &card->port, frame, size);
	}
}

static void send_data(SdioCard *card, const SdpcmPacket *packet)
{
	const uint8 *frame;
	uint32 size = brcm_data_tx(&card->fmac, packet, &frame);
	if (size && card->link) {
		ethernet_link_send(card->link, frame, size);
	}
	sdpcm_credit(&card->port);
}

static sint32 handle_packet(SdioCard *card, const SdpcmPacket *packet)
{
	if (packet->channel == SDPCM_DATA) {
		send_data(card, packet);
		if (card->port.count) {
			card->chip.status |= 0x40;
		}
		return 0;
	}
	if (packet->channel != SDPCM_CONTROL) {
		return -1;
	}
	std_bool joined = card->fmac.joined;
	if (!joined) {
		receive(card);
	}
	uint8 reply[SDPCM_MAX_PAYLOAD];
	uint32 length = bcdc_exchange(packet->data, packet->size, reply, sizeof(reply),
	                              brcm_fmac_request, &card->fmac);
	if (joined && !card->fmac.joined) {
		sdpcm_drop_data(&card->port);
	}
	if (!length || sdpcm_send(&card->port, SDPCM_CONTROL, reply, length) != 0) {
		return -1;
	}
	card->chip.status |= 0x40;
	if (card->fmac.scan.running || card->fmac.pending_count) {
		athrill_model_request_tick(card->resources, card->context);
	}
	return 0;
}

static sint32 packet_port(SdioCard *card, uint8 *to, const uint8 *from, uint32 size)
{
	if (to) {
		uint32 count = card->port.count;
		sdpcm_read(&card->port, to, size);
		finish_read(card, count);
		return 0;
	}
	while (size) {
		SdpcmPacket packet;
		if (card->port.count == SDPCM_QUEUE) {
			return -1;
		}
		sint32 used = sdpcm_write(&card->port, from, size, &packet);
		if (used <= 0) {
			return used;
		}
		if (handle_packet(card, &packet)) {
			return -1;
		}
		size -= (uint32)used;
		from += used;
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

static sint32 plug_in(SdioCard *card, const AthrillDeviceCreateArgs *args)
{
	const char *key = CABLE_KEY;
	const char *text;
	if (!args->target_ops->host_value || args->target_ops->host_value(args->target, key, &text)) {
		return 0;
	}
	char *end;
	unsigned long port = strtoul(text, &end, 10);
	if (end == text || *end || !port || port > 65535) {
		fprintf(stderr, "%s: %s is not a port\n", args->node->path, key);
		return -1;
	}
	card->link = ethernet_link_open((uint32)port);
	return card->link ? 0 : -1;
}

static void destroy(void *instance)
{
	SdioCard *card = instance;
	ethernet_link_close(card->link);
	free(card);
}

static const BrcmChip *card_model(const AthrillDeviceNode *node)
{
	const void *data;
	uint32 size;
	if (node->ops->get_property(node->context, "athrill,chip", &data, &size) != 0) {
		return brcm_chip(43430U);
	}
	uint32 number;
	if (size == 4U && node->ops->get_u32 && !node->ops->get_u32(node->context, "athrill,chip", 0U, &number)) {
		const BrcmChip *model = brcm_chip(number);
		if (model) {
			return model;
		}
	}
	fprintf(stderr, "%s: athrill,chip must be 43430 or 43455\n", node->path);
	return NULL;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const BrcmChip *model = card_model(node);
	if (!model) {
		return -1;
	}
	SdioCard *card = calloc(1, sizeof(*card));
	if (!card) {
		return -1;
	}
	card->chip.model = model;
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
	if (plug_in(card, args)) {
		free(card);
		return -1;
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
	/* Like the W5500, sample the cable at 100 us deadlines. The link
	 * has no arrival callback. A full FIFO waits for a completed read. */
	if (card->link && sdpcm_room(&card->port)) {
		if (now >= card->next_check) {
			receive(card);
			card->next_check = now + athrill_clocks_of_counts_up((AthrillClockRate){card->hz}, 1, 10000);
		}
		uint64 delay = card->next_check - now;
		if (delay < result->next_event_interval) {
			result->next_event_interval = delay;
		}
	}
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

static void ask(void *instance, const AthrillStateIo *io)
{
	const SdioCard *card = instance;

	if (card->link) {
		io->outside(io->context, "Wi-Fi over TCP", CABLE_KEY);
	}
}

static void fields(void *instance, const AthrillStateIo *io)
{
	SdioCard *card = instance;

	ATHRILL_STATE_U64(io, card, next_check);
	ATHRILL_STATE_BOOL(io, card, transfer.moved);
	if (ATHRILL_STATE_U32(io, card, transfer.size, UINT32_MAX)) {
		ATHRILL_STATE_U32(io, card, transfer.fn, 2U);
		ATHRILL_STATE_U32(io, card, transfer.address, UINT32_MAX);
		ATHRILL_STATE_BOOL(io, card, transfer.write);
		ATHRILL_STATE_BOOL(io, card, transfer.increment);
	}
	ATHRILL_STATE_BOOL(io, card, selected);
	ATHRILL_STATE_U8(io, card, cccr[2], UINT8_MAX);
	ATHRILL_STATE_U8(io, card, cccr[3], UINT8_MAX);
	ATHRILL_STATE_U8(io, card, cccr[4], UINT8_MAX);
	ATHRILL_STATE_U8(io, card, cccr[5], UINT8_MAX);
	ATHRILL_STATE_U8(io, card, cccr[7], UINT8_MAX);
	ATHRILL_STATE_U8(io, card, cccr[0x13], UINT8_MAX);
	ATHRILL_STATE_U8(io, card, card_control, UINT8_MAX);
	for (uint32 i = 0; i < 3; i++) {
		ATHRILL_STATE_U16(io, card, block_size[i], UINT16_MAX);
	}
	brcm_backplane_state(&card->chip, io);
	sdpcm_state(&card->port, io);
	brcm_fmac_state(&card->fmac, io);
}

/* Who was at the other end of the cable is not there any more. The guest is told that the connection ended, so that
 * it connects again. Without a cable all goes on as if nothing had happened. */
static void loaded(void *instance)
{
	SdioCard *card = instance;

	if (card->link && brcm_fmac_cut(&card->fmac)) {
		sdpcm_drop_data(&card->port);
	}
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "athrill,sdio-card", 1, ask, fields, loaded, NULL
};

const AthrillDeviceModelOps athrill_device_sdio_card_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "sdio-card", "1", NULL,
	create, destroy, NULL, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state
};
