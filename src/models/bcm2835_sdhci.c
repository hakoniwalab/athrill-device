/* BCM2835 ARM Peripherals, chapter 5. The Arasan interface pairs the
 * transfer mode with the command in a single 32-bit write.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_protocol_sd.h"
#include "tick_request.h"
#include "sdio_card.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BLOCK 0x04U
#define ARG 0x08U
#define COMMAND 0x0cU
#define RESPONSE 0x10U
#define DATA 0x20U
#define PRESENT 0x24U
#define CONTROL 0x28U
#define CLOCK 0x2cU
#define STATUS 0x30U
#define ENABLE 0x34U
#define SIGNAL 0x38U
#define CAPABILITIES 0x40U
#define VERSION 0xfcU

#define CMD_BUSY 1U
#define DATA_BUSY 2U
#define READ_READY (1U << 11)
#define WRITE_READY (1U << 10)
#define RESET_ALL (1U << 24)
#define RESET_CMD (1U << 25)
#define RESET_DATA (1U << 26)
#define CMD_DONE 1U
#define DATA_DONE 2U
#define WRITE_IRQ 16U
#define READ_IRQ 32U
#define CARD_IRQ 256U
#define ERROR (1U << 15)
#define CMD_TIMEOUT (1U << 16)
#define CMD_INDEX (1U << 19)
#define DATA_ERROR (1U << 20)
#define CMD_ERRORS 0x000f0000U
#define DATA_ERRORS 0x07f00000U

typedef struct {
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillDeviceIrqLine irq;
	std_bool level;
	std_bool dat1;
	std_bool has_dma;
	std_bool dreq;
	uint64 base;
	uint64 input_hz;
	uint64 deadline;
	uint32 reg[64];
	AthrillSdProtocol *card;
	uint8 *buffer;
	uint32 length;
	uint32 position;
	uint32 block_size;
	std_bool reading;
} Host;

static void update_irq(Host *h)
{
	uint32 status = h->reg[STATUS / 4];
	if (h->dat1 && (h->reg[ENABLE / 4] & CARD_IRQ)) {
		status |= CARD_IRQ;
	} else {
		status &= ~CARD_IRQ;
	}
	if (status & (CMD_ERRORS | DATA_ERRORS)) {
		status |= ERROR;
	} else {
		status &= ~ERROR;
	}
	h->reg[STATUS / 4] = status;
	std_bool level = (status & h->reg[SIGNAL / 4]) != 0U;
	if (level != h->level) {
		h->level = level;
		h->ops->irq_set(h->target, h->irq, level);
	}
}

static void card_irq(void *context, std_bool level)
{
	Host *h = context;
	h->dat1 = level;
	update_irq(h);
}

static void raise_status(Host *h, uint32 bits)
{
	h->reg[STATUS / 4] |= bits & h->reg[ENABLE / 4];
	update_irq(h);
}

static void request_dma(Host *h, std_bool active)
{
	if (h->has_dma && h->dreq != active) {
		h->dreq = active;
		h->resources->dma_request(h->context, "rx-tx", active);
	}
}

static void drop_data(Host *h)
{
	request_dma(h, FALSE);
	free(h->buffer);
	h->buffer = NULL;
	h->length = 0;
	h->position = 0;
	h->reg[PRESENT / 4] &= ~(DATA_BUSY | READ_READY | WRITE_READY | 0x700U);
}

static void reset_lines(Host *h, uint32 flags)
{
	if (flags & RESET_ALL) {
		memset(h->reg, 0, sizeof(h->reg));
		h->reg[PRESENT / 4] = 0x01ff0000U;
		h->reg[CAPABILITIES / 4] = 0x01240000U | ((uint32)(h->input_hz / 1000000U) << 8);
		h->reg[VERSION / 4] = 0x99020000U;
		flags |= RESET_CMD | RESET_DATA;
	}
	if (flags & RESET_CMD) {
		h->deadline = 0;
		h->reg[PRESENT / 4] &= ~CMD_BUSY;
		h->reg[STATUS / 4] &= ~(CMD_DONE | CMD_ERRORS);
	}
	if (flags & RESET_DATA) {
		drop_data(h);
		h->reg[STATUS / 4] &= ~(DATA_DONE | READ_IRQ | WRITE_IRQ | DATA_ERRORS);
	}
	update_irq(h);
}

static void timeout(Host *h)
{
	uint64 now = h->ops->time_now(h->target);
	uint64 delay = h->ops->time_frequency_hz(h->target) / 10000U + 1U;
	h->deadline = now + delay;
	athrill_model_request_tick(h->resources, h->context);
}

static void data_error(Host *h)
{
	drop_data(h);
	raise_status(h, DATA_ERROR);
}

static void ready(Host *h)
{
	h->reg[PRESENT / 4] |= h->reading ? READ_READY | 0x200U : WRITE_READY | 0x100U;
	if (!(h->reg[COMMAND / 4] & 1U)) {
		raise_status(h, h->reading ? READ_IRQ : WRITE_IRQ);
	}
}

static void start_data(Host *h, uint32 value, AthrillSdDataDirection direction)
{
	uint32 block = h->reg[BLOCK / 4];
	h->block_size = block & 0xfffU;
	uint32 count = value & 2U ? block >> 16 : 1U;
	h->reading = (value & 16U) != 0U;
	if (!count || !h->block_size || h->block_size > 2048U || count > 512U ||
	    direction != (h->reading ? ATHRILL_SD_DATA_READ : ATHRILL_SD_DATA_WRITE)) {
		data_error(h);
		return;
	}
	h->length = count * h->block_size;
	h->buffer = malloc(h->length);
	if (!h->buffer || (h->reading && athrill_sd_read(h->card, h->buffer, h->length) != 0)) {
		data_error(h);
		return;
	}
	h->reg[PRESENT / 4] |= DATA_BUSY;
	ready(h);
	request_dma(h, TRUE);
}

static uint32 move_word(Host *h, uint32 word, std_bool reading)
{
	if (!h->buffer || reading != h->reading) {
		fprintf(stderr, "INFO: SDHCI unexpected DATA %s\n", reading ? "read" : "write");
		data_error(h);
		return 0;
	}
	uint32 left = h->block_size - h->position % h->block_size;
	if (h->reg[COMMAND / 4] & 1U) {
		left = h->length - h->position;
	}
	uint32 bytes = left < 4U ? left : 4U;
	for (uint32 i = 0; i < bytes; i++) {
		if (reading) {
			word |= (uint32)h->buffer[h->position] << (i * 8U);
		} else {
			h->buffer[h->position] = (uint8)(word >> (i * 8U));
		}
		h->position++;
	}
	if (h->position == h->length) {
		if ((!reading && athrill_sd_write(h->card, h->buffer, h->length) != 0) ||
		    athrill_sd_transfer_done(h->card) != 0) {
			data_error(h);
		} else {
			drop_data(h);
			raise_status(h, DATA_DONE);
		}
	} else if (bytes == left) {
		ready(h);
	}
	return word;
}

static void command(Host *h, uint32 value)
{
	uint32 index = (value >> 24) & 63U;
	uint32 arg = h->reg[ARG / 4];
	AthrillSdResponse response;
	if ((h->reg[PRESENT / 4] & CMD_BUSY) ||
	    ((h->reg[PRESENT / 4] & DATA_BUSY) && (value & 0x200000U))) {
		raise_status(h, CMD_INDEX);
		return;
	}
	h->reg[COMMAND / 4] = value;
	h->reg[PRESENT / 4] |= CMD_BUSY;
	if (h->card == NULL || athrill_sd_command(h->card, index, arg, &response) != 0) {
		if ((value & 0x30000U) != 0U) {
			timeout(h);
			return;
		}
	} else {
		uint32 type = (value >> 16) & 3U;
		if ((type == 1U && response.kind != ATHRILL_SD_RESPONSE_LONG) ||
		    (type >= 2U && response.kind != ATHRILL_SD_RESPONSE_SHORT) ||
		    ((value & 0x100000U) && !response.has_index)) {
			h->reg[PRESENT / 4] &= ~CMD_BUSY;
			raise_status(h, CMD_INDEX);
			return;
		}
		memcpy(&h->reg[RESPONSE / 4], response.words, sizeof(response.words));
		if ((value & 0x200000U) && response.data == ATHRILL_SD_DATA_NONE) {
			data_error(h);
		} else if (value & 0x200000U) {
			start_data(h, value, response.data);
		} else if (type == 3U) {
			raise_status(h, DATA_DONE);
		}
	}
	h->reg[PRESENT / 4] &= ~CMD_BUSY;
	raise_status(h, CMD_DONE);
}

static void write_register(Host *h, uint32 offset, uint32 value)
{
	switch (offset) {
	case DATA:
		move_word(h, value, FALSE);
		break;
	case COMMAND:
		command(h, value);
		break;
	case CLOCK:
		reset_lines(h, value);
		if (!(value & RESET_ALL)) {
			h->reg[CLOCK / 4] = (value & 0x00fffffdU) | ((value & 1U) << 1);
		}
		break;
	case STATUS:
		h->reg[STATUS / 4] &= ~value;
		update_irq(h);
		break;
	case ENABLE:
	case SIGNAL:
		h->reg[offset / 4] = value;
		update_irq(h);
		break;
	case BLOCK:
	case ARG:
	case CONTROL:
	case 0x3c:
		h->reg[offset / 4] = value;
		break;
	default:
		fprintf(stderr, "INFO: SDHCI write to unsupported register %#x\n", offset);
		raise_status(h, CMD_INDEX);
		break;
	}
}

static std_bool valid(Host *h, uint64 address, uint32 size)
{
	return size == 4U && address >= h->base && address - h->base < 0x100U && !(address & 3U);
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Host *h = instance;
	if (!valid(h, address, size)) {
		fprintf(stderr, "INFO: SDHCI invalid access at %#llx size %u\n", (unsigned long long)address, size);
		return -1;
	}
	uint32 offset = (uint32)(address - h->base);
	*value = offset == DATA ? move_word(h, 0, TRUE) : h->reg[offset / 4];
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Host *h = instance;
	if (!valid(h, address, size)) {
		fprintf(stderr, "INFO: SDHCI invalid access at %#llx size %u\n", (unsigned long long)address, size);
		return -1;
	}
	uint32 offset = (uint32)(address - h->base);
	write_register(h, offset, (uint32)value);
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), read_mmio, write_mmio
};

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	uint64 base, size;
	if (!args->target_ops || !args->target_ops->irq_set || !args->target_ops->time_now ||
	    !args->target_ops->time_frequency_hz || !node->ops->get_reg ||
	    node->ops->get_reg(node->context, 0, &base, &size) != 0 || size < 0x100U) {
		return -1;
	}
	Host *h = calloc(1, sizeof(*h));
	if (!h) {
		return -1;
	}
	uint32 cell;
	h->has_dma = node->ops->get_u32 && node->ops->get_u32(node->context, "dmas", 0, &cell) == 0;
	h->base = base;
	h->ops = args->target_ops;
	h->target = args->target;
	*instance = h;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Host *h = instance;
	h->resources = args->resources;
	h->context = args->context;
	if ((h->has_dma && !h->resources->dma_request) ||
	    h->resources->struct_size < offsetof(AthrillDeviceResourceOps, pci_function_provide) ||
	    !h->resources->get_fixed_clock ||
	    h->resources->get_fixed_clock(h->context, 0, &h->input_hz) != 0 ||
	    h->input_hz < 1000000U || h->input_hz > 255000000U) {
		return -1;
	}
	return h->resources->get_interrupt(h->context, NULL, 0, &h->irq);
}

static sint32 reset(void *instance)
{
	Host *h = instance;
	const void *ops;
	void *card;
	reset_lines(h, RESET_ALL);
	athrill_sd_protocol_destroy(h->card);
	h->card = NULL;
	h->dat1 = FALSE;
	if (h->resources->get_sd_card(h->context, &ops, &card) == 0) {
		if (ops == &sdio_card_ops) {
			sdio_card_irq(card, card_irq, h);
		}
		return athrill_sd_protocol_create(ops, card, &h->card);
	}
	return 0;
}

static void destroy(void *instance)
{
	Host *h = instance;
	drop_data(h);
	athrill_sd_protocol_destroy(h->card);
	free(h);
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Host *h = instance;
	if (h->deadline && now >= h->deadline) {
		h->deadline = 0;
		h->reg[PRESENT / 4] &= ~CMD_BUSY;
		raise_status(h, CMD_TIMEOUT);
	}
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = h->deadline ? h->deadline - now : ATHRILL_DEVICE_NO_EVENT;
	return 0;
}

/* The data of a read left the card when it started, those of a write go there at its end. */
static void transfer_state(Host *h, const AthrillStateIo *io, std_bool busy)
{
	uint32 length = ATHRILL_STATE_U32(io, h, length, UINT32_MAX);
	uint32 position = ATHRILL_STATE_U32(io, h, position, UINT32_MAX);
	uint32 block = ATHRILL_STATE_U32(io, h, block_size, UINT32_MAX);
	std_bool reading = ATHRILL_STATE_BOOL(io, h, reading);
	AthrillSdDataDirection direction = reading ? ATHRILL_SD_DATA_READ : ATHRILL_SD_DATA_WRITE;
	uint8 *buffer = h->buffer;

	if (busy != (length != 0U) || (length == 0U && position != 0U)) {
		io->refuse(io->context, "PRESENT and the transfer do not fit");
	}
	if (length == 0U) {
		return;
	}
	if (position >= length || block == 0U || length % block != 0U || length / block > 512U || block > 2048U) {
		io->refuse(io->context, "an impossible SDHCI transfer");
		return;
	}
	if (io->mode == ATHRILL_STATE_LOAD) {
		free(h->buffer);
		buffer = h->buffer = calloc(1, length);
		if (!buffer) {
			io->refuse(io->context, "no memory for the transfer");
			return;
		}
	}
	if (reading) {
		io->bytes(io->context, "buffer", buffer ? buffer + position : NULL, length - position);
	} else {
		io->bytes(io->context, "buffer", buffer, position);
	}
	athrill_sd_protocol_transfer_state(h->card, io, direction, reading);
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Host *h = instance;
	uint32 present = 0;

	ATHRILL_STATE_BOOL(io, h, level);
	ATHRILL_STATE_BOOL(io, h, dat1);
	ATHRILL_STATE_BOOL(io, h, dreq);
	ATHRILL_STATE_U64(io, h, deadline);
	for (uint32 i = BLOCK / 4; i <= 0x3cU / 4; i++) {
		if (i != DATA / 4) {
			uint32 value = ATHRILL_STATE_U32(io, h, reg[i], UINT32_MAX);
			if (i == PRESENT / 4) {
				present = value;
			}
		}
	}
	transfer_state(h, io, (present & DATA_BUSY) != 0U);
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2835-sdhci", 1, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_bcm2835_sdhci_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2835-sdhci", "1", NULL,
	create, destroy, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state
};
