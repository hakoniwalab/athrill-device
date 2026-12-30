/*
 * The SD card controllers of the Raspberry Pi 4 (brcm,bcm2711-emmc2), following
 * the SD Association's SD Host Controller Simplified Specification 3.00, and of
 * the Raspberry Pi 5 (brcm,bcm2712-sdhci), by its difference to the first one.
 *
 *   reg, interrupts. The BCM2712 has a second reg for configuration.
 *   The card is the node's child (zephyr,sdmmc-disk or athrill,sdio-card).
 *
 * Boards with a BCM2712 report the capabilities 0x15EAC832, 0x80002570. Here bit 28 is
 * clear: ADMA2 has 32-bit descriptors only. The configuration is kept, without an effect
 * on the pins, the detection of the card or the clock.
 *
 * The command is answered as soon as its high byte is written. PIO gives
 * access to one block at a time. SDMA stops at a boundary until the address
 * is written again. ADMA2 follows the table in memory. No transfer takes time.
 *
 * Left out: tuning, 1.8 V signalling (host control 2 is kept), 64-bit ADMA2,
 * command queue, suspend/resume, boot, eMMC and CRC errors.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_protocol_sd.h"
#include "sdio_card.h"

#include <stdlib.h>
#include <string.h>

#define REGISTERS 0x100U
#define SDMA 0x00U
#define BLOCK 0x04U
#define ARGUMENT 0x08U
#define COMMAND 0x0CU
#define RESPONSE 0x10U
#define DATA 0x20U
#define PRESENT 0x24U
#define CONTROL 0x28U
#define CLOCK 0x2CU
#define STATUS 0x30U
#define ENABLE 0x34U
#define SIGNAL 0x38U
#define AUTO_ERROR 0x3CU
#define CAPABILITIES 0x40U
#define FORCE 0x50U
#define ADMA_ERROR 0x54U
#define ADMA 0x58U
#define VERSION 0xFCU

#define MODE_DMA 0x01U
#define MODE_COUNT 0x02U
#define MODE_AUTO 0x0CU
#define AUTO_CMD12 0x04U
#define AUTO_CMD23 0x08U
#define MODE_READ 0x10U
#define MODE_MULTI 0x20U
#define CMD_INDEX_CHECK 0x10U
#define CMD_DATA 0x20U
#define CMD_ABORT 0xC0U

#define CMD_DONE 0x01U
#define DATA_DONE 0x02U
#define DMA_IRQ 0x08U
#define WRITE_READY 0x10U
#define READ_READY 0x20U
#define CARD_IRQ 0x100U
#define ANY_ERROR 0x8000U
#define CMD_TIMEOUT (1U << 16)
#define CMD_INDEX_ERROR (1U << 19)
#define DATA_TIMEOUT (1U << 20)
#define AUTO_CMD_ERROR (1U << 24)
#define ADMA_IRQ (1U << 25)
#define ERROR_BITS 0x037F0000U

#define ADMA_VALID 0x01U
#define ADMA_END 0x02U
#define ADMA_INTERRUPT 0x04U
#define ADMA_ACTION 0x30U
#define ADMA_TRANSFER 0x20U
#define ADMA_LINK 0x30U
#define ADMA_FETCH 1U
#define ADMA_MOVE 3U
#define ADMA_LENGTH 4U
#define MAX_DESCRIPTORS 65536U
#define MAX_SDIO_LENGTH (511U * 512U)

typedef struct {
	uint32 host_size;
	uint32 capabilities[2];
	std_bool direct_dma;
} Variant;

static const Variant bcm2711 = {REGISTERS, {0x45EE6432U, 0x0000A525U}, FALSE};
static const Variant bcm2712 = {0x260U, {0x05EAC832U, 0x80002570U}, TRUE};

typedef struct {
	uint32 config[128];
} Configuration;

typedef struct {
	AthrillSdDataDirection direction;
	uint32 mode;		/* bits 5:0 of the command register */
	uint32 index;
	uint32 argument;
	uint32 size;
	uint32 position;
	uint32 remaining;		/* blocks, unless open-ended */
	std_bool open;
	std_bool sdma_paused;
	uint8 buffer[2048];
	uint8 *sdio_buffer;
	uint32 length;
} Transfer;

typedef struct {
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base;
	const Variant *variant;
	uint64 config_base;
	Configuration *configuration;
	AthrillDeviceIrqLine irq;
	std_bool level;
	AthrillSdProtocol *card;
	std_bool sdio;
	std_bool dat1;
	uint32 reg[REGISTERS / 4U];
	Transfer data;
} Host;

static void update_irq(Host *h)
{
	uint32 status = h->reg[STATUS / 4U] & ~(ANY_ERROR | CARD_IRQ);

	if (h->dat1 && (h->reg[ENABLE / 4U] & CARD_IRQ)) {
		status |= CARD_IRQ;
	}
	if (status & ERROR_BITS) {
		status |= ANY_ERROR;
	}
	h->reg[STATUS / 4U] = status;
	std_bool level = (status & h->reg[SIGNAL / 4U]) != 0U;
	if (level != h->level) {
		h->level = level;
		(void)h->ops->irq_set(h->target, h->irq, level);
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
	h->reg[STATUS / 4U] |= bits & h->reg[ENABLE / 4U];
	update_irq(h);
}

static void drop_data(Host *h)
{
	free(h->data.sdio_buffer);
	h->data.sdio_buffer = NULL;
	h->data.direction = ATHRILL_SD_DATA_NONE;
	h->data.position = 0U;
	h->data.sdma_paused = FALSE;
}

static void reset_lines(Host *h, uint32 flags)
{
	if (flags & 1U) {
		memset(h->reg, 0, sizeof(h->reg));
		drop_data(h);
	} else {
		if (flags & 2U) {
			h->reg[STATUS / 4U] &= ~CMD_DONE;
		}
		if (flags & 4U) {
			drop_data(h);
			h->reg[STATUS / 4U] &= ~(DATA_DONE | DMA_IRQ | WRITE_READY | READ_READY);
		}
	}
	update_irq(h);
}

static uint32 present(const Host *h)
{
	uint32 state = 0x01F80000U;	/* CMD and DAT high, writable */

	if (h->card != NULL) {
		state |= 0x00070000U;
	}
	if (h->data.direction != ATHRILL_SD_DATA_NONE) {
		state |= 0x06U;
		state |= h->data.direction == ATHRILL_SD_DATA_READ ? 0x200U : 0x100U;
		if (!(h->data.mode & MODE_DMA)) {
			state |= h->data.direction == ATHRILL_SD_DATA_READ ? 0x800U : 0x400U;
		}
	}
	return state;
}

/* The card gives bits 127..96 first. The host starts with bits 39..8. */
static void save_response(Host *h, const AthrillSdResponse *response)
{
	uint32 *r = &h->reg[RESPONSE / 4U];
	const uint32 *w = response->words;

	if (response->kind == ATHRILL_SD_RESPONSE_LONG) {
		r[0] = (w[3] >> 8) | (w[2] << 24);
		r[1] = (w[2] >> 8) | (w[1] << 24);
		r[2] = (w[1] >> 8) | (w[0] << 24);
		r[3] = w[0] >> 8;
	} else if (response->kind == ATHRILL_SD_RESPONSE_SHORT) {
		r[0] = w[0];
	}
}

static std_bool auto_command(Host *h, uint32 index, uint32 argument)
{
	AthrillSdResponse response;

	if (athrill_sd_command(h->card, index, argument, &response) != 0 ||
	    response.kind != ATHRILL_SD_RESPONSE_SHORT) {
		h->reg[AUTO_ERROR / 4U] |= 2U;
		raise_status(h, AUTO_CMD_ERROR);
		return FALSE;
	}
	if (index == 12U) {
		h->reg[RESPONSE / 4U + 3U] = response.words[0];
	}
	return TRUE;
}

static void finish_data(Host *h)
{
	drop_data(h);
	if ((h->data.mode & MODE_AUTO) == AUTO_CMD12 && !auto_command(h, 12U, 0U)) {
		return;
	}
	raise_status(h, DATA_DONE);
}

static void data_error(Host *h, uint32 error)
{
	drop_data(h);
	raise_status(h, error);
}

static uint32 bytes_left(const Transfer *d)
{
	return d->remaining * d->size - d->position;
}

static uint8 *block_buffer(Transfer *d)
{
	if (d->sdio_buffer != NULL) {
		return d->sdio_buffer + (d->length - d->remaining * d->size);
	}
	return d->buffer;
}

/* CMD53 gives the card the entire transfer in one call. */
static std_bool start_sdio(Host *h)
{
	Transfer *d = &h->data;

	d->length = d->size * d->remaining;
	if (d->open || d->length == 0U || d->length > MAX_SDIO_LENGTH) {
		return FALSE;
	}
	d->sdio_buffer = malloc(d->length);
	if (d->sdio_buffer == NULL) {
		return FALSE;
	}
	return d->direction == ATHRILL_SD_DATA_WRITE ||
		(athrill_sd_read(h->card, d->sdio_buffer, d->length) == 0 && athrill_sd_transfer_done(h->card) == 0);
}

/* A memory card needs another command for each further block. */
static std_bool prepare_block(Host *h)
{
	Transfer *d = &h->data;
	AthrillSdResponse response;

	if (d->sdio_buffer != NULL) {
		return TRUE;
	}
	if (athrill_sd_pending(h->card) == ATHRILL_SD_DATA_NONE &&
	    (athrill_sd_command(h->card, d->index, d->argument, &response) != 0 ||
	     response.data != d->direction)) {
		data_error(h, DATA_TIMEOUT);
		return FALSE;
	}
	if (d->direction == ATHRILL_SD_DATA_READ &&
	    athrill_sd_read(h->card, d->buffer, d->size) != 0) {
		data_error(h, DATA_TIMEOUT);
		return FALSE;
	}
	return TRUE;
}

static std_bool give_block(Host *h)
{
	Transfer *d = &h->data;

	if (d->sdio_buffer != NULL) {
		if (d->direction == ATHRILL_SD_DATA_READ || d->remaining > 1U) {
			return TRUE;
		}
		return athrill_sd_write(h->card, d->sdio_buffer, d->length) == 0 && athrill_sd_transfer_done(h->card) == 0;
	}
	return (d->direction == ATHRILL_SD_DATA_READ || athrill_sd_write(h->card, d->buffer, d->size) == 0) &&
		athrill_sd_transfer_done(h->card) == 0;
}

static void block_done(Host *h)
{
	Transfer *d = &h->data;

	if (!give_block(h)) {
		data_error(h, DATA_TIMEOUT);
		return;
	}
	d->position = 0U;
	if (d->sdio_buffer == NULL) {
		d->argument++;
	}
	if (!d->open) {
		d->remaining--;
		if (d->mode & MODE_COUNT) {
			h->reg[BLOCK / 4U] = (h->reg[BLOCK / 4U] & 0xFFFFU) | (d->remaining << 16);
		}
	}
}

static void pio_ready(Host *h)
{
	Transfer *d = &h->data;

	if (!d->open && d->remaining == 0U) {
		finish_data(h);
	} else if (prepare_block(h)) {
		raise_status(h, d->direction == ATHRILL_SD_DATA_READ ? READ_READY : WRITE_READY);
	}
}

static uint32 pio(Host *h, AthrillSdDataDirection direction, uint32 size, uint32 value)
{
	Transfer *d = &h->data;
	uint32 result = 0U;

	if (d->direction != direction || (d->mode & MODE_DMA)) {
		return 0U;
	}
	uint8 *buffer = block_buffer(d);
	for (uint32 i = 0U; i < size && d->position < d->size; i++) {
		if (direction == ATHRILL_SD_DATA_READ) {
			result |= (uint32)buffer[d->position] << (8U * i);
		} else {
			buffer[d->position] = (uint8)(value >> (8U * i));
		}
		d->position++;
	}
	if (d->position == d->size) {
		block_done(h);
		if (d->direction != ATHRILL_SD_DATA_NONE) {
			pio_ready(h);
		}
	}
	return result;
}

static std_bool physical(const Host *h, uint32 address, uint32 length, uint64 *result)
{
	if (h->variant->direct_dma) {
		*result = address;
		return length - 1U <= UINT32_MAX - address;
	}
	/* The two windows onto the first GiB on the BCM2711. */
	if (address >= 0xC0000000U) {
		address -= 0xC0000000U;
	}
	if (address >= 0x40000000U || length > 0x40000000U - address) {
		return FALSE;
	}
	*result = address;
	return TRUE;
}

static void adma_error(Host *h, uint32 state)
{
	h->reg[ADMA_ERROR / 4U] = state;
	data_error(h, ADMA_IRQ);
}

/* A descriptor or an SDMA boundary may split a block anywhere. */
static std_bool move_data(Host *h, uint32 address, uint32 length)
{
	Transfer *d = &h->data;
	uint64 memory;

	if (!physical(h, address, length, &memory)) {
		adma_error(h, ADMA_MOVE);
		return FALSE;
	}
	while (length != 0U) {
		uint32 n = d->size - d->position;
		if (n > length) {
			n = length;
		}
		if (d->position == 0U && !prepare_block(h)) {
			return FALSE;
		}
		uint8 *p = block_buffer(d) + d->position;
		sint32 rc;
		if (d->direction == ATHRILL_SD_DATA_READ) {
			rc = h->ops->memory_write(h->target, memory, p, n);
		} else {
			rc = h->ops->memory_read(h->target, memory, p, n);
		}
		if (rc != 0) {
			adma_error(h, ADMA_MOVE);
			return FALSE;
		}
		memory += n;
		length -= n;
		d->position += n;
		if (d->position == d->size) {
			block_done(h);
			if (d->direction == ATHRILL_SD_DATA_NONE) {
				return FALSE;
			}
		}
	}
	return TRUE;
}

static void sdma(Host *h)
{
	Transfer *d = &h->data;
	uint32 address = h->reg[SDMA / 4U];
	uint32 boundary = 4096U << ((h->reg[BLOCK / 4U] >> 12) & 7U);
	uint32 length = boundary - (address & (boundary - 1U));

	d->sdma_paused = FALSE;
	if (!d->open && length > bytes_left(d)) {
		length = bytes_left(d);
	}
	if (!move_data(h, address, length)) {
		return;
	}
	h->reg[SDMA / 4U] = address + length;
	if (!d->open && d->remaining == 0U) {
		finish_data(h);
	} else {
		d->sdma_paused = TRUE;
		raise_status(h, DMA_IRQ);
	}
}

static uint32 little_endian(const uint8 *p, uint32 size)
{
	uint32 value = 0U;

	for (uint32 i = 0U; i < size; i++) {
		value |= (uint32)p[i] << (8U * i);
	}
	return value;
}

static std_bool descriptor(Host *h, uint32 *attributes)
{
	uint32 table = h->reg[ADMA / 4U];
	uint64 memory;
	uint8 entry[8];

	if (!physical(h, table, sizeof(entry), &memory) ||
	    h->ops->memory_read(h->target, memory, entry, sizeof(entry)) != 0 ||
	    !(entry[0] & ADMA_VALID)) {
		adma_error(h, ADMA_FETCH);
		return FALSE;
	}
	*attributes = little_endian(entry, 2U);
	uint32 address = little_endian(entry + 4U, 4U);
	h->reg[ADMA / 4U] = table + sizeof(entry);
	switch (*attributes & ADMA_ACTION) {
	case ADMA_LINK:
		h->reg[ADMA / 4U] = address;
		break;
	case ADMA_TRANSFER: {
		uint32 length = little_endian(entry + 2U, 2U);
		if (length == 0U) {
			length = 65536U;
		}
		if (!h->data.open && length > bytes_left(&h->data)) {
			adma_error(h, ADMA_MOVE | ADMA_LENGTH);
			return FALSE;
		}
		return move_data(h, address, length);
	}
	default:			/* both forms of NOP */
		break;
	}
	return TRUE;
}

static void adma(Host *h)
{
	for (uint32 i = 0U; i < MAX_DESCRIPTORS; i++) {
		uint32 attributes;
		if (!descriptor(h, &attributes)) {
			return;
		}
		if (attributes & ADMA_INTERRUPT) {
			raise_status(h, DMA_IRQ);
		}
		if (attributes & ADMA_END) {
			if (h->data.open) {
				return;		/* wait for CMD12 */
			}
			if (h->data.remaining != 0U) {
				adma_error(h, ADMA_LENGTH);
			} else {
				finish_data(h);
			}
			return;
		}
	}
	adma_error(h, ADMA_FETCH);
}

static std_bool is_open(uint32 mode)
{
	return (mode & (MODE_MULTI | MODE_COUNT)) == MODE_MULTI;
}

static void start_data(Host *h, uint32 index, AthrillSdDataDirection direction)
{
	Transfer *d = &h->data;
	uint32 block = h->reg[BLOCK / 4U];

	d->mode = h->reg[COMMAND / 4U] & 0x3FU;
	d->size = block & 0xFFFU;
	d->index = index;
	d->argument = h->reg[ARGUMENT / 4U];
	d->position = 0U;
	d->remaining = (d->mode & MODE_COUNT) ? block >> 16 : 1U;
	d->open = is_open(d->mode);
	d->direction = (d->mode & MODE_READ) ? ATHRILL_SD_DATA_READ : ATHRILL_SD_DATA_WRITE;
	h->reg[ADMA_ERROR / 4U] = 0U;
	if (h->sdio && (d->remaining == 0U || index != 53U)) {
		data_error(h, DATA_TIMEOUT);
	} else if (d->remaining == 0U) {
		drop_data(h);
		raise_status(h, DATA_DONE);
	} else if (d->size == 0U || d->size > sizeof(d->buffer) || direction != d->direction) {
		data_error(h, DATA_TIMEOUT);
	} else if (h->sdio && !start_sdio(h)) {
		data_error(h, DATA_TIMEOUT);
	} else if (!(d->mode & MODE_DMA)) {
		pio_ready(h);
	} else if ((h->reg[CONTROL / 4U] & 0x18U) == 0x10U) {
		adma(h);
	} else {
		sdma(h);
	}
}

static void command(Host *h)
{
	uint32 value = h->reg[COMMAND / 4U];
	uint32 cmd = value >> 16;
	uint32 index = (cmd >> 8) & 63U;
	uint32 type = cmd & 3U;
	AthrillSdResponse response;

	if (index == 12U && (cmd & CMD_ABORT) == CMD_ABORT) {
		drop_data(h);
	}
	if (h->data.direction != ATHRILL_SD_DATA_NONE) {
		raise_status(h, CMD_INDEX_ERROR);
		return;
	}
	if (h->card == NULL) {
		raise_status(h, CMD_TIMEOUT);
		return;
	}
	if ((cmd & CMD_DATA) && (value & MODE_AUTO) == AUTO_CMD23 &&
	    !auto_command(h, 23U, h->reg[SDMA / 4U])) {
		return;
	}
	if (athrill_sd_command(h->card, index, h->reg[ARGUMENT / 4U], &response) != 0 ||
	    (type != 0U && response.kind == ATHRILL_SD_RESPONSE_NONE)) {
		raise_status(h, CMD_TIMEOUT);
		return;
	}
	if ((type == 1U && response.kind != ATHRILL_SD_RESPONSE_LONG) ||
	    (type >= 2U && response.kind != ATHRILL_SD_RESPONSE_SHORT) ||
	    ((cmd & CMD_INDEX_CHECK) && !response.has_index)) {
		raise_status(h, CMD_INDEX_ERROR);
		return;
	}
	if (type != 0U) {
		save_response(h, &response);
	}
	raise_status(h, CMD_DONE);
	if (cmd & CMD_DATA) {
		start_data(h, index, response.data);
	} else if (type == 3U) {
		raise_status(h, DATA_DONE);	/* the card is already free */
	}
}

static uint32 read_register(const Host *h, uint32 offset)
{
	switch (offset) {
	case PRESENT:
		return present(h);
	case CAPABILITIES:
		return h->variant->capabilities[0];
	case CAPABILITIES + 4U:
		return h->variant->capabilities[1];
	case VERSION:
		return 0x10020000U | (h->level ? 1U : 0U);
	default:
		return h->reg[offset / 4U];
	}
}

static void force_event(Host *h, uint32 value)
{
	uint32 errors = value & ERROR_BITS;

	if (value & 0xFFFFU) {
		h->reg[AUTO_ERROR / 4U] |= value & 0xFFFFU;
		errors |= AUTO_CMD_ERROR;
	}
	raise_status(h, errors);
}

/* Only the addressed bytes take part in a write, especially for W1C. */
static void write_register(Host *h, uint32 offset, uint32 mask, uint32 value)
{
	uint32 *reg = &h->reg[offset / 4U];
	uint32 merged = (*reg & ~mask) | value;

	switch (offset) {
	case SDMA:
		*reg = merged;
		if (h->data.sdma_paused) {
			sdma(h);
		}
		break;
	case BLOCK:
	case ARGUMENT:
	case CONTROL:
	case ADMA:
		*reg = merged;
		break;
	case COMMAND:
		*reg = merged;
		if (mask & 0xFF000000U) {
			command(h);
		}
		break;
	case CLOCK:
		*reg = (merged & 0x00FFFFFDU) | ((merged & 1U) << 1);
		reset_lines(h, value >> 24);
		break;
	case STATUS:
		*reg &= ~(value & ~ANY_ERROR);
		update_irq(h);
		break;
	case ENABLE:
	case SIGNAL:
		*reg = merged;
		update_irq(h);
		break;
	case AUTO_ERROR:
		*reg = (merged & 0xFFFF0000U) | (*reg & 0xFFFFU);
		break;
	case FORCE:
		force_event(h, value);
		break;
	default:
		break;
	}
}

static std_bool valid(const Host *h, uint64 address, uint32 size)
{
	return (size == 1U || size == 2U || size == 4U) &&
		address >= h->base && address - h->base < h->variant->host_size &&
		((address - h->base) & (size - 1U)) == 0U;
}

static uint32 *config_word(Host *h, uint64 address, uint32 size)
{
	uint64 offset = address - h->config_base;

	if (h->configuration == NULL || size != 4U || offset >= sizeof(*h->configuration) || offset % 4U != 0U) {
		return NULL;
	}
	return &h->configuration->config[offset / 4U];
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Host *h = instance;

	if (!valid(h, address, size)) {
		uint32 *word = config_word(h, address, size);
		if (word == NULL) {
			return -1;
		}
		*value = *word;
		return 0;
	}
	uint32 offset = (uint32)(address - h->base);
	uint32 word = offset & ~3U;
	uint32 shift = (offset & 3U) * 8U;
	uint32 mask = UINT32_MAX >> (32U - size * 8U);

	if (word >= REGISTERS) {
		*value = 0U;
	} else if (word == DATA) {
		*value = pio(h, ATHRILL_SD_DATA_READ, size, 0U);
	} else {
		*value = (read_register(h, word) >> shift) & mask;
	}
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Host *h = instance;

	if (!valid(h, address, size)) {
		uint32 *word = config_word(h, address, size);
		if (word == NULL) {
			return -1;
		}
		*word = (uint32)value;
		return 0;
	}
	uint32 offset = (uint32)(address - h->base);
	if (offset >= REGISTERS) {
		return 0;
	}
	uint32 word = offset & ~3U;
	uint32 shift = (offset & 3U) * 8U;
	uint32 mask = UINT32_MAX >> (32U - size * 8U);

	if (word == DATA) {
		(void)pio(h, ATHRILL_SD_DATA_WRITE, size, (uint32)value);
	} else {
		write_register(h, word, mask << shift, ((uint32)value & mask) << shift);
	}
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), read_mmio, write_mmio
};

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	const Variant *variant = &bcm2711;
	uint64 base, size;

	if (node->matched_compatible != NULL && strcmp(node->matched_compatible, "brcm,bcm2712-sdhci") == 0) {
		variant = &bcm2712;
	}
	if (ops == NULL || ops->irq_set == NULL || ops->memory_read == NULL ||
	    ops->memory_write == NULL || node->ops->get_reg == NULL ||
	    node->ops->get_reg(node->context, 0U, &base, &size) != 0 || size < variant->host_size) {
		return -1;
	}
	Host *h = calloc(1U, sizeof(*h));
	if (h == NULL) {
		return -1;
	}
	if (variant == &bcm2712) {
		if (node->ops->get_reg(node->context, 1U, &h->config_base, &size) != 0 ||
		    size < sizeof(*h->configuration)) {
			free(h);
			return -1;
		}
		h->configuration = calloc(1U, sizeof(*h->configuration));
		if (h->configuration == NULL) {
			free(h);
			return -1;
		}
	}
	h->variant = variant;
	h->base = base;
	h->ops = ops;
	h->target = args->target;
	*instance = h;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Host *h = instance;

	h->resources = args->resources;
	h->context = args->context;
	if (h->resources->struct_size < offsetof(AthrillDeviceResourceOps, pci_function_provide) || !h->resources->get_sd_card) {
		return -1;
	}
	return h->resources->get_interrupt(h->context, NULL, 0U, &h->irq);
}

static sint32 reset(void *instance)
{
	Host *h = instance;
	const void *ops;
	void *card;

	reset_lines(h, 1U);
	if (h->configuration != NULL) {
		memset(h->configuration, 0, sizeof(*h->configuration));
	}
	athrill_sd_protocol_destroy(h->card);
	h->card = NULL;
	h->sdio = FALSE;
	h->dat1 = FALSE;
	if (h->resources->get_sd_card(h->context, &ops, &card) == 0) {
		h->sdio = ops == &sdio_card_ops;
		if (h->sdio) {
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
	free(h->configuration);
	free(h);
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	return 0;
}

/* Check the whole span before using the saved count to locate a block. */
static std_bool valid_sdio(uint32 mode, uint32 index, uint32 argument, uint32 size, uint32 remaining,
	uint32 length, std_bool paused)
{
	std_bool writing = (argument >> 31) != 0U;

	return index == 53U && writing == ((mode & MODE_READ) == 0U) &&
		paused == ((mode & MODE_DMA) != 0U) && mode <= 0x3FU && !is_open(mode) &&
		remaining != 0U && remaining <= 0xFFFFU && length <= MAX_SDIO_LENGTH &&
		length % size == 0U && length >= remaining * size && ((mode & MODE_COUNT) || length == size);
}

/* A read has already left the card. A write still needs its whole prefix. */
static void sdio_state(Host *h, const AthrillStateIo *io, std_bool reading, uint32 length, uint32 left)
{
	Transfer *d = &h->data;
	uint8 *buffer = io->mode == ATHRILL_STATE_CHECK ? NULL : d->sdio_buffer;

	if (io->mode == ATHRILL_STATE_LOAD) {
		free(d->sdio_buffer);
		buffer = d->sdio_buffer = calloc(1U, length);
		if (buffer == NULL) {
			io->refuse(io->context, "no memory for the SDIO transfer");
			return;
		}
		d->direction = reading ? ATHRILL_SD_DATA_READ : ATHRILL_SD_DATA_WRITE;
		d->open = FALSE;
		athrill_sd_protocol_resume(h->card, reading ? ATHRILL_SD_DATA_NONE : ATHRILL_SD_DATA_WRITE, FALSE);
	}
	if (reading) {
		io->bytes(io->context, "sdio_buffer", buffer ? buffer + (length - left) : NULL, left);
	} else {
		io->bytes(io->context, "sdio_buffer", buffer, length - left);
	}
}

/* A memory card gives or takes a block at a time. */
static void transfer_state(Host *h, const AthrillStateIo *io)
{
	uint8 *buffer = h->data.buffer;
	uint32 mode = ATHRILL_STATE_U32(io, h, data.mode, UINT32_MAX);
	std_bool reading = (mode & MODE_READ) != 0U;

	uint32 index = ATHRILL_STATE_U32(io, h, data.index, UINT32_MAX);
	uint32 argument = ATHRILL_STATE_U32(io, h, data.argument, UINT32_MAX);
	uint32 size = ATHRILL_STATE_U32(io, h, data.size, sizeof(h->data.buffer));
	uint32 remaining = ATHRILL_STATE_U32(io, h, data.remaining, UINT32_MAX);
	std_bool paused = ATHRILL_STATE_BOOL(io, h, data.sdma_paused);
	uint32 position = ATHRILL_STATE_U32(io, h, data.position, UINT32_MAX);
	uint32 length = h->sdio ? ATHRILL_STATE_U32(io, h, data.length, UINT32_MAX) : 0U;
	std_bool under_way = !(mode & MODE_DMA) || position != 0U;

	if (position >= size || (h->sdio && !valid_sdio(mode, index, argument, size, remaining, length, paused))) {
		io->refuse(io->context, "an impossible SD state");
		return;
	}
	if (h->sdio) {
		sdio_state(h, io, reading, length, remaining * size - position);
		return;
	}
	if (!reading) {
		io->bytes(io->context, "buffer", buffer, position);
	} else if (under_way) {
		io->bytes(io->context, "buffer", &buffer[position], size - position);
	}
	if (io->mode == ATHRILL_STATE_LOAD) {
		h->data.direction = reading ? ATHRILL_SD_DATA_READ : ATHRILL_SD_DATA_WRITE;
		h->data.open = is_open(mode);
		athrill_sd_protocol_resume(h->card, under_way ? h->data.direction : ATHRILL_SD_DATA_NONE, under_way && reading);
	}
}

static void fields(void *instance, const AthrillStateIo *io)
{
	/* The others are always 0. */
	static const uint8 kept[] = {
		SDMA, BLOCK, ARGUMENT, COMMAND, RESPONSE, RESPONSE + 4U, RESPONSE + 8U, RESPONSE + 12U,
		CONTROL, CLOCK, STATUS, ENABLE, SIGNAL, AUTO_ERROR, ADMA_ERROR, ADMA
	};
	Host *h = instance;
	std_bool active = h->data.direction != ATHRILL_SD_DATA_NONE;
	uint32 status = 0U, enable = 0U;

	for (uint32 i = 0U; i < sizeof(kept); i++) {
		uint32 word = kept[i] / 4U;
		uint32 value = ATHRILL_STATE_U32(io, h, reg[word], UINT32_MAX);
		if (kept[i] == STATUS) {
			status = value;
		} else if (kept[i] == ENABLE) {
			enable = value;
		}
	}
	if (h->sdio) {
		std_bool dat1 = ATHRILL_STATE_BOOL(io, h, dat1);
		if (((status & CARD_IRQ) != 0U) != (dat1 && (enable & CARD_IRQ))) {
			io->refuse(io->context, "an impossible SD state");
			return;
		}
	}
	if (io->mode == ATHRILL_STATE_LOAD) {
		h->level = (h->reg[STATUS / 4U] & h->reg[SIGNAL / 4U]) != 0U;
	}
	if (athrill_state_bool(io->value(io->context, "active", ATHRILL_STATE_TYPE_BOOL, &active, 1U))) {
		transfer_state(h, io);
	} else if (io->mode == ATHRILL_STATE_LOAD) {
		drop_data(h);
	}
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2711-emmc2", 1, NULL, fields, NULL, NULL
};

static void bcm2712_fields(void *instance, const AthrillStateIo *io)
{
	Host *h = instance;
	Configuration *c = h->configuration;

	fields(instance, io);
	for (uint32 i = 0U; i < 128U; i++) {
		ATHRILL_STATE_U32(io, c, config[i], UINT32_MAX);
	}
}

static const AthrillDeviceStateOps bcm2712_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2712-sdhci", 1, NULL, bcm2712_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_bcm2711_emmc2_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2711-emmc2", "1", NULL,
	create, destroy, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state
};

const AthrillDeviceModelOps athrill_device_bcm2712_sdhci_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2712-sdhci", "1", NULL,
	create, destroy, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &bcm2712_state
};
