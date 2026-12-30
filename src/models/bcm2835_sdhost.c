/*
 * The Raspberry Pi's own SD card controller, SDHOST (brcm,bcm2835-sdhost), to
 * which the card slot is connected on the Zero, Zero 2 W and 3. Broadcom has not
 * published it; its registers are known from the drivers of Raspberry Pi and
 * Linux, whose use of them this model follows.
 *
 * The card is the node's child (zephyr,sdmmc-disk, sdcard.c). A command is
 * answered as soon as it is written, and the data of a read are there at once:
 * the FIFO of 16 words is a window to them. A write goes to the card when its
 * last word has come.
 *
 *   reg, interrupts
 *   dmas, dma-names = "rx-tx"     asked while the FIFO has data or room
 *
 * An interrupt sets its bit in HSTS only while it is enabled in HCFG. The data
 * flag shows the state of the FIFO, and is not cleared by writing it.
 *
 * Left out: the clock (CDIV is kept, and no transfer takes time), timeouts of
 * the data, and errors of the check sums, which do not happen.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_protocol_sd.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SD_CMD 0x00U
#define SD_ARG 0x04U
#define SD_TOUT 0x08U
#define SD_CDIV 0x0CU
#define SD_RSP0 0x10U
#define SD_RSP3 0x1CU
#define SD_HSTS 0x20U
#define SD_VDD 0x30U
#define SD_EDM 0x34U
#define SD_HCFG 0x38U
#define SD_HBCT 0x3CU
#define SD_DATA 0x40U
#define SD_HBLC 0x50U
#define SD_REGISTERS 0x54U

#define CMD_NEW 0x8000U
#define CMD_FAIL 0x4000U
#define CMD_BUSY_WAIT 0x0800U
#define CMD_NO_RESPONSE 0x0400U
#define CMD_WRITE 0x0080U
#define CMD_READ 0x0040U
#define CMD_INDEX 0x003FU

#define HSTS_BUSY_IRQ 0x400U
#define HSTS_BLOCK_IRQ 0x200U
#define HSTS_COMMAND_TIMEOUT 0x40U
#define HSTS_DATA_TIMEOUT 0x80U
#define HSTS_DATA 0x01U
#define HSTS_CLEARED 0x7F8U		/* by writing 1 */

#define HCFG_BUSY_IRQ (1U << 10)
#define HCFG_BLOCK_IRQ (1U << 8)
#define HCFG_DATA_IRQ (1U << 4)

#define EDM_KEPT 0x7FE00U		/* the thresholds */
#define EDM_LEVEL_SHIFT 4U
#define EDM_FORCE_DATA_MODE (1U << 19)
#define EDM_CLEAR_FIFO (1U << 21)
#define FSM_DATA_MODE 1U
#define FSM_READ_DATA 2U
#define FSM_WRITE_DATA 3U

#define FIFO_WORDS 16U

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base;
	AthrillDeviceIrqLine irq;
	std_bool irq_level;
	std_bool has_dma;
	std_bool dma_level;
	AthrillSdProtocol *card;	/* NULL: the slot is empty */
	uint32 cmd;
	uint32 arg;
	uint32 tout;
	uint32 cdiv;
	uint32 rsp[4];
	uint32 hsts;
	uint32 vdd;
	uint32 edm;
	uint32 hcfg;
	uint32 hbct;			/* bytes in a block */
	uint32 hblc;			/* blocks that are left */
	AthrillSdDataDirection direction;	/* of the transfer that goes on */
	uint8 *data;			/* all of it */
	uint32 size;
	uint32 position;
} Bcm2835Sdhost;

static uint32 words_left(const Bcm2835Sdhost *s)
{
	return (s->size - s->position) / 4U;
}

/* The words in the FIFO. A write leaves none: they go on at once. */
static uint32 fifo_level(const Bcm2835Sdhost *s)
{
	uint32 left = words_left(s);

	if (s->direction != ATHRILL_SD_DATA_READ) {
		return 0U;
	}
	return (left < FIFO_WORDS) ? left : FIFO_WORDS;
}

static uint32 read_hsts(const Bcm2835Sdhost *s)
{
	return (s->direction != ATHRILL_SD_DATA_NONE) ? (s->hsts | HSTS_DATA) : s->hsts;
}

static uint32 read_edm(const Bcm2835Sdhost *s)
{
	uint32 state = FSM_DATA_MODE;

	if (s->direction == ATHRILL_SD_DATA_READ) {
		state = FSM_READ_DATA;
	} else if (s->direction == ATHRILL_SD_DATA_WRITE) {
		state = FSM_WRITE_DATA;
	}
	return s->edm | (fifo_level(s) << EDM_LEVEL_SHIFT) | state;
}

/* The interrupt and the request to the DMA. The request comes last: the DMA may move data in it. */
static void update_lines(Bcm2835Sdhost *s)
{
	std_bool data = (s->direction != ATHRILL_SD_DATA_NONE) ? TRUE : FALSE;
	std_bool level = (((s->hsts & (HSTS_BUSY_IRQ | HSTS_BLOCK_IRQ)) != 0U) ||
		(data && ((s->hcfg & HCFG_DATA_IRQ) != 0U))) ? TRUE : FALSE;

	if (level != s->irq_level) {
		s->irq_level = level;
		(void)s->target_ops->irq_set(s->target, s->irq, level);
	}
	if (s->has_dma && (data != s->dma_level)) {
		s->dma_level = data;
		(void)s->resources->dma_request(s->context, "rx-tx", data);
	}
}

static void drop_transfer(Bcm2835Sdhost *s)
{
	free(s->data);
	s->data = NULL;
	s->size = 0U;
	s->position = 0U;
	s->direction = ATHRILL_SD_DATA_NONE;
}

/* All words have been moved. */
static void finish_transfer(Bcm2835Sdhost *s)
{
	if ((s->direction == ATHRILL_SD_DATA_WRITE) && (athrill_sd_write(s->card, s->data, s->size) != 0)) {
		s->hsts |= HSTS_DATA_TIMEOUT;
	}
	(void)athrill_sd_transfer_done(s->card);
	drop_transfer(s);
}

/* A word has gone through the FIFO. */
static void word_moved(Bcm2835Sdhost *s)
{
	s->position += 4U;
	if ((s->position % s->hbct) == 0U) {
		s->hblc--;
		if ((s->hcfg & HCFG_BLOCK_IRQ) != 0U) {
			s->hsts |= HSTS_BLOCK_IRQ;
		}
	}
	if (s->position == s->size) {
		finish_transfer(s);
	}
}

static uint32 read_data(Bcm2835Sdhost *s)
{
	uint32 value = 0U;

	if (s->direction == ATHRILL_SD_DATA_READ) {
		memcpy(&value, &s->data[s->position], 4U);
		word_moved(s);
		update_lines(s);
	}
	return value;
}

static void write_data(Bcm2835Sdhost *s, uint32 value)
{
	if (s->direction == ATHRILL_SD_DATA_WRITE) {
		memcpy(&s->data[s->position], &value, 4U);
		word_moved(s);
		update_lines(s);
	}
}

/* Data follow the command: HBLC blocks of HBCT bytes. */
static void start_transfer(Bcm2835Sdhost *s, AthrillSdDataDirection direction)
{
	uint64 size = (uint64)s->hbct * s->hblc;

	if ((size == 0U) || ((s->hbct % 4U) != 0U) || (size > UINT32_MAX)) {
		fprintf(stderr, "WARNING: %s: %u blocks of %u bytes cannot be transferred\n", s->node->path, s->hblc, s->hbct);
		s->hsts |= HSTS_DATA_TIMEOUT;
		return;
	}
	s->data = calloc(1U, (size_t)size);
	if ((s->data == NULL) ||
	    ((direction == ATHRILL_SD_DATA_READ) && (athrill_sd_read(s->card, s->data, (uint32)size) != 0))) {
		drop_transfer(s);
		s->hsts |= HSTS_DATA_TIMEOUT;
		return;
	}
	s->size = (uint32)size;
	s->direction = direction;
}

static void send_command(Bcm2835Sdhost *s)
{
	AthrillSdResponse response;
	uint32 i;

	memset(&response, 0, sizeof(response));
	drop_transfer(s);		/* CMD12 ends one that is not complete */
	if ((s->card != NULL) && (athrill_sd_command(s->card, s->cmd & CMD_INDEX, s->arg, &response) != 0)) {
		response.kind = ATHRILL_SD_RESPONSE_NONE;
	}
	for (i = 0U; i < 4U; i++) {
		s->rsp[i] = (response.kind == ATHRILL_SD_RESPONSE_LONG) ? response.words[3U - i] : 0U;
	}
	if (response.kind == ATHRILL_SD_RESPONSE_SHORT) {
		s->rsp[0] = response.words[0];
	}
	if ((response.kind == ATHRILL_SD_RESPONSE_NONE) && ((s->cmd & CMD_NO_RESPONSE) == 0U)) {
		s->cmd |= CMD_FAIL;
		s->hsts |= HSTS_COMMAND_TIMEOUT;
	} else if (((s->cmd & CMD_READ) != 0U) && (response.data == ATHRILL_SD_DATA_READ)) {
		start_transfer(s, ATHRILL_SD_DATA_READ);
	} else if (((s->cmd & CMD_WRITE) != 0U) && (response.data == ATHRILL_SD_DATA_WRITE)) {
		start_transfer(s, ATHRILL_SD_DATA_WRITE);
	}
	if (((s->cmd & CMD_BUSY_WAIT) != 0U) && ((s->hcfg & HCFG_BUSY_IRQ) != 0U)) {
		s->hsts |= HSTS_BUSY_IRQ;	/* the card is not busy any more */
	}
}

static uint32 read_register(Bcm2835Sdhost *s, uint32 offset)
{
	if ((offset >= SD_RSP0) && (offset <= SD_RSP3)) {
		return s->rsp[(offset - SD_RSP0) / 4U];
	}
	switch (offset) {
	case SD_CMD:
		return s->cmd;
	case SD_ARG:
		return s->arg;
	case SD_TOUT:
		return s->tout;
	case SD_CDIV:
		return s->cdiv;
	case SD_HSTS:
		return read_hsts(s);
	case SD_VDD:
		return s->vdd;
	case SD_EDM:
		return read_edm(s);
	case SD_HCFG:
		return s->hcfg;
	case SD_HBCT:
		return s->hbct;
	case SD_DATA:
		return read_data(s);
	case SD_HBLC:
		return s->hblc;
	default:
		return 0U;
	}
}

static void write_edm(Bcm2835Sdhost *s, uint32 value)
{
	s->edm = value & EDM_KEPT;
	if ((value & (EDM_FORCE_DATA_MODE | EDM_CLEAR_FIFO)) != 0U) {
		drop_transfer(s);
	}
}

static void write_register(Bcm2835Sdhost *s, uint32 offset, uint32 value)
{
	switch (offset) {
	case SD_CMD:
		s->cmd = value & ~(CMD_NEW | CMD_FAIL);
		if ((value & CMD_NEW) != 0U) {
			send_command(s);
		}
		break;
	case SD_ARG:
		s->arg = value;
		break;
	case SD_TOUT:
		s->tout = value;
		break;
	case SD_CDIV:
		s->cdiv = value & 0x7FFU;
		break;
	case SD_HSTS:
		s->hsts &= ~(value & HSTS_CLEARED);
		break;
	case SD_VDD:
		s->vdd = value & 1U;
		break;
	case SD_EDM:
		write_edm(s, value);
		break;
	case SD_HCFG:
		s->hcfg = value;
		break;
	case SD_HBCT:
		s->hbct = value;
		if ((value == 0U) && (s->direction != ATHRILL_SD_DATA_NONE)) {
			s->hsts |= HSTS_DATA_TIMEOUT;	/* blocks of no bytes have no end */
			drop_transfer(s);
		}
		break;
	case SD_HBLC:
		s->hblc = value;
		break;
	default:
		break;
	}
}

static std_bool access_is_valid(const Bcm2835Sdhost *s, uint64 address, uint32 size)
{
	return (address >= s->base) && (address < (s->base + SD_REGISTERS)) && (size == 4U) && ((address & 3U) == 0U);
}

static sint32 sdhost_mmio_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Bcm2835Sdhost *s = instance;

	if (!access_is_valid(s, address, size)) {
		return -1;
	}
	*value = read_register(s, (uint32)(address - s->base));
	return 0;
}

static sint32 sdhost_mmio_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Bcm2835Sdhost *s = instance;

	if (!access_is_valid(s, address, size)) {
		return -1;
	}
	if ((address - s->base) == SD_DATA) {
		write_data(s, (uint32)value);
	} else {
		write_register(s, (uint32)(address - s->base), (uint32)value);
		update_lines(s);
	}
	return 0;
}

static const AthrillDeviceMmioOps sdhost_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), sdhost_mmio_read, sdhost_mmio_write
};

static sint32 sdhost_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	Bcm2835Sdhost *s;
	uint64 size;

	if ((ops == NULL) || (ops->irq_set == NULL) ||
	    (node->ops->struct_size < sizeof(AthrillDeviceNodeOps)) || (node->ops->get_reg == NULL)) {
		return -1;
	}
	s = calloc(1U, sizeof(*s));
	if (s == NULL) {
		return -1;
	}
	s->node = node;
	s->target_ops = ops;
	s->target = args->target;
	if ((node->ops->get_reg(node->context, 0U, &s->base, &size) != 0) || (size < SD_REGISTERS)) {
		fprintf(stderr, "%s: reg is missing or too small\n", node->path);
		free(s);
		return -1;
	}
	*instance = s;
	return 0;
}

static void sdhost_destroy(void *instance)
{
	Bcm2835Sdhost *s = instance;

	drop_transfer(s);
	athrill_sd_protocol_destroy(s->card);
	free(s);
}

static sint32 sdhost_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Bcm2835Sdhost *s = instance;
	uint32 cell;

	s->resources = args->resources;
	s->context = args->context;
	s->has_dma = (s->node->ops->get_u32(s->node->context, "dmas", 0U, &cell) == 0) ? TRUE : FALSE;
	return args->resources->get_interrupt(args->context, NULL, 0U, &s->irq);
}

static sint32 sdhost_reset(void *instance)
{
	Bcm2835Sdhost *s = instance;
	const void *card = NULL;
	void *card_instance = NULL;

	drop_transfer(s);
	/* The card connected after this controller. */
	athrill_sd_protocol_destroy(s->card);
	s->card = NULL;
	if (s->resources->get_sd_card(s->context, &card, &card_instance) == 0) {
		if (athrill_sd_protocol_create(card, card_instance, &s->card) != 0) {
			fprintf(stderr, "%s: cannot use the card\n", s->node->path);
			return -1;
		}
	}
	s->cmd = 0U;
	s->arg = 0U;
	s->tout = 0U;
	s->cdiv = 0U;
	memset(s->rsp, 0, sizeof(s->rsp));
	s->hsts = 0U;
	s->vdd = 0U;
	s->edm = 0U;
	s->hcfg = 0U;
	s->hbct = 0U;
	s->hblc = 0U;
	update_lines(s);
	return 0;
}

static sint32 sdhost_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	return 0;
}

/* The bytes that still matter: of a read those to come, of a write those that came. */
static void transfer_fields(Bcm2835Sdhost *s, const AthrillStateIo *io, uint32 hbct)
{
	AthrillSdDataDirection direction = (AthrillSdDataDirection)ATHRILL_STATE_U32(io, s, direction, ATHRILL_SD_DATA_WRITE);
	uint32 size = ATHRILL_STATE_U32(io, s, size, UINT32_MAX);
	uint32 position = ATHRILL_STATE_U32(io, s, position, UINT32_MAX);
	uint8 *data = s->data;

	if (direction == ATHRILL_SD_DATA_NONE) {
		return;
	}
	if ((position >= size) || (((position | size) % 4U) != 0U)) {
		io->refuse(io->context, "invalid position in a transfer");
		return;
	}
	if ((hbct == 0U) && (io->mode == ATHRILL_STATE_CHECK)) {
		io->refuse(io->context, "a transfer with blocks of no bytes");
	}
	if (io->mode == ATHRILL_STATE_LOAD) {
		drop_transfer(s);
		s->data = calloc(1U, size);
		if (s->data == NULL) {
			io->refuse(io->context, "no memory for the transfer");
			return;
		}
		s->direction = direction;
		s->size = size;
		s->position = position;
		data = s->data;
	}
	if (direction == ATHRILL_SD_DATA_READ) {
		io->bytes(io->context, "data", (data != NULL) ? &data[position] : NULL, size - position);
	} else {
		io->bytes(io->context, "data", data, position);
	}
}

static void sdhost_fields(void *instance, const AthrillStateIo *io)
{
	Bcm2835Sdhost *s = instance;
	uint32 hbct;
	uint32 i;

	ATHRILL_STATE_BOOL(io, s, irq_level);
	ATHRILL_STATE_BOOL(io, s, dma_level);
	ATHRILL_STATE_U32(io, s, cmd, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, arg, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, tout, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, cdiv, UINT32_MAX);
	for (i = 0U; i < 4U; i++) {
		ATHRILL_STATE_U32(io, s, rsp[i], UINT32_MAX);
	}
	ATHRILL_STATE_U32(io, s, hsts, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, vdd, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, edm, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, hcfg, UINT32_MAX);
	hbct = ATHRILL_STATE_U32(io, s, hbct, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, hblc, UINT32_MAX);
	transfer_fields(s, io, hbct);
}

/* The data of a read left the card when it started, those of a write go there at its end. */
static void sdhost_loaded(void *instance)
{
	Bcm2835Sdhost *s = instance;

	athrill_sd_protocol_resume(s->card, s->direction, s->direction == ATHRILL_SD_DATA_READ);
}

static const AthrillDeviceStateOps sdhost_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2835-sdhost", 1, NULL, sdhost_fields, sdhost_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_bcm2835_sdhost_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2835-sdhost", "1", NULL,
	sdhost_create, sdhost_destroy, &sdhost_mmio, NULL, NULL, NULL,
	sdhost_connect, sdhost_reset, sdhost_tick, NULL, NULL, &sdhost_state
};
