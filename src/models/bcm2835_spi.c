/*
 * The Raspberry Pi's SPI 0 (brcm,bcm2835-spi, the same in the BCM2711), as
 * documented in Broadcom's "BCM2711 ARM Peripherals", chapter 9.
 *
 * A byte is exchanged with the selected chip as soon as the transfer is active
 * and the receive FIFO has room: CLK is kept, but a transfer takes no time.
 * Both FIFOs hold 64 bytes. The interrupts are DONE and RXR.
 *
 * The chips are the node's children, selected by the lines of its cs-gpios
 * (spi_bus.c), as Linux does. The
 * controller's own chip selects (the CS field) are kept without effect.
 *
 * With DMA (DMAEN) a transfer has DLEN bytes, and the FIFOs are accessed with
 * words of four of them. The node's dmas "tx" and "rx" are asked while there is
 * room for a word, and while there is one; without dmas a message tells when
 * firmware enables DMA.
 *
 * Left out: LoSSI, and the bidirectional mode (REN).
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "spi_bus.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SPI_CS 0x00U
#define SPI_FIFO 0x04U
#define SPI_CLK 0x08U
#define SPI_DLEN 0x0CU
#define SPI_LTOH 0x10U
#define SPI_DC 0x14U
#define SPI_REGISTERS 0x18U

#define CS_CLEAR_TX (1U << 4)
#define CS_CLEAR_RX (1U << 5)
#define CS_TA (1U << 7)
#define CS_DMAEN (1U << 8)
#define CS_INTD (1U << 9)
#define CS_INTR (1U << 10)
#define CS_REN (1U << 12)
#define CS_DONE (1U << 16)
#define CS_RXD (1U << 17)
#define CS_TXD (1U << 18)
#define CS_RXR (1U << 19)
#define CS_RXF (1U << 20)
#define CS_KEPT 0x03E03FCFU		/* what is written stays: not the CLEAR bits and the flags */

#define LTOH_RESET 1U
#define DC_RESET 0x30201020U
#define FIFO_SIZE 64U
#define WORD 4U
#define RXR_LEVEL 48U			/* three quarters */

typedef struct {
	uint8 data[FIFO_SIZE];
	uint32 head;
	uint32 count;
} Fifo;

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	uint64 base;
	AthrillDeviceIrqLine irq;
	std_bool irq_level;
	uint32 cs;
	uint32 clk;
	uint32 dlen;
	uint32 ltoh;
	uint32 dc;
	Fifo tx;
	Fifo rx;
	SpiBus bus;
	const AthrillDeviceResourceOps *resources;
	void *context;
	std_bool has_dma;
	std_bool told_dma;
	uint32 tx_left;			/* with DMA: bytes that are still to come from the memory */
	uint32 rx_left;			/* and those that are still to go there, with the ones in the FIFO */
	std_bool tx_request;
	std_bool rx_request;
} Bcm2835Spi;

/* A byte into a FIFO; it is lost when there is no room. */
static void fifo_push(Fifo *fifo, uint8 data)
{
	if (fifo->count < FIFO_SIZE) {
		fifo->data[(fifo->head + fifo->count) % FIFO_SIZE] = data;
		fifo->count++;
	}
}

/* The oldest byte of a FIFO, 0 when it is empty */
static uint8 fifo_pop(Fifo *fifo)
{
	uint8 data;

	if (fifo->count == 0U) {
		return 0U;
	}
	data = fifo->data[fifo->head];
	fifo->head = (fifo->head + 1U) % FIFO_SIZE;
	fifo->count--;
	return data;
}

/* CS with the flags of the FIFOs */
static uint32 status(const Bcm2835Spi *s)
{
	uint32 value = s->cs;
	std_bool active = ((s->cs & CS_TA) != 0U) ? TRUE : FALSE;

	if (active && (s->tx.count == 0U)) {
		value |= CS_DONE;
	}
	if (s->rx.count != 0U) {
		value |= CS_RXD;
	}
	if (s->tx.count < FIFO_SIZE) {
		value |= CS_TXD;
	}
	if (active && (s->rx.count >= RXR_LEVEL)) {
		value |= CS_RXR;
	}
	if (s->rx.count == FIFO_SIZE) {
		value |= CS_RXF;
	}
	return value;
}

static void update_irq(Bcm2835Spi *s)
{
	uint32 value = status(s);
	std_bool level = FALSE;

	if (((value & CS_INTD) != 0U) && ((value & CS_DONE) != 0U)) {
		level = TRUE;
	}
	if (((value & CS_INTR) != 0U) && ((value & CS_RXR) != 0U)) {
		level = TRUE;
	}
	if (level != s->irq_level) {
		s->irq_level = level;
		(void)s->target_ops->irq_set(s->target, s->irq, level);
	}
}

static std_bool uses_dma(const Bcm2835Spi *s)
{
	return (s->has_dma && ((s->cs & CS_DMAEN) != 0U)) ? TRUE : FALSE;
}

/* The requests to the DMA, which may access the FIFOs before this returns. */
static void update_requests(Bcm2835Spi *s)
{
	std_bool active = (uses_dma(s) && ((s->cs & CS_TA) != 0U)) ? TRUE : FALSE;
	std_bool rx = (active && (s->rx.count != 0U) && ((s->rx.count >= WORD) || (s->rx.count >= s->rx_left))) ? TRUE : FALSE;
	std_bool tx;

	if (rx != s->rx_request) {
		s->rx_request = rx;
		(void)s->resources->dma_request(s->context, "rx", rx);
	}
	/* Not before: the DMA may have moved the whole transfer within the request above. */
	tx = (active && (s->tx_left != 0U) && (s->tx.count <= (FIFO_SIZE - WORD))) ? TRUE : FALSE;
	if (tx != s->tx_request) {
		s->tx_request = tx;
		(void)s->resources->dma_request(s->context, "tx", tx);
	}
}

/* Exchanges what can be exchanged now. */
static void transfer(Bcm2835Spi *s)
{
	while (((s->cs & CS_TA) != 0U) && (s->tx.count != 0U) && (s->rx.count < FIFO_SIZE)) {
		uint8 mosi = fifo_pop(&s->tx);

		fifo_push(&s->rx, spi_bus_exchange(&s->bus, mosi));
	}
	update_irq(s);
	if (s->has_dma) {
		update_requests(s);
	}
}

/* The FIFO is accessed: a byte, or with DMA up to four as long as there are some. */
static uint32 read_fifo(Bcm2835Spi *s)
{
	uint32 value = 0U;
	uint32 i;

	if (!uses_dma(s)) {
		return fifo_pop(&s->rx);
	}
	for (i = 0U; (i < WORD) && (s->rx.count != 0U); i++) {
		value |= (uint32)fifo_pop(&s->rx) << (8U * i);
		s->rx_left -= (s->rx_left != 0U) ? 1U : 0U;
	}
	return value;
}

static void write_fifo(Bcm2835Spi *s, uint32 value)
{
	uint32 i;

	if (!uses_dma(s)) {
		fifo_push(&s->tx, (uint8)value);
		return;
	}
	for (i = 0U; (i < WORD) && (s->tx_left != 0U); i++) {
		fifo_push(&s->tx, (uint8)(value >> (8U * i)));
		s->tx_left--;
	}
}

static void write_control(Bcm2835Spi *s, uint32 value)
{
	if ((value & CS_CLEAR_TX) != 0U) {
		s->tx.count = 0U;
	}
	if ((value & CS_CLEAR_RX) != 0U) {
		s->rx_left -= (s->rx.count < s->rx_left) ? s->rx.count : s->rx_left;
		s->rx.count = 0U;
	}
	s->cs = value & CS_KEPT;
	if (((value & CS_DMAEN) != 0U) && !s->has_dma && !s->told_dma) {
		s->told_dma = TRUE;
		fprintf(stderr, "WARNING: %s: firmware enables DMA, for which the node has no dmas\n", s->node->path);
	}
	transfer(s);
}

static uint32 read_register(Bcm2835Spi *s, uint32 offset)
{
	uint32 value;

	switch (offset) {
	case SPI_CS:
		return status(s);
	case SPI_FIFO:
		value = read_fifo(s);
		transfer(s);
		return value;
	case SPI_CLK:
		return s->clk;
	case SPI_DLEN:
		return s->dlen;
	case SPI_LTOH:
		return s->ltoh;
	default:
		return s->dc;
	}
}

static void write_register(Bcm2835Spi *s, uint32 offset, uint32 value)
{
	switch (offset) {
	case SPI_CS:
		write_control(s, value);
		break;
	case SPI_FIFO:
		write_fifo(s, value);
		transfer(s);
		break;
	case SPI_CLK:
		s->clk = value & 0xFFFFU;
		break;
	case SPI_DLEN:
		s->dlen = value & 0xFFFFU;
		s->tx_left = s->dlen;
		s->rx_left = s->dlen;
		transfer(s);
		break;
	case SPI_LTOH:
		s->ltoh = value & 0xFU;
		break;
	default:
		s->dc = value;
		break;
	}
}

static std_bool access_is_valid(const Bcm2835Spi *s, uint64 address, uint32 size)
{
	return (address >= s->base) && (address < (s->base + SPI_REGISTERS)) && (size == 4U) && ((address & 3U) == 0U);
}

static sint32 spi_mmio_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Bcm2835Spi *s = instance;

	if (!access_is_valid(s, address, size)) {
		return -1;
	}
	*value = read_register(s, (uint32)(address - s->base));
	return 0;
}

static sint32 spi_mmio_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Bcm2835Spi *s = instance;

	if (!access_is_valid(s, address, size)) {
		return -1;
	}
	write_register(s, (uint32)(address - s->base), (uint32)value);
	return 0;
}

static const AthrillDeviceMmioOps spi_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), spi_mmio_read, spi_mmio_write
};

static sint32 spi_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	Bcm2835Spi *s;
	uint64 size;

	if ((ops == NULL) || (ops->time_now == NULL) || (ops->irq_set == NULL) ||
	    (node->ops->struct_size < sizeof(AthrillDeviceNodeOps)) || (node->ops->get_reg == NULL)) {
		return -1;
	}
	s = calloc(1U, sizeof(*s));
	if (s == NULL) {
		return -1;
	}
	s->target_ops = ops;
	s->target = args->target;
	s->node = node;
	s->bus.target_ops = ops;
	s->bus.target = args->target;
	if ((node->ops->get_reg(node->context, 0U, &s->base, &size) != 0) || (size < SPI_REGISTERS)) {
		fprintf(stderr, "%s: reg is missing or too small\n", node->path);
		free(s);
		return -1;
	}
	*instance = s;
	return 0;
}

static void spi_destroy(void *instance)
{
	Bcm2835Spi *s = instance;

	spi_bus_destroy(&s->bus);
	free(s);
}

static sint32 spi_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Bcm2835Spi *s = instance;
	uint32 cell;

	s->resources = args->resources;
	s->context = args->context;
	s->has_dma = ((s->node->ops->get_u32 != NULL) &&
		(s->node->ops->get_u32(s->node->context, "dmas", 0U, &cell) == 0)) ? TRUE : FALSE;
	if (args->resources->get_interrupt(args->context, NULL, 0U, &s->irq) != 0) {
		return -1;
	}
	return spi_bus_connect(&s->bus, args);
}

static sint32 spi_reset(void *instance)
{
	Bcm2835Spi *s = instance;

	s->cs = CS_REN;
	s->clk = 0U;
	s->dlen = 0U;
	s->ltoh = LTOH_RESET;
	s->dc = DC_RESET;
	memset(&s->tx, 0, sizeof(s->tx));
	memset(&s->rx, 0, sizeof(s->rx));
	s->tx_left = 0U;
	s->rx_left = 0U;
	spi_bus_reset(&s->bus);
	transfer(s);
	return 0;
}

static sint32 spi_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	return 0;
}

static void fifo_fields(Fifo *fifo, const AthrillStateIo *io)
{
	uint32 count = ATHRILL_STATE_U32(io, fifo, count, FIFO_SIZE);
	uint32 i;

	if (io->mode == ATHRILL_STATE_LOAD) {
		fifo->head = 0U;
	}
	for (i = 0U; i < count; i++) {
		ATHRILL_STATE_U8(io, fifo, data[(fifo->head + i) % FIFO_SIZE], UINT8_MAX);
	}
}

static void spi_fields(void *instance, const AthrillStateIo *io)
{
	Bcm2835Spi *s = instance;

	ATHRILL_STATE_BOOL(io, s, irq_level);
	ATHRILL_STATE_U32(io, s, cs, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, clk, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, dlen, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, ltoh, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, dc, UINT32_MAX);
	fifo_fields(&s->tx, io);
	fifo_fields(&s->rx, io);
	ATHRILL_STATE_BOOL(io, s, told_dma);
	ATHRILL_STATE_U32(io, s, tx_left, UINT32_MAX);
	ATHRILL_STATE_U32(io, s, rx_left, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, s, tx_request);
	ATHRILL_STATE_BOOL(io, s, rx_request);
	spi_bus_state(&s->bus, io);
}

static void spi_loaded(void *instance)
{
	Bcm2835Spi *s = instance;

	spi_bus_loaded(&s->bus);
}

static const AthrillDeviceStateOps spi_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2835-spi", 1, NULL, spi_fields, spi_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_bcm2835_spi_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2835-spi", "1", NULL,
	spi_create, spi_destroy, &spi_mmio, NULL, NULL, NULL,
	spi_connect, spi_reset, spi_tick, NULL, NULL, &spi_state
};
