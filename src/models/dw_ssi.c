/*
 * DesignWare SPI master, snps,dw-apb-ssi. Sources: Raspberry Pi pico-sdk
 * regs/ssi.h (4.01, BSD-3-Clause), RP1 Peripherals 3.6 (4.02a) and
 * Zephyr spi_dw.c (Apache-2.0).
 *
 * One data line in each direction. SER lets the clock run, while cs-gpios
 * selects the chip. A frame takes no time and its bytes go high first.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "spi_bus.h"

#include <stdio.h>
#include <stdlib.h>

#define CTRLR0 0x00U
#define CTRLR1 0x04U
#define SSIENR 0x08U
#define MWCR 0x0CU
#define SER 0x10U
#define BAUDR 0x14U
#define TXFTLR 0x18U
#define RXFTLR 0x1CU
#define TXFLR 0x20U
#define RXFLR 0x24U
#define SR 0x28U
#define IMR 0x2CU
#define ISR 0x30U
#define RISR 0x34U
#define TXOICR 0x38U
#define RXOICR 0x3CU
#define RXUICR 0x40U
#define MSTICR 0x44U
#define ICR 0x48U
#define DMACR 0x4CU
#define DMATDLR 0x50U
#define DMARDLR 0x54U
#define IDR 0x58U
#define VERSION 0x5CU
#define DR 0x60U
#define DR_LAST 0xECU
#define RX_SAMPLE_DLY 0xF0U
#define SPI_CTRLR0 0xF4U
#define TXD_DRIVE_EDGE 0xF8U
#define REGISTERS 0x100U
#define DEPTH 32U
#define RDMAE 1U
#define TDMAE 2U

#define CTRLR0_MASK 0x017FFFFFU
#define SPI_CTRLR0_MASK 0xFF07FB3FU
#define FRF (3U << 4)
#define SRL (1U << 11)
#define SPI_FRF (3U << 21)

#define TX_EMPTY (1U << 0)
#define TX_OVER (1U << 1)
#define RX_UNDER (1U << 2)
#define RX_OVER (1U << 3)
#define RX_FULL (1U << 4)
#define LATCHED (TX_OVER | RX_UNDER | RX_OVER)

#define WARN_SIZE 1U
#define WARN_TMOD2 2U
#define WARN_TMOD3 4U
#define WARN_FRF 8U
#define WARN_SPI_FRF 16U
#define WARN_SRL 32U
#define WARN_DMA 64U

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	uint64 base;
	uint64 size;
	AthrillDeviceIrqLine irq;
	std_bool irq_level;
	uint32 ctrlr0, ctrlr1, ssienr, mwcr, ser, baudr;
	uint32 txftlr, rxftlr, imr, flags;
	uint32 dmacr, dmatdlr, dmardlr;
	uint32 rx_sample_dly, spi_ctrlr0, txd_drive_edge;
	uint32 tx[DEPTH], rx[DEPTH];
	uint32 tx_head, tx_count, rx_head, rx_count;
	uint32 warnings;
	SpiBus bus;
	const AthrillDeviceResourceOps *resources;
	void *context;
	std_bool has_dma;
	std_bool tx_request, rx_request;
} DwSsi;

static void warn_once(DwSsi *s, uint32 bit, const char *setting)
{
	if (!(s->warnings & bit)) {
		fprintf(stderr, "%s: DesignWare SPI does not model %s\n", s->node->path, setting);
		s->warnings |= bit;
	}
}

static uint32 raw(const DwSsi *s)
{
	uint32 value = s->flags;

	if (s->ssienr && s->tx_count <= s->txftlr) {
		value |= TX_EMPTY;
	}
	if (s->rx_count > s->rxftlr) {
		value |= RX_FULL;
	}
	return value;
}

static std_bool wants_rx(const DwSsi *s)
{
	return s->has_dma && (s->dmacr & RDMAE) && s->rx_count != 0U;
}

static std_bool wants_tx(const DwSsi *s)
{
	/* Leave room for every reply even if the DMA serves TX first. */
	if ((s->ctrlr0 & (3U << 8)) == 0U && (s->dmacr & RDMAE) && s->tx_count + s->rx_count >= DEPTH) {
		return FALSE;
	}
	return s->has_dma && (s->dmacr & TDMAE) && s->ssienr && s->tx_count <= s->dmatdlr && s->tx_count < DEPTH;
}

static void update_lines(DwSsi *s)
{
	std_bool level = (raw(s) & s->imr) != 0U;

	if (level != s->irq_level) {
		s->irq_level = level;
		(void)s->target_ops->irq_set(s->target, s->irq, level);
	}
	if (!s->has_dma) {
		return;
	}
	/* The DMA can access DR before returning. Recheck TX after asking for RX. */
	level = wants_rx(s);
	if (level != s->rx_request) {
		s->rx_request = level;
		(void)s->resources->dma_request(s->context, "rx", level);
	}
	level = wants_tx(s);
	if (level != s->tx_request) {
		s->tx_request = level;
		(void)s->resources->dma_request(s->context, "tx", level);
	}
}

static uint32 status(const DwSsi *s)
{
	uint32 value = 0U;

	if (s->tx_count < DEPTH) {
		value |= 2U;
	}
	if (s->tx_count == 0U) {
		value |= 4U;
	}
	if (s->rx_count != 0U) {
		value |= 8U;
	}
	if (s->rx_count == DEPTH) {
		value |= 16U;
	}
	return value;
}

static uint32 frame_bytes(DwSsi *s, uint32 mode)
{
	uint32 dfs = (s->ctrlr0 >> 16) & 31U;
	uint32 bits = (dfs ? dfs : s->ctrlr0 & 15U) + 1U;

	if (bits % 8U) {
		warn_once(s, WARN_SIZE, "this frame size");
	}
	if (mode == 2U) {
		warn_once(s, WARN_TMOD2, "TMOD 2");
	}
	if (mode == 3U) {
		warn_once(s, WARN_TMOD3, "TMOD 3");
	}
	if (s->ctrlr0 & FRF) {
		warn_once(s, WARN_FRF, "FRF");
	}
	if (s->ctrlr0 & SPI_FRF) {
		warn_once(s, WARN_SPI_FRF, "SPI_FRF");
	}
	if (s->ctrlr0 & SRL) {
		warn_once(s, WARN_SRL, "SRL");
	}
	if (bits % 8U || mode > 1U || (s->ctrlr0 & (FRF | SPI_FRF | SRL))) {
		return 0U;
	}
	return bits / 8U;
}

static void exchange(DwSsi *s, uint32 frame, uint32 bytes, uint32 mode)
{
	uint32 answer = 0U;

	while (bytes != 0U) {
		bytes--;
		answer = (answer << 8) | spi_bus_exchange(&s->bus, (uint8)(frame >> (8U * bytes)));
	}
	if (mode == 1U) {
		return;
	}
	if (s->rx_count == DEPTH) {
		s->flags |= RX_OVER;
		return;
	}
	s->rx[(s->rx_head + s->rx_count) % DEPTH] = answer;
	s->rx_count++;
}

static std_bool ready(const DwSsi *s)
{
	return s->ssienr && s->ser && s->baudr;
}

static void transfer(DwSsi *s)
{
	uint32 mode = (s->ctrlr0 >> 8) & 3U;
	uint32 bytes;

	if (!ready(s) || !s->tx_count) {
		return;
	}
	bytes = frame_bytes(s, mode);
	while (s->tx_count) {
		uint32 frame = s->tx[s->tx_head];

		s->tx_head = (s->tx_head + 1U) % DEPTH;
		s->tx_count--;
		if (bytes) {
			exchange(s, frame, bytes, mode);
		}
	}
}

static void enqueue(DwSsi *s, uint32 value)
{
	if (!s->ssienr) {
		return;
	}
	if (s->tx_count == DEPTH) {
		s->flags |= TX_OVER;
		return;
	}
	/* A waiting frame uses the format in force when the clock starts. */
	s->tx[(s->tx_head + s->tx_count) % DEPTH] = value;
	s->tx_count++;
	transfer(s);
}

static uint32 dequeue(DwSsi *s)
{
	uint32 value;

	if (!s->rx_count) {
		s->flags |= RX_UNDER;
		return 0U;
	}
	value = s->rx[s->rx_head];
	s->rx_head = (s->rx_head + 1U) % DEPTH;
	s->rx_count--;
	return value;
}

static uint32 read_register(DwSsi *s, uint32 offset)
{
	if (offset >= DR && offset <= DR_LAST) {
		return dequeue(s);
	}
	switch (offset) {
	case CTRLR0:
		return s->ctrlr0;
	case CTRLR1:
		return s->ctrlr1;
	case SSIENR:
		return s->ssienr;
	case MWCR:
		return s->mwcr;
	case SER:
		return s->ser;
	case BAUDR:
		return s->baudr;
	case TXFTLR:
		return s->txftlr;
	case RXFTLR:
		return s->rxftlr;
	case TXFLR:
		return s->tx_count;
	case RXFLR:
		return s->rx_count;
	case SR:
		return status(s);
	case IMR:
		return s->imr;
	case ISR:
		return raw(s) & s->imr;
	case RISR:
		return raw(s);
	case TXOICR:
		s->flags &= ~TX_OVER;
		return 0U;
	case RXOICR:
		s->flags &= ~RX_OVER;
		return 0U;
	case RXUICR:
		s->flags &= ~RX_UNDER;
		return 0U;
	case MSTICR:
		return 0U;
	case ICR:
		s->flags = 0U;
		return 0U;
	case DMACR:
		return s->dmacr;
	case DMATDLR:
		return s->dmatdlr;
	case DMARDLR:
		return s->dmardlr;
	case IDR:
		return 0x51535049U;
	case VERSION:
		return 0x3430322AU;
	case RX_SAMPLE_DLY:
		return s->rx_sample_dly;
	case SPI_CTRLR0:
		return s->spi_ctrlr0;
	case TXD_DRIVE_EDGE:
		return s->txd_drive_edge;
	default:
		return 0U;
	}
}

static void empty_fifos(DwSsi *s)
{
	s->tx_head = 0U;
	s->tx_count = 0U;
	s->rx_head = 0U;
	s->rx_count = 0U;
}

static void write_register(DwSsi *s, uint32 offset, uint32 value)
{
	if (offset >= DR && offset <= DR_LAST) {
		enqueue(s, value);
		return;
	}
	switch (offset) {
	case CTRLR0:
		s->ctrlr0 = value & CTRLR0_MASK;
		transfer(s);
		break;
	case CTRLR1:
		s->ctrlr1 = value & 0xFFFFU;
		break;
	case SSIENR:
		s->ssienr = value & 1U;
		if (!s->ssienr) {
			empty_fifos(s);
		}
		transfer(s);
		break;
	case MWCR:
		s->mwcr = value & 7U;
		break;
	case SER:
		s->ser = value & 0xFFFFU;
		transfer(s);
		break;
	case BAUDR:
		s->baudr = value & 0xFFFFU;
		transfer(s);
		break;
	case TXFTLR:
		if (value < DEPTH) {
			s->txftlr = value;
		}
		break;
	case RXFTLR:
		if (value < DEPTH) {
			s->rxftlr = value;
		}
		break;
	case IMR:
		s->imr = value & 0x3FU;
		break;
	case DMACR:
		s->dmacr = value & 3U;
		if (s->dmacr && !s->has_dma) {
			warn_once(s, WARN_DMA, "DMA");
		}
		break;
	case DMATDLR:
		s->dmatdlr = value & 0xFFU;
		break;
	case DMARDLR:
		s->dmardlr = value & 0xFFU;
		break;
	case RX_SAMPLE_DLY:
		s->rx_sample_dly = value & 0xFFU;
		break;
	case SPI_CTRLR0:
		s->spi_ctrlr0 = value & SPI_CTRLR0_MASK;
		break;
	case TXD_DRIVE_EDGE:
		s->txd_drive_edge = value & 0xFFU;
		break;
	default:
		break;
	}
}

static std_bool access_is_valid(const DwSsi *s, uint64 address, uint32 size)
{
	uint64 offset = address - s->base;

	if (size != 1U && size != 2U && size != 4U) {
		return FALSE;
	}
	return address >= s->base && offset <= s->size - size && address % size == 0U &&
		(size == 4U || (offset >= DR && offset <= DR_LAST));
}

static uint32 low_bytes(uint32 value, uint32 size)
{
	return value & (UINT32_MAX >> (32U - 8U * size));
}

static sint32 spi_mmio_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	DwSsi *s = instance;

	if (!access_is_valid(s, address, size)) {
		return -1;
	}
	*value = address - s->base < REGISTERS ? low_bytes(read_register(s, (uint32)(address - s->base)), size) : 0U;
	update_lines(s);
	return 0;
}

static sint32 spi_mmio_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	DwSsi *s = instance;

	if (!access_is_valid(s, address, size)) {
		return -1;
	}
	if (address - s->base < REGISTERS) {
		write_register(s, (uint32)(address - s->base), low_bytes((uint32)value, size));
	}
	update_lines(s);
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
	DwSsi *s;

	if (ops == NULL || ops->time_now == NULL || ops->irq_set == NULL ||
	    node->ops->struct_size < sizeof(AthrillDeviceNodeOps) || node->ops->get_reg == NULL) {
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
	if (node->ops->get_reg(node->context, 0U, &s->base, &s->size) != 0 || s->size < REGISTERS) {
		fprintf(stderr, "%s: reg is missing or too small\n", node->path);
		free(s);
		return -1;
	}
	*instance = s;
	return 0;
}

static void spi_destroy(void *instance)
{
	DwSsi *s = instance;

	spi_bus_destroy(&s->bus);
	free(s);
}

static sint32 spi_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	DwSsi *s = instance;
	uint32 cell;

	s->resources = args->resources;
	s->context = args->context;
	s->has_dma = s->node->ops->get_u32 != NULL &&
		s->node->ops->get_u32(s->node->context, "dmas", 0U, &cell) == 0;
	if (s->has_dma && !s->resources->dma_request) {
		return -1;
	}
	if (args->resources->get_interrupt(args->context, NULL, 0U, &s->irq) != 0) {
		return -1;
	}
	return spi_bus_connect(&s->bus, args);
}

static sint32 spi_reset(void *instance)
{
	DwSsi *s = instance;

	s->ctrlr0 = 0U;
	s->ctrlr1 = 0U;
	s->ssienr = 0U;
	s->mwcr = 0U;
	s->ser = 0U;
	s->baudr = 0U;
	s->txftlr = 0U;
	s->rxftlr = 0U;
	s->imr = 0U;
	s->flags = 0U;
	s->dmacr = 0U;
	s->dmatdlr = 0U;
	s->dmardlr = 0U;
	s->rx_sample_dly = 0U;
	s->spi_ctrlr0 = 0x03000000U;
	s->txd_drive_edge = 0U;
	empty_fifos(s);
	spi_bus_reset(&s->bus);
	update_lines(s);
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

static void check_state(const DwSsi *s, const AthrillStateIo *io)
{
	if ((s->ctrlr0 & ~CTRLR0_MASK) || (s->spi_ctrlr0 & ~SPI_CTRLR0_MASK) || (s->flags & ~LATCHED)) {
		io->refuse(io->context, "invalid SPI register");
	}
	if (!s->has_dma && s->dmacr && !(s->warnings & WARN_DMA)) {
		io->refuse(io->context, "missing SPI DMA warning");
	}
	if (s->rx_request != wants_rx(s) || s->tx_request != wants_tx(s)) {
		io->refuse(io->context, "invalid SPI DMA request");
	}
	if (!s->ssienr && (s->tx_count || s->rx_count)) {
		io->refuse(io->context, "disabled SPI with pending frames");
	}
	if (s->tx_count && ready(s)) {
		io->refuse(io->context, "SPI frame would have run");
	}
	if (s->irq_level != ((raw(s) & s->imr) != 0U)) {
		io->refuse(io->context, "invalid SPI interrupt level");
	}
}

static void fifo_fields(DwSsi *s, DwSsi *check, const AthrillStateIo *io)
{
	if (io->mode == ATHRILL_STATE_LOAD) {
		s->tx_head = 0U;
		s->rx_head = 0U;
	}
	check->tx_count = ATHRILL_STATE_U32(io, s, tx_count, DEPTH);
	for (uint32 i = 0U; i < check->tx_count; i++) {
		ATHRILL_STATE_U32(io, s, tx[(s->tx_head + i) % DEPTH], UINT32_MAX);
	}
	check->rx_count = ATHRILL_STATE_U32(io, s, rx_count, DEPTH);
	for (uint32 i = 0U; i < check->rx_count; i++) {
		ATHRILL_STATE_U32(io, s, rx[(s->rx_head + i) % DEPTH], UINT32_MAX);
	}
}

static void spi_fields(void *instance, const AthrillStateIo *io)
{
	DwSsi *s = instance;
	DwSsi check = {0};

	check.irq_level = ATHRILL_STATE_BOOL(io, s, irq_level);
	check.ctrlr0 = ATHRILL_STATE_U32(io, s, ctrlr0, CTRLR0_MASK);
	ATHRILL_STATE_U32(io, s, ctrlr1, 0xFFFFU);
	check.ssienr = ATHRILL_STATE_U32(io, s, ssienr, 1U);
	ATHRILL_STATE_U32(io, s, mwcr, 7U);
	check.ser = ATHRILL_STATE_U32(io, s, ser, 0xFFFFU);
	check.baudr = ATHRILL_STATE_U32(io, s, baudr, 0xFFFFU);
	check.txftlr = ATHRILL_STATE_U32(io, s, txftlr, DEPTH - 1U);
	check.rxftlr = ATHRILL_STATE_U32(io, s, rxftlr, DEPTH - 1U);
	check.imr = ATHRILL_STATE_U32(io, s, imr, 0x3FU);
	check.flags = ATHRILL_STATE_U32(io, s, flags, LATCHED);
	check.dmacr = ATHRILL_STATE_U32(io, s, dmacr, 3U);
	check.dmatdlr = ATHRILL_STATE_U32(io, s, dmatdlr, 0xFFU);
	ATHRILL_STATE_U32(io, s, dmardlr, 0xFFU);
	ATHRILL_STATE_U32(io, s, rx_sample_dly, 0xFFU);
	check.spi_ctrlr0 = ATHRILL_STATE_U32(io, s, spi_ctrlr0, SPI_CTRLR0_MASK);
	ATHRILL_STATE_U32(io, s, txd_drive_edge, 0xFFU);
	fifo_fields(s, &check, io);
	check.warnings = ATHRILL_STATE_U32(io, s, warnings, 0x7FU);
	check.tx_request = ATHRILL_STATE_BOOL(io, s, tx_request);
	check.rx_request = ATHRILL_STATE_BOOL(io, s, rx_request);
	if (io->mode == ATHRILL_STATE_CHECK) {
		check.has_dma = s->has_dma;
		check_state(&check, io);
	}
	spi_bus_state(&s->bus, io);
}

static void spi_loaded(void *instance)
{
	DwSsi *s = instance;

	spi_bus_loaded(&s->bus);
}

static const AthrillDeviceStateOps spi_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "snps,dw-apb-ssi", 1, NULL, spi_fields, spi_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_dw_ssi_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "dw-ssi", "1", NULL,
	spi_create, spi_destroy, &spi_mmio, NULL, NULL, NULL,
	spi_connect, spi_reset, spi_tick, NULL, NULL, &spi_state
};
