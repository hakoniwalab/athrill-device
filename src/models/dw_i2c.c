/*
 * DesignWare I2C master, snps,designware-i2c. Sources: Raspberry Pi pico-sdk
 * regs/i2c.h (2.01), RP1 Peripherals 3.5 (2.02, 32 entries per FIFO),
 * OpenBSD sys/dev/ic/dwiic.c and Zephyr i2c_dw.c.
 *
 * Commands run at register access time. The clock counts are kept for
 * readback. The chip can refuse its address, but write_byte has no reply:
 * every data byte is acknowledged. The chip gets no master ACK or NACK
 * after read_byte. A repeated START calls start again without a stop.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stdio.h>
#include <stdlib.h>

#define CON 0x00U
#define TAR 0x04U
#define SAR 0x08U
#define DATA_CMD 0x10U
#define SS_HCNT 0x14U
#define SS_LCNT 0x18U
#define FS_HCNT 0x1CU
#define FS_LCNT 0x20U
#define INTR_STAT 0x2CU
#define INTR_MASK 0x30U
#define RAW_INTR_STAT 0x34U
#define RX_TL 0x38U
#define TX_TL 0x3CU
#define CLR_INTR 0x40U
#define CLR_RX_UNDER 0x44U
#define CLR_RX_OVER 0x48U
#define CLR_TX_OVER 0x4CU
#define CLR_TX_ABRT 0x54U
#define CLR_ACTIVITY 0x5CU
#define CLR_STOP_DET 0x60U
#define CLR_START_DET 0x64U
#define ENABLE 0x6CU
#define STATUS 0x70U
#define TXFLR 0x74U
#define RXFLR 0x78U
#define SDA_HOLD 0x7CU
#define TX_ABRT_SOURCE 0x80U
#define SLV_DATA_NACK_ONLY 0x84U
#define DMA_CR 0x88U
#define DMA_TDLR 0x8CU
#define DMA_RDLR 0x90U
#define SDA_SETUP 0x94U
#define ACK_GENERAL_CALL 0x98U
#define ENABLE_STATUS 0x9CU
#define FS_SPKLEN 0xA0U
#define COMP_PARAM_1 0xF4U
#define COMP_VERSION 0xF8U
#define COMP_TYPE 0xFCU
#define REGISTERS 0x100U
#define DEPTH 32U

#define MASTER (1U << 0)
#define SPEED (3U << 1)
#define TEN_BIT (1U << 4)
#define RESTART_EN (1U << 5)
#define SLAVE_DISABLE (1U << 6)
#define HOLD_RX (1U << 9)
#define SPECIAL (1U << 11)
#define READ (1U << 8)
#define STOP (1U << 9)
#define RESTART (1U << 10)
#define FIRST (1U << 11)
#define EN (1U << 0)
#define ABORT (1U << 1)
#define BLOCK (1U << 2)

#define RX_UNDER (1U << 0)
#define RX_OVER (1U << 1)
#define RX_FULL (1U << 2)
#define TX_OVER (1U << 3)
#define TX_EMPTY (1U << 4)
#define TX_ABRT (1U << 6)
#define ACTIVITY (1U << 8)
#define STOP_DET (1U << 9)
#define START_DET (1U << 10)
#define LATCHED (RX_UNDER | RX_OVER | TX_OVER | TX_ABRT | ACTIVITY | STOP_DET | START_DET)

#define NO_ACK (1U << 0)
#define TEN_NO_ACK (1U << 1)
#define GC_NO_ACK (1U << 4)
#define MASTER_OFF (1U << 11)
#define USER_ABORT (1U << 16)
#define FLUSH_SHIFT 23U
#define FLUSH_MASK (0x1FFU << FLUSH_SHIFT)

#define BUS_IDLE 0U
#define BUS_WRITE 1U
#define BUS_READ 2U

#define WARN_SLAVE 1U
#define WARN_DMA 2U
#define WARN_SPECIAL 4U
#define WARN_TEN 8U

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	const AthrillDeviceResourceOps *resources;
	void *resource_context;
	uint64 base;
	uint64 size;
	AthrillDeviceIrqLine irq;
	std_bool irq_level;
	uint32 con, tar, sar;
	uint32 ss_hcnt, ss_lcnt, fs_hcnt, fs_lcnt;
	uint32 mask, flags, rx_tl, tx_tl, enable;
	uint32 sda_hold, abort_source, slv_data_nack_only;
	uint32 dma_cr, dma_tdlr, dma_rdlr, sda_setup, ack_general_call, fs_spklen;
	uint16 tx[DEPTH], rx[DEPTH];
	uint32 tx_head, tx_count, rx_head, rx_count;
	uint32 bus;
	const AthrillDeviceI2cPeripheralOps *chip;
	void *chip_instance;
	uint32 chip_at;		/* address plus 1, or 0 when idle */
	std_bool flushed;
	uint32 warnings;
} DwI2c;

static void warn_once(DwI2c *b, uint32 bit, const char *setting)
{
	if ((b->warnings & bit) == 0U) {
		fprintf(stderr, "%s: DesignWare I2C does not model %s\n", b->node->path, setting);
		b->warnings |= bit;
	}
}

static uint32 raw(const DwI2c *b)
{
	uint32 value = b->flags;

	if (b->rx_count > b->rx_tl) {
		value |= RX_FULL;
	}
	if ((b->enable & EN) && b->tx_count <= b->tx_tl) {
		value |= TX_EMPTY;
	}
	return value;
}

static void update_irq(DwI2c *b)
{
	std_bool level = (raw(b) & b->mask) != 0U;

	if (level != b->irq_level) {
		b->irq_level = level;
		(void)b->target_ops->irq_set(b->target, b->irq, level);
	}
}

static uint32 status(const DwI2c *b)
{
	uint32 value = b->bus != BUS_IDLE ? 0x21U : 0U;

	if (b->tx_count < DEPTH) {
		value |= 2U;
	}
	if (b->tx_count == 0U) {
		value |= 4U;
	}
	if (b->rx_count != 0U) {
		value |= 8U;
	}
	if (b->rx_count == DEPTH) {
		value |= 16U;
	}
	return value;
}

static const AthrillDeviceI2cPeripheralOps *find_chip(const DwI2c *b, uint32 address, void **instance)
{
	const AthrillDeviceI2cPeripheralOps *chip = NULL;

	*instance = NULL;
	if (b->resources->get_i2c_peripheral(b->resource_context, (uint16)address, &chip, instance) != 0 ||
	    chip == NULL || chip->start == NULL || chip->write_byte == NULL || chip->read_byte == NULL ||
	    chip->stop == NULL) {
		return NULL;
	}
	return chip;
}

static void stop(DwI2c *b)
{
	if (b->chip != NULL) {
		b->chip->stop(b->chip_instance);
	}
	b->chip = NULL;
	b->chip_instance = NULL;
	b->chip_at = 0U;
	b->bus = BUS_IDLE;
	b->flags |= STOP_DET;
}

static void empty_fifos(DwI2c *b)
{
	b->tx_head = 0U;
	b->rx_head = 0U;
	b->tx_count = 0U;
	b->rx_count = 0U;
}

static void abort_transfer(DwI2c *b, uint32 cause)
{
	stop(b);
	b->abort_source = cause | (b->tx_count << FLUSH_SHIFT);
	empty_fifos(b);
	b->flags |= TX_ABRT;
	b->flushed = TRUE;
}

static std_bool start(DwI2c *b, uint32 direction)
{
	uint32 address = b->tar & 0x7FU;
	void *instance;
	const AthrillDeviceI2cPeripheralOps *chip;

	if (b->bus != BUS_IDLE && !(b->con & RESTART_EN)) {
		stop(b);
	}
	b->flags |= START_DET | ACTIVITY;
	if (b->tar & SPECIAL) {
		warn_once(b, WARN_SPECIAL, "SPECIAL");
		abort_transfer(b, GC_NO_ACK);
		return FALSE;
	}
	if (b->con & TEN_BIT) {
		warn_once(b, WARN_TEN, "10-bit addresses");
		abort_transfer(b, TEN_NO_ACK);
		return FALSE;
	}
	chip = find_chip(b, address, &instance);
	if (chip == NULL || !chip->start(instance, direction == BUS_READ)) {
		abort_transfer(b, NO_ACK);
		return FALSE;
	}
	b->chip = chip;
	b->chip_instance = instance;
	b->chip_at = address + 1U;
	b->bus = direction;
	return TRUE;
}

static void receive(DwI2c *b, std_bool first)
{
	uint16 byte = b->chip->read_byte(b->chip_instance);

	if (b->rx_count == DEPTH) {
		b->flags |= RX_OVER;
		return;
	}
	b->rx[(b->rx_head + b->rx_count) % DEPTH] = byte | (first ? FIRST : 0U);
	b->rx_count++;
}

static void transfer(DwI2c *b)
{
	while (b->tx_count != 0U && !(b->enable & BLOCK)) {
		uint16 command = b->tx[b->tx_head];
		uint32 direction = (command & READ) ? BUS_READ : BUS_WRITE;
		std_bool first = b->bus != direction || (command & RESTART);

		if ((command & READ) && (b->con & HOLD_RX) && b->rx_count == DEPTH) {
			return;
		}
		/* The failing command has already left the FIFO when the abort counts the rest. */
		b->tx_head = (b->tx_head + 1U) % DEPTH;
		b->tx_count--;
		if (!(b->con & MASTER)) {
			abort_transfer(b, MASTER_OFF);
			return;
		}
		if (first && !start(b, direction)) {
			return;
		}
		if (direction == BUS_READ) {
			receive(b, first);
		} else {
			b->chip->write_byte(b->chip_instance, (uint8)command);
		}
		if (command & STOP) {
			stop(b);
		}
	}
}

static void enqueue(DwI2c *b, uint32 value)
{
	if (!(b->enable & EN) || b->flushed) {
		return;
	}
	if (b->tx_count == DEPTH) {
		b->flags |= TX_OVER;
		return;
	}
	b->tx[(b->tx_head + b->tx_count) % DEPTH] = value & 0x7FFU;
	b->tx_count++;
	transfer(b);
}

static uint32 dequeue(DwI2c *b)
{
	uint32 value;

	if (b->rx_count == 0U) {
		b->flags |= RX_UNDER;
		return 0U;
	}
	value = b->rx[b->rx_head];
	b->rx_head = (b->rx_head + 1U) % DEPTH;
	b->rx_count--;
	transfer(b);
	return value;
}

static void write_enable(DwI2c *b, uint32 value)
{
	std_bool enabled = (b->enable & EN) != 0U;

	b->enable = value & (EN | BLOCK);
	if (!(b->enable & EN)) {
		if (b->bus != BUS_IDLE) {
			stop(b);
		}
		empty_fifos(b);
		b->flags &= ~(RX_UNDER | RX_OVER | TX_OVER | ACTIVITY);
		b->flushed = FALSE;
		b->abort_source &= ~FLUSH_MASK;
		return;
	}
	if (!enabled && !(b->con & SLAVE_DISABLE)) {
		warn_once(b, WARN_SLAVE, "slave mode");
	}
	if (enabled && (value & ABORT) && (b->bus != BUS_IDLE || b->tx_count != 0U)) {
		abort_transfer(b, USER_ABORT);
		return;
	}
	transfer(b);
}

static void clear(DwI2c *b, uint32 bits)
{
	if (b->bus != BUS_IDLE) {
		bits &= ~ACTIVITY;
	}
	if (bits & TX_ABRT) {
		b->flushed = FALSE;
		b->abort_source = 0U;
	}
	b->flags &= ~bits;
}

static uint32 read_register(DwI2c *b, uint32 offset)
{
	switch (offset) {
	case CON:
		return b->con;
	case TAR:
		return b->tar;
	case SAR:
		return b->sar;
	case DATA_CMD:
		return dequeue(b);
	case SS_HCNT:
		return b->ss_hcnt;
	case SS_LCNT:
		return b->ss_lcnt;
	case FS_HCNT:
		return b->fs_hcnt;
	case FS_LCNT:
		return b->fs_lcnt;
	case INTR_STAT:
		return raw(b) & b->mask;
	case INTR_MASK:
		return b->mask;
	case RAW_INTR_STAT:
		return raw(b);
	case RX_TL:
		return b->rx_tl;
	case TX_TL:
		return b->tx_tl;
	case CLR_INTR:
		clear(b, LATCHED);
		return 0U;
	case CLR_RX_UNDER:
		clear(b, RX_UNDER);
		return 0U;
	case CLR_RX_OVER:
		clear(b, RX_OVER);
		return 0U;
	case CLR_TX_OVER:
		clear(b, TX_OVER);
		return 0U;
	case CLR_TX_ABRT:
		clear(b, TX_ABRT);
		return 0U;
	case CLR_ACTIVITY:
		clear(b, ACTIVITY);
		return 0U;
	case CLR_STOP_DET:
		clear(b, STOP_DET);
		return 0U;
	case CLR_START_DET:
		clear(b, START_DET);
		return 0U;
	case ENABLE:
		return b->enable;
	case STATUS:
		return status(b);
	case TXFLR:
		return b->tx_count;
	case RXFLR:
		return b->rx_count;
	case SDA_HOLD:
		return b->sda_hold;
	case TX_ABRT_SOURCE:
		return b->abort_source;
	case SLV_DATA_NACK_ONLY:
		return b->slv_data_nack_only;
	case DMA_CR:
		return b->dma_cr;
	case DMA_TDLR:
		return b->dma_tdlr;
	case DMA_RDLR:
		return b->dma_rdlr;
	case SDA_SETUP:
		return b->sda_setup;
	case ACK_GENERAL_CALL:
		return b->ack_general_call;
	case ENABLE_STATUS:
		return b->enable & EN;
	case FS_SPKLEN:
		return b->fs_spklen;
	case COMP_PARAM_1:
		return 0x1F1FEAU;
	case COMP_VERSION:
		return 0x3230322AU;
	case COMP_TYPE:
		return 0x44570140U;
	default:
		/* CLR_RESTART_DET and the slave clears have no latched bit here. */
		return 0U;
	}
}

static uint32 minimum(uint32 value, uint32 least)
{
	return value < least ? least : value;
}

static uint32 threshold(uint32 value)
{
	value &= 0xFFU;
	return value > DEPTH ? DEPTH : value;
}

static void configure(DwI2c *b, uint32 offset, uint32 value)
{
	switch (offset) {
	case CON:
		b->con = value & 0x3FFU;
		if (!(b->con & SPEED)) {
			b->con |= 4U;
		}
		break;
	case TAR:
		b->tar = value & 0xFFFU;
		break;
	case SAR:
		b->sar = value & 0x3FFU;
		break;
	case SS_HCNT:
		b->ss_hcnt = minimum(value & 0xFFFFU, 6U);
		break;
	case SS_LCNT:
		b->ss_lcnt = minimum(value & 0xFFFFU, 8U);
		break;
	case FS_HCNT:
		b->fs_hcnt = minimum(value & 0xFFFFU, 6U);
		break;
	case FS_LCNT:
		b->fs_lcnt = minimum(value & 0xFFFFU, 8U);
		break;
	case SDA_HOLD:
		b->sda_hold = value & 0xFFFFFFU;
		break;
	case SLV_DATA_NACK_ONLY:
		b->slv_data_nack_only = value & 1U;
		break;
	case SDA_SETUP:
		b->sda_setup = value & 0xFFU;
		break;
	case FS_SPKLEN:
		b->fs_spklen = minimum(value & 0xFFU, 1U);
		break;
	default:
		break;
	}
}

static void write_register(DwI2c *b, uint32 offset, uint32 value)
{
	switch (offset) {
	case DATA_CMD:
		enqueue(b, value);
		break;
	case INTR_MASK:
		b->mask = value & 0x1FFFU;
		break;
	case RX_TL:
		b->rx_tl = threshold(value);
		break;
	case TX_TL:
		b->tx_tl = threshold(value);
		break;
	case ENABLE:
		write_enable(b, value);
		break;
	case DMA_CR:
		b->dma_cr = value & 3U;
		if (b->dma_cr != 0U) {
			warn_once(b, WARN_DMA, "DMA");
		}
		break;
	case DMA_TDLR:
		b->dma_tdlr = value & (DEPTH - 1U);
		break;
	case DMA_RDLR:
		b->dma_rdlr = value & (DEPTH - 1U);
		break;
	case ACK_GENERAL_CALL:
		b->ack_general_call = value & 1U;
		break;
	default:
		if (!(b->enable & EN)) {
			configure(b, offset, value);
		}
		break;
	}
}

static std_bool access_is_valid(const DwI2c *b, uint64 address, uint32 size)
{
	return size == 4U && (address & 3U) == 0U && address >= b->base && address - b->base <= b->size - 4U;
}

static sint32 i2c_mmio_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	DwI2c *b = instance;

	if (!access_is_valid(b, address, size)) {
		return -1;
	}
	*value = address - b->base < REGISTERS ? read_register(b, (uint32)(address - b->base)) : 0U;
	update_irq(b);
	return 0;
}

static sint32 i2c_mmio_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	DwI2c *b = instance;

	if (!access_is_valid(b, address, size)) {
		return -1;
	}
	if (address - b->base < REGISTERS) {
		write_register(b, (uint32)(address - b->base), (uint32)value);
	}
	update_irq(b);
	return 0;
}

static const AthrillDeviceMmioOps i2c_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), i2c_mmio_read, i2c_mmio_write
};

static sint32 i2c_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	DwI2c *b;

	if (ops == NULL || ops->irq_set == NULL ||
	    node->ops->struct_size < sizeof(AthrillDeviceNodeOps) || node->ops->get_reg == NULL) {
		return -1;
	}
	b = calloc(1U, sizeof(*b));
	if (b == NULL) {
		return -1;
	}
	b->target_ops = ops;
	b->target = args->target;
	b->node = node;
	if (node->ops->get_reg(node->context, 0U, &b->base, &b->size) != 0 || b->size < REGISTERS) {
		fprintf(stderr, "%s: reg is missing or too small\n", node->path);
		free(b);
		return -1;
	}
	*instance = b;
	return 0;
}

static sint32 i2c_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	DwI2c *b = instance;

	b->resources = args->resources;
	b->resource_context = args->context;
	return args->resources->get_interrupt(args->context, NULL, 0U, &b->irq);
}

static sint32 i2c_reset(void *instance)
{
	DwI2c *b = instance;

	stop(b);
	empty_fifos(b);
	b->con = 0x65U;
	b->tar = 0x55U;
	b->sar = 0x55U;
	b->ss_hcnt = 0x28U;
	b->ss_lcnt = 0x2FU;
	b->fs_hcnt = 6U;
	b->fs_lcnt = 0xDU;
	b->mask = 0x8FFU;
	b->flags = 0U;
	b->rx_tl = 0U;
	b->tx_tl = 0U;
	b->enable = 0U;
	b->sda_hold = 1U;
	b->abort_source = 0U;
	b->slv_data_nack_only = 0U;
	b->dma_cr = 0U;
	b->dma_tdlr = 0U;
	b->dma_rdlr = 0U;
	b->sda_setup = 0x64U;
	b->ack_general_call = 1U;
	b->fs_spklen = 7U;
	b->flushed = FALSE;
	update_irq(b);
	return 0;
}

static sint32 i2c_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	return 0;
}

static std_bool valid_transfer(const DwI2c *b)
{
	void *instance;

	if (b->bus == BUS_IDLE) {
		return b->chip_at == 0U;
	}
	return (b->enable & EN) && (b->con & MASTER) && !(b->con & TEN_BIT) && !(b->tar & SPECIAL) &&
		(b->flags & ACTIVITY) && b->chip_at == (b->tar & 0x7FU) + 1U &&
		find_chip(b, b->chip_at - 1U, &instance) != NULL;
}

static std_bool valid_abort(const DwI2c *b)
{
	uint32 cause = b->abort_source & ~FLUSH_MASK;
	uint32 count = b->abort_source >> FLUSH_SHIFT;

	if (!(b->flags & TX_ABRT)) {
		return !b->flushed && b->abort_source == 0U;
	}
	if (cause != NO_ACK && cause != TEN_NO_ACK && cause != GC_NO_ACK && cause != MASTER_OFF &&
	    cause != USER_ABORT) {
		return FALSE;
	}
	if (!b->flushed) {
		return count == 0U;
	}
	return (b->enable & EN) && b->bus == BUS_IDLE && b->tx_count == 0U && b->rx_count == 0U &&
		count <= DEPTH && (count < DEPTH || cause == USER_ABORT);
}

static void check_state(const DwI2c *b, const AthrillStateIo *io)
{
	if (!(b->con & SPEED) || b->ss_hcnt < 6U || b->fs_hcnt < 6U || b->ss_lcnt < 8U ||
	    b->fs_lcnt < 8U || !b->fs_spklen || (b->enable & ABORT) || (b->flags & ~LATCHED)) {
		io->refuse(io->context, "invalid I2C register");
	}
	if (!valid_transfer(b) || !valid_abort(b)) {
		io->refuse(io->context, "invalid I2C transfer");
	}
	if (!(b->enable & EN) && (b->tx_count || b->rx_count || (b->flags & (ACTIVITY | RX_OVER | TX_OVER)))) {
		io->refuse(io->context, "disabled I2C with pending work");
	}
	if (b->tx_count && !(b->enable & BLOCK) &&
	    (!(b->con & HOLD_RX) || b->rx_count != DEPTH || !(b->tx[0] & READ))) {
		io->refuse(io->context, "I2C command would have run");
	}
	if (b->irq_level != ((raw(b) & b->mask) != 0U)) {
		io->refuse(io->context, "invalid I2C interrupt level");
	}
}

static void i2c_fields(void *instance, const AthrillStateIo *io)
{
	DwI2c *b = instance;
	DwI2c check = { .resources = b->resources, .resource_context = b->resource_context };
	uint32 tx_head = b->tx_head;
	uint32 rx_head = b->rx_head;

	check.irq_level = ATHRILL_STATE_BOOL(io, b, irq_level);
	check.con = ATHRILL_STATE_U32(io, b, con, 0x3FFU);
	check.tar = ATHRILL_STATE_U32(io, b, tar, 0xFFFU);
	ATHRILL_STATE_U32(io, b, sar, 0x3FFU);
	check.ss_hcnt = ATHRILL_STATE_U32(io, b, ss_hcnt, 0xFFFFU);
	check.ss_lcnt = ATHRILL_STATE_U32(io, b, ss_lcnt, 0xFFFFU);
	check.fs_hcnt = ATHRILL_STATE_U32(io, b, fs_hcnt, 0xFFFFU);
	check.fs_lcnt = ATHRILL_STATE_U32(io, b, fs_lcnt, 0xFFFFU);
	check.mask = ATHRILL_STATE_U32(io, b, mask, 0x1FFFU);
	check.flags = ATHRILL_STATE_U32(io, b, flags, LATCHED);
	check.rx_tl = ATHRILL_STATE_U32(io, b, rx_tl, DEPTH);
	check.tx_tl = ATHRILL_STATE_U32(io, b, tx_tl, DEPTH);
	check.enable = ATHRILL_STATE_U32(io, b, enable, EN | BLOCK);
	ATHRILL_STATE_U32(io, b, sda_hold, 0xFFFFFFU);
	check.abort_source = ATHRILL_STATE_U32(io, b, abort_source, UINT32_MAX);
	ATHRILL_STATE_U32(io, b, slv_data_nack_only, 1U);
	ATHRILL_STATE_U32(io, b, dma_cr, 3U);
	ATHRILL_STATE_U32(io, b, dma_tdlr, DEPTH - 1U);
	ATHRILL_STATE_U32(io, b, dma_rdlr, DEPTH - 1U);
	ATHRILL_STATE_U32(io, b, sda_setup, 0xFFU);
	ATHRILL_STATE_U32(io, b, ack_general_call, 1U);
	check.fs_spklen = ATHRILL_STATE_U32(io, b, fs_spklen, 0xFFU);
	if (io->mode == ATHRILL_STATE_LOAD) {
		b->tx_head = 0U;
		b->rx_head = 0U;
		tx_head = 0U;
		rx_head = 0U;
	}
	check.tx_count = ATHRILL_STATE_U32(io, b, tx_count, DEPTH);
	for (uint32 i = 0U; i < check.tx_count; i++) {
		check.tx[i] = ATHRILL_STATE_U16(io, b, tx[(tx_head + i) % DEPTH], 0x7FFU);
	}
	check.rx_count = ATHRILL_STATE_U32(io, b, rx_count, DEPTH);
	for (uint32 i = 0U; i < check.rx_count; i++) {
		uint16 entry = ATHRILL_STATE_U16(io, b, rx[(rx_head + i) % DEPTH], FIRST | 0xFFU);
		if (entry & ~(FIRST | 0xFFU)) {
			io->refuse(io->context, "invalid I2C receive byte");
		}
	}
	check.bus = ATHRILL_STATE_U32(io, b, bus, BUS_READ);
	check.chip_at = ATHRILL_STATE_U32(io, b, chip_at, 128U);
	check.flushed = ATHRILL_STATE_BOOL(io, b, flushed);
	ATHRILL_STATE_U32(io, b, warnings, 15U);
	if (io->mode == ATHRILL_STATE_CHECK) {
		check_state(&check, io);
	}
}

static void i2c_loaded(void *instance)
{
	DwI2c *b = instance;

	b->chip = NULL;
	b->chip_instance = NULL;
	if (b->chip_at != 0U) {
		b->chip = find_chip(b, b->chip_at - 1U, &b->chip_instance);
	}
}

static const AthrillDeviceStateOps i2c_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "snps,designware-i2c", 1, NULL, i2c_fields, i2c_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_dw_i2c_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "dw-i2c", "1", NULL,
	i2c_create, free, &i2c_mmio, NULL, NULL, NULL,
	i2c_connect, i2c_reset, i2c_tick, NULL, NULL, &i2c_state
};
