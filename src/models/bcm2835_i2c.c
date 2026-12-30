/*
 * The Raspberry Pi's I2C controllers (brcm,bcm2835-i2c, the same in the
 * BCM2711), as documented in Broadcom's "BCM2711 ARM Peripherals", chapter 3:
 * a master with 7-bit addresses and a FIFO of 16 bytes.
 *
 * Each step happens at the register access that allows it: DIV, DEL and CLKT
 * are kept, but a transfer takes no time and no chip stretches the clock. A
 * chip that does not answer sets ERR: for a write when the first byte is there
 * to be sent, so that TXW asks for it first, as on the wire.
 *
 * A repeated START is a START that firmware gives after the last byte of a
 * write and before its STOP. As there is no time between the two here, the
 * STOP waits until firmware looks at S, or until the INTD interrupt is on.
 *
 * The chips are the node's children, with their byte-level operations.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define I2C_C 0x00U
#define I2C_S 0x04U
#define I2C_DLEN 0x08U
#define I2C_A 0x0CU
#define I2C_FIFO 0x10U
#define I2C_DIV 0x14U
#define I2C_DEL 0x18U
#define I2C_CLKT 0x1CU
#define I2C_REGISTERS 0x20U

#define C_READ (1U << 0)
#define C_CLEAR (3U << 4)
#define C_ST (1U << 7)
#define C_INTD (1U << 8)
#define C_INTT (1U << 9)
#define C_INTR (1U << 10)
#define C_I2CEN (1U << 15)
#define C_KEPT (C_READ | C_INTD | C_INTT | C_INTR | C_I2CEN)

#define S_TA (1U << 0)
#define S_DONE (1U << 1)
#define S_TXW (1U << 2)
#define S_RXR (1U << 3)
#define S_TXD (1U << 4)
#define S_RXD (1U << 5)
#define S_TXE (1U << 6)
#define S_RXF (1U << 7)
#define S_ERR (1U << 8)
#define S_CLKT (1U << 9)

#define DIV_RESET 0x5DCU
#define DEL_RESET 0x00300030U
#define CLKT_RESET 0x40U
#define FIFO_SIZE 16U

#define BUS_IDLE 0U
#define BUS_WRITE 1U
#define BUS_READ 2U
#define BUS_WRITTEN 3U			/* the last byte is sent, the STOP not yet */

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	const AthrillDeviceResourceOps *resources;
	void *resource_context;
	uint64 base;
	AthrillDeviceIrqLine irq;
	std_bool irq_level;
	uint32 c;
	uint32 flags;			/* DONE, ERR */
	uint32 dlen;
	uint32 address;
	uint32 div;
	uint32 del;
	uint32 clkt;
	uint8 fifo[FIFO_SIZE];		/* one for both directions */
	uint32 head;
	uint32 count;
	uint32 bus;
	uint32 remaining;
	const AthrillDeviceI2cPeripheralOps *chip;	/* NULL: nobody answered */
	void *chip_instance;
	uint32 chip_at;			/* its address plus 1; 0: nobody */
} Bcm2835I2c;

static void fifo_push(Bcm2835I2c *b, uint8 data)
{
	if (b->count < FIFO_SIZE) {
		b->fifo[(b->head + b->count) % FIFO_SIZE] = data;
		b->count++;
	}
}

static uint8 fifo_pop(Bcm2835I2c *b)
{
	uint8 data;

	if (b->count == 0U) {
		return 0U;
	}
	data = b->fifo[b->head];
	b->head = (b->head + 1U) % FIFO_SIZE;
	b->count--;
	return data;
}

/* S as it is now */
static uint32 status(const Bcm2835I2c *b)
{
	uint32 value = b->flags;

	if (b->bus != BUS_IDLE) {
		value |= S_TA;
	}
	/* What can be sent and received is at once: a write under way has an empty FIFO, a read a full one. */
	if (b->bus == BUS_WRITE) {
		value |= S_TXW;
	}
	if (b->bus == BUS_READ) {
		value |= S_RXR;
	}
	/* The FIFO's content is what was received after a read, else what is to be sent. */
	if ((b->c & C_READ) != 0U) {
		value |= S_TXD | S_TXE;
		if (b->count != 0U) {
			value |= S_RXD;
		}
		if (b->count == FIFO_SIZE) {
			value |= S_RXF;
		}
	} else {
		if (b->count < FIFO_SIZE) {
			value |= S_TXD;
		}
		if (b->count == 0U) {
			value |= S_TXE;
		}
	}
	return value;
}

static void update_irq(Bcm2835I2c *b)
{
	uint32 value = status(b);
	std_bool level = FALSE;

	if (((b->c & C_INTD) != 0U) && ((value & S_DONE) != 0U)) {
		level = TRUE;
	}
	if (((b->c & C_INTT) != 0U) && ((value & S_TXW) != 0U)) {
		level = TRUE;
	}
	if (((b->c & C_INTR) != 0U) && ((value & S_RXR) != 0U)) {
		level = TRUE;
	}
	if (level != b->irq_level) {
		b->irq_level = level;
		(void)b->target_ops->irq_set(b->target, b->irq, level);
	}
}

/* STOP: the chip is told, and nothing is under way. */
static void stop(Bcm2835I2c *b)
{
	if ((b->bus != BUS_IDLE) && (b->chip != NULL)) {
		b->chip->stop(b->chip_instance);
	}
	b->bus = BUS_IDLE;
	b->chip = NULL;
	b->chip_at = 0U;
}

static void finish(Bcm2835I2c *b)
{
	stop(b);
	b->flags |= S_DONE;
}

/* Nobody is at the address. */
static void not_answered(Bcm2835I2c *b)
{
	b->flags |= S_ERR;
	finish(b);
}

/* Sends and receives what can be now. */
static void transfer(Bcm2835I2c *b)
{
	while ((b->bus == BUS_WRITE) && ((b->count != 0U) || (b->remaining == 0U))) {
		if (b->chip == NULL) {
			(void)fifo_pop(b);
			not_answered(b);
		} else if (b->remaining == 0U) {
			b->bus = BUS_WRITTEN;
		} else {
			b->chip->write_byte(b->chip_instance, fifo_pop(b));
			b->remaining--;
		}
	}
	while ((b->bus == BUS_READ) && ((b->chip == NULL) || (b->count < FIFO_SIZE) || (b->remaining == 0U))) {
		if (b->chip == NULL) {
			not_answered(b);
		} else if (b->remaining == 0U) {
			finish(b);
		} else {
			fifo_push(b, b->chip->read_byte(b->chip_instance));
			b->remaining--;
		}
	}
	if ((b->bus == BUS_WRITTEN) && ((b->c & C_INTD) != 0U)) {
		finish(b);
	}
}

/* The chip at an address, NULL without one that takes single bytes */
static const AthrillDeviceI2cPeripheralOps *find_chip(const Bcm2835I2c *b, uint32 address, void **instance)
{
	const AthrillDeviceI2cPeripheralOps *chip = NULL;

	*instance = NULL;
	if ((b->resources->get_i2c_peripheral(b->resource_context, (uint16)address, &chip, instance) != 0) ||
	    (chip->start == NULL) || (chip->write_byte == NULL) || (chip->read_byte == NULL) || (chip->stop == NULL)) {
		chip = NULL;
	}
	return chip;
}

/* START, or a repeated one when the STOP is still to come */
static void start(Bcm2835I2c *b)
{
	std_bool read = ((b->c & C_READ) != 0U) ? TRUE : FALSE;
	void *instance;
	const AthrillDeviceI2cPeripheralOps *chip = find_chip(b, b->address, &instance);

	if ((b->bus != BUS_IDLE) && (b->chip_at != b->address + 1U)) {
		stop(b);		/* another chip follows */
	}
	if ((chip != NULL) && !chip->start(instance, read)) {
		stop(b);
		chip = NULL;
	}
	b->chip = chip;
	b->chip_instance = instance;
	b->chip_at = (chip != NULL) ? (b->address + 1U) : 0U;
	b->remaining = b->dlen;
	b->bus = read ? BUS_READ : BUS_WRITE;
}

static void write_control(Bcm2835I2c *b, uint32 value)
{
	b->c = value & C_KEPT;
	if ((value & C_CLEAR) != 0U) {
		b->count = 0U;
	}
	if ((value & C_I2CEN) == 0U) {
		stop(b);
		return;
	}
	if ((value & C_ST) != 0U) {
		start(b);
	}
	transfer(b);
}

static uint32 read_register(Bcm2835I2c *b, uint32 offset)
{
	uint32 value;

	switch (offset) {
	case I2C_C:
		return b->c;
	case I2C_S:
		if (b->bus == BUS_WRITTEN) {
			finish(b);
		}
		return status(b);
	case I2C_DLEN:
		return ((b->bus != BUS_IDLE) || ((b->flags & S_DONE) != 0U)) ? b->remaining : b->dlen;
	case I2C_A:
		return b->address;
	case I2C_FIFO:
		value = ((b->c & C_READ) != 0U) ? fifo_pop(b) : 0U;
		transfer(b);
		return value;
	case I2C_DIV:
		return b->div;
	case I2C_DEL:
		return b->del;
	default:
		return b->clkt;
	}
}

static void write_register(Bcm2835I2c *b, uint32 offset, uint32 value)
{
	switch (offset) {
	case I2C_C:
		write_control(b, value);
		break;
	case I2C_S:
		b->flags &= ~(value & (S_DONE | S_ERR | S_CLKT));
		break;
	case I2C_DLEN:
		b->dlen = value & 0xFFFFU;
		break;
	case I2C_A:
		b->address = value & 0x7FU;
		break;
	case I2C_FIFO:
		if (b->bus != BUS_READ) {
			fifo_push(b, (uint8)value);
		}
		transfer(b);
		break;
	case I2C_DIV:
		b->div = value & 0xFFFFU;
		break;
	case I2C_DEL:
		b->del = value;
		break;
	default:
		b->clkt = value & 0xFFFFU;
		break;
	}
}

static std_bool access_is_valid(const Bcm2835I2c *b, uint64 address, uint32 size)
{
	return (address >= b->base) && (address < (b->base + I2C_REGISTERS)) && (size == 4U) && ((address & 3U) == 0U);
}

static sint32 i2c_mmio_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Bcm2835I2c *b = instance;

	if (!access_is_valid(b, address, size)) {
		return -1;
	}
	*value = read_register(b, (uint32)(address - b->base));
	update_irq(b);
	return 0;
}

static sint32 i2c_mmio_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Bcm2835I2c *b = instance;

	if (!access_is_valid(b, address, size)) {
		return -1;
	}
	write_register(b, (uint32)(address - b->base), (uint32)value);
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
	Bcm2835I2c *b;
	uint64 size;

	if ((ops == NULL) || (ops->irq_set == NULL) ||
	    (node->ops->struct_size < sizeof(AthrillDeviceNodeOps)) || (node->ops->get_reg == NULL)) {
		return -1;
	}
	b = calloc(1U, sizeof(*b));
	if (b == NULL) {
		return -1;
	}
	b->target_ops = ops;
	b->target = args->target;
	b->node = node;
	if ((node->ops->get_reg(node->context, 0U, &b->base, &size) != 0) || (size < I2C_REGISTERS)) {
		fprintf(stderr, "%s: reg is missing or too small\n", node->path);
		free(b);
		return -1;
	}
	*instance = b;
	return 0;
}

static sint32 i2c_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Bcm2835I2c *b = instance;

	b->resources = args->resources;
	b->resource_context = args->context;
	return args->resources->get_interrupt(args->context, NULL, 0U, &b->irq);
}

static sint32 i2c_reset(void *instance)
{
	Bcm2835I2c *b = instance;

	stop(b);
	b->c = 0U;
	b->flags = 0U;
	b->dlen = 0U;
	b->address = 0U;
	b->div = DIV_RESET;
	b->del = DEL_RESET;
	b->clkt = CLKT_RESET;
	b->head = 0U;
	b->count = 0U;
	b->remaining = 0U;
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

static void i2c_fields(void *instance, const AthrillStateIo *io)
{
	Bcm2835I2c *b = instance;
	uint32 head = b->head;
	uint32 count;
	uint32 i;

	ATHRILL_STATE_BOOL(io, b, irq_level);
	ATHRILL_STATE_U32(io, b, c, UINT32_MAX);
	ATHRILL_STATE_U32(io, b, flags, UINT32_MAX);
	ATHRILL_STATE_U32(io, b, dlen, UINT32_MAX);
	ATHRILL_STATE_U32(io, b, address, UINT32_MAX);
	ATHRILL_STATE_U32(io, b, div, UINT32_MAX);
	ATHRILL_STATE_U32(io, b, del, UINT32_MAX);
	ATHRILL_STATE_U32(io, b, clkt, UINT32_MAX);
	count = ATHRILL_STATE_U32(io, b, count, FIFO_SIZE);
	if (io->mode == ATHRILL_STATE_LOAD) {
		head = 0U;
		b->head = 0U;
	}
	for (i = 0U; i < count; i++) {
		ATHRILL_STATE_U8(io, b, fifo[(head + i) % FIFO_SIZE], UINT8_MAX);
	}
	ATHRILL_STATE_U32(io, b, bus, UINT32_MAX);
	ATHRILL_STATE_U32(io, b, remaining, UINT32_MAX);
	ATHRILL_STATE_U32(io, b, chip_at, UINT32_MAX);
}

static void i2c_loaded(void *instance)
{
	Bcm2835I2c *b = instance;

	if (b->chip_at != 0U) {
		b->chip = find_chip(b, b->chip_at - 1U, &b->chip_instance);
	}
}

static const AthrillDeviceStateOps i2c_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2835-i2c", 1, NULL, i2c_fields, i2c_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_bcm2835_i2c_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2835-i2c", "1", NULL,
	i2c_create, free, &i2c_mmio, NULL, NULL, NULL,
	i2c_connect, i2c_reset, i2c_tick, NULL, NULL, &i2c_state
};
