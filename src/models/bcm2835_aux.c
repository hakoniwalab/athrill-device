/* BCM2835 ARM Peripherals, chapter 2. The mini UART is the only AUX client.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_clock_rate.h"

#include <stdlib.h>

#define SIZE 0x80U
#define DEPTH 8U
#define RX 1U
#define TX 2U
#define DLAB 0x80U

typedef struct {
	uint8 bytes[DEPTH];
	uint32 head, count;
} Fifo;

typedef struct {
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base;
	uint32 frequency;
	AthrillDeviceIrqLine irq;
	std_bool asserted;
	uint32 enables, ier, lcr, mcr, cntl, baud;
	uint8 scratch;
	std_bool overrun;
	Fifo rx, tx;
	uint64 since, next_rx, next_tx;
	std_bool (*console_read)(void *target, uint32 channel, uint64 since, uint8 *data);
} Aux;

static void push(Fifo *fifo, uint8 data)
{
	fifo->bytes[(fifo->head + fifo->count) % DEPTH] = data;
	fifo->count++;
}

static uint8 pop(Fifo *fifo)
{
	uint8 data = fifo->bytes[fifo->head];

	fifo->head = (fifo->head + 1U) % DEPTH;
	fifo->count--;
	return data;
}

static uint64 character(const Aux *u)
{
	AthrillClockRate rate = {u->ops->time_frequency_hz(u->target)};
	uint32 bits = (u->lcr & 1U) ? 10U : 9U;

	return athrill_clocks_of_counts_up(rate, bits * 8U * (u->baud + 1U), u->frequency);
}

static uint32 interrupt(const Aux *u)
{
	if ((u->enables & 1U) && (u->ier & RX) && u->rx.count) {
		return 4U;
	}
	if ((u->enables & 1U) && (u->ier & TX) && !u->tx.count) {
		return 2U;
	}
	return 1U;
}

static void update(Aux *u)
{
	std_bool level = interrupt(u) != 1U;

	if (level != u->asserted) {
		u->asserted = level;
		(void)u->ops->irq_set(u->target, u->irq, level);
	}
	u->resources->request_tick(u->context);
	u->ops->end_batch(u->target);
}

static sint32 receive(void *instance, uint8 data)
{
	Aux *u = instance;

	if (!(u->enables & 1U) || !(u->cntl & RX)) {
		return -1;
	}
	if (u->rx.count == DEPTH) {
		u->overrun = TRUE;
		return -1;
	}
	push(&u->rx, data);
	update(u);
	return 0;
}

static uint32 status(const Aux *u)
{
	return (u->rx.count ? 1U : 0U) | (u->overrun ? 2U : 0U) |
		(u->tx.count < DEPTH ? 0x20U : 0U) | (!u->tx.count ? 0x40U : 0U);
}

static uint32 read_register(Aux *u, uint32 offset)
{
	if (offset == 0U) {
		return interrupt(u) != 1U;
	}
	if (offset == 4U) {
		return u->enables;
	}
	if (!(u->enables & 1U)) {
		return 0U;
	}
	switch (offset) {
	case 0x40:
		if (u->lcr & DLAB) {
			return u->baud & 0xffU;
		}
		return u->rx.count ? pop(&u->rx) : 0U;
	case 0x44:
		return (u->lcr & DLAB) ? u->baud >> 8U : u->ier;
	case 0x48:
		return 0xc0U | interrupt(u);
	case 0x4c:
		return u->lcr;
	case 0x50:
		return u->mcr;
	case 0x54: {
		uint32 value = status(u);

		u->overrun = FALSE;
		return value;
	}
	case 0x5c:
		return u->scratch;
	case 0x60:
		return u->cntl;
	case 0x64:
		return (u->rx.count ? 1U : 0U) | (u->tx.count < DEPTH ? 2U : 0x20U) | 4U |
			(u->overrun ? 0x10U : 0U) | (!u->tx.count ? 0x308U : 0U) |
			(u->rx.count << 16U) | (u->tx.count << 24U);
	case 0x68:
		return u->baud;
	default:
		return 0U;
	}
}

static void write_register(Aux *u, uint32 offset, uint32 value)
{
	uint64 now = u->ops->time_now(u->target);

	if (offset == 4U) {
		u->enables = value & 7U;
		return;
	}
	if (!(u->enables & 1U)) {
		return;
	}
	switch (offset) {
	case 0x40:
		if (u->lcr & DLAB) {
			u->baud = (u->baud & 0xff00U) | (value & 0xffU);
		}
		else if (u->tx.count < DEPTH) {
			if (!u->tx.count) {
				u->next_tx = now + character(u);
			}
			push(&u->tx, (uint8)value);
		}
		break;
	case 0x44:
		if (u->lcr & DLAB) {
			u->baud = (u->baud & 0xffU) | ((value & 0xffU) << 8U);
		}
		else {
			u->ier = value & 3U;
		}
		break;
	case 0x48:
		if (value & 2U) {
			u->rx.count = 0U;
		}
		if (value & 4U) {
			u->tx.count = 0U;
		}
		break;
	case 0x4c:
		u->lcr = value & 0xc3U;
		break;
	case 0x50:
		u->mcr = value & 2U;
		break;
	case 0x5c:
		u->scratch = (uint8)value;
		break;
	case 0x60:
		u->cntl = value & 0xffU;
		break;
	case 0x68:
		u->baud = value & 0xffffU;
		break;
	}
}

static std_bool valid(const Aux *u, uint64 address, uint32 size)
{
	return address - u->base < SIZE && !(address & 3U) && (size == 4U || size == 1U);
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Aux *u = instance;
	uint32 offset = (uint32)(address - u->base);

	if (!value || !valid(u, address, size)) {
		return -1;
	}
	*value = read_register(u, offset);
	if (size == 1U) {
		*value &= 0xffU;
	}
	if (offset == 0x40U) {
		update(u);
	}
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Aux *u = instance;

	if (!valid(u, address, size)) {
		return -1;
	}
	write_register(u, (uint32)(address - u->base), (uint32)(size == 1U ? value & 0xffU : value));
	update(u);
	return 0;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Aux *u = instance;
	uint64 next = ATHRILL_DEVICE_NO_EVENT;
	uint8 data;

	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	if (!(u->enables & 1U)) {
		return 0;
	}
	if ((u->cntl & TX) && u->tx.count) {
		if (now >= u->next_tx) {
			(void)u->ops->console_write(u->target, 0U, pop(&u->tx));
			u->next_tx = now + character(u);
			update(u);
		}
		if (u->tx.count) {
			next = u->next_tx;
		}
	}
	if ((u->cntl & RX) && u->rx.count < DEPTH && u->console_read) {
		if (now >= u->next_rx && u->console_read(u->target, 0U, u->since, &data)) {
			(void)receive(u, data);
			u->next_rx = now + character(u);
		}
		if (now < u->next_rx && u->next_rx < next) {
			next = u->next_rx;
		}
	}
	if (next != ATHRILL_DEVICE_NO_EVENT) {
		result->next_event_interval = next - now;
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	Aux *u = calloc(1U, sizeof(*u));
	uint64 size;

	if (!u) {
		return -1;
	}
	u->ops = args->target_ops;
	u->target = args->target;
	if (u->ops->abi_minor >= 25U && u->ops->struct_size >= offsetof(AthrillDeviceTargetOps, console_read) +
	    sizeof(u->console_read)) {
		u->console_read = u->ops->console_read;
	}
	if (node->ops->get_reg(node->context, 0U, &u->base, &size) != 0 || size < SIZE ||
	    node->ops->get_u32(node->context, "clock-frequency", 0U, &u->frequency) != 0 || !u->frequency) {
		free(u);
		return -1;
	}
	*instance = u;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Aux *u = instance;

	u->resources = args->resources;
	u->context = args->context;
	if (u->resources->get_interrupt(u->context, NULL, 0U, &u->irq) != 0) {
		return -1;
	}
	return u->resources->console_listen(u->context, 0U, receive, u);
}

static sint32 reset(void *instance)
{
	Aux *u = instance;

	u->enables = 0U;
	u->ier = 0U;
	u->lcr = 0U;
	u->mcr = 0U;
	u->cntl = 3U;
	u->baud = 0U;
	u->scratch = 0U;
	u->rx.count = 0U;
	u->tx.count = 0U;
	u->overrun = FALSE;
	u->since = u->ops->time_now(u->target);
	u->next_rx = u->since;
	update(u);
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceMmioOps),
	read_mmio, write_mmio
};

static void fifo_fields(Fifo *fifo, const AthrillStateIo *io)
{
	uint32 count = ATHRILL_STATE_U32(io, fifo, count, DEPTH);

	if (io->mode == ATHRILL_STATE_LOAD) {
		fifo->head = 0U;
	}
	for (uint32 i = 0U; i < count; i++) {
		ATHRILL_STATE_U8(io, fifo, bytes[(fifo->head + i) % DEPTH], UINT8_MAX);
	}
}

static void aux_fields(void *instance, const AthrillStateIo *io)
{
	Aux *u = instance;

	ATHRILL_STATE_BOOL(io, u, asserted);
	ATHRILL_STATE_U32(io, u, enables, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, ier, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, lcr, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, mcr, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, cntl, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, baud, UINT32_MAX);
	ATHRILL_STATE_U8(io, u, scratch, UINT8_MAX);
	ATHRILL_STATE_BOOL(io, u, overrun);
	fifo_fields(&u->rx, io);
	fifo_fields(&u->tx, io);
	ATHRILL_STATE_U64(io, u, since);
	ATHRILL_STATE_U64(io, u, next_rx);
	ATHRILL_STATE_U64(io, u, next_tx);
}

static const AthrillDeviceStateOps aux_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2835-aux", 2, NULL, aux_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_bcm2835_aux_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2835-aux", "1", NULL,
	create, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &aux_state
};
