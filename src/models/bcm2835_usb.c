/*
 * The Raspberry Pi's DWC2 host (brcm,bcm2835-usb), using the OTG_HS
 * registers in ST RM0410, sections 41.15 and 41.16.
 *
 *   reg, interrupts
 *   athrill,usb-input     a full-speed device on the root port
 *
 * Buffer DMA runs when the channel is enabled. The port has no hub, so
 * split settings are kept and the packets go directly to the device.
 * Only the frame clock takes time. Slave mode and isochronous transfers
 * halt the channel and are reported once.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_clock_rate.h"
#include "tick_request.h"
#include "usb_device.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define GOTGCTL 0x000U
#define GAHBCFG 0x008U
#define GUSBCFG 0x00CU
#define GRSTCTL 0x010U
#define GINTSTS 0x014U
#define GINTMSK 0x018U
#define GRXFSIZ 0x024U
#define GNPTXFSIZ 0x028U
#define GNPTXSTS 0x02CU
#define GSNPSID 0x040U
#define GHWCFG1 0x044U
#define GHWCFG2 0x048U
#define GHWCFG3 0x04CU
#define GHWCFG4 0x050U
#define HPTXFSIZ 0x100U
#define HCFG 0x400U
#define HFIR 0x404U
#define HFNUM 0x408U
#define HPTXSTS 0x410U
#define HAINT 0x414U
#define HAINTMSK 0x418U
#define HPRT 0x440U
#define PCGCCTL 0xE00U

#define CHANNELS 8U
#define CHANNEL_BASE 0x500U
#define CHANNEL_SIZE 0x20U
#define HCCHAR 0x00U
#define HCSPLT 0x04U
#define HCINT 0x08U
#define HCINTMSK 0x0CU
#define HCTSIZ 0x10U
#define HCDMA 0x14U

#define GLOBAL_IRQ (1U << 0)
#define DMA_ENABLE (1U << 5)
#define CORE_RESET (1U << 0)
#define FRAME_RESET (1U << 2)
#define TX_FIFO_NUMBER (31U << 6)
#define AHB_IDLE (1U << 31)
#define HOST_MODE (1U << 0)
#define SOF (1U << 3)
#define NPTX_EMPTY (1U << 5)
#define PORT_IRQ (1U << 24)
#define CHANNEL_IRQ (1U << 25)
#define PTX_EMPTY (1U << 26)

#define CONNECTED (1U << 0)
#define CONNECT_CHANGE (1U << 1)
#define ENABLED (1U << 2)
#define ENABLE_CHANGE (1U << 3)
#define OVERCURRENT_CHANGE (1U << 5)
#define RESUME (1U << 6)
#define SUSPEND (1U << 7)
#define PORT_RESET (1U << 8)
#define POWER (1U << 12)
#define FULL_SPEED (1U << 17)
#define PORT_CHANGES (CONNECT_CHANGE | ENABLE_CHANGE | OVERCURRENT_CHANGE)

#define CHENA (1U << 31)
#define CHDIS (1U << 30)
#define ADDRESS(c) (((c)->character >> 22) & 127U)
#define TYPE(c) (((c)->character >> 18) & 3U)
#define ISOCHRONOUS 1U
#define IN (1U << 15)
#define ENDPOINT(c) (((c)->character >> 11) & 15U)
#define MAX_PACKET 0x7FFU
#define XFRC (1U << 0)
#define CHH (1U << 1)
#define AHBERR (1U << 2)
#define STALL (1U << 3)
#define NAK (1U << 4)
#define ACK (1U << 5)
#define TXERR (1U << 7)
#define TRANSFER_SIZE 0x7FFFFU
#define ONE_PACKET (1U << 19)
#define PACKET_COUNT (0x3FFU << 19)
#define PID (3U << 29)
#define DATA1 (2U << 29)
#define SETUP (3U << 29)
#define MEMORY_MASK 0x3FFFFFFFU

typedef struct {
	uint32 character;
	uint32 split;
	uint32 interrupt;
	uint32 mask;
	uint32 transfer;
	uint32 dma;
} Channel;

typedef struct {
	uint32 ahb;
	uint32 usb;
	uint32 tx_fifo;
	uint32 interrupt;
	uint32 mask;
	uint32 rx_size;
	uint32 nonperiodic;
	uint32 periodic;
	uint32 config;
	uint32 interval;
	uint32 channel_mask;
	uint32 port;
	uint32 power;
	Channel channels[CHANNELS];
	uint64 start;
	uint64 frame;
	uint32 first_frame;
} Core;

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base;
	AthrillDeviceIrqLine irq;
	std_bool irq_level;
	AthrillClockRate rate;
	UsbDevice *device;
	Core core;
	std_bool told_slave;
	std_bool told_iso;
} Bcm2835Usb;

static uint32 channel_interrupts(const Core *core)
{
	uint32 bits = 0U;
	uint32 i;

	for (i = 0U; i < CHANNELS; i++) {
		const Channel *c = &core->channels[i];

		if ((c->interrupt & c->mask) != 0U) {
			bits |= 1U << i;
		}
	}
	return bits;
}

static uint32 interrupt_status(const Core *core)
{
	uint32 status = HOST_MODE | NPTX_EMPTY | PTX_EMPTY | core->interrupt;

	if ((core->port & PORT_CHANGES) != 0U) {
		status |= PORT_IRQ;
	}
	if ((channel_interrupts(core) & core->channel_mask) != 0U) {
		status |= CHANNEL_IRQ;
	}
	return status;
}

static void update_irq(Bcm2835Usb *u)
{
	const Core *core = &u->core;
	std_bool level = ((core->ahb & GLOBAL_IRQ) != 0U) && ((interrupt_status(core) & core->mask) != 0U);

	if (level != u->irq_level) {
		u->irq_level = level;
		(void)u->target_ops->irq_set(u->target, u->irq, level);
	}
}

static std_bool running(const Core *core)
{
	return (core->port & (ENABLED | SUSPEND | PORT_RESET)) == ENABLED;
}

static uint32 phy_hz(const Core *core)
{
	return ((core->config & 3U) == 1U) ? 48000000U : 60000000U;
}

static void start_frames(Core *core, uint64 now, uint32 number)
{
	core->start = now;
	core->frame = 0U;
	core->first_frame = number;
}

/* A masked SOF can be reconstructed at the next register access. */
static void advance(Bcm2835Usb *u, uint64 now)
{
	Core *core = &u->core;
	uint64 frame;

	if (running(core)) {
		frame = athrill_clock_to_units(u->rate, now - core->start, phy_hz(core)) / core->interval;
		if (frame != core->frame) {
			core->frame = frame;
			core->interrupt |= SOF;
		}
	}
}

static uint32 read_frame(const Bcm2835Usb *u, uint64 now)
{
	const Core *core = &u->core;
	uint64 clocks;

	if (!running(core)) {
		return 0x3FFFU;
	}
	clocks = athrill_clock_to_units(u->rate, now - core->start, phy_hz(core));
	return ((core->interval - (uint32)(clocks % core->interval)) << 16) |
		((core->first_frame + core->frame) & 0x3FFFU);
}

static void reset_core(Bcm2835Usb *u)
{
	Core *core = &u->core;

	memset(core, 0, sizeof(*core));
	core->rx_size = 1024U;
	core->nonperiodic = (1024U << 16) | 1024U;
	core->periodic = (2048U << 16) | 2048U;
	core->interval = 60000U;
	if (u->device != NULL) {
		core->port = CONNECTED | CONNECT_CHANGE | FULL_SPEED;
	}
}

static void write_port(Bcm2835Usb *u, uint32 value, uint64 now)
{
	Core *core = &u->core;
	uint32 old = core->port;
	uint32 port = old & ~(value & PORT_CHANGES);

	port &= ~(POWER | PORT_RESET | SUSPEND);
	port |= value & (POWER | PORT_RESET | SUSPEND);
	if (((value & (ENABLED | PORT_RESET)) != 0U) || ((value & POWER) == 0U)) {
		port &= ~ENABLED;
	}
	if ((value & RESUME) != 0U) {
		port &= ~SUSPEND;
	}
	if (((old & PORT_RESET) != 0U) && ((port & PORT_RESET) == 0U) &&
	    ((port & (POWER | CONNECTED)) == (POWER | CONNECTED))) {
		u->device->reset(u->device);
		port |= ENABLED;
	}
	if (((port ^ old) & ENABLED) != 0U) {
		port |= ENABLE_CHANGE;
	}
	core->port = port;
	if (running(core) && ((old & (ENABLED | SUSPEND)) != ENABLED)) {
		start_frames(core, now, 0U);
	}
}

static void halt(Channel *c, uint32 reason)
{
	c->character &= ~(CHENA | CHDIS);
	c->interrupt |= CHH | reason;
}

static sint32 packet(Bcm2835Usb *u, Channel *c, uint32 size, uint64 ms)
{
	UsbDevice *device = u->device;
	uint32 address = c->dma & MEMORY_MASK;
	uint8 data[MAX_PACKET];
	sint32 count;

	if ((c->character & IN) != 0U) {
		count = device->in(device, ENDPOINT(c), data, size, ms);
		if ((count > 0) && (u->target_ops->memory_write(u->target, address, data, (uint32)count) != 0)) {
			halt(c, AHBERR);
			return -1;
		}
	} else {
		if ((size != 0U) && (u->target_ops->memory_read(u->target, address, data, size) != 0)) {
			halt(c, AHBERR);
			return -1;
		}
		if ((c->transfer & PID) == SETUP) {
			count = ((TYPE(c) == 0U) && (ENDPOINT(c) == 0U) && (size == 8U)) ?
				device->setup(device, data) : USB_STALL;
		} else {
			count = device->out(device, ENDPOINT(c), data, size, ms);
		}
		if (count >= 0) {
			c->interrupt |= ACK;
		}
	}
	if (count < 0) {
		halt(c, (count == USB_NAK) ? NAK : STALL);
		return -1;
	}
	c->dma += (uint32)count;
	c->transfer -= ONE_PACKET + (uint32)count;
	if ((c->transfer & PID) == SETUP) {
		c->transfer = (c->transfer & ~PID) | DATA1;
	} else {
		c->transfer ^= DATA1;
	}
	return count;
}

static void transfer(Bcm2835Usb *u, Channel *c, uint64 now)
{
	uint32 maximum = c->character & MAX_PACKET;
	uint64 ms = athrill_clock_to_msec(u->rate, now);

	if ((u->core.ahb & DMA_ENABLE) == 0U) {
		if (!u->told_slave) {
			fprintf(stderr, "WARNING: %s: USB slave (FIFO) mode is missing\n", u->node->path);
			u->told_slave = TRUE;
		}
		halt(c, TXERR);
		return;
	}
	if (TYPE(c) == ISOCHRONOUS) {
		if (!u->told_iso) {
			fprintf(stderr, "WARNING: %s: USB isochronous transfers are missing\n", u->node->path);
			u->told_iso = TRUE;
		}
		halt(c, TXERR);
		return;
	}
	if (!running(&u->core) || (u->device == NULL) || (ADDRESS(c) != u->device->address(u->device)) ||
	    (maximum == 0U) || ((c->transfer & PACKET_COUNT) == 0U)) {
		halt(c, TXERR);
		return;
	}
	while ((c->transfer & PACKET_COUNT) != 0U) {
		uint32 size = c->transfer & TRANSFER_SIZE;
		sint32 count;

		if (size > maximum) {
			size = maximum;
		}
		count = packet(u, c, size, ms);
		if (count < 0) {
			return;
		}
		if (((uint32)count < maximum) || ((c->transfer & TRANSFER_SIZE) == 0U)) {
			break;
		}
	}
	halt(c, XFRC);
}

static uint32 read_channel(const Channel *c, uint32 offset)
{
	switch (offset) {
	case HCCHAR: return c->character;
	case HCSPLT: return c->split;
	case HCINT: return c->interrupt;
	case HCINTMSK: return c->mask;
	case HCTSIZ: return c->transfer;
	case HCDMA: return c->dma;
	default: return 0U;
	}
}

static void write_channel(Bcm2835Usb *u, Channel *c, uint32 offset, uint32 value, uint64 now)
{
	switch (offset) {
	case HCCHAR:
		c->character = value & ~(1U << 16);
		if ((value & CHDIS) != 0U) {
			halt(c, 0U);
		} else if ((value & CHENA) != 0U) {
			transfer(u, c, now);
		}
		break;
	case HCSPLT:
		c->split = value & 0x8001FFFFU;
		break;
	case HCINT:
		c->interrupt &= ~value;
		break;
	case HCINTMSK:
		c->mask = value & 0x7FFU;
		break;
	case HCTSIZ:
		c->transfer = value;
		break;
	case HCDMA:
		c->dma = value;
		break;
	}
}

static uint32 read_register(const Bcm2835Usb *u, uint32 offset, uint64 now)
{
	const Core *core = &u->core;

	switch (offset) {
	case GOTGCTL: return 1U << 18;		/* A-session valid */
	case GAHBCFG: return core->ahb;
	case GUSBCFG: return core->usb;
	case GRSTCTL: return AHB_IDLE | core->tx_fifo;
	case GINTSTS: return interrupt_status(core);
	case GINTMSK: return core->mask;
	case GRXFSIZ: return core->rx_size;
	case GNPTXFSIZ: return core->nonperiodic;
	case GNPTXSTS: return (8U << 16) | (core->nonperiodic >> 16);
	case GSNPSID: return 0x4F54280AU;
	case GHWCFG1: return 0U;
	case GHWCFG2: return 0x228DDD50U;	/* OTG, internal DMA, UTMI+, 8 host channels */
	case GHWCFG3: return 0x100000E8U;	/* 4096 words */
	case GHWCFG4: return 0x1FF00020U;
	case HPTXFSIZ: return core->periodic;
	case HCFG: return core->config;
	case HFIR: return core->interval;
	case HFNUM: return read_frame(u, now);
	case HPTXSTS: return (8U << 16) | (core->periodic >> 16);
	case HAINT: return channel_interrupts(core);
	case HAINTMSK: return core->channel_mask;
	case HPRT: return core->port;
	case PCGCCTL: return core->power;
	default: return 0U;
	}
}

static void write_register(Bcm2835Usb *u, uint32 offset, uint32 value, uint64 now)
{
	Core *core = &u->core;

	switch (offset) {
	case GAHBCFG: core->ahb = value & 0x1FFU; break;
	case GUSBCFG: core->usb = value; break;
	case GRSTCTL:
		if ((value & CORE_RESET) != 0U) {
			reset_core(u);
		} else {
			core->tx_fifo = value & TX_FIFO_NUMBER;
			if ((value & FRAME_RESET) != 0U) {
				start_frames(core, now, 0U);
			}
		}
		break;
	case GINTSTS: core->interrupt &= ~value; break;
	case GINTMSK: core->mask = value & ~HOST_MODE; break;
	case GRXFSIZ: core->rx_size = value & 0xFFFFU; break;
	case GNPTXFSIZ: core->nonperiodic = value; break;
	case HPTXFSIZ: core->periodic = value; break;
	case HCFG:
		if ((value & 7U) != core->config) {
			start_frames(core, now, (uint32)(core->first_frame + core->frame));
			core->config = value & 7U;
		}
		break;
	case HFIR:
		if (((value & 0xFFFFU) != 0U) && ((value & 0xFFFFU) != core->interval)) {
			start_frames(core, now, (uint32)(core->first_frame + core->frame));
			core->interval = value & 0xFFFFU;
		}
		break;
	case HAINTMSK: core->channel_mask = value & 0xFFU; break;
	case HPRT: write_port(u, value, now); break;
	case PCGCCTL: core->power = value & 3U; break;
	}
}

static std_bool access_is_valid(const Bcm2835Usb *u, uint64 address, uint32 size)
{
	return (address >= u->base) && (address - u->base < 0x10000U) && (size == 4U) && ((address & 3U) == 0U);
}

static sint32 usb_mmio_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Bcm2835Usb *u = instance;
	uint32 offset = (uint32)(address - u->base);
	uint32 channel = (offset - CHANNEL_BASE) / CHANNEL_SIZE;
	uint64 now;

	if (!access_is_valid(u, address, size)) {
		return -1;
	}
	now = u->target_ops->time_now(u->target);
	advance(u, now);
	if (channel < CHANNELS) {
		*value = read_channel(&u->core.channels[channel], offset % CHANNEL_SIZE);
	} else {
		*value = read_register(u, offset, now);
	}
	update_irq(u);
	return 0;
}

static sint32 usb_mmio_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Bcm2835Usb *u = instance;
	uint32 offset = (uint32)(address - u->base);
	uint32 channel = (offset - CHANNEL_BASE) / CHANNEL_SIZE;
	uint64 now;

	if (!access_is_valid(u, address, size)) {
		return -1;
	}
	now = u->target_ops->time_now(u->target);
	advance(u, now);
	if (channel < CHANNELS) {
		write_channel(u, &u->core.channels[channel], offset % CHANNEL_SIZE, (uint32)value, now);
	} else {
		write_register(u, offset, (uint32)value, now);
	}
	update_irq(u);
	athrill_model_request_tick(u->resources, u->context);
	return 0;
}

static const AthrillDeviceMmioOps usb_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), usb_mmio_read, usb_mmio_write
};

static sint32 usb_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	const void *property;
	uint32 length;
	uint64 size;
	Bcm2835Usb *u;

	if ((ops == NULL) || (ops->irq_set == NULL) || (ops->time_now == NULL) ||
	    (ops->time_frequency_hz == NULL) || (ops->memory_read == NULL) || (ops->memory_write == NULL) ||
	    (node->ops->struct_size < sizeof(AthrillDeviceNodeOps)) || (node->ops->get_reg == NULL) ||
	    (node->ops->get_property == NULL)) {
		return -1;
	}
	u = calloc(1U, sizeof(*u));
	if (u == NULL) {
		return -1;
	}
	u->node = node;
	u->target_ops = ops;
	u->target = args->target;
	u->rate.hz = ops->time_frequency_hz(u->target);
	if ((u->rate.hz == 0U) || (node->ops->get_reg(node->context, 0U, &u->base, &size) != 0) ||
	    (size < 0x10000U)) {
		free(u);
		return -1;
	}
	if (node->ops->get_property(node->context, "athrill,usb-input", &property, &length) == 0) {
		u->device = usb_input_create();
		if (u->device == NULL) {
			free(u);
			return -1;
		}
	}
	*instance = u;
	return 0;
}

static void usb_destroy(void *instance)
{
	Bcm2835Usb *u = instance;

	usb_input_destroy(u->device);
	free(u);
}

static sint32 usb_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Bcm2835Usb *u = instance;
	const AthrillDeviceResourceOps *resources = args->resources;

	u->resources = resources;
	u->context = args->context;
	if (resources->get_interrupt(args->context, NULL, 0U, &u->irq) != 0) {
		return -1;
	}
	if (u->device == NULL) {
		return 0;
	}
	if ((resources->struct_size < offsetof(AthrillDeviceResourceOps, input_provide) + sizeof(resources->input_provide)) ||
	    (resources->input_provide == NULL)) {
		return -1;
	}
	return resources->input_provide(args->context, &usb_input_ops, u->device);
}

static sint32 usb_reset(void *instance)
{
	Bcm2835Usb *u = instance;

	reset_core(u);
	if (u->device != NULL) {
		u->device->reset(u->device);
	}
	update_irq(u);
	return 0;
}

static sint32 usb_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Bcm2835Usb *u = instance;
	Core *core = &u->core;

	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	if (running(core) && ((core->mask & SOF) != 0U) && ((core->ahb & GLOBAL_IRQ) != 0U)) {
		uint64 next;

		advance(u, now);
		update_irq(u);
		next = athrill_clock_at_units_up(u->rate, (core->frame + 1U) * core->interval, phy_hz(core));
		result->next_event_interval = next - (now - core->start);
	}
	return 0;
}

static void usb_fields(void *instance, const AthrillStateIo *io)
{
	Bcm2835Usb *u = instance;
	uint32 i;

	ATHRILL_STATE_BOOL(io, u, irq_level);
	ATHRILL_STATE_U32(io, u, core.ahb, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, core.usb, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, core.tx_fifo, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, core.interrupt, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, core.mask, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, core.rx_size, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, core.nonperiodic, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, core.periodic, UINT32_MAX);
	ATHRILL_STATE_U32(io, u, core.config, UINT32_MAX);
	if (ATHRILL_STATE_U32(io, u, core.interval, UINT32_MAX) == 0U) {
		io->refuse(io->context, "a USB frame without a length");
	}
	ATHRILL_STATE_U32(io, u, core.channel_mask, UINT32_MAX);
	if (((ATHRILL_STATE_U32(io, u, core.port, UINT32_MAX) & CONNECTED) != 0U) && (u->device == NULL)) {
		io->refuse(io->context, "a USB device that is not on this board");
	}
	ATHRILL_STATE_U32(io, u, core.power, UINT32_MAX);
	for (i = 0U; i < CHANNELS; i++) {
		ATHRILL_STATE_U32(io, u, core.channels[i].character, UINT32_MAX);
		ATHRILL_STATE_U32(io, u, core.channels[i].split, UINT32_MAX);
		ATHRILL_STATE_U32(io, u, core.channels[i].interrupt, UINT32_MAX);
		ATHRILL_STATE_U32(io, u, core.channels[i].mask, UINT32_MAX);
		ATHRILL_STATE_U32(io, u, core.channels[i].transfer, UINT32_MAX);
		ATHRILL_STATE_U32(io, u, core.channels[i].dma, UINT32_MAX);
	}
	ATHRILL_STATE_U64(io, u, core.start);
	ATHRILL_STATE_U64(io, u, core.frame);
	ATHRILL_STATE_U32(io, u, core.first_frame, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, u, told_slave);
	ATHRILL_STATE_BOOL(io, u, told_iso);
	if (u->device != NULL) {
		usb_input_state(u->device, io);
	}
}

static const AthrillDeviceStateOps usb_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2835-usb", 1, NULL, usb_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_bcm2835_usb_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2835-usb", "1", NULL,
	usb_create, usb_destroy, &usb_mmio, NULL, NULL, NULL,
	usb_connect, usb_reset, usb_tick, NULL, NULL, &usb_state
};
