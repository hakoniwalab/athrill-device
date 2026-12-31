/* USB host controller. See docs/design/state/xhci.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "xhci.h"
#include "tick_request.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	RUN = 1, RESET = 2, INTERRUPTS = 4,
	HOST_ERROR = 4, EVENT_IRQ = 8, PORT_CHANGE = 16, RESTORE_ERROR = 0x400, CONTROLLER_ERROR = 0x1000,
	CHANGES = 0xfe0000, PORT_BASE = 0x420, DOORBELL = 0x600,
	MICROFRAMES = 8000, SEGMENTS = 16, CONTEXT_SIZE = 64, MAX_PACKET = 1024, MAX_LINKS = 256, MAX_STEPS = 1024
};
enum { FREE, ENABLED, DEFAULT, ADDRESSED, CONFIGURED };
enum { NONE, RUNNING, HALTED, STOPPED, ERROR };
enum { NO_DIRECTION, OUT_DATA, IN_DATA };
enum { CONTROL = 4, INTERRUPT_OUT = 3, INTERRUPT_IN = 7 };
enum {
	NORMAL = 1, SETUP, DATA, STATUS, LINK = 6, EVENT_DATA, NOOP,
	ENABLE_SLOT = 9, DISABLE_SLOT, ADDRESS_DEVICE, CONFIGURE_ENDPOINT, EVALUATE_CONTEXT,
	RESET_ENDPOINT, STOP_ENDPOINT, SET_DEQUEUE, RESET_DEVICE, NOOP_COMMAND = 23,
	TRANSFER_EVENT = 32, COMMAND_EVENT, PORT_EVENT
};
enum {
	SUCCESS = 1, BUFFER_ERROR, TRANSACTION_ERROR = 4, TRB_ERROR, STALL,
	NO_SLOTS = 9, SLOT_DISABLED = 11, SHORT_PACKET = 13, PARAMETER_ERROR = 17,
	CONTEXT_ERROR = 19, RING_STOPPED = 24, TRANSFER_STOPPED = 26, STOPPED_EMPTY, STOPPED_SHORT
};
enum {
	CYCLE = 1, TOGGLE = 2, ISP = 4, CHAIN = 16, IOC = 32, IMMEDIATE = 64, BLOCK_IRQ = 512, IN = 0x10000,
	LENGTH = 0x1ffff, RESIDUE = 0xffffff
};
enum { ISO_NOTE, STREAM_NOTE, MEMORY_NOTE, ROUTE_NOTE, COMMAND_NOTE, RING_NOTE };

typedef struct {
	uint64 parameter;
	uint32 status, flags;
} Trb;

typedef struct {
	uint16 seg, at;
	std_bool cycle;
	uint64 address;
	uint16 size;
} Position;

static uint64 mf(const Xhci *h, uint64 now)
{
	return athrill_clock_to_units(h->rate, now, MICROFRAMES);
}

static uint64 index_at(const Xhci *h, uint64 now)
{
	const XhciState *x = &h->x;

	return x->cmd & RUN ? x->mf0 + mf(h, now) - mf(h, x->start) : x->mf0;
}

static void stop_controller(Xhci *h, uint64 now)
{
	h->x.mf0 = index_at(h, now);
	h->x.cmd &= ~RUN;
	h->x.cr_runs = FALSE;
}

static void update_irq(Xhci *h)
{
	std_bool level = h->x.ip && h->x.ie && (h->x.cmd & INTERRUPTS);

	if (level != h->line) {
		h->line = level;
		(void)h->ops->irq_set(h->target, h->irq, level);
	}
}

static void note(Xhci *h, uint32 bit, const char *message)
{
	if (!(h->told & (1U << bit))) {
		h->told |= 1U << bit;
		fprintf(stderr, "WARNING: %s: %s\n", h->node->path, message);
	}
}

static void fault(Xhci *h, uint64 now, uint32 reason)
{
	h->x.sts |= reason;
	stop_controller(h, now);
	if (reason == HOST_ERROR) {
		note(h, MEMORY_NOTE, "no memory for an xHCI ring, context or table");
	} else {
		note(h, RING_NOTE, "xHCI ring without an end");
	}
}

static std_bool fetch(Xhci *h, uint64 now, uint64 address, void *data, uint32 size)
{
	if (address > UINT64_MAX - (size - 1U) || h->ops->memory_read(h->target, address, data, size)) {
		fault(h, now, HOST_ERROR);
		return FALSE;
	}
	return TRUE;
}

static std_bool store_data(Xhci *h, uint64 now, uint64 address, const void *data, uint32 size)
{
	if (address > UINT64_MAX - (size - 1U) || h->ops->memory_write(h->target, address, data, size)) {
		fault(h, now, HOST_ERROR);
		return FALSE;
	}
	return TRUE;
}

static uint32 type_of(const Trb *trb)
{
	return (trb->flags >> 10) & 63U;
}

static void follow_link(uint64 *address, std_bool *cycle, const Trb *trb)
{
	*address = trb->parameter & ~15ULL;
	if (trb->flags & TOGGLE) {
		*cycle = !*cycle;
	}
}

static std_bool segment(Xhci *h, uint64 now, Position *pos)
{
	Trb entry;

	if (!fetch(h, now, h->x.erst + 16U * pos->seg, &entry, sizeof(entry))) {
		return FALSE;
	}
	pos->size = (uint16)entry.status;
	pos->address = (entry.parameter & ~63ULL) + 16U * pos->at;
	if (pos->size < 16 || pos->at >= pos->size) {
		fault(h, now, HOST_ERROR);
		return FALSE;
	}
	return TRUE;
}

static std_bool advance_event(Xhci *h, uint64 now, Position *pos)
{
	if (++pos->at < pos->size) {
		pos->address += 16;
		return TRUE;
	}
	pos->at = 0;
	if (++pos->seg == h->x.ersz) {
		pos->seg = 0;
		pos->cycle = !pos->cycle;
	}
	return segment(h, now, pos);
}

/* Keep one place empty to distinguish an empty ring from a full one.
 * A stop command may need a transfer event before its completion. */
static std_bool room(Xhci *h, uint64 now, uint32 count)
{
	XhciState *x = &h->x;
	Position pos = { .seg = x->seg, .at = x->at, .cycle = x->pcs };

	if (!x->ersz || !segment(h, now, &pos)) {
		return FALSE;
	}
	for (uint32 i = 0; i < count; i++) {
		if (!advance_event(h, now, &pos) || pos.address == x->erdp) {
			return FALSE;
		}
	}
	return TRUE;
}

static void interrupt_event(XhciState *x)
{
	x->ip = TRUE;
	x->ehb = TRUE;
	x->sts |= EVENT_IRQ;
}

static void put(Xhci *h, uint64 now, Trb event, std_bool quiet)
{
	XhciState *x = &h->x;
	Position pos = { .seg = x->seg, .at = x->at, .cycle = x->pcs };

	if (!x->ersz || !segment(h, now, &pos)) {
		return;
	}
	event.flags |= pos.cycle;
	if (!store_data(h, now, pos.address, &event, sizeof(event))) {
		return;
	}
	if (++x->at == pos.size) {
		x->at = 0;
		if (++x->seg == x->ersz) {
			x->seg = 0;
			x->pcs = !x->pcs;
		}
	}
	if (!quiet && !x->ehb) {
		interrupt_event(x);
	}
}

static void command_event(Xhci *h, uint64 now, uint64 address, uint32 code, uint32 slot)
{
	Trb event = { address, code << 24, (slot << 24) | (COMMAND_EVENT << 10) };

	put(h, now, event, FALSE);
}

static uint32 remaining(const XhciEndpoint *ep, const Trb *trb)
{
	uint32 length = trb->status & LENGTH;

	return ep->done <= length ? length - ep->done : 0;
}

/* Only these TRBs have the bit, and an error is always told. */
static std_bool blocked(const Trb *trb, uint32 code)
{
	return trb && (trb->flags & BLOCK_IRQ) && (type_of(trb) == NORMAL || type_of(trb) == EVENT_DATA) &&
		(code == SUCCESS || code == SHORT_PACKET);
}

static void transfer_event(Xhci *h, uint64 now, uint32 s, uint32 d, const Trb *trb, uint32 code, uint32 left)
{
	const XhciEndpoint *ep = &h->x.slots[s - 1].endpoints[d - 1];
	Trb event = { ep->trb, (code << 24) | left, (s << 24) | (d << 16) | (TRANSFER_EVENT << 10) };

	if (trb && type_of(trb) == EVENT_DATA) {
		event.parameter = trb->parameter;
		event.status = (code << 24) | ep->sum;
		event.flags |= 4;
	}
	put(h, now, event, blocked(trb, code));
}

static uint32 port_count(const Xhci *h)
{
	return h->n2 + h->n3;
}

static UsbDevice *device_at(const Xhci *h, uint32 port)
{
	return port && port <= h->n2 ? h->devices[port - 1] : NULL;
}

static std_bool present(const Xhci *h, uint32 port)
{
	return device_at(h, port) != NULL;
}

static std_bool carries(const Xhci *h, uint32 port)
{
	return present(h, port) && h->x.ports[port - 1].on && h->x.ports[port - 1].link != 3;
}

static void reset_controller(Xhci *h)
{
	memset(&h->x, 0, sizeof(h->x));
	h->x.imod = 4000;
	for (uint32 p = 1; p <= port_count(h); p++) {
		XhciPort *port = &h->x.ports[p - 1];

		port->link = present(h, p) ? 7 : 5;
		port->changes = present(h, p) ? 1U << 17 : 0;
	}
}

static uint32 port_status(const Xhci *h, uint32 p)
{
	const XhciPort *port = &h->x.ports[p - 1];

	return present(h, p) | (port->on << 1) | (port->link << 5) | (1U << 9) | (port->on << 10) |
		port->changes | (port->wake << 25);
}

static void change_port(Xhci *h, uint32 p, uint32 v)
{
	XhciPort *port = &h->x.ports[p - 1];
	uint32 changes = 0;
	std_bool warm = p > h->n2 && (v & (1U << 31));

	port->changes &= ~(v & CHANGES);
	if (!port->changes) {
		port->owed = FALSE;
	}
	port->wake = (v >> 25) & 7;
	if ((v & 2) && port->on) {
		port->on = FALSE;
		port->link = 7;
	}
	if ((v & 16) || warm) {
		UsbDevice *device = device_at(h, p);

		if (device) {
			device->reset(device);
			port->on = TRUE;
			port->link = 0;
		}
		changes = (1U << 21) | (warm ? 1U << 19 : 0);
	}
	if ((v & 0x10000) && port->on) {
		uint32 link = (v >> 5) & 15;

		if (link == 3 || (link == 15 && p <= h->n2 && port->link == 3)) {
			port->link = link;
		} else if (!link) {
			if (port->link == 3 || port->link == 15) {
				changes |= 1U << 22;
			}
			port->link = 0;
		}
	}
	if (changes) {
		h->x.sts |= PORT_CHANGE;
		if (!port->changes) {
			port->owed = TRUE;
		}
		port->changes |= changes;
	}
}

/* Only the first half of each 64-byte context is used. */
typedef struct {
	uint32 word[8];
} Context;

typedef struct {
	Xhci *host;
	uint64 now, input, output;
	uint32 s;
	XhciSlot *slot;
	const Trb *trb;
	uint32 drop, add;
} Command;

static std_bool get_context(const Command *c, uint32 d, Context *ctx)
{
	return fetch(c->host, c->now, c->input + CONTEXT_SIZE * (d + 1), ctx, sizeof(*ctx));
}

static std_bool get_output(const Command *c, uint32 d, Context *ctx)
{
	return fetch(c->host, c->now, c->output + CONTEXT_SIZE * d, ctx, sizeof(*ctx));
}

static void set_output(const Command *c, uint32 d, const Context *ctx)
{
	(void)store_data(c->host, c->now, c->output + CONTEXT_SIZE * d, ctx, sizeof(*ctx));
}

static uint64 context_address(Xhci *h, uint64 now, uint32 s)
{
	uint64 address = 0;

	(void)fetch(h, now, h->x.dcbaa + 8U * s, &address, sizeof(address));
	return address & ~63ULL;
}

static void set_slot(const Command *c, Context *ctx)
{
	uint32 state = c->slot->state ? c->slot->state - 1U : 0;

	ctx->word[3] = (ctx->word[3] & 0x07ffff00) | (state << 27) | c->slot->address;
	set_output(c, 0, ctx);
}

static void update_endpoint(Xhci *h, uint64 now, uint64 output, uint32 d,
	const XhciEndpoint *ep, std_bool pointer)
{
	uint64 address = output + CONTEXT_SIZE * d;
	uint32 word;

	if (!fetch(h, now, address, &word, sizeof(word))) {
		return;
	}
	word = (word & ~7U) | ep->state;
	if (store_data(h, now, address, &word, sizeof(word)) && pointer) {
		uint64 dequeue = ep->trb | ep->cycle;

		(void)store_data(h, now, address + 8, &dequeue, sizeof(dequeue));
	}
}

static void remove_endpoint(const Command *c, uint32 d)
{
	XhciEndpoint *ep = &c->slot->endpoints[d - 1];

	*ep = (XhciEndpoint){0};
	update_endpoint(c->host, c->now, c->output, d, ep, FALSE);
}

static void add_endpoint(const Command *c, uint32 d, Context *ctx)
{
	XhciEndpoint *ep = &c->slot->endpoints[d - 1];
	uint32 interval = (ctx->word[0] >> 16) & 255;

	*ep = (XhciEndpoint){
		.state = RUNNING, .type = (ctx->word[1] >> 3) & 7, .mps = ctx->word[1] >> 16,
		.interval = interval > 15 ? 15 : interval, .trb = ((uint64)ctx->word[3] << 32) | (ctx->word[2] & ~15U),
		.cycle = ctx->word[2] & 1
	};
	ctx->word[0] = (ctx->word[0] & ~7U) | RUNNING;
	set_output(c, d, ctx);
}

static uint32 enable_slot(XhciState *x, uint32 *s)
{
	for (uint32 i = 0; i < x->config; i++) {
		if (x->slots[i].state == FREE) {
			x->slots[i].state = ENABLED;
			*s = i + 1;
			return SUCCESS;
		}
	}
	*s = 0;
	return NO_SLOTS;
}

static uint32 disable_slot(const Command *c)
{
	Context ctx;

	if (get_output(c, 0, &ctx)) {
		for (uint32 d = 1; d <= XHCI_ENDPOINTS && (c->host->x.cmd & RUN); d++) {
			remove_endpoint(c, d);
		}
		*c->slot = (XhciSlot){0};
		set_slot(c, &ctx);
	}
	return SUCCESS;
}

static uint32 assign_address(const Command *c, uint32 port)
{
	Xhci *h = c->host;
	UsbDevice *device = device_at(h, port);
	uint8 request[8] = {0, 5, (uint8)c->s};
	uint8 status;

	if (!carries(h, port) || device->address(device)) {
		return TRANSACTION_ERROR;
	}
	if (device->setup(device, request) != 8 || device->in(device, 0, &status, 0, mf(h, c->now) / 8) != 0) {
		return TRANSACTION_ERROR;
	}
	return SUCCESS;
}

static uint32 address_device(const Command *c)
{
	XhciSlot *slot = c->slot;
	std_bool blocked = (c->trb->flags & 512) != 0;
	Context ctx, ep;

	if (slot->state != ENABLED && (slot->state != DEFAULT || blocked)) {
		return CONTEXT_ERROR;
	}
	if ((c->add & 3) != 3 || !get_context(c, 0, &ctx) || !get_context(c, 1, &ep)) {
		return PARAMETER_ERROR;
	}
	uint32 port = (ctx.word[1] >> 16) & 255;
	uint32 mps = ep.word[1] >> 16;

	if (ctx.word[0] & 0xfffff) {
		note(c->host, ROUTE_NOTE, "xHCI hub routes are missing");
		return PARAMETER_ERROR;
	}
	if (!port || port > port_count(c->host) || ((ep.word[1] >> 3) & 7) != CONTROL || !mps || mps > MAX_PACKET) {
		return PARAMETER_ERROR;
	}
	if (!blocked) {
		uint32 code = assign_address(c, port);

		if (code != SUCCESS) {
			return code;
		}
	}
	slot->port = port;
	slot->state = blocked ? DEFAULT : ADDRESSED;
	slot->address = blocked ? 0 : c->s;
	add_endpoint(c, 1, &ep);
	set_slot(c, &ctx);
	return SUCCESS;
}

static std_bool valid_endpoint(Xhci *h, const Context *ctx)
{
	uint32 type = (ctx->word[1] >> 3) & 7;
	uint32 mps = ctx->word[1] >> 16;
	std_bool iso = type == 1 || type == 5;
	std_bool streams = (ctx->word[0] & 0x7c00) != 0;

	if (iso) {
		note(h, ISO_NOTE, "xHCI isochronous transfers are missing");
	}
	if (streams) {
		note(h, STREAM_NOTE, "xHCI streams are missing");
	}
	return !iso && !streams && type && type != CONTROL && mps && mps <= MAX_PACKET;
}

static uint32 configure(const Command *c)
{
	Context ctx, input, eps[XHCI_ENDPOINTS];
	std_bool deconfigure = (c->trb->flags & 512) != 0;
	std_bool valid = TRUE;

	if (c->slot->state < ADDRESSED) {
		return CONTEXT_ERROR;
	}
	if (!deconfigure && ((c->add & 3) != 1 || (c->drop & 3))) {
		return PARAMETER_ERROR;
	}
	if (!get_output(c, 0, &ctx)) {
		return PARAMETER_ERROR;
	}
	if (deconfigure) {
		ctx.word[0] = (ctx.word[0] & 0x07ffffff) | (1U << 27);
	} else {
		if (!get_context(c, 0, &input)) {
			return PARAMETER_ERROR;
		}
		/* Check every addition before changing any endpoint. */
		for (uint32 d = 2; d <= XHCI_ENDPOINTS; d++) {
			if (c->add & (1U << d)) {
				if (!get_context(c, d, &eps[d - 1])) {
					return PARAMETER_ERROR;
				}
				if (!valid_endpoint(c->host, &eps[d - 1])) {
					valid = FALSE;
				}
			}
		}
		if (!valid) {
			return PARAMETER_ERROR;
		}
		ctx.word[0] = (ctx.word[0] & 0x07ffffff) | (input.word[0] & 0xf8000000);
	}
	c->slot->state = ADDRESSED;
	for (uint32 d = 2; d <= XHCI_ENDPOINTS && (c->host->x.cmd & RUN); d++) {
		if (deconfigure || (c->drop & (1U << d))) {
			remove_endpoint(c, d);
		}
		if (!deconfigure && (c->add & (1U << d))) {
			add_endpoint(c, d, &eps[d - 1]);
		}
		if (c->slot->endpoints[d - 1].state) {
			c->slot->state = CONFIGURED;
		}
	}
	set_slot(c, &ctx);
	return SUCCESS;
}

static uint32 evaluate(const Command *c)
{
	Context ctx, input;
	uint32 mps = 0;

	if (c->slot->state < DEFAULT) {
		return CONTEXT_ERROR;
	}
	if (c->add & 2) {
		if (!get_context(c, 1, &input)) {
			return PARAMETER_ERROR;
		}
		mps = input.word[1] >> 16;
		if (!mps || mps > MAX_PACKET) {
			return PARAMETER_ERROR;
		}
	}
	if ((c->add & 1) && get_context(c, 0, &input) && get_output(c, 0, &ctx)) {
		ctx.word[1] = (ctx.word[1] & 0xffff0000) | (input.word[1] & 0xffff);
		ctx.word[2] = (ctx.word[2] & 0x003fffff) | (input.word[2] & 0xffc00000);
		set_output(c, 0, &ctx);
	}
	if (mps && (c->host->x.cmd & RUN) && get_output(c, 1, &ctx)) {
		c->slot->endpoints[0].mps = mps;
		ctx.word[1] = (ctx.word[1] & 0xffff) | (mps << 16);
		set_output(c, 1, &ctx);
	}
	return SUCCESS;
}

static void clear_transfer(XhciEndpoint *ep)
{
	ep->done = 0;
	ep->sum = 0;
	ep->dir = NO_DIRECTION;
	ep->skip = 0;
	ep->left = 0;
}

static void stop_endpoint(const Command *c, uint32 d, XhciEndpoint *ep)
{
	Trb trb;
	uint32 code = STOPPED_EMPTY;
	uint32 left = 0;

	if (ep->rung) {
		if (!fetch(c->host, c->now, ep->trb, &trb, sizeof(trb))) {
			return;
		}
		if ((trb.flags & CYCLE) == ep->cycle) {
			uint32 type = type_of(&trb);

			if (ep->skip) {
				code = STOPPED_SHORT;
				left = ep->sum;
			} else if (type != LINK && type != EVENT_DATA && type != NOOP) {
				code = TRANSFER_STOPPED;
				left = remaining(ep, &trb);
			}
		}
	}
	ep->state = STOPPED;
	ep->rung = FALSE;
	transfer_event(c->host, c->now, c->s, d, NULL, code, left);
}

static uint32 endpoint_command(const Command *c, uint32 type)
{
	uint32 d = (c->trb->flags >> 16) & 31;

	if (!d) {
		return TRB_ERROR;
	}
	XhciEndpoint *ep = &c->slot->endpoints[d - 1];

	if (type == STOP_ENDPOINT) {
		if (ep->state != RUNNING) {
			return CONTEXT_ERROR;
		}
		stop_endpoint(c, d, ep);
		if (!(c->host->x.cmd & RUN)) {
			return CONTEXT_ERROR;
		}
	} else if (type == RESET_ENDPOINT) {
		if (ep->state != HALTED) {
			return CONTEXT_ERROR;
		}
		ep->state = STOPPED;
	} else {
		if (ep->state != STOPPED && ep->state != ERROR) {
			return CONTEXT_ERROR;
		}
		if (c->trb->status >> 16) {
			note(c->host, STREAM_NOTE, "xHCI streams are missing");
			return TRB_ERROR;
		}
		ep->trb = c->trb->parameter & ~15ULL;
		ep->cycle = c->trb->parameter & 1;
		ep->state = STOPPED;
		clear_transfer(ep);
	}
	update_endpoint(c->host, c->now, c->output, d, ep, type != RESET_ENDPOINT);
	return SUCCESS;
}

static uint32 reset_device(const Command *c)
{
	Context ctx;
	XhciSlot *slot = c->slot;

	if (slot->state < ADDRESSED) {
		return CONTEXT_ERROR;
	}
	if (!get_output(c, 0, &ctx)) {
		return CONTEXT_ERROR;
	}
	for (uint32 d = 2; d <= XHCI_ENDPOINTS && (c->host->x.cmd & RUN); d++) {
		remove_endpoint(c, d);
	}
	slot->state = DEFAULT;
	slot->address = 0;
	slot->endpoints[0].state = RUNNING;
	slot->endpoints[0].rung = FALSE;
	clear_transfer(&slot->endpoints[0]);
	update_endpoint(c->host, c->now, c->output, 1, &slot->endpoints[0], FALSE);
	ctx.word[0] = (ctx.word[0] & 0x07ffffff) | (1U << 27);
	set_slot(c, &ctx);
	return SUCCESS;
}

static uint32 command(Xhci *h, uint64 now, const Trb *trb, uint32 *s)
{
	uint32 type = type_of(trb);
	Command c = { .host = h, .now = now, .trb = trb, .s = *s, .input = trb->parameter & ~15ULL };

	if (type == ENABLE_SLOT) {
		return enable_slot(&h->x, s);
	}
	if (type == NOOP_COMMAND || type >= 48) {
		return SUCCESS;
	}
	if (type < DISABLE_SLOT || type > RESET_DEVICE) {
		note(h, COMMAND_NOTE, "unknown xHCI command");
		return TRB_ERROR;
	}
	if (!*s || *s > XHCI_SLOTS || h->x.slots[*s - 1].state == FREE) {
		return SLOT_DISABLED;
	}
	c.slot = &h->x.slots[*s - 1];
	if (type == DISABLE_SLOT && c.slot->state == ENABLED) {
		*c.slot = (XhciSlot){0};
		return SUCCESS;
	}
	c.output = context_address(h, now, *s);
	if (!(h->x.cmd & RUN)) {
		return CONTEXT_ERROR;
	}
	if (type == ADDRESS_DEVICE || type == EVALUATE_CONTEXT ||
	    (type == CONFIGURE_ENDPOINT && !(trb->flags & 512))) {
		uint32 flags[2];

		if (!fetch(h, now, c.input, flags, sizeof(flags))) {
			return PARAMETER_ERROR;
		}
		c.drop = flags[0];
		c.add = flags[1];
	}
	switch (type) {
	case DISABLE_SLOT:
		return disable_slot(&c);
	case ADDRESS_DEVICE:
		return address_device(&c);
	case CONFIGURE_ENDPOINT:
		return configure(&c);
	case EVALUATE_CONTEXT:
		return evaluate(&c);
	case RESET_DEVICE:
		return reset_device(&c);
	default:
		return endpoint_command(&c, type);
	}
}

static void command_step(Xhci *h, uint64 now, uint32 *links)
{
	XhciState *x = &h->x;
	uint64 address = x->cr;
	Trb trb;

	if (!fetch(h, now, address, &trb, sizeof(trb))) {
		return;
	}
	if ((trb.flags & CYCLE) != x->cr_cycle) {
		x->cr_rung = FALSE;
	} else if (type_of(&trb) == LINK) {
		follow_link(&x->cr, &x->cr_cycle, &trb);
		if (trb.flags & IOC) {
			command_event(h, now, address, SUCCESS, 0);
		}
		if (++*links == MAX_LINKS) {
			fault(h, now, CONTROLLER_ERROR);
		}
	} else {
		uint32 s = trb.flags >> 24;

		*links = 0;
		x->cr += 16;
		uint32 code = command(h, now, &trb, &s);

		if (x->cmd & RUN) {
			command_event(h, now, address, code, s);
		}
	}
}

typedef struct {
	Xhci *host;
	uint64 now, frame;
	uint32 s, d;
	XhciEndpoint *ep;
	uint32 links;
} Transfer;

static std_bool periodic(const XhciEndpoint *ep)
{
	return ep->type == INTERRUPT_IN || ep->type == INTERRUPT_OUT;
}

static void finish_td(const Transfer *t)
{
	XhciEndpoint *ep = t->ep;

	clear_transfer(ep);
	if (periodic(ep)) {
		ep->next = t->frame + (1U << ep->interval);
	}
}

static void advance_trb(const Transfer *t, const Trb *trb)
{
	t->ep->trb += 16;
	t->ep->done = 0;
	if (!(trb->flags & CHAIN)) {
		finish_td(t);
	}
}

static void finish_trb(const Transfer *t, const Trb *trb)
{
	if (trb->flags & IOC) {
		transfer_event(t->host, t->now, t->s, t->d, trb, SUCCESS, 0);
	}
	if (type_of(trb) == EVENT_DATA) {
		t->ep->sum = 0;
	}
	advance_trb(t, trb);
}

static void halt_endpoint(const Transfer *t, const Trb *trb, uint32 code)
{
	Xhci *h = t->host;
	XhciEndpoint *ep = t->ep;
	uint64 output = context_address(h, t->now, t->s);

	ep->state = code == TRB_ERROR ? ERROR : HALTED;
	ep->rung = FALSE;
	if (h->x.cmd & RUN) {
		update_endpoint(h, t->now, output, t->d, ep, TRUE);
	}
	if (h->x.cmd & RUN) {
		transfer_event(h, t->now, t->s, t->d, trb, code, remaining(ep, trb));
	}
}

static std_bool read_trb(Transfer *t, XhciEndpoint *ep, Trb *trb)
{
	if (!fetch(t->host, t->now, ep->trb, trb, sizeof(*trb))) {
		return FALSE;
	}
	if ((trb->flags & CYCLE) != ep->cycle) {
		ep->rung = FALSE;
		if (ep->skip) {
			finish_td(t);
		}
		return FALSE;
	}
	return TRUE;
}

static void transfer_link(Transfer *t, const Trb *trb)
{
	XhciEndpoint *ep = t->ep;

	if (trb->flags & IOC) {
		transfer_event(t->host, t->now, t->s, t->d, trb, SUCCESS, 0);
	}
	follow_link(&ep->trb, &ep->cycle, trb);
	if (++t->links == MAX_LINKS) {
		fault(t->host, t->now, CONTROLLER_ERROR);
	}
}

/* Reserve the second event for the last fragment of this packet.
 * A speculative link must not publish an event before the handshake. */
static std_bool next_fragment(Transfer *t, XhciEndpoint *cursor, Trb *trb, uint32 *events)
{
	uint32 links = 0;

	for (;;) {
		if ((trb->flags & IOC) && ++*events == 2) {
			return FALSE;
		}
		if (!read_trb(t, cursor, trb)) {
			return FALSE;
		}
		if (type_of(trb) != LINK) {
			return TRUE;
		}
		follow_link(&cursor->trb, &cursor->cycle, trb);
		if (++links == MAX_LINKS) {
			fault(t->host, t->now, CONTROLLER_ERROR);
			return FALSE;
		}
	}
}

static void short_packet(Transfer *t, const Trb *trb)
{
	XhciEndpoint *ep = t->ep;
	uint32 left = remaining(ep, trb);

	if (trb->flags & (ISP | IOC)) {
		transfer_event(t->host, t->now, t->s, t->d, trb, SHORT_PACKET, left);
	}
	if (trb->flags & CHAIN) {
		ep->skip = 1;
		ep->left = left;
	}
	advance_trb(t, trb);
}

static void skip_trb(const Transfer *t, const Trb *trb)
{
	XhciEndpoint *ep = t->ep;
	uint32 type = type_of(trb);

	if (type == EVENT_DATA) {
		if (ep->skip == 1 && (trb->flags & IOC)) {
			transfer_event(t->host, t->now, t->s, t->d, trb, SHORT_PACKET, ep->sum);
		}
		ep->sum = 0;
		ep->skip = 2;
	} else if (type >= NORMAL && type <= STATUS && (trb->flags & IOC)) {
		transfer_event(t->host, t->now, t->s, t->d, trb, SHORT_PACKET, ep->left);
	}
	advance_trb(t, trb);
}

static void pass_trb(Transfer *t, const Trb *trb)
{
	if (t->ep->skip) {
		skip_trb(t, trb);
	} else if (type_of(trb) >= 48) {
		advance_trb(t, trb);
	} else {
		finish_trb(t, trb);
	}
}

static std_bool accepted(Transfer *t, const Trb *trb, sint32 count)
{
	XhciEndpoint *ep = t->ep;

	if (count == USB_NAK) {
		ep->next = t->frame + (periodic(ep) ? 1U << ep->interval : 8);
		return FALSE;
	}
	if (count < 0) {
		halt_endpoint(t, trb, STALL);
		return FALSE;
	}
	return TRUE;
}

static std_bool is_in(const XhciEndpoint *ep, const Trb *trb)
{
	if (ep->type != CONTROL) {
		return ep->type >= 6;
	}
	return type_of(trb) == DATA ? (trb->flags & IN) != 0 : ep->dir == IN_DATA;
}

static std_bool valid_buffer(const XhciEndpoint *ep, const Trb *trb, std_bool in)
{
	uint32 length = trb->status & LENGTH;

	return ep->done <= length && (!(trb->flags & IMMEDIATE) || (!in && length <= 8));
}

static uint32 part_size(const XhciEndpoint *ep, const Trb *trb, uint32 space)
{
	uint32 left = remaining(ep, trb);

	return left < space ? left : space;
}

static std_bool buffer_io(Transfer *t, const XhciEndpoint *ep, const Trb *trb, uint8 *data, uint32 size,
	std_bool in)
{
	Xhci *h = t->host;
	uint64 address = trb->parameter + ep->done;

	if (!size) {
		return TRUE;
	}
	if (trb->flags & IMMEDIATE) {
		memcpy(data, (const uint8 *)&trb->parameter + ep->done, size);
		return TRUE;
	}
	if (address < trb->parameter || address > UINT64_MAX - (size - 1)) {
		return FALSE;
	}
	if (in) {
		return h->ops->memory_write(h->target, address, data, size) == 0;
	}
	return h->ops->memory_read(h->target, address, data, size) == 0;
}

/* Look ahead with a private cursor. A NAK must leave even the first
 * fragment of a packet in place. */
static uint32 packet_size(Transfer *t, Trb trb, uint8 *data, std_bool in)
{
	XhciEndpoint cursor = *t->ep;
	uint32 size = 0;
	uint32 parts = 0;
	uint32 events = 0;

	for (;;) {
		if (!valid_buffer(&cursor, &trb, in)) {
			halt_endpoint(t, &trb, TRB_ERROR);
			return 0;
		}
		uint32 part = part_size(&cursor, &trb, cursor.mps - size);

		if (!in && !buffer_io(t, &cursor, &trb, data + size, part, FALSE)) {
			halt_endpoint(t, &trb, BUFFER_ERROR);
			return 0;
		}
		size += part;
		if (size == cursor.mps || !(trb.flags & CHAIN) || ++parts == MAX_STEPS) {
			return size;
		}
		cursor.trb += 16;
		cursor.done = 0;
		if (!next_fragment(t, &cursor, &trb, &events) || is_in(&cursor, &trb) != in ||
		    (type_of(&trb) != NORMAL && (cursor.type != CONTROL || type_of(&trb) != DATA))) {
			return size;
		}
	}
}

static std_bool continue_packet(Transfer *t, Trb *trb)
{
	while ((t->host->x.cmd & RUN) && read_trb(t, t->ep, trb)) {
		if (type_of(trb) != LINK) {
			t->links = 0;
			return TRUE;
		}
		transfer_link(t, trb);
	}
	return FALSE;
}

/* Account for the acknowledged bytes at the original TRB boundaries. */
static void complete_packet(Transfer *t, Trb trb, uint8 *data, uint32 count, std_bool in, std_bool short_in)
{
	XhciEndpoint *ep = t->ep;
	uint32 moved = 0;

	for (;;) {
		if (!valid_buffer(ep, &trb, in)) {
			halt_endpoint(t, &trb, TRB_ERROR);
			return;
		}
		uint32 part = part_size(ep, &trb, count - moved);

		if (in && !buffer_io(t, ep, &trb, data + moved, part, TRUE)) {
			halt_endpoint(t, &trb, BUFFER_ERROR);
			return;
		}
		ep->done += part;
		ep->sum = (ep->sum + part) & RESIDUE;
		moved += part;
		if (moved == count && short_in) {
			short_packet(t, &trb);
			return;
		}
		if (ep->done != (trb.status & LENGTH)) {
			return;
		}
		finish_trb(t, &trb);
		if (moved == count || !continue_packet(t, &trb)) {
			return;
		}
	}
}

static void data_packet(Transfer *t, const Trb *trb, UsbDevice *device)
{
	XhciEndpoint *ep = t->ep;
	uint8 data[MAX_PACKET];
	std_bool in = is_in(ep, trb);
	uint32 size = packet_size(t, *trb, data, in);
	uint64 ms = t->frame / 8;

	if (!(t->host->x.cmd & RUN) || ep->state != RUNNING) {
		return;
	}
	sint32 count = in ? device->in(device, t->d / 2, data, size, ms) :
		device->out(device, t->d / 2, data, size, ms);

	if (accepted(t, trb, count)) {
		complete_packet(t, *trb, data, (uint32)count, in, in && (uint32)count < size);
	}
}

static void control_packet(Transfer *t, const Trb *trb, UsbDevice *device)
{
	uint8 data[8];
	sint32 count;

	if (type_of(trb) == SETUP) {
		memcpy(data, &trb->parameter, sizeof(data));
		count = device->setup(device, data);
	} else if (trb->flags & IN) {
		count = device->in(device, 0, data, 0, t->frame / 8);
	} else {
		count = device->out(device, 0, data, 0, t->frame / 8);
	}
	if (accepted(t, trb, count)) {
		finish_trb(t, trb);
	}
}

static void transfer_step(Transfer *t)
{
	Xhci *h = t->host;
	XhciSlot *slot = &h->x.slots[t->s - 1];
	UsbDevice *device = device_at(h, slot->port);
	XhciEndpoint *ep = t->ep;
	Trb trb;

	if (!read_trb(t, ep, &trb)) {
		return;
	}
	uint32 type = type_of(&trb);

	if (type == LINK) {
		transfer_link(t, &trb);
		return;
	}
	t->links = 0;
	std_bool control = ep->type == CONTROL;
	std_bool fits = type == NORMAL ? !control || ep->dir != NO_DIRECTION :
		control && type >= SETUP && type <= STATUS;

	if (type == SETUP && (trb.parameter & 0xffff) == 0x0500) {
		fits = FALSE;
	}

	if (ep->skip || type >= 48 || type == NOOP || type == EVENT_DATA) {
		pass_trb(t, &trb);
	} else if (!fits) {
		halt_endpoint(t, &trb, TRB_ERROR);
	} else if (!carries(h, slot->port) || device->address(device) != slot->address) {
		halt_endpoint(t, &trb, TRANSACTION_ERROR);
	} else if (type == SETUP || type == STATUS) {
		control_packet(t, &trb, device);
	} else {
		if (type == DATA) {
			ep->dir = trb.flags & IN ? IN_DATA : OUT_DATA;
		}
		data_packet(t, &trb, device);
	}
}

static void ring_endpoint(Xhci *h, uint64 now, uint32 s, uint32 d)
{
	if (!d || d > XHCI_ENDPOINTS) {
		return;
	}
	XhciEndpoint *ep = &h->x.slots[s - 1].endpoints[d - 1];

	if (ep->state == STOPPED) {
		uint64 output = context_address(h, now, s);

		if (!(h->x.cmd & RUN)) {
			return;
		}
		ep->state = RUNNING;
		update_endpoint(h, now, output, d, ep, FALSE);
	}
	if (ep->state == RUNNING) {
		ep->rung = TRUE;
	}
}

static uint64 earliest(const Xhci *h)
{
	uint64 next = UINT64_MAX;

	if (!(h->x.cmd & RUN) || !h->x.ersz) {
		return next;
	}
	for (uint32 s = 0; s < XHCI_SLOTS; s++) {
		for (uint32 d = 0; d < XHCI_ENDPOINTS; d++) {
			const XhciEndpoint *ep = &h->x.slots[s].endpoints[d];

			if (ep->rung && ep->state == RUNNING && ep->next < next) {
				next = ep->next;
			}
		}
	}
	return next;
}

static void work(Xhci *h, uint64 now)
{
	XhciState *x = &h->x;
	uint64 frame = mf(h, now);
	uint32 links = 0, commands = 0;

	for (uint32 p = 1; p <= port_count(h); p++) {
		XhciPort *port = &x->ports[p - 1];

		if (port->owed) {
			Trb event = { (uint64)p << 24, SUCCESS << 24, PORT_EVENT << 10 };

			if (!(x->cmd & RUN) || !room(h, now, 2)) {
				return;
			}
			put(h, now, event, FALSE);
			port->owed = FALSE;
		}
	}
	while ((x->cmd & RUN) && x->cr_rung) {
		if (!room(h, now, 2)) {
			return;
		}
		command_step(h, now, &links);
		if (++commands == MAX_STEPS) {
			fault(h, now, CONTROLLER_ERROR);
		}
	}
	/* With no callbacks during work, later endpoints cannot make an
	 * earlier port, command or endpoint ready again. */
	for (uint32 s = 1; s <= XHCI_SLOTS; s++) {
		for (uint32 d = 1; d <= XHCI_ENDPOINTS; d++) {
			XhciEndpoint *ep = &x->slots[s - 1].endpoints[d - 1];
			Transfer t = { .host = h, .now = now, .frame = frame, .s = s, .d = d, .ep = ep };

			uint32 steps = 0;

			while ((x->cmd & RUN) && ep->rung && ep->next <= frame) {
				if (!room(h, now, 2)) {
					return;
				}
				transfer_step(&t);
				if (++steps == MAX_STEPS && ep->rung && ep->next <= frame) {
					/* A ring without an end must not keep the machine here. */
					ep->next = frame + 1;
				}
			}
		}
	}
}

static uint32 read_register(const Xhci *h, uint32 offset, uint64 now)
{
	const XhciState *x = &h->x;
	uint32 p = (offset - PORT_BASE) / 16 + 1;

	if (p <= port_count(h)) {
		switch (offset % 16) {
		case 0:
			return port_status(h, p);
		case 4:
			return x->ports[p - 1].pm;
		case 12:
			return x->ports[p - 1].hlpm;
		default:
			return 0;
		}
	}
	switch (offset) {
	case 0x000: return 0x01100020;
	case 0x004: return (port_count(h) << 24) | 0x108;
	case 0x008: return 0x40;
	case 0x010: return 0x02400605;
	case 0x014: return DOORBELL;
	case 0x018: return 0x500;
	case 0x020: return x->cmd;
	case 0x024: return x->sts | !(x->cmd & RUN);
	case 0x028: return 1;
	case 0x034: return x->notify;
	case 0x038: return x->cr_runs << 3;
	case 0x050: return (uint32)x->dcbaa;
	case 0x054: return (uint32)(x->dcbaa >> 32);
	case 0x058: return x->config;
	case 0x900: return h->n3 ? 0x02000402 : 0x02000002;
	case 0x904: return 0x20425355;
	case 0x908: return (h->n2 << 8) | 1;
	case 0x910: return h->n3 ? 0x03000002 : 0;
	case 0x914: return h->n3 ? 0x20425355 : 0;
	case 0x918: return h->n3 ? (h->n3 << 8) | (h->n2 + 1) : 0;
	case 0x500: return index_at(h, now) & 0x3fff;
	case 0x520: return (x->ie << 1) | x->ip;
	case 0x524: return x->imod;
	case 0x528: return x->ersz;
	case 0x530: return (uint32)x->erst;
	case 0x534: return (uint32)(x->erst >> 32);
	case 0x538: return (uint32)x->erdp | (x->ehb << 3);
	case 0x53c: return (uint32)(x->erdp >> 32);
	default: return 0;
	}
}

static void write_command(Xhci *h, uint64 now, uint32 v)
{
	XhciState *x = &h->x;
	std_bool running = (x->cmd & RUN) != 0;

	if (v & RESET) {
		reset_controller(h);
		return;
	}
	if (running && !(v & RUN)) {
		stop_controller(h, now);
	}
	x->cmd = v & 0xc0d;
	if ((v & 0x200) && !(x->cmd & RUN)) {
		x->sts |= RESTORE_ERROR;
	}
	if (!running && (v & RUN)) {
		x->start = now;
		for (uint32 p = 0; p < port_count(h); p++) {
			x->ports[p].owed = x->ports[p].changes != 0;
		}
		work(h, now);
	}
}

static void write_crcr(Xhci *h, uint64 now, uint32 offset, uint32 v)
{
	XhciState *x = &h->x;

	if (x->cr_runs) {
		if (offset == 0x38 && (v & 6)) {
			x->cr_runs = FALSE;
			x->cr_rung = FALSE;
			if (room(h, now, 1)) {
				command_event(h, now, x->cr, RING_STOPPED, 0);
			}
		}
	} else if (offset == 0x38) {
		x->cr = (x->cr & ~0xffffffffULL) | (v & ~15U);
		x->cr_cycle = v & 1;
	} else {
		x->cr = (x->cr & 0xffffffffU) | ((uint64)v << 32);
	}
}

static void write_interrupter(Xhci *h, uint64 now, uint32 offset, uint32 v)
{
	XhciState *x = &h->x;

	switch (offset) {
	case 0x528:
		x->ersz = (uint16)v > SEGMENTS ? SEGMENTS : (uint16)v;
		if (x->seg >= x->ersz) {
			x->seg = 0;
			x->at = 0;
		}
		break;
	case 0x530:
		x->erst = (x->erst & ~0xffffffffULL) | (v & ~63U);
		break;
	case 0x534:
		x->erst = (x->erst & 0xffffffffU) | ((uint64)v << 32);
		break;
	case 0x538:
		x->erdp = (x->erdp & ~0xffffffffULL) | (v & ~15U);
		if ((v & 8) && x->ehb) {
			Position pos = { .seg = x->seg, .at = x->at };

			x->ehb = FALSE;
			if (x->ersz && segment(h, now, &pos) && pos.address != x->erdp) {
				interrupt_event(x);
			}
		}
		break;
	case 0x53c:
		x->erdp = (x->erdp & 0xffffffffU) | ((uint64)v << 32);
		break;
	}
	if (offset == 0x530 || offset == 0x534) {
		x->seg = 0;
		x->at = 0;
		x->pcs = TRUE;
	}
	work(h, now);
}

static void doorbell(Xhci *h, uint64 now, uint32 s, uint32 target)
{
	XhciState *x = &h->x;

	if (!(x->cmd & RUN)) {
		return;
	}
	if (s) {
		ring_endpoint(h, now, s, target);
	} else if (!target) {
		x->cr_runs = TRUE;
		x->cr_rung = TRUE;
	} else {
		return;
	}
	work(h, now);
}

static void write_register(Xhci *h, uint32 offset, uint32 v, uint64 now)
{
	XhciState *x = &h->x;
	uint32 p = (offset - PORT_BASE) / 16 + 1;

	if (p <= port_count(h)) {
		switch (offset % 16) {
		case 0:
			change_port(h, p, v);
			if (x->ports[p - 1].owed) {
				work(h, now);
			}
			break;
		case 4:
			x->ports[p - 1].pm = v;
			break;
		case 12:
			x->ports[p - 1].hlpm = v;
			break;
		}
	} else if (offset >= 0x528 && offset <= 0x53c) {
		write_interrupter(h, now, offset, v);
	} else if (offset >= DOORBELL && offset <= DOORBELL + 4 * XHCI_SLOTS) {
		doorbell(h, now, (offset - DOORBELL) / 4, v & 255);
	} else {
		switch (offset) {
		case 0x020:
			write_command(h, now, v);
			break;
		case 0x024:
			x->sts &= ~(v & (HOST_ERROR | EVENT_IRQ | PORT_CHANGE | RESTORE_ERROR));
			break;
		case 0x034:
			x->notify = (uint16)v;
			break;
		case 0x038:
		case 0x03c:
			write_crcr(h, now, offset, v);
			break;
		case 0x050:
			x->dcbaa = (x->dcbaa & ~0xffffffffULL) | (v & ~63U);
			break;
		case 0x054:
			x->dcbaa = (x->dcbaa & 0xffffffffU) | ((uint64)v << 32);
			break;
		case 0x058:
			x->config = (uint8)v > XHCI_SLOTS ? XHCI_SLOTS : (uint8)v;
			break;
		case 0x520:
			if (v & 1) {
				x->ip = FALSE;
			}
			x->ie = (v >> 1) & 1;
			break;
		case 0x524:
			x->imod = v;
			break;
		}
	}
}

static std_bool valid_access(const Xhci *h, uint64 address, uint32 size)
{
	return (size == 1 || size == 2 || size == 4 || size == 8) &&
		!(address & (size - 1)) && address - h->base <= h->size - size;
}

sint32 xhci_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Xhci *h = instance;
	uint64 offset = address - h->base;

	if (!valid_access(h, address, size)) {
		return -1;
	}
	*value = 0;
	if (offset < 0x1000) {
		uint64 now = h->ops->time_now(h->target);
		uint64 word = read_register(h, (uint32)offset & ~3U, now);

		if (size == 8) {
			*value = word | ((uint64)read_register(h, (uint32)offset + 4, now) << 32);
		} else {
			*value = (word >> (8U * (offset & 3))) & (UINT32_MAX >> (32 - 8 * size));
		}
	}
	return 0;
}

sint32 xhci_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Xhci *h = instance;
	uint64 offset = address - h->base;

	if (size < 4 || !valid_access(h, address, size)) {
		return -1;
	}
	if (offset < 0x1000) {
		uint64 now = h->ops->time_now(h->target);

		write_register(h, (uint32)offset, (uint32)value, now);
		if (size == 8) {
			write_register(h, (uint32)offset + 4, (uint32)(value >> 32), now);
		}
		if (earliest(h) != UINT64_MAX) {
			athrill_model_request_tick(h->resources, h->context);
		}
		update_irq(h);
	}
	return 0;
}

sint32 xhci_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Xhci *h = instance;
	uint64 next = earliest(h);

	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	if (next == UINT64_MAX) {
		return 0;
	}
	if (next <= mf(h, now)) {
		work(h, now);
		next = earliest(h);
	}
	if (next != UINT64_MAX && room(h, now, 2)) {
		uint64 due = athrill_clock_at_units_up(h->rate, next, MICROFRAMES);

		result->next_event_interval = due > now ? due - now : 1;
	}
	update_irq(h);
	return 0;
}

static std_bool count_property(const AthrillDeviceNode *node, const char *name, uint32 *count)
{
	const void *data;
	uint32 length;

	if (node->ops->get_property(node->context, name, &data, &length)) {
		return TRUE;
	}
	return length == 4 && !node->ops->get_u32(node->context, name, 0, count);
}

sint32 xhci_create(const AthrillDeviceCreateArgs *args, Xhci **host, uint64 minimum)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceNodeOps *ops = node->ops;
	const AthrillDeviceTargetOps *target = args->target_ops;
	uint64 base, size, extra, extra_size;
	uint32 n2 = 1, n3 = 0, length;
	const void *data;

	if (!target || !target->time_now || !target->time_frequency_hz || !target->irq_set ||
	    !target->memory_read || !target->memory_write || ops->struct_size < sizeof(*ops) ||
	    !ops->get_reg || !ops->get_property || !ops->get_u32 ||
	    ops->get_reg(node->context, 0, &base, &size) || size < minimum || (base & 3) ||
	    !ops->get_reg(node->context, 1, &extra, &extra_size) ||
	    !count_property(node, "athrill,usb2-ports", &n2) || !count_property(node, "athrill,usb3-ports", &n3) ||
	    !n2 || n2 > XHCI_PORTS || n3 > XHCI_PORTS - n2) {
		return -1;
	}
	uint64 hz = target->time_frequency_hz(args->target);
	std_bool input = !ops->get_property(node->context, "athrill,usb-input", &data, &length);

	if (!hz || (input && length)) {
		return -1;
	}
	Xhci *h = calloc(1, sizeof(*h));

	if (!h) {
		return -1;
	}
	h->node = node;
	h->ops = target;
	h->target = args->target;
	h->base = base;
	h->size = size;
	h->n2 = n2;
	h->n3 = n3;
	h->rate.hz = hz;
	if (input) {
		h->input = usb_input_create();
		if (!h->input) {
			free(h);
			return -1;
		}
		h->devices[0] = h->input;
	}
	*host = h;
	return 0;
}

void xhci_destroy(void *instance)
{
	Xhci *h = instance;

	usb_input_destroy(h->input);
	free(h);
}

sint32 xhci_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Xhci *h = instance;
	const AthrillDeviceResourceOps *ops = args->resources;
	AthrillDeviceIrqLine extra;

	if (!ops->get_interrupt || ops->get_interrupt(args->context, NULL, 0, &h->irq) ||
	    !ops->get_interrupt(args->context, NULL, 1, &extra)) {
		return -1;
	}
	h->resources = ops;
	h->context = args->context;
	if (ops->struct_size >= offsetof(AthrillDeviceResourceOps, get_usb_child) + sizeof(ops->get_usb_child) &&
	    ops->get_usb_child) {
		for (uint32 p = 1; p <= XHCI_PORTS; p++) {
			UsbDevice *device;

			if (ops->get_usb_child(args->context, p, &device) != 0) {
				continue;
			}
			if (p > h->n2 || h->devices[p - 1]) {
				fprintf(stderr, "ERROR: %s: port %u %s\n", h->node->path, (unsigned)p,
					p > h->n2 ? "is not a USB 2 port" : "is taken by athrill,usb-input");
				return -1;
			}
			h->devices[p - 1] = device;
		}
	}
	if (!h->input) {
		return 0;
	}
	if (ops->struct_size < offsetof(AthrillDeviceResourceOps, input_provide) + sizeof(ops->input_provide) ||
	    !ops->input_provide) {
		return -1;
	}
	return ops->input_provide(args->context, &usb_input_ops, h->input);
}

sint32 xhci_reset(void *instance)
{
	Xhci *h = instance;

	reset_controller(h);
	for (uint32 p = 1; p <= h->n2; p++) {
		UsbDevice *device = device_at(h, p);

		if (device) {
			device->reset(device);
		}
	}
	update_irq(h);
	return 0;
}

static void xhci_port_fields(Xhci *h, const AthrillStateIo *io)
{
	for (uint32 p = 0; p < port_count(h); p++) {
		ATHRILL_STATE_BOOL(io, h, x.ports[p].on);
		ATHRILL_STATE_U8(io, h, x.ports[p].link, 15);
		ATHRILL_STATE_U32(io, h, x.ports[p].changes, CHANGES);
		ATHRILL_STATE_U8(io, h, x.ports[p].wake, 7);
		ATHRILL_STATE_U32(io, h, x.ports[p].pm, UINT32_MAX);
		ATHRILL_STATE_U32(io, h, x.ports[p].hlpm, UINT32_MAX);
		ATHRILL_STATE_BOOL(io, h, x.ports[p].owed);
	}
}

static void xhci_slot_fields(Xhci *h, const AthrillStateIo *io)
{
	for (uint32 s = 0; s < XHCI_SLOTS; s++) {
		ATHRILL_STATE_U8(io, h, x.slots[s].state, CONFIGURED);
		ATHRILL_STATE_U8(io, h, x.slots[s].port, port_count(h));
		ATHRILL_STATE_U8(io, h, x.slots[s].address, XHCI_SLOTS);
		for (uint32 d = 0; d < XHCI_ENDPOINTS; d++) {
			uint32 state = ATHRILL_STATE_U8(io, h, x.slots[s].endpoints[d].state, ERROR);
			ATHRILL_STATE_U8(io, h, x.slots[s].endpoints[d].type, 7);
			uint32 mps = ATHRILL_STATE_U16(io, h, x.slots[s].endpoints[d].mps, MAX_PACKET);
			ATHRILL_STATE_U8(io, h, x.slots[s].endpoints[d].interval, 15);
			ATHRILL_STATE_U64(io, h, x.slots[s].endpoints[d].trb);
			ATHRILL_STATE_BOOL(io, h, x.slots[s].endpoints[d].cycle);
			ATHRILL_STATE_U32(io, h, x.slots[s].endpoints[d].done, LENGTH);
			ATHRILL_STATE_U32(io, h, x.slots[s].endpoints[d].sum, RESIDUE);
			ATHRILL_STATE_U8(io, h, x.slots[s].endpoints[d].dir, IN_DATA);
			ATHRILL_STATE_U8(io, h, x.slots[s].endpoints[d].skip, 2);
			ATHRILL_STATE_U32(io, h, x.slots[s].endpoints[d].left, LENGTH);
			std_bool rung = ATHRILL_STATE_BOOL(io, h, x.slots[s].endpoints[d].rung);
			ATHRILL_STATE_U64(io, h, x.slots[s].endpoints[d].next);
			/* A later command and doorbell can start any of the states. */
			if ((rung && state != RUNNING) || (state != NONE && !mps)) {
				io->refuse(io->context, "xHCI transfer without a running endpoint or a packet size");
			}
		}
	}
}

void xhci_fields(void *instance, const AthrillStateIo *io)
{
	Xhci *h = instance;

	ATHRILL_STATE_U32(io, h, x.cmd, 0xc0d);
	ATHRILL_STATE_U32(io, h, x.sts, 0x141c);
	ATHRILL_STATE_U16(io, h, x.notify, UINT16_MAX);
	ATHRILL_STATE_U8(io, h, x.config, XHCI_SLOTS);
	ATHRILL_STATE_U64(io, h, x.dcbaa);
	ATHRILL_STATE_U64(io, h, x.cr);
	ATHRILL_STATE_BOOL(io, h, x.cr_cycle);
	ATHRILL_STATE_BOOL(io, h, x.cr_runs);
	ATHRILL_STATE_BOOL(io, h, x.cr_rung);
	ATHRILL_STATE_U64(io, h, x.mf0);
	ATHRILL_STATE_U64(io, h, x.start);
	ATHRILL_STATE_BOOL(io, h, line);
	ATHRILL_STATE_U8(io, h, told, 63);
	ATHRILL_STATE_BOOL(io, h, x.ip);
	ATHRILL_STATE_BOOL(io, h, x.ie);
	ATHRILL_STATE_U32(io, h, x.imod, UINT32_MAX);
	uint32 ersz = ATHRILL_STATE_U16(io, h, x.ersz, SEGMENTS);
	ATHRILL_STATE_U64(io, h, x.erst);
	ATHRILL_STATE_U64(io, h, x.erdp);
	ATHRILL_STATE_BOOL(io, h, x.ehb);
	uint32 seg = ATHRILL_STATE_U16(io, h, x.seg, SEGMENTS - 1);
	ATHRILL_STATE_U16(io, h, x.at, UINT16_MAX);
	ATHRILL_STATE_BOOL(io, h, x.pcs);
	if (seg && seg >= ersz) {
		io->refuse(io->context, "xHCI event segment outside the table");
	}
	xhci_port_fields(h, io);
	xhci_slot_fields(h, io);
	if (h->input) {
		usb_input_state(h->input, io);
	}
}

static sint32 create_host(const AthrillDeviceCreateArgs *args, void **instance)
{
	Xhci *h;

	if (xhci_create(args, &h, 0x1000)) {
		return -1;
	}
	*instance = h;
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), xhci_read, xhci_write
};

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "generic-xhci", 1, NULL, xhci_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_xhci_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceModelOps), "xhci", "1", NULL,
	create_host, xhci_destroy, &mmio, NULL, NULL, NULL, xhci_connect, xhci_reset, xhci_tick, NULL, NULL, &state
};
