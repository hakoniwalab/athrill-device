/* MCP2515, Microchip DS20001801J, sections 3-7 and 9-12.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_can_frame.h"
#include "athrill_clock_rate.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	BFPCTRL = 0x0c, TXRTSCTRL, CANSTAT, CANCTRL,
	TEC = 0x1c, REC,
	CNF3 = 0x28, CNF2, CNF1, CANINTE, CANINTF, EFLG,
	RXB0 = 0x60, RXB1 = 0x70
};

enum {
	NORMAL = 0, SLEEP = 0x20, LOOPBACK = 0x40, LISTEN = 0x60, CONFIG = 0x80,
	MODE = 0xe0, ABAT = 0x10, OSM = 8,
	TXREQ = 8, TXERR = 0x10, MLOA = 0x20, ABTF = 0x40,
	RX0IF = 1, RX1IF = 2, TX0IF = 4, ERRIF = 0x20, WAKIF = 0x40, MERRF = 0x80,
	BUKT = 4, RXRTR = 8, EXIDE = 8, RTR = 0x40, SRR = 0x10
};

enum {
	RESET = 0xc0, READ = 3, WRITE = 2, MODIFY = 5, STATUS = 0xa0, RX_STATUS = 0xb0
};

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillDeviceGpioLine interrupt;
	AthrillClockRate rate;
	uint64 oscillator;
	std_bool connected;
	std_bool high;
	uint8 reg[128];
	uint8 command;
	uint8 phase;
	uint8 address;
	uint8 mask;
	uint8 status;
	int active;
	uint64 request;
	uint64 deadline;
	uint64 listening_since;	/* in normal or listen-only mode without a break */
	std_bool started;
	std_bool cancelling;
	std_bool giving_up;	/* aborted while on the line: not tried again if it fails */
	std_bool single_shot;
	std_bool waking;
} Chip;

static uint8 *tx(Chip *c, unsigned n)
{
	return &c->reg[0x30U + 16U * n];
}

static uint8 mode(const Chip *c)
{
	return c->reg[CANSTAT] & MODE;
}

static void interrupt(Chip *c)
{
	static const uint8 causes[] = { ERRIF, WAKIF, TX0IF, 8, 16, RX0IF, RX1IF };
	uint8 flags = c->reg[CANINTF] & c->reg[CANINTE];
	std_bool high = flags == 0U;

	c->reg[CANSTAT] &= MODE;
	for (unsigned i = 0; i < sizeof(causes); i++) {
		if (flags & causes[i]) {
			c->reg[CANSTAT] |= (i + 1U) << 1;
			break;
		}
	}
	if (high != c->high) {
		c->high = high;
		c->resources->gpio_drive(c->context, c->interrupt, high);
	}
}

static void errors(Chip *c)
{
	uint8 flags = c->reg[EFLG] & 0xc0U;

	if (c->reg[TEC] >= 96U) {
		flags |= 5U;
	}
	if (c->reg[REC] >= 96U) {
		flags |= 3U;
	}
	if (c->reg[TEC] >= 128U) {
		flags |= 0x10U;
	}
	if (c->reg[REC] >= 128U) {
		flags |= 8U;
	}
	if (flags != c->reg[EFLG]) {
		c->reg[EFLG] = flags;
		c->reg[CANINTF] |= ERRIF;
	}
}

static std_bool listening(uint8 mode)
{
	return mode == NORMAL || mode == LISTEN;
}

static void set_mode(Chip *c, uint8 next)
{
	uint32 state = 0;

	if (listening(next) && !listening(mode(c))) {
		c->listening_since = c->target_ops->time_now(c->target);
	}
	c->reg[CANSTAT] = next;
	if (next == CONFIG) {
		c->reg[TEC] = 0;
		c->reg[REC] = 0;
		c->reg[EFLG] &= 0xc0U;
	}
	if (listening(next) || next == SLEEP) {
		state = ATHRILL_DEVICE_BUS_CAN_RECEIVE;
	}
	if (next == NORMAL) {
		state |= ATHRILL_DEVICE_BUS_CAN_ACKNOWLEDGE;
	}
	if (c->connected) {
		c->resources->bus_set_state(c->context, state);
	}
}

static void schedule(Chip *c, uint64 now, uint64 clocks)
{
	c->deadline = now + clocks;
	c->resources->request_tick(c->context);
}

static void wake(Chip *c, uint64 now)
{
	if (!c->waking && (c->reg[CANINTE] & WAKIF)) {
		c->reg[CANINTF] |= WAKIF;
		c->waking = TRUE;
		schedule(c, now, athrill_clocks_of_counts_up(c->rate, 128, c->oscillator));
		interrupt(c);
	}
}

static uint32 bitrate(const Chip *c)
{
	unsigned cnf = c->reg[CNF2];
	unsigned phase1 = ((cnf >> 3) & 7U) + 1U;
	unsigned phase2 = (c->reg[CNF3] & 7U) + 1U;
	unsigned prescaler = 2U * ((c->reg[CNF1] & 63U) + 1U);

	if (!(cnf & 0x80U)) {
		phase2 = phase1 < 2U ? 2U : phase1;
	}
	return athrill_can_bits_per_second(c->oscillator, prescaler, 1U + (cnf & 7U) + 1U + phase1 + phase2);
}

static AthrillDeviceBusFrame message(const uint8 *b)
{
	AthrillDeviceBusFrame f = {0};
	AthrillDeviceBusCan *can = &f.as.can;
	unsigned length = b[5] & 15U;

	can->id = (b[1] << 3) | (b[2] >> 5);
	can->extended = (b[2] & EXIDE) != 0;
	if (can->extended) {
		can->id = (can->id << 18) | ((b[2] & 3U) << 16) | (b[3] << 8) | b[4];
	}
	can->remote = (b[5] & RTR) != 0;
	if (length > 8U) {
		length = 8U;
	}
	if (can->remote) {
		can->length = length;
	} else {
		f.size = length;
		f.data = b + 6;
	}
	return f;
}

static void identifier(const AthrillDeviceBusFrame *f, uint8 *id)
{
	const AthrillDeviceBusCan *can = &f->as.can;
	uint32 base = can->extended ? can->id >> 18 : can->id;

	id[0] = base >> 3;
	id[1] = base << 5;
	if (can->extended) {
		id[1] |= EXIDE | ((can->id >> 16) & 3U);
		id[2] = can->id >> 8;
		id[3] = can->id;
	} else {
		id[2] = f->size > 0U ? f->data[0] : 0U;
		id[3] = f->size > 1U ? f->data[1] : 0U;
	}
}

static int match(const Chip *c, unsigned buffer, const uint8 *id)
{
	static const uint8 filters[] = { 0, 4, 8, 0x10, 0x14, 0x18 };
	const uint8 *mask = &c->reg[0x20U + 4U * buffer];
	unsigned first = buffer ? 2U : 0U;
	unsigned last = buffer ? 6U : 2U;

	if ((c->reg[RXB0 + 16U * buffer] & 0x60U) == 0x60U) {
		return (int)first;
	}
	for (unsigned n = first; n < last; n++) {
		const uint8 *filter = &c->reg[filters[n]];
		unsigned diff = 0;

		for (unsigned i = 0; i < 4; i++) {
			diff |= (filter[i] ^ id[i]) & mask[i];
		}
		if (diff == 0U) {
			return (int)n;
		}
	}
	return -1;
}

static void store_frame(Chip *c, const AthrillDeviceBusFrame *f, unsigned buffer, int hit, const uint8 *id)
{
	uint8 *b = &c->reg[RXB0 + 16U * buffer];
	const AthrillDeviceBusCan *can = &f->as.can;

	b[0] = (b[0] & (buffer ? 0x60U : 0x66U)) | hit;
	memcpy(b + 1, id, 4);
	if (!can->extended) {
		b[3] = 0;
		b[4] = 0;
	}
	b[5] = f->size;
	if (can->remote) {
		b[0] |= RXRTR;
		b[5] = can->length;
		if (can->extended) {
			b[5] |= RTR;
		} else {
			b[2] |= SRR;
		}
	} else if (f->size != 0U) {
		memcpy(b + 6, f->data, f->size);
	}
	c->reg[CANINTF] |= RX0IF << buffer;
}

static void receive(Chip *c, const AthrillDeviceBusFrame *f)
{
	uint8 id[4];
	unsigned buffer = 0;
	int hit;

	if (f->size > 8U || f->as.can.length > 8U ||
	    (f->size != 0U && f->data == NULL) || (f->as.can.remote && f->size != 0U) ||
	    f->as.can.id > (f->as.can.extended ? 0x1fffffffU : 0x7ffU)) {
		return;
	}
	identifier(f, id);
	hit = match(c, 0, id);
	if (hit < 0) {
		buffer = 1;
		hit = match(c, 1, id);
		if (hit < 0) {
			return;
		}
	} else if ((c->reg[CANINTF] & RX0IF) && (c->reg[RXB0] & BUKT)) {
		buffer = 1;
	}
	if (c->reg[CANINTF] & (RX0IF << buffer)) {
		c->reg[EFLG] |= 0x40U << buffer;
		c->reg[CANINTF] |= ERRIF;
	} else {
		store_frame(c, f, buffer, hit, id);
	}
	interrupt(c);
}

/*
 * The bus asks only at a frame's start who receives it. The chip has to see all of it: a controller that begins to
 * listen in the middle first waits for the line to become idle. For the model a frame lasts until it hears of it, so a
 * break after the end and before the arrival loses it too. Without a known start the frame is taken.
 */
static std_bool heard_whole(const Chip *c)
{
	const AthrillDeviceResourceOps *r = c->resources;

	if (r->struct_size < offsetof(AthrillDeviceResourceOps, bus_frame_start) + sizeof(r->bus_frame_start) ||
	    r->bus_frame_start == NULL) {
		return TRUE;
	}
	return r->bus_frame_start(c->context) >= c->listening_since;
}

static void received(void *instance, uint64 now, const AthrillDeviceBusFrame *f)
{
	Chip *c = instance;

	if (mode(c) == SLEEP) {
		wake(c, now);
	} else if (listening(mode(c)) && heard_whole(c)) {
		if (f->as.can.fd) {
			/* The classic controller sees a format error at the FD bit. */
			if (mode(c) == NORMAL && c->reg[REC] != 255U) {
				c->reg[REC]++;
			}
			c->reg[CANINTF] |= MERRF;
			errors(c);
			interrupt(c);
			return;
		}
		if (c->reg[REC] != 0U) {
			c->reg[REC] = c->reg[REC] > 127U ? 127U : c->reg[REC] - 1U;
			errors(c);
			interrupt(c);
		}
		receive(c, f);
	}
}

static int pending(Chip *c)
{
	int best = -1;
	for (int n = 0; n < 3; n++) {
		if ((tx(c, n)[0] & TXREQ) &&
		    (best < 0 || (tx(c, n)[0] & 3U) >= (tx(c, best)[0] & 3U))) {
			best = n;
		}
	}
	return best;
}

static void transmit(Chip *c, uint64 now)
{
	int n = pending(c);
	AthrillDeviceBusFrame frame;
	uint64 clocks;
	uint32 rate;

	if (c->active >= 0 || c->waking) {
		return;
	}
	if (n < 0 || (mode(c) != NORMAL && mode(c) != LOOPBACK)) {
		uint8 requested = c->reg[CANCTRL] & MODE;

		if (requested != mode(c) && requested <= CONFIG) {
			set_mode(c, requested);
		}
	}
	if (n < 0 || (mode(c) != NORMAL && mode(c) != LOOPBACK)) {
		return;
	}
	frame = message(tx(c, n));
	rate = bitrate(c);
	if (rate == 0U) {
		c->reg[CANINTF] |= MERRF;
		return;
	}
	c->active = n;
	c->single_shot = (c->reg[CANCTRL] & OSM) != 0;
	frame.as.can.single_shot = c->single_shot;
	clocks = athrill_clock_at_time_up(c->rate, (AthrillSimTime){athrill_can_frame_ns(&frame, rate, 0)});
	if (mode(c) == NORMAL && c->connected) {
		c->request = c->resources->bus_submit(c->context, now, clocks, &frame);
	} else {
		c->started = TRUE;
		schedule(c, now, clocks);
	}
}

static void complete(Chip *c, uint64 now, AthrillDeviceBusEventKind event)
{
	uint8 *control = tx(c, c->active);

	if (event == ATHRILL_DEVICE_BUS_STARTED) {
		c->started = TRUE;
		return;
	}
	if (event == ATHRILL_DEVICE_BUS_ARBITRATION_LOST) {
		*control |= MLOA;
		if (!c->single_shot) {
			return;
		}
	}
	if (event == ATHRILL_DEVICE_BUS_SENT) {
		*control &= 3U;
		c->reg[CANINTF] |= TX0IF << c->active;
		if (c->reg[TEC] != 0U) {
			c->reg[TEC]--;
		}
	} else if (event == ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED) {
		*control |= TXERR;
		c->reg[CANINTF] |= MERRF;
		/* A passive transmitter missing ACK sees no dominant error flag. */
		if (c->reg[TEC] < 128U) {
			c->reg[TEC] += 8U;
		}
	}
	if (c->single_shot || c->cancelling) {
		*control &= ~TXREQ;
	}
	if (event == ATHRILL_DEVICE_BUS_CANCELLED || (event == ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED && c->giving_up)) {
		*control = (*control & ~TXREQ) | ABTF;
	}
	c->active = -1;
	c->started = FALSE;
	c->cancelling = FALSE;
	c->giving_up = FALSE;
	errors(c);
	transmit(c, now);
	interrupt(c);
}

static void send_event(void *instance, uint64 now, uint64 request, AthrillDeviceBusEventKind event)
{
	Chip *c = instance;

	/* After a reset by SPI another frame can be under way, without the bus */
	if (c->active >= 0 && c->connected && mode(c) == NORMAL && c->request == request) {
		complete(c, now, event);
	}
}

static void abort_tx(Chip *c, unsigned n)
{
	uint8 *control = tx(c, n);

	if (!(*control & TXREQ)) {
		return;
	}
	if (c->active != (int)n) {
		*control = (*control & ~TXREQ) | ABTF;
	} else if (!c->started && !c->cancelling) {
		c->cancelling = TRUE;
		c->resources->bus_cancel(c->context, c->request);
	} else {
		c->giving_up = TRUE;
	}
}

static void request_tx(Chip *c, unsigned n)
{
	uint8 *control = tx(c, n);

	if (!(*control & TXREQ) && !(c->reg[CANCTRL] & ABAT)) {
		*control = (*control & 3U) | TXREQ;
	}
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Chip *c = instance;

	if (c->deadline != ATHRILL_DEVICE_NO_EVENT && now >= c->deadline) {
		c->deadline = ATHRILL_DEVICE_NO_EVENT;
		if (c->waking) {
			c->waking = FALSE;
			c->reg[CANCTRL] = (c->reg[CANCTRL] & ~MODE) | LISTEN;
			set_mode(c, LISTEN);
			interrupt(c);
		} else if (c->active < 0) {
			/* No frame: only in a damaged saved state */
		} else if (mode(c) == LOOPBACK) {
			AthrillDeviceBusFrame frame = message(tx(c, c->active));

			receive(c, &frame);
			complete(c, now, ATHRILL_DEVICE_BUS_SENT);
		} else {
			complete(c, now, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
		}
	}
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = c->deadline == ATHRILL_DEVICE_NO_EVENT ?
		ATHRILL_DEVICE_NO_EVENT : c->deadline - now;
	return 0;
}

static sint32 reset(void *instance)
{
	Chip *c = instance;

	memset(c->reg, 0, sizeof(c->reg));
	c->active = -1;
	c->started = FALSE;
	c->cancelling = FALSE;
	c->giving_up = FALSE;
	c->waking = FALSE;
	c->deadline = ATHRILL_DEVICE_NO_EVENT;
	c->phase = 0;
	c->high = FALSE;
	c->reg[CANCTRL] = CONFIG | 7U;
	c->reg[TXRTSCTRL] = 0x38U;
	set_mode(c, CONFIG);
	interrupt(c);
	return 0;
}

static uint8 status(Chip *c)
{
	uint8 value = c->reg[CANINTF] & 3U;

	for (unsigned n = 0; n < 3; n++) {
		if (tx(c, n)[0] & TXREQ) {
			value |= 4U << (2U * n);
		}
		if (c->reg[CANINTF] & (TX0IF << n)) {
			value |= 8U << (2U * n);
		}
	}
	return value;
}

static uint8 rx_status(const Chip *c)
{
	unsigned flags = c->reg[CANINTF] & 3U;
	const uint8 *b = &c->reg[flags & RX0IF ? RXB0 : RXB1];
	uint8 hit = b[0] & (flags & RX0IF ? 1U : 7U);

	if (flags == 0U) {
		return 0;
	}
	if (flags == RX1IF && hit < 2U) {
		hit += 6U;
	}
	return (flags << 6) | ((b[2] & EXIDE) << 1) | (b[0] & RXRTR) | hit;
}

static uint8 address(uint8 at)
{
	return (at & 15U) >= 14U ? at & 15U : at;
}

static uint8 read_register(const Chip *c, uint8 at)
{
	if (mode(c) != CONFIG && at < 0x28U && (at & 15U) < 12U) {
		return 0;
	}
	return c->reg[address(at)];
}

static void write_control(Chip *c, unsigned n, uint8 value)
{
	uint8 *control = tx(c, n);

	*control = (*control & ~3U) | (value & 3U);
	if (value & TXREQ) {
		request_tx(c, n);
	} else {
		abort_tx(c, n);
	}
}

static void write_register(Chip *c, uint8 at, uint8 value)
{
	at = address(at);
	if (at == CANCTRL) {
		if ((value & MODE) > CONFIG) {
			fprintf(stderr, "INFO: %s: reserved CANCTRL mode 0x%02x\n", c->node->path, value & MODE);
			return;
		}
		c->reg[at] = value;
		if (value & ABAT) {
			for (unsigned n = 0; n < 3; n++) {
				abort_tx(c, n);
			}
		}
	} else if (at == CANINTE || at == CANINTF) {
		c->reg[at] = value;
	} else if (at == EFLG) {
		c->reg[at] = (value & 0xc0U) | (c->reg[at] & 0x3fU);
	} else if (at == BFPCTRL) {
		c->reg[at] = value & 0x3fU;
	} else if (at == TXRTSCTRL && mode(c) == CONFIG) {
		c->reg[at] = 0x38U | (value & 7U);
	} else if (at == RXB0 || at == RXB1) {
		uint8 kept = c->reg[at] & (at == RXB0 ? 9U : 15U);

		c->reg[at] = kept | (value & 0x60U);
		if (at == RXB0 && (value & BUKT)) {
			c->reg[at] |= 6U;
		}
	} else if (at >= 0x30U && at < RXB0) {
		unsigned n = (at >> 4) - 3U;
		unsigned offset = at & 15U;

		if (offset == 0U) {
			write_control(c, n, value);
		} else if (!(tx(c, n)[0] & TXREQ)) {
			if (offset == 2U) {
				value &= 0xebU;
			}
			if (offset == 5U) {
				value &= 0x4fU;
			}
			c->reg[at] = value;
		}
	} else if (mode(c) == CONFIG && (at < 0x28U || (at >= CNF3 && at <= CNF1))) {
		if (at == CNF3) {
			value &= 0xc7U;
		}
		if ((at & 3U) == 1U && at < 0x28U) {
			value &= 0xebU;
		}
		if ((at & 15U) < 12U && at != TEC && at != REC) {
			c->reg[at] = value;
		}
	}
}

static std_bool modifiable(uint8 at)
{
	at = address(at);
	return at == BFPCTRL || at == TXRTSCTRL || at == CANCTRL ||
		(at >= CNF3 && at <= EFLG) || (at >= 0x30U && (at & 15U) == 0U);
}

static void instruction(Chip *c, uint8 command)
{
	c->command = command;
	c->phase = 1;
	if (command == STATUS) {
		c->status = status(c);
	} else if (command == RX_STATUS) {
		c->status = rx_status(c);
	} else if (command >= 0x90U && command <= 0x97U && !(command & 1U)) {
		c->address = RXB0 + 1U + (command & 4U) * 4U + (command & 2U ? 5U : 0U);
	} else if (command >= 0x40U && command <= 0x45U) {
		c->address = 0x31U + (command & 6U) * 8U + (command & 1U ? 5U : 0U);
	} else if ((command & 0xf8U) == 0x80U) {
		for (unsigned n = 0; n < 3; n++) {
			if (command & (1U << n)) {
				request_tx(c, n);
			}
		}
	} else if (command != READ && command != WRITE && command != MODIFY && command != RESET) {
		fprintf(stderr, "INFO: %s: unknown SPI instruction 0x%02x\n", c->node->path, command);
		c->command = 0;
	}
}

static uint8 exchange(void *instance, uint8 byte)
{
	Chip *c = instance;
	uint8 command = c->command;

	if (c->phase == 0U) {
		instruction(c, byte);
		return 0;
	}
	if (command == STATUS || command == RX_STATUS) {
		return c->status;
	}
	if (command == 0U) {
		return 0xffU;
	}
	if (c->phase == 1U && (command == READ || command == WRITE || command == MODIFY)) {
		c->address = byte & 127U;
		c->phase++;
		return 0;
	}
	if (command == MODIFY) {
		if (c->phase == 2U) {
			c->mask = modifiable(c->address) ? byte : 0xffU;
			c->phase++;
		} else if (c->phase == 3U) {
			uint8 old = read_register(c, c->address);

			write_register(c, c->address, (old & ~c->mask) | (byte & c->mask));
			c->phase++;
		}
		return 0;
	}
	if (command == READ || (command & 0xf0U) == 0x90U) {
		uint8 value = read_register(c, c->address);

		c->address = (c->address + 1U) & 127U;
		return value;
	}
	if (command == WRITE || (command & 0xf0U) == 0x40U) {
		write_register(c, c->address, byte);
		c->address = (c->address + 1U) & 127U;
	}
	return 0;
}

static void select_chip(void *instance, std_bool selected)
{
	Chip *c = instance;
	uint64 now;

	if (selected || c->phase == 0U) {
		c->phase = 0;
		return;
	}
	c->phase = 0;
	if (c->command == RESET) {
		if (c->active >= 0 && c->connected && mode(c) == NORMAL) {
			c->resources->bus_cancel(c->context, c->request);
		}
		reset(c);
		return;
	}
	if ((c->command & 0xf0U) == 0x90U) {
		c->reg[CANINTF] &= ~(c->command & 4U ? RX1IF : RX0IF);
	}
	now = c->target_ops->time_now(c->target);
	if (mode(c) == SLEEP && (c->reg[CANINTF] & WAKIF)) {
		wake(c, now);
	}
	transmit(c, now);
	interrupt(c);
}

static const AthrillDeviceSpiPeripheralOps spi = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceSpiPeripheralOps), select_chip, exchange
};

static const AthrillDeviceBusListenerOps listener = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceBusListenerOps), received, send_event
};

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Chip *c = calloc(1, sizeof(*c));

	if (c == NULL) {
		return -1;
	}
	c->target_ops = args->target_ops;
	c->target = args->target;
	c->node = args->node;
	c->rate.hz = c->target_ops->time_frequency_hz(c->target);
	*instance = c;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Chip *c = instance;
	sint32 connected;

	c->resources = args->resources;
	c->context = args->context;
	if (c->resources->struct_size <
	    offsetof(AthrillDeviceResourceOps, bus_cancel) + sizeof(c->resources->bus_cancel) ||
	    c->resources->bus_cancel == NULL) {
		fprintf(stderr, "%s: needs device resources with bus cancellation\n", c->node->path);
		return -1;
	}
	if (c->resources->get_fixed_clock(c->context, 0, &c->oscillator) != 0 ||
	    c->oscillator < 1000000U || c->oscillator > 25000000U || c->rate.hz == 0U) {
		fprintf(stderr, "%s: needs a fixed oscillator in clocks (1 to 25 MHz)\n", c->node->path);
		return -1;
	}
	if (c->resources->get_gpio(c->context, "int-gpios", 0, &c->interrupt) != 0) {
		fprintf(stderr, "%s: needs int-gpios\n", c->node->path);
		return -1;
	}
	connected = c->resources->bus_connect(c->context, ATHRILL_DEVICE_BUS_CAN, &listener, c);
	if (connected < 0) {
		return -1;
	}
	c->connected = connected != 0;
	return 0;
}

static void chip_fields(void *instance, const AthrillStateIo *io)
{
	Chip *c = instance;
	int active;

	ATHRILL_STATE_BOOL(io, c, high);
	ATHRILL_STATE_BYTES(io, c, reg);
	ATHRILL_STATE_U8(io, c, command, UINT8_MAX);
	ATHRILL_STATE_U8(io, c, phase, UINT8_MAX);
	ATHRILL_STATE_U8(io, c, address, 127U);
	ATHRILL_STATE_U8(io, c, mask, UINT8_MAX);
	ATHRILL_STATE_U8(io, c, status, UINT8_MAX);
	active = ATHRILL_STATE_S32(io, c, active);
	if (active < -1 || active > 2) {
		io->refuse(io->context, "no such transmit buffer on the line");
	}
	ATHRILL_STATE_U64(io, c, request);
	ATHRILL_STATE_U64(io, c, deadline);
	ATHRILL_STATE_U64(io, c, listening_since);
	ATHRILL_STATE_BOOL(io, c, started);
	ATHRILL_STATE_BOOL(io, c, cancelling);
	ATHRILL_STATE_BOOL(io, c, giving_up);
	ATHRILL_STATE_BOOL(io, c, single_shot);
	ATHRILL_STATE_BOOL(io, c, waking);
}

static const AthrillDeviceStateOps chip_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "microchip,mcp2515", 2, NULL, chip_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_mcp2515_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "mcp2515", "1", NULL,
	create, free, NULL, &spi, NULL, NULL, connect, reset, tick, NULL, NULL, &chip_state
};
