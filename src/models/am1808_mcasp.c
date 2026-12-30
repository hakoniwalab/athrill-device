/* SPDX-License-Identifier: MIT
 * 13.7.3, 24.0.21, 24.1
 *
 * The controller's clocks property supplies AUXCLK. athrill,pruss names
 * the interrupt sink. Each UART child supplies athrill,axr = <tx rx> in
 * controller pin order and optionally current-speed in baud (default 2400).
 * A child can change the rate for subsequent bytes through
 * athrill_uart_peer_set_baud using the node of its create arguments.
 */
#include "am1808_serial.h"
#include "athrill_protocol_uart.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
	PFUNC = 0x10, PDIR = 0x14, PDOUT = 0x18, PDIN = 0x1c, PDCLR = 0x20,
	GBLCTL = 0x44, RGBLCTL = 0x60, XGBLCTL = 0xa0, SRCTL = 0x180,
	XBUF = 0x200, RBUF = 0x280, DMA = 0x2000,
	MASK = 4, FORMAT = 8, FRAME = 12, CLOCK = 16, HIGH = 20, TDM = 24,
	INTCTL = 28, STATUS = 32, SLOT = 36,
	RX = 0, TX = 1, PINS = 16, QUEUE = 64
};

typedef struct {
	uint64 start, end;
	uint32 baud;
	uint8 data;
} Character;

typedef struct {
	Mcasp *mcasp;
	const AthrillDeviceUartPeripheralOps *ops;
	void *child;
	AthrillChannel *channel;
	AthrillUartProtocol *protocol;
	Character queue[QUEUE];
	unsigned head, count, rx, tx, sample;
	uint32 baud, receiving_baud;
	uint64 start, due;
	uint8 data;
	std_bool level;
} Peer;

typedef struct {
	uint64 start, edge, due;
	unsigned width, slots, slot, bit, delay, cursor, skipped;
	uint32 divider, active, ready, shift[PINS];
} Stream;

struct Mcasp {
	Am1808Device device;
	Pruss *pruss;
	AthrillDeviceIrqLine irq;
	AthrillClockRate rate;
	uint64 aux, now;
	uint32 registers[0x3000 / 4];
	Stream stream[2];
	Peer peers[PINS / 2];
	unsigned count;
	uint32 pins, warnings;
	std_bool interrupt;
};

static uint32 *bank(Mcasp *m, unsigned direction)
{
	return &m->registers[(direction ? XGBLCTL : RGBLCTL) / 4];
}

static unsigned state(Mcasp *m, unsigned direction)
{
	return (m->registers[GBLCTL / 4] >> (direction * 8)) & 31;
}

static void warn_once(Mcasp *m, unsigned bit, const char *setting)
{
	if (!(m->warnings & bit)) {
		fprintf(stderr, "McASP0 unsupported setting %s\n", setting);
		m->warnings |= bit;
	}
}

/* 24.1.20, 24.1.21, 24.1.32, 24.1.33 */
static uint32 interrupt_sources(uint32 *regs)
{
	uint32 status = regs[STATUS / 4];
	uint32 sources = (status & 0x37) | ((status << 1) & 0x80) | ((status >> 4) & 8);
	return sources & regs[INTCTL / 4];
}

static void interrupt(Mcasp *m)
{
	std_bool active = (interrupt_sources(bank(m, RX)) | interrupt_sources(bank(m, TX))) != 0;
	if (active != m->interrupt) {
		m->interrupt = active;
		if (m->pruss) {
			pruss_mcasp_irq(m->pruss, active);
		}
		m->device.target_ops->irq_set(m->device.target, m->irq, active);
	}
}

/* 24.1.37. The ready bits belong to individual buffers. */
static void ready(Mcasp *m, unsigned direction, uint32 pins)
{
	Stream *s = &m->stream[direction];
	uint32 *status = &bank(m, direction)[STATUS / 4];
	s->ready = pins & s->active;
	if (s->ready) {
		*status |= 32;
	} else {
		*status &= ~48U;
	}
	interrupt(m);
}

/* 24.0.21.3.1. The flag rises only with a transfer. It falls when every
 * buffer is serviced, so a partly serviced set leaves it unchanged. */
static void serviced(Mcasp *m, unsigned direction, unsigned pin)
{
	Stream *s = &m->stream[direction];
	s->ready &= ~(1U << pin);
	if (!s->ready) {
		ready(m, direction, 0);
	}
}

/* 24.0.21.2.1, 24.0.21.3.1. A burst waits until its buffers are serviced:
 * every buffer is accessed, or software clears the data flag. */
static std_bool burst_waits(Mcasp *m, unsigned direction)
{
	return !m->stream[direction].slots && (bank(m, direction)[STATUS / 4] & 32);
}

static uint32 format_word(uint32 word, uint32 format, uint32 mask, unsigned direction)
{
	unsigned rotation = (format & 7) * 4;
	if (direction == RX && rotation) {
		word = (word >> rotation) | (word << (32 - rotation));
	}
	unsigned pad = (format >> 13) & 3;
	uint32 fill = pad == 1 || (pad == 2 && (word & (1U << ((format >> 8) & 31)))) ?
		UINT32_MAX : 0;
	word = (word & mask) | (fill & ~mask);
	if (direction == TX && rotation) {
		word = (word >> rotation) | (word << (32 - rotation));
	}
	return word;
}

static uint64 sample_time(Peer *peer)
{
	return peer->start + athrill_clock_at_units_up(peer->mcasp->rate,
		2 * peer->sample + 1, 2 * peer->receiving_baud);
}

static void drive(Peer *peer, std_bool level)
{
	if (peer->level && !level && peer->due == ATHRILL_DEVICE_NO_EVENT) {
		peer->start = peer->mcasp->now;
		peer->receiving_baud = peer->baud;
		peer->sample = peer->data = 0;
		peer->due = sample_time(peer);
	}
	peer->level = level;
}

static std_bool incoming(Peer *peer, uint64 now)
{
	while (peer->count) {
		Character *frame = &peer->queue[peer->head];
		if (now < frame->start) {
			break;
		}
		if (now < frame->end) {
			unsigned bit = athrill_clock_to_units(peer->mcasp->rate, now - frame->start, frame->baud);
			return bit == 9 || (bit && ((frame->data >> (bit - 1)) & 1));
		}
		peer->head = (peer->head + 1) % QUEUE;
		peer->count--;
	}
	return TRUE;
}

static uint32 pin_data(Mcasp *m)
{
	uint32 outputs = m->registers[PDIR / 4];
	uint32 gpio = m->registers[PFUNC / 4];
	uint32 levels = (m->pins & ~gpio) | (m->registers[PDOUT / 4] & gpio);
	levels = (levels & outputs) | (~outputs & 0xffff);
	for (unsigned i = 0; i < m->count; i++) {
		Peer *peer = &m->peers[i];
		uint32 bit = 1U << peer->rx;
		if (!(outputs & bit) && !incoming(peer, m->now)) {
			levels &= ~bit;
		}
	}
	return levels;
}

static void drive_pins(Mcasp *m)
{
	uint32 levels = pin_data(m);
	for (unsigned i = 0; i < m->count; i++) {
		Peer *peer = &m->peers[i];
		drive(peer, (levels >> peer->tx) & 1);
	}
}

static sint32 queue_byte(void *context, uint8 data, uint64 end)
{
	Peer *peer = context;
	Character *frame = &peer->queue[(peer->head + peer->count) % QUEUE];
	*frame = (Character){ end - athrill_uart_frame_ticks(peer->protocol), end, peer->baud, data };
	peer->count++;
	return 0;
}

static sint32 deliver_byte(void *context, uint8 data, uint64 end)
{
	Peer *peer = context;
	(void)end;
	return peer->ops->receive_byte(peer->child, data);
}

static void sample(Peer *peer)
{
	if ((peer->sample == 0 && peer->level) || peer->sample == 9) {
		peer->due = ATHRILL_DEVICE_NO_EVENT;
		if (peer->sample == 9 && peer->level) {
			uint64 end;
			athrill_uart_send_to_child(peer->protocol, peer->data, peer->start, &end);
		}
		return;
	}
	if (peer->sample && peer->level) {
		peer->data |= 1U << (peer->sample - 1);
	}
	peer->sample++;
	peer->due = sample_time(peer);
}

static void synchronize(Mcasp *m)
{
	uint64 now = m->device.target_ops->time_now(m->device.target);
	if (m->pruss) {
		pruss_sync(m->pruss, now);
		m->now = pruss_time(m->pruss);
	} else {
		mcasp_advance(m, now);
	}
}

static void flush_skipped(Mcasp *m, unsigned direction);

static sint32 send_byte(void *context, uint8 data)
{
	Peer *peer = context;
	Mcasp *m = peer->mcasp;
	synchronize(m);
	incoming(peer, m->now);
	uint64 before = mcasp_deadline(m);
	flush_skipped(m, RX);
	uint64 end;
	if (peer->count == QUEUE || athrill_uart_send_from_child(peer->protocol, data, m->now, &end)) {
		return -1;
	}
	if (mcasp_deadline(m) < before) {
		if (m->pruss) {
			pruss_reschedule(m->pruss);
		} else {
			am1808_reschedule(&m->device);
		}
		if (m->device.target_ops->end_batch) {
			m->device.target_ops->end_batch(m->device.target);
		}
	}
	return 0;
}

sint32 mcasp_baud(void *context, uint32 baud)
{
	Peer *peer = context;
	if (!baud || baud > UINT32_MAX / 2 || baud > peer->mcasp->rate.hz ||
	    athrill_uart_set_baud(peer->protocol, baud)) {
		return -1;
	}
	peer->baud = baud;
	return 0;
}

sint32 mcasp_attach(Mcasp *m, const AthrillDeviceNode *node,
	const AthrillDeviceUartPeripheralOps *ops, void *child,
	sint32 (**receive)(void *, uint8), void **context)
{
	if (m->count == PINS / 2 || !ops->receive_byte) {
		return -1;
	}
	Peer *peer = &m->peers[m->count];
	peer->mcasp = m;
	peer->child = child;
	peer->ops = ops;
	if (node->ops->get_u32(node->context, "athrill,axr", 0, &peer->tx) ||
	    node->ops->get_u32(node->context, "athrill,axr", 1, &peer->rx) ||
	    peer->tx >= PINS || peer->rx >= PINS || peer->tx == peer->rx) {
		return -1;
	}
	for (unsigned i = 0; i < m->count; i++) {
		Peer *other = &m->peers[i];
		if (peer->tx == other->tx || peer->tx == other->rx ||
		    peer->rx == other->tx || peer->rx == other->rx) {
			return -1;
		}
	}
	if (node->ops->get_u32(node->context, "current-speed", 0, &peer->baud)) {
		peer->baud = 2400;
	}
	if (!peer->baud || peer->baud > UINT32_MAX / 2 || peer->baud > m->rate.hz) {
		return -1;
	}
	AthrillChannelConfig config = {
		.peripheral_width = 1, .memory_width = 1, .capacity = 1, .threshold = 1,
		.burst = 1, .directions = ATHRILL_CHANNEL_ALLOW_EXCHANGE
	};
	AthrillUartTiming timing = { m->rate.hz, peer->baud, 8, 1, FALSE };
	if (athrill_channel_create(&config, &peer->channel) ||
	    athrill_uart_protocol_create(peer->channel, &timing, deliver_byte, peer,
		queue_byte, peer, &peer->protocol)) {
		athrill_channel_destroy(peer->channel);
		return -1;
	}
	*receive = send_byte;
	*context = peer;
	m->count++;
	return 0;
}

static uint64 edge_time(const Mcasp *m, const Stream *s, unsigned extra)
{
	return s->start + athrill_clock_at_units_up(m->rate,
		s->edge + 2 * s->divider * extra, m->aux * 2);
}

/* Only the last bit can change a buffer or its ready flag. Keep the first
 * unsampled edge so a new character or a register write can split the run. */
static void schedule_bits(Mcasp *m, unsigned direction)
{
	Stream *s = &m->stream[direction];
	uint32 *regs = bank(m, direction);
	unsigned delay = s->slot ? 0 : s->delay;
	s->skipped = 0;
	s->due = edge_time(m, s, 0);
	if (s->bit < delay || !(regs[TDM / 4] & (1U << s->slot))) {
		return;
	}
	unsigned remaining = s->width + delay - s->bit;
	if (remaining <= 1) {
		return;
	}
	if (direction == RX) {
		if ((m->registers[PDIR / 4] & s->active) ||
		    (s->bit == delay && ((!s->slot && !(regs[STATUS / 4] & 64)) ||
		    !(regs[FORMAT / 4] & 8)))) {
			return;
		}
		for (unsigned i = 0; i < m->count; i++) {
			if (m->peers[i].count) {
				return;
			}
		}
	} else {
		if (s->bit == delay) {
			return;
		}
		uint32 mask = UINT32_MAX >> (32 - remaining);
		if (!(regs[FORMAT / 4] & 0x8000)) {
			mask <<= s->bit - delay;
		}
		uint32 pins = s->active;
		while (pins) {
			unsigned pin = __builtin_ctz(pins);
			pins &= pins - 1;
			uint32 expected = (m->pins & (1U << pin)) ? mask : 0;
			if ((s->shift[pin] & mask) != expected) {
				return;
			}
		}
	}
	s->skipped = remaining - 1;
	s->due = edge_time(m, s, s->skipped);
}

/* TDM keeps its cadence. */
static void schedule_slot(Mcasp *m, unsigned direction)
{
	Stream *s = &m->stream[direction];
	if (s->due != ATHRILL_DEVICE_NO_EVENT || !s->divider || !s->active ||
	    (state(m, direction) & 28) != 28 || burst_waits(m, direction)) {
		return;
	}
	uint64 clock = athrill_clock_to_units(m->rate, m->now - s->start, m->aux * 2);
	if (s->edge <= clock) {
		s->edge = (clock / (2 * s->divider) + 1) * 2 * s->divider;
		if (direction == RX) {
			s->edge -= s->divider;
			if (s->edge <= clock) {
				s->edge += 2 * s->divider;
			}
		}
	}
	schedule_bits(m, direction);
}

static void inactive_pins(Mcasp *m, uint32 pins)
{
	while (pins) {
		unsigned i = __builtin_ctz(pins);
		pins &= pins - 1;
		if ((m->registers[SRCTL / 4 + i] & 12) == 8) {
			m->pins &= ~(1U << i);
		} else {
			m->pins |= 1U << i;
		}
	}
}

static void configure(Mcasp *m, unsigned direction, unsigned previous)
{
	Stream *s = &m->stream[direction];
	uint32 *regs = bank(m, direction);
	unsigned control = state(m, direction);
	uint32 active = 0;
	for (unsigned i = 0; i < PINS; i++) {
		unsigned mode = m->registers[SRCTL / 4 + i] & 3;
		if (mode == (direction == TX ? 1U : 2U)) {
			active |= 1U << i;
		}
	}
	uint32 changed = active ^ s->active;
	uint32 added = active & changed;
	s->active = active;
	if (!(control & 4)) {
		ready(m, direction, 0);
	} else if (!(previous & 4) || added) {
		ready(m, direction, direction == TX ? s->ready | added |
			((previous & 4) ? 0 : active) : 0);
	} else if (s->ready & ~active) {
		ready(m, direction, s->ready);
	}
	if (direction == TX && (control & 8) && !(previous & 8) && s->ready) {
		regs[STATUS / 4] |= 1;
		interrupt(m);
	}
	if ((control & 28) != 28 || !active) {
		s->due = ATHRILL_DEVICE_NO_EVENT;
		s->slot = s->bit = s->cursor = 0;
		s->divider = 0;
		if (direction == TX) {
			inactive_pins(m, active | changed);
		}
		return;
	}
	if (s->divider) {
		schedule_slot(m, direction);
		return;
	}
	uint32 *clock = direction == RX && !(bank(m, TX)[CLOCK / 4] & 64) ? bank(m, TX) : regs;
	unsigned size = (regs[FORMAT / 4] >> 4) & 15;
	unsigned mode = (regs[FRAME / 4] >> 7) & 511;
	unsigned delay = (regs[FORMAT / 4] >> 16) & 3;
	if (size < 3 || !(size & 1) || mode == 1 || mode > 32 || delay == 3 ||
	    (regs[FORMAT / 4] & 0x6000) == 0x6000) {
		warn_once(m, 1, "frame or format");
		return;
	}
	if (!(clock[CLOCK / 4] & 32) || !(clock[HIGH / 4] & 0x8000) ||
	    !(regs[FRAME / 4] & 2)) {
		warn_once(m, 2, "external clock or frame sync");
		return;
	}
	s->width = 2 * (size + 1);
	s->slots = mode;
	s->delay = delay;
	unsigned clock_control = state(m, clock == regs ? direction : TX);
	s->divider = (clock_control & 1) ? (clock[CLOCK / 4] & 31) + 1 : 1;
	if (clock_control & 2) {
		s->divider *= (clock[HIGH / 4] & 4095) + 1;
	}
	s->start = m->now;
	s->edge = 0;
	schedule_slot(m, direction);
}

static void begin_slot(Mcasp *m, unsigned direction)
{
	Stream *s = &m->stream[direction];
	uint32 *regs = bank(m, direction);
	uint32 *status = &regs[STATUS / 4];
	if (!s->slot) {
		*status |= 64;
	}
	if (direction == TX && s->ready) {
		*status |= 1;
	}
	s->cursor = 0;
	for (unsigned i = 0; i < PINS; i++) {
		if (s->active & (1U << i)) {
			s->shift[i] = direction == TX ? format_word(m->registers[XBUF / 4 + i],
				regs[FORMAT / 4], regs[MASK / 4], TX) : 0;
		}
	}
	if (direction == TX) {
		ready(m, TX, s->active);
	}
	interrupt(m);
}

static void finish_slot(Mcasp *m, unsigned direction, std_bool active)
{
	Stream *s = &m->stream[direction];
	uint32 *regs = bank(m, direction);
	if (active && direction == RX) {
		if (s->ready) {
			regs[STATUS / 4] |= 1;
		}
		for (unsigned i = 0; i < PINS; i++) {
			if (s->active & (1U << i)) {
				m->registers[RBUF / 4 + i] = format_word(s->shift[i],
					regs[FORMAT / 4], regs[MASK / 4], RX);
			}
		}
		ready(m, RX, s->active);
	}
	/* 24.0.21.2.1, 24.0.21.6.1. At the frame boundary an unread
	 * receive buffer prevents the next internal sync. The same gap
	 * occurs if a transmitter has exhausted its data. */
	if (!s->slots && active && s->ready) {
		regs[STATUS / 4] |= 2;
	}
	s->bit = 0;
	s->slot++;
	if (s->slot >= s->slots) {
		s->slot = 0;
		if (active && s->ready) {
			regs[STATUS / 4] |= 16;
		}
	}
	s->due = ATHRILL_DEVICE_NO_EVENT;
	schedule_slot(m, direction);
	interrupt(m);
}

static void apply_skipped(Mcasp *m, unsigned direction, unsigned count)
{
	Stream *s = &m->stream[direction];
	if (!count) {
		return;
	}
	if (direction == RX) {
		unsigned delay = s->slot ? 0 : s->delay;
		unsigned start = s->bit - delay;
		if (!start) {
			begin_slot(m, RX);
		}
		if (bank(m, RX)[FORMAT / 4] & 0x8000) {
			start = s->width - start - count;
		}
		uint32 mask = (UINT32_MAX >> (32 - count)) << start;
		uint32 pins = s->active;
		while (pins) {
			unsigned pin = __builtin_ctz(pins);
			pins &= pins - 1;
			s->shift[pin] |= mask;
		}
	}
	s->edge += 2 * s->divider * count;
	s->bit += count;
	s->skipped -= count;
}

static void flush_skipped(Mcasp *m, unsigned direction)
{
	Stream *s = &m->stream[direction];
	if (!s->skipped) {
		return;
	}
	uint64 clock = athrill_clock_to_units(m->rate, m->now - s->start, m->aux * 2);
	if (clock >= s->edge) {
		unsigned count = (clock - s->edge) / (2 * s->divider) + 1;
		apply_skipped(m, direction, count < s->skipped ? count : s->skipped);
	}
	s->skipped = 0;
	s->due = edge_time(m, s, 0);
}

static void shift_bit(Mcasp *m, unsigned direction)
{
	Stream *s = &m->stream[direction];
	apply_skipped(m, direction, s->skipped);
	uint32 *regs = bank(m, direction);
	std_bool active = (regs[TDM / 4] >> s->slot) & 1;
	unsigned delay = s->slot ? 0 : s->delay;
	if (s->bit == delay && active) {
		begin_slot(m, direction);
	}
	if (s->bit >= delay && active) {
		unsigned bit = s->bit - delay;
		if (regs[FORMAT / 4] & 0x8000) {
			bit = s->width - 1 - bit;
		}
		uint32 levels = direction == RX ? pin_data(m) : 0;
		uint32 pins = s->active;
		while (pins) {
			unsigned i = __builtin_ctz(pins);
			pins &= pins - 1;
			if (direction == TX) {
				levels |= ((s->shift[i] >> bit) & 1) << i;
			} else {
				s->shift[i] |= ((levels >> i) & 1) << bit;
			}
		}
		if (direction == TX) {
			m->pins = (m->pins & ~s->active) | levels;
			drive_pins(m);
		}
	} else if (direction == TX) {
		inactive_pins(m, s->active);
		drive_pins(m);
	}
	s->bit++;
	s->edge += 2 * s->divider;
	if (s->bit == s->width + delay) {
		finish_slot(m, direction, active);
	} else {
		schedule_bits(m, direction);
	}
}

uint64 mcasp_deadline(const Mcasp *m)
{
	uint64 next = m->stream[RX].due;
	if (m->stream[TX].due < next) {
		next = m->stream[TX].due;
	}
	for (unsigned i = 0; i < m->count; i++) {
		if (m->peers[i].due < next) {
			next = m->peers[i].due;
		}
	}
	return next;
}

void mcasp_advance(Mcasp *m, uint64 now)
{
	uint64 due;
	while ((due = mcasp_deadline(m)) <= now) {
		m->now = due;
		for (unsigned i = 0; i < m->count; i++) {
			if (m->peers[i].due == due) {
				sample(&m->peers[i]);
			}
		}
		for (unsigned i = 0; i < 2; i++) {
			if (m->stream[i].due == due) {
				shift_bit(m, i);
			}
		}
	}
	m->now = now;
}

void mcasp_link(Mcasp *m, Pruss *pruss)
{
	m->pruss = pruss;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Mcasp *m = instance;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	if (m->pruss) {
		result->contract = ATHRILL_DEVICE_TICK_NONE;
		return 0;
	}
	mcasp_advance(m, now);
	uint64 next = mcasp_deadline(m);
	result->next_event_interval = next == ATHRILL_DEVICE_NO_EVENT ? next : next - now;
	return 0;
}

/* 24.1. The DMA port walks the active serializers in pin order. */
static unsigned buffer(Mcasp *m, unsigned offset, unsigned direction)
{
	Stream *s = &m->stream[direction];
	unsigned base = direction == TX ? XBUF : RBUF;
	std_bool dma = offset == DMA;
	if (dma == ((bank(m, direction)[FORMAT / 4] & 8) != 0)) {
		return PINS;
	}
	if (!dma) {
		return (offset - base) / 4;
	}
	while (s->cursor < PINS && !(s->active & (1U << s->cursor))) {
		s->cursor++;
	}
	if (s->cursor == PINS) {
		bank(m, direction)[STATUS / 4] |= 128;
		interrupt(m);
		return PINS;
	}
	return s->cursor++;
}

static uint32 read_word(Mcasp *m, unsigned offset)
{
	if (offset == PDIN) {
		return pin_data(m);
	}
	if (offset == RGBLCTL || offset == XGBLCTL) {
		offset = GBLCTL;
	}
	if (offset == 0x80 || offset == 0xc0) {
		unsigned direction = offset == 0xc0;
		uint32 value = m->registers[offset / 4];
		return value | ((value & 0x87) ? 256 : 0) |
			((m->stream[direction].slot & 1) ? 0 : 8);
	}
	if (offset == 0x84 || offset == 0xc4) {
		return m->stream[offset == 0xc4].slot;
	}
	if (offset >= SRCTL && offset < SRCTL + 64) {
		unsigned pin = (offset - SRCTL) / 4;
		return m->registers[offset / 4] |
			(((m->stream[TX].ready >> pin) & 1) << 4) |
			(((m->stream[RX].ready >> pin) & 1) << 5);
	}
	if (offset == DMA || (offset >= RBUF && offset < RBUF + 64)) {
		unsigned pin = buffer(m, offset, RX);
		if (pin >= PINS) {
			return 0;
		}
		serviced(m, RX, pin);
		schedule_slot(m, RX);
		return m->registers[RBUF / 4 + pin];
	}
	return m->registers[offset / 4];
}

static void write_word(Mcasp *m, unsigned offset, uint32 value, uint32 mask)
{
	if (offset == 0x80 && (value & mask & 64)) {
		flush_skipped(m, RX);
	} else if (offset < SRCTL + 64 && offset != 0x80 && offset != 0xc0) {
		flush_skipped(m, RX);
		flush_skipped(m, TX);
	}
	uint32 *reg = &m->registers[offset / 4];
	if (offset == GBLCTL || offset == RGBLCTL || offset == XGBLCTL) {
		unsigned rx = state(m, RX);
		unsigned tx = state(m, TX);
		uint32 *control = &m->registers[GBLCTL / 4];
		mask &= offset == GBLCTL ? 0x1f1f : (offset == RGBLCTL ? 31 : 0x1f00);
		*control = (*control & ~mask) | (value & mask);
		configure(m, RX, rx);
		configure(m, TX, tx);
		drive_pins(m);
	} else if (offset == 0x80 || offset == 0xc0) {
		*reg &= ~(mask & value & 0xf7);
		interrupt(m);
		schedule_slot(m, offset == 0xc0);
	} else if (offset == 0x84 || offset == 0xc4) {
		return;
	} else if (offset == DMA || (offset >= XBUF && offset < XBUF + 64)) {
		unsigned pin = buffer(m, offset, TX);
		if (pin < PINS) {
			reg = &m->registers[XBUF / 4 + pin];
			*reg = (*reg & ~mask) | (value & mask);
			serviced(m, TX, pin);
			schedule_slot(m, TX);
		}
	} else if (offset >= SRCTL && offset < SRCTL + 64) {
		*reg = ((*reg & ~mask) | (value & mask)) & 15;
		if ((*reg & 3) == 3 || (*reg & 12) == 4) {
			warn_once(m, 4, "serializer mode");
		}
		configure(m, RX, state(m, RX));
		configure(m, TX, state(m, TX));
		if (!(*reg & 3)) {
			inactive_pins(m, 1U << ((offset - SRCTL) / 4));
		}
		drive_pins(m);
	} else if (offset == PDIN || offset == PDCLR) {
		if (offset == PDIN) {
			m->registers[PDOUT / 4] |= value & mask;
		} else {
			m->registers[PDOUT / 4] &= ~(value & mask);
		}
		drive_pins(m);
	} else {
		*reg = (*reg & ~mask) | (value & mask);
		if (offset == PDOUT || offset == PDIR || offset == PFUNC) {
			drive_pins(m);
		} else if (offset == 0x7c || offset == 0xbc) {
			interrupt(m);
		} else if (*reg && (offset == 0x48 || offset == 0x4c || offset == 0x50 ||
			   offset == 0x1000 || offset == 0x1008)) {
			warn_once(m, 8, "mute, loopback, DIT or FIFO");
		}
	}
}

std_bool mcasp_transfer(Mcasp *m, uint32 address, uint8 *bytes, unsigned size,
	std_bool load)
{
	if (address - m->device.base >= 0x3000) {
		return FALSE;
	}
	unsigned offset = (address - m->device.base) & ~3U;
	if (m->device.target_ops->end_batch) {
		m->device.target_ops->end_batch(m->device.target);
	}
	m->now = pruss_time(m->pruss);
	if (load) {
		uint32 value = read_word(m, offset);
		if (size != 4) {
			value = am1808_extract(value, address, size);
		}
		memcpy(bytes, &value, size);
	} else {
		uint32 value = 0;
		memcpy(&value, bytes, size);
		if (size == 4) {
			write_word(m, offset, value, UINT32_MAX);
		} else {
			write_word(m, offset, am1808_merge(0, address, size, value),
				am1808_merge(0, address, size, UINT32_MAX));
		}
	}
	return TRUE;
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Mcasp *m = instance;
	if (!am1808_access(&m->device, address, size, 0x3000)) {
		return -1;
	}
	synchronize(m);
	unsigned offset = (address - m->device.base) & ~3U;
	uint64 before = mcasp_deadline(m);
	*value = am1808_extract(read_word(m, offset), address, size);
	if (mcasp_deadline(m) < before) {
		if (m->pruss) {
			pruss_reschedule(m->pruss);
		} else {
			am1808_reschedule(&m->device);
		}
	}
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Mcasp *m = instance;
	if (!am1808_access(&m->device, address, size, 0x3000)) {
		return -1;
	}
	synchronize(m);
	write_word(m, (address - m->device.base) & ~3U, am1808_merge(0, address, size, value),
		am1808_merge(0, address, size, UINT32_MAX));
	if (m->pruss) {
		pruss_reschedule(m->pruss);
	} else {
		am1808_reschedule(&m->device);
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Mcasp *m = calloc(1, sizeof(*m));
	if (!m || am1808_init(&m->device, args, 0x3000) || !args->target_ops->time_now ||
	    !args->target_ops->time_frequency_hz || !args->target_ops->irq_set) {
		free(m);
		return -1;
	}
	m->rate.hz = args->target_ops->time_frequency_hz(args->target);
	*instance = m;
	return 0;
}

static void destroy(void *instance)
{
	Mcasp *m = instance;
	for (unsigned i = 0; i < m->count; i++) {
		athrill_uart_protocol_destroy(m->peers[i].protocol);
		athrill_channel_destroy(m->peers[i].channel);
	}
	free(m);
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Mcasp *m = instance;
	am1808_connect(&m->device, args);
	m->aux = am1808_frequency(&m->device);
	if (!m->aux || !m->rate.hz || args->resources->get_interrupt(args->context, NULL, 0, &m->irq)) {
		return -1;
	}
	return 0;
}

static sint32 reset(void *instance)
{
	Mcasp *m = instance;
	m->now = 0;
	m->pins = 0xffff;
	memset(m->registers, 0, sizeof(m->registers));
	memset(m->stream, 0, sizeof(m->stream));
	m->stream[RX].due = m->stream[TX].due = ATHRILL_DEVICE_NO_EVENT;
	interrupt(m);
	for (unsigned i = 0; i < m->count; i++) {
		Peer *peer = &m->peers[i];
		peer->level = TRUE;
		peer->due = ATHRILL_DEVICE_NO_EVENT;
		peer->head = peer->count = 0;
		athrill_uart_close(peer->protocol, 0);
		if (athrill_uart_open(peer->protocol, 0)) {
			return -1;
		}
	}
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), read_mmio, write_mmio
};

static void stream_state(Mcasp *m, unsigned d, const AthrillStateIo *io)
{
	ATHRILL_STATE_U64(io, m, stream[d].start);
	ATHRILL_STATE_U64(io, m, stream[d].edge);
	uint64 due = ATHRILL_STATE_U64(io, m, stream[d].due);
	unsigned width = ATHRILL_STATE_U32(io, m, stream[d].width, 32);
	unsigned slots = ATHRILL_STATE_U32(io, m, stream[d].slots, 32);
	unsigned slot = ATHRILL_STATE_U32(io, m, stream[d].slot, slots ? slots - 1 : 0);
	unsigned bit = ATHRILL_STATE_U32(io, m, stream[d].bit, 33);
	unsigned delay = ATHRILL_STATE_U32(io, m, stream[d].delay, 2);
	ATHRILL_STATE_U32(io, m, stream[d].cursor, PINS);
	unsigned skipped = ATHRILL_STATE_U32(io, m, stream[d].skipped, 31);
	unsigned divider = ATHRILL_STATE_U32(io, m, stream[d].divider, 32 * 4096);
	ATHRILL_STATE_U32(io, m, stream[d].active, 0xffff);
	ATHRILL_STATE_U32(io, m, stream[d].ready, 0xffff);
	for (unsigned i = 0; i < PINS; i++) {
		ATHRILL_STATE_U32(io, m, stream[d].shift[i], UINT32_MAX);
	}

	/* The next edge first applies the skipped bits, then shifts one bit. */
	if (slot) {
		delay = 0;
	}
	if (((due != ATHRILL_DEVICE_NO_EVENT || skipped) && !divider) || (divider && !width) ||
	    ((divider || skipped) && bit + skipped >= width + delay) ||
	    (skipped && bit < delay)) {
		io->refuse(io->context, "invalid McASP bit position");
	}
}

static void peer_state(Mcasp *m, unsigned p, const AthrillStateIo *io)
{
	Peer *peer = &m->peers[p];
	uint32 limit = m->rate.hz < UINT32_MAX / 2 ? (uint32)m->rate.hz : UINT32_MAX / 2;
	unsigned count = ATHRILL_STATE_U32(io, m, peers[p].count, QUEUE);
	if (io->mode == ATHRILL_STATE_LOAD) {
		peer->head = 0;
	}
	for (unsigned i = 0; i < count; i++) {
		unsigned j = (peer->head + i) % QUEUE;
		uint64 start = ATHRILL_STATE_U64(io, m, peers[p].queue[j].start);
		uint64 end = ATHRILL_STATE_U64(io, m, peers[p].queue[j].end);
		uint32 baud = ATHRILL_STATE_U32(io, m, peers[p].queue[j].baud, limit);
		ATHRILL_STATE_U8(io, m, peers[p].queue[j].data, UINT8_MAX);
		if (!baud || end <= start || end - start > athrill_clocks_of_counts_up(m->rate, 10, baud)) {
			io->refuse(io->context, "invalid McASP character");
		}
	}
	ATHRILL_STATE_U32(io, m, peers[p].sample, 9);
	uint32 baud = ATHRILL_STATE_U32(io, m, peers[p].baud, limit);
	uint32 receiving = ATHRILL_STATE_U32(io, m, peers[p].receiving_baud, limit);
	ATHRILL_STATE_U64(io, m, peers[p].start);
	uint64 due = ATHRILL_STATE_U64(io, m, peers[p].due);
	ATHRILL_STATE_U8(io, m, peers[p].data, UINT8_MAX);
	ATHRILL_STATE_BOOL(io, m, peers[p].level);
	if (!baud || (!receiving && due != ATHRILL_DEVICE_NO_EVENT)) {
		io->refuse(io->context, "zero McASP baud");
	}
	athrill_channel_state(peer->channel, io);
	/* The protocol sets the duration, the peer sets the bit positions. */
	if (athrill_uart_protocol_state(peer->protocol, io) != baud) {
		io->refuse(io->context, "inconsistent McASP baud");
	}
}

static void mcasp_fields(void *instance, const AthrillStateIo *io)
{
	Mcasp *m = instance;
	ATHRILL_STATE_U64(io, m, now);
	for (unsigned i = 0; i < sizeof(m->registers) / sizeof(m->registers[0]); i++) {
		ATHRILL_STATE_U32(io, m, registers[i], UINT32_MAX);
	}
	ATHRILL_STATE_U32(io, m, pins, 0xffff);
	ATHRILL_STATE_U32(io, m, warnings, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, m, interrupt);
	for (unsigned d = 0; d < 2; d++) {
		stream_state(m, d, io);
	}
	for (unsigned p = 0; p < m->count; p++) {
		peer_state(m, p, io);
	}
}

static void mcasp_loaded(void *instance)
{
	Mcasp *m = instance;
	for (unsigned p = 0; p < m->count; p++) {
		athrill_channel_loaded(m->peers[p].channel);
		athrill_uart_protocol_loaded(m->peers[p].protocol);
	}
}

static const AthrillDeviceStateOps mcasp_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "ti,am1808-mcasp", 1, NULL, mcasp_fields, mcasp_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_am1808_mcasp_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "am1808-mcasp", "1", NULL,
	create, destroy, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &mcasp_state
};
