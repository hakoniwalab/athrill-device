/* 16550 UART. Only a serial peer or loopback needs a shift clock.
 * SPDX-License-Identifier: MIT
 */
#include "uart_16550.h"

#include <stddef.h>

enum { FIFO = 1, DMA = 8, LOOP = 16, AUTO_FLOW = 32 };
enum { MODEM = 0, EMPTY = 2, DATA = 4, ERROR = 6, TIMEOUT = 12, IDLE = 1 };

static uint64 now(const Uart16550 *u)
{
	return u->target_ops->time_now(u->target);
}

static unsigned depth(const Uart16550 *u)
{
	return (u->fcr & FIFO) ? u->fifo->depth : 1U;
}

static unsigned trigger(const Uart16550 *u)
{
	return u->fifo->levels[u->fcr >> 6];
}

static void push(const Uart16550 *u, Uart16550Fifo *fifo, uint8 value)
{
	fifo->bytes[(fifo->head + fifo->count) % u->fifo->depth] = value;
	fifo->count++;
}

static uint8 pop(const Uart16550 *u, Uart16550Fifo *fifo)
{
	uint8 value = fifo->bytes[fifo->head];
	fifo->head = (fifo->head + 1U) % u->fifo->depth;
	fifo->count--;
	return value;
}

static unsigned bit_divisor(const Uart16550 *u)
{
	return u->divisor * u->oversampling;
}

static uint64 character_clocks(const Uart16550 *u, unsigned bits)
{
	return athrill_clocks_of_counts_up(u->rate, bits * bit_divisor(u), u->hz);
}

static unsigned frame_bits(const Uart16550 *u)
{
	return 7 + (u->lcr & 3U) + !!(u->lcr & 8U) + !!(u->lcr & 4U);
}

static unsigned interrupt(const Uart16550 *u)
{
	if ((u->ier & 4) && u->overrun) {
		return ERROR;
	}
	if (u->ier & 1) {
		if (u->rx.count >= trigger(u)) {
			return DATA;
		}
		if (u->timeout) {
			return TIMEOUT;
		}
	}
	if ((u->ier & 2) && u->empty_interrupt) {
		return EMPTY;
	}
	if ((u->ier & 8) && (u->msr & 15)) {
		return MODEM;
	}
	return IDLE;
}

void uart_16550_update_irq(Uart16550 *u)
{
	std_bool active = interrupt(u) != IDLE;
	if (active != u->irq_level) {
		u->irq_level = active;
		u->target_ops->irq_set(u->target, u->irq, active);
	}
}

static void dma_event(Uart16550 *u, std_bool transmit)
{
	if (u->dma_request && (u->fcr & (FIFO | DMA)) == (FIFO | DMA)) {
		u->dma_request(u->dma_context, transmit);
	}
}

static void reschedule(Uart16550 *u)
{
	if (u->resources->request_tick) {
		u->resources->request_tick(u->context);
	}
}

/* The smaller trigger levels hold RTS off until empty. */
static void update_rts(Uart16550 *u)
{
	std_bool ready = u->rx_enabled && !(u->mcr & LOOP);
	if (ready && (u->mcr & AUTO_FLOW) && !(u->mcr & 2)) {
		ready = FALSE;
	} else if (ready && (u->mcr & AUTO_FLOW)) {
		unsigned level = trigger(u);
		ready = u->rx.count < level && (u->flow.rts || level == u->fifo->levels[3] || !u->rx.count);
	}
	if (ready != u->flow.rts) {
		u->flow.rts = ready;
		if (u->flow_ops && u->flow_ops->rts_changed) {
			u->flow_ops->rts_changed(u->child);
		}
	}
}

static void update_modem(Uart16550 *u)
{
	uint8 inputs = u->cts ? 0x10 : 0;
	if (u->mcr & LOOP) {
		inputs = ((u->mcr & 1) << 5) | ((u->mcr & 2) << 3) | ((u->mcr & 12) << 4);
	}
	uint8 changed = (inputs ^ u->msr) >> 4;
	if (u->mcr & AUTO_FLOW) {
		changed &= ~1U;
	}
	if (inputs & 0x40) {
		changed &= ~4U;
	}
	u->msr = inputs | (u->msr & 15) | changed;
}

static void restart_timeout(Uart16550 *u, uint64 clock)
{
	u->timeout = FALSE;
	u->rx_due = 0;
	if (u->rx.count && (u->fcr & FIFO) && u->divisor) {
		/* The timeout includes a parity slot even with parity disabled. */
		u->rx_due = clock + character_clocks(u, 4 * (8 + (u->lcr & 3U)));
	}
	reschedule(u);
}

static sint32 receive_byte(Uart16550 *u, uint8 data, uint64 clock)
{
	if (!u->rx_enabled) {
		return -1;
	}
	if (u->rx.count == depth(u)) {
		u->overrun = TRUE;
		uart_16550_update_irq(u);
		return -1;
	}
	push(u, &u->rx, data & (0xffU >> (3 - (u->lcr & 3U))));
	restart_timeout(u, clock);
	update_rts(u);
	uart_16550_update_irq(u);
	if (u->rx.count == trigger(u)) {
		dma_event(u, FALSE);
	}
	return 0;
}

static sint32 receive(void *instance, uint8 data)
{
	Uart16550 *u = instance;
	return (u->mcr & LOOP) ? -1 : receive_byte(u, data, now(u));
}

static void start_tx(Uart16550 *u, uint64 clock)
{
	if (u->tx_due || !u->tx.count || !u->tx_enabled ||
	    ((u->mcr & AUTO_FLOW) && !(u->msr & 0x10))) {
		return;
	}
	std_bool timed = (u->child && !u->console) || (u->mcr & LOOP);
	if (timed && !u->divisor) {
		return;
	}
	u->shift = pop(u, &u->tx) & (0xffU >> (3 - (u->lcr & 3U)));
	if (timed) {
		u->tx_due = clock + character_clocks(u, frame_bits(u));
		reschedule(u);
	} else if (u->console) {
		u->target_ops->console_write(u->target, 0, u->shift);
		/* The console transmits immediately. The peer checks the line baud. */
		if (u->child_ops) {
			u->child_ops->receive_byte(u->child, u->shift);
		}
	}
	if (!u->tx.count) {
		u->empty_interrupt = TRUE;
		uart_16550_update_irq(u);
		dma_event(u, TRUE);
	}
}

static void set_cts(void *instance, std_bool ready)
{
	Uart16550 *u = instance;
	u->cts = ready;
	update_modem(u);
	start_tx(u, now(u));
	uart_16550_update_irq(u);
}

void uart_16550_advance(Uart16550 *u, uint64 clock)
{
	while (u->tx_due && clock >= u->tx_due) {
		uint64 finished = u->tx_due;
		u->tx_due = 0;
		if (u->mcr & LOOP) {
			receive_byte(u, u->shift, finished);
		} else if (u->child_ops) {
			u->child_ops->receive_byte(u->child, u->shift);
		}
		start_tx(u, finished);
	}
	if (u->rx_due && clock >= u->rx_due) {
		u->rx_due = 0;
		u->timeout = TRUE;
		uart_16550_update_irq(u);
		dma_event(u, FALSE);
	}
}

uint8 uart_16550_read(Uart16550 *u, unsigned reg)
{
	if ((u->lcr & 0x80) && reg < 2) {
		return u->divisor >> (reg * 8);
	}
	switch (reg) {
	case 0: {
		if (!u->rx.count) {
			return 0;
		}
		uint8 data = pop(u, &u->rx);
		restart_timeout(u, now(u));
		update_rts(u);
		return data;
	}
	case 1:
		return u->ier;
	case 2: {
		unsigned id = interrupt(u);
		if (id == EMPTY) {
			u->empty_interrupt = FALSE;
		}
		return id | ((u->fcr & FIFO) ? 0xc0 : 0);
	}
	case 3:
		return u->lcr;
	case 4:
		return u->mcr;
	case 5: {
		unsigned status = (u->rx.count != 0) | (u->overrun ? 2U : 0U);
		u->overrun = FALSE;
		if (!u->tx.count) {
			status |= u->tx_due ? 0x20 : 0x60;
		}
		return status;
	}
	case 6: {
		uint8 status = u->msr;
		u->msr &= 0xf0;
		return status;
	}
	case 7:
		return u->scratch;
	default:
		return 0;
	}
}

static void clear_rx(Uart16550 *u)
{
	u->rx.count = 0;
	u->overrun = FALSE;
	u->timeout = FALSE;
	u->rx_due = 0;
}

static void write_fifo(Uart16550 *u, uint8 value)
{
	std_bool changed = (value ^ u->fcr) & FIFO;
	u->fcr = (value & FIFO) ? value & 0xc9 : 0;
	if (changed || (value & 2)) {
		clear_rx(u);
	}
	if ((changed || (value & 4)) && u->tx.count) {
		u->tx.count = 0;
		u->empty_interrupt = TRUE;
	}
}

void uart_16550_enable(Uart16550 *u, std_bool rx, std_bool tx)
{
	std_bool was_rx = u->rx_enabled;
	std_bool was_tx = u->tx_enabled;
	u->rx_enabled = rx;
	u->tx_enabled = tx;
	if (!rx) {
		clear_rx(u);
	} else if (!was_rx) {
		u->since = now(u);
		u->next_input = u->since;
	}
	if (!tx) {
		u->tx.count = 0;
		u->tx_due = 0;
		u->empty_interrupt = FALSE;
	} else if (!was_tx) {
		u->empty_interrupt = TRUE;
		dma_event(u, TRUE);
	}
}

static void update_baud(Uart16550 *u)
{
	u->flow.baud = u->divisor ? (uint32)(u->hz / bit_divisor(u)) : 0;
}

void uart_16550_set_oversampling(Uart16550 *u, unsigned factor)
{
	u->oversampling = factor;
	update_baud(u);
	restart_timeout(u, now(u));
}

void uart_16550_write_divisor(Uart16550 *u, unsigned byte, uint8 value)
{
	unsigned shift = byte * 8;
	u->divisor = (u->divisor & ~(255U << shift)) | (value << shift);
	update_baud(u);
	restart_timeout(u, now(u));
}

void uart_16550_write(Uart16550 *u, unsigned reg, uint8 value)
{
	if ((u->lcr & 0x80) && reg < 2) {
		uart_16550_write_divisor(u, reg, value);
		return;
	}
	switch (reg) {
	case 0:
		if (u->tx_enabled && u->tx.count < depth(u)) {
			u->empty_interrupt = FALSE;
			push(u, &u->tx, value);
		}
		break;
	case 1:
		if ((value & 2) && !(u->ier & 2) && !u->tx.count) {
			u->empty_interrupt = TRUE;
		}
		u->ier = value & 15;
		break;
	case 2:
		write_fifo(u, value);
		break;
	case 3:
		u->lcr = value;
		break;
	case 4:
		u->mcr = value & (u->auto_flow ? 0x3f : 0x1f);
		update_modem(u);
		break;
	case 7:
		u->scratch = value;
		break;
	default:
		break;
	}
}

void uart_16550_finish_write(Uart16550 *u)
{
	update_rts(u);
	start_tx(u, now(u));
	uart_16550_update_irq(u);
	/* A register change can admit a queued console byte. */
	reschedule(u);
}

void uart_16550_tick(Uart16550 *u, uint64 clock, AthrillDeviceTickResult *result)
{
	uart_16550_advance(u, clock);
	const AthrillDeviceTargetOps *ops = u->target_ops;
	uint8 data;
	if (u->console && ops->abi_minor >= 25 && ops->struct_size >= offsetof(AthrillDeviceTargetOps, console_read)
	    + sizeof(ops->console_read) && ops->console_read && u->rx_enabled && !(u->mcr & LOOP) &&
	    u->rx.count < depth(u) && clock >= u->next_input &&
	    ops->console_read(u->target, 0, u->since, &data)) {
		receive_byte(u, data, clock);
		u->next_input = clock + character_clocks(u, frame_bits(u));
	}
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	uint64 due[] = { u->tx_due, u->rx_due, u->next_input };
	for (unsigned i = 0; i < 3; i++) {
		if (due[i] > clock && due[i] - clock < result->next_event_interval) {
			result->next_event_interval = due[i] - clock;
		}
	}
}

sint32 uart_16550_connect(Uart16550 *u, const AthrillDeviceConnectArgs *args)
{
	static const Uart16550FifoConfig standard = {16U, {1U, 4U, 8U, 14U}};
	if (!u->fifo) {
		u->fifo = &standard;
	}
	u->resources = args->resources;
	u->context = args->context;
	if (!u->hz || (u->console && !u->target_ops->console_write) ||
	    args->resources->get_interrupt(args->context, NULL, 0, &u->irq) != 0) {
		return -1;
	}
	if (args->resources->get_uart_peripheral &&
	    args->resources->get_uart_peripheral(args->context, 0, &u->child_ops, &u->child) == 0) {
		const AthrillDeviceUartLineOps *line = athrill_device_uart_line_ops(u->child_ops);
		if ((u->console && (!line || !line->flow.bind)) || !args->resources->uart_listen ||
		    args->resources->uart_listen(args->context, receive, u) != 0) {
			return -1;
		}
		if (u->child_ops->struct_size >= sizeof(UartFlowOps)) {
			u->flow_ops = (const UartFlowOps *)u->child_ops;
			u->flow.controller = u;
			u->flow.set_cts = set_cts;
			if (u->flow_ops->bind) {
				u->flow_ops->bind(u->child, &u->flow);
			}
		}
	}
	if (u->console && (!args->resources->console_listen ||
	    args->resources->console_listen(args->context, 0, receive, u) != 0)) {
		return -1;
	}
	return 0;
}

sint32 uart_16550_reset(Uart16550 *u)
{
	u->rate.hz = u->target_ops->time_frequency_hz(u->target);
	u->ier = 0;
	u->fcr = 0;
	u->lcr = 0;
	u->mcr = 0;
	u->msr = 0;
	u->scratch = 0;
	update_baud(u);
	u->empty_interrupt = FALSE;
	u->cts = FALSE;
	u->tx.count = 0;
	u->tx_due = 0;
	u->next_input = 0;
	clear_rx(u);
	update_rts(u);
	u->irq_level = FALSE;
	u->target_ops->irq_set(u->target, u->irq, FALSE);
	return u->rate.hz ? 0 : -1;
}

void uart_16550_state(Uart16550 *u, const AthrillStateIo *io)
{
	ATHRILL_STATE_U64(io, u, tx_due);
	ATHRILL_STATE_U64(io, u, rx_due);
	ATHRILL_STATE_U64(io, u, since);
	ATHRILL_STATE_U64(io, u, next_input);
	ATHRILL_STATE_BOOL(io, u, cts);
	ATHRILL_STATE_BOOL(io, u, irq_level);
	ATHRILL_STATE_BOOL(io, u, empty_interrupt);
	ATHRILL_STATE_BOOL(io, u, timeout);
	ATHRILL_STATE_BOOL(io, u, overrun);
	ATHRILL_STATE_U8(io, u, ier, 15);
	uint8 fcr = ATHRILL_STATE_U8(io, u, fcr, UINT8_MAX);
	ATHRILL_STATE_U8(io, u, lcr, UINT8_MAX);
	ATHRILL_STATE_U8(io, u, mcr, UINT8_MAX);
	ATHRILL_STATE_U8(io, u, msr, UINT8_MAX);
	ATHRILL_STATE_U8(io, u, scratch, UINT8_MAX);
	ATHRILL_STATE_U8(io, u, shift, UINT8_MAX);
	ATHRILL_STATE_U16(io, u, divisor, UINT16_MAX);
	uart_flow_state(&u->flow, io);

	unsigned limit = (fcr & FIFO) ? u->fifo->depth : 1U;
	unsigned rx = ATHRILL_STATE_U32(io, u, rx.count, limit);
	unsigned tx = ATHRILL_STATE_U32(io, u, tx.count, limit);
	unsigned rx_head = u->rx.head, tx_head = u->tx.head;
	if (io->mode == ATHRILL_STATE_LOAD) {
		u->rx.head = u->tx.head = rx_head = tx_head = 0;
	}
	for (unsigned i = 0; i < rx; i++) {
		ATHRILL_STATE_U8(io, u, rx.bytes[(rx_head + i) % u->fifo->depth], UINT8_MAX);
	}
	for (unsigned i = 0; i < tx; i++) {
		ATHRILL_STATE_U8(io, u, tx.bytes[(tx_head + i) % u->fifo->depth], UINT8_MAX);
	}
}

void uart_16550_loaded(Uart16550 *u)
{
	update_baud(u);
}
