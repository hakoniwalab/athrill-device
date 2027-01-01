/* 16550 UART. Only a serial peer or loopback needs a shift clock.
 * SPDX-License-Identifier: MIT
 */
#include "uart_16550.h"

static void dma_event(Uart16550 *u, std_bool transmit)
{
	uint8 fcr = u->regs.fcr;

	if (u->dma_request && uart_16550_fifo_enabled(fcr) && uart_16550_dma_mode(fcr)) {
		u->dma_request(u->dma_context, transmit);
	}
}

static void uart_16550_dma_receive(Uart16550 *u)
{
	dma_event(u, FALSE);
}

static void uart_16550_dma_transmit(Uart16550 *u)
{
	dma_event(u, TRUE);
}

static uint64 uart_16550_next_input(const Uart16550 *u, uint64 clock);

#include "gen/uart_16550_events.h"

/* The expression for the next input needs the full 64-bit clock. */
static uint64 uart_16550_next_input(const Uart16550 *u, uint64 clock)
{
	return clock + uart_16550_frame_clocks(u);
}

void uart_16550_update_irq(Uart16550 *u)
{
	uart_16550_event_interrupt(u);
}

void uart_16550_advance(Uart16550 *u, uint64 clock)
{
	uint64 finished;

	while (uart_model_due(&u->tx, clock, &finished)) {
		uart_16550_event_finish(u, finished);
	}
	uart_16550_event_timeout(u, clock);
}

uint8 uart_16550_read(Uart16550 *u, unsigned reg)
{
	return uart_16550_event_read(u, reg * 4U);
}

void uart_16550_enable(Uart16550 *u, std_bool rx, std_bool tx)
{
	uart_16550_event_enable(u, rx, tx);
}

void uart_16550_set_oversampling(Uart16550 *u, unsigned factor)
{
	u->oversampling = factor;
	uart_16550_event_set_divisor(u);
}

void uart_16550_write_divisor(Uart16550 *u, unsigned byte, uint8 value)
{
	if (byte) {
		uart_16550_event_write_high(u, value);
	} else {
		uart_16550_event_write_low(u, value);
	}
}

void uart_16550_write(Uart16550 *u, unsigned reg, uint8 value)
{
	uint32 offset = reg * 4U;

	if (reg >= UART_16550_SIZE / 4U) {
		return;
	}
	if (offset == UART_16550_MCR && !u->auto_flow) {
		value &= ~UART_16550_MCR_AFE;
	}
	uart_16550_event_write(u, offset, value);
}

void uart_16550_finish_write(Uart16550 *u)
{
	uart_16550_event_written(u);
}

void uart_16550_tick(Uart16550 *u, uint64 clock, AthrillDeviceTickResult *result)
{
	uart_16550_advance(u, clock);
	if (u->console) {
		uart_16550_event_read_console(u, clock);
	}
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	uint64 interval = uart_16550_next_event(u, clock);
	result->next_event_interval = uart_line_earliest(&u->line, TRUE, clock, interval);
}

static std_bool bind_child(Uart16550 *u, const AthrillDeviceConnectArgs *args)
{
	UartLine *line = &u->line;

	if (!uart_line_find_child(args, 0, &line->child_ops, &line->child)) {
		return TRUE;
	}
	if (u->console) {
		const AthrillDeviceUartLineOps *ops = athrill_device_uart_line_ops(line->child_ops);

		if (!ops || !ops->flow.bind) {
			return FALSE;
		}
	}
	return uart_line_bind(line, args, line->child_ops, uart_16550_event_receive, u, uart_16550_event_cts);
}

sint32 uart_16550_connect(Uart16550 *u, const AthrillDeviceConnectArgs *args)
{
	static const Uart16550FifoConfig standard = {16U, {1U, 4U, 8U, 14U}};
	UartLine *line = &u->line;

	if (!u->fifo) {
		u->fifo = &standard;
	}
	line->resources = args->resources;
	line->context = args->context;
	if (!u->hz || (u->console && !line->target_ops->console_write) ||
	    args->resources->get_interrupt(args->context, NULL, 0, &line->irq) != 0) {
		return -1;
	}
	if (!bind_child(u, args)) {
		return -1;
	}
	if (u->console && !uart_line_listen(line, args, 0, uart_16550_event_receive, u)) {
		return -1;
	}
	return 0;
}

sint32 uart_16550_reset(Uart16550 *u)
{
	return uart_16550_event_reset(u);
}

/* What a snapshot holds in another form than the shared parts */
typedef struct {
	uint64 rx_due, next_input;	/* rx_due 0: no timeout waits */
	struct {
		uint32 count;
		uint8 bytes;		/* one at a time */
	} rx, tx;
} Uart16550State;

void uart_16550_state(Uart16550 *u, const AthrillStateIo *io)
{
	UartReceive *rx = &u->rx;
	UartTransmit *tx = &u->tx;
	UartLine *line = &u->line;
	UartTerminal *terminal = &line->terminal;

	if (!rx->timeout_armed) {
		rx->timeout_clock = 0;	/* It is over and has no meaning. */
	}
	Uart16550State saved = {rx->timeout_clock, terminal->next_terminal, {rx->count, 0U}, {tx->tx_count, 0U}};

	ATHRILL_STATE_U64(io, tx, tx_due);
	ATHRILL_STATE_U64(io, &saved, rx_due);
	ATHRILL_STATE_U64(io, terminal, since);
	ATHRILL_STATE_U64(io, &saved, next_input);
	ATHRILL_STATE_BOOL(io, line, cts);
	ATHRILL_STATE_BOOL(io, line, irq_level);
	ATHRILL_STATE_BOOL(io, u, empty_interrupt);
	ATHRILL_STATE_BOOL(io, u, timeout);
	ATHRILL_STATE_BOOL(io, rx, overrun);
	uint8 fcr = uart_16550_regs_state(&u->regs, io);
	ATHRILL_STATE_U8(io, u, shift, UINT8_MAX);
	ATHRILL_STATE_U16(io, u, divisor, UINT16_MAX);
	uart_flow_state(&line->flow, io);

	unsigned most = uart_16550_fifo_enabled(fcr) ? u->fifo->depth : 1U;
	unsigned received = ATHRILL_STATE_U32(io, &saved, rx.count, most);
	unsigned waiting = ATHRILL_STATE_U32(io, &saved, tx.count, most);
	if (io->mode == ATHRILL_STATE_LOAD) {
		rx->timeout_clock = saved.rx_due;
		rx->timeout_armed = saved.rx_due != 0U;
		rx->head = 0;
		rx->count = received;
		terminal->next_terminal = saved.next_input;
		tx->tx_head = 0;
		tx->tx_count = waiting;
	}
	/* Only loading changes a character. */
	for (unsigned i = 0; i < received; i++) {
		uint16 *character = &rx->fifo[(rx->head + i) % UART_MODEL_CAPACITY];
		saved.rx.bytes = (uint8)*character;
		ATHRILL_STATE_U8(io, &saved, rx.bytes, UINT8_MAX);
		*character = saved.rx.bytes;
	}
	for (unsigned i = 0; i < waiting; i++) {
		uint8 *character = &tx->tx[(tx->tx_head + i) % UART_MODEL_CAPACITY];
		saved.tx.bytes = *character;
		ATHRILL_STATE_U8(io, &saved, tx.bytes, UINT8_MAX);
		*character = saved.tx.bytes;
	}
}

void uart_16550_loaded(Uart16550 *u)
{
	u->line.flow.baud = uart_16550_baud(u);
}
