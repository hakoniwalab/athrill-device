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

#include "gen/uart_16550_events.h"

void uart_16550_update_irq(Uart16550 *u)
{
	uart_16550_event_interrupt(u);
}

void uart_16550_advance(Uart16550 *u, uint64 clock)
{
	uart_16550_event_advance(u, clock);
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
	uart_16550_event_read_console(u, clock);
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = uart_16550_event_next_event(u, clock);
}

sint32 uart_16550_connect(Uart16550 *u, const AthrillDeviceConnectArgs *args)
{
	static const Uart16550FifoConfig standard = {16U, {1U, 4U, 8U, 14U}};
	static const AthrillUartEntries entries = { uart_16550_event_receive, uart_16550_event_cts };
	const AthrillUartPeers peers = {
		.console = u->console_need,
		.chip = ATHRILL_UART_OPTIONAL
	};

	u->rx.characters = u->rx_storage;
	u->tx.characters = u->tx_storage;
	if (!u->fifo) {
		u->fifo = &standard;
	}
	return athrill_uart_line_connect(&u->line, args, &peers, &entries, u);
}

sint32 uart_16550_reset(Uart16550 *u)
{
	return uart_16550_event_reset(u);
}

#include "gen/uart_16550_state.h"

void uart_16550_state(Uart16550 *u, const AthrillStateIo *io)
{
	uint8 fcr = uart_16550_state_fields(u, io);
	unsigned most = uart_16550_fifo_enabled(fcr) ? u->fifo->depth : 1U;

	athrill_uart_queues_state(&u->rx, &u->tx, &uart_16550_fixed, io, most);
}

void uart_16550_loaded(Uart16550 *u)
{
	uart_16550_event_loaded(u);
}
