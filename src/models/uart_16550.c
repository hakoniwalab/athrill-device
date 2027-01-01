/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * 16550 UART. Only a serial peer or loopback needs a shift clock.
 */
#include "uart_16550.h"

#include "gen/uart_16550_events.h"
#include "gen/uart_16550_state.h"

sint32 uart_16550_connect(Uart16550 *u, const AthrillDeviceConnectArgs *args, const AthrillUartPeers *peers)
{
	static const AthrillUartEntries entries = { uart_16550_event_receive, uart_16550_event_cts };

	u->rx.characters = u->rx_storage;
	u->tx.characters = u->tx_storage;
	return athrill_uart_line_connect(&u->line, args, peers, &entries, u);
}

sint32 uart_16550_reset(Uart16550 *u)
{
	return uart_16550_event_reset(u);
}

void uart_16550_state(Uart16550 *u, const AthrillStateIo *io)
{
	uint32 fcr = uart_16550_state_fields(u, io);
	uint32 most = uart_16550_fifo_enabled(fcr) ? u->fifo->depth : 1U;

	athrill_uart_queues_state(&u->rx, &u->tx, &uart_16550_fixed, io, most);
}

void uart_16550_loaded(Uart16550 *u)
{
	uart_16550_event_loaded(u);
}

void uart_16550_tick(Uart16550 *u, uint64 clock, AthrillDeviceTickResult *result)
{
	uart_16550_event_advance(u, clock);
	uart_16550_event_read_console(u, clock);
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = uart_16550_event_next_event(u, clock);
}

void uart_16550_advance(Uart16550 *u, uint64 clock)
{
	uart_16550_event_advance(u, clock);
}

uint32 uart_16550_read(Uart16550 *u, uint32 offset)
{
	return uart_16550_event_read(u, offset);
}

void uart_16550_write(Uart16550 *u, uint32 offset, uint32 word)
{
	uart_16550_event_write(u, offset, word);
}

void uart_16550_interrupt(Uart16550 *u)
{
	uart_16550_event_interrupt(u);
}

void uart_16550_written(Uart16550 *u)
{
	uart_16550_event_written(u);
}

void uart_16550_enable(Uart16550 *u, std_bool receiving, std_bool sending)
{
	uart_16550_event_enable(u, receiving, sending);
}

void uart_16550_set_oversampling(Uart16550 *u, uint32 factor)
{
	uart_16550_event_set_oversampling(u, factor);
}

void uart_16550_write_low(Uart16550 *u, uint8 data)
{
	uart_16550_event_write_low(u, data);
}

void uart_16550_write_high(Uart16550 *u, uint8 data)
{
	uart_16550_event_write_high(u, data);
}
