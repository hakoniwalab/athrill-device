/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef UART_16550_STATE_H
#define UART_16550_STATE_H

#include "athrill_device_if.h"

static uint8 uart_16550_state_fields(Uart16550 *u, const AthrillStateIo *io)
{
	UartTransmit *tx = &u->tx;
	UartLine *line = &u->line;
	UartReceive *rx = &u->rx;

	ATHRILL_STATE_U64(io, tx, tx_due);
	uart_model_wait_state(&u->rx, io);
	uart_line_times_state(&u->line.terminal, io);
	ATHRILL_STATE_BOOL(io, line, cts);
	ATHRILL_STATE_BOOL(io, line, irq_level);
	ATHRILL_STATE_BOOL(io, u, empty_interrupt);
	ATHRILL_STATE_BOOL(io, u, timeout);
	ATHRILL_STATE_BOOL(io, rx, overrun);
	uint8 fcr = uart_16550_regs_state(&u->regs, io);
	ATHRILL_STATE_U8(io, u, shift, UINT8_MAX);
	ATHRILL_STATE_U16(io, u, divisor, UINT16_MAX);
	uart_flow_state(&u->line.flow, io);
	return fcr;
}

#endif
