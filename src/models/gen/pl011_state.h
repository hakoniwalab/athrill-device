/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef PL011_STATE_H
#define PL011_STATE_H

#include "athrill_device_if.h"

static void pl011_state_fields(Pl011 *u, const AthrillStateIo *io)
{
	athrill_uart_line_irq_state(&u->line, io);
	pl011_regs_state(&u->regs, io);
	athrill_uart_rx_ring_state(&u->rx, io, u->fifo_size, PL011_DR_MASK, PL011_FIFO_MAX);
	athrill_uart_line_terminal_state(&u->line, io);
	athrill_uart_line_input_state(&u->line, io);
	athrill_uart_line_flow_state(&u->line, io);
	ATHRILL_STATE_BOOL(io, u, cts);
	athrill_uart_tx_ring_state(&u->tx, io, u->fifo_size, &u->line);
	athrill_uart_line_bus_state(&u->line, io, pl011_receiver_on(u));
}

#endif
