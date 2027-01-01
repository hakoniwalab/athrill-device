/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef PL011_STATE_H
#define PL011_STATE_H

#include "athrill_device_if.h"

static void pl011_state_fields(Pl011 *u, const AthrillStateIo *io)
{
	UartLine *line = &u->line;

	ATHRILL_STATE_BOOL(io, line, irq_level);
	pl011_regs_state(&u->regs, io);
	uart_model_receive_state(&u->rx, io, u->fifo_size, PL011_DR_MASK);
	uart_line_terminal_state(&u->line.terminal, io);
	pl011_input_state(&u->line, io);
	uart_line_flow_state(&u->line, io);
	pl011_transmit_state(u, io);
	uart_line_bus_state(&u->line.bus, io);
}

#endif
