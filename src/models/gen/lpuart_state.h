/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef LPUART_STATE_H
#define LPUART_STATE_H

#include "athrill_device_if.h"

static void lpuart_state_fields(Lpuart *u, const AthrillStateIo *io)
{
	lpuart_regs_state(&u->regs, io);
	athrill_uart_rx_ring_state(&u->rx, io, LPUART_FIFO_WORDS, LPUART_DATA_DATA, LPUART_FIFO_WORDS);
	athrill_uart_quiet_state(&u->quiet, io);
	athrill_uart_tx_words_state(&u->tx, io, LPUART_FIFO_WORDS, LPUART_DATA_DATA, LPUART_FIFO_WORDS);
	athrill_uart_line_times_state(&u->line, io);
	athrill_uart_line_arrivals_state(&u->line, io);
	ATHRILL_STATE_BOOL(io, u, cts);
	athrill_uart_line_irq_state(&u->line, io);
	athrill_uart_line_rts_state(&u->line, io);
}

#endif
