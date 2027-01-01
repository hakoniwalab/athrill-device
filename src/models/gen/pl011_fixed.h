/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef PL011_FIXED_H
#define PL011_FIXED_H

#include "../athrill_uart_common.h"

enum { PL011_RX_CAPACITY = 32U };
enum { PL011_TX_CAPACITY = 32U };

static const AthrillUartFixed pl011_fixed = {
	.rx_capacity = PL011_RX_CAPACITY,
	.tx_capacity = PL011_TX_CAPACITY,
	.loss = ATHRILL_UART_NEXT_CHARACTER,
	.on_the_line = ATHRILL_UART_IN_QUEUE,
	.console = ATHRILL_UART_WRITTEN,
	.chip = ATHRILL_UART_ENDS,
	.bus = ATHRILL_UART_WRITTEN,
	.chip_sends = ATHRILL_UART_AT_ONCE,
	.typed = ATHRILL_UART_AT_ONCE,
	.typed_since = ATHRILL_UART_FIRST_START,
	.input_file = ATHRILL_UART_ONCE,
	.file_poll = 0,
	.interrupt = ATHRILL_UART_ON_CHANGE,
	.dma = FALSE,
	.flow = TRUE,
	.name = "PL011",
	.needs_clock = ATHRILL_UART_OPTIONAL,
	.needs_interrupt = ATHRILL_UART_REQUIRED,
};

#endif
