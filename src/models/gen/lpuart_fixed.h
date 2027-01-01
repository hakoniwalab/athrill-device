/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef LPUART_FIXED_H
#define LPUART_FIXED_H

#include "../athrill_uart_common.h"

enum { LPUART_RX_CAPACITY = 4U };
enum { LPUART_TX_CAPACITY = 4U };

static const AthrillUartFixed lpuart_fixed = {
	.rx_capacity = LPUART_RX_CAPACITY,
	.tx_capacity = LPUART_TX_CAPACITY,
	.loss = ATHRILL_UART_FLAG,
	.on_the_line = ATHRILL_UART_APART,
	.console = ATHRILL_UART_BEGINS,
	.chip = ATHRILL_UART_ENDS,
	.bus = ATHRILL_UART_NEVER,
	.chip_sends = ATHRILL_UART_AT_ONCE,
	.typed = ATHRILL_UART_AT_ONCE,
	.typed_since = ATHRILL_UART_EACH_START,
	.input_file = ATHRILL_UART_NO_FILE,
	.file_poll = 0,
	.interrupt = ATHRILL_UART_AGAIN_WHILE_HIGH,
	.dma = FALSE,
	.flow = TRUE,
	.name = "nxp-lpuart",
	.needs_clock = ATHRILL_UART_REQUIRED,
	.needs_interrupt = ATHRILL_UART_REQUIRED,
};

#endif
