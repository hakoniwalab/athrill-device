/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef UART_16550_FIXED_H
#define UART_16550_FIXED_H

#include "../athrill_uart_common.h"

enum { UART_16550_RX_CAPACITY = 32U };
enum { UART_16550_TX_CAPACITY = 32U };

static const AthrillUartFixed uart_16550_fixed = {
	.rx_capacity = UART_16550_RX_CAPACITY,
	.tx_capacity = UART_16550_TX_CAPACITY,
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
	.interrupt = ATHRILL_UART_ON_CHANGE,
	.dma = FALSE,
	.flow = TRUE,
	.name = "am1808-uart",
	.needs_clock = ATHRILL_UART_REQUIRED,
	.needs_interrupt = ATHRILL_UART_REQUIRED,
};

static const AthrillUartFixed uart_16550_fixed_bcm7271_uart = {
	.rx_capacity = UART_16550_RX_CAPACITY,
	.tx_capacity = UART_16550_TX_CAPACITY,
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
	.interrupt = ATHRILL_UART_ON_CHANGE,
	.dma = FALSE,
	.flow = TRUE,
	.name = "bcm7271-uart",
	.needs_clock = ATHRILL_UART_REQUIRED,
	.needs_interrupt = ATHRILL_UART_REQUIRED,
};

#endif
