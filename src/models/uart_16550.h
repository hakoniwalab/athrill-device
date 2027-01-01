/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef UART_16550_H
#define UART_16550_H

#include "athrill_uart_state.h"
#include "gen/uart_16550_fixed.h"
#include "gen/uart_16550_regs.h"

/* The queues as the part has them: how long they are, and when the receiver tells of it. */
typedef struct {
	unsigned depth;
	unsigned levels[4];
} Uart16550FifoConfig;

typedef struct {
	const Uart16550FifoConfig *fifo;
	AthrillUartRx rx;
	AthrillUartTx tx;
	uint16 rx_storage[UART_16550_RX_CAPACITY];
	uint16 tx_storage[UART_16550_TX_CAPACITY];
	AthrillUartLine line;
	Uart16550Regs regs;
	std_bool rx_enabled, tx_enabled, timed_line, cts, empty_interrupt, timeout;
	uint16 divisor;
	uint64 hz, frame_time, timeout_time;
	uint8 shift;
	unsigned oversampling;
	AthrillClockRate rate;
} Uart16550;

/* advance comes before each access. interrupt follows a read, written a write, also of a register around these. */
sint32 uart_16550_connect(Uart16550 *u, const AthrillDeviceConnectArgs *args, const AthrillUartPeers *peers);
sint32 uart_16550_reset(Uart16550 *u);
void uart_16550_state(Uart16550 *u, const AthrillStateIo *io);
void uart_16550_loaded(Uart16550 *u);
void uart_16550_tick(Uart16550 *u, uint64 clock, AthrillDeviceTickResult *result);
void uart_16550_advance(Uart16550 *u, uint64 clock);
uint32 uart_16550_read(Uart16550 *u, uint32 offset);
void uart_16550_write(Uart16550 *u, uint32 offset, uint32 word);
void uart_16550_interrupt(Uart16550 *u);
void uart_16550_written(Uart16550 *u);
void uart_16550_enable(Uart16550 *u, std_bool receiving, std_bool sending);
void uart_16550_set_oversampling(Uart16550 *u, uint32 factor);
void uart_16550_write_low(Uart16550 *u, uint8 data);
void uart_16550_write_high(Uart16550 *u, uint8 data);

#endif
