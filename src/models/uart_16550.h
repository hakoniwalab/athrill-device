/* SPDX-License-Identifier: MIT */
#ifndef UART_16550_H
#define UART_16550_H

#include "athrill_uart_state.h"
#include "gen/uart_16550_fixed.h"
#include "gen/uart_16550_regs.h"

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
	uint64 hz, frame_time, timeout_time;
	unsigned oversampling;
	std_bool rx_enabled, tx_enabled, auto_flow, timed_line;
	AthrillUartNeed console_need;
	void (*dma_request)(void *context, std_bool transmit);
	void *dma_context;

	std_bool cts, empty_interrupt, timeout;
	uint8 shift;
	uint16 divisor;
	AthrillClockRate rate;
} Uart16550;

sint32 uart_16550_connect(Uart16550 *u, const AthrillDeviceConnectArgs *args);
sint32 uart_16550_reset(Uart16550 *u);
void uart_16550_state(Uart16550 *u, const AthrillStateIo *io);
void uart_16550_loaded(Uart16550 *u);
void uart_16550_tick(Uart16550 *u, uint64 clock, AthrillDeviceTickResult *result);

/* Advance before decoding an access. Finish each aligned access after
 * reading or writing the register, including chip-specific registers. */
void uart_16550_advance(Uart16550 *u, uint64 clock);
uint8 uart_16550_read(Uart16550 *u, unsigned reg);
void uart_16550_write(Uart16550 *u, unsigned reg, uint8 value);
void uart_16550_update_irq(Uart16550 *u);
void uart_16550_finish_write(Uart16550 *u);

void uart_16550_enable(Uart16550 *u, std_bool rx, std_bool tx);
void uart_16550_write_divisor(Uart16550 *u, unsigned byte, uint8 value);
void uart_16550_set_oversampling(Uart16550 *u, unsigned factor);

#endif
