/* SPDX-License-Identifier: MIT */
#ifndef UART_16550_H
#define UART_16550_H

#include "athrill_clock_rate.h"
#include "uart_flow.h"

typedef struct {
	uint8 bytes[32];
	unsigned head, count;
} Uart16550Fifo;

typedef struct {
	unsigned depth;
	unsigned levels[4];
} Uart16550FifoConfig;

typedef struct {
	const Uart16550FifoConfig *fifo;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	uint64 hz;
	unsigned oversampling;
	std_bool rx_enabled, tx_enabled, auto_flow, console;
	void (*dma_request)(void *context, std_bool transmit);
	void *dma_context;

	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillDeviceIrqLine irq;
	const AthrillDeviceUartPeripheralOps *child_ops;
	const UartFlowOps *flow_ops;
	void *child;
	UartFlow flow;
	AthrillClockRate rate;
	uint64 tx_due, rx_due, since, next_input;
	std_bool cts, irq_level, empty_interrupt, timeout, overrun;
	uint8 ier, fcr, lcr, mcr, msr, scratch, shift;
	uint16 divisor;
	Uart16550Fifo rx, tx;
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
