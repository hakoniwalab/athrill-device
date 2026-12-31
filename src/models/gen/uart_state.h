/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef UART_STATE_H
#define UART_STATE_H

#include "athrill_device_if.h"

enum { UART_MODEL_CAPACITY = 32U };

typedef struct UartReceive {
	uint32 head;
	uint32 count;
	uint16 fifo[UART_MODEL_CAPACITY];
	std_bool overrun;
	std_bool timeout_armed;
	uint64 timeout_clock;
} UartReceive;

static inline void uart_model_receive_state(UartReceive *queue, const AthrillStateIo *io, uint32 most, uint32 character_mask)
{
	uint32 head = ATHRILL_STATE_U32(io, queue, head, UART_MODEL_CAPACITY - 1U);
	uint32 count = ATHRILL_STATE_U32(io, queue, count, most);
	for (uint32 i = 0U; i < count; i++) {
		uint16 fifo = ATHRILL_STATE_U16(io, queue, fifo[(head + i) % UART_MODEL_CAPACITY], character_mask);
		if (fifo & ~character_mask) {
			io->refuse(io->context, "invalid receive character");
		}
	}
	ATHRILL_STATE_BOOL(io, queue, overrun);
	ATHRILL_STATE_BOOL(io, queue, timeout_armed);
	ATHRILL_STATE_U64(io, queue, timeout_clock);
}

typedef struct UartTransmit {
	uint32 tx_head;
	uint32 tx_count;
	uint8 tx[UART_MODEL_CAPACITY];
	uint64 tx_due;
} UartTransmit;

typedef struct {
	uint32 tx_count;
	uint64 tx_due;
} UartTransmitState;

static inline UartTransmitState uart_model_transmit_state(UartTransmit *queue, const AthrillStateIo *io, uint32 most)
{
	uint32 tx_head = ATHRILL_STATE_U32(io, queue, tx_head, UART_MODEL_CAPACITY - 1U);
	uint32 tx_count = ATHRILL_STATE_U32(io, queue, tx_count, most);
	uint32 head = tx_head;
	for (uint32 i = 0U; i < tx_count; i++) {
		ATHRILL_STATE_U8(io, queue, tx[(head + i) % UART_MODEL_CAPACITY], UINT8_MAX);
	}
	uint64 tx_due = ATHRILL_STATE_U64(io, queue, tx_due);
	return (UartTransmitState){ tx_count, tx_due };
}

typedef struct UartTerminal {
	std_bool receiver_started;
	uint64 since;
	uint64 next_terminal;
	std_bool terminal_pending;
	uint8 terminal_byte;
} UartTerminal;

static inline void uart_line_terminal_state(UartTerminal *state, const AthrillStateIo *io)
{
	ATHRILL_STATE_BOOL(io, state, receiver_started);
	ATHRILL_STATE_U64(io, state, since);
	ATHRILL_STATE_U64(io, state, next_terminal);
	ATHRILL_STATE_BOOL(io, state, terminal_pending);
	ATHRILL_STATE_U8(io, state, terminal_byte, UINT8_MAX);
}

typedef struct UartTyping {
	std_bool typing;
	uint64 next_character;
	char sent[64];
} UartTyping;

static inline std_bool uart_line_typing_state(UartTyping *state, const AthrillStateIo *io)
{
	std_bool typing = ATHRILL_STATE_BOOL(io, state, typing);
	ATHRILL_STATE_U64(io, state, next_character);
	ATHRILL_STATE_BYTES(io, state, sent);
	return typing;
}

typedef struct UartBus {
	std_bool bus_receiving;
	std_bool bus_warned;
} UartBus;

static inline void uart_line_bus_state(UartBus *state, const AthrillStateIo *io)
{
	ATHRILL_STATE_BOOL(io, state, bus_receiving);
	ATHRILL_STATE_BOOL(io, state, bus_warned);
}

#endif
