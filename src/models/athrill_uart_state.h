/* SPDX-License-Identifier: MIT */
#ifndef ATHRILL_UART_STATE_H
#define ATHRILL_UART_STATE_H

#include "athrill_uart_common.h"

/* The byte snapshot keeps a character on the line apart from the waiting
 * characters. The caller saves the masked character in its own field. */
typedef struct {
	uint64 tx_due;
} AthrillUartTxState;

typedef struct {
	std_bool overrun;
} AthrillUartRxState;

typedef struct {
	uint64 since, next_input;
	std_bool irq_level, rts;
} AthrillUartLineState;

static inline void athrill_uart_line_times_state(AthrillUartLine *line, const AthrillStateIo *io)
{
	AthrillUartLineState saved = { .since = line->since, .next_input = line->next_character };
	uint64 since = ATHRILL_STATE_U64(io, &saved, since);
	uint64 next = ATHRILL_STATE_U64(io, &saved, next_input);

	if (io->mode == ATHRILL_STATE_LOAD) {
		line->since = since;
		line->next_character = next;
	}
}

/* For an interrupt driven on changes, only the previous level matters. */
static inline void athrill_uart_line_irq_state(AthrillUartLine *line, const AthrillStateIo *io)
{
	AthrillUartLineState saved = { .irq_level = line->causes != 0U };
	std_bool high = ATHRILL_STATE_BOOL(io, &saved, irq_level);

	if (io->mode == ATHRILL_STATE_LOAD) {
		line->causes = high;
	}
}

static inline void athrill_uart_line_rts_state(AthrillUartLine *line, const AthrillStateIo *io)
{
	AthrillUartLineState saved = { .rts = line->flow.rts };
	std_bool ready = ATHRILL_STATE_BOOL(io, &saved, rts);

	if (io->mode == ATHRILL_STATE_LOAD) {
		line->flow.rts = ready;
	}
}

/* Restore the receiver without starting a new interval for typed characters. */
static inline void athrill_uart_line_loaded(AthrillUartLine *line, std_bool listening)
{
	line->listening = listening;
}

typedef struct {
	uint64 rx_due;
	struct {
		uint32 count;
		uint8 bytes;
	} rx, tx;
} AthrillUartQueueState;

static inline void athrill_uart_tx_due_state(AthrillUartTx *tx, const AthrillStateIo *io)
{
	AthrillUartTxState saved = { tx->sending ? tx->ends_at : 0U };

	uint64 due = ATHRILL_STATE_U64(io, &saved, tx_due);
	if (io->mode == ATHRILL_STATE_LOAD) {
		tx->ends_at = due;
		tx->sending = due != 0U;
	}
}

static inline void athrill_uart_rx_due_state(AthrillUartRx *rx, const AthrillStateIo *io)
{
	AthrillUartQueueState saved = { .rx_due = rx->waiting ? rx->timeout_at : 0U };

	uint64 due = ATHRILL_STATE_U64(io, &saved, rx_due);
	if (io->mode == ATHRILL_STATE_LOAD) {
		rx->timeout_at = due;
		rx->waiting = due != 0U;
	}
}

static inline void athrill_uart_rx_loss_state(AthrillUartRx *rx, const AthrillStateIo *io)
{
	AthrillUartRxState saved = { rx->lost };

	std_bool lost = ATHRILL_STATE_BOOL(io, &saved, overrun);
	if (io->mode == ATHRILL_STATE_LOAD) {
		rx->lost = lost;
	}
}

/* Both counts precede the bytes. A restore starts each ring at zero. */
static inline void athrill_uart_queues_state(AthrillUartRx *rx, AthrillUartTx *tx, const AthrillUartFixed *fixed,
	const AthrillStateIo *io, uint32 most)
{
	AthrillUartQueueState saved = { .rx.count = rx->count, .tx.count = tx->count };
	uint32 received = ATHRILL_STATE_U32(io, &saved, rx.count, most);
	uint32 waiting = ATHRILL_STATE_U32(io, &saved, tx.count, most);
	std_bool loading = io->mode == ATHRILL_STATE_LOAD;

	if (loading) {
		rx->head = 0U;
		rx->count = received;
		tx->head = 0U;
		tx->count = waiting;
	}
	for (uint32 i = 0U; i < received; i++) {
		saved.rx.bytes = loading ? 0U : (uint8)rx->characters[(rx->head + i) % fixed->rx_capacity];
		uint8 byte = ATHRILL_STATE_U8(io, &saved, rx.bytes, UINT8_MAX);
		if (loading) {
			rx->characters[i] = byte;
		}
	}
	for (uint32 i = 0U; i < waiting; i++) {
		saved.tx.bytes = loading ? 0U : (uint8)tx->characters[(tx->head + i) % fixed->tx_capacity];
		uint8 byte = ATHRILL_STATE_U8(io, &saved, tx.bytes, UINT8_MAX);
		if (loading) {
			tx->characters[i] = byte;
		}
	}
}

#endif
