/* SPDX-License-Identifier: MIT */
#ifndef ATHRILL_UART_STATE_H
#define ATHRILL_UART_STATE_H

#include "athrill_uart_common.h"
#include "input_file.h"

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
	AthrillUartLineState saved = { .since = line->since, .next_input = line->next_key };
	uint64 since = ATHRILL_STATE_U64(io, &saved, since);
	uint64 next = ATHRILL_STATE_U64(io, &saved, next_input);

	if (io->mode == ATHRILL_STATE_LOAD) {
		line->since = since;
		line->next_key = next;
	}
}

/* For a chip that sends in turn: the character on the line, and those that wait behind it, the oldest first. */
typedef struct {
	uint64 arrival_end;
	uint8 arrival;
	uint32 waiting_count;
	uint8 waiting;
} AthrillUartArrivalsState;

static inline void athrill_uart_line_arrivals_state(AthrillUartLine *line, const AthrillStateIo *io)
{
	AthrillUartWaiting *waiting = &line->from_chip;
	AthrillUartArrivalsState saved = {
		.arrival_end = line->arriving ? line->ends_at : 0U, .arrival = line->arriving ? line->on_line : 0U,
		.waiting_count = waiting->count
	};
	uint64 due = ATHRILL_STATE_U64(io, &saved, arrival_end);
	uint8 arrival = ATHRILL_STATE_U8(io, &saved, arrival, UINT8_MAX);
	uint32 count = ATHRILL_STATE_U32(io, &saved, waiting_count, sizeof(waiting->characters));
	uint32 head = waiting->head;

	if (!due && (arrival || count)) {
		io->refuse(io->context, "Nothing waits behind a free line");
	}
	if (io->mode == ATHRILL_STATE_LOAD) {
		line->arriving = due != 0U;
		line->ends_at = due;
		line->on_line = arrival;
		waiting->head = head = 0U;
		waiting->count = count;
	}
	for (uint32 n = 0; n < count; n++) {
		uint32 at = (head + n) % (uint32)sizeof(waiting->characters);

		saved.waiting = n < waiting->count ? waiting->characters[at] : 0U;
		uint8 value = ATHRILL_STATE_U8(io, &saved, waiting, UINT8_MAX);
		if (io->mode == ATHRILL_STATE_LOAD) {
			waiting->characters[at] = value;
		}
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
	if (!line->bus) {		/* with a bus the state says it */
		line->listening = listening;
	}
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

/* A ring with its position and the words in the order they will be read. */
typedef struct {
	uint32 head;
	uint32 count;
	uint16 fifo;
	std_bool overrun;
	std_bool timeout_armed;
	uint64 timeout_clock;
} AthrillUartReceiveState;

static inline void athrill_uart_rx_ring_state(AthrillUartRx *rx, const AthrillStateIo *io, uint32 most,
	uint32 character_mask, uint32 capacity)
{
	AthrillUartReceiveState saved = {
		.head = rx->head, .count = rx->count, .overrun = rx->lost,
		.timeout_armed = rx->waiting, .timeout_clock = rx->timeout_at
	};
	uint32 head = ATHRILL_STATE_U32(io, &saved, head, capacity - 1U);
	uint32 count = ATHRILL_STATE_U32(io, &saved, count, most);
	std_bool loading = io->mode == ATHRILL_STATE_LOAD;

	for (uint32 i = 0U; i < count; i++) {
		uint32 slot = (head + i) % capacity;
		saved.fifo = loading ? 0U : rx->characters[slot];
		uint16 word = ATHRILL_STATE_U16(io, &saved, fifo, character_mask);

		if (word & ~character_mask) {
			io->refuse(io->context, "invalid receive character");
		}
		if (loading) {
			rx->characters[slot] = word;
		}
	}
	ATHRILL_STATE_BOOL(io, &saved, overrun);
	ATHRILL_STATE_BOOL(io, &saved, timeout_armed);
	ATHRILL_STATE_U64(io, &saved, timeout_clock);
	if (loading) {
		rx->head = head;
		rx->count = count;
		rx->lost = saved.overrun;
		rx->waiting = saved.timeout_armed;
		rx->timeout_at = saved.timeout_clock;
	}
}

typedef struct {
	std_bool receiver_started;
	uint64 since;
	uint64 next_terminal;
	std_bool terminal_pending;
	uint8 terminal_byte;
} AthrillUartTerminalState;

static inline void athrill_uart_line_terminal_state(AthrillUartLine *line, const AthrillStateIo *io)
{
	AthrillUartTerminalState saved = { line->started, line->since, line->next_key, line->held, line->key };

	ATHRILL_STATE_BOOL(io, &saved, receiver_started);
	ATHRILL_STATE_U64(io, &saved, since);
	ATHRILL_STATE_U64(io, &saved, next_terminal);
	ATHRILL_STATE_BOOL(io, &saved, terminal_pending);
	ATHRILL_STATE_U8(io, &saved, terminal_byte, UINT8_MAX);
	if (io->mode == ATHRILL_STATE_LOAD) {
		line->started = saved.receiver_started;
		line->since = saved.since;
		line->next_key = saved.next_terminal;
		line->held = saved.terminal_pending;
		line->key = saved.terminal_byte;
	}
}

typedef struct {
	std_bool reading;
	uint64 position;
	uint64 beginning;
	std_bool typing;
	uint64 next_character;
	uint8 sent[64];
} AthrillUartInputState;

static inline void athrill_uart_line_input_state(AthrillUartLine *line, const AthrillStateIo *io)
{
	AthrillUartInputState saved = {
		.reading = line->file != NULL,
		.position = line->file ? (uint64)ftell(line->file) : 0U,
		.typing = line->file && !line->waiting_prompt,
		.next_character = line->next_character
	};
	memcpy(saved.sent, line->sent, sizeof(saved.sent));
	std_bool reading = ATHRILL_STATE_BOOL(io, &saved, reading);
	uint64 position = ATHRILL_STATE_U64(io, &saved, position);
	uint64 mine = input_file_beginning(reading ? line->file : NULL, position);

	saved.beginning = mine;
	if (ATHRILL_STATE_U64(io, &saved, beginning) != mine) {
		(void)snprintf(line->input_error, sizeof(line->input_error),
			"DEVICE_CONFIG_%s_RX_FILE: what was read of it has to be the same, the rest can differ",
			line->fixed->name);
		io->refuse(io->context, line->input_error);
	}
	if (reading && !line->file) {
		(void)snprintf(line->input_error, sizeof(line->input_error),
			"DEVICE_CONFIG_%s_RX_FILE is missing", line->fixed->name);
		io->refuse(io->context, line->input_error);
	}
	std_bool typing = ATHRILL_STATE_BOOL(io, &saved, typing);
	ATHRILL_STATE_U64(io, &saved, next_character);
	ATHRILL_STATE_BYTES(io, &saved, sent);
	if (typing && !reading) {
		io->refuse(io->context, "typing without an input file");
	}
	if (io->mode == ATHRILL_STATE_LOAD) {
		if (reading && line->file) {
			(void)fseek(line->file, (long)position, SEEK_SET);
		} else {
			athrill_uart_line_close_file(line);
		}
		line->waiting_prompt = reading && !typing;
		line->next_character = saved.next_character;
		memcpy(line->sent, saved.sent, sizeof(saved.sent));
	}
}

typedef struct {
	struct {
		uint32 baud;
		std_bool rts;
	} flow;
} AthrillUartFlowState;

static inline void athrill_uart_line_flow_state(AthrillUartLine *line, const AthrillStateIo *io)
{
	AthrillUartFlowState saved = { { athrill_uart_line_baud(line), line->flow.rts } };

	ATHRILL_STATE_U32(io, &saved, flow.baud, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, &saved, flow.rts);
	if (io->mode == ATHRILL_STATE_LOAD) {
		line->flow.baud = saved.flow.baud;
		line->flow.rts = saved.flow.rts;
	}
}

typedef struct {
	uint32 tx_head;
	uint32 tx_count;
	uint8 tx;
	uint64 tx_due;
} AthrillUartTransmitState;

static inline void athrill_uart_tx_ring_state(AthrillUartTx *tx, const AthrillStateIo *io, uint32 most,
	const AthrillUartLine *line)
{
	uint32 capacity = line->fixed->tx_capacity;
	AthrillUartTransmitState saved = {
		.tx_head = tx->head & ~ATHRILL_UART_TX_ACTIVE, .tx_count = tx->count,
		.tx_due = tx->sending ? tx->ends_at : 0U
	};
	uint32 head = ATHRILL_STATE_U32(io, &saved, tx_head, capacity - 1U);
	uint32 count = ATHRILL_STATE_U32(io, &saved, tx_count, most);
	std_bool loading = io->mode == ATHRILL_STATE_LOAD;

	for (uint32 i = 0U; i < count; i++) {
		uint32 slot = (head + i) % capacity;
		saved.tx = loading ? 0U : (uint8)tx->characters[slot];
		uint8 byte = ATHRILL_STATE_U8(io, &saved, tx, UINT8_MAX);

		if (loading) {
			tx->characters[slot] = byte;
		}
	}
	uint64 due = ATHRILL_STATE_U64(io, &saved, tx_due);
	if ((due && !count) || (count && !athrill_uart_line_has_chip(line))) {
		io->refuse(io->context, "invalid transmit queue");
	}
	if (loading) {
		tx->head = head;
		tx->count = count;
		tx->sending = due != 0U;
		tx->ends_at = due;
		if (tx->sending && count) {
			tx->on_line = tx->characters[head];
			tx->head |= ATHRILL_UART_TX_ACTIVE;
		}
	}
}

/* The characters that wait to be sent, and the one on the line apart from them, each as the software wrote it. */
typedef struct {
	uint32 tx_head;
	uint32 tx_count;
	uint16 tx;
	uint16 on_line;
	uint64 tx_due;
} AthrillUartWordsState;

static inline void athrill_uart_tx_words_state(AthrillUartTx *tx, const AthrillStateIo *io, uint32 most,
	uint32 character_mask, uint32 capacity)
{
	AthrillUartWordsState saved = {
		.tx_head = tx->head, .tx_count = tx->count, .on_line = tx->sending ? tx->on_line : 0U,
		.tx_due = tx->sending ? tx->ends_at : 0U
	};
	uint32 head = ATHRILL_STATE_U32(io, &saved, tx_head, capacity - 1U);
	uint32 count = ATHRILL_STATE_U32(io, &saved, tx_count, most);
	std_bool loading = io->mode == ATHRILL_STATE_LOAD;

	for (uint32 i = 0U; i < count; i++) {
		uint32 slot = (head + i) % capacity;
		saved.tx = loading ? 0U : tx->characters[slot];
		uint16 word = ATHRILL_STATE_U16(io, &saved, tx, character_mask);

		if (loading) {
			tx->characters[slot] = word;
		}
	}
	uint16 on_line = ATHRILL_STATE_U16(io, &saved, on_line, character_mask);
	uint64 due = ATHRILL_STATE_U64(io, &saved, tx_due);
	if (loading) {
		tx->head = head;
		tx->count = count;
		tx->on_line = on_line;
		tx->sending = due != 0U;
		tx->ends_at = due;
	}
}

typedef struct {
	uint64 quiet_due;
} AthrillUartQuietState;

static inline void athrill_uart_quiet_state(AthrillUartQuiet *quiet, const AthrillStateIo *io)
{
	AthrillUartQuietState saved = { quiet->waiting ? quiet->quiet_at : 0U };
	uint64 due = ATHRILL_STATE_U64(io, &saved, quiet_due);

	if (io->mode == ATHRILL_STATE_LOAD) {
		quiet->quiet_at = due;
		quiet->waiting = due != 0U;
	}
}

typedef struct {
	std_bool bus_receiving;
	std_bool bus_warned;
} AthrillUartBusState;

static inline void athrill_uart_line_bus_state(AthrillUartLine *line, const AthrillStateIo *io,
	std_bool receiver_on)
{
	AthrillUartBusState saved = { line->bus && line->listening, line->warned };

	ATHRILL_STATE_BOOL(io, &saved, bus_receiving);
	ATHRILL_STATE_BOOL(io, &saved, bus_warned);
	if (io->mode == ATHRILL_STATE_LOAD) {
		line->listening = line->bus ? saved.bus_receiving : receiver_on;
		line->warned = saved.bus_warned;
	}
}

#endif
