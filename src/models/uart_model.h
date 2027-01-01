/* SPDX-License-Identifier: MIT */
#ifndef UART_MODEL_H
#define UART_MODEL_H

#include "gen/uart_state.h"

typedef struct {
	std_bool lost;
	std_bool reached;
} UartReceiveResult;

typedef struct {
	uint16 word;
	std_bool was_empty;
	std_bool below;
	std_bool empty;
} UartTakeResult;

typedef struct {
	std_bool lost;
	std_bool above;
} UartPutResult;

typedef struct {
	uint8 data;
	std_bool at_level_or_empty;
} UartFinishResult;

typedef struct {
	uint8 data;
	std_bool empty;
} UartShiftResult;

/* The part clears the loss when its status is read. */
static inline UartReceiveResult uart_model_append(UartReceive *rx, uint16 word, uint32 room, uint32 level)
{
	if (rx->count >= room) {
		rx->overrun = TRUE;
		return (UartReceiveResult){ TRUE, FALSE };
	}
	rx->fifo[(rx->head + rx->count) % UART_MODEL_CAPACITY] = word;
	rx->count++;
	return (UartReceiveResult){ FALSE, rx->count == level };
}

static inline void uart_model_wait(UartReceive *rx, uint64 clock, uint64 clocks)
{
	rx->timeout_armed = rx->count && clocks;
	rx->timeout_clock = rx->timeout_armed ? clock + clocks : 0U;
}

/* R02-R05: a full queue loses the character. The next one carries the loss. */
static inline UartReceiveResult uart_model_receive(UartReceive *rx, uint16 word, uint32 room, uint32 level,
	uint16 loss, uint64 clock, uint64 clocks)
{
	if (rx->count >= room) {
		rx->overrun = TRUE;
		return (UartReceiveResult){ TRUE, FALSE };
	}
	if (rx->overrun) {
		word |= loss;
		rx->overrun = FALSE;
	}
	rx->fifo[(rx->head + rx->count) % UART_MODEL_CAPACITY] = word;
	rx->count++;
	rx->timeout_armed = TRUE;
	rx->timeout_clock = clock + clocks;
	return (UartReceiveResult){ FALSE, rx->count == level };
}

/* R06-R07: taking the last character cancels the wait. */
static inline UartTakeResult uart_model_take(UartReceive *rx, uint32 level)
{
	if (!rx->count) {
		return (UartTakeResult){ 0U, TRUE, level != 0U, TRUE };
	}
	uint16 word = rx->fifo[rx->head];

	rx->head = (rx->head + 1U) % UART_MODEL_CAPACITY;
	rx->count--;
	if (!rx->count) {
		rx->timeout_armed = FALSE;
	}
	return (UartTakeResult){ word, FALSE, rx->count < level, !rx->count };
}

typedef struct {
	std_bool over;
} UartTimeoutResult;

/* R08: a wait expires only once, even if the characters stay. */
static inline UartTimeoutResult uart_model_timeout(UartReceive *rx, uint64 clock)
{
	if (!rx->timeout_armed || clock < rx->timeout_clock) {
		return (UartTimeoutResult){ FALSE };
	}
	rx->timeout_armed = FALSE;
	return (UartTimeoutResult){ TRUE };
}

/* W03: the next character still reports a loss across a change of depth. */
static inline void uart_model_clear_receive(UartReceive *rx)
{
	rx->head = 0U;
	rx->count = 0U;
	rx->timeout_armed = FALSE;
}

/* T05-T07: the character on the line still takes up room. */
static inline UartPutResult uart_model_put(UartTransmit *tx, uint8 data, uint32 room, uint32 level)
{
	if (tx->tx_count >= room) {
		return (UartPutResult){ TRUE, FALSE };
	}
	tx->tx[(tx->tx_head + tx->tx_count) % UART_MODEL_CAPACITY] = data;
	tx->tx_count++;
	return (UartPutResult){ FALSE, tx->tx_count > level };
}

/* T08: only a waiting character needs a time and a duration. */
static inline std_bool uart_model_can_start(const UartTransmit *tx)
{
	return !tx->tx_due && tx->tx_count;
}

/* The shifter takes the first character out of the queue at the start. */
static inline UartShiftResult uart_model_shift(UartTransmit *tx)
{
	uint8 data = tx->tx[tx->tx_head];

	tx->tx_head = (tx->tx_head + 1U) % UART_MODEL_CAPACITY;
	tx->tx_count--;
	return (UartShiftResult){ data, !tx->tx_count };
}

/* A FIFO clear leaves the character on the line alone. */
static inline void uart_model_clear_waiting(UartTransmit *tx)
{
	tx->tx_count = 0U;
}

/* Start the next character at the time this one left, even on a late tick. */
static inline std_bool uart_model_due(UartTransmit *tx, uint64 clock, uint64 *finished)
{
	if (!tx->tx_due || tx->tx_due > clock) {
		return FALSE;
	}
	*finished = tx->tx_due;
	tx->tx_due = 0U;
	return TRUE;
}

/* T08: keep the first character in place until its time is up. */
static inline void uart_model_start(UartTransmit *tx, uint64 clock, uint64 clocks)
{
	tx->tx_due = clock + clocks;
}

/* T09: retire just the character that has left. */
static inline UartFinishResult uart_model_finish(UartTransmit *tx, uint32 level)
{
	uint8 data = tx->tx[tx->tx_head];

	tx->tx_head = (tx->tx_head + 1U) % UART_MODEL_CAPACITY;
	tx->tx_count--;
	tx->tx_due = 0U;
	return (UartFinishResult){ data, tx->tx_count == level || !tx->tx_count };
}

/* W03: empty the queue and stop the clock, keeping the head. */
static inline void uart_model_clear_transmit(UartTransmit *tx)
{
	tx->tx_count = 0U;
	tx->tx_due = 0U;
}

/* D01: include one active clock in the earliest interval, starting with none.
 * A clock already reached, including zero, needs another tick in one clock. */
static inline uint64 uart_model_earliest(uint64 clock, uint64 interval, uint64 event)
{
	uint64 next = (event > clock) ? event - clock : 1U;

	return (next < interval) ? next : interval;
}

/* The names of the times and the two queues in a count-and-characters snapshot. */
typedef struct {
	uint64 rx_due;
	uint64 next_input;
	struct {
		uint32 count;
		uint8 bytes;
	} rx, tx;
} Uart16550State;

/* A zero deadline means there is no wait. Clear an expired deadline in every mode. */
static inline void uart_model_wait_state(UartReceive *rx, const AthrillStateIo *io)
{
	if (!rx->timeout_armed) {
		rx->timeout_clock = 0U;
	}
	Uart16550State saved;
	saved.rx_due = rx->timeout_clock;

	ATHRILL_STATE_U64(io, &saved, rx_due);
	if (io->mode == ATHRILL_STATE_LOAD) {
		rx->timeout_clock = saved.rx_due;
		rx->timeout_armed = saved.rx_due != 0U;
	}
}

/* Counts first, then the characters in order. Loading starts both queues at zero. */
static inline void uart_model_queues_state(UartReceive *rx, UartTransmit *tx, const AthrillStateIo *io, uint32 most)
{
	Uart16550State saved;
	saved.rx.count = rx->count;
	saved.tx.count = tx->tx_count;

	uint32 received = ATHRILL_STATE_U32(io, &saved, rx.count, most);
	uint32 waiting = ATHRILL_STATE_U32(io, &saved, tx.count, most);
	if (io->mode == ATHRILL_STATE_LOAD) {
		rx->head = 0U;
		rx->count = received;
		tx->tx_head = 0U;
		tx->tx_count = waiting;
	}
	/* Only loading changes a character. */
	for (uint32 i = 0U; i < received; i++) {
		uint16 *character = &rx->fifo[(rx->head + i) % UART_MODEL_CAPACITY];
		saved.rx.bytes = (uint8)*character;
		ATHRILL_STATE_U8(io, &saved, rx.bytes, UINT8_MAX);
		*character = saved.rx.bytes;
	}
	for (uint32 i = 0U; i < waiting; i++) {
		uint8 *character = &tx->tx[(tx->tx_head + i) % UART_MODEL_CAPACITY];
		saved.tx.bytes = *character;
		ATHRILL_STATE_U8(io, &saved, tx.bytes, UINT8_MAX);
		*character = saved.tx.bytes;
	}
}

#endif
