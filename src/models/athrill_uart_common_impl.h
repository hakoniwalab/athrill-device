/* SPDX-License-Identifier: MIT */
#ifndef ATHRILL_UART_COMMON_IMPL_H
#define ATHRILL_UART_COMMON_IMPL_H

#include "athrill_part.h"
#include "serial_line.h"
#include "uart_flow.h"

#include <stddef.h>
#include <string.h>

static inline uint64 athrill_uart_after(uint64 now, uint64 clocks)
{
	return clocks > UINT64_MAX - now ? UINT64_MAX : now + clocks;
}

static inline uint64 athrill_uart_clocks(AthrillClockRate rate, uint64 units, uint32 scale, uint64 hz,
	AthrillUartRound round)
{
	uint64 rest = 0U;
	uint64 fraction = 0U;
	uint64 clocks = athrill_clocks_of_counts_rest(rate, units / scale, hz, &rest);
	uint64 extra = athrill_clocks_of_counts_rest(rate, units % scale, scale, &fraction);

	/* Combine the remainders without overflowing even when hz is large. */
	if (extra >= hz - rest) {
		extra -= hz - rest;
		clocks = athrill_uart_after(clocks, 1U);
	} else {
		extra += rest;
	}
	clocks = athrill_uart_after(clocks, extra / hz);
	return athrill_uart_after(clocks, round == ATHRILL_UART_ROUND_UP && (extra % hz || fraction));
}

static inline void athrill_uart_rx_reset(AthrillUartRx *rx)
{
	*rx = (AthrillUartRx){ .characters = rx->characters };
}

static inline AthrillUartRxPut athrill_uart_rx_put(AthrillUartRx *rx, const AthrillUartFixed *fixed, uint16 word,
	uint32 room, uint32 level, AthrillUartWhenFull when_full, uint16 loss_bits)
{
	std_bool full = rx->count >= room;

	if (full && when_full == ATHRILL_UART_REFUSE) {
		return (AthrillUartRxPut){ FALSE, FALSE, FALSE };
	}
	if (full && (when_full == ATHRILL_UART_LOSE_NEW || !room)) {
		rx->lost = TRUE;
		return (AthrillUartRxPut){ FALSE, TRUE, FALSE };
	}
	if (rx->lost && fixed->loss == ATHRILL_UART_NEXT_CHARACTER) {
		word |= loss_bits;
		rx->lost = FALSE;
	}
	if (full) {
		rx->lost = TRUE;
	} else {
		rx->count++;
	}
	rx->characters[(rx->head + rx->count - 1U) % fixed->rx_capacity] = word;
	return (AthrillUartRxPut){ TRUE, full, !full && rx->count == level };
}

static inline AthrillUartRxTake athrill_uart_rx_take(AthrillUartRx *rx, const AthrillUartFixed *fixed,
	uint32 level_to_clear)
{
	if (!rx->count) {
		rx->waiting = FALSE;
		return (AthrillUartRxTake){ 0U, TRUE, level_to_clear != 0U, TRUE };
	}
	uint16 word = rx->characters[rx->head];

	rx->head = (rx->head + 1U) % fixed->rx_capacity;
	rx->count--;
	if (!rx->count) {
		rx->waiting = FALSE;
	}
	return (AthrillUartRxTake){ word, FALSE, rx->count < level_to_clear, !rx->count };
}

static inline void athrill_uart_rx_wait(AthrillUartRx *rx, uint64 now, uint64 clocks)
{
	if (!rx->count || !clocks) {
		rx->waiting = FALSE;
		rx->timeout_at = 0U;
		return;
	}
	rx->waiting = TRUE;
	rx->timeout_at = athrill_uart_after(now, clocks);
}

static inline std_bool athrill_uart_rx_timeout(AthrillUartRx *rx, uint64 now)
{
	if (!rx->waiting || now < rx->timeout_at) {
		return FALSE;
	}
	rx->waiting = FALSE;
	return TRUE;
}

static inline void athrill_uart_rx_clear(AthrillUartRx *rx)
{
	rx->head = 0U;
	rx->count = 0U;
	rx->waiting = FALSE;
}

static inline std_bool athrill_uart_rx_seen_loss(AthrillUartRx *rx)
{
	std_bool lost = rx->lost;

	rx->lost = FALSE;
	return lost;
}

static inline void athrill_uart_quiet_wait(AthrillUartQuiet *quiet, uint64 now, uint64 clocks)
{
	quiet->waiting = clocks != 0U;
	quiet->quiet_at = clocks ? athrill_uart_after(now, clocks) : 0U;
}

static inline void athrill_uart_quiet_stop(AthrillUartQuiet *quiet)
{
	quiet->waiting = FALSE;
	quiet->quiet_at = 0U;
}

static inline std_bool athrill_uart_quiet_over(AthrillUartQuiet *quiet, uint64 now)
{
	if (!quiet->waiting || now < quiet->quiet_at) {
		return FALSE;
	}
	quiet->waiting = FALSE;
	return TRUE;
}

static inline void athrill_uart_tx_reset(AthrillUartTx *tx)
{
	*tx = (AthrillUartTx){ .characters = tx->characters };
}

/* The first bit above the index tells clear_waiting whether the active character occupies a place. */
enum { ATHRILL_UART_TX_ACTIVE = 1024U };

static inline void athrill_uart_tx_clear(AthrillUartTx *tx)
{
	tx->head &= ~ATHRILL_UART_TX_ACTIVE;
	tx->count = 0U;
	tx->sending = FALSE;
}

static inline AthrillUartTxPut athrill_uart_tx_put(AthrillUartTx *tx, const AthrillUartFixed *fixed, uint16 word,
	uint32 room, uint32 level, AthrillUartWhenFull when_full)
{
	std_bool full = tx->count >= room;
	uint32 active = (tx->head & ATHRILL_UART_TX_ACTIVE) != 0U;

	if (full && (when_full == ATHRILL_UART_LOSE_NEW || !room || tx->count == active)) {
		return (AthrillUartTxPut){ FALSE, TRUE, tx->count > level };
	}
	if (!full) {
		tx->count++;
	}
	uint32 head = tx->head & ~ATHRILL_UART_TX_ACTIVE;
	tx->characters[(head + tx->count - 1U) % fixed->tx_capacity] = word;
	return (AthrillUartTxPut){ TRUE, full, tx->count > level };
}

static inline std_bool athrill_uart_tx_can_begin(const AthrillUartTx *tx)
{
	return !tx->sending && tx->count;
}

static inline void athrill_uart_tx_restart(AthrillUartTx *tx, uint64 now, uint64 clocks)
{
	tx->ends_at = athrill_uart_after(now, clocks);
}

static inline AthrillUartTxBegin athrill_uart_tx_begin(AthrillUartTx *tx, const AthrillUartFixed *fixed, uint64 now,
	uint64 clocks)
{
	tx->on_line = tx->characters[tx->head];
	tx->sending = TRUE;
	athrill_uart_tx_restart(tx, now, clocks);
	if (fixed->on_the_line == ATHRILL_UART_IN_QUEUE) {
		tx->head |= ATHRILL_UART_TX_ACTIVE;
	} else {
		tx->head = (tx->head + 1U) % fixed->tx_capacity;
		tx->count--;
	}
	return (AthrillUartTxBegin){ tx->on_line, tx->count == (fixed->on_the_line == ATHRILL_UART_IN_QUEUE) };
}

static inline void athrill_uart_tx_clear_waiting(AthrillUartTx *tx)
{
	tx->count = (tx->head & ATHRILL_UART_TX_ACTIVE) != 0U;
}

static inline void athrill_uart_tx_stop(AthrillUartTx *tx, const AthrillUartFixed *fixed)
{
	if (tx->head & ATHRILL_UART_TX_ACTIVE) {
		tx->head &= ~ATHRILL_UART_TX_ACTIVE;
		tx->head = (tx->head + 1U) % fixed->tx_capacity;
		tx->count--;
	}
	tx->sending = FALSE;
}

static inline AthrillUartTxEnd athrill_uart_tx_end(AthrillUartTx *tx, const AthrillUartFixed *fixed, uint64 now,
	uint32 level)
{
	if (!tx->sending || now < tx->ends_at) {
		return (AthrillUartTxEnd){0};
	}
	athrill_uart_tx_stop(tx, fixed);
	std_bool empty = !tx->count;
	std_bool at_level = empty || (fixed->on_the_line == ATHRILL_UART_IN_QUEUE && tx->count == level);

	return (AthrillUartTxEnd){ TRUE, tx->on_line, tx->ends_at, at_level, empty };
}


typedef struct {
	uint32 head;
	uint32 count;
	uint8 characters[1024];
} AthrillUartWaiting;

static inline sint32 athrill_uart_waiting_put(AthrillUartWaiting *waiting, uint8 data)
{
	if (waiting->count == sizeof(waiting->characters)) {
		return -1;
	}
	waiting->characters[(waiting->head + waiting->count) % sizeof(waiting->characters)] = data;
	waiting->count++;
	return 0;
}

static inline uint8 athrill_uart_waiting_take(AthrillUartWaiting *waiting)
{
	uint8 data = waiting->characters[waiting->head];

	waiting->head = (waiting->head + 1U) % sizeof(waiting->characters);
	waiting->count--;
	return data;
}

struct AthrillUartLine {
	const AthrillUartFixed *fixed;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillUartEntries entries;
	void *instance;
	uint64 own_hz;
	void (*request_tick)(void *context);
	void (*end_batch)(void *target);
	AthrillDeviceIrqLine irq;
	std_bool has_irq;
	uint32 causes;
	std_bool rx_dma;
	std_bool tx_dma;
	std_bool asks_dma, dma_raised;
	std_bool rx_pulse, rx_again;
	std_bool tx_pulse, tx_again;
	const AthrillDeviceUartPeripheralOps *chip_ops;
	void *chip;
	const UartFlowOps *flow_ops;
	UartFlow flow;
	std_bool cts;
	std_bool bus;
	std_bool warned;
	AthrillDeviceBusSerial serial;
	AthrillDeviceBusSerial peer;
	std_bool inverted;
	std_bool peer_inverted;
	uint64 clocks;
	std_bool arriving;
	uint8 on_line;
	uint64 ends_at;
	std_bool listening;
	std_bool started;
	std_bool console;
	uint32 channel;
	std_bool (*console_read)(void *target, uint32 channel, uint64 since, uint8 *data);
	uint64 since;
	uint64 next_key;
	std_bool held;
	uint8 key;
	uint64 next_character;
	std_bool input_allowed;
	FILE *file;
	uint64 poll_at;
	uint8 prompt[64];
	uint8 sent[64];
	char input_error[192];
	uint32 prompt_length;
	std_bool waiting_prompt;
	AthrillUartWaiting from_chip;
	AthrillUartWaiting typed;
};

#define ATHRILL_UART_FIELD(ops, type, member) \
	((ops) != NULL && (ops)->struct_size >= offsetof(type, member) + sizeof((ops)->member) && (ops)->member != NULL)

#define ATHRILL_UART_HAS(ops, type, member, minor) \
	((ops) != NULL && (ops)->abi_minor >= (minor) && ATHRILL_UART_FIELD(ops, type, member))

static inline uint64 athrill_uart_line_now(const AthrillUartLine *line)
{
	return line->target_ops->time_now(line->target);
}

static inline AthrillClockRate athrill_uart_line_cpu_rate(const AthrillUartLine *line)
{
	return (AthrillClockRate){ line->target_ops->time_frequency_hz(line->target) };
}

static inline uint64 athrill_uart_line_own_hz(const AthrillUartLine *line)
{
	return line->own_hz;
}

static inline std_bool athrill_uart_line_has_chip(const AthrillUartLine *line)
{
	return line->chip_ops != NULL;
}

static inline std_bool athrill_uart_line_has_bus(const AthrillUartLine *line)
{
	return line->bus;
}

static inline std_bool athrill_uart_line_has_console(const AthrillUartLine *line)
{
	return line->console;
}

static inline uint32 athrill_uart_line_baud(const AthrillUartLine *line)
{
	return line->flow.baud;
}

static inline void athrill_uart_line_leave_terminal(AthrillUartLine *line)
{
	line->console_read = NULL;
	line->held = FALSE;
	line->next_key = 0U;
}

static inline void athrill_uart_line_format(AthrillUartLine *line, const AthrillUartFormat *format)
{
	line->serial = (AthrillDeviceBusSerial){
		.baud = format->baud,
		.data_bits = format->data_bits,
		.parity = (uint8)format->parity,
		.stop_half_bits = format->stop_half_bits
	};
	line->flow.baud = line->chip_ops ? format->baud : 0U;
	line->inverted = format->inverted;
	line->clocks = format->clocks;
}

static inline void athrill_uart_line_listen(AthrillUartLine *line, std_bool on, uint64 now)
{
	const AthrillUartFixed *fixed = line->fixed;

	if (line->listening == on) {
		return;
	}
	line->listening = on;
	if (on) {
		if (fixed->typed_since == ATHRILL_UART_EACH_START) {
			line->since = now;
			line->next_key = now;
			if (fixed->input_file != ATHRILL_UART_NO_FILE) {
				line->next_character = now;
			}
		} else if (!line->started) {
			line->since = now;
			line->started = TRUE;
		}
	} else {
		line->arriving = FALSE;
		line->from_chip.count = 0U;
	}
	if (line->bus && ATHRILL_UART_HAS(line->resources, AthrillDeviceResourceOps, bus_set_state, 27U)) {
		line->resources->bus_set_state(line->context, on ? ATHRILL_DEVICE_BUS_CAN_RECEIVE : 0U);
	}
}

static inline sint32 athrill_uart_give_byte(AthrillUartLine *line, uint8 data)
{
	return line->entries.receive(line->instance, data, athrill_uart_line_now(line)) ? 0 : -1;
}

static inline sint32 athrill_uart_receive_byte(void *context, uint8 data)
{
	AthrillUartLine *line = context;

	return line->listening ? athrill_uart_give_byte(line, data) : -1;
}

static inline sint32 athrill_uart_receive_typed(void *context, uint8 data)
{
	AthrillUartLine *line = context;

	if (athrill_uart_waiting_put(&line->typed, data) != 0) {
		return -1;
	}
	athrill_uart_line_request_tick(line);
	return 0;
}

static inline void athrill_uart_begin_arrival(AthrillUartLine *line, uint8 data, uint64 now)
{
	line->arriving = TRUE;
	line->on_line = data;
	line->ends_at = athrill_uart_after(now, line->clocks);
}

static inline sint32 athrill_uart_receive_chip(void *context, uint8 data)
{
	AthrillUartLine *line = context;

	if (!line->listening) {
		return line->fixed->chip_sends == ATHRILL_UART_AT_ONCE ? -1 : 0;
	}
	if (line->peer.baud && (!serial_line_matches(&line->serial, &line->peer) ||
	    line->serial.stop_half_bits != line->peer.stop_half_bits || line->inverted != line->peer_inverted)) {
		return 0;
	}
	if (line->fixed->chip_sends == ATHRILL_UART_AT_ONCE) {
		return athrill_uart_give_byte(line, data);
	}
	if (line->arriving) {
		return athrill_uart_waiting_put(&line->from_chip, data);
	}
	athrill_uart_begin_arrival(line, data, athrill_uart_line_now(line));
	athrill_uart_line_request_tick(line);
	return 0;
}

static inline std_bool athrill_uart_line_arriving(const AthrillUartLine *line)
{
	return line->arriving;
}

static inline AthrillUartInput athrill_uart_line_arrived(AthrillUartLine *line, uint64 now)
{
	if (!line->arriving || now < line->ends_at) {
		return (AthrillUartInput){0};
	}
	AthrillUartInput input = { TRUE, line->on_line, line->ends_at };

	line->arriving = FALSE;
	if (line->from_chip.count) {
		athrill_uart_begin_arrival(line, athrill_uart_waiting_take(&line->from_chip), input.at);
	}
	return input;
}

static inline void athrill_uart_receive_bus(void *context, uint64 now, const AthrillDeviceBusFrame *frame)
{
	AthrillUartLine *line = context;

	if (!frame->size) {
		return;
	}
	if (ATHRILL_UART_HAS(line->resources, AthrillDeviceResourceOps, bus_frame_start, 32U)) {
		uint64 start = line->resources->bus_frame_start(line->context);

		if (start != ATHRILL_DEVICE_NO_EVENT && start < line->since) {
			return;
		}
	}
	if (!serial_line_matches(&line->serial, &frame->as.serial)) {
		serial_line_warn(&line->warned, line->fixed->name, &line->serial, &frame->as.serial);
		return;
	}
	if (!line->listening) {
		return;
	}
	uint16 word = frame->data[0];
	if (line->serial.data_bits == 9U && frame->size > 1U) {
		word |= (uint16)(frame->data[1] & 1U) << 8U;
	}
	(void)line->entries.receive(line->instance, word, now);
}

/* Apart, as most output goes by without a file. */
/* TRUE: the prompt is the last that was sent. Only then a caller needs the clock. */
static __attribute__((noinline)) std_bool athrill_uart_prompt_ends(AthrillUartLine *line, uint8 data)
{
	uint32 length = line->prompt_length;

	memmove(line->sent, line->sent + 1U, length - 1U);
	line->sent[length - 1U] = data;
	if (!line->waiting_prompt || memcmp(line->sent, line->prompt, length) != 0) {
		return FALSE;
	}
	line->waiting_prompt = FALSE;
	return TRUE;
}

/* Apart, so that a character for somebody else needs no room for a frame. */
static inline void athrill_uart_show_bus(AthrillUartLine *line, uint16 word, uint64 now, uint64 clocks)
{
	if (!line->serial.baud || !ATHRILL_UART_HAS(line->resources, AthrillDeviceResourceOps, bus_submit, 27U)) {
		return;
	}
	word &= (uint16)((1U << line->serial.data_bits) - 1U);
	uint8 bytes[] = { (uint8)word, (uint8)(word >> 8U) };
	AthrillDeviceBusFrame frame = { .data = bytes, .size = line->serial.data_bits == 9U ? 2U : 1U };

	frame.as.serial = line->serial;
	(void)line->resources->bus_submit(line->context, now, clocks, &frame);
}

/* Apart, as most UARTs have no bus. */
static __attribute__((noinline)) void athrill_uart_show_bus_apart(AthrillUartLine *line, uint16 word, uint64 now,
	uint64 clocks)
{
	athrill_uart_show_bus(line, word, now, clocks);
}

static inline void athrill_uart_line_show(AthrillUartLine *line, const AthrillUartFixed *fixed,
	AthrillUartMoment moment, uint16 word, uint64 now, uint64 clocks)
{
	if (moment == ATHRILL_UART_NEVER) {
		return;
	}
	if (fixed->console == moment && line->console) {
		(void)line->target_ops->console_write(line->target, line->channel, (uint8)word);
		if (fixed->input_file == ATHRILL_UART_ONCE && line->file && line->prompt_length &&
		    athrill_uart_prompt_ends(line, (uint8)word)) {
			line->next_character = athrill_uart_after(now, clocks);
		}
	}
	if (fixed->chip == moment && line->chip_ops && line->chip_ops->receive_byte) {
		(void)line->chip_ops->receive_byte(line->chip, (uint8)word);
	}
	if (fixed->bus == moment && line->bus) {
		athrill_uart_show_bus_apart(line, word, now, clocks);
	}
}

/* What needs the clock, apart: the bus. */
static __attribute__((noinline)) void athrill_uart_written_to_bus(AthrillUartLine *line, uint16 word, uint64 clocks)
{
	athrill_uart_show_bus(line, word, athrill_uart_line_now(line), clocks);
}

static inline void athrill_uart_line_written(AthrillUartLine *line, const AthrillUartFixed *fixed, uint16 word,
	uint64 clocks)
{
	if (fixed->console == ATHRILL_UART_WRITTEN && line->console) {
		(void)line->target_ops->console_write(line->target, line->channel, (uint8)word);
	}
	if (fixed->chip == ATHRILL_UART_WRITTEN && line->chip_ops && line->chip_ops->receive_byte) {
		(void)line->chip_ops->receive_byte(line->chip, (uint8)word);
	}
	if (fixed->bus == ATHRILL_UART_WRITTEN && line->bus) {
		athrill_uart_written_to_bus(line, word, clocks);
		return;
	}
	if (fixed->console == ATHRILL_UART_WRITTEN && fixed->input_file == ATHRILL_UART_ONCE && line->prompt_length &&
	    line->console && athrill_uart_prompt_ends(line, (uint8)word)) {
		line->next_character = athrill_uart_after(athrill_uart_line_now(line), clocks);
	}
}

static inline void athrill_uart_line_close_file(AthrillUartLine *line)
{
	if (line->file) {
		(void)fclose(line->file);
		line->file = NULL;
	}
	line->waiting_prompt = FALSE;
	line->prompt_length = 0U;
}

static inline uint64 athrill_uart_typed_at(const AthrillUartLine *line, const AthrillUartFixed *fixed)
{
	if (fixed->input_file != ATHRILL_UART_NO_FILE && line->next_character > line->next_key) {
		return line->next_character;
	}
	return line->next_key;
}

static inline std_bool athrill_uart_line_can_type(const AthrillUartLine *line)
{
	return line->listening && (line->console_read != NULL || line->file != NULL || line->typed.count != 0U);
}

/* Apart, as most ticks read no file. EOF: there is no character now. */
static __attribute__((noinline)) int athrill_uart_take_file(AthrillUartLine *line, uint64 now, uint64 clocks)
{
	int c = fgetc(line->file);

	if (c != EOF) {
		line->next_character = athrill_uart_after(now, clocks);
		line->waiting_prompt = c == '\n' && line->prompt_length != 0U;
	} else if (ferror(line->file)) {
		fprintf(stderr, "%s: cannot read input file\n", line->fixed->name);
		athrill_uart_line_close_file(line);
	} else if (line->fixed->input_file == ATHRILL_UART_GROWS) {
		clearerr(line->file);
		line->poll_at = athrill_uart_after(now, line->fixed->file_poll);
	} else {
		athrill_uart_line_close_file(line);
	}
	return c;
}

static inline AthrillUartInput athrill_uart_line_take(AthrillUartLine *line, const AthrillUartFixed *fixed, uint64 now,
	uint64 clocks)
{
	if (!line->listening) {
		return (AthrillUartInput){0};
	}
	if (fixed->typed == ATHRILL_UART_IN_TURN && line->typed.count) {
		if (now < athrill_uart_typed_at(line, fixed)) {
			return (AthrillUartInput){0};
		}
		line->next_key = athrill_uart_after(now, clocks);
		if (fixed->input_file == ATHRILL_UART_GROWS) {
			line->next_character = line->next_key;
		}
		return (AthrillUartInput){ TRUE, athrill_uart_waiting_take(&line->typed), now };
	}
	if (fixed->input_file != ATHRILL_UART_NO_FILE && line->file && !line->waiting_prompt &&
	    (fixed->input_file != ATHRILL_UART_GROWS || now >= line->poll_at)) {
		if (now < line->next_character) {
			return (AthrillUartInput){0};
		}
		int c = athrill_uart_take_file(line, now, clocks);

		if (c != EOF) {
			return (AthrillUartInput){ TRUE, (uint8)c, now };
		}
	}
	if (now < line->next_key || !line->console_read) {
		return (AthrillUartInput){0};
	}
	uint8 data;
	uint8 *key = fixed->input_file == ATHRILL_UART_NO_FILE ? &data : &line->key;

	if ((fixed->input_file == ATHRILL_UART_NO_FILE || !line->held) &&
	    !line->console_read(line->target, line->channel, line->since, key)) {
		return (AthrillUartInput){0};
	}
	if (fixed->input_file != ATHRILL_UART_NO_FILE) {
		if (now < line->next_character) {
			line->held = TRUE;
			line->next_key = line->next_character;
			return (AthrillUartInput){0};
		}
		line->held = FALSE;
	}
	line->next_key = athrill_uart_after(now, clocks);
	if (fixed->input_file == ATHRILL_UART_GROWS) {
		line->next_character = line->next_key;
	}
	return (AthrillUartInput){ TRUE, *key, now };
}

static inline void athrill_uart_line_hold(AthrillUartLine *line, uint64 until)
{
	if (until > line->next_key) {
		line->next_key = until;
	}
	if (line->fixed->input_file != ATHRILL_UART_NO_FILE && until > line->next_character) {
		line->next_character = until;
	}
}

static inline void athrill_uart_set_cts(void *context, std_bool ready)
{
	AthrillUartLine *line = context;

	line->cts = ready;
	if (line->entries.cts) {
		line->entries.cts(line->instance, ready);
	}
}

static inline void athrill_uart_line_rts(AthrillUartLine *line, std_bool ready)
{
	if (line->flow.rts == ready) {
		return;
	}
	line->flow.rts = ready;
	if (line->flow_ops && line->flow_ops->rts_changed) {
		line->flow_ops->rts_changed(line->chip);
	}
}

static inline void athrill_uart_line_rts_reset(AthrillUartLine *line)
{
	line->flow.rts = FALSE;
}

static inline std_bool athrill_uart_line_rts_level(const AthrillUartLine *line)
{
	return line->flow.rts;
}

static inline std_bool athrill_uart_line_cts(const AthrillUartLine *line)
{
	return line->cts;
}

static inline void athrill_uart_line_interrupt(AthrillUartLine *line, const AthrillUartFixed *fixed, uint32 causes)
{
	uint32 previous = line->causes;
	std_bool high = causes != 0U;

	if (fixed->interrupt == ATHRILL_UART_ON_CHANGE) {
		causes = high;
		if (causes == previous) {
			return;
		}
	}
	line->causes = causes;
	if (fixed->needs_interrupt != ATHRILL_UART_REQUIRED && !line->has_irq) {
		return;
	}
	if (fixed->interrupt != ATHRILL_UART_ON_CHANGE) {
		if (!high) {
			return;
		}
		if (!(causes & ~previous) &&
		    (!line->target_ops->irq_is_active || line->target_ops->irq_is_active(line->target, line->irq))) {
			return;
		}
	}
	(void)line->target_ops->irq_set(line->target, line->irq, high);
}

static inline void athrill_uart_line_dma(AthrillUartLine *line, const AthrillUartFixed *fixed, std_bool receive,
	std_bool high)
{
	std_bool *level = receive ? &line->rx_dma : &line->tx_dma;

	if (!fixed->dma || *level == high) {
		return;
	}
	*level = high;
	if (high) {
		line->dma_raised = TRUE;
	}
	if (ATHRILL_UART_HAS(line->resources, AthrillDeviceResourceOps, dma_request, 14U)) {
		(void)line->resources->dma_request(line->context, receive ? "rx" : "tx", high);
	}
}

static inline void athrill_uart_line_dma_pulse(AthrillUartLine *line, const AthrillUartFixed *fixed, std_bool receive)
{
	std_bool *active = receive ? &line->rx_pulse : &line->tx_pulse;
	std_bool *again = receive ? &line->rx_again : &line->tx_again;
	const char *name = receive ? "rx" : "tx";

	if (!fixed->dma || !line->asks_dma) {
		return;
	}
	if (*active) {
		*again = TRUE;
		return;
	}
	*active = TRUE;
	do {
		*again = FALSE;
		(void)line->resources->dma_request(line->context, name, TRUE);
		(void)line->resources->dma_request(line->context, name, FALSE);
	} while (*again);
	*active = FALSE;
}

static inline void athrill_uart_line_request_tick(AthrillUartLine *line)
{
	line->request_tick(line->context);
}

static inline void athrill_uart_line_end_batch(AthrillUartLine *line)
{
	line->end_batch(line->target);
}

static inline uint64 athrill_uart_earlier(uint64 interval, uint64 now, uint64 at)
{
	uint64 next = at > now ? at - now : 1U;

	return next < interval ? next : interval;
}

static inline uint64 athrill_uart_next_event(const AthrillUartRx *rx, const AthrillUartTx *tx,
	const AthrillUartLine *line, const AthrillUartFixed *fixed, std_bool can_send, std_bool can_receive, uint64 now)
{
	uint64 interval = ATHRILL_DEVICE_NO_EVENT;

	if (fixed->interrupt == ATHRILL_UART_AGAIN_WHILE_HIGH && line->causes) {
		return 1U;		/* the handler may end at any clock */
	}
	if (can_send && tx->sending) {
		interval = athrill_uart_earlier(interval, now, tx->ends_at);
	}
	if (rx->waiting) {
		interval = athrill_uart_earlier(interval, now, rx->timeout_at);
	}
	if (fixed->chip_sends == ATHRILL_UART_IN_TURN && line->arriving) {
		interval = athrill_uart_earlier(interval, now, line->ends_at);
	}
	if (can_receive) {
		if (fixed->typed == ATHRILL_UART_IN_TURN && line->typed.count) {
			return athrill_uart_earlier(interval, now, athrill_uart_typed_at(line, fixed));
		}
		if (fixed->input_file != ATHRILL_UART_NO_FILE && line->file && !line->waiting_prompt) {
			uint64 next = line->next_character;

			if (fixed->input_file == ATHRILL_UART_GROWS && line->poll_at > next) {
				next = line->poll_at;
			}
			interval = athrill_uart_earlier(interval, now, next);
			if (fixed->input_file == ATHRILL_UART_ONCE) {
				return interval;
			}
		}
		if (line->console_read && now < line->next_key) {
			interval = athrill_uart_earlier(interval, now, line->next_key);
		}
	}
	return interval;
}

static inline uint64 athrill_uart_quiet_next(const AthrillUartQuiet *quiet, uint64 interval, uint64 now)
{
	return quiet->waiting ? athrill_uart_earlier(interval, now, quiet->quiet_at) : interval;
}

static inline sint32 athrill_uart_peer_line(AthrillUartLine *line)
{
	const AthrillDeviceNode *node = line->node;
	const char *name = "athrill,peer-line";
	uint32 cells[5];
	const void *data = NULL;
	uint32 size;

	if (!node) {
		return 0;
	}
	const AthrillDeviceNodeOps *ops = node->ops;
	std_bool has_size = ATHRILL_UART_FIELD(ops, AthrillDeviceNodeOps, get_property);

	if (has_size) {
		if (ops->get_property(node->context, name, &data, &size) != 0) {
			return 0;
		}
		if (size != sizeof(cells)) {
			return -1;
		}
	}
	if (ATHRILL_UART_FIELD(ops, AthrillDeviceNodeOps, get_u32)) {
		for (uint32 i = 0U; i < 5U; i++) {
			if (ops->get_u32(node->context, name, i, &cells[i]) != 0) {
				return !has_size && i == 0U ? 0 : -1;
			}
		}
		uint32 extra;
		if (!has_size && ops->get_u32(node->context, name, 5U, &extra) == 0) {
			return -1;
		}
	} else if (data) {
		const uint8 *bytes = data;

		for (uint32 i = 0U; i < 5U; i++, bytes += 4U) {
			cells[i] = (uint32)bytes[0] << 24U | (uint32)bytes[1] << 16U | (uint32)bytes[2] << 8U | bytes[3];
		}
	} else {
		return has_size ? -1 : 0;
	}
	if (!cells[0] || (cells[1] != 7U && cells[1] != 8U) || cells[2] > ATHRILL_UART_EVEN ||
	    (cells[3] != 1U && cells[3] != 2U) || cells[4] > 1U) {
		return -1;
	}
	line->peer = (AthrillDeviceBusSerial){
		.baud = cells[0],
		.data_bits = (uint8)cells[1],
		.parity = (uint8)cells[2],
		.stop_half_bits = (uint8)(cells[3] * 2U)
	};
	line->peer_inverted = cells[4] != 0U;
	return 0;
}

/* Stands in for an operation that an older runtime does not have. */
static inline void athrill_uart_tell_nobody(void *context)
{
	(void)context;
}

static inline sint32 athrill_uart_line_create(AthrillUartLine *line, const AthrillUartFixed *fixed,
	const AthrillDeviceCreateArgs *args)
{
	const AthrillDeviceTargetOps *ops = args->target_ops;

	*line = (AthrillUartLine){ .fixed = fixed, .target_ops = ops, .target = args->target, .node = args->node,
		.request_tick = athrill_uart_tell_nobody, .end_batch = athrill_uart_tell_nobody, .cts = TRUE };
	if (!ops || !ops->time_now || !ops->time_frequency_hz ||
	    (fixed->needs_interrupt == ATHRILL_UART_REQUIRED && !ops->irq_set)) {
		fprintf(stderr, "%s: missing target operation\n", fixed->name);
		return -1;
	}
	if (ATHRILL_UART_HAS(ops, AthrillDeviceTargetOps, end_batch, 10U)) {
		line->end_batch = ops->end_batch;
	}
	if (athrill_uart_peer_line(line) != 0) {
		fprintf(stderr, "%s: invalid athrill,peer-line\n", fixed->name);
		return -1;
	}
	return 0;
}

static inline uint64 athrill_uart_find_clock(const AthrillDeviceNode *node, const AthrillDeviceConnectArgs *args)
{
	static const AthrillDeviceNodeOps no_node_ops = {0};
	static const AthrillDeviceNode no_node = { .ops = &no_node_ops };
	static const AthrillDeviceResourceOps no_resources = {0};
	AthrillDeviceConnectArgs available = *args;

	if (!node || !ATHRILL_UART_FIELD(node->ops, AthrillDeviceNodeOps, get_u32)) {
		node = &no_node;
	}
	if (!ATHRILL_UART_HAS(args->resources, AthrillDeviceResourceOps, get_fixed_clock, 27U)) {
		available.resources = &no_resources;
	}
	return uart_clock(node, &available);
}

static inline void athrill_uart_connect_console(AthrillUartLine *line, const AthrillUartPeers *peers)
{
	const AthrillDeviceTargetOps *ops = line->target_ops;

	if (line->fixed->console != ATHRILL_UART_NEVER && !ops->console_write) {
		return;
	}
	line->channel = peers->channel;
	if (line->bus) {
		line->console = TRUE;
		return;
	}
	line->console = peers->console == ATHRILL_UART_OPTIONAL;
	if (!ATHRILL_UART_HAS(line->resources, AthrillDeviceResourceOps, console_listen, 17U) ||
	    line->resources->console_listen(line->context, line->channel,
		line->fixed->typed == ATHRILL_UART_AT_ONCE ? athrill_uart_receive_byte : athrill_uart_receive_typed,
		line) != 0) {
		return;
	}
	line->console = TRUE;
	if (ATHRILL_UART_HAS(ops, AthrillDeviceTargetOps, console_read, 25U)) {
		line->console_read = ops->console_read;
	}
}

static inline sint32 athrill_uart_connect_chip(AthrillUartLine *line)
{
	const AthrillDeviceUartPeripheralOps *ops = line->chip_ops;

	if (ops->struct_size < sizeof(*ops) ||
	    !ATHRILL_UART_HAS(line->resources, AthrillDeviceResourceOps, uart_listen, 13U) ||
	    line->resources->uart_listen(line->context,
		line->fixed->chip_sends == ATHRILL_UART_AT_ONCE && !line->peer.baud ?
		athrill_uart_receive_byte : athrill_uart_receive_chip, line) != 0) {
		fprintf(stderr, "%s: cannot connect chip\n", line->fixed->name);
		return -1;
	}
	if (line->fixed->flow && ops->struct_size >= sizeof(UartFlowOps)) {
		const UartFlowOps *flow_ops = (const UartFlowOps *)ops;

		if (flow_ops->bind) {
			line->flow_ops = flow_ops;
			line->flow.controller = line;
			line->flow.set_cts = athrill_uart_set_cts;
			flow_ops->bind(line->chip, &line->flow);
		}
	}
	return 0;
}

/* Stands in for a part that receives nothing, so that no character has to ask. */
static inline std_bool athrill_uart_receive_nothing(void *instance, uint16 word, uint64 now)
{
	(void)instance;
	(void)word;
	(void)now;
	return FALSE;
}

static inline sint32 athrill_uart_line_connect(AthrillUartLine *line, const AthrillDeviceConnectArgs *args,
	const AthrillUartPeers *peers, const AthrillUartEntries *entries, void *instance)
{
	static const AthrillDeviceBusListenerOps listener = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceBusListenerOps),
		athrill_uart_receive_bus, NULL
	};
	const AthrillDeviceResourceOps *ops = args->resources;
	const AthrillUartFixed *fixed = line->fixed;

	line->resources = ops;
	line->context = args->context;
	line->entries = *entries;
	if (!line->entries.receive) {
		line->entries.receive = athrill_uart_receive_nothing;
	}
	line->instance = instance;
	if (ATHRILL_UART_HAS(ops, AthrillDeviceResourceOps, request_tick, 19U)) {
		line->request_tick = ops->request_tick;
	}
	line->asks_dma = fixed->dma && ATHRILL_UART_HAS(ops, AthrillDeviceResourceOps, dma_request, 14U) &&
		line->node && athrill_part_has(line->node, "dmas");
	if (fixed->needs_interrupt != ATHRILL_UART_UNUSED && line->target_ops->irq_set &&
	    ATHRILL_UART_FIELD(ops, AthrillDeviceResourceOps, get_interrupt)) {
		line->has_irq = ops->get_interrupt(line->context, NULL, 0U, &line->irq) == 0;
	}
	if (!line->has_irq && fixed->needs_interrupt == ATHRILL_UART_REQUIRED) {
		fprintf(stderr, "%s: missing interrupt\n", fixed->name);
		return -1;
	}
	if (peers->chip != ATHRILL_UART_UNUSED &&
	    ATHRILL_UART_HAS(ops, AthrillDeviceResourceOps, get_uart_peripheral, 13U)) {
		const AthrillDeviceUartPeripheralOps *other;
		void *other_instance;

		if (ops->get_uart_peripheral(line->context, 0U, &line->chip_ops, &line->chip) != 0) {
			line->chip_ops = NULL;
			line->chip = NULL;
		}
		if (ops->get_uart_peripheral(line->context, 1U, &other, &other_instance) == 0) {
			fprintf(stderr, "%s: more than one chip\n", fixed->name);
			return -1;
		}
	}
	if (fixed->bus != ATHRILL_UART_NEVER && ATHRILL_UART_HAS(ops, AthrillDeviceResourceOps, bus_connect, 27U)) {
		sint32 connected = ops->bus_connect(line->context, ATHRILL_DEVICE_BUS_SERIAL, &listener, line);

		if (connected < 0) {
			fprintf(stderr, "%s: cannot connect bus\n", fixed->name);
			return -1;
		}
		line->bus = connected == 1;
	}
	if (line->bus && line->chip_ops) {
		fprintf(stderr, "%s: bus and chip exclude each other\n", fixed->name);
		return -1;
	}
	if (!line->chip_ops && peers->chip == ATHRILL_UART_REQUIRED) {
		fprintf(stderr, "%s: missing chip\n", fixed->name);
		return -1;
	}
	if (fixed->needs_clock != ATHRILL_UART_UNUSED) {
		line->own_hz = athrill_uart_find_clock(line->node, args);
		if (!line->own_hz && (fixed->needs_clock == ATHRILL_UART_REQUIRED || line->bus || line->chip_ops)) {
			fprintf(stderr, "%s: missing clock frequency\n", fixed->name);
			return -1;
		}
	}
	if (line->chip_ops && athrill_uart_connect_chip(line) != 0) {
		return -1;
	}
	line->input_allowed = peers->console != ATHRILL_UART_UNUSED && !line->bus;
	if (line->input_allowed || peers->console == ATHRILL_UART_REQUIRED) {
		athrill_uart_connect_console(line, peers);
	}
	if (!line->console && peers->console == ATHRILL_UART_REQUIRED) {
		fprintf(stderr, "%s: missing console\n", fixed->name);
		return -1;
	}
	return 0;
}

static inline sint32 athrill_uart_hex_digit(char c)
{
	if (c >= '0' && c <= '9') {
		return c - '0';
	}
	if (c >= 'A' && c <= 'F') {
		return c - 'A' + 10;
	}
	return -1;
}

static inline sint32 athrill_uart_set_prompt(AthrillUartLine *line, const char *text)
{
	uint32 length = 0U;

	while (*text) {
		uint8 data = (uint8)*text++;

		if (length == sizeof(line->prompt)) {
			return -1;
		}
		if (data == '%') {
			sint32 high = athrill_uart_hex_digit(text[0]);
			sint32 low = high < 0 ? -1 : athrill_uart_hex_digit(text[1]);

			if (low < 0) {
				return -1;
			}
			data = (uint8)(high * 16 + low);
			text += 2;
		}
		line->prompt[length++] = data;
	}
	line->prompt_length = length;
	line->waiting_prompt = length != 0U;
	return length ? 0 : -1;
}

static inline sint32 athrill_uart_open_file(AthrillUartLine *line)
{
	const AthrillDeviceTargetOps *ops = line->target_ops;
	const char *path = NULL;
	char key[128];

	if (!line->input_allowed || line->fixed->input_file == ATHRILL_UART_NO_FILE ||
	    !ATHRILL_UART_HAS(ops, AthrillDeviceTargetOps, host_value, 2U)) {
		return 0;
	}
	int length = snprintf(key, sizeof(key), "DEVICE_CONFIG_%s_RX_FILE", line->fixed->name);
	if (length < 0 || (size_t)length >= sizeof(key)) {
		fprintf(stderr, "%s: input file key is too long\n", line->fixed->name);
		return -1;
	}
	if (ops->host_value(line->target, key, &path) != 0 || !path) {
		return 0;
	}
	line->file = fopen(path, "rb");
	if (!line->file) {
		if (line->fixed->input_file == ATHRILL_UART_GROWS) {
			fprintf(stderr, "WARNING: %s: cannot open input file\n", line->fixed->name);
			return 0;
		}
		fprintf(stderr, "%s: cannot open input file\n", line->fixed->name);
		return -1;
	}
	if (line->fixed->input_file == ATHRILL_UART_ONCE) {
		const char *prompt = NULL;

		length = snprintf(key, sizeof(key), "DEVICE_CONFIG_%s_RX_PROMPT", line->fixed->name);
		if (length < 0 || (size_t)length >= sizeof(key) ||
		    (ops->host_value(line->target, key, &prompt) == 0 && prompt &&
		     athrill_uart_set_prompt(line, prompt) != 0)) {
			fprintf(stderr, "%s: invalid input prompt\n", line->fixed->name);
			athrill_uart_line_close_file(line);
			return -1;
		}
	}
	return 0;
}

static inline sint32 athrill_uart_line_reset(AthrillUartLine *line)
{
	athrill_uart_line_close_file(line);
	line->serial = (AthrillDeviceBusSerial){0};
	line->inverted = FALSE;
	line->clocks = 0U;
	line->arriving = FALSE;
	line->from_chip.count = 0U;
	line->typed.count = 0U;
	line->listening = FALSE;
	line->warned = FALSE;
	line->started = FALSE;
	line->since = 0U;
	line->next_key = 0U;
	line->held = FALSE;
	memset(line->sent, 0, sizeof(line->sent));
	line->next_character = 0U;
	line->poll_at = 0U;
	line->flow.baud = 0U;
	line->cts = TRUE;
	line->dma_raised = FALSE;
	line->rx_dma = FALSE;
	line->tx_dma = FALSE;
	line->causes = 0U;
	sint32 result = athrill_uart_open_file(line);

	if (line->has_irq && line->fixed->interrupt == ATHRILL_UART_ON_CHANGE) {
		(void)line->target_ops->irq_set(line->target, line->irq, FALSE);
	}
	return result;
}

static inline void athrill_uart_line_destroy(AthrillUartLine *line)
{
	athrill_uart_line_close_file(line);
	*line = (AthrillUartLine){0};
}

#undef ATHRILL_UART_HAS
#undef ATHRILL_UART_FIELD

#endif
