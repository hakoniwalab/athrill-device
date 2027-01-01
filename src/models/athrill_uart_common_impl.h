/* SPDX-License-Identifier: MIT */
#ifndef ATHRILL_UART_COMMON_IMPL_H
#define ATHRILL_UART_COMMON_IMPL_H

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
	std_bool was_empty = !rx->count;
	uint16 word = 0U;

	if (!was_empty) {
		word = rx->characters[rx->head];
		rx->head = (rx->head + 1U) % fixed->rx_capacity;
		rx->count--;
	}
	if (!rx->count) {
		rx->waiting = FALSE;
	}
	return (AthrillUartRxTake){ word, was_empty, rx->count < level_to_clear, !rx->count };
}

static inline void athrill_uart_rx_wait(AthrillUartRx *rx, uint64 now, uint64 clocks)
{
	rx->waiting = rx->count && clocks;
	rx->timeout_at = rx->waiting ? athrill_uart_after(now, clocks) : 0U;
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

static inline void athrill_uart_tx_reset(AthrillUartTx *tx)
{
	*tx = (AthrillUartTx){ .characters = tx->characters };
}

/* The first bit above the index tells clear_waiting whether the active character occupies a place. */
#define ATHRILL_UART_TX_ACTIVE 1024U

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

#undef ATHRILL_UART_TX_ACTIVE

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
	AthrillDeviceIrqLine irq;
	std_bool has_irq;
	std_bool irq_high;
	std_bool rx_dma;
	std_bool tx_dma;
	const AthrillDeviceUartPeripheralOps *chip_ops;
	void *chip;
	const UartFlowOps *flow_ops;
	UartFlow flow;
	std_bool cts;
	std_bool bus;
	std_bool warned;
	AthrillDeviceBusSerial serial;
	std_bool listening;
	std_bool console;
	uint32 channel;
	std_bool (*console_read)(void *target, uint32 channel, uint64 since, uint8 *data);
	uint64 since;
	uint64 next_character;
	std_bool input_allowed;
	FILE *file;
	uint64 poll_at;
	uint8 prompt[64];
	uint8 sent[64];
	uint32 prompt_length;
	uint32 sent_length;
	std_bool waiting_prompt;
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

static inline void athrill_uart_line_format(AthrillUartLine *line, const AthrillUartFormat *format)
{
	line->serial = (AthrillDeviceBusSerial){
		.baud = format->baud,
		.data_bits = format->data_bits,
		.parity = (uint8)format->parity,
		.stop_half_bits = format->stop_half_bits
	};
	line->flow.baud = format->baud;
}

static inline void athrill_uart_line_listen(AthrillUartLine *line, std_bool on, uint64 now)
{
	if (line->listening == on) {
		return;
	}
	line->listening = on;
	if (on) {
		line->since = now;
	}
	if (line->bus && ATHRILL_UART_HAS(line->resources, AthrillDeviceResourceOps, bus_set_state, 27U)) {
		line->resources->bus_set_state(line->context, on ? ATHRILL_DEVICE_BUS_CAN_RECEIVE : 0U);
	}
}

static inline sint32 athrill_uart_receive_byte(void *context, uint8 data)
{
	AthrillUartLine *line = context;

	if (!line->listening || !line->entries.receive) {
		return -1;
	}
	return line->entries.receive(line->instance, data, athrill_uart_line_now(line)) ? 0 : -1;
}

static inline void athrill_uart_receive_bus(void *context, uint64 now, const AthrillDeviceBusFrame *frame)
{
	AthrillUartLine *line = context;

	if (!line->listening || !line->serial.baud || !line->entries.receive || !frame->size) {
		return;
	}
	if (!serial_line_matches(&line->serial, &frame->as.serial)) {
		serial_line_warn(&line->warned, line->fixed->name, &line->serial, &frame->as.serial);
		return;
	}
	uint16 word = frame->data[0];
	if (line->serial.data_bits == 9U && frame->size > 1U) {
		word |= (uint16)(frame->data[1] & 1U) << 8U;
	}
	(void)line->entries.receive(line->instance, word, now);
}

static inline void athrill_uart_prompt_byte(AthrillUartLine *line, uint8 data, uint64 now, uint64 clocks)
{
	uint32 length = line->prompt_length;

	if (!line->waiting_prompt) {
		return;
	}
	if (line->sent_length == length) {
		memmove(line->sent, line->sent + 1U, length - 1U);
		line->sent_length--;
	}
	line->sent[line->sent_length++] = data;
	if (line->sent_length == length && memcmp(line->sent, line->prompt, length) == 0) {
		line->waiting_prompt = FALSE;
		line->poll_at = athrill_uart_after(now, clocks);
	}
}

static inline void athrill_uart_line_show(AthrillUartLine *line, AthrillUartMoment moment, uint16 word, uint64 now,
	uint64 clocks)
{
	const AthrillUartFixed *fixed = line->fixed;
	uint8 bytes[] = { (uint8)word, (uint8)((word >> 8U) & 1U) };

	if (moment == ATHRILL_UART_NEVER) {
		return;
	}
	if (line->console && fixed->console == moment) {
		if (line->target_ops->console_write(line->target, line->channel, bytes[0]) == 0) {
			athrill_uart_prompt_byte(line, bytes[0], now, clocks);
		}
	}
	if (line->chip_ops && fixed->chip == moment) {
		(void)line->chip_ops->receive_byte(line->chip, bytes[0]);
	}
	if (line->bus && line->serial.baud && fixed->bus == moment &&
	    ATHRILL_UART_HAS(line->resources, AthrillDeviceResourceOps, bus_submit, 27U)) {
		AthrillDeviceBusFrame frame = { .data = bytes, .size = line->serial.data_bits == 9U ? 2U : 1U };

		frame.as.serial = line->serial;
		(void)line->resources->bus_submit(line->context, now, clocks, &frame);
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
	line->sent_length = 0U;
}

static inline AthrillUartInput athrill_uart_line_take(AthrillUartLine *line, uint64 now, uint64 clocks)
{
	uint8 data;

	if (!line->listening || now < line->next_character) {
		return (AthrillUartInput){0};
	}
	if (line->file && !line->waiting_prompt && now >= line->poll_at) {
		int c = fgetc(line->file);

		if (c != EOF) {
			line->next_character = athrill_uart_after(now, clocks);
			if (c == '\n' && line->prompt_length) {
				/* A final newline needs no further prompt to close the file. */
				int next = fgetc(line->file);

				if (next == EOF || ungetc(next, line->file) == EOF) {
					athrill_uart_line_close_file(line);
				} else {
					line->waiting_prompt = TRUE;
					line->sent_length = 0U;
				}
			}
			return (AthrillUartInput){ TRUE, (uint8)c };
		}
		if (ferror(line->file)) {
			fprintf(stderr, "%s: cannot read input file\n", line->fixed->name);
			athrill_uart_line_close_file(line);
		} else if (line->fixed->input_file == ATHRILL_UART_GROWS) {
			clearerr(line->file);
			line->poll_at = athrill_uart_after(now, line->fixed->file_poll);
		} else {
			athrill_uart_line_close_file(line);
		}
	}
	if (line->console_read && line->console_read(line->target, line->channel, line->since, &data)) {
		line->next_character = athrill_uart_after(now, clocks);
		return (AthrillUartInput){ TRUE, data };
	}
	return (AthrillUartInput){0};
}

static inline void athrill_uart_line_hold(AthrillUartLine *line, uint64 until)
{
	if (until > line->next_character) {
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

static inline std_bool athrill_uart_line_cts(const AthrillUartLine *line)
{
	return line->cts;
}

static inline void athrill_uart_line_interrupt(AthrillUartLine *line, std_bool high)
{
	if (!line->has_irq) {
		return;
	}
	if (line->irq_high == high) {
		if (!high || line->fixed->interrupt != ATHRILL_UART_AGAIN_WHILE_HIGH ||
		    !line->target_ops->irq_is_active || line->target_ops->irq_is_active(line->target, line->irq)) {
			return;
		}
	}
	line->irq_high = high;
	(void)line->target_ops->irq_set(line->target, line->irq, high);
}

static inline void athrill_uart_line_dma(AthrillUartLine *line, std_bool receive, std_bool high)
{
	std_bool *level = receive ? &line->rx_dma : &line->tx_dma;

	if (!line->fixed->dma || *level == high) {
		return;
	}
	*level = high;
	if (ATHRILL_UART_HAS(line->resources, AthrillDeviceResourceOps, dma_request, 14U)) {
		(void)line->resources->dma_request(line->context, receive ? "rx" : "tx", high);
	}
}

static inline void athrill_uart_line_request_tick(AthrillUartLine *line)
{
	if (ATHRILL_UART_HAS(line->resources, AthrillDeviceResourceOps, request_tick, 19U)) {
		line->resources->request_tick(line->context);
	}
}

static inline void athrill_uart_line_end_batch(AthrillUartLine *line)
{
	line->target_ops->end_batch(line->target);
}

static inline uint64 athrill_uart_earlier(uint64 interval, uint64 now, uint64 at)
{
	uint64 next = at > now ? at - now : 1U;

	return next < interval ? next : interval;
}

static inline uint64 athrill_uart_next_event(const AthrillUartRx *rx, const AthrillUartTx *tx,
	const AthrillUartLine *line, std_bool can_send, std_bool can_receive, uint64 now)
{
	uint64 interval = ATHRILL_DEVICE_NO_EVENT;

	if (can_send && tx->sending) {
		interval = athrill_uart_earlier(interval, now, tx->ends_at);
	}
	if (rx->waiting) {
		interval = athrill_uart_earlier(interval, now, rx->timeout_at);
	}
	if (can_receive && line->listening) {
		uint64 next = line->next_character;

		if (line->console_read && now < next) {
			interval = athrill_uart_earlier(interval, now, next);
		}
		if (line->file && !line->waiting_prompt) {
			if (line->poll_at > next) {
				next = line->poll_at;
			}
			interval = athrill_uart_earlier(interval, now, next);
		}
	}
	return interval;
}

static inline sint32 athrill_uart_line_create(AthrillUartLine *line, const AthrillUartFixed *fixed,
	const AthrillDeviceCreateArgs *args)
{
	const AthrillDeviceTargetOps *ops = args->target_ops;

	*line = (AthrillUartLine){ .fixed = fixed, .target_ops = ops, .target = args->target, .node = args->node,
		.cts = TRUE };
	if (!ATHRILL_UART_HAS(ops, AthrillDeviceTargetOps, end_batch, 10U) ||
	    !ops->time_now || !ops->time_frequency_hz ||
	    (fixed->needs_interrupt == ATHRILL_UART_REQUIRED && !ops->irq_set)) {
		fprintf(stderr, "%s: missing target operation\n", fixed->name);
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

static inline void athrill_uart_connect_console(AthrillUartLine *line, uint32 channel)
{
	const AthrillDeviceTargetOps *ops = line->target_ops;

	if (line->fixed->console != ATHRILL_UART_NEVER && !ops->console_write) {
		return;
	}
	line->channel = channel;
	if (line->bus) {
		line->console = TRUE;
		return;
	}
	if (!ATHRILL_UART_HAS(line->resources, AthrillDeviceResourceOps, console_listen, 17U) ||
	    line->resources->console_listen(line->context, channel, athrill_uart_receive_byte, line) != 0) {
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

	if (ops->struct_size < sizeof(*ops) || !ops->receive_byte ||
	    !ATHRILL_UART_HAS(line->resources, AthrillDeviceResourceOps, uart_listen, 13U) ||
	    line->resources->uart_listen(line->context, athrill_uart_receive_byte, line) != 0) {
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
	line->instance = instance;
	if (fixed->needs_interrupt != ATHRILL_UART_UNUSED && line->target_ops->irq_set &&
	    ATHRILL_UART_FIELD(ops, AthrillDeviceResourceOps, get_interrupt)) {
		line->has_irq = ops->get_interrupt(line->context, NULL, 0U, &line->irq) == 0;
	}
	if (!line->has_irq && fixed->needs_interrupt == ATHRILL_UART_REQUIRED) {
		fprintf(stderr, "%s: missing interrupt\n", fixed->name);
		return -1;
	}
	if (peers->chip != ATHRILL_UART_UNUSED &&
	    ATHRILL_UART_HAS(ops, AthrillDeviceResourceOps, get_uart_peripheral, 13U) &&
	    ops->get_uart_peripheral(line->context, 0U, &line->chip_ops, &line->chip) != 0) {
		line->chip_ops = NULL;
		line->chip = NULL;
	}
	if (ATHRILL_UART_HAS(ops, AthrillDeviceResourceOps, bus_connect, 27U)) {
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
		athrill_uart_connect_console(line, peers->channel);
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
	line->listening = FALSE;
	line->warned = FALSE;
	line->since = 0U;
	line->next_character = 0U;
	line->poll_at = 0U;
	line->flow.baud = 0U;
	line->flow.rts = FALSE;
	line->cts = TRUE;
	line->rx_dma = FALSE;
	line->tx_dma = FALSE;
	line->irq_high = FALSE;
	sint32 result = athrill_uart_open_file(line);

	if (line->has_irq) {
		(void)line->target_ops->irq_set(line->target, line->irq, FALSE);
	}
	return result;
}

static inline void athrill_uart_line_destroy(AthrillUartLine *line)
{
	athrill_uart_line_close_file(line);
	line->entries = (AthrillUartEntries){0};
	athrill_uart_line_listen(line, FALSE, 0U);
	if (line->flow_ops) {
		line->flow_ops->bind(line->chip, NULL);
	}
	*line = (AthrillUartLine){0};
}

#undef ATHRILL_UART_HAS
#undef ATHRILL_UART_FIELD

#endif
