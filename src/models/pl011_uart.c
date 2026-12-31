/*
 * The Arm PrimeCell UART PL011 (arm,pl011), as documented in Arm's Technical
 * Reference Manual DDI 0183: the console of a Raspberry Pi 4 and of QEMU's
 * `virt` machine.
 *
 * Transmitter: a character reaches the host's console (channel 0) when it is
 * written, so the transmit FIFO is always empty and its interrupt is raised by
 * every character. Firmware that polls for room does not wait. A character
 * written while the UART or its transmitter is off is lost.
 *
 * Receiver: the FIFO, its trigger level, the receive and the receive timeout
 * interrupt and the overrun error. Characters arrive at 115200 baud, whatever
 * the divisors say.
 *
 * Input: the last listener on channel 0 takes debugger input and reads
 * terminal bytes stamped since the receiver first came on after reset.
 * The terminal waits while a file (DEVICE_CONFIG_PL011_RX_FILE) is typing.
 * With DEVICE_CONFIG_PL011_RX_PROMPT the file is typed as a person would: each line
 * starts when the text of that key has just been transmitted (%20 stands for a
 * space there, as Athrill's configuration has no spaces in a value).
 *
 * On a bus between machines (athrill,bus) neither the console nor the file is
 * used: a character is on the bus from when it is written, for its time at the
 * speed of the divisors, and one is received at its arrival. The speed needs
 * the UART's clock: the clock-frequency of the node, or of its first clock.
 * The transmit FIFO is empty there too, so firmware is not held up when it
 * writes faster than the line: the characters wait on the bus.
 *
 * The peripheral ID is that of the Raspberry Pi 4 (r1p5, FIFOs of 32), or the
 * node's arm,primecell-periphid; revisions before r1p5 have FIFOs of 16.
 *
 * A native child uses a timed TX FIFO and CTS/RTS instead of the console.
 * Left out: DMA, other modem lines, loopback, IrDA,
 * breaks, framing and parity errors.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "gen/pl011_regs.h"
#include "athrill_clock_rate.h"
#include "uart_line.h"

#include <stdio.h>
#include <stdlib.h>

#define PROMPT_MAX UART_LINE_PROMPT_MAX		/* for the test that includes this file */

_Static_assert((uint32)PL011_FIFO_MAX == (uint32)UART_MODEL_CAPACITY, "FIFO capacity");

static const UartInputText pl011_input = UART_LINE_INPUT("PL011");

typedef struct {
	UartLine line;
	const AthrillDeviceNode *node;
	uint64 base;
	AthrillDeviceIrqLine irq;
	std_bool irq_level;
	uint32 periph_id;
	uint32 fifo_size;
	Pl011Regs regs;
	UartReceive rx;
	UartTransmit tx;
	uint64 uart_clock_hz;
} Pl011;

static uint64 now(const Pl011 *u)
{
	return u->line.target_ops->time_now(u->line.target);
}

static uint64 pl011_divisor(const Pl011 *u)
{
	return (uint64)pl011_integer_divisor(u->regs.ibrd) * PL011_DIVISOR_SCALE + pl011_fractional_divisor(u->regs.fbrd);
}

/* The clocks of a number of bits on the line */
static uint64 bit_clocks(const Pl011 *u, uint32 bits)
{
	AthrillClockRate rate = { u->line.target_ops->time_frequency_hz(u->line.target) };

	if (u->line.child && pl011_integer_divisor(u->regs.ibrd)) {
		return athrill_clocks_of_counts_up(rate, bits * pl011_divisor(u), PL011_CLOCK_SCALE * u->uart_clock_hz);
	}
	return athrill_clocks_of_counts(rate, bits, PL011_BAUD);
}

/* The place the FIFO has: one character while it is off */
static uint32 fifo_depth(const Pl011 *u)
{
	return pl011_fifo_enabled(u->regs.lcr_h) ? u->fifo_size : 1U;
}

/* The number of characters that raises the receive interrupt */
static uint32 trigger(const Pl011 *u, uint32 eighths)
{
	return pl011_fifo_enabled(u->regs.lcr_h) ? (u->fifo_size * eighths) / 8U : 1U;
}

static uint32 receive_trigger(const Pl011 *u)
{
	return trigger(u, pl011_receive_eighths(u->regs.ifls));
}

static std_bool receiver_is_on(const Pl011 *u)
{
	return pl011_enabled(u->regs.cr) && pl011_receiver_enabled(u->regs.cr);
}

/* Whether the next character of the terminal or the file may come */
static std_bool can_receive(const Pl011 *u)
{
	return receiver_is_on(u) && u->rx.count < fifo_depth(u);
}

static std_bool transmitter_is_on(const Pl011 *u)
{
	return pl011_enabled(u->regs.cr) && pl011_transmitter_enabled(u->regs.cr);
}

/* The transmit interrupt stays while no more characters than these wait */
static uint32 transmit_trigger(const Pl011 *u)
{
	return pl011_fifo_enabled(u->regs.lcr_h) ? trigger(u, pl011_transmit_eighths(u->regs.ifls)) : 0U;
}

static void update_irq(Pl011 *u)
{
	std_bool level = ((u->regs.ris & u->regs.imsc) != 0U) ? TRUE : FALSE;

	if (level != u->irq_level) {
		u->irq_level = level;
		(void)u->line.target_ops->irq_set(u->line.target, u->irq, level);
	}
}

static void update_rts(Pl011 *u)
{
	std_bool ready;

	if (!u->line.child) {
		return;
	}
	ready = receiver_is_on(u) && (pl011_automatic_rts(u->regs.cr) ?
		u->rx.count < receive_trigger(u) : pl011_rts(u->regs.cr));
	uart_line_rts(&u->line, ready);
}

static void start_tx(Pl011 *u)
{
	if (!uart_model_can_start(&u->tx) || !transmitter_is_on(u) || !pl011_integer_divisor(u->regs.ibrd) ||
	    (pl011_automatic_cts(u->regs.cr) && !u->line.cts)) {
		return;
	}
	uint32 bits = 1U + pl011_data_bits(u->regs.lcr_h) + 1U;
	bits += pl011_parity_enabled(u->regs.lcr_h);
	bits += pl011_two_stop_bits(u->regs.lcr_h);
	uint64 clock = now(u);
	uart_model_start(&u->tx, clock, bit_clocks(u, bits));
	u->line.resources->request_tick(u->line.context);
}

static void set_cts(void *instance, std_bool ready)
{
	Pl011 *u = instance;

	if (uart_line_cts(&u->line, ready)) {
		u->regs.ris |= PL011_RIS_CTS;
		update_irq(u);
		start_tx(u);
	}
}

static void finish_tx(Pl011 *u)
{
	UartFinishResult result = uart_model_finish(&u->tx, transmit_trigger(u));

	if (result.at_level_or_empty) {
		u->regs.ris |= PL011_RIS_TX;
	}
	uart_line_send(&u->line, result.data);
	update_irq(u);
	start_tx(u);
}

/* A character from the line; -1 when it is lost. */
static sint32 receive(void *instance, uint8 data)
{
	Pl011 *u = instance;
	uint64 clock = 0U;
	uint64 clocks = 0U;

	if (!receiver_is_on(u)) {
		return -1;
	}
	uint32 room = fifo_depth(u);
	if (u->rx.count < room) {
		clock = now(u);
		clocks = bit_clocks(u, PL011_TIMEOUT_BITS);
	}
	UartReceiveResult result = uart_model_receive(&u->rx, data, room, receive_trigger(u), PL011_DR_OE, clock, clocks);
	if (result.lost) {
		u->regs.ris |= PL011_RIS_OE;
		u->regs.rsr |= PL011_RSR_OE;
		update_irq(u);
		return -1;
	}
	if (result.reached) {
		u->regs.ris |= PL011_RIS_RX;
	}
	if (u->line.child) {
		u->line.resources->request_tick(u->line.context);
		update_rts(u);
	}
	update_irq(u);
	return 0;
}

static uint32 read_character(Pl011 *u)
{
	UartTakeResult result = uart_model_take(&u->rx, receive_trigger(u));

	if (result.was_empty) {
		return 0U;
	}
	update_rts(u);
	u->regs.rsr = pl011_receive_overrun(result.word) ? PL011_RSR_OE : 0U;
	if (result.below) {
		u->regs.ris &= ~PL011_RIS_RX;
	}
	if (result.empty) {
		u->regs.ris &= ~PL011_RIS_RT;
	}
	update_irq(u);
	return result.word;
}

/* The line as the registers set it, for a bus between machines; baud 0: no divisor yet */
static AthrillDeviceBusSerial line_settings(const Pl011 *u)
{
	AthrillDeviceBusSerial line = {0};

	if (pl011_integer_divisor(u->regs.ibrd) != 0U) {
		line.baud = (uint32)((u->uart_clock_hz * PL011_CLOCK_SCALE) / pl011_divisor(u));
	}
	line.data_bits = (uint8)pl011_data_bits(u->regs.lcr_h);
	line.parity = (uint8)pl011_parity(u->regs.lcr_h);
	line.stop_half_bits = (uint8)pl011_stop_half_bits(u->regs.lcr_h);
	return line;
}

static void bus_submit(Pl011 *u, uint8 data)
{
	AthrillDeviceBusSerial settings = line_settings(u);
	AthrillClockRate rate;
	uint64 bits;
	uint64 clocks;

	if (settings.baud == 0U) {
		return;		/* without a divisor the transmitter has no clock */
	}
	data &= (uint8)pl011_data_mask(u->regs.lcr_h);
	bits = 1U + settings.data_bits + ((settings.parity != 0U) ? 1U : 0U) +
		(settings.stop_half_bits / 2U);
	/* a bit takes 16 * (ibrd + fbrd / 64) clocks of the UART */
	rate.hz = u->line.target_ops->time_frequency_hz(u->line.target);
	clocks = athrill_clocks_of_counts(rate, bits * pl011_divisor(u), PL011_CLOCK_SCALE * u->uart_clock_hz);
	uart_line_submit(&u->line, settings, data, now(u), clocks);
}

/* A character from another machine, at its arrival */
static void bus_received(void *instance, uint64 clock, const AthrillDeviceBusFrame *frame)
{
	Pl011 *u = instance;
	const AthrillDeviceBusSerial line = line_settings(u);
	char name[32];

	(void)clock;
	if (!serial_line_matches(&line, &frame->as.serial)) {
		(void)snprintf(name, sizeof(name), "PL011 at 0x%llx", (unsigned long long)u->base);
		serial_line_warn(&u->line.bus.bus_warned, name, &line, &frame->as.serial);
		return;
	}
	(void)receive(u, frame->data[0]);
}

static const AthrillDeviceBusListenerOps bus_listener = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceBusListenerOps), bus_received, NULL
};

static void transmit(Pl011 *u, uint8 data)
{
	if (!transmitter_is_on(u)) {
		return;
	}
	if (u->line.child) {
		UartPutResult result = uart_model_put(&u->tx, data, fifo_depth(u), transmit_trigger(u));

		if (!result.lost) {
			if (result.above) {
				u->regs.ris &= ~PL011_RIS_TX;
			}
			start_tx(u);
			update_irq(u);
		}
		return;
	}
	if (u->line.on_bus) {
		bus_submit(u, data);
	}
	else if (!u->line.private_uart) {
		(void)u->line.target_ops->console_write(u->line.target, 0U, data);
	}
	u->regs.ris |= PL011_RIS_TX;
	update_irq(u);
	if (uart_line_transmitted(&u->line, data)) {
		u->line.typing.next_character = now(u) + bit_clocks(u, PL011_BITS_PER_CHARACTER);
	}
}

static void empty_fifo(Pl011 *u)
{
	uart_model_clear_receive(&u->rx);
	u->regs.ris &= ~(PL011_RIS_RX | PL011_RIS_RT);
}

static sint32 pl011_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	Pl011 *u = instance;
	Pl011Access access;
	Pl011Values values;
	Pl011Register action;
	uint32 word;

	if (result == NULL || !pl011_regs_access(u->base, address, size, &access)) {
		return -1;
	}
	values.fr_cts = u->line.cts;
	values.fr_busy = u->tx.tx_count != 0U;
	values.fr_rxfe = u->rx.count == 0U;
	values.fr_txff = u->tx.tx_count >= fifo_depth(u);
	values.fr_rxff = u->rx.count == fifo_depth(u);
	values.fr_txfe = u->tx.tx_count == 0U;
	values.mis = u->regs.ris & u->regs.imsc;
	values.periph_id = u->periph_id;
	action = pl011_regs_read(&u->regs, &values, access.offset, &word);
	if (action == PL011_DR) {
		word = read_character(u);
	}
	*result = pl011_regs_extract(&access, word);
	if (action == PL011_DR) {
		u->line.target_ops->end_batch(u->line.target);	/* there is room for the next character */
	}
	return 0;
}

static sint32 pl011_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	Pl011 *u = instance;
	Pl011Access access;
	uint32 word, fifo_was_on, tx_irq_was_on;

	if (!pl011_regs_access(u->base, address, size, &access)) {
		return -1;
	}
	word = pl011_regs_place(&access, data);
	fifo_was_on = pl011_fifo_enabled(u->regs.lcr_h);
	tx_irq_was_on = pl011_transmit_irq_enabled(u->regs.imsc);
	switch (pl011_regs_write(&u->regs, access.offset, word)) {
	case PL011_DR:
		transmit(u, (uint8)pl011_tx_data(word));
		break;
	case PL011_LCR_H:
		if (pl011_fifo_enabled(u->regs.lcr_h) != fifo_was_on) {
			empty_fifo(u);
			uart_model_clear_transmit(&u->tx);
		}
		if (u->line.child) {
			u->line.flow.baud = line_settings(u).baud;
			start_tx(u);
		}
		break;
	case PL011_IMSC:
		if (u->line.child && pl011_transmit_irq_enabled(u->regs.imsc) && !tx_irq_was_on && !u->tx.tx_count) {
			u->regs.ris |= PL011_RIS_TX;
		}
		break;
	case PL011_CR:
		/* Linux turns reception off to change the line settings. */
		if (!u->line.terminal.receiver_started && receiver_is_on(u)) {
			uart_line_start_receiver(&u->line.terminal, now(u));
		}
		uart_line_tell_bus(&u->line, receiver_is_on(u));
		start_tx(u);
		break;
	default:
		break;
	}
	update_rts(u);
	update_irq(u);
	u->line.target_ops->end_batch(u->line.target);	/* the next event may be another one now */
	return 0;
}

static const AthrillDeviceMmioOps pl011_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), pl011_read, pl011_write
};

static void type_from_file(Pl011 *u, uint64 clock)
{
	uint8 data;

	if (uart_line_character_due(&u->line, clock) && can_receive(u) && uart_line_take_character(&u->line, &data)) {
		(void)receive(u, data);
		uart_line_typed(&u->line, data, clock + bit_clocks(u, PL011_BITS_PER_CHARACTER));
	}
}

static void read_terminal(Pl011 *u, uint64 clock)
{
	uint8 data;

	if (uart_line_key_due(&u->line, clock) && can_receive(u) && uart_line_take_key(&u->line, 0U, clock, &data)) {
		(void)receive(u, data);
		u->line.terminal.next_terminal = clock + bit_clocks(u, PL011_BITS_PER_CHARACTER);
	}
}

static sint32 pl011_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	Pl011 *u = instance;
	uint64 interval = ATHRILL_DEVICE_NO_EVENT;

	if (u->line.child) {
		result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
		if (u->tx.tx_due && clock >= u->tx.tx_due) {
			finish_tx(u);
		}
	}
	type_from_file(u, clock);
	read_terminal(u, clock);
	if (uart_model_timeout(&u->rx, clock)) {
		u->regs.ris |= PL011_RIS_RT;
		update_irq(u);
	}
	if (u->rx.timeout_armed) {
		interval = uart_model_earliest(clock, interval, u->rx.timeout_clock);
	}
	if (u->tx.tx_due) {
		interval = uart_model_earliest(clock, interval, u->tx.tx_due);
	}
	result->next_event_interval = uart_line_earliest(&u->line, can_receive(u), clock, interval);
	return 0;
}

static sint32 pl011_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	Pl011 *u;
	uint64 size;
	const void *property;
	uint32 length;

	if ((ops == NULL) || (ops->time_now == NULL) || (ops->time_frequency_hz == NULL) || (ops->irq_set == NULL) ||
	    (ops->console_write == NULL) || (ops->end_batch == NULL) ||
	    (node->ops->struct_size < sizeof(AthrillDeviceNodeOps)) || (node->ops->get_reg == NULL)) {
		return -1;
	}
	u = calloc(1U, sizeof(*u));
	if (u == NULL) {
		return -1;
	}
	u->line.target_ops = ops;
	u->line.target = args->target;
	u->node = node;
	u->line.private_uart = node->ops->get_property != NULL &&
		node->ops->get_property(node->context, "athrill,private-uart", &property, &length) == 0;
	if ((node->ops->get_reg(node->context, 0U, &u->base, &size) != 0) || (size < PL011_MINIMUM_REGION)) {
		fprintf(stderr, "PL011 %s: needs a reg of at least 0x%x bytes\n", node->path, (unsigned)PL011_MINIMUM_REGION);
		free(u);
		return -1;
	}
	if ((node->ops->get_u32 == NULL) ||
	    (node->ops->get_u32(node->context, PL011_PERIPH_ID_PROPERTY, 0U, &u->periph_id) != 0)) {
		u->periph_id = PL011_PERIPH_ID_RESET;
	}
	u->fifo_size = pl011_fifo_size(u->periph_id);
	*instance = u;
	return 0;
}

static void pl011_destroy(void *instance)
{
	Pl011 *u = instance;

	uart_line_close_input(&u->line);
	free(u);
}

static sint32 connect_bus(Pl011 *u, const AthrillDeviceConnectArgs *args)
{
	sint32 connected = uart_line_connect_bus(args, &bus_listener, u);

	if (connected != 1) {
		return connected;
	}
	u->uart_clock_hz = uart_clock(u->node, args);
	if (u->uart_clock_hz == 0U) {
		fprintf(stderr, "ERROR: PL011 %s: on a bus it needs a clock-frequency, its own or that of its first clock\n",
			u->node->path);
		return -1;
	}
	u->line.resources = args->resources;
	u->line.context = args->context;
	u->line.on_bus = TRUE;
	return 0;
}

void athrill_device_pl011_release_console(void *instance)
{
	Pl011 *u = instance;

	u->line.console_read = NULL;
	u->line.terminal.next_terminal = 0U;
}

static sint32 pl011_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Pl011 *u = instance;
	const AthrillDeviceUartPeripheralOps *child_ops;

	if (args->resources->get_interrupt(args->context, NULL, 0U, &u->irq) != 0) {
		return -1;
	}
	if (connect_bus(u, args) != 0) {
		return -1;
	}
	if (u->line.private_uart && uart_line_find_child(args, 0U, &child_ops, &u->line.child)) {
		u->uart_clock_hz = uart_clock(u->node, args);
		if (!u->uart_clock_hz || child_ops->struct_size < sizeof(UartFlowOps) ||
		    !uart_line_bind(&u->line, args, child_ops, receive, u, set_cts)) {
			return -1;
		}
	}
	if (!u->line.private_uart && !u->line.on_bus &&
	    args->resources->struct_size >= offsetof(AthrillDeviceResourceOps, console_listen) +
	    sizeof(args->resources->console_listen)) {
		(void)uart_line_listen(&u->line, args, 0U, receive, u);
	}
	return 0;
}

static sint32 pl011_reset(void *instance)
{
	Pl011 *u = instance;

	pl011_regs_reset(&u->regs);
	u->rx.overrun = FALSE;
	u->tx.tx_head = 0U;
	uart_model_clear_transmit(&u->tx);
	empty_fifo(u);
	if (uart_line_reset(&u->line, &pl011_input) != 0) {
		return -1;
	}
	u->irq_level = FALSE;
	(void)u->line.target_ops->irq_set(u->line.target, u->irq, FALSE);
	return 0;
}

static void pl011_fields(void *instance, const AthrillStateIo *io)
{
	Pl011 *u = instance;

	ATHRILL_STATE_BOOL(io, u, irq_level);
	pl011_regs_state(&u->regs, io);
	uart_model_receive_state(&u->rx, io, u->fifo_size, PL011_DR_MASK);
	uart_line_terminal_state(&u->line.terminal, io);
	uart_line_input_state(&u->line, io, &pl011_input);
	uart_line_flow_state(&u->line, io);
	UartTransmitState tx = uart_model_transmit_state(&u->tx, io, u->fifo_size);
	if ((tx.tx_due && !tx.tx_count) || (tx.tx_count && !u->line.child)) {
		io->refuse(io->context, "invalid transmit queue");
	}
	uart_line_bus_state(&u->line.bus, io);
}

static const AthrillDeviceStateOps pl011_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "arm,pl011", 2, NULL, pl011_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_pl011_uart_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "pl011-uart", "1", NULL,
	pl011_create, pl011_destroy, &pl011_mmio, NULL, NULL, NULL,
	pl011_connect, pl011_reset, pl011_tick, NULL, NULL, &pl011_state
};
