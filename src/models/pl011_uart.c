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
#include "athrill_clock_rate.h"
#include "input_file.h"
#include "serial_line.h"
#include "uart_flow.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PL011_SIZE 0x1000U
#define PL011_DR 0x000U
#define PL011_RSR 0x004U
#define PL011_FR 0x018U
#define PL011_ILPR 0x020U
#define PL011_IBRD 0x024U
#define PL011_FBRD 0x028U
#define PL011_LCR_H 0x02CU
#define PL011_CR 0x030U
#define PL011_IFLS 0x034U
#define PL011_IMSC 0x038U
#define PL011_RIS 0x03CU
#define PL011_MIS 0x040U
#define PL011_ICR 0x044U
#define PL011_DMACR 0x048U
#define PL011_PERIPH_ID 0xFE0U
#define PL011_CELL_ID 0xFF0U

#define DR_OE (1U << 11)
#define RSR_OE (1U << 3)
#define FR_RXFE (1U << 4)
#define FR_CTS (1U << 0)
#define FR_BUSY (1U << 3)
#define FR_TXFF (1U << 5)
#define FR_RXFF (1U << 6)
#define FR_TXFE (1U << 7)
#define LCR_H_PEN (1U << 1)
#define LCR_H_EPS (1U << 2)
#define LCR_H_STP2 (1U << 3)
#define LCR_H_FEN (1U << 4)
#define LCR_H_WLEN_SHIFT 5U
#define CR_UARTEN (1U << 0)
#define CR_TXE (1U << 8)
#define CR_RXE (1U << 9)
#define CR_RTS (1U << 11)
#define CR_RTSEN (1U << 14)
#define CR_CTSEN (1U << 15)
#define INT_CTS (1U << 1)
#define INT_RX (1U << 4)
#define INT_TX (1U << 5)
#define INT_RT (1U << 6)
#define INT_OE (1U << 10)
#define INT_ALL 0x7FFU

#define CR_RESET (CR_RXE | CR_TXE)
#define IFLS_RESET 0x12U
#define PERIPH_ID_RESET 0x00341011U
#define CELL_ID 0xB105F00DU
#define FIFO_MAX 32U
#define BAUD 115200U
#define BITS_PER_CHARACTER 10U
#define TIMEOUT_BITS 32U
#define PROMPT_MAX 64U

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	uint64 base;
	AthrillDeviceIrqLine irq;
	std_bool irq_level;
	uint32 periph_id;
	uint32 fifo_size;
	uint32 ilpr, ibrd, fbrd, lcr_h, cr, ifls, imsc, ris, dmacr, rsr;
	uint16 fifo[FIFO_MAX];		/* as DR gives them, with the error bits */
	uint32 head, count;
	std_bool overrun;		/* a character was lost: the next one says so */
	std_bool timeout_armed;
	uint64 timeout_clock;
	std_bool (*console_read)(void *target, uint32 channel, uint64 since, uint8 *data);
	std_bool receiver_started;
	uint64 since;
	uint64 next_terminal;
	std_bool terminal_pending;
	uint8 terminal_byte;
	FILE *file;
	std_bool typing;		/* the file's current line is on its way */
	uint64 next_character;
	char prompt[PROMPT_MAX];
	char sent[PROMPT_MAX];		/* the last characters transmitted */
	uint32 prompt_length;
	/* athrill,bus: the line goes to another machine */
	const AthrillDeviceResourceOps *resources;
	void *context;
	std_bool on_bus;
	std_bool private_uart;
	const UartFlowOps *child_ops;
	void *child;
	UartFlow flow;
	std_bool cts;
	uint8 tx[FIFO_MAX];
	uint32 tx_head, tx_count;
	uint64 tx_due;
	std_bool bus_receiving;		/* as last told to the bus */
	std_bool bus_warned;
	uint64 uart_clock_hz;
} Pl011;

static uint64 now(const Pl011 *u)
{
	return u->target_ops->time_now(u->target);
}

/* The clocks of a number of bits on the line */
static uint64 bit_clocks(const Pl011 *u, uint32 bits)
{
	AthrillClockRate rate = { u->target_ops->time_frequency_hz(u->target) };

	if (u->child && u->ibrd) {
		uint64 divisor = (uint64)u->ibrd * 64U + u->fbrd;

		return athrill_clocks_of_counts_up(rate, bits * divisor, 4U * u->uart_clock_hz);
	}
	return athrill_clocks_of_counts(rate, bits, BAUD);
}

/* The place the FIFO has: one character while it is off */
static uint32 fifo_depth(const Pl011 *u)
{
	return ((u->lcr_h & LCR_H_FEN) != 0U) ? u->fifo_size : 1U;
}

/* The number of characters that raises the receive interrupt */
static uint32 trigger(const Pl011 *u, uint32 select)
{
	static const uint32 eighths[8] = { 1U, 2U, 4U, 6U, 7U, 7U, 7U, 7U };	/* the last three are reserved */

	if ((u->lcr_h & LCR_H_FEN) == 0U) {
		return 1U;
	}
	return (u->fifo_size * eighths[select & 7U]) / 8U;
}

static uint32 receive_trigger(const Pl011 *u)
{
	return trigger(u, u->ifls >> 3U);
}

static std_bool receiver_is_on(const Pl011 *u)
{
	return (u->cr & (CR_UARTEN | CR_RXE)) == (CR_UARTEN | CR_RXE);
}

static std_bool transmitter_is_on(const Pl011 *u)
{
	return (u->cr & (CR_UARTEN | CR_TXE)) == (CR_UARTEN | CR_TXE);
}

/* The transmit interrupt stays while no more characters than these wait */
static uint32 transmit_trigger(const Pl011 *u)
{
	return ((u->lcr_h & LCR_H_FEN) != 0U) ? trigger(u, u->ifls) : 0U;
}

static void update_irq(Pl011 *u)
{
	std_bool level = ((u->ris & u->imsc) != 0U) ? TRUE : FALSE;

	if (level != u->irq_level) {
		u->irq_level = level;
		(void)u->target_ops->irq_set(u->target, u->irq, level);
	}
}

static void update_rts(Pl011 *u)
{
	std_bool ready;

	if (!u->child) {
		return;
	}
	ready = receiver_is_on(u) && ((u->cr & CR_RTSEN) ? u->count < receive_trigger(u) : (u->cr & CR_RTS) != 0U);
	if (ready != u->flow.rts) {
		u->flow.rts = ready;
		if (u->child_ops->rts_changed != NULL) {
			u->child_ops->rts_changed(u->child);
		}
	}
}

static void start_tx(Pl011 *u)
{
	if (!u->tx_due && u->tx_count && transmitter_is_on(u) && u->ibrd && (!(u->cr & CR_CTSEN) || u->cts)) {
		uint32 bits = 7U + ((u->lcr_h >> LCR_H_WLEN_SHIFT) & 3U);

		bits += (u->lcr_h & LCR_H_PEN) != 0U;
		bits += (u->lcr_h & LCR_H_STP2) != 0U;
		u->tx_due = now(u) + bit_clocks(u, bits);
		u->resources->request_tick(u->context);
	}
}

static void set_cts(void *instance, std_bool ready)
{
	Pl011 *u = instance;

	if (u->cts != ready) {
		u->cts = ready;
		u->ris |= INT_CTS;
		update_irq(u);
		start_tx(u);
	}
}

static void finish_tx(Pl011 *u)
{
	uint8 data = u->tx[u->tx_head];

	u->tx_head = (u->tx_head + 1U) % FIFO_MAX;
	u->tx_count--;
	u->tx_due = 0U;
	if (u->tx_count == transmit_trigger(u) || !u->tx_count) {
		u->ris |= INT_TX;
	}
	(void)u->child_ops->uart.receive_byte(u->child, data);
	update_irq(u);
	start_tx(u);
}

/* A character from the line; -1 when it is lost. */
static sint32 receive(void *instance, uint8 data)
{
	Pl011 *u = instance;
	uint32 value = data;

	if (!receiver_is_on(u)) {
		return -1;
	}
	if (u->count >= fifo_depth(u)) {
		u->overrun = TRUE;
		u->ris |= INT_OE;
		u->rsr |= RSR_OE;
		update_irq(u);
		return -1;
	}
	if (u->overrun) {
		value |= DR_OE;
		u->overrun = FALSE;
	}
	u->fifo[(u->head + u->count) % FIFO_MAX] = (uint16)value;
	u->count++;
	/* The interrupt comes with the change to the trigger level, not with the level. */
	if (u->count == receive_trigger(u)) {
		u->ris |= INT_RX;
	}
	u->timeout_armed = TRUE;
	u->timeout_clock = now(u) + bit_clocks(u, TIMEOUT_BITS);
	if (u->child) {
		u->resources->request_tick(u->context);
		update_rts(u);
	}
	update_irq(u);
	return 0;
}

static uint32 read_character(Pl011 *u)
{
	uint32 value;

	if (u->count == 0U) {
		return 0U;
	}
	value = u->fifo[u->head];
	u->head = (u->head + 1U) % FIFO_MAX;
	u->count--;
	update_rts(u);
	u->rsr = (value >> 8U) & 0xFU;
	if (u->count < receive_trigger(u)) {
		u->ris &= ~INT_RX;
	}
	if (u->count == 0U) {
		u->ris &= ~INT_RT;
		u->timeout_armed = FALSE;
	}
	update_irq(u);
	return value;
}

/* The line as the registers set it, for a bus between machines; baud 0: no divisor yet */
static AthrillDeviceBusSerial line_settings(const Pl011 *u)
{
	AthrillDeviceBusSerial line = {0};
	uint64 divisor = ((uint64)u->ibrd * 64U) + u->fbrd;

	if (u->ibrd != 0U) {
		line.baud = (uint32)((u->uart_clock_hz * 4U) / divisor);
	}
	line.data_bits = (uint8)(5U + ((u->lcr_h >> LCR_H_WLEN_SHIFT) & 3U));
	line.parity = ((u->lcr_h & LCR_H_PEN) == 0U) ? 0U : (((u->lcr_h & LCR_H_EPS) == 0U) ? 1U : 2U);
	line.stop_half_bits = ((u->lcr_h & LCR_H_STP2) != 0U) ? 4U : 2U;
	return line;
}

static void bus_submit(Pl011 *u, uint8 data)
{
	AthrillDeviceBusFrame frame = {0};
	AthrillClockRate rate;
	uint64 bits;
	uint64 clocks;

	frame.as.serial = line_settings(u);
	if (frame.as.serial.baud == 0U) {
		return;		/* without a divisor the transmitter has no clock */
	}
	data &= (uint8)((1U << frame.as.serial.data_bits) - 1U);
	frame.data = &data;
	frame.size = 1U;
	bits = 1U + frame.as.serial.data_bits + ((frame.as.serial.parity != 0U) ? 1U : 0U) +
		(frame.as.serial.stop_half_bits / 2U);
	/* a bit takes 16 * (ibrd + fbrd / 64) clocks of the UART */
	rate.hz = u->target_ops->time_frequency_hz(u->target);
	clocks = athrill_clocks_of_counts(rate, bits * (((uint64)u->ibrd * 64U) + u->fbrd), 4U * u->uart_clock_hz);
	(void)u->resources->bus_submit(u->context, now(u), clocks, &frame);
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
		serial_line_warn(&u->bus_warned, name, &line, &frame->as.serial);
		return;
	}
	(void)receive(u, frame->data[0]);
}

static const AthrillDeviceBusListenerOps bus_listener = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceBusListenerOps), bus_received, NULL
};

/* The bus asks at the start of a frame whether the receiver is on. */
static void tell_bus_state(Pl011 *u)
{
	std_bool receiving = receiver_is_on(u);

	if (u->on_bus && (receiving != u->bus_receiving)) {
		u->bus_receiving = receiving;
		u->resources->bus_set_state(u->context, receiving ? ATHRILL_DEVICE_BUS_CAN_RECEIVE : 0U);
	}
}

/* The file's next line may start when the prompt is the last that was transmitted. */
static void look_for_prompt(Pl011 *u, uint8 data)
{
	if ((u->file == NULL) || (u->prompt_length == 0U)) {
		return;
	}
	memmove(&u->sent[0], &u->sent[1], u->prompt_length - 1U);
	u->sent[u->prompt_length - 1U] = (char)data;
	if (!u->typing && (memcmp(u->sent, u->prompt, u->prompt_length) == 0)) {
		u->typing = TRUE;
		u->next_character = now(u) + bit_clocks(u, BITS_PER_CHARACTER);
	}
}

static void transmit(Pl011 *u, uint8 data)
{
	if (!transmitter_is_on(u)) {
		return;
	}
	if (u->child) {
		if (u->tx_count < fifo_depth(u)) {
			u->tx[(u->tx_head + u->tx_count) % FIFO_MAX] = data;
			u->tx_count++;
			if (u->tx_count > transmit_trigger(u)) {
				u->ris &= ~INT_TX;
			}
			start_tx(u);
			update_irq(u);
		}
		return;
	}
	if (u->on_bus) {
		bus_submit(u, data);
	}
	else if (!u->private_uart) {
		(void)u->target_ops->console_write(u->target, 0U, data);
	}
	u->ris |= INT_TX;
	update_irq(u);
	look_for_prompt(u, data);
}

static void empty_fifo(Pl011 *u)
{
	u->head = 0U;
	u->count = 0U;
	u->ris &= ~(INT_RX | INT_RT);
	u->timeout_armed = FALSE;
}

static uint32 flags(const Pl011 *u)
{
	uint32 value = FR_TXFE;

	if (u->cts) {
		value |= FR_CTS;
	}
	if (u->tx_count) {
		value = (value & ~FR_TXFE) | FR_BUSY;
		if (u->tx_count >= fifo_depth(u)) {
			value |= FR_TXFF;
		}
	}
	if (u->count == 0U) {
		value |= FR_RXFE;
	}
	if (u->count == fifo_depth(u)) {
		value |= FR_RXFF;
	}
	return value;
}

static uint32 read_register(Pl011 *u, uint32 offset)
{
	if (offset >= PL011_CELL_ID) {
		return (CELL_ID >> ((offset - PL011_CELL_ID) * 2U)) & 0xFFU;
	}
	if (offset >= PL011_PERIPH_ID) {
		return (u->periph_id >> ((offset - PL011_PERIPH_ID) * 2U)) & 0xFFU;
	}
	switch (offset) {
	case PL011_DR:
		return read_character(u);
	case PL011_RSR:
		return u->rsr;
	case PL011_FR:
		return flags(u);
	case PL011_ILPR:
		return u->ilpr;
	case PL011_IBRD:
		return u->ibrd;
	case PL011_FBRD:
		return u->fbrd;
	case PL011_LCR_H:
		return u->lcr_h;
	case PL011_CR:
		return u->cr;
	case PL011_IFLS:
		return u->ifls;
	case PL011_IMSC:
		return u->imsc;
	case PL011_RIS:
		return u->ris;
	case PL011_MIS:
		return u->ris & u->imsc;
	case PL011_DMACR:
		return u->dmacr;
	default:
		return 0U;
	}
}

static void write_register(Pl011 *u, uint32 offset, uint32 value)
{
	switch (offset) {
	case PL011_DR:
		transmit(u, (uint8)value);
		break;
	case PL011_RSR:
		u->rsr = 0U;
		break;
	case PL011_ILPR:
		u->ilpr = value & 0xFFU;
		break;
	case PL011_IBRD:
		u->ibrd = value & 0xFFFFU;
		break;
	case PL011_FBRD:
		u->fbrd = value & 0x3FU;
		break;
	case PL011_LCR_H:
		if (((u->lcr_h ^ value) & LCR_H_FEN) != 0U) {
			empty_fifo(u);
			u->tx_count = 0U;
			u->tx_due = 0U;
		}
		u->lcr_h = value & 0xFFU;
		if (u->child) {
			u->flow.baud = line_settings(u).baud;
			start_tx(u);
		}
		break;
	case PL011_CR:
		u->cr = value & 0xFF87U;
		/* Linux turns reception off to change the line settings. */
		if (!u->receiver_started && receiver_is_on(u)) {
			u->receiver_started = TRUE;
			u->since = now(u);
		}
		tell_bus_state(u);
		start_tx(u);
		break;
	case PL011_IFLS:
		u->ifls = value & 0x3FU;
		break;
	case PL011_IMSC:
		if (u->child && (value & INT_TX) && !(u->imsc & INT_TX) && !u->tx_count) {
			u->ris |= INT_TX;
		}
		u->imsc = value & INT_ALL;
		break;
	case PL011_ICR:
		u->ris &= ~value;
		break;
	case PL011_DMACR:
		u->dmacr = value & 7U;
		break;
	default:
		break;
	}
	update_rts(u);
	update_irq(u);
}

/* An access is within one register of 32 bits. */
static std_bool access_is_valid(const Pl011 *u, uint64 address, uint32 size)
{
	return ((size == 1U) || (size == 2U) || (size == 4U)) && (address >= u->base) &&
	       ((address - u->base + size) <= PL011_SIZE) && (((address & 3U) + size) <= 4U);
}

static sint32 pl011_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	Pl011 *u = instance;
	uint32 offset = (uint32)(address - u->base);
	uint64 mask;

	if ((result == NULL) || !access_is_valid(u, address, size)) {
		return -1;
	}
	mask = (1ULL << (size * 8U)) - 1U;
	*result = ((uint64)read_register(u, offset & ~3U) >> ((offset & 3U) * 8U)) & mask;
	if ((offset & ~3U) == PL011_DR) {
		u->target_ops->end_batch(u->target);	/* there is room for the next character */
	}
	return 0;
}

static sint32 pl011_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	Pl011 *u = instance;
	uint32 offset = (uint32)(address - u->base);
	uint64 mask;

	if (!access_is_valid(u, address, size)) {
		return -1;
	}
	mask = (1ULL << (size * 8U)) - 1U;
	write_register(u, offset & ~3U, (uint32)((data & mask) << ((offset & 3U) * 8U)));
	u->target_ops->end_batch(u->target);	/* the next event may be another one now */
	return 0;
}

static const AthrillDeviceMmioOps pl011_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), pl011_read, pl011_write
};

/* The next character of the file, when its time has come and there is room */
static void type_from_file(Pl011 *u, uint64 clock)
{
	int c;

	if (!u->typing || !receiver_is_on(u) || (u->count == fifo_depth(u)) || (clock < u->next_character)) {
		return;
	}
	c = fgetc(u->file);
	if (c == EOF) {
		(void)fclose(u->file);
		u->file = NULL;
		u->typing = FALSE;
		return;
	}
	(void)receive(u, (uint8)c);
	u->next_character = clock + bit_clocks(u, BITS_PER_CHARACTER);
	if ((c == '\n') && (u->prompt_length != 0U)) {
		u->typing = FALSE;
	}
}

static uint64 until(uint64 clock, uint64 event)
{
	return (event > clock) ? (event - clock) : 1U;
}

/* Leave the byte with the host until the FIFO has room. */
static void read_terminal(Pl011 *u, uint64 clock)
{
	if ((u->console_read == NULL) || u->typing || !receiver_is_on(u) || (u->count >= fifo_depth(u)) ||
	    (clock < u->next_terminal)) {
		return;
	}
	if (!u->terminal_pending && !u->console_read(u->target, 0U, u->since, &u->terminal_byte)) {
		return;
	}
	/* After a file line, only a waiting byte needs a deadline. */
	if (clock < u->next_character) {
		u->terminal_pending = TRUE;
		u->next_terminal = u->next_character;
		return;
	}
	u->terminal_pending = FALSE;
	(void)receive(u, u->terminal_byte);
	u->next_terminal = clock + bit_clocks(u, BITS_PER_CHARACTER);
}

static sint32 pl011_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	Pl011 *u = instance;
	uint64 interval = ATHRILL_DEVICE_NO_EVENT;

	if (u->child) {
		result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
		if (u->tx_due && clock >= u->tx_due) {
			finish_tx(u);
		}
	}
	type_from_file(u, clock);
	read_terminal(u, clock);
	if (u->timeout_armed && (clock >= u->timeout_clock)) {
		u->timeout_armed = FALSE;
		u->ris |= INT_RT;
		update_irq(u);
	}
	if (u->timeout_armed) {
		interval = until(clock, u->timeout_clock);
	}
	if (u->tx_due && until(clock, u->tx_due) < interval) {
		interval = until(clock, u->tx_due);
	}
	if (u->typing && receiver_is_on(u) && (u->count < fifo_depth(u)) && (until(clock, u->next_character) < interval)) {
		interval = until(clock, u->next_character);
	}
	/* An empty terminal needs no new deadline. The next arrival asks for a tick. */
	if (!u->typing && receiver_is_on(u) && (u->count < fifo_depth(u)) && (clock < u->next_terminal) &&
	    (u->next_terminal - clock < interval)) {
		interval = u->next_terminal - clock;
	}
	result->next_event_interval = interval;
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
	u->target_ops = ops;
	u->target = args->target;
	u->node = node;
	u->private_uart = node->ops->get_property != NULL &&
		node->ops->get_property(node->context, "athrill,private-uart", &property, &length) == 0;
	if ((node->ops->get_reg(node->context, 0U, &u->base, &size) != 0) || (size < 0x200U)) {
		fprintf(stderr, "PL011 %s: needs a reg of at least 0x200 bytes\n", node->path);
		free(u);
		return -1;
	}
	if ((node->ops->get_u32 == NULL) ||
	    (node->ops->get_u32(node->context, "arm,primecell-periphid", 0U, &u->periph_id) != 0)) {
		u->periph_id = PERIPH_ID_RESET;
	}
	u->fifo_size = (((u->periph_id >> 20U) & 0xFU) < 3U) ? 16U : 32U;
	*instance = u;
	return 0;
}

static void pl011_destroy(void *instance)
{
	Pl011 *u = instance;

	if (u->file != NULL) {
		(void)fclose(u->file);
	}
	free(u);
}

/* The bus of athrill,bus, when there is one; -1 when it cannot be used. */
static sint32 connect_bus(Pl011 *u, const AthrillDeviceConnectArgs *args)
{
	sint32 connected;

	if ((args->resources->struct_size < offsetof(AthrillDeviceResourceOps, get_fixed_clock) +
	     sizeof(args->resources->get_fixed_clock)) || (args->resources->bus_connect == NULL)) {
		return 0;
	}
	connected = args->resources->bus_connect(args->context, ATHRILL_DEVICE_BUS_SERIAL, &bus_listener, u);
	if (connected != 1) {
		return connected;
	}
	u->uart_clock_hz = uart_clock(u->node, args);
	if (u->uart_clock_hz == 0U) {
		fprintf(stderr, "ERROR: PL011 %s: on a bus it needs a clock-frequency, its own or that of its first clock\n",
			u->node->path);
		return -1;
	}
	u->resources = args->resources;
	u->context = args->context;
	u->on_bus = TRUE;
	return 0;
}

void athrill_device_pl011_release_console(void *instance)
{
	Pl011 *u = instance;

	u->console_read = NULL;
	u->next_terminal = 0U;
}

static sint32 pl011_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Pl011 *u = instance;
	const AthrillDeviceTargetOps *ops = u->target_ops;
	const AthrillDeviceUartPeripheralOps *child_ops;

	if (args->resources->get_interrupt(args->context, NULL, 0U, &u->irq) != 0) {
		return -1;
	}
	if (connect_bus(u, args) != 0) {
		return -1;
	}
	if (u->private_uart && args->resources->get_uart_peripheral(args->context, 0U, &child_ops, &u->child) == 0) {
		u->uart_clock_hz = uart_clock(u->node, args);
		if (!u->uart_clock_hz || child_ops->struct_size < sizeof(UartFlowOps) ||
		    args->resources->uart_listen(args->context, receive, u) != 0) {
			return -1;
		}
		u->resources = args->resources;
		u->context = args->context;
		u->child_ops = (const UartFlowOps *)child_ops;
		u->flow.controller = u;
		u->flow.set_cts = set_cts;
		u->child_ops->bind(u->child, &u->flow);
	}
	if (u->private_uart || u->on_bus ||
	    (args->resources->struct_size < offsetof(AthrillDeviceResourceOps, console_listen) +
	     sizeof(args->resources->console_listen))) {
		return 0;
	}
	if ((args->resources->console_listen != NULL) &&
	    (args->resources->console_listen(args->context, 0U, receive, u) == 0) &&
	    (ops->abi_minor >= 25U) &&
	    (ops->struct_size >= offsetof(AthrillDeviceTargetOps, console_read) + sizeof(u->console_read))) {
		u->console_read = ops->console_read;
	}
	return 0;
}

static const char *host_text(const Pl011 *u, const char *key)
{
	const char *text = NULL;

	if ((u->target_ops->host_value == NULL) || (u->target_ops->host_value(u->target, key, &text) != 0)) {
		return NULL;
	}
	return text;
}

static sint32 hex_digit(char c)
{
	if ((c >= '0') && (c <= '9')) {
		return c - '0';
	}
	if ((c >= 'A') && (c <= 'F')) {
		return (c - 'A') + 10;
	}
	return -1;
}

/* The prompt with its %XX decoded; -1 when it is empty, too long or has a wrong code. */
static sint32 set_prompt(Pl011 *u, const char *text)
{
	uint32 length = 0U;

	while (*text != '\0') {
		char c = *text;

		if (length == PROMPT_MAX) {
			return -1;
		}
		if (c == '%') {
			sint32 high = hex_digit(text[1]);
			sint32 low = (high < 0) ? -1 : hex_digit(text[2]);

			if (low < 0) {
				return -1;
			}
			c = (char)((high * 16) + low);
			text += 2;
		}
		u->prompt[length] = c;
		length++;
		text++;
	}
	u->prompt_length = length;
	return (length == 0U) ? -1 : 0;
}

/* The input file from its start; -1 when it cannot be used */
static sint32 open_file(Pl011 *u)
{
	const char *path = host_text(u, "DEVICE_CONFIG_PL011_RX_FILE");
	const char *prompt = host_text(u, "DEVICE_CONFIG_PL011_RX_PROMPT");

	if (u->file != NULL) {
		(void)fclose(u->file);
		u->file = NULL;
	}
	u->prompt_length = 0U;
	if ((path == NULL) || u->on_bus || u->private_uart) {
		return 0;
	}
	if ((prompt != NULL) && (set_prompt(u, prompt) != 0)) {
		fprintf(stderr, "PL011: DEVICE_CONFIG_PL011_RX_PROMPT needs 1 to %u characters, with %%XX for others\n", PROMPT_MAX);
		return -1;
	}
	u->file = fopen(path, "rb");
	if (u->file == NULL) {
		fprintf(stderr, "PL011: cannot open DEVICE_CONFIG_PL011_RX_FILE %s\n", path);
		return -1;
	}
	return 0;
}

static sint32 pl011_reset(void *instance)
{
	Pl011 *u = instance;

	u->ilpr = 0U;
	u->ibrd = 0U;
	u->fbrd = 0U;
	u->lcr_h = 0U;
	u->cr = CR_RESET;
	u->ifls = IFLS_RESET;
	u->imsc = 0U;
	u->ris = 0U;
	u->dmacr = 0U;
	u->rsr = 0U;
	u->overrun = FALSE;
	u->receiver_started = FALSE;
	u->since = 0U;
	u->next_terminal = 0U;
	u->terminal_pending = FALSE;
	u->bus_receiving = FALSE;	/* the runtime has reset the port */
	u->bus_warned = FALSE;
	u->tx_count = 0U;
	u->tx_head = 0U;
	u->tx_due = 0U;
	u->cts = FALSE;
	u->flow.rts = FALSE;
	u->flow.baud = 0U;
	empty_fifo(u);
	memset(u->sent, 0, sizeof(u->sent));
	if (open_file(u) != 0) {
		return -1;
	}
	u->typing = ((u->file != NULL) && (u->prompt_length == 0U)) ? TRUE : FALSE;
	u->next_character = 0U;
	u->irq_level = FALSE;
	(void)u->target_ops->irq_set(u->target, u->irq, FALSE);
	return 0;
}

/* The input file. It is closed for good at its end. */
typedef struct {
	std_bool reading;
	uint64 position;
	uint64 beginning;	/* the hash of what is before it */
} Pl011Input;

static std_bool input_fields(Pl011 *u, const AthrillStateIo *io)
{
	Pl011Input input = { u->file != NULL, (u->file != NULL) ? (uint64)ftell(u->file) : 0U, 0U };
	std_bool reading = ATHRILL_STATE_BOOL(io, &input, reading);
	uint64 position = ATHRILL_STATE_U64(io, &input, position);
	uint64 mine = input_file_beginning(reading ? u->file : NULL, position);

	input.beginning = mine;
	if (ATHRILL_STATE_U64(io, &input, beginning) != mine) {
		io->refuse(io->context, "DEVICE_CONFIG_PL011_RX_FILE: what was read of it has to be the same, the rest can differ");
	}
	if (reading && (u->file == NULL)) {
		io->refuse(io->context, "DEVICE_CONFIG_PL011_RX_FILE is missing");
	}
	if ((io->mode == ATHRILL_STATE_LOAD) && (u->file != NULL)) {
		if (reading) {
			(void)fseek(u->file, (long)position, SEEK_SET);
		} else {
			(void)fclose(u->file);
			u->file = NULL;
		}
	}
	return reading;
}

static void pl011_fields(void *instance, const AthrillStateIo *io)
{
	Pl011 *u = instance;

	ATHRILL_STATE_BOOL(io, u, irq_level);
	ATHRILL_STATE_U32(io, u, ilpr, 0xFFU);
	ATHRILL_STATE_U32(io, u, ibrd, 0xFFFFU);
	ATHRILL_STATE_U32(io, u, fbrd, 0x3FU);
	ATHRILL_STATE_U32(io, u, lcr_h, 0xFFU);
	uint32 cr = ATHRILL_STATE_U32(io, u, cr, 0xFF87U);
	if (cr & ~0xFF87U) {
		io->refuse(io->context, "invalid control register");
	}
	ATHRILL_STATE_U32(io, u, ifls, 0x3FU);
	ATHRILL_STATE_U32(io, u, imsc, INT_ALL);
	ATHRILL_STATE_U32(io, u, ris, INT_ALL);
	ATHRILL_STATE_U32(io, u, dmacr, 7U);
	ATHRILL_STATE_U32(io, u, rsr, RSR_OE);
	uint32 head = ATHRILL_STATE_U32(io, u, head, FIFO_MAX - 1U);
	uint32 count = ATHRILL_STATE_U32(io, u, count, u->fifo_size);
	for (uint32 i = 0U; i < count; i++) {
		uint16 data = ATHRILL_STATE_U16(io, u, fifo[(head + i) % FIFO_MAX], DR_OE | 0xFFU);
		if (data & ~(DR_OE | 0xFFU)) {
			io->refuse(io->context, "invalid receive character");
		}
	}
	ATHRILL_STATE_BOOL(io, u, overrun);
	ATHRILL_STATE_BOOL(io, u, timeout_armed);
	ATHRILL_STATE_U64(io, u, timeout_clock);
	ATHRILL_STATE_BOOL(io, u, receiver_started);
	ATHRILL_STATE_U64(io, u, since);
	ATHRILL_STATE_U64(io, u, next_terminal);
	ATHRILL_STATE_BOOL(io, u, terminal_pending);
	ATHRILL_STATE_U8(io, u, terminal_byte, UINT8_MAX);
	std_bool reading = input_fields(u, io);
	if (ATHRILL_STATE_BOOL(io, u, typing) && !reading) {
		io->refuse(io->context, "typing without an input file");
	}
	ATHRILL_STATE_U64(io, u, next_character);
	ATHRILL_STATE_BYTES(io, u, sent);
	ATHRILL_STATE_U32(io, u, flow.baud, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, u, flow.rts);
	ATHRILL_STATE_BOOL(io, u, cts);
	head = ATHRILL_STATE_U32(io, u, tx_head, FIFO_MAX - 1U);
	count = ATHRILL_STATE_U32(io, u, tx_count, u->fifo_size);
	for (uint32 i = 0U; i < count; i++) {
		ATHRILL_STATE_U8(io, u, tx[(head + i) % FIFO_MAX], UINT8_MAX);
	}
	uint64 due = ATHRILL_STATE_U64(io, u, tx_due);
	if ((due && !count) || (count && !u->child)) {
		io->refuse(io->context, "invalid transmit queue");
	}
	ATHRILL_STATE_BOOL(io, u, bus_receiving);
	ATHRILL_STATE_BOOL(io, u, bus_warned);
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
