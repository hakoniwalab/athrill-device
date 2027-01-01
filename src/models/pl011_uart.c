/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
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
 * space there, as the configuration has no spaces in a value).
 *
 * On a bus between machines (athrill,bus) neither the console nor the file is
 * used: a character is on the bus from when it is written, for its time at the
 * speed of the divisors, and one is received at its arrival. The speed needs
 * the UART's clock: the clock-frequency of the node, or of its first clock.
 * The transmit FIFO is empty there too, so firmware is not held up when it
 * writes faster than the line: the characters wait on the bus.
 *
 * Revisions before r1p5 have FIFOs of 16. Later revisions have 32.
 *
 * A native child uses a timed TX FIFO and CTS/RTS instead of the console.
 * Left out: DMA, other modem lines, loopback, IrDA,
 * breaks, framing and parity errors.
 */
#include "models.h"
#include "gen/pl011_regs.h"
#include "gen/pl011_fixed.h"
#include "athrill_uart_state.h"

#include <stdlib.h>

typedef struct {
	AthrillUartLine line;
	uint64 base;
	const AthrillDeviceNode *node;
	uint32 periph_id;
	std_bool cts;
	uint32 fifo_size;
	uint64 frame_time, timeout_time, input_time, show_time;
	Pl011Regs regs;
	AthrillUartRx rx;
	AthrillUartTx tx;
	uint16 rx_storage[PL011_RX_CAPACITY];
	uint16 tx_storage[PL011_TX_CAPACITY];
	AthrillClockRate rate;
} Pl011;

#include "gen/pl011_events.h"
#include "gen/pl011_state.h"

static sint32 pl011_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	Pl011 *u = instance;
	Pl011Access access;

	if (result == NULL || !pl011_regs_access(u->base, address, size, &access)) {
		return -1;
	}
	*result = pl011_regs_extract(&access, pl011_event_read(u, access.offset));
	return 0;
}

static sint32 pl011_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	Pl011 *u = instance;
	Pl011Access access;

	if (!pl011_regs_access(u->base, address, size, &access)) {
		return -1;
	}
	pl011_event_write(u, access.offset, pl011_regs_place(&access, data));
	return 0;
}

static sint32 pl011_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	Pl011 *u = instance;

	if (athrill_uart_line_has_chip(&u->line)) {
		result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	}
	pl011_event_tick(u, clock);
	result->next_event_interval = pl011_event_next_event(u, clock);
	return 0;
}

static sint32 pl011_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Pl011 *u = calloc(1U, sizeof(*u));

	if (u == NULL || athrill_part_region(args->node, "pl011-uart", PL011_MINIMUM_REGION, &u->base) != 0) {
		free(u);
		return -1;
	}
	u->node = args->node;
	u->periph_id = athrill_part_number(args->node, PL011_PERIPH_ID_PROPERTY, PL011_PERIPH_ID_RESET);
	u->fifo_size = pl011_fifo_size(u->periph_id);
	if (athrill_uart_line_create(&u->line, &pl011_fixed, args) != 0) {
		free(u);
		return -1;
	}
	*instance = u;
	return 0;
}

static void pl011_destroy(void *instance)
{
	Pl011 *u = instance;

	athrill_uart_line_destroy(&u->line);
	free(u);
}

void athrill_device_pl011_release_console(void *instance)
{
	Pl011 *u = instance;

	athrill_uart_line_leave_terminal(&u->line);
}

static sint32 pl011_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	static const AthrillUartEntries entries = { pl011_event_receive, pl011_event_cts };
	Pl011 *u = instance;
	const AthrillUartPeers peers = {
		.console = athrill_part_has(u->node, "athrill,private-uart") ? ATHRILL_UART_UNUSED : ATHRILL_UART_OPTIONAL,
		.chip = athrill_part_has(u->node, "athrill,private-uart") ? ATHRILL_UART_OPTIONAL : ATHRILL_UART_UNUSED
	};

	u->rx.characters = u->rx_storage;
	u->tx.characters = u->tx_storage;
	return athrill_uart_line_connect(&u->line, args, &peers, &entries, u);
}

static sint32 pl011_reset(void *instance)
{
	return pl011_event_reset(instance);
}

static void pl011_fields(void *instance, const AthrillStateIo *io)
{
	pl011_state_fields(instance, io);
}

static void pl011_loaded(void *instance)
{
	pl011_event_loaded(instance);
}

static const AthrillDeviceMmioOps pl011_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), pl011_read, pl011_write
};

static const AthrillDeviceStateOps pl011_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "arm,pl011", 2, NULL,
	pl011_fields, pl011_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_pl011_uart_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "pl011-uart", "1", NULL,
	pl011_create, pl011_destroy, &pl011_mmio, NULL, NULL, NULL,
	pl011_connect, pl011_reset, pl011_tick, NULL, NULL, &pl011_state
};
