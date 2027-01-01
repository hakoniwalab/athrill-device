/* SPDX-License-Identifier: MIT */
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
 *
 */
#include "models.h"
#include "gen/pl011_regs.h"
#include "gen/pl011_fixed.h"
#include "athrill_uart_state.h"

#include <stdlib.h>

#define PROMPT_MAX 64U

_Static_assert((uint32)PL011_FIFO_MAX == (uint32)PL011_RX_CAPACITY, "receive capacity");
_Static_assert((uint32)PL011_FIFO_MAX == (uint32)PL011_TX_CAPACITY, "transmit capacity");

typedef struct {
	AthrillUartLine line;
	uint64 base;
	uint32 periph_id;
	uint32 fifo_size;
	std_bool private_uart;
	std_bool cts;
	Pl011Regs regs;
	AthrillUartRx rx;
	AthrillUartTx tx;
	uint16 rx_storage[PL011_RX_CAPACITY];
	uint16 tx_storage[PL011_TX_CAPACITY];
	AthrillClockRate rate;
	uint64 frame_time;
	uint64 timeout_time;
	uint64 input_time;
	uint64 show_time;
} Pl011;

#include "gen/pl011_events.h"

static sint32 pl011_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	Pl011 *u = instance;
	Pl011Access access;
	uint32 word;

	if (result == NULL || !pl011_regs_access(u->base, address, size, &access)) {
		return -1;
	}
	word = pl011_event_read(u, access.offset);
	*result = pl011_regs_extract(&access, word);
	if (access.offset == PL011_DR) {
		athrill_uart_line_end_batch(&u->line);	/* there is room for the next character */
	}
	return 0;
}

static sint32 pl011_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	Pl011 *u = instance;
	Pl011Access access;
	uint32 word;

	if (!pl011_regs_access(u->base, address, size, &access)) {
		return -1;
	}
	word = pl011_regs_place(&access, data);
	pl011_event_write(u, access.offset, word);
	return 0;
}

static const AthrillDeviceMmioOps pl011_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), pl011_read, pl011_write
};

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
	u->rx.characters = u->rx_storage;
	u->tx.characters = u->tx_storage;
	u->private_uart = node->ops->get_property != NULL &&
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
		.console = u->private_uart ? ATHRILL_UART_UNUSED : ATHRILL_UART_OPTIONAL,
		.chip = u->private_uart ? ATHRILL_UART_OPTIONAL : ATHRILL_UART_UNUSED
	};

	return athrill_uart_line_connect(&u->line, args, &peers, &entries, u);
}

static sint32 pl011_reset(void *instance)
{
	return pl011_event_reset(instance);
}

#include "gen/pl011_state.h"

static void pl011_fields(void *instance, const AthrillStateIo *io)
{
	pl011_state_fields(instance, io);
}

static void pl011_loaded(void *instance)
{
	pl011_event_loaded(instance);
}

static const AthrillDeviceStateOps pl011_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "arm,pl011", 2, NULL, pl011_fields, pl011_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_pl011_uart_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "pl011-uart", "1", NULL,
	pl011_create, pl011_destroy, &pl011_mmio, NULL, NULL, NULL,
	pl011_connect, pl011_reset, pl011_tick, NULL, NULL, &pl011_state
};
