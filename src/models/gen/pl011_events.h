/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */

static sint32 pl011_event_receive(void *instance, uint8 data);
static uint32 pl011_event_take(Pl011 *u);
static void pl011_event_transmit(Pl011 *u, uint8 data);
static void pl011_event_transmit_to_chip(Pl011 *u, uint8 data);
static void pl011_event_start(Pl011 *u);
static void pl011_event_finish(Pl011 *u);
static void pl011_event_cts(void *instance, std_bool ready);
static void pl011_event_interrupt(Pl011 *u);
static void pl011_event_rts(Pl011 *u);

static sint32 pl011_event_receive(void *instance, uint8 data)
{
	Pl011 *u = instance;

	if (!receiver_is_on(u)) {
		return -1; /* R01 */
	}
	uint64 clock = now(u);
	uint64 clocks = pl011_timeout_clocks(u);
	UartReceiveResult result = uart_model_receive(&u->rx, data, fifo_depth(u), receive_trigger(u), PL011_DR_OE, clock, clocks); /* R02, R03, R05 */
	if (result.lost) {
		u->regs.ris |= PL011_RIS_OE;
		u->regs.rsr |= PL011_RSR_OE;
		pl011_event_interrupt(u);
		return -1; /* R02 */
	}
	if (result.reached) {
		u->regs.ris |= PL011_RIS_RX; /* R04 */
	}
	if (u->line.child) {
		pl011_request_tick(u);
		pl011_event_rts(u); /* R05, S01 */
	}
	pl011_event_interrupt(u);
	return 0; /* R05, I01 */
}

static uint32 pl011_event_take(Pl011 *u)
{
	UartTakeResult result = uart_model_take(&u->rx, receive_trigger(u)); /* R06 */
	if (result.was_empty) {
		return 0; /* R06 */
	}
	pl011_event_rts(u); /* S01 */
	u->regs.rsr = receive_errors(result.word); /* R06 */
	if (result.below) {
		u->regs.ris &= ~PL011_RIS_RX; /* R06 */
	}
	if (result.empty) {
		u->regs.ris &= ~PL011_RIS_RT; /* R07 */
	}
	pl011_event_interrupt(u);
	return result.word; /* R07, I01 */
}

static void pl011_event_transmit(Pl011 *u, uint8 data)
{
	if (!transmitter_is_on(u)) {
		return; /* T01 */
	}
	if (u->line.child) {
		pl011_event_transmit_to_chip(u, data);
		return; /* T05 */
	}
	if (u->line.on_bus) {
		bus_submit(u, data); /* T03 */
	}
	if (!u->line.on_bus && !u->line.private_uart) {
		pl011_write_console(u, data); /* T02 */
	}
	u->regs.ris |= PL011_RIS_TX;
	pl011_event_interrupt(u); /* T04, I01 */
	pl011_transmitted(u, data); /* P01, P02 */
}

static void pl011_event_transmit_to_chip(Pl011 *u, uint8 data)
{
	UartPutResult result = uart_model_put(&u->tx, data, fifo_depth(u), transmit_trigger(u)); /* T05 */
	if (result.lost) {
		return; /* T06 */
	}
	if (result.above) {
		u->regs.ris &= ~PL011_RIS_TX; /* T07 */
	}
	pl011_event_start(u); /* T05, T08 */
	pl011_event_interrupt(u); /* T05, I01 */
}

static void pl011_event_start(Pl011 *u)
{
	if (!pl011_tx_is_waiting(u)) {
		return; /* T08 */
	}
	if (!transmitter_is_on(u)) {
		return; /* T08 */
	}
	if (!pl011_integer_divisor(u->regs.ibrd)) {
		return; /* T08 */
	}
	if (pl011_automatic_cts(u->regs.cr) && !u->line.cts) {
		return; /* T08 */
	}
	uint64 clock = now(u);
	uint64 clocks = pl011_character_clocks(u);
	uart_model_start(&u->tx, clock, clocks);
	pl011_request_tick(u); /* T08 */
}

static void pl011_event_finish(Pl011 *u)
{
	UartFinishResult result = uart_model_finish(&u->tx, transmit_trigger(u)); /* T09 */
	if (result.at_level_or_empty) {
		u->regs.ris |= PL011_RIS_TX; /* T09 */
	}
	uart_line_send(&u->line, result.data); /* T09 */
	pl011_event_interrupt(u); /* T09, I01 */
	pl011_event_start(u); /* T09, T08 */
}

static void pl011_event_cts(void *instance, std_bool ready)
{
	Pl011 *u = instance;

	std_bool changed = uart_line_cts(&u->line, ready); /* T10 */
	if (!changed) {
		return; /* T10 */
	}
	u->regs.ris |= PL011_RIS_CTS;
	pl011_event_interrupt(u); /* T10, I01 */
	pl011_event_start(u); /* T10, T08 */
}

static void pl011_event_interrupt(Pl011 *u)
{
	pl011_set_interrupt(u, (u->regs.ris & u->regs.imsc) != 0U); /* I01, C01 */
}

static void pl011_event_rts(Pl011 *u)
{
	if (u->line.child) {
		uart_line_rts(&u->line, pl011_rts_level(u)); /* S01 */
	}
}

static uint32 pl011_event_read(Pl011 *u, uint32 offset)
{
	Pl011Values values;
	uint32 word;

	if (offset == PL011_FR) {
		word = (u->line.cts ? PL011_FR_CTS : 0U) |
			(u->tx.tx_count ? PL011_FR_BUSY : 0U) |
			(!u->rx.count ? PL011_FR_RXFE : 0U) |
			((u->tx.tx_count >= fifo_depth(u)) ? PL011_FR_TXFF : 0U) |
			((u->rx.count == fifo_depth(u)) ? PL011_FR_RXFF : 0U) |
			(!u->tx.tx_count ? PL011_FR_TXFE : 0U);
		return word;
	}

	if (offset == PL011_MIS) {
		word = (u->regs.ris & u->regs.imsc) & 0x7FFU;
		return word;
	}

	values.periph_id = u->periph_id;
	switch (pl011_regs_read(&u->regs, &values, offset, &word)) {
	case PL011_DR:
		return pl011_event_take(u); /* R06 */
	default:
		break;
	}
	return word;
}

static void pl011_event_write(Pl011 *u, uint32 offset, uint32 word)
{
	uint32 old_fifo_enabled = pl011_fifo_enabled(u->regs.lcr_h);
	uint32 old_transmit_irq_enabled = pl011_transmit_irq_enabled(u->regs.imsc);

	switch (pl011_regs_write(&u->regs, offset, word)) {
	case PL011_DR:
		pl011_event_transmit(u, (uint8)pl011_tx_data(word)); /* W01 */
		break;
	case PL011_LCR_H:
		if (pl011_fifo_enabled(u->regs.lcr_h) != old_fifo_enabled) {
			uart_model_clear_receive(&u->rx);
			u->regs.ris &= ~PL011_RIS_RX;
			u->regs.ris &= ~PL011_RIS_RT; /* W03 */
			uart_model_clear_transmit(&u->tx); /* W03 */
		}
		if (u->line.child) {
			u->line.flow.baud = pl011_baud(u);
			pl011_event_start(u); /* W04 */
		}
		break;
	case PL011_IMSC:
		if (u->line.child && !u->tx.tx_count && (pl011_transmit_irq_enabled(u->regs.imsc) && !old_transmit_irq_enabled)) {
			u->regs.ris |= PL011_RIS_TX; /* W07 */
		}
		break;
	case PL011_CR:
		if (receiver_is_on(u) && !u->line.terminal.receiver_started) {
			uint64 clock = now(u);
			uart_line_start_receiver(&u->line.terminal, clock); /* W05 */
		}
		uart_line_tell_bus(&u->line, receiver_is_on(u)); /* W05, B03 */
		pl011_event_start(u); /* W05, T08 */
		break;
	default:
		break;
	}
	pl011_event_rts(u); /* W08, S01 */
	pl011_event_interrupt(u); /* W08, I01 */
	pl011_end_batch(u); /* A03 */
}
