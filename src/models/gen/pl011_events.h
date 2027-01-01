/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */

static std_bool pl011_receiver_on(const Pl011 *u)
{
	/* R01 */
	return pl011_enabled(u->regs.cr) && pl011_receiver_enabled(u->regs.cr);
}

static uint32 pl011_depth(const Pl011 *u)
{
	/* Q03 */
	if (!pl011_fifo_enabled(u->regs.lcr_h)) {
		return 1;
	}
	return (uint32)u->fifo_size;
}

static std_bool pl011_can_receive(const Pl011 *u)
{
	/* P03, K01 */
	return pl011_receiver_on(u) && (u->rx.count < pl011_depth(u));
}

static uint32 pl011_receive_level(const Pl011 *u)
{
	/* R04 */
	if (!pl011_fifo_enabled(u->regs.lcr_h)) {
		return 1;
	}
	return (uint32)u->fifo_size * pl011_receive_eighths(u->regs.ifls) / 8U;
}

static uint64 pl011_scaled_hz(const Pl011 *u)
{
	/* C01 */
	return (uint64)PL011_CLOCK_SCALE * (uint64)u->uart_clock_hz;
}

static uint64 pl011_divisor(const Pl011 *u)
{
	/* C01 */
	return (uint64)pl011_integer_divisor(u->regs.ibrd) * (uint64)PL011_DIVISOR_SCALE +
		(uint64)pl011_fractional_divisor(u->regs.fbrd);
}

static uint64 pl011_line_baud(const Pl011 *u)
{
	/* W04, T03 */
	if (!pl011_integer_divisor(u->regs.ibrd)) {
		return 0;
	}
	return pl011_scaled_hz(u) / pl011_divisor(u);
}

static uint32 pl011_frame_bits(const Pl011 *u)
{
	/* T08 */
	return 1U + pl011_data_bits(u->regs.lcr_h) + 1U + pl011_parity_enabled(u->regs.lcr_h) +
		pl011_two_stop_bits(u->regs.lcr_h);
}

static uint64 pl011_bus_clocks(const Pl011 *u)
{
	/* T03 */
	uint64 counts = (uint64)pl011_frame_bits(u) * pl011_divisor(u);
	return athrill_clocks_of_counts(uart_line_cpu_rate(&u->line), counts, pl011_scaled_hz(u));
}

static std_bool pl011_timed(const Pl011 *u)
{
	/* C01 */
	return u->line.child && pl011_integer_divisor(u->regs.ibrd);
}

static uint64 pl011_fixed_input(const Pl011 *u)
{
	/* C02 */
	return athrill_clocks_of_counts(uart_line_cpu_rate(&u->line), PL011_BITS_PER_CHARACTER, PL011_BAUD);
}

static uint64 pl011_input_clocks(const Pl011 *u)
{
	/* P02, P03, K01 */
	if (!pl011_timed(u)) {
		return pl011_fixed_input(u);
	}
	uint64 counts = (uint64)PL011_BITS_PER_CHARACTER * pl011_divisor(u);
	return athrill_clocks_of_counts_up(uart_line_cpu_rate(&u->line), counts, pl011_scaled_hz(u));
}

static uint32 pl011_character(const Pl011 *u, uint32 data)
{
	/* T03 */
	return data & pl011_data_mask(u->regs.lcr_h);
}

static std_bool pl011_rts_wanted(const Pl011 *u)
{
	/* S01 */
	return (pl011_automatic_rts(u->regs.cr) && (u->rx.count < pl011_receive_level(u))) ||
	    (!pl011_automatic_rts(u->regs.cr) && pl011_rts(u->regs.cr));
}

static std_bool pl011_rts_level(const Pl011 *u)
{
	/* S01 */
	return pl011_receiver_on(u) && pl011_rts_wanted(u);
}

static uint64 pl011_fixed_timeout(const Pl011 *u)
{
	/* C02 */
	return athrill_clocks_of_counts(uart_line_cpu_rate(&u->line), PL011_TIMEOUT_BITS, PL011_BAUD);
}

static uint64 pl011_timeout_clocks(const Pl011 *u)
{
	/* C01, R05 */
	if (!pl011_timed(u)) {
		return pl011_fixed_timeout(u);
	}
	uint64 counts = (uint64)PL011_TIMEOUT_BITS * pl011_divisor(u);
	return athrill_clocks_of_counts_up(uart_line_cpu_rate(&u->line), counts, pl011_scaled_hz(u));
}

static uint32 pl011_receive_errors(const Pl011 *u, uint32 word)
{
	/* R06 */
	(void)u;
	return pl011_receive_overrun(word) * PL011_RSR_OE;
}

static std_bool pl011_transmitter_on(const Pl011 *u)
{
	/* T01 */
	return pl011_enabled(u->regs.cr) && pl011_transmitter_enabled(u->regs.cr);
}

static uint32 pl011_transmit_level(const Pl011 *u)
{
	/* T07 */
	if (!pl011_fifo_enabled(u->regs.lcr_h)) {
		return 0;
	}
	return (uint32)u->fifo_size * pl011_transmit_eighths(u->regs.ifls) / 8U;
}

static uint64 pl011_fixed_character(const Pl011 *u)
{
	/* C02 */
	return athrill_clocks_of_counts(uart_line_cpu_rate(&u->line), pl011_frame_bits(u), PL011_BAUD);
}

static uint64 pl011_character_clocks(const Pl011 *u)
{
	/* C01, T08 */
	if (!pl011_timed(u)) {
		return pl011_fixed_character(u);
	}
	uint64 counts = (uint64)pl011_frame_bits(u) * pl011_divisor(u);
	return athrill_clocks_of_counts_up(uart_line_cpu_rate(&u->line), counts, pl011_scaled_hz(u));
}

static uint64 pl011_next_event(const Pl011 *u, uint64 clock)
{
	uint64 interval = ATHRILL_DEVICE_NO_EVENT;

	if (u->rx.timeout_armed) {
		interval = uart_model_earliest(clock, interval, u->rx.timeout_clock); /* D01 */
	}
	if (u->tx.tx_due) {
		interval = uart_model_earliest(clock, interval, u->tx.tx_due); /* D01 */
	}
	return interval;
}

static sint32 pl011_event_reset(Pl011 *u);
static void pl011_event_tick(Pl011 *u, uint64 clock);
static void pl011_event_type_from_file(Pl011 *u, uint64 clock);
static void pl011_event_read_terminal(Pl011 *u, uint64 clock);
static void pl011_event_timeout(Pl011 *u, uint64 clock);
static sint32 pl011_event_receive(void *instance, uint8 data);
static sint32 pl011_event_arrive(Pl011 *u, uint8 data);
static uint32 pl011_event_take(Pl011 *u);
static void pl011_event_transmit(Pl011 *u, uint8 data);
static void pl011_event_transmit_to_chip(Pl011 *u, uint8 data);
static void pl011_event_start(Pl011 *u);
static void pl011_event_finish(Pl011 *u);
static void pl011_event_cts(void *instance, std_bool ready);
static void pl011_event_interrupt(Pl011 *u);
static void pl011_event_rts(Pl011 *u);

static sint32 pl011_event_reset(Pl011 *u)
{
	pl011_regs_reset(&u->regs); /* Z01 */
	u->rx.overrun = FALSE; /* Z01 */
	u->tx.tx_head = 0; /* Z01 */
	uart_model_clear_transmit(&u->tx); /* Z01 */
	uart_model_clear_receive(&u->rx); /* Z01 */
	u->regs.ris &= ~PL011_RIS_RX;
	u->regs.ris &= ~PL011_RIS_RT; /* Z01 */
	std_bool failed = pl011_reset_line(&u->line); /* Z01 */
	if (failed) {
		return -1; /* Z01 */
	}
	u->line.irq_level = FALSE;
	uart_line_drive_interrupt(&u->line);
	return 0; /* Z01 */
}

static void pl011_event_tick(Pl011 *u, uint64 clock)
{
	if (u->line.child && u->tx.tx_due && (u->tx.tx_due <= clock)) {
		pl011_event_finish(u); /* T09 */
	}
	if (u->line.typing.typing && (u->line.typing.next_character <= clock) && pl011_can_receive(u)) {
		pl011_event_type_from_file(u, clock); /* P03 */
	}
	if (u->line.console_read && !u->line.typing.typing && (u->line.terminal.next_terminal <= clock) &&
	    pl011_can_receive(u)) {
		pl011_event_read_terminal(u, clock); /* K01 */
	}
	pl011_event_timeout(u, clock); /* R08 */
}

static void pl011_event_type_from_file(Pl011 *u, uint64 clock)
{
	UartInputResult result = uart_line_take_character(&u->line); /* P03, P05 */
	if (!result.taken) {
		return; /* P03 */
	}
	(void)pl011_event_arrive(u, result.data); /* P03 */
	uart_line_typed(&u->line, result.data, pl011_next_input(u, clock)); /* P03, P04 */
}

static void pl011_event_read_terminal(Pl011 *u, uint64 clock)
{
	UartInputResult result = uart_line_take_key(&u->line, 0, clock); /* K01, K02 */
	if (!result.taken) {
		return; /* K01 */
	}
	(void)pl011_event_arrive(u, result.data); /* K01 */
	u->line.terminal.next_terminal = pl011_next_input(u, clock); /* K01 */
}

static void pl011_event_timeout(Pl011 *u, uint64 clock)
{
	UartTimeoutResult result = uart_model_timeout(&u->rx, clock); /* R08 */
	if (result.over) {
		u->regs.ris |= PL011_RIS_RT;
		pl011_event_interrupt(u); /* R08, I01 */
	}
}

static sint32 pl011_event_receive(void *instance, uint8 data)
{
	Pl011 *u = instance;

	return pl011_event_arrive(u, data); /* R01 */
}

static sint32 pl011_event_arrive(Pl011 *u, uint8 data)
{
	if (!pl011_receiver_on(u)) {
		return -1; /* R01 */
	}
	uint64 clock = uart_line_now(&u->line);
	uint64 clocks = pl011_timeout_clocks(u);
	UartReceiveResult result = uart_model_receive(&u->rx, data, pl011_depth(u), pl011_receive_level(u), PL011_DR_OE, clock, clocks); /* R02, R03, R05 */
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
		uart_line_request_tick(&u->line);
		pl011_event_rts(u); /* R05, S01 */
	}
	pl011_event_interrupt(u);
	return 0; /* R05, I01 */
}

static uint32 pl011_event_take(Pl011 *u)
{
	UartTakeResult result = uart_model_take(&u->rx, pl011_receive_level(u)); /* R06 */
	if (result.was_empty) {
		return 0; /* R06 */
	}
	pl011_event_rts(u); /* S01 */
	u->regs.rsr = pl011_receive_errors(u, result.word); /* R06 */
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
	if (!pl011_transmitter_on(u)) {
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
		uart_line_write_console(&u->line, data); /* T02 */
	}
	u->regs.ris |= PL011_RIS_TX;
	pl011_event_interrupt(u); /* T04, I01 */
	pl011_transmitted(u, data); /* P01, P02 */
}

static void pl011_event_transmit_to_chip(Pl011 *u, uint8 data)
{
	UartPutResult result = uart_model_put(&u->tx, data, pl011_depth(u), pl011_transmit_level(u)); /* T05 */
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
	if (u->tx.tx_due || !u->tx.tx_count) {
		return; /* T08 */
	}
	if (!pl011_transmitter_on(u)) {
		return; /* T08 */
	}
	if (!pl011_integer_divisor(u->regs.ibrd)) {
		return; /* T08 */
	}
	if (pl011_automatic_cts(u->regs.cr) && !u->line.cts) {
		return; /* T08 */
	}
	uint64 clock = uart_line_now(&u->line);
	uint64 clocks = pl011_character_clocks(u);
	uart_model_start(&u->tx, clock, clocks);
	uart_line_request_tick(&u->line); /* T08 */
}

static void pl011_event_finish(Pl011 *u)
{
	UartFinishResult result = uart_model_finish(&u->tx, pl011_transmit_level(u)); /* T09 */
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
	uart_line_set_interrupt(&u->line, (u->regs.ris & u->regs.imsc) != 0U); /* I01, C01 */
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
			((u->tx.tx_count >= pl011_depth(u)) ? PL011_FR_TXFF : 0U) |
			((u->rx.count == pl011_depth(u)) ? PL011_FR_RXFF : 0U) |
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
			u->line.flow.baud = pl011_line_baud(u);
			pl011_event_start(u); /* W04 */
		}
		break;
	case PL011_IMSC:
		if (u->line.child && !u->tx.tx_count &&
		    (pl011_transmit_irq_enabled(u->regs.imsc) && !old_transmit_irq_enabled)) {
			u->regs.ris |= PL011_RIS_TX; /* W07 */
		}
		break;
	case PL011_CR:
		if (pl011_receiver_on(u) && !u->line.terminal.receiver_started) {
			uint64 clock = uart_line_now(&u->line);
			uart_line_start_receiver(&u->line.terminal, clock); /* W05 */
		}
		uart_line_tell_bus(&u->line, pl011_receiver_on(u)); /* W05, B03 */
		pl011_event_start(u); /* W05, T08 */
		break;
	default:
		break;
	}
	pl011_event_rts(u); /* W08, S01 */
	pl011_event_interrupt(u); /* W08, I01 */
	uart_line_end_batch(&u->line); /* A03 */
}
