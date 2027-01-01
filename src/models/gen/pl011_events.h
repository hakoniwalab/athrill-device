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

static std_bool pl011_can_type_now(const Pl011 *u)
{
	/* D01 */
	return athrill_uart_line_can_type(&u->line) && (u->rx.count < pl011_depth(u));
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
	return (uint64)PL011_CLOCK_SCALE * (uint64)athrill_uart_line_own_hz(&u->line);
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
	return 1U + (uint32)pl011_data_bits(u->regs.lcr_h) + 1U + pl011_parity_enabled(u->regs.lcr_h) +
		pl011_two_stop_bits(u->regs.lcr_h);
}

static uint64 pl011_bus_clocks(const Pl011 *u)
{
	/* T03 */
	uint64 counts = (uint64)pl011_frame_bits(u) * pl011_divisor(u);
	return athrill_clocks_of_counts(u->rate, counts, pl011_scaled_hz(u));
}

static std_bool pl011_timed(const Pl011 *u)
{
	/* C01 */
	return athrill_uart_line_has_chip(&u->line) && pl011_integer_divisor(u->regs.ibrd);
}

static uint64 pl011_fixed_input(const Pl011 *u)
{
	/* C02 */
	return athrill_clocks_of_counts(u->rate, PL011_BITS_PER_CHARACTER, PL011_BAUD);
}

static uint64 pl011_input_clocks(const Pl011 *u)
{
	/* P02, P03, K01 */
	if (!pl011_timed(u)) {
		return pl011_fixed_input(u);
	}
	uint64 counts = (uint64)PL011_BITS_PER_CHARACTER * pl011_divisor(u);
	return athrill_clocks_of_counts_up(u->rate, counts, pl011_scaled_hz(u));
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

static uint64 pl011_fixed_character(const Pl011 *u)
{
	/* C02 */
	return athrill_clocks_of_counts(u->rate, pl011_frame_bits(u), PL011_BAUD);
}

static uint64 pl011_character_clocks(const Pl011 *u)
{
	/* C01, T08 */
	if (!pl011_timed(u)) {
		return pl011_fixed_character(u);
	}
	uint64 counts = (uint64)pl011_frame_bits(u) * pl011_divisor(u);
	return athrill_clocks_of_counts_up(u->rate, counts, pl011_scaled_hz(u));
}

static uint64 pl011_fixed_timeout(const Pl011 *u)
{
	/* C02 */
	return athrill_clocks_of_counts(u->rate, PL011_TIMEOUT_BITS, PL011_BAUD);
}

static uint64 pl011_timeout_clocks(const Pl011 *u)
{
	/* C01, R05 */
	if (!pl011_timed(u)) {
		return pl011_fixed_timeout(u);
	}
	uint64 counts = (uint64)PL011_TIMEOUT_BITS * pl011_divisor(u);
	return athrill_clocks_of_counts_up(u->rate, counts, pl011_scaled_hz(u));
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

static sint32 pl011_event_reset(Pl011 *u);
static void pl011_event_loaded(Pl011 *u);
static void pl011_event_times(Pl011 *u);
static void pl011_event_refresh(Pl011 *u);
static void pl011_event_format(Pl011 *u, uint32 speed);
static void pl011_event_tick(Pl011 *u, uint64 clock);
static std_bool pl011_event_take_input(Pl011 *u, uint64 clock);
static uint64 pl011_event_next_event(Pl011 *u, uint64 clock);
static void pl011_event_timeout(Pl011 *u, uint64 clock);
static std_bool pl011_event_receive(void *instance, uint16 data, uint64 clock);
static std_bool pl011_event_arrive(Pl011 *u, uint16 data, uint64 clock);
static uint32 pl011_event_take(Pl011 *u);
static void pl011_event_transmit(Pl011 *u, uint8 data);
static void pl011_event_transmit_to_chip(Pl011 *u, uint8 data);
static void pl011_event_start(Pl011 *u, uint64 clock);
static void pl011_event_finish(Pl011 *u, uint64 clock);
static void pl011_event_cts(void *instance, std_bool ready);
static void pl011_event_interrupt(Pl011 *u);
static void pl011_event_rts(Pl011 *u);

static sint32 pl011_event_reset(Pl011 *u)
{
	pl011_regs_reset(&u->regs);
	u->cts = FALSE;
	u->rate = athrill_uart_line_cpu_rate(&u->line); /* Z01 */
	athrill_uart_tx_reset(&u->tx); /* Z01 */
	athrill_uart_rx_clear(&u->rx); /* Z01 */
	(void)athrill_uart_rx_seen_loss(&u->rx); /* Z01 */
	athrill_uart_line_rts_reset(&u->line); /* Z01 */
	sint32 status = athrill_uart_line_reset(&u->line); /* Z01 */
	if (status) {
		return status; /* Z01 */
	}
	pl011_event_refresh(u);
	return 0; /* Z01 */
}

static void pl011_event_loaded(Pl011 *u)
{
	athrill_uart_line_loaded(&u->line, pl011_receiver_on(u)); /* B03 */
	pl011_event_times(u); /* C01, C02 */
	if (athrill_uart_line_has_bus(&u->line)) {
		pl011_event_format(u, pl011_line_baud(u)); /* T03 */
	}
	if (athrill_uart_line_has_chip(&u->line)) {
		pl011_event_format(u, athrill_uart_line_baud(&u->line)); /* W04 */
	}
}

static void pl011_event_times(Pl011 *u)
{
	u->frame_time = pl011_character_clocks(u);
	u->timeout_time = pl011_timeout_clocks(u);
	u->input_time = pl011_input_clocks(u); /* C01, C02 */
	if (!athrill_uart_line_has_bus(&u->line)) {
		u->show_time = u->input_time; /* P02 */
	}
	if (athrill_uart_line_has_bus(&u->line)) {
		u->show_time = pl011_bus_clocks(u); /* T03 */
	}
}

static void pl011_event_refresh(Pl011 *u)
{
	pl011_event_times(u); /* C01, C02 */
	if (athrill_uart_line_has_chip(&u->line) || athrill_uart_line_has_bus(&u->line)) {
		pl011_event_format(u, pl011_line_baud(u)); /* T03, W04 */
	}
}

static void pl011_event_format(Pl011 *u, uint32 speed)
{
	athrill_uart_line_format(&u->line, &(AthrillUartFormat){
		.baud = speed,
		.data_bits = pl011_data_bits(u->regs.lcr_h),
		.parity = pl011_parity(u->regs.lcr_h),
		.stop_half_bits = pl011_stop_half_bits(u->regs.lcr_h),
		.clocks = u->frame_time
	}); /* T03, W04 */
}

static void pl011_event_tick(Pl011 *u, uint64 clock)
{
	pl011_event_finish(u, clock); /* T09 */
	while (pl011_event_take_input(u, clock)) {
	} /* P03, P04, P05, K01, K02 */
	pl011_event_timeout(u, clock); /* R08 */
}

static std_bool pl011_event_take_input(Pl011 *u, uint64 clock)
{
	if (!pl011_can_type_now(u)) {
		return 0; /* P03, K01 */
	}
	uint64 clocks = u->input_time;
	AthrillUartInput result = athrill_uart_line_take(&u->line, &pl011_fixed, clock, clocks); /* P03, K01, K02 */
	if (!result.taken) {
		return 0; /* P03, K01 */
	}
	(void)pl011_event_arrive(u, result.word, result.at);
	return 1; /* P03, K01 */
}

static uint64 pl011_event_next_event(Pl011 *u, uint64 clock)
{
	uint64 interval = athrill_uart_next_event(&u->rx,
		&u->tx,
		&u->line,
		&pl011_fixed,
		1,
		pl011_can_type_now(u),
		clock); /* D01 */
	return interval; /* D01 */
}

static void pl011_event_timeout(Pl011 *u, uint64 clock)
{
	std_bool over = athrill_uart_rx_timeout(&u->rx, clock); /* R08 */
	if (over) {
		u->regs.ris |= PL011_RIS_RT;
		pl011_event_interrupt(u); /* R08, I01 */
	}
}

static std_bool pl011_event_receive(void *instance, uint16 data, uint64 clock)
{
	Pl011 *u = instance;

	return pl011_event_arrive(u, data, clock); /* R01 */
}

static std_bool pl011_event_arrive(Pl011 *u, uint16 data, uint64 clock)
{
	if (!pl011_receiver_on(u)) {
		return 0; /* R01 */
	}
	AthrillUartRxPut result = athrill_uart_rx_put(&u->rx,
		&pl011_fixed,
		data,
		pl011_depth(u),
		pl011_receive_level(u),
		ATHRILL_UART_LOSE_NEW,
		PL011_DR_OE); /* R02, R03, R05 */
	if (result.lost) {
		u->regs.ris |= PL011_RIS_OE;
		u->regs.rsr |= PL011_RSR_OE;
		pl011_event_interrupt(u);
		return 0; /* R02 */
	}
	uint64 clocks = u->timeout_time;
	athrill_uart_rx_wait(&u->rx, clock, clocks); /* R05 */
	if (result.reached) {
		u->regs.ris |= PL011_RIS_RX; /* R04 */
	}
	if (athrill_uart_line_has_chip(&u->line)) {
		athrill_uart_line_request_tick(&u->line);
		pl011_event_rts(u); /* R05, S01 */
	}
	pl011_event_interrupt(u);
	return 1; /* R05, I01 */
}

static uint32 pl011_event_take(Pl011 *u)
{
	AthrillUartRxTake result = athrill_uart_rx_take(&u->rx, &pl011_fixed, pl011_receive_level(u)); /* R06 */
	if (result.was_empty) {
		athrill_uart_line_end_batch(&u->line);
		return 0; /* R06, A03 */
	}
	pl011_event_rts(u); /* S01 */
	u->regs.rsr = pl011_receive_errors(u, result.word); /* R06 */
	if (result.below) {
		u->regs.ris &= ~PL011_RIS_RX; /* R06 */
	}
	if (result.empty) {
		u->regs.ris &= ~PL011_RIS_RT; /* R07 */
	}
	pl011_event_interrupt(u); /* R07, I01 */
	athrill_uart_line_end_batch(&u->line);
	return result.word; /* A03 */
}

static void pl011_event_transmit(Pl011 *u, uint8 data)
{
	if (!pl011_transmitter_on(u)) {
		return; /* T01 */
	}
	if (athrill_uart_line_has_chip(&u->line)) {
		pl011_event_transmit_to_chip(u, data);
		return; /* T05 */
	}
	athrill_uart_line_written(&u->line, &pl011_fixed, data, u->show_time); /* T02, T03, P01, P02 */
	u->regs.ris |= PL011_RIS_TX;
	pl011_event_interrupt(u); /* T04, I01 */
}

static void pl011_event_transmit_to_chip(Pl011 *u, uint8 data)
{
	AthrillUartTxPut result = athrill_uart_tx_put(&u->tx,
		&pl011_fixed,
		data,
		pl011_depth(u),
		pl011_transmit_level(u),
		ATHRILL_UART_LOSE_NEW); /* T05 */
	if (result.lost) {
		return; /* T06 */
	}
	if (result.above) {
		u->regs.ris &= ~PL011_RIS_TX; /* T07 */
	}
	pl011_event_start(u, athrill_uart_line_now(&u->line)); /* T05, T08 */
	pl011_event_interrupt(u); /* T05, I01 */
}

static void pl011_event_start(Pl011 *u, uint64 clock)
{
	if (!athrill_uart_tx_can_begin(&u->tx)) {
		return; /* T08 */
	}
	if (!pl011_transmitter_on(u)) {
		return; /* T08 */
	}
	if (!pl011_integer_divisor(u->regs.ibrd)) {
		return; /* T08 */
	}
	if (pl011_automatic_cts(u->regs.cr) && !u->cts) {
		return; /* T08 */
	}
	uint64 clocks = u->frame_time;
	(void)athrill_uart_tx_begin(&u->tx, &pl011_fixed, clock, clocks);
	athrill_uart_line_request_tick(&u->line); /* T08 */
}

static void pl011_event_finish(Pl011 *u, uint64 clock)
{
	if (!u->tx.sending) {
		return; /* T09 */
	}
	AthrillUartTxEnd result = athrill_uart_tx_end(&u->tx, &pl011_fixed, clock, pl011_transmit_level(u)); /* T09 */
	if (!result.ended) {
		return; /* T09 */
	}
	if (result.at_level) {
		u->regs.ris |= PL011_RIS_TX; /* T09 */
	}
	athrill_uart_line_show(&u->line, &pl011_fixed, ATHRILL_UART_ENDS, result.word, result.at, 0); /* T09 */
	pl011_event_interrupt(u); /* T09, I01 */
	pl011_event_start(u, clock); /* T09, T08 */
}

static void pl011_event_cts(void *instance, std_bool ready)
{
	Pl011 *u = instance;

	if (u->cts == ready) {
		return; /* T10 */
	}
	u->cts = ready; /* T10 */
	u->regs.ris |= PL011_RIS_CTS;
	pl011_event_interrupt(u); /* T10, I01 */
	pl011_event_start(u, athrill_uart_line_now(&u->line)); /* T10, T08 */
}

static void pl011_event_interrupt(Pl011 *u)
{
	athrill_uart_line_interrupt(&u->line, &pl011_fixed, (u->regs.ris & u->regs.imsc) != 0U); /* I01, C01 */
}

static void pl011_event_rts(Pl011 *u)
{
	if (athrill_uart_line_has_chip(&u->line)) {
		athrill_uart_line_rts(&u->line, pl011_rts_level(u)); /* S01 */
	}
}

static uint32 pl011_event_read(Pl011 *u, uint32 offset)
{
	Pl011Values values;
	uint32 word;

	if (offset == PL011_FR) {
		word = (u->cts ? PL011_FR_CTS : 0U) |
			(u->tx.count ? PL011_FR_BUSY : 0U) |
			(!u->rx.count ? PL011_FR_RXFE : 0U) |
			((u->tx.count >= pl011_depth(u)) ? PL011_FR_TXFF : 0U) |
			((u->rx.count == pl011_depth(u)) ? PL011_FR_RXFF : 0U) |
			(!u->tx.count ? PL011_FR_TXFE : 0U);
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
	switch (offset) {
	case PL011_DR:
		(void)pl011_regs_write(&u->regs, PL011_DR, word);
		pl011_event_transmit(u, (uint8)pl011_tx_data(word)); /* W01 */
		break;
	case PL011_IBRD:
		(void)pl011_regs_write(&u->regs, PL011_IBRD, word);
		pl011_event_times(u); /* C01, C02 */
		if (athrill_uart_line_has_bus(&u->line)) {
			pl011_event_format(u, pl011_line_baud(u)); /* T03 */
		}
		break;
	case PL011_FBRD:
		(void)pl011_regs_write(&u->regs, PL011_FBRD, word);
		pl011_event_times(u); /* C01, C02 */
		if (athrill_uart_line_has_bus(&u->line)) {
			pl011_event_format(u, pl011_line_baud(u)); /* T03 */
		}
		break;
	case PL011_LCR_H: {
		uint32 old_fifo_enabled = pl011_fifo_enabled(u->regs.lcr_h);
		(void)pl011_regs_write(&u->regs, PL011_LCR_H, word);
		if (pl011_fifo_enabled(u->regs.lcr_h) != old_fifo_enabled) {
			athrill_uart_rx_clear(&u->rx);
			u->regs.ris &= ~PL011_RIS_RX;
			u->regs.ris &= ~PL011_RIS_RT; /* W03 */
			athrill_uart_tx_clear(&u->tx); /* W03 */
		}
		pl011_event_refresh(u); /* W04, T03 */
		if (athrill_uart_line_has_chip(&u->line)) {
			pl011_event_start(u, athrill_uart_line_now(&u->line)); /* W04 */
		}
		break;
	}
	case PL011_IMSC: {
		uint32 old_transmit_irq_enabled = pl011_transmit_irq_enabled(u->regs.imsc);
		(void)pl011_regs_write(&u->regs, PL011_IMSC, word);
		if (athrill_uart_line_has_chip(&u->line) && !u->tx.count &&
		    (pl011_transmit_irq_enabled(u->regs.imsc) && !old_transmit_irq_enabled)) {
			u->regs.ris |= PL011_RIS_TX; /* W07 */
		}
		break;
	}
	case PL011_CR:
		(void)pl011_regs_write(&u->regs, PL011_CR, word);
		athrill_uart_line_listen(&u->line, pl011_receiver_on(u), athrill_uart_line_now(&u->line)); /* W05, B03 */
		pl011_event_start(u, athrill_uart_line_now(&u->line)); /* W05, T08 */
		break;
	default:
		(void)pl011_regs_write(&u->regs, offset, word);
		break;
	}
	pl011_event_rts(u); /* W08, S01 */
	pl011_event_interrupt(u); /* W08, I01 */
	athrill_uart_line_end_batch(&u->line); /* A03 */
}
