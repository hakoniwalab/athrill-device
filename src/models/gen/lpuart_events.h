/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */

static uint32 lpuart_receive_level(const Lpuart *u)
{
	/* Q01 */
	if (!lpuart_receive_fifo(u->regs.fifo_setup)) {
		return 1;
	}
	return lpuart_receive_watermark(u->regs.water) + 1U;
}

static std_bool lpuart_rx_request(const Lpuart *u)
{
	/* M01 */
	return lpuart_receive_dma(u->regs.baud) && (u->rx.count >= lpuart_receive_level(u));
}

static uint32 lpuart_transmit_level(const Lpuart *u)
{
	/* Q01 */
	if (!lpuart_transmit_fifo(u->regs.fifo_setup)) {
		return 0;
	}
	return lpuart_transmit_watermark(u->regs.water);
}

static std_bool lpuart_tx_request(const Lpuart *u)
{
	/* M01 */
	return lpuart_transmit_dma(u->regs.baud) && (lpuart_transmit_level(u) >= u->tx.count);
}

static std_bool lpuart_receiver_on(const Lpuart *u)
{
	/* V01 */
	return lpuart_receiver_enabled(u->regs.ctrl) && lpuart_modulo_divisor(u->regs.baud);
}

static uint32 lpuart_receive_depth(const Lpuart *u)
{
	/* R02 */
	if (!lpuart_receive_fifo(u->regs.fifo_setup)) {
		return 1;
	}
	return LPUART_FIFO_WORDS;
}

static std_bool lpuart_loop(const Lpuart *u)
{
	/* T05 */
	return lpuart_looped(u->regs.ctrl) && !lpuart_single_wire(u->regs.ctrl);
}

static std_bool lpuart_can_type_now(const Lpuart *u)
{
	/* K01 */
	return athrill_uart_line_can_type(&u->line) && (u->rx.count < lpuart_receive_depth(u)) && !lpuart_loop(u);
}

static std_bool lpuart_rts_level(const Lpuart *u)
{
	/* S01 */
	return lpuart_receiver_on(u) && lpuart_gives_rts(u->regs.modir) && (u->rx.count < lpuart_receive_depth(u));
}

static uint32 lpuart_long_word(const Lpuart *u)
{
	/* V02 */
	if (!lpuart_nine_bits(u->regs.ctrl)) {
		return 8;
	}
	return 9U;
}

static uint32 lpuart_word_bits(const Lpuart *u)
{
	/* V02 */
	if (!lpuart_seven_bits(u->regs.ctrl)) {
		return lpuart_long_word(u);
	}
	return 7U;
}

static uint32 lpuart_oversampling(const Lpuart *u)
{
	/* V01 */
	if (!lpuart_oversampling_ratio(u->regs.baud)) {
		return 16;
	}
	return lpuart_oversampling_ratio(u->regs.baud) + 1U;
}

static uint32 lpuart_bit_divisor(const Lpuart *u)
{
	/* V01 */
	return lpuart_modulo_divisor(u->regs.baud) * lpuart_oversampling(u);
}

static uint64 lpuart_frame_clocks(const Lpuart *u)
{
	/* V03, V04 */
	uint32 counts = (2U + lpuart_word_bits(u) + lpuart_two_stop_bits(u->regs.baud)) * lpuart_bit_divisor(u);
	return athrill_uart_clocks(u->rate, counts, 1U, athrill_uart_line_own_hz(&u->line), ATHRILL_UART_ROUND_UP);
}

static uint64 lpuart_baud(const Lpuart *u)
{
	/* V04 */
	if (!lpuart_modulo_divisor(u->regs.baud)) {
		return 0;
	}
	return (uint64)athrill_uart_line_own_hz(&u->line) / (uint64)lpuart_bit_divisor(u);
}

static uint32 lpuart_data_bits(const Lpuart *u)
{
	/* V02 */
	return lpuart_word_bits(u) - lpuart_parity_enabled(u->regs.ctrl);
}

static uint64 lpuart_quiet_time(const Lpuart *u)
{
	/* R04 */
	return (uint64)u->frame_time * (uint64)lpuart_idle_characters(u->regs.ctrl);
}

static uint32 lpuart_long_mask(const Lpuart *u)
{
	/* V02 */
	if (!lpuart_nine_bits(u->regs.ctrl)) {
		return 255;
	}
	return 511U;
}

static uint32 lpuart_word_mask(const Lpuart *u)
{
	/* V02 */
	if (!lpuart_seven_bits(u->regs.ctrl)) {
		return lpuart_long_mask(u);
	}
	return 127U;
}

static uint32 lpuart_data_mask(const Lpuart *u)
{
	/* V02 */
	if (!lpuart_parity_enabled(u->regs.ctrl)) {
		return lpuart_word_mask(u);
	}
	return lpuart_word_mask(u) / 2U;
}

static uint32 lpuart_character(const Lpuart *u, uint32 data)
{
	/* R03, T02 */
	return data & lpuart_data_mask(u);
}

static uint32 lpuart_transmit_depth(const Lpuart *u)
{
	/* T01 */
	if (!lpuart_transmit_fifo(u->regs.fifo_setup)) {
		return 1;
	}
	return LPUART_FIFO_WORDS;
}

static uint32 lpuart_interrupt_level(const Lpuart *u)
{
	if (lpuart_transmit_irq_enabled(u->regs.ctrl) && (lpuart_transmit_level(u) >= u->tx.count)) {
		return 1U; /* I01 */
	}
	if (lpuart_complete_irq_enabled(u->regs.ctrl) && !u->tx.count && !u->tx.sending) {
		return 1U; /* I01 */
	}
	if (lpuart_receive_irq_enabled(u->regs.ctrl) && (u->rx.count >= lpuart_receive_level(u))) {
		return 1U; /* I01 */
	}
	if (lpuart_idle_irq_enabled(u->regs.ctrl) && lpuart_idle(u->regs.stat)) {
		return 1U; /* I01 */
	}
	if (lpuart_overrun_irq_enabled(u->regs.ctrl) && u->rx.lost) {
		return 1U; /* I01 */
	}
	if (lpuart_underflow_irq_enabled(u->regs.fifo_setup) && lpuart_underflow(u->regs.fifo_setup)) {
		return 1U; /* I01 */
	}
	if (lpuart_overflow_irq_enabled(u->regs.fifo_setup) && lpuart_overflow(u->regs.fifo_setup)) {
		return 1U; /* I01 */
	}
	return 0U;
}

static sint32 lpuart_event_reset(Lpuart *u);
static void lpuart_event_clear_all(Lpuart *u);
static void lpuart_event_loaded(Lpuart *u);
static void lpuart_event_refresh(Lpuart *u);
static void lpuart_event_listen(Lpuart *u);
static void lpuart_event_tick(Lpuart *u, uint64 clock);
static void lpuart_event_quiet(Lpuart *u, uint64 clock);
static void lpuart_event_take_key(Lpuart *u, uint64 clock);
static uint64 lpuart_event_next_event(Lpuart *u, uint64 clock);
static uint64 lpuart_event_or_quiet(Lpuart *u, uint64 interval, uint64 clock);
static std_bool lpuart_event_arrive(Lpuart *u, uint64 clock);
static std_bool lpuart_event_receive(void *instance, uint16 data, uint64 clock);
static std_bool lpuart_event_accept(Lpuart *u, uint16 data, uint64 clock);
static uint32 lpuart_event_take(Lpuart *u);
static void lpuart_event_transmit(Lpuart *u, uint16 data);
static void lpuart_event_begin(Lpuart *u, uint64 clock);
static std_bool lpuart_event_finish(Lpuart *u, uint64 clock);
static void lpuart_event_cts(void *instance, std_bool ready);
static void lpuart_event_interrupt(Lpuart *u);
static void lpuart_event_rts(Lpuart *u);

static sint32 lpuart_event_reset(Lpuart *u)
{
	lpuart_event_clear_all(u);
	u->cts = FALSE;
	u->rate = athrill_uart_line_cpu_rate(&u->line); /* Z01 */
	athrill_uart_line_rts_reset(&u->line); /* Z01 */
	lpuart_event_interrupt(u); /* M01 */
	sint32 status = athrill_uart_line_reset(&u->line); /* Z01 */
	if (status) {
		return status; /* Z01 */
	}
	lpuart_event_refresh(u);
	return 0; /* Z01 */
}

static void lpuart_event_clear_all(Lpuart *u)
{
	lpuart_regs_reset(&u->regs); /* Z01, Z02 */
	athrill_uart_rx_clear(&u->rx); /* Z01, Z02 */
	(void)athrill_uart_rx_seen_loss(&u->rx); /* Z01, Z02 */
	athrill_uart_tx_reset(&u->tx); /* Z01, Z02 */
	athrill_uart_quiet_stop(&u->quiet); /* Z01, Z02 */
}

static void lpuart_event_loaded(Lpuart *u)
{
	athrill_uart_line_loaded(&u->line, lpuart_receiver_on(u)); /* B01 */
	lpuart_event_refresh(u); /* B01 */
	u->line.tx_dma = lpuart_tx_request(u);
	u->line.rx_dma = lpuart_rx_request(u); /* B01 */
}

static void lpuart_event_refresh(Lpuart *u)
{
	u->frame_time = lpuart_frame_clocks(u); /* V03, V04 */
	athrill_uart_line_format(&u->line, &(AthrillUartFormat){
		.baud = lpuart_baud(u),
		.data_bits = lpuart_data_bits(u),
		.parity = lpuart_parity(u->regs.ctrl),
		.stop_half_bits = lpuart_stop_half_bits(u->regs.baud),
		.clocks = u->frame_time
	}); /* V04 */
}

static void lpuart_event_listen(Lpuart *u)
{
	athrill_uart_line_listen(&u->line, lpuart_receiver_on(u), athrill_uart_line_now(&u->line)); /* W01, W03 */
}

static void lpuart_event_tick(Lpuart *u, uint64 clock)
{
	u->line.dma_raised = 0; /* M01 */
	while (lpuart_event_finish(u, clock)) {
	} /* T04 */
	while (lpuart_event_arrive(u, clock)) {
	} /* R08 */
	lpuart_event_quiet(u, clock); /* R05 */
	if (lpuart_can_type_now(u)) {
		lpuart_event_take_key(u, clock); /* K01 */
	}
	lpuart_event_interrupt(u); /* I01 */
}

static void lpuart_event_quiet(Lpuart *u, uint64 clock)
{
	std_bool quiet_now = athrill_uart_quiet_over(&u->quiet, clock); /* R05 */
	if (quiet_now) {
		u->regs.stat |= LPUART_STAT_IDLE; /* R05 */
	}
}

static void lpuart_event_take_key(Lpuart *u, uint64 clock)
{
	uint64 clocks = u->frame_time;
	AthrillUartInput result = athrill_uart_line_take(&u->line, &lpuart_fixed, clock, clocks); /* K01 */
	if (result.taken) {
		(void)lpuart_event_accept(u, result.word, result.at); /* K01 */
	}
}

static uint64 lpuart_event_next_event(Lpuart *u, uint64 clock)
{
	if (u->line.dma_raised) {
		return 1; /* M01 */
	}
	uint64 interval = athrill_uart_next_event(&u->rx,
		&u->tx,
		&u->line,
		&lpuart_fixed,
		1,
		lpuart_can_type_now(u),
		clock); /* D01 */
	return lpuart_event_or_quiet(u, interval, clock); /* D01, R04 */
}

static uint64 lpuart_event_or_quiet(Lpuart *u, uint64 interval, uint64 clock)
{
	uint64 soonest = athrill_uart_quiet_next(&u->quiet, interval, clock); /* D01 */
	return soonest; /* D01 */
}

static std_bool lpuart_event_arrive(Lpuart *u, uint64 clock)
{
	AthrillUartInput result = athrill_uart_line_arrived(&u->line, clock); /* R08 */
	if (!result.taken) {
		return 0; /* R08 */
	}
	lpuart_event_quiet(u, result.at); /* R05 */
	if (!lpuart_loop(u)) {
		(void)lpuart_event_accept(u, result.word, result.at); /* T05, R08 */
	}
	return 1; /* R08 */
}

static std_bool lpuart_event_receive(void *instance, uint16 data, uint64 clock)
{
	Lpuart *u = instance;

	if (lpuart_loop(u)) {
		return 0; /* T05 */
	}
	return lpuart_event_accept(u, data, clock); /* R01 */
}

static std_bool lpuart_event_accept(Lpuart *u, uint16 data, uint64 clock)
{
	if (!lpuart_receiver_on(u)) {
		return 0; /* R01 */
	}
	uint64 clocks = lpuart_quiet_time(u);
	athrill_uart_quiet_wait(&u->quiet, clock, clocks); /* R04 */
	if (u->rx.lost) {
		athrill_uart_line_request_tick(&u->line);
		return 0; /* R01, D01 */
	}
	AthrillUartRxPut result = athrill_uart_rx_put(&u->rx,
		&lpuart_fixed,
		lpuart_character(u, data),
		lpuart_receive_depth(u),
		lpuart_receive_level(u),
		ATHRILL_UART_LOSE_NEW,
		0); /* R02, R03 */
	if (result.lost) {
		lpuart_event_interrupt(u); /* R02, I01 */
	}
	if (result.lost) {
		athrill_uart_line_request_tick(&u->line);
		return 0; /* R02 */
	}
	lpuart_event_rts(u); /* R03, S01 */
	lpuart_event_interrupt(u); /* R03, I01 */
	athrill_uart_line_request_tick(&u->line);
	return 1; /* R04, D01 */
}

static uint32 lpuart_event_take(Lpuart *u)
{
	AthrillUartRxTake result = athrill_uart_rx_take(&u->rx, &lpuart_fixed, 0); /* R06 */
	if (result.was_empty) {
		u->regs.fifo_setup |= LPUART_FIFO_RXUF;
		lpuart_event_interrupt(u);
		return LPUART_DATA_RXEMPT; /* R07 */
	}
	lpuart_event_rts(u); /* R06, S01 */
	lpuart_event_interrupt(u);
	return result.word; /* R06, I01 */
}

static void lpuart_event_transmit(Lpuart *u, uint16 data)
{
	AthrillUartTxPut result = athrill_uart_tx_put(&u->tx,
		&lpuart_fixed,
		lpuart_character(u, data),
		lpuart_transmit_depth(u),
		lpuart_transmit_level(u),
		ATHRILL_UART_LOSE_NEW); /* T01, T02 */
	if (result.lost) {
		u->regs.fifo_setup |= LPUART_FIFO_TXOF; /* T01 */
	}
}

static void lpuart_event_begin(Lpuart *u, uint64 clock)
{
	if (!athrill_uart_tx_can_begin(&u->tx)) {
		return; /* T03 */
	}
	if (!lpuart_transmitter_enabled(u->regs.ctrl)) {
		return; /* T03 */
	}
	if (!lpuart_modulo_divisor(u->regs.baud)) {
		return; /* V01 */
	}
	if (lpuart_waits_for_cts(u->regs.modir) && !u->cts) {
		return; /* T03 */
	}
	uint64 clocks = u->frame_time;
	AthrillUartTxBegin result = athrill_uart_tx_begin(&u->tx, &lpuart_fixed, clock, clocks); /* T03 */
	if (!lpuart_loop(u)) {
		athrill_uart_line_show(&u->line, &lpuart_fixed, ATHRILL_UART_BEGINS, result.word, clock, 0); /* T03 */
	}
}

static std_bool lpuart_event_finish(Lpuart *u, uint64 clock)
{
	AthrillUartTxEnd result = athrill_uart_tx_end(&u->tx,
		&lpuart_fixed,
		clock,
		lpuart_transmit_level(u)); /* T04 */
	if (!result.ended) {
		return 0; /* T04 */
	}
	if (lpuart_loop(u)) {
		(void)lpuart_event_accept(u, result.word, result.at); /* T05 */
	}
	if (!lpuart_loop(u)) {
		athrill_uart_line_show(&u->line, &lpuart_fixed, ATHRILL_UART_ENDS, result.word, result.at, 0); /* T04 */
	}
	lpuart_event_begin(u, result.at);
	return 1; /* T04 */
}

static void lpuart_event_cts(void *instance, std_bool ready)
{
	Lpuart *u = instance;

	u->cts = ready;
	lpuart_event_begin(u, athrill_uart_line_now(&u->line)); /* S02 */
	lpuart_event_interrupt(u); /* S02, I01 */
	athrill_uart_line_request_tick(&u->line); /* S02, D01 */
}

static void lpuart_event_interrupt(Lpuart *u)
{
	athrill_uart_line_interrupt(&u->line, &lpuart_fixed, lpuart_interrupt_level(u)); /* I01 */
	if (u->line.asks_dma) {
		athrill_uart_line_dma(&u->line, &lpuart_fixed, 0, lpuart_tx_request(u)); /* M01 */
	}
	if (u->line.asks_dma) {
		athrill_uart_line_dma(&u->line, &lpuart_fixed, 1, lpuart_rx_request(u)); /* M01 */
	}
}

static void lpuart_event_rts(Lpuart *u)
{
	athrill_uart_line_rts(&u->line, lpuart_rts_level(u)); /* S01 */
}

static uint32 lpuart_event_read(Lpuart *u, uint32 offset)
{
	LpuartValues values;
	uint32 word;

	values.stat = (u->rx.lost ? LPUART_STAT_OR : 0U) |
			((u->rx.count >= lpuart_receive_level(u)) ? LPUART_STAT_RDRF : 0U) |
			(!u->tx.count && !u->tx.sending ? LPUART_STAT_TC : 0U) |
			((lpuart_transmit_level(u) >= u->tx.count) ? LPUART_STAT_TDRE : 0U);
	values.fifo = (!u->rx.count ? LPUART_FIFO_RXEMPT : 0U) |
			(!u->tx.count ? LPUART_FIFO_TXEMPT : 0U);
	values.water = (((uint32)u->tx.count << 8U) & LPUART_WATER_TXCOUNT) |
			(((uint32)u->rx.count << 24U) & LPUART_WATER_RXCOUNT);
	switch (lpuart_regs_read(&u->regs, &values, offset, &word)) {
	case LPUART_DATA:
		return lpuart_event_take(u); /* R06 */
	default:
		break;
	}
	return word;
}

static void lpuart_event_write(Lpuart *u, uint32 offset, uint32 word)
{
	switch (offset) {
	case LPUART_GLOBAL:
		(void)lpuart_regs_write(&u->regs, LPUART_GLOBAL, word);
		if (lpuart_software_reset(word)) {
			lpuart_event_clear_all(u);
			u->regs.global |= LPUART_GLOBAL_RST; /* Z02 */
		}
		if (lpuart_software_reset(word)) {
			lpuart_event_refresh(u); /* Z02 */
		}
		if (lpuart_software_reset(word)) {
			lpuart_event_listen(u); /* Z02 */
		}
		break;
	case LPUART_BAUD:
		(void)lpuart_regs_write(&u->regs, LPUART_BAUD, word);
		lpuart_event_refresh(u); /* W01, V04 */
		lpuart_event_listen(u); /* W01 */
		break;
	case LPUART_STAT:
		(void)lpuart_regs_write(&u->regs, LPUART_STAT, word);
		if (lpuart_clear_overrun(word)) {
			(void)athrill_uart_rx_seen_loss(&u->rx); /* W02 */
		}
		break;
	case LPUART_CTRL: {
		uint32 old_odd_parity = lpuart_odd_parity(u->regs.ctrl);
		uint32 old_parity_enabled = lpuart_parity_enabled(u->regs.ctrl);
		uint32 old_nine_bits = lpuart_nine_bits(u->regs.ctrl);
		uint32 old_seven_bits = lpuart_seven_bits(u->regs.ctrl);
		(void)lpuart_regs_write(&u->regs, LPUART_CTRL, word);
		if (lpuart_odd_parity(u->regs.ctrl) != old_odd_parity) {
			lpuart_event_refresh(u); /* W03, V02 */
		}
		if (lpuart_parity_enabled(u->regs.ctrl) != old_parity_enabled) {
			lpuart_event_refresh(u); /* W03, V02 */
		}
		if (lpuart_nine_bits(u->regs.ctrl) != old_nine_bits) {
			lpuart_event_refresh(u); /* W03, V02 */
		}
		if (lpuart_seven_bits(u->regs.ctrl) != old_seven_bits) {
			lpuart_event_refresh(u); /* W03, V02 */
		}
		if (!lpuart_receiver_enabled(u->regs.ctrl)) {
			athrill_uart_quiet_stop(&u->quiet); /* W03 */
		}
		lpuart_event_listen(u); /* W03 */
		break;
	}
	case LPUART_DATA:
		(void)lpuart_regs_write(&u->regs, LPUART_DATA, word);
		lpuart_event_transmit(u, (uint16)lpuart_tx_data(word)); /* T01, T02 */
		break;
	case LPUART_FIFO: {
		uint32 old_receive_fifo = lpuart_receive_fifo(u->regs.fifo_setup);
		uint32 old_transmit_fifo = lpuart_transmit_fifo(u->regs.fifo_setup);
		(void)lpuart_regs_write(&u->regs, LPUART_FIFO, word);
		if (lpuart_receive_fifo(u->regs.fifo_setup) != old_receive_fifo) {
			athrill_uart_rx_clear(&u->rx); /* W04 */
		}
		if (lpuart_flush_receive(word)) {
			athrill_uart_rx_clear(&u->rx); /* W04 */
		}
		if (lpuart_transmit_fifo(u->regs.fifo_setup) != old_transmit_fifo) {
			athrill_uart_tx_clear_waiting(&u->tx); /* W04 */
		}
		if (lpuart_flush_transmit(word)) {
			athrill_uart_tx_clear_waiting(&u->tx); /* W04 */
		}
		break;
	}
	default:
		(void)lpuart_regs_write(&u->regs, offset, word);
		break;
	}
	lpuart_event_begin(u, athrill_uart_line_now(&u->line)); /* W05, T03 */
	lpuart_event_rts(u); /* W05, S01 */
	lpuart_event_interrupt(u); /* W05, I01 */
	athrill_uart_line_request_tick(&u->line); /* W05, D01 */
}
