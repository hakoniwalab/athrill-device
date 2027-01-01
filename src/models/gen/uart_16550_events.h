/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */

static uint32 uart_16550_depth(const Uart16550 *u)
{
	/* A02 */
	if (!uart_16550_fifo_enabled(u->regs.fcr)) {
		return 1;
	}
	return (uint32)u->fifo->depth;
}

static uint32 uart_16550_trigger(const Uart16550 *u)
{
	/* A03 */
	return u->fifo->levels[uart_16550_receive_level(u->regs.fcr)];
}

static std_bool uart_16550_timed(const Uart16550 *u)
{
	/* B01 */
	return (athrill_uart_line_has_chip(&u->line) && !athrill_uart_line_has_console(&u->line)) ||
	    uart_16550_loop(u->regs.mcr);
}

static uint32 uart_16550_highest(const Uart16550 *u)
{
	/* G01 */
	return u->fifo->levels[3];
}

static std_bool uart_16550_rts_may_rise(const Uart16550 *u)
{
	/* G01 */
	return athrill_uart_line_rts_level(&u->line) || (uart_16550_trigger(u) == uart_16550_highest(u)) || !u->rx.count;
}

static std_bool uart_16550_rts_by_queue(const Uart16550 *u)
{
	/* G01 */
	return uart_16550_rts(u->regs.mcr) && !(u->rx.count >= uart_16550_trigger(u)) && uart_16550_rts_may_rise(u);
}

static std_bool uart_16550_rts_level(const Uart16550 *u)
{
	/* G01 */
	return u->rx_enabled && !uart_16550_loop(u->regs.mcr) &&
	    (!uart_16550_automatic_flow(u->regs.mcr) || uart_16550_rts_by_queue(u));
}

static std_bool uart_16550_cts_in(const Uart16550 *u)
{
	/* M01 */
	return (uart_16550_loop(u->regs.mcr) && uart_16550_rts(u->regs.mcr)) || (!uart_16550_loop(u->regs.mcr) && u->cts);
}

static std_bool uart_16550_dsr_in(const Uart16550 *u)
{
	/* M01 */
	return uart_16550_loop(u->regs.mcr) && uart_16550_dtr(u->regs.mcr);
}

static std_bool uart_16550_ri_in(const Uart16550 *u)
{
	/* M01 */
	return uart_16550_loop(u->regs.mcr) && uart_16550_out1(u->regs.mcr);
}

static std_bool uart_16550_dcd_in(const Uart16550 *u)
{
	/* M01 */
	return uart_16550_loop(u->regs.mcr) && uart_16550_out2(u->regs.mcr);
}

static uint32 uart_16550_character(const Uart16550 *u, uint32 data)
{
	/* A02, B02 */
	return data & uart_16550_data_mask(u->regs.lcr);
}

static uint64 uart_16550_timeout_clocks(const Uart16550 *u)
{
	/* W02 */
	if (!uart_16550_fifo_enabled(u->regs.fcr)) {
		return 0;
	}
	return (uint64)u->timeout_time;
}

static uint64 uart_16550_duration(const Uart16550 *u)
{
	/* B03, B04 */
	if (!u->timed_line) {
		return 0;
	}
	return (uint64)u->frame_time;
}

static uint32 uart_16550_bit_divisor(const Uart16550 *u)
{
	/* V16 */
	return (uint32)u->divisor * (uint32)u->oversampling;
}

static uint64 uart_16550_frame_clocks(const Uart16550 *u)
{
	/* B03, D07 */
	uint32 counts = uart_16550_frame_bits(u->regs.lcr) * uart_16550_bit_divisor(u);
	return athrill_uart_clocks(u->rate, counts, 1U, u->hz, ATHRILL_UART_ROUND_UP);
}

static uint64 uart_16550_timeout_period(const Uart16550 *u)
{
	/* W02 */
	uint32 counts = 4U * (3U + (uint32)uart_16550_data_bits(u->regs.lcr)) * uart_16550_bit_divisor(u);
	return athrill_uart_clocks(u->rate, counts, 1U, u->hz, ATHRILL_UART_ROUND_UP);
}

static uint64 uart_16550_baud(const Uart16550 *u)
{
	/* V02, V16 */
	if (!u->divisor) {
		return 0;
	}
	return (uint64)u->hz / (uint64)uart_16550_bit_divisor(u);
}

static uint32 uart_16550_interrupt_id(const Uart16550 *u)
{
	if (uart_16550_error_irq_enabled(u->regs.ier) && u->rx.lost) {
		return UART_16550_ID_ERROR; /* A02 */
	}
	if (uart_16550_data_irq_enabled(u->regs.ier) && (u->rx.count >= uart_16550_trigger(u))) {
		return UART_16550_ID_DATA; /* A03 */
	}
	if (uart_16550_data_irq_enabled(u->regs.ier) && u->timeout) {
		return UART_16550_ID_TIMEOUT; /* D06 */
	}
	if (uart_16550_empty_irq_enabled(u->regs.ier) && u->empty_interrupt) {
		return UART_16550_ID_EMPTY; /* V03 */
	}
	if (uart_16550_modem_irq_enabled(u->regs.ier) && uart_16550_modem_changes(u->regs.msr)) {
		return UART_16550_ID_MODEM; /* M02 */
	}
	return UART_16550_ID_NONE;
}

static sint32 uart_16550_event_reset(Uart16550 *u);
static std_bool uart_16550_event_receive(void *instance, uint16 data, uint64 clock);
static std_bool uart_16550_event_accept(Uart16550 *u, uint16 data, uint64 clock);
static void uart_16550_event_restart(Uart16550 *u, uint64 clock);
static void uart_16550_event_timeout(Uart16550 *u, uint64 clock);
static void uart_16550_event_dma_receive(Uart16550 *u);
static void uart_16550_event_dma_transmit(Uart16550 *u);
static uint64 uart_16550_event_next_event(Uart16550 *u, uint64 clock);
static void uart_16550_event_read_console(Uart16550 *u, uint64 clock);
static void uart_16550_event_take_key(Uart16550 *u, uint64 clock);
static uint32 uart_16550_event_take(Uart16550 *u);
static void uart_16550_event_begin(Uart16550 *u, uint64 clock);
static void uart_16550_event_show_now(Uart16550 *u, uint64 clock);
static void uart_16550_event_advance(Uart16550 *u, uint64 clock);
static std_bool uart_16550_event_finish(Uart16550 *u, uint64 clock);
static void uart_16550_event_cts(void *instance, std_bool ready);
static void uart_16550_event_modem(Uart16550 *u);
static void uart_16550_event_interrupt(Uart16550 *u);
static void uart_16550_event_rts(Uart16550 *u);
static void uart_16550_event_clear_receive(Uart16550 *u);
static void uart_16550_event_stop_transmit(Uart16550 *u);
static void uart_16550_event_clear_transmit(Uart16550 *u);
static void uart_16550_event_enable(Uart16550 *u, std_bool receiving, std_bool sending);
static void uart_16550_event_set_oversampling(Uart16550 *u, uint32 factor);
static void uart_16550_event_write_low(Uart16550 *u, uint8 data);
static void uart_16550_event_write_high(Uart16550 *u, uint8 data);
static void uart_16550_event_set_divisor(Uart16550 *u);
static void uart_16550_event_loaded(Uart16550 *u);
static void uart_16550_event_refresh(Uart16550 *u);
static void uart_16550_event_written(Uart16550 *u);

static sint32 uart_16550_event_reset(Uart16550 *u)
{
	u->rate = athrill_uart_line_cpu_rate(&u->line);
	u->hz = athrill_uart_line_own_hz(&u->line); /* Z02 */
	uart_16550_regs_reset(&u->regs); /* Z01, Z02 */
	u->empty_interrupt = FALSE;
	u->cts = FALSE; /* Z02 */
	uart_16550_event_stop_transmit(u); /* Z02 */
	uart_16550_event_clear_receive(u); /* Z02 */
	uart_16550_event_rts(u); /* Z02, G01 */
	sint32 status = athrill_uart_line_reset(&u->line); /* Z02 */
	uart_16550_event_refresh(u); /* Z02 */
	athrill_uart_line_listen(&u->line, u->rx_enabled, 0); /* Z02 */
	if (u->rate.hz) {
		return status; /* Z02 */
	}
	return -1; /* Z02 */
}

static std_bool uart_16550_event_receive(void *instance, uint16 data, uint64 clock)
{
	Uart16550 *u = instance;

	if (uart_16550_loop(u->regs.mcr)) {
		return 0; /* P01 */
	}
	return uart_16550_event_accept(u, data, clock); /* P01 */
}

static std_bool uart_16550_event_accept(Uart16550 *u, uint16 data, uint64 clock)
{
	if (!u->rx_enabled) {
		return 0; /* A01 */
	}
	AthrillUartRxPut result = athrill_uart_rx_put(&u->rx,
		&uart_16550_fixed,
		uart_16550_character(u, data),
		uart_16550_depth(u),
		uart_16550_trigger(u),
		ATHRILL_UART_LOSE_NEW,
		0); /* A02, A03 */
	if (result.lost) {
		uart_16550_event_interrupt(u);
		return 0; /* A02 */
	}
	uart_16550_event_restart(u, clock); /* A04, W01 */
	uart_16550_event_rts(u); /* A04, G01 */
	uart_16550_event_interrupt(u); /* A04 */
	if (result.reached) {
		uart_16550_event_dma_receive(u); /* A05 */
	}
	return 1; /* A04 */
}

static void uart_16550_event_restart(Uart16550 *u, uint64 clock)
{
	u->timeout = FALSE; /* W01 */
	uint64 clocks = uart_16550_timeout_clocks(u);
	athrill_uart_rx_wait(&u->rx, clock, clocks);
	athrill_uart_line_request_tick(&u->line); /* W02 */
}

static void uart_16550_event_timeout(Uart16550 *u, uint64 clock)
{
	std_bool over = athrill_uart_rx_timeout(&u->rx, clock); /* D06 */
	if (over) {
		u->timeout = TRUE;
		uart_16550_event_interrupt(u); /* D06 */
	}
	if (over) {
		uart_16550_event_dma_receive(u); /* D06 */
	}
}

static void uart_16550_event_dma_receive(Uart16550 *u)
{
	if (uart_16550_fifo_enabled(u->regs.fcr) && uart_16550_dma_mode(u->regs.fcr)) {
		athrill_uart_line_dma_pulse(&u->line, &uart_16550_fixed, 1); /* A05, D06 */
	}
}

static void uart_16550_event_dma_transmit(Uart16550 *u)
{
	if (uart_16550_fifo_enabled(u->regs.fcr) && uart_16550_dma_mode(u->regs.fcr)) {
		athrill_uart_line_dma_pulse(&u->line, &uart_16550_fixed, 0); /* B06, V15 */
	}
}

static uint64 uart_16550_event_next_event(Uart16550 *u, uint64 clock)
{
	uint64 interval = athrill_uart_next_event(&u->rx,
		&u->tx,
		&u->line,
		&uart_16550_fixed,
		1,
		athrill_uart_line_has_console(&u->line),
		clock); /* D08 */
	return interval; /* D08 */
}

static void uart_16550_event_read_console(Uart16550 *u, uint64 clock)
{
	if (athrill_uart_line_has_console(&u->line) && u->rx_enabled && !uart_16550_loop(u->regs.mcr) &&
	    (u->rx.count < uart_16550_depth(u))) {
		uart_16550_event_take_key(u, clock); /* D07 */
	}
}

static void uart_16550_event_take_key(Uart16550 *u, uint64 clock)
{
	uint64 clocks = u->frame_time;
	AthrillUartInput result = athrill_uart_line_take(&u->line, &uart_16550_fixed, clock, clocks); /* D07 */
	if (result.taken) {
		(void)uart_16550_event_accept(u, result.word, result.at); /* D07 */
	}
}

static uint32 uart_16550_event_take(Uart16550 *u)
{
	AthrillUartRxTake result = athrill_uart_rx_take(&u->rx, &uart_16550_fixed, 0); /* R01 */
	if (result.was_empty) {
		return 0; /* R01 */
	}
	uart_16550_event_restart(u, athrill_uart_line_now(&u->line)); /* R01, W01 */
	uart_16550_event_rts(u); /* R01, G01 */
	return result.word; /* R01 */
}

static void uart_16550_event_begin(Uart16550 *u, uint64 clock)
{
	if (!athrill_uart_tx_can_begin(&u->tx)) {
		return; /* B01 */
	}
	if (!u->tx_enabled) {
		return; /* B01 */
	}
	if (uart_16550_automatic_flow(u->regs.mcr) && !uart_16550_cts(u->regs.msr)) {
		return; /* B01 */
	}
	if (u->timed_line && !u->divisor) {
		return; /* B01 */
	}
	uint64 clocks = uart_16550_duration(u);
	AthrillUartTxBegin result = athrill_uart_tx_begin(&u->tx, &uart_16550_fixed, clock, clocks); /* B02 */
	if (!u->timed_line) {
		(void)athrill_uart_tx_end(&u->tx, &uart_16550_fixed, clock, 0); /* B04 */
	}
	u->shift = uart_16550_character(u, result.word); /* B02 */
	if (u->tx.sending) {
		athrill_uart_line_request_tick(&u->line); /* B03 */
	}
	if (!u->tx.sending) {
		uart_16550_event_show_now(u, clock); /* B04 */
	}
	if (result.empty) {
		u->empty_interrupt = TRUE;
		uart_16550_event_interrupt(u); /* B06 */
	}
	if (result.empty) {
		uart_16550_event_dma_transmit(u); /* B06 */
	}
}

static void uart_16550_event_show_now(Uart16550 *u, uint64 clock)
{
	athrill_uart_line_show(&u->line, &uart_16550_fixed, ATHRILL_UART_BEGINS, u->shift, clock, 0); /* B04 */
	athrill_uart_line_show(&u->line, &uart_16550_fixed, ATHRILL_UART_ENDS, u->shift, clock, 0); /* B04 */
}

static void uart_16550_event_advance(Uart16550 *u, uint64 clock)
{
	while (uart_16550_event_finish(u, clock)) {
	} /* D01, D02 */
	uart_16550_event_timeout(u, clock); /* D06 */
}

static std_bool uart_16550_event_finish(Uart16550 *u, uint64 clock)
{
	AthrillUartTxEnd result = athrill_uart_tx_end(&u->tx, &uart_16550_fixed, clock, 0); /* D01 */
	if (!result.ended) {
		return 0; /* D01 */
	}
	if (uart_16550_loop(u->regs.mcr)) {
		(void)uart_16550_event_accept(u, u->shift, result.at); /* D03 */
	}
	if (!uart_16550_loop(u->regs.mcr)) {
		athrill_uart_line_show(&u->line, &uart_16550_fixed, ATHRILL_UART_ENDS, u->shift, result.at, 0); /* D04 */
	}
	uart_16550_event_begin(u, result.at);
	return 1; /* D05 */
}

static void uart_16550_event_cts(void *instance, std_bool ready)
{
	Uart16550 *u = instance;

	u->cts = ready;
	uart_16550_event_modem(u); /* P02 */
	uart_16550_event_begin(u, athrill_uart_line_now(&u->line)); /* P02 */
	uart_16550_event_interrupt(u); /* P02 */
}

static void uart_16550_event_modem(Uart16550 *u)
{
	if ((uart_16550_cts_in(u) != ((u->regs.msr >> 4U) & 0x1U)) && !uart_16550_automatic_flow(u->regs.mcr)) {
		u->regs.msr |= UART_16550_MSR_DCTS; /* M01 */
	}
	if (uart_16550_dsr_in(u) != ((u->regs.msr >> 5U) & 0x1U)) {
		u->regs.msr |= UART_16550_MSR_DDSR; /* M01 */
	}
	if (uart_16550_ri(u->regs.msr) && !uart_16550_ri_in(u)) {
		u->regs.msr |= UART_16550_MSR_TERI; /* M01 */
	}
	if (uart_16550_dcd_in(u) != ((u->regs.msr >> 7U) & 0x1U)) {
		u->regs.msr |= UART_16550_MSR_DDCD; /* M01 */
	}
	u->regs.msr = (u->regs.msr & ~0x10U) | ((uart_16550_cts_in(u) & 0x1U) << 4U);
	u->regs.msr = (u->regs.msr & ~0x20U) | ((uart_16550_dsr_in(u) & 0x1U) << 5U);
	u->regs.msr = (u->regs.msr & ~0x40U) | ((uart_16550_ri_in(u) & 0x1U) << 6U);
	u->regs.msr = (u->regs.msr & ~0x80U) | ((uart_16550_dcd_in(u) & 0x1U) << 7U); /* M02 */
}

static void uart_16550_event_interrupt(Uart16550 *u)
{
	athrill_uart_line_interrupt(&u->line, &uart_16550_fixed,
		uart_16550_interrupt_id(u) != UART_16550_ID_NONE); /* D06 */
}

static void uart_16550_event_rts(Uart16550 *u)
{
	athrill_uart_line_rts(&u->line, uart_16550_rts_level(u)); /* G01, G02 */
}

static void uart_16550_event_clear_receive(Uart16550 *u)
{
	athrill_uart_rx_clear(&u->rx);
	u->timeout = FALSE; /* V06 */
	(void)athrill_uart_rx_seen_loss(&u->rx); /* V06 */
}

static void uart_16550_event_stop_transmit(Uart16550 *u)
{
	athrill_uart_tx_clear_waiting(&u->tx); /* Z02, V14 */
	athrill_uart_tx_stop(&u->tx, &uart_16550_fixed); /* Z02, V14 */
}

static void uart_16550_event_clear_transmit(Uart16550 *u)
{
	if (u->tx.count) {
		athrill_uart_tx_clear_waiting(&u->tx);
		u->empty_interrupt = TRUE; /* V07 */
	}
}

static void uart_16550_event_enable(Uart16550 *u, std_bool receiving, std_bool sending)
{
	if (!receiving) {
		uart_16550_event_clear_receive(u); /* V12 */
	}
	u->rx_enabled = receiving;
	athrill_uart_line_listen(&u->line, receiving, athrill_uart_line_now(&u->line)); /* V12, V13 */
	if (!sending) {
		u->tx_enabled = FALSE;
		u->empty_interrupt = FALSE;
		uart_16550_event_stop_transmit(u); /* V14 */
	}
	if (sending && !u->tx_enabled) {
		u->tx_enabled = TRUE;
		u->empty_interrupt = TRUE;
		uart_16550_event_dma_transmit(u); /* V15 */
	}
}

static void uart_16550_event_set_oversampling(Uart16550 *u, uint32 factor)
{
	u->oversampling = factor;
	uart_16550_event_set_divisor(u); /* V16 */
}

static void uart_16550_event_write_low(Uart16550 *u, uint8 data)
{
	u->divisor = (u->divisor & ~0xFFU) | (data & 0xFFU);
	uart_16550_event_set_divisor(u); /* V02 */
}

static void uart_16550_event_write_high(Uart16550 *u, uint8 data)
{
	u->divisor = (u->divisor & ~0xFF00U) | ((data & 0xFFU) << 8U);
	uart_16550_event_set_divisor(u); /* V02 */
}

static void uart_16550_event_set_divisor(Uart16550 *u)
{
	uart_16550_event_refresh(u); /* V02, V16 */
	uart_16550_event_restart(u, athrill_uart_line_now(&u->line)); /* V02, V16 */
}

static void uart_16550_event_loaded(Uart16550 *u)
{
	athrill_uart_line_loaded(&u->line, u->rx_enabled); /* V13 */
	uart_16550_event_refresh(u); /* V02, V08, V16 */
}

static void uart_16550_event_refresh(Uart16550 *u)
{
	u->timed_line = uart_16550_timed(u);
	u->frame_time = uart_16550_frame_clocks(u);
	u->timeout_time = uart_16550_timeout_period(u); /* V02, V08, V16 */
	athrill_uart_line_format(&u->line, &(AthrillUartFormat){
		.baud = uart_16550_baud(u),
		.data_bits = uart_16550_data_bits(u->regs.lcr),
		.parity = uart_16550_parity(u->regs.lcr),
		.stop_half_bits = uart_16550_stop_half_bits(u->regs.lcr),
		.clocks = u->frame_time
	}); /* V02, V08, V16 */
}

static void uart_16550_event_written(Uart16550 *u)
{
	uart_16550_event_rts(u); /* G01 */
	uart_16550_event_begin(u, athrill_uart_line_now(&u->line)); /* B01 */
	uart_16550_event_interrupt(u); /* D06 */
	athrill_uart_line_request_tick(&u->line); /* D08 */
}

static uint32 uart_16550_event_read(Uart16550 *u, uint32 offset)
{
	Uart16550Values values;
	uint32 word;

	if (offset == UART_16550_LSR) {
		word = (u->rx.count ? UART_16550_LSR_DR : 0U) |
			(u->rx.lost ? UART_16550_LSR_OE : 0U) |
			(!u->tx.count ? UART_16550_LSR_THRE : 0U) |
			(!u->tx.count && !u->tx.sending ? UART_16550_LSR_TEMT : 0U);
		(void)athrill_uart_rx_seen_loss(&u->rx); /* R04 */
		return word;
	}

	if (offset == UART_16550_IIR) {
		word = (uart_16550_interrupt_id(u) & UART_16550_IIR_ID) |
			(uart_16550_fifo_enabled(u->regs.fcr) ? UART_16550_IIR_FIFO : 0U);
		if (uart_16550_interrupt_id(u) == UART_16550_ID_EMPTY) {
			u->empty_interrupt = FALSE; /* R03 */
		}
		return word;
	}

	values.dll_divisor = (u->divisor & 0xFFU);
	values.dlh_divisor = ((u->divisor >> 8U) & 0xFFU);
	switch (uart_16550_regs_read(&u->regs, &values, offset, &word)) {
	case UART_16550_RBR:
		return uart_16550_event_take(u); /* R01 */
	default:
		break;
	}
	return word;
}

static void uart_16550_event_write(Uart16550 *u, uint32 offset, uint32 word)
{
	uint32 old_empty_irq_enabled = uart_16550_empty_irq_enabled(u->regs.ier);
	uint32 old_fifo_enabled = uart_16550_fifo_enabled(u->regs.fcr);

	switch (uart_16550_regs_write(&u->regs, offset, word)) {
	case UART_16550_THR:
		if (u->tx_enabled && (u->tx.count < uart_16550_depth(u))) {
			u->empty_interrupt = FALSE;
			(void)athrill_uart_tx_put(&u->tx,
				&uart_16550_fixed,
				uart_16550_data(word),
				uart_16550_depth(u),
				0,
				ATHRILL_UART_LOSE_NEW); /* V01 */
		}
		break;
	case UART_16550_DLL:
		uart_16550_event_write_low(u, (uint8)word); /* V02 */
		break;
	case UART_16550_DLH:
		uart_16550_event_write_high(u, (uint8)word); /* V02 */
		break;
	case UART_16550_IER:
		if ((uart_16550_empty_irq_enabled(u->regs.ier) && !old_empty_irq_enabled) && !u->tx.count) {
			u->empty_interrupt = TRUE; /* V03 */
		}
		break;
	case UART_16550_FCR:
		if (uart_16550_fifo_enabled(u->regs.fcr) != old_fifo_enabled) {
			uart_16550_event_clear_receive(u); /* V06 */
		}
		if (uart_16550_fifo_enabled(u->regs.fcr) == old_fifo_enabled && uart_16550_receive_clear(word)) {
			uart_16550_event_clear_receive(u); /* V06 */
		}
		if (uart_16550_fifo_enabled(u->regs.fcr) != old_fifo_enabled) {
			uart_16550_event_clear_transmit(u); /* V07 */
		}
		if (uart_16550_fifo_enabled(u->regs.fcr) == old_fifo_enabled && uart_16550_transmit_clear(word)) {
			uart_16550_event_clear_transmit(u); /* V07 */
		}
		break;
	case UART_16550_LCR:
		uart_16550_event_refresh(u); /* V08 */
		break;
	case UART_16550_MCR:
		u->timed_line = uart_16550_timed(u);
		uart_16550_event_modem(u); /* V09 */
		break;
	default:
		break;
	}
}
