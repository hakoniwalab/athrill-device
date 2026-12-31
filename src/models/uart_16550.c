/* 16550 UART. Only a serial peer or loopback needs a shift clock.
 * SPDX-License-Identifier: MIT
 */
#include "uart_16550.h"

static uint64 now(const Uart16550 *u)
{
	return u->line.target_ops->time_now(u->line.target);
}

static unsigned depth(const Uart16550 *u)
{
	return uart_16550_fifo_enabled(u->regs.fcr) ? u->fifo->depth : 1U;
}

static unsigned trigger(const Uart16550 *u)
{
	return u->fifo->levels[uart_16550_receive_level(u->regs.fcr)];
}

static uint8 uart_16550_character(const Uart16550 *u, uint8 data)
{
	return data & uart_16550_data_mask(u->regs.lcr);
}

static unsigned bit_divisor(const Uart16550 *u)
{
	return u->divisor * u->oversampling;
}

static uint64 character_clocks(const Uart16550 *u, unsigned bits)
{
	return athrill_clocks_of_counts_up(u->rate, bits * bit_divisor(u), u->hz);
}

static uint64 uart_16550_frame_clocks(const Uart16550 *u)
{
	return character_clocks(u, uart_16550_frame_bits(u->regs.lcr));
}

static uint64 uart_16550_timeout_clocks(const Uart16550 *u)
{
	if (!u->rx.count || !uart_16550_fifo_enabled(u->regs.fcr) || !u->divisor) {
		return 0;
	}
	/* The timeout includes a parity slot even with parity disabled. */
	return character_clocks(u, 4U * (3U + uart_16550_data_bits(u->regs.lcr)));
}

static std_bool uart_16550_tx_is_waiting(const Uart16550 *u)
{
	return uart_model_can_start(&u->tx);
}

static std_bool uart_16550_has_room(const Uart16550 *u)
{
	return u->tx.tx_count < depth(u);
}

static std_bool uart_16550_is_timed(const Uart16550 *u)
{
	return (u->line.child && !u->console) || uart_16550_loop(u->regs.mcr);
}

static unsigned interrupt(const Uart16550 *u)
{
	uint8 ier = u->regs.ier;

	if (uart_16550_error_irq_enabled(ier) && u->rx.overrun) {
		return UART_16550_ID_ERROR;
	}
	if (uart_16550_data_irq_enabled(ier)) {
		if (u->rx.count >= trigger(u)) {
			return UART_16550_ID_DATA;
		}
		if (u->timeout) {
			return UART_16550_ID_TIMEOUT;
		}
	}
	if (uart_16550_empty_irq_enabled(ier) && u->empty_interrupt) {
		return UART_16550_ID_EMPTY;
	}
	if (uart_16550_modem_irq_enabled(ier) && uart_16550_modem_changes(u->regs.msr)) {
		return UART_16550_ID_MODEM;
	}
	return UART_16550_ID_NONE;
}

static std_bool uart_16550_shows_empty(const Uart16550 *u)
{
	return interrupt(u) == UART_16550_ID_EMPTY;
}

static std_bool uart_16550_interrupt_level(const Uart16550 *u)
{
	return interrupt(u) != UART_16550_ID_NONE;
}

static void uart_16550_set_interrupt(Uart16550 *u, std_bool active)
{
	if (active != u->irq_level) {
		u->irq_level = active;
		u->line.target_ops->irq_set(u->line.target, u->irq, active);
	}
}

static void dma_event(Uart16550 *u, std_bool transmit)
{
	uint8 fcr = u->regs.fcr;

	if (u->dma_request && uart_16550_fifo_enabled(fcr) && uart_16550_dma_mode(fcr)) {
		u->dma_request(u->dma_context, transmit);
	}
}

static void uart_16550_dma_receive(Uart16550 *u)
{
	dma_event(u, FALSE);
}

static void uart_16550_dma_transmit(Uart16550 *u)
{
	dma_event(u, TRUE);
}

static void uart_16550_request_tick(Uart16550 *u)
{
	if (u->line.resources->request_tick) {
		u->line.resources->request_tick(u->line.context);
	}
}

static void uart_16550_write_console(Uart16550 *u, uint8 data)
{
	u->line.target_ops->console_write(u->line.target, 0, data);
}

/* The smaller trigger levels hold RTS off until empty. */
static std_bool uart_16550_rts_level(const Uart16550 *u)
{
	uint8 mcr = u->regs.mcr;

	if (!u->rx_enabled || uart_16550_loop(mcr)) {
		return FALSE;
	}
	if (!uart_16550_automatic_flow(mcr)) {
		return TRUE;
	}
	unsigned level = trigger(u);
	return uart_16550_rts(mcr) && u->rx.count < level &&
		(u->line.flow.rts || level == u->fifo->levels[3] || !u->rx.count);
}

static void uart_16550_update_modem(Uart16550 *u)
{
	uint8 mcr = u->regs.mcr;
	uint8 inputs = u->line.cts ? UART_16550_MSR_CTS : 0;

	if (uart_16550_loop(mcr)) {
		inputs = ((mcr & UART_16550_MCR_DTR) << 5) | ((mcr & UART_16550_MCR_RTS) << 3) |
			((mcr & (UART_16550_MCR_OUT1 | UART_16550_MCR_OUT2)) << 4);
	}
	uint8 changed = (inputs ^ u->regs.msr) >> 4;
	if (uart_16550_automatic_flow(mcr)) {
		changed &= ~1U;
	}
	if (inputs & UART_16550_MSR_RI) {
		changed &= ~4U;
	}
	u->regs.msr = inputs | uart_16550_modem_changes(u->regs.msr) | changed;
}

static void uart_16550_update_baud(Uart16550 *u)
{
	u->line.flow.baud = u->divisor ? (uint32)(u->hz / bit_divisor(u)) : 0;
}

static void uart_16550_divisor_low(Uart16550 *u, uint32 word)
{
	u->divisor = (u->divisor & 0xff00U) | (word & UART_16550_DLL_MASK);
}

static void uart_16550_divisor_high(Uart16550 *u, uint32 word)
{
	u->divisor = (u->divisor & 0xffU) | ((word & UART_16550_DLH_MASK) << 8);
}

#include "gen/uart_16550_events.h"

void uart_16550_update_irq(Uart16550 *u)
{
	uart_16550_event_interrupt(u);
}

void uart_16550_advance(Uart16550 *u, uint64 clock)
{
	uint64 finished;

	while (uart_model_due(&u->tx, clock, &finished)) {
		uart_16550_event_finish(u, finished);
	}
	if (uart_model_timeout(&u->rx, clock)) {
		uart_16550_event_timeout(u);
	}
}

static uint32 line_status(const Uart16550 *u)
{
	uint32 empty = u->tx.tx_due ? UART_16550_LSR_THRE : UART_16550_LSR_THRE | UART_16550_LSR_TEMT;

	return (u->rx.count ? UART_16550_LSR_DR : 0U) | (u->rx.overrun ? UART_16550_LSR_OE : 0U) |
		(u->tx.tx_count ? 0U : empty);
}

uint8 uart_16550_read(Uart16550 *u, unsigned reg)
{
	uint32 offset = reg * 4U;
	Uart16550Values values = { .dll_divisor = u->divisor, .dlh_divisor = u->divisor >> 8 };

	if (offset == UART_16550_LSR) {
		values.lsr = line_status(u);
	} else if (offset == UART_16550_IIR) {
		values.iir = interrupt(u) | (uart_16550_fifo_enabled(u->regs.fcr) ? UART_16550_IIR_FIFO : 0);
	}
	return uart_16550_event_read(u, &values, offset);
}

void uart_16550_enable(Uart16550 *u, std_bool rx, std_bool tx)
{
	uart_16550_event_enable(u, rx, tx);
}

void uart_16550_set_oversampling(Uart16550 *u, unsigned factor)
{
	u->oversampling = factor;
	uart_16550_event_set_divisor(u);
}

void uart_16550_write_divisor(Uart16550 *u, unsigned byte, uint8 value)
{
	if (byte) {
		uart_16550_divisor_high(u, value);
	} else {
		uart_16550_divisor_low(u, value);
	}
	uart_16550_event_set_divisor(u);
}

void uart_16550_write(Uart16550 *u, unsigned reg, uint8 value)
{
	uint32 offset = reg * 4U;

	if (reg >= UART_16550_SIZE / 4U) {
		return;
	}
	if (offset == UART_16550_MCR && !u->auto_flow) {
		value &= ~UART_16550_MCR_AFE;
	}
	uart_16550_event_write(u, offset, value);
}

void uart_16550_finish_write(Uart16550 *u)
{
	uart_16550_event_written(u);
}

static void read_console(Uart16550 *u, uint64 clock)
{
	uint8 data;

	if (uart_line_key_due(&u->line, clock) && u->rx_enabled && !uart_16550_loop(u->regs.mcr) &&
	    u->rx.count < depth(u) && uart_line_take_key(&u->line, 0, clock, &data)) {
		uart_16550_event_accept(u, data, clock);
		u->line.terminal.next_terminal = clock + uart_16550_frame_clocks(u);
	}
}

void uart_16550_tick(Uart16550 *u, uint64 clock, AthrillDeviceTickResult *result)
{
	uart_16550_advance(u, clock);
	if (u->console) {
		read_console(u, clock);
	}
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	uint64 interval = ATHRILL_DEVICE_NO_EVENT;
	if (u->tx.tx_due) {
		interval = uart_model_earliest(clock, interval, u->tx.tx_due);
	}
	if (u->rx.timeout_armed) {
		interval = uart_model_earliest(clock, interval, u->rx.timeout_clock);
	}
	result->next_event_interval = uart_line_earliest(&u->line, TRUE, clock, interval);
}

static std_bool bind_child(Uart16550 *u, const AthrillDeviceConnectArgs *args)
{
	UartLine *line = &u->line;

	if (!uart_line_find_child(args, 0, &line->child_ops, &line->child)) {
		return TRUE;
	}
	if (u->console) {
		const AthrillDeviceUartLineOps *ops = athrill_device_uart_line_ops(line->child_ops);

		if (!ops || !ops->flow.bind) {
			return FALSE;
		}
	}
	return uart_line_bind(line, args, line->child_ops, uart_16550_event_receive, u, uart_16550_event_cts);
}

sint32 uart_16550_connect(Uart16550 *u, const AthrillDeviceConnectArgs *args)
{
	static const Uart16550FifoConfig standard = {16U, {1U, 4U, 8U, 14U}};
	UartLine *line = &u->line;

	if (!u->fifo) {
		u->fifo = &standard;
	}
	line->resources = args->resources;
	line->context = args->context;
	if (!u->hz || (u->console && !line->target_ops->console_write) ||
	    args->resources->get_interrupt(args->context, NULL, 0, &u->irq) != 0) {
		return -1;
	}
	if (!bind_child(u, args)) {
		return -1;
	}
	if (u->console && !uart_line_listen(line, args, 0, uart_16550_event_receive, u)) {
		return -1;
	}
	return 0;
}

sint32 uart_16550_reset(Uart16550 *u)
{
	UartLine *line = &u->line;

	u->rate.hz = line->target_ops->time_frequency_hz(line->target);
	uart_16550_regs_reset(&u->regs);
	uart_16550_update_baud(u);
	u->empty_interrupt = FALSE;
	line->cts = FALSE;
	uart_model_clear_transmit(&u->tx);
	line->terminal.next_terminal = 0;
	uart_16550_event_clear_receive(u);
	uart_16550_event_rts(u);
	u->irq_level = FALSE;
	line->target_ops->irq_set(line->target, u->irq, FALSE);
	return u->rate.hz ? 0 : -1;
}

/* What a snapshot holds in another form than the shared parts */
typedef struct {
	uint64 rx_due, next_input;	/* rx_due 0: no timeout waits */
	struct {
		uint32 count;
		uint8 bytes;		/* one at a time */
	} rx, tx;
} Uart16550State;

void uart_16550_state(Uart16550 *u, const AthrillStateIo *io)
{
	UartReceive *rx = &u->rx;
	UartTransmit *tx = &u->tx;
	UartLine *line = &u->line;
	UartTerminal *terminal = &line->terminal;

	if (!rx->timeout_armed) {
		rx->timeout_clock = 0;	/* It is over and has no meaning. */
	}
	Uart16550State saved = {rx->timeout_clock, terminal->next_terminal, {rx->count, 0U}, {tx->tx_count, 0U}};

	ATHRILL_STATE_U64(io, tx, tx_due);
	ATHRILL_STATE_U64(io, &saved, rx_due);
	ATHRILL_STATE_U64(io, terminal, since);
	ATHRILL_STATE_U64(io, &saved, next_input);
	ATHRILL_STATE_BOOL(io, line, cts);
	ATHRILL_STATE_BOOL(io, u, irq_level);
	ATHRILL_STATE_BOOL(io, u, empty_interrupt);
	ATHRILL_STATE_BOOL(io, u, timeout);
	ATHRILL_STATE_BOOL(io, rx, overrun);
	uint8 fcr = uart_16550_regs_state(&u->regs, io);
	ATHRILL_STATE_U8(io, u, shift, UINT8_MAX);
	ATHRILL_STATE_U16(io, u, divisor, UINT16_MAX);
	uart_flow_state(&line->flow, io);

	unsigned most = uart_16550_fifo_enabled(fcr) ? u->fifo->depth : 1U;
	unsigned received = ATHRILL_STATE_U32(io, &saved, rx.count, most);
	unsigned waiting = ATHRILL_STATE_U32(io, &saved, tx.count, most);
	if (io->mode == ATHRILL_STATE_LOAD) {
		rx->timeout_clock = saved.rx_due;
		rx->timeout_armed = saved.rx_due != 0U;
		rx->head = 0;
		rx->count = received;
		terminal->next_terminal = saved.next_input;
		tx->tx_head = 0;
		tx->tx_count = waiting;
	}
	/* Only loading changes a character. */
	for (unsigned i = 0; i < received; i++) {
		uint16 *character = &rx->fifo[(rx->head + i) % UART_MODEL_CAPACITY];
		saved.rx.bytes = (uint8)*character;
		ATHRILL_STATE_U8(io, &saved, rx.bytes, UINT8_MAX);
		*character = saved.rx.bytes;
	}
	for (unsigned i = 0; i < waiting; i++) {
		uint8 *character = &tx->tx[(tx->tx_head + i) % UART_MODEL_CAPACITY];
		saved.tx.bytes = *character;
		ATHRILL_STATE_U8(io, &saved, tx.bytes, UINT8_MAX);
		*character = saved.tx.bytes;
	}
}

void uart_16550_loaded(Uart16550 *u)
{
	uart_16550_update_baud(u);
}
