/*
 * STM32F7/H7 USART/UART (RM0410 34, RM0433 48; the register-compatible v2
 * block), one model per Devicetree node (st,stm32-usart / st,stm32-uart),
 * with the chip on its line as its Devicetree child (the GPS), or a host
 * TCP or UDP link (DEVICE_CONFIG_STM32_UART<n>_TCP_PORT or _UDP_PEER_<k>,
 * with an optional _UDP_LISTEN_PORT for UDP).
 *
 * Ported unchanged from athrill-target-stm32's stm32_uart.c
 * (hakoniwalab/athrill-device#13 step 4-4): the transmitter (TDR, shift
 * register, TC at the end of a frame of the BRR baud rate), the receiver
 * (RDR, RXNE, characters a frame apart, input waiting for an enabled
 * receiver), TX/RX DMA (CR3 DMAT/DMAR), the console (its output to the host
 * console and DEVICE_CONFIG_STM32_UART_TX_FILE, its input from the debugger
 * and DEVICE_CONFIG_STM32_UART_RX_FILE after DEVICE_CONFIG_STM32_UART_RX_DELAY_MS,
 * plus stamped terminal input via the optional ABI 1.25 console_read),
 * the interrupt as a level made pending again by the tick.
 * DEVICE_CONFIG_STM32_UART_TX_INSTANT (nonzero, console UART only): a character
 * leaves the shift register at once (TXE and TC without the frame time), so a
 * firmware that polls its console does not wait; reception keeps its timing.
 * What changed with the move: the base, interrupt and chip come from the node
 * and the USART number and kernel clock divider from the base (H7 instances
 * carry athrill,stm32h7-uart: every USART at D2PCLK = CPU / 4); the console
 * writes through console_write; a register read ends the CPU batch through
 * end_batch (the target's read barrier did it); the console UART takes the
 * host's console input (Athrill's debugger serial) as its listener
 * (ABI 1.17 console_listen, channel 0).
 * A bus between machines (ABI 1.27, athrill,bus): a character is on the bus
 * from the start of its frame in the shift register, and is received at its
 * arrival, while the receiver is enabled and set as the sender. One that
 * arrives while RDR is full (with FIFOEN of the H7: the FIFO of 16) is lost and
 * sets ORE, or with OVRDIS replaces the one in RDR. The console UART on a bus
 * keeps its output, but neither the console, nor DEVICE_CONFIG_STM32_UART_RX_FILE,
 * nor DEVICE_CONFIG_STM32_UART_TX_INSTANT is used there.
 * DMA (step 4-5): the UART raises its "tx" request while CR3 DMAT is set,
 * the transmitter enabled and TDR empty (TXE), and its "rx" request while
 * CR3 DMAR is set and RDR full (RXNE) (RM0410 34.5.15), on its dmas tuples
 * (ABI 1.14 dma_request); the DMA writes TDR and reads RDR on the bus as
 * the CPU does. DEVICE_CONFIG_STM32_UART_TX_DMA still enables the transmit
 * request (0: never raised). A character the DMA reads at once keeps the
 * timing it had when the target's DMA took it without RDR.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_clock_rate.h"
#include "athrill_protocol_uart.h"
#include "serial_line.h"
#include "stm32_uart_link.h"
#include "stm32_uart_tcp.h"
#include "stm32_uart_udp.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>

#define USART_CR1	0x00U
#define USART_CR2	0x04U
#define USART_CR3	0x08U
#define USART_BRR	0x0CU
#define USART_GTPR	0x10U
#define USART_RTOR	0x14U
#define USART_RQR	0x18U
#define USART_ISR	0x1CU
#define USART_ICR	0x20U
#define USART_RDR	0x24U
#define USART_TDR	0x28U
#define USART_REGS_SIZE	0x2CU
#define USART_BLOCK_SIZE	0x400U

#define CR1_UE		(1U << 0)
#define CR1_RE		(1U << 2)
#define CR1_TE		(1U << 3)
#define CR1_RXNEIE	(1U << 5)
#define CR1_TCIE	(1U << 6)
#define CR1_TXEIE	(1U << 7)
#define CR1_PS		(1U << 9)
#define CR1_PCE		(1U << 10)
#define CR1_M0		(1U << 12)
#define CR1_OVER8	(1U << 15)
#define CR1_M1		(1U << 28)
#define CR1_FIFOEN	(1U << 29)	/* H7 only */
#define CR2_STOP_SHIFT	12U
#define CR2_RXINV	(1U << 16)

#define ISR_ORE		(1U << 3)
#define ISR_RXNE	(1U << 5)
#define ISR_TC		(1U << 6)
#define ISR_TXE		(1U << 7)
#define ISR_TEACK	(1U << 21)
#define ISR_REACK	(1U << 22)

#define CR3_EIE		(1U << 0)
#define CR3_DMAR	(1U << 6)
#define CR3_DMAT	(1U << 7)
#define CR3_OVRDIS	(1U << 12)

#define RQR_RXFRQ	(1U << 3)
#define ICR_ORECF	(1U << 3)
#define ICR_TCCF	(1U << 6)

/* Input queue of each UART (the console's debugger input, a chip's answers). */
#define INPUT_QUEUE_SIZE	1024U
/* Characters the receiver of the H7 holds with FIFOEN; without it, and on the F7, RDR holds one. */
#define RX_FIFO_SIZE	16U
/* At the end of the input file, appended data is looked for this often (CPU clocks). */
#define RX_FILE_POLL_CLOCKS	1000000U
#define RX_FILE_KEY		"DEVICE_CONFIG_STM32_UART_RX_FILE"


typedef struct Uart Uart;

struct Uart {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	uint32 number;
	uint32 base;
	uint32 divider;		/* CPU clocks per USART kernel clock (PCLK) */
	std_bool h7;
	AthrillDeviceIrqLine irq;
	uint32 regs[USART_REGS_SIZE / 4U];
	/* transmitter */
	std_bool tdr_full;
	uint8 tdr;
	uint64 shift_end;	/* the clock the frame in the shift register is sent */
	std_bool tx_instant;	/* DEVICE_CONFIG_STM32_UART_TX_INSTANT on the console UART */
	std_bool sending;	/* a frame was sent since TC was last set */
	std_bool tc;
	/* receiver */
	std_bool rxne;
	uint32 rdr;
	uint64 rx_next;		/* the earliest clock of the next character */
	uint64 rx_start;	/* the clock at which UE and RE became set */
	uint64 rx_terminal_next;	/* a terminal byte waits a frame from the last arrival */
	uint64 now;
	uint32 asserted;	/* the interrupt line as last seen */
	/* input waiting to arrive */
	uint8 input[INPUT_QUEUE_SIZE];
	uint32 input_head;
	uint32 input_count;
	/* the chip on the line: the Devicetree child, or a host link */
	const AthrillDeviceUartPeripheralOps *chip_ops;
	void *chip;
	AthrillDeviceUartLinks *links;
	Stm32UartLink link;
	UartTcp *tcp;
	UartUdp *udp;
	uint64 udp_quiet_min;	/* 1 ms of guest time */
	AthrillChannel *channel;
	AthrillUartProtocol *protocol;
	/* the console (DEVICE_CONFIG_STM32_CONSOLE_UART, 3 by default) */
	std_bool console;
	std_bool (*console_read)(void *target, uint32 channel, uint64 since, uint8 *data);
	FILE *rx_file;
	FILE *tx_file;
	const char *tx_path;
	uint64 rx_file_poll;	/* next poll after EOF, or zero if the file is ready to read */
	uint64 rx_file_start;
	std_bool tx_dma_enabled;
	/* DMA request lines (ABI 1.14) */
	const AthrillDeviceResourceOps *resources;
	void *context;
	std_bool tx_request;	/* the levels last told to the DMA */
	std_bool rx_request;
	std_bool advancing;	/* in advance_to: a DMA access does not advance again */
	/* athrill,peer-line: the chip's line settings; its bytes arrive only while the UART matches */
	std_bool peer_line;
	uint32 peer_baud;
	uint32 peer_data_bits;
	uint32 peer_parity;	/* 0 none, 1 odd, 2 even */
	uint32 peer_stop_bits;	/* 1 or 2 */
	uint32 peer_inverted;	/* 0 or 1 */
	/* athrill,bus: the line goes to another machine */
	std_bool on_bus;
	std_bool bus_receiving;	/* as last told to the bus */
	std_bool bus_warned;
	std_bool overrun;	/* ORE; without a bus, input waits instead */
	std_bool overrun_warned;
};

/* USART1..UART8 by base; the kernel clock divider is the clock tree PX4 and
 * the STM32Cube defaults use: F7 APB1 = HCLK/4 (USART2, 3, UART4, 5, 7, 8),
 * APB2 = HCLK/2 (USART1, 6); H743 D2PCLK1 and D2PCLK2 both 120 MHz with the
 * 480 MHz CPU clock. */
static const uint32 uart_bases[8] = {
	0x40011000U, 0x40004400U, 0x40004800U, 0x40004C00U,
	0x40005000U, 0x40011400U, 0x40007800U, 0x40007C00U,
};
static const uint32 f7_dividers[8] = { 2U, 4U, 4U, 4U, 4U, 2U, 4U, 4U };
static const uint32 h7_dividers[8] = { 4U, 4U, 4U, 4U, 4U, 4U, 4U, 4U };


static void write_tdr(Uart *u, uint8 data);
static void advance_to(Uart *u, uint64 now);
static std_bool listening(const Uart *u);
static sint32 push_input(Uart *u, uint8 data);
static void request_tick(const Uart *u);
static sint32 console_receive(void *instance, uint8 data);

static uint64 host_clock(const Uart *u)
{
	return u->target_ops->time_now(u->target);
}
static uint32 reg(const Uart *u, uint32 offset)
{
	return u->regs[offset / 4U];
}

static std_bool enabled(const Uart *u, uint32 bit)
{
	return (reg(u, USART_CR1) & (CR1_UE | bit)) == (CR1_UE | bit);
}

/* CPU clocks of one frame: start bit, data bits, stop bits at the baud rate of BRR. */
static uint64 frame_clocks(const Uart *u)
{
	uint32 cr1 = reg(u, USART_CR1);
	uint32 brr = reg(u, USART_BRR) & 0xFFFFU;
	uint64 bit2;		/* kernel clocks of two bits */
	uint64 half_bits;	/* the frame in half bits */
	uint32 stop;

	if ((cr1 & CR1_OVER8) != 0U) {
		/* baud = 2 x fck / USARTDIV, USARTDIV = BRR[15:4] : BRR[2:0] << 1 */
		bit2 = (uint64)((brr & 0xFFF0U) | ((brr & 7U) << 1));
	}
	else {
		bit2 = 2U * (uint64)brr;
	}
	if (bit2 == 0U) {
		bit2 = 2U;
	}
	half_bits = 2U + 16U;	/* start, 8 data bits */
	if ((cr1 & CR1_M1) != 0U) {
		half_bits -= 2U;	/* 7 data bits */
	}
	else if ((cr1 & CR1_M0) != 0U) {
		half_bits += 2U;	/* 9 data bits */
	}
	stop = (reg(u, USART_CR2) >> CR2_STOP_SHIFT) & 3U;
	half_bits += (stop == 0U) ? 2U : ((stop == 1U) ? 1U : ((stop == 2U) ? 4U : 3U));
	return (half_bits * bit2 * u->divider) / 4U;
}

/* CPU clocks a transmitted frame takes: none with DEVICE_CONFIG_STM32_UART_TX_INSTANT. */
static uint64 tx_frame_clocks(const Uart *u)
{
	return u->tx_instant ? 0U : frame_clocks(u);
}

static sint32 channel_child_receive(void *context, uint8 data,
	uint64 completion_time)
{
	Uart *u = context;
	(void)completion_time;
	if (u->tcp != NULL) {
		stm32_uart_tcp_transmit(u->tcp, data);
		return 0;
	}
	if (u->udp != NULL) {
		stm32_uart_udp_transmit(u->udp, data);
		return 0;
	}
	return u->chip_ops->receive_byte(u->chip, data);
}

static sint32 channel_owner_receive(void *context, uint8 data,
	uint64 completion_time)
{
	Uart *u = context;
	(void)completion_time;
	return push_input(u, data);
}

static void channel_disconnect(Uart *u)
{
	if (u->protocol != NULL) {
		(void)athrill_uart_close(u->protocol, u->now);
		athrill_uart_protocol_destroy(u->protocol);
		u->protocol = NULL;
	}
	athrill_channel_destroy(u->channel);
	u->channel = NULL;
}

/* Keep the protocol's completion clock equal to this UART's current frame. */
static std_bool channel_connect(Uart *u)
{
	AthrillChannelConfig config = {0};
	AthrillUartTiming timing;
	uint64 ticks;
	if (u->tcp == NULL && u->udp == NULL &&
	    (u->chip_ops == NULL || u->chip_ops->receive_byte == NULL)) {
		return FALSE;
	}
	ticks = frame_clocks(u);
	if (u->protocol != NULL &&
	    athrill_uart_frame_ticks(u->protocol) == ticks) {
		return TRUE;
	}
	if (u->protocol != NULL) {
		(void)athrill_uart_close(u->protocol, u->now);
		athrill_uart_protocol_destroy(u->protocol);
		u->protocol = NULL;
	}
	if (u->channel == NULL) {
		config.peripheral_width = 1U;
		config.memory_width = 1U;
		config.capacity = 1U;
		config.threshold = 1U;
		config.burst = 1U;
		config.count_kind = ATHRILL_CHANNEL_COUNT_SELECTION;
		config.directions = ATHRILL_CHANNEL_ALLOW_EXCHANGE;
		if (athrill_channel_create(&config, &u->channel) != 0) {
			return FALSE;
		}
	}
	/* A synthetic 10-bit frame makes the plug-in report exactly ticks. */
	timing.clock_hz = ticks;
	timing.baud = 10U;
	timing.data_bits = 8U;
	timing.stop_bits = 1U;
	timing.parity = FALSE;
	if (athrill_uart_protocol_create(u->channel, &timing,
		channel_child_receive, u, channel_owner_receive, u,
		&u->protocol) != 0 ||
	    athrill_uart_open(u->protocol, u->now) != 0) {
		athrill_uart_protocol_destroy(u->protocol);
		u->protocol = NULL;
		return FALSE;
	}
	return TRUE;
}

/* Bits of a word on the line, with the parity bit */
static uint32 word_bits(const Uart *u)
{
	uint32 cr1 = reg(u, USART_CR1);

	return ((cr1 & CR1_M1) != 0U) ? 7U : (((cr1 & CR1_M0) != 0U) ? 9U : 8U);
}

/* Kernel clocks of two bits */
static uint64 two_bit_clocks(const Uart *u)
{
	uint32 brr = reg(u, USART_BRR) & 0xFFFFU;

	return ((reg(u, USART_CR1) & CR1_OVER8) != 0U) ? (uint64)((brr & 0xFFF0U) | ((brr & 7U) << 1)) : 2U * (uint64)brr;
}

/* The line as the registers set it, for a bus between machines */
static AthrillDeviceBusSerial line_settings(const Uart *u)
{
	static const uint8 stop_half_bits[4] = { 2U, 1U, 4U, 3U };
	AthrillDeviceBusSerial line = {0};
	uint32 cr1 = reg(u, USART_CR1);
	uint64 clocks = two_bit_clocks(u) * u->divider;

	if (clocks != 0U) {
		AthrillClockRate rate = { u->target_ops->time_frequency_hz(u->target) };

		line.baud = (uint32)athrill_clock_counts_hz(rate, 2U, clocks);
	}
	line.parity = ((cr1 & CR1_PCE) == 0U) ? 0U : (((cr1 & CR1_PS) != 0U) ? 1U : 2U);
	line.data_bits = (uint8)(word_bits(u) - ((line.parity != 0U) ? 1U : 0U));
	line.stop_half_bits = stop_half_bits[(reg(u, USART_CR2) >> CR2_STOP_SHIFT) & 3U];
	return line;
}

static void bus_submit(Uart *u, uint8 data, uint64 start)
{
	AthrillDeviceBusFrame frame = {0};

	frame.data = &data;
	frame.size = 1U;
	frame.as.serial = line_settings(u);
	(void)u->resources->bus_submit(u->context, start, frame_clocks(u), &frame);
}

/* Characters that can wait for the software */
static uint32 receive_capacity(const Uart *u)
{
	return (u->h7 && ((reg(u, USART_CR1) & CR1_FIFOEN) != 0U)) ? RX_FIFO_SIZE : 1U;
}

/* A character has arrived, and the one before has not been read (RM0410 34.5.3, RM0433 48.5.6). */
static void overrun(Uart *u, uint8 data)
{
	if ((reg(u, USART_CR3) & CR3_OVRDIS) != 0U) {
		u->rdr = data;
		return;
	}
	u->overrun = TRUE;
	if (!u->overrun_warned) {
		u->overrun_warned = TRUE;
		fprintf(stderr, "WARNING: USART%u: characters are lost: the software has not read the one before (overrun)\n",
			u->number);
	}
}

/* A character from another machine, at its arrival */
static void bus_received(void *instance, uint64 now, const AthrillDeviceBusFrame *frame)
{
	Uart *u = instance;
	const AthrillDeviceBusSerial line = line_settings(u);
	char name[8];

	advance_to(u, now);
	if (!listening(u)) {
		return;		/* switched off during the frame */
	}
	if (!serial_line_matches(&line, &frame->as.serial)) {
		(void)snprintf(name, sizeof(name), "USART%u", u->number);
		serial_line_warn(&u->bus_warned, name, &line, &frame->as.serial);
		return;
	}
	if ((u->input_count + (u->rxne ? 1U : 0U)) >= receive_capacity(u)) {
		overrun(u, frame->data[0]);
		request_tick(u);
		return;
	}
	(void)push_input(u, frame->data[0]);
	advance_to(u, now);
}

static const AthrillDeviceBusListenerOps bus_listener = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceBusListenerOps), bus_received, NULL
};

/* A character enters the shift register at clock start and leaves for the UART's sink. */
static void shift_out(Uart *u, uint8 data, uint64 start)
{
	uint64 completion;
	u->shift_end = start + tx_frame_clocks(u);
	u->sending = TRUE;
	if (u->console) {
		(void)u->target_ops->console_write(u->target, 0U, data);
		if (u->tx_file != NULL) {
			(void)fputc(data, u->tx_file);
		}
	}
	if (u->on_bus) {
		bus_submit(u, data, start);
	}
	/* A console/file sink and a host link may observe the same line. */
	if (channel_connect(u)) {
		(void)athrill_uart_send_to_child(u->protocol, data, start,
			&completion);
	}
}

/*
 * Input waits for an enabled receiver (UE and RE). Reception does not depend
 * on RXNEIE or DMAR (RM0410 34.5.3, RM0433 48.5.6), so a polling driver
 * receives too. Debugger input can wait in the queue before RE is set.
 */
static std_bool listening(const Uart *u)
{
	return enabled(u, CR1_RE);
}

/* The bus asks at the start of a frame whether the receiver is on. */
static void tell_bus_state(Uart *u)
{
	std_bool receiving = listening(u);

	if (u->on_bus && (receiving != u->bus_receiving)) {
		u->bus_receiving = receiving;
		u->resources->bus_set_state(u->context, receiving ? ATHRILL_DEVICE_BUS_CAN_RECEIVE : 0U);
	}
}

static std_bool input_available(const Uart *u)
{
	return (u->input_count != 0U) || (u->rx_file != NULL && u->rx_file_poll == 0U);
}

/* [ADV-UART-008] Read the queue, then the file, then stamped terminal input. */
static std_bool next_input(Uart *u, uint8 *data)
{
	if (u->input_count != 0U) {
		*data = u->input[u->input_head];
		u->input_head = (u->input_head + 1U) % INPUT_QUEUE_SIZE;
		u->input_count--;
		return TRUE;
	}
	if (u->rx_file != NULL && u->rx_file_poll == 0U) {
		int c = fgetc(u->rx_file);
		if (c != EOF) {
			*data = (uint8)c;
			return TRUE;
		}
		clearerr(u->rx_file);
		u->rx_file_poll = u->now + RX_FILE_POLL_CLOCKS;
		if (u->console_read == NULL) {
			/* Preserve the existing receive delay after EOF for legacy targets. */
			u->rx_next = u->rx_file_poll;
		}
	}
	if (u->console_read != NULL && u->now >= u->rx_terminal_next &&
	    u->console_read(u->target, 0U, u->rx_start, data)) {
		u->rx_next = u->now;
		return TRUE;
	}
	return FALSE;
}

static std_bool wants_byte(const Uart *u)
{
	return u->tx_dma_enabled && enabled(u, CR1_TE) && (reg(u, USART_CR3) & CR3_DMAT) != 0U && !u->tdr_full;
}

/* The DMA requests follow DMAT/TE/TXE and DMAR/RXNE; the DMA is told each
 * change (it may move a character at once, and so come back here). */
static void update_requests(Uart *u)
{
	std_bool rx = u->rxne && ((reg(u, USART_CR3) & CR3_DMAR) != 0U);

	if (u->resources == NULL || u->resources->dma_request == NULL) {
		return;
	}
	if (rx != u->rx_request) {
		u->rx_request = rx;
		(void)u->resources->dma_request(u->context, "rx", rx);
	}
	/* Not before: the DMA may have written TDR within the request above. */
	std_bool tx = wants_byte(u);
	if (tx != u->tx_request) {
		u->tx_request = tx;
		(void)u->resources->dma_request(u->context, "tx", tx);
	}
}

/* The UART up to clock now. */
static void advance_to(Uart *u, uint64 now)
{
	uint8 data;

	if (now < u->now) {
		return;
	}
	u->now = now;
	u->advancing = TRUE;
	/* TDR into the shift register once the frame before is sent */
	if (u->tdr_full && (now >= u->shift_end)) {
		u->tdr_full = FALSE;
		shift_out(u, u->tdr, u->shift_end);
	}
	if (u->sending && !u->tdr_full && (now >= u->shift_end)) {
		u->sending = FALSE;
		u->tc = TRUE;
	}
	/* TXE requests move at most the shift-register byte and one TDR byte. */
	update_requests(u);
	/* end of the input file: look for appended data from time to time */
	if (u->rx_file_poll != 0U && now >= u->rx_file_poll) {
		u->rx_file_poll = 0U;
	}
	/* A DMA request stays asserted while RDR is full (a level: the stream
	 * takes it when it is enabled later). */
	update_requests(u);
	/* on a bus, what waits has been received already: it needs no time and no receiver here */
	if ((u->on_bus || listening(u)) && !u->rxne && (now >= u->rx_next) && next_input(u, &data)) {
		uint64 frame = u->on_bus ? 0U : frame_clocks(u);
		/* the character in RDR; with DMAR the stream reading RDR may take it at once */
		u->rdr = data;
		u->rxne = TRUE;
		update_requests(u);
		if (!u->rxne && u->rx_next < now) {
			/* taken: the next character is a frame after this one arrived */
			u->rx_next = now;
		}
		u->rx_next += frame;
		u->rx_terminal_next = now + frame;
	}
	u->advancing = FALSE;
}

static uint32 isr_value(const Uart *u)
{
	uint32 isr = 0U;
	uint32 cr1 = reg(u, USART_CR1);

	if (u->rxne) {
		isr |= ISR_RXNE;
	}
	if (u->overrun) {
		isr |= ISR_ORE;
	}
	if (u->tc) {
		isr |= ISR_TC;
	}
	if (!u->tdr_full) {
		isr |= ISR_TXE;
	}
	if ((cr1 & CR1_TE) != 0U) {
		isr |= ISR_TEACK;
	}
	if ((cr1 & CR1_RE) != 0U) {
		isr |= ISR_REACK;
	}
	return isr;
}

static uint32 interrupt_level(const Uart *u)
{
	uint32 cr1 = reg(u, USART_CR1);
	uint32 isr = isr_value(u);
	uint32 level;

	if ((cr1 & CR1_UE) == 0U) {
		return 0U;
	}
	level = isr & cr1 & (CR1_RXNEIE | CR1_TCIE | CR1_TXEIE);
	if (((cr1 & CR1_RXNEIE) != 0U) || ((reg(u, USART_CR3) & CR3_EIE) != 0U)) {
		level |= isr & ISR_ORE;
	}
	return level;
}

static void raise_interrupt(Uart *u)
{
	uint32 level = interrupt_level(u);
	uint32 rose = level & ~u->asserted;

	u->asserted = level;
	if ((level != 0U) && ((rose != 0U) || !u->target_ops->irq_is_active(u->target, u->irq))) {
		(void)u->target_ops->irq_set(u->target, u->irq, TRUE);
	}
}

static uint32 read_register(Uart *u, uint32 offset)
{
	switch (offset) {
	case USART_ISR:
		return isr_value(u);
	case USART_RDR:
		if (u->rxne) {
			u->rxne = FALSE;
			/* the next character is received while this one was waiting at the earliest */
			if (u->rx_next < u->now) {
				u->rx_next = u->now;
			}
		}
		return u->rdr;
	case USART_RQR:
	case USART_ICR:
		return 0U;
	default:
		return (offset < USART_REGS_SIZE) ? reg(u, offset) : 0U;
	}
}

static void write_tdr(Uart *u, uint8 data)
{
	if (!enabled(u, CR1_TE)) {
		return;
	}
	u->regs[USART_TDR / 4U] = data;
	u->tc = FALSE;
	if (u->tdr_full) {
		u->tdr = data;	/* TDR overwritten: the character before is lost */
	}
	else if (u->now >= u->shift_end) {
		shift_out(u, data, u->now);
	}
	else {
		u->tdr = data;
		u->tdr_full = TRUE;
		if (u->on_bus) {
			u->target_ops->end_batch(u->target);	/* the next tick reports when its frame starts */
		}
	}
}

static void write_register(Uart *u, uint32 offset, uint32 value, uint32 mask)
{
	switch (offset) {
	case USART_TDR:
		write_tdr(u, (uint8)(value & mask));
		return;
	case USART_RQR:
		if ((value & mask & RQR_RXFRQ) != 0U) {
			u->rxne = FALSE;
			if (u->on_bus) {
				u->input_count = 0U;	/* the FIFO */
			}
		}
		return;
	case USART_ICR:
		if ((value & mask & ICR_TCCF) != 0U) {
			u->tc = FALSE;
		}
		if ((value & mask & ICR_ORECF) != 0U) {
			u->overrun = FALSE;
		}
		return;
	case USART_ISR:
	case USART_RDR:
		return;
	default:
		break;
	}
	if (offset < USART_REGS_SIZE) {
		std_bool was_listening = offset == USART_CR1 && u->console && listening(u);
		u->regs[offset / 4U] = (u->regs[offset / 4U] & ~mask) | (value & mask);
		/* [ADV-UART-008] Bytes stamped before this receiver start are never read. */
		if (offset == USART_CR1 && u->console && !was_listening && listening(u)) {
			u->rx_start = u->now;
		}
	}
	if ((offset == USART_CR1) && ((reg(u, USART_CR1) & CR1_UE) == 0U)) {
		/* UE = 0 resets the transmitter and the receiver */
		u->tdr_full = FALSE;
		u->sending = FALSE;
		u->shift_end = u->now;
		u->tc = TRUE;
		u->rxne = FALSE;
		u->overrun = FALSE;
		if (u->on_bus) {
			u->input_count = 0U;
		}
	}
	tell_bus_state(u);
}

static sint32 uart_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	Uart *u = instance;
	uint32 offset;
	if (address < u->base || address >= (uint64)u->base + USART_BLOCK_SIZE ||
	    (size != 1U && size != 2U && size != 4U) || result == NULL) {
		return -1;
	}
	/* RDR consumes the received stream and ISR follows the line: the next
	 * instruction must see the effect (the target's read barrier did this). */
	u->target_ops->end_batch(u->target);
	offset = ((uint32)address - u->base) & ~3U;
	if (!u->advancing) {
		advance_to(u, host_clock(u));
	}
	*result = read_register(u, offset) >> (8U * (((uint32)address - u->base) & 3U));
	update_requests(u);
	request_tick(u);	/* RDR, for one, frees the receiver */
	return 0;
}

static sint32 uart_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Uart *u = instance;
	uint32 offset, shift, mask;
	if (address < u->base || address >= (uint64)u->base + USART_BLOCK_SIZE ||
	    (size != 1U && size != 2U && size != 4U)) {
		return -1;
	}
	offset = ((uint32)address - u->base) & ~3U;
	shift = 8U * (((uint32)address - u->base) & 3U);
	mask = ((size >= 4U) ? 0xFFFFFFFFU : ((1U << (8U * size)) - 1U)) << shift;
	if (!u->advancing) {
		advance_to(u, host_clock(u));
	}
	write_register(u, offset, (uint32)value << shift, mask);
	update_requests(u);
	request_tick(u);
	return 0;
}

static const AthrillDeviceMmioOps uart_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), uart_read, uart_write
};

/* ABI 1.19: ask for a tick (something changed the UART outside its tick). */
static void request_tick(const Uart *u)
{
	if ((u->resources != NULL)
	    && (u->resources->struct_size >= offsetof(AthrillDeviceResourceOps, request_tick) + sizeof(void *))
	    && (u->resources->request_tick != NULL)) {
		u->resources->request_tick(u->context);
	}
}

/* A character waiting to arrive at u; -1 when its queue is full. */
static sint32 push_input(Uart *u, uint8 data)
{
	if (u->input_count == INPUT_QUEUE_SIZE) {
		return -1;
	}
	u->input[(u->input_head + u->input_count) % INPUT_QUEUE_SIZE] = data;
	u->input_count++;
	request_tick(u);
	return 0;
}

/* The host's console input (ABI 1.17), for the console UART. */
static sint32 console_receive(void *instance, uint8 data)
{
	return push_input(instance, data);
}

/*
 * [ADV-UART-007] With athrill,peer-line, a byte from the chip decodes only
 * while the UART is set as the chip sends: baud within 3 %, the same data
 * bits, parity and stop bits, and RXINV equal to the chip's inversion.
 * Otherwise it is lost (a real receiver would see framing or parity errors
 * and garbage); a protocol scanner then never locks onto a foreign stream.
 */
static std_bool peer_line_matches(const Uart *u)
{
	uint32 cr1 = reg(u, USART_CR1);
	uint32 cr2 = reg(u, USART_CR2);
	uint32 brr = reg(u, USART_BRR) & 0xFFFFU;
	AthrillClockRate rate;
	uint64 want2;	/* CPU clocks of two bits at the peer's baud, x divider */
	uint64 got2;
	uint32 data, parity, stop;

	if (!u->peer_line) {
		return TRUE;
	}
	if (u->target_ops->time_frequency_hz == NULL ||
	    (rate.hz = u->target_ops->time_frequency_hz(u->target)) == 0U || brr == 0U) {
		return FALSE;
	}
	got2 = two_bit_clocks(u) * u->divider;
	want2 = athrill_clocks_of_counts(rate, 2U, u->peer_baud);
	if (got2 * 100U < want2 * 97U || got2 * 100U > want2 * 103U) {
		return FALSE;
	}
	parity = ((cr1 & CR1_PCE) == 0U) ? 0U : (((cr1 & CR1_PS) != 0U) ? 1U : 2U);
	data = word_bits(u) - ((parity != 0U) ? 1U : 0U);
	stop = (cr2 >> CR2_STOP_SHIFT) & 3U;
	stop = (stop == 0U) ? 1U : ((stop == 2U) ? 2U : 0U);	/* 0.5 and 1.5 match nothing */
	return (data == u->peer_data_bits && parity == u->peer_parity && stop == u->peer_stop_bits &&
		(((cr2 & CR2_RXINV) != 0U) ? 1U : 0U) == u->peer_inverted) ? TRUE : FALSE;
}

/* A byte from the chip (the child's uart_send, or a host link) onto the line. */
static sint32 chip_send(void *instance, uint8 data)
{
	Uart *u = instance;
	uint64 completion;
	if (!peer_line_matches(u)) {
		return 0;	/* sent, but not decodable at the UART's settings */
	}
	if (!channel_connect(u) ||
	    athrill_uart_send_from_child(u->protocol, data, host_clock(u), &completion) != 0) {
		return -1;
	}
	return 0;
}

/* A numeric host value (decimal), else fallback. */
static uint32 host_number(const Uart *u, const char *key, uint32 fallback)
{
	const char *text = NULL;
	if (u->target_ops->host_value == NULL ||
	    u->target_ops->host_value(u->target, key, &text) != 0 || text == NULL) {
		return fallback;
	}
	return (uint32)strtoul(text, NULL, 0);
}

static const char *host_text(const Uart *u, const char *key)
{
	const char *text = NULL;
	if (u->target_ops->host_value == NULL ||
	    u->target_ops->host_value(u->target, key, &text) != 0) {
		return NULL;
	}
	return text;
}

static sint32 uart_validate(const AthrillDeviceNode *node, char *error, uint32 error_size)
{
	uint32 base, size, i;
	if (node->ops->get_u32(node->context, "reg", 0U, &base) != 0 ||
	    node->ops->get_u32(node->context, "reg", 1U, &size) != 0 || size != USART_BLOCK_SIZE) {
		if (error != NULL && error_size != 0U) {
			(void)snprintf(error, error_size, "USART register window must be 0x400 bytes");
		}
		return -1;
	}
	for (i = 0U; i < 8U && uart_bases[i] != base; i++) {
	}
	if (i == 8U) {
		if (error != NULL && error_size != 0U) {
			(void)snprintf(error, error_size, "not an STM32 USART/UART base");
		}
		return -1;
	}
	return 0;
}

static sint32 uart_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Uart *u = calloc(1U, sizeof(*u));
	const void *data;
	uint32 size, i;
	std_bool h7;
	if (u == NULL || args->target_ops == NULL ||
	    args->node->ops->get_u32(args->node->context, "reg", 0U, &u->base) != 0) {
		free(u);
		return -1;
	}
	for (i = 0U; i < 8U && uart_bases[i] != u->base; i++) {
	}
	if (i == 8U) {
		free(u);
		return -1;
	}
	h7 = (args->node->ops->get_property != NULL &&
	      args->node->ops->get_property(args->node->context, "athrill,stm32h7-uart",
		&data, &size) == 0) ? TRUE : FALSE;
	u->number = i + 1U;
	u->h7 = h7;
	u->divider = h7 ? h7_dividers[i] : f7_dividers[i];
	if (args->node->ops->get_u32(args->node->context, "athrill,peer-line", 0U, &u->peer_baud) == 0) {
		if (args->node->ops->get_u32(args->node->context, "athrill,peer-line", 1U, &u->peer_data_bits) != 0 ||
		    args->node->ops->get_u32(args->node->context, "athrill,peer-line", 2U, &u->peer_parity) != 0 ||
		    args->node->ops->get_u32(args->node->context, "athrill,peer-line", 3U, &u->peer_stop_bits) != 0 ||
		    args->node->ops->get_u32(args->node->context, "athrill,peer-line", 4U, &u->peer_inverted) != 0 ||
		    u->peer_baud == 0U || u->peer_data_bits < 7U || u->peer_data_bits > 8U || u->peer_parity > 2U ||
		    (u->peer_stop_bits != 1U && u->peer_stop_bits != 2U) || u->peer_inverted > 1U) {
			fprintf(stderr, "USART%u: athrill,peer-line must be <baud data-bits(7|8) parity(0 none|1 odd|2 even) "
				"stop-bits(1|2) inverted(0|1)>\n", u->number);
			free(u);
			return -1;
		}
		u->peer_line = TRUE;
	}
	u->links = athrill_device_uart_links(args->node);
	u->target_ops = args->target_ops;
	u->target = args->target;
	*instance = u;
	return 0;
}

static void close_files(Uart *u)
{
	if (u->rx_file != NULL) {
		fclose(u->rx_file);
		u->rx_file = NULL;
	}
	if (u->tx_file != NULL) {
		fclose(u->tx_file);
		u->tx_file = NULL;
	}
}

static void uart_destroy(void *instance)
{
	Uart *u = instance;
	channel_disconnect(u);
	close_files(u);
	if (u->links == NULL) {
		stm32_uart_tcp_close(u->tcp);
		stm32_uart_udp_close(u->udp);
	}
	free(u);
}

static sint32 uart_read_link(const Uart *u, Stm32UartLink *link)
{
	char key[64], error[128];
	Stm32UartLinkValues values;
	unsigned int peer;

	(void)snprintf(key, sizeof(key), STM32_UART_TCP_PORT_KEY, u->number);
	values.tcp_port = host_text(u, key);
	for (peer = 0U; peer < STM32_UART_LINK_MAX_DESTINATIONS; peer++) {
		(void)snprintf(key, sizeof(key), STM32_UART_UDP_PEER_KEY, u->number, peer + 1U);
		values.udp_peers[peer] = host_text(u, key);
	}
	(void)snprintf(key, sizeof(key), STM32_UART_UDP_LISTEN_PORT_KEY, u->number);
	values.udp_listen_port = host_text(u, key);
	if (stm32_uart_link_parse(&values, u->number, link, error, sizeof(error)) != 0) {
		fprintf(stderr, "%s\n", error);
		return -1;
	}
	return 0;
}

static sint32 connect_bus(Uart *u, const AthrillDeviceConnectArgs *args)
{
	if (args->resources->struct_size < offsetof(AthrillDeviceResourceOps, bus_set_state) +
	    sizeof(args->resources->bus_set_state) || args->resources->bus_connect == NULL) {
		return 0;
	}
	return args->resources->bus_connect(args->context, ATHRILL_DEVICE_BUS_SERIAL, &bus_listener, u);
}

static std_bool is_restoring(const Uart *u)
{
	const AthrillDeviceTargetOps *ops = u->target_ops;

	return ops->abi_minor >= 36U && ops->struct_size >= sizeof(*ops) && ops->restoring != NULL && ops->restoring(u->target);
}

static void open_link(Uart *u)
{
	if (u->link.kind == STM32_UART_LINK_TCP) {
		UartTcp *existing = u->links != NULL ? u->links->tcp[u->number - 1U] : u->tcp;
		u->tcp = stm32_uart_tcp_open(existing, u->number, u->link.tcp_port);
		if (u->links != NULL && u->tcp != NULL) {
			u->links->tcp[u->number - 1U] = u->tcp;
		}
	}
	else if (u->link.kind == STM32_UART_LINK_UDP) {
		UartUdp *existing = u->links != NULL ? u->links->udp[u->number - 1U] : u->udp;
		u->udp = stm32_uart_udp_open(existing, u->number, &u->link);
		if (u->links != NULL && u->udp != NULL) {
			u->links->udp[u->number - 1U] = u->udp;
		}
	}
}

static sint32 uart_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Uart *u = instance;

	if (uart_read_link(u, &u->link) != 0) {
		return -1;
	}
	if (u->link.kind != STM32_UART_LINK_NONE && stm32_uart_link_apply_index(&u->link,
		host_number(u, ATHRILL_DEVICE_MACHINE_INDEX_HOST_VALUE, 0U)) != 0) {
		fprintf(stderr, "UART%u: local port plus machine index exceeds 65535\n", u->number);
		return -1;
	}
	if (u->target_ops->time_now == NULL || u->target_ops->irq_set == NULL ||
	    u->target_ops->irq_is_active == NULL || u->target_ops->end_batch == NULL ||
	    u->target_ops->console_write == NULL ||
	    args->resources->get_interrupt(args->context, NULL, 0U, &u->irq) != 0 ||
	    args->resources->uart_listen(args->context, chip_send, u) != 0) {
		return -1;
	}
	u->resources = args->resources;
	u->context = args->context;
	if (args->resources->get_uart_peripheral(args->context, 0U, &u->chip_ops, &u->chip) != 0) {
		u->chip_ops = NULL;
		u->chip = NULL;
	}
	switch (connect_bus(u, args)) {
	case 0:
		break;
	case 1:
		if (u->chip_ops != NULL || u->link.kind != STM32_UART_LINK_NONE) {
			fprintf(stderr, "ERROR: USART%u: athrill,bus, a chip as its child and a host link exclude each other\n",
				u->number);
			return -1;
		}
		u->on_bus = TRUE;
		break;
	default:
		return -1;
	}
	/* a host link replaces the chip, as the target attached it after the board */
	if (!is_restoring(u)) {
		open_link(u);
	}
	return 0;
}

static void open_output(Uart *u)
{
	if (u->tx_path == NULL || u->tx_file != NULL) {
		return;
	}
	u->tx_file = fopen(u->tx_path, "wb");
	if (u->tx_file == NULL) {
		printf("WARNING: can not open UART output file %s\n", u->tx_path);
	}
}

static sint32 uart_reset(void *instance)
{
	Uart *u = instance;
	const AthrillDeviceTargetOps *ops = u->target_ops;
	const char *rx_path;
	uint32 console = host_number(u, "DEVICE_CONFIG_STM32_CONSOLE_UART", 3U);
	uint32 rx_delay_ms = host_number(u, "DEVICE_CONFIG_STM32_UART_RX_DELAY_MS", 0U);
	AthrillClockRate rate = { 0U };

	if (u->target_ops->time_frequency_hz != NULL) {
		rate.hz = u->target_ops->time_frequency_hz(u->target);
	}
	u->udp_quiet_min = athrill_clock_at_units_up(rate, 1U, ATHRILL_MSEC_PER_SECOND);
	channel_disconnect(u);
	close_files(u);
	memset(u->regs, 0, sizeof(u->regs));
	u->tdr_full = FALSE;
	u->tdr = 0U;
	u->shift_end = 0U;
	u->sending = FALSE;
	u->tc = TRUE;
	u->rxne = FALSE;
	u->rdr = 0U;
	u->rx_next = 0U;
	u->rx_start = 0U;
	u->rx_terminal_next = 0U;
	u->now = 0U;
	u->asserted = 0U;
	u->input_head = 0U;
	u->input_count = 0U;
	u->tx_dma_enabled = host_number(u, "DEVICE_CONFIG_STM32_UART_TX_DMA", 0U) != 0U;
	u->tx_request = FALSE;
	u->rx_request = FALSE;
	u->advancing = FALSE;
	u->console = (u->number == console) ? TRUE : FALSE;
	u->bus_receiving = FALSE;	/* the runtime has reset the port */
	u->bus_warned = FALSE;
	u->overrun = FALSE;
	u->overrun_warned = FALSE;
	u->tx_instant = u->console && !u->on_bus &&
		(host_number(u, "DEVICE_CONFIG_STM32_UART_TX_INSTANT", 0U) != 0U);
	u->rx_file_poll = 0U;
	u->console_read = NULL;
	u->tx_path = u->console ? host_text(u, "DEVICE_CONFIG_STM32_UART_TX_FILE") : NULL;
	if (u->console) {
		if (!u->on_bus && u->target_ops->abi_minor >= 25U &&
		    u->target_ops->struct_size >= offsetof(AthrillDeviceTargetOps, console_read) + sizeof(u->console_read)) {
			u->console_read = u->target_ops->console_read;
		}
		/* the console UART takes the host's console input (channel 0) */
		if (!u->on_bus && u->resources != NULL && u->resources->console_listen != NULL) {
			(void)u->resources->console_listen(u->context, 0U, console_receive, u);
		}
		u->rx_file_start = u->on_bus ? 0U :
			athrill_clock_at_units_up(rate, rx_delay_ms, ATHRILL_MSEC_PER_SECOND);
		u->rx_next = u->rx_file_start;
		rx_path = host_text(u, RX_FILE_KEY);
		if (rx_path != NULL && !u->on_bus) {
			u->rx_file = fopen(rx_path, "rb");
			if (u->rx_file == NULL) {
				printf("WARNING: can not open UART input file %s\n", rx_path);
			}
		}
		if (!is_restoring(u)) {
			open_output(u);
		}
	}
	(void)channel_connect(u);
	return 0;
}

static void report_interval(AthrillDeviceTickResult *result, const Uart *u, uint64 at)
{
	uint64 until = (at > u->now) ? (at - u->now) : 1U;

	if (until < result->next_event_interval) {
		result->next_event_interval = until;
	}
}

/*
 * ABI 1.19: a tick before the next reported event does nothing observable
 * when the UART has no host link (polled every tick), no interrupt
 * line is high (a high line is pended again once its handler is no longer
 * active, which the CPU decides) and nothing is being sent (the end of a
 * frame writes the console or file and moves the DMA requests at a time
 * that is reported only with its interrupt enabled). Reception's next
 * character is a reported event; register accesses and input ask for a
 * tick (request_tick).
 */
static void uart_tick_contract(const Uart *u, AthrillDeviceTickResult *result)
{
	if ((u->tcp == NULL) && (u->udp == NULL) && (u->asserted == 0U) &&
	    !u->tdr_full && !u->sending) {
		result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	}
}

static sint32 uart_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Uart *u = instance;
	uint32 cr1;

	/* the host link's bytes first, as the target ticked its links before
	 * its UARTs */
	if (u->tcp != NULL) {
		stm32_uart_tcp_poll(u->tcp, chip_send, u);
	}
	else if (u->udp != NULL) {
		/*
		 * a datagram leaves once the line has been quiet for 1 ms of guest
		 * time or 16 character times, whichever is longer: the guest can
		 * hold back the last byte of a packet for its own CPU time, which
		 * does not depend on the baud rate
		 */
		uint64 quiet = 16U * frame_clocks(u);
		if (quiet < u->udp_quiet_min) {
			quiet = u->udp_quiet_min;
		}
		stm32_uart_udp_poll(u->udp, chip_send, u, now, quiet);
	}
	cr1 = reg(u, USART_CR1);
	advance_to(u, now);
	if ((cr1 & CR1_UE) == 0U) {
		uart_tick_contract(u, result);
		return 0;
	}
	raise_interrupt(u);
	/* the clock skips no further than the next change of an enabled flag, or the next input */
	if (((cr1 & CR1_TXEIE) != 0U) && u->tdr_full) {
		report_interval(result, u, u->shift_end);
	}
	if (((cr1 & CR1_TCIE) != 0U) && (u->tdr_full || u->sending)) {
		report_interval(result, u, u->tdr_full ? (u->shift_end + tx_frame_clocks(u)) : u->shift_end);
	}
	if (u->tx_dma_enabled && ((reg(u, USART_CR3) & CR3_DMAT) != 0U) && (u->tdr_full || u->sending)) {
		report_interval(result, u, u->shift_end);
	}
	if (u->on_bus && u->tdr_full) {
		report_interval(result, u, u->shift_end);	/* the bus wants to know a frame's start in time (DB-27) */
	}
	if (listening(u)) {
		/* [ADV-UART-008] Once a frame is due, an empty terminal needs no
		 * deadline. console_arrived requests a tick when more bytes are stamped. */
		if (!u->rxne) {
			if (input_available(u)) {
				report_interval(result, u, u->rx_next);
			}
			else if (u->console_read != NULL) {
				uint64 at = u->rx_terminal_next > u->rx_next ? u->rx_terminal_next : u->rx_next;
				if (now < at) {
					report_interval(result, u, at);
				}
			}
		}
		if (u->rx_file_poll != 0U) {
			report_interval(result, u, u->rx_file_poll);
		}
	}
	uart_tick_contract(u, result);
	return 0;
}

typedef struct {
	uint8 last;
	uint8 front;
	uint64 position;	/* in the input file */
	uint64 beginning;	/* the hash of what is before it */
} UartLatches;

/* FNV-1a of the input file until then. 0: the file is shorter. */
static uint64 file_beginning(FILE *file, uint64 size)
{
	uint64 hash = 14695981039346656037ULL;
	if (file == NULL) {
		return size == 0U ? hash : 0U;
	}
	long position = ftell(file);
	rewind(file);
	for (uint64 i = 0U; i < size && hash != 0U; i++) {
		int c = fgetc(file);
		hash = c == EOF ? 0U : (hash ^ (uint8)c) * 1099511628211ULL;
	}
	(void)fseek(file, position, SEEK_SET);
	return hash;
}

/* A new connection after a restore: bytes that wait for it are lost, as when the cable is pulled. */
static void uart_ask(void *instance, const AthrillStateIo *io)
{
	Uart *u = instance;
	char key[64];

	if (u->tcp != NULL) {
		(void)snprintf(key, sizeof(key), STM32_UART_TCP_PORT_KEY, u->number);
		io->outside(io->context, "UART over TCP", key);
	}
	if (u->udp != NULL) {
		(void)snprintf(key, sizeof(key), STM32_UART_UDP_PEER_KEY, u->number, 1U);
		io->outside(io->context, "UART over UDP", key);
	}
}

static void uart_fields(void *instance, const AthrillStateIo *io)
{
	Uart *u = instance;
	Uart zero = {0};
	UartLatches latches = {reg(u, USART_TDR), u->rdr, u->rx_file ? (uint64)ftell(u->rx_file) : 0U, 0U};
	uint32 cr1 = ATHRILL_STATE_U32(io, u, regs[0], UINT32_MAX);
	for (uint32 i = 1U; i <= USART_RTOR / 4U; i++) {
		ATHRILL_STATE_U32(io, u, regs[i], UINT32_MAX);
	}
	ATHRILL_STATE_U8(io, &latches, last, UINT8_MAX);
	ATHRILL_STATE_BOOL(io, u, tdr_full);
	std_bool sending = ATHRILL_STATE_BOOL(io, u, sending);
	Uart *frame = sending ? u : &zero;
	ATHRILL_STATE_U64(io, frame, shift_end);
	ATHRILL_STATE_BOOL(io, u, tc);
	ATHRILL_STATE_BOOL(io, u, overrun);
	ATHRILL_STATE_U8(io, &latches, front, UINT8_MAX);
	ATHRILL_STATE_BOOL(io, u, rxne);
	uint32 count = ATHRILL_STATE_U32(io, u, input_count, INPUT_QUEUE_SIZE);
	uint32 head = io->mode == ATHRILL_STATE_LOAD ? 0U : u->input_head;
	for (uint32 i = 0U; i < count; i++) {
		ATHRILL_STATE_U8(io, u, input[(head + i) % INPUT_QUEUE_SIZE], UINT8_MAX);
	}
	ATHRILL_STATE_U64(io, u->on_bus ? &zero : u, rx_next);
	ATHRILL_STATE_U64(io, u->console_read ? u : &zero, rx_terminal_next);
	std_bool receiving = (cr1 & (CR1_UE | CR1_RE)) == (CR1_UE | CR1_RE);
	ATHRILL_STATE_U64(io, u->console_read && receiving ? u : &zero, rx_start);
	ATHRILL_STATE_U64(io, u->rx_file ? u : &zero, rx_file_poll);
	uint64 position = ATHRILL_STATE_U64(io, &latches, position);
	uint64 mine = file_beginning(u->rx_file, position);
	latches.beginning = mine;
	if (ATHRILL_STATE_U64(io, &latches, beginning) != mine) {
		io->refuse(io->context, RX_FILE_KEY ": what was read of it has to be the same, the rest can differ");
	}
	ATHRILL_STATE_U32(io, u, asserted, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, u->on_bus ? u : &zero, bus_warned);
	ATHRILL_STATE_BOOL(io, u->on_bus ? u : &zero, overrun_warned);
	if (io->mode == ATHRILL_STATE_LOAD) {
		u->regs[USART_TDR / 4U] = latches.last;
		u->rdr = latches.front;
		if (u->rx_file) {
			(void)fseek(u->rx_file, (long)latches.position, SEEK_SET);
		}
	}
}

static void uart_loaded(void *instance)
{
	Uart *u = instance;
	u->tdr = u->tdr_full ? (uint8)reg(u, USART_TDR) : 0U;
	u->input_head = 0U;
	u->rx_request = u->resources->dma_request && u->rxne && (reg(u, USART_CR3) & CR3_DMAR);
	u->tx_request = u->resources->dma_request && wants_byte(u);
	u->bus_receiving = u->on_bus && listening(u);
	open_output(u);
	open_link(u);
	if (u->rx_file != NULL) {
		request_tick(u);	/* there can be input that was not there when the last tick told its next one */
	}
}

static const AthrillDeviceStateOps uart_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "st,stm32-usart", 1, uart_ask, uart_fields, uart_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_stm32_uart_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "stm32-uart", "1", uart_validate,
	uart_create, uart_destroy, &uart_mmio, NULL, NULL, NULL, uart_connect,
	uart_reset, uart_tick, NULL, NULL, &uart_state
};
