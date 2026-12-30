/*
 * The bxCAN of the STM32F7 (RM0410 Rev 5, chapter 40; section numbers are in brackets). docs/design/stm32-bxcan.md
 * tells what it does and what it leaves out.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_can_frame.h"
#include "athrill_clock_rate.h"
#include "models.h"
#include "stm32_bxcan_filter.h"
#include "tick_request.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define CAN_MCR		0x00U
#define CAN_MSR		0x04U
#define CAN_TSR		0x08U
#define CAN_RF0R	0x0CU
#define CAN_RF1R	0x10U
#define CAN_IER		0x14U
#define CAN_ESR		0x18U
#define CAN_BTR		0x1CU
#define CAN_TX		0x180U	/* TIxR, TDTxR, TDLxR, TDHxR of three mailboxes */
#define CAN_RX		0x1B0U	/* RIxR, RDTxR, RDLxR, RDHxR of two FIFOs */
#define CAN_RX_END	0x1D0U
#define CAN_BLOCK	0x400U

#define MCR_INRQ	(1U << 0)
#define MCR_SLEEP	(1U << 1)
#define MCR_TXFP	(1U << 2)
#define MCR_RFLM	(1U << 3)
#define MCR_NART	(1U << 4)
#define MCR_AWUM	(1U << 5)
#define MCR_RESET	(1U << 15)
#define MCR_WRITABLE	0x000100FFU
#define MCR_AFTER_RESET	0x00010002U

#define MSR_INAK	(1U << 0)
#define MSR_SLAK	(1U << 1)
#define MSR_ERRI	(1U << 2)
#define MSR_WKUI	(1U << 3)
#define MSR_SLAKI	(1U << 4)
#define MSR_LINE_FREE	0x00000C00U	/* RX and SAMP: the line is recessive */

/* of mailbox 0; those of the others are 8 and 16 bits higher */
#define TSR_RQCP	(1U << 0)
#define TSR_TXOK	(1U << 1)
#define TSR_ALST	(1U << 2)
#define TSR_TERR	(1U << 3)
#define TSR_RESULT	0x0FU		/* all four */
#define TSR_ABRQ	(1U << 7)
#define TSR_CODE_SHIFT	24U
#define TSR_TME_SHIFT	26U
#define TSR_LOW_SHIFT	29U

#define RFR_FMP		0x03U
#define RFR_FULL	(1U << 3)
#define RFR_FOVR	(1U << 4)
#define RFR_RFOM	(1U << 5)

#define IER_TMEIE	(1U << 0)
#define IER_FIFO_SHIFT	1U		/* FMPIE0, FFIE0, FOVIE0; those of FIFO 1 are 3 bits higher */
#define IER_EWGIE	(1U << 8)
#define IER_EPVIE	(1U << 9)
#define IER_LECIE	(1U << 11)
#define IER_ERRIE	(1U << 15)
#define IER_WKUIE	(1U << 16)
#define IER_SLKIE	(1U << 17)
#define IER_WRITABLE	0x00038F7FU

#define ESR_EWGF	(1U << 0)
#define ESR_EPVF	(1U << 1)
#define ESR_LEC		0x70U
#define LEC_ACKNOWLEDGE	0x30U
#define ESR_TEC_SHIFT	16U
#define ERROR_WARNING	96U
#define ERROR_PASSIVE	128U

#define BTR_AFTER_RESET	0x01230000U
#define BTR_WRITABLE	0xC37F03FFU
#define BTR_SILM	(1U << 31)
#define BTR_LBKM	(1U << 30)

#define TIR_TXRQ	(1U << 0)
#define ID_REMOTE	(1U << 1)
#define ID_EXTENDED	(1U << 2)
#define TDTR_WRITABLE	0xFFFF010FU

#define FMR_AFTER_RESET	0x2A1C0E01U
#define FMR_WRITABLE	0x00003F01U
#define BANKS_MASK	0x0FFFFFFFU

#define MAILBOXES	3U
#define FIFOS		2U
#define FIFO_DEPTH	3U
/* CAN1, CAN2 and CAN3 are on APB1. PX4 and the STM32Cube defaults run it at HCLK/4, as in stm32_uart.c. */
#define APB1_DIVIDER	4U
#define SYNC_BITS	11U	/* recessive bits before the controller takes part [40.4.2] */

enum { IRQ_TX, IRQ_RX0, IRQ_RX1, IRQ_SCE, IRQS };

typedef enum { MODE_SLEEP, MODE_INITIALIZATION, MODE_NORMAL } Mode;

/* Four registers of a mailbox: identifier, length, data low and data high */
typedef struct {
	uint32 word[4];
} Mailbox;

/* A transmit mailbox. The software sees TXRQ of its identifier: the request is pending. */
typedef struct {
	Mailbox registers;
	uint64 order;			/* of the requests */
	std_bool aborting;		/* ABRQ, until the request is over */
	std_bool single_shot;		/* NART, when the frame was booked */
	std_bool booked;		/* the bus has it as this request */
	std_bool cancelling;		/* the bus will answer */
	uint64 request;
} Transmit;

typedef struct {
	Mailbox frames[FIFO_DEPTH];	/* the oldest first */
	uint32 count;
	uint32 flags;			/* FULL and FOVR */
} Fifo;

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillClockRate rate;		/* of the machine */
	const char *path;
	uint64 base;
	uint64 filters_base;		/* of the controller that has the filters: this one or CAN1 */
	AthrillDeviceIrqLine irqs[IRQS];
	uint32 asserted;		/* a bit for each interrupt line */
	std_bool on_bus;
	uint32 bus_state;		/* as last told */
	std_bool filters_failed;	/* told once */
	std_bool fd_dropped;		/* told once */

	Mode mode;			/* INAK and SLAK follow it */
	std_bool leaving;		/* to normal mode, at the clock normal_at */
	uint64 normal_at;
	uint32 mcr;
	uint32 msr_flags;		/* ERRI, WKUI, SLAKI */
	uint32 tsr;			/* RQCP, TXOK, ALST and TERR of the three mailboxes */
	uint32 ier;
	uint32 lec;			/* in its place in ESR */
	uint32 errors;			/* TEC. Nothing makes a receive error, so REC is 0 */
	uint32 btr;
	Transmit transmit[MAILBOXES];
	uint64 requests;		/* counts them, for their order */
	int on_line;			/* without the bus: the mailbox that is being sent until line_free_at, or -1 */
	uint64 line_free_at;
	Fifo receive[FIFOS];
	uint32 filters[(BXCAN_FILTERS_END - BXCAN_FMR) / 4U];
} Bxcan;

/* ---- interrupts [40.8] ---- */

static uint32 irq_levels(const Bxcan *c)
{
	const uint32 any_rqcp = TSR_RQCP | (TSR_RQCP << 8U) | (TSR_RQCP << 16U);
	uint32 levels = 0U, i;

	if (((c->ier & IER_TMEIE) != 0U) && ((c->tsr & any_rqcp) != 0U)) {
		levels |= 1U << IRQ_TX;
	}
	for (i = 0U; i < FIFOS; i++) {
		const Fifo *fifo = &c->receive[i];
		uint32 enabled = c->ier >> (IER_FIFO_SHIFT + (3U * i));

		if ((((enabled & 1U) != 0U) && (fifo->count != 0U)) ||
		    (((enabled & 2U) != 0U) && ((fifo->flags & RFR_FULL) != 0U)) ||
		    (((enabled & 4U) != 0U) && ((fifo->flags & RFR_FOVR) != 0U))) {
			levels |= 1U << (IRQ_RX0 + i);
		}
	}
	if ((((c->ier & IER_ERRIE) != 0U) && ((c->msr_flags & MSR_ERRI) != 0U)) ||
	    (((c->ier & IER_WKUIE) != 0U) && ((c->msr_flags & MSR_WKUI) != 0U)) ||
	    (((c->ier & IER_SLKIE) != 0U) && ((c->msr_flags & MSR_SLAKI) != 0U))) {
		levels |= 1U << IRQ_SCE;
	}
	return levels;
}

/* The lines are levels: one that stays up is made pending again when its handler has ended, as the NVIC does. */
static void raise_interrupts(Bxcan *c)
{
	uint32 levels = irq_levels(c), i;

	for (i = 0U; i < IRQS; i++) {
		uint32 bit = 1U << i;

		if (((levels & bit) != 0U) &&
		    (((c->asserted & bit) == 0U) || !c->target_ops->irq_is_active(c->target, c->irqs[i]))) {
			(void)c->target_ops->irq_set(c->target, c->irqs[i], TRUE);
		}
	}
	c->asserted = levels;
}

/* ---- modes [40.4] ---- */

static uint32 bit_quanta(const Bxcan *c)
{
	return 3U + ((c->btr >> 16U) & 0xFU) + ((c->btr >> 20U) & 0x7U);
}

/* of the machine */
static uint32 quantum_clocks(const Bxcan *c)
{
	return ((c->btr & 0x3FFU) + 1U) * APB1_DIVIDER;
}

static void tell_bus_state(Bxcan *c)
{
	uint32 state = 0U;

	if (c->mode == MODE_SLEEP) {
		state = ATHRILL_DEVICE_BUS_CAN_RECEIVE;		/* a frame wakes it */
	} else if ((c->mode == MODE_NORMAL) && ((c->btr & BTR_LBKM) == 0U)) {
		state = ATHRILL_DEVICE_BUS_CAN_RECEIVE;
		if ((c->btr & BTR_SILM) == 0U) {
			state |= ATHRILL_DEVICE_BUS_CAN_ACKNOWLEDGE;
		}
	}
	if (c->on_bus && (state != c->bus_state)) {
		c->bus_state = state;
		c->resources->bus_set_state(c->context, state);
	}
}

static void set_mode(Bxcan *c, Mode mode)
{
	if ((mode == MODE_SLEEP) && (c->mode != MODE_SLEEP) && ((c->ier & IER_SLKIE) != 0U)) {
		c->msr_flags |= MSR_SLAKI;
	}
	if (mode != MODE_SLEEP) {
		c->msr_flags &= ~MSR_SLAKI;
	}
	c->mode = mode;
	c->leaving = FALSE;
}

static std_bool is_sending(const Bxcan *c)
{
	return (c->on_line >= 0) || c->transmit[0].booked || c->transmit[1].booked || c->transmit[2].booked;
}

static void cancel(Bxcan *c, Transmit *t)
{
	if (t->booked && !t->cancelling) {
		t->cancelling = TRUE;
		c->resources->bus_cancel(c->context, t->request);
	}
}

/* What INRQ and SLEEP ask for. A frame on the line ends first; what waits stays pending in its mailbox. */
static void follow_mcr(Bxcan *c, uint64 now)
{
	uint32 i;

	if ((c->mcr & (MCR_SLEEP | MCR_INRQ)) != 0U) {
		if (is_sending(c)) {
			for (i = 0U; i < MAILBOXES; i++) {
				cancel(c, &c->transmit[i]);
			}
		} else {
			set_mode(c, ((c->mcr & MCR_SLEEP) != 0U) ? MODE_SLEEP : MODE_INITIALIZATION);
		}
	} else if ((c->mode != MODE_NORMAL) && !c->leaving) {
		c->leaving = TRUE;
		c->normal_at = now + ((uint64)SYNC_BITS * bit_quanta(c) * quantum_clocks(c));
	}
}

/* ---- transmit mailboxes [40.7.1] ---- */

static std_bool is_pending(const Bxcan *c, uint32 mailbox)
{
	return (c->transmit[mailbox].registers.word[0] & TIR_TXRQ) != 0U;
}

/* data: 8 bytes, for the frame to point at */
static AthrillDeviceBusFrame frame_of(const Transmit *t, uint8_t *data)
{
	const uint32 *word = t->registers.word;
	const uint32 length = athrill_can_length((uint8_t)(word[1] & 0xFU), 0U);
	AthrillDeviceBusFrame frame;
	uint32 i;

	for (i = 0U; i < 8U; i++) {
		data[i] = (uint8_t)(word[2U + (i / 4U)] >> (8U * (i % 4U)));
	}
	memset(&frame, 0, sizeof(frame));
	frame.as.can.extended = ((word[0] & ID_EXTENDED) != 0U) ? 1U : 0U;
	frame.as.can.id = word[0] >> (frame.as.can.extended ? 3U : 21U);
	frame.as.can.remote = ((word[0] & ID_REMOTE) != 0U) ? 1U : 0U;
	frame.as.can.length = frame.as.can.remote ? length : 0U;
	frame.as.can.single_shot = t->single_shot ? 1U : 0U;
	frame.data = data;
	frame.size = frame.as.can.remote ? 0U : length;
	return frame;
}

static uint32 priority_of(const Transmit *t)
{
	uint8_t data[8];
	const AthrillDeviceBusFrame frame = frame_of(t, data);

	return athrill_can_priority(&frame.as.can);
}

/* Of two pending mailboxes, a below b: which one goes first */
static std_bool is_before(const Bxcan *c, uint32 a, uint32 b)
{
	if ((c->mcr & MCR_TXFP) != 0U) {
		return c->transmit[a].order < c->transmit[b].order;
	}
	return priority_of(&c->transmit[a]) <= priority_of(&c->transmit[b]);
}

/* The pending mailbox that goes first, or last. -1 without one. */
static int find_pending(const Bxcan *c, std_bool last)
{
	int found = -1;
	uint32 i;

	for (i = 0U; i < MAILBOXES; i++) {
		if (is_pending(c, i) && ((found < 0) || (is_before(c, (uint32)found, i) == last))) {
			found = (int)i;
		}
	}
	return found;
}

/*
 * The bus compares identifiers itself, so it gets all that is pending. But of requests with equal ones it takes the
 * older, where the chip takes the lower mailbox: that one has to be alone. So has the first in the order of requests.
 */
static std_bool may_book(Bxcan *c, uint32 mailbox)
{
	std_bool may = TRUE;
	uint32 i;

	if ((c->mcr & MCR_TXFP) != 0U) {
		return find_pending(c, FALSE) == (int)mailbox;
	}
	for (i = 0U; i < MAILBOXES; i++) {
		if ((i == mailbox) || !is_pending(c, i) ||
		    (priority_of(&c->transmit[i]) != priority_of(&c->transmit[mailbox]))) {
			continue;
		}
		if (i < mailbox) {
			may = FALSE;
		} else if (c->transmit[i].booked) {
			cancel(c, &c->transmit[i]);
			may = FALSE;
		}
	}
	return may;
}

/*
 * A controller that is alone tries again and again. Once it is error passive an attempt changes nothing, unless the
 * software has cleared LEC or its interrupt: those are left out, so that the time without events can be skipped.
 */
static std_bool attempt_shows(const Bxcan *c)
{
	return ((c->mcr & MCR_NART) != 0U) || ((c->btr & BTR_LBKM) != 0U) || (c->errors < ERROR_PASSIVE) ||
		(c->lec != LEC_ACKNOWLEDGE) || (((c->ier & IER_LECIE) != 0U) && ((c->msr_flags & MSR_ERRI) == 0U));
}

/* How long a frame takes at the bit rate of this controller */
static uint64 frame_clocks(const Bxcan *c, const AthrillDeviceBusFrame *frame)
{
	const uint32 rate = athrill_can_bits_per_second(c->rate.hz, quantum_clocks(c), bit_quanta(c));
	AthrillSimTime length;

	length.ns = athrill_can_frame_ns(frame, rate, 0U);
	return athrill_clock_at_time_up(c->rate, length);
}

/* Books what may be sent from now on. */
static void send_pending(Bxcan *c, uint64 now)
{
	const std_bool loopback = (c->btr & BTR_LBKM) != 0U, silent = (c->btr & BTR_SILM) != 0U;
	const std_bool to_bus = c->on_bus && !silent;
	uint32 i;

	if ((c->mode != MODE_NORMAL) || ((c->mcr & (MCR_SLEEP | MCR_INRQ)) != 0U) || (silent && !loopback)) {
		return;
	}
	if (!to_bus && ((c->on_line >= 0) || !attempt_shows(c))) {
		return;
	}
	for (i = 0U; i < MAILBOXES; i++) {
		Transmit *t = &c->transmit[i];
		uint8_t data[8];
		AthrillDeviceBusFrame frame;
		uint64 clocks;

		if (!is_pending(c, i) || t->booked || (to_bus ? !may_book(c, i) : (find_pending(c, FALSE) != (int)i))) {
			continue;
		}
		t->single_shot = (c->mcr & MCR_NART) != 0U;
		frame = frame_of(t, data);
		clocks = frame_clocks(c, &frame);
		if (!to_bus) {
			c->on_line = (int)i;
			c->line_free_at = now + clocks;
			break;
		}
		t->request = c->resources->bus_submit(c->context, now, clocks, &frame);
		t->booked = TRUE;
	}
}

static void request_over(Bxcan *c, uint32 mailbox, uint32 result)
{
	c->transmit[mailbox].registers.word[0] &= ~TIR_TXRQ;
	c->transmit[mailbox].aborting = FALSE;
	c->tsr |= (TSR_RQCP | result) << (8U * mailbox);
}

static uint32 error_flags(const Bxcan *c)
{
	return ((c->errors >= ERROR_WARNING) ? ESR_EWGF : 0U) | ((c->errors >= ERROR_PASSIVE) ? ESR_EPVF : 0U);
}

/* Nobody acknowledged. An error passive transmitter does not count that (ISO 11898-1). */
static void acknowledge_error(Bxcan *c)
{
	uint32 before = error_flags(c), risen;

	if (c->errors < ERROR_PASSIVE) {
		c->errors += 8U;
	}
	risen = error_flags(c) & ~before;
	c->lec = LEC_ACKNOWLEDGE;
	if (((c->ier & IER_LECIE) != 0U) || (((c->ier & IER_EWGIE) != 0U) && ((risen & ESR_EWGF) != 0U)) ||
	    (((c->ier & IER_EPVIE) != 0U) && ((risen & ESR_EPVF) != 0U))) {
		c->msr_flags |= MSR_ERRI;
	}
}

static void accept_frame(Bxcan *c, const AthrillDeviceBusFrame *frame);

/* The frame of a mailbox has ended on the line. */
static void frame_over(Bxcan *c, uint32 mailbox, std_bool acknowledged)
{
	Transmit *t = &c->transmit[mailbox];

	if (((c->btr & BTR_LBKM) != 0U) || acknowledged) {
		c->lec = 0U;
		if (c->errors != 0U) {
			c->errors--;
		}
		if ((c->btr & BTR_LBKM) != 0U) {
			uint8_t data[8];
			const AthrillDeviceBusFrame frame = frame_of(t, data);

			accept_frame(c, &frame);
		}
		request_over(c, mailbox, TSR_TXOK);
		return;
	}
	acknowledge_error(c);
	if (t->single_shot || t->aborting) {
		request_over(c, mailbox, TSR_TERR);
	}
}

/* What the clock alone brings: normal mode after 11 recessive bits, and the frames of a controller without the bus. */
static void advance_to(Bxcan *c, uint64 now)
{
	if (c->leaving && (now >= c->normal_at)) {
		set_mode(c, MODE_NORMAL);
		send_pending(c, c->on_bus ? now : c->normal_at);
	}
	while ((c->on_line >= 0) && (now >= c->line_free_at)) {
		const uint32 mailbox = (uint32)c->on_line;

		c->on_line = -1;
		frame_over(c, mailbox, FALSE);
		if ((c->mcr & (MCR_SLEEP | MCR_INRQ)) != 0U) {
			follow_mcr(c, now);
		}
		send_pending(c, c->line_free_at);
	}
}

static uint32 tsr_value(const Bxcan *c)
{
	const int last = find_pending(c, TRUE);
	uint32 value = c->tsr, pending = 0U, code = (uint32)last, i;

	for (i = MAILBOXES; i-- > 0U; ) {
		if (is_pending(c, i)) {
			pending++;
			value |= c->transmit[i].aborting ? (TSR_ABRQ << (8U * i)) : 0U;
		} else {
			value |= 1U << (TSR_TME_SHIFT + i);
			code = i;	/* the lowest free one */
		}
	}
	return value | (code << TSR_CODE_SHIFT) | ((pending > 1U) ? (1U << (TSR_LOW_SHIFT + (uint32)last)) : 0U);
}

static void write_tsr(Bxcan *c, uint32 value)
{
	uint32 i;

	for (i = 0U; i < MAILBOXES; i++) {
		uint32 bits = (value >> (8U * i)) & 0xFFU;

		/* RQCP clears the four, the others clear themselves */
		c->tsr &= ~((((bits & TSR_RQCP) != 0U) ? TSR_RESULT : (bits & TSR_RESULT)) << (8U * i));
		if (((bits & TSR_ABRQ) == 0U) || !is_pending(c, i)) {
			continue;
		}
		if (c->transmit[i].booked || (c->on_line == (int)i)) {
			c->transmit[i].aborting = TRUE;		/* over when the bus answers, or at the end of the frame */
			cancel(c, &c->transmit[i]);
		} else {
			request_over(c, i, 0U);
		}
	}
}

static void write_mailbox(Bxcan *c, uint32 offset, uint32 value)
{
	uint32 mailbox = (offset - CAN_TX) / 16U, word = ((offset - CAN_TX) % 16U) / 4U;
	Transmit *t = &c->transmit[mailbox];

	if (is_pending(c, mailbox)) {
		return;
	}
	t->registers.word[word] = (word == 1U) ? (value & TDTR_WRITABLE) : value;
	if ((word == 0U) && ((value & TIR_TXRQ) != 0U)) {
		c->tsr &= ~(TSR_RESULT << (8U * mailbox));
		t->order = c->requests++;
	}
}

/* ---- reception [40.7.3 to 40.7.5] ---- */

static sint32 read_filter(void *context, uint32 offset, uint32 *value)
{
	Bxcan *c = context;

	if (c->filters_base == c->base) {
		*value = c->filters[(offset - BXCAN_FMR) / 4U];
		return 0;
	}
	return c->target_ops->memory_read(c->target, c->filters_base + offset, value, 4U);
}

static void store(Bxcan *c, Fifo *fifo, const Mailbox *frame)
{
	if (fifo->count < FIFO_DEPTH) {
		fifo->frames[fifo->count++] = *frame;
		if (fifo->count == FIFO_DEPTH) {
			fifo->flags |= RFR_FULL;
		}
		return;
	}
	fifo->flags |= RFR_FOVR;
	if ((c->mcr & MCR_RFLM) == 0U) {
		fifo->frames[FIFO_DEPTH - 1U] = *frame;
	}
}

/* RFOM: the oldest frame goes. FULL and FOVR stay until the software clears them. */
static void release(Fifo *fifo)
{
	if (fifo->count != 0U) {
		fifo->count--;
		memmove(&fifo->frames[0], &fifo->frames[1], fifo->count * sizeof(fifo->frames[0]));
	}
}

static uint32 identifier_of(const AthrillDeviceBusCan *can)
{
	return (can->extended ? ((can->id << 3U) | ID_EXTENDED) : (can->id << 21U)) | (can->remote ? ID_REMOTE : 0U);
}

static void accept_frame(Bxcan *c, const AthrillDeviceBusFrame *frame)
{
	Stm32BxcanMatch match;
	Mailbox mailbox;
	sint32 found;
	uint32 i;

	memset(&mailbox, 0, sizeof(mailbox));
	mailbox.word[0] = identifier_of(&frame->as.can);
	found = stm32_bxcan_filter(read_filter, c, c->filters_base != c->base, mailbox.word[0], &match);
	if (found < 0) {
		if (!c->filters_failed) {
			c->filters_failed = TRUE;
			fprintf(stderr, "%s: cannot read the filters at 0x%llx, so it receives nothing\n", c->path,
				(unsigned long long)c->filters_base);
		}
		return;
	}
	if (found == 0) {
		return;
	}
	mailbox.word[1] = (match.index << 8U) | (frame->as.can.remote ? frame->as.can.length : frame->size);
	for (i = 0U; (i < frame->size) && (i < 8U); i++) {
		mailbox.word[2U + (i / 4U)] |= (uint32)frame->data[i] << (8U * (i % 4U));
	}
	store(c, &c->receive[match.fifo], &mailbox);
}

/* The chip does not know the format and would destroy the frame for all. */
static void drop_fd(Bxcan *c)
{
	if (!c->fd_dropped) {
		c->fd_dropped = TRUE;
		fprintf(stderr, "%s: drops CAN FD frames; a bxCAN on the line would disturb them\n", c->path);
	}
}

/* After anything that can change what the bus, the CPU or the runtime has to know */
static void settle(Bxcan *c)
{
	tell_bus_state(c);
	raise_interrupts(c);
	athrill_model_request_tick(c->resources, c->context);
}

static void bus_received(void *instance, uint64 now, const AthrillDeviceBusFrame *frame)
{
	Bxcan *c = instance;

	advance_to(c, now);
	if (c->mode == MODE_SLEEP) {
		c->msr_flags |= MSR_WKUI;
		if ((c->mcr & MCR_AWUM) != 0U) {
			c->mcr &= ~MCR_SLEEP;
			follow_mcr(c, now);
		}
	} else if ((c->mode == MODE_NORMAL) && ((c->btr & BTR_LBKM) == 0U)) {
		if (frame->as.can.fd) {
			drop_fd(c);
		} else if ((now + quantum_clocks(c)) >= (c->normal_at + frame_clocks(c, frame))) {
			/* It did not begin before normal mode: on a busy line the 11 bits come after the frame. */
			c->lec = 0U;
			accept_frame(c, frame);
		}
	}
	settle(c);
}

static void bus_send_event(void *instance, uint64 now, uint64 request, AthrillDeviceBusEventKind event)
{
	Bxcan *c = instance;
	Transmit *t = NULL;
	uint32 i;

	advance_to(c, now);
	for (i = 0U; i < MAILBOXES; i++) {
		if (c->transmit[i].booked && (c->transmit[i].request == request)) {
			t = &c->transmit[i];
			break;
		}
	}
	/* A frame that lost the arbitration stays on the bus and competes again, unless it is a single shot (DB-43). */
	if ((t == NULL) || (event == ATHRILL_DEVICE_BUS_STARTED) ||
	    ((event == ATHRILL_DEVICE_BUS_ARBITRATION_LOST) && !t->single_shot)) {
		return;
	}
	t->booked = FALSE;
	t->cancelling = FALSE;
	if (event == ATHRILL_DEVICE_BUS_ARBITRATION_LOST) {
		request_over(c, i, TSR_ALST);
	} else if (event != ATHRILL_DEVICE_BUS_CANCELLED) {
		frame_over(c, i, event == ATHRILL_DEVICE_BUS_SENT);
	} else if (t->aborting) {
		request_over(c, i, 0U);
	}
	if ((c->mcr & (MCR_SLEEP | MCR_INRQ)) != 0U) {
		follow_mcr(c, now);
	}
	send_pending(c, now);
	settle(c);
}

static const AthrillDeviceBusListenerOps bus_listener = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceBusListenerOps),
	bus_received, bus_send_event
};

/* ---- registers [40.9] ---- */

static uint32 fifo_value(const Fifo *fifo)
{
	return fifo->flags | fifo->count;
}

static void write_fifo(Fifo *fifo, uint32 value)
{
	fifo->flags &= ~(value & (RFR_FULL | RFR_FOVR));
	if ((value & RFR_RFOM) != 0U) {
		release(fifo);
	}
}

/* The software reset: MCR and FMP [40.9.2] */
static void master_reset(Bxcan *c)
{
	uint32 i;

	c->mcr = MCR_AFTER_RESET;
	for (i = 0U; i < FIFOS; i++) {
		c->receive[i].count = 0U;
	}
	/* It does not wait for a frame on the line. The requests stay pending. */
	for (i = 0U; i < MAILBOXES; i++) {
		cancel(c, &c->transmit[i]);
		c->transmit[i].booked = FALSE;
		c->transmit[i].cancelling = FALSE;
	}
	c->on_line = -1;
	set_mode(c, MODE_SLEEP);
}

static void write_filter(Bxcan *c, uint32 offset, uint32 value)
{
	uint32 *reg = &c->filters[(offset - BXCAN_FMR) / 4U];
	std_bool finit = (c->filters[0] & FMR_FINIT) != 0U;

	switch (offset) {
	case BXCAN_FMR:
		*reg = (*reg & ~FMR_WRITABLE) | (value & FMR_WRITABLE);
		break;
	case BXCAN_FM1R:
	case BXCAN_FS1R:
	case BXCAN_FFA1R:
		if (finit) {
			*reg = value & BANKS_MASK;
		}
		break;
	case BXCAN_FA1R:
		*reg = value & BANKS_MASK;
		break;
	default:
		if (offset >= BXCAN_FR) {
			uint32 bank = (offset - BXCAN_FR) / 8U;
			uint32 active = c->filters[(BXCAN_FA1R - BXCAN_FMR) / 4U];

			if (finit || (((active >> bank) & 1U) == 0U)) {
				*reg = value;
			}
		}
		break;
	}
}

static uint32 read_register(const Bxcan *c, uint32 offset)
{
	switch (offset) {
	case CAN_MCR:
		return c->mcr;
	case CAN_MSR:
		return MSR_LINE_FREE | c->msr_flags | ((c->mode == MODE_SLEEP) ? MSR_SLAK : 0U) |
			((c->mode == MODE_INITIALIZATION) ? MSR_INAK : 0U);
	case CAN_TSR:
		return tsr_value(c);
	case CAN_RF0R:
		return fifo_value(&c->receive[0]);
	case CAN_RF1R:
		return fifo_value(&c->receive[1]);
	case CAN_IER:
		return c->ier;
	case CAN_ESR:
		return error_flags(c) | c->lec | (c->errors << ESR_TEC_SHIFT);
	case CAN_BTR:
		return c->btr;
	default:
		break;
	}
	if ((offset >= CAN_TX) && (offset < CAN_RX)) {
		return c->transmit[(offset - CAN_TX) / 16U].registers.word[((offset - CAN_TX) % 16U) / 4U];
	}
	if ((offset >= CAN_RX) && (offset < CAN_RX_END)) {
		return c->receive[(offset - CAN_RX) / 16U].frames[0].word[((offset - CAN_RX) % 16U) / 4U];
	}
	if ((offset >= BXCAN_FMR) && (offset < BXCAN_FILTERS_END) && (c->filters_base == c->base)) {
		return c->filters[(offset - BXCAN_FMR) / 4U];
	}
	return 0U;
}

static void write_register(Bxcan *c, uint32 offset, uint32 value, uint64 now)
{
	switch (offset) {
	case CAN_MCR:
		if ((value & MCR_RESET) != 0U) {
			master_reset(c);
		} else {
			c->mcr = value & MCR_WRITABLE;
			follow_mcr(c, now);
		}
		break;
	case CAN_MSR:
		c->msr_flags &= ~value;
		break;
	case CAN_TSR:
		write_tsr(c, value);
		break;
	case CAN_RF0R:
		write_fifo(&c->receive[0], value);
		break;
	case CAN_RF1R:
		write_fifo(&c->receive[1], value);
		break;
	case CAN_IER:
		c->ier = value & IER_WRITABLE;
		break;
	case CAN_ESR:
		c->lec = value & ESR_LEC;
		break;
	case CAN_BTR:
		if (c->mode == MODE_INITIALIZATION) {
			c->btr = value & BTR_WRITABLE;
		}
		break;
	default:
		if ((offset >= CAN_TX) && (offset < CAN_RX)) {
			write_mailbox(c, offset, value);
		} else if ((offset >= BXCAN_FMR) && (offset < BXCAN_FILTERS_END) && (c->filters_base == c->base)) {
			write_filter(c, offset, value);
		}
		break;
	}
}

/* Words only [40.9] */
static std_bool is_word(const Bxcan *c, uint64 address, uint32 size)
{
	return (size == 4U) && ((address & 3U) == 0U) && (address >= c->base) && (address < (c->base + CAN_BLOCK));
}

static sint32 bxcan_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	Bxcan *c = instance;

	if ((result == NULL) || !is_word(c, address, size)) {
		return -1;
	}
	advance_to(c, c->target_ops->time_now(c->target));
	*result = read_register(c, (uint32)(address - c->base));
	return 0;
}

static sint32 bxcan_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Bxcan *c = instance;
	uint64 now;

	if (!is_word(c, address, size)) {
		return -1;
	}
	now = c->target_ops->time_now(c->target);
	advance_to(c, now);
	write_register(c, (uint32)(address - c->base), (uint32)value, now);
	send_pending(c, now);
	settle(c);
	return 0;
}

static const AthrillDeviceMmioOps bxcan_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceMmioOps), bxcan_read, bxcan_write
};

/* ---- the model ---- */

static sint32 bxcan_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	Bxcan *c;
	uint64 size;
	uint32 master;

	if ((ops == NULL) || (ops->time_now == NULL) || (ops->time_frequency_hz == NULL) || (ops->irq_set == NULL) ||
	    (ops->irq_is_active == NULL) || (ops->memory_read == NULL) ||
	    (node->ops->struct_size < sizeof(AthrillDeviceNodeOps)) || (node->ops->get_reg == NULL)) {
		return -1;
	}
	c = calloc(1U, sizeof(*c));
	if (c == NULL) {
		return -1;
	}
	c->target_ops = ops;
	c->target = args->target;
	c->rate.hz = ops->time_frequency_hz(args->target);
	c->path = node->path;
	if ((node->ops->get_reg(node->context, 0U, &c->base, &size) != 0) || (size != CAN_BLOCK)) {
		fprintf(stderr, "%s: a bxCAN needs a reg of 0x%x bytes\n", node->path, CAN_BLOCK);
		free(c);
		return -1;
	}
	c->filters_base = c->base;
	if (node->ops->get_u32(node->context, "master-can-reg", 0U, &master) == 0) {
		c->filters_base = master;	/* CAN2 */
	}
	*instance = c;
	return 0;
}

static void bxcan_destroy(void *instance)
{
	free(instance);
}

static sint32 bxcan_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	static const char *const names[IRQS] = { "TX", "RX0", "RX1", "SCE" };
	Bxcan *c = instance;
	sint32 connected;
	uint32 i;

	c->resources = args->resources;
	c->context = args->context;
	for (i = 0U; i < IRQS; i++) {
		if (args->resources->get_interrupt(args->context, names[i], i, &c->irqs[i]) != 0) {
			return -1;
		}
	}
	if ((args->resources->struct_size < offsetof(AthrillDeviceResourceOps, pci_function_provide)) ||
	    (args->resources->bus_connect == NULL) ||
	    (args->resources->bus_cancel == NULL)) {
		fprintf(stderr, "%s: needs device resources with bus cancellation\n", c->path);
		return -1;
	}
	connected = args->resources->bus_connect(args->context, ATHRILL_DEVICE_BUS_CAN, &bus_listener, c);
	c->on_bus = connected > 0;
	return (connected < 0) ? -1 : 0;
}

static sint32 bxcan_reset(void *instance)
{
	Bxcan *c = instance;

	c->ier = 0U;
	c->msr_flags = 0U;
	c->tsr = 0U;
	c->lec = 0U;
	c->btr = BTR_AFTER_RESET;
	c->asserted = 0U;
	c->bus_state = 0U;	/* the port was reset too; the next tick tells it */
	c->errors = 0U;
	memset(c->transmit, 0, sizeof(c->transmit));	/* the port has forgotten them too */
	memset(c->receive, 0, sizeof(c->receive));
	memset(c->filters, 0, sizeof(c->filters));
	c->filters[0] = FMR_AFTER_RESET;
	master_reset(c);
	return 0;
}

static sint32 bxcan_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Bxcan *c = instance;

	advance_to(c, now);
	tell_bus_state(c);
	raise_interrupts(c);
	if (c->leaving) {
		result->next_event_interval = c->normal_at - now;
	} else if (c->on_line >= 0) {
		result->next_event_interval = c->line_free_at - now;
	}
	if (c->asserted == 0U) {
		result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	}
	return 0;
}

const AthrillDeviceModelOps athrill_device_stm32_bxcan_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceModelOps), "stm32-bxcan", "1", NULL,
	bxcan_create, bxcan_destroy, &bxcan_mmio, NULL, NULL, NULL, bxcan_connect, bxcan_reset, bxcan_tick
};
