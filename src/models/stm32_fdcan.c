/*
 * The FDCAN of the STM32H7 (RM0433 Rev 9, chapter 56; section numbers are in brackets), an M_CAN of Bosch.
 * docs/design/stm32-fdcan.md tells what it does and what it leaves out.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_can_frame.h"
#include "athrill_clock_rate.h"
#include "models.h"
#include "stm32_fdcan_filter.h"
#include "tick_request.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FDCAN_CREL	0x000U
#define FDCAN_ENDN	0x004U
#define FDCAN_DBTP	0x00CU
#define FDCAN_TEST	0x010U
#define FDCAN_RWD	0x014U
#define FDCAN_CCCR	0x018U
#define FDCAN_NBTP	0x01CU
#define FDCAN_TSCC	0x020U
#define FDCAN_TSCV	0x024U
#define FDCAN_TOCC	0x028U
#define FDCAN_TOCV	0x02CU
#define FDCAN_ECR	0x040U
#define FDCAN_PSR	0x044U
#define FDCAN_TDCR	0x048U
#define FDCAN_IR	0x050U
#define FDCAN_IE	0x054U
#define FDCAN_ILS	0x058U
#define FDCAN_ILE	0x05CU
#define FDCAN_GFC	0x080U
#define FDCAN_SIDFC	0x084U
#define FDCAN_XIDFC	0x088U
#define FDCAN_XIDAM	0x090U
#define FDCAN_HPMS	0x094U
#define FDCAN_NDAT1	0x098U
#define FDCAN_NDAT2	0x09CU
#define FDCAN_RXF0C	0x0A0U
#define FDCAN_RXF0S	0x0A4U
#define FDCAN_RXF0A	0x0A8U
#define FDCAN_RXBC	0x0ACU
#define FDCAN_RXF1C	0x0B0U
#define FDCAN_RXF1S	0x0B4U
#define FDCAN_RXF1A	0x0B8U
#define FDCAN_RXESC	0x0BCU
#define FDCAN_TXBC	0x0C0U
#define FDCAN_TXFQS	0x0C4U
#define FDCAN_TXESC	0x0C8U
#define FDCAN_TXBRP	0x0CCU
#define FDCAN_TXBAR	0x0D0U
#define FDCAN_TXBCR	0x0D4U
#define FDCAN_TXBTO	0x0D8U
#define FDCAN_TXBCF	0x0DCU
#define FDCAN_TXBTIE	0x0E0U
#define FDCAN_TXBCIE	0x0E4U
#define FDCAN_TXEFC	0x0F0U
#define FDCAN_TXEFS	0x0F4U
#define FDCAN_TXEFA	0x0F8U
#define FDCAN_TT	0x100U		/* time-triggered operation: only stored */
#define FDCAN_BLOCK	0x400U

#define CCCR_INIT	(1U << 0)
#define CCCR_CCE	(1U << 1)
#define CCCR_ASM	(1U << 2)
#define CCCR_CSA	(1U << 3)
#define CCCR_CSR	(1U << 4)
#define CCCR_MON	(1U << 5)
#define CCCR_DAR	(1U << 6)
#define CCCR_TEST	(1U << 7)
#define CCCR_FDOE	(1U << 8)
#define CCCR_BRSE	(1U << 9)
#define CCCR_TXP	(1U << 14)
#define CCCR_CLEARABLE	(CCCR_ASM | CCCR_MON | CCCR_TEST)	/* at any time; set only as the protected ones */
#define CCCR_PROTECTED	0x0000F340U

#define TEST_LBCK	(1U << 4)
#define TEST_RX		(1U << 7)	/* the line is recessive */
#define TEST_WRITABLE	0x00000070U

#define IR_RF0N		0U		/* bit numbers: new, watermark, full and lost of FIFO 0, then of FIFO 1 */
#define IR_HPM		(1U << 8)
#define IR_TC		(1U << 9)
#define IR_TCF		(1U << 10)
#define IR_TFE		(1U << 11)
#define IR_TEFN		12U		/* the same four of the event FIFO */
#define IR_TSW		(1U << 16)
#define IR_MRAF		(1U << 17)
#define IR_DRX		(1U << 19)
#define IR_ELO		(1U << 22)
#define IR_EP		(1U << 23)
#define IR_EW		(1U << 24)
#define IR_PEA		(1U << 27)
#define IR_WRITABLE	0x3FCFFFFFU
enum { RING_NEW, RING_WATERMARK, RING_FULL, RING_LOST };

#define PSR_EP		(1U << 5)
#define PSR_EW		(1U << 6)
#define PSR_IDLE	(1U << 3)
#define PSR_DLEC_SHIFT	8U
#define PSR_RBRS	(1U << 12)
#define PSR_REDL	(1U << 13)
#define LEC_ACKNOWLEDGE	3U
#define LEC_NO_CHANGE	7U
#define ERROR_WARNING	96U
#define ERROR_PASSIVE	128U

/* The first two words of an element [56.4.19 to 56.4.21] */
#define ELEMENT_EXTENDED	(1U << 30)
#define ELEMENT_REMOTE		(1U << 29)
#define ELEMENT_PASSIVE		(1U << 31)
#define ELEMENT_NON_MATCHING	(1U << 31)
#define ELEMENT_EVENT		(1U << 23)
#define ELEMENT_FD		(1U << 21)
#define ELEMENT_BRS		(1U << 20)
#define ELEMENT_DLC_SHIFT	16U
#define EVENT_SENT		(1U << 22)
#define EVENT_DESPITE_CANCEL	(2U << 22)
#define PADDING			0xCCU		/* for data that an element has no room for [Bosch, 2.3.37] */

#define BUFFERS		32U
#define DATA_BYTES	64U
#define SYNC_BITS	11U		/* recessive bits before the controller takes part [56.4.1] */
#define PAUSE_BITS	2U		/* TXP [56.4.3] */

enum { IRQ_LINES = 2 };

typedef enum { STATE_INITIALIZATION, STATE_SYNCHRONIZING, STATE_NORMAL } State;

/* A FIFO in the message RAM. The size is in its configuration register. */
typedef struct {
	uint32 get;
	uint32 put;
	uint32 count;
} Ring;

/* A transmit buffer: the frame as it was at the request */
typedef struct {
	uint32 head[2];
	uint8_t data[DATA_BYTES];
	std_bool booked;		/* the bus has it as this request */
	std_bool cancelling;		/* the bus will answer */
	std_bool single_shot;		/* DAR, when the frame was booked */
	uint64 request;
} Transmit;

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillClockRate rate;		/* of the machine */
	uint64 kernel_hz;
	const char *path;
	uint64 base;
	uint64 ram;
	AthrillDeviceIrqLine irqs[IRQ_LINES];
	uint32 asserted;		/* a bit for each interrupt line */
	std_bool on_bus;
	uint32 bus_state;		/* as last told */
	std_bool ram_failed;		/* told once */
	std_bool fd_dropped;		/* told once */

	uint32 regs[FDCAN_BLOCK / 4U];	/* those that keep what is written, and IR, HPMS, TXBRP, TXBCR, TXBTO, TXBCF */
	State state;
	uint64 normal_at;
	uint32 errors;			/* TEC. Nothing makes a receive error, so REC is 0 */
	uint32 logged;			/* CEL */
	uint32 lec;
	uint32 dlec;
	uint32 received_fd;		/* REDL and RBRS */
	uint64 timestamp_from;
	uint64 timestamp_wraps;		/* that TSW has told */
	Ring receive[2];
	Ring events;
	Transmit transmit[BUFFERS];
	uint32 fifo_get;		/* in the transmit FIFO, from its first buffer */
	uint32 fifo_put;		/* the same, or in the queue */
	int on_line;			/* without the bus: the buffer that is being sent until line_free_at, or -1 */
	uint64 line_free_at;
	uint64 pause_until;		/* TXP */
} Fdcan;

static uint32 *reg(Fdcan *c, uint32 offset)
{
	return &c->regs[offset / 4U];
}

static uint32 value_of(const Fdcan *c, uint32 offset)
{
	return c->regs[offset / 4U];
}

static uint32 at_most(uint32 value, uint32 limit)
{
	return (value > limit) ? limit : value;
}

static std_bool in_loopback(const Fdcan *c)
{
	return (value_of(c, FDCAN_TEST) & TEST_LBCK) != 0U;
}

/* ---- the message RAM [56.4.3] ---- */

static void ram_failure(Fdcan *c)
{
	*reg(c, FDCAN_IR) |= IR_MRAF;
	if (!c->ram_failed) {
		c->ram_failed = TRUE;
		fprintf(stderr, "%s: cannot use the message RAM at 0x%llx\n", c->path, (unsigned long long)c->ram);
	}
}

static sint32 ram_read(void *context, uint32 offset, uint32 *value)
{
	Fdcan *c = context;

	return c->target_ops->memory_read(c->target, c->ram + offset, value, 4U);
}

static sint32 ram_write(Fdcan *c, uint32 offset, uint32 value)
{
	return c->target_ops->memory_write(c->target, c->ram + offset, &value, 4U);
}

/* of an element, from a field of RXESC or TXESC */
static uint32 data_room(uint32 code)
{
	static const uint8_t bytes[8] = { 8, 12, 16, 20, 24, 32, 48, 64 };

	return bytes[code & 7U];
}

static uint32 element_at(uint32 start, uint32 index, uint32 room)
{
	return (start & 0xFFFCU) + (index * (8U + room));
}

/* ---- interrupts [56.5.15 to 56.5.18] ---- */

static uint32 irq_levels(const Fdcan *c)
{
	const uint32 flags = value_of(c, FDCAN_IR) & value_of(c, FDCAN_IE);
	const uint32 on_line_1 = value_of(c, FDCAN_ILS);

	return (((flags & ~on_line_1) != 0U) ? 1U : 0U) | (((flags & on_line_1) != 0U) ? 2U : 0U);
}

/* The lines are levels: one that stays up is made pending again when its handler has ended, as the NVIC does. */
static void raise_interrupts(Fdcan *c)
{
	const uint32 levels = irq_levels(c) & value_of(c, FDCAN_ILE);
	uint32 i;

	for (i = 0U; i < IRQ_LINES; i++) {
		const uint32 bit = 1U << i;

		if (((levels & bit) != 0U) &&
		    (((c->asserted & bit) == 0U) || !c->target_ops->irq_is_active(c->target, c->irqs[i]))) {
			(void)c->target_ops->irq_set(c->target, c->irqs[i], TRUE);
		}
	}
	c->asserted = levels;
}

/* ---- time ---- */

static uint32 bit_quanta(const Fdcan *c)
{
	const uint32 nbtp = value_of(c, FDCAN_NBTP);

	return 3U + ((nbtp >> 8U) & 0xFFU) + (nbtp & 0x7FU);
}

/* of the kernel clock */
static uint32 quantum_counts(const Fdcan *c)
{
	return ((value_of(c, FDCAN_NBTP) >> 16U) & 0x1FFU) + 1U;
}

static uint64 clocks_of_bits(const Fdcan *c, uint32 bits)
{
	return athrill_clocks_of_counts_up(c->rate, (uint64)bits * bit_quanta(c) * quantum_counts(c), c->kernel_hz);
}

/* How long a frame takes at the bit rates of this controller */
static uint64 frame_clocks(const Fdcan *c, const AthrillDeviceBusFrame *frame)
{
	const uint32 dbtp = value_of(c, FDCAN_DBTP);
	const uint32 nominal = athrill_can_bits_per_second(c->kernel_hz, quantum_counts(c), bit_quanta(c));
	const uint32 data = athrill_can_bits_per_second(c->kernel_hz, ((dbtp >> 16U) & 0x1FU) + 1U,
		3U + ((dbtp >> 8U) & 0x1FU) + ((dbtp >> 4U) & 0xFU));
	AthrillSimTime length;

	length.ns = athrill_can_frame_ns(frame, nominal, data);
	return athrill_clock_at_time_up(c->rate, length);
}

/* The timestamp counter counts nominal bits, by TCP + 1 [56.5.8]. 0: it stands still */
static uint64 counts_of_timestamp(const Fdcan *c)
{
	const uint32 tscc = value_of(c, FDCAN_TSCC);

	return ((tscc & 3U) == 1U) ? ((uint64)bit_quanta(c) * quantum_counts(c) * (((tscc >> 16U) & 0xFU) + 1U)) : 0U;
}

/* from its last reset, without the wrap around */
static uint64 timestamp_at(const Fdcan *c, uint64 clock)
{
	const uint64 counts = counts_of_timestamp(c);

	if ((counts == 0U) || (clock < c->timestamp_from)) {
		return 0U;
	}
	return athrill_clock_to_units(c->rate, clock - c->timestamp_from, c->kernel_hz) / counts;
}

static void reset_timestamp(Fdcan *c, uint64 now)
{
	c->timestamp_from = now;
	c->timestamp_wraps = 0U;
}

static void follow_timestamp(Fdcan *c, uint64 now)
{
	const uint64 wraps = timestamp_at(c, now) >> 16U;

	if (wraps != c->timestamp_wraps) {
		c->timestamp_wraps = wraps;
		*reg(c, FDCAN_IR) |= IR_TSW;
	}
}

/* Its next wrap around, when that raises an interrupt */
static uint64 next_wrap(const Fdcan *c)
{
	const uint64 counts = counts_of_timestamp(c);

	if ((counts == 0U) || ((value_of(c, FDCAN_IE) & ~value_of(c, FDCAN_IR) & IR_TSW) == 0U)) {
		return ATHRILL_DEVICE_NO_EVENT;
	}
	return c->timestamp_from +
		athrill_clock_at_units_up(c->rate, ((c->timestamp_wraps + 1U) << 16U) * counts, c->kernel_hz);
}

/* ---- the FIFOs that the controller writes ---- */

/* Returns the element to write, or -1 when the new one is lost. flags: of RING_NEW in IR */
static int ring_push(Fdcan *c, Ring *ring, uint32 size, uint32 watermark, std_bool overwrite, uint32 flags)
{
	const uint32 index = ring->put;
	uint32 raised = 1U << RING_NEW;

	if ((size == 0U) || ((ring->count == size) && !overwrite)) {
		*reg(c, FDCAN_IR) |= 1U << (flags + RING_LOST);
		return -1;
	}
	ring->put = (ring->put + 1U) % size;
	if (ring->count == size) {
		ring->get = ring->put;
	} else {
		ring->count++;
		raised |= (ring->count == watermark) ? (1U << RING_WATERMARK) : 0U;
		raised |= (ring->count == size) ? (1U << RING_FULL) : 0U;
	}
	*reg(c, FDCAN_IR) |= raised << flags;
	return (int)index;
}

/* The software has read all up to this index [56.4.4]. */
static void ring_acknowledge(Ring *ring, uint32 size, uint32 index)
{
	if (size != 0U) {
		ring->get = (index + 1U) % size;
		ring->count = (ring->put + size - ring->get) % size;
	}
}

static uint32 ring_status(const Fdcan *c, const Ring *ring, uint32 size, uint32 flags)
{
	const uint32 lost = (value_of(c, FDCAN_IR) >> (flags + RING_LOST)) & 1U;

	return ring->count | (ring->get << 8U) | (ring->put << 16U) |
		(((size != 0U) && (ring->count == size)) ? (1U << 24U) : 0U) | (lost << 25U);
}

static uint32 receive_size(const Fdcan *c, uint32 fifo)
{
	return at_most((value_of(c, (fifo == 0U) ? FDCAN_RXF0C : FDCAN_RXF1C) >> 16U) & 0x7FU, 64U);
}

static uint32 events_size(const Fdcan *c)
{
	return at_most((value_of(c, FDCAN_TXEFC) >> 16U) & 0x3FU, 32U);
}

/* ---- transmit buffers [56.4.3] ---- */

static uint32 dedicated_buffers(const Fdcan *c)
{
	return at_most((value_of(c, FDCAN_TXBC) >> 16U) & 0x3FU, BUFFERS);
}

/* of the FIFO or the queue */
static uint32 shared_buffers(const Fdcan *c)
{
	return at_most((value_of(c, FDCAN_TXBC) >> 24U) & 0x3FU, BUFFERS - dedicated_buffers(c));
}

static uint32 configured_mask(const Fdcan *c)
{
	const uint32 buffers = dedicated_buffers(c) + shared_buffers(c);

	return (buffers == BUFFERS) ? 0xFFFFFFFFU : ((1U << buffers) - 1U);
}

static std_bool is_queue(const Fdcan *c)
{
	return ((value_of(c, FDCAN_TXBC) >> 30U) & 1U) != 0U;
}

static std_bool is_pending(const Fdcan *c, uint32 buffer)
{
	return ((value_of(c, FDCAN_TXBRP) >> buffer) & 1U) != 0U;
}

static std_bool is_sending(const Fdcan *c)
{
	uint32 i;

	for (i = 0U; i < BUFFERS; i++) {
		if (c->transmit[i].booked) {
			return TRUE;
		}
	}
	return c->on_line >= 0;
}

static std_bool is_shared_pending(const Fdcan *c, uint32 index)
{
	return is_pending(c, dedicated_buffers(c) + index);
}

/* The get index goes to the oldest request that is left, or to the put index. */
static void follow_fifo(Fdcan *c)
{
	const uint32 size = shared_buffers(c);
	uint32 passed;

	for (passed = 0U; (passed < size) && !is_shared_pending(c, c->fifo_get); passed++) {
		if ((c->fifo_get == c->fifo_put) && (passed != 0U)) {
			break;
		}
		c->fifo_get = (c->fifo_get + 1U) % size;
	}
	if (passed == size) {
		c->fifo_get = c->fifo_put;
	}
}

/* A queue's put index is a free buffer, if there is one. */
static uint32 queue_put(const Fdcan *c)
{
	const uint32 size = shared_buffers(c);
	uint32 i;

	for (i = 0U; i < size; i++) {
		const uint32 index = (c->fifo_put + i) % size;

		if (!is_shared_pending(c, index)) {
			return index;
		}
	}
	return c->fifo_put;
}

static uint32 fifo_status(const Fdcan *c)
{
	const uint32 size = shared_buffers(c), first = dedicated_buffers(c);
	uint32 free_level;

	if (size == 0U) {
		return 0U;
	}
	if (is_queue(c)) {
		const uint32 put = queue_put(c);

		return ((first + put) << 16U) | (is_shared_pending(c, put) ? (1U << 21U) : 0U);
	}
	if (c->fifo_get == c->fifo_put) {
		free_level = is_shared_pending(c, c->fifo_get) ? 0U : size;
	} else {
		free_level = (c->fifo_get + size - c->fifo_put) % size;
	}
	return free_level | ((first + c->fifo_get) << 8U) | ((first + c->fifo_put) << 16U) |
		((free_level == 0U) ? (1U << 21U) : 0U);
}

static std_bool sends_fd(const Fdcan *c, const Transmit *t)
{
	return ((value_of(c, FDCAN_CCCR) & CCCR_FDOE) != 0U) && ((t->head[1] & ELEMENT_FD) != 0U) &&
		((t->head[0] & ELEMENT_REMOTE) == 0U);
}

static AthrillDeviceBusFrame frame_of(const Fdcan *c, const Transmit *t)
{
	const uint32 id = t->head[0] & 0x1FFFFFFFU;
	AthrillDeviceBusFrame frame;
	uint32 length;

	memset(&frame, 0, sizeof(frame));
	frame.as.can.extended = ((t->head[0] & ELEMENT_EXTENDED) != 0U) ? 1U : 0U;
	frame.as.can.id = frame.as.can.extended ? id : (id >> 18U);
	frame.as.can.remote = ((t->head[0] & ELEMENT_REMOTE) != 0U) ? 1U : 0U;
	frame.as.can.fd = sends_fd(c, t) ? 1U : 0U;
	frame.as.can.bit_rate_switch = (frame.as.can.fd && ((t->head[1] & ELEMENT_BRS) != 0U) &&
		((value_of(c, FDCAN_CCCR) & CCCR_BRSE) != 0U)) ? 1U : 0U;
	length = athrill_can_length((uint8_t)((t->head[1] >> ELEMENT_DLC_SHIFT) & 0xFU), frame.as.can.fd);
	frame.as.can.length = frame.as.can.remote ? length : 0U;
	frame.as.can.single_shot = t->single_shot ? 1U : 0U;
	frame.data = t->data;
	frame.size = frame.as.can.remote ? 0U : length;
	return frame;
}

/* Reads the element. It must not change while the request is pending, so once is enough. */
static sint32 load(Fdcan *c, uint32 buffer)
{
	const uint32 room = data_room(value_of(c, FDCAN_TXESC));
	const uint32 at = element_at(value_of(c, FDCAN_TXBC), buffer, room);
	Transmit *t = &c->transmit[buffer];
	uint32 length, word, i;

	memset(t, 0, sizeof(*t));
	if ((ram_read(c, at, &t->head[0]) != 0) || (ram_read(c, at + 4U, &t->head[1]) != 0)) {
		return -1;
	}
	length = frame_of(c, t).size;
	for (i = 0U; i < length; i++) {
		if (i >= room) {
			t->data[i] = PADDING;
			continue;
		}
		if (((i % 4U) == 0U) && (ram_read(c, at + 8U + i, &word) != 0)) {
			return -1;
		}
		t->data[i] = (uint8_t)(word >> (8U * (i % 4U)));
	}
	return 0;
}

static void cancel_booking(Fdcan *c, Transmit *t)
{
	if (t->booked && !t->cancelling) {
		t->cancelling = TRUE;
		c->resources->bus_cancel(c->context, t->request);
	}
}

/* May this buffer be the next one on the line? Of a FIFO only the oldest can. */
static std_bool competes(const Fdcan *c, uint32 buffer)
{
	const uint32 first = dedicated_buffers(c);

	return is_pending(c, buffer) && ((buffer < first) || is_queue(c) || (buffer == (first + c->fifo_get)));
}

static uint32 priority_of(const Fdcan *c, uint32 buffer)
{
	const AthrillDeviceBusFrame frame = frame_of(c, &c->transmit[buffer]);

	return athrill_can_priority(&frame.as.can);
}

/*
 * The bus compares identifiers itself, so it gets all that compete. But of requests with equal ones it takes the older,
 * where the chip takes the lower buffer: that one has to be alone. With a pause after each frame every one is alone.
 */
static std_bool may_book(Fdcan *c, uint32 buffer, std_bool to_bus)
{
	const std_bool one_by_one = !to_bus || ((value_of(c, FDCAN_CCCR) & CCCR_TXP) != 0U);
	const uint32 mine = priority_of(c, buffer);
	std_bool may = TRUE;
	uint32 i;

	for (i = 0U; i < BUFFERS; i++) {
		uint32 other;

		if ((i == buffer) || !competes(c, i)) {
			continue;
		}
		other = priority_of(c, i);
		if ((other < mine) || ((other == mine) && (i < buffer))) {
			may = may && !(one_by_one || (other == mine));
		} else if (c->transmit[i].booked && (one_by_one || (other == mine))) {
			cancel_booking(c, &c->transmit[i]);
			may = FALSE;
		}
	}
	return may;
}

/*
 * A controller that is alone tries again and again. Once it is error passive an attempt changes nothing, unless the
 * software has read or cleared what it shows: those are left out, so that the time without events can be skipped.
 */
static std_bool attempt_shows(const Fdcan *c)
{
	return ((value_of(c, FDCAN_CCCR) & CCCR_DAR) != 0U) || in_loopback(c) || (c->errors < ERROR_PASSIVE) ||
		(c->lec != LEC_ACKNOWLEDGE) || ((value_of(c, FDCAN_IR) & IR_PEA) == 0U);
}

static std_bool can_send(const Fdcan *c)
{
	const uint32 cccr = value_of(c, FDCAN_CCCR);

	return (c->state == STATE_NORMAL) && ((cccr & CCCR_ASM) == 0U) && (((cccr & CCCR_MON) == 0U) || in_loopback(c));
}

/* Books what may be sent, not before a clock. */
static void send_pending(Fdcan *c, uint64 now, uint64 from)
{
	const std_bool to_bus = c->on_bus && ((value_of(c, FDCAN_CCCR) & CCCR_MON) == 0U);
	uint32 i;

	from = (from > c->pause_until) ? from : c->pause_until;
	if ((value_of(c, FDCAN_TXBRP) == 0U) || !can_send(c) ||
	    (!to_bus && ((c->on_line >= 0) || !attempt_shows(c)))) {
		return;
	}
	for (i = 0U; i < BUFFERS; i++) {
		Transmit *t = &c->transmit[i];
		AthrillDeviceBusFrame frame;
		uint64 clocks;

		if (!competes(c, i) || t->booked || !may_book(c, i, to_bus)) {
			continue;
		}
		t->single_shot = (value_of(c, FDCAN_CCCR) & CCCR_DAR) != 0U;
		frame = frame_of(c, t);
		clocks = frame_clocks(c, &frame);
		if (!to_bus) {
			c->on_line = (int)i;
			c->line_free_at = from + clocks;
			break;
		}
		t->request = c->resources->bus_submit(c->context, (from > now) ? from : now, clocks, &frame);
		t->booked = TRUE;
	}
}

static uint32 error_flags(const Fdcan *c)
{
	return ((c->errors >= ERROR_WARNING) ? PSR_EW : 0U) | ((c->errors >= ERROR_PASSIVE) ? PSR_EP : 0U);
}

/* EW and EP are set by a change in either direction [56.5.15]. */
static void set_errors(Fdcan *c, uint32 errors)
{
	const uint32 before = error_flags(c);
	uint32 changed;

	c->errors = errors;
	changed = before ^ error_flags(c);
	*reg(c, FDCAN_IR) |= (((changed & PSR_EW) != 0U) ? IR_EW : 0U) | (((changed & PSR_EP) != 0U) ? IR_EP : 0U);
}

/* Nobody acknowledged. An error passive transmitter does not count that (ISO 11898-1). */
static void acknowledge_error(Fdcan *c)
{
	c->lec = LEC_ACKNOWLEDGE;
	*reg(c, FDCAN_IR) |= IR_PEA;
	if (c->errors < ERROR_PASSIVE) {
		set_errors(c, c->errors + 8U);
		if (c->logged == 0xFFU) {
			*reg(c, FDCAN_IR) |= IR_ELO;
		} else {
			c->logged++;
		}
	}
}

/* A frame has gone over the line without an error. With a rate switch that is told in DLEC [56.5.13]. */
static void line_was_good(Fdcan *c, const AthrillDeviceBusFrame *frame)
{
	if (frame->as.can.bit_rate_switch) {
		c->dlec = 0U;
	} else {
		c->lec = 0U;
	}
}

static void store_event(Fdcan *c, const Transmit *t, const AthrillDeviceBusFrame *frame, std_bool cancelled, uint64 begin)
{
	const uint32 txefc = value_of(c, FDCAN_TXEFC);
	const int index = ring_push(c, &c->events, events_size(c), (txefc >> 24U) & 0x3FU, FALSE, IR_TEFN);
	uint32 head[2];

	if (index < 0) {
		return;
	}
	head[0] = (t->head[0] & ~ELEMENT_PASSIVE) | ((c->errors >= ERROR_PASSIVE) ? ELEMENT_PASSIVE : 0U);
	head[1] = (t->head[1] & 0xFF0F0000U) | ((cancelled || t->single_shot) ? EVENT_DESPITE_CANCEL : EVENT_SENT) |
		(frame->as.can.fd ? ELEMENT_FD : 0U) | (frame->as.can.bit_rate_switch ? ELEMENT_BRS : 0U) |
		(uint32)(timestamp_at(c, begin) & 0xFFFFU);
	if ((ram_write(c, element_at(txefc, (uint32)index, 0U), head[0]) != 0) ||
	    (ram_write(c, element_at(txefc, (uint32)index, 0U) + 4U, head[1]) != 0)) {
		ram_failure(c);
	}
}

/* The request is over: sent, cancelled, or a single shot without success. */
static void request_over(Fdcan *c, uint32 buffer, std_bool sent)
{
	const uint32 bit = 1U << buffer;
	const std_bool cancelled = !sent || ((value_of(c, FDCAN_TXBCR) & bit) != 0U);
	const std_bool was_pending = is_pending(c, buffer);

	*reg(c, FDCAN_TXBRP) &= ~bit;
	*reg(c, FDCAN_TXBCR) &= ~bit;
	if (sent) {
		*reg(c, FDCAN_TXBTO) |= bit;
		*reg(c, FDCAN_IR) |= ((value_of(c, FDCAN_TXBTIE) & bit) != 0U) ? IR_TC : 0U;
	}
	if (cancelled) {
		*reg(c, FDCAN_TXBCF) |= bit;
		*reg(c, FDCAN_IR) |= ((value_of(c, FDCAN_TXBCIE) & bit) != 0U) ? IR_TCF : 0U;
	}
	if (was_pending && !is_queue(c) && (buffer == (dedicated_buffers(c) + c->fifo_get))) {
		follow_fifo(c);
		*reg(c, FDCAN_IR) |= is_shared_pending(c, c->fifo_get) ? 0U : IR_TFE;
	}
}

static void accept_frame(Fdcan *c, const AthrillDeviceBusFrame *frame, uint64 begin);

/* The frame of a buffer has ended on the line. */
static void frame_over(Fdcan *c, uint32 buffer, std_bool acknowledged, uint64 now)
{
	const Transmit *t = &c->transmit[buffer];
	const AthrillDeviceBusFrame frame = frame_of(c, t);
	const uint64 length = frame_clocks(c, &frame);
	const uint64 begin = (now > length) ? (now - length) : 0U;

	if (!acknowledged && !in_loopback(c)) {
		acknowledge_error(c);
		if (t->single_shot || ((value_of(c, FDCAN_TXBCR) & (1U << buffer)) != 0U)) {
			request_over(c, buffer, FALSE);
		}
		return;
	}
	line_was_good(c, &frame);
	if ((t->head[1] & ELEMENT_EVENT) != 0U) {	/* tells the state in which it was sent */
		store_event(c, t, &frame, (value_of(c, FDCAN_TXBCR) & (1U << buffer)) != 0U, begin);
	}
	if (c->errors != 0U) {
		set_errors(c, c->errors - 1U);
	}
	if (in_loopback(c)) {
		accept_frame(c, &frame, begin);
	}
	if ((value_of(c, FDCAN_CCCR) & CCCR_TXP) != 0U) {
		c->pause_until = now + clocks_of_bits(c, PAUSE_BITS);
	}
	request_over(c, buffer, TRUE);
}

static void add_requests(Fdcan *c, uint32 bits)
{
	const uint32 first = dedicated_buffers(c), size = shared_buffers(c), cccr = value_of(c, FDCAN_CCCR);
	uint32 i;

	bits &= configured_mask(c) & ~value_of(c, FDCAN_TXBRP);
	if (((cccr & CCCR_CCE) != 0U) || (((cccr & CCCR_MON) != 0U) && !in_loopback(c))) {
		return;
	}
	for (i = 0U; i < BUFFERS; i++) {
		if (((bits >> i) & 1U) == 0U) {
			continue;
		}
		if (load(c, i) != 0) {
			ram_failure(c);
			*reg(c, FDCAN_CCCR) |= CCCR_ASM;	/* as after a failure of the RAM [56.5.15] */
			return;
		}
		*reg(c, FDCAN_TXBRP) |= 1U << i;
		*reg(c, FDCAN_TXBTO) &= ~(1U << i);
		*reg(c, FDCAN_TXBCF) &= ~(1U << i);
		if (i >= first) {
			c->fifo_put = (c->fifo_put + 1U) % size;
		}
	}
}

static void cancel_requests(Fdcan *c, uint32 bits)
{
	uint32 i;

	bits &= configured_mask(c);
	if ((value_of(c, FDCAN_CCCR) & CCCR_CCE) != 0U) {
		return;
	}
	for (i = 0U; i < BUFFERS; i++) {
		if (((bits >> i) & 1U) == 0U) {
			continue;
		}
		if (c->transmit[i].booked || (c->on_line == (int)i)) {
			*reg(c, FDCAN_TXBCR) |= 1U << i;	/* over when the bus answers, or at the end of the frame */
			cancel_booking(c, &c->transmit[i]);
		} else {
			request_over(c, i, FALSE);
		}
	}
}

/* ---- modes [56.4.1] ---- */

static void tell_bus_state(Fdcan *c)
{
	uint32 state = 0U;

	if ((c->state == STATE_NORMAL) && !in_loopback(c)) {
		state = ATHRILL_DEVICE_BUS_CAN_RECEIVE;
		if ((value_of(c, FDCAN_CCCR) & CCCR_MON) == 0U) {
			state |= ATHRILL_DEVICE_BUS_CAN_ACKNOWLEDGE;
		}
	}
	if (c->on_bus && (state != c->bus_state)) {
		c->bus_state = state;
		c->resources->bus_set_state(c->context, state);
	}
}

/* Requests stay pending. The bus ends a frame that is on the line; what it answers still counts. */
static void stop(Fdcan *c)
{
	uint32 i;

	c->state = STATE_INITIALIZATION;
	c->on_line = -1;
	for (i = 0U; i < BUFFERS; i++) {
		cancel_booking(c, &c->transmit[i]);
	}
}

/* CCE is set: no request is left, and the FIFOs are empty. */
static void forget_messages(Fdcan *c)
{
	uint32 i;

	for (i = 0U; i < BUFFERS; i++) {
		c->transmit[i].booked = FALSE;
	}
	*reg(c, FDCAN_TXBRP) = 0U;
	*reg(c, FDCAN_TXBCR) = 0U;
	*reg(c, FDCAN_TXBTO) = 0U;
	*reg(c, FDCAN_TXBCF) = 0U;
	*reg(c, FDCAN_HPMS) = 0U;
	c->fifo_get = 0U;
	c->fifo_put = 0U;
	memset(c->receive, 0, sizeof(c->receive));
	memset(&c->events, 0, sizeof(c->events));
}

/* A requested clock stop waits for the pending requests; then INIT and CSA are set. */
static void follow_clock_stop(Fdcan *c)
{
	uint32 *cccr = reg(c, FDCAN_CCCR);

	if ((*cccr & CCCR_CSR) == 0U) {
		*cccr &= ~CCCR_CSA;
	} else if (((*cccr & CCCR_INIT) != 0U) || ((value_of(c, FDCAN_TXBRP) == 0U) && !is_sending(c))) {
		*cccr |= CCCR_INIT | CCCR_CSA;
		if (c->state != STATE_INITIALIZATION) {
			stop(c);
		}
	}
}

static void write_cccr(Fdcan *c, uint32 value, uint64 now)
{
	const uint32 before = value_of(c, FDCAN_CCCR);
	const std_bool open = (before & (CCCR_INIT | CCCR_CCE)) == (CCCR_INIT | CCCR_CCE);
	uint32 after = value & (CCCR_INIT | CCCR_CSR);

	after |= before & CCCR_CSA;
	if (((before & value & CCCR_INIT) != 0U)) {
		after |= value & CCCR_CCE;
	}
	after |= open ? (value & (CCCR_PROTECTED | CCCR_CLEARABLE))
		: ((before & CCCR_PROTECTED) | (before & value & CCCR_CLEARABLE));
	*reg(c, FDCAN_CCCR) = after;
	if ((after & CCCR_TEST) == 0U) {
		*reg(c, FDCAN_TEST) = 0U;
	}
	if ((after & ~before & CCCR_CCE) != 0U) {
		forget_messages(c);
	}
	if (((after & CCCR_INIT) != 0U) && (c->state != STATE_INITIALIZATION)) {
		stop(c);
	} else if (((after & CCCR_INIT) == 0U) && (c->state == STATE_INITIALIZATION)) {
		c->state = STATE_SYNCHRONIZING;
		c->normal_at = now + clocks_of_bits(c, SYNC_BITS);
	}
}

/* What the clock alone brings: normal mode after 11 recessive bits, and the frames of a controller without the bus. */
static void advance_to(Fdcan *c, uint64 now)
{
	follow_timestamp(c, now);
	if ((c->state == STATE_SYNCHRONIZING) && (now >= c->normal_at)) {
		c->state = STATE_NORMAL;
		send_pending(c, now, c->on_bus ? now : c->normal_at);
	}
	while ((c->on_line >= 0) && (now >= c->line_free_at)) {
		const uint32 buffer = (uint32)c->on_line;
		const uint64 end = c->line_free_at;

		c->on_line = -1;
		frame_over(c, buffer, FALSE, end);
		send_pending(c, now, end);
	}
}

/* ---- reception [56.4.3] ---- */

static uint32 head_of(const AthrillDeviceBusCan *can)
{
	return (can->extended ? (can->id | ELEMENT_EXTENDED) : (can->id << 18U)) | (can->remote ? ELEMENT_REMOTE : 0U);
}

/* Bytes that the element has no room for are not stored [Bosch, 2.3.34]. */
static sint32 store(Fdcan *c, uint32 at, uint32 room, const AthrillDeviceBusFrame *frame, uint32 second)
{
	const uint32 size = at_most(frame->size, room);
	uint32 i, k;

	if ((ram_write(c, at, head_of(&frame->as.can)) != 0) || (ram_write(c, at + 4U, second) != 0)) {
		return -1;
	}
	for (i = 0U; i < size; i += 4U) {
		uint32 word = 0U;

		for (k = i; (k < size) && (k < (i + 4U)); k++) {
			word |= (uint32)frame->data[k] << (8U * (k - i));
		}
		if (ram_write(c, at + 8U + i, word) != 0) {
			return -1;
		}
	}
	return 0;
}

static void store_in_buffer(Fdcan *c, const Stm32FdcanMatch *match, const AthrillDeviceBusFrame *frame, uint32 second)
{
	const uint32 room = data_room(value_of(c, FDCAN_RXESC) >> 8U);

	if (store(c, element_at(value_of(c, FDCAN_RXBC), match->target, room), room, frame, second) != 0) {
		ram_failure(c);
	} else if (!match->debug) {
		*reg(c, (match->target < 32U) ? FDCAN_NDAT1 : FDCAN_NDAT2) |= 1U << (match->target % 32U);
		*reg(c, FDCAN_IR) |= IR_DRX;
	}
}

/* Returns MSI and BIDX of HPMS. */
static uint32 store_in_fifo(Fdcan *c, uint32 fifo, const AthrillDeviceBusFrame *frame, uint32 second)
{
	const uint32 rxfc = value_of(c, (fifo == 0U) ? FDCAN_RXF0C : FDCAN_RXF1C);
	const uint32 room = data_room(value_of(c, FDCAN_RXESC) >> (4U * fifo));
	const int index = ring_push(c, &c->receive[fifo], receive_size(c, fifo), (rxfc >> 24U) & 0x7FU,
		(rxfc >> 31U) != 0U, IR_RF0N + (4U * fifo));

	if (index < 0) {
		return 1U << 6U;
	}
	if (store(c, element_at(rxfc, (uint32)index, room), room, frame, second) != 0) {
		ram_failure(c);
	}
	return ((2U + fifo) << 6U) | (uint32)index;
}

static void accept_frame(Fdcan *c, const AthrillDeviceBusFrame *frame, uint64 begin)
{
	const Stm32FdcanFilters filters = { value_of(c, FDCAN_GFC), value_of(c, FDCAN_SIDFC), value_of(c, FDCAN_XIDFC),
		value_of(c, FDCAN_XIDAM), value_of(c, FDCAN_NDAT1) | ((uint64)value_of(c, FDCAN_NDAT2) << 32U) };
	const AthrillDeviceBusCan *can = &frame->as.can;
	Stm32FdcanMatch match;
	const uint32 length = can->remote ? can->length : frame->size;
	uint32 second, stored = 0U;

	if (stm32_fdcan_filter(ram_read, c, &filters, can->id, can->extended, can->remote, &match) != 0) {
		ram_failure(c);
		return;
	}
	second = (match.matched ? (match.index << 24U) : ELEMENT_NON_MATCHING) | (can->fd ? ELEMENT_FD : 0U) |
		(can->bit_rate_switch ? ELEMENT_BRS : 0U) | ((uint32)athrill_can_dlc(length) << ELEMENT_DLC_SHIFT) |
		(uint32)(timestamp_at(c, begin) & 0xFFFFU);
	if (match.action == FDCAN_TO_BUFFER) {
		store_in_buffer(c, &match, frame, second);
	} else if (match.action == FDCAN_TO_FIFO) {
		stored = store_in_fifo(c, match.target, frame, second);
	}
	if (match.priority) {
		*reg(c, FDCAN_HPMS) = (can->extended ? (1U << 15U) : 0U) | (match.index << 8U) | stored;
		*reg(c, FDCAN_IR) |= IR_HPM;
	}
}

/* The chip would answer with an error frame and destroy the frame for all [56.4.1]. */
static void drop_fd(Fdcan *c)
{
	if (!c->fd_dropped) {
		c->fd_dropped = TRUE;
		fprintf(stderr, "%s: drops CAN FD frames; an FDCAN without FDOE would disturb them\n", c->path);
	}
}

/* After anything that can change what the bus, the CPU or the runtime has to know */
static void settle(Fdcan *c)
{
	follow_clock_stop(c);
	tell_bus_state(c);
	raise_interrupts(c);
	athrill_model_request_tick(c->resources, c->context);
}

static void bus_received(void *instance, uint64 now, const AthrillDeviceBusFrame *frame)
{
	Fdcan *c = instance;
	const uint64 length = frame_clocks(c, frame);

	advance_to(c, now);
	/* On a busy line the 11 bits come after a frame, so one that began before normal mode is not received. */
	if ((c->state == STATE_NORMAL) && !in_loopback(c) &&
	    ((now + clocks_of_bits(c, 1U)) >= (c->normal_at + length))) {
		if (frame->as.can.fd && ((value_of(c, FDCAN_CCCR) & CCCR_FDOE) == 0U)) {
			drop_fd(c);
		} else {
			line_was_good(c, frame);
			if (frame->as.can.fd) {
				c->received_fd = PSR_REDL | (frame->as.can.bit_rate_switch ? PSR_RBRS : 0U);
			}
			accept_frame(c, frame, (now > length) ? (now - length) : 0U);
		}
	}
	settle(c);
}

static void bus_send_event(void *instance, uint64 now, uint64 request, AthrillDeviceBusEventKind event)
{
	Fdcan *c = instance;
	Transmit *t = NULL;
	uint32 i;

	advance_to(c, now);
	for (i = 0U; i < BUFFERS; i++) {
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
		request_over(c, i, FALSE);
	} else if (event != ATHRILL_DEVICE_BUS_CANCELLED) {
		frame_over(c, i, event == ATHRILL_DEVICE_BUS_SENT, now);
	} else if ((value_of(c, FDCAN_TXBCR) & (1U << i)) != 0U) {
		request_over(c, i, FALSE);
	}
	send_pending(c, now, now);
	settle(c);
}

static const AthrillDeviceBusListenerOps bus_listener = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceBusListenerOps),
	bus_received, bus_send_event
};

/* ---- registers [56.5] ---- */

typedef struct {
	uint32 offset;
	uint32 writable;
	uint32 after_reset;
	std_bool is_protected;		/* writable with INIT and CCE only */
} Register;

/* Those that only keep what is written */
static const Register plain_registers[] = {
	{ FDCAN_DBTP, 0x009F1FFFU, 0x00000A33U, TRUE },
	{ FDCAN_RWD, 0x000000FFU, 0U, TRUE },
	{ FDCAN_NBTP, 0xFFFFFF7FU, 0x06000A03U, TRUE },
	{ FDCAN_TSCC, 0x000F0003U, 0U, TRUE },
	{ FDCAN_TOCC, 0xFFFF0007U, 0xFFFF0000U, TRUE },
	{ FDCAN_TDCR, 0x00007F7FU, 0U, TRUE },
	{ FDCAN_IE, IR_WRITABLE, 0U, FALSE },
	{ FDCAN_ILS, IR_WRITABLE, 0U, FALSE },
	{ FDCAN_ILE, 0x00000003U, 0U, FALSE },
	{ FDCAN_GFC, 0x0000003FU, 0U, TRUE },
	{ FDCAN_SIDFC, 0x00FFFFFCU, 0U, TRUE },
	{ FDCAN_XIDFC, 0x00FFFFFCU, 0U, TRUE },
	{ FDCAN_XIDAM, 0x1FFFFFFFU, 0x1FFFFFFFU, TRUE },
	{ FDCAN_RXF0C, 0xFF7FFFFCU, 0U, TRUE },
	{ FDCAN_RXF0A, 0x0000003FU, 0U, FALSE },
	{ FDCAN_RXBC, 0x0000FFFCU, 0U, TRUE },
	{ FDCAN_RXF1C, 0xFF7FFFFCU, 0U, TRUE },
	{ FDCAN_RXF1A, 0x0000003FU, 0U, FALSE },
	{ FDCAN_RXESC, 0x00000777U, 0U, TRUE },
	{ FDCAN_TXBC, 0x7F3FFFFCU, 0U, TRUE },
	{ FDCAN_TXESC, 0x00000007U, 0U, TRUE },
	{ FDCAN_TXBTIE, 0xFFFFFFFFU, 0U, FALSE },
	{ FDCAN_TXBCIE, 0xFFFFFFFFU, 0U, FALSE },
	{ FDCAN_TXEFC, 0x3F3FFFFCU, 0U, TRUE },
	{ FDCAN_TXEFA, 0x0000001FU, 0U, FALSE },
};
#define PLAIN_REGISTERS (sizeof(plain_registers) / sizeof(plain_registers[0]))

static void write_plain(Fdcan *c, uint32 offset, uint32 value)
{
	const std_bool open = (value_of(c, FDCAN_CCCR) & CCCR_CCE) != 0U;
	uint32 i;

	if (offset >= FDCAN_TT) {
		*reg(c, offset) = value;
		return;
	}
	for (i = 0U; i < PLAIN_REGISTERS; i++) {
		if (plain_registers[i].offset == offset) {
			if (open || !plain_registers[i].is_protected) {
				*reg(c, offset) = value & plain_registers[i].writable;
			}
			return;
		}
	}
}

/* CEL goes to 0 by reading. */
static uint32 read_ecr(Fdcan *c)
{
	const uint32 value = c->errors | (c->logged << 16U);

	c->logged = 0U;
	return value;
}

/* The error codes become "no change" by reading, and the flags of FD frames 0. */
static uint32 read_psr(Fdcan *c)
{
	const uint32 value = c->lec | (c->dlec << PSR_DLEC_SHIFT) | error_flags(c) | c->received_fd |
		((c->state == STATE_NORMAL) ? PSR_IDLE : 0U);

	c->lec = LEC_NO_CHANGE;
	c->dlec = LEC_NO_CHANGE;
	c->received_fd = 0U;
	return value;
}

static uint32 read_register(Fdcan *c, uint32 offset, uint64 now)
{
	switch (offset) {
	case FDCAN_CREL:
		return 0x32141218U;
	case FDCAN_ENDN:
		return 0x87654321U;
	case FDCAN_TEST:
		return value_of(c, offset) | TEST_RX;
	case FDCAN_TSCV:
		return (uint32)(timestamp_at(c, now) & 0xFFFFU);
	case FDCAN_TOCV:
		return value_of(c, FDCAN_TOCC) >> 16U;	/* the timeout counter does not run */
	case FDCAN_ECR:
		return read_ecr(c);
	case FDCAN_PSR:
		return read_psr(c);
	case FDCAN_RXF0S:
		return ring_status(c, &c->receive[0], receive_size(c, 0U), IR_RF0N);
	case FDCAN_RXF1S:
		return ring_status(c, &c->receive[1], receive_size(c, 1U), IR_RF0N + 4U);
	case FDCAN_TXEFS:
		return ring_status(c, &c->events, events_size(c), IR_TEFN);
	case FDCAN_TXFQS:
		return fifo_status(c);
	case FDCAN_TXBAR:
		return 0U;
	default:
		return value_of(c, offset);
	}
}

static void write_register(Fdcan *c, uint32 offset, uint32 value, uint64 now)
{
	switch (offset) {
	case FDCAN_CCCR:
		write_cccr(c, value, now);
		break;
	case FDCAN_TEST:
		if ((value_of(c, FDCAN_CCCR) & CCCR_TEST) != 0U) {
			*reg(c, offset) = value & TEST_WRITABLE;
		}
		break;
	case FDCAN_IR:
	case FDCAN_NDAT1:
	case FDCAN_NDAT2:
		*reg(c, offset) &= ~value;
		break;
	case FDCAN_TSCV:
		reset_timestamp(c, now);
		break;
	case FDCAN_TSCC:
	case FDCAN_NBTP:
		write_plain(c, offset, value);
		reset_timestamp(c, now);
		break;
	case FDCAN_RXF0A:
		write_plain(c, offset, value);
		ring_acknowledge(&c->receive[0], receive_size(c, 0U), value_of(c, offset));
		break;
	case FDCAN_RXF1A:
		write_plain(c, offset, value);
		ring_acknowledge(&c->receive[1], receive_size(c, 1U), value_of(c, offset));
		break;
	case FDCAN_TXEFA:
		write_plain(c, offset, value);
		ring_acknowledge(&c->events, events_size(c), value_of(c, offset));
		break;
	case FDCAN_TXBAR:
		add_requests(c, value);
		break;
	case FDCAN_TXBCR:
		cancel_requests(c, value);
		break;
	default:
		write_plain(c, offset, value);
		break;
	}
}

static std_bool is_inside(const Fdcan *c, uint64 address, uint32 size)
{
	return ((address & (size - 1U)) == 0U) && (address >= c->base) && (address < (c->base + FDCAN_BLOCK));
}

/* PX4 reads CEL as a byte. The register sees a read of the whole word, with its effects. */
static sint32 fdcan_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	Fdcan *c = instance;
	const uint64 now = c->target_ops->time_now(c->target);
	uint32 offset, value;

	if ((result == NULL) || ((size != 1U) && (size != 2U) && (size != 4U)) || !is_inside(c, address, size)) {
		return -1;
	}
	offset = (uint32)(address - c->base) & ~3U;
	advance_to(c, now);
	value = read_register(c, offset, now);
	*result = (value >> (8U * (address & 3U))) & (0xFFFFFFFFU >> (32U - (8U * size)));
	if (offset == FDCAN_PSR) {
		send_pending(c, now, now);	/* an attempt shows again */
		settle(c);
	}
	return 0;
}

static sint32 fdcan_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Fdcan *c = instance;
	uint64 now;

	if ((size != 4U) || !is_inside(c, address, size)) {
		return -1;
	}
	now = c->target_ops->time_now(c->target);
	advance_to(c, now);
	write_register(c, (uint32)(address - c->base), (uint32)value, now);
	send_pending(c, now, now);
	settle(c);
	return 0;
}

static const AthrillDeviceMmioOps fdcan_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceMmioOps), fdcan_read, fdcan_write
};

/* ---- the model ---- */

static sint32 fdcan_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	Fdcan *c;
	uint64 size;
	uint32 ram;

	if ((ops == NULL) || (ops->time_now == NULL) || (ops->time_frequency_hz == NULL) || (ops->irq_set == NULL) ||
	    (ops->irq_is_active == NULL) || (ops->memory_read == NULL) || (ops->memory_write == NULL) ||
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
	if ((node->ops->get_reg(node->context, 0U, &c->base, &size) != 0) || (size != FDCAN_BLOCK) ||
	    (node->ops->get_u32(node->context, "message-ram-reg", 0U, &ram) != 0)) {
		fprintf(stderr, "%s: an FDCAN needs a reg of 0x%x bytes and message-ram-reg, the address of its RAM\n",
			node->path, FDCAN_BLOCK);
		free(c);
		return -1;
	}
	c->ram = ram;
	*instance = c;
	return 0;
}

static void fdcan_destroy(void *instance)
{
	free(instance);
}

static sint32 fdcan_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	static const char *const names[IRQ_LINES] = { "int0", "int1" };
	const AthrillDeviceResourceOps *resources = args->resources;
	Fdcan *c = instance;
	sint32 connected;
	uint32 i;

	c->resources = resources;
	c->context = args->context;
	for (i = 0U; i < IRQ_LINES; i++) {
		if (resources->get_interrupt(args->context, names[i], i, &c->irqs[i]) != 0) {
			return -1;
		}
	}
	if ((resources->struct_size < offsetof(AthrillDeviceResourceOps, pci_function_provide)) ||
	    (resources->bus_connect == NULL) ||
	    (resources->bus_cancel == NULL)) {
		fprintf(stderr, "%s: needs device resources with bus cancellation\n", c->path);
		return -1;
	}
	if ((resources->get_fixed_clock(args->context, 0U, &c->kernel_hz) != 0) || (c->kernel_hz == 0U)) {
		fprintf(stderr, "%s: needs a clock with a clock-frequency: the kernel clock\n", c->path);
		return -1;
	}
	connected = resources->bus_connect(args->context, ATHRILL_DEVICE_BUS_CAN, &bus_listener, c);
	c->on_bus = connected > 0;
	return (connected < 0) ? -1 : 0;
}

static sint32 fdcan_reset(void *instance)
{
	Fdcan *c = instance;
	uint32 i;

	memset(c->regs, 0, sizeof(c->regs));
	for (i = 0U; i < PLAIN_REGISTERS; i++) {
		*reg(c, plain_registers[i].offset) = plain_registers[i].after_reset;
	}
	*reg(c, FDCAN_CCCR) = CCCR_INIT;
	c->state = STATE_INITIALIZATION;
	c->asserted = 0U;
	c->bus_state = 0U;	/* the port was reset too; the next tick tells it */
	c->errors = 0U;
	c->logged = 0U;
	c->lec = LEC_NO_CHANGE;
	c->dlec = LEC_NO_CHANGE;
	c->received_fd = 0U;
	c->on_line = -1;
	c->pause_until = 0U;
	reset_timestamp(c, 0U);
	forget_messages(c);	/* the port has forgotten them too */
	return 0;
}

static uint64 earlier(uint64 interval, uint64 event, uint64 now)
{
	if ((event == ATHRILL_DEVICE_NO_EVENT) || ((event - now) >= interval)) {
		return interval;
	}
	return event - now;
}

static sint32 fdcan_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Fdcan *c = instance;

	advance_to(c, now);
	follow_clock_stop(c);
	tell_bus_state(c);
	raise_interrupts(c);
	if (c->state == STATE_SYNCHRONIZING) {
		result->next_event_interval = earlier(result->next_event_interval, c->normal_at, now);
	} else if (c->on_line >= 0) {
		result->next_event_interval = earlier(result->next_event_interval, c->line_free_at, now);
	}
	result->next_event_interval = earlier(result->next_event_interval, next_wrap(c), now);
	if (c->asserted == 0U) {
		result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	}
	return 0;
}

static void ring_fields(const AthrillStateIo *io, Ring *ring, uint32 most)
{
	ATHRILL_STATE_U32(io, ring, get, UINT32_MAX);
	ATHRILL_STATE_U32(io, ring, put, most);
	ATHRILL_STATE_U32(io, ring, count, UINT32_MAX);
}

/* The other words of regs are never written. */
static std_bool is_kept(uint32 offset)
{
	uint32 i;

	for (i = 0U; i < PLAIN_REGISTERS; i++) {
		if (plain_registers[i].offset == offset) {
			return TRUE;
		}
	}
	return (offset >= FDCAN_TT) || (offset == FDCAN_CCCR) || (offset == FDCAN_TEST) || (offset == FDCAN_IR) ||
		((offset >= FDCAN_HPMS) && (offset <= FDCAN_NDAT2)) || (offset == FDCAN_TXBRP) ||
		((offset >= FDCAN_TXBCR) && (offset <= FDCAN_TXBCF));
}

static void fdcan_fields(void *instance, const AthrillStateIo *io)
{
	Fdcan *c = instance;
	uint32 pending = 0U, first = 0U, i;

	for (i = 0U; i < (FDCAN_BLOCK / 4U); i++) {
		if (!is_kept(4U * i)) {
			continue;
		}
		const uint32 value = ATHRILL_STATE_U32(io, c, regs[i], UINT32_MAX);

		pending = (i == (FDCAN_TXBRP / 4U)) ? value : pending;
		first = (i == (FDCAN_TXBC / 4U)) ? ((value >> 16U) & 0x3FU) : first;
	}
	ATHRILL_STATE_U32(io, c, state, UINT32_MAX);
	ATHRILL_STATE_U64(io, c, normal_at);
	ATHRILL_STATE_U32(io, c, errors, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, logged, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, lec, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, dlec, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, received_fd, UINT32_MAX);
	ATHRILL_STATE_U64(io, c, timestamp_from);
	ATHRILL_STATE_U64(io, c, timestamp_wraps);
	ring_fields(io, &c->receive[0], 63U);
	ring_fields(io, &c->receive[1], 63U);
	ring_fields(io, &c->events, 31U);
	/* The number of the buffer, first + index, is a shift count. */
	const uint32 most = (first < BUFFERS) ? (BUFFERS - 1U - first) : 0U;
	ATHRILL_STATE_U32(io, c, fifo_get, most);
	ATHRILL_STATE_U32(io, c, fifo_put, most);
	const int on_line = ATHRILL_STATE_S32(io, c, on_line);
	if (on_line >= (int)BUFFERS) {
		io->refuse(io->context, "no such transmit buffer on the line");
	}
	ATHRILL_STATE_U64(io, c, line_free_at);
	ATHRILL_STATE_U64(io, c, pause_until);
	ATHRILL_STATE_U32(io, c, bus_state, UINT32_MAX);
	ATHRILL_STATE_U32(io, c, asserted, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, c, ram_failed);
	ATHRILL_STATE_BOOL(io, c, fd_dropped);
	for (i = 0U; i < BUFFERS; i++) {
		if (ATHRILL_STATE_BOOL(io, c, transmit[i].booked) || (((pending >> i) & 1U) != 0U) || (on_line == (int)i)) {
			ATHRILL_STATE_U32(io, c, transmit[i].head[0], UINT32_MAX);
			ATHRILL_STATE_U32(io, c, transmit[i].head[1], UINT32_MAX);
			ATHRILL_STATE_BYTES(io, c, transmit[i].data);
			ATHRILL_STATE_BOOL(io, c, transmit[i].cancelling);
			ATHRILL_STATE_BOOL(io, c, transmit[i].single_shot);
			ATHRILL_STATE_U64(io, c, transmit[i].request);
		}
	}
}

static const AthrillDeviceStateOps fdcan_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "st,stm32h7-fdcan", 1, NULL, fdcan_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_stm32_fdcan_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceModelOps), "stm32-fdcan", "1", NULL,
	fdcan_create, fdcan_destroy, &fdcan_mmio, NULL, NULL, NULL, fdcan_connect, fdcan_reset, fdcan_tick,
	NULL, NULL, &fdcan_state
};
