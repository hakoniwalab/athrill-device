/*
 * The bxCAN model (src/models/stm32_bxcan.c): registers, modes, filters, FIFOs, transmission,
 * errors and interrupts. The bus is made by the test; test_stm32_bxcan_bus.cpp has the real one. Expected values
 * are from RM0410 Rev 5, chapter 40; the filter numbers are those of its figure 497.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <string.h>

#define CAN1 0x40006400ULL
#define CAN2 0x40006800ULL
#define MCR 0x00U
#define MSR 0x04U
#define TSR 0x08U
#define RF0R 0x0CU
#define RF1R 0x10U
#define IER 0x14U
#define ESR 0x18U
#define BTR 0x1CU
#define TI0R 0x180U
#define TDT0R 0x184U
#define RI0R 0x1B0U
#define RI1R 0x1C0U
#define FMR 0x200U
#define FM1R 0x204U
#define FS1R 0x20CU
#define FFA1R 0x214U
#define FA1R 0x21CU
#define FR(bank, n) (0x240U + (8U * (bank)) + (4U * (n)))

#define INAK 1U
#define SLAK 2U
#define WKUI 8U
#define SLAKI 16U
#define RECEIVE ATHRILL_DEVICE_BUS_CAN_RECEIVE
#define ACKNOWLEDGE ATHRILL_DEVICE_BUS_CAN_ACKNOWLEDGE
/* 1 Mbit/s from 54 MHz: 3 * (1 + 14 + 3) clocks of APB1, and 4 of the CPU for each */
#define BTR_1M ((2U << 20) | (13U << 16) | 2U)
#define BIT_1M 216U
#define STANDARD(id) ((uint32)(id) << 21)
#define EXTENDED(id) (((uint32)(id) << 3) | 4U)
#define REMOTE 2U
#define LOW(mailbox) (1U << (29U + (mailbox)))
#define TME(mailbox) (1U << (26U + (mailbox)))
#define CODE(mailbox) ((uint32)(mailbox) << 24)
#define ABRQ(mailbox) (0x80U << (8U * (mailbox)))
#define RESULT(mailbox, bits) ((uint32)(bits) << (8U * (mailbox)))
#define RQCP 1U
#define TXOK 2U
#define ALST 4U
#define TERR 8U
#define NART 0x10U
#define TXFP 0x04U
#define SILM (1U << 31)
#define LBKM (1U << 30)
#define TEC(esr) (((esr) >> 16) & 0xFFU)

enum { IRQ_TX, IRQ_RX0, IRQ_RX1, IRQ_SCE, IRQS };

typedef struct {
	uint64 base;
	uint32 master;		/* master-can-reg, or 0 */
	void *instance;
	uint32 raised[IRQS];
	std_bool active[IRQS];
	const AthrillDeviceBusListenerOps *listener;
	uint32 bus_state;
	uint32 ticks_asked;
	uint32 submitted;	/* also the number of the last request */
	AthrillDeviceBusFrame frame[8];
	uint8_t data[8][8];
	uint64 clocks[8];
	uint64 from[8];
	uint64 cancelled;	/* the last request */
	uint32 cancels;
} Can;

static const AthrillDeviceModelOps *const model = &athrill_device_stm32_bxcan_model;
static Can can1, can2;
static uint64 now;
static uint8_t next_is_fd;
static std_bool with_bus;
static std_bool memory_fails;

/* ---- the target, the node and the resources ---- */

static uint64 time_frequency_hz(void *target) { (void)target; return 216000000U; }
static uint64 time_now(void *target) { (void)target; return now; }
static sint32 irq_set(void *target, AthrillDeviceIrqLine line, std_bool on)
{
	((Can *)target)->raised[line.value] += on ? 1U : 0U;
	return 0;
}
static std_bool irq_is_active(void *target, AthrillDeviceIrqLine line) { return ((Can *)target)->active[line.value]; }

/* As the STM32 target: a read of memory reaches the registers of a device. */
static sint32 memory_read(void *target, uint64 address, void *data, uint32 size)
{
	uint64 value;

	(void)target;
	if (memory_fails || (model->mmio->read(can1.instance, address, size, &value) != 0)) {
		return -1;
	}
	*(uint32 *)data = (uint32)value;
	return 0;
}

static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	const Can *can = c;

	(void)index;
	if ((strcmp(name, "master-can-reg") != 0) || (can->master == 0U)) {
		return -1;
	}
	*value = can->master;
	return 0;
}
static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)index;
	*address = ((Can *)c)->base;
	*size = 0x400U;
	return 0;
}
static const AthrillDeviceNodeOps node_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps), NULL, get_u32, NULL, NULL, get_reg
};

static sint32 get_interrupt(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	static const char *const names[IRQS] = { "TX", "RX0", "RX1", "SCE" };

	(void)c;
	TEST_CHECK((index < IRQS) && (strcmp(name, names[index]) == 0));
	line->value = index;
	return 0;
}
static sint32 bus_connect(void *c, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *ops, void *instance)
{
	(void)instance;
	TEST_CHECK(kind == ATHRILL_DEVICE_BUS_CAN);
	((Can *)c)->listener = ops;
	return with_bus ? 1 : 0;
}
static void bus_set_state(void *c, uint32 state) { ((Can *)c)->bus_state = state; }
static uint64 bus_submit(void *c, uint64 from, uint64 clocks, const AthrillDeviceBusFrame *frame)
{
	Can *can = c;
	const uint32 i = can->submitted++ % 8U;

	TEST_CHECK(from == now);
	can->frame[i] = *frame;
	memcpy(can->data[i], frame->data, frame->size);
	can->from[i] = from;
	can->clocks[i] = clocks;
	return can->submitted;
}
static void bus_cancel(void *c, uint64 request)
{
	((Can *)c)->cancelled = request;
	((Can *)c)->cancels++;
}
static void request_tick(void *c) { ((Can *)c)->ticks_asked++; }

static void make(Can *can, uint64 base, uint32 master)
{
	static AthrillDeviceTargetOps target;
	static AthrillDeviceResourceOps resources;
	AthrillDeviceNode node;
	AthrillDeviceCreateArgs args;
	AthrillDeviceConnectArgs connect;

	memset(can, 0, sizeof(*can));
	can->base = base;
	can->master = master;
	memset(&target, 0, sizeof(target));
	target.time_now = time_now;
	target.time_frequency_hz = time_frequency_hz;
	target.irq_set = irq_set;
	target.irq_is_active = irq_is_active;
	target.memory_read = memory_read;
	memset(&node, 0, sizeof(node));
	node.path = "/soc/can";
	node.context = can;
	node.ops = &node_ops;
	args.target_ops = &target;
	args.target = can;
	args.node = &node;
	memset(&resources, 0, sizeof(resources));
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	resources.bus_connect = bus_connect;
	resources.bus_set_state = bus_set_state;
	resources.bus_submit = bus_submit;
	resources.bus_cancel = bus_cancel;
	resources.request_tick = request_tick;
	connect.resources = &resources;
	connect.context = can;
	TEST_CHECK(model->create(&args, &can->instance) == 0);
	TEST_CHECK(model->connect(can->instance, &connect) == 0);
	TEST_CHECK(model->reset(can->instance) == 0);
}

static void end(Can *can)
{
	model->destroy(can->instance);
	can->instance = NULL;
}

/* ---- what a test does ---- */

static uint32 rd(Can *can, uint32 offset)
{
	uint64 value;

	TEST_CHECK(model->mmio->read(can->instance, can->base + offset, 4U, &value) == 0);
	return (uint32)value;
}
static void wr(Can *can, uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(can->instance, can->base + offset, 4U, value) == 0);
}

static AthrillDeviceTickResult tick(Can *can)
{
	AthrillDeviceTickResult result;

	memset(&result, 0, sizeof(result));
	result.next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result.can_skip = TRUE;
	TEST_CHECK(model->tick(can->instance, now, &result) == 0);
	return result;
}

/* From reset to normal mode at 1 Mbit/s, as a driver does */
static void start(Can *can, uint32 mcr, uint32 btr_mode)
{
	wr(can, MCR, mcr | 1U);
	TEST_CHECK((rd(can, MSR) & (INAK | SLAK)) == INAK);
	wr(can, BTR, BTR_1M | btr_mode);
	wr(can, MCR, mcr);
	now += 11U * BIT_1M;
	(void)tick(can);
	TEST_CHECK((rd(can, MSR) & (INAK | SLAK)) == 0U);
	now += 200U * BIT_1M;		/* a frame that arrives from here on began in normal mode */
}

/* A frame from the bus. identifier is as in RIxR. */
static void receive(Can *can, uint32 identifier, uint32 size)
{
	static const uint8_t data[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };
	AthrillDeviceBusFrame frame;

	memset(&frame, 0, sizeof(frame));
	frame.as.can.extended = ((identifier & 4U) != 0U) ? 1U : 0U;
	frame.as.can.id = frame.as.can.extended ? (identifier >> 3) : (identifier >> 21);
	frame.as.can.remote = ((identifier & REMOTE) != 0U) ? 1U : 0U;
	frame.as.can.length = frame.as.can.remote ? size : 0U;
	frame.as.can.fd = next_is_fd;
	frame.data = data;
	frame.size = frame.as.can.remote ? 0U : size;
	can->listener->received(can->instance, now, &frame);
}

/* One filter bank, set as a driver does; the reception stays off until filters_on(). */
static void bank(Can *can, uint32 n, std_bool wide, std_bool list, uint32 fifo, std_bool active, uint32 fr1, uint32 fr2)
{
	const uint32 bit = 1U << n;

	wr(can, FMR, rd(can, FMR) | 1U);
	wr(can, FS1R, (rd(can, FS1R) & ~bit) | (wide ? bit : 0U));
	wr(can, FM1R, (rd(can, FM1R) & ~bit) | (list ? bit : 0U));
	wr(can, FFA1R, (rd(can, FFA1R) & ~bit) | ((fifo != 0U) ? bit : 0U));
	wr(can, FR(n, 0U), fr1);
	wr(can, FR(n, 1U), fr2);
	wr(can, FA1R, (rd(can, FA1R) & ~bit) | (active ? bit : 0U));
}
static void filters_on(Can *can, uint32 can2sb) { wr(can, FMR, can2sb << 8); }

/* The filter match index of the frame that a FIFO has just taken, or -1 */
static int match_of(Can *can, uint32 identifier, uint32 fifo)
{
	const uint32 rfr = (fifo == 0U) ? RF0R : RF1R, other = (fifo == 0U) ? RF1R : RF0R;
	const uint32 rir = (fifo == 0U) ? RI0R : RI1R;
	int index;

	receive(can, identifier, 0U);
	TEST_CHECK((rd(can, other) & 3U) == 0U);
	if ((rd(can, rfr) & 3U) == 0U) {
		return -1;
	}
	TEST_CHECK((rd(can, rfr) & 3U) == 1U);
	TEST_CHECK(rd(can, rir) == identifier);
	index = (int)((rd(can, rir + 4U) >> 8) & 0xFFU);
	wr(can, rfr, 0x20U);
	return index;
}

/* ---- tests ---- */

static void test_reset_values(void)
{
	uint64 value;

	make(&can1, CAN1, 0U);
	TEST_CHECK(rd(&can1, MCR) == 0x00010002U);
	TEST_CHECK(rd(&can1, MSR) == 0x00000C02U);
	TEST_CHECK(rd(&can1, TSR) == 0x1C000000U);
	TEST_CHECK((rd(&can1, RF0R) == 0U) && (rd(&can1, RF1R) == 0U) && (rd(&can1, IER) == 0U) && (rd(&can1, ESR) == 0U));
	TEST_CHECK(rd(&can1, BTR) == 0x01230000U);
	TEST_CHECK(rd(&can1, FMR) == 0x2A1C0E01U);
	TEST_CHECK((rd(&can1, FM1R) == 0U) && (rd(&can1, FA1R) == 0U));
	/* words only [40.9] */
	TEST_CHECK(model->mmio->read(can1.instance, CAN1, 1U, &value) != 0);
	TEST_CHECK(model->mmio->write(can1.instance, CAN1 + 2U, 4U, 0U) != 0);
	TEST_CHECK(model->mmio->read(can1.instance, CAN1 + 0x400U, 4U, &value) != 0);
	end(&can1);
}

static void test_modes(void)
{
	make(&can1, CAN1, 0U);
	(void)tick(&can1);
	TEST_CHECK(can1.bus_state == RECEIVE);			/* asleep: a frame wakes it */

	/* sleep has to be cleared for the initialization [40.4.3] */
	wr(&can1, MCR, 3U);
	TEST_CHECK((rd(&can1, MSR) & (INAK | SLAK)) == SLAK);
	wr(&can1, BTR, BTR_1M);
	TEST_CHECK(rd(&can1, BTR) == 0x01230000U);		/* locked */
	wr(&can1, MCR, 1U);
	TEST_CHECK((rd(&can1, MSR) & (INAK | SLAK)) == INAK);
	TEST_CHECK(can1.bus_state == 0U);
	wr(&can1, BTR, BTR_1M | 0x3C80FC00U);
	TEST_CHECK(rd(&can1, BTR) == BTR_1M);			/* without the reserved bits */

	/* normal mode after exactly 11 bits [40.4.2] */
	wr(&can1, MCR, 0U);
	TEST_CHECK((tick(&can1).next_event_interval == 11U * BIT_1M) && (can1.bus_state == 0U));
	now += (11U * BIT_1M) - 1U;
	TEST_CHECK(tick(&can1).next_event_interval == 1U);
	TEST_CHECK((rd(&can1, MSR) & INAK) != 0U);
	now += 1U;
	TEST_CHECK((rd(&can1, MSR) & INAK) == 0U);		/* also without a tick */
	TEST_CHECK(tick(&can1).next_event_interval == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(tick(&can1).contract == ATHRILL_DEVICE_TICK_DEADLINE);
	TEST_CHECK(can1.bus_state == (RECEIVE | ACKNOWLEDGE));

	/* the initialization is asked for again while it leaves */
	wr(&can1, MCR, 1U);
	wr(&can1, MCR, 0U);
	wr(&can1, MCR, 1U);
	now += 100U * BIT_1M;
	TEST_CHECK((tick(&can1).next_event_interval == ATHRILL_DEVICE_NO_EVENT) && ((rd(&can1, MSR) & INAK) != 0U));

	/* sleep, and its interrupt flag only with SLKIE [40.9.2] */
	wr(&can1, MCR, 2U);
	TEST_CHECK((rd(&can1, MSR) & 0x1FU) == SLAK);
	wr(&can1, MCR, 1U);
	wr(&can1, IER, 1U << 17);
	wr(&can1, MCR, 2U);
	TEST_CHECK((rd(&can1, MSR) & 0x1FU) == (SLAK | SLAKI));
	TEST_CHECK(can1.raised[IRQ_SCE] != 0U);
	wr(&can1, MCR, 0U);
	TEST_CHECK((rd(&can1, MSR) & 0x1FU) == (SLAK | SLAKI));	/* still asleep until the line was free */
	now += 11U * BIT_1M;
	TEST_CHECK((rd(&can1, MSR) & 0x1FU) == 0U);
	end(&can1);

	/* silent: no acknowledge; loopback: does not hear the line [40.5] */
	make(&can1, CAN1, 0U);
	start(&can1, 0U, 1U << 31);
	TEST_CHECK(can1.bus_state == RECEIVE);
	end(&can1);
	make(&can1, CAN1, 0U);
	start(&can1, 0U, 1U << 30);
	TEST_CHECK(can1.bus_state == 0U);
	end(&can1);
}

static void test_wake_up(void)
{
	make(&can1, CAN1, 0U);
	bank(&can1, 0U, TRUE, FALSE, 0U, TRUE, 0U, 0U);
	filters_on(&can1, 14U);
	receive(&can1, STANDARD(1U), 1U);
	TEST_CHECK((rd(&can1, MSR) & 0x1FU) == (SLAK | WKUI));
	TEST_CHECK((can1.raised[IRQ_SCE] == 0U) && (rd(&can1, RF0R) == 0U));	/* the frame is lost */
	wr(&can1, IER, 1U << 16);
	TEST_CHECK(can1.raised[IRQ_SCE] != 0U);
	wr(&can1, MSR, WKUI);
	TEST_CHECK((rd(&can1, MSR) & 0x1FU) == SLAK);
	/* AWUM: the hardware clears SLEEP. The reset value of BTR gives 8 quanta of one clock. */
	wr(&can1, MCR, 0x22U);
	receive(&can1, STANDARD(1U), 1U);
	TEST_CHECK((rd(&can1, MCR) == 0x20U) && ((rd(&can1, MSR) & SLAK) != 0U));
	now += 11U * 8U * 4U;
	TEST_CHECK((rd(&can1, MSR) & SLAK) == 0U);
	end(&can1);
}

static void test_master_reset(void)
{
	make(&can1, CAN1, 0U);
	bank(&can1, 0U, TRUE, FALSE, 0U, TRUE, 0U, 0U);
	filters_on(&can1, 14U);
	start(&can1, 0x54U, 0U);
	wr(&can1, IER, 2U);
	receive(&can1, STANDARD(1U), 1U);
	TEST_CHECK((rd(&can1, RF0R) & 3U) == 1U);
	wr(&can1, MCR, 0x8000U);
	TEST_CHECK((rd(&can1, MCR) == 0x00010002U) && ((rd(&can1, MSR) & 3U) == SLAK));
	TEST_CHECK((rd(&can1, RF0R) & 3U) == 0U);
	TEST_CHECK((rd(&can1, BTR) == BTR_1M) && (rd(&can1, IER) == 2U));	/* the others stay */
	end(&can1);
}

static void test_mailboxes(void)
{
	uint32 i;

	make(&can1, CAN1, 0U);
	wr(&can1, TDT0R, 0xFFFFFFFFU);
	TEST_CHECK(rd(&can1, TDT0R) == 0xFFFF010FU);
	wr(&can1, IER, 1U);
	for (i = 0U; i < 3U; i++) {
		TEST_CHECK(((rd(&can1, TSR) >> 24) & 3U) == i);		/* CODE: the next free one */
		wr(&can1, TI0R + (16U * i), STANDARD(i) | 1U);
		TEST_CHECK((rd(&can1, TSR) & (1U << (26U + i))) == 0U);	/* TME */
	}
	wr(&can1, TI0R, STANDARD(7U));
	wr(&can1, TDT0R, 0U);
	TEST_CHECK((rd(&can1, TI0R) == (STANDARD(0U) | 1U)) && (rd(&can1, TDT0R) == 0xFFFF010FU));	/* locked */
	TEST_CHECK(can1.raised[IRQ_TX] == 0U);

	/* abort: RQCP without TXOK, and the mailbox is free [40.7.1] */
	wr(&can1, TSR, 1U << 15);
	TEST_CHECK(rd(&can1, TSR) == (LOW(2U) | TME(1U) | CODE(1U) | (1U << 8)));
	TEST_CHECK((rd(&can1, TI0R + 16U) == STANDARD(1U)) && (can1.raised[IRQ_TX] == 1U));
	TEST_CHECK(tick(&can1).contract != ATHRILL_DEVICE_TICK_DEADLINE);
	wr(&can1, TSR, 1U << 8);
	TEST_CHECK(rd(&can1, TSR) == (LOW(2U) | TME(1U) | CODE(1U)));
	TEST_CHECK(tick(&can1).contract == ATHRILL_DEVICE_TICK_DEADLINE);
	wr(&can1, TSR, 1U << 15);					/* an empty mailbox: no effect */
	TEST_CHECK(rd(&can1, TSR) == (LOW(2U) | TME(1U) | CODE(1U)));
	/* a new request clears RQCP too */
	wr(&can1, TSR, 1U << 7);
	TEST_CHECK((rd(&can1, TSR) & 0xFU) == 1U);
	wr(&can1, TI0R, 1U);
	TEST_CHECK((rd(&can1, TSR) & 0xFU) == 0U);
	end(&can1);
}

static void test_filter_registers(void)
{
	make(&can1, CAN1, 0U);
	wr(&can1, FMR, 0xFFFFFFFFU);
	TEST_CHECK(rd(&can1, FMR) == 0x2A1C3F01U);
	wr(&can1, FM1R, 0xFFFFFFFFU);
	wr(&can1, FS1R, 0xFFFFFFFFU);
	wr(&can1, FFA1R, 0xFFFFFFFFU);
	TEST_CHECK((rd(&can1, FM1R) == 0x0FFFFFFFU) && (rd(&can1, FS1R) == 0x0FFFFFFFU) && (rd(&can1, FFA1R) == 0x0FFFFFFFU));
	wr(&can1, FA1R, 1U << 27);
	wr(&can1, FR(27U, 1U), 0x12345678U);				/* active, but FINIT */
	filters_on(&can1, 14U);
	wr(&can1, FM1R, 0U);
	wr(&can1, FS1R, 0U);
	wr(&can1, FFA1R, 0U);
	wr(&can1, FR(27U, 1U), 0U);
	wr(&can1, FR(26U, 1U), 0xAAU);					/* not active */
	TEST_CHECK((rd(&can1, FM1R) == 0x0FFFFFFFU) && (rd(&can1, FS1R) == 0x0FFFFFFFU) && (rd(&can1, FFA1R) == 0x0FFFFFFFU));
	TEST_CHECK((rd(&can1, FR(27U, 1U)) == 0x12345678U) && (rd(&can1, FR(26U, 1U)) == 0xAAU));
	end(&can1);
}

static void test_fifo(uint32 locked)
{
	const uint32 last = (locked != 0U) ? 3U : 5U;
	uint32 i;

	make(&can1, CAN1, 0U);
	bank(&can1, 0U, TRUE, FALSE, 0U, TRUE, 0U, 0U);
	filters_on(&can1, 14U);
	start(&can1, locked, 0U);
	next_is_fd = 1U;
	receive(&can1, STANDARD(0x123U), 5U);				/* CAN FD: not for this controller */
	next_is_fd = 0U;
	TEST_CHECK(rd(&can1, RF0R) == 0U);
	wr(&can1, IER, 0xEU);
	wr(&can1, ESR, 0x70U);
	receive(&can1, STANDARD(0x123U), 5U);
	TEST_CHECK(rd(&can1, ESR) == 0U);				/* LEC: a frame without an error */
	TEST_CHECK((rd(&can1, RI0R) == STANDARD(0x123U)) && (rd(&can1, RI0R + 4U) == 5U));
	TEST_CHECK((rd(&can1, RI0R + 8U) == 0x44332211U) && (rd(&can1, RI0R + 12U) == 0x00000055U));
	TEST_CHECK((can1.raised[IRQ_RX0] == 1U) && (can1.raised[IRQ_RX1] == 0U));
	wr(&can1, RI0R, 0U);
	TEST_CHECK(rd(&can1, RI0R) == STANDARD(0x123U));		/* read only */
	wr(&can1, RF0R, 0x20U);
	TEST_CHECK(rd(&can1, RF0R) == 0U);
	wr(&can1, RF0R, 0x20U);						/* empty: no effect */

	for (i = 1U; i <= 3U; i++) {
		receive(&can1, EXTENDED(0x1ABCDE00U + i), 8U);
		TEST_CHECK(rd(&can1, RF0R) == (i | ((i == 3U) ? 8U : 0U)));
	}
	receive(&can1, EXTENDED(0x1ABCDE04U), 8U);
	receive(&can1, EXTENDED(0x1ABCDE05U), 8U);
	TEST_CHECK(rd(&can1, RF0R) == (3U | 8U | 16U));
	wr(&can1, RF0R, 16U);
	TEST_CHECK(rd(&can1, RF0R) == (3U | 8U));
	TEST_CHECK(rd(&can1, RI0R) == EXTENDED(0x1ABCDE01U));
	wr(&can1, RF0R, 0x28U);
	TEST_CHECK((rd(&can1, RF0R) == 2U) && (rd(&can1, RI0R) == EXTENDED(0x1ABCDE02U)));
	wr(&can1, RF0R, 0x20U);
	TEST_CHECK(rd(&can1, RI0R) == EXTENDED(0x1ABCDE00U + last));
	wr(&can1, RF0R, 0x20U);
	TEST_CHECK(rd(&can1, RF0R) == 0U);

	receive(&can1, STANDARD(5U) | REMOTE, 4U);
	TEST_CHECK((rd(&can1, RI0R) == (STANDARD(5U) | REMOTE)) && (rd(&can1, RI0R + 4U) == 4U));
	TEST_CHECK((rd(&can1, RI0R + 8U) == 0U));
	end(&can1);
}

/* A frame that was on the line already when the controller joined: the 11 recessive bits come after it. */
static void test_join_during_a_frame(void)
{
	make(&can1, CAN1, 0U);
	bank(&can1, 0U, TRUE, FALSE, 0U, TRUE, 0U, 0U);
	filters_on(&can1, 14U);
	start(&can1, 0U, 0U);
	now -= 200U * BIT_1M;
	now += 46U * BIT_1M;			/* the shortest frame has 47 bits */
	receive(&can1, STANDARD(0x555U), 0U);
	TEST_CHECK(rd(&can1, RF0R) == 0U);
	now += 11U * BIT_1M;
	receive(&can1, STANDARD(0x555U), 0U);
	TEST_CHECK(rd(&can1, RF0R) == 1U);
	end(&can1);
}

static void test_receive_interrupts(void)
{
	static const uint32 frames[3] = { 1U, 3U, 4U };			/* pending, full, overrun */
	uint32 fifo, cause, i;

	for (fifo = 0U; fifo < 2U; fifo++) {
		for (cause = 0U; cause < 3U; cause++) {
			const uint32 line = IRQ_RX0 + fifo;

			make(&can1, CAN1, 0U);
			bank(&can1, 0U, TRUE, FALSE, fifo, TRUE, 0U, 0U);
			filters_on(&can1, 14U);
			start(&can1, 0U, 0U);
			wr(&can1, IER, 1U << (1U + (3U * fifo) + cause));
			for (i = 1U; i <= frames[cause]; i++) {
				TEST_CHECK(can1.raised[line] == 0U);
				receive(&can1, STANDARD(i), 0U);
			}
			TEST_CHECK((can1.raised[line] == 1U) && (can1.raised[IRQ_RX0 + 1U - fifo] == 0U));
			TEST_CHECK((can1.raised[IRQ_TX] == 0U) && (can1.raised[IRQ_SCE] == 0U));
			/* its handler runs: not again; it has ended and the cause is still there: again */
			can1.active[line] = TRUE;
			(void)tick(&can1);
			TEST_CHECK(can1.raised[line] == 1U);
			can1.active[line] = FALSE;
			(void)tick(&can1);
			TEST_CHECK(can1.raised[line] == 2U);
			can1.active[line] = TRUE;
			wr(&can1, (fifo == 0U) ? RF0R : RF1R, 0x38U);
			can1.active[line] = FALSE;
			TEST_CHECK(tick(&can1).contract == ATHRILL_DEVICE_TICK_DEADLINE);
			TEST_CHECK(can1.raised[line] == 2U);
			end(&can1);
		}
	}
}

/* Figure 497: which numbers the filters have */
static void test_filter_numbers(void)
{
#define ID16(id) ((uint32)(id) << 5)
#define TWO16(a, b) (ID16(a) | (ID16(b) << 16))
#define MASK16(id) (ID16(id) | 0xFFFF0000U)
	make(&can1, CAN1, 0U);
	start(&can1, 0U, 0U);
	/* FIFO 0 */
	bank(&can1, 0U, TRUE, TRUE, 0U, TRUE, STANDARD(0x100U), STANDARD(0x101U));
	bank(&can1, 1U, TRUE, FALSE, 0U, TRUE, STANDARD(0x102U), 0xFFFFFFFFU);
	bank(&can1, 3U, FALSE, TRUE, 0U, TRUE, TWO16(0x103U, 0x104U), TWO16(0x105U, 0x106U));
	bank(&can1, 5U, TRUE, TRUE, 0U, FALSE, STANDARD(0x107U), STANDARD(0x108U));
	bank(&can1, 6U, FALSE, FALSE, 0U, TRUE, MASK16(0x109U), MASK16(0x10AU));
	bank(&can1, 9U, TRUE, TRUE, 0U, TRUE, STANDARD(0x10BU), STANDARD(0x10CU));
	bank(&can1, 13U, TRUE, FALSE, 0U, TRUE, STANDARD(0x10DU), 0xFFFFFFFFU);
	/* FIFO 1 */
	bank(&can1, 2U, FALSE, FALSE, 1U, TRUE, MASK16(0x200U), MASK16(0x201U));
	bank(&can1, 4U, TRUE, TRUE, 1U, TRUE, STANDARD(0x202U), STANDARD(0x203U));
	bank(&can1, 7U, FALSE, FALSE, 1U, FALSE, MASK16(0x204U), MASK16(0x205U));
	bank(&can1, 8U, FALSE, FALSE, 1U, TRUE, MASK16(0x206U), MASK16(0x207U));
	bank(&can1, 10U, FALSE, TRUE, 1U, FALSE, TWO16(0x208U, 0x209U), TWO16(0x20AU, 0x20BU));
	bank(&can1, 11U, TRUE, TRUE, 1U, TRUE, STANDARD(0x20CU), STANDARD(0x20DU));
	bank(&can1, 12U, TRUE, FALSE, 1U, TRUE, STANDARD(0x20EU), 0xFFFFFFFFU);
	TEST_CHECK(match_of(&can1, STANDARD(0x100U), 0U) == -1);	/* FINIT: no reception [40.4.1] */
	filters_on(&can1, 14U);
	{
		int n;
		for (n = 0; n <= 13; n++) {
			TEST_CHECK(match_of(&can1, STANDARD(0x100U + (uint32)n), 0U) == (((n == 7) || (n == 8)) ? -1 : n));
		}
		for (n = 0; n <= 14; n++) {
			std_bool off = (n == 4) || (n == 5) || ((n >= 8) && (n <= 11));
			TEST_CHECK(match_of(&can1, STANDARD(0x200U + (uint32)n), 1U) == (off ? -1 : n));
		}
	}
	TEST_CHECK(match_of(&can1, STANDARD(0x100U) | REMOTE, 0U) == -1);	/* a list compares RTR and IDE too */
	TEST_CHECK(match_of(&can1, EXTENDED(0x100U << 18), 0U) == -1);
	end(&can1);
}

static void test_filter_priority(void)
{
	const uint32 id = STANDARD(0x155U);

	make(&can1, CAN1, 0U);
	start(&can1, 0U, 0U);
	/* the best is the last: each takes the frame from those before it */
	bank(&can1, 0U, FALSE, FALSE, 0U, TRUE, 0U, 0U);			/* 0, 1 */
	filters_on(&can1, 14U);
	TEST_CHECK(match_of(&can1, id, 0U) == 0);
	bank(&can1, 1U, FALSE, TRUE, 0U, TRUE, 0U, TWO16(0U, 0x155U));		/* 2 to 5 */
	filters_on(&can1, 14U);
	TEST_CHECK(match_of(&can1, id, 0U) == 5);
	bank(&can1, 2U, TRUE, FALSE, 0U, TRUE, 0U, 0U);				/* 6 */
	filters_on(&can1, 14U);
	TEST_CHECK(match_of(&can1, id, 0U) == 6);
	bank(&can1, 3U, TRUE, TRUE, 0U, TRUE, id, id);				/* 7, 8 */
	bank(&can1, 4U, TRUE, TRUE, 1U, TRUE, id, id);
	filters_on(&can1, 14U);
	TEST_CHECK(match_of(&can1, id, 0U) == 7);
	end(&can1);

	/* an extended identifier in both scales; 16 bits see EXID[17:15] only */
	make(&can1, CAN1, 0U);
	start(&can1, 0U, 0U);
	bank(&can1, 0U, FALSE, TRUE, 0U, TRUE, ID16(0x7ABU) | 8U | 5U, 0U);	/* EXID[17:15] = 5 */
	filters_on(&can1, 14U);
	TEST_CHECK(match_of(&can1, EXTENDED((0x7ABU << 18) | (5U << 15) | 0x1234U), 0U) == 0);
	TEST_CHECK(match_of(&can1, EXTENDED((0x7ABU << 18) | (4U << 15) | 0x1234U), 0U) == -1);
	TEST_CHECK(match_of(&can1, EXTENDED((0x7ABU << 18) | (5U << 15)) | REMOTE, 0U) == -1);
	bank(&can1, 0U, TRUE, FALSE, 0U, TRUE, EXTENDED(0x1234500U), EXTENDED(0x1FFFFF00U));
	filters_on(&can1, 14U);
	TEST_CHECK(match_of(&can1, EXTENDED(0x12345FFU), 0U) == 0);
	TEST_CHECK(match_of(&can1, EXTENDED(0x12346FFU), 0U) == -1);
	end(&can1);
}

/* CAN2 uses the banks of CAN1 from CAN2SB on [40.9.4]. */
static void test_shared_filters(void)
{
	make(&can1, CAN1, 0U);
	make(&can2, CAN2, (uint32)CAN1);
	start(&can1, 0U, 0U);
	start(&can2, 0U, 0U);
	bank(&can1, 9U, TRUE, FALSE, 0U, TRUE, 0U, 0U);
	bank(&can1, 10U, TRUE, TRUE, 0U, TRUE, STANDARD(1U), STANDARD(2U));
	bank(&can1, 27U, TRUE, FALSE, 1U, TRUE, STANDARD(3U), 0xFFFFFFFFU);
	TEST_CHECK(match_of(&can2, STANDARD(2U), 0U) == -1);		/* FINIT of CAN1 */
	filters_on(&can1, 10U);
	TEST_CHECK(match_of(&can2, STANDARD(2U), 0U) == 1);
	TEST_CHECK(match_of(&can2, STANDARD(3U), 1U) >= 0);
	TEST_CHECK(match_of(&can2, STANDARD(4U), 0U) == -1);
	TEST_CHECK(match_of(&can1, STANDARD(2U), 0U) == 18);		/* banks 0 to 8 count two each */
	wr(&can1, FA1R, 1U << 9);					/* what CAN1 has now */
	TEST_CHECK(match_of(&can2, STANDARD(2U), 0U) == -1);
	wr(&can1, FMR, 0U);						/* all banks for one */
	TEST_CHECK((match_of(&can2, STANDARD(2U), 0U) >= 0) && (match_of(&can1, STANDARD(2U), 0U) >= 0));

	/* CAN2 has no filter registers of its own */
	wr(&can2, FMR, 0x3F01U);
	TEST_CHECK((rd(&can2, FMR) == 0U) && (rd(&can1, FMR) == 0x2A1C0000U));

	memory_fails = TRUE;
	TEST_CHECK(match_of(&can2, STANDARD(2U), 0U) == -1);
	memory_fails = FALSE;
	end(&can2);
	end(&can1);
}

/* ---- transmission [40.7.1] ---- */

static void put(Can *can, uint32 mailbox, uint32 identifier, uint32 length)
{
	wr(can, TDT0R + (16U * mailbox), length);
	wr(can, TDT0R + 4U + (16U * mailbox), 0x44332211U);
	wr(can, TDT0R + 8U + (16U * mailbox), 0x88776655U);
	wr(can, TI0R + (16U * mailbox), identifier | 1U);
}
static void answer(Can *can, uint64 request, AthrillDeviceBusEventKind kind)
{
	can->listener->send_event(can->instance, now, request, kind);
}
/* What a mailbox tells in TSR */
static uint32 result(Can *can, uint32 mailbox) { return (rd(can, TSR) >> (8U * mailbox)) & 0xFFU; }
static std_bool is_empty(Can *can, uint32 mailbox) { return (rd(can, TSR) & TME(mailbox)) != 0U; }

static void test_send(void)
{
	make(&can1, CAN1, 0U);
	start(&can1, 0U, 0U);
	wr(&can1, IER, 1U);
	wr(&can1, ESR, 0x70U);
	put(&can1, 0U, STANDARD(0x123U), 5U);
	TEST_CHECK((can1.submitted == 1U) && (can1.frame[0].as.can.id == 0x123U) && (can1.frame[0].size == 5U));
	TEST_CHECK(!can1.frame[0].as.can.extended && !can1.frame[0].as.can.remote && !can1.frame[0].as.can.fd);
	TEST_CHECK(!can1.frame[0].as.can.single_shot);
	TEST_CHECK(memcmp(can1.data[0], "\x11\x22\x33\x44\x55", 5U) == 0);
	/* 47 bits without the data, and the stuff bits */
	TEST_CHECK((can1.clocks[0] % BIT_1M == 0U) && (can1.clocks[0] >= 87U * BIT_1M) && (can1.clocks[0] < 105U * BIT_1M));
	put(&can1, 1U, EXTENDED(0x1ABCDEF5U), 15U);				/* a code over 8 is 8 bytes */
	put(&can1, 2U, EXTENDED(0x1ABCDEF5U) | REMOTE, 3U);
	TEST_CHECK((can1.submitted == 3U) && can1.frame[1].as.can.extended && (can1.frame[1].as.can.id == 0x1ABCDEF5U));
	TEST_CHECK((can1.frame[1].size == 8U) && (memcmp(can1.data[1], "\x11\x22\x33\x44\x55\x66\x77\x88", 8U) == 0));
	TEST_CHECK(can1.frame[2].as.can.remote && (can1.frame[2].size == 0U) && (can1.frame[2].as.can.length == 3U));
	TEST_CHECK(rd(&can1, TSR) == (LOW(2U) | CODE(2U)));

	answer(&can1, 1U, ATHRILL_DEVICE_BUS_STARTED);
	TEST_CHECK(!is_empty(&can1, 0U) && (can1.raised[IRQ_TX] == 0U));
	answer(&can1, 99U, ATHRILL_DEVICE_BUS_SENT);				/* not a request of this life */
	TEST_CHECK(!is_empty(&can1, 0U));
	answer(&can1, 1U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(is_empty(&can1, 0U) && (result(&can1, 0U) == (RQCP | TXOK)) && (can1.raised[IRQ_TX] == 1U));
	TEST_CHECK((rd(&can1, ESR) == 0U) && (rd(&can1, TI0R) == STANDARD(0x123U)));
	wr(&can1, TSR, RQCP);
	TEST_CHECK((result(&can1, 0U) == 0U) && (tick(&can1).contract == ATHRILL_DEVICE_TICK_DEADLINE));

	/* it lost: it stays on the bus */
	answer(&can1, 2U, ATHRILL_DEVICE_BUS_ARBITRATION_LOST);
	TEST_CHECK(!is_empty(&can1, 1U) && (can1.submitted == 3U));
	/* nobody acknowledged: again */
	answer(&can1, 2U, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
	TEST_CHECK(!is_empty(&can1, 1U) && (result(&can1, 1U) == 0U) && (can1.submitted == 4U));
	TEST_CHECK((can1.frame[3].as.can.id == 0x1ABCDEF5U) && (rd(&can1, ESR) == ((8U << 16) | 0x30U)));
	answer(&can1, 4U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((result(&can1, 1U) == (RQCP | TXOK)) && (rd(&can1, ESR) == (7U << 16)));
	end(&can1);
}

static void test_abort(void)
{
	make(&can1, CAN1, 0U);
	start(&can1, 0U, 0U);
	put(&can1, 0U, STANDARD(1U), 0U);
	put(&can1, 1U, STANDARD(2U), 0U);
	put(&can1, 2U, STANDARD(3U), 0U);
	/* waiting: over when the bus has answered */
	wr(&can1, TSR, ABRQ(1U));
	wr(&can1, TSR, ABRQ(1U));
	TEST_CHECK((can1.cancels == 1U) && (can1.cancelled == 2U) && !is_empty(&can1, 1U) && (result(&can1, 1U) == 0x80U));
	answer(&can1, 2U, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK(is_empty(&can1, 1U) && (result(&can1, 1U) == RQCP));
	/* on the line: sent all the same, or failed and not tried again */
	wr(&can1, TSR, ABRQ(0U));
	answer(&can1, 1U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(result(&can1, 0U) == (RQCP | TXOK));
	wr(&can1, TSR, ABRQ(2U));
	answer(&can1, 3U, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
	TEST_CHECK(is_empty(&can1, 2U) && (result(&can1, 2U) == (RQCP | TERR)) && (can1.submitted == 3U));
	end(&can1);
}

static void test_single_shot(void)
{
	make(&can1, CAN1, 0U);
	start(&can1, NART, 0U);
	put(&can1, 0U, STANDARD(1U), 0U);
	TEST_CHECK(can1.frame[0].as.can.single_shot);
	answer(&can1, 1U, ATHRILL_DEVICE_BUS_ARBITRATION_LOST);
	TEST_CHECK(is_empty(&can1, 0U) && (result(&can1, 0U) == (RQCP | ALST)) && (rd(&can1, ESR) == 0U));
	put(&can1, 0U, STANDARD(1U), 0U);
	answer(&can1, 2U, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
	TEST_CHECK(is_empty(&can1, 0U) && (result(&can1, 0U) == (RQCP | TERR)) && (can1.submitted == 2U));
	end(&can1);
}

static void test_equal_identifiers(void)
{
	make(&can1, CAN1, 0U);
	start(&can1, 0U, 0U);
	put(&can1, 1U, STANDARD(5U), 1U);
	put(&can1, 2U, STANDARD(5U), 2U);				/* waits for mailbox 1 */
	TEST_CHECK((can1.submitted == 1U) && (rd(&can1, TSR) == (LOW(2U) | TME(0U))));
	put(&can1, 0U, STANDARD(5U), 3U);				/* goes before both */
	TEST_CHECK((can1.submitted == 1U) && (can1.cancels == 1U) && (can1.cancelled == 1U));
	answer(&can1, 1U, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK((can1.submitted == 2U) && (can1.frame[1].size == 3U) && !is_empty(&can1, 1U) && (result(&can1, 1U) == 0U));
	answer(&can1, 2U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((can1.submitted == 3U) && (can1.frame[2].size == 1U));
	answer(&can1, 3U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((can1.submitted == 4U) && (can1.frame[3].size == 2U));
	end(&can1);
}

static void test_request_order(void)
{
	make(&can1, CAN1, 0U);
	start(&can1, TXFP, 0U);
	put(&can1, 2U, STANDARD(7U), 0U);
	put(&can1, 0U, STANDARD(1U), 0U);
	put(&can1, 1U, STANDARD(0U), 0U);
	TEST_CHECK((can1.submitted == 1U) && (can1.frame[0].as.can.id == 7U));
	TEST_CHECK(rd(&can1, TSR) == (LOW(1U) | CODE(1U)));		/* the newest is the last */
	answer(&can1, 1U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((can1.submitted == 2U) && (can1.frame[1].as.can.id == 1U));
	answer(&can1, 2U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((can1.submitted == 3U) && (can1.frame[2].as.can.id == 0U));
	TEST_CHECK((rd(&can1, TSR) >> 29) == 0U);			/* LOW: more than one */
	end(&can1);
	/* by identifier: the arbitration field, not the number */
	make(&can1, CAN1, 0U);
	start(&can1, 0U, 0U);
	put(&can1, 0U, EXTENDED(5U << 18), 0U);
	put(&can1, 1U, STANDARD(6U), 0U);
	put(&can1, 2U, STANDARD(5U), 0U);
	TEST_CHECK((can1.submitted == 3U) && (rd(&can1, TSR) == (LOW(1U) | CODE(1U))));
	end(&can1);
}

/* No bus: a controller alone on its line. Its frames end by the clock, and nobody acknowledges. */
static void test_alone(void)
{
	uint64 frame;
	uint32 i;

	with_bus = FALSE;
	make(&can1, CAN1, 0U);
	start(&can1, 0U, 0U);
	wr(&can1, IER, (1U << 8) | (1U << 9) | (1U << 15));		/* EWGIE, EPVIE, ERRIE */
	put(&can1, 1U, STANDARD(2U), 0U);
	put(&can1, 0U, STANDARD(1U), 0U);
	frame = tick(&can1).next_event_interval;
	TEST_CHECK((frame % BIT_1M == 0U) && (frame >= 47U * BIT_1M) && (frame < 57U * BIT_1M));
	for (i = 1U; i <= 16U; i++) {
		if (i == 1U) {
			now += frame;		/* that of mailbox 1, which began first */
		} else {
			now += tick(&can1).next_event_interval;
		}
		TEST_CHECK(TEC(rd(&can1, ESR)) == 8U * i);
		TEST_CHECK((rd(&can1, ESR) & 0xFFU) == (0x30U | ((i >= 12U) ? 1U : 0U) | ((i >= 16U) ? 2U : 0U)));
		(void)tick(&can1);
		TEST_CHECK(((rd(&can1, MSR) & 4U) != 0U) == ((i == 12U) || (i == 16U)));	/* ERRI */
		TEST_CHECK((can1.raised[IRQ_SCE] != 0U) == (i >= 12U));
		wr(&can1, MSR, 4U);
	}
	/* error passive: nothing changes any more, so no events */
	TEST_CHECK(tick(&can1).next_event_interval == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(!is_empty(&can1, 0U) && !is_empty(&can1, 1U));
	now += 1000000U;
	TEST_CHECK((TEC(rd(&can1, ESR)) == 128U) && (tick(&can1).contract == ATHRILL_DEVICE_TICK_DEADLINE));
	/* the software clears LEC, and the next attempt sets it again */
	wr(&can1, ESR, 0U);
	TEST_CHECK((rd(&can1, ESR) & 0x70U) == 0U);
	now += tick(&can1).next_event_interval;
	TEST_CHECK((rd(&can1, ESR) == ((128U << 16) | 0x33U)) && (tick(&can1).next_event_interval == ATHRILL_DEVICE_NO_EVENT));
	/* the same for the interrupt of LEC */
	wr(&can1, IER, (1U << 11) | (1U << 15));
	now += tick(&can1).next_event_interval;
	TEST_CHECK((rd(&can1, MSR) & 4U) != 0U);
	TEST_CHECK(tick(&can1).next_event_interval == ATHRILL_DEVICE_NO_EVENT);
	wr(&can1, IER, 0U);
	wr(&can1, MSR, 4U);
	/* an abort between the attempts is over at once, during a frame at its end */
	wr(&can1, TSR, ABRQ(0U));
	TEST_CHECK(is_empty(&can1, 0U) && (result(&can1, 0U) == RQCP));
	wr(&can1, ESR, 0U);
	wr(&can1, TSR, ABRQ(1U));
	TEST_CHECK(!is_empty(&can1, 1U));
	now += tick(&can1).next_event_interval;
	TEST_CHECK(is_empty(&can1, 1U) && (result(&can1, 1U) == (RQCP | TERR)));
	TEST_CHECK((can1.submitted == 0U) && (can1.cancels == 0U));
	end(&can1);

	/* The registers do not depend on how often the runtime ticks. */
	make(&can1, CAN1, 0U);
	start(&can1, 0U, 0U);
	put(&can1, 0U, STANDARD(1U), 0U);
	now += (3U * frame) + (frame / 2U);
	TEST_CHECK(TEC(rd(&can1, ESR)) == 24U);
	/* initialization waits for the end of the frame, and the request stays */
	wr(&can1, MCR, 1U);
	TEST_CHECK((rd(&can1, MSR) & INAK) == 0U);
	now += tick(&can1).next_event_interval;
	TEST_CHECK(((rd(&can1, MSR) & INAK) != 0U) && !is_empty(&can1, 0U) && (TEC(rd(&can1, ESR)) == 32U));
	TEST_CHECK(tick(&can1).next_event_interval == ATHRILL_DEVICE_NO_EVENT);
	end(&can1);

	/* single shot, also when error passive */
	make(&can1, CAN1, 0U);
	start(&can1, NART, 0U);
	for (i = 1U; i <= 20U; i++) {
		put(&can1, 0U, STANDARD(1U), 0U);
		now += tick(&can1).next_event_interval;
		TEST_CHECK(is_empty(&can1, 0U) && (result(&can1, 0U) == (RQCP | TERR)));
		TEST_CHECK(TEC(rd(&can1, ESR)) == ((i < 16U) ? (8U * i) : 128U));
	}
	end(&can1);
	with_bus = TRUE;
}

/* On a bus somebody may come: it goes on. */
static void test_passive_on_bus(void)
{
	uint32 i;

	make(&can1, CAN1, 0U);
	start(&can1, 0U, 0U);
	put(&can1, 0U, STANDARD(1U), 0U);
	for (i = 1U; i <= 20U; i++) {
		answer(&can1, i, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
		TEST_CHECK(can1.submitted == i + 1U);
	}
	TEST_CHECK(rd(&can1, ESR) == ((128U << 16) | 0x33U));
	answer(&can1, 21U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((rd(&can1, ESR) == ((127U << 16) | 1U)) && (result(&can1, 0U) == (RQCP | TXOK)));
	end(&can1);
}

static void test_test_modes(void)
{
	/* silent: nothing can be sent [40.5.1] */
	make(&can1, CAN1, 0U);
	start(&can1, 0U, SILM);
	put(&can1, 0U, STANDARD(1U), 0U);
	TEST_CHECK((can1.submitted == 0U) && !is_empty(&can1, 0U));
	TEST_CHECK(tick(&can1).next_event_interval == ATHRILL_DEVICE_NO_EVENT);
	end(&can1);

	/* loopback: on the bus, and received by itself, without an acknowledge [40.5.2] */
	make(&can1, CAN1, 0U);
	bank(&can1, 0U, TRUE, FALSE, 0U, TRUE, 0U, 0U);
	filters_on(&can1, 14U);
	start(&can1, 0U, LBKM);
	put(&can1, 0U, EXTENDED(0x12345U), 6U);
	TEST_CHECK(can1.submitted == 1U);
	answer(&can1, 1U, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
	TEST_CHECK((result(&can1, 0U) == (RQCP | TXOK)) && (rd(&can1, ESR) == 0U) && (rd(&can1, RF0R) == 1U));
	TEST_CHECK((rd(&can1, RI0R) == EXTENDED(0x12345U)) && (rd(&can1, RI0R + 4U) == 6U));
	TEST_CHECK((rd(&can1, RI0R + 8U) == 0x44332211U) && (rd(&can1, RI0R + 12U) == 0x6655U));
	end(&can1);

	/* both: not on the bus [40.5.3] */
	make(&can1, CAN1, 0U);
	bank(&can1, 0U, TRUE, FALSE, 0U, TRUE, 0U, 0U);
	filters_on(&can1, 14U);
	start(&can1, 0U, LBKM | SILM);
	put(&can1, 0U, STANDARD(1U), 0U);
	now += tick(&can1).next_event_interval;
	TEST_CHECK((result(&can1, 0U) == (RQCP | TXOK)) && (rd(&can1, RF0R) == 1U) && (can1.submitted == 0U));
	end(&can1);
}

static void test_leave_normal_mode(void)
{
	make(&can1, CAN1, 0U);
	start(&can1, 0U, 0U);
	put(&can1, 0U, STANDARD(1U), 0U);
	put(&can1, 1U, STANDARD(2U), 0U);
	wr(&can1, MCR, 1U);
	wr(&can1, MCR, 1U);
	TEST_CHECK((can1.cancels == 2U) && ((rd(&can1, MSR) & INAK) == 0U));
	/* a request that comes now is not booked, so its abort is over at once */
	put(&can1, 2U, STANDARD(3U), 0U);
	TEST_CHECK(can1.submitted == 2U);
	wr(&can1, TSR, ABRQ(2U));
	TEST_CHECK(is_empty(&can1, 2U) && (can1.cancels == 2U));
	answer(&can1, 1U, ATHRILL_DEVICE_BUS_SENT);			/* it was on the line */
	TEST_CHECK(((rd(&can1, MSR) & INAK) == 0U) && (result(&can1, 0U) == (RQCP | TXOK)));
	answer(&can1, 2U, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK(((rd(&can1, MSR) & INAK) != 0U) && !is_empty(&can1, 1U) && (result(&can1, 1U) == 0U));
	TEST_CHECK(can1.bus_state == 0U);
	/* it goes when the controller takes part again, not before */
	wr(&can1, MCR, 0U);
	TEST_CHECK(can1.submitted == 2U);
	now += 11U * BIT_1M;
	(void)tick(&can1);
	TEST_CHECK((can1.submitted == 3U) && (can1.frame[2].as.can.id == 2U));
	/* the software reset does not wait, and an answer to the old request changes nothing */
	wr(&can1, MCR, 0x8000U);
	TEST_CHECK(((rd(&can1, MSR) & 3U) == SLAK) && (can1.cancelled == 3U));
	answer(&can1, 3U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(!is_empty(&can1, 1U));
	end(&can1);
}

int main(void)
{
	with_bus = TRUE;
	test_reset_values();
	test_modes();
	test_wake_up();
	test_master_reset();
	test_mailboxes();
	test_filter_registers();
	test_fifo(0U);
	test_fifo(8U);
	test_join_during_a_frame();
	test_receive_interrupts();
	test_filter_numbers();
	test_filter_priority();
	test_shared_filters();
	test_send();
	test_abort();
	test_single_shot();
	test_equal_identifiers();
	test_request_order();
	test_alone();
	test_passive_on_bus();
	test_test_modes();
	test_leave_normal_mode();
	/* without a bus: the same registers, and no call to it */
	with_bus = FALSE;
	make(&can1, CAN1, 0U);
	start(&can1, 0U, 0U);
	TEST_CHECK(can1.bus_state == 0U);
	end(&can1);
	return 0;
}
