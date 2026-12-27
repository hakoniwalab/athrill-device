/*
 * The FDCAN model (src/models/stm32_fdcan.c): registers, modes, filters, FIFOs, transmission, errors and interrupts.
 * The bus is made by the test; test_stm32_fdcan_bus.cpp has the real one. Expected values are from RM0433 Rev 9,
 * chapter 56. SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <string.h>

#define FDCAN1 0x4000A000ULL
#define RAM 0x4000AC00ULL
#define RAM_BYTES 0x2800U
#define DBTP 0x0CU
#define TEST 0x10U
#define CCCR 0x18U
#define NBTP 0x1CU
#define TSCC 0x20U
#define TSCV 0x24U
#define TOCV 0x2CU
#define ECR 0x40U
#define PSR 0x44U
#define IR 0x50U
#define IE 0x54U
#define ILS 0x58U
#define ILE 0x5CU
#define GFC 0x80U
#define SIDFC 0x84U
#define XIDFC 0x88U
#define XIDAM 0x90U
#define HPMS 0x94U
#define NDAT1 0x98U
#define NDAT2 0x9CU
#define RXFC(n) (0xA0U + (16U * (n)))
#define RXFS(n) (0xA4U + (16U * (n)))
#define RXFA(n) (0xA8U + (16U * (n)))
#define RXBC 0xACU
#define RXESC 0xBCU
#define TXBC 0xC0U
#define TXFQS 0xC4U
#define TXESC 0xC8U
#define TXBRP 0xCCU
#define TXBAR 0xD0U
#define TXBCR 0xD4U
#define TXBTO 0xD8U
#define TXBCF 0xDCU
#define TXBTIE 0xE0U
#define TXBCIE 0xE4U
#define TXEFC 0xF0U
#define TXEFS 0xF4U
#define TXEFA 0xF8U

#define INIT 0x01U
#define CCE 0x02U
#define ASM 0x04U
#define CSA 0x08U
#define CSR 0x10U
#define MON 0x20U
#define DAR 0x40U
#define TESTM 0x80U
#define FDOE 0x100U
#define BRSE 0x200U
#define TXP 0x4000U
#define LBCK 0x10U
#define RECEIVE ATHRILL_DEVICE_BUS_CAN_RECEIVE
#define ACKNOWLEDGE ATHRILL_DEVICE_BUS_CAN_ACKNOWLEDGE
#define XTD (1U << 30)
#define RTR (1U << 29)
#define STANDARD(id) ((uint32)(id) << 18)
#define EFC (1U << 23)
#define FDF (1U << 21)
#define BRS (1U << 20)
#define DLC(n) ((uint32)(n) << 16)
#define ANMF (1U << 31)

/* The sections of the RAM in bytes from its beginning, as start addresses: they are words from bit 2 on. */
#define AT_STANDARD 0x000U
#define AT_EXTENDED 0x100U
#define AT_FIFO0 0x400U
#define AT_FIFO1 0x800U
#define AT_BUFFERS 0xC00U
#define AT_EVENTS 0x1800U
#define AT_TX 0x1A00U
/* 1 Mbit/s from 16 MHz: 1 + 11 + 4 quanta. The machine has 480 MHz. */
#define NBTP_1M ((10U << 8) | 3U)
#define BIT 480U
#define SYNC (11U * BIT)

typedef struct {
	void *instance;
	uint32 raised[2];
	std_bool active[2];
	const AthrillDeviceBusListenerOps *listener;
	uint32 bus_state;
	uint32 submitted;	/* also the number of the last request */
	AthrillDeviceBusFrame frame[64];
	uint8_t data[64][64];
	uint64 clocks[64];
	uint64 from[64];
	uint64 cancelled[64];
	uint32 cancels;
} Can;

static const AthrillDeviceModelOps *const model = &athrill_device_stm32_fdcan_model;
static Can can;
static uint64 now;
static uint8_t ram[RAM_BYTES];
static std_bool with_bus, ram_fails;
static uint32 kernel_hz;

/* ---- the target, the node and the resources ---- */

static uint64 time_frequency_hz(void *target) { (void)target; return 480000000U; }
static uint64 time_now(void *target) { (void)target; return now; }
static sint32 irq_set(void *target, AthrillDeviceIrqLine line, std_bool on)
{
	(void)target;
	can.raised[line.value] += on ? 1U : 0U;
	return 0;
}
static std_bool irq_is_active(void *target, AthrillDeviceIrqLine line) { (void)target; return can.active[line.value]; }
static sint32 memory_read(void *target, uint64 address, void *data, uint32 size)
{
	(void)target;
	if (ram_fails || (address < RAM) || ((address + size) > (RAM + RAM_BYTES))) {
		return -1;
	}
	memcpy(data, &ram[address - RAM], size);
	return 0;
}
static sint32 memory_write(void *target, uint64 address, const void *data, uint32 size)
{
	(void)target;
	if (ram_fails || (address < RAM) || ((address + size) > (RAM + RAM_BYTES))) {
		return -1;
	}
	memcpy(&ram[address - RAM], data, size);
	return 0;
}
static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	(void)c;
	(void)index;
	*value = (uint32)RAM;
	return (strcmp(name, "message-ram-reg") == 0) ? 0 : -1;
}
static sint32 no_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	(void)c;
	(void)name;
	(void)index;
	(void)value;
	return -1;
}
static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)c;
	(void)index;
	*address = FDCAN1;
	*size = 0x400U;
	return 0;
}
static sint32 get_interrupt(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)c;
	TEST_CHECK(strcmp(name, (index == 0U) ? "int0" : "int1") == 0);
	line->value = index;
	return 0;
}
static sint32 get_fixed_clock(void *c, uint32 index, uint64 *hz)
{
	(void)c;
	*hz = kernel_hz;
	return ((index == 0U) && (kernel_hz != 0U)) ? 0 : -1;
}
static void request_tick(void *c) { (void)c; }
static sint32 bus_connect(void *c, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *listener, void *instance)
{
	(void)c;
	(void)instance;
	TEST_CHECK(kind == ATHRILL_DEVICE_BUS_CAN);
	can.listener = listener;
	return with_bus ? 1 : 0;
}
static uint64 bus_submit(void *c, uint64 from, uint64 clocks, const AthrillDeviceBusFrame *frame)
{
	const uint32 i = ++can.submitted;

	(void)c;
	TEST_CHECK(with_bus && (i < 64U));
	can.frame[i] = *frame;
	memcpy(can.data[i], frame->data, frame->size);
	can.from[i] = from;
	can.clocks[i] = clocks;
	return i;
}
static void bus_set_state(void *c, uint32 state) { (void)c; can.bus_state = state; }
static void bus_cancel(void *c, uint64 request) { (void)c; can.cancelled[can.cancels++] = request; }

static AthrillDeviceTargetOps target_ops;
static AthrillDeviceNodeOps node_ops;
static AthrillDeviceResourceOps resources;

static void make(void)
{
	AthrillDeviceNode node = { .path = "/can", .ops = &node_ops };
	const AthrillDeviceCreateArgs create = { &target_ops, NULL, &node };
	const AthrillDeviceConnectArgs connect = { &resources, NULL };

	if (can.instance != NULL) {
		model->destroy(can.instance);
	}
	memset(&can, 0, sizeof(can));
	memset(ram, 0, sizeof(ram));
	ram_fails = FALSE;
	now = 0U;
	TEST_CHECK(model->create(&create, &can.instance) == 0);
	TEST_CHECK((model->connect(can.instance, &connect) == 0) && (model->reset(can.instance) == 0));
}

static uint32 rd(uint32 offset)
{
	uint64 value;

	TEST_CHECK(model->mmio->read(can.instance, FDCAN1 + offset, 4U, &value) == 0);
	return (uint32)value;
}
static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(can.instance, FDCAN1 + offset, 4U, value) == 0);
}
static uint32 ram_word(uint32 at)
{
	uint32 value;

	memcpy(&value, &ram[at], 4U);
	return value;
}
static void put_word(uint32 at, uint32 value) { memcpy(&ram[at], &value, 4U); }
static uint64 tick(std_bool *skips)
{
	AthrillDeviceTickResult result;

	memset(&result, 0, sizeof(result));
	result.next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	TEST_CHECK(model->tick(can.instance, now, &result) == 0);
	if (skips != NULL) {
		*skips = result.contract == ATHRILL_DEVICE_TICK_DEADLINE;
	}
	return result.next_event_interval;
}

/* Configuration: opened, then the caller writes the registers it wants, then go(). */
static void configure(std_bool bus)
{
	with_bus = bus;
	make();
	wr(CCCR, INIT);
	wr(CCCR, INIT | CCE);
	wr(NBTP, NBTP_1M);
	wr(SIDFC, AT_STANDARD);
	wr(XIDFC, AT_EXTENDED);
	wr(RXFC(0), (3U << 16) | AT_FIFO0);
	wr(RXFC(1), (3U << 16) | AT_FIFO1);
	wr(RXBC, AT_BUFFERS);
	wr(TXEFC, (2U << 16) | AT_EVENTS);
	wr(TXBC, (4U << 24) | (2U << 16) | AT_TX);	/* 2 dedicated buffers and a FIFO of 4 */
	wr(TXBTIE, 0xFFFFFFFFU);
	wr(TXBCIE, 0xFFFFFFFFU);
}
static void go(uint32 cccr)
{
	wr(CCCR, INIT | CCE | cccr);
	wr(CCCR, cccr);
	now += SYNC;
	(void)tick(NULL);
}
static void restart_with(uint32 offset, uint32 value, uint32 cccr)
{
	wr(CCCR, INIT);
	wr(CCCR, INIT | CCE);
	wr(offset, value);
	go(cccr);
}

static AthrillDeviceBusFrame frame_of(uint32 id, std_bool extended, const void *data, uint32 size)
{
	AthrillDeviceBusFrame frame;

	memset(&frame, 0, sizeof(frame));
	frame.as.can.id = id;
	frame.as.can.extended = extended ? 1U : 0U;
	frame.as.can.length = 0U;			/* only of a remote frame (athrill_device_bus.h) */
	frame.data = data;
	frame.size = size;
	return frame;
}
static void receive(const AthrillDeviceBusFrame *frame)
{
	now += 1000U * BIT;
	can.listener->received(can.instance, now, frame);
}
static void receive_id(uint32 id, std_bool extended)
{
	const uint8_t data[4] = { 0x11, 0x22, 0x33, 0x44 };
	const AthrillDeviceBusFrame frame = frame_of(id, extended, data, 4U);

	receive(&frame);
}
static void answer(uint32 request, AthrillDeviceBusEventKind event)
{
	now += 200U * BIT;
	can.listener->send_event(can.instance, now, request, event);
}
/* An element with elements of 8 bytes */
static void write_tx(uint32 buffer, uint32 head, uint32 second)
{
	const uint32 at = AT_TX + (16U * buffer);

	put_word(at, head);
	put_word(at + 4U, second);
	put_word(at + 8U, 0x03020100U + buffer);
	put_word(at + 12U, 0x07060504U);
}
static void send(uint32 buffer, uint32 head, uint32 second)
{
	write_tx(buffer, head, second);
	wr(TXBAR, 1U << buffer);
}

/* ---- cases ---- */

static void test_reset(void)
{
	static const uint32 values[][2] = {
		{ 0x00U, 0x32141218U }, { 0x04U, 0x87654321U }, { DBTP, 0x00000A33U }, { TEST, 0x80U }, { 0x14U, 0U },
		{ CCCR, 1U }, { NBTP, 0x06000A03U }, { TSCC, 0U }, { TSCV, 0U }, { 0x28U, 0xFFFF0000U }, { TOCV, 0xFFFFU },
		{ ECR, 0U }, { PSR, 0x707U }, { 0x48U, 0U }, { IR, 0U }, { IE, 0U }, { ILS, 0U }, { ILE, 0U }, { GFC, 0U },
		{ SIDFC, 0U }, { XIDFC, 0U }, { XIDAM, 0x1FFFFFFFU }, { HPMS, 0U }, { NDAT1, 0U }, { NDAT2, 0U },
		{ RXFC(0), 0U }, { RXFS(0), 0U }, { RXFA(0), 0U }, { RXBC, 0U }, { RXFC(1), 0U }, { RXFS(1), 0U },
		{ RXFA(1), 0U }, { RXESC, 0U }, { TXBC, 0U }, { TXFQS, 0U }, { TXESC, 0U }, { TXBRP, 0U }, { TXBAR, 0U },
		{ TXBCR, 0U }, { TXBTO, 0U }, { TXBCF, 0U }, { TXBTIE, 0U }, { TXBCIE, 0U }, { TXEFC, 0U }, { TXEFS, 0U },
		{ TXEFA, 0U } };
	uint64 value;
	uint32 i, round;

	with_bus = TRUE;
	make();
	for (round = 0U; round < 2U; round++) {
		for (i = 0U; i < (sizeof(values) / sizeof(values[0])); i++) {
			TEST_CHECK(rd(values[i][0]) == values[i][1]);
		}
		configure(TRUE);
		go(0U);
		send(0U, STANDARD(1), DLC(1));
		receive_id(1U, FALSE);
		TEST_CHECK(model->reset(can.instance) == 0);
	}
	for (i = 0U; i < 4U; i++) {
		TEST_CHECK((model->mmio->read(can.instance, FDCAN1 + 4U + i, 1U, &value) == 0) && (value == ((0x87654321U >> (8U * i)) & 0xFFU)));
	}
	TEST_CHECK((model->mmio->read(can.instance, FDCAN1 + 6U, 2U, &value) == 0) && (value == 0x8765U));
	TEST_CHECK(model->mmio->read(can.instance, FDCAN1 + 5U, 2U, &value) != 0);
	TEST_CHECK(model->mmio->read(can.instance, FDCAN1 + CCCR + 2U, 4U, &value) != 0);
	TEST_CHECK(model->mmio->read(can.instance, FDCAN1 + CCCR, 8U, &value) != 0);
	TEST_CHECK(model->mmio->write(can.instance, FDCAN1 + CCCR, 2U, 0U) != 0);
	TEST_CHECK(model->mmio->write(can.instance, FDCAN1 + 0x400U, 4U, 0U) != 0);
	wr(0x100U, 0x1234U);
	TEST_CHECK(rd(0x100U) == 0x1234U);
}

/* What is written with INIT and CCE, and that nothing is without CCE */
static void test_protection(void)
{
	static const uint32 protected_registers[][2] = {
		{ DBTP, 0x009F1FFFU }, { 0x14U, 0xFFU }, { NBTP, 0xFFFFFF7FU }, { TSCC, 0x000F0003U }, { 0x28U, 0xFFFF0007U },
		{ 0x48U, 0x7F7FU }, { GFC, 0x3FU }, { SIDFC, 0x00FFFFFCU }, { XIDFC, 0x00FFFFFCU }, { XIDAM, 0x1FFFFFFFU },
		{ RXFC(0), 0xFF7FFFFCU }, { RXBC, 0xFFFCU }, { RXFC(1), 0xFF7FFFFCU }, { RXESC, 0x777U },
		{ TXBC, 0x7F3FFFFCU }, { TXESC, 7U }, { TXEFC, 0x3F3FFFFCU } };
	static const uint32 open_registers[][2] = {
		{ IE, 0x3FCFFFFFU }, { ILS, 0x3FCFFFFFU }, { ILE, 3U }, { TXBTIE, 0xFFFFFFFFU }, { TXBCIE, 0xFFFFFFFFU } };
	uint32 i, before;

	with_bus = TRUE;
	make();
	for (i = 0U; i < (sizeof(protected_registers) / sizeof(protected_registers[0])); i++) {
		const uint32 offset = protected_registers[i][0];

		wr(CCCR, INIT);
		before = rd(offset);
		wr(offset, ~before);
		TEST_CHECK(rd(offset) == before);
		wr(CCCR, INIT | CCE);
		wr(offset, 0xFFFFFFFFU);
		TEST_CHECK(rd(offset) == protected_registers[i][1]);
		wr(offset, 0U);
		TEST_CHECK(rd(offset) == 0U);
	}
	for (i = 0U; i < (sizeof(open_registers) / sizeof(open_registers[0])); i++) {
		wr(CCCR, INIT);
		wr(open_registers[i][0], 0xFFFFFFFFU);
		TEST_CHECK(rd(open_registers[i][0]) == open_registers[i][1]);
	}
	/* read only */
	wr(TXBRP, 0xFFFFFFFFU);
	wr(TXBTO, 0xFFFFFFFFU);
	wr(HPMS, 0xFFFFFFFFU);
	TEST_CHECK((rd(TXBRP) == 0U) && (rd(TXBTO) == 0U) && (rd(HPMS) == 0U));
}

static void test_modes(void)
{
	std_bool skips;

	with_bus = TRUE;
	make();
	wr(CCCR, INIT | CCE);			/* INIT was set before */
	TEST_CHECK(rd(CCCR) == (INIT | CCE));
	wr(CCCR, 0U);
	TEST_CHECK(rd(CCCR) == 0U);
	wr(CCCR, INIT | CCE);			/* it was not: CCE is not taken */
	TEST_CHECK(rd(CCCR) == INIT);
	wr(CCCR, INIT | TESTM | MON | DAR | FDOE | BRSE | ASM | TXP);
	TEST_CHECK(rd(CCCR) == INIT);
	wr(CCCR, INIT | CCE);
	wr(CCCR, INIT | CCE | TESTM | MON | DAR | FDOE | BRSE | ASM | TXP);
	TEST_CHECK(rd(CCCR) == (INIT | CCE | TESTM | MON | DAR | FDOE | BRSE | ASM | TXP));
	wr(TEST, 0xFFFFFFFFU);
	TEST_CHECK(rd(TEST) == 0xF0U);
	wr(CCCR, TESTM | MON | DAR | FDOE | BRSE | ASM | TXP);
	TEST_CHECK((rd(CCCR) == (TESTM | MON | DAR | FDOE | BRSE | ASM | TXP)) && (rd(TEST) == 0xF0U));
	wr(CCCR, 0U);				/* TEST, MON and ASM can go at any time, the others stay */
	TEST_CHECK((rd(CCCR) == (DAR | FDOE | BRSE | TXP)) && (rd(TEST) == 0x80U));
	wr(CCCR, TESTM | MON | ASM);
	TEST_CHECK(rd(CCCR) == (DAR | FDOE | BRSE | TXP));

	/* 11 bits after INIT */
	configure(TRUE);
	wr(CCCR, 0U);
	TEST_CHECK(((rd(PSR) & 0x18U) == 0U) && (tick(&skips) == SYNC) && skips);
	now += SYNC - 1U;
	(void)tick(NULL);
	TEST_CHECK(can.bus_state == 0U);
	now += 1U;
	TEST_CHECK((tick(&skips) == ATHRILL_DEVICE_NO_EVENT) && skips);
	TEST_CHECK((can.bus_state == (RECEIVE | ACKNOWLEDGE)) && ((rd(PSR) & 0x18U) == 8U));
	wr(CCCR, INIT);
	TEST_CHECK((can.bus_state == 0U) && ((rd(PSR) & 0x18U) == 0U));
	/* A frame that began before normal mode is not received, one after it is. */
	wr(CCCR, 0U);
	now += SYNC;
	(void)tick(NULL);
	{
		const AthrillDeviceBusFrame frame = frame_of(1U, FALSE, NULL, 0U);

		now += 40U * BIT;
		can.listener->received(can.instance, now, &frame);
		TEST_CHECK(rd(RXFS(0)) == 0U);
		now += 60U * BIT;
		can.listener->received(can.instance, now, &frame);
		TEST_CHECK((rd(RXFS(0)) & 0x7FU) == 1U);
	}

	configure(TRUE);
	go(MON);
	TEST_CHECK(can.bus_state == RECEIVE);
	send(0U, STANDARD(1), DLC(1));
	TEST_CHECK((rd(TXBRP) == 0U) && (can.submitted == 0U));
	receive_id(1U, FALSE);
	TEST_CHECK((rd(RXFS(0)) & 0x7FU) == 1U);

	configure(TRUE);
	go(ASM);
	TEST_CHECK(can.bus_state == (RECEIVE | ACKNOWLEDGE));
	send(0U, STANDARD(1), DLC(1));
	TEST_CHECK((rd(TXBRP) == 1U) && (can.submitted == 0U));
	wr(CCCR, 0U);
	TEST_CHECK(can.submitted == 1U);
}

static void test_clock_stop(void)
{
	configure(TRUE);
	go(0U);
	send(0U, STANDARD(1), DLC(1));
	wr(CCCR, CSR);
	TEST_CHECK(rd(CCCR) == CSR);		/* it waits for the request */
	answer(1U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((rd(CCCR) == (CSR | CSA | INIT)) && (can.bus_state == 0U));
	wr(CCCR, INIT);
	TEST_CHECK(rd(CCCR) == INIT);
	wr(CCCR, 0U);
	now += SYNC;
	(void)tick(NULL);
	TEST_CHECK((rd(CCCR) == 0U) && (can.bus_state != 0U));
	wr(CCCR, INIT);
	wr(CCCR, INIT | CSR);
	TEST_CHECK(rd(CCCR) == (INIT | CSR | CSA));
}

static void test_cce_resets(void)
{
	configure(TRUE);
	wr(SIDFC, (1U << 16) | AT_STANDARD);
	put_word(AT_STANDARD, (2U << 30) | (5U << 27));		/* priority and FIFO 0, for all */
	go(0U);
	receive_id(5U, FALSE);
	send(0U, STANDARD(1), DLC(1) | EFC);
	answer(1U, ATHRILL_DEVICE_BUS_SENT);
	send(1U, STANDARD(1), DLC(1));
	send(2U, STANDARD(2), DLC(1));
	wr(TXBCR, 0x20U);
	TEST_CHECK((rd(TXBRP) == 6U) && (rd(TXBTO) == 1U) && (rd(TXBCF) == 0x20U) && (rd(TXEFS) != 0U));
	TEST_CHECK((rd(HPMS) != 0U) && (rd(RXFS(0)) != 0U));
	wr(CCCR, INIT);
	TEST_CHECK((rd(TXBRP) == 6U) && (can.cancels == 2U));
	wr(CCCR, INIT | CCE);
	TEST_CHECK((rd(TXBRP) == 0U) && (rd(TXBTO) == 0U) && (rd(TXBCF) == 0U) && (rd(TXEFS) == 0U));
	TEST_CHECK((rd(HPMS) == 0U) && (rd(RXFS(0)) == 0U) && (rd(TXFQS) == ((2U << 16) | (2U << 8) | 4U)));
	wr(TXBAR, 1U);
	TEST_CHECK(rd(TXBRP) == 0U);
	answer(2U, ATHRILL_DEVICE_BUS_SENT);			/* too late: the request is forgotten */
	TEST_CHECK((rd(TXBTO) == 0U) && (rd(ECR) == 0U));
}

/* A request survives INIT without CCE, and a frame that was on the line counts. */
static void test_init_while_sending(void)
{
	configure(TRUE);
	go(0U);
	send(0U, STANDARD(1), DLC(1));
	send(1U, STANDARD(2), DLC(1));
	wr(CCCR, INIT);
	answer(1U, ATHRILL_DEVICE_BUS_SENT);
	answer(2U, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK((rd(TXBTO) == 1U) && (rd(TXBRP) == 2U) && (rd(TXBCF) == 0U) && (can.submitted == 2U));
	wr(CCCR, 0U);
	now += SYNC;
	(void)tick(NULL);
	TEST_CHECK((can.submitted == 3U) && (can.frame[3].as.can.id == 2U) && (can.from[3] == now));
}

static void test_loopback(void)
{
	uint32 internal;

	for (internal = 0U; internal < 2U; internal++) {
		configure(TRUE);
		wr(CCCR, INIT | CCE | TESTM);
		wr(TEST, LBCK);
		go(TESTM | (internal ? MON : 0U));
		TEST_CHECK(can.bus_state == 0U);
		send(1U, STANDARD(0x123), DLC(3));
		if (internal) {
			const uint64 length = tick(NULL);

			TEST_CHECK((can.submitted == 0U) && (length > (60U * BIT)) && (length < (90U * BIT)));
			now += length;
			(void)tick(NULL);
		} else {
			TEST_CHECK(can.submitted == 1U);
			answer(1U, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
		}
		TEST_CHECK((rd(TXBTO) == 2U) && (rd(ECR) == 0U) && ((rd(PSR) & 7U) == 0U));
		TEST_CHECK(((rd(RXFS(0)) & 0x7FU) == 1U) && (ram_word(AT_FIFO0) == STANDARD(0x123)));
		TEST_CHECK(ram_word(AT_FIFO0 + 8U) == 0x00020101U);
		receive_id(1U, FALSE);
		TEST_CHECK((rd(RXFS(0)) & 0x7FU) == 1U);
	}
}
/* Inside, the lowest identifier goes first too. */
static void test_loopback_order(void)
{
	configure(TRUE);
	wr(CCCR, INIT | CCE | TESTM);
	wr(TEST, LBCK);
	go(TESTM | MON);
	write_tx(0U, STANDARD(9), DLC(1));
	write_tx(1U, STANDARD(5), DLC(1));
	write_tx(2U, STANDARD(5), DLC(1));
	wr(TXBAR, 7U);
	while (rd(TXBRP) != 0U) {
		now += tick(NULL);
		(void)tick(NULL);
	}
	TEST_CHECK((ram_word(AT_FIFO0) == STANDARD(5)) && (ram_word(AT_FIFO0 + 8U) == 1U));
	TEST_CHECK((ram_word(AT_FIFO0 + 16U) == STANDARD(5)) && (ram_word(AT_FIFO0 + 24U) == 2U));
	TEST_CHECK(ram_word(AT_FIFO0 + 32U) == STANDARD(9));
}

/* The frame, its length and the clock at which it can begin */
static void test_transmit(void)
{
	configure(TRUE);
	go(0U);
	send(0U, STANDARD(0x7F1), DLC(8));
	TEST_CHECK((can.submitted == 1U) && (can.from[1] == now) && !can.frame[1].as.can.extended);
	TEST_CHECK((can.frame[1].as.can.id == 0x7F1U) && (can.frame[1].size == 8U) && !can.frame[1].as.can.fd);
	TEST_CHECK((memcmp(can.data[1], "\0\1\2\3\4\5\6\7", 8U) == 0) && !can.frame[1].as.can.single_shot);
	/* 1 + 11 + 1 + 1 + 1 + 4 + 64 + 15 + 1 + 1 + 1 + 7 + 3 = 111 bits, and up to 24 stuff bits */
	TEST_CHECK((can.clocks[1] >= (111U * BIT)) && (can.clocks[1] <= (135U * BIT)));
	TEST_CHECK((rd(TXBRP) == 1U) && (rd(TXBTO) == 0U));
	wr(TXBAR, 1U);				/* ignored: it is pending */
	TEST_CHECK(can.submitted == 1U);
	wr(TXBAR, 1U << 6);			/* not configured */
	TEST_CHECK(rd(TXBRP) == 1U);
	put_word(AT_TX, STANDARD(5));		/* too late */
	answer(1U, ATHRILL_DEVICE_BUS_STARTED);
	answer(1U, ATHRILL_DEVICE_BUS_ARBITRATION_LOST);
	TEST_CHECK((rd(TXBRP) == 1U) && (can.submitted == 1U));
	answer(1U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((rd(TXBRP) == 0U) && (rd(TXBTO) == 1U) && (rd(TXBCF) == 0U) && (rd(IR) == 0x200U));
	TEST_CHECK((rd(PSR) & 7U) == 0U);
	TEST_CHECK((rd(PSR) & 7U) == 7U);

	send(1U, XTD | RTR | 0x1ABCDEF5U, DLC(5));
	TEST_CHECK((rd(TXBTO) == 1U) && can.frame[2].as.can.extended && can.frame[2].as.can.remote);
	TEST_CHECK((can.frame[2].as.can.id == 0x1ABCDEF5U) && (can.frame[2].size == 0U) && (can.frame[2].as.can.length == 5U));
	wr(TXBTIE, 0U);
	wr(IR, 0xFFFFFFFFU);
	answer(2U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((rd(TXBTO) == 3U) && (rd(IR) == 0U));	/* TC only for enabled buffers: see "Open" in the design */
	send(0U, STANDARD(1), DLC(15));		/* classic: 8 bytes */
	TEST_CHECK((rd(TXBTO) == 2U) && (can.frame[3].size == 8U));
}

/* Figure 741: dedicated buffers and a FIFO. The model books what competes; the bus of the test takes the lowest one. */
static uint32 best_of_the_bus(void)
{
	uint32 best = 0U, i, k;

	for (i = 1U; i <= can.submitted; i++) {
		std_bool open = can.clocks[i] != 0U;

		for (k = 0U; k < can.cancels; k++) {
			if (open && (can.cancelled[k] == i)) {
				can.clocks[i] = 0U;
				open = FALSE;
				can.listener->send_event(can.instance, now, i, ATHRILL_DEVICE_BUS_CANCELLED);
			}
		}
		if (open && ((best == 0U) || (can.frame[i].as.can.id < can.frame[best].as.can.id))) {
			best = i;
		}
	}
	return best;
}
static void check_order(const uint32 *ids, uint32 number)
{
	uint32 i;

	for (i = 0U; i < number; i++) {
		const uint32 next = best_of_the_bus();

		TEST_CHECK((next != 0U) && (can.frame[next].as.can.id == ids[i]));
		can.clocks[next] = 0U;
		answer(next, ATHRILL_DEVICE_BUS_SENT);
	}
	TEST_CHECK(rd(TXBRP) == 0U);
}
static void test_mixed_order(void)
{
	static const uint32 of_fifo[6] = { 3U, 4U, 2U, 8U, 15U, 24U };	/* 4 is the oldest of the FIFO and holds 2 */
	static const uint32 of_queue[6] = { 2U, 3U, 4U, 8U, 15U, 24U };
	uint32 queue;

	for (queue = 0U; queue < 2U; queue++) {
		configure(TRUE);
		wr(TXBC, (queue << 30) | (3U << 24) | (7U << 16) | AT_TX);
		go(0U);
		write_tx(0U, STANDARD(3), DLC(0));
		write_tx(1U, STANDARD(15), DLC(0));
		write_tx(3U, STANDARD(8), DLC(0));
		write_tx(4U, STANDARD(24), DLC(0));
		write_tx(7U, STANDARD(4), DLC(0));
		write_tx(8U, STANDARD(2), DLC(0));
		wr(CCCR, INIT);					/* to have all requests before the first frame */
		wr(TXBAR, 0x19BU);
		TEST_CHECK(rd(TXFQS) == (queue ? (9U << 16) : ((9U << 16) | (7U << 8) | 1U)));
		wr(CCCR, 0U);
		now += SYNC;
		(void)tick(NULL);
		check_order(queue ? of_queue : of_fifo, 6U);
		TEST_CHECK(rd(TXFQS) == (queue ? (9U << 16) : ((9U << 16) | (9U << 8) | 3U)));
	}
}

static void test_fifo(void)
{
	uint32 i;

	configure(TRUE);
	go(0U);
	TEST_CHECK(rd(TXFQS) == ((2U << 16) | (2U << 8) | 4U));
	for (i = 0U; i < 4U; i++) {			/* the same identifier: only their order decides */
		send(2U + i, STANDARD(7), DLC(1));
	}
	TEST_CHECK((rd(TXFQS) == ((1U << 21) | (2U << 16) | (2U << 8))) && (can.submitted == 1U));
	for (i = 1U; i <= 3U; i++) {
		wr(IR, 0xFFFFFFFFU);
		answer(i, ATHRILL_DEVICE_BUS_SENT);
		TEST_CHECK((can.submitted == (i + 1U)) && (can.data[i + 1U][0] == (2U + i)) && (rd(IR) == 0x200U));
		TEST_CHECK(rd(TXFQS) == ((2U << 16) | ((2U + i) << 8) | i));
	}
	send(2U, STANDARD(1), DLC(1));			/* over the end; younger, although its identifier is lower */
	TEST_CHECK((can.submitted == 4U) && (rd(TXFQS) == ((3U << 16) | (5U << 8) | 2U)));
	answer(4U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((can.submitted == 5U) && (can.frame[5].as.can.id == 1U));
	wr(IR, 0xFFFFFFFFU);
	answer(5U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((rd(IR) == 0xA00U) && (rd(TXFQS) == ((3U << 16) | (3U << 8) | 4U)));
	wr(IR, 0xFFFFFFFFU);
	wr(TXBCR, 0x08U);				/* of an empty FIFO: it does not become empty again */
	TEST_CHECK((rd(IR) == 0x400U) && (rd(TXFQS) == ((3U << 16) | (3U << 8) | 4U)));

	/* Two requests with one write, and cancellations: of a younger one, then of the oldest */
	for (i = 3U; i < 6U; i++) {
		write_tx(i, STANDARD(i), DLC(1));
	}
	wr(TXBAR, 0x38U);
	TEST_CHECK((rd(TXFQS) == ((2U << 16) | (3U << 8) | 1U)) && (can.submitted == 6U));
	wr(TXBCR, 0x10U);
	TEST_CHECK((rd(TXBCF) == 0x10U) && (rd(TXBRP) == 0x28U) && (rd(TXFQS) == ((2U << 16) | (3U << 8) | 1U)));
	wr(TXBCR, 0x08U);
	TEST_CHECK((rd(TXBCR) == 0x08U) && (rd(TXBRP) == 0x28U) && (can.cancels == 1U) && (can.cancelled[0] == 6U));
	answer(6U, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK((rd(TXBCR) == 0U) && (rd(TXBCF) == 0x18U) && (rd(TXFQS) == ((2U << 16) | (5U << 8) | 3U)));
	TEST_CHECK((can.submitted == 7U) && (can.frame[7].as.can.id == 5U));
	wr(IR, 0xFFFFFFFFU);
	wr(TXBCR, 0x08U);				/* nothing is pending: at once, and the FIFO does not move */
	TEST_CHECK((rd(TXBCF) == 0x18U) && (rd(IR) == 0x400U) && (rd(TXFQS) == ((2U << 16) | (5U << 8) | 3U)));
}
static void test_queue_index(void)
{
	configure(TRUE);
	wr(TXBC, (1U << 30) | (3U << 24) | AT_TX);
	go(0U);
	TEST_CHECK(rd(TXFQS) == 0U);
	send(0U, STANDARD(9), DLC(1));
	send(1U, STANDARD(8), DLC(1));
	TEST_CHECK((rd(TXFQS) == (2U << 16)) && (can.submitted == 2U));
	send(2U, STANDARD(7), DLC(1));
	TEST_CHECK((rd(TXFQS) >> 21) == 1U);
	answer(2U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(rd(TXFQS) == (1U << 16));
}
/* The same identifier: the lower buffer goes first, so the other one is taken back. */
static void test_equal_identifiers(void)
{
	configure(TRUE);
	go(0U);
	send(0U, STANDARD(9), DLC(1));
	send(1U, STANDARD(9), DLC(1));
	TEST_CHECK(can.submitted == 1U);
	answer(1U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((can.submitted == 2U) && (can.data[2][0] == 1U));
	send(0U, STANDARD(9), DLC(1));
	TEST_CHECK((can.submitted == 2U) && (can.cancels == 1U) && (can.cancelled[0] == 2U));
	answer(2U, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK((can.submitted == 3U) && (can.data[3][0] == 0U) && (rd(TXBRP) == 3U) && (rd(TXBCF) == 0U));
}

static void test_cancel(void)
{
	static const struct { AthrillDeviceBusEventKind event; uint32 occurred, error; } cases[] = {
		{ ATHRILL_DEVICE_BUS_CANCELLED, 0U, 7U }, { ATHRILL_DEVICE_BUS_SENT, 1U, 0U },
		{ ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED, 0U, 3U } };
	uint32 i;

	for (i = 0U; i < 3U; i++) {
		configure(TRUE);
		go(0U);
		send(0U, STANDARD(1), DLC(1) | EFC | (0x5AU << 24));
		wr(TXBCR, 1U);
		wr(TXBCR, 1U);
		TEST_CHECK((can.cancels == 1U) && (rd(TXBCF) == 0U) && (rd(TXBCR) == 1U));
		answer(1U, cases[i].event);
		TEST_CHECK((rd(TXBCF) == 1U) && (rd(TXBTO) == cases[i].occurred) && (rd(TXBRP) == 0U) && (rd(TXBCR) == 0U));
		TEST_CHECK(((rd(IR) & 0x600U) == (cases[i].occurred ? 0x600U : 0x400U)) && ((rd(PSR) & 7U) == cases[i].error));
		TEST_CHECK((can.submitted == 1U) && ((rd(TXEFS) & 0x3FU) == cases[i].occurred));
		if (cases[i].occurred) {
			TEST_CHECK((ram_word(AT_EVENTS + 4U) & 0xFFFF0000U) == ((0x5AU << 24) | (2U << 22) | DLC(1)));
		}
	}
	send(0U, STANDARD(1), DLC(1));
	TEST_CHECK(rd(TXBCF) == 0U);
}
static void test_single_shot(void)
{
	configure(TRUE);
	go(DAR);
	send(0U, STANDARD(1), DLC(1));
	TEST_CHECK(can.frame[1].as.can.single_shot);
	answer(1U, ATHRILL_DEVICE_BUS_ARBITRATION_LOST);
	TEST_CHECK((rd(TXBCF) == 1U) && (rd(TXBTO) == 0U) && (rd(TXBRP) == 0U) && (rd(ECR) == 0U));
	send(0U, STANDARD(1), DLC(1));
	answer(2U, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
	TEST_CHECK((rd(TXBCF) == 1U) && (rd(TXBRP) == 0U) && (rd(ECR) == ((1U << 16) | 8U)) && (can.submitted == 2U));
	send(0U, STANDARD(1), DLC(1) | EFC);
	answer(3U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((rd(TXBCF) == 0U) && (rd(TXBTO) == 1U));
	TEST_CHECK((ram_word(AT_EVENTS + 4U) & 0xC00000U) == 0x800000U);	/* always so with DAR */
}
static void test_pause(void)
{
	configure(TRUE);
	go(TXP);
	send(0U, STANDARD(2), DLC(1));
	send(1U, STANDARD(3), DLC(1));
	TEST_CHECK(can.submitted == 1U);
	answer(1U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((can.submitted == 2U) && (can.from[2] == (now + (2U * BIT))));
	send(0U, STANDARD(1), DLC(1));		/* goes before the one that waits */
	TEST_CHECK((can.cancels == 1U) && (can.submitted == 2U));
	can.listener->send_event(can.instance, now, 2U, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK((can.submitted == 3U) && (can.frame[3].as.can.id == 1U) && (can.from[3] == (now + (2U * BIT))));
}

static void test_events(void)
{
	uint32 i;

	configure(TRUE);
	wr(TSCC, 1U);
	wr(TXEFC, (2U << 24) | (2U << 16) | AT_EVENTS);
	go(0U);
	send(0U, XTD | 0x1234567U, DLC(2) | EFC | (0xA5U << 24));
	now += can.clocks[1];
	can.listener->send_event(can.instance, now, 1U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((ram_word(AT_EVENTS) == (XTD | 0x1234567U)) && (rd(TXEFS) == ((1U << 16) | 1U)));
	/* the beginning of the frame: 11 bits after the counter started */
	TEST_CHECK(ram_word(AT_EVENTS + 4U) == ((0xA5U << 24) | (1U << 22) | DLC(2) | 11U));
	TEST_CHECK((rd(IR) & 0xF000U) == 0x1000U);
	for (i = 2U; i < 4U; i++) {
		send(0U, STANDARD(i), DLC(1) | EFC);
		answer(i, ATHRILL_DEVICE_BUS_SENT);
	}
	TEST_CHECK(((rd(IR) & 0xF000U) == 0xF000U) && (rd(TXEFS) == ((1U << 25) | (1U << 24) | 2U)));
	TEST_CHECK(ram_word(AT_EVENTS + 8U) == STANDARD(2));
	wr(IR, 0xF000U);
	TEST_CHECK(rd(TXEFS) == ((1U << 24) | 2U));
	wr(TXEFA, 0U);
	TEST_CHECK(rd(TXEFS) == ((1U << 8) | 1U));
	wr(TXEFA, 1U);
	TEST_CHECK((rd(TXEFS) == 0U) && (rd(IR) == 0x200U));	/* TC, from the last ones */
	send(0U, STANDARD(1), DLC(1));				/* without EFC */
	answer(4U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(rd(TXEFS) == 0U);
	restart_with(TXEFC, AT_EVENTS, 0U);
	wr(IR, 0xFFFFFFFFU);
	send(0U, STANDARD(1), DLC(1) | EFC);
	answer(5U, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((rd(IR) & 0xF000U) == 0x8000U);		/* no FIFO: lost */
}

/* type, configuration, id1, id2 */
#define SF(t, c, a, b) (((uint32)(t) << 30) | ((uint32)(c) << 27) | ((uint32)(a) << 16) | (uint32)(b))
static void check_filter(uint32 id, std_bool extended, int fifo, uint32 second_high)
{
	const uint32 before[2] = { rd(RXFS(0)) & 0x7FU, rd(RXFS(1)) & 0x7FU };
	uint32 i;

	receive_id(id, extended);
	for (i = 0U; i < 2U; i++) {
		const uint32 at = (i == 0U) ? AT_FIFO0 : AT_FIFO1;
		const uint32 get = (rd(RXFS(i)) >> 8) & 0x3FU;

		TEST_CHECK((rd(RXFS(i)) & 0x7FU) == (before[i] + (((int)i == fifo) ? 1U : 0U)));
		if ((int)i == fifo) {
			TEST_CHECK(ram_word(at + (16U * get)) == (extended ? (XTD | id) : STANDARD(id)));
			TEST_CHECK((ram_word(at + (16U * get) + 4U) >> 24) == second_high);
			TEST_CHECK(ram_word(at + (16U * get) + 8U) == 0x44332211U);
			wr(RXFA(i), get);
		}
	}
}
static void test_filters_standard(void)
{
	configure(TRUE);
	wr(SIDFC, (8U << 16) | AT_STANDARD);
	wr(GFC, 0x10U);						/* the others to FIFO 1 */
	put_word(0U, SF(0, 0, 0, 0x7FF));			/* disabled */
	put_word(4U, SF(3, 1, 0, 0x7FF));			/* disabled too */
	put_word(8U, SF(0, 1, 0x100, 0x10F));
	put_word(12U, SF(1, 2, 0x200, 0x300));
	put_word(16U, SF(2, 3, 0x400, 0x7F0));			/* reject 0x400 to 0x40F */
	put_word(20U, SF(2, 1, 0x400, 0x700));
	put_word(24U, SF(2, 5, 0x500, 0x7FF));
	put_word(28U, SF(0, 4, 0x600, 0x600));
	go(0U);
	check_filter(0x0FFU, FALSE, 1, 0x80U);
	check_filter(0x100U, FALSE, 0, 2U);
	check_filter(0x10FU, FALSE, 0, 2U);
	check_filter(0x110U, FALSE, 1, 0x80U);
	check_filter(0x200U, FALSE, 1, 3U);
	check_filter(0x300U, FALSE, 1, 3U);
	check_filter(0x40FU, FALSE, -1, 0U);
	check_filter(0x410U, FALSE, 0, 5U);
	TEST_CHECK((rd(IR) & 0x100U) == 0U);
	check_filter(0x500U, FALSE, 0, 6U);
	TEST_CHECK(((rd(IR) & 0x100U) != 0U) && (rd(HPMS) == ((6U << 8) | (2U << 6) | 0U)));
	wr(IR, 0x100U);
	check_filter(0x600U, FALSE, -1, 0U);			/* priority, and stored nowhere */
	TEST_CHECK(((rd(IR) & 0x100U) != 0U) && (rd(HPMS) == (7U << 8)));
	receive_id(0x500U, FALSE);
	receive_id(0x500U, FALSE);
	receive_id(0x500U, FALSE);
	receive_id(0x500U, FALSE);				/* priority, but the FIFO is full */
	TEST_CHECK(rd(HPMS) == ((6U << 8) | (1U << 6)));
	/* a list of 128 at most, and rejection of the others */
	wr(CCCR, INIT);
	wr(CCCR, INIT | CCE);
	wr(GFC, 0x20U);
	wr(SIDFC, (255U << 16) | AT_STANDARD);
	memset(ram, 0, 0x400U);
	put_word(127U * 4U, SF(2, 1, 0x111, 0x7FF));
	put_word(128U * 4U, SF(2, 1, 0x222, 0x7FF));
	go(0U);
	check_filter(0x111U, FALSE, 0, 127U);
	wr(IR, 0xFFFFFFFFU);
	check_filter(0x222U, FALSE, -1, 0U);
	TEST_CHECK(rd(IR) == 0U);
}
static void put_extended(uint32 index, uint32 type, uint32 configuration, uint32 id1, uint32 id2)
{
	put_word(AT_EXTENDED + (8U * index), (configuration << 29) | id1);
	put_word(AT_EXTENDED + (8U * index) + 4U, (type << 30) | id2);
}
static void test_filters_extended(void)
{
	configure(TRUE);
	wr(XIDFC, (6U << 16) | AT_EXTENDED);
	wr(XIDAM, 0x00FFFFFFU);
	wr(GFC, 0x04U);						/* the others to FIFO 1 */
	put_extended(0U, 3U, 1U, 0x1F000000U, 0x1F0000FFU);	/* a range without the mask */
	put_extended(1U, 0U, 1U, 0x00000100U, 0x000001FFU);
	put_extended(2U, 1U, 2U, 0x00000300U, 0x00000400U);
	put_extended(3U, 2U, 6U, 0x00000500U, 0x00FFFF00U);
	put_extended(4U, 0U, 3U, 0x00000600U, 0x00000600U);
	put_extended(5U, 0U, 0U, 0U, 0x1FFFFFFFU);
	go(0U);
	check_filter(0x1F000080U, TRUE, 0, 0U);
	check_filter(0x1E000080U, TRUE, 1, 0x80U);
	check_filter(0x12000180U, TRUE, 0, 1U);			/* stored as it came, not masked */
	check_filter(0x00000400U, TRUE, 1, 2U);
	check_filter(0x1F0005AAU, TRUE, 1, 3U);
	TEST_CHECK(rd(HPMS) == ((1U << 15) | (3U << 8) | (3U << 6) | 2U));
	check_filter(0x00000600U, TRUE, -1, 0U);
	check_filter(0x00000601U, TRUE, 1, 0x80U);
	check_filter(0x123U, FALSE, 0, 0x80U);			/* 11 bits have their own list */
	/* 64 elements at most */
	wr(CCCR, INIT);
	wr(CCCR, INIT | CCE);
	wr(GFC, 0x08U);
	wr(XIDAM, 0x1FFFFFFFU);
	wr(XIDFC, (65U << 16) | AT_EXTENDED);
	wr(RXFC(0), (3U << 16) | AT_BUFFERS);
	memset(ram, 0, 0x400U);
	put_extended(63U, 2U, 2U, 0x111U, 0x1FFFFFFFU);
	put_extended(64U, 2U, 2U, 0x222U, 0x1FFFFFFFU);
	go(0U);
	check_filter(0x111U, TRUE, 1, 63U);
	check_filter(0x222U, TRUE, -1, 0U);
}
static void test_remote(void)
{
	AthrillDeviceBusFrame frame = frame_of(0x12U, FALSE, NULL, 0U);
	uint32 reject;

	frame.as.can.remote = 1U;
	frame.as.can.length = 6U;
	for (reject = 0U; reject < 4U; reject++) {
		configure(TRUE);
		wr(GFC, reject);
		go(0U);
		frame.as.can.extended = 0U;
		receive(&frame);
		TEST_CHECK((rd(RXFS(0)) & 0x7FU) == (((reject & 2U) != 0U) ? 0U : 1U));
		if ((reject & 2U) == 0U) {
			TEST_CHECK((ram_word(AT_FIFO0) == (RTR | STANDARD(0x12))) && (ram_word(AT_FIFO0 + 4U) == (ANMF | DLC(6))));
			wr(RXFA(0), 0U);
		}
		frame.as.can.extended = 1U;
		receive(&frame);
		TEST_CHECK((rd(RXFS(0)) & 0x7FU) == (((reject & 1U) != 0U) ? 0U : 1U));
	}
}

static void test_receive_fifo(void)
{
	uint32 n, i;

	for (n = 0U; n < 2U; n++) {
		const uint32 shift = 4U * n, at = n ? AT_FIFO1 : AT_FIFO0;

		configure(TRUE);
		wr(GFC, n ? 0x10U : 0U);
		wr(RXFC(n), (2U << 24) | (3U << 16) | at);
		go(0U);
		wr(IE, 0xFFU);
		wr(ILE, 1U);
		receive_id(1U, FALSE);
		TEST_CHECK((rd(RXFS(n)) == ((1U << 16) | 1U)) && (rd(IR) == (1U << shift)) && (can.raised[0] == 1U));
		can.active[0] = TRUE;
		receive_id(2U, FALSE);
		TEST_CHECK((rd(RXFS(n)) == ((2U << 16) | 2U)) && (rd(IR) == (3U << shift)));
		receive_id(3U, FALSE);
		TEST_CHECK((rd(RXFS(n)) == ((1U << 24) | 3U)) && (rd(IR) == (7U << shift)));
		receive_id(4U, FALSE);				/* blocking: the new one is lost */
		TEST_CHECK((rd(RXFS(n)) == ((3U << 24) | 3U)) && (rd(IR) == (15U << shift)) && (ram_word(at) == STANDARD(1)));
		wr(IR, 0xFFU);
		TEST_CHECK((rd(RXFS(n)) == ((1U << 24) | 3U)) && (rd(IR) == 0U));	/* an event, not a state */
		wr(RXFA(n), 1U);						/* read two */
		TEST_CHECK((rd(RXFS(n)) == ((2U << 8) | 1U)) && (rd(RXFA(n)) == 1U));
		receive_id(5U, FALSE);
		TEST_CHECK((rd(RXFS(n)) == ((1U << 16) | (2U << 8) | 2U)) && (ram_word(at) == STANDARD(5)));

		/* overwrite: the oldest goes, and nothing is told as lost */
		restart_with(RXFC(n), (1U << 31) | (3U << 16) | at, 0U);
		for (i = 1U; i <= 4U; i++) {
			receive_id(0x10U + i, FALSE);
		}
		TEST_CHECK((rd(RXFS(n)) == ((1U << 24) | (1U << 16) | (1U << 8) | 3U)) && ((rd(IR) & (8U << shift)) == 0U));
		TEST_CHECK((ram_word(at) == STANDARD(0x14)) && (ram_word(at + 16U) == STANDARD(0x12)));

		restart_with(RXFC(n), at, 0U);			/* no FIFO */
		wr(IR, 0xFFU);
		receive_id(1U, FALSE);
		TEST_CHECK((rd(RXFS(n)) == (1U << 25)) && (rd(IR) == (8U << shift)));
		restart_with(RXFC(n), (100U << 24) | (100U << 16) | at, 0U);	/* 64 at most, and no watermark */
		wr(IR, 0xFFU);
		for (i = 0U; i < 64U; i++) {
			receive_id(1U, FALSE);
		}
		TEST_CHECK((rd(RXFS(n)) == ((1U << 24) | 64U)) && (rd(IR) == (5U << shift)));
	}
}

static void test_receive_buffers(void)
{
	configure(TRUE);
	wr(SIDFC, (4U << 16) | AT_STANDARD);
	put_word(0U, SF(3, 7, 0x100, 0));			/* the type does not count */
	put_word(4U, SF(0, 7, 0x100, 33));
	put_word(8U, SF(0, 7, 0x101, 0x200U | 5U));		/* a debug message */
	put_word(12U, SF(2, 2, 0x100, 0x7FF));
	go(0U);
	receive_id(0x100U, FALSE);
	TEST_CHECK((rd(NDAT1) == 1U) && (rd(NDAT2) == 0U) && (rd(IR) == 0x80000U));
	TEST_CHECK((ram_word(AT_BUFFERS) == STANDARD(0x100)) && (ram_word(AT_BUFFERS + 4U) == DLC(4)));
	receive_id(0x100U, FALSE);				/* locked: the search goes on */
	TEST_CHECK((rd(NDAT1) == 1U) && (rd(NDAT2) == 2U) && (ram_word(AT_BUFFERS + (33U * 16U)) == STANDARD(0x100)));
	receive_id(0x100U, FALSE);
	TEST_CHECK((rd(RXFS(1)) & 0x7FU) == 1U);
	wr(NDAT1, 0xFFFFFFFEU);
	TEST_CHECK(rd(NDAT1) == 1U);
	wr(NDAT1, 1U);
	wr(IR, 0xFFFFFFFFU);
	receive_id(0x100U, FALSE);
	TEST_CHECK((rd(NDAT1) == 1U) && (rd(IR) == 0x80000U));
	wr(IR, 0xFFFFFFFFU);
	receive_id(0x101U, FALSE);
	TEST_CHECK((rd(NDAT1) == 1U) && (rd(IR) == 0U) && (ram_word(AT_BUFFERS + (5U * 16U)) == STANDARD(0x101)));
}

/* Elements of all sizes with frames of all lengths */
static void test_fd(void)
{
	static const uint8_t rooms[8] = { 8, 12, 16, 20, 24, 32, 48, 64 };
	static const uint8_t lengths[16] = { 0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64 };
	uint8_t data[64];
	uint32 code, dlc, i;

	for (i = 0U; i < 64U; i++) {
		data[i] = (uint8_t)(0x80U + i);
	}
	for (code = 0U; code < 8U; code++) {
		const uint32 step = 8U + rooms[code];

		for (dlc = 0U; dlc < 16U; dlc++) {
			AthrillDeviceBusFrame frame = frame_of(1U, FALSE, data, lengths[dlc]);

			configure(TRUE);
			wr(TXESC, code);
			wr(RXESC, (code << 8) | (code << 4) | code);
			wr(DBTP, 0x00000111U);
			go(FDOE | BRSE);
			/* the second element, so that the step counts */
			put_word(AT_TX + step, STANDARD(2));
			put_word(AT_TX + step + 4U, FDF | BRS | DLC(dlc));
			memcpy(&ram[AT_TX + step + 8U], data, rooms[code]);
			wr(TXBAR, 2U);
			TEST_CHECK(can.frame[1].as.can.fd && can.frame[1].as.can.bit_rate_switch && (can.frame[1].size == lengths[dlc]));
			for (i = 0U; i < lengths[dlc]; i++) {
				TEST_CHECK(can.data[1][i] == ((i < rooms[code]) ? data[i] : 0xCCU));
			}
			frame.as.can.fd = 1U;
			frame.as.can.bit_rate_switch = 1U;
			receive_id(3U, FALSE);
			(void)rd(PSR);
			memset(&ram[AT_FIFO0 + step], 0xEE, 2U * step);
			receive(&frame);
			TEST_CHECK(ram_word(AT_FIFO0 + step + 4U) == (ANMF | FDF | BRS | DLC(dlc)));
			for (i = 0U; i < rooms[code]; i++) {
				const uint8_t expected = (i < lengths[dlc]) ? data[i] : ((i < ((lengths[dlc] + 3U) & ~3U)) ? 0U : 0xEEU);

				TEST_CHECK(ram[AT_FIFO0 + step + 8U + i] == expected);
			}
			TEST_CHECK(ram[AT_FIFO0 + (2U * step)] == 0xEEU);
			TEST_CHECK((rd(PSR) & 0x7707U) == 0x3007U);	/* good, in the data phase; LEC did not change */
			TEST_CHECK((rd(PSR) & 0x7707U) == 0x0707U);
		}
	}
}
static void test_fd_enable(void)
{
	static const struct { uint32 cccr, second, fd, brs; } cases[] = {	/* table 492 */
		{ 0U, FDF | BRS, 0U, 0U }, { BRSE, FDF | BRS, 0U, 0U }, { FDOE, BRS, 0U, 0U }, { FDOE, FDF | BRS, 1U, 0U },
		{ FDOE | BRSE, BRS, 0U, 0U }, { FDOE | BRSE, FDF, 1U, 0U }, { FDOE | BRSE, FDF | BRS, 1U, 1U } };
	uint8_t data[12] = { 0 };
	AthrillDeviceBusFrame frame = frame_of(1U, FALSE, data, 12U);
	uint64 slow = 0U;
	uint32 i;

	for (i = 0U; i < 7U; i++) {
		configure(TRUE);
		wr(DBTP, 0x00000111U);
		go(cases[i].cccr);
		send(0U, STANDARD(1), cases[i].second | DLC(8) | EFC);
		TEST_CHECK((can.frame[1].as.can.fd == cases[i].fd) && (can.frame[1].as.can.bit_rate_switch == cases[i].brs));
		if (cases[i].fd && !cases[i].brs) {
			slow = can.clocks[1];
		} else if (cases[i].brs) {
			TEST_CHECK(can.clocks[1] < ((slow * 6U) / 10U));
		}
		answer(1U, ATHRILL_DEVICE_BUS_SENT);
		TEST_CHECK((ram_word(AT_EVENTS + 4U) & (FDF | BRS)) == ((cases[i].fd ? FDF : 0U) | (cases[i].brs ? BRS : 0U)));
	}
	send(0U, STANDARD(1) | RTR, FDF | DLC(8));		/* a remote frame is a classic one */
	TEST_CHECK(!can.frame[2].as.can.fd);
	/* a controller without FDOE drops it */
	configure(TRUE);
	go(0U);
	frame.as.can.fd = 1U;
	receive(&frame);
	receive(&frame);
	TEST_CHECK((rd(RXFS(0)) == 0U) && ((rd(PSR) & 0x3707U) == 0x0707U));
}

/* Alone on the line: error passive after 16 attempts, then nothing until the software looks. */
static void test_alone(void)
{
	uint32 bus, attempts;

	for (bus = 0U; bus < 2U; bus++) {
		std_bool skips = FALSE;

		configure(bus != 0U);
		go(0U);
		send(0U, STANDARD(1), DLC(1));
		for (attempts = 0U; attempts < 16U; attempts++) {
			TEST_CHECK((rd(ECR) & 0xFFU) == (8U * attempts));
			if (bus) {
				answer(can.submitted, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
			} else {
				now += tick(NULL);
				(void)tick(NULL);
			}
			if (attempts == 10U) {
				TEST_CHECK((rd(IR) & 0x09800000U) == 0x08000000U);
			} else if (attempts == 11U) {
				TEST_CHECK(((rd(IR) & 0x09800000U) == 0x09000000U) && ((rd(PSR) & 0x67U) == 0x43U));
			}
		}
		TEST_CHECK((rd(IR) & 0x09800000U) == 0x09800000U);
		{
			uint64 logged;

			TEST_CHECK((model->mmio->read(can.instance, FDCAN1 + ECR + 2U, 1U, &logged) == 0) && (logged == 1U));
		}
		TEST_CHECK(rd(ECR) == 128U);
		TEST_CHECK(rd(TXBRP) == 1U);
		if (!bus) {
			TEST_CHECK((tick(&skips) == ATHRILL_DEVICE_NO_EVENT) && skips);
			TEST_CHECK((rd(PSR) & 0x67U) == 0x63U);
			now += tick(NULL);				/* LEC was read, so an attempt shows */
			TEST_CHECK((rd(PSR) & 0x67U) == 0x63U);
			now += 200U * BIT;
			TEST_CHECK((rd(PSR) & 7U) == 3U);
			now += 200U * BIT;
			(void)tick(NULL);
			TEST_CHECK(tick(NULL) == ATHRILL_DEVICE_NO_EVENT);
			wr(IR, 0xFFFFFFFFU);
			now += tick(NULL);
			(void)tick(NULL);
			TEST_CHECK(rd(IR) == 0x08000000U);
		} else {
			answer(can.submitted, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
			TEST_CHECK(rd(ECR) == 128U);			/* not counted when error passive */
			wr(IR, 0xFFFFFFFFU);
			(void)rd(PSR);
			ram[0] = 0U;
			answer(can.submitted, ATHRILL_DEVICE_BUS_SENT);
			TEST_CHECK((rd(ECR) == 127U) && ((rd(PSR) & 0x67U) == 0x40U) && (rd(IR) == 0x00800200U));
		}
	}
	/* the event of an error passive sender */
	configure(TRUE);
	go(0U);
	send(0U, STANDARD(1), DLC(1) | EFC);
	for (attempts = 0U; attempts < 17U; attempts++) {
		answer(can.submitted, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
	}
	answer(can.submitted, ATHRILL_DEVICE_BUS_SENT);
	send(0U, STANDARD(1), DLC(1) | EFC);
	TEST_CHECK(ram_word(AT_EVENTS) == ((1U << 31) | STANDARD(1)));
	answer(can.submitted, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(ram_word(AT_EVENTS + 8U) == STANDARD(1));	/* 127 already */
}
/* CEL stops at 255; the next error sets ELO. */
static void test_error_log(void)
{
	uint32 i;

	configure(TRUE);
	go(DAR);
	for (i = 0U; i < 256U; i++) {
		uint32 k;

		can.submitted = 0U;
		send(0U, STANDARD(1), DLC(1));
		answer(1U, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
		for (k = 0U; k < 8U; k++) {
			can.submitted = 0U;
			send(0U, STANDARD(1), DLC(1));
			answer(1U, ATHRILL_DEVICE_BUS_SENT);
		}
		TEST_CHECK(((rd(IR) & (1U << 22)) != 0U) == (i == 255U));
	}
	TEST_CHECK((rd(ECR) == (255U << 16)) && (rd(ECR) == 0U));
}

static void test_interrupts(void)
{
	configure(TRUE);
	go(0U);
	send(0U, STANDARD(1), DLC(1));
	answer(1U, ATHRILL_DEVICE_BUS_SENT);
	receive_id(1U, FALSE);
	TEST_CHECK((rd(IR) == 0x201U) && (can.raised[0] == 0U) && (can.raised[1] == 0U));
	wr(IE, 0x201U);
	TEST_CHECK(can.raised[0] == 0U);
	wr(ILS, 0x200U);
	wr(ILE, 2U);
	TEST_CHECK((can.raised[0] == 0U) && (can.raised[1] == 1U));
	can.active[1] = TRUE;
	wr(ILE, 3U);
	TEST_CHECK((can.raised[0] == 1U) && (can.raised[1] == 1U));
	can.active[1] = FALSE;				/* its handler ended without clearing the flag */
	can.active[0] = TRUE;
	(void)tick(NULL);
	TEST_CHECK((can.raised[0] == 1U) && (can.raised[1] == 2U));
	wr(IR, 0x200U);
	(void)tick(NULL);
	TEST_CHECK((rd(IR) == 1U) && (can.raised[1] == 2U));
	wr(ILS, 1U);					/* a flag is on one line only */
	can.active[0] = FALSE;
	(void)tick(NULL);
	TEST_CHECK((can.raised[0] == 1U) && (can.raised[1] == 4U));
	wr(IE, 0U);
	(void)tick(NULL);
	TEST_CHECK(can.raised[0] == 1U);
}

static void test_timestamp(void)
{
	std_bool skips;

	configure(TRUE);
	wr(TSCC, (3U << 16) | 1U);			/* by 4 bits */
	now += (400U * BIT) - 1U;
	TEST_CHECK(rd(TSCV) == 99U);
	now += 1U;
	TEST_CHECK(rd(TSCV) == 100U);
	wr(TSCV, 5U);
	TEST_CHECK(rd(TSCV) == 0U);
	go(0U);
	receive_id(1U, FALSE);				/* it began before now */
	TEST_CHECK(((ram_word(AT_FIFO0 + 4U) & 0xFFFFU) < rd(TSCV)) && ((ram_word(AT_FIFO0 + 4U) & 0xFFFFU) > (rd(TSCV) - 30U)));
	TEST_CHECK(tick(NULL) == ATHRILL_DEVICE_NO_EVENT);
	wr(IE, 1U << 16);
	wr(ILE, 1U);
	{
		const uint64 wrap = tick(&skips);

		TEST_CHECK(skips && ((now + wrap - (400U * BIT)) == (65536ULL * 4U * BIT)));
		now += wrap - 1U;
		(void)tick(NULL);
		TEST_CHECK((rd(TSCV) == 0xFFFFU) && ((rd(IR) & 0x10000U) == 0U));
		now += 1U;
		(void)tick(NULL);
		TEST_CHECK((rd(TSCV) == 0U) && ((rd(IR) & 0x10000U) != 0U) && (can.raised[0] == 1U));
	}
	configure(TRUE);
	wr(TSCC, 2U);					/* TIM3 is not connected */
	now += 5000U * BIT;
	TEST_CHECK(rd(TSCV) == 0U);
}

static void test_ram_failure(void)
{
	configure(TRUE);
	go(0U);
	ram_fails = TRUE;
	receive_id(1U, FALSE);
	TEST_CHECK((rd(IR) & 0x20000U) != 0U);
	wr(IR, 0xFFFFFFFFU);
	wr(TXBAR, 1U);
	TEST_CHECK((rd(TXBRP) == 0U) && ((rd(IR) & 0x20000U) != 0U) && (rd(CCCR) == ASM) && (can.submitted == 0U));
	ram_fails = FALSE;
	wr(CCCR, 0U);
	send(0U, STANDARD(1), DLC(1));
	TEST_CHECK(can.submitted == 1U);
}

static void test_create(void)
{
	AthrillDeviceNodeOps without_ram = node_ops;
	AthrillDeviceNode node = { .path = "/can", .ops = &without_ram };
	const AthrillDeviceCreateArgs create = { &target_ops, NULL, &node };
	const AthrillDeviceConnectArgs connect = { &resources, NULL };
	void *instance;

	without_ram.get_u32 = no_u32;
	TEST_CHECK(model->create(&create, &instance) != 0);
	node.ops = &node_ops;
	TEST_CHECK(model->create(&create, &instance) == 0);
	kernel_hz = 0U;
	TEST_CHECK(model->connect(instance, &connect) != 0);
	kernel_hz = 16000000U;
	model->destroy(instance);
}

int main(void)
{
	kernel_hz = 16000000U;
	target_ops.struct_size = sizeof(target_ops);
	target_ops.time_now = time_now;
	target_ops.time_frequency_hz = time_frequency_hz;
	target_ops.irq_set = irq_set;
	target_ops.irq_is_active = irq_is_active;
	target_ops.memory_read = memory_read;
	target_ops.memory_write = memory_write;
	node_ops.struct_size = sizeof(node_ops);
	node_ops.get_u32 = get_u32;
	node_ops.get_reg = get_reg;
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	resources.get_fixed_clock = get_fixed_clock;
	resources.request_tick = request_tick;
	resources.bus_connect = bus_connect;
	resources.bus_submit = bus_submit;
	resources.bus_set_state = bus_set_state;
	resources.bus_cancel = bus_cancel;
	test_reset();
	test_protection();
	test_modes();
	test_clock_stop();
	test_cce_resets();
	test_init_while_sending();
	test_loopback();
	test_loopback_order();
	test_transmit();
	test_mixed_order();
	test_fifo();
	test_queue_index();
	test_equal_identifiers();
	test_cancel();
	test_single_shot();
	test_pause();
	test_events();
	test_filters_standard();
	test_filters_extended();
	test_remote();
	test_receive_fifo();
	test_receive_buffers();
	test_fd();
	test_fd_enable();
	test_alone();
	test_error_log();
	test_interrupts();
	test_timestamp();
	test_ram_failure();
	test_create();
	model->destroy(can.instance);
	return 0;
}
