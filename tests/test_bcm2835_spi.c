/*
 * The Raspberry Pi's SPI model (src/models/bcm2835_spi.c). Expected values are
 * worked out from Broadcom's "BCM2711 ARM Peripherals" chapter 9 and the
 * model's description, not from running it.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define BASE 0xFE204000ULL
#define CS 0x00U
#define FIFO 0x04U
#define CLK 0x08U
#define DLEN 0x0CU
#define LTOH 0x10U
#define DC 0x14U
#define TA 0x80U
#define CLEAR 0x30U
#define DMAEN 0x100U
#define INTD 0x200U
#define INTR 0x400U
#define DONE 0x10000U
#define RXD 0x20000U
#define TXD 0x40000U
#define RXR 0x80000U
#define RXF 0x100000U

static const AthrillDeviceModelOps *m = &athrill_device_bcm2835_spi_model;
static void *dev;
static uint64 window = 0x200U;
static std_bool irq;
static AthrillDeviceGpioEdge select_edge[2];
static void *select_instance[2];

typedef struct {
	std_bool selected;
	uint32 count;
	uint8 last;
	uint8 key;
} Chip;
static Chip chips[2] = { { FALSE, 0U, 0U, 0x5AU }, { FALSE, 0U, 0U, 0xA5U } };

static void chip_select(void *instance, std_bool asserted)
{
	((Chip *)instance)->selected = asserted;
}
/* gives the byte back with some bits changed, so that each has its own answer */
static uint8 chip_exchange(void *instance, uint8 mosi)
{
	Chip *chip = instance;
	TEST_CHECK(chip->selected);
	chip->count++;
	chip->last = mosi;
	return mosi ^ chip->key;
}
static const AthrillDeviceSpiPeripheralOps chip_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceSpiPeripheralOps), chip_select, chip_exchange
};

static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)c; (void)index;
	*address = BASE;
	*size = window;
	return 0;
}
static const AthrillDeviceNodeOps node_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
	NULL, NULL, NULL, NULL, get_reg
};
static uint64 time_now(void *t)
{
	(void)t;
	return 0U;
}
static sint32 irq_set(void *t, AthrillDeviceIrqLine line, std_bool asserted)
{
	(void)t;
	TEST_CHECK(line.value == 118U);
	TEST_CHECK(irq != asserted);
	irq = asserted;
	return 0;
}
static sint32 get_interrupt(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)c; (void)name; (void)index;
	line->value = 118U;
	return 0;
}
static sint32 get_spi_peripheral(void *c, uint32 cs, const AthrillDeviceSpiPeripheralOps **ops, void **instance)
{
	(void)c;
	if (cs > 1U) {
		return -1;
	}
	*ops = &chip_ops;
	*instance = &chips[cs];
	return 0;
}
static sint32 get_gpio(void *c, const char *property, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)c;
	TEST_CHECK(strcmp(property, "cs-gpios") == 0);
	line->value = index;
	return 0;
}
static sint32 watch_gpio(void *c, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge callback, void *instance)
{
	(void)c;
	select_edge[line.value] = callback;
	select_instance[line.value] = instance;
	return 0;
}

static uint32 rd(uint32 offset)
{
	uint64 value = 0xDEADU;
	TEST_CHECK(m->mmio->read(dev, BASE + offset, 4U, &value) == 0);
	return (uint32)value;
}
static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(m->mmio->write(dev, BASE + offset, 4U, value) == 0);
}
static void cs_line(uint32 chip, std_bool level)
{
	select_edge[chip](select_instance[chip], level);
}

static void test_reset_values(void)
{
	TEST_CHECK(rd(CS) == 0x00041000U);
	TEST_CHECK(rd(FIFO) == 0U);
	TEST_CHECK(rd(CLK) == 0U);
	TEST_CHECK(rd(DLEN) == 0U);
	TEST_CHECK(rd(LTOH) == 1U);
	TEST_CHECK(rd(DC) == 0x30201020U);
}

static void test_registers(void)
{
	wr(CLK, 0x12345U);
	TEST_CHECK(rd(CLK) == 0x2345U);
	wr(DLEN, 0x10003U);
	TEST_CHECK(rd(DLEN) == 3U);
	wr(LTOH, 0x1FU);
	TEST_CHECK(rd(LTOH) == 0xFU);
	wr(DC, 0x01020304U);
	TEST_CHECK(rd(DC) == 0x01020304U);
	wr(CS, 0x00E0004FU | CLEAR);		/* the CLEAR bits read as 0 */
	TEST_CHECK(rd(CS) == (0x00E0004FU | TXD));
	wr(CS, DONE | RXD | RXR | RXF);		/* the flags are not for writing */
	TEST_CHECK(rd(CS) == TXD);
}

static void test_exchange(void)
{
	cs_line(0U, TRUE);
	cs_line(1U, TRUE);
	wr(CS, CLEAR);
	wr(FIFO, 0x111U);			/* waits for TA; one byte is taken */
	TEST_CHECK(chips[0].count == 0U);
	TEST_CHECK(rd(CS) == TXD);
	cs_line(0U, FALSE);
	TEST_CHECK(chips[0].selected && !chips[1].selected);
	wr(CS, TA);
	TEST_CHECK(chips[0].count == 1U && chips[0].last == 0x11U);
	TEST_CHECK(rd(CS) == (TA | DONE | RXD | TXD));
	wr(FIFO, 0x22U);
	TEST_CHECK(rd(FIFO) == (0x11U ^ 0x5AU));
	TEST_CHECK(rd(FIFO) == (0x22U ^ 0x5AU));
	TEST_CHECK(rd(CS) == (TA | DONE | TXD));
	TEST_CHECK(rd(FIFO) == 0U);
	wr(CS, 0U);
	TEST_CHECK(rd(CS) == TXD);
	cs_line(0U, TRUE);
	TEST_CHECK(!chips[0].selected);

	cs_line(1U, FALSE);			/* the other chip */
	wr(CS, TA);
	wr(FIFO, 0x33U);
	TEST_CHECK(chips[0].count == 2U && chips[1].count == 1U);
	TEST_CHECK(rd(FIFO) == (0x33U ^ 0xA5U));
	cs_line(1U, TRUE);
	wr(FIFO, 0x44U);			/* nobody answers */
	TEST_CHECK(rd(FIFO) == 0xFFU);
	wr(CS, 0U);
}

static void test_fifo_levels(void)
{
	uint32 i;

	cs_line(0U, FALSE);
	wr(CS, TA);
	for (i = 0U; i < 47U; i++) {
		wr(FIFO, i);
	}
	TEST_CHECK(rd(CS) == (TA | DONE | RXD | TXD));
	wr(FIFO, 47U);
	TEST_CHECK(rd(CS) == (TA | DONE | RXD | TXD | RXR));
	for (i = 48U; i < 64U; i++) {
		wr(FIFO, i);
	}
	TEST_CHECK(rd(CS) == (TA | DONE | RXD | TXD | RXR | RXF));
	chips[0].count = 0U;
	for (i = 64U; i < 127U; i++) {		/* no room for the answers: they wait */
		wr(FIFO, i);
	}
	TEST_CHECK(chips[0].count == 0U);
	TEST_CHECK(rd(CS) == (TA | RXD | TXD | RXR | RXF));
	wr(FIFO, 127U);
	TEST_CHECK(rd(CS) == (TA | RXD | RXR | RXF));
	wr(FIFO, 0xEEU);			/* lost */
	for (i = 0U; i < 128U; i++) {
		TEST_CHECK(rd(FIFO) == (i ^ 0x5AU));
	}
	TEST_CHECK(chips[0].count == 64U);
	TEST_CHECK(rd(CS) == (TA | DONE | TXD));

	wr(FIFO, 1U);
	wr(CS, TA | 0x20U);			/* CLEAR_RX */
	TEST_CHECK(rd(CS) == (TA | DONE | TXD));
	wr(CS, 0U);
	wr(FIFO, 1U);
	wr(CS, 0x10U);				/* CLEAR_TX */
	chips[0].count = 0U;
	wr(CS, TA);
	TEST_CHECK(chips[0].count == 0U);
	wr(CS, 0U);
	cs_line(0U, TRUE);
}

static void test_interrupts(void)
{
	uint32 i;

	wr(CS, TA);
	TEST_CHECK(!irq);
	wr(CS, TA | INTD);			/* nothing to send: done */
	TEST_CHECK(irq);
	wr(CS, INTD);
	TEST_CHECK(!irq);
	wr(CS, TA | INTR);
	for (i = 0U; i < 47U; i++) {
		wr(FIFO, i);
	}
	TEST_CHECK(!irq);
	wr(FIFO, 47U);
	TEST_CHECK(irq);
	(void)rd(FIFO);
	TEST_CHECK(!irq);
	wr(FIFO, 48U);
	TEST_CHECK(irq);
	wr(CS, INTR);				/* RXR needs TA */
	TEST_CHECK(!irq);
	TEST_CHECK(rd(CS) == (INTR | RXD | TXD));
	wr(CS, TA | INTD);
	TEST_CHECK(irq);
	TEST_CHECK(m->reset(dev) == 0);
	TEST_CHECK(!irq);
	test_reset_values();
}

static void test_bad_accesses(void)
{
	uint64 value;

	TEST_CHECK(m->mmio->read(dev, BASE + FIFO, 1U, &value) != 0);
	TEST_CHECK(m->mmio->read(dev, BASE + 2U, 4U, &value) != 0);
	TEST_CHECK(m->mmio->read(dev, BASE + 0x18U, 4U, &value) != 0);
	TEST_CHECK(m->mmio->write(dev, BASE + FIFO, 2U, 0U) != 0);
	TEST_CHECK(m->mmio->write(dev, BASE - 4U, 4U, 0U) != 0);
}

/* With DMA: the requests, answered at once like the DMA controller does when `answering` */
static std_bool request[2];			/* 0: tx, 1: rx */
static std_bool answering;
static uint32 sent, received;			/* bytes */
static uint32 length;

static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	(void)c; (void)index;
	*value = 0U;
	return (strcmp(name, "dmas") == 0) ? 0 : -1;
}
static uint32 pattern(uint32 at)
{
	return (at & 0xFFU) | (((at + 1U) & 0xFFU) << 8) | (((at + 2U) & 0xFFU) << 16) | (((at + 3U) & 0xFFU) << 24);
}
static sint32 dma_request(void *c, const char *name, std_bool asserted)
{
	uint32 i = (strcmp(name, "tx") == 0) ? 0U : 1U;
	static std_bool busy[2];

	(void)c;
	TEST_CHECK(i == 0U || strcmp(name, "rx") == 0);
	TEST_CHECK(request[i] != asserted);
	request[i] = asserted;
	if (!answering || busy[i]) {
		return 0;
	}
	busy[i] = TRUE;
	while (request[0] && (i == 0U)) {
		uint32 at = sent;
		sent += 4U;
		wr(FIFO, pattern(at));
	}
	while (request[1] && (i == 1U)) {
		uint32 left = length - received;
		uint32 mask = (left >= 4U) ? 0xFFFFFFFFU : ((1U << (8U * left)) - 1U);
		uint32 at = received;
		received += 4U;
		TEST_CHECK(rd(FIFO) == ((pattern(at) ^ 0x5A5A5A5AU) & mask));
	}
	busy[i] = FALSE;
	return 0;
}

static void test_dma(void)
{
	TEST_CHECK(!request[0] && !request[1]);
	cs_line(0U, FALSE);
	chips[0].count = 0U;
	wr(DLEN, 6U);
	wr(CS, DMAEN | CLEAR);
	TEST_CHECK(!request[0]);			/* not active */
	wr(CS, DMAEN | TA);
	TEST_CHECK(request[0] && !request[1]);
	wr(FIFO, 0x04030201U);
	TEST_CHECK(chips[0].count == 4U && request[0] && request[1]);
	TEST_CHECK(rd(FIFO) == (0x04030201U ^ 0x5A5A5A5AU) && !request[1]);
	wr(FIFO, 0xFFFF0605U);				/* only two of them are of the transfer */
	TEST_CHECK(chips[0].count == 6U && !request[0] && request[1]);
	TEST_CHECK((rd(CS) & DONE) != 0U);
	TEST_CHECK(rd(FIFO) == 0x5C5FU && !request[1]);
	wr(CS, 0U);

	/* what comes back is thrown away with CLEAR_RX, so that the transfer goes on */
	wr(DLEN, 160U);				/* more than both FIFOs hold */
	wr(CS, DMAEN | TA);
	while (request[0]) {
		wr(FIFO, 0U);
	}
	TEST_CHECK(chips[0].count == (6U + 64U) && request[1]);
	wr(CS, DMAEN | TA | 0x20U);
	TEST_CHECK(request[0]);
	while (request[0]) {
		wr(FIFO, 0U);
	}
	TEST_CHECK(chips[0].count == (6U + 128U));
	wr(CS, DMAEN | TA | 0x20U);
	TEST_CHECK(chips[0].count == (6U + 160U) && !request[0]);
	wr(CS, DMAEN | CLEAR);
	TEST_CHECK(!request[1]);

	/* a whole transfer in the write that starts it */
	answering = TRUE;
	length = 1518U;
	chips[0].count = 0U;
	wr(DLEN, length);
	wr(CS, DMAEN | TA);
	TEST_CHECK(chips[0].count == length && sent == 1520U && received == 1520U);
	TEST_CHECK((rd(CS) & (DONE | RXD)) == DONE);
	wr(CS, 0U);
	cs_line(0U, TRUE);
	TEST_CHECK(m->reset(dev) == 0 && !request[0] && !request[1]);
}

int main(void)
{
	static AthrillDeviceNodeOps dma_ops;
	static AthrillDeviceTargetOps target;
	static AthrillDeviceNode node;
	static AthrillDeviceResourceOps resources;
	AthrillDeviceCreateArgs create;
	AthrillDeviceConnectArgs connect;
	AthrillDeviceTickResult tick;

	target.time_now = time_now;
	target.irq_set = irq_set;
	node.path = "/spi@fe204000";
	node.matched_compatible = "brcm,bcm2835-spi";
	node.ops = &node_ops;
	memset(&create, 0, sizeof(create));
	create.node = &node;
	create.target_ops = &target;
	window = 0x14U;
	TEST_CHECK(m->create(&create, &dev) != 0);
	window = 0x200U;
	TEST_CHECK(m->create(&create, &dev) == 0);
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	resources.get_spi_peripheral = get_spi_peripheral;
	resources.get_gpio = get_gpio;
	resources.watch_gpio = watch_gpio;
	memset(&connect, 0, sizeof(connect));
	connect.resources = &resources;
	TEST_CHECK(m->connect(dev, &connect) == 0);
	TEST_CHECK(m->reset(dev) == 0);
	TEST_CHECK(m->tick(dev, 0U, &tick) == 0);
	TEST_CHECK(tick.next_event_interval == ATHRILL_DEVICE_NO_EVENT);

	test_reset_values();
	test_registers();
	test_exchange();
	test_fifo_levels();
	test_interrupts();
	test_bad_accesses();
	m->destroy(dev);

	dma_ops = node_ops;
	dma_ops.get_u32 = get_u32;
	node.ops = &dma_ops;
	resources.dma_request = dma_request;
	TEST_CHECK(m->create(&create, &dev) == 0);
	TEST_CHECK(m->connect(dev, &connect) == 0 && m->reset(dev) == 0);
	test_dma();
	m->destroy(dev);
	printf("test_bcm2835_spi: PASS\n");
	return 0;
}
