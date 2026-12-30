/*
 * The Raspberry Pi's I2C model (src/models/bcm2835_i2c.c) and the Raspberry Pi
 * Mouse's pulse counter (raspimouse_pulse_counter.c). Expected values are
 * worked out from Broadcom's "BCM2711 ARM Peripherals" chapter 3, the models'
 * descriptions and the use in Linux's driver, not from running them.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define BASE 0xFE804000ULL
#define C 0x00U
#define S 0x04U
#define DLEN 0x08U
#define A 0x0CU
#define FIFO 0x10U
#define DIV 0x14U
#define DEL 0x18U
#define CLKT 0x1CU
#define READ 1U
#define CLEAR 0x30U
#define ST 0x80U
#define INTD 0x100U
#define INTT 0x200U
#define INTR 0x400U
#define I2CEN 0x8000U
#define TA 1U
#define DONE 2U
#define TXW 4U
#define RXR 8U
#define TXD 0x10U
#define RXD 0x20U
#define TXE 0x40U
#define RXF 0x80U
#define ERR 0x100U

static const AthrillDeviceModelOps *m = &athrill_device_bcm2835_i2c_model;
static const AthrillDeviceModelOps *counter = &athrill_device_raspimouse_pulse_counter_model;
static void *dev;
static void *counter_dev;
static AthrillDeviceGpioEdge pulse_edge;
static void *pulse_instance;
static uint64 window = 0x1000U;
static std_bool irq;

/* what the chip at 0x20 saw: S or R for a START, P for a STOP, bytes as they are */
static char seen[256];
static uint8 next_byte;

static void note(char c)
{
	size_t length = strlen(seen);
	TEST_CHECK(length < sizeof(seen) - 1U);
	seen[length] = c;
	seen[length + 1U] = '\0';
}
static std_bool chip_start(void *instance, std_bool read)
{
	(void)instance;
	note(read ? 'R' : 'W');
	return TRUE;
}
static void chip_write(void *instance, uint8 data)
{
	(void)instance;
	note((char)data);
}
static uint8 chip_read(void *instance)
{
	(void)instance;
	note('.');
	return next_byte++;
}
static void chip_stop(void *instance)
{
	(void)instance;
	note('P');
}
static const AthrillDeviceI2cPeripheralOps chip_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceI2cPeripheralOps),
	NULL, chip_start, chip_write, chip_read, chip_stop
};
static sint32 get_i2c_peripheral(void *c, uint16 address, const AthrillDeviceI2cPeripheralOps **ops, void **instance)
{
	(void)c;
	if (address == 0x20U) {
		*ops = &chip_ops;
		*instance = seen;
		return 0;
	}
	if (address == 0x10U) {
		*ops = counter->i2c;
		*instance = counter_dev;
		return 0;
	}
	return -1;
}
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
static sint32 irq_set(void *t, AthrillDeviceIrqLine line, std_bool asserted)
{
	(void)t;
	TEST_CHECK(line.value == 117U);
	TEST_CHECK(irq != asserted);
	irq = asserted;
	return 0;
}
static sint32 get_interrupt(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)c; (void)name; (void)index;
	line->value = 117U;
	return 0;
}
static sint32 get_gpio(void *c, const char *property, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)c;
	TEST_CHECK(strcmp(property, "pulse-gpios") == 0 && index == 0U);
	line->value = 12U;
	return 0;
}
static sint32 no_gpio(void *c, const char *property, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)c; (void)property; (void)index; (void)line;
	return -1;
}
static sint32 watch_gpio(void *c, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge callback, void *instance)
{
	(void)c;
	TEST_CHECK(line.value == 12U);
	pulse_edge = callback;
	pulse_instance = instance;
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
static void begin(uint32 address, uint32 length, uint32 control)
{
	wr(A, address);
	wr(DLEN, length);
	wr(C, I2CEN | ST | control);
}
static void clean(void)
{
	wr(C, CLEAR);
	wr(S, ERR | DONE);
	TEST_CHECK(rd(S) == (TXD | TXE));
	TEST_CHECK(!irq);
	seen[0] = '\0';
}

static void test_reset_values(void)
{
	TEST_CHECK(rd(C) == 0U);
	TEST_CHECK(rd(S) == (TXD | TXE));
	TEST_CHECK(rd(DLEN) == 0U);
	TEST_CHECK(rd(A) == 0U);
	TEST_CHECK(rd(FIFO) == 0U);
	TEST_CHECK(rd(DIV) == 0x5DCU);
	TEST_CHECK(rd(DEL) == 0x00300030U);
	TEST_CHECK(rd(CLKT) == 0x40U);
}

static void test_registers(void)
{
	wr(DIV, 0x11388U);
	TEST_CHECK(rd(DIV) == 0x1388U);
	wr(DEL, 0x01380400U);
	TEST_CHECK(rd(DEL) == 0x01380400U);
	wr(CLKT, 0U);
	TEST_CHECK(rd(CLKT) == 0U);
	wr(A, 0xFFU);
	TEST_CHECK(rd(A) == 0x7FU);
	wr(DLEN, 0x10005U);
	TEST_CHECK(rd(DLEN) == 5U);
	wr(C, 0xFFFFFFFFU & ~ST);		/* CLEAR and what is not there read as 0 */
	TEST_CHECK(rd(C) == (I2CEN | INTR | INTT | INTD | READ));
	clean();
}

static void test_write(void)
{
	begin(0x20U, 3U, 0U);
	TEST_CHECK(rd(C) == I2CEN);		/* ST reads as 0 */
	TEST_CHECK(rd(S) == (TA | TXW | TXD | TXE));
	wr(FIFO, 'a');
	TEST_CHECK(rd(DLEN) == 2U);		/* what is left */
	wr(FIFO, 'b');
	TEST_CHECK(rd(S) == (TA | TXW | TXD | TXE));
	wr(FIFO, 'c');
	TEST_CHECK(strcmp(seen, "Wabc") == 0);
	TEST_CHECK(rd(S) == (DONE | TXD | TXE));
	TEST_CHECK(strcmp(seen, "WabcP") == 0);
	TEST_CHECK(rd(DLEN) == 0U);
	wr(S, DONE);
	TEST_CHECK(rd(DLEN) == 3U);
	TEST_CHECK(rd(S) == (TXD | TXE));
	seen[0] = '\0';

	/* filled before the START, with one byte too many */
	wr(FIFO, 'd');
	wr(FIFO, 'e');
	TEST_CHECK(rd(S) == TXD);
	begin(0x20U, 1U, INTD);
	TEST_CHECK(irq);
	TEST_CHECK(strcmp(seen, "WdP") == 0);
	TEST_CHECK(rd(S) == (DONE | TXD));
	clean();
}

static void test_read(void)
{
	uint32 i;

	next_byte = 0x40U;
	begin(0x20U, 2U, READ);
	TEST_CHECK(strcmp(seen, "R..P") == 0);
	TEST_CHECK(rd(S) == (DONE | RXD | TXD | TXE));
	TEST_CHECK(rd(FIFO) == 0x40U);
	TEST_CHECK(rd(FIFO) == 0x41U);
	TEST_CHECK(rd(S) == (DONE | TXD | TXE));
	clean();

	/* more than the FIFO holds */
	next_byte = 0U;
	begin(0x20U, 20U, READ | INTR | INTD);
	TEST_CHECK(irq);
	TEST_CHECK(rd(DLEN) == 4U);
	TEST_CHECK(rd(S) == (TA | RXR | RXD | RXF | TXD | TXE));
	for (i = 0U; i < 3U; i++) {
		TEST_CHECK(rd(FIFO) == i);
	}
	TEST_CHECK((rd(S) & (DONE | TA)) == TA);
	TEST_CHECK(rd(FIFO) == 3U);
	TEST_CHECK(rd(S) == (DONE | RXD | RXF | TXD | TXE));
	for (i = 4U; i < 20U; i++) {
		TEST_CHECK(rd(FIFO) == i);
	}
	TEST_CHECK(rd(FIFO) == 0U);
	clean();
}

static void test_repeated_start(void)
{
	begin(0x20U, 1U, INTT);
	TEST_CHECK(irq);			/* asks for the byte */
	wr(FIFO, 'r');
	TEST_CHECK(!irq);
	begin(0x20U, 1U, READ | INTR | INTD);
	TEST_CHECK(irq);
	TEST_CHECK(strcmp(seen, "WrR.P") == 0);	/* no STOP between */
	clean();
	/* firmware looks at S between them: two transfers */
	begin(0x20U, 1U, 0U);
	wr(FIFO, 'r');
	TEST_CHECK((rd(S) & DONE) != 0U);
	begin(0x20U, 1U, READ);
	TEST_CHECK(strcmp(seen, "WrPR.P") == 0);
	clean();
	/* another chip: the first one gets its STOP */
	begin(0x20U, 1U, 0U);
	wr(FIFO, 'r');
	begin(0x10U, 1U, READ);
	TEST_CHECK(strcmp(seen, "WrP") == 0);
	clean();
}

static void test_no_answer(void)
{
	begin(0x33U, 1U, INTT | INTD);
	TEST_CHECK(rd(S) == (TA | TXW | TXD | TXE));
	wr(FIFO, 1U);
	TEST_CHECK(irq);
	TEST_CHECK(rd(S) == (ERR | DONE | TXD | TXE));
	clean();
	begin(0x33U, 1U, READ | INTD);
	TEST_CHECK(irq);
	TEST_CHECK(rd(S) == (ERR | DONE | TXD | TXE));
	wr(S, DONE);
	TEST_CHECK(!irq);
	TEST_CHECK(rd(S) == (ERR | TXD | TXE));
	clean();
	begin(0x33U, 0U, INTD);			/* only the address */
	TEST_CHECK((rd(S) & (ERR | DONE)) == (ERR | DONE));
	clean();
	begin(0x20U, 0U, INTD);
	TEST_CHECK((rd(S) & (ERR | DONE)) == DONE);
	TEST_CHECK(strcmp(seen, "WP") == 0);
	clean();
}

static void test_switched_off(void)
{
	begin(0x20U, 2U, INTT);
	wr(FIFO, 'x');
	TEST_CHECK(irq);
	wr(C, INTT);				/* without I2CEN */
	TEST_CHECK(!irq);
	TEST_CHECK(strcmp(seen, "WxP") == 0);
	TEST_CHECK(rd(S) == (TXD | TXE));
	seen[0] = '\0';
	begin(0x20U, 2U, INTT);
	TEST_CHECK(irq);
	TEST_CHECK(m->reset(dev) == 0);
	TEST_CHECK(!irq);
	test_reset_values();
	seen[0] = '\0';
}

/* as Linux does i2c_smbus_read_byte_data and i2c_smbus_write_byte_data */
static uint32 counter_byte(uint32 number)
{
	uint32 value;

	begin(0x10U, 1U, INTT);
	wr(FIFO, number);
	begin(0x10U, 1U, READ | INTR | INTD);
	TEST_CHECK(rd(S) == (DONE | RXD | TXD | TXE));
	value = rd(FIFO);
	clean();
	return value;
}
static void counter_set(uint32 number, uint32 value)
{
	begin(0x10U, 2U, INTT | INTD);
	wr(FIFO, number);
	wr(FIFO, value);
	TEST_CHECK(rd(S) == (DONE | TXD | TXE));
	clean();
}
static uint32 count(void)
{
	return (counter_byte(0x10U) << 8) | counter_byte(0x11U);
}

static void test_counter(void)
{
	uint32 i;

	TEST_CHECK(count() == 0U);
	for (i = 0U; i < 300U; i++) {
		pulse_edge(pulse_instance, TRUE);
		pulse_edge(pulse_instance, FALSE);
	}
	TEST_CHECK(counter_byte(0x10U) == 1U);
	TEST_CHECK(counter_byte(0x11U) == 44U);
	counter_set(0x10U, 0xFFU);
	TEST_CHECK(count() == 0xFF2CU);
	counter_set(0x11U, 0xFFU);
	TEST_CHECK(count() == 0xFFFFU);
	pulse_edge(pulse_instance, TRUE);
	TEST_CHECK(count() == 0U);
	counter_set(0x12U, 7U);			/* no such register */
	TEST_CHECK(counter_byte(0x12U) == 0U);
	TEST_CHECK(count() == 0U);
	pulse_edge(pulse_instance, TRUE);
	TEST_CHECK(counter->reset(counter_dev) == 0);
	TEST_CHECK(count() == 0U);
}

static void test_bad_accesses(void)
{
	uint64 value;

	TEST_CHECK(m->mmio->read(dev, BASE + FIFO, 1U, &value) != 0);
	TEST_CHECK(m->mmio->read(dev, BASE + 0x20U, 4U, &value) != 0);
	TEST_CHECK(m->mmio->write(dev, BASE + 2U, 4U, 0U) != 0);
	TEST_CHECK(m->mmio->write(dev, BASE - 4U, 4U, 0U) != 0);
}

int main(void)
{
	static AthrillDeviceTargetOps target;
	static AthrillDeviceNode node;
	static AthrillDeviceResourceOps resources;
	AthrillDeviceCreateArgs create;
	AthrillDeviceConnectArgs connect;

	target.irq_set = irq_set;
	node.path = "/i2c@fe804000";
	node.matched_compatible = "brcm,bcm2835-i2c";
	node.ops = &node_ops;
	memset(&create, 0, sizeof(create));
	create.node = &node;
	create.target_ops = &target;
	window = 0x1CU;
	TEST_CHECK(m->create(&create, &dev) != 0);
	window = 0x1000U;
	TEST_CHECK(m->create(&create, &dev) == 0);
	TEST_CHECK(counter->create(&create, &counter_dev) == 0);
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	resources.get_i2c_peripheral = get_i2c_peripheral;
	resources.watch_gpio = watch_gpio;
	resources.get_gpio = no_gpio;
	memset(&connect, 0, sizeof(connect));
	connect.resources = &resources;
	TEST_CHECK(counter->connect(counter_dev, &connect) != 0);
	resources.get_gpio = get_gpio;
	TEST_CHECK(counter->connect(counter_dev, &connect) == 0);
	TEST_CHECK(m->connect(dev, &connect) == 0);
	TEST_CHECK(counter->reset(counter_dev) == 0);
	TEST_CHECK(m->reset(dev) == 0);

	test_reset_values();
	test_registers();
	test_write();
	test_read();
	test_repeated_start();
	test_no_answer();
	test_switched_off();
	test_counter();
	test_bad_accesses();
	m->destroy(dev);
	counter->destroy(counter_dev);
	printf("test_bcm2835_i2c: PASS\n");
	return 0;
}
