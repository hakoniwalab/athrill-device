/* DesignWare I2C master. The chip reports the calls it sees on the bus.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define BASE 0x1000U
#define CON 0x00U
#define TAR 0x04U
#define DATA 0x10U
#define STAT 0x2CU
#define MASK 0x30U
#define RAW 0x34U
#define RX_TL 0x38U
#define TX_TL 0x3CU
#define CLEAR 0x40U
#define EN 0x6CU
#define STATUS 0x70U
#define TXFLR 0x74U
#define RXFLR 0x78U
#define SOURCE 0x80U
#define READ 0x100U
#define STOP 0x200U
#define RESTART 0x400U
#define FIRST 0x800U
#define BLOCK 4U
#define ABORT 2U
#define TX_ABRT 0x40U
#define ACTIVITY 0x100U
#define STOP_DET 0x200U
#define START_DET 0x400U

static const AthrillDeviceModelOps *m = &athrill_device_dw_i2c_model;
static void *dev;
static uint64 window = 0x200U;
static std_bool irq;
static std_bool refuse;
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
	return !refuse;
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
	if (address != 0x20U) {
		return -1;
	}
	*ops = &chip_ops;
	*instance = seen;
	return 0;
}

static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)c;
	(void)index;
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
	(void)c;
	(void)name;
	(void)index;
	line->value = 117U;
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

static void begin(uint32 con)
{
	TEST_CHECK(m->reset(dev) == 0);
	seen[0] = '\0';
	refuse = FALSE;
	next_byte = 0U;
	wr(CON, con);
	wr(TAR, 0x20U);
	wr(EN, 1U);
}

static void test_registers(void)
{
	static const struct {
		uint32 offset, reset, written, minimum;
	} registers[] = {
		{CON, 0x65U, 0x3FFU, 4U}, {TAR, 0x55U, 0xFFFU, 0U}, {8U, 0x55U, 0x3FFU, 0U},
		{0x14U, 0x28U, 0xFFFFU, 6U}, {0x18U, 0x2FU, 0xFFFFU, 8U},
		{0x1CU, 6U, 0xFFFFU, 6U}, {0x20U, 0xDU, 0xFFFFU, 8U},
		{0x7CU, 1U, 0xFFFFFFU, 0U}, {0x84U, 0U, 1U, 0U}, {0x94U, 0x64U, 0xFFU, 0U},
		{0xA0U, 7U, 0xFFU, 1U}
	};
	static const struct {
		uint32 offset, value;
	} readonly[] = {
		{STAT, 0U}, {RAW, 0U}, {STATUS, 6U}, {TXFLR, 0U}, {RXFLR, 0U}, {SOURCE, 0U},
		{0x9CU, 0U}, {0xF4U, 0x1F1FEAU}, {0xF8U, 0x3230322AU}, {0xFCU, 0x44570140U},
		{0xCU, 0U}, {0x24U, 0U}, {0xA4U, 0U}, {0x100U, 0U}, {0x1FCU, 0U}
	};
	uint64 value;

	TEST_CHECK(rd(MASK) == 0x8FFU && rd(EN) == 0U);
	TEST_CHECK(rd(RX_TL) == 0U && rd(TX_TL) == 0U);
	TEST_CHECK(rd(0x88U) == 0U && rd(0x8CU) == 0U && rd(0x90U) == 0U && rd(0x98U) == 1U);
	for (uint32 i = 0U; i < sizeof(readonly) / sizeof(readonly[0]); i++) {
		wr(readonly[i].offset, UINT32_MAX);
		TEST_CHECK(rd(readonly[i].offset) == readonly[i].value);
	}
	for (uint32 i = 0U; i < sizeof(registers) / sizeof(registers[0]); i++) {
		uint32 offset = registers[i].offset;
		TEST_CHECK(rd(offset) == registers[i].reset);
		wr(offset, UINT32_MAX);
		TEST_CHECK(rd(offset) == registers[i].written);
		wr(offset, 0U);
		TEST_CHECK(rd(offset) == registers[i].minimum);
	}
	wr(EN, UINT32_MAX);
	TEST_CHECK(rd(EN) == 5U && rd(0x9CU) == 1U);
	for (uint32 i = 0U; i < sizeof(registers) / sizeof(registers[0]); i++) {
		wr(registers[i].offset, UINT32_MAX);
		TEST_CHECK(rd(registers[i].offset) == registers[i].minimum);
	}
	wr(MASK, UINT32_MAX);
	wr(RX_TL, 0x121U);
	wr(TX_TL, 0x11FU);
	wr(0x88U, UINT32_MAX);
	wr(0x8CU, UINT32_MAX);
	wr(0x90U, 0x35U);
	wr(0x98U, 2U);
	TEST_CHECK(rd(MASK) == 0x1FFFU && rd(RX_TL) == 32U && rd(TX_TL) == 31U);
	TEST_CHECK(rd(0x88U) == 3U && rd(0x8CU) == 31U && rd(0x90U) == 21U && rd(0x98U) == 0U);
	TEST_CHECK(m->mmio->read(dev, BASE + DATA, 1U, &value) == -1);
	TEST_CHECK(m->mmio->read(dev, BASE + DATA, 8U, &value) == -1);
	TEST_CHECK(m->mmio->read(dev, BASE + window, 4U, &value) == -1);
	TEST_CHECK(m->mmio->write(dev, BASE - 4U, 4U, 0U) == -1);
	TEST_CHECK(m->mmio->write(dev, BASE + 2U, 4U, 0U) == -1);
	TEST_CHECK(m->mmio->write(dev, BASE + DATA, 2U, 0U) == -1);
}

static void test_starts(void)
{
	begin(0x65U);
	wr(DATA, 'a');
	wr(DATA, 'b' | RESTART);
	TEST_CHECK(rd(STATUS) == 0x27U);
	TEST_CHECK(rd(RAW) == (ACTIVITY | START_DET | 16U));
	TEST_CHECK(rd(0x5CU) == 0U && rd(CLEAR) == 0U);
	TEST_CHECK(rd(RAW) == (ACTIVITY | 16U));
	wr(DATA, READ);
	wr(DATA, READ);
	wr(DATA, READ | RESTART);
	wr(DATA, 'c' | STOP);
	TEST_CHECK(strcmp(seen, "WaWbR..R.WcP") == 0);
	TEST_CHECK(rd(STATUS) == 14U);
	TEST_CHECK(rd(DATA) == FIRST && rd(DATA) == 1U && rd(DATA) == (FIRST | 2U));
	TEST_CHECK(rd(RAW) == (ACTIVITY | START_DET | STOP_DET | 16U));
	TEST_CHECK(rd(0x64U) == 0U && rd(0x60U) == 0U && rd(0x5CU) == 0U);
	TEST_CHECK(rd(RAW) == 16U);
	begin(0x45U);
	wr(DATA, 'a');
	wr(DATA, 'b' | RESTART);
	wr(DATA, READ | STOP);
	TEST_CHECK(strcmp(seen, "WaPWbPR.P") == 0);
	TEST_CHECK(rd(DATA) == FIRST);
}

static void test_interrupts(void)
{
	begin(0x165U);
	TEST_CHECK(rd(RAW) == 16U && rd(STAT) == 16U && irq);
	wr(MASK, 4U);
	TEST_CHECK(!irq);
	wr(RX_TL, 1U);
	wr(DATA, READ);
	TEST_CHECK(!irq);
	wr(DATA, READ);
	TEST_CHECK(irq && rd(STAT) == 4U);
	TEST_CHECK(rd(CLEAR) == 0U && irq);
	TEST_CHECK(rd(DATA) == FIRST && !irq);
	wr(RX_TL, 0U);
	TEST_CHECK(irq && rd(DATA) == 1U && !irq);
	wr(MASK, 1U);
	TEST_CHECK(rd(DATA) == 0U && irq);
	wr(0x44U, 0U);
	TEST_CHECK(irq && rd(0x44U) == 0U && !irq);
	wr(MASK, 16U);
	wr(EN, 1U | BLOCK);
	wr(DATA, 'x');
	TEST_CHECK(!irq);
	wr(TX_TL, 1U);
	TEST_CHECK(irq);
	wr(TX_TL, 0U);
	TEST_CHECK(!irq);
	wr(EN, 1U);
	TEST_CHECK(irq && strcmp(seen, "R..Wx") == 0);
	wr(EN, 0U);
	TEST_CHECK(!irq && strcmp(seen, "R..WxP") == 0);
	TEST_CHECK(rd(RAW) == (START_DET | STOP_DET));
}

static void test_fifos(void)
{
	begin(0x65U);
	wr(EN, 1U | BLOCK);
	for (uint32 i = 0U; i < 32U; i++) {
		wr(DATA, 'a' + i);
	}
	wr(DATA, STOP);
	TEST_CHECK(rd(TXFLR) == 32U && rd(STATUS) == 0U && rd(RAW) == 8U);
	TEST_CHECK(rd(0x4CU) == 0U && rd(RAW) == 0U);
	wr(EN, 1U);
	TEST_CHECK(rd(TXFLR) == 0U && strlen(seen) == 33U);
	for (uint32 i = 0U; i < 32U; i++) {
		TEST_CHECK(seen[i + 1U] == (char)('a' + i));
	}
	for (uint32 i = 0U; i < 33U; i++) {
		wr(DATA, READ | (i == 32U ? STOP : 0U));
	}
	TEST_CHECK(rd(RXFLR) == 32U && rd(STATUS) == 30U && next_byte == 33U);
	TEST_CHECK((rd(RAW) & 6U) == 6U && rd(0x48U) == 0U && (rd(RAW) & 6U) == 4U);
	wr(RX_TL, 32U);
	TEST_CHECK(!(rd(RAW) & 4U));
	for (uint32 i = 0U; i < 32U; i++) {
		TEST_CHECK(rd(DATA) == (i | (i == 0U ? FIRST : 0U)));
	}
	begin(0x265U);
	for (uint32 i = 0U; i < 32U; i++) {
		wr(DATA, READ);
	}
	wr(DATA, READ | RESTART);
	wr(DATA, READ | STOP);
	wr(DATA, 'x' | STOP);
	TEST_CHECK(rd(TXFLR) == 3U && next_byte == 32U);
	TEST_CHECK(rd(DATA) == FIRST && rd(TXFLR) == 2U);
	TEST_CHECK(rd(DATA) == 1U && rd(TXFLR) == 0U && next_byte == 34U);
	TEST_CHECK(rd(RXFLR) == 32U && rd(STATUS) == 30U);
	for (uint32 i = 2U; i < 34U; i++) {
		TEST_CHECK(rd(DATA) == (i | (i == 32U ? FIRST : 0U)));
	}
	TEST_CHECK(!(rd(RAW) & 2U) && !strcmp(seen + strlen(seen) - 7U, "R..PWxP"));
}

static void test_abort(void)
{
	begin(0x65U);
	wr(DATA, READ);
	refuse = TRUE;
	wr(EN, 1U | BLOCK);
	wr(DATA, 'a');
	wr(DATA, READ);
	wr(DATA, 'b');
	wr(EN, 1U);
	TEST_CHECK(strcmp(seen, "R.WP") == 0);
	TEST_CHECK(rd(SOURCE) == (1U | (2U << 23)) && rd(STATUS) == 6U);
	TEST_CHECK(rd(RAW) == (TX_ABRT | STOP_DET | START_DET | ACTIVITY | 16U));
	wr(DATA, 'x');
	TEST_CHECK(rd(TXFLR) == 0U && strcmp(seen, "R.WP") == 0);
	TEST_CHECK(rd(0x54U) == 0U && rd(SOURCE) == 0U && !(rd(RAW) & TX_ABRT));
	refuse = FALSE;
	wr(DATA, 'x');
	wr(EN, 1U | ABORT);
	TEST_CHECK(rd(EN) == 1U && rd(SOURCE) == 0x10000U && strcmp(seen, "R.WPWxP") == 0);
	TEST_CHECK(rd(CLEAR) == 0U && rd(SOURCE) == 0U);
	wr(EN, 1U | ABORT);
	TEST_CHECK(rd(RAW) == 16U);
	wr(EN, 1U | BLOCK);
	for (uint32 i = 0U; i < 33U; i++) {
		wr(DATA, READ);
	}
	wr(EN, 1U | ABORT);
	TEST_CHECK(rd(SOURCE) == (0x10000U | (32U << 23)));
	TEST_CHECK(rd(RAW) == (TX_ABRT | STOP_DET | 16U | 8U));
	wr(EN, 0U);
	TEST_CHECK(rd(SOURCE) == 0x10000U && rd(RAW) == (TX_ABRT | STOP_DET));
	wr(EN, 1U);
	wr(DATA, 'y' | STOP);
	TEST_CHECK(strcmp(seen, "R.WPWxPWyP") == 0);
	wr(EN, 0U);
	TEST_CHECK(rd(RAW) == (TX_ABRT | STOP_DET | START_DET));
	TEST_CHECK(rd(CLEAR) == 0U && rd(SOURCE) == 0U);
	wr(EN, ABORT);
	TEST_CHECK(rd(EN) == 0U && rd(RAW) == 0U);
}

static void test_unsupported(void)
{
	static const struct {
		uint32 con, tar, cause;
	} cases[] = {
		{0x65U, 0x21U, 1U}, {0x75U, 0x20U, 2U}, {0x65U, 0x820U, 16U},
		{0x65U, 0xC20U, 16U}, {0x64U, 0x20U, 0x800U}
	};
	for (uint32 i = 0U; i < sizeof(cases) / sizeof(cases[0]); i++) {
		begin(cases[i].con);
		wr(EN, 0U);
		wr(TAR, cases[i].tar);
		wr(DATA, 'a');
		wr(EN, 1U);
		wr(DATA, READ | STOP);
		TEST_CHECK(rd(SOURCE) == cases[i].cause && !seen[0]);
		TEST_CHECK((rd(RAW) & (TX_ABRT | STOP_DET)) == (TX_ABRT | STOP_DET));
		TEST_CHECK(rd(0x50U) == 0U && rd(0x58U) == 0U && rd(0x68U) == 0U && rd(0xA8U) == 0U);
	}
}

int main(void)
{
	static AthrillDeviceTargetOps target = { .irq_set = irq_set };
	static AthrillDeviceNode node = { .path = "/i2c@1000", .ops = &node_ops };
	static AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .get_i2c_peripheral = get_i2c_peripheral
	};
	AthrillDeviceCreateArgs create = { .node = &node, .target_ops = &target };
	AthrillDeviceConnectArgs connect = { .resources = &resources };

	window = 0xFFU;
	TEST_CHECK(m->create(&create, &dev) == -1);
	window = 0x200U;
	TEST_CHECK(m->create(&create, &dev) == 0);
	TEST_CHECK(m->connect(dev, &connect) == 0);
	TEST_CHECK(m->reset(dev) == 0);
	test_registers();
	test_starts();
	test_interrupts();
	test_fifos();
	test_abort();
	test_unsupported();
	m->destroy(dev);
	printf("test_dw_i2c: PASS\n");
	return 0;
}
