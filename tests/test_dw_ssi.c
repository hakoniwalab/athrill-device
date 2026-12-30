/* DesignWare SPI, with two chips that record the bytes they receive.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <string.h>

#define BASE 0x1000U
#define CTRL 0x00U
#define EN 0x08U
#define SER 0x10U
#define BAUD 0x14U
#define TXTL 0x18U
#define RXTL 0x1CU
#define TX 0x20U
#define RX 0x24U
#define SR 0x28U
#define IMR 0x2CU
#define ISR 0x30U
#define RAW 0x34U
#define ICR 0x48U
#define DMACR 0x4CU
#define DMATDLR 0x50U
#define DMARDLR 0x54U
#define DR 0x60U
#define LAST 0xECU

static const AthrillDeviceModelOps *m = &athrill_device_dw_ssi_model;
static void *dev;
static uint64 window;
static std_bool irq;
static std_bool dmas, tx_request, rx_request;
static uint32 sent, received, frames;
static AthrillDeviceGpioEdge select_edge[2];
static void *select_instance[2];

typedef struct {
	std_bool selected;
	uint32 count;
	uint8 bytes[128];
	uint8 key;
} Chip;
static Chip chips[2] = {{.key = 0x5AU}, {.key = 0xA5U}};

static void chip_select(void *instance, std_bool selected)
{
	Chip *chip = instance;

	TEST_CHECK(chip->selected != selected);
	chip->selected = selected;
}

static uint8 chip_exchange(void *instance, uint8 mosi)
{
	Chip *chip = instance;

	TEST_CHECK(chip->selected && chip->count < sizeof(chip->bytes));
	chip->bytes[chip->count++] = mosi;
	return mosi ^ chip->key;
}

static const AthrillDeviceSpiPeripheralOps chip_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceSpiPeripheralOps), chip_select, chip_exchange
};

static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)c;
	(void)index;
	*address = BASE;
	*size = window;
	return 0;
}

static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	(void)c;
	*value = 1U;
	return dmas && index == 0U && !strcmp(name, "dmas") ? 0 : -1;
}

static const AthrillDeviceNodeOps node_ops = {
	.struct_size = sizeof(node_ops), .get_reg = get_reg, .get_u32 = get_u32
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
	(void)c;
	TEST_CHECK(name == NULL && index == 0U);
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

static sint32 dma_request(void *c, const char *name, std_bool asserted)
{
	(void)c;
	TEST_CHECK(dmas);
	if (!strcmp(name, "tx")) {
		TEST_CHECK(tx_request != asserted);
		tx_request = asserted;
		while (tx_request && sent < frames) {
			uint32 data = sent++;

			TEST_CHECK(m->mmio->write(dev, BASE + DR, 1U, data) == 0);
		}
	} else {
		TEST_CHECK(!strcmp(name, "rx") && rx_request != asserted);
		rx_request = asserted;
		while (rx_request && received < frames) {
			uint64 data;

			TEST_CHECK(m->mmio->read(dev, BASE + DR, 1U, &data) == 0);
			TEST_CHECK(data == (received ^ 0x5AU));
			received++;
		}
	}
	return 0;
}

static void cs_line(uint32 chip, std_bool level)
{
	select_edge[chip](select_instance[chip], level);
}


static void test_registers(void)
{
	static const struct {
		uint32 offset, mask;
	} kept[] = {
		{CTRL, 0x017FFFFFU}, {4U, 0xFFFFU}, {EN, 1U}, {0x0CU, 7U}, {SER, 0xFFFFU},
		{BAUD, 0xFFFFU}, {IMR, 0x3FU}, {0x4CU, 3U}, {0x50U, 0xFFU}, {0x54U, 0xFFU},
		{0xF0U, 0xFFU}, {0xF4U, 0xFF07FB3FU}, {0xF8U, 0xFFU}
	};
	uint64 value;

	TEST_CHECK(m->mmio->read(dev, BASE - 4U, 4U, &value) == -1);
	TEST_CHECK(m->mmio->write(dev, BASE + window, 4U, 0U) == -1);
	TEST_CHECK(m->mmio->read(dev, BASE + 2U, 4U, &value) == -1);
	for (uint32 size = 1U; size <= 8U; size *= 2U) {
		if (size != 4U) {
			TEST_CHECK(m->mmio->read(dev, BASE + CTRL, size, &value) == -1);
			TEST_CHECK(m->mmio->write(dev, BASE + CTRL, size, 1U) == -1);
		}
	}
	TEST_CHECK(rd(SR) == 6U && rd(RAW) == 0U && rd(ISR) == 0U);
	TEST_CHECK(rd(0x58U) == 0x51535049U && rd(0x5CU) == 0x3430322AU);
	for (uint32 i = 0U; i < sizeof(kept) / sizeof(kept[0]); i++) {
		uint32 offset = kept[i].offset;

		TEST_CHECK(rd(offset) == (offset == 0xF4U ? 0x03000000U : 0U));
		wr(offset, UINT32_MAX);
		TEST_CHECK(rd(offset) == kept[i].mask);
	}
	for (uint32 offset = TXTL; offset <= RXTL; offset += 4U) {
		TEST_CHECK(rd(offset) == 0U);
		wr(offset, 31U);
		wr(offset, 32U);
		wr(offset, 0x100U);
		TEST_CHECK(rd(offset) == 31U);
	}
	for (uint32 offset = TX; offset <= 0x5CU; offset += 4U) {
		if (offset < IMR || offset == ISR || offset == RAW || offset >= 0x58U) {
			uint32 before = rd(offset);

			wr(offset, UINT32_MAX);
			TEST_CHECK(rd(offset) == before);
		}
	}
	wr(0xFCU, 1U);
	wr(0x100U, 1U);
	TEST_CHECK(rd(0xFCU) == 0U && rd(0x100U) == 0U);
	TEST_CHECK(irq);
	TEST_CHECK(m->reset(dev) == 0 && !irq);
}

static void test_short_frames(void)
{
	uint64 value;

	TEST_CHECK(m->mmio->read(dev, BASE + DR + 1U, 2U, &value) == -1);
	TEST_CHECK(m->mmio->write(dev, BASE + DR + 1U, 2U, 0U) == -1);
	TEST_CHECK(m->mmio->read(dev, BASE + LAST + 1U, 1U, &value) == -1);
	TEST_CHECK(m->mmio->write(dev, BASE + DR, 8U, 0U) == -1);
	TEST_CHECK(m->mmio->read(dev, BASE + DR, 3U, &value) == -1);
	cs_line(0U, FALSE);
	wr(CTRL, 31U << 16);
	wr(EN, 1U);
	wr(BAUD, 2U);
	TEST_CHECK(m->mmio->write(dev, BASE + DR + 1U, 1U, 0x12345678U) == 0);
	TEST_CHECK(m->mmio->write(dev, BASE + LAST, 2U, 0x12345678U) == 0);
	TEST_CHECK(rd(TX) == 2U);
	wr(SER, 1U);
	TEST_CHECK(rd(RX) == 2U && rd(DR) == 0x5A5A5A22U && rd(DR) == 0x5A5A0C22U);
	wr(DR, 0x12345678U);
	wr(DR, 0x12345678U);
	TEST_CHECK(m->mmio->read(dev, BASE + LAST, 1U, &value) == 0 && value == 0x22U);
	TEST_CHECK(m->mmio->read(dev, BASE + DR + 2U, 2U, &value) == 0 && value == 0x0C22U);
	TEST_CHECK(rd(RX) == 0U);
	TEST_CHECK(m->reset(dev) == 0);
	chips[0].count = 0U;
}

static void test_frames(void)
{
	static const uint8 expected[] = {0x78U, 0x56U, 0x78U, 0x34U, 0x56U, 0x78U, 0x12U, 0x34U, 0x56U, 0x78U};
	static const uint32 answers[] = {0x22U, 0x0C22U, 0x6E0C22U, 0x486E0C22U};

	cs_line(0U, FALSE);
	wr(CTRL, 7U);
	wr(DR, 1U);
	wr(EN, 1U);
	wr(DR, 0x12345678U);
	wr(SER, 0x8000U);
	TEST_CHECK(rd(TX) == 1U && chips[0].count == 0U);
	wr(BAUD, 1U);
	for (uint32 i = 1U; i < 4U; i++) {
		wr(CTRL, ((8U * i + 7U) << 16) | 7U);
		wr(LAST, 0x12345678U);
	}
	TEST_CHECK(chips[0].count == sizeof(expected));
	TEST_CHECK(memcmp(chips[0].bytes, expected, sizeof(expected)) == 0);
	for (uint32 i = 0U; i < 4U; i++) {
		TEST_CHECK(rd(DR + 4U * i) == answers[i]);
	}
	cs_line(0U, TRUE);
	wr(DR, 0U);
	TEST_CHECK(rd(LAST) == UINT32_MAX);
	cs_line(1U, FALSE);
	wr(CTRL, 15U);
	wr(SER, 0U);
	wr(DR, 0x1234U);
	wr(CTRL, 0x107U);
	wr(SER, 1U);
	TEST_CHECK(chips[1].count == 1U && chips[1].bytes[0] == 0x34U && rd(RX) == 0U);
	wr(CTRL, 7U);
	for (uint32 offset = DR; offset <= LAST; offset += 4U) {
		wr(offset, offset);
		TEST_CHECK(rd(offset) == (offset ^ 0xA5U));
	}
	TEST_CHECK(m->reset(dev) == 0 && !chips[1].selected);
}

static void test_thresholds(void)
{
	wr(CTRL, 7U);
	wr(IMR, 1U);
	wr(EN, 1U);
	TEST_CHECK(irq && rd(ISR) == 1U);
	wr(DR, 1U);
	TEST_CHECK(!irq && rd(SR) == 2U);
	wr(TXTL, 1U);
	TEST_CHECK(irq);
	wr(TXTL, 0U);
	TEST_CHECK(!irq);
	wr(RXTL, 1U);
	wr(IMR, 16U);
	wr(BAUD, 1U);
	wr(SER, 1U);
	TEST_CHECK(!irq && rd(RAW) == 1U);
	wr(DR, 2U);
	TEST_CHECK(irq && rd(ISR) == 16U && rd(SR) == 14U);
	TEST_CHECK(rd(ICR) == 0U && irq);
	TEST_CHECK(rd(DR) == 0xFFU && !irq);
	wr(RXTL, 0U);
	TEST_CHECK(irq);
	wr(SER, 0U);
	wr(DR, 3U);
	wr(EN, 0U);
	TEST_CHECK(!irq && rd(TX) == 0U && rd(RX) == 0U && rd(RAW) == 0U);
}

static void test_overflow(void)
{
	wr(EN, 1U);
	wr(IMR, 14U);
	wr(BAUD, 0U);
	wr(SER, 1U);
	cs_line(0U, FALSE);
	uint32 start = chips[0].count;

	for (uint32 i = 0U; i < 33U; i++) {
		wr(DR, i);
	}
	TEST_CHECK(irq && rd(TX) == 32U && rd(SR) == 0U && rd(ISR) == 2U);
	TEST_CHECK(rd(DR) == 0U && rd(ISR) == 6U);
	wr(BAUD, 1U);
	wr(DR, 33U);
	TEST_CHECK(chips[0].count == start + 33U && chips[0].bytes[start + 32U] == 33U);
	TEST_CHECK(rd(TX) == 0U && rd(RX) == 32U && rd(SR) == 30U && rd(RAW) == 31U);
	wr(ICR, 1U);
	TEST_CHECK(rd(0x44U) == 0U && rd(ISR) == 14U);
	for (uint32 i = 0U; i < 32U; i++) {
		TEST_CHECK(rd(DR) == (i ^ 0x5AU));
	}
	TEST_CHECK(rd(0x38U) == 0U && rd(ISR) == 12U);
	TEST_CHECK(rd(0x3CU) == 0U && rd(ISR) == 4U);
	TEST_CHECK(rd(0x40U) == 0U && !irq);
	wr(SER, 0U);
	for (uint32 i = 0U; i < 33U; i++) {
		wr(DR, i);
	}
	wr(EN, 0U);
	TEST_CHECK(rd(DR) == 0U && rd(RAW) == 6U && irq);
	TEST_CHECK(rd(ICR) == 0U && !irq && rd(RAW) == 0U);
}

static void test_unsupported(void)
{
	static const uint32 controls[] = {0U, 6U, 0x200U | 7U, 0x300U | 7U, 0x17U, 0x200007U, 0x807U};
	uint32 count = chips[0].count;

	wr(EN, 1U);
	wr(SER, 1U);
	for (uint32 i = 0U; i < sizeof(controls) / sizeof(controls[0]); i++) {
		wr(CTRL, controls[i]);
		wr(DR, 1U);
		wr(DR, 2U);
		TEST_CHECK(rd(TX) == 0U && rd(RX) == 0U && chips[0].count == count);
	}
	wr(CTRL, 0x010000C7U);
	wr(DR, 0xAAU);
	TEST_CHECK(rd(DR) == 0xF0U && chips[0].count == count + 1U);
}

static void test_requests(void)
{
	wr(DMACR, 3U);
	TEST_CHECK(!tx_request && !rx_request);
	wr(CTRL, 7U);
	wr(EN, 1U);
	TEST_CHECK(tx_request && !rx_request);
	wr(DR, 1U);
	TEST_CHECK(!tx_request);
	wr(DMATDLR, 1U);
	TEST_CHECK(tx_request);
	wr(DMATDLR, 255U);
	for (uint32 i = 1U; i < 32U; i++) {
		wr(DR, i);
	}
	TEST_CHECK(!tx_request && rd(TX) == 32U);
	wr(BAUD, 2U);
	wr(SER, 1U);
	TEST_CHECK(!tx_request && rx_request && rd(RX) == 32U);
	wr(CTRL, 0x107U);
	TEST_CHECK(tx_request && rx_request);
	wr(CTRL, 7U);
	TEST_CHECK(!tx_request);
	wr(DMACR, 2U);
	TEST_CHECK(tx_request && !rx_request);
	wr(DMACR, 3U);
	TEST_CHECK(!tx_request && rx_request);
	wr(SER, 0U);
	(void)rd(DR);
	TEST_CHECK(tx_request && rx_request);
	wr(DR, 1U);
	TEST_CHECK(!tx_request && rd(TX) == 1U && rd(RX) == 31U);
	wr(EN, 0U);
	TEST_CHECK(!tx_request && !rx_request);
	TEST_CHECK(m->reset(dev) == 0);
}

static void test_dma(void)
{
	chips[0].count = 0U;
	cs_line(0U, FALSE);
	wr(CTRL, 7U);
	wr(BAUD, 2U);
	wr(EN, 1U);
	wr(DMATDLR, 2U);
	wr(DMARDLR, 255U);
	frames = 100U;
	wr(DMACR, 3U);
	TEST_CHECK(sent == 3U && rd(TX) == 3U && !tx_request && !rx_request);
	wr(SER, 1U);
	TEST_CHECK(sent == frames && received == frames && chips[0].count == frames);
	TEST_CHECK(tx_request && !rx_request && rd(TX) == 0U && rd(RX) == 0U && rd(RAW) == 1U);
	TEST_CHECK(m->reset(dev) == 0 && !tx_request && !rx_request);
}

int main(void)
{
	static const AthrillDeviceTargetOps target = { .irq_set = irq_set, .time_now = time_now };
	static const AthrillDeviceNode node = { .path = "/spi@1000", .ops = &node_ops };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt,
		.get_spi_peripheral = get_spi_peripheral, .get_gpio = get_gpio, .watch_gpio = watch_gpio,
		.dma_request = dma_request
	};
	AthrillDeviceCreateArgs create = { .node = &node, .target_ops = &target };
	AthrillDeviceConnectArgs connect = { .resources = &resources };

	window = 0xFFU;
	TEST_CHECK(m->create(&create, &dev) == -1);
	window = 0x100U;
	TEST_CHECK(m->create(&create, &dev) == 0);
	m->destroy(dev);
	window = 0x200U;
	TEST_CHECK(m->create(&create, &dev) == 0);
	TEST_CHECK(m->connect(dev, &connect) == 0 && m->reset(dev) == 0);
	test_registers();
	test_short_frames();
	test_frames();
	test_thresholds();
	test_overflow();
	test_unsupported();
	TEST_CHECK(m->reset(dev) == 0);
	m->destroy(dev);
	dmas = TRUE;
	TEST_CHECK(m->create(&create, &dev) == 0);
	TEST_CHECK(m->connect(dev, &connect) == 0 && m->reset(dev) == 0);
	test_requests();
	test_dma();
	m->destroy(dev);
	return 0;
}
