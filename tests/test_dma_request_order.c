/*
 * A write that raises the receive and the transmit request of a controller at once, with the real DMA
 * models. The DMA moves data for both within the first request. No character may get lost.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <string.h>

#define UART_BASE 0x40004800U			/* USART3 */
#define DMA1_BASE 0x40026000U
#define SPI_BASE 0xFE204000U
#define DMA_BASE 0xFE007000U
#define RAM_BASE 0x20000000U

typedef struct {
	const AthrillDeviceModelOps *model;
	uint64 base;
	uint64 size;
	uint32 cells[2][2];			/* of its dmas "rx" and "tx" */
	void *instance;
} Part;

static Part uart = {&athrill_device_stm32_uart_model, UART_BASE, 0x400U, {{1U, 4U}, {3U, 4U}}, NULL};
static Part dma1 = {&athrill_device_stm32_dma_model, DMA1_BASE, 0x400U, {{0U}}, NULL};
static Part spi = {&athrill_device_bcm2835_spi_model, SPI_BASE, 0x200U, {{7U}, {6U}}, NULL};
static Part dma = {&athrill_device_bcm2835_dma_model, DMA_BASE, 0x1000U, {{0U}}, NULL};
static Part *const parts[] = {&uart, &dma1, &spi, &dma};
static const AthrillDeviceDmaProviderOps *provider;
static void *provider_instance;
static AthrillDeviceGpioEdge select_edge;	/* of chip 0 of the SPI */
static void *select_instance;
static uint64 now;
static uint8 ram[0x200];
static uint8 sent[16];				/* what the chip on the line gets */
static uint32 count;
static sint32 (*to_uart)(void *instance, uint8 data);

static uint64 time_now(void *t) { (void)t; return now; }
static uint64 frequency(void *t) { (void)t; return 216000000U; }
static void end_batch(void *t) { (void)t; }
static std_bool irq_is_active(void *t, AthrillDeviceIrqLine line) { (void)t; (void)line; return FALSE; }

static sint32 irq_set(void *t, AthrillDeviceIrqLine line, std_bool on)
{
	(void)t; (void)line; (void)on;
	return 0;
}

static sint32 console_write(void *t, uint32 channel, uint8 data)
{
	(void)t; (void)channel; (void)data;
	return 0;
}

static sint32 host_value(void *t, const char *key, const char **value)
{
	(void)t;
	*value = "1";
	return (strcmp(key, "DEVICE_CONFIG_STM32_UART_TX_DMA") == 0) ? 0 : -1;
}

static Part *part_at(uint64 address)
{
	uint32 i;

	for (i = 0U; i < 4U; i++) {
		if (address >= parts[i]->base && address < parts[i]->base + parts[i]->size) {
			return parts[i];
		}
	}
	return NULL;
}

static sint32 memory_read(void *t, uint64 address, void *data, uint32 size)
{
	uint64 value = 0U;
	Part *part = part_at(address);

	(void)t;
	if (part == NULL) {
		TEST_CHECK(address >= RAM_BASE && address + size <= RAM_BASE + sizeof(ram));
		memcpy(data, &ram[address - RAM_BASE], size);
		return 0;
	}
	TEST_CHECK(part->model->mmio->read(part->instance, address, size, &value) == 0);
	memcpy(data, &value, size);
	return 0;
}

static sint32 memory_write(void *t, uint64 address, const void *data, uint32 size)
{
	uint64 value = 0U;
	Part *part = part_at(address);

	(void)t;
	if (part == NULL) {
		TEST_CHECK(address >= RAM_BASE && address + size <= RAM_BASE + sizeof(ram));
		memcpy(&ram[address - RAM_BASE], data, size);
		return 0;
	}
	memcpy(&value, data, size);
	return part->model->mmio->write(part->instance, address, size, value);
}

static void wr(uint64 address, uint32 value)
{
	TEST_CHECK(memory_write(NULL, address, &value, 4U) == 0);
}

static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	const Part *part = c;

	if (strcmp(name, "reg") == 0 && index < 2U) {
		*value = (uint32)(index == 0U ? part->base : part->size);
		return 0;
	}
	*value = 0U;
	return (strcmp(name, "dmas") == 0) ? 0 : -1;
}

static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)index;
	*address = ((Part *)c)->base;
	*size = ((Part *)c)->size;
	return 0;
}

static sint32 get_interrupt(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)c; (void)name;
	line->value = index;
	return 0;
}

static sint32 get_gpio(void *c, const char *property, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)c; (void)property;
	line->value = index;
	return 0;
}

static sint32 watch_gpio(void *c, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *instance)
{
	(void)c;
	if (line.value == 0U) {
		select_edge = edge;
		select_instance = instance;
	}
	return 0;
}

static void chip_select(void *instance, std_bool asserted)
{
	(void)instance; (void)asserted;
}

static sint32 chip_receive(void *instance, uint8 data)
{
	(void)instance;
	TEST_CHECK(count < sizeof(sent));
	sent[count++] = data;
	return 0;
}

static uint8 chip_exchange(void *instance, uint8 data)
{
	(void)chip_receive(instance, data);
	return 0U;
}

static sint32 get_spi_peripheral(void *c, uint32 cs, const AthrillDeviceSpiPeripheralOps **ops, void **instance)
{
	static const AthrillDeviceSpiPeripheralOps chip = {ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
		sizeof(chip), chip_select, chip_exchange};

	(void)c;
	*ops = &chip;
	*instance = NULL;
	return (cs == 0U) ? 0 : -1;
}

static sint32 get_uart_peripheral(void *c, uint32 index, const AthrillDeviceUartPeripheralOps **ops, void **instance)
{
	static const AthrillDeviceUartPeripheralOps chip = {ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
		sizeof(chip), chip_receive};

	(void)c;
	*ops = &chip;
	*instance = NULL;
	return (index == 0U) ? 0 : -1;
}

static sint32 uart_listen(void *c, sint32 (*receive)(void *, uint8), void *instance)
{
	(void)c; (void)instance;
	to_uart = receive;
	return 0;
}

static sint32 dma_provide(void *c, const AthrillDeviceDmaProviderOps *ops, void *instance)
{
	(void)c;
	provider = ops;
	provider_instance = instance;
	return 0;
}

static sint32 dma_request(void *c, const char *name, std_bool asserted)
{
	AthrillDeviceDmaRequestLine line;

	memset(&line, 0, sizeof(line));
	line.cell_count = 2U;
	memcpy(line.cells, ((Part *)c)->cells[(strcmp(name, "rx") == 0) ? 0 : 1], 2U * sizeof(uint32));
	return provider->request(provider_instance, &line, asserted);
}

static void request_tick(void *c) { (void)c; }

static void start(Part *part)
{
	static AthrillDeviceTargetOps target_ops;
	static AthrillDeviceNodeOps node_ops;
	static AthrillDeviceResourceOps resources;
	static AthrillDeviceNode nodes[4];
	static uint32 used;
	AthrillDeviceNode *node = &nodes[used++];
	AthrillDeviceCreateArgs args;
	AthrillDeviceConnectArgs connect;

	target_ops.struct_size = sizeof(target_ops);
	target_ops.time_now = time_now;
	target_ops.time_frequency_hz = frequency;
	target_ops.irq_set = irq_set;
	target_ops.irq_is_active = irq_is_active;
	target_ops.end_batch = end_batch;
	target_ops.console_write = console_write;
	target_ops.host_value = host_value;
	target_ops.memory_read = memory_read;
	target_ops.memory_write = memory_write;
	node_ops.struct_size = sizeof(node_ops);
	node_ops.get_u32 = get_u32;
	node_ops.get_reg = get_reg;
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	resources.get_gpio = get_gpio;
	resources.watch_gpio = watch_gpio;
	resources.get_spi_peripheral = get_spi_peripheral;
	resources.get_uart_peripheral = get_uart_peripheral;
	resources.uart_listen = uart_listen;
	resources.dma_provide = dma_provide;
	resources.dma_request = dma_request;
	resources.request_tick = request_tick;
	node->path = "/part";
	node->ops = &node_ops;
	node->context = part;
	memset(&args, 0, sizeof(args));
	args.target_ops = &target_ops;
	args.node = node;
	connect.resources = &resources;
	connect.context = part;
	TEST_CHECK(part->model->create(&args, &part->instance) == 0);
	TEST_CHECK(part->model->connect(part->instance, &connect) == 0);
	TEST_CHECK(part->model->reset(part->instance) == 0);
}

/* A stream of DMA1: channel 4, bytes, interrupts off */
static void stream(uint32 number, uint32 data_register, uint32 memory, uint32 items, uint32 direction)
{
	uint32 base = DMA1_BASE + 0x10U + 0x18U * number;

	wr(base + 0x04U, items);
	wr(base + 0x08U, UART_BASE + data_register);
	wr(base + 0x0CU, memory);
	wr(base, (4U << 25) | (1U << 10) | (direction << 6) | 1U);
}

static void test_stm32_uart(void)
{
	AthrillDeviceTickResult result;
	uint32 i;

	start(&dma1);
	start(&uart);
	memcpy(ram, "ABCD", 4U);
	wr(UART_BASE + 0x0CU, 469U);			/* BRR */
	wr(UART_BASE, 0xDU);				/* UE, RE, TE */
	TEST_CHECK(to_uart(uart.instance, 'r') == 0);
	now += 1000000U;
	TEST_CHECK(uart.model->tick(uart.instance, now, &result) == 0);
	stream(1U, 0x24U, RAM_BASE + 0x100U, 1U, 0U);	/* from RDR */
	stream(3U, 0x28U, RAM_BASE, 4U, 1U);		/* to TDR */
	TEST_CHECK(count == 0U);
	wr(UART_BASE + 0x08U, 0xC0U);			/* CR3: DMAT and DMAR at once */
	TEST_CHECK(ram[0x100] == 'r');
	for (i = 0U; i < 10U; i++) {
		now += 1000000U;
		TEST_CHECK(uart.model->tick(uart.instance, now, &result) == 0);
	}
	TEST_CHECK(count == 4U && memcmp(sent, "ABCD", 4U) == 0);
}

/* A channel's list of blocks starts at `address`. */
static void channel(uint32 number, uint32 address)
{
	wr(DMA_BASE + 0x100U * number + 0x04U, address);
	wr(DMA_BASE + 0x100U * number, 1U);
}

static void test_bcm2835_spi(void)
{
	/* TI, source, destination, length, stride, next. PERMAP 6 is to the FIFO, 7 is from it. */
	static const uint32 blocks[3][8] = {
		{(6U << 16) | 0x140U, RAM_BASE + 0x100U, 0x7E204004U, 8U, 0U, RAM_BASE + 0x20U},
		{(6U << 16) | 0x140U, RAM_BASE + 0x108U, 0x7E204004U, 4U, 0U, 0U},
		{(7U << 16) | 0x410U, 0x7E204004U, RAM_BASE + 0x180U, 0x40U, 0U, 0U}
	};
	uint32 i;

	start(&dma);
	start(&spi);
	select_edge(select_instance, FALSE);
	memcpy(ram, blocks, sizeof(blocks));
	memcpy(&ram[0x100], "ABCDEFGHIJKL", 12U);
	wr(SPI_BASE, 0x80U);				/* TA: four bytes without DMA, not read */
	for (i = 0U; i < 4U; i++) {
		wr(SPI_BASE + 0x04U, '0' + i);
	}
	count = 0U;
	channel(0U, RAM_BASE);
	channel(1U, RAM_BASE + 0x40U);
	wr(SPI_BASE + 0x0CU, 8U);			/* DLEN: the first block */
	wr(SPI_BASE, 0x180U);				/* TA and DMAEN at once */
	TEST_CHECK(count == 8U && memcmp(sent, "ABCDEFGH", 8U) == 0);
	wr(SPI_BASE + 0x0CU, 4U);			/* the next block */
	TEST_CHECK(count == 12U && memcmp(sent, "ABCDEFGHIJKL", 12U) == 0);
}

int main(int argc, char **argv)
{
	TEST_CHECK(argc == 2);
	if (strcmp(argv[1], "stm32-uart") == 0) {
		test_stm32_uart();
	} else {
		test_bcm2835_spi();
	}
	return 0;
}
