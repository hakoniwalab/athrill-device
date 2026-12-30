/* SPDX-License-Identifier: MIT */
#include "pcie_link.h"

#define OFFSET 0x30000U
#define DEVICE (CHIP_BASE + OFFSET)
#define DMA_BASE 0x1000000000ULL

typedef struct {
	uint64 address;
	uint32 calls;
	uint32 size;
	uint8 bytes[1600];
} Dma;

static sint32 dma_write(void *root, uint64 address, const void *data, uint32 size)
{
	Dma *dma = root;

	TEST_CHECK(size <= sizeof(dma->bytes));
	dma->calls++;
	dma->address = address;
	dma->size = size;
	memcpy(dma->bytes, data, size);
	return 0;
}

static sint32 dma_read(void *root, uint64 address, void *data, uint32 size)
{
	Dma *dma = root;

	TEST_CHECK(size <= sizeof(dma->bytes));
	dma->calls++;
	dma->address = address;
	dma->size = size;
	memcpy(data, dma->bytes, size);
	return 0;
}

static void dma_transfer(Link *link, Dma *dma, uint64 address, uint64 pci, uint32 size)
{
	uint8 frame[1600], copy[1600];
	uint32 before = dma->calls;

	for (uint32 i = 0U; i < size; i++) {
		frame[i] = (uint8)i;
	}
	TEST_CHECK(link->bus->memory_write(link->target, address, frame, size) == 0);
	TEST_CHECK(dma->calls == before + 1U && dma->address == pci && dma->size == size);
	TEST_CHECK(link->bus->memory_read(link->target, address, copy, size) == 0);
	TEST_CHECK(dma->calls == before + 2U && dma->address == pci && dma->size == size);
	TEST_CHECK(memcmp(frame, copy, size) == 0);
}

static void refused(Link *link, uint64 address, uint32 size)
{
	uint8 data[2] = {0};

	TEST_CHECK(link->bus->memory_read(link->target, address, data, size) == -1);
	TEST_CHECK(link->bus->memory_write(link->target, address, data, size) == -1);
}

static void dma_tests(void)
{
	static const AthrillPciRootOps root = {dma_read, dma_write};
	Link link;
	Dma dma = {0};

	open_link(&link, TRUE);
	windows(&link);
	wr(&link, 0x402CU, 0x1CU);
	wr(&link, 0x4030U, 0x10U);
	wr(&link, 0x4064U, 4U);
	assign(&link);
	TEST_CHECK(link.bus->memory_read(link.target, 0U, dma.bytes, 4U) == 0);
	TEST_CHECK(link.address == MSI_TARGET - 0x20U);
	wr(&link, 0x4064U, 0U);
	/* PERST# clears the command. Enable mastering directly to exercise the root's link check. */
	link.function->config_write(link.child, PCI_COMMAND, PCI_MASTER, 1U);
	refused(&link, 0U, 1U);
	TEST_CHECK(link.writes == 0U);

	link.function->attach(link.child, &root, &dma);
	link.function->config_write(link.child, PCI_COMMAND, PCI_MEMORY, 1U);
	refused(&link, 0U, 1U);
	TEST_CHECK(dma.calls == 0U);
	link.function->config_write(link.child, PCI_COMMAND, PCI_MASTER, 1U);
	dma_transfer(&link, &dma, 0U, DMA_BASE, 1U);
	dma_transfer(&link, &dma, DMA_BASE, DMA_BASE, 1U);
	dma_transfer(&link, &dma, DMA_BASE - 1U, 2U * DMA_BASE - 1U, 1U);
	dma_transfer(&link, &dma, 2U * DMA_BASE - 1U, 2U * DMA_BASE - 1U, 1U);
	dma_transfer(&link, &dma, 0x1003U, DMA_BASE + 0x1003U, 1600U);
	dma_transfer(&link, &dma, 2U * DMA_BASE - 1601U, 2U * DMA_BASE - 1601U, 1600U);
	refused(&link, DMA_BASE - 1U, 2U);
	refused(&link, 2U * DMA_BASE - 1U, 2U);
	refused(&link, 2U * DMA_BASE, 1U);
	refused(&link, CHIP_BASE - 1U, 1U);
	refused(&link, CHIP_BASE + 0x400000U, 1U);
	refused(&link, UINT64_MAX, 2U);
	refused(&link, 0U, 0U);
	link.function->attach(link.child, NULL, NULL);
	refused(&link, 0U, 1U);
	TEST_CHECK(dma.calls == 12U);
	close_link(&link);
}

typedef struct {
	uint64 address;
	uint32 size;
	uint64 data;
	uint32 calls;
} Peripheral;

static sint32 read_device(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Peripheral *p = instance;

	p->calls++;
	p->address = address;
	p->size = size;
	*value = p->data;
	return address == DEVICE + 4U ? -1 : 0;
}

static sint32 write_device(void *instance, uint64 address, uint32 size, uint64 value)
{
	Peripheral *p = instance;

	p->calls++;
	p->address = address;
	p->size = size;
	p->data = value;
	return address == DEVICE + 4U ? -1 : 0;
}

static sint32 add(Link *link, Peripheral *p, uint64 address, uint64 size, AthrillDeviceMmioToken *token)
{
	static const AthrillDeviceMmioOps ops = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(ops), read_device, write_device
	};

	return link->bus->mmio_register(link->target, address, size, &ops, p, token);
}

static void registration(Link *link, Peripheral *p)
{
	AthrillDeviceMmioToken tokens[32], extra;

	TEST_CHECK(add(link, p, CHIP_BASE - 1U, 1U, &extra) == -1);
	TEST_CHECK(add(link, p, CHIP_BASE, 4U, &extra) == -1);
	TEST_CHECK(add(link, p, CHIP_BASE + 7U, 2U, &extra) == -1);
	TEST_CHECK(add(link, p, CHIP_BASE + 0x400000U, 1U, &extra) == -1);
	TEST_CHECK(add(link, p, CHIP_BASE + 0x3FFFFFU, 2U, &extra) == -1);
	TEST_CHECK(add(link, p, DEVICE, UINT64_MAX, &extra) == -1);
	TEST_CHECK(add(link, p, DEVICE, 0U, &extra) == -1);
	TEST_CHECK(add(link, p, CHIP_BASE + 0x108007U, 2U, &extra) == -1);
	TEST_CHECK(add(link, p, CHIP_BASE + 0x108808U, 4U, &extra) == -1);
	TEST_CHECK(add(link, p, CHIP_BASE + 0x108C08U + 4U * 60U, 4U, &extra) == -1);
	TEST_CHECK(add(link, p, CHIP_BASE + 0x108107U, 2U, &extra) == -1);
	TEST_CHECK(add(link, p, CHIP_BASE + 0x10810CU, 4U, &extra) == -1);
	TEST_CHECK(add(link, p, CHIP_BASE + 0x10810FU, 2U, &extra) == -1);
	TEST_CHECK(add(link, p, CHIP_BASE + 0x108110U, 4U, &extra) == 0);
	link->bus->mmio_unregister(link->target, extra);
	TEST_CHECK(add(link, p, CHIP_BASE + 0x108008U + 4U * 61U, 4U, &extra) == 0);
	link->bus->mmio_unregister(link->target, extra);
	for (uint32 i = 0U; i < 32U; i++) {
		TEST_CHECK(add(link, p, DEVICE + i * 4U, 4U, &tokens[i]) == 0);
	}
	TEST_CHECK(add(link, p, DEVICE + 128U, 4U, &extra) == -1);
	link->bus->mmio_unregister(link->target, tokens[0]);
	TEST_CHECK(add(link, p, DEVICE, 5U, &extra) == -1);
	TEST_CHECK(add(link, p, CHIP_BASE + 0x3FFFFFU, 1U, &extra) == 0);
	link->bus->mmio_unregister(link->target, extra);
	for (uint32 i = 1U; i < 32U; i++) {
		link->bus->mmio_unregister(link->target, tokens[i]);
	}
}

static void local_dma(Link *link)
{
	const uint8 bytes[] = {0x12U, 0x34U, 0x56U, 0x78U};
	const uint32 words[] = {0x12U, 0x3412U, 0x78563412U};
	uint8 copy[4];
	Peripheral p = {0};
	AthrillDeviceMmioToken token;

	TEST_CHECK(add(link, &p, DEVICE, 9U, &token) == 0);
	TEST_CHECK(link->bus->memory_read(link->target, CHIP_BASE, copy, 4U) == 0);
	TEST_CHECK(copy[0] == 0x27U && copy[1] == 0x19U && copy[2] == 0U && copy[3] == 0x20U);
	for (uint32 i = 0U; i < 3U; i++) {
		uint32 size = 1U << i;

		TEST_CHECK(link->bus->memory_write(link->target, DEVICE, bytes, size) == 0);
		TEST_CHECK(p.address == DEVICE && p.size == size && p.data == words[i]);
		memset(copy, 0, sizeof(copy));
		TEST_CHECK(link->bus->memory_read(link->target, DEVICE, copy, size) == 0);
		TEST_CHECK(memcmp(copy, bytes, size) == 0);
	}
	refused(link, DEVICE, 0U);
	refused(link, DEVICE, 3U);
	refused(link, DEVICE, 8U);
	refused(link, DEVICE + 1U, 2U);
	refused(link, DEVICE + 2U, 4U);
	refused(link, DEVICE + 8U, 2U);
	refused(link, CHIP_BASE + 0x3FFFFFU, 2U);
	refused(link, CHIP_BASE + 0x108108U, 1U);
	TEST_CHECK(p.calls == 6U);
	refused(link, DEVICE + 4U, 4U);
	TEST_CHECK(p.calls == 8U && link->writes == 0U);
	link->bus->mmio_unregister(link->target, token);
}

static void transfers(Link *link)
{
	Peripheral p = {0};
	AthrillDeviceMmioToken token;
	uint64 address = CHIP + OFFSET;
	uint64 data;

	registration(link, &p);
	TEST_CHECK(add(link, &p, DEVICE, 9U, &token) == 0);
	TEST_CHECK(read_at(link, address, 4U) == 0xDEADDEADU);
	windows(link);
	wr(link, 0x4064U, 4U);
	TEST_CHECK(read_at(link, address, 4U) == 0xDEADDEADU);
	assign(link);
	wr(link, 0x8004U, 4U);
	write_at(link, address, 4U, 1U);
	TEST_CHECK(read_at(link, address, 4U) == 0xDEADDEADU && p.calls == 0U);
	wr(link, 0x8004U, 6U);
	for (uint32 size = 1U; size <= 4U; size *= 2U) {
		write_at(link, address + 4U - size, size, 0x55U);
		TEST_CHECK(p.address == DEVICE + 4U - size && p.size == size && p.data == 0x55U);
		TEST_CHECK(read_at(link, address, size) == 0x55U);
		TEST_CHECK(p.address == DEVICE && p.size == size);
	}
	TEST_CHECK(port->mmio->read(link->root, address + 4U, 4U, &data) == -1);
	TEST_CHECK(port->mmio->write(link->root, address + 4U, 4U, 0U) == -1);
	TEST_CHECK(p.calls == 8U);
	TEST_CHECK(port->mmio->read(link->root, address + 8U, 2U, &data) == -1);
	TEST_CHECK(port->mmio->write(link->root, address + 8U, 4U, 0U) == -1);
	TEST_CHECK(p.calls == 8U);
	wr(link, 0x8014U, PCI + 0xC00000U);
	TEST_CHECK(read_at(link, address, 4U) == 0xDEADDEADU);
	write_at(link, address + 0x800000U, 4U, 0xAABBCCDDU);
	TEST_CHECK(read_at(link, address + 0x800000U, 4U) == 0xAABBCCDDU && p.address == DEVICE);
	link->bus->mmio_unregister(link->target, token);
	TEST_CHECK(read_at(link, address + 0x800000U, 4U) == 0U && p.calls == 10U);
	wr(link, 0x8014U, PCI + 0x400000U);
}

static void specifiers(Link *link)
{
	AthrillDeviceSpecifier spec = {
		.provider = 3U, .provider_compatible = "pci1de4,1", .cell_count = 2U, .cells = {60U, 0U}
	};
	AthrillDeviceIrqLine irq;
	const AthrillDeviceTargetOps *ops = link->bus;

	TEST_CHECK(ops->irq_resolve(link->target, &spec, &irq) == 0);
	spec.cells[0] = 61U;
	TEST_CHECK(ops->irq_resolve(link->target, &spec, &irq) == -1);
	spec.cells[0] = 0U;
	spec.cell_count = 1U;
	TEST_CHECK(ops->irq_resolve(link->target, &spec, &irq) == -1);
	spec.cell_count = 2U;
	spec.provider = 4U;
	TEST_CHECK(ops->irq_resolve(link->target, &spec, &irq) == -1);
	spec.provider = 3U;
	spec.provider_compatible = "arm,gic-v3";
	TEST_CHECK(ops->irq_resolve(link->target, &spec, &irq) == -1);
	TEST_CHECK(ops->irq_set(link->target, (AthrillDeviceIrqLine){61U}, TRUE) == -1);
}

static void registers(Link *link)
{
	uint64 value;

	TEST_CHECK(port->mmio->read(link->root, CFG, 1U, &value) == -1);
	TEST_CHECK(port->mmio->write(link->root, SET, 2U, ENABLE) == -1);
	TEST_CHECK(port->mmio->read(link->root, CLEAR, 2U, &value) == -1);
	write_at(link, CFG, 4U, UINT32_MAX);
	TEST_CHECK(read_at(link, CFG, 4U) == (ENABLE | TEST | IACK_EN));
	TEST_CHECK(read_at(link, SET, 4U) == read_at(link, CFG, 4U));
	TEST_CHECK(read_at(link, CLEAR, 4U) == read_at(link, CFG, 4U));
	write_at(link, CLEAR, 4U, TEST);
	TEST_CHECK(read_at(link, CFG, 4U) == (ENABLE | IACK_EN));
	write_at(link, CFG, 4U, ENABLE);
	TEST_CHECK(read_at(link, CFG, 4U) == ENABLE);
	write_at(link, SET, 4U, IACK_EN);
	TEST_CHECK(read_at(link, CFG, 4U) == (ENABLE | IACK_EN));
	write_at(link, CFG, 4U, 0U);
	TEST_CHECK(read_at(link, CFG + 61U * 4U, 4U) == 0U);
}

static void raw_status(Link *link)
{
	const uint64 low = CHIP + 0x108108U;
	const uint64 high = CHIP + 0x10810CU;
	uint64 value;

	TEST_CHECK(read_at(link, low, 4U) == 0U && read_at(link, high, 4U) == 0U);
	line(link, 0U, TRUE);
	line(link, 31U, TRUE);
	line(link, 32U, TRUE);
	line(link, 60U, TRUE);
	write_at(link, SET + 4U, 4U, TEST);
	write_at(link, SET + 4U * 33U, 4U, TEST);
	write_at(link, low, 4U, 0U);
	write_at(link, high, 4U, UINT32_MAX);
	TEST_CHECK(read_at(link, low, 4U) == 0x80000001U);
	TEST_CHECK(read_at(link, high, 4U) == 0x10000001U);
	TEST_CHECK(port->mmio->read(link->root, high + 2U, 2U, &value) == -1);
	TEST_CHECK(port->mmio->write(link->root, low + 1U, 1U, 0U) == -1);
	line(link, 0U, FALSE);
	line(link, 31U, FALSE);
	line(link, 32U, FALSE);
	line(link, 60U, FALSE);
	TEST_CHECK(read_at(link, low, 4U) == 0U && read_at(link, high, 4U) == 0U);
	write_at(link, CLEAR + 4U, 4U, TEST);
	write_at(link, CLEAR + 4U * 33U, 4U, TEST);
}

static void edge(Link *link)
{
	message(link, 60U);
	write_at(link, TABLE + 60U * 16U + 12U, 4U, 0U);
	line(link, 60U, TRUE);
	write_at(link, SET + 60U * 4U, 4U, ENABLE);
	TEST_CHECK(link->writes == 0U);
	line(link, 60U, FALSE);
	line(link, 60U, TRUE);
	TEST_CHECK(link->writes == 1U && link->data == 0x12345678U);
	line(link, 60U, TRUE);
	write_at(link, SET + 60U * 4U, 4U, TEST | IACK);
	line(link, 60U, FALSE);
	line(link, 60U, TRUE);
	TEST_CHECK(link->writes == 1U);
	line(link, 60U, FALSE);
	write_at(link, CLEAR + 60U * 4U, 4U, TEST);
	write_at(link, SET + 60U * 4U, 4U, TEST);
	TEST_CHECK(link->writes == 2U);
	write_at(link, CFG + 60U * 4U, 4U, 0U);
}

static void level(Link *link)
{
	message(link, 0U);
	write_at(link, TABLE + 12U, 4U, 0U);
	link->writes = 0U;
	line(link, 0U, TRUE);
	write_at(link, CFG, 4U, ENABLE | IACK_EN);
	TEST_CHECK(link->writes == 1U);
	line(link, 0U, TRUE);
	write_at(link, CLEAR, 4U, IACK);
	TEST_CHECK(link->writes == 1U);
	write_at(link, SET, 4U, IACK);
	TEST_CHECK(link->writes == 2U);
	write_at(link, CFG, 4U, ENABLE | IACK_EN | IACK);
	TEST_CHECK(link->writes == 3U);
	line(link, 0U, FALSE);
	line(link, 0U, TRUE);
	TEST_CHECK(link->writes == 3U);
	line(link, 0U, FALSE);
	write_at(link, SET, 4U, IACK);
	TEST_CHECK(link->writes == 3U);
	write_at(link, SET, 4U, TEST);
	TEST_CHECK(link->writes == 4U);
	write_at(link, CLEAR, 4U, ENABLE);
	write_at(link, SET, 4U, ENABLE);
	TEST_CHECK(link->writes == 5U);
	write_at(link, CLEAR, 4U, IACK_EN);
	write_at(link, SET, 4U, IACK_EN);
	TEST_CHECK(link->writes == 6U);
	line(link, 0U, TRUE);
	wr(link, 0x4064U, 0U);
	wr(link, 0x4064U, 4U);
	assign(link);
	TEST_CHECK(read_at(link, CFG, 4U) == 0U);
	message(link, 0U);
	write_at(link, TABLE + 12U, 4U, 0U);
	write_at(link, CFG, 4U, ENABLE | IACK_EN);
	TEST_CHECK(link->writes == 7U);
}

int main(void)
{
	Link link;

	dma_tests();
	open_link(&link, TRUE);
	local_dma(&link);
	transfers(&link);
	specifiers(&link);
	registers(&link);
	raw_status(&link);
	edge(&link);
	level(&link);
	close_link(&link);
	return 0;
}
