/* Test wiring for the BCM2712 PCIe port and RP1.
 * SPDX-License-Identifier: MIT
 */
#ifndef PCIE_LINK_H
#define PCIE_LINK_H

#include "models.h"
#include "pci_config.h"
#include "test_check.h"

#include <string.h>

#define BASE 0x100000000ULL
#define CPU 0x580000000ULL
#define PCI 0x80000000U
#define TABLE CPU
#define CHIP (CPU + 0x400000U)
#define CHIP_BASE 0xC040000000ULL
#define CFG (CHIP + 0x108008U)
#define SET (CFG + 0x800U)
#define CLEAR (CFG + 0xC00U)
#define ENABLE 1U
#define TEST 2U
#define IACK 4U
#define IACK_EN 8U
#define RAM (CPU + 0x800000U)
#define MSI_ADDRESS 0x200001020ULL
#define MSI_TARGET 0x300004020ULL

static const AthrillDeviceModelOps *const port = &athrill_device_bcm2712_pcie_model;
static const AthrillDeviceModelOps *const rp1 = &athrill_device_rp1_model;

typedef struct {
	void *root;
	void *child;
	const AthrillPciFunctionOps *function;
	const AthrillDeviceTargetOps *bus;
	void *target;
	uint64 address;
	uint32 data;
	uint32 writes;
} Link;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = index == 0U ? BASE : CPU;
	*size = index == 0U ? 0x9310U : 0x1000000U;
	return index < 2U ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	*value = 4U;
	return strcmp(name, "num-lanes") == 0 && index == 0U ? 0 : -1;
}

static sint32 provide(void *context, const void *ops, void *instance)
{
	Link *link = context;

	TEST_CHECK(instance == link->child);
	link->function = ops;
	return 0;
}

static sint32 get_function(void *context, const void **ops, void **instance)
{
	Link *link = context;

	*ops = link->function;
	*instance = link->child;
	return link->function ? 0 : -1;
}

static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	Link *link = context;
	const uint8 *bytes = data;

	TEST_CHECK(size == 4U);
	link->writes++;
	link->address = address;
	link->data = 0U;
	for (uint32 i = 0U; i < size; i++) {
		link->data |= (uint32)bytes[i] << (8U * i);
	}
	return 0;
}

static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	Link *link = context;

	link->address = address;
	memset(data, 0xA5, size);
	return 0;
}

static void open_link(Link *link, std_bool present)
{
	static const AthrillDeviceNodeOps ops = {
		.struct_size = sizeof(ops), .get_reg = get_reg, .get_u32 = get_u32
	};
	static const AthrillDeviceNode root = { .path = "/pcie", .ops = &ops };
	static const AthrillDeviceNode child = { .id = 3U, .path = "/pcie/rp1", .matched_compatible = "pci1de4,1" };
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .memory_read = memory_read, .memory_write = memory_write
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .pci_function_provide = provide, .get_pci_function = get_function
	};
	AthrillDeviceCreateArgs create = { &target, link, &root };
	AthrillDeviceConnectArgs connect = { &resources, link };

	*link = (Link){0};
	TEST_CHECK(port->create(&create, &link->root) == 0);
	TEST_CHECK(port->connect(link->root, &connect) == 0);
	if (present) {
		create.node = &child;
		TEST_CHECK(rp1->create(&create, &link->child) == 0);
		TEST_CHECK(rp1->child_target(link->child, &link->bus, &link->target) == 0);
		TEST_CHECK(rp1->connect(link->child, &connect) == 0);
	}
	TEST_CHECK(port->reset(link->root) == 0);
}

static void close_link(Link *link)
{
	rp1->destroy(link->child);
	port->destroy(link->root);
}

static uint32 read_at(Link *link, uint64 address, uint32 size)
{
	uint64 value;

	TEST_CHECK(port->mmio->read(link->root, address, size, &value) == 0);
	return (uint32)value;
}

static void write_at(Link *link, uint64 address, uint32 size, uint32 value)
{
	TEST_CHECK(port->mmio->write(link->root, address, size, value) == 0);
}

static uint32 rd(Link *link, uint32 offset)
{
	return read_at(link, BASE + offset, 4U);
}

static void wr(Link *link, uint32 offset, uint32 value)
{
	write_at(link, BASE + offset, 4U, value);
}

static void windows(Link *link)
{
	wr(link, 0x400CU, PCI);
	wr(link, 0x4070U, 0x80F08000U);
	wr(link, 0x4080U, 5U);
	wr(link, 0x4084U, 5U);
	wr(link, 0x402CU, 0x101CU);
	wr(link, 0x4030U, 2U);
	wr(link, 0x40ACU, 0x4001U);
	wr(link, 0x40B0U, 3U);
	wr(link, 0x20U, 0x80F08000U);
	wr(link, 0x04U, 6U);
}

static void assign(Link *link)
{
	wr(link, 0x8010U, PCI);
	wr(link, 0x8014U, PCI + 0x400000U);
	wr(link, 0x8018U, PCI + 0x800000U);
	wr(link, 0x8004U, 6U);
}

static void line(Link *link, uint32 n, std_bool asserted)
{
	AthrillDeviceSpecifier spec = {
		.provider = 3U, .provider_compatible = "pci1de4,1", .cell_count = 2U, .cells = {n, 4U}
	};
	AthrillDeviceIrqLine irq;

	TEST_CHECK(link->bus->irq_resolve(link->target, &spec, &irq) == 0);
	TEST_CHECK(link->bus->irq_set(link->target, irq, asserted) == 0);
}

static void message(Link *link, uint32 n)
{
	uint64 entry = TABLE + 16U * n;

	write_at(link, entry, 4U, (uint32)MSI_ADDRESS);
	write_at(link, entry + 4U, 4U, (uint32)(MSI_ADDRESS >> 32));
	write_at(link, entry + 8U, 4U, 0x12345678U);
	wr(link, 0x80B0U, PCI_MSIX_ENABLE);
}

#endif
