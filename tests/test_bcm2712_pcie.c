/* SPDX-License-Identifier: MIT */
#include "pcie_link.h"

static void registers(Link *link)
{
	uint64 value;

	TEST_CHECK(port->mmio->read(link->root, BASE + 0x9310U, 4U, &value) == -1);
	TEST_CHECK(port->mmio->read(link->root, BASE + 1U, 2U, &value) == -1);
	TEST_CHECK(port->mmio->read(link->root, CPU + 1U, 4U, &value) == -1);
	TEST_CHECK(port->mmio->write(link->root, BASE + 0x1000U, 1U, 0U) == -1);
	TEST_CHECK(port->mmio->write(link->root, CPU, 8U, 0U) == -1);
	TEST_CHECK(rd(link, 0x4068U) == 0x80U && rd(link, 0xBCU) == 0U);
	wr(link, 0x4068U, 0U);
	wr(link, 0x4500U, 1U);
	TEST_CHECK(rd(link, 0x4068U) == 0x80U && rd(link, 0x4500U) == 0U);
	wr(link, 0x1100U, 1U);
	wr(link, 0x1104U, 0x80001234U);
	TEST_CHECK(rd(link, 0x1104U) == 0x1234U && rd(link, 0x1108U) == 0x80000C00U);
	wr(link, 0x1100U, 2U);
	TEST_CHECK(rd(link, 0x1108U) == 0x80000000U);
	wr(link, 0x43CU, 0xAA123456U);
	TEST_CHECK(rd(link, 8U) == 0x12345621U);
	wr(link, 0x43CU, 0x060400U);
	wr(link, 0x4DCU, 0xC22U);
	TEST_CHECK(rd(link, 0xB8U) == 0xC22U);
	wr(link, 0xBCU, 0x20U);
	TEST_CHECK(rd(link, 0xBCU) == 0U);
	wr(link, 0x188U, 123U);
	wr(link, 0x4F8U, 456U);
	wr(link, 0x100U, 1U);
	TEST_CHECK(rd(link, 0x188U) == 123U && rd(link, 0x4F8U) == 456U && rd(link, 0x100U) == 0U);
}

static void enumerate(Link *link)
{
	static const uint32 masks[] = { 0xFFFFC000U, 0xFFC00000U, 0xFFFF0000U };

	wr(link, 0x4064U, 0U);
	windows(link);
	wr(link, 0x4064U, 4U);
	TEST_CHECK(rd(link, 0x4068U) == 0xB0U && rd(link, 0xBCU) == 0x20420000U);
	TEST_CHECK(rd(link, 0U) == 0x271214E4U && rd(link, 8U) == 0x06040021U);
	TEST_CHECK(rd(link, 0x34U) == 0x48U && rd(link, 0xACU) == 0x00420010U);
	TEST_CHECK(rd(link, 0xB0U) == 0x8000U);
	write_at(link, BASE + 0x19U, 1U, 2U);
	write_at(link, BASE + 0x1AU, 1U, 3U);
	TEST_CHECK(rd(link, 0x18U) == 0x30200U);
	wr(link, 0x9000U, 0x208000U);
	TEST_CHECK(rd(link, 0x8000U) == 0xDEADDEADU);
	wr(link, 0x4008U, 1U << 13);
	TEST_CHECK(read_at(link, BASE + 0x8002U, 2U) == 0xFFFFU);
	wr(link, 0x8010U, 0x12340000U);
	wr(link, 0x9000U, 0x200000U);
	TEST_CHECK(rd(link, 0x8000U) == 0x00011DE4U && rd(link, 0x8008U) == 0x02000000U);
	TEST_CHECK(rd(link, 0x8034U) == 0x40U && rd(link, 0x8070U) == 0x0002B010U);
	TEST_CHECK(rd(link, 0x8074U) == 0x8000U);
	TEST_CHECK(rd(link, 0x80B0U) == 0x003C0011U && rd(link, 0x80B8U) == 0x2000U);
	TEST_CHECK(rd(link, 0x8010U) == 0U && rd(link, 0x8100U) == 0U);
	for (uint32 i = 0U; i < 3U; i++) {
		wr(link, 0x8010U + 4U * i, UINT32_MAX);
		TEST_CHECK(rd(link, 0x8010U + 4U * i) == masks[i]);
	}
	assign(link);
}

static void memory(Link *link)
{
	TEST_CHECK(read_at(link, CHIP, 4U) == 0x20001927U);
	TEST_CHECK(read_at(link, CHIP + 4U, 4U) == 2U);
	TEST_CHECK(read_at(link, CHIP + 1U, 1U) == 0x19U);
	TEST_CHECK(read_at(link, CHIP + 2U, 2U) == 0x2000U);
	write_at(link, CHIP + 8U, 4U, 100U);
	TEST_CHECK(read_at(link, CHIP + 8U, 4U) == 0U);
	wr(link, 0x8014U, PCI + 0xC00000U);
	TEST_CHECK(read_at(link, CHIP, 4U) == 0xDEADDEADU);
	TEST_CHECK(read_at(link, CHIP + 0x800000U, 4U) == 0x20001927U);
	wr(link, 0x8014U, PCI + 0x400000U);
	write_at(link, RAM + 0xFFFCU, 4U, 0x12345678U);
	write_at(link, RAM + 0xFFFEU, 2U, 0xAABBU);
	write_at(link, RAM + 0xFFFDU, 1U, 0xCCU);
	TEST_CHECK(read_at(link, RAM + 0xFFFCU, 4U) == 0xAABBCC78U);
	wr(link, 0x20U, 0x0000FFF0U);
	wr(link, 0x24U, 0x80F08000U);
	TEST_CHECK(read_at(link, CHIP, 4U) == 0x20001927U);
	wr(link, 0x28U, 1U);
	TEST_CHECK(read_at(link, CHIP, 4U) == 0xDEADDEADU);
	wr(link, 0x28U, 0U);
	wr(link, 0x04U, 4U);
	TEST_CHECK(read_at(link, CHIP, 4U) == 0xDEADDEADU);
	wr(link, 0x04U, 6U);
	wr(link, 0x8004U, 4U);
	TEST_CHECK(read_at(link, CHIP, 2U) == 0xDEADU);
	wr(link, 0x8004U, 6U);
}

static void pulse(Link *link)
{
	line(link, 0U, TRUE);
	line(link, 0U, FALSE);
}

static void interrupts(Link *link)
{
	message(link, 0U);
	write_at(link, CFG, 4U, ENABLE);
	pulse(link);
	pulse(link);
	TEST_CHECK(link->writes == 0U && read_at(link, TABLE + 0x2000U, 4U) == 1U);
	write_at(link, TABLE + 0x2000U, 4U, 0U);
	wr(link, 0x80B0U, PCI_MSIX_ENABLE | PCI_MSIX_MASK);
	write_at(link, TABLE + 12U, 1U, 0U);
	TEST_CHECK(link->writes == 0U && read_at(link, TABLE + 0x2000U, 4U) == 1U);
	write_at(link, BASE + 0x80B3U, 1U, 0x80U);
	TEST_CHECK(link->writes == 1U && link->address == MSI_TARGET && link->data == 0x12345678U);
	TEST_CHECK(read_at(link, TABLE + 0x2000U, 4U) == 0U);
	wr(link, 0x80B0U, 0U);
	pulse(link);
	wr(link, 0x80B0U, PCI_MSIX_ENABLE);
	wr(link, 0x8004U, 2U);
	pulse(link);
	wr(link, 0x8004U, 6U);
	wr(link, 0x04U, 2U);
	pulse(link);
	wr(link, 0x04U, 6U);
	wr(link, 0x40ACU, 0U);
	pulse(link);
	TEST_CHECK(link->writes == 1U);
	wr(link, 0x410CU, 0x4001U);
	wr(link, 0x4110U, 3U);
	wr(link, 0x40D4U, 0x101CU);
	wr(link, 0x40D8U, 2U);
	pulse(link);
	TEST_CHECK(link->writes == 2U && link->address == MSI_TARGET);
}

static const AthrillPciRootOps *root_ops;

static void attach(void *instance, const AthrillPciRootOps *ops, void *root)
{
	Link *link = instance;

	TEST_CHECK(root == link->root);
	root_ops = ops;
}

static void reset_child(void *instance)
{
	(void)instance;
}

static void inbound_reads(void)
{
	static const AthrillPciFunctionOps function = { .attach = attach, .reset = reset_child };
	Link link;
	uint8 data[4];

	open_link(&link, FALSE);
	link.child = &link;
	link.function = &function;
	TEST_CHECK(port->reset(link.root) == 0);
	windows(&link);
	wr(&link, 0x4064U, 4U);
	TEST_CHECK(root_ops->memory_read(link.root, MSI_ADDRESS, data, 4U) == 0);
	TEST_CHECK(link.address == MSI_TARGET && data[0] == 0xA5U);
	TEST_CHECK(root_ops->memory_read(link.root, MSI_ADDRESS + 0xFDEU, data, 4U) == -1);
	wr(&link, 0x402CU, 0xFFFFFFE1U);
	wr(&link, 0x4030U, UINT32_MAX);
	TEST_CHECK(root_ops->memory_read(link.root, UINT64_MAX - 3U, data, 4U) == 0);
	TEST_CHECK(root_ops->memory_read(link.root, UINT64_MAX - 2U, data, 4U) == -1);
	wr(&link, 0x402CU, 1U);
	wr(&link, 0x4030U, 0U);
	wr(&link, 0x40ACU, 0xFFFFF001U);
	wr(&link, 0x40B0U, UINT32_MAX);
	TEST_CHECK(root_ops->memory_read(link.root, 0xFFCU, data, 4U) == 0 && link.address == UINT64_MAX - 3U);
	TEST_CHECK(root_ops->memory_read(link.root, 0x1000U, data, 4U) == -1);
	link.child = NULL;
	close_link(&link);
}

int main(void)
{
	Link link;

	inbound_reads();
	open_link(&link, FALSE);
	wr(&link, 0x4064U, 4U);
	TEST_CHECK(rd(&link, 0x4068U) == 0x80U && rd(&link, 0x8000U) == 0xDEADDEADU);
	close_link(&link);
	open_link(&link, TRUE);
	registers(&link);
	enumerate(&link);
	memory(&link);
	interrupts(&link);
	wr(&link, 0x4064U, 0U);
	TEST_CHECK(rd(&link, 0x4068U) == 0x80U && rd(&link, 0xBCU) == 0U);
	TEST_CHECK(rd(&link, 0x8000U) == UINT32_MAX && read_at(&link, CHIP, 4U) == 0xDEADDEADU);
	wr(&link, 0x4064U, 4U);
	TEST_CHECK(rd(&link, 0x8010U) == 0U && rd(&link, 0x8004U) == 0x00100000U);
	assign(&link);
	TEST_CHECK(read_at(&link, RAM + 0xFFFCU, 4U) == 0U && read_at(&link, TABLE + 12U, 4U) == 1U);
	close_link(&link);
	return 0;
}
