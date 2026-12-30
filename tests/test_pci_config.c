/* SPDX-License-Identifier: MIT */
#include "pci_config.h"
#include "test_check.h"

static const PciConfigWord description[PCI_CONFIG_WORDS] = {
	[1] = { 0xFF000000U, 6U, 0xFF000000U },
	[4] = { 0U, 0xFFFFC000U },
	[12] = { 0x003F0011U, PCI_MSIX_ENABLE | PCI_MSIX_MASK }
};

static void test_config(PciConfig *config)
{
	uint32 offset;

	pci_config_reset(config, description);
	pci_config_write(config, 4U, 0xAB000006U, 1U);
	TEST_CHECK(pci_config_read(config, 4U) == 0xFF000006U);
	pci_config_write(config, 4U, 0xAB000000U, 8U);
	TEST_CHECK(pci_config_read(config, 4U) == 0x54000006U);
	pci_config_write(config, 0x100U, UINT32_MAX, 15U);
	TEST_CHECK(pci_config_read(config, 0x100U) == 0U && pci_config_read(config, 0xFFCU) == 0U);
	pci_config_write(config, 0x10U, UINT32_MAX, 15U);
	TEST_CHECK(pci_config_bar(config, 0U, 0xFFFFFFFCU, 4U, &offset) && offset == 0x3FFCU);
	TEST_CHECK(!pci_config_bar(config, 0U, 0xFFFFFFFCU, 5U, &offset));
	TEST_CHECK(!pci_config_bar(config, 0U, 0x100000000ULL, 1U, &offset));
	TEST_CHECK(!pci_config_bar(config, 1U, 0U, 1U, &offset));
	pci_config_write(config, 4U, 0U, 1U);
	TEST_CHECK(!pci_config_bar(config, 0U, 0xFFFFFFFCU, 4U, &offset));
}

int main(void)
{
	PciConfig config;
	PciMsix msix = {0};

	test_config(&config);
	pci_msix_reset(&msix, 64U, 0x30U);
	pci_config_write(&config, 0x30U, PCI_MSIX_ENABLE, 8U);
	pci_msix_send(&msix, &config, 63U);
	pci_msix_send(&msix, &config, 64U);
	TEST_CHECK(pci_msix_pending_read(&msix, 4U) == 0x80000000U);
	TEST_CHECK(pci_msix_table_read(&msix, 1020U) == 1U);
	pci_msix_table_write(&msix, &config, 1020U, 0U, 2U);
	TEST_CHECK(pci_msix_table_read(&msix, 1020U) == 1U);
	pci_msix_table_write(&msix, &config, 1020U, 0U, 1U);
	TEST_CHECK(pci_msix_pending_read(&msix, 4U) == 0U);
	return 0;
}
