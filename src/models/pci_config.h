/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#ifndef PCI_CONFIG_H
#define PCI_CONFIG_H

#include "athrill_protocol_pci.h"

#define PCI_COMMAND 0x04U
#define PCI_MEMORY 0x02U
#define PCI_MASTER 0x04U
#define PCI_CONFIG_WORDS 64U
#define PCI_MSIX_VECTORS 64U
#define PCI_MSIX_ENABLE 0x80000000U
#define PCI_MSIX_MASK 0x40000000U

typedef struct {
	uint32 reset;
	uint32 writable;
	uint32 clear;
} PciConfigWord;

typedef struct {
	const PciConfigWord *description;
	uint32 words[PCI_CONFIG_WORDS];
} PciConfig;

void pci_config_reset(PciConfig *config, const PciConfigWord *description);
uint32 pci_config_read(const PciConfig *config, uint32 offset);
void pci_config_write(PciConfig *config, uint32 offset, uint32 value, uint32 byte_mask);
std_bool pci_config_bar(const PciConfig *config, uint32 bar, uint64 address, uint32 size, uint32 *offset);

typedef struct {
	const AthrillPciRootOps *ops;
	void *root;
	uint32 count;
	uint32 capability;
	uint32 table[PCI_MSIX_VECTORS][4];
	uint64 pending;
} PciMsix;

void pci_msix_reset(PciMsix *msix, uint32 count, uint32 capability);
uint32 pci_msix_table_read(const PciMsix *msix, uint32 offset);
void pci_msix_table_write(PciMsix *msix, const PciConfig *config, uint32 offset, uint32 value, uint32 byte_mask);
uint32 pci_msix_pending_read(const PciMsix *msix, uint32 offset);
void pci_msix_control_changed(PciMsix *msix, const PciConfig *config);
void pci_msix_send(PciMsix *msix, const PciConfig *config, uint32 vector);

static inline uint32 pci_byte_mask(uint32 offset, uint32 size)
{
	return ((1U << size) - 1U) << (offset & 3U);
}

static inline uint32 pci_extract(uint32 word, uint32 offset, uint32 size)
{
	return (word >> (8U * (offset & 3U))) & (UINT32_MAX >> (32U - size * 8U));
}

#endif
