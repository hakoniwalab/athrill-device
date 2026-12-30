/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#include "pci_config.h"

#include <string.h>

void pci_config_reset(PciConfig *config, const PciConfigWord *description)
{
	config->description = description;
	for (uint32 i = 0U; i < PCI_CONFIG_WORDS; i++) {
		config->words[i] = description[i].reset;
	}
}

uint32 pci_config_read(const PciConfig *config, uint32 offset)
{
	return offset / 4U < PCI_CONFIG_WORDS ? config->words[offset / 4U] : 0U;
}

static uint32 selected_bits(uint32 byte_mask)
{
	uint32 bits = 0U;

	for (uint32 i = 0U; i < 4U; i++) {
		if (byte_mask & (1U << i)) {
			bits |= 0xFFU << (8U * i);
		}
	}
	return bits;
}

void pci_config_write(PciConfig *config, uint32 offset, uint32 value, uint32 byte_mask)
{
	uint32 index = offset / 4U;

	if (index < PCI_CONFIG_WORDS) {
		const PciConfigWord *word = &config->description[index];
		uint32 bits = selected_bits(byte_mask);
		uint32 replace = bits & word->writable;
		uint32 clear = bits & word->clear & value;

		config->words[index] = (config->words[index] & ~(replace | clear)) | (value & replace);
	}
}

std_bool pci_config_bar(const PciConfig *config, uint32 bar, uint64 address, uint32 size, uint32 *offset)
{
	uint32 index = 4U + bar;
	uint32 mask;
	uint32 length;
	uint64 delta;

	if (bar >= 6U || !(pci_config_read(config, PCI_COMMAND) & PCI_MEMORY)) {
		return FALSE;
	}
	mask = config->description[index].writable & ~15U;
	length = 0U - mask;
	delta = address - (config->words[index] & mask);
	if (size == 0U || delta >= length || size > length - delta) {
		return FALSE;
	}
	*offset = (uint32)delta;
	return TRUE;
}

void pci_msix_reset(PciMsix *msix, uint32 count, uint32 capability)
{
	msix->count = count < PCI_MSIX_VECTORS ? count : PCI_MSIX_VECTORS;
	msix->capability = capability;
	msix->pending = 0U;
	memset(msix->table, 0, sizeof(msix->table));
	for (uint32 i = 0U; i < msix->count; i++) {
		msix->table[i][3] = 1U;
	}
}

uint32 pci_msix_table_read(const PciMsix *msix, uint32 offset)
{
	uint32 vector = offset / 16U;

	return vector < msix->count ? msix->table[vector][offset / 4U % 4U] : 0U;
}

uint32 pci_msix_pending_read(const PciMsix *msix, uint32 offset)
{
	return offset < 8U ? (uint32)(msix->pending >> (offset * 8U)) : 0U;
}

void pci_msix_send(PciMsix *msix, const PciConfig *config, uint32 vector)
{
	uint32 control = pci_config_read(config, msix->capability);
	uint64 bit;
	const uint32 *entry;

	if (vector >= msix->count || !(control & PCI_MSIX_ENABLE)) {
		return;
	}
	bit = 1ULL << vector;
	entry = msix->table[vector];
	if ((control & PCI_MSIX_MASK) || (entry[3] & 1U)) {
		msix->pending |= bit;
		return;
	}
	msix->pending &= ~bit;
	if ((pci_config_read(config, PCI_COMMAND) & PCI_MASTER) && msix->ops) {
		uint64 address = ((uint64)entry[1] << 32) | entry[0];
		uint8 data[4];

		for (uint32 i = 0U; i < 4U; i++) {
			data[i] = (uint8)(entry[2] >> (8U * i));
		}
		(void)msix->ops->memory_write(msix->root, address, data, sizeof(data));
	}
}

void pci_msix_control_changed(PciMsix *msix, const PciConfig *config)
{
	if ((pci_config_read(config, msix->capability) & (PCI_MSIX_ENABLE | PCI_MSIX_MASK)) != PCI_MSIX_ENABLE) {
		return;
	}
	for (uint32 i = 0U; i < msix->count; i++) {
		if (msix->pending & (1ULL << i)) {
			pci_msix_send(msix, config, i);
		}
	}
}

void pci_msix_table_write(PciMsix *msix, const PciConfig *config, uint32 offset, uint32 value, uint32 byte_mask)
{
	uint32 vector = offset / 16U;
	uint32 word = offset / 4U % 4U;
	uint32 bits = selected_bits(byte_mask);
	uint32 *entry;

	if (vector >= msix->count) {
		return;
	}
	entry = msix->table[vector];
	if (word == 3U) {
		bits &= 1U;
	}
	entry[word] = (entry[word] & ~bits) | (value & bits);
	if (word == 3U && !(entry[3] & 1U) && (msix->pending & (1ULL << vector))) {
		pci_msix_send(msix, config, vector);
	}
}
