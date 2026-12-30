/*
 * RP1 (pci1de4,1). The Ethernet class and BAR sizes are from lspci
 * and board boot logs. BAR1 gives access to the chip bus. BAR2 is RAM.
 * Assumed: subsystem zero, capability and MSI-X offsets, and RAM
 * cleared on reset. The MSI-X table has 61 entries.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "rp1_bus.h"

#include <stdlib.h>
#include <string.h>

#define MSIX 0xB0U
#define PENDING 0x2000U

static const PciConfigWord description[PCI_CONFIG_WORDS] = {
	[0x00U / 4U] = { 0x00011DE4U },
	[PCI_COMMAND / 4U] = { 0x00100000U, 0x406U, 0xF9000000U },
	[0x08U / 4U] = { 0x02000000U },
	[0x10U / 4U] = { 0U, 0xFFFFC000U },
	[0x14U / 4U] = { 0U, 0xFFC00000U },
	[0x18U / 4U] = { 0U, 0xFFFF0000U },
	[0x34U / 4U] = { 0x40U },
	[0x40U / 4U] = { 0x00037001U },
	[0x44U / 4U] = { 0U, 3U },
	[0x70U / 4U] = { 0x0002B010U },
	[0x74U / 4U] = { 0x8000U },
	[0x78U / 4U] = { 0U, 0x7FFFU },
	[0x7CU / 4U] = { 0x42U },
	[0x80U / 4U] = { 0x20420000U },
	[MSIX / 4U] = { ((RP1_VECTORS - 1U) << 16) | 0x11U, PCI_MSIX_ENABLE | PCI_MSIX_MASK },
	[0xB8U / 4U] = { PENDING }
};

static void attach(void *instance, const AthrillPciRootOps *ops, void *root)
{
	Rp1 *r = instance;

	r->msix.ops = ops;
	r->msix.root = root;
}

static sint32 reset(void *instance)
{
	Rp1 *r = instance;

	pci_config_reset(&r->config, description);
	pci_msix_reset(&r->msix, RP1_VECTORS, MSIX);
	memset(r->ram, 0, sizeof(r->ram));
	/* PERST# leaves the peripherals driving their lines. */
	for (uint32 i = 0U; i < RP1_VECTORS; i++) {
		r->interrupts[i].cfg = 0U;
		r->interrupts[i].waiting = FALSE;
	}
	return 0;
}

static void perst(void *instance)
{
	(void)reset(instance);
}

static uint32 config_read(void *instance, uint32 offset)
{
	Rp1 *r = instance;

	return pci_config_read(&r->config, offset);
}

static void config_write(void *instance, uint32 offset, uint32 value, uint32 byte_mask)
{
	Rp1 *r = instance;

	pci_config_write(&r->config, offset, value, byte_mask);
	if (offset == MSIX) {
		pci_msix_control_changed(&r->msix, &r->config);
	}
}

static std_bool valid(uint64 address, uint32 size)
{
	return (size == 1U || size == 2U || size == 4U) && address % size == 0U;
}

static sint32 memory_read(void *instance, uint64 address, uint32 size, uint32 *value)
{
	Rp1 *r = instance;
	uint32 offset;

	if (!valid(address, size)) {
		return -1;
	}
	if (pci_config_bar(&r->config, 0U, address, size, &offset)) {
		uint32 word = offset < PENDING ? pci_msix_table_read(&r->msix, offset) :
			pci_msix_pending_read(&r->msix, offset - PENDING);

		*value = pci_extract(word, offset, size);
	} else if (pci_config_bar(&r->config, 1U, address, size, &offset)) {
		return rp1_bus_access(r, offset, size, value, FALSE);
	} else if (pci_config_bar(&r->config, 2U, address, size, &offset)) {
		*value = 0U;
		for (uint32 i = 0U; i < size; i++) {
			*value |= (uint32)r->ram[offset + i] << (8U * i);
		}
	} else {
		return 1;
	}
	return 0;
}

static sint32 memory_write(void *instance, uint64 address, uint32 size, uint32 value)
{
	Rp1 *r = instance;
	uint32 offset;

	if (!valid(address, size)) {
		return -1;
	}
	if (pci_config_bar(&r->config, 0U, address, size, &offset)) {
		pci_msix_table_write(&r->msix, &r->config, offset, value << (8U * (offset & 3U)),
			pci_byte_mask(offset, size));
	} else if (pci_config_bar(&r->config, 1U, address, size, &offset)) {
		return rp1_bus_access(r, offset, size, &value, TRUE);
	} else if (pci_config_bar(&r->config, 2U, address, size, &offset)) {
		for (uint32 i = 0U; i < size; i++) {
			r->ram[offset + i] = (uint8)(value >> (8U * i));
		}
	} else {
		return 1;
	}
	return 0;
}

static const AthrillPciFunctionOps function = {
	attach, perst, config_read, config_write, memory_read, memory_write
};

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	Rp1 *r = calloc(1U, sizeof(*r));

	if (r == NULL) {
		return -1;
	}
	r->node = args->node;
	r->target_ops = args->target_ops;
	r->target = args->target;
	*instance = r;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	const AthrillDeviceResourceOps *ops = args->resources;

	if (!ops || ops->struct_size < offsetof(AthrillDeviceResourceOps, get_pci_function) || !ops->pci_function_provide) {
		return -1;
	}
	return ops->pci_function_provide(args->context, &function, instance);
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Rp1 *r = instance;

	for (uint32 i = 0U; i < PCI_CONFIG_WORDS; i++) {
		ATHRILL_STATE_U32(io, r, config.words[i], UINT32_MAX);
	}
	for (uint32 i = 0U; i < RP1_VECTORS; i++) {
		for (uint32 j = 0U; j < 4U; j++) {
			ATHRILL_STATE_U32(io, r, msix.table[i][j], j == 3U ? 1U : UINT32_MAX);
		}
	}
	if (ATHRILL_STATE_U64(io, r, msix.pending) >> RP1_VECTORS) {
		io->refuse(io->context, "pending MSI-X outside the table");
	}
	ATHRILL_STATE_BYTES(io, r, ram);
	ATHRILL_STATE_BOOL(io, r, told_peripheral);
	ATHRILL_STATE_BOOL(io, r, told_dma);
	for (uint32 i = 0U; i < RP1_VECTORS; i++) {
		ATHRILL_STATE_BOOL(io, r, interrupts[i].line);
		uint32 cfg = ATHRILL_STATE_U32(io, r, interrupts[i].cfg, RP1_CFG_MASK);
		std_bool waiting = ATHRILL_STATE_BOOL(io, r, interrupts[i].waiting);

		if (cfg & ~RP1_CFG_MASK) {
			io->refuse(io->context, "invalid MSI-X configuration");
		}
		if (waiting && (!(cfg & RP1_ENABLE) || !(cfg & RP1_IACK_EN))) {
			io->refuse(io->context, "waiting for IACK without level interrupts enabled");
		}
	}
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "pci1de4,1", 3, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_rp1_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "rp1", "1", NULL,
	create, free, NULL, NULL, NULL, NULL, connect, reset, NULL, NULL, NULL, &state, rp1_child_target
};
