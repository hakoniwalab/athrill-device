/*
 * BCM2712 PCIe root port. Register layout from the step 9 description
 * based on OpenBSD bcm2711_pcie.c and rpone.c (ISC), FreeBSD bcm2838_pci.c
 * and pcireg.h (BSD), Zephyr pcie_brcmstb.c (Apache-2.0) and board logs.
 * Assumed: initial class 0x060400, PM at 0x48, immediate MDIO completion
 * and spread spectrum status, immediate link up and PCIE_STATUS bit 7
 * for root mode (to be confirmed). The board supplies the CPU aperture.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "pci_config.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define REG_SIZE 0x9310U
#define ID_VAL3 0x043CU
#define LINK_CAP 0x04DCU
#define MDIO_ADDR 0x1100U
#define WR_DATA 0x1104U
#define RD_DATA 0x1108U
#define MISC_CTRL 0x4008U
#define PCIE_CTRL 0x4064U
#define PCIE_STATUS 0x4068U
#define ERROR_DATA 0x4170U
#define EXT_CONFIG 0x8000U
#define EXT_INDEX 0x9000U
#define PERST_N 4U

static const PciConfigWord description[PCI_CONFIG_WORDS] = {
	[0x00U / 4U] = { 0x271214E4U },
	[PCI_COMMAND / 4U] = { 0x00100000U, 0x406U, 0xF9000000U },
	[0x08U / 4U] = { 0x06040021U },
	[0x0CU / 4U] = { 0x00010000U },
	[0x18U / 4U] = { 0U, 0x00FFFFFFU },
	[0x20U / 4U] = { 0U, 0xFFF0FFF0U },
	[0x24U / 4U] = { 0x00010001U, 0xFFF0FFF0U },
	[0x28U / 4U] = { 0U, UINT32_MAX },
	[0x2CU / 4U] = { 0U, UINT32_MAX },
	[0x34U / 4U] = { 0x48U },
	[0x48U / 4U] = { 0x0003AC01U },
	[0x4CU / 4U] = { 0U, 3U },
	[0xACU / 4U] = { 0x00420010U },
	[0xB0U / 4U] = { 0x8000U },
	[0xB4U / 4U] = { 0U, 0x7FFFU },
	[0xBCU / 4U] = { 0U, 0xFFDFU },
	[0xC8U / 4U] = { 0U, 0x1FU },
	[0xD4U / 4U] = { 0U, 0xFFFFU },
	[0xDCU / 4U] = { 0U, 0xFFFFU }
};

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	const AthrillPciFunctionOps *function;
	void *child;
	uint64 base;
	uint64 aperture;
	uint64 aperture_size;
	uint32 lanes;
	PciConfig config;
	uint32 reg[REG_SIZE / 4U];
	std_bool told_outbound;
	std_bool told_inbound;
} Pcie;

static std_bool link_up(const Pcie *p)
{
	return p->function && (p->reg[PCIE_CTRL / 4U] & PERST_N);
}

static uint64 pair(const Pcie *p, uint32 offset)
{
	return p->reg[offset / 4U] | ((uint64)p->reg[offset / 4U + 1U] << 32);
}

static void warn(Pcie *p, std_bool *told, const char *direction, uint64 address)
{
	if (!*told) {
		*told = TRUE;
		fprintf(stderr, "WARNING: %s: PCIe %s access at 0x%llx\n", p->node->path, direction,
			(unsigned long long)address);
	}
}

static uint64 inbound_size(uint32 code)
{
	if (code >= 1U && code <= 21U) {
		return 1ULL << (15U + code);
	}
	if (code >= 0x1CU) {
		return 1ULL << (12U + code - 0x1CU);
	}
	return 0U;
}

static std_bool inbound(Pcie *p, uint64 address, uint32 size, uint64 *cpu)
{
	if (!link_up(p) || !(pci_config_read(&p->config, PCI_COMMAND) & PCI_MASTER) ||
	    size == 0U || address > UINT64_MAX - (size - 1U)) {
		return FALSE;
	}
	for (uint32 i = 0U; i < 10U; i++) {
		uint32 bar = i < 3U ? 0x402CU + 8U * i : 0x40D4U + 8U * (i - 3U);
		uint32 remap = i < 3U ? 0x40ACU + 8U * i : 0x410CU + 8U * (i - 3U);
		uint64 map = pair(p, remap);
		uint64 start = pair(p, bar);
		uint64 length = inbound_size(start & 31U);
		uint64 delta = address - (start & ~31ULL);
		uint64 base = map & ~0xFFFULL;

		if ((map & 1U) && delta < length && size <= length - delta) {
			if (base > UINT64_MAX - delta || base + delta > UINT64_MAX - (size - 1U)) {
				return FALSE;
			}
			*cpu = base + delta;
			return TRUE;
		}
	}
	return FALSE;
}

static sint32 memory_read(void *root, uint64 address, void *data, uint32 size)
{
	Pcie *p = root;
	uint64 cpu;

	if (inbound(p, address, size, &cpu) && p->target_ops->memory_read) {
		return p->target_ops->memory_read(p->target, cpu, data, size);
	}
	warn(p, &p->told_inbound, "inbound", address);
	return -1;
}

static sint32 memory_write(void *root, uint64 address, const void *data, uint32 size)
{
	Pcie *p = root;
	uint64 cpu;

	if (inbound(p, address, size, &cpu) && p->target_ops->memory_write) {
		return p->target_ops->memory_write(p->target, cpu, data, size);
	}
	warn(p, &p->told_inbound, "inbound", address);
	return -1;
}

static const AthrillPciRootOps root_ops = { memory_read, memory_write };

static std_bool contains(uint64 base, uint64 limit, uint64 address, uint32 size)
{
	return address >= base && address <= limit && size - 1U <= limit - address;
}

static std_bool forwarded(const Pcie *p, uint64 address, uint32 size)
{
	uint32 memory = pci_config_read(&p->config, 0x20U);
	uint32 prefetch = pci_config_read(&p->config, 0x24U);
	uint64 base = (memory & 0xFFF0U) << 16;
	uint64 limit = memory | 0xFFFFFU;

	if (contains(base, limit, address, size)) {
		return TRUE;
	}
	base = ((uint64)pci_config_read(&p->config, 0x28U) << 32) | ((prefetch & 0xFFF0U) << 16);
	limit = ((uint64)pci_config_read(&p->config, 0x2CU) << 32) | (prefetch | 0xFFFFFU);
	return contains(base, limit, address, size);
}

static std_bool outbound(const Pcie *p, uint64 address, uint32 size, uint64 *pci)
{
	if (!link_up(p) || !(pci_config_read(&p->config, PCI_COMMAND) & PCI_MEMORY)) {
		return FALSE;
	}
	for (uint32 i = 0U; i < 4U; i++) {
		uint32 bounds = p->reg[0x4070U / 4U + i];
		uint64 base = ((uint64)(p->reg[0x4080U / 4U + 2U * i] & 0xFFU) << 32) |
			((bounds & 0xFFF0U) << 16);
		uint64 limit = ((uint64)(p->reg[0x4084U / 4U + 2U * i] & 0xFFU) << 32) |
			(bounds | 0xFFFFFU);
		uint64 start = pair(p, 0x400CU + 8U * i);

		if (contains(base, limit, address, size)) {
			uint64 delta = address - base;

			if (start > UINT64_MAX - delta) {
				return FALSE;
			}
			*pci = start + delta;
			return forwarded(p, *pci, size);
		}
	}
	return FALSE;
}

static sint32 aperture_access(Pcie *p, uint64 address, uint32 size, uint32 *value, std_bool write)
{
	uint64 pci;
	sint32 result = 1;

	if (outbound(p, address, size, &pci)) {
		result = write ? p->function->memory_write(p->child, pci, size, *value) :
			p->function->memory_read(p->child, pci, size, value);
	}
	if (result == 1) {
		warn(p, &p->told_outbound, "outbound", address);
		*value = pci_extract(p->reg[ERROR_DATA / 4U], address & 3U, size);
		return 0;
	}
	return result;
}

static std_bool selected(const Pcie *p)
{
	uint32 secondary = (pci_config_read(&p->config, 0x18U) >> 8) & 0xFFU;

	return link_up(p) && (p->reg[EXT_INDEX / 4U] >> 12) == (secondary << 8);
}

static uint32 read_word(const Pcie *p, uint32 offset)
{
	if (offset < 0x100U) {
		uint32 word = pci_config_read(&p->config, offset);

		if (offset == 0x08U) {
			return (p->reg[ID_VAL3 / 4U] << 8) | 0x21U;
		}
		if (offset == 0xB8U) {
			return p->reg[LINK_CAP / 4U];
		}
		if (offset == 0xBCU && link_up(p)) {
			return word | ((0x2002U | (p->lanes << 4)) << 16);
		}
		return word;
	}
	if (offset >= EXT_CONFIG && offset < EXT_INDEX) {
		if (selected(p)) {
			return p->function->config_read(p->child, offset - EXT_CONFIG);
		}
		return (p->reg[MISC_CTRL / 4U] & (1U << 13)) ? UINT32_MAX : p->reg[ERROR_DATA / 4U];
	}
	if (offset == RD_DATA) {
		return 0x80000000U | ((p->reg[MDIO_ADDR / 4U] & 0xFFFFU) == 1U ? 0xC00U : 0U);
	}
	if (offset == PCIE_STATUS) {
		return link_up(p) ? 0xB0U : 0x80U;
	}
	return p->reg[offset / 4U];
}

static void write_word(Pcie *p, uint32 offset, uint32 value, uint32 byte_mask)
{
	if (offset < 0x100U) {
		pci_config_write(&p->config, offset, value, byte_mask);
	} else if (offset >= EXT_CONFIG && offset < EXT_INDEX) {
		if (selected(p)) {
			p->function->config_write(p->child, offset - EXT_CONFIG, value, byte_mask);
		}
	} else if (offset == LINK_CAP) {
		p->reg[offset / 4U] = (value & 0xFF0U) | 2U;
	} else if (offset == WR_DATA) {
		p->reg[offset / 4U] = value & 0x7FFFFFFFU;
	} else if (offset == PCIE_CTRL) {
		std_bool was_up = link_up(p);

		p->reg[offset / 4U] = value;
		if (was_up && !link_up(p)) {
			p->function->reset(p->child);
		}
	} else if (offset == 0x188U || offset == ID_VAL3 || offset == 0x4F8U ||
		   (offset >= 0x1000U && offset != RD_DATA && offset != PCIE_STATUS && offset != 0x4500U)) {
		p->reg[offset / 4U] = value;
	}
}

static sint32 access_register(Pcie *p, uint64 address, uint32 size, uint32 *value, std_bool write)
{
	uint64 delta = address - p->base;
	uint32 offset;

	if ((size != 1U && size != 2U && size != 4U) || address % size != 0U) {
		return -1;
	}
	if (delta >= REG_SIZE) {
		delta = address - p->aperture;
		if (delta >= p->aperture_size || size > p->aperture_size - delta) {
			return -1;
		}
		return aperture_access(p, address, size, value, write);
	}
	offset = (uint32)delta;
	if (size != 4U && offset >= 0x1000U && (offset < EXT_CONFIG || offset >= EXT_INDEX)) {
		return -1;
	}
	if (write) {
		write_word(p, offset & ~3U, *value << (8U * (offset & 3U)), pci_byte_mask(offset, size));
	} else {
		*value = pci_extract(read_word(p, offset & ~3U), offset, size);
	}
	return 0;
}

static sint32 read_register(void *instance, uint64 address, uint32 size, uint64 *value)
{
	uint32 word = 0U;
	sint32 result = access_register(instance, address, size, &word, FALSE);

	*value = word;
	return result;
}

static sint32 write_register(void *instance, uint64 address, uint32 size, uint64 value)
{
	uint32 word = (uint32)value;

	return access_register(instance, address, size, &word, TRUE);
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceNodeOps *ops = node->ops;
	uint64 base, size, aperture, length;
	uint32 lanes;
	Pcie *p;

	if (ops->struct_size < sizeof(*ops) || !ops->get_reg || !ops->get_u32 || !args->target_ops ||
	    ops->get_reg(node->context, 0U, &base, &size) != 0 || size != REG_SIZE || (base & 3U) ||
	    ops->get_reg(node->context, 1U, &aperture, &length) != 0 || length == 0U ||
	    base > UINT64_MAX - (size - 1U) || aperture > UINT64_MAX - (length - 1U) ||
	    ops->get_u32(node->context, "num-lanes", 0U, &lanes) != 0 || lanes == 0U || lanes > 4U) {
		return -1;
	}
	p = calloc(1U, sizeof(*p));
	if (p == NULL) {
		return -1;
	}
	p->node = node;
	p->target_ops = args->target_ops;
	p->target = args->target;
	p->base = base;
	p->aperture = aperture;
	p->aperture_size = length;
	p->lanes = lanes;
	*instance = p;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Pcie *p = instance;

	if (!args->resources || args->resources->struct_size < offsetof(AthrillDeviceResourceOps, resolve_interrupt) ||
	    !args->resources->get_pci_function) {
		return -1;
	}
	p->resources = args->resources;
	p->context = args->context;
	return 0;
}

static sint32 reset(void *instance)
{
	Pcie *p = instance;
	const void *ops;

	/* The child offers its operations after the parent's connect. */
	if (!p->function && p->resources && p->resources->get_pci_function(p->context, &ops, &p->child) == 0) {
		p->function = ops;
		p->function->attach(p->child, &root_ops, p);
	}
	pci_config_reset(&p->config, description);
	memset(p->reg, 0, sizeof(p->reg));
	p->reg[ID_VAL3 / 4U] = 0x060400U;
	p->reg[LINK_CAP / 4U] = 2U | (p->lanes << 4);
	p->reg[ERROR_DATA / 4U] = 0xDEADDEADU;
	if (p->function) {
		p->function->reset(p->child);
	}
	return 0;
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Pcie *p = instance;

	for (uint32 i = 0U; i < PCI_CONFIG_WORDS; i++) {
		ATHRILL_STATE_U32(io, p, config.words[i], UINT32_MAX);
	}
	for (uint32 i = 0U; i < REG_SIZE / 4U; i++) {
		ATHRILL_STATE_U32(io, p, reg[i], UINT32_MAX);
	}
	ATHRILL_STATE_BOOL(io, p, told_outbound);
	ATHRILL_STATE_BOOL(io, p, told_inbound);
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), read_register, write_register
};

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2712-pcie", 1, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_bcm2712_pcie_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2712-pcie", "1", NULL,
	create, free, &mmio, NULL, NULL, NULL, connect, reset, NULL, NULL, NULL, &state
};
