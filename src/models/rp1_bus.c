/* SPDX-License-Identifier: MIT */
#include "rp1_bus.h"

#include <stdio.h>
#include <string.h>

#define CHIP_BASE 0xC040000000ULL
#define CHIP_SIZE 0x400000U
#define CHIP_ID 0x20001927U
#define PLATFORM 2U	/* a chip, not an FPGA: assumed to be as in the RP2040 */
#define MSIX_CFG 0x108008U
#define CFG_SET 0x800U
#define CFG_CLEAR 0xC00U
#define CFG_SIZE (4U * RP1_VECTORS)
#define DMA_BASE 0x1000000000ULL

static std_bool overlaps(uint64 address, uint64 size, uint64 base, uint64 length)
{
	return address < base + length && base < address + size;
}

static sint32 mmio_register(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	Rp1 *r = target;
	uint32 slot = RP1_WINDOWS;

	if (address < CHIP_BASE + 8U || address >= CHIP_BASE + CHIP_SIZE ||
	    size == 0U || size > CHIP_BASE + CHIP_SIZE - address ||
	    !ops || !ops->read || !ops->write || !token) {
		return -1;
	}
	if (overlaps(address, size, CHIP_BASE + RP1_INTSTATL, 8U) ||
	    overlaps(address, size, CHIP_BASE + MSIX_CFG, CFG_SIZE) ||
	    overlaps(address, size, CHIP_BASE + MSIX_CFG + CFG_SET, CFG_SIZE) ||
	    overlaps(address, size, CHIP_BASE + MSIX_CFG + CFG_CLEAR, CFG_SIZE)) {
		return -1;
	}
	for (uint32 i = 0U; i < RP1_WINDOWS; i++) {
		const Rp1Window *w = &r->windows[i];

		if (w->size == 0U) {
			slot = i;
		} else if (overlaps(address, size, w->address, w->size)) {
			return -1;
		}
	}
	if (slot == RP1_WINDOWS) {
		return -1;
	}
	r->windows[slot] = (Rp1Window){address, size, ops, instance};
	token->value = slot;
	return 0;
}

static void mmio_unregister(void *target, AthrillDeviceMmioToken token)
{
	Rp1 *r = target;

	if (token.value < RP1_WINDOWS) {
		r->windows[token.value] = (Rp1Window){0};
	}
}

static sint32 irq_resolve(void *target, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	const Rp1 *r = target;

	if (spec->provider != r->node->id || !spec->provider_compatible ||
	    strcmp(spec->provider_compatible, "pci1de4,1") != 0 ||
	    spec->cell_count != 2U || spec->cells[0] >= RP1_VECTORS) {
		return -1;
	}
	line->value = spec->cells[0];
	return 0;
}

static std_bool high(const Rp1Interrupt *irq)
{
	return irq->line || (irq->cfg & RP1_TEST);
}

static void update(Rp1 *r, uint32 n, std_bool was_high)
{
	Rp1Interrupt *irq = &r->interrupts[n];

	if (!(irq->cfg & RP1_ENABLE) || !high(irq)) {
		return;
	}
	if (irq->cfg & RP1_IACK_EN) {
		if (irq->waiting) {
			return;
		}
		irq->waiting = TRUE;
	} else if (was_high) {
		return;
	}
	pci_msix_send(&r->msix, &r->config, n);
}

static sint32 irq_set(void *target, AthrillDeviceIrqLine line, std_bool asserted)
{
	Rp1 *r = target;
	Rp1Interrupt *irq;
	std_bool was_high;

	if (line.value >= RP1_VECTORS) {
		return -1;
	}
	irq = &r->interrupts[line.value];
	was_high = high(irq);
	irq->line = asserted != FALSE;
	update(r, (uint32)line.value, was_high);
	return 0;
}

static std_bool irq_is_active(void *target, AthrillDeviceIrqLine line)
{
	const Rp1 *r = target;

	return line.value < RP1_VECTORS && r->interrupts[line.value].line;
}

static void write_cfg(Rp1 *r, uint32 n, uint32 alias, uint32 value)
{
	Rp1Interrupt *irq = &r->interrupts[n];
	std_bool was_high = high(irq);

	if (alias == CFG_CLEAR) {
		irq->cfg &= ~value;
	} else {
		if (alias == CFG_SET) {
			value |= irq->cfg;
		}
		irq->cfg = value & RP1_CFG_MASK;
		if (value & RP1_IACK) {
			irq->waiting = FALSE;
		}
	}
	if (!(irq->cfg & RP1_ENABLE) || !(irq->cfg & RP1_IACK_EN)) {
		irq->waiting = FALSE;
	}
	update(r, n, was_high);
}

static sint32 window_access(const Rp1Window *w, uint64 address, uint32 size, uint32 *value, std_bool write)
{
	uint64 data;
	sint32 result;

	if (address < w->address || size > w->size - (address - w->address)) {
		return -1;
	}
	if (write) {
		return w->ops->write(w->instance, address, size, *value);
	}
	result = w->ops->read(w->instance, address, size, &data);
	if (result == 0) {
		*value = (uint32)data;
	}
	return result;
}

static uint32 raw_status(const Rp1 *r, uint32 first)
{
	uint32 status = 0U;

	for (uint32 i = first; i < RP1_VECTORS && i < first + 32U; i++) {
		if (r->interrupts[i].line) {
			status |= 1U << (i - first);
		}
	}
	return status;
}

sint32 rp1_bus_access(Rp1 *r, uint32 offset, uint32 size, uint32 *value, std_bool write)
{
	uint64 address = CHIP_BASE + offset;
	uint32 delta = offset - MSIX_CFG;
	uint32 alias = delta & ~0x3FFU;
	uint32 index = delta - alias;

	if (offset < 8U) {
		if (!write) {
			*value = pci_extract(offset < 4U ? CHIP_ID : PLATFORM, offset & 3U, size);
		}
		return 0;
	}
	if (offset >= RP1_INTSTATL && offset < RP1_INTSTATH + 4U) {
		if (size != 4U) {
			return -1;
		}
		if (!write) {
			*value = raw_status(r, offset == RP1_INTSTATL ? 0U : 32U);
		}
		return 0;
	}
	if (index < CFG_SIZE && (alias == 0U || alias == CFG_SET || alias == CFG_CLEAR)) {
		if (size != 4U) {
			return -1;
		}
		if (write) {
			write_cfg(r, index / 4U, alias, *value);
		} else {
			*value = r->interrupts[index / 4U].cfg;
		}
		return 0;
	}
	for (uint32 i = 0U; i < RP1_WINDOWS; i++) {
		const Rp1Window *w = &r->windows[i];

		if (w->size && overlaps(address, size, w->address, w->size)) {
			return window_access(w, address, size, value, write);
		}
	}
	if (!r->told_peripheral) {
		r->told_peripheral = TRUE;
		fprintf(stderr, "WARNING: %s: RP1 peripheral at offset 0x%x\n", r->node->path, offset);
	}
	if (!write) {
		*value = 0U;
	}
	return 0;
}

static uint64 time_now(void *target)
{
	const Rp1 *r = target;

	return r->target_ops->time_now ? r->target_ops->time_now(r->target) : 0U;
}

static uint64 time_frequency_hz(void *target)
{
	const Rp1 *r = target;

	return r->target_ops->time_frequency_hz ? r->target_ops->time_frequency_hz(r->target) : 0U;
}

static sint32 clock_frequency_hz(void *target, AthrillDeviceNodeId node, const char *name, uint64 *frequency)
{
	const Rp1 *r = target;

	return r->target_ops->clock_frequency_hz ?
		r->target_ops->clock_frequency_hz(r->target, node, name, frequency) : -1;
}

static std_bool dma_address(Rp1 *r, uint64 address, uint32 size, uint64 *pci)
{
	/* Both dma-ranges cover the same PCI window. Check the whole transfer
	 * before adding the base so a crossing cannot wrap back into it. */
	uint64 offset = address < DMA_BASE ? address : address - DMA_BASE;

	if (r->msix.ops && r->msix.root && (pci_config_read(&r->config, PCI_COMMAND) & PCI_MASTER) &&
	    size != 0U && offset < DMA_BASE && size <= DMA_BASE - offset) {
		*pci = DMA_BASE + offset;
		return TRUE;
	}
	if (!r->told_dma) {
		r->told_dma = TRUE;
		fprintf(stderr, "WARNING: %s: RP1 DMA refused at 0x%llx, size %u\n",
			r->node->path, (unsigned long long)address, size);
	}
	return FALSE;
}

static std_bool on_chip(uint64 address)
{
	return address >= CHIP_BASE && address < CHIP_BASE + CHIP_SIZE;
}

static std_bool valid_chip_access(uint64 address, uint32 size)
{
	return (size == 1U || size == 2U || size == 4U) && address % size == 0U &&
		size <= CHIP_BASE + CHIP_SIZE - address;
}

static sint32 memory_read(void *target, uint64 address, void *data, uint32 size)
{
	Rp1 *r = target;
	uint64 pci;

	if (on_chip(address)) {
		uint8 *bytes = data;
		uint32 value;
		sint32 result;

		if (!valid_chip_access(address, size)) {
			return -1;
		}
		result = rp1_bus_access(r, (uint32)(address - CHIP_BASE), size, &value, FALSE);
		if (result == 0) {
			for (uint32 i = 0U; i < size; i++) {
				bytes[i] = (uint8)(value >> (8U * i));
			}
		}
		return result;
	}
	if (!dma_address(r, address, size, &pci)) {
		return -1;
	}
	return r->msix.ops->memory_read(r->msix.root, pci, data, size);
}

static sint32 memory_write(void *target, uint64 address, const void *data, uint32 size)
{
	Rp1 *r = target;
	uint64 pci;

	if (on_chip(address)) {
		const uint8 *bytes = data;
		uint32 value = 0U;

		if (!valid_chip_access(address, size)) {
			return -1;
		}
		for (uint32 i = 0U; i < size; i++) {
			value |= (uint32)bytes[i] << (8U * i);
		}
		return rp1_bus_access(r, (uint32)(address - CHIP_BASE), size, &value, TRUE);
	}
	if (!dma_address(r, address, size, &pci)) {
		return -1;
	}
	return r->msix.ops->memory_write(r->msix.root, pci, data, size);
}

static sint32 host_value(void *target, const char *key, const char **value)
{
	const Rp1 *r = target;

	return r->target_ops->host_value ? r->target_ops->host_value(r->target, key, value) : -1;
}

static sint32 console_write(void *target, uint32 channel, uint8 data)
{
	const Rp1 *r = target;

	return r->target_ops->console_write ? r->target_ops->console_write(r->target, channel, data) : -1;
}

static void end_batch(void *target)
{
	const Rp1 *r = target;

	if (r->target_ops->end_batch) {
		r->target_ops->end_batch(r->target);
	}
}

sint32 rp1_child_target(void *instance, const AthrillDeviceTargetOps **ops, void **target)
{
	static const AthrillDeviceTargetOps bus = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(bus),
		.mmio_register = mmio_register,
		.mmio_unregister = mmio_unregister,
		.irq_resolve = irq_resolve,
		.irq_set = irq_set,
		.irq_is_active = irq_is_active,
		.time_now = time_now,
		.time_frequency_hz = time_frequency_hz,
		.clock_frequency_hz = clock_frequency_hz,
		.memory_read = memory_read,
		.memory_write = memory_write,
		.host_value = host_value,
		.console_write = console_write,
		.end_batch = end_batch
	};

	*ops = &bus;
	*target = instance;
	return 0;
}
