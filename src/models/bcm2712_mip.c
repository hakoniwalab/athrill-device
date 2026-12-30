/*
 * The BCM2712 MSI controller (brcm,bcm2712-mip). Register description
 * from OpenBSD sys/arch/arm64/dev/bcm2712_mip.c (ISC).
 * There is no public BCM2712 manual.
 *
 * Only reg 0 is here. The PCIe side writes a message number to RAISE
 * (0x00). The number includes brcm,msi-offset and selects SPI first + m.
 * L and H cover messages 0..31 and 32..63. CFG_HOST (0x20, 0x30)
 * selects edges with ones. MASK_HOST (0x40, 0x50) masks with ones.
 * STATUS_HOST (0x80, 0x90) reads pending messages. A pulse clears pending.
 *
 * Assumed: a masked edge stays pending until unmasked. With CFG zero,
 * pending holds the unmasked line high. CLEAR (0x10) takes a message
 * number and clears pending. STATUS_VPU (0xA0, 0xB0) reads pending less
 * MASK_VPU (0x60, 0x70). Nothing happens on the VPU side. Reset clears
 * CFG and pending, sets both masks to all ones and leaves all lines low.
 *
 * RAISE, CLEAR and the words between registers read zero. Writes to the
 * gaps and status words do nothing.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stdio.h>
#include <stdlib.h>

#define WINDOW_SIZE 0xC0U
#define MESSAGES 64U
#define RAISE 0x00U
#define CLEAR 0x10U
#define CFG_HOST 0x20U
#define MASK_HOST 0x40U
#define MASK_VPU 0x60U
#define STATUS_HOST 0x80U
#define STATUS_VPU 0xA0U

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *ops;
	void *target;
	uint64 base;
	uint32 offset;
	uint32 count;
	AthrillDeviceIrqLine lines[MESSAGES];
	uint64 cfg;
	uint64 mask_host;
	uint64 mask_vpu;
	uint64 pending;
	uint64 levels;
	std_bool told_invalid;
} Mip;

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceNodeOps *ops = node->ops;
	uint64 base;
	uint64 size;
	uint32 range[5];
	uint32 offset = 0U;
	uint32 extra;
	Mip *m;

	if (ops->struct_size < sizeof(*ops) || !ops->get_reg || !ops->get_u32 ||
	    ops->get_reg(node->context, 0U, &base, &size) != 0 || (base & 3U) != 0U || size != WINDOW_SIZE ||
	    !args->target_ops || !args->target_ops->irq_set) {
		return -1;
	}
	for (uint32 i = 0U; i < 5U; i++) {
		if (ops->get_u32(node->context, "msi-ranges", i, &range[i]) != 0) {
			return -1;
		}
	}
	if (ops->get_u32(node->context, "msi-ranges", 5U, &extra) == 0 ||
	    range[0] == 0U || range[0] == UINT32_MAX || range[1] != 0U || range[3] != 1U) {
		return -1;
	}
	if (ops->get_u32(node->context, "brcm,msi-offset", 0U, &offset) != 0) {
		offset = 0U;
	}
	if (offset >= MESSAGES || range[4] == 0U || range[4] > MESSAGES - offset ||
	    range[2] > UINT32_MAX - (offset + range[4] - 1U)) {
		return -1;
	}
	m = calloc(1U, sizeof(*m));
	if (m == NULL) {
		return -1;
	}
	m->node = node;
	m->ops = args->target_ops;
	m->target = args->target;
	m->base = base;
	m->offset = offset;
	m->count = range[4];
	*instance = m;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Mip *m = instance;
	const AthrillDeviceNode *node = m->node;
	uint32 cells[] = { 0U, 0U, 1U };
	uint32 phandle;
	uint32 first;

	if (!args->resources || args->resources->struct_size < sizeof(*args->resources) ||
	    !args->resources->resolve_interrupt ||
	    node->ops->get_u32(node->context, "msi-ranges", 0U, &phandle) != 0 ||
	    node->ops->get_u32(node->context, "msi-ranges", 2U, &first) != 0) {
		return -1;
	}
	for (uint32 i = m->offset; i < m->offset + m->count; i++) {
		cells[1] = first + i;
		if (args->resources->resolve_interrupt(args->context, phandle, cells, 3U, &m->lines[i]) != 0) {
			return -1;
		}
	}
	return 0;
}

static void update_lines(Mip *m)
{
	uint64 active = m->pending & ~m->mask_host;
	uint64 pulses = active & m->cfg;
	uint64 levels = active & ~m->cfg;
	uint64 changed = m->levels ^ levels;

	m->pending &= ~pulses;
	m->levels = levels;
	for (uint32 i = m->offset; i < m->offset + m->count; i++) {
		uint64 bit = 1ULL << i;

		if (changed & bit) {
			(void)m->ops->irq_set(m->target, m->lines[i], (levels & bit) != 0U);
		}
		if (pulses & bit) {
			(void)m->ops->irq_set(m->target, m->lines[i], TRUE);
			(void)m->ops->irq_set(m->target, m->lines[i], FALSE);
		}
	}
}

static void message(Mip *m, uint32 number, std_bool raise)
{
	if (number < m->offset || number >= m->offset + m->count) {
		if (!m->told_invalid) {
			m->told_invalid = TRUE;
			fprintf(stderr, "WARNING: %s: MSI message %u outside the controller's range\n",
				m->node->path, number);
		}
		return;
	}
	if (raise) {
		m->pending |= 1ULL << number;
	} else {
		m->pending &= ~(1ULL << number);
	}
	update_lines(m);
}

static std_bool valid_word(const Mip *m, uint64 address, uint32 size)
{
	return size == 4U && (address & 3U) == 0U && address >= m->base && address - m->base < WINDOW_SIZE;
}

static sint32 read_word(void *instance, uint64 address, uint32 size, uint64 *value)
{
	const Mip *m = instance;
	uint32 offset = (uint32)(address - m->base);
	uint64 word;

	if (!valid_word(m, address, size)) {
		return -1;
	}
	*value = 0U;
	if (offset % 0x10U != 0U) {
		return 0;
	}
	switch (offset & ~0x10U) {
	case CFG_HOST:
		word = m->cfg;
		break;
	case MASK_HOST:
		word = m->mask_host;
		break;
	case MASK_VPU:
		word = m->mask_vpu;
		break;
	case STATUS_HOST:
		word = m->pending;
		break;
	case STATUS_VPU:
		word = m->pending & ~m->mask_vpu;
		break;
	default:
		return 0;
	}
	*value = (uint32)(word >> ((offset & 0x10U) ? 32U : 0U));
	return 0;
}

static void set_half(uint64 *word, uint32 offset, uint32 value)
{
	uint32 shift = (offset & 0x10U) ? 32U : 0U;

	*word &= ~((uint64)UINT32_MAX << shift);
	*word |= (uint64)value << shift;
}

static sint32 write_word(void *instance, uint64 address, uint32 size, uint64 value)
{
	Mip *m = instance;
	uint32 offset = (uint32)(address - m->base);

	if (!valid_word(m, address, size)) {
		return -1;
	}
	if (offset == RAISE || offset == CLEAR) {
		message(m, (uint32)value, offset == RAISE);
	} else if (offset % 0x10U == 0U) {
		switch (offset & ~0x10U) {
		case CFG_HOST:
			set_half(&m->cfg, offset, (uint32)value);
			update_lines(m);
			break;
		case MASK_HOST:
			set_half(&m->mask_host, offset, (uint32)value);
			update_lines(m);
			break;
		case MASK_VPU:
			set_half(&m->mask_vpu, offset, (uint32)value);
			break;
		default:
			break;
		}
	}
	return 0;
}

static sint32 reset(void *instance)
{
	Mip *m = instance;

	m->cfg = 0U;
	m->mask_host = UINT64_MAX;
	m->mask_vpu = UINT64_MAX;
	m->pending = 0U;
	update_lines(m);
	return 0;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	return 0;
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Mip *m = instance;
	uint64 valid = (UINT64_MAX >> (MESSAGES - m->count)) << m->offset;
	uint64 cfg = ATHRILL_STATE_U64(io, m, cfg);
	uint64 mask = ATHRILL_STATE_U64(io, m, mask_host);
	ATHRILL_STATE_U64(io, m, mask_vpu);
	uint64 pending = ATHRILL_STATE_U64(io, m, pending);
	ATHRILL_STATE_BOOL(io, m, told_invalid);

	if ((pending & ~valid) != 0U || (pending & cfg & ~mask) != 0U) {
		io->refuse(io->context, "an impossible pending MSI");
	}
	if (io->mode == ATHRILL_STATE_LOAD) {
		/* The GIC restores its own inputs. Remember the levels without driving them. */
		m->levels = pending & ~mask & ~cfg;
	}
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), read_word, write_word
};

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2712-mip", 1, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_bcm2712_mip_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2712-mip", "1", NULL,
	create, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state
};
