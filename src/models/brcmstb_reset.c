/*
 * The BCM2712 resets. Register descriptions from OpenBSD
 * sys/dev/fdt/bcmstbrescal.c and sys/dev/fdt/bcmstbreset.c (ISC).
 * There is no public BCM2712 manual.
 *
 * brcm,bcm7216-pcie-sata-rescal: START (0x00) and CTRL (0x04) keep
 * all bits. Calibration takes no time. Assumed: STATUS (0x08) reads
 * START bit 0 with the other bits zero and ignores writes. Reset to zero.
 *
 * brcm,brcmstb-reset: each 0x18 byte bank has 32 lines. Write ones to
 * SET (0x00) to assert lines and to CLEAR (0x04) to deassert them.
 * Assumed: SET and CLEAR read zero, STATUS (0x08) reads asserted lines,
 * and reset deasserts all lines. The lines have no effect on other models.
 *
 * The remaining words read zero and ignore writes.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stdlib.h>
#include <string.h>

#define RESCAL_SIZE 0x10U
#define BANK_SIZE 0x18U
#define STATUS 0x08U

typedef struct {
	uint64 base;
	uint32 start;
	uint32 ctrl;
} Rescal;

typedef struct {
	uint64 base;
	uint32 bank_count;
	uint32 asserted[];
} BrcmstbReset;

static sint32 window(const AthrillDeviceNode *node, uint64 *base, uint64 *size)
{
	const AthrillDeviceNodeOps *ops = node->ops;

	if (ops->struct_size < sizeof(*ops) || ops->get_reg == NULL ||
	    ops->get_reg(node->context, 0U, base, size) != 0 || (*base & 3U) != 0U) {
		return -1;
	}
	return 0;
}

static std_bool valid_word(uint64 base, uint64 length, uint64 address, uint32 size)
{
	return size == 4U && (address & 3U) == 0U && address >= base && address - base < length;
}

static sint32 rescal_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	uint64 base;
	uint64 size;
	Rescal *r;

	if (window(args->node, &base, &size) != 0 || size != RESCAL_SIZE) {
		return -1;
	}
	r = calloc(1U, sizeof(*r));
	if (r == NULL) {
		return -1;
	}
	r->base = base;
	*instance = r;
	return 0;
}

static sint32 rescal_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	const Rescal *r = instance;

	if (!valid_word(r->base, RESCAL_SIZE, address, size)) {
		return -1;
	}
	switch (address - r->base) {
	case 0x00U:
		*value = r->start;
		break;
	case 0x04U:
		*value = r->ctrl;
		break;
	case STATUS:
		*value = r->start & 1U;
		break;
	default:
		*value = 0U;
		break;
	}
	return 0;
}

static sint32 rescal_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Rescal *r = instance;

	if (!valid_word(r->base, RESCAL_SIZE, address, size)) {
		return -1;
	}
	if (address == r->base) {
		r->start = (uint32)value;
	} else if (address - r->base == 0x04U) {
		r->ctrl = (uint32)value;
	}
	return 0;
}

static sint32 rescal_reset(void *instance)
{
	Rescal *r = instance;

	r->start = 0U;
	r->ctrl = 0U;
	return 0;
}

static void rescal_fields(void *instance, const AthrillStateIo *io)
{
	Rescal *r = instance;

	ATHRILL_STATE_U32(io, r, start, UINT32_MAX);
	ATHRILL_STATE_U32(io, r, ctrl, UINT32_MAX);
}

static sint32 reset_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	uint64 base;
	uint64 size;
	uint64 count;
	BrcmstbReset *r;

	if (window(args->node, &base, &size) != 0 || size == 0U || size % BANK_SIZE != 0U) {
		return -1;
	}
	count = size / BANK_SIZE;
	if (count > UINT32_MAX || count > (SIZE_MAX - sizeof(*r)) / sizeof(uint32)) {
		return -1;
	}
	r = calloc(1U, sizeof(*r) + count * sizeof(uint32));
	if (r == NULL) {
		return -1;
	}
	r->base = base;
	r->bank_count = (uint32)count;
	*instance = r;
	return 0;
}

static sint32 reset_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	const BrcmstbReset *r = instance;
	uint64 distance = address - r->base;

	if (!valid_word(r->base, (uint64)r->bank_count * BANK_SIZE, address, size)) {
		return -1;
	}
	*value = distance % BANK_SIZE == STATUS ? r->asserted[distance / BANK_SIZE] : 0U;
	return 0;
}

static sint32 reset_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	BrcmstbReset *r = instance;
	uint64 distance = address - r->base;

	if (!valid_word(r->base, (uint64)r->bank_count * BANK_SIZE, address, size)) {
		return -1;
	}
	if (distance % BANK_SIZE == 0x00U) {
		r->asserted[distance / BANK_SIZE] |= (uint32)value;
	} else if (distance % BANK_SIZE == 0x04U) {
		r->asserted[distance / BANK_SIZE] &= ~(uint32)value;
	}
	return 0;
}

static sint32 reset_lines(void *instance)
{
	BrcmstbReset *r = instance;

	memset(r->asserted, 0, r->bank_count * sizeof(uint32));
	return 0;
}

static void reset_fields(void *instance, const AthrillStateIo *io)
{
	BrcmstbReset *r = instance;

	for (uint32 i = 0U; i < r->bank_count; i++) {
		ATHRILL_STATE_U32(io, r, asserted[i], UINT32_MAX);
	}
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

static const AthrillDeviceMmioOps rescal_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), rescal_read, rescal_write
};

static const AthrillDeviceStateOps rescal_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm7216-pcie-sata-rescal", 1, NULL, rescal_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_brcmstb_rescal_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "brcmstb-rescal", "1", NULL,
	rescal_create, free, &rescal_mmio, NULL, NULL, NULL, NULL, rescal_reset, tick, NULL, NULL, &rescal_state
};

static const AthrillDeviceMmioOps reset_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), reset_read, reset_write
};

static const AthrillDeviceStateOps reset_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,brcmstb-reset", 1, NULL, reset_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_brcmstb_reset_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "brcmstb-reset", "1", NULL,
	reset_create, free, &reset_mmio, NULL, NULL, NULL, NULL, reset_lines, tick, NULL, NULL, &reset_state
};
