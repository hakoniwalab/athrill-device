/* DWC3 host and global registers. See docs/design/state/xhci.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "xhci.h"

#include <stdlib.h>
#include <string.h>

enum { GLOBAL = 0xc100, END = 0xd000, WORDS = (END - GLOBAL) / 4 };

/* Version 3.30b. */
#define GSNPSID 0x5533330bU

/* Assumed hardware parameters. The other GHWPARAMS are zero. */
#define GHWPARAMS0 0x40000002U
#define GHWPARAMS3 0x00000005U

typedef struct {
	Xhci *host;
	uint32 global[WORDS];
} Dwc3;

static std_bool fixed(uint32 offset)
{
	return offset == 0xc120 || (offset >= 0xc140 && offset <= 0xc15c) || offset == 0xc600;
}

static uint32 read_global(const Dwc3 *d, uint32 offset)
{
	switch (offset) {
	case 0xc120: return GSNPSID;
	case 0xc140: return GHWPARAMS0;
	case 0xc14c: return GHWPARAMS3;
	default: return d->global[(offset - GLOBAL) / 4];
	}
}

static void write_global(Dwc3 *d, uint32 offset, uint32 value)
{
	if (!fixed(offset)) {
		d->global[(offset - GLOBAL) / 4] = offset == 0xc704 ? value & ~(1U << 30) : value;
	}
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Dwc3 *d = instance;
	uint64 offset = address - d->host->base;

	if (offset < GLOBAL || offset >= END) {
		return xhci_read(d->host, address, size, value);
	}
	if ((size != 1 && size != 2 && size != 4 && size != 8) || (address & (size - 1))) {
		return -1;
	}
	uint64 word = read_global(d, (uint32)offset & ~3U);

	if (size == 8) {
		*value = word | ((uint64)read_global(d, (uint32)offset + 4) << 32);
	} else {
		*value = (word >> (8U * (offset & 3))) & (UINT32_MAX >> (32 - 8 * size));
	}
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Dwc3 *d = instance;
	uint64 offset = address - d->host->base;

	if (offset < GLOBAL || offset >= END) {
		return xhci_write(d->host, address, size, value);
	}
	if ((size != 4 && size != 8) || (address & (size - 1))) {
		return -1;
	}
	write_global(d, (uint32)offset, (uint32)value);
	if (size == 8) {
		write_global(d, (uint32)offset + 4, (uint32)(value >> 32));
	}
	return 0;
}

static sint32 create_dwc3(const AthrillDeviceCreateArgs *args, void **instance)
{
	Dwc3 *d = calloc(1, sizeof(*d));

	if (!d) {
		return -1;
	}
	if (xhci_create(args, &d->host, END)) {
		free(d);
		return -1;
	}
	*instance = d;
	return 0;
}

static void destroy_dwc3(void *instance)
{
	Dwc3 *d = instance;

	xhci_destroy(d->host);
	free(d);
}

static sint32 connect_dwc3(void *instance, const AthrillDeviceConnectArgs *args)
{
	Dwc3 *d = instance;

	return xhci_connect(d->host, args);
}

static sint32 reset_dwc3(void *instance)
{
	Dwc3 *d = instance;

	memset(d->global, 0, sizeof(d->global));
	return xhci_reset(d->host);
}

static sint32 tick_dwc3(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Dwc3 *d = instance;

	return xhci_tick(d->host, now, result);
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Dwc3 *d = instance;

	xhci_fields(d->host, io);
	for (uint32 offset = GLOBAL; offset < END; offset += 4) {
		if (!fixed(offset)) {
			ATHRILL_STATE_U32(io, d, global[(offset - GLOBAL) / 4], UINT32_MAX);
		}
	}
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_mmio, write_mmio
};

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "snps,dwc3", 1, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_dwc3_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceModelOps), "dwc3", "1", NULL,
	create_dwc3, destroy_dwc3, &mmio, NULL, NULL, NULL, connect_dwc3, reset_dwc3, tick_dwc3, NULL, NULL, &state
};
