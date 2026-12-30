/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#ifndef ATHRILL_PROTOCOL_PCI_H
#define ATHRILL_PROTOCOL_PCI_H

#include "athrill_device_if.h"

#ifdef __cplusplus
extern "C" {
#endif

/* A bus master's transfers in PCI address space. Return 0 or -1. */
typedef struct {
	sint32 (*memory_read)(void *root, uint64 address, void *data, uint32 size);
	sint32 (*memory_write)(void *root, uint64 address, const void *data, uint32 size);
} AthrillPciRootOps;

typedef struct {
	void (*attach)(void *instance, const AthrillPciRootOps *root_ops, void *root);
	void (*reset)(void *instance);
	/* Word offsets below 4096. Bit n of byte_mask selects byte n of value. */
	uint32 (*config_read)(void *instance, uint32 offset);
	void (*config_write)(void *instance, uint32 offset, uint32 value, uint32 byte_mask);
	/* Aligned transfers of 1, 2 or 4 bytes. Return 0, 1 if unclaimed, -1 on error. */
	sint32 (*memory_read)(void *instance, uint64 address, uint32 size, uint32 *value);
	sint32 (*memory_write)(void *instance, uint64 address, uint32 size, uint32 value);
} AthrillPciFunctionOps;

#ifdef __cplusplus
}
#endif

#endif
