/* SPDX-License-Identifier: MIT */
#ifndef RP1_BUS_H
#define RP1_BUS_H

#include "pci_config.h"

#define RP1_VECTORS 61U
#define RP1_WINDOWS 32U
/* MSIX_CFG, RP1 Peripherals 6.1. TEST is ORed with the source.
 * With IACK_EN, a message masks its interrupt until IACK clears the
 * automatic mask. IACK clears itself. INTSTAT reports the raw lines.
 */
#define RP1_ENABLE 1U
#define RP1_TEST 2U
#define RP1_IACK 4U
#define RP1_IACK_EN 8U
#define RP1_CFG_MASK (RP1_ENABLE | RP1_TEST | RP1_IACK_EN)
#define RP1_INTSTATL 0x108108U
#define RP1_INTSTATH 0x10810CU

typedef struct {
	uint64 address;
	uint64 size;
	const AthrillDeviceMmioOps *ops;
	void *instance;
} Rp1Window;

typedef struct {
	std_bool line;
	uint32 cfg;
	std_bool waiting;
} Rp1Interrupt;

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	PciConfig config;
	PciMsix msix;
	uint8 ram[0x10000U];
	std_bool told_peripheral;
	std_bool told_dma;
	Rp1Window windows[RP1_WINDOWS];
	Rp1Interrupt interrupts[RP1_VECTORS];
} Rp1;

sint32 rp1_child_target(void *instance, const AthrillDeviceTargetOps **ops, void **target);
sint32 rp1_bus_access(Rp1 *r, uint32 offset, uint32 size, uint32 *value, std_bool write);

#endif
