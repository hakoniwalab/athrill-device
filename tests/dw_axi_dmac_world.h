/* A device tree and connections for the DesignWare AXI DMA tests.
 * SPDX-License-Identifier: MIT
 */
#ifndef DW_AXI_DMAC_WORLD_H
#define DW_AXI_DMAC_WORLD_H

#include "models.h"

#include <string.h>

#define BASE 0x1000U
#define CH(n) (0x100U * ((n) + 1U))
#define GO(n) (0x101U << (n))
#define SUSPEND(n) (0x1010000U << (n))
#define ABORT(n) (UINT64_C(0x10100000000) << (n))
#define VALID (UINT64_C(1) << 63)
#define LAST (UINT64_C(1) << 62)
#define IOC (UINT64_C(1) << 58)
#define TO(n) ((UINT64_C(1) << 32) | ((n) << 11))
#define FROM(n) ((UINT64_C(2) << 32) | ((n) << 4))

enum {
	CFG = 0x10, CHEN = 0x18, INTS = 0x30, RESET = 0x58,
	SAR = 0, DAR = 8, TS = 0x10, CTL = 0x18, CONFIG = 0x20, LLP = 0x28, STATUS = 0x30,
	ENABLE = 0x80, FLAGS = 0x88, SIGNAL = 0x90, CLEAR = 0x98
};

static const AthrillDeviceModelOps *const model = &athrill_device_dw_axi_dmac_model;

typedef struct {
	uint32 channels, cells, interrupts;
	uint64 size;
	AthrillDeviceNode node;
	void *dma;
	const AthrillDeviceDmaProviderOps *provider;
	void *provider_instance;
} Device;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	*address = BASE;
	*size = ((Device *)context)->size;
	return index == 0U ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	const Device *d = context;

	if (index != 0U) {
		return -1;
	}
	if (strcmp(name, "dma-channels") == 0) {
		*value = d->channels;
	} else if (strcmp(name, "#dma-cells") == 0) {
		*value = d->cells;
	} else {
		return -1;
	}
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	const Device *d = context;

	if (name != NULL || index >= d->interrupts) {
		return -1;
	}
	line->value = 17U;
	return 0;
}

static sint32 provide(void *context, const AthrillDeviceDmaProviderOps *ops, void *instance)
{
	Device *d = context;

	d->provider = ops;
	d->provider_instance = instance;
	return 0;
}

static sint32 create(Device *d, const AthrillDeviceTargetOps *target, void *context)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = get_reg, .get_u32 = get_u32
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .dma_provide = provide
	};
	AthrillDeviceCreateArgs args = {target, context, &d->node};
	AthrillDeviceConnectArgs connect = {&resources, d};

	d->node = (AthrillDeviceNode){ .path = "/dma", .ops = &node, .context = d };
	if (model->create(&args, &d->dma) != 0) {
		return -1;
	}
	if (model->connect(d->dma, &connect) != 0) {
		model->destroy(d->dma);
		return -1;
	}
	return model->reset(d->dma);
}

static sint32 request(Device *d, uint32 number, std_bool level)
{
	AthrillDeviceDmaRequestLine line = { .cell_count = 1U, .cells = {number} };

	return d->provider->request(d->provider_instance, &line, level);
}

#endif
