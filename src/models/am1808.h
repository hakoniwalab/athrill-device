/* SPDX-License-Identifier: MIT */
#ifndef AM1808_H
#define AM1808_H

#include "models.h"
#include "athrill_clock_rate.h"

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	uint64 base;
} Am1808Device;

typedef struct {
	std_bool active, repeat;
} Am1808DmaEvent;

/* A DMA register access may request the same line before the first pulse
 * returns. Finish its falling edge before issuing the next rising edge. */
static inline void am1808_dma_event(const Am1808Device *dev, Am1808DmaEvent *event, const char *name)
{
	if (!dev->resources->dma_request) {
		return;
	}
	if (event->active) {
		event->repeat = TRUE;
		return;
	}
	event->active = TRUE;
	do {
		event->repeat = FALSE;
		dev->resources->dma_request(dev->context, name, TRUE);
		dev->resources->dma_request(dev->context, name, FALSE);
	} while (event->repeat);
	event->active = FALSE;
}

static inline sint32 am1808_init(Am1808Device *dev, const AthrillDeviceCreateArgs *args, uint32 minimum)
{
	uint64 size;
	dev->node = args->node;
	dev->target_ops = args->target_ops;
	dev->target = args->target;
	if (!dev->node->ops->get_reg || dev->node->ops->get_reg(dev->node->context, 0, &dev->base, &size) != 0 ||
	    size < minimum || (dev->base & 3U)) {
		return -1;
	}
	return 0;
}

static inline void am1808_connect(Am1808Device *dev, const AthrillDeviceConnectArgs *args)
{
	dev->resources = args->resources;
	dev->context = args->context;
}

static inline uint64 am1808_frequency(const Am1808Device *dev)
{
	const AthrillDeviceNode *node = dev->node;
	uint32 hz;
	uint64 clock;
	if (node->ops->get_u32 && node->ops->get_u32(node->context, "clock-frequency", 0, &hz) == 0) {
		return hz;
	}
	if (dev->resources->get_fixed_clock != NULL &&
	    dev->resources->get_fixed_clock(dev->context, 0, &clock) == 0) {
		return clock;
	}
	if (dev->target_ops->clock_frequency_hz != NULL &&
	    dev->target_ops->clock_frequency_hz(dev->target, node->id, NULL, &clock) == 0) {
		return clock;
	}
	return 0;
}

static inline void am1808_reschedule(const Am1808Device *dev)
{
	if (dev->resources->request_tick != NULL) {
		dev->resources->request_tick(dev->context);
	}
}

static inline std_bool am1808_access(const Am1808Device *dev, uint64 address, uint32 size, uint32 limit)
{
	return address >= dev->base && address - dev->base < limit &&
		(size == 1 || size == 2 || size == 4) && (address & 3U) + size <= 4;
}

static inline uint32 am1808_mask(uint32 size)
{
	return UINT32_MAX >> (32 - size * 8);
}

static inline uint32 am1808_extract(uint32 word, uint64 address, uint32 size)
{
	return (word >> (8 * (address & 3U))) & am1808_mask(size);
}

static inline uint32 am1808_merge(uint32 old, uint64 address, uint32 size, uint32 value)
{
	unsigned shift = 8 * (address & 3U);
	uint32 mask = am1808_mask(size) << shift;
	return (old & ~mask) | ((value << shift) & mask);
}

#endif
