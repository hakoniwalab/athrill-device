/* SPDX-License-Identifier: MIT */
#ifndef DMA_WORLD_H
#define DMA_WORLD_H

#include "athrill_device_if.h"
#include "../test_check.h"
#include <string.h>

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef struct {
	uint64 base[2], size[2];
	AthrillDeviceNode node;
	const AthrillDeviceDmaProviderOps *provider;
	void *instance;
	uint32 missing, connected, high, handling, raised, lowered, calls, wakes, batches;
	uint32 reads, writes, fail_read, fail_write, raise_at, lower_at, source;
	uint32 addresses[32], widths[32];
	uint8 ram[32768];
} DmaWorld;

static inline sint32 region(void *context, uint32 n, uint64 *base, uint64 *size)
{
	DmaWorld *w = context;
	if (n >= COUNT(w->base) || !w->size[n]) {
		return -1;
	}
	*base = w->base[n];
	*size = w->size[n];
	return 0;
}

static inline sint32 interrupt(void *context, const char *name, uint32 n, AthrillDeviceIrqLine *line)
{
	DmaWorld *w = context;
	TEST_CHECK(!name && n == w->connected);
	if (n == w->missing) {
		return -1;
	}
	w->connected++;
	line->value = 100U + n;
	return 0;
}

static inline sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	DmaWorld *w = context;
	TEST_CHECK(line.value >= 100U && line.value < 100U + w->connected);
	uint32 bit = 1U << (line.value - 100U);
	w->calls++;
	if (high) {
		w->raised |= bit;
		w->high |= bit;
	} else {
		w->lowered |= bit;
		w->high &= ~bit;
	}
	return 0;
}

static inline std_bool active(void *context, AthrillDeviceIrqLine line)
{
	DmaWorld *w = context;
	return (w->handling & (1U << (line.value - 100U))) != 0U;
}

static inline void wake(void *context)
{
	((DmaWorld *)context)->wakes++;
}

static inline void batch(void *context)
{
	DmaWorld *w = context;
	TEST_CHECK(w->wakes == w->batches + 1U);
	w->batches++;
}

static inline sint32 provide(void *context, const AthrillDeviceDmaProviderOps *ops, void *instance)
{
	DmaWorld *w = context;
	TEST_CHECK(ops->request && !ops->stream && ops->struct_size == sizeof(*ops));
	w->provider = ops;
	w->instance = instance;
	return 0;
}

static inline void send_request(DmaWorld *w, uint32 source, std_bool high)
{
	AthrillDeviceDmaRequestLine line = {.cell_count = 1, .cells = {source}};
	TEST_CHECK(!w->provider->request(w->instance, &line, high));
}

static inline void record_bus(DmaWorld *w, uint64 address, uint32 size)
{
	TEST_CHECK(size == 1U || size == 2U || size == 4U);
	uint32 slot = w->reads + w->writes - 1U;
	if (slot < COUNT(w->addresses)) {
		w->addresses[slot] = (uint32)address;
		w->widths[slot] = size;
	}
}

static inline sint32 fetch(void *context, uint64 address, void *data, uint32 size)
{
	DmaWorld *w = context;
	w->reads++;
	record_bus(w, address, size);
	if (w->reads == w->raise_at) {
		send_request(w, w->source, TRUE);
	}
	if (w->reads == w->fail_read || address + size > sizeof(w->ram)) {
		return -1;
	}
	memcpy(data, w->ram + address, size);
	return 0;
}

static inline sint32 store_data(void *context, uint64 address, const void *data, uint32 size)
{
	DmaWorld *w = context;
	w->writes++;
	record_bus(w, address, size);
	if (w->writes == w->lower_at) {
		send_request(w, w->source, FALSE);
	}
	if (w->writes == w->fail_write || address + size > sizeof(w->ram)) {
		return -1;
	}
	memcpy(w->ram + address, data, size);
	return 0;
}

static const AthrillDeviceTargetOps target = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
	.irq_set = irq, .irq_is_active = active, .memory_read = fetch, .memory_write = store_data, .end_batch = batch
};

static const AthrillDeviceResourceOps resources = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources),
	.get_interrupt = interrupt, .dma_provide = provide, .request_tick = wake
};

static inline void world_init(DmaWorld *w, uint64 base, uint64 mux, uint64 bytes, uint64 mux_bytes)
{
	static const AthrillDeviceNodeOps ops = {.get_reg = region};
	*w = (DmaWorld){.base = {base, mux}, .size = {bytes, mux_bytes}, .missing = UINT32_MAX};
	w->node = (AthrillDeviceNode){.ops = &ops, .context = w};
}

#endif
