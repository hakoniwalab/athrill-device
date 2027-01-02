/* SPDX-License-Identifier: MIT */
#ifndef DMA_REGISTERS_H
#define DMA_REGISTERS_H
#include "dma_world.h"
#include "athrill_dma_descriptor_impl.h"

typedef struct {
	size_t offset;
	uint32 value;
} DmaSetting;

typedef struct {
	uint32 offset, reset, keep, refuse, dynamic;
} DmaRegister;

enum {
	REG_CR, REG_ES, REG_ERQ, REG_EEI, REG_CEEI, REG_SEEI, REG_CERQ, REG_SERQ,
	REG_CDNE, REG_SSRT, REG_CERR, REG_CINT, REG_IRQ_BITS, REG_ERR, REG_HRS, REG_EARS,
	REG_DCHPRI, REG_CHCFG, REG_TCD, REG_SADDR, REG_ATTR, REG_NBYTES, REG_SLAST,
	REG_DADDR, REG_CITER, REG_DLASTSGA, REG_CSR
};

#include GLUE

static inline void start_world(DmaWorld *w)
{
	world_init(w, regions[0], regions[1], TEST_MINIMUM_REGION, TEST_MINIMUM_MUX);
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	TEST_CHECK(!model->create(&create, &w->instance));
	TEST_CHECK(!model->connect(w->instance, &connect));
	TEST_CHECK(w->connected == TEST_INTERRUPTS && w->provider);
	TEST_CHECK(!model->reset(w->instance));
}

static inline uint64 address_of(uint32 reg, uint32 n)
{
	uint32 offset = registers[reg].offset;
	if (reg == REG_CHCFG) {
		return regions[1] + offset + n * 4U;
	}
	if (reg == REG_DCHPRI) {
		offset += n ^ TEST_PRIORITY_XOR;
	}
	if (reg > REG_TCD) {
		offset += registers[REG_TCD].offset + n * TEST_STRIDE;
	}
	return regions[0] + offset;
}

static inline uint32 get_word(DmaWorld *w, uint64 address, uint32 size)
{
	uint64 value = UINT64_MAX;
	TEST_CHECK(!model->mmio->read(w->instance, address, size, &value));
	TEST_CHECK(value <= UINT32_MAX);
	return (uint32)value;
}

static inline void put_word(DmaWorld *w, uint64 address, uint32 size, uint64 value)
{
	uint32 before = w->wakes;
	TEST_CHECK(!model->mmio->write(w->instance, address, size, value));
	TEST_CHECK(w->wakes == before + 1U && w->batches == w->wakes);
}

static inline void set_reg(DmaWorld *w, uint32 reg, uint32 n, uint32 value)
{
	put_word(w, address_of(reg, n), reg == REG_DCHPRI || (reg >= REG_CEEI && reg <= REG_CINT) ? 1U : 4U, value);
}

static inline uint32 get_reg(DmaWorld *w, uint32 reg, uint32 n)
{
	return get_word(w, address_of(reg, n), reg == REG_DCHPRI || (reg >= REG_CEEI && reg <= REG_CINT) ? 1U : 4U);
}

static inline uint64 tick(DmaWorld *w)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!model->tick(w->instance, 0, &result));
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	return result.next_event_interval;
}

static inline void configure(DmaWorld *w, uint32 n, uint32 bytes, uint32 csr)
{
	set_reg(w, REG_SADDR, n, 0x100);
	set_reg(w, REG_ATTR, n, 1);
	set_reg(w, REG_NBYTES, n, bytes);
	set_reg(w, REG_DADDR, n, 0x4000);
	set_reg(w, REG_CITER, n, (TEST_COUNT & (1U << 16)) | 1U);
	set_reg(w, REG_CSR, n, csr | (TEST_BITER & (1U << 16)));
}

#endif
