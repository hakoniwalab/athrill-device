/* Issue 281: streams of the STM32 DMA that stop. SPDX-License-Identifier: MIT */
#include "athrill_device_if.h"
#include <string.h>

/* The bus of the test, and two bytes at the end of the 32-bit addresses */
static unsigned long long moved;
static unsigned char last[2];
static sint32 memory_write_base(void *t, uint64 address, const void *data, uint32 size);
static sint32 memory_write(void *t, uint64 address, const void *data, uint32 size)
{
	moved++;
	if (address >= 0xFFFFFFFEULL && address <= 0xFFFFFFFFULL && size == 1U) {
		memcpy(&last[address - 0xFFFFFFFEULL], data, 1U);
		return 0;
	}
	return memory_write_base(t, address, data, size);
}
#define memory_write(...) memory_write_base(__VA_ARGS__)
#define main dma_test_main
#include "../test_stm32_dma.c"
#undef main
#undef memory_write
#include "repro.h"

static void set_up(void)
{
	static AthrillDeviceTargetOps target_ops;
	static AthrillDeviceNodeOps node_ops;
	static AthrillDeviceResourceOps resources;
	static AthrillDeviceNode node = { 0U, "/soc/dma@40026000", "st,stm32-dma-v1", &node_ops, NULL };
	const AthrillDeviceCreateArgs args = { .target_ops = &target_ops, .node = &node };
	const AthrillDeviceConnectArgs connect = { .resources = &resources };

	target_ops.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
	target_ops.struct_size = sizeof(target_ops);
	target_ops.time_now = time_now;
	target_ops.irq_set = irq_set;
	target_ops.memory_read = memory_read;
	target_ops.memory_write = memory_write;
	node_ops.get_u32 = get_u32;
	resources.get_interrupt = get_interrupt;
	resources.dma_provide = dma_provide;
	TEST_CHECK(m->validate(&node, NULL, 0U) == 0 && m->create(&args, &dev) == 0 && m->connect(dev, &connect) == 0);
	reset_all();
	moved = 0U;
}

/* A circular stream whose request stays high. It goes on only when the request is told again. */
static int service_limit(void)
{
	unsigned long long first, later;
	uint32 i;

	set_up();
	program(0U, RAM, RAM + 0x20U, 16U, CHSEL(3) | CR_MINC | CR_CIRC | CR_EN);
	repro_limit(10U);
	line(0U, 3U, TRUE);
	first = moved;
	for (i = 0U; i < 1000U; i++) {
		AthrillDeviceTickResult result = {0};

		now += 1000U;
		if (m->tick != NULL) {
			TEST_CHECK(m->tick(dev, now, &result) == 0);
		}
		(void)rd(S(0, 1));
	}
	later = moved;
	line(0U, 3U, TRUE);
	return repro_result(later == first && moved > later, "EN %u, request high: %llu items, after 1000 ticks %llu, after the request is told again %llu",
		rd(S(0, 0)) & 1U, first, later, moved);
}

static int over_32_bits(void)
{
	uint32 status;

	set_up();
	program(0U, RAM, 0xFFFFFFFEU, 4U, CHSEL(3) | CR_MINC | CR_TCIE | (1U << 2) | CR_EN);
	line(0U, 3U, TRUE);
	status = rd(0x00U);
	return repro_result((rd(S(0, 0)) & CR_EN) != 0U && (status & 8U) == 0U,
		"M0AR 0xfffffffe, 4 items: NDTR %u, EN %u, LISR 0x%x (TEIF 0x8), interrupts %u",
		rd(S(0, 1)), rd(S(0, 0)) & 1U, status, raised[11]);
}

static const ReproCase cases[] = { { "service-limit", service_limit }, { "over-32-bits", over_32_bits } };
REPRO_MAIN(cases)
