/* Issue 281: the STM32 DMA. SPDX-License-Identifier: MIT */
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

/* CIRC is set in a stream that runs: CR is only for a stream that is off. */
static int cr_while_enabled(void)
{
	uint32 i;

	set_up();
	for (i = 0U; i < 4U; i++) {
		ram[i] = (uint8)(i + 1U);
	}
	program(0U, TDR, RAM, 4U, CHSEL(3) | CR_MINC | CR_M2P);
	wr(S(0, 0), CHSEL(3) | CR_MINC | CR_M2P | CR_EN);
	wr(S(0, 0), CHSEL(3) | CR_MINC | CR_M2P | CR_EN | CR_CIRC);
	repro_limit(10U);
	line(0U, 3U, TRUE);
	return repro_result(((rd(S(0, 0)) & CR_EN) != 0U) && (rd(S(0, 1)) == 0U),
		"CIRC set in a one-shot stream: after %u items CR 0x%x, NDTR %u", tdr_len, rd(S(0, 0)), rd(S(0, 1)));
}

/* TCIF is there; TCIE comes after it. */
static int tcie_later(void)
{
	uint32 before;

	set_up();
	program(0U, TDR, RAM, 1U, CHSEL(3) | CR_MINC | CR_M2P | CR_EN);
	line(0U, 3U, TRUE);
	before = raised[11];
	wr(S(0, 0), rd(S(0, 0)) | CR_TCIE);
	if (m->tick != NULL) {
		AthrillDeviceTickResult result = {0};

		TEST_CHECK(m->tick(dev, ++now, &result) == 0);
	}
	return repro_result(((rd(0x00U) & 0x20U) != 0U) && (raised[11] == before),
		"LISR 0x%x (TCIF 0x20), then TCIE 1: %u interrupts", rd(0x00U), raised[11] - before);
}

/* DIR = 2, PINC and MINC: no request is needed. */
static int memory_to_memory(void)
{
	uint32 i, without, status;

	set_up();
	for (i = 0U; i < 4U; i++) {
		ram[i] = (uint8)(0x11U * (i + 1U));
	}
	program(0U, RAM, RAM + 0x20U, 4U, (2U << 6) | CR_MINC | (1U << 9) | CR_EN);
	status = rd(0x00U);
	without = rd(S(0, 1));
	line(0U, 0U, TRUE);
	return repro_result(((status & 0x20U) == 0U) || (memcmp(&ram[0x20], ram, 4U) != 0),
		"4 items: NDTR %u without a request; with one the copy of 11 22 33 44 is %02x %02x %02x %02x", without,
		ram[0x20], ram[0x21], ram[0x22], ram[0x23]);
}

static void line_of(uint32 requester, std_bool asserted)
{
	AthrillDeviceDmaRequestLine l;

	memset(&l, 0, sizeof(l));
	l.requester = requester;
	l.cell_count = 4U;
	l.cells[1] = 3U;
	TEST_CHECK(provider->request(dev, &l, asserted) == 0);
}

/* Two requesters on stream 0, channel 3: the second goes on asking. */
static int two_requesters(void)
{
	set_up();
	line_of(1U, TRUE);
	line_of(2U, TRUE);
	line_of(1U, FALSE);
	program(0U, TDR, RAM, 1U, CHSEL(3) | CR_MINC | CR_M2P | CR_EN);
	return repro_result(tdr_len == 0U, "requesters 1 and 2 high, 1 low again: the stream moves %u items", tdr_len);
}

/* Bytes from RDR, words to memory; EN is cleared after 2 of 8 bytes. */
static int packed_bytes(void)
{
	uint32 i, status;

	set_up();
	rdr_in = "ABCDEFGH";
	program(1U, RDR, RAM, 8U, CHSEL(4) | CR_MINC | (2U << 13));
	wr(S(1, 5), (1U << 2) | 3U);		/* DMDIS: with the FIFO */
	wr(S(1, 0), CHSEL(4) | CR_MINC | (2U << 13) | CR_EN);
	for (i = 0U; i < 2U; i++) {
		line(1U, 4U, TRUE);
	}
	wr(S(1, 0), rd(S(1, 0)) & ~CR_EN);
	status = rd(0x00U);
	return repro_result((rdr_pos == 2U) && ((ram[0] != 'A') || (ram[1] != 'B')),
		"%u bytes taken from RDR, EN cleared: memory %02x %02x (41 42 taken), LISR 0x%x (TCIF1 0x800)", rdr_pos, ram[0], ram[1], status);
}

static const ReproCase cases[] = {
	{ "service-limit", service_limit }, { "over-32-bits", over_32_bits }, { "cr-while-enabled", cr_while_enabled },
	{ "tcie-later", tcie_later }, { "memory-to-memory", memory_to_memory }, { "two-requesters", two_requesters },
	{ "packed-bytes", packed_bytes },
};
REPRO_MAIN(cases)
