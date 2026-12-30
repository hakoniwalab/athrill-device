/* SPDX-License-Identifier: MIT */
#include "rp1_gpio.h"

#include <stdio.h>

#define IRQRESET (1U << 28)
#define RISE (1U << 21)
#define FALL (1U << 20)
#define EDGES 0x03300000U
#define INTR 0x100U
#define INTE 0x11CU
#define INTF 0x120U
#define INTS 0x124U

static World w;

static uint32 rd(uint32 offset)
{
	uint64 value;

	TEST_CHECK(model->mmio->read(w.gpio, BASE + offset, 4U, &value) == 0);
	return (uint32)value;
}

static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(w.gpio, BASE + offset, 4U, value) == 0);
}

static void reset(void)
{
	TEST_CHECK(model->reset(w.gpio) == 0 && w.irqs == 0U);
}

static void registers(void)
{
	uint64 value;

	for (uint32 b = 0U; b < 3U; b++) {
		uint32 bank = BANK(b);
		uint32 width = starts[b + 1U] - starts[b];
		uint32 mask = (1U << width) - 1U;

		for (uint32 n = 0U; n < width; n++) {
			uint32 pin = starts[b] + n;

			TEST_CHECK(rd(bank + CTRL(n)) == 0x9FU);
			TEST_CHECK(rd(bank + STATUS(n)) == 0x04400000U);
			TEST_CHECK(rd(PADS + bank + PAD(n)) == (pin < 9U ? 0x9AU : 0x96U));
			TEST_CHECK(w.levels[pin] == (pin < 9U) && w.edges[pin]);
		}
		TEST_CHECK(rd(RIO + bank + 8U) == 0U && rd(RIO + bank + 12U) == 0U);
		for (uint32 offset = INTR; offset <= INTS; offset += 4U) {
			TEST_CHECK(rd(bank + offset) == 0U);
		}
		for (uint32 window = IO; window <= PADS; window += 0x10000U) {
			uint32 base = window + bank;
			uint32 hole = window == IO ? CTRL(width) : window == RIO ? 16U : PAD(width);

			wr(base + hole + SET, UINT32_MAX);
			TEST_CHECK(rd(base + hole) == 0U && rd(base + 0x3FFCU) == 0U);
			for (uint32 size = 1U; size <= 8U; size *= 2U) {
				if (size != 4U) {
					TEST_CHECK(model->mmio->read(w.gpio, BASE + base, size, &value) == -1);
					TEST_CHECK(model->mmio->write(w.gpio, BASE + base, size, 0U) == -1);
				}
			}
			TEST_CHECK(model->mmio->read(w.gpio, BASE + base + 2U, 4U, &value) == -1);
			TEST_CHECK(model->mmio->write(w.gpio, BASE + base + 1U, 4U, 0U) == -1);
		}
		wr(PADS + bank, UINT32_MAX);
		TEST_CHECK(rd(PADS + bank) == 1U);
		wr(PADS + bank + CLEAR, 1U);
		TEST_CHECK(rd(PADS + bank) == 0U);
		wr(PADS + bank + PAD(0U), UINT32_MAX);
		TEST_CHECK(rd(PADS + bank + PAD(0U)) == 0xFFU);
		wr(bank + CTRL(0U), UINT32_MAX);
		TEST_CHECK(rd(bank + CTRL(0U)) == 0xCFF3FFFFU);
		wr(RIO + bank, UINT32_MAX);
		wr(RIO + bank + 4U, UINT32_MAX);
		TEST_CHECK(rd(RIO + bank) == mask && rd(RIO + bank + 4U) == mask);
		wr(bank + INTE, UINT32_MAX);
		wr(bank + INTF, UINT32_MAX);
		TEST_CHECK(rd(bank + INTE) == mask && rd(bank + INTF) == mask);
	}
	TEST_CHECK(model->mmio->read(w.gpio, BASE - 4U, 4U, &value) == -1);
	TEST_CHECK(model->mmio->write(w.gpio, BASE + 0xC000U, 4U, 0U) == -1);
	reset();
}

static void aliases(void)
{
	static const uint32 offsets[] = { CTRL(10U), 0x104U, 0x108U, 0x110U, 0x114U, INTE, INTF,
		RIO, RIO + 4U, PADS + PAD(10U) };

	for (uint32 i = 0U; i < sizeof(offsets) / sizeof(offsets[0]); i++) {
		uint32 address = offsets[i];

		wr(address, 3U);
		wr(address + XOR, 6U);
		TEST_CHECK(rd(address) == 5U);
		wr(address + SET, 10U);
		TEST_CHECK(rd(address) == 15U);
		wr(address + CLEAR, 9U);
		for (uint32 alias = 0U; alias <= CLEAR; alias += XOR) {
			TEST_CHECK(rd(address + alias) == 6U);
		}
	}
	reset();
	for (uint32 alias = 0U; alias <= CLEAR; alias += XOR) {
		wr(alias + STATUS(0U), UINT32_MAX);
		wr(alias + INTR, UINT32_MAX);
		wr(alias + 0x10CU, UINT32_MAX);
		wr(alias + 0x118U, UINT32_MAX);
		wr(alias + INTS, UINT32_MAX);
		wr(alias + RIO + 8U, UINT32_MAX);
		wr(alias + RIO + 12U, UINT32_MAX);
		TEST_CHECK(rd(alias + STATUS(0U)) == 0x04400000U && rd(alias + INTR) == 0U);
		TEST_CHECK(rd(alias + INTS) == 0U && rd(alias + 0x10CU) == 0U && rd(alias + 0x118U) == 0U);
		TEST_CHECK(rd(alias + RIO + 8U) == 0U && rd(alias + RIO + 12U) == 0U);
	}
}

static void banks(void)
{
	for (uint32 b = 0U; b < 3U; b++) {
		uint32 bank = BANK(b);
		uint32 last = starts[b + 1U] - starts[b] - 1U;
		uint32 bits = 1U | (1U << last);

		wr(bank + CTRL(0U), 5U | RISE);
		wr(bank + CTRL(last), 5U | RISE);
		wr(PADS + bank + PAD(0U), 0x40U);
		wr(PADS + bank + PAD(last), 0x40U);
		wr(RIO + bank + 4U, bits);
		wr(bank + INTE, bits);
		wr(RIO + bank, bits);
		TEST_CHECK(w.levels[starts[b]] && w.levels[starts[b + 1U] - 1U]);
		TEST_CHECK(rd(RIO + bank + 8U) == bits && rd(RIO + bank + 12U) == bits);
		TEST_CHECK(rd(bank + INTR) == bits && rd(bank + INTS) == bits);
		TEST_CHECK(w.irqs == (1U << (b + 1U)) - 1U);
		wr(bank + CTRL(last) + SET, IRQRESET);
		TEST_CHECK(rd(bank + INTR) == 1U && w.irqs == (1U << (b + 1U)) - 1U);
	}
	reset();
}

static void signals(void)
{
	const uint32 ctrl = CTRL(10U);
	const uint32 status = STATUS(10U);
	const uint32 pad = PADS + PAD(10U);
	const uint32 bit = 1U << 10;
	static const uint32 from_low[] = { 0U, 1U, 0U, 1U };
	static const uint32 from_high[] = { 1U, 0U, 0U, 1U };

	wr(pad, 0x40U);
	wr(RIO, bit);
	wr(RIO + 4U, bit);
	TEST_CHECK(rd(status) == 0x04400000U);
	wr(ctrl, 5U);
	TEST_CHECK(rd(status) == 0x0AAE3300U && w.levels[10]);
	wr(pad + SET, 0x80U);
	TEST_CHECK(rd(status) == 0x07703300U && !w.levels[10]);
	wr(pad + CLEAR, 0x80U);
	wr(pad + CLEAR, 0x40U);
	TEST_CHECK(w.levels[10] && rd(RIO + 8U) == 0U && (rd(status) & EDGES) == EDGES);
	wr(ctrl, IRQRESET | 0x30000U | 5U);
	TEST_CHECK(rd(status) == 0x04483300U && rd(RIO + 12U) == bit);
	wr(pad + SET, 0x40U);
	for (uint32 i = 0U; i < 4U; i++) {
		uint32 overrides = (i << 12) | (i << 14) | (i << 16) | (i << 30);

		wr(ctrl, overrides | 5U | IRQRESET);
		TEST_CHECK(((rd(status) >> 9) & 1U) == from_high[i]);
		TEST_CHECK(((rd(status) >> 13) & 1U) == from_high[i]);
		TEST_CHECK(w.levels[10] == from_high[i]);
		TEST_CHECK(((rd(status) >> 19) & 1U) == (i == 2U ? 0U : 1U));
		TEST_CHECK(((rd(status) >> 29) & 1U) == from_low[i]);
		wr(ctrl, overrides | 31U | IRQRESET);
		TEST_CHECK((rd(status) & 0x1100U) == 0U);
		TEST_CHECK(((rd(status) >> 9) & 1U) == from_low[i]);
		TEST_CHECK(((rd(status) >> 13) & 1U) == from_low[i]);
		TEST_CHECK(w.levels[10] == from_low[i]);
	}
	reset();
}

static void events(void)
{
	const uint32 ctrl = CTRL(9U);
	const uint32 status = STATUS(9U);
	const uint32 pad = PADS + PAD(9U);
	const uint32 bit = 1U << 9;

	wr(pad, 0x44U);
	wr(pad, 0x48U);
	TEST_CHECK(w.levels[9] && rd(status) == 0x0AAE0000U);
	wr(pad, 0x4CU);
	TEST_CHECK(w.levels[9]);
	wr(pad, 0x40U);
	wr(pad, 0x4CU);
	TEST_CHECK(!w.levels[9] && rd(status) == 0x07700000U);
	wr(ctrl + CLEAR, IRQRESET);
	TEST_CHECK((rd(status) & EDGES) == EDGES);
	wr(ctrl + XOR, IRQRESET);
	TEST_CHECK(rd(status) == 0x04400000U && rd(ctrl) == 0x9FU);
	wr(pad, 0x48U);
	wr(pad, 0x44U);
	for (uint32 i = 20U; i <= 27U; i++) {
		wr(ctrl, 1U << i);
		TEST_CHECK((rd(status) >> 28) == (i == 23U || i == 27U ? 0U : 3U));
	}
	wr(ctrl, RISE | FALL);
	wr(0x104U, bit);
	wr(0x114U, 1U);
	TEST_CHECK(rd(INTR) == bit && rd(0x10CU) == bit && rd(0x118U) == 1U && !w.irqs);
	wr(INTE, bit);
	wr(INTF, 1U);
	TEST_CHECK(rd(INTS) == (bit | 1U) && w.irqs == 1U);
	wr(ctrl + SET, IRQRESET);
	TEST_CHECK(rd(INTS) == 1U && w.irqs == 1U);
	wr(INTF, 0U);
	TEST_CHECK(!w.irqs);
	wr(ctrl, 1U << 22);
	TEST_CHECK(w.irqs == 1U);
	wr(ctrl + SET, IRQRESET);
	TEST_CHECK(w.irqs == 1U);
	wr(pad, 0x48U);
	TEST_CHECK(!w.irqs && (rd(status) & 0x0CC00000U) == 0x08800000U);
	wr(ctrl, 0x40000000U | RISE);
	TEST_CHECK(!w.irqs && (rd(status) >> 28) == 1U);
	wr(ctrl, 0x80000000U | RISE);
	TEST_CHECK(!w.irqs && (rd(status) >> 28) == 1U);
	wr(ctrl, 0xC0000000U);
	TEST_CHECK(w.irqs == 1U && (rd(status) >> 28) == 2U);
	reset();
}

static void outside(void)
{
	const uint32 ctrl = BANK(1U) + CTRL(5U);
	const uint32 pad = PADS + BANK(1U) + PAD(5U);

	wr(pad, 0x48U);
	drive(&w, 33U, FALSE);
	TEST_CHECK(!w.levels[33] && (rd(ctrl - 4U) & EDGES) == EDGES);
	wr(ctrl, 0xF000U | IRQRESET);
	TEST_CHECK(w.levels[33]);
	drive(&w, 33U, FALSE);
	TEST_CHECK(w.levels[33]);
	wr(pad + SET, 0x80U);
	TEST_CHECK(!w.levels[33]);
	drive(&w, 33U, TRUE);
	TEST_CHECK(w.levels[33]);
	reset();
	TEST_CHECK(w.levels[33] && rd(ctrl - 4U) == 0x04400000U);
	wr(pad, 0x44U);
	TEST_CHECK(w.levels[33] && rd(RIO + BANK(1U) + 8U) == 32U);
}

static void alternates(void)
{
	static const uint32 pins[] = { 18U, 3U, 18U, 8U, 30U, 0U };
	const uint32 other = BANK(1U);
	const uint32 bit = 1U << 18;

	w = (World){ .alternate = pins, .cells = 6U, .lines = 3U };
	setup(&w);
	wr(PADS + PAD(18U), 0x46U);
	wr(PADS + other + PAD(2U), 0x46U);
	wr(CTRL(18U), 3U | (1U << 21));
	wr(other + CTRL(2U), 0U);
	wr(INTE, bit);
	TEST_CHECK((rd(STATUS(18U)) & 0x3300U) == 0x3000U);
	w.watches[0](w.signals[0], TRUE);
	w.watches[2](w.signals[2], TRUE);
	TEST_CHECK(w.levels[18] && w.levels[30] && w.irqs == 1U);
	TEST_CHECK((rd(STATUS(18U)) & 0x3300U) == 0x3300U);
	wr(CTRL(18U), IRQRESET | 8U);
	TEST_CHECK(!w.levels[18] && !w.irqs);
	w.watches[1](w.signals[1], TRUE);
	TEST_CHECK(w.levels[18]);
	w.watches[0](w.signals[0], FALSE);
	TEST_CHECK(w.levels[18]);
	wr(CTRL(18U), 8U | (1U << 12));
	TEST_CHECK(!w.levels[18] && (rd(STATUS(18U)) & 0x3300U) == 0x3100U);
	wr(CTRL(18U), 8U | (2U << 14));
	TEST_CHECK(!w.levels[18] && (rd(STATUS(18U)) & 0x3300U) == 0x1300U);
	wr(CTRL(18U), 8U);
	wr(PADS + PAD(18U) + SET, 0x80U);
	TEST_CHECK(!w.levels[18]);
	wr(PADS + PAD(18U) + CLEAR, 0x80U);
	TEST_CHECK(w.levels[18]);
	wr(CTRL(18U), 3U);
	TEST_CHECK(!w.levels[18] && (rd(STATUS(18U)) & EDGES) == EDGES);
	reset();
	wr(PADS + PAD(18U), 0x46U);
	wr(CTRL(18U), 8U);
	TEST_CHECK(!w.levels[18]);
	model->destroy(w.gpio);
}

static void bad_alternates(void)
{
	uint32 pins[] = { 18U, 3U, 18U, 3U };

	for (uint32 i = 0U; i < 7U; i++) {
		w = (World){ .alternate = pins, .cells = 2U, .lines = 1U };
		pins[0] = i == 0U ? PINS : 18U;
		pins[1] = i == 1U ? 5U : i == 2U ? 9U : 3U;
		if (i == 3U) {
			w.cells = 1U;
		} else if (i == 4U) {
			w.lines = 0U;
		} else if (i == 5U) {
			w.lines = 2U;
		} else if (i == 6U) {
			w.cells = 4U;
			w.lines = 2U;
		}
		TEST_CHECK(connect_gpio(&w) == -1);
		model->destroy(w.gpio);
	}
}

int main(void)
{
	setup(&w);
	registers();
	aliases();
	banks();
	signals();
	events();
	outside();
	model->destroy(w.gpio);
	alternates();
	bad_alternates();
	printf("test_rp1_gpio: PASS\n");
	return 0;
}
