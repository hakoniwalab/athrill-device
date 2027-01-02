/* SPDX-License-Identifier: MIT */
/* What joins a part to the shared C: its addresses and fields, its line, its requests and its chips. */
#include "spi_world.h"

static void settings_test(SpiWorld *w)
{
	const AthrillSpiLayout *l = ((const AthrillSpiFifo *)w->instance)->layout;
	AthrillSpiLayout whole = {0};
	for (uint32 i = 0; i < COUNT(settings); i++) {
		memcpy((uint8 *)&whole + settings[i].offset, &settings[i].value, sizeof(uint32));
	}
	for (uint32 i = 0; i < COUNT(registers); i++) {
		uint32 n = registers[i].offset / 4U;
		whole.reset[n] = registers[i].reset;
		whole.keep[n] = registers[i].keep;
		whole.refuse[n] = registers[i].refuse;
	}
	TEST_CHECK(!memcmp(&whole, l, sizeof(whole)));
}

static std_bool named(uint32 offset)
{
	for (uint32 i = 0; i < COUNT(registers); i++) {
		if (registers[i].offset == offset) {
			return TRUE;
		}
	}
	return FALSE;
}

static void window(SpiWorld *w)
{
	for (uint32 offset = 0; offset < TEST_WINDOW; offset += 4U) {
		uint32 data = registers[REG_TDR].offset == offset || registers[REG_RDR].offset == offset;
		for (uint32 size = 0; size <= 8U; size++) {
			std_bool ok = size == 4U || (data && (size == 1U || size == 2U));
			uint64 value = 73;
			TEST_CHECK(model->mmio->read(w->instance, regions[0] + offset, size, &value) == (ok ? 0 : -1));
			TEST_CHECK(ok || (value == 73 && model->mmio->write(w->instance, regions[0] + offset, size, 0) == -1));
			for (uint32 lane = 1; lane < 4U; lane++) {
				TEST_CHECK(model->mmio->read(w->instance, regions[0] + offset + lane, size, &value) == -1);
			}
		}
		if (!named(offset)) {
			uint64 value = 73;
			TEST_CHECK(!model->mmio->write(w->instance, regions[0] + offset, 4, UINT32_MAX));
			TEST_CHECK(!model->mmio->read(w->instance, regions[0] + offset, 4, &value) && !value);
		}
	}
	uint64 value = 73;
	TEST_CHECK(model->mmio->read(w->instance, regions[0] - 4U, 4, &value) == -1);
	TEST_CHECK(model->mmio->read(w->instance, regions[0] + TEST_WINDOW, 4, &value) == -1);
	TEST_CHECK(model->mmio->read(w->instance, regions[0], 4, NULL) == -1);
}

static void bits(SpiWorld *w, uint32 reg)
{
	const SpiRegister *r = &registers[reg];
	uint32 before = get(w, reg);
	TEST_CHECK((before & ~r->dynamic) == r->reset);
	for (uint32 b = 0; b < 32U; b++) {
		uint32 bit = 1U << b;
		uint32 word = reg == REG_CFGR1 ? bit | TEST_MASTER : bit;
		if (reg == REG_TCR) {
			word = (bit & TEST_FRAMESZ) ? bit : bit | field(TEST_FRAMESZ, 15);
		}
		std_bool frame = reg != REG_TCR || ((word & TEST_FRAMESZ) / field(TEST_FRAMESZ, 1)) % 8U == 7U;
		if ((word & r->refuse) || !frame) {
			TEST_CHECK(put(w, reg, word) == -1 && get(w, reg) == before);
		} else if (reg != REG_SR && reg != REG_TDR) {
			if (reg == REG_CR && word == TEST_MEN) {
				TEST_CHECK(put(w, reg, word) == -1);
				continue;
			}
			TEST_CHECK(!put(w, reg, word | (1ULL << 32)));
			before = r->keep ? word & r->keep : r->reset | (before & r->dynamic);
			TEST_CHECK(get(w, reg) == before);
		}
	}
	TEST_CHECK(!model->reset(w->instance));
}

static void wiring(SpiWorld *w)
{
	w->calls = w->ticks = 0;
	start_master(w);
	TEST_CHECK(!put(w, REG_DER, TEST_TDDE) && w->tx && !w->rx);
	TEST_CHECK(!put(w, REG_DER, TEST_RDDE) && !w->tx && !w->rx);
	select_line(w, 1, FALSE);
	TEST_CHECK(!put(w, REG_TDR, 0xa5) && w->rx);
	TEST_CHECK(!w->chips[0].bytes && w->chips[1].bytes == 1U && w->chips[1].seen[0] == 0xa5U);
	TEST_CHECK(get(w, REG_RDR) == 0x5aU && !w->rx);
	select_line(w, 1, TRUE);
	select_line(w, 0, FALSE);
	TEST_CHECK(!put(w, REG_TDR, 1) && w->chips[0].bytes == 1U && get(w, REG_RDR) == 0xfeU);
	select_line(w, 0, TRUE);
	TEST_CHECK(!put(w, REG_TDR, 1) && w->chips[0].bytes == 1U && get(w, REG_RDR) == 0xffU);
	TEST_CHECK(!w->calls && !put(w, REG_IER, TEST_TDF) && w->irq && w->calls == 1U && w->ticks == 1U);
	TEST_CHECK(tick(w) == 1U && w->calls == 2U);
	TEST_CHECK(!model->reset(w->instance) && !w->irq && !w->tx && !w->rx);
	TEST_CHECK(tick(w) == ATHRILL_DEVICE_NO_EVENT);
}

int main(void)
{
	SpiWorld w;
	start_world(&w);
	settings_test(&w);
	window(&w);
	for (uint32 reg = 0; reg < COUNT(registers); reg++) {
		bits(&w, reg);
	}
	wiring(&w);
	model->destroy(w.instance);
	return 0;
}
