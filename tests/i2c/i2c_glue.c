/* SPDX-License-Identifier: MIT */
/* What joins a part to the shared C: its addresses and fields, its clock, its line, its request and its chips. */
#include "i2c_world.h"

static void settings_test(I2cWorld *w)
{
	const AthrillI2cLayout *l = ((const AthrillI2cFifo *)w->instance)->layout;
	AthrillI2cLayout whole = {0};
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

static uint32 named(uint32 offset)
{
	for (uint32 i = 0; i < COUNT(registers); i++) {
		if (registers[i].offset == offset) {
			return i;
		}
	}
	return COUNT(registers);
}

static void window(I2cWorld *w)
{
	for (uint32 offset = 0; offset < TEST_WINDOW; offset += 4U) {
		uint32 reg = named(offset);
		std_bool narrow = reg == REG_TDR || reg == REG_RDR || reg == REG_DER;
		for (uint32 size = 0; size <= 8U; size++) {
			std_bool ok = size == 4U || (narrow && (size == 1U || size == 2U));
			uint64 value = 73;
			TEST_CHECK(model->mmio->read(w->instance, regions[0] + offset, size, &value) == (ok ? 0 : -1));
			TEST_CHECK(ok || (value == 73 && model->mmio->write(w->instance, regions[0] + offset, size, 0) == -1));
			for (uint32 lane = 1; lane < 4U; lane++) {
				TEST_CHECK(model->mmio->read(w->instance, regions[0] + offset + lane, size, &value) == -1);
			}
		}
		if (reg == COUNT(registers)) {
			TEST_CHECK(!model->mmio->write(w->instance, regions[0] + offset, 4, UINT32_MAX));
			uint64 value = 73;
			TEST_CHECK(!model->mmio->read(w->instance, regions[0] + offset, 4, &value) && !value);
		}
	}
	uint64 value = 73;
	TEST_CHECK(model->mmio->read(w->instance, regions[0] - 4U, 4, &value) == -1);
	TEST_CHECK(model->mmio->read(w->instance, regions[0] + TEST_WINDOW, 4, &value) == -1);
	TEST_CHECK(model->mmio->read(w->instance, regions[0], 4, NULL) == -1);
}

static void bits(I2cWorld *w, uint32 reg)
{
	const I2cRegister *r = &registers[reg];
	uint32 before = get(w, reg);
	TEST_CHECK((before & ~r->dynamic) == r->reset && before == (reg == REG_SR ? TEST_TDF : reg == REG_RDR ? TEST_RXEMPTY : r->reset));
	for (uint32 b = 0; b < 32U; b++) {
		uint32 bit = 1U << b;
		if (reg == REG_TDR) {
			TEST_CHECK(put(w, reg, bit) == 0 && !get(w, reg));
			continue;
		}
		TEST_CHECK(put(w, reg, bit | (1ULL << 32)) == (r->refuse & bit ? -1 : 0));
		TEST_CHECK(get(w, reg) == (r->refuse & bit || reg == REG_SR || !r->keep ? before : bit & r->keep));
		before = get(w, reg);
	}
	TEST_CHECK(!model->reset(w->instance));
}

static void wiring(I2cWorld *w)
{
	w->calls = w->ticks = 0;
	start_master(w, 0);
	TEST_CHECK(!put(w, REG_DER, TEST_TDDE) && w->dma && !put(w, REG_DER, TEST_RDDE) && !w->dma && !w->ticks);
	TEST_CHECK(!put(w, REG_TDR, START | CHIP << 1) && w->ticks == 1U && tick(w) == 10U * PERIOD && !w->starts);
	TEST_CHECK(!put(w, REG_TDR, 0x5a) && !put(w, REG_TDR, START | CHIP << 1 | 1U) && !put(w, REG_TDR, RECEIVE | 1U));
	w->now = 10U * PERIOD;
	TEST_CHECK(tick(w) == 9U * PERIOD && w->starts == 1U && get(w, REG_SR) == (TEST_MBF | TEST_BBF));
	w->now += 9U * PERIOD;
	TEST_CHECK(get(w, REG_FSR) == field(TEST_TXCOUNT, 1) && w->sent == 1U && w->seen[0] == 0x5aU);
	w->now += 28U * PERIOD;
	TEST_CHECK(get(w, REG_FSR) == field(TEST_RXCOUNT, 2) && w->dma && w->starts == 0x101U && !w->stops);
	TEST_CHECK(get(w, REG_SR) == (TEST_MBF | TEST_BBF | TEST_EPF | TEST_TDF | TEST_RDF) && !put(w, REG_TDR, STOP));
	w->now += PERIOD;
	TEST_CHECK(get(w, REG_SR) == (TEST_EPF | TEST_SDF | TEST_TDF | TEST_RDF) && w->stops == 1U && w->dma);
	TEST_CHECK(get(w, REG_RDR) == 0xa0U && get(w, REG_RDR) == 0xa1U && !w->dma && get(w, REG_RDR) == TEST_RXEMPTY);
	TEST_CHECK(!w->calls && !put(w, REG_IER, TEST_SDF) && w->irq && w->calls == 1U && tick(w) == 1U && w->calls == 2U);
	w->handling = 1;
	TEST_CHECK(tick(w) == 1U && w->calls == 2U && !put(w, REG_SR, TEST_SDF) && !w->irq);
	TEST_CHECK(!put(w, REG_TDR, START | (CHIP + 1U) << 1));
	w->now += 10U * PERIOD;
	TEST_CHECK(get(w, REG_SR) & TEST_NDF && w->starts == 0x101U && !put(w, REG_IER, TEST_NDF) && w->irq);
	TEST_CHECK(!model->reset(w->instance) && !w->irq && !w->dma && tick(w) == ATHRILL_DEVICE_NO_EVENT);
	start_master(w, TEST_AUTOSTOP | TEST_IGNACK);
	TEST_CHECK(!put(w, REG_TDR, 1) && get(w, REG_SR) == (TEST_TDF | TEST_FEF) && !put(w, REG_SR, TEST_FEF));
	TEST_CHECK(!put(w, REG_TDR, START | (CHIP + 1U) << 1) && !put(w, REG_TDR, 1));
	w->now += 20U * PERIOD;
	TEST_CHECK(get(w, REG_SR) == (TEST_TDF | TEST_NDF | TEST_EPF | TEST_SDF) && w->stops == 1U);
	TEST_CHECK(!put(w, REG_CR, 0) && !put(w, REG_TDR, 1) && get(w, REG_FSR) == field(TEST_TXCOUNT, 1));
	TEST_CHECK(!put(w, REG_CR, TEST_RTF) && !get(w, REG_FSR) && !model->reset(w->instance));
	start_master(w, 0);
	TEST_CHECK(!put(w, REG_FCR, field(TEST_TXWATER, 1) | field(TEST_RXWATER, 1)) && !put(w, REG_TDR, START | CHIP << 1 | 1U));
	TEST_CHECK(!put(w, REG_TDR, RECEIVE | 1U) && !put(w, REG_DER, TEST_TDDE) && w->dma && !put(w, REG_DER, TEST_RDDE));
	w->now += 19U * PERIOD;
	TEST_CHECK(get(w, REG_FSR) == field(TEST_RXCOUNT, 1) && !w->dma);
	w->now += 9U * PERIOD;
	TEST_CHECK(get(w, REG_FSR) == field(TEST_RXCOUNT, 2) && w->dma && !put(w, REG_CR, TEST_MEN | TEST_RRF) && !w->dma);
	TEST_CHECK(!put(w, REG_CR, TEST_RST) && get(w, REG_CR) == TEST_RST && w->stops == 2U && !model->reset(w->instance));
}

static void refused(I2cWorld *w)
{
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	void *instance;
	w->size--;
	TEST_CHECK(model->create(&create, &instance) == -1);
	w->size++;
	w->clock = NO_CLOCK;
	TEST_CHECK(model->create(&create, &instance) == -1);
}

int main(void)
{
	I2cWorld w;
	start_world(&w);
	refused(&w);
	settings_test(&w);
	window(&w);
	for (uint32 reg = 0; reg < COUNT(registers); reg++) {
		bits(&w, reg);
	}
	wiring(&w);
	model->destroy(w.instance);
	return 0;
}
