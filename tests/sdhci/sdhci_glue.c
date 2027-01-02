/* SPDX-License-Identifier: MIT */
/* What joins a part to the shared C: its addresses and fields, its line, its card. And each line of the behaviour. */
#include "sdhci_world.h"

static void settings_test(SdhciWorld *w)
{
	const AthrillSdhciLayout *l = ((const AthrillSdhci *)w->instance)->layout;
	AthrillSdhciLayout whole = {0};
	for (uint32 i = 0; i < COUNT(settings); i++) {
		memcpy((uint8 *)&whole + settings[i].offset, &settings[i].value, sizeof(uint32));
	}
	for (uint32 i = 0; i < COUNT(registers); i++) {
		uint32 n = registers[i].offset / 4U;
		whole.reset[n] = registers[i].reset;
		whole.keep[n] = registers[i].keep;
		whole.refuse[n] = registers[i].refuse;
	}
	const uint32 *a = (const uint32 *)&whole, *b = (const uint32 *)l;	/* uint32 only, no gaps */
	for (size_t i = 0; i < sizeof(whole) / sizeof(uint32); i++) {
		TEST_CHECK(a[i] == b[i]);
	}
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

static void window(SdhciWorld *w)
{
	for (uint32 offset = 0; offset < TEST_WINDOW; offset += 4U) {
		for (uint32 size = 0; size <= 8U; size++) {
			std_bool ok = size == 4U || (size >= TEST_LEAST && size < 4U && size != 3U);
			uint64 value = 73;
			TEST_CHECK(model->mmio->read(w->instance, regions[0] + offset, size, &value) == (ok ? 0 : -1));
			TEST_CHECK(ok || (value == 73 && model->mmio->write(w->instance, regions[0] + offset, size, 0) == -1));
			TEST_CHECK(model->mmio->read(w->instance, regions[0] + offset + 1U, 4, &value) == -1);
			TEST_CHECK(model->mmio->read(w->instance, regions[0] + offset + 2U, 4, &value) == -1);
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

static std_bool read_only(uint32 reg)
{
	return (reg >= REG_RESPONSE && reg <= REG_RESPONSE3) || reg == REG_AUTO_ERROR || reg == REG_ADMA_ERROR || reg == REG_STATUS;
}

/* Each bit alone: kept, ignored or refused. The commands find no card. */
static void bits(SdhciWorld *w, uint32 reg)
{
	const SdhciRegister *r = &registers[reg];
	TEST_CHECK((get(w, reg) & ~r->dynamic) == r->reset);
	for (uint32 b = 0; b < 32U; b++) {
		uint32 bit = 1U << b;
		uint32 word = reg == REG_CONTROL ? bit | TEST_LITTLE_ENDIAN : bit;
		uint32 before = get(w, reg);
		if (reg == REG_DATA) {
			continue;
		}
		if (word & r->refuse) {
			TEST_CHECK(put(w, reg, word) == -1 && get(w, reg) == before);
			continue;
		}
		TEST_CHECK(!put(w, reg, word | (1ULL << 32)));
		uint32 after = !r->keep || read_only(reg) ? before : word & r->keep;
		if (reg == REG_CLOCK && (bit & TEST_RESET_ALL)) {
			after = r->reset;
		}
		TEST_CHECK(get(w, reg) == after);
	}
	if (reg == REG_CONTROL) {
		TEST_CHECK(put(w, reg, 0) == -1);
	}
	TEST_CHECK(!model->reset(w->instance) && (get(w, reg) & ~r->dynamic) == r->reset);
}

static void commands(SdhciWorld *w)
{
	listen(w);
	TEST_CHECK(!send(w, 0, 5, 0) && taken(w) == TEST_COMPLETE);
	TEST_CHECK(!send(w, 8, 0x1aa, answered(SHORT) | TEST_INDEX_CHECK | TEST_CRC_CHECK) && taken(w) == TEST_COMPLETE);
	TEST_CHECK(get(w, REG_RESPONSE) == 0x108U && w->card.indexes[1] == 8U && w->card.arguments[1] == 0x1aaU);
	TEST_CHECK(!send(w, 7, 0, answered(BUSY)) && taken(w) == (TEST_COMPLETE | TEST_ENDED));
	TEST_CHECK(!send(w, 2, 0, answered(LONG)) && taken(w) == TEST_COMPLETE);
	TEST_CHECK(get(w, REG_RESPONSE) == 0xccddeeffU && get(w, REG_RESPONSE1) == 0x8899aabbU);
	TEST_CHECK(get(w, REG_RESPONSE2) == 0x44556677U && get(w, REG_RESPONSE3) == 0x00112233U);
	TEST_CHECK(!send(w, 2, 0, answered(SHORT)) && taken(w) == TEST_WRONG_INDEX);
	TEST_CHECK(!send(w, 8, 0, answered(LONG)) && taken(w) == TEST_WRONG_INDEX && get(w, REG_RESPONSE) == 0xccddeeffU);
	TEST_CHECK(!send(w, 41, 0, answered(SHORT) | TEST_INDEX_CHECK) && taken(w) == TEST_WRONG_INDEX);
	TEST_CHECK(!send(w, 41, 0, answered(SHORT)) && taken(w) == TEST_COMPLETE);
	TEST_CHECK(!send(w, 0, 0, answered(SHORT)) && get(w, REG_STATUS) == (TEST_NO_ANSWER | TEST_SUMMARY));
	TEST_CHECK(taken(w) == TEST_NO_ANSWER);
	/* An event that is not enabled does not come later. */
	TEST_CHECK(!put(w, REG_ENABLE, 0) && !send(w, 8, 0, answered(SHORT)) && !get(w, REG_STATUS));
	listen(w);
	TEST_CHECK(!get(w, REG_STATUS));
}

static void interrupts(SdhciWorld *w)
{
	w->calls = w->ticks = 0;
	TEST_CHECK(!put(w, REG_SIGNAL, TEST_COMPLETE) && !w->calls);
	TEST_CHECK(!send(w, 0, 0, 0) && w->irq && w->calls == 1U && w->ticks == 1U);
	w->irq = FALSE;
	TEST_CHECK(tick(w) == 1U && w->calls == 2U && w->irq);
	w->handling = 1;
	TEST_CHECK(tick(w) == 1U && w->calls == 2U);
	w->handling = 0;
	TEST_CHECK(!put(w, REG_STATUS, TEST_COMPLETE) && !w->irq && w->calls == 3U);
	TEST_CHECK(tick(w) == ATHRILL_DEVICE_NO_EVENT && w->calls == 3U);
	TEST_CHECK(!send(w, 0, 0, 0) && w->irq && !put(w, REG_CLOCK, TEST_RESET_ALL) && !w->irq);
	listen(w);
	TEST_CHECK(!put(w, REG_SIGNAL, TEST_COMPLETE) && !send(w, 0, 0, 0) && w->irq && !model->reset(w->instance) && !w->irq);
	/* A read of the port can raise it too. */
	listen(w);
	TEST_CHECK(!put(w, REG_SIGNAL, TEST_ENDED) && !transfer(w, 17, 1, 4, 1, TEST_READS) && !w->irq);
	TEST_CHECK(get(w, REG_DATA) == pattern_word(1, 0) && w->irq && !put(w, REG_CLOCK, TEST_RESET_ALL));
	listen(w);
}

static void port_read(SdhciWorld *w)
{
	TEST_CHECK(!get(w, REG_DATA));
	TEST_CHECK(!transfer(w, 18, 3, BLOCK, 2, TEST_READS | TEST_MULTI | TEST_COUNT | TEST_AUTO12));
	TEST_CHECK(taken(w) == (TEST_COMPLETE | TEST_READ_READY));
	TEST_CHECK(get(w, REG_PRESENT) == (TEST_IDLE | TEST_BUSY | TEST_READING | TEST_CAN_READ));
	TEST_CHECK(!put(w, REG_DATA, 1) && !taken(w));
	for (uint32 block = 3; block < 5U; block++) {
		for (uint32 at = 0; at < BLOCK; at += 4U) {
			TEST_CHECK(get(w, REG_BLOCK) == (BLOCK | field(TEST_BLOCKS, 5U - block)));
			TEST_CHECK(get(w, REG_DATA) == pattern_word(block, at));
			std_bool last = block == 4U && at == BLOCK - 4U;
			TEST_CHECK(taken(w) == (last ? TEST_ENDED : TEST_READ_READY));
		}
	}
	TEST_CHECK(w->card.indexes[w->card.count - 1U] == 12U && get(w, REG_RESPONSE3) == 0x10cU && get(w, REG_RESPONSE) == 0x112U);
	TEST_CHECK(get(w, REG_PRESENT) == TEST_IDLE && !get(w, REG_DATA));
	/* A block that is no whole number of words. */
	TEST_CHECK(!transfer(w, 17, 1, 6, 1, TEST_READS) && get(w, REG_DATA) == pattern_word(1, 0));
	TEST_CHECK(get(w, REG_DATA) == (pattern_word(1, 4) & 0xffffU) && taken(w) == (TEST_COMPLETE | TEST_READ_READY | TEST_ENDED));
}

static void port_write(SdhciWorld *w)
{
	TEST_CHECK(!transfer(w, 24, 7, BLOCK, 1, 0) && taken(w) == (TEST_COMPLETE | TEST_WRITE_READY));
	TEST_CHECK(get(w, REG_PRESENT) == (TEST_IDLE | TEST_BUSY | TEST_WRITING | TEST_CAN_WRITE) && !get(w, REG_DATA));
	for (uint32 at = 0; at < BLOCK; at += 4U) {
		TEST_CHECK(!put(w, REG_DATA, pattern_word(9, at)));
	}
	TEST_CHECK(taken(w) == (TEST_WRITE_READY | TEST_ENDED) && !memcmp(w->card.data[7], w->card.data[9], BLOCK));
	TEST_CHECK(w->card.indexes[w->card.count - 1U] == 24U);		/* no CMD12 that was not asked for */
	/* A command while the port waits, and the ways to end it. */
	TEST_CHECK(!transfer(w, 24, 7, BLOCK, 1, 0) && taken(w));
	uint32 count = w->card.count;
	TEST_CHECK(!send(w, 8, 0, answered(SHORT)) && taken(w) == TEST_WRONG_INDEX && w->card.count == count);
	TEST_CHECK(!send(w, 12, 0, answered(SHORT)) && taken(w) == TEST_WRONG_INDEX && w->card.count == count);
	stop(w);
	TEST_CHECK(taken(w) == (TEST_COMPLETE | TEST_ENDED) && get(w, REG_PRESENT) == TEST_IDLE && w->card.count == count + 1U);
	TEST_CHECK(!transfer(w, 24, 7, BLOCK, 1, 0) && !put(w, REG_CLOCK, 0));
	TEST_CHECK(get(w, REG_STATUS) == (TEST_COMPLETE | TEST_WRITE_READY));
	TEST_CHECK(!put(w, REG_CLOCK, TEST_RESET_COMMAND) && taken(w) == TEST_WRITE_READY);
	TEST_CHECK(get(w, REG_PRESENT) != TEST_IDLE && !put(w, REG_DATA, 0) && !put(w, REG_CLOCK, TEST_RESET_DATA));
	TEST_CHECK(get(w, REG_PRESENT) == TEST_IDLE && !taken(w) && !get(w, REG_CLOCK));
}

static void simple_dma(SdhciWorld *w)
{
	uint32 mode = TEST_BY_DMA | TEST_READS;
	TEST_CHECK(!put(w, REG_SDMA, MEMORY + 64U) && !transfer(w, 18, 2, BLOCK, 3, mode | TEST_MULTI | TEST_COUNT));
	TEST_CHECK(taken(w) == (TEST_COMPLETE | TEST_ENDED) && !memcmp(&w->memory[64], w->card.data[2], 3U * BLOCK));
	TEST_CHECK(get(w, REG_SDMA) == MEMORY + 64U + 3U * BLOCK && get(w, REG_BLOCK) == BLOCK);
	TEST_CHECK(!put(w, REG_SDMA, MEMORY + 64U) && !transfer(w, 25, 10, BLOCK, 2, TEST_BY_DMA | TEST_MULTI | TEST_COUNT));
	TEST_CHECK(taken(w) == (TEST_COMPLETE | TEST_ENDED) && !memcmp(w->card.data[10], w->card.data[2], 2U * BLOCK));
	/* One block although BLKCNT says more: BCEN is 0. */
	w->memory[BLOCK] = 99;
	TEST_CHECK(!put(w, REG_SDMA, MEMORY) && !transfer(w, 17, 1, BLOCK, 5, mode) && taken(w) == (TEST_COMPLETE | TEST_ENDED));
	TEST_CHECK(!memcmp(w->memory, w->card.data[1], BLOCK) && w->memory[BLOCK] == 99U);
	TEST_CHECK(get(w, REG_BLOCK) == (BLOCK | field(TEST_BLOCKS, 5)));
	TEST_CHECK(!transfer(w, 18, 1, BLOCK, 0, mode | TEST_MULTI | TEST_COUNT) && taken(w) == (TEST_COMPLETE | TEST_ENDED));
	TEST_CHECK(get(w, REG_PRESENT) == TEST_IDLE);
	uint32 count = w->card.count;
	TEST_CHECK(transfer(w, 18, 1, BLOCK, 1, mode | TEST_MULTI) == -1 && w->card.count == count);
	TEST_CHECK(!send(w, 8, 0, answered(SHORT)) && taken(w) == TEST_COMPLETE);	/* without data the mode does not matter */
}

static void refused_data(SdhciWorld *w)
{
	uint32 mode = TEST_BY_DMA | TEST_READS;
	TEST_CHECK(!put(w, REG_SDMA, MEMORY));
	TEST_CHECK(!transfer(w, 17, 1, 0, 1, mode) && taken(w) == (TEST_COMPLETE | TEST_NO_DATA));
	TEST_CHECK(!transfer(w, 17, 1, TEST_MOST + 1U, 1, mode) && taken(w) == (TEST_COMPLETE | TEST_NO_DATA));
	TEST_CHECK(!transfer(w, 17, 1, BLOCK, 1, TEST_BY_DMA) && taken(w) == (TEST_COMPLETE | TEST_NO_DATA));
	TEST_CHECK(!transfer(w, 8, 1, BLOCK, 1, mode) && taken(w) == (TEST_COMPLETE | TEST_NO_DATA));
	TEST_CHECK(!transfer(w, 24, 1, BLOCK, 1, mode) && taken(w) == (TEST_COMPLETE | TEST_NO_DATA));
	w->card.broken = 3;
	TEST_CHECK(!transfer(w, 18, 1, BLOCK, 3, mode | TEST_MULTI | TEST_COUNT) && taken(w) == (TEST_COMPLETE | TEST_NO_DATA));
	TEST_CHECK(get(w, REG_BLOCK) == (BLOCK | field(TEST_BLOCKS, 2)) && get(w, REG_PRESENT) == TEST_IDLE);
	TEST_CHECK(!put(w, REG_SDMA, MEMORY) && !transfer(w, 24, 2, BLOCK, 1, TEST_BY_DMA) && taken(w) == (TEST_COMPLETE | TEST_NO_DATA));
	w->card.broken = 0;
	TEST_CHECK(!put(w, REG_SDMA, MEMORY + MEMORY_SIZE - 256U) && !transfer(w, 17, 1, BLOCK, 1, mode));
	TEST_CHECK(taken(w) == (TEST_COMPLETE | TEST_DMA_FAIL) && get(w, REG_ADMA_ERROR) == TEST_BAD_MOVE);
	TEST_CHECK(!put(w, REG_SDMA, UINT32_MAX - 3U) && !transfer(w, 24, 1, BLOCK, 1, TEST_BY_DMA) && taken(w) == (TEST_COMPLETE | TEST_DMA_FAIL));
	TEST_CHECK(!put(w, REG_SDMA, MEMORY) && !transfer(w, 17, 1, BLOCK, 1, mode) && taken(w) && !get(w, REG_ADMA_ERROR));
	w->card.mute = 13;
	TEST_CHECK(!transfer(w, 17, 1, BLOCK, 1, mode | TEST_AUTO12) && taken(w) == (TEST_COMPLETE | TEST_AUTO_FAIL));
	TEST_CHECK(get(w, REG_AUTO_ERROR) == TEST_AUTO_TIMEOUT && !put(w, REG_CLOCK, TEST_RESET_ALL) && !get(w, REG_AUTO_ERROR));
	w->card.mute = 0;
	listen(w);
}

static void table(SdhciWorld *w)
{
	uint32 moves = TEST_VALID | TEST_MOVES, mode = TEST_BY_DMA | TEST_READS | TEST_MULTI;
	TEST_CHECK(!put(w, REG_CONTROL, registers[REG_CONTROL].reset | TEST_ADMA2));
	memset(w->memory, 0, sizeof(w->memory));
	descriptor(w, 0, moves | TEST_TELLS, 100, MEMORY + 1024U);
	descriptor(w, 8, TEST_VALID | TEST_LINKS, 9, MEMORY + 32U + (~registers[REG_ADMA].keep & 3U));
	descriptor(w, 32, TEST_VALID, 9, 0);
	descriptor(w, 40, moves | TEST_LAST, 2U * BLOCK - 100U, MEMORY + 1124U);
	TEST_CHECK(!put(w, REG_ADMA, MEMORY) && !transfer(w, 18, 4, BLOCK, 2, mode | TEST_COUNT));
	TEST_CHECK(taken(w) == (TEST_COMPLETE | TEST_ENDED | TEST_DMA_IRQ) && !memcmp(&w->memory[1024], w->card.data[4], 2U * BLOCK));
	TEST_CHECK(get(w, REG_ADMA) == MEMORY + 48U);
	TEST_CHECK(!put(w, REG_ADMA, MEMORY) && !transfer(w, 25, 12, BLOCK, 2, TEST_BY_DMA | TEST_MULTI | TEST_COUNT));
	TEST_CHECK(taken(w) == (TEST_COMPLETE | TEST_ENDED | TEST_DMA_IRQ) && !memcmp(w->card.data[12], w->card.data[4], 2U * BLOCK));
	/* Without an end: it waits for CMD12. */
	TEST_CHECK(!put(w, REG_ADMA, MEMORY) && !transfer(w, 18, 4, BLOCK, 1, mode) && taken(w) == (TEST_COMPLETE | TEST_DMA_IRQ));
	TEST_CHECK(get(w, REG_PRESENT) == (TEST_IDLE | TEST_BUSY | TEST_READING));
	stop(w);
	TEST_CHECK(taken(w) == (TEST_COMPLETE | TEST_ENDED) && get(w, REG_PRESENT) == TEST_IDLE);
	/* The end comes too early, too late, or never. */
	TEST_CHECK(!put(w, REG_ADMA, MEMORY) && !transfer(w, 18, 4, BLOCK, 3, mode | TEST_COUNT));
	TEST_CHECK(taken(w) == (TEST_COMPLETE | TEST_DMA_IRQ | TEST_DMA_FAIL) && get(w, REG_ADMA_ERROR) == TEST_BAD_LENGTH);
	TEST_CHECK(!put(w, REG_ADMA, MEMORY) && !transfer(w, 18, 4, BLOCK, 1, mode | TEST_COUNT));
	TEST_CHECK(taken(w) == (TEST_COMPLETE | TEST_DMA_IRQ | TEST_DMA_FAIL) && get(w, REG_ADMA_ERROR) == (TEST_BAD_MOVE | TEST_BAD_LENGTH));
	descriptor(w, 0, TEST_VALID | TEST_LINKS, 0, MEMORY);
	TEST_CHECK(!put(w, REG_ADMA, MEMORY) && !transfer(w, 18, 4, BLOCK, 1, mode) && taken(w) == (TEST_COMPLETE | TEST_DMA_FAIL));
	TEST_CHECK(get(w, REG_ADMA_ERROR) == TEST_BAD_FETCH);
	descriptor(w, 0, TEST_MOVES, 512, MEMORY + 1024U);
	TEST_CHECK(!put(w, REG_ADMA, MEMORY) && !transfer(w, 18, 4, BLOCK, 1, mode) && taken(w) == (TEST_COMPLETE | TEST_DMA_FAIL));
	TEST_CHECK(!put(w, REG_ADMA, MEMORY - 8U) && !transfer(w, 18, 4, BLOCK, 1, mode) && taken(w) == (TEST_COMPLETE | TEST_DMA_FAIL));
	/* A length of 0 is 65536. */
	descriptor(w, 0, moves | TEST_LAST, 0, MEMORY);
	TEST_CHECK(!put(w, REG_ADMA, MEMORY) && !transfer(w, 18, 4, BLOCK, 1, mode | TEST_COUNT));
	TEST_CHECK(taken(w) == (TEST_COMPLETE | TEST_DMA_FAIL) && get(w, REG_ADMA_ERROR) == (TEST_BAD_MOVE | TEST_BAD_LENGTH));
}

static void slots(void)
{
	static SdhciWorld w;
	start_world(&w, TRUE, FALSE);
	TEST_CHECK(get(&w, REG_PRESENT) == (TEST_IDLE | TEST_CARD_IN));
	model->destroy(w.instance);
	start_world(&w, TRUE, TRUE);
	listen(&w);
	TEST_CHECK(get(&w, REG_PRESENT) == TEST_IDLE && !send(&w, 0, 0, 0) && taken(&w) == TEST_NO_ANSWER);
	model->destroy(w.instance);
}

int main(void)
{
	static SdhciWorld w;
	start_world(&w, FALSE, TRUE);
	settings_test(&w);
	window(&w);
	for (uint32 reg = 0; reg < COUNT(registers); reg++) {
		bits(&w, reg);
	}
	model->destroy(w.instance);
	start_world(&w, FALSE, FALSE);
	TEST_CHECK(get(&w, REG_PRESENT) == TEST_IDLE);
	commands(&w);
	interrupts(&w);
	port_read(&w);
	port_write(&w);
	simple_dma(&w);
	refused_data(&w);
	table(&w);
	model->destroy(w.instance);
	slots();
	return 0;
}
