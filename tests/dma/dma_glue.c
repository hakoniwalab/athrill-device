/* SPDX-License-Identifier: MIT */
#include "dma_registers.h"

static void refused(DmaWorld *w, uint64 address, uint32 size, uint32 value)
{
	uint32 before = w->wakes;
	TEST_CHECK(model->mmio->write(w->instance, address, size, value) == -1);
	TEST_CHECK(w->wakes == before && w->batches == before);
}

static void invalid(DmaWorld *w, uint64 address, uint32 size)
{
	uint64 value = 73;
	TEST_CHECK(model->mmio->read(w->instance, address, size, &value) == -1 && value == 73);
	refused(w, address, size, 0);
}

static void settings_test(DmaWorld *w)
{
	const AthrillDmaDescriptor *d = w->instance;
	const uint8 *bytes = (const uint8 *)d->layout;
	for (uint32 i = 0; i < COUNT(settings); i++) {
		uint32 value;
		memcpy(&value, bytes + settings[i].offset, sizeof(value));
		TEST_CHECK(value == settings[i].value);
	}
}

static void windows(DmaWorld *w)
{
	for (uint32 i = 0; i < 2; i++) {
		uint64 base = regions[i];
		if (i == 0) {
			invalid(w, base - 4U, 4);
		} else {
			invalid(w, base + TEST_WINDOW, 4);
		}
		invalid(w, base, 0);
		invalid(w, base, 3);
		invalid(w, base, 8);
		invalid(w, base, UINT32_MAX);
		for (uint32 lane = 0; lane < 4; lane++) {
			for (uint32 size = 1; size <= 4; size *= 2U) {
				if (lane % size || (i && size != 4)) {
					invalid(w, base + lane, size);
				}
			}
		}
		for (uint32 offset = 0; offset < TEST_WINDOW; offset += 4U) {
			uint32 value = get_word(w, base + offset, 4);
			if (i || (offset >= TEST_MINIMUM_REGION) ||
			    (offset >= registers[REG_EARS].offset + 4 && offset < registers[REG_DCHPRI].offset)) {
				TEST_CHECK(!value);
			}
		}
		put_word(w, base + TEST_WINDOW - 4U, 4, UINT32_MAX);
		TEST_CHECK(!get_word(w, base + TEST_WINDOW - 4U, 4));
	}
	TEST_CHECK(model->mmio->read(w->instance, regions[0], 4, NULL) == -1);
	put_word(w, regions[0] + TEST_MINIMUM_REGION, 4, UINT32_MAX);
	TEST_CHECK(!get_word(w, regions[0] + TEST_MINIMUM_REGION, 4));
	TEST_CHECK(!get_reg(w, REG_CHCFG, 0));
	put_word(w, regions[1] + TEST_MINIMUM_MUX, 4, UINT32_MAX);
	TEST_CHECK(!get_word(w, regions[1] + TEST_MINIMUM_MUX, 4));
}

static uint32 priority(uint32 n)
{
	uint32 half = TEST_CHANNELS / TEST_GROUPS;
	return (n % half) | (n >= half ? TEST_GRPPRI & (0U - TEST_GRPPRI) : 0U);
}

static void lanes(DmaWorld *w, uint32 reg, uint32 n)
{
	DmaRegister r = registers[reg];
	uint64 address = address_of(reg, n);
	uint32 width = reg == REG_DCHPRI || (reg >= REG_CEEI && reg <= REG_CINT) ? 1 : 4;
	uint32 initial = reg == REG_DCHPRI ? priority(n) : r.reset;
	TEST_CHECK(get_reg(w, reg, n) == initial);
	if (reg == REG_IRQ_BITS || reg == REG_ERR || reg == REG_ES) {
		r.keep = 0;
	}
	if (reg == REG_CSR) {
		r.keep &= ~(TEST_BUSY | TEST_DONE);
	}
	uint32 fixed = initial & r.dynamic;
	uint32 expected = initial;
	for (uint32 size = 1; size <= width; size *= 2U) {
		for (uint32 lane = 0; lane < width; lane += size) {
			if (reg == REG_CHCFG && size != 4U) {
				invalid(w, address + lane, size);
				continue;
			}
			uint32 mask = (uint32)((1ULL << (size * 8U)) - 1U);
			uint32 shift = 8U * lane;
			uint32 bits = mask << shift;
			uint32 data = (0xa5c3f18eU ^ (n * 0x01010101U)) & ~r.refuse;
			if (reg == REG_ATTR) {
				data &= ~(TEST_DSIZE | TEST_SSIZE);
			}
			if (reg >= REG_CEEI && reg <= REG_CINT) {
				data = TEST_NOP;
			}
			put_word(w, address + lane, size, (data >> shift) | ((uint64)UINT32_MAX << (size * 8U)));
			expected = (expected & ~bits) | (data & bits & r.keep) | fixed;
			if (get_reg(w, reg, n) != expected) {
				fprintf(stderr, "reg %u channel %u size %u lane %u got %x expected %x\n",
					reg, n, size, lane, get_reg(w, reg, n), expected);
				TEST_CHECK(FALSE);
			}
			TEST_CHECK(get_word(w, address + lane, size) == ((expected >> shift) & mask));
		}
	}
	for (uint32 b = 0; b < width * 8U; b++) {
		uint32 bit = 1U << b;
		if (bit & r.refuse) {
			refused(w, address, width, bit);
			TEST_CHECK(get_reg(w, reg, n) == expected);
		} else if (r.keep && !(reg == REG_ATTR && (bit & (TEST_SSIZE | TEST_DSIZE)))) {
			set_reg(w, reg, n, bit);
			expected = (bit & r.keep) | fixed;
			TEST_CHECK(get_reg(w, reg, n) == expected);
		}
	}
	if (reg == REG_ATTR) {
		for (uint32 code = 0; code < 8U; code++) {
			uint32 value = code * (TEST_SSIZE & (0U - TEST_SSIZE));
			if (code > TEST_MAX_SIZE_CODE) {
				refused(w, address + 2, 2, value >> 16);
				refused(w, address, 4, value >> 8);
				TEST_CHECK(get_reg(w, reg, n) == expected);
			} else {
				set_reg(w, reg, n, value | (value >> 8));
				expected = value | (value >> 8);
				TEST_CHECK(get_reg(w, reg, n) == expected);
			}
		}
	}
}

static void registers_test(DmaWorld *w)
{
	windows(w);
	for (uint32 reg = REG_CR; reg <= REG_CSR; reg++) {
		if (reg == REG_TCD) {
			continue;
		}
		TEST_CHECK(!model->reset(w->instance));
		uint32 count = reg >= REG_DCHPRI ? TEST_CHANNELS : 1U;
		for (uint32 n = 0; n < count; n++) {
			lanes(w, reg, n);
		}
	}
	TEST_CHECK(!w->reads && !w->writes);
	TEST_CHECK(!model->reset(w->instance));
	for (uint32 n = 0; n < TEST_CHANNELS; n++) {
		TEST_CHECK(get_reg(w, REG_DCHPRI, n) == priority(n));
		TEST_CHECK(!get_reg(w, REG_CHCFG, n));
		for (uint32 reg = REG_SADDR; reg <= REG_CSR; reg++) {
			TEST_CHECK(!get_reg(w, reg, n));
		}
	}
}

static void commands(DmaWorld *w)
{
	uint32 all = TEST_COMMAND_ALL;
	uint32 nop = TEST_NOP;
	put_word(w, address_of(REG_CEEI, 0), 4, all | 5U << 8 | all << 16 | 31U << 24);
	TEST_CHECK(get_reg(w, REG_EEI, 0) == (1U << 5));
	TEST_CHECK(get_reg(w, REG_ERQ, 0) == (1U << 31));
	put_word(w, address_of(REG_CEEI, 0), 4, nop | all << 8 | nop << 16 | all << 24);
	TEST_CHECK(get_reg(w, REG_EEI, 0) == UINT32_MAX && get_reg(w, REG_ERQ, 0) == UINT32_MAX);
	put_word(w, address_of(REG_CEEI, 0), 2, 3U | nop << 8);
	put_word(w, address_of(REG_CERQ, 0), 2, 15U | nop << 8);
	TEST_CHECK(get_reg(w, REG_EEI, 0) == ~(1U << 3));
	TEST_CHECK(get_reg(w, REG_ERQ, 0) == ~(1U << 15));
	set_reg(w, REG_SSRT, 0, all | nop);
	TEST_CHECK(tick(w) == ATHRILL_DEVICE_NO_EVENT);
	set_reg(w, REG_SSRT, 0, all);
	for (uint32 n = 0; n < TEST_CHANNELS; n++) {
		TEST_CHECK(get_reg(w, REG_CSR, n) == TEST_START);
	}
	TEST_CHECK(tick(w) == 1 && get_reg(w, REG_ERR, 0) == UINT32_MAX);
	TEST_CHECK(w->high == (1U << (TEST_INTERRUPTS - 1)));
	set_reg(w, REG_CERR, 0, all);
	TEST_CHECK(!w->high && !get_reg(w, REG_ERR, 0));
	TEST_CHECK(!get_reg(w, REG_HRS, 0));
	TEST_CHECK(!model->reset(w->instance));
}

static void clear_flags(DmaWorld *w)
{
	/* W02, W03, W04 and C01 */
	uint32 line = 1U << 3;
	uint32 pair = line | (line << (TEST_INTERRUPTS - 1U));
	configure(w, 3, 1, TEST_START | TEST_INTMAJOR);
	configure(w, 19, 1, TEST_START | TEST_INTMAJOR);
	TEST_CHECK(tick(w) == 1 && w->high == line);
	TEST_CHECK(get_reg(w, REG_IRQ_BITS, 0) == pair);
	put_word(w, address_of(REG_IRQ_BITS, 0) + 2, 1, line);
	TEST_CHECK(get_reg(w, REG_IRQ_BITS, 0) == line && w->high == line);
	put_word(w, address_of(REG_IRQ_BITS, 0), 2, line);
	TEST_CHECK(!w->high && !get_reg(w, REG_IRQ_BITS, 0));
	set_reg(w, REG_CDNE, 0, 3);
	TEST_CHECK(!(get_reg(w, REG_CSR, 3) & TEST_DONE) && (get_reg(w, REG_CSR, 19) & TEST_DONE));
	set_reg(w, REG_CDNE, 0, TEST_COMMAND_ALL);
	TEST_CHECK(!(get_reg(w, REG_CSR, 19) & TEST_DONE));
	set_reg(w, REG_EEI, 0, pair);
	set_reg(w, REG_NBYTES, 3, 0);
	set_reg(w, REG_NBYTES, 19, 0);
	set_reg(w, REG_SSRT, 0, 3);
	set_reg(w, REG_SSRT, 0, 19);
	TEST_CHECK(tick(w) == 1 && get_reg(w, REG_ERR, 0) == pair);
	put_word(w, address_of(REG_ERR, 0), 1, line);
	TEST_CHECK(get_reg(w, REG_ERR, 0) == (pair ^ line) && w->high);
	put_word(w, address_of(REG_ERR, 0) + 2, 2, line);
	TEST_CHECK(!get_reg(w, REG_ERR, 0) && !w->high);
	TEST_CHECK(!model->reset(w->instance));
	set_reg(w, REG_CR, 0, TEST_GRP0PRI);
	uint64 address = regions[0] + registers[REG_DCHPRI].offset;
	put_word(w, address, 4, 0x83424180U);
	TEST_CHECK(get_word(w, address, 4) == 0x93525190U);
	put_word(w, address + 2, 2, 0x0102);
	TEST_CHECK(get_word(w, address, 4) == 0x11125190U);
	TEST_CHECK(get_reg(w, REG_DCHPRI, 0) == 0x11 && get_reg(w, REG_DCHPRI, 3) == 0x90);
	TEST_CHECK(!model->reset(w->instance));
}

static void lines_test(DmaWorld *w)
{
	uint32 error = 1U << (TEST_INTERRUPTS - 1U);
	for (uint32 n = 0; n < TEST_CHANNELS; n++) {
		uint32 bit = 1U << n;
		uint32 line = 1U << (n % (TEST_INTERRUPTS - 1U));
		configure(w, n, 1, TEST_INTMAJOR | TEST_START);
		TEST_CHECK(!w->high && tick(w) == 1 && w->high == line);
		TEST_CHECK(get_reg(w, REG_IRQ_BITS, 0) == bit);
		w->handling = line;
		uint32 calls = w->calls;
		TEST_CHECK(tick(w) == 1 && w->calls == calls);
		w->handling = 0;
		TEST_CHECK(tick(w) == 1 && w->calls == calls + 1);
		set_reg(w, REG_CINT, 0, n | TEST_NOP);
		TEST_CHECK(w->high == line);
		set_reg(w, REG_CINT, 0, n);
		TEST_CHECK(!w->high);
		set_reg(w, REG_NBYTES, n, 0);
		set_reg(w, REG_SSRT, 0, n);
		TEST_CHECK(tick(w) == 1 && !w->high);
		TEST_CHECK(get_reg(w, REG_ERR, 0) == bit);
		TEST_CHECK(get_reg(w, REG_ES, 0) == (TEST_VLD | TEST_NCE | n * (TEST_ERRCHN & (0U - TEST_ERRCHN))));
		set_reg(w, REG_SEEI, 0, n);
		TEST_CHECK(w->high == error);
		set_reg(w, REG_CERR, 0, n);
		TEST_CHECK(!w->high && !(get_reg(w, REG_ES, 0) & TEST_VLD));
		set_reg(w, REG_CEEI, 0, n);
	}
	TEST_CHECK(w->raised == (1U << TEST_INTERRUPTS) - 1U && w->lowered == w->raised);
}

static void sources(DmaWorld *w)
{
	AthrillDeviceDmaRequestLine line = {.cell_count = 2, .cells = {UINT32_MAX, 0}};
	for (uint32 source = 0; source < TEST_SOURCES; source++) {
		uint32 n = source % TEST_CHANNELS;
		set_reg(w, REG_CHCFG, n, TEST_ENBL | source);
		line.cells[1] = source;
		uint32 before = w->wakes;
		TEST_CHECK(!w->provider->request(w->instance, &line, TRUE));
		TEST_CHECK(w->wakes == before + 1 && w->batches == w->wakes);
		TEST_CHECK(get_reg(w, REG_HRS, 0) == (1U << n));
		send_request(w, source, FALSE);
		TEST_CHECK(!get_reg(w, REG_HRS, 0) && w->wakes == before + 1);
	}
	set_reg(w, REG_CHCFG, 0, TEST_ENBL | 12U);
	send_request(w, 12, TRUE);
	TEST_CHECK(get_reg(w, REG_HRS, 0) == 1U);
	set_reg(w, REG_CHCFG, 0, TEST_ENBL | 13U);
	TEST_CHECK(!get_reg(w, REG_HRS, 0));
	set_reg(w, REG_CHCFG, 0, 12U);
	TEST_CHECK(!get_reg(w, REG_HRS, 0));
	send_request(w, 12, FALSE);
	line.cells[1] = TEST_SOURCES;
	TEST_CHECK(w->provider->request(w->instance, &line, TRUE) == -1);
	line.cell_count = 0;
	TEST_CHECK(w->provider->request(w->instance, &line, TRUE) == -1);
	line.cell_count = 3;
	TEST_CHECK(w->provider->request(w->instance, &line, TRUE) == -1);
}

int main(void)
{
	DmaWorld w;
	start_world(&w);
	settings_test(&w);
	registers_test(&w);
	commands(&w);
	clear_flags(&w);
	lines_test(&w);
	sources(&w);
	model->destroy(w.instance);
	return 0;
}
