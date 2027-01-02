/* SPDX-License-Identifier: MIT */
#include "dma_registers.h"

typedef struct {
	const char *name;
	uint32 count, mask;
} DmaField;

#include SNAPSHOT

typedef struct {
	uint32 words[512];
	uint32 cursor, row, item;
	std_bool refused;
	AthrillStateMode mode;
} Image;

static uint64 value(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
{
	Image *image = context;
	TEST_CHECK(image->row < COUNT(fields) && image->cursor < COUNT(image->words));
	const DmaField *f = &fields[image->row];
	TEST_CHECK(!strcmp(name, f->name));
	uint32 *word = &image->words[image->cursor++];
	if (++image->item == f->count) {
		image->item = 0;
		image->row++;
	}
	std_bool byte = !strcmp(name, "dchpri[n]");
	TEST_CHECK(type == (byte ? ATHRILL_STATE_TYPE_U8 : ATHRILL_STATE_TYPE_U32));
	if (image->mode == ATHRILL_STATE_SAVE) {
		*word = byte ? *(uint8 *)field : *(uint32 *)field;
	}
	if (*word > most) {
		image->refused = TRUE;
		return 0;
	}
	if (image->mode == ATHRILL_STATE_LOAD) {
		if (byte) {
			*(uint8 *)field = (uint8)*word;
		} else {
			*(uint32 *)field = *word;
		}
	}
	return *word;
}

static void refuse(void *context, const char *reason)
{
	TEST_CHECK(reason && *reason);
	((Image *)context)->refused = TRUE;
}

static std_bool pass(DmaWorld *w, Image *image, AthrillStateMode mode)
{
	AthrillStateIo io = {ATHRILL_STATE_ABI, sizeof(io), mode, image, value, NULL, refuse};
	image->mode = mode;
	image->refused = FALSE;
	image->cursor = 0;
	image->row = 0;
	image->item = 0;
	uint32 before = w->calls + w->wakes + w->reads + w->writes;
	model->state->fields(w->instance, &io);
	if (mode == ATHRILL_STATE_LOAD) {
		model->state->loaded(w->instance);
	}
	TEST_CHECK(image->row == COUNT(fields) && !image->item);
	TEST_CHECK(before == w->calls + w->wakes + w->reads + w->writes);
	return !image->refused;
}

static void verify(DmaWorld *w, Image *image)
{
	Image saved = {0};
	TEST_CHECK(pass(w, &saved, ATHRILL_STATE_SAVE));
	TEST_CHECK(saved.cursor == image->cursor);
	TEST_CHECK(!memcmp(saved.words, image->words, saved.cursor * sizeof(uint32)));
}

static std_bool accepted(const DmaField *f, uint32 row, uint32 n, uint32 word, std_bool serving)
{
	if (word & ~f->mask) {
		return FALSE;
	}
	if (!strcmp(f->name, "channel")) {
		return word == (serving ? ACTIVE_CHANNEL : TEST_CHANNELS);
	}
	if (!strcmp(f->name, "left") && serving) {
		return word != 0U;
	}
	if (!strcmp(f->name, "tcd[n][w]")) {
		uint32 offset = (row - 12U) * 4U;
		if (offset == registers[REG_CSR].offset) {
			return ((word & TEST_BUSY) != 0U) == (serving && n == ACTIVE_CHANNEL);
		}
		if (offset == registers[REG_ATTR].offset) {
			uint32 src = (word & TEST_SSIZE) / (TEST_SSIZE & (0U - TEST_SSIZE));
			uint32 dst = (word & TEST_DSIZE) / (TEST_DSIZE & (0U - TEST_DSIZE));
			return src <= TEST_MAX_SIZE_CODE && dst <= TEST_MAX_SIZE_CODE;
		}
	}
	return TRUE;
}

static void bits(DmaWorld *w, std_bool serving)
{
	Image image = {0};
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_SAVE));
	uint32 pos = 0;
	for (uint32 row = 0; row < COUNT(fields); row++) {
		const DmaField *f = &fields[row];
		for (uint32 n = 0; n < f->count; n++, pos++) {
			uint32 old = image.words[pos];
			for (uint32 b = 0; b < 32U; b++) {
				image.words[pos] = old ^ (1U << b);
				std_bool ok = accepted(f, row, n, image.words[pos], serving);
				TEST_CHECK(pass(w, &image, ATHRILL_STATE_CHECK) == ok);
				if (ok) {
					TEST_CHECK(pass(w, &image, ATHRILL_STATE_LOAD));
					verify(w, &image);
				}
			}
			image.words[pos] = old;
		}
	}
	TEST_CHECK(pos == image.cursor && pass(w, &image, ATHRILL_STATE_LOAD));
	verify(w, &image);
}

static void derived(DmaWorld *w)
{
	Image image = {0};
	configure(w, 1, 1, TEST_START | TEST_INTMAJOR);
	TEST_CHECK(tick(w) == 1 && w->high == 2);
	configure(w, 31, 1, TEST_START);
	set_reg(w, REG_CR, 0, TEST_HALT | TEST_GRP1PRI);
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_SAVE));
	TEST_CHECK(!model->reset(w->instance));
	TEST_CHECK(!w->high && tick(w) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_LOAD));
	w->high = 2;
	w->handling = 2;
	uint32 calls = w->calls;
	TEST_CHECK(tick(w) == 1 && w->calls == calls);
	set_reg(w, REG_CINT, 0, 1);
	TEST_CHECK(!w->high && w->calls == calls + 1);
	set_reg(w, REG_CR, 0, TEST_GRP1PRI);
	TEST_CHECK(tick(w) == 1 && get_reg(w, REG_CSR, 31) & TEST_DONE);
	TEST_CHECK(!model->reset(w->instance));
	w->reads = 0;
	w->writes = 0;
}

static void halted(DmaWorld *w)
{
	/* E03 after a restore: the error that halts is not told, until SEEI. */
	uint32 error = 1U << (TEST_INTERRUPTS - 1U);
	Image image = {0};
	TEST_CHECK(!model->reset(w->instance));
	set_reg(w, REG_CR, 0, TEST_GRP1PRI | TEST_HOE);
	configure(w, 11, 1, TEST_START);
	set_reg(w, REG_CITER, 11, 0);
	TEST_CHECK(tick(w) == 1 && get_reg(w, REG_ERR, 0) == 1U << 11);
	configure(w, 5, 1, TEST_START);
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_SAVE));
	TEST_CHECK(!model->reset(w->instance));
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_LOAD));
	(void)tick(w);
	TEST_CHECK((get_reg(w, REG_CR, 0) & TEST_HALT) && (get_reg(w, REG_CSR, 5) & TEST_START) && !w->high);
	set_reg(w, REG_SEEI, 0, 11);
	TEST_CHECK(w->high == error);
	set_reg(w, REG_CERR, 0, 11);
	TEST_CHECK(!w->high && !(get_reg(w, REG_CR, 0) & TEST_HALT));
	TEST_CHECK(tick(w) == 1 && (get_reg(w, REG_CSR, 5) & TEST_DONE));
	TEST_CHECK(!model->reset(w->instance));
	w->reads = 0;
	w->writes = 0;
}

static void resume(DmaWorld *w)
{
	uint32 n = ACTIVE_CHANNEL;
	uint32 source = TEST_SOURCES - 1;
	configure(w, n, 2U * TEST_SHARE, TEST_INTMAJOR | TEST_START);
	set_reg(w, REG_ATTR, n, (TEST_SSIZE & (0U - TEST_SSIZE)) | 2U);
	set_reg(w, REG_CITER, n, (TEST_COUNT & (1U << 16)) | 2U);
	set_reg(w, REG_CHCFG, n, TEST_ENBL | source);
	send_request(w, source, TRUE);
	TEST_CHECK(tick(w) == 1);
	TEST_CHECK(get_reg(w, REG_CR, 0) & TEST_ACTIVE);
	TEST_CHECK(get_reg(w, REG_CSR, n) & TEST_BUSY);
	TEST_CHECK(w->reads == TEST_SHARE - 1 && w->writes == 2U * w->reads);
	bits(w, TRUE);
	Image image = {0};
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_SAVE));
	TEST_CHECK(!model->reset(w->instance));
	send_request(w, source, FALSE);
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_CHECK));
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_LOAD));
	TEST_CHECK(get_reg(w, REG_HRS, 0) == (1U << n));
	TEST_CHECK(tick(w) == 1 && w->reads == TEST_SHARE && w->writes == 2U * TEST_SHARE);
	TEST_CHECK(get_reg(w, REG_SADDR, n) == 0x100 + 2U * TEST_SHARE);
	TEST_CHECK(get_reg(w, REG_DADDR, n) == 0x4000 + 4U * TEST_SHARE);
	TEST_CHECK(get_reg(w, REG_CSR, n) & TEST_DONE);
	TEST_CHECK(w->high == (1U << (n % (TEST_INTERRUPTS - 1U))));
}

int main(void)
{
	DmaWorld w;
	start_world(&w);
	TEST_CHECK(model->state->version == VERSION && !strcmp(model->state->type, kind));
	bits(&w, FALSE);
	derived(&w);
	halted(&w);
	resume(&w);
	model->destroy(w.instance);
	return 0;
}
