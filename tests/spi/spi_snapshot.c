/* SPDX-License-Identifier: MIT */
/* The saved values are those of the specification, and a transfer that was cut in two goes on as if it was not. */
#include "spi_world.h"

typedef struct {
	const char *name;
	uint32 count, mask;
} SpiField;

#include SNAPSHOT

typedef struct {
	uint32 words[256];
	char names[256][64];
	uint32 cursor;
	std_bool refused;
	AthrillStateMode mode;
} Image;

static uint64 value(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
{
	Image *image = context;
	uint32 size = type == ATHRILL_STATE_TYPE_U8 ? 1U : type == ATHRILL_STATE_TYPE_U64 ? 8U : 4U;
	TEST_CHECK(image->cursor < COUNT(image->words) && strlen(name) < sizeof(image->names[0]));
	uint32 *word = &image->words[image->cursor];
	if (image->mode == ATHRILL_STATE_SAVE) {
		*word = 0;
		memcpy(word, field, size < 4U ? size : 4U);
		strcpy(image->names[image->cursor], name);
	}
	image->cursor++;
	if (*word > most) {
		image->refused = TRUE;
		return 0;
	}
	if (image->mode == ATHRILL_STATE_LOAD) {
		memset(field, 0, size);
		memcpy(field, word, size < 4U ? size : 4U);
	}
	return *word;
}

static void refuse(void *context, const char *reason)
{
	TEST_CHECK(reason && *reason);
	((Image *)context)->refused = TRUE;
}

static std_bool pass(SpiWorld *w, Image *image, AthrillStateMode mode)
{
	AthrillStateIo io = {ATHRILL_STATE_ABI, sizeof(io), mode, image, value, NULL, refuse};
	uint32 calls = w->calls + w->ticks;
	std_bool rx = w->rx, tx = w->tx;
	image->mode = mode;
	image->refused = FALSE;
	image->cursor = 0;
	model->state->fields(w->instance, &io);
	if (mode == ATHRILL_STATE_LOAD) {
		model->state->loaded(w->instance);
	}
	TEST_CHECK(calls == w->calls + w->ticks && rx == w->rx && tx == w->tx);
	return !image->refused;
}

static uint32 kept(const Image *image, uint32 reg)
{
	uint32 at = 0;
	for (uint32 i = 0; i < reg; i++) {
		at += registers[i].keep ? 1U : 0U;
	}
	return image->words[at];
}

static std_bool allowed(const Image *image)
{
	uint32 frame = (kept(image, REG_TCR) & TEST_FRAMESZ) / field(TEST_FRAMESZ, 1) + 1U;
	std_bool runs = (kept(image, REG_CR) & TEST_MEN) && !(kept(image, REG_CR) & TEST_RST);
	return frame <= 32U && frame % 8U == 0U && (!runs || (kept(image, REG_CFGR1) & TEST_MASTER));
}

/* Names and order, every bit of what has a fixed place, and the counts. */
static void layout_test(SpiWorld *w, uint32 tx, uint32 rx)
{
	Image image = {0};
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_SAVE));
	uint32 at = 0;
	for (uint32 row = 0; row < COUNT(fields); row++) {
		const SpiField *f = &fields[row];
		if (!f->count) {
			continue;
		}
		TEST_CHECK(!strcmp(image.names[at], f->name));
		std_bool length = strstr(f->name, "count") != NULL;
		uint32 old = image.words[at];
		if (length) {
			uint32 n = f->name[0] == 't' ? tx : rx;
			TEST_CHECK(old == n);
			image.words[at] = TEST_DEPTH + 1U;
			TEST_CHECK(!pass(w, &image, ATHRILL_STATE_CHECK));
			image.words[at++] = old;
			for (; n; n--) {
				for (uint32 k = row + 1U; k < COUNT(fields) && !fields[k].count; k++, at++) {
					TEST_CHECK(!strcmp(image.names[at], fields[k].name));
				}
			}
			continue;
		}
		for (uint32 b = 0; b < 32U; b++) {
			image.words[at] = old ^ (1U << b);
			std_bool ok = !(image.words[at] & ~f->mask) && allowed(&image);
			TEST_CHECK(pass(w, &image, ATHRILL_STATE_CHECK) == ok);
			if (ok) {
				Image again = {0};
				TEST_CHECK(pass(w, &image, ATHRILL_STATE_LOAD) && pass(w, &again, ATHRILL_STATE_SAVE));
				TEST_CHECK(again.cursor == image.cursor && !memcmp(again.words, image.words, image.cursor * 4U));
			}
		}
		image.words[at++] = old;
	}
	TEST_CHECK(!strcmp(image.names[at], "chip_count"));
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_LOAD));
}

/* More words than `rx` can take, with a change to 16 bits on the way. */
static void fill(SpiWorld *w)
{
	start_master(w);
	TEST_CHECK(!put(w, REG_FCR, field(TEST_TXWATER, 2) | field(TEST_RXWATER, 1)));
	TEST_CHECK(!put(w, REG_DER, TEST_TDDE | TEST_RDDE) && !put(w, REG_IER, TEST_MBF | TEST_TCF | TEST_WCF));
	select_line(w, 0, FALSE);
	for (uint32 n = 0; n < TEST_DEPTH + 2U; n++) {
		TEST_CHECK(!put(w, REG_TDR, 0x10U + n));
	}
	TEST_CHECK(!put(w, REG_TCR, field(TEST_FRAMESZ, 15)) && !put(w, REG_TDR, 0x1234));
}

static void empty(SpiWorld *w)
{
	TEST_CHECK(w->rx && !w->tx && w->irq);
	TEST_CHECK(get(w, REG_FSR) == (field(TEST_TXCOUNT, 4) | field(TEST_RXCOUNT, TEST_DEPTH)));
	for (uint32 n = 0; n < TEST_DEPTH + 2U; n++) {
		TEST_CHECK(get(w, REG_RDR) == (uint8)~(0x10U + n));
		TEST_CHECK(w->tx == (n >= 1U));
	}
	TEST_CHECK(get(w, REG_RDR) == 0xedcbU && get(w, REG_TCR) == field(TEST_FRAMESZ, 15) && !w->rx);
	TEST_CHECK(get(w, REG_RSR) == TEST_RXEMPTY && w->chips[0].bytes == TEST_DEPTH + 4U && w->chips[0].selects == 1U);
}

static void transfer(SpiWorld *w, SpiWorld *other)
{
	Image image = {0};
	fill(w);
	layout_test(w, 4, TEST_DEPTH);
	/* A part that begins its buffers at another place, so the place must not matter. */
	start_master(other);
	TEST_CHECK(!put(other, REG_TDR, 1) && get(other, REG_RDR) == 0xffU);
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_SAVE) && pass(other, &image, ATHRILL_STATE_LOAD));
	other->rx = w->rx;
	other->tx = w->tx;
	other->irq = w->irq;
	memcpy(other->chips[0].seen, w->chips[0].seen, sizeof(w->chips[0].seen));
	other->chips[0].bytes = w->chips[0].bytes;
	other->chips[0].selected = other->chips[0].selects = 1;
	empty(w);
	empty(other);
	TEST_CHECK(!memcmp(w->chips[0].seen, other->chips[0].seen, sizeof(w->chips[0].seen)));
	TEST_CHECK(w->irq && other->irq && tick(other) == 1U);
	TEST_CHECK(!put(other, REG_IER, 0) && !other->irq);
	/* A command that could not be written is not taken from an image. */
	fill(w);
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_SAVE));
	for (uint32 at = 0; at < image.cursor; at++) {
		if (!strcmp(image.names[at], "tx.commands[at]") && image.words[at]) {
			image.words[at - 1U] = field(TEST_FRAMESZ, 8);
			TEST_CHECK(!pass(w, &image, ATHRILL_STATE_CHECK));
			image.words[at - 1U] = field(TEST_FRAMESZ, 7) | registers[REG_TCR].refuse;
			TEST_CHECK(!pass(w, &image, ATHRILL_STATE_CHECK));
			image.words[at] = 0;
			TEST_CHECK(pass(w, &image, ATHRILL_STATE_CHECK));
			image.words[at] = 2;
			TEST_CHECK(!pass(w, &image, ATHRILL_STATE_CHECK));
			return;
		}
	}
	TEST_CHECK(FALSE);
}

int main(void)
{
	SpiWorld w, other;
	start_world(&w);
	start_world(&other);
	TEST_CHECK(model->state->version == VERSION && !strcmp(model->state->type, kind));
	layout_test(&w, 0, 0);
	TEST_CHECK(!model->reset(w.instance));
	for (uint32 n = 0; n < TEST_DEPTH; n++) {
		TEST_CHECK(!put(&w, REG_TDR, n));
	}
	layout_test(&w, TEST_DEPTH, 0);
	TEST_CHECK(!model->reset(w.instance));
	transfer(&w, &other);
	model->destroy(w.instance);
	model->destroy(other.instance);
	return 0;
}
