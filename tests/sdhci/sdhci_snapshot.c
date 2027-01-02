/* SPDX-License-Identifier: MIT */
/* The saved values are those of the specification, and a transfer that was cut in two goes on as if it was not. */
#include "sdhci_world.h"

typedef struct {
	const char *name;
	uint32 count, mask;
} SdhciField;

#include SNAPSHOT

enum { MODE = 1, INDEX, ARGUMENT, SIZE, REMAINING, POSITION, PAUSED };	/* behind active */

typedef struct {
	uint32 words[64];
	char names[64][32];
	uint32 cursor, length;
	uint8 buffer[ATHRILL_SDHCI_BLOCK];
	std_bool refused;
	AthrillStateMode mode;
} Image;

static uint64 value(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
{
	Image *image = context;
	TEST_CHECK(image->cursor < COUNT(image->words) && strlen(name) < sizeof(image->names[0]));
	TEST_CHECK(type == ATHRILL_STATE_TYPE_U32 || type == ATHRILL_STATE_TYPE_BOOL);
	uint32 *word = &image->words[image->cursor];
	if (image->mode == ATHRILL_STATE_SAVE) {
		memcpy(word, field, sizeof(*word));
		strcpy(image->names[image->cursor], name);
	}
	image->cursor++;
	if (*word > most || (type == ATHRILL_STATE_TYPE_BOOL && *word > 1U)) {
		image->refused = TRUE;
		return 0;
	}
	if (image->mode == ATHRILL_STATE_LOAD) {
		memcpy(field, word, sizeof(*word));
	}
	return *word;
}

static void bytes(void *context, const char *name, void *data, uint64 length)
{
	Image *image = context;
	TEST_CHECK(!strcmp(name, "buffer") && length <= sizeof(image->buffer));
	if (image->mode == ATHRILL_STATE_SAVE) {
		image->length = (uint32)length;
		memcpy(image->buffer, data, (size_t)length);
	} else if (image->mode == ATHRILL_STATE_LOAD) {
		TEST_CHECK(image->length == length);
		memcpy(data, image->buffer, (size_t)length);
	}
}

static void refuse(void *context, const char *reason)
{
	TEST_CHECK(reason && *reason);
	((Image *)context)->refused = TRUE;
}

static std_bool pass(SdhciWorld *w, Image *image, AthrillStateMode mode)
{
	AthrillStateIo io = {ATHRILL_STATE_ABI, sizeof(io), mode, image, value, bytes, refuse};
	uint32 calls = w->calls + w->ticks, commands = w->card.count;
	image->mode = mode;
	image->refused = FALSE;
	image->cursor = 0;
	model->state->fields(w->instance, &io);
	if (mode == ATHRILL_STATE_LOAD) {
		model->state->loaded(w->instance);
	}
	TEST_CHECK(calls == w->calls + w->ticks && commands == w->card.count);
	return !image->refused;
}

/* The place of `active`, behind the registers. */
static uint32 registers_kept(void)
{
	uint32 n = 0;
	for (uint32 i = 0; i < COUNT(registers); i++) {
		n += registers[i].keep ? 1U : 0U;
	}
	return n;
}

/* Names, order and every bit of the registers. */
static void layout_test(SdhciWorld *w)
{
	Image image = {0};
	uint32 kept = registers_kept(), control = 0;
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_SAVE) && !strcmp(image.names[kept], "active"));
	for (uint32 i = 0; i < REG_CONTROL; i++) {
		control += registers[i].keep ? 1U : 0U;
	}
	for (uint32 row = 0; row < image.cursor; row++) {
		TEST_CHECK(row < COUNT(fields) && !strcmp(image.names[row], fields[row].name));
	}
	for (uint32 row = 0; row < kept; row++) {
		uint32 old = image.words[row];
		for (uint32 b = 0; b < 32U; b++) {
			image.words[row] = old ^ (1U << b);
			std_bool ok = !(image.words[row] & ~fields[row].mask) && (row != control || (image.words[row] & TEST_LITTLE_ENDIAN));
			TEST_CHECK(pass(w, &image, ATHRILL_STATE_CHECK) == ok);
			if (ok) {
				static Image again;
				TEST_CHECK(pass(w, &image, ATHRILL_STATE_LOAD) && pass(w, &again, ATHRILL_STATE_SAVE));
				TEST_CHECK(again.cursor == image.cursor && again.words[row] == image.words[row]);
			}
		}
		image.words[row] = old;
	}
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_LOAD));
}

static void wrong(SdhciWorld *w, Image *image, uint32 which, uint32 word)
{
	uint32 at = registers_kept() + which, old = image->words[at];
	image->words[at] = word;
	TEST_CHECK(!pass(w, image, ATHRILL_STATE_CHECK));
	image->words[at] = old;
	TEST_CHECK(pass(w, image, ATHRILL_STATE_CHECK));
}

/* The other part was busy with something else before. */
static void move(SdhciWorld *w, SdhciWorld *other, Image *image)
{
	TEST_CHECK(!model->reset(other->instance));
	listen(other);
	TEST_CHECK(!transfer(other, 25, 1, 64, 3, TEST_MULTI | TEST_COUNT) && !put(other, REG_DATA, 1));
	TEST_CHECK(pass(w, image, ATHRILL_STATE_SAVE) && pass(other, image, ATHRILL_STATE_LOAD));
	other->card = w->card;
	other->irq = w->irq;
	memcpy(other->memory, w->memory, sizeof(w->memory));
}

static void same(SdhciWorld *w, SdhciWorld *other)
{
	static Image a, b;
	TEST_CHECK(pass(w, &a, ATHRILL_STATE_SAVE) && pass(other, &b, ATHRILL_STATE_SAVE) && a.cursor == b.cursor && a.length == b.length);
	TEST_CHECK(!memcmp(a.words, b.words, a.cursor * sizeof(uint32)) && !memcmp(a.buffer, b.buffer, a.length));
	TEST_CHECK(w->irq == other->irq && w->card.count == other->card.count);
	TEST_CHECK(!memcmp(w->card.data, other->card.data, sizeof(w->card.data)));
	TEST_CHECK(get(w, REG_PRESENT) == get(other, REG_PRESENT));
}

static void impossible(SdhciWorld *w, Image *image, uint32 size)
{
	wrong(w, image, 0, 2);
	wrong(w, image, MODE, TEST_NIBBLE);
	wrong(w, image, MODE, TEST_BY_DMA | TEST_READS);
	wrong(w, image, MODE, TEST_MULTI);
	wrong(w, image, INDEX, 64);
	wrong(w, image, SIZE, TEST_MOST + 1U);
	wrong(w, image, SIZE, 0);
	wrong(w, image, REMAINING, 0);
	wrong(w, image, REMAINING, 0x10000);
	wrong(w, image, POSITION, size);
	wrong(w, image, PAUSED, 1);
}

/* Nothing of the old transfer is left, and a line that was high falls once. */
static void idle(SdhciWorld *w, SdhciWorld *other)
{
	static Image image;
	TEST_CHECK(!put(w, REG_SIGNAL, TEST_COMPLETE));
	listen(w);
	TEST_CHECK(!send(w, 0, 0, 0) && w->irq);
	move(w, other, &image);
	uint32 calls = other->calls;
	TEST_CHECK(!put(other, REG_STATUS, TEST_COMPLETE) && !other->irq && other->calls == calls + 1U);
	TEST_CHECK(!transfer(other, 17, 1, 8, 1, TEST_READS) && get(other, REG_DATA) == pattern_word(1, 0));
	TEST_CHECK(get(other, REG_DATA) == pattern_word(1, 4) && (get(other, REG_STATUS) & TEST_ENDED));
}

/* Cut at each word of two blocks. */
static void port(SdhciWorld *w, SdhciWorld *other, std_bool reads)
{
	static Image image;
	for (uint32 cut = 0; cut < 32U; cut++) {
		TEST_CHECK(!model->reset(w->instance) && !put(w, REG_SIGNAL, TEST_READ_READY));
		w->card.count = 0;
		listen(w);
		TEST_CHECK(!transfer(w, reads ? 18 : 25, 5, 64, 2, TEST_MULTI | TEST_COUNT | (reads ? TEST_READS : 0U)));
		for (uint32 n = 0; n < cut; n++) {
			TEST_CHECK(reads ? get(w, REG_DATA) == pattern_word(5U + n / 16U, n % 16U * 4U) : !put(w, REG_DATA, cut * 1000U + n));
		}
		move(w, other, &image);
		TEST_CHECK(image.length == (reads ? 64U - cut % 16U * 4U : cut % 16U * 4U) && image.words[registers_kept() + REMAINING] == 2U - cut / 16U);
		if (cut == 3U) {
			impossible(w, &image, 64);
			for (uint32 row = 0; row < image.cursor; row++) {
				TEST_CHECK(!strcmp(image.names[row], fields[row].name));
			}
		}
		same(w, other);
		TEST_CHECK(w->irq == reads);
		for (uint32 n = cut; n < 32U; n++) {
			if (reads) {
				uint32 word = pattern_word(5U + n / 16U, n % 16U * 4U);
				TEST_CHECK(get(w, REG_DATA) == word && get(other, REG_DATA) == word);
			} else {
				TEST_CHECK(!put(w, REG_DATA, cut * 1000U + n) && !put(other, REG_DATA, cut * 1000U + n));
			}
		}
		same(w, other);
		TEST_CHECK((get(w, REG_STATUS) & TEST_ENDED) && get(w, REG_PRESENT) == TEST_IDLE);
		TEST_CHECK(!put(other, REG_STATUS, UINT32_MAX) && !put(w, REG_STATUS, UINT32_MAX) && !w->irq && !other->irq);
	}
}

/* A table without an end, in the middle of a block. CMD12 ends it. */
static void open_table(SdhciWorld *w, SdhciWorld *other)
{
	static Image image;
	for (uint32 blocks = 2; blocks <= 3U; blocks++) {
		TEST_CHECK(!model->reset(w->instance) && !put(w, REG_CONTROL, registers[REG_CONTROL].reset | TEST_ADMA2));
		listen(w);
		descriptor(w, 0, TEST_VALID | TEST_MOVES | TEST_LAST, blocks * 50U, MEMORY + 64U);
		TEST_CHECK(!put(w, REG_ADMA, MEMORY) && !transfer(w, 18, 2, 100, 1, TEST_BY_DMA | TEST_READS | TEST_MULTI));
		move(w, other, &image);
		TEST_CHECK(image.words[registers_kept()] && image.words[registers_kept() + POSITION] == (blocks == 3U ? 50U : 0U));
		TEST_CHECK(image.length == (blocks == 3U ? 50U : 0U));
		wrong(w, &image, REMAINING, 2);
		same(w, other);
		stop(w);
		stop(other);
		same(w, other);
		TEST_CHECK(get(other, REG_PRESENT) == TEST_IDLE && taken(other) == (TEST_COMPLETE | TEST_ENDED));
	}
}

int main(void)
{
	static SdhciWorld w, other, empty;
	static Image image;
	start_world(&w, FALSE, FALSE);
	start_world(&other, FALSE, FALSE);
	start_world(&empty, FALSE, TRUE);
	TEST_CHECK(model->state->version == VERSION && !strcmp(model->state->type, kind));
	layout_test(&w);
	TEST_CHECK(!model->reset(w.instance));
	idle(&w, &other);
	port(&w, &other, TRUE);
	port(&w, &other, FALSE);
	TEST_CHECK(!transfer(&w, 24, 1, 64, 1, 0) && pass(&w, &image, ATHRILL_STATE_SAVE) && !pass(&empty, &image, ATHRILL_STATE_CHECK));
	open_table(&w, &other);
	model->destroy(w.instance);
	model->destroy(other.instance);
	model->destroy(empty.instance);
	return 0;
}
