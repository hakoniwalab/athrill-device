/* SPDX-License-Identifier: MIT */
/* What the shared SD host can do and the first part does not use: simple DMA with boundaries, CMD23 by itself, short accesses,
 * the transfer's settings in the word of the command, a clock that becomes stable, and a port that says ready once for a block. */
#include "test_check.h"
#include "athrill_sdhci_impl.h"

enum { SDMA = 0x00, BLOCKS = 0x04, ARGUMENT = 0x08, COMMAND = 0x0c, PORT = 0x20, PRESENT = 0x24, CLOCK = 0x2c, STATUS = 0x30,
       ENABLE = 0x34, SIGNAL = 0x38, AUTO_ERROR = 0x3c, ADMA = 0x58 };
enum { BY_DMA = 1, COUNTED = 2, AUTO23 = 8, READS = 16, MULTI = 32, DATA = 1 << 21, SHORT = 2 << 16, ABORT = 3 << 22 };
enum { DONE = 1, ENDED = 2, BOUNDARY = 8, CAN_WRITE = 16, CAN_READ = 32, FAILED = 1 << 24 };
enum { ACTIVE = 14, TRANSFER = 15, PAUSED = 21 };	/* places in the saved values */

enum { MEMORY = 16384, BLOCK = 2048 };

#define ALL 0xffffffffU
#define AT(offset) [(offset) / 4]

static const AthrillSdhciLayout layout = {
	.window = 0x100, .minimum_region = 0x100, .least = 1, .most = 2048, .idle = 0x01f80000, .boundary_bytes = 4096, .bad_fetch = 1,
	.sdma = SDMA, .block = BLOCKS, .argument = ARGUMENT, .command = COMMAND, .mode = COMMAND, .response = 0x10, .data = PORT,
	.present = PRESENT, .control = 0x28, .clock = CLOCK, .status = STATUS, .enable = ENABLE, .signal = SIGNAL,
	.auto_error = AUTO_ERROR, .adma_error = 0x54, .adma = ADMA,
	.size = 0xfff, .boundary = 0x7000, .blocks = 0xffff0000, .by_dma = BY_DMA, .count = COUNTED, .auto12 = 4, .auto23 = AUTO23,
	.reads = READS, .multi = MULTI, .answer = 3 << 16, .index_check = 1 << 20, .with_data = DATA, .type = ABORT, .index = 63 << 24,
	.busy = 6, .writing = 0x100, .reading = 0x200, .can_write = 0x400, .can_read = 0x800, .card_in = 0x70000,
	.dma_kind = 0x18, .adma2 = 0x10, .reset_all = 1 << 24, .reset_command = 1 << 25, .reset_data = 1 << 26,
	.clock_on = 1, .clock_stable = 2, .complete = DONE, .ended = ENDED, .dma_irq = BOUNDARY, .write_ready = CAN_WRITE,
	.read_ready = CAN_READ, .summary = 0x8000, .no_answer = 1 << 16, .wrong_index = 1 << 19, .no_data = 1 << 20,
	.auto_fail = FAILED, .dma_fail = 1 << 25, .errors = 0x037f0000, .auto_timeout = 2, .bad_move = 3, .bad_length = 4,
	.valid = 1, .last = 2, .tells = 4, .action = 0x30, .moves = 0x20, .links = 0x30, .length = 0xffff0000,
	.keep = {AT(SDMA) = ALL, AT(BLOCKS) = ALL, AT(ARGUMENT) = ALL, AT(COMMAND) = ALL, AT(0x10) = ALL, AT(0x1c) = ALL,
		 AT(0x28) = ALL, AT(CLOCK) = 0x00ffffff, AT(STATUS) = 0x037f01ff, AT(ENABLE) = ALL, AT(SIGNAL) = ALL,
		 AT(AUTO_ERROR) = ALL, AT(0x54) = ALL, AT(ADMA) = ALL}
};

typedef struct {
	AthrillSdhci host;
	uint8 memory[MEMORY], disk[8][BLOCK];
	uint32 block, blocks, asked[256], count, mute, refused;
	std_bool irq, no_card;
} World;

static sint32 told(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)line;
	TEST_CHECK(((World *)context)->irq != level);
	((World *)context)->irq = level;
	return 0;
}

/* The memory repeats over all 4 GiB. */
static uint32 place(uint64 address, uint32 size)
{
	uint32 at = (uint32)address % MEMORY;
	TEST_CHECK(address + size <= 1ULL << 32 && at + size <= MEMORY);
	return at;
}

static sint32 fetch(void *context, uint64 address, void *data, uint32 size)
{
	address = place(address, size);
	memcpy(data, &((World *)context)->memory[address], size);
	return 0;
}

static sint32 put_memory(void *context, uint64 address, const void *data, uint32 size)
{
	address = place(address, size);
	memcpy(&((World *)context)->memory[address], data, size);
	return 0;
}

static sint32 command(void *context, uint32 index, uint32 argument, AthrillSdResponse *r)
{
	World *w = context;
	w->asked[w->count++] = index << 16 | argument;
	w->block = argument % 8U;
	if (w->count == w->refused) {
		*r = (AthrillSdResponse){.kind = ATHRILL_SD_RESPONSE_SHORT, .data = ATHRILL_SD_DATA_READ};
		return -1;
	}
	*r = (AthrillSdResponse){.kind = index == w->mute ? ATHRILL_SD_RESPONSE_NONE : ATHRILL_SD_RESPONSE_SHORT, .words = {index}};
	r->data = index == 18U ? ATHRILL_SD_DATA_READ : index == 25U ? ATHRILL_SD_DATA_WRITE : ATHRILL_SD_DATA_NONE;
	return 0;
}

static sint32 card_read(void *context, uint8 *data, uint32 length)
{
	memcpy(data, ((World *)context)->disk[((World *)context)->block], length);
	return 0;
}

static sint32 card_write(void *context, const uint8 *data, uint32 length)
{
	memcpy(((World *)context)->disk[((World *)context)->block], data, length);
	return 0;
}

static sint32 done(void *context)
{
	((World *)context)->blocks++;
	return 0;
}

static sint32 get_card(void *context, const void **ops, void **instance)
{
	static const AthrillSdCardOps card = {command, card_read, card_write, done};
	*ops = &card;
	*instance = context;
	return ((World *)context)->no_card ? -1 : 0;
}

static const AthrillDeviceTargetOps target = {.irq_set = told, .memory_read = fetch, .memory_write = put_memory};
static const AthrillDeviceResourceOps resources = {.get_sd_card = get_card};

static void start(World *w)
{
	memset(w, 0, sizeof(*w));
	w->host.layout = &layout;
	w->host.ops = &target;
	w->host.target = w->host.context = w;
	w->host.resources = &resources;
	w->host.sees_card = TRUE;
	for (uint32 i = 0; i < sizeof(w->disk); i++) {
		w->disk[i / BLOCK][i % BLOCK] = (uint8)(i * 7U + i / 256U);
	}
	TEST_CHECK(!athrill_sdhci_reset(&w->host) && !athrill_sdhci_write(&w->host, ENABLE, 4, ALL));
}

static uint32 get(World *w, uint32 offset, uint32 size)
{
	uint64 value = 0;
	TEST_CHECK(!athrill_sdhci_read(&w->host, offset, size, &value));
	return (uint32)value;
}

static void put(World *w, uint32 offset, uint32 size, uint32 value)
{
	TEST_CHECK(!athrill_sdhci_write(&w->host, offset, size, value));
}

static void send(World *w, uint32 index, uint32 mode, uint32 size, uint32 blocks, uint32 address)
{
	w->count = w->blocks = 0;
	put(w, STATUS, 4, ALL);
	put(w, BLOCKS, 4, size | blocks << 16);
	put(w, ARGUMENT, 4, 2);
	put(w, SDMA, 4, address);
	put(w, COMMAND, 2, mode);
	TEST_CHECK(!w->count);		/* the half without the index does not send */
	put(w, COMMAND + 2U, 2, (index << 24 | SHORT | DATA) >> 16);
}

typedef struct {
	uint32 words[32], at, length, damaged;
	uint8 buffer[ATHRILL_SDHCI_BLOCK];
	std_bool refused;
	AthrillStateMode mode;
} Image;

static uint64 value(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
{
	Image *m = context;
	uint32 *word = &m->words[m->at++];
	(void)name;
	(void)type;
	if (m->mode == ATHRILL_STATE_SAVE) {
		memcpy(word, field, sizeof(*word));
	} else if (m->mode == ATHRILL_STATE_LOAD) {
		memcpy(field, word, sizeof(*word));
	}
	m->refused |= *word > most;
	return *word;
}

static void bytes(void *context, const char *name, void *data, uint64 length)
{
	Image *m = context;
	(void)name;
	if (m->mode == ATHRILL_STATE_SAVE) {
		m->length = (uint32)length;
		memcpy(m->buffer, data, (size_t)length);
	} else if (m->mode == ATHRILL_STATE_LOAD) {
		TEST_CHECK(length == m->length);
		memcpy(data, m->buffer, (size_t)length);
	}
}

static void refuse(void *context, const char *reason)
{
	TEST_CHECK(reason && *reason);
	((Image *)context)->refused = TRUE;
}

static std_bool pass(World *w, Image *m, AthrillStateMode mode)
{
	AthrillStateIo io = {ATHRILL_STATE_ABI, sizeof(io), mode, m, value, bytes, refuse};
	m->mode = mode;
	m->at = 0;
	m->refused = FALSE;
	athrill_sdhci_state_arrays(&w->host, &io);
	return !m->refused;
}

/* 1280 bytes from 0x1f80 on, with a boundary each 4 KiB or 8 KiB. It waits until the next address is written. */
static void boundaries(World *w, World *other, std_bool reads)
{
	static Image image;
	uint32 mode = BY_DMA | COUNTED | MULTI | (reads ? READS : 0U);
	for (uint32 i = 0; i < 1280U; i++) {
		w->memory[i < 128U ? 0x1f80U + i : 0x3000U - 128U + i] = (uint8)(i * 11U);
	}
	send(w, reads ? 18 : 25, mode, 640 | 1U << 12, 2, 0x1f80);
	TEST_CHECK(get(w, STATUS, 4) == (DONE | BOUNDARY) && get(w, SDMA, 4) == 0x2000U && !w->blocks);
	TEST_CHECK(get(w, PRESENT, 4) == (reads ? 0x01ff0206U : 0x01ff0106U));
	TEST_CHECK(pass(w, &image, ATHRILL_STATE_SAVE) && image.words[ACTIVE] && image.words[PAUSED]);
	TEST_CHECK(image.length == (reads ? 512U : 128U));
	image.words[TRANSFER] &= ~(uint32)BY_DMA;
	TEST_CHECK(!pass(w, &image, ATHRILL_STATE_CHECK));
	image.words[TRANSFER] |= BY_DMA;
	start(other);
	TEST_CHECK(pass(other, &image, ATHRILL_STATE_LOAD));
	athrill_sdhci_loaded(&other->host);
	other->block = w->block;
	memcpy(other->memory, w->memory, sizeof(w->memory));
	for (uint32 i = 0; i < 2U; i++) {
		World *each = i ? other : w;
		put(each, STATUS, 4, ALL);
		put(each, SDMA, 4, 0x3000);
		TEST_CHECK(get(each, STATUS, 4) == ENDED && get(each, SDMA, 4) == 0x3000U + 1152U && each->blocks == 2U);
		TEST_CHECK(get(each, BLOCKS, 4) == (640U | 1U << 12) && get(each, PRESENT, 4) == 0x01ff0000U);
		put(each, SDMA, 4, 0x100);	/* nothing waits any more */
		TEST_CHECK(get(each, SDMA, 4) == 0x100U && !each->memory[0x100]);
		for (uint32 n = 0; n < 1280U; n++) {
			uint8 byte = each->memory[n < 128U ? 0x1f80U + n : 0x3000U - 128U + n];
			TEST_CHECK(byte == each->disk[2U + n / 640U][n % 640U] && (reads || byte == (uint8)(n * 11U)));
		}
	}
}

/* Without an end it stops at every boundary, until CMD12. */
static void endless(World *w)
{
	send(w, 18, BY_DMA | READS | MULTI, 512, 0, 0);
	TEST_CHECK(get(w, STATUS, 4) == (DONE | BOUNDARY) && w->blocks == 8U && get(w, SDMA, 4) == 4096U);
	put(w, STATUS, 4, ALL);
	put(w, COMMAND, 4, 12U << 24 | ABORT | 3U << 16);
	TEST_CHECK(get(w, STATUS, 4) == (DONE | ENDED) && get(w, PRESENT, 4) == 0x01ff0000U);
}

static void short_accesses(World *w)
{
	send(w, 18, COUNTED | MULTI | READS | AUTO23, 4, 2, 77);
	TEST_CHECK(w->count == 2U && w->asked[0] == (23U << 16 | 77U) && w->asked[1] == (18U << 16 | 2U));
	TEST_CHECK(get(w, STATUS, 1) == (DONE | CAN_READ));
	put(w, STATUS, 1, CAN_READ);
	TEST_CHECK(get(w, PORT, 1) == w->disk[2][0] && get(w, STATUS, 4) == DONE);	/* not ready again in the block */
	TEST_CHECK(get(w, PORT + 2U, 2) == (w->disk[2][1] | (uint32)w->disk[2][2] << 8));
	TEST_CHECK(get(w, PORT + 3U, 1) == w->disk[2][3] && get(w, STATUS, 4) == (DONE | CAN_READ));
	TEST_CHECK(get(w, PORT, 4) && get(w, STATUS, 4) == (DONE | CAN_READ | ENDED));
	w->mute = 23;
	send(w, 18, COUNTED | MULTI | READS | AUTO23, 4, 2, 77);
	TEST_CHECK(w->count == 1U && get(w, AUTO_ERROR, 4) == 2U && get(w, STATUS, 4) == (FAILED | 0x8000U));
	w->mute = 0;
	put(w, STATUS + 1U, 1, 0xff);		/* the summary is not cleared by itself */
	TEST_CHECK(get(w, STATUS + 1U, 1) == 0x80U);
	put(w, SIGNAL + 3U, 1, FAILED >> 24);
	TEST_CHECK(w->irq);
	put(w, STATUS + 3U, 1, FAILED >> 24);
	TEST_CHECK(!w->irq && !get(w, STATUS, 4));
	put(w, ARGUMENT, 4, 0x11223344);
	put(w, ARGUMENT + 1U, 1, 0xaa);
	put(w, ARGUMENT + 2U, 2, 0xbbcc);
	TEST_CHECK(get(w, ARGUMENT, 4) == 0xbbccaa44U && get(w, ARGUMENT + 3U, 1) == 0xbbU);
}

/* Each limit: what just fits, and what does not. */
static void limits(World *w)
{
	static AthrillSdhciLayout plain;
	uint32 mode = BY_DMA | COUNTED | MULTI | READS;
	send(w, 18, mode, 2048, 1, 0);
	TEST_CHECK(get(w, STATUS, 4) == (DONE | ENDED) && !memcmp(w->memory, w->disk[2], 2048));
	send(w, 18, mode, 2049, 1, 0);
	TEST_CHECK(get(w, STATUS, 4) == (DONE | 1U << 20 | 0x8000U));
	send(w, 18, mode, 512, 1, 0xfff);
	TEST_CHECK(get(w, STATUS, 4) == (DONE | BOUNDARY) && get(w, SDMA, 4) == 0x1000U && w->memory[0xfff] == w->disk[2][0]);
	put(w, COMMAND, 4, 12U << 24 | ABORT | 3U << 16);
	send(w, 18, mode, 512, 1, 0U - 512U);
	TEST_CHECK(get(w, STATUS, 4) == (DONE | ENDED) && !get(w, SDMA, 4) && !memcmp(&w->memory[MEMORY - 512], w->disk[2], 512));
	plain = layout;
	plain.boundary_bytes = 0;
	w->host.layout = &plain;
	send(w, 18, mode, 512, 1, 0U - 511U);
	TEST_CHECK(get(w, STATUS, 4) == (DONE | 1U << 25 | 0x8000U) && get(w, 0x54, 4) == 3U);
	/* The card refuses the command of the second block. */
	w->refused = 2;
	send(w, 18, mode, 512, 2, 0);
	TEST_CHECK(get(w, STATUS, 4) == (DONE | 1U << 20 | 0x8000U) && w->blocks == 1U && w->count == 2U);
	w->refused = 0;
	/* Without boundaries one without an end is refused when it is sent, not when its mode is written. */
	put(w, COMMAND, 2, BY_DMA | MULTI | READS);
	TEST_CHECK(athrill_sdhci_write(&w->host, COMMAND + 2U, 2, (18U << 24 | SHORT | DATA) >> 16) == -1);
	put(w, COMMAND + 2U, 2, (13U << 24 | SHORT) >> 16);
	TEST_CHECK(athrill_sdhci_write(&w->host, COMMAND, 4, 18U << 24 | SHORT | DATA | BY_DMA | MULTI | READS) == -1);
	put(w, COMMAND + 2U, 2, (18U << 24 | SHORT | ABORT) >> 16);
	put(w, COMMAND, 2, COUNTED);
	TEST_CHECK(athrill_sdhci_write(&w->host, COMMAND, 4, 18U << 24 | SHORT | DATA | BY_DMA | MULTI | READS) == -1);
	w->count = 0;
	put(w, COMMAND, 2, COUNTED | AUTO23);
	put(w, COMMAND + 2U, 2, (13U << 24 | SHORT) >> 16);
	TEST_CHECK(w->count == 1U);		/* CMD23 is for data only */
}

static void tables(World *w)
{
	uint32 mode = BY_DMA | COUNTED | MULTI | READS;
	static const uint8 whole[8] = {0x23, 0, 0, 0, 0, 0x40, 0, 0};
	put(w, 0x28, 4, 0x10);
	memcpy(w->memory, whole, sizeof(whole));
	put(w, ADMA, 4, 0);
	send(w, 18, mode, 512, 128, 0);		/* a length of 0 is 65536 */
	TEST_CHECK(get(w, STATUS, 4) == (DONE | ENDED) && w->blocks == 128U && get(w, ADMA, 4) == 8U);
	for (uint32 at = 0; at < MEMORY; at++) {
		w->memory[at] = at % 8U == 0U;	/* nothing to do, and no end */
	}
	put(w, ADMA, 4, 0);
	send(w, 18, mode, 512, 1, 0);
	TEST_CHECK(get(w, STATUS, 4) == (DONE | 1U << 25 | 0x8000U) && get(w, 0x54, 4) == 1U && get(w, ADMA, 4) == 65536U * 8U);
}

static void clock_bits(World *w)
{
	put(w, CLOCK, 2, 0x0405);
	TEST_CHECK(get(w, CLOCK, 4) == 0x0407U);
	put(w, CLOCK, 1, 2);
	TEST_CHECK(get(w, CLOCK, 4) == 0x0400U);
	put(w, CLOCK + 3U, 1, 1);
	TEST_CHECK(!get(w, CLOCK, 4) && !get(w, ENABLE, 4));
}

int main(void)
{
	static World w, other;
	AthrillDeviceTickResult result = {0};
	start(&w);
	boundaries(&w, &other, TRUE);
	boundaries(&w, &other, FALSE);
	endless(&w);
	short_accesses(&w);
	TEST_CHECK(!athrill_sdhci_tick(&w.host, 0, &result) && result.next_event_interval == ATHRILL_DEVICE_NO_EVENT);
	limits(&w);
	tables(&w);
	clock_bits(&w);
	w.no_card = TRUE;
	TEST_CHECK(!athrill_sdhci_reset(&w.host) && !w.host.card && !athrill_sdhci_reset(&w.host));
	athrill_sd_protocol_destroy(w.host.card);
	athrill_sd_protocol_destroy(other.host.card);
	return 0;
}
