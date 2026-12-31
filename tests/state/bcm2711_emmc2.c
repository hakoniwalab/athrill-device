/* docs/design/state/bcm2711-emmc2.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "athrill_protocol_sd.h"
#include "sdio_card.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, RESET, POKE, FAIL12, DAT1 };
enum { SDMA = 0, BLOCK = 4, ARG = 8, CMD = 12, RSP = 16, DATA = 0x20, PRESENT = 0x24, CONTROL = 0x28, CLOCK = 0x2c, STATUS = 0x30, ENABLE = 0x34, SIGNAL = 0x38,
	AUTO = 0x3c, FORCE = 0x50, ADMA_ERROR = 0x54, ADMA = 0x58 };
/* CMD: the transfer mode, the kind of the answer, and what else the command has */
enum { BY_DMA = 1, COUNT = 2, AUTO12 = 4, AUTO23 = 8, IN = 16, MULTI = 32, LONG = 1 << 16, SHORT = 2 << 16, SHORT_BUSY = 3 << 16, INDEX = 1 << 20,
	WITH_DATA = 1 << 21, ABORT = 0xc0 << 16 };
enum { COMPLETE = 1, ENDED = 2, DMA_IRQ = 8, CAN_WRITE = 16, CAN_READ = 32, ANY = 1 << 15, NO_ANSWER = 1 << 16, WRONG = 1 << 19, NO_DATA = 1 << 20,
	AUTO_FAIL = 1 << 24, ADMA_FAIL = 1 << 25, ERRORS = 0x037f0000 };
enum { RESET_ALL = 1 << 24, RESET_CMD = 1 << 25, RESET_DATA = 1 << 26 };
enum { USE_ADMA2 = 0x10 };
/* Attributes of a descriptor */
enum { VALID = 1, END = 2, INT = 4, MOVE = 0x20, LINK = 0x30 };
enum { WITH_CARD, EMPTY, BCM2712, SDIO, CONFIG_COUNT };
enum { CARD_IRQ = 0x100 };
enum { K12 = 1 };
enum { MOST_BLOCKS = 300 };	/* The card breaks down after so many in one event, or the test takes too long. */
enum { MEMORY = 0x3000, BROKEN_CARD = 0xbad, LINE = 7 };
#define BASE 0xfe340000U
#define BASE_2712 0x100034000ULL
#define CONFIG 0x1000U
#define DMA_BASE 0x50000000U
#define DO(index) ((uint32)(index) << 24)

/* The card and the memory, the same for the code and for F: each byte that is read is the next number. */
typedef struct {
	uint32 memory_base;
	uint32 argument;
	uint8 next;
	std_bool fail12;
	std_bool sdio, dat1;
	uint32 blocks;
	uint8 memory[MEMORY];
} Around;

static int card_does(Around *a, uint32 index, uint32 argument, AthrillSdResponse *to)
{
	AthrillSdResponse reply = { .kind = ATHRILL_SD_RESPONSE_SHORT, .has_index = TRUE, .words = {0x100U + index, 0, 0, 0} };
	part_output('c', index);
	part_output('a', argument);
	a->argument = argument;
	if (index == 0U) {
		reply = (AthrillSdResponse){0};
	} else if (index == 5U) {
		reply.has_index = FALSE;
	} else if (index == 9U) {
		reply = (AthrillSdResponse){ .kind = ATHRILL_SD_RESPONSE_LONG, .has_index = TRUE, .words = {0x01020304, 0x05060708, 0x090a0b0c, 0x0d0e0f10} };
	} else if (a->sdio && index == 53U) {
		reply.data = argument >> 31 ? ATHRILL_SD_DATA_WRITE : ATHRILL_SD_DATA_READ;
	} else if (!a->sdio && (index == 17U || index == 18U)) {
		reply.data = ATHRILL_SD_DATA_READ;
	} else if (!a->sdio && (index == 24U || index == 25U)) {
		reply.data = ATHRILL_SD_DATA_WRITE;
	}
	*to = reply;
	return index == 63U || (index == 12U && a->fail12) || (index == 23U && argument == BROKEN_CARD) ? -1 : 0;
}

static std_bool breaks(Around *a) { return a->argument == BROKEN_CARD || a->blocks++ >= MOST_BLOCKS; }

static sint32 from_card(Around *a, uint8 *data, uint32 size)
{
	std_bool broken = breaks(a);
	part_output('r', size);
	for (uint32 i = 0; i < size && !broken; i++) {
		data[i] = a->next++;
	}
	return broken ? -1 : 0;
}

static uint32 sum_of(const uint8 *data, uint32 size)
{
	uint32 sum = 0;
	for (uint32 i = 0; i < size; i++) {
		sum = (sum * 31U + data[i]) % 1000003U;
	}
	return sum;
}

static sint32 to_card(Around *a, const uint8 *data, uint32 size)
{
	part_output('w', size);
	part_output('=', sum_of(data, size));
	return breaks(a) ? -1 : 0;
}

static sint32 from_memory(const Around *a, uint64 address, void *data, uint32 size)
{
	uint64 offset = address - a->memory_base;
	if (offset >= MEMORY || size > MEMORY - offset) {
		return -1;
	}
	memcpy(data, a->memory + offset, size);
	return 0;
}

static sint32 to_memory(Around *a, uint64 address, const void *data, uint32 size)
{
	uint64 offset = address - a->memory_base;
	if (offset >= MEMORY || size > MEMORY - offset) {
		return -1;
	}
	part_output('m', address);
	part_output('=', sum_of(data, size));
	memcpy(a->memory + offset, data, size);
	return 0;
}

static void poke(Around *a, uint32 address, uint64 value)
{
	for (uint32 i = 0; i < 8U; i++) {
		a->memory[address + i] = (uint8)(value >> (8U * i));
	}
}

/* The model and what is around it */

typedef struct {
	unsigned config;
	const AthrillDeviceModelOps *model;
	uint64 base;
	void *host;
	SdioIrq tells;
	void *whom;
	Around around;
	AthrillDeviceNode node;
} World;

static Around *around(void *context)
{
	part_touch();
	return &((World *)context)->around;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	const World *w = context;
	if (index == 0U) {
		*address = w->base;
		*size = w->config == BCM2712 ? 0x260U : 0x100U;
		return 0;
	}
	if (index == 1U && w->config == BCM2712) {
		*address = w->base + CONFIG;
		*size = 0x200U;
		return 0;
	}
	return -1;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	line->value = LINE;
	return index == 0U ? 0 : -1;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	part_touch();
	part_output(line.value == LINE ? 'i' : 'x', level != 0);
	return 0;
}

static sint32 memory_read(void *context, uint64 address, void *data, uint32 size) { return from_memory(around(context), address, data, size); }
static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size) { return to_memory(around(context), address, data, size); }
static sint32 card_command(void *context, uint32 index, uint32 argument, AthrillSdResponse *reply) { return card_does(around(context), index, argument, reply); }
static sint32 card_read(void *context, uint8 *data, uint32 size) { return from_card(around(context), data, size); }
static sint32 card_write(void *context, const uint8 *data, uint32 size) { return to_card(around(context), data, size); }

static sint32 card_done(void *context)
{
	(void)around(context);
	part_output('e', 0);
	return 0;
}

/* In the place of sdio_card.c */
const AthrillSdCardOps sdio_card_ops = {card_command, card_read, card_write, card_done};

void sdio_card_irq(SdioCard *card, SdioIrq tells, void *whom)
{
	World *w = (World *)(void *)card;
	w->tells = tells;
	w->whom = whom;
	tells(whom, w->around.dat1);
}

static sint32 get_card(void *context, const void **ops, void **card)
{
	static const AthrillSdCardOps card_ops = {card_command, card_read, card_write, card_done};
	*ops = ((World *)context)->config == SDIO ? &sdio_card_ops : &card_ops;
	*card = context;
	return ((World *)context)->config == EMPTY ? -1 : 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_reg = get_reg };
	static const AthrillDeviceTargetOps target = { .struct_size = sizeof(target), .irq_set = irq_set, .memory_read = memory_read, .memory_write = memory_write };
	static const AthrillDeviceResourceOps resources = { .struct_size = sizeof(resources), .get_interrupt = get_interrupt, .get_sd_card = get_card };
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->around.sdio = config == SDIO;
	w->model = config == BCM2712 ? &athrill_device_bcm2712_sdhci_model : &athrill_device_bcm2711_emmc2_model;
	w->base = config == BCM2712 ? BASE_2712 : BASE;
	w->around.memory_base = config == BCM2712 ? DMA_BASE : 0U;
	w->node = (AthrillDeviceNode){ .path = "/mmc", .ops = &node, .context = w,
		.matched_compatible = config == BCM2712 ? "brcm,bcm2712-sdhci" : "brcm,bcm2711-emmc2" };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (w->model->create(&create, &w->host) != 0 || w->model->connect(w->host, &connect) != 0 ||
	    w->model->reset(w->host) != 0) {
		part_fail("cannot create the controller");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	w->model->destroy(w->host);
	free(world);
}

/* The checker has one entry point for both saved types. */
static void fields(void *world, const AthrillStateIo *io)
{
	World *w = world;
	w->model->state->fields(w->host, io);
}

static void *instance(void *world) { return world; }
static void carry(void *from, void *to) { ((World *)to)->around = ((World *)from)->around; }

#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	const AthrillDeviceModelOps *model = w->model;
	uint64 value = 0;
	AthrillDeviceTickResult result = {0};
	w->around.blocks = 0;
	switch (e->op) {
	case TICK:
		if (model->tick(w->host, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_DEADLINE || !result.can_skip) {
			part_fail("a wrong tick");
		}
		return result.next_event_interval;
	case READ:
		return model->mmio->read(w->host, w->base + offset_of(e), size_of(e), &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->host, w->base + offset_of(e), size_of(e), e->b);
	case POKE:
		poke(&w->around, (uint32)e->a, e->b);
		return 0;
	case FAIL12:
		w->around.fail12 = e->a != 0U;
		return 0;
	case DAT1:
		w->around.dat1 = e->a != 0U;
		w->tells(w->whom, w->around.dat1);
		return 0;
	default:
		return (uint64)(int64_t)model->reset(w->host);
	}
}

/* F */

#define LINES(X) X(K01) X(K02) X(K03) X(K12) X(K04) X(K05) X(K06) X(K07) X(K08) X(K09) X(K10) X(K11) X(T01) X(T02) X(T03) X(T04) X(T05) X(T06) X(B01) X(B02) X(B03) \
	X(B04) X(B05) X(B06) X(B07) X(B08) X(P01) X(P02) X(P03) X(P04) X(P05) X(M01) X(M02) X(M03) X(S01) X(S02) X(S03) X(S04) X(A01) X(A02) X(A03) X(A04) \
	X(A05) X(A06) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) X(R01) X(R02) X(Z01) \
	X(M04) X(R03) X(R04) X(W09) X(Z02) X(I01) X(I02) X(D01) X(D02) X(D03) X(D04)
PART_LINES(LINES);

typedef struct {
	unsigned config, known;
	uint32 words[128];
	Around around;
	uint32 sdma, block, argument, command, response[4], control, clocks, status, enable, signal, auto_error, adma_error, adma;
	std_bool irq;
	struct {
		std_bool active, paused, asked;		/* asked: within one event, the card was asked for this block by the command */
		uint32 mode, index, argument, size, remaining, position, length;
		uint8 buffer[2048];
	} t;
} F;

static std_bool reading(const F *f) { return (f->t.mode & IN) != 0U; }
static std_bool by_dma(const F *f) { return (f->t.mode & BY_DMA) != 0U; }
static std_bool is_open(const F *f) { return (f->t.mode & MULTI) && !(f->t.mode & COUNT); }
static uint32 status_of(const F *f) { return f->status | (f->status & ERRORS ? ANY : 0U); }

static void line(F *f)
{
	if (f->config == SDIO) {
		L(I02);
		f->status &= ~(uint32)CARD_IRQ;
		if (f->around.dat1 && (f->enable & CARD_IRQ)) {
			f->status |= CARD_IRQ;
		}
	}
	std_bool on = (status_of(f) & f->signal) != 0U;
	if (on != f->irq) {
		f->irq = on;
		part_output('i', on);
	}
}

static void tell(F *f, uint32 bits)
{
	f->status |= bits & f->enable & ~(uint32)ANY;
	line(f);
}

static void drop(F *f) { f->t.active = f->t.paused = FALSE; }

static void fail(F *f, uint32 bits)
{
	L(T06);
	drop(f);
	tell(f, bits);
}

static void fail_adma(F *f, uint32 error)
{
	f->adma_error = error;
	fail(f, ADMA_FAIL);
}

static std_bool automatic(F *f, uint32 index, uint32 argument)
{
	AthrillSdResponse r;
	if (card_does(&f->around, index, argument, &r) != 0 || r.kind != ATHRILL_SD_RESPONSE_SHORT) {
		L(K10);
		f->auto_error |= 2U;
		tell(f, AUTO_FAIL);
		return FALSE;
	}
	if (index == 12U) {
		L(K11);
		f->response[3] = r.words[0];
	}
	return TRUE;
}

static std_bool open_block(F *f)
{
	if (f->config == SDIO) {
		return TRUE;
	}
	if (!f->t.asked) {
		AthrillSdResponse r;
		L(B01);
		if (card_does(&f->around, f->t.index, f->t.argument, &r) != 0 || r.data != (reading(f) ? ATHRILL_SD_DATA_READ : ATHRILL_SD_DATA_WRITE)) {
			part_fail("this card gives the same answer each time");
		}
	}
	f->t.asked = FALSE;
	if (reading(f)) {
		L(B02);
		if (from_card(&f->around, f->t.buffer, f->t.size) != 0) {
			L(B03);
			fail(f, NO_DATA);
			return FALSE;
		}
	}
	return TRUE;
}

static std_bool close_block(F *f)
{
	if (f->config == SDIO) {
		if (!reading(f) && f->t.remaining == 1U) {
			L(D04);
			if (to_card(&f->around, f->t.buffer, f->t.length) != 0) {
				fail(f, NO_DATA);
				return FALSE;
			}
			part_output('e', 0);
		}
	} else if (!reading(f)) {
		L(B04);
		if (to_card(&f->around, f->t.buffer, f->t.size) != 0) {
			L(B05);
			fail(f, NO_DATA);
			return FALSE;
		}
	}
	if (f->config != SDIO) {
		part_output('e', 0);
		f->t.argument++;
	}
	f->t.position = 0;
	if (!is_open(f)) {
		L(B06);
		f->t.remaining--;
		if (f->t.mode & COUNT) {
			f->block = (f->block & 0xffffU) | f->t.remaining << 16;
		}
	}
	return TRUE;
}

static std_bool at_end(const F *f) { return !is_open(f) && f->t.remaining == 0U; }

static void finish(F *f)
{
	L(B07);
	drop(f);
	if ((f->t.mode & (AUTO12 | AUTO23)) == AUTO12 && !automatic(f, 12, 0)) {
		return;
	}
	L(B08);
	tell(f, ENDED);
}

static void port(F *f)
{
	if (at_end(f)) {
		L(P01);
		finish(f);
	} else if (open_block(f)) {
		L(P02);
		tell(f, reading(f) ? CAN_READ : CAN_WRITE);
	}
}

static uint8 *block_bytes(F *f)
{
	return f->config == SDIO ? f->t.buffer + (f->t.length - f->t.remaining * f->t.size) : f->t.buffer;
}

static uint32 data_port(F *f, std_bool in, uint32 size, uint32 value)
{
	uint32 result = 0;
	if (!f->t.active || by_dma(f) || reading(f) != in) {
		return 0;
	}
	uint8 *buffer = block_bytes(f);
	for (uint32 i = 0; i < size && f->t.position < f->t.size; i++, f->t.position++) {
		if (in) {
			L(P03);
			result |= (uint32)buffer[f->t.position] << (8U * i);
		} else {
			L(P04);
			buffer[f->t.position] = (uint8)(value >> (8U * i));
		}
	}
	if (f->t.position == f->t.size) {
		L(P05);
		if (close_block(f)) {
			port(f);
		}
	}
	return result;
}

static std_bool window(const F *f, uint32 address, uint32 length, uint32 *to)
{
	if (f->config == BCM2712) {
		L(M04);
		*to = address;
		return (uint64)address + length <= 0x100000000ULL;
	}
	*to = address >= 0xc0000000U ? address - 0xc0000000U : address;
	return *to < 0x40000000U && (uint64)*to + length <= 0x40000000U;
}

static std_bool move(F *f, uint32 address, uint32 length)
{
	uint32 at, n;
	if (!window(f, address, length, &at)) {
		L(M01);
		fail_adma(f, 3);
		return FALSE;
	}
	for (; length != 0U; length -= n, at += n) {
		L(M02);
		uint8 *bytes = block_bytes(f) + f->t.position;
		n = f->t.size - f->t.position < length ? f->t.size - f->t.position : length;
		if (f->t.position == 0U && !open_block(f)) {
			return FALSE;
		}
		if ((reading(f) ? to_memory(&f->around, at, bytes, n) : from_memory(&f->around, at, bytes, n)) != 0) {
			L(M03);
			fail_adma(f, 3);
			return FALSE;
		}
		f->t.position += n;
		if (f->t.position == f->t.size && !close_block(f)) {
			return FALSE;
		}
	}
	return TRUE;
}

static uint32 left(const F *f) { return f->t.remaining * f->t.size - f->t.position; }

static void sdma(F *f)
{
	L(S01);
	uint32 boundary = 4096U << (f->block >> 12 & 7U), length = boundary - f->sdma % boundary;
	f->t.paused = FALSE;
	if (!is_open(f) && left(f) < length) {
		length = left(f);
	}
	if (!move(f, f->sdma, length)) {
		return;
	}
	L(S02);
	f->sdma += length;
	if (at_end(f)) {
		finish(f);
	} else {
		L(S03);
		f->t.paused = TRUE;
		tell(f, DMA_IRQ);
	}
}

static void adma(F *f)
{
	for (uint32 i = 0; i < 65536U; i++) {
		uint32 at, w[2];
		uint8 d[8];
		if (!window(f, f->adma, 8, &at) || from_memory(&f->around, at, d, 8) != 0 || !(d[0] & VALID)) {
			L(A01);
			fail_adma(f, 1);
			return;
		}
		w[0] = d[0] | (uint32)d[1] << 8 | (uint32)d[2] << 16 | (uint32)d[3] << 24;
		w[1] = d[4] | (uint32)d[5] << 8 | (uint32)d[6] << 16 | (uint32)d[7] << 24;
		L(A02);
		f->adma += 8U;
		if ((w[0] & LINK) == LINK) {
			f->adma = w[1];
		} else if ((w[0] & LINK) == MOVE) {
			uint32 length = w[0] >> 16 ? w[0] >> 16 : 65536U;
			L(A03);
			if (!is_open(f) && length > left(f)) {
				fail_adma(f, 7);
				return;
			}
			if (!move(f, w[1], length)) {
				return;
			}
		}
		if (w[0] & INT) {
			L(A04);
			tell(f, DMA_IRQ);
		}
		if (w[0] & END) {
			L(A05);
			if (at_end(f)) {
				finish(f);
			} else if (!is_open(f)) {
				fail_adma(f, 4);
			}
			return;
		}
	}
	L(A06);
	fail_adma(f, 1);
}

static std_bool begin_sdio(F *f)
{
	L(D01);
	if (is_open(f) || !f->t.remaining || f->t.size * f->t.remaining > 511U * 512U) {
		fail(f, NO_DATA);
		return FALSE;
	}
	L(D02);
	f->t.length = f->t.size * f->t.remaining;
	if (reading(f)) {
		L(D03);
		if (from_card(&f->around, f->t.buffer, f->t.length) != 0) {
			fail(f, NO_DATA);
			return FALSE;
		}
		part_output('e', 0);
	}
	return TRUE;
}

static void begin_transfer(F *f, uint32 index, uint32 direction)
{
	L(T01);
	f->t.mode = f->command & 0x3fU;
	f->t.index = index;
	f->t.argument = f->argument;
	f->t.size = f->block & 0xfffU;
	f->t.position = 0;
	f->t.paused = FALSE;
	f->t.active = f->t.asked = TRUE;
	L(T02);
	f->t.remaining = f->t.mode & COUNT ? f->block >> 16 : 1U;
	f->adma_error = 0;
	if (f->config != SDIO && f->t.remaining == 0U) {
		L(T03);
		drop(f);
		tell(f, ENDED);
	} else if (f->t.size == 0U || f->t.size > 2048U || direction != (reading(f) ? ATHRILL_SD_DATA_READ : ATHRILL_SD_DATA_WRITE)) {
		L(T04);
		fail(f, NO_DATA);
	} else {
		if (f->config == SDIO && !begin_sdio(f)) {
			return;
		}
		L(T05);
		if (!by_dma(f)) {
			port(f);
		} else if ((f->control >> 3 & 3U) == 2U) {
			adma(f);
		} else {
			sdma(f);
		}
	}
}

static void send(F *f)
{
	uint32 v = f->command, index = v >> 24 & 63U, kind = v >> 16 & 3U;
	AthrillSdResponse r;
	if (index == 12U && (v & ABORT) == ABORT) {
		L(K01);
		drop(f);
	}
	if (f->t.active) {
		L(K02);
		tell(f, WRONG);
		return;
	}
	if (f->config == EMPTY) {
		L(K03);
		tell(f, NO_ANSWER);
		return;
	}
	if (!(f->control & 0x100U) || !(f->clocks & 4U)) {
		L(K12);
		if (!(f->known & K12)) {
			return;
		}
	}
	if ((v & WITH_DATA) && (v & (AUTO12 | AUTO23)) == AUTO23) {
		L(K04);
		if (!automatic(f, 23, f->sdma)) {
			return;
		}
	}
	if (card_does(&f->around, index, f->argument, &r) != 0 || (kind != 0U && r.kind == ATHRILL_SD_RESPONSE_NONE)) {
		L(K05);
		tell(f, NO_ANSWER);
		return;
	}
	if ((kind == 1U && r.kind != ATHRILL_SD_RESPONSE_LONG) || (kind >= 2U && r.kind != ATHRILL_SD_RESPONSE_SHORT) || ((v & INDEX) && !r.has_index)) {
		L(K06);
		tell(f, WRONG);
		return;
	}
	if (kind != 0U) {
		L(K07);
		f->response[0] = r.words[0];
		for (uint32 i = 0; kind == 1U && i < 4U; i++) {	/* bits 127 to 8 */
			f->response[i] = r.words[3U - i] >> 8 | (i < 3U ? r.words[2U - i] << 24 : 0U);
		}
	}
	L(K08);
	tell(f, COMPLETE);
	if (v & WITH_DATA) {
		L(K09);
		begin_transfer(f, index, r.data);
	} else if (kind == 3U) {
		tell(f, ENDED);
	}
}

static void restart(F *f, uint32 which)
{
	if (which & 1U) {
		L(W03);
		f->sdma = f->block = f->argument = f->command = f->control = f->clocks = f->status = f->enable = f->signal = f->auto_error = f->adma_error = f->adma = 0;
		memset(f->response, 0, sizeof(f->response));
		drop(f);
	} else {
		if (which & 2U) {
			L(W04);
			f->status &= ~(uint32)COMPLETE;
		}
		if (which & 4U) {
			L(W05);
			drop(f);
			f->status &= ~(uint32)(ENDED | DMA_IRQ | CAN_WRITE | CAN_READ);
		}
	}
	line(f);
}

static void reset(F *f)
{
	L(Z01);
	restart(f, 1);
	if (f->config == BCM2712) {
		L(Z02);
		memset(f->words, 0, sizeof(f->words));
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	f->around.sdio = config == SDIO;
	f->around.memory_base = config == BCM2712 ? DMA_BASE : 0U;
	reset(f);
}

static uint32 *place(F *f, uint32 offset)
{
	switch (offset) {
	case SDMA: return &f->sdma;
	case BLOCK: return &f->block;
	case ARG: return &f->argument;
	case CMD: return &f->command;
	case CONTROL: return &f->control;
	case CLOCK: return &f->clocks;
	case STATUS: return &f->status;
	case ENABLE: return &f->enable;
	case SIGNAL: return &f->signal;
	case AUTO: return &f->auto_error;
	case ADMA_ERROR: return &f->adma_error;
	case ADMA: return &f->adma;
	default: return offset >= RSP && offset < DATA ? &f->response[(offset - RSP) / 4U] : NULL;
	}
}

static uint32 present(const F *f)
{
	uint32 v = 0x01f80000U | (f->config == EMPTY ? 0U : 0x00070000U);
	if (f->t.active) {
		v |= 6U | (reading(f) ? 0x200U : 0x100U) | (by_dma(f) ? 0U : reading(f) ? 0x800U : 0x400U);
	}
	return v;
}

static uint32 read(F *f, uint32 offset)
{
	const uint32 *at = place(f, offset);
	L(R01);
	switch (offset) {
	case PRESENT: return present(f);
	case STATUS: return status_of(f);
	case CLOCK: return f->clocks | (f->clocks & 1U) << 1;
	case 0x40: L(R02); return f->config == BCM2712 ? 0x05eac832U : 0x45ee6432U;
	case 0x44: return f->config == BCM2712 ? 0x80002570U : 0x0000a525U;
	case 0xfc: return 0x10020000U | (f->irq ? 1U : 0U);
	default: return at ? *at : 0U;
	}
}

static void write(F *f, uint32 offset, uint32 mask, uint32 v)
{
	uint32 *at = place(f, offset);
	switch (offset) {
	case SDMA: case BLOCK: case ARG: case CONTROL: case ADMA: case CMD: case ENABLE: case SIGNAL:
		L(W01);
		*at = (*at & ~mask) | v;
		if (offset == SDMA && f->t.active && f->t.paused) {
			L(S04);
			sdma(f);
		} else if (offset == CMD && (mask >> 24)) {
			send(f);
		} else {
			line(f);
		}
		break;
	case CLOCK:
		L(W02);
		f->clocks = ((f->clocks & ~mask) | v) & 0xfffffdU;
		restart(f, v >> 24);
		break;
	case STATUS: L(W06); f->status &= ~v; line(f); break;
	case AUTO: L(W07); f->auto_error = (((f->auto_error & ~mask) | v) & 0xffff0000U) | (f->auto_error & 0xffffU); break;
	case FORCE:
		L(W08);
		f->auto_error |= v & 0xffffU;
		tell(f, (v & ERRORS) | (v & 0xffffU ? AUTO_FAIL : 0U));
		break;
	default: break;
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint64 offset = offset_of(e);
	uint32 size = size_of(e), word = (uint32)offset & ~3U, shift = ((uint32)offset & 3U) * 8U;
	(void)clock;
	f->known = known;
	f->around.blocks = 0;
	switch (e->op) {
	case TICK: return ATHRILL_DEVICE_NO_EVENT;
	case RESET: reset(f); return 0;
	case POKE: poke(&f->around, (uint32)e->a, e->b); return 0;
	case FAIL12: f->around.fail12 = e->a != 0U; return 0;
	case DAT1:
		L(I01);
		f->around.dat1 = e->a != 0U;
		line(f);
		return 0;
	default: break;
	}
	if (f->config == BCM2712 && offset >= CONFIG && offset < CONFIG + sizeof(f->words)) {
		if (size != 4U || offset % 4U != 0U) {
			return UINT64_MAX;
		}
		uint32 *at = &f->words[(offset - CONFIG) / 4U];
		if (e->op == READ) {
			L(R04);
			return *at;
		}
		L(W09);
		*at = (uint32)e->b;
		return 0;
	}
	if (f->config == BCM2712 && offset >= 0x100U && offset < 0x260U) {
		L(R03);
		if ((size != 1U && size != 2U && size != 4U) || offset % size != 0U) {
			return UINT64_MAX;
		}
		return 0;
	}
	if ((size != 1U && size != 2U && size != 4U) || offset >= 0x100U || offset % size != 0U) {
		return UINT64_MAX;
	}
	uint32 mask = UINT32_MAX >> (32U - 8U * size);
	if (e->op == READ) {
		return word == DATA ? data_port(f, TRUE, size, 0) : read(f, word) >> shift & mask;
	}
	if (word == DATA) {
		(void)data_port(f, FALSE, size, (uint32)e->b);
	} else {
		write(f, word, mask << shift, ((uint32)e->b & mask) << shift);
	}
	return 0;
}

static void host_x(const F *f, PartX *to)
{
	const uint32 regs[] = {f->sdma, f->block, f->argument, f->command, f->response[0], f->response[1], f->response[2], f->response[3], f->control,
		f->clocks | (f->clocks & 1U) << 1, status_of(f), f->enable, f->signal, f->auto_error, f->adma_error, f->adma};
	for (size_t i = 0; i < PART_COUNT(regs); i++) {
		part_x(to, "reg", regs[i]);
	}
	if (f->config == SDIO) {
		part_x(to, "dat1", f->around.dat1);
	}
	part_x(to, "active", f->t.active);
	if (!f->t.active) {
		return;
	}
	part_x(to, "data.mode", f->t.mode);
	part_x(to, "data.index", f->t.index);
	part_x(to, "data.argument", f->t.argument);
	part_x(to, "data.size", f->t.size);
	part_x(to, "data.remaining", f->t.remaining);
	part_x(to, "data.sdma_paused", f->t.paused);
	part_x(to, "data.position", f->t.position);
	if (f->config == SDIO) {
		uint32 offset = f->t.length - left(f);
		part_x(to, "data.length", f->t.length);
		part_x_bytes(to, "sdio_buffer", f->t.buffer + (reading(f) ? offset : 0U), reading(f) ? left(f) : offset);
	} else if (!reading(f)) {
		part_x_bytes(to, "buffer", f->t.buffer, f->t.position);
	} else if (!by_dma(f) || f->t.position != 0U) {
		part_x_bytes(to, "buffer", f->t.buffer + f->t.position, f->t.size - f->t.position);
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	host_x(f, to);
	if (f->config == BCM2712) {
		for (uint32 i = 0U; i < PART_COUNT(f->words); i++) {
			part_x(to, "config", f->words[i]);
		}
	}
}

static uint64 due(const void *context) { (void)context; return PART_NO_CLOCK; }

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)clock;
	PART_CHECK(!part_value(saved, "active") || f->config != EMPTY, "C01");
	if (f->t.active) {
		PART_CHECK(!is_open(f) || part_value(saved, "data.remaining") == 1U, "C02");
		PART_CHECK(!part_value(saved, "data.sdma_paused") || by_dma(f), "C03");
		PART_CHECK(part_value(saved, "data.position") < part_value(saved, "data.size"), "C05");
	}
	uint32 allowed = 0x037f003bU | ANY | (f->config == SDIO ? CARD_IRQ : 0U);
	PART_CHECK((part_value(saved, "reg[10]") & ~(uint64)allowed) == 0U && (part_value(saved, "reg[9]") >> 24) == 0U, "C04");
	if (f->config == SDIO) {
		PART_CHECK(!(part_value(saved, "reg[10]") & CARD_IRQ) == !(part_value(saved, "dat1") && (f->enable & CARD_IRQ)), "C06");
		if (f->t.active) {
			PART_CHECK(part_value(saved, "data.length") == f->t.length, "C07");
		}
	}
}

/* An entry of the table at 0. Links go forward only: F07 has the circle. */
static PartEvent table_entry(PartRandom *random)
{
	static const uint32 kinds[] = {MOVE, MOVE, MOVE, MOVE | END, MOVE | END, MOVE | END | INT, END, INT, LINK};
	static const uint32 lengths[] = {4, 6, 8, 12, 16, 24, 32};
	static const uint32 targets[] = {0x100, 0x203, 0xc0000300U, 0x2ffa, 0x3ffffffcU, 0x50000000};
	uint32 place = part_random(random, 6), kind = PART_PICK(random, kinds), length = PART_PICK(random, lengths);
	uint32 target = targets[part_random(random, part_random(random, 8) ? 3 : 6)];
	if (kind == LINK) {
		target = 8U * (place + 1U + part_random(random, 2));
	}
	return (PartEvent){POKE, 8U * place, (kind | (part_random(random, 40) ? VALID : 0U)) | length << 16 | (uint64)target << 32};
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 plain[] = {DO(13) | SHORT | INDEX, DO(7) | SHORT_BUSY, DO(9) | LONG, DO(9) | SHORT, DO(13) | LONG, DO(5) | SHORT, DO(5) | SHORT | INDEX, DO(0),
		DO(0) | SHORT, DO(63) | SHORT, DO(12) | ABORT | SHORT_BUSY, DO(12) | ABORT | SHORT_BUSY, DO(13) | SHORT | WITH_DATA};
	static const uint32 modes[] = {0, COUNT, COUNT | MULTI, COUNT | MULTI | AUTO12, COUNT | MULTI | AUTO23, MULTI, MULTI | AUTO12, COUNT | MULTI};
	static const uint32 pieces[] = {4, 8, 6, 3, 16, 12, 1, 2048, 0, 0xfff}, sizes[] = {4, 4, 4, 2, 1};
	static const uint32 addresses[] = {0x0ff9, 0x0ffe, 0x1000, 0x1ff4, 0x1ffc, 0xc0000ffbU, 0x2ff8, 0x60000000, BROKEN_CARD};
	const F *f = context;
	uint32 what = part_random(random, 200), size = PART_PICK(random, sizes), value = part_random(random, 0x10000);
	value |= part_random(random, 0x10000) << 16;
	if (f->t.active && what < 100U) {
		if (f->t.paused) {
			return (PartEvent){WRITE, AT_SIZE(SDMA, 4), addresses[part_random(random, part_random(random, 6) ? 6 : 9)]};
		}
		if (!by_dma(f)) {
			std_bool in = part_random(random, 25) ? reading(f) : !reading(f);
			return (PartEvent){in ? READ : WRITE, AT_SIZE(DATA, size), value};
		}
		return (PartEvent){WRITE, AT_SIZE(CMD, 4), DO(12) | ABORT | SHORT_BUSY};
	}
	if (what < 45U) {
		std_bool in = part_random(random, 2) != 0U;
		uint32 v = PART_PICK(random, modes) | (in ? IN : 0U);
		v |= part_random(random, 5) < 3U ? BY_DMA : 0U;
		if (f->config == SDIO) {
			uint32 count = v & COUNT ? f->block >> 16 : 1U;
			if (count * (f->block & 0xfffU) > sizeof(f->t.buffer)) {
				return (PartEvent){WRITE, AT_SIZE(BLOCK, 4), 3U << 16 | 8U};
			}
			return (PartEvent){WRITE, AT_SIZE(CMD, 4), DO(53) | SHORT | INDEX | WITH_DATA | (v & ~(uint32)IN) |
				(f->argument >> 31 ? 0U : IN)};
		}
		return (PartEvent){WRITE, AT_SIZE(CMD, 4), DO((in ? 17U : 24U) + (v & MULTI ? 1U : 0U)) | SHORT | INDEX | WITH_DATA | (part_random(random, 25) ? v : v ^ IN)};
	}
	if (what < 60U) {
		return (PartEvent){WRITE, AT_SIZE(CMD, 4), PART_PICK(random, plain)};
	}
	if (what < 80U) {
		uint32 piece = pieces[part_random(random, part_random(random, 8) ? 7 : 10)], count = part_random(random, 30) ? 1U + part_random(random, 4) : 0U;
		return (PartEvent){WRITE, AT_SIZE(BLOCK, 4), piece | count << 16 | (part_random(random, 6) ? 0U : 1U << 12)};
	}
	if (what < 87U) {
		return (PartEvent){WRITE, AT_SIZE(ARG, 4), part_random(random, 4) ? value : BROKEN_CARD - part_random(random, 3)};
	}
	if (what < 97U) {
		return (PartEvent){WRITE, AT_SIZE(SDMA, 4), PART_PICK(random, addresses)};
	}
	if (what < 107U) {
		return (PartEvent){WRITE, AT_SIZE(ADMA, 4), part_random(random, 12) ? 8U * part_random(random, 4) : PART_PICK(random, addresses)};
	}
	if (what < 125U) {
		return table_entry(random);
	}
	if (what < 131U) {
		value = (value & 0xfffffee7U) | (part_random(random, 9) ? 0x100U : 0U);
		return (PartEvent){WRITE, AT_SIZE(CONTROL, 4), value | (part_random(random, 2) ? USE_ADMA2 : 0U)};
	}
	if (what < 146U) {
		return (PartEvent){WRITE, AT_SIZE(STATUS, 4), part_random(random, 2) ? value : 0xffffffffU};
	}
	if (what < 153U) {
		return (PartEvent){WRITE, AT_SIZE(ENABLE, 4), part_random(random, 3) ? 0xffffffffU : value};
	}
	if (what < 161U) {
		return (PartEvent){WRITE, AT_SIZE(SIGNAL, 4), value & value >> 8};
	}
	if (what < 166U) {
		value = (value & 0xfffff8U) | (part_random(random, 9) ? 5U : 1U);
		return (PartEvent){WRITE, AT_SIZE(CLOCK, 4), value | (part_random(random, 3) ? 0U : 1U << (24U + part_random(random, 3)))};
	}
	if (what < 174U) {
		uint32 at = 4U * part_random(random, 24);
		at += part_random(random, 4) / size * size;
		return (PartEvent){WRITE, AT_SIZE(at / 4U == DATA / 4U || at / 4U == CMD / 4U ? AUTO : at, size), value};
	}
	if (what < 176U) {
		if (f->config == SDIO) {
			return (PartEvent){DAT1, part_random(random, 2), 0};
		}
		return (PartEvent){FAIL12, part_random(random, 2), 0};
	}
	if (what < 197U) {
		uint32 at = 4U * part_random(random, 24);
		at += part_random(random, 20) ? 0U : 0xb1U;
		return (PartEvent){READ, AT_SIZE(at, part_random(random, 20) ? size : 8U), 0};
	}
	return (PartEvent){what < 198U ? RESET : TICK, 0, 0};
}

/* F01 to F14 and S01 to S10 of the document */
#define W(offset, value, outputs) {0, {WRITE, AT_SIZE(offset, 4), value}, 0, outputs}
#define WN(size, offset, value, outputs) {0, {WRITE, AT_SIZE(offset, size), value}, 0, outputs}
#define R(offset, result) {0, {READ, AT_SIZE(offset, 4), 0}, result, ""}
#define TAKE(size, result, outputs) {0, {READ, AT_SIZE(DATA, size), 0}, result, outputs}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 0}, -1, ""}
#define ENTRY(place, attributes, length, target) {0, {POKE, place, (attributes) | VALID | (uint64)(length) << 16 | (uint64)(target) << 32}, 0, ""}
#define ON W(CONTROL, 0x100, ""), W(CLOCK, 5, ""), W(ENABLE, 0xffffffff, "")
#define ON_ADMA W(CONTROL, 0x100 | USE_ADMA2, ""), W(CLOCK, 5, ""), W(ENABLE, 0xffffffff, "")
#define GET (SHORT | WITH_DATA | IN)
#define PUT (SHORT | WITH_DATA)
#define STOP W(CMD, DO(12) | ABORT | SHORT_BUSY, "c12 a0")
static const PartStep f01[] = {
	ON, W(ARG, 5, ""), W(CMD, DO(0), "c0 a5"), R(RSP, 0), R(STATUS, 1), W(STATUS, 1, ""), W(CMD, DO(13) | SHORT | INDEX, "c13 a5"), R(RSP, 0x10d),
	W(CMD, DO(9) | LONG, "c9 a5"), R(RSP, 0x0c0d0e0f), R(RSP + 4, 0x08090a0b), R(RSP + 8, 0x04050607), R(RSP + 12, 0x00010203), W(STATUS, 1, ""),
	W(CMD, DO(9) | SHORT, "c9 a5"), R(STATUS, ANY | WRONG), W(STATUS, WRONG, ""), W(CMD, DO(5) | SHORT | INDEX, "c5 a5"), R(STATUS, ANY | WRONG), W(STATUS, WRONG, ""),
	W(CMD, DO(0) | SHORT, "c0 a5"), R(STATUS, ANY | NO_ANSWER), W(STATUS, NO_ANSWER, ""), W(CMD, DO(63) | SHORT, "c63 a5"), R(STATUS, ANY | NO_ANSWER)
};
static const PartStep f01_empty[] = { ON, W(CMD, DO(13) | SHORT, ""), R(STATUS, ANY | NO_ANSWER), R(PRESENT, 0x01f80000) };
static const PartStep f02[] = {
	ON, W(BLOCK, 4, ""), W(CMD, DO(17) | GET, "c17 a0 r4"), W(STATUS, -1, ""), W(CMD, DO(13) | SHORT, ""), R(STATUS, ANY | WRONG), R(PRESENT, 0x01ff0a06),
	W(STATUS, -1, ""), W(CMD, DO(12) | ABORT | SHORT_BUSY, "c12 a0"), R(PRESENT, 0x01ff0000), R(STATUS, 3)
};
static const PartStep f03[] = {
	ON, W(BLOCK, 4, ""), W(CMD, DO(17) | GET, "c17 a0 r4"), R(STATUS, 0x21), TAKE(4, 0x03020100, "e0"), R(STATUS, 0x23), W(STATUS, -1, ""),
	W(BLOCK, 2 << 16 | 4, ""), W(CMD, DO(18) | GET | COUNT | MULTI, "c18 a0 r4"), TAKE(4, 0x07060504, "e0 c18 a1 r4"), R(BLOCK, 1 << 16 | 4), TAKE(4, 0x0b0a0908, "e0"),
	R(BLOCK, 4), R(STATUS, 0x23), W(STATUS, -1, ""), W(CMD, DO(18) | GET | MULTI, "c18 a0 r4"), TAKE(4, 0x0f0e0d0c, "e0 c18 a1 r4"), TAKE(4, 0x13121110, "e0 c18 a2 r4"),
	STOP, R(PRESENT, 0x01ff0000), W(STATUS, -1, ""), W(CMD, DO(18) | GET | MULTI | COUNT, "c18 a0"), R(STATUS, 3)
};
static const PartStep f04[] = {
	ON, W(BLOCK, 2 << 16 | 6, ""), W(CMD, DO(18) | GET | COUNT | MULTI, "c18 a0 r6"), TAKE(1, 0, ""), TAKE(2, 0x0201, ""), {0, {READ, AT_SIZE(DATA + 1, 1), 0}, 3, ""},
	TAKE(4, 0x0504, "e0 c18 a1 r6"), TAKE(4, 0x09080706, ""), TAKE(2, 0x0b0a, "e0"), TAKE(4, 0, ""), W(BLOCK, 3, ""), W(CMD, DO(24) | PUT, "c24 a0"),
	WN(2, DATA + 2, 0x0201, ""), W(DATA, 0x09080703, "w3 =1026 e0"), W(DATA, 5, "")
};
static const PartStep f05[] = {
	ON, W(CMD, DO(17) | GET, "c17 a0"), R(STATUS, ANY | NO_DATA | 1), W(BLOCK, 2049, ""), W(CMD, DO(17) | GET, "c17 a0"), W(BLOCK, 4, ""), W(CMD, DO(17) | PUT, "c17 a0"),
	W(CMD, DO(13) | GET, "c13 a0"), R(PRESENT, 0x01ff0000), W(BLOCK, 3 << 16 | 4, ""), W(ARG, BROKEN_CARD - 1, ""), W(STATUS, -1, ""),
	W(CMD, DO(25) | PUT | COUNT | MULTI, "c25 a2988"), W(DATA, 1, "w4 =29791 e0 c25 a2989"), W(DATA, 1, "w4 =29791"), R(STATUS, ANY | NO_DATA | CAN_WRITE | 1),
	R(BLOCK, 2 << 16 | 4), W(CMD, DO(18) | GET | COUNT | MULTI, "c18 a2988 r4"), TAKE(4, 0x03020100, "e0 c18 a2989 r4"), R(PRESENT, 0x01ff0000)
};
static const PartStep f06[] = {	/* 3 blocks from 255 bytes before a boundary */
	ON, W(SDMA, 0xf01, ""), W(BLOCK, 3 << 16 | 512, ""), W(CMD, DO(18) | GET | COUNT | MULTI | BY_DMA, "c18 a0 r512 m3841 =643221"), R(SDMA, 0x1000), R(STATUS, DMA_IRQ | 1),
	W(STATUS, -1, ""), {0, {WRITE, AT_SIZE(SDMA, 4), 0xc0002000}, 0, NULL}, R(SDMA, 0xc0002501), R(STATUS, ENDED), R(BLOCK, 512)
};
static const PartStep f07[] = {
	ON_ADMA, ENTRY(0, INT, 0, 0), ENTRY(8, LINK, 0, 0x20), ENTRY(0x20, MOVE, 6, 0x100), ENTRY(0x28, MOVE | END, 2, 0xc0000200), W(BLOCK, 2 << 16 | 4, ""),
	{0, {WRITE, AT_SIZE(CMD, 4), DO(18) | GET | COUNT | MULTI | BY_DMA}, 0, "c18 a0 r4 m256 =1026 e0 c18 a1 r4 m260 =129 m512 =193 e0"}, R(STATUS, DMA_IRQ | 3), R(ADMA, 0x30),
	W(STATUS, -1, ""), W(BLOCK, 4, ""), W(CMD, DO(17) | GET | BY_DMA, "c17 a0"), R(ADMA_ERROR, 1)
};
static const PartStep f07_errors[] = {
	ON_ADMA, W(BLOCK, 4, ""), W(CMD, DO(17) | GET | BY_DMA, "c17 a0"), R(ADMA_ERROR, 1), R(STATUS, ANY | ADMA_FAIL | 1), W(ADMA, 0x50000000, ""),
	W(CMD, DO(17) | GET | BY_DMA, "c17 a0"), R(ADMA_ERROR, 1), W(ADMA, 0, ""), ENTRY(0, MOVE | END, 5, 0x100), W(CMD, DO(17) | GET | BY_DMA, "c17 a0"), R(ADMA_ERROR, 7),
	W(ADMA, 0, ""), ENTRY(0, END, 0, 0), W(CMD, DO(17) | GET | BY_DMA, "c17 a0"), R(ADMA_ERROR, 4), W(ADMA, 0, ""), ENTRY(0, MOVE | END, 4, 0x3ffffffe),
	W(CMD, DO(17) | GET | BY_DMA, "c17 a0"), R(ADMA_ERROR, 3), W(ADMA, 0, ""), ENTRY(0, MOVE | END, 4, 0x2ffe), W(CMD, DO(17) | GET | BY_DMA, "c17 a0 r4"), R(ADMA_ERROR, 3),
	W(ADMA, 0, ""), ENTRY(0, LINK, 0, 0), W(CMD, DO(17) | GET | BY_DMA, "c17 a0"), R(ADMA_ERROR, 1), W(BLOCK, 2 << 16 | 4, ""),
	ENTRY(0, MOVE | END, 0, 0x100), W(CMD, DO(18) | GET | COUNT | BY_DMA | MULTI, "c18 a0"), R(ADMA_ERROR, 7)
};
static const PartStep f08[] = {
	ON, W(SDMA, 9, ""), W(BLOCK, 1 << 16 | 4, ""), W(CMD, DO(18) | GET | COUNT | MULTI | AUTO23, "c23 a9 c18 a0 r4"), STOP, W(BLOCK, 1 << 16 | 4, ""),
	W(CMD, DO(25) | PUT | COUNT | MULTI | AUTO12, "c25 a0"), W(DATA, 1, "w4 =29791 e0 c12 a0"), R(RSP + 12, 0x10c), R(AUTO, 0), W(STATUS, -1, ""),
	W(SDMA, BROKEN_CARD, ""), W(CMD, DO(18) | GET | AUTO23, "c23 a2989"), R(STATUS, ANY | AUTO_FAIL), R(AUTO, 2), {0, {FAIL12, 1, 0}, 0, ""},
	W(BLOCK, 1 << 16 | 4, ""), W(STATUS, -1, ""), W(CMD, DO(25) | PUT | COUNT | MULTI | AUTO12, "c25 a0"), W(DATA, 1, "w4 =29791 e0 c12 a0"), R(STATUS, ANY | AUTO_FAIL | CAN_WRITE | 1)
};
static const PartStep f09[] = {
	ON, W(SIGNAL, AUTO_FAIL, ""), W(FORCE, 0x00100004, "i1"), R(AUTO, 4), R(STATUS, ANY | AUTO_FAIL | NO_DATA), R(0xfc, 0x10020001), W(AUTO, 0x5555aaaa, ""), R(AUTO, 0x55550004),
	WN(1, STATUS + 3, 1, "i0"), R(STATUS, ANY | NO_DATA), WN(2, BLOCK + 2, 7, ""), WN(1, BLOCK, 9, ""), R(BLOCK, 7 << 16 | 9), {0, {READ, AT_SIZE(BLOCK + 2, 2), 0}, 7, ""},
	W(CMD, DO(13) | SHORT, "c13 a0"), WN(1, CLOCK + 3, 2, ""), R(STATUS, ANY | NO_DATA), R(CLOCK, 7), WN(1, CLOCK + 3, 7, ""), R(CLOCK, 0), R(ENABLE, 0), R(0x40, 0x45ee6432),
	R(0x44, 0xa525), R(0x48, 0), W(0x48, 1, ""), R(0x48, 0), BAD(READ, 1, 2), BAD(WRITE, 2, 4), BAD(READ, 0, 8), BAD(READ, 0x100, 4), BAD(WRITE, -4, 4)
};
static const PartStep f10[] = {
	W(CONTROL, 0x100, ""), W(CLOCK, 5, ""), W(CMD, DO(13) | SHORT, "c13 a0"), W(ENABLE, 1, ""), R(STATUS, 0), W(CMD, DO(13) | SHORT, "c13 a0"), R(STATUS, 1), W(SIGNAL, 1, "i1"),
	W(STATUS, 1, "i0")
};
static const PartStep f11[] = {
	ON, W(BLOCK, 4, ""), W(CMD, DO(17) | GET, "c17 a0 r4"), {0, {RESET, 0, 0}, 0, ""}, R(PRESENT, 0x01ff0000), R(STATUS, 0), TAKE(4, 0, ""), R(BLOCK, 0)
};
static const PartStep f12[] = {
	W(ENABLE, 0xffffffff, ""), W(CMD, DO(13) | SHORT, ""), W(CONTROL, 0x100, ""), W(CMD, DO(13) | SHORT, ""), W(CLOCK, 5, ""), W(CMD, DO(13) | SHORT, "c13 a0")
};
static const PartStep f13[] = {
	R(0x40, 0x05eac832U), R(0x44, 0x80002570U), R(0xfc, 0x10020000U),
	W(0x100, 1U, ""), R(0x100, 0U), WN(1, 0x25f, 0xffU, ""), R(0x25c, 0U),
	BAD(READ, 0x260, 4), BAD(WRITE, 0x101, 2), BAD(READ, CONFIG, 2), BAD(WRITE, CONFIG + 1, 4),
	BAD(READ, CONFIG + 0x200, 4), R(CONFIG, 0U), W(CONFIG, 0xc0000000U, ""),
	W(CONFIG + 0x44, 3U, ""), W(CONFIG + 0x1ac, 0x80000001U, ""), W(CONFIG + 0x1fc, 0xffffffffU, ""),
	W(CLOCK, RESET_ALL, ""), R(CONFIG, 0xc0000000U), R(CONFIG + 0x44, 3U),
	R(CONFIG + 0x1ac, 0x80000001U), R(CONFIG + 0x1fc, 0xffffffffU), R(PRESENT, 0x01ff0000U),
	{0, {RESET, 0, 0}, 0, ""}, R(CONFIG, 0U), R(CONFIG + 0x1fc, 0U)
};
static const PartStep f14[] = {
	ON_ADMA, W(CONFIG, 1U, ""), W(BLOCK, 4U, ""), ENTRY(0, MOVE | END, 4U, DMA_BASE + 0x100U),
	W(ADMA, DMA_BASE, ""), W(CMD, DO(17) | GET | BY_DMA, "c17 a0 r4 m1342177536 =1026 e0"),
	R(STATUS, 3U), R(ADMA, DMA_BASE + 8U), W(STATUS, -1, ""), W(ADMA, DMA_BASE, ""),
	ENTRY(0, MOVE | END, 4U, 0xfffffffeU), W(CMD, DO(17) | GET | BY_DMA, "c17 a0"),
	R(ADMA_ERROR, 3U), W(CONTROL, 0x100U, ""), W(SDMA, DMA_BASE + 0xffeU, ""),
	W(CMD, DO(17) | GET | BY_DMA, "c17 a0 r4 m1342181374 =129"), R(CONFIG, 1U),
	W(SDMA, DMA_BASE + 0x200U, "m1342177792 =193 e0"), R(SDMA, DMA_BASE + 0x202U)
};
static const PartStep s03[] = {	/* writing: the rest of a block comes from the new address */
	ON, {0, {POKE, 0x200, 0x0f0e0d0c0b0a0908}, 0, ""}, W(BLOCK, 1 << 16 | 6 | 1 << 12, ""), W(SDMA, 0x1ffe, ""), W(CMD, DO(25) | PUT | COUNT | MULTI | BY_DMA, "c25 a0"), R(PRESENT, 0x01ff0106), W(SDMA, 0x200, "w6 =247298 e0"), R(STATUS, ENDED | DMA_IRQ | 1)
};
static const PartStep s04[] = {	/* SDMA waits between two blocks */
	ON, W(ARG, 40, ""), W(SDMA, 0xffc, ""), W(BLOCK, 2 << 16 | 4, ""), W(CMD, DO(18) | GET | COUNT | MULTI | BY_DMA, "c18 a40 r4 m4092 =1026 e0"),
	W(ARG, 0, ""), W(SDMA, 0x100, "c18 a41 r4 m256 =124162 e0"), R(STATUS, ENDED | DMA_IRQ | 1)
};
static const PartStep s11[] = {
	ON, W(BLOCK, 3U << 16 | 4U, ""), W(ARG, 0x08000003U, ""),
	W(CMD, DO(53) | GET | COUNT | MULTI, "c53 a134217731 r12 e0"),
	TAKE(2, 0x0100, ""), TAKE(2, 0x0302, ""), R(BLOCK, 2U << 16 | 4U),
	TAKE(4, 0x07060504, ""), TAKE(4, 0x0b0a0908, ""), R(STATUS, COMPLETE | CAN_READ | ENDED)
};
static const PartStep s12[] = {
	ON, W(BLOCK, 3U << 16 | 4U, ""), W(ARG, 0x88000003U, ""),
	W(CMD, DO(53) | PUT | COUNT | MULTI, "c53 a2281701379"),
	W(DATA, 0x04030201, ""), WN(2, DATA, 0x0605, ""), WN(2, DATA, 0x0807, ""),
	W(DATA, 0x0c0b0a09, "w12 =584343 e0"), R(STATUS, COMPLETE | CAN_WRITE | ENDED)
};
static const PartStep s13[] = {
	ON, W(SIGNAL, CARD_IRQ, ""), {0, {DAT1, 1, 0}, 0, "i1"},
	W(STATUS, CARD_IRQ, ""), R(STATUS, CARD_IRQ), W(CLOCK, RESET_ALL, "i0"),
	W(ENABLE, CARD_IRQ, ""), R(STATUS, CARD_IRQ), {0, {DAT1, 0, 0}, 0, ""}, R(STATUS, 0)
};
static const PartStep f15[] = {
	ON, W(BLOCK, 3U << 16 | 4U, ""), W(ARG, 0x08000003U, ""),
	W(CMD, DO(53) | GET | MULTI, "c53 a134217731"), R(STATUS, COMPLETE | ANY | NO_DATA),
	W(STATUS, NO_DATA, ""), W(SDMA, 0xffc, ""),
	W(CMD, DO(53) | GET | MULTI | COUNT | BY_DMA, "c53 a134217731 r12 e0 m4092 =1026"),
	W(SDMA, 0x100, "m256 =124162 m260 =247298"), R(STATUS, COMPLETE | DMA_IRQ | ENDED)
};
static const PartScript scripts[] = {
	PART_SCRIPT("F01", WITH_CARD, f01), PART_SCRIPT("F01 empty", EMPTY, f01_empty), PART_SCRIPT("F02", WITH_CARD, f02), PART_SCRIPT("F03", WITH_CARD, f03),
	PART_SCRIPT("F04", WITH_CARD, f04), PART_SCRIPT("F05", WITH_CARD, f05), PART_SCRIPT("F06", WITH_CARD, f06), PART_SCRIPT("F07", WITH_CARD, f07),
	PART_SCRIPT("F07 errors", WITH_CARD, f07_errors), PART_SCRIPT("F08", WITH_CARD, f08), PART_SCRIPT("F09", WITH_CARD, f09), PART_SCRIPT("F10", WITH_CARD, f10),
	PART_SCRIPT("F11", WITH_CARD, f11), PART_SCRIPT("F12", WITH_CARD, f12),
	PART_SCRIPT("F13", BCM2712, f13), PART_SCRIPT("F14", BCM2712, f14),
	PART_SCRIPT("S03", WITH_CARD, s03), PART_SCRIPT("S04", WITH_CARD, s04),
	PART_SCRIPT("F15", SDIO, f15), PART_SCRIPT("S11", SDIO, s11), PART_SCRIPT("S12", SDIO, s12),
	PART_SCRIPT("S13", SDIO, s13)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(at01, f->t.active && !by_dma(f) && reading(f) && f->t.position && f->t.remaining > 1U)
AT(at02, f->t.active && !by_dma(f) && !reading(f) && f->t.position && f->t.argument != f->argument)
AT(at03r, f->t.active && f->t.paused && f->t.position && reading(f))
AT(at03w, f->t.active && f->t.paused && f->t.position && !reading(f))
AT(at04, f->t.active && f->t.paused && !f->t.position)
AT(at05, f->irq && (f->status & COMPLETE))
AT(at06, (f->status & COMPLETE) && !(f->signal & COMPLETE))
AT(at08, f->t.active && f->t.size != (f->block & 0xfffU) && f->t.position)
AT(at09, f->t.active && !reading(f) && (f->t.mode & (AUTO12 | AUTO23)) == AUTO12 && f->t.remaining == 1U)
AT(at10, f->t.active && reading(f) && is_open(f) && !by_dma(f) && f->t.argument != f->argument)
AT(at11, f->config == SDIO && f->t.active && reading(f) && f->t.position)
AT(at12, f->config == SDIO && f->t.active && !reading(f) && f->t.position && f->t.remaining < 3U)
AT(at13, f->config == SDIO && f->irq && f->around.dat1)
AT(at14, f->config == SDIO && f->t.active && !f->t.position && f->t.remaining == 2U)
static const PartMoment moments[] = {
	{"S01", at01}, {"S02", at02}, {"S03 read", at03r}, {"S03 write", at03w}, {"S04", at04}, {"S05", at05}, {"S06", at06}, {"S08", at08}, {"S09", at09}, {"S10", at10},
	{"S11", at11}, {"S12", at12}, {"S13", at13}, {"S14", at14}
};

static const PartKnown known[] = {{"K12", "#275"}};

static std_bool open_moves(const void *context) { return ((const F *)context)->t.active && is_open(context); }
static std_bool by_port(const void *context) { return ((const F *)context)->t.active && !by_dma(context); }
static std_bool moves(const void *context) { return ((const F *)context)->t.active; }
static std_bool empty(const void *context) { return ((const F *)context)->config == EMPTY; }
static std_bool always(const void *context) { (void)context; return TRUE; }
static std_bool card_high(const void *context) { return (((const F *)context)->status & CARD_IRQ) != 0U; }
static std_bool sdio_moves(const void *context) { return ((const F *)context)->config == SDIO && moves(context); }
static const PartBad bad[] = {
	{"C01", "active", 1, empty}, {"C02", "data.remaining", 2, open_moves}, {"C03", "data.sdma_paused", 1, by_port}, {"C04", "reg[10]", 1 << 30, always},
	{"C05", "data.position", 4096, moves}, {"C06", "dat1", 0, card_high}, {"C07", "data.length", 0, sdio_moves}
};

int main(int argc, char **argv)
{
	static const AthrillDeviceStateOps state = {
		ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "bcm2711-emmc2", 1, NULL, fields, NULL, NULL
	};
	static const uint32 waits[] = {0, 1};
	static const char *const each[] = {"reg", NULL};
	static const PartStep begin[] = {ON, W(BLOCK, 2 << 16 | 8, ""), W(SDMA, 0xffc, "")};
	const PartCheck check = {
		.name = "bcm2711-emmc2", .state = &state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x,
		.due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts,
		.script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each
	};
	return part_check_main(&check, argc, argv);
}
