/* docs/design/state/bcm2835-sdhci.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "athrill_protocol_sd.h"
#include "sdio_card.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, RESET, SERVICE, DAT1 };
enum { BLOCK = 4, ARG = 8, CMD = 12, RSP = 16, DATA = 0x20, PRESENT = 0x24, CONTROL = 0x28, CLOCK = 0x2c, STATUS = 0x30, ENABLE = 0x34, SIGNAL = 0x38, CMD12 = 0x3c,
	CAPABLE = 0x40, VERSION = 0xfc };
/* CMD: with a DMA, from the card, with data, the index of the answer is looked at, and its kind */
enum { BY_DMA = 1, MANY = 2, IN = 16, LONG = 1 << 16, SHORT = 2 << 16, SHORT_BUSY = 3 << 16, INDEX = 1 << 20, WITH_DATA = 1 << 21 };
enum { CMD_BUSY = 1, DATA_BUSY = 2, WRITES = 1 << 8, READS = 1 << 9, CAN_WRITE = 1 << 10, CAN_READ = 1 << 11, AT_START = 0x01ff0000 };
enum { CMD_DONE = 1, DATA_DONE = 2, WRITE_IRQ = 16, READ_IRQ = 32, CARD_IRQ = 256, ERROR = 1 << 15, NO_ANSWER = 1 << 16, WRONG = 1 << 19, DATA_FAIL = 1 << 20,
	CMD_ERRORS = 0xf0000, DATA_ERRORS = 0x7f00000 };
enum { RESET_ALL = 1 << 24, RESET_CMD = 1 << 25, RESET_DATA = 1 << 26 };
enum { WITH_DMA, EMPTY, NO_DMA, CONFIG_COUNT };
enum { MOST = 4096, BROKEN_CARD = 0xbad, LINE = 7 };
#define BASE 0x3f300000U
#define DO(index) ((uint32)(index) << 24)
static const uint64 rates[CONFIG_COUNT] = {1000000, 1000000000, 9999};

/* The card, the same for the code and for F: each byte that is read is the next number. */
typedef struct {
	uint32 argument;
	uint8 next;
	std_bool dat1;
	SdioIrq tells;
	void *whom;
} Card;

static int card_does(Card *card, uint32 index, uint32 argument, AthrillSdResponse *to)
{
	AthrillSdResponse reply = { .kind = ATHRILL_SD_RESPONSE_SHORT, .has_index = TRUE, .words = {0x100U + index, 0, 0, 0} };
	part_output('c', index);
	part_output('a', argument);
	card->argument = argument;
	if (index == 0U) {
		reply = (AthrillSdResponse){0};
	} else if (index == 5U) {
		reply.has_index = FALSE;
	} else if (index == 9U) {
		reply = (AthrillSdResponse){ .kind = ATHRILL_SD_RESPONSE_LONG, .words = {1, 2, 3, 4} };
	} else if (index == 17U) {
		reply.data = ATHRILL_SD_DATA_READ;
	} else if (index == 24U) {
		reply.data = ATHRILL_SD_DATA_WRITE;
	}
	*to = reply;
	return index == 63U ? -1 : 0;
}

static sint32 from_card(Card *card, uint8 *data, uint32 size)
{
	part_output('r', size);
	for (uint32 i = 0; i < size && card->argument != BROKEN_CARD; i++) {
		data[i] = card->next++;
	}
	return card->argument == BROKEN_CARD ? -1 : 0;
}

static sint32 to_card(const Card *card, const uint8 *data, uint32 size)
{
	uint32 sum = 0;
	for (uint32 i = 0; i < size; i++) {
		sum = (sum * 31U + data[i]) % 1000003U;
	}
	part_output('w', size);
	part_output('=', sum);
	return card->argument == BROKEN_CARD ? -1 : 0;
}

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_bcm2835_sdhci_model;

typedef struct {
	unsigned config;
	void *host;
	uint64 clock;
	Card card;
	uint32 service;		/* words that the DMA moves at once when it is asked */
	AthrillDeviceNode node;
} World;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = BASE;
	*size = 0x100;
	return index == 0U ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	*value = 1;
	return ((World *)context)->config != NO_DMA && index == 0U && strcmp(name, "dmas") == 0 ? 0 : -1;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	line->value = LINE;
	return index == 0U ? 0 : -1;
}

static sint32 get_fixed_clock(void *context, uint32 index, uint64 *hz)
{
	(void)context;
	*hz = 200000000;
	return index == 0U ? 0 : -1;
}

static uint64 frequency(void *context) { return rates[((World *)context)->config]; }
static uint64 time_now(void *context) { return world_of(context)->clock; }
static void request_tick(void *context) { (void)context; part_wake(); }

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	part_touch();
	part_output(line.value == LINE ? 'i' : 'x', level);
	return 0;
}

static sint32 dma_request(void *context, const char *name, std_bool level)
{
	World *w = world_of(context);
	part_output(strcmp(name, "rx-tx") == 0 ? 'd' : 'x', level != 0);
	for (uint32 i = 0; level && i < w->service; i++) {
		uint64 value = 0;
		(void)model->mmio->read(w->host, BASE + DATA, 4, &value);
		part_output('v', value);
	}
	return 0;
}

static sint32 card_command(void *context, uint32 index, uint32 argument, AthrillSdResponse *reply)
{
	return card_does(&world_of(context)->card, index, argument, reply);
}

static sint32 card_read(void *context, uint8 *data, uint32 size) { return from_card(&world_of(context)->card, data, size); }
static sint32 card_write(void *context, const uint8 *data, uint32 size) { return to_card(&world_of(context)->card, data, size); }

static sint32 card_done(void *context)
{
	(void)world_of(context);
	part_output('e', 0);
	return 0;
}

/* In the place of sdio_card.c */
const AthrillSdCardOps sdio_card_ops = {card_command, card_read, card_write, card_done};
void sdio_card_irq(SdioCard *card, SdioIrq tells, void *whom)
{
	World *w = (World *)(void *)card;
	w->card.tells = tells;
	w->card.whom = whom;
	tells(whom, w->card.dat1);
}

static sint32 get_card(void *context, const void **ops, void **card)
{
	*ops = &sdio_card_ops;
	*card = context;
	return ((World *)context)->config == EMPTY ? -1 : 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_reg = get_reg, .get_u32 = get_u32 };
	static const AthrillDeviceTargetOps target = { .struct_size = sizeof(target), .irq_set = irq_set, .time_now = time_now, .time_frequency_hz = frequency };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .get_sd_card = get_card, .dma_request = dma_request,
		.get_fixed_clock = get_fixed_clock, .request_tick = request_tick
	};
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->node = (AthrillDeviceNode){ .path = "/mmcnr", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->host) != 0 || model->connect(w->host, &connect) != 0 || model->reset(w->host) != 0) {
		part_fail("cannot create the controller");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->host);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->host; }

static void carry(void *from, void *to)
{
	const World *old = from;
	World *w = to;
	w->card.argument = old->card.argument;
	w->card.next = old->card.next;
	w->card.dat1 = old->card.dat1;
	w->service = old->service;
}

#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0;
	AthrillDeviceTickResult result = {0};
	w->clock = clock;
	switch (e->op) {
	case TICK:
		if (model->tick(w->host, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_DEADLINE || !result.can_skip) {
			part_fail("a wrong tick");
		}
		return result.next_event_interval;
	case READ:
		return model->mmio->read(w->host, BASE + offset_of(e), size_of(e), &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->host, BASE + offset_of(e), size_of(e), e->b);
	case SERVICE:
		w->service = (uint32)e->a;
		return 0;
	case DAT1:
		w->card.dat1 = e->a != 0U;
		if (w->card.tells != NULL) {
			w->card.tells(w->card.whom, w->card.dat1);
		}
		return 0;
	default:
		return (uint64)(int64_t)model->reset(w->host);
	}
}

/* F */

#define LINES(X) X(Z01) X(Z02) X(Z03) X(Z04) X(A01) X(A02) X(I01) X(I02) X(I03) X(Q01) X(Q02) X(W01) X(W02) X(W03) X(W04) X(W05) X(C01) X(C02) X(C03) X(C04) \
	X(C05) X(C06) X(C07) X(S01) X(S02) X(S03) X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(U01) X(U02)
PART_LINES(LINES);

typedef struct {
	unsigned config;
	Card card;
	uint32 service, block, arg, cmd, rsp[4], present, control, clocks, status, enable, signal, cmd12;
	uint32 size, at, piece;
	std_bool line, asked, dat1, in, permit;
	uint64 late, clock;	/* late: 0 for never */
	uint8 data[MOST];
} F;

static void lines(F *f)
{
	L(I01);
	f->status &= ~(uint32)(CARD_IRQ | ERROR);
	f->status |= f->dat1 && (f->enable & CARD_IRQ) ? CARD_IRQ : 0U;
	f->status |= f->status & (CMD_ERRORS | DATA_ERRORS) ? ERROR : 0U;
	std_bool on = (f->status & f->signal) != 0U;
	if (on != f->line) {
		L(I02);
		f->line = on;
		part_output('i', on);
	}
}

static void tell(F *f, uint32 bits)
{
	L(I03);
	f->status |= bits & f->enable;
	lines(f);
}

static uint32 word(F *f, uint32 v, std_bool in);

static void ask(F *f, std_bool on)
{
	if (f->config != NO_DMA && f->asked != on) {
		f->asked = on;
		part_output('d', on);
		for (uint32 i = 0; on && i < f->service; i++) {
			part_output('v', word(f, 0, TRUE));
		}
	}
}

static void drop(F *f)
{
	ask(f, FALSE);
	f->size = f->at = 0;
	f->present &= ~(uint32)(DATA_BUSY | CAN_READ | CAN_WRITE | READS | WRITES);
}

static void fail(F *f)
{
	L(D06);
	drop(f);
	tell(f, DATA_FAIL);
}

static void next_block(F *f)
{
	L(D01);
	f->present |= f->in ? CAN_READ | READS : CAN_WRITE | WRITES;
	if (!(f->cmd & BY_DMA)) {
		tell(f, f->in ? READ_IRQ : WRITE_IRQ);
	}
}

static uint32 word(F *f, uint32 v, std_bool in)
{
	if (f->size == 0U || in != f->in) {
		L(D02);
		fail(f);
		return 0;
	}
	L(D03);
	uint32 end = f->cmd & BY_DMA ? f->size : (f->at / f->piece + 1U) * f->piece, left = end - f->at;
	for (uint32 i = 0; i < 4U && i < left; i++, f->at++) {
		if (in) {
			v |= (uint32)f->data[f->at] << (8U * i);
		} else {
			f->data[f->at] = (uint8)(v >> (8U * i));
		}
	}
	if (f->at == f->size) {
		L(D04);
		std_bool fine = f->permit && (in || to_card(&f->card, f->data, f->size) == 0);
		if (fine) {
			part_output('e', 0);
			drop(f);
			tell(f, DATA_DONE);
		} else {
			L(D05);
			fail(f);
		}
	} else if (f->at == end) {
		next_block(f);
	}
	return v;
}

static void begin(F *f, uint32 direction)
{
	uint32 count = f->cmd & MANY ? f->block >> 16 : 1U;
	f->piece = f->block & 0xfffU;
	f->in = (f->cmd & IN) != 0U;
	f->permit = TRUE;
	if (count == 0U || count > 512U || f->piece == 0U || f->piece > 2048U || direction != (f->in ? ATHRILL_SD_DATA_READ : ATHRILL_SD_DATA_WRITE)) {
		L(S01);
		fail(f);
		return;
	}
	if (count * f->piece > MOST) {
		part_fail("this test has no room for the bytes");
	}
	if (f->in && from_card(&f->card, f->data, count * f->piece) != 0) {
		L(S02);
		fail(f);
		return;
	}
	L(S03);
	f->size = count * f->piece;
	f->present |= DATA_BUSY;
	next_block(f);
	ask(f, TRUE);
}

static void send(F *f, uint32 v)
{
	AthrillSdResponse reply = {0};
	uint32 kind = v >> 16 & 3U, index = v >> 24 & 63U;
	if ((f->present & CMD_BUSY) || ((f->present & DATA_BUSY) && (v & WITH_DATA))) {
		L(C01);
		tell(f, WRONG);
		return;
	}
	L(C02);
	f->cmd = v;
	std_bool answers = f->config != EMPTY && card_does(&f->card, index, f->arg, &reply) == 0;
	if (!answers && kind != 0U) {
		L(C03);
		f->present |= CMD_BUSY;
		f->late = f->clock + rates[f->config] / 10000U + 1U;
		return;
	}
	if (answers) {
		f->permit = FALSE;	/* of a transfer that goes on */
		if ((kind == 1U && reply.kind != ATHRILL_SD_RESPONSE_LONG) || (kind >= 2U && reply.kind != ATHRILL_SD_RESPONSE_SHORT) ||
			((v & INDEX) && !reply.has_index)) {
			L(C04);
			tell(f, WRONG);
			return;
		}
		L(C05);
		memcpy(f->rsp, reply.words, sizeof(f->rsp));
		if (v & WITH_DATA) {
			if (reply.data == ATHRILL_SD_DATA_NONE) {
				L(C06);
				fail(f);
			} else {
				begin(f, reply.data);
			}
		} else if (kind == 3U) {
			L(C07);
			tell(f, DATA_DONE);
		}
	}
	tell(f, CMD_DONE);
}

static void restart(F *f, uint32 v)
{
	if (v & RESET_ALL) {
		L(Z02);
		f->block = f->arg = f->cmd = f->control = f->clocks = f->status = f->enable = f->signal = f->cmd12 = 0;
		memset(f->rsp, 0, sizeof(f->rsp));
		f->present = AT_START;
		v |= RESET_CMD | RESET_DATA;
	}
	if (v & RESET_CMD) {
		L(Z03);
		f->late = 0;
		f->present &= ~(uint32)CMD_BUSY;
		f->status &= ~(uint32)(CMD_DONE | CMD_ERRORS);
	}
	if (v & RESET_DATA) {
		L(Z04);
		drop(f);
		f->status &= ~(uint32)(DATA_DONE | READ_IRQ | WRITE_IRQ | DATA_ERRORS);
	}
	lines(f);
}

static void reset(F *f)
{
	L(Z01);
	restart(f, RESET_ALL);
	f->permit = FALSE;
	f->dat1 = FALSE;
	if (f->config != EMPTY) {
		f->dat1 = f->card.dat1;
		lines(f);
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	reset(f);
}

static uint64 read(F *f, uint32 offset)
{
	if (offset >= RSP && offset < DATA) {
		L(Q01);
		return f->rsp[(offset - RSP) / 4U];
	}
	switch (offset) {
	case DATA: return word(f, 0, TRUE);
	case BLOCK: return f->block;
	case ARG: return f->arg;
	case CMD: return f->cmd;
	case PRESENT: return f->present;
	case CONTROL: return f->control;
	case CLOCK: return f->clocks;
	case STATUS: return f->status;
	case ENABLE: return f->enable;
	case SIGNAL: return f->signal;
	case CMD12: return f->cmd12;
	case CAPABLE: return 0x0124c800;
	case VERSION: return 0x99020000;
	default: L(Q02); return 0;
	}
}

static void write(F *f, uint32 offset, uint32 v)
{
	switch (offset) {
	case DATA: word(f, v, FALSE); break;
	case CMD: send(f, v); break;
	case CLOCK:
		L(W01);
		restart(f, v);
		if (!(v & RESET_ALL)) {
			f->clocks = (v & 0xfffffdU) | (v & 1U) << 1;
		}
		break;
	case STATUS: L(W02); f->status &= ~v; lines(f); break;
	case ENABLE: L(W03); f->enable = v; lines(f); break;
	case SIGNAL: L(W03); f->signal = v; lines(f); break;
	case BLOCK: L(W04); f->block = v; break;
	case ARG: f->arg = v; break;
	case CONTROL: f->control = v; break;
	case CMD12: f->cmd12 = v; break;
	default: L(W05); tell(f, WRONG); break;
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint64 offset = offset_of(e);
	(void)known;
	f->clock = clock;
	switch (e->op) {
	case TICK:
		if (f->late && clock >= f->late) {
			L(U01);
			f->late = 0;
			f->present &= ~(uint32)CMD_BUSY;
			tell(f, NO_ANSWER);
		}
		L(U02);
		return f->late ? f->late - clock : ATHRILL_DEVICE_NO_EVENT;
	case RESET: reset(f); return 0;
	case SERVICE: f->service = (uint32)e->a; return 0;
	case DAT1:
		f->card.dat1 = e->a != 0U;
		if (f->config != EMPTY) {
			L(A02);
			f->dat1 = f->card.dat1;
			lines(f);
		}
		return 0;
	default: break;
	}
	if (size_of(e) != 4U || offset >= 0x100U || offset % 4U != 0U) {
		L(A01);
		return UINT64_MAX;
	}
	if (e->op == READ) {
		return read(f, (uint32)offset);
	}
	write(f, (uint32)offset, (uint32)e->b);
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	const uint32 before[] = {f->block, f->arg, f->cmd, f->rsp[0], f->rsp[1], f->rsp[2], f->rsp[3], f->present, f->control, f->clocks, f->status, f->enable,
		f->signal, f->cmd12};
	part_x(to, "level", f->line);
	part_x(to, "dat1", f->dat1);
	part_x(to, "dreq", f->asked);
	part_x(to, "deadline", f->late);
	for (size_t i = 0; i < PART_COUNT(before); i++) {
		part_x(to, "reg", before[i]);
	}
	part_x(to, "length", f->size);
	part_x(to, "position", f->at);
	if (f->size == 0U) {
		part_x_any(to, "block_size");
		part_x_any(to, "reading");
		return;
	}
	part_x(to, "block_size", f->piece);
	part_x(to, "reading", f->in);
	part_x_bytes(to, "buffer", f->in ? f->data + f->at : f->data, f->in ? f->size - f->at : f->at);
	part_x(to, "permit", f->permit);
}

static uint64 due(const void *context)
{
	const F *f = context;
	return f->late ? f->late : PART_NO_CLOCK;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 size = part_value(saved, "length"), at = part_value(saved, "position");
	uint32 present = f->present, status = f->status;
	PART_CHECK(size == 0U ? at == 0U : at < size && part_value(saved, "block_size") && size % part_value(saved, "block_size") == 0U, "C01");
	PART_CHECK((part_value(saved, "dreq") != 0U) == (size != 0U && f->config != NO_DMA), "C02");
	PART_CHECK((part_value(saved, "level") != 0U) == ((status & f->signal) != 0U), "C03");
	PART_CHECK(!(present & DATA_BUSY) == (size == 0U), "C04");
	PART_CHECK(!(present & CMD_BUSY) == (part_value(saved, "deadline") == 0U), "C05");
	PART_CHECK(part_value(saved, "deadline") <= clock + rates[f->config] / 10000U + 1U, "C06");
	PART_CHECK(!(status & CARD_IRQ) == !(part_value(saved, "dat1") && (f->enable & CARD_IRQ)), "C07");
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 commands[] = {DO(17) | SHORT | INDEX | WITH_DATA | IN, DO(17) | SHORT | INDEX | WITH_DATA | IN | MANY, DO(24) | SHORT | WITH_DATA | MANY,
		DO(24) | SHORT | WITH_DATA | MANY, DO(24) | SHORT | WITH_DATA | MANY | BY_DMA, DO(17) | SHORT | WITH_DATA | IN | MANY | BY_DMA, DO(13) | SHORT, DO(7) | SHORT_BUSY,
		DO(9) | LONG, DO(9) | SHORT, DO(5) | SHORT, DO(5) | SHORT | INDEX, DO(0), DO(63), DO(63) | SHORT, DO(17) | SHORT, DO(24) | SHORT, DO(13) | SHORT | WITH_DATA,
		DO(17) | SHORT | WITH_DATA};
	static const uint32 pieces[] = {4, 8, 6, 3, 1, 12, 0}, sizes[] = {4, 4, 4, 4, 4, 4, 2, 8};
	const F *f = context;
	uint32 what = part_random(random, 200), value = part_random(random, 0x10000);
	value |= part_random(random, 0x10000) << 16;
	if (what < 40U) {
		uint32 command = PART_PICK(random, commands);
		if (f->size && part_random(random, 6)) {
			return (PartEvent){f->in ? READ : WRITE, AT_SIZE(DATA, 4), value};
		}
		return (PartEvent){WRITE, AT_SIZE(CMD, 4), command};
	}
	if (what < 55U) {
		uint32 piece = PART_PICK(random, pieces), count = part_random(random, 5);
		return (PartEvent){WRITE, AT_SIZE(BLOCK, 4), piece | count << 16};
	}
	if (what < 60U) {
		return (PartEvent){WRITE, AT_SIZE(ARG, 4), part_random(random, 5) ? value : BROKEN_CARD};
	}
	if (what < 125U) {
		std_bool in = part_random(random, 25) ? f->in : !f->in;
		return f->size || part_random(random, 20) == 0U ? (PartEvent){in ? READ : WRITE, AT_SIZE(DATA, 4), value} : (PartEvent){READ, AT_SIZE(PRESENT, 4), 0};
	}
	if (what < 140U) {
		return (PartEvent){WRITE, AT_SIZE(STATUS, 4), part_random(random, 2) ? value : 0xffffffffU};
	}
	if (what < 150U) {
		return (PartEvent){WRITE, AT_SIZE(ENABLE, 4), part_random(random, 3) ? 0xffffffffU : value};
	}
	if (what < 160U) {
		return (PartEvent){WRITE, AT_SIZE(SIGNAL, 4), value & value >> 8};
	}
	if (what < 164U) {
		return (PartEvent){WRITE, AT_SIZE(CLOCK, 4), (value & 0xffffffU) | (part_random(random, 3) ? 0U : 1U << (24U + part_random(random, 3)))};
	}
	if (what < 168U) {
		return (PartEvent){WRITE, AT_SIZE(part_random(random, 2) ? CONTROL : part_random(random, 3) ? CMD12 : 0x50, 4), value};
	}
	if (what < 175U) {
		return (PartEvent){DAT1, part_random(random, 2), 0};
	}
	if (what < 195U) {
		uint32 at = 4U * part_random(random, 18);
		at += part_random(random, 40) ? 0U : 1U;
		return (PartEvent){READ, AT_SIZE(at, PART_PICK(random, sizes)), 0};
	}
	return (PartEvent){what < 196U ? RESET : what < 198U ? SERVICE : TICK, part_random(random, 4), 0};
}

/* F01 to F09 of the document */
#define W(offset, value, outputs) {0, {WRITE, AT_SIZE(offset, 4), value}, 0, outputs}
#define R(offset, result) {0, {READ, AT_SIZE(offset, 4), 0}, result, ""}
#define TAKE(result, outputs) {0, {READ, AT_SIZE(DATA, 4), 0}, result, outputs}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 0}, -1, ""}
#define ALL_ON W(ENABLE, 0xffffffff, "")
static const PartStep f01[] = {
	R(0, 0), R(PRESENT, AT_START), R(CAPABLE, 0x0124c800), R(VERSION, 0x99020000), W(CONTROL, 0x302, ""), R(CONTROL, 0x302), W(CLOCK, 0xfe0001, ""), R(CLOCK, 0xfe0003), W(CMD12, 5, ""),
	R(CMD12, 5), BAD(READ, 0, 2), BAD(WRITE, 2, 4), BAD(READ, 0x100, 4), BAD(WRITE, -4, 4), ALL_ON, W(SIGNAL, WRONG, ""), W(0x40, 1, "i1"), R(STATUS, ERROR | WRONG),
	W(STATUS, WRONG, "i0"), R(STATUS, 0), W(CLOCK, RESET_ALL, ""), R(CONTROL, 0), R(ENABLE, 0)
};
static const PartStep f02[] = {	/* commands and their answers */
	ALL_ON, W(ARG, 5, ""), W(CMD, DO(13) | SHORT | INDEX, "c13 a5"), R(RSP, 0x10d), R(STATUS, 1), W(STATUS, 1, ""), W(CMD, DO(9) | LONG, "c9 a5"), R(RSP + 12, 4), W(CMD, DO(7) | SHORT_BUSY, "c7 a5"),
	R(STATUS, 3), W(STATUS, 3, ""), W(CMD, DO(9) | SHORT, "c9 a5"), R(STATUS, ERROR | WRONG), R(RSP, 0x107), W(STATUS, WRONG, ""), W(CMD, DO(5) | SHORT | INDEX, "c5 a5"),
	R(STATUS, ERROR | WRONG), W(CMD, DO(0), "c0 a5"), R(RSP, 0)
};
static const PartStep f03[] = {	/* nobody answers */
	ALL_ON, W(SIGNAL, NO_ANSWER, ""), W(CMD, DO(13) | SHORT, ""), R(PRESENT, AT_START | 1), W(CMD, DO(13) | SHORT, ""), R(STATUS, ERROR | WRONG), {0, {TICK, 0, 0}, 100001, ""},
	{100000, {TICK, 0, 0}, 1, ""}, {1, {TICK, 0, 0}, -1, "i1"}, R(PRESENT, AT_START), W(STATUS, NO_ANSWER | WRONG, "i0"), W(CMD, DO(13) | SHORT, ""), W(CLOCK, RESET_CMD, ""),
	R(PRESENT, AT_START), {0, {TICK, 0, 0}, -1, ""}, W(CMD, DO(13), ""), R(STATUS, 1), {0, {DAT1, 1, 0}, 0, ""}, R(STATUS, 1)
};
static const PartStep f04[] = {	/* two blocks from the card, by the processor */
	ALL_ON, W(BLOCK, 2 << 16 | 6, ""), W(CMD, DO(17) | SHORT | WITH_DATA | IN | MANY, "c17 a0 r12"), R(STATUS, 0x21), R(PRESENT, AT_START | CAN_READ | READS | 2), W(STATUS, 0x21, ""),
	TAKE(0x03020100, ""), TAKE(0x0504, ""), R(STATUS, READ_IRQ), TAKE(0x09080706, ""), TAKE(0x0b0a, "e0"), R(PRESENT, AT_START), R(STATUS, DATA_DONE | READ_IRQ)
};
static const PartStep f05[] = {	/* to the card, by the DMA */
	ALL_ON, W(BLOCK, 2 << 16 | 6, ""), W(CMD, DO(24) | SHORT | WITH_DATA | MANY | BY_DMA, "c24 a0 d1"), R(STATUS, 1), W(DATA, 0x03020100, ""), W(CMD, DO(24) | SHORT | WITH_DATA, ""),
	R(STATUS, ERROR | WRONG | 1), W(DATA, 0x07060504, ""), W(DATA, 0x0b0a0908, "w12 =341431 e0 d0"), R(STATUS, ERROR | WRONG | 3)
};
static const PartStep f06[] = {	/* the DMA takes its words within the request */
	ALL_ON, {0, {SERVICE, 2, 0}, 0, ""}, W(BLOCK, 8, ""), W(CMD, DO(17) | SHORT | WITH_DATA | IN | BY_DMA, "c17 a0 r8 d1 v50462976 e0 d0 v117835012"), R(STATUS, 3)
};
static const PartStep f07[] = {	/* wrong data */
	ALL_ON, W(CMD, DO(17) | SHORT | WITH_DATA | IN, "c17 a0"), R(STATUS, ERROR | DATA_FAIL | 1), W(CLOCK, RESET_DATA, ""), R(STATUS, 1), W(BLOCK, 513U << 16 | 1, ""),
	W(CMD, DO(17) | SHORT | WITH_DATA | IN | MANY, "c17 a0"), W(BLOCK, 0xfff, ""), W(CMD, DO(17) | SHORT | WITH_DATA | IN, "c17 a0"), W(BLOCK, 4, ""),
	W(CMD, DO(17) | SHORT | WITH_DATA, "c17 a0"), W(CMD, DO(13) | SHORT | WITH_DATA, "c13 a0"), TAKE(0, ""), W(DATA, 0, ""), W(ARG, BROKEN_CARD, ""),
	W(CMD, DO(17) | SHORT | WITH_DATA | IN, "c17 a2989 r4"), W(CLOCK, RESET_DATA, ""), W(CMD, DO(24) | SHORT | WITH_DATA, "c24 a2989 d1"), W(DATA, 3, "w4 =89373 d0"),
	R(STATUS, ERROR | DATA_FAIL | WRITE_IRQ | 1)
};
static const PartStep f08[] = {	/* another command while data are under way ends their permission */
	ALL_ON, W(BLOCK, 4, ""), W(CMD, DO(24) | SHORT | WITH_DATA, "c24 a0"), W(CMD, DO(13) | SHORT, "c13 a0"), W(DATA, 1, ""), R(STATUS, ERROR | DATA_FAIL | WRITE_IRQ | 1),
	W(CMD, DO(17) | SHORT | WITH_DATA | IN, "c17 a0 r4"), W(CMD, DO(17) | SHORT, "c17 a0"), TAKE(0x03020100, "")
};
static const PartStep f09[] = {	/* the card's own interrupt */
	ALL_ON, {0, {DAT1, 1, 0}, 0, ""}, R(STATUS, CARD_IRQ), W(SIGNAL, CARD_IRQ, "i1"), W(STATUS, CARD_IRQ, ""), R(STATUS, CARD_IRQ), W(ENABLE, 0, "i0"), W(ENABLE, CARD_IRQ, "i1"),
	{0, {RESET, 0, 0}, 0, "i0"}, W(ENABLE, CARD_IRQ, ""), R(STATUS, CARD_IRQ), {0, {DAT1, 0, 0}, 0, ""}, R(STATUS, 0)
};
static const PartScript scripts[] = {
	PART_SCRIPT("F01", WITH_DMA, f01), PART_SCRIPT("F02", WITH_DMA, f02), PART_SCRIPT("F03", EMPTY, f03), PART_SCRIPT("F04", NO_DMA, f04), PART_SCRIPT("F05", WITH_DMA, f05),
	PART_SCRIPT("F06", WITH_DMA, f06), PART_SCRIPT("F07", WITH_DMA, f07), PART_SCRIPT("F08", NO_DMA, f08), PART_SCRIPT("F09", WITH_DMA, f09)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->size && f->in && f->at)
AT(s02, f->size && !f->in && f->at)
AT(s03, f->late && t > 1U && t < f->late)
AT(s04, f->size && !f->permit)
AT(s05, f->line && f->dat1)
AT(s06, f->size && (f->cmd & BY_DMA) && f->at)
static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}};

static std_bool moving(const void *context) { return ((const F *)context)->size != 0U && ((const F *)context)->config == WITH_DMA; }
static std_bool still(const void *context) { return ((const F *)context)->size == 0U; }
static std_bool quiet(const void *context) { return !((const F *)context)->line; }
static std_bool idle(const void *context) { return !((const F *)context)->late; }
static std_bool waiting(const void *context) { return ((const F *)context)->late != 0U; }
static std_bool asks(const void *context) { return (((const F *)context)->status & CARD_IRQ) != 0U; }
static const PartBad bad[] = {
	{"C01", "position", 4096, moving}, {"C02", "dreq", 0, moving}, {"C03", "level", 1, quiet}, {"C04", "length", 4, still}, {"C05", "deadline", 1, idle},
	{"C06", "deadline", UINT64_MAX, waiting}, {"C07", "dat1", 0, asks}
};

static const PartNeedless needless[] = {
	{"refuse an impossible SDHCI transfer", "without it the transfer is left out, as the function returns there"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 20, 60};
	static const char *const each[] = {"reg", NULL};
	static const PartStep begin[] = {ALL_ON, W(BLOCK, 2 << 16 | 8, "")};
	const PartCheck check = {
		.name = "bcm2835-sdhci", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x,
		.due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts,
		.script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad),
		.each = each, .needless = needless, .needless_count = PART_COUNT(needless)
	};
	return part_check_main(&check, argc, argv);
}
