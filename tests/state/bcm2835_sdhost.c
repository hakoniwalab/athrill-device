/* docs/design/state/bcm2835-sdhost.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "athrill_protocol_sd.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, RESET, SERVICE };
enum {
	CMD = 0, ARG = 4, TOUT = 8, CDIV = 12, RSP = 16, HSTS = 0x20, VDD = 0x30, EDM = 0x34, HCFG = 0x38, HBCT = 0x3c, DATA = 0x40,
	HBLC = 0x50, LAST = 0x54
};
enum { NEW = 0x8000, FAIL = 0x4000, BUSY = 0x800, QUIET = 0x400, PUT = 0x80, GET = 0x40 };
enum { BUSY_IRQ = 0x400, BLOCK_IRQ = 0x200, DATA_LATE = 0x80, NO_ANSWER = 0x40, HAS_DATA = 1 };
enum { ON_BUSY = 0x400, ON_BLOCK = 0x100, ON_DATA = 0x10, FORCE = 1 << 19, CLEAR = 1 << 21 };
enum { NONE = ATHRILL_SD_DATA_NONE, IN = ATHRILL_SD_DATA_READ, OUT = ATHRILL_SD_DATA_WRITE };
enum { WITH_DMA, EMPTY, NO_DMA, CONFIG_COUNT };
enum { MOST = 2048, BROKEN_CARD = 0xbad };
#define BASE 0x3f202000U

/* The card, the same for the code and for F: each byte that is read is the next number. */
typedef struct {
	uint32 argument;
	uint8 next;
} Card;

static AthrillSdResponse command(Card *card, uint32 index, uint32 argument)
{
	AthrillSdResponse reply = { .kind = ATHRILL_SD_RESPONSE_SHORT, .words = {0x100U + index, 0, 0, 0} };
	part_output('c', index);
	part_output('a', argument);
	card->argument = argument;
	if (index == 0U) {
		reply = (AthrillSdResponse){0};
	} else if (index == 9U) {
		reply = (AthrillSdResponse){ .kind = ATHRILL_SD_RESPONSE_LONG, .words = {1, 2, 3, 4} };
	} else if (index == 17U || index == 18U) {
		reply.data = ATHRILL_SD_DATA_READ;
	} else if (index == 24U || index == 25U) {
		reply.data = ATHRILL_SD_DATA_WRITE;
	}
	return reply;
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
		sum = sum * 31U + data[i];
	}
	part_output('w', size);
	part_output('=', sum);
	return card->argument == BROKEN_CARD ? -1 : 0;
}

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_bcm2835_sdhost_model;

typedef struct {
	unsigned config;
	void *host;
	uint64 size;
	Card card;
	uint32 service;		/* words that the DMA moves at once when it is asked */
	AthrillDeviceNode node;
	AthrillDeviceTargetOps target;
	AthrillDeviceResourceOps resources;
} World;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	*address = BASE;
	*size = ((World *)context)->size;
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
	line->value = 7;
	return index == 0U ? 0 : -1;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	part_touch();
	part_output(level ? 'i' : 'j', line.value);
	return 0;
}

static sint32 dma_request(void *context, const char *name, std_bool level)
{
	World *w = world_of(context);
	(void)name;
	part_output('d', level != 0);
	for (uint32 i = 0; level && i < w->service; i++) {
		uint64 value = 0;
		(void)model->mmio->read(w->host, BASE + DATA, 4, &value);
		part_output('v', value);
		(void)model->mmio->write(w->host, BASE + DATA, 4, 0x01020304U + i);
	}
	return 0;
}

static sint32 card_command(void *context, uint32 index, uint32 argument, AthrillSdResponse *reply)
{
	*reply = command(&world_of(context)->card, index, argument);
	return index == 63U ? -1 : 0;
}

static sint32 card_read(void *context, uint8 *data, uint32 size) { return from_card(&world_of(context)->card, data, size); }
static sint32 card_write(void *context, const uint8 *data, uint32 size) { return to_card(&world_of(context)->card, data, size); }

static sint32 card_done(void *context)
{
	(void)world_of(context);
	part_output('e', 0);
	return 0;
}

static sint32 get_card(void *context, const void **ops, void **card)
{
	static const AthrillSdCardOps functions = {card_command, card_read, card_write, card_done};
	*ops = &functions;
	*card = context;
	return ((World *)context)->config == EMPTY ? -1 : 0;
}

static World *create_world(unsigned config, uint64 size)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_reg = get_reg, .get_u32 = get_u32 };
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->size = size;
	w->node = (AthrillDeviceNode){ .path = "/mmc", .ops = &node, .context = w };
	w->target = (AthrillDeviceTargetOps){ .struct_size = sizeof(w->target), .irq_set = irq_set };
	w->resources = (AthrillDeviceResourceOps){
		.struct_size = sizeof(w->resources), .get_interrupt = get_interrupt, .get_sd_card = get_card, .dma_request = dma_request
	};
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = create_world(config, LAST);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&w->resources, w};
	(void)restoring;
	if (model->create(&create, &w->host) != 0 || model->connect(w->host, &connect) != 0 || model->reset(w->host) != 0) {
		part_fail("cannot create the controller");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->host);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->host; }

static void carry(void *from, void *to)
{
	((World *)to)->card = ((World *)from)->card;
	((World *)to)->service = ((World *)from)->service;
}

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0;
	AthrillDeviceTickResult result = {0};
	switch (e->op) {
	case TICK:
		if (model->tick(w->host, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_NONE || !result.can_skip) {
			part_fail("the tick does something");
		}
		return result.next_event_interval;
	case READ:
		return model->mmio->read(w->host, BASE + offset_of(e), size_of(e), &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->host, BASE + offset_of(e), size_of(e), e->b);
	case SERVICE:
		w->service = (uint32)e->a;
		return 0;
	default:
		return (uint64)(int64_t)model->reset(w->host);
	}
}

/* F */

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(C01) X(C02) X(C03) X(C04) \
	X(C05) X(C06) X(C07) X(S01) X(S02) X(S03) X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(I01) X(I02)
PART_LINES(LINES);

typedef struct {
	unsigned config;
	Card card;
	uint32 service, cmd, arg, tout, cdiv, rsp[4], hsts, vdd, edm, hcfg, hbct, hblc;
	uint32 direction, size, at;
	uint8 data[MOST];
	std_bool irq, asked;
} F;

static void moved(F *f);

/* The DMA works within the request. */
static void lines(F *f)
{
	std_bool data = f->direction != NONE;
	std_bool level = (f->hsts & (BUSY_IRQ | BLOCK_IRQ)) != 0U || (data && (f->hcfg & ON_DATA));
	if (level != f->irq) {
		L(I01);
		f->irq = level;
		part_output(level ? 'i' : 'j', 7);
	}
	if (f->config != NO_DMA && data != f->asked) {
		L(I02);
		f->asked = data;
		part_output('d', data);
		for (uint32 i = 0; data && i < f->service; i++) {
			uint32 value = 0, put = 0x01020304U + i;
			if (f->direction == IN) {
				memcpy(&value, f->data + f->at, 4);
				moved(f);
			}
			part_output('v', value);
			if (f->direction == OUT) {
				memcpy(f->data + f->at, &put, 4);
				moved(f);
			}
		}
	}
}

static void drop(F *f)
{
	f->direction = NONE;
	f->size = f->at = 0;
}

static void moved(F *f)
{
	L(D02);
	f->at += 4U;
	if (f->at % f->hbct == 0U) {
		L(D03);
		f->hblc--;
		f->hsts |= f->hcfg & ON_BLOCK ? BLOCK_IRQ : 0;
	}
	if (f->at == f->size) {
		std_bool fine = TRUE;
		if (f->direction == OUT) {
			L(D04);
			fine = to_card(&f->card, f->data, f->size) == 0;
			f->hsts |= fine ? 0 : DATA_LATE;
		}
		if (fine) {
			L(D05);
			part_output('e', 0);
		}
		L(D06);
		drop(f);
	}
	lines(f);
}

static void begin(F *f, uint32 direction)
{
	uint64 size = (uint64)f->hbct * f->hblc;
	if (size == 0U || f->hbct % 4U != 0U || size > UINT32_MAX) {
		L(S01);		/* the note itself is not looked at here */
		f->hsts |= DATA_LATE;
		return;
	}
	if (size > MOST) {
		part_fail("this test has no room for %u bytes", (unsigned)size);
	}
	memset(f->data, 0, sizeof(f->data));
	if (direction == IN && from_card(&f->card, f->data, (uint32)size) != 0) {
		L(S02);
		f->hsts |= DATA_LATE;
		return;
	}
	L(S03);
	f->direction = direction;
	f->size = (uint32)size;
}

static void send(F *f)
{
	AthrillSdResponse reply = {0};
	uint32 index = f->cmd & 63U;
	L(C01);
	drop(f);
	if (f->config != EMPTY) {
		L(C02);
		reply = command(&f->card, index, f->arg);
		if (index == 63U) {
			reply = (AthrillSdResponse){0};
		}
	}
	L(C03);
	memset(f->rsp, 0, sizeof(f->rsp));
	if (reply.kind == ATHRILL_SD_RESPONSE_SHORT) {
		f->rsp[0] = reply.words[0];
	} else if (reply.kind == ATHRILL_SD_RESPONSE_LONG) {
		L(C04);
		for (uint32 i = 0; i < 4U; i++) {
			f->rsp[i] = reply.words[3U - i];
		}
	}
	if (reply.kind == ATHRILL_SD_RESPONSE_NONE && !(f->cmd & QUIET)) {
		L(C05);
		f->cmd |= FAIL;
		f->hsts |= NO_ANSWER;
	} else if ((f->cmd & GET && reply.data == ATHRILL_SD_DATA_READ) || (f->cmd & PUT && reply.data == ATHRILL_SD_DATA_WRITE)) {
		L(C06);
		begin(f, reply.data);
	}
	if (f->cmd & BUSY && f->hcfg & ON_BUSY) {
		L(C07);
		f->hsts |= BUSY_IRQ;
	}
}

static uint64 read(F *f, uint32 offset)
{
	uint32 value = 0, left = f->direction == IN ? (f->size - f->at) / 4U : 0U;
	if (offset >= RSP && offset < HSTS) {
		L(Q01);
		return f->rsp[(offset - RSP) / 4U];
	}
	switch (offset) {
	case CMD: L(Q02); return f->cmd;
	case ARG: return f->arg;
	case TOUT: return f->tout;
	case CDIV: return f->cdiv;
	case VDD: return f->vdd;
	case HCFG: return f->hcfg;
	case HBCT: return f->hbct;
	case HBLC: return f->hblc;
	case HSTS: L(Q03); return f->hsts | (f->direction != NONE ? HAS_DATA : 0);
	case EDM: L(Q04); return f->edm | (left < 16U ? left : 16U) << 4 | (f->direction == IN ? 2U : f->direction == OUT ? 3U : 1U);
	case DATA:
		if (f->direction == IN) {
			L(D01);
			memcpy(&value, f->data + f->at, 4);
			moved(f);
		}
		return value;
	default: L(Q05); return 0;
	}
}

static void write(F *f, uint32 offset, uint32 value)
{
	if (offset == DATA) {
		if (f->direction == OUT) {
			L(D01);
			memcpy(f->data + f->at, &value, 4);
			moved(f);
		}
		return;
	}
	switch (offset) {
	case CMD:
		L(W01);
		f->cmd = value & ~(uint32)(NEW | FAIL);
		if (value & NEW) {
			send(f);
		}
		break;
	case ARG: L(W02); f->arg = value; break;
	case TOUT: f->tout = value; break;
	case HCFG: f->hcfg = value; break;
	case HBCT:
		f->hbct = value;
		if (value == 0U && f->direction != NONE) {
			L(W06);
			f->hsts |= DATA_LATE;
			drop(f);
		}
		break;
	case HBLC: f->hblc = value; break;
	case CDIV: L(W03); f->cdiv = value & 0x7ffU; break;
	case VDD: f->vdd = value & 1U; break;
	case HSTS: L(W04); f->hsts &= ~(value & 0x7f8U); break;
	case EDM:
		L(W05);
		f->edm = value & 0x7fe00U;
		if (value & (FORCE | CLEAR)) {
			drop(f);
		}
		break;
	default: break;
	}
	lines(f);
}

static void reset(F *f)
{
	F old = *f;
	L(Z01);
	memset(f, 0, sizeof(*f));
	f->config = old.config;
	f->card = old.card;
	f->service = old.service;
	f->irq = old.irq;
	f->asked = old.asked;
	lines(f);
}

static void start(void *context, unsigned config) { ((F *)context)->config = config; }

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint64 offset = offset_of(e);
	(void)clock;
	(void)known;
	switch (e->op) {
	case TICK:
		return UINT64_MAX;
	case RESET:
		reset(f);
		return 0;
	case SERVICE:
		f->service = (uint32)e->a;
		return 0;
	default:
		break;
	}
	if (size_of(e) != 4U || offset >= LAST || offset % 4U != 0U) {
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
	part_x(to, "irq_level", f->irq);
	part_x(to, "dma_level", f->asked);
	part_x(to, "cmd", f->cmd);
	part_x(to, "arg", f->arg);
	part_x(to, "tout", f->tout);
	part_x(to, "cdiv", f->cdiv);
	for (uint32 i = 0; i < 4U; i++) {
		part_x(to, "rsp", f->rsp[i]);
	}
	part_x(to, "hsts", f->hsts);
	part_x(to, "vdd", f->vdd);
	part_x(to, "edm", f->edm);
	part_x(to, "hcfg", f->hcfg);
	part_x(to, "hbct", f->hbct);
	part_x(to, "hblc", f->hblc);
	part_x(to, "direction", f->direction);
	part_x(to, "size", f->size);
	part_x(to, "position", f->at);
	if (f->direction == IN) {
		part_x_bytes(to, "data", f->data + f->at, f->size - f->at);
	} else if (f->direction == OUT) {
		part_x_bytes(to, "data", f->data, f->at);
	}
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 direction = part_value(saved, "direction"), size = part_value(saved, "size"), at = part_value(saved, "position");
	(void)clock;
	PART_CHECK(direction == NONE ? size == 0U && at == 0U : at < size && size % 4U == 0U && at % 4U == 0U, "C01");
	PART_CHECK(f->config == NO_DMA || (part_value(saved, "dma_level") != 0U) == (direction != NONE), "C02");
	PART_CHECK((part_value(saved, "irq_level") != 0U) == ((part_value(saved, "hsts") & (BUSY_IRQ | BLOCK_IRQ)) != 0U ||
		(direction != NONE && (part_value(saved, "hcfg") & ON_DATA) != 0U)), "C03");
	PART_CHECK(direction == NONE || part_value(saved, "hbct") != 0U, "C04");
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 commands[] = {17 | GET, 18 | GET, 18 | GET, 24 | PUT, 25 | PUT, 25 | PUT, 12 | BUSY, 13, 9, 0, 0 | QUIET, 63, 17, 24 | GET};
	static const uint32 plain[] = {TOUT, CDIV, VDD, 0x44, RSP}, sizes[] = {4, 4, 4, 4, 2, 8}, blocks[] = {4, 8, 12, 6, 16, 0};
	const F *f = context;
	uint32 what = part_random(random, 100);
	if (what < 20U) {
		uint32 command = PART_PICK(random, commands);
		return (PartEvent){WRITE, AT_SIZE(CMD, 4), command | (part_random(random, 9) ? NEW : 0U)};
	}
	if (what < 35U) {
		return f->direction == NONE || part_random(random, 4) == 0U ? (PartEvent){WRITE, AT_SIZE(HBCT, 4), PART_PICK(random, blocks)} : (PartEvent){READ, AT_SIZE(HBLC, 4), 0};
	}
	if (what < 42U) {
		return (PartEvent){WRITE, AT_SIZE(HBLC, 4), part_random(random, 5)};
	}
	if (what < 50U) {
		return (PartEvent){WRITE, AT_SIZE(HCFG, 4), part_random(random, 0x800)};
	}
	if (what < 80U) {
		uint32 op = part_random(random, 2) ? READ : WRITE;
		return (PartEvent){op, AT_SIZE(DATA, 4), part_random(random, 0x10000)};
	}
	if (what < 85U) {
		return (PartEvent){WRITE, AT_SIZE(HSTS, 4), part_random(random, 0x800)};
	}
	if (what < 90U) {
		uint32 offset = part_random(random, 3) ? PART_PICK(random, plain) : EDM;
		return (PartEvent){WRITE, AT_SIZE(offset, 4), part_random(random, 0x40000)};
	}
	if (what < 97U) {
		uint32 offset = 4U * part_random(random, 22);
		return (PartEvent){READ, AT_SIZE(offset, PART_PICK(random, sizes)), 0};
	}
	return (PartEvent){what == 97U ? RESET : what == 98U ? SERVICE : TICK, part_random(random, 4), 0};
}

/* What is said for F01 to F12 in the document */
#define W(offset, value, outputs) {0, {WRITE, AT_SIZE(offset, 4), value}, 0, outputs}
#define R(offset, result) {0, {READ, AT_SIZE(offset, 4), 0}, result, ""}
#define TAKE(result, outputs) {0, {READ, AT_SIZE(DATA, 4), 0}, result, outputs}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 0}, -1, ""}
#define SIZE(bytes, blocks) W(HBCT, bytes, ""), W(HBLC, blocks, "")
#define DO_RESET(outputs) {0, {RESET, 0, 0}, 0, outputs}
#define SERVES(n) {0, {SERVICE, n, 0}, 0, ""}

static const PartStep f01[] = {
	R(CMD, 0), R(HSTS, 0), R(EDM, 1), R(DATA, 0), W(DATA, 5, ""), W(ARG, 1, ""), W(TOUT, 2, ""), W(CDIV, 0xfff, ""), W(VDD, 3, ""),
	W(EDM, 0x7ffff, ""), W(HCFG, 0xffffffff, ""), W(HBCT, 6, ""), W(HBLC, 7, ""), W(RSP, 8, ""), W(0x44, 9, ""),
	R(ARG, 1), R(TOUT, 2), R(CDIV, 0x7ff), R(VDD, 1), R(EDM, 0x7fe01), R(HCFG, 0xffffffff), R(HBCT, 6), R(HBLC, 7), R(RSP, 0), R(0x44, 0),
	BAD(READ, CMD, 2), BAD(WRITE, CMD, 1), BAD(READ, 2, 4), BAD(READ, LAST, 4), BAD(WRITE, -4, 4), DO_RESET(""), R(ARG, 0), R(HCFG, 0),
	{0, {TICK, 0, 0}, -1, ""}
};
static const PartStep f02[] = {
	W(ARG, 5, ""), W(CMD, 13, ""), R(CMD, 13), W(CMD, NEW | 13, "c13 a5"), R(CMD, 13), R(RSP, 0x10d), R(RSP + 4, 0), W(CMD, NEW | FAIL | 9, "c9 a5"),
	R(CMD, 9), R(RSP, 4), R(RSP + 4, 3), R(RSP + 8, 2), R(RSP + 12, 1), W(CMD, NEW | QUIET, "c0 a5"), R(CMD, QUIET), R(HSTS, 0), R(RSP, 0)
};
static const PartStep f03[] = {
	W(CMD, NEW, "c0 a0"), R(CMD, FAIL), R(HSTS, NO_ANSWER), W(HSTS, NO_ANSWER, ""), R(HSTS, 0), W(CMD, NEW | 63, "c63 a0"), R(CMD, FAIL | 63)
};
static const PartStep f03_empty[] = {W(CMD, NEW | 13, ""), R(CMD, FAIL | 13), R(HSTS, NO_ANSWER), W(HSTS, 0x47, ""), R(HSTS, 0)};
static const PartStep f04[] = {
	SIZE(8, 2), W(CMD, NEW | GET | 18, "c18 a0 r16 d1"), R(HSTS, HAS_DATA), R(EDM, 4 << 4 | 2), TAKE(0x03020100, ""), TAKE(0x07060504, ""),
	R(HBLC, 1), R(EDM, 2 << 4 | 2), W(DATA, 1, ""), TAKE(0x0b0a0908, ""), TAKE(0x0f0e0d0c, "e0 d0"), R(HBLC, 0), R(HSTS, 0), R(DATA, 0)
};
static const PartStep f05[] = {
	SIZE(4, 2), W(HCFG, ON_BLOCK, ""), W(CMD, NEW | PUT | 25, "c25 a0 d1"), R(EDM, 3), R(DATA, 0), W(DATA, 1, "i7"), R(HSTS, BLOCK_IRQ | HAS_DATA),
	W(HSTS, BLOCK_IRQ, "j7"), W(DATA, 2, "w8 =1742869917 e0 i7 d0"), R(HBLC, 0), DO_RESET("j7")
};
static const PartStep f06[] = {
	SIZE(4, 1), W(HCFG, ON_DATA, ""), W(CMD, NEW | GET | 17, "c17 a0 r4 i7"), W(HCFG, 0, "j7"), W(HCFG, ON_DATA, "i7"), TAKE(0x03020100, "e0 j7"),
	W(HCFG, ON_BUSY, ""), W(CMD, NEW | BUSY | 12, "c12 a0 i7"), W(HSTS, BUSY_IRQ, "j7")
};
static const PartStep f07[] = {
	W(CMD, NEW | GET | 17, "c17 a0"), R(HSTS, DATA_LATE), W(HSTS, DATA_LATE, ""), SIZE(6, 2), W(CMD, NEW | PUT | 24, "c24 a0"), R(HSTS, DATA_LATE),
	SIZE(0x10000, 0x10000), W(CMD, NEW | GET | 18, "c18 a0"), R(EDM, 1), SIZE(4, 1), W(CMD, NEW | GET | 24, "c24 a0"), W(CMD, NEW | 17, "c17 a0"), R(EDM, 1)
};
static const PartStep f08[] = {
	W(ARG, BROKEN_CARD, ""), SIZE(4, 1), W(CMD, NEW | GET | 17, "c17 a2989 r4"), R(HSTS, DATA_LATE), W(HSTS, DATA_LATE, ""),
	W(CMD, NEW | PUT | 24, "c24 a2989 d1"), W(DATA, 3, "w4 =89373 d0"), R(HSTS, DATA_LATE)
};
static const PartStep f09[] = {
	SIZE(8, 2), W(CMD, NEW | GET | 18, "c18 a0 r16 d1"), TAKE(0x03020100, ""), W(CMD, NEW | 12, "c12 a0 d0"), R(HBLC, 2), R(EDM, 1),
	W(CMD, NEW | PUT | 25, "c25 a0 d1"), W(DATA, 1, ""), W(EDM, CLEAR | 0x200, "d0"), R(EDM, 0x201), W(CMD, NEW | GET | 18, "c18 a0 r16 d1"),
	W(EDM, FORCE, "d0"), W(CMD, NEW | GET | 18, "c18 a0 r16 d1"), DO_RESET("d0")
};
static const PartStep f10[] = {
	SERVES(3), SIZE(4, 2), W(CMD, NEW | GET | 18, "c18 a0 r8 d1 v50462976 e0 d0 v117835012 v0"), R(HSTS, 0),
	W(HBLC, 2, ""), W(CMD, NEW | PUT | 25, "c25 a0 d1 v0 v0 w8 =1102151515 e0 d0 v0"), SERVES(1), W(HBLC, 2, ""),
	W(CMD, NEW | PUT | 25, "c25 a0 d1 v0"), R(HBLC, 1), W(DATA, 9, "w8 =1102267733 e0 d0")
};
static const PartStep f11[] = {
	SIZE(4, 3), W(CMD, NEW | GET | 18, "c18 a0 r12 d1"), W(HBLC, 0, ""), TAKE(0x03020100, ""), R(HBLC, 0xffffffff), W(HBCT, 8, ""),
	TAKE(0x07060504, ""), R(HBLC, 0xfffffffe), TAKE(0x0b0a0908, "e0 d0"), R(HBLC, 0xfffffffe)
};
static const PartStep f12[] = {
	SIZE(512, 1), W(CMD, NEW | GET | 17, "c17 a0 r512 d1"), R(EDM, 16 << 4 | 2), TAKE(0x03020100, ""), TAKE(0x07060504, ""), R(EDM, 16 << 4 | 2)
};
static const PartStep f13[] = {
	SIZE(4, 2), W(CMD, NEW | GET | 18, "c18 a0 r8 d1"), W(HBCT, 0, "d0"), R(HSTS, DATA_LATE), R(DATA, 0), R(EDM, 1), R(HBCT, 0),
	W(HSTS, DATA_LATE, ""), W(HBCT, 4, ""), W(CMD, NEW | PUT | 25, "c25 a0 d1"), W(DATA, 1, ""), W(HBCT, 0, "d0"), W(DATA, 2, ""),
	R(HSTS, DATA_LATE), W(HSTS, DATA_LATE, ""), W(HBCT, 0, ""), R(HSTS, 0)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->direction == IN && f->at != 0U)
AT(s02, f->direction == OUT && f->at != 0U)
AT(s03, f->direction == OUT && f->at == 0U)
AT(s04, f->direction == NONE && last->op == WRITE && (f->cmd & FAIL))
AT(s05, f->irq && f->direction == NONE)
AT(s06, f->direction == IN && f->hbct == 8U && f->hblc > 3U)
static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}};

static std_bool moving(const void *context) { return ((const F *)context)->direction != NONE && ((const F *)context)->config == WITH_DMA; }
static std_bool still(const void *context) { return ((const F *)context)->direction == NONE && !((const F *)context)->irq; }
static const PartBad bad[] = {
	{"C01", "position", 2, moving}, {"C01", "size", 4, still}, {"C02", "dma_level", 0, moving}, {"C03", "irq_level", 1, still},
	{"C04", "hbct", 0, moving}
};

static const PartNeedless needless[] = {
	{"limit direction", "it is an enum: a number that is none of its values must not get into it"}
};

static void more(void)
{
	World *w = create_world(WITH_DMA, LAST - 1U);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	if (model->create(&create, &w->host) == 0) {
		part_fail("a short window is taken");
	}
	free(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1};
	static const char *const each[] = {"rsp", NULL};
	static const PartScript scripts[] = {
		PART_SCRIPT("F01", WITH_DMA, f01), PART_SCRIPT("F02", WITH_DMA, f02), PART_SCRIPT("F03", WITH_DMA, f03),
		PART_SCRIPT("F03 empty", EMPTY, f03_empty), PART_SCRIPT("F04", WITH_DMA, f04), PART_SCRIPT("F05", WITH_DMA, f05),
		PART_SCRIPT("F06", NO_DMA, f06), PART_SCRIPT("F07", WITH_DMA, f07), PART_SCRIPT("F08", WITH_DMA, f08), PART_SCRIPT("F09", WITH_DMA, f09),
		PART_SCRIPT("F10", WITH_DMA, f10), PART_SCRIPT("F11", WITH_DMA, f11), PART_SCRIPT("F12", WITH_DMA, f12), PART_SCRIPT("F13", WITH_DMA, f13)
	};
	const PartCheck check = {
		.name = "bcm2835-sdhost", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x,
		.due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad), .each = each,
		.needless = needless, .needless_count = PART_COUNT(needless),
		.more = more, .runs = 24
	};
	return part_check_main(&check, argc, argv);
}
