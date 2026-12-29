/* am1808-mmc.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "am1808_mmc.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, BYTE, HALF, READ_BYTE, READ_HALF, RESET, SOFTWARE, SERVICE, PIN, CCS, SHIFTER, REFILL32 };
enum { N1 = 1, N2 = 2, N3 = 4, N4 = 8, N5 = 16 };
enum {
	CTL, CLK, ST0, ST1, IM, TOR, TOD, BLEN, NBLK, NBLC, DRR, DXR, CMD, ARG, RSP01, RSP23, RSP45, RSP67, DRSP,
	CIDX = 20, IOCTL = 25, IOST, IOEN, ISTAT, FCTL
};
enum {
	DATRST = 1, CMDRST = 2, WIDTH4 = 4, WIDTH8 = 0x100, PERMDR = 0x200, PERMDX = 0x400, CLKEN = 0x100, DIV4 = 0x200,
	DATDNE = 1, BSYDNE = 2, RSPDNE = 4, TOUTRD = 8, TOUTRS = 16, DXRDY = 0x200, DRRDY = 0x400, TRNDNE = 0x1000,
	READY = DXRDY | DRRDY, BSYEXP = 0x100, SHORT = 0x200, LONG = 0x400, DTRW = 0x800, STRMTP = 0x1000, WDATX = 0x2000,
	INITCK = 0x4000, DCLR = 0x8000, DMA = 0x10000, FIFORST = 1, FIFODIR = 2, FIFOLEV = 4, RDWTRQ = 1, RWS = 2
};
enum { NORMAL, STUB, NO_IMAGE, THIRD, FIFTH, ABSENT };
enum { OFF, ONE, BURST, FULL };

typedef struct {
	uint64 mmc_hz, machine_hz;
	unsigned config;
} P;

static P parameters(unsigned config)
{
	return (P){config == THIRD ? 3 : config == FIFTH ? 5 : 1, config == THIRD ? 2 : 1, config};
}

/* The SD card. A small image with a byte pattern, and the two registers used by ACMD. */
typedef struct {
	uint8 image[2048], reg[64];
	unsigned state, pos, count, service;
	uint64 offset;
	std_bool app, multi;
} Card;

static void start_card(Card *card)
{
	card->state = 4;
	for (unsigned i = 0; i < sizeof(card->image); i++) {
		card->image[i] = (uint8)i;
	}
}

static AthrillSdResponse command(Card *card, unsigned config, unsigned index, uint32 arg)
{
	part_output('c', index);
	part_output('a', arg);
	AthrillSdResponse reply = {0};
	if (config == NO_IMAGE) {
		return reply;
	}
	std_bool app = card->app;
	card->app = FALSE;
	reply.kind = ATHRILL_SD_RESPONSE_SHORT;
	reply.has_index = TRUE;
	reply.words[0] = (card->state << 9) | 0x100;
	if (app && index == 41) {
		reply.words[0] = 0xc0ff8000;
		reply.has_index = FALSE;
		if (!card->state) {
			card->state = 1;
		}
	} else if (app && (index == 51 || index == 13)) {
		memset(card->reg, 0, sizeof(card->reg));
		card->reg[0] = index == 51 ? 2 : 0x80;
		card->reg[1] = index == 51 ? 0x35 : 0;
		card->pos = 0;
		card->count = index == 51 ? 8 : 64;
		card->multi = FALSE;
		card->state = 5;
		reply.data = ATHRILL_SD_DATA_READ;
	} else {
		switch (index) {
		case 0:
			card->state = 0;
			return (AthrillSdResponse){0};
		case 2:
			card->state = 2;
			reply.kind = ATHRILL_SD_RESPONSE_LONG;
			reply.has_index = FALSE;
			if (config == STUB) {
				reply.words[0] = 0x00112233;
				reply.words[1] = 0x44556677;
				reply.words[2] = 0x8899aabb;
				reply.words[3] = 0xccddeeff;
			} else {
				reply.words[0] = 0x00415441;
				reply.words[1] = 0x5448524c;
				reply.words[2] = 0x10000000;
				reply.words[3] = 0x0101ab01;
			}
			break;
		case 3:
			reply.words[0] |= 0x12340000;
			card->state = 3;
			break;
		case 7:
			if (arg >> 16 != 0x1234) {
				card->state = 3;
				return (AthrillSdResponse){0};
			}
			card->state = 4;
			break;
		case 8: reply.words[0] = arg & 0xfff; break;
		case 12: card->state = 4; break;
		case 13: break;
		case 17: case 18: case 24: case 25:
			card->multi = index == 18 || index == 25;
			card->offset = (uint64)arg * 512;
			card->count = 0;
			card->state = index < 24 ? 5 : 6;
			reply.data = index < 24 ? ATHRILL_SD_DATA_READ : ATHRILL_SD_DATA_WRITE;
			break;
		case 55:
			card->app = TRUE;
			reply.words[0] |= 0x20;
			break;
		default: return (AthrillSdResponse){0};
		}
	}
	return reply;
}

static void read_card(Card *card, uint8 *data, unsigned n)
{
	part_output('r', n);
	if (card->count) {
		unsigned take = n < card->count ? n : card->count;
		memcpy(data, card->reg + card->pos, take);
		memset(data + take, 0, n - take);
		card->pos += take;
		card->count -= take;
	} else {
		for (unsigned i = 0; i < n; i++) {
			data[i] = card->offset < sizeof(card->image) ? card->image[card->offset] : 0;
			card->offset++;
		}
	}
}

static void write_card(Card *card, const uint8 *data, unsigned n)
{
	part_output('w', n);
	for (unsigned i = 0; i < n; i++) {
		if (card->offset < sizeof(card->image)) {
			card->image[card->offset] = data[i];
		}
		card->offset++;
		part_output('b', data[i]);
	}
}

static void done(Card *card)
{
	part_output('d', 1);
	if (!card->multi) {
		card->state = 4;
	}
}

static unsigned size_of(unsigned op)
{
	return op == BYTE || op == READ_BYTE ? 1 : op == HALF || op == READ_HALF ? 2 : 4;
}

/* The host and what is around it */

static std_bool testing_omissions;

typedef struct {
	P p;
	void *host;
	AthrillDeviceNode node;
	uint64 clock;
	Card card;
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_am1808_mmc_model;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static uint64 now(void *context) { return world_of(context)->clock; }
static uint64 frequency(void *context) { return world_of(context)->p.machine_hz; }

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	part_touch();
	(void)context;
	if (index) {
		return -1;
	}
	*address = 0x01c40000;
	*size = 0x1000;
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	World *w = world_of(context);
	if (index || strcmp(name, "clock-frequency")) {
		return -1;
	}
	*value = (uint32)w->p.mmc_hz;
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	part_touch();
	(void)context;
	(void)name;
	if (index > 1) {
		return -1;
	}
	line->value = index;
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	part_output(line.value ? 's' : 'i', level != 0);
	return 0;
}

static sint32 card_command(void *context, uint32 index, uint32 arg, AthrillSdResponse *reply)
{
	World *w = world_of(context);
	*reply = command(&w->card, w->p.config, index, arg);
	return 0;
}

static sint32 card_read(void *context, uint8 *data, uint32 n)
{
	read_card(&world_of(context)->card, data, n);
	return 0;
}

static sint32 card_write(void *context, const uint8 *data, uint32 n)
{
	write_card(&world_of(context)->card, data, n);
	return 0;
}

static sint32 card_done(void *context)
{
	done(&world_of(context)->card);
	return 0;
}

static sint32 get_card(void *context, const void **ops, void **instance)
{
	static const AthrillSdCardOps card = {card_command, card_read, card_write, card_done};
	if (world_of(context)->p.config == ABSENT) {
		return -1;
	}
	*ops = &card;
	*instance = context;
	return 0;
}

static uint64 port(World *w, const PartEvent *e)
{
	uint64 address = 0x01c40000 + e->a, value = 0;
	/* N6, hakoniwalab/athrill-device#286. During a burst the model lets the program use the FIFO in the other
	 * direction. The burst then goes past the FIFO's end. No event of the normal runs does that, but events that
	 * follow broken values can. */
	const Mmc *m = w->host;
	if (m->data.phase == PAYLOAD && e->a / 4U >= DRR && e->a / 4U <= DXR &&
			m->writing != ((m->registers[FCTL] & FIFODIR) != 0)) {
		return 0;
	}
	unsigned size = size_of(e->op);
	if (e->op == READ || e->op == READ_BYTE || e->op == READ_HALF) {
		return model->mmio->read(w->host, address, size, &value) ? (uint64)-1 : value;
	}
	return (uint64)(int64_t)model->mmio->write(w->host, address, size, e->b);
}

static sint32 dma_request(void *context, const char *name, std_bool high)
{
	World *w = world_of(context);
	std_bool tx = name[0] == 't';
	part_output(tx ? 't' : 'x', high != 0);
	if (high && w->card.service) {
		unsigned words = w->card.service == ONE ? 1 : w->card.service == FULL ? 16 : 8;
		for (unsigned i = 0; i < words; i++) {
			uint64 v = port(w, &(PartEvent){tx ? WRITE : READ, 4 * (tx ? DXR : DRR), 0x04030201});
			if (!tx) {
				part_output('v', v);
			}
		}
	}
	return 0;
}

static void request_tick(void *context)
{
	(void)context;
	part_wake();
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = now, .time_frequency_hz = frequency, .irq_set = irq_set
	};
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = get_reg, .get_u32 = get_u32
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .get_sd_card = get_card,
		.dma_request = dma_request, .request_tick = request_tick
	};
	(void)restoring;
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	w->p = parameters(config);
	start_card(&w->card);
	w->node = (AthrillDeviceNode){ .path = "/mmc", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->host) || model->connect(w->host, &connect) || model->reset(w->host)) {
		part_fail("the model does not start");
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
	World *a = from, *b = to;
	b->card = a->card;
	b->clock = a->clock;
}

static uint64 apply(void *world, const PartEvent *e, uint64 T)
{
	World *w = world;
	w->clock = T;
	/* T3 can drop the FIFO count even with a timed write in flight. */
	const Mmc *m = w->host;
	if (testing_omissions && m->data.phase == PAYLOAD) {
		PART_CHECK(m->chunk && m->chunk <= m->remaining && m->chunk <= (m->writing ? m->used : 64 - m->used), "C04");
	}
	switch (e->op) {
	case TICK: {
		AthrillDeviceTickResult result = {0};
		model->tick(w->host, T, &result);
		PART_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE, "T03");
		return result.next_event_interval;
	}
	case RESET: return (uint64)(int64_t)model->reset(w->host);
	case SOFTWARE: case PIN: case CCS: case SHIFTER: return 0;
	case REFILL32:
		for (unsigned i = 0; i < 8; i++) {
			if (port(w, &(PartEvent){WRITE, 4 * DXR, e->b})) {
				return (uint64)-1;
			}
		}
		return 0;
	case SERVICE: w->card.service = (unsigned)e->a; return 0;
	default: return port(w, e);
	}
}

/* F, line by line */

#define LINES(X) X(I01) X(I02) X(I03) X(G01) X(G02) X(G03) X(G04) X(G05) X(G06) X(G07) X(G08) X(G09) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(T01) X(T02) X(T03) \
	X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) X(R07) X(R08) \
	X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07) X(V08) X(V09) X(V10) X(V11) X(V12) X(V13) X(V14) X(V15) X(V16) X(V17) \
	X(K01) X(K02) X(K03) X(K04) X(K05) X(K06) X(K07) X(K08) X(K09) X(K10) X(K11) X(K12) X(K13) X(K14) X(K15) X(K16) \
	X(B01) X(B02) X(B03) X(B04) X(B05) X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(D07) X(D08) X(D09) X(D10) \
	X(L01) X(L02) X(L03) X(L04) X(L05) X(L06) X(L07) X(L08) X(L09) X(Z01) X(Z02) X(Z03)
PART_LINES(LINES);

typedef struct {
	P p;
	Card card;
	unsigned known;
	uint32 r[30], sent_arg;
	AthrillSdResponse answer;
	Deadline c, d;
	uint64 T, stopped;
	uint8 fifo[64];
	unsigned used, requested, length, left, chunk;
	std_bool writing, endless, dma, waiting, irq, active, repeat, fresh;
} F;

static unsigned min(unsigned a, unsigned b) { return a < b ? a : b; }
static unsigned level(const F *f) { return f->r[FCTL] & FIFOLEV ? 64 : 32; }
static unsigned width(const F *f) { return f->r[CTL] & WIDTH8 ? 8 : f->r[CTL] & WIDTH4 ? 4 : 1; }
static unsigned access(const F *f) { return 4 - (f->r[FCTL] >> 3); }
static std_bool more(const F *f) { return f->endless || f->r[NBLC] > 1; }
static std_bool running(const F *f) { return (f->r[CLK] & CLKEN) != 0; }

static void irq(F *f)
{
	std_bool level_now = (f->r[ST0] & f->r[IM]) != 0;
	if (!(f->known & N3) && level_now != f->irq) {
		L(I01);
		part_output('i', level_now);
	}
	f->irq = level_now;
}

static void set_flags(F *f, uint32 bits)
{
	uint32 fresh = bits & ~f->r[ST0];
	f->r[ST0] |= bits;
	if ((f->known & N3) && (fresh & f->r[IM])) {
		L(I01);
		part_output('i', 1);
		part_output('i', 0);
	}
	irq(f);
}

static void schedule(F *f, Deadline *path, Phase phase, uint64 t, unsigned n)
{
	unsigned div = (f->r[CLK] & DIV4 ? 4 : 2) * ((f->r[CLK] & 255) + 1);
	L(W01);
	if (!running(f)) {
		t = f->stopped;
	}
	if (path->phase == IDLE && path->due != t) {
		path->rest = f->p.mmc_hz - 1;
	}
	L(W02);
	uint64 parts = n * div * f->p.machine_hz + path->rest;
	path->due = t + parts / f->p.mmc_hz;
	path->rest = parts % f->p.mmc_hz;
	L(W03);
	path->phase = phase;
}

static void arm(F *f, uint64 t)
{
	L(W04);
	if (!f->left || f->d.phase != IDLE || f->waiting || (f->r[FCTL] & FIFORST)) {
		return;
	}
	unsigned burst = min(f->left, level(f));
	if (burst > (f->writing ? f->used : 64 - f->used)) {
		L(W05);
		return;
	}
	L(W06);
	f->chunk = burst;
	schedule(f, &f->d, PAYLOAD, t, 8 * burst / width(f) + (f->left == f->length));
}

static uint32 receive(F *f, unsigned size);
static void transmit(F *f, unsigned size, uint32 value);

static void pulse(F *f)
{
	L(G04);
	if (f->active) {
		f->repeat = TRUE;
		return;
	}
	f->active = TRUE;
	do {
		L(G05);
		f->repeat = FALSE;
		char line = f->writing ? 't' : 'x';
		part_output(line, 1);
		if (f->card.service) {
			unsigned words = f->card.service == ONE ? 1 : f->card.service == FULL ? 16 : 8;
			for (unsigned i = 0; i < words; i++) {
				if (f->writing) {
					f->r[DXR] = 0x04030201;
					transmit(f, 4, f->r[DXR]);
				} else {
					part_output('v', receive(f, 4));
				}
			}
		}
		part_output(line, 0);
	} while (f->repeat);
	f->active = FALSE;
}

static void request(F *f, unsigned n)
{
	L(G01);
	if (f->requested || !n) {
		return;
	}
	L(G02);
	f->requested = n;
	set_flags(f, f->writing ? DXRDY : DRRDY);
	if (f->dma) {
		L(G03);
		pulse(f);
	}
}

static void ask(F *f)
{
	L(G06);
	unsigned need = f->left + (more(f) ? f->length : 0);
	if (need > f->used && f->used < level(f)) {
		request(f, min(level(f), need - f->used));
	}
}

static void service(F *f, unsigned n)
{
	L(G07);
	f->requested -= min(f->requested, n);
}

static void stop(F *f)
{
	L(L09);
	f->left = 0;
	f->d.phase = IDLE;
	f->waiting = f->dma = FALSE;
}

static void clear_fifo(F *f)
{
	L(V17);
	f->used = f->requested = 0;
	f->r[ST0] &= ~READY;
}

static void reset_data(F *f)
{
	stop(f);
	clear_fifo(f);
	f->r[ST0] &= ~(DATDNE | TRNDNE | TOUTRD | BSYDNE | 0x60);
	f->r[ST0] |= DXRDY;
	f->r[NBLC] = 0xffff;
	f->r[DRR] = f->r[DXR] = f->r[DRSP] = 0;
}

static void reset(F *f)
{
	L(Z01);
	memset(f->r, 0, sizeof(f->r));
	f->r[CLK] = 255;
	f->r[BLEN] = 512;
	L(Z02);
	reset_data(f);
	f->c = f->d = (Deadline){ .rest = f->p.mmc_hz - 1 };
	f->stopped = f->T;
	f->fresh = TRUE;
	irq(f);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	*f = (F){ .p = parameters(config) };
	start_card(&f->card);
	reset(f);
}

static uint32 status(const F *f)
{
	if (f->fresh && !(f->known & N1)) {
		return 2;
	}
	std_bool rx = !(f->r[FCTL] & FIFODIR);
	return ((64 - f->used < access(f)) << 6) | ((f->used < access(f)) << 5) | ((rx && f->used == 64) << 3) |
		((rx || !f->used) << 2) | ((!running(f) || (f->left && f->d.phase == IDLE && !f->waiting)) << 1) |
		(f->d.phase == PROGRAM);
}

static uint32 receive(F *f, unsigned size)
{
	L(R04);
	if (!f->used || (f->r[FCTL] & (FIFODIR | FIFORST))) {
		return f->r[DRR];
	}
	L(R05);
	unsigned w = min(size, access(f)), n = min(w, f->used);
	uint32 value = 0;
	for (unsigned i = 0; i < n; i++) {
		unsigned lane = f->r[CTL] & PERMDR ? w - 1 - i : i;
		value |= (uint32)f->fifo[i] << (8 * lane);
	}
	f->r[DRR] = value;
	f->used -= n;
	memmove(f->fifo, f->fifo + n, f->used);
	f->r[ST0] &= ~DRRDY;
	irq(f);
	service(f, n);
	L(G08);
	if (!f->requested && (f->used >= level(f) || (f->used && !f->left))) {
		request(f, f->used);
	}
	if (!f->r[NBLC] && f->d.phase == IDLE && !f->used && !f->requested && !f->writing) {
		L(G09);
		if (!(f->known & N4)) {
			f->dma = FALSE;
		}
	}
	arm(f, f->T);
	return value;
}

static void transmit(F *f, unsigned size, uint32 value)
{
	L(V08);
	unsigned w = min(size, access(f));
	if ((f->r[FCTL] & (FIFODIR | FIFORST)) != FIFODIR || 64 - f->used < w) {
		return;
	}
	L(V09);
	for (unsigned i = 0; i < w; i++) {
		unsigned lane = f->r[CTL] & PERMDX ? w - 1 - i : i;
		f->fifo[f->used++] = (uint8)(value >> (8 * lane));
	}
	service(f, w);
	if (f->used < level(f) && !(f->left && !more(f) && f->used >= f->left)) {
		f->r[ST0] |= DXRDY;
	} else {
		f->r[ST0] &= ~DXRDY;
	}
	irq(f);
	arm(f, f->T);
}

static uint32 read_word(F *f, unsigned r, unsigned size)
{
	uint32 v = r <= FCTL ? f->r[r] : 0;
	switch (r) {
	case ST0:
		L(R01);
		f->r[ST0] &= READY;
		irq(f);
		break;
	case ST1: L(R02); return status(f);
	case IOST: L(R02); return 1 | (f->waiting << 2);
	case NBLC: L(R03); break;
	case DRR: return receive(f, size);
	case CMD: L(R06); break;
	case RSP01: case RSP23: case RSP45: case RSP67: case DRSP: case CIDX: L(R07); break;
	default: L(R08); break;
	}
	return v;
}

static void post(F *f, uint32 v)
{
	L(K01);
	if (f->r[CTL] & CMDRST) {
		return;
	}
	if ((v & DMA) && (v == DMA || ((v & 0xffbf) == f->r[CMD] && f->c.phase != IDLE))) {
		L(K02);
		f->dma = TRUE;
		if (f->left && f->writing) {
			ask(f);
		} else if (f->requested && !f->writing) {
			pulse(f);
		}
		return;
	}
	L(K03);
	f->r[CMD] = v & 0xffbf;
	f->sent_arg = f->r[ARG];
	if (v & DCLR) {
		f->r[ST0] &= ~READY;
		irq(f);
	}
	if (v & WDATX) {
		L(K04);
		stop(f);
		f->dma = (v & DMA) != 0;
	}
	L(K05);
	schedule(f, &f->c, SEND, f->T, 48 + (v & INITCK ? 80 : 0));
}

static void write_word(F *f, unsigned r, uint32 v, unsigned size, uint32 supplied)
{
	uint32 *reg = f->r;
	switch (r) {
	case CTL:
		L(V01);
		reg[r] = v & 0x7c7;
		if (v & CMDRST) {
			L(V02);
			f->c.phase = IDLE;
			reg[CMD] = reg[ARG] = reg[CIDX] = 0;
			memset(reg + RSP01, 0, 4 * sizeof(uint32));
			reg[ST0] &= ~(RSPDNE | TOUTRS | 0x2080);
		}
		if (v & DATRST) {
			L(V03);
			reset_data(f);
		}
		irq(f);
		break;
	case CLK:
		L(V04);
		if ((v ^ reg[CLK]) & CLKEN) {
			if (v & CLKEN) {
				f->c.due += f->T - f->stopped;
				f->d.due += f->T - f->stopped;
			} else {
				f->stopped = f->T;
			}
		}
		reg[r] = v & 0x3ff;
		break;
	case IM: L(V05); reg[r] = v & 0x3eff; irq(f); break;
	case TOR: L(V06); reg[r] = v & 0x3ffff; break;
	case TOD: L(V06); reg[r] = v & 0xffff; break;
	case BLEN: L(V07); reg[r] = v & 0xfff; break;
	case NBLK: L(V07); reg[r] = v & 0xffff; break;
	case DXR: reg[r] = v; transmit(f, size, supplied); break;
	case DRR: case ARG: L(V10); reg[r] = v; break;
	case RSP01: case RSP23: case RSP45: case RSP67: L(V11); reg[r] = v; break;
	case DRSP: case CIDX: L(V11); reg[r] = v & 255; break;
	case IOCTL:
		L(V12);
		reg[r] = v & 3;
		if (f->waiting && !(v & RDWTRQ)) {
			f->waiting = FALSE;
			arm(f, f->T);
		}
		break;
	case IOEN: L(V12); reg[r] = v & 3; break;
	case ISTAT: L(V13); reg[r] &= ~v; break;
	case FCTL:
		L(V14);
		reg[r] = v & 31;
		if (v & FIFORST) {
			clear_fifo(f);
			if (f->d.phase == PAYLOAD) {
				f->d.phase = IDLE;
			}
			irq(f);
		} else {
			L(V15);
			if (f->left && f->writing && f->dma) {
				ask(f);
			}
			arm(f, f->T);
		}
		break;
	case CMD: L(V16); post(f, v); break;
	}
}

static void begin(F *f, uint64 t)
{
	L(B01);
	f->writing = (f->r[CMD] & DTRW) != 0;
	f->endless = (f->r[CMD] & STRMTP) || !f->r[NBLK];
	L(B02);
	f->r[NBLC] = f->endless ? 0xffff : f->r[NBLK];
	f->length = f->left = f->r[BLEN];
	f->requested = 0;
	if (f->writing && f->dma) {
		L(B03);
		ask(f);
	}
	L(B04);
	arm(f, t);
}

static void command_edge(F *f, uint64 t)
{
	uint32 cmd = f->r[CMD];
	unsigned index = cmd & 63, format = (cmd >> 9) & 3;
	if (f->c.phase == SEND) {
		L(K06);
		f->answer = f->p.config == ABSENT ? (AthrillSdResponse){0} : command(&f->card, f->p.config, index, f->sent_arg);
		if (index == 0 || index == 12) {
			L(K07);
			stop(f);
		}
		if (!format) {
			L(K08);
			f->c.phase = IDLE;
		} else if (!f->answer.kind) {
			L(K09);
			unsigned tor = f->r[TOR] & 255;
			if (tor) {
				schedule(f, &f->c, RESPONSE_TIMEOUT, t, tor);
			} else {
				f->c.phase = IDLE;
			}
			return;
		} else {
			L(K10);
			schedule(f, &f->c, RESPONSE, t, format == 2 ? 136 : 48);
			return;
		}
	} else if (f->c.phase == RESPONSE_TIMEOUT) {
		L(K11);
		f->c.phase = IDLE;
		set_flags(f, TOUTRS);
		return;
	} else {
		L(K12);
		f->c.phase = IDLE;
		f->r[CIDX] = f->answer.has_index ? index : 63;
		if (f->answer.kind == ATHRILL_SD_RESPONSE_LONG) {
			for (unsigned i = 0; i < 4; i++) {
				f->r[RSP67 - i] = f->answer.words[i];
			}
		} else {
			f->r[RSP67] = f->answer.words[0];
			unsigned shift = f->known & N2 ? 0 : 16;
			f->r[RSP45] = (f->r[RSP45] & ~(255U << shift)) | (1U << shift);
		}
	}
	L(K13);
	set_flags(f, RSPDNE | (cmd & BSYEXP ? BSYDNE : 0));
	if (!(cmd & WDATX) || (f->r[CTL] & DATRST)) {
		L(K14);
		return;
	}
	AthrillSdDataDirection want = cmd & DTRW ? ATHRILL_SD_DATA_WRITE : ATHRILL_SD_DATA_READ;
	if (f->answer.data == want && f->r[BLEN]) {
		L(K15);
		begin(f, t);
	} else if (want == ATHRILL_SD_DATA_READ) {
		L(K16);
		unsigned tod = (f->r[TOR] >> 8) << 16 | f->r[TOD];
		if (tod) {
			schedule(f, &f->d, DATA_TIMEOUT, t, tod);
		}
	}
}

static void finish(F *f, uint64 t)
{
	L(L01);
	done(&f->card);
	f->d.phase = IDLE;
	if (!f->endless) {
		f->r[NBLC]--;
	}
	if (!f->r[NBLC]) {
		L(L02);
		std_bool keep = !(f->known & N4) && f->dma && !f->writing && f->requested && f->used > f->requested;
		stop(f);
		f->dma = keep;
		set_flags(f, DATDNE);
		return;
	}
	L(L03);
	f->left = f->length;
	if (f->writing) {
		ask(f);
	} else if (f->r[IOCTL] & RDWTRQ) {
		L(L04);
		schedule(f, &f->d, READ_WAIT, t, 2);
		return;
	}
	L(L05);
	arm(f, t);
}

static void payload(F *f, uint64 t)
{
	L(D01);
	unsigned n = f->chunk;
	f->left -= n;
	f->d.phase = IDLE;
	if (f->writing) {
		L(D03);
		write_card(&f->card, f->fifo, n);
		f->used -= n;
		memmove(f->fifo, f->fifo + n, f->used);
		ask(f);
	} else {
		L(D02);
		read_card(&f->card, f->fifo + f->used, n);
		f->used += n;
		request(f, f->used);
	}
	if (f->left) {
		L(D04);
		arm(f, t);
		return;
	}
	if (!more(f) && !f->writing) {
		L(D05);
		set_flags(f, TRNDNE);
	} else if (!more(f) && (f->known & N5)) {
		L(D06);
		set_flags(f, TRNDNE);
	}
	L(D07);
	schedule(f, &f->d, TRAILER, t, 17);
}

static void data_edge(F *f, uint64 t)
{
	switch (f->d.phase) {
	case DATA_TIMEOUT:
		L(B05);
		stop(f);
		set_flags(f, TOUTRD);
		break;
	case PAYLOAD: payload(f, t); break;
	case TRAILER:
		if (f->writing) {
			L(D09);
			f->r[DRSP] = 5;
			schedule(f, &f->d, PROGRAM, t, 1);
		} else {
			L(D08);
			finish(f, t);
		}
		break;
	case PROGRAM:
		L(D10);
		set_flags(f, BSYDNE);
		finish(f, t);
		break;
	case READ_WAIT:
		L(L06);
		f->d.phase = IDLE;
		f->waiting = (f->r[IOCTL] & RDWTRQ) != 0;
		if (f->waiting && (f->r[IOEN] & RWS)) {
			L(L07);
			f->r[ISTAT] |= RWS;
			part_output('s', 1);
			part_output('s', 0);
		}
		L(L08);
		arm(f, t);
		break;
	default: break;
	}
}

static uint64 edge(const Deadline *path) { return path->phase == IDLE ? PART_NO_CLOCK : path->due; }

static uint64 due(const void *context)
{
	const F *f = context;
	if (!running(f)) {
		return PART_NO_CLOCK;
	}
	return edge(&f->c) <= edge(&f->d) ? edge(&f->c) : edge(&f->d);
}

static uint64 tick(F *f)
{
	L(T01);
	while (due(f) <= f->T) {
		L(T02);
		if (edge(&f->c) <= edge(&f->d)) {
			command_edge(f, f->c.due);
		} else {
			data_edge(f, f->d.due);
		}
	}
	L(T03);
	return due(f) == PART_NO_CLOCK ? PART_NO_CLOCK : due(f) - f->T;
}

static uint64 formula(void *context, const PartEvent *e, uint64 T, unsigned known)
{
	F *f = context;
	f->known = known;
	f->T = T;
	switch (e->op) {
	case TICK: return tick(f);
	case RESET: reset(f); return 0;
	case SOFTWARE: L(Z03); return 0;
	case REFILL32:
		for (unsigned i = 0; i < 8; i++) {
			write_word(f, DXR, (uint32)e->b, 4, (uint32)e->b);
		}
		return 0;
	case SERVICE: f->card.service = (unsigned)e->a; return 0;
	case SHIFTER:
		if (!(known & N5) && f->writing && !more(f) && f->left == f->chunk) {
			L(D06);
			set_flags(f, TRNDNE);
		}
		return 0;
	case PIN:
		/* L1. Only the specification run has external pin changes and CCS. */
		L(I02);
		if (!known && (f->r[CTL] & (e->a ? 0x40 : 0x80))) {
			set_flags(f, 0x800);
		}
		return 0;
	case CCS:
		L(I03);
		if (!known) {
			set_flags(f, 0x2000);
		}
		return 0;
	}
	unsigned size = size_of(e->op), r = (unsigned)e->a / 4, lane = e->a % 4;
	if (e->a >= 0x1000 || lane + size > 4) {
		return (uint64)-1;
	}
	unsigned shift = 8 * lane;
	uint32 mask = UINT32_MAX >> (32 - size * 8);
	if (e->op == READ || e->op == READ_HALF || e->op == READ_BYTE) {
		return (read_word(f, r, size) >> shift) & mask;
	}
	if (r <= FCTL) {
		f->fresh = FALSE;
		uint32 v = ((uint32)e->b & mask) << shift;
		if (r != ISTAT) {
			v |= f->r[r] & ~(mask << shift);
		}
		write_word(f, r, v, size, (uint32)e->b);
	}
	return 0;
}

static void conditions(const PartX *saved, const void *context, uint64 T)
{
#define V(name) part_value(saved, name)
	const F *f = context;
	uint64 command = V("command.phase"), data = V("data.phase"), left = V("remaining");
	uint64 control = V("registers[0]"), clock = V("registers[1]"), blocks = V("registers[9]");
	uint64 used = V("used"), chunk = V("chunk"), writing = V("writing");
	PART_CHECK(command != RESPONSE || V("response.kind") != ATHRILL_SD_RESPONSE_NONE, "C01");
	PART_CHECK(!left || left <= V("block_length"), "C02");
	PART_CHECK(data != PROGRAM || writing, "C02");
	PART_CHECK((data != TRAILER && data != PROGRAM) || !left, "C02");
	PART_CHECK(!left || (blocks && (!V("streaming") || blocks == 0xffff)), "C03");
	PART_CHECK(data != PAYLOAD || (chunk && chunk <= left && chunk <= (writing ? used : 64 - used)), "C04");
	PART_CHECK(V("requested") <= 64 && used <= 64, "C05");
	PART_CHECK(command <= RESPONSE_TIMEOUT && (data == IDLE || (data >= DATA_TIMEOUT && data <= READ_WAIT)), "C06");
	PART_CHECK(!V("waiting") || data == IDLE, "C06");
	PART_CHECK(!(control & ~0x7c7U) && !(clock & ~0x3ffU) && !(V("registers[2]") & ~0x161fU) &&
		!(V("registers[4]") & ~0x3effU) && !(V("registers[5]") & ~0x3ffffU) && !(V("registers[7]") & ~0xfffU) &&
		!(V("registers[12]") & ~0xffbfU) && !(V("registers[28]") & ~RWS) && !(V("registers[29]") & ~31U), "C08");
	PART_CHECK(V("command.rest") < f->p.mmc_hz && V("data.rest") < f->p.mmc_hz, "C09");
	if (clock & CLKEN) {
		PART_CHECK(command == IDLE || V("command.due") >= T, "C09");
		PART_CHECK(data == IDLE || V("data.due") >= T, "C09");
	}
	PART_CHECK(data != DATA_TIMEOUT || !left, "C10");
	PART_CHECK(f->p.config != ABSENT || (data < PAYLOAD && !left), "C11");
#undef V
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	if (running(f)) {
		part_x_any(to, "stopped");
	} else {
		part_x(to, "stopped", f->stopped);
	}
	for (unsigned i = 0; i < PART_COUNT(f->r); i++) {
		part_x(to, "registers", f->r[i]);
	}
	part_x(to, "command.phase", f->c.phase);
	part_x(to, "command.due", f->c.due);
	part_x(to, "command.rest", f->c.rest);
	part_x(to, "data.phase", f->d.phase);
	part_x(to, "data.due", f->d.due);
	part_x(to, "data.rest", f->d.rest);
	if (f->c.phase == RESPONSE) {
		part_x(to, "response.kind", f->answer.kind);
		part_x(to, "response.has_index", f->answer.has_index);
		for (unsigned i = 0; i < 4; i++) {
			part_x(to, "response.words", f->answer.words[i]);
		}
		part_x(to, "response.data", f->answer.data);
	} else {
		part_x_any(to, "response.kind");
		part_x_any(to, "response.has_index");
		for (unsigned i = 0; i < 4; i++) {
			part_x_any(to, "response.words");
		}
		part_x_any(to, "response.data");
	}
	if (f->c.phase == SEND) {
		part_x(to, "argument", f->sent_arg);
	} else {
		part_x_any(to, "argument");
	}
	part_x(to, "used", f->used);
	for (unsigned i = 0; i < f->used; i++) {
		part_x(to, "fifo", f->fifo[i]);
	}
	if (f->left || f->d.phase >= TRAILER) {
		part_x(to, "block_length", f->length);
	} else {
		part_x_any(to, "block_length");
	}
	part_x(to, "remaining", f->left);
	if (f->d.phase == PAYLOAD) {
		part_x(to, "chunk", f->chunk);
	} else {
		part_x_any(to, "chunk");
	}
	part_x(to, "requested", f->requested);
	part_x(to, "writing", f->writing);
	if (f->left || f->d.phase >= TRAILER) {
		part_x(to, "streaming", f->endless);
	} else {
		part_x_any(to, "streaming");
	}
	part_x(to, "dma", f->dma);
	part_x(to, "waiting", f->waiting);
}

/* F01 to F43. Times for data are relative to command completion. */
#define W(r, v) {0, {WRITE, 4 * (r), v}, 0, ""}
#define O(r, v, out) {0, {WRITE, 4 * (r), v}, 0, out}
#define R(r, v) {0, {READ, 4 * (r), 0}, v, ""}
#define A(r, v, out) {0, {READ, 4 * (r), 0}, v, out}
#define T(wait, next, out) {wait, {TICK, 0, 0}, next, out}
#define WAIT(wait, r, v) {wait, {WRITE, 4 * (r), v}, 0, ""}
#define RESET_ {0, {RESET, 0, 0}, 0, ""}
#define SERVICE_(n) {0, {SERVICE, n, 0}, 0, ""}
#define NO PART_NO_CLOCK
#define ON W(CTL, WIDTH4), W(CLK, CLKEN)
#define SETUP(n, b) ON, W(BLEN, n), W(NBLK, b)
#define RX(n) (SHORT | WDATX | DCLR | (n))
#define TX(n) (RX(n) | DTRW)
#define SEND(n) W(CMD, SHORT | (n)), T(96, 96, "c" #n " a0"), T(96, NO, ""), R(ST0, 0x204)
#define READ17 SETUP(512, 1), W(CMD, RX(17)), T(96, 96, "c17 a0"), T(96, 130, ""), R(ST0, 4)
#define MULTI(b) SETUP(512, b), SERVICE_(BURST), W(CMD, RX(18) | DMA), T(96, 96, "c18 a0"), T(96, 130, ""), R(ST0, 4)
#define WRITE24 W(CMD, TX(24)), T(96, 96, "c24 a0"), T(96, 130, ""), R(ST0, 4)
#define D W(DXR, 0x04030201)
#define PUT4 D, D, D, D
#define PUT PUT4, PUT4
#define GET4 R(DRR, PART_ANY), R(DRR, PART_ANY), R(DRR, PART_ANY), R(DRR, PART_ANY)
#define GET GET4, GET4
#define READ32 T(128, 128, NULL)
#define READ4 READ32, READ32, READ32, READ32
#define BLOCK T(130, 128, NULL), READ4, READ4, READ4, READ32, READ32, T(128, 34, NULL)
#define DATA " b1 b2 b3 b4"
#define WRITE32 "w32" DATA DATA DATA DATA DATA DATA DATA DATA
#define FILL {0, {REFILL32, 0, 0x04030201}, 0, ""}
#define REFILL T(128, NO, WRITE32), FILL
#define REFILL4 REFILL, REFILL, REFILL, REFILL
#define DMA32 T(128, 128, WRITE32 " t1 t0")
#define DMA4 DMA32, DMA32, DMA32, DMA32
#define DMA_BLOCK T(130, 128, WRITE32 " t1 t0"), DMA4, DMA4, DMA4, DMA32, DMA32
#define RX64 SETUP(64, 2), W(FCTL, FIFOLEV), W(IOCTL, RDWTRQ), W(IOEN, RWS), SERVICE_(FULL), W(CMD, RX(18) | DMA), \
	T(96, 96, "c18 a0"), T(96, 258, ""), R(ST0, 4), T(258, 34, NULL), T(34, 4, "d1")

static const PartStep f01[] = {RESET_, R(CLK, 255), R(BLEN, 512), R(NBLC, 0xffff), R(ST0, 0x200), R(ST1, 2), R(IOST, 1),
	ON, W(CMD, SHORT | 8), {30, {SOFTWARE, 0, 0}, 0, ""}, T(66, 96, "c8 a0"), T(96, NO, ""), R(CIDX, 8)};
static const PartStep f02[] = {W(CLK, 0), W(CMD, INITCK), T(20, NO, ""), W(CLK, CLKEN), T(255, 1, ""), T(1, NO, "c0 a0"),
	R(ST0, 0x204), W(CTL, CMDRST), W(CMD, INITCK), T(256, NO, "")};
static const PartStep f03[] = {ON, W(ARG, 0x1aa), W(CMD, SHORT | 8), T(96, 96, "c8 a426"), W(RSP01, UINT32_MAX),
	W(RSP23, UINT32_MAX), W(RSP45, UINT32_MAX), W(RSP67, UINT32_MAX), T(96, NO, ""), R(CIDX, 8), R(RSP67, 0x1aa),
	R(RSP45, 0xff01ffff), R(RSP01, UINT32_MAX), R(RSP23, UINT32_MAX)};
static const PartStep f04[] = {ON, W(CMD, LONG | 2), T(96, 272, "c2 a0"), T(272, NO, ""), R(CIDX, 63),
	R(RSP01, 0xccddeeff), R(RSP23, 0x8899aabb), R(RSP45, 0x44556677), R(RSP67, 0x00112233)};
static const PartStep f05[] = {ON, W(TOR, 7), W(IM, TOUTRS), W(CMD, SHORT | 5), T(96, 14, "c5 a0"), T(13, 1, ""),
	R(ST0, 0x200), T(1, NO, "i1"), A(ST0, 0x210, "i0"), W(TOR, 0), W(CMD, SHORT | 5), T(96, NO, "c5 a0"), R(ST0, 0x200)};
static const PartStep f06[] = {ON, W(TOR, 0x100), W(TOD, 2), W(CMD, RX(13)), T(96, 96, "c13 a0"), T(96, 131076, ""),
	R(ST0, 4), T(131075, 1, ""), T(1, NO, ""), R(ST0, 8), W(TOR, 0), W(TOD, 0), W(CMD, RX(13)), T(192, NO, "c13 a0")};
static const PartStep f07[] = {ON, W(CTL, 0xc4), {0, {PIN, 1, 0}, 0, ""}, {0, {PIN, 0, 0}, 0, ""}, {0, {CCS, 0, 0}, 0, ""}, W(ARG, 0x12340000), W(CMD, SHORT | BSYEXP | 7), T(192, NO, "c7 a305397760"),
	O(IM, 6, "i1"), A(ST0, 0x2a06, "i0")};
static const PartStep f08[] = {READ17, T(129, 1, ""), T(1, 128, "r32"), R(ST0, DRRDY), R(DRR, 0x03020100), R(ST0, 0),
	GET4, R(DRR, 0x17161514), R(DRR, 0x1b1a1918), R(DRR, 0x1f1e1d1c), T(128, 128, "r32")};
#define FIVE W(FCTL, FIFODIR), D, {0, {BYTE, DXR * 4, 5}, 0, ""}, W(FCTL, 0)
static const PartStep f09[] = {FIVE, R(DRR, 0x04030201), W(FCTL, 24), R(ST1, 6), W(FCTL, 0), R(ST1, 0x26),
	RESET_, FIVE, {0, {READ_HALF, DRR * 4, 0}, 0x201, ""}, {0, {READ_HALF, DRR * 4, 0}, 0x403, ""}};
static const PartStep f10[] = {SETUP(512, 1), SERVICE_(ONE), W(IM, DRRDY), W(CMD, RX(17) | DMA), T(192, 130, "c17 a0"),
	R(ST0, 4), T(130, 128, "r32 i1 x1 i0 v50462976 x0"), T(128, NO, "r32"), GET4, R(DRR, 0x17161514), R(DRR, 0x1b1a1918),
	A(DRR, 0x1f1e1d1c, "i1 x1 i0 v589439264 x0"), T(0, 128, "")};
static const PartStep f11[] = {READ17, T(130, 128, "r32"), T(128, NO, "r32"), R(ST1, 0x4e), GET4, R(DRR, 0x13121110),
	R(DRR, 0x17161514), R(DRR, 0x1b1a1918), T(0, NO, ""), R(DRR, 0x1f1e1d1c), T(0, 128, ""), T(128, NO, "r32")};
static const PartStep f12[] = {SETUP(8, 1), SEND(55), W(CMD, RX(51) | DMA), T(96, 96, "c51 a0"), T(96, 34, ""), R(ST0, 4),
	T(34, 34, "r8 x1 x0"), R(ST0, 0x1400), T(34, NO, "d1"), R(ST0, 0x401), R(NBLC, 0), R(DRR, 0x3502), R(DRR, 0)};
static const PartStep f13[] = {SETUP(512, 1), W(FCTL, FIFODIR), PUT, WRITE24, T(130, NO, WRITE32), FILL,
	REFILL4, REFILL4, REFILL4, REFILL, REFILL, {112, {SHIFTER, 0, 0}, 0, ""}, R(ST0, TRNDNE), T(16, 34, WRITE32), R(ST0, 0), T(34, 2, ""), R(DRSP, 5),
	R(ST1, 0x25), T(2, NO, "d1"), R(ST0, 3)};
static const PartStep f14[] = {MULTI(2), R(NBLC, 2), BLOCK, T(34, 130, "d1"), R(NBLC, 1), BLOCK, T(34, NO, "d1"),
	R(NBLC, 0), W(CMD, SHORT | 12), T(192, NO, "c12 a0")};
static const PartStep f14b[] = {MULTI(0), BLOCK, T(34, 130, "d1"), R(NBLC, 0xffff), BLOCK, T(34, 130, "d1"),
	R(NBLC, 0xffff), W(CMD, SHORT | 12), T(96, 96, "c12 a0"), T(96, NO, "")};
static const PartStep f15[] = {READ17, W(IOCTL, 3), W(IOEN, 3), R(IOCTL, 3), R(IOEN, 3), R(ISTAT, 0),
	T(130, 128, "r32"), W(FCTL, FIFORST), R(ST0, 0), W(ARG, 1), W(CTL, 3), R(ST0, DXRDY), R(NBLC, 0xffff),
	R(CMD, 0), R(ARG, 0), R(CIDX, 0), R(RSP67, 0), R(RSP45, 0)};
#define SLOW(w, n) SETUP(64, 1), W(CTL, w), W(CLK, CLKEN | DIV4 | 2), W(FCTL, FIFOLEV), W(CMD, RX(17)), \
	T(1152, n, "c17 a0"), T(n, 204, "r64"), T(204, NO, "d1")
static const PartStep f16[] = {SLOW(0, 6156), RESET_, SLOW(WIDTH4, 1548)};
static const PartStep f17[] = {SETUP(512, 1), W(CMD, RX(17)), W(CMD, RX(17) | DMA), R(CMD, RX(17)), T(192, 130, "c17 a0"),
	T(130, 128, "r32 x1 x0"), RESET_, READ17, T(130, 128, "r32"), O(CMD, DMA, "x1 x0")};
static const PartStep f18[] = {SETUP(64, 1), SEND(55), W(CMD, RX(13) | DMA), T(192, 130, "c13 a0"), R(ST0, 4),
	T(130, 128, "r32 x1 x0"), T(128, 34, "r32"), T(34, NO, "d1"), GET4, R(DRR, 0), R(DRR, 0), R(DRR, 0),
	A(DRR, 0, "x1 x0"), R(ST0, 0x1401), GET};
static const PartStep f19[] = {SETUP(512, 2), W(CMD, RX(18)), T(192, 130, "c18 a0"), R(ST0, 4), W(TOR, 7), T(130, 128, "r32"), GET, WAIT(18, CMD, SHORT | 5),
	T(96, 14, "c5 a0"), T(14, 128, "r32"), R(ST0, 0x410), RESET_, SETUP(512, 2), W(CMD, RX(18)), T(192, 130, "c18 a0"), R(ST0, 4), T(130, 128, "r32"), GET,
	WAIT(32, CMD, SHORT | 12), T(96, 96, "c12 a0"), T(96, NO, "")};
#define PERM(w, v) W(CTL, PERMDX | (w)), W(FCTL, FIFODIR), W(DXR, 0x01020304), W(FCTL, 0), R(DRR, v), R(DXR, 0x01020304)
static const PartStep f20[] = {PERM(0, 0x04030201), RESET_, PERM(PERMDR, 0x01020304)};
static const PartStep f21[] = {RX64, T(4, NO, "s1 s0"), R(IOST, 5), R(ISTAT, 2), W(ISTAT, 1), R(ISTAT, 2),
	W(ISTAT, 2), R(ISTAT, 0), WAIT(104, IOCTL, 0), R(IOST, 1), T(258, 34, NULL), T(34, NO, "d1")};
static const PartStep f22[] = {SETUP(512, 2), W(FCTL, FIFODIR), SERVICE_(BURST), W(CMD, TX(25) | DMA),
	T(192, 130, "c25 a0 t1 t0"), DMA_BLOCK, T(128, 34, WRITE32 " t1 t0"), T(34, 2, ""), T(2, 130, "d1"), DMA_BLOCK, T(128, 34, WRITE32), T(34, 2, ""), T(2, NO, "d1"),
	R(NBLC, 0), W(CMD, SHORT | 12), T(192, NO, "c12 a0")};
static const PartStep f23[] = {ON, W(CMD, SHORT | 8), WAIT(30, CLK, 0), T(20, NO, ""), WAIT(30, CLK, CLKEN | 1),
	T(66, 192, "c8 a0"), T(192, NO, "")};
static const PartStep f24[] = {W(DRR, 0x12345678), R(DRR, 0x12345678), W(DXR, 7), R(DXR, 7), R(DRR, 0x12345678),
	W(FCTL, 10), W(DXR, 0x44332211), W(FCTL, 8), R(DRR, 0x332211), W(FCTL, 10), D, W(FCTL, 1), R(DRR, 0x332211)};
static const PartStep f25[] = {READ17, WAIT(30, FCTL, FIFOLEV), T(100, NO, "r32"), GET, T(0, 256, ""), WAIT(10, FCTL, 5),
	T(20, NO, ""), W(FCTL, 4), T(255, 1, ""), T(1, NO, "r64")};
static const PartStep f26[] = {ON, SEND(55), SEND(41), R(RSP67, 0xc0ff8000), R(CIDX, 63), W(CMD, LONG | 2),
	T(368, NO, "c2 a0"), R(ST0, 0x204), SEND(3), R(RSP67, 0x12340500), R(CIDX, 3), W(ARG, 0x1aa), W(CMD, SHORT | 8),
	WAIT(20, ARG, 0x155), T(76, 96, "c8 a426"), T(96, NO, ""), R(RSP67, 0x1aa), R(ARG, 0x155)};
static const PartStep f27[] = {SETUP(512, 1), W(IM, RSPDNE | DRRDY), W(CMD, RX(17)), T(192, 130, "c17 a0 i1"),
	T(130, 128, "r32"), R(ST0, 0x404), A(DRR, 0x03020100, "i0")};
static const PartStep f28[] = {SETUP(512, 1), W(CMD, RX(17)), T(64, 64, "c17 a0"), T(64, 87, ""), T(87, 85, "r32"),
	T(85, NO, "r32"), GET, T(0, 86, ""), T(86, NO, "r32")};
static const PartStep f29[] = {ON, W(TOR, 1), W(CMD, RX(5) | DMA), T(98, NO, "c5 a0"), W(CTL, CMDRST), R(ST0, 0),
	W(CTL, WIDTH4), W(CMD, RX(17)), T(96, 96, "c17 a0"), W(CTL, DATRST), T(96, NO, ""), R(ST0, 0x204)};
static const PartStep f30[] = {SETUP(512, 1), W(FCTL, FIFODIR), PUT4, W(CMD, TX(24)), T(192, NO, "c24 a0"), R(ST0, 4),
	T(80, NO, ""), PUT4, T(129, 1, ""), T(1, NO, WRITE32), T(10, NO, ""), PUT, T(128, NO, WRITE32)};
static const PartStep f31[] = {ON, W(TOR, 2), W(CMD, SHORT | 8), T(100, NO, "c8 a0"), R(ST0, 0x210)};
static const PartStep absent[] = {ON, W(TOR, 2), W(CMD, SHORT | 8), T(100, NO, ""), R(ST0, 0x210)};
static const PartStep f31b[] = {ON, W(CMD, RX(13)), T(192, NO, "c13 a0"), R(ST0, 4)};
static const PartStep f32[] = {SETUP(512, 1), W(CMD, RX(17)), T(322, 128, "c17 a0 r32"), {0, {READ_BYTE, ST0 * 4 + 1, 0}, 4, ""},
	{0, {READ_BYTE, ST0 * 4, 0}, 0, ""}, RESET_, W(FCTL, 2), W(DXR, 0x04030212), W(FCTL, 0),
	{0, {READ_BYTE, DRR * 4 + 1, 0}, 0, ""}, R(DRR, 0x040302)};
static const PartStep f33[] = {READ17, T(130, 128, "r32"), T(128, NO, "r32"), SERVICE_(BURST),
	O(CMD, DMA, "x1 v50462976 v117835012 v185207048 v252579084 v319951120 v387323156 v454695192 v522067228 x0 "
		"x1 v589439264 v656811300 v724183336 v791555372 v858927408 v926299444 v993671480 v1061043516 x0"), T(0, 128, "")};
static const PartStep f34[] = {ON, W(CMD, SHORT | 8), T(20, 19, "c8 a0"), T(19, NO, ""), W(CMD, SHORT | 8), T(19, 19, "c8 a0"),
	T(19, NO, ""), WAIT(3, CMD, SHORT | 8), T(20, 19, "c8 a0"), T(19, NO, "")};
static const PartStep f35[] = {MULTI(2), T(130, 128, NULL), W(BLEN, 64), W(CLK, 0), T(50, NO, ""), W(CLK, CLKEN),
	READ4, READ4, READ4, READ32, READ32, T(128, 34, NULL), T(34, 130, "d1"), R(BLEN, 64), R(NBLC, 1),
	T(130, 128, NULL)};
static const PartStep f36[] = {MULTI(0xffff), BLOCK, T(34, 130, "d1"), R(NBLC, 0xfffe), R(ST0, 0),
	W(CMD, RX(18) | STRMTP | DMA), T(192, 130, "c18 a0"), R(ST0, 4), BLOCK, T(34, 130, "d1"), R(NBLC, 0xffff), R(ST0, 0)};
static const PartStep f37[] = {SETUP(512, 1), W(FCTL, FIFODIR), PUT, PUT, W(DXR, 42), R(DXR, 42), R(ST1, 0x40),
	W(FCTL, 3), W(FCTL, 2), W(CMD, TX(24) | DMA), T(192, NO, "c24 a0 t1 t0"), R(ST1, 0x26)};
static const PartStep f38[] = {SETUP(512, 1), W(FCTL, FIFODIR), PUT, W(IM, DXRDY), WRITE24, T(130, NO, WRITE32 " i1"),
	R(ST0, DXRDY), D, R(ST0, DXRDY), PUT4, D, D, O(DXR, 0x04030201, "i0"), R(ST0, 0)};
static const PartStep f39[] = {ON, W(TOR, 1), W(CMD, RX(5) | DMA), T(98, NO, "c5 a0"), R(ST0, TOUTRS),
	W(TOD, 2), W(CMD, RX(17)), T(192, 130, "c17 a0"), W(CMD, RX(13) | DMA), T(192, 4, "c13 a0"), R(ST0, 4), T(4, NO, ""), R(ST0, TOUTRD)};
static const PartStep f40[] = {SETUP(512, 1), W(FCTL, 2), PUT, WRITE24, T(130, NO, WRITE32), RESET_, W(FCTL, 2), D, D,
	W(CMD, DCLR), W(FCTL, 0), R(DRR, 0x04030201), R(ST0, DXRDY)};
static const PartStep f41[] = {SETUP(8, 1), W(CTL, WIDTH8), W(FCTL, 16), W(CMD, RX(17)), T(192, 18, "c17 a0"),
	T(18, 34, "r8"), R(DRR, 0x100), T(34, NO, "d1")};
static const PartStep f42[] = {RX64, WAIT(2, IOCTL, 0), T(2, 258, ""), R(IOST, 1), R(ISTAT, 0), T(258, 34, NULL), T(34, NO, "d1")};
static const PartStep f43[] = {ON, W(CMD, SHORT | 8), WAIT(30, CLK, 0), WAIT(20, CMD, SHORT | 3), WAIT(30, CLK, CLKEN),
	T(96, 96, "c3 a0"), T(96, NO, ""), R(CIDX, 3)};

#define SCRIPT(n) PART_SCRIPT("F" #n, NORMAL, f##n)
static const PartScript scripts[] = {
	SCRIPT(01), SCRIPT(02), SCRIPT(03), PART_SCRIPT("F04", STUB, f04), SCRIPT(05), SCRIPT(06), SCRIPT(07), SCRIPT(08),
	SCRIPT(09), SCRIPT(10), SCRIPT(11), SCRIPT(12), SCRIPT(13), SCRIPT(14), PART_SCRIPT("F14, stream", NORMAL, f14b),
	SCRIPT(15), SCRIPT(16), SCRIPT(17), SCRIPT(18), SCRIPT(19), SCRIPT(20), SCRIPT(21), SCRIPT(22), SCRIPT(23), SCRIPT(24),
	SCRIPT(25), SCRIPT(26), SCRIPT(27), PART_SCRIPT("F28", THIRD, f28), SCRIPT(29), SCRIPT(30), PART_SCRIPT("F31", NO_IMAGE, f31),
	PART_SCRIPT("F31, no data", NORMAL, f31b), PART_SCRIPT("F31, no child", ABSENT, absent), SCRIPT(32), SCRIPT(33), PART_SCRIPT("F34", FIFTH, f34), SCRIPT(35),
	SCRIPT(36), SCRIPT(37), SCRIPT(38), SCRIPT(39), SCRIPT(40), SCRIPT(41), SCRIPT(42), SCRIPT(43)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01, f->c.phase == SEND && f->sent_arg == 0x1aa && f->r[ARG] == 0x155)
AT(s02, f->c.phase == RESPONSE && f->answer.words[0] == 0x12340500 && f->card.state == 3)
AT(s03a, f->c.phase == RESPONSE_TIMEOUT && f->c.due == T + 1)
AT(s03b, f->r[ST0] & TOUTRS)
AT(s04a, f->d.phase == PAYLOAD && f->left == 512 && !f->writing && f->d.due == T + 1)
AT(s04b, f->left == 480 && f->used == 32)
AT(s05, f->requested == 28 && f->dma && f->card.service == ONE)
AT(s06, f->d.phase == IDLE && f->used == 64 && f->left)
AT(s07a, f->writing && f->used == 16 && f->left)
AT(s07b, f->writing && f->d.phase == PAYLOAD && f->d.due == T + 1)
AT(s08a, f->r[NBLC] == 1 && f->length == 512 && f->left == 256 && f->card.multi)
AT(s08b, (f->r[ST0] & TRNDNE) && f->card.multi && f->r[NBLC] == 1)
AT(s09, f->r[NBLC] == 0 && f->used == 8 && (f->r[ST0] & DATDNE))
AT(s10, f->endless && f->c.phase == SEND && (f->r[CMD] & 63) == 12)
AT(s11a, f->p.config == THIRD && T == 215 && f->d.rest == 2)
AT(s11b, f->p.config == THIRD && T == 300 && f->d.phase == IDLE && f->d.rest == 2)
AT(s12, f->c.phase != IDLE && f->d.phase == PAYLOAD && f->c.due == f->d.due)
AT(s13a, f->d.phase == READ_WAIT)
AT(s13b, f->waiting)
AT(s14, !running(f) && T == 50 && f->c.phase == SEND && f->c.due - f->stopped == 66)
AT(s15, f->p.config == FIFTH && T == 39 && f->c.phase == IDLE && f->c.rest == 1)
AT(s16, f->chunk == 32 && level(f) == 64 && f->d.phase == PAYLOAD)
AT(s17, f->d.phase == PROGRAM)
AT(s18, f->length == 512 && f->r[BLEN] == 64 && f->left && running(f))
AT(s19, f->d.phase == DATA_TIMEOUT)
AT(s20, f->left == 448 && f->used == 64 && !f->dma && f->card.service == BURST)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03, before", s03a}, {"S03, after", s03b}, {"S04, before", s04a}, {"S04, after", s04b},
	{"S05", s05}, {"S06", s06}, {"S07, half", s07a}, {"S07, due", s07b}, {"S08, half", s08a}, {"S08, done", s08b},
	{"S09", s09}, {"S10", s10}, {"S11, first", s11a}, {"S11, stall", s11b}, {"S12", s12}, {"S13, start", s13a},
	{"S13, waiting", s13b}, {"S14", s14}, {"S15", s15}, {"S16", s16}, {"S17", s17}, {"S18", s18}, {"S19", s19}, {"S20", s20}
};

#define ISSUE "hakoniwalab/athrill-device#288"
static const PartKnown known[] = {
	{"N1", ISSUE}, {"N2", ISSUE}, {"N3", ISSUE}, {"N4", ISSUE},
	{"N5", ISSUE}
};

static const PartNeedless needless[] = {
	{"limit registers", "a FIFOCTL above 31 makes the width of an access 0 or that of the bus access"},
	{"limit command.phase", "any other phase ends like a reply, and a reply is limited on its own"},
	{"limit response.kind", "it is only compared"},
	{"limit response.data", "it is only compared"},
	{"limit block_length", "a burst is at most as long as the FIFO, whatever is left"},
	{"limit chunk", "it matters in a burst only, and there the check of the payload refuses it too"},
	{"limit requested", "it is only counted down, not below 0"},
	{"limit remaining", "a value above that of block_length, which has the same limit, is refused too"}
};

#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(always, f != NULL)
WHEN(reply, f->c.phase == RESPONSE)
WHEN(stalled, f->d.phase == IDLE && f->left && !f->waiting)
WHEN(reading, f->d.phase == PAYLOAD && !f->writing)
WHEN(writing, f->d.phase == PAYLOAD && f->writing)
WHEN(late_data, f->d.phase == PAYLOAD && running(f) && f->T > 0)
WHEN(last_block, f->left && f->r[NBLC] == 1)
WHEN(late, f->c.phase == SEND && running(f) && f->T > 1)
WHEN(ready, f->d.phase == PAYLOAD && f->left == 512)
WHEN(timeout, f->d.phase == DATA_TIMEOUT && f->length)
WHEN(no_card, f->p.config == ABSENT)
static const PartBad bad[] = {
	{"C01", "response.kind", 0, reply},
	{"C02", "remaining", 4095, ready},
	{"C02", "data.phase", PROGRAM, reading},
	{"C03", "registers[9]", 0, ready},
	{"C03", "streaming", 1, last_block},
	{"C04", "chunk", 0, ready},
	{"C04", "used", 64, reading},
	{"C04", "used", 0, writing},
	{"C05", "requested", 65, always},
	{"C06", "data.phase", SEND, always},
	{"C06", "waiting", 1, reading},
	{"C09", "data.due", 0, late_data},
	{"C08", "registers[0]", 8, always},
	{"C08", "registers[1]", 0x400, always},
	{"C08", "registers[2]", 0x20, always},
	{"C08", "registers[4]", 0x100, always},
	{"C08", "registers[5]", 0x40000, always},
	{"C08", "registers[7]", 0x1000, always},
	{"C08", "registers[12]", 0x40, always},
	{"C08", "registers[28]", 1, always},
	{"C08", "registers[29]", 32, always},
	{"C09", "command.due", 1, late},
	{"C09", "command.rest", 5, always},
	{"C09", "data.rest", 5, always},
	{"C10", "remaining", 1, timeout},
	{"C11", "remaining", 1, no_card},
	{"C11", "data.phase", TRAILER, no_card},
	{"C04", "data.phase", PAYLOAD, stalled}
};

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned reads[] = {ST0, ST1, DRR, DRR, DRR, DXR, CMD, ARG, CIDX, RSP01, RSP23, RSP45, RSP67, DRSP,
		NBLC, BLEN, NBLK, IOCTL, IOEN, ISTAT, IOST, TOR, TOD, CLK, CTL, IM, FCTL};
	static const unsigned cmds[] = {RX(17), RX(18), RX(17) | DMA, TX(24), TX(25) | DMA, SHORT | 8, SHORT | 5,
		SHORT | 3, SHORT | 55, SHORT | 41, RX(13), LONG | 2, SHORT | 12, DMA, INITCK, SHORT | 7 | BSYEXP};
	static const unsigned sizes[] = {8, 32, 64, 96, 512};
	const F *f = context;
	unsigned k = part_random(random, 100), n = part_random(random, 256);
	if (k < 24) {
		return (PartEvent){TICK, 0, 0};
	}
	if (k < 42) {
		return (PartEvent){READ, 4 * PART_PICK(random, reads), 0};
	}
	if (k < 59) {
		return (PartEvent){WRITE, CMD * 4, PART_PICK(random, cmds)};
	}
	if (k < 64) {
		return (PartEvent){WRITE, FCTL * 4, n & 31};
	}
	if (k < 69) {
		return (PartEvent){WRITE, CTL * 4, n & 0x7c7};
	}
	if (k < 72) {
		return (PartEvent){WRITE, CLK * 4, n & 1 ? CLKEN : 0};
	}
	if (k < 77) {
		return (PartEvent){WRITE, IM * 4, n << 4};
	}
	if (k < 80) {
		return (PartEvent){WRITE, BLEN * 4, PART_PICK(random, sizes)};
	}
	if (k < 83) {
		return (PartEvent){WRITE, NBLK * 4, n % 3};
	}
	if (k < 86) {
		return (PartEvent){WRITE, IOCTL * 4, n & 3};
	}
	if (k < 89) {
		return (PartEvent){WRITE, IOEN * 4, n & 3};
	}
	if (k < 92) {
		return (PartEvent){WRITE, ARG * 4, n};
	}
	if (k < 94) {
		return (PartEvent){SERVICE, n % 3, 0};
	}
	if (k < 96) {
		return (PartEvent){RESET, 0, 0};
	}
	return (PartEvent){WRITE, DXR * 4, n | (uint32)f->T << 8};
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 4, 20, 96, 128, 256};
	static const PartStep begin_steps[] = {SETUP(64, 2), W(TOR, 7), W(TOD, 3)};
	static const char *const each[] = {"registers", "response.words", NULL};
	static const char *const checks[] = {"registers[3]", "registers[19]", "registers[21]", "registers[22]",
		"registers[23]", "registers[24]", "registers[26]", NULL};
	PartCheck check = {
		.name = "am1808-mmc", .state = model->state, .configs = 6, .open = open_world, .close = close_world,
		.instance = instance, .model = apply, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.begin = begin_steps, .begin_count = PART_COUNT(begin_steps), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .needless = needless,
		.needless_count = PART_COUNT(needless), .checks = checks, .runs = 3, .steps = 12
	};
	testing_omissions = argc == 1;
	return part_check_main(&check, argc, argv);
}
