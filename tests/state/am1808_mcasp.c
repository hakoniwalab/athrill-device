/* docs/design/state/am1808-mcasp.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "am1808_serial.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, BYTE, PUT, HALF, SET, OFFER, BAUD, RESET, ADVANCE, PRU_READ, PRU_WRITE,
	WIRE, BREAK, GATE, FAIL, REPLY, LINK, SHOW };
enum { N1 = 1, N2 = 2, N3 = 4, N4 = 8, N5 = 16, N6 = 32, N7 = 64, N8 = 128, N9 = 256, N10 = 512,
	N11 = 1024, N12 = 2048, N13 = 4096 };
enum { R, X, PINS = 16, QUEUE = 64, WORDS = 0x3000 / 4 };
enum { REV = 0, PFUNC = 0x10, PDIR = 0x14, PDOUT = 0x18, PDIN = 0x1c, PDCLR = 0x20, GBL = 0x44,
	RG = 0x60, XG = 0xa0, SR = 0x180, XB = 0x200, RB = 0x280, DMA = 0x2000 };
enum { MASK = 4, FMT = 8, AFS = 12, ACLK = 16, AHCLK = 20, TDM = 24, INTCTL = 28, STAT = 32, SLOT = 36, EVT = 44 };
enum { BOARD, FAST, UART, LINKED, PAIR, SHARED, CONFIG_COUNT };

typedef struct {
	uint32 H, A, baud;
	unsigned count;
	std_bool linked;
} P;

static P parameters(unsigned config)
{
	static const P p[] = {
		{24000000, 24000000, 2400, 0, FALSE}, {1000000, 24000000, 2400, 0, FALSE},
		{1000000, 24000000, 2400, 1, FALSE}, {1000000, 24000000, 2400, 1, TRUE},
		{24000000, 24000000, 2400, 2, FALSE}, {1000000, 24000000, 2400, 2, TRUE}
	};
	return p[config];
}

/* The other end of each wire */
typedef struct {
	std_bool fail;
	uint8 reply;
} Child;

typedef struct World World;

struct Pruss {
	World *world;
	uint64 time;
	std_bool syncing, level;
};

typedef struct {
	World *world;
	unsigned index;
} Port;

struct World {
	P p;
	Mcasp *mcasp;
	uint64 clock;
	AthrillDeviceNode node;
	Pruss pruss;
	struct {
		Port port;
		Child child;
		void *peer;
		sint32 (*offer)(void *, uint8);
	} port[2];
};

static const AthrillDeviceModelOps *const model = &athrill_device_am1808_mcasp_model;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

uint64 pruss_time(const Pruss *p)
{
	part_touch();
	return p->time;
}

void pruss_reschedule(Pruss *p)
{
	part_touch();
	if (!p->syncing) {
		part_wake();
	}
}

void pruss_mcasp_irq(Pruss *p, std_bool level)
{
	part_output('p', level);
	p->level = level;
}

void pruss_sync(Pruss *p, uint64 now)
{
	part_touch();
	if (p->syncing || now < p->time) {
		return;
	}
	p->syncing = TRUE;
	while (mcasp_deadline(p->world->mcasp) <= now) {
		p->time = mcasp_deadline(p->world->mcasp);
		mcasp_advance(p->world->mcasp, p->time);
	}
	p->time = now;
	p->syncing = FALSE;
}

static uint64 time_now(void *context) { return world_of(context)->clock; }
static uint64 frequency(void *context) { return world_of(context)->p.H; }

static void end_batch(void *context)
{
	(void)world_of(context);
}

static void request_tick(void *context)
{
	(void)context;
	part_wake();
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	(void)line;
	part_output('i', level);
	return 0;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)world_of(context);
	if (index != 0U) {
		return -1;
	}
	*address = 0x1000;
	*size = 0x3000;
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)world_of(context);
	if (name != NULL || index != 0U) {
		return -1;
	}
	line->value = 54;
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	World *w = world_of(context);
	if (index != 0U || strcmp(name, "clock-frequency") != 0) {
		return -1;
	}
	*value = w->p.A;
	return 0;
}

static sint32 child_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	Port *p = context;
	part_touch();
	if (strcmp(name, "athrill,axr") != 0 || index > 1U) {
		return -1;
	}
	*value = (index ? 2U : 4U) - p->index;
	return 0;
}

static sint32 receive(void *context, uint8 data)
{
	Port *p = context;
	World *w = world_of(p->world);
	unsigned i = p->index;
	Child *child = &w->port[i].child;
	part_output(i ? 'b' : 'a', data);
	if (child->reply) {
		uint8 reply = child->reply;
		child->reply = 0;
		part_output('r', w->port[i].offer(w->port[i].peer, reply) != 0);
	}
	return child->fail ? -1 : 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .time_frequency_hz = frequency, .irq_set = irq_set, .end_batch = end_batch
	};
	static const AthrillDeviceNodeOps node = {.struct_size = sizeof(node), .get_reg = get_reg, .get_u32 = get_u32};
	static const AthrillDeviceNodeOps child = {.struct_size = sizeof(child), .get_u32 = child_u32};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .request_tick = request_tick
	};
	static const AthrillDeviceUartPeripheralOps ops = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(ops), receive
	};
	(void)restoring;
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->p = parameters(config);
	w->node = (AthrillDeviceNode){.path = "/mcasp", .ops = &node, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	void *instance;
	if (model->create(&create, &instance) != 0 || model->connect(instance, &connect) != 0) {
		part_fail("the model does not start");
	}
	w->mcasp = instance;
	w->pruss.world = w;
	for (unsigned i = 0; i < w->p.count; i++) {
		w->port[i].port = (Port){w, i};
		AthrillDeviceNode n = {.ops = &child, .context = &w->port[i].port};
		if (mcasp_attach(w->mcasp, &n, &ops, &w->port[i].port, &w->port[i].offer, &w->port[i].peer) != 0) {
			part_fail("the child does not attach");
		}
	}
	if (w->p.linked) {
		mcasp_link(w->mcasp, &w->pruss);
	}
	if (model->reset(w->mcasp) != 0) {
		part_fail("reset");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->mcasp);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->mcasp; }

static void carry(void *from, void *to)
{
	World *a = from, *b = to;
	b->clock = a->clock;
	b->p.linked = a->p.linked;
	if (b->p.linked) {
		mcasp_link(b->mcasp, &b->pruss);
	}
	b->pruss.time = a->pruss.time;
	b->pruss.level = a->pruss.level;
	for (unsigned i = 0; i < a->p.count; i++) {
		b->port[i].child = a->port[i].child;
	}
}

static unsigned size(unsigned op)
{
	return op == BYTE || op == PUT ? 1U : op == HALF || op == SET ? 2U : 4U;
}

static uint64 apply(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	unsigned i = (unsigned)e->a;
	uint64 value = 0;
	w->clock = clock;
	switch (e->op) {
	case TICK: {
		AthrillDeviceTickResult result = {0};
		model->tick(w->mcasp, clock, &result);
		if (!result.can_skip || result.contract != (w->p.linked ? ATHRILL_DEVICE_TICK_NONE : ATHRILL_DEVICE_TICK_DEADLINE)) {
			part_fail("tick contract");
		}
		return result.next_event_interval;
	}
	case ADVANCE:
		if (w->p.linked) {
			pruss_sync(&w->pruss, clock);
		} else {
			mcasp_advance(w->mcasp, clock);
		}
		return mcasp_deadline(w->mcasp);
	case PRU_READ:
	case PRU_WRITE: {
		uint32 word = (uint32)e->b;
		pruss_sync(&w->pruss, clock);
		if (!mcasp_transfer(w->mcasp, 0x1000U + i, (uint8 *)&word, 4, e->op == PRU_READ)) {
			part_fail("PRU access");
		}
		return e->op == PRU_READ ? word : 0;
	}
	case READ:
	case BYTE:
	case HALF:
		if (model->mmio->read(w->mcasp, 0x1000U + i, size(e->op), &value) != 0) {
			part_fail("read");
		}
		return value;
	case WRITE:
	case PUT:
	case SET:
		return (uint64)model->mmio->write(w->mcasp, 0x1000U + i, size(e->op), e->b);
	case OFFER:
		return (uint64)w->port[i].offer(w->port[i].peer, (uint8)e->b);
	case BAUD:
		return (uint64)mcasp_baud(w->port[i].peer, (uint32)e->b);
	case FAIL:
		w->port[i].child.fail = e->b != 0;
		return 0;
	case REPLY:
		w->port[i].child.reply = (uint8)e->b;
		return 0;
	case RESET:
		return (uint64)model->reset(w->mcasp);
	case WIRE:
	case GATE:
		mcasp_advance(w->mcasp, clock);
		return 0;
	case LINK:
		w->p.linked = TRUE;
		mcasp_link(w->mcasp, &w->pruss);
		return 0;
	case SHOW: {	/* what no caller of the part can read: a message on stderr, the end of the last byte */
		PartX *saved = part_save(w);
		value = part_value(saved, i ? i == 1U ? "completion_time" : "completion_time[1]" : "warnings");
		part_free(saved);
		return value;
	}
	default:
		return 0;	/* D2, outside the links */
	}
}

/* F, line by line */

#define LINES(X) X(Z01) X(Z02) X(Z03) X(Z04) X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07) X(V08) X(V09) X(V10) X(V11) \
	X(G01) X(G02) X(G03) X(G04) X(G05) X(G06) X(G07) X(G08) X(P01) X(P02) X(P03) X(P04) X(P05) X(P06) X(P07) \
	X(B01) X(B02) X(B03) X(B04) X(B05) X(B06) X(F01) X(F02) X(F03) X(F04) X(T01) X(T02) X(T03) X(T04) X(T05) \
	X(T06) X(T07) X(T08) X(T09) X(T10) X(I01) X(I02) X(I03) X(I04) X(J01) X(J02) X(J03) \
	X(U01) X(U02) X(U03) X(U04) X(U05) X(U06) X(U07) X(U08) X(U09) \
	X(K01) X(K02) X(K03) X(K04) X(K05) X(K06) X(K07) X(K08) X(K09) X(K10) X(K11) X(K12) X(K13) X(K14) \
	X(K15) X(K16) X(K17) X(K18)
PART_LINES(LINES);

typedef struct {
	uint64 start, end;
	uint32 rate;
	uint8 data;
} Character;

typedef struct {
	uint64 start, due, freeX, freeR, completed, completion_time;
	uint32 baud, rate;
	unsigned j, count;
	uint8 data;
	std_bool level;
	Character q[QUEUE];
	Child child;
} Peer;

typedef struct {
	uint64 start, edge, due;
	unsigned w, m, l, D, slot, bit, cursor, skip;
	uint32 ready, active, shift[PINS];
	std_bool preload, zero, first, request;
} Stream;

typedef struct {
	uint32 reg[WORDS], pins, warnings;
	Stream stream[2];
	Peer peers[2];
	uint64 now, call;	/* call: the clock of the call from outside */
	std_bool irq;
	/* P and the outside levels */
	P p;
	unsigned known;
	uint32 wire;
	uint64 breaking;
	std_bool gate, supplied;
} F;

#define REG(f, a) ((f)->reg[(a) / 4U])
#define BANK(f, d, a) REG(f, RG + 0x40U * (d) + (a))
#define ROLE(f, i) REG(f, SR + 4U * (i))
#define BUF(f, d, i) REG(f, ((d) == X ? XB : RB) + 4U * (i))
#define CODE(f, bit) (((f)->known & (bit)) != 0U)
#define LIVE(f, d, s) ((BANK(f, d, TDM) & (1U << (s))) != 0U)
#define MSB(f, d) ((BANK(f, d, FMT) & 0x8000U) != 0U)
#define NAMED(f, d) ((BANK(f, d, FMT) & 8U) != 0U)
#define PIN_MASK 0xfe00ffffU

static unsigned g(const F *f, unsigned d) { return (REG(f, GBL) >> (8U * d)) & 31U; }
static unsigned next_slot(const Stream *s) { return s->slot + 1U < s->m ? s->slot + 1U : 0U; }
static unsigned delay(const F *f, const Stream *s)
{
	return s->slot || (!s->first && s->m && !CODE(f, N6)) ? 0U : s->l;
}

static uint32 active(const F *f, unsigned d)
{
	uint32 pins = 0;
	for (unsigned i = 0; i < PINS; i++) {
		if ((ROLE(f, i) & 3U) == (d == X ? 1U : 2U)) {
			pins |= 1U << i;
		}
	}
	return pins;
}

static uint32 reverse(uint32 v)
{
	uint32 r = 0;
	for (unsigned i = 0; i < 32; i++) {
		r = (r << 1) | (v & 1U);
		v >>= 1;
	}
	return r;
}

static uint32 rotate(uint32 v, uint32 fmt)
{
	unsigned r = 4U * (fmt & 7U);
	return r ? (v >> r) | (v << (32U - r)) : v;
}

static uint32 mask(uint32 v, uint32 fmt, uint32 bits)
{
	unsigned pad = (fmt >> 13) & 3U;
	std_bool fill = pad == 1U || (pad == 2U && ((v >> ((fmt >> 8) & 31U)) & 1U));
	return (v & bits) | (fill ? ~bits : 0U);
}

static uint32 out(const F *f, uint32 v)
{
	uint32 fmt = BANK(f, X, FMT);
	v = rotate(mask(v, fmt, BANK(f, X, MASK)), fmt);
	return MSB(f, X) && !CODE(f, N13) ? reverse(v) : v;
}

static uint32 read_data(const F *f, uint32 v)
{
	uint32 fmt = BANK(f, R, FMT);
	if (MSB(f, R) && !CODE(f, N2)) {
		v = reverse(v);
	}
	return mask(rotate(v, fmt), fmt, BANK(f, R, MASK));
}

static uint32 sources(uint32 flags)
{
	return (flags & 0x37U) | ((flags & 64U) << 1) | ((flags & 128U) >> 4);
}

static std_bool enabled(const F *f, unsigned d)
{
	return (sources(BANK(f, d, STAT)) & BANK(f, d, INTCTL)) != 0U;
}

static void interrupt(F *f)
{
	for (unsigned d = R; d <= X; d++) {
		if (enabled(f, d) && !f->stream[d].request) {
			L(I02);
			f->stream[d].request = TRUE;	/* D4, no separate pulse */
		}
	}
	std_bool level = enabled(f, R) || enabled(f, X);
	if (level != f->irq) {
		L(I04);
		f->irq = level;
		if (f->p.linked) {
			part_output('p', level);
		}
		part_output('i', level);
	}
}

static void request(F *f, unsigned d)
{
	L(I01);
	BANK(f, d, STAT) |= 32U;	/* D2, no DMA wire */
}

static void ready(F *f, unsigned d, uint32 pins)
{
	L(K15);
	Stream *s = &f->stream[d];
	s->ready = pins & s->active;
	if (s->ready) {
		request(f, d);
	} else {
		BANK(f, d, STAT) &= ~48U;
	}
	interrupt(f);
}

static uint64 up(uint64 n, uint64 d) { return n / d + (n % d != 0U); }
static uint64 frame(const F *f, uint32 baud) { return up(10ULL * f->p.H, baud); }

static uint64 sample_time(const F *f, const Peer *p)
{
	return p->start + up((2ULL * p->j + 1U) * f->p.H, 2ULL * p->rate);
}

static void trim(Peer *p, uint64 now)
{
	while (p->count && p->q[0].end <= now) {
		memmove(p->q, p->q + 1, --p->count * sizeof(*p->q));
	}
}

static std_bool incoming(F *f, Peer *p)
{
	L(U08);
	trim(p, f->now);
	if (f->breaking > f->now) {
		return FALSE;
	}
	if (!p->count || f->now < p->q[0].start) {
		return TRUE;
	}
	const Character *c = p->q;
	unsigned j = (unsigned)((f->now - c->start) * c->rate / f->p.H);
	return j == 9U || (j && ((c->data >> (j - 1U)) & 1U));
}

static uint32 levels(F *f)
{
	L(J01);
	L(K13);
	uint32 dir = REG(f, PDIR), gpio = REG(f, PFUNC);
	uint32 pins = (f->pins & ~gpio) | (REG(f, PDOUT) & gpio);
	uint32 v = (pins & dir) | (f->wire & ~dir & (CODE(f, N9) ? 0xffffU : PIN_MASK));
	for (unsigned i = 0; i < f->p.count; i++) {
		uint32 bit = 1U << (2U - i);
		if (!(dir & bit) && !incoming(f, &f->peers[i])) {
			v &= ~bit;
		}
	}
	return v;
}

static void idle(F *f, uint32 pins)
{
	L(J02);
	for (unsigned i = 0; i < PINS; i++) {
		uint32 bit = 1U << i;
		if (pins & bit) {
			if ((ROLE(f, i) & 12U) == 8U) {
				f->pins &= ~bit;
			} else {
				f->pins |= bit;
			}
		}
	}
}

static void drive(F *f)
{
	L(K14);
	uint32 v = levels(f);
	for (unsigned i = 0; i < f->p.count; i++) {
		L(J03);
		Peer *p = &f->peers[i];
		std_bool level = f->gate || ((v >> (4U - i)) & 1U);
		if (p->level && !level && p->due == PART_NO_CLOCK) {
			L(U01);
			p->start = f->now;
			p->rate = p->baud;
			p->j = p->data = 0;
			p->due = sample_time(f, p);
		}
		p->level = level;
	}
}

static void reset(F *f)
{
	L(Z01);
	memset(f->reg, 0, sizeof(f->reg));
	memset(f->stream, 0, sizeof(f->stream));
	f->stream[R].due = f->stream[X].due = PART_NO_CLOCK;
	L(Z02);
	if (!CODE(f, N1)) {
		BANK(f, R, ACLK) = 0x20;
		BANK(f, X, ACLK) = 0x60;
		BANK(f, R, AHCLK) = BANK(f, X, AHCLK) = 0x8000;
	}
	L(Z03);
	L(K17);
	f->pins = 0xffff;
	f->now = 0;
	interrupt(f);
	L(Z04);
	for (unsigned i = 0; i < f->p.count; i++) {
		Peer *p = &f->peers[i];
		*p = (Peer){.baud = p->baud, .due = PART_NO_CLOCK, .level = TRUE, .child = p->child};
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;
	*f = (F){.p = parameters(config), .wire = PIN_MASK};
	for (unsigned i = 0; i < f->p.count; i++) {
		f->peers[i].baud = f->p.baud;
	}
	/* The first reset also has the selected defaults. */
	f->stream[R].due = f->stream[X].due = PART_NO_CLOCK;
	f->pins = 0xffff;
	for (unsigned i = 0; i < f->p.count; i++) {
		f->peers[i].due = PART_NO_CLOCK;
		f->peers[i].level = TRUE;
	}
}

static uint64 due(const void *context)
{
	const F *f = context;
	L(K06);
	uint64 t = f->stream[R].due;
	if (f->stream[X].due < t) {
		t = f->stream[X].due;
	}
	for (unsigned i = 0; i < f->p.count; i++) {
		if (f->peers[i].due < t) {
			t = f->peers[i].due;
		}
	}
	return t;
}

static uint64 edge_time(const F *f, const Stream *s)
{
	L(K06);
	return s->start + up((s->edge + 2ULL * s->D * s->skip) * f->p.H, 2ULL * f->p.A);
}

static uint64 units(const F *f, const Stream *s)
{
	return (f->now - s->start) * 2ULL * f->p.A / f->p.H;
}

static unsigned position(const F *f, unsigned d, unsigned j)
{
	const Stream *s = &f->stream[d];
	if (d == R && !CODE(f, N2)) {
		return 32U - s->w + j;
	}
	return MSB(f, d) && (d == R || CODE(f, N13)) ? s->w - 1U - j : j;
}

static std_bool can_skip(const F *f, unsigned d, unsigned j)
{
	const Stream *s = &f->stream[d];
	if (d == R) {
		if (f->supplied || (REG(f, PDIR) & s->active) || (!j && (!NAMED(f, R) || (!s->slot && !(BANK(f, R, STAT) & 64U))))) {
			return FALSE;
		}
		for (unsigned i = 0; i < f->p.count; i++) {
			if (f->peers[i].count) {
				return FALSE;
			}
		}
		return TRUE;
	}
	if (!j) {
		return FALSE;
	}
	for (unsigned i = 0; i < PINS; i++) {
		if (s->active & (1U << i)) {
			uint32 v = s->shift[i];
			for (unsigned k = j; k < s->w; k++) {
				unsigned bit = position(f, X, k);
				if (((v >> bit) ^ (f->pins >> i)) & 1U) {
					return FALSE;
				}
			}
		}
	}
	return TRUE;
}

static void schedule_bits(F *f, unsigned d)
{
	L(K10);
	Stream *s = &f->stream[d];
	unsigned l = delay(f, s);
	s->skip = 0;
	if (LIVE(f, d, s->slot) && s->bit >= l && s->bit + 1U < s->w + l && can_skip(f, d, s->bit - l)) {
		s->skip = s->w + l - s->bit - 1U;
	}
	s->due = edge_time(f, s);
}

static void schedule(F *f, unsigned d)
{
	Stream *s = &f->stream[d];
	if (!s->D || s->due != PART_NO_CLOCK) {
		return;
	}
	if (!s->m) {
		L(F01);
		if (CODE(f, N8) ? (BANK(f, d, STAT) & 32U) : (s->ready && !s->preload)) {
			return;
		}
	}
	L(K05);
	uint64 clock = units(f, s);
	if (s->edge <= clock) {
		uint64 period = 2ULL * s->D;
		s->edge = clock - clock % period + (d == R ? s->D : period);
		if (s->edge <= clock) {
			s->edge += period;
		}
	}
	schedule_bits(f, d);
}

static void load_x(F *f)
{
	Stream *s = &f->stream[X];
	if (s->ready) {
		L(B01);
		BANK(f, X, STAT) |= 1U;
		s->zero = !CODE(f, N4);
	}
	L(B02);
	for (unsigned i = 0; i < PINS; i++) {
		if (s->active & (1U << i)) {
			uint32 v = BUF(f, X, i);
			s->shift[i] = s->zero ? 0 : CODE(f, N3) ? out(f, v) : v;
		}
	}
	L(B03);
	if (CODE(f, N5)) {
		ready(f, X, s->active);
	} else {
		s->ready = s->active;
	}
}

static void finish_r(F *f)
{
	Stream *s = &f->stream[R];
	if (s->ready) {
		L(B04);
		BANK(f, R, STAT) |= 1;
	}
	L(B05);
	for (unsigned i = 0; i < PINS; i++) {
		if (s->active & (1U << i)) {
			uint32 v = s->shift[i];
			BUF(f, R, i) = CODE(f, N3) ? read_data(f, v) : v;
		}
	}
	L(B06);
	ready(f, R, s->active);
	if (!next_slot(s)) {
		BANK(f, R, STAT) |= 16;
	}
}

static void begin_slot(F *f, unsigned d, std_bool live)
{
	Stream *s = &f->stream[d];
	L(T01);
	if (live || !CODE(f, N7)) {
		s->cursor = 0;
	}
	if (!s->slot && (live || !CODE(f, N6))) {
		L(F02);
		BANK(f, d, STAT) |= 64;
	}
	if (live) {
		L(K07);
		if (d == X) {
			L(T02);
			if (!s->preload) {
				load_x(f);
			}
			s->preload = FALSE;
		} else {
			L(T03);
			for (unsigned i = 0; i < PINS; i++) {
				if (s->active & (1U << i)) {
					s->shift[i] = 0;
				}
			}
		}
	}
	if (d == X && s->m && LIVE(f, X, next_slot(s))) {
		L(T04);
		if (!CODE(f, N5)) {
			request(f, X);
			if (next_slot(s) == s->m - 1U) {
				BANK(f, X, STAT) |= 16;
			}
		}
	} else if (d == X && !s->m && live) {
		L(T09);
		if (!CODE(f, N5)) {
			request(f, X);
		}
	}
	interrupt(f);
}

static void skipped(F *f, unsigned d, unsigned count)
{
	if (!count) {
		return;
	}
	L(K11);
	Stream *s = &f->stream[d];
	if (d == R) {
		unsigned j = s->bit - delay(f, s);
		if (!j) {
			begin_slot(f, R, TRUE);
		}
		for (unsigned i = 0; i < PINS; i++) {
			if (s->active & (1U << i)) {
				for (unsigned k = 0; k < count; k++) {
					s->shift[i] |= 1U << position(f, R, j + k);
				}
			}
		}
	}
	s->edge += 2ULL * s->D * count;
	s->bit += count;
	s->skip -= count;
}

static void flush(F *f, unsigned d)
{
	L(K12);
	Stream *s = &f->stream[d];
	if (s->skip) {
		uint64 clock = units(f, s);
		if (clock >= s->edge) {
			uint64 k = 1U + (clock - s->edge) / (2U * s->D);
			skipped(f, d, k < s->skip ? (unsigned)k : s->skip);
		}
		s->skip = 0;
		s->due = edge_time(f, s);
	}
}

static void shift(F *f, unsigned d)
{
	Stream *s = &f->stream[d];
	skipped(f, d, s->skip);
	unsigned l = delay(f, s);
	std_bool live = LIVE(f, d, s->slot);
	if (!s->bit && !s->slot && l) {
		L(F03);
	}
	if (s->bit == l) {
		begin_slot(f, d, live);
	}
	if (!CODE(f, N6) && s->m && !next_slot(s) && s->l && s->bit + s->l == s->w) {
		L(F04);
		L(F02);
		BANK(f, d, STAT) |= 64;
		interrupt(f);
	}
	L(K08);
	if (live && s->bit >= l) {
		unsigned bit = position(f, d, s->bit - l);
		uint32 v = d == R ? levels(f) : 0;
		for (unsigned i = 0; i < PINS; i++) {
			if (s->active & (1U << i)) {
				if (d == X) {
					L(T05);
					v |= ((s->shift[i] >> bit) & 1U) << i;
				} else {
					L(T06);
					s->shift[i] |= ((v >> i) & 1U) << bit;
				}
			}
		}
		if (d == X) {
			f->pins = (f->pins & ~s->active) | v;
			drive(f);
		}
	} else if (d == X) {
		idle(f, s->active);
		drive(f);
	}
	L(K09);
	L(T10);
	s->edge += 2ULL * s->D;
	if (++s->bit < s->w + l) {
		schedule_bits(f, d);
		return;
	}
	if (d == R && live) {
		L(T07);
		finish_r(f);
	}
	L(T08);
	if (!s->m && live && s->ready) {
		BANK(f, d, STAT) |= 2;
	}
	s->bit = 0;
	s->slot = next_slot(s);
	s->first = FALSE;
	if (!s->slot && live && s->ready && d == X && CODE(f, N5)) {
		BANK(f, X, STAT) |= 16;
	}
	s->due = PART_NO_CLOCK;
	schedule(f, d);
	interrupt(f);
}

static void advance(F *f, uint64 T);

static sint32 offer(F *f, unsigned i, uint8 v, uint64 T)
{
	L(K01);
	L(U06);
	advance(f, T);
	Peer *p = &f->peers[i];
	trim(p, f->now);
	flush(f, R);
	uint64 start = p->freeR > f->now ? p->freeR : f->now;
	uint64 length = frame(f, p->baud);
	if (p->count == QUEUE || start > UINT64_MAX - length) {
		return -1;
	}
	p->freeR = start + length;
	p->q[p->count++] = (Character){start, p->freeR, p->baud, v};
	p->completed++;
	p->completion_time = p->freeR;
	return 0;
}

static void deliver(F *f, unsigned i)
{
	Peer *p = &f->peers[i];
	L(U05);
	L(K16);
	p->due = PART_NO_CLOCK;
	uint64 start = p->freeX > p->start ? p->freeX : p->start;
	uint64 length = frame(f, p->baud);
	if (start > UINT64_MAX - length) {
		return;
	}
	part_output(i ? 'b' : 'a', p->data);
	if (p->child.reply) {
		uint8 reply = p->child.reply;
		p->child.reply = 0;
		part_output('r', offer(f, i, reply, CODE(f, N10) ? f->call : f->now) != 0);
	}
	if (!p->child.fail) {
		p->freeX = start + length;
		p->completed++;
		p->completion_time = p->freeX;
	}
}

static void sample(F *f, unsigned i)
{
	Peer *p = &f->peers[i];
	if (!p->j) {
		L(U02);
		if (p->level) {
			p->due = PART_NO_CLOCK;
			return;
		}
	} else if (p->j < 9U) {
		L(U03);
		p->data |= (uint8)(p->level << (p->j - 1U));
	} else {
		L(U04);
		if (!p->level) {
			p->due = PART_NO_CLOCK;
		} else if (CODE(f, N10) || p->j == 10U) {
			deliver(f, i);
		} else {
			p->j++;
			p->due = p->start + frame(f, p->rate);
		}
		return;
	}
	p->j++;
	p->due = sample_time(f, p);
}

static void advance(F *f, uint64 T)
{
	L(K02);
	while (due(f) <= T) {
		f->now = due(f);
		for (unsigned i = 0; i < f->p.count; i++) {
			if (f->peers[i].due == f->now) {
				sample(f, i);
			}
		}
		for (unsigned d = R; d <= X; d++) {
			if (f->stream[d].due == f->now) {
				shift(f, d);
			}
		}
	}
	f->now = T;
}

static void warn(F *f, unsigned bit)
{
	L(K18);
	f->warnings |= bit;
}

static void configure(F *f, unsigned d, unsigned old)
{
	L(K03);
	Stream *s = &f->stream[d];
	unsigned control = g(f, d);
	uint32 pins = active(f, d), changed = pins ^ s->active, added = pins & changed;
	s->active = pins;
	if (control & ~old & 3U) {
		L(G02);
	}
	if ((control & 3U) != 3U) {
		L(G03);
	}
	if (!(control & 4U)) {
		L(G04);
		ready(f, d, 0);
	} else if (!(old & 4U) || added) {
		L(G05);
		ready(f, d, d == R ? 0U : (old & 4U) ? s->ready | added : pins);
	} else if (s->ready & ~pins) {
		ready(f, d, s->ready);
	}
	if (!(control & 8U)) {
		L(G06);
		s->preload = s->zero = FALSE;
	} else if (!(old & 8U)) {
		L(G07);
		if (d == X && LIVE(f, X, 0) && !CODE(f, N3)) {
			load_x(f);
			s->preload = TRUE;
			request(f, X);
			interrupt(f);
		} else if (d == X && s->ready) {
			BANK(f, X, STAT) |= 1U;
			interrupt(f);
		}
	}
	L(G08);
	if ((control & 28U) != 28U || !pins) {
		s->due = PART_NO_CLOCK;
		s->slot = s->bit = s->cursor = s->D = 0;
		if (d == X) {
			idle(f, pins | changed);
		}
		return;
	}
	if (!s->D) {
		L(K04);
		unsigned clock = d == R && !(BANK(f, X, ACLK) & 64U) ? X : d;
		uint32 fmt = BANK(f, d, FMT), afs = BANK(f, d, AFS);
		uint32 a = BANK(f, clock, ACLK), h = BANK(f, clock, AHCLK);
		unsigned w = 2U * (1U + ((fmt >> 4) & 15U)), m = (afs >> 7) & 511U, l = (fmt >> 16) & 3U;
		if (w < 8U || w % 4U || m == 1U || m > 32U || l == 3U || (fmt & 0x6000U) == 0x6000U) {
			warn(f, 1);
			return;
		}
		if (!(a & 32U) || !(h & 0x8000U) || !(afs & 2U)) {
			warn(f, 2);
			return;
		}
		s->w = w;
		s->m = m;
		s->l = l;
		s->D = (1U + ((g(f, clock) & 1U) ? a & 31U : 0U)) * (1U + ((g(f, clock) & 2U) ? h & 4095U : 0U));
		s->start = f->now;
		s->edge = 0;
		s->first = TRUE;
	}
	schedule(f, d);
}

static uint32 service(F *f, unsigned d, unsigned a, uint32 v, uint32 lanes)
{
	Stream *s = &f->stream[d];
	unsigned i;
	if ((a == DMA) == NAMED(f, d)) {
		L(P01);
		return 0;
	}
	if (a != DMA) {
		L(P02);
		i = (a - (d == X ? XB : RB)) / 4U;
	} else {
		L(P03);
		for (i = s->cursor; i < PINS && !(s->active & (1U << i)); i++) {
		}
		if (i == PINS) {
			L(P04);
			s->cursor = PINS;
			BANK(f, d, STAT) |= 128;
			interrupt(f);
			return 0;
		}
		s->cursor = i + 1U;
	}
	if (d == X) {
		L(P05);
		v = (BUF(f, X, i) & ~lanes) | (v & lanes);
		BUF(f, X, i) = CODE(f, N3) ? v : out(f, v);
	} else {
		L(P06);
		v = BUF(f, R, i);
		if (!CODE(f, N3)) {
			v = read_data(f, v);
		}
	}
	L(K15);
	s->ready &= ~(1U << i);
	if (!s->ready) {
		L(P07);
		ready(f, d, 0);
	}
	schedule(f, d);
	return v;
}

static uint32 read_word(F *f, unsigned a)
{
	if (a == REV || a == GBL) {
		L(V01);
		return a == REV && !CODE(f, N1) ? 0x44300a02 : REG(f, a);
	}
	if (a == RG || a == XG) {
		L(V02);
		return REG(f, GBL);
	}
	if (a >= PFUNC && a <= PDIN) {
		L(V03);
		return a == PDIN ? levels(f) : REG(f, a);
	}
	if (a == DMA || (a >= RB && a < RB + 64)) {
		return service(f, R, a, 0, 0);
	}
	L(V04);
	unsigned d = a >= XG;
	Stream *s = &f->stream[d];
	if (a == RG + 0x40U * d + STAT) {
		uint32 v = REG(f, a);
		return v | (s->slot % 2U ? 0U : 8U) | (v & 0x87U ? 0x100U : 0U);
	}
	if (a == RG + 0x40U * d + SLOT) {
		return d == X && !s->D && !CODE(f, N1) ? 0x17f : s->slot;
	}
	if (a >= SR && a < SR + 64) {
		unsigned i = (a - SR) / 4U;
		return ROLE(f, i) | ((f->stream[X].ready >> i & 1U) << 4) | ((f->stream[R].ready >> i & 1U) << 5);
	}
	if ((a == RG + EVT || a == XG + EVT) && !CODE(f, N12)) {
		return 0;
	}
	return REG(f, a);
}

static uint32 fields(unsigned a)
{
	static const uint32 masks[] = {UINT32_MAX, 0x3ffff, 0xff93, 0xbf, 0xcfff, UINT32_MAX, 0xbf};
	if (a >= PFUNC && a <= PDOUT) {
		return PIN_MASK;
	}
	if (a == XG + ACLK) {
		return 0xff;
	}
	if ((a > RG && a <= RG + INTCTL) || (a > XG && a <= XG + INTCTL)) {
		return masks[(a - RG - 4U) % 0x40U / 4U];
	}
	return UINT32_MAX;
}

static void write_word(F *f, unsigned a, uint32 v, uint32 lanes)
{
	std_bool status = a == RG + STAT || a == XG + STAT;
	if (a == RG + STAT && (v & 64U)) {
		flush(f, R);
	} else if (a < SR + 64 && !status) {
		flush(f, R);
		flush(f, X);
	}
	if (a == GBL || a == RG || a == XG) {
		L(V10);
		unsigned r = g(f, R), x = g(f, X);
		L(V11);
		lanes &= a == GBL ? 0x1f1fU : a == RG ? 31U : 0x1f00U;
		L(G01);
		REG(f, GBL) = (REG(f, GBL) & ~lanes) | (v & lanes);
		configure(f, R, r);
		configure(f, X, x);
		drive(f);
	} else if (status) {
		L(V09);
		REG(f, a) &= ~(v & 0xf7U);
		L(I03);
		unsigned d = a == XG + STAT;
		f->stream[d].request = FALSE;
		interrupt(f);
		schedule(f, d);
	} else if (a == DMA || (a >= XB && a < XB + 64)) {
		service(f, X, a, v, lanes);
	} else if (a >= SR && a < SR + 64) {
		L(V07);
		unsigned i = (a - SR) / 4U;
		uint32 role = ((REG(f, a) & ~lanes) | v) & 15U;
		REG(f, a) = role;
		if ((role & 3U) == 3U || (role & 12U) == 4U) {
			warn(f, 4);
		}
		configure(f, R, g(f, R));
		configure(f, X, g(f, X));
		if (!(role & 3U)) {
			idle(f, 1U << i);
		}
		drive(f);
	} else if (a == PDIN || a == PDCLR) {
		L(V06);
		if (a == PDIN) {
			REG(f, PDOUT) |= v & (CODE(f, N11) ? UINT32_MAX : PIN_MASK);
		} else {
			REG(f, PDOUT) &= ~v;
		}
		drive(f);
	} else {
		L(V08);
		if (a == RG + SLOT || a == XG + SLOT || (a == REV && !CODE(f, N1))) {
			return;
		}
		if (!CODE(f, N11)) {
			v &= fields(a);
		}
		if ((a == RG + EVT || a == XG + EVT) && !CODE(f, N12)) {
			v = 0;
		}
		REG(f, a) = (REG(f, a) & ~lanes) | v;
		if (a >= PFUNC && a <= PDOUT) {
			L(V05);
			drive(f);
		} else if (a == RG + INTCTL || a == XG + INTCTL) {
			interrupt(f);
		} else if (REG(f, a) && (a == 0x48 || a == 0x4c || a == 0x50 || a == 0x1000 || a == 0x1008)) {
			warn(f, 8);
		}
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 T, unsigned known)
{
	F *f = context;
	f->known = known;
	f->call = T;
	unsigned i = (unsigned)e->a;
	uint32 v = (uint32)e->b;
	switch (e->op) {
	case RESET:
		reset(f);
		return 0;
	case TICK:
		if (f->p.linked) {
			return 0;
		}
		advance(f, T);
		return due(f) == PART_NO_CLOCK ? PART_NO_CLOCK : due(f) - T;
	case ADVANCE:
		/* The PRUSS moves the McASP to each edge, and to T only for an access */
		while (f->p.linked && due(f) <= T) {
			advance(f, due(f));
		}
		if (!f->p.linked) {
			advance(f, T);
		}
		return due(f);
	case OFFER:
		return (uint64)offer(f, i, (uint8)v, T);
	case BAUD:
		L(U07);
		if (!v || v > f->p.H || v > UINT32_MAX / 2U) {
			return (uint64)-1;
		}
		f->peers[i].baud = v;
		return 0;
	case FAIL:
		f->peers[i].child.fail = v != 0;
		return 0;
	case REPLY:
		f->peers[i].child.reply = (uint8)v;
		return 0;
	case LINK:
		f->p.linked = TRUE;
		return 0;
	case SHOW:
		return i ? f->peers[i - 1U].completion_time : f->warnings;
	case GATE:
		advance(f, T);
		f->gate = !known && v;
		drive(f);
		return 0;
	case BREAK:
		L(U09);
		if (!known) {
			f->breaking = T + v;
		}
		return 0;
	case WIRE:
		advance(f, T);
		/* D2, the test fixture supplies outside levels only to F. */
		if (!known) {
			flush(f, R);
			f->supplied = TRUE;
			f->wire = (f->wire & ~i) | (v & i);
		}
		return 0;
	default:
		break;
	}
	L(K01);
	advance(f, T);
	unsigned at = 8U * (i & 3U);
	uint32 lanes = UINT32_MAX >> (32U - 8U * size(e->op));
	if (e->op == READ || e->op == BYTE || e->op == HALF || e->op == PRU_READ) {
		return (read_word(f, i & ~3U) >> at) & lanes;
	}
	write_word(f, i & ~3U, (v & lanes) << at, lanes << at);
	return 0;
}

/* X in save order */

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "now", f->now);
	for (unsigned i = 0; i < WORDS; i++) {
		part_x(to, "registers", f->reg[i]);
	}
	part_x(to, "pins", f->pins);
	part_x(to, "warnings", f->warnings);
	part_x(to, "interrupt", f->irq);
	for (unsigned d = R; d <= X; d++) {
		const Stream *s = &f->stream[d];
		part_x(to, "stream.start", s->start);
		part_x(to, "stream.edge", s->edge);
		part_x(to, "stream.due", s->due);
		part_x(to, "stream.width", s->w);
		part_x(to, "stream.slots", s->m);
		part_x(to, "stream.slot", s->slot);
		part_x(to, "stream.bit", s->bit);
		part_x(to, "stream.delay", s->l);
		part_x(to, "stream.cursor", s->cursor);
		part_x(to, "stream.skipped", s->skip);
		part_x(to, "stream.divider", s->D);
		part_x(to, "stream.active", active(f, d));
		part_x(to, "stream.ready", s->ready);
		for (unsigned i = 0; i < PINS; i++) {
			if (s->D) {
				part_x(to, "stream.shift", s->shift[i]);
			} else {
				part_x_any(to, "stream.shift");
			}
		}
	}
	for (unsigned i = 0; i < f->p.count; i++) {
		const Peer *p = &f->peers[i];
		part_x(to, "peers.count", p->count);
		for (unsigned j = 0; j < p->count; j++) {
			const Character *c = &p->q[j];
			part_x(to, "peers.queue.start", c->start);
			part_x(to, "peers.queue.end", c->end);
			part_x(to, "peers.queue.baud", c->rate);
			part_x(to, "peers.queue.data", c->data);
		}
		part_x(to, "peers.sample", p->j);
		part_x(to, "peers.baud", p->baud);
		if (p->due != PART_NO_CLOCK) {
			part_x(to, "peers.receiving_baud", p->rate);
			part_x(to, "peers.start", p->start);
		} else {
			part_x_any(to, "peers.receiving_baud");
			part_x_any(to, "peers.start");
		}
		part_x(to, "peers.due", p->due);
		part_x(to, "peers.data", p->data);
		part_x(to, "peers.level", p->level);
		part_x(to, "open", TRUE);
		part_x(to, "config.count_kind", 0);
		part_x(to, "config.count", 0);
		part_x(to, "config.circular", FALSE);
		part_x(to, "remaining", 0);
		part_x(to, "completed", p->completed);
		part_x(to, "cycles", 0);
		part_x(to, "completion_time", p->completion_time);
		part_x(to, "half_reported", FALSE);
		for (unsigned d = R; d <= X; d++) {
			part_x(to, "fifo.fill", 0);
			part_x(to, "fifo.overflow", FALSE);
			part_x(to, "fifo.underflow", FALSE);
		}
		part_x(to, "open", TRUE);
		part_x(to, "timing.baud", p->baud);
		part_x(to, "ready_time", p->freeX);
		part_x(to, "ready_time", p->freeR);
	}
}

#define UNCHECKED " accepted by the state function"

static uint64 member(const PartX *saved, const char *name, unsigned i)
{
	char key[64];
	snprintf(key, sizeof(key), "%s[%u]", name, i);
	return part_value(saved, key);
}

static void conditions(const PartX *saved, const void *context, uint64 T)
{
	const F *f = context;
#define V(name) part_value(saved, name)
#define S(name) member(saved, "stream." #name, d)
#define P_(name) member(saved, "peers." #name, i)
#define Q(name) member(saved, "peers.queue." #name, q)
	PART_CHECK(V("now") == f->now && V("now") <= T, "C07" UNCHECKED);
	PART_CHECK(V("interrupt") == (uint64)f->irq, "irq" UNCHECKED);
	PART_CHECK(V("pins") <= 0xffff, "pins");
	PART_CHECK(V("warnings") <= 15, "warnings" UNCHECKED);
	PART_CHECK(V("registers[17]") == REG(f, GBL) && !(V("registers[17]") & ~0x1f1fU), "C01" UNCHECKED);
	unsigned q = 0;
	for (unsigned d = R; d <= X; d++) {
		const Stream *s = &f->stream[d];
		uint64 w = S(width), m = S(slots), slot = S(slot), l = slot ? 0 : S(delay);
		uint64 bit = S(bit), skip = S(skipped), D = S(divider), edge = S(edge), start = S(start), t = S(due);
		PART_CHECK(!(member(saved, "registers", (RG + d * 64U + STAT) / 4U) & ~0xf7U), "C01" UNCHECKED);
		PART_CHECK(S(active) == active(f, d) && S(active) <= 0xffff, "active");
		PART_CHECK(S(ready) <= 0xffff, "ready");
		PART_CHECK(!(S(ready) & ~S(active)) && S(cursor) == s->cursor, "C02" UNCHECKED);
		PART_CHECK(S(cursor) <= PINS, "cursor");
		PART_CHECK(m <= 32 && slot < (m ? m : 1U), "slots");
		PART_CHECK(w <= 32 && S(delay) <= 2 && bit <= 33 && skip <= 31 && D <= 32U * 4096U, "range");
		PART_CHECK(D || (!slot && !bit && t == PART_NO_CLOCK), "C03" UNCHECKED);
		PART_CHECK(D || !skip, "C03, skipped without divider" UNCHECKED);
		PART_CHECK(t == PART_NO_CLOCK || D, "C04");
		PART_CHECK(!(D || skip) || (bit + skip < w + l && (!skip || bit >= l)), "C04");
		PART_CHECK(!D || (w == s->w && m == s->m && S(delay) == s->l && D == s->D), "run" UNCHECKED);
		PART_CHECK(!D || (start <= f->now && edge == s->edge && start == s->start), "edge" UNCHECKED);
		PART_CHECK(t == s->due && (t == PART_NO_CLOCK || t > f->now), "due" UNCHECKED);
		if (D && t != PART_NO_CLOCK) {
			PART_CHECK(t == start + up((edge + 2U * D * skip) * f->p.H, 2U * f->p.A), "edge" UNCHECKED);
		}
		if (D) {
			for (unsigned i = 0; i < PINS; i++) {
				PART_CHECK(member(saved, "stream.shift", d * PINS + i) == s->shift[i], "C05" UNCHECKED);
			}
		}
	}
	for (unsigned i = 0; i < f->p.count; i++) {
		const Peer *p = &f->peers[i];
		uint64 limit = f->p.H < UINT32_MAX / 2U ? f->p.H : UINT32_MAX / 2U;
		PART_CHECK(P_(count) <= QUEUE, "count");
		PART_CHECK(P_(count) == p->count, "C06" UNCHECKED);
		uint64 end = 0;
		for (unsigned j = 0; j < p->count; j++, q++) {
			uint64 start = Q(start), rate = Q(baud);
			PART_CHECK(rate && rate <= limit && Q(end) > start && Q(end) - start <= frame(f, (uint32)rate), "character");
			PART_CHECK(start >= end && rate && Q(end) - start == frame(f, (uint32)rate), "C06" UNCHECKED);
			end = Q(end);
		}
		PART_CHECK(P_(baud) && P_(baud) <= limit && P_(baud) == member(saved, "timing.baud", i), "baud");
		PART_CHECK(P_(sample) <= 9, "sample");
		PART_CHECK(P_(receiving_baud) <= limit && (P_(due) == PART_NO_CLOCK || P_(receiving_baud)), "receiving");
		PART_CHECK(P_(due) == p->due && (p->due == PART_NO_CLOCK || (P_(start) == p->start &&
			P_(receiving_baud) == p->rate && P_(sample) == p->j && P_(data) == p->data)), "C06" UNCHECKED);
		PART_CHECK(member(saved, "ready_time", 2U * i) == p->freeX &&
			member(saved, "ready_time", 2U * i + 1U) == p->freeR, "free time" UNCHECKED);
		for (unsigned d = R; d <= X; d++) {
			uint64 fill = member(saved, "fifo.fill", 2U * i + d);
			PART_CHECK(fill <= 1, "fill");
			PART_CHECK(!fill, "C07" UNCHECKED);
		}
	}
#undef Q
#undef P_
#undef S
#undef V
}

/* The stopped stream can still have a width and an edge. */
#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(always, f != NULL)
WHEN(off, !f->stream[R].D)
WHEN(stopped, !f->stream[R].D && f->stream[R].w == 8 && !f->stream[R].l && f->stream[R].due == PART_NO_CLOCK)
WHEN(running, f->stream[R].D && f->stream[R].due != PART_NO_CLOCK)
WHEN(skipping, f->stream[R].skip != 0)
WHEN(late, f->stream[R].bit == 1 && f->stream[R].skip == 6 && f->stream[R].w == 8 && !f->stream[R].l)
WHEN(lead, f->stream[R].D && !f->stream[R].bit && f->stream[R].l == 2 && !f->stream[R].slot)
WHEN(wide, f->stream[R].m == 32)
WHEN(narrow, f->stream[R].D && f->stream[R].w == 8 && f->stream[R].bit == 7)
WHEN(empty, !f->stream[R].active)
WHEN(peer, f->p.count != 0)
WHEN(taking, f->p.count && f->peers[0].due != PART_NO_CLOCK)
WHEN(queue, f->p.count && f->peers[0].count)
WHEN(two, f->p.count && f->peers[0].count >= 2 && f->peers[0].q[0].start == 0)
WHEN(short_frame, f->p.count && f->peers[0].count && f->peers[0].q[0].end > f->peers[0].q[0].start + 1U)
WHEN(no_irq, !f->irq)

static const PartBad bad[] = {
	{"C01" UNCHECKED, "registers[17]", 0x2000, always},
	{"C01" UNCHECKED, "registers[32]", 8, always},
	{"C02" UNCHECKED, "stream.ready[0]", 1, empty},
	{"C02" UNCHECKED, "stream.cursor[0]", 16, empty},
	{"C03" UNCHECKED, "stream.bit[0]", 1, off},
	{"C03, skipped without divider" UNCHECKED, "stream.skipped[0]", 1, stopped},
	{"C04", "stream.divider[0]", 0, skipping},
	{"C04", "stream.due[0]", 0, off},
	{"C04", "stream.skipped[0]", 1, lead},
	{"C04", "stream.skipped[0]", 7, late},
	{"C04", "stream.bit[0]", 8, narrow},
	{"C04", "stream.width[0]", 0, running},
	{"C05" UNCHECKED, "stream.shift[1]", UINT32_MAX, running},
	{"C06" UNCHECKED, "peers.queue.end", 1, short_frame},
	{"C06" UNCHECKED, "peers.queue.start[1]", 0, two},
	{"C06" UNCHECKED, "peers.data", 255, taking},
	{"C07" UNCHECKED, "now", UINT64_MAX, always},
	{"C07" UNCHECKED, "fifo.fill", 1, peer},
	{"irq" UNCHECKED, "interrupt", 1, no_irq},
	{"warnings" UNCHECKED, "warnings", 16, always},
	{"pins", "pins", 0x10000, always},
	{"slots", "stream.slot[0]", 32, wide},
	{"slots", "stream.slots[0]", 33, running},
	{"range", "stream.width[0]", 33, running},
	{"range", "stream.bit[0]", 34, running},
	{"range", "stream.delay[0]", 3, running},
	{"range", "stream.skipped[0]", 32, skipping},
	{"range", "stream.divider[0]", 131073, running},
	{"active", "stream.active[0]", 0x10000, running},
	{"ready", "stream.ready[0]", 0x10000, running},
	{"cursor", "stream.cursor[0]", 17, running},
	{"edge" UNCHECKED, "stream.edge[0]", UINT64_MAX, running},
	{"edge" UNCHECKED, "stream.start[0]", UINT64_MAX, running},
	{"due" UNCHECKED, "stream.due[0]", 0, running},
	{"count", "peers.count", 65, peer},
	{"character", "peers.queue.baud[0]", 0, queue},
	{"character", "peers.queue.end", UINT64_MAX, queue},
	{"character", "peers.queue.end", 0, queue},
	{"sample", "peers.sample", 33, taking},
	{"receiving", "peers.receiving_baud", 0, taking},
	{"receiving", "peers.receiving_baud", 0x80000000, taking},
	{"baud", "peers.baud", 0, peer},
	{"baud", "timing.baud", 0, peer},
	{"baud", "timing.baud", 1, peer},
	{"fill", "fifo.fill", 2, peer},
	{"free time" UNCHECKED, "ready_time[0]", UINT64_MAX, peer}
};

/* F01 to F24. The two serial clocks have a period of 24 and R starts half a bit earlier. */
#define W(a, v) {0, {WRITE, a, v}, 0, NULL}
#define D(t, a, v) {t, {WRITE, a, v}, 0, NULL}
#define R_(a, v) {0, {READ, a, 0}, v, NULL}
#define A(t, a, v) {t, {READ, a, 0}, v, NULL}
#define OUT(t, a, v, out) {t, {WRITE, a, v}, 0, out}
#define T(t) {t, {TICK, 0, 0}, PART_ANY, NULL}
#define T_(t, v, out) {t, {TICK, 0, 0}, v, out}
#define O(t, v) {t, {OFFER, 0, v}, 0, NULL}
#define B(t, v) {t, {BAUD, 0, v}, 0, NULL}
#define Z {0, {RESET, 0, 0}, 0, NULL}
#define IN(t, v) {t, {WIRE, 6, v}, 0, NULL}
#define PINS_X W(0x18c, 1), W(0x190, 1), W(PDIR, 0x18)
#define PINS_R W(0x184, 2), W(0x188, 2)
#define XCFG(fmt, afs, slots) W(0xa4, 0xff), W(0xa8, fmt), W(0xac, afs), W(0xb0, 0x77), W(0xb4, 0x8000), W(0xb8, slots)
#define RCFG(fmt, afs, slots) W(0x64, 0xff), W(0x68, fmt), W(0x6c, afs), W(0x70, 0x37), W(0x74, 0x8000), W(0x78, slots)
#define XSET PINS_X, XCFG(0x38, 0x102, 3)
#define RSET PINS_R, RCFG(0x3e, 0x102, 3)
#define XRELEASE W(XG, 0x200), W(XG, 0x300), W(XG, 0x700)
#define RRELEASE W(RG, 2), W(RG, 3), W(RG, 7), W(RG, 15), W(RG, 31)
#define FILL(a, b) W(0x20c, a), W(0x210, b)
#define XSTART W(XG, 0xf00), W(XG, 0x1f00)
#define GPIO W(PDOUT, 16), W(PFUNC, 16), W(PDIR, 16)
#define FALL W(PDCLR, 16)
#define TX(t, v) D(t, PDOUT, v)
#define LSB IN(0, 6), IN(24, 6), IN(24, 0), IN(24, 0), IN(24, 0), IN(24, 6), IN(24, 0), IN(24, 6)
#define MSB_A3 IN(0, 6), IN(24, 0), IN(24, 6), IN(24, 0), IN(24, 0), IN(24, 0), IN(24, 6), IN(24, 6)
#define XBIT(t, v) A(t, PDIN, 0xfe000000 | (v))

static const PartStep f01[] = {Z, R_(REV, 0x44300a02), R_(GBL, 0), R_(0x70, 0x20), R_(0xb0, 0x60),
	R_(0x74, 0x8000), R_(0xb4, 0x8000), R_(0x84, 0), R_(0xc4, 0x17f), R_(0x8c, 0), R_(0xcc, 0),
	W(REV, 1), W(0x84, 1), W(0xc4, 1), R_(REV, 0x44300a02), R_(0x84, 0), R_(0xc4, 0x17f)};
static const PartStep f02[] = {XSET, RSET, W(XG, 0x200), R_(XG, 0x200), R_(GBL, 0x200), W(XG, 0x300), R_(GBL, 0x300),
	W(XG, 0x700), R_(GBL, 0x700), R_(0x18c, 0x11), R_(0x190, 0x11), R_(0xc0, 0x28), FILL(0xa3, 0x5c),
	R_(0xc0, 8), W(XG, 0xf00), R_(0xc0, 0x28), W(XG, 0x1f00), RRELEASE, R_(XG, 0x1f1f), R_(RG, 0x1f1f),
	R_(GBL, 0x1f1f), W(RG, 0), R_(GBL, 0x1f00), T(24), W(GBL, 0), R_(GBL, 0)};
static const PartStep f03[] = {PINS_X, XCFG(0x30, 0x102, 3), XRELEASE, W(DMA, 0xa3), R_(0x18c, 1), R_(0x190, 0x11),
	W(DMA, 0x5c), R_(0xc0, 8), W(DMA, 1), R_(0xc0, 0x188), W(0x20c, 1), R_(0x20c, 0xa3), R_(0x210, 0x5c)};
static const PartStep f04[] = {PINS_R, RCFG(0x36, 0x102, 3), W(0xb0, 0x60), RRELEASE,
	IN(0, 2), IN(24, 4), IN(24, 0), IN(24, 0), IN(24, 0), IN(24, 0), IN(24, 4), IN(24, 2),
	A(12, 0x184, 0x22), R_(0x188, 0x22), R_(DMA, 0x81), R_(DMA, 0x42), R_(0x80, 0x40), R_(DMA, 0),
	R_(0x80, 0x1c0), R_(0x284, 0)};
static const PartStep f05[] = {XSET, RSET, XRELEASE, FILL(0xa3, 0), XSTART, RRELEASE, LSB, A(12, 0x284, 0xa3),
	W(GBL, 0), W(0xa8, 0x803a), W(0x68, 0x8038), XRELEASE, FILL(0xa3, 0), XSTART, RRELEASE,
	MSB_A3, A(12, 0x284, 0xa3), W(0x64, 0), R_(0x284, 0)};
static const PartStep bits[] = {XSET, XRELEASE, FILL(0xa3, 0), XSTART,
	XBIT(24, 0xffef), XBIT(24, 0xffef), XBIT(24, 0xffe7), XBIT(24, 0xffe7),
	XBIT(24, 0xffe7), XBIT(24, 0xffef), XBIT(24, 0xffe7), XBIT(24, 0xffef),
	W(GBL, 0), W(0xa8, 0x803a), XRELEASE, FILL(0xa3, 0), XSTART,
	XBIT(24, 0xffef), XBIT(24, 0xffe7), XBIT(24, 0xffef), W(0x20c, 0x5c),
	XBIT(24, 0xffe7), W(PFUNC, 8), W(PDOUT, 8), R_(PDIN, 0xfe00ffef), W(PFUNC, 0), R_(PDIN, 0xfe00ffe7),
	XBIT(24, 0xffe7), XBIT(24, 0xffe7), XBIT(24, 0xffef), XBIT(24, 0xffef), XBIT(24, 0xffe7)};
/* XROT = 0 sends the high byte. The code sends the low one, which S03 needs for a word under way */
static const PartStep msb[] = {XSET, W(0xa8, 0x8038), XRELEASE, FILL(0xa3, 0), XSTART, T(72), W(0x20c, 0x5c),
	XBIT(24, 0xffe7), W(PFUNC, 8), W(PDOUT, 8), R_(PDIN, 0xfe00ffef), W(PFUNC, 0), R_(PDIN, 0xfe00ffe7),
	XBIT(24, 0xffe7), XBIT(24, 0xffe7), XBIT(24, 0xffe7), XBIT(24, 0xffe7), XBIT(24, 0xffe7)};
static const PartStep f06[] = {XSET, W(0xa4, 15), XRELEASE, FILL(0xa5, 0), XSTART,
	XBIT(24, 0xffef), XBIT(24, 0xffe7), XBIT(24, 0xffef), XBIT(24, 0xffe7), XBIT(96, 0xffe7),
	W(0xa8, 0x2038), FILL(0xa5, 0), XBIT(24, 0xffef), XBIT(24, 0xffe7), XBIT(24, 0xffef), XBIT(24, 0xffe7),
	XBIT(24, 0xffff), XBIT(72, 0xffff), RSET, W(0x68, 0x473e), RRELEASE,
	IN(0, 2), IN(24, 0), IN(24, 2), IN(24, 0), IN(24, 0), IN(24, 0), IN(24, 0), IN(24, 2), A(12, 0x284, 0xffffff85)};
static const PartStep f07[] = {PINS_X, PINS_R, W(0x18c, 13), W(0x190, 13), XCFG(0x20038, 0x202, 5),
	RCFG(0x2003e, 0x202, 5), XRELEASE, FILL(0, 0), XSTART, RRELEASE,
	T(24), T(24), T(24), W(0xc0, 64), W(0x80, 64), A(156, 0x80, 0x20), R_(0x284, 0xff), R_(0x288, 0xff),
	A(36, 0xc0, 0x20), R_(PDIN, 0xfe00ffff), FILL(0, 0), XBIT(168, 0xffff), XBIT(24, 0xffe7),
	A(156, 0x80, 0x20), R_(0x284, 0xff), R_(0x288, 0xff), A(36, 0xc0, 0x20), FILL(0, 0),
	A(144, 0xc0, 0x40), XBIT(24, 0xffff), XBIT(24, 0xffe7), T(48)};
static const PartStep f08[] = {XSET, RSET, W(0x68, 0x8038), XRELEASE, FILL(0xff, 0xff), XSTART, RRELEASE,
	T(180), R_(0x284, 0xff), W(0x80, 32), W(0xc0, 32), W(0x20c, 0xff), IN(12, 0),
	IN(24, 0), IN(24, 4), IN(24, 4), IN(24, 0), IN(24, 4), IN(24, 0), IN(24, 4),
	A(12, 0x80, 0x179), R_(0x288, 0x35), A(12, PDIN, 0xfe00ffe5), R_(0xc0, 0x179), W(0x80, 32), W(0xc0, 32),
	R_(0x80, 0x159), R_(0xc0, 0x159), W(0x80, 1), W(0xc0, 1), R_(0x80, 0x58), R_(0xc0, 0x58)};
static const PartStep f09[] = {XSET, RSET, W(0xac, 2), W(0x6c, 2), XRELEASE, FILL(0, 0), XSTART, RRELEASE,
	T(192), W(0x20c, 0xff), R_(0x284, 0xff), W(0x80, 32), W(0xc0, 32), T(240), R_(0x188, 0x22),
	R_(0x190, 0x11), R_(0x288, 0xff), W(0x210, 0xff), T(192)};
static const PartStep f10[] = {W(PFUNC, 0x40000018), W(PDOUT, 0x40000018), W(PDIR, 0x40000008),
	R_(PDOUT, 0x40000018), R_(PDIN, 0xfe00ffff), W(PDCLR, 8), R_(PDOUT, 0x40000010), R_(PDIN, 0xfe00fff7),
	W(PDIN, 8), R_(PDOUT, 0x40000018), R_(PDIN, 0xfe00ffff)};
static const PartStep f11[] = {XSET, RSET, W(0xbc, 32), W(0x7c, 32), OUT(0, XG, 0x700, "i1"), RRELEASE,
	T_(180, PART_ANY, ""), OUT(0, 0x20c, 0, ""), OUT(0, 0x210, 0, ""), R_(0x284, 0xff),
	{0, {READ, 0x288, 0}, 0xff, "i0"}, T_(192, PART_ANY, "i1"), W(0x7c, 48), OUT(0, 0x80, 32, ""),
	OUT(0, 0x80, 16, "i0"), OUT(192, 0x80, 32, "i1 i0")};
static const PartStep f12[] = {XSET, RSET, W(0xb0, 0x6f), W(0xb4, 0x8004), W(PDIR, 0x1e), W(0x70, 0x2f), W(0x74, 0x8004),
	XRELEASE, FILL(0x55, 0xaa), XSTART, RRELEASE,
	T_(0, 2, ""), T_(2, 2, ""), T_(2, 1, ""), T_(1, 2, ""), T_(2, 2, ""), T_(2, 1, ""), T_(1, 2, ""),
	T_(2, 2, ""), T_(2, 1, ""), T_(1, 2, ""), T_(2, 2, ""), T_(2, 1, ""), T_(1, 2, ""), T_(2, 2, ""),
	T_(2, 1, ""), T_(1, 2, ""), T_(2, 2, ""), T_(2, 1, ""), T_(1, 2, ""), T(970)};
#define SEND_A3 GPIO, FALL, TX(18, 16), TX(34, 0), TX(52, 16), TX(18, 0), TX(17, 16)
static const PartStep f13[] = {B(0, 57600), GPIO, FALL, T_(9, 18, ""), TX(9, 16), T_(9, 17, ""), T_(17, 17, ""),
	TX(8, 0), T_(9, 18, ""), T_(18, 17, ""), T_(17, 17, ""), TX(8, 16), T_(9, 18, ""), TX(9, 0),
	T_(9, 17, ""), TX(8, 16), T_(9, 17, ""), T_(17, 9, ""), T_(9, PART_NO_CLOCK, "a163")};
static const PartStep rates[] = {B(0, 57600), GPIO, FALL, TX(18, 16), T(26), B(0, 2400), TX(8, 0), TX(52, 16),
	TX(18, 0), TX(17, 16), T(25), T(1), T(9), FALL, TX(3750, 16), T(417), {0, {SHOW, 1, 0}, 8334, NULL}};
static const PartStep f14[] = {O(0, 0x40), O(0, 0x1d), O(0, 0xa2), R_(PDIN, 0xfe00fffb),
	A(417, PDIN, 0xfe00fffb), A(417, PDIN, 0xfe00fffb), A(416, PDIN, 0xfe00fffb),
	A(417, PDIN, 0xfe00fffb), A(417, PDIN, 0xfe00fffb), A(416, PDIN, 0xfe00fffb),
	A(417, PDIN, 0xfe00ffff), A(417, PDIN, 0xfe00fffb), A(416, PDIN, 0xfe00ffff),
	A(417, PDIN, 0xfe00fffb), A(4167, PDIN, 0xfe00fffb), A(4167, PDIN, 0xfe00ffff)};
static const PartStep spent[] = {O(0, 0x40), O(0, 0x1d), O(0, 0xa2), T(12501), R_(PDIN, 0xfe00ffff)};
static const PartStep f15[] = {{0, {BREAK, 0, 500000}, 0, NULL}, R_(PDIN, 0xfe00fffb),
	A(499999, PDIN, 0xfe00fffb), A(1, PDIN, 0xfe00ffff), {0, {BAUD, 0, 0}, -1, NULL},
	{0, {BAUD, 0, 1000001}, -1, NULL}, GPIO, FALL, TX(10, 16), T_(199, PART_NO_CLOCK, ""), FALL,
	T_(4167, PART_NO_CLOCK, ""), TX(0, 16)};
static const PartStep f16[] = {XSET, RSET, W(0xc0, 16), W(0x80, 16), XRELEASE, FILL(1, 2), XSTART, RRELEASE,
	A(24, 0xc0, 0x78), FILL(1, 2), T(156), R_(0x284, 0xff), R_(0x288, 0xff), A(192, 0x80, 0x78)};
static const PartStep f17[] = {GPIO, FALL, W(0x184, 2), RCFG(0x3e, 0x102, 3), W(0xb0, 0x60), RRELEASE,
	A(8, 0x284, 0xff), Z, R_(PDIN, 0xfe00ffff), T_(5000, PART_NO_CLOCK, "")};
static const PartStep f18[] = {O(0, 4), O(200, 2), B(300, 57600), O(0, 1), A(3667, PDIN, 0xfe00fffb),
	A(4167, PDIN, 0xfe00fffb), A(173, PDIN, 0xfe00ffff), A(1, PDIN, 0xfe00ffff)};
static const PartStep f19[] = {XSET, RSET, XRELEASE, FILL(0xff, 0xff), XSTART, RRELEASE, T(24), O(36, 1),
	D(12, PDIR, 0x1c), T(12), T(12), T(84), R_(0x284, 0xff)};
#define EIGHT O(0, 1), O(0, 2), O(0, 3), O(0, 4), O(0, 5), O(0, 6), O(0, 7), O(0, 8)
static const PartStep f20[] = {EIGHT, EIGHT, EIGHT, EIGHT, EIGHT, EIGHT, EIGHT, EIGHT, {0, {OFFER, 0, 9}, -1, NULL},
	A(4167, PDIN, 0xfe00fffb), O(0, 9), T_(0, 0, ""), {0, {PRU_READ, PDIN, 0}, 0xfe00fffb, NULL}};
static const PartStep tie[] = {W(0x184, 2), W(0x18c, 1), W(PDIR, 0x18), W(PFUNC, 16), W(PDOUT, 16),
	RCFG(0x38, 0x102, 3), XCFG(0x38, 0x102, 3), W(0x70, 0x20), W(0xb0, 0x60), W(0x7c, 128), W(0xbc, 32),
	B(0, 1000000), FALL, W(GBL, 0x1f1f), W(0x20c, 1), {1, {PRU_READ, PDIN, 0}, 0xfe00ffe7, "p1 i1"},
	T_(0, 0, ""), {1, {PRU_WRITE, 0x80, 64}, 0, NULL}};
static const PartStep f21[] = {PINS_X, XCFG(0x18, 0x102, 3), W(XG, 0x1f00), W(0xa8, 0x38), W(0xb0, 0x40),
	W(XG, 0x1f00), W(0x180, 3), W(0x48, 1), R_(0x48, 1), W(0x48, 1), W(0x180, 3), Z, W(0x48, 1),
	W(0x180, 3), W(0x100, 1), R_(0x100, 1), {0, {SHOW, 0, 0}, 15, NULL}};
static const PartStep f22[] = {PINS_R, RCFG(0x38, 2, 1), W(0xb0, 0x60), RRELEASE, A(180, 0x80, 0x17a),
	W(0x80, 32), R_(0x80, 0x15a), R_(0x184, 0x22), T(192)};
static const PartStep f23[] = {W(PDOUT, 0x1200), {0, {PUT, 0x18, 0x55}, 0, NULL}, {0, {BYTE, 0x18, 0}, 0x55, NULL},
	R_(PDOUT, 0x1255), B(0, 57600), Z, R_(PDOUT, 0), RSET, W(0xb0, 0x60), RRELEASE, D(60, 0x80, 64),
	R_(0x80, 0x131), T(120), W(RG, 0)};
static const PartStep f24[] = {PINS_R, RCFG(0x8030, 0x202, 3), W(0xb0, 0x60), RRELEASE,
	T(180), R_(DMA, 0xff), R_(DMA, 0xff), IN(12, 2), IN(24, 0), IN(24, 0), IN(24, 0), IN(24, 0),
	IN(24, 0), IN(24, 0), IN(24, 2), A(12, DMA, 0x81), R_(DMA, 0), A(24, DMA, 0x81), R_(0x80, 0x48)};

static const PartStep faults[] = {W(PFUNC, 0x10000), W(0x7c, 64), W(0x8c, 1), W(0xcc, 1),
	R_(PFUNC, 0), R_(0x7c, 0), R_(0x8c, 0), R_(0xcc, 0), W(0x100, 0x55), R_(0x100, 0x55)};
static const PartStep limits[] = {RSET, W(0x6c, 0x1002), W(0x68, 0x200f8), W(0x78, 1), W(0xb0, 0x60),
	RRELEASE, T(60), T(24), T(720), W(RG, 0), W(0x68, 0x38), RRELEASE, T(12), W(RG, 0)};
/* A byte that does not start at clock 0, and the second connection */
static const PartStep later[] = {B(0, 57600), T(100), SEND_A3, T_(35, PART_NO_CLOCK, "a163")};
#define B1(v) {0, {BAUD, 1, v}, 0, NULL}
#define GO(t) {t, {ADVANCE, 0, 0}, PART_ANY, NULL}
static const PartStep second[] = {B1(57600), W(PDOUT, 8), W(PFUNC, 8), W(PDIR, 8), W(PDCLR, 8), TX(18, 8), GO(130), B1(2400), GO(17), GO(9),
	W(PDCLR, 8), TX(3750, 8), GO(417), {0, {SHOW, 2, 0}, 8334, NULL},
	{0, {OFFER, 1, 0x40}, 0, NULL}, {0, {OFFER, 1, 0x1d}, 0, NULL}, A(4177, PDIN, 0xfe00fffd), GO(4200)};
static const PartStep three[] = {O(0, 0x40), O(0, 0x1d), O(0, 0xa2), A(4167, PDIN, 0xfe00fffb), A(500, PDIN, 0xfe00ffff),
	A(500, PDIN, 0xfe00fffb), A(3167, PDIN, 0xfe00fffb), A(500, PDIN, 0xfe00fffb), A(500, PDIN, 0xfe00ffff)};
static const PartStep reply[] = {B(0, 57600), {0, {REPLY, 0, 4}, 0, NULL}, {0, {FAIL, 0, 1}, 0, NULL},
	SEND_A3, T_(35, PART_NO_CLOCK, "a163 r0")};

static const PartScript scripts[] = {
	PART_SLOW_SCRIPT("F01", BOARD, f01), PART_SLOW_SCRIPT("F02", BOARD, f02), PART_SLOW_SCRIPT("F03", BOARD, f03),
	PART_SLOW_SCRIPT("F04", BOARD, f04), PART_SLOW_SCRIPT("F05", BOARD, f05), PART_SLOW_SCRIPT("F05, wire", BOARD, bits),
	PART_SLOW_SCRIPT("F06", BOARD, f06), PART_SLOW_SCRIPT("F07", BOARD, f07), PART_SLOW_SCRIPT("F08", BOARD, f08),
	PART_SLOW_SCRIPT("F09", BOARD, f09), PART_SLOW_SCRIPT("F10", BOARD, f10), PART_SLOW_SCRIPT("F11", BOARD, f11),
	PART_SLOW_SCRIPT("F12", FAST, f12), PART_SLOW_SCRIPT("F13", UART, f13), PART_SLOW_SCRIPT("F13, change", UART, rates),
	PART_SLOW_SCRIPT("F14", UART, f14), PART_SLOW_SCRIPT("F14, spent", UART, spent), PART_SLOW_SCRIPT("F15", UART, f15),
	PART_SCRIPT("F16", BOARD, f16), PART_SLOW_SCRIPT("F17", UART, f17), PART_SLOW_SCRIPT("F18", UART, f18),
	PART_SLOW_SCRIPT("F20", LINKED, f20), PART_SLOW_SCRIPT("F19", PAIR, f19), PART_SLOW_SCRIPT("F20, tie", LINKED, tie),
	PART_SCRIPT("F21", BOARD, f21), PART_SCRIPT("F22", BOARD, f22), PART_SLOW_SCRIPT("F23", UART, f23),
	PART_SLOW_SCRIPT("F24", BOARD, f24), PART_SLOW_SCRIPT("limits", BOARD, limits), PART_SLOW_SCRIPT("reply", UART, reply), PART_SCRIPT("later", UART, later), PART_SLOW_SCRIPT("S03", BOARD, msb),
	PART_SLOW_SCRIPT("second", SHARED, second), PART_SCRIPT("three", UART, three),
	PART_SLOW_SCRIPT("reserved", BOARD, faults)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; const Stream *r = &f->stream[R], *x = &f->stream[X]; const Peer *p = f->peers; \
	(void)last; (void)T; (void)r; (void)x; (void)p; return (condition); }
AT(s01a, g(f, X) == 7 && x->ready == 24)
AT(s01b, g(f, X) == 15 && !x->ready)
AT(s01c, x->D && !x->bit && x->due == T + 24)
AT(s02, last->a == DMA && (r->cursor == 2 || x->cursor == 4))
AT(s03, MSB(f, X) && x->bit == 3 && last->a == 0x20c)
AT(s04a, x->l == 2 && x->bit == 1 && x->slot == 0)
AT(s04b, x->l == 2 && x->slot == 1 && x->bit == 1)
AT(s04c, x->l == 2 && x->slot == 0 && x->edge > 1000)
AT(s05, last->a == 0x80 && last->b == 32 && r->ready == 4)
AT(s06a, !r->m && r->ready && r->due == PART_NO_CLOCK && (BANK(f, R, STAT) & 32))
AT(s06b, !r->m && r->ready && !(BANK(f, R, STAT) & 32))
AT(s07, x->D == 80 && x->bit == 1 && x->due == 7)
AT(s08a, p->j == 3 && p->rate == 57600 && p->due == 61)
AT(s08b, p->due == 165 && p->baud == 2400)
AT(s09a, p->count && p->q[0].start == 0 && T == 2084)
AT(s09b, p->count == 2 && p->baud == 57600 && p->q[1].rate == 2400)
AT(s10, enabled(f, R) && enabled(f, X))
AT(s11a, r->skip == 6 && x->skip == 6)
AT(s11b, r->bit == 3 && !r->skip && r->due == 84 && p->count)
AT(s12, f->warnings == 15 && last->op == RESET)
AT(s13, p->count == 3 && T == 12501)
AT(s14, p->freeX == 4167 && p->due == PART_NO_CLOCK)

static const PartMoment moments[] = {
	{"S01, 700", s01a}, {"S01, F00", s01b}, {"S01, before edge", s01c}, {"S02", s02}, {"S03", s03},
	{"S04, lead", s04a}, {"S04, inactive", s04b}, {"S04, wrap", s04c}, {"S05", s05},
	{"S06, wait", s06a}, {"S06, clear", s06b}, {"S07", s07}, {"S08, sample", s08a}, {"S08, stop", s08b},
	{"S09, payload", s09a}, {"S09, rate", s09b}, {"S10", s10}, {"S11, before", s11a}, {"S11, after", s11b},
	{"S12", s12}, {"S13", s13}, {"S14", s14}
};

#define BUG(name) {#name, "hakoniwalab/athrill-device#303"}
static const PartKnown known[] = {
	BUG(N1), BUG(N2), BUG(N3), BUG(N4), BUG(N5), BUG(N6), BUG(N7), BUG(N8), BUG(N9), BUG(N10),
	BUG(N11),	/* Reserved GPIO and configuration bits read back, 24.1.3-8, 24.1.15-20, 24.1.27-32 */
	BUG(N12),	/* EVTCTL stores writes, tables 24-32 and 24-44 */
	BUG(N13)	/* X sends the low bits of a rotated word, most significant first, table 24-4 */
};

static PartEvent event(PartRandom *random, const void *context)
{
	const F *f = context;
	static const unsigned reads[] = {REV, PFUNC, PDIR, PDIN, PDIN, GBL, RG, XG, 0x80, 0xc0, 0x84, 0xc4,
		0x184, 0x190, 0x284, 0x288, DMA, 0x100};
	static const unsigned controls[] = {0, 7, 15, 28, 30, 31, 31, 31};
	static const unsigned fmt[] = {0x38, 0x3e, 0x8038, 0x20038, 0x10038, 0xf8, 0x4738, 0x30, 0x18};
	static const unsigned values[] = {0, 1, 2, 4, 8, 16, 32, 64, 0xff, 0x40000018, 0x10000, UINT32_MAX};
	static const unsigned rates[] = {0, 2400, 57600, 1000000, 1000001};
	static const unsigned modes[] = {2, 0x102, 0x202, 0x1002, 0x82};
	unsigned k = part_random(random, 100), i = part_random(random, 2), d = i ? XG : RG;
	uint32 v = part_random(random, UINT32_MAX);
	if (k < 25) {
		return (PartEvent){TICK, 0, 0};
	}
	if (k < 35) {
		return (PartEvent){READ, PART_PICK(random, reads), 0};
	}
	if (k < 43 && f->p.count) {
		return (PartEvent){OFFER, i % f->p.count, v};
	}
	if (k < 47 && f->p.count) {
		return (PartEvent){BAUD, i % f->p.count, PART_PICK(random, rates)};
	}
	if (k < 50) {
		return (PartEvent){WRITE, d, PART_PICK(random, controls) << (8U * i)};
	}
	if (k < 53) {
		return (PartEvent){WRITE, d + FMT, PART_PICK(random, fmt)};
	}
	if (k < 56) {
		return (PartEvent){WRITE, d + AFS, PART_PICK(random, modes)};
	}
	if (k < 60) {
		return (PartEvent){WRITE, d + STAT, PART_PICK(random, values)};
	}
	if (k < 64) {
		return (PartEvent){WRITE, d + TDM, v};
	}
	if (k < 68) {
		return (PartEvent){WRITE, SR + 4U * part_random(random, PINS), v};
	}
	if (k < 85) {
		return (PartEvent){WRITE, XB + 4U * part_random(random, PINS), v};
	}
	if (k < 90) {
		unsigned offset = PFUNC + 4U * part_random(random, 5);
		return (PartEvent){WRITE, offset, PART_PICK(random, values)};
	}
	if (k < 92) {
		return (PartEvent){WRITE, d + INTCTL, v};
	}
	if (k < 94) {
		return (PartEvent){RESET, 0, 0};
	}
	if (k < 96) {
		return (PartEvent){WRITE, DMA, v};
	}
	if (k < 98) {
		return (PartEvent){PUT, part_random(random, 0x3000), v};
	}
	return (PartEvent){WRITE, 4U * part_random(random, WORDS), v};
}

static const char *const each[] = {"registers", "stream.shift", "stream.start", "stream.edge", "stream.due",
	"stream.width", "stream.slots", "stream.slot", "stream.bit", "stream.cursor", "stream.skipped", "stream.delay",
	"stream.divider", "stream.active", "stream.ready", "peers.queue.start", "peers.queue.baud", "peers.queue.data",
	"ready_time", NULL};

static const char *checks[WORDS + 512];
static char names[WORDS + 512][48];

/* The last line: without them a part divides by zero, which stops the program on x86. The table bad shows that
 * the 0 that a new part has there is refused. */
static void checks_only(void)
{
	static const char *const fixed[] = {"now", "interrupt", "peers.count", "peers.queue.end", "open", "config.count_kind",
		"config.count", "config.circular", "remaining", "completed", "cycles", "completion_time", "half_reported",
		"fifo.fill", "fifo.overflow", "fifo.underflow", "timing.baud",
		"stream.divider[0]", "stream.divider[1]", "peers.queue.baud[0]", "peers.queue.baud[1]", "peers.queue.baud[2]",
		"peers.receiving_baud", NULL};
	unsigned n = 0;
	for (unsigned i = 0; fixed[i]; i++) {
		checks[n++] = fixed[i];
	}
	for (unsigned i = 0; i < WORDS; i++) {
		if (i == 4 || i == 17 || i == 64 || i == 99 || i == 131 || i == 161) {
			continue;
		}
		snprintf(names[n], sizeof(names[n]), "registers[%u]", i);
		checks[n] = names[n];
		n++;
	}
	for (unsigned i = 0; i < 32; i++) {
		if (i == 1 || i == 19) {
			continue;
		}
		snprintf(names[n], sizeof(names[n]), "stream.shift[%u]", i);
		checks[n] = names[n];
		n++;
	}
	for (unsigned i = 3; i < 64; i++) {
		static const char *const q[] = {"start", "baud", "data"};
		for (unsigned j = 0; j < PART_COUNT(q); j++) {
			snprintf(names[n], sizeof(names[n]), "peers.queue.%s[%u]", q[j], i);
			checks[n] = names[n];
			n++;
		}
	}
}

static const PartNeedless needless[] = {
	{"limit pins", "only compared with the lines. Keep the limit of what the code can write"},
	{"limit stream.delay", "the check of the bit position refuses a delay beyond the width"},
	{"limit stream.cursor", "the search stops at pin 16, and an access to a pin beyond it is refused"},
	{"limit stream.skipped", "the check of the bit position refuses more skipped bits than the slot has"},
	{"limit stream.divider", "a false time of the next edge only"},
	{"limit stream.ready", "bits beyond pin 15 are never looked up"},
	{"limit peers.baud", "false bit times only. 0 is refused on its own"},
	{"limit peers.queue.baud", "false bit times only. 0 is refused on its own"},
	{"limit config.count_kind", "any other value counts as no fixed count"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 2, 4, 12, 24, 60, 192, 417};
	static const PartStep begin[] = {XSET, RSET, XRELEASE, FILL(0xa3, 0x5c), XSTART, RRELEASE};
	static const PartCheck check = {
		.name = "am1808-mcasp", .configs = CONFIG_COUNT, .open = open_world, .close = close_world, .instance = instance,
		.model = apply, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .begin = begin, .begin_count = PART_COUNT(begin),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad),
		.each = each, .checks = checks,
		.needless = needless, .needless_count = PART_COUNT(needless), .runs = 2, .steps = 32, .broken = 160
	};
	checks_only();
	PartCheck with_state = check;
	with_state.state = model->state;
	return part_check_main(&with_state, argc, argv);
}
