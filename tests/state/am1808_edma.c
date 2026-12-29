/* am1808-edma.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <stdio.h>
#include <string.h>

enum { READ, WRITE, BYTE, HALF, READ_BYTE, READ_HALF, INPUT, RESET, BUS, WRITER, TC_READ, TC_WRITE, TC_REPLY, TC_COUNT };
enum { N1 = 1, N2 = 2, N3 = 4, N4 = 8, L1 = 16, L3 = 32 };
enum { ER, MANUAL, CER, QER };
enum { OPT, SRC, COUNT, DST, BIDX, LINK, CIDX, CCNT };
enum { SAM = 1, DAM = 2, AB = 4, STATIC = 8, EARLY = 0x800, IRQ = 1 << 20, CHAIN = 1 << 22, ICHAIN = 1 << 23 };
enum {
	MAP = 0x200, ROUTE = 0x240, QROUTE = 0x260, PRI = 0x284, EMR = 0x300, EMCR = 0x308, QEMR = 0x310,
	QEMCR = 0x314, ERR = 0x318, CLR = 0x31c, EVAL = 0x320, DRAE = 0x340, QRAE = 0x380, SLOT = 0x400,
	STAT = 0x600, LIMIT = 0x620, CCSTAT = 0x640, G = 0x1000, H = 0x2000, RAM = 0x4000,
	ECR = 8, ESR = 0x10, EESR = 0x30, EECR = 0x28, SER = 0x38, SECR = 0x40, IER = 0x50, IECR = 0x58, IESR = 0x60,
	IPR = 0x68, ICR = 0x70, IEVAL = 0x78, QEER = 0x84, QEECR = 0x88, QEESR = 0x8c, QSER = 0x90, QSECR = 0x94
};
#define P(k, w) (RAM + 32U * (k) + 4U * (w))
#define BIT(n) (1U << (n))

/* P. One or two wired regions, and the two CCs. */
static unsigned queues(unsigned config) { return config & 1U ? 1 : 2; }
static unsigned regions(unsigned config) { return config & 2U ? 2 : 1; }
static uint64 base(unsigned config) { return queues(config) == 1 ? 0x01e30000 : 0x01c00000; }

/* A peripheral can call the CC before returning the first read. */
enum { NONE, TWICE, SCAN, REPOST, EDGES, DISABLED, CLEAR, STOP, FAIL_READ, FAIL_WRITE, WATCH };
typedef struct {
	uint8 bytes[8192];
	unsigned action, reads, writes, writer;
	uint32 tc[0x400 / 4];
} Bus;

static void prepare(Bus *bus, unsigned action)
{
	bus->action = action;
	bus->reads = bus->writes = 0;
}

static void start_bus(Bus *bus)
{
	for (unsigned i = 0; i < sizeof(bus->bytes); i++) {
		bus->bytes[i] = (uint8)i;
	}
}

/* Keep the order, size and data of each call. Long chains also give their totals. */
static std_bool access(Bus *bus, std_bool write, uint32 address, uint8 *data, unsigned size, unsigned id)
{
	unsigned n = write ? ++bus->writes : ++bus->reads;
	std_bool fail = address > sizeof(bus->bytes) - size ||
		(write ? bus->action == FAIL_WRITE && n == 2 : bus->action == FAIL_READ && n == 1);
	if (n <= 64) {
		part_output(write ? 'w' : 'r', address);
		part_output('s', size);
		if (id) {
			part_output('p', id);
		}
	}
	if (fail) {
		part_output('f', 1);
		return FALSE;
	}
	if (write) {
		memcpy(bus->bytes + address, data, size);
	} else {
		memcpy(data, bus->bytes + address, size);
	}
	if (n <= 64) {
		uint32 value = 0;
		for (unsigned i = 0; i < size; i++) {
			value |= (uint32)data[i] << (8U * i);
		}
		part_output('v', value);
	}
	return TRUE;
}

static void totals(Bus *bus)
{
	if (bus->reads > 64) {
		part_output('R', bus->reads);
		part_output('W', bus->writes);
	}
	prepare(bus, NONE);
}

typedef uint64 (*Call)(void *, const PartEvent *);

static void nested(Bus *bus, Call call, void *context)
{
	if (bus->reads == 2 && bus->action == SCAN) {
		part_output('a', call(context, &(PartEvent){READ, STAT, 0}));
	}
	if (bus->reads != 1) {
		return;
	}
#define W(r, v) call(context, &(PartEvent){WRITE, r, v})
#define R(r) part_output('a', call(context, &(PartEvent){READ, r, 0}))
#define EDGE(n, v) call(context, &(PartEvent){INPUT, n, v})
	switch (bus->action) {
	case TWICE:
		W(P(40, CCNT), 1);
		W(P(40, CCNT), 1);
		break;
	case SCAN:
		EDGE(7, 1);
		EDGE(2, 1);
		W(P(40, CCNT), 1);
		W(G + ESR, 0x80);
		break;
	case REPOST:
		R(G + ESR);
		R(G + SER);
		W(P(1, SRC), 108);
		W(G + ESR, 2);
		break;
	case EDGES:
	case DISABLED:
		EDGE(5, 1);
		EDGE(5, 0);
		EDGE(5, 1);
		R(G);
		R(EMR);
		break;
	case CLEAR:
		W(G + SECR, 1);
		R(STAT);
		break;
	case STOP:
		W(P(1, OPT), STATIC);
		break;
	case WATCH:
		R(CCSTAT);
		R(STAT);
		R(SLOT);
		R(SLOT + 4);
		break;
	}
#undef EDGE
#undef R
#undef W
}

static unsigned size_of(unsigned op)
{
	return op == BYTE || op == READ_BYTE ? 1 : op == HALF || op == READ_HALF ? 2 : 4;
}

static std_bool reading(unsigned op) { return op == READ || op == READ_BYTE || op == READ_HALF; }

/* The model and what is around it */

typedef struct {
	unsigned config;
	void *cc;
	const AthrillDeviceDmaProviderOps *provider;
	AthrillDeviceNode node;
	Bus bus;
	std_bool watched, reported;	/* the end of a chain, for enough() */
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_am1808_edma_model;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	part_touch();
	if (index != 0) {
		return -1;
	}
	*address = base(((World *)context)->config);
	*size = 0x8000;
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)name;
	part_touch();
	if (index > regions(((World *)context)->config)) {
		return -1;
	}
	line->value = index;
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	World *w = context;
	part_output(line.value == regions(w->config) ? 'e' : 'i', 2U * line.value + (high != 0));
	return 0;
}

static sint32 provide(void *context, const AthrillDeviceDmaProviderOps *ops, void *instance)
{
	part_touch();
	World *w = context;
	if (instance != w->cc) {
		return -1;
	}
	w->provider = ops;
	return 0;
}

static uint64 call_model(void *context, const PartEvent *e)
{
	World *w = context;
	uint64 value = 0, address = base(w->config) + e->a;
	if (e->op == INPUT) {
		AthrillDeviceDmaRequestLine line = { .cell_count = 1, .cells = {(uint32)e->a} };
		return (uint64)(int64_t)w->provider->request(w->cc, &line, e->b != 0);
	}
	if (reading(e->op)) {
		return model->mmio->read(w->cc, address, size_of(e->op), &value) ? (uint64)-1 : value;
	}
	return (uint64)(int64_t)model->mmio->write(w->cc, address, size_of(e->op), e->b);
}

static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	part_touch();
	World *w = context;
	if (!access(&w->bus, FALSE, (uint32)address, data, size, 0)) {
		return -1;
	}
	nested(&w->bus, call_model, w);
	return 0;
}

static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	part_touch();
	World *w = context;
	return access(&w->bus, TRUE, (uint32)address, (uint8 *)data, size, 0) ? 0 : -1;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.irq_set = irq_set, .memory_read = memory_read, .memory_write = memory_write
	};
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_reg = get_reg };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .dma_provide = provide
	};
	(void)restoring;
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	start_bus(&w->bus);
	w->node = (AthrillDeviceNode){ .path = "/cc", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->cc) || model->connect(w->cc, &connect) || model->reset(w->cc)) {
		part_fail("the model does not start");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->cc);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->cc; }
static void carry(void *from, void *to) { ((World *)to)->bus = ((World *)from)->bus; }

/* The board's register block has fixed reads for REVID, TCCFG, TCSTAT and ERRSTAT. */
static uint32 board_read(const Bus *bus, unsigned config, unsigned reg)
{
	switch (reg) {
	case 0: return 0x40003b00;
	case 4: return queues(config) == 2 ? 0x212 : 0x213;
	case 0x100: case 0x120: return 0;
	default: return bus->tc[reg / 4];
	}
}

static uint64 apply(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	(void)clock;
	if (e->op == TC_READ) {
		return board_read(&w->bus, w->config, (unsigned)e->a);
	}
	if (e->op == TC_WRITE) {
		w->bus.tc[e->a / 4] = (uint32)e->b;
		return 0;
	}
	if (e->op == TC_COUNT || e->op == TC_REPLY) {
		return 0;
	}
	if (e->op == BUS) {
		prepare(&w->bus, (unsigned)e->a);
		return 0;
	}
	if (e->op == WRITER) {
		w->bus.writer = (unsigned)e->a;
		return 0;
	}
	if (e->op == RESET) {
		return (uint64)(int64_t)model->reset(w->cc);
	}
	uint64 v = call_model(w, e);
	if (w->bus.reads) {
		totals(&w->bus);
	}
	return v;
}

/* F, line by line */

#define LINES(X) X(I01) X(I02) X(I03) X(I04) X(I05) X(E01) X(E02) X(E03) X(E04) X(E05) X(E06) X(E07) X(E08) \
	X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07) X(V08) \
	X(V09) X(V10) X(V11) X(V12) X(V13) X(V14) X(V15) X(V16) X(V17) X(V18) X(V19) X(V20) X(V21) \
	X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) X(Q07) X(Q08) X(Q09) X(Q10) X(Q11) \
	X(S01) X(S02) X(S03) X(S04) X(S05) X(S06) X(S07) X(S08) X(S09) X(S10) X(S11) \
	X(T01) X(T02) X(T03) X(T04) X(T05) X(T06) X(T07) X(T08) X(T09) X(Z01) X(Z02)
PART_LINES(LINES);

typedef struct {
	uint8 slot[16], head, used, peak;
	int direct;
} Queue;

typedef struct {
	uint32 ram[128][8], map[8], route[5], priority, limit;
	uint32 drae[4], qrae[4], high, pending[4], eer, qeer, ser, qser, emr, qemr, ier, ipr, ccerr;
	Queue q[2];
	std_bool draining;
} X;

typedef struct {
	X x;
	Bus bus;
	unsigned config, known;
	uint32 fault, enable, detail, rate, outstanding;
} F;

static void reset(F *f)
{
	L(Z01);
	f->fault = f->enable = f->detail = f->rate = f->outstanding = 0;
	f->x = (X){ .limit = queues(f->config) == 1 ? 0x10 : 0x1010 };
	L(Z02);
	f->x.q[0].direct = f->x.q[1].direct = -1;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	*f = (F){ .config = config };
	start_bus(&f->bus);
	reset(f);
}

static void pulse(const F *f, unsigned region)
{
	char kind = region == regions(f->config) ? 'e' : 'i';
	part_output(kind, 2U * region + 1);
	part_output(kind, 2U * region);
}

static void evaluate(const F *f, uint32 old, unsigned region)
{
	const X *x = &f->x;
	for (unsigned j = 0; j < regions(f->config); j++) {
		if (x->ipr & x->ier & x->drae[j]) {
			if (region == j || region == 4) {
				pulse(f, j);
			} else if (region == 5 && !(old & x->drae[j])) {
				L(I01);
				pulse(f, j);
			}
		}
	}
}

static uint32 error(const X *x) { return x->emr | x->qemr | x->ccerr; }

static void fault(F *f, uint32 *field, uint32 bits)
{
	std_bool first = !error(&f->x);
	*field |= bits;
	if (first) {
		L(I02);
		pulse(f, regions(f->config));
	}
}

/* TC rules within a transfer. L1 and L3 select the board's idle windows. */
static void tc_fault(F *f, unsigned bits)
{
	std_bool old = (f->fault & f->enable) != 0;
	f->fault |= bits;
	if (!old && (f->fault & f->enable)) {
		L(I03);
		part_output('t', 1);
		part_output('t', 0);
	}
}

static uint32 tc(F *f, const PartEvent *e)
{
	unsigned r = (unsigned)e->a;
	uint32 v = (uint32)e->b;
	if (e->op == TC_COUNT) {
		L(T09);
		if (!(f->known & L1)) {
			f->outstanding = r;
			if (r >= 32) {
				fault(f, &f->x.ccerr, BIT(16));
			}
		}
		return 0;
	}
	if (e->op == TC_REPLY) {
		L(T08);
		if (!(f->known & L3)) {
			L(T07);
			f->detail = (v ? v : r) | 0x10300;
			tc_fault(f, 1);
		}
		return 0;
	}
	if (e->op == TC_READ) {
		L(R06);
		if (!(f->known & L3)) {
			switch (r) {
			case 0x120: return f->fault;
			case 0x124: return f->enable;
			case 0x12c: return f->detail;
			case 0x140: return f->rate;
			}
		}
		return board_read(&f->bus, f->config, r);
	}
	switch (r) {
	case 0x124: L(V16); f->enable = v & 0xd; break;
	case 0x140: L(V16); f->rate = v & 7; break;
	case 0x128:
		L(V17);
		f->fault &= ~v;
		if (v & 1) {
			f->detail = 0;
		}
		break;
	case 0x130:
		L(V18);
		if ((v & 1) && f->fault) {
			part_output('t', 1);
			part_output('t', 0);
		}
		break;
	default:
		L(V19);
		if (!(f->known & L3)) {
			tc_fault(f, 8);
		}
		break;
	}
	if (f->known & L3) {
		f->bus.tc[r / 4] = v;
	}
	return 0;
}

static void latch(F *f, unsigned kind, unsigned n)
{
	X *x = &f->x;
	uint32 bit = BIT(n);
	if (kind == QER && !(x->qeer & bit)) {
		L(E01);
		return;
	}
	if (x->pending[kind] & bit) {
		if (kind == QER) {
			L(E02);
			fault(f, &x->qemr, bit);
		} else if (kind != ER || (x->eer & bit) || (f->known & N2)) {
			L(E03);
			fault(f, &x->emr, bit);
		}
	}
	L(E04);
	x->pending[kind] |= bit;
}

static void trigger(F *f, unsigned set, unsigned word)
{
	for (unsigned n = 0; n < 8; n++) {
		uint32 map = f->x.map[n];
		if (map >> 5 == set && (word == 8 || ((map >> 2) & 7) == word)) {
			if (word == 8) {
				L(E08);
			} else {
				L(E07);
			}
			latch(f, QER, n);
		}
	}
}

static void emit(F *f, uint32 opt, std_bool last)
{
	X *x = &f->x;
	unsigned code = (opt >> 12) & 63;
	if (code >= 32) {
		return;
	}
	if (opt & (last ? IRQ : IRQ << 1)) {
		L(I04);
		uint32 previous = x->ier & x->ipr;
		x->ipr |= BIT(code);
		evaluate(f, previous, 5);
	}
	if (opt & (last ? CHAIN : ICHAIN)) {
		L(I05);
		latch(f, CER, code);
	}
}

static uint64 call_formula(void *context, const PartEvent *e);

static uint32 step(uint32 index, unsigned side)
{
	uint32 v = (index >> (side * 16)) & 0xffff;
	return v < 0x8000 ? v : v - 0x10000U;
}

static uint32 address(const uint32 *p, unsigned side, unsigned i)
{
	unsigned a = p[COUNT] & 0xffff, offset = i % a;
	if (p[OPT] & BIT(side)) {
		offset %= BIT((p[OPT] >> 8) & 7);
	}
	return p[side ? DST : SRC] + i / a * step(p[BIDX], side) + offset;
}

/* The paired calls of L2. A fault ends the copy, leaving earlier writes in place. */
static std_bool copy(F *f, const uint32 *p)
{
	unsigned a = p[COUNT] & 0xffff, b = p[OPT] & AB ? p[COUNT] >> 16 : 1;
	unsigned width = p[OPT] & (SAM | DAM) ? BIT((p[OPT] >> 8) & 7) : 4;
	unsigned id = f->known & N1 ? 0 : (p[OPT] >> 24) & 15;
	if (((p[OPT] & SAM) && ((p[SRC] | p[BIDX]) & 31)) ||
	    ((p[OPT] & DAM) && ((p[DST] | (p[BIDX] >> 16)) & 31))) {
		L(T01);
		if (!(f->known & L3)) {
			tc_fault(f, 4);
			return FALSE;
		}
	}
	L(T02);
	for (unsigned i = 0; i < a * b;) {
		uint32 src = address(p, 0, i), dst = address(p, 1, i);
		unsigned left = a - i % a;
		unsigned size = left >= 4 && width >= 4 && !((src | dst) & 3) ? 4 :
			left >= 2 && width >= 2 && !((src | dst) & 1) ? 2 : 1;
		uint8 data[4];
		L(T03);
		if (!access(&f->bus, FALSE, src, data, size, id)) {
			L(T07);
			return FALSE;
		}
		L(T04);
		nested(&f->bus, call_formula, f);
		L(T05);
		if (!access(&f->bus, TRUE, dst, data, size, id)) {
			L(T07);
			return FALSE;
		}
		L(T06);
		i += size;
	}
	return TRUE;
}

static void submit(F *f, unsigned e)
{
	X *x = &f->x;
	unsigned kind = e >> 6, n = e & 31, k = kind == QER ? x->map[n] >> 5 : n;
	uint32 *ram = x->ram[k], p[8], bit = BIT(n);
	L(S01);
	memcpy(p, ram, sizeof(p));
	if (!(f->known & N3)) {
		x->pending[kind] &= ~bit;
	}
	unsigned a = p[COUNT] & 0xffff, b = p[COUNT] >> 16, c = p[CCNT];
	std_bool null = !(a | b | c), empty = !a || !b || !c, ab = p[OPT] & AB;
	std_bool last = empty || (c == 1 && (ab || b == 1)), early = empty || (p[OPT] & EARLY);
	if (!(p[OPT] & STATIC)) {
		if (last) {
			L(S08);
			unsigned link = p[LINK] & 0xffff, next = (link & 0x3fff) >> 5;
			if ((link & 31) || next >= 128) {
				memset(ram, 0, sizeof(p));
				ram[LINK] = 0xffff;
			} else {
				memcpy(ram, x->ram[next], sizeof(p));
			}
			L(S09);
			trigger(f, k, 8);
		} else if (!ab && b > 1) {
			L(S05);
			ram[COUNT] -= 0x10000;
			ram[SRC] += step(p[BIDX], 0);
			ram[DST] += step(p[BIDX], 1);
		} else {
			L(S06);
			ram[CCNT]--;
			ram[SRC] += step(p[CIDX], 0);
			ram[DST] += step(p[CIDX], 1);
			if (!ab) {
				L(S07);
				ram[COUNT] = a | (p[LINK] & 0xffff0000);
			}
		}
	}
	if (null && kind != QER) {
		L(S02);
		fault(f, &x->emr, bit);
	} else if (null) {
		L(S03);
		fault(f, &x->qemr, bit);
	} else {
		L(S04);
		*(kind == QER ? &x->qser : &x->ser) &= ~bit;
	}
	if (early) {
		L(S10);
		emit(f, p[OPT], last);
	}
	if (!empty) {
		L(S11);
		if (copy(f, p) && !early) {
			emit(f, p[OPT], last);
		}
	}
}

static void scan(F *f)
{
	X *x = &f->x;
	L(Q02);
	uint32 ready = ((x->pending[ER] & x->eer) | x->pending[CER] | x->pending[MANUAL]) & ~x->ser;
	uint32 quick = x->pending[QER] & ~x->qser;
	for (unsigned i = 0; i < 40; i++) {
		unsigned n = i % 32;
		uint32 bit = BIT(n);
		if (!((i < 32 ? ready : quick) & bit)) {
			continue;
		}
		unsigned kind = i >= 32 ? QER : x->pending[ER] & x->eer & bit ? ER : x->pending[CER] & bit ? CER : MANUAL;
		unsigned j = (x->route[i / 8] >> (4 * (i % 8))) & 7;
		if (j >= queues(f->config) || x->q[j].used == 16) {
			L(Q03);
			continue;
		}
		Queue *q = &x->q[j];
		L(Q04);
		*(kind == QER ? &x->qser : &x->ser) |= bit;
		if (f->known & N3) {
			x->pending[kind] &= ~bit;
		}
		unsigned e = kind * 64 + n;
		if (!q->used && q->direct < 0) {
			q->direct = (int)e;
			continue;
		}
		L(Q05);
		q->slot[(q->head + q->used++) % 16] = (uint8)e;
		L(Q06);
		if (q->peak < q->used) {
			q->peak = q->used;
		}
		if (q->used >= ((x->limit >> (8 * j)) & 31)) {
			fault(f, &x->ccerr, BIT(j));
		}
	}
}

static void drain(F *f)
{
	X *x = &f->x;
	L(Q01);
	if (x->draining) {
		return;
	}
	x->draining = TRUE;
	for (unsigned count = 0;; count++) {
		scan(f);
		L(Q07);
		if (f->outstanding == 63) {
			break;
		}
		Queue *q = &x->q[0];
		if (q->direct < 0 && !q->used) {
			q = &x->q[1];
		}
		if (q->direct < 0 && !q->used) {
			break;
		}
		if (count == 65536) {
			L(Q08);
			fault(f, &x->ccerr, BIT(16));
			break;
		}
		unsigned e;
		if (q->direct >= 0) {
			L(Q09);
			e = (unsigned)q->direct;
			q->direct = -1;
		} else {
			L(Q10);
			e = q->slot[q->head];
			q->head = (q->head + 1) % 16;
			q->used--;
		}
		L(Q11);
		submit(f, e);
	}
	x->draining = FALSE;
}

static uint32 channel_mask(const X *x, unsigned r, unsigned j)
{
	L(R01);
	if (r == IEVAL) {
		return 1;
	}
	if (r >= 0x80) {
		return j == 4 ? 255 : x->qrae[j];
	}
	return j == 4 ? UINT32_MAX : x->drae[j];
}

static uint32 channel_read(const X *x, unsigned r)
{
	L(R02);
	switch (r) {
	case 0: return x->pending[ER];
	case 0x10: return x->pending[MANUAL];
	case 0x18: return x->pending[CER];
	case 0x20: return x->eer;
	case SER: return x->ser;
	case IER: return x->ier;
	case IPR: return x->ipr;
	case 0x80: return x->pending[QER];
	case QEER: return x->qeer;
	case QSER: return x->qser;
	default: return 0;
	}
}

static void channel_write(F *f, unsigned r, unsigned j, uint32 v)
{
	X *x = &f->x;
	L(V01);
	v &= channel_mask(x, r, j);
	switch (r) {
	case 0x10:
		L(V02);
		for (unsigned i = 0; i < 32; i++) {
			if (v & BIT(i)) {
				latch(f, MANUAL, i);
			}
		}
		break;
	case ECR: L(V02); x->pending[ER] &= ~v; break;
	case EESR: L(V03); x->eer |= v; break;
	case EECR: L(V03); x->eer &= ~v; break;
	case QEESR: L(V03); x->qeer |= v; break;
	case QEECR: L(V03); x->qeer &= ~v; break;
	case SECR: L(V04); x->ser &= ~v; break;
	case QSECR: L(V04); x->qser &= ~v; x->pending[QER] &= ~v; break;
	case IESR:
		L(V05);
		uint32 old = x->ier & x->ipr;
		x->ier |= v;
		evaluate(f, old, 5);
		break;
	case IECR: L(V05); x->ier &= ~v; break;
	case ICR: L(V05); x->ipr &= ~v; break;
	case IEVAL:
		L(V06);
		if (v & 1) {
			evaluate(f, 0, j);
		}
		break;
	}
}

static uint32 status(const F *f)
{
	const X *x = &f->x;
	uint32 v = (x->q[0].used ? BIT(16) : 0) | (x->q[1].used ? BIT(17) : 0) | (x->draining ? 4 : 0);
	if (f->known & N4) {
		return v | (x->draining ? 16 : 0);
	}
	v |= f->outstanding << 8;
	v |= ((x->pending[ER] & x->eer) | x->pending[MANUAL] | x->pending[CER]) ? 1 : 0;
	v |= (x->pending[QER] & x->qeer) ? 2 : 0;
	return v ? v | 16 : 0;
}

static uint32 read_word(const F *f, unsigned r)
{
	const X *x = &f->x;
	if (r >= RAM && r < 0x5000) {
		L(R03);
		return x->ram[(r - RAM) / 32][r / 4 % 8];
	}
	if (r >= MAP && r < MAP + 32) {
		L(R04);
		return x->map[(r - MAP) / 4];
	}
	if (r >= ROUTE && r < ROUTE + 16) {
		L(R04);
		return x->route[(r - ROUTE) / 4];
	}
	if (r >= SLOT && r < SLOT + 64 * queues(f->config)) {
		L(R04);
		return x->q[(r - SLOT) / 64].slot[r / 4 % 16];
	}
	if (r >= STAT && r < STAT + 4 * queues(f->config)) {
		L(R04);
		unsigned j = (r - STAT) / 4;
		const Queue *q = &x->q[j];
		return q->head | q->used << 8 | q->peak << 16 | ((x->ccerr >> j) & 1) << 24;
	}
	switch (r) {
	case 0: L(R04); return 0x40015300;
	case 4: L(R04); return queues(f->config) == 2 ? 0x213344 : 0x203344;
	case QROUTE: L(R04); return x->route[4];
	case LIMIT: L(R04); return x->limit;
	case CCSTAT: L(R04); return status(f);
	case PRI: L(R05); return x->priority;
	case EMR: L(R05); return x->emr;
	case QEMR: L(R05); return x->qemr;
	case ERR: L(R05); return x->ccerr;
	default:
		L(R05);
		if (r >= DRAE && r < DRAE + 32 && !(r & 4)) {
			return x->drae[(r - DRAE) / 8];
		}
		if (r >= QRAE && r < QRAE + 16) {
			return x->qrae[(r - QRAE) / 4];
		}
		return 0;
	}
}

static void write_word(F *f, unsigned r, uint32 v, uint32 mask)
{
	X *x = &f->x;
	uint32 merged = (read_word(f, r) & ~mask) | v;
	if (r >= RAM && r < 0x5000) {
		unsigned k = (r - RAM) / 32, word = r / 4 % 8;
		L(V14);
		x->ram[k][word] = word == CCNT ? merged & 0xffff : merged;
		if (!(f->known & N1)) {
			x->ram[k][OPT] = (x->ram[k][OPT] & ~0xf000000U) | f->bus.writer << 24;
		}
		if (mask == UINT32_MAX || (word != OPT && word != SRC && word != DST)) {
			L(V15);
			trigger(f, k, word);
		}
	} else if (r >= DRAE && r < DRAE + 32 && !(r & 4)) {
		L(V07);
		x->drae[(r - DRAE) / 8] = merged;
	} else if (r >= QRAE && r < QRAE + 16) {
		L(V07);
		x->qrae[(r - QRAE) / 4] = merged & 255;
	} else if (r >= MAP && r < MAP + 32) {
		L(V08);
		x->map[(r - MAP) / 4] = merged & 0xffc;
	} else if ((r >= ROUTE && r < ROUTE + 16) || r == QROUTE) {
		L(V09);
		if (queues(f->config) == 2) {
			x->route[r == QROUTE ? 4 : (r - ROUTE) / 4] = merged & 0x77777777;
		}
	} else if (r == LIMIT) {
		L(V10);
		x->limit = merged & 0x1f1f;
	} else if (r == EMCR || r == QEMCR) {
		L(V11);
		*(r == EMCR ? &x->emr : &x->qemr) &= ~v;
	} else if (r == CLR) {
		L(V12);
		x->ccerr &= ~v;
		for (unsigned j = 0; j < queues(f->config); j++) {
			if (v & BIT(j)) {
				x->q[j].peak = 0;
			}
		}
	} else if (r == EVAL) {
		L(V13);
		if ((v & 1) && error(x)) {
			pulse(f, regions(f->config));
		}
	} else if (r == PRI) {
		L(V20);
		x->priority = merged & 0x77;
	}
}

static uint64 call_formula(void *context, const PartEvent *e)
{
	F *f = context;
	X *x = &f->x;
	unsigned a = (unsigned)e->a;
	if (e->op == INPUT) {
		if (a >= 32) {
			return (uint64)-1;
		}
		if (!e->b) {
			L(E05);
			x->high &= ~BIT(a);
		} else if (!(x->high & BIT(a))) {
			L(E06);
			x->high |= BIT(a);
			latch(f, ER, a);
			drain(f);
		}
		return 0;
	}
	unsigned size = size_of(e->op), r = a & ~3U, shift = (a & 3) * 8;
	if (a >= 0x8000 || (a & 3) + size > 4) {
		return (uint64)-1;
	}
	uint32 mask = UINT32_MAX >> (32 - size * 8), v = ((uint32)e->b & mask) << shift;
	std_bool channel = (r >= G && r < G + 0x100) || (r >= H && r < H + 0x800);
	unsigned j = r < H ? 4 : (r - H) / 0x200;
	if (reading(e->op)) {
		uint32 word = channel ? channel_read(x, r & 0x1ff) & channel_mask(x, r & 0x1ff, j) : read_word(f, r);
		return (word >> shift) & mask;
	}
	if (channel) {
		channel_write(f, r & 0x1ff, j, v);
	} else {
		write_word(f, r, v, mask << shift);
	}
	L(V21);
	drain(f);
	return 0;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)clock;
	f->known = known;
	if (e->op >= TC_READ) {
		return tc(f, e);
	}
	if (e->op == RESET) {
		reset(f);
		return 0;
	}
	if (e->op == BUS) {
		prepare(&f->bus, (unsigned)e->a);
		return 0;
	}
	if (e->op == WRITER) {
		f->bus.writer = (unsigned)e->a;
		return 0;
	}
	uint64 v = call_formula(f, e);
	if (f->bus.reads) {
		totals(&f->bus);
	}
	return v;
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static std_bool valid(unsigned e)
{
	return !(e & 32) && (e < 192 || (e & 31) < 8);
}

static uint64 queue_value(const PartX *saved, const char *member, unsigned queue)
{
	char name[40];
	snprintf(name, sizeof(name), "state.queues.%s[%u]", member, queue);
	return part_value(saved, name);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
#define V(name) queue_value(saved, name, j)
	const F *f = context;
	unsigned directs = 0;
	(void)clock;
	for (unsigned j = 0; j < queues(f->config); j++) {
		uint64 head = V("head"), count = V("count"), direct = V("bypass");
		char event[32];
		/* It is saved for a queue that has one */
		snprintf(event, sizeof(event), "state.queues.direct[%u]", directs);
		PART_CHECK(head < 16 && count <= 16 && V("watermark") <= 16, "C03");
		PART_CHECK(!direct || valid((unsigned)part_value(saved, event)), "C01");
		directs += direct != 0;
		for (unsigned i = 0; i < count && i < 16; i++) {
			char name[40];
			snprintf(name, sizeof(name), "state.queues.entry[%u]", j * 16U + i);
			PART_CHECK(valid((unsigned)part_value(saved, name)), "C01");
		}
		PART_CHECK((!count && !direct) || (part_value(saved, "state.error") & BIT(16)), "C02");
	}
	PART_CHECK(!f->x.draining, "C02");
	for (unsigned i = 0; i < 8; i++) {
		char name[32];
		snprintf(name, sizeof(name), "state.mapping[%u]", i);
		PART_CHECK(part_value(saved, name) <= 0xffc, "C08");
	}
#undef V
}

static void saved(const void *context, PartX *to)
{
	const F *f = context;
	const X *x = &f->x;
	for (unsigned k = 0; k < 128; k++) {
		for (unsigned w = 0; w < 8; w++) {
			part_x(to, "state.sets.word", x->ram[k][w]);
		}
	}
	for (unsigned i = 0; i < 8; i++) {
		part_x(to, "state.mapping", x->map[i]);
	}
	for (unsigned i = 0; i < 5; i++) {
		part_x(to, "state.queue_number", x->route[i]);
	}
	part_x(to, "state.threshold", x->limit);
	part_x(to, "state.priority", x->priority);
	for (unsigned j = 0; j < queues(f->config); j++) {
		const Queue *q = &x->q[j];
		part_x(to, "state.queues.head", q->head);
		part_x(to, "state.queues.count", q->used);
		part_x(to, "state.queues.watermark", q->peak);
		part_x(to, "state.queues.bypass", q->direct >= 0);
		if (q->direct >= 0) {
			part_x(to, "state.queues.direct", (unsigned)q->direct);
		}
		for (unsigned i = 0; i < 16; i++) {
			part_x(to, "state.queues.entry", q->slot[(q->head + i) % 16]);
		}
	}
	for (unsigned i = 0; i < 4; i++) {
		part_x(to, "state.pending", x->pending[i]);
	}
	part_x(to, "state.enabled", x->eer);
	part_x(to, "state.secondary", x->ser);
	part_x(to, "state.missed", x->emr);
	part_x(to, "state.lines", x->high);
	part_x(to, "state.quick_enabled", x->qeer);
	part_x(to, "state.quick_secondary", x->qser);
	part_x(to, "state.quick_missed", x->qemr);
	for (unsigned j = 0; j < 4; j++) {
		part_x(to, "state.access", x->drae[j]);
		part_x(to, "state.quick_access", x->qrae[j]);
	}
	part_x(to, "state.interrupt_enable", x->ier);
	part_x(to, "state.interrupt_pending", x->ipr);
	part_x(to, "state.error", x->ccerr);
}

/* F01 to F30. A PaRAM word is memory. QENTRY is the history of the queue. */
#define W(r, v) {0, {WRITE, r, v}, 0, ""}
#define O(r, v, out) {0, {WRITE, r, v}, 0, out}
#define R(r, v) {0, {READ, r, 0}, v, ""}
#define E(n, v, out) {0, {INPUT, n, v}, 0, out}
#define SET(k, opt, src, dst, count, frames) W(P(k, OPT), opt), W(P(k, SRC), src), W(P(k, DST), dst), \
	W(P(k, COUNT), count), W(P(k, CCNT), frames)
#define SIMPLE(k, opt) SET(k, opt, 0, 512, 0x10004, 1)
#define STATIC4(k) W(P(k, OPT), STATIC), W(P(k, COUNT), 0x10004), W(P(k, CCNT), 1)
#define ACT(a) {0, {BUS, a, 0}, 0, ""}
#define ERROR "e3 e2"
#define FIRST "r0 s4 v50462976"
#define LAST " w512 s4 v50462976"
#define ONE FIRST LAST
#define TWO ONE " " ONE
#define FOUR TWO " " TWO
#define EIGHT FOUR " " FOUR
#define SIXTEEN EIGHT " " EIGHT
#define Q40 W(MAP, 0x51c), W(G + QEESR, 1)
#define TR(r, v) {0, {TC_READ, r, 0}, v, ""}
#define TW(r, v, out) {0, {TC_WRITE, r, v}, 0, out}
#define Z W(P(3, SRC), 100), W(PRI, 1), {0, {RESET, 0, 0}, 0, ""}, R(P(3, SRC), 0), R(STAT, 0), R(SLOT, 0), R(0, 0x40015300), TR(0, 0x40003b00), TR(0x100, 0)
static const PartStep f01[] = {Z, TR(4, 0x212), R(4, 0x213344), R(LIMIT, 0x1010)};
static const PartStep f01b[] = {Z, TR(4, 0x213), R(4, 0x203344), R(LIMIT, 0x10)};
static const PartStep f02[] = {SIMPLE(16, STATIC), E(16, 1, ""), E(16, 0, ""), E(16, 1, ""), R(G, 0x10000), R(EMR, 0),
	O(G + EESR, 0x10000, ONE), R(G, 0), R(STAT, 0)};
static const PartStep f03[] = {SIMPLE(3, IRQ | 5 << 12), W(DRAE, 8), O(H + ESR, 40, ONE), R(G + IPR, 32),
	R(H + IPR, 0), W(G + IESR, 32), W(DRAE, 40), R(H + IPR, 32), O(H + IEVAL, 1, "i1 i0"), W(H + ICR, 32), R(G + IPR, 0)};
static const PartStep f04[] = {W(G + EESR, 16), E(4, 1, ERROR), W(G + ESR, 64), R(EMR, 80), O(EVAL, 1, ERROR),
	W(EMCR, 16), R(EMR, 64), W(EMCR, 64), R(EMR, 0)};
static const PartStep f05[] = {SIMPLE(40, STATIC), SIMPLE(3, STATIC), W(MAP + 8, 0x51c), W(QROUTE, 0x100),
	R(MAP + 8, 0x51c), R(QROUTE, 0x100), W(P(40, CCNT), 1), W(G + QEESR, 4), W(P(40, CIDX), 7),
	ACT(TWICE), O(G + ESR, 8, FIRST " " ERROR LAST " " ONE), R(QEMR, 4), R(STAT + 4, 0)};
static const PartStep f06[] = {SIMPLE(0, STATIC), SIMPLE(2, STATIC), SIMPLE(7, STATIC), SIMPLE(40, STATIC), Q40,
	W(LIMIT, 0x1002), W(G + EESR, 0x84), ACT(SCAN), O(G + ESR, 1, ONE " " ERROR " " FIRST " a16908800" LAST " " TWO " " ONE),
	R(SLOT, 7), R(SLOT + 4, 0xc0), R(STAT, 0x01020003), R(ERR, 1), W(CLR, 1), R(STAT, 3)};
/* A QDMA request for a queue that does not exist waits until QDMAQNUM changes. C08 matters then. */
static const PartStep absent[] = {SIMPLE(40, STATIC), W(QROUTE, 2), Q40, W(P(40, CCNT), 1), R(STAT, 0), O(QROUTE, 0, ONE)};
#define GROUP(k) STATIC4(k), STATIC4(k + 1), STATIC4(k + 2), STATIC4(k + 3), STATIC4(k + 4), STATIC4(k + 5), \
	STATIC4(k + 6), STATIC4(k + 7)
static const PartStep f07[] = {GROUP(0), GROUP(8), GROUP(16), GROUP(24), O(G + ESR, UINT32_MAX, NULL),
	R(STAT, 0x0110000f), R(SLOT, 0x51), R(SLOT + 56, 0x5f), R(SLOT + 60, 0x50)};
#define FRAME(opt) SET(3, opt, 100, 512, 0x20004, 2), W(P(3, BIDX), 0x4fffc), W(P(3, CIDX), 0x140014), W(P(3, LINK), 0x3ffff)
#define COPY(src, dst, v) "r" #src " s4 v" #v " w" #dst " s4 v" #v
#define GO(out) O(G + ESR, 8, out)
static const PartStep f08[] = {FRAME(0), GO(COPY(100, 512, 1734763876)), GO(COPY(96, 516, 1667391840)),
	R(P(3, COUNT), 0x30004), R(P(3, CCNT), 1), GO(COPY(116, 536, 2004252020)), GO(COPY(112, 540, 1936879984)),
	GO(COPY(108, 544, 1869507948))};
static const PartStep f09[] = {FRAME(AB), GO(COPY(100, 512, 1734763876) " " COPY(96, 516, 1667391840)),
	R(P(3, COUNT), 0x20004), GO(COPY(120, 532, 2071624056) " " COPY(116, 536, 2004252020)),
	R(P(3, OPT), 0), R(P(3, LINK), 0xffff), R(P(3, CCNT), 0)};
static const PartStep f10[] = {W(P(3, OPT), STATIC | IRQ), W(P(40, OPT), STATIC | IRQ), Q40, GO(ERROR), W(P(40, CCNT), 0),
	R(G + IPR, 1), R(G + SER, 8), R(G + QSER, 1), W(EMCR, 8), W(QEMCR, 1), W(G + SECR, 8), W(G + QSECR, 1),
	W(G + ICR, 1), W(P(3, COUNT), 0x10000), W(P(3, CCNT), 1), GO(""), R(EMR, 0), R(G + IPR, 1)};
static const PartStep f11[] = {SIMPLE(40, 0), W(P(40, LINK), 0x4520), SIMPLE(41, STATIC), W(P(41, LINK), 0xffff),
	W(MAP, 0x500), W(G + QEESR, 1), O(P(40, OPT), 0, TWO), R(P(40, OPT), STATIC), R(P(40, COUNT), 0x10004),
	R(P(40, CCNT), 1), R(P(40, LINK), 0xffff)};
#define CODE(k, n) SIMPLE(k, STATIC | IRQ | (n) << 12)
#define F12(mode) SET(3, ICHAIN | IRQ | 9 << 12 | (mode), 0, 512, 0x20004, 1), W(P(3, LINK), 0xffff), \
	SIMPLE(9, STATIC), W(DRAE, 512), W(G + IESR, 512), GO(TWO), GO(NULL), R(G + IPR, 512)
static const PartStep f12[] = {F12(0), W(G + ICR, 512), F12(EARLY)};
static const PartStep f13[] = {CODE(1, 1), CODE(2, 2), W(DRAE, 6), W(G + IESR, 6), O(G + ESR, 6, ONE " i1 i0 " ONE),
	W(G + ICR, 2), O(H + IEVAL, 1, "i1 i0"), W(G + ICR, 4), O(G + ESR, 2, ONE " i1 i0")};
static const PartStep f14[] = {TW(0x140, 2, ""), SET(3, STATIC, 31, 513, 0x10040, 1), GO(NULL)};
static const PartStep f15[] = {TW(0x124, 13, ""), SET(3, STATIC | SAM, 31, 512, 0x10004, 1), GO("t1 t0"),
	TR(0x120, 4), TW(0x134, 0, ""), TR(0x120, 12), {0, {TC_REPLY, 1, 9}, 0, ""}, TR(0x120, 13),
	TR(0x12c, 0x10309), TW(0x128, 4, ""), TR(0x12c, 0x10309), TW(0x128, 1, ""), TR(0x12c, 0),
	TR(0x120, 8), TW(0x130, 1, "t1 t0")};
static const PartStep f16[] = {{0, {TC_COUNT, 32, 0}, 0, ERROR}, R(ERR, 0x10000), R(CCSTAT, 0x2010),
	{0, {TC_COUNT, 63, 0}, 0, ""}, R(CCSTAT, 0x3f10), {0, {TC_COUNT, 62, 0}, 0, ""}};
static const PartStep f17[] = {SIMPLE(3, STATIC), {0, {WRITER, 5, 0}, 0, ""}, W(P(3, OPT), 8), {0, {WRITER, 2, 0}, 0, ""},
	W(P(3, SRC), 0), R(P(3, OPT), 0x2000008), GO("r0 s4 p2 v50462976 w512 s4 p2 v50462976"), GO(NULL), R(P(3, OPT), 0x2000008)};
static const PartStep f18[] = {SIMPLE(0, STATIC), SIMPLE(1, STATIC), SIMPLE(2, STATIC), W(ROUTE, 0x100), ACT(REPOST),
	O(G + ESR, 7, FIRST " a6 a6 " ERROR LAST " " COPY(108, 512, 1869507948) " " ONE), R(EMR, 2)};
static const PartStep f19[] = {SET(3, STATIC | SAM | 0x200, 4096, 512, 0x10008, 1),
	GO(COPY(4096, 512, 50462976) " " COPY(4096, 516, 50462976)), W(P(3, OPT), STATIC | DAM | 0x200),
	GO(COPY(4096, 512, 50462976) " " COPY(4100, 512, 117835012))};
static const PartStep f20[] = {SIMPLE(4, STATIC), E(4, 1, ""), E(4, 1, ""), W(G + ECR, 16), W(G + EESR, 16),
	E(4, 1, ""), E(4, 0, ""), E(4, 1, ONE), W(G + EECR, 16), R(G + 0x20, 0), R(G, 0), R(G + ECR, 0)};
#define CONFIG W(MAP + 28, 0xfff), W(ROUTE + 12, 0x10000000), W(QROUTE, 0x10000000), W(PRI, 0xff), \
	{0, {BYTE, LIMIT, 0x11}, 0, ""}, W(DRAE, 8), W(QRAE, 128), W(G + EESR, 9), W(H + QEESR, 255), \
	R(MAP + 28, 0xffc), R(PRI, 0x77), R(H + 0x20, 8), R(H + QEER, 128)
static const PartStep f21[] = {CONFIG, R(ROUTE + 12, 0x10000000), R(QROUTE, 0x10000000), R(LIMIT, 0x1011)};
static const PartStep f21b[] = {CONFIG, R(ROUTE + 12, 0), R(QROUTE, 0), W(LIMIT, 0x1000), R(LIMIT, 0x1000)};
#define LOOP(n) SET(n, STATIC | CHAIN | (n) << 12, n, 512, 0x10001, 1)
#define CYCLE LOOP(0), LOOP(1), O(G + ESR, 3, NULL), R(ERR, 0x10000), R(STAT, 0x2020f), R(SLOT + 60, 0x80), R(SLOT, 0x81)
static const PartStep f22[] = {LOOP(0), O(G + ESR, 1, NULL), R(STAT, 0), R(ERR, 0x10000), R(CCSTAT, 0x11),
	O(CLR, 0x10000, NULL), R(ERR, 0x10000), O(P(0, OPT), STATIC, "r0 s1 v0 w512 s1 v0")};
static const PartStep f22b[] = {CYCLE, R(CCSTAT, 0x10011), ACT(STOP), O(P(0, OPT), STATIC, NULL), R(STAT, 0x20001)};
static const PartStep f23[] = {O(G + ESR, 8, ERROR), W(G + ESR, 8), W(G + ESR, 8), W(MAP + 8, 0x500), W(G + QEESR, 4),
	W(P(40, OPT), STATIC), W(P(40, OPT), STATIC), W(P(40, OPT), STATIC), R(G + ESR, 8), R(G + 0x80, 4),
	R(EMR, 8), R(QEMR, 4), R(CCSTAT, 0x13), W(G + QSECR, 4), R(G + 0x80, 0), SIMPLE(3, STATIC),
	O(G + SECR, 8, ONE), W(EMCR, 8), W(QEMCR, 4)};
static const PartStep f24[] = {SET(3, STATIC | IRQ, 0, 512, 0x10008, 1), ACT(FAIL_WRITE), GO(ONE " r4 s4 v117835012 w516 s4 f1"),
	R(G + IPR, 0), W(P(3, OPT), STATIC | IRQ | EARLY), ACT(FAIL_WRITE), GO(NULL), R(G + IPR, 1), ACT(FAIL_READ), GO("r0 s4 f1")};
static const PartStep f25[] = {SET(3, STATIC | AB, 64, 191, 0x80008, 1), W(P(3, BIDX), 0xa0008), GO(NULL),
	W(P(3, COUNT), 0x80003), W(P(3, BIDX), 0x30003), GO(NULL)};
static const PartStep f26[] = {CODE(3, 5), W(DRAE, 32), W(DRAE + 8, 32), W(G + IESR, 32), GO(ONE " i1 i0 i3 i2"),
	O(G + IEVAL, 1, "i1 i0 i3 i2"), SIMPLE(40, STATIC), Q40, {0, {HALF, P(40, CCNT), 1}, 0, ONE},
	{0, {HALF, P(40, CCNT) + 2, 0xffff}, 0, ONE}, R(P(40, CCNT), 1)};
static const PartStep f27[] = {SIMPLE(40, STATIC), W(P(40, LINK), 0xffff), W(MAP, 0x500), W(G + QEESR, 1),
	{0, {HALF, P(40, OPT), 0}, 0, ""}, O(P(40, OPT), 0, ONE " " ERROR), R(QEMR, 1), R(G + QSER, 1),
	W(G + QEECR, 1), R(G + QEER, 0)};
static const PartStep f28[] = {SIMPLE(3, STATIC), SIMPLE(5, STATIC), W(G + EESR, 32), ACT(EDGES), GO(FIRST " " ERROR " a32 a32" LAST " " ONE),
	W(G + EECR, 32), E(5, 0, ""), W(EMCR, 32), ACT(DISABLED), GO(FIRST " a32 a0" LAST), O(G + EESR, 32, ONE)};
static const PartStep f29[] = {CYCLE, R(CCSTAT, 0x10011), ACT(CLEAR), O(P(0, OPT), STATIC, NULL), R(STAT, 0x20001), O(P(1, OPT), STATIC, "r1 s1 v1 w512 s1 v1")};
/* The two queues can also be live together when the drain yields. */
static const PartStep live_queues[] = {LOOP(1), LOOP(2), LOOP(3), W(ROUTE, 0x1100), O(G + ESR, 14, NULL),
	R(STAT + 4, 0x10100), O(P(1, OPT), STATIC, NULL), O(P(2, OPT), STATIC, NULL), O(P(3, OPT), STATIC, NULL)};
static const PartStep registers[] = {
	W(MAP + 4, 4), W(MAP + 12, 12), W(MAP + 16, 16), W(MAP + 20, 20), W(MAP + 24, 24),
	W(ROUTE + 4, 1), W(ROUTE + 8, 1), W(DRAE + 16, 1), W(DRAE + 24, 1),
	W(QRAE + 4, 1), W(QRAE + 8, 1), W(QRAE + 12, 1),
	R(MAP + 4, 4), R(MAP + 12, 12), R(MAP + 16, 16), R(MAP + 20, 20), R(MAP + 24, 24),
	R(ROUTE + 4, 1), R(ROUTE + 8, 1), R(DRAE + 16, 1), R(DRAE + 24, 1),
	R(QRAE + 4, 1), R(QRAE + 8, 1), R(QRAE + 12, 1)
};
static const PartStep chain[] = {O(G + ESR, 512, ERROR), SIMPLE(9, STATIC), SET(3, ICHAIN | 9 << 12, 0, 512, 0x20004, 1),
	GO(ONE), R(G + 0x18, 512), O(G + SECR, 512, ONE)};
static const PartStep f30[] = {SIMPLE(0, STATIC), SIMPLE(1, STATIC), W(ROUTE, 0x11), W(LIMIT, 0x110), O(G + ESR, 3, ERROR " " TWO),
	R(SLOT + 64, 0x41), R(STAT + 4, 0x1010001), W(CLR, 2), R(STAT + 4, 1), R(STAT, 0)};

#define SCRIPT(n) PART_SCRIPT("F" #n, 0, f##n)
static const PartScript scripts[] = {
	SCRIPT(01), PART_SCRIPT("F01, unit 1", 1, f01b), SCRIPT(02), SCRIPT(03), SCRIPT(04), SCRIPT(05), SCRIPT(06),
	SCRIPT(07), SCRIPT(08), SCRIPT(09), SCRIPT(10), SCRIPT(11), SCRIPT(12), SCRIPT(13), SCRIPT(14), SCRIPT(15), SCRIPT(16),
	SCRIPT(17), SCRIPT(18), SCRIPT(19), SCRIPT(20), SCRIPT(21), PART_SCRIPT("F21, unit 1", 1, f21b),
	PART_SLOW_SCRIPT("F22", 0, f22), PART_SLOW_SCRIPT("F22, two chains", 0, f22b), SCRIPT(23), SCRIPT(24), SCRIPT(25),
	PART_SCRIPT("F26", 2, f26), SCRIPT(27), SCRIPT(28), PART_SLOW_SCRIPT("F29", 0, f29), SCRIPT(30), PART_SCRIPT("S08, both queues", 0, live_queues),
	PART_SCRIPT("S12, all regions", 0, registers), PART_SCRIPT("S05, blocked chain", 0, chain),
	PART_SCRIPT("C08, QDMA without a queue", 0, absent)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; const X *x = &f->x; (void)last; (void)T; (void)x; return (condition); }
AT(s01, (x->pending[ER] & 0x10000) && !(x->eer & 0x10000))
AT(s02, (x->high & 16) && !(x->pending[ER] & 16))
AT(s03, x->q[0].head == 15 && x->q[0].peak == 16 && x->q[0].slot[0] == 0x51)
AT(s04, x->ser && x->qser && x->pending[MANUAL] && x->pending[QER])
AT(s05a, x->ram[3][SRC] == 96 && x->ram[3][COUNT] == 0x10004)
AT(s05b, x->ram[3][SRC] == 116 && x->ram[3][COUNT] == 0x30004)
AT(s06a, x->map[0] == 0x500 && x->qeer == 1 && x->ram[40][LINK] == 0x4520)
AT(s06b, x->qeer == 1 && x->ram[40][OPT] == STATIC && x->ram[40][LINK] == 0xffff)
AT(s07, (x->ier & x->ipr & x->drae[0]) == 6)
AT(s08a, x->q[0].direct == 0x80 && x->ccerr == 0x10000)
AT(s08b, x->q[0].used == 2 && x->ccerr == 0x10000)
AT(s09, x->q[0].used == 2 && f->bus.action == STOP)
AT(s10, x->emr == 80)
AT(s11, f->bus.action == REPOST && x->route[0] == 0x100)
AT(s12, x->priority == 0x77 && x->qrae[0] == 128 && x->qeer == 128)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05, array", s05a}, {"S05, frame", s05b},
	{"S06, before", s06a}, {"S06, after", s06b}, {"S07", s07}, {"S08, direct", s08a}, {"S08, slots", s08b},
	{"S09", s09}, {"S10", s10}, {"S11", s11}, {"S12", s12}
};

#define ISSUE "hakoniwalab/athrill-device#287"
static const PartKnown known[] = {
	{"N1", ISSUE}, {"N2", ISSUE}, {"N3", ISSUE}, {"N4", ISSUE},
	{"L1, synchronous TC", ISSUE}, {"L3, idle TC", ISSUE}
};

#define HIGH "the bits above channel 7 are never used"
static const PartNeedless needless[] = {
	{"limit state.sets.word", "a larger CCNT only asks for more frames, each with its own event"},
	{"limit state.queues.count", "slots are counted modulo 16 and a run ends after 65536 transfers"},
	{"limit state.queues.watermark", "it is only compared and read"},
	{"limit state.pending", HIGH}, {"limit state.quick_enabled", HIGH}, {"limit state.quick_secondary", HIGH},
	{"limit state.quick_missed", HIGH}, {"limit state.quick_access", HIGH}
};

#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(always, f != NULL)
WHEN(live, f->x.q[0].used != 0)
WHEN(direct, f->x.q[0].direct >= 0)
WHEN(idle, f->x.q[0].used == 0 && !f->x.ccerr)
WHEN(waiting, f->x.pending[QER] & ~f->x.qser & 1)
static const PartBad bad[] = {
	{"C01", "state.queues.entry", 0x20, live},
	{"C01", "state.queues.entry", 0xc8, live},
	{"C01", "state.queues.direct[0]", 0x20, direct},
	{"C02", "state.error", 0, live},
	{"C02", "state.queues.count[0]", 1, idle},
	{"C03", "state.queues.head[0]", 16, always},
	{"C03", "state.queues.count[0]", 17, always},
	{"C03", "state.queues.watermark[0]", 17, always},
	{"C08", "state.mapping[0]", 0x1000, waiting}
};

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned regs[] = {G, G + ESR, G + EESR, G + EECR, G + SECR, G + IESR, G + ICR, G + IEVAL,
		G + QEESR, G + QSECR, G + QEECR, H + IER, H + ESR, H + QEER, H + IEVAL, PRI, LIMIT, ERR, CLR, EVAL,
		EMCR, QEMCR, CCSTAT, STAT, STAT + 4, SLOT, SLOT + 64, MAP, QROUTE, DRAE, QRAE, ROUTE, 0x1234};
	static const unsigned opt[] = {STATIC, 0, AB, IRQ, EARLY | CHAIN | 0x9000, ICHAIN | 0x9000, STATIC | SAM | 0x200,
		STATIC | DAM | 0x100};
	const F *f = context;
	unsigned n = part_random(random, 8), k = part_random(random, 4), kind = part_random(random, 16);
	uint32 bit = BIT(n);
	if (kind < 2) {
		return (PartEvent){INPUT, n, kind};
	}
	if (kind < 5) {
		return (PartEvent){WRITE, G + ESR, bit | BIT(k)};
	}
	if (kind < 8) {
		unsigned word = part_random(random, 8);
		uint32 values[] = {PART_PICK(random, opt), 4 * n, 0x10004 + k * 0x10000, 512 + 4 * n, 0x40004, 0x2ffff, 0xc000c, 2};
		return (PartEvent){WRITE, P(k, word), values[word]};
	}
	if (kind == 8) {
		return (PartEvent){WRITE, MAP + n * 4, (k << 5) | 28};
	}
	if (kind == 9) {
		return (PartEvent){WRITE, P(k, CCNT), 1};
	}
	if (kind == 10) {
		return (PartEvent){WRITE, G + QEESR, bit};
	}
	unsigned r = PART_PICK(random, regs);
	if (kind == 11 || kind == 12) {
		return (PartEvent){READ, r, 0};
	}
	if (r == QROUTE || r == ROUTE) {
		bit = BIT(n * 4);
	}
	if (r == LIMIT) {
		bit = 0x1002;
	}
	if (r == MAP) {
		bit = 0x51c;
	}
	if (r == G + ESR && f->x.ser) {
		bit |= f->x.ser;
	}
	return (PartEvent){WRITE, r, bit};
}

/* The model ends a chain that never ends itself after 65536 transfers, and reports it. Each further event would only
 * start it again. A report that was there before the first event does not count. */
static std_bool enough(void *world)
{
	World *w = world;
	std_bool reported = (call_model(w, &(PartEvent){READ, ERR, 0}) & BIT(16)) != 0;
	std_bool ended = w->watched && reported && !w->reported;
	w->watched = TRUE;
	w->reported = reported;
	return ended;
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1};
	static const char *const each[] = {"state.mapping", "state.queue_number", "state.queues.head", "state.queues.count",
		"state.queues.watermark", "state.queues.bypass", "state.queues.direct", "state.pending", "state.access", "state.quick_access", NULL};
	PartCheck check = {
		.name = "am1808-edma", .state = model->state, .configs = 4, .open = open_world, .close = close_world,
		.instance = instance, .model = apply, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = saved, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .enough = enough, .waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .needless = needless,
		.needless_count = PART_COUNT(needless), .runs = 4, .steps = 16, .broken = 200
	};
	return part_check_main(&check, argc, argv);
}
