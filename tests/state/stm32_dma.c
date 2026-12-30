/* docs/design/state/stm32-dma.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "athrill_channel.h"
#include "models.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { TICK, RESET, READ, READ_NULL, WRITE, ASK, LOWER, BAD_LINE, CHAIN };
enum { F7, H7, CONFIG_COUNT };
enum { BASE = 0x6000, STREAMS = 8, PORTS = 4, ROOM = 16 };

/* Bus addresses: PORTS ports of 0x20 bytes, the DMA itself, no answer, and a place where accesses are only counted.
 * The rest is memory. A byte of it has its address + 1. The ports give 1, 2, 3 ... */
enum { PORT = 0x100, PORT_SIZE = 0x20, NOBODY = 0xe000, QUIET = 0xf000, ENDS = 0x10000, MOST = 60 };

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }
/* a of a request: port, stream and channel. b: it falls at so many accesses to the port */
#define LINE(port, stream, channel) ((uint64)(port) | (uint64)(stream) << 8 | (uint64)(channel) << 16)

/* What the bus and the other parts are, the same in F and in the world */
typedef struct {
	void (*request)(void *context, uint32 stream, uint32 channel, std_bool level);
	void (*registers)(void *context, uint32 address, uint32 size, uint32 value);
} Calls;
typedef struct {
	uint32 next;		/* byte of a port */
	struct { uint32 stream, channel, left, then; } ask[PORTS];	/* then: 1 + a port that asks after it */
	uint32 quiet, busy;	/* accesses there, and all others of this event */
} Outside;

static uint32 low(uint32 value, uint32 size) { return size == 4U ? value : value & ((1U << (8U * size)) - 1U); }

static void ask(Outside *o, const Calls *calls, void *context, const PartEvent *e)
{
	uint32 u = (uint32)e->a & 0xffU, s = (uint32)(e->a >> 8 & 0xffU), c = (uint32)(e->a >> 16);
	o->ask[u].stream = s;
	o->ask[u].channel = c;
	o->ask[u].left = (uint32)e->b;
	calls->request(context, s, c, TRUE);
}

static std_bool bus(Outside *o, const Calls *calls, void *context, uint32 address, uint32 size, uint32 *value, std_bool write)
{
	std_bool port = address >= PORT && address < PORT + PORTS * PORT_SIZE;
	if (address >= QUIET && address < ENDS) {
		o->quiet++;
		*value = write ? *value : 0U;
		return TRUE;
	}
	if (++o->busy > MOST) {		/* a circular stream whose line stays high would not end */
		for (uint32 i = 0; i < STREAMS * 16U; i++) {
			calls->request(context, i / 16U, i % 16U, FALSE);
		}
	}
	part_output(write ? 'w' : 'r', address);
	if (write) {
		part_output('v', low(*value, size));
	}
	if (address >= NOBODY && address < QUIET) {
		return FALSE;
	}
	if (!write) {
		*value = 0;
		for (uint32 i = 0; i < size; i++) {
			*value |= (port ? ++o->next & 0xffU : (address + i + 1U) & 0xffU) << (8U * i);
		}
	} else if (address >= BASE && address < BASE + 0x400U) {
		calls->registers(context, address, size, low(*value, size));
	}
	if (port) {
		uint32 u = (address - PORT) / PORT_SIZE, then = o->ask[u].then;
		if (o->ask[u].left != 0U && --o->ask[u].left == 0U) {
			calls->request(context, o->ask[u].stream, o->ask[u].channel, FALSE);
		}
		if (then != 0U) {
			o->ask[u].then = 0;
			o->ask[then - 1U].left = 1;
			calls->request(context, o->ask[then - 1U].stream, o->ask[then - 1U].channel, TRUE);
		}
	}
	return TRUE;
}

static void chain(Outside *o, const PartEvent *e)
{
	uint32 u = (uint32)e->a & 0xffU;
	o->ask[u].stream = (uint32)(e->a >> 8 & 0xffU);
	o->ask[u].channel = (uint32)(e->a >> 16);
	o->ask[e->b].then = u + 1U;
}

/* The world around the model */

typedef struct {
	void *dma;
	Outside o;
	AthrillDeviceNode node;
	const AthrillDeviceDmaProviderOps *provider;
} World;

static void world_request(void *context, uint32 stream, uint32 channel, std_bool level)
{
	World *w = context;
	uint32 cells[] = {stream, channel};
	AthrillDeviceDmaRequestLine line = { .cells = {0}, .cell_count = 2 };
	line.cells[0] = cells[0];
	line.cells[1] = cells[1];
	(void)w->provider->request(w->dma, &line, level);
}

static void world_registers(void *context, uint32 address, uint32 size, uint32 value)
{
	World *w = context;
	(void)athrill_device_stm32_dma_model.mmio->write(w->dma, address, size, value);
}
static const Calls world_calls = {world_request, world_registers};

static uint64 time_now(void *context) { (void)context; part_touch(); return 0; }
static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	part_output(high ? 'h' : 'l', line.value);
	return 0;
}

static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	World *w = context;
	uint32 value = 0;
	std_bool done = bus(&w->o, &world_calls, w, (uint32)address, size, &value, FALSE);
	for (uint32 i = 0; i < size; i++) {
		((uint8 *)data)[i] = (uint8)(value >> (8U * i));
	}
	return done ? 0 : -1;
}

static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	World *w = context;
	uint32 value = 0;
	for (uint32 i = 0; i < size; i++) {
		value |= (uint32)((const uint8 *)data)[i] << (8U * i);
	}
	return bus(&w->o, &world_calls, w, (uint32)address, size, &value, TRUE) ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	part_touch();
	*value = index == 0U ? BASE : 0x400U;
	return strcmp(name, "reg") == 0 && index < 2U ? 0 : -1;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	line->value = index;
	return 0;
}

static sint32 dma_provide(void *context, const AthrillDeviceDmaProviderOps *ops, void *instance)
{
	(void)instance;
	((World *)context)->provider = ops;
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .irq_set = irq_set, .memory_read = memory_read, .memory_write = memory_write
	};
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = get_u32 };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .dma_provide = dma_provide
	};
	const AthrillDeviceModelOps *model = &athrill_device_stm32_dma_model;
	World *w = calloc(1, sizeof(*w));
	(void)config;	/* the model does not know which chip it is in (N11) */
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->node = (AthrillDeviceNode){ .path = "/dma", .matched_compatible = "st,stm32-dma-v1", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->dma) != 0 || model->connect(w->dma, &connect) != 0 || model->reset(w->dma) != 0) {
		part_fail("cannot create the part");
	}
	return w;
}

static void close_world(void *world)
{
	athrill_device_stm32_dma_model.destroy(((World *)world)->dma);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->dma; }
static void carry(void *from, void *to) { ((World *)to)->o = ((World *)from)->o; }

static uint64 bad_line(const AthrillDeviceDmaProviderOps *provider, void *dma, uint64 kind)
{
	AthrillDeviceDmaRequestLine line = { .cell_count = kind == 1U ? 1U : 2U };
	line.cells[0] = kind == 2U ? STREAMS : 0U;
	line.cells[1] = kind == 3U ? 16U : 0U;
	return (uint64)(int64_t)provider->request(dma, kind == 0U ? NULL : &line, TRUE);
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	const AthrillDeviceModelOps *model = &athrill_device_stm32_dma_model;
	uint64 slot = 0, address = BASE + offset_of(e);
	uint32 before = w->o.quiet;
	(void)clock;
	w->o.busy = 0;
	switch (e->op) {
	case TICK:
		return 0;
	case RESET:
		return (uint64)(int64_t)model->reset(w->dma);
	case ASK:
		ask(&w->o, &world_calls, w, e);
		return w->o.quiet - before;
	case LOWER:
		world_request(w, (uint32)(e->a >> 8 & 0xffU), (uint32)(e->a >> 16), FALSE);
		return 0;
	case BAD_LINE:
		return bad_line(w->provider, w->dma, e->a);
	case CHAIN:
		chain(&w->o, e);
		return 0;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->dma, address, size_of(e), e->b);
	default:
		return model->mmio->read(w->dma, address, size_of(e), e->op == READ ? &slot : NULL) == 0 ? slot : UINT64_MAX;
	}
}

/* F */

enum {
	N1 = 1, N2 = 2, N3 = 4, N4 = 8, N5 = 16, N6 = 32, N7 = 64, N8 = 128, N9 = 256, N10 = 512, N11 = 1024, N12 = 2048, N13 = 4096
};
enum { CR, NDTR, PAR, M0AR, M1AR, FCR };
enum { EN = 1, TEIE = 4, HTIE = 8, TCIE = 0x10, PFCTRL = 0x20, SEND = 0x40, COPY = 0x80, CIRC = 0x100, PINC = 0x200, MINC = 0x400,
	PINCOS = 0x8000, DBM = 0x40000, CT = 0x80000, BURSTS = 0x1e00000 };
enum { FE = 1, TE = 8, HT = 0x10, TC = 0x20 };
enum { DMDIS = 4, FEIE = 0x80, LEVEL = 0x38 };

#define LINES(X) X(Z01) X(M01) X(M02) X(R01) X(R02) X(R03) X(I01) X(I02) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(B01) X(B02) \
	X(B03) X(B04) X(B05) X(B06) X(G01) X(G02) X(G03) X(G04) X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(D07) X(H01) X(H02) X(H03) X(H04) \
	X(S01) X(S02) X(S03)
PART_LINES(LINES);

typedef struct {
	uint32 cr, fc, pa, ma[2], r, n, f, req;
	uint8 q[ROOM + 4];
	uint32 held;
	std_bool high;
	uint32 begun;		/* CR when it was enabled (N1) */
	uint64 at;		/* the next address of memory, as the code counts it (N6) */
} Stream;
typedef struct {
	unsigned config, known;
	Stream s[STREAMS];
	std_bool serving, moving[STREAMS], stopping[STREAMS];
	Outside o;
} F;

typedef struct { uint32 p, m, channel; std_bool send, copy, circular, port_moves, memory_moves; } Setting;

static Setting setting(const F *f, const Stream *s)
{
	uint32 now = s->cr, then = f->known & N1 ? s->begun : s->cr, mask = f->known & N10 ? 7U : 15U;
	return (Setting){ .p = 1U << (then >> 11 & 3U), .m = 1U << (then >> 13 & 3U), .channel = then >> 25 & mask,
		.send = (then & 0xc0U) == SEND, .copy = (then & 0xc0U) == COPY && !(f->known & N9), .circular = (then & CIRC) != 0U,
		.port_moves = (now & PINC) && !(f->known & N8), .memory_moves = (then & MINC) != 0U };
}
static unsigned bank(const F *f, const Stream *s) { return !(f->known & N7) && (s->cr & DBM) && (s->cr & CT) ? 1U : 0U; }
static std_bool direct(const Stream *s) { return !(s->fc & DMDIS); }
static uint32 threshold(const Stream *s) { return 4U * ((s->fc & 3U) + 1U); }

static void line_level(F *f, uint32 number)
{
	Stream *s = &f->s[number];
	std_bool now = (s->f & ((s->cr & 0x1eU) << 1)) || ((s->f & FE) && (s->fc & FEIE));
	if (!(f->known & N2) && now != s->high) {
		L(I01);
		s->high = now;
		part_output(now ? 'h' : 'l', number);
	}
}

static void set_flag(F *f, uint32 number, uint32 flag)
{
	Stream *s = &f->s[number];
	s->f |= flag;
	if ((f->known & N2) && (s->cr << 1 & 0x3cU & flag)) {
		part_output('h', number);
	}
	line_level(f, number);
}

static const Calls f_calls;

/* One access. Past the end of 32 bits nobody is asked, and no flag tells it. */
typedef enum { DONE, REFUSED, PAST } Answer;
static Answer reach(F *f, uint64 address, uint32 size, uint32 *value, std_bool write)
{
	if (address > UINT32_MAX) {
		L(D06);
		return PAST;
	}
	return bus(&f->o, &f_calls, f, (uint32)address, size, value, write) ? DONE : REFUSED;
}

static uint32 taken(Stream *s, uint32 size)
{
	uint32 value = 0;
	for (uint32 i = 0; i < size; i++) {
		value |= i < s->held ? (uint32)s->q[i] << (8U * i) : 0U;
	}
	s->held -= size < s->held ? size : s->held;
	memmove(s->q, s->q + size, s->held);
	return value;
}

static void put(Stream *s, uint32 value, uint32 size)
{
	for (uint32 i = 0; i < size && s->held < sizeof(s->q); i++) {
		s->q[s->held++] = (uint8)(value >> (8U * i));
	}
}

static uint64 port_address(const Stream *s, const Setting *c)
{
	return (uint32)(s->pa + (c->port_moves ? (s->n - s->r) * (s->cr & PINCOS ? 4U : c->p) : 0U));
}

static uint64 memory_address(const F *f, const Stream *s, const Setting *c)
{
	uint64 done = (uint64)(s->n - s->r) * c->p;
	if (f->known & N6) {
		return s->at;
	}
	return s->ma[bank(f, s)] + (c->memory_moves ? c->send ? done + s->held : done - s->held : 0U);
}

/* Read ahead */
static Answer fill(F *f, Stream *s)
{
	Setting c = setting(f, s);
	uint64 left = (uint64)s->r * c.p, most = direct(s) ? c.p : ROOM;
	while (s->held + c.m <= (most < left ? most : left)) {
		uint32 value = 0;
		L(D01);
		Answer answer = reach(f, memory_address(f, s, &c), c.m, &value, FALSE);
		if (answer != DONE) {
			return answer;
		}
		put(s, value, c.m);
	}
	return DONE;
}

static Answer drain(F *f, Stream *s, std_bool all)
{
	Setting c = setting(f, s);
	while (s->held >= c.m || (all && s->held != 0U)) {
		L(D04);
		uint64 address = memory_address(f, s, &c);
		uint32 value = taken(s, c.m);
		Answer answer = reach(f, address, c.m, &value, TRUE);
		if (answer != DONE) {
			return answer;
		}
		s->at += c.memory_moves ? c.m : 0U;
	}
	return DONE;
}

static void off(F *f, Stream *s, std_bool stopped)
{
	if (stopped && !(f->known & N12)) {
		if (!setting(f, s).send) {
			L(S02);
			(void)drain(f, s, TRUE);
		}
		L(S03);
		set_flag(f, (uint32)(s - f->s), TC);
	}
	s->held = 0;
}

static void failed(F *f, uint32 number, Answer answer)
{
	Stream *s = &f->s[number];
	if (answer == REFUSED) {
		L(D07);
		s->cr &= ~(uint32)EN;
		s->held = 0;
		set_flag(f, number, TE);
	}
}

/* As the code moves the data: it reads what this item needs, and writes each whole word */
static Answer item_on_demand(F *f, Stream *s, const Setting *c)
{
	uint32 value = 0;
	Answer answer;
	if (!c->send) {
		if ((answer = reach(f, port_address(s, c), c->p, &value, FALSE)) != DONE) {
			return answer;
		}
		if (s->held + c->p > 8U) {
			return PAST;
		}
		put(s, value, c->p);
		return drain(f, s, s->r == 1U);
	}
	if ((uint64)s->r * c->p < s->held) {
		return PAST;
	}
	uint64 words = (s->r * (uint64)c->p - s->held + c->m - 1U) / c->m;
	while (s->held < c->p) {
		if (words-- == 0U) {
			return PAST;
		}
		if ((answer = reach(f, s->at, c->m, &value, FALSE)) != DONE) {
			return answer;
		}
		put(s, value, c->m);
		s->at += c->memory_moves ? c->m : 0U;
	}
	value = taken(s, c->p);
	return reach(f, port_address(s, c), c->p, &value, TRUE);
}

/* One item. FALSE: it has failed */
static std_bool item(F *f, uint32 number)
{
	Stream *s = &f->s[number];
	Setting c = setting(f, s);
	uint32 value = 0;
	Answer answer;
	if (f->known & N6) {
		answer = item_on_demand(f, s, &c);
	} else if (c.send) {
		L(D02);
		answer = PAST;		/* nothing to send: the memory has ended */
		if (s->held >= c.p) {
			value = taken(s, c.p);
			answer = reach(f, port_address(s, &c), c.p, &value, TRUE);
		}
	} else {
		L(D03);
		answer = reach(f, port_address(s, &c), c.p, &value, FALSE);
		if (answer == DONE) {
			put(s, value, c.p);
			s->r--;
			if (direct(s) || s->held >= threshold(s) || s->r == 0U) {
				answer = drain(f, s, s->r == 0U);
			}
			s->r++;
		}
	}
	if (answer != DONE) {
		failed(f, number, answer);
		return FALSE;
	}
	s->r--;
	if (!(f->known & N6) && c.send && s->r != 0U && (s->cr & EN) && (direct(s) || s->held <= threshold(s))) {
		L(D05);
		failed(f, number, fill(f, s));
	}
	std_bool last = s->r == 0U, half = s->n - s->r == (s->n > 1U ? s->n / 2U : 1U);
	if (half && !last) {
		L(H01);
		set_flag(f, number, HT);
	}
	if (last) {
		L(H02);
		std_bool again = (s->cr & CIRC) != 0U, reload = f->known & N1 ? c.circular : again;
		if (!again) {
			s->cr &= ~(uint32)EN;
		}
		if (reload) {
			L(H03);
			s->cr ^= !(f->known & N7) && (s->cr & DBM) ? CT : 0U;
			s->r = s->n;
			s->held = 0;
			s->at = s->ma[bank(f, s)];
		}
		set_flag(f, number, TC);
		if (half) {
			L(H04);
			set_flag(f, number, HT);
		}
		if (!(f->known & N6) && reload && c.send && (s->cr & EN)) {
			failed(f, number, fill(f, s));
		}
	}
	return TRUE;
}

static std_bool step(F *f, uint32 number)
{
	Stream *s = &f->s[number];
	f->moving[number] = TRUE;
	std_bool done = item(f, number);
	f->moving[number] = FALSE;
	if (f->stopping[number]) {
		L(S01);
		f->stopping[number] = FALSE;
		off(f, s, done);
	}
	return done;
}

static uint32 now_channel(const F *f, const Stream *s) { return s->cr >> 25 & (f->known & N10 ? 7U : 15U); }

static void serve(F *f)
{
	uint32 total = 0;
	std_bool some = TRUE;
	if (f->serving) {
		L(G02);
		return;
	}
	f->serving = TRUE;
	while (some && total < 0x40000U) {
		some = FALSE;
		L(G03);
		for (uint32 i = 0; i < STREAMS; i++) {
			const Stream *s = &f->s[i];
			if ((s->cr & EN) && s->r != 0U && (s->req >> now_channel(f, s) & 1U) && setting(f, s).channel == now_channel(f, s) && step(f, i)) {
				L(G04);
				some = TRUE;
				total++;
			}
		}
	}
	f->serving = FALSE;
}

static void begin(F *f, uint32 number)
{
	Stream *s = &f->s[number];
	unsigned k = f->known;
	L(B01);
	if (k & N3) {
		s->n = s->r;
	} else {
		s->r = s->n;
	}
	s->held = 0;
	std_bool copy = (s->cr & 0xc0U) == COPY && !(k & N9);
	if (copy) {
		L(B02);
		s->fc |= DMDIS;
		s->cr &= ~(uint32)PFCTRL;
	}
	if ((s->cr & DBM) && !(k & N7)) {
		L(B03);
		s->cr |= CIRC;
	}
	if (!(k & N4) && direct(s)) {
		L(B04);
		s->cr = (s->cr & ~(0x6000U | BURSTS)) | (s->cr & 0x1800U) << 2;
	}
	if (!(k & N4) && (direct(s) || (s->cr & 0x600000U))) {
		s->cr &= ~(uint32)PINCOS;
	}
	if (s->n == 0U || (s->cr >> 11 & 3U) == 3U || (s->cr >> 13 & 3U) == 3U) {
		L(B05);
		s->cr &= ~(uint32)EN;
		return;
	}
	uint32 burst = s->cr >> 23 & 3U, bytes = (1U << (s->cr >> 13 & 3U)) << (burst + 1U);
	if (!(k & N13) && burst != 0U && threshold(s) % bytes != 0U) {
		L(B06);
		s->cr &= ~(uint32)EN;
		set_flag(f, number, FE);
		return;
	}
	s->begun = s->cr;
	s->at = s->ma[bank(f, s)];
	if (!(k & N6) && setting(f, s).send) {
		failed(f, number, fill(f, s));
	}
	for (uint32 left = copy ? s->r : 0U; left != 0U && (s->cr & EN) && step(f, number); left--) {
	}
	serve(f);
}

static void write_control(F *f, uint32 number, uint32 mask, uint32 value)
{
	Stream *s = &f->s[number];
	uint32 old = s->cr, v = (old & ~mask) | value;
	if (f->config == H7 && !(f->known & N11)) {
		v &= ~0x1e000000U;
	}
	if ((old & EN) && !(f->known & N1)) {
		L(W07);
		v = (old & ~0x1fU) | (v & 0x1fU);
	}
	s->cr = v;
	if (f->moving[number]) {
		if (!(old & EN)) {
			s->cr &= ~(uint32)EN;
		}
		f->stopping[number] |= (old & EN) && !(s->cr & EN);
	} else if ((old & EN) && !(v & EN)) {
		L(S01);
		off(f, s, TRUE);
	} else if (!(old & EN) && (v & EN)) {
		L(W06);
		begin(f, number);
	}
	line_level(f, number);
}

static uint32 read_word(const F *f, uint32 o)
{
	if (o <= 4U) {
		uint32 word = 0;
		L(R01);
		for (uint32 i = 0; i < 4U; i++) {
			word |= f->s[o + i].f << (i / 2U * 16U + i % 2U * 6U);
		}
		return word;
	}
	if (o < 0x10U || o >= 0x10U + 0x18U * STREAMS) {
		L(R03);
		return 0;
	}
	L(R02);
	const Stream *s = &f->s[(o - 0x10U) / 0x18U];
	uint32 level = s->held == 0U ? 4U : s->held >= ROOM ? 5U : s->held / 4U;
	switch ((o - 0x10U) % 0x18U / 4U) {
	case CR: return s->cr;
	case NDTR: return s->r;
	case PAR: return s->pa;
	case M0AR: return s->ma[0];
	case M1AR: return s->ma[1];
	default: return f->known & N5 ? s->fc : (s->fc & ~(uint32)LEVEL) | (direct(s) ? 4U : level) << 3;
	}
}

static void write_word(F *f, uint32 o, uint32 mask, uint32 value)
{
	if (o == 8U || o == 12U) {
		L(I02);
		for (uint32 i = 0; i < 4U; i++) {
			uint32 number = o - 8U + i;
			f->s[number].f &= ~(value >> (i / 2U * 16U + i % 2U * 6U));
			line_level(f, number);
		}
		return;
	}
	if (o < 0x10U || o >= 0x10U + 0x18U * STREAMS) {
		return;
	}
	uint32 number = (o - 0x10U) / 0x18U, j = (o - 0x10U) % 0x18U / 4U;
	Stream *s = &f->s[number];
	uint32 v = (read_word(f, o) & ~mask) | value;
	if (j == CR) {
		write_control(f, number, mask, value);
	} else if (j == FCR) {
		L(W05);
		if (f->known & N5) {
			s->fc = v;
		} else {
			s->fc = s->cr & EN ? (s->fc & ~(uint32)FEIE) | (v & FEIE) : v & ~(uint32)LEVEL;
		}
		line_level(f, number);
	} else if (s->cr & EN) {
		if ((j == M0AR || j == M1AR) && (s->cr & DBM) && !(f->known & N7)) {
			if (bank(f, s) == j - M0AR) {
				L(W04);
				failed(f, number, REFUSED);
			} else {
				L(W03);
				s->ma[j - M0AR] = v;
			}
		} else {
			L(W02);
		}
	} else {
		L(W01);
		if (j == NDTR) {
			s->n = s->r = v & 0xffffU;
		} else {
			*(j == PAR ? &s->pa : &s->ma[j - M0AR]) = v;
		}
	}
}

static uint64 access(F *f, uint64 d, uint32 size, std_bool write, uint32 data)
{
	if (d >= 0x400U || (size != 1U && size != 2U && size != 4U)) {
		L(M01);
		return UINT64_MAX;
	}
	L(M02);
	uint32 o = (uint32)d & ~3U, b = 8U * ((uint32)d & 3U), mask = (size == 4U ? UINT32_MAX : (1U << (8U * size)) - 1U) << b;
	if (!write) {
		return read_word(f, o) >> b;
	}
	write_word(f, o, mask, data << b & mask);
	return 0;
}

static void f_request(void *context, uint32 stream, uint32 channel, std_bool level)
{
	F *f = context;
	L(G01);
	f->s[stream].req = (f->s[stream].req & ~(1U << channel)) | (level ? 1U << channel : 0U);
	if (level) {
		serve(f);
	}
}

static void f_registers(void *context, uint32 address, uint32 size, uint32 value)
{
	(void)access(context, address - BASE, size, TRUE, value);
}
static const Calls f_calls = {f_request, f_registers};

static void reset_part(F *f)
{
	L(Z01);
	for (uint32 i = 0; i < STREAMS; i++) {
		std_bool high = f->s[i].high;
		f->s[i] = (Stream){ .fc = 0x21, .high = high };
		line_level(f, i);
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	reset_part(f);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 before = f->o.quiet;
	(void)clock;
	f->known = known;
	f->o.busy = 0;
	switch (e->op) {
	case TICK:
		return 0;
	case RESET:
		reset_part(f);
		return 0;
	case ASK:
		ask(&f->o, &f_calls, f, e);
		return f->o.quiet - before;
	case LOWER:
		f_request(f, (uint32)(e->a >> 8 & 0xffU), (uint32)(e->a >> 16), FALSE);
		return 0;
	case BAD_LINE:
	case READ_NULL:
		L(M01);
		return UINT64_MAX;
	case CHAIN:
		chain(&f->o, e);
		return 0;
	default:
		return access(f, offset_of(e), size_of(e), e->op == WRITE, (uint32)e->b);
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "isr", read_word(f, 0));
	part_x(to, "isr", read_word(f, 4));
	for (uint32 i = 0; i < STREAMS; i++) {
		const Stream *s = &f->s[i];
		Setting c = setting(f, s);
		const uint32 words[] = {s->cr, s->r, s->pa, s->ma[0], s->ma[1], s->fc};
		for (uint32 j = 0; j < 6U; j++) {
			part_x(to, "stream", words[j]);
		}
		part_x(to, "requested", s->req);
		if (!(s->cr & EN)) {
			continue;
		}
		part_x(to, "ndtr_start", s->n);
		part_x(to, "peripheral_width", c.p);
		part_x(to, "memory_width", c.m);
		part_x(to, "selection", c.channel);
		part_x(to, "directions", c.send ? ATHRILL_CHANNEL_ALLOW_TO_CHILD : ATHRILL_CHANNEL_ALLOW_TO_OWNER);
		part_x(to, "circular", c.circular);
		part_x(to, "memory_increment", c.memory_moves);
		if (c.p != c.m) {
			part_x(to, "packed_bytes", s->held);
			if (s->held != 0U) {
				uint32 value = 0;
				for (uint32 j = 0; j < s->held; j++) {
					value |= (uint32)s->q[j] << (8U * j);
				}
				part_x(to, "packed", value);
			}
		}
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
	(void)clock;
	PART_CHECK(!((part_value(saved, "isr[0]") | part_value(saved, "isr[1]")) & ~0x0e380e38ULL), "C01");
	PART_CHECK(!f->serving, "C02");
	for (uint32 i = 0, live = 0; i < STREAMS; i++) {
		char cr[24], r[24], n[24];
		snprintf(cr, sizeof(cr), "stream[%u]", (unsigned)(6U * i));
		snprintf(r, sizeof(r), "stream[%u]", (unsigned)(6U * i + 1U));
		snprintf(n, sizeof(n), "ndtr_start[%u]", (unsigned)live);
		PART_CHECK(part_value(saved, r) <= 0xffffU, "C03");
		if (part_value(saved, cr) & EN) {
			PART_CHECK(part_value(saved, n) != 0U && part_value(saved, r) <= part_value(saved, n), "C03");
			live++;
		}
		PART_CHECK(!f->moving[i] && !f->stopping[i], "C02");
	}
}

static uint64 at(uint32 number, uint32 word) { return AT_SIZE(0x10U + 0x18U * number + 4U * word, 4); }

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 streams[] = {0, 1, 1, 5}, counts[] = {0, 1, 2, 3, 4, 6, 8, 12}, flags[] = {1, 8, 0x10, 0x20, 0x38, 0x3d};
	static const uint32 memory[] = {1024, 2048, 3074, 4096, NOBODY}, sizes[] = {1, 2, 4}, thresholds[] = {0, 1, 4, 5, 6, 7, 0x87};
	static const uint32 widths[] = {0, 0, 0x2000, 0x4000, 0x800, 0x2800, 0x4800, 0x1000, 0x3000, 0x5000, 0x1800};
	static const uint32 extras[] = {0, 0, CIRC, CIRC, PINC, DBM, DBM | CT, PINCOS | PINC, 0x800000, 0x200000, PFCTRL};
	static const uint32 channels[] = {0, 0, 0, 1, 2, 8};
	const F *f = context;
	uint32 number = PART_PICK(random, streams), what = part_random(random, 100), port = part_random(random, PORTS);
	const Stream *s = &f->s[number];
	uint32 cr = PART_PICK(random, widths);
	cr |= PART_PICK(random, extras);
	cr |= PART_PICK(random, channels) << 25;
	cr |= part_random(random, 8) << 2;
	cr |= part_random(random, 4) ? MINC : 0U;
	cr |= part_random(random, 2) ? SEND : 0U;
	if (what < 45U) {
		uint32 channel = part_random(random, 8) ? s->cr >> 25 & 15U : PART_PICK(random, channels);
		return (PartEvent){ASK, LINE(port, number, channel), 1U + part_random(random, 3)};
	}
	if (what < 50U) {
		return (PartEvent){LOWER, LINE(0, number, s->cr >> 25 & 15U), 0};
	}
	if (what < 53U) {
		return (PartEvent){CHAIN, LINE(port, number, s->cr >> 25 & 15U), part_random(random, PORTS)};
	}
	if (what < 58U) {
		return (PartEvent){WRITE, AT_SIZE(number < 4U ? 8 : 12, 4), PART_PICK(random, flags) << (number % 4U * 6U)};
	}
	if (what < 60U) {
		uint32 offset = part_random(random, 0xd0);
		offset -= offset >= 0x10U && (offset - 0x10U) % 0x18U / 4U == NDTR ? 4U : 0U;	/* a long copy has too much to tell */
		uint32 size = PART_PICK(random, sizes);
		return (PartEvent){WRITE, AT_SIZE(offset, size), part_random(random, 13)};
	}
	if (what < 66U) {
		uint32 offset = part_random(random, 0xd8);
		return (PartEvent){READ, AT_SIZE(offset, PART_PICK(random, sizes)), 0};
	}
	if (what == 66U) {
		return (PartEvent){RESET, 0, 0};
	}
	if (s->cr & EN) {
		switch (part_random(random, 8)) {
		case 0: return (PartEvent){WRITE, at(number, CR), s->cr & ~(uint32)EN};
		case 1: return (PartEvent){WRITE, at(number, CR), cr | EN};
		case 2: return (PartEvent){WRITE, at(number, CR), s->cr ^ CIRC};
		case 3: return (PartEvent){WRITE, at(number, M0AR), 5000};
		case 4: return (PartEvent){WRITE, at(number, FCR), PART_PICK(random, thresholds)};
		default: return (PartEvent){ASK, LINE(port, number, s->cr >> 25 & 15U), 2};
		}
	}
	switch (part_random(random, 9)) {
	case 0: return (PartEvent){WRITE, at(number, PAR), PORT + PORT_SIZE * port};
	case 1: return (PartEvent){WRITE, at(number, PAR), part_random(random, 2) ? NOBODY : BASE + 0x10U + 0x18U * number};
	case 2: return (PartEvent){WRITE, at(number, M0AR), PART_PICK(random, memory)};
	case 3: return (PartEvent){WRITE, at(number, M1AR), PART_PICK(random, memory)};
	case 4: return (PartEvent){WRITE, at(number, FCR), PART_PICK(random, thresholds)};
	case 5: case 6: return (PartEvent){WRITE, at(number, NDTR), PART_PICK(random, counts)};
	default: return (PartEvent){WRITE, at(number, CR), cr | EN | (part_random(random, 12) ? 0U : COPY)};
	}
}

/* What is said for F01 to F42 in the document */
#define WS(offset, size, value, outputs) {0, {WRITE, AT_SIZE(offset, size), value}, 0, outputs}
#define RS(offset, size, result) {0, {READ, AT_SIZE(offset, size), 0}, result, ""}
#define W(s, word, value, outputs) WS(0x10 + 0x18 * (s) + 4 * (word), 4, value, outputs)
#define R(s, word, result) RS(0x10 + 0x18 * (s) + 4 * (word), 4, result)
#define STATUS(low, high) RS(0, 4, low), RS(4, 4, high)
#define CLEAR(low, outputs) WS(8, 4, low, outputs)
#define SET(s, par, m0, count, fcr) W(s, PAR, par, ""), W(s, M0AR, m0, ""), W(s, NDTR, count, ""), W(s, FCR, fcr, "")
#define ASK_FOR(port, s, c, left, outputs) {0, {ASK, LINE(port, s, c), left}, 0, outputs}
#define A(s, outputs) ASK_FOR(0, s, 0, 1, outputs)
#define DROP(s, c) {0, {LOWER, LINE(0, s, c), 0}, 0, ""}
#define THEN(port, s, after) {0, {CHAIN, LINE(port, s, 0), after}, 0, ""}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 0}, -1, ""}
#define BAD_CELLS(kind) {0, {BAD_LINE, kind, 0}, -1, ""}
#define DO_RESET(outputs) {0, {RESET, 0, 0}, 0, outputs}
enum { P2 = 0x800, P4 = 0x1000, M2 = 0x2000, M4 = 0x4000 };

static const PartStep f01[] = {
	STATUS(0, 0), R(0, CR, 0), R(7, FCR, 0x21), WS(0, 4, 0xff, ""), STATUS(0, 0), RS(8, 4, 0), RS(12, 4, 0), WS(0xd0, 4, 1, ""), RS(0xd0, 4, 0),
	BAD(READ, 0, 3), BAD(WRITE, -1, 1), BAD(READ, 0x400, 4), BAD(READ_NULL, 0, 4), BAD_CELLS(0), BAD_CELLS(1), BAD_CELLS(2), BAD_CELLS(3)
};
#define ALL_ONES W(0, PAR, UINT32_MAX, ""), W(0, M0AR, UINT32_MAX, ""), W(0, M1AR, UINT32_MAX, ""), W(0, NDTR, UINT32_MAX, ""), \
	W(0, CR, 0xfffffffe, ""), W(0, FCR, UINT32_MAX, ""), R(0, PAR, UINT32_MAX), R(0, M0AR, UINT32_MAX), R(0, M1AR, UINT32_MAX), \
	R(0, NDTR, 65535), R(0, FCR, 0xffffffe7)
static const PartStep f02[] = {ALL_ONES, R(0, CR, 0xfffffffe)};
static const PartStep f02_h7[] = {ALL_ONES, R(0, CR, 0xe1fffffe)};
#define FILL_IN(s) W(s, CR, 0x100 + 2 * (s), ""), W(s, NDTR, 10 + (s), ""), W(s, PAR, 20 + (s), ""), W(s, M0AR, 30 + (s), ""), \
	W(s, M1AR, 40 + (s), ""), W(s, FCR, (s) == 1 ? 2 : (s) & 3, "")
#define READ_IT(s) R(s, CR, 0x100 + 2 * (s)), R(s, NDTR, 10 + (s)), R(s, PAR, 20 + (s)), R(s, M0AR, 30 + (s)), R(s, M1AR, 40 + (s)), \
	R(s, FCR, 0x20 | ((s) == 1 ? 2 : (s) & 3))
static const PartStep f02_all[] = {
	FILL_IN(0), FILL_IN(1), FILL_IN(2), FILL_IN(3), FILL_IN(4), FILL_IN(5), FILL_IN(6), FILL_IN(7), READ_IT(0), READ_IT(1), READ_IT(2),
	READ_IT(3), READ_IT(4), READ_IT(5), READ_IT(6), READ_IT(7)
};
static const PartStep f03[] = {
	SET(0, 256, 1024, 4, 1), W(0, CR, EN | P2 | M4 | BURSTS | PINCOS, ""), R(0, CR, EN | P2 | M2), W(0, FCR, 0x87, ""), R(0, FCR, 0xa1),
	W(0, CR, 0x1fffffff, ""), R(0, CR, P2 | M2 | 0x1f), W(0, NDTR, 9, ""), R(0, NDTR, 4), W(0, PAR, 9, ""), R(0, PAR, 256), W(0, M1AR, 9, ""),
	R(0, M1AR, 0)
};
static const PartStep f04[] = {SET(0, 256, 1024, 0, 1), W(0, CR, EN, ""), R(0, CR, 0), A(0, ""), W(0, NDTR, 8, ""), R(0, NDTR, 8)};
static const PartStep f05[] = {
	ASK_FOR(0, 0, 1, 1, ""), DROP(0, 1), SET(0, 256, 1024, 4, 1), W(0, CR, EN | 1 << 25, ""), ASK_FOR(0, 0, 2, 1, ""), DROP(0, 2),
	ASK_FOR(0, 0, 1, 1, "r256 w1024 v1"), ASK_FOR(1, 1, 1, 1, ""), SET(1, 288, 2048, 1, 1), W(1, CR, EN | 1 << 25, "r288 w2048 v2")
};
static const PartStep f06[] = {
	SET(0, 256, 1024, 4, 1), W(0, CR, EN | P2 | M2 | PINC | MINC | HTIE | TCIE, ""), A(0, "r256 w1024 v513"), R(0, NDTR, 3),
	A(0, "r258 w1026 v1027 h0"), R(0, NDTR, 2), A(0, "r260 w1028 v1541"), A(0, "r262 w1030 v2055"), R(0, NDTR, 0),
	R(0, CR, P2 | M2 | PINC | MINC | HTIE | TCIE), STATUS(0x30, 0), A(0, "")
};
#define ONE(s, outputs) SET(s, 256, 1024, 1, 1), W(s, CR, EN | HTIE | TCIE, ""), A(s, outputs)
static const PartStep f07[] = {
	ONE(0, "r256 w1024 v1 h0"), ONE(1, "r256 w1024 v2 h1"), ONE(2, "r256 w1024 v3 h2"), ONE(3, "r256 w1024 v4 h3"), ONE(7, "r256 w1024 v5 h7"),
	STATUS(0x0c300c30, 0x0c000000), CLEAR(0x10, ""), STATUS(0x0c300c20, 0x0c000000), CLEAR(0x20, "l0"), WS(12, 4, 0xc00000, ""),
	STATUS(0x0c300c00, 0x0c000000), WS(12, 4, 0x0c000000, "l7"), STATUS(0x0c300c00, 0), SET(4, NOBODY, 1024, 1, 1), W(4, CR, EN, ""),
	A(4, "r57344"), W(4, CR, TEIE, "h4"), STATUS(0x0c300c00, 8), DO_RESET("l1 l2 l3 l4"), STATUS(0, 0)
};
static const PartStep f09[] = {
	SET(0, 256, 1024, 4, 1), W(0, CR, EN | SEND | MINC, "r1024"), A(0, "w256 v1 r1025"), A(0, "w256 v2 r1026"), A(0, "w256 v3 r1027"),
	A(0, "w256 v4"), R(0, CR, SEND | MINC)
};
static const PartStep f10[] = {
	SET(0, 256, 1024, 8, 5), W(0, CR, EN | M4 | MINC, ""), A(0, "r256"), A(0, "r256"), A(0, "r256"), A(0, "r256"), STATUS(0x10, 0),
	R(0, FCR, 0x0d), A(0, "r256"), A(0, "r256"), A(0, "r256"), A(0, "r256 w1024 v67305985 w1028 v134678021"), R(0, FCR, 0x25), STATUS(0x30, 0)
};
static const PartStep f11[] = {
	SET(0, 256, 1024, 20, 5), W(0, CR, EN | SEND | M4 | MINC, "r1024 r1028 r1032 r1036"), A(0, "w256 v1"), A(0, "w256 v2"), A(0, "w256 v3"),
	A(0, "w256 v4"), A(0, "w256 v5"), A(0, "w256 v6"), A(0, "w256 v7"), A(0, "w256 v8 r1040"), A(0, "w256 v9"), STATUS(0, 0), A(0, "w256 v10"),
	STATUS(0x10, 0), A(0, "w256 v11"), A(0, "w256 v12"), A(0, "w256 v13"), A(0, "w256 v14"), A(0, "w256 v15"), A(0, "w256 v16"),
	A(0, "w256 v17"), A(0, "w256 v18"), A(0, "w256 v19"), A(0, "w256 v20"), STATUS(0x30, 0)
};
static const PartStep f12[] = {
	SET(0, 256, 1024, 2, 7), W(0, CR, EN | P4 | MINC, ""), A(0, "r256"),
	A(0, "r256 w1024 v1 w1025 v2 w1026 v3 w1027 v4 w1028 v5 w1029 v6 w1030 v7 w1031 v8")
};
static const PartStep f13[] = {
	SET(0, 256, 1024, 2, 4), W(0, CR, EN | P2 | PINC | PINCOS, ""), A(0, "r256"), A(0, "r260 w1024 v1 w1024 v2 w1024 v3 w1024 v4")
};
static const PartStep f14[] = {
	SET(0, 256, 1024, 6, 7), W(0, CR, EN | SEND | P4 | M2 | MINC, "r1024 r1026 r1028 r1030 r1032 r1034 r1036 r1038"), R(0, FCR, 0x2f),
	A(0, "w256 v67305985 r1040 r1042"), R(0, FCR, 0x2f), A(0, "w256 v134678021 r1044 r1046"), R(0, FCR, 0x2f), A(0, "w256 v202050057"),
	R(0, FCR, 0x1f)
};
static const PartStep f15[] = {
	SET(0, 256, 1024, 2, 1), W(0, CR, EN | SEND | MINC | CIRC, "r1024"), A(0, "w256 v1 r1025"), STATUS(0x10, 0), A(0, "w256 v2 r1024"),
	R(0, NDTR, 2), STATUS(0x30, 0), CLEAR(0x30, ""), A(0, "w256 v1 r1025"), R(0, NDTR, 1), STATUS(0x10, 0)
};
static const PartStep f16[] = {
	SET(0, 256, 1024, 2, 1), W(0, M1AR, 2048, ""), W(0, CR, EN | SEND | MINC | DBM | CT, "r2048"), R(0, CR, EN | SEND | MINC | DBM | CT | CIRC),
	W(0, M0AR, 3072, ""), A(0, "w256 v1 r2049"), A(0, "w256 v2 r3072"), R(0, CR, EN | SEND | MINC | DBM | CIRC), W(0, M1AR, 4096, ""),
	A(0, "w256 v1 r3073"), A(0, "w256 v2 r4096"), R(0, CR, EN | SEND | MINC | DBM | CT | CIRC)
};
static const PartStep f17[] = {
	SET(0, 256, 1024, 4, 1), W(0, CR, EN | DBM | TEIE, ""), W(0, M0AR, 9, "h0"), R(0, M0AR, 1024), R(0, CR, DBM | CIRC | TEIE), STATUS(8, 0),
	SET(1, 256, 1024, 4, 1), W(1, CR, EN | DBM | CT | TEIE, ""), W(1, M0AR, 9, ""), W(1, M1AR, 9, "h1"), R(1, M0AR, 9), R(1, M1AR, 0)
};
static const PartStep f18[] = {
	SET(0, 256, 1024, 12, 7), W(0, CR, EN | M2 | MINC, ""), A(0, "r256"), A(0, "r256"), A(0, "r256"), A(0, "r256"), A(0, "r256"), A(0, "r256"),
	W(0, CR, 0, "w1024 v513 w1026 v1027 w1028 v1541"), R(0, NDTR, 6), STATUS(0x30, 0), R(0, CR, M2 | MINC)
};
static const PartStep f19[] = {
	SET(0, 256, 1024, 8, 5), W(0, CR, EN | M4 | MINC, ""), A(0, "r256"), A(0, "r256"), A(0, "r256"), W(0, CR, 0, "w1024 v197121"),
	R(0, NDTR, 5), STATUS(0x20, 0)
};
static const PartStep f20[] = {
	SET(0, 256, 1024, 6, 1), W(0, CR, EN | SEND | MINC, "r1024"), A(0, "w256 v1 r1025"), A(0, "w256 v2 r1026"), W(0, CR, SEND | MINC, ""),
	STATUS(0x20, 0), R(0, NDTR, 4), CLEAR(0x20, ""), W(0, CR, EN | SEND | MINC, "r1024"), R(0, NDTR, 6), A(0, "w256 v1 r1025"),
	A(0, "w256 v2 r1026"), W(0, CR, SEND | MINC, ""), CLEAR(0x20, ""), W(0, M0AR, 1026, ""), W(0, NDTR, 4, ""),
	W(0, CR, EN | SEND | MINC, "r1026"), R(0, NDTR, 4)
};
static const PartStep f21[] = {
	SET(0, 1024, 2048, 6, 1),
	W(0, CR, EN | COPY | P2 | M4 | PINC | MINC | PFCTRL,
		"r1024 r1026 r1028 r1030 w2048 v67305985 w2052 v134678021 r1032 r1034 w2056 v202050057"),
	R(0, CR, COPY | P2 | M4 | PINC | MINC), R(0, FCR, 0x25), R(0, NDTR, 0), STATUS(0x30, 0)
};
static const PartStep f22[] = {
	SET(0, 256, 1024, 4, 0x84), W(0, CR, EN | P4 | M4 | 0x800000, "h0"), R(0, CR, P4 | M4 | 0x800000), STATUS(1, 0), CLEAR(1, "l0")
};
static const PartStep f23[] = {
	SET(0, 256, NOBODY, 4, 1), W(0, CR, EN | SEND, "r57344"), R(0, NDTR, 4), SET(1, NOBODY, 1024, 4, 1), W(1, CR, EN | SEND | MINC, "r1024"),
	A(1, "w57344 v1"), R(1, NDTR, 4), SET(2, NOBODY, 1024, 4, 1), W(2, CR, EN, ""), A(2, "r57344"), R(2, NDTR, 4),
	SET(3, 256, NOBODY, 4, 1), W(3, CR, EN, ""), A(3, "r256 w57344 v1"), R(3, NDTR, 4), R(3, CR, 0), STATUS(0x02080208, 0)
};
static const PartStep f24[] = {
	SET(5, 256, 1024, 2, 1), W(5, CR, EN | SEND | MINC, "r1024"), SET(2, 288, 2048, 2, 1), W(2, CR, EN, ""), THEN(1, 2, 0),
	A(5, "w256 v1 r1025 r288 w2048 v1")
};
static const PartStep f25[] = {
	SET(0, 256, 1024, 2, 1), W(0, M1AR, 2048, ""), W(0, CR, EN | SEND | MINC | DBM, "r1024"), A(0, "w256 v1 r1025"), THEN(0, 0, 0),
	A(0, "w256 v2 r2048 w256 v1 r2049"), SET(1, 256, 1024, 2, 1), W(1, CR, EN | SEND | MINC, "r1024"), A(1, "w256 v1 r1025"), THEN(0, 1, 0),
	A(1, "w256 v2")
};
static const PartStep f26[] = {
	SET(0, 256, 1024, 4, 1), W(0, CR, EN | 8 << 25, ""), A(0, ""), DROP(0, 0), ASK_FOR(0, 0, 8, 1, "r256 w1024 v1")
};
static const PartStep f27[] = {SET(0, 256, 1024, 4, 1), W(0, CR, EN | 0x1e000000, ""), R(0, CR, EN), A(0, "r256 w1024 v1")};
static const PartStep f28[] = {
	SET(0, 256, 1024, 5, 1), W(0, CR, EN | HTIE | TCIE, ""), A(0, "r256 w1024 v1"), A(0, "r256 w1024 v2 h0"), A(0, "r256 w1024 v3"),
	A(0, "r256 w1024 v4"), STATUS(0x10, 0), A(0, "r256 w1024 v5"), STATUS(0x30, 0), A(0, ""), R(0, NDTR, 0)
};
static const PartStep f30[] = {
	SET(0, 256, 1024, 18, 7), W(0, CR, EN | SEND | M2 | MINC, "r1024 r1026 r1028 r1030 r1032 r1034 r1036 r1038"), A(0, "w256 v1"),
	R(0, FCR, 0x1f), A(0, "w256 v2 r1040"), R(0, FCR, 0x2f)
};
static const PartStep f31[] = {
	SET(0, QUIET, QUIET, 1, 1), W(0, CR, EN | CIRC, ""), {0, {ASK, LINE(0, 0, 0), 0}, 524288, ""}, R(0, NDTR, 1), DROP(0, 0),
	{0, {ASK, LINE(0, 0, 0), 0}, 524288, ""}
};
static const PartStep f32[] = {
	SET(0, 256, 1024, 2, 1), W(0, CR, EN | MINC | 1 << 25, ""), W(0, CR, EN | SEND | CIRC | P2 | M2 | 2 << 25, ""),
	R(0, CR, EN | MINC | 1 << 25), ASK_FOR(0, 0, 2, 1, ""), ASK_FOR(0, 0, 1, 1, "r256 w1024 v1"),
	W(0, CR, EN | SEND | CIRC | 1 << 25, ""), ASK_FOR(0, 0, 1, 1, "r256 w1025 v2"), R(0, CR, MINC | 1 << 25), R(0, NDTR, 0)
};
static const PartStep f33[] = {
	SET(0, 256, 1024, 2, 1), W(0, CR, EN | CIRC, ""), W(0, CR, EN, ""), A(0, "r256 w1024 v1"), A(0, "r256 w1024 v2"), R(0, CR, EN | CIRC),
	R(0, NDTR, 2)
};
static const PartStep f34[] = {
	SET(0, 256, UINT32_MAX, 3, 1), W(0, CR, EN | MINC, ""), A(0, "r256 w4294967295 v1"), A(0, "r256"), R(0, NDTR, 2), R(0, CR, EN | MINC),
	STATUS(0x10, 0), SET(1, 256, UINT32_MAX, 3, 1), W(1, CR, EN | MINC | SEND, "r4294967295"), A(1, "w256 v0"), R(1, NDTR, 2), A(1, ""),
	R(1, NDTR, 2)
};
static const PartStep f35[] = {
	SET(0, 256, 1024, 3, 4), W(0, CR, EN | M4 | MINC, ""), A(0, "r256"), A(0, "r256"), A(0, "r256 w1024 v197121"), R(0, CR, M4 | MINC)
};
static const PartStep f36[] = {
	W(0, PAR, 0x44332211, ""), WS(0x19, 1, 0x12, ""), R(0, PAR, 0x44331211), RS(0x19, 1, 0x443312), W(0, FCR, 0, ""), R(0, FCR, 0x20),
	W(0, FCR, 0x28, ""), R(0, FCR, 0x20)
};
static const PartStep f37[] = {
	SET(0, BASE + 0x10, 1025, 2, 1), W(0, CR, EN | SEND | P4 | M4 | MINC, "r1025"), A(0, "w24592 v84148994"),
	R(0, CR, SEND | P4 | M4 | MINC | 2), R(0, NDTR, 1), STATUS(0x30, 0)
};
static const PartStep f38[] = {
	A(0, ""), ASK_FOR(1, 0, 0, 1, ""), DROP(0, 0), SET(0, 256, 1024, 8, 1), W(0, CR, EN | MINC, ""),
	ASK_FOR(0, 0, 0, 3, "r256 w1024 v1 r256 w1025 v2 r256 w1026 v3")
};
static const PartStep f39[] = {
	SET(0, 256, 1024, 4, 4), W(0, CR, EN | 0x200000 | PINC | PINCOS, ""), R(0, CR, EN | 0x200000 | PINC), W(0, M1AR, 9, ""), R(0, M1AR, 0),
	W(0, CR, 0, ""), STATUS(0x20, 0)
};
static const PartStep f40[] = {
	SET(0, 256, 0xfffffffe, 2, 4), W(0, CR, EN | SEND | P4 | M2 | MINC, "r4294967294"), A(0, ""), R(0, NDTR, 2), SET(1, 256, 0xfffffffe, 6, 4),
	W(1, CR, EN | M2 | MINC, ""), A(1, "r256"), A(1, "r256"), A(1, "r256"), A(1, "r256 w4294967294 v513"), R(1, NDTR, 3)
};
static const PartStep f42[] = {
	SET(0, 256, 1024, 1, 1), W(0, CR, EN, ""), A(0, "r256 w1024 v1"), W(0, NDTR, 2, ""), W(0, CR, EN | TCIE, "h0"),
	SET(1, 256, 1024, 2, 1), W(1, CR, EN | P2 | P4, ""), R(1, CR, P2 | P4 | M2 | M4)
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", F7, f01), PART_SCRIPT("F02 F7", F7, f02), PART_SCRIPT("F02 H7", H7, f02_h7), PART_SCRIPT("F02 all", F7, f02_all), PART_SCRIPT("F03", F7, f03),
	PART_SCRIPT("F04", F7, f04), PART_SCRIPT("F05", F7, f05), PART_SCRIPT("F06", F7, f06), PART_SCRIPT("F07", F7, f07),
	PART_SCRIPT("F09", F7, f09), PART_SCRIPT("F10", F7, f10), PART_SCRIPT("F11", F7, f11), PART_SCRIPT("F12", F7, f12),
	PART_SCRIPT("F13", F7, f13), PART_SCRIPT("F14", F7, f14), PART_SCRIPT("F15", F7, f15), PART_SCRIPT("F16", F7, f16),
	PART_SCRIPT("F17", F7, f17), PART_SCRIPT("F18", F7, f18), PART_SCRIPT("F19", F7, f19), PART_SCRIPT("F20", F7, f20),
	PART_SCRIPT("F21", F7, f21), PART_SCRIPT("F22", F7, f22), PART_SCRIPT("F23", F7, f23), PART_SCRIPT("F24", F7, f24),
	PART_SCRIPT("F25", F7, f25), PART_SCRIPT("F26", F7, f26), PART_SCRIPT("F27", H7, f27), PART_SCRIPT("F28", F7, f28),
	PART_SCRIPT("F30", F7, f30), PART_SLOW_SCRIPT("F31", F7, f31), PART_SCRIPT("F32", F7, f32), PART_SCRIPT("F33", F7, f33),
	PART_SCRIPT("F34", F7, f34), PART_SCRIPT("F35", F7, f35), PART_SCRIPT("F36", F7, f36), PART_SCRIPT("F37", F7, f37),
	PART_SCRIPT("F38", F7, f38), PART_SCRIPT("F39", F7, f39), PART_SCRIPT("F40", F7, f40), PART_SCRIPT("F42", F7, f42)
};

/* Any stream for which it holds */
#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; for (uint32 i = 0; i < STREAMS; i++) { const Stream *s = &f->s[i]; \
	std_bool on = (s->cr & EN) != 0U; if (condition) { return TRUE; } } return FALSE; }
AT(s01, on && (s->f & HT) && s->r != 0U && s->r < s->n)
AT(s02, on && (s->begun & SEND) && s->r != 0U && s->r < s->n)
AT(s03, on && !(s->begun & SEND) && s->held == 3U)
AT(s04, on && (s->begun & SEND) && s->held != 0U)
AT(s05, on && (s->cr & CIRC) && (s->f & TC) && s->r != 0U)
AT(s06, on && (s->cr & DBM) && s->r != 0U)
AT(s07, !on && s->r != 0U && s->r < s->n)
AT(s08, !on && s->req != 0U)
AT(s09, (s->f & TE) != 0U)
AT(s10, on && ((s->cr ^ s->begun) & 0x1e000000U) && s->r != 0U)
AT(s11, on && s->r == 0U)
AT(s12, on && i == 5U && (f->s[0].cr & EN) && (f->s[1].cr & EN))
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}, {"S10", s10},
	{"S11", s11}, {"S12", s12}
};

static const PartKnown known[] = {
	{"N1", "#281"}, {"N2", "#281"}, {"N3", "#311"}, {"N4", "#311"}, {"N5", "#311"}, {"N6", "#311"}, {"N7", "#311"}, {"N8", "#281"},
	{"N9", "#281"}, {"N10", "#311"}, {"N11", "#311"}, {"N12", "#281"}, {"N13", "#311"}
};

static std_bool always(const void *context) { (void)context; return TRUE; }
static const PartBad bad[] = {
	{"C01", "isr[0]", 1, always}, {"C03", "stream[1]", 0x10000, always}
};

static const PartNeedless needless[] = {
	{"limit packed_bytes", "more than 3 are there only after an address past 32 bits (O08). The save is refused then, as the address is not saved"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1};
	static const char *const each[] = {"isr", "stream", NULL};
	const PartCheck check = {
		.name = "stm32-dma", .state = athrill_device_stm32_dma_model.state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world, .instance = instance,
		.model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0}, .waits = waits,
		.wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments,
		.moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless), .each = each
	};
	return part_check_main(&check, argc, argv);
}
