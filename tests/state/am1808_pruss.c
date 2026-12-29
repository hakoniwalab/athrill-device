/* docs/design/state/am1808-pruss.md
 * SPDX-License-Identifier: MIT
 */
#define _POSIX_C_SOURCE 200809L
#include "part_check.h"
#include "am1808_pruss.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef _WIN32
#include <io.h>
#define dup _dup
#define dup2 _dup2
#define close _close
#define fileno _fileno
#else
#include <unistd.h>
#endif

enum { TICK, READ, WRITE, READ_HALF, WRITE_HALF, READ_BYTE, WRITE_BYTE, BAD_SIZE, RESET, LINK, TIME,
	EDGE, SERIAL_READ, SERIAL_WRITE, SEND, COUNTERS, PC, CARRY, NEXT, LEFT, WAIT, POLL };
enum { N1 = 1, N2 = 2, N3 = 4, N4 = 8, N5 = 16 };
enum { BASE = 0x01c30000, SERIAL = 0x01d00000, I = 0x4000, U = 0x7000, D = 0x7400, P = 0x8000,
	U1 = 0x7800, D1 = 0x7c00, P1 = 0xc000 };
static const AthrillDeviceModelOps *const model = &athrill_device_am1808_pruss_model;

static unsigned size_of(unsigned op)
{
	return op == BAD_SIZE ? 3 : op == READ_BYTE || op == WRITE_BYTE ? 1 : op == READ_HALF || op == WRITE_HALF ? 2 : 4;
}

static std_bool reading(unsigned op)
{
	return op == READ || op == READ_BYTE || op == READ_HALF || op == BAD_SIZE || op == POLL;
}

static uint32 mask(unsigned bits) { return UINT32_MAX >> (32 - bits); }

static uint32 bytes(const uint8 *p, unsigned size)
{
	uint32 v = 0;
	for (unsigned i = 0; i < size; i++) {
		v |= (uint32)p[i] << (8 * i);
	}
	return v;
}

static void put_bytes(uint8 *p, unsigned size, uint32 v)
{
	for (unsigned i = 0; i < size; i++) {
		p[i] = (uint8)(v >> (8 * i));
	}
}

static void irq(unsigned line, std_bool high) { part_output('i', 2 * line + high); }
static void request(void) { part_output('q', 1); part_wake(); }
static void end(void) { part_output('e', 1); }

/* Keep the two diagnostics in order with the calls that surround them. */
static FILE *messages;
static int errors;
static long seen;

static void stopped(unsigned i, unsigned pc, uint32 word)
{
	part_output('s', (i << 16) | pc);
	part_output('u', word);
}

static void fault(unsigned i, uint32 address)
{
	part_output('f', ((uint64)i << 32) | address);
}

static void diagnostics(void)
{
	if (fflush(stderr) || fseek(messages, 0, SEEK_END)) {
		part_fail("cannot read stderr");
	}
	long last = ftell(messages);
	if (last == seen) {
		return;
	}
	if (last < seen || fseek(messages, seen, SEEK_SET)) {
		part_fail("cannot seek in stderr");
	}
	char line[128], expected[128];
	unsigned i, pc, word;
	while (seen < last) {
		if (!fgets(line, sizeof(line), messages)) {
			part_fail("cannot read a message");
		}
		if (sscanf(line, "PRU%u stopped at PC 0x%x, undefined code 0x%x", &i, &pc, &word) == 3) {
			snprintf(expected, sizeof(expected), "PRU%u stopped at PC 0x%04x, undefined code 0x%08x\n", i, pc, word);
			stopped(i, pc, word);
		} else if (sscanf(line, "PRU%u bus error at 0x%x", &i, &word) == 2) {
			snprintf(expected, sizeof(expected), "PRU%u bus error at 0x%08x\n", i, word);
			fault(i, word);
		} else {
			part_fail("unexpected stderr: %s", line);
		}
		if (strcmp(line, expected)) {
			part_fail("wrong message: %s", line);
		}
		seen += (long)strlen(line);
	}
	if (fseek(messages, 0, SEEK_END)) {
		part_fail("cannot append to stderr");
	}
}

/* The serial port has a data word, a delay and a word that starts a read.
 * A deadline sets the level. A write to the delay or a read of the last
 * word can bring it forward. */
typedef struct {
	uint64 deadline, now;
	uint32 reg[3];
	std_bool high, level;
} Port;

struct Mcasp {
	Pruss *pruss;
	Port port;
};

void mcasp_link(Mcasp *m, Pruss *pruss) { part_touch(); m->pruss = pruss; }
uint64 mcasp_deadline(const Mcasp *m) { part_touch(); return m->port.deadline; }

static std_bool edge(Port *p, uint64 t)
{
	p->now = t;
	p->deadline = PART_NO_CLOCK;
	if (p->high == p->level) {
		return FALSE;
	}
	p->high = p->level;
	return TRUE;
}

void mcasp_advance(Mcasp *m, uint64 now)
{
	part_touch();
	if (m->port.deadline <= now && edge(&m->port, m->port.deadline)) {
		pruss_mcasp_irq(m->pruss, m->port.high);
	}
	m->port.now = now;
}

static void sooner(Port *p, unsigned delay)
{
	uint64 at = p->now + delay;
	if (at < p->deadline) {
		p->deadline = at;
		p->level = !p->high;
	}
}

static uint32 serial_word(Port *p, unsigned offset, unsigned size, std_bool load, uint32 v)
{
	unsigned j = offset / 4, shift = 8 * (offset % 4);
	uint32 bits = mask(8 * size);
	if (j >= PART_COUNT(p->reg)) {
		return 0;
	}
	if (load) {
		if (j == 2) {
			sooner(p, 2);
		}
		return (p->reg[j] >> shift) & bits;
	}
	p->reg[j] = (p->reg[j] & ~(bits << shift)) | ((v & bits) << shift);
	if (j == 1) {
		sooner(p, 1 + (p->reg[j] & 255));
	}
	return 0;
}

std_bool mcasp_transfer(Mcasp *m, uint32 address, uint8 *data, unsigned size, std_bool load)
{
	part_touch();
	if (address - SERIAL >= 0x3000) {
		return FALSE;
	}
	diagnostics();
	end();
	Port *p = &m->port;
	p->now = pruss_time(m->pruss);
	uint64 old = p->deadline;
	uint32 v = serial_word(p, address - SERIAL, size, load, load ? 0 : bytes(data, size));
	if (load) {
		put_bytes(data, size, v);
	}
	if (p->deadline < old) {
		pruss_reschedule(m->pruss);
	}
	return TRUE;
}

static uint64 serial_event(Port *p, const PartEvent *e)
{
	if (e->op == SEND) {
		p->reg[0] = (uint8)e->a;
		sooner(p, 1);
		return 0;
	}
	return serial_word(p, (unsigned)e->a, 4, e->op == SERIAL_READ, (uint32)e->b);
}

/* The first three bytes of F19 are 11, 33, 22. */
static uint32 answer(uint32 address, unsigned size)
{
	uint32 v = 0;
	for (unsigned i = 0; i < size; i++) {
		uint32 a = address + i;
		v |= ((0x11 * (a ^ ((a & 2) >> 1)) + (a >> 8)) & 255) << (8 * i);
	}
	return v;
}

static std_bool fails(uint32 address, std_bool load)
{
	return (address >= (load ? 0x10004U : 0x10001U) && address < 0x10008U) || (address >> 24) == 0xde;
}

static void bus(uint64 t, uint32 address, unsigned size, std_bool load, uint32 v)
{
	part_output('t', t);
	part_output(load ? 'r' : 'w', (uint64)address * 8 + size);
	if (!load) {
		part_output('v', v);
	}
}

/* The model and what is around it */
typedef struct {
	Pruss *pruss;
	Mcasp serial;
	AthrillDeviceNode node;
	uint64 clock;
} World;

static World *world_of(void *context)
{
	part_touch();
	return context;
}

static uint64 now(void *context) { return world_of(context)->clock; }

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)world_of(context);
	if (index) {
		return -1;
	}
	*address = BASE;
	*size = 0x10000;
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)world_of(context);
	(void)name;
	if (index >= 8) {
		return -1;
	}
	line->value = index;
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)world_of(context);
	diagnostics();
	irq(line.value, high);
	return 0;
}

static void request_tick(void *context) { (void)world_of(context); diagnostics(); request(); }
static void end_batch(void *context) { (void)world_of(context); diagnostics(); end(); }

static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	World *w = world_of(context);
	diagnostics();
	bus(pruss_time(w->pruss), (uint32)address, size, TRUE, 0);
	uint64 v;
	if (address - BASE < 0x10000) {
		if (model->mmio->read(w->pruss, address, size, &v)) {
			return -1;
		}
	} else if (fails((uint32)address, TRUE)) {
		return -1;
	} else {
		v = answer((uint32)address, size);
	}
	put_bytes(data, size, (uint32)v);
	return 0;
}

static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	World *w = world_of(context);
	diagnostics();
	uint32 v = bytes(data, size);
	bus(pruss_time(w->pruss), (uint32)address, size, FALSE, v);
	if (address - BASE < 0x10000) {
		return model->mmio->write(w->pruss, address, size, v);
	}
	return fails((uint32)address, FALSE) ? -1 : 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = now, .irq_set = irq_set, .memory_read = memory_read, .memory_write = memory_write, .end_batch = end_batch
	};
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_reg = get_reg };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .request_tick = request_tick
	};
	(void)restoring;
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	w->node = (AthrillDeviceNode){ .path = "/pruss", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	void *instance;
	if (model->create(&create, &instance) || model->connect(instance, &connect) || model->reset(instance)) {
		part_fail("the model does not start");
	}
	w->pruss = instance;
	w->serial.port.deadline = PART_NO_CLOCK;
	if (config && am1808_link_serial(w->pruss, &w->serial)) {
		part_fail("the serial port does not link");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->pruss);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->pruss; }

static void carry(void *from, void *to)
{
	World *a = from, *b = to;
	b->clock = a->clock;
	b->serial.port = a->serial.port;
	if (a->serial.pruss && !b->serial.pruss) {
		am1808_link_serial(b->pruss, &b->serial);
	}
}

static uint64 call(World *w, const PartEvent *e)
{
	Pruss *p = w->pruss;
	Port *port = &w->serial.port;
	if (e->op >= PC) {
		pruss_sync(p, w->clock);
	}
	switch (e->op) {
	case TICK: {
		AthrillDeviceTickResult result = {0};
		model->tick(p, w->clock, &result);
		PART_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE, "T02");
		return result.next_event_interval;
	}
	case RESET: return (uint64)(int64_t)model->reset(p);
	case LINK: return (uint64)(int64_t)am1808_link_serial(p, &w->serial);
	case TIME: return pruss_time(p);
	case EDGE:
		port->deadline = w->clock + e->a;
		port->level = e->b != 0;
		return 0;
	case SERIAL_READ: case SERIAL_WRITE: case SEND: {
		pruss_sync(p, w->clock);
		port->now = pruss_time(p);
		uint64 old = port->deadline, v = serial_event(port, e);
		if (port->deadline < old) {
			pruss_reschedule(p);
			if (e->op == SEND) {
				end();
			}
		}
		return v;
	}
	/* F13 sets the counters by hand. The other observations are of X. */
	case COUNTERS: p->cores[0].cycles = (uint32)e->a; p->cores[0].stalls = (uint32)e->b; return 0;
	case PC: return p->cores[e->a].pc;
	case CARRY: return p->cores[e->a].carry;
	case NEXT: return p->cores[e->a].next;
	case LEFT: return p->cores[e->a].pending_stalls;
	case WAIT: return p->cores[e->a].waiting;
	}
	uint64 value = 0;
	unsigned size = size_of(e->op);
	if (reading(e->op)) {
		return model->mmio->read(p, BASE + e->a, size, &value) ? (uint64)-1 : value;
	}
	return (uint64)(int64_t)model->mmio->write(p, BASE + e->a, size, e->b);
}

static uint64 apply(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	w->clock = clock;
	if (dup2(fileno(messages), fileno(stderr)) < 0) {
		part_fail("cannot capture stderr");
	}
	uint64 result = call(w, e);
	fflush(stderr);
	if (dup2(errors, fileno(stderr)) < 0) {
		part_fail("cannot restore stderr");
	}
	diagnostics();
	return result;
}

/* F, line by line */

#define LINES(X) X(Z01) X(Z02) X(Z03) X(T01) X(T02) X(T03) X(T04) X(T05) X(T06) X(T07) X(T08) X(L01) X(L02) X(C01) \
	X(C02) X(C03) X(K01) X(K02) X(K03) X(K04) X(M01) X(M02) X(M03) X(M04) X(M05) X(M06) X(M07) X(M08) \
	X(R01) X(R02) X(R03) X(R04) X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07) X(V08) X(D01) X(D02) \
	X(D03) X(D04) X(D05) X(D06) X(D07) X(D08) X(G01) X(G02) X(G03) X(A01) X(A02) X(A03) X(A04) X(A05) \
	X(A06) X(A07) X(A08) X(A09) X(J01) X(J02) X(J03) X(J04) X(J05) X(J06) X(S01) X(S02) X(S03) X(S04) \
	X(S05) X(S06) X(B01) X(B02) X(B03) X(B04) X(B05) X(B06) X(B07) X(B08) X(B09) X(E01) X(E02) X(I01) \
	X(I02) X(I03) X(I04) X(I05) X(H01) X(H02) X(H03) X(H04) X(H05) X(H06) X(W01) X(W02) X(W03) X(W04) \
	X(W05) X(W06) X(W07) X(W08) X(W09) X(N01)
PART_LINES(LINES);

typedef struct {
	uint32 r[32], page[32], wake, cycles, stalls, wait_mask;
	uint16 pc, lag, entry;
	std_bool carry, step, count, sleep, en, by_status, wait;
	uint64 next;
	unsigned left;
} Core;

typedef struct {
	uint8 data[2][512];
	uint32 code[2][1024];
	Core core[2];
	uint64 raw, on, pol, kind, service, now, tick_at;
	uint8 ch[64], host[12];
	uint32 level[11], allow, out;
	unsigned mode;
	std_bool global, high, fault;
	/* P and the world */
	Port serial;
	std_bool linked, syncing, initial;
	unsigned known, config, sequence;
} F;

static const uint32 constants[32] = {
	0x4000, 0x01c20000, 0x01c22000, 0, 0x2000, 0x01c40000, 0x01c41000, 0x01c42000,
	0x01d02000, 0x01d06000, 0x01d0a000, 0x01d0c000, 0x01d0d000, 0x01e00000, 0x01e25000, 0x01e10000,
	0x01e12000, 0x01e28000, 0x01f00000, 0x01f02000, 0x01f04000, 0x01f06000, 0x01f07000, 0x01f08000,
	0, 0x01d00000, 0x01d04000, 0x01d08000, 0x11000000, 0x40000000, 0x80000000, 0xc0000000
};

static uint32 constant(const Core *c, unsigned j) { return constants[j] | (c->page[j] << 8); }
static std_bool auto_mode(const F *f) { return f->mode == 1 || f->mode == 2; }
static unsigned slot(const F *f, unsigned h) { return f->mode == 2 ? 10 : h; }
static uint64 bit(unsigned e) { return UINT64_C(1) << e; }
static std_bool valid(const F *f, unsigned e) { return f->ch[e] < 10 && f->host[f->ch[e]] < 10; }
static std_bool run(const F *f, const Core *c) { return c->en || (c->left && !(f->known & N1)); }

static uint32 ctl(const Core *c)
{
	return (uint32)c->entry << 16 | c->step << 8 | c->count << 3 | c->sleep << 2 | c->en << 1 | 1;
}

static uint64 first(const F *f)
{
	uint64 t = f->serial.deadline;
	for (unsigned i = 0; i < 2; i++) {
		const Core *c = &f->core[i];
		if (c->en && !c->sleep && !c->wait && c->next < t) {
			t = c->next;
		}
	}
	return t;
}

static uint64 due(const void *context)
{
	const F *f = context;
	return f->tick_at > f->now ? f->tick_at : PART_NO_CLOCK;
}

static void reset_core(Core *c)
{
	L(Z03);
	uint32 input = c->r[31];
	*c = (Core){0};
	c->r[31] = input;
}

static void reset(F *f)
{
	L(Z01);
	*f = (F){ .pol = UINT64_MAX, .known = f->known, .linked = f->linked, .serial = f->serial,
		.config = f->config, .sequence = f->sequence };
	L(Z02);
	f->level[10] = 10;
	for (unsigned h = 0; h < 10; h++) {
		f->level[h] = f->known & N3 ? 10 : 0;
		if (h >= 2) {
			irq(h - 2, FALSE);
		}
	}
	for (unsigned i = 0; i < 2; i++) {
		reset_core(&f->core[i]);
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->linked = config != 0;
	f->config = config;
	f->serial.deadline = PART_NO_CLOCK;
	reset(f);
	f->initial = TRUE;
}

static void resume(F *f, Core *c)
{
	L(V04);
	c->sleep = c->wait = FALSE;
	if (!c->left || (f->known & N1)) {
		c->next = f->now + 2;
	}
}

static void wake(F *f, Core *c)
{
	if (c->sleep && c->by_status && (c->wake & c->r[31])) {
		L(I05);
		resume(f, c);
	}
}

static uint32 best(const F *f, unsigned wanted)
{
	uint32 result = 0x80000000;
	unsigned least = 10;
	for (unsigned e = 0; e < 64; e++) {
		if (!(f->raw & f->on & bit(e)) || !valid(f, e)) {
			continue;
		}
		unsigned ch = f->ch[e], h = f->host[ch];
		if ((wanted == 10 || h == wanted) && ch < least &&
				(!auto_mode(f) || ch < (f->level[slot(f, h)] & 511))) {
			result = e;
			least = ch;
		}
	}
	return result;
}

static void nest(F *f)
{
	if (!auto_mode(f)) {
		return;
	}
	L(N01);
	for (unsigned h = 0; h <= 10; h++) {
		if (!(f->level[h] >> 31)) {
			f->level[h] = 10;
		}
	}
	for (unsigned e = 0; e < 64; e++) {
		if ((f->service & bit(e)) && valid(f, e)) {
			unsigned ch = f->ch[e], s = slot(f, f->host[ch]);
			if (!(f->level[s] >> 31) && ch < f->level[s]) {
				f->level[s] = ch;
			}
		}
	}
}

static void route(F *f)
{
	L(I01);
	if (f->high && (f->pol & bit(31)) && !(f->kind & bit(31))) {
		f->raw |= bit(31);
	}
	unsigned out = 0;
	if (f->global) {
		for (unsigned h = 0; h < 10; h++) {
			if ((f->allow & (1U << h)) && best(f, h) < 64) {
				out |= 1U << h;
			}
		}
	}
	unsigned changed = f->out ^ out;
	f->out = out;
	if (changed & 3) {
		L(I02);
		for (unsigned i = 0; i < 2; i++) {
			f->core[i].r[31] = (uint32)out << 30;
		}
		for (unsigned i = 0; i < 2; i++) {
			Core *c = &f->core[i];
			if (c->wait && (c->wait_mask & ((uint32)changed << 30))) {
				L(I04);
				c->wait = FALSE;
			}
			wake(f, c);
		}
	}
	for (unsigned h = 2; h < 10; h++) {
		if (changed & (1U << h)) {
			L(I03);
			irq(h - 2, (out >> h) & 1);
		}
	}
}

static void pulse(F *f, unsigned e)
{
	L(E01);
	f->raw |= bit(e);
	route(f);
}

static uint32 H(F *f, unsigned r)
{
	unsigned shift = (r & 4) * 8;
	switch (r) {
	case 0: L(H01); return 1;
	case 4: L(H01); return f->mode << 2;
	case 0x10: L(H01); return f->global;
	case 0x1500: L(H01); return f->allow;
	case 0x1c: L(H02); return f->level[10] & 511;
	case 0x80: L(H03); return best(f, 10);
	case 0x200: case 0x204: L(H05); return (uint32)(f->raw >> shift);
	case 0x280: case 0x284: L(H05); return (uint32)((f->raw & f->on) >> shift);
	case 0x300: case 0x304: case 0x380: case 0x384: L(H05); return (uint32)(f->on >> shift);
	case 0xd00: case 0xd04: L(H05); return (uint32)(f->pol >> shift);
	case 0xd80: case 0xd84: L(H05); return (uint32)(f->kind >> shift);
	}
	if (r >= 0x1100 && r < 0x1128) {
		L(H02);
		return f->level[(r - 0x1100) / 4] & 511;
	}
	if (r >= 0x900 && r < 0x928) {
		L(H03);
		uint32 e = best(f, (r - 0x900) / 4);
		if (auto_mode(f) && e < 64) {
			L(H04);
			f->service |= bit(e);
			nest(f);
			route(f);
		}
		return e;
	}
	L(H06);
	if (r >= 0x400 && r < 0x440) {
		return bytes(f->ch + (r - 0x400), 4);
	}
	if (r >= 0x800 && r < 0x80c) {
		return bytes(f->host + (r - 0x800), 4);
	}
	return 0;
}

static void W(F *f, unsigned r, uint32 v, uint32 lanes)
{
	unsigned e = v & 1023, shift = (r & 4) * 8;
	uint64 one = e < 64 ? bit(e) : 0;
	L(W08);
	uint64 bits = (uint64)(v & lanes) << shift, written = (uint64)lanes << shift;
	switch (r) {
	case 4:
		L(W01);
		if (f->mode != (v >> 2 & 3)) {
			f->service = 0;
		}
		f->mode = v >> 2 & 3;
		nest(f);
		break;
	case 0x10: L(W02); f->global = v & 1; break;
	case 0x1500: L(W02); f->allow = v & 1023; break;
	case 0x1c: L(W03); f->level[10] = v & 0x800001ff; nest(f); break;
	case 0x20: L(W04); f->raw |= one; break;
	case 0x24: L(W04); f->raw &= ~one; break;
	case 0x28: L(W04); f->on |= one; break;
	case 0x2c: L(W04); f->on &= ~one; break;
	case 0x34: L(W04); f->allow |= one & 1023; break;
	case 0x38: L(W04); f->allow &= ~one; break;
	case 0x200: case 0x204: L(W05); f->raw |= bits; break;
	case 0x280: case 0x284: L(W05); f->raw &= ~bits; break;
	case 0x300: case 0x304: L(W05); f->on |= bits; break;
	case 0x380: case 0x384: L(W05); f->on &= ~bits; break;
	case 0xd00: case 0xd04: L(W06); f->pol = (f->pol & ~written) | bits; break;
	case 0xd80: case 0xd84: L(W06); f->kind = (f->kind & ~written) | bits; break;
	default:
		if (r >= 0x400 && r < 0x440) {
			L(W07);
			put_bytes(f->ch + (r - 0x400), 4, v);
		} else if (r >= 0x800 && r < 0x80c) {
			L(W07);
			put_bytes(f->host + (r - 0x800), 4, v);
		} else if (r >= 0x1100 && r < 0x1128) {
			L(W03);
			f->level[(r - 0x1100) / 4] = v & 0x800001ff;
			nest(f);
		}
	}
	L(W09);
	if (f->service & ~f->raw) {
		f->service &= f->raw;
		nest(f);
	}
	route(f);
}

static unsigned width(unsigned field)
{
	L(D01);
	return field < 0x80 ? 8 : field < 0xe0 ? 16 : 32;
}

static unsigned shift_of(unsigned field)
{
	L(D01);
	return field < 0x80 ? (field >> 5) * 8 : field < 0xe0 ? (field >> 5 & 3) * 8 : 0;
}

static uint32 get(const Core *c, unsigned field)
{
	L(D02);
	return (c->r[field & 31] >> shift_of(field)) & mask(width(field));
}

static void put(F *f, Core *c, unsigned field, uint32 z)
{
	L(G01);
	unsigned shift = shift_of(field), j = field & 31;
	uint32 m = mask(width(field)) << shift, u = (z << shift) & m;
	if (j < 31) {
		L(G02);
		c->r[j] = (c->r[j] & ~m) | u;
	} else {
		L(G03);
		if (u & 32) {
			pulse(f, 32 + (u & 31));
		}
	}
}

static uint32 R(F *f, Core *c, unsigned r)
{
	switch (r) {
	case 0: L(R01); return ctl(c) | run(f, c) << 15;
	case 4: L(R02); return c->lag;
	case 8: L(R02); return c->wake;
	case 12: L(R02); return c->cycles;
	case 16: L(R02); return c->stalls;
	case 0x20: L(R03); return c->page[25] << 16 | c->page[24];
	case 0x28: L(R03); return c->page[29] << 16 | c->page[28];
	case 0x2c: L(R03); return c->page[31] << 16 | c->page[30];
	}
	if (r >= 0x400 && r < 0x500 && !run(f, c)) {
		L(R04);
		return r < 0x480 ? c->r[(r - 0x400) / 4] : constant(c, (r - 0x480) / 4);
	}
	return 0;
}

static void V(F *f, Core *c, unsigned r, uint32 v)
{
	switch (r) {
	case 0: {
		std_bool start = !c->en || c->sleep;
		if (!(v & 1)) {
			L(V01);
			reset_core(c);
			c->pc = c->lag = (uint16)(v >> 16);
			start = TRUE;
		}
		L(V02);
		c->entry = (uint16)(v >> 16);
		c->step = v >> 8 & 1;
		c->count = v >> 3 & 1;
		c->sleep = v >> 2 & 1;
		c->en = v >> 1 & 1;
		if (!c->en || (c->sleep && !(f->known & N5))) {
			c->wait = FALSE;
		}
		if (c->en && !c->sleep && start) {
			L(V03);
			resume(f, c);
		}
		break;
	}
	case 8: L(V05); c->wake = v; wake(f, c); break;
	case 12: L(V06); c->cycles = c->stalls = 0; break;
	case 0x20: case 0x28: case 0x2c: {
		L(V07);
		unsigned j = 24 + (r - 0x20) / 2, bits = r == 0x20 ? 4 : 16;
		c->page[j] = v & mask(bits);
		c->page[j + 1] = (v >> 16) & mask(bits);
		break;
	}
	default:
		if (r >= 0x400 && r < 0x480 && !run(f, c)) {
			L(V08);
			put(f, c, 0xe0 | (r - 0x400) / 4, v);
		}
	}
}

static uint32 word(F *f, unsigned r, std_bool load, uint32 v, uint32 lanes)
{
	if ((r & 0x1fff) < 512 && r < I) {
		L(M05);
		uint8 *p = &f->data[r >> 13][r & 0x1fff];
		if (load) {
			return bytes(p, 4);
		}
		put_bytes(p, 4, v);
	} else if (r >= I && r < P) {
		L(M06);
		if (r < U) {
			if (load) {
				return H(f, r - I);
			}
			W(f, r - I, v, lanes);
		} else {
			Core *c = &f->core[(r - U) / 0x800];
			if (load) {
				return R(f, c, r & 0x7ff);
			}
			V(f, c, r & 0x7ff, v);
		}
	} else if (r >= P && (r & 0x3fff) < 4096 && !run(f, &f->core[(r - P) / 0x4000])) {
		L(M07);
		uint32 *p = &f->code[(r - P) / 0x4000][(r & 4095) / 4];
		if (load) {
			return *p;
		}
		*p = v;
	} else {
		L(M08);
	}
	return 0;
}

static uint32 word_access(F *f, unsigned r, unsigned size, std_bool load, uint32 v, std_bool local)
{
	unsigned shift = (r & 3) * 8;
	uint32 bits = mask(size * 8), lanes = bits << shift;
	r &= ~3U;
	if (load) {
		L(M03);
		return (word(f, r, TRUE, 0, 0) >> shift) & bits;
	}
	if (local || size < 4) {
		L(M04);
		v = (word(f, r, TRUE, 0, 0) & ~lanes) | ((v << shift) & lanes);
	}
	return word(f, r, FALSE, v, lanes);
}

static void reschedule(F *f)
{
	f->tick_at = f->now;
	request();
}

static void sync_to(F *f, uint64 T);

static uint64 mmio(F *f, uint64 address, unsigned size, std_bool load, uint32 v, uint64 T)
{
	if (address >= 0x10000 || size == 3 || (address & 3) + size > 4) {
		L(M01);
		return (uint64)-1;
	}
	L(M02);
	sync_to(f, T);
	uint32 result = word_access(f, (unsigned)address, size, load, v, FALSE);
	if (!load && !f->syncing && address >= I && address < P) {
		L(T03);
		reschedule(f);
		end();
	}
	return result;
}

/* Decode a word at the fetch. */
typedef struct {
	unsigned format, sub, d, a, b, cond, len;
	int delta;
	std_bool lit, load;
} Instruction;

static std_bool decode(uint32 v, Instruction *op)
{
	L(D02);
	op->d = v & 255;
	op->a = v >> 8 & 255;
	op->b = v >> 16 & 255;
	L(D03);
	op->lit = v >> 24 & 1;
	op->format = v >> 29;
	op->sub = v >> 25 & 15;
	switch (op->format) {
	case 0: L(D04); return TRUE;
	case 1:
		L(D05);
		if (op->sub == 15 || (op->sub <= 5 && (op->sub != 4 || (op->a == op->d && op->d >= 0xe0)))) {
			return TRUE;
		}
		break;
	case 2: case 3: case 6:
		L(D06);
		op->cond = v >> 27 & 7;
		op->delta = (int)((v >> 25 & 3) * 256 + op->d);
		if (op->delta >= 512) {
			op->delta -= 1024;
		}
		return TRUE;
	case 4: case 7:
		L(D07);
		op->load = v >> 28 & 1;
		op->len = (v >> 25 & 7) * 16 + (v >> 13 & 7) * 2 + (v >> 7 & 1);
		if ((op->d & 31) != 31) {
			return TRUE;
		}
		break;
	}
	L(D08);
	return FALSE;
}

static uint32 operand(const Core *c, const Instruction *op)
{
	L(D03);
	return op->lit ? op->b : get(c, op->b);
}

static void arithmetic(F *f, Core *c, const Instruction *op)
{
	L(D03);
	uint32 x = get(c, op->a), y = op->sub == NOT ? 0 : operand(c, op);
	unsigned k = y & 31;
	uint32 z = 0;
	switch (op->sub) {
	case ADD: case ADC: case SUB: case SUC: case RSB: case RSC: {
		unsigned t = (op->sub & 1) && c->carry;
		if (op->sub <= ADC) {
			L(A02);
			uint64 sum = (uint64)x + y + t;
			c->carry = sum > mask(width(op->d));
			z = (uint32)sum;
		} else {
			L(A03);
			if (op->sub >= RSB) {
				uint32 swap = x;
				x = y;
				y = swap;
			}
			c->carry = x < (uint64)y + t;
			z = x - y - t;
		}
		L(A04);
		break;
	}
	case AND: L(A05); z = x & y; break;
	case OR: L(A05); z = x | y; break;
	case XOR: L(A05); z = x ^ y; break;
	case NOT: L(A05); z = ~x; break;
	case LSL: L(A06); z = x << k; break;
	case LSR: L(A06); z = x >> k; break;
	case MIN: L(A07); z = x < y ? x : y; break;
	case MAX: L(A07); z = x > y ? x : y; break;
	case CLR: L(A08); z = x & ~(1U << k); break;
	case SET: L(A08); z = x | (1U << k); break;
	}
	put(f, c, op->d, z);
}

static void branch(Core *c, const Instruction *op)
{
	L(D03);
	uint32 x = get(c, op->a), y = operand(c, op);
	unsigned k = y & 31;
	L(J01);
	unsigned test = op->format == 6 ? ((x >> k & 1) ? 2 : 1) : y > x ? 4 : y == x ? 2 : 1;
	if (op->cond & test) {
		L(J02);
		c->pc = (uint16)(c->lag + op->delta);
		if (op->format == 6 && !op->delta && (op->a & 31) == 31 && (op->lit || (op->b & 31) != 31)
				&& k < width(op->a)) {
			L(J03);
			c->wait = TRUE;
			c->wait_mask = 1U << (shift_of(op->a) + k);
		}
	}
}

static uint8 byte(const Core *c, unsigned p)
{
	return (uint8)(c->r[p / 4] >> (8 * (p & 3)));
}

static unsigned scan(F *f, Core *c, const Instruction *op)
{
	L(S01);
	uint32 x = get(c, op->a), y = operand(c, op);
	unsigned start = x & 255, fc = x >> 8 & 255, fw = x >> 16 & 255, fs = x >> 24;
	unsigned tested = 0, result = 255;
	L(S02);
	if ((fw == 1 || fw == 2 || fw == 4) && fs >= 1 && fs <= 4) {
		for (unsigned j = 0; j < fc; j++) {
			L(S03);
			unsigned p = start + j * fs;
			if (p + fw > 128) {
				break;
			}
			tested++;
			L(S04);
			uint32 value = 0;
			for (unsigned k = 0; k < fw; k++) {
				value |= (uint32)byte(c, p + k) << (8 * k);
			}
			if (value == (y & mask(8 * fw))) {
				L(S05);
				result = p | (fc - j) << 8;
				break;
			}
		}
	}
	L(S06);
	put(f, c, op->d, (x & 0xffff0000) | result);
	return 2 + (fw == fs ? (tested * fw + 3) / 4 : tested);
}

static uint32 transfer(F *f, unsigned i, uint32 a, unsigned size, std_bool load, uint32 v)
{
	if (a < 0x10000) {
		L(B06);
		if (a >= P) {
			return 0;
		}
		return word_access(f, a < I ? a ^ (i << 13) : a, size, load, v, TRUE);
	}
	L(B07);
	if (f->linked && a - SERIAL < 0x3000) {
		end();
		f->serial.now = f->now;
		return serial_word(&f->serial, a - SERIAL, size, load, v);
	}
	L(B08);
	bus(f->now, a, size, load, v);
	if (a - BASE < 0x10000) {
		return (uint32)mmio(f, a - BASE, size, load, v, f->now);
	}
	if (fails(a, load)) {
		if (!f->fault) {
			fault(i, a);
			f->fault = TRUE;
		}
		return 0;
	}
	return load ? answer(a, size) : 0;
}

static unsigned burst(F *f, unsigned i, const Instruction *op)
{
	Core *c = &f->core[i];
	L(B01);
	unsigned j = op->a & 31, p = 4 * (op->d & 31) + (op->d >> 5 & 3);
	uint32 a = (op->format == 4 ? constant(c, j) : c->r[j]) + operand(c, op);
	L(B02);
	unsigned n = op->len < 124 ? op->len + 1 : byte(c, op->len - 124);
	if (p + n > 124) {
		n = 124 - p;
	}
	if (!n) {
		return 1;
	}
	if (a <= 512 - n || (a >= 0x2000 && a - 0x2000 <= 512 - n)) {
		L(B03);
		uint8 *ram = &f->data[i ^ (a >> 13)][a & 511];
		for (unsigned k = 0; k < n; k++) {
			if (op->load) {
				put(f, c, (p + k) / 4 | ((p + k) % 4) << 5, ram[k]);
			} else {
				ram[k] = byte(c, p + k);
			}
		}
	} else {
		std_bool whole = n == 4 && !(a & 3) && a >= I && a < U;
		for (unsigned k = 0; k < n;) {
			uint32 address = a + k;
			unsigned size = 4;
			if (whole) {
				L(B04);
			} else {
				L(B05);
				size = !(address & 3) && n - k >= 4 ? 4 : !(address & 1) && n - k >= 2 ? 2 : 1;
			}
			uint32 v = 0;
			if (!op->load) {
				for (unsigned b = 0; b < size; b++) {
					v |= (uint32)byte(c, p + k + b) << (8 * b);
				}
			}
			if (whole) {
				if (op->load) {
					v = H(f, a - I);
				} else {
					W(f, a - I, v, UINT32_MAX);
				}
			} else {
				v = transfer(f, i, address, size, op->load, v);
			}
			if (op->load) {
				for (unsigned b = 0; b < size; b++) {
					unsigned index = p + k + b;
					put(f, c, index / 4 | (index % 4) << 5, v >> (8 * b));
				}
			}
			k += size;
		}
	}
	L(B09);
	return 1 + ((a & 3) + n + 3) / 4 + (op->load && a >= 0x10000);
}

static unsigned execute(F *f, unsigned i, const Instruction *op)
{
	Core *c = &f->core[i];
	switch (op->format) {
	case 0: arithmetic(f, c, op); break;
	case 1:
		switch (op->sub) {
		case 0: case 1: {
			L(J04);
			uint32 target = op->lit ? op->b * 256 + op->a : operand(c, op);
			if (op->sub == 1) {
				put(f, c, op->d, c->pc);
			}
			c->pc = (uint16)target;
			break;
		}
		case 2: L(A01); put(f, c, op->d, op->b * 256 + op->a); break;
		case 3: {
			L(A09);
			uint32 x = get(c, op->a), y = operand(c, op);
			unsigned result = 32;
			for (unsigned k = 0; k < width(op->a); k++) {
				if ((x >> k & 1) == (y & 1)) {
					result = k;
				}
			}
			put(f, c, op->d, result);
			break;
		}
		case 4: return scan(f, c, op);
		case 5: L(J05); c->pc = c->lag; c->en = FALSE; break;
		case 15:
			L(J06);
			c->by_status = op->b >> 7;
			if (!c->by_status || !(c->wake & c->r[31])) {
				c->sleep = TRUE;
			}
			break;
		}
		break;
	case 2: case 3: case 6: branch(c, op); break;
	case 4: case 7: return burst(f, i, op);
	}
	return 1;
}

static void count(F *f, Core *c, std_bool fetch, std_bool stall)
{
	L(C01);
	if (c->count && (fetch || c->en || (f->known & N2))) {
		if (c->cycles < UINT32_MAX) {
			c->cycles++;
			c->stalls += stall;
		}
		if (c->cycles == UINT32_MAX) {
			c->count = FALSE;
		}
	}
}

static void fetch(F *f, unsigned i)
{
	Core *c = &f->core[i];
	uint32 v = c->pc < 1024 ? f->code[i][c->pc] : 0;
	Instruction op = {0};
	if (c->pc >= 1024 || !decode(v, &op)) {
		L(K04);
		stopped(i, c->pc, v);
		c->en = FALSE;
		c->left = 0;
		return;
	}
	L(K01);
	c->lag = c->pc++;
	unsigned n = execute(f, i, &op);
	L(K02);
	count(f, c, TRUE, FALSE);
	c->left = n - 1;
	c->next += 2 * n;
	if (c->step) {
		L(K03);
		c->en = c->wait = FALSE;
	}
}

/* Include the clocks that do not ask for a tick. */
static uint64 clock_of(const Core *c)
{
	if (c->left) {
		return c->next - 2 * c->left;
	}
	return c->en && (!c->sleep || c->wait) ? c->next : PART_NO_CLOCK;
}

static void clock_pru(F *f, unsigned i)
{
	Core *c = &f->core[i];
	if (c->left) {
		L(C02);
		count(f, c, FALSE, TRUE);
		c->left--;
	} else if (c->wait) {
		L(C03);
		count(f, c, FALSE, FALSE);
		c->next += 2;
	} else {
		fetch(f, i);
	}
}

static void sync_to(F *f, uint64 T)
{
	if (f->syncing) {
		L(T08);
		return;
	}
	if (T < f->now) {
		return;
	}
	L(T04);
	f->syncing = TRUE;
	for (;;) {
		uint64 t = f->serial.deadline;
		for (unsigned i = 0; i < 2; i++) {
			uint64 next = clock_of(&f->core[i]);
			if (next < t) {
				t = next;
			}
		}
		if (t > T) {
			break;
		}
		f->now = t;
		if (f->serial.deadline == t) {
			L(T05);
			if (edge(&f->serial, t) && f->high != f->serial.high) {
				L(E02);
				f->high = f->serial.high;
				if (f->high == (std_bool)(f->pol >> 31 & 1)) {
					pulse(f, 31);
				}
			}
		}
		/* N4: a look or a stall of PRU0 can come after PRU1's fetch. */
		std_bool late = (f->known & N4) && (f->core[0].wait || f->core[0].left) &&
			clock_of(&f->core[1]) == t && !f->core[1].left && !f->core[1].wait;
		if (!late && clock_of(&f->core[0]) == t) {
			L(T06);
			clock_pru(f, 0);
		}
		if (clock_of(&f->core[1]) == t) {
			L(T07);
			clock_pru(f, 1);
		}
		if (late && clock_of(&f->core[0]) == t) {
			L(T06);
			clock_pru(f, 0);
		}
	}
	f->syncing = FALSE;
	f->now = T;
}

static uint64 formula(void *context, const PartEvent *e, uint64 T, unsigned known)
{
	F *f = context;
	f->known = known;
	f->sequence += e->op != TICK && e->op != POLL;
	if (f->initial && (known & N3)) {
		for (unsigned h = 0; h < 10; h++) {
			f->level[h] = 10;
		}
	}
	f->initial = FALSE;
	if (e->op >= PC) {
		sync_to(f, T);
	}
	switch (e->op) {
	case TICK:
		if (T >= f->tick_at) {
			L(T01);
			sync_to(f, T);
			uint64 t = first(f);
			f->tick_at = t == PART_NO_CLOCK ? t : t + 300;
		}
		L(T02);
		return f->tick_at == PART_NO_CLOCK ? PART_NO_CLOCK : f->tick_at - T;
	case RESET: reset(f); return 0;
	case LINK:
		if (f->linked) {
			return (uint64)-1;
		}
		f->linked = TRUE;
		return 0;
	case TIME: return f->now;
	case EDGE:
		f->serial.deadline = T + e->a;
		f->serial.level = e->b != 0;
		return 0;
	case SERIAL_READ: case SERIAL_WRITE: case SEND: {
		L(L01);
		sync_to(f, T);
		f->serial.now = f->now;
		uint64 old = f->serial.deadline, v = serial_event(&f->serial, e);
		if (f->serial.deadline < old) {
			L(L02);
			reschedule(f);
			if (e->op == SEND) {
				end();
			}
		}
		return v;
	}
	case COUNTERS: f->core[0].cycles = (uint32)e->a; f->core[0].stalls = (uint32)e->b; return 0;
	case PC: return f->core[e->a].pc;
	case CARRY: return f->core[e->a].carry;
	case NEXT: return f->core[e->a].next;
	case LEFT: return f->core[e->a].left;
	case WAIT: return f->core[e->a].wait;
	}
	return mmio(f, e->a, size_of(e->op), reading(e->op), (uint32)e->b, T);
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "now", f->now);
	part_x(to, "next_tick", f->tick_at);
	part_x(to, "bus_error", f->fault);
	part_x_bytes(to, "ram", f->data, sizeof(f->data));
	part_x(to, "intc.pending", f->raw);
	part_x(to, "intc.enabled", f->on);
	part_x(to, "intc.polarity", f->pol);
	part_x(to, "intc.type", f->kind);
	part_x(to, "intc.hosts", f->allow);
	part_x(to, "intc.outputs", f->out);
	part_x(to, "intc.control", f->mode << 2);
	part_x(to, "intc.global", f->global);
	for (unsigned j = 0; j < 64; j += 4) {
		part_x(to, "intc.channel", bytes(f->ch + j, 4));
	}
	for (unsigned j = 0; j < 12; j += 4) {
		part_x(to, "intc.host", bytes(f->host + j, 4));
	}
	for (unsigned h = 0; h < 10; h++) {
		part_x(to, "intc.level", f->level[h]);
	}
	part_x(to, "intc.global_level", f->level[10]);
	part_x(to, "intc.servicing", f->service);
	part_x(to, "intc.mcasp", f->high);
	for (unsigned i = 0; i < 2; i++) {
		const Core *c = &f->core[i];
		for (unsigned j = 0; j < 32; j++) {
			part_x(to, "cores.registers", c->r[j]);
			part_x(to, "cores.constants", constant(c, j));
		}
		part_x(to, "cores.control", ctl(c));
		part_x(to, "cores.wakeup", c->wake);
		part_x(to, "cores.cycles", c->cycles);
		part_x(to, "cores.stalls", c->stalls);
		part_x(to, "cores.pc", c->pc);
		part_x(to, "cores.status", c->lag);
		part_x(to, "cores.pending_stalls", c->left);
		part_x(to, "cores.carry", c->carry);
		part_x(to, "cores.wake_on_status", c->by_status);
		part_x(to, "cores.waiting", c->wait);
		if (c->wait) {
			part_x(to, "cores.wait_mask", c->wait_mask);
		} else {
			part_x_any(to, "cores.wait_mask");
		}
		part_x(to, "cores.next", c->next);
		for (unsigned j = 0; j < 1024; j++) {
			part_x(to, "cores.code", f->code[i][j]);
		}
	}
}

static void conditions(const PartX *saved, const void *context, uint64 T)
{
#define B(name) part_value(saved, name)
#define CORE(name) B(i ? "cores." name "[1]" : "cores." name)
	const F *f = context;
	(void)T;
	uint64 service = B("intc.servicing"), mode = B("intc.control");
	PART_CHECK(!(service & ~B("intc.pending")) && (!service || mode == 4 || mode == 8), "C02");
	PART_CHECK(!(mode & ~12U) && B("intc.hosts") <= 1023 && B("intc.global") <= 1 &&
		B("intc.outputs") <= 1023 && !(B("intc.global_level") & ~0x800001ffU), "C05");
	for (unsigned h = 0; h < 10; h++) {
		char name[32];
		snprintf(name, sizeof(name), "intc.level[%u]", h);
		PART_CHECK(!(B(name) & ~0x800001ffU), "C05");
	}
	for (unsigned i = 0; i < 2; i++) {
		uint64 control = CORE("control"), left = CORE("pending_stalls"), next = CORE("next");
		std_bool active = (control & 6) == 2;
		PART_CHECK(!CORE("waiting") || ((control & 2) && !left), "C01");
		PART_CHECK(!active || next > B("now"), "C03");
		PART_CHECK(!left || next > B("now"), "C04");
		PART_CHECK((control & ~0xffff010eU) == 1 && left <= 128, "C05");
		for (unsigned j = 0; j < 32; j++) {
			char name[32];
			snprintf(name, sizeof(name), "cores.constants[%u]", i * 32 + j);
			uint32 variable = j == 24 || j == 25 ? 0xf00 : j >= 28 ? 0xffff00 : 0;
			PART_CHECK((B(name) & ~variable) == constants[j], "C05");
		}
		PART_CHECK(B(i ? "cores.registers[63]" : "cores.registers[31]") == (uint32)(B("intc.outputs") << 30), "C05");
		if (CORE("waiting")) {
			PART_CHECK(CORE("wait_mask") == f->core[i].wait_mask, "worked out");
		}
	}
#undef CORE
#undef B
}

/* Instruction words */
#define ALU(op, d, a, b) ((uint32)(op) << 25 | (uint32)(b) << 16 | (uint32)(a) << 8 | (d))
#define IMM(op, d, a, b) (0x01000000U | ALU(op, d, a, b))
#define LI(d, v) (0x24000000U | (uint32)(v) << 8 | (d))
#define JUMP(pc) (0x21000000U | (uint32)(pc) << 8)
#define STOP 0x2a000000U
#define SLEEP 0x3e800000U
#define BR(top, cond, a, b, delta) ((top) | (uint32)(cond) << 27 | ((uint32)(delta) & 0x300) << 17 | \
	(uint32)(b) << 16 | (uint32)(a) << 8 | ((uint32)(delta) & 255))
#define QBBC(a, b) BR(0xc1000000U, 1, a, b, 0)
#define BURST_WORD(top, d, a, b, len) ((top) | ((uint32)(len) & 0x70) << 21 | ((uint32)(len) & 14) << 12 | \
	((uint32)(len) & 1) << 7 | (uint32)(b) << 16 | (uint32)(a) << 8 | (d))
#define LB(d, a, b, n) BURST_WORD(0xf1000000U, d, a, b, (n) - 1)
#define SB(d, a, b, n) BURST_WORD(0xe1000000U, d, a, b, (n) - 1)
#define LC(d, a, b, n) BURST_WORD(0x91000000U, d, a, b, (n) - 1)
#define SC(d, a, b, n) BURST_WORD(0x81000000U, d, a, b, (n) - 1)
#define MOV(d, a) IMM(OR, d, a, 0)

/* F01 to F26. A write of a control or interrupt register asks for a tick and ends the batch. */
#define W_(t, r, v, out) {t, {WRITE, r, v}, 0, out}
#define W(r, v) W_(0, r, v, "q1 e1")
#define O(r, v, out) W_(0, r, v, out " q1 e1")
#define M(r, v) W_(0, r, v, "")
#define R_(t, r, v, out) {t, {READ, r, 0}, v, out}
#define R(r, v) R_(0, r, v, "")
#define A(t, r, v) R_(t, r, v, "")
#define T(t, v, out) {t, {TICK, 0, 0}, v, out}
#define X_(t, op, i, v) {t, {op, i, 0}, v, ""}
#define X(op, v) X_(0, op, 0, v)
#define Z {0, {RESET, 0, 0}, 0, "i0 i2 i4 i6 i8 i10 i12 i14"}
#define CODE(j, v) M(P + 4 * (j), v)
#define CODE1(j, v) M(P1 + 4 * (j), v)
#define REG(j, v) W(D + 4 * (j), v)
#define REG1(j, v) W(D1 + 4 * (j), v)
#define START W(U, 11)
#define STEP W(U, 0x10b)
#define BOTH START, W(U1, 11)
#define COUNTS(t, c, s) A(t, U + 12, c), R(U + 16, s)
#define EDGE_(t, l) {0, {EDGE, t, l}, 0, ""}
#define ENABLE(e, h) W(I + 0x28, e), W(I + 0x34, h), W(I + 0x10, 1)
#define PAGES(u) W(u + 0x20, 0xd000a), W(u + 0x28, 0x56781234), W(u + 0x2c, 0x87654321)
#define PAGE_READS(d) R(d + 0xe0, 0xa00), R(d + 0xe4, 0x01d00d00), R(d + 0xf0, 0x11123400), \
	R(d + 0xf4, 0x40567800), R(d + 0xf8, 0x80432100), R(d + 0xfc, 0xc0876500)
#define DEFAULTS(u) R(u, 1), R(u + 4, 0), R(u + 8, 0), R(u + 12, 0), R(u + 16, 0), R(u + 0x20, 0), \
	R(u + 0x28, 0), R(u + 0x2c, 0), R(u + 0x400, 0), R(u + 0x47c, 0)
#define C(d, j) R(d + 0x80 + 4 * (j), constants[j])
#define CONSTANTS(d) C(d, 0), C(d, 1), C(d, 2), C(d, 3), C(d, 4), C(d, 5), C(d, 6), C(d, 7), \
	C(d, 8), C(d, 9), C(d, 10), C(d, 11), C(d, 12), C(d, 13), C(d, 14), C(d, 15), \
	C(d, 16), C(d, 17), C(d, 18), C(d, 19), C(d, 20), C(d, 21), C(d, 22), C(d, 23), \
	C(d, 24), C(d, 25), C(d, 26), C(d, 27), C(d, 28), C(d, 29), C(d, 30), C(d, 31)
#define CHANNELS(v) R(I + 0x400, v), R(I + 0x404, v), R(I + 0x408, v), R(I + 0x40c, v), \
	R(I + 0x410, v), R(I + 0x414, v), R(I + 0x418, v), R(I + 0x41c, v), R(I + 0x420, v), \
	R(I + 0x424, v), R(I + 0x428, v), R(I + 0x42c, v), R(I + 0x430, v), R(I + 0x434, v), \
	R(I + 0x438, v), R(I + 0x43c, v)
#define LEVELS(v) R(I + 0x1100, v), R(I + 0x1104, v), R(I + 0x1108, v), R(I + 0x110c, v), \
	R(I + 0x1110, v), R(I + 0x1114, v), R(I + 0x1118, v), R(I + 0x111c, v), R(I + 0x1120, v), R(I + 0x1124, v)

static const PartStep f01[] = {X(LINK, 0), X(LINK, -1), Z, T(0, -1, ""), X(TIME, 0), DEFAULTS(U), DEFAULTS(U1),
	CONSTANTS(D), CONSTANTS(D1), R(I, 1), R(I + 4, 0), R(I + 0x10, 0), R(I + 0x1c, 10), R(I + 0x1500, 0),
	R(I + 0x80, 0x80000000), R(I + 0x900, 0x80000000), R(I + 0x200, 0), R(I + 0x204, 0), R(I + 0x280, 0),
	R(I + 0x284, 0), R(I + 0x300, 0), R(I + 0x304, 0), R(I + 0x380, 0), R(I + 0x384, 0), R(I + 0xd00, UINT32_MAX),
	R(I + 0xd04, UINT32_MAX), R(I + 0xd80, 0), R(I + 0xd84, 0), CHANNELS(0), R(I + 0x800, 0), R(I + 0x804, 0),
	R(I + 0x808, 0), LEVELS(0)};
static const PartStep f02[] = {{3, {BAD_SIZE, 0, 0}, -1, ""}, {0, {WRITE_HALF, 3, 1}, -1, ""}, R(0x10000, -1), X(TIME, 0),
	M(0, 0x11223344), {0, {WRITE_HALF, 1, 0x5566}, 0, ""}, {0, {WRITE_BYTE, 3, 0xaa}, 0, ""}, R(0, 0xaa556644),
	{0, {READ_HALF, 1, 0}, 0x5566, ""}, R(0x200, 0), R(0x9000, 0), REG(31, 0x21), REG(31, 1), W(D + 0x80, 0),
	R(I + 0x200, 0), R(I + 0x204, 2), R(D + 0x7c, 0), R(D + 0x80, 0x4000)};
#define ENTRY W(U, 0x30000), PAGES(U), PAGE_READS(D), CODE(3, LI(0xe1, 0x1234)), CODE(4, STOP)
#define LOCKED A(1, P + 12, 0), R(D + 4, 0), R(D + 0xe0, 0), M(P + 12, 0), REG(1, 7)
static const PartStep f03[] = {ENTRY, W(U, 0x30b), LOCKED, A(1, D + 4, 0x1234), R(U + 4, 3), R(U, 0x109), PAGE_READS(D)};
static const PartStep s03_steps[] = {ENTRY, W(U, 0x3010b), LOCKED, A(1, D + 4, 0x1234), R(U + 4, 3), R(U, 0x30109), PAGE_READS(D)};
#define FIELDS(s, v, n) REG(4, 0x76543210), CODE(0, IMM(ADD, 0xe2, (s) | 1, 0)), CODE(1, ALU(OR, 0xe3, 0xe0, (s) | 1)), \
	CODE(2, IMM(NOT, (s) | 4, 0xe0, 0)), CODE(3, STOP), START, A(8, D + 8, v), R(D + 12, v), R(D + 16, n)
static const PartStep f04[] = {REG(1, 0x44332211), FIELDS(0, 0x11, 0x765432ff), W(U, 0), REG(1, 0x44332211),
	FIELDS(0x20, 0x22, 0x7654ff10), W(U, 0), REG(1, 0x44332211), FIELDS(0x40, 0x33, 0x76ff3210), W(U, 0),
	REG(1, 0x44332211), FIELDS(0x60, 0x44, 0xff543210), W(U, 0), REG(1, 0x44332211), FIELDS(0x80, 0x2211, 0x7654ffff),
	W(U, 0), REG(1, 0x44332211), FIELDS(0xa0, 0x3322, 0x76ffff10), W(U, 0), REG(1, 0x44332211),
	FIELDS(0xc0, 0x4433, 0xffff3210), W(U, 0), REG(1, 0x44332211), FIELDS(0xe0, 0x44332211, UINT32_MAX),
	W(U, 0), CODE(0, LI(0xa5, 0xabcd)), CODE(1, STOP), START, A(4, D + 20, 0xabcd00)};
#define RESULT(v, carry) A(2, U + 12, 1), X(CARRY, carry), R(D + 8, v)
#define STEP_RESULT(v, carry) STEP, X_(2, CARRY, 0, carry), R(D + 8, v)
static const PartStep f05[] = {REG(1, UINT32_MAX), CODE(0, IMM(ADD, 0xe2, 0xe1, 1)), CODE(1, IMM(ADC, 0xe2, 0xe0, 0)),
	CODE(2, IMM(ADD, 0x21, 0x21, 1)), CODE(3, IMM(ADC, 0xa2, 0xc1, 0)), CODE(4, IMM(SUB, 0xe2, 0xe0, 1)),
	CODE(5, ALU(SUC, 0xe2, 0xe0, 0xe2)), CODE(6, IMM(RSB, 0xe2, 0xe1, 0)), CODE(7, IMM(RSC, 0xe2, 0xe0, 1)),
	CODE(8, STOP), STEP, RESULT(0, 1), STEP_RESULT(1, 0), STEP_RESULT(1, 1), R(D + 4, 0xffff00ff), STEP_RESULT(1, 1),
	STEP_RESULT(UINT32_MAX, 1), STEP_RESULT(0, 1), STEP_RESULT(0xff01, 1), STEP_RESULT(0, 0), STEP, A(2, U + 4, 8)};
#define LOGIC(j, op, y) CODE(j, IMM(op, 0xe2, 0xe1, y))
static const PartStep f06[] = {REG(1, 0x80000003), LOGIC(0, LSL, 33), LOGIC(1, LSR, 63), LOGIC(2, AND, 5),
	LOGIC(3, OR, 4), LOGIC(4, XOR, 3), LOGIC(5, NOT, 0), LOGIC(6, MIN, 4),
	LOGIC(7, MAX, 4), LOGIC(8, CLR, 31), LOGIC(9, SET, 2), CODE(10, 0x2701e1e2),
	CODE(11, 0x2700e1e2), CODE(12, 0x2701e0e2), CODE(13, 0x270001e2), CODE(14, STOP), STEP_RESULT(6, 0),
	STEP_RESULT(1, 0), STEP_RESULT(1, 0), STEP_RESULT(0x80000007, 0), STEP_RESULT(0x80000000, 0), STEP_RESULT(0x7ffffffc, 0),
	STEP_RESULT(4, 0), STEP_RESULT(0x80000003, 0), STEP_RESULT(3, 0), STEP_RESULT(0x80000007, 0), STEP_RESULT(31, 0),
	STEP_RESULT(30, 0), STEP_RESULT(32, 0), STEP_RESULT(7, 0), STEP, A(2, U + 4, 14)};
#define CMP(c, b, pc) W(U, 0x90000), REG(1, 5), CODE(9, BR(0x41000000U, c, 0xe1, b, -3)), STEP, X_(2, PC, 0, pc)
#define COMPARE_ALL(c, p, q, r) CMP(c, 4, p), CMP(c, 5, q), CMP(c, 6, r)
#define BIT_TEST(c, b, pc) W(U, 0x90000), REG(1, 5), CODE(9, BR(0xc1000000U, c, 0xe1, b, -3)), STEP, X_(2, PC, 0, pc)
static const PartStep f07[] = {COMPARE_ALL(0, 10, 10, 10), COMPARE_ALL(1, 6, 10, 10), COMPARE_ALL(2, 10, 6, 10),
	COMPARE_ALL(3, 6, 6, 10), COMPARE_ALL(4, 10, 10, 6), COMPARE_ALL(5, 6, 10, 6), COMPARE_ALL(6, 10, 6, 6),
	COMPARE_ALL(7, 6, 6, 6), BIT_TEST(2, 2, 6), BIT_TEST(2, 1, 10), BIT_TEST(1, 2, 10), BIT_TEST(1, 1, 6)};
static const PartStep f07_link[] = {W(U, 0x70000), CODE(7, 0x230014c2), CODE(8, STOP), CODE(20, 0x20c20000), START,
	X_(2, PC, 0, 20), R(U + 4, 7), X_(2, PC, 0, 8), X_(2, PC, 0, 8), R(D + 8, 0x80000), START, X_(2, PC, 0, 8), R(U, 9)};
#define SCAN_(t, v, result, next) W(U, 0), REG(5, v), CODE(0, 0x29ffe5e5), CODE(1, STOP), STEP, \
	X_(2, NEXT, 0, (t) + (next)), A((next) - 2, D + 20, result)
static const PartStep f08[] = {REG(3, 0x33441122), REG(4, 0x55667788), REG(5, 0x0202030c), CODE(0, 0x28c3e5e5),
	CODE(1, STOP), START, X_(2, NEXT, 0, 8), A(6, D + 20, 0x0202020e), SCAN_(8, 0x0401040c, 0x040100ff, 14),
	SCAN_(22, 0x01010000, 0x010100ff, 6), SCAN_(28, 0x01030000, 0x010300ff, 6), SCAN_(34, 0x0202027e, 0x020200ff, 8),
	SCAN_(42, 0, 255, 6), W(U, 0), REG(5, 0x0101017f), CODE(0, 0x2900e5e5), STEP, A(6, D + 20, 0x0101017f)};
static const PartStep f08_long[] = {REG(5, 0x0102ff00), CODE(0, 0x29ffe5e5), CODE(1, STOP), START,
	X_(2, LEFT, 0, 128), X(NEXT, 260), A(258, D + 20, 0x010200ff)};
#define BAD(v, msg) W(U, 0), CODE(0, v), START, R_(2, U + 12, 0, "s0 u" msg), R(U + 16, 0), X(PC, 0)
static const PartStep f09[] = {BAD(0xa0000000, "2684354560"), BAD(0x30000000, "805306368"), BAD(0x28e4e5e6, "686089702"),
	BAD(0x28e40505, "686032133"), BAD(0xf100031f, "4043309855"), W(U, 0), CODE(0, JUMP(0xffff)), START,
	R_(4, U + 12, 1, "s65535 u0"), R(U + 16, 0), R(U + 4, 0), X(PC, 0xffff)};

#define SLP_PROGRAM(v) CODE(0, v), CODE(1, LI(0xe1, 7)), CODE(2, STOP)
static const PartStep f10[] = {SLP_PROGRAM(SLEEP), START, A(2, U, 0x800f), X(PC, 1), W_(2, I + 0x20, 32, "q1 e1"),
	ENABLE(32, 0), W_(1, U + 8, 0x40000000, "q1 e1"), R(U, 0x800b), A(2, U + 4, 1), A(2, D + 4, 7)};
static const PartStep f10_forced[] = {SLP_PROGRAM(0x3e000000), START, A(2, U, 0x800f), W_(2, I + 0x20, 32, "q1 e1"),
	ENABLE(32, 0), W_(1, U + 8, 0x40000000, "q1 e1"), A(4, U, 0x800f), START, A(2, U + 4, 1), A(2, D + 4, 7)};
static const PartStep f10_ready[] = {SLP_PROGRAM(SLEEP), W(I + 0x20, 32), ENABLE(32, 0), W(U + 8, 0x40000000),
	START, A(2, U, 0x800b), A(4, D + 4, 7)};
static const PartStep s05_steps[] = {SLP_PROGRAM(SLEEP), W(U + 8, 0x40000000), START, A(2, U, 0x800f),
	W_(2, I + 0x20, 32, "q1 e1"), ENABLE(32, 0), R(U, 0x800b), W(U, 0xf), R(U, 0x800f), W(U + 8, 0x40000000),
	R(U, 0x800b), A(4, D + 4, 7)};
#define WAITER(a, b) CODE(0, QBBC(a, b)), CODE(1, LI(0xfe, 0x1234)), CODE(2, STOP)
static const PartStep f11[] = {WAITER(0xff, 30), ENABLE(1, 0), START, COUNTS(10000, 5000, 0), X(WAIT, 1), X(NEXT, 10002),
	W(I + 0x20, 1), COUNTS(6, 5003, 0), R(D + 120, 0x1234)};
static const PartStep f11_serial[] = {WAITER(0xff, 30), ENABLE(31, 0), EDGE_(4, 1), START, A(2, U + 12, 1),
	X(WAIT, 1), A(2, U + 4, 0), A(2, U + 4, 1), COUNTS(2, 4, 0), R(D + 120, 0x1234)};
static const PartStep f11_byte[] = {WAITER(0x7f, 6), ENABLE(1, 0), START, A(2, U + 12, 1), X(WAIT, 1),
	W(I + 0x20, 1), A(6, D + 120, 0x1234), W(U, 0), WAITER(0x7f, 8), START, A(4, U + 12, 2), X(WAIT, 0), X(PC, 0)};
#define PAIR W(I + 0x420, 1), W(I + 0x800, 0x100), W(I + 0x28, 31), W(I + 0x28, 32), W(I + 0x1500, 3), W(I + 0x10, 1)
static const PartStep f12[] = {PAIR, EDGE_(2, 1), CODE(0, MOV(0xe1, 0xff)), CODE(1, LI(31, 0x20)), CODE(2, STOP),
	CODE1(0, MOV(0xe1, 0xff)), CODE1(1, MOV(0xe2, 0xff)), CODE1(2, STOP), BOTH, A(2, I + 0x200, 0x80000000),
	A(2, I + 0x204, 1), W(I + 0x24, 32), R(I + 0x204, 0), A(2, D + 4, 0x40000000), R(D1 + 4, 0x40000000),
	R(D1 + 8, 0xc0000000), R(D + 124, 0x40000000), R(D1 + 124, 0x40000000)};
static const PartStep f13[] = {REG(1, 0x10000), CODE(0, LB(2, 1, 1, 7)), CODE(1, STOP), START,
	{0, {COUNTERS, 0xfffffffd, 4}, 0, ""}, R_(2, U + 12, 0xfffffffe, "t2 r524297 t2 r524306 t2 r524324 f65540"),
	R(U + 16, 4), COUNTS(2, UINT32_MAX, 5), R(U, 0x8003), COUNTS(2, UINT32_MAX, 5), COUNTS(2, UINT32_MAX, 5),
	W_(1, U + 12, 1, "q1 e1"), COUNTS(0, 0, 0)};
static const PartStep f14[] = {M(0, 7), CODE(0, LC(2, 3, 0, 4)), CODE(1, STOP), STEP, A(2, U, 0x8109), R(D + 8, 0),
	M(P, 123), A(2, U, 0x109), R(D + 8, 7), R(P, LC(2, 3, 0, 4)), COUNTS(0, 1, 0)};
#define PAUSE CODE(0, LC(2, 3, 0, 8)), CODE(1, STOP), START, W_(3, U, 9, "q1 e1")
static const PartStep f15[] = {PAUSE, A(1, U, 0x8009), A(2, U, 9), COUNTS(0, 1, 0)};
static const PartStep f15_restart[] = {PAUSE, START, A(1, U, 0x800b), A(2, U, 0x800b), A(2, U, 9), COUNTS(0, 4, 2)};
#define LENGTH(n) BURST_WORD(0x80000000U | 0x10000000U, 2, 3, 0xe1, n)
#define LENGTHS CODE(0, LENGTH(124)), CODE(1, LENGTH(125)), CODE(2, LENGTH(126)), CODE(3, LENGTH(127))
static const PartStep f16[] = {REG(0, 0x04030201), REG(1, 1), REG(30, 0x55000000), M(0, 0x03020100), M(4, 4), LENGTHS,
	CODE(4, SB(0x7e, 1, 0, 8)), CODE(5, STOP), START, A(2, U + 4, 0), A(4, U + 4, 1), A(4, U + 4, 2),
	A(4, U + 4, 3), A(6, 0, 0x03025500), COUNTS(4, 12, 6), R(D + 8, 0x04030201)};
static const PartStep f16_zero[] = {LENGTHS, STEP, X_(2, NEXT, 0, 4), X(LEFT, 0)};
static const PartStep f17[] = {M(0x2000, 1), REG(1, 0x12345678), CODE(0, SC(1, 3, 0, 4)), CODE(1, STOP),
	CODE1(0, LC(2, 4, 0, 4)), CODE1(1, SC(2, 3, 0, 4)), CODE1(2, STOP), BOTH, A(2, 0, 0x12345678),
	A(4, 0x2000, 0x12345678), COUNTS(4, 3, 1), R(U1 + 12, 5), R(U1 + 16, 2), R(D1 + 8, 0x12345678)};
static const PartStep f17_swap[] = {REG1(1, 0x12345678), CODE1(0, SC(1, 3, 0, 4)), CODE1(1, STOP),
	CODE(0, LC(2, 4, 0, 4)), CODE(1, SC(2, 3, 0, 4)), CODE(2, STOP), BOTH, A(2, 0x2000, 0x12345678),
	A(8, D + 8, 0), R(0, 0)};
static const PartStep f18[] = {REG(1, 7), REG(4, 0x1ff), M(0x1fc, 0x55000000), CODE(0, SC(1, 0, 0x20, 4)),
	CODE(1, LC(2, 0, 0, 4)), CODE(2, LB(3, 4, 0, 4)), CODE(3, LB(4, 5, 0, 4)), REG(5, 0x8000), CODE(4, STOP),
	START, A(2, I + 0x200, 0x80), A(4, U + 4, 1), A(4, U + 4, 2), A(6, U + 4, 3), COUNTS(4, 10, 5),
	R(D + 8, 1), R(D + 12, 0x55), R(D + 16, 0)};
static const PartStep f18_take[] = {W(I + 4, 4), W(I + 0x200, 1), W(I + 0x300, 1),
	REG(2, 0x4900), CODE(0, SB(1, 2, 0, 4)), CODE(1, SB(1, 2, 0, 1)), CODE(2, STOP), START,
	A(2, I + 0x1100, 10), A(4, I + 0x1100, 0)};
#define READ_ERROR "t2 r524297 t2 r524306 t2 r524324 f65540"
#define WRITE_ERROR "t10 w524297 v17 t10 w524306 v8755 t10 w524324 v0"
static const PartStep f19[] = {REG(1, 0x10001), CODE(0, LB(2, 1, 0, 7)), CODE(1, SB(2, 1, 0, 7)), CODE(2, STOP),
	START, R_(2, U + 4, 0, READ_ERROR), R_(8, U + 4, 1, WRITE_ERROR), COUNTS(6, 8, 5), R(D + 8, 0x223311)};
static const PartStep f19_wrap[] = {M(0, 0x6655), REG(1, UINT32_MAX), CODE(0, LB(2, 1, 0, 3)), CODE(1, STOP), START,
	R_(2, U + 4, 0, "t2 r34359738361"), X(NEXT, 10), A(8, D + 8, 0x6655dd)};
static const PartStep s13_steps[] = {REG(1, 0x10001), CODE(0, LB(2, 1, 0, 7)), CODE(1, STOP), REG1(1, 0x10001),
	CODE1(0, SB(2, 1, 0, 1)), CODE1(1, STOP), START, R_(2, U + 4, 0, READ_ERROR), W(U1, 11), R_(2, U1 + 4, 0, "t4 w524297 v0")};
#define COPY(a) REG(1, a), CODE(0, LB(2, 1, 0, 4)), CODE(1, SB(2, 1, 4, 4)), CODE(2, STOP), START
static const PartStep f20[] = {M(0, 7), COPY(BASE), R_(2, U + 4, 0, "t2 r236453892"), R_(6, 4, 7, "t8 w236453924 v7"),
	COUNTS(4, 6, 3), R(D + 8, 7)};
static const PartStep f20_port[] = {{0, {SERIAL_WRITE, 0, 7}, 0, ""}, COPY(SERIAL), R_(2, U + 4, 0, "e1"),
	R_(6, U + 4, 1, "e1"), COUNTS(4, 6, 3), R(D + 8, 7), {0, {SERIAL_READ, 4, 0}, 7, ""}};
#define INDICES(v) R(I + 0x80, v), R(I + 0x908, v)
static const PartStep f21[] = {W(I + 0x400, 0x03020203), W(I + 0x800, 0x02020000), W(I + 0x200, 15), W(I + 0x300, 15),
	W(I + 0x10, 1), O(I + 0x34, 2, "i1"), INDICES(1), W(I + 0x24, 1), INDICES(2), W(I + 0x380, 4), INDICES(0),
	O(I + 0x280, 9, "i0"), INDICES(0x80000000), R(I + 0x200, 4), R(I + 0x280, 0), R(I + 0x300, 11),
	R(I + 0x400, 0x03020203), R(I + 0x800, 0x02020000), R(I + 0x1500, 4), R(I + 0x10, 1)};
static const PartStep f22[] = {W(I + 0x400, 0x050306), W(I + 0x800, 0x02000000), W(I + 0x804, 0x020302),
	W(I + 0x200, 7), W(I + 0x300, 7), W(I + 0x1500, 12), O(I + 0x10, 1, "i1 i3"), W(I + 4, 4),
	R_(0, I + 0x908, 1, "i0"), R(I + 0x908, 0x80000000), R(I + 0x1108, 3), W(I + 0x2c, 1), R(I + 0x1108, 3),
	O(I + 0x24, 1, "i1"), R(I + 0x1108, 10), R_(0, I + 0x908, 0, "i0"), R(I + 0x1108, 6),
	O(I + 0x400, 0x050304, "i1"), R(I + 0x1108, 6), W(I + 4, 8), R_(0, I + 0x908, 0, "i0 i2"),
	R(I + 0x1c, 4), R(I + 0x90c, 0x80000000), W(I + 0x1c, 0x80000002), R(I + 0x1c, 2), W(I + 0x24, 0), R(I + 0x1c, 2)};
static const PartStep f23[] = {W(I + 0x43c, 0x09000000), W(I + 0x808, 0xab010900), W(I + 0x1500, 0x200), W(I + 0x10, 1),
	W(I + 0x204, 0x80000000), O(I + 0x304, 0x80000000, "i15"), R(I + 0x80, 63), R(I + 0x924, 63),
	{0, {WRITE_BYTE, I + 0xd81, 1}, 0, "q1 e1"}, {0, {WRITE_BYTE, I + 0xd07, 0}, 0, "q1 e1"},
	R(I + 0x43c, 0x09000000), R(I + 0x808, 0xab010900), R(I + 0xd80, 0x100), R(I + 0xd04, 0xffffff),
	O(I + 0x384, 0x80000000, "i14"), R(I + 0x80, 0x80000000), W(I + 0x284, 0x80000000), W(I + 0x20, 64),
	R(I + 0x200, 0), R(I + 0x204, 0), W(I + 0x28, 63), R(I + 0x304, 0x80000000), W(I + 0x2c, 63),
	R(I + 0x304, 0), W(I + 0x38, 9), R(I + 0x1500, 0), W(I + 0x1100, 7), R(I + 0x1100, 7)};
static const PartStep f24[] = {EDGE_(2, 1), A(2, I + 0x200, 0x80000000), W(I + 0x24, 31), R(I + 0x200, 0x80000000),
	W(I + 0xd80, 0x80000000), W(I + 0x24, 31), R(I + 0x200, 0), W(I + 0xd00, 0x7fffffff), EDGE_(2, 0),
	A(2, I + 0x200, 0x80000000), ENABLE(31, 0), W(I + 4, 4), {0, {READ_BYTE, I + 0x901, 0}, 0, ""},
	R(I + 0x1100, 0), {0, {SERIAL_READ, 8, 0}, 0, "q1"}, {0, {SERIAL_WRITE, 4, 0}, 0, "q1"},
	{1, {SEND, 9, 0}, 0, "q1 e1"}, {0, {SERIAL_READ, 0, 0}, 9, ""}};
#define ADD_ONE(j) CODE(j, IMM(ADD, 0xe1, 0xe1, 1))
#define TEN(j) ADD_ONE(j), ADD_ONE(j + 1), ADD_ONE(j + 2), ADD_ONE(j + 3), ADD_ONE(j + 4), ADD_ONE(j + 5), \
	ADD_ONE(j + 6), ADD_ONE(j + 7), ADD_ONE(j + 8), ADD_ONE(j + 9)
#define ROUTE32 W(I + 0x420, 2), W(I + 0x800, 0x20000), ENABLE(32, 2)
#define GATE ROUTE32, TEN(0), TEN(10), TEN(20), TEN(30), CODE(40, LI(31, 32)), CODE(41, STOP), START, T(0, 302, ""), T(64, 238, "")
static const PartStep f25[] = {GATE, X(TIME, 0), A(17, U + 12, 40), X(TIME, 81), T(1, 220, ""), R_(0, I + 0x204, 1, "i1"),
	T(220, -1, ""), R(D + 4, 40)};
static const PartStep f25_late[] = {GATE, T(238, -1, "i1"), R(D + 4, 40)};
static const PartStep f25_first[] = {ROUTE32, CODE(0, LI(31, 32)), CODE(1, STOP), START, T(0, 302, ""), T(302, -1, "i1")};
static const PartStep f26[] = {ENABLE(33, 0), WAITER(0xff, 30), CODE1(0, LI(0xe1, 0)), CODE1(1, LI(31, 33)),
	CODE1(2, STOP), BOTH, A(2, U + 12, 1), A(1, U + 12, 1), A(1, U + 12, 2), X(PC, 0), A(2, U + 12, 3), X(PC, 1),
	A(4, D + 120, 0x1234)};
static const PartStep f27[] = {WAITER(0xff, 30), START, A(2, U + 12, 1), X(WAIT, 1), W_(2, U, 15, "q1 e1"), R(U + 12, 2),
	A(20, U + 12, 2), START, X(WAIT, 0), A(2, U + 12, 3), X(WAIT, 1)};

/* Leave out each writable word in turn. */
#define REGS(d, j) W(d + 4 * (j), 1), W(d + 4 * ((j) + 1), 2), W(d + 4 * ((j) + 2), 3), W(d + 4 * ((j) + 3), 4)
#define REG_READS(d, j) R(d + 4 * (j), 1), R(d + 4 * ((j) + 1), 2), R(d + 4 * ((j) + 2), 3), R(d + 4 * ((j) + 3), 4)
#define ALL_REGS(d) REGS(d, 0), REGS(d, 4), REGS(d, 8), REGS(d, 12), REGS(d, 16), REGS(d, 20), REGS(d, 24), \
	W(d + 112, 1), W(d + 116, 2), W(d + 120, 3), REG_READS(d, 0), REG_READS(d, 4), REG_READS(d, 8), \
	REG_READS(d, 12), REG_READS(d, 16), REG_READS(d, 20), REG_READS(d, 24), R(d + 112, 1), R(d + 116, 2), R(d + 120, 3)
static const PartStep registers[] = {ALL_REGS(D), PAGES(U), PAGE_READS(D), ALL_REGS(D1), PAGES(U1), PAGE_READS(D1)};
static const PartStep maps[] = {REGS(I + 0x400, 0), REGS(I + 0x400, 4), REGS(I + 0x400, 8), REGS(I + 0x400, 12),
	W(I + 0x800, 1), W(I + 0x804, 2), W(I + 0x808, 3), W(I + 0x1100, 7), W(I + 0x1104, 7), W(I + 0x1108, 7),
	W(I + 0x110c, 7), W(I + 0x1110, 7), W(I + 0x1114, 7), W(I + 0x1118, 7), W(I + 0x111c, 7), W(I + 0x1120, 7),
	W(I + 0x1124, 7), REG_READS(I + 0x400, 0), REG_READS(I + 0x400, 4), REG_READS(I + 0x400, 8),
	REG_READS(I + 0x400, 12), R(I + 0x800, 1), R(I + 0x804, 2), R(I + 0x808, 3), LEVELS(7)};

#define SCRIPT(name, steps) PART_SLOW_SCRIPT(name, 1, steps)
#define SLOW(name, steps) PART_SLOW_SCRIPT(name, 1, steps)
static const PartScript scripts[] = {
	SCRIPT("registers", registers), SCRIPT("maps", maps), PART_SLOW_SCRIPT("F01", 0, f01), SCRIPT("F02", f02), SCRIPT("F03", f03), SCRIPT("S03", s03_steps),
	SLOW("F04", f04), SCRIPT("F05", f05), SLOW("F06", f06), SLOW("F07", f07), SCRIPT("F07, link", f07_link),
	SLOW("F08", f08), SCRIPT("F08, longest", f08_long), SCRIPT("F09", f09), SCRIPT("F10", f10),
	SCRIPT("F10, forced", f10_forced), SCRIPT("F10, ready", f10_ready), SCRIPT("S05", s05_steps),
	SCRIPT("F11", f11), SCRIPT("F11, serial", f11_serial), SCRIPT("F11, byte", f11_byte), SCRIPT("F12", f12),
	SCRIPT("F13", f13), SCRIPT("F14", f14), SCRIPT("F15", f15), SCRIPT("F15, restart", f15_restart),
	SCRIPT("F16", f16), SCRIPT("F16, zero", f16_zero), SCRIPT("F17", f17), SCRIPT("F17, swapped", f17_swap),
	SCRIPT("F18", f18), SCRIPT("F18, take", f18_take), SCRIPT("F19", f19), SCRIPT("F19, wrap", f19_wrap),
	SCRIPT("S13", s13_steps), SCRIPT("F20", f20), SCRIPT("F20, serial", f20_port), SCRIPT("F21", f21),
	SCRIPT("F22", f22), SCRIPT("F23", f23), SCRIPT("F24", f24), SCRIPT("F25", f25), SLOW("F25, late", f25_late),
	SCRIPT("F25, first", f25_first), SCRIPT("F26", f26), SCRIPT("F27", f27)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; const Core *c = &f->core[0]; (void)c; (void)last; (void)T; return (condition); }
AT(s01, c->left && f->core[1].left && f->code[0][0] != f->code[1][0] && f->data[1][0] && f->data[0][0])
AT(s02, c->carry && c->pc == 1)
AT(s02_lag, c->lag == 7 && c->pc == 20)
AT(s03, c->step && c->en && c->page[24] && c->page[31] && c->next > T)
AT(s04, c->cycles == 0xfffffffe && c->left && c->count)
AT(s05, c->sleep && c->by_status && c->wake == 0x40000000)
AT(s05_awake, !c->sleep && c->by_status && c->en && c->wake && (c->r[31] & c->wake))
AT(s06, c->wait && c->cycles >= 2 && c->next > f->now)
AT(s07, !c->en && c->step && c->left)
AT(s07_pause, !c->en && !c->step && c->left && c->next > T)
AT(s08, c->r[5] == 0x0202020e && c->pc == 1 && c->next > f->now)
AT(s09, f->out & 4 && f->raw == 15 && f->on == 15)
AT(s09_high, f->out & 512 && f->raw == bit(63))
AT(s10, f->service & 2 && f->level[2] == 3)
AT(s10_override, f->level[10] >> 31 && f->service)
AT(s11, f->high && (f->raw & bit(31)) && (f->pol & bit(31)))
AT(s11_low, f->high && !(f->pol & bit(31)))
AT(s12, f->tick_at != PART_NO_CLOCK && f->now < f->tick_at && c->en && !(f->out & 4))
AT(s12_rise, f->tick_at != PART_NO_CLOCK && f->now < f->tick_at && (f->out & 4))
AT(s13, f->fault && c->left)
AT(s14, c->r[1] == 0x40000000 && f->core[1].r[1] == 0x40000000 && !(f->raw & bit(32)) && c->en && f->core[1].en)
AT(s15, last->op == TICK && T > f->now && T < f->tick_at && f->tick_at != PART_NO_CLOCK)
AT(s16, c->wait && f->core[1].en && f->now < c->next && f->now < f->core[1].next)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S02, lag", s02_lag}, {"S03", s03}, {"S04", s04}, {"S05", s05},
	{"S05, awake", s05_awake}, {"S06", s06}, {"S07", s07}, {"S07, paused", s07_pause}, {"S08", s08},
	{"S09", s09}, {"S09, high", s09_high}, {"S10", s10}, {"S10, override", s10_override}, {"S11", s11},
	{"S11, low", s11_low}, {"S12", s12}, {"S12, rise", s12_rise}, {"S13", s13}, {"S14", s14}, {"S15", s15}, {"S16", s16}
};

#define ISSUE "hakoniwalab/athrill-device, not opened yet"
static const PartKnown known[] = {{"N1", ISSUE}, {"N2", ISSUE}, {"N3", ISSUE}, {"N4", ISSUE}, {"N5", ISSUE}};

#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(off, !f->core[0].en)
WHEN(waiting, f->core[0].wait)
WHEN(quiet, !f->raw && !f->mode)
WHEN(active, f->core[0].en && !f->core[0].sleep && f->now)
WHEN(stalled, f->core[0].left && f->now)
WHEN(always, f != NULL)

/* UNCHECKED: accepted by the state function. */
static const PartBad bad[] = {
	{"C01", "cores.waiting", 1, off}, {"C01", "cores.pending_stalls", 1, waiting},
	{"C02", "intc.servicing", 1, quiet}, {"C03", "cores.next", 0, active}, {"C04", "cores.next", 0, stalled},
	{"C05", "cores.control", 0x8001, always}, {"C05", "intc.control", 1, always}, {"C05", "intc.level[0]", 0x200, always},
	{"C05", "cores.constants[24]", 1, always}, {"C05", "cores.registers[31]", 1, always},
	{"worked out", "cores.wait_mask", 0, waiting}
};

#define NO_HARM "no harm: only the known bits are used. It could go"
static const PartNeedless needless[] = {
	{"limit intc.hosts", NO_HARM}, {"limit intc.control", NO_HARM}, {"limit intc.global", NO_HARM},
	{"limit intc.level", NO_HARM}, {"limit intc.global_level", NO_HARM},
	{"limit cores.pending_stalls", "no harm: the clocks are added in one step. It refuses what no instruction gives"}
};

static const PartEvent tick = {TICK, 0, 0};
/* Small programs. The base registers survive the arithmetic and the loads. */
enum { WORDS = 24 };
static const uint32 addresses[] = {
	0, 1, 0x1ff, 0x200, 0x2000, 0x2001, 0x21fe, 0x2200, 0x4000, 0x4020, 0x4200, 0x4900,
	0x5110, 0x7004, 0x7400, 0x7808, 0x7c00, 0x8000, 0xc000, 0xffff, 0x10001, 0x10004,
	BASE, BASE + 0x4200, BASE + 0x4800, BASE + 0x7400, BASE + 0x8000, SERIAL, SERIAL + 4,
	SERIAL + 8, SERIAL + 0x2fff, 0xde000000, UINT32_MAX
};

static uint32 program(PartRandom *random, unsigned pc)
{
	static const uint32 invalid[] = {0xa0000000, 0x30000000, 0x28e4e5e6, 0x28e40505, 0xf100031f};
	static const unsigned lengths[] = {0, 1, 2, 3, 3, 3, 7, 15, 31, 123, 124, 125, 126, 127};
	static const unsigned tables[] = {0, 3, 4, 24, 25, 28, 29, 30, 31};
	unsigned k = part_random(random, 100), d = part_random(random, 256), a = part_random(random, 256);
	unsigned y = part_random(random, 256), lit = part_random(random, 2) << 24;
	unsigned target = part_random(random, WORDS);
	if (pc == WORDS - 1) {
		return JUMP(0);
	}
	if (k < 23) {
		return lit | ALU(part_random(random, 16), d, a, y);
	}
	if (k < 29) {
		return LI(d, part_random(random, 65536));
	}
	if (k < 34) {
		return lit | ALU(LMBD, d, a, y);
	}
	if (k < 42) {
		unsigned j = 0xe0 | part_random(random, 32);
		return 0x28000000 | lit | y << 16 | j << 8 | j;
	}
	if (k < 48) {
		return BR(0x40000000U | lit, part_random(random, 8), a, y, (int)target - (int)pc);
	}
	if (k < 54) {
		return BR(0xc0000000U | lit, part_random(random, 4), a, y, (int)target - (int)pc);
	}
	if (k < 60) {
		return QBBC(0xff, 30 + (y & 1));
	}
	if (k < 65) {
		return JUMP(target) | (y & 1 ? 0x02000000U | d : 0);
	}
	if (k < 69) {
		return SLEEP & ~(y & 1 ? 0x800000U : 0);
	}
	if (k < 75) {
		return LI(31, 32 + (y & 31));
	}
	if (k < 95) {
		unsigned base = k < 85 ? 8 + part_random(random, 16) : PART_PICK(random, tables);
		uint32 top = (k < 85 ? 0xe1000000U : 0x81000000U) | (y & 1) << 28;
		unsigned len = PART_PICK(random, lengths);
		return BURST_WORD(top, part_random(random, 31) | (a & 96), base, y & 3, len);
	}
	return k < 97 ? STOP : PART_PICK(random, invalid);
}

static PartEvent write_to(unsigned r, uint32 v) { return (PartEvent){WRITE, r, v}; }
static PartEvent read_at(unsigned r) { return (PartEvent){READ, r, 0}; }

/* A sweep of the debug and map words. Each lane gets a different value. */
static PartEvent sweep(PartRandom *random, unsigned j)
{
	unsigned r;
	if (j < 62) {
		r = (j < 31 ? D : D1) + 4 * (j % 31);
	} else if (j < 81) {
		r = I + (j < 78 ? 0x400 + (j - 62) * 4 : 0x800 + (j - 78) * 4);
	} else if (j < 91) {
		return write_to(I + 0x1100 + (j - 81) * 4, 1 + part_random(random, 8));
	} else {
		r = (j < 94 ? U : U1) + 0x20 + 4 * ((j - 91) % 3 + ((j - 91) % 3 != 0));
	}
	uint32 v = part_random(random, UINT32_MAX) | 0x01010101;
	return write_to(r, v);
}

/* The random starts put the two processors in contact. The operands and the
 * clocks of the accesses vary. A read can catch the processors between
 * instructions even if the next tick is still far away. */
static const PartEvent contact[] = {
	{WRITE, I + 0x400, 0x050306}, {WRITE, I + 0x800, 0x02000000}, {WRITE, I + 0x804, 0x020302},
	{WRITE, I + 0x200, 15}, {WRITE, I + 0x300, 15}, {WRITE, I + 0x1500, 12}, {WRITE, I + 0x10, 1},
	{READ, I + 0x80, 0}, {WRITE, I + 4, 4}, {READ, I + 0x908, 0}, {WRITE, I + 0x2c, 1},
	{WRITE, I + 0x24, 1}, {WRITE, I + 4, 8}, {READ, I + 0x908, 0}, {WRITE, I + 0x1c, 0x80000002}, {READ, I + 0x1c, 0},
	{WRITE, I + 0x280, 15}, {WRITE, I + 4, 0}, {WRITE, I + 0x38, 2}, {WRITE, I + 0x38, 3},
	{WRITE, I + 0x43c, 0x09000000}, {WRITE, I + 0x808, 0xab010900}, {WRITE, I + 0x34, 9},
	{WRITE, I + 0x204, 0x80000000}, {WRITE, I + 0x304, 0x80000000}, {READ, I + 0x924, 0},
	{WRITE, I + 0x384, 0x80000000}, {WRITE, I + 0x284, 0x80000000},
	{WRITE, I + 0x800, 0x100}, {WRITE, I + 0x420, 1}, {WRITE, I + 0x28, 31}, {WRITE, I + 0x28, 32},
	{WRITE, I + 0x1500, 3}, {EDGE, 1, 1}, {READ, I + 0x200, 0}, {WRITE, I + 0x24, 31},
	{WRITE, I + 0xd80, 0x80000000}, {READ, I + 0xd80, 0}, {WRITE, I + 0x24, 31}, {WRITE, I + 0xd00, 0x7fffffff}, {READ, I + 0xd00, 0},
	{EDGE, 1, 0}, {READ, I + 0x200, 0}, {WRITE, I + 0x20, 31}, {READ, D + 124, 0}, {READ, D1 + 124, 0},
	{WRITE, P, MOV(0xe1, 0xff)}, {WRITE, P + 4, QBBC(0xff, 31)}, {WRITE, P + 8, STOP},
	{WRITE, P1, MOV(0xe1, 0xff)}, {WRITE, P1 + 4, MOV(0xe2, 0xff)}, {WRITE, P1 + 8, MOV(0xe3, 0xff)}, {WRITE, P1 + 12, LI(31, 32)}, {WRITE, P1 + 16, STOP},
	{WRITE, U, 11}, {READ, U + 12, 0}, {WRITE, U1, 11}, {READ, U1 + 12, 0}, {READ, D1 + 4, 0},
	{WRITE, I + 0x24, 32}, {WRITE, I + 0x24, 31}, {WRITE, I + 0xd00, UINT32_MAX},
	{WRITE, U, 0}, {WRITE, U1, 0}, {WRITE, P, SLEEP}, {WRITE, P + 4, STOP}, {WRITE, U + 8, 0x40000000},
	{WRITE, U, 11}, {READ, U, 0}, {WRITE, I + 0x20, 31}, {READ, U, 0},
	{SERIAL_READ, 8, 0}, {SERIAL_WRITE, 4, 0}, {SEND, 9, 0}, {SERIAL_READ, 0, 0}
};

static const PartEvent fetches[] = {
	{RESET, 0, 0}, {WRITE, U, 0x70000}, {WRITE, P + 28, 0x230014c2}, {WRITE, P + 80, 0x20c20000},
	{WRITE, P + 32, STOP}, {WRITE, U, 0x10b}, {READ, U + 4, 0}, {WRITE, U, 0},
	{WRITE, D + 4, UINT32_MAX}, {WRITE, P, IMM(ADD, 0xe2, 0xe1, 1)}, {WRITE, P + 4, IMM(ADC, 0xe2, 0xe0, 0)},
	{WRITE, U, 0x10b}, {READ, D + 8, 0}, {WRITE, U, 0x10b}, {READ, D + 8, 0}, {READ, D + 8, 0},
	{WRITE, U, 0}, {WRITE, D + 12, 0x33441122}, {WRITE, D + 16, 0x55667788}, {WRITE, D + 20, 0x0202030c},
	{WRITE, P, 0x28c3e5e5}, {WRITE, P + 4, STOP}, {WRITE, U, 11}, {READ, U + 4, 0}, {READ, U + 12, 0},
	{WRITE, U, 0}, {WRITE, P, LB(2, 1, 0, 31)}, {WRITE, D + 4, 0x10001}, {COUNTERS, 0xfffffffd, 4},
	{WRITE, U, 11}, {READ, U + 12, 0}, {COUNTERS, 0xfffffffe, 4}, {READ, U + 16, 0}, {WRITE, U, 9}, {READ, U + 16, 0}, {WRITE, U + 12, 0}, {WRITE, U, 11}, {READ, U + 12, 0},
	{WRITE, U, 0}, {WRITE, P, LC(2, 3, 0, 8)}, {WRITE, U + 0x20, 9}, {WRITE, U + 0x2c, 0x40000001},
	{WRITE, U, 0x10b}, {READ, U, 0}, {READ, D + 8, 0},
	{WRITE, U, 0}, {WRITE, U1, 0}, {WRITE, 0x2000, 1}, {WRITE, D + 4, 0x12345678},
	{WRITE, P, SC(1, 3, 0, 32)}, {WRITE, P + 4, STOP}, {WRITE, P1, LC(2, 4, 0, 32)}, {WRITE, P1 + 4, STOP},
	{WRITE, U, 11}, {WRITE, U1, 11}, {READ, U1 + 12, 0}, {READ, D1 + 8, 0},
	{WRITE, U, 0}, {WRITE, D + 4, BASE}, {WRITE, P, LB(2, 1, 0, 4)}, {WRITE, P + 4, SB(2, 1, 4, 4)},
	{WRITE, P + 8, SC(2, 0, 0x20, 4)}, {WRITE, P + 12, LC(2, 0, 0, 4)}, {WRITE, P + 16, IMM(MIN, 0xe2, 0xe1, 5)}, {WRITE, P + 20, IMM(SET, 0xe2, 0xe1, 5)},
	{WRITE, P + 24, IMM(LSL, 0xe2, 0xe2, 3)}, {WRITE, P + 28, IMM(SUB, 0xe2, 0xe2, 1)}, {WRITE, P + 32, 0xa0000000}, {WRITE, U, 11}, {READ, U + 12, 0}, {READ, D + 8, 0},
	{WRITE, U, 0}, {WRITE, P, QBBC(0xff, 30)}, {WRITE, P + 4, STOP}, {WRITE, U, 11}, {READ, U, 0},
	{READ, U + 12, 0}, {WRITE, I + 0x28, 1}, {WRITE, I + 0x34, 0}, {WRITE, I + 0x10, 1}, {WRITE, I + 0x20, 1},
	{READ, U, 0}, {READ, U + 4, 0}, {READ, U + 12, 0}, {WRITE, U, 0}, {WRITE, I + 0x24, 1}, {WRITE, I + 0x800, 2}, {WRITE, I + 0x34, 2},
	{WRITE, P, IMM(ADD, 0xe1, 0xe1, 1)}, {WRITE, P + 4, LI(31, 32)}, {WRITE, P + 8, JUMP(2)}, {WRITE, I + 0x28, 32}, {WRITE, U, 11}, {TIME, 0, 0},
	{READ, U, 0}, {READ, I + 0x204, 0}, {TIME, 0, 0}, {WRITE, U, 0}
};

/* Stop for a look while an instruction is still under way. */
static PartEvent next_event(const F *f, PartEvent e)
{
	const Core *c = &f->core[0];
	if (e.op == TIME && c->en && f->tick_at <= f->now) {
		return tick;
	}
	if (e.op == READ && e.a == U + 4 && c->en && !c->cycles) {
		return (PartEvent){POLL, U + 4, 0};
	}
	if (e.op == READ && e.a == U + 12 && c->en && c->pc == 0 && !c->sleep && !c->wait) {
		return (PartEvent){POLL, U + 12, 0};
	}
	if (e.op == READ && e.a == U && c->en && !c->sleep && !c->wait && !c->cycles) {
		return (PartEvent){POLL, U, 0};
	}
	if (e.op == READ && e.a == D + 8 && c->en && c->pc && f->code[0][0] == LB(2, 1, 0, 4)) {
		return (PartEvent){POLL, U + 12, 0};
	}
	return e;
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned intc[] = {0, 4, 0x10, 0x1c, 0x20, 0x24, 0x28, 0x2c, 0x34, 0x38, 0x80,
		0x200, 0x204, 0x280, 0x284, 0x300, 0x304, 0x380, 0x384, 0x400, 0x420, 0x800, 0x808,
		0x900, 0x904, 0x908, 0xd00, 0xd04, 0xd80, 0xd84, 0x1100, 0x1104, 0x1500};
	static const unsigned ctl_values[] = {0, 1, 3, 9, 11, 11, 11, 15, 0x10b, 0x10b, 0x10a, 0xa};
	static const unsigned regs[] = {0, 4, 8, 12, 16, 0x20, 0x28, 0x2c, 0x400, 0x47c, 0x480, 0x4e0};
	const F *f = context;
	unsigned n = f->sequence, i = part_random(random, 2), k = part_random(random, 100);
	unsigned u = i ? U1 : U, p = i ? P1 : P, d = i ? D1 : D;
	uint32 v = part_random(random, UINT32_MAX);
	const Core *c = &f->core[i];
	if (!f->linked) {
		return (PartEvent){LINK, 0, 0};
	}
	if (f->config == 0) {
		n--;
	}
	if (f->config == 0 && n < 5) {
		static const PartEvent sleep[] = {{WRITE, P, SLEEP}, {WRITE, U + 8, 0x40000000}, {WRITE, U, 11},
			{READ, U, 0}, {WRITE, U, 13}};
		if (n == 3 && !f->core[0].sleep) {
			return (PartEvent){POLL, U, 0};
		}
		return sleep[n];
	}
	if (f->config == 0) {
		n -= 5;
	}
	if (f->config == 0 && n < 194) {
		unsigned j = n / 2;
		PartEvent e = sweep(random, j);
		return n & 1 ? read_at((unsigned)e.a) : e;
	}
	if (f->config == 0 && n == 194) {
		return write_to(U, 0);
	}
	if (f->config == 0) {
		n -= 195;
	}
	if (f->config == 1 && n < PART_COUNT(contact)) {
		return next_event(f, contact[n]);
	}
	if (f->config == 1) {
		n -= PART_COUNT(contact);
		if (n < PART_COUNT(fetches)) {
			return next_event(f, fetches[n]);
		}
		n -= PART_COUNT(fetches);
	}
	if (n < 48) {
		unsigned pc = n % WORDS;
		return write_to((n < WORDS ? P : P1) + 4 * pc, program(random, pc));
	}
	if (n < 80) {
		unsigned j = (n - 48) % 16;
		return write_to((n < 64 ? D : D1) + 4 * (8 + j), addresses[(j + 16 * f->config) % PART_COUNT(addresses)]);
	}
	if (n < 88) {
		static const unsigned setup[] = {I + 0x10, I + 0x1500, I + 0x300, I + 0x304, U + 8, U1 + 8, U, U1};
		static const uint32 values[] = {1, 1023, UINT32_MAX, UINT32_MAX, 0xc0000000, 0xc0000000, 11, 11};
		return write_to(setup[n - 80], values[n - 80]);
	}
	if (k < 12) {
		return tick;
	}
	if (k < 20) {
		return read_at(u + PART_PICK(random, regs));
	}
	if (k < 28) {
		return write_to(u, PART_PICK(random, ctl_values));
	}
	if (k < 32) {
		return write_to(u + 8, (v & 3) << 30);
	}
	if (k < 35) {
		return write_to(u + 12, 0);
	}
	if (k < 41 || (!c->en && k < 54)) {
		unsigned pc = part_random(random, WORDS);
		return write_to(p + 4 * pc, program(random, pc));
	}
	if (k < 54) {
		return write_to(d + 4 * part_random(random, 32), PART_PICK(random, addresses));
	}
	if (k < 73) {
		unsigned r = PART_PICK(random, intc);
		if (r == 4) {
			v = (v & 3) << 2;
		} else if (r < 0x80) {
			v &= 63;
		} else if (r >= 0x400 && r < 0x900) {
			v &= 0x07070707;
		}
		return (PartEvent){k & 1 ? READ : WRITE, I + r, v};
	}
	if (k < 76) {
		return (PartEvent){WRITE_BYTE, I + PART_PICK(random, intc) + (v & 3), v >> 8};
	}
	if (k < 80) {
		return (PartEvent){EDGE, 1 + (v & 15), (v >> 4) & 1};
	}
	if (k < 84) {
		return (PartEvent){SERIAL_WRITE, 4, v & 7};
	}
	if (k < 88) {
		return (PartEvent){SERIAL_READ, 8, 0};
	}
	if (k < 91) {
		return (PartEvent){SEND, v & 255, 0};
	}
	if (k < 96) {
		return (PartEvent){k & 1 ? READ_HALF : WRITE_BYTE, (i << 13) | (v & 511), v};
	}
	if (k < 98) {
		return (PartEvent){BAD_SIZE, v & 65535, 0};
	}
	return (PartEvent){RESET, 0, 0};
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 1, 2, 2, 2, 3, 3, 4, 6};
	static const char *const each[] = {"cores.registers", "cores.constants", "intc.channel", "intc.host", "intc.level", NULL};
	static const char *const checks[] = {
		"cores.constants[0]", "cores.constants[1]", "cores.constants[2]", "cores.constants[3]",
		"cores.constants[4]", "cores.constants[5]", "cores.constants[6]", "cores.constants[7]",
		"cores.constants[8]", "cores.constants[9]", "cores.constants[10]", "cores.constants[11]",
		"cores.constants[12]", "cores.constants[13]", "cores.constants[14]", "cores.constants[15]",
		"cores.constants[16]", "cores.constants[17]", "cores.constants[18]", "cores.constants[19]",
		"cores.constants[20]", "cores.constants[21]", "cores.constants[22]", "cores.constants[23]",
		"cores.constants[26]", "cores.constants[27]",
		"cores.constants[32]", "cores.constants[33]", "cores.constants[34]", "cores.constants[35]",
		"cores.constants[36]", "cores.constants[37]", "cores.constants[38]", "cores.constants[39]",
		"cores.constants[40]", "cores.constants[41]", "cores.constants[42]", "cores.constants[43]",
		"cores.constants[44]", "cores.constants[45]", "cores.constants[46]", "cores.constants[47]",
		"cores.constants[48]", "cores.constants[49]", "cores.constants[50]", "cores.constants[51]",
		"cores.constants[52]", "cores.constants[53]", "cores.constants[54]", "cores.constants[55]",
		"cores.constants[58]", "cores.constants[59]", NULL
	};
	PartCheck check = {
		.name = "am1808-pruss", .state = model->state, .configs = 3, .open = open_world, .close = close_world,
		.instance = instance, .model = apply, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = tick, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad),
		.each = each, .needless = needless, .needless_count = PART_COUNT(needless), .checks = checks, .runs = 2, .steps = 340, .broken = 200
	};
	messages = tmpfile();
	errors = dup(fileno(stderr));
	if (!messages || errors < 0) {
		return EXIT_FAILURE;
	}
	int result = part_check_main(&check, argc, argv);
	fclose(messages);
	close(errors);
	return result;
}
