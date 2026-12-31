/* The xHCI host and its DWC3 wrapper. See docs/design/state/xhci.md.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "usb_device.h"

#include <stdlib.h>
#include <string.h>

#define LINES(X) X(Z01) X(Z02) X(A01) X(A02) X(R01) X(R02) X(R03) X(R04) X(R05) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) X(W09) X(W10) \
	X(P01) X(P02) X(P03) X(P04) X(P05) X(P06) X(P07) \
	X(I01) X(I02) X(I03) X(I04) X(I05) X(I06) X(E01) X(E02) X(D01) X(D02) X(D03) X(D04) \
	X(K01) X(K02) X(K03) X(K04) X(K05) X(K06) X(K07) X(K08) X(K09) X(K10) X(K11) X(K12) \
	X(K13) X(K14) X(K15) X(K16) X(K17) X(K18) \
	X(T01) X(T02) X(T03) X(T04) X(T05) X(T06) X(T07) X(T08) X(T09) X(T10) X(T11) X(T12) \
	X(T13) X(T14) X(T15) X(U01) X(G01) X(G02) X(G03)
PART_LINES(LINES);

/* The device has its own line numbers in the BCM2835 specification. */
#undef L
#define L(id) ((void)0)
enum { NOTHING = 16, STALLED = 8 };
#include "usb_input_formula.h"
#undef L
#define L(id) part_line(LINE_##id)

enum { GENERIC, DWC3, EMPTY, PARTIAL, CONFIG_COUNT };
enum { READ, WRITE, PUT, KEY, POINTER, TICK, RESET, CHECK_BYTES };
enum { BASE = 0x100000, IRQ = 9, MEM = 0x10000, SLOTS = 8, ENDS = 31, PORTS = 8 };
enum { CMD = 0x20, STS = 0x24, CR = 0x38, DC = 0x50, CONFIG = 0x58, PORT = 0x420,
	INDEX = 0x500, IMAN = 0x520, ES = 0x528, TABLE = 0x530, DEQ = 0x538, DB = 0x600,
	GLOBAL = 0xc100, LIMIT = 0xd000 };
enum { NORMAL = 1, SETUP, DATA, STATUS, LINK = 6, EVENT_DATA, NOP, ENABLE = 9, DISABLE, ADDRESS,
	CONFIGURE, EVALUATE, RESET_EP, STOP_EP, SET_PTR, RESET_DEVICE, NOOP = 23 };
enum { CYCLE = 1, TOGGLE = 2, SHORT = 4, CHAIN = 16, IOC = 32, INLINE = 64, BLOCK = 512, IN = 65536 };
enum { CHANGES = 0xfe0000, RESET_PORT = 0x200000, LEN = 0x1ffff, MAX_PACKET = 1024 };
enum { FREE, ENABLED, DEFAULT, ADDRESSED, CONFIGURED };
enum { NONE, RUNNING, HALTED, STOPPED, ERROR };
enum { OUT_DATA = 1, IN_DATA = 2 };

static unsigned usb2(unsigned config) { return config == DWC3 ? 2 : 1; }
static unsigned usb3(unsigned config) { return config == DWC3 ? 6 : 0; }
static unsigned ports(unsigned config) { return usb2(config) + usb3(config); }
static uint64 rate(unsigned config) { return config == PARTIAL ? 1000003 : 1000000; }

static const AthrillDeviceModelOps *model(unsigned config)
{
	return config == DWC3 ? &athrill_device_dwc3_model : &athrill_device_xhci_model;
}

static uint64 number(const uint8 *p, unsigned size)
{
	uint64 value = 0;
	for (unsigned i = 0; i < size; i++) {
		value |= (uint64)p[i] << (8 * i);
	}
	return value;
}

static void encode(uint8 *p, uint64 value, unsigned size)
{
	for (unsigned i = 0; i < size; i++) {
		p[i] = (uint8)(value >> (8 * i));
	}
}

static std_bool fits(uint64 at, unsigned size)
{
	return at <= MEM && size <= MEM - at;
}

/* Compare every byte that changes, including its address and order. The
 * initial RAM and the guest's own writes are identical on all three sides. */
static void store(uint8 *ram, uint64 at, const void *data, unsigned size)
{
	memcpy(ram + at, data, size);
	part_output('a', at);
	part_output('n', size);
	for (unsigned i = 0; i < size; i += 8) {
		part_output('d', number(ram + at + i, size - i < 8 ? size - i : 8));
	}
}

static uint64 guest(uint8 *ram, const PartEvent *e)
{
	if (!fits(e->a, 8)) {
		part_fail("guest address outside RAM");
	}
	if (e->op == PUT) {
		encode(ram + e->a, e->b, 8);
		return 0;
	}
	return number(ram + e->a, 8);
}

typedef struct {
	unsigned config;
	uint64 clock;
	void *host;
	AthrillDeviceNode node;
	const AthrillDeviceInputOps *input;
	void *device;
	uint8 ram[MEM];
} World;

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	const World *w = context;
	*data = "";
	*size = 0;
	if (!strcmp(name, "athrill,usb-input")) {
		return w->config == EMPTY ? -1 : 0;
	}
	if (w->config == DWC3 && (!strcmp(name, "athrill,usb2-ports") || !strcmp(name, "athrill,usb3-ports"))) {
		*size = 4;
		return 0;
	}
	return -1;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	const World *w = context;
	*value = !strcmp(name, "athrill,usb2-ports") ? usb2(w->config) : usb3(w->config);
	return index ? -1 : 0;
}

static sint32 get_reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	(void)context;
	*base = BASE;
	*size = MEM;
	return index ? -1 : 0;
}

static uint64 frequency(void *context) { return rate(((World *)context)->config); }
static uint64 now(void *context) { part_touch(); return ((World *)context)->clock; }
static void request_tick(void *context) { (void)context; part_wake(); }

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	line->value = IRQ;
	return name || index ? -1 : 0;
}

static sint32 set_irq(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	part_output(line.value == IRQ ? 'i' : 'x', level);
	return 0;
}

static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	part_touch();
	if (!fits(address, size)) {
		return -1;
	}
	memcpy(data, ((World *)context)->ram + address, size);
	return 0;
}

static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	if (!fits(address, size)) {
		return -1;
	}
	store(((World *)context)->ram, address, data, size);
	return 0;
}

/* S02. A device that has 8 bytes in even milliseconds and the 4 after them in odd ones.
 * So 12 bytes always stop half way, and nothing but the clock is needed across a restore. */
static sint32 (*control_in)(UsbDevice *, uint8, uint8 *, uint32, uint64);

static sint32 intermittent(UsbDevice *device, uint8 endpoint, uint8 *data, uint32 size, uint64 ms)
{
	if (!endpoint) {
		return control_in(device, endpoint, data, size, ms);
	}
	if (endpoint != 1 || (size != 8 && size != 4)) {
		return USB_STALL;
	}
	if ((ms & 1) != (size == 4)) {
		return USB_NAK;
	}
	memset(data, (uint8)ms, size);
	return (sint32)size;
}

static sint32 provide(void *context, const AthrillDeviceInputOps *ops, void *of)
{
	World *w = context;
	w->input = ops;
	w->device = of;
	if (w->config == PARTIAL) {
		UsbDevice *device = of;
		control_in = device->in;
		device->in = intermittent;
	}
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_frequency_hz = frequency, .time_now = now, .irq_set = set_irq,
		.memory_read = memory_read, .memory_write = memory_write
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .request_tick = request_tick,
		.input_provide = provide
	};
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_property = property, .get_u32 = cell, .get_reg = get_reg
	};
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (!w) {
		part_fail("no memory");
	}
	w->config = config;
	w->node = (AthrillDeviceNode){ .path = "/usb", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	const AthrillDeviceModelOps *ops = model(config);
	if (ops->create(&create, &w->host) || ops->connect(w->host, &connect) || ops->reset(w->host)) {
		part_fail("cannot make the host");
	}
	return w;
}

static void close_world(void *context)
{
	World *w = context;
	model(w->config)->destroy(w->host);
	free(w);
}

static void carry(void *from, void *to)
{
	memcpy(((World *)to)->ram, ((World *)from)->ram, MEM);
}

/* The two models have different state functions. */
static void *instance(void *context) { return context; }

static void fields(void *context, const AthrillStateIo *io)
{
	World *w = context;
	model(w->config)->state->fields(w->host, io);
}

static uint64 call(void *context, const PartEvent *e, uint64 clock)
{
	World *w = context;
	const AthrillDeviceModelOps *ops = model(w->config);
	uint32 size = (uint32)(e->a >> 32);
	uint64 address = BASE + (uint32)e->a;
	uint64 value = 0;
	w->clock = clock;
	switch (e->op) {
	case READ:
		return ops->mmio->read(w->host, address, size, &value) ? UINT64_MAX : value;
	case WRITE:
		return (uint64)(int64_t)ops->mmio->write(w->host, address, size, e->b);
	case PUT:
	case CHECK_BYTES:
		return guest(w->ram, e);
	case KEY:
		if (w->input) {
			w->input->key(w->device, (uint8)e->a, e->b != 0);
		}
		return 0;
	case POINTER:
		if (w->input) {
			w->input->pointer(w->device, (sint32)e->a, (sint32)(e->a >> 32), (uint8)e->b, (sint32)(e->b >> 8));
		}
		return 0;
	case TICK: {
		AthrillDeviceTickResult result = {0};
		if (ops->tick(w->host, clock, &result) || !result.can_skip || result.contract != ATHRILL_DEVICE_TICK_DEADLINE) {
			part_fail("a wrong tick");
		}
		return result.next_event_interval;
	}
	default:
		return (uint64)(int64_t)ops->reset(w->host);
	}
}

typedef struct {
	uint32 changes, pm, hlpm;
	unsigned wake, link;
	std_bool on, owed;
} Port;

typedef struct {
	unsigned state, type, mps, interval, dir, skip;
	uint32 done, sum, left;
	uint64 trb, next;
	std_bool cycle, rung;
} End;

typedef struct {
	unsigned state, port, address;
	End ep[ENDS];
} Slot;

typedef struct {
	unsigned seg, at;
	std_bool pcs;
} Cursor;

typedef struct {
	uint32 cmd, sts, notify, config, imod, ersz;
	uint64 dcbaa, cr, mf0, start, erst, erdp;
	std_bool cr_cycle, cr_runs, cr_rung, ip, ie, ehb;
	Cursor event;
	Port port[PORTS];
	Slot slot[SLOTS];
} Controller;

typedef struct {
	unsigned config, told;
	uint64 clock, frame;
	std_bool line;
	Controller x;
	Keys keys;
	uint32 global[(LIMIT - GLOBAL) / 4];
	uint8 ram[MEM];
} F;

static std_bool present(const F *f, unsigned p)
{
	return p == 1 && f->config != EMPTY;
}

static std_bool running(const F *f) { return (f->x.cmd & 1) != 0; }

static uint64 frame_at(const F *f, uint64 clock)
{
	uint64 hz = rate(f->config);
	return clock / hz * 8000 + clock % hz * 8000 / hz;
}

static uint64 index_at(const F *f)
{
	return f->x.mf0 + (running(f) ? f->frame - frame_at(f, f->x.start) : 0);
}

static void level(F *f)
{
	L(I03);
	std_bool high = f->x.ip && f->x.ie && (f->x.cmd & 4);
	if (high != f->line) {
		f->line = high;
		part_output('i', high);
	}
}

static void reset_host(F *f)
{
	L(Z01);
	f->x = (Controller){ .imod = 4000 };
	for (unsigned i = 0; i < ports(f->config); i++) {
		Port *p = &f->x.port[i];
		p->link = present(f, i + 1) ? 7 : 5;
		p->changes = present(f, i + 1) ? 0x20000 : 0;
	}
}

static void reset_all(F *f)
{
	L(Z02);
	reset_host(f);
	memset(f->global, 0, sizeof(f->global));
	reset_keys(&f->keys);
	level(f);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	reset_all(f);
}

static void halt(F *f)
{
	L(W02);
	f->x.mf0 = index_at(f);
	f->x.cmd &= ~1U;
	f->x.cr_runs = FALSE;
}

static void fail_memory(F *f)
{
	L(E01);
	f->x.sts |= 4;
	f->told |= 4;
	halt(f);
}

static void no_end(F *f)
{
	L(E02);
	f->x.sts |= 0x1000;
	f->told |= 32;
	halt(f);
}

static uint8 *memory(F *f, uint64 at, unsigned size)
{
	if (fits(at, size)) {
		return f->ram + at;
	}
	fail_memory(f);
	return NULL;
}

typedef struct {
	uint64 value;
	uint32 status, bits;
} Entry;

static unsigned kind(Entry t) { return t.bits >> 10 & 63; }
static unsigned length(Entry t) { return t.status & LEN; }

static std_bool fetch(F *f, uint64 at, Entry *t)
{
	const uint8 *data = memory(f, at, 16);
	if (!data) {
		return FALSE;
	}
	t->value = number(data, 8);
	t->status = (uint32)number(data + 8, 4);
	t->bits = (uint32)number(data + 12, 4);
	return TRUE;
}

/* I04 looks ahead without changing the producer's position. */
static uint64 event_place(F *f, Cursor *c, unsigned ahead)
{
	while (f->x.ersz) {
		Entry segment;
		if (!fetch(f, f->x.erst + 16 * c->seg, &segment)) {
			return UINT64_MAX;
		}
		unsigned count = segment.status & 65535;
		if (count < 16 || c->at >= count) {
			L(I05);
			fail_memory(f);
			return UINT64_MAX;
		}
		if (c->at + ahead < count) {
			c->at += ahead;
			return (segment.value & ~63ULL) + 16 * c->at;
		}
		ahead -= count - c->at;
		c->at = 0;
		if (++c->seg == f->x.ersz) {
			c->seg = 0;
			c->pcs = !c->pcs;
		}
	}
	return UINT64_MAX;
}

static std_bool room(F *f, unsigned count)
{
	L(I04);
	Cursor c = f->x.event;
	for (unsigned i = 0; i < count; i++) {
		uint64 next = event_place(f, &c, 1);
		if (next == UINT64_MAX || next == f->x.erdp) {
			return FALSE;
		}
	}
	return TRUE;
}

static void signal_event(F *f)
{
	f->x.ip = f->x.ehb = TRUE;
	f->x.sts |= 8;
}

static void publish(F *f, uint64 value, unsigned code, unsigned left, uint32 flags, std_bool blocked)
{
	L(I01);
	Cursor *c = &f->x.event;
	uint64 at = event_place(f, c, 0);
	if (at == UINT64_MAX || !memory(f, at, 16)) {
		return;
	}
	uint8 data[16];
	encode(data, value, 8);
	encode(data + 8, (code << 24) | left, 4);
	encode(data + 12, flags | c->pcs, 4);
	store(f->ram, at, data, 16);
	unsigned size = (unsigned)number(f->ram + f->x.erst + 16 * c->seg + 8, 2);
	if (++c->at == size) {
		c->at = 0;
		if (++c->seg == f->x.ersz) {
			c->seg = 0;
			c->pcs = !c->pcs;
		}
	}
	if (!blocked && !f->x.ehb) {
		L(I02);
		signal_event(f);
	}
}

static void completion(F *f, uint64 at, unsigned code, unsigned s)
{
	publish(f, at, code, 0, 33 << 10 | s << 24, FALSE);
}

static void transfer_event(F *f, unsigned s, unsigned d, Entry t, unsigned code, unsigned left)
{
	End *ep = &f->x.slot[s - 1].ep[d - 1];
	uint32 flags = 32 << 10 | d << 16 | s << 24;
	uint64 value = ep->trb;
	if (kind(t) == EVENT_DATA) {
		flags |= 4;
		value = t.value;
		left = ep->sum;
	}
	std_bool quiet = (t.bits & BLOCK) && (kind(t) == NORMAL || kind(t) == EVENT_DATA) && (code == 1 || code == 13);
	publish(f, value, code, left, flags, quiet);
}

static std_bool carries(const F *f, unsigned p)
{
	L(P07);
	return present(f, p) && f->x.port[0].on && f->x.port[0].link != 3;
}

static void work(F *f);

static void port_write(F *f, unsigned p, uint32 v)
{
	L(P01);
	Port *port = &f->x.port[p - 1];
	port->changes &= ~v;
	if (!port->changes) {
		port->owed = FALSE;
	}
	port->wake = v >> 25 & 7;
	if (port->on && (v & 2)) {
		L(P02);
		port->on = FALSE;
		port->link = 7;
	}
	uint32 change = 0;
	std_bool warm = p > usb2(f->config) && v >> 31;
	if (warm || (v & 16)) {
		L(P03);
		L(P05);
		change = RESET_PORT;
		if (present(f, p)) {
			reset_keys(&f->keys);
			port->on = TRUE;
			port->link = 0;
		} else if (warm) {
			change |= 0x80000;
		}
	}
	if (port->on && (v & 0x10000)) {
		L(P04);
		unsigned link = v >> 5 & 15;
		if (!link) {
			if (port->link == 3 || port->link == 15) {
				change |= 0x400000;
			}
			port->link = 0;
		} else if (link == 3 || (link == 15 && p <= usb2(f->config) && port->link == 3)) {
			port->link = link;
		}
	}
	if (change) {
		L(P06);
		f->x.sts |= 16;
		if (!port->changes) {
			port->owed = TRUE;
		}
		port->changes |= change;
	}
	if (port->owed) {
		work(f);
	}
}

/* Commands. Work on copies of the first half of each context. */
typedef struct {
	F *f;
	Slot *slot;
	unsigned s, d;
	uint64 input, output;
	uint32 add, drop;
	Entry trb;
} Command;

static uint64 context_at(F *f, unsigned s)
{
	const uint8 *p = memory(f, f->x.dcbaa + 8 * s, 8);
	return p ? number(p, 8) & ~63ULL : 0;
}

static uint8 *input(const Command *c, unsigned d)
{
	return memory(c->f, c->input + 64 * (d + 1), 32);
}

static uint8 *output(const Command *c, unsigned d)
{
	return memory(c->f, c->output + 64 * d, 32);
}

static void save_slot(const Command *c, uint8 *data)
{
	const Slot *slot = c->slot;
	unsigned state = slot->state ? slot->state - 1 : 0;
	data[12] = (uint8)slot->address;
	data[15] = (uint8)((data[15] & 7) | state << 3);
	store(c->f->ram, c->output, data, 32);
}

static void set_state(F *f, uint64 base, unsigned d, End *ep, std_bool pointer)
{
	uint64 at = base + 64 * d;
	uint8 *p = memory(f, at, 4);
	if (!p) {
		return;
	}
	uint8 word[4];
	memcpy(word, p, 4);
	word[0] = (uint8)((word[0] & ~7U) | ep->state);
	store(f->ram, at, word, 4);
	if (pointer && memory(f, at + 8, 8)) {
		uint8 data[8];
		encode(data, ep->trb | ep->cycle, 8);
		store(f->ram, at + 8, data, 8);
	}
}

static void remove_end(const Command *c, unsigned d)
{
	L(K12);
	End *ep = &c->slot->ep[d - 1];
	*ep = (End){0};
	set_state(c->f, c->output, d, ep, FALSE);
}

static void add_end(const Command *c, unsigned d, const uint8 *data)
{
	L(K11);
	End *ep = &c->slot->ep[d - 1];
	uint64 ptr = number(data + 8, 8);
	*ep = (End){ .state = RUNNING, .type = data[4] >> 3 & 7, .mps = (unsigned)number(data + 6, 2),
		.interval = data[2] < 15 ? data[2] : 15, .trb = ptr & ~15ULL, .cycle = ptr & 1 };
	uint8 copy[32];
	memcpy(copy, data, 32);
	copy[0] = (uint8)((copy[0] & ~7U) | 1);
	if (output(c, d)) {
		store(c->f->ram, c->output + 64 * d, copy, 32);
	}
}

static unsigned assign(const Command *c)
{
	L(K04);
	Slot *slot = c->slot;
	F *f = c->f;
	std_bool block = (c->trb.bits & BLOCK) != 0;
	if (slot->state != ENABLED && (slot->state != DEFAULT || block)) {
		return 19;
	}
	if ((c->add & 3) != 3) {
		return 17;
	}
	const uint8 *data = input(c, 0);
	const uint8 *ep = input(c, 1);
	if (!data || !ep) {
		return 17;
	}
	unsigned p = data[6];
	unsigned mps = (unsigned)number(ep + 6, 2);
	if (number(data, 3) & 0xfffff) {
		f->told |= 8;
		return 17;
	}
	if (!p || p > ports(f->config) || (ep[4] >> 3 & 7) != 4 || !mps || mps > MAX_PACKET) {
		return 17;
	}
	if (block) {
		L(K05);
		slot->state = DEFAULT;
		slot->address = 0;
	} else {
		L(K06);
		if (!carries(f, p) || f->keys.address) {
			return 4;
		}
		uint8 request[8] = {0, 5, (uint8)c->s};
		uint8 reply;
		begin_request(&f->keys, request);
		if (gives(&f->keys, 0, &reply, 0, f->frame / 8)) {
			return 4;
		}
		slot->state = ADDRESSED;
		slot->address = c->s;
	}
	L(K07);
	slot->port = p;
	uint8 copy[32];
	memcpy(copy, data, 32);
	add_end(c, 1, ep);
	if (output(c, 0)) {
		save_slot(c, copy);
	}
	return 1;
}

static std_bool valid_end(F *f, const uint8 *data)
{
	unsigned type = data[4] >> 3 & 7;
	unsigned size = (unsigned)number(data + 6, 2);
	std_bool iso = type == 1 || type == 5;
	std_bool streams = (data[1] & 0x7c) != 0;
	if (iso) {
		f->told |= 1;
	}
	if (streams) {
		f->told |= 2;
	}
	return !iso && !streams && type && type != 4 && size && size <= MAX_PACKET;
}

static unsigned configure(const Command *c)
{
	L(K08);
	std_bool drop_all = (c->trb.bits & BLOCK) != 0;
	if (c->slot->state < ADDRESSED) {
		return 19;
	}
	if (!drop_all && ((c->drop & 3) || (c->add & 3) != 1)) {
		return 17;
	}
	const uint8 *old = output(c, 0);
	if (!old) {
		return 17;
	}
	uint8 data[32], ends[ENDS][32];
	memcpy(data, old, 32);
	unsigned count = 1;
	if (!drop_all) {
		L(K09);
		const uint8 *slot = input(c, 0);
		if (!slot) {
			return 17;
		}
		count = slot[3] >> 3;
		std_bool valid = TRUE;
		for (unsigned d = 2; d <= ENDS; d++) {
			if (c->add & (1U << d)) {
				const uint8 *ep = input(c, d);
				if (!ep) {
					return 17;
				}
				memcpy(ends[d - 1], ep, 32);
				valid &= valid_end(c->f, ep);
			}
		}
		if (!valid) {
			return 17;
		}
		L(K10);
	}
	data[3] = (uint8)((data[3] & 7) | count << 3);
	c->slot->state = ADDRESSED;
	for (unsigned d = 2; d <= ENDS && running(c->f); d++) {
		if (drop_all || (c->drop & (1U << d))) {
			remove_end(c, d);
		}
		if (!drop_all && (c->add & (1U << d))) {
			add_end(c, d, ends[d - 1]);
		}
		if (c->slot->ep[d - 1].state) {
			c->slot->state = CONFIGURED;
		}
	}
	save_slot(c, data);
	return 1;
}

static unsigned evaluate(const Command *c)
{
	L(K13);
	if (c->slot->state < DEFAULT) {
		return 19;
	}
	unsigned mps = 0;
	if (c->add & 2) {
		const uint8 *ep = input(c, 1);
		if (!ep) {
			return 17;
		}
		mps = (unsigned)number(ep + 6, 2);
		if (!mps || mps > MAX_PACKET) {
			return 17;
		}
	}
	uint8 data[32];
	if (c->add & 1) {
		const uint8 *slot = input(c, 0);
		const uint8 *old = slot ? output(c, 0) : NULL;
		if (!old) {
			return 17;
		}
		memcpy(data, old, 32);
		memcpy(data + 4, slot + 4, 2);
		data[10] = (uint8)((old[10] & 63) | (slot[10] & 192));
		data[11] = slot[11];
		store(c->f->ram, c->output, data, 32);
	}
	if (mps) {
		const uint8 *old = output(c, 1);
		if (!old) {
			return 17;
		}
		c->slot->ep[0].mps = mps;
		memcpy(data, old, 32);
		encode(data + 6, mps, 2);
		store(c->f->ram, c->output + 64, data, 32);
	}
	return 1;
}

static void clear_td(End *ep)
{
	ep->done = ep->sum = ep->dir = ep->skip = ep->left = 0;
}

static unsigned remaining(const End *ep, Entry t)
{
	return length(t) >= ep->done ? length(t) - ep->done : 0;
}

static void stop_end(const Command *c, End *ep)
{
	L(K15);
	unsigned code = 27, left = 0;
	Entry t;
	if (ep->rung) {
		if (!fetch(c->f, ep->trb, &t)) {
			return;
		}
		if ((t.bits & 1) == ep->cycle) {
			if (ep->skip) {
				code = 28;
				left = ep->sum;
			} else if (kind(t) != LINK && kind(t) != EVENT_DATA && kind(t) != NOP) {
				code = 26;
				left = remaining(ep, t);
			}
		}
	}
	ep->state = STOPPED;
	ep->rung = FALSE;
	transfer_event(c->f, c->s, c->d, (Entry){0}, code, left);
}

static unsigned change_end(const Command *c)
{
	L(K17);
	if (!c->d) {
		return 5;
	}
	End *ep = &c->slot->ep[c->d - 1];
	unsigned op = kind(c->trb);
	if (op == RESET_EP) {
		L(K14);
		if (ep->state != HALTED) {
			return 19;
		}
		ep->state = STOPPED;
	} else if (op == STOP_EP) {
		if (ep->state != RUNNING) {
			return 19;
		}
		stop_end(c, ep);
		if (!running(c->f)) {
			return 19;
		}
	} else {
		L(K16);
		if (ep->state != STOPPED && ep->state != ERROR) {
			return 19;
		}
		if (c->trb.status >> 16) {
			c->f->told |= 2;
			return 5;
		}
		ep->trb = c->trb.value & ~15ULL;
		ep->cycle = c->trb.value & 1;
		clear_td(ep);
		ep->state = STOPPED;
	}
	set_state(c->f, c->output, c->d, ep, op != RESET_EP);
	return 1;
}

static unsigned release_slot(const Command *c)
{
	std_bool disable = kind(c->trb) == DISABLE;
	Slot *slot = c->slot;
	if (disable) {
		L(K03);
	} else {
		L(K18);
		if (slot->state < ADDRESSED) {
			return 19;
		}
	}
	const uint8 *old = output(c, 0);
	if (!old) {
		return 19;
	}
	uint8 data[32];
	memcpy(data, old, 32);
	for (unsigned d = disable ? 1 : 2; d <= ENDS && running(c->f); d++) {
		remove_end(c, d);
	}
	if (disable) {
		*slot = (Slot){0};
	} else {
		slot->state = DEFAULT;
		slot->address = 0;
		End *ep = &slot->ep[0];
		ep->state = RUNNING;
		ep->rung = FALSE;
		clear_td(ep);
		set_state(c->f, c->output, 1, ep, FALSE);
		data[3] = (uint8)((data[3] & 7) | 8);
	}
	save_slot(c, data);
	return 1;
}

static unsigned command(F *f, Entry t, unsigned *s)
{
	unsigned op = kind(t);
	if (op == ENABLE) {
		L(K02);
		for (unsigned i = 0; i < f->x.config; i++) {
			if (f->x.slot[i].state == FREE) {
				f->x.slot[i].state = ENABLED;
				*s = i + 1;
				return 1;
			}
		}
		*s = 0;
		return 9;
	}
	if (op < DISABLE || op > RESET_DEVICE) {
		L(K01);
		if (op == NOOP || op >= 48) {
			return 1;
		}
		f->told |= 16;
		return 5;
	}
	if (!*s || *s > SLOTS || !f->x.slot[*s - 1].state) {
		return 11;
	}
	Slot *slot = &f->x.slot[*s - 1];
	if (op == DISABLE && slot->state == ENABLED) {
		L(K03);
		*slot = (Slot){0};
		return 1;
	}
	Command c = { .f = f, .slot = slot, .s = *s, .d = t.bits >> 16 & 31, .trb = t,
		.input = t.value & ~15ULL, .output = context_at(f, *s) };
	if (!running(f)) {
		return 19;
	}
	if (op == ADDRESS || op == EVALUATE || (op == CONFIGURE && !(t.bits & BLOCK))) {
		const uint8 *flags = memory(f, c.input, 8);
		if (!flags) {
			return 17;
		}
		c.drop = (uint32)number(flags, 4);
		c.add = (uint32)number(flags + 4, 4);
	}
	switch (op) {
	case ADDRESS: return assign(&c);
	case CONFIGURE: return configure(&c);
	case EVALUATE: return evaluate(&c);
	case DISABLE:
	case RESET_DEVICE: return release_slot(&c);
	default: return change_end(&c);
	}
}

static void command_step(F *f, unsigned *links)
{
	L(D03);
	Controller *x = &f->x;
	uint64 at = x->cr;
	Entry t;
	if (!fetch(f, at, &t)) {
		return;
	}
	if ((t.bits & 1) != x->cr_cycle) {
		x->cr_rung = FALSE;
	} else if (kind(t) == LINK) {
		x->cr = t.value & ~15ULL;
		x->cr_cycle ^= !!(t.bits & TOGGLE);
		if (t.bits & IOC) {
			completion(f, at, 1, 0);
		}
		if (++*links == 256) {
			no_end(f);
		}
	} else {
		*links = 0;
		x->cr += 16;
		unsigned s = t.bits >> 24;
		unsigned code = command(f, t, &s);
		if (running(f)) {
			completion(f, at, code, s);
		}
	}
}

/* Transfers */
typedef struct {
	F *f;
	unsigned s, d, links;
	End *ep;
} Transfer;

static std_bool periodic(const End *ep) { return ep->type == 7 || ep->type == 3; }

static void end_td(Transfer *t)
{
	clear_td(t->ep);
	if (periodic(t->ep)) {
		L(T13);
		t->ep->next = t->f->frame + (1U << t->ep->interval);
	}
}

static void advance(Transfer *t, Entry trb)
{
	t->ep->trb += 16;
	t->ep->done = 0;
	if (!(trb.bits & CHAIN)) {
		end_td(t);
	}
}

static void complete(Transfer *t, Entry trb)
{
	L(T09);
	if (trb.bits & IOC) {
		transfer_event(t->f, t->s, t->d, trb, 1, 0);
	}
	advance(t, trb);
}

static void error_event(Transfer *t, Entry trb, unsigned code)
{
	L(T12);
	End *ep = t->ep;
	F *f = t->f;
	uint64 output = context_at(f, t->s);
	ep->state = code == 5 ? ERROR : HALTED;
	ep->rung = FALSE;
	if (running(f)) {
		set_state(f, output, t->d, ep, TRUE);
	}
	if (running(f)) {
		transfer_event(f, t->s, t->d, trb, code, remaining(ep, trb));
	}
}

static std_bool acknowledge(Transfer *t, Entry trb, int count)
{
	if (count == -NOTHING) {
		L(T11);
		End *ep = t->ep;
		ep->next = t->f->frame + (periodic(ep) ? 1U << ep->interval : 8);
		return FALSE;
	}
	if (count < 0) {
		error_event(t, trb, 6);
		return FALSE;
	}
	return TRUE;
}

static void follow(End *ep, Entry trb)
{
	ep->trb = trb.value & ~15ULL;
	ep->cycle ^= !!(trb.bits & TOGGLE);
}

static void link_step(Transfer *t, Entry trb)
{
	if (trb.bits & IOC) {
		transfer_event(t->f, t->s, t->d, trb, 1, 0);
	}
	follow(t->ep, trb);
	if (++t->links == 256) {
		no_end(t->f);
	}
}

static void pass(Transfer *t, Entry trb)
{
	End *ep = t->ep;
	unsigned type = kind(trb);
	if (ep->skip) {
		L(T10);
		if (type == EVENT_DATA) {
			if (ep->skip == 1 && (trb.bits & IOC)) {
				transfer_event(t->f, t->s, t->d, trb, 13, ep->sum);
			}
			ep->sum = 0;
			ep->skip = 2;
		} else if (type >= NORMAL && type <= STATUS && (trb.bits & IOC)) {
			transfer_event(t->f, t->s, t->d, trb, 13, ep->left);
		}
		advance(t, trb);
	} else if (type == EVENT_DATA) {
		L(T08);
		if (trb.bits & IOC) {
			transfer_event(t->f, t->s, t->d, trb, 1, ep->sum);
		}
		ep->sum = 0;
		advance(t, trb);
	} else if (type == NOP) {
		L(T08);
		complete(t, trb);
	} else {
		advance(t, trb);
	}
}

static void short_reply(Transfer *t, Entry trb)
{
	L(T10);
	unsigned left = remaining(t->ep, trb);
	if (trb.bits & (SHORT | IOC)) {
		transfer_event(t->f, t->s, t->d, trb, 13, left);
	}
	if (trb.bits & CHAIN) {
		t->ep->skip = 1;
		t->ep->left = left;
	}
	advance(t, trb);
}

static std_bool incoming(const End *ep, Entry trb)
{
	if (ep->type != 4) {
		return ep->type >= 6;
	}
	return kind(trb) == DATA ? (trb.bits & IN) != 0 : ep->dir == IN_DATA;
}

static std_bool can_move(const End *ep, Entry trb, std_bool in)
{
	return ep->done <= length(trb) && (!(trb.bits & INLINE) || (!in && length(trb) <= 8));
}

static std_bool buffer(Transfer *t, const End *ep, Entry trb, uint8 *data, unsigned count, std_bool in)
{
	if (!count) {
		return TRUE;
	}
	if (trb.bits & INLINE) {
		encode(data, trb.value >> (8 * ep->done), count);
		return TRUE;
	}
	uint64 at = trb.value + ep->done;
	if (at < trb.value || !fits(at, count)) {
		L(T15);
		error_event(t, trb, 2);
		return FALSE;
	}
	if (in) {
		store(t->f->ram, at, data, count);
	} else {
		memcpy(data, t->f->ram + at, count);
	}
	return TRUE;
}

static std_bool next_trb(Transfer *t, End *ep, Entry *trb)
{
	if (!fetch(t->f, ep->trb, trb)) {
		return FALSE;
	}
	if ((trb->bits & 1) != ep->cycle) {
		ep->rung = FALSE;
		if (ep->skip) {
			end_td(t);
		}
		return FALSE;
	}
	return TRUE;
}

/* Find a packet's boundaries without consuming links or publishing events
 * before the device acknowledges it. */
static unsigned gather(Transfer *t, Entry trb, uint8 *data, std_bool in)
{
	End pos = *t->ep;
	unsigned size = 0, events = 0, parts = 0, links = 0;
	for (;;) {
		if (!can_move(&pos, trb, in)) {
			error_event(t, trb, 5);
			return 0;
		}
		unsigned n = remaining(&pos, trb);
		if (n > pos.mps - size) {
			n = pos.mps - size;
		}
		if (!in && !buffer(t, &pos, trb, data + size, n, FALSE)) {
			return 0;
		}
		size += n;
		if (size == pos.mps || !(trb.bits & CHAIN) || ++parts == 1024) {
			return size;
		}
		pos.trb += 16;
		pos.done = 0;
		links = 0;
		for (;;) {
			if ((trb.bits & IOC) && ++events == 2) {
				return size;
			}
			if (!next_trb(t, &pos, &trb)) {
				return size;
			}
			if (kind(trb) != LINK) {
				break;
			}
			follow(&pos, trb);
			if (++links == 256) {
				no_end(t->f);
				return size;
			}
		}
		if (incoming(&pos, trb) != in || (kind(trb) != NORMAL && (pos.type != 4 || kind(trb) != DATA))) {
			return size;
		}
	}
}

static void distribute(Transfer *t, Entry trb, uint8 *data, unsigned count, std_bool in, std_bool short_in)
{
	End *ep = t->ep;
	for (;;) {
		if (!can_move(ep, trb, in)) {
			error_event(t, trb, 5);
			return;
		}
		unsigned n = remaining(ep, trb);
		if (n > count) {
			n = count;
		}
		if (in && !buffer(t, ep, trb, data, n, TRUE)) {
			return;
		}
		ep->done += n;
		ep->sum = (ep->sum + n) & 0xffffff;
		data += n;
		count -= n;
		if (!count && short_in) {
			short_reply(t, trb);
			return;
		}
		if (ep->done != length(trb)) {
			return;
		}
		complete(t, trb);
		if (!count) {
			return;
		}
		do {
			if (!running(t->f) || !next_trb(t, ep, &trb)) {
				return;
			}
			if (kind(trb) == LINK) {
				link_step(t, trb);
			}
		} while (kind(trb) == LINK);
		t->links = 0;
	}
}

static void packet(Transfer *t, Entry trb)
{
	F *f = t->f;
	End *ep = t->ep;
	uint8 data[MAX_PACKET];
	uint64 ms = f->frame / 8;
	unsigned type = kind(trb);
	int count;
	if (type == SETUP) {
		L(T05);
		encode(data, trb.value, 8);
		count = begin_request(&f->keys, data);
	} else if (type == STATUS) {
		L(T07);
		count = trb.bits & IN ? gives(&f->keys, 0, data, 0, ms) : takes(&f->keys, 0, data, 0);
	} else {
		L(T06);
		std_bool in = incoming(ep, trb);
		if (type == DATA) {
			ep->dir = in ? IN_DATA : OUT_DATA;
		}
		unsigned size = gather(t, trb, data, in);
		if (!running(f) || ep->state != RUNNING) {
			return;
		}
		if (in && f->config == PARTIAL && t->d > 1) {
			count = intermittent(NULL, (uint8)(t->d / 2), data, size, ms);
			if (count == USB_NAK) {
				count = -NOTHING;
			}
		} else if (in) {
			count = gives(&f->keys, t->d / 2, data, size, ms);
		} else {
			count = takes(&f->keys, t->d / 2, data, size);
		}
		if (acknowledge(t, trb, count)) {
			distribute(t, trb, data, (unsigned)count, in, in && (unsigned)count < size);
		}
		return;
	}
	if (acknowledge(t, trb, count)) {
		complete(t, trb);
	}
}

static void transfer_step(Transfer *t)
{
	L(T02);
	Entry trb;
	End *ep = t->ep;
	if (!next_trb(t, ep, &trb)) {
		return;
	}
	unsigned type = kind(trb);
	if (type == LINK) {
		link_step(t, trb);
		return;
	}
	t->links = 0;
	if (ep->skip || type >= 48 || type == NOP || type == EVENT_DATA) {
		pass(t, trb);
		return;
	}
	L(T03);
	std_bool valid = type == NORMAL ? ep->type != 4 || ep->dir : ep->type == 4 && type >= SETUP && type <= STATUS;
	if (!valid || (type == SETUP && (trb.value & 65535) == 0x500)) {
		error_event(t, trb, 5);
		return;
	}
	L(T04);
	Slot *slot = &t->f->x.slot[t->s - 1];
	if (!carries(t->f, slot->port) || slot->address != t->f->keys.address) {
		error_event(t, trb, 4);
	} else {
		packet(t, trb);
	}
}

static void work(F *f)
{
	L(D01);
	Controller *x = &f->x;
	if (!running(f) || !x->ersz) {
		return;
	}
	for (unsigned p = 1; p <= ports(f->config); p++) {
		Port *port = &x->port[p - 1];
		if (port->owed) {
			if (!running(f) || !room(f, 2)) {
				return;
			}
			L(D02);
			publish(f, p << 24, 1, 0, 34 << 10, FALSE);
			port->owed = FALSE;
		}
	}
	unsigned links = 0, commands = 0;
	while (running(f) && x->cr_rung) {
		if (!room(f, 2)) {
			return;
		}
		command_step(f, &links);
		if (++commands == 1024) {
			no_end(f);
		}
	}
	for (unsigned s = 1; s <= SLOTS; s++) {
		for (unsigned d = 1; d <= ENDS; d++) {
			End *ep = &x->slot[s - 1].ep[d - 1];
			Transfer t = { .f = f, .s = s, .d = d, .ep = ep };
			for (unsigned n = 1; running(f) && ep->rung && ep->next <= f->frame; n++) {
				if (!room(f, 2)) {
					return;
				}
				L(D04);
				transfer_step(&t);
				if (n == 1024 && ep->rung && ep->next <= f->frame) {
					L(T14);
					ep->next = f->frame + 1;
				}
			}
		}
	}
}

static uint64 earliest(const F *f)
{
	uint64 next = PART_NO_CLOCK;
	if (running(f) && f->x.ersz) {
		for (unsigned s = 0; s < SLOTS; s++) {
			for (unsigned d = 0; d < ENDS; d++) {
				const End *ep = &f->x.slot[s].ep[d];
				if (ep->rung && ep->state == RUNNING && ep->next < next) {
					next = ep->next;
				}
			}
		}
	}
	return next;
}

static uint64 deadline(const F *f, uint64 frame)
{
	uint64 hz = rate(f->config);
	uint64 clock = frame / 8000 * hz + (frame % 8000 * hz + 7999) / 8000;
	return clock > f->clock ? clock : f->clock + 1;
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 next = earliest(f);
	if (next == PART_NO_CLOCK) {
		return next;
	}
	/* A blocked ring needs a register write before another deadline. */
	Cursor c = f->x.event;
	for (unsigned i = 0; i < 2; i++) {
		uint64 at = f->x.erst + 16 * c.seg;
		if (!fits(at, 16)) {
			break;
		}
		unsigned size = (unsigned)number(f->ram + at + 8, 2);
		if (size < 16 || c.at >= size) {
			break;
		}
		if (++c.at == size) {
			c.at = 0;
			c.seg = (c.seg + 1) % f->x.ersz;
			at = f->x.erst + 16 * c.seg;
			if (!fits(at, 16)) {
				break;
			}
		}
		if ((number(f->ram + at, 8) & ~63ULL) + 16 * c.at == f->x.erdp) {
			return PART_NO_CLOCK;
		}
	}
	return deadline(f, next);
}

static uint64 tick(F *f)
{
	L(U01);
	uint64 next = earliest(f);
	if (next <= f->frame) {
		work(f);
		next = earliest(f);
	}
	uint64 wait = ATHRILL_DEVICE_NO_EVENT;
	if (next != PART_NO_CLOCK && room(f, 2)) {
		wait = deadline(f, next) - f->clock;
	}
	level(f);
	return wait;
}

static std_bool fixed(unsigned at)
{
	return at == 0xc120 || (at >= 0xc140 && at <= 0xc15c) || at == 0xc600;
}

static uint32 port_read(const F *f, unsigned at)
{
	L(R03);
	unsigned i = (at - PORT) / 16;
	const Port *p = &f->x.port[i];
	switch (at % 16) {
	case 4: return p->pm;
	case 8: return 0;
	case 12: return p->hlpm;
	default:
		return present(f, i + 1) | (p->on ? 0x402 : 0) | p->link << 5 | 0x200 | p->changes | p->wake << 25;
	}
}

static uint32 word(const F *f, unsigned at)
{
	const Controller *x = &f->x;
	if (at < 0x20) {
		L(R01);
		const uint32 caps[] = {0x01100020, ports(f->config) << 24 | 0x108, 0x40, 0, 0x02400605, 0x600, 0x500, 0};
		return caps[at / 4];
	}
	if (at >= PORT && at < PORT + 16 * ports(f->config)) {
		return port_read(f, at);
	}
	if (at >= 0x900 && at < 0x920) {
		L(R04);
		unsigned n3 = usb3(f->config), n2 = usb2(f->config);
		const uint32 caps[] = {n3 ? 0x02000402 : 0x02000002, 0x20425355, n2 << 8 | 1, 0,
			0x03000002, 0x20425355, n3 << 8 | (n2 + 1), 0};
		return at >= 0x910 && !n3 ? 0 : caps[(at - 0x900) / 4];
	}
	if (f->config == DWC3 && at >= GLOBAL && at < LIMIT) {
		if (fixed(at)) {
			L(G02);
			switch (at) {
			case 0xc120: return 0x5533330b;
			case 0xc140: return 0x40000002;
			case 0xc14c: return 5;
			default: return 0;
			}
		}
		L(G01);
		return f->global[(at - GLOBAL) / 4];
	}
	if (at >= CMD && at <= CONFIG) {
		L(R02);
		switch (at) {
		case CMD: return x->cmd;
		case STS: return x->sts | !running(f);
		case 0x28: return 1;
		case 0x34: return x->notify;
		case CR: return x->cr_runs << 3;
		case DC: return (uint32)x->dcbaa;
		case DC + 4: return (uint32)(x->dcbaa >> 32);
		case CONFIG: return x->config;
		default: return 0;
		}
	}
	if (at >= INDEX && at <= DEQ + 4) {
		L(R05);
		switch (at) {
		case INDEX: return index_at(f) & 0x3fff;
		case IMAN: return x->ie << 1 | x->ip;
		case 0x524: return x->imod;
		case ES: return x->ersz;
		case TABLE: return (uint32)x->erst;
		case TABLE + 4: return (uint32)(x->erst >> 32);
		case DEQ: return (uint32)x->erdp | x->ehb << 3;
		case DEQ + 4: return (uint32)(x->erdp >> 32);
		default: return 0;
		}
	}
	L(A02);
	return 0;
}

static void run_write(F *f, uint32 v)
{
	L(W01);
	if (v & 2) {
		reset_host(f);
		return;
	}
	std_bool was = running(f);
	if (was && !(v & 1)) {
		halt(f);
	}
	f->x.cmd = v & 0xc0d;
	if (v & 0x200 && !running(f)) {
		f->x.sts |= 0x400;
	}
	if (!was && running(f)) {
		L(W02);
		f->x.start = f->clock;
		for (unsigned i = 0; i < ports(f->config); i++) {
			f->x.port[i].owed = f->x.port[i].changes != 0;
		}
		work(f);
	}
}

static void ring_write(F *f, unsigned at, uint32 v)
{
	Controller *x = &f->x;
	if (x->cr_runs) {
		if (at == CR && (v & 6)) {
			L(W04);
			x->cr_runs = x->cr_rung = FALSE;
			if (room(f, 1)) {
				completion(f, x->cr, 24, 0);
			} else {
				L(I06);
			}
		}
	} else {
		L(W05);
		if (at == CR) {
			x->cr_cycle = v & 1;
			x->cr = (x->cr & ~0xffffffffULL) | (v & ~15U);
		} else {
			x->cr = (uint32)x->cr | (uint64)v << 32;
		}
	}
}

static void event_write(F *f, unsigned at, uint32 v)
{
	Controller *x = &f->x;
	if (at == ES) {
		L(W07);
		x->ersz = (uint16)v > 16 ? 16 : (uint16)v;
		if (x->event.seg >= x->ersz) {
			x->event.seg = x->event.at = 0;
		}
	} else if (at == TABLE || at == TABLE + 4) {
		L(W07);
		x->erst = at == TABLE ? (x->erst & ~0xffffffffULL) | (v & ~63U) : (uint32)x->erst | (uint64)v << 32;
		x->event = (Cursor){ .pcs = TRUE };
	} else if (at == DEQ) {
		L(W08);
		x->erdp = (x->erdp & ~0xffffffffULL) | (v & ~15U);
		if (x->ehb && (v & 8)) {
			x->ehb = FALSE;
			Cursor c = x->event;
			uint64 next = event_place(f, &c, 0);
			if (next != UINT64_MAX && next != x->erdp) {
				signal_event(f);
			}
		}
	} else if (at == DEQ + 4) {
		L(W08);
		x->erdp = (uint32)x->erdp | (uint64)v << 32;
	}
	L(W09);
	work(f);
}

static void doorbell(F *f, unsigned s, unsigned d)
{
	L(W10);
	if (!running(f)) {
		return;
	}
	if (!s) {
		if (d) {
			return;
		}
		f->x.cr_runs = f->x.cr_rung = TRUE;
	} else if (d && d <= ENDS) {
		L(T01);
		End *ep = &f->x.slot[s - 1].ep[d - 1];
		if (ep->state == STOPPED) {
			uint64 out = context_at(f, s);
			if (!running(f)) {
				return;
			}
			ep->state = RUNNING;
			set_state(f, out, d, ep, FALSE);
		}
		if (ep->state == RUNNING) {
			ep->rung = TRUE;
		}
	}
	work(f);
}

static void write_word(F *f, unsigned at, uint32 v)
{
	Controller *x = &f->x;
	if (at >= PORT && at < PORT + 16 * ports(f->config)) {
		unsigned i = (at - PORT) / 16;
		switch (at % 16) {
		case 0: port_write(f, i + 1, v); break;
		case 4: x->port[i].pm = v; break;
		case 12: x->port[i].hlpm = v; break;
		}
		return;
	}
	if (at >= ES && at <= DEQ + 4) {
		event_write(f, at, v);
		return;
	}
	if (at >= DB && at <= DB + 4 * SLOTS) {
		doorbell(f, (at - DB) / 4, v & 255);
		return;
	}
	if (f->config == DWC3 && at >= GLOBAL && at < LIMIT) {
		if (fixed(at)) {
			L(G02);
			return;
		}
		L(G01);
		if (at == 0xc704) {
			L(G03);
			v &= ~0x40000000U;
		}
		f->global[(at - GLOBAL) / 4] = v;
		return;
	}
	switch (at) {
	case CMD: run_write(f, v); break;
	case CR:
	case CR + 4: ring_write(f, at, v); break;
	case STS: L(W03); x->sts &= ~(v & 0x41c); break;
	case 0x34: L(W03); x->notify = (uint16)v; break;
	case DC: L(W03); x->dcbaa = (x->dcbaa & ~0xffffffffULL) | (v & ~63U); break;
	case DC + 4: L(W03); x->dcbaa = (uint32)x->dcbaa | (uint64)v << 32; break;
	case CONFIG: L(W03); x->config = (uint8)v > 8 ? 8 : (uint8)v; break;
	case IMAN:
		L(W06);
		x->ip &= !(v & 1);
		x->ie = v >> 1 & 1;
		break;
	case 0x524: L(W06); x->imod = v; break;
	default: L(A02); break;
	}
}

static uint64 access_reg(F *f, const PartEvent *e)
{
	L(A01);
	unsigned at = (uint32)e->a, size = (uint32)(e->a >> 32);
	if ((size != 1 && size != 2 && size != 4 && size != 8) || at % size || !fits(at, size) ||
	    (e->op == WRITE && size < 4)) {
		return UINT64_MAX;
	}
	if (e->op == WRITE) {
		write_word(f, at, (uint32)e->b);
		if (size == 8) {
			write_word(f, at + 4, (uint32)(e->b >> 32));
		}
		level(f);
		return 0;
	}
	uint64 v = word(f, at & ~3U);
	if (size == 8) {
		return v | (uint64)word(f, at + 4) << 32;
	}
	return (v >> (8 * (at % 4))) & (UINT32_MAX >> (32 - 8 * size));
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)known;
	f->clock = clock;
	f->frame = frame_at(f, clock);
	switch (e->op) {
	case READ:
	case WRITE: return access_reg(f, e);
	case PUT:
	case CHECK_BYTES: return guest(f->ram, e);
	case KEY:
		if (present(f, 1)) {
			key(&f->keys, (uint8)e->a, e->b != 0);
		}
		return 0;
	case POINTER:
		if (present(f, 1)) {
			pointer(&f->keys, (sint32)e->a, (sint32)(e->a >> 32), (uint8)e->b, (sint32)(e->b >> 8));
		}
		return 0;
	case TICK: return tick(f);
	default: reset_all(f); return 0;
	}
}

static void end_x(PartX *to, const End *ep)
{
	part_x(to, "x.slots.endpoints.state", ep->state);
	part_x(to, "x.slots.endpoints.type", ep->type);
	part_x(to, "x.slots.endpoints.mps", ep->mps);
	part_x(to, "x.slots.endpoints.interval", ep->interval);
	part_x(to, "x.slots.endpoints.trb", ep->trb);
	part_x(to, "x.slots.endpoints.cycle", ep->cycle);
	part_x(to, "x.slots.endpoints.done", ep->done);
	part_x(to, "x.slots.endpoints.sum", ep->sum);
	part_x(to, "x.slots.endpoints.dir", ep->dir);
	part_x(to, "x.slots.endpoints.skip", ep->skip);
	part_x(to, "x.slots.endpoints.left", ep->left);
	part_x(to, "x.slots.endpoints.rung", ep->rung);
	part_x(to, "x.slots.endpoints.next", ep->next);
}

static void saved_x(const void *context, PartX *to)
{
	const F *f = context;
	const Controller *x = &f->x;
	part_x(to, "x.cmd", x->cmd);
	part_x(to, "x.sts", x->sts);
	part_x(to, "x.notify", x->notify);
	part_x(to, "x.config", x->config);
	part_x(to, "x.dcbaa", x->dcbaa);
	part_x(to, "x.cr", x->cr);
	part_x(to, "x.cr_cycle", x->cr_cycle);
	part_x(to, "x.cr_runs", x->cr_runs);
	part_x(to, "x.cr_rung", x->cr_rung);
	part_x(to, "x.mf0", x->mf0);
	part_x(to, "x.start", x->start);
	part_x(to, "line", f->line);
	part_x(to, "told", f->told);
	part_x(to, "x.ip", x->ip);
	part_x(to, "x.ie", x->ie);
	part_x(to, "x.imod", x->imod);
	part_x(to, "x.ersz", x->ersz);
	part_x(to, "x.erst", x->erst);
	part_x(to, "x.erdp", x->erdp);
	part_x(to, "x.ehb", x->ehb);
	part_x(to, "x.seg", x->event.seg);
	part_x(to, "x.at", x->event.at);
	part_x(to, "x.pcs", x->event.pcs);
	for (unsigned i = 0; i < ports(f->config); i++) {
		const Port *p = &x->port[i];
		part_x(to, "x.ports.on", p->on);
		part_x(to, "x.ports.link", p->link);
		part_x(to, "x.ports.changes", p->changes);
		part_x(to, "x.ports.wake", p->wake);
		part_x(to, "x.ports.pm", p->pm);
		part_x(to, "x.ports.hlpm", p->hlpm);
		part_x(to, "x.ports.owed", p->owed);
	}
	for (unsigned i = 0; i < SLOTS; i++) {
		const Slot *slot = &x->slot[i];
		part_x(to, "x.slots.state", slot->state);
		part_x(to, "x.slots.port", slot->port);
		part_x(to, "x.slots.address", slot->address);
		for (unsigned j = 0; j < ENDS; j++) {
			end_x(to, &slot->ep[j]);
		}
	}
	if (present(f, 1)) {
		keys_x(&f->keys, to);
	}
	if (f->config == DWC3) {
		for (unsigned at = GLOBAL; at < LIMIT; at += 4) {
			if (!fixed(at)) {
				part_x(to, "global", f->global[(at - GLOBAL) / 4]);
			}
		}
	}
}

static void check_end(const PartX *saved, size_t *at, unsigned slot, unsigned d)
{
	uint64 state = part_next_value(saved, at, "x.slots.endpoints.state");
	uint64 type = part_next_value(saved, at, "x.slots.endpoints.type");
	uint64 mps = part_next_value(saved, at, "x.slots.endpoints.mps");
	uint64 interval = part_next_value(saved, at, "x.slots.endpoints.interval");
	uint64 trb = part_next_value(saved, at, "x.slots.endpoints.trb");
	part_next_value(saved, at, "x.slots.endpoints.cycle");
	uint64 done = part_next_value(saved, at, "x.slots.endpoints.done");
	uint64 sum = part_next_value(saved, at, "x.slots.endpoints.sum");
	uint64 dir = part_next_value(saved, at, "x.slots.endpoints.dir");
	uint64 skip = part_next_value(saved, at, "x.slots.endpoints.skip");
	uint64 left = part_next_value(saved, at, "x.slots.endpoints.left");
	uint64 rung = part_next_value(saved, at, "x.slots.endpoints.rung");
	part_next_value(saved, at, "x.slots.endpoints.next");
	PART_CHECK(slot || !state, "C07");
	PART_CHECK(d == 1 ? !!state == (slot >= DEFAULT) : !state || slot == CONFIGURED, "C09");
	PART_CHECK(!state || ((type == 2 || type == 3 || type == 4 || type == 6 || type == 7) &&
		(type == 4) == (d == 1) && mps && mps <= MAX_PACKET && !(trb & 15) && interval <= 15), "C10");
	PART_CHECK(state == RUNNING || !rung, "C11");
	PART_CHECK(done <= LEN && left <= LEN && sum <= 0xffffff && dir <= 2 && skip <= 2 &&
		(!dir || type == 4) && (skip || !left), "C12");
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 cmd = part_value(saved, "x.cmd");
	uint64 ersz = part_value(saved, "x.ersz");
	uint64 seg = part_value(saved, "x.seg");
	PART_CHECK(part_value(saved, "line") == ((cmd & 4) && part_value(saved, "x.ip") && part_value(saved, "x.ie")), "C01");
	PART_CHECK(!((part_value(saved, "x.cr") | part_value(saved, "x.erdp")) & 15) &&
		!((part_value(saved, "x.dcbaa") | part_value(saved, "x.erst")) & 63), "C02");
	PART_CHECK(part_value(saved, "x.config") <= 8 && ersz <= 16 && (seg < ersz || (!seg && !ersz)), "C03");
	PART_CHECK(!(cmd & 1) || part_value(saved, "x.start") <= clock, "C04");
	size_t at = 23;
	for (unsigned p = 1; p <= ports(f->config); p++) {
		uint64 on = part_next_value(saved, &at, "x.ports.on");
		uint64 link = part_next_value(saved, &at, "x.ports.link");
		uint64 changes = part_next_value(saved, &at, "x.ports.changes");
		part_next_value(saved, &at, "x.ports.wake");
		part_next_value(saved, &at, "x.ports.pm");
		part_next_value(saved, &at, "x.ports.hlpm");
		uint64 owed = part_next_value(saved, &at, "x.ports.owed");
		PART_CHECK(!on || (present(f, p) && (link == 0 || link == 3 || link == 15)), "C05");
		PART_CHECK((link == 5) == !present(f, p), "C06");
		PART_CHECK(!owed || changes, "C13");
	}
	for (unsigned s = 1; s <= SLOTS; s++) {
		unsigned state = (unsigned)part_next_value(saved, &at, "x.slots.state");
		uint64 port = part_next_value(saved, &at, "x.slots.port");
		uint64 address = part_next_value(saved, &at, "x.slots.address");
		PART_CHECK(state || (!port && !address), "C07");
		PART_CHECK(address == (state >= ADDRESSED ? s : 0), "C08");
		for (unsigned d = 1; d <= ENDS; d++) {
			check_end(saved, &at, state, d);
		}
	}
}

/* Guest layouts. A TRB's second half is written last, with its cycle bit. */
enum { LIST = 0x1000, A = 0x2000, B = 0x3000, COMMANDS = 0x4000, DCBAA = 0x5000,
	INPUT = 0x6000, OUTPUT = 0x7000, CONTROL = 0x8000, KEYS = 0x9000, MOUSE = 0xa000,
	BUFFER = 0xb000, OTHER = 0xc000 };
#define REG(at, size) ((at) | (uint64)(size) << 32)
#define W(at, value) {0, {WRITE, REG(at, 4), value}, 0, NULL}
#define W64(at, value) {0, {WRITE, REG(at, 8), value}, 0, NULL}
#define R(at, value) {0, {READ, REG(at, 4), 0}, value, NULL}
#define RAW(op, at, size, value) {0, {op, REG(at, size), 0}, value, NULL}
#define Z {0, {RESET, 0, 0}, 0, NULL}
#define T(wait, next) {wait, {TICK, 0, 0}, next, NULL}
#define PUT64(at, value) {0, {PUT, at, value}, 0, NULL}
#define CHECK(at, value) {0, {CHECK_BYTES, at, 0}, (int64_t)(value), NULL}
#define TRB(at, value, size, type, flags) PUT64(at, value), PUT64((at) + 8, \
	(uint64)((type) << 10 | (flags)) << 32 | (size))
#define CMD_AT(n) (COMMANDS + 16 * (n))
#define COMMAND(n, op, s, d, value, flags) TRB(CMD_AT(n), value, 0, op, CYCLE | (s) << 24 | (d) << 16 | (flags))
#define DO(n, op, s, d, value, flags) COMMAND(n, op, s, d, value, flags), W(DB, 0)
#define RUN(n, op) DO(n, op, 1, 0, INPUT, 0)
#define BELL(d) W(DB + 4, d)
#define EVENT(at, value, code, left, bits) CHECK(at, value), CHECK((at) + 8, (uint64)(bits) << 32 | (code) << 24 | (left))
#define COMPLETION(n, cmd, code, slot) EVENT(A + 16 * (n), CMD_AT(cmd), code, 0, (slot) << 24 | 33 << 10 | 1)
#define TRANSFER(n, d, at, code, left) EVENT(A + 16 * (n), at, code, left, 1 << 24 | (d) << 16 | 32 << 10 | 1)
#define RING(size) PUT64(LIST, A), PUT64(LIST + 8, size), W(TABLE, LIST), W(DEQ, A), W(ES, 1)
#define TWO RING(16), PUT64(LIST + 16, B), PUT64(LIST + 24, 16), W(ES, 2)
#define BOOT(size) RING(size), W(DC, DCBAA), PUT64(DCBAA + 8, OUTPUT), W(CONFIG, 8), W(CR, COMMANDS | 1), \
	W(PORT, CHANGES | 16), W(CMD, 5)
#define SLOT_CTX(count, port) PUT64(INPUT + 64, (uint64)(port) << 48 | (uint64)(count) << 27)
#define EP_CTX(d, type, mps, interval, ptr) PUT64(INPUT + 64 * ((d) + 1), \
	(uint64)(mps) << 48 | (uint64)(type) << 35 | (interval) << 16), PUT64(INPUT + 64 * ((d) + 1) + 8, ptr)
#define FLAGS(drop, add) PUT64(INPUT, (uint64)(add) << 32 | (drop))
#define ENABLED_ONE PUT64(CMD_AT(1) + 8, 0), DO(0, ENABLE, 0, 0, 0, 0), FLAGS(0, 3), SLOT_CTX(1, 1), EP_CTX(1, 4, 8, 0, CONTROL | 1)
#define READY BOOT(128), ENABLED_ONE, RUN(1, ADDRESS)
#define SETUP_AT(at, req) TRB(at, req, 8, SETUP, CYCLE | CHAIN | INLINE)
#define CONFIG_PACKET SETUP_AT(CONTROL, 0x10900), TRB(CONTROL + 16, 0, 0, STATUS, CYCLE | IN | IOC), BELL(1)
#define HID_CTX FLAGS(0, 0x29), SLOT_CTX(5, 1), EP_CTX(3, 7, 8, 2, KEYS | 1), EP_CTX(5, 7, 6, 3, MOUSE | 1)
#define HID READY, CONFIG_PACKET, HID_CTX, RUN(2, CONFIGURE)
#define PRESS(u) {0, {KEY, u, 1}, 0, NULL}
#define RELEASE(u) {0, {KEY, u, 0}, 0, NULL}
#define MOVE(x, y, buttons, wheel) {0, {POINTER, (uint64)(y) << 32 | (x), (uint64)(wheel) << 8 | (buttons)}, 0, NULL}
#define ASK(at, value, size, buf) SETUP_AT(at, (uint64)(size) << 48 | (value) << 16 | 0x680), \
	TRB((at) + 16, buf, size, DATA, CYCLE | CHAIN | IN), TRB((at) + 32, 0, 0, STATUS, CYCLE | IOC), BELL(1)

static const PartStep f01[] = {
	R(0, 0x01100020), R(4, 0x01000108), R(8, 64), R(12, 0), R(16, 0x02400605),
	R(20, 0x600), R(24, 0x500), R(28, 0), R(CMD, 0), R(STS, 1), R(0x28, 1), R(0x34, 0),
	R(CR, 0), R(CR + 4, 0), R(DC, 0), R(CONFIG, 0), R(PORT, 0x202e1), R(PORT + 8, 0),
	R(0x900, 0x02000002), R(0x904, 0x20425355), R(0x908, 0x101), R(0x910, 0), R(0x914, 0),
	R(INDEX, 0), R(IMAN, 0), R(0x524, 4000), R(ES, 0), R(TABLE, 0), R(DEQ, 0),
	RAW(READ, 1, 1, 0), RAW(READ, 2, 2, 0x110), RAW(READ, 0, 8, 0x0100010801100020ULL),
	RAW(READ, 1, 2, -1), RAW(READ, 2, 4, -1), RAW(READ, 4, 8, -1), RAW(READ, 0, 3, -1),
	RAW(READ, MEM, 4, -1), RAW(WRITE, 0, 1, -1), RAW(WRITE, 0, 2, -1), RAW(WRITE, 4, 8, -1),
	W(0, 0), R(0, 0x01100020), W(0x8000, 1), R(0x8000, 0), W(0xc110, 2), R(0xc110, 0),
	W(0x34, 0x12345678), R(0x34, 0x5678), W(CONFIG, 0xff), R(CONFIG, 8), W(CONFIG, 0x101), R(CONFIG, 1),
	W64(DC, 0x123456789abcdef0ULL), RAW(READ, DC, 8, 0x123456789abcdec0ULL),
	W(DC + 4, 9), R(DC + 4, 9), W(CR + 4, 7), W(CR, 0x1235), R(CR, 0), R(CR + 4, 0),
	W(ES, 0x10012), R(ES, 16), W64(TABLE, 0x456789abcdeff123ULL), R(TABLE, 0xcdeff100),
	R(TABLE + 4, 0x456789ab), W64(DEQ, 0x10000123fULL), R(DEQ, 0x1230), R(DEQ + 4, 1),
	W64(IMAN, 0x1234567800000002ULL), R(IMAN, 2), R(0x524, 0x12345678),
	W(PORT + 4, 0x1234), W(PORT + 12, 0x5678), R(PORT + 4, 0x1234), R(PORT + 12, 0x5678),
	W(CMD, 0xf0c), R(CMD, 0xc0c), R(STS, 0x401), W(STS, 0xffffffff), R(STS, 1),
	W(ES, 0), W(CMD, 1), {2100000, {READ, REG(INDEX, 4), 0}, 416, NULL}, W(CMD, 0),
	R(INDEX, 416), {125, {WRITE, REG(CMD, 4), 1}, 0, NULL}, {250, {READ, REG(INDEX, 4), 0}, 418, NULL},
	W(CMD, 3), R(CMD, 0), R(INDEX, 0), R(0x524, 4000), Z, R(0x34, 0)
};

static const PartStep f02[] = {
	RING(32), W(PORT, 16), R(PORT, 0x220603), W(CMD, 1), EVENT(A, 0x1000000, 1, 0, 34 << 10 | 1),
	W(PORT, 16), CHECK(A + 16, 0), W(PORT, CHANGES | 2), R(PORT, 0x2e1),
	W(PORT, 16), R(PORT, 0x200603), W(PORT, CHANGES | 0x10060), R(PORT, 0x663),
	W(PORT, 0x101e0), R(PORT, 0x7e3), W(PORT, 0x10000), R(PORT, 0x400603),
	W(PORT, 0x10040), R(PORT, 0x400603), W(PORT, CHANGES | 0xe000000), R(PORT, 0xe000603),
	W(PORT, 0x101e0), R(PORT, 0x603), W(PORT, 0x10060), W(PORT, 0x10000), R(PORT, 0x400603),
	W(PORT, CHANGES), W(PORT, 0x80000000), R(PORT, 0x603), W(PORT, 2), R(PORT, 0x2e1)
};

static const PartStep f03[] = {
	TWO, W(CR, COMMANDS | 1), W(CONFIG, 8), W(CMD, 1), W(DB, 1),
	COMMAND(0, NOOP, 0, 0, 0, 0), COMMAND(1, 18, 0, 0, 0, 0), COMMAND(2, 63, 0, 0, 0, 0),
	TRB(CMD_AT(3), OTHER, 0, LINK, CYCLE | TOGGLE | IOC),
	TRB(OTHER, 0, 0, ENABLE, 0), TRB(OTHER + 16, 0, 0, ENABLE, 0), TRB(OTHER + 32, 0, 0, ENABLE, 0),
	TRB(OTHER + 48, 0, 0, ENABLE, 0), TRB(OTHER + 64, 0, 0, ENABLE, 0), TRB(OTHER + 80, 0, 0, ENABLE, 0),
	TRB(OTHER + 96, 0, 0, ENABLE, 0), TRB(OTHER + 112, 0, 0, ENABLE, 0), TRB(OTHER + 128, 0, 0, ENABLE, 0),
	TRB(OTHER + 144, 0, 0, DISABLE, 1 << 24), TRB(OTHER + 160, 0, 0, ENABLE, 0),
	TRB(OTHER + 176, 0, 0, NOOP, CYCLE), W(DB, 0), R(CR, 8), W(CR + 4, 1), W(CR, 0),
	COMPLETION(1, 0, 1, 0), COMPLETION(2, 1, 5, 0), COMPLETION(3, 2, 1, 0), COMPLETION(4, 3, 1, 0),
	EVENT(A + 80, OTHER, 1, 0, 1 << 24 | 33 << 10 | 1), EVENT(A + 208, OTHER + 128, 9, 0, 33 << 10 | 1),
	EVENT(A + 240, OTHER + 160, 1, 0, 1 << 24 | 33 << 10 | 1), W(CR, 4), R(CR, 0),
	EVENT(B, OTHER + 176, 24, 0, 33 << 10 | 1), W(DB, 0), W(CR, 2), R(CR, 0)
};

#define NOPS(n) COMMAND(n, NOOP, 0, 0, 0, 0), COMMAND((n) + 1, NOOP, 0, 0, 0, 0), \
	COMMAND((n) + 2, NOOP, 0, 0, 0, 0), COMMAND((n) + 3, NOOP, 0, 0, 0, 0)
static const PartStep f04[] = {
	TWO, W(CR, COMMANDS | 1), W(CMD, 1), NOPS(0), NOPS(4), NOPS(8), NOPS(12), NOPS(16),
	NOPS(20), NOPS(24), NOPS(28), NOPS(32), NOPS(36), NOPS(40), NOPS(44), NOPS(48),
	W(DB, 0), COMPLETION(15, 14, 1, 0), EVENT(B + 13 * 16, CMD_AT(28), 1, 0, 33 << 10 | 1),
	CHECK(B + 14 * 16, 0), W(DEQ, B | 8), EVENT(B + 14 * 16, CMD_AT(29), 1, 0, 33 << 10 | 1),
	EVENT(A, CMD_AT(31), 1, 0, 33 << 10), EVENT(A + 13 * 16, CMD_AT(44), 1, 0, 33 << 10),
	W(DEQ, A | 8), EVENT(B, CMD_AT(47), 1, 0, 33 << 10), EVENT(B + 64, CMD_AT(51), 1, 0, 33 << 10),
	W(ES, 1), W(ES, 0), W(CR, 2), R(CR, 0)
};

static const PartStep f05[] = {
	RING(16), W(CR, COMMANDS | 1), W(CMD, 5), R(IMAN, 1), R(DEQ, A | 8),
	{0, {WRITE, REG(IMAN, 4), 2}, 0, "i1"}, {0, {WRITE, REG(IMAN, 4), 3}, 0, "i0"},
	DO(0, NOOP, 0, 0, 0, 0), R(IMAN, 2), W(STS, 8), R(STS, 0),
	{0, {WRITE, REG(DEQ, 4), A + 24}, 0, "i1"}, R(IMAN, 3), R(STS, 8),
	W(IMAN, 3), W(DEQ, A + 40), R(DEQ, A + 32), DO(1, NOOP, 0, 0, 0, BLOCK), R(IMAN, 3), W(IMAN, 3),
	W(DEQ, A + 56), R(IMAN, 2), DO(2, NOOP, 0, 0, 0, 0), R(IMAN, 3), W(CMD, 1), W(CMD, 5),
	W(IMAN, 0), W(IMAN, 2), W(CMD, 2), R(IMAN, 0)
};

static const PartStep f06[] = {
	BOOT(128), ENABLED_ONE, DO(1, ADDRESS, 1, 0, INPUT, BLOCK), COMPLETION(2, 1, 1, 1),
	CHECK(OUTPUT + 8, 0x0800000000000000ULL), RUN(2, ADDRESS),
	CHECK(OUTPUT + 8, 0x1000000100000000ULL), CHECK(OUTPUT + 64, 0x0008002000000001ULL),
	ASK(CONTROL, 0x100, 8, BUFFER), ASK(CONTROL + 48, 0x100, 18, BUFFER),
	CHECK(BUFFER, 0x0800000002000112ULL), CHECK(BUFFER + 8, 0x0000010000010000ULL), CHECK(BUFFER + 16, 0x100),
	ASK(CONTROL + 96, 0x200, 9, BUFFER + 64), ASK(CONTROL + 144, 0x200, 59, BUFFER + 64),
	CHECK(BUFFER + 64, 0x80000102003b0209ULL), CHECK(BUFFER + 64 + 8, 0x0103010000040932ULL),
	CHECK(BUFFER + 64 + 16, 0x0100011121090001ULL), CHECK(BUFFER + 64 + 24, 0x0803810507004022ULL),
	CHECK(BUFFER + 64 + 32, 0x0301000104090a00ULL), CHECK(BUFFER + 64 + 40, 0x0001112109000000ULL),
	CHECK(BUFFER + 64 + 48, 0x03820507003f2201ULL),
	CHECK(BUFFER + 64 + 56, 0x0a0006),
	SETUP_AT(CONTROL + 192, 0x10900), TRB(CONTROL + 208, 0, 0, STATUS, CYCLE | IN | IOC), BELL(1),
	HID_CTX, RUN(3, CONFIGURE), CHECK(OUTPUT + 8, 0x1800000100000000ULL),
	CHECK(OUTPUT + 3 * 64, 0x0008003800020001ULL), CHECK(OUTPUT + 5 * 64, 0x0006003800030001ULL),
	PUT64(INPUT + 64 + 8, 0xabcd0000ULL), PUT64(INPUT + 64, 0x1004008000000ULL),
	FLAGS(0, 3), EP_CTX(1, 4, 16, 0, CONTROL | 1), RUN(4, EVALUATE),
	CHECK(OUTPUT + 64, 0x0010002000000001ULL), CHECK(OUTPUT + 8, 0x18000001abc00000ULL),
	DO(5, CONFIGURE, 1, 0, 0, BLOCK), CHECK(OUTPUT + 8, 0x10000001abc00000ULL),
	RUN(6, RESET_DEVICE), CHECK(OUTPUT + 8, 0x08000000abc00000ULL),
	W(PORT, CHANGES | 16), RUN(7, ADDRESS), RUN(8, DISABLE), CHECK(OUTPUT + 8, 0xabcd0000)
};

static const PartStep f07[] = {
	HID, TRB(KEYS, BUFFER, 8, NORMAL, CYCLE | IOC), TRB(KEYS + 16, BUFFER + 8, 8, NORMAL, CYCLE | IOC),
	TRB(MOUSE, BUFFER + 16, 6, NORMAL, CYCLE | IOC), TRB(MOUSE + 16, BUFFER + 24, 6, NORMAL, CYCLE | IOC),
	BELL(3), BELL(5), T(0, 500), PRESS(4), PRESS(0xe1), MOVE(10, 20, 0, 0), MOVE(30, 40, 0, 0),
	MOVE(50, 60, 1, 2), T(499, 1), CHECK(BUFFER, 0), T(1, 500), CHECK(BUFFER, 0x40000),
	CHECK(BUFFER + 16, 0), T(500, 500), CHECK(BUFFER + 8, 0x40002), CHECK(BUFFER + 16, 0x28001e00),
	T(500, 500), T(500, 1000), CHECK(BUFFER + 24, 0x02003c003201ULL), T(1000, -1),
	TRANSFER(5, 3, KEYS, 1, 0), TRANSFER(6, 3, KEYS + 16, 1, 0), TRANSFER(7, 5, MOUSE, 1, 0),
	TRANSFER(8, 5, MOUSE + 16, 1, 0), T(500, -1)
};

#define GET(at) SETUP_AT(at, 0x0040000001000680ULL)
#define IN_DATA_AT(at, size, flags) TRB(at, BUFFER, size, DATA, CYCLE | IN | (flags))
static const PartStep f08[] = {
	READY, GET(CONTROL), IN_DATA_AT(CONTROL + 16, 64, 0), BELL(1), CHECK(A + 48, 0),
	GET(CONTROL + 32), IN_DATA_AT(CONTROL + 48, 64, IOC), BELL(1), TRANSFER(3, 1, CONTROL + 48, 13, 46),
	GET(CONTROL + 64), IN_DATA_AT(CONTROL + 80, 64, SHORT | CHAIN),
	TRB(CONTROL + 96, BUFFER, 8, NORMAL, CYCLE | CHAIN | IOC),
	TRB(CONTROL + 112, 0x123456789abcdef0ULL, 0, EVENT_DATA, CYCLE | IOC | CHAIN),
	TRB(CONTROL + 128, 0x7654, 0, EVENT_DATA, CYCLE | IOC | CHAIN),
	TRB(CONTROL + 144, BUFFER, 8, NORMAL, CYCLE | IOC), BELL(1),
	TRANSFER(4, 1, CONTROL + 80, 13, 46), TRANSFER(5, 1, CONTROL + 96, 13, 46),
	EVENT(A + 96, 0x123456789abcdef0ULL, 13, 18, 0x01018005), TRANSFER(7, 1, CONTROL + 144, 13, 46),
	GET(CONTROL + 160), IN_DATA_AT(CONTROL + 176, 3, IOC | CHAIN),
	TRB(CONTROL + 192, OTHER, 0, LINK, CYCLE | IOC | TOGGLE),
	TRB(OTHER, BUFFER + 32, 15, NORMAL, CHAIN | IOC), TRB(OTHER + 16, 0x8765, 0, EVENT_DATA, IOC),
	TRB(OTHER + 32, 0, 0, STATUS, CYCLE), BELL(1), CHECK(BUFFER + 32, 0x0100000800000002ULL),
	TRANSFER(8, 1, CONTROL + 176, 1, 0), TRANSFER(9, 1, CONTROL + 192, 1, 0),
	TRANSFER(10, 1, OTHER, 1, 0), EVENT(A + 176, 0x8765, 1, 18, 0x01018005),
	TRB(OTHER + 32, 0, 0, STATUS, 0), TRB(OTHER + 48, 0, 0, NOP, IOC),
	TRB(OTHER + 64, 0, 0, 48, IOC), TRB(OTHER + 80, 0, 0, NOP, CYCLE), BELL(1),
	TRANSFER(12, 1, OTHER + 48, 1, 0), CHECK(A + 208, 0)
};

static const PartStep f09[] = {
	READY, SETUP_AT(CONTROL, 0x0040000003000680ULL), IN_DATA_AT(CONTROL + 16, 64, IOC), BELL(1),
	TRANSFER(3, 1, CONTROL + 16, 6, 64), CHECK(OUTPUT + 64, 0x0008002000000002ULL),
	BELL(1), DO(2, RESET_EP, 1, 1, 0, 0), DO(3, SET_PTR, 1, 1, OTHER | 1, 0),
	TRB(OTHER, 0, 0, NORMAL, CYCLE), BELL(1), TRANSFER(6, 1, OTHER, 5, 0),
	DO(4, SET_PTR, 1, 1, OTHER + 17, 0), SETUP_AT(OTHER + 16, 0x10500), BELL(1),
	TRANSFER(8, 1, OTHER + 16, 5, 8), DO(5, SET_PTR, 1, 1, OTHER + 33, 0),
	ASK(OTHER + 32, 0x100, 18, BUFFER), CHECK(BUFFER, 0x0800000002000112ULL),
	W(PORT, CHANGES | 0x10060), SETUP_AT(OTHER + 80, 0x10900), BELL(1), TRANSFER(11, 1, OTHER + 80, 4, 8),
	W(PORT, 0x101e0), W(PORT, 0x10000), DO(6, RESET_EP, 1, 1, 0, 0), BELL(1),
	W(PORT, CHANGES | 16), IN_DATA_AT(OTHER + 96, 8, IOC), BELL(1), TRANSFER(15, 1, OTHER + 96, 4, 8)
};

static const PartStep f10[] = {
	HID, TRB(KEYS, BUFFER, 8, NORMAL, CYCLE | IOC), BELL(3), DO(3, STOP_EP, 1, 3, 0, 0),
	TRANSFER(5, 3, KEYS, 26, 8), PRESS(4), BELL(3), T(500, 500), CHECK(BUFFER, 0x40000),
	T(500, -1), DO(4, STOP_EP, 1, 3, 0, 0), TRANSFER(8, 3, KEYS + 16, 27, 0),
	DO(5, SET_PTR, 1, 3, KEYS + 33, 0), RELEASE(4), PRESS(5), TRB(KEYS + 32, BUFFER + 8, 8, NORMAL, CYCLE | IOC),
	TRB(KEYS + 48, BUFFER + 16, 8, NORMAL, CYCLE | IOC), BELL(3), T(500, 500), CHECK(BUFFER + 8, 0),
	CHECK(BUFFER + 16, 0x50000), T(500, -1), DO(6, STOP_EP, 1, 3, 0, 0),
	TRB(MOUSE, BUFFER, 6, SETUP, CYCLE), BELL(5), TRB(CONTROL + 32, 0, 0, STATUS, CYCLE | IN), BELL(1),
	DO(7, SET_PTR, 1, 5, MOUSE + 17, 0), DO(8, RESET_EP, 1, 1, 0, 0), BELL(1), BELL(5)
};

static const PartStep f11[] = {
	BOOT(128), RUN(0, ADDRESS), DO(1, DISABLE, 9, 0, 0, 0), DO(2, ENABLE, 0, 0, 0, 0),
	RUN(3, CONFIGURE), RUN(4, EVALUATE), RUN(5, RESET_DEVICE), DO(6, RESET_EP, 1, 0, 0, 0),
	DO(7, STOP_EP, 1, 2, 0, 0), DO(8, SET_PTR, 1, 1, 0, 0), FLAGS(0, 1), RUN(9, ADDRESS),
	FLAGS(0, 3), SLOT_CTX(1, 0), EP_CTX(1, 4, 8, 0, CONTROL | 1), RUN(10, ADDRESS),
	SLOT_CTX(1, 1), PUT64(INPUT + 64, 0x1000008000001ULL), RUN(11, ADDRESS),
	SLOT_CTX(1, 1), EP_CTX(1, 7, 8, 0, CONTROL | 1), RUN(12, ADDRESS),
	EP_CTX(1, 4, 0, 0, CONTROL | 1), RUN(13, ADDRESS), EP_CTX(1, 4, 1025, 0, CONTROL | 1), RUN(14, ADDRESS),
	EP_CTX(1, 4, 8, 0, CONTROL | 1), RUN(15, ADDRESS), RUN(16, ADDRESS),
	FLAGS(0, 0), RUN(17, CONFIGURE), FLAGS(2, 1), RUN(18, CONFIGURE), FLAGS(0, 3), RUN(19, CONFIGURE),
	FLAGS(0, 5), EP_CTX(2, 1, 8, 0, KEYS | 1), RUN(20, CONFIGURE),
	EP_CTX(2, 5, 8, 0, KEYS | 1), RUN(21, CONFIGURE), EP_CTX(2, 4, 8, 0, KEYS | 1), RUN(22, CONFIGURE),
	EP_CTX(2, 0, 8, 0, KEYS | 1), RUN(23, CONFIGURE), EP_CTX(2, 2, 0, 0, KEYS | 1), RUN(24, CONFIGURE),
	EP_CTX(2, 6, 1025, 0, KEYS | 1), RUN(25, CONFIGURE), EP_CTX(2, 2, 8, 0, KEYS | 1), PUT64(INPUT + 192, 0x0008001000000400ULL), RUN(26, CONFIGURE),
	EP_CTX(2, 2, 8, 0, KEYS | 1), RUN(27, CONFIGURE), DO(28, STOP_EP, 1, 2, 0, 0),
	TRB(CMD_AT(29), 0, 1 << 16, SET_PTR, CYCLE | 1 << 24 | 2 << 16), W(DB, 0),
	DO(30, STOP_EP, 1, 2, 0, 0), DO(31, RESET_EP, 1, 2, 0, 0),
	FLAGS(4, 5), EP_CTX(2, 3, 8, 31, KEYS | 1), RUN(32, CONFIGURE),
	FLAGS(4, 1), RUN(33, CONFIGURE), DO(34, ENABLE, 0, 0, 0, 0), PUT64(DCBAA + 16, OUTPUT + 0x800),
	FLAGS(0, 3), DO(35, ADDRESS, 2, 0, INPUT, 0),
	COMPLETION(1, 0, 11, 1), COMPLETION(2, 1, 11, 9), COMPLETION(4, 3, 19, 1),
	COMPLETION(7, 6, 5, 1), COMPLETION(10, 9, 17, 1), COMPLETION(16, 15, 1, 1),
	COMPLETION(27, 26, 17, 1), COMPLETION(31, 29, 5, 1), COMPLETION(37, 35, 4, 2)
};

static const PartStep f12[] = {
	W(TABLE, MEM), W(ES, 1), W(CMD, 1), R(STS, 5), Z, RING(15), W(CMD, 1), R(STS, 5), Z,
	PUT64(LIST, MEM), PUT64(LIST + 8, 16), W(TABLE, LIST), W(ES, 1), W(CMD, 1), R(STS, 5), Z,
	BOOT(32), W(CR, MEM | 1), W(DB, 0), R(STS, 0x1d), Z,
	BOOT(32), ENABLED_ONE, W(DC, MEM), RUN(1, ADDRESS), R(STS, 0x1d), Z,
	BOOT(32), ENABLED_ONE, DO(1, ADDRESS, 1, 0, MEM, 0), R(STS, 0x1d), Z,
	BOOT(32), ENABLED_ONE, PUT64(MEM - 128, 3ULL << 32), DO(1, ADDRESS, 1, 0, MEM - 128, 0), R(STS, 0x1d), Z,
	BOOT(32), ENABLED_ONE, PUT64(DCBAA + 8, MEM), RUN(1, ADDRESS), R(STS, 0x1d), Z,
	BOOT(32), ENABLED_ONE, EP_CTX(1, 4, 8, 0, MEM | 1), RUN(1, ADDRESS), BELL(1), R(STS, 0x1d), Z,
	READY, GET(CONTROL), TRB(CONTROL + 16, MEM - 4, 8, DATA, CYCLE | IN), BELL(1),
	TRANSFER(3, 1, CONTROL + 16, 2, 8), R(STS, 24), DO(2, RESET_EP, 1, 1, 0, 0),
	DO(3, SET_PTR, 1, 1, OTHER | 1, 0), TRB(OTHER, MEM, 8, DATA, CYCLE), BELL(1),
	TRANSFER(6, 1, OTHER, 2, 8), R(STS, 24)
};

static const PartStep f13[] = {
	BOOT(32), TRB(COMMANDS, COMMANDS, 0, LINK, CYCLE), W(DB, 0), R(STS, 0x1019), W(STS, 0xffffffff),
	R(STS, 0x1001), Z, READY, TRB(CONTROL, CONTROL, 0, LINK, CYCLE), BELL(1), R(STS, 0x1019), Z,
	READY, TRB(CONTROL, 0, 0, NOP, CYCLE), TRB(CONTROL + 16, CONTROL, 0, LINK, CYCLE),
	BELL(1), T(0, 125), T(125, 125), T(125, 125), PUT64(CONTROL + 8, 0), T(125, -1), Z,
	/* The same with packets and with commands, and no event ring that gets full */
	READY, W(DEQ, OTHER), SETUP_AT(CONTROL, 0x10900), TRB(CONTROL + 16, CONTROL, 0, LINK, CYCLE),
	BELL(1), T(0, 125), T(125, 125), PUT64(CONTROL + 8, 0), T(125, -1), Z,
	BOOT(32), W(DEQ, OTHER), TRB(COMMANDS, 0, 0, NOOP, CYCLE), TRB(COMMANDS + 16, COMMANDS, 0, LINK, CYCLE),
	W(DB, 0), R(STS, 0x1019), R(CMD, 4)
};

static const PartStep f14[] = {
	R(4, 0x08000108), R(0x900, 0x02000402), R(0x908, 0x201), R(0x910, 0x03000002),
	R(0x914, 0x20425355), R(0x918, 0x603), R(0x8000, 0), R(0xc0fc, 0), R(0xd000, 0),
	W(0xc110, 1), W(0xc11c, 2), W(0xc12c, 3), W(0xc200, 4), W(0xc2c0, 5), W(0xc630, 6),
	W(0xc704, 0xffffffff), W64(0xcff8, 0x76543210fedcba98ULL), R(0xc704, 0xbfffffff),
	RAW(READ, 0xcfff, 1, 0x76), RAW(READ, 0xcffa, 2, 0xfedc), RAW(READ, 0xcff8, 8, 0x76543210fedcba98ULL),
	W(0xc120, 7), W(0xc140, 8), W(0xc14c, 9), W(0xc15c, 10), W(0xc600, 11), R(0xc120, 0x5533330b),
	R(0xc140, 0x40000002), R(0xc14c, 5), R(0xc15c, 0), R(0xc600, 0), RAW(WRITE, 0xc100, 2, -1),
	W(CMD, 1), W(0xc704, 0x40000000), R(CMD, 1), R(0xc704, 0), W(CMD, 2),
	R(0xc110, 1), R(0xc11c, 2), R(0xc12c, 3), R(0xc200, 4), R(0xc2c0, 5), R(0xc630, 6),
	W(PORT + 16, 16), R(PORT + 16, 0x2002a0), W(PORT + 32, 0x80000000), R(PORT + 32, 0x2802a0),
	W(PORT + 112, 0x80000010), R(PORT + 112, 0x2802a0), Z, R(0xc110, 0), R(0xcfff - 3, 0)
};

static const PartStep f15[] = {
	R(PORT, 0x2a0), PRESS(4), MOVE(1, 2, 1, 1), BOOT(32), R(PORT, 0x2002a0), ENABLED_ONE,
	RUN(1, ADDRESS), COMPLETION(2, 1, 4, 1), DO(2, ADDRESS, 1, 0, INPUT, BLOCK),
	SETUP_AT(CONTROL, 0x10900), BELL(1), TRANSFER(4, 1, CONTROL, 4, 8), T(0, -1)
};

/* The producer has only two places left at the first short event.
 * Releasing one place at a time exposes both stages of the skip. */
static const PartStep short_td[] = {
	READY, W(DEQ, A + 80), GET(CONTROL), IN_DATA_AT(CONTROL + 16, 64, CHAIN | IOC),
	TRB(CONTROL + 32, 0x1122334455667788ULL, 0, EVENT_DATA, CYCLE | CHAIN | IOC),
	TRB(CONTROL + 48, BUFFER + 64, 8, NORMAL, CYCLE | CHAIN | IOC),
	TRB(CONTROL + 64, 123, 0, EVENT_DATA, CYCLE | IOC), BELL(1), T(0, -1),
	W(DEQ, A + 96), W(DEQ, A + 112), W(DEQ, A + 128), TRANSFER(5, 1, CONTROL + 48, 13, 46),
	CHECK(A + 96, 0)
};

static const PartStep waiting[] = {
	HID, W(DEQ, A + 96), TRB(KEYS, BUFFER, 8, NORMAL, CYCLE | IOC),
	BELL(3), W(PORT, CHANGES | 16), COMMAND(3, NOOP, 0, 0, 0, 0), W(DB, 0),
	W(CMD, 0), T(300, -1), W(CMD, 1), W(DEQ, A + 256), EVENT(A + 80, 0x1000000, 1, 0, 34 << 10 | 1),
	COMPLETION(6, 3, 1, 0), TRANSFER(7, 3, KEYS, 4, 8)
};

static const PartStep partial[] = {
	READY,
	HID_CTX, EP_CTX(3, 6, 8, 0, KEYS | 1), RUN(2, CONFIGURE),
	TRB(KEYS, BUFFER, 12, NORMAL, CYCLE | IOC), {1001, {WRITE, REG(DB + 4, 4), 3}, 0, NULL},
	T(1000, 1000), CHECK(BUFFER, 0x0202020202020202ULL), CHECK(BUFFER + 8, 0),
	T(1000, -1), CHECK(BUFFER, 0x0202020202020202ULL), CHECK(BUFFER + 8, 0x03030303)
};

/* What the device keeps between the packets of a request, each of them after a doorbell of its own */
#define REQUEST(type, code, value, index, size) ((uint64)(size) << 48 | (uint64)(index) << 32 | \
	(uint64)(value) << 16 | (code) << 8 | (type))
#define PACKET(at, value, size, type, flags) TRB(at, value, size, type, CYCLE | (flags)), BELL(1)
#define SET(at, request) PACKET(at, request, 8, SETUP, INLINE), PACKET((at) + 16, 0, 0, STATUS, IN)
#define ASK_FOR(at, request, size, buf) PACKET(at, request, 8, SETUP, INLINE), \
	PACKET((at) + 16, buf, size, DATA, IN), PACKET((at) + 32, 0, 0, STATUS, 0)
/* More than the buffer of a packet holds, which the size of a packet has to prevent */
static const PartStep large[] = {
	READY, PACKET(CONTROL, REQUEST(0x21, 9, 0x200, 0, 1), 8, SETUP, INLINE),
	PACKET(CONTROL + 16, BUFFER, 5000, DATA, IOC), TRANSFER(3, 1, CONTROL + 16, 6, 5000)
};

static const PartStep requests[] = {
	HID, T(20000, -1),
	PACKET(CONTROL + 32, REQUEST(0x21, 9, 0x200, 0, 1), 8, SETUP, INLINE),
	PACKET(CONTROL + 48, 5, 1, DATA, INLINE), PACKET(CONTROL + 64, 0, 0, STATUS, IN),
	ASK_FOR(CONTROL + 80, REQUEST(0xa1, 1, 0x200, 0, 1), 1, BUFFER), CHECK(BUFFER, 5),
	SET(CONTROL + 128, REQUEST(0x21, 10, 0x300, 1, 0)),
	ASK_FOR(CONTROL + 160, REQUEST(0xa1, 2, 0, 1, 1), 1, BUFFER + 8), CHECK(BUFFER + 8, 3),
	ASK_FOR(CONTROL + 208, REQUEST(0xa1, 2, 0, 0, 1), 1, BUFFER + 16), CHECK(BUFFER + 16, 125),
	TRB(MOUSE, BUFFER + 24, 6, NORMAL, CYCLE | IOC), BELL(5), R(DEQ, A | 8), CHECK(MOUSE, BUFFER + 24),
	SET(CONTROL + 256, REQUEST(2, 3, 0, 0x81, 0)),
	ASK_FOR(CONTROL + 288, REQUEST(0x82, 0, 0, 0x81, 2), 2, BUFFER + 32), CHECK(BUFFER + 32, 1),
	SET(CONTROL + 336, REQUEST(2, 1, 0, 0x81, 0)), SET(CONTROL + 368, REQUEST(0x21, 11, 0, 0, 0)),
	ASK_FOR(CONTROL + 400, REQUEST(0xa1, 3, 0, 0, 1), 1, BUFFER + 40), CHECK(BUFFER + 40, 0),
	TRB(KEYS, BUFFER + 48, 8, NORMAL, CYCLE | IOC), BELL(3), CHECK(A + 80, KEYS)
};

static const PartStep directions[] = {
	READY, GET(CONTROL), IN_DATA_AT(CONTROL + 16, 8, CHAIN), BELL(1),
	TRB(CONTROL + 32, BUFFER + 8, 10, NORMAL, CYCLE | CHAIN | IOC),
	TRB(CONTROL + 48, 0, 0, STATUS, CYCLE), BELL(1), CHECK(BUFFER + 8, 0x0000010000010000ULL),
	SETUP_AT(CONTROL + 64, 0x10900), TRB(CONTROL + 80, 0, 0, STATUS, CYCLE | IN), BELL(1),
	SETUP_AT(CONTROL + 96, 0x0001000002000921ULL), TRB(CONTROL + 112, 0x1f, 1, DATA, CYCLE | CHAIN | INLINE),
	BELL(1), TRB(CONTROL + 128, 0, 0, NORMAL, CYCLE | IOC), BELL(1)
};

static const PartStep registers[] = {
	BOOT(32), W(0x34, 0x5678), W(0x524, 42), W(PORT + 4, 42), W(PORT + 12, 10), W(PORT, 0x8000000),
	W(IMAN, 2), R(CMD, 5), R(STS, 24), R(0x34, 0x5678), R(0x524, 42), R(PORT + 4, 42),
	R(PORT + 12, 10), R(PORT, 0x8200603), R(IMAN, 3), R(ES, 1), R(TABLE, LIST), R(DEQ, A + 8),
	R(DC, DCBAA), R(CONFIG, 8), W(IMAN, 3), W(DEQ, A + 24), R(IMAN, 2),
	W(CMD, 0), {1000, {WRITE, REG(CMD, 4), 1}, 0, NULL}, {125, {READ, REG(INDEX, 4), 0}, 1, NULL},
	W(CMD, 0), R(INDEX, 1), W(CMD, 1), R(INDEX, 1), W(CR, COMMANDS | 1), W(DB, 0), R(CR, 8)
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", GENERIC, f01), PART_SCRIPT("F02", GENERIC, f02), PART_SCRIPT("F03", GENERIC, f03),
	PART_SCRIPT("F04", GENERIC, f04), PART_SCRIPT("F05", GENERIC, f05), PART_SCRIPT("F06", GENERIC, f06),
	PART_SCRIPT("F07", GENERIC, f07), PART_SCRIPT("F08", GENERIC, f08), PART_SCRIPT("F09", GENERIC, f09),
	PART_SCRIPT("F10", GENERIC, f10), PART_SCRIPT("F11", GENERIC, f11), PART_SCRIPT("F12", GENERIC, f12),
	PART_SCRIPT("F13", GENERIC, f13), PART_SCRIPT("F14", DWC3, f14), PART_SCRIPT("F15", EMPTY, f15),
	PART_SCRIPT("DWC3 host", DWC3, f06), PART_SCRIPT("DWC3 input", DWC3, f07),
	PART_SCRIPT("short TD", GENERIC, short_td), PART_SCRIPT("waiting", GENERIC, waiting),
	PART_SCRIPT("partial", PARTIAL, partial), PART_SCRIPT("directions", GENERIC, directions),
	PART_SCRIPT("registers", GENERIC, registers), PART_SCRIPT("requests", GENERIC, requests),
	PART_SCRIPT("large", GENERIC, large)
};

static std_bool moment(const F *f, unsigned n)
{
	const Controller *x = &f->x;
	const Slot *s = &x->slot[0];
	const End *ep = &s->ep[0];
	const Port *p = &x->port[0];
	switch (n) {
	case 1: return s->ep[2].rung && s->ep[4].rung && s->ep[2].next != s->ep[4].next;
	case 2: return s->ep[2].done == 8 && s->ep[2].rung;
	case 3: return p->owed && x->cr_rung && s->ep[2].rung && running(f);
	case 4: return x->ehb && f->line;
	case 5: return ep->state == HALTED && s->ep[2].state == STOPPED && s->ep[4].state == ERROR;
	case 6: return s->state == FREE;
	case 7: return p->link == 3;
	case 8: return !running(f) && x->cr_rung && s->ep[2].rung;
	case 9: return x->event.seg == 1 && !x->event.pcs;
	case 10: return ep->skip == 1;
	case 11: return ep->dir == IN_DATA && ep->sum && !ep->rung;
	case 12: return x->ehb && !f->line;
	case 13: return s->state == ENABLED;
	case 14: return s->state == DEFAULT;
	case 15: return s->state == ADDRESSED;
	case 16: return s->state == CONFIGURED;
	case 17: return p->link == 15;
	case 18: return ep->skip == 2;
	case 19: return ep->dir == OUT_DATA && ep->sum && !ep->rung;
	default: return FALSE;
	}
}

static std_bool s01(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 1);
}

static std_bool s02(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 2);
}

static std_bool s03(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 3);
}

static std_bool s04(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 4);
}

static std_bool s05(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 5);
}

static std_bool s06(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 6);
}

static std_bool s07(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 7);
}

static std_bool s08(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 8);
}

static std_bool s09(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 9);
}

static std_bool s10(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 10);
}

static std_bool s11(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 11);
}

static std_bool s12(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 12);
}

static std_bool s13(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 13);
}

static std_bool s14(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 14);
}

static std_bool s15(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 15);
}

static std_bool s16(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 16);
}

static std_bool s17(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 17);
}

static std_bool s18(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 18);
}

static std_bool s19(const void *f, const PartEvent *e, uint64 t)
{
	(void)e;
	(void)t;
	return moment(f, 19);
}


static std_bool any(const void *context) { return context != NULL; }
static std_bool quiet(const void *context) { return !((const F *)context)->line; }
static std_bool active(const void *context) { return running(context); }
static std_bool empty(const void *context) { return !present(context, 1); }
static std_bool there(const void *context) { return present(context, 1); }
static std_bool free_slot(const void *context) { return moment(context, 6); }
static std_bool addressed(const void *context) { return moment(context, 15); }
static std_bool too_large(const void *context)
{
	const F *f = context;
	return addressed(f) && number(f->ram + CONTROL + 24, 4) == 5000 && f->x.slot[0].ep[0].trb == CONTROL + 16;
}
static std_bool unowed(const void *context) { return !((const F *)context)->x.port[0].changes; }

static const PartBad bad[] = {
	{"C01", "line", 1, quiet}, {"C02", "x.cr", 1, any}, {"C02", "x.erdp", 1, any},
	{"C02", "x.dcbaa", 32, any}, {"C02", "x.erst", 32, any},
	{"C03", "x.config", 9, any}, {"C03", "x.ersz", 17, any}, {"C03", "x.seg", 15, any},
	{"C04", "x.start", UINT64_MAX, active}, {"C05", "x.ports.on", 1, empty}, {"C06", "x.ports.link", 5, there},
	{"C07", "x.slots.port", 1, free_slot}, {"C08", "x.slots.address", 2, addressed},
	{"C09", "x.slots.endpoints.state", 0, addressed}, {"C10", "x.slots.endpoints.mps", 0, addressed}, {"C10", "x.slots.endpoints.mps", 60000, too_large},
	{"C10", "x.slots.endpoints.type", 2, addressed}, {"C10", "x.slots.endpoints.trb", 1, addressed},
	{"C11", "x.slots.endpoints.rung", 1, free_slot}, {"C12", "x.slots.endpoints.done", LEN + 1, addressed},
	{"C12", "x.slots.endpoints.left", 1, addressed}, {"C13", "x.ports.owed", 1, unowed}
};

#define ONLY_COMPARED "no harm: only compared or read back. It keeps the conditions of X"
#define FROM_MEMORY "no harm: it leads to a place in memory, and each access checks that"
static const PartNeedless needless[] = {
	{"limit x.cmd", ONLY_COMPARED}, {"limit x.sts", ONLY_COMPARED}, {"limit told", ONLY_COMPARED},
	{"limit x.ersz", FROM_MEMORY}, {"limit x.seg", FROM_MEMORY},
	{"refuse xHCI event segment outside the table", FROM_MEMORY},
	{"limit x.ports.link", ONLY_COMPARED}, {"limit x.ports.changes", ONLY_COMPARED},
	{"limit x.slots.state", ONLY_COMPARED}, {"limit x.slots.port", ONLY_COMPARED},
	{"limit x.slots.address", ONLY_COMPARED}, {"limit x.slots.endpoints.state", ONLY_COMPARED},
	{"limit x.slots.endpoints.type", ONLY_COMPARED}, {"limit x.slots.endpoints.dir", ONLY_COMPARED},
	{"limit x.slots.endpoints.skip", ONLY_COMPARED},
	{"limit x.slots.endpoints.interval", "a shift by too much, but only 2 of 248 endpoints use it, so no run meets it"},
	{"limit x.slots.endpoints.done", FROM_MEMORY}, {"limit x.slots.endpoints.sum", ONLY_COMPARED},
	{"limit x.slots.endpoints.left", ONLY_COMPARED},
	{"refuse xHCI transfer without a running endpoint or a packet size", "no harm, but the transfer never ends"},
	{"refuse an impossible USB request", "the test of bcm2835_usb shows the harm"}
};

static PartEvent reg_event(PartRandom *r, const F *f)
{
	static const unsigned regs[] = {0, 4, 0x10, CMD, STS, 0x34, CR, CR + 4, DC, DC + 4, CONFIG,
		PORT, PORT + 4, PORT + 12, PORT + 32, INDEX, IMAN, 0x524, ES, TABLE, TABLE + 4, DEQ, DEQ + 4,
		DB, DB + 4, DB + 8, 0x900, 0x910, 0x8000, 0xc120, 0xc704, 0xcfff};
	static const uint32 port_values[] = {CHANGES, 16, CHANGES | 16, 2, 0x10060, 0x101e0, 0x10000, 0x80000000};
	static const uint32 run_values[] = {1, 5, 0, 0x200, 0xc05, 2};
	unsigned at = PART_PICK(r, regs);
	unsigned size = part_random(r, 16);
	size = size < 12 ? 4 : 1U << (size - 12);
	uint32 v = part_random(r, UINT32_MAX);
	if (part_random(r, 2)) {
		return (PartEvent){READ, REG(at, size), 0};
	}
	switch (at) {
	case CMD: v = PART_PICK(r, run_values); break;
	case PORT:
	case PORT + 32: v = PART_PICK(r, port_values); break;
	case CR: v = part_random(r, 8) ? COMMANDS | 1 : 2; break;
	case DC: v = DCBAA; break;
	case DC + 4:
	case CR + 4:
	case TABLE + 4:
	case DEQ + 4: v = 0; break;
	case CONFIG: v = part_random(r, 10); break;
	case IMAN: v &= 3; break;
	case TABLE: v = LIST; break;
	case ES: v = part_random(r, 3); break;
	case DEQ:
		v = A + 16 * part_random(r, 32);
		v |= f->x.ehb ? 8 : 0;
		break;
	case DB: v = 0; break;
	case DB + 4: v = part_random(r, 8); break;
	default: break;
	}
	return (PartEvent){WRITE, REG(at, size), v};
}

static PartEvent ring_event(PartRandom *r, const F *f)
{
	static const unsigned commands[] = {ENABLE, ADDRESS, DISABLE, CONFIGURE, EVALUATE, RESET_EP, STOP_EP,
		SET_PTR, RESET_DEVICE, NOOP, 0, 18, 48, 63};
	static const unsigned types[] = {NORMAL, SETUP, DATA, STATUS, LINK, EVENT_DATA, NOP, 0, 48};
	static const uint64 requests[] = {0x10900, 0x10500, 0x0012000001000680ULL, 0x0040000002000680ULL,
		0x0040000003000680ULL, 0x0001000002000921ULL};
	unsigned d = part_random(r, 4);
	d = d == 2 ? 5 : d == 3 ? 3 : d;
	const End *ep = d ? &f->x.slot[0].ep[d - 1] : NULL;
	uint64 at = d ? ep->trb : f->x.cr;
	unsigned cycle = d ? ep->cycle : f->x.cr_cycle;
	if (!at || !fits(at, 16)) {
		return (PartEvent){WRITE, REG(DB + 4, 4), d};
	}
	unsigned action = part_random(r, 5);
	if (!action) {
		return (PartEvent){WRITE, REG(d ? DB + 4 : DB, 4), d};
	}
	if (action == 1) {
		uint64 value = d ? BUFFER : INPUT;
		if (d == 1) {
			value = PART_PICK(r, requests);
		}
		if (part_random(r, 8) == 0) {
			value = MEM;
		}
		return (PartEvent){PUT, at, value};
	}
	unsigned flags = part_random(r, 1024);
	unsigned type = d ? PART_PICK(r, types) : PART_PICK(r, commands);
	unsigned size = part_random(r, 32);
	flags = (flags & (IOC | SHORT | CHAIN | BLOCK)) | cycle | type << 10;
	if (!d) {
		unsigned slot = part_random(r, 4);
		unsigned target = part_random(r, 6);
		flags |= (slot ? 1U : 9U) << 24 | target << 16;
		size = 0;
	} else if (type == DATA || type == STATUS) {
		flags |= IN;
	}
	return (PartEvent){PUT, at + 8, (uint64)flags << 32 | size};
}

static PartEvent event(PartRandom *r, const void *context)
{
	const F *f = context;
	unsigned pick = part_random(r, 100);
	if (pick < 12) {
		unsigned u = 4 + part_random(r, 8);
		return (PartEvent){KEY, u, !f->keys.held[u]};
	}
	if (pick < 20) {
		unsigned x = part_random(r, 40000);
		unsigned y = part_random(r, 40000);
		unsigned buttons = part_random(r, 8);
		return (PartEvent){POINTER, (uint64)y << 32 | x, buttons};
	}
	if (pick < 24) {
		return (PartEvent){TICK, 0, 0};
	}
	if (pick < 27) {
		return (PartEvent){RESET, 0, 0};
	}
	if (pick < 35) {
		static const unsigned addresses[] = {INPUT, INPUT + 64, INPUT + 128, INPUT + 256, INPUT + 384,
			DCBAA + 8, LIST, LIST + 8, LIST + 16, LIST + 24};
		unsigned at = PART_PICK(r, addresses);
		uint64 value = part_random(r, UINT32_MAX);
		return (PartEvent){PUT, at, value};
	}
	if (pick < 75) {
		return ring_event(r, f);
	}
	return reg_event(r, f);
}

int main(int argc, char **argv)
{
	static const AthrillDeviceStateOps state = {
		ATHRILL_STATE_ABI, sizeof(state), "xhci", 1, NULL, fields, NULL, NULL
	};
	static const uint32 waits[] = {0, 0, 1, 124, 125, 500, 1000, 500000};
	static const PartStep begin[] = {HID, W(IMAN, 2)};
	static const char *const checks[] = {"told", NULL};
	static const PartMoment moments[] = {
		{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04 high", s04}, {"S04 low", s12}, {"S05", s05},
		{"S06 free", s06}, {"S06 enabled", s13}, {"S06 default", s14}, {"S06 addressed", s15},
		{"S06 configured", s16}, {"S07 suspended", s07}, {"S07 resuming", s17}, {"S08", s08},
		{"S09", s09}, {"S10 before", s10}, {"S10 after", s18}, {"S11 in", s11}, {"S11 out", s19}
	};
	const PartCheck check = {
		.name = "xhci", .state = &state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = saved_x, .due = due, .conditions = conditions, .lines = line_names,
		.line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless),
		.checks = checks, .runs = 8, .steps = 120, .broken = 1000
	};
	return part_check_main(&check, argc, argv);
}
