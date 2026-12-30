/* docs/design/state/stm32-fdcan.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, RESET, READ, READ_NULL, WRITE, HANDLER, RAM, FAIL, RECEIVE, REPLY };
enum { BUS, ALONE, UNEVEN, CONFIG_COUNT };	/* UNEVEN: no bus either, and a kernel clock of 12 MHz for 8 MHz of the machine */
enum { BASE = 0x4000, RAM_AT = 0x8000, WORDS = 1024, SLOTS = 32 };
enum { STARTED = ATHRILL_DEVICE_BUS_STARTED, SENT, MISSED, CANCELLED, LOST };

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

/* A frame. In a of RECEIVE: the identifier, flags from bit 29, the length from bit 40. Its bytes are 1, 2, 3... b: the start */
enum { EXTENDED = 1, REMOTE = 2, FD = 4, FAST = 8 };
#define FRAME(id, flags, length) ((uint64)(id) | (uint64)(flags) << 29 | (uint64)(length) << 40)
#define UNKNOWN UINT64_MAX
typedef struct {
	uint32 id;
	std_bool ext, rtr, fd, fast, once;
	uint32 length;		/* that it asks for or has */
	uint8 data[64];
} Form;

static Form form_of(uint64 a)
{
	Form f = {.id = (uint32)a & 0x1fffffffU, .ext = (a >> 29 & EXTENDED) != 0U, .rtr = (a >> 29 & REMOTE) != 0U, .fd = (a >> 29 & FD) != 0U,
		.fast = (a >> 29 & FAST) != 0U, .length = (uint32)(a >> 40)};
	for (uint32 i = 0; i < f.length && !f.rtr; i++) {
		f.data[i] = (uint8)(i + 1U);
	}
	return f;
}

/* The message RAM, the bus and the interrupt controller, the same in F and in the world */
typedef struct {
	uint32 ram[WORDS];
	uint32 fail;		/* the word that cannot be used, and 1. 0: all can */
	uint32 active;		/* the interrupts whose handler runs */
	uint64 tag;		/* the next one */
	uint64 start;		/* of the frame that is given */
} Outside;

static sint32 ram(Outside *o, uint64 offset, uint32 *value, std_bool write)
{
	if (write) {
		part_output('m', offset);
		part_output('w', *value);
	}
	if (offset / 4U >= WORDS || o->fail == offset / 4U + 1U) {
		return -1;
	}
	if (write) {
		o->ram[offset / 4U] = *value;
	} else {
		*value = o->ram[offset / 4U];
	}
	return 0;
}

static uint64 submit(Outside *o, uint64 from, uint64 clocks, const Form *f)
{
	part_output('s', from);
	part_output('n', clocks);
	part_output('f', f->id | (uint64)(f->ext | f->rtr << 1 | f->fd << 2 | f->fast << 3 | f->once << 4) << 29 | (uint64)f->length << 40);
	for (uint32 i = 0; i < f->length && !f->rtr; i += 4U) {
		uint32 word = 0;
		for (uint32 k = i; k < i + 4U && k < f->length; k++) {
			word |= (uint32)f->data[k] << (8U * (k - i));
		}
		part_output('d', word);
	}
	return o->tag++;
}

/* The world around the model */

typedef struct {
	void *host;
	unsigned config;
	uint64 now;
	Outside o;
	const AthrillDeviceBusListenerOps *listener;
	void *listening;
	AthrillDeviceNode node;
} World;

static uint64 time_now(void *context) { part_touch(); return ((World *)context)->now; }
static uint64 frequency(void *context) { (void)context; part_touch(); return 8000000U; }
static std_bool irq_is_active(void *context, AthrillDeviceIrqLine line)
{
	part_touch();
	return (((World *)context)->o.active >> line.value & 1U) != 0U;
}
static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	part_output(high ? 'i' : 'I', line.value);
	return 0;
}
static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	part_touch();
	return size == 4U ? ram(&((World *)context)->o, address - RAM_AT, data, FALSE) : -1;
}
static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	uint32 value;
	memcpy(&value, data, sizeof(value));
	return size == 4U ? ram(&((World *)context)->o, address - RAM_AT, &value, TRUE) : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	part_touch();
	*value = RAM_AT;
	return strcmp(name, "message-ram-reg") == 0 && index == 0U ? 0 : -1;
}
static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	part_touch();
	*address = BASE;
	*size = 0x400;
	return index == 0U ? 0 : -1;
}
static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	line->value = index;
	return 0;
}
static sint32 get_fixed_clock(void *context, uint32 index, uint64 *hz)
{
	(void)index;
	*hz = ((World *)context)->config == UNEVEN ? 12000000U : 8000000U;
	return 0;
}
static sint32 bus_connect(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *listener, void *instance)
{
	World *w = context;
	part_touch();
	w->listener = listener;
	w->listening = instance;
	return kind == ATHRILL_DEVICE_BUS_CAN && w->config == BUS;
}
static uint64 bus_submit(void *context, uint64 from, uint64 clocks, const AthrillDeviceBusFrame *frame)
{
	const AthrillDeviceBusCan *can = &frame->as.can;
	Form f = {.id = can->id, .ext = can->extended, .rtr = can->remote, .fd = can->fd, .fast = can->bit_rate_switch, .once = can->single_shot,
		.length = can->remote ? can->length : frame->size};
	if (!can->remote) {
		memcpy(f.data, frame->data, frame->size);
	}
	return submit(&((World *)context)->o, from, clocks, &f);
}
static void bus_cancel(void *context, uint64 tag) { (void)context; part_output('c', tag); }
static void bus_set_state(void *context, uint32 state) { (void)context; part_output('u', state); }
static uint64 bus_frame_start(void *context) { part_touch(); return ((World *)context)->o.start; }
static void wake(void *context) { (void)context; part_wake(); }

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target), .time_now = time_now,
		.time_frequency_hz = frequency, .irq_set = irq_set, .irq_is_active = irq_is_active, .memory_read = memory_read, .memory_write = memory_write
	};
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = get_u32, .get_reg = get_reg };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .get_fixed_clock = get_fixed_clock, .bus_connect = bus_connect,
		.bus_submit = bus_submit, .bus_cancel = bus_cancel, .bus_set_state = bus_set_state, .bus_frame_start = bus_frame_start,
		.request_tick = wake
	};
	const AthrillDeviceModelOps *model = &athrill_device_stm32_fdcan_model;
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->o.start = UNKNOWN;
	w->node = (AthrillDeviceNode){ .path = "/can", .matched_compatible = "st,stm32h7-fdcan", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->host) != 0 || model->connect(w->host, &connect) != 0 || model->reset(w->host) != 0) {
		part_fail("cannot create the part");
	}
	return w;
}

static void close_world(void *world)
{
	athrill_device_stm32_fdcan_model.destroy(((World *)world)->host);
	free(world);
}

static void *instance_of(void *world) { return ((World *)world)->host; }
static void carry(void *from, void *to) { ((World *)to)->o = ((World *)from)->o; }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	const AthrillDeviceModelOps *model = &athrill_device_stm32_fdcan_model;
	uint64 slot = 0;
	w->now = clock;
	switch (e->op) {
	case TICK: {
		AthrillDeviceTickResult result = {.next_event_interval = ATHRILL_DEVICE_NO_EVENT};
		(void)model->tick(w->host, clock, &result);
		if (result.contract != ATHRILL_DEVICE_TICK_DEADLINE) {
			part_output('y', 0);
		}
		return result.next_event_interval == ATHRILL_DEVICE_NO_EVENT ? UINT64_MAX : result.next_event_interval;
	}
	case RESET:
		return (uint64)(int64_t)model->reset(w->host);
	case READ:
	case READ_NULL:
		return model->mmio->read(w->host, BASE + offset_of(e), size_of(e), e->op == READ ? &slot : NULL) == 0 ? slot : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->host, BASE + offset_of(e), size_of(e), e->b);
	case HANDLER:
		w->o.active = (uint32)e->a;
		return 0;
	case RAM:
		w->o.ram[e->a / 4U] = (uint32)e->b;
		return 0;
	case FAIL:
		w->o.fail = (uint32)e->a;
		return 0;
	case RECEIVE: {
		Form f = form_of(e->a);
		AthrillDeviceBusFrame frame = {.data = f.data, .size = f.rtr ? 0U : f.length};
		frame.as.can = (AthrillDeviceBusCan){.id = f.id, .extended = f.ext, .remote = f.rtr, .fd = f.fd, .bit_rate_switch = f.fast,
			.length = f.rtr ? f.length : 0U};
		w->o.start = e->b;
		w->listener->received(w->listening, clock, &frame);
		w->o.start = UNKNOWN;
		return 0;
	}
	default:
		w->listener->send_event(w->listening, clock, e->a, (AthrillDeviceBusEventKind)e->b);
		return 0;
	}
}

/* F */

enum { N1 = 1, N2 = 2, N3 = 4, N4 = 8, N5 = 16, N6 = 32, N7 = 64, N8 = 128 };
enum { DBTP = 0xc, TEST = 0x10, RWD = 0x14, CCCR = 0x18, NBTP = 0x1c, TSCC = 0x20, TSCV = 0x24, TOCC = 0x28, TOCV = 0x2c, ECR = 0x40, PSR = 0x44,
	TDCR = 0x48, IR = 0x50, IE = 0x54, ILS = 0x58, ILE = 0x5c, GFC = 0x80, SIDFC = 0x84, XIDFC = 0x88, XIDAM = 0x90, HPMS = 0x94, NDAT1 = 0x98,
	NDAT2 = 0x9c, RXF0C = 0xa0, RXF0S = 0xa4, RXF0A = 0xa8, RXBC = 0xac, RXF1C = 0xb0, RXF1S = 0xb4, RXF1A = 0xb8, RXESC = 0xbc, TXBC = 0xc0,
	TXFQS = 0xc4, TXESC = 0xc8, TXBRP = 0xcc, TXBAR = 0xd0, TXBCR = 0xd4, TXBTO = 0xd8, TXBCF = 0xdc, TXBTIE = 0xe0, TXBCIE = 0xe4,
	TXEFC = 0xf0, TXEFS = 0xf4, TXEFA = 0xf8, HIGH = 0x100 };
enum { INIT = 1, CCE = 2, ASM = 4, CSA = 8, CSR = 0x10, MON = 0x20, DAR = 0x40, TESTS = 0x80, FDOE = 0x100, BRSE = 0x200, TXP = 0x4000, LBCK = 0x10 };
#define BIT(n) (1U << (n))
enum { HPM = 8, TC, TCF, TFE, TSW = 16, MRAF, DRX = 19, ELO = 22, EP, EW, PEA = 27, ARA = 29 };

#define LINES(X) X(Z01) X(Z02) X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) X(R07) X(R08) X(R09) X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07) \
	X(V08) X(M01) X(M02) X(M03) X(M04) X(M05) X(M06) X(M07) X(D01) X(D02) X(D03) X(I01) X(T01) X(T02) X(T03) X(T04) X(T05) X(T06) X(T07) \
	X(T08) X(T09) X(T10) X(T11) X(T12) X(T13) X(B01) X(B02) X(B03) X(B04) X(B05) X(B06) X(B07) X(B08) X(B09) X(A01) X(A02) X(A03) X(A04) \
	X(A05) X(A06) X(A07) X(A08) X(A09) X(A10) X(A11) X(A12) X(Q01) X(Q02) X(Q03) X(E01) X(E02) X(E03) X(K01) X(K02) X(K03) X(K04)
PART_LINES(LINES);

typedef struct {
	uint32 get, put, fill;
} Ring;
typedef struct {
	uint32 h, j;
	uint8 data[64];
	std_bool booked, withdrawn, once;
	uint64 tag;
	std_bool latched;	/* only without N4: the time stamp at its start */
	uint32 stamp;
} Slot;
typedef struct {
	unsigned config, known;
	uint64 now;
	Outside o;
	uint32 r[256];
	std_bool synced;
	uint64 normal;
	uint32 tec, cel, lec, dlec, seen;
	uint64 origin, wraps;
	Ring ring[3];		/* Rx 0, Rx 1, events */
	uint32 g, p;
	Slot slot[SLOTS];
	int local;
	uint64 end, begin, pause;	/* begin is only without N4 */
	uint32 told, raised;
	std_bool said_ram, said_fd;
} F;

static uint32 word(const F *f, uint32 o) { return f->r[o / 4U]; }
static std_bool cc(const F *f, uint32 bits) { return (word(f, CCCR) & bits) != 0U; }
static void flag(F *f, uint32 n) { f->r[IR / 4] |= BIT(n); }
static std_bool loop(const F *f) { return (word(f, TEST) & LBCK) != 0U; }
static std_bool ready(const F *f) { return !cc(f, INIT) && f->synced; }
static uint32 least(uint32 a, uint32 b) { return a < b ? a : b; }
static uint32 dedicated(const F *f) { return least(word(f, TXBC) >> 16 & 63U, 32); }
static uint32 shared(const F *f) { return least(word(f, TXBC) >> 24 & 63U, 32U - dedicated(f)); }
static std_bool queue(const F *f) { return (word(f, TXBC) >> 30 & 1U) != 0U; }
static std_bool pending(const F *f, uint32 i) { return (word(f, TXBRP) >> i & 1U) != 0U; }
static std_bool waits(const F *f, uint32 i) { return pending(f, dedicated(f) + i); }
static uint32 ring_size(const F *f, uint32 n) { return n == 2U ? least(word(f, TXEFC) >> 16 & 63U, 32) : least(word(f, n ? RXF1C : RXF0C) >> 16 & 127U, 64); }
static uint32 room(uint32 code) { static const uint32 bytes[] = {8, 12, 16, 20, 24, 32, 48, 64}; return bytes[code & 7U]; }

static uint64 ceil_div(uint64 a, uint64 b) { return a / b + (a % b != 0U); }
enum { RATE = 8000000 };
static uint64 kernel(const F *f) { return f->config == UNEVEN ? 12000000U : 8000000U; }
static uint32 nominal(const F *f) { uint32 v = word(f, NBTP); return ((v >> 16 & 511U) + 1U) * ((v >> 8 & 255U) + (v & 127U) + 3U); }
static uint32 fast(const F *f) { uint32 v = word(f, DBTP); return ((v >> 16 & 31U) + 1U) * ((v >> 8 & 31U) + (v >> 4 & 15U) + 3U); }
static uint64 bits(const F *f, uint32 n) { return ceil_div((uint64)n * nominal(f) * RATE, kernel(f)); }

static uint32 unit(const F *f) { return (word(f, TSCC) & 3U) == 1U ? nominal(f) * ((word(f, TSCC) >> 16 & 15U) + 1U) : 0U; }
static uint64 count(const F *f, uint64 t)
{
	return unit(f) != 0U && t >= f->origin ? (t - f->origin) * kernel(f) / RATE / unit(f) : 0U;
}

static const uint32 lengths[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
static uint32 code_of(uint32 length)
{
	uint32 code = 0;
	while (lengths[code] != length) {
		code++;
	}
	return code;
}

/* The bits of a frame before stuffing */
typedef struct {
	uint8 bit[700];
	uint32 n;
} Line;

static void feed(Line *l, uint32 value, uint32 width)
{
	while (width-- != 0U) {
		l->bit[l->n++] = (uint8)(value >> width & 1U);
	}
}

/* With the stuff bits among the first n */
static uint32 stuffed(const Line *l, uint32 n)
{
	uint32 total = 0, run = 0, last = 2;
	for (uint32 i = 0; i < n; i++) {
		run = l->bit[i] == last ? run + 1U : 1U;
		last = l->bit[i];
		total++;
		if (run == 5U) {
			total++;
			last ^= 1U;
			run = 1;
		}
	}
	return total;
}

static uint64 clocks_of(const F *f, const Form *m)
{
	Line l = {.n = 0};
	uint32 cut = 0, all, slow;
	L(K01);
	feed(&l, 0, 1);
	feed(&l, m->ext ? m->id >> 18 : m->id, 11);
	if (m->ext) {
		feed(&l, 3, 2);
		feed(&l, m->id, 18);
	}
	feed(&l, m->rtr, 1);
	feed(&l, 0, m->ext ? 0 : 1);
	feed(&l, m->fd, 1);
	feed(&l, 0, m->fd || m->ext);
	if (m->fd) {
		feed(&l, m->fast, 1);
		cut = l.n;
		feed(&l, 0, 1);
	}
	feed(&l, code_of(m->length), 4);
	for (uint32 i = 0; i < m->length && !m->rtr; i++) {
		feed(&l, m->data[i], 8);
	}
	if (m->fd) {
		L(K03);
		all = stuffed(&l, l.n) + (m->length <= 16U ? 27U : 32U) + 13U;
	} else {
		uint32 crc = 0;
		L(K02);
		for (uint32 i = 0; i < l.n; i++) {
			crc = (crc << 1 & 0x7fffU) ^ ((crc >> 14 ^ l.bit[i]) ? 0x4599U : 0U);
		}
		feed(&l, crc, 15);
		all = stuffed(&l, l.n) + 13U;
	}
	L(K04);
	slow = m->fast ? stuffed(&l, cut) + 13U : all;
	return ceil_div((ceil_div(slow * 1000000000ULL, kernel(f) / nominal(f)) +
		(m->fast ? ceil_div((all - slow) * 1000000000ULL, kernel(f) / fast(f)) : 0U)) * RATE, 1000000000U);
}

static Form form_in(const F *f, const Slot *s)
{
	Form m = {.ext = s->h >> 30 & 1U, .rtr = s->h >> 29 & 1U, .once = s->once};
	uint32 code = s->j >> 16 & 15U;
	m.id = m.ext ? s->h & 0x1fffffffU : s->h >> 18 & 0x7ffU;
	m.fd = cc(f, FDOE) && (s->j >> 21 & 1U) && !m.rtr;
	m.fast = m.fd && cc(f, BRSE) && (s->j >> 20 & 1U);
	m.length = m.fd ? lengths[code] : least(code, 8);
	memcpy(m.data, s->data, sizeof(m.data));
	return m;
}

static uint32 rank(const F *f, uint32 i)
{
	Form m = form_in(f, &f->slot[i]);
	return m.ext ? (m.id >> 18) << 21 | 3U << 19 | (m.id & 0x3ffffU) << 1 | m.rtr : m.id << 21 | (uint32)m.rtr << 20;
}

static void ram_failed(F *f)
{
	flag(f, MRAF);
	f->said_ram = TRUE;
}

static void interrupts(F *f)
{
	uint32 hot = word(f, IR) & word(f, IE), lines = ((hot & ~word(f, ILS)) != 0U) | ((hot & word(f, ILS)) != 0U) << 1;
	L(I01);
	lines &= word(f, ILE);
	for (uint32 i = 0; i < 2U; i++) {
		if ((lines >> i & 1U) && (!(f->raised >> i & 1U) || !(f->o.active >> i & 1U))) {
			part_output('i', i);
		}
	}
	f->raised = lines;
}

static void count_errors(F *f, uint32 tec)
{
	L(E03);
	if ((f->tec >= 96U) != (tec >= 96U)) {
		flag(f, EW);
	}
	if ((f->tec >= 128U) != (tec >= 128U)) {
		flag(f, EP);
	}
	f->tec = tec;
}

/* Rings */
static int next_place(F *f, uint32 n)
{
	uint32 size = ring_size(f, n);
	if (size == 0U || (f->ring[n].fill == size && !(n < 2U && word(f, n ? RXF1C : RXF0C) >> 31))) {
		L(Q01);
		flag(f, n == 2U ? 15 : 3 + 4 * n);
		return -1;
	}
	return (int)f->ring[n].put;
}

static void take_place(F *f, uint32 n)
{
	Ring *q = &f->ring[n];
	uint32 size = ring_size(f, n), at = n == 2U ? 12U : 4U * n, mark = word(f, n == 2U ? TXEFC : n ? RXF1C : RXF0C) >> 24 & (n == 2U ? 63U : 127U);
	L(Q02);
	flag(f, at);
	q->put = (q->put + 1U) % size;
	if (q->fill == size) {
		q->get = q->put;
		return;
	}
	q->fill++;
	if (q->fill == mark) {
		flag(f, at + 1U);
	}
	if (q->fill == size) {
		flag(f, at + 2U);
	}
}

static void acknowledge(F *f, uint32 n, uint32 index)
{
	uint32 size = ring_size(f, n);
	L(Q03);
	if (size != 0U) {
		f->ring[n].get = (index + 1U) % size;
		f->ring[n].fill = (f->ring[n].put + size - f->ring[n].get) % size;
	}
}

static sint32 ram_write(F *f, uint32 offset, uint32 value) { return ram(&f->o, offset, &value, TRUE); }

/* A frame that passed the line */
static sint32 store(F *f, uint32 start, uint32 index, uint32 code, const Form *m, uint32 second)
{
	uint32 at = (start & 0xfffcU) + index * (8U + room(code)), n = m->rtr ? 0U : least(m->length, room(code));
	L(A12);
	if (ram_write(f, at, (m->ext ? BIT(30) | m->id : m->id << 18) | (uint32)m->rtr << 29) != 0 || ram_write(f, at + 4U, second) != 0) {
		return -1;
	}
	for (uint32 i = 0; i < n; i += 4U) {
		uint32 v = 0;
		for (uint32 k = i; k < n && k < i + 4U; k++) {
			v |= (uint32)m->data[k] << (8U * (k - i));
		}
		if (ram_write(f, at + 8U + i, v) != 0) {
			return -1;
		}
	}
	return 0;
}

static void accept(F *f, const Form *m, uint32 stamp)
{
	enum { NOWHERE = 9 };
	uint32 to = NOWHERE, index = 0, target = 0, stored = 0, limit = m->ext ? least(word(f, XIDFC) >> 16 & 255U, 64) : least(word(f, SIDFC) >> 16 & 255U, 128);
	uint32 x = m->ext ? m->id & word(f, XIDAM) : m->id;
	std_bool matched = FALSE, priority = FALSE, locks = FALSE;
	if (m->rtr && (word(f, GFC) >> (m->ext ? 0 : 1) & 1U)) {
		L(A03);
		return;
	}
	for (uint32 i = 0; i < limit && !matched; i++) {
		uint32 w[2] = {0, 0}, type, action, a, b;
		std_bool hit;
		L(A04);
		if (ram(&f->o, m->ext ? (word(f, XIDFC) & 0xfffcU) + 8U * i : (word(f, SIDFC) & 0xfffcU) + 4U * i, &w[0], FALSE) != 0 ||
			(m->ext && ram(&f->o, (word(f, XIDFC) & 0xfffcU) + 8U * i + 4U, &w[1], FALSE) != 0)) {
			ram_failed(f);
			return;
		}
		type = m->ext ? w[1] >> 30 : w[0] >> 30;
		action = m->ext ? w[0] >> 29 : w[0] >> 27 & 7U;
		a = m->ext ? w[0] & 0x1fffffffU : w[0] >> 16 & 0x7ffU;
		b = m->ext ? w[1] & 0x1fffffffU : w[0] & 0x7ffU;
		if (action == 7U) {
			L(A06);
			hit = x == a && !(word(f, b & 32U ? NDAT2 : NDAT1) >> (b & 31U) & 1U);
		} else {
			L(A05);
			hit = action != 0U && (type == 0U ? a <= x && x <= b : type == 1U ? x == a || x == b : type == 2U ? ((x ^ a) & b) == 0U :
				m->ext && a <= m->id && m->id <= b);
		}
		if (!hit) {
			continue;
		}
		matched = TRUE;
		index = i;
		priority = action >= 4U && action <= 6U;
		if (action == 7U) {
			to = 2;
			target = b & 63U;
			locks = (b >> 9 & 3U) == 0U;
		} else if (action != 3U && action != 4U) {
			to = (action - 1U) % 4U;
		} else {
			L(A08);
		}
	}
	if (!matched && (word(f, GFC) >> (m->ext ? 2 : 4) & 3U) < 2U) {
		L(A07);
		to = word(f, GFC) >> (m->ext ? 2 : 4) & 1U;
	}
	uint32 second = (matched ? index << 24 : BIT(31)) | (uint32)m->fd << 21 | (uint32)m->fast << 20 | code_of(m->length) << 16 | stamp;
	if (to < 2U) {
		int place = next_place(f, to);
		L(A09);
		stored = BIT(6);
		if (place >= 0) {
			const std_bool first = (f->known & N5) != 0U;
			if (first) {
				take_place(f, to);
			}
			if (store(f, word(f, to ? RXF1C : RXF0C), (uint32)place, word(f, RXESC) >> (4U * to), m, second) != 0) {
				ram_failed(f);
				stored = first ? (2U + to) << 6 | (uint32)place : stored;
			} else {
				stored = (2U + to) << 6 | (uint32)place;
				if (!first) {
					take_place(f, to);
				}
			}
		}
	} else if (to == 2U) {
		L(A10);
		if (store(f, word(f, RXBC), target, word(f, RXESC) >> 8, m, second) != 0) {
			ram_failed(f);
		} else if (locks) {
			f->r[(target & 32U ? NDAT2 : NDAT1) / 4] |= BIT(target & 31U);
			flag(f, DRX);
		}
	}
	if (priority) {
		L(A11);
		f->r[HPMS / 4] = (uint32)m->ext << 15 | index << 8 | stored;
		flag(f, HPM);
	}
}

static void good(F *f, const Form *m)
{
	L(E01);
	if (m->fast) {
		f->dlec = 0;
	} else {
		f->lec = 0;
	}
}

/* Sending */
static void withdraw(F *f, uint32 i)
{
	if (f->slot[i].booked && !f->slot[i].withdrawn) {
		L(T10);
		f->slot[i].withdrawn = TRUE;
		part_output('c', f->slot[i].tag);
	}
}

static void move_get(F *f)
{
	uint32 q = shared(f), steps = 0;
	L(T13);
	while (steps < q && !waits(f, f->g) && (steps == 0U || f->g != f->p)) {
		f->g = (f->g + 1U) % q;
		steps++;
	}
	if (steps == q) {
		f->g = f->p;
	}
	if (!waits(f, f->g)) {
		flag(f, TFE);
	}
}

static void finish(F *f, uint32 i, std_bool sent)
{
	std_bool was = pending(f, i), cancelled = !sent || (word(f, TXBCR) >> i & 1U);
	L(B08);
	f->r[TXBRP / 4] &= ~BIT(i);
	f->r[TXBCR / 4] &= ~BIT(i);
	if (sent) {
		f->r[TXBTO / 4] |= BIT(i);
		f->r[IR / 4] |= (word(f, TXBTIE) >> i & 1U) << TC;
	}
	if (cancelled) {
		f->r[TXBCF / 4] |= BIT(i);
		f->r[IR / 4] |= (word(f, TXBCIE) >> i & 1U) << TCF;
	}
	if (was && !queue(f) && i == dedicated(f) + f->g) {
		move_get(f);
	}
}

static std_bool candidate(const F *f, uint32 i) { return pending(f, i) && (i < dedicated(f) || queue(f) || i == dedicated(f) + f->g); }

static void scan(F *f, uint64 t)
{
	std_bool outside = f->config == BUS && !cc(f, MON);
	t = t > f->pause ? t : f->pause;
	L(T07);
	if (!ready(f) || cc(f, ASM) || (cc(f, MON) && !loop(f)) || (!outside && (f->local >= 0 ||
		(!cc(f, DAR) && !loop(f) && f->tec >= 128U && f->lec == 3U && (word(f, IR) >> PEA & 1U))))) {
		return;
	}
	for (uint32 i = 0; i < SLOTS; i++) {
		std_bool free = TRUE;
		if (!candidate(f, i) || f->slot[i].booked) {
			continue;
		}
		L(T08);
		for (uint32 k = 0; k < SLOTS; k++) {
			uint32 mine = rank(f, i), other = k != i && candidate(f, k) ? rank(f, k) : 0U;
			std_bool alone = !outside || cc(f, TXP);
			if (k == i || !candidate(f, k) || !(alone || other == mine)) {
				continue;
			}
			L(T09);
			if (other < mine || (other == mine && k < i)) {
				free = FALSE;
			} else if (f->slot[k].booked) {
				withdraw(f, k);
				free = FALSE;
			}
		}
		if (!free) {
			continue;
		}
		Slot *s = &f->slot[i];
		s->once = cc(f, DAR);
		s->latched = FALSE;
		Form m = form_in(f, s);
		uint64 length = clocks_of(f, &m);
		if (!outside) {
			L(T12);
			f->local = (int)i;
			f->begin = t;
			f->end = t + length;
			return;
		}
		L(T11);
		s->tag = submit(&f->o, t > f->now ? t : f->now, length, &m);
		s->booked = TRUE;
		s->withdrawn = FALSE;
	}
}

/* The frame of slot i has ended at t */
static void ended(F *f, uint32 i, std_bool acknowledged, uint64 t)
{
	Slot *s = &f->slot[i];
	Form m = form_in(f, s);
	uint64 length = clocks_of(f, &m);
	uint32 stamp = count(f, t > length ? t - length : 0U) & 0xffffU;
	std_bool cancelled = (word(f, TXBCR) >> i & 1U) != 0U;
	if (!(f->known & N4)) {
		stamp = s->latched ? s->stamp : f->config == BUS && !cc(f, MON) ? stamp : count(f, f->begin) & 0xffffU;
	}
	if (!acknowledged && !loop(f)) {
		L(B04);
		L(E02);
		f->lec = 3;
		flag(f, PEA);
		if (f->tec < 128U) {
			count_errors(f, f->tec + 8U);
			if (f->cel == 255U) {
				flag(f, ELO);
			} else {
				f->cel++;
			}
		}
		if (s->once || cancelled) {
			finish(f, i, FALSE);
		}
		return;
	}
	L(B05);
	good(f, &m);
	if (s->j >> 23 & 1U) {
		int place = next_place(f, 2);
		L(B06);
		if (place >= 0) {
			uint32 at = (word(f, TXEFC) & 0xfffcU) + 8U * (uint32)place;
			take_place(f, 2);
			if (ram_write(f, at, (s->h & 0x7fffffffU) | (uint32)(f->tec >= 128U) << 31) != 0 || ram_write(f, at + 4U, (s->j & 0xff0f0000U) |
				(cancelled || s->once ? 2U : 1U) << 22 | (uint32)m.fd << 21 | (uint32)m.fast << 20 | stamp) != 0) {
				ram_failed(f);
			}
		}
	}
	if (f->tec != 0U) {
		count_errors(f, f->tec - 1U);
	}
	if (loop(f)) {
		L(B07);
		if (m.fd && !(f->known & N7)) {
			f->seen = 2U | m.fast;
		}
		accept(f, &m, stamp);
	}
	if (cc(f, TXP)) {
		L(B09);
		f->pause = t + bits(f, 2);
	}
	finish(f, i, TRUE);
}

static void advance(F *f)
{
	if (count(f, f->now) >> 16 != f->wraps) {
		L(D01);
		f->wraps = count(f, f->now) >> 16;
		flag(f, TSW);
	}
	if (!cc(f, INIT) && !f->synced && f->now >= f->normal) {
		L(M05);
		f->synced = TRUE;
		scan(f, f->config == BUS ? f->now : f->normal);
	}
	while (f->local >= 0 && f->now >= f->end) {
		uint32 i = (uint32)f->local;
		uint64 t = f->end;
		L(D02);
		f->local = -1;
		ended(f, i, FALSE, t);
		scan(f, t);
	}
}

static void stop(F *f)
{
	L(M04);
	if (f->local >= 0 && !(f->known & N6) && (word(f, TXBCR) >> f->local & 1U)) {
		uint32 i = (uint32)f->local;
		f->local = -1;
		finish(f, i, FALSE);
	}
	f->local = -1;
	f->synced = FALSE;
	for (uint32 i = 0; i < SLOTS; i++) {
		withdraw(f, i);
	}
}

static void settle(F *f)
{
	std_bool busy = f->local >= 0 || word(f, TXBRP) != 0U;
	uint32 state;
	for (uint32 i = 0; i < SLOTS; i++) {
		busy = busy || f->slot[i].booked;
	}
	L(M06);
	if (!cc(f, CSR)) {
		f->r[CCCR / 4] &= ~(uint32)CSA;
	} else if (cc(f, INIT) || !busy) {
		if (!cc(f, INIT)) {
			f->r[CCCR / 4] |= INIT;
			stop(f);
		}
		f->r[CCCR / 4] |= CSA;
	}
	state = ready(f) && !loop(f) ? (cc(f, MON) ? 1U : 3U) : 0U;
	if (f->config == BUS && state != f->told) {
		L(M07);
		f->told = state;
		part_output('u', state);
	}
	interrupts(f);
}

static void forget(F *f)
{
	L(Z02);
	for (uint32 o = TXBRP; o <= TXBCF; o += 4U) {
		f->r[o / 4U] = 0;
	}
	f->r[HPMS / 4] = 0;
	for (uint32 i = 0; i < SLOTS; i++) {
		f->slot[i].booked = FALSE;
	}
	memset(f->ring, 0, sizeof(f->ring));
	f->g = f->p = 0;
}

static void write_cccr(F *f, uint32 v)
{
	uint32 old = word(f, CCCR), open = (old & (INIT | CCE)) == (INIT | CCE), now;
	L(M01);
	now = (v & (INIT | CSR)) | (old & CSA) | (open ? v & 0xf3e4U : (old & 0xf340U) | (old & v & (ASM | MON | TESTS)));
	if ((old & CSA) && !(f->known & N2)) {
		now |= INIT;
	}
	now |= old & v & INIT ? v & CCE : 0U;
	f->r[CCCR / 4] = now;
	L(M02);
	if (!(now & TESTS)) {
		f->r[TEST / 4] = 0;
	}
	if (now & ~old & CCE) {
		forget(f);
	}
	if (now & ~old & INIT) {
		stop(f);
	} else if (old & ~now & INIT) {
		L(M03);
		f->synced = FALSE;
		f->normal = f->now + bits(f, 11);
	}
}

static void restart_stamp(F *f)
{
	for (uint32 i = 0; i < SLOTS; i++) {	/* the frame on the line keeps the stamp of its start */
		if (f->local == (int)i && !f->slot[i].latched && f->begin <= f->now) {
			f->slot[i].latched = TRUE;
			f->slot[i].stamp = count(f, f->begin) & 0xffffU;
		}
	}
	f->origin = f->now;
	f->wraps = 0;
}

static void add(F *f, uint32 v)
{
	uint32 n = dedicated(f) + shared(f);
	if (cc(f, CCE) || (cc(f, MON) && !loop(f))) {
		return;
	}
	for (uint32 i = 0; i < n; i++) {
		Slot *s = &f->slot[i];
		uint32 code = word(f, TXESC), at = (word(f, TXBC) & 0xfffcU) + i * (8U + room(code)), size, w = 0;
		std_bool failed;
		if (!(v >> i & 1U) || pending(f, i)) {
			continue;
		}
		L(T01);
		memset(s, 0, sizeof(*s));
		failed = ram(&f->o, at, &s->h, FALSE) != 0 || ram(&f->o, at + 4U, &s->j, FALSE) != 0;
		Form m = form_in(f, s);
		size = m.rtr ? 0U : m.length;
		L(T02);
		for (uint32 k = 0; k < size && !failed; k++) {
			if (k % 4U == 0U && k < room(code)) {
				failed = ram(&f->o, at + 8U + k, &w, FALSE) != 0;
			}
			s->data[k] = failed ? 0U : k < room(code) ? (uint8)(w >> (8U * (k % 4U))) : 0xccU;
		}
		if (failed) {
			L(T03);
			ram_failed(f);
			f->r[CCCR / 4] |= ASM;
			return;
		}
		f->r[TXBRP / 4] |= BIT(i);
		f->r[TXBTO / 4] &= ~BIT(i);
		f->r[TXBCF / 4] &= ~BIT(i);
		if (i >= dedicated(f)) {
			L(T04);
			f->p = (f->p + 1U) % shared(f);
		}
	}
}

static void cancel(F *f, uint32 v)
{
	uint32 n = dedicated(f) + shared(f);
	for (uint32 i = 0; i < n && !cc(f, CCE); i++) {
		if (!(v >> i & 1U)) {
			continue;
		}
		if (f->slot[i].booked || f->local == (int)i) {
			L(T05);
			f->r[TXBCR / 4] |= BIT(i);
			withdraw(f, i);
		} else {
			L(T06);
			finish(f, i, FALSE);
		}
	}
}

static uint32 fifo_word(const F *f)
{
	uint32 q = shared(f), d = dedicated(f), pick = 0, free;
	if (q == 0U) {
		return 0;
	}
	if (queue(f)) {
		while (pick < q && waits(f, (f->p + pick) % q)) {
			pick++;
		}
		return (d + (f->p + pick) % q) << 16 | (uint32)(pick == q) << 21;
	}
	free = f->g == f->p ? (waits(f, f->g) ? 0U : q) : (f->g + q - f->p) % q;
	return free | (d + f->g) << 8 | (d + f->p) << 16 | (uint32)(free == 0U) << 21;
}

static uint32 ring_word(const F *f, uint32 n)
{
	const Ring *q = &f->ring[n];
	uint32 size = ring_size(f, n);
	return q->fill | q->get << 8 | q->put << 16 | (uint32)(size != 0U && q->fill == size) << 24 | (word(f, IR) >> (n == 2U ? 15 : 3 + 4 * n) & 1U) << 25;
}

static std_bool reserved(uint32 o)
{
	return o == 8U || (o >= 0x30U && o <= 0x3cU) || o == 0x4cU || (o >= 0x60U && o <= 0x7cU) || o == 0x8cU || o == 0xe8U || o == 0xecU || o == 0xfcU;
}

static uint32 read_word(F *f, uint32 o)
{
	uint32 value;
	switch (o) {
	case 0:
	case 4:
	case TEST:
	case TOCV:
	case TXBAR:
		L(R02);
		return o == 0U ? 0x32141218U : o == 4U ? 0x87654321U : o == TEST ? word(f, TEST) | 0x80U : o == TOCV ? word(f, TOCC) >> 16 : 0U;
	case TSCV:
		L(R03);
		return count(f, f->now) & 0xffffU;
	case ECR:
		L(R04);
		value = f->tec | f->cel << 16;
		f->cel = 0;
		return value;
	case PSR:
		L(R05);
		value = f->lec | (uint32)ready(f) << 3 | (uint32)(f->tec >= 128U) << 5 | (uint32)(f->tec >= 96U) << 6 | f->dlec << 8 | f->seen << 12;
		f->lec = f->dlec = 7;
		f->seen = 0;
		return value;
	case RXF0S:
	case RXF1S:
	case TXEFS:
		L(R06);
		return ring_word(f, o == RXF0S ? 0U : o == RXF1S ? 1U : 2U);
	case TXFQS:
		L(R07);
		return fifo_word(f);
	default:
		L(R08);
		return word(f, o);
	}
}

typedef struct {
	uint32 o, mask, reset;
	std_bool locked;
} Setting;
static const Setting settings[] = {
	{DBTP, 0x9f1fff, 0xa33, 1}, {RWD, 0xff, 0, 1}, {NBTP, 0xffffff7f, 0x6000a03, 1}, {TSCC, 0xf0003, 0, 1}, {TOCC, 0xffff0007, 0xffff0000, 1},
	{TDCR, 0x7f7f, 0, 1}, {GFC, 0x3f, 0, 1}, {SIDFC, 0xfffffc, 0, 1}, {XIDFC, 0xfffffc, 0, 1}, {XIDAM, 0x1fffffff, 0x1fffffff, 1},
	{RXF0C, 0xff7ffffc, 0, 1}, {RXBC, 0xfffc, 0, 1}, {RXF1C, 0xff7ffffc, 0, 1}, {RXESC, 0x777, 0, 1}, {TXBC, 0x7f3ffffc, 0, 1}, {TXESC, 7, 0, 1},
	{TXEFC, 0x3f3ffffc, 0, 1}, {IE, 0x3fcfffff, 0, 0}, {ILS, 0x3fcfffff, 0, 0}, {ILE, 3, 0, 0}, {TXBTIE, 0xffffffff, 0, 0}, {TXBCIE, 0xffffffff, 0, 0},
	{RXF0A, 0x3f, 0, 0}, {RXF1A, 0x3f, 0, 0}, {TXEFA, 0x1f, 0, 0}
};

static void write_word(F *f, uint32 o, uint32 v)
{
	std_bool open = cc(f, CCE);
	if (o >= HIGH) {
		L(V07);
		f->r[o / 4U] = v;
		return;
	}
	for (uint32 i = 0; i < PART_COUNT(settings); i++) {
		if (settings[i].o == o && (open || !settings[i].locked)) {
			if (settings[i].locked) {
				L(V01);
			} else {
				L(V02);
			}
			f->r[o / 4U] = v & settings[i].mask;
		}
	}
	switch (o) {
	case CCCR:
		write_cccr(f, v);
		break;
	case NBTP:
	case TSCC:
		if (open || (f->known & N8)) {
			L(V03);
			restart_stamp(f);
		}
		break;
	case TSCV:
		L(V06);
		restart_stamp(f);
		break;
	case TEST:
		if (cc(f, TESTS)) {
			L(V04);
			f->r[TEST / 4] = v & 0x70U;
		}
		break;
	case IR:
	case NDAT1:
	case NDAT2:
		L(V05);
		f->r[o / 4U] &= ~v;
		break;
	case RXF0A:
	case RXF1A:
	case TXEFA:
		acknowledge(f, o == RXF0A ? 0U : o == RXF1A ? 1U : 2U, word(f, o));
		break;
	case TXBAR:
		add(f, v);
		break;
	case TXBCR:
		cancel(f, v);
		break;
	default:
		break;
	}
}

static uint64 access(F *f, const PartEvent *e)
{
	uint64 d = offset_of(e);
	uint32 z = size_of(e), o = (uint32)d & ~3U, value;
	std_bool ara = reserved(o) && !(f->known & N1);
	if (d >= 0x400U || (z != 1U && z != 2U && z != 4U) || d % z != 0U || e->op == READ_NULL || (e->op == WRITE && z != 4U)) {
		L(R01);
		return UINT64_MAX;
	}
	advance(f);
	if (ara) {
		L(R09);
		flag(f, ARA);
	}
	if (e->op == READ) {
		value = read_word(f, o);
		if (o == PSR) {
			scan(f, f->now);
		}
		if (o == PSR || ara) {
			settle(f);
		}
		return z == 4U ? value : value >> (8U * (d & 3U)) & (BIT(8U * z) - 1U);
	}
	write_word(f, o, (uint32)e->b);
	L(V08);
	scan(f, f->now);
	settle(f);
	return 0;
}

static uint64 next_wrap(const F *f)
{
	return unit(f) != 0U && (word(f, IE) & ~word(f, IR) & BIT(TSW)) ?
		f->origin + ceil_div(((f->wraps + 1U) << 16) * unit(f) * RATE, kernel(f)) : UINT64_MAX;
}

static uint64 deadline(const F *f)
{
	uint64 t = next_wrap(f);
	t = !cc(f, INIT) && !f->synced && f->normal < t ? f->normal : t;
	return f->local >= 0 && f->end < t ? f->end : t;
}

static uint64 tick(F *f)
{
	advance(f);
	settle(f);
	L(D03);
	if (f->raised != 0U) {
		part_output('y', 0);
	}
	return deadline(f) == UINT64_MAX ? UINT64_MAX : deadline(f) - f->now;
}

static void receive(F *f, const PartEvent *e)
{
	Form m = form_of(e->a);
	uint64 length = clocks_of(f, &m), start = e->b;
	advance(f);
	if ((f->known & N3) || start == UNKNOWN) {
		start = f->now + bits(f, 1) >= f->normal + length ? (f->now > length ? f->now - length : 0U) : UNKNOWN;
	} else if (start < f->normal) {
		start = UNKNOWN;
	}
	if (ready(f) && !loop(f) && start != UNKNOWN) {
		L(A01);
		if (m.fd && !cc(f, FDOE)) {
			f->said_fd = TRUE;
		} else {
			L(A02);
			good(f, &m);
			if (m.fd) {
				f->seen = 2U | m.fast;
			}
			accept(f, &m, count(f, start) & 0xffffU);
		}
	}
	settle(f);
}

static void reply(F *f, uint64 tag, uint64 kind)
{
	uint32 i = 0;
	advance(f);
	while (i < SLOTS && !(f->slot[i].booked && f->slot[i].tag == tag)) {
		i++;
	}
	if (i == SLOTS || kind == STARTED) {
		L(B01);
		if (i < SLOTS) {
			f->slot[i].latched = TRUE;
			f->slot[i].stamp = count(f, f->now) & 0xffffU;
		}
		return;
	}
	if (kind == LOST && !f->slot[i].once) {
		return;
	}
	f->slot[i].booked = f->slot[i].withdrawn = FALSE;
	if (kind == LOST) {
		L(B02);
		finish(f, i, FALSE);
	} else if (kind != CANCELLED) {
		ended(f, i, kind == SENT, f->now);
	} else if (word(f, TXBCR) >> i & 1U) {
		L(B03);
		finish(f, i, FALSE);
	}
	scan(f, f->now);
	settle(f);
}

static void reset_part(F *f)
{
	L(Z01);
	memset(f->r, 0, sizeof(f->r));
	for (uint32 i = 0; i < PART_COUNT(settings); i++) {
		f->r[settings[i].o / 4U] = settings[i].reset;
	}
	f->r[CCCR / 4] = INIT;
	f->synced = FALSE;
	f->lec = f->dlec = 7;
	f->tec = f->cel = f->seen = f->told = f->raised = 0;
	f->origin = f->wraps = f->pause = 0;
	f->local = -1;
	forget(f);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	f->o.start = UNKNOWN;
	reset_part(f);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	f->known = known;
	f->now = clock;
	switch (e->op) {
	case TICK:
		return tick(f);
	case RESET:
		reset_part(f);
		return 0;
	case HANDLER:
		f->o.active = (uint32)e->a;
		return 0;
	case RAM:
		f->o.ram[e->a / 4U] = (uint32)e->b;
		return 0;
	case FAIL:
		f->o.fail = (uint32)e->a;
		return 0;
	case RECEIVE:
		receive(f, e);
		return 0;
	case REPLY:
		reply(f, e->a, e->b);
		return 0;
	default:
		return access(f, e);
	}
}

/* The words that keep something */
static std_bool kept(uint32 o)
{
	std_bool found = o >= HIGH || o == CCCR || o == TEST || o == IR || o == HPMS || o == NDAT1 || o == NDAT2 || o == TXBRP || (o >= TXBCR && o <= TXBCF);
	for (uint32 i = 0; i < PART_COUNT(settings); i++) {
		found = found || settings[i].o == o;
	}
	return found;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (uint32 o = 0; o < 0x400U; o += 4U) {
		if (kept(o)) {
			part_x(to, "regs", word(f, o));
		}
	}
	part_x(to, "state", cc(f, INIT) ? 0U : f->synced ? 2U : 1U);
	part_x(to, "normal_at", f->normal);
	part_x(to, "errors", f->tec);
	part_x(to, "logged", f->cel);
	part_x(to, "lec", f->lec);
	part_x(to, "dlec", f->dlec);
	part_x(to, "received_fd", f->seen << 12);
	part_x(to, "timestamp_from", f->origin);
	part_x(to, "timestamp_wraps", f->wraps);
	for (uint32 i = 0; i < 3U; i++) {
		part_x(to, "get", f->ring[i].get);
		part_x(to, "put", f->ring[i].put);
		part_x(to, "count", f->ring[i].fill);
	}
	part_x(to, "fifo_get", f->g);
	part_x(to, "fifo_put", f->p);
	part_x(to, "on_line", (uint32)f->local);
	part_x(to, "line_free_at", f->end);
	part_x(to, "pause_until", f->pause);
	part_x(to, "bus_state", f->told);
	part_x(to, "asserted", f->raised);
	part_x(to, "ram_failed", f->said_ram);
	part_x(to, "fd_dropped", f->said_fd);
	for (uint32 i = 0; i < SLOTS; i++) {
		const Slot *s = &f->slot[i];
		part_x(to, "transmit.booked", s->booked);
		if (s->booked || pending(f, i) || f->local == (int)i) {
			part_x(to, "transmit.head", s->h);
			part_x(to, "transmit.head", s->j);
			part_x_bytes(to, "transmit.data", s->data, sizeof(s->data));
			part_x(to, "transmit.cancelling", s->withdrawn);
			part_x(to, "transmit.single_shot", s->once);
			part_x(to, "transmit.request", s->tag);
		}
	}
}

static uint64 due(const void *context) { return deadline(context); }

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint32 cccr = word(f, CCCR);
	(void)clock;
	PART_CHECK(!(cccr & CCE) || (cccr & INIT), "C01");
	PART_CHECK(part_value(saved, "errors") <= 135U, "C02");
	PART_CHECK((cccr & TESTS) || word(f, TEST) == 0U, "C03");
	PART_CHECK(part_value(saved, "on_line") >= SLOTS || part_value(saved, "state") == 2U, "C04");
	PART_CHECK((word(f, TXBCR) & ~word(f, TXBRP)) == 0U, "C05");
}

/* A usual setup, and what the random events change of it. Offsets in the RAM: filters 0 and 40, FIFOs 100 and 200, buffers 300, events 700,
 * slots 800 */
#define ID(n) ((uint32)(n) << 18)
#define WORD(offset, value) {0, {WRITE, AT_SIZE(offset, 4), value}, 0, NULL}
#define PUT(offset, value) {0, {RAM, offset, value}, 0, ""}
static const PartStep begin[] = {
	WORD(CCCR, INIT), WORD(CCCR, INIT | CCE | FDOE | BRSE), WORD(SIDFC, 5U << 16), WORD(XIDFC, 3U << 16 | 0x40), WORD(RXF0C, 3U << 16 | 2U << 24 | 0x100),
	WORD(RXF1C, BIT(31) | 2U << 16 | 0x200), WORD(RXBC, 0x300), WORD(TXBC, 0x04020800), WORD(TXEFC, 0x01020700), WORD(TSCC, 1), WORD(GFC, 0),
	WORD(TXBTIE, 0xffffffff), WORD(TXBCIE, 0xffffffff), PUT(0, 0x09000101), PUT(4, 0x6a020003), PUT(8, 0xb80407fc), PUT(12, 0x38080021),
	PUT(16, 0x18090009), PUT(0x40, 0x20000100), PUT(0x44, 0x40000101), PUT(0x48, 0xc0000200), PUT(0x4c, 0xc000020f), PUT(0x50, 0xe0000300), PUT(0x54, 0x00000203),
	WORD(CCCR, FDOE | BRSE)
};

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 any[] = {TEST, TSCV, ECR, IR, NDAT1, NDAT2, HPMS, RXF0S, RXF1S, TXFQS, TXBRP, TXBCR, TXBTO, TXBCF, TXEFS, 8, 0x30, 0, 4, TOCV, TXBAR, 0x180};
	static const uint32 options[] = {0, 0, DAR, TXP, FDOE | BRSE, FDOE | BRSE, FDOE, FDOE | BRSE | TXP, TESTS, TESTS | FDOE | BRSE, MON, TESTS | MON, ASM, CSR, DAR | TXP};
	static const uint32 sizes[][2] = {{RXF0C, 3U << 16 | 2U << 24 | 0x100}, {RXF0C, BIT(31) | 2U << 16 | 1U << 24 | 0x100}, {RXF1C, 3U << 16 | 0x200},
		{RXF1C, BIT(31) | 1U << 16 | 0x200}, {TXBC, 0x04020800}, {TXBC, 0x43010800}, {TXBC, 0x03000800}, {TXBC, 0x00040800}, {TXBC, 0x46000800},
		{TXEFC, 0x01020700}, {TXEFC, 0x02030700}, {TXEFC, 0}, {TSCC, 1}, {TSCC, 0x30001}, {TSCC, 0}, {NBTP, 0x06000A03}, {NBTP, 0x00000000}, {NBTP, 0x00010100},
		{DBTP, 0x410}, {DBTP, 0xa33}, {GFC, 0}, {GFC, 0x3f}, {GFC, 0x14}, {RXESC, 0}, {RXESC, 0x123}, {TXESC, 0}, {TXESC, 2}, {XIDAM, 0x1ffffffe}, {TEST, LBCK}, {TEST, LBCK}};
	static const uint32 standard[] = {0x100, 0x101, 0x102, 0x202, 0x203, 0x400, 0x403, 0x000, 0x009, 0x108, 0x7ff};
	static const uint32 extended[] = {0x100, 0x101, 0x200, 0x205, 0x20f, 0x300, 0x301, 0x15555555};
	static const uint32 heads[] = {ID(1), ID(1), ID(2), ID(0x100), ID(0x101), ID(0x202), BIT(30) | 0x100, BIT(30) | 0x300, BIT(30) | ID(1), BIT(29) | ID(1), BIT(31) | ID(0x400)};
	static const uint32 seconds[] = {0, 0x800000, 0x5a810000, 0x00a00000 | 3U << 16, 0x00b00000 | 9U << 16, 0x00300000 | 10U << 16, 0x000f0000, 0x00820000};
	static const uint32 masks[] = {0, 0xffffffff, 0x201, 0x10000, 0x1111, 0x02c00000, 0xffffffff};
	static const uint32 kinds[] = {STARTED, STARTED, SENT, SENT, SENT, MISSED, MISSED, LOST, CANCELLED};
	static const uint32 data_lengths[] = {0, 1, 4, 8, 8};
	static const uint32 fd_lengths[] = {0, 5, 12, 20, 64};
	const F *f = context;
	uint32 what = part_random(random, 100), cccr = word(f, CCCR), slots[SLOTS], n = 0;
#define SET(offset, value) (PartEvent){WRITE, AT_SIZE(offset, 4), value}
	for (uint32 i = 0; i < SLOTS; i++) {
		if (f->slot[i].booked) {
			slots[n++] = i;
		}
	}
	if ((cccr & CCE) && what < 50U) {
		if (what < 20U) {
			const uint32 *pick = sizes[part_random(random, PART_COUNT(sizes))];
			return SET(pick[0], pick[1]);
		}
		return what < 27U ? SET(CCCR, INIT | CCE | PART_PICK(random, options)) : SET(CCCR, cccr & ~(uint32)(INIT | CCE | CSR));
	}
	if ((cccr & INIT) && what < 50U) {
		return SET(CCCR, part_random(random, 3) ? INIT | CCE | PART_PICK(random, options) : cccr & ~(uint32)(INIT | (what & CSR)));
	}
	if (what < 13U) {
		return SET(TXBAR, part_random(random, 4) ? BIT(part_random(random, 6)) : part_random(random, 256));
	}
	if (what < 17U) {
		return SET(TXBCR, part_random(random, 4) ? BIT(part_random(random, 6)) : part_random(random, 256));
	}
	if (what < 32U && f->config == BUS) {
		uint32 slot = n ? slots[part_random(random, n)] : 0U, kind = PART_PICK(random, kinds);
		uint32 tag = n && part_random(random, 20) ? f->slot[slot].tag : part_random(random, 20);
		return (PartEvent){REPLY, tag, kind == CANCELLED || (f->slot[slot].withdrawn && part_random(random, 2)) ? CANCELLED : kind};
	}
	if (what < 47U && f->config == BUS) {
		std_bool ext = part_random(random, 3) == 0U, fd = part_random(random, 4) == 0U, remote = !fd && part_random(random, 6) == 0U;
		uint32 length = fd ? PART_PICK(random, fd_lengths) : PART_PICK(random, data_lengths);
		uint64 back = part_random(random, 1500);
		uint32 id = ext ? PART_PICK(random, extended) : PART_PICK(random, standard);
		uint32 flags = ext * EXTENDED | remote * REMOTE | fd * FD | (fd && part_random(random, 2)) * FAST;
		return (PartEvent){RECEIVE, FRAME(id, flags, length), part_random(random, 3) && back <= f->now ? f->now - back : UNKNOWN};
	}
	if (what < 52U) {
		return (PartEvent){TICK, 0, 0};
	}
	if (what < 59U) {
		return (PartEvent){READ, AT_SIZE(PART_PICK(random, any), 4), 0};
	}
	if (what < 64U) {
		return (PartEvent){READ, AT_SIZE(part_random(random, 3) ? PSR : ECR + 2U, 2), 0};
	}
	if (what < 69U) {
		return SET(part_random(random, 5) ? IR : part_random(random, 2) ? NDAT1 : NDAT2, UINT32_MAX);
	}
	if (what < 74U) {
		static const uint32 acks[] = {RXF0A, RXF1A, TXEFA};
		uint32 ring = part_random(random, 3);
		return SET(acks[ring], part_random(random, 6) ? f->ring[ring].get : part_random(random, 4));
	}
	if (what < 81U) {
		uint32 at = 0x800U + part_random(random, 6) * (8U + room(word(f, TXESC)));
		return part_random(random, 2) ? (PartEvent){RAM, at, PART_PICK(random, heads)} : (PartEvent){RAM, at + 4U, PART_PICK(random, seconds)};
	}
	if (what < 85U) {
		static const uint32 routes[] = {IE, IE, ILS, ILE, ILE, TXBTIE, TXBCIE};
		uint32 offset = PART_PICK(random, routes);
		return SET(offset, PART_PICK(random, masks));
	}
	if (what < 89U) {
		return SET(CCCR, part_random(random, 3) ? cccr & ~BIT(part_random(random, 9)) : cccr | (part_random(random, 3) ? INIT : CSR));
	}
	if (what < 91U) {
		static const uint32 locked[] = {TSCV, NBTP, TSCC, TXBC, TEST, 0x30, 0x200, HPMS, TOCV};
		uint32 offset = PART_PICK(random, locked);
		return SET(offset, part_random(random, UINT32_MAX));
	}
	if (what < 94U) {
		return (PartEvent){HANDLER, part_random(random, 4), 0};
	}
	if (what < 96U) {
		return SET(TEST, part_random(random, 3) ? LBCK : 0U);
	}
	if (what < 98U) {
		static const uint32 words[] = {0, 0, 0, 1, 0x11, 0x41, 0x43, 0x81, 0x1c2, 0x202, 0x205};
		return (PartEvent){FAIL, PART_PICK(random, words), 0};
	}
	return part_random(random, 4) ? (PartEvent){RAM, 0x808, part_random(random, UINT32_MAX)} : (PartEvent){RESET, 0, 0};
#undef SET
}

/* What is said for F01 to F25 in the document. A frame of ID(1) without data takes 800 clocks, one of ID(0) 848, one of ID(0x123) 768 */
#define W(offset, value, outputs) {0, {WRITE, AT_SIZE(offset, 4), value}, 0, outputs}
#define RS(offset, size, result) {0, {READ, AT_SIZE(offset, size), 0}, result, ""}
#define R(offset, result) RS(offset, 4, result)
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 0}, -1, ""}
#define AFTER(wait, result, outputs) {wait, {TICK, 0, 0}, result, outputs}
#define GET(wait, frame, start, outputs) {wait, {RECEIVE, frame, start}, 0, outputs}
#define ANSWER(wait, tag, kind, outputs) {wait, {REPLY, tag, kind}, 0, outputs}
#define ACTIVE(lines) {0, {HANDLER, lines, 0}, 0, ""}
#define FAILS(offset) {0, {FAIL, (offset) / 4U + 1U, 0}, 0, ""}
#define DO_RESET {0, {RESET, 0, 0}, 0, ""}
#define OPEN(options) WORD(CCCR, INIT | CCE), WORD(CCCR, INIT | CCE | (options))
#define GO(options) W(CCCR, options, ""), AFTER(176, -1, "u3")	/* with the bus */
#define GO_LOOP(options) W(CCCR, TESTS | (options), ""), AFTER(176, -1, "")
#define SLOT(n, id, second) PUT(0x800 + 16 * (n), id), PUT(0x804 + 16 * (n), second)
#define EVERY 0xffffffffU

static const PartStep f01[] = {
	R(CCCR, 1), R(TEST, 0x80), R(PSR, 0x707), R(NBTP, 0x6000a03), R(0, 0x32141218), R(4, 0x87654321), RS(6, 2, 0x8765), RS(5, 1, 0x43), BAD(READ, 5, 2),
	BAD(READ, 0x400, 4), BAD(READ, -4, 4), BAD(READ, 0, 3), BAD(READ_NULL, 0, 4), BAD(WRITE, IE, 1), W(DBTP, EVERY, ""), R(DBTP, 0xa33), R(TOCV, 0xffff),
	W(PSR, 1, ""), R(PSR, 0x707), R(TXBAR, 0), R(IR, 0), R(0x30, 0), R(IR, BIT(29)), W(IR, EVERY, ""), W(8, 1, ""), R(IR, BIT(29)), DO_RESET, R(IR, 0)
};
static const PartStep f02[] = {
	OPEN(0), WORD(TXBC, 0x10800), SLOT(0, ID(1), 0), W(CCCR, 0, ""), AFTER(175, 1, ""), AFTER(1, -1, "u3"), W(CCCR, CSR, "u0"), R(CCCR, 0x19),
	W(CCCR, 0, ""), R(CCCR, 1), W(CCCR, 0, ""), AFTER(176, -1, "u3"), W(TXBAR, 1, "s352 n800 f1"), W(CCCR, CSR, ""), R(CCCR, CSR),
	ANSWER(800, 0, SENT, "u0"), R(CCCR, 0x19), W(CCCR, 1, ""), R(CCCR, 1)
};
static const PartStep f03[] = {
	OPEN(0), WORD(TXBC, 0x30800), SLOT(0, ID(1), 0), SLOT(1, ID(0), 0), SLOT(2, ID(0x123), 0), GO(0), W(TXBAR, 0x80000001, "s176 n800 f1"), SLOT(0, ID(7), 0),
	W(TXBAR, 1, ""), R(TXBRP, 1), W(TXBAR, 6, "s176 n848 f0 s176 n768 f291"), ANSWER(0, 0, STARTED, ""), ANSWER(800, 0, SENT, ""), R(TXBTO, 1), R(TXBRP, 6)
};
/* 100 and 7F0 to 7FF */
static const PartStep f04[] = {
	OPEN(0), WORD(SIDFC, 3U << 16), WORD(RXF0C, 2U << 16 | 0x100), WORD(RXF1C, 2U << 16 | 0x200), PUT(0, 0x81000700), PUT(4, 0x19230123), PUT(8, 0x4a000202),
	WORD(XIDFC, 0x40), GO(0), GET(1000, FRAME(0x123, 0, 1), UNKNOWN, NULL), GET(1000, FRAME(0x202, REMOTE, 3), UNKNOWN, "m256 w671612928 m260 w33751040"),
	GET(1000, FRAME(0x300, 0, 0), UNKNOWN, "m272 w201326592 m276 w2147483648"), R(RXF0S, 0x1000002)
};
static const PartStep f04_routes[] = {
	OPEN(0), WORD(SIDFC, 3U << 16), WORD(RXF0C, 2U << 16 | 0x100), WORD(RXF1C, 2U << 16 | 0x200), PUT(0, 0x91000700), PUT(4, 0x19230123), PUT(8, 0xd8000000),
	WORD(GFC, 0x10), GO(0), GET(1000, FRAME(0x123, 0, 1), UNKNOWN, "m512 w76283904 m516 w65536 m520 w1"), R(RXF1S, 0x10001),
	GET(1000, FRAME(0x300, 0, 0), UNKNOWN, "m528 w201326592 m532 w2147483648"), R(RXF1S, 0x1000002), W(CCCR, INIT, "u0"), WORD(CCCR, INIT | CCE),
	PUT(0, 0x1a340123), WORD(GFC, 0x22), GO(0), GET(1000, FRAME(0x123, 0, 1), UNKNOWN, ""), GET(0, FRAME(0x300, 0, 1), UNKNOWN, ""),
	GET(0, FRAME(0x123, REMOTE, 1), UNKNOWN, ""), R(RXF1S, 0)
};
static const PartStep f05[] = {
	OPEN(0), WORD(XIDFC, 3U << 16 | 0x40), WORD(XIDAM, 0x1ffffffe), WORD(RXF0C, 2U << 16 | 0x100), WORD(RXBC, 0x300), PUT(0x40, 0x20000122), PUT(0x44, 0xc0000122),
	PUT(0x48, 0xe0000122), PUT(0x4c, 0xc0000021), PUT(0x50, 0xe0000122), PUT(0x54, 0x221), WORD(TXBCIE, 0), GO(0),
	GET(2000, FRAME(0x123, EXTENDED, 0), UNKNOWN, "m1296 w1073742115 m1300 w16777216"), R(NDAT2, 2), R(IR, BIT(DRX)),
	GET(1000, FRAME(0x123, EXTENDED, 0), UNKNOWN, "m256 w1073742115 m260 w2147483648"), W(IR, EVERY, ""), W(NDAT2, 2, ""),
	GET(1000, FRAME(0x123, EXTENDED, 0), UNKNOWN, "m1296 w1073742115 m1300 w16777216"), GET(1000, FRAME(0x122, EXTENDED, 0), UNKNOWN, "m272 w1073742114 m276 w0")
};
static const PartStep f05_standard[] = {
	OPEN(0), WORD(SIDFC, 1U << 16), WORD(RXBC, 0x300), PUT(0, 0x38050003), GO(0), GET(1000, FRAME(5, 0, 1), UNKNOWN, "m816 w1310720 m820 w65536 m824 w1"),
	R(NDAT1, 8), R(IR, BIT(DRX))
};
static const PartStep f06[] = {
	OPEN(0), WORD(SIDFC, 3U << 16), WORD(RXF0C, 1U << 24 | 2U << 16 | 0x100), PUT(0, 0x68010001), PUT(4, 0x60020002), PUT(8, 0x70030003), GO(0),
	GET(1000, FRAME(1, 0, 0), UNKNOWN, NULL), R(HPMS, 0x80), R(IR, 0x103), GET(1000, FRAME(1, 0, 0), UNKNOWN, NULL), R(HPMS, 0x81), R(IR, 0x107),
	GET(1000, FRAME(1, 0, 0), UNKNOWN, ""), R(HPMS, 0x40), R(IR, 0x10f), R(RXF0S, 0x3000002), W(IR, EVERY, ""), R(RXF0S, 0x1000002), W(RXF0A, 1, ""),
	R(RXF0S, 0), R(RXF0A, 1), GET(1000, FRAME(2, 0, 0), UNKNOWN, ""), R(HPMS, 0x100), GET(1000, FRAME(3, 0, 0), UNKNOWN, ""), R(HPMS, 0x240), R(IR, 0x180)
};
static const PartStep f06_over[] = {
	OPEN(0), WORD(RXF0C, BIT(31) | 2U << 16 | 0x100), GO(0), GET(1000, FRAME(1, 0, 0), UNKNOWN, NULL), GET(1000, FRAME(2, 0, 0), UNKNOWN, NULL),
	GET(1000, FRAME(3, 0, 0), UNKNOWN, "m256 w786432 m260 w2147483648"), R(RXF0S, 0x1010102), R(IR, 5)
};
static const PartStep f07[] = {
	OPEN(0), WORD(TXBC, 0x02010800), SLOT(0, ID(5), 0), SLOT(1, ID(7), 0), SLOT(2, ID(2), 0), GO(0), R(TXFQS, 0x10102), W(TXBAR, 7, "s176 n800 f5 s176 n816 f7"),
	R(TXFQS, 0x210100), ANSWER(800, 0, SENT, ""), ANSWER(800, 1, SENT, "s1776 n800 f2"), R(IR, 0), R(TXFQS, 0x10201), ANSWER(800, 2, SENT, ""), R(IR, 0x800),
	R(TXFQS, 0x10102)
};
static const PartStep f07_queue[] = {
	OPEN(0), WORD(TXBC, 0x42010800), SLOT(0, ID(5), 0), SLOT(1, ID(7), 0), SLOT(2, ID(5), 0), GO(0), W(TXBAR, 4, NULL), W(TXBAR, 1, "c0"), R(TXFQS, 0x10000),
	ANSWER(0, 0, CANCELLED, NULL), R(TXBRP, 5), R(TXBCF, 0), W(TXBAR, 2, NULL), R(TXFQS, 0x210000), ANSWER(800, 1, SENT, NULL), R(TXBTO, 1)
};
static const PartStep f08[] = {
	OPEN(0), WORD(TXBC, 0x20800), WORD(TXEFC, 0x20700), SLOT(0, ID(1), 0x800000), SLOT(1, ID(2), 0), GO(0), W(TXBCR, 2, ""), R(TXBCF, 2), W(TXBAR, 1, "s176 n800 f1"),
	W(TXBCR, 1, "c0"), W(TXBCR, 1, ""), R(TXBCR, 1), ANSWER(0, 0, CANCELLED, ""), R(TXBCF, 3), W(TXBAR, 1, "s176 n800 f1"), ANSWER(0, 1, STARTED, ""),
	W(TXBCR, 1, "c1"), R(TXBRP, 1), ANSWER(800, 1, SENT, "m1792 w262144 m1796 w8388608"), R(TXBTO, 1), R(TXBCF, 3), W(TXBAR, 1, NULL), W(TXBCR, 1, "c2"),
	ANSWER(800, 2, MISSED, ""), R(TXBTO, 0), R(TXBCF, 3)
};
static const PartStep f08_hole[] = {
	OPEN(0), WORD(TXBC, 0x04000800), SLOT(0, ID(1), 0), SLOT(1, ID(1), 0), SLOT(2, ID(1), 0), GO(0), W(TXBAR, 7, "s176 n800 f1"), R(TXFQS, 0x30001),
	W(TXBCR, 2, ""), R(TXFQS, 0x30001), ANSWER(800, 0, SENT, "s976 n800 f1"), R(TXFQS, 0x30203)
};
static const PartStep f09[] = {
	OPEN(0), WORD(TXBC, 0x10800), SLOT(0, ID(1), 0), GO(0), W(TXBAR, 1, "s176 n800 f1"), ANSWER(10, 0, LOST, ""), R(TXBRP, 1),
	ANSWER(800, 0, MISSED, "s986 n800 f1"), R(ECR, 0x10008), R(PSR, 0x70b), R(PSR, 0x70f), R(IR, BIT(PEA))
};
static const PartStep f09_dar[] = {
	OPEN(DAR), WORD(TXBC, 0x10800), WORD(TXEFC, 0x01010700), WORD(TXBCIE, 1), WORD(TXBTIE, 1), SLOT(0, ID(1), 0x5a810000), GO(DAR), W(TXBAR, 1, "s176 n976 f1108101562369 d0"),
	ANSWER(10, 0, LOST, ""), R(TXBRP, 0), R(TXBCF, 1), R(IR, 0x400), W(IR, EVERY, ""), W(TXBAR, 1, NULL), ANSWER(900, 1, SENT, "m1792 w262144 m1796 w1518403584"),
	R(IR, 0x7200), R(TXBCF, 0), W(TXBAR, 1, NULL), ANSWER(900, 2, SENT, ""), R(IR, 0xf200), R(TXEFS, 0x3000001), W(TXEFA, 0, ""), R(TXEFS, 0x2000000)
};
static const PartStep f10[] = {
	OPEN(MON), WORD(TXBC, 0x10800), SLOT(0, ID(1), 0), W(CCCR, MON, ""), AFTER(176, -1, "u1"), W(TXBAR, 1, ""), R(TXBRP, 0), W(CCCR, INIT, "u0"), OPEN(ASM),
	W(CCCR, ASM, ""), AFTER(176, -1, "u3"), W(TXBAR, 1, ""), R(TXBRP, 1), W(CCCR, 0, "s352 n800 f1")
};
static const PartStep f10_loop[] = {
	OPEN(TESTS | FDOE | BRSE), WORD(TXBC, 0x10800), W(TEST, LBCK, ""), WORD(RXF0C, 0x20100), SLOT(0, 0, 0x300000), GO_LOOP(FDOE | BRSE),
	W(TXBAR, 1, "s176 n1040 f6442450944"), ANSWER(1040, 0, MISSED, "m256 w0 m260 w2150629376"), R(TXBTO, 1), R(PSR, 0x300f), R(ECR, 0)
};
static const PartStep f10_inside[] = {
	OPEN(TESTS | MON), WORD(TXBC, 0x10800), W(TEST, LBCK, ""), WORD(RXF0C, 0x20100), SLOT(0, ID(1), 0), W(CCCR, TESTS | MON, ""), W(TXBAR, 1, ""),
	AFTER(176, 800, ""), AFTER(800, -1, "m256 w262144 m260 w2147483648"), R(TXBTO, 1), R(PSR, 0x708)
};
static const PartStep f11[] = {
	OPEN(0), WORD(TXBC, 0x10800), WORD(DBTP, 0x410), SLOT(0, ID(0x123), 0x390000), PUT(0x808, 0x04030201), PUT(0x80c, 0x08070605), GO(0),
	W(TXBAR, 1, "s176 n1904 f8796093022499 d67305985 d134678021"), W(CCCR, INIT, NULL), OPEN(FDOE | BRSE), GO(FDOE | BRSE),
	W(TXBAR, 1, NULL), GET(5000, FRAME(0x123, FD | FAST, 12), UNKNOWN, ""), R(PSR, 0x3008 | 0x7)
};
static const PartStep f12[] = {
	OPEN(TESTS | MON | FDOE | BRSE), WORD(TXBC, 0x30800), W(TEST, LBCK, ""), SLOT(0, ID(1), 0), SLOT(1, ID(1), 0), SLOT(2, ID(1), 0), WORD(GFC, 0x3f),
	W(CCCR, TESTS | MON | FDOE | BRSE, ""), AFTER(118, -1, ""), W(TXBAR, 7, ""), AFTER(0, 534, ""), AFTER(534, 534, ""), R(TXBTO, 1), AFTER(534, 534, ""),
	AFTER(534, -1, ""), R(TXBTO, 7)
};
static const PartStep f13[] = {
	OPEN(0), WORD(TSCC, 1), WORD(IE, BIT(TSW)), WORD(NBTP, 0), W(CCCR, 0, ""), AFTER(33, 196575, "u3"), AFTER(196574, 1, ""), R(TSCV, 0xffff),
	AFTER(1, -1, ""), R(IR, BIT(TSW)), R(TSCV, 0), {30, {READ, AT_SIZE(TSCV, 4), 0}, 10, ""}, W(NBTP, 1, ""), R(TSCV, 10), W(TSCC, 1, ""), R(TSCV, 10),
	W(TSCV, 1, ""), R(TSCV, 0), {196608, {READ, AT_SIZE(IR, 4), 0}, BIT(TSW), ""}
};
/* The frame begins at 320 and is told late */
static const PartStep f14[] = {
	OPEN(0), WORD(TSCC, 1), WORD(RXF0C, 0x20100), WORD(TXBC, 0x10800), WORD(TXEFC, 0x20700), SLOT(0, ID(1), 0x800000), W(TSCV, 0, ""), GO(0),
	GET(1104, FRAME(1, 0, 0), 320, "m256 w262144 m260 w2147483668"), W(TXBAR, 1, "s1280 n800 f1"), ANSWER(320, 0, STARTED, ""),
	ANSWER(960, 0, SENT, "m1792 w262144 m1796 w4194404"), W(TXBAR, 1, "s2560 n800 f1"), ANSWER(0, 1, STARTED, ""), {100, {WRITE, AT_SIZE(TSCV, 4), 0}, 0, ""},
	ANSWER(700, 1, SENT, "m1800 w262144 m1804 w4194464")
};
static const PartStep f15[] = {
	OPEN(0), WORD(TXBC, 0x20800), SLOT(0, ID(1), 0), SLOT(1, ID(2), 0), GO(0), W(TXBAR, 3, NULL), ANSWER(0, 0, STARTED, ""), W(CCCR, INIT, "c0 c1 u0"),
	R(TXBRP, 3), ANSWER(800, 0, SENT, ""), ANSWER(0, 1, CANCELLED, ""), R(TXBTO, 1), R(TXBRP, 2), W(CCCR, 0, ""), AFTER(176, -1, "s1152 n800 f2 u3"), W(TXBCR, 2, "c2"), W(CCCR, INIT, "u0"),
	W(CCCR, INIT | CCE, ""), R(TXBRP, 0), ANSWER(0, 2, CANCELLED, ""), R(TXBCF, 0)
};
static const PartStep f16[] = {
	OPEN(MON), WORD(CCCR, INIT | CCE), WORD(TXBC, 0x10800), SLOT(0, ID(1), 0), W(CCCR, 0, ""), AFTER(176, -1, NULL), W(TXBAR, 1, NULL), AFTER(800 * 11, 800, ""),
	R(IR, BIT(PEA)), AFTER(800, 800, ""), R(IR, BIT(PEA) | BIT(EW)), AFTER(4 * 800, -1, ""), RS(ECR + 2, 1, 16), R(ECR, 128), R(PSR, 0x76b),
	AFTER(0, 800, ""), AFTER(800, -1, ""), W(IR, EVERY, ""), AFTER(0, 800, ""), R(ECR, 128)
};
#define FAIL_4(tag) ANSWER(800, tag, MISSED, NULL), ANSWER(800, (tag) + 1, MISSED, NULL), ANSWER(800, (tag) + 2, MISSED, NULL), ANSWER(800, (tag) + 3, MISSED, NULL)
static const PartStep f17[] = {
	OPEN(0), WORD(TXBC, 0x10800), SLOT(0, ID(1), 0), GO(0), W(TXBAR, 1, NULL), FAIL_4(0), FAIL_4(4), FAIL_4(8), FAIL_4(12), R(ECR, 0x100080), W(IR, EVERY, ""),
	ANSWER(800, 16, MISSED, NULL), R(ECR, 128), ANSWER(800, 17, SENT, ""), R(ECR, 127), R(IR, BIT(EP) | BIT(PEA)), W(TXBAR, 1, NULL), ANSWER(800, 18, MISSED, NULL),
	R(ECR, 0x10087), ANSWER(800, 19, SENT, ""), R(ECR, 134)
};
static const PartStep f18[] = {
	OPEN(0), WORD(RXF0C, 0x20100), WORD(TXBC, 0x10800), WORD(TXBTIE, 1), SLOT(0, ID(1), 0), GO(0), GET(1000, FRAME(1, 0, 0), UNKNOWN, NULL), W(IE, 0x201, ""),
	W(ILS, 0x200, ""), W(ILE, 2, ""), W(ILE, 3, "i0"), ACTIVE(3), W(TXBAR, 1, NULL), ANSWER(800, 0, SENT, "i1"), AFTER(0, -1, "y0"), ACTIVE(1),
	AFTER(0, -1, "i1 y0"), W(IR, BIT(TC), ""), W(ILS, 1, "i1"), W(IE, 0, ""), AFTER(0, -1, ""), R(RXF0S, 0x10001)
};
static const PartStep f19[] = {
	OPEN(0), WORD(RXF0C, 0x20100), WORD(RXBC, 0x300), WORD(SIDFC, 0x20000), PUT(0, 0xb8020000), PUT(4, 0xa8010001), WORD(TXBC, 0x10800), WORD(TXEFC, 0x20700),
	SLOT(0, ID(1), 0x800000), GO(0), W(TXBAR, 1, NULL), FAILS(0x704), ANSWER(800, 0, SENT, NULL), R(IR, 0x21000), R(TXEFS, 0x10001), FAILS(0x104),
	GET(1000, FRAME(1, 0, 0), UNKNOWN, NULL), R(RXF0S, 0), R(HPMS, 0x140), R(IR, 0x21100), FAILS(0x304), GET(1000, FRAME(2, 0, 0), UNKNOWN, NULL), R(NDAT1, 0),
	FAILS(4), GET(1000, FRAME(1, 0, 0), UNKNOWN, ""), FAILS(0x804), W(TXBAR, 1, ""), R(TXBRP, 0), R(CCCR, ASM)
};
static const PartStep f19_extended[] = {
	OPEN(0), WORD(RXF0C, 0x20100), WORD(XIDFC, 0x10040), GO(0), FAILS(0x44), GET(2000, FRAME(1, EXTENDED, 0), UNKNOWN, ""), R(IR, BIT(MRAF)), FAILS(0x100),
	GET(1000, FRAME(1, 0, 0), UNKNOWN, NULL), R(RXF0S, 0)
};
static const PartStep f20[] = {
	OPEN(TXP), WORD(TXBC, 0x30800), SLOT(0, ID(1), 0), SLOT(1, ID(3), 0), SLOT(2, ID(2), 0), GO(TXP), W(TXBAR, 3, "s176 n800 f1"),
	ANSWER(800, 0, SENT, "s1008 n800 f3"), W(TXBAR, 4, "c1"), ANSWER(10, 1, CANCELLED, "s1008 n800 f2")
};
static const PartStep f20_alone[] = {
	OPEN(0), WORD(TXBC, 0x10800), SLOT(0, ID(1), 0), W(CCCR, 0, ""), AFTER(176, -1, ""), W(TXBAR, 1, ""), AFTER(100, 700, ""), W(TXBCR, 1, ""), R(TXBCR, 1),
	W(CCCR, INIT, ""), R(TXBRP, 0), R(TXBCF, 1), W(CCCR, 0, ""), AFTER(176, -1, "")
};
static const PartStep f21[] = {
	OPEN(0), WORD(RXF0C, 0x40100), GO(0), GET(2000, FRAME(0x123, EXTENDED | REMOTE, 3), UNKNOWN, "m256 w1610613027 m260 w2147680256"),
	GET(1000, FRAME(1, FD, 0), UNKNOWN, ""), R(PSR, 0x708), R(IR, 1)
};
static const PartStep f22[] = {
	OPEN(0), WORD(RXF0C, 0x30100), WORD(TXBC, 0x44000800), SLOT(3, ID(1), 0), WORD(TXBTIE, 0), WORD(TXBCIE, 0), GO(0), W(RXF0A, 1, ""), R(RXF0S, 0x201),
	W(TXBAR, 8, NULL), R(TXFQS, 0x10000), ANSWER(800, 0, SENT, ""), W(TXBCR, 1, ""), R(TXBTO, 8), R(TXBCF, 1), R(IR, 0), W(CCCR, INIT, "u0"),
	W(CCCR, INIT | CCE, ""), R(RXF0S, 0), R(RXF0A, 1)
};
static const PartStep f23[] = {
	OPEN(0), WORD(RXF0C, 0x20100), W(CCCR, 0, ""), GET(959, FRAME(1, 0, 0), UNKNOWN, "u3"), R(RXF0S, 0), GET(1, FRAME(1, 0, 0), UNKNOWN, NULL), R(RXF0S, 0x10001),
	GET(0, FRAME(1, 0, 0), 164, NULL), R(RXF0S, 0x10001), GET(100, FRAME(1, 0, 0), 180, NULL)
};
/* TEST is written in the mode without the bus, then MON goes: the slot is booked too, and both ends count (O3) */
static const PartStep f25[] = {
	OPEN(TESTS | MON), WORD(TXBC, 0x10800), W(TEST, LBCK, ""), WORD(RXF0C, 0x20100), SLOT(0, ID(1), 0), W(CCCR, TESTS | MON, ""), W(TXBAR, 1, ""),
	AFTER(176, 800, ""), {24, {WRITE, AT_SIZE(CCCR, 4), TESTS}, 0, NULL}, ANSWER(700, 0, SENT, NULL), R(TXBRP, 0), AFTER(76, -1, NULL), R(RXF0S, 0x1000002)
};
/* The size of the FIFO is changed after an acknowledge under CCE: get, put and count do not follow from each other */
static const PartStep f26[] = {
	OPEN(0), WORD(RXF0C, 0x80100), WORD(RXF1C, 0x80200), WORD(TXEFC, 0x80700), W(RXF0A, 4, ""), W(RXF1A, 4, ""), W(TXEFA, 4, ""), WORD(RXF1C, 0x30200), WORD(RXF0C, 0x30100), WORD(TXEFC, 0x30700), GO(0),
	R(RXF0S, 0x1000503), R(TXEFS, 0x1000503), W(RXF0A, 0, ""), R(RXF0S, 0x102), R(RXF1S, 0x1000503)
};

/* Filled in by main(): each word that can be written, open and then locked */
static PartStep f01_all[2 + 3 * 256];
static size_t fill_all(void)
{
	size_t n = 0;
	f01_all[n++] = (PartStep)W(CCCR, INIT | CCE, "");
	for (uint32 pass = 0; pass < 2U; pass++) {
		for (uint32 o = 0; o < 0x400U; o += 4U) {
			uint32 v = o >= HIGH ? 0x5000U + o : EVERY;
			std_bool there = o >= HIGH;
			for (uint32 i = 0; i < PART_COUNT(settings); i++) {
				if (settings[i].o == o) {
					there = TRUE;
					v = settings[i].mask;
				}
			}
			if (there) {
				f01_all[n++] = pass ? (PartStep)R(o, v) : (PartStep)W(o, o >= HIGH ? v : EVERY, "");
			}
		}
	}
	return n;
}

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
static std_bool some(const F *f, std_bool withdrawn)
{
	for (uint32 i = 0; i < SLOTS; i++) {
		if (f->slot[i].booked && (!withdrawn || f->slot[i].withdrawn)) {
			return TRUE;
		}
	}
	return FALSE;
}
AT(s00, last->op == WRITE && word(f, 0x3fc) == 0x53fc)
AT(s01, !cc(f, INIT) && !f->synced)
AT(s02, f->ring[0].fill != 0U && f->ring[0].get == f->ring[0].put)
AT(s03, some(f, TRUE))
AT(s04, f->local >= 0)
AT(s05, unit(f) != 0U && f->origin != 0U)
AT(s06, f->seen != 0U || f->lec == 3U)
AT(s07, f->raised != 0U && f->o.active != 0U)
AT(s08, f->pause > t)
AT(s09, cc(f, INIT) && some(f, FALSE))
AT(s10, ring_size(f, 0) != 0U && (f->ring[0].get + f->ring[0].fill) % ring_size(f, 0) != f->ring[0].put)
AT(s11, f->local >= 0 && !pending(f, (uint32)f->local))
AT(s12, f->tec > 128U)
static const PartMoment moments[] = {
	{"S00", s00}, {"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}, {"S10", s10},
	{"S11", s11}, {"S12", s12}
};

static PartScript scripts[] = {
	{"F01 all", ALONE, f01_all, 0, FALSE, TRUE},
	PART_SCRIPT("F01", ALONE, f01),
	PART_SCRIPT("F02", BUS, f02),
	PART_SCRIPT("F03", BUS, f03),
	PART_SCRIPT("F04", BUS, f04),
	PART_SCRIPT("F04 routes", BUS, f04_routes),
	PART_SCRIPT("F05", BUS, f05),
	PART_SCRIPT("F05 standard", BUS, f05_standard),
	PART_SCRIPT("F06", BUS, f06),
	PART_SCRIPT("F06 over", BUS, f06_over),
	PART_SCRIPT("F07", BUS, f07),
	PART_SCRIPT("F07 queue", BUS, f07_queue),
	PART_SCRIPT("F08", BUS, f08),
	PART_SCRIPT("F08 hole", BUS, f08_hole),
	PART_SCRIPT("F09", BUS, f09),
	PART_SCRIPT("F09 dar", BUS, f09_dar),
	PART_SCRIPT("F10", BUS, f10),
	PART_SCRIPT("F10 loop", BUS, f10_loop),
	PART_SCRIPT("F10 inside", ALONE, f10_inside),
	PART_SCRIPT("F11", BUS, f11),
	PART_SCRIPT("F12", UNEVEN, f12),
	PART_SCRIPT("F13", BUS, f13),
	PART_SCRIPT("F14", BUS, f14),
	PART_SCRIPT("F15", BUS, f15),
	PART_SCRIPT("F16", ALONE, f16),
	PART_SCRIPT("F17", BUS, f17),
	PART_SCRIPT("F18", BUS, f18),
	PART_SCRIPT("F19", BUS, f19),
	PART_SCRIPT("F19 extended", BUS, f19_extended),
	PART_SCRIPT("F20", BUS, f20),
	PART_SCRIPT("F20 alone", ALONE, f20_alone),
	PART_SCRIPT("F21", BUS, f21),
	PART_SCRIPT("F22", BUS, f22),
	PART_SCRIPT("F23", BUS, f23),
	PART_SCRIPT("F25", BUS, f25),
	PART_SCRIPT("F26", BUS, f26)
};

static const PartKnown known[] = {
	{"N1", "#323"}, {"N2", "#323"}, {"N3", "#323"}, {"N4", "#323"}, {"N5", "#323"}, {"N6", "#323"}, {"N7", "#323"}, {"N8", "#323"}
};

static const PartNeedless needless[] = {
	{"limit put", "a place behind the FIFO would let the part write past the message RAM, into other memory of the machine"},
	{"limit fifo_get", "a shift count, as fifo_put, when the two are equal"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 0, 1, 10, 176, 500, 1000, 5000, 70000};
	static const char *const each[] = {"regs", "get", "put", "count", NULL};
	static const char *const checks[] = {"ram_failed", "fd_dropped", NULL};
	scripts[0].count = fill_all();
	const PartCheck check = {
		.name = "stm32-fdcan", .state = athrill_device_stm32_fdcan_model.state, .configs = CONFIG_COUNT, .open = open_world,
		.close = close_world, .instance = instance_of, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event,
		.tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits), .begin = begin, .begin_count = PART_COUNT(begin),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .checks = checks, .needless = needless, .needless_count = PART_COUNT(needless), .each = each, .runs = 8, .steps = 200
	};
	return part_check_main(&check, argc, argv);
}
