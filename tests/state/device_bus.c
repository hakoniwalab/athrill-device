/*
 * The state of the buses between machines: docs/design/state/device-bus.md.
 * SPDX-License-Identifier: MIT
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "athrill_device_bus.h"
#include "part_check.h"

AthrillDeviceBus *bus_world_open(AthrillDeviceBusKind kind, uint64 cycle_us, uint64 delay_us, uint32 ports);
void bus_world_fault(AthrillDeviceBus *all, uint64 at_us, unsigned from_port, int cut);
void bus_world_close(AthrillDeviceBus *all);
#ifdef _WIN32
__declspec(dllimport)
#endif
void athrill_device_bus_state(AthrillDeviceBus *all, const AthrillStateParts *parts);
const AthrillDeviceBusModule *athrill_device_bus_module(void);

enum { WORK, SUBMIT, CANCEL, STATE, RESET, CLOSE, NEXT, TAKE };
enum { SERIAL = 1, ETHERNET, CAN, RADIO };
enum { RECEIVED = 1, STARTED, SENT, UNACKNOWLEDGED, CANCELLED, LOST };
enum { MAX_PORTS = 3, MAX_REQUESTS = 48, MAX_NOTICES = 48, MAX_EVENTS = 160, MAX_ADDRESSES = 8, FIELDS = 7 };
#define US 1000ULL
#define WINDOW (10U * US)

/* P */
enum { BOTH = 2, MAX_FAULTS = 32 };
typedef struct {
	uint64 at_us;
	unsigned from_port;
	std_bool cut;
} Fault;

typedef struct {
	int kind;
	uint64 cycle, delay;	/* us */
	unsigned ports;
	unsigned nf;
	Fault faults[MAX_FAULTS];
} Setup;
enum { LINE, SLOW_LINE, LAN, CAN_FAST, CAN_SLOW, AIR, CUT, ONE_WAY, JOIN, LATER, PAST, EARLY, REJOINED, RANDOM, CONFIGS = RANDOM + 12 };
static Setup setups[CONFIGS] = {
	{SERIAL, 10, 0, 2}, {SERIAL, 20, 25, 2}, {ETHERNET, 10, 10, 3}, {CAN, 10, 0, 3}, {CAN, 40, 0, 3}, {RADIO, 20, 0, 3},
	{SERIAL, 10, 0, 2, 1, {{10, BOTH, TRUE}}},
	{SERIAL, 10, 0, 2, 2, {{10, 0, TRUE}, {30, 0, FALSE}}},
	{SERIAL, 10, 0, 2, 2, {{10, BOTH, TRUE}, {20, BOTH, FALSE}}},
	{SERIAL, 10, 0, 2, 1, {{20, BOTH, TRUE}}},
	{SERIAL, 10, 0, 2, 2, {{2, 0, TRUE}, {5, 0, FALSE}}},
	{SERIAL, 10, 0, 2, 1, {{8, 1, TRUE}}},
	{SERIAL, 10, 0, 2, 2, {{10, BOTH, TRUE}, {19, 1, FALSE}}}
};

static void random_lists(void)
{
	PartRandom random = {48};
	for (unsigned i = RANDOM; i < CONFIGS; i++) {
		Setup *p = &setups[i];
		*p = setups[i % 2U ? LINE : SLOW_LINE];
		p->nf = 1U + part_random(&random, MAX_FAULTS);
		uint64 at = 0;
		for (unsigned j = 0; j < p->nf; j++) {
			at += part_random(&random, 40);
			unsigned from_port = part_random(&random, 3);
			std_bool cut = part_random(&random, 2);
			p->faults[j] = (Fault){at, from_port, cut};
		}
	}
}

/* A frame, made from a number */
typedef struct {
	uint32 size;
	uint32 as[FIELDS];
	uint8 data[64];
} Frame;

#define TO(n) (n)		/* Ethernet: 0 to 2 a port's address, 3 one that nobody has, 4 a group */
#define BY(n) ((n) << 4)
#define LONG 0x100U		/* 14 bytes, else 10 */

static Frame make_frame(int kind, uint64 content)
{
	Frame f = {0};
	uint32 c = (uint32)content;
	switch (kind) {
	case SERIAL:
		f.size = 1U + (c >> 12 & 1U);
		f.as[0] = c & 0x100U ? 9600 : 115200;
		f.as[1] = 8U + (c >> 12 & 1U);
		f.as[2] = (c >> 9 & 3U) % 3U;
		f.as[3] = 2;
		f.as[4] = c >> 11 & 1U;
		f.data[0] = (uint8)c;
		f.data[1] = f.size > 1U ? 1U : 0U;
		break;
	case CAN:
		f.as[1] = c >> 4 & 1U;		/* extended */
		f.as[0] = f.as[1] ? (0x100U + (c & 3U)) << 18 | (c >> 2 & 3U) : 0x100U + (c & 3U);
		f.as[2] = c >> 5 & 1U;		/* remote */
		f.as[3] = !f.as[2] && (c >> 6 & 1U);	/* fd */
		f.as[4] = f.as[3];
		f.as[5] = c >> 7 & 1U;		/* single shot */
		f.as[6] = f.as[2] ? c >> 8 & 7U : 0U;
		f.size = f.as[2] ? 0U : f.as[3] ? 64U : c >> 8 & 7U;
		memset(f.data, (int)(c >> 11 & 0xffU), f.size);
		break;
	case ETHERNET:
		f.size = c & LONG ? 14U : 10U;
		for (unsigned i = 0; i < 2U; i++) {
			unsigned who = c >> (4U * i) & 7U;
			f.data[6U * i] = who == 4U ? 1U : 2U;
			f.data[6U * i + 5U] = (uint8)who;
		}
		f.data[12] = (uint8)(c >> 12);
		f.data[13] = 0;
		if (!(c & LONG)) {
			memset(f.data + 10, 0, 4);
		}
		break;
	default:
		f.size = c & 31U;
		memset(f.data, (int)(c >> 8 & 0xffU), f.size);
	}
	return f;
}

static AthrillDeviceBusFrame to_module(int kind, const Frame *f)
{
	AthrillDeviceBusFrame m;
	memset(&m, 0, sizeof(m));
	m.data = f->data;
	m.size = f->size;
	if (kind == SERIAL) {
		m.as.serial = (AthrillDeviceBusSerial){f->as[0], (uint8)f->as[1], (uint8)f->as[2], (uint8)f->as[3], (uint8)f->as[4]};
	} else if (kind == CAN) {
		m.as.can = (AthrillDeviceBusCan){f->as[0], (uint8)f->as[1], (uint8)f->as[2], (uint8)f->as[3], (uint8)f->as[4], (uint8)f->as[5],
			f->as[6]};
	}
	return m;
}

static Frame from_module(int kind, const AthrillDeviceBusFrame *m)
{
	Frame f = {.size = m->size};
	if (kind == SERIAL) {
		const AthrillDeviceBusSerial *s = &m->as.serial;
		uint32 as[] = {s->baud, s->data_bits, s->parity, s->stop_half_bits, s->is_break};
		memcpy(f.as, as, sizeof(as));
	} else if (kind == CAN) {
		const AthrillDeviceBusCan *c = &m->as.can;
		uint32 as[] = {c->id, c->extended, c->remote, c->fd, c->bit_rate_switch, c->single_shot, c->length};
		memcpy(f.as, as, sizeof(as));
	}
	memcpy(f.data, m->data, f.size < sizeof(f.data) ? f.size : sizeof(f.data));
	return f;
}

static void tell_frame(const Frame *f)
{
	uint64 sum = 0;
	for (unsigned i = 0; i < FIELDS; i++) {
		sum = sum * 1000003U + f->as[i];
	}
	for (unsigned i = 0; i < f->size && i < sizeof(f->data); i++) {
		sum = sum * 31U + f->data[i];
	}
	part_output('z', f->size);
	part_output('h', sum % 1000000007U);
}

static void tell_event(uint32 kind, uint64 time, uint64 start, uint64 end, uint32 sender, uint64 request)
{
	part_output('k', kind);
	part_output('t', time);
	part_output('s', start);
	part_output('e', end);
	part_output('p', sender);
	part_output('r', request);
}

/* SUBMIT: a = who | from << 8 | length << 16 */
static const int64_t froms[] = {0, -1000, -15000, -40000, 7000, 25000};
static const uint32 lengths[] = {10000, 1000, 15000, 48000};
static uint64 from_of(uint64 a, uint64 now)
{
	int64_t from = froms[(a >> 8 & 0xffU) % PART_COUNT(froms)];
	return from < 0 && (uint64)-from > now ? 0U : now + (uint64)from;
}
#define LENGTH_OF(a) lengths[((a) >> 16) % PART_COUNT(lengths)]

/* The module with its machines */

typedef struct {
	const Setup *p;
	AthrillDeviceBus *bus;
	AthrillDeviceBusPort *ports[MAX_PORTS];
} World;

static void *open_world(unsigned config, std_bool restoring)
{
	const AthrillDeviceBusModule *module = athrill_device_bus_module();
	World *w = calloc(1, sizeof(*w));
	(void)restoring;	/* a new machine resets its devices, and so tells the bus, also before a restore */
	w->p = &setups[config];
	w->bus = bus_world_open((AthrillDeviceBusKind)w->p->kind, w->p->cycle, w->p->delay, w->p->ports);
	for (unsigned i = 0; i < w->p->nf; i++) {
		const Fault *fault = &w->p->faults[i];
		bus_world_fault(w->bus, fault->at_us, fault->from_port, fault->cut);
	}
	for (unsigned i = w->p->ports; i-- > 0U;) {
		w->ports[i] = module->ops->open(w->bus, i, "line", 0x1000, (AthrillDeviceBusKind)w->p->kind);
	}
	if (!module->ready(w->bus)) {
		part_fail("the bus is not ready");
	}
	for (unsigned i = 0; i < w->p->ports; i++) {
		module->ops->reset(w->ports[i], (AthrillSimTime){0});
	}
	return w;
}

static void close_world(void *world)
{
	bus_world_close(((World *)world)->bus);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->bus; }

static const AthrillStateIo *begin(void *context, const char *kind, const char *name, const char *type, uint32_t version)
{
	if (strcmp(kind, "bus") || strcmp(name, "") || strcmp(type, "athrill-device-bus") || version != 2U) {
		part_fail("the bus is saved as %s %s %s %u", kind, name, type, (unsigned)version);
	}
	return context;
}

static void end(void *context) { (void)context; }

static void fields(void *bus, const AthrillStateIo *io)
{
	AthrillStateParts parts = {ATHRILL_STATE_ABI, sizeof(parts), io->mode, (void *)io, .begin = begin, .end = end};
	athrill_device_bus_state(bus, &parts);
}
static const AthrillDeviceStateOps bus_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "athrill-device-bus", 2, NULL, fields, NULL, NULL
};

static uint64 call(void *world, const PartEvent *e, uint64 t)
{
	World *w = world;
	const AthrillDeviceBusModule *module = athrill_device_bus_module();
	const AthrillDeviceBusOps *ops = module->ops;
	AthrillDeviceBusPort *port = w->ports[(e->a & 0xffU) % w->p->ports];
	const AthrillSimTime now = {t};
	switch (e->op) {
	case WORK:
		module->work(w->bus, now);
		return 0;
	case SUBMIT: {
		Frame f = make_frame(w->p->kind, e->b);
		AthrillDeviceBusFrame m = to_module(w->p->kind, &f);
		uint64 number = ops->submit(port, now, (AthrillSimTime){from_of(e->a, t)}, LENGTH_OF(e->a), &m);
		memset(&f, 0xee, sizeof(f));	/* the bus has a copy */
		return number;
	}
	case CANCEL:
		ops->cancel(port, now, e->b);
		return 0;
	case STATE:
		ops->set_state(port, now, (uint32)e->b);
		return 0;
	case RESET:
		ops->reset(port, now);
		return 0;
	case CLOSE:
		ops->close(port, now);
		return 0;
	case NEXT:
		return ops->next_event(port).ns;
	default: {
		AthrillDeviceBusEvent event;
		if (!ops->take(port, now, &event)) {
			return 0;
		}
		tell_event(event.kind, event.time.ns, event.start.ns, event.end.ns, event.sender, event.request);
		if (event.kind == ATHRILL_DEVICE_BUS_RECEIVED) {
			Frame f = from_module(w->p->kind, &event.frame);
			tell_frame(&f);
		}
		return 1;
	}
	}
}

/* F, from docs/device-bus.md */

#define LINES(X) X(A01) X(A02) X(A03) X(A04) X(A05) X(A06) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(L01) X(L02) X(L03) X(L04) X(L05) \
	X(S01) X(S02) X(S03) X(S04) X(R01) X(R02) X(R03) X(R04) X(R05) X(E01) X(E02) X(E03) X(E04) X(E05)
PART_LINES(LINES);

typedef struct {
	uint64 number, from, length;
	Frame frame;
} Request;

typedef struct {
	uint32 kind;		/* CANCEL is 1, STATE 2, RESET 3, CLOSE 4 */
	uint64 time, value;
} Notice;

typedef struct {
	uint32 kind;
	uint64 time, start, end;
	uint32 sender;
	uint64 request;
	Frame frame;
} Event;

typedef struct {
	uint64 sent, received, nobody, deaf, cancelled, late, lost, ties, unacknowledged, tiny, cut;
} Counts;

typedef struct {
	Request requests[MAX_REQUESTS];
	Notice notices[MAX_NOTICES];
	Event events[MAX_EVENTS];
	unsigned nr, nn, ne;
	uint64 next, life, last_reset, line_free;
	uint32 state;
	std_bool closed;
	Counts count;
} Port;

typedef struct {
	const Setup *p;
	Port ports[MAX_PORTS];
	uint64 worked, can_free, clock, next_work;
	std_bool cut[2];
	unsigned next_fault;
	std_bool frame_goes, lost_waits;	/* for the moments */
	struct {
		uint8 mac[6];
		uint32 port;
	} addresses[MAX_ADDRESSES];
	unsigned na;
} F;

static void tell(Port *p, uint32 kind, uint64 time, uint64 value)
{
	L(A03);
	if (p->nn == MAX_NOTICES) {
		part_fail("too many notices in F");
		return;
	}
	p->notices[p->nn++] = (Notice){kind, time, value};
}

static void reset_port(Port *p, uint64 t)
{
	L(A04);
	p->life = p->next;
	p->last_reset = t;
	unsigned kept = 0;
	for (unsigned i = 0; i < p->ne; i++) {
		if (p->events[i].kind == RECEIVED) {
			p->events[kept++] = p->events[i];
		}
	}
	p->ne = kept;
	tell(p, 3, t, p->next);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->p = &setups[config];
	f->next_work = WINDOW;
	for (unsigned i = 0; i < f->p->ports; i++) {
		reset_port(&f->ports[i], 0);
	}
}

/* Later is the one that is told later: time, sender, request, kind */
static std_bool later(const Event *a, const Event *b)
{
	if (a->time != b->time) {
		return a->time > b->time;
	}
	if (a->sender != b->sender) {
		return a->sender > b->sender;
	}
	return a->request != b->request ? a->request > b->request : a->kind > b->kind;
}

static void put(Port *p, Event e)
{
	if (p->ne == MAX_EVENTS) {
		part_fail("too many events in F");
		return;
	}
	unsigned i = p->ne++;
	while (i > 0U && later(&p->events[i - 1U], &e)) {
		p->events[i] = p->events[i - 1U];
		i--;
	}
	p->events[i] = e;
}

/* An answer to the sender */
static void answer(F *f, unsigned n, const Request *r, uint32 kind, uint64 time, uint64 start_, uint64 end_)
{
	if (r->number < f->ports[n].life) {
		L(R04);
		return;
	}
	put(&f->ports[n], (Event){.kind = kind, .time = time, .start = start_, .end = end_, .sender = n, .request = r->number});
}

static void forget(F *f, uint32 port)
{
	unsigned kept = 0;
	for (unsigned i = 0; i < f->na; i++) {
		if (f->addresses[i].port != port) {
			f->addresses[kept++] = f->addresses[i];
		}
	}
	f->na = kept;
}

static void learn(F *f, const uint8 *mac, uint32 port)
{
	unsigned i = 0;
	while (i < f->na && memcmp(f->addresses[i].mac, mac, 6) < 0) {
		i++;
	}
	if (i == f->na || memcmp(f->addresses[i].mac, mac, 6) != 0) {
		memmove(&f->addresses[i + 1U], &f->addresses[i], (f->na - i) * sizeof(f->addresses[0]));
		f->na++;
	}
	memcpy(f->addresses[i].mac, mac, 6);
	f->addresses[i].port = port;
}

static void drop_request(Port *p, unsigned i)
{
	p->nr--;
	memmove(&p->requests[i], &p->requests[i + 1U], (p->nr - i) * sizeof(p->requests[0]));
}

static void apply(F *f, unsigned n)
{
	Port *p = &f->ports[n];
	Notice notice = p->notices[0];
	p->nn--;
	memmove(&p->notices[0], &p->notices[1], p->nn * sizeof(p->notices[0]));
	if (notice.kind == 1U) {
		for (unsigned i = 0; i < p->nr; i++) {
			if (p->requests[i].number == notice.value) {
				L(W02);
				answer(f, n, &p->requests[i], CANCELLED, notice.time, notice.time, notice.time);
				drop_request(p, i);
				p->count.cancelled++;
				return;
			}
		}
		L(W03);
	} else if (notice.kind == 2U) {
		L(W04);
		p->state = (uint32)notice.value;
	} else {
		L(W05);
		p->state = 0;
		while (p->nr && p->requests[0].number < notice.value) {
			drop_request(p, 0);
			p->count.cancelled++;
		}
		forget(f, n);
		if (notice.kind == 4U) {
			L(W06);
			p->closed = TRUE;
		}
	}
}

/* The bits of the arbitration field in the order on the line: 11 of the ID, RTR or SRR, IDE, 18 of the ID, RTR */
static uint32 field(const Request *r)
{
	const uint32 *as = r->frame.as;
	return as[1] ? (as[0] >> 18 & 0x7ffU) << 21 | 3U << 19 | (as[0] & 0x3ffffU) << 1 | as[2] : as[0] << 21 | as[2] << 20;
}

/* The one that a port offers at a time, or -1 */
static int offered(const Port *p, uint64 t)
{
	int best = -1;
	for (unsigned i = 0; i < p->nr; i++) {
		if (p->requests[i].from <= t && (best < 0 || field(&p->requests[i]) < field(&p->requests[best]))) {
			best = (int)i;
		}
	}
	return best;
}

static uint64 start_of(const F *f, unsigned n)
{
	const Port *p = &f->ports[n];
	uint64 from = PART_NO_CLOCK, line = f->p->kind == CAN ? f->can_free : p->line_free;
	for (unsigned i = 0; i < (f->p->kind == CAN ? p->nr : p->nr != 0U); i++) {
		from = p->requests[i].from < from ? p->requests[i].from : from;
	}
	return from < line ? line : from;
}

static void send(F *f, unsigned n, const Request *r, uint64 t)
{
	Port *p = &f->ports[n];
	uint64 over = t + r->length;
	int only = -1;
	std_bool acknowledged = f->p->kind != CAN, somebody = FALSE;
	L(S01);
	p->line_free = over;
	if (f->p->kind == CAN) {
		L(S02);
		f->can_free = over;
		answer(f, n, r, STARTED, t, t, over);
	}
	f->frame_goes = over > f->clock;
	if (f->p->kind == SERIAL && f->cut[n]) {
		L(R05);
		p->count.cut++;
		goto sent;
	}
	if (f->p->kind == ETHERNET && r->frame.size < 14U) {
		L(E04);
		p->count.tiny++;
		goto sent;
	}
	if (f->p->kind == ETHERNET) {
		if (!(r->frame.data[6] & 1U)) {
			L(E01);
			learn(f, r->frame.data + 6, n);
		}
		for (unsigned i = 0; i < f->na && !(r->frame.data[0] & 1U); i++) {
			if (memcmp(f->addresses[i].mac, r->frame.data, 6) == 0) {
				only = (int)f->addresses[i].port;
			}
		}
		if (only == (int)n) {
			L(E05);
			goto sent;
		}
		if (only >= 0) {
			L(E02);
		} else {
			L(E03);
		}
	}
	for (unsigned i = 0; i < f->p->ports; i++) {
		Port *to = &f->ports[i];
		if (i == n || to->closed || (only >= 0 && only != (int)i)) {
			continue;
		}
		somebody = TRUE;
		acknowledged |= (to->state & 2U) != 0U;
		if (to->state & 1U) {
			L(R01);
			put(to, (Event){RECEIVED, over + f->p->delay * US, t, over, n, r->number, r->frame});
			to->count.received++;
		} else {
			L(R02);
			p->count.deaf++;
		}
	}
	if (!somebody) {
		L(R03);
		p->count.nobody++;
	}
	if (!acknowledged) {
		L(S04);
		p->count.unacknowledged++;
		answer(f, n, r, UNACKNOWLEDGED, over, t, over);
		return;
	}
sent:
	L(S03);
	p->count.sent++;
	answer(f, n, r, SENT, over, t, over);
}

static void can_frame(F *f, uint64 t)
{
	int offer[MAX_PORTS], first = -1;
	L(L02);
	for (unsigned i = 0; i < f->p->ports; i++) {
		offer[i] = offered(&f->ports[i], t);
		if (offer[i] >= 0 && (first < 0 || field(&f->ports[i].requests[offer[i]]) < field(&f->ports[first].requests[offer[first]]))) {
			first = (int)i;
		}
	}
	Request best = f->ports[first].requests[offer[first]];
	for (unsigned i = 0; i < f->p->ports; i++) {
		Port *p = &f->ports[i];
		if (offer[i] < 0 || (int)i == first) {
			continue;
		}
		Request *r = &p->requests[offer[i]];
		L(L03);
		if (field(r) == field(&best)) {
			L(L05);
			p->count.ties++;
		}
		p->count.lost++;
		answer(f, i, r, LOST, t, t, t);
		if (r->frame.as[5]) {
			L(L04);
			drop_request(p, (unsigned)offer[i]);
		} else {
			f->lost_waits = TRUE;
		}
	}
	drop_request(&f->ports[first], (unsigned)offer[first]);
	send(f, (unsigned)first, &best, t);
}

static void work(F *f, uint64 boundary)
{
	f->next_work = boundary - boundary % WINDOW + WINDOW;
	if (boundary % (f->p->cycle * US)) {
		return;
	}
	L(W01);
	f->frame_goes = f->lost_waits = FALSE;
	for (;;) {
		unsigned teller = 0, sender = 0;
		uint64 told = PART_NO_CLOCK, starts = PART_NO_CLOCK;
		for (unsigned i = f->p->ports; i-- > 0U;) {
			const Port *p = &f->ports[i];
			if (p->nn && p->notices[0].time <= told) {
				told = p->notices[0].time;
				teller = i;
			}
			if (p->nr && start_of(f, i) <= starts) {
				starts = start_of(f, i);
				sender = i;
			}
		}
		if (f->next_fault < f->p->nf) {
			const Fault *fault = &f->p->faults[f->next_fault];
			const uint64 time = fault->at_us * US;
			if (time < boundary && time <= told && time <= starts) {
				L(W07);
				for (unsigned i = 0; i < 2; i++) {
					if (fault->from_port == BOTH || fault->from_port == i) {
						f->cut[i] = fault->cut;
					}
				}
				f->next_fault++;
				continue;
			}
		}
		if ((told < starts ? told : starts) >= boundary) {
			break;
		}
		if (told <= starts) {
			apply(f, teller);
		} else if (f->p->kind == CAN) {
			can_frame(f, starts);
		} else {
			L(L01);
			Request r = f->ports[sender].requests[0];
			drop_request(&f->ports[sender], 0);
			send(f, sender, &r, starts);
		}
	}
	f->worked = boundary;
}

static uint64 formula(void *context, const PartEvent *e, uint64 t, unsigned known)
{
	F *f = context;
	unsigned n = (unsigned)(e->a & 0xffU) % f->p->ports;
	Port *p = &f->ports[n];
	(void)known;
	f->clock = t;
	switch (e->op) {
	case WORK:
		work(f, t);
		return 0;
	case SUBMIT: {
		uint64 from = from_of(e->a, t), earliest = f->worked > p->last_reset ? f->worked : p->last_reset;
		L(A01);
		if (from < earliest) {
			L(A02);
			from = earliest;
			p->count.late++;
		}
		if (p->nr == MAX_REQUESTS) {
			part_fail("too many requests in F");
			return 0;
		}
		p->requests[p->nr++] = (Request){p->next, from, LENGTH_OF(e->a), make_frame(f->p->kind, e->b)};
		return p->next++;
	}
	case CANCEL:
	case STATE:
		tell(p, e->op == CANCEL ? 1 : 2, t, e->op == CANCEL ? e->b : (uint32)e->b);
		return 0;
	case RESET:
		reset_port(p, t);
		return 0;
	case CLOSE:
		tell(p, 4, t, p->next);
		return 0;
	case NEXT:
		L(A05);
		return p->ne ? p->events[0].time : PART_NO_CLOCK;
	default:
		if (!p->ne || p->events[0].time > t) {
			return 0;
		}
		L(A06);
		tell_event(p->events[0].kind, p->events[0].time, p->events[0].start, p->events[0].end, p->events[0].sender, p->events[0].request);
		if (p->events[0].kind == RECEIVED) {
			tell_frame(&p->events[0].frame);
		}
		p->ne--;
		memmove(&p->events[0], &p->events[1], p->ne * sizeof(p->events[0]));
		return 1;
	}
}

static void x_frame(PartX *to, int kind, const Frame *f)
{
	static const char *const serial[] = {"as.serial.baud", "as.serial.data_bits", "as.serial.parity", "as.serial.stop_half_bits",
		"as.serial.is_break"};
	static const char *const can[] = {"as.can.id", "as.can.extended", "as.can.remote", "as.can.fd", "as.can.bit_rate_switch",
		"as.can.single_shot", "as.can.length"};
	part_x(to, "size", f->size);
	for (unsigned i = 0; kind == SERIAL && i < PART_COUNT(serial); i++) {
		part_x(to, serial[i], f->as[i]);
	}
	for (unsigned i = 0; kind == CAN && i < PART_COUNT(can); i++) {
		part_x(to, can[i], f->as[i]);
	}
	part_x_bytes(to, "bytes", f->data, f->size);
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "can_free", f->can_free);
	part_x(to, "worked", f->worked);
	part_x(to, "cut", f->cut[0] + 2U * f->cut[1]);
	for (unsigned n = 0; n < f->p->ports; n++) {
		const Port *p = &f->ports[n];
		part_x(to, "requests.count", p->nr);
		for (unsigned i = 0; i < p->nr; i++) {
			part_x(to, "number", p->requests[i].number);
			part_x(to, "from", p->requests[i].from);
			part_x(to, "length", p->requests[i].length);
			x_frame(to, f->p->kind, &p->requests[i].frame);
		}
		part_x(to, "notices.count", p->nn);
		for (unsigned i = 0; i < p->nn; i++) {
			part_x(to, "kind", p->notices[i].kind);
			part_x(to, "time", p->notices[i].time);
			part_x(to, "value", p->notices[i].value);
		}
		part_x(to, "next_request", p->next);
		part_x(to, "life_start", p->life);
		part_x(to, "last_reset", p->last_reset);
		part_x(to, "state", p->state);
		part_x(to, "closed", p->closed);
		part_x(to, "line_free", p->line_free);
		part_x(to, "events.count", p->ne);
		for (unsigned i = 0; i < p->ne; i++) {
			const Event *e = &p->events[i];
			part_x(to, "event.kind", e->kind);
			part_x(to, "event.time.ns", e->time);
			part_x(to, "event.start.ns", e->start);
			part_x(to, "event.end.ns", e->end);
			part_x(to, "event.sender", e->sender);
			part_x(to, "event.request", e->request);
			if (e->kind == RECEIVED) {
				x_frame(to, f->p->kind, &e->frame);
			}
		}
		part_x(to, "count.sent", p->count.sent);
		part_x(to, "count.received", p->count.received);
		part_x(to, "count.nobody", p->count.nobody);
		part_x(to, "count.deaf", p->count.deaf);
		part_x(to, "count.cancelled", p->count.cancelled);
		part_x(to, "count.overflow", 0);
		part_x(to, "count.late", p->count.late);
		part_x(to, "count.lost", p->count.lost);
		part_x(to, "count.ties", p->count.ties);
		part_x(to, "count.unacknowledged", p->count.unacknowledged);
		part_x(to, "count.short_frames", p->count.tiny);
		part_x(to, "count.cut", p->count.cut);
	}
	part_x(to, "addresses.count", f->na);
	for (unsigned i = 0; i < f->na; i++) {
		part_x_bytes(to, "mac", f->addresses[i].mac, 6);
		part_x(to, "port", f->addresses[i].port);
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	char name[32];
	PART_CHECK(part_value(saved, "worked") <= clock && part_value(saved, "worked") % (f->p->cycle * US) == 0U, "C01");
	PART_CHECK(f->p->kind == CAN || part_value(saved, "can_free") == 0U, "C02");
	PART_CHECK(f->p->kind == ETHERNET || part_value(saved, "addresses.count") == 0U, "C03");
	PART_CHECK(f->p->kind == SERIAL || part_value(saved, "cut") == 0U, "C06");
	for (unsigned n = 0, at = 0; n < f->p->ports; n++) {
		snprintf(name, sizeof(name), "next_request[%u]", n);
		uint64 next = part_value(saved, name);
		snprintf(name, sizeof(name), "life_start[%u]", n);
		PART_CHECK(part_value(saved, name) <= next, "C04");
		for (unsigned i = 0; i < f->ports[n].nr; i++) {
			snprintf(name, sizeof(name), "number[%u]", at++);
			PART_CHECK(part_value(saved, name) < next, "C05");
		}
	}
}

static uint64 due(const void *context) { return ((const F *)context)->next_work; }

static PartEvent event(PartRandom *random, const void *context)
{
	const F *f = context;
	uint32 n = part_random(random, f->p->ports), what = part_random(random, 100);
	const Port *p = &f->ports[n];
	if (what < 30U && p->nr < 6U && p->ne < 60U && f->ports[(n + 1U) % f->p->ports].ne < 60U) {
		uint32 from = part_random(random, PART_COUNT(froms)), length = part_random(random, PART_COUNT(lengths));
		uint64 content = part_random(random, 1U << 20);
		if (f->p->kind == ETHERNET) {
			uint32 to = part_random(random, 5), by = part_random(random, 8);
			content = to | (by < 5U ? by : n) << 4 | (part_random(random, 6) ? LONG : 0U);
			content |= part_random(random, 256) << 12;
		}
		return (PartEvent){SUBMIT, n | from << 8 | length << 16, content};
	}
	if (what < 36U) {
		uint32 back = part_random(random, 4);
		return (PartEvent){CANCEL, n, p->next > back ? p->next - 1U - back : 0U};
	}
	if (what < 46U) {
		return (PartEvent){STATE, n, part_random(random, 4) ? 3U : part_random(random, 4)};
	}
	if (what < 48U) {
		return (PartEvent){RESET, n, 0};
	}
	if (what < 49U && part_random(random, 4) == 0U) {
		return (PartEvent){CLOSE, n, 0};
	}
	return (PartEvent){what < 60U ? NEXT : TAKE, n, 0};
}

/* The examples of docs/device-bus.md and its tests. Times in ns */
#define A_FRAME(wait, who, length, content, number) {wait, {SUBMIT, (who) | (length) << 16, content}, number, ""}
#define W(wait) {wait, {WORK, 0, 0}, 0, ""}
#define LISTEN(who, state) {0, {STATE, who, state}, 0, ""}
#define NOTHING(wait, who) {wait, {TAKE, who, 0}, 0, ""}
#define GET(wait, who, text) {wait, {TAKE, who, 0}, 1, text}
#define NEXT_IS(who, time) {0, {NEXT, who, 0}, time, ""}
#define OUT(k, t, s, e, p, r) "k" #k " t" #t " s" #s " e" #e " p" #p " r" #r

/* DB-22, DB-26: over a boundary, seen at its arrival */
static const PartStep f01[] = {
	LISTEN(1, 3), A_FRAME(1000, 0, 2, 'x', 0), W(9000), NEXT_IS(1, 16000), NOTHING(5999, 1),
	{1, {TAKE, 1, 0}, 1, NULL}, GET(0, 0, OUT(3, 16000, 1000, 16000, 0, 0)), NOTHING(0, 0)
};
/* DB-10: the second waits for the line. DB-15: a reset cancels it, the first arrives. DB-03: its answer is not told */
static const PartStep f02[] = {
	LISTEN(1, 3), A_FRAME(1000, 0, 3, 'x', 0), A_FRAME(0, 0, 0, 'y', 1), W(9000), {2000, {RESET, 0, 0}, 0, ""},
	A_FRAME(1000, 0, 1, 'z', 2), W(7000), W(10000), W(10000), {9000, {TAKE, 1, 0}, 1, NULL}, NOTHING(0, 1), W(1000),
	GET(0, 0, OUT(3, 50000, 49000, 50000, 0, 2)), {0, {TAKE, 1, 0}, 1, NULL}, NOTHING(0, 0), NOTHING(0, 1)
};
/* DB-41 to DB-44: the lower ID first, the other loses and waits. Nobody acknowledges at last */
static const PartStep f03[] = {
	LISTEN(2, 3), A_FRAME(1000, 0, 0, 1, 0), A_FRAME(0, 1, 0, 0, 0), W(9000), GET(0, 0, OUT(6, 1000, 1000, 1000, 0, 0)),
	GET(0, 1, OUT(2, 1000, 1000, 11000, 1, 0)), NOTHING(0, 0), LISTEN(2, 1), GET(1000, 1, OUT(3, 11000, 1000, 11000, 1, 0)), W(9000),
	GET(0, 0, OUT(2, 11000, 11000, 21000, 0, 0)), GET(1000, 0, OUT(4, 21000, 11000, 21000, 0, 0)), {0, {TAKE, 2, 0}, 1, NULL},
	{0, {TAKE, 2, 0}, 1, NULL}
};
/* DB-45, DB-43: equal fields, the lower port goes first, and a single shot is over */
static const PartStep f04[] = {
	LISTEN(2, 3), A_FRAME(1000, 1, 0, 0x80, 0), A_FRAME(0, 0, 0, 0, 0), W(9000), GET(0, 1, OUT(6, 1000, 1000, 1000, 1, 0)),
	W(10000), W(10000), NOTHING(0, 1), GET(0, 0, OUT(2, 1000, 1000, 11000, 0, 0))
};
/* DB-13: a cancel in time, and one too late */
static const PartStep f05[] = {
	A_FRAME(1000, 0, 0, 0, 0), {0, {CANCEL, 0, 0}, 0, ""}, A_FRAME(1000, 0, 0, 0, 1), {1000, {CANCEL, 0, 1}, 0, ""}, W(7000),
	GET(0, 0, OUT(5, 1000, 1000, 1000, 0, 0)), GET(0, 0, OUT(2, 2000, 2000, 12000, 0, 1)), NOTHING(0, 0)
};
/* Ethernet: to all, then to the address learned, forgotten with a reset, too short, to itself */
static const PartStep f06[] = {
	LISTEN(0, 1), LISTEN(1, 1), LISTEN(2, 1), A_FRAME(1000, 0, 1, TO(1) | BY(0) | LONG, 0), W(9000), {10000, {TAKE, 1, 0}, 1, NULL},
	{0, {TAKE, 2, 0}, 1, NULL}, A_FRAME(0, 1, 1, TO(0) | BY(1) | LONG, 0), W(0), W(10000), W(10000), {0, {TAKE, 0, 0}, 1, NULL},
	NOTHING(0, 2), {0, {TAKE, 0, 0}, 1, NULL}, {0, {RESET, 0, 0}, 0, ""}, LISTEN(0, 1), A_FRAME(0, 1, 1, TO(0) | BY(1) | LONG, 1),
	A_FRAME(0, 2, 1, TO(1) | BY(2), 0), A_FRAME(0, 1, 1, TO(1) | BY(1) | LONG, 2), W(10000), W(10000), {0, {TAKE, 2, 0}, 1, NULL},
	{0, {TAKE, 0, 0}, 1, NULL}
};
/* DB-16: a machine ends, and nobody is there. DB-27: a time before the boundary */
static const PartStep f07[] = {
	LISTEN(1, 1), {5000, {CLOSE, 1, 0}, 0, ""}, W(5000), {1000, {SUBMIT, 2U << 8, 'x'}, 0, ""}, W(9000), NEXT_IS(0, 20000),
	GET(0, 0, OUT(3, 20000, 10000, 20000, 0, 0)), NOTHING(20000, 1)
};
/* DB-48, DB-49: starts at 9999, 10000, 19999 and 20000 */
static const PartStep f08[] = {
	LISTEN(0, 1), LISTEN(1, 1), A_FRAME(9999, 0, 1, 'a', 0), W(1), A_FRAME(0, 1, 0, 'b', 0),
	A_FRAME(9999, 0, 1, 'c', 1), W(1), A_FRAME(0, 1, 1, 'd', 1), W(10000),
	GET(0, 0, OUT(3, 10999, 9999, 10999, 0, 0)), GET(0, 0, OUT(3, 20999, 19999, 20999, 0, 1)),
	{0, {TAKE, 0, 0}, 1, NULL}, NOTHING(0, 0), {0, {TAKE, 1, 0}, 1, NULL},
	GET(0, 1, OUT(3, 20000, 10000, 20000, 1, 0)), GET(0, 1, OUT(3, 21000, 20000, 21000, 1, 1)), NOTHING(0, 1)
};
/* One direction is cut while the other goes on. */
static const PartStep f09[] = {
	LISTEN(0, 1), LISTEN(1, 1), A_FRAME(5000, 0, 0, 'a', 0), A_FRAME(0, 0, 0, 'b', 1),
	A_FRAME(0, 0, 0, 'c', 2), A_FRAME(0, 0, 0, 'd', 3), W(5000), A_FRAME(0, 1, 1, 'x', 0),
	W(10000), W(10000), W(10000), W(10000), {0, {TAKE, 0, 0}, 1, NULL}, GET(0, 1, OUT(3, 11000, 10000, 11000, 1, 0)),
	{0, {TAKE, 1, 0}, 1, NULL}, {0, {TAKE, 1, 0}, 1, NULL}, NOTHING(0, 1)
};
/* DB-50: the other end is deaf, then closed. */
static const PartStep f10[] = {
	W(10000), A_FRAME(0, 0, 1, 'a', 0), {1000, {CLOSE, 1, 0}, 0, ""}, A_FRAME(0, 0, 1, 'b', 1), W(9000),
	GET(0, 0, OUT(3, 11000, 10000, 11000, 0, 0)), GET(0, 0, OUT(3, 12000, 11000, 12000, 0, 1)), NOTHING(0, 1)
};
static const PartScript scripts[] = {
	PART_SCRIPT("F01", LINE, f01), PART_SCRIPT("F02", LINE, f02), PART_SCRIPT("F03", CAN_FAST, f03), PART_SCRIPT("F04", CAN_FAST, f04),
	PART_SCRIPT("F05", CAN_FAST, f05), PART_SCRIPT("F06", LAN, f06), PART_SCRIPT("F07", LINE, f07),
	PART_SCRIPT("F08", JOIN, f08), PART_SCRIPT("F09", ONE_WAY, f09), PART_SCRIPT("F10", CUT, f10)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; const Port *a = &f->ports[0], *b = &f->ports[1]; (void)last; (void)t; (void)a; (void)b; return condition; }
AT(s01, f->p->kind == SERIAL && last->op == WORK && f->frame_goes)
AT(s02, f->p->kind == ETHERNET && last->op == WORK && f->frame_goes)
AT(s03, f->p->kind == CAN && last->op == WORK && f->frame_goes)
AT(s04, f->p->kind == RADIO && last->op == WORK && f->frame_goes)
AT(s05, last->op == WORK && a->nr > 1U && a->line_free > t)
AT(s06, last->op == WORK && f->lost_waits)
AT(s07, last->op == WORK && f->worked != t && a->nn && b->nr)
AT(s08, last->op == RESET && a->nr && a->ne)
AT(s09, f->na > 1U && a->ne)
AT(s10, b->closed && a->nr)
AT(s11, last->op == WORK && f->p->nf && !f->cut[0] && f->next_fault == 0U && a->line_free > t && a->nr)
AT(s12, last->op == WORK && f->cut[0] && a->nr && f->next_fault < f->p->nf && !f->p->faults[f->next_fault].cut)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}, {"S10", s10},
	{"S11", s11}, {"S12", s12}
};

static std_bool always(const void *context) { (void)context; return TRUE; }
static std_bool no_can(const void *context) { return ((const F *)context)->p->kind != CAN; }
static std_bool no_lan(const void *context) { return ((const F *)context)->p->kind != ETHERNET; }
static std_bool no_serial(const void *context) { return ((const F *)context)->p->kind != SERIAL; }
static std_bool waits_first(const void *context) { return ((const F *)context)->ports[0].nr != 0U; }
static const PartBad bad[] = {
	{"C01", "worked", 1, always}, {"C02", "can_free", 5, no_can}, {"C03", "addresses.count", 1, no_lan}, {"C04", "life_start", 1ULL << 40, always},
	{"C05", "number", 1ULL << 40, waits_first}, {"C06", "cut", 1, no_serial}
};

/* The same four characters as in F09. Save at 10 or 20 us. */
static void another_list(const char *name, uint64 at, unsigned config, int whole)
{
	World *old = open_world(CUT, FALSE);
	World *restored = open_world(config, TRUE);
	World *run = whole < 0 ? NULL : open_world((unsigned)whole, FALSE);
	uint64 clock = 0;
	for (unsigned i = 0; clock < at; i++) {
		clock += f09[i].wait;
		if (run) {
			part_compare(name, old, run, &f09[i].event, clock);
		} else {
			call(old, &f09[i].event, clock);
		}
	}
	PartX *saved = part_save(old);
	const char *reason = part_refusal(restored, saved);
	if (run == NULL) {
		if (!reason || strcmp(reason, "the faults disagree with the saved cut")) {
			part_fail("%s: the new list must be refused", name);
		}
	} else {
		if (reason) {
			part_fail("%s: %s", name, reason);
		}
		part_load(restored, saved);
		const PartEvent work = {WORK, 0, 0};
		for (clock += WINDOW; clock <= 50000; clock += WINDOW) {
			part_compare(name, run, restored, &work, clock);
		}
		PartX *expected = part_save(run), *actual = part_save(restored);
		part_compare_x(name, expected, actual);
		part_free(expected);
		part_free(actual);
		for (unsigned n = 0; n < 2; n++) {
			const PartEvent take = {TAKE, n, 0};
			for (unsigned i = 0; i < 5; i++) {
				part_compare(name, run, restored, &take, clock);
			}
		}
		close_world(run);
	}
	part_free(saved);
	close_world(old);
	close_world(restored);
}

static void more(void)
{
	another_list("N01", 10000, LATER, LATER);
	another_list("N02", 10000, LINE, LINE);
	another_list("N03", 20000, JOIN, JOIN);
	another_list("N04", 20000, LINE, CUT);
	another_list("N05", 10000, EARLY, -1);
	another_list("N06", 20000, REJOINED, -1);
	another_list("N07", 10000, PAST, PAST);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1000, 1000, 3000, 5000, 9999, 10000};
	static const char *const checks[] = {"count.sent", "count.received", "count.nobody", "count.deaf", "count.cancelled", "count.overflow",
		"count.late", "count.lost", "count.ties", "count.unacknowledged", "count.short_frames", "count.cut", NULL};	/* only in the report at the end */
	static const char left_out[] = "it and what follows would be left out: no harm, but the run would not be the same";
	static const PartNeedless needless[] = {
		{"limit kind", "the bus passes over it"},
		{"limit cut", "only the two directions of a serial line have a meaning"},
		{"refuse the faults disagree with the saved cut", "a different line would go on from the snapshot"},
		{"refuse a notice without a kind", left_out}, {"refuse a request without a length", left_out},
		{"refuse an event without a kind", left_out}
	};
	const PartCheck check = {
		.name = "device-bus", .state = &bus_state, .configs = CONFIGS, .open = open_world, .close = close_world, .instance = instance,
		.model = call, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due, .conditions = conditions,
		.lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {WORK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments), .bad = bad,
		.bad_count = PART_COUNT(bad), .needless = needless, .needless_count = PART_COUNT(needless), .checks = checks, .more = more,
		.steps = 300, .broken = 1000
	};
	random_lists();
	return part_check_main(&check, argc, argv);
}
