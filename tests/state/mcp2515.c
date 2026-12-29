/* docs/design/state/mcp2515.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"
#include "athrill_can_frame.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, SELECT, BYTE, FRAME_IN, REPLY, RESET };
enum { BFPCTRL = 0x0c, TXRTSCTRL, CANSTAT, CANCTRL, TEC = 0x1c, REC, CNF3 = 0x28, CNF2, CNF1, CANINTE, CANINTF, EFLG, TXB = 0x30, RXB = 0x60 };
enum { NORMAL = 0, SLEEP = 0x20, LOOPBACK = 0x40, LISTEN = 0x60, CONFIG = 0x80, MODE = 0xe0, ABAT = 0x10, OSM = 8 };
enum { ABTF = 0x40, MLOA = 0x20, TXERR = 0x10, TXREQ = 8 };
enum { ERRIF = 0x20, WAKIF = 0x40, MERRF = 0x80 };
enum { DO_RESET = 0xc0, READ = 3, WRITE = 2, MODIFY = 5, READ_STATUS = 0xa0, RX_STATUS = 0xb0 };
enum { STARTED = ATHRILL_DEVICE_BUS_STARTED, SENT, MISSED, CANCELLED, LOST };
enum { N1 = 1, N2 = 2 };

/* P: on a bus; without one; on the bus of an old runtime, which does not tell when a frame began */
enum { BUS, ALONE, OLD, CONFIG_COUNT };
static const uint64 rates[CONFIG_COUNT] = {1000000, 1000000, 12345678}, oscillators[CONFIG_COUNT] = {16000000, 16000000, 8000000};
static const char *const bad_nodes[] = {"slow", "fast", "no line"};

/* A frame. In a of FRAME_IN: the identifier, flags from bit 29, the length from bit 40, the first byte from bit 48. b: its start */
enum { EXTENDED = 1, REMOTE = 2, FD = 4, NO_DATA = 8 };
#define FRAME(id, flags, length, first) ((uint64)(id) | (uint64)(flags) << 32 | (uint64)(length) << 40 | (uint64)(first) << 48)
typedef struct {
	uint32 id, length;
	std_bool extended, remote, fd, no_data;
	uint8 data[64];
} Form;

static Form form_of(uint64 a)
{
	uint32 flags = (uint32)(a >> 32) & 15U;
	Form f = {.id = (uint32)a, .length = (uint32)(a >> 40) & 0x7fU, .extended = (flags & EXTENDED) != 0U, .remote = (flags & REMOTE) != 0U,
		.fd = (flags & FD) != 0U, .no_data = (flags & NO_DATA) != 0U};
	for (uint32 i = 0; i < f.length && i < 64U; i++) {
		f.data[i] = (uint8)((a >> 48) + i);
	}
	return f;
}

static uint64 submitted(uint64 *tag, uint64 from, uint64 clocks, const Form *f, std_bool once)
{
	uint64 data = 0;
	part_output('s', from);
	part_output('n', clocks);
	part_output('f', f->id | (uint64)((f->extended ? 1U : 0U) | (f->remote ? 2U : 0U) | (once ? 4U : 0U)) << 32 | (uint64)f->length << 40);
	for (uint32 i = 0; i < f->length && !f->remote; i++) {
		data |= (uint64)f->data[i] << (8U * i);
	}
	part_output('d', data);
	return (*tag)++;
}

/* The world around the model */

static const AthrillDeviceModelOps *const model = &athrill_device_mcp2515_model;

typedef struct {
	void *chip;
	unsigned config;
	int bad;			/* one of bad_nodes, and 1 */
	uint64 now, tag, start;
	const AthrillDeviceBusListenerOps *listener;
	AthrillDeviceResourceOps resources;
	AthrillDeviceNode node;
} World;

static uint64 time_now(void *context) { part_touch(); return ((World *)context)->now; }
static uint64 frequency(void *context) { return rates[((World *)context)->config]; }

static sint32 get_fixed_clock(void *context, uint32 index, uint64 *hz)
{
	const World *w = context;
	*hz = w->bad == 1 ? 999999U : w->bad == 2 ? 25000001U : oscillators[w->config];
	return index == 0U ? 0 : -1;
}

static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	line->value = 25;
	return ((World *)context)->bad != 3 && strcmp(name, "int-gpios") == 0 && index == 0U ? 0 : -1;
}

static sint32 gpio_drive(void *context, AthrillDeviceGpioLine line, std_bool high)
{
	(void)context;
	part_output(line.value == 25U ? 'g' : 'x', high);
	return 0;
}

static sint32 bus_connect(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *listener, void *instance)
{
	World *w = context;
	(void)instance;
	w->listener = listener;
	return kind == ATHRILL_DEVICE_BUS_CAN && w->config != ALONE;
}

static uint64 bus_submit(void *context, uint64 from, uint64 clocks, const AthrillDeviceBusFrame *frame)
{
	const AthrillDeviceBusCan *can = &frame->as.can;
	Form f = {.id = can->id, .extended = can->extended, .remote = can->remote, .length = can->remote ? can->length : frame->size};
	if (frame->size != 0U) {
		memcpy(f.data, frame->data, frame->size);
	}
	return submitted(&((World *)context)->tag, from, clocks, &f, can->single_shot);
}

static void bus_cancel(void *context, uint64 tag) { (void)context; part_output('c', tag); }
static void bus_set_state(void *context, uint32 state) { (void)context; part_output('u', state); }
static uint64 bus_frame_start(void *context) { part_touch(); return ((World *)context)->start; }
static void wake(void *context) { (void)context; part_wake(); }

static World *create_world(unsigned config, int bad)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target), .time_now = time_now,
		.time_frequency_hz = frequency
	};
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->bad = bad;
	w->resources = (AthrillDeviceResourceOps){
		.struct_size = config == OLD ? offsetof(AthrillDeviceResourceOps, bus_frame_start) : sizeof(w->resources),
		.get_fixed_clock = get_fixed_clock, .get_gpio = get_gpio, .gpio_drive = gpio_drive, .bus_connect = bus_connect,
		.bus_submit = bus_submit, .bus_cancel = bus_cancel, .bus_set_state = bus_set_state, .bus_frame_start = bus_frame_start, .request_tick = wake
	};
	w->node = (AthrillDeviceNode){ .path = "/can" };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	if (model->create(&create, &w->chip) != 0) {
		part_fail("cannot create the part");
	}
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = create_world(config, 0);
	AthrillDeviceConnectArgs connect = {&w->resources, w};
	(void)restoring;
	if (model->connect(w->chip, &connect) != 0 || model->reset(w->chip) != 0) {
		part_fail("cannot connect the part");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->chip);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->chip; }
static void carry(void *from, void *to) { ((World *)to)->tag = ((World *)from)->tag; }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	w->now = clock;
	switch (e->op) {
	case TICK: {
		AthrillDeviceTickResult result = {0};
		if (model->tick(w->chip, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_DEADLINE || !result.can_skip) {
			part_fail("a wrong tick");
		}
		return result.next_event_interval;
	}
	case SELECT:
		model->spi->set_chip_select(w->chip, e->a != 0U);
		return 0;
	case BYTE:
		return model->spi->exchange_byte(w->chip, (uint8)e->a);
	case FRAME_IN: {
		Form f = form_of(e->a);
		AthrillDeviceBusFrame frame = {.data = f.no_data ? NULL : f.data, .size = f.remote ? f.no_data : f.length};
		frame.as.can = (AthrillDeviceBusCan){.id = f.id, .extended = f.extended, .remote = f.remote, .fd = f.fd, .length = f.remote ? f.length : 0U};
		w->start = e->b;
		w->listener->received(w->chip, clock, &frame);
		return 0;
	}
	case REPLY:
		w->listener->send_event(w->chip, clock, e->a, (AthrillDeviceBusEventKind)e->b);
		return 0;
	default:
		return (uint64)(int64_t)model->reset(w->chip);
	}
}

/* F */

#define LINES(X) X(Z01) X(S01) X(S02) X(S03) X(S04) X(S05) X(S06) X(C01) X(C02) X(C03) X(C04) X(C05) X(C06) X(C07) X(C08) X(C09) X(C10) \
	X(Q01) X(Q02) X(Q03) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) X(W09) X(A01) X(A02) X(A03) X(M01) X(M02) X(M03) X(M04) \
	X(T01) X(T02) X(T03) X(T04) X(T05) X(T06) X(E01) X(E02) X(E03) X(E04) X(E05) X(E06) X(E07) X(E08) \
	X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) X(R07) X(R08) X(R09) X(D01) X(D02) X(D03) X(D04) X(I01) X(I02) X(I03)
PART_LINES(LINES);

typedef struct {
	unsigned config, known;
	uint64 now, tag;		/* tag: the bus's next number */
	uint8 r[128];
	std_bool high;
	uint8 command, at, mask, answer;
	unsigned count;			/* bytes of the instruction, up to 4 */
	int slot;			/* the transmit buffer under way, or -1 */
	uint64 booked, end, since;
	std_bool started, withdrawn, once, waking;
	std_bool give_up;		/* without N1: to be aborted if it fails */
	std_bool stray;			/* with N2: end is that of a frame that is gone */
} F;

static unsigned mode(const F *f) { return f->r[CANSTAT] & MODE; }
static std_bool hears(unsigned m) { return m == NORMAL || m == LISTEN; }
static std_bool on_bus(const F *f) { return f->slot >= 0 && f->config != ALONE && mode(f) == NORMAL; }
static uint8 *control(F *f, int n) { return &f->r[TXB + 16 * n]; }

static void line(F *f)
{
	static const uint8 order[] = {ERRIF, WAKIF, 4, 8, 16, 1, 2};
	uint8 now = f->r[CANINTF] & f->r[CANINTE], code = 0;
	L(I01);
	for (uint8 i = 7; i > 0U; i--) {
		code = now & order[i - 1U] ? i : code;
	}
	f->r[CANSTAT] = (uint8)(mode(f) | (unsigned)code << 1);
	if (f->high != (now == 0U)) {
		L(I02);
		f->high = now == 0U;
		part_output('g', f->high);
	}
}

static void count_errors(F *f)
{
	unsigned t = f->r[TEC], r = f->r[REC];
	uint8 now = (uint8)((f->r[EFLG] & 0xc0U) | (t >= 96U || r >= 96U ? 1U : 0U) | (r >= 96U ? 2U : 0U) | (t >= 96U ? 4U : 0U)
		| (r >= 128U ? 8U : 0U) | (t >= 128U ? 16U : 0U));
	L(I03);
	if (now != f->r[EFLG]) {
		f->r[EFLG] = now;
		f->r[CANINTF] |= ERRIF;
	}
}

static void go_to(F *f, unsigned next)
{
	L(M01);
	f->since = hears(next) && !hears(mode(f)) ? f->now : f->since;
	f->r[CANSTAT] = (uint8)next;
	if (next == CONFIG) {
		L(M02);
		f->r[TEC] = f->r[REC] = 0;
		f->r[EFLG] &= 0xc0U;
	}
	if (f->config != ALONE) {
		L(M03);
		part_output('u', next == NORMAL ? 3U : next == LISTEN || next == SLEEP ? 1U : 0U);
	}
}

static uint64 ceil_div(uint64 a, uint64 b) { return a / b + (a % b != 0U); }

static uint32 bit_rate(const F *f)
{
	unsigned c2 = f->r[CNF2], ps1 = (c2 >> 3 & 7U) + 1U, ps2 = c2 & 0x80U ? (f->r[CNF3] & 7U) + 1U : ps1 > 2U ? ps1 : 2U;
	unsigned quanta = 1U + (c2 & 7U) + 1U + ps1 + ps2;
	return (uint32)(oscillators[f->config] / (2U * ((f->r[CNF1] & 63U) + 1U) * quanta));
}

static Form in_buffer(const F *f, int n)
{
	const uint8 *b = &f->r[TXB + 16 * n];
	Form m = {.id = (uint32)b[1] << 3 | b[2] >> 5, .extended = (b[2] & 8U) != 0U, .remote = (b[5] & 0x40U) != 0U, .length = b[5] & 15U};
	m.length = m.length > 8U ? 8U : m.length;
	if (m.extended) {
		m.id = m.id << 18 | (b[2] & 3U) << 16 | (uint32)b[3] << 8 | b[4];
	}
	if (!m.remote) {
		memcpy(m.data, b + 6, m.length);
	}
	return m;
}

/* What is asked for begins, if nothing is under way */
static void go(F *f)
{
	int n = -1;
	unsigned wanted = f->r[CANCTRL] & MODE;
	if (f->slot >= 0 || f->waking) {
		L(T01);
		return;
	}
	for (int i = 0; i < 3; i++) {
		if ((*control(f, i) & TXREQ) && (n < 0 || (*control(f, i) & 3U) >= (*control(f, n) & 3U))) {
			n = i;
		}
	}
	if ((n < 0 || (mode(f) != NORMAL && mode(f) != LOOPBACK)) && wanted != mode(f)) {
		L(T02);
		go_to(f, wanted);
	}
	if (n < 0 || (mode(f) != NORMAL && mode(f) != LOOPBACK)) {
		L(T03);
		return;
	}
	L(T04);
	Form m = in_buffer(f, n);
	AthrillDeviceBusFrame frame = {.data = m.data, .size = m.remote ? 0U : m.length};
	frame.as.can = (AthrillDeviceBusCan){.id = m.id, .extended = m.extended, .remote = m.remote, .length = m.remote ? m.length : 0U};
	uint64 clocks = ceil_div(athrill_can_frame_ns(&frame, bit_rate(f), 0) * rates[f->config], 1000000000U);
	f->slot = n;
	f->once = (f->r[CANCTRL] & OSM) != 0U;
	f->give_up = FALSE;
	if (mode(f) == NORMAL && f->config != ALONE) {
		L(T05);
		f->booked = submitted(&f->tag, f->now, clocks, &m, f->once);
	} else {
		L(T06);
		f->started = TRUE;
		f->end = f->now + clocks;
	}
}

static void result(F *f, uint64 kind)
{
	uint8 *c = control(f, f->slot);
	if (kind == STARTED) {
		L(E01);
		f->started = TRUE;
		return;
	}
	if (kind == LOST) {
		L(E02);
		*c |= MLOA;
		if (!f->once) {
			return;
		}
		*c &= (uint8)~TXREQ;
	} else if (kind == SENT) {
		L(E03);
		*c &= 3U;
		f->r[CANINTF] |= (uint8)(4U << f->slot);
		f->r[TEC] -= f->r[TEC] != 0U;
	} else if (kind == MISSED) {
		L(E04);
		*c |= TXERR;
		f->r[CANINTF] |= MERRF;
		f->r[TEC] += f->r[TEC] < 128U ? 8U : 0U;
		if (f->once || f->withdrawn) {
			L(E05);
			*c &= (uint8)~TXREQ;
		}
		if (f->give_up && !(f->known & N1)) {
			L(E08);
			*c = (uint8)((*c & ~TXREQ) | ABTF);
		}
	} else if (kind == CANCELLED) {
		L(E06);
		*c = (uint8)((*c & ~TXREQ) | ABTF);
	}
	L(E07);
	f->slot = -1;
	f->started = f->withdrawn = f->give_up = FALSE;
	count_errors(f);
	go(f);
	line(f);
}

static void give_up(F *f, int n)
{
	uint8 *c = control(f, n);
	if (!(*c & TXREQ)) {
		return;
	}
	if (f->slot != n) {
		L(A01);
		*c = (uint8)((*c & ~TXREQ) | ABTF);
	} else if (!f->started && !f->withdrawn) {
		L(A02);
		f->withdrawn = TRUE;
		part_output('c', f->booked);
	} else {
		L(A03);
		f->give_up = TRUE;
	}
}

static void ask(F *f, int n)
{
	L(W07);
	if (!(*control(f, n) & TXREQ) && !(f->r[CANCTRL] & ABAT)) {
		*control(f, n) = (*control(f, n) & 3U) | TXREQ;
	}
}

static unsigned mirrored(unsigned at) { return (at & 15U) >= 14U ? at & 15U : at; }

static uint8 register_value(const F *f, unsigned at)
{
	if (mode(f) != CONFIG && at < 0x28U && (at & 15U) < 12U) {
		L(Q02);
		return 0;
	}
	L(Q01);
	return f->r[mirrored(at)];
}

/* The bits of a register that can be written now, but for those that do something */
static uint8 writable(F *f, unsigned at)
{
	unsigned low = at & 15U;
	std_bool config = mode(f) == CONFIG;
	if (at < 0x28U && low < 12U) {
		return !config ? 0U : (at & 3U) == 1U ? 0xebU : 0xffU;
	}
	if (at >= TXB && at < RXB && low >= 1U && low < 14U) {
		return *control(f, (int)(at >> 4) - 3) & TXREQ ? 0U : low == 2U ? 0xebU : low == 5U ? 0x4fU : 0xffU;
	}
	switch (at) {
	case BFPCTRL: return 0x3f;
	case TXRTSCTRL: return config ? 7 : 0;
	case CNF1:
	case CNF2: return config ? 0xff : 0;
	case CNF3: return config ? 0xc7 : 0;
	case CANINTE:
	case CANINTF: return 0xff;
	case EFLG: return 0xc0;
	case RXB:
	case RXB + 16: return 0x60;
	default: return 0;
	}
}

static void write_register(F *f, unsigned at, uint8 value)
{
	at = mirrored(at);
	if (at == CANCTRL) {
		if ((value & MODE) > CONFIG) {
			L(W02);
			return;
		}
		L(W01);
		f->r[CANCTRL] = value;
		for (int n = 0; n < 3 && (value & ABAT); n++) {
			L(W03);
			give_up(f, n);
		}
		return;
	}
	if (at == TXB || at == TXB + 16 || at == TXB + 32) {
		int n = (int)(at >> 4) - 3;
		L(W04);
		*control(f, n) = (uint8)((*control(f, n) & ~3U) | (value & 3U));
		if (value & TXREQ) {
			ask(f, n);
		} else {
			L(W05);
			give_up(f, n);
		}
		return;
	}
	L(W06);
	uint8 bits = writable(f, at);
	f->r[at] = (uint8)((f->r[at] & ~bits) | (value & bits));
	if (at == RXB) {
		L(W08);
		f->r[at] = (uint8)((f->r[at] & ~6U) | (value & 4U ? 6U : 0U));
	}
}

static std_bool one_bit(unsigned at)
{
	at = mirrored(at);
	return at == BFPCTRL || at == TXRTSCTRL || at == CANCTRL || (at >= CNF3 && at <= EFLG) || (at >= TXB && (at & 15U) == 0U);
}

static uint8 status(F *f)
{
	unsigned flags = f->r[CANINTF], value = flags & 3U;
	L(C03);
	for (int n = 0; n < 3; n++) {
		value |= (*control(f, n) & TXREQ ? 4U : 0U) << (2 * n) | (flags >> (2 + n) & 1U) << (3 + 2 * n);
	}
	return (uint8)value;
}

static uint8 receive_status(const F *f)
{
	unsigned which = f->r[CANINTF] & 3U, first = which & 1U;
	const uint8 *b = &f->r[first ? RXB : RXB + 16];
	unsigned filter = b[0] & (first ? 1U : 7U);
	L(C04);
	if (which == 0U) {
		return 0;
	}
	filter += which == 2U && filter < 2U ? 6U : 0U;
	return (uint8)(which << 6 | (b[2] & 8U ? 0x10U : 0U) | (b[0] & 8U) | filter);
}

static uint8 byte(F *f, uint8 value)
{
	unsigned before = f->count;
	if (before == 0U) {
		L(C01);
		f->count = 1;
		f->command = value;
		if (value == READ_STATUS) {
			f->answer = status(f);
		} else if (value == RX_STATUS) {
			f->answer = receive_status(f);
		} else if ((value & 0xf9U) == 0x90U) {
			L(C05);
			f->at = (uint8)(RXB + (value & 4U ? 0x11U : 1U) + (value & 2U ? 5U : 0U));
		} else if (value >= 0x40U && value <= 0x45U) {
			L(C06);
			f->at = (uint8)(TXB + 1U + 16U * (value >> 1 & 3U) + (value & 1U ? 5U : 0U));
		} else if ((value & 0xf8U) == 0x80U) {
			L(C07);
			for (int n = 0; n < 3; n++) {
				if (value >> n & 1U) {
					ask(f, n);
				}
			}
		} else if (value != READ && value != WRITE && value != MODIFY && value != DO_RESET) {
			L(C02);
			f->command = 0;
		}
		return 0;
	}
	if (f->command == 0U) {
		return 0xff;
	}
	if (f->command == READ_STATUS || f->command == RX_STATUS) {
		L(C08);
		return f->answer;
	}
	if (before == 1U && (f->command == READ || f->command == WRITE || f->command == MODIFY)) {
		L(C09);
		f->at = value & 0x7fU;
		f->count = 2;
		return 0;
	}
	if (f->command == MODIFY) {
		L(C10);
		if (before == 2U) {
			f->mask = one_bit(f->at) ? value : 0xffU;
			f->count = 3;
		} else if (before == 3U) {
			L(W09);
			write_register(f, f->at, (uint8)((register_value(f, f->at) & ~f->mask) | (value & f->mask)));
			f->count = 4;
		}
		return 0;
	}
	if (f->command == READ || (f->command & 0xf0U) == 0x90U) {
		uint8 answer = register_value(f, f->at);
		L(Q03);
		f->at = (f->at + 1U) & 0x7fU;
		return answer;
	}
	if (f->command == WRITE || (f->command & 0xf0U) == 0x40U) {
		write_register(f, f->at, value);
		f->at = (f->at + 1U) & 0x7fU;
	}
	return 0;
}

static void reset(F *f)
{
	L(Z01);
	memset(f->r, 0, sizeof(f->r));
	f->slot = -1;
	f->started = f->withdrawn = f->waking = f->give_up = FALSE;
	f->end = PART_NO_CLOCK;
	f->stray = FALSE;
	f->count = 0;
	f->high = FALSE;
	f->r[CANCTRL] = CONFIG | 7;
	f->r[TXRTSCTRL] = 0x38;
	go_to(f, CONFIG);
	line(f);
}

static void wake_up(F *f)
{
	if (!f->waking && (f->r[CANINTE] & WAKIF)) {
		L(M04);
		f->r[CANINTF] |= WAKIF;
		f->waking = TRUE;
		f->end = f->now + ceil_div(128U * rates[f->config], oscillators[f->config]);
		line(f);
	}
}

static void deselected(F *f)
{
	unsigned count = f->count;
	f->count = 0;
	if (count == 0U) {
		L(S01);
		return;
	}
	if (f->command == DO_RESET) {
		L(S02);
		if (f->slot >= 0 && f->config != ALONE && mode(f) == NORMAL) {
			L(S03);
			part_output('c', f->booked);
		}
		reset(f);
		return;
	}
	if ((f->command & 0xf9U) == 0x90U) {
		L(S04);
		f->r[CANINTF] &= f->command & 4U ? 0xfdU : 0xfeU;
	}
	if (mode(f) == SLEEP && (f->r[CANINTF] & WAKIF)) {
		L(S05);
		wake_up(f);
	}
	L(S06);
	go(f);
	line(f);
}

/* The filter that lets it through, or -1 */
static int filter(const F *f, unsigned buffer, const uint8 *id)
{
	static const uint8 at[6] = {0, 4, 8, 0x10, 0x14, 0x18};
	int from = buffer ? 2 : 0, to = buffer ? 6 : 2;
	if ((f->r[RXB + 16U * buffer] & 0x60U) == 0x60U) {
		L(R06);
		return from;
	}
	for (int n = from; n < to; n++) {
		uint32 wrong = 0;
		for (unsigned i = 0; i < 4U; i++) {
			wrong |= (uint32)((f->r[at[n] + i] ^ id[i]) & f->r[0x20U + 4U * buffer + i]);
		}
		if (wrong == 0U) {
			L(R05);
			return n;
		}
	}
	return -1;
}

static void take(F *f, const Form *m)
{
	uint32 base = m->extended ? m->id >> 18 : m->id;
	std_bool bytes = !m->remote;
	uint8 id[4] = {(uint8)(base >> 3), (uint8)(base << 5), bytes && m->length > 0U ? m->data[0] : 0U, bytes && m->length > 1U ? m->data[1] : 0U};
	unsigned buffer = 0;
	if (m->length > 8U || m->id > (m->extended ? 0x1fffffffU : 0x7ffU) || (m->no_data && (m->remote || m->length != 0U))) {
		L(R04);
		return;
	}
	if (m->extended) {
		id[1] |= (uint8)(8U | (m->id >> 16 & 3U));
		id[2] = (uint8)(m->id >> 8);
		id[3] = (uint8)m->id;
	}
	int hit = filter(f, 0, id);
	if (hit < 0) {
		buffer = 1;
		hit = filter(f, 1, id);
	} else if ((f->r[CANINTF] & 1U) && (f->r[RXB] & 4U)) {
		L(R07);
		buffer = 1;
	}
	if (hit < 0) {
		return;
	}
	if (f->r[CANINTF] & (1U << buffer)) {
		L(R08);
		f->r[EFLG] |= (uint8)(0x40U << buffer);
		f->r[CANINTF] |= ERRIF;
	} else {
		uint8 *b = &f->r[RXB + 16U * buffer];
		L(R09);
		b[0] = (uint8)((b[0] & (buffer ? 0x60U : 0x66U)) | (m->remote ? 8U : 0U) | (unsigned)hit);
		b[1] = id[0];
		b[2] = (uint8)(id[1] | (m->remote && !m->extended ? 0x10U : 0U));
		b[3] = m->extended ? id[2] : 0U;
		b[4] = m->extended ? id[3] : 0U;
		b[5] = (uint8)(m->length | (m->remote && m->extended ? 0x40U : 0U));
		if (!m->remote) {
			memcpy(b + 6, m->data, m->length);
		}
		f->r[CANINTF] |= (uint8)(1U << buffer);
	}
	line(f);
}

static void arrives(F *f, const Form *m, uint64 began)
{
	if (mode(f) == SLEEP) {
		L(R01);
		wake_up(f);
		return;
	}
	if (!hears(mode(f)) || (f->config != OLD && began < f->since)) {
		return;
	}
	if (m->fd) {
		L(R02);
		f->r[REC] += mode(f) == NORMAL && f->r[REC] < 255U ? 1U : 0U;
		f->r[CANINTF] |= MERRF;
		count_errors(f);
		line(f);
		return;
	}
	if (f->r[REC] != 0U) {
		L(R03);
		f->r[REC] = f->r[REC] >= 128U ? 127U : (uint8)(f->r[REC] - 1U);
		count_errors(f);
		line(f);
	}
	take(f, m);
}

static uint64 tick(F *f)
{
	if (f->now >= f->end && f->end != PART_NO_CLOCK) {
		f->end = PART_NO_CLOCK;
		if (f->waking) {
			L(D01);
			f->waking = FALSE;
			f->r[CANCTRL] = (uint8)((f->r[CANCTRL] & ~MODE) | LISTEN);
			go_to(f, LISTEN);
			line(f);
		} else if (f->stray) {
			f->stray = FALSE;
		} else if (mode(f) == LOOPBACK) {
			Form m = in_buffer(f, f->slot);
			L(D02);
			take(f, &m);
			result(f, SENT);
		} else {
			L(D03);
			result(f, MISSED);
		}
	}
	L(D04);
	return f->end == PART_NO_CLOCK ? UINT64_MAX : f->end - f->now;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	reset(f);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	f->now = clock;
	f->known = known;
	switch (e->op) {
	case TICK:
		return tick(f);
	case SELECT:
		if (e->a != 0U) {
			f->count = 0;
		} else {
			deselected(f);
		}
		return 0;
	case BYTE:
		return byte(f, (uint8)e->a);
	case FRAME_IN: {
		Form m = form_of(e->a);
		arrives(f, &m, e->b);
		return 0;
	}
	case REPLY:
		if (f->slot >= 0 && f->booked == e->a && (on_bus(f) || (known & N2))) {
			f->stray = !on_bus(f) && e->b != STARTED && (e->b != LOST || f->once);
			result(f, e->b);
		}
		return 0;
	default:
		reset(f);
		return 0;
	}
}

static void maybe(PartX *to, const char *name, std_bool meant, uint64 value)
{
	if (meant) {
		part_x(to, name, value);
	} else {
		part_x_any(to, name);
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	std_bool plain = f->command == READ || f->command == WRITE || f->command == MODIFY;
	std_bool quick = (f->command & 0xf9U) == 0x90U || (f->command >= 0x40U && f->command <= 0x45U);
	part_x(to, "high", f->high);
	part_x_bytes(to, "reg", f->r, sizeof(f->r));
	maybe(to, "command", f->count != 0U, f->command);
	part_x(to, "phase", f->count);
	maybe(to, "address", f->count != 0U && (quick || (plain && f->count > 1U)), f->at);
	maybe(to, "mask", f->count == 3U, f->mask);
	maybe(to, "status", f->count != 0U && (f->command == READ_STATUS || f->command == RX_STATUS), f->answer);
	part_x(to, "active", (uint32)f->slot);
	maybe(to, "request", on_bus(f), f->booked);
	part_x(to, "deadline", f->end);
	maybe(to, "listening_since", hears(mode(f)), f->since);
	part_x(to, "started", f->started);
	part_x(to, "cancelling", f->withdrawn);
	maybe(to, "single_shot", f->slot >= 0, f->once);
	part_x(to, "waking", f->waking);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	F f = *(const F *)context;
#define V(name) part_value(saved, name)
	int slot = (int)(uint32)V("active");
	uint64 end = V("deadline");
	(void)clock;
	PART_CHECK(V("phase") != 0U || V("high") == ((f.r[CANINTF] & f.r[CANINTE]) == 0U), "C01");
	PART_CHECK(slot >= -1 && slot <= 2 && (slot < 0 || (*control(&f, slot) & TXREQ)), "C02");
	PART_CHECK(slot >= 0 || (V("started") == 0U && V("cancelling") == 0U), "C03");
	PART_CHECK(slot < 0 || (mode(&f) == NORMAL && f.config != ALONE) == (end == PART_NO_CLOCK), "C04");
	PART_CHECK(end == PART_NO_CLOCK || slot >= 0 || V("waking") != 0U || f.stray, "C05");
	PART_CHECK(V("waking") == 0U || (slot < 0 && mode(&f) == SLEEP && end != PART_NO_CLOCK), "C06");
	PART_CHECK(V("phase") <= 4U, "C07");
#undef V
}

static uint64 due(const void *context)
{
	const F *f = context;
	return f->end != PART_NO_CLOCK && f->end < f->now ? f->now : f->end;
}

static uint64 some_frame(PartRandom *random)
{
	static const uint32 ids[] = {0x123, 0x123, 0x124, 0, 0x7ff, 0x48d0304, 0x800, 0x20000000}, lengths[] = {0, 1, 2, 8, 8, 9};
	uint32 id = PART_PICK(random, ids), flags = (id > 0x7ffU ? EXTENDED : 0U) | (part_random(random, 5) ? 0U : REMOTE) | (part_random(random, 9) ? 0U : FD);
	return FRAME(part_random(random, 20) ? id : 0x800U, flags | (part_random(random, 30) ? 0U : NO_DATA), PART_PICK(random, lengths), part_random(random, 5));
}

/* A whole instruction is more probable than its parts are: what comes next follows from the state */
static PartEvent event(PartRandom *random, const void *context)
{
	static const uint8 commands[] = {READ, WRITE, WRITE, WRITE, MODIFY, MODIFY, READ_STATUS, RX_STATUS, 0x40, 0x42, 0x44, 0x41, 0x81, 0x82, 0x84,
		0x87, 0x81, 0x90, 0x92, 0x94, 0x96, 0x90, 0x94, 0x91, 0};
	static const uint8 places[] = {CANCTRL, CANCTRL, CANCTRL, CANCTRL, CNF3, CNF2, CNF1, CANINTE, CANINTE, CANINTF, CANINTF, EFLG, TXB, TXB + 16, TXB + 32,
		TXB, RXB, RXB + 16, RXB + 16, RXB, BFPCTRL, TXRTSCTRL, TEC, REC, CANSTAT, 0, 4, 0x20, 0x24, 0x7f};
	static const uint8 modes[] = {NORMAL, NORMAL, NORMAL, LOOPBACK, LISTEN, SLEEP, CONFIG, NORMAL | OSM, NORMAL | ABAT, LOOPBACK | ABAT, 0xe0};
	static const uint8 bytes[] = {0, 0, 0xff, 8, 0x0b, 0x24, 0x60, 0x64, 0x68, 0x43, 3, 0x80, 1};
	const F *f = context;
	uint32 what = part_random(random, 100);
	if (what < 1U) {
		return (PartEvent){part_random(random, 3) ? TICK : RESET, 0, 0};
	}
	if (what < 9U) {
		return (PartEvent){FRAME_IN, some_frame(random), part_random(random, 5) ? f->now : part_random(random, 2) ? f->since : f->since - (f->since != 0U)};
	}
	if (what < 25U && on_bus(f)) {
		uint32 kind = part_random(random, 9);
		uint64 tag = part_random(random, 12) ? f->booked : part_random(random, 9);
		if (f->withdrawn && kind < 5U) {
			return (PartEvent){REPLY, tag, CANCELLED};
		}
		if (!f->started) {
			return (PartEvent){REPLY, tag, kind < 6U ? STARTED : LOST};
		}
		return (PartEvent){REPLY, tag, kind < 5U ? SENT : MISSED};
	}
	if (f->count == 0U) {
		return part_random(random, 12) ? (PartEvent){BYTE, part_random(random, 150) ? PART_PICK(random, commands) : DO_RESET, 0}
			: (PartEvent){SELECT, part_random(random, 2), 0};
	}
	if (what > 60U && (f->count != 1U || f->command > 5U)) {
		return (PartEvent){SELECT, part_random(random, 20) == 0U, 0};
	}
	if (f->count == 1U && f->command <= 5U) {
		return (PartEvent){BYTE, PART_PICK(random, places), 0};
	}
	if (f->command == MODIFY && f->count == 2U) {
		return (PartEvent){BYTE, part_random(random, 2) ? 0xffU : PART_PICK(random, bytes), 0};
	}
	return (PartEvent){BYTE, f->at == CANCTRL ? PART_PICK(random, modes) : part_random(random, 4) ? PART_PICK(random, bytes) : part_random(random, 256), 0};
}

/* What is said for F01 to F17 in the document. 500 kbit/s with 16 MHz: CNF 1, 0xb5, 0. The frame 0x123 with 3 bytes then lasts 150 clocks of 1 MHz. */
#define ON {0, {SELECT, 1, 0}, 0, ""}
#define OFF(outputs) {0, {SELECT, 0, 0}, 0, outputs}
#define B(value, answer) {0, {BYTE, value, 0}, answer, ""}
#define SHORT(command, outputs) ON, B(command, 0), OFF(outputs)
#define W(at, value, outputs) ON, B(WRITE, 0), B(at, 0), B(value, 0), OFF(outputs)
#define R(at, value) ON, B(READ, 0), B(at, 0), B(0, value), OFF("")
#define BITS(at, mask, value, outputs) ON, B(MODIFY, 0), B(at, 0), B(mask, 0), B(value, 0), OFF(outputs)
/* The last byte does something */
#define NOW(value, outputs) {0, {BYTE, value, 0}, 0, outputs}
#define ST(value) ON, B(READ_STATUS, 0), B(0, value), OFF("")
#define RS(value) ON, B(RX_STATUS, 0), B(0, value), OFF("")
#define T(wait, answer, outputs) {wait, {TICK, 0, 0}, (uint64)(answer), outputs}
#define IN(id, flags, length, first, outputs) {0, {FRAME_IN, FRAME(id, flags, length, first), UINT64_MAX}, 0, outputs}
#define ANSWER(tag, kind, outputs) {0, {REPLY, tag, kind}, 0, outputs}
#define TIMING ON, B(WRITE, 0), B(CNF3, 0), B(1, 0), B(0xb5, 0), B(0, 0), OFF("")
#define LOAD(command, first) ON, B(command, 0), B(first, 0), B(0x60, 0), B(0, 0), B(0, 0), B(3, 0), B(1, 0), B(2, 0), B(3, 0), OFF("")
#define SENT_FRAME "n150 f3298534883619 d197121"	/* 0x123 with 1, 2, 3 */

static const PartStep f01[] = {
	R(CANCTRL, 0x87), R(CANSTAT, 0x80), R(TXRTSCTRL, 0x38), R(0x7e, 0x80), R(0x3f, 0x87), R(0, 0), T(0, -1, ""), ST(0), RS(0),
	{0, {RESET, 0, 0}, 0, "u0 g1"}
};
static const PartStep f02[] = {	/* what can be written, and where */
	W(BFPCTRL, 0xff, ""), R(BFPCTRL, 0x3f), W(TXRTSCTRL, 0xff, ""), R(TXRTSCTRL, 0x3f), W(CNF3, 0xff, ""), R(CNF3, 0xc7), W(0x01, 0xff, ""), R(0x01, 0xeb),
	W(0x02, 0xff, ""), R(0x02, 0xff), W(EFLG, 0xff, ""), R(EFLG, 0xc0), W(TEC, 9, ""), R(TEC, 0), W(RXB, 0xff, ""), R(RXB, 0x66), W(RXB, 0, ""), R(RXB, 0),
	W(RXB + 16, 0xff, ""), R(RXB + 16, 0x60), W(RXB + 1, 9, ""), R(RXB + 1, 0), W(0x32, 0xff, ""), R(0x32, 0xeb), W(0x35, 0xff, ""), R(0x35, 0x4f),
	W(0x3d, 0xa5, ""), R(0x3d, 0xa5), W(CANSTAT, 0, ""), R(CANSTAT, 0x80), W(CANCTRL, 0xa0, ""), R(CANCTRL, 0x87), W(0x1f, LISTEN, "u1"),
	R(CANSTAT, LISTEN), R(0x01, 0), W(0x01, 0, ""), W(CNF3, 0, ""), R(CNF3, 0xc7), W(TXRTSCTRL, 0, ""), R(TXRTSCTRL, 0x3f), W(CANCTRL, CONFIG, "u0"),
	R(0x01, 0xeb)
};
static const PartStep f03[] = {	/* the instructions */
	ON, B(WRITE, 0), B(0x7f, 0), B(CONFIG, 0), B(0x55, 0), OFF(""), R(0, 0x55), ON, B(READ, 0), B(0, 0), B(0, 0x55), B(0, 0), OFF(""),
	BITS(CNF2, 0x0f, 0xff, ""), R(CNF2, 0x0f), BITS(CNF2, 0x01, 0, ""), R(CNF2, 0x0e), BITS(0, 1, 0, ""), R(0, 0),
	ON, B(MODIFY, 0), B(CNF2, 0), B(0xff, 0), B(1, 0), B(2, 0), OFF(""), R(CNF2, 1), ON, B(0x55, 0), B(3, 0xff), B(0, 0xff), OFF(""),
	LOAD(0x40, 0x24), ON, B(0x43, 0), B(9, 0), B(8, 0), OFF(""), R(0x31, 0x24), R(0x35, 3), R(0x46, 9), R(0x47, 8), OFF(""),
	ON, B(DO_RESET, 0), B(1, 0), OFF("u0 g1"), R(0x31, 0)
};
static const PartStep f04[] = {	/* sent on the bus, with its interrupt */
	TIMING, W(CANINTE, 4, ""), LOAD(0x40, 0x24), W(CANCTRL, 0, "u3"), SHORT(0x81, "s0 " SENT_FRAME), ST(4), W(0x31, 0, ""), R(0x31, 0x24),
	ANSWER(5, SENT, ""), ANSWER(0, STARTED, ""), ANSWER(0, SENT, "g0"), ST(8), R(CANSTAT, 6), BITS(CANINTF, 4, 0, "g1"), R(CANSTAT, 0), ANSWER(0, SENT, "")
};
static const PartStep f05[] = {	/* three wait: the highest priority, then the highest number. A frame that lost goes on waiting */
	TIMING, LOAD(0x40, 0x24), LOAD(0x42, 0x45), LOAD(0x44, 0x66), W(0x30, 2, ""), W(0x40, 3, ""), W(0x50, 3, ""), W(CANCTRL, 0, "u3"),
	SHORT(0x87, "s0 n150 f3298534884147 d197121"), ANSWER(0, LOST, ""), R(0x50, 0x2b), ANSWER(0, SENT, "s0 n150 f3298534883883 d197121"),
	R(0x50, 3), ANSWER(1, SENT, "s0 " SENT_FRAME), W(CANCTRL, LISTEN, ""), R(CANSTAT, 0), ANSWER(2, SENT, "u1"), R(CANSTAT, LISTEN)
};
static const PartStep f06[] = {	/* nobody answers: again, or once only */
	TIMING, W(CANCTRL, 0, "u3"), LOAD(0x40, 0x24), SHORT(0x81, "s0 " SENT_FRAME), ANSWER(0, MISSED, "s0 " SENT_FRAME), R(TEC, 8), R(0x30, 0x18),
	R(CANINTF, 0x80), ANSWER(1, SENT, ""), R(TEC, 7), R(0x30, 0), W(CANCTRL, OSM, ""), SHORT(0x81, "s0 n150 f3315714752803 d197121"),
	ANSWER(2, MISSED, ""), R(0x30, 0x10), SHORT(0x81, "s0 n150 f3315714752803 d197121"), ANSWER(3, LOST, ""), R(0x30, 0x20)
};
static const PartStep f07[] = {	/* aborted: one that waits, one that is booked, one on the line */
	TIMING, W(CANCTRL, 0, "u3"), LOAD(0x40, 0x24), LOAD(0x42, 0x24), W(0x30, 1, ""), SHORT(0x83, "s0 " SENT_FRAME), BITS(0x40, 8, 0, ""), R(0x40, 0x40),
	ON, B(MODIFY, 0), B(0x30, 0), B(8, 0), NOW(0, "c0"), OFF(""), R(0x30, 9), BITS(0x30, 8, 0, ""), ANSWER(0, CANCELLED, ""), R(0x30, 0x41), SHORT(0x81, "s0 " SENT_FRAME),
	ON, B(WRITE, 0), B(CANCTRL, 0), NOW(ABAT, "c1"), OFF(""), ANSWER(1, MISSED, ""), R(0x30, 0x11), SHORT(0x82, ""), R(0x40, 0x40)
};
static const PartStep f08[] = {	/* without a bus */
	TIMING, W(CANCTRL, 0, ""), LOAD(0x40, 0x24), SHORT(0x81, ""), T(0, 150, ""), T(149, 1, ""), T(1, 150, ""), R(TEC, 8), SHORT(DO_RESET, "g1"),
	T(0, -1, "")
};
static const PartStep f09[] = {	/* to itself */
	TIMING, W(CANINTE, 5, ""), W(CANCTRL, LOOPBACK, "u0"), LOAD(0x40, 0x24), SHORT(0x81, ""), T(150, -1, "g0"), ST(9), R(CANSTAT, 0x46), RS(0x40),
	ON, B(0x90, 0), B(0, 0x24), B(0, 0x60), B(0, 0), B(0, 0), B(0, 3), B(0, 1), OFF(""), ST(8), R(CANSTAT, 0x46), W(CANINTF, 0, "g1")
};
#define FILTERS W(0x20, 0xff, ""), W(0x21, 0xe8, ""), W(0x22, 0xff, ""), W(0x24, 0xff, ""), W(0x25, 0xe8, ""), W(4, 0x24, ""), W(5, 0x60, ""), \
	W(6, 0x22, ""), W(8, 0x24, ""), W(9, 0x68, "")
static const PartStep f10[] = {	/* 0x123 with the first byte 0x22 goes through filter 1, extended ones through filter 2 */
	FILTERS, W(RXB, 4, ""), W(CANCTRL, LISTEN, "u1"), IN(0x123, 0, 2, 0, ""), RS(0), IN(0x123, 0, 2, 0x22, ""), RS(0x41), R(RXB, 7), IN(0x123, 0, 2, 0x22, ""),
	R(RXB + 16, 1), RS(0xc1), IN(0x123, 0, 2, 0x22, ""), R(EFLG, 0x80), R(CANINTF, 0x23), SHORT(0x92, ""), RS(0x87), SHORT(0x96, ""), RS(0),
	IN(0x123 << 18, EXTENDED | REMOTE, 8, 0, ""), RS(0x9a), R(RXB + 21, 0x48), SHORT(0x94, ""), W(RXB, 0x60, ""), IN(0x7ff, REMOTE, 2, 0, ""), RS(0x48),
	R(RXB + 2, 0xf0), IN(0x7ff, 0, 0, 0, ""), R(EFLG, 0xc0)
};
static const PartStep f11[] = {	/* bad frames, and one that began too early */
	W(CANCTRL, LISTEN, "u1"), IN(0x800, 0, 1, 0, ""), IN(0x20000000, EXTENDED, 1, 0, ""), IN(1, 0, 9, 0, ""), IN(1, NO_DATA, 1, 0, ""), IN(1, REMOTE | NO_DATA, 1, 0, ""),
	RS(0), {0, {RESET, 0, 0}, 0, "u0 g1"}, IN(1, 0, 1, 0, ""), RS(0), {10, {SELECT, 1, 0}, 0, ""}, B(WRITE, 0), B(CANCTRL, 0), B(LISTEN, 0), OFF("u1"),
	{0, {FRAME_IN, FRAME(1, 0, 1, 0), 9}, 0, ""}, RS(0), {0, {FRAME_IN, FRAME(1, 0, 1, 0), 10}, 0, ""}, RS(0x40)
};
static const PartStep f12[] = {	/* CAN FD is an error, and only a normal chip counts it */
	W(CANINTE, 0x80, ""), W(CANCTRL, LISTEN, "u1"), IN(1, FD, 1, 0, "g0"), R(REC, 0), W(CANINTF, 0, "g1"), W(CANCTRL, 0, "u3"), IN(1, FD, 1, 0, "g0"),
	IN(1, FD, 1, 0, ""), R(REC, 2), IN(1, 0, 1, 0, ""), R(REC, 1), RS(0x40), W(CANCTRL, CONFIG, "u0"), R(REC, 0)
};
static const PartStep f13[] = {	/* asleep, and woken by a frame or by hand */
	W(CANINTE, WAKIF, ""), W(CANCTRL, SLEEP, "u1"), IN(1, 0, 1, 0, "g0"), T(0, 8, ""), IN(1, 0, 1, 0, ""), T(7, 1, ""), T(1, -1, "u1"), R(CANCTRL, LISTEN),
	R(CANSTAT, 0x64), RS(0), W(CANINTF, 0, "g1"), W(CANCTRL, SLEEP, "u1"), W(CANINTF, WAKIF, "g0"), T(8, -1, "u1"), W(CANINTE, 0, "g1"), W(CANCTRL, SLEEP, "u1"),
	IN(1, 0, 1, 0, ""), T(0, -1, "")
};
static const PartStep f15[] = {	/* aborted on the line: sent, or not tried again */
	TIMING, W(CANCTRL, 0, "u3"), LOAD(0x40, 0x24), SHORT(0x81, "s0 " SENT_FRAME), ANSWER(0, STARTED, ""), W(CANCTRL, ABAT, ""), R(0x30, 8), ANSWER(0, SENT, ""),
	R(0x30, 0), W(CANCTRL, 0, ""), SHORT(0x81, "s0 " SENT_FRAME), ANSWER(1, STARTED, ""), W(CANCTRL, ABAT, ""), ANSWER(1, MISSED, ""), R(0x30, 0x50)
};
static const PartStep f16[] = {	/* a reset by SPI while a frame is booked, and what comes after it */
	TIMING, W(CANCTRL, 0, "u3"), LOAD(0x40, 0x24), SHORT(0x81, "s0 " SENT_FRAME), SHORT(DO_RESET, "c0 u0 g1"), ANSWER(0, CANCELLED, ""), R(0x30, 0)
};
static const PartStep f18[] = {	/* the answer to a frame from before a reset */
	TIMING, W(CANCTRL, 0, "u3"), LOAD(0x40, 0x24), SHORT(0x81, "s0 " SENT_FRAME), ANSWER(0, STARTED, ""), SHORT(DO_RESET, "c0 u0 g1"), TIMING,
	W(CANCTRL, LOOPBACK, "u0"), LOAD(0x40, 0x24), SHORT(0x81, ""), T(100, 50, ""), ANSWER(0, SENT, ""), R(CANINTF, 0), T(50, -1, ""), R(CANINTF, 5)
};
static const PartStep f17[] = {	/* an old runtime, 12.345678 MHz, 8 MHz: 300 us */
	W(CANCTRL, LISTEN, "u1"), {0, {FRAME_IN, FRAME(1, 0, 1, 0), 0}, 0, ""}, RS(0x40), W(CANCTRL, CONFIG, "u0"), TIMING, LOAD(0x40, 0x24), W(CANCTRL, 0, "u3"),
	SHORT(0x81, "s0 n3704 f3298534883619 d197121")
};
/* Filled in by main(): 16 frames that nobody answers */
static PartStep f14[80];

static size_t many_errors(void)
{
	static const PartStep first[] = {TIMING, W(CANINTE, 0x20, ""), W(CANCTRL, 0, ""), LOAD(0x40, 0x24), SHORT(0x81, "")};
	static const PartStep last[] = {R(TEC, 128), R(EFLG, 0x15), R(CANINTF, 0xa0), R(CANSTAT, 2), T(150, 150, ""), R(TEC, 128)};
	size_t n = PART_COUNT(first);
	memcpy(f14, first, sizeof(first));
	for (unsigned i = 1; i <= 16U; i++) {
		f14[n++] = (PartStep)T(150, 150, i == 12U ? "g0" : "");
	}
	memcpy(f14 + n, last, sizeof(last));
	return n + PART_COUNT(last);
}

static const PartScript scripts[] = {
	PART_SCRIPT("F01", BUS, f01), PART_SCRIPT("F02", BUS, f02), PART_SCRIPT("F03", BUS, f03), PART_SCRIPT("F04", BUS, f04), PART_SCRIPT("F05", BUS, f05),
	PART_SCRIPT("F06", BUS, f06), PART_SCRIPT("F07", BUS, f07), PART_SCRIPT("F08", ALONE, f08), PART_SCRIPT("F09", BUS, f09), PART_SCRIPT("F10", BUS, f10),
	PART_SCRIPT("F11", BUS, f11), PART_SCRIPT("F12", BUS, f12), PART_SCRIPT("F13", BUS, f13), PART_SCRIPT("F15", BUS, f15), PART_SCRIPT("F16", BUS, f16),
	PART_SCRIPT("F17", OLD, f17), PART_SCRIPT("F18", BUS, f18)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, on_bus(f) && !f->started)
AT(s02, on_bus(f) && f->started)
AT(s03, f->withdrawn)
AT(s04, f->slot >= 0 && !on_bus(f))
AT(s05, f->waking)
AT(s06, f->command == MODIFY && f->count == 3U)
AT(s07, f->count != 0U && f->high != ((f->r[CANINTF] & f->r[CANINTE]) == 0U))
AT(s08, f->slot >= 0 && (f->r[CANCTRL] & MODE) != mode(f))
AT(s09, (f->r[CANINTF] & 3U) == 3U)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}
};
static const PartKnown known[] = {{"N1", "draft 49"}, {"N2", "draft 50"}};

static std_bool quiet(const void *context) { const F *f = context; return f->count == 0U && f->high; }
static std_bool idle(const void *context) { const F *f = context; return f->slot < 0 && !f->waking; }
static std_bool booked(const void *context) { return on_bus(context); }
static std_bool woken(const void *context) { return ((const F *)context)->waking; }
static std_bool any(const void *context) { (void)context; return TRUE; }
static const PartBad bad[] = {
	{"C01", "high", 0, quiet}, {"C02", "active", 3, any}, {"C03", "started", 1, idle}, {"C04", "deadline", 5, booked}, {"C05", "deadline", 5, idle},
	{"C06", "deadline", PART_NO_CLOCK, woken}, {"C07", "phase", 5, any}
};

static void more(void)
{
	for (int i = 1; i <= (int)PART_COUNT(bad_nodes); i++) {
		World *w = create_world(BUS, i);
		AthrillDeviceConnectArgs connect = {&w->resources, w};
		if (model->connect(w->chip, &connect) == 0) {
			part_fail(bad_nodes[i - 1]);
		}
		close_world(w);
	}
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 8, 150};
	PartScript all[PART_COUNT(scripts) + 1];
	memcpy(all, scripts, sizeof(scripts));
	all[PART_COUNT(scripts)] = (PartScript){"F14", ALONE, f14, many_errors(), FALSE, FALSE};
	const PartCheck check = {
		.name = "mcp2515", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = all, .script_count = PART_COUNT(all),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known),
		.bad = bad, .bad_count = PART_COUNT(bad), .more = more, .steps = 400
	};
	return part_check_main(&check, argc, argv);
}
