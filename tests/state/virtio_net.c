/* docs/design/state/virtio-net.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "virtio_formula.h"	/* its lines are of virtio-block.md */
#include "ethernet_link.h"
#include "models.h"

enum { SEND = MORE_EVENTS, ROOM, MEMORY, ARRIVES, PLUG, TICK, RESET };
enum { RECEIVE = 0, TRANSMIT = 1, LONGEST = ETHERNET_FRAME_MAX, HEAD = 12, WAITING = 8 };
enum { TO_SEND = 0x1000, TO_FILL = 0x2800 };
#define MAC_KNOWN (1ULL << 5)
#define LINK_KNOWN (1ULL << 16)

/* P: a cable; none; a bus; a cable and a clock so slow that it is looked at with each tick */
enum { CABLE, NO_CABLE, BUS, SLOW, CONFIG_COUNT };
static const uint64 rates[CONFIG_COUNT] = {1000000, 1000000, 1000000, 9999}, polls[CONFIG_COUNT] = {100, 0, 0, 1};
enum { BITS_A_SECOND = 100000000 };
static const uint8 mac[6] = {2, 0, 0, 0, 0, 7};

/* The other end, the same in F and in the world. A frame: its first byte, its length from bit 8 */
#define FRAME(length, first) ((uint64)(length) << 8 | (first))
struct EthernetLink {
	std_bool up;
	unsigned count;
	uint64 frame[WAITING];
};

static uint32 make_frame(uint64 frame, uint8 *to)
{
	uint32 length = (uint32)(frame >> 8);
	for (uint32 i = 0; i < length; i++) {
		to[i] = (uint8)(frame + i + i / 256U);
	}
	return length;
}

static uint32 next_frame(struct EthernetLink *l, uint8 *to)
{
	if (l->count == 0U) {
		return 0;
	}
	uint32 length = make_frame(l->frame[0], to);
	memmove(l->frame, l->frame + 1, sizeof(l->frame) - sizeof(l->frame[0]));
	l->count--;
	return length;
}

static void sent(const struct EthernetLink *l, const uint8 *data, uint32 size)
{
	if (l->up) {
		part_output('f', sum_of(data, size));
	}
}

/* The driver: a frame to send of a size with the header, and room for one. Shapes of a chain: */
enum { PLAIN, SPLIT, OTHER_WAY, CIRCLE, NO_SLOT, FAR, SHAPES };
#define CHAIN(shape, size) ((uint64)(shape) | (uint64)(size) << 8)

static void give(uint8 *mem, unsigned queue, uint64 a, uint32 first)
{
	unsigned shape = a & 0xffU, slot = driver_index(mem, queue) % 4U * 2U;
	uint32 size = (uint32)(a >> 8), at = (queue == TRANSMIT ? TO_SEND : TO_FILL) + slot / 2U * 0x600U, way = queue == TRANSMIT ? 0U : WRITABLE;
	uint32 head = shape == SPLIT || shape == CIRCLE || shape == NO_SLOT ? size / 3U : size;
	for (uint32 i = 0; queue == TRANSMIT && i < size && at + i < MEM; i++) {
		mem[at + i] = (uint8)(first + i);
	}
	if (shape == OTHER_WAY) {
		way ^= WRITABLE;
	}
	descriptor(mem, queue, slot, shape == FAR ? MEM - 1U : at, head, way | (head != size ? MORE : 0U), shape == NO_SLOT ? SLOTS : slot + 1U);
	descriptor(mem, queue, slot + 1U, at + head, size - head, way | (shape == CIRCLE ? MORE : 0U), slot + 1U);
	offer(mem, queue, slot);
}

/* MEMORY: whether the driver wants interrupts, for a queue */
static void memory(uint8 *mem, uint64 a) { mem[driver_at(a >> 1 & 1U)] = a & 1U; }

/* What the model has for ethernet_link.c */
static struct EthernetLink *plugged;
EthernetLink *ethernet_link_open(uint32 port) { return port == 5555U ? plugged : NULL; }
void ethernet_link_close(EthernetLink *link) { (void)link; }
std_bool ethernet_link_is_up(EthernetLink *link) { part_touch(); return link->up; }
uint32 ethernet_link_receive(EthernetLink *link, uint8 frame[ETHERNET_FRAME_MAX]) { part_touch(); return next_frame(link, frame); }
void ethernet_link_send(EthernetLink *link, const uint8 *frame, uint32 size) { sent(link, frame, size); }

/* The world around the model */

static const AthrillDeviceModelOps *const model = &athrill_device_virtio_net_model;

typedef struct {
	void *card;
	unsigned config;
	uint8 mem[MEM];
	struct EthernetLink link;
	const AthrillDeviceBusListenerOps *listener;
	void *listening;
	const char *port;
	uint64 clock, speed;
	uint8 group;
	AthrillDeviceNode node;
} World;

static sint32 get_property(void *context, const char *key, const void **data, uint32 *size)
{
	static uint8 address[6];
	memcpy(address, mac, 6);
	address[0] |= ((World *)context)->group;
	*data = address;
	*size = 6;
	return strcmp(key, "local-mac-address") == 0 ? 0 : -1;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = BASE;
	*size = 0x200;
	return index == 0U ? 0 : -1;
}

static sint32 host_value(void *context, const char *key, const char **value)
{
	*value = ((World *)context)->port;
	return *value != NULL && strcmp(key, "DEVICE_CONFIG_ETHERNET_TCP_PORT") == 0 ? 0 : -1;
}

static uint64 frequency(void *context) { return rates[((World *)context)->config]; }
static uint64 time_now(void *context) { part_touch(); return ((World *)context)->clock; }
static void end_batch(void *context) { (void)context; part_output('b', 1); }
static sint32 irq_set(void *context, AthrillDeviceIrqLine irq, std_bool level)
{
	(void)context;
	part_output(irq.value == IRQ ? 'i' : 'x', level);
	return 0;
}
static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	part_touch();
	return mem_read(((World *)context)->mem, address, data, size);
}
static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	return mem_write(((World *)context)->mem, address, data, size);
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *irq)
{
	(void)context;
	irq->value = IRQ;
	return name == NULL && index == 0U ? 0 : -1;
}

static sint32 bus_connect(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *ops, void *listening)
{
	World *w = context;
	if (w->config != BUS) {
		return 0;
	}
	w->listener = ops;
	w->listening = listening;
	return kind == ATHRILL_DEVICE_BUS_ETHERNET ? 1 : -1;
}

static uint64 bus_submit(void *context, uint64 from, uint64 length, const AthrillDeviceBusFrame *frame)
{
	(void)context;
	part_output('t', from);
	part_output('l', length);
	part_output('f', sum_of(frame->data, frame->size));
	return 0;
}

static void bus_set_state(void *context, uint32 state)
{
	(void)context;
	part_output('s', state);
}

static uint64 bus_bits_per_second(void *context) { return ((World *)context)->speed; }

static World *create_world(unsigned config, const char *port, uint64 speed, std_bool *connected)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target), .host_value = host_value,
		.time_frequency_hz = frequency, .time_now = time_now, .end_batch = end_batch, .irq_set = irq_set, .memory_read = memory_read,
		.memory_write = memory_write
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .bus_connect = bus_connect, .bus_submit = bus_submit,
		.bus_set_state = bus_set_state, .bus_bits_per_second = bus_bits_per_second
	};
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_property = get_property, .get_reg = get_reg };
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->port = port;
	w->speed = speed;
	w->node = (AthrillDeviceNode){ .path = "/ethernet", .ops = &node, .context = w };
	plugged = &w->link;
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->card) != 0) {
		part_fail("cannot create the card");
	}
	*connected = model->connect(w->card, &connect) == 0;
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	std_bool connected;
	World *w = create_world(config, config == NO_CABLE ? NULL : "5555", BITS_A_SECOND, &connected);
	(void)restoring;
	if (!connected || model->reset(w->card) != 0) {
		part_fail("cannot connect the card");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->card);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->card; }
/* The test keeps the cable, so that only the card can make a difference. That it is a new one is of the target. */
static void carry(void *from, void *to)
{
	memcpy(((World *)to)->mem, ((World *)from)->mem, MEM);
	((World *)to)->link = ((World *)from)->link;
}

static void arrives(struct EthernetLink *l, uint64 frame)
{
	if (l->up && l->count < WAITING) {
		l->frame[l->count++] = frame;
	}
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0;
	uint32 at = (uint32)e->a & 0xffffU, size = (uint32)(e->a >> 16);
	w->clock = clock;
	begins(w->mem, e, RESET);
	switch (e->op) {
	case READ:
		return model->mmio->read(w->card, BASE + at, size, &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->card, BASE + at, size, e->b);
	case SEND:
		give(w->mem, TRANSMIT, e->a, (uint32)e->b);
		return 0;
	case ROOM:
		give(w->mem, RECEIVE, e->a, 0);
		return 0;
	case MEMORY:
		memory(w->mem, e->a);
		return 0;
	case ARRIVES:
		if (w->config == BUS) {
			static uint8 data[2 * LONGEST];
			AthrillDeviceBusFrame frame = { .data = data, .size = make_frame(e->a, data) };
			w->listener->received(w->listening, clock, &frame);
		} else {
			arrives(&w->link, e->a);
		}
		return 0;
	case PLUG:
		w->link.up = e->a != 0U;
		return 0;
	case TICK: {
		AthrillDeviceTickResult result = {0};
		if (model->tick(w->card, clock, &result) != 0) {
			part_fail("a wrong tick");
		}
		return result.next_event_interval;
	}
	default:
		return (uint64)(int64_t)model->reset(w->card);
	}
}

/* F */

#define LINES(X) X(Z01) X(C01) X(S01) X(S02) X(S03) X(S04) X(S05) X(S06) X(T01) X(T02) X(T03) X(T04) X(T05) X(P01) X(P02) X(P03) X(B01) X(B02) X(B03)
PART_LINES(LINES);

typedef struct {
	Virtio v;	/* first, for virtio_formula.h */
	unsigned config;
	std_bool up;
	uint64 poll, lost, clock;
	struct EthernetLink link;
} F;

static uint8 config(const void *context, uint32 at)
{
	const F *f = context;
	L(C01);
	return at < 6U ? mac[at] : at == 6U ? f->up : 0U;
}

static void working(void *context, std_bool on)
{
	const F *f = context;
	if (f->config == BUS) {
		L(B01);
		part_output('s', on);
	}
}

/* Bytes from or to a chain, piece by piece. The size, or -1 */
static int copy(F *f, const Queue *q, uint32 slot, uint8 *data, uint32 size, uint32 way)
{
	uint32 done = 0;
	for (uint32 i = 0; i < q->num; i++) {
		uint8 d[16];
		if (slot >= q->num || mem_read(f->v.mem, q->at[0] + 16U * (uint64)slot, d, 16) != 0) {
			return -1;
		}
		uint32 flags = (uint32)little(d + 12, 2), part = (uint32)little(d + 8, 4);
		if ((flags & INDIRECT) || (flags & WRITABLE) != way) {
			return -1;
		}
		part = part > size - done ? size - done : part;
		if (part && (way ? mem_write(f->v.mem, little(d, 8), data + done, part) : mem_read(f->v.mem, little(d, 8), data + done, part)) != 0) {
			return -1;
		}
		done += part;
		if (!(flags & MORE)) {
			return way && done != size ? -1 : (int)done;
		}
		slot = (uint32)little(d + 14, 2);
	}
	return -1;
}

static void notify(void *context, unsigned queue);
static const Device device = {notify, config, working};

static void notify(void *context, unsigned queue)
{
	F *f = context;
	Queue *q = &f->v.q[TRANSMIT];
	uint8 data[HEAD + LONGEST + 1];
	uint32 most = f->config == BUS ? sizeof(data) : HEAD + LONGEST;
	if (queue != TRANSMIT) {
		L(S01);
		return;
	}
	while (is_working(&f->v) && q->ready) {
		uint16 head;
		int found = next_chain(&f->v, q, &head), size = -1;
		L(S02);
		if (found == 0) {
			return;
		}
		if (found > 0) {
			L(S03);
			size = copy(f, q, head, data, most, 0);
		}
		if (size < HEAD || give_back(&f->v, q, head, 0) != 0) {
			L(S04);
			broken(&f->v, &device);
			return;
		}
		size -= HEAD;
		if (f->config == BUS) {
			uint64 bytes = 24U + (uint64)(size < 60 ? 60 : size);
			L(S06);
			part_output('t', f->clock);
			part_output('l', (bytes * 8U * rates[BUS] + BITS_A_SECOND - 1U) / BITS_A_SECOND);
			part_output('f', sum_of(data + HEAD, (uint32)size));
		} else if (f->config != NO_CABLE) {
			L(S05);
			sent(&f->link, data + HEAD, (uint32)size);
		}
	}
}

/* A frame of the other end goes into the chain */
static void put(F *f, uint16 head, const uint8 *frame, uint32 size)
{
	uint8 data[HEAD + LONGEST] = {0};
	Queue *q = &f->v.q[RECEIVE];
	L(T04);
	data[10] = 1;
	memcpy(data + HEAD, frame, size);
	if (copy(f, q, head, data, HEAD + size, WRITABLE) < 0 || give_back(&f->v, q, head, HEAD + size) != 0) {
		L(T05);
		broken(&f->v, &device);
	}
}

static uint64 tick(F *f)
{
	Queue *q = &f->v.q[RECEIVE];
	uint8 frame[LONGEST];
	if (f->config == NO_CABLE || f->config == BUS) {
		L(P01);
		return ATHRILL_DEVICE_NO_EVENT;
	}
	if (f->clock < f->poll) {
		return f->poll - f->clock;
	}
	L(P02);
	f->poll = f->clock + polls[f->config];
	if (f->up != f->link.up) {
		L(P03);
		f->up = f->link.up;
		f->v.generation++;
		if (f->v.status & DRIVER_OK) {
			f->v.bits |= CHANGED;
			line(&f->v);
		}
	}
	if (!(f->v.status & DRIVER_OK)) {
		L(T01);
		f->link.count = 0;
	}
	while (is_working(&f->v) && q->ready) {
		uint16 head;
		int found = next_chain(&f->v, q, &head);
		L(T02);
		if (found < 0) {
			broken(&f->v, &device);
		} else if (found == 0 || f->link.count == 0U) {
			break;
		} else {
			uint32 size = next_frame(&f->link, frame);
			L(T03);
			put(f, head, frame, size);
		}
	}
	return polls[f->config];
}

static void from_bus(F *f, uint64 number)
{
	static uint8 frame[2 * LONGEST];
	uint32 size = make_frame(number, frame);
	Queue *q = &f->v.q[RECEIVE];
	uint16 head;
	int found = is_working(&f->v) && q->ready && size <= LONGEST ? next_chain(&f->v, q, &head) : 0;
	if (found == 0) {
		L(B03);
		f->lost++;
	} else if (found < 0) {
		broken(&f->v, &device);
	} else {
		L(B02);
		put(f, head, frame, size);
	}
}

static void reset(F *f)
{
	L(Z01);
	virtio_reset(&f->v, &device);
	f->up = f->config == BUS;
	f->poll = 0;
}

static void start(void *context, unsigned number)
{
	F *f = context;
	f->config = number;
	f->v.id = 1;
	f->v.count = 2;
	f->v.offered = VERSION_1 | MAC_KNOWN | LINK_KNOWN;
	reset(f);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 at = (uint32)e->a & 0xffffU, size = (uint32)(e->a >> 16);
	(void)known;
	f->clock = clock;
	begins(f->v.mem, e, RESET);
	switch (e->op) {
	case READ: return virtio_read(&f->v, &device, at, size);
	case WRITE: return virtio_write(&f->v, &device, at, size, (uint32)e->b);
	case SEND: give(f->v.mem, TRANSMIT, e->a, (uint32)e->b); return 0;
	case ROOM: give(f->v.mem, RECEIVE, e->a, 0); return 0;
	case MEMORY: memory(f->v.mem, e->a); return 0;
	case ARRIVES:
		if (f->config == BUS) {
			from_bus(f, e->a);
		} else {
			arrives(&f->link, e->a);
		}
		return 0;
	case PLUG: f->link.up = e->a != 0U; return 0;
	case TICK: return tick(f);
	default: reset(f); return 0;
	}
}

static std_bool polled(const void *context) { return polls[((const F *)context)->config] != 0U; }

static void x(const void *context, PartX *to)
{
	const F *f = context;
	virtio_x(&f->v, to);
	part_x(to, "link_up", f->up);
	if (polled(f)) {
		part_x(to, "next_poll", f->poll);
	} else {
		part_x_any(to, "next_poll");
	}
	part_x(to, "lost", f->lost);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	PART_CHECK(part_value(saved, "irq_level") == (part_value(saved, "interrupts") != 0U), "C01");
	PART_CHECK(!part_value(saved, "ready") || (part_value(saved, "num") >= 1U && part_value(saved, "num") <= 256U), "C02");
	PART_CHECK(!part_value(saved, "ready[1]") || (part_value(saved, "num[1]") >= 1U && part_value(saved, "num[1]") <= 256U), "C02");
	PART_CHECK(part_value(saved, "next") == part_value(saved, "used") && part_value(saved, "next[1]") == part_value(saved, "used[1]"), "C03");
	PART_CHECK(!polled(f) || part_value(saved, "next_poll") <= clock + polls[f->config], "C04");
	PART_CHECK(polled(f) || part_value(saved, "link_up") == (f->config == BUS), "C05");
}

static uint64 due(const void *context)
{
	const F *f = context;
	return polled(f) ? f->poll : PART_NO_CLOCK;
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 sizes[] = {12, 26, 72, 73, 500, 1530}, lengths[] = {14, 60, 61, 700, 1518};
	const F *f = context;
	uint32 what = part_random(random, 200);
	if (what < 1U) {
		return (PartEvent){RESET, 0, 0};
	}
	if (what < 5U) {
		return (PartEvent){MEMORY, part_random(random, 4), 0};
	}
	if (what < 12U) {
		return (PartEvent){PLUG, part_random(random, 4) != 0U, 0};
	}
	if (what < 45U) {
		uint32 length = part_random(random, 12) || f->config != BUS ? PART_PICK(random, lengths) : 1519U;
		return (PartEvent){ARRIVES, FRAME(length, part_random(random, 256)), 0};
	}
	unsigned queue = what < 75U ? TRANSMIT : RECEIVE;
	if (what < 105U && (uint16)(driver_index(f->v.mem, queue) - f->v.q[queue].next) < 4U) {
		uint32 shape = part_random(random, 40) ? part_random(random, 2) : part_random(random, SHAPES);
		uint32 size = queue == RECEIVE ? 1530U : part_random(random, 40) ? PART_PICK(random, sizes) : part_random(random, 2) ? 11U : 1531U;
		if (queue == RECEIVE && part_random(random, 40) == 0U) {
			size = 100;
		}
		uint32 first = part_random(random, 256);
		return (PartEvent){queue == TRANSMIT ? SEND : ROOM, CHAIN(shape, size), first};
	}
	if (what < 130U && is_working(&f->v)) {
		return (PartEvent){WRITE, NOTIFY | 4U << 16, TRANSMIT};
	}
	return register_event(random, &f->v);
}

/* F01 to F10 of the document */
#define START SET_UP(RECEIVE), SET_UP(TRANSMIT), AGREE(MAC_KNOWN | LINK_KNOWN)
#define GO(outputs) {0, {WRITE, NOTIFY | 4U << 16, TRANSMIT}, 0, outputs}
#define ON(outputs) {0, {WRITE, STATUS | 4U << 16, 15}, 0, outputs}
#define ACKED(value) {0, {WRITE, ACK | 4U << 16, value}, 0, "i0 b1"}
#define TO(shape, size, first) {0, {SEND, CHAIN(shape, size), first}, 0, ""}
#define FILL(shape, size) {0, {ROOM, CHAIN(shape, size), 0}, 0, ""}
#define IN(length, first) {0, {ARRIVES, FRAME(length, first), 0}, 0, ""}
#define CABLE_IS(up) {0, {PLUG, up, 0}, 0, ""}
#define T(wait, answer, outputs) {wait, {TICK, 0, 0}, (uint64)(answer), outputs}
#define AGAIN {0, {RESET, 0, 0}, 0, NULL}
#define BROKEN RD(STATUS, 79)
static const PartStep f01[] = {
	RD(8, 1), RD(OFFERED, 0x10020), RD(CONFIG, 0x00000002), RD(CONFIG + 4, 0x0700), RD(CONFIG + 8, 0), T(0, 100, ""), CABLE_IS(1), T(50, 50, ""), RD(CONFIG + 4, 0x0700),
	T(50, 100, ""), RD(CONFIG + 4, 0x10700), RD(GENERATION, 1), RD(BITS, 0), START, ON("b1"), CABLE_IS(0), T(100, 100, "i1"), RD(BITS, 2), RD(GENERATION, 2), ACKED(2)
};
static const PartStep f02[] = {	/* sent, also in two pieces, and with nobody there */
	CABLE_IS(1), T(0, 100, ""), START, ON("b1"), TO(PLAIN, 14, 1), GO("a1540 d54527 a1538 d132355 i1 f135453 b1"), ACKED(1), {0, {MEMORY, 3, 0}, 0, ""}, TO(SPLIT, 100, 7),
	{0, {WRITE, NOTIFY | 4U << 16, TRANSMIT}, 0, NULL}, RD(BITS, 0), CABLE_IS(0), TO(PLAIN, 14, 1), GO(NULL), {0, {WRITE, NOTIFY | 4U << 16, RECEIVE}, 0, "b1"}
};
static const PartStep f03[] = {	/* received when the cable is looked at */
	CABLE_IS(1), T(0, 100, ""), START, ON("b1"), FILL(PLAIN, 1530), IN(14, 1), IN(14, 2), T(99, 1, ""), T(1, 100, NULL), RD(BITS, 1), ACKED(1), T(50, 50, ""), FILL(SPLIT, 60),
	T(50, 100, NULL), RD(BITS, 1), T(100, 100, "")
};
static const PartStep f04[] = {	/* before the driver is there they are lost, and wait when it has no queue or no room */
	CABLE_IS(1), IN(14, 1), T(0, 100, ""), START, FILL(PLAIN, 1530), ON("b1"), T(100, 100, ""), WR(SEL, 0), WR(READY, 0), IN(14, 9), T(100, 100, ""), WR(READY, 1), T(100, 100, NULL), RD(BITS, 1)
};
static const PartStep f05[] = {	/* wrong chains to send */
	START, ON("b1"), TO(PLAIN, 11, 0), GO("i1 b1"), BROKEN, AGAIN, START, ON("b1"), TO(OTHER_WAY, 60, 0), GO("i1 b1"), BROKEN, AGAIN, START, ON("b1"), TO(CIRCLE, 60, 0), GO("i1 b1"),
	BROKEN, AGAIN, START, ON("b1"), TO(NO_SLOT, 60, 0), GO("i1 b1"), BROKEN, AGAIN, START, ON("b1"), TO(FAR, 60, 0), GO("i1 b1"), BROKEN, AGAIN, START, WR(SEL, 1), WR(DRIVER, MEM), ON("b1"),
	GO("i1 b1"), BROKEN
};
static const PartStep f06[] = {	/* wrong chains to receive */
	CABLE_IS(1), T(0, 100, ""), START, ON("b1"), FILL(PLAIN, 20), IN(14, 1), T(100, 100, "a10240 d906971 i1"), BROKEN, IN(14, 2), T(100, 100, ""), AGAIN, START, ON("b1"), FILL(OTHER_WAY, 1530),
	T(0, 100, "i1"), BROKEN, AGAIN, START, WR(SEL, 0), WR(DRIVER, MEM), ON("b1"), T(0, 100, "i1"), BROKEN
};
static const PartStep f07[] = {	/* a bus: its length on the line, the frame at once */
	RD(CONFIG + 4, 0x10700), START, ON("s1 b1"), TO(PLAIN, 14, 1), {5, {WRITE, NOTIFY | 4U << 16, TRANSMIT}, 0, "a1540 d54527 a1538 d132355 i1 t5 l7 f135453 b1"}, TO(PLAIN, 73, 0),
	{0, {WRITE, NOTIFY | 4U << 16, TRANSMIT}, 0, NULL}, FILL(PLAIN, 1530), {0, {ARRIVES, FRAME(60, 3), 0}, 0, NULL}, IN(60, 4), FILL(PLAIN, 1530), IN(1519, 4), T(0, -1, ""),
	{0, {WRITE, STATUS | 4U << 16, 0}, 0, "s0 i0 b1"}, IN(60, 5)
};
static const PartStep f08[] = {	/* a bus: wrong chains end the reception */
	START, ON("s1 b1"), FILL(FAR, 1530), {0, {ARRIVES, FRAME(60, 3), 0}, 0, "s0 i1"}, BROKEN, AGAIN, START, WR(SEL, 0), WR(DRIVER, MEM), ON("s1 b1"), {0, {ARRIVES, FRAME(60, 3), 0}, 0, "s0 i1"}
};
static const PartStep f09[] = {START, ON("b1"), TO(PLAIN, 14, 1), GO("a1540 d54527 a1538 d132355 i1 b1"), T(0, -1, ""), RD(CONFIG + 4, 0x700)};	/* no cable */
static const PartStep f10[] = {CABLE_IS(1), START, ON("b1"), FILL(PLAIN, 1530), IN(14, 1), T(1, 1, NULL), RD(BITS, 3)};	/* a slow clock */
static const PartScript scripts[] = {
	PART_SCRIPT("F01", CABLE, f01), PART_SCRIPT("F02", CABLE, f02), PART_SCRIPT("F03", CABLE, f03), PART_SCRIPT("F04", CABLE, f04), PART_SCRIPT("F05", CABLE, f05),
	PART_SCRIPT("F06", CABLE, f06), PART_SCRIPT("F07", BUS, f07), PART_SCRIPT("F08", BUS, f08), PART_SCRIPT("F09", NO_CABLE, f09), PART_SCRIPT("F10", SLOW, f10)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, is_working(&f->v) && f->link.count != 0U && f->v.q[RECEIVE].ready)
AT(s02, is_working(&f->v) && driver_index(f->v.mem, TRANSMIT) != f->v.q[TRANSMIT].next)
AT(s03, f->up != f->link.up && polled(f))
AT(s04, f->v.bits == (USED | CHANGED))
AT(s05, f->config == BUS && is_working(&f->v) && f->v.q[RECEIVE].next > SLOTS)
AT(s06, f->v.status & NEEDS_RESET)
static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}};

static std_bool quiet(const void *context) { return !((const F *)context)->v.high; }
static std_bool ready(const void *context) { return ((const F *)context)->v.q[0].ready; }
static std_bool any(const void *context) { (void)context; return TRUE; }
static std_bool on_bus(const void *context) { return ((const F *)context)->config == BUS; }
static const PartBad bad[] = {
	{"C01", "irq_level", 1, quiet}, {"C02", "num", 0, ready}, {"C03", "used", 0xfff0, any}, {"C04", "next_poll", UINT64_MAX, polled}, {"C05", "link_up", 0, on_bus}
};

static unsigned connections;
static void outside(void *context, const char *kind, const char *need)
{
	(void)context;
	connections += strcmp(kind, "Ethernet over TCP") == 0 && strcmp(need, "DEVICE_CONFIG_ETHERNET_TCP_PORT") == 0;
}

/* What cannot be connected, and what is told before a save */
static void more(void)
{
	static const char *const ports[] = {"", "x", "0", "65536", "80 ", "80"};
	AthrillStateIo io = {.abi = ATHRILL_STATE_ABI, .struct_size = sizeof(io), .mode = ATHRILL_STATE_ASK, .outside = outside};
	std_bool connected;
	for (size_t i = 0; i <= PART_COUNT(ports); i++) {
		World *w = i < PART_COUNT(ports) ? create_world(CABLE, ports[i], 1, &connected) : create_world(BUS, NULL, 0, &connected);
		if (connected) {
			part_fail("it connects");
		}
		close_world(w);
	}
	for (unsigned config = 0; config < CONFIG_COUNT; config++) {
		World *w = open_world(config, FALSE);
		connections = 0;
		model->state->ask(w->card, &io);
		if (connections != (config == CABLE || config == SLOW)) {
			part_fail("the cable is not told");
		}
		close_world(w);
	}
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 50, 100};
	static const PartStep begin[] = {START, {0, {WRITE, STATUS | 4U << 16, 15}, 0, NULL}, CABLE_IS(1)};
	static const char *const checks[] = {"lost", NULL};	/* only in a note at the end */
	const PartCheck check = {
		.name = "virtio-net", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world, .instance = instance,
		.model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due, .conditions = conditions,
		.lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments,
		.moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad), .checks = checks, .more = more
	};
	return part_check_main(&check, argc, argv);
}
