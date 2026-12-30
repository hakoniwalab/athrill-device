/* docs/design/state/cadence-gem.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "ethernet_link.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

/* READ, WRITE: a the offset | size << 16. The driver: RINGS (a: 16-byte descriptors), SEND, ROOM. */
enum { READ, WRITE, RINGS, SEND, ROOM, ARRIVES, PLUG, TICK, RESET };
enum { MEM = 0x5400, BASE = 0x40100000, IRQ = 6, LONGEST = ETHERNET_FRAME_MAX, WAITING = 8, HIGH = 0x10 };

/* P: a cable; none; a bus; a cable and a clock so slow that it is looked at with each tick */
enum { CABLE, NO_CABLE, BUS, SLOW, CONFIG_COUNT };
static const uint64 rates[CONFIG_COUNT] = {1000000, 1000000, 1000000, 9999}, polls[CONFIG_COUNT] = {100, 0, 0, 1};
enum { BITS_A_SECOND = 100000000, PHY = 1 };
#define PHY_ID 0x600d84a2U

static uint32 little(const uint8 *p) { return p[0] | (uint32)p[1] << 8 | (uint32)p[2] << 16 | (uint32)p[3] << 24; }
static void set_little(uint8 *p, uint32 value)
{
	for (unsigned i = 0; i < 4U; i++) {
		p[i] = (uint8)(value >> 8U * i);
	}
}

static uint64 sum_of(const uint8 *data, uint32 size)
{
	uint64 sum = size;
	for (uint32 i = 0; i < size; i++) {
		sum = (sum * 257U + data[i]) % 1000003U;
	}
	return sum;
}

/* The guest's memory: 32-bit addresses, and the same bytes from 0x10_00000000 on */
static std_bool there(uint64 at, uint32 size)
{
	uint32 low = (uint32)at;
	return (at >> 32 == 0U || at >> 32 == HIGH) && low <= MEM && size <= MEM - low;
}

static sint32 mem_read(const uint8 *mem, uint64 at, void *data, uint32 size)
{
	if (!there(at, size)) {
		return -1;
	}
	memcpy(data, mem + (uint32)at, size);
	return 0;
}

static sint32 mem_write(uint8 *mem, uint64 at, const void *data, uint32 size)
{
	if (!there(at, size)) {
		return -1;
	}
	memcpy(mem + (uint32)at, data, size);
	part_output('a', at);
	part_output('d', sum_of(data, size));
	return 0;
}

/* The other end, the same in F and in the world. A frame: to whom, its first byte, its length */
enum { ALL, FIRST, SECOND, GROUP, STRANGER, TOS };
static const uint8 stations[TOS][6] = {
	{255, 255, 255, 255, 255, 255}, {0x02, 0, 0, 0, 0, 7}, {0x21, 0x43, 0x65, 0x87, 0xa9, 0xcb}, {0x01, 0, 0x5e, 1, 2, 3}, {0x04, 9, 8, 7, 6, 5}
};
#define FRAME(to, length, first) ((uint64)(length) << 16 | (uint64)(first) << 8 | (to))
struct EthernetLink {
	std_bool up;
	unsigned count;
	uint64 frame[WAITING];
};

static uint32 make_frame(uint64 frame, uint8 *to)
{
	uint32 length = (uint32)(frame >> 16);
	for (uint32 i = 0; i < length; i++) {
		to[i] = (uint8)((frame >> 8) + i + i / 256U);
	}
	memcpy(to, stations[(frame & 0xffU) % TOS], 6);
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

/* The driver has two rings of eight, and notes in the guest's memory which number is next and how long a descriptor is */
enum { SLOTS = 8, RX_RING = 0, TX_RING = 0x80, NEXT_RX = 0x100, NEXT_TX = 0x104, WIDE = 0x108, TX_DATA = 0x200, TX_ROOM = 0x280, RX_DATA = 0x1800, RX_ROOM = 0x600 };
enum { PLAIN, SPLIT, HALF, DONE, WITH_FCS, NO_END, FAR, ENDLESS, SHAPES };
#define CHAIN(shape, size) ((uint64)(shape) | (uint64)(size) << 8)

static uint8 *slot_at(uint8 *mem, uint32 ring, uint32 slot) { return mem + ring + slot * (little(mem + WIDE) ? 16U : 8U); }

static void rings(uint8 *mem, uint32 wide)
{
	memset(mem, 0, TX_DATA);
	set_little(mem + WIDE, wide);
	for (uint32 i = 0; i < SLOTS; i++) {
		set_little(slot_at(mem, RX_RING, i), 1U | (i == SLOTS - 1U ? 2U : 0U));
		set_little(slot_at(mem, TX_RING, i) + 4, 0x80000000U | (i == SLOTS - 1U ? 0x40000000U : 0U));
	}
}

static uint32 step(uint8 *mem, uint32 note)
{
	uint32 slot = little(mem + note) % SLOTS;
	set_little(mem + note, slot + 1U);
	return slot;
}

/* One descriptor to send */
static void piece(uint8 *mem, uint32 slot, uint32 at, uint32 flags)
{
	uint8 *d = slot_at(mem, TX_RING, slot);
	set_little(d, at);
	if (little(mem + WIDE)) {
		set_little(d + 8, HIGH);
	}
	set_little(d + 4, flags | (slot == SLOTS - 1U ? 0x40000000U : 0U));
}

static void give(uint8 *mem, uint64 a, uint32 first)
{
	unsigned shape = a & 0xffU;
	uint32 size = (uint32)(a >> 8), slot = step(mem, NEXT_TX), at = TX_DATA + slot * TX_ROOM, last = 0x8000U;
	for (uint32 i = 0; i < size && at + i < RX_DATA; i++) {
		mem[at + i] = (uint8)(first + i);
	}
	if (shape == DONE) {	/* the first piece of the frame before, which was HALF */
		set_little(mem + NEXT_TX, slot);
		uint8 *d = slot_at(mem, TX_RING, (slot + SLOTS - 2U) % SLOTS);
		set_little(d + 4, little(d + 4) & 0x7fffffffU);
	} else if (shape == SPLIT || shape == HALF) {
		uint32 second = step(mem, NEXT_TX);
		piece(mem, second, at + size / 3U, last | (size - size / 3U));
		piece(mem, slot, at, size / 3U | (shape == HALF ? 0x80000000U : 0U));
	} else if (shape == ENDLESS) {
		for (uint32 i = 0; i < SLOTS; i++) {
			piece(mem, i, at, 1);
		}
	} else {
		piece(mem, slot, shape == FAR ? MEM - 1U : at, size | (shape == NO_END ? 0U : last) | (shape == WITH_FCS ? 0x10000U : 0U) | (first & 1U ? 0x20000000U : 0U));
	}
	if (shape != ENDLESS) {	/* The MAC gives back only the first piece of a frame: the driver marks the others before it comes there again. */
		uint8 *d = slot_at(mem, TX_RING, little(mem + NEXT_TX) % SLOTS);
		set_little(d + 4, little(d + 4) | 0x80000000U);
	}
}

/* a: 0 room, 1 room in memory that is not there */
static void make_room(uint8 *mem, uint64 a)
{
	uint32 slot = step(mem, NEXT_RX);
	uint8 *d = slot_at(mem, RX_RING, slot);
	if (little(mem + WIDE)) {
		set_little(d + 8, HIGH);
	}
	set_little(d, (a ? MEM : RX_DATA + slot * RX_ROOM) | (slot == SLOTS - 1U ? 2U : 0U));
}

/* What the model has for ethernet_link.c */
static struct EthernetLink *plugged;
EthernetLink *ethernet_link_open(uint32 port) { return port == 5555U ? plugged : NULL; }
void ethernet_link_close(EthernetLink *link) { (void)link; }
std_bool ethernet_link_is_up(EthernetLink *link) { part_touch(); return link->up; }
uint32 ethernet_link_receive(EthernetLink *link, uint8 frame[ETHERNET_FRAME_MAX]) { part_touch(); return next_frame(link, frame); }
void ethernet_link_send(EthernetLink *link, const uint8 *frame, uint32 size) { sent(link, frame, size); }

/* The world around the model */

static const AthrillDeviceModelOps *const model = &athrill_device_cadence_gem_model;

typedef struct {
	void *mac;
	unsigned config;
	uint8 mem[MEM];
	struct EthernetLink link;
	const AthrillDeviceBusListenerOps *listener;
	void *listening;
	const char *port;
	uint64 clock, speed, window;
	uint32 phy;
	AthrillDeviceNode node;
} World;

static sint32 get_u32(void *context, const char *key, uint32 index, uint32 *value)
{
	*value = ((World *)context)->phy;
	return index == 0U && strcmp(key, "athrill,phy-address") == 0 ? 0 : -1;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	*address = BASE;
	*size = ((World *)context)->window;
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

typedef struct { unsigned config; const char *port; uint64 speed, window; uint32 phy; } Setup;

/* NULL if the part is not made. connected: it is */
static World *create_world(const Setup *setup, std_bool *connected)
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
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = get_u32, .get_reg = get_reg };
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = setup->config;
	w->port = setup->port;
	w->speed = setup->speed;
	w->window = setup->window;
	w->phy = setup->phy;
	w->node = (AthrillDeviceNode){ .path = "/ethernet", .ops = &node, .context = w };
	plugged = &w->link;
	rings(w->mem, 1);
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	*connected = FALSE;
	if (model->create(&create, &w->mac) != 0) {
		free(w);
		return NULL;
	}
	*connected = model->connect(w->mac, &connect) == 0;
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	std_bool connected;
	World *w = create_world(&(Setup){config, config == NO_CABLE ? NULL : "5555", BITS_A_SECOND, 0x4000, PHY}, &connected);
	(void)restoring;
	if (!connected || model->reset(w->mac) != 0) {
		part_fail("cannot connect the MAC");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->mac);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->mac; }
/* The test keeps the cable, so that only the MAC can make a difference. That it is a new one is of the target. */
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

/* What the driver does, in both. TRUE: it was that */
static std_bool drives(uint8 *mem, const PartEvent *e)
{
	switch (e->op) {
	case RINGS: rings(mem, (uint32)e->a); return TRUE;
	case SEND: give(mem, e->a, (uint32)e->b); return TRUE;
	case ROOM: make_room(mem, e->a); return TRUE;
	default: return FALSE;
	}
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 value = 0;
	uint32 at = (uint32)e->a & 0xffffU, size = (uint32)(e->a >> 16);
	w->clock = clock;
	if (drives(w->mem, e)) {
		return 0;
	}
	switch (e->op) {
	case READ:
		return model->mmio->read(w->mac, BASE + at, size, &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->mac, BASE + at, size, e->b);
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
		if (model->tick(w->mac, clock, &result) != 0) {
			part_fail("a wrong tick");
		}
		return result.next_event_interval;
	}
	default:
		return (uint64)(int64_t)model->reset(w->mac);
	}
}

/* F */

#define LINES(X) X(Z01) X(Z02) X(A01) X(A02) X(A03) X(A04) X(A05) X(A06) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) X(W09) X(W10) X(W11) X(W12) \
	X(M01) X(M02) X(M03) X(M04) X(T01) X(T02) X(T03) X(T04) X(T05) X(T06) X(T07) X(T08) X(T09) X(T10) \
	X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) X(R07) X(R08) X(R09) X(R10) X(R11) X(R12) X(P01) X(P02) X(P03) X(P04) X(P05) X(B01) X(B02) \
	X(I01) X(I02) X(Y01) X(Y02) X(Y03) X(Y04) X(Y05) X(Y06) X(Y07) X(Y08) X(Y09) X(L01) X(L02) X(L03)
PART_LINES(LINES);

enum { RECEIVES = 4, SENDS = 8, MDIO = 16 };
static const uint32 kept_at[6] = {0x0c, 0x3c, 0x40, 0x44, 0x48, 0x54}, kept_first[6] = {0, 0xffff, 0xfff, 0xfff, 0x3fff, 0x101};

typedef struct {
	uint8 mem[MEM];
	unsigned config;
	struct EthernetLink link;
	uint64 clock;
	uint32 ctl, cfg, dma, txs, rxs, bits, mask, man, rxbase[2], txbase[2], rxn, txn, hash[2];
	struct { uint32 half[2]; std_bool used; } mac[4];
	uint32 kept[6], sent, came, no_room;
	uint64 sent_bytes, came_bytes, poll;
	uint32 held;
	uint8 hold[LONGEST];
	std_bool high, noted, cable, broke;
	uint16 reg[32], aux[8], shadow[32];
	uint32 auxn, shadown;
} F;

static uint32 way(const F *f)
{
	static const uint32 of_speed[8] = {1, 2, 3, 5, 6, 7, 0, 0};	/* 1000, 100, full */
	uint32 c = f->reg[0];
	if (!(c & 0x1000U)) {
		return of_speed[(c >> 6 & 1U) << 2 | (c >> 13 & 1U) << 1 | (c >> 8 & 1U)];
	}
	return f->reg[9] & 0x200U ? 7U : f->reg[4] & 0x100U ? 5U : f->reg[4] & 0x80U ? 3U : f->reg[4] & 0x40U ? 2U : f->reg[4] & 0x20U ? 1U : 0U;
}

static std_bool up(const F *f)
{
	L(L01);
	return f->cable && !(f->reg[0] & 0xc00U) && way(f) != 0U;
}

static void may_break(F *f, std_bool before)
{
	if (before && !up(f)) {
		L(L03);
		f->broke = TRUE;
	}
}

static void phy_reset(F *f)
{
	L(Y01);
	memset(f->reg, 0, sizeof(f->reg));
	memset(f->aux, 0, sizeof(f->aux));
	memset(f->shadow, 0, sizeof(f->shadow));
	f->reg[0] = 0x1140;
	f->reg[4] = 0x01e1;
	f->reg[9] = 0x0300;
	f->auxn = f->shadown = 0;
	f->broke = FALSE;
}

static uint32 phy_read(F *f, uint32 n)
{
	std_bool good = up(f);
	uint32 value = 0x7949U | (good ? 0x20U : 0U) | (good && !f->broke ? 4U : 0U);
	switch (n) {
	case 1:
		L(Y02);
		f->broke = FALSE;
		return value;
	case 2: case 3: case 15: case 5: case 6: case 10: case 25:
		L(Y03);
		return n == 2U ? PHY_ID >> 16 : n == 3U ? PHY_ID & 0xffffU : n == 15U ? 0x3000U : !good ? 0U : n == 5U ? 0x41e1U : n == 6U ? 1U : n == 10U ? 0x3800U : 0xe014U | way(f) << 8;
	case 24:
		L(Y04);
		return f->aux[f->auxn] | f->auxn;
	case 28:
		L(Y04);
		return f->shadow[f->shadown] | f->shadown << 10;
	default:
		L(Y05);
		return f->reg[n];
	}
}

static void phy_write(F *f, uint32 n, uint32 w)
{
	std_bool before = up(f);
	switch (n) {
	case 0:
		L(Y06);
		if (w & 0x8000U) {
			phy_reset(f);
			return;
		}
		f->broke |= (w & 0x200U) && before;
		f->reg[0] = (uint16)(w & ~0x200U);
		break;
	case 24:
		L(Y07);
		if ((w & 0x8007U) == 7U) {
			f->auxn = w >> 12 & 7U;
		} else {
			f->aux[w & 7U] = (uint16)(w & 0x7ff8U);
		}
		break;
	case 28:
		L(Y08);
		f->shadown = w >> 10 & 31U;
		if (w & 0x8000U) {
			f->shadow[f->shadown] = w & 0x3ffU;
		}
		break;
	default:
		L(Y09);
		if (n == 4U || (n >= 7U && n <= 9U) || (n >= 11U && n <= 13U) || n == 16U || n == 22U || n == 23U || n == 27U || n > 28U) {
			f->reg[n] = (uint16)w;
		}
		break;
	}
	may_break(f, before);
}

static void line(F *f)
{
	std_bool level = f->bits != 0U;
	L(I02);
	if (level != f->high) {
		f->high = level;
		part_output('i', level);
	}
}

static void tell(F *f, unsigned bit)
{
	L(I01);
	f->bits |= 1U << bit & ~f->mask;
	line(f);
}

static uint64 number_at(const F *f, const uint32 *base, uint32 n)
{
	return (base[0] | (uint64)base[1] << 32) + (uint64)n * (f->dma >> 30 & 1U ? 16U : 8U);
}

/* A descriptor: its two words, and the upper half of its address */
static std_bool look(const F *f, uint64 at, uint32 *w)
{
	uint8 d[12] = {0};
	if (mem_read(f->mem, at, d, f->dma >> 30 & 1U ? 12U : 8U) != 0) {
		return FALSE;
	}
	for (unsigned i = 0; i < 3U; i++) {
		w[i] = little(d + 4U * i);
	}
	return TRUE;
}

static std_bool put_word(F *f, uint64 at, uint32 w)
{
	uint8 d[4];
	set_little(d, w);
	return mem_write(f->mem, at, d, 4) == 0;
}

static void add_bytes(uint64 *count, uint32 more) { *count = *count + more > 0xffffffffffffULL ? 0xffffffffffffULL : *count + more; }

static void to_line(F *f, const uint8 *data, uint32 size)
{
	L(T07);
	if (!up(f) || size < 14U || size > (uint32)LONGEST) {
		return;
	}
	if (f->config == BUS) {
		L(T10);
		part_output('t', f->clock);
		part_output('l', ((24U + (uint64)size) * 8U * rates[BUS] + BITS_A_SECOND - 1U) / BITS_A_SECOND);
		part_output('f', sum_of(data, size));
	} else if (f->config != NO_CABLE) {
		sent(&f->link, data, size);
	}
}

static void stops(F *f, unsigned status, unsigned bit)
{
	f->txs |= 1U << status;
	tell(f, bit);
}

static void transmit(F *f)
{
	for (;;) {
		static uint8 all[129 * 0x4000];
		uint32 n = f->txn, size = 0, first = 0, w[3];
		uint64 start = number_at(f, f->txbase, n);
		L(T01);
		for (unsigned i = 0;; i++) {
			if (i == 128U) {
				L(T04);
				stops(f, 4, 6);
				return;
			}
			if (!look(f, number_at(f, f->txbase, n), w)) {
				L(T05);
				stops(f, 8, 11);
				return;
			}
			if (w[1] >> 31) {
				if (i == 0U) {
					L(T02);
					stops(f, 0, 3);
				} else {
					L(T04);
					stops(f, 4, 6);
				}
				return;
			}
			first = i == 0U ? w[1] : first;
			/* What does not fit into any frame is not read. */
			uint32 length = w[1] & 0x3fffU, room = size < LONGEST + 4U ? LONGEST + 4U - size : 0U, part = length < room ? length : room;
			if (part && mem_read(f->mem, w[0] | (uint64)w[2] << 32, all + size, part) != 0) {
				L(T05);
				stops(f, 8, 11);
				return;
			}
			L(T03);
			size += length;
			n = w[1] >> 30 & 1U ? 0U : n + 1U;
			if (w[1] >> 15 & 1U) {
				break;
			}
		}
		L(T06);
		if (first >> 16 & 1U) {
			size = size > 4U ? size - 4U : 0U;
		} else {
			while (size < 60U) {
				all[size++] = 0;
			}
		}
		L(T08);
		if (!put_word(f, start + 4U, (first & ~(1U << 29 | 1U << 27 | 1U << 26 | 7U << 20)) | 1U << 31)) {
			part_fail("it was read");
		}
		to_line(f, all, size);
		f->txn = n;
		L(T09);
		f->sent++;
		add_bytes(&f->sent_bytes, size + 4U);
		f->txs |= 32;
		tell(f, 7);
	}
}

static uint32 crc(const uint8 *data, uint32 size)
{
	uint32 rest = 0xffffffffU;
	while (size-- > 0U) {
		uint32 c = (rest ^ *data++) & 0xffU;
		for (unsigned i = 0; i < 8U; i++) {
			c = c & 1U ? c >> 1 ^ 0xedb88320U : c >> 1;
		}
		rest = rest >> 8 ^ c;
	}
	return ~rest;
}

static std_bool filter(const F *f, const uint8 *d, uint32 size, uint32 *mark)
{
	*mark = 0;
	L(R02);
	if (size > (f->cfg >> 8 & 1U ? 1532U : 1514U) && !(f->cfg >> 3 & 1U)) {
		return FALSE;
	}
	if (memcmp(d, stations[ALL], 6) == 0) {
		L(R03);
		*mark = f->cfg >> 5 & 1U ? 0U : 1U << 31;
	} else {
		uint32 group = d[0] & 1U, index = 0;
		for (unsigned i = 0; i < 4U; i++) {
			uint8 mine[8];
			set_little(mine, f->mac[i].half[0]);
			set_little(mine + 4, f->mac[i].half[1]);
			if (f->mac[i].used && memcmp(mine, d, 6) == 0) {
				L(R04);
				*mark = 1U << 27 | i << 25;
			}
		}
		for (unsigned k = 0; k < 6U; k++) {
			for (unsigned j = k; j < 48U; j += 6U) {
				index ^= (uint32)(d[j / 8U] >> j % 8U & 1) << k;
			}
		}
		if ((f->cfg >> (group ? 6 : 7) & 1U) && ((f->hash[0] | (uint64)f->hash[1] << 32) >> index & 1U)) {
			L(R05);
			*mark |= group ? 1U << 30 : 1U << 29;
		}
	}
	if (*mark == 0U) {
		L(R06);
		return f->cfg >> 4 & 1U;
	}
	return TRUE;
}

enum { TAKEN, LOST, WAITS };

/* A frame of the other end, with room behind it */
static int receive(F *f, uint8 *d, uint32 *length, std_bool again)
{
	uint32 size = *length, mark, n = f->rxn, w[32][3], all, one = f->dma >> 16 & 0xffU, skip = f->cfg >> 14 & 3U, count = 0;
	uint64 at[32];
	L(R01);
	while (size < 60U) {
		d[size++] = 0;
	}
	*length = size;
	if (!up(f) || !filter(f, d, size, &mark)) {
		return LOST;
	}
	all = size;
	if (!(f->cfg >> 17 & 1U)) {
		L(R07);
		set_little(d + size, crc(d, size));
		all += 4U;
	}
	L(R08);
	one = one ? one * 64U : 64U;
	for (uint32 room = 0; room < skip + all; room += one, count++) {
		at[count] = number_at(f, f->rxbase, n);
		if (!look(f, at[count], w[count])) {
			goto no_memory;
		}
		if (w[count][0] & 1U) {
			L(R09);
			if (!again) {
				f->rxs |= 1;
				f->no_room++;
				tell(f, 2);
			}
			return WAITS;
		}
		n = w[count][0] & 2U ? 0U : n + 1U;
	}
	for (uint32 i = 0, done = 0; i < count; i++) {
		uint32 before = i == 0U ? skip : 0U, part = one - before < all - done ? one - before : all - done;
		uint64 to = ((w[i][0] & ~3U) | (uint64)w[i][2] << 32) + before;
		L(R10);
		if (mem_write(f->mem, to, d + done, part) != 0) {
			goto no_memory;
		}
		done += part;
		if (!put_word(f, at[i] + 4U, (i == 0U ? 1U << 14 : 0U) | (i + 1U == count ? 1U << 15 | mark | all : 0U)) || !put_word(f, at[i], w[i][0] | 1U)) {
			part_fail("it was read");
		}
	}
	L(R11);
	f->rxn = n;
	f->came++;
	add_bytes(&f->came_bytes, size + 4U);
	f->rxs |= 2;
	tell(f, 1);
	return TAKEN;
no_memory:
	L(R12);
	f->rxs |= 8;
	tell(f, 11);
	return LOST;
}

static uint64 tick(F *f)
{
	uint8 d[LONGEST + 4];
	std_bool before;
	if (f->config == NO_CABLE || f->config == BUS) {
		L(P01);
		return ATHRILL_DEVICE_NO_EVENT;
	}
	if (f->clock < f->poll) {
		return f->poll - f->clock;
	}
	L(P02);
	f->poll = f->clock + polls[f->config];
	before = up(f);
	L(L02);
	f->cable = f->link.up;
	may_break(f, before);
	if (!(f->ctl & RECEIVES)) {
		L(P03);
		f->link.count = 0;
	}
	while (f->ctl & RECEIVES) {
		uint32 size = f->held;
		L(P04);
		if (size) {
			memcpy(d, f->hold, size);
		} else {
			size = next_frame(&f->link, d);
		}
		if (size == 0U) {
			break;
		}
		std_bool again = f->held != 0U;
		f->held = 0;
		if (receive(f, d, &size, again) == WAITS && !(f->dma >> 24 & 1U)) {
			L(P05);
			f->held = size;
			memcpy(f->hold, d, size);
			break;
		}
	}
	return polls[f->config];
}

static void from_bus(F *f, uint64 frame)
{
	static uint8 d[2 * LONGEST];
	uint32 size = make_frame(frame, d);
	if (!(f->ctl & RECEIVES) || size > (uint32)LONGEST) {
		L(B02);
		return;
	}
	L(B01);
	(void)receive(f, d, &size, FALSE);
}

static void reset(F *f)
{
	F old;
	memcpy(&old, f, sizeof(old));
	L(Z01);
	memset(f, 0, sizeof(*f));
	memcpy(f->mem, old.mem, MEM);
	f->config = old.config;
	f->link = old.link;
	f->clock = old.clock;
	f->noted = old.noted;
	f->cfg = 0x280000;
	f->dma = 0x20784;
	f->mask = 0x3fffffff;
	memcpy(f->kept, kept_first, sizeof(kept_first));
	L(Z02);
	f->cable = old.cable || f->config == BUS;
	phy_reset(f);
	if (f->config == BUS) {
		part_output('s', 0);
	}
	part_output('i', 0);
}

static uint32 *plain(F *f, uint32 at)
{
	for (unsigned i = 0; i < 6U; i++) {
		if (kept_at[i] == at) {
			return &f->kept[i];
		}
	}
	return at == 4U ? &f->cfg : at == 0x10U ? &f->dma : at == 0x80U ? &f->hash[0] : at == 0x84U ? &f->hash[1] : at == 0x4c8U ? &f->txbase[1] : at == 0x4d4U ? &f->rxbase[1] : NULL;
}

static uint32 taken(uint32 *count)
{
	uint32 value = *count;
	*count = 0;
	return value;
}

static uint32 read_register(F *f, uint32 at)
{
	static const uint32 fixed[][2] = {{0xfc, 0x70109}, {0x280, 0x450011d}, {0x284, 0x73013fff}, {0x290, 0x402f2644}, {0x294, 0x800000}};
	uint64 *bytes = at == 0x100U || at == 0x104U ? &f->sent_bytes : &f->came_bytes, value = *bytes;
	for (unsigned i = 0; i < PART_COUNT(fixed); i++) {
		if (fixed[i][0] == at) {
			L(A04);
			return fixed[i][1];
		}
	}
	switch (at) {
	case 0x100: case 0x150:
		L(A06);
		*bytes = value >> 32 << 32;
		return (uint32)value;
	case 0x104: case 0x154:
		L(A06);
		*bytes = (uint32)value;
		return (uint32)(value >> 32);
	case 0x108: L(A06); return taken(&f->sent);
	case 0x158: L(A06); return taken(&f->came);
	case 0x1a0: L(A06); return taken(&f->no_room);
	case 8: L(A03); return 4;
	default: break;
	}
	L(A02);
	if (plain(f, at) != NULL) {
		return *plain(f, at);
	}
	if (at >= 0x88U && at < 0xa8U) {
		return f->mac[(at - 0x88U) / 8U].half[at / 4U % 2U];
	}
	switch (at) {
	case 0: return f->ctl;
	case 0x14: return f->txs;
	case 0x18: return (uint32)number_at(f, f->rxbase, f->rxn);
	case 0x1c: return (uint32)number_at(f, f->txbase, f->txn);
	case 0x20: return f->rxs;
	case 0x24: return f->bits;
	case 0x30: return f->mask;
	case 0x34: return f->man;
	default: L(A05); return 0;
	}
}

static void write_register(F *f, uint32 at, uint32 w)
{
	if (plain(f, at) != NULL) {
		L(W05);
		*plain(f, at) = w;
		if (at == 0x10U && w & (1U << 11 | 1U << 28 | 1U << 29)) {
			L(W11);
			f->noted = TRUE;
		}
		return;
	}
	if (at >= 0x88U && at < 0xa8U) {
		uint32 half = at / 4U % 2U;
		L(W10);
		f->mac[(at - 0x88U) / 8U].half[half] = half ? w & 0xffffU : w;
		f->mac[(at - 0x88U) / 8U].used = half != 0U;
		return;
	}
	switch (at) {
	case 0: {
		uint32 before = f->ctl;
		L(W01);
		f->ctl = w & 0x1ffffffU & ~(1U | 1U << 5 | 1U << 6 | 15U << 9 | 3U << 13 | 1U << 17 | 1U << 18);
		if (w >> 5 & 1U) {
			f->sent = f->came = f->no_room = 0;
			f->sent_bytes = f->came_bytes = 0;
		}
		L(W02);
		f->txn = w & SENDS ? f->txn : 0U;
		f->held = !(w & RECEIVES) || w >> 18 & 1U ? 0U : f->held;
		if (f->config == BUS && (before ^ w) & RECEIVES) {
			L(W03);
			part_output('s', w & RECEIVES ? 1 : 0);
		}
		if (w >> 9 & 1U && w & SENDS) {
			L(W04);
			transmit(f);
		}
		break;
	}
	case 0x14: L(W06); f->txs &= ~w; break;
	case 0x20: L(W06); f->rxs &= ~w; break;
	case 0x24: L(W06); f->bits &= ~w; line(f); break;
	case 0x28: L(W07); f->mask &= ~w; break;
	case 0x2c: L(W07); f->mask |= w & 0x3fffffffU; break;
	case 0x1c: L(W08); f->txbase[0] = w & ~3U; f->txn = 0; break;
	case 0x18:
		L(W09);
		if (!(f->ctl & RECEIVES)) {
			f->rxbase[0] = w & ~3U;
			f->rxn = 0;
		}
		break;
	case 0x34: {
		uint32 clause = w >> 30 & 1U, way_of = w >> 28 & 3U, n = w >> 18 & 31U;
		std_bool heard = f->ctl & MDIO && (w >> 23 & 31U) == (uint32)PHY;
		L(M01);
		f->man = w;
		if (clause && way_of == 1U) {
			L(M03);
			if (heard) {
				phy_write(f, n, w & 0xffffU);
			}
		} else if (clause && way_of == 2U) {
			L(M02);
			f->man = (w & 0xffff0000U) | (heard ? phy_read(f, n) : 0xffffU);
		} else if (clause || way_of > 1U) {
			L(M04);
			f->man = w | 0xffffU;
		}
		tell(f, 0);
		break;
	}
	default: L(W12); break;
	}
}

static void start(void *context, unsigned number)
{
	F *f = context;
	f->config = number;
	rings(f->mem, 1);
	reset(f);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 at = (uint32)e->a & 0xffffU, size = (uint32)(e->a >> 16);
	(void)known;
	f->clock = clock;
	if (drives(f->mem, e)) {
		return 0;
	}
	switch (e->op) {
	case READ: case WRITE:
		if (size != 4U || at % 4U || at >= 0x4000U) {
			L(A01);
			return UINT64_MAX;
		}
		if (e->op == WRITE) {
			std_bool before = f->high;
			write_register(f, at, (uint32)e->b);
			if (before != f->high) {
				part_output('b', 1);
			}
			return 0;
		}
		return read_register(f, at);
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
	part_x(to, "irq_level", f->high);
	part_x(to, "control", f->ctl);
	part_x(to, "config", f->cfg);
	part_x(to, "dma", f->dma);
	part_x(to, "tx_status", f->txs);
	part_x(to, "rx_status", f->rxs);
	part_x(to, "interrupts", f->bits);
	part_x(to, "mask", f->mask);
	part_x(to, "management", f->man);
	for (unsigned i = 0; i < 2U; i++) {
		part_x(to, "rx_base", f->rxbase[i]);
		part_x(to, "tx_base", f->txbase[i]);
		part_x(to, "hash", f->hash[i]);
	}
	part_x(to, "rx_next", f->rxn);
	part_x(to, "tx_next", f->txn);
	for (unsigned i = 0; i < 8U; i++) {
		part_x(to, "address", f->mac[i / 2U].half[i % 2U]);
	}
	for (unsigned i = 0; i < 4U; i++) {
		part_x(to, "address_used", f->mac[i].used);
	}
	for (unsigned i = 0; i < 6U; i++) {
		part_x(to, "kept", f->kept[i]);
	}
	part_x(to, "tx_frames", f->sent);
	part_x(to, "tx_bytes", f->sent_bytes);
	part_x(to, "rx_frames", f->came);
	part_x(to, "rx_bytes", f->came_bytes);
	part_x(to, "no_buffer", f->no_room);
	part_x(to, "told_not_there", f->noted);
	if (polled(f)) {
		part_x(to, "next_poll", f->poll);
	} else {
		part_x_any(to, "next_poll");
	}
	part_x(to, "held", f->held);
	part_x_bytes(to, "held_frame", f->hold, f->held);
	for (unsigned i = 0; i < 32U; i++) {
		part_x(to, "registers", f->reg[i]);
	}
	for (unsigned i = 0; i < 8U; i++) {
		part_x(to, "aux", f->aux[i]);
	}
	part_x(to, "aux_select", f->auxn);
	for (unsigned i = 0; i < 32U; i++) {
		part_x(to, "shadow", f->shadow[i]);
	}
	part_x(to, "shadow_select", f->shadown);
	part_x(to, "cable", f->cable);
	part_x(to, "link_lost", f->broke);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 held = part_value(saved, "held");
	PART_CHECK(part_value(saved, "irq_level") == (part_value(saved, "interrupts") != 0U), "C01");
	PART_CHECK(held == 0U || (held >= 60U && held <= 1518U && (part_value(saved, "control") & RECEIVES)), "C02");
	PART_CHECK(!polled(f) || part_value(saved, "next_poll") <= clock + polls[f->config], "C03");
	PART_CHECK(polled(f) || (part_value(saved, "cable") == (f->config == BUS) && held == 0U), "C04");
}

static uint64 due(const void *context)
{
	const F *f = context;
	return polled(f) ? f->poll : PART_NO_CLOCK;
}

/* A register access of 4 bytes, and a frame on MDIO */
#define AT4(offset) ((offset) | 4U << 16)
#define MDIO_READ(phy, n) (6U << 28 | (uint32)(phy) << 23 | (uint32)(n) << 18 | 2U << 16)
#define MDIO_WRITE(phy, n, w) (5U << 28 | (uint32)(phy) << 23 | (uint32)(n) << 18 | 2U << 16 | (w))
enum { CTL_ON = RECEIVES | SENDS | MDIO, START = 1 << 9 };

static PartEvent any_register(PartRandom *random, const F *f)
{
	static const uint32 offsets[] = {0, 4, 8, 0xc, 0x10, 0x14, 0x18, 0x1c, 0x20, 0x24, 0x28, 0x2c, 0x30, 0x34, 0x38, 0x3c, 0x40, 0x44, 0x48, 0x54, 0x80, 0x84,
		0x88, 0x8c, 0x90, 0x94, 0x98, 0x9c, 0xa0, 0xa4, 0xfc, 0x100, 0x104, 0x108, 0x150, 0x154, 0x158, 0x1a0, 0x280, 0x284, 0x290, 0x294, 0x400, 0x4c8, 0x4d4, 0x3ffc};
	uint32 at = PART_PICK(random, offsets), low = part_random(random, 1U << 16), w = part_random(random, 1U << 16) << 16 | low;
	if (part_random(random, 100) == 0U) {
		int op = part_random(random, 2) ? READ : WRITE;
		return (PartEvent){op, part_random(random, 2) ? at | 2U << 16 : AT4(at + 2U), w};
	}
	if (part_random(random, 2)) {
		return (PartEvent){READ, AT4(at), 0};
	}
	switch (at) {
	case 0: w = (part_random(random, 8) ? CTL_ON : (w & 0x1eU)) | (w & 0x40000U && w & 0x200000U ? 0x40020U : 0U); break;
	case 4: w = (f->cfg & 0x1c0000U) | (w & 0x2c1f8U); break;
	case 0x10: w = (f->dma & 1U << 30) | (w & 0x01000000U && w & 0x2000000U ? 1U << 24 : 0U) | (w & 7U ? 24U : w >> 4 & 7U) << 16 | (w & 0xf000U ? 0U : 0x800U); break;
	case 0x18: case 0x1c: case 0x4c8: case 0x4d4: at = 0x24; break;	/* the rings stay where they are */
	case 0x2c: w &= w >> 5; break;
	case 0x88: case 0x90: case 0x98: case 0xa0: w = little(stations[w % TOS]); break;
	case 0x8c: case 0x94: case 0x9c: case 0xa4: w = stations[w % TOS][4] | (uint32)stations[w % TOS][5] << 8 | (w & 0x10000U); break;
	default: break;
	}
	return (PartEvent){WRITE, AT4(at), w};
}

static PartEvent any_mdio(PartRandom *random)
{
	uint32 w = part_random(random, 1U << 16), n = part_random(random, 32), phy = part_random(random, 20) ? (uint32)PHY : 7U, what = part_random(random, 40);
	if (what == 0U) {
		return (PartEvent){WRITE, AT4(0x34), (w << 16 & 0x3fff0000U) | w};	/* clause 45 */
	}
	if (what == 1U) {
		return (PartEvent){WRITE, AT4(0x34), MDIO_READ(phy, n) | 1U << 28 | w};
	}
	n = what < 8U ? 24U : what < 14U ? 28U : what < 18U ? 1U : n;
	if (what % 2U) {
		return (PartEvent){WRITE, AT4(0x34), MDIO_READ(phy, n)};
	}
	switch (n) {
	case 0: w = part_random(random, 5) ? 0x1140U | (w & 0x200U) : w & 0xff40U; break;
	case 4: w = part_random(random, 3) ? 0x1e1U : w; break;
	case 9: w = part_random(random, 3) ? 0x300U : w; break;
	case 24: w = w & 0x4000U ? (w & 0x7000U) | 7U : w; break;
	default: break;
	}
	return (PartEvent){WRITE, AT4(0x34), MDIO_WRITE(phy, n, w)};
}

static uint32 busy(const F *f, uint32 ring, uint32 word, uint32 bit)
{
	uint32 count = 0;
	for (uint32 i = 0; i < SLOTS; i++) {
		count += !(little(slot_at((uint8 *)f->mem, ring, i) + word) >> bit & 1U);
	}
	return count;
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 sizes[] = {14, 59, 60, 61, 300, 640}, lengths[] = {14, 60, 61, 700, 1514, 1518};
	const F *f = context;
	uint32 what = part_random(random, 200);
	/* A driver that lost its rings, or was reset, begins as at the start. */
	if (f->txbase[0] != TX_RING) {
		return (PartEvent){WRITE, AT4(0x1c), TX_RING};
	}
	if (f->txbase[1] != HIGH) {
		return (PartEvent){WRITE, AT4(0x4c8), HIGH};
	}
	if (f->rxbase[1] != HIGH) {
		return (PartEvent){WRITE, AT4(0x4d4), HIGH};
	}
	if (!(f->dma >> 30 & 1U)) {
		return (PartEvent){WRITE, AT4(0x10), 1U << 30 | 24U << 16};
	}
	if (what < 1U) {
		return (PartEvent){RESET, 0, 0};
	}
	if (what < 3U) {	/* the driver loses its place */
		return (PartEvent){RINGS, 1, 0};
	}
	if (what < 10U) {
		return (PartEvent){PLUG, part_random(random, 4) != 0U, 0};
	}
	if (what < 50U) {
		uint32 length = part_random(random, 12) || f->config != BUS ? PART_PICK(random, lengths) : 1519U, to = part_random(random, TOS), first = part_random(random, 256);
		return (PartEvent){ARRIVES, FRAME(to, length, first), 0};
	}
	if (what < 75U && busy(f, TX_RING, 4, 31) < 5U) {
		uint32 shape = part_random(random, 30) ? part_random(random, WITH_FCS + 1) : part_random(random, SHAPES);
		uint32 size = part_random(random, 40) ? PART_PICK(random, sizes) : part_random(random, 2) ? 3U : 2000U, first = part_random(random, 256);
		return (PartEvent){SEND, CHAIN(shape, size), first};
	}
	if (what < 100U && busy(f, RX_RING, 0, 0) < 6U) {
		return (PartEvent){ROOM, part_random(random, 40) == 0U, 0};
	}
	if (what < 125U) {
		return (PartEvent){WRITE, AT4(0), CTL_ON | START};
	}
	if (what < 150U) {
		return any_mdio(random);
	}
	if (what < 158U) {
		return (PartEvent){WRITE, AT4(part_random(random, 2) ? 0x24 : 0x28), 0xffffffffU};
	}
	return any_register(random, f);
}

/* F01 to F13 of the document */
#define WR(offset, w) {0, {WRITE, AT4(offset), w}, 0, NULL}
#define WX(offset, w, outputs) {0, {WRITE, AT4(offset), w}, 0, outputs}
#define RD(offset, value) {0, {READ, AT4(offset), 0}, (int64_t)(value), ""}
#define PR(n, value) {0, {WRITE, AT4(0x34), MDIO_READ(PHY, n)}, 0, NULL}, RD(0x34, MDIO_READ(PHY, n) | (value))
#define PW(n, w) {0, {WRITE, AT4(0x34), MDIO_WRITE(PHY, n, w)}, 0, NULL}
#define CABLE_IS(up) {0, {PLUG, up, 0}, 0, ""}
#define T(wait, answer, outputs) {wait, {TICK, 0, 0}, (int64_t)(answer), outputs}
#define TO(shape, size, first) {0, {SEND, CHAIN(shape, size), first}, 0, ""}
#define FILL {0, {ROOM, 0, 0}, 0, ""}
#define IN(to, length, first) {0, {ARRIVES, FRAME(to, length, first), 0}, 0, ""}
#define ON_BUS(to, length, first, outputs) {0, {ARRIVES, FRAME(to, length, first), 0}, 0, outputs}
#define CFG_ON 0x000a0180U	/* 1536 bytes, the check sequence goes */
#define SET_UP WR(0x1c, TX_RING), WR(0x4c8, HIGH), WR(0x18, RX_RING), WR(0x4d4, HIGH), WR(0x10, 1U << 30 | 24U << 16), WR(4, CFG_ON), \
	WR(0x88, 2), WR(0x8c, 0x700), WR(0, CTL_ON), WR(0x28, 0x8ce)
#define GO(outputs) WX(0, CTL_ON | START, outputs)
#define ACKED WX(0x24, 0xffffffffU, "i0 b1")
#define PLUGGED CABLE_IS(1), T(0, 100, "")
static const PartStep f01[] = {
	RD(0, 0), RD(4, 0x280000), RD(8, 4), RD(0x10, 0x20784), RD(0x14, 0), RD(0x18, 0), RD(0x1c, 0), RD(0x20, 0), RD(0x24, 0), RD(0x28, 0), RD(0x2c, 0), RD(0x30, 0x3fffffff),
	RD(0x34, 0), RD(0x3c, 0xffff), RD(0x40, 0xfff), RD(0x44, 0xfff), RD(0x48, 0x3fff), RD(0x54, 0x101), RD(0xfc, 0x70109), RD(0x294, 0x800000), RD(0x400, 0)
};
static const PartStep f02[] = {
	WR(0, 0xffffffffU), RD(0, 0x01f9819e), WR(0, 0), {0, {READ, 2U << 16, 0}, -1, ""}, {0, {WRITE, AT4(2), 0}, -1, ""}, {0, {READ, AT4(0x4000), 0}, -1, ""},
	WX(0x28, 1, ""), RD(0x30, 0x3ffffffe), WX(0x2c, 0xffffffffU, ""), RD(0x30, 0x3fffffff), WR(0xc, 5), RD(0xc, 5), WR(0x88, 0x12345678), RD(0x88, 0x12345678),
	WR(0x8c, 0x1abcd), RD(0x8c, 0xabcd), WR(0x18, 0x47), RD(0x18, 0x44), WR(0, RECEIVES), WR(0x18, 0x80), RD(0x18, 0x44), WR(0x400, 9), RD(0x400, 0), WR(0x10, 0x800), WR(0x10, 0x800)
};
static const PartStep f03[] = {	/* the PHY */
	PR(2, 0xffff), WR(0, MDIO), PR(2, 0x600d), PR(3, 0x84a2), PR(1, 0x7949), PR(5, 0), PLUGGED, PR(1, 0x796d), PR(5, 0x41e1), PR(10, 0x3800), PR(25, 0xe714), PR(15, 0x3000),
	{0, {WRITE, AT4(0x34), MDIO_READ(2, 2)}, 0, NULL}, RD(0x34, MDIO_READ(2, 2) | 0xffff), PW(9, 0), PR(25, 0xe514), PW(4, 0x81), PR(25, 0xe314), PW(4, 0x41), PR(25, 0xe214), PW(4, 0x21),
	PR(25, 0xe114), PW(4, 1), PR(1, 0x7949), PW(0, 0x2100), PR(25, 0xe514), PW(0, 0x940), PR(25, 0), PW(0, 0x8000), PR(0, 0x1140), PR(9, 0x300), PW(0, 0x1340), PR(0, 0x1140), PR(1, 0x7969), PR(1, 0x796d),
	CABLE_IS(0), T(100, 100, ""), CABLE_IS(1), T(100, 100, ""), PR(1, 0x7969), PR(1, 0x796d), PW(24, 0x7007), PR(24, 7), PW(24, 0xf1e7), PR(24, 0x71e7), PW(28, 0x8e00), PR(28, 0xe00), PW(28, 0x400), PR(28, 0x400),
	{0, {WRITE, AT4(0x34), 0x12345678}, 0, NULL}, RD(0x34, 0x12345678), {0, {WRITE, AT4(0x34), 0x32345678}, 0, NULL}, RD(0x34, 0x3234ffff)
};
static const PartStep f04[] = {	/* sent */
	PLUGGED, SET_UP, TO(PLAIN, 60, 2), GO(NULL), RD(0x14, 0x21), RD(0x24, 0x88), RD(0x1c, TX_RING + 16), ACKED, TO(SPLIT, 100, 2), TO(PLAIN, 14, 4), TO(WITH_FCS, 64, 6), GO(NULL), RD(0x1c, TX_RING + 80),
	RD(0x108, 4), RD(0x100, 64 + 104 + 64 + 64), RD(0x100, 0), RD(0x104, 0), TO(PLAIN, 60, 1), TO(PLAIN, 60, 3), TO(PLAIN, 60, 5), GO(NULL), RD(0x1c, TX_RING), TO(PLAIN, 640, 5), TO(WITH_FCS, 3, 0), GO(NULL), RD(0x1c, TX_RING + 32),
	CABLE_IS(0), T(100, 100, ""), TO(PLAIN, 60, 0), GO(NULL), WR(0, MDIO), RD(0x1c, TX_RING), GO("")
};
static const PartStep f05[] = {	/* it stops */
	PLUGGED, SET_UP, TO(HALF, 90, 1), GO("i1 b1"), RD(0x14, 1), WR(0x14, 1), RD(0x14, 0), ACKED, TO(DONE, 0, 1), GO(NULL), RD(0x1c, TX_RING + 32), WR(0x24, 0xffffffffU), TO(NO_END, 60, 0), GO(NULL), RD(0x14, 0x31),
	RD(0x1c, TX_RING + 32), {0, {RINGS, 1, 0}, 0, ""}, WR(0x1c, TX_RING), TO(ENDLESS, 1, 0), GO(NULL), RD(0x1c, TX_RING), {0, {RINGS, 1, 0}, 0, ""}, TO(FAR, 60, 0), GO(NULL), RD(0x14, 0x131), WR(0x1c, MEM), GO(NULL)
};
static const PartStep f06[] = {	/* received */
	PLUGGED, SET_UP, FILL, FILL, IN(FIRST, 14, 1), IN(ALL, 1518, 2), T(100, 100, NULL), RD(0x24, 2), RD(0x20, 2), RD(0x18, 32), RD(0x158, 2), RD(0x150, 64 + 1522), ACKED, WR(0x10, 1U << 30 | 2U << 16), WR(4, 0x8180),
	FILL, FILL, FILL, FILL, FILL, FILL, FILL, FILL, IN(FIRST, 700, 9), T(100, 100, NULL), RD(0x18, 0), WR(0x10, 1U << 30), IN(FIRST, 60, 9), T(100, 100, NULL), RD(0x18, 32), {0, {ROOM, 1, 0}, 0, ""},
	{0, {RINGS, 1, 0}, 0, ""}, {0, {ROOM, 0, 0}, 0, ""}, {0, {ROOM, 0, 0}, 0, ""}, {0, {ROOM, 1, 0}, 0, ""}, FILL, IN(FIRST, 60, 1), T(100, 100, NULL), RD(0x20, 0xa), WR(0, CTL_ON & ~RECEIVES), WR(0x18, MEM), WR(0, CTL_ON), IN(FIRST, 60, 1), T(100, 100, NULL)
};
static const PartStep f07[] = {	/* the filter */
	PLUGGED, SET_UP, FILL, FILL, FILL, FILL, FILL, FILL, WR(4, CFG_ON | 0x20), IN(ALL, 60, 1), IN(STRANGER, 60, 1), IN(GROUP, 60, 1), T(100, 100, ""), WR(4, CFG_ON & ~0x100U), IN(ALL, 1515, 1), IN(SECOND, 60, 1), T(100, 100, ""),
	WR(0x98, 0x87654321), IN(SECOND, 60, 1), T(100, 100, ""), WR(0x9c, 0xcba9), IN(SECOND, 60, 1), T(100, 100, NULL), WR(0x80, 0xffffffffU), WR(0x84, 0xffffffffU), IN(STRANGER, 60, 1), T(100, 100, NULL), WR(4, CFG_ON | 0x40),
	IN(GROUP, 60, 1), T(100, 100, NULL), WR(4, 0x20018), WR(0x80, 0), WR(0x84, 0), IN(GROUP, 1518, 1), T(100, 100, NULL), RD(0x158, 4),
	WR(4, CFG_ON), WR(0xa0, 0x07080904), WR(0xa4, 0x506), IN(STRANGER, 60, 1), T(100, 100, NULL), RD(0x158, 1)
};
static const PartStep f08[] = {	/* no buffer */
	PLUGGED, SET_UP, IN(FIRST, 60, 1), IN(FIRST, 61, 2), T(100, 100, "i1"), RD(0x20, 1), RD(0x24, 4), ACKED, T(100, 100, ""), RD(0x1a0, 1), FILL, T(50, 50, ""), T(50, 100, NULL), RD(0x158, 1), RD(0x1a0, 1), WR(0, CTL_ON | 1U << 18), FILL, T(100, 100, ""),
	IN(FIRST, 60, 3), IN(FIRST, 60, 3), WR(0x10, 1U << 30 | 1U << 24 | 24U << 16), T(100, 100, NULL), T(100, 100, ""), RD(0x1a0, 1), RD(0x158, 1), WR(0, MDIO), IN(FIRST, 60, 3), T(100, 100, ""), WR(0, CTL_ON), T(100, 100, "")
};
static const PartStep f09[] = {	/* the line */
	PLUGGED, SET_UP, WR(0x2c, 0xffffffffU), TO(PLAIN, 60, 0), GO(NULL), RD(0x24, 0), WX(0x28, 0x80, ""), TO(PLAIN, 60, 0), GO(NULL), RD(0x24, 0x80), WX(0x2c, 0x80, ""), RD(0x24, 0x80), WX(0x24, 1, ""), ACKED,
	WX(0x28, 1, ""), WX(0x34, MDIO_READ(PHY, 0), "i1 b1")
};
static const PartStep f10[] = {	/* a bus */
	WX(0, RECEIVES, "s1"), WX(0, 0, "s0"), WX(0, MDIO, ""), PR(1, 0x796d), WR(0x1c, TX_RING), WR(0x4c8, HIGH), WR(0x18, RX_RING), WR(0x4d4, HIGH), WR(0x10, 1U << 30 | 24U << 16), WR(4, CFG_ON), WR(0, CTL_ON), WR(0x28, 6),
	TO(PLAIN, 60, 1), GO(NULL), FILL, ON_BUS(ALL, 60, 1, NULL), RD(0x24, 2), ACKED, ON_BUS(ALL, 60, 1, "i1"), RD(0x1a0, 1), FILL, ON_BUS(ALL, 1519, 1, ""), WX(0, MDIO, "s0"), ON_BUS(ALL, 60, 1, ""), T(0, -1, "")
};
static const PartStep f11[] = {SET_UP, TO(PLAIN, 60, 1), GO(NULL), RD(0x14, 0x21), PR(1, 0x7949), T(0, -1, "")};	/* no cable */
static const PartStep f12[] = {CABLE_IS(1), SET_UP, FILL, IN(FIRST, 60, 1), T(1, 1, NULL), RD(0x24, 2)};	/* a slow clock */
static const PartStep f13[] = {	/* 32-bit addresses */
	{0, {RINGS, 0, 0}, 0, ""}, PLUGGED, SET_UP, WR(0x4c8, 0), WR(0x4d4, 0), WR(0x10, 24U << 16), TO(SPLIT, 100, 1), GO(NULL), RD(0x1c, TX_RING + 16), FILL, FILL, IN(FIRST, 60, 1), IN(FIRST, 300, 1), T(100, 100, NULL), RD(0x18, 16)
};
static const PartScript scripts[] = {
	PART_SCRIPT("F01", CABLE, f01), PART_SCRIPT("F02", CABLE, f02), PART_SCRIPT("F03", CABLE, f03), PART_SCRIPT("F04", CABLE, f04), PART_SCRIPT("F05", CABLE, f05),
	PART_SCRIPT("F06", CABLE, f06), PART_SCRIPT("F07", CABLE, f07), PART_SCRIPT("F08", CABLE, f08), PART_SCRIPT("F09", CABLE, f09), PART_SCRIPT("F10", BUS, f10),
	PART_SCRIPT("F11", NO_CABLE, f11), PART_SCRIPT("F12", SLOW, f12), PART_SCRIPT("F13", CABLE, f13)
};

static uint32 tx_word(const F *f, uint32 n) { return little(slot_at((uint8 *)f->mem, TX_RING, n % SLOTS) + 4); }
static std_bool in_middle(const F *f) { return f->ctl & SENDS && tx_word(f, f->txn) >> 31 == 1U && tx_word(f, f->txn + 1U) >> 31 == 0U; }
#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->held != 0U && f->link.count != 0U)
AT(s02, in_middle(f))
AT(s03, f->txs >> 4 & 1U && f->txn != 0U)
AT(s04, f->ctl & SENDS && tx_word(f, f->txn) >> 31 == 0U)
AT(s05, f->bits >> 1 & 1U && f->rxn != 0U)
AT(s06, f->sent > SLOTS && f->came > SLOTS)
AT(s07, f->cable != f->link.up && polled(f))
AT(s08, f->broke && f->cable)
AT(s09, f->auxn != 0U && f->shadown != 0U)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}
};

static std_bool quiet(const void *context) { return !((const F *)context)->high; }
static std_bool holds(const void *context) { return ((const F *)context)->held != 0U; }
static std_bool on_bus(const void *context) { return ((const F *)context)->config == BUS; }
static const PartBad bad[] = {
	{"C01", "irq_level", 1, quiet}, {"C02", "held", 59, holds}, {"C03", "next_poll", UINT64_MAX, polled}, {"C04", "cable", 0, on_bus}
};

static unsigned connections;
static void outside(void *context, const char *kind, const char *need)
{
	(void)context;
	connections += strcmp(kind, "Ethernet over TCP") == 0 && strcmp(need, "DEVICE_CONFIG_ETHERNET_TCP_PORT") == 0;
}

/* What cannot be made or connected, and what is told before a save */
static void more(void)
{
	static const Setup wrong[] = {
		{CABLE, "", 1, 0x4000, 1}, {CABLE, "x", 1, 0x4000, 1}, {CABLE, "0", 1, 0x4000, 1}, {CABLE, "65536", 1, 0x4000, 1}, {CABLE, "80 ", 1, 0x4000, 1},
		{CABLE, "80", 1, 0x4000, 1}, {BUS, NULL, 0, 0x4000, 1}, {CABLE, "5555", 1, 0xffc, 1}, {CABLE, "5555", 1, 0x4000, 32}
	};
	AthrillStateIo io = {.abi = ATHRILL_STATE_ABI, .struct_size = sizeof(io), .mode = ATHRILL_STATE_ASK, .outside = outside};
	std_bool connected;
	for (size_t i = 0; i < PART_COUNT(wrong); i++) {
		World *w = create_world(&wrong[i], &connected);
		if (connected) {
			part_fail("it connects");
		}
		if (w != NULL) {
			close_world(w);
		}
	}
	for (unsigned config = 0; config < CONFIG_COUNT; config++) {
		World *w = open_world(config, FALSE);
		connections = 0;
		model->state->ask(w->mac, &io);
		if (connections != (config == CABLE || config == SLOW)) {
			part_fail("the cable is not told");
		}
		close_world(w);
	}
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 50, 100};
	static const PartStep begin[] = {CABLE_IS(1), SET_UP, {0, {ROOM, 0, 0}, 0, ""}, {0, {ROOM, 0, 0}, 0, ""}};
	static const char *const checks[] = {"told_not_there", NULL};	/* only for a note */
	static const char *const each[] = {"rx_base", "tx_base", "hash", "address", "address_used", "kept", NULL};
	const PartCheck check = {
		.name = "cadence-gem", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world, .instance = instance,
		.model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due, .conditions = conditions,
		.lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments,
		.moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad), .checks = checks, .each = each, .more = more
	};
	return part_check_main(&check, argc, argv);
}
