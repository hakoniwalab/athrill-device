/* docs/design/state/stm32-i2c.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, RESET, READ, READ_NULL, WRITE, HANDLER, REPLY };
enum { ALL_WELL, NO_ADDRESS, NO_MESSAGE };	/* REPLY: what the chips refuse from now on */
enum { FOUR_CHIPS, EIGHT_CHIPS, CONFIG_COUNT };
enum { N2 = 1, N3 = 2, N4 = 4, N5 = 8, N6 = 16, N7 = 32, N8 = 64, N9 = 128, N10 = 256, N11 = 512 };
enum { BASE = 0x40005c00, CHIPS = 8, QUEUE = 600, KEPT = 256, NONE = CHIPS };

/* In the order of the addresses. A chip takes bytes, or whole messages. */
typedef struct {
	unsigned count;
	struct { uint32 address; std_bool messages; } chip[CHIPS];
} P;
static const P parameters[CONFIG_COUNT] = {
	{4, {{0x0e, FALSE}, {0x50, TRUE}, {0x51, TRUE}, {0x72, FALSE}}},
	{8, {{0, FALSE}, {0x0e, FALSE}, {0x1e, TRUE}, {0x50, TRUE}, {0x51, TRUE}, {0x72, FALSE}, {0x76, FALSE}, {0x7f, TRUE}}}
};

/* What a chip is told. A chip at address a answers a, a + 1, ... */

static uint32 tell_message(uint32 address, const uint8 *data, uint32 size, std_bool read, std_bool last, uint8 *next, unsigned reply)
{
	uint32 sum = 0;
	part_output('m', address);
	part_output('z', size);
	part_output(read ? 'R' : 'W', last);
	for (uint32 i = 0; i < size && !read; i++) {
		if (size <= 4U) {
			part_output('d', data[i]);
		}
		sum += (i + 1U) * data[i];
	}
	if (size > 4U) {
		part_output('h', sum);
	}
	if (reply == NO_MESSAGE) {
		return UINT32_MAX;
	}
	return read && size != 0U ? (*next)++ : 0U;
}

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_stm32_i2c_model;

typedef struct World World;
typedef struct {
	World *world;
	uint32 address;
	uint8 next;
} Chip;
struct World {
	P p;
	void *i2c;
	Chip chip[CHIPS];
	std_bool handler;
	unsigned reply;
	AthrillDeviceNode node;
	AthrillDeviceTargetOps target;
	AthrillDeviceResourceOps resources;
};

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
	part_touch();
	if (strcmp(name, index == 0U ? "event" : "error") != 0) {
		return -1;
	}
	line->value = 72U + index;
	return 0;
}

static uint64 time_now(void *context)
{
	(void)context;
	part_touch();
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	part_output(line.value == 72U ? 'i' : 'x', high);
	return 0;
}

static std_bool irq_is_active(void *context, AthrillDeviceIrqLine line)
{
	std_bool active = ((World *)context)->handler;
	part_output(line.value == 72U ? 'a' : 'x', active);
	return active;
}

static void end_batch(void *context)
{
	(void)context;
	part_output('e', 0);
}

static void request_tick(void *context)
{
	(void)context;
	part_output('w', 0);
}

static std_bool chip_start(void *context, std_bool read)
{
	Chip *c = context;
	part_output('s', c->address * 10U + (read ? 1U : 0U));
	return c->world->reply != NO_ADDRESS;
}

static void chip_write(void *context, uint8 data)
{
	(void)context;
	part_output('b', data);
}

static uint8 chip_read(void *context)
{
	Chip *c = context;
	part_output('r', c->address);
	return c->next++;
}

static void chip_stop(void *context) { part_output('p', ((Chip *)context)->address); }

static sint32 chip_transfer(void *context, AthrillDeviceI2cMessage *messages, uint32 count)
{
	Chip *c = context;
	if (count != 1U || (messages->read && messages->size > 1U)) {
		part_fail("an unknown kind of message");
	}
	uint32 answer = tell_message(c->address, messages->data, messages->size, messages->read, messages->stop, &c->next, c->world->reply);
	if (answer == UINT32_MAX) {
		return -1;
	}
	if (messages->read && messages->size != 0U) {
		messages->data[0] = (uint8)answer;
	}
	return 0;
}

static sint32 get_i2c_peripheral(void *context, uint16 address, const AthrillDeviceI2cPeripheralOps **ops, void **chip)
{
	static const AthrillDeviceI2cPeripheralOps kinds[] = {
		{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(kinds[0]), NULL, chip_start, chip_write, chip_read, chip_stop},
		{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(kinds[0]), chip_transfer, NULL, NULL, NULL, NULL}
	};
	World *w = context;
	part_touch();
	for (unsigned i = 0; i < w->p.count; i++) {
		if (w->p.chip[i].address == address) {
			*ops = &kinds[w->p.chip[i].messages ? 1 : 0];
			*chip = &w->chip[i];
			return 0;
		}
	}
	return -1;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = get_u32 };
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->p = parameters[config];
	for (unsigned i = 0; i < w->p.count; i++) {
		w->chip[i] = (Chip){w, w->p.chip[i].address, (uint8)w->p.chip[i].address};
	}
	w->node = (AthrillDeviceNode){ .path = "/i2c", .matched_compatible = "st,stm32-i2c-v2", .ops = &node, .context = w };
	w->target = (AthrillDeviceTargetOps){ .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(w->target), .time_now = time_now,
		.irq_set = irq_set, .irq_is_active = irq_is_active, .end_batch = end_batch };
	w->resources = (AthrillDeviceResourceOps){ .struct_size = sizeof(w->resources), .get_interrupt = get_interrupt,
		.get_i2c_peripheral = get_i2c_peripheral, .request_tick = request_tick };
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs args = {&w->resources, w};
	if (model->create(&create, &w->i2c) != 0 || model->connect(w->i2c, &args) != 0 || model->reset(w->i2c) != 0) {
		part_fail("cannot create the part");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->i2c);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->i2c; }

static void carry(void *from, void *to)
{
	const World *a = from;
	World *b = to;
	b->handler = a->handler;
	b->reply = a->reply;
	for (unsigned i = 0; i < CHIPS; i++) {
		b->chip[i].next = a->chip[i].next;
	}
}

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint64 slot = 0;
	switch (e->op) {
	case TICK: {
		AthrillDeviceTickResult result = {ATHRILL_DEVICE_NO_EVENT, TRUE, ATHRILL_DEVICE_TICK_EVERY};
		if (model->tick(w->i2c, clock, &result) != 0 || result.next_event_interval != ATHRILL_DEVICE_NO_EVENT || !result.can_skip) {
			part_fail("the tick asks for something else");
		}
		return result.contract == ATHRILL_DEVICE_TICK_EVERY;
	}
	case RESET:
		return (uint64)(int64_t)model->reset(w->i2c);
	case HANDLER:
		w->handler = e->a != 0U;
		return 0;
	case REPLY:
		w->reply = (unsigned)e->a;
		return 0;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->i2c, BASE + offset_of(e), size_of(e), e->b);
	default:
		return model->mmio->read(w->i2c, BASE + offset_of(e), size_of(e), e->op == READ ? &slot : NULL) == 0 ? slot : UINT64_MAX;
	}
}

/* F */

#define LINES(X) X(Z01) X(Z02) X(M01) X(M02) X(M03) X(M04) X(V01) X(V02) X(V03) X(V04) X(V05) X(V06) X(V07) X(V08) \
	X(S01) X(S02) X(S03) X(S04) X(B01) X(B02) X(B03) X(B04) X(B05) X(W01) X(D01) X(D02) X(N01) X(P01) X(P02) \
	X(H01) X(H02) X(H03) X(H04) X(H05) X(I01) X(I02) X(I03) X(I04)
PART_LINES(LINES);

enum { PE = 1, TXDMAEN = 1 << 14, RXDMAEN = 1 << 15 };
enum { RD = 1 << 10, START = 1 << 13, STOP = 1 << 14, NACK = 1 << 15, RELOAD = 1 << 24, AUTOEND = 1 << 25, PECBYTE = 1 << 26 };
enum { BY_HARDWARE = START | STOP | NACK | PECBYTE };	/* the part clears them, a program cannot */
enum { TXE = 1, TXIS = 2, RXNE = 4, NACKF = 0x10, STOPF = 0x20, TC = 0x40, TCR = 0x80, BUSY = 0x8000, DIR = 0x10000 };

typedef struct {
	P p;
	uint32 c1, c2, other[5];	/* other: o1, o2, tim, to, pec */
	uint32 flags;		/* NACKF and STOPF */
	uint8 rx;
	std_bool ready;
	unsigned link;		/* a chip, or NONE */
	std_bool read;
	uint32 left;
	std_bool reload_end;
	uint8 q[CHIPS][QUEUE];
	uint32 length[CHIPS];
	/* Not in the code: a byte that waits in TXDR (N6), RELOAD and AUTOEND of the transfer before a waiting START (N8) */
	std_bool full;
	uint8 tx;
	uint32 end;
	unsigned known;
	/* P */
	uint8 next[CHIPS];
	std_bool handler;
	unsigned reply;
} F;

static void next_bytes(F *f);

static uint32 isr(const F *f)
{
	std_bool live = f->link != NONE, reads = live && f->read;
	uint32 value = f->full ? 0U : TXE;
	value |= f->flags | (f->ready ? RXNE : 0U) | (live ? BUSY : 0U) | (reads && (f->known & N5) ? DIR : 0U);
	value |= live && !reads && f->left > 0U ? TXIS : 0U;
	return value | (live && f->left == 0U ? (f->reload_end ? TCR : TC) : 0U);
}

static uint32 enabled(const F *f)
{
	uint32 c = f->c1;
	return (c & 2U ? TXIS : 0U) | (c & 4U ? RXNE : 0U) | (c & 0x10U ? NACKF : 0U) | (c & 0x20U ? STOPF : 0U) | (c & 0x40U ? TC | TCR : 0U);
}

static void tell(F *f, uint32 bits)
{
	if (bits & enabled(f)) {
		L(I01);
		part_output('i', 1);
	}
}

static std_bool flush(F *f, unsigned chip, std_bool last)
{
	uint32 length = f->length[chip];
	if (length == 0U) {
		return TRUE;
	}
	L(H05);
	f->length[chip] = 0;
	return tell_message(f->p.chip[chip].address, f->q[chip], length, FALSE, last, &f->next[chip], f->reply) != UINT32_MAX;
}

static void end_transfer(F *f)
{
	unsigned chip = f->link;
	L(P01);
	if (chip != NONE) {
		L(H04);
		if (!f->p.chip[chip].messages) {
			part_output('p', f->p.chip[chip].address);
		} else if (f->read) {
			(void)tell_message(f->p.chip[chip].address, NULL, 0, TRUE, TRUE, &f->next[chip], f->reply);
		} else {
			(void)flush(f, chip, TRUE);
		}
	}
	L(P02);
	f->link = NONE;
	f->read = f->reload_end = FALSE;
	f->left = 0;
	if (!(f->known & N11)) {
		f->c2 &= ~(uint32)(NACK | PECBYTE);
	}
	f->flags |= STOPF;
	tell(f, STOPF);
}

static void begin_transfer(F *f)
{
	uint32 address = (f->c2 >> 1) & 0x7fU;
	std_bool read = (f->c2 & RD) != 0U, answered = FALSE;
	unsigned chip = NONE;
	L(S02);
	for (unsigned i = 0; i < f->p.count; i++) {
		chip = f->p.chip[i].address == address ? i : chip;
	}
	if (f->link != NONE && f->link != chip && !(f->known & N10)) {
		(void)flush(f, f->link, FALSE);
	}
	f->c2 &= ~(uint32)START;
	f->link = NONE;
	f->read = f->reload_end = FALSE;
	f->left = 0;
	if (chip != NONE) {
		L(S03);
		L(H01);
		if (f->p.chip[chip].messages) {
			answered = flush(f, chip, FALSE);
		} else {
			part_output('s', address * 10U + read);
			answered = f->reply != NO_ADDRESS;
		}
	}
	if (!answered) {
		L(N01);
		f->flags |= NACKF;
		tell(f, NACKF);
		end_transfer(f);
		return;
	}
	L(S04);
	f->link = chip;
	f->read = read;
	f->left = (f->c2 >> 16) & 0xffU;
	next_bytes(f);
}

static void receive(F *f)
{
	unsigned chip = f->link;
	uint32 byte;
	L(D01);
	L(H03);
	if (f->p.chip[chip].messages) {
		byte = tell_message(f->p.chip[chip].address, NULL, 1, TRUE, FALSE, &f->next[chip], f->reply);
	} else {
		part_output('r', f->p.chip[chip].address);
		byte = f->next[chip]++;
	}
	f->rx = (uint8)byte;	/* FFh if the chip refused */
	f->ready = TRUE;
	f->left--;
	L(D02);
	if (f->left == 0U) {
		next_bytes(f);
	}
	tell(f, RXNE);
}

static void send(F *f, uint8 byte)
{
	unsigned chip = f->link;
	L(W01);
	L(H02);
	if (!f->p.chip[chip].messages) {
		part_output('b', byte);
	} else if (!(f->known & N4) || f->length[chip] < KEPT) {
		if (f->length[chip] == QUEUE) {
			part_fail("F needs a longer queue");
		}
		f->q[chip][f->length[chip]++] = byte;
	}
	f->left--;
	next_bytes(f);
}

static void next_bytes(F *f)
{
	L(B01);
	if (f->left > 0U && f->read) {
		if (!f->ready || (f->known & N3)) {
			receive(f);
		}
		return;
	}
	if (f->left > 0U) {
		L(B02);
		if (f->full) {
			f->full = FALSE;
			send(f, f->tx);
		} else {
			tell(f, TXIS);
		}
		return;
	}
	std_bool waits = (f->c2 & START) && !(f->known & N8);
	uint32 end = waits ? f->end : f->c2;
	if (end & RELOAD) {
		L(B03);
		f->reload_end = TRUE;
		tell(f, TCR);
	} else if (end & AUTOEND || waits) {
		L(B04);
		if (end & AUTOEND) {
			end_transfer(f);
		}
		if (waits) {
			begin_transfer(f);
		}
	} else {
		L(B05);
		tell(f, TC);
	}
}

static void disable(F *f)
{
	L(Z02);
	f->link = NONE;
	f->read = f->reload_end = f->ready = f->full = FALSE;
	f->left = f->flags = 0;
	if (!(f->known & N7)) {
		f->c2 &= ~(uint32)BY_HARDWARE;
	}
}

static void write_c2(F *f, uint32 v, uint32 mask)
{
	uint32 old = f->c2;
	L(V02);
	f->c2 = v | (f->known & N11 ? 0U : old & BY_HARDWARE);
	if (!(f->c1 & PE)) {
		if (!(f->known & N7)) {
			f->c2 &= ~(uint32)BY_HARDWARE;
		}
		return;
	}
	if (f->c2 & STOP) {
		L(V03);
		f->c2 &= ~(uint32)STOP;
		end_transfer(f);
	} else if (f->c2 & START) {
		L(S01);
		if (f->link != NONE && f->left > 0U && !(f->known & N8)) {
			f->end = old & START ? f->end : old;
		} else {
			begin_transfer(f);
		}
	} else if (f->link != NONE && f->reload_end && (mask & 0xff0000U) && (f->c2 & 0xff0000U)) {
		L(V04);
		f->left = (f->c2 >> 16) & 0xffU;
		f->reload_end = FALSE;
		next_bytes(f);
	}
}

static uint64 access(F *f, const PartEvent *e)
{
	uint64 d = offset_of(e);
	uint32 size = size_of(e);
	L(M01);
	if (d >= 0x400U || (size != 1U && size != 2U && size != 4U) || e->op == READ_NULL) {
		return UINT64_MAX;
	}
	uint32 j = (uint32)d & ~3U, s = 8U * ((uint32)d & 3U);
	uint32 mask = (size == 4U ? UINT32_MAX : (1U << (8U * size)) - 1U) << s, b = ((uint32)e->b << s) & mask;
	uint32 *word = j == 0U ? &f->c1 : j == 4U ? &f->c2 : j <= 0x14U ? &f->other[j / 4U - 2U] : &f->other[4];
	std_bool plain = j <= 0x14U || j == 0x20U;
	L(M02);
	if (e->op == READ) {
		part_output('e', 0);
	}
	part_output('w', 0);
	if (e->op == READ) {
		uint32 value = plain ? *word : j == 0x18U ? isr(f) : j == 0x28U && f->full ? f->tx : 0U;
		if (j == 0x24U) {
			L(V08);
			value = f->rx;
			f->ready = FALSE;
			if (f->link != NONE && f->read && f->left > 0U) {
				receive(f);
			}
		} else {
			L(M03);
		}
		return value >> s;
	}
	if (j == 0U) {
		L(V01);
		f->c1 = (f->c1 & ~mask) | b;
		if (f->c1 & PE) {
			tell(f, isr(f));
		} else {
			disable(f);
		}
	} else if (j == 4U) {
		write_c2(f, (f->c2 & ~mask) | b, mask);
	} else if (plain) {
		L(V05);
		*word = (*word & ~mask) | b;
	} else if (j == 0x1cU) {
		L(V06);
		f->flags &= ~b;
		if ((b & 8U) && !(f->known & N8)) {
			f->c2 &= ~(uint32)START;
		}
	} else if (j == 0x18U && !(f->known & N6)) {
		L(V06);
		f->full = f->full && !(b & 1U);
	} else if (j == 0x28U) {
		L(V07);
		if (isr(f) & TXIS) {
			send(f, (uint8)b);
		} else if ((f->c1 & PE) && !f->full && !(f->known & N6)) {
			f->full = TRUE;
			f->tx = (uint8)b;
		}
	} else {
		L(M04);
	}
	return 0;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->p = parameters[config];
	f->link = NONE;
	for (unsigned i = 0; i < f->p.count; i++) {
		f->next[i] = (uint8)f->p.chip[i].address;
	}
}

static uint32 requests(const F *f)
{
	uint32 now = isr(f);
	return ((f->c1 & TXDMAEN) && (now & TXIS) ? 1U : 0U) | ((f->c1 & RXDMAEN) && (now & RXNE) ? 2U : 0U);
}

static uint64 step(F *f, const PartEvent *e)
{
	switch (e->op) {
	case TICK:
		L(I03);
		if (!(isr(f) & enabled(f))) {
			return FALSE;
		}
		L(I04);
		part_output('a', f->handler);
		if (!f->handler) {
			part_output('i', 1);
		}
		return TRUE;
	case RESET:
		L(Z01);
		f->c1 = f->c2 = 0;
		f->rx = 0;
		memset(f->other, 0, sizeof(f->other));
		disable(f);
		return 0;
	case HANDLER:
		f->handler = e->a != 0U;
		return 0;
	case REPLY:
		f->reply = (unsigned)e->a;
		return 0;
	default:
		return access(f, e);
	}
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)clock;
	f->known = known;
	std_bool high = (isr(f) & enabled(f)) != 0U;
	uint32 before = requests(f);
	uint64 result = step(f, e);
	L(I02);
	if (high && !(isr(f) & enabled(f)) && !(known & N9)) {
		part_output('i', 0);
	}
	uint32 changed = known & N2 ? 0U : before ^ requests(f);
	if (changed & 1U) {
		part_output('o', requests(f) & 1U);
	}
	if (changed & 2U) {
		part_output('n', requests(f) >> 1);
	}
	return result;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "regs", f->c1);
	part_x(to, "regs", f->c2);
	for (unsigned i = 0; i < 5U; i++) {
		part_x(to, "regs", f->other[i]);
	}
	part_x(to, "flags", f->flags | (f->ready ? RXNE : 0U) | (f->reload_end ? TCR : 0U));
	part_x(to, "rx", f->rx);
	part_x(to, "slot", f->link == NONE ? 0U : f->link + 1U);
	if (f->link != NONE) {
		part_x(to, "read", f->read);
		part_x(to, "remaining", f->left);
	}
	for (unsigned i = 0; i < f->p.count; i++) {
		if (f->p.chip[i].messages) {
			part_x(to, "chips.pending_count", f->length[i]);
			for (uint32 k = 0; k < f->length[i]; k++) {
				part_x(to, "chips.pending", f->q[i][k]);
			}
		}
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint32 flags = (uint32)part_value(saved, "flags"), slot = (uint32)part_value(saved, "slot");
	(void)clock;
	PART_CHECK((part_value(saved, "regs[0]") & PE) || (slot == 0U && flags == 0U), "C01");
	PART_CHECK(slot <= f->p.count && (slot != 0U || !(flags & TCR)), "C02");
	if (slot != 0U) {
		uint32 left = (uint32)part_value(saved, "remaining");
		PART_CHECK(left <= 255U && (left == 0U || !(flags & TCR)), "C02");
		PART_CHECK(!part_value(saved, "read") || left == 0U || (flags & RXNE), "C03");
	}
	for (unsigned i = 0, k = 0; i < f->p.count; i++) {
		if (f->p.chip[i].messages) {
			static const char *const names[] = {
				"chips.pending_count[0]", "chips.pending_count[1]", "chips.pending_count[2]", "chips.pending_count[3]"
			};
			PART_CHECK(part_value(saved, names[k++]) <= KEPT, "C04");
		}
	}
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

enum { CR1 = 0, CR2 = 4, OAR1 = 8, OAR2 = 0x0c, TIMINGR = 0x10, TIMEOUTR = 0x14, ISR = 0x18, ICR = 0x1c, PECR = 0x20, RXDR = 0x24, TXDR = 0x28 };
enum { ALL_INTERRUPTS = 0x77 };

static PartEvent event(PartRandom *r, const void *context)
{
	static const uint32 odd_sizes[] = {1, 2, 1, 2, 0, 3, 8};
	static const uint32 odd[] = {0x3ff, 0x400, (uint32)-1};
	static const uint32 plain[] = {OAR1, OAR2, TIMINGR, TIMEOUTR, PECR};
	const F *f = context;
	uint32 kind = part_random(r, 100);
	if (kind < 2U) {
		return kind == 0U && part_random(r, 2) ? (PartEvent){RESET, 0, 0} : (PartEvent){REPLY, part_random(r, 5) % 3U, 0};
	}
	if (kind < 6U) {
		return (PartEvent){HANDLER, part_random(r, 2), 0};
	}
	if (kind < 14U) {
		return (PartEvent){TICK, 0, 0};
	}
	if (kind < 20U) {
		uint32 offset = part_random(r, 4) ? part_random(r, 0x30) : PART_PICK(r, odd);
		unsigned op = part_random(r, 5);
		uint32 size = PART_PICK(r, odd_sizes);
		return (PartEvent){op == 0U ? READ_NULL : op < 3U ? READ : WRITE, AT_SIZE(offset, size), part_random(r, UINT32_MAX)};
	}
	if (kind < 24U) {
		uint32 offset = PART_PICK(r, plain);
		return (PartEvent){WRITE, AT_SIZE(offset, 4), part_random(r, UINT32_MAX)};
	}
	if (kind < 30U || !(f->c1 & PE)) {
		return (PartEvent){WRITE, AT_SIZE(CR1, 4), part_random(r, 10) == 0U ? 0U : part_random(r, 2) ? ALL_INTERRUPTS : PE | part_random(r, 0x10000)};
	}
	if (kind < 38U) {
		return (PartEvent){WRITE, AT_SIZE(ICR, 4), part_random(r, 2) ? part_random(r, 0x40) : NACKF | STOPF};
	}
	if (kind < 44U) {
		return (PartEvent){READ, AT_SIZE(part_random(r, 4) ? ISR : 4U * part_random(r, 11), 4), 0};
	}
	uint32 chip = part_random(r, f->p.count);
	uint32 c2 = f->p.chip[chip].address << 1 | (part_random(r, 12) ? part_random(r, 5) << 16 : 0xff0000U);
	c2 |= part_random(r, 2) ? RD : 0U;
	c2 |= part_random(r, 3) ? 0U : RELOAD;
	c2 |= part_random(r, 2) ? 0U : AUTOEND;
	if (f->link != NONE && f->reload_end && part_random(r, 2)) {
		return (PartEvent){WRITE, AT_SIZE(CR2, 4), c2};
	}
	if (f->link != NONE && part_random(r, 10) < 8U) {
		return f->read ? (PartEvent){READ, AT_SIZE(RXDR, 4), 0} : (PartEvent){WRITE, AT_SIZE(TXDR, 4), part_random(r, 256)};
	}
	switch (part_random(r, 12)) {
	case 0:
		return (PartEvent){WRITE, AT_SIZE(CR2, 4), c2 | STOP};
	case 1:
		return (PartEvent){WRITE, AT_SIZE(CR2, 4), c2 | START | STOP};
	case 2:
		return (PartEvent){WRITE, AT_SIZE(CR2, 4), c2 | NACK | PECBYTE};
	case 3:
		return (PartEvent){WRITE, AT_SIZE(CR2, 4), START | 0x3fU << 1 | 1U << 16};	/* nobody is there */
	case 4:
		return (PartEvent){READ, AT_SIZE(RXDR, 4), 0};
	default:
		return (PartEvent){WRITE, AT_SIZE(CR2, 4), c2 | START};
	}
}

/* The table of the specification. Every write asks for a tick, every read also ends the batch. */

#define W(offset, value, told) {1, {WRITE, AT_SIZE(offset, 4), (uint32)(value)}, 0, "w0" told}
#define WS(offset, size, value) {1, {WRITE, AT_SIZE(offset, size), value}, 0, "w0"}
#define RT(offset, value, told) {1, {READ, AT_SIZE(offset, 4), 0}, (uint32)(value), "e0 w0" told}
#define R(offset, value) RT(offset, value, "")
#define RS(offset, size, value) {1, {READ, AT_SIZE(offset, size), 0}, value, "e0 w0"}
#define BAD(op, offset, size) {1, {op, AT_SIZE(offset, size), 1}, -1, ""}
#define DO_RESET {1, {RESET, 0, 0}, 0, ""}
#define T(result, told) {1, {TICK, 0, 0}, result, told}
#define SET_HANDLER(on) {0, {HANDLER, on, 0}, 0, ""}
#define SET_REPLY(what) {0, {REPLY, what, 0}, 0, ""}
#define ON W(CR1, PE, "")
#define TO(address, n, mode) ((address) << 1 | (n) << 16 | (mode))
#define GO(address, n, mode, told) W(CR2, START | TO(address, n, mode), told)
enum { MAG = 0x0e, BARO = 0x50, POWER = 0x51, EEPROM = 0x72 };	/* 14 and 114 take bytes, 80 and 81 messages */

static const PartStep f01[] = {
	R(ISR, TXE), W(CR1, 0x1000, ""), W(CR2, 0x03010781, ""), W(OAR1, 0x123, ""), W(OAR2, 0x42, ""), W(TIMINGR, 0x10000203, ""),
	W(TIMEOUTR, 3, ""), W(PECR, 0x5a, ""), W(RXDR, 9, ""), W(TXDR, 9, ""), W(ISR, ~0U, ""), W(0x2c, 7, ""), R(CR1, 0x1000),
	R(CR2, 0x03010781), R(OAR1, 0x123), R(OAR2, 0x42), R(TIMINGR, 0x10000203), R(TIMEOUTR, 3), R(ISR, TXE), R(ICR, 0), R(PECR, 0x5a),
	R(RXDR, 0), R(TXDR, 0), R(0x2c, 0), R(0x3fc, 0), DO_RESET, R(CR1, 0), R(CR2, 0), R(OAR1, 0), R(OAR2, 0), R(TIMINGR, 0),
	R(TIMEOUTR, 0), R(PECR, 0), T(FALSE, "")
};
static const PartStep f02[] = {
	W(OAR1, 0x12345678, ""), WS(OAR1 + 1, 1, 0xab), WS(OAR1 + 2, 2, 0x1122), R(OAR1, 0x1122ab78), RS(OAR1 + 1, 1, 0x1122ab),
	RS(OAR1 + 3, 4, 0x11), WS(OAR1 + 3, 4, 0x44332211), R(OAR1, 0x1122ab78), R(OAR2, 0), BAD(WRITE, OAR1, 0), BAD(READ, OAR1, 3),
	BAD(WRITE, OAR1, 8), BAD(WRITE, -4, 4), BAD(READ, 0x400, 4), BAD(READ_NULL, RXDR, 4), R(OAR1, 0x1122ab78)
};
static const PartStep f03[] = {
	ON, GO(MAG, 2, AUTOEND | 0x301, " s140"), R(CR2, TO(MAG, 2, AUTOEND | 0x301)), R(ISR, TXE | BUSY | TXIS), W(TXDR, 0x111, " b17"),
	R(ISR, TXE | BUSY | TXIS), {1, {WRITE, AT_SIZE(TXDR + 1, 1), 0x22}, 0, "w0 b0 p14"}, R(ISR, TXE | STOPF), T(FALSE, "")
};
static const PartStep f04[] = {
	ON, W(TXDR, 0x77, ""), R(ISR, 0), R(TXDR, 0x77), W(TXDR, 0x78, ""), GO(MAG, 2, 0, " s140 b119"), R(ISR, TXE | BUSY | TXIS),
	W(TXDR, 1, " b1"), W(TXDR, 0x33, ""), R(ISR, BUSY | TC), W(ISR, 1, ""), R(ISR, TXE | BUSY | TC), W(CR2, STOP, " p14"), W(TXDR, 5, ""),
	W(CR1, 0, ""), R(ISR, TXE)
};
static const PartStep f05[] = {
	W(CR1, 0xb1, ""), GO(0x41, 1, 0, " i1 i1"), R(ISR, TXE | NACKF | STOPF), W(ICR, 0, ""), W(ICR, NACKF, ""), R(ISR, TXE | STOPF),
	W(ICR, STOPF, " i0"), R(ISR, TXE), SET_REPLY(NO_ADDRESS), GO(EEPROM, 1, 0, " s1140 i1 i1"), WS(ICR, 1, STOPF), T(TRUE, "a0 i1"),
	W(ICR, NACKF, " i0"), T(FALSE, "")
};
static const PartStep f06[] = {
	ON, GO(MAG, 2, RD | AUTOEND, " s141 r14"), R(ISR, TXE | BUSY | RXNE), RT(RXDR, 14, " r14 p14"), R(ISR, TXE | RXNE | STOPF),
	RS(RXDR + 1, 1, 0), R(ISR, TXE | STOPF), R(RXDR, 15)
};
static const PartStep f07[] = {
	ON, GO(MAG, 1, 0, " s140"), W(TXDR, 3, " b3"), R(ISR, TXE | BUSY | TC), GO(EEPROM, 1, RD, " s1141 r114"),
	R(ISR, TXE | BUSY | TC | RXNE), R(RXDR, 114), GO(EEPROM, 1, AUTOEND, " s1140"), W(TXDR, 4, " b4 p114"), R(ISR, TXE | STOPF)
};
static const PartStep f08[] = {
	W(CR1, PE | 0x40, ""), GO(MAG, 1, RELOAD, " s140"), W(TXDR, 1, " b1 i1"), R(ISR, TXE | BUSY | TCR), W(CR2, TO(EEPROM, 0, RD), ""),
	R(ISR, TXE | BUSY | TCR), WS(CR2, 2, 5), R(ISR, TXE | BUSY | TCR), W(CR2, TO(EEPROM, 2, RD | RELOAD), " i0"), R(ISR, TXE | BUSY | TXIS),
	W(TXDR, 2, " b2"), W(TXDR, 3, " b3 i1"), W(CR2, TO(MAG, 1, AUTOEND), " i0"), W(TXDR, 4, " b4 p14")
};
static const PartStep f09[] = {
	ON, GO(MAG, 1, RD | RELOAD, " s141 r14"), R(ISR, TXE | BUSY | RXNE | TCR), W(CR2, TO(MAG, 1, RD | AUTOEND), ""),
	R(ISR, TXE | BUSY | RXNE), RT(RXDR, 14, " r14 p14"), GO(EEPROM, 1, RD, " s1141"), RT(RXDR, 15, " r114"), R(RXDR, 114)
};
static const PartStep f10[] = {
	ON, W(CR2, STOP, ""), R(ISR, TXE | STOPF), W(ICR, STOPF, ""), GO(MAG, 2, 0, " s140"), W(TXDR, 1, " b1"), W(CR2, STOP, " p14"),
	R(ISR, TXE | STOPF), W(TXDR, 2, ""), W(ISR, 1, ""), W(ICR, STOPF, ""), GO(MAG, 3, RD, " s141 r14"), W(CR2, STOP | TO(MAG, 3, RD), " p14"),
	R(ISR, TXE | STOPF | RXNE), R(RXDR, 14), W(CR2, START | STOP | TO(MAG, 1, 0), ""), R(CR2, START | TO(MAG, 1, 0)), WS(ICR, 1, 8),
	R(CR2, TO(MAG, 1, 0)), W(CR2, START | STOP | TO(MAG, 1, 0), ""), W(CR2, TO(EEPROM, 1, 0), " s1140")
};
static const PartStep f11[] = {
	ON, GO(MAG, 2, 0, " s140"), GO(EEPROM, 1, RD | AUTOEND, ""), W(CR2, TO(EEPROM, 1, RD), ""), R(ISR, TXE | BUSY | TXIS), W(TXDR, 1, " b1"),
	W(TXDR, 2, " b2 s1141 r114"), R(ISR, TXE | BUSY | RXNE | TC), R(RXDR, 114), GO(MAG, 1, AUTOEND, " s140"), GO(EEPROM, 1, 0, ""),
	W(TXDR, 3, " b3 p14 s1140"), R(ISR, TXE | BUSY | TXIS | STOPF), GO(MAG, 1, 0, ""), W(ICR, 8 | STOPF, ""), W(TXDR, 4, " b4"),
	R(ISR, TXE | BUSY | TC), GO(MAG, 1, RELOAD, " s140"), GO(EEPROM, 1, 0, ""), W(TXDR, 5, " b5"), R(ISR, TXE | BUSY | TCR),
	W(CR2, TO(EEPROM, 1, 0), " s1140")
};
static const PartStep f12[] = {
	W(CR1, PE | TXDMAEN | RXDMAEN, ""), GO(MAG, 2, AUTOEND, " s140 o1"), W(TXDR, 1, " b1"), W(TXDR, 2, " b2 p14 o0"),
	GO(MAG, 2, RD | AUTOEND, " s141 r14 n1"), RT(RXDR, 14, " r14 p14"), RT(RXDR, 15, " n0"), W(CR1, PE, ""), GO(MAG, 1, 0, " s140"),
	W(CR1, PE | TXDMAEN, " o1"), W(CR1, 0, " o0")
};
static const PartStep f13[] = {
	W(CR1, ALL_INTERRUPTS, ""), GO(MAG, 1, RD, " s141 r14 i1 i1"), SET_HANDLER(1), T(TRUE, "a1"), SET_HANDLER(0), T(TRUE, "a0 i1"),
	R(RXDR, 14), T(TRUE, "a0 i1"), W(CR1, PE, " i0"), T(FALSE, ""), W(CR1, ALL_INTERRUPTS, " i1"), W(CR2, STOP, " p14 i1"),
	W(ICR, STOPF, " i0"), T(FALSE, ""), GO(MAG, 1, 0, " s140 i1"), W(TXDR, 1, " b1 i1"), W(CR1, 0, " i0")
};
static const PartStep f14[] = {
	ON, GO(MAG, 2, RD, " s141 r14"), W(CR1, 0, ""), R(ISR, TXE), W(CR2, BY_HARDWARE | TO(MAG, 2, RD), ""), R(CR2, TO(MAG, 2, RD)),
	ON, W(CR2, TO(MAG, 1, 0), ""), R(ISR, TXE), R(RXDR, 14), W(CR2, START | STOP, ""), W(CR1, 0, ""), R(CR2, 0), DO_RESET, R(RXDR, 0)
};
static const PartStep f15[] = {
	ON, GO(BARO, 2, 0, ""), W(TXDR, 0x12, ""), W(TXDR, 0x34, ""), R(ISR, TXE | BUSY | TC), GO(BARO, 2, RD, " m80 z2 W0 d18 d52 m80 z1 R0"),
	RT(RXDR, 80, " m80 z1 R0"), R(RXDR, 81), W(CR2, STOP, " m80 z0 R1"), GO(BARO, 1, AUTOEND, ""), W(TXDR, 9, " m80 z1 W1 d9"),
	GO(BARO, 0, AUTOEND, ""), GO(BARO, 0, RD | AUTOEND, " m80 z0 R1"), R(ISR, TXE | STOPF)
};
static const PartStep f16[] = {
	ON, SET_REPLY(NO_MESSAGE), GO(BARO, 1, 0, ""), W(TXDR, 1, ""), GO(BARO, 1, RD, " m80 z1 W0 d1"), R(ISR, TXE | NACKF | STOPF),
	W(ICR, NACKF | STOPF, ""), GO(BARO, 1, RD, " m80 z1 R0"), R(RXDR, 0xff), W(CR2, STOP, " m80 z0 R1"), R(ISR, TXE | STOPF),
	GO(BARO, 1, AUTOEND, ""), W(TXDR, 2, " m80 z1 W1 d2"), R(ISR, TXE | STOPF)
};
#define TX1(i) W(TXDR, (i) & 0xff, "")
#define FOUR(i) TX1(i), TX1((i) + 1), TX1((i) + 2), TX1((i) + 3)
#define SIXTEEN(i) FOUR(i), FOUR((i) + 4), FOUR((i) + 8), FOUR((i) + 12)
#define SIXTY4(i) SIXTEEN(i), SIXTEEN((i) + 16), SIXTEEN((i) + 32), SIXTEEN((i) + 48)
/* 257 bytes, k + 3 for each k */
static const PartStep f17[] = {
	ON, GO(BARO, 255, RELOAD, ""), SIXTY4(3), SIXTY4(67), SIXTY4(131), SIXTEEN(195), SIXTEEN(211), SIXTEEN(227), FOUR(243), FOUR(247),
	FOUR(251), TX1(255), TX1(256), TX1(257), R(ISR, TXE | BUSY | TCR), W(CR2, TO(BARO, 2, AUTOEND), ""), TX1(258),
	W(TXDR, 3, " m80 z257 W1 h5495939")
};
static const PartStep f18[] = {
	ON, GO(BARO, 1, 0, ""), W(TXDR, 0x11, ""), GO(POWER, 1, 0, " m80 z1 W0 d17"), W(TXDR, 0x22, ""), GO(MAG, 1, 0, " m81 z1 W0 d34 s140"),
	W(CR2, STOP, " p14"), GO(BARO, 1, 0, ""), W(TXDR, 0x33, ""), W(CR1, 0, ""), DO_RESET, ON, GO(BARO, 1, AUTOEND, " m80 z1 W0 d51"),
	W(TXDR, 0x44, " m80 z1 W1 d68")
};
static const PartStep f19[] = {
	W(CR1, PE | 0x40, ""), GO(MAG, 0, 0, " s140 i1"), R(ISR, TXE | BUSY | TC), GO(MAG, 0, RD | AUTOEND, " s141 p14 i0"), R(ISR, TXE | STOPF),
	GO(MAG, 0, RELOAD, " s140 i1"), R(ISR, TXE | STOPF | BUSY | TCR), W(CR2, TO(MAG, 1, 0), " i0"), W(TXDR, 1, " b1 i1")
};
static const PartStep f20[] = {
	ON, W(CR2, NACK | PECBYTE, ""), W(CR2, 0, ""), R(CR2, NACK | PECBYTE), W(CR2, STOP, ""), R(CR2, 0), W(CR2, PECBYTE, ""), W(CR1, 0, ""),
	R(CR2, 0)
};
static const PartStep f21[] = {
	ON, GO(0x7f, 1, 0, ""), W(TXDR, 1, ""), GO(0, 1, RD, " m127 z1 W0 d1 s1 r0"), R(RXDR, 0), GO(0x76, 1, 0, " s1180"),
	GO(0x1e, 1, 0, ""), W(TXDR, 2, " b2"), W(TXDR, 3, ""), W(CR2, STOP, " m30 z1 W1 d3")
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", FOUR_CHIPS, f01), PART_SCRIPT("F02", FOUR_CHIPS, f02), PART_SCRIPT("F03", FOUR_CHIPS, f03),
	PART_SCRIPT("F04", FOUR_CHIPS, f04), PART_SCRIPT("F05", FOUR_CHIPS, f05), PART_SCRIPT("F06", FOUR_CHIPS, f06),
	PART_SCRIPT("F07", FOUR_CHIPS, f07), PART_SCRIPT("F08", FOUR_CHIPS, f08), PART_SCRIPT("F09", FOUR_CHIPS, f09),
	PART_SCRIPT("F10", FOUR_CHIPS, f10), PART_SCRIPT("F11", FOUR_CHIPS, f11), PART_SCRIPT("F12", FOUR_CHIPS, f12),
	PART_SCRIPT("F13", FOUR_CHIPS, f13), PART_SCRIPT("F14", FOUR_CHIPS, f14), PART_SCRIPT("F15", FOUR_CHIPS, f15),
	PART_SCRIPT("F16", FOUR_CHIPS, f16), PART_SLOW_SCRIPT("F17", FOUR_CHIPS, f17), PART_SCRIPT("F18", FOUR_CHIPS, f18),
	PART_SCRIPT("F19", FOUR_CHIPS, f19), PART_SCRIPT("F20", FOUR_CHIPS, f20), PART_SCRIPT("F21", EIGHT_CHIPS, f21)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; std_bool live = f->link != NONE; (void)last; (void)t; (void)live; return (condition); }
AT(s01, live && !f->read && f->left > 0U && ((f->c2 >> 1) & 0x7fU) != f->p.chip[f->link].address)
AT(s02, live && f->read && f->left > 0U)
AT(s03, live && f->left == 0U && !f->reload_end && (f->c2 & RELOAD))
AT(s04, live && f->reload_end && !(f->c2 & RELOAD))
AT(s05, f->flags == NACKF)
AT(s06, !live && f->ready)
AT(s07, live && f->length[f->p.count == 4U ? 1 : 3] != 0U && f->link != (f->p.count == 4U ? 1U : 3U))
AT(s08, !(f->c1 & PE) && f->length[f->p.count == 4U ? 1 : 3] != 0U)
AT(s09, !f->ready && f->rx != 0U)
AT(s10, live && !f->read && f->ready)
AT(s11, f->link == 7U)
AT(s12, live && f->handler && (isr(f) & enabled(f)))

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09},
	{"S10", s10}, {"S11", s11}, {"S12", s12}
};

static const PartKnown known[] = {
	{"N2", "#283"}, {"N3", "#283"}, {"N4", "#283"}, {"N5", "#320"}, {"N6", "#320"}, {"N7", "#320"}, {"N8", "#320"}, {"N9", "#320"},
	{"N10", "#320"}, {"N11", "#326"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 100};
	static const char *const each[] = {"regs", NULL};
	PartCheck check = {
		.name = "stm32-i2c", .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula,
		.x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .each = each
	};
	check.state = model->state;
	return part_check_main(&check, argc, argv);
}
