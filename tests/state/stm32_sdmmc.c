/* docs/design/state/stm32-sdmmc.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "athrill_protocol_sd.h"
#include "models.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { TICK, RESET, READ, READ_NULL, WRITE, HANDLER, DMA, FAIL };
enum { F7, F7_PLAIN, H7, H7_EMPTY, CONFIG_COUNT };	/* F7_PLAIN: no DMA. Both second ones: D0, and H7_EMPTY has no card */
enum { BASE = 0x40000, ROOM = 1024 };
enum { NO_COMMAND = 1, NO_READ = 2, NO_WRITE = 4, NO_DONE = 8, NO_MEMORY = 16 };

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

/* The card, the memory, the DMA and the interrupt controller, the same in F and in the world */
typedef struct {
	uint32 (*port_read)(void *context);
	void (*port_write)(void *context, uint32 value);
} Calls;
typedef struct {
	uint32 argument;	/* of the last command with data */
	uint32 fail;
	std_bool handler;	/* the interrupt is active */
	uint32 count[2];	/* rx, tx: how often the DMA goes to the port */
	std_bool level[2], busy;
	uint32 word;		/* the last that it wrote */
} Outside;

static void tell_data(const uint8 *data, uint32 length)
{
	uint32 sum = 0;
	for (uint32 i = 0; i < length && length <= 64U; i += 4U) {
		uint32 word = 0;
		for (uint32 j = 0; j < 4U && i + j < length; j++) {
			word |= (uint32)data[i + j] << (8U * j);
		}
		part_output('w', word);
	}
	for (uint32 i = 0; i < length && length > 64U && length <= 4096U; i++) {
		sum += data[i];
	}
	if (length > 64U) {
		part_output('s', sum);
	}
}

static sint32 card_command(Outside *o, uint32 index, uint32 argument, AthrillSdResponse *r)
{
	part_output('c', index);
	part_output('a', argument);
	memset(r, 0, sizeof(*r));
	r->kind = index == 0U ? ATHRILL_SD_RESPONSE_NONE : index == 2U ? ATHRILL_SD_RESPONSE_LONG :
		index == 6U ? (AthrillSdResponseKind)9 : ATHRILL_SD_RESPONSE_SHORT;
	r->has_index = index != 2U;
	r->words[0] = index == 2U ? 1U : argument;
	r->words[1] = index == 2U ? 2U : 0U;
	r->words[2] = index == 2U ? 3U : 0U;
	r->words[3] = index == 2U ? 5U : 0U;
	r->data = index == 17U || index == 18U ? ATHRILL_SD_DATA_READ : index == 24U || index == 25U ? ATHRILL_SD_DATA_WRITE : ATHRILL_SD_DATA_NONE;
	if (r->data != ATHRILL_SD_DATA_NONE) {
		o->argument = argument;
	}
	return o->fail & NO_COMMAND ? -1 : 0;
}

static sint32 card_read(Outside *o, uint8 *data, uint32 length)
{
	part_output('R', length);
	if (o->fail & NO_READ) {
		return -1;
	}
	for (uint32 i = 0; i < length && i < 4096U; i++) {
		data[i] = (uint8)(o->argument + i + 1U);
	}
	return 0;
}

static sint32 card_write(Outside *o, const uint8 *data, uint32 length)
{
	part_output('W', length);
	tell_data(data, length);
	return o->fail & NO_WRITE ? -1 : 0;
}

static sint32 card_done(Outside *o)
{
	part_output('e', 0);
	return o->fail & NO_DONE ? -1 : 0;
}

static sint32 memory(Outside *o, uint32 address, uint8 *data, uint32 length, std_bool write)
{
	part_output(write ? 'm' : 'l', address);
	if (write) {
		tell_data(data, length);
	}
	for (uint32 i = 0; i < length && i < 4096U && !write && !(o->fail & NO_MEMORY); i++) {
		data[i] = (uint8)(address + i + 1U);
	}
	return o->fail & NO_MEMORY ? -1 : 0;
}

static void request(Outside *o, const Calls *calls, void *context, uint32 which, std_bool level)
{
	part_output(which ? 't' : 'r', level);
	o->level[which] = level;
	if (o->busy) {
		return;
	}
	o->busy = TRUE;
	for (uint32 i = 0; i < 2U; i++) {
		while (o->level[i] && o->count[i] != 0U) {
			o->count[i]--;
			if (i != 0U) {
				calls->port_write(context, ++o->word);
			} else {
				part_output('v', calls->port_read(context));
			}
		}
	}
	o->busy = FALSE;
}

/* The world around the model */

typedef struct {
	void *host;
	unsigned config;
	uint64 now;
	Outside o;
	AthrillDeviceNode node;
} World;

static uint32 world_port_read(void *context)
{
	World *w = context;
	uint64 slot = 0;
	(void)athrill_device_stm32_sdmmc_model.mmio->read(w->host, BASE + 0x80, 4, &slot);
	return (uint32)slot;
}
static void world_port_write(void *context, uint32 value)
{
	(void)athrill_device_stm32_sdmmc_model.mmio->write(((World *)context)->host, BASE + 0x80, 4, value);
}
static const Calls world_calls = {world_port_read, world_port_write};

static sint32 command_to(void *context, uint32 index, uint32 argument, AthrillSdResponse *response)
{
	return card_command(&((World *)context)->o, index, argument, response);
}
static sint32 read_from(void *context, uint8 *data, uint32 length) { return card_read(&((World *)context)->o, data, length); }
static sint32 write_to(void *context, const uint8 *data, uint32 length) { return card_write(&((World *)context)->o, data, length); }
static sint32 done_with(void *context) { return card_done(&((World *)context)->o); }

static uint64 time_now(void *context) { part_touch(); return ((World *)context)->now; }
static uint64 frequency(void *context) { part_touch(); return ((World *)context)->config >= H7 ? 480000000U : 216000000U; }
static std_bool irq_is_active(void *context, AthrillDeviceIrqLine line) { (void)line; part_touch(); return ((World *)context)->o.handler; }
static void end_batch(void *context) { (void)context; part_touch(); }
static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	(void)line;
	part_output('i', high);
	return 0;
}
static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	return memory(&((World *)context)->o, (uint32)address, data, size, FALSE);
}
static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	return memory(&((World *)context)->o, (uint32)address, (uint8 *)(uintptr_t)data, size, TRUE);
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	part_touch();
	*value = index == 0U ? BASE : 0x400U;
	return strcmp(name, "reg") == 0 && index < 2U ? 0 : -1;
}
static sint32 get_property(void *context, const char *name, const void **value, uint32 *size)
{
	*value = NULL;
	*size = 0;
	return strcmp(name, "athrill,stm32h7-sdmmc") == 0 && ((World *)context)->config >= H7 ? 0 : -1;
}
static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	line->value = index;
	return 0;
}
static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)name;
	(void)index;
	memset(line, 0, sizeof(*line));
	return ((World *)context)->config % 2U == 1U ? 0 : -1;
}
static sint32 gpio_drive(void *context, AthrillDeviceGpioLine line, std_bool level)
{
	(void)context;
	(void)line;
	part_output('g', level);
	return 0;
}
static sint32 dma_request(void *context, const char *name, std_bool asserted)
{
	request(&((World *)context)->o, &world_calls, context, strcmp(name, "tx") == 0 ? 1U : 0U, asserted);
	return 0;
}
static void request_tick(void *context)
{
	(void)context;
	part_wake();
}
static sint32 get_sd_card(void *context, const void **ops, void **instance)
{
	static const AthrillSdCardOps card = {command_to, read_from, write_to, done_with};
	part_touch();
	*ops = &card;
	*instance = context;
	return ((World *)context)->config == H7_EMPTY ? -1 : 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .time_frequency_hz = frequency, .irq_set = irq_set, .irq_is_active = irq_is_active, .end_batch = end_batch,
		.memory_read = memory_read, .memory_write = memory_write
	};
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = get_u32, .get_property = get_property };
	static const AthrillDeviceResourceOps resources[] = {
		{ .struct_size = sizeof(resources[0]), .get_interrupt = get_interrupt, .get_gpio = get_gpio, .gpio_drive = gpio_drive,
			.dma_request = dma_request, .get_sd_card = get_sd_card, .request_tick = request_tick },
		{ .struct_size = sizeof(resources[0]), .get_interrupt = get_interrupt, .get_gpio = get_gpio, .gpio_drive = gpio_drive,
			.get_sd_card = get_sd_card, .request_tick = request_tick }
	};
	const AthrillDeviceModelOps *model = &athrill_device_stm32_sdmmc_model;
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->node = (AthrillDeviceNode){ .path = "/mmc", .matched_compatible = "st,stm32-sdmmc", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources[config == F7 ? 0 : 1], w};
	if (model->create(&create, &w->host) != 0 || model->connect(w->host, &connect) != 0 || model->reset(w->host) != 0) {
		part_fail("cannot create the part");
	}
	return w;
}

static void close_world(void *world)
{
	athrill_device_stm32_sdmmc_model.destroy(((World *)world)->host);
	free(world);
}

static void *instance_of(void *world) { return ((World *)world)->host; }
static void carry(void *from, void *to) { ((World *)to)->o = ((World *)from)->o; }

static void set_dma(Outside *o, const PartEvent *e)
{
	o->count[0] = (uint32)e->a;
	o->count[1] = (uint32)e->b;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	const AthrillDeviceModelOps *model = &athrill_device_stm32_sdmmc_model;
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
		w->o.handler = e->a != 0U;
		return 0;
	case DMA:
		set_dma(&w->o, e);
		return 0;
	default:
		w->o.fail = (uint32)e->a;
		return 0;
	}
}

/* F */

enum { N1 = 1, N3 = 2, N4 = 4, N5 = 8, N6 = 16, N10 = 32, N11 = 64, N12 = 128, N13 = 256 };
enum { NONE, FROM_CARD, TO_CARD };
enum { POWER = 0, CLKCR = 4, ARG = 8, CMD = 0xc, RESPCMD = 0x10, RESP1 = 0x14, RESP4 = 0x20, DTIMER = 0x24, DLEN = 0x28, DCTRL = 0x2c,
	DCOUNT = 0x30, STA = 0x34, ICR = 0x38, MASK = 0x3c, FIFOCNT = 0x48, IDMACTRL = 0x50, IDMABASE0 = 0x58, FIFO = 0x80 };
enum { DCRCFAIL = 2, CTIMEOUT = 4, DTIMEOUT = 8, CMDREND = 0x40, CMDSENT = 0x80, DATAEND = 0x100, DBCKEND = 0x400, DABORT = 0x800,
	DPSMACT = 0x1000, TXFILL = 0x44000, RXFIFOHF = 0x8000, RXFIFOE = 0x80000, RXDAVL = 0x200000, IDMATE = 0x8000000 };
enum { DTEN = 1, DTDIR = 2, DMAEN = 8, CMDTRANS = 0x40, CMDSTOP = 0x80 };

#define LINES(X) X(Z01) X(A01) X(A02) X(A03) X(A04) X(T01) X(T02) X(T03) X(I01) X(I02) X(R01) X(R02) X(R03) X(R04) X(W01) X(W02) X(W03) \
	X(W04) X(W05) X(W06) X(W07) X(W08) X(K01) X(K02) X(K03) X(K04) X(K05) X(K06) X(K07) X(D01) X(D02) X(D03) X(E01) X(E02) X(E03) X(E04) \
	X(E05) X(E06) X(P01) X(P02) X(P03) X(P04)
PART_LINES(LINES);

typedef struct {
	unsigned config, known;
	uint64 now;
	uint32 r[33], flags;
	uint32 p;		/* NONE, FROM_CARD, TO_CARD */
	uint64 due;
	std_bool permit;	/* the card's offer of data still stands */
	std_bool there;		/* q */
	uint8 q[ROOM];
	uint32 n, size;		/* bytes in q, and how many it takes at most */
	std_bool rx, tx;	/* the requests as they were told */
	std_bool started;
	uint32 prior;
	Outside o;
} F;

static std_bool h7(const F *f) { return f->config >= H7; }
static uint32 word(const F *f, uint32 o) { return f->r[o / 4U]; }
static uint32 room(const F *f) { return f->there && f->size < word(f, DLEN) ? f->size : word(f, DLEN); }
static std_bool received(const F *f) { return f->there && f->p == NONE; }
static std_bool filling(const F *f) { return f->p == TO_CARD && f->due == 0U && (word(f, DCTRL) & (DTEN | DTDIR)) == DTEN; }
static std_bool wants_rx(const F *f) { return (word(f, DCTRL) & DMAEN) && received(f); }
static std_bool wants_tx(const F *f) { return filling(f) && (word(f, DCTRL) & DMAEN) && f->n < room(f); }

static uint32 status(const F *f)
{
	uint32 words = (f->n + 3U) / 4U;
	if (h7(f)) {
		return f->flags | (f->due != 0U ? DPSMACT : 0U);
	}
	if (received(f)) {
		return f->flags | (words != 0U ? RXDAVL : RXFIFOE) | (words >= 8U ? RXFIFOHF : 0U);
	}
	return f->flags | (filling(f) && !(word(f, DCTRL) & DMAEN) ? TXFILL : 0U);
}

static void interrupt(F *f)
{
	uint32 level = status(f) & word(f, MASK), rise = level & ~f->prior;
	L(I01);
	f->prior = level;
	if (level != 0U && (rise != 0U || !f->o.handler)) {
		part_output('i', 1);
	}
}

static const Calls f_calls;

static void requests(F *f)
{
	std_bool rx = wants_rx(f), tx = wants_tx(f);
	if (f->config != F7) {
		return;
	}
	L(I02);
	if (rx != f->rx) {
		f->rx = rx;
		request(&f->o, &f_calls, f, 0, rx);
	}
	if (tx != f->tx) {
		f->tx = tx;
		request(&f->o, &f_calls, f, 1, tx);
	}
}

static void drop(F *f)
{
	f->there = FALSE;
	f->n = f->size = 0;
}

static uint64 delay(const F *f, uint32 length)
{
	static const uint32 widths[] = {1, 4, 8, 1};
	uint32 c = word(f, CLKCR), divider = c & 0x3ffU;
	uint64 hz = h7(f) ? 240000000U / (divider ? 2U * divider : 1U) : 48000000U / (c & 0x400U ? 1U : (c & 0xffU) + 2U);
	uint64 bits = (uint64)length * 8U / widths[c >> (h7(f) ? 14 : 11) & 3U] + 100U;
	return bits * (h7(f) ? 480000000U : 216000000U) / hz + 1U;
}

static void begin(F *f)
{
	if (f->p == NONE || f->due != 0U || !(word(f, DCTRL) & DTDIR) != (f->p == TO_CARD)) {
		return;
	}
	if (h7(f)) {
		if (!f->started || !(word(f, IDMACTRL) & 1U) || word(f, DLEN) == 0U || ((f->known & N11) && word(f, IDMABASE0) == 0U)) {
			return;
		}
		L(D02);
	} else {
		if (!(word(f, DCTRL) & DTEN) || (f->p == TO_CARD && f->n < room(f))) {
			return;
		}
		L(D01);
	}
	L(D03);
	f->due = f->now + delay(f, f->p == TO_CARD && !h7(f) ? room(f) : word(f, DLEN));
	if (h7(f)) {
		interrupt(f);
	}
}

/* The end of a transfer: all of it moves here */
static void end(F *f)
{
	static uint8 data[4096];
	uint32 length = f->p == TO_CARD && !h7(f) ? room(f) : word(f, DLEN), base = word(f, IDMABASE0), flags = DATAEND | DBCKEND;
	sint32 memory_result = 0;
	std_bool moved;
	if (length > sizeof(data)) {
		part_fail("too long for F");
	}
	L(E01);
	memset(data, 0, sizeof(data));
	if (f->p == FROM_CARD) {
		drop(f);
		moved = f->permit && length != 0U && card_read(&f->o, data, length) == 0;
		if (!moved) {
			L(E02);
			flags = DTIMEOUT;
		} else if (h7(f)) {
			L(E03);
			memory_result = memory(&f->o, base, data, length, TRUE);
		} else {
			L(E04);
			f->there = TRUE;
			f->n = length;
			memcpy(f->q, data, length);
		}
	} else {
		L(E05);
		if (h7(f)) {
			memory_result = memory(&f->o, base, data, length, FALSE);
		} else {
			memcpy(data, f->q, f->n);
		}
		moved = f->permit && length != 0U && (h7(f) || f->there) && card_write(&f->o, data, length) == 0;
		flags = moved ? flags : DCRCFAIL;
		drop(f);
	}
	if (moved) {
		(void)card_done(&f->o);
		f->r[DCOUNT / 4] = 0;
	}
	L(E06);
	if (memory_result != 0 && !(f->known & N13)) {
		flags |= IDMATE;
	}
	if (h7(f) && !(f->known & N6)) {
		f->r[DCTRL / 4] &= ~(uint32)DTEN;
	}
	f->p = NONE;
	f->permit = f->started = FALSE;
	f->due = 0;
	f->flags |= flags;
	requests(f);
	interrupt(f);
}

static void advance(F *f)
{
	if (h7(f)) {
		L(T01);
		begin(f);
	}
	if (f->due != 0U && f->now >= f->due) {
		L(T02);
		end(f);
	}
}

static void command(F *f)
{
	uint32 c = word(f, CMD), index = c & 0x3fU, wait = c >> (h7(f) ? 8 : 6) & 3U;
	AthrillSdResponse a;
	if (!(f->known & N1) && ((word(f, POWER) & 3U) != 3U || (!h7(f) && !(word(f, CLKCR) & 0x100U)))) {
		L(K01);
		return;
	}
	if (h7(f) && !(f->known & N4)) {
		f->r[CMD / 4] &= ~0x1000U;
	}
	if (h7(f) && !(f->known & N6) && ((word(f, DCTRL) & DTEN) || ((c & CMDTRANS) && word(f, DLEN) == 0U))) {
		L(K02);
		f->r[DCTRL / 4] &= c & CMDTRANS && word(f, DLEN) == 0U ? ~(uint32)DTEN : UINT32_MAX;
		return;
	}
	if ((h7(f) ? (c & CMDSTOP) != 0U : index == 12U) && f->p != NONE) {
		L(K03);
		f->p = NONE;
		f->permit = f->started = FALSE;
		f->due = 0;
		drop(f);
		f->flags |= h7(f) ? DABORT : DTIMEOUT;
	}
	L(K04);
	std_bool silent = f->config == H7_EMPTY || card_command(&f->o, index, word(f, ARG), &a) != 0 || a.kind > ATHRILL_SD_RESPONSE_LONG;
	if (silent) {
		memset(&a, 0, sizeof(a));
	} else {
		f->permit = a.data != ATHRILL_SD_DATA_NONE;
	}
	if (wait == 0U || (wait == 2U && (!h7(f) || (f->known & N4)))) {
		L(K05);
		f->flags |= CMDSENT;
	} else if (a.kind == ATHRILL_SD_RESPONSE_NONE) {
		f->flags |= CTIMEOUT;
	} else {
		L(K06);
		f->r[RESPCMD / 4] = a.has_index ? index : 63U;
		memcpy(&f->r[RESP1 / 4], a.words, sizeof(a.words));
		f->r[RESP4 / 4] &= f->known & N3 ? UINT32_MAX : ~1U;
		f->flags |= CMDREND;
	}
	if (a.data != ATHRILL_SD_DATA_NONE) {
		L(K07);
		drop(f);
		f->p = a.data == ATHRILL_SD_DATA_READ ? FROM_CARD : TO_CARD;
		f->started = (c & CMDTRANS) != 0U;
		f->r[DCOUNT / 4] = word(f, DLEN);
		begin(f);
	}
	requests(f);
	interrupt(f);
}

static uint32 port_read(F *f)
{
	uint32 value = 0, count = f->n < 4U ? f->n : 4U;
	L(P01);
	for (uint32 i = 0; i < count; i++) {
		value |= (uint32)f->q[i] << (8U * i);
	}
	f->n -= count;
	memmove(f->q, f->q + count, f->n);
	if (f->n == 0U) {
		L(P02);
		drop(f);
	}
	requests(f);
	interrupt(f);
	return value;
}

static void port_write(F *f, uint32 value)
{
	if (!filling(f) || ((word(f, DCTRL) & DMAEN) && f->n >= room(f))) {
		L(P04);
		return;
	}
	L(P03);
	if (!f->there) {
		f->there = TRUE;
		f->size = word(f, DLEN);
	}
	for (uint32 i = 0; i < 4U && f->n < room(f); i++) {
		f->q[f->n++] = (uint8)(value >> (8U * i));
	}
	begin(f);
	requests(f);
	interrupt(f);
}

static uint32 read_word(F *f, uint32 o)
{
	advance(f);
	if (o == STA) {
		L(R01);
		return status(f);
	}
	if (!h7(f) && o == FIFOCNT) {
		L(R02);
		return (f->n + 3U) / 4U;
	}
	if (!h7(f) && o >= FIFO && received(f)) {
		return port_read(f);
	}
	if (o > FIFO || o == ICR) {
		L(R04);
		return 0;
	}
	L(R03);
	return word(f, o);
}

/* What the H7 does not let a program change now */
static std_bool locked(const F *f, uint32 o)
{
	return h7(f) && ((f->due != 0U && ((!(f->known & N5) && (o == CLKCR || o == DTIMER || o == DLEN || o == DCTRL || o == IDMABASE0)) ||
		(!(f->known & N12) && o == IDMACTRL))) || (!(f->known & N5) && o == POWER && (word(f, POWER) & 3U) == 3U));
}

static void write_word(F *f, uint32 o, uint32 mask, uint32 v)
{
	advance(f);
	if (!h7(f) && o >= FIFO) {
		port_write(f, v);
		return;
	}
	if (o == ICR) {
		L(W01);
		f->flags &= ~(v & (h7(f) ? 0x1fe00fffU : 0x4005ffU));
		interrupt(f);
		return;
	}
	if (o > FIFO || o == STA || o == RESPCMD || o == DCOUNT || (!h7(f) && o == FIFOCNT) || (!(f->known & N3) && o >= RESP1 && o <= RESP4) ||
		locked(f, o)) {
		L(W02);
		return;
	}
	L(W03);
	f->r[o / 4U] = ((word(f, o) & ~mask) | v) & (o == DLEN ? 0x1ffffffU : UINT32_MAX);
	if (o == CMD && (word(f, CMD) & (h7(f) ? 0x1000U : 0x400U))) {
		L(W04);
		command(f);
	} else if (o == MASK) {
		L(W05);
		interrupt(f);
	} else if (!h7(f) && o == DCTRL) {
		if (word(f, DCTRL) & DTEN) {
			begin(f);
		} else if (f->due != 0U) {
			L(W06);
			f->due = 0;
			f->p = NONE;
			f->permit = FALSE;
			if (!(f->known & N10)) {
				drop(f);
			}
		}
		requests(f);
		interrupt(f);
	} else if (h7(f) && (o == DCTRL || o == DLEN || o == IDMACTRL || o == IDMABASE0)) {
		if (o == DCTRL && (v & DTEN) && f->p != NONE) {
			L(W07);
			f->started = TRUE;
		}
		if (!(word(f, IDMACTRL) & 1U)) {
			L(W08);
			f->due = 0;
		}
		begin(f);
	}
}

static uint32 f_port_read(void *context) { return read_word(context, FIFO); }
static void f_port_write(void *context, uint32 value) { write_word(context, FIFO, UINT32_MAX, value); }
static const Calls f_calls = {f_port_read, f_port_write};

static uint64 access(F *f, const PartEvent *e)
{
	uint64 d = offset_of(e);
	uint32 z = size_of(e), o = (uint32)d & ~3U, b = 8U * ((uint32)d & 3U), mask = (z == 4U ? UINT32_MAX : (1U << (8U * z)) - 1U) << b;
	if (d >= 0x400U || (z != 1U && z != 2U && z != 4U) || e->op == READ_NULL) {
		L(A01);
		return UINT64_MAX;
	}
	if (h7(f) && z != 4U && !(f->known & N5)) {
		L(A02);
		return UINT64_MAX;
	}
	if (e->op == READ) {
		L(A03);
		return read_word(f, o) >> b;
	}
	L(A04);
	write_word(f, o, mask, (uint32)e->b << b & mask);
	return 0;
}

static uint64 tick(F *f)
{
	advance(f);
	L(T03);
	f->prior = status(f) & word(f, MASK);
	if (f->prior != 0U && !f->o.handler) {
		part_output('i', 1);
	}
	if (h7(f) || f->prior != 0U) {
		part_output('y', 0);
	}
	return f->due == 0U ? UINT64_MAX : f->due - f->now;
}

static void reset_part(F *f, std_bool told)
{
	L(Z01);
	memset(f->r, 0, sizeof(f->r));
	drop(f);
	f->flags = f->p = f->prior = 0;
	f->due = 0;
	f->permit = f->rx = f->tx = f->started = FALSE;
	if (told && f->config % 2U == 1U) {
		part_output('g', 1);
	}
}

static void start(void *context, unsigned config)
{
	((F *)context)->config = config;
	reset_part(context, FALSE);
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
		reset_part(f, TRUE);
		return 0;
	case HANDLER:
		f->o.handler = e->a != 0U;
		return 0;
	case DMA:
		set_dma(&f->o, e);
		return 0;
	case FAIL:
		f->o.fail = (uint32)e->a;
		return 0;
	default:
		return access(f, e);
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	const std_bool seven = h7(f);
	for (uint32 o = 0; o <= FIFO; o += 4U) {
		if (o != STA && o != ICR && (seven || (o != FIFOCNT && o != FIFO))) {
			part_x(to, seven ? "regs" : "f7.regs", word(f, o));
		}
	}
	part_x(to, seven ? "sta" : "f7.sta", f->flags);
	part_x(to, seven ? "pending" : "f7.pending", f->p);
	part_x(to, seven ? "done_at" : "f7.done_at", f->due);
	if (seven) {
		part_x(to, "started", f->started);
		part_x(to, "seen", (f->prior & DPSMACT) != 0U);
		part_x(to, "permit", f->permit && f->p != NONE);
		return;
	}
	part_x(to, "f7.tx_request", f->tx);
	part_x(to, "permit", f->permit && f->p != NONE);
	part_x(to, "present", f->there);
	if (f->there) {
		if (f->p == TO_CARD) {
			part_x(to, "f7.fifo_size", f->size);
		}
		part_x(to, "length", f->n);
		part_x_bytes(to, "fifo", f->q, f->n);
	}
}

static uint64 due(const void *context)
{
	const F *f = context;
	return f->due != 0U ? f->due : PART_NO_CLOCK;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	const std_bool seven = h7(f);
	uint64 p = part_value(saved, seven ? "pending" : "f7.pending"), at = part_value(saved, seven ? "done_at" : "f7.done_at");
	PART_CHECK(at == 0U || (p != 0U && at >= clock), "C01");
	PART_CHECK(p != 0U || part_value(saved, "permit") == 0U, "C02");
	PART_CHECK(!(part_value(saved, seven ? "sta" : "f7.sta") & ~(uint64)(seven ? 0xdce : 0x5ce)), "C03");
	if (seven) {
		PART_CHECK(p != 0U || part_value(saved, "started") == 0U, "C04");
		PART_CHECK(part_value(saved, "seen") == 0U || (word(f, MASK) & DPSMACT), "C05");
	} else {
		PART_CHECK(p != FROM_CARD || part_value(saved, "present") == 0U, "C06");
		PART_CHECK(part_value(saved, "present") == 0U || p != TO_CARD || part_value(saved, "length") <= part_value(saved, "f7.fifo_size"), "C07");
	}
}

enum { ON7 = 0x102, SHORT7 = 0x440, SHORT = 0x1100 };	/* CLKCR of the F7: 12 MHz. CMD: a command with a short response */

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 indexes[] = {17, 17, 18, 24, 24, 25, 13, 12, 8, 2, 0, 6, 17, 24}, lengths[] = {0, 4, 8, 8, 5, 16, 40, 64, 512};
	static const uint32 masks[] = {0, 0x40, 0x100, 0x1000, 0x1140, 0x200000, 0x40000, 0xffffffff}, sizes[] = {4, 4, 4, 2, 1};
	static const uint32 others[] = {POWER, CLKCR, DTIMER, RESP1, RESP4, 0x40, 0x54, 0x5c, 0x7c, STA, RESPCMD, DCOUNT, FIFOCNT, IDMABASE0};
	const F *f = context;
	uint32 what = part_random(random, 100), size = PART_PICK(random, sizes);
	std_bool seven = h7(f);
#define SET(offset, value) (PartEvent){WRITE, AT_SIZE(offset, 4), value}
	if (what < 16U) {
		uint32 index = PART_PICK(random, indexes);
		uint32 wait = part_random(random, 6) ? 1U : part_random(random, 4);
		if (!seven) {
			return SET(CMD, 0x400U | wait << 6 | index);
		}
		uint32 cmd = 0x1000U | wait << 8 | index | (part_random(random, 3) ? CMDTRANS : 0U);
		return SET(CMD, cmd | (index == 12U || !part_random(random, 9) ? CMDSTOP : 0U));
	}
	if (what < 30U) {
		uint32 direction = f->p != NONE && part_random(random, 6) ? (f->p == FROM_CARD ? DTDIR : 0U) : part_random(random, 2) * 2U;
		uint32 enable = part_random(random, 5) ? DTEN : 0U;
		return SET(DCTRL, enable | direction | (part_random(random, 2) ? DMAEN : 0U));
	}
	if (what < 38U) {
		return SET(DLEN, PART_PICK(random, lengths));
	}
	if (what < 52U && !seven) {
		std_bool write = part_random(random, 5) != 0U;
		uint32 offset = FIFO + 4U * part_random(random, 32);
		return (PartEvent){write && f->p != NONE ? WRITE : READ, AT_SIZE(offset, size), part_random(random, UINT32_MAX)};
	}
	if (what < 52U) {
		return part_random(random, 2) ? SET(IDMACTRL, part_random(random, 4) != 0U) : SET(IDMABASE0, 1024U * part_random(random, 3));
	}
	if (what < 60U) {
		return SET(ICR, part_random(random, 3) ? UINT32_MAX : 0x540);
	}
	if (what < 66U) {
		return SET(MASK, PART_PICK(random, masks));
	}
	if (what < 78U) {
		return (PartEvent){READ, AT_SIZE(part_random(random, 2) ? STA : part_random(random, 0x90), size), 0};
	}
	if (what < 82U) {
		return SET(ARG, part_random(random, 256));
	}
	if (what < 88U) {
		uint32 o = PART_PICK(random, others);
		return (PartEvent){WRITE, AT_SIZE(o, size), o == POWER ? 3U : o == CLKCR ? (seven ? 5U : ON7) + part_random(random, 3) : part_random(random, 256)};
	}
	if (what < 92U) {
		return (PartEvent){HANDLER, part_random(random, 2), 0};
	}
	if (what < 96U) {
		uint32 stream = part_random(random, 6);
		return (PartEvent){DMA, stream, part_random(random, 6)};
	}
	return what < 99U ? (PartEvent){FAIL, part_random(random, 2) ? 0U : 1U << part_random(random, 5), 0} : (PartEvent){RESET, 0, 0};
#undef SET
}

/* What is said for F01 to F26 in the document */
#define WS(offset, size, value, outputs) {0, {WRITE, AT_SIZE(offset, size), value}, 0, outputs}
#define RS(offset, size, result) {0, {READ, AT_SIZE(offset, size), 0}, result, ""}
#define W(offset, value, outputs) WS(offset, 4, value, outputs)
#define R(offset, result) RS(offset, 4, result)
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 0}, -1, ""}
#define AFTER(wait, result, outputs) {wait, {TICK, 0, 0}, result, outputs}
#define ACTIVE(on) {0, {HANDLER, on, 0}, 0, ""}
#define SET_DMA(rx, tx) {0, {DMA, rx, tx}, 0, ""}
#define FAILS(what) {0, {FAIL, what, 0}, 0, ""}
#define DO_RESET(outputs) {0, {RESET, 0, 0}, 0, outputs}
#define UP7 W(POWER, 3, ""), W(CLKCR, ON7, "")
#define UP W(POWER, 3, ""), W(CLKCR, 5, ""), W(IDMACTRL, 1, ""), W(IDMABASE0, 1024, "")
#define V1 "67305985"		/* bytes 1 2 3 4 */
#define V2 "134678021"		/* bytes 5 6 7 8 */
enum { T7 = 164 * 18 + 1, TH = 164 * 20 + 1 };	/* 8 bytes on one line */

static const PartStep f01[] = {
	R(POWER, 0), R(STA, 0), BAD(READ, 0, 3), BAD(WRITE, -4, 4), BAD(READ, 0x400, 4), BAD(READ_NULL, 0, 4), W(CMD, 0x400, ""), R(STA, 0),
	W(POWER, 3, ""), W(CMD, 0x400, ""), W(CLKCR, ON7, ""), W(CMD, 0x400, "c0 a0"), R(STA, CMDSENT), DO_RESET("g1"), R(STA, 0), R(POWER, 0)
};
static const PartStep f02[] = {
	W(ARG, 0x11223344, ""), WS(ARG + 1, 1, 0xaa, ""), R(ARG, 0x1122aa44), RS(ARG + 1, 1, 0x1122aa), W(RESP1 + 4, 7, ""), R(RESP1 + 4, 0),
	W(DLEN, UINT32_MAX, ""), R(DLEN, 0x1ffffff), W(STA, 7, ""), R(STA, 0), W(FIFOCNT, 7, ""), R(FIFOCNT, 0), R(ICR, 0), R(0x84, 0)
};
static const PartStep f02_h7[] = {
	W(ARG, 0x11223344, ""), BAD(WRITE, ARG, 1), BAD(READ, ARG, 2), R(ARG, 0x11223344), W(RESP1 + 4, 7, ""), R(RESP1 + 4, 0),
	W(FIFO, 9, ""), R(FIFO, 9), W(FIFO + 4, 9, ""), R(FIFO + 4, 0)
};
static const PartStep f03[] = {
	UP7, W(ARG, 0x1aa, ""), W(CMD, SHORT7 | 8, "c8 a426"), R(STA, CMDREND), R(RESPCMD, 8), R(RESP1, 0x1aa), W(ICR, CMDREND, ""), R(STA, 0),
	W(CMD, 0x4c2, "c2 a426"), R(RESPCMD, 63), R(RESP1, 1), R(RESP1 + 4, 2), R(RESP1 + 8, 3), R(RESP4, 4), W(CMD, 0x488, "c8 a426"),
	R(STA, CMDREND | CMDSENT)
};
static const PartStep f04[] = {
	UP, W(ARG, 5, ""), W(CMD, 0x1200 | 8, "c8 a5"), R(STA, CMDREND), R(RESP1, 5), R(CMD, 0x208), W(CMD, SHORT | 6, "c6 a5"),
	R(STA, CMDREND | CTIMEOUT), FAILS(NO_COMMAND), W(ICR, UINT32_MAX, ""), W(CMD, SHORT | 8, "c8 a5"), R(STA, CTIMEOUT), R(RESP1, 5),
	FAILS(0), W(CMD, 0x1300 | 2, "c2 a5"), R(RESPCMD, 63), R(RESP1, 1), R(RESP1 + 4, 2), R(RESP1 + 8, 3), R(RESP4, 4)
};
static const PartStep f04_empty[] = {UP, W(CMD, SHORT | 8, ""), R(STA, CTIMEOUT), W(CMD, 0x1000, ""), R(STA, CTIMEOUT | CMDSENT)};
static const PartStep f05[] = {
	UP7, W(CMD, SHORT7 | 8, "c8 a0"), W(MASK, CMDREND | CMDSENT, "i1"), ACTIVE(1), AFTER(1, -1, "y0"), W(MASK, CMDREND | CMDSENT, ""),
	W(CMD, 0x400, "c0 a0 i1"), ACTIVE(0), AFTER(1, -1, "i1 y0"), W(ICR, CMDREND | CMDSENT, ""), AFTER(1, -1, "")
};
static const PartStep f06[] = {
	UP, W(DCTRL, DTDIR, ""), W(CMD, SHORT | CMDTRANS | 17, ""), R(STA, 0), W(DLEN, 8, ""), W(DCTRL, DTEN | DTDIR, ""), W(CMD, SHORT | 17, ""),
	W(DCTRL, DTDIR, ""), W(CMD, SHORT | CMDTRANS | 17, "c17 a0"), R(STA, CMDREND | DPSMACT), W(DLEN, 4, ""), W(DCTRL, 0, ""), W(CLKCR, 9, ""),
	W(IDMABASE0, 0, ""), W(IDMACTRL, 0, ""), W(POWER, 0, ""), R(DLEN, 8), R(DCTRL, DTDIR), R(CLKCR, 5), R(IDMABASE0, 1024), R(IDMACTRL, 1),
	R(POWER, 3), AFTER(TH - 1, 1, "y0"), AFTER(1, -1, "R8 m1024 w" V1 " w" V2 " e0 y0"), R(STA, CMDREND | DATAEND | DBCKEND), R(DCOUNT, 0)
};
static const PartStep f07[] = {
	UP7, SET_DMA(2, 0), W(DLEN, 8, ""), W(DCTRL, DTEN | DTDIR | DMAEN, ""), W(CMD, SHORT7 | 17, "c17 a0"), R(DCOUNT, 8), AFTER(T7 - 1, 1, ""),
	AFTER(1, -1, "R8 e0 r1 v" V1 " r0 v" V2), R(STA, CMDREND | DATAEND | DBCKEND)
};
static const PartStep f08[] = {
	UP7, W(DLEN, 8, ""), W(DCTRL, DTEN | DTDIR, ""), W(CMD, SHORT7 | 17, "c17 a0"), AFTER(T7, -1, "R8 e0"),
	R(STA, CMDREND | DATAEND | DBCKEND | RXDAVL), R(FIFOCNT, 2), R(FIFO, 67305985), R(FIFOCNT, 1), R(FIFO + 0x40, 134678021),
	R(STA, CMDREND | DATAEND | DBCKEND), R(FIFOCNT, 0), R(DCOUNT, 0)
};
static const PartStep f09[] = {
	UP7, W(DLEN, 8, ""), W(CMD, SHORT7 | 24, "c24 a0"), W(DCTRL, DTEN, ""), R(STA, CMDREND | TXFILL), W(FIFO, 1, ""), R(FIFOCNT, 1),
	W(FIFO, 2, ""), R(STA, CMDREND), W(FIFO, 3, ""), AFTER(T7, -1, "W8 w1 w2 e0"), R(STA, CMDREND | DATAEND | DBCKEND)
};
static const PartStep f09_dma[] = {
	UP7, W(DLEN, 8, ""), SET_DMA(0, 9), W(CMD, SHORT7 | 24, "c24 a0"), W(DCTRL, DTEN | DMAEN, "t1 t0"), AFTER(T7, -1, "W8 w1 w2 e0")
};
static const PartStep f10[] = {
	UP, W(DLEN, 8, ""), W(CMD, SHORT | CMDTRANS | 24, "c24 a0"), AFTER(TH, -1, "l1024 W8 w" V1 " w" V2 " e0 y0")
};
static const PartStep f11[] = {
	UP, W(DLEN, 8, ""), W(CMD, SHORT | 17, "c17 a0"), AFTER(TH, -1, "y0"), W(DCTRL, DTEN | DTDIR, ""), AFTER(0, TH, "y0"),
	AFTER(TH, -1, "R8 m1024 w" V1 " w" V2 " e0 y0"), R(DCTRL, DTDIR)
};
static const PartStep f13[] = {
	UP, W(DLEN, 8, ""), FAILS(NO_MEMORY), W(CMD, SHORT | CMDTRANS | 24, "c24 a0"), AFTER(TH, -1, "l1024 W8 w0 w0 e0 y0"),
	R(STA, CMDREND | DATAEND | DBCKEND | IDMATE), W(ICR, UINT32_MAX, ""), R(STA, 0)
};
#define TRY(command, control, outputs, flags) W(ICR, UINT32_MAX, ""), W(DCTRL, control, ""), W(CMD, SHORT7 | (command), \
	command == 17 ? "c17 a0" : "c24 a0"), W(FIFO, 1, ""), W(FIFO, 2, ""), AFTER(T7, -1, outputs), R(STA, CMDREND | (flags))
static const PartStep f14[] = {
	UP7, W(DLEN, 8, ""), FAILS(NO_READ), TRY(17, DTEN | DTDIR, "R8", DTIMEOUT), R(DCOUNT, 8), FAILS(NO_WRITE),
	TRY(24, DTEN, "W8 w1 w2", DCRCFAIL), FAILS(NO_DONE), TRY(24, DTEN, "W8 w1 w2 e0", DATAEND | DBCKEND), R(DCOUNT, 0)
};
static const PartStep f15[] = {
	UP7, W(DLEN, 8, ""), W(DCTRL, DTEN | DTDIR, ""), W(CMD, SHORT7 | 17, "c17 a0"), W(CMD, SHORT7 | 12, "c12 a0"),
	R(STA, CMDREND | DTIMEOUT), AFTER(T7, -1, "")
};
static const PartStep f15_h7[] = {
	UP, W(DLEN, 8, ""), W(DCTRL, DTDIR, ""), W(CMD, SHORT | CMDTRANS | 17, "c17 a0"), W(CMD, SHORT | 12, "c12 a0"), R(STA, CMDREND | DPSMACT),
	W(CMD, SHORT | CMDSTOP | 12, "c12 a0"), R(STA, CMDREND | DABORT), AFTER(TH, -1, "y0")
};
static const PartStep f16[] = {
	UP7, W(DLEN, 8, ""), W(CMD, SHORT7 | 24, "c24 a0"), W(DCTRL, DTEN, ""), W(FIFO, 1, ""), W(DCTRL, 0, ""), R(FIFOCNT, 1),
	W(DCTRL, DTEN, ""), W(FIFO, 2, ""), W(DCTRL, 0, ""), R(FIFOCNT, 0), R(STA, CMDREND), AFTER(T7, -1, "")
};
static const PartStep f17[] = {
	UP7, W(DLEN, 8, ""), W(CMD, SHORT7 | 24, "c24 a0"), W(DCTRL, DTEN | DMAEN, "t1"), W(FIFO, 1, ""), W(DLEN, 4, ""), AFTER(9, -1, ""),
	W(DCTRL, DTEN | DMAEN, "t0"), AFTER(132 * 18 + 1, -1, "W4 w1 e0")
};
static const PartStep f18[] = {
	UP7, W(DLEN, 8, ""), W(DCTRL, DTEN | DTDIR, ""), W(CMD, SHORT7 | 17, "c17 a0"), W(CMD, SHORT7 | 13, "c13 a0"), AFTER(T7, -1, ""),
	R(STA, CMDREND | DTIMEOUT), W(CMD, SHORT7 | 17, "c17 a0"), W(ARG, 4, ""), AFTER(100, T7 - 100, ""), W(CMD, SHORT7 | 17, "c17 a4"),
	AFTER(T7 - 100, -1, "R8 e0"), R(FIFO, 134678021)
};
static const PartStep f20[] = {
	UP7, W(DLEN, 5, ""), W(DCTRL, DTEN | DTDIR, ""), W(CMD, SHORT7 | 17, "c17 a0"), AFTER(140 * 18 + 1, -1, "R5 e0"), R(FIFO + 4, 67305985),
	RS(0xfc, 1, 5), R(FIFO, 0), W(CMD, SHORT7 | 24, "c24 a0"), W(DLEN, 8, ""), W(DCTRL, DTEN, ""), WS(FIFO + 1, 1, 0x33, ""), R(FIFOCNT, 1),
	W(FIFO, 7, ""), AFTER(T7, -1, "W8 w13056 w7 e0")
};
static const PartStep f22[] = {
	W(POWER, 3, ""), W(CLKCR, 0x902, ""), W(DLEN, 512, ""), W(DCTRL, DTEN | DTDIR, ""), W(CMD, SHORT7 | 17, "c17 a0"), W(CLKCR, 0x500, ""),
	AFTER(20232, 1, ""), AFTER(1, -1, "R512 e0"), R(STA, CMDREND | DATAEND | DBCKEND | RXDAVL | RXFIFOHF), R(FIFOCNT, 128), W(DLEN, 8, ""),
	W(CMD, SHORT7 | 17, "c17 a0"), AFTER(0, 164 * 9 / 2 + 1, ""), AFTER(5000, -1, "R8 e0")
};
static const PartStep f23[] = {
	UP, W(IDMABASE0, 0, ""), W(DLEN, 8, ""), W(DCTRL, DTDIR, ""), W(CMD, SHORT | CMDTRANS | 24, "c24 a0"), AFTER(0, -1, "y0"),
	W(DCTRL, 0, ""), AFTER(0, TH, "y0"), W(MASK, DPSMACT, "i1"), AFTER(TH, -1, "l0 W8 w" V1 " w" V2 " e0 y0")
};
static const PartStep f25[] = {
	UP7, W(DLEN, 8, ""), W(CMD, SHORT7 | 24, "c24 a0"), W(DCTRL, DTEN, ""), W(DLEN, 0, ""), W(FIFO, 1, ""), R(STA, CMDREND),
	AFTER(100 * 18 + 1, -1, ""), R(STA, CMDREND | DCRCFAIL)
};
static const PartStep f26[] = {
	UP7, W(DLEN, 8, ""), W(CMD, SHORT7 | 24, "c24 a0"), W(DCTRL, DTEN, ""), W(FIFO, 1, ""), W(DLEN, 64, ""), W(FIFO, 2, ""),
	AFTER(T7, -1, "W8 w1 w2 e0")
};

/* Filled in by main(): each word that can be written, for the F7 and the H7 */
static PartStep f02_all[2][64];
enum { WORDS_F7 = 23, WORDS_H7 = 25 };	/* without RESPCMD to RESP4, DCOUNT, STA, ICR, and FIFOCNT and FIFO of the F7 */

static void fill_all(void)
{
	for (uint32 seven = 0; seven < 2U; seven++) {
		const uint32 count = seven ? WORDS_H7 : WORDS_F7;
		uint32 n = 0;
		for (uint32 o = 0; o <= FIFO; o += 4U) {
			if ((o >= RESPCMD && o <= RESP4) || (o >= DCOUNT && o <= ICR) || (!seven && (o == FIFOCNT || o == FIFO))) {
				continue;
			}
			f02_all[seven][n] = (PartStep)W(o, 0x103U + o, "");
			f02_all[seven][count + n++] = (PartStep)R(o, 0x103U + o);
		}
	}
}

static const PartScript scripts[] = {
	{"F02 all F7", F7, f02_all[0], 2 * WORDS_F7, FALSE, FALSE}, {"F02 all H7", H7, f02_all[1], 2 * WORDS_H7, FALSE, FALSE},
	PART_SCRIPT("F01", F7_PLAIN, f01), PART_SCRIPT("F02 F7", F7, f02), PART_SCRIPT("F02 H7", H7, f02_h7), PART_SCRIPT("F03", F7, f03),
	PART_SCRIPT("F04", H7, f04), PART_SCRIPT("F04 no card", H7_EMPTY, f04_empty), PART_SCRIPT("F05", F7, f05), PART_SCRIPT("F06", H7, f06),
	PART_SCRIPT("F07", F7, f07), PART_SCRIPT("F08", F7, f08), PART_SCRIPT("F09", F7_PLAIN, f09), PART_SCRIPT("F09 DMA", F7, f09_dma),
	PART_SCRIPT("F10", H7, f10), PART_SCRIPT("F11", H7, f11), PART_SCRIPT("F13", H7, f13), PART_SCRIPT("F14", F7, f14),
	PART_SCRIPT("F15 F7", F7, f15), PART_SCRIPT("F15 H7", H7, f15_h7), PART_SCRIPT("F16", F7, f16), PART_SCRIPT("F17", F7, f17),
	PART_SCRIPT("F18", F7, f18), PART_SCRIPT("F20", F7, f20), PART_SCRIPT("F22", F7, f22), PART_SCRIPT("F23", H7, f23),
	PART_SCRIPT("F25", F7, f25), PART_SCRIPT("F26", F7, f26)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, word(f, RESPCMD) == 63U)
AT(s02, f->p == FROM_CARD && f->due > t)
AT(s03, f->p == TO_CARD && f->due == 0U && f->n != 0U)
AT(s04, h7(f) && f->p != NONE && !f->started)
AT(s05, f->config == F7 && f->tx != wants_tx(f))
AT(s06, f->p != NONE && !f->permit)
AT(s07, f->p == NONE && f->n != 0U && (f->known & N10) && !(f->flags & DATAEND) && !(word(f, DCTRL) & DTEN))
AT(s08, received(f) && f->n != 0U && f->n < word(f, DLEN))
AT(s09, (f->prior & DPSMACT) && f->due == 0U)
AT(s10, h7(f) && f->started && f->due == 0U)
AT(s11, received(f) && f->n == 0U)
AT(s12, f->there && f->p == TO_CARD && f->size < word(f, DLEN))
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}, {"S10", s10},
	{"S11", s11}, {"S12", s12}
};

static const PartKnown known[] = {
	{"N1", "#312"}, {"N3", "#312"}, {"N4", "#312"}, {"N5", "#312"}, {"N6", "#312"}, {"N10", "#281"}, {"N11", "#312"}, {"N12", "#281"},
	{"N13", "#281"}
};

static const PartNeedless needless[] = {
	{"limit f7.regs", "DLEN: the code adds 4 to it and takes so much memory. Near 32 bits it would be too little"},
	{"limit regs", "DLEN, as above. The H7 takes DLEN bytes"},
	{"limit length", "a file can have more bytes than fifo_size says. They would be copied into a buffer of that size"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 0, 1, 100, 2000, 3281, 25000};
	static const char *const each[] = {"regs", "f7.regs", NULL};
	const PartCheck check = {
		.name = "stm32-sdmmc", .state = athrill_device_stm32_sdmmc_model.state, .configs = CONFIG_COUNT, .open = open_world,
		.close = close_world, .instance = instance_of, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event,
		.tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known), .needless = needless,
		.needless_count = PART_COUNT(needless), .each = each
	};
	fill_all();
	return part_check_main(&check, argc, argv);
}
