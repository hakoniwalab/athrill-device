/* docs/design/state/bcm2835-usb.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BASE 0x3F980000ULL
enum { LINE_NUMBER = 9, MEM = 0x800, CHANNELS = 8, REPORTS = 256, USAGES = 0xE8 };
enum { REQUEST_AT = 0x100, BYTE_AT = 0x140, ROOM_AT = 0x200 };
/* The registers */
enum { AHB = 0x08, USBCFG = 0x0C, RSTCTL = 0x10, STATUS = 0x14, MASK = 0x18, RXSIZE = 0x24, NPSIZE = 0x28, PSIZE = 0x100, CFG = 0x400, INTERVAL = 0x404,
	NUMBER = 0x408, CHANNEL_MASK = 0x418, PORT = 0x440, POWER_CTL = 0xE00 };
#define CH(n, at) (0x500U + 0x20U * (n) + (at))
enum { CHAR = 0, SPLIT = 4, INT = 8, INTMASK = 12, SIZE = 16, DMA = 20 };
/* Their bits */
enum { GLOBAL = 1, USES_DMA = 1 << 5, SOF = 1 << 3, OF_PORT = 1 << 24, OF_CHANNEL = 1 << 25 };
enum { HERE = 1, PLUGGED = 2, ON = 4, SWITCHED = 8, TOO_MUCH = 32, WAKE = 64, SLEEP = 128, HOLD = 256, POWER = 4096, FULL = 1 << 17 };
#define START_IT (1U << 31)
#define STOP_IT (1U << 30)
#define IN (1U << 15)
enum { DONE = 1, HALTED = 2, NO_MEMORY = 4, STALLED = 8, NOTHING = 16, TAKEN = 32, FAILED = 128 };
#define DATA0 0U
#define DATA1 (2U << 29)
#define SETUP (3U << 29)
#define PACKETS(n) ((uint32)(n) << 19)

/* P: a clock of 1 MHz, one in which nothing fits, no device */
enum { MICROSECONDS, ODD, EMPTY, CONFIG_COUNT };
static const uint64 rates[CONFIG_COUNT] = {1000000, 1300000003, 1000000};

/* SEND: a: channel | dma << 8, b: HCCHAR << 32 | HCTSIZ. POINTER: a: x | y << 32, b: buttons | wheel << 8 */
enum { READ, WRITE, PUT, SEND, KEY, POINTER, TICK, RESET };

static uint32 low(uint64 v) { return (uint32)v; }
static uint32 high(uint64 v) { return (uint32)(v >> 32); }

static uint64 sum_of(const uint8 *data, uint32 size)
{
	uint64 sum = size;
	for (uint32 i = 0; i < size; i++) {
		sum = (sum * 257U + data[i]) % 1000003U;
	}
	return sum;
}

static int mem_read(const uint8 *mem, uint64 at, void *data, uint32 size)
{
	if (at > MEM || size > MEM - at) {
		return -1;
	}
	memcpy(data, mem + at, size);
	return 0;
}

static int mem_write(uint8 *mem, uint64 at, const void *data, uint32 size)
{
	if (at > MEM || size > MEM - at) {
		return -1;
	}
	memcpy(mem + at, data, size);
	part_output('a', at);
	part_output('d', sum_of(data, size));
	return 0;
}

static void put(uint8 *mem, const PartEvent *e)
{
	for (unsigned i = 0; i < 8U; i++) {
		mem[e->a + i] = (uint8)(e->b >> (8U * i));
	}
}

/* The world around the model */

static const AthrillDeviceModelOps *const model = &athrill_device_bcm2835_usb_model;

typedef struct {
	void *usb;
	unsigned config;
	uint64 clock;
	const AthrillDeviceInputOps *input;
	void *input_of;
	uint8 mem[MEM];
	AthrillDeviceNode node;
} World;

static sint32 get_property(void *context, const char *key, const void **data, uint32 *size)
{
	*data = "";
	*size = 0;
	return ((World *)context)->config != EMPTY && strcmp(key, "athrill,usb-input") == 0 ? 0 : -1;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = BASE;
	*size = 0x10000;
	return index == 0U ? 0 : -1;
}

static uint64 frequency(void *context) { return rates[((World *)context)->config]; }
static uint64 time_now(void *context) { part_touch(); return ((World *)context)->clock; }
static sint32 irq_set(void *context, AthrillDeviceIrqLine irq, std_bool level)
{
	(void)context;
	part_output(irq.value == LINE_NUMBER ? 'i' : 'x', level);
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
	irq->value = LINE_NUMBER;
	return name == NULL && index == 0U ? 0 : -1;
}

static void request_tick(void *context) { (void)context; part_wake(); }

static sint32 input_provide(void *context, const AthrillDeviceInputOps *ops, void *of)
{
	((World *)context)->input = ops;
	((World *)context)->input_of = of;
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_frequency_hz = frequency, .time_now = time_now, .irq_set = irq_set, .memory_read = memory_read, .memory_write = memory_write
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .request_tick = request_tick, .input_provide = input_provide
	};
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_property = get_property, .get_reg = get_reg };
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->node = (AthrillDeviceNode){ .path = "/usb", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->usb) != 0 || model->connect(w->usb, &connect) != 0 || model->reset(w->usb) != 0) {
		part_fail("cannot make the USB host");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->usb);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->usb; }
static void carry(void *from, void *to) { memcpy(((World *)to)->mem, ((World *)from)->mem, MEM); }

static uint64 rd(World *w, uint32 at, uint32 size)
{
	uint64 value = 0;
	return model->mmio->read(w->usb, BASE + at, size, &value) == 0 ? value : UINT64_MAX;
}

static uint64 wr(World *w, uint32 at, uint32 size, uint64 value) { return (uint64)(int64_t)model->mmio->write(w->usb, BASE + at, size, value); }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	uint32 at = (uint32)e->a & 0xffffU, size = (uint32)(e->a >> 16);
	w->clock = clock;
	switch (e->op) {
	case READ: return rd(w, at, size);
	case WRITE: return wr(w, at, size, e->b);
	case PUT: put(w->mem, e); return 0;
	case SEND: {
		uint32 c = e->a & 0xffU;
		wr(w, CH(c, SIZE), 4, low(e->b));
		wr(w, CH(c, DMA), 4, (uint32)(e->a >> 8));
		wr(w, CH(c, CHAR), 4, high(e->b) | START_IT);
		uint64 result = rd(w, CH(c, INT), 4);
		return result << 32 | rd(w, CH(c, SIZE), 4);
	}
	case KEY:
		if (w->input != NULL) {
			w->input->key(w->input_of, (uint8)e->a, e->b != 0U);
		}
		return 0;
	case POINTER:
		if (w->input != NULL) {
			w->input->pointer(w->input_of, (sint32)low(e->a), (sint32)high(e->a), (uint8)e->b, (sint32)(e->b >> 8) - 1000);
		}
		return 0;
	case TICK: {
		AthrillDeviceTickResult result = {0};
		if (model->tick(w->usb, clock, &result) != 0 || !result.can_skip) {
			part_fail("a wrong tick");
		}
		return result.next_event_interval;
	}
	default: return (uint64)(int64_t)model->reset(w->usb);
	}
}

/* F */

#define LINES(X) X(Z01) X(Z02) X(A01) X(A02) X(A03) X(R01) X(R02) X(R03) X(R04) X(R05) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(P01) X(P02) \
	X(P03) X(P04) X(C01) X(C02) X(C03) X(T01) X(T02) X(T03) X(T04) X(T05) X(T06) X(T07) X(T08) X(T09) X(T10) X(U01) X(U02) X(D01) X(D02) X(D03) X(D04) \
	X(D05) X(D06) X(D07) X(D08) X(D09) X(D10) X(D11) X(D12) X(H01) X(H02) X(H03) X(H04) X(H05) X(H06) X(H07) X(K01) X(K02) X(K03) X(K04) X(K05) X(K06)
PART_LINES(LINES);

typedef struct {
	uint8 b[8];
	std_bool move;
} Report;

typedef struct {
	Report now, queue[REPORTS];
	uint32 head, count;
	uint64 last;
	uint8 idle;
	std_bool halted;
} Interface;

typedef struct {
	uint8 address, leds;
	std_bool configured, protocol, held[USAGES];
	Interface hid[2];
	uint8 type, request, data[8];
	uint16 value, index;
	uint32 sent, left;
	std_bool gives, done, wants;	/* a data packet to the host, the status packet to the host, the byte of the LEDs */
} Keys;

typedef struct {
	uint32 character, split, bits, mask, size, dma;
} Channel;

typedef struct {
	unsigned config;
	uint32 ahb, usb, fifo, sof, mask, rx, np, periodic, cfg, interval, channel_mask, port, power, first;
	Channel channel[CHANNELS];
	uint64 start, frame, clock;
	std_bool line, slave, iso;
	Keys d;
	uint8 mem[MEM];
} F;

/* Units of a frequency in clocks, and the first clock after so many */
static uint64 units(uint64 clocks, uint64 hz, uint64 of) { return clocks / hz * of + clocks % hz * of / hz; }
static uint64 clocks_up(uint64 count, uint64 hz, uint64 of) { return count / of * hz + (count % of * hz + of - 1U) / of; }

static uint64 ms(const F *f) { return units(f->clock, rates[f->config], 1000); }
static uint64 phy(const F *f) { return (f->cfg & 3U) == 1U ? 48000000U : 60000000U; }
static std_bool frames_run(const F *f) { return (f->port & (ON | SLEEP | HOLD)) == ON; }

/* The descriptors: what they say is in the document */
static const uint8 of_keyboard[] = {
	5, 1, 9, 6, 0xa1, 1, 5, 7, 0x19, 0xe0, 0x29, 0xe7, 0x15, 0, 0x25, 1, 0x75, 1, 0x95, 8, 0x81, 2, 0x75, 8, 0x95, 1, 0x81, 1, 5, 8, 0x19, 1, 0x29, 5, 0x75, 1,
	0x95, 5, 0x91, 2, 0x75, 3, 0x95, 1, 0x91, 1, 5, 7, 0x19, 0, 0x29, 0xdf, 0x15, 0, 0x26, 0xdf, 0, 0x75, 8, 0x95, 6, 0x81, 0, 0xc0
};
static const uint8 of_pointer[] = {
	5, 1, 9, 2, 0xa1, 1, 9, 1, 0xa1, 0, 5, 9, 0x19, 1, 0x29, 3, 0x15, 0, 0x25, 1, 0x75, 1, 0x95, 3, 0x81, 2, 0x75, 5, 0x95, 1, 0x81, 1, 5, 1, 9, 0x30, 9, 0x31,
	0x15, 0, 0x26, 0xff, 0x7f, 0x75, 16, 0x95, 2, 0x81, 2, 9, 0x38, 0x15, 0x81, 0x25, 127, 0x75, 8, 0x95, 1, 0x81, 6, 0xc0, 0xc0
};
static const uint8 of_device[] = {18, 1, 0, 2, 0, 0, 0, 8, 0, 0, 1, 0, 0, 1, 0, 0, 0, 1};
static const uint8 of_configuration[] = {
	9, 2, 59, 0, 2, 1, 0, 0x80, 50, 9, 4, 0, 0, 1, 3, 1, 1, 0, 9, 0x21, 0x11, 1, 0, 1, 0x22, sizeof(of_keyboard), 0, 7, 5, 0x81, 3, 8, 0, 10,
	9, 4, 1, 0, 1, 3, 0, 0, 0, 9, 0x21, 0x11, 1, 0, 1, 0x22, sizeof(of_pointer), 0, 7, 5, 0x82, 3, 6, 0, 10
};

/* The descriptor that the request asks for, or NULL */
static const uint8 *descriptor(const Keys *d, uint32 *size)
{
	if (d->type == 0x80U && d->index == 0U && d->value == 0x100U) {
		*size = sizeof(of_device);
		return of_device;
	}
	if (d->type == 0x80U && d->index == 0U && d->value == 0x200U) {
		*size = sizeof(of_configuration);
		return of_configuration;
	}
	if (d->type == 0x81U && d->index < 2U && d->value == 0x2100U) {
		*size = 9;
		return of_configuration + (d->index ? 43 : 18);
	}
	if (d->type == 0x81U && d->index < 2U && d->value == 0x2200U) {
		*size = d->index ? sizeof(of_pointer) : sizeof(of_keyboard);
		return d->index ? of_pointer : of_keyboard;
	}
	return NULL;
}

static std_bool asks_descriptor(const Keys *d) { return (d->type & 0x60U) == 0U && d->request == 6U; }

static void reset_keys(Keys *d)
{
	L(D01);
	*d = (Keys){ .protocol = 1 };
	d->hid[0].idle = 125;
}

/* Whether the device can do the request. What it gives is in data and left. */
static std_bool possible(Keys *d, uint32 length)
{
	uint32 way = (uint32)d->type << 8 | d->request, size;
	std_bool endpoint = d->index == 0x81U || d->index == 0x82U, side = d->index < 2U;
	Interface *h = &d->hid[side ? d->index : 0U];
	if (asks_descriptor(d)) {
		L(D04);
		d->left = descriptor(d, &size) != NULL ? size : 0U;
		return length != 0U && d->left != 0U;
	}
	d->left = 1;
	switch (way) {
	case 0x8000: case 0x8100: case 0x8200:
		L(D05);
		d->left = 2;
		if (way == 0x8200U && endpoint && d->configured) {
			d->data[0] = (uint8)d->hid[d->index - 0x81U].halted;
		} else if (way == 0x8000U ? d->index != 0U : way == 0x8100U ? !side || !d->configured : d->index != 0U && d->index != 0x80U) {
			return FALSE;
		}
		return d->value == 0U && length == 2U;
	case 0x0005:
		return d->index == 0U && length == 0U && d->value < 128U;
	case 0x0009:
		return d->index == 0U && length == 0U && d->value <= 1U;
	case 0x8008:
		d->data[0] = (uint8)d->configured;
		return d->index == 0U && d->value == 0U && length == 1U;
	case 0x0201: case 0x0203:
		return d->configured && endpoint && d->value == 0U && length == 0U;
	case 0x810a:
		return d->configured && side && d->value == 0U && length == 1U;
	case 0x010b:
		return d->configured && side && d->value == 0U && length == 0U;
	default:
		break;
	}
	if (!d->configured || !side) {
		return FALSE;
	}
	L(H01);
	switch (way) {
	case 0xa101:
		if (d->value == 0x100U) {
			memcpy(d->data, h->now.b, 8);
			d->left = d->index ? 6 : 8;
			return TRUE;
		}
		d->data[0] = d->leds;
		return d->value == 0x200U && d->index == 0U;
	case 0xa102:
		d->data[0] = h->idle;
		return d->value == 0U;
	case 0xa103:
		d->data[0] = (uint8)d->protocol;
		return d->value == 0U && d->index == 0U;
	case 0x2109:
		return d->value == 0x200U && d->index == 0U && length == 1U;
	case 0x210a:
		return length == 0U && (d->value & 0xffU) == 0U;
	case 0x210b:
		return length == 0U && d->index == 0U && d->value <= 1U;
	default:
		return FALSE;
	}
}

static int begin_request(Keys *d, const uint8 *packet)
{
	uint32 length = packet[6] | (uint32)packet[7] << 8;
	L(D02);
	d->type = packet[0];
	d->request = packet[1];
	d->value = (uint16)(packet[2] | packet[3] << 8);
	d->index = (uint16)(packet[4] | packet[5] << 8);
	d->gives = d->done = d->wants = FALSE;
	d->sent = 0;
	memset(d->data, 0, 8);
	if (!possible(d, length)) {
		L(D03);
		d->left = 0;
	} else if (d->type & 0x80U) {
		d->gives = TRUE;
		d->left = d->left > length ? length : d->left;
	} else {
		d->left = 0;
		d->wants = d->type == 0x21U && d->request == 9U;
		d->done = !d->wants;
	}
	return 8;
}

static void finish(Keys *d, uint64 t)
{
	L(D07);
	d->done = FALSE;
	switch ((uint32)d->type << 8 | d->request) {
	case 0x2109: L(H02); d->leds = d->data[0] & 31U; break;
	case 0x210a: L(H03); d->hid[d->index].idle = (uint8)(d->value >> 8); d->hid[d->index].last = t; break;
	case 0x210b: L(H04); d->protocol = d->value; break;
	case 0x0201: L(D10); d->hid[d->index - 0x81U].halted = FALSE; break;
	case 0x0203: L(D10); d->hid[d->index - 0x81U].halted = TRUE; break;
	case 0x0005: L(D08); d->address = (uint8)d->value; d->configured = FALSE; break;
	case 0x0009: L(D09); d->configured = d->value; d->hid[0].halted = d->hid[1].halted = FALSE; break;
	default: L(D10); d->hid[d->index].halted = FALSE; break;
	}
}

/* A packet to the host: its size, NOTHING or STALLED below 0 */
static int gives(Keys *d, uint32 endpoint, uint8 *data, uint32 room, uint64 t)
{
	if (endpoint == 0U) {
		uint32 size;
		if (d->done) {
			finish(d, t);
			return 0;
		}
		if (!d->gives) {
			L(D11);
			return -STALLED;
		}
		L(D06);
		size = room < d->left ? room : d->left;
		uint32 all;
		const uint8 *from = asks_descriptor(d) ? descriptor(d, &all) : d->data;
		memcpy(data, from + d->sent, size);
		d->sent += size;
		d->left -= size;
		return (int)size;
	}
	Interface *h = &d->hid[(endpoint - 1U) % 2U];
	uint32 size = endpoint == 1U ? 8 : 6;
	if (!d->configured || endpoint > 2U || h->halted || room < size) {
		L(D11);
		return -STALLED;
	}
	if (h->count) {
		L(H05);
		memcpy(data, h->queue[h->head].b, size);
		h->head = (h->head + 1U) % REPORTS;
		h->count--;
	} else if ((endpoint == 1U && !d->protocol) || (h->idle && t - h->last >= 4U * (uint64)h->idle)) {
		L(H06);
		memcpy(data, h->now.b, size);
	} else {
		L(H07);
		return -NOTHING;
	}
	h->last = t;
	return (int)size;
}

static int takes(Keys *d, uint32 endpoint, const uint8 *data, uint32 size)
{
	if (endpoint == 0U && d->gives && size == 0U) {
		L(D12);
		d->gives = FALSE;
		return 0;
	}
	if (endpoint == 0U && d->wants && size == 1U) {
		L(H02);
		d->data[0] = data[0];
		d->wants = FALSE;
		d->done = TRUE;
		return 1;
	}
	return -STALLED;
}

static void report(Interface *h, const uint8 *b, std_bool move)
{
	if (memcmp(h->now.b, b, 8) == 0) {
		return;
	}
	L(K03);
	memcpy(h->now.b, b, 8);
	if (h->count == REPORTS) {
		L(K04);
		h->count--;
	}
	Report *r = &h->queue[(h->head + h->count++) % REPORTS];
	memcpy(r->b, b, 8);
	r->move = move;
}

static void key(Keys *d, uint32 usage, std_bool down)
{
	uint8 b[8] = {0};
	uint32 count = 0;
	if (usage < 4U || usage >= USAGES) {
		L(K01);
		return;
	}
	L(K02);
	d->held[usage] = down;
	for (uint32 u = 4; u < USAGES; u++) {
		if (d->held[u] && u >= 0xe0U) {
			b[0] |= (uint8)(1U << (u & 7U));
		} else if (d->held[u] && ++count <= 6U) {
			b[1U + count] = (uint8)u;
		}
	}
	if (count > 6U) {
		memset(b + 2, 1, 6);
	}
	report(&d->hid[0], b, FALSE);
}

static uint32 place(sint32 v) { return v < 0 ? 0U : v > 32767 ? 32767U : (uint32)v; }

static void pointer(Keys *d, sint32 px, sint32 py, uint8 buttons, sint32 wheel)
{
	Interface *h = &d->hid[1];
	uint32 x = place(px), y = place(py);
	uint8 b[8] = {buttons & 7U, (uint8)x, (uint8)(x >> 8), (uint8)y, (uint8)(y >> 8), (uint8)(wheel > 127 ? 127 : wheel < -127 ? -127 : wheel)};
	std_bool move = wheel == 0 && b[0] == h->now.b[0];
	Report *newest = &h->queue[(h->head + h->count + REPORTS - 1U) % REPORTS];
	L(K05);
	if (move && h->count && newest->move) {
		L(K06);
		memcpy(newest->b, b, 8);
		memcpy(h->now.b, b, 8);
		return;
	}
	report(h, b, move);
	h->now.b[5] = 0;
}

static uint32 channel_bits(const F *f)
{
	uint32 bits = 0;
	for (unsigned i = 0; i < CHANNELS; i++) {
		bits |= (uint32)((f->channel[i].bits & f->channel[i].mask) != 0U) << i;
	}
	return bits;
}

static uint32 status(const F *f)
{
	return 0x04000021U | f->sof | (f->port & (PLUGGED | SWITCHED | TOO_MUCH) ? OF_PORT : 0U) | (channel_bits(f) & f->channel_mask ? OF_CHANNEL : 0U);
}

static void line(F *f)
{
	std_bool on = (f->ahb & GLOBAL) && (status(f) & f->mask);
	if (on != f->line) {
		L(A03);
		f->line = on;
		part_output('i', on);
	}
}

static void look(F *f)
{
	if (frames_run(f)) {
		uint64 n = units(f->clock - f->start, rates[f->config], phy(f)) / f->interval;
		if (n != f->frame) {
			L(A02);
			f->frame = n;
			f->sof = SOF;
		}
	}
}

static void count_from(F *f, uint32 first)
{
	f->first = first;
	f->frame = 0;
	f->start = f->clock;
}

static void reset_core(F *f)
{
	F old = *f;
	L(Z02);
	memset(f, 0, sizeof(*f));
	f->config = old.config;
	f->clock = old.clock;
	f->line = old.line;
	f->slave = old.slave;
	f->iso = old.iso;
	f->d = old.d;
	memcpy(f->mem, old.mem, MEM);
	f->rx = 1024;
	f->np = 1024U << 16 | 1024U;
	f->periodic = 2048U << 16 | 2048U;
	f->interval = 60000;
	f->port = f->config != EMPTY ? HERE | PLUGGED | FULL : 0;
}

static void reset(F *f)
{
	L(Z01);
	reset_core(f);
	if (f->config != EMPTY) {
		reset_keys(&f->d);
	}
	line(f);
}

static void start(void *context, unsigned number)
{
	F *f = context;
	f->config = number;
	reset(f);
}

static void write_port(F *f, uint32 v)
{
	uint32 old = f->port;
	std_bool ran = (old & (ON | SLEEP)) == ON;
	L(P01);
	f->port = (old & ~(v & (PLUGGED | SWITCHED | TOO_MUCH)) & ~(uint32)(POWER | HOLD | SLEEP)) | (v & (POWER | HOLD | SLEEP));
	if ((v & (ON | HOLD)) || !(v & POWER)) {
		L(P02);
		f->port &= ~(uint32)ON;
	}
	if (v & WAKE) {
		f->port &= ~(uint32)SLEEP;
	}
	if ((old & HOLD) && !(v & HOLD) && (v & POWER) && (old & HERE)) {
		L(P03);
		reset_keys(&f->d);
		f->port |= ON;
	}
	if ((f->port ^ old) & ON) {
		f->port |= SWITCHED;
	}
	if (frames_run(f) && !ran) {
		L(P04);
		count_from(f, 0);
	}
}

static void stop(Channel *c, uint32 why)
{
	c->character &= ~(START_IT | STOP_IT);
	c->bits |= HALTED | why;
}

/* A packet. FALSE: the channel has stopped */
static std_bool packet(F *f, Channel *c, uint32 size)
{
	uint32 at = c->dma & 0x3fffffffU, endpoint = c->character >> 11 & 15U, kind = c->size & SETUP;
	uint8 data[2048];
	int count;
	if (c->character & IN) {
		L(T04);
		count = gives(&f->d, endpoint, data, size, ms(f));
		if (count > 0 && mem_write(f->mem, at, data, (uint32)count) != 0) {
			L(T05);
			stop(c, NO_MEMORY);
			return FALSE;
		}
	} else {
		if (size && mem_read(f->mem, at, data, size) != 0) {
			L(T05);
			stop(c, NO_MEMORY);
			return FALSE;
		}
		if (kind == SETUP) {
			L(T06);
			count = (c->character >> 18 & 3U) == 0U && endpoint == 0U && size == 8U ? begin_request(&f->d, data) : -STALLED;
		} else {
			L(T07);
			count = takes(&f->d, endpoint, data, size);
		}
		c->bits |= count >= 0 ? TAKEN : 0U;
	}
	if (count < 0) {
		L(T08);
		stop(c, (uint32)-count);
		return FALSE;
	}
	L(T09);
	c->dma += (uint32)count;
	c->size -= PACKETS(1) + (uint32)count;
	c->size = kind == SETUP ? (c->size & ~SETUP) | DATA1 : c->size ^ DATA1;
	return (uint32)count == (c->character & 0x7ffU) && (c->size & 0x7ffffU) != 0U && (c->size & PACKETS(1023));
}

static void transfer(F *f, Channel *c)
{
	uint32 most = c->character & 0x7ffU;
	if (!(f->ahb & USES_DMA)) {
		L(T01);
		f->slave = TRUE;
		stop(c, FAILED);
	} else if ((c->character >> 18 & 3U) == 1U) {
		L(T02);
		f->iso = TRUE;
		stop(c, FAILED);
	} else if (!frames_run(f) || (c->character >> 22 & 127U) != f->d.address || most == 0U || !(c->size & PACKETS(1023))) {
		L(T03);
		stop(c, FAILED);
	} else {
		uint32 left;
		do {
			left = c->size & 0x7ffffU;
		} while (packet(f, c, left < most ? left : most));
		if (!(c->bits & HALTED) || (c->character & START_IT)) {
			L(T10);
			stop(c, DONE);
		}
	}
}

static void write_channel(F *f, Channel *c, uint32 at, uint32 v)
{
	L(C01);
	switch (at) {
	case CHAR:
		c->character = v & ~(1U << 16);
		if (v & STOP_IT) {
			L(C02);
			stop(c, 0);
		} else if (v & START_IT) {
			L(C03);
			transfer(f, c);
		}
		break;
	case SPLIT: c->split = v & 0x8001ffffU; break;
	case INT: c->bits &= ~v; break;
	case INTMASK: c->mask = v & 0x7ffU; break;
	case SIZE: c->size = v; break;
	case DMA: c->dma = v; break;
	default: break;
	}
}

static uint64 write_it(F *f, uint32 at, uint32 size, uint32 v)
{
	if (size != 4U || at % 4U) {
		L(A01);
		return UINT64_MAX;
	}
	look(f);
	if (at >= 0x500U && at < 0x600U) {
		write_channel(f, &f->channel[(at - 0x500U) / 0x20U], at % 0x20U, v);
		line(f);
		return 0;
	}
	L(W01);
	switch (at) {
	case AHB: f->ahb = v & 0x1ffU; break;
	case USBCFG: f->usb = v; break;
	case RSTCTL:
		if (v & 1U) {
			L(W02);
			reset_core(f);
			break;
		}
		L(W03);
		f->fifo = v & 0x7c0U;
		if (v & 4U) {
			count_from(f, 0);
		}
		break;
	case STATUS: L(W04); f->sof &= ~v; break;
	case MASK: f->mask = v & ~1U; break;
	case RXSIZE: f->rx = v & 0xffffU; break;
	case NPSIZE: f->np = v; break;
	case PSIZE: f->periodic = v; break;
	case CFG:
		if (f->cfg != (v & 7U)) {
			L(W05);
			count_from(f, (uint32)(f->first + f->frame));
			f->cfg = v & 7U;
		}
		break;
	case INTERVAL:
		if ((v & 0xffffU) && f->interval != (v & 0xffffU)) {
			L(W06);
			count_from(f, (uint32)(f->first + f->frame));
			f->interval = v & 0xffffU;
		}
		break;
	case CHANNEL_MASK: f->channel_mask = v & 0xffU; break;
	case PORT: write_port(f, v); break;
	case POWER_CTL: f->power = v & 3U; break;
	default: break;
	}
	line(f);
	return 0;
}

static uint64 value_of(F *f, uint32 at)
{
	if (at >= 0x500U && at < 0x600U) {
		const Channel *c = &f->channel[(at - 0x500U) / 0x20U];
		const uint32 values[8] = {c->character, c->split, c->bits, c->mask, c->size, c->dma};
		L(R05);
		return values[at % 0x20U / 4U];
	}
	switch (at) {
	case STATUS: L(R03); return status(f);
	case 0x414: L(R03); return channel_bits(f);
	case NUMBER:
		L(R04);
		if (!frames_run(f)) {
			return 0x3fff;
		}
		return (f->interval - units(f->clock - f->start, rates[f->config], phy(f)) % f->interval) << 16 | ((f->first + f->frame) & 0x3fffU);
	case RSTCTL: L(R02); return 0x80000000U | f->fifo;
	case 0x02c: L(R02); return 0x80000U | f->np >> 16;
	case 0x410: L(R02); return 0x80000U | f->periodic >> 16;
	case AHB: return f->ahb;
	case USBCFG: return f->usb;
	case MASK: return f->mask;
	case RXSIZE: return f->rx;
	case NPSIZE: return f->np;
	case PSIZE: return f->periodic;
	case CFG: return f->cfg;
	case INTERVAL: return f->interval;
	case CHANNEL_MASK: return f->channel_mask;
	case PORT: return f->port;
	case POWER_CTL: return f->power;
	case 0x000: L(R01); return 0x40000;
	case 0x040: return 0x4f54280a;
	case 0x048: return 0x228ddd50;
	case 0x04c: return 0x100000e8;
	case 0x050: return 0x1ff00020;
	default: L(R01); return 0;
	}
}

static uint64 read_it(F *f, uint32 at, uint32 size)
{
	if (size != 4U || at % 4U) {
		L(A01);
		return UINT64_MAX;
	}
	look(f);
	uint64 value = value_of(f, at);
	line(f);
	return value;
}

static std_bool frame_wanted(const F *f) { return frames_run(f) && (f->mask & SOF) && (f->ahb & GLOBAL); }
static uint64 next_frame(const F *f) { return f->start + clocks_up((f->frame + 1U) * f->interval, rates[f->config], phy(f)); }

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 at = (uint32)e->a & 0xffffU, size = (uint32)(e->a >> 16);
	(void)known;
	f->clock = clock;
	switch (e->op) {
	case READ: return read_it(f, at, size);
	case WRITE: return write_it(f, at, size, low(e->b));
	case PUT: put(f->mem, e); return 0;
	case SEND: {
		uint32 c = e->a & 0xffU;
		write_it(f, CH(c, SIZE), 4, low(e->b));
		write_it(f, CH(c, DMA), 4, (uint32)(e->a >> 8));
		write_it(f, CH(c, CHAR), 4, high(e->b) | START_IT);
		return (uint64)f->channel[c].bits << 32 | f->channel[c].size;
	}
	case KEY:
		if (f->config != EMPTY) {
			key(&f->d, (uint8)e->a, e->b != 0U);
		}
		return 0;
	case POINTER:
		if (f->config != EMPTY) {
			pointer(&f->d, (sint32)low(e->a), (sint32)high(e->a), (uint8)e->b, (sint32)(e->b >> 8) - 1000);
		}
		return 0;
	case TICK:
		if (!frame_wanted(f)) {
			L(U02);
			return ATHRILL_DEVICE_NO_EVENT;
		}
		L(U01);
		look(f);
		line(f);
		return next_frame(f) - clock;
	default:
		reset(f);
		return 0;
	}
}

static void part_x_if(PartX *to, std_bool meant, const char *name, uint64 value)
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
	const Keys *d = &f->d;
	part_x(to, "irq_level", f->line);
	part_x(to, "core.ahb", f->ahb);
	part_x(to, "core.usb", f->usb);
	part_x(to, "core.tx_fifo", f->fifo);
	part_x(to, "core.interrupt", f->sof);
	part_x(to, "core.mask", f->mask);
	part_x(to, "core.rx_size", f->rx);
	part_x(to, "core.nonperiodic", f->np);
	part_x(to, "core.periodic", f->periodic);
	part_x(to, "core.config", f->cfg);
	part_x(to, "core.interval", f->interval);
	part_x(to, "core.channel_mask", f->channel_mask);
	part_x(to, "core.port", f->port);
	part_x(to, "core.power", f->power);
	for (unsigned i = 0; i < CHANNELS; i++) {
		const Channel *c = &f->channel[i];
		part_x(to, "core.channels.character", c->character);
		part_x(to, "core.channels.split", c->split);
		part_x(to, "core.channels.interrupt", c->bits);
		part_x(to, "core.channels.mask", c->mask);
		part_x(to, "core.channels.transfer", c->size);
		part_x(to, "core.channels.dma", c->dma);
	}
	part_x_if(to, frames_run(f), "core.start", f->start);
	part_x(to, "core.frame", f->frame);
	part_x(to, "core.first_frame", f->first);
	part_x(to, "told_slave", f->slave);
	part_x(to, "told_iso", f->iso);
	if (f->config == EMPTY) {
		return;
	}
	part_x(to, "address", d->address);
	part_x(to, "configured", d->configured);
	part_x(to, "protocol", d->protocol);
	part_x(to, "leds", d->leds);
	for (unsigned u = 0; u < USAGES; u++) {
		part_x(to, "keys", d->held[u]);
	}
	for (unsigned i = 0; i < 2U; i++) {
		const Interface *h = &d->hid[i];
		part_x_bytes(to, "current", h->now.b, 8);
		part_x(to, "count", h->count);
		for (uint32 k = 0; k < h->count; k++) {
			part_x_bytes(to, "queue", h->queue[(h->head + k) % REPORTS].b, 8);
			part_x(to, "move", h->queue[(h->head + k) % REPORTS].move);
		}
		part_x(to, "last", h->last);
		part_x(to, "idle", h->idle);
		part_x(to, "halted", h->halted);
	}
	/* A request has a meaning until its last packet, its bytes only where they are not from a descriptor */
	std_bool asked = d->gives || d->done || d->wants;
	part_x_if(to, asked, "type", d->type);
	part_x_if(to, asked, "request", d->request);
	part_x_if(to, asked, "value", d->value);
	part_x_if(to, asked, "index", d->index);
	part_x_if(to, d->gives, "sent", d->sent);
	part_x_if(to, d->gives, "left", d->left);
	if ((d->gives && !asks_descriptor(d)) || (d->done && d->type == 0x21U && d->request == 9U)) {
		part_x_bytes(to, "data", d->data, 8);
	} else {
		part_x_any(to, "data");
	}
	part_x(to, "status_in", d->done);
	part_x(to, "status_out", d->gives);
	part_x(to, "expect_leds", d->wants);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	PART_CHECK(part_value(saved, "irq_level") == ((part_value(saved, "core.ahb") & GLOBAL) && (status(f) & part_value(saved, "core.mask"))), "C01");
	PART_CHECK(part_value(saved, "core.interval") != 0U, "C02");
	PART_CHECK(!frames_run(f) || part_value(saved, "core.start") <= clock, "C03");
	PART_CHECK((part_value(saved, "core.port") & HERE) == (f->config != EMPTY), "C04");
	if (f->config != EMPTY) {
		PART_CHECK(part_value(saved, "status_in") + part_value(saved, "status_out") + part_value(saved, "expect_leds") <= 1U, "C05");
		PART_CHECK(!f->d.gives || part_value(saved, "sent") + part_value(saved, "left") <= sizeof(of_keyboard), "C06");
		PART_CHECK(!part_value(saved, "configured") || part_value(saved, "address") < 128U, "C07");
	}
}

static uint64 due(const void *context) { return frame_wanted(context) ? next_frame(context) : PART_NO_CLOCK; }

/* The requests, as in the bytes of their packet */
#define RQ(type, request, value, index, length) \
	((uint64)(type) | (uint64)(request) << 8 | (uint64)(value) << 16 | (uint64)(index) << 32 | (uint64)(length) << 48)
#define CONFIGURE RQ(0, 9, 1, 0, 0)
static const uint64 requests[] = {
	CONFIGURE, CONFIGURE, CONFIGURE, CONFIGURE, RQ(0, 5, 7, 0, 0), RQ(0, 5, 0, 0, 0), RQ(0, 5, 128, 0, 0), RQ(0, 9, 0, 0, 0), RQ(0, 9, 2, 0, 0), RQ(0x80, 8, 0, 0, 1),
	RQ(0x80, 6, 0x100, 0, 18), RQ(0x80, 6, 0x100, 0, 8), RQ(0x80, 6, 0x200, 0, 255), RQ(0x80, 6, 0x200, 0, 64), RQ(0x80, 6, 0x300, 0, 64), RQ(0x80, 6, 0x101, 0, 18),
	RQ(0x80, 6, 0x100, 1, 18), RQ(0x80, 6, 0x100, 0, 0), RQ(0x81, 6, 0x2100, 1, 9), RQ(0x81, 6, 0x2100, 0, 64), RQ(0x81, 6, 0x2200, 0, 128), RQ(0x81, 6, 0x2200, 1, 128),
	RQ(0x81, 6, 0x2200, 2, 64), RQ(0x80, 0, 0, 0, 2), RQ(0x80, 0, 0, 1, 2), RQ(0x80, 0, 1, 0, 2), RQ(0x81, 0, 0, 1, 2), RQ(0x81, 0, 0, 2, 2), RQ(0x82, 0, 0, 0x81, 2),
	RQ(0x82, 0, 0, 0x82, 2), RQ(0x82, 0, 0, 0x80, 2), RQ(0x82, 0, 0, 0x83, 2), RQ(0x82, 0, 0, 0x81, 3), RQ(2, 3, 0, 0x81, 0), RQ(2, 3, 0, 0x82, 0), RQ(2, 1, 0, 0x81, 0),
	RQ(2, 1, 0, 0x82, 0), RQ(2, 3, 0, 1, 0), RQ(2, 3, 1, 0x81, 0), RQ(0x81, 10, 0, 1, 1), RQ(0x81, 10, 0, 2, 1), RQ(1, 11, 0, 0, 0), RQ(1, 11, 0, 1, 0), RQ(1, 11, 1, 0, 0),
	RQ(0xa1, 1, 0x100, 0, 8), RQ(0xa1, 1, 0x100, 1, 8), RQ(0xa1, 1, 0x200, 0, 1), RQ(0xa1, 1, 0x200, 1, 1), RQ(0xa1, 2, 0, 0, 1), RQ(0xa1, 2, 0, 1, 1), RQ(0xa1, 2, 1, 1, 1),
	RQ(0xa1, 3, 0, 0, 1), RQ(0xa1, 3, 0, 1, 1), RQ(0x21, 9, 0x200, 0, 1), RQ(0x21, 9, 0x200, 0, 1), RQ(0x21, 9, 0x200, 0, 1), RQ(0x21, 9, 0x200, 1, 1), RQ(0x21, 9, 0x200, 0, 2),
	RQ(0x21, 10, 0x100, 1, 0), RQ(0x21, 10, 0, 0, 0), RQ(0x21, 10, 0x7d00, 0, 0), RQ(0x21, 10, 1, 0, 0), RQ(0x21, 10, 0x100, 2, 0), RQ(0x21, 11, 0, 0, 0), RQ(0x21, 11, 1, 0, 0),
	RQ(0x21, 11, 2, 0, 0), RQ(0x21, 11, 0, 1, 0), RQ(0x21, 7, 0, 0, 0), RQ(0x40, 1, 0, 0, 0), RQ(0, 7, 0, 0, 0), RQ(0x80, 5, 0, 0, 0)
};

/* HCCHAR without the bit that starts it */
#define TO(address, endpoint, kind, most) ((uint32)(address) << 22 | (uint32)(kind) << 18 | (uint32)(endpoint) << 11 | (uint32)(most))
#define SENDS(channel, at, character, size) {SEND, (channel) | (uint64)(at) << 8, (uint64)(character) << 32 | (size)}

static PartEvent control(PartRandom *random, const F *f)
{
	const Keys *d = &f->d;
	uint32 address = part_random(random, 60) ? d->address : part_random(random, 128), pid = part_random(random, 2) ? DATA1 : DATA0;
	uint32 channel = part_random(random, 3), most = part_random(random, 8) ? 64U : part_random(random, 3) ? 8U : part_random(random, 2) ? 5U : 0U;
	uint32 packets = part_random(random, 4) ? 10U : part_random(random, 3), at = part_random(random, 40) ? ROOM_AT : MEM - 4U;
	if (part_random(random, 20) != 0U && (d->done || (d->gives && (d->left || part_random(random, 3) == 0U)))) {
		return (PartEvent)SENDS(channel, 0xc0000000U | at, TO(address, 0, 0, most) | IN, pid | PACKETS(packets) | (part_random(random, 4) ? 128U : 0U));
	}
	if (d->gives && part_random(random, 20)) {
		return (PartEvent)SENDS(channel, at, TO(address, 0, 0, 64), DATA1 | PACKETS(1));
	}
	if (d->wants && part_random(random, 10)) {
		return (PartEvent)SENDS(channel, part_random(random, 40) ? BYTE_AT + part_random(random, 8) : MEM, TO(address, 0, 0, 64), DATA1 | PACKETS(1) | 1U);
	}
	uint32 kind = part_random(random, 30) ? 0U : part_random(random, 4), size = part_random(random, 30) ? 8U : 7U;
	return (PartEvent)SENDS(channel, REQUEST_AT, TO(address, 0, kind, 64), SETUP | PACKETS(part_random(random, 20) ? 1U : 2U) | size);
}

static PartEvent register_event(PartRandom *random)
{
	static const uint32 registers[] = {0, AHB, USBCFG, RSTCTL, STATUS, MASK, RXSIZE, NPSIZE, 0x2c, 0x40, 0x44, 0x48, 0x4c, 0x50, PSIZE, CFG, INTERVAL, NUMBER, NUMBER,
		0x410, 0x414, CHANNEL_MASK, PORT, POWER_CTL, 0x60, 0x700, 0x4fc};
	uint32 value = part_random(random, 0x10000), at = PART_PICK(random, registers), size = part_random(random, 60) ? 4U : 2U;
	value |= part_random(random, 0x10000) << 16;
	at += part_random(random, 60) ? 0U : 2U;
	if (part_random(random, 2)) {
		return (PartEvent){READ, at | size << 16, 0};
	}
	switch (at) {
	case AHB: value = GLOBAL | (part_random(random, 12) ? USES_DMA : 0U) | (value & 0x100U); break;
	case RSTCTL: value = part_random(random, 12) ? value & ~5U : part_random(random, 3) ? 4U : 1U; break;
	case STATUS: value = part_random(random, 2) ? SOF : value; break;
	case MASK:
		value = part_random(random, 2) ? SOF : 0U;
		value |= part_random(random, 2) ? OF_PORT : 0U;
		value |= part_random(random, 2) ? OF_CHANNEL : 0U;
		break;
	case CFG: value &= 7U; break;
	case INTERVAL: value = part_random(random, 4) ? 60000U - part_random(random, 3) * 12000U : part_random(random, 2) ? 0U : 300U; break;
	case CHANNEL_MASK: value = part_random(random, 3) ? 0xffU : value; break;
	case PORT: {
		static const uint32 values[] = {POWER, POWER | SLEEP, POWER | WAKE, POWER | PLUGGED, POWER | SWITCHED, POWER | TOO_MUCH | PLUGGED | SWITCHED, POWER | HOLD, POWER | ON, 0};
		uint32 pick = part_random(random, 30) ? part_random(random, 6) : part_random(random, PART_COUNT(values));
		value = values[pick];
		break;
	}
	default: break;
	}
	return (PartEvent){WRITE, at | size << 16, value};
}

static PartEvent event(PartRandom *random, const void *context)
{
	const F *f = context;
	uint32 what = part_random(random, 200);
	if (what < 1U) {
		return (PartEvent){RESET, 0, 0};
	}
	if (what < 30U) {
		static const uint8 near[] = {4, 5, 6, 7, 8, 9, 10, 0xe0, 0xe1, 0xe7, 0xdf, 3, 0xe8};
		uint32 usage = PART_PICK(random, near);
		return (PartEvent){KEY, usage, usage >= 4U && usage < USAGES ? !f->d.held[usage] : 1U};
	}
	if (what < 50U) {
		static const uint32 places[] = {0, 100, 32767, 40000, 0xffffff00U};
		uint32 px = PART_PICK(random, places), py = PART_PICK(random, places), buttons = part_random(random, 3) ? f->d.hid[1].now.b[0] : part_random(random, 256);
		uint32 wheel = part_random(random, 4) ? 0U : part_random(random, 400) - 200U;
		return (PartEvent){POINTER, px | (uint64)py << 32, buttons | (uint64)(uint32)(wheel + 1000U) << 8};
	}
	if (f->config != EMPTY && !(f->port & ON) && part_random(random, 3) != 0U) {
		return (PartEvent){WRITE, PORT | 4U << 16, POWER | (f->port & HOLD ? 0U : HOLD)};
	}
	if (what < 75U) {
		uint64 packet = PART_PICK(random, requests);
		return (PartEvent){PUT, REQUEST_AT, packet};
	}
	if (what < 80U) {
		uint64 bytes = part_random(random, 0x10000);
		return (PartEvent){PUT, BYTE_AT, bytes * 0x100010001ULL};
	}
	if (what < 130U) {
		return control(random, f);
	}
	if (what < 160U) {
		uint32 endpoint = part_random(random, 20) ? 1U + part_random(random, 2) : 3U, kind = part_random(random, 20) ? 3U : 1U, most = part_random(random, 20) ? 8U : 4U;
		uint32 channel = 3U + part_random(random, 5), way = part_random(random, 20) ? IN : 0U, size = part_random(random, 4) ? most : 3U * most;
		return (PartEvent)SENDS(channel, ROOM_AT + 0x40U, TO(f->d.address, endpoint, kind, most) | way, PACKETS(4) | size);
	}
	if (what < 175U) {
		static const uint32 places[] = {CHAR, SPLIT, INT, INT, INT, INTMASK, INTMASK, SIZE, DMA, 0x18};
		uint32 channel = part_random(random, CHANNELS);
		uint32 at = CH(channel, PART_PICK(random, places)), value = part_random(random, 0x10000);
		value |= part_random(random, 0x8000) << 16;
		if (at % 0x20U == CHAR && part_random(random, 3) != 0U) {
			value &= ~STOP_IT;
		}
		if (at % 0x20U == INTMASK && part_random(random, 2)) {
			value = 0x7ff;
		}
		if (part_random(random, 3) == 0U) {
			return (PartEvent){READ, at | 4U << 16, 0};
		}
		return (PartEvent){WRITE, at | 4U << 16, value};
	}
	return register_event(random);
}

/* F01 to F12 of the document */
#define W(at, value) {0, {WRITE, (at) | 4U << 16, value}, 0, NULL}
#define R(at, value) {0, {READ, (at) | 4U << 16, 0}, value, NULL}
#define RAW(at, size, value, outputs) {0, {READ, (at) | (size) << 16, 0}, value, outputs}
#define PORT_ON W(AHB, GLOBAL | USES_DMA), W(PORT, POWER), W(PORT, POWER | HOLD), W(PORT, POWER | PLUGGED | SWITCHED)
#define ASK(address, packet) {0, {PUT, REQUEST_AT, packet}, 0, ""}, {0, SENDS(0, REQUEST_AT, TO(address, 0, 0, 64), SETUP | PACKETS(1) | 8U), 0x2300000000 | DATA1, NULL}, W(CH(0, INT), 0x7ff)
#define IN0(address, room, left, outputs) {0, SENDS(0, ROOM_AT, TO(address, 0, 0, 64) | IN, DATA1 | PACKETS(8) | (room)), (left), outputs}, W(CH(0, INT), 0x7ff)
#define OUT0(address) {0, SENDS(0, 0, TO(address, 0, 0, 64), DATA1 | PACKETS(1)), 0x2300000000, NULL}, W(CH(0, INT), 0x7ff)
#define TELL(address, packet) ASK(address, packet), IN0(address, 0, 0x300000000 | DATA0 | PACKETS(7), "")
#define NO(address, packet) ASK(address, packet), {0, SENDS(0, ROOM_AT, TO(address, 0, 0, 64) | IN, DATA1 | PACKETS(1) | 8U), 0xa00000000 | DATA1 | PACKETS(1) | 8U, ""}, W(CH(0, INT), 0x7ff)
#define POLL(endpoint, outcome, outputs) {0, SENDS(endpoint, ROOM_AT, TO(7, endpoint, 3, 8) | IN, PACKETS(1) | 8U), outcome, outputs}, W(CH(endpoint, INT), 0x7ff)
#define NONE_NOW(endpoint) POLL(endpoint, 0x1200000000 | PACKETS(1) | 8U, "")
#define A_REPORT(endpoint, d) POLL(endpoint, 0x300000000 | DATA1 | ((endpoint) == 2 ? 2U : 0U), "a512 d" #d)
#define READY PORT_ON, TELL(0, RQ(0, 5, 7, 0, 0)), TELL(7, CONFIGURE)
#define PRESS(usage) {0, {KEY, usage, 1}, 0, ""}
#define LET(usage) {0, {KEY, usage, 0}, 0, ""}
#define MOVE(px, py, buttons, wheel) {0, {POINTER, (uint32)(px) | (uint64)(py) << 32, (buttons) | (uint64)((wheel) + 1000) << 8}, 0, ""}
#define WAIT(clocks, answer, outputs) {clocks, {TICK, 0, 0}, (int64_t)(answer), outputs}
static const PartStep f01[] = {
	R(0, 0x40000), R(0x40, 0x4f54280a), R(0x48, 0x228ddd50), R(RSTCTL, 0x80000000), R(STATUS, 0x5000021), R(PORT, 0x20003), R(NUMBER, 0x3fff), R(0x2c, 0x80400), R(0x410, 0x80800),
	RAW(0, 2U, -1, ""), RAW(2, 4U, -1, ""), W(AHB, 0xffffffff), R(AHB, 0x1ff), W(MASK, OF_PORT), W(PORT, POWER | PLUGGED), R(PORT, 0x21001), W(RXSIZE, 0x12345), R(RXSIZE, 0x2345),
	W(RSTCTL, 0x7ff & ~5), R(RSTCTL, 0x800007c0), W(RSTCTL, 1), R(PORT, 0x20003), R(RXSIZE, 1024)
};
static const PartStep f02[] = {	/* the port, and its frames */
	PORT_ON, R(PORT, 0x2100d), R(NUMBER, 60000U << 16), {500, {READ, NUMBER | 4U << 16, 0}, 30000U << 16, ""}, {500, {READ, NUMBER | 4U << 16, 0}, 60000U << 16 | 1U, ""}, R(STATUS, 0x5000029),
	WAIT(0, -1, ""), W(MASK, SOF), WAIT(300, 700, ""), W(STATUS, SOF), WAIT(700, 1000, "i1"), {0, {WRITE, STATUS | 4U << 16, SOF}, 0, "i0"}, W(INTERVAL, 48000), W(CFG, 1), WAIT(0, 1000, ""),
	R(NUMBER, 48000U << 16 | 2U), W(INTERVAL, 0), W(PORT, POWER | SLEEP), R(NUMBER, 0x3fff), WAIT(5000, -1, ""), W(PORT, POWER | WAKE), R(NUMBER, 48000U << 16), W(RSTCTL, 4), W(PORT, 0),
	R(PORT, 0x20009)
};
static const PartStep f03[] = {	/* a computer looks at a new device */
	PORT_ON, ASK(0, RQ(0x80, 6, 0x100, 0, 64)), IN0(0, 64, 0x300000000 | PACKETS(7) | 46U, "a512 d720502"), OUT0(0), ASK(0, RQ(0, 5, 7, 0, 0)), W(USBCFG, 5), IN0(0, 0, 0x300000000 | PACKETS(7), ""),
	{0, SENDS(0, REQUEST_AT, TO(0, 0, 0, 64), SETUP | PACKETS(1) | 8U), 0x8200000000 | SETUP | PACKETS(1) | 8U, ""}, W(CH(0, INT), 0x7ff), ASK(7, RQ(0x81, 6, 0x2200, 0, 255)),
	IN0(7, 5, 0x300000000 | PACKETS(7), "a512 d505266"), IN0(7, 255, 0x300000000 | PACKETS(7) | 196U, "a512 d473840"), OUT0(7), TELL(7, CONFIGURE), ASK(7, RQ(0x80, 8, 0, 0, 1)),
	IN0(7, 1, 0x300000000 | PACKETS(7), "a512 d258")
};
static const PartStep f04[] = {	/* keys */
	READY, NONE_NOW(1), PRESS(4), PRESS(0xe1), LET(4), PRESS(3), A_REPORT(1, 172937), A_REPORT(1, 592252), A_REPORT(1, 473842), NONE_NOW(1), PRESS(5), PRESS(6), PRESS(7), PRESS(8), PRESS(9), PRESS(10),
	PRESS(11), {0, SENDS(1, ROOM_AT, TO(7, 1, 3, 8) | IN, PACKETS(20) | 160U), 0x1200000000 | DATA1 | PACKETS(13) | 104U, NULL}
};
static const PartStep f05[] = {	/* the pointer */
	READY, MOVE(10, 20, 0, 0), MOVE(30, 40, 0, 0), MOVE(40000, -5, 1, 0), MOVE(40000, -5, 1, 500), MOVE(1, 1, 1, 0), MOVE(2, 2, 1, 0), A_REPORT(2, 8279), A_REPORT(2, 558341), A_REPORT(2, 558468),
	A_REPORT(2, 223246), NONE_NOW(2)
};
static const PartStep f06[] = {	/* the LEDs, idle, protocol, a halted endpoint */
	READY, {0, {PUT, BYTE_AT, 0xff}, 0, ""}, ASK(7, RQ(0x21, 9, 0x200, 0, 1)), {0, SENDS(0, BYTE_AT, TO(7, 0, 0, 64), DATA1 | PACKETS(1) | 1U), 0x2300000000, ""}, W(CH(0, INT), 0x7ff),
	ASK(7, RQ(0xa1, 1, 0x200, 0, 1)), IN0(7, 1, 0x300000000 | PACKETS(7), "a512 d257"), {0, {PUT, BYTE_AT, 0xff}, 0, ""}, ASK(7, RQ(0x21, 9, 0x200, 0, 1)),
	{0, SENDS(0, BYTE_AT, TO(7, 0, 0, 64), DATA1 | PACKETS(1) | 1U), 0x2300000000, ""}, W(CH(0, INT), 0x7ff), IN0(7, 0, 0x300000000 | PACKETS(7), ""), ASK(7, RQ(0xa1, 1, 0x200, 0, 1)),
	IN0(7, 1, 0x300000000 | PACKETS(7), "a512 d288"), TELL(7, RQ(0x21, 10, 0x100, 0, 0)), PRESS(4), A_REPORT(1, 172937), NONE_NOW(1), {3999, {PUT, 0, 0}, 0, ""}, NONE_NOW(1), {1, {PUT, 0, 0}, 0, ""},
	A_REPORT(1, 172937), NONE_NOW(1), TELL(7, RQ(0x21, 11, 0, 0, 0)), A_REPORT(1, 172937), A_REPORT(1, 172937), TELL(7, RQ(2, 3, 0, 0x81, 0)), ASK(7, RQ(0x82, 0, 0, 0x81, 2)),
	IN0(7, 2, 0x300000000 | PACKETS(7), "a512 d132355"), POLL(1, 0xa00000000 | PACKETS(1) | 8U, ""), TELL(7, RQ(2, 1, 0, 0x81, 0)), A_REPORT(1, 172937)
};
static const PartStep f07[] = {	/* what it cannot do */
	PORT_ON, NO(0, RQ(0x80, 6, 0x300, 0, 64)), NO(0, RQ(0x21, 11, 0, 0, 0)), NO(0, RQ(0, 5, 128, 0, 0)), NO(0, RQ(2, 3, 0, 0x81, 0)), NO(0, RQ(0x40, 1, 0, 0, 0)), TELL(0, CONFIGURE),
	NO(0, RQ(0x21, 9, 0x200, 1, 1)), NO(0, RQ(0x21, 7, 0, 0, 0)), NO(0, RQ(0x81, 10, 0, 2, 1)), NO(0, RQ(0, 9, 2, 0, 0)),
	{0, SENDS(1, ROOM_AT, TO(0, 1, 3, 4) | IN, PACKETS(1) | 4U), 0xa00000000 | PACKETS(1) | 4U, ""}, {0, SENDS(2, ROOM_AT, TO(0, 1, 3, 8), PACKETS(1) | 4U), 0xa00000000 | PACKETS(1) | 4U, ""}
};
static const PartStep f08[] = {	/* transfers that do not work */
	PORT_ON, {0, SENDS(0, MEM - 4, TO(0, 0, 0, 64), SETUP | PACKETS(1) | 8U), 0x600000000 | SETUP | PACKETS(1) | 8U, NULL}, W(CH(0, INT), 0x7ff), ASK(0, RQ(0x80, 6, 0x100, 0, 18)),
	{0, SENDS(0, MEM - 4, TO(0, 0, 0, 64) | IN, DATA1 | PACKETS(1) | 18U), 0x600000000 | DATA1 | PACKETS(1) | 18U, ""}, {0, SENDS(1, 0, TO(0, 0, 1, 64), PACKETS(1)), 0x8200000000 | PACKETS(1), ""},
	{0, SENDS(2, 0, TO(0, 0, 0, 0), PACKETS(1)), 0x8200000000 | PACKETS(1), ""}, {0, SENDS(3, 0, TO(0, 0, 0, 64), 0), 0x8200000000, ""}, W(AHB, GLOBAL),
	{0, SENDS(4, 0, TO(0, 0, 0, 64), PACKETS(1)), 0x8200000000 | PACKETS(1), ""}, R(CH(4, CHAR), 64), W(CH(5, CHAR), STOP_IT | START_IT | 8), R(CH(5, INT), 2), R(CH(5, CHAR), 8), W(CH(5, INTMASK), 0xffff),
	R(CH(5, INTMASK), 0x7ff), R(0x414, 0x20), W(MASK, OF_CHANNEL), {0, {WRITE, CHANNEL_MASK | 4U << 16, 0x120}, 0, "i1"}, {0, {WRITE, CH(5, INT) | 4U << 16, 2}, 0, "i0"}
};
#define TAP(usage) PRESS(usage), LET(usage)
#define TAPS TAP(4), TAP(5), TAP(6), TAP(7), TAP(8), TAP(9), TAP(10), TAP(11)
static const PartStep f09[] = {	/* more than the queue has room for: the last state arrives */
	READY, TAPS, TAPS, TAPS, TAPS, TAPS, TAPS, TAPS, TAPS, TAPS, TAPS, TAPS, TAPS, TAPS, TAPS, TAPS, TAPS, PRESS(4), PRESS(0xe0), A_REPORT(1, 172937),
	{0, SENDS(1, ROOM_AT, TO(7, 1, 3, 8) | IN, PACKETS(128) | 1024U), 0x300000000, NULL}, W(CH(1, INT), 0x7ff),
	{0, SENDS(1, ROOM_AT, TO(7, 1, 3, 8) | IN, PACKETS(126) | 1008U), 0x300000000, NULL}, W(CH(1, INT), 0x7ff), A_REPORT(1, 882596), NONE_NOW(1)
};
static const PartStep f10[] = {PORT_ON, R(PORT, 0x1000), R(STATUS, 0x4000021), PRESS(4), {0, SENDS(0, 0, 64, PACKETS(1)), 0x8200000000 | PACKETS(1), ""}};	/* no device */
static const PartScript scripts[] = {
	PART_SCRIPT("F01", MICROSECONDS, f01), PART_SCRIPT("F02", MICROSECONDS, f02), PART_SCRIPT("F03", MICROSECONDS, f03), PART_SCRIPT("F04", MICROSECONDS, f04),
	PART_SCRIPT("F05", MICROSECONDS, f05), PART_SCRIPT("F06", MICROSECONDS, f06), PART_SCRIPT("F07", MICROSECONDS, f07), PART_SCRIPT("F08", MICROSECONDS, f08),
	PART_SLOW_SCRIPT("F09", MICROSECONDS, f09), PART_SCRIPT("F10", EMPTY, f10)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; const Keys *d = &f->d; (void)last; (void)t; (void)d; return (condition); }
AT(s01, frame_wanted(f) && t > f->start + 1U)
AT(s02, d->gives && d->sent && d->left)
AT(s03, d->done && d->type == 0U && d->request == 5U)
AT(s04, d->wants)
AT(s05, d->done && d->type == 0x21U && d->request == 9U)
AT(s06, d->hid[0].count > 1U && d->hid[1].count > 1U && d->hid[0].head)
AT(s07, d->hid[0].count > 1U && d->held[4])
AT(s08, (f->port & (ON | SLEEP)) == (ON | SLEEP))
AT(s09, d->hid[0].halted)
AT(s10, frames_run(f) && f->first)
AT(s11, channel_bits(f) && f->line)
AT(s12, f->port & HOLD)
static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09},
	{"S10", s10}, {"S11", s11}, {"S12", s12}};

static std_bool quiet(const void *context) { return !((const F *)context)->line; }
static std_bool any(const void *context) { (void)context; return TRUE; }
static std_bool running(const void *context) { return frames_run(context); }
static std_bool empty(const void *context) { return ((const F *)context)->config == EMPTY; }
static std_bool giving(const void *context) { return ((const F *)context)->d.gives; }
static std_bool configured(const void *context) { return ((const F *)context)->d.configured; }
static const PartBad bad[] = {
	{"C01", "irq_level", 1, quiet}, {"C02", "core.interval", 0, any}, {"C03", "core.start", UINT64_MAX, running}, {"C04", "core.port", HERE, empty},
	{"C05", "status_in", 1, giving}, {"C06", "left", 200, giving}, {"C07", "address", 128, configured}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 1, 700, 4000, 600000};
	static const PartStep begin[] = {W(AHB, GLOBAL | USES_DMA), W(MASK, OF_CHANNEL), W(CHANNEL_MASK, 0xff), W(PORT, POWER | HOLD), W(PORT, POWER)};
	static const char *const checks[] = {"told_slave", "told_iso", NULL};	/* the notes are not of the machine */
	const PartCheck check = {
		.name = "bcm2835-usb", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world, .instance = instance,
		.model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due, .conditions = conditions,
		.lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments,
		.moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad), .checks = checks
	};
	return part_check_main(&check, argc, argv);
}
