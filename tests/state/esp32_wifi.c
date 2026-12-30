/* docs/design/state/esp32-wifi.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#define LINES(X) ECHO_LINES(X) X(Z01) X(R01) X(R02) X(R03) X(R04) X(R05) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(I01) X(T01) X(T02) X(T03) \
	X(H01) X(N01) X(N02) X(N03) X(N04) X(N05) X(N06) X(E01) X(A01) X(A02) \
	X(A03) X(P01) X(P02) X(P03) X(P04) X(P05) X(P06) X(D01) X(D02) X(B01) X(B02) X(C01) X(C02)
#include "echo_host_formula.h"
#include "models.h"
#include "ethernet_link.h"

#include <stdlib.h>

enum { EMPTY, OPEN, ECHO, CABLE, S3, CONFIGURATIONS };	/* S3: OPEN on the other chip */
#define MAC_SIZE(config) ((config) == S3 ? 0x2000U : 0x3000U)
enum { READ, WRITE, RESET, TICK, POKE, SEND, RELINK, ARRIVE, CUT, TUNE_HOME };
enum { PROBE, WILDCARD, WRONG_NAME, AUTH, BAD_AUTH, AUTH_TWO, ASSOC, REASSOC, SECURE, BAD_NAME,
	SHORT_ASSOC, LEAVE, DEAUTH, ACTION, BEACON, RESPONSE, DATA, PRIORITY, GROUP,
	PROTECTED, BAD_LLC, WRONG_AP, OTHER_STATION, TINY, ARP, PING, UDP, TCP_SYN,
	TCP_DATA, TCP_FIN, TOO_BIG, DHCP, TCP_REPEAT, TCP_RST, TCP_OTHER, TCP_MSS_ONE, TCP_MANY };
enum { WIRE_DATA, WIRE_GROUP, WIRE_OTHER, WIRE_SELF, WIRE_MAX, WIRE_KINDS };
enum { RAM_SIZE = 32768, MAX_AIR = 1536, QUEUE = 16 };
#define MAC 0x60033000U
#define ANALOG 0x6000e000U
#define RAM 0x3fc88000U
#define TX (RAM + 0x100)
#define TX_DATA (RAM + 0x400)
#define RX(n) (RAM + 0x1000 + 16U * (n))
#define BUFFER(n) (RAM + 0x1800 + 0x680U * (n))
#define OWNER 0x80000000U
#define END 0x40000000U
#define START(addr) (OWNER | END | ((addr) & 0xfffff))
#define TX_DONE 0x80U
#define RX_DONE 0x1000000U
#define US(n) ((uint64)(n) * 160)
#define DELAY US(200)
#define BEACON_TIME US(102400)
#define LOOK_TIME US(100)
#define ACCESS(address, size) ((uint64)(address) | (uint64)(size) << 32)
#define WORD(address) ACCESS(address, 4)
#define CHANNEL(n) (14 + 10 * (n))

static const AthrillDeviceModelOps *const model = &athrill_device_esp32_wifi_model;
static const uint8 point[6] = {2, 0, 0, 0, 0, 6};
static const uint8 station[6] = {2, 0, 0, 0, 0, 2};
static const uint8 other[6] = {2, 0, 0, 0, 0, 3};
static const uint8 snap[] = {0xaa, 0xaa, 3, 0, 0, 0};
static const char ssid[] = "myssid";

typedef struct {
	uint8 bytes[RAM_SIZE];
	uint64 hash;
	std_bool dirty;
	uint8 waiting[32];
	uint32 count;
} Memory;

static uint8 *place(Memory *m, uint64 address, uint32 size)
{
	if (address < RAM || address - RAM > RAM_SIZE || size > RAM_SIZE - (address - RAM)) {
		return NULL;
	}
	return m->bytes + (address - RAM);
}

static void poke(Memory *m, uint32 address, uint32 value)
{
	uint8 *p = place(m, address, 4);

	if (!p) {
		part_fail("bad poke");
	}
	memcpy(p, &value, 4);
	m->dirty = TRUE;
}

static void compare_memory(Memory *m)
{
	if (m->dirty) {
		uint64 hash = 14695981039346656037ULL;

		for (uint32 i = 0; i < RAM_SIZE; i += 8) {
			uint64 value;

			memcpy(&value, m->bytes + i, 8);
			hash = (hash ^ value) * 1099511628211ULL;
		}
		m->hash = hash;
		m->dirty = FALSE;
	}
	part_output('m', m->hash);
}

static void descriptor(Memory *m, uint32 address, uint32 word, uint32 buffer, uint32 next)
{
	poke(m, address, word);
	poke(m, address + 4, buffer);
	poke(m, address + 8, next);
}

static void prepare(Memory *m)
{
	memset(m, 0, sizeof(*m));
	for (unsigned i = 0; i < 16; i++) {
		descriptor(m, RX(i), OWNER | 0x680, BUFFER(i), i == 15 ? 0 : RX(i + 1));
	}
}

static void queue_input(Memory *m, uint32 kind)
{
	if (m->count < PART_COUNT(m->waiting)) {
		m->waiting[m->count++] = kind;
	}
}

static uint32 from_wire(Memory *m, uint8 *frame)
{
	if (!m->count) {
		return 0;
	}
	unsigned kind = m->waiting[0];
	uint32 size = kind == WIRE_MAX ? ETHERNET_FRAME_MAX : 64;

	memmove(m->waiting, m->waiting + 1, --m->count);
	memcpy(frame, kind == WIRE_GROUP ? broadcast : kind == WIRE_OTHER ? other : station, 6);
	memcpy(frame + 6, kind == WIRE_SELF ? station : server_mac, 6);
	put16(frame + 12, 0x800);
	for (uint32 i = 14; i < size; i++) {
		frame[i] = i + kind;
	}
	return size;
}

static void to_wire(const uint8 *frame, uint32 size)
{
	part_output('s', frame_hash(frame, size));
}

typedef struct {
	unsigned config;
	AthrillDeviceNode node;
	void *wifi;
	uint64 clock;
	Memory memory;
} World;

struct EthernetLink { int unused; };
static EthernetLink cable;
static World *whose;

EthernetLink *ethernet_link_open(uint32 port)
{
	return port == 4000 ? &cable : NULL;
}

void ethernet_link_close(EthernetLink *link)
{
	(void)link;
}

std_bool ethernet_link_is_up(EthernetLink *link)
{
	(void)link;
	part_touch();
	return TRUE;
}

uint32 ethernet_link_receive(EthernetLink *link, uint8 *frame)
{
	(void)link;
	part_touch();
	return from_wire(&whose->memory, frame);
}

void ethernet_link_send(EthernetLink *link, const uint8 *frame, uint32 size)
{
	(void)link;
	part_touch();
	to_wire(frame, size);
}

static sint32 get_reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	*base = index ? ANALOG : MAC;
	*size = index ? 0x1000 : MAC_SIZE(((World *)context)->config);
	return index > 1 ? -1 : 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	const World *w = context;
	static const uint8 channel[] = {0, 0, 0, 11};
	static const uint8 interrupts[4] = {0};

	if (w->config != EMPTY && !strcmp(name, "athrill,ssid")) {
		*data = ssid;
		*size = sizeof(ssid);
	} else if (w->config == ECHO && !strcmp(name, "athrill,channel")) {
		*data = channel;
		*size = sizeof(channel);
	} else if (w->config == ECHO && !strcmp(name, "athrill,echo-host")) {
		*data = ssid;
		*size = 0;
	} else if (!strcmp(name, "interrupts")) {
		*data = interrupts;
		*size = 4;
	} else {
		return -1;
	}
	return 0;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	if (index || strcmp(name, "athrill,channel") || ((World *)context)->config != ECHO) {
		return -1;
	}
	*value = 11;
	return 0;
}

static sint32 string(void *context, const char *name, uint32 index, const char **value)
{
	if (index || strcmp(name, "athrill,ssid") || ((World *)context)->config == EMPTY) {
		return -1;
	}
	*value = ssid;
	return 0;
}

static sint32 host_value(void *context, const char *key, const char **value)
{
	if (((World *)context)->config != CABLE || strcmp(key, "DEVICE_CONFIG_WIFI_TCP_PORT")) {
		return -1;
	}
	*value = "4000";
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	line->value = 0;
	return index ? -1 : 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	(void)context;
	if (line.value) {
		part_fail("wrong line");
	}
	part_output('i', high);
	return 0;
}

static void end_batch(void *context)
{
	(void)context;
	part_output('e', 0);
}

static void request_tick(void *context)
{
	(void)context;
	part_wake();
}

static uint64 now(void *context)
{
	part_touch();
	return ((World *)context)->clock;
}

static uint64 frequency(void *context)
{
	(void)context;
	return ECHO_RATE;
}

static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	part_touch();
	uint8 *p = place(&((World *)context)->memory, address, size);

	if (!p) {
		return -1;
	}
	memcpy(data, p, size);
	return 0;
}

static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	Memory *m = &((World *)context)->memory;
	uint8 *p = place(m, address, size);

	part_touch();
	if (!p) {
		return -1;
	}
	memcpy(p, data, size);
	m->dirty = TRUE;
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = get_reg, .get_property = property,
		.get_u32 = cell, .get_string = string
	};
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .time_now = now, .time_frequency_hz = frequency,
		.memory_read = memory_read, .memory_write = memory_write, .irq_set = irq_set,
		.end_batch = end_batch, .host_value = host_value
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = interrupt, .request_tick = request_tick
	};
	World *w = calloc(1, sizeof(*w));

	(void)restoring;
	if (!w) {
		part_fail("no memory");
	}
	w->config = config;
	prepare(&w->memory);
	w->node = (AthrillDeviceNode){.path = "/wifi", .matched_compatible = config == S3 ? "espressif,esp32s3-wifi" : "espressif,esp32c3-wifi",
		.ops = &node, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};

	if (model->create(&create, &w->wifi) || model->connect(w->wifi, &connect) || model->reset(w->wifi)) {
		part_fail("cannot start Wi-Fi");
	}
	return w;
}

static void close_world(void *context)
{
	model->destroy(((World *)context)->wifi);
	free(context);
}

static void *instance(void *context)
{
	return ((World *)context)->wifi;
}

static void carry(void *from, void *to)
{
	((World *)to)->memory = ((World *)from)->memory;
}

/* Frames that the station puts in memory. */
static uint32 payload(uint8 *p, unsigned kind)
{
	if (kind == ARP) {
		put16(p, 0x806);
		memcpy(p + 2, (uint8[]){0, 1, 8, 0, 6, 4, 0, 1}, 8);
		memcpy(p + 10, station, 6);
		put32(p + 16, CLIENT);
		put32(p + 26, SERVER);
		return 30;
	}
	if (kind < PING || kind == TOO_BIG) {
		put16(p, 0x88b5);
		memcpy(p + 2, "hello", 5);
		return kind == TOO_BIG ? 1512 : 7;
	}
	uint8 *ip = p + 2, *body = ip + 20;
	uint32 protocol = kind == PING ? 1 : kind == UDP || kind == DHCP ? 17 : 6;
	uint32 size = 12;

	put16(p, 0x800);
	if (kind == PING) {
		body[0] = 8;
		memcpy(body + 8, "ping", 4);
		put16(body + 2, checksum(body, size, 0));
	} else if (kind == DHCP) {
		uint8 *p = body + 8;

		size = 8 + 244;
		put16(body, 68);
		put16(body + 2, 67);
		put16(body + 4, size);
		p[0] = p[1] = 1;
		p[2] = 6;
		memcpy(p + 28, station, 6);
		put32(p + 236, 0x63825363);
		memcpy(p + 240, (uint8[]){53, 1, 1, 255}, 4);
	} else {
		put16(body, 100);
		put16(body + 2, kind == TCP_OTHER ? 8 : 7);
		if (kind == UDP) {
			put16(body + 4, size);
			memcpy(body + 8, "echo", 4);
		} else {
			std_bool syn = kind == TCP_SYN || kind == TCP_REPEAT || kind == TCP_MSS_ONE;
			std_bool bytes = kind == TCP_DATA || kind == TCP_MANY;

			size = kind == TCP_MANY ? 40 : kind == TCP_MSS_ONE || bytes ? 24 : 20;
			put32(body + 4, syn ? 99 : bytes ? 100 : 104);
			put32(body + 8, syn ? 0 : (100U << 16) + (bytes ? 1 : 5));
			body[12] = 0x50;
			body[13] = syn ? SYN : kind == TCP_RST ? RST : kind == TCP_FIN ? ACK | FIN : ACK;
			put16(body + 14, 4096);
			if (kind == TCP_MSS_ONE) {
				body[12] = 0x60;
				memcpy(body + 20, (uint8[]){2, 4, 0, 1}, 4);
			} else if (bytes) {
				memcpy(body + 20, "data", 4);
			}
		}
	}
	ip_header(ip, protocol, size, 1, kind == DHCP ? 0 : CLIENT, kind == DHCP ? UINT32_MAX : SERVER);
	if (protocol == 6) {
		put16(body + 16, transport_sum(ip, size));
	}
	return 22 + size;
}

static uint32 station_frame(uint8 *p, unsigned kind)
{
	uint32 n = 24;
	const uint8 *name = (const uint8 *)ssid;
	uint32 length = sizeof(ssid) - 1;

	memcpy(p + 4, point, 6);
	memcpy(p + 10, station, 6);
	memcpy(p + 16, point, 6);
	switch (kind) {
	case PROBE: case WILDCARD: case WRONG_NAME:
		p[0] = 0x40;
		memcpy(p + 4, broadcast, 6);
		memcpy(p + 16, broadcast, 6);
		if (kind == WILDCARD) {
			length = 0;
		} else if (kind == WRONG_NAME) {
			name = (const uint8 *)"another";
		}
		break;
	case AUTH: case BAD_AUTH: case AUTH_TWO:
		p[0] = 0xb0;
		p[24] = kind == BAD_AUTH;
		p[26] = kind == AUTH_TWO ? 2 : 1;
		return 30;
	case ASSOC: case REASSOC: case SECURE: case SHORT_ASSOC: case BAD_NAME:
		if (kind == BAD_NAME) {
			name = (const uint8 *)"another";
		}
		if (kind == SHORT_ASSOC) {
			return 26;
		}
		p[0] = kind == REASSOC ? 0x20 : 0;
		p[24] = 1;
		p[26] = 1;
		n += 4;
		if (kind == REASSOC) {
			memcpy(p + n, point, 6);
			n += 6;
		}
		break;
	case LEAVE: case DEAUTH:
		p[0] = kind == LEAVE ? 0xa0 : 0xc0;
		p[24] = 3;
		return 26;
	case ACTION: case BEACON: case RESPONSE:
		p[0] = kind == ACTION ? 0xd0 : kind == BEACON ? 0x80 : 0x50;
		return 32;
	case TINY:
		return 12;
	case WRONG_AP:
		memcpy(p + 4, other, 6);
		p[0] = 0xb0;
		return 30;
	case OTHER_STATION:
		memcpy(p + 10, other, 6);
		p[0] = 0x40;
		break;
	default:
		p[0] = kind == PRIORITY ? 0x88 : 8;
		p[1] = kind == PROTECTED ? 0x41 : 1;
		memcpy(p + 16, kind == GROUP || kind == ARP || kind == DHCP ? broadcast : server_mac, 6);
		if (kind == PRIORITY) {
			p[n] = 5;
			n += 2;
		}
		memcpy(p + n, snap, sizeof(snap));
		if (kind == BAD_LLC) {
			p[n] = 0;
		}
		n += sizeof(snap);
		return n + payload(p + n, kind);
	}
	p[n++] = 0;
	p[n++] = length;
	memcpy(p + n, name, length);
	n += length;
	if (kind == SECURE) {
		p[n++] = 48;
		p[n++] = 2;
		p[n++] = 1;
		p[n++] = 0;
	}
	return n;
}

static uint32 transmit(Memory *m, unsigned kind, unsigned pieces)
{
	uint8 frame[1600] = {0};
	uint32 size = station_frame(frame, kind) + 4;
	uint32 offset = 0;

	memcpy(place(m, TX_DATA, size), frame, size);
	for (unsigned i = 0; i < pieces; i++) {
		uint32 n = (size - offset) / (pieces - i);
		std_bool last = i + 1 == pieces;

		descriptor(m, TX + i * 16, OWNER | (last ? END : 0) | (n << 12) | n,
			TX_DATA + offset, last ? 0 : TX + (i + 1) * 16);
		offset += n;
	}
	return START(TX);
}

static PartEvent input(Memory *m, const PartEvent *e, unsigned config)
{
	switch (e->op) {
	case TUNE_HOME:
		return (PartEvent){WRITE, WORD(ANALOG + 0xc4), CHANNEL(config == ECHO ? 11 : 6)};
	case POKE:
		poke(m, e->a, e->b);
		break;
	case SEND:
		return (PartEvent){WRITE, WORD(MAC + 0xd08), transmit(m, e->a, e->b)};
	case RELINK:
		poke(m, e->a + 8, e->b);
		return (PartEvent){WRITE, WORD(MAC + 0x84), OWNER | 1};
	case ARRIVE:
		queue_input(m, e->a);
		break;
	}
	return *e;
}

static uint64 call(void *context, const PartEvent *e, uint64 clock)
{
	World *w = context;
	PartEvent access = input(&w->memory, e, w->config);
	uint64 value = 0;
	uint32 address = access.a, size = access.a >> 32;
	AthrillDeviceTickResult tick = {0};

	whose = w;
	w->clock = clock;
	switch (access.op) {
	case READ:
		return model->mmio->read(w->wifi, address, size, &value) ? UINT64_MAX : value;
	case WRITE:
		return (uint64)model->mmio->write(w->wifi, address, size, access.b);
	case RESET:
		return model->reset(w->wifi);
	case TICK:
		if (model->tick(w->wifi, clock, &tick) || tick.contract != ATHRILL_DEVICE_TICK_DEADLINE) {
			part_fail("wrong tick");
		}
		compare_memory(&w->memory);
		return tick.next_event_interval;
	default:
		return 0;
	}
}

/* F */
typedef struct {
	uint32 size;
	uint8 data[MAX_AIR];
} AirFrame;

typedef struct {
	uint8 station[6];
	std_bool known, joined;
	uint32 sequence, count, told;
	uint64 beacon, look, arrival, asked;
	AirFrame frames[QUEUE];
	EchoF host;
} Point;

typedef struct {
	unsigned config;
	uint32 ch;
	uint64 clock;
	Memory memory;
	uint32 cause, done, current, last;
	uint64 sent;
	std_bool high;
	uint32 told;
	uint32 registers[0x3000 / 4], synthesizer[0x1000 / 4];
	Point ap;
} F;

static void interrupt_level(F *f)
{
	std_bool high = (f->cause & f->registers[0xc34 / 4]) != 0;

	L(I01);
	if (high != f->high) {
		f->high = high;
		part_output('i', high);
	}
}

static void reset(F *f)
{
	L(Z01);
	f->cause = f->done = f->current = f->last = 0;
	f->sent = 0;
	memset(f->registers, 0, sizeof(f->registers));
	memset(f->synthesizer, 0, sizeof(f->synthesizer));
	L(A01);
	memset(f->ap.station, 0, 6);
	f->ap.asked = 0;
	f->ap.known = f->ap.joined = FALSE;
	f->ap.sequence = f->ap.count = 0;
	f->ap.arrival = 0;
	f->ap.beacon = f->config == EMPTY ? 0 : f->clock + BEACON_TIME;
	f->ap.look = f->config == CABLE ? f->clock + LOOK_TIME : 0;
	if (f->config == ECHO) {
		echo_reset(&f->ap.host);
	}
	interrupt_level(f);
}

static void start(void *context, unsigned config)
{
	F *f = context;

	memset(f, 0, sizeof(*f));
	f->config = config;
	f->ch = config == ECHO ? 11 : 6;
	prepare(&f->memory);
	reset(f);
}

static void le16(uint8 *p, uint32 v)
{
	p[0] = v;
	p[1] = v >> 8;
}

static void le32(uint8 *p, uint32 v)
{
	le16(p, v);
	le16(p + 2, v >> 16);
}

static void send_air(F *f, uint8 type, const uint8 *to, const uint8 *source, const uint8 *body, uint32 size)
{
	Point *ap = &f->ap;

	if (ap->count == QUEUE) {
		ap->told |= 1;
		return;
	}
	if (!ap->count) {
		ap->arrival = f->clock + DELAY;
	}
	AirFrame *frame = &ap->frames[ap->count++];
	uint8 *p = frame->data;

	frame->size = 24 + size;
	memset(p, 0, 24);
	p[0] = type;
	p[1] = type == 8 ? 2 : 0;
	memcpy(p + 4, to, 6);
	memcpy(p + 10, point, 6);
	memcpy(p + 16, source, 6);
	le16(p + 22, ap->sequence << 4);
	ap->sequence = (ap->sequence + 1) & 4095;
	memcpy(p + 24, body, size);
}

static void leave(F *f, uint8 reason)
{
	send_air(f, 0xc0, f->ap.station, point, (uint8[]){reason, 0}, 2);
}

static uint32 rates(uint8 *p, std_bool extended)
{
	static const uint8 basic[] = {1, 8, 0x82, 0x84, 0x8b, 0x96, 12, 18, 24, 36};
	static const uint8 more[] = {50, 4, 48, 72, 96, 108};

	if (extended) {
		memcpy(p, more, sizeof(more));
		return sizeof(more);
	}
	memcpy(p, basic, sizeof(basic));
	return sizeof(basic);
}

static void advertise(F *f, std_bool beacon)
{
	uint8 body[64] = {0};
	uint64 time = f->clock / 160;
	uint32 n = 12;

	L(B02);
	le32(body, time);
	le32(body + 4, time >> 32);
	body[8] = 100;
	body[10] = 1;
	body[n++] = 0;
	body[n++] = sizeof(ssid) - 1;
	memcpy(body + n, ssid, sizeof(ssid) - 1);
	n += sizeof(ssid) - 1;
	n += rates(body + n, FALSE);
	body[n++] = 3;
	body[n++] = 1;
	body[n++] = f->ch;
	if (beacon) {
		memcpy(body + n, (uint8[]){5, 4, 0, 1, 0, 0}, 6);
		n += 6;
	}
	n += rates(body + n, TRUE);
	send_air(f, beacon ? 0x80 : 0x50, beacon ? broadcast : f->ap.station, point, body, n);
}

static void echo_answer(void *context, const uint8 *frame, uint32 size)
{
	F *f = context;
	Point *ap = &f->ap;
	uint8 body[MAX_AIR - 24];

	L(D02);
	if (!ap->joined || size < 14 || size > ETHERNET_FRAME_MAX) {
		return;
	}
	if (!(frame[0] & 1) && memcmp(frame, ap->station, 6)) {
		return;
	}
	if (!memcmp(frame + 6, ap->station, 6)) {
		ap->told |= 32;
	}
	memcpy(body, snap, sizeof(snap));
	memcpy(body + 6, frame + 12, size - 12);
	send_air(f, 8, frame, frame + 6, body, size - 6);
}

static void data(F *f, const uint8 *p, uint32 size)
{
	uint32 header = p[0] == 0x88 ? 26 : 24;
	uint8 frame[ETHERNET_FRAME_MAX];

	L(D01);
	if (!f->ap.joined) {
		leave(f, 7);
		return;
	}
	if (p[1] & 0x40) {
		f->ap.told |= 16;
		return;
	}
	if ((p[0] != 8 && p[0] != 0x88) || (p[1] & 3) != 1 || size < header + 8 ||
	    memcmp(p + header, snap, sizeof(snap)) || size - header + 6 > sizeof(frame)) {
		return;
	}
	memcpy(frame, p + 16, 6);
	memcpy(frame + 6, p + 10, 6);
	memcpy(frame + 12, p + header + 6, size - header - 6);
	uint32 length = size - header + 6;

	if (f->config == ECHO) {
		echo_hear(&f->ap.host, f, frame, length, f->clock);
	} else if (f->config == CABLE) {
		to_wire(frame, length);
	}
}

static const uint8 *element(const uint8 *p, uint32 size, uint8 id)
{
	while (size >= 2 && p[1] <= size - 2) {
		if (p[0] == id) {
			return p;
		}
		size -= 2 + p[1];
		p += 2 + p[1];
	}
	return NULL;
}

static std_bool matches(const uint8 *name)
{
	return name && name[1] == sizeof(ssid) - 1 && !memcmp(name + 2, ssid, name[1]);
}

static void associate(F *f, uint8 type, const uint8 *p, uint32 size)
{
	Point *ap = &f->ap;
	uint32 fixed = type == 0x20 ? 10 : 4;
	uint8 body[24] = {1};
	uint32 status = 0;

	L(P03);
	if (!ap->known) {
		leave(f, 6);
		return;
	}
	if (size < fixed) {
		return;
	}
	p += fixed;
	size -= fixed;
	if (!matches(element(p, size, 0))) {
		status = 1;
	} else if (element(p, size, 48)) {
		status = 40;
		ap->told |= 4;
	}
	ap->joined = !status;
	le16(body + 2, status);
	le16(body + 4, ap->joined ? 0xc001 : 0);
	uint32 n = 6 + rates(body + 6, FALSE);

	n += rates(body + n, TRUE);
	send_air(f, type + 0x10, ap->station, point, body, n);
}

static uint32 channel(const F *f)
{
	int n = (f->synthesizer[0xc4 / 4] & 255) - 14;

	L(H01);
	return n % 10 == 0 && n >= 10 && n <= 130 ? (uint32)(n / 10) : 0;
}

static void hear(F *f, const uint8 *p, uint32 size)
{
	Point *ap = &f->ap;
	uint8 type = p[0];
	const uint8 *body = p + 24;

	L(A02);
	if (size < 24) {
		return;
	}
	if (type == 0x80 || type == 0x50) {
		ap->told |= 2;
		return;
	}
	if (f->config == EMPTY || channel(f) != f->ch ||
	    (memcmp(p + 4, point, 6) && (type != 0x40 || memcmp(p + 4, broadcast, 6)))) {
		return;
	}
	L(A03);
	if (memcmp(ap->station, p + 10, 6)) {
		memcpy(ap->station, p + 10, 6);
		ap->known = ap->joined = FALSE;
		ap->asked = 0;
	}
	size -= 24;
	switch (type) {
	case 0x40: {
		const uint8 *name = element(body, size, 0);

		L(P01);
		if (name && (!name[1] || matches(name))) {
			advertise(f, FALSE);
			if (name[1] && !ap->known) {
				L(P06);
				if (!ap->asked) {
					ap->asked = f->clock;
				} else if (f->clock - ap->asked >= US(1000000)) {
					ap->told |= 4;
				}
			}
		}
		break;
	}
	case 0xb0:
		if (size >= 6 && body[2] == 1 && !body[3]) {
			uint8 answer[] = {body[0], body[1], 2, 0, 0, 0};

			L(P02);
			ap->known = !body[0] && !body[1];
			ap->asked = 0;
			ap->joined = FALSE;
			answer[4] = ap->known ? 0 : 13;
			send_air(f, type, ap->station, point, answer, sizeof(answer));
		}
		break;
	case 0: case 0x20:
		associate(f, type, body, size);
		break;
	case 0xa0: case 0xc0:
		L(P04);
		ap->joined = FALSE;
		if (type == 0xc0) {
			ap->known = FALSE;
		}
		break;
	case 0xd0:
		L(P05);
		ap->told |= 8;
		break;
	default:
		if ((type & 12) == 8) {
			data(f, p, size + 24);
		}
		break;
	}
}

static void sending(F *f)
{
	uint8 frame[1542];
	uint32 address = 0x3fc00000U + (f->registers[0xd08 / 4] & 0xfffff);
	uint32 size = 0;

	L(T01);
	f->sent = 0;
	f->cause |= TX_DONE;
	f->done = 1;
	for (unsigned i = 0; i < 16; i++) {
		uint32 words[3];
		const uint8 *p = place(&f->memory, address, sizeof(words));

		if (!p) {
			break;
		}
		memcpy(words, p, sizeof(words));
		uint32 n = (words[0] >> 12) & 4095;

		p = place(&f->memory, words[1], n);
		if (!p || n > sizeof(frame) - size) {
			break;
		}
		memcpy(frame + size, p, n);
		size += n;
		if (words[0] & END) {
			if (size > 4) {
				L(T02);
				hear(f, frame, size - 4);
				return;
			}
			break;
		}
		address = words[2];
	}
	L(T03);
}

static void receiving(F *f, const AirFrame *frame)
{
	uint32 words[3];
	uint32 length = 48 + frame->size + 4;
	uint8 *desc, *buffer;
	uint8 bytes[48 + MAX_AIR + 4 + 3] = {0};

	L(N01);
	if (!(f->registers[0x84 / 4] & OWNER) || channel(f) != f->ch) {
		return;
	}
	L(N02);
	desc = place(&f->memory, f->current, sizeof(words));
	if (desc) {
		memcpy(words, desc, sizeof(words));
	}
	if (!desc || !(words[0] & OWNER) || (words[0] & 4095) < length) {
		f->told |= 1;
		return;
	}
	L(N03);
	L(N04);
	bytes[0] = (uint8)-50;
	bytes[3] = 0x10;
	bytes[11] = f->ch;
	le32(bytes + 12, f->clock / 160);
	bytes[20] = (uint8)-95;
	le32(bytes + 44, frame->size + 4);
	memcpy(bytes + 48, frame->data, frame->size);
	uint32 padded = (length + 3) & ~3U;

	if (padded > (words[0] & 4095)) {
		padded = words[0] & 4095;
	}
	buffer = place(&f->memory, words[1], padded);
	if (!buffer) {
		L(N06);
		return;
	}
	memcpy(buffer, bytes, padded);
	L(N05);
	poke(&f->memory, f->current, END | (length << 12) | (words[0] & 4095));
	f->last = f->current;
	f->current = words[2];
	f->cause |= RX_DONE;
}

static void arrive(F *f)
{
	Point *ap = &f->ap;

	receiving(f, &ap->frames[0]);
	ap->count--;
	memmove(ap->frames, ap->frames + 1, ap->count * sizeof(ap->frames[0]));
	ap->arrival = ap->count ? f->clock + DELAY : 0;
}

static void look(F *f)
{
	Point *ap = &f->ap;
	uint8 frame[ETHERNET_FRAME_MAX];

	L(C01);
	ap->look = f->clock + LOOK_TIME;
	while (ap->count < 8 || !ap->joined) {
		uint32 size = from_wire(&f->memory, frame);

		if (!size) {
			break;
		}
		echo_answer(f, frame, size);
	}
}

static uint64 next_clock(const F *f)
{
	const Point *ap = &f->ap;
	uint64 next = f->config == ECHO ? echo_due(&ap->host) : PART_NO_CLOCK;
	uint64 times[] = {f->sent, ap->arrival, ap->beacon, ap->look};

	for (unsigned i = 0; i < PART_COUNT(times); i++) {
		if (times[i] && times[i] < next) {
			next = times[i];
		}
	}
	return next;
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 next = next_clock(f);

	return next < f->clock ? f->clock : next;
}

static uint64 tick(F *f)
{
	Point *ap = &f->ap;
	uint64 now = f->clock, next;

	L(E01);
	while ((next = next_clock(f)) != PART_NO_CLOCK && next <= now) {
		if (f->sent == next) {
			sending(f);
		}
		if (ap->arrival == next) {
			arrive(f);
		}
		if (ap->beacon == next) {
			L(B01);
			ap->beacon = now + BEACON_TIME;
			advertise(f, TRUE);
		}
		if (ap->look == next) {
			look(f);
		}
		if (f->config == ECHO && echo_due(&ap->host) == next) {
			echo_tick(&ap->host, f, now);
		}
	}
	interrupt_level(f);
	compare_memory(&f->memory);
	return next == PART_NO_CLOCK ? next : next - now;
}

static void restored(void *context, void *unbroken)
{
	F *f = context;
	World *w = unbroken;
	Point *ap = &f->ap;

	if (f->config != CABLE) {
		return;
	}
	whose = w;
	if (ap->known) {
		L(C02);
		ap->known = ap->joined = FALSE;
		ap->count = 0;
		ap->arrival = 0;
		uint64 now = f->clock;

		f->clock = ap->look;
		leave(f, 3);
		f->clock = now;
	}
	model->state->loaded(w->wifi);
}

static uint32 read_word(F *f, uint32 offset)
{
	L(R02);
	switch (offset) {
	case 0x3050:
		L(R03);
		return UINT32_MAX;
	case 0x3040:
		if (f->config == S3) {
			L(R03);
			return f->synthesizer[0x40 / 4] | 0x1000000;
		}
		return f->synthesizer[0x40 / 4];
	case 0x304c:
		L(R03);
		return f->synthesizer[0x4c / 4] | 0x1000000;
	case 0xd14:
		L(R03);
		return f->registers[offset / 4] | 1;
	case 0x90:
		L(R04);
		return f->last;
	case 0xc3c:
		L(R04);
		return f->cause;
	case 0xcb0:
		L(R04);
		return f->done;
	case 0xc40: case 0xcac: case 0xca4: case 0xca8: case 0x1320:
		L(R05);
		return 0;
	default:
		return offset < 0x3000 ? f->registers[offset / 4] : f->synthesizer[(offset - 0x3000) / 4];
	}
}

static void write_word(F *f, uint32 offset, uint32 value)
{
	L(W01);
	if (offset >= 0x3000) {
		f->synthesizer[(offset - 0x3000) / 4] = value;
		interrupt_level(f);
		return;
	}
	f->registers[offset / 4] = value;
	switch (offset) {
	case 0x84:
		L(W02);
		f->registers[offset / 4] &= ~1U;
		if ((value & 1) && !f->current && f->last) {
			const uint8 *p = place(&f->memory, (uint64)f->last + 8, 4);

			f->current = 0;
			if (p) {
				memcpy(&f->current, p, 4);
			}
		}
		break;
	case 0x88:
		L(W03);
		f->current = value;
		f->last = 0;
		break;
	case 0xc40:
		L(W04);
		f->cause &= ~value;
		break;
	case 0xcac:
		L(W04);
		f->done &= ~value;
		break;
	case 0xd08:
		if ((value & (OWNER | END)) == (OWNER | END)) {
			L(W05);
			f->sent = f->clock + DELAY;
		}
		break;
	}
	interrupt_level(f);
	part_output('e', 0);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	PartEvent access = input(&f->memory, e, f->config);
	uint32 address = access.a, size = access.a >> 32;
	uint32 offset;

	(void)known;
	f->clock = clock;
	switch (access.op) {
	case RESET:
		reset(f);
		return 0;
	case TICK:
		return tick(f);
	case READ: case WRITE:
		if (size != 4 || (address & 3) || (address - MAC >= MAC_SIZE(f->config) && address - ANALOG >= 0x1000)) {
			L(R01);
			return UINT64_MAX;
		}
		offset = address >= MAC ? address - MAC : 0x3000 + address - ANALOG;
		if (access.op == READ) {
			return read_word(f, offset);
		}
		write_word(f, offset, access.b);
		break;
	}
	return 0;
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	const Point *ap = &f->ap;

	part_x(to, "cause", f->cause);
	part_x(to, "done", f->done);
	part_x(to, "current", f->current);
	part_x(to, "last", f->last);
	part_x(to, "sent", f->sent);
	part_x(to, "high", f->high);
	part_x(to, "told", f->told);
	part_x_bytes(to, "registers", f->registers, sizeof(f->registers));
	part_x_bytes(to, "synthesizer", f->synthesizer, sizeof(f->synthesizer));
	part_x(to, "noted", ap->told);
	if (f->config == EMPTY) {
		return;
	}
	part_x_bytes(to, "station", ap->station, sizeof(ap->station));
	part_x(to, "known", ap->known);
	part_x(to, "joined", ap->joined);
	part_x(to, "asked", ap->asked);
	part_x(to, "sequence", ap->sequence);
	part_x(to, "beacon", ap->beacon);
	if (f->config == CABLE) {
		part_x(to, "look", ap->look);
	}
	part_x(to, "count", ap->count);
	if (ap->count) {
		part_x(to, "arrival", ap->arrival);
	}
	for (unsigned i = 0; i < ap->count; i++) {
		char name[32];

		snprintf(name, sizeof(name), "frames[%u].size", i);
		part_x(to, name, ap->frames[i].size);
		snprintf(name, sizeof(name), "frames[%u].data", i);
		part_x_bytes(to, name, ap->frames[i].data, ap->frames[i].size);
	}
	if (f->config == ECHO) {
		echo_x(&ap->host, to);
	}
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;

	(void)clock;
	PART_CHECK(part_value(saved, "high") == !!(part_value(saved, "cause") & f->registers[0xc34 / 4]), "C01");
	if (f->config != EMPTY) {
		PART_CHECK(!part_value(saved, "joined") || part_value(saved, "known"), "C02");
	}
	if (f->config == ECHO) {
		echo_conditions(saved);
	}
}

static PartEvent event(PartRandom *r, const void *context)
{
	const F *f = context;
	static const uint32 offsets[] = {0x84, 0x88, 0x90, 0xc34, 0xc3c, 0xc40, 0xca4, 0xca8,
		0xcac, 0xcb0, 0xd08, 0xd14, 0x1320, 0x2000, 0x304c, 0x3050, 0x30c4};
	static const uint32 values[] = {0, 1, OWNER, OWNER | 1, TX_DONE, RX_DONE, UINT32_MAX, START(TX)};
	static const unsigned frames[] = {PROBE, AUTH, ASSOC, DATA, PRIORITY, ARP, PING, UDP, TCP_SYN,
		TCP_DATA, TCP_FIN, GROUP, DHCP, ACTION, PROTECTED, BAD_LLC, LEAVE, DEAUTH, WILDCARD};
	uint32 choice = part_random(r, 100);
	uint32 i = part_random(r, 16);
	uint32 offset = PART_PICK(r, offsets);
	uint32 address = offset < 0x3000 ? MAC + offset : ANALOG + offset - 0x3000;

	if (choice < 34) {
		unsigned kind = PART_PICK(r, frames);

		if (f->config != EMPTY && part_random(r, 2)) {
			kind = f->ap.joined ? PART_PICK(r, frames) : f->ap.known ? ASSOC : AUTH;
		}
		return (PartEvent){SEND, kind, part_random(r, 3) ? 1 : 3};
	}
	if (choice < 46) {
		return (PartEvent){READ, WORD(address), 0};
	}
	if (choice < 66) {
		uint32 value = PART_PICK(r, values);

		if (offset == 0x88) {
			value = part_random(r, 4) ? RX(i) : RAM + RAM_SIZE;
		} else if (offset == 0x30c4) {
			value = CHANNEL(part_random(r, 3) ? f->ch : part_random(r, 16));
		} else if (offset == 0x84) {
			value = OWNER | part_random(r, 2);
		} else if (offset == 0xc34 || offset == 0xc40) {
			value = PART_PICK(r, values);
		}
		return (PartEvent){WRITE, WORD(address), value};
	}
	if (choice < 76) {
		uint32 field = part_random(r, 3);
		uint32 value = field == 0 ? OWNER | part_random(r, 1537) :
			field == 1 ? BUFFER(i) : part_random(r, 2) ? RX((i + 1) % 16) : 0;

		return (PartEvent){POKE, RX(i) + 4 * field, value};
	}
	if (choice < 80 && f->last >= RX(0) && f->last <= RX(15)) {
		return (PartEvent){RELINK, f->last, RX(i)};
	}
	if (choice < 87 && f->config == CABLE) {
		return (PartEvent){ARRIVE, part_random(r, WIRE_KINDS), 0};
	}
	if (choice == 99) {
		return (PartEvent){RESET, 0, 0};
	}
	return (PartEvent){TICK, 0, 0};
}

#define W(offset, value) {0, {WRITE, WORD(MAC + (offset)), value}, 0, NULL}
#define R(offset, value) {0, {READ, WORD(MAC + (offset)), 0}, value, NULL}
#define A(offset, value) {0, {WRITE, WORD(ANALOG + (offset)), value}, 0, NULL}
#define BAD(op, address, size) {0, {op, ACCESS(address, size), 0}, -1, NULL}
#define P(address, value) {0, {POKE, address, value}, 0, NULL}
#define LINK(n, next) {0, {RELINK, RX(n), next}, 0, NULL}
#define Z {0, {RESET, 0, 0}, 0, NULL}
#define T(wait) {wait, {TICK, 0, 0}, PART_ANY, NULL}
#define TX_FRAME(kind, pieces) {0, {SEND, kind, pieces}, 0, NULL}
#define S(kind) TX_FRAME(kind, 1), T(DELAY)
#define GET(kind) S(kind), T(DELAY)
#define WIRE(kind) {0, {ARRIVE, kind, 0}, 0, NULL}
#define CUT_CONNECTION {0, {CUT, 0, 0}, 0, NULL}
#define TUNE(ch) A(0xc4, CHANNEL(ch))
#define RX_ON W(0x84, OWNER), W(0x88, RX(0))
#define SETUP(ch) TUNE(ch), RX_ON, W(0xc34, TX_DONE | RX_DONE)
#define JOIN GET(AUTH), GET(ASSOC)
#define DESC(address, word, buffer, next) P(address, word), P((address) + 4, buffer), P((address) + 8, next)

static const PartStep begin[] = {
	{0, {TUNE_HOME, 0, 0}, 0, NULL}, RX_ON, W(0xc34, TX_DONE | RX_DONE), T(0)
};

static PartStep f01_chips[2][3 * (0x4000 / 4) + 32];

static size_t registers(unsigned config)
{
	PartStep *f01 = f01_chips[config == S3];
	size_t k = 0;
	F f;

	start(&f, config);
	f01[k++] = (PartStep)BAD(READ, MAC - 4, 4);
	f01[k++] = (PartStep)BAD(WRITE, MAC + MAC_SIZE(config), 4);
	f01[k++] = (PartStep)BAD(READ, ANALOG - 4, 4);
	f01[k++] = (PartStep)BAD(WRITE, ANALOG + 0x1000, 4);
	f01[k++] = (PartStep)BAD(READ, MAC + 1, 4);
	f01[k++] = (PartStep)BAD(WRITE, ANALOG + 2, 4);
	for (unsigned size = 0; size <= 8; size++) {
		if (size != 4) {
			f01[k++] = (PartStep)BAD(READ, MAC, size);
			f01[k++] = (PartStep)BAD(WRITE, ANALOG, size);
		}
	}
	for (unsigned i = 0; i < 0x4000; i += 4) {
		if (i >= MAC_SIZE(config) && i < 0x3000) {
			continue;
		}
		uint32 address = i < 0x3000 ? MAC + i : ANALOG + i - 0x3000;
		uint32 value = 0xa5a50000 | i;

		f01[k++] = (PartStep){0, {READ, WORD(address), 0}, read_word(&f, i), NULL};
		f01[k++] = (PartStep){0, {WRITE, WORD(address), value}, 0, NULL};
		write_word(&f, i, value);
		f01[k++] = (PartStep){0, {READ, WORD(address), 0}, read_word(&f, i), NULL};
	}
	f01[k++] = (PartStep)Z;
	f01[k++] = (PartStep)R(0x84, 0);
	f01[k++] = (PartStep)R(0xd14, 1);
	f01[k++] = (PartStep){0, {READ, WORD(ANALOG + 0x4c), 0}, 0x1000000, NULL};
	return k;
}

/* So many beacons that their numbers begin again */
static PartStep f07_numbers[4100];

static size_t beacons(void)
{
	for (size_t i = 0; i < PART_COUNT(f07_numbers); i++) {
		f07_numbers[i] = (PartStep)T(BEACON_TIME);
	}
	return PART_COUNT(f07_numbers);
}

static const PartStep f02[] = {
	SETUP(6), GET(PROBE), TX_FRAME(WILDCARD, 3), T(DELAY - 1), T(1), T(DELAY),
	TUNE(1), S(PROBE), TUNE(2), S(PROBE), TUNE(3), S(PROBE), TUNE(4), S(PROBE),
	TUNE(5), S(PROBE), TUNE(6), GET(PROBE), TUNE(7), S(PROBE), TUNE(8), S(PROBE),
	TUNE(9), S(PROBE), TUNE(10), S(PROBE), TUNE(11), S(PROBE), TUNE(12), S(PROBE),
	TUNE(13), S(PROBE), TUNE(0), S(PROBE), TUNE(14), S(PROBE), TUNE(6),
	A(0xc4, CHANNEL(6) + 1), S(PROBE), TUNE(6),
	W(0xd08, OWNER), T(DELAY), W(0xd08, END), T(DELAY), W(0xd08, START(RAM + RAM_SIZE)), T(DELAY),
	DESC(TX, OWNER | END | 0x4004, TX_DATA, 0), W(0xd08, START(TX)), T(DELAY),
	DESC(TX, OWNER | END | 0x8008, RAM + RAM_SIZE - 4, 0), W(0xd08, START(TX)), T(DELAY),
	DESC(TX, OWNER | 0x1001, TX_DATA, TX), W(0xd08, START(TX)), T(DELAY),
	DESC(TX, OWNER | END | 0x607607, TX_DATA, 0), W(0xd08, START(TX)), T(DELAY),
	S(TINY), S(TOO_BIG), S(WRONG_AP), TX_FRAME(WILDCARD, 16), T(DELAY), T(DELAY), TX_FRAME(WILDCARD, 17), T(DELAY),
	R(0xc3c, TX_DONE | RX_DONE), R(0xcb0, 1)
};

static const PartStep f03[] = {
	SETUP(6), P(RX(1) + 8, 0), GET(PROBE), R(0x90, RX(0)), GET(WILDCARD), R(0x90, RX(1)),
	GET(PROBE), LINK(1, RX(2)), R(0x84, OWNER), GET(PROBE), R(0x90, RX(2)),
	P(RX(3), 1536), GET(PROBE), P(RX(3), OWNER | 32), GET(PROBE),
	P(RX(3), OWNER | 1536), P(RX(3) + 4, RAM + RAM_SIZE), GET(PROBE),
	P(RX(3) + 4, BUFFER(3)), GET(PROBE), W(0x88, RAM + RAM_SIZE), GET(PROBE),
	W(0x88, RX(4)), P(RX(4), OWNER | 83), P(BUFFER(4) + 80, UINT32_MAX),
	GET(AUTH), R(0x90, RX(4)),
	W(0x84, 0), GET(PROBE), W(0x84, OWNER), S(PROBE), TUNE(1), T(DELAY),
	TUNE(6), GET(PROBE), R(0x90, RX(5)), Z,
	SETUP(6), DESC(RX(0), OWNER | 0x680, BUFFER(0), RX(1)),
	DESC(RX(1), OWNER | 0x680, BUFFER(1), 0), GET(AUTH), GET(ASSOC),
	GET(PROBE), LINK(1, RX(2)), DESC(RX(2), OWNER | 0x680, BUFFER(2), 0), GET(PROBE)
};

static const PartStep f04[] = {
	SETUP(6), GET(DATA), GET(ASSOC), GET(WILDCARD), S(WRONG_NAME), GET(PROBE),
	S(AUTH_TWO), GET(BAD_AUTH), GET(ASSOC), GET(AUTH), S(SHORT_ASSOC), GET(BAD_NAME),
	GET(SECURE), GET(ASSOC), GET(REASSOC), S(LEAVE), GET(DATA), GET(ASSOC), S(DEAUTH),
	GET(OTHER_STATION), GET(AUTH), GET(ASSOC), S(OTHER_STATION), GET(DATA)
};

static const PartStep f05[] = {
	SETUP(11), JOIN, S(DATA), S(PRIORITY), S(GROUP), S(BAD_LLC), GET(ARP), GET(PING), GET(UDP),
	GET(DHCP), GET(TCP_OTHER), GET(TCP_SYN), GET(TCP_REPEAT), GET(TCP_DATA), GET(TCP_FIN),
	S(TCP_RST), GET(TCP_SYN), T(ECHO_RATE), T(DELAY), Z
};

/* Nobody acknowledges what comes back */
static const PartStep f05_again[] = {
	SETUP(11), JOIN, GET(TCP_SYN), GET(TCP_DATA), T(ECHO_RATE), T(DELAY), T(2 * ECHO_RATE), T(DELAY),
	GET(TCP_FIN), T(DELAY), S(TCP_FIN), T(DELAY), T(ECHO_RATE), T(DELAY),
	T(2 * ECHO_RATE), T(DELAY), T(2 * ECHO_RATE), T(DELAY), T(2 * ECHO_RATE), T(DELAY)
};

static const PartStep f05_cable[] = {
	SETUP(6), JOIN, S(DATA), S(PRIORITY), S(GROUP), S(BAD_LLC), WIRE(WIRE_DATA),
	WIRE(WIRE_GROUP), WIRE(WIRE_OTHER), WIRE(WIRE_SELF), WIRE(WIRE_MAX), T(LOOK_TIME),
	T(DELAY), T(DELAY), T(DELAY), WIRE(WIRE_GROUP), WIRE(WIRE_GROUP), WIRE(WIRE_GROUP),
	WIRE(WIRE_GROUP), WIRE(WIRE_GROUP), WIRE(WIRE_GROUP), WIRE(WIRE_GROUP), WIRE(WIRE_GROUP),
	WIRE(WIRE_GROUP), T(LOOK_TIME), T(DELAY), T(DELAY), T(8 * DELAY), CUT_CONNECTION,
	T(3 * DELAY), GET(DATA), JOIN, S(DATA)
};

#define ACTIONS S(ACTION), S(ACTION), S(BEACON), S(RESPONSE)
static const PartStep f06[] = {
	SETUP(6), ACTIONS, GET(AUTH), GET(SECURE),
	GET(SECURE), GET(ASSOC), S(PROTECTED), S(PROTECTED), W(0x88, 0), GET(PROBE), GET(PROBE),
	Z, TUNE(6), ACTIONS
};

/* Who looks for the network and does not join */
static const PartStep f06_password[] = {
	SETUP(6), S(PROBE), T(US(1000000) - DELAY - 1), S(WILDCARD), S(WRONG_NAME), GET(AUTH), GET(PROBE), S(DEAUTH),
	S(PROBE), T(US(1000000) - 2 * DELAY), S(OTHER_STATION), S(PROBE), T(US(1000000) - 2 * DELAY - 1),
	S(PROBE), T(1), S(PROBE), S(PROBE)
};
static const PartStep f06_patience[] = {
	SETUP(6), S(PROBE), T(US(1000000) - DELAY - 1), S(PROBE), Z,
	SETUP(6), S(PROBE), T(US(1000000) - DELAY), S(PROBE)
};

static const PartStep f06_queue[] = {
	SETUP(6), JOIN, WIRE(WIRE_SELF), WIRE(WIRE_SELF), T(LOOK_TIME), CUT_CONNECTION, T(3 * DELAY)
};

static const PartStep f07[] = {
	SETUP(6), T(BEACON_TIME - 1), T(1), T(DELAY), T(BEACON_TIME - DELAY),
	T(BEACON_TIME), T(BEACON_TIME), T(BEACON_TIME), T(BEACON_TIME), T(BEACON_TIME),
	T(BEACON_TIME), T(BEACON_TIME), T(US(1000000) - 9 * BEACON_TIME),
	TUNE(1), T(BEACON_TIME), T(DELAY),
	TUNE(6), W(0x84, 0), T(BEACON_TIME), T(DELAY), W(0x84, OWNER), T(BEACON_TIME), T(DELAY)
};

static const PartStep f08[] = {
	TUNE(6), RX_ON, S(PROBE), R(0xc3c, TX_DONE), R(0xcb0, 1), W(0xc34, TX_DONE),
	W(0xc34, 0), T(DELAY), W(0xc34, RX_DONE), R(0xc3c, TX_DONE | RX_DONE),
	W(0xc40, RX_DONE), W(0xc34, TX_DONE), W(0xcac, 1), R(0xcb0, 0),
	W(0xc40, TX_DONE), R(0xc3c, 0), W(0xc34, UINT32_MAX), GET(AUTH), Z
};

static const PartStep no_point[] = {
	SETUP(6), S(PROBE), S(AUTH), S(ASSOC), S(DATA), S(BEACON), T(US(1000000))
};

static const PartStep full[] = {
	SETUP(11), JOIN, GET(TCP_MSS_ONE), S(TCP_MANY), T(16 * DELAY),
	T(ECHO_RATE - 16 * DELAY), T(16 * DELAY)
};

static const PartStep cut[] = {
	SETUP(6), S(AUTH), CUT_CONNECTION, T(3 * DELAY), JOIN, S(PROBE), CUT_CONNECTION, T(3 * DELAY)
};

#define MOMENT(name, test) \
static std_bool name(const void *context, const PartEvent *last, uint64 clock) \
{ \
	const F *f = context; \
	(void)last; \
	(void)clock; \
	return f->config != CABLE && (test); \
}

MOMENT(sending_frame, f->sent)
MOMENT(queued, f->ap.count)
MOMENT(queue_full, f->ap.count == QUEUE)
MOMENT(authenticated, f->ap.known && !f->ap.joined)
MOMENT(high, f->high)
MOMENT(asking, f->ap.asked)

static std_bool cutting(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;

	(void)clock;
	return f->config == CABLE && last->op == CUT && f->ap.known;
}

static std_bool low(const void *context)
{
	return !((const F *)context)->high;
}

static std_bool joined(const void *context)
{
	const F *f = context;

	return f->config != CABLE && f->ap.joined;
}

static std_bool opening(const void *context)
{
	const F *f = context;

	return f->config == ECHO && f->ap.host.connections[0].syn;
}

static const PartNeedless needless[] = {
	{"limit cause", "the driver would see bits that it does not know, nothing else"},
	{"limit done", "as cause"},
	{"limit told", "a note more or less"},
	{"limit noted", "as told"},
	{"limit sequence", "16 bits of it are sent"},
	{"limit packets", "a number in a packet, of which only 16 bits are used"},
	{"limit connections.port", "it is only compared and sent, and 16 bits of it are used"},
	{"limit connections.window", "what is sent ends with count too"},
	{"limit connections.mss", "echo_host.c has it, where connections are more frequent"},
	{"limit connections.sent", "as mss"},
	{"refuse a station that joined without authentication", "the next frame that it sends corrects that"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 160, LOOK_TIME, DELAY, DELAY + 1, US(1000), BEACON_TIME};
	static const PartMoment moments[] = {
		{"Sending", sending_frame}, {"Frames waiting", queued}, {"Full queue", queue_full},
		{"Authenticated", authenticated}, {"Interrupt high", high}, {"Asked", asking}, {"Cable cut", cutting}
	};
	static const PartBad bad[] = {
		{"C01", "high", 1, low}, {"C02", "known", 0, joined},
		{"EC01", "connections.mss", 0, opening}, {"EC02", "connections.sent", 1, opening}
	};
	static const char *const checks[] = {"told", "noted", "asked", NULL};	/* only for notes */
	const PartScript scripts[] = {
		{"F01", EMPTY, f01_chips[0], registers(EMPTY), TRUE, FALSE},
		{"F01 S3", S3, f01_chips[1], registers(S3), TRUE, FALSE}, {"F07 numbers", OPEN, f07_numbers, beacons(), TRUE, FALSE},
		PART_SCRIPT("F02", OPEN, f02), PART_SCRIPT("F03", OPEN, f03), PART_SCRIPT("F04", OPEN, f04),
		PART_SCRIPT("F02 S3", S3, f02), PART_SCRIPT("F03 S3", S3, f03), PART_SCRIPT("F04 S3", S3, f04),
		PART_SCRIPT("F05 echo", ECHO, f05), PART_SCRIPT("F05 again", ECHO, f05_again),
		PART_APART_SCRIPT("F05 cable", CABLE, f05_cable),
		PART_SCRIPT("F06", OPEN, f06), PART_SCRIPT("F06 password", OPEN, f06_password),
		PART_SCRIPT("F06 patience", OPEN, f06_patience), PART_SCRIPT("F06 full", ECHO, full),
		PART_APART_SCRIPT("F06 cable", CABLE, f06_queue), PART_SCRIPT("F07", OPEN, f07),
		PART_SCRIPT("F08", OPEN, f08), PART_SCRIPT("No access point", EMPTY, no_point),
		PART_APART_SCRIPT("C02", CABLE, cut)
	};
	const PartCheck check = {
		.name = "esp32-wifi", .state = model->state, .configs = CONFIGURATIONS, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .restored = restored, .formula_size = sizeof(F),
		.start = start, .formula = formula, .x = x, .due = due, .conditions = conditions,
		.lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .begin = begin, .begin_count = PART_COUNT(begin),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless), .checks = checks
	};

	return part_check_main(&check, argc, argv);
}
