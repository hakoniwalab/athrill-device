/* docs/design/state/w5500.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "ethernet_link.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, SELECT, BYTE, ARRIVES, PLUG, RESET };
enum { MR = 0, SHAR = 9, IR = 0x15, IMR, SIR, SIMR, RTR, RCR = 0x1b, PTIMER, PMRU = 0x26, UIPR = 0x28, UPORTR = 0x2c, PHYCFGR = 0x2e, VERSIONR = 0x39 };
enum { S_MR = 0, S_CR, S_IR, S_SR, DHAR = 6, S_TTL = 0x16, RXBUF = 0x1e, TXBUF, TX_FSR = 0x20, TX_RD = 0x22, TX_WR = 0x24, RX_RSR = 0x26, RX_RD = 0x28,
	RX_WR = 0x2a, S_IMR = 0x2c, S_FRAG };
enum { COMMON = 0, SOCKET = 1, TXB = 2, RXB = 3 };	/* blocks of socket 0. Those of socket n are 4 n higher */
enum { MACRAW = 4, NO_IPV6 = 0x10, NO_MULTICAST = 0x20, NO_BROADCAST = 0x40, FILTER = 0x80, OPEN = 1, CLOSE = 0x10, SEND = 0x20, RECV = 0x40, OPENED = 0x42 };
enum { SENT = 0x10, RECEIVED = 4 };
enum { ALL = 0x4000, QUEUE = 8, LONGEST = ETHERNET_FRAME_MAX };

/* P: a cable; no cable; a cable and a clock so slow that it is looked at with each tick */
enum { CABLE, NO_CABLE, SLOW, CONFIG_COUNT };
static const uint64 rates[CONFIG_COUNT] = {1000000, 1000000, 9999}, polls[CONFIG_COUNT] = {100, 0, 1};

/* The cable, the same in F and in the world. A frame: to whom, IPv6 from bit 4, the first byte after the header from bit 8, its length from bit 16 */
enum { MINE, OTHER, EVERYBODY, GROUP };
#define FRAME(to, length, first) ((uint64)(to) | (uint64)(first) << 8 | (uint64)(length) << 16)
#define IPV6 0x10U
struct EthernetLink {
	std_bool up;
	uint32 count;
	uint64 frame[QUEUE];
};

static void arrives(struct EthernetLink *l, uint64 frame)
{
	if (l->up && l->count < QUEUE) {
		l->frame[l->count++] = frame;
	}
}

static const uint8 mac[6] = {2, 1, 2, 3, 4, 5};

static uint32 next_frame(struct EthernetLink *l, uint8 *to)
{
	uint64 frame = l->frame[0];
	uint32 length = (uint32)(frame >> 16);
	if (l->count == 0U) {
		return 0;
	}
	memmove(l->frame, l->frame + 1, sizeof(l->frame) - sizeof(l->frame[0]));
	l->count--;
	memset(to, 0, 14);
	memcpy(to, mac, 6);
	switch (frame & 3U) {
	case OTHER: to[5]++; break;
	case EVERYBODY: memset(to, 0xff, 6); break;
	case GROUP: to[0] = 0x33; break;
	default: break;
	}
	to[12] = frame & IPV6 ? 0x86 : 8;
	to[13] = frame & IPV6 ? 0xdd : 0;
	for (uint32 i = 14; i < length; i++) {
		to[i] = (uint8)((frame >> 8 & 0xffU) + i - 14U);
	}
	return length;
}

static void sent(const uint8 *data, uint32 size)
{
	uint64 sum = 0;
	for (uint32 i = 0; i < size; i++) {
		sum = sum * 257U + data[i];
	}
	part_output('f', size);
	part_output('d', sum);
}

/* What the model has for ethernet_link.c */
static struct EthernetLink *plugged;
EthernetLink *ethernet_link_open(uint32 port) { return port == 5555U ? plugged : NULL; }
void ethernet_link_close(EthernetLink *link) { (void)link; }
std_bool ethernet_link_is_up(EthernetLink *link) { part_touch(); return link->up; }
uint32 ethernet_link_receive(EthernetLink *link, uint8 frame[ETHERNET_FRAME_MAX]) { part_touch(); return next_frame(link, frame); }
void ethernet_link_send(EthernetLink *link, const uint8 *frame, uint32 size)
{
	if (link->up) {
		sent(frame, size);
	}
}

/* The world around the model */

static const AthrillDeviceModelOps *const model = &athrill_device_w5500_model;

typedef struct {
	void *chip;
	unsigned config;
	const char *port;
	std_bool no_line;
	struct EthernetLink link;
	AthrillDeviceNode node;
} World;

static uint64 frequency(void *context) { return rates[((World *)context)->config]; }

static sint32 host_value(void *context, const char *key, const char **value)
{
	*value = ((World *)context)->port;
	return *value != NULL && strcmp(key, "DEVICE_CONFIG_W5500_TCP_PORT") == 0 ? 0 : -1;
}

static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	line->value = 17;
	return !((World *)context)->no_line && strcmp(name, "int-gpios") == 0 && index == 0U ? 0 : -1;
}

static sint32 gpio_drive(void *context, AthrillDeviceGpioLine line, std_bool high)
{
	(void)context;
	part_output(line.value == 17U ? 'g' : 'x', high);
	return 0;
}

static World *create_world(unsigned config, const char *port, std_bool no_line, sint32 *result)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_frequency_hz = frequency, .host_value = host_value
	};
	static const AthrillDeviceResourceOps resources = { .struct_size = sizeof(resources), .get_gpio = get_gpio, .gpio_drive = gpio_drive };
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->port = port;
	w->no_line = no_line;
	w->node = (AthrillDeviceNode){ .path = "/ethernet" };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->chip) != 0) {
		part_fail("cannot create the part");
	}
	plugged = &w->link;
	*result = model->connect(w->chip, &connect);
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	sint32 result;
	World *w = create_world(config, config == NO_CABLE ? NULL : "5555", FALSE, &result);
	(void)restoring;
	if (result != 0 || model->reset(w->chip) != 0) {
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
/* The test keeps the cable, so that only the part can make a difference. That it is a new one is of the target. */
static void carry(void *from, void *to) { ((World *)to)->link = ((World *)from)->link; }

static std_bool told(World *w)
{
	PartX *saved = part_save(w);
	if (saved == NULL) {	/* a broken state */
		return FALSE;
	}
	std_bool value = part_value(saved, "told_mode") != 0U;
	part_free(saved);
	return value;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	switch (e->op) {
	case TICK: {
		AthrillDeviceTickResult result = {0};
		if (model->tick(w->chip, clock, &result) != 0 || (result.contract == ATHRILL_DEVICE_TICK_NONE) != (w->config == NO_CABLE)) {
			part_fail("a wrong tick");
		}
		return result.next_event_interval;
	}
	case SELECT:
		model->spi->set_chip_select(w->chip, e->a != 0U);
		return 0;
	case BYTE: {
		std_bool open = e->a == OPEN && !told(w);	/* The note goes to stderr. That it was made is seen in what is saved. */
		uint64 answer = model->spi->exchange_byte(w->chip, (uint8)e->a);
		if (open && told(w)) {
			part_output('n', 1);
		}
		return answer;
	}
	case ARRIVES:
		arrives(&w->link, e->a);
		return 0;
	case PLUG:
		w->link.up = e->a != 0U;
		return 0;
	default:
		return (uint64)(int64_t)model->reset(w->chip);
	}
}

/* F */

#define LINES(X) X(Z01) X(Z02) X(P01) X(P02) X(P03) X(P04) X(P05) X(P06) X(C01) X(C02) X(C03) X(C04) X(C05) X(K01) X(K02) X(K03) X(K04) X(K05) \
	X(K06) X(K07) X(K08) X(K09) X(B01) X(B02) X(T01) X(T02) X(T03) X(T04) X(T05) X(T06) X(T07) X(I01) X(I02)
PART_LINES(LINES);

typedef struct {
	unsigned config;
	std_bool high, noted;
	uint64 poll;
	uint8 common[64], socket[8][48], tx[ALL], rx[ALL];
	uint16 taken, at;
	uint32 count, left;
	uint8 control;
	struct EthernetLink link;
} F;

static uint16 word(const uint8 *r, unsigned at) { return (uint16)(r[at] << 8 | r[at + 1U]); }
static void put(uint8 *r, unsigned at, uint32 value) { r[at] = (uint8)(value >> 8); r[at + 1U] = (uint8)value; }
static uint32 size_of_buffer(const F *f, unsigned at) { uint32 kb = f->socket[0][at]; return kb > 16U ? ALL : kb * 1024U; }
static uint32 not_taken(const F *f) { return (uint16)(word(f->socket[0], RX_WR) - f->taken); }

static void line(F *f)
{
	f->common[SIR] = 0;
	L(I01);
	for (unsigned n = 0; n < 8U; n++) {
		f->common[SIR] |= (uint8)(((f->socket[n][S_IR] & f->socket[n][S_IMR]) != 0U) << n);
	}
	std_bool high = (f->common[SIR] & f->common[SIMR]) == 0U;
	if (high != f->high) {
		L(I02);
		f->high = high;
		part_output('g', high);
	}
}

static void registers(F *f)
{
	L(Z02);
	memset(f->common, 0, sizeof(f->common));
	memset(f->socket, 0, sizeof(f->socket));
	put(f->common, RTR, 2000);
	f->common[RCR] = 8;
	f->common[PHYCFGR] = 0xb8;
	f->common[VERSIONR] = 4;
	for (unsigned n = 0; n < 8U; n++) {
		f->socket[n][RXBUF] = f->socket[n][TXBUF] = 2;
		f->socket[n][S_IMR] = 0xff;
	}
	f->common[PTIMER] = 0x28;
	put(f->common, PMRU, 0xffff);
	for (unsigned n = 0; n < 8U; n++) {
		memset(&f->socket[n][DHAR], 0xff, 6);
		f->socket[n][S_TTL] = 0x80;
		f->socket[n][S_FRAG] = 0x40;
	}
	f->taken = 0;
	line(f);
}

static void command(F *f, unsigned n, uint8 value)
{
	uint8 *s = f->socket[n];
	if (value == OPEN) {
		if (n != 0U || (s[S_MR] & 15U) != MACRAW) {
			L(K02);
			if (!f->noted) {
				f->noted = TRUE;
				part_output('n', 1);
			}
			return;
		}
		L(K01);
		s[S_SR] = OPENED;
		put(s, TX_RD, 0);
		put(s, TX_WR, 0);
		put(s, RX_RD, 0);
		put(s, RX_WR, 0);
		f->taken = 0;
	} else if (value == CLOSE) {
		L(K03);
		s[S_SR] = 0;
	} else if (s[S_SR] != OPENED) {
		L(K04);
	} else if (value == RECV) {
		L(K05);
		f->taken = word(s, RX_RD);
	} else if (value == SEND) {
		uint16 from = word(s, TX_RD);
		uint32 length = (uint16)(word(s, TX_WR) - from), size = size_of_buffer(f, TXBUF);
		uint8 frame[LONGEST];
		if (length > size || length > LONGEST) {
			L(K07);
		} else if (f->config != NO_CABLE && f->link.up) {
			L(K06);
			for (uint32 i = 0; i < length; i++) {
				frame[i] = f->tx[((uint32)from + i) % size];
			}
			sent(frame, length);
		}
		L(K08);
		put(s, TX_RD, word(s, TX_WR));
		s[S_IR] |= SENT;
	} else {
		L(K09);
	}
}

static uint8 half(uint32 value, unsigned at) { return (uint8)(at % 2U == 0U ? value >> 8 : value); }

static uint8 read_byte(F *f, unsigned block, unsigned at)
{
	const uint8 *s = f->socket[block / 4U];
	if (block == COMMON) {
		L(C01);
		if (at == PHYCFGR) {
			L(C02);
			return (f->common[at] & 0xf8U) | (f->config != NO_CABLE && f->link.up ? 7U : 0U);
		}
		return at < 64U ? f->common[at] : 0U;
	}
	if (block % 4U == SOCKET) {
		L(C03);
		if (block / 4U == 0U && (at | 1U) == TX_FSR + 1U) {
			uint32 waits = (uint16)(word(s, TX_WR) - word(s, TX_RD)), size = size_of_buffer(f, TXBUF);
			L(C04);
			return half(waits < size ? size - waits : 0U, at);
		}
		if (block / 4U == 0U && (at | 1U) == RX_RSR + 1U) {
			L(C05);
			return half(not_taken(f), at);
		}
		return at < 48U ? s[at] : 0U;
	}
	uint32 size = size_of_buffer(f, block == TXB ? TXBUF : RXBUF);
	if ((block != TXB && block != RXB) || size == 0U) {
		L(B02);
		return 0;
	}
	L(B01);
	return block == TXB ? f->tx[at % size] : f->rx[at % size];
}

static void write_byte(F *f, unsigned block, unsigned at, uint8 value)
{
	unsigned n = block / 4U;
	if (block == COMMON) {
		if (at == MR && (value & 0x80U)) {
			registers(f);
			return;
		}
		if (at < 64U && at != SIR && at != VERSIONR) {
			std_bool only_read = at == IR || (at >= UIPR && at < PHYCFGR);
			L(P04);
			f->common[at] = only_read ? 0U : value;
			line(f);
		}
		return;
	}
	if (block % 4U == SOCKET) {
		if (at == S_CR) {
			command(f, n, value);
			line(f);
		} else if (at == S_IR) {
			L(P05);
			f->socket[n][at] &= (uint8)~value;
			line(f);
		} else if (at < 48U && at != S_SR && !(at >= TX_FSR && at < TX_WR) && !(at >= RX_RSR && at < RX_RD) && !(at >= RX_WR && at < S_IMR)) {
			L(P06);
			f->socket[n][at] = value;
			line(f);
		}
		return;
	}
	uint32 size = size_of_buffer(f, block == TXB ? TXBUF : RXBUF);
	if ((block == TXB || block == RXB) && size != 0U) {
		L(B01);
		(block == TXB ? f->tx : f->rx)[at % size] = value;
	}
}

static uint8 byte(F *f, uint8 value)
{
	static const uint32 lengths[] = {UINT32_MAX, 1, 2, 4};
	if (f->count < 3U) {
		L(P01);
		if (f->count < 2U) {
			f->at = (uint16)(f->at << 8 | value);
		} else {
			f->control = value;
			f->left = lengths[value & 3U];
		}
		return (uint8)++f->count;
	}
	if (f->left == 0U) {
		L(P02);
		return 0;
	}
	L(P03);
	f->left--;
	unsigned block = f->control >> 3, at = f->at++;
	if (f->control & 4U) {
		write_byte(f, block, at, value);
		return 0;
	}
	return read_byte(f, block, at);
}

static std_bool passes(const F *f, const uint8 *frame)
{
	static const uint8 all[6] = {0xff, 0xff, 0xff, 0xff, 0xff, 0xff};
	uint8 m = f->socket[0][S_MR];
	L(T04);
	if ((m & NO_IPV6) && frame[12] == 0x86U && frame[13] == 0xddU) {
		return FALSE;
	}
	if (memcmp(frame, all, 6) == 0) {
		return !(m & NO_BROADCAST);
	}
	if (frame[0] & 1U) {
		return !(m & NO_MULTICAST);
	}
	return !(m & FILTER) || memcmp(frame, &f->common[SHAR], 6) == 0;
}

static uint64 tick(F *f, uint64 clock)
{
	uint8 *s = f->socket[0], frame[LONGEST];
	uint32 size = size_of_buffer(f, RXBUF), length;
	if (f->config == NO_CABLE) {
		L(T01);
		return UINT64_MAX;
	}
	if (clock < f->poll) {
		return f->poll - clock;
	}
	L(T02);
	f->poll = clock + polls[f->config];
	while (s[S_SR] != OPENED || not_taken(f) + 2U + LONGEST <= size) {
		length = next_frame(&f->link, frame);
		if (length == 0U) {
			break;
		}
		if (s[S_SR] != OPENED) {
			L(T03);
			continue;
		}
		if (!passes(f, frame)) {
			continue;
		}
		L(T05);
		uint16 to = word(s, RX_WR);
		f->rx[to++ % size] = (uint8)((length + 2U) >> 8);
		f->rx[to++ % size] = (uint8)(length + 2U);
		for (uint32 i = 0; i < length; i++) {
			f->rx[to++ % size] = frame[i];
		}
		put(s, RX_WR, to);
		s[S_IR] |= RECEIVED;
	}
	if (f->link.count != 0U) {
		L(T06);
	}
	L(T07);
	line(f);
	return polls[f->config];
}

static void reset(F *f)
{
	L(Z01);
	f->poll = 0;
	f->count = f->at = 0;
	f->high = FALSE;
	registers(f);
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
	(void)known;
	switch (e->op) {
	case TICK: return tick(f, clock);
	case SELECT: f->count = f->at = 0; return 0;
	case BYTE: return byte(f, (uint8)e->a);
	case ARRIVES: arrives(&f->link, e->a); return 0;
	case PLUG: f->link.up = e->a != 0U; return 0;
	default: reset(f); return 0;
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "int_level", f->high);
	if (f->config != NO_CABLE) {
		part_x(to, "next_poll", f->poll);
	} else {
		part_x_any(to, "next_poll");
	}
	part_x_bytes(to, "common", f->common, sizeof(f->common));
	part_x_bytes(to, "sockets", f->socket, sizeof(f->socket));
	part_x(to, "rx_read", f->taken);
	part_x_bytes(to, "tx", f->tx, sizeof(f->tx));
	part_x_bytes(to, "rx", f->rx, sizeof(f->rx));
	part_x(to, "header_count", f->count);
	part_x(to, "address", f->at);
	if (f->count == 3U) {
		part_x(to, "control", f->control);
		part_x(to, "data_left", f->left);
	} else {
		part_x_any(to, "control");
		part_x_any(to, "data_left");
	}
	part_x(to, "told_mode", f->noted);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	PART_CHECK(part_value(saved, "int_level") == ((f->common[SIR] & f->common[SIMR]) == 0U), "C01");
	PART_CHECK(part_value(saved, "header_count") <= 3U, "C02");
	PART_CHECK(f->config == NO_CABLE || part_value(saved, "next_poll") <= clock + polls[f->config], "C03");
}

static uint64 due(const void *context)
{
	const F *f = context;
	return f->config == NO_CABLE ? PART_NO_CLOCK : f->poll;
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint8 controls[] = {0, 0, 4, 4, 5, 8, 8, 9, 0xa, 0xc, 0xc, 0xc, 0xd, 0xd, 0xd, 0xd, 0xd, 0x10, 0x14, 0x14, 0x14, 0x18, 0x18, 0x1c, 0x28, 0x2c, 0x2d, 0x34, 0x20};
	static const uint8 low[] = {S_CR, S_CR, S_CR, S_CR, S_IR, S_MR, S_MR, SHAR, IR, SIR, SIMR, SIMR, RXBUF, TXBUF, TX_FSR, TX_RD, TX_WR, TX_WR, RX_RSR, RX_RD, RX_RD, RX_WR,
		S_IMR, PHYCFGR, VERSIONR, 0x3f, UIPR};
	static const uint8 values[] = {0, 0, 1, 1, 2, 3, 4, 4, 8, 16, 17, MACRAW | FILTER, MACRAW | NO_BROADCAST, MACRAW | NO_MULTICAST, MACRAW | NO_IPV6, 0xff, 0x55};
	static const uint8 commands[] = {OPEN, OPEN, OPEN, SEND, SEND, SEND, RECV, RECV, RECV, RECV, CLOSE, 0x21};
	static const uint32 lengths[] = {14, 60, 61, 500, 1518};
	const F *f = context;
	uint32 what = part_random(random, 100);
	if (what < 1U) {
		return (PartEvent){part_random(random, 3) ? TICK : RESET, 0, 0};
	}
	if (what < 10U) {
		uint32 to = part_random(random, 4);
		uint32 length = PART_PICK(random, lengths);
		uint64 frame = FRAME(to, length, part_random(random, 256));
		return (PartEvent){ARRIVES, frame | (part_random(random, 4) ? 0U : IPV6), 0};
	}
	if (what < 13U) {
		return (PartEvent){PLUG, part_random(random, 4) != 0U, 0};
	}
	if (f->count == 3U && (f->left == 0U || what > 80U)) {
		return (PartEvent){SELECT, part_random(random, 2), 0};
	}
	if (f->count == 0U) {
		return (PartEvent){BYTE, part_random(random, 25) ? 0U : part_random(random, 256), 0};
	}
	if (f->count == 1U) {
		return (PartEvent){BYTE, part_random(random, 12) ? PART_PICK(random, low) : part_random(random, 256), 0};
	}
	if (f->count == 2U) {
		return (PartEvent){BYTE, PART_PICK(random, controls), 0};
	}
	if ((f->control & 0xfcU) == 0xcU && f->at == S_CR) {
		return (PartEvent){BYTE, PART_PICK(random, commands), 0};
	}
	/* The pointers as a driver has them: the frame that is there was read */
	if ((f->control & 0xfcU) == 0xcU && (f->at | 1U) == RX_RD + 1U && part_random(random, 4)) {
		return (PartEvent){BYTE, f->socket[0][f->at + 2U], 0};
	}
	return (PartEvent){BYTE, part_random(random, 3) ? PART_PICK(random, values) : part_random(random, 256), 0};
}

/* What is said for F01 to F12 in the document */
#define SEL(on) {0, {SELECT, on, 0}, 0, ""}
#define B(value, answer) {0, {BYTE, value, 0}, answer, ""}
#define BO(value, outputs) {0, {BYTE, value, 0}, 0, outputs}
#define HEAD(at, control) SEL(1), B((at) >> 8, 1), B((at) & 0xff, 2), B(control, 3)
#define W(at, block, value, outputs) HEAD(at, (block) << 3 | 5), BO(value, outputs), SEL(0)
#define W2(at, block, value) HEAD(at, (block) << 3 | 6), B((value) >> 8, 0), B((value) & 0xff, 0), SEL(0)
#define R(at, block, value) HEAD(at, (block) << 3 | 1), B(0, value), SEL(0)
#define R2(at, block, value) HEAD(at, (block) << 3 | 2), B(0, (value) >> 8), B(0, (value) & 0xff), SEL(0)
#define DO(command, outputs) W(S_CR, SOCKET, command, outputs)
#define T(wait, answer, outputs) {wait, {TICK, 0, 0}, (uint64)(answer), outputs}
#define IN(frame) {0, {ARRIVES, frame, 0}, 0, ""}
#define CABLE_IS(up) {0, {PLUG, up, 0}, 0, ""}
#define DO_RESET(outputs) {0, {RESET, 0, 0}, 0, outputs}
#define MODE(value) W(S_MR, SOCKET, value, "")

static const PartStep f01[] = {
	DO_RESET("g1"), R(MR, COMMON, 0), R2(RTR, COMMON, 2000), R(RCR, COMMON, 8), R(PTIMER, COMMON, 0x28), R2(PMRU, COMMON, 0xffff), R(PHYCFGR, COMMON, 0xb8),
	R(VERSIONR, COMMON, 4), R(0x40, COMMON, 0), R2(RXBUF, 29, 0x202), R(S_IMR, 29, 0xff), R(DHAR, SOCKET, 0xff), R(S_TTL, SOCKET, 0x80), R2(S_FRAG, 5, 0x4000),
	R(S_SR, SOCKET, 0), R2(TX_FSR, SOCKET, 0x800), R2(TX_FSR, 5, 0), R(0x30, SOCKET, 0), T(0, 100, ""),
	W(PTIMER, COMMON, 0, ""), W2(PMRU, COMMON, 0), W2(DHAR + 4, 29, 0), W(S_TTL, 29, 0, ""), W2(S_FRAG, 29, 0), W(MR, COMMON, 0x80, ""),
	R(PTIMER, COMMON, 0x28), R2(PMRU, COMMON, 0xffff), R2(DHAR + 4, 29, 0xffff), R(S_TTL, 29, 0x80), R2(S_FRAG, 29, 0x4000)
};
static const PartStep f02[] = {	/* SPI: the end by the select or by the length, addresses go on */
	HEAD(SHAR, 4), B(2, 0), B(1, 0), B(2, 0), B(3, 0), B(4, 0), B(5, 0), SEL(0), HEAD(SHAR, 0), B(0, 2), B(0, 1), B(0, 2), SEL(1), B(0, 1), B(SHAR + 5, 2),
	B(3, 3), B(0, 5), B(0, 0), B(0, 0), B(0, 0), B(0, 0), SEL(0), W(MR, COMMON, 0x80, ""), R(SHAR, COMMON, 0), W2(SHAR, COMMON, 0x201)
};
static const PartStep f03[] = {	/* what only reads, and what clears */
	W(SIR, COMMON, 9, ""), R(SIR, COMMON, 0), W(VERSIONR, COMMON, 9, ""), R(VERSIONR, COMMON, 4), W(S_SR, SOCKET, 9, ""), R(S_SR, SOCKET, 0),
	W2(TX_RD, SOCKET, 9), R2(TX_RD, SOCKET, 0), W2(RX_WR, SOCKET, 9), R2(RX_WR, SOCKET, 0), W2(RX_RSR, SOCKET, 9), R2(RX_RSR, SOCKET, 0), W2(TX_FSR, 5, 9),
	R2(TX_FSR, 5, 0), W(PHYCFGR, COMMON, 0x57, ""), R(PHYCFGR, COMMON, 0x50), W2(0x04, 5, 0x1234), R2(0x04, 5, 0x1234), W(0x30, SOCKET, 5, ""),
	W(IR, COMMON, 0xff, ""), R(IR, COMMON, 0), W2(UIPR, COMMON, 0x1234), W2(UIPR + 2, COMMON, 0x5678), W2(UPORTR, COMMON, 0x9abc),
	R2(UIPR, COMMON, 0), R2(UIPR + 2, COMMON, 0), R2(UPORTR, COMMON, 0)
};
static const PartStep f04[] = {	/* a frame is sent, with its interrupt */
	CABLE_IS(1), R(PHYCFGR, COMMON, 0xbf), W(SIMR, COMMON, 1, ""), MODE(MACRAW), DO(OPEN, ""), R(S_SR, SOCKET, 0x42), HEAD(0, 0x14), B(1, 0), B(2, 0), B(3, 0),
	SEL(0), W2(TX_WR, SOCKET, 3), R2(TX_FSR, SOCKET, 0x7fd), DO(SEND, "f3 d66566 g0"), R(S_CR, SOCKET, 0), R2(TX_RD, SOCKET, 3), R2(TX_FSR, SOCKET, 0x800),
	R(S_IR, SOCKET, 0x10), R(SIR, COMMON, 1), W(S_IR, SOCKET, 0x10, "g1"), R(SIR, COMMON, 0), CABLE_IS(0), DO(SEND, "g0")
};
static const PartStep f05[] = {	/* the buffer to send goes on at its end; too long; no buffer */
	CABLE_IS(1), MODE(MACRAW), W(TXBUF, SOCKET, 1, ""), DO(OPEN, ""), W2(TX_WR, SOCKET, 0x3ff), DO(SEND, NULL), HEAD(0x3ff, 0x14), B(1, 0), B(2, 0), SEL(0),
	R(0, TXB, 2), R(0x800, TXB, 2), W2(TX_WR, SOCKET, 0x401), DO(SEND, "f2 d259"), W2(TX_WR, SOCKET, 0x802), DO(SEND, ""), R2(TX_RD, SOCKET, 0x802),
	W(TXBUF, SOCKET, 17, ""), W2(TX_WR, SOCKET, 0xe01), DO(SEND, ""), W(TXBUF, SOCKET, 0, ""), R(0, TXB, 0), W(0, TXB, 5, ""), DO(SEND, "f0 d0")
};
static const PartStep f06[] = {	/* a frame comes, and is read */
	CABLE_IS(1), W(SIMR, COMMON, 1, ""), W(RXBUF, SOCKET, 16, ""), MODE(MACRAW), DO(OPEN, ""), IN(FRAME(MINE, 16, 0x70)), T(100, 100, "g0"),
	R2(RX_RSR, SOCKET, 18), R2(RX_WR, SOCKET, 18), R(S_IR, SOCKET, 4), HEAD(0, 0x18), B(0, 0), B(0, 18), B(0, 2), B(0, 1), SEL(0), R2(16, RXB, 0x7071),
	W2(RX_RD, SOCKET, 18), R2(RX_RSR, SOCKET, 18), DO(RECV, ""), R2(RX_RSR, SOCKET, 0), W(S_IR, SOCKET, 4, "g1"), DO(0x21, ""), T(50, 50, ""), DO(CLOSE, ""), IN(FRAME(MINE, 16, 0)),
	T(50, 100, ""), R(S_IR, SOCKET, 0)
};
static const PartStep f07[] = {	/* the filters */
	CABLE_IS(1), W(RXBUF, SOCKET, 16, ""), HEAD(SHAR, 4), B(2, 0), B(1, 0), B(2, 0), B(3, 0), B(4, 0), B(5, 0), SEL(0), MODE(MACRAW), DO(OPEN, ""), IN(FRAME(OTHER, 14, 0)),
	T(100, 100, ""), R2(RX_WR, SOCKET, 16), MODE(MACRAW | FILTER), IN(FRAME(OTHER, 14, 0)), IN(FRAME(MINE, 14, 0)), IN(FRAME(EVERYBODY, 14, 0)), IN(FRAME(GROUP, 14, 0)),
	T(100, 100, ""), R2(RX_WR, SOCKET, 64), MODE(MACRAW | NO_BROADCAST | NO_MULTICAST | NO_IPV6), IN(FRAME(EVERYBODY, 14, 0)), IN(FRAME(GROUP, 14, 0)),
	IN(FRAME(MINE, 14, 0) | IPV6), T(100, 100, ""), R2(RX_WR, SOCKET, 64), IN(FRAME(OTHER, 14, 0)), T(100, 100, ""), R2(RX_WR, SOCKET, 80)
};
static const PartStep f08[] = {	/* no room for the longest one: it waits in the cable */
	CABLE_IS(1), MODE(MACRAW), DO(OPEN, ""), IN(FRAME(MINE, 500, 1)), IN(FRAME(MINE, 60, 2)), IN(FRAME(MINE, 60, 3)), T(100, 100, ""), R2(RX_RSR, SOCKET, 564),
	T(100, 100, ""), W2(RX_RD, SOCKET, 502), DO(RECV, ""), R2(RX_RSR, SOCKET, 62), T(100, 100, ""), R2(RX_RSR, SOCKET, 124), W(RXBUF, SOCKET, 0, ""),
	IN(FRAME(MINE, 60, 3)), T(100, 100, ""), R2(RX_RSR, SOCKET, 124), R(0, RXB, 0)
};
static const PartStep f09[] = {	/* other modes and sockets: one note */
	DO(OPEN, "n1"), R(S_SR, SOCKET, 0), W(S_CR, 5, OPEN, ""), DO(SEND, ""), DO(RECV, ""), R(S_IR, SOCKET, 0), W(0, 6, 5, ""), R(0, 6, 0), R(0, 4, 0), W(0, 4, 1, "")
};
static const PartStep f10[] = {	/* no cable */
	T(0, -1, ""), R(PHYCFGR, COMMON, 0xb8), MODE(MACRAW), DO(OPEN, ""), W2(TX_WR, SOCKET, 14), DO(SEND, ""), R(S_IR, SOCKET, 0x10)
};
static const PartStep f11[] = {	/* each tick, with a slow clock */
	CABLE_IS(1), W(RXBUF, SOCKET, 4, ""), MODE(MACRAW), DO(OPEN, ""), IN(FRAME(MINE, 14, 0)), T(1, 1, ""), R2(RX_RSR, SOCKET, 16)
};
/* The pointers go over 0xffff. Filled in by main() */
static PartStep f12[800];

static size_t around(void)
{
	static const PartStep first[] = {
		CABLE_IS(1), W(RXBUF, SOCKET, 16, ""), MODE(MACRAW), DO(OPEN, ""), HEAD(0x7ff, 0x14), B(1, 0), B(2, 0), SEL(0), W2(TX_WR, SOCKET, 0xffff), DO(SEND, ""),
		W2(TX_WR, SOCKET, 1), DO(SEND, "f2 d259")
	};
	static const PartStep last[] = {R2(RX_WR, SOCKET, 44 * 1520 - 65536), R2(RX_RSR, SOCKET, 0)};
	size_t n = PART_COUNT(first);
	memcpy(f12, first, sizeof(first));
	for (uint32 i = 1; i <= 44U; i++) {
		const PartStep one[] = {
			IN(FRAME(MINE, 1518, i)), T(100, 100, ""), R2(RX_RSR, SOCKET, 1520), W2(RX_RD, SOCKET, i * 1520U & 0xffffU), DO(RECV, "")
		};
		size_t skip = i % 11U == 0U ? 0U : 7U;	/* the size is not always read */
		memcpy(f12 + n, one, 2U * sizeof(one[0]));
		memcpy(f12 + n + 2U, one + 2U + skip, (PART_COUNT(one) - 2U - skip) * sizeof(one[0]));
		n += PART_COUNT(one) - skip;
	}
	memcpy(f12 + n, last, sizeof(last));
	return n + PART_COUNT(last);
}

static const PartScript scripts[] = {
	PART_SCRIPT("F01", CABLE, f01), PART_SCRIPT("F02", CABLE, f02), PART_SCRIPT("F03", CABLE, f03), PART_SCRIPT("F04", CABLE, f04),
	PART_SCRIPT("F05", CABLE, f05), PART_SCRIPT("F06", CABLE, f06), PART_SCRIPT("F07", CABLE, f07), PART_SCRIPT("F08", CABLE, f08),
	PART_SCRIPT("F09", CABLE, f09), PART_SCRIPT("F10", NO_CABLE, f10), PART_SCRIPT("F11", SLOW, f11)
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->count == 1U)
AT(s02, f->count == 3U && f->left != 0U && (f->control >> 3) % 4U == RXB)
AT(s03, f->socket[0][S_SR] == OPENED && not_taken(f) != 0U && word(f->socket[0], RX_RD) != f->taken)
AT(s04, f->socket[0][S_SR] == OPENED && word(f->socket[0], TX_WR) != word(f->socket[0], TX_RD))
AT(s05, f->link.count != 0U && f->socket[0][S_SR] == OPENED)
AT(s06, !f->high)
AT(s07, f->noted)
AT(s08, (word(f->socket[0], TX_WR) ^ word(f->socket[0], TX_RD)) > 0xffU && f->count == 3U && f->control == 0xdU && f->at == TX_WR + 1)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}
};

static std_bool quiet(const void *context) { return ((const F *)context)->high; }
static std_bool any(const void *context) { (void)context; return TRUE; }
static std_bool cable(const void *context) { return ((const F *)context)->config != NO_CABLE; }
static const PartBad bad[] = {{"C01", "int_level", 0, quiet}, {"C02", "header_count", 4, any}, {"C03", "next_poll", UINT64_MAX, cable}};

static unsigned connections;
static void outside(void *context, const char *kind, const char *need)
{
	(void)context;
	connections += strcmp(kind, "Ethernet over TCP") == 0 && strcmp(need, "DEVICE_CONFIG_W5500_TCP_PORT") == 0;
}

/* What cannot be connected, and what is told before a save */
static void more(void)
{
	static const char *const ports[] = {"", "x", "0", "65536", "80 ", "80"};
	AthrillStateIo io = {.abi = ATHRILL_STATE_ABI, .struct_size = sizeof(io), .mode = ATHRILL_STATE_ASK, .outside = outside};
	sint32 result;
	for (size_t i = 0; i <= PART_COUNT(ports); i++) {
		World *w = create_world(CABLE, i < PART_COUNT(ports) ? ports[i] : NULL, i == PART_COUNT(ports), &result);
		if (result == 0) {
			part_fail("it connects");
		}
		close_world(w);
	}
	for (unsigned config = CABLE; config <= NO_CABLE; config++) {
		World *w = open_world(config, FALSE);
		connections = 0;
		model->state->ask(w->chip, &io);
		if (connections != (config == CABLE)) {
			part_fail("the cable is not told");
		}
		close_world(w);
	}
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 50, 100};
	PartScript all[PART_COUNT(scripts) + 1];
	memcpy(all, scripts, sizeof(scripts));
	all[PART_COUNT(scripts)] = (PartScript){"F12", CABLE, f12, around(), FALSE, FALSE};
	const PartCheck check = {
		.name = "w5500", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x, .due = due,
		.conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = all, .script_count = PART_COUNT(all),
		.moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .more = more
	};
	return part_check_main(&check, argc, argv);
}
