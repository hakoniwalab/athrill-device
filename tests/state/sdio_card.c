/* docs/design/state/sdio-card.md
 * SPDX-License-Identifier: MIT
 */
#include "sdio_card_formula.h"
#include "models.h"
#include "sdio_card.h"

#include <stdlib.h>

enum { TICK, RESET, COMMAND, GET, PUT, DONE, FRAME_IN, FRAME_OUT, ARRIVE };
enum { MOST = 9216, BULK_BYTES = 7960 };
enum { ALONE, CABLE, NAMED, CR4, CONFIG_COUNT };
static const struct { uint64 hz; std_bool cable; const char *ssid; const char *own; } configs[CONFIG_COUNT] = {
	{1000000, FALSE, NULL, NULL}, {1000000, TRUE, NULL, NULL}, {32768, FALSE, "my net", "\6\1\2\3\4\5"}, {1000000, FALSE, NULL, NULL}
};

/* What the driver sends. Each is a frame with one request or one Ethernet frame. */

typedef struct {
	uint32 channel, command, set, size, wants;	/* wants: bytes of an answer */
	uint32 id;
	struct { uint32 at, size; const char *b; } put[4];
} Message;
#define AT(at, text) {at, sizeof(text) - 1U, text}
#define SET(command, size, ...) {0, command, 1, size, 0, 0, {__VA_ARGS__}}
#define ASK(command, size, wants, ...) {0, command, 0, size, wants, 0, {__VA_ARGS__}}
#define NAME_SIZE(name) ((uint32)sizeof(name))
#define VALUE(name, value) SET(263, NAME_SIZE(name) + 4U, AT(0, name), AT(sizeof(name), value))
#define ASK_FOR(name, wants) ASK(262, 40, wants, AT(0, name), AT(sizeof(name), "\2\0\0\0\0\6"))
#define CLM(id, flags, size, bytes) {0, 263, 1, 20U + (size), 0, id, {AT(0, "clmload"), {8, 2, flags}, AT(10, "\2"), AT(12, bytes)}}
#define SCAN_BODY(sync, more) AT(0, "escan\0\1\0\0\0\1\0" sync), AT(50, "\377\377\377\377\377\377"), AT(62, more)
#define FIELD(type, frame) {2, 0, 0, frame, 0, 0, {AT(0, type), AT(4, "\377\377\377\377\377\377\2\0\0\0\0\3\10"), AT(30, "to the cable")}}

enum { LOAD_1, LOAD_2, LOAD_ALL, LOAD_BAD, LOAD_SHORT, LOAD_NOTHING, UP, DOWN, EVENTS, EVENTS_FEW, SCAN_6, SCAN_ALL, SCAN_NAMED, SCAN_STOP, SCAN_CANCEL, SCAN_BAD, SCAN_LONG,
	JOIN, JOIN_LONG, JOIN_OTHER, JOIN_SHORT, LEAVE, LEAVE_OTHER, SAFE, UNSAFE, IE, NO_IE, IE_BAD, ALLOW, FORBID, STATION, NET, ID, NET_NAME, RATE, SIGNAL_, ASSOC, ASSOC_REQ,
	ASSOC_RESP, WME, CHANNEL, GROUPS, GROUPS_BAD, GET_GROUPS, OWN, GET_OWN, GET_EVENTS, PREFER, GET_PREFER, COUNTRY, GET_COUNTRY, ALIGNED, GET_ALIGNED, TIME, GET_TIME, GET_WSEC,
	SET_ALL, GET_ALL_, BANDWIDTH, GET_BANDWIDTH, CLM_VERSION, VERSION_, CAP, CHANNELS, INFO, POWER_, REVISION, BANDS, ASSOC_LIST, DISABLED, NOTHING, NO_NAME, UNKNOWN, INFRA, ROAM_,
	GET_1, SMALL_ROOM, OTHER_INTERFACE, TOO_LONG, DATA, DATA_LONG, DATA_BAD, DATA_SHORT, EVENT_IN, CHANNEL_3, HEADER_ONLY, PASSIVE, BAND_, PROMISC_, BURST_, SLEEP_, ROAM_OFF,
	BEACON_, MPC_, TIME_P, TIME_U, GET_POWER, GET_TIME_U, GET_BAND, GET_PROMISC, GET_BURST, GET_SLEEP, GET_ROAM, GET_BEACON, GET_MPC, GET_AUTH, GET_WPA, GET_TIME_P, AUTH_2, WPA_4, BULK_FIRST, BULK, MESSAGES };
static const Message messages[MESSAGES] = {
	[LOAD_1] = CLM(1, "\2\20", 4, "\4\0\0\0\0\0\0\0data"), [LOAD_2] = CLM(2, "\4\20", 4, "\4\0\0\0\0\0\0\0data"),
	[LOAD_ALL] = CLM(7, "\6\20", 4, "\4\0\0\0\0\0\0\0data"), [LOAD_BAD] = CLM(1, "\2\20", 4, "\5\0\0\0\0\0\0\0data"),
	[LOAD_SHORT] = SET(263, 12, AT(0, "clmload")), [LOAD_NOTHING] = CLM(9, "\2\20", 0, "\0\0\0\0\0\0\0\0"),
	[UP] = SET(2, 4), [DOWN] = SET(3, 4), [EVENTS] = SET(263, 11 + 27, AT(0, "event_msgs"), AT(11, "\377\377\377\377\377\377\377\377\377\377\377\377\377\377\377\377\377\377\377\377\377")),
	[EVENTS_FEW] = SET(263, 11 + 3, AT(0, "event_msgs"), AT(11, "\11\10\1")),
	[SCAN_6] = SET(263, 14 + 68, SCAN_BODY("\7\1", "\62\0\0\0\24\0\0\0\0\0\0\0\1\0\0\0\6\20")), [SCAN_ALL] = SET(263, 14 + 64, SCAN_BODY("\1\2", "\377\377\377\377\24")),
	[SCAN_NAMED] = SET(263, 14 + 68 + 36, SCAN_BODY("\3\4", "\3\0\0\0\24\0\0\0\0\0\0\0\2\0\1\0\6\20\7\20"), AT(82, "\7\0\0\0athrill")),
	[SCAN_STOP] = SET(263, 14, AT(0, "escan\0\1\0\0\0\3\0\7\1")), [SCAN_CANCEL] = SET(50, 68, AT(60, "\1\0\0\0\377\377")),
	[SCAN_BAD] = SET(263, 14 + 68, SCAN_BODY("\7\1", "\62\0\0\0\24\0\0\0\0\0\0\0\1\0\0\0\6\21")), [SCAN_LONG] = SET(263, 14 + 64, SCAN_BODY("\1\2", "\0\0\1")),
	[JOIN] = SET(26, 36, AT(0, "\7\0\0\0athrill")),
	[JOIN_LONG] = SET(263, 5 + 70, AT(0, "join\0\7\0\0\0athrill"), AT(61, "\2\0\0\0\0\6\0\0\1\0\0\0\6\20")),
	[JOIN_OTHER] = SET(26, 36, AT(0, "\3\0\0\0abc")), [JOIN_SHORT] = SET(26, 40, AT(0, "\3\0\0\0abc")), [LEAVE] = SET(52, 10, AT(0, "\11")),
	[LEAVE_OTHER] = SET(52, 12, AT(4, "\2")), [SAFE] = VALUE("wsec", "\4\0\0\0"), [UNSAFE] = VALUE("wsec", "\0\0\0\0"),
	[IE] = SET(263, 10, AT(0, "wpaie\0\60\2ab")), [NO_IE] = SET(263, 6, AT(0, "wpaie")), [IE_BAD] = SET(263, 10, AT(0, "wpaie\0\60\3ab")),
	[ALLOW] = SET(121, 6, AT(0, "\2\0\0\0\0\6")), [FORBID] = SET(122, 6, AT(0, "\2\0\0\0\0\6")),
	[STATION] = ASK_FOR("sta_info", 220), [NET] = ASK(136, 0, 300), [ID] = ASK(23, 0, 6), [NET_NAME] = ASK(25, 0, 40), [RATE] = ASK(12, 0, 4), [SIGNAL_] = ASK(127, 0, 4),
	[ASSOC] = ASK_FOR("assoc_info", 60), [ASSOC_REQ] = ASK_FOR("assoc_req_ies", 60), [ASSOC_RESP] = ASK_FOR("assoc_resp_ies", 60), [WME] = ASK_FOR("wme_ac_sta", 60),
	[CHANNEL] = ASK_FOR("chanspec", 4), [GROUPS] = SET(263, 11 + 16, AT(0, "mcast_list\0\2\0\0\0\1\0\136\0\0\1\1\0\136\0\0\2")),
	[GROUPS_BAD] = SET(263, 11 + 16, AT(0, "mcast_list\0\3")), [GET_GROUPS] = ASK_FOR("mcast_list", 200), [OWN] = SET(263, 14 + 6, AT(0, "cur_etheraddr\0\2\0\0\0\0\7")),
	[GET_OWN] = ASK_FOR("cur_etheraddr", 6), [GET_EVENTS] = ASK_FOR("event_msgs", 27), [PREFER] = SET(263, 14, AT(0, "join_pref\0abcd")), [GET_PREFER] = ASK_FOR("join_pref", 20),
	[COUNTRY] = SET(263, 20, AT(0, "country\0JP\0\0\0\0\0\0JP")), [GET_COUNTRY] = ASK_FOR("country", 12), [ALIGNED] = VALUE("bus:txglomalign", "\0\1\0\0"),
	[GET_ALIGNED] = ASK_FOR("bus:txglomalign", 4), [TIME] = SET(185, 4, AT(0, "\11")), [GET_TIME] = ASK(185, 0, 4), [GET_WSEC] = ASK_FOR("wsec", 4),
	[SET_ALL] = VALUE("allmulti", "\1\0\0\0"), [GET_ALL_] = ASK_FOR("allmulti", 4), [BANDWIDTH] = SET(263, 15, AT(0, "bw_cap\0\2\0\0\0\1")), [GET_BANDWIDTH] = ASK_FOR("bw_cap", 4),
	[CLM_VERSION] = ASK_FOR("clmver", 40), [VERSION_] = ASK_FOR("ver", 40), [CAP] = ASK_FOR("cap", 40), [CHANNELS] = ASK_FOR("chanspecs", 60),
	[INFO] = ASK_FOR("per_chan_info", 4), [POWER_] = SET(86, 4, AT(0, "\2")), [REVISION] = ASK(98, 0, 68), [BANDS] = ASK(140, 0, 8), [ASSOC_LIST] = ASK(159, 4, 20, AT(0, "\1")),
	[DISABLED] = VALUE("bus:rxglom", "\0\0\0\0"), [NOTHING] = ASK_FOR("txbf", 4), [NO_NAME] = ASK(262, 4, 8, AT(0, "abcd")), [UNKNOWN] = VALUE("else", "\0\0\0\0"),
	[INFRA] = SET(20, 4, AT(0, "\1")), [ROAM_] = SET(55, 8), [GET_1] = ASK(1, 0, 4), [SMALL_ROOM] = ASK(1, 0, 3), [OTHER_INTERFACE] = {0, 1, 0, 0, 4, 0x10000, {{0}}},
	[TOO_LONG] = ASK(1, 0, 8177), [DATA] = FIELD("\40\0\0\0", 4 + 60), [DATA_LONG] = FIELD("\40\0\0\1", 8 + 1514), [DATA_BAD] = FIELD("\60\0\0\0", 4 + 60),
	[DATA_SHORT] = FIELD("\40\0\0\0", 4 + 13), [EVENT_IN] = {1, 0, 0, 20, 0, 0, {{0}}}, [CHANNEL_3] = {3, 0, 0, 20, 0, 0, {{0}}}, [HEADER_ONLY] = {4, 0, 0, 0, 0, 0, {{0}}},
	[PASSIVE] = SET(263, 14 + 64, AT(0, "escan\0\1\0\0\0\1\0\7\1"), AT(50, "\377\377\377\377\377\377\0\1")), [BAND_] = SET(205, 4, AT(0, "\2")), [PROMISC_] = SET(10, 4, AT(0, "\1")),
	[BURST_] = SET(219, 4, AT(0, "\1")), [SLEEP_] = VALUE("pm2_sleep_ret", "\3\0\0\0"), [ROAM_OFF] = VALUE("roam_off", "\1\0\0\0"), [BEACON_] = VALUE("bcn_timeout", "\3\0\0\0"),
	[MPC_] = VALUE("mpc", "\1\0\0\0"), [TIME_P] = SET(187, 4, AT(0, "\12")), [TIME_U] = SET(258, 4, AT(0, "\13")), [GET_POWER] = ASK(85, 0, 4), [GET_TIME_U] = ASK(258, 0, 4),
	[GET_BAND] = ASK(205, 0, 4), [GET_PROMISC] = ASK(10, 0, 4), [GET_BURST] = ASK(219, 0, 4), [GET_SLEEP] = ASK_FOR("pm2_sleep_ret", 4), [GET_ROAM] = ASK_FOR("roam_off", 4),
	[GET_BEACON] = ASK_FOR("bcn_timeout", 4), [GET_MPC] = ASK_FOR("mpc", 4), [GET_AUTH] = ASK_FOR("auth", 4), [GET_WPA] = ASK_FOR("wpa_auth", 4), [GET_TIME_P] = ASK(187, 0, 4),
	[AUTH_2] = VALUE("auth", "\2\0\0\0"), [WPA_4] = VALUE("wpa_auth", "\4\0\0\0"),
	[BULK_FIRST] = CLM(1, "\2\20", BULK_BYTES, "\30\37"), [BULK] = CLM(1, "\0\20", BULK_BYTES, "\30\37")
};

static uint32 write_message(uint32 id, uint8 sequence, uint32 number, uint8 *b)
{
	const Message *m = &messages[id % MESSAGES];
	uint32 header = m->channel == 0U ? 28U : 12U, size = header + m->size;
	memset(b, 0, size);
	put(b, 0, 2, size);
	put(b, 2, 2, ~size);
	b[4] = sequence;
	b[5] = (uint8)(m->channel == 4U ? 0U : m->channel);
	b[7] = 12;
	if (m->channel == 0U) {
		put(b, 12, 4, m->command);
		put(b, 16, 4, m->set ? m->size : m->wants);
		put(b, 20, 4, m->set * 2U | (m->id > 0xffffU ? 0x1000U : (number ? number : m->id) << 16) | 1U);
	}
	for (int i = 0; i < 4; i++) {
		if (m->put[i].size) {
			memcpy(b + header + m->put[i].at, m->put[i].b, m->put[i].size);
		}
	}
	return size;
}

/* Frames from the cable */
enum { BROADCAST, MINE, GROUP, NOT_MINE, TINY, LARGE, ANY_GROUP, KINDS };
static uint32 write_frame(uint32 kind, uint8 *b)
{
	static const char *const to[KINDS] = {"\377\377\377\377\377\377", "\2\0\0\0\0\3", "\1\0\136\0\0\2", "\2\0\0\0\0\7", "\377\377\377\377\377\377", "\2\0\0\0\0\3", "\1\0\136\0\0\11"};
	uint32 size = kind == TINY ? 13U : kind == LARGE ? 1514U : 60U + kind;
	for (uint32 i = 0; i < size; i++) {
		b[i] = (uint8)(i * 7U + kind);
	}
	memcpy(b, to[kind], 6);
	return size;
}

/* What is around the card, the same for the code and for F */
typedef struct {
	uint32 waiting[8];
	uint32 count;
	std_bool level;
} Around;

static uint32 receive(Around *w, uint8 *frame)
{
	if (w->count == 0U) {
		return 0;
	}
	uint32 kind = w->waiting[0];
	memmove(w->waiting, w->waiting + 1, --w->count * sizeof(w->waiting[0]));
	return write_frame(kind, frame);
}

static uint32 sum_of(const uint8 *b, uint32 size)
{
	uint32 sum = 0;
	for (uint32 i = 0; i < size; i++) {
		sum = (sum * 31U + b[i]) % 1000003U;
	}
	return sum;
}

static void send(const uint8 *frame, uint32 size)
{
	part_output('n', size);
	part_output('=', sum_of(frame, size));
}

static void level(Around *w, std_bool on)
{
	if (!w->level != !on) {
		w->level = on;
		part_output('i', on);
	}
}

/* F's world is a member after F */
typedef struct { F f; Around around; } Formula;
static uint32 cable_receive(void *world, uint8 *frame) { return receive(world, frame); }
static void cable_send(void *world, const uint8 *frame, uint32 size) { (void)world; send(frame, size); }
static void tell_line(void *world, std_bool on) { level(world, on); }

/* The events, for both */
#define CMD53(fn, at, size, more) (53U | (uint64)((uint32)(fn) << 28 | (uint32)(more) | (uint32)(at) << 9 | (uint32)(size)) << 32)
enum { WRITES = 1U << 31, BLOCKS = 1U << 27, ON = 1U << 26, BACK = 1U << 27 };

static uint64 moves(const AthrillSdCardOps *ops, void *card, uint8 *to, const uint8 *from, uint32 size)
{
	uint8 b[MOST] = {0};
	AthrillSdResponse reply;
	uint32 blocks = size > 512U ? (size + 511U) / 512U : 0U;
	uint64 what = CMD53(2, 0, blocks ? blocks : size & 511U, (from ? WRITES : 0U) | (blocks ? BLOCKS : 0U)) >> 32;
	size = blocks ? blocks * 512U : size;
	if (from) {
		memcpy(b, from, size);
	}
	if (ops->command(card, 53, (uint32)what, &reply) != 0 || reply.words[0]) {
		return reply.words[0];
	}
	sint32 result = to ? ops->read(card, b, size) : ops->write(card, b, size);
	if (to) {
		part_output('=', sum_of(b, size));
	}
	return (uint64)(result != 0) << 32 | (uint64)(ops->transfer_done(card) != 0) << 33;
}

static uint64 does(const AthrillSdCardOps *ops, void *card, const PartEvent *e)
{
	uint8 b[MOST] = {0};
	uint32 size = (uint32)e->a;
	if (e->op == COMMAND) {
		AthrillSdResponse reply;
		if (ops->command(card, (uint32)e->a, (uint32)(e->a >> 32), &reply) != 0) {
			return UINT64_MAX;
		}
		return reply.kind == ATHRILL_SD_RESPONSE_NONE ? 0U : reply.words[0] | (uint64)reply.data << 32 | (uint64)(reply.has_index == FALSE) << 34;
	}
	if (e->op == DONE) {
		return (uint64)(int64_t)ops->transfer_done(card);
	}
	if (e->op == GET) {
		sint32 result = ops->read(card, b, size);
		part_output('=', result == 0 ? sum_of(b, size) : 0U);
		return (uint64)(int64_t)result;
	}
	if (e->op == PUT) {
		for (uint32 i = 0; i < size; i++) {
			b[i] = (uint8)(e->b >> 8U * (i % 8U));
		}
		return (uint64)(int64_t)ops->write(card, b, size);
	}
	if (e->op == FRAME_OUT) {
		return moves(ops, card, b, NULL, size);
	}
	uint32 all_ = write_message(size, (uint8)e->b, (uint32)(e->b >> 32), b), skip = (uint32)(e->b >> 8) & 0xfffU, count = (uint32)(e->b >> 20) & 0xfffU;
	if (skip >= all_) {
		skip = 0;
	}
	if (count == 0U || count > all_ - skip) {
		count = all_ - skip;
	}
	return moves(ops, card, NULL, b + skip, count);
}

/* The model */

static const AthrillDeviceModelOps *const model = &athrill_device_sdio_card_model;

typedef struct {
	Around around;	/* first */
	unsigned config;
	void *card;
	uint64 clock;
	const AthrillSdCardOps *ops;
	AthrillDeviceNode node;
} World;

struct EthernetLink { int none; };
static struct EthernetLink the_link;
static World *whose;	/* the cable has no context */
EthernetLink *ethernet_link_open(uint32 port) { (void)port; return &the_link; }
void ethernet_link_close(EthernetLink *link) { (void)link; }
std_bool ethernet_link_is_up(EthernetLink *link) { (void)link; part_touch(); return TRUE; }
uint32 ethernet_link_receive(EthernetLink *link, uint8 *frame) { (void)link; part_touch(); return receive(&whose->around, frame); }
void ethernet_link_send(EthernetLink *link, const uint8 *frame, uint32 size) { (void)link; part_touch(); send(frame, size); }

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	unsigned config = ((World *)context)->config;
	if (config == CR4 && strcmp(name, "athrill,chip") == 0) {
		static const uint8 cell[] = {0, 0, 0xa9U, 0xbfU};
		*data = cell;
		*size = sizeof(cell);
		return 0;
	}
	*data = strcmp(name, "athrill,ssid") == 0 ? configs[config].ssid : strcmp(name, "local-mac-address") == 0 ? configs[config].own : NULL;
	*size = name[0] == 'l' ? 6U : 7U;
	return *data == NULL ? -1 : 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	const void *data;
	uint32 size;
	if (index || get_property(context, name, &data, &size) || size != 4U) {
		return -1;
	}
	const uint8 *b = data;
	*value = (uint32)b[0] << 24 | (uint32)b[1] << 16 | (uint32)b[2] << 8 | b[3];
	return 0;
}

static uint64 frequency(void *context) { return configs[((World *)context)->config].hz; }

static sint32 host_value(void *context, const char *key, const char **value)
{
	*value = "4000";
	return configs[((World *)context)->config].cable && strcmp(key, "DEVICE_CONFIG_WIFI_TCP_PORT") == 0 ? 0 : -1;
}

static sint32 provide(void *context, const void *ops, void *card)
{
	((World *)context)->ops = ops;
	return card == ((World *)context)->card ? 0 : -1;
}

static void request_tick(void *context) { (void)context; part_wake(); }
static void on_line(void *context, std_bool on) { part_touch(); level(&((World *)context)->around, on); }

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_property = get_property, .get_u32 = get_u32 };
	static const AthrillDeviceTargetOps target = { .struct_size = sizeof(target), .time_frequency_hz = frequency, .host_value = host_value };
	static const AthrillDeviceResourceOps resources = { .struct_size = sizeof(resources), .sd_card_provide = provide, .request_tick = request_tick };
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->node = (AthrillDeviceNode){ .path = "/card", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->card) != 0 || model->connect(w->card, &connect) != 0) {
		part_fail("cannot create the card");
	}
	sdio_card_irq(w->card, on_line, w);
	if (model->reset(w->card) != 0) {
		part_fail("cannot reset the card");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->card);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->card; }
static void carry(void *from, void *to) { ((World *)to)->around = ((World *)from)->around; }

static uint64 arrives(Around *w, uint32 kind)
{
	if (w->count < PART_COUNT(w->waiting)) {
		w->waiting[w->count++] = kind % KINDS;
	}
	return 0;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceTickResult result = {0};
	w->clock = clock;
	whose = w;
	switch (e->op) {
	case TICK:
		if (model->tick(w->card, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_DEADLINE) {
			part_fail("a wrong tick");
		}
		return result.next_event_interval;
	case RESET: return (uint64)(int64_t)model->reset(w->card);
	case ARRIVE: return arrives(&w->around, (uint32)e->a);
	default: return does(w->ops, w->card, e);
	}
}

/* A restore ends the connection of a card with a cable */
static void restored(void *f, void *unbroken)
{
	cut(f);
	model->state->loaded(((World *)unbroken)->card);
}

/* F */

static void start(void *context, unsigned config)
{
	F *f = context;
	f->ssid = (const uint8 *)(configs[config].ssid ? configs[config].ssid : "athrill");
	f->ssid_size = (uint32)strlen((const char *)f->ssid);
	memcpy(f->own, configs[config].own ? configs[config].own : "\2\0\0\0\0\3", 6);
	f->cr4 = config == CR4;
	f->hz = configs[config].hz;
	f->cable = configs[config].cable;
	f->world = &((Formula *)context)->around;
	reset(f);
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	static const AthrillSdCardOps ops = {f_command, f_read, f_write, f_done};
	F *f = context;
	(void)known;
	f->clock = clock;
	f->world = &((Formula *)context)->around;
	switch (e->op) {
	case TICK: return tick(f);
	case RESET: reset(f); return 0;
	case ARRIVE: return arrives(f->world, (uint32)e->a);
	default: return does(&ops, f, e);
	}
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 at = f->cable && f->count < 3U ? f->look : f->scan.on && f->scan.begun && !f->scan.stop && f->count < 3U && !f->tells ?
		f->scan.start + clocks(f, f->scan.hit ? f->scan.hit : f->scan.end) : PART_NO_CLOCK;
	return at < f->clock ? f->clock : at;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 count = part_value(saved, "count"), at = part_value(saved, "position"), image = part_value(saved, "boot.image_size"), vars = part_value(saved, "boot.variables");
	uint64 mine = part_value(saved, "tx_sequence"), limit = part_value(saved, "tx_limit");
	(void)clock;
	PART_CHECK(at == 0U || (count != 0U && at < part_value(saved, "length[0]")), "C01");
	PART_CHECK(!(part_value(saved, "cccr[1]") & 4U) || (part_value(saved, "cccr[0]") & 4U), "C02");
	PART_CHECK(vars == 0U || image < vars, "C03");
	PART_CHECK(!part_value(saved, "boot.ready") || (!(part_value(saved, "reset[2]") & 1U) &&
		(!f->cr4 || !(part_value(saved, "io[2]") & 0x20U))), "C04");
	PART_CHECK(((limit - mine) & 255U) <= FRAMES, "C05");
	PART_CHECK(!part_value(saved, "joined") || part_value(saved, "up"), "C06");
	PART_CHECK(f->cable || part_value(saved, "next_check") == 0U, "C07");
	PART_CHECK(part_value(saved, "multicast_size") <= 196U, "C08");
}

/* The driver's work until it can send frames, in short: function 1, an image of 4 bytes with 8 bytes of variables, function 2 */
#define C(index, arg, result) {0, {COMMAND, (uint64)(index) | (uint64)(uint32)(arg) << 32, 0}, result, ""}
#define CI(index, arg, result, outputs) {0, {COMMAND, (uint64)(index) | (uint64)(uint32)(arg) << 32, 0}, result, outputs}
#define WB(fn, at, v) C(52, WRITES | (uint32)(fn) << 28 | (uint32)(at) << 9 | (v), v)
#define RB(fn, at, v) C(52, (uint32)(fn) << 28 | (uint32)(at) << 9, v)
#define BADB(more, fn, at, v) C(52, (more) | (uint32)(fn) << 28 | (uint32)(at) << 9, v)
#define P(size, v) {0, {PUT, size, v}, 0, NULL}
#define G(size, sum) {0, {GET, size, 0}, 0, sum}
#define FINISH {0, {DONE, 0, 0}, 0, ""}
#define M(id, seq) {0, {FRAME_IN, id, seq}, 0, NULL}
#define MB(id, seq, result) {0, {FRAME_IN, id, seq}, result, NULL}
#define PART_OF(id, seq, skip, count) {0, {FRAME_IN, id, (seq) | (skip) << 8 | (count) << 20}, 0, NULL}
#define GOT(size, sum) {0, {FRAME_OUT, size, 0}, 0, sum}
#define GETS(size) {0, {FRAME_OUT, size, 0}, 0, NULL}
#define T(wait, next, outputs) {wait, {TICK, 0, 0}, next, outputs}
#define CAME(kind) {0, {ARRIVE, kind, 0}, 0, ""}
#define DO_RESET {0, {RESET, 0, 0}, 0, NULL}
#define WINDOW_AT(at) WB(1, 0x1000a, (at) >> 8 & 0x80), WB(1, 0x1000b, (at) >> 16 & 255), WB(1, 0x1000c, (at) >> 24)
#define TO_CHIP(at, size, v) C(53, WRITES | 1U << 28 | ON | (uint32)(at) << 9 | (size), 0x200000000), P(size, v), FINISH
#define SELECT C(7, 0x10000, 0x900), WB(0, 2, 2)
#define BOOTS \
	SELECT, WINDOW_AT(0x18100000), WB(1, 0x2800, 1), WINDOW_AT(0), TO_CHIP(0, 4, 0x12345678), WINDOW_AT(0x78000), TO_CHIP(0x7ff8, 8, 0xfffe000100007856), \
	WINDOW_AT(0x18100000), WB(1, 0x2800, 0), WB(0, 0x10, 32), WB(0, 0x211, 2), WB(0, 4, 5), WINDOW_AT(0x18000000), WB(1, 0x1024, 0xc0), WB(0, 2, 6)
#define CONNECTS M(LOAD_ALL, 0), GETS(512), M(UP, 1), GETS(512), M(EVENTS, 2), GETS(512)

static const PartStep f01[] = {	/* identification, the common registers, wrong accesses */
	C(5, 0, 0x420ff8000), C(5, 0x300000, 0x4a0ff8000), C(3, 0, 0x10500), BADB(0, 0, 0, WRONG), C(7, 0x20000, -1), C(9, 0, -1), C(7, 0x10000, 0x900), RB(0, 0, 0x22),
	RB(0, 1, 2), RB(0, 9, 0), RB(0, 10, 0x10), RB(0, 0x1000, 0x20), RB(0, 0x1009, 32), RB(0, 0x1020, 255), RB(0, 0x1106, 0x22), RB(0, 0x1114, 64), RB(0, 0x1215, 2),
	RB(0, 0x1124, 100), RB(0, 0x1140, 255), RB(0, 0x50, 0), RB(0, 0xf1, 0), WB(0, 0xf1, 5), RB(0, 0xf1, 5), BADB(WRITES, 0, 0x1000, WRONG), BADB(WRITES, 0, 9, WRONG),
	BADB(WRITES, 0, 0x50, RANGE), BADB(0, 0, 0x3000, RANGE), BADB(0, 3, 0, NO_FUNCTION), BADB(0, 1, 0, WRONG), BADB(WRITES, 0, 1, WRONG), WB(0, 7, 2),
	BADB(WRITES | 1U, 0, 7, WRONG), RB(0, 7, 2), C(52, WRITES | BACK | 0x13U << 9 | 0xff, 3), RB(0, 0x13, 3), WB(0, 0x10, 32), WB(0, 0x110, 64), BADB(WRITES | 65U, 0, 0x110, RANGE),
	RB(0, 0x110, 64), WB(0, 2, 6), RB(0, 2, 6), RB(0, 3, 2), BADB(WRITES | 3U, 0, 6, NO_FUNCTION), WB(0, 6, 8), BADB(0, 0, 0, WRONG), C(7, 0x10000, 0x900), RB(0, 2, 0),
	RB(0, 0xf1, 0), DO_RESET, C(0, 0, 0)
};
static const PartStep f02[] = {	/* transfers of bytes and blocks */
	C(53, 0x10000001, WRONG), SELECT, C(53, 0x30000001, NO_FUNCTION), C(53, 0x10000000 | BLOCKS | 1, RANGE), C(53, 0x10000000 | ON | 0x1ffffU << 9 | 2, RANGE),
	C(53, 0x10000000 | ON | 0xffffU << 9 | 2, RANGE), C(53, 0x20000001, WRONG), {0, {DONE, 0, 0}, -1, ""}, C(53, WRITES | ON | 0x110U << 9 | 2, 0x200000000),
	{0, {GET, 2, 0}, -1, "=0"}, {0, {PUT, 3, 0}, -1, ""}, P(2, 0x0020), {0, {PUT, 2, 0}, -1, ""}, FINISH, RB(0, 0x110, 32),
	C(53, WRITES | 0x10000000 | ON | BLOCKS | 0x100U << 9 | 2, 0x200000000), P(64, 0x0807060504030201), FINISH, C(53, 0x10000000 | ON | 0x102U << 9 | 3, 0x100000000), G(3, "=3012"),
	C(53, 0x10000000 | 0x102U << 9 | 3, 0x100000000), G(3, "=2979"), FINISH, C(53, 0x10000000, 0x100000000), G(512, "=0"), C(53, 0x04001203, 0x100000000), G(3, "=496"),
	C(53, 0x10000000 | 0x15000U << 9 | 2, 0x100000000), {0, {GET, 2, 0}, -1, "=0"}, C(53, 3, 0x100000000), WB(0, 6, 0), {0, {GET, 3, 0}, -1, "=0"},
	C(53, WRITES | 6U << 9 | 4, 0x200000000), P(4, 0), FINISH
};
static const PartStep f03[] = {	/* the registers of the chip */
	SELECT, WINDOW_AT(0x18000000), RB(1, 0, 0xa6), RB(1, 7, 0x10), RB(1, 0xac, 0), RB(1, 0xfe, 1), RB(1, 0x604, 17), WB(1, 0x509, 7), RB(1, 0x509, 7), WB(1, 0x600, 8),
	RB(1, 0x600, 8), BADB(0, 1, 0x700, RANGE), BADB(WRITES, 1, 0, RANGE), WINDOW_AT(0x18010000), RB(1, 1, 0), RB(1, 0x14, 1), RB(1, 0x18, 5), RB(1, 0x1d, 0x10), RB(1, 0x50, 15),
	WINDOW_AT(0x18000000), RB(1, 0x3000, 128), RB(1, 0x3040, 7), WB(1, 0x3010, 2), RB(1, 0x3010, 2), BADB(WRITES | 8, 1, 0x3010, RANGE), BADB(WRITES | 1, 1, 0x3011, RANGE), WB(1, 0x3011, 0),
	RB(1, 0x3011, 0), WB(1, 0x3046, 5), RB(1, 0x3046, 5), WB(1, 0x3010, 0), RB(1, 0x3046, 0), BADB(0, 1, 0x3060, RANGE), WINDOW_AT(0x18100000), RB(1, 0x2408, 1), WB(1, 0x2409, 3), RB(1, 0x2409, 3),
	RB(1, 0x2804, 0), BADB(WRITES, 1, 0x2804, RANGE), BADB(0, 1, 0x2900, RANGE), WINDOW_AT(0x18000000), WB(1, 0x1048, 4), RB(1, 0x1048, 4), RB(1, 0x104c, 0), WB(1, 0x1025, 3), RB(1, 0x1025, 3),
	RB(1, 0x1020, 0), RB(1, 0x1040, 0), BADB(0, 1, 0x1060, RANGE), WB(1, 0x1000e, 0x21), RB(1, 0x1000e, 0x61), WB(1, 0x1000e, 2), RB(1, 0x1000e, 0xc2), WB(1, 0x1001f, 1), RB(1, 0x1001f, 3),
	WB(1, 0x1000f, 9), RB(1, 0x1000f, 9), WB(1, 0x10009, 10), RB(1, 0x10009, 10), WB(1, 0x10008, 11), RB(1, 0x10008, 11), WB(1, 0x1001e, 12), RB(1, 0x1001e, 12), RB(1, 0x1000c, 0x18),
	BADB(0, 1, 0x10020, RANGE), RB(1, 0x1000d, 0), RB(1, 0x1001b, 0), BADB(WRITES, 1, 0x10019, WRONG)
};
static const PartStep f04[] = {	/* the image: one that is wrong, one with holes, one that starts */
	SELECT, WINDOW_AT(0x18100000), WB(1, 0x2800, 1), WINDOW_AT(0), TO_CHIP(0, 3, 0), WINDOW_AT(0x18100000), WB(1, 0x2800, 0), WB(1, 0x2800, 1), WINDOW_AT(0), TO_CHIP(0, 4, 0),
	WB(1, 2, 0), WB(1, 0x100, 0), WINDOW_AT(0x18100000), WB(1, 0x2800, 0), WB(0, 2, 6), RB(0, 3, 2), DO_RESET, BOOTS, RB(0, 3, 6), RB(0, 5, 2),
	WINDOW_AT(0x18000000), RB(1, 0x1020, 0x80), RB(1, 0x104c, 8), WB(1, 0x1040, 2), RB(1, 0x1020, 0), WINDOW_AT(0), RB(1, 4, 3), RB(1, 0, 0x78), WINDOW_AT(0x18100000), WB(1, 0x2800, 1),
	RB(0, 3, 6), WB(0, 2, 6), RB(0, 3, 2)
};
static const PartStep f05[] = {	/* frames in pieces, together, and wrong ones */
	BOOTS, GETS(64), PART_OF(GET_1, 0, 0, 3), RB(1, 0x10019, 3), PART_OF(GET_1, 0, 3, 5), RB(1, 0x10019, 8), PART_OF(GET_1, 0, 8, 0), RB(1, 0x1001b, 0), GETS(20), RB(1, 0x1001b, 12),
	WB(1, 0x1000d, 1), RB(1, 0x1001b, 0), PART_OF(GET_1, 1, 0, 9), WB(1, 0x1000d, 2), RB(1, 0x10019, 0), M(GET_1, 1), MB(GET_1, 1, 0x300000000), MB(CHANNEL_3, 2, 0x300000000),
	MB(EVENT_IN, 2, 0x300000000), GETS(32), GETS(64), M(OTHER_INTERFACE, 3), M(TOO_LONG, 4), M(SMALL_ROOM, 5), MB(HEADER_ONLY, 6, 0x300000000), M(GET_1, 7), MB(GET_1, 8, 0x300000000), GETS(512),
	C(53, WRITES | 2U << 28 | 8, 0x200000000), {0, {PUT, 8, 0}, -1, ""}, GETS(40), WB(0, 6, 2), GETS(512), GETS(512)
};
static const PartStep f06[] = {	/* a scan: found after 50 ms, over after 50 ms, one that is stopped */
	BOOTS, M(SCAN_6, 0), GETS(512), M(LOAD_ALL, 1), GETS(512), M(UP, 2), GETS(512), M(EVENTS, 3), GETS(512), M(SCAN_6, 4), GETS(512), T(0, 50000, NULL), M(SCAN_6, 5), GETS(512),
	T(20000, 30000, ""), T(29999, 1, ""), T(1, -1, NULL), GETS(512), GETS(512), M(SCAN_ALL, 6), GETS(512), T(0, 240000, NULL), M(SCAN_STOP, 7), M(SCAN_CANCEL, 8), GETS(512),
	T(1, -1, NULL), GETS(512), GETS(512), M(SCAN_NAMED, 9), GETS(512), T(0, 3000, NULL), T(3000, 3000, NULL), T(3000, -1, NULL), GETS(512), GETS(512), GETS(512), M(SCAN_BAD, 10),
	M(SCAN_LONG, 11), GETS(512), GETS(512), M(PASSIVE, 12), T(5, 660000, NULL), GETS(512), M(SCAN_STOP, 13), GETS(512), T(1, -1, NULL), GETS(512), M(SCAN_ALL, 14), M(SCAN_CANCEL, 15), GETS(512), GETS(512), T(1, -1, NULL)
};
static const PartStep f07[] = {	/* a connection, what the driver asks about it, its end */
	BOOTS, M(JOIN, 0), GETS(512), M(LOAD_ALL, 1), M(UP, 2), M(EVENTS, 3), GETS(512), GETS(512), GETS(512), M(JOIN_OTHER, 4), GETS(512), T(1, -1, NULL), GETS(512), M(SAFE, 5), GETS(512),
	M(JOIN, 6), GETS(512), T(1, -1, NULL), GETS(512), GETS(512), M(UNSAFE, 7), GETS(512), M(IE, 8), GETS(512), M(JOIN, 9), M(JOIN, 10), GETS(512), GETS(512), T(1, -1, NULL),
	GETS(512), GETS(512), M(NO_IE, 11), GETS(512), M(IE_BAD, 12), GETS(512), M(JOIN_SHORT, 13), GETS(512), M(ID, 14), GETS(512), M(JOIN_LONG, 15), T(1, -1, NULL), GETS(512),
	GETS(512), GETS(512), GETS(512), T(1, -1, NULL), GETS(512), GETS(512), M(JOIN, 16), GETS(512), M(DATA, 17), GETS(512), M(DATA_LONG, 18), GETS(512), M(DATA_BAD, 19),
	M(DATA_SHORT, 20), GETS(512), M(FORBID, 21), GETS(512), M(STATION, 22), GOT(512, "=970981"), M(ALLOW, 23), GETS(512), M(STATION, 24), GOT(512, "=696048"), M(NET, 25), GOT(512, "=484379"), M(ID, 26),
	GOT(512, "=343074"), M(NET_NAME, 27), GOT(512, "=158226"), M(RATE, 28), GOT(512, "=354477"), M(SIGNAL_, 29), GOT(512, "=592396"), M(ASSOC, 30), GOT(512, "=855052"), M(ASSOC_REQ, 31), GOT(512, "=452243"),
	M(ASSOC_RESP, 32), GOT(512, "=907628"), M(WME, 33), GOT(512, "=541798"), M(CHANNEL, 34), GOT(512, "=757900"), M(ASSOC_LIST, 35), GOT(512, "=935653"), M(LEAVE_OTHER, 36), GETS(512), M(LEAVE, 37),
	GETS(512), T(1, -1, NULL), GETS(512), GETS(512), M(STATION, 38), GETS(512), M(ASSOC, 39), GETS(512), M(CHANNEL, 40), GETS(512), M(ASSOC_LIST, 41), GETS(512), M(JOIN, 42),
	GETS(512), M(DOWN, 43), GETS(512), T(1, -1, NULL), GETS(512), GETS(512)
};
#define KEPT(set, get, at) M(set, at), GETS(512), M(get, (at) + 1), GETS(512)
static const PartStep f08[] = {	/* the settings, and what does not change */
	BOOTS, KEPT(GROUPS, GET_GROUPS, 0), KEPT(GROUPS_BAD, GET_GROUPS, 2), KEPT(OWN, GET_OWN, 4), KEPT(EVENTS_FEW, GET_EVENTS, 6), KEPT(PREFER, GET_PREFER, 8), KEPT(COUNTRY, GET_COUNTRY, 10),
	KEPT(ALIGNED, GET_ALIGNED, 12), KEPT(TIME, GET_TIME, 14), KEPT(SAFE, GET_WSEC, 16), KEPT(SET_ALL, GET_ALL_, 18), KEPT(BANDWIDTH, GET_BANDWIDTH, 20), KEPT(DISABLED, NOTHING, 22),
	KEPT(NO_NAME, UNKNOWN, 24), KEPT(INFRA, ROAM_, 26), KEPT(REVISION, BANDS, 28), KEPT(VERSION_, CAP, 30), KEPT(CHANNELS, INFO, 32), KEPT(POWER_, GET_POWER, 34), KEPT(BAND_, GET_BAND, 36),
	KEPT(PROMISC_, GET_PROMISC, 38), KEPT(BURST_, GET_BURST, 40), KEPT(SLEEP_, GET_SLEEP, 42), KEPT(ROAM_OFF, GET_ROAM, 44), KEPT(BEACON_, GET_BEACON, 46), KEPT(MPC_, GET_MPC, 48),
	KEPT(TIME_P, GET_TIME_P, 50), KEPT(TIME_U, GET_TIME_U, 52), M(CLM_VERSION, 54), GETS(512), KEPT(LOAD_1, CLM_VERSION, 55), KEPT(LOAD_2, CLM_VERSION, 57), KEPT(LOAD_1, LOAD_1, 59),
	KEPT(LOAD_2, UP, 61), KEPT(LOAD_1, LOAD_BAD, 63), KEPT(LOAD_SHORT, LOAD_NOTHING, 65), DO_RESET, RB(0, 6, 0)
};
#define OPEN BOOTS, CONNECTS, M(JOIN, 3), GETS(512), T(1, -1, NULL), GETS(512), GETS(512), GETS(512), T(1, 100, NULL), GETS(512)
static const PartStep f09[] = {	/* the cable: frames that come and go */
	OPEN, CAME(BROADCAST), CAME(MINE), CAME(GROUP), CAME(NOT_MINE), CAME(TINY), T(100, 100, NULL), GOT(512, "=850935"), GETS(512), M(GROUPS, 4), GETS(512), CAME(GROUP), CAME(ANY_GROUP),
	T(100, 100, NULL), GOT(512, "=976913"), M(SET_ALL, 5), GETS(512), CAME(ANY_GROUP), CAME(LARGE), CAME(MINE), CAME(MINE), T(100, 100, NULL), T(500, -1, ""), M(DATA, 6), GETS(100),
	M(DATA_LONG, 7), GETS(512), GETS(1024), GETS(1536), T(0, 100, NULL), M(LEAVE, 8), GETS(512), GETS(512), T(0, 100, NULL), CAME(MINE), T(100, 100, NULL), M(DATA, 9), M(DATA, 10), GETS(20)
};
static const PartStep f10[] = {	/* a restore cuts it: the driver hears of it, and connects again */
	OPEN, CAME(BROADCAST), CAME(MINE), T(100, 100, NULL), GETS(20), T(1, 99, NULL), GETS(512), GETS(512), GETS(512), M(JOIN, 4), GETS(512), T(1, 98, NULL), GETS(512)
};
static const PartStep f16[] = {	/* the list of groups is written without a connection, and used in the next one */
	OPEN, M(LEAVE, 4), GETS(512), T(1, 100, NULL), GETS(512), GETS(512), M(GROUPS, 5), GETS(512), M(JOIN, 6), GETS(512), T(1, -1, NULL), GETS(512), GETS(512), GETS(512), T(1, 100, NULL), GETS(512),
	CAME(ANY_GROUP), CAME(GROUP), T(100, 100, NULL), GOT(512, "=390777")
};
static const PartStep f11[] = {	/* bytes of functions while a transfer is under way, and what ends it */
	BOOTS, M(GET_1, 0), C(53, 2U << 28 | 10, 0x100000000), {0, {GET, 10, 0}, 0, NULL}, RB(1, 0x1001b, 22), C(53, 0x04000004, 0x100000000), DO_RESET, {0, {DONE, 0, 0}, -1, ""}
};
#define BANK(n) WB(1, 0x3010, n), WB(1, 0x3044, 0x40 + (n))
#define BANK_HAS(n) WB(1, 0x3010, n), RB(1, 0x3044, 0x40 + (n))
#define CORE(n) WB(1, 0x409 + (n) * 0x1000, 0x50 + (n)), WB(1, 0x801 + (n) * 0x1000, 0x60 + (n))
#define CORE_HAS(n) RB(1, 0x409 + (n) * 0x1000, 0x50 + (n)), RB(1, 0x801 + (n) * 0x1000, 0x60 + (n))
static const PartStep f12[] = {	/* all banks and cores, and an image that is written twice */
	SELECT, WINDOW_AT(0x18000000), BANK(0), BANK(1), BANK(2), BANK(3), BANK(4), BANK(5), BANK(6), BANK(7), BANK_HAS(0), BANK_HAS(1), BANK_HAS(2), BANK_HAS(3), BANK_HAS(4), BANK_HAS(5),
	BANK_HAS(6), BANK_HAS(7), WINDOW_AT(0x18100000), CORE(0), CORE(1), CORE(2), CORE(3), CORE(4), CORE_HAS(0), CORE_HAS(1), CORE_HAS(2), CORE_HAS(3), CORE_HAS(4), WB(1, 0x2800, 1),
	WINDOW_AT(0), TO_CHIP(0, 4, 0x12345678), WB(1, 1, 5), WINDOW_AT(0x78000), TO_CHIP(0x7ff8, 8, 0xfffe000100007856), WINDOW_AT(0x18100000), WB(1, 0x2800, 0), WB(0, 2, 6), RB(0, 3, 2)
};
static const PartStep f13[] = {	/* two more settings, and events that the driver did not ask for */
	BOOTS, KEPT(AUTH_2, GET_AUTH, 0), KEPT(WPA_4, GET_WPA, 2), M(LOAD_ALL, 4), GETS(512), M(UP, 5), GETS(512), M(SCAN_6, 6), GETS(512), T(1, 50000, ""), T(100000, -1, "")
};
static PartStep f14[2 * 133 + 40];	/* a table of more than a megabyte: made by main */

#define CHIP_CONTROL(n) WB(1, 0x650, n), WB(1, 0x654, 0x80 + (n))
#define CHIP_CONTROL_HAS(n) WB(1, 0x650, n), RB(1, 0x654, 0x80 + (n))
static const PartStep f15[] = {
	SELECT, RB(0, 0x1004, 0x45), RB(0, 0x1005, 0x43), WINDOW_AT(0x18010000), RB(1, 0x21, 0x3e),
	RB(1, 0x37, 48), RB(1, 0x40, 15), WINDOW_AT(0x18000000), RB(1, 0, 0x45), RB(1, 0x2004, 4),
	WB(1, 0x2040, 3), RB(1, 0x2040, 3), RB(1, 0x2044, 24), BADB(WRITES | 4, 1, 0x2040, RANGE),
	CHIP_CONTROL(0), CHIP_CONTROL(1), CHIP_CONTROL(2), CHIP_CONTROL(3), CHIP_CONTROL(4), CHIP_CONTROL(5),
	CHIP_CONTROL(6), CHIP_CONTROL(7), RB(1, 0x654, 0x87), BADB(WRITES | 8, 1, 0x650, RANGE),
	CHIP_CONTROL_HAS(0), CHIP_CONTROL_HAS(1), CHIP_CONTROL_HAS(2), CHIP_CONTROL_HAS(3), CHIP_CONTROL_HAS(4),
	CHIP_CONTROL_HAS(5), CHIP_CONTROL_HAS(6), CHIP_CONTROL_HAS(7), WINDOW_AT(0x18100000),
	WB(1, 0x2408, 0x23), WB(1, 0x2800, 1), WB(1, 0x2408, 0x23), WB(1, 0x2800, 0), WB(1, 0x2408, 0x21),
	WB(1, 0x3408, 0x0f), WB(1, 0x3800, 1), WB(1, 0x3800, 0), WB(1, 0x3408, 0x0d),
	WINDOW_AT(0x198000), TO_CHIP(0, 2, 0x5678), TO_CHIP(2, 2, 0x1234),
	WINDOW_AT(0x258000), TO_CHIP(0x7ff8, 8, 0xfffe000100007856), RB(1, 0x7fff, 0xff),
	WINDOW_AT(0), TO_CHIP(0, 4, 0x12345678), RB(1, 0, 0x78), WINDOW_AT(0x18100000),
	WB(1, 0x2408, 0x23), WB(1, 0x2800, 1), WB(1, 0x2408, 0x03), WB(1, 0x2800, 0), WB(1, 0x2408, 1),
	WB(0, 2, 6), RB(0, 3, 6), WINDOW_AT(0x258000), RB(1, 0x7ffc, 4), RB(1, 0x7ffd, 0x80),
	RB(1, 0x7ffe, 0x19), M(REVISION, 0), GETS(512), M(VERSION_, 1), GETS(512),
	WINDOW_AT(0x18100000), TO_CHIP(0x2408, 4, 0x21), RB(0, 3, 2)
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", ALONE, f01), PART_SCRIPT("F02", ALONE, f02), PART_SCRIPT("F03", ALONE, f03), PART_SCRIPT("F04", ALONE, f04), PART_SCRIPT("F05", ALONE, f05),
	PART_SCRIPT("F06", ALONE, f06), PART_SCRIPT("F07", ALONE, f07), PART_SCRIPT("F08", ALONE, f08), PART_APART_SCRIPT("F09", CABLE, f09), PART_APART_SCRIPT("F10", CABLE, f10),
	PART_SCRIPT("F11", ALONE, f11), PART_SCRIPT("F12", ALONE, f12), PART_SCRIPT("F13", ALONE, f13),
	{"F14", ALONE, f14, PART_COUNT(f14), TRUE, TRUE}, PART_SCRIPT("F15", CR4, f15), PART_APART_SCRIPT("F16", CABLE, f16)
};

static PartEvent any_event(PartRandom *random, const void *context)
{
	static const uint32 bytes[] = {0x20005, 0x4, 2, 6, 7, 3, 5, 0x10, 0x11, 0x210, 0x211, 0xf1, 0x13}, often[] = {DATA, DATA, DATA_LONG, JOIN, JOIN, LEAVE, SCAN_6, SCAN_ALL, UP, EVENTS, LOAD_ALL,
		UNSAFE, NO_IE, STATION, GROUPS, SCAN_STOP, SCAN_CANCEL}, sizes[] = {512, 512, 512, 1536, 20, 100, 64};
	const F *f = context;
	uint32 what = part_random(random, 100), value = part_random(random, 256), sequence = f->tx;
	if (what < 30U) {
		if (f->count == FRAMES || (f->count && part_random(random, 3))) {
			return (PartEvent){FRAME_OUT, PART_PICK(random, sizes), 0};
		}
		uint32 id = part_random(random, 3) ? PART_PICK(random, often) : part_random(random, MESSAGES);
		uint32 pieces = part_random(random, 12) ? 0U : 1U + part_random(random, 30);
		return (PartEvent){FRAME_IN, id, (part_random(random, 40) ? sequence : value) | (uint64)pieces << 20};
	}
	if (what < 50U) {
		return (PartEvent){FRAME_OUT, PART_PICK(random, sizes), 0};
	}
	if (what < 62U) {
		return (PartEvent){ARRIVE, part_random(random, KINDS), 0};
	}
	if (what < 70U) {
		uint32 at = PART_PICK(random, bytes) & 0xffffU;
		uint32 write = part_random(random, 6) == 0U && at != 6U && (at != 2U || part_random(random, 4) == 0U) ? WRITES : 0U;
		return (PartEvent){COMMAND, 52U | (uint64)(write | at << 9 | (at == 2U ? 6U : value)) << 32, 0};
	}
	if (what < 78U) {
		uint32 at = part_random(random, 3) ? 0x10008U + part_random(random, 0x18) : part_random(random, 0x100), write = part_random(random, 5) == 0U ? WRITES : 0U;
		return (PartEvent){COMMAND, 52U | (uint64)(write | 1U << 28 | at << 9 | value) << 32, 0};
	}
	if (what < 80U) {
		return (PartEvent){COMMAND, CMD53(1U + part_random(random, 2), 0x40, 4, ON | (value & 1U ? WRITES : 0U)), 0};
	}
	if (what < 82U) {
		return value & 1U ? (PartEvent){GET, 4, 0} : (PartEvent){PUT, 4, value};
	}
	if (what < 84U) {
		return (PartEvent){DONE, 0, 0};
	}
	return (PartEvent){part_random(random, 200) ? TICK : RESET, 0, 0};
}

#define NOW(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
NOW(s01, f->t.size && !f->t.moved)
NOW(s02, f->t.moved)
NOW(s03, f->in.size >= 4U)
NOW(s04, f->count > 1U && f->at)
NOW(s05, f->scan.on && f->scan.begun && f->scan.hit)
NOW(s06, f->scan.on && f->scan.begun && !f->scan.hit)
NOW(s07, f->tells > 1U && !f->cable)
NOW(s08, f->joined && f->sent && f->set[AUTH] == 0U)
NOW(s09, f->loading)
NOW(s10, f->image && halted(f))
NOW(s11, f->cable && f->joined && f->count > 1U)
NOW(s12, f->loading && f->clm_size > 1024U * 1024U - BULK_BYTES)
NOW(s13, f->cr4 && halted(f) && f->image == 2U)
NOW(s14, f->cr4 && halted(f) && f->end == ram_size(f) && !f->vector)
NOW(s15, f->cr4 && f->runs)
static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}, {"S10", s10},
	{"S11", s11}, {"S12", s12}, {"S13", s13}, {"S14", s14}, {"S15", s15}};

static std_bool empty(const void *context) { return ((const F *)context)->count == 0U; }
static std_bool off(const void *context) { return !(((const F *)context)->enable & 4U); }
static std_bool half(const void *context) { return ((const F *)context)->vars != 0U; }
static std_bool stopped(const void *context) { return halted(context); }
static std_bool down(const void *context) { return ((const F *)context)->joined; }
/* In F16: a frame for another group comes later, and is compared with the whole list */
static std_bool grouped(const void *context)
{
	const F *f = context;
	return f->cable && !f->joined && f->multi_size != 0U && f->set[ALLMULTI] == 0U;
}
static std_bool alone(const void *context) { return !((const F *)context)->cable; }
static const PartBad bad[] = {
	{"C01", "position", 1, empty}, {"C02", "cccr[1]", 4, off}, {"C03", "boot.image_size", UINT32_MAX, half}, {"C04", "boot.ready", 1, stopped}, {"C05", "tx_limit", 200, off},
	{"C06", "up", 0, down}, {"C07", "next_check", 1, alone}, {"C08", "multicast_size", UINT32_MAX, grouped}
};

static const PartNeedless needless[] = {
	{"limit bank", "the few banks are seldom selected by random events"},
	{"limit control_index", "the eight chip control words are seldom selected by random events"},
	{"refuse invalid Wi-Fi download offsets", "random events seldom try to start an image"},
	{"refuse the Wi-Fi processor is halted", "the halt bit is seldom changed by random events"},
	{"limit count", "there are only 4 frames to go through"},
	{"limit incoming.length", "a file can have that many bytes too, and the place for them has an end"},
	{"limit preferences_size", "as incoming.length"},
	{"limit transfer.fn", "it is the number of a bit"},
	{"refuse the Wi-Fi image and its variables overlap", "the start of the chip would clear memory outside of the RAM, but random events do not start it"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 100, 20000};
	static const char *const each[] = {"cccr", "reset", "io", "bank_pda", "control", "block_size", "scan_times", NULL};
	static const PartStep begin[] = {OPEN}, boots[] = {BOOTS}, bulk[] = {MB(BULK_FIRST, 0, 0), GETS(512)}, last[] = {M(CLM_VERSION, 132), GETS(512)};
	size_t at = PART_COUNT(boots);
	memcpy(f14, boots, sizeof(boots));
	for (uint32 i = 0; i < 132U; i++, at += 2U) {
		memcpy(f14 + at, bulk, sizeof(bulk));
		f14[at].event.a = i ? BULK : BULK_FIRST;
		f14[at].event.b = i | (uint64)(i + 1U) << 32;
	}
	memcpy(f14 + at, last, sizeof(last));
	for (at += PART_COUNT(last); at < PART_COUNT(f14); at++) {
		f14[at].result = PART_ANY;
	}
	const PartCheck check = {
		.name = "sdio-card", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world, .instance = instance, .model = call, .carry = carry,
		.restored = restored, .formula_size = sizeof(Formula), .start = start, .formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names,
		.line_count = LINE_COUNT, .event = any_event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits), .begin = begin, .begin_count = PART_COUNT(begin),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad), .each = each,
		.needless = needless, .needless_count = PART_COUNT(needless), .runs = 12
	};
	return part_check_main(&check, argc, argv);
}
