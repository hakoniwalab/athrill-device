/* docs/design/state/bcm-bt.md
 * SPDX-License-Identifier: MIT
 */
#include "bcm_bt_formula.h"
#include "models.h"
#include "uart_flow.h"

#include <stdlib.h>

enum { TICK, RESET, POWER, DRAIN, SAYS, BYTE, FILL, BAUD, RTS, HEARS };
enum { ON_AIR, ALONE, SLOW, BCM43455, CONFIG_COUNT };
static const struct { uint64 hz; std_bool bus; const char *own; } configs[CONFIG_COUNT] = {
	{1000000, TRUE, NULL}, {11520000, FALSE, "\6\5\4\3\2\1"}, {32768, TRUE, "\6\5\4\3\2\1"},
	{1000000, TRUE, NULL}
};

/* What the host says. Bytes that are not here are 0. */
#define HCI(name, op, size, b) [name] = {sizeof("\1" op size b) - 1U, "\1" op size b}
#define ACL(name, b) [name] = {sizeof("\2" b) - 1U, "\2" b}
#define TIMING(interval, latency, timeout) interval "\0" interval "\0" latency "\0" timeout "\0"
#define TO_PEER(own) "\20\0\20\0\0\1\1\2\3\4\5\300" own
enum { RESET_, RESET_1, MASK, MASK_NONE, FILTER, FILTER_1, NAME, GET_NAME, ACCEPT, GET_ACCEPT, PAGE, GET_PAGE, SCAN_ON, SCAN_ON_4, GET_SCAN_ON, CLASS, GET_CLASS, ACTIVITY, GET_ACTIVITY,
	IAC, IAC_2, GET_IAC, PAGE_TYPE, PAGE_TYPE_2, GET_PAGE_TYPE, LE_HOST, LE_HOST_2, GET_LE_HOST, VOICE, IAC_COUNT, VERSION, COMMANDS, FEATURES, BUFFERS, ADDRESS, VENDOR_1, VENDOR_2,
	VERSION_1, NOBODY, BAUD_3M, BAUD_SLOW, BAUD_SHORT, LOAD, LOAD_1, WRITE_A, WRITE_B, WRITE_LOW, WRITE_HIGH, WRITE_NONE, WRITE_FIX, LAUNCH, LAUNCH_AT, LAUNCH_AWAY, LAUNCH_SHORT,
	LE_MASK, LE_MASK_NONE, LE_BUFFERS, LE_FEATURES, RANDOM, PARAMETERS, PARAMETERS_SCAN, PARAMETERS_NON, PARAMETERS_BAD, PARAMETERS_RANDOM, POWER_LEVEL, DATA, DATA_LONG, RESPONSE, ADVERTISE,
	ADVERTISE_NOT, ADVERTISE_2, SCANNING, SCANNING_PASSIVE, SCANNING_BAD, SCAN, SCAN_ONCE, SCAN_NOT, SCAN_2, FIND, FIND_RANDOM, FIND_BAD, FIND_NOT, LIST_SIZE, STATES, UPDATE_, UPDATE_BAD, PEER_FEATURES,
	PEER_VERSION, END, END_BAD, END_OTHER, END_SHORT, SHORT_LE, LE_UNKNOWN, SAY_FIRST, SAY_MORE, SAY_FULL, SAY_LONG, SAY_OTHER, SAY_EMPTY, SCO, EVENT_, ISO, ISO_LONG, BIG, PACKETS_ };
static const struct { uint32 size; const char *b; } packets[PACKETS_] = {
	HCI(RESET_, "\3\14", "\0", ""), HCI(RESET_1, "\3\14", "\1", ""), HCI(MASK, "\1\14", "\10", "\377\377\377\377\377\377\377\77"), HCI(MASK_NONE, "\1\14", "\10", ""),
	HCI(FILTER, "\5\14", "\1", ""), HCI(FILTER_1, "\5\14", "\1", "\1"), HCI(NAME, "\23\14", "\370", "athrill"), HCI(GET_NAME, "\24\14", "\0", ""), HCI(ACCEPT, "\26\14", "\2", "\1\2"),
	HCI(GET_ACCEPT, "\25\14", "\0", ""), HCI(PAGE, "\30\14", "\2", "\3\4"), HCI(GET_PAGE, "\27\14", "\0", ""), HCI(SCAN_ON, "\32\14", "\1", "\3"), HCI(SCAN_ON_4, "\32\14", "\1", "\4"),
	HCI(GET_SCAN_ON, "\31\14", "\0", ""), HCI(CLASS, "\44\14", "\3", "\1\2\3"), HCI(GET_CLASS, "\43\14", "\0", ""), HCI(ACTIVITY, "\34\14", "\4", "\1\2\3\4"),
	HCI(GET_ACTIVITY, "\33\14", "\0", ""), HCI(IAC, "\72\14", "\4", "\1\2\3\4"), HCI(IAC_2, "\72\14", "\4", "\2"), HCI(GET_IAC, "\71\14", "\0", ""), HCI(PAGE_TYPE, "\107\14", "\1", "\1"),
	HCI(PAGE_TYPE_2, "\107\14", "\1", "\2"), HCI(GET_PAGE_TYPE, "\106\14", "\0", ""), HCI(LE_HOST, "\155\14", "\2", "\1\1"), HCI(LE_HOST_2, "\155\14", "\2", "\1\2"),
	HCI(GET_LE_HOST, "\154\14", "\0", ""), HCI(VOICE, "\45\14", "\0", ""), HCI(IAC_COUNT, "\70\14", "\0", ""), HCI(VERSION, "\1\20", "\0", ""), HCI(COMMANDS, "\2\20", "\0", ""),
	HCI(FEATURES, "\3\20", "\0", ""), HCI(BUFFERS, "\5\20", "\0", ""), HCI(ADDRESS, "\11\20", "\0", ""), HCI(VENDOR_1, "\171\374", "\0", ""), HCI(VENDOR_2, "\156\374", "\0", ""),
	HCI(VERSION_1, "\1\20", "\1", "\7"), HCI(NOBODY, "\1\1", "\3", "abc"), HCI(BAUD_3M, "\30\374", "\6", "\0\0\300\306\55"), HCI(BAUD_SLOW, "\30\374", "\6", "\0\0\1"),
	HCI(BAUD_SHORT, "\30\374", "\4", ""), HCI(LOAD, "\56\374", "\0", ""), HCI(LOAD_1, "\56\374", "\1", ""), HCI(WRITE_A, "\114\374", "\10", "\0\1\41\0abcd"),
	HCI(WRITE_B, "\114\374", "\6", "\0\0\41\0ab"), HCI(WRITE_LOW, "\114\374", "\6", "\377\377\37"), HCI(WRITE_HIGH, "\114\374", "\6", "\377\377\43"), HCI(WRITE_NONE, "\114\374", "\4", "\0\0\41"), HCI(WRITE_FIX, "\114\374", "\6", "\0\2\15\0ab"),
	HCI(LAUNCH, "\116\374", "\4", "\377\377\377\377"), HCI(LAUNCH_AT, "\116\374", "\4", "\3\1\41"), HCI(LAUNCH_AWAY, "\116\374", "\4", "\4\1\41"), HCI(LAUNCH_SHORT, "\116\374", "\3", ""),
	HCI(LE_MASK, "\1\40", "\10", "\377"), HCI(LE_MASK_NONE, "\1\40", "\10", ""), HCI(LE_BUFFERS, "\2\40", "\0", ""), HCI(LE_FEATURES, "\3\40", "\0", ""),
	HCI(RANDOM, "\5\40", "\6", "\11\10\7\6\5\304"), HCI(PARAMETERS, "\6\40", "\17", "\40\0\100\0\0\0\0\0\0\0\0\0\0\7"), HCI(PARAMETERS_SCAN, "\6\40", "\17", "\40\0\100\0\2\0\0\0\0\0\0\0\0\5"),
	HCI(PARAMETERS_NON, "\6\40", "\17", "\60\0\60\0\3\0\0\0\0\0\0\0\0\2"), HCI(PARAMETERS_BAD, "\6\40", "\17", "\40\0\100\0\1\0\0\0\0\0\0\0\0\7"),
	HCI(PARAMETERS_RANDOM, "\6\40", "\17", "\40\0\100\0\0\1\0\0\0\0\0\0\0\7"), HCI(POWER_LEVEL, "\7\40", "\0", ""), HCI(DATA, "\10\40", "\40", "\5\2\1\6\1\2"), HCI(DATA_LONG, "\10\40", "\40", "\40"),
	HCI(RESPONSE, "\11\40", "\40", "\37\36\11athrill"), HCI(ADVERTISE, "\12\40", "\1", "\1"), HCI(ADVERTISE_NOT, "\12\40", "\1", "\0"), HCI(ADVERTISE_2, "\12\40", "\1", "\2"),
	HCI(SCANNING, "\13\40", "\7", "\1\20\0\10\0\0"), HCI(SCANNING_PASSIVE, "\13\40", "\7", "\0\0\4\0\4\1"), HCI(SCANNING_BAD, "\13\40", "\7", "\1\20\0\21\0"), HCI(SCAN, "\14\40", "\2", "\1\0"),
	HCI(SCAN_ONCE, "\14\40", "\2", "\1\1"), HCI(SCAN_NOT, "\14\40", "\2", "\0\0"), HCI(SCAN_2, "\14\40", "\2", "\1\2"), HCI(FIND, "\15\40", "\31", TO_PEER("\0") TIMING("\6", "\0", "\12")),
	HCI(FIND_RANDOM, "\15\40", "\31", TO_PEER("\1") TIMING("\20", "\1", "\40")), HCI(FIND_BAD, "\15\40", "\31", TO_PEER("\0") TIMING("\5", "\0", "\12")), HCI(FIND_NOT, "\16\40", "\0", ""),
	HCI(LIST_SIZE, "\17\40", "\0", ""), HCI(STATES, "\34\40", "\0", ""), HCI(UPDATE_, "\23\40", "\16", "\100\0" TIMING("\10", "\1", "\24")), HCI(UPDATE_BAD, "\23\40", "\16", "\100\0" TIMING("\10", "\0", "\3")),
	HCI(PEER_FEATURES, "\26\40", "\2", "\100"), HCI(PEER_VERSION, "\35\4", "\2", "\100"), HCI(END, "\6\4", "\3", "\100\0\23"), HCI(END_BAD, "\6\4", "\3", "\100\0\24\0"), HCI(END_OTHER, "\6\4", "\3", "\101\0\23"),
	HCI(END_SHORT, "\6\4", "\2", "\100"), HCI(SHORT_LE, "\12\40", "\0", ""), HCI(LE_UNKNOWN, "\31\40", "\0", ""), ACL(SAY_FIRST, "\100\0\3\0abc"), ACL(SAY_MORE, "\100\20\5\0defgh"),
	ACL(SAY_FULL, "\100\0\33\0twenty-seven bytes of L2CAP"), ACL(SAY_LONG, "\100\0\34\0"), ACL(SAY_OTHER, "\101\0\3\0abc"), ACL(SAY_EMPTY, "\100\0\0\0"),
	[SCO] = {4, "\3\0\0\2"}, [EVENT_] = {3, "\4\1\2"}, [ISO] = {5, "\5\0\0\2\100"}, [ISO_LONG] = {5, "\5\0\0\0\2"}, ACL(BIG, "\100\0\0\2")
};

static uint32 write_packet(uint32 id, uint8 *b)
{
	const uint8 *from = (const uint8 *)packets[id % PACKETS_].b;
	uint32 n = packets[id % PACKETS_].size, more = from[0] == 1U ? 4U + from[3] : from[0] == 2U ? 5U + le(from + 3, 2) : from[0] == 3U ? 4U + from[3] : from[0] == 4U ? 3U + from[2] : 5U + (le(from + 3, 2) & 0x3fffU);
	memset(b, 0, 600);
	memcpy(b, from, n < more ? n : more);
	return more;
}

/* What a peer sends */
enum { AD, ASKS, SENDS, JUNK };
enum { NOTHING, PEER_SAYS, PEER_SAYS_MORE, PEER_SAYS_27, PEER_VERSION_IND, FEATURE_REQ, FEATURE_RSP, PEER_ENDS, PEER_ENDS_0, NOT_VERSION, NOT_FEATURES, REJECT, REJECT_FEATURES, TIMING_IND, STRANGE, KIND_4, LONG_28,
	EMPTY_CONTROL, CONTENTS };
static const struct { uint32 kind, size; const char *b; } contents[CONTENTS] = {
	{0, 0, ""}, {2, 5, "\1\0\4\0x"}, {1, 2, "yz"}, {2, 27, "seven and twenty of a peer."}, {3, 6, "\14\11\1\0\2\0"}, {3, 9, "\10\1\2\3\4\5\6\7\10"}, {3, 9, "\11\1\0\0\0\0\0\0\2"}, {3, 2, "\2\23"}, {3, 2, "\2\0"},
	{3, 2, "\7\14"}, {3, 2, "\7\10"}, {3, 2, "\15\1"}, {3, 3, "\21\10\32"}, {3, 12, "\0\1\0\0\20\0\0\0\50\0\0\0"}, {3, 4, "\42\1\2\3"}, {4, 1, "a"}, {1, 28, "twenty-eight bytes are too man"}, {3, 0, ""}
};
#define AD_FROM(who, channel, type, size, more) AD, (channel) | (type) << 2 | (who) << 4 | (size) << 10 | (uint64)(more) << 15
/* taken: what the peer has. number: of its own packet */
#define OTHER_TYPE | 1U << 20
#define PEER(role, what, taken, number) SENDS, (what) | (taken) << 8 | (number) << 16 | (uint64)(role) << 24
#define WANTS(random, timing, offset, access) ASKS, (random) | (timing) << 1 | (offset) << 3 | (access) << 8

/* What is around the chip, the same for the code and for F */
typedef struct { uint32 access; uint8 own[6]; } Around;

static uint32 write_frame(const Around *w, const PartEvent *e, uint8 *b)
{
	uint32 v = (uint32)e->b, n;
	memset(b, 0, 80);
	b[0] = 1;
	b[1] = (uint8)((e->a & 3U) + 1U);
	switch (e->a & 3U) {
	case AD:
		n = v >> 10 & 31U;
		b[2] = (uint8)(37U + (v & 3U));
		b[3] = (uint8)(v >> 2 & 3U);
		b[4] = (uint8)((v >> 4 ^ v >> 20) & 1U);
		memcpy(b + 5, "\0\2\3\4\5\300", 6);
		b[5] = (uint8)(v >> 4 & 63U);
		b[11] = (uint8)n;
		b[12] = (uint8)(v >> 15 & 31U);
		memset(b + 13, 'd', n);
		memset(b + 13 + n, 'r', b[12]);
		return 13U + n + b[12];
	case ASKS:
		b[2] = 37;
		b[3] = 1;
		memcpy(b + 4, "\1\2\3\4\5\300", 6);
		b[10] = (uint8)(v & 1U);
		memcpy(b + 11, v & 1U ? (const uint8 *)"\11\10\7\6\5\304" : w->own, 6);
		b[11] ^= (uint8)(v >> 7 & 1U);
		put(b, 17, 4, 0x1000U + (v >> 8 & 255U));
		b[21] = (uint8)(v >> 3 & 15U);
		put_timing(b + 23, (Timing[]){{6, 0, 10}, {16, 1, 32}, {5, 0, 10}, {40, 0, 11}}[v >> 1 & 3U]);
		return 29;
	case SENDS:
		n = (v & 255U) % CONTENTS;
		put(b, 2, 4, w->access ^ (v >> 25 & 1U));
		b[6] = (uint8)(v >> 24 & 1U);
		b[9] = (uint8)(v >> 8);
		b[10] = (uint8)(v >> 16);
		b[11] = (uint8)contents[n].kind;
		b[12] = (uint8)contents[n].size;
		memcpy(b + 13, contents[n].b, contents[n].size);
		if (n == TIMING_IND) {
			put(b, 23, 2, (uint32)(e->b >> 32));
		}
		return 13U + contents[n].size;
	default:
		b[0] = (uint8)v;
		b[1] = (uint8)(v >> 8);
		return v >> 16 & 63U;
	}
}

static uint32 sum_of(const uint8 *b, uint32 size)
{
	uint32 sum = 0;
	for (uint32 i = 0; i < size; i++) {
		sum = (sum * 31U + b[i]) % 1000003U;
	}
	return sum;
}

static void on_air(Around *w, uint64 start, uint64 length, const uint8 *b, uint32 size)
{
	if (b[1] == CONNECT) {
		w->access = le(b + 17, 4);
	}
	part_output('a', start);
	part_output('l', length);
	part_output('=', sum_of(b, size));
}

static void heard(Around *w, const uint8 *b)
{
	if (b[1] == CONNECT) {
		w->access = le(b + 17, 4);
	}
}

typedef struct { F f; Around around; } Formula;	/* F's world is a member after F */
static void to_uart(void *world, uint8 byte) { (void)world; part_output('u', byte); }
static void to_cts(void *world, std_bool ready) { (void)world; part_output('c', ready != 0); }
static void to_air(void *world, uint64 start, uint64 length, const uint8 *b, uint32 size) { on_air(world, start, length, b, size); }
static void to_bus(void *world, std_bool receives) { (void)world; part_output('b', receives != 0); }

static const uint8 *own_of(unsigned config) { return (const uint8 *)(configs[config].own ? configs[config].own : "\1\0\0\0\0\2"); }

/* The bytes of an event. How many were taken */
static uint64 says(uint64 (*byte)(void *, uint8), void *to, const PartEvent *e)
{
	uint8 b[1024];
	uint64 taken = 0;
	uint32 n = e->op == BYTE ? 1U : e->op == FILL ? (uint32)e->a : write_packet((uint32)e->a, b);
	if (e->op != SAYS) {
		memset(b, (int)e->b, n);
	} else if (e->b && e->b < n) {
		n = (uint32)e->b;
	}
	for (uint32 i = 0; i < n; i++) {
		taken += byte(to, b[i]);
	}
	return taken;
}

/* The model */

static const AthrillDeviceModelOps *const model = &athrill_device_bcm_bt_model;

typedef struct {
	Around around;	/* first */
	unsigned config;
	void *chip;
	uint64 clock, start;
	UartFlow flow;
	AthrillDeviceNode node;
	AthrillDeviceGpioEdge shutdown;
	const AthrillDeviceBusListenerOps *listener;
} World;

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	if (index || strcmp(name, "athrill,chip") || ((World *)context)->config != BCM43455) {
		return -1;
	}
	*value = 43455U;
	return 0;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)name;
	*data = configs[((World *)context)->config].own ? "\1\2\3\4\5\6" : NULL;
	*size = 6;
	return *data == NULL ? -1 : 0;
}

static uint64 frequency(void *context) { return configs[((World *)context)->config].hz; }
static uint64 now(void *context) { part_touch(); return ((World *)context)->clock; }
static uint64 frame_start(void *context) { return ((World *)context)->start; }
static void request_tick(void *context) { (void)context; part_wake(); }
static void set_cts(void *context, std_bool ready) { (void)context; part_touch(); to_cts(NULL, ready); }
static void bus_state(void *context, uint32 state) { part_touch(); to_bus(context, state == ATHRILL_DEVICE_BUS_CAN_RECEIVE); }

static sint32 uart_send(void *context, uint8 byte)
{
	(void)context;
	part_touch();
	part_output('u', byte);
	return 0;
}

static uint64 bus_submit(void *context, uint64 from, uint64 length, const AthrillDeviceBusFrame *frame)
{
	part_touch();
	on_air(&((World *)context)->around, from, length, frame->data, frame->size);
	return 0;
}

static sint32 bus_connect(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *listener, void *chip)
{
	World *w = context;
	w->listener = listener;
	return kind == ATHRILL_DEVICE_BUS_RADIO && chip == w->chip ? configs[w->config].bus : -1;
}

static sint32 get_gpio(void *context, const char *property, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)context;
	line->value = index;
	return strcmp(property, "shutdown-gpios");
}

static sint32 watch(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *chip)
{
	(void)line;
	(void)chip;
	((World *)context)->shutdown = edge;
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_property = get_property, .get_u32 = get_u32
	};
	static const AthrillDeviceTargetOps target = { .struct_size = sizeof(target), .time_frequency_hz = frequency, .time_now = now };
	static const AthrillDeviceResourceOps resources = { .struct_size = sizeof(resources), .get_gpio = get_gpio, .watch_gpio = watch, .request_tick = request_tick, .uart_send = uart_send,
		.bus_connect = bus_connect, .bus_submit = bus_submit, .bus_set_state = bus_state, .bus_frame_start = frame_start };
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	memcpy(w->around.own, own_of(config), 6);
	w->node = (AthrillDeviceNode){ .path = "/chip", .ops = &node, .context = w };
	w->flow = (UartFlow){ .controller = w, .set_cts = set_cts, .rts = TRUE, .baud = 115200 };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->chip) != 0) {
		part_fail("cannot create the chip");
	}
	((const UartFlowOps *)model->uart)->bind(w->chip, &w->flow);
	if (model->connect(w->chip, &connect) != 0 || model->reset(w->chip) != 0) {
		part_fail("cannot connect the chip");
	}
	return w;
}

static void close_world(void *world)
{
	model->destroy(((World *)world)->chip);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->chip; }

static void carry(void *from, void *to)
{
	const World *a = from;
	World *b = to;
	b->around = a->around;
	b->flow.baud = a->flow.baud;	/* both are the UART's */
	b->flow.rts = a->flow.rts;
}

static uint64 model_byte(void *chip, uint8 byte) { return model->uart->receive_byte(chip, byte) == 0; }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceTickResult result = {0};
	uint8 b[80];
	w->clock = clock;
	switch (e->op) {
	case DRAIN:
		for (uint64 at = e->a; at; at -= e->b) {
			w->clock = clock - at + e->b;
			(void)model->tick(w->chip, w->clock, &result);
		}
		return result.next_event_interval;
	case TICK:
		if (model->tick(w->chip, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_DEADLINE) {
			part_fail("a wrong tick");
		}
		return result.next_event_interval;
	case RESET: return (uint64)(int64_t)model->reset(w->chip);
	case POWER: w->shutdown(w->chip, (std_bool)e->a); return 0;
	case BAUD: w->flow.baud = (uint32)e->a; return 0;
	case RTS:
		w->flow.rts = (std_bool)e->a;
		((const UartFlowOps *)model->uart)->rts_changed(w->chip);
		return 0;
	case HEARS: {
		AthrillDeviceBusFrame frame = {.data = b, .size = write_frame(&w->around, e, b)};
		uint64 back = e->a >> 32;
		heard(&w->around, b);
		w->start = back < clock ? clock - back : 0U;
		w->listener->received(w->chip, clock, &frame);
		return 0;
	}
	default: return says(model_byte, w->chip, e);
	}
}

/* F */

static void start(void *context, unsigned config)
{
	F *f = context;
	f->hz = configs[config].hz;
	f->bus = configs[config].bus;
	f->bcm43455 = config == BCM43455;
	f->rate = 115200;
	f->rts = TRUE;
	memcpy(f->own, own_of(config), 6);
	f->world = &((Formula *)context)->around;
	memcpy(((Formula *)context)->around.own, f->own, 6);
	power(f, FALSE);
}

static uint64 f_byte(void *f, uint8 byte) { return from_host(f, byte) == 0; }

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint8 b[80];
	uint64 next = 0;
	(void)known;
	f->clock = clock;
	f->world = &((Formula *)context)->around;
	switch (e->op) {
	case DRAIN:
		for (uint64 at = e->a; at; at -= e->b) {
			f->clock = clock - at + e->b;
			next = tick(f);
		}
		return next;
	case TICK: return tick(f);
	case RESET: power(f, FALSE); return 0;
	case POWER: power(f, (std_bool)e->a); return 0;
	case BAUD: f->rate = (uint32)e->a; return 0;
	case RTS: f->rts = (std_bool)e->a; return 0;
	case HEARS: {
		uint32 n = write_frame(f->world, e, b);
		uint64 back = e->a >> 32;
		heard(f->world, b);
		if (f->on && !f->ready) {
			(void)hears(f, back < clock ? clock - back : 0U, b, n);
		}
		return 0;
	}
	default: return says(f_byte, f, e);
	}
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 at = f->ready ? f->ready : PART_NO_CLOCK;
	at = f->byte_at && f->byte_at < at ? f->byte_at : at;
	at = f->adv.on && f->adv.next < at ? f->adv.next : at;
	at = f->c.open && f->c.anchor < at ? f->c.anchor : at;
	at = (f->count && f->rts && !f->byte_at) || f->wish.cancelled ? f->clock : at;
	return at < f->clock ? f->clock : at;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 used = part_value(saved, "used"), count = part_value(saved, "count"), on = part_value(saved, "powered"), wish = part_value(saved, "initiator.enabled");
	(void)clock;
	PART_CHECK(used == 0U || used < part_value(saved, "needed"), "C01");
	PART_CHECK(on || (part_value(saved, "ready") == 0U && count == 0U && used == 0U), "C02");
	PART_CHECK(part_value(saved, "next_byte") == 0U || count != 0U, "C03");
	PART_CHECK(part_value(saved, "scanner.listening.window") <= part_value(saved, "scanner.listening.interval"), "C04");
	PART_CHECK(part_value(saved, "scanner.listening.interval") != 0U, "C04");
	PART_CHECK(!wish || part_value(saved, "initiator.listening.interval") != 0U, "C04");
	PART_CHECK(!wish || (!part_value(saved, "open") && (!f->adv.on || f->adv.type)), "C05");
	PART_CHECK(!part_value(saved, "open") || !part_value(saved, "advertiser.enabled") || part_value(saved, "advertiser.type"), "C06");
	PART_CHECK(!f->c.open || !f->c.ending || part_value(saved, "ending"), "C07");
}

#define SAY(id) {0, {SAYS, id, 0}, PART_ANY, NULL}
#define SOME(id, n, taken) {0, {SAYS, id, n}, taken, ""}
#define ONE(byte, taken, outputs) {0, {BYTE, 0, byte}, taken, outputs}
#define REST(n, byte) {0, {FILL, n, byte}, PART_ANY, NULL}
#define T(wait, next, outputs) {wait, {TICK, 0, 0}, next, outputs}
/* The host reads for so long: a tick after each step */
#define DRAINS(wait, step) {wait, {DRAIN, wait, step}, PART_ANY, NULL}
#define ANY(wait) T(wait, PART_ANY, NULL)
#define BITS(v) {0, {BAUD, v, 0}, 0, ""}
#define SWITCH(on, outputs) {0, {POWER, on, 0}, 0, outputs}
#define READS(on) {0, {RTS, on, 0}, 0, ""}
#define GOES(wait, outputs, ...) {wait, {HEARS, __VA_ARGS__}, 0, outputs}
#define HEAR(...) GOES(0, NULL, __VA_ARGS__)
#define X8(...) __VA_ARGS__, __VA_ARGS__, __VA_ARGS__, __VA_ARGS__, __VA_ARGS__, __VA_ARGS__, __VA_ARGS__, __VA_ARGS__
#define X32(...) X8(__VA_ARGS__, __VA_ARGS__, __VA_ARGS__, __VA_ARGS__)
#define R40 DRAINS(128, 4), DRAINS(32, 4)
#define STARTS SWITCH(1, "b1 c0"), T(0, 1000, ""), T(1000, -1, "c1")
/* A command and its reply of 7 bytes, that take 87 clocks each, and at 3 Mbit/s 4 */
#define SLOWLY(id) SAY(id), ANY(0), DRAINS(696, 87)
#define DOES(id) SAY(id), ANY(0), DRAINS(32, 4)
#define LONG(id) SAY(id), ANY(0), DRAINS(128, 4)
#define READY STARTS, SLOWLY(MASK), SLOWLY(LE_MASK), SLOWLY(BAUD_3M), BITS(3000000)
/* The whole answer: 4, 14, its size, 1, the command, the status */
#define SAID(id, op, group, status) SAY(id), T(0, 4, ""), T(4, 4, "u4"), T(4, 4, "u14"), T(4, 4, "u4"), T(4, 4, "u1"), T(4, 4, "u" #op), T(4, 4, "u" #group), T(4, PART_ANY, "u" #status " c1")
#define BEGUN(id, op, group, status) SAY(id), T(0, PART_ANY, ""), T(4, PART_ANY, "u4"), T(4, PART_ANY, "u15"), T(4, PART_ANY, "u4"), T(4, PART_ANY, "u" #status), T(4, PART_ANY, "u1"), T(4, PART_ANY, "u" #op), T(4, PART_ANY, "u" #group " c1")
#define KEPT(set, get) DOES(set), DOES(get)

static const PartStep f01[] = {	/* power, bytes, their speed, the reset */
	ONE(1, 0, ""), HEAR(AD_FROM(1, 0, 0, 3, 0)), T(0, -1, ""), SWITCH(1, "b1 c0"), T(0, 1000, ""), ONE(1, 0, ""), T(999, 1, ""), T(1, -1, "c1"), ONE(0, 1, ""), ONE(6, 1, ""),
	SOME(RESET_, 3, 3), ONE(0, 1, "c0"), T(0, 87, ""), T(87, 87, "u4"), READS(0), T(87, -1, "u14"), T(500, -1, ""), READS(1), T(0, 87, ""), T(87, 87, "u4"), T(87, 87, "u1"), T(87, 87, "u3"),
	T(87, 87, "u12"), T(87, -1, "u0 c1"), SLOWLY(BAUD_SHORT), SLOWLY(BAUD_SLOW), SAY(BAUD_3M), T(0, 87, ""), SLOWLY(RESET_), DRAINS(696, 87), SOME(RESET_, 2, 0), BITS(3000000), SOME(RESET_, 2, 2), BITS(115200),
	ONE(3, 0, ""), BITS(2950000), SAID(RESET_, 3, 12, 0), SAID(RESET_1, 3, 12, 18), SAY(RESET_), ANY(0), SWITCH(0, "b0 c0"), T(10, -1, ""), SWITCH(1, "b1 c0"), T(1000, -1, "c1"), BITS(115200),
	SAY(RESET_), {0, {RESET, 0, 0}, 0, "b0 c0"}, T(0, -1, "")
};
static const PartStep f02[] = {	/* a patch, and the speed after it */
	READY, SAID(LAUNCH, 78, 252, 12), SAID(LOAD_1, 46, 252, 18), SAID(LOAD, 46, 252, 0), SAID(LAUNCH, 78, 252, 18), SAID(WRITE_A, 76, 252, 0), SAID(LAUNCH_AT, 78, 252, 0),
	BITS(115200), SLOWLY(LOAD), SLOWLY(BAUD_3M), BITS(3000000), DOES(WRITE_A), SAID(WRITE_B, 76, 252, 0), SAID(WRITE_LOW, 76, 252, 18), SAID(WRITE_HIGH, 76, 252, 18), SAID(WRITE_NONE, 76, 252, 18), SAID(WRITE_FIX, 76, 252, 18),
	SAID(LAUNCH_SHORT, 78, 252, 18), SAID(LAUNCH_AWAY, 78, 252, 18), DOES(LAUNCH), BITS(115200), SLOWLY(WRITE_A)
};
static const PartStep f03[] = {	/* the settings, and what does not change */
	READY, KEPT(ACCEPT, GET_ACCEPT), DOES(GET_ACCEPT), KEPT(PAGE, GET_PAGE), DOES(GET_PAGE), KEPT(SCAN_ON, SCAN_ON_4), DOES(GET_SCAN_ON), KEPT(CLASS, GET_CLASS), DOES(GET_CLASS), KEPT(ACTIVITY, GET_ACTIVITY),
	DOES(GET_ACTIVITY), KEPT(IAC, IAC_2), DOES(GET_IAC), DOES(GET_IAC), KEPT(PAGE_TYPE, PAGE_TYPE_2), DOES(GET_PAGE_TYPE), DOES(LE_HOST), KEPT(LE_HOST_2, GET_LE_HOST), DOES(VOICE), DOES(IAC_COUNT),
	LONG(VERSION), LONG(COMMANDS), LONG(BUFFERS), DRAINS(128, 4), LONG(FEATURES), LONG(ADDRESS), LONG(VENDOR_1), LONG(VENDOR_2), SAID(VERSION_1, 1, 16, 18), SAID(NOBODY, 1, 1, 1),
	SAID(FILTER, 5, 12, 0), SAID(FILTER_1, 5, 12, 18), LONG(NAME), LONG(GET_NAME), DRAINS(1024, 4), LONG(LE_BUFFERS), LONG(LE_FEATURES), DOES(POWER_LEVEL), DOES(LIST_SIZE), LONG(STATES),
	SAID(SHORT_LE, 10, 32, 18), SAID(LE_UNKNOWN, 25, 32, 1), DOES(RESET_), DOES(GET_CLASS), DOES(GET_PAGE), LONG(GET_NAME), LONG(SCO), LONG(EVENT_), SAY(ISO), SAY(ISO_LONG), REST(512, 7), SAY(BIG),
	REST(100, 1)
};
static const PartStep f04[] = {	/* advertising */
	READY, SAID(PARAMETERS_BAD, 6, 32, 18), SAID(DATA_LONG, 8, 32, 18), DOES(DATA), DOES(RESPONSE), SAID(ADVERTISE_2, 10, 32, 18), DOES(ADVERTISE), ANY(4000), SAID(PARAMETERS, 6, 32, 12), SAID(RANDOM, 5, 32, 12),
	ANY(1300000), DOES(ADVERTISE_NOT), DOES(PARAMETERS), DOES(ADVERTISE), ANY(20000), ANY(20000), DOES(ADVERTISE), DOES(ADVERTISE_NOT), DOES(PARAMETERS_SCAN), DOES(ADVERTISE), ANY(30000),
	DOES(ADVERTISE_NOT), DOES(PARAMETERS_NON), DOES(ADVERTISE), ANY(30000), DOES(ADVERTISE_NOT), DOES(PARAMETERS_RANDOM), SAID(ADVERTISE, 10, 32, 18), DOES(RANDOM), DOES(ADVERTISE), ANY(20000), ANY(20000),
	ANY(20000), DOES(RESET_), DOES(RANDOM)
};
#define SEEN_8(who, channel) HEAR(AD_FROM((who), channel, 0, 0, 0)), HEAR(AD_FROM((who) + 1, channel, 0, 0, 0)), HEAR(AD_FROM((who) + 2, channel, 0, 0, 0)), HEAR(AD_FROM((who) + 3, channel, 0, 0, 0)), \
	HEAR(AD_FROM((who) + 4, channel, 0, 0, 0)), HEAR(AD_FROM((who) + 5, channel, 0, 0, 0)), HEAR(AD_FROM((who) + 6, channel, 0, 0, 0)), HEAR(AD_FROM((who) + 7, channel, 0, 0, 0))
#define EMPTIED DRAINS(4096, 4)
static const PartStep f05[] = {	/* a scan: its channels and window, what was told before */
	READY, SAID(SCAN_2, 12, 32, 18), SAID(SCANNING_BAD, 11, 32, 18), DOES(SCANNING), HEAR(AD_FROM(1, 0, 0, 3, 2)), DOES(SCAN), SAID(SCANNING, 11, 32, 12), SAID(RANDOM, 5, 32, 12), HEAR(AD_FROM(1, 0, 0, 3, 2)),
	T(0, 4, ""), R40, GOES(0, "", AD_FROM(1, 1, 0, 3, 2)), T(0, -1, ""), GOES(9800, "", AD_FROM(1, 0, 0, 3, 2)), T(0, -1, ""), HEAR(AD_FROM(2, 1, 2, 3, 0)), T(0, 4, ""), R40,
	HEAR(AD_FROM(3, 1, 3, 1, 3)), T(0, 4, ""), R40, GOES(5200, "", AD_FROM(1, 1, 0, 3, 2)), T(0, -1, ""), HEAR(AD_FROM(1, 1, 1, 3, 2)), T(0, -1, ""), HEAR(AD_FROM(1, 3, 0, 3, 2)), T(0, -1, ""),
	DOES(SCAN_ONCE), GOES(4000, "", AD_FROM(1, 2, 0, 3, 2)), HEAR(AD_FROM(1, 2, 0, 3, 2)), ANY(0), EMPTIED, DOES(LE_MASK_NONE), GOES(29000, "", AD_FROM(8, 2, 0, 3, 2)), T(0, -1, ""), DOES(LE_MASK),
	DOES(SCAN_NOT), DOES(SCANNING), DOES(SCAN_ONCE), SEEN_8(0, 0), SEEN_8(8, 0), SEEN_8(16, 0), ANY(0), EMPTIED, DOES(SCAN_NOT), DOES(SCANNING_PASSIVE), SAID(SCAN_ONCE, 12, 32, 18), DOES(RANDOM), DOES(SCAN_ONCE),
	SEEN_8(0, 0), SEEN_8(8, 0), ANY(0), EMPTIED, SEEN_8(16, 0), SEEN_8(24, 0), ANY(0), EMPTIED, HEAR(AD_FROM(0, 0, 0, 0, 0)), T(0, -1, ""), HEAR(AD_FROM(32, 0, 0, 0, 0)), ANY(0), R40,
	HEAR(AD_FROM(0, 0, 0, 0, 0)), T(0, 4, ""), R40, HEAR(AD_FROM(2, 0, 0, 0, 0)), T(0, -1, ""), HEAR(AD_FROM(5, 0, 0, 0, 0) OTHER_TYPE), T(0, 4, ""), R40, GOES(35000, NULL, AD_FROM(40, 0, 0, 0, 0)), T(0, 4, ""), R40, DOES(RESET_), HEAR(AD_FROM(0, 0, 0, 0, 0)), T(0, -1, "")
};
#define ACCEPTS READY, DOES(ADVERTISE), HEAR(WANTS(0, 0, 0, 0)), DRAINS(128, 4)
#define PASSES(n, ...) ANY(n), HEAR(__VA_ARGS__), ANY(0), DRAINS(128, 4)
#define QUIET_EVENT T(7500, PART_ANY, NULL)
static const PartStep f06[] = {	/* a peripheral: data in both directions, the questions of both, the end from the peer */
	READY, DOES(PARAMETERS), DOES(DATA), DOES(ADVERTISE), HEAR(WANTS(0, 0, 7, 0)), HEAR(WANTS(0, 2, 0, 0)), HEAR(WANTS(1, 0, 0, 0)), T(0, PART_ANY, NULL), HEAR(WANTS(0, 1, 1, 0)), ANY(0), DRAINS(128, 4), DOES(ADVERTISE), DOES(FIND),
	ANY(3000), HEAR(PEER(0, PEER_SAYS, 0, 0)), ANY(0), DRAINS(128, 4), DOES(SAY_FIRST), SAY(SAY_MORE), SAY(SAY_FULL), SAY(SAY_LONG), SAY(SAY_OTHER), SAY(SAY_EMPTY), PASSES(20000, PEER(0, PEER_VERSION_IND, 0, 1)),
	PASSES(20000, PEER(0, FEATURE_REQ, 1, 2)), PASSES(20000, PEER(0, PEER_SAYS_MORE, 2, 3)), PASSES(20000, PEER(0, PEER_SAYS_MORE, 3, 3)), DOES(PEER_VERSION), DOES(PEER_FEATURES), DRAINS(128, 4), BEGUN(UPDATE_BAD, 19, 32, 18),
	DOES(UPDATE_), PASSES(20000, PEER(0, STRANGE, 4, 4)), PASSES(20000, PEER(0, REJECT, 5, 5)), PASSES(20000, PEER(0, NOT_VERSION, 6, 6)), HEAR(PEER(0, PEER_SAYS, 99, 7)), HEAR(PEER(1, PEER_SAYS, 6, 7)),
	HEAR(PEER(0, KIND_4, 6, 7)), HEAR(PEER(0, LONG_28, 6, 7)), HEAR(PEER(0, EMPTY_CONTROL, 6, 7)), PASSES(20000, PEER(0, TIMING_IND, 6, 7) | 14ULL << 32), ANY(20000), ANY(20000), HEAR(PEER(0, NOTHING, 6, 8)), ANY(20000), ANY(20000),
	ANY(20000), HEAR(PEER(0, PEER_SAYS_27, 6, 8)), ANY(0), DRAINS(128, 4), ANY(20000), HEAR(PEER(0, PEER_ENDS, 6, 9)), ANY(20000), DRAINS(128, 4), DOES(SAY_FIRST), BEGUN(END_OTHER, 6, 4, 2)
};
static const PartStep f07[] = {	/* a central: it finds the peer, asks, changes the timing, ends */
	READY, DOES(FIND_BAD), DOES(FIND_NOT), DOES(FIND), DOES(FIND), DOES(ADVERTISE), GOES(0, "", AD_FROM(1, 1, 0, 3, 0)), GOES(0, "", AD_FROM(3, 0, 0, 3, 0)), GOES(0, "", AD_FROM(1, 0, 2, 3, 0)), HEAR(AD_FROM(1, 0, 0, 3, 0)), ANY(0),
	DRAINS(128, 4), DOES(PEER_VERSION), DOES(PEER_FEATURES), DOES(PEER_FEATURES), ANY(8000), HEAR(PEER(1, NOTHING, 0, 0)), ANY(7500), HEAR(PEER(1, PEER_VERSION_IND, 1, 0)), ANY(7500), DRAINS(128, 4), HEAR(PEER(1, FEATURE_RSP, 2, 1)),
	ANY(7500), DRAINS(128, 4), DOES(PEER_FEATURES), DRAINS(128, 4), DOES(UPDATE_), DOES(UPDATE_), PASSES(7500, PEER(1, FEATURE_REQ, 2, 2)), PASSES(7500, PEER(1, NOTHING, 3, 3)), QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, QUIET_EVENT,
	HEAR(PEER(1, NOTHING, 3, 3)), QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, HEAR(PEER(1, NOTHING, 4, 3)), QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, DRAINS(128, 4), QUIET_EVENT,
	HEAR(PEER(1, NOTHING, 4, 3)), T(10000, PART_ANY, NULL), DOES(SAY_FIRST), DOES(END_BAD), DOES(END), DOES(END), DOES(SAY_FIRST), ANY(10000), HEAR(PEER(1, PEER_SAYS, 4, 3)), ANY(10000), HEAR(PEER(1, NOTHING, 5, 4)), ANY(0), DRAINS(128, 4),
	DOES(FIND_RANDOM), DOES(RANDOM), DOES(FIND_RANDOM), DOES(FIND_NOT), DRAINS(128, 4), DOES(FIND_RANDOM), HEAR(AD_FROM(1, 0, 0, 0, 0)), ANY(0), DRAINS(128, 4)
};
static const PartStep f08[] = {	/* nobody there; the peer goes away; packets that nobody acknowledges */
	ACCEPTS, QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, QUIET_EVENT, DRAINS(128, 4), DOES(ADVERTISE), HEAR(WANTS(0, 1, 0, 1)), DRAINS(128, 4), HEAR(PEER(0, NOTHING, 0, 0)), DOES(SAY_FIRST), DOES(SAY_MORE), ANY(20000),
	ANY(20000), ANY(20000), ANY(20000), ANY(20000), ANY(20000), ANY(20000), ANY(20000), ANY(400000), DRAINS(128, 4), DOES(ADVERTISE), HEAR(WANTS(0, 0, 0, 2)), DRAINS(128, 4), HEAR(PEER(0, NOTHING, 0, 0)), DOES(END), ANY(200000), DRAINS(128, 4)
};
static const PartStep f09[] = {	/* no room: eight packets of the host, sixteen in all, and the end after another reason */
	ACCEPTS, SAY(SAY_FIRST), SAY(SAY_FIRST), SAY(SAY_FIRST), SAY(SAY_FIRST), SAY(SAY_FIRST), SAY(SAY_FIRST), SAY(SAY_FIRST), SAY(SAY_FIRST), SAY(SAY_FIRST), HEAR(PEER(0, FEATURE_REQ, 0, 0)), HEAR(PEER(0, FEATURE_REQ, 0, 1)),
	HEAR(PEER(0, FEATURE_REQ, 0, 2)), HEAR(PEER(0, FEATURE_REQ, 0, 3)), HEAR(PEER(0, FEATURE_REQ, 0, 4)), HEAR(PEER(0, FEATURE_REQ, 0, 5)), HEAR(PEER(0, FEATURE_REQ, 0, 6)), HEAR(PEER(0, FEATURE_REQ, 0, 7)), HEAR(PEER(0, FEATURE_REQ, 0, 8)),
	DOES(PEER_VERSION), ANY(4000), QUIET_EVENT, HEAR(PEER(0, NOTHING, 2, 8)), ANY(0), DRAINS(128, 4), DOES(PEER_VERSION), HEAR(PEER(0, NOT_VERSION, 2, 8)), ANY(0), DRAINS(128, 4), QUIET_EVENT, HEAR(PEER(0, TIMING_IND, 2, 9) | 60000ULL << 32), QUIET_EVENT,
	DRAINS(128, 4), DOES(ADVERTISE), HEAR(WANTS(0, 0, 0, 3)), DRAINS(128, 4), HEAR(PEER(0, PEER_ENDS_0, 0, 0)), QUIET_EVENT, DRAINS(128, 4)
};
static const PartStep f10[] = {	/* the host does not read: reports are lost, then events, then commands */
	READY, DOES(SCANNING), DOES(SCAN), READS(0), X32(HEAR(AD_FROM(5, 0, 0, 31, 31))), X8(HEAR(AD_FROM(5, 0, 0, 31, 31))), X8(SAY(GET_NAME)), SAY(GET_NAME), SAY(GET_NAME), READS(1), ANY(0), DRAINS(128, 4), SAY(GET_CLASS), ANY(4)
};
static const PartStep f11[] = {	/* a peer that has neither the version nor the features */
	READY, DOES(FIND), HEAR(AD_FROM(1, 0, 0, 3, 0)), ANY(0), DRAINS(128, 4), DOES(PEER_VERSION), DOES(PEER_FEATURES), ANY(8000), ANY(7500), HEAR(PEER(1, NOT_VERSION, 2, 0)), HEAR(PEER(1, NOT_FEATURES, 2, 1)), HEAR(PEER(1, REJECT_FEATURES, 2, 2)),
	ANY(0), DRAINS(128, 4), DOES(MASK_NONE), DOES(END), ANY(7500), HEAR(PEER(1, NOTHING, 3, 3)), T(0, -1, "")
};

static const PartStep identity[] = {
	READY, DOES(RESET_), LONG(VERSION), LONG(VENDOR_1), LONG(GET_NAME), DRAINS(1024, 4),
	DOES(LOAD), SAID(WRITE_FIX, 76, 252, 0), DOES(WRITE_A), DOES(LAUNCH)
};

static const PartScript scripts[] = {
	PART_SCRIPT("BCM4345C0", BCM43455, identity),
	PART_SCRIPT("F01", ON_AIR, f01), PART_SCRIPT("F02", ON_AIR, f02), PART_SCRIPT("F03", ON_AIR, f03), PART_SCRIPT("F04", ON_AIR, f04), PART_SCRIPT("F05", ON_AIR, f05), PART_SCRIPT("F06", ON_AIR, f06),
	PART_SCRIPT("F07", ON_AIR, f07), PART_SCRIPT("F08", ON_AIR, f08), PART_SCRIPT("F09", ON_AIR, f09), PART_SCRIPT("F10", ON_AIR, f10), PART_SCRIPT("F11", ON_AIR, f11)
};

static PartEvent any_event(PartRandom *random, const void *context)
{
	static const uint32 often[] = {ADVERTISE, ADVERTISE, ADVERTISE_NOT, SCAN, SCAN_ONCE, SCAN_NOT, FIND, FIND, FIND_NOT, PARAMETERS, RANDOM, UPDATE_, PEER_FEATURES, PEER_VERSION, SAY_FIRST, SAY_MORE, SAY_FULL,
		SAY_FIRST, LE_MASK, MASK, BAUD_3M, LOAD, WRITE_A, WRITE_B};
	const F *f = context;
	uint32 what = part_random(random, 100), value = part_random(random, 256), most = part_random(random, 40);
	if (what < 5U && f->rate != f->baud) {
		return (PartEvent){BAUD, f->baud, 0};
	}
	if (what < 25U && f->used) {
		uint32 rest = f->used < f->needed ? f->needed - f->used : 1U;
		return (PartEvent){FILL, rest < 600U ? rest : 600U, value};
	}
	if (what < 40U) {
		uint32 id = part_random(random, 3) ? PART_PICK(random, often) : part_random(random, PACKETS_);
		return (PartEvent){SAYS, id, part_random(random, 10) ? 0U : 1U + part_random(random, 12)};
	}
	if (what < 50U) {
		uint32 who = part_random(random, 4) ? 1U : part_random(random, 64), type = part_random(random, 3) ? 0U : value & 3U;
		return (PartEvent){HEARS, AD | (uint64)(value * 40U) << 32, (value >> 2 & 3U) | type << 2 | who << 4 | most % 32U << 10 | (value >> 4) << 15};
	}
	if (what < 54U) {
		return (PartEvent){HEARS, ASKS | (uint64)most << 32, (value & 1U) | (part_random(random, 4) ? value >> 1 & 1U : value >> 1 & 3U) << 1 | (value >> 3 & 7U) << 3 | (most == 0U) << 7 | value << 8};
	}
	if (what < 75U && f->c.open) {
		uint32 sent = (f->c.next - f->c.first) & 255U, taken = most ? f->c.first + part_random(random, sent + 1U) : value, number = part_random(random, 6) ? f->c.expected : value;
		uint32 what_ = part_random(random, 2) ? part_random(random, 4) : part_random(random, CONTENTS);
		uint32 instant = (f->c.event + part_random(random, 6)) & 0xffffU;
		return (PartEvent){HEARS, SENDS | (uint64)most << 32, what_ | (taken & 255U) << 8 | (number & 255U) << 16 | (part_random(random, 30) ? !f->c.role : f->c.role) << 24 | (value == 9U) << 25 | (uint64)instant << 32};
	}
	if (what < 77U) {
		return (PartEvent){HEARS, JUNK, value | most << 8 | value << 16};
	}
	if (what < 79U) {
		return (PartEvent){BYTE, 0, value & 7U};
	}
	if (what < 81U) {
		return (PartEvent){RTS, value & 3U, 0};
	}
	if (what == 81U && most < 8U) {
		return (PartEvent){part_random(random, 3) ? POWER : RESET, 1, 0};
	}
	return what == 82U && most < 10U ? (PartEvent){BAUD, 57600, 0} : (PartEvent){TICK, 0, 0};
}

#define NOW(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
NOW(s01, f->ready)
NOW(s02, f->used > 4U)
NOW(s03, f->loading && f->records > 1U)
NOW(s04, f->byte_at && f->count > 1U && f->next_baud)
NOW(s05, f->adv.on && f->air > f->clock)
NOW(s06, f->scan.on && f->scan.once && f->scan.count > 1U)
NOW(s07, f->scan.on && f->scan.once && f->scan.count > SEEN)
NOW(s08, f->wish.on)
NOW(s09, f->wish.cancelled)
NOW(s10, f->c.open && f->c.first != f->c.next && f->c.next != f->c.end)
NOW(s11, f->c.open && f->c.changing)
NOW(s12, f->c.open && f->c.ending)
NOW(s13, f->c.open && f->c.ended)
NOW(s14, f->c.open && (f->c.version.asked || f->c.features.asked))
static const PartMoment moments[] = {{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}, {"S10", s10}, {"S11", s11}, {"S12", s12},
	{"S13", s13}, {"S14", s14}};

static std_bool half(const void *context) { return ((const F *)context)->used != 0U; }
static std_bool empty(const void *context) { return ((const F *)context)->count == 0U && ((const F *)context)->on; }
static std_bool off(const void *context) { return !((const F *)context)->on; }
static std_bool any(const void *context) { return context != NULL; }
static std_bool looks(const void *context) { return ((const F *)context)->wish.on; }
static std_bool scans(const void *context) { return ((const F *)context)->scan.on; }
static std_bool joined(const void *context) { return ((const F *)context)->c.open && ((const F *)context)->adv.type == 0U; }
static std_bool ends(const void *context) { return ((const F *)context)->c.open && ((const F *)context)->c.ending; }
static const PartBad bad[] = {
	{"C01", "needed", 1, half}, {"C02", "ready", 5, off}, {"C03", "next_byte", 5, empty}, {"C04", "scanner.listening.window", 0xffff, any}, {"C05", "open", 1, looks}, {"C06", "advertiser.enabled", 1, joined},
	{"C07", "ending", 0, ends},
	{"C04", "scanner.listening.interval", 0, scans},
	{"C04", "initiator.listening.interval", 0, looks}
};

static const PartNeedless needless[] = {{"limit count", "a file can have that many bytes too, and the place for them has an end"}};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 87, 1250, 10000};
	static const PartStep begin[] = {STARTS, SLOWLY(MASK), SLOWLY(LE_MASK)};
	const PartCheck check = {
		.name = "bcm-bt", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world, .instance = instance, .model = call, .carry = carry,
		.formula_size = sizeof(Formula), .start = start, .formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = any_event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments,
		.moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad), .needless = needless, .needless_count = PART_COUNT(needless), .runs = 24
	};
	return part_check_main(&check, argc, argv);
}
