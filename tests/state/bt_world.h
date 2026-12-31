/* The world around a Bluetooth controller, for the model and for F.
 * SPDX-License-Identifier: MIT
 */
#include "bcm_bt_formula.h"
#include "models.h"
#include "uart_flow.h"

#include <stdlib.h>

enum { TICK, RESET, POWER, DRAIN, SAYS, BYTE, FILL, BAUD, RTS, HEARS, READ, WRITE };
enum { ON_AIR, ALONE, SLOW, BCM43455, CONFIG_COUNT };
static const struct { uint64 hz; std_bool bus; const char *own; } configs[CONFIG_COUNT] = {
	{1000000, TRUE, NULL}, {11520000, FALSE, "\6\5\4\3\2\1"}, {32768, TRUE, "\6\5\4\3\2\1"},
	{1000000, TRUE, NULL}
};

#include "bt_packets.h"

typedef struct { F f; Around around; } Formula;	/* F's world is a member after F */
#ifndef VHCI
static void to_uart(void *world, uint8 byte) { (void)world; part_output('u', byte); }
static void to_cts(void *world, std_bool ready) { (void)world; part_output('c', ready != 0); }
#endif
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

#ifdef VHCI
static const AthrillDeviceModelOps *const model = &athrill_device_esp32_vhci_model;
static const uint64 base = 0x600f0000U;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = base;
	*size = 0x28;
	return index ? -1 : 0;
}
#else
static const AthrillDeviceModelOps *const model = &athrill_device_bcm_bt_model;
#endif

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
#ifndef VHCI
static void set_cts(void *context, std_bool ready) { (void)context; part_touch(); to_cts(NULL, ready); }
#endif
static void bus_state(void *context, uint32 state) { part_touch(); to_bus(context, state == ATHRILL_DEVICE_BUS_CAN_RECEIVE); }

#ifndef VHCI
static sint32 uart_send(void *context, uint8 byte)
{
	(void)context;
	part_touch();
	part_output('u', byte);
	return 0;
}

#endif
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

#ifndef VHCI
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

#endif

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_property = get_property, .get_u32 = get_u32,
#ifdef VHCI
		.get_reg = get_reg
#endif
	};
	static const AthrillDeviceTargetOps target = { .struct_size = sizeof(target), .time_frequency_hz = frequency, .time_now = now };
	static const AthrillDeviceResourceOps resources = { .struct_size = sizeof(resources), .request_tick = request_tick,
#ifndef VHCI
		.get_gpio = get_gpio, .watch_gpio = watch, .uart_send = uart_send,
#endif
		.bus_connect = bus_connect, .bus_submit = bus_submit, .bus_set_state = bus_state, .bus_frame_start = frame_start };
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	memcpy(w->around.own, own_of(config), 6);
	w->node = (AthrillDeviceNode){ .path = "/chip", .ops = &node, .context = w };
#ifndef VHCI
	w->flow = (UartFlow){ .controller = w, .set_cts = set_cts, .rts = TRUE, .baud = 115200 };
#endif
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->chip) != 0) {
		part_fail("cannot create the chip");
	}
#ifndef VHCI
	((const UartFlowOps *)model->uart)->bind(w->chip, &w->flow);
#endif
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
#ifndef VHCI
	b->flow.baud = a->flow.baud;	/* both are the UART's */
	b->flow.rts = a->flow.rts;
#endif
}

static uint64 due(const void *context)
{
	const F *f = context;
#ifdef VHCI
	uint64 at = PART_NO_CLOCK;
#else
	uint64 at = f->ready ? f->ready : PART_NO_CLOCK;
	at = f->byte_at && f->byte_at < at ? f->byte_at : at;
#endif
	at = f->adv.on && f->adv.next < at ? f->adv.next : at;
	at = f->c.open && f->c.anchor < at ? f->c.anchor : at;
#ifdef VHCI
	at = f->wish.cancelled ? f->clock : at;
#else
	at = (f->count && f->rts && !f->byte_at) || f->wish.cancelled ? f->clock : at;
#endif
	return at < f->clock ? f->clock : at;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 used = part_value(saved, "used"), count = part_value(saved, "count"), wish = part_value(saved, "initiator.enabled");
	(void)clock;
	PART_CHECK(used == 0U || used < part_value(saved, "needed"), "C01");
#ifdef VHCI
	PART_CHECK(part_value(saved, "status") == 2U || (count == 0U && used == 0U && !part_value(saved, "sent")), "C02");
	PART_CHECK(part_value(saved, "remaining") <= count, "C03");
#else
	PART_CHECK(part_value(saved, "powered") || (part_value(saved, "ready") == 0U && count == 0U && used == 0U), "C02");
	PART_CHECK(part_value(saved, "next_byte") == 0U || count != 0U, "C03");
#endif
	PART_CHECK(part_value(saved, "scanner.listening.window") <= part_value(saved, "scanner.listening.interval"), "C04");
	PART_CHECK(part_value(saved, "scanner.listening.interval") != 0U, "C04");
	PART_CHECK(!wish || part_value(saved, "initiator.listening.interval") != 0U, "C04");
	PART_CHECK(!wish || (!part_value(saved, "open") && (!f->adv.on || f->adv.type)), "C05");
	PART_CHECK(!part_value(saved, "open") || !part_value(saved, "advertiser.enabled") || part_value(saved, "advertiser.type"), "C06");
	PART_CHECK(!f->c.open || !f->c.ending || part_value(saved, "ending"), "C07");
}

static PartEvent any_event(PartRandom *random, const void *context)
{
	static const uint32 often[] = {ADVERTISE, ADVERTISE, ADVERTISE_NOT, SCAN, SCAN_ONCE, SCAN_NOT, FIND, FIND, FIND_NOT, PARAMETERS, RANDOM, UPDATE_, PEER_FEATURES, PEER_VERSION, SAY_FIRST, SAY_MORE, SAY_FULL,
		SAY_FIRST, LE_MASK, MASK, BAUD_3M, LOAD, WRITE_A, WRITE_B};
	const F *f = context;
	uint32 what = part_random(random, 100), value = part_random(random, 256), most = part_random(random, 40);
#ifdef VHCI
	if (what < 5U) {
		return (PartEvent){WRITE, 0, value & 3U};
	}
#else
	if (what < 5U && f->rate != f->baud) {
		return (PartEvent){BAUD, f->baud, 0};
	}
#endif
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
#ifdef VHCI
	if (what < 85U) {
		return (PartEvent){READ, 0x10, 0};
	}
	if (what < 90U) {
		return (PartEvent){DRAIN, 0, 0};
	}
	return (PartEvent){TICK, 0, 0};
#else
	if (what < 81U) {
		return (PartEvent){RTS, value & 3U, 0};
	}
	if (what == 81U && most < 8U) {
		return (PartEvent){part_random(random, 3) ? POWER : RESET, 1, 0};
	}
	return what == 82U && most < 10U ? (PartEvent){BAUD, 57600, 0} : (PartEvent){TICK, 0, 0};
#endif
}

#define NOW(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
#ifdef VHCI
NOW(s01, f->status == 1U)
NOW(s03, f->remaining && f->remaining < f->count)
NOW(s04, f->sent && f->used && f->remaining)
#else
NOW(s01, f->ready)
NOW(s03, f->loading && f->records > 1U)
NOW(s04, f->byte_at && f->count > 1U && f->next_baud)
#endif
NOW(s02, f->used > 4U)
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
#ifndef VHCI
static std_bool off(const void *context) { return !((const F *)context)->on; }
#endif
static std_bool any(const void *context) { return context != NULL; }
static std_bool looks(const void *context) { return ((const F *)context)->wish.on; }
static std_bool scans(const void *context) { return ((const F *)context)->scan.on; }
static std_bool joined(const void *context) { return ((const F *)context)->c.open && ((const F *)context)->adv.type == 0U; }
static std_bool ends(const void *context) { return ((const F *)context)->c.open && ((const F *)context)->c.ending; }
static const PartBad bad[] = {
	{"C01", "needed", 1, half},
#ifdef VHCI
	{"C02", "status", 1, half}, {"C03", "remaining", 1, empty},
#else
	{"C02", "ready", 5, off}, {"C03", "next_byte", 5, empty},
#endif
	{"C04", "scanner.listening.window", 0xffff, any}, {"C05", "open", 1, looks}, {"C06", "advertiser.enabled", 1, joined},
	{"C07", "ending", 0, ends},
	{"C04", "scanner.listening.interval", 0, scans},
	{"C04", "initiator.listening.interval", 0, looks}
};

