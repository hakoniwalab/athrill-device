/* docs/design/state/usb-acm.md
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

#define LINES(X) \
	X(Z01) X(Z02) X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(D07) X(D08) X(D09) X(D10) X(D11) X(D12) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(B01) X(E01) \
	X(T00) X(T01) X(T02) X(T03) X(T04) X(T05) X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) X(R07) \
	X(N01) X(N02) X(N03)
PART_LINES(LINES);

enum { STANDARD, ODD, NO_BUS, FLOOD, CONFIGS };
static const uint64 rates[] = {12000000, 13000003, 12000000, 12000000};
enum { USB_RESET, MACHINE_RESET, ADDRESS, SETUP, IN, OUT, ARRIVAL };
enum { STALL = -2, NAK = -1, CAPACITY = 1024, PACKET = 64 };
enum { NOTICE, TO_LINE, FROM_LINE };
static const unsigned endpoints[] = {0x81, 0x02, 0x82};

/* SETUP and a line coding are little endian. OUT 2 starts at b and counts up. */
#define RQ(t, r, v, i, n) ((t) | (uint64)(r) << 8 | (uint64)(v) << 16 | (uint64)(i) << 32 | (uint64)(n) << 48)
#define LINE(baud, stop, parity, bits) ((baud) | (uint64)(stop) << 32 | (uint64)(parity) << 40 | (uint64)(bits) << 48)
#define DEFAULT LINE(115200, 0, 0, 8)
#define SLOW LINE(9600, 2, 2, 7)
#define FAST LINE(3000000, 0, 0, 8)
#define HALF LINE(9600, 1, 1, 5)
#define IO(op, ep, n, b) {op, (ep) | (uint64)(n) << 8, b}

static void unpack(uint8 *bytes, uint64 word, unsigned size)
{
	for (unsigned i = 0; i < size; i++) {
		bytes[i] = (uint8)(word >> (i * 8));
	}
}

static void bytes_given(const uint8 *data, unsigned size)
{
	for (unsigned i = 0; i < size; i++) {
		part_output('d', data[i]);
	}
}

static void frame_given(uint64 from, uint64 length, uint64 line, uint8 byte)
{
	part_output('f', from);
	part_output('l', length);
	part_output('s', line);
	part_output('b', byte);
}

/* The target and the other end of the bus */
static const AthrillDeviceModelOps *const model = &athrill_device_usb_acm_model;

typedef struct {
	void *part;
	AthrillDeviceUsbDevice *usb;
	const AthrillDeviceBusListenerOps *listener;
	void *receiver;
	unsigned config;
	uint64 now;
	uint32 state;
} World;

static uint64 frequency(void *context)
{
	return rates[((World *)context)->config];
}

static uint64 clock_now(void *context)
{
	part_touch();
	return ((World *)context)->now;
}

static sint32 attach(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *ops, void *receiver)
{
	World *w = context;
	if (kind != ATHRILL_DEVICE_BUS_SERIAL || !ops || !ops->received) {
		part_fail("expected a serial listener");
	}
	w->listener = ops;
	w->receiver = receiver;
	return w->config != NO_BUS;
}

static uint64 book(void *context, uint64 from, uint64 length, const AthrillDeviceBusFrame *frame)
{
	const AthrillDeviceBusSerial *s = &frame->as.serial;
	if (((World *)context)->config == NO_BUS || frame->size != 1 || s->is_break) {
		part_fail("expected a single character on a bus");
	}
	frame_given(from, length, LINE(s->baud, s->stop_half_bits - 2, s->parity, s->data_bits), frame->data[0]);
	return 1;
}

static void bus_state(void *context, uint32 state)
{
	World *w = context;
	if (w->config == NO_BUS || state > ATHRILL_DEVICE_BUS_CAN_RECEIVE) {
		part_fail("unexpected change of the bus state");
	}
	part_output('p', w->state);
	w->state = state;
	part_output('r', state);
	/* A listener can look back into the device at this point. */
	part_output('t', part_saved(w, "busy_until", UINT64_MAX));
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .time_frequency_hz = frequency, .time_now = clock_now
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .bus_connect = attach, .bus_submit = book, .bus_set_state = bus_state
	};
	static const AthrillDeviceNode node = {.path = "/usb/serial@2"};
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (!w) {
		part_fail("no memory");
	}
	w->config = config;
	AthrillDeviceCreateArgs create = {&target, w, &node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->part) || model->connect(w->part, &connect) || model->reset(w->part)) {
		part_fail("cannot start the adapter");
	}
	w->usb = model->usb_device(w->part);
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->part);
	free(w);
}

static void *instance(void *world)
{
	return ((World *)world)->part;
}

static void carry(void *from, void *to)
{
	((World *)to)->state = ((World *)from)->state;
}

static void arrive(World *w, const PartEvent *event)
{
	uint8 byte = (uint8)event->a;
	uint64 line = event->b;
	AthrillDeviceBusFrame frame = {
		.data = &byte, .size = event->a <= UINT8_MAX,
		.as.serial = {(uint32)line, (uint8)(line >> 48), (uint8)(line >> 40), (uint8)(2 + (uint8)(line >> 32)), 0}
	};
	w->listener->received(w->receiver, w->now, &frame);
}

static uint64 call(void *world, const PartEvent *event, uint64 clock)
{
	World *w = world;
	AthrillDeviceUsbDevice *usb = w->usb;
	uint8 packet[80];
	uint8 ep = (uint8)event->a;
	uint32 size = (uint32)(event->a >> 8);
	w->now = clock;
	switch (event->op) {
	case USB_RESET:
		usb->reset(usb);
		return 0;
	case MACHINE_RESET:
		return model->reset(w->part);
	case ADDRESS:
		return usb->address(usb);
	case SETUP:
		unpack(packet, event->b, 8);
		return usb->setup(usb, packet);
	case IN: {
		memset(packet, 0xee, sizeof(packet));
		sint32 result = usb->in(usb, ep, packet, size, clock / 1000);
		if (result > 0) {
			bytes_given(packet, (unsigned)result);
		}
		return result;
	}
	case OUT:
		if (ep == 0) {
			unpack(packet, event->b, 8);
		} else {
			for (unsigned i = 0; i < size; i++) {
				packet[i] = (uint8)(event->b + i);
			}
		}
		return usb->out(usb, ep, packet, size, clock / 1000);
	case ARRIVAL:
		arrive(w, event);
		return 0;
	}
	part_fail("unknown event");
	return 0;
}

/* The request table in §3. The width of a descriptor request may vary. */
enum { IDLE, GIVES, WANTS, DONE };
enum { BAD, STATUS, HALT, ADDRESS_SET, DEVICE, CONFIGURATION, CONFIG_GET, CONFIG_SET,
	INTERFACE_GET, INTERFACE_SET, LINE_SET, LINE_GET, CONTROL_SET };
typedef struct {
	unsigned type, request, value, index, length;
} Request;

static Request decode(uint64 word)
{
	return (Request){(uint8)word, (uint8)(word >> 8), (uint16)(word >> 16), (uint16)(word >> 32),
		(uint16)(word >> 48)};
}

static int endpoint(unsigned index)
{
	for (unsigned i = 0; i < PART_COUNT(endpoints); i++) {
		if (endpoints[i] == index) {
			return (int)i;
		}
	}
	return -1;
}

static unsigned operation(Request r, std_bool configured)
{
	const unsigned op = r.type << 8 | r.request;
	const std_bool device = r.index == 0;
	const std_bool interface = configured && r.index < 2;
	const std_bool port = configured && endpoint(r.index) >= 0;
	if (op == 0x0005 && device && !r.length && r.value < 128) {
		return ADDRESS_SET;
	}
	if (op == 0x0009 && device && !r.length && r.value <= 1) {
		return CONFIG_SET;
	}
	if (op == 0x8006 && device && r.length) {
		return r.value == 0x100 ? DEVICE : r.value == 0x200 ? CONFIGURATION : BAD;
	}
	if (op == 0x2122 && configured && device && !r.length) {
		return CONTROL_SET;
	}
	if (r.value) {
		return BAD;
	}
	if (r.length == 2 && ((op == 0x8000 && device) || (op == 0x8100 && interface) ||
		(op == 0x8200 && (device || r.index == 0x80 || port)))) {
		return STATUS;
	}
	if ((op == 0x0201 || op == 0x0203) && port && !r.length) {
		return HALT;
	}
	if (op == 0x8008 && device && r.length == 1) {
		return CONFIG_GET;
	}
	if (op == 0x810a && interface && r.length == 1) {
		return INTERFACE_GET;
	}
	if (op == 0x010b && interface && !r.length) {
		return INTERFACE_SET;
	}
	if (configured && device && r.length == 7) {
		return op == 0x2120 ? LINE_SET : op == 0xa121 ? LINE_GET : BAD;
	}
	return BAD;
}

static const uint8 device[] = {
	0x12, 1, 0, 2, 2, 0, 0, 8, 0, 0, 2, 0, 0, 1, 0, 0, 0, 1
};
static const uint8 config[] = {
	9, 2, 0x43, 0, 2, 1, 0, 0x80, 0x32,
	9, 4, 0, 0, 1, 2, 2, 0, 0,
	5, 0x24, 0, 0x20, 1,
	5, 0x24, 1, 0, 1,
	4, 0x24, 2, 2,
	5, 0x24, 6, 0, 1,
	7, 5, 0x81, 3, 0x10, 0, 0x10,
	9, 4, 1, 0, 2, 0x0a, 0, 0, 0,
	7, 5, 2, 2, 0x40, 0, 0,
	7, 5, 0x82, 2, 0x40, 0, 0
};

static unsigned reply_length(unsigned op, unsigned length)
{
	if (op == DEVICE && length > sizeof(device)) {
		return sizeof(device);
	}
	if (op == CONFIGURATION && length > sizeof(config)) {
		return sizeof(config);
	}
	return length;
}

/* X, with the line in its seven-byte form and the queue in its reading order. */
typedef struct {
	unsigned setting, address, control, stage, sent;
	uint64 line, busy_until;
	std_bool configured, halted[3], zero, notice, overrun, missing, mismatch, full;
	Request rq;
	uint8 data[7], rx[CAPACITY];
	unsigned count;
} F;

static void start(void *context, unsigned setting)
{
	*(F *)context = (F){.setting = setting, .line = DEFAULT};
}

static std_bool listens(const F *f)
{
	return f->configured && (f->control & 1);
}

static void listening_change(const F *f, std_bool before)
{
	if (f->setting != NO_BUS && before != listens(f)) {
		L(B01);
		part_output('p', before);
		part_output('r', listens(f));
		part_output('t', f->busy_until);
	}
}

static void reset_part(F *f, unsigned op)
{
	std_bool before = listens(f);
	if (op == MACHINE_RESET) {
		L(Z02);
		f->busy_until = 0;
	}
	L(Z01);
	*f = (F){.setting = f->setting, .line = DEFAULT, .busy_until = f->busy_until,
		.missing = f->missing, .mismatch = f->mismatch, .full = f->full};
	listening_change(f, before);
}

static void short_reply(F *f, unsigned op)
{
	if (op == LINE_GET) {
		unpack(f->data, f->line, 7);
	} else if (op == CONFIG_GET) {
		f->data[0] = f->configured;
	} else if (op == STATUS && endpoint(f->rq.index) >= 0) {
		f->data[0] = f->halted[endpoint(f->rq.index)];
	}
}

static void begin_request(F *f, uint64 packet)
{
	L(D02);
	f->rq = decode(packet);
	f->sent = 0;
	memset(f->data, 0, sizeof(f->data));
	unsigned op = operation(f->rq, f->configured);
	if (op == BAD) {
		L(D03);
		f->stage = IDLE;
	} else if (op == DEVICE || op == CONFIGURATION) {
		L(D04);
		f->stage = GIVES;
	} else if (f->rq.type & 0x80) {
		L(D05);
		f->stage = GIVES;
		short_reply(f, op);
	} else if (op == LINE_SET) {
		L(D06);
		f->stage = WANTS;
	} else {
		L(D07);
		f->stage = DONE;
	}
}

static int apply_line(F *f)
{
	const uint8 *d = f->data;
	if (!(d[0] || d[1] || d[2] || d[3]) || d[4] > 2 || d[5] > 2 || d[6] < 5 || d[6] > 8) {
		L(W05);
		return STALL;
	}
	L(W06);
	f->line = 0;
	for (unsigned i = 0; i < 7; i++) {
		f->line |= (uint64)d[i] << (i * 8);
	}
	return 0;
}

static int apply_write(F *f)
{
	Request r = f->rq;
	std_bool before = listens(f);
	switch (operation(r, f->configured)) {
	case ADDRESS_SET:
		L(W01);
		f->address = r.value;
		f->configured = FALSE;
		break;
	case CONFIG_SET:
		L(W02);
		f->configured = r.value;
		f->notice = f->configured;
		memset(f->halted, 0, sizeof(f->halted));
		break;
	case HALT:
		L(W03);
		f->halted[endpoint(r.index)] = r.request == 3;
		break;
	case INTERFACE_SET:
		L(W04);
		for (unsigned i = 0; i < PART_COUNT(endpoints); i++) {
			if ((i != NOTICE) == r.index) {
				f->halted[i] = FALSE;
			}
		}
		break;
	case LINE_SET:
		return apply_line(f);
	case CONTROL_SET:
		L(W07);
		if ((r.value & 1) && !(f->control & 1)) {
			f->count = 0;
			f->zero = FALSE;
		}
		f->control = r.value & 3;
		break;
	default:
		part_fail("no write at status");
	}
	listening_change(f, before);
	return 0;
}

static int give_reply(F *f, unsigned size)
{
	L(D08);
	unsigned op = operation(f->rq, f->configured);
	const uint8 *reply = op == DEVICE ? device : op == CONFIGURATION ? config : f->data;
	unsigned left = reply_length(op, f->rq.length) - f->sent;
	unsigned count = size < left ? size : left;
	bytes_given(reply + f->sent, count);
	f->sent += count;
	return (int)count;
}

static int control_packet(F *f, const PartEvent *event, unsigned size)
{
	if (f->stage == GIVES && event->op == IN) {
		return give_reply(f, size);
	}
	if (f->stage == GIVES && event->op == OUT && size == 0) {
		L(D09);
		f->stage = IDLE;
		f->sent = 0;
		return 0;
	}
	if (f->stage == WANTS && event->op == OUT && size == 7) {
		L(D10);
		unpack(f->data, event->b, 7);
		f->stage = DONE;
		return 7;
	}
	if (f->stage == DONE && event->op == IN) {
		L(D11);
		f->stage = IDLE;
		return apply_write(f);
	}
	L(D12);
	return STALL;
}

static int to_bus(F *f, const PartEvent *event, unsigned size, uint64 clock)
{
	if (!size) {
		L(T00);
		return 0;
	}
	if (f->setting == NO_BUS) {
		L(T01);
		f->missing = TRUE;
		return (int)size;
	}
	L(T02);
	uint8 coding[7];
	unpack(coding, f->line, 7);
	unsigned halves = 4 + 2 * coding[6] + 2 * (coding[5] != 0) + coding[4];
	uint64 rate = rates[f->setting];
	uint64 length = rate * halves / (2ULL * (uint32)f->line);
	uint64 wait = f->busy_until > clock ? f->busy_until - clock : 0;
	if (wait >= 64 * length && wait * 500 >= rate) {
		L(T03);
		return NAK;
	}
	L(T04);
	uint64 from = clock + wait;
	f->busy_until = from + size * length;
	for (unsigned i = 0; i < size; i++) {
		L(T05);
		uint8 value = (uint8)((event->b + i) % (1U << coding[6]));
		frame_given(from + i * length, length, f->line, value);
	}
	return (int)size;
}

static void from_bus(F *f, const PartEvent *event)
{
	if (!listens(f) || event->a > UINT8_MAX) {
		L(R01);
		return;
	}
	uint64 mine = 100ULL * (uint32)f->line;
	uint64 theirs = (uint32)event->b;
	if ((f->line >> 40) != (event->b >> 40) || mine < 97 * theirs || mine > 103 * theirs) {
		L(R02);
		f->mismatch = TRUE;
	} else if (f->count == CAPACITY) {
		L(R03);
		f->full = TRUE;
		f->overrun = TRUE;
	} else {
		L(R04);
		f->rx[f->count++] = (uint8)event->a;
		f->zero = FALSE;
	}
}

static int bulk_in(F *f, unsigned size)
{
	if (f->count) {
		L(R05);
		unsigned n = size < PACKET ? size : PACKET;
		if (n > f->count) {
			n = f->count;
		}
		bytes_given(f->rx, n);
		f->count -= n;
		memmove(f->rx, f->rx + n, f->count);
		f->zero = n == PACKET && !f->count;
		return (int)n;
	}
	if (f->zero) {
		L(R06);
		f->zero = FALSE;
		return 0;
	}
	L(R07);
	return NAK;
}

static int notify(F *f, unsigned size)
{
	if (size < 10) {
		L(N01);
		return STALL;
	}
	if (!f->notice && !f->overrun) {
		L(N02);
		return NAK;
	}
	L(N03);
	uint8 packet[] = {0xa1, 0x20, 0, 0, 0, 0, 2, 0, f->overrun ? 67 : 3, 0};
	bytes_given(packet, sizeof(packet));
	f->notice = FALSE;
	f->overrun = FALSE;
	return 10;
}

static int packet(F *f, const PartEvent *event, uint64 clock)
{
	unsigned ep = (uint8)event->a;
	unsigned size = (unsigned)(event->a >> 8);
	if (!ep) {
		return control_packet(f, event, size);
	}
	int port = endpoint(ep | (event->op == IN ? 0x80 : 0));
	if (ep > 2 || port < 0 || !f->configured || f->halted[port] || (port == TO_LINE && size > PACKET)) {
		L(E01);
		return STALL;
	}
	if (port == NOTICE) {
		return notify(f, size);
	}
	if (port == FROM_LINE) {
		return bulk_in(f, size);
	}
	return to_bus(f, event, size, clock);
}

static uint64 formula(void *context, const PartEvent *event, uint64 clock, unsigned known)
{
	F *f = context;
	(void)known;
	switch (event->op) {
	case USB_RESET:
	case MACHINE_RESET:
		reset_part(f, event->op);
		return 0;
	case ADDRESS:
		L(D01);
		return f->address;
	case SETUP:
		begin_request(f, event->b);
		return 8;
	case ARRIVAL:
		from_bus(f, event);
		return 0;
	default:
		return packet(f, event, clock);
	}
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

/* The order of the fields of version 1. */
static void x(const void *context, PartX *out)
{
	const F *f = context;
	uint8 coding[7];
	unpack(coding, f->line, 7);
	part_x(out, "address", f->address);
	part_x(out, "configured", f->configured);
	part_x(out, "line.baud", (uint32)f->line);
	part_x(out, "line.data_bits", coding[6]);
	part_x(out, "line.parity", coding[5]);
	part_x(out, "line.stop_half_bits", coding[4] + 2);
	part_x(out, "control", f->control);
	for (unsigned i = 0; i < PART_COUNT(endpoints); i++) {
		part_x(out, "halted", f->halted[i]);
	}
	part_x(out, "notify", f->notice);
	part_x(out, "overrun", f->overrun);
	part_x(out, "busy_until", f->busy_until);
	part_x(out, "count", f->count);
	for (unsigned i = 0; i < f->count; i++) {
		part_x(out, "fifo", f->rx[i]);
	}
	part_x(out, "empty_packet", f->zero);
	part_x(out, "warned_line", f->mismatch);
	part_x(out, "warned_full", f->full);
	part_x(out, "warned_missing", f->missing);
	part_x(out, "type", f->rq.type);
	part_x(out, "request", f->rq.request);
	part_x(out, "value", f->rq.value);
	part_x(out, "index", f->rq.index);
	part_x(out, "length", f->rq.length);
	part_x(out, "stage", f->stage);
	part_x(out, "sent", f->sent);
	part_x_bytes(out, "data", f->data, sizeof(f->data));
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)clock;
	uint64 bits = part_value(saved, "line.data_bits");
	uint64 stops = part_value(saved, "line.stop_half_bits");
	uint64 count = part_value(saved, "count");
	uint64 stage = part_value(saved, "stage");
	uint64 sent = part_value(saved, "sent");
	Request r = {part_value(saved, "type"), part_value(saved, "request"), part_value(saved, "value"),
		part_value(saved, "index"), part_value(saved, "length")};
	unsigned op = operation(r, part_value(saved, "configured"));
	PART_CHECK(part_value(saved, "address") < 128, "C01");
	PART_CHECK(part_value(saved, "line.baud") != 0, "C02");
	PART_CHECK(bits >= 5 && bits <= 8, "C03");
	PART_CHECK(part_value(saved, "line.parity") <= 2, "C04");
	PART_CHECK(stops >= 2 && stops <= 4, "C05");
	PART_CHECK(count <= CAPACITY, "C06");
	PART_CHECK(part_value(saved, "control") <= 3, "C07");
	PART_CHECK(stage != GIVES || (op != BAD && (r.type & 0x80)), "C08");
	PART_CHECK(stage != WANTS || op == LINE_SET, "C09");
	PART_CHECK(stage != DONE || (op != BAD && !(r.type & 0x80)), "C10");
	PART_CHECK(stage != GIVES || sent <= reply_length(op, r.length), "C11");
	PART_CHECK(stage == GIVES || !sent, "C12");
	PART_CHECK(!count || !part_value(saved, "empty_packet"), "C13");
	PART_CHECK(stage <= DONE, "C14");
	PART_CHECK(f->setting != NO_BUS || (!count && !part_value(saved, "busy_until")), "C15");
}

#define ASK(t, r, v, i, n) {0, {SETUP, 0, RQ(t, r, v, i, n)}, 8, ""}
#define GET(ep, n, result, bytes) {0, IO(IN, ep, n, 0), result, bytes}
#define PUT(ep, n, data, result, outputs) {0, IO(OUT, ep, n, data), result, outputs}
#define STATUS_IN GET(0, 0, 0, "")
#define STATUS_OUT PUT(0, 0, 0, 0, "")
#define COMMAND(t, r, v, i) ASK(t, r, v, i, 0), STATUS_IN
#define CONFIGURE COMMAND(0, 9, 1, 0)
#define CONTROL(v, outputs) ASK(0x21, 0x22, v, 0, 0), GET(0, 0, 0, outputs)
#define CODING(line) ASK(0x21, 0x20, 0, 0, 7), PUT(0, 7, line, 7, "")
#define CHANGE(line) CODING(line), STATUS_IN
#define BAD_LINE(line) CODING(line), GET(0, 0, STALL, "")
#define READ_LINE(bytes) ASK(0xa1, 0x21, 0, 0, 7), GET(0, 7, 7, bytes), STATUS_OUT
#define HALTED(ep, bytes) ASK(0x82, 0, 0, ep, 2), GET(0, 2, 2, bytes), STATUS_OUT
#define NOTICE_IN(bits) GET(1, 16, 10, "d161 d32 d0 d0 d0 d0 d2 d0 d" #bits " d0")
#define ARRIVE(byte, line) {0, {ARRIVAL, byte, line}, 0, ""}
#define READY CONFIGURE, CONTROL(3, "p0 r1 t0")
#define EMPTY GET(2, 64, NAK, "")
#define MORE GET(2, 64, 64, NULL)
#define RESET_USB(outputs) {0, {USB_RESET, 0, 0}, 0, outputs}
#define RESET_MACHINE(outputs) {0, {MACHINE_RESET, 0, 0}, 0, outputs}
#define AT_ADDRESS(n) {0, {ADDRESS, 0, 0}, n, ""}
#define IDLE_LINE "d0 d194 d1 d0 d0 d0 d8"

static const PartStep f01[] = {
	AT_ADDRESS(0), ASK(0x80, 6, 0x100, 0, 255), GET(0, 8, 8, "d18 d1 d0 d2 d2 d0 d0 d8"),
	GET(0, 8, 8, "d0 d0 d2 d0 d0 d1 d0 d0"), GET(0, 8, 2, "d0 d1"), GET(0, 1, 0, ""), STATUS_OUT,
	ASK(0x80, 6, 0x200, 0, 67), GET(0, 8, 8, "d9 d2 d67 d0 d2 d1 d0 d128"),
	GET(0, 8, 8, "d50 d9 d4 d0 d0 d1 d2 d2"), GET(0, 64, 51, NULL), STATUS_OUT,
	ASK(0, 5, 7, 0, 0), AT_ADDRESS(0), STATUS_IN, AT_ADDRESS(7),
	ASK(0x80, 8, 0, 0, 1), GET(0, 1, 1, "d0"), STATUS_OUT, CONFIGURE,
	ASK(0x80, 8, 0, 0, 1), GET(0, 1, 1, "d1"), STATUS_OUT,
	ASK(0x81, 10, 0, 1, 1), GET(0, 1, 1, "d0"), STATUS_OUT
};

static const PartStep f02[] = {
	CONFIGURE, COMMAND(2, 3, 0, 0x81), COMMAND(2, 3, 0, 0x02), COMMAND(2, 3, 0, 0x82),
	HALTED(0x81, "d1 d0"), HALTED(2, "d1 d0"), HALTED(0x82, "d1 d0"),
	GET(1, 16, STALL, ""), PUT(2, 1, 55, STALL, ""), GET(2, 64, STALL, ""),
	COMMAND(2, 1, 0, 2), HALTED(2, "d0 d0"), PUT(2, 0, 0, 0, ""),
	COMMAND(2, 3, 0, 2), COMMAND(1, 11, 0, 1), HALTED(0x82, "d0 d0"), HALTED(2, "d0 d0"),
	HALTED(0x81, "d1 d0"), COMMAND(1, 11, 0, 0), HALTED(0x81, "d0 d0"),
	GET(1, 9, STALL, ""), NOTICE_IN(3), GET(1, 10, NAK, ""), GET(1, 9, STALL, ""),
	COMMAND(2, 3, 0, 0x81), CONFIGURE, NOTICE_IN(3), GET(1, 10, NAK, ""),
	COMMAND(0, 9, 0, 0), GET(1, 10, STALL, "")
};

static const PartStep f03[] = {
	GET(0, 0, STALL, ""), PUT(2, 1, 0, STALL, ""), GET(2, 64, STALL, ""),
	ASK(0xa1, 0x21, 0, 0, 7), GET(0, 7, STALL, ""), ASK(0x21, 0x20, 0, 0, 7), PUT(0, 7, SLOW, STALL, ""),
	ASK(0x80, 6, 0x300, 0, 8), GET(0, 8, STALL, ""), ASK(0, 5, 128, 0, 0), GET(0, 0, STALL, ""),
	ASK(0, 9, 2, 0, 0), GET(0, 0, STALL, ""), ASK(0, 5, 127, 0, 0), PUT(0, 0, 0, STALL, ""),
	ASK(0x80, 6, 0x100, 0, 8), PUT(0, 1, 1, STALL, ""), GET(0, 4, 4, "d18 d1 d0 d2"), STATUS_OUT,
	GET(0, 4, STALL, ""), AT_ADDRESS(0), CONFIGURE, PUT(1, 1, 0, STALL, ""), GET(3, 1, STALL, ""),
	PUT(2, 65, 0, STALL, ""), ASK(0x21, 0x20, 0, 0, 7), PUT(0, 6, SLOW, STALL, ""), GET(0, 0, STALL, ""),
	PUT(0, 7, SLOW, 7, ""), READ_LINE(IDLE_LINE), ASK(0xa1, 0x21, 0, 1, 7), GET(0, 7, STALL, ""),
	ASK(0x21, 0x22, 1, 0, 1), GET(0, 0, STALL, ""), ASK(0x21, 0x23, 0, 0, 0), GET(0, 0, STALL, ""),
	ASK(0x82, 0, 0, 0x83, 2), GET(0, 2, STALL, ""), ASK(0x81, 0, 0, 1, 2), GET(0, 2, 2, "d0 d0"), STATUS_OUT,
	HALTED(0x80, "d0 d0"), HALTED(0, "d0 d0"), ASK(0x80, 0, 0, 0, 2), GET(0, 2, 2, "d0 d0"), STATUS_OUT
};

static const PartStep f04[] = {
	CONFIGURE, READ_LINE(IDLE_LINE), CODING(SLOW), PUT(2, 1, 255, 1, "f0 l1041 s2251799813800448 b255"),
	STATUS_IN, READ_LINE("d128 d37 d0 d0 d2 d2 d7"),
	BAD_LINE(LINE(0, 0, 0, 8)), BAD_LINE(LINE(1, 0, 0, 4)), BAD_LINE(LINE(1, 0, 0, 9)),
	BAD_LINE(LINE(1, 0, 3, 8)), BAD_LINE(LINE(1, 3, 0, 8)), READ_LINE("d128 d37 d0 d0 d2 d2 d7"),
	CONTROL(2, ""), ARRIVE(7, SLOW), EMPTY, CONTROL(3, "p0 r1 t1041"), ARRIVE(8, SLOW),
	CONTROL(1, ""), GET(2, 8, 1, "d8"), CONTROL(0, "p1 r0 t1041"), CONTROL(0xff, "p0 r1 t1041"),
	ASK(0, 5, 42, 0, 0), GET(0, 0, 0, "p1 r0 t1041"), AT_ADDRESS(42), GET(2, 8, STALL, "")
};

static const PartStep f05[] = {
	READY, PUT(2, 64, 0xc0, 64, NULL), PUT(2, 1, 1, NAK, ""),
	{1, IO(OUT, 2, 64, 1), 64, NULL}, PUT(2, 1, 2, NAK, ""), RESET_USB("p1 r0 t133248"),
	CONFIGURE, READ_LINE(IDLE_LINE), PUT(2, 1, 3, NAK, ""), CONTROL(1, "p0 r1 t133248"),
	RESET_MACHINE("p1 r0 t0"), CONFIGURE, PUT(2, 1, 4, 1, "f1 l1041 s2251799813800448 b4")
};

#define BOOK_64 PUT(2, 64, 0, 64, NULL)
static const PartStep f06[] = {
	CONFIGURE, CHANGE(FAST), BOOK_64, BOOK_64, BOOK_64, BOOK_64, BOOK_64, BOOK_64, BOOK_64, BOOK_64, BOOK_64,
	PUT(2, 24, 0, 24, NULL), PUT(2, 1, 7, NAK, ""),
	{1, IO(OUT, 2, 1, 7), 1, "f24000 l40 s2251799816685248 b7"},
	CHANGE(SLOW), {24040, IO(OUT, 2, 1, 255), 1, "f24041 l13750 s1972532450174336 b127"},
	CHANGE(HALF), PUT(2, 1, 255, 1, "f37791 l10625 s1408478690157952 b31")
};

#define EIGHT(n) ARRIVE(n, DEFAULT), ARRIVE(n+1, DEFAULT), ARRIVE(n+2, DEFAULT), ARRIVE(n+3, DEFAULT), \
	ARRIVE(n+4, DEFAULT), ARRIVE(n+5, DEFAULT), ARRIVE(n+6, DEFAULT), ARRIVE(n+7, DEFAULT)
#define SIXTY_FOUR(n) EIGHT(n), EIGHT(n+8), EIGHT(n+16), EIGHT(n+24), EIGHT(n+32), EIGHT(n+40), EIGHT(n+48), EIGHT(n+56)
static const PartStep f07[] = {
	ARRIVE(1, DEFAULT), CONFIGURE, ARRIVE(2, DEFAULT), EMPTY, CONTROL(1, "p0 r1 t0"), ARRIVE(256, DEFAULT),
	ARRIVE(3, LINE(9600, 0, 0, 8)), ARRIVE(4, LINE(115200, 0, 1, 8)), ARRIVE(5, LINE(115200, 0, 0, 7)), EMPTY,
	CHANGE(LINE(99910, 0, 0, 8)), ARRIVE(6, LINE(97000, 2, 0, 8)), ARRIVE(7, LINE(96999, 0, 0, 8)),
	CHANGE(LINE(94090, 0, 0, 8)), ARRIVE(8, LINE(97000, 1, 0, 8)), ARRIVE(9, LINE(97001, 0, 0, 8)),
	GET(2, 1, 1, "d6"), CHANGE(DEFAULT), ARRIVE(10, DEFAULT), GET(2, 0, 0, ""), GET(2, 8, 2, "d8 d10"),
	ARRIVE(11, DEFAULT), CONTROL(0, "p1 r0 t0"), ARRIVE(12, DEFAULT), CONTROL(1, "p0 r1 t0"), EMPTY,
	SIXTY_FOUR(1), GET(2, 80, 64, NULL), GET(2, 1, 0, ""), EMPTY,
	SIXTY_FOUR(1), MORE, ARRIVE(65, DEFAULT), GET(2, 64, 1, "d65"), EMPTY,
	SIXTY_FOUR(1), ARRIVE(65, DEFAULT), MORE, GET(2, 64, 1, "d65"), EMPTY, RESET_USB("p1 r0 t0")
};

#define BLOCK SIXTY_FOUR(0), SIXTY_FOUR(64), SIXTY_FOUR(128), SIXTY_FOUR(192)
static const PartStep f08[] = {
	READY, NOTICE_IN(3), EIGHT(1), GET(2, 8, 8, "d1 d2 d3 d4 d5 d6 d7 d8"),
	BLOCK, BLOCK, BLOCK, BLOCK, ARRIVE(1, DEFAULT), ARRIVE(2, DEFAULT),
	GET(1, 9, STALL, ""), NOTICE_IN(67), GET(1, 16, NAK, ""),
	MORE, MORE, MORE, MORE, MORE, MORE, MORE, MORE, MORE, MORE, MORE, MORE, MORE, MORE, MORE, MORE,
	GET(2, 64, 0, ""), EMPTY, RESET_MACHINE("p1 r0 t0")
};

static const PartStep f09[] = {
	CONFIGURE, CONTROL(1, ""), PUT(2, 0, 0, 0, ""), PUT(2, 64, 0, 64, ""),
	PUT(2, 1, 0, 1, ""), RESET_MACHINE(""), CONFIGURE, PUT(2, 1, 0, 1, "")
};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", STANDARD, f01), PART_SCRIPT("F02", STANDARD, f02), PART_SCRIPT("F03", STANDARD, f03),
	PART_SCRIPT("F04", STANDARD, f04), PART_SCRIPT("F05", STANDARD, f05), PART_SCRIPT("F06", STANDARD, f06),
	PART_SCRIPT("F07", STANDARD, f07), PART_SLOW_SCRIPT("F08", STANDARD, f08), PART_SCRIPT("F09", NO_BUS, f09)
};

static std_bool giving(const void *context)
{
	return ((const F *)context)->stage == GIVES;
}

static std_bool wanting(const void *context)
{
	return ((const F *)context)->stage == WANTS;
}

static std_bool writing(const void *context)
{
	const F *f = context;
	return f->stage == DONE && f->rq.request == 3;
}

static std_bool short_read(const void *context)
{
	const F *f = context;
	return f->stage == GIVES && f->rq.request == 0x21 && f->sent == 0;
}

static std_bool idle(const void *context)
{
	return ((const F *)context)->stage == IDLE;
}

static std_bool any(const void *context)
{
	(void)context;
	return TRUE;
}

static std_bool receiving(const void *context)
{
	const F *f = context;
	return listens(f) && f->count > 0;
}

static std_bool without_bus(const void *context)
{
	return ((const F *)context)->setting == NO_BUS;
}

static const PartBad bad[] = {
	{"C01", "address", 128, any}, {"C02", "line.baud", 0, any},
	{"C03", "line.data_bits", 4, any}, {"C03", "line.data_bits", 9, any},
	{"C04", "line.parity", 3, receiving}, {"C05", "line.stop_half_bits", 1, any},
	{"C05", "line.stop_half_bits", 5, any}, {"C06", "count", 1025, any},
	{"C07", "control", 4, any}, {"C08", "request", 0xff, giving}, {"C09", "index", 1, wanting},
	{"C10", "index", 0xff, writing}, {"C11", "sent", 8, short_read}, {"C12", "sent", 1, idle},
	{"C13", "empty_packet", 1, receiving}, {"C14", "stage", 4, any},
	{"C15", "busy_until", 1, without_bus}, {"C15", "count", 1, without_bus}
};

static const PartNeedless needless[] = {
	{"limit address", "only returned to the host"},
	{"limit line.stop_half_bits", "only used for the time and the line on the bus"},
	{"limit control", "only its low two bits are used"},
	{"limit stage", "the request check also refuses a stage outside the table"},
	{"limit sent", "the request check also bounds the position in the reply"},
	{"refuse an impossible USB serial FIFO", "the next read takes data first and sets the flag anew"}
};

static std_bool descriptor_part(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;
	(void)last;
	(void)clock;
	unsigned op = operation(f->rq, f->configured);
	return (op == DEVICE || op == CONFIGURATION) && f->sent && f->sent < reply_length(op, f->rq.length);
}

static std_bool short_part(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;
	(void)last;
	(void)clock;
	return f->stage == GIVES && f->rq.request == 0x21 && f->sent && f->sent < 7;
}

static std_bool address_pending(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;
	(void)last;
	(void)clock;
	return f->stage == DONE && f->rq.request == 5;
}

static std_bool coding_pending(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;
	(void)last;
	(void)clock;
	return f->rq.request == 0x20 && (f->stage == DONE || f->stage == WANTS);
}

static std_bool halted(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;
	(void)last;
	(void)clock;
	return f->halted[0] && f->halted[1] && f->halted[2];
}

static std_bool changed(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;
	(void)last;
	(void)clock;
	return listens(f) && f->control == 3 && f->line != DEFAULT;
}

static std_bool booked(const void *context, const PartEvent *last, uint64 clock)
{
	return last->op == USB_RESET && ((const F *)context)->busy_until > clock;
}

static std_bool partial(const void *context, const PartEvent *last, uint64 clock)
{
	(void)clock;
	return last->op == ARRIVAL && ((const F *)context)->count == 2;
}

static std_bool empty_packet(const void *context, const PartEvent *last, uint64 clock)
{
	(void)last;
	(void)clock;
	return ((const F *)context)->zero;
}

static std_bool overrun(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;
	(void)last;
	(void)clock;
	return f->overrun && f->count == CAPACITY;
}

static std_bool warned(const void *context, const PartEvent *last, uint64 clock)
{
	const F *f = context;
	(void)last;
	(void)clock;
	return f->missing || f->mismatch || f->full;
}

static const PartMoment moments[] = {
	{"S01", descriptor_part}, {"S02", short_part}, {"S03", address_pending}, {"S04", coding_pending},
	{"S05", halted}, {"S06", changed}, {"S07", booked}, {"S08", partial}, {"S09", empty_packet},
	{"S10", overrun}, {"S11", warned}
};

static PartEvent random_setup(PartRandom *random)
{
	static const uint64 requests[] = {
		RQ(0x80, 6, 0x100, 0, 18), RQ(0x80, 6, 0x200, 0, 255), RQ(0x80, 6, 0x200, 0, 9),
		RQ(0, 5, 127, 0, 0), RQ(0, 9, 0, 0, 0), RQ(0, 9, 1, 0, 0), RQ(0x80, 8, 0, 0, 1),
		RQ(0x80, 0, 0, 0, 2), RQ(0x81, 0, 0, 1, 2), RQ(0x82, 0, 0, 0x80, 2),
		RQ(0x82, 0, 0, 0x82, 2), RQ(0x81, 10, 0, 0, 1), RQ(1, 11, 0, 1, 0), RQ(1, 11, 0, 0, 0),
		RQ(2, 1, 0, 0x82, 0), RQ(2, 3, 0, 0x81, 0), RQ(2, 3, 0, 2, 0), RQ(2, 3, 0, 0x82, 0),
		RQ(0x21, 0x22, 0, 0, 0), RQ(0x21, 0x22, 1, 0, 0), RQ(0x21, 0x22, 3, 0, 0),
		RQ(0xa1, 0x21, 0, 0, 7), RQ(0x21, 0x20, 0, 0, 7), RQ(0x21, 0x20, 0, 0, 7),
		RQ(0x21, 0x20, 0, 0, 7), RQ(0x21, 0x20, 0, 0, 7)
	};
	uint64 rq = PART_PICK(random, requests);
	if (part_random(random, 6) == 0) {
		unsigned bit = part_random(random, 64);
		rq ^= 1ULL << bit;
	}
	return (PartEvent){SETUP, 0, rq};
}

static PartEvent random_control(PartRandom *random, const F *f)
{
	static const uint64 lines[] = {
		DEFAULT, SLOW, FAST, HALF, LINE(1200, 1, 2, 6), LINE(0, 0, 0, 8), LINE(1, 0, 0, 9),
		LINE(1, 0, 3, 8), LINE(1, 3, 0, 8), LINE(1, 0, 0, 4)
	};
	static const unsigned rooms[] = {0, 1, 2, 7, 8, 8, 16, 67};
	if (f->stage == WANTS) {
		uint64 line = PART_PICK(random, lines);
		return (PartEvent)IO(OUT, 0, 7, line);
	}
	if (f->stage == GIVES) {
		if (f->sent && (f->sent == f->rq.length || part_random(random, 3) == 0)) {
			return (PartEvent)IO(OUT, 0, 0, 0);
		}
		unsigned room = PART_PICK(random, rooms);
		return (PartEvent)IO(IN, 0, room, 0);
	}
	return (PartEvent)IO(IN, 0, 0, 0);
}

static PartEvent random_arrival(PartRandom *random, const F *f)
{
	unsigned byte = part_random(random, 256);
	uint64 line = f->line;
	switch (part_random(random, 8)) {
	case 0:
		line = DEFAULT;
		break;
	case 1:
		line ^= (uint64)((uint8)(line >> 40) == 2 ? 2 : 1) << 40;
		break;
	case 2:
		line ^= (uint64)((uint8)(line >> 48) == 8 ? 15 : 1) << 48;
		break;
	case 3:
		byte = 256;
		break;
	}
	return (PartEvent){ARRIVAL, byte, line};
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const unsigned sizes[] = {0, 1, 2, 7, 8, 9, 10, 16, 63, 64, 64, 65, 80};
	const F *f = context;
	/* One run has a continuous stream, long enough to cross the end of the FIFO. */
	if (f->setting == FLOOD && !f->full) {
		unsigned byte = part_random(random, 256);
		return (PartEvent){ARRIVAL, byte, DEFAULT};
	}
	unsigned choice = part_random(random, 100);
	if (choice < 2) {
		return (PartEvent){USB_RESET, 0, 0};
	}
	if (choice < 4) {
		return (PartEvent){MACHINE_RESET, 0, 0};
	}
	if (choice < 6) {
		return (PartEvent){ADDRESS, 0, 0};
	}
	if (f->stage != IDLE && choice < 80) {
		return random_control(random, f);
	}
	if (!f->configured && choice < 55) {
		return (PartEvent){SETUP, 0, RQ(0, 9, 1, 0, 0)};
	}
	if (choice < 36) {
		return random_setup(random);
	}
	if (choice < 48 && !listens(f)) {
		return (PartEvent){SETUP, 0, RQ(0x21, 0x22, 3, 0, 0)};
	}
	if (choice < 65 && f->setting != NO_BUS) {
		return random_arrival(random, f);
	}
	unsigned size = PART_PICK(random, sizes);
	unsigned ep = part_random(random, 4);
	if (choice < 80) {
		return (PartEvent)IO(IN, ep, size, 0);
	}
	if (choice < 87) {
		return (PartEvent)IO(IN, 2, size, 0);
	}
	unsigned byte = part_random(random, 256);
	return (PartEvent)IO(OUT, choice < 92 ? ep : 2, size, byte);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 0, 0, 1, 40, 1041, 12000, 24000, 100000};
	static const PartStep begin[] = {CONFIGURE, CONTROL(3, NULL)};
	static const char *const each[] = {"halted", NULL};
	static const char *const checks[] = {"warned_line", "warned_full", "warned_missing", NULL};
	const PartCheck check = {
		.name = "usb-acm", .state = model->state, .configs = CONFIGS, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {ADDRESS, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.begin = begin, .begin_count = PART_COUNT(begin), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless), .each = each, .checks = checks,
		.runs = 8, .steps = 1100, .broken = 400
	};
	return part_check_main(&check, argc, argv);
}
