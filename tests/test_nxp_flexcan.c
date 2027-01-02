/* SPDX-License-Identifier: MIT */
/* docs/design/state/nxp-flexcan.md, whose numbers stand here. The bus is played by the test. */
#include "models.h"
#include "state_image.h"

enum { BASE = 0x401d8000, CLOCK = 80000000, TARGET = 576000000, IRQ = 154, BIT_CLOCKS = 576, REQUEST = 41 };
enum {
	MCR = 0x00, CTRL1 = 0x04, TIMER = 0x08, RXMGMASK = 0x10, RX14MASK = 0x14, RX15MASK = 0x18, ECR = 0x1c, ESR1 = 0x20,
	IMASK2 = 0x24, IMASK1 = 0x28, IFLAG2 = 0x2c, IFLAG1 = 0x30, CTRL2 = 0x34, RXFGMASK = 0x48, CBT = 0x50, MB = 0x80,
	RXIMR = 0x880, FDCTRL = 0xc00, FDCBT = 0xc04
};
#define FREEZE 0x50000000U
#define SOFTRST 0x02000000U
#define AEN 0x1000U
#define FDEN 0x800U
#define IRMQ 0x10000U
#define SRXDIS 0x20000U
#define WRNEN 0x200000U
#define LPRIOEN 0x2000U
#define LBUF 0x10U
#define LOM 0x8U
#define LPB 0x1000U
#define EACEN 0x10000U
#define RRS 0x20000U
#define MY_BITS 0x04290006U		/* PX4's 1 Mbit/s: 5 * 16 of 80 MHz */
#define EXTENDED 0x00600000U
#define REMOTE 0x00100000U
#define EMPTY 0x04000000U
#define INACTIVE 0x08000000U
#define ABORT 0x09000000U
#define DATA 0x0c000000U

typedef struct {
	uint64 from, length;
	AthrillDeviceBusFrame frame;
	uint8 data[64];
} Submitted;

typedef struct {
	AthrillDeviceNode node;
	void *instance;
	uint64 now, size, started;
	uint32 clock, calls, ticks, submits, cancels, states, state;
	sint32 bus;
	std_bool irq, handling, no_interrupt;
	Submitted last;
	const AthrillDeviceBusListenerOps *listener;
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_nxp_flexcan_model;

static sint32 region(void *context, uint32 n, uint64 *base, uint64 *size)
{
	*base = BASE;
	*size = ((World *)context)->size;
	return n ? -1 : 0;
}

static sint32 number(void *context, const char *name, uint32 index, uint32 *value)
{
	*value = ((World *)context)->clock;
	return strcmp(name, "clock-frequency") || index || !*value ? -1 : 0;
}

static sint32 interrupt(void *context, const char *name, uint32 n, AthrillDeviceIrqLine *line)
{
	line->value = IRQ;
	return name || n || ((World *)context)->no_interrupt ? -1 : 0;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	World *w = context;
	TEST_CHECK(line.value == IRQ);
	w->irq = high;
	w->calls++;
	return 0;
}

static std_bool active(void *context, AthrillDeviceIrqLine line)
{
	TEST_CHECK(line.value == IRQ);
	return ((World *)context)->handling;
}

static void wake(void *context) { ((World *)context)->ticks++; }
static uint64 now(void *context) { return ((World *)context)->now; }
static uint64 frequency(void *context) { (void)context; return TARGET; }

static sint32 join(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *listener, void *instance)
{
	World *w = context;
	TEST_CHECK(kind == ATHRILL_DEVICE_BUS_CAN && instance == w->instance);
	w->listener = listener;
	return w->bus;
}

static uint64 submit(void *context, uint64 from, uint64 length, const AthrillDeviceBusFrame *frame)
{
	World *w = context;
	w->last = (Submitted){.from = from, .length = length, .frame = *frame};
	if (frame->size) {
		memcpy(w->last.data, frame->data, frame->size);
	}
	return REQUEST + w->submits++;
}

static void cancel(void *context, uint64 request)
{
	World *w = context;
	TEST_CHECK(request == REQUEST + w->submits - 1U);
	w->cancels++;
}

static void listen(void *context, uint32 state)
{
	World *w = context;
	w->state = state;
	w->states++;
}

static uint64 frame_start(void *context) { return ((World *)context)->started; }

static const AthrillDeviceTargetOps target = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
	.irq_set = irq, .irq_is_active = active, .time_now = now, .time_frequency_hz = frequency
};
static const AthrillDeviceResourceOps resources = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources), .get_interrupt = interrupt, .request_tick = wake,
	.bus_connect = join, .bus_submit = submit, .bus_cancel = cancel, .bus_set_state = listen, .bus_frame_start = frame_start
};
static const AthrillDeviceNodeOps node_ops = {.get_reg = region, .get_u32 = number};

static void start(World *w, sint32 bus)
{
	*w = (World){.size = 0xc08, .clock = CLOCK, .bus = bus, .started = ATHRILL_DEVICE_NO_EVENT};
	w->node = (AthrillDeviceNode){.ops = &node_ops, .context = w};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	TEST_CHECK(!model->create(&create, &w->instance));
	TEST_CHECK(!model->connect(w->instance, &connect));
	TEST_CHECK(!model->reset(w->instance));
}

static void stop(World *w) { model->destroy(w->instance); }

static sint32 put_as(World *w, uint32 offset, uint32 size, uint32 value)
{
	return model->mmio->write(w->instance, BASE + offset, size, value);
}
static void put(World *w, uint32 offset, uint32 value) { TEST_CHECK(!put_as(w, offset, 4, value)); }

static uint32 get(World *w, uint32 offset)
{
	uint64 value = UINT64_MAX;
	TEST_CHECK(!model->mmio->read(w->instance, BASE + offset, 4, &value) && value <= UINT32_MAX);
	return (uint32)value;
}

static uint64 tick(World *w)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!model->tick(w->instance, w->now, &result));
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	return result.next_event_interval;
}

static uint32 cs(uint32 n) { return MB + 16U * n; }
static uint32 id(uint32 n) { return cs(n) + 4U; }
static uint32 data(uint32 n) { return cs(n) + 8U; }

/* Stopped, with 12 mailboxes, as the drivers begin. */
static void set_up(World *w, uint32 mcr, uint32 ctrl1, uint32 ctrl2)
{
	put(w, MCR, SOFTRST);
	put(w, MCR, FREEZE | mcr | 11U);
	put(w, CTRL1, ctrl1 | MY_BITS);
	put(w, CTRL2, ctrl2);
}

/* W01 M02: and 11 bits later it takes part. */
static void run(World *w)
{
	put(w, MCR, get(w, MCR) & ~0x10000000U);
	TEST_CHECK(tick(w) == 11U * BIT_CLOCKS);
	w->now += 11U * BIT_CLOCKS;
	(void)tick(w);
	TEST_CHECK(get(w, ESR1) & 0x40000U);
	w->started = w->now;			/* of the frames that arrive */
}

static void tell_chip(World *w, AthrillDeviceBusEventKind event)
{
	w->listener->send_event(w->instance, w->now, REQUEST + w->submits - 1U, event);
}

static void arrive(World *w, uint32 number_of_it, std_bool extended, std_bool remote, const char *text)
{
	AthrillDeviceBusFrame frame = {0};
	frame.as.can.id = number_of_it;
	frame.as.can.extended = extended;
	frame.as.can.remote = remote;
	if (remote) {
		frame.as.can.length = (uint32)strlen(text);
	} else {
		frame.data = (const uint8 *)text;
		frame.size = (uint32)strlen(text);
	}
	w->listener->received(w->instance, w->now, &frame);
}

static uint32 code(World *w, uint32 n)
{
	uint64 value;			/* W05: through its highest byte */
	TEST_CHECK(!model->mmio->read(w->instance, BASE + cs(n) + 3U, 1, &value));
	return (uint32)value & 15U;
}

static void registers(void)
{
	World w;
	uint64 value;
	start(&w, 0);
	TEST_CHECK(get(&w, MCR) == 0x5980000fU && get(&w, CTRL2) == 0x00800000U && !w.calls);
	for (uint32 at = 0; at < 0xc10U; at += 4U) {
		std_bool there = (at >= 0x80U && at < 0x480U) || (at >= 0x880U && at < 0x980U) || at <= CTRL2 || at == RXFGMASK || at == CBT ||
			at == FDCTRL || at == FDCBT;
		there = there && at != 0x0cU;
		TEST_CHECK((model->mmio->read(w.instance, BASE + at, 4, &value) == 0) == there);
		TEST_CHECK(at == MCR || at == CTRL2 || at == FDCTRL || !there || !value);
		TEST_CHECK((put_as(&w, at, 4, at == MCR ? 0x5980000fU : at == CTRL2 ? 0x00800000U : 0U) == 0) == there);
		TEST_CHECK(at != FDCTRL || value == 0x80000100U);
	}
	static const struct { uint32 at, keep, refused; } kept[] = {
		{CTRL1, 0xffffdcffU, 0}, {CTRL2, 0xcfff5800U, 0x8000U}, {RXMGMASK, ~0U, 0}, {RX14MASK, ~0U, 0}, {RX15MASK, ~0U, 0},
		{RXFGMASK, ~0U, 0}, {CBT, ~0U, 0}, {IMASK1, ~0U, 0}, {IMASK2, ~0U, 0}, {ECR, 0xffffU, 0}, {TIMER, 0xffffU, 0},
		{RXIMR, ~0U, 0}, {RXIMR + 252U, ~0U, 0}, {MB + 4U, ~0U, 0}, {MB + 0x3fcU, ~0U, 0}, {MB, ~0U, 0},
		{FDCTRL, 0x801b9f00U, 0}, {FDCBT, 0x3ff77ce7U, 0}
	};
	for (uint32 n = 0; n < sizeof(kept) / sizeof(kept[0]); n++) {
		for (uint32 b = 0; b < 32U; b++) {
			put(&w, kept[n].at, 0);
			TEST_CHECK(!put_as(&w, kept[n].at, 4, 1U << b) == !(kept[n].refused >> b & 1U));
			TEST_CHECK(get(&w, kept[n].at) == (kept[n].keep & 1U << b));
		}
		put(&w, kept[n].at, 0);
	}
	for (uint32 b = 0; b < 32U; b++) {
		uint32 bit = 1U << b, keep = 0xd4ef3b7fU & bit;
		if (bit == SOFTRST) {
			continue;
		}
		TEST_CHECK(!put_as(&w, MCR, 4, FREEZE | bit) == !(0x20008000U & bit));
		TEST_CHECK(get(&w, MCR) == (FREEZE | keep | 0x08000000U | (b == 31U ? 0x00100000U : 0x01000000U)));
		put(&w, MCR, FREEZE);
	}
	/* R01 */
	put(&w, id(3), 0x11223344U);
	TEST_CHECK(!model->mmio->read(w.instance, BASE + id(3) + 2U, 2, &value) && value == 0x1122U);
	TEST_CHECK(!model->mmio->read(w.instance, BASE + id(3) + 1U, 1, &value) && value == 0x33U);
	TEST_CHECK(!put_as(&w, id(3) + 1U, 1, 0xaaU) && !put_as(&w, id(3) + 2U, 2, 0xffbbccU) && get(&w, id(3)) == 0xbbccaa44U);
	TEST_CHECK(put_as(&w, id(3) + 1U, 2, 0) && put_as(&w, id(3) + 2U, 4, 0) && put_as(&w, id(3), 8, 0) && put_as(&w, id(3), 3, 0));
	TEST_CHECK(put_as(&w, RXMGMASK, 2, 1) && put_as(&w, RXIMR, 1, 1) && !get(&w, RXMGMASK) && !get(&w, RXIMR));
	TEST_CHECK(!model->mmio->read(w.instance, BASE + MCR + 3U, 1, &value) && value == 0x59U);
	TEST_CHECK(model->mmio->read(w.instance, BASE - 4U, 4, &value) && model->mmio->read(w.instance, BASE + (1ULL << 32), 4, &value));
	TEST_CHECK(model->mmio->read(w.instance, BASE + 0xc08U, 4, &value) && model->mmio->read(w.instance, BASE, 4, NULL));
	TEST_CHECK(get(&w, id(3)) == 0xbbccaa44U && !w.calls);
	stop(&w);
}

/* C01 W01: what may be written only while the part is stopped */
static void stopped(void)
{
	World w;
	static const struct { uint32 at, keep; } rows[] = {
		{CTRL1, 0x0000cc00U}, {CTRL2, 0}, {RXMGMASK, 0}, {RX14MASK, 0}, {RX15MASK, 0}, {RXFGMASK, 0}, {CBT, 0}, {ECR, 0},
		{RXIMR + 20U, 0}, {FDCTRL, 0x80000000U}, {FDCBT, 0}, {IMASK1, ~0U}, {IMASK2, ~0U}, {MB + 4U, ~0U}
	};
	start(&w, 0);
	set_up(&w, 0, 0, 0);
	TEST_CHECK(!(get(&w, ESR1) & 0x400c0U) && tick(&w) == ATHRILL_DEVICE_NO_EVENT);
	run(&w);
	TEST_CHECK(get(&w, MCR) == (0x40000000U | 11U) && get(&w, ESR1) == 0x40080U);
	for (uint32 n = 0; n < sizeof(rows) / sizeof(rows[0]); n++) {
		uint32 before = get(&w, rows[n].at);
		put(&w, rows[n].at, ~before & ~(rows[n].at == CTRL2 ? 0x8000U : 0U));
		TEST_CHECK(get(&w, rows[n].at) == (before ^ rows[n].keep));
		put(&w, rows[n].at, before & ~(rows[n].at == CTRL2 ? 0x8000U : 0U));
	}
	put(&w, MCR, 0x40000000U | 0x00233b7fU);
	TEST_CHECK(get(&w, MCR) == (0x40000000U | 11U));
	put(&w, MCR, 0x10000000U | 11U);			/* HALT without FRZ does not stop it */
	TEST_CHECK(get(&w, MCR) == (0x10000000U | 11U));
	put(&w, MCR, 0x80000000U | 11U);
	TEST_CHECK(get(&w, MCR) == (0x88100000U | 11U) && !(get(&w, ESR1) & 0x40000U));
	/* Z02: everything of the list, and nothing else */
	put(&w, MCR, 0xc0000000U);
	put(&w, ECR, 0x8080U);
	put(&w, IMASK1, 1);
	put(&w, IMASK2, 2);
	put(&w, TIMER, 77);
	put(&w, RXMGMASK, 5);
	put(&w, id(2), 6);
	TEST_CHECK(!put_as(&w, MCR, 4, SOFTRST | 0x20000000U));
	TEST_CHECK(get(&w, MCR) == 0xd890000fU && !get(&w, ECR) && !get(&w, IMASK1) && !get(&w, IMASK2) && !get(&w, TIMER));
	TEST_CHECK(get(&w, RXMGMASK) == 5U && get(&w, id(2)) == 6U && get(&w, CTRL1) == MY_BITS);
	TEST_CHECK(!model->reset(w.instance) && get(&w, MCR) == 0x5980000fU && !get(&w, RXMGMASK) && !get(&w, id(2)) && !get(&w, CTRL1));
	stop(&w);
}

/* B01 B03 M02 M03 */
static void timer(void)
{
	World w;
	start(&w, 0);
	set_up(&w, 0, 0, 0);
	w.now = 1000;
	TEST_CHECK(!get(&w, TIMER));
	put(&w, TIMER, 0xfff0);
	put(&w, MCR, 0);
	w.now += 15U * BIT_CLOCKS + 575U;
	TEST_CHECK(get(&w, TIMER) == 0xffffU);
	w.now += 1;
	TEST_CHECK(get(&w, TIMER) == 0U);
	put(&w, TIMER, 500);
	w.now += 3U * BIT_CLOCKS;
	put(&w, MCR, FREEZE);
	w.now += 1000000;
	TEST_CHECK(get(&w, TIMER) == 503U);
	/* each field of CTRL1 and of CBT */
	static const struct { uint32 at, value, parts; } bits[] = {
		{CTRL1, 0, 4}, {CTRL1, 7, 11}, {CTRL1, 7U << 19, 11}, {CTRL1, 7U << 16, 11}, {CTRL1, 255U << 24, 1024},
		{CBT, 1U << 31, 4}, {CBT, 1U << 31 | 63U << 10, 67}, {CBT, 1U << 31 | 31U << 5, 35}, {CBT, 1U << 31 | 31U, 35},
		{CBT, 1U << 31 | 1023U << 21, 4096}
	};
	for (uint32 n = 0; n < sizeof(bits) / sizeof(bits[0]); n++) {
		uint64 clocks = ((uint64)bits[n].parts * 72U * 11U + 9U) / 10U;	/* 576 / 80 = 7.2, 11 bits, rounded up */
		put(&w, CBT, 0);
		put(&w, CTRL1, 0);
		put(&w, bits[n].at, bits[n].value);
		put(&w, TIMER, 0);
		put(&w, MCR, 0);
		TEST_CHECK(tick(&w) == clocks);
		w.now += clocks - 1U;
		TEST_CHECK(tick(&w) == 1U && !(get(&w, ESR1) & 0x40000U) && get(&w, TIMER) == 10U);
		w.now += 1U;
		TEST_CHECK((get(&w, ESR1) & 0x40000U) && get(&w, TIMER) == 11U);
		put(&w, MCR, FREEZE);
	}
	stop(&w);
}

/* S02 S04 S05, as NuttX sends: a frame of two words, the time stamp, the flag and the interrupt */
static void sent(void)
{
	World w;
	start(&w, 1);
	set_up(&w, SRXDIS | IRMQ | AEN, 0, RRS | EACEN);
	put(&w, IMASK1, 0x800);
	put(&w, id(11), 0xf8abcdefU);
	put(&w, data(11), 0x01020304U);
	put(&w, data(11) + 4U, 0x05060708U);
	put(&w, cs(11), DATA | EXTENDED | 7U << 16);
	TEST_CHECK(!w.submits && !w.states);
	run(&w);
	TEST_CHECK(w.submits == 1U && w.state == 3U && w.states == 1U && w.last.from == w.now);
	TEST_CHECK(w.last.frame.as.can.id == 0x18abcdefU && w.last.frame.as.can.extended && !w.last.frame.as.can.remote);
	TEST_CHECK(!w.last.frame.as.can.fd && w.last.frame.size == 7U && !memcmp(w.last.data, "\1\2\3\4\5\6\7", 7));
	TEST_CHECK(w.last.length >= (67U + 56U) * BIT_CLOCKS && w.last.length <= 150U * BIT_CLOCKS);
	TEST_CHECK(get(&w, ESR1) == 0x40080U && tick(&w) == ATHRILL_DEVICE_NO_EVENT);
	w.now += 10U * BIT_CLOCKS;
	tell_chip(&w, ATHRILL_DEVICE_BUS_ARBITRATION_LOST);
	w.now += 10U * BIT_CLOCKS;
	tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
	TEST_CHECK(get(&w, ESR1) == 0x40040U && !w.irq && code(&w, 11) == 12U);
	w.now += 120U * BIT_CLOCKS;
	w.listener->send_event(w.instance, w.now, 7, ATHRILL_DEVICE_BUS_SENT);	/* of no frame of this part */
	TEST_CHECK(!get(&w, IFLAG1));
	tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(w.irq && w.calls == 1U && get(&w, IFLAG1) == 0x800U && !get(&w, IFLAG2));
	TEST_CHECK(get(&w, cs(11)) == (INACTIVE | EXTENDED | 7U << 16 | 31U) && w.submits == 1U);	/* 11 + 10 + 10 bits */
	TEST_CHECK(tick(&w) == 1U && w.calls == 2U);		/* I02 */
	w.handling = TRUE;
	TEST_CHECK(tick(&w) == 1U && w.calls == 2U);
	put(&w, IFLAG1, 0x7ff);
	TEST_CHECK(w.irq);
	put(&w, IFLAG1, 0x800);
	TEST_CHECK(!w.irq && w.calls == 3U && tick(&w) == ATHRILL_DEVICE_NO_EVENT);
	/* a standard one without data, and DLC 15 */
	put(&w, id(11), 0x123U << 18 | 0x3ffffU);
	put(&w, cs(11), DATA);
	TEST_CHECK(w.submits == 2U && w.last.frame.as.can.id == 0x123U && !w.last.frame.as.can.extended && !w.last.frame.size);
	tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
	tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
	put(&w, cs(11), DATA | 15U << 16);
	TEST_CHECK(w.last.frame.size == 8U && w.last.data[7] == 8U);
	tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
	tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
	put(&w, cs(11), DATA | REMOTE | 3U << 16);		/* then it waits for the answer */
	TEST_CHECK(w.last.frame.as.can.remote && w.last.frame.as.can.length == 3U && !w.last.frame.size);
	tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
	tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(code(&w, 11) == 4U && w.submits == 4U && !w.cancels && !get(&w, ECR));
	stop(&w);
}

/* S01: LBUF, the order on the line, PRIO, the same frame twice, MAXMB */
static void order(void)
{
	static const struct { uint32 mcr, ctrl1, a, b, first; } rows[] = {
		{0, 0, 5U << 18, 4U << 18, 4}, {0, LBUF, 5U << 18, 4U << 18, 2}, {0, 0, 4U << 18, 4U << 18, 2},
		{LPRIOEN, 0, 1U << 29 | 4U << 18, 0U << 29 | 5U << 18, 4}, {0, 0, 1U << 29 | 4U << 18, 0U << 29 | 5U << 18, 2},
		{LPRIOEN, 0, 7U << 29 | 4U << 18, 7U << 29 | 5U << 18, 2}
	};
	for (uint32 n = 0; n < sizeof(rows) / sizeof(rows[0]); n++) {
		World w;
		start(&w, 1);
		set_up(&w, rows[n].mcr, rows[n].ctrl1, 0);
		put(&w, id(2), rows[n].a);
		put(&w, id(4), rows[n].b);
		put(&w, cs(2), DATA | 2U << 16);
		put(&w, cs(4), DATA | 4U << 16);
		put(&w, cs(12), DATA);				/* above MAXMB */
		run(&w);
		TEST_CHECK(w.submits == 1U && w.last.frame.size == rows[n].first);
		tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
		tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
		TEST_CHECK(w.submits == 2U && w.last.frame.size == 6U - rows[n].first);
		tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
		tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
		TEST_CHECK(w.submits == 2U && get(&w, IFLAG1) == 0x14U);
		stop(&w);
	}
}

/* S03 W06: a better one comes, the program takes it back, stops, or aborts */
static void taken_back(void)
{
	World w;
	start(&w, 1);
	set_up(&w, AEN, 0, 0);
	run(&w);
	put(&w, id(5), 100U << 18);
	put(&w, cs(5), DATA | 1U << 16);
	TEST_CHECK(w.submits == 1U);
	put(&w, id(6), 101U << 18);
	put(&w, cs(6), DATA | 2U << 16);
	TEST_CHECK(!w.cancels);
	put(&w, id(7), 99U << 18);
	put(&w, cs(7), DATA | 3U << 16);
	TEST_CHECK(w.cancels == 1U && w.submits == 1U);
	tell_chip(&w, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK(w.submits == 2U && w.last.frame.size == 3U && !get(&w, IFLAG1) && !get(&w, ECR));
	put(&w, cs(6), ABORT);				/* it is not the one at the bus */
	TEST_CHECK(get(&w, IFLAG1) == 0x40U && code(&w, 6) == 9U && w.cancels == 1U);
	put(&w, cs(7), ABORT);
	TEST_CHECK(w.cancels == 2U && code(&w, 7) == 12U && get(&w, IFLAG1) == 0x40U);
	put(&w, cs(7), ABORT);
	TEST_CHECK(w.cancels == 2U);
	tell_chip(&w, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK(code(&w, 7) == 9U && get(&w, IFLAG1) == 0xc0U && w.submits == 3U && w.last.frame.size == 1U);
	/* on the line: an abort waits for the end, sent or not */
	tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
	put(&w, cs(5), ABORT);
	TEST_CHECK(w.cancels == 2U && code(&w, 5) == 12U);
	tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(code(&w, 5) == 8U && get(&w, IFLAG1) == 0xe0U && w.submits == 3U);
	put(&w, IFLAG1, ~0U);
	put(&w, cs(5), DATA | 1U << 16);
	tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
	put(&w, cs(5), ABORT);
	tell_chip(&w, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
	TEST_CHECK(code(&w, 5) == 9U && get(&w, IFLAG1) == 0x20U && w.submits == 4U && get(&w, ECR) == 8U);
	/* rewritten on the line: the frame goes out, and nothing is said */
	put(&w, IFLAG1, ~0U);
	put(&w, cs(5), DATA | 1U << 16);
	tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
	put(&w, cs(5), INACTIVE | 5U << 16);
	tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(!get(&w, IFLAG1) && get(&w, cs(5)) == (INACTIVE | 5U << 16) && w.submits == 5U && get(&w, ECR) == 7U);
	/* rewritten while it waits: the new one is given */
	put(&w, cs(5), DATA | 1U << 16);
	put(&w, cs(5), DATA | 2U << 16);
	TEST_CHECK(w.cancels == 3U);
	tell_chip(&w, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK(w.submits == 7U && w.last.frame.size == 2U);
	/* freeze: U2, both ways */
	put(&w, MCR, get(&w, MCR) | FREEZE);
	TEST_CHECK(w.cancels == 4U && !(get(&w, MCR) & 0x09000000U));
	tell_chip(&w, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK((get(&w, MCR) & 0x09000000U) == 0x09000000U && !w.state && code(&w, 5) == 12U && w.submits == 7U);
	run(&w);
	TEST_CHECK(w.submits == 8U && w.state == 3U);
	tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
	put(&w, MCR, get(&w, MCR) | FREEZE);
	TEST_CHECK(!(get(&w, MCR) & 0x01000000U) && w.cancels == 4U);
	tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((get(&w, MCR) & 0x01000000U) && get(&w, IFLAG1) == 0x20U);
	/* Z02: nothing more is heard of it */
	put(&w, cs(5), DATA);
	run(&w);
	TEST_CHECK(w.submits == 9U);
	put(&w, MCR, SOFTRST);
	TEST_CHECK(w.cancels == 5U && (get(&w, MCR) & 0x01000000U) && !w.state);
	tell_chip(&w, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK(!get(&w, IFLAG1) && w.submits == 9U);
	/* without AEN, ABORT is a code like another */
	put(&w, MCR, FREEZE | 11U);
	run(&w);
	TEST_CHECK(w.submits == 10U);
	put(&w, cs(5), ABORT);
	TEST_CHECK(w.cancels == 6U && code(&w, 5) == 9U);
	tell_chip(&w, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK(!get(&w, IFLAG1) && w.submits == 10U);
	/* Z01: the port was reset too */
	put(&w, cs(5), DATA);
	TEST_CHECK(w.submits == 11U && !model->reset(w.instance) && w.cancels == 6U);
	stop(&w);
}

/* E01 E02 on a bus where nobody acknowledges, and alone */
static void nobody(void)
{
	World w;
	start(&w, 1);
	set_up(&w, WRNEN, 0x4800, 0);
	put(&w, cs(3), DATA);
	run(&w);
	for (uint32 n = 1; n <= 20U; n++) {
		TEST_CHECK(w.submits == n);
		tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
		tell_chip(&w, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
		TEST_CHECK(get(&w, ECR) == (n < 16U ? 8U * n : 128U) && w.irq);
		uint32 esr = get(&w, ESR1);
		TEST_CHECK(esr == (0x42082U | (n >= 12U ? 0x200U : 0U) | (n >= 12U ? 0x20000U : 0U) | (n >= 16U ? 0x10U : 0U)));
		TEST_CHECK(get(&w, ESR1) == (esr & ~0x2000U));
		put(&w, ESR1, 2);
		TEST_CHECK(w.irq == (n >= 12U));
	}
	put(&w, ESR1, 0x20000);
	TEST_CHECK(!w.irq && code(&w, 3) == 12U && !get(&w, IFLAG1));
	tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
	tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(get(&w, ECR) == 127U && get(&w, IFLAG1) == 8U);
	stop(&w);

	start(&w, 0);
	set_up(&w, 0, 0, 0);
	put(&w, cs(3), DATA);
	run(&w);
	uint32 tries = 0;
	for (uint64 next; (next = tick(&w)) != ATHRILL_DEVICE_NO_EVENT; tries++) {
		TEST_CHECK(next >= 47U * BIT_CLOCKS && next <= 60U * BIT_CLOCKS && tries < 16U);
		w.now += next;
	}
	TEST_CHECK(tries == 16U && get(&w, ECR) == 128U && !w.submits && !w.states && !w.cancels);
	/* to look clears ACKERR: one more try */
	TEST_CHECK(get(&w, ESR1) == 0x42292U && (get(&w, ESR1) & 0x20c0U) == 0x40U && tick(&w) != ATHRILL_DEVICE_NO_EVENT);
	w.now += 1000U * BIT_CLOCKS;
	TEST_CHECK(get(&w, ECR) == 128U && tick(&w) == ATHRILL_DEVICE_NO_EVENT);
	put(&w, MCR, get(&w, MCR) | FREEZE);
	TEST_CHECK(get(&w, MCR) & 0x01000000U);
	stop(&w);
}

/* LPB and LOM */
static void modes(void)
{
	World w;
	start(&w, 1);
	set_up(&w, 0, LPB, 0);
	put(&w, RXMGMASK, ~0U);
	put(&w, id(1), 0x55U << 18);
	put(&w, cs(1), EMPTY);
	put(&w, id(4), 0x55U << 18 | 7U);
	put(&w, data(4), 0xaabbccddU);
	put(&w, cs(4), DATA | 2U << 16);
	run(&w);
	uint64 next = tick(&w);
	TEST_CHECK(!w.submits && !w.states && next > 60U * BIT_CLOCKS && next < 90U * BIT_CLOCKS);
	arrive(&w, 0x55, FALSE, FALSE, "no");
	TEST_CHECK(!get(&w, IFLAG1));
	w.now += next;
	TEST_CHECK(tick(&w) == ATHRILL_DEVICE_NO_EVENT && get(&w, IFLAG1) == 0x12U);
	TEST_CHECK(get(&w, cs(1)) == (0x02000000U | 2U << 16 | 11U) && get(&w, id(1)) == 0x55U << 18 && get(&w, data(1)) == 0xaabb0000U);
	stop(&w);
	start(&w, 1);
	set_up(&w, 0, LOM, 0);
	put(&w, cs(4), DATA);
	put(&w, cs(1), EMPTY);
	run(&w);
	TEST_CHECK(!w.submits && w.state == ATHRILL_DEVICE_BUS_CAN_RECEIVE);
	arrive(&w, 3, FALSE, FALSE, "x");
	TEST_CHECK(get(&w, IFLAG1) == 2U);
	stop(&w);
	/* S05: its own frame, when SRXDIS is 0 */
	for (uint32 way = 0; way < 2U; way++) {
		start(&w, 1);
		set_up(&w, way ? SRXDIS : 0U, 0, 0);
		put(&w, cs(1), EMPTY | 0x200000U);
		put(&w, id(4), 0xffffffffU);
		put(&w, cs(4), DATA | 0x200000U);
		run(&w);
		tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
		tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
		TEST_CHECK(get(&w, IFLAG1) == (way ? 0x10U : 0x12U) && (way || get(&w, id(1)) == 0x1fffffffU));
		stop(&w);
	}
}

/* A01 A02 L01 L02 L03 with IRMQ 1, as NuttX receives */
static void queue(void)
{
	World w;
	start(&w, 1);
	set_up(&w, IRMQ | SRXDIS, 0, EACEN | RRS);
	for (uint32 n = 0; n < 3U; n++) {
		put(&w, cs(n), EMPTY | 0xc0200000U);
	}
	put(&w, IMASK1, 7);
	run(&w);
	w.started = w.now - 1U;
	arrive(&w, 1, TRUE, FALSE, "early");			/* it began before the part listened */
	TEST_CHECK(!get(&w, IFLAG1));
	w.started = ATHRILL_DEVICE_NO_EVENT;			/* the bus does not know: now without the length */
	arrive(&w, 1, TRUE, FALSE, "early");
	TEST_CHECK(!get(&w, IFLAG1));
	w.started = w.now + 2U * BIT_CLOCKS;
	w.now += 100U * BIT_CLOCKS;
	arrive(&w, 0x12345678, TRUE, FALSE, "abcdefg");
	TEST_CHECK(w.irq && get(&w, IFLAG1) == 1U);
	arrive(&w, 2, TRUE, FALSE, "2");
	arrive(&w, 3, FALSE, TRUE, "333");
	TEST_CHECK(get(&w, IFLAG1) == 7U);
	TEST_CHECK(get(&w, cs(1)) == (0x02600000U | 1U << 16 | 13U) && get(&w, cs(2)) == (0x02100000U | 3U << 16 | 13U));
	TEST_CHECK(get(&w, cs(0)) == (0x02600000U | 7U << 16 | 13U));
	TEST_CHECK(get(&w, id(0)) == 0x12345678U && get(&w, data(0)) == 0x61626364U && get(&w, data(0) + 4U) == 0x65666700U);
	TEST_CHECK(get(&w, id(2)) == 3U << 18 && !get(&w, data(2)));
	/* 1 and 2 were read and are free; 0 is locked. A frame takes 1 and then 2, and FULL stays FULL. */
	put(&w, IFLAG1, 7);
	TEST_CHECK(!w.irq);
	arrive(&w, 4, TRUE, FALSE, "4");
	arrive(&w, 5, TRUE, FALSE, "5");
	TEST_CHECK(get(&w, IFLAG1) == 6U && get(&w, id(1)) == 4U && get(&w, id(2)) == 5U);
	/* none is free: the highest is overwritten, as 0 is locked and 1 was not read */
	arrive(&w, 6, TRUE, FALSE, "6");
	TEST_CHECK(get(&w, id(2)) == 6U && get(&w, id(1)) == 4U);
	TEST_CHECK(get(&w, cs(2)) >> 24 == 6U);			/* locks 2, unlocks 0 */
	arrive(&w, 7, TRUE, FALSE, "7");
	TEST_CHECK(get(&w, id(0)) == 7U && get(&w, IFLAG1) == 7U);
	/* now the highest is locked: the frame waits, and a second takes its place */
	put(&w, IFLAG1, 7);
	arrive(&w, 8, TRUE, FALSE, "8");
	arrive(&w, 9, TRUE, FALSE, "9");
	TEST_CHECK(!get(&w, IFLAG1) && get(&w, id(2)) == 6U);
	(void)get(&w, TIMER);
	TEST_CHECK(get(&w, IFLAG1) == 4U && get(&w, id(2)) == 9U && w.irq && get(&w, cs(2)) >> 24 == 2U);
	arrive(&w, 10, TRUE, FALSE, "10");
	put(&w, cs(2), EMPTY);					/* W06: what waits is lost */
	(void)get(&w, TIMER);
	TEST_CHECK(get(&w, id(2)) == 9U && code(&w, 2) == 4U);
	stop(&w);
}

/* A02 with IRMQ 0: the first that matches, free or not. An empty one is locked too. */
static void first_match(void)
{
	World w;
	start(&w, 1);
	set_up(&w, 0, 0, 0);
	put(&w, cs(1), EMPTY);
	put(&w, cs(2), EMPTY);
	run(&w);
	arrive(&w, 1, FALSE, FALSE, "1");
	arrive(&w, 2, FALSE, FALSE, "2");
	TEST_CHECK(get(&w, IFLAG1) == 2U && get(&w, id(1)) == 2U << 18 && code(&w, 1) == 6U);
	(void)get(&w, TIMER);
	arrive(&w, 1, FALSE, TRUE, "1");			/* RRS 0 */
	TEST_CHECK(get(&w, id(1)) == 2U << 18);
	put(&w, cs(1), EMPTY);
	(void)get(&w, cs(1));
	arrive(&w, 3, FALSE, FALSE, "3");
	TEST_CHECK(get(&w, id(1)) == 2U << 18);
	(void)get(&w, cs(5));
	TEST_CHECK(get(&w, id(1)) == 3U << 18 && code(&w, 1) == 2U);
	/* INACTIVE and sending mailboxes take nothing, nor do those above MAXMB */
	put(&w, cs(1), 0);
	put(&w, cs(2), INACTIVE);
	put(&w, cs(12), EMPTY);
	put(&w, IFLAG1, ~0U);
	arrive(&w, 4, FALSE, FALSE, "4");
	TEST_CHECK(!get(&w, IFLAG1));
	/* CAN FD is dropped; so is what comes while the part is stopped */
	put(&w, cs(1), EMPTY);
	AthrillDeviceBusFrame fd = {.size = 0};
	fd.as.can.fd = TRUE;
	w.listener->received(w.instance, w.now, &fd);
	w.listener->received(w.instance, w.now, &fd);
	put(&w, MCR, get(&w, MCR) | FREEZE);
	arrive(&w, 4, FALSE, FALSE, "4");
	TEST_CHECK(!get(&w, IFLAG1));
	/* A01: REC */
	put(&w, ECR, 200U << 8);
	run(&w);
	TEST_CHECK(get(&w, ESR1) == 0x40190U);
	arrive(&w, 4, FALSE, FALSE, "4");
	TEST_CHECK(get(&w, ECR) == 127U << 8 && get(&w, ESR1) == 0x40180U);
	arrive(&w, 4, FALSE, FALSE, "4");
	TEST_CHECK(get(&w, ECR) == 126U << 8);
	stop(&w);
}

/* A03: which mask, which bits */
static void masks(void)
{
	static const struct { uint32 mcr, ctrl2, n, at; } which[] = {
		{0, 0, 3, RXMGMASK}, {0, 0, 14, RX14MASK}, {0, 0, 15, RX15MASK}, {IRMQ, 0, 3, RXIMR + 12U}, {IRMQ, 0, 14, RXIMR + 56U},
		{IRMQ, 0, 63, RXIMR + 252U}
	};
	for (uint32 row = 0; row < sizeof(which) / sizeof(which[0]); row++) {
		for (uint32 b = 0; b < 32U; b++) {
			for (uint32 way = 0; way < 4U; way++) {
				World w;
				std_bool extended = way & 1U, wide = (way & 2U) != 0U, equal;
				uint32 n = which[row].n;
				start(&w, 1);
				put(&w, MCR, FREEZE | which[row].mcr | 63U);
				put(&w, CTRL1, MY_BITS);
				put(&w, CTRL2, wide ? EACEN | RRS : RRS);
				for (uint32 m = 0; m < 64U; m++) {
					put(&w, RXIMR + 4U * m, ~0U);
				}
				put(&w, RXMGMASK, ~0U);
				put(&w, RX14MASK, ~0U);
				put(&w, RX15MASK, ~0U);
				put(&w, which[row].at, 1U << b);
				/* everything but the kind differs */
				put(&w, id(n), ~0U);
				put(&w, cs(n), EMPTY | REMOTE | (extended ? 0x200000U : 0U));
				run(&w);
				arrive(&w, 0, extended, FALSE, "m");
				equal = !(b < 29U && (extended || b >= 18U)) && !(b == 31U && wide);
				TEST_CHECK((get(&w, n / 32U ? IFLAG2 : IFLAG1) != 0U) == equal);
				put(&w, IFLAG1, ~0U);
				put(&w, IFLAG2, ~0U);
				put(&w, cs(n), EMPTY | (extended ? 0U : 0x200000U));
				arrive(&w, extended ? 0x1fffffffU : 0x7ffU, extended, FALSE, "m");	/* the other kind */
				TEST_CHECK((get(&w, n / 32U ? IFLAG2 : IFLAG1) != 0U) == (wide && b != 30U));
				stop(&w);
			}
		}
	}
}

/* B05: where the mailboxes are, for every size of both halves */
static uint32 at_of(uint32 n, uint32 size0, uint32 size1)
{
	uint32 first = 512U / (8U + size0);
	return n < first ? MB + n * (8U + size0) : MB + 512U + (n - first) * (8U + size1);
}

static void layouts(void)
{
	for (uint32 way = 0; way < 16U; way++) {
		World w;
		uint32 size0 = 8U << (way & 3U), size1 = 8U << (way >> 2), count = 512U / (8U + size0) + 512U / (8U + size1);
		start(&w, 1);
		set_up(&w, FDEN | IRMQ | SRXDIS, 0, EACEN | RRS);
		put(&w, MCR, FREEZE | FDEN | IRMQ | SRXDIS | 0x7fU);
		put(&w, FDCTRL, 0x80000000U | (way & 3U) << 16 | (way >> 2) << 19);
		for (uint32 n = 0; n < count; n++) {
			put(&w, at_of(n, size0, size1), EMPTY);
			put(&w, RXIMR + 4U * n, ~0U);
			put(&w, at_of(n, size0, size1) + 4U, n << 18);
			for (uint32 at = 0; at < (n < 512U / (8U + size0) ? size0 : size1); at += 4U) {
				put(&w, at_of(n, size0, size1) + 8U + at, 0x5a5a5a5aU);
			}
		}
		run(&w);
		AthrillDeviceBusFrame frame = {0};
		uint8 bytes[64];
		for (uint32 n = 0; n < 64U; n++) {
			bytes[n] = (uint8)(n + 1U);
		}
		frame.data = bytes;
		frame.size = 64;
		frame.as.can.fd = frame.as.can.bit_rate_switch = TRUE;
		for (uint32 n = 0; n < count; n++) {
			uint32 at = at_of(n, size0, size1), size = n < 512U / (8U + size0) ? size0 : size1;
			frame.as.can.id = n;
			w.listener->received(w.instance, w.now, &frame);
			TEST_CHECK(get(&w, n / 32U ? IFLAG2 : IFLAG1) == (n % 32U == 31U ? ~0U : (2U << n % 32U) - 1U));
			TEST_CHECK(get(&w, at) == (0xc2000000U | 15U << 16 | 11U) && get(&w, at + 4U) == n << 18);
			TEST_CHECK(get(&w, at + 8U) == 0x01020304U && get(&w, at + 4U + size) == (size - 3U) * 0x01010101U + 0x00010203U);
			TEST_CHECK(n + 1U == count || get(&w, at_of(n + 1U, size0, size1)) == EMPTY);
		}
		/* a classic frame of 3 bytes: the others stay */
		frame.as.can.id = count - 1U;
		frame.as.can.fd = frame.as.can.bit_rate_switch = FALSE;
		frame.size = 3;
		bytes[0] = 0xee;
		w.listener->received(w.instance, w.now, &frame);
		TEST_CHECK(get(&w, at_of(count - 1U, size0, size1) + 8U) == 0x5a5a5a5aU || get(&w, TIMER) == 11U);
		TEST_CHECK(get(&w, at_of(count - 1U, size0, size1) + 8U) == 0xee020304U);
		TEST_CHECK(get(&w, at_of(count - 1U, size0, size1)) >> 16 == 0x0203U || get(&w, at_of(count - 1U, size0, size1)) >> 16 == 0x0603U);
		stop(&w);
	}
}

/* CAN FD out: EDL, BRS with FDRATE, DLC, the time of the data, and that a classic frame stays one */
static void fd_sent(void)
{
	World w;
	uint64 slow, fast;
	start(&w, 1);
	set_up(&w, FDEN, 0, 0);
	put(&w, FDCTRL, 0x801b0000U);
	put(&w, FDCBT, 0x00000c21U);				/* 1 * (3 + 3 + 1 + 1) of 80 MHz: 10 Mbit/s */
	put(&w, cs(0), 0);
	uint32 at = MB + 72U * 3U;
	for (uint32 n = 0; n < 16U; n++) {
		put(&w, at + 8U + 4U * n, 0x01010101U * n + 0x00010203U);
	}
	put(&w, at + 4U, 9U << 18);
	put(&w, at, 0xc0000000U | DATA | REMOTE | 15U << 16);
	run(&w);
	TEST_CHECK(w.submits == 1U && w.last.frame.as.can.fd && w.last.frame.as.can.bit_rate_switch && !w.last.frame.as.can.remote);
	TEST_CHECK(w.last.frame.size == 64U && w.last.data[3] == 3U && w.last.data[63] == 18U && w.last.frame.as.can.id == 9U);
	fast = w.last.length;
	tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
	tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(get(&w, at) >> 24 == 0xc8U && get(&w, IFLAG1) == 8U);
	put(&w, FDCTRL, 0);					/* FDRATE may change at any time, the sizes not */
	TEST_CHECK(get(&w, FDCTRL) == 0x001b0000U);
	put(&w, at, 0xc0000000U | DATA | 15U << 16);
	TEST_CHECK(w.last.frame.as.can.fd && !w.last.frame.as.can.bit_rate_switch);
	slow = w.last.length;
	/* 29 and more bits at 1 Mbit/s, and about 600 ten times as fast */
	TEST_CHECK(slow > 600U * BIT_CLOCKS && fast < 130U * BIT_CLOCKS && fast > 85U * BIT_CLOCKS);
	tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
	tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
	put(&w, at, DATA | 15U << 16);
	TEST_CHECK(!w.last.frame.as.can.fd && w.last.frame.size == 8U);
	stop(&w);
	/* more than a mailbox has: 0. Without FDEN, EDL has no meaning. Alone with itself, EDL and BRS come back. */
	for (uint32 way = 0; way < 3U; way++) {
		start(&w, 1);
		set_up(&w, way ? FDEN : 0U, way == 2U ? LPB : 0U, 0);
		put(&w, data(1), 0xffffffffU);
		put(&w, data(1) + 4U, 0xffffffffU);
		put(&w, id(2), 0xffffffffU);
		put(&w, cs(2), EMPTY);
		put(&w, cs(1), 0xe0000000U | DATA | 9U << 16);
		run(&w);
		if (way == 2U) {
			w.now += 200U * BIT_CLOCKS;
			TEST_CHECK(get(&w, cs(2)) == (0xe2000000U | 9U << 16 | 11U) && !w.submits);
		} else {
			TEST_CHECK(w.last.frame.as.can.fd == way && w.last.frame.size == (way ? 12U : 8U));
			TEST_CHECK(w.last.data[7] == 0xffU && !w.last.data[8]);
		}
		stop(&w);
	}
	/* BRS is that of the beginning. What the sender has beyond its frame does not wait for a locked mailbox. */
	for (uint32 way = 0; way < 2U; way++) {
		start(&w, 1);
		set_up(&w, FDEN, LPB, RRS);
		put(&w, cs(1), EMPTY);
		put(&w, data(2), 0x11223344U);
		put(&w, cs(2), 0xc0000000U | DATA | 2U << 16);
		if (way) {
			put(&w, cs(2), 0x60000000U | REMOTE | DATA | 2U << 16);
		}
		run(&w);
		(void)get(&w, cs(1));
		put(&w, FDCTRL, 0);
		w.now += 200U * BIT_CLOCKS;
		StateImage held = {0};
		TEST_CHECK(get(&w, IFLAG1) == 4U && state_image_pass(model, w.instance, &held, ATHRILL_STATE_SAVE));
		TEST_CHECK(held.words[state_image_find(&held, "held[at]", 0)] == (way ? 2U << 16 | REMOTE | 11U : 0xc0000000U | 2U << 16 | 11U));
		TEST_CHECK(held.words[state_image_find(&held, "held[at]", 2)] == (way ? 0U : 0x11220000U));
		stop(&w);
	}
	/* W07: another layout forgets what was read */
	start(&w, 1);
	set_up(&w, 0, 0, 0);
	put(&w, cs(1), EMPTY);
	(void)get(&w, cs(1));
	StateImage image = {0};
	TEST_CHECK(state_image_pass(model, w.instance, &image, ATHRILL_STATE_SAVE));
	TEST_CHECK(image.words[state_image_find(&image, "locked", 0)] == 1U);
	put(&w, MCR, FREEZE | FDEN | 11U);
	TEST_CHECK(state_image_pass(model, w.instance, &image, ATHRILL_STATE_SAVE));
	TEST_CHECK(image.words[state_image_find(&image, "locked", 0)] == 64U);
	(void)get(&w, cs(1));
	put(&w, FDCTRL, 0x00030000U);
	TEST_CHECK(state_image_pass(model, w.instance, &image, ATHRILL_STATE_SAVE));
	TEST_CHECK(image.words[state_image_find(&image, "locked", 0)] == 64U);
	stop(&w);
}

static void spoil(World *w, const char *name, uint32 n, uint64 value)
{
	StateImage image = {0};
	TEST_CHECK(state_image_pass(model, w->instance, &image, ATHRILL_STATE_SAVE));
	TEST_CHECK(state_image_pass(model, w->instance, &image, ATHRILL_STATE_CHECK));
	image.words[state_image_find(&image, name, n)] = value;
	if (state_image_pass(model, w->instance, &image, ATHRILL_STATE_CHECK)) {
		fprintf(stderr, "%s %u := 0x%llx was taken\n", name, n, (unsigned long long)value);
		TEST_CHECK(!"refused");
	}
}

/* C02 C03: in the middle of a frame on the bus, of one that is alone, before the part listens, and with a frame that waits */
static void copy(World *a, World *b, StateImage *image)
{
	TEST_CHECK(state_image_pass(model, a->instance, image, ATHRILL_STATE_SAVE));
	start(b, a->bus);
	put(b, MCR, FREEZE | 1U);		/* what was there before does not stay */
	put(b, CTRL1, 0);
	put(b, cs(20), 5);
	b->now = a->now;
	b->irq = a->irq;
	b->submits = a->submits;
	b->calls = b->states = b->cancels = b->ticks = 0;
	TEST_CHECK(state_image_pass(model, b->instance, image, ATHRILL_STATE_LOAD));
	TEST_CHECK(!b->calls && !b->states && !b->cancels && !b->ticks && b->submits == a->submits);
}

static void same(World *a, World *b)
{
	StateImage one = {0}, two = {0};
	TEST_CHECK(state_image_pass(model, a->instance, &one, ATHRILL_STATE_SAVE));
	TEST_CHECK(state_image_pass(model, b->instance, &two, ATHRILL_STATE_SAVE));
	TEST_CHECK(one.cursor == two.cursor && a->irq == b->irq && a->submits == b->submits);
	for (uint32 n = 0; n < one.cursor; n++) {
		TEST_CHECK(!strcmp(one.names[n], two.names[n]) && one.words[n] == two.words[n]);
	}
}

static void saved(void)
{
	World a, b;
	StateImage image = {0};
	World *const both[] = {&a, &b};
	start(&a, 1);
	set_up(&a, IRMQ | SRXDIS | AEN, 0, EACEN | RRS);
	put(&a, IMASK1, 0xfff);
	put(&a, cs(0), EMPTY);
	put(&a, id(11), 77);
	put(&a, data(11), 0x01020304U);
	put(&a, cs(11), DATA | EXTENDED | 4U << 16);
	put(&a, MCR, get(&a, MCR) & ~FREEZE);
	a.now += 5U * BIT_CLOCKS + 3U;
	(void)tick(&a);
	copy(&a, &b, &image);					/* before sync_at */
	for (uint32 n = 0; n < 2U; n++) {
		TEST_CHECK(tick(both[n]) == 6U * BIT_CLOCKS - 3U);
		both[n]->now += 6U * BIT_CLOCKS - 3U;
		(void)tick(both[n]);
		TEST_CHECK(both[n]->submits == 1U && both[n]->state == 3U);
	}
	same(&a, &b);
	stop(&b);
	copy(&a, &b, &image);					/* given to the bus */
	for (uint32 n = 0; n < 2U; n++) {
		tell_chip(both[n], ATHRILL_DEVICE_BUS_STARTED);
	}
	same(&a, &b);
	stop(&b);
	a.started = a.now;
	arrive(&a, 1, FALSE, FALSE, "1");
	(void)get(&a, cs(0));
	arrive(&a, 2, FALSE, FALSE, "22");
	a.now += 30U * BIT_CLOCKS;
	put(&a, cs(11), ABORT);
	copy(&a, &b, &image);					/* in the middle of it, and one waits for the locked mailbox */
	TEST_CHECK(b.irq && tick(&b) == 1U);
	for (uint32 n = 0; n < 2U; n++) {
		both[n]->now += 50U * BIT_CLOCKS;
		tell_chip(both[n], ATHRILL_DEVICE_BUS_SENT);
		(void)get(both[n], TIMER);
		TEST_CHECK(get(both[n], IFLAG1) == 0x801U && get(both[n], id(0)) == 2U << 18 && code(both[n], 11) == 8U);
		TEST_CHECK((get(both[n], cs(11)) & 0xffffU) == 11U);
	}
	same(&a, &b);
	spoil(&a, "regs[n]", 0, 0x08000000U);
	spoil(&a, "regs[n]", 1, 0x00002000U);
	spoil(&a, "regs[n]", 5, 1);
	spoil(&a, "tec", 0, 256);
	spoil(&a, "rec", 0, 256);
	spoil(&a, "timer", 0, 0x10000);
	spoil(&a, "synced", 0, 2);
	spoil(&a, "locked", 0, 65);
	spoil(&a, "sending", 0, 3);
	spoil(&a, "regs[n]", 0, FREEZE);			/* stopped, but it takes part */
	put(&a, cs(11), DATA);
	spoil(&a, "synced", 0, 0);
	spoil(&a, "from", 0, 64);
	StateImage wide = {0};					/* 14 mailboxes of 64 bytes: there is no 40 */
	TEST_CHECK(state_image_pass(model, a.instance, &wide, ATHRILL_STATE_SAVE));
	wide.words[0] |= FDEN;
	wide.words[state_image_find(&wide, "regs[n]", 13)] = 0x001b0000U;
	TEST_CHECK(state_image_pass(model, a.instance, &wide, ATHRILL_STATE_CHECK));
	wide.words[state_image_find(&wide, "locked", 0)] = 14;
	TEST_CHECK(!state_image_pass(model, a.instance, &wide, ATHRILL_STATE_CHECK));
	wide.words[state_image_find(&wide, "locked", 0)] = 64;
	wide.words[state_image_find(&wide, "from", 0)] = 14;
	TEST_CHECK(!state_image_pass(model, a.instance, &wide, ATHRILL_STATE_CHECK));
	spoil(&a, "stamp", 0, 0x10000);
	spoil(&a, "regs[n]", 1, LPB);
	spoil(&a, "frame[at]", 0, 0x80000000U | DATA);
	spoil(&a, "frame[at]", 0, 0x40000000U | DATA);
	arrive(&a, 1, FALSE, FALSE, "1");
	(void)get(&a, cs(0));
	arrive(&a, 1, FALSE, FALSE, "1");
	spoil(&a, "locked", 0, 64);
	TEST_CHECK(state_image_pass(model, a.instance, &image, ATHRILL_STATE_SAVE));
	stop(&b);
	start(&b, 0);						/* no bus here */
	TEST_CHECK(!state_image_pass(model, b.instance, &image, ATHRILL_STATE_CHECK));
	stop(&b);
	stop(&a);

	start(&a, 0);
	set_up(&a, 0, 0, 0);
	put(&a, cs(1), DATA);
	run(&a);
	a.now += 20U * BIT_CLOCKS;
	put(&a, MCR, get(&a, MCR) | FREEZE);			/* stops when the frame is over */
	copy(&a, &b, &image);
	for (uint32 n = 0; n < 2U; n++) {
		uint64 next = tick(both[n]);
		TEST_CHECK(next != ATHRILL_DEVICE_NO_EVENT && !(get(both[n], MCR) & 0x01000000U) && (get(both[n], ESR1) & 0x40U));
		both[n]->now += next;
		TEST_CHECK(tick(both[n]) == ATHRILL_DEVICE_NO_EVENT && (get(both[n], MCR) & 0x01000000U) && get(both[n], ECR) == 8U);
	}
	same(&a, &b);
	stop(&a);
	stop(&b);
	TEST_CHECK(model->state->version == 1U && !strcmp(model->state->type, "nxp,imx-flexcan"));
}

/* H01: a part that is called late does all at the time when it was due */
static void late(void)
{
	for (uint32 freezes = 0; freezes < 2U; freezes++) {
		World a, b;
		World *const both[] = {&a, &b};
		for (uint32 n = 0; n < 2U; n++) {
			start(both[n], 0);
			set_up(both[n], 0, 0, 0);
			put(both[n], cs(1), DATA | 3U << 16);
			put(both[n], MCR, get(both[n], MCR) & ~0x10000000U);
			if (freezes) {
				both[n]->now += 20U * BIT_CLOCKS;
				put(both[n], MCR, get(both[n], MCR) | FREEZE);
			}
		}
		for (uint64 left = 1000U * BIT_CLOCKS + 7U; left; ) {
			uint64 next = tick(&a);
			next = next < left ? next : left;
			a.now += next;
			left -= next;
		}
		b.now = a.now;
		(void)tick(&a);
		for (uint32 n = 0; n < 2U; n++) {			/* an access is as good as a tick */
			put(both[n], freezes ? IMASK1 : id(9), 0);
		}
		TEST_CHECK(freezes ? get(&a, ECR) == 8U : get(&a, ECR) > 80U);	/* more than ten frames */
		same(&a, &b);
		stop(&a);
		stop(&b);
	}
	World w;
	start(&w, 1);
	w.now = 1000U * BIT_CLOCKS;
	set_up(&w, 0, 0, 0);
	put(&w, cs(1), EMPTY);
	put(&w, MCR, get(&w, MCR) & ~0x10000000U);
	w.now += 31U * BIT_CLOCKS;
	arrive(&w, 0, FALSE, FALSE, "1");			/* A01: by its length it began before */
	TEST_CHECK(get(&w, IFLAG1) == 0U);
	stop(&w);
	start(&w, 1);
	set_up(&w, 0, 0, 0);
	put(&w, cs(1), EMPTY);
	put(&w, MCR, get(&w, MCR) & ~0x10000000U);
	w.now += 300U * BIT_CLOCKS;
	arrive(&w, 0, FALSE, FALSE, "1");
	TEST_CHECK(get(&w, IFLAG1) == 2U);
	stop(&w);
	StateImage image = {0};
	start(&w, 1);
	set_up(&w, 0, 0, 0);
	put(&w, MCR, get(&w, MCR) & ~0x10000000U);
	w.now += 300U * BIT_CLOCKS;
	w.listener->send_event(w.instance, w.now, 99, ATHRILL_DEVICE_BUS_CANCELLED);	/* of a life before */
	TEST_CHECK(state_image_pass(model, w.instance, &image, ATHRILL_STATE_SAVE));
	TEST_CHECK(image.words[state_image_find(&image, "synced", 0)] == 1U);
	stop(&w);
}

static uint64 saved_value(World *w, const char *name, uint32 n)
{
	StateImage image = {0};
	TEST_CHECK(state_image_pass(model, w->instance, &image, ATHRILL_STATE_SAVE));
	return image.words[state_image_find(&image, name, n)];
}

/* A part with something in all that it keeps: 0 was read and is free again, 1 is locked and a frame waits for it. */
static void busy(World *w)
{
	start(w, 1);
	w->now = 5000U * BIT_CLOCKS;
	set_up(w, IRMQ | AEN, 0, EACEN | RRS);
	put(w, IMASK1, 0xfff);
	put(w, RXIMR, ~0U);
	put(w, RXIMR + 4U, ~0U);
	put(w, id(1), 1U << 18);
	put(w, cs(0), EMPTY);
	put(w, cs(1), EMPTY);
	run(w);
	TEST_CHECK(get(w, TIMER) == 11U);
	arrive(w, 0, FALSE, FALSE, "0");
	arrive(w, 1, FALSE, FALSE, "1");
	(void)get(w, cs(0));
	(void)get(w, cs(1));
	arrive(w, 1, FALSE, FALSE, "2");
	put(w, cs(5), DATA | 0xffffU);
	tell_chip(w, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED);
	TEST_CHECK(saved_value(w, "serviced", 0) == 1U && saved_value(w, "locked", 0) == 1U && saved_value(w, "holds", 0));
	TEST_CHECK(w->irq && w->submits == 2U && (get(w, ESR1) & 0x2002U) == 0x2002U);
}

/* Z01 Z02 W06 */
static void forgotten(void)
{
	World w, fresh;
	StateImage one = {0}, two = {0};
	busy(&w);
	w.calls = w.states = 0;
	TEST_CHECK(!model->reset(w.instance) && !w.irq && w.calls == 1U && !w.cancels);
	start(&fresh, 1);
	TEST_CHECK(state_image_pass(model, w.instance, &one, ATHRILL_STATE_SAVE));
	TEST_CHECK(state_image_pass(model, fresh.instance, &two, ATHRILL_STATE_SAVE) && one.cursor == two.cursor);
	for (uint32 n = 0; n < one.cursor; n++) {		/* when it last ran has no meaning now */
		TEST_CHECK(one.words[n] == two.words[n] || !strcmp(one.names[n], "timer_from") || !strcmp(one.names[n], "sync_at"));
	}
	set_up(&w, 0, 0, 0);
	run(&w);
	TEST_CHECK(w.states == 1U && w.state == 3U);		/* the port has forgotten it too */
	stop(&fresh);
	stop(&w);

	busy(&w);
	put(&w, MCR, SOFTRST);
	TEST_CHECK(!w.irq && w.cancels == 1U && !saved_value(&w, "serviced", 0) && saved_value(&w, "locked", 0) == 64U);
	TEST_CHECK(!saved_value(&w, "holds", 0) && !saved_value(&w, "synced", 0) && !(get(&w, ESR1) & ~0x80U));
	TEST_CHECK(get(&w, RXIMR) == ~0U && (get(&w, cs(5)) & DATA) == DATA);
	stop(&w);

	busy(&w);
	put(&w, cs(0), EMPTY);
	put(&w, cs(1), EMPTY);
	TEST_CHECK(!saved_value(&w, "serviced", 0) && saved_value(&w, "locked", 0) == 64U && !saved_value(&w, "holds", 0));
	tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
	tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((get(&w, cs(5)) & 0x0f00ffffU) == 0x0800000bU);	/* the time stamp takes the place of what was there */
	w.now += 9U * BIT_CLOCKS;
	put(&w, cs(5), DATA | 0xffffU);
	(void)tick(&w);
	tell_chip(&w, ATHRILL_DEVICE_BUS_STARTED);
	tell_chip(&w, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK((get(&w, cs(5)) & 0x0f00ffffU) == 0x08000014U);	/* the bits that were 1 before, now 0 */
	put(&w, IFLAG1, ~0U);
	put(&w, cs(6), ABORT);					/* nothing to abort */
	TEST_CHECK(!get(&w, IFLAG1) && !w.irq);
	for (uint32 other = 0x0b000000U; other <= 0x0d000000U; other += 0x02000000U) {	/* U10: almost ABORT */
		put(&w, cs(7), DATA);
		put(&w, cs(7), other);
		TEST_CHECK((get(&w, cs(7)) & 0x0f000000U) == other && !get(&w, IFLAG1));
	}
	stop(&w);

	start(&w, 0);						/* the steps of the error counters */
	put(&w, MCR, FREEZE);
	for (uint32 n = 0; n < 4U; n++) {
		static const struct { uint32 count, tx, rx; } steps[] = {{95, 0, 0}, {96, 0x200, 0x100}, {127, 0x200, 0x100}, {128, 0x210, 0x110}};
		put(&w, ECR, steps[n].count);
		TEST_CHECK(get(&w, ESR1) == steps[n].tx);
		put(&w, ECR, steps[n].count << 8);
		TEST_CHECK(get(&w, ESR1) == steps[n].rx);
	}
	stop(&w);
}

/* After a restore the bus is neither told nor asked again. */
static void resumed(void)
{
	World asked, goes_on;
	StateImage here = {0};
	busy(&asked);
	put(&asked, cs(5), ABORT);
	TEST_CHECK(asked.cancels == 1U);
	copy(&asked, &goes_on, &here);
	put(&goes_on, cs(1), 0);
	put(&goes_on, IFLAG1, ~0U);
	TEST_CHECK(!goes_on.irq);				/* it knows that the line was high */
	tell_chip(&goes_on, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK(code(&goes_on, 5) == 9U && goes_on.irq);
	here.words[state_image_find(&here, "timer", 0)] = 0xffff;
	here.words[state_image_find(&here, "stamp", 0)] = 0xffff;
	TEST_CHECK(state_image_pass(model, goes_on.instance, &here, ATHRILL_STATE_CHECK));
	stop(&asked);
	stop(&goes_on);
	for (uint32 on_line = 0; on_line < 2U; on_line++) {
		World a, b;
		StateImage image = {0};
		start(&a, 1);
		set_up(&a, 0, 0, 0);
		put(&a, id(5), 0x400U << 18);
		put(&a, cs(5), DATA);
		run(&a);
		TEST_CHECK(a.submits == 1U);
		if (on_line) {
			tell_chip(&a, ATHRILL_DEVICE_BUS_STARTED);
		} else {
			put(&a, cs(2), DATA);
			TEST_CHECK(a.cancels == 1U);
		}
		copy(&a, &b, &image);
		put(&b, cs(2), DATA);				/* goes first, but the other is on the line or taken back already */
		(void)tick(&b);
		TEST_CHECK(!b.cancels && !b.states && b.submits == 1U);
		image.words[state_image_find(&image, "tec", 0)] = 255;
		image.words[state_image_find(&image, "rec", 0)] = 255;
		TEST_CHECK(state_image_pass(model, b.instance, &image, ATHRILL_STATE_CHECK));
		stop(&a);
		stop(&b);
	}
}

static void refused(void)
{
	World least = {.size = 0xc08, .clock = 1000000};
	least.node = (AthrillDeviceNode){.ops = &node_ops, .context = &least};
	AthrillDeviceCreateArgs make = {&target, &least, &least.node};
	TEST_CHECK(!model->create(&make, &least.instance));
	stop(&least);
	for (uint32 way = 0; way < 4U; way++) {
		World w = {.size = way == 0U ? 0xc04 : 0xc08, .clock = way == 1U ? 0 : way == 2U ? 999999 : CLOCK};
		w.node = (AthrillDeviceNode){.ops = &node_ops, .context = &w};
		AthrillDeviceCreateArgs create = {way == 3U ? NULL : &target, &w, &w.node};
		TEST_CHECK(model->create(&create, &w.instance) && !w.instance);
	}
	World w;
	AthrillDeviceConnectArgs connect = {&resources, &w};
	start(&w, 0);
	w.no_interrupt = TRUE;
	TEST_CHECK(model->connect(w.instance, &connect));
	w.no_interrupt = FALSE;
	w.bus = -1;
	TEST_CHECK(model->connect(w.instance, &connect));
	AthrillDeviceResourceOps old = resources;		/* a runtime without buses */
	old.struct_size = (uint32)offsetof(AthrillDeviceResourceOps, bus_cancel);
	connect.resources = &old;
	TEST_CHECK(!model->connect(w.instance, &connect));
	set_up(&w, 0, 0, 0);
	put(&w, cs(1), DATA);
	run(&w);
	TEST_CHECK(!w.submits && !w.states && (get(&w, ESR1) & 0x40U));	/* alone */
	stop(&w);
}

int main(void)
{
	registers();
	stopped();
	timer();
	sent();
	order();
	taken_back();
	nobody();
	modes();
	queue();
	first_match();
	masks();
	layouts();
	fd_sent();
	saved();
	late();
	forgotten();
	resumed();
	refused();
	printf("nxp-flexcan: all passed\n");
	return 0;
}
