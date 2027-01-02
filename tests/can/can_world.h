/* SPDX-License-Identifier: MIT */
/* A CAN controller with mailboxes, whose CPU and whose bus are this test. */
#ifndef CAN_WORLD_H
#define CAN_WORLD_H

#include "athrill_device_if.h"
#include "athrill_can_mailbox_impl.h"
#include "../state_image.h"

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef struct {
	size_t offset;
	uint32 value;
} CanSetting;

typedef struct {
	uint32 offset, reset, keep, refuse, dynamic, stopped;
} CanRegister;

enum {
	REG_MCR, REG_CTRL1, REG_TIMER, REG_RXMGMASK, REG_RX14MASK, REG_RX15MASK, REG_ECR, REG_ESR1, REG_IMASK2, REG_IMASK1,
	REG_IFLAG2, REG_IFLAG1, REG_CTRL2, REG_RXFGMASK, REG_CBT, REG_FDCTRL, REG_FDCBT, REG_MOST
};

#include GLUE

#ifndef TEST_FDEN		/* a part without CAN FD */
#define TEST_FDEN 0U
#define TEST_MBDSR0 0U
#define TEST_MBDSR1 0U
#endif

enum { CLOCK = 80000000, IRQ = 41, REQUEST = 7 };
#define RECEIVES 0x04000000U
#define SENDS 0x0c000000U

typedef struct {
	AthrillDeviceNode node;
	void *instance;
	const AthrillDeviceBusListenerOps *listener;
	uint64 now;
	uint32 calls, ticks, submits, cancels, states, state;
	sint32 bus;
	std_bool irq, handling;
} CanWorld;

static inline uint32 field(uint32 mask, uint32 value) { return value * (mask & (0U - mask)) & mask; }

static inline sint32 region(void *context, uint32 n, uint64 *base, uint64 *size)
{
	(void)context;
	*base = regions[0];
	*size = TEST_MINIMUM_REGION;
	return n ? -1 : 0;
}

static inline sint32 number(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	*value = CLOCK;
	return strcmp(name, "clock-frequency") || index ? -1 : 0;
}

static inline sint32 interrupt(void *context, const char *name, uint32 n, AthrillDeviceIrqLine *line)
{
	(void)context;
	line->value = IRQ;
	return name || n ? -1 : 0;
}

static inline sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool high)
{
	CanWorld *w = context;
	TEST_CHECK(line.value == IRQ);
	w->irq = high;
	w->calls++;
	return 0;
}

static inline std_bool active(void *context, AthrillDeviceIrqLine line)
{
	TEST_CHECK(line.value == IRQ);
	return ((CanWorld *)context)->handling;
}

static inline uint64 time_now(void *context) { return ((CanWorld *)context)->now; }
static inline uint64 frequency(void *context) { (void)context; return CLOCK; }
static inline void wake(void *context) { ((CanWorld *)context)->ticks++; }

static inline sint32 join(void *context, AthrillDeviceBusKind bus, const AthrillDeviceBusListenerOps *listener, void *instance)
{
	CanWorld *w = context;
	TEST_CHECK(bus == ATHRILL_DEVICE_BUS_CAN && instance == w->instance);
	w->listener = listener;
	return w->bus;
}

static inline uint64 submit(void *context, uint64 from, uint64 length, const AthrillDeviceBusFrame *frame)
{
	CanWorld *w = context;
	TEST_CHECK(from == w->now && length && frame);
	return REQUEST + w->submits++;
}

static inline void cancel(void *context, uint64 request)
{
	(void)request;
	((CanWorld *)context)->cancels++;
}

static inline void listen(void *context, uint32 state)
{
	CanWorld *w = context;
	w->state = state;
	w->states++;
}

static const AthrillDeviceNodeOps node_ops = {.get_reg = region, .get_u32 = number};
static const AthrillDeviceTargetOps target_ops = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target_ops),
	.irq_set = irq, .irq_is_active = active, .time_now = time_now, .time_frequency_hz = frequency
};
static const AthrillDeviceResourceOps resource_ops = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resource_ops), .get_interrupt = interrupt, .request_tick = wake,
	.bus_connect = join, .bus_submit = submit, .bus_cancel = cancel, .bus_set_state = listen
};

static inline void start_world(CanWorld *w, sint32 bus)
{
	*w = (CanWorld){.bus = bus};
	w->node = (AthrillDeviceNode){.ops = &node_ops, .context = w};
	AthrillDeviceCreateArgs create = {&target_ops, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resource_ops, w};
	TEST_CHECK(!model->create(&create, &w->instance));
	TEST_CHECK(!model->connect(w->instance, &connect) && !model->reset(w->instance));
}

static inline uint32 get_at(CanWorld *w, uint32 offset)
{
	uint64 value = UINT64_MAX;
	TEST_CHECK(!model->mmio->read(w->instance, regions[0] + offset, 4, &value) && value <= UINT32_MAX);
	return (uint32)value;
}

static inline sint32 put_at(CanWorld *w, uint32 offset, uint64 value)
{
	return model->mmio->write(w->instance, regions[0] + offset, 4, value);
}

static inline uint32 get(CanWorld *w, uint32 reg) { return get_at(w, registers[reg].offset); }
static inline sint32 put(CanWorld *w, uint32 reg, uint64 value) { return put_at(w, registers[reg].offset, value); }

static inline uint64 tick(CanWorld *w)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!model->tick(w->instance, w->now, &result));
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	return result.next_event_interval;
}

/* Until it takes part. Eight clocks are in a bit at least. */
static inline void run(CanWorld *w)
{
	TEST_CHECK(!put(w, REG_MCR, get(w, REG_MCR) & ~(TEST_HALT | TEST_MDIS)));
	w->now += tick(w);
	(void)tick(w);
	TEST_CHECK(get(w, REG_ESR1) & TEST_SYNCH);
}

static inline uint32 mailbox(uint32 n) { return TEST_RAM + 16U * n; }

#endif
