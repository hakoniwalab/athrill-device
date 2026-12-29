/* SPDX-License-Identifier: MIT */
#include "model_state.h"
/* Inspect the lazy clock and the key before any read can advance the timer. */
#include "am1808_timer.c"

static std_bool combined_irq;

static uint64 now(void *context)
{
	Target *t = target(context);
	record(t, 'N', 0, 0);
	return t->clock;
}

static uint64 frequency(void *context)
{
	(void)target(context);
	return 300000000;
}

static sint32 fixed_clock(void *context, uint32 index, uint64 *hz)
{
	(void)target(context);
	TEST_CHECK(index == 0);
	*hz = 24000000;
	return 0;
}

static sint32 get_string(void *context, const char *name, uint32 index, const char **value)
{
	(void)target(context);
	TEST_CHECK(!strcmp(name, "interrupt-names") && index == 0);
	*value = combined_irq ? "combined" : "tint12";
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)target(context);
	TEST_CHECK(!name);
	unsigned count = combined_irq ? 9 : 2;
	if (index >= count) {
		return -1;
	}
	line->value = index;
	return 0;
}

static void wake(void *context)
{
	record(target(context), 'W', 0, 0);
}

static void reset_target(void *context, uint32 reason)
{
	record(target(context), 'R', 0, reason);
}

static void open_model(Target *t, const char *name, std_bool restore)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_reg = get_reg, .get_string = get_string
	};
	static const AthrillDeviceTargetOps ops = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops), .time_now = now,
		.time_frequency_hz = frequency, .irq_set = irq_set, .request_system_reset = reset_target,
		.restoring = restoring
	};
	static const AthrillDeviceResourceOps resources = {
		.get_interrupt = interrupt, .get_fixed_clock = fixed_clock, .request_tick = wake
	};
	start(t, &athrill_device_am1808_timer_model, name, &node, &ops, &resources, restore);
}

static void compare(const Target *a, const Target *b)
{
	const Timer *x = a->device, *y = b->device;
	TEST_CHECK(x->last == y->last && x->service_key == y->service_key);
	TEST_CHECK(memcmp(x->reg, y->reg, sizeof(x->reg)) == 0);
}

static void step(Target *t, const Step *s)
{
	t->clock = s->clock;
	switch (s->op) {
	case WRITE:
		write_reg(t, s->offset, 4, (uint32)s->value);
		break;
	case READ:
		TEST_CHECK(read_reg(t, s->offset, 4) == s->value);
		break;
	case TICK: {
		AthrillDeviceTickResult result = { .can_skip = TRUE };
		TEST_CHECK(t->model->tick(t->device, t->clock, &result) == 0);
		TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
		TEST_CHECK(result.next_event_interval == s->value);
		break;
	}
	case ACK:
		athrill_aintc_write(&t->irq, 0x24, 4, s->offset);
		break;
	case CHECK_IRQ:
		TEST_CHECK(t->irq.levels[0] == s->offset && t->irq.raw[0] == s->value);
		break;
	default:
		TEST_CHECK(0);
	}
}

/* A 24 MHz timer on a 300 MHz machine alternates 13 and 12 clocks.
 * The upper half counts every third input clock and its match is masked. */
static const Step split[] = {
	{WRITE, 0x24, 0x217, 0}, {WRITE, 0x18, 3, 0}, {WRITE, 0x1c, 2, 0},
	{WRITE, 0x34, 5, 0}, {WRITE, 0x44, 1, 0}, {WRITE, 0x20, 0x4000c0, 0},
	{TICK, 0, 38, 0}, {TICK, 0, 25, 13}, {CHECK_IRQ, 0, 0, 37}, {TICK, 0, 1, 37},
	{TICK, 0, 12, 38}, {CHECK_IRQ, 1, 1, 38}, {READ, 0x44, 3, 38},
	{READ, 0x18, 3, 49}, {ACK, 0, 0, 49}, {CHECK_IRQ, 1, 0, 49},
	{TICK, 0, 25, 50}, {READ, 0x18, 5, 50}, {READ, 0x10, 0, 50},
	{TICK, 0, 38, 75}, {READ, 0x44, 0x20003, 75}, {CHECK_IRQ, 1, 0, 75},
	{WRITE, 0x44, 0x10003, 75}, {CHECK_IRQ, 2, 2, 75},
	{WRITE, 0x44, 0x30001, 75}, {CHECK_IRQ, 0, 2, 75},
	{TICK, 0, 1, 112}, {TICK, 0, 12, 113}, {CHECK_IRQ, 1, 3, 113},
	{WRITE, 0x44, 3, 113}, {TICK, 0, 63, 125},
	{WRITE, 0x20, 0x480, 125}, {READ, 0x10, 2, 150}, {READ, 0x10, 0, 150},
	{TICK, 0, 63, 150}
};

static const Step combined[] = {
	{WRITE, 0x24, 0x17, 0}, {WRITE, 0x18, 4, 0}, {WRITE, 0x1c, 3, 0},
	{WRITE, 0x60, 2, 0}, {WRITE, 0x7c, 4, 0}, {WRITE, 0x44, 0x10001, 0},
	{WRITE, 0x20, 0x400040, 0}, {TICK, 0, 25, 0}, {TICK, 0, 13, 25},
	{CHECK_IRQ, 0, 2, 25}, {TICK, 0, 12, 38}, {CHECK_IRQ, 1, 3, 38},
	{TICK, 0, ATHRILL_DEVICE_NO_EVENT, 50}, {CHECK_IRQ, 1, 0x103, 50},
	{WRITE, 0x44, 0x30001, 50}, {CHECK_IRQ, 1, 0x103, 50},
	{WRITE, 0x44, 3, 50}, {CHECK_IRQ, 0, 0x103, 50}
};

/* The high word rolls over in general mode. In chained mode it holds
 * the prescaler, which changes divisor only after the old period ends. */
static const Step wide[] = {
	{WRITE, 0x24, 3, 0}, {WRITE, 0x10, 0xfffffffe, 0},
	{WRITE, 0x18, 1, 0}, {WRITE, 0x1c, 1, 0}, {WRITE, 0x20, 0x40, 0},
	{TICK, 0, 13, 25}, {READ, 0x14, 1, 25}, {READ, 0x10, 0, 25},
	{TICK, 0, ATHRILL_DEVICE_NO_EVENT, 38}, {CHECK_IRQ, 0, 1, 38},
	{WRITE, 0x24, 0xc, 38}, {WRITE, 0x24, 0xf, 38},
	{WRITE, 0x18, 2, 38}, {WRITE, 0x1c, 2, 38}, {WRITE, 0x34, 4, 38},
	{WRITE, 0x38, 1, 38}, {WRITE, 0x20, 0xc0, 38},
	{TICK, 0, 50, 63}, {READ, 0x14, 2, 63}, {TICK, 0, 37, 113},
	{TICK, 0, 1, 149}, {TICK, 0, 100, 150}, {READ, 0x1c, 1, 150},
	{READ, 0x18, 4, 150}, {TICK, 0, 1, 249}, {TICK, 0, 25, 250}
};

static const Step watchdog[] = {
	{WRITE, 0x24, 11, 0}, {WRITE, 0x18, 8, 0}, {WRITE, 0x28, 0xa5c64000, 0},
	{TICK, 0, 50, 50}, {WRITE, 0x28, 0xda7e4000, 50}, {READ, 0x10, 0, 50},
	{TICK, 0, 50, 100}, {WRITE, 0x28, 0xa5c64000, 100}, {READ, 0x10, 5, 113},
	{WRITE, 0x28, 0xda7e4000, 113}, {READ, 0x10, 0, 113}, {TICK, 0, 1, 212},
	{TICK, 0, ATHRILL_DEVICE_NO_EVENT, 213}, {READ, 0x28, 0x8000, 213}
};

/* Start after more than 2^32 timer clocks. Leave the counter lazy
 * until the clock immediately before the first match. */
#define LATE (UINT64_C(25) << 32)
static const Step late[] = {
	{WRITE, 0x24, 3, LATE}, {WRITE, 0x18, 3, LATE}, {WRITE, 0x20, 0x80, LATE},
	{TICK, 0, 38, LATE}, {CHECK_IRQ, 0, 0, LATE + 37},
	{TICK, 0, 1, LATE + 37}, {TICK, 0, 50, LATE + 38}, {CHECK_IRQ, 0, 1, LATE + 38}
};

int main(void)
{
	run("ti,da830-timer", split, COUNT(split));
	run("ti,da830-timer", wide, COUNT(wide));
	run("ti,da830-timer", watchdog, COUNT(watchdog));
	run("ti,da830-timer", late, COUNT(late));
	combined_irq = TRUE;
	run("ti,da830-timer", combined, COUNT(combined));
	return 0;
}
