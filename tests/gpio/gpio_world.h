/* SPDX-License-Identifier: MIT */
/* A bank connected to a target that records every output, IRQ and tick request. */
#include "athrill_device_if.h"
#include "../test_check.h"

#include <string.h>

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef struct {
	uint32 interrupts, inputs;
} Config;

typedef struct {
	uint32 pins, levels, calls, high, ticks;
} Effects;

typedef struct {
	uint64 base, size;
	Config config;
	void *instance;
	AthrillDeviceGpioEdge input[32];
	void *pin[32];
	uint32 busy;
	Effects effects;
} World;

static sint32 region(void *ctx, uint32 index, uint64 *base, uint64 *size)
{
	World *w = ctx;
	TEST_CHECK(index == 0);
	*base = w->base;
	*size = w->size;
	return 0;
}

static sint32 interrupt(void *ctx, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	World *w = ctx;
	TEST_CHECK(!name);
	line->value = 7 + index;
	return index < w->config.interrupts ? 0 : -1;
}

static sint32 resolve(void *ctx, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	TEST_CHECK(ctx && spec->provider == 9 && spec->cell_count == 2 && spec->cells[1] == 0);
	TEST_CHECK(spec->provider_path && spec->provider_compatible && spec->cells[0] < 32);
	line->value = 100 + spec->cells[0];
	return 0;
}

static sint32 subscribe(void *ctx, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge fn, void *pin)
{
	World *w = ctx;
	uint64 i = line.value - 100;
	TEST_CHECK(i < 32 && !w->input[i] && fn && pin);
	w->input[i] = fn;
	w->pin[i] = pin;
	return 0;
}

static sint32 read_pin(void *ctx, AthrillDeviceGpioLine line, std_bool *level)
{
	World *w = ctx;
	TEST_CHECK(line.value >= 100 && line.value < 132);
	*level = (w->config.inputs >> (line.value - 100)) & 1U;
	return 0;
}

static sint32 publish(void *ctx, const AthrillDeviceGpioLine *lines, uint32 count, uint32 levels)
{
	World *w = ctx;
	TEST_CHECK(count && count <= 32 && !w->effects.pins);
	TEST_CHECK(count == 32 || !(levels >> count));
	for (uint32 i = 0; i < count; i++) {
		TEST_CHECK(lines[i].value >= 100 && lines[i].value < 132);
		uint32 bit = 1U << (lines[i].value - 100);
		TEST_CHECK(bit > w->effects.pins);
		w->effects.pins |= bit;
		if (levels & (1U << i)) {
			w->effects.levels |= bit;
		}
	}
	return 0;
}

static uint32 irq_bit(const World *w, AthrillDeviceIrqLine line)
{
	TEST_CHECK(line.value >= 7 && line.value < 7 + w->config.interrupts);
	return 1U << (line.value - 7);
}

static sint32 irq(void *ctx, AthrillDeviceIrqLine line, std_bool high)
{
	World *w = ctx;
	uint32 bit = irq_bit(w, line);
	TEST_CHECK(!(w->effects.calls & bit));
	w->effects.calls |= bit;
	w->effects.high = (w->effects.high & ~bit) | (high ? bit : 0U);
	return 0;
}

static std_bool active(void *ctx, AthrillDeviceIrqLine line)
{
	World *w = ctx;
	return (w->busy & irq_bit(w, line)) != 0;
}

static void request(void *ctx)
{
	World *w = ctx;
	w->effects.ticks++;
}

static void clear_effects(World *w)
{
	w->effects = (Effects){ .high = w->effects.high };
}

static sint32 open_bank(World *w, const AthrillDeviceModelOps *model, Config cfg, uint64 base, uint64 size)
{
	static const AthrillDeviceNodeOps node_ops = { .get_reg = region };
	static const AthrillDeviceTargetOps target = { .irq_set = irq, .irq_is_active = active };
	static const AthrillDeviceResourceOps ops = {
		.get_interrupt = interrupt, .gpio_resolve = resolve, .gpio_subscribe = subscribe,
		.gpio_read = read_pin, .publish_gpio_outputs = publish, .request_tick = request
	};
	const AthrillDeviceNode node = { 9, "/bank", model->state->type, &node_ops, w };
	const AthrillDeviceCreateArgs create = { &target, w, &node };
	const AthrillDeviceConnectArgs connect = { &ops, w };
	*w = (World){ .config = cfg, .base = base, .size = size };
	if (model->create(&create, &w->instance)) {
		return -1;
	}
	if (model->connect(w->instance, &connect)) {
		model->destroy(w->instance);
		return -1;
	}
	TEST_CHECK(!model->reset(w->instance));
	return 0;
}

static uint32 read_word(World *w, const AthrillDeviceModelOps *model, uint32 offset)
{
	uint64 value = UINT64_MAX;
	TEST_CHECK(!model->mmio->read(w->instance, w->base + offset, 4, &value));
	TEST_CHECK(value <= UINT32_MAX);
	return (uint32)value;
}

static void write_word(World *w, const AthrillDeviceModelOps *model, uint32 offset, uint32 value)
{
	TEST_CHECK(!model->mmio->write(w->instance, w->base + offset, 4, value));
}

static void tick(World *w, const AthrillDeviceModelOps *model)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!model->tick(w->instance, 0, &result));
	TEST_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	TEST_CHECK(result.next_event_interval == (w->effects.high ? 1U : ATHRILL_DEVICE_NO_EVENT));
}
