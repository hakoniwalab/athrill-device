/* SPDX-License-Identifier: MIT */
/* A bank connected to a target that records every output, IRQ and tick request. */
#include "athrill_device_if.h"
#include "../test_check.h"

#include <string.h>

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

enum { MAX_WORDS = 32, MAX_PINS = MAX_WORDS * 32 };

typedef struct {
	uint32 interrupts, inputs;
	uint32 more[MAX_WORDS - 1];
	sint32 (*watch)(void *, uint32, void (*)(void *, std_bool, std_bool), void *);
	const char *pull;
	enum { OK, BAD_REGION, BAD_LINK, BAD_PULL, BAD_PIN, NO_REGION } failure;
	const uint32 *defaults, *offsets;
	size_t count;
	uint32 pins;
} Config;

typedef struct {
	uint32 pins, levels, calls, high, ticks;
	uint32 more_pins[MAX_WORDS - 1], more_levels[MAX_WORDS - 1];
	uint32 outputs[MAX_WORDS];
} Effects;

typedef struct {
	Effects *effects;
	uint32 number;
	uint32 reports;
} Listener;

typedef struct {
	uint64 base, size;
	Config config;
	void *instance;
	AthrillDeviceGpioEdge input[MAX_PINS];
	void *pin[MAX_PINS];
	Listener listeners[MAX_PINS];
	uint32 pulled;
	std_bool connecting;
	uint32 busy;
	Effects effects;
} World;

static sint32 region(void *ctx, uint32 index, uint64 *base, uint64 *size)
{
	World *w = ctx;
	TEST_CHECK(index == 0);
	*base = w->base;
	*size = w->size;
	return w->config.failure == BAD_REGION ? -1 : 0;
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
	TEST_CHECK(spec->provider_path && spec->provider_compatible && spec->cells[0] < MAX_PINS);
	line->value = 100 + spec->cells[0];
	return 0;
}

static sint32 subscribe(void *ctx, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge fn, void *pin)
{
	World *w = ctx;
	uint64 i = line.value - 100;
	TEST_CHECK(i < MAX_PINS && !w->input[i] && fn && pin);
	w->input[i] = fn;
	w->pin[i] = pin;
	return 0;
}

static sint32 read_pin(void *ctx, AthrillDeviceGpioLine line, std_bool *level)
{
	World *w = ctx;
	TEST_CHECK(line.value >= 100 && line.value < 100 + MAX_PINS);
	uint32 pin = (uint32)line.value - 100;
	uint32 word = pin < 32 ? w->config.inputs : w->config.more[pin / 32 - 1];
	*level = (word >> (pin % 32)) & 1U;
	return w->config.failure == BAD_LINK ? -1 : 0;
}

static sint32 property(void *ctx, const char *name, uint32 index, uint32 *value)
{
	World *w = ctx;
	if (!w->config.pull || index || strcmp(name, w->config.pull)) {
		return -1;
	}
	*value = w->config.failure == BAD_PIN ? w->config.pins : 0;
	return 0;
}

static sint32 drive(void *ctx, AthrillDeviceGpioLine line, std_bool high)
{
	World *w = ctx;
	TEST_CHECK(line.value == 100 && high && !w->pulled++);
	if (w->config.failure == BAD_PULL) {
		return -1;
	}
	w->input[0](w->pin[0], high);
	return 0;
}

static void observe_drive(void *ctx, std_bool output, std_bool high)
{
	Listener *listener = ctx;
	uint32 pin = listener->number;
	listener->reports++;
	TEST_CHECK(output || !high);
	if (output) {
		listener->effects->outputs[pin / 32] |= 1U << (pin % 32);
	}
}

static sint32 publish(void *ctx, const AthrillDeviceGpioLine *lines, uint32 count, uint32 levels)
{
	World *w = ctx;
	TEST_CHECK(count && count <= 32);
	TEST_CHECK(count == 32 || !(levels >> count));
	for (uint32 i = 0; i < count; i++) {
		TEST_CHECK(lines[i].value >= 100 && lines[i].value < 100 + MAX_PINS);
		uint32 pin = (uint32)lines[i].value - 100;
		uint32 group = pin / 32;
		uint32 bit = 1U << (pin % 32);
		uint32 *pins = group ? &w->effects.more_pins[group - 1] : &w->effects.pins;
		uint32 *values = group ? &w->effects.more_levels[group - 1] : &w->effects.levels;
		TEST_CHECK(bit > *pins);
		*pins |= bit;
		if (levels & (1U << i)) {
			*values |= bit;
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
	if (w->connecting) {
		w->effects.calls = 0;
	}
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
	static const AthrillDeviceNodeOps node_ops = { .get_reg = region, .get_u32 = property };
	static const AthrillDeviceNodeOps missing = { .get_u32 = property };
	static const AthrillDeviceTargetOps target = { .irq_set = irq, .irq_is_active = active };
	static const AthrillDeviceResourceOps ops = {
		.get_interrupt = interrupt, .gpio_resolve = resolve, .gpio_subscribe = subscribe,
		.gpio_read = read_pin, .gpio_drive = drive, .publish_gpio_outputs = publish, .request_tick = request
	};
	AthrillDeviceNode node = { 9, "/bank", model->state->type, &node_ops, w };
	if (cfg.failure == NO_REGION) {
		node.ops = &missing;
	}
	const AthrillDeviceCreateArgs create = { &target, w, &node };
	const AthrillDeviceConnectArgs connect = { &ops, w };
	*w = (World){ .config = cfg, .base = base, .size = size };
	if (model->create(&create, &w->instance)) {
		return -1;
	}
	for (size_t i = 0; i < cfg.count; i++) {
		uint64 word = UINT64_MAX;
		TEST_CHECK(!model->mmio->read(w->instance, base + cfg.offsets[i], 4, &word));
		TEST_CHECK(word == cfg.defaults[i]);
	}
	w->connecting = TRUE;
	if (model->connect(w->instance, &connect)) {
		model->destroy(w->instance);
		return -1;
	}
	w->connecting = FALSE;
	clear_effects(w);
	TEST_CHECK(!model->reset(w->instance));
	if (cfg.watch) {
		TEST_CHECK(w->pulled == 1);
		TEST_CHECK(cfg.watch(w->instance, 0, NULL, NULL) == -1);
		for (uint32 i = 0; i < MAX_PINS && w->input[i]; i++) {
			w->listeners[i] = (Listener){ &w->effects, i };
			TEST_CHECK(!cfg.watch(w->instance, i, observe_drive, &w->listeners[i]));
			TEST_CHECK(w->listeners[i].reports == 1);
		}
		TEST_CHECK(cfg.watch(w->instance, 0, observe_drive, w->listeners) == -1);
		TEST_CHECK(cfg.watch(w->instance, 0, NULL, NULL) == -1);
	}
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
	if (w->config.watch) {
		TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_NONE && !result.can_skip && !result.next_event_interval);
		return;
	}
	TEST_CHECK(result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	TEST_CHECK(result.next_event_interval == (w->effects.high ? 1U : ATHRILL_DEVICE_NO_EVENT));
}
