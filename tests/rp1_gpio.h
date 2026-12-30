/* SPDX-License-Identifier: MIT */
#ifndef TEST_RP1_GPIO_H
#define TEST_RP1_GPIO_H

#include "models.h"
#include "test_check.h"

#include <string.h>

#define BASE 0xC0400D0000ULL
#define IO 0U
#define RIO 0x10000U
#define PADS 0x20000U
#define BANK(b) (0x4000U * (b))
#define STATUS(n) (8U * (n))
#define CTRL(n) (STATUS(n) + 4U)
#define PAD(n) (4U * (n) + 4U)
#define PINS 54U
#define XOR 0x1000U
#define SET 0x2000U
#define CLEAR 0x3000U

static const AthrillDeviceModelOps *const model = &athrill_device_rp1_gpio_model;
static const uint32 starts[] = { 0U, 28U, 34U, PINS };

typedef struct {
	void *gpio;
	AthrillDeviceGpioEdge edges[PINS];
	void *inputs[PINS];
	uint32 irqs;
	uint32 levels[PINS];
	uint32 publications;
	void (*output)(char kind, uint64 value);
} World;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = BASE + index * 0x10000U;
	*size = 0xC000U;
	return index < 3U ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	*value = 2U;
	return !strcmp(name, "#gpio-cells") && !index ? 0 : -1;
}

static sint32 resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	(void)context;
	TEST_CHECK(spec->provider == 2U && spec->cell_count == 2U && spec->cells[0] < PINS);
	TEST_CHECK(!strcmp(spec->provider_compatible, "raspberrypi,rp1-gpio"));
	line->value = spec->cells[0];
	return 0;
}

static sint32 subscribe(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *input)
{
	World *w = context;

	TEST_CHECK(!w->edges[line.value]);
	w->edges[line.value] = edge;
	w->inputs[line.value] = input;
	return 0;
}

static sint32 publish(void *context, const AthrillDeviceGpioLine *lines, uint32 count, uint32 levels)
{
	World *w = context;

	TEST_CHECK(count > 0U && count <= 28U);
	for (uint32 i = 0U; i < count; i++) {
		uint32 pin = (uint32)lines[i].value;

		TEST_CHECK(pin < PINS);
		w->levels[pin] = (levels >> i) & 1U;
		w->publications++;
		if (w->output) {
			w->output(w->levels[pin] ? 'h' : 'l', pin);
		}
	}
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	line->value = index;
	return index < 3U ? 0 : -1;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	World *w = context;

	TEST_CHECK(line.value < 3U);
	if (w->output) {
		w->output(level ? 'i' : 'j', line.value);
	}
	if (level) {
		w->irqs |= 1U << line.value;
	} else {
		w->irqs &= ~(1U << line.value);
	}
	return 0;
}

static void setup(World *w)
{
	static const AthrillDeviceNodeOps ops = {
		.struct_size = sizeof(ops), .get_reg = get_reg, .get_u32 = get_u32
	};
	static const AthrillDeviceNode node = {
		.id = 2U, .path = "/gpio", .matched_compatible = "raspberrypi,rp1-gpio", .ops = &ops
	};
	static const AthrillDeviceTargetOps target = { .struct_size = sizeof(target), .irq_set = irq_set };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .gpio_resolve = resolve, .gpio_subscribe = subscribe,
		.publish_gpio_outputs = publish, .get_interrupt = get_interrupt
	};
	AthrillDeviceCreateArgs create = { &target, w, &node };
	AthrillDeviceConnectArgs connect = { &resources, w };

	TEST_CHECK(model->create(&create, &w->gpio) == 0);
	TEST_CHECK(model->connect(w->gpio, &connect) == 0);
	TEST_CHECK(model->reset(w->gpio) == 0);
}

static void drive(World *w, uint32 pin, std_bool level)
{
	TEST_CHECK(w->edges[pin]);
	w->edges[pin](w->inputs[pin], level);
}

#endif
