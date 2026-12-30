/* SPDX-License-Identifier: MIT */
#ifndef TEST_RP1_PWM_H
#define TEST_RP1_PWM_H

#include "models.h"
#include "test_check.h"

#include <string.h>

#define BASE 0x1000U
#define CTRL(i) (0x14U + 16U * (i))
#define RANGE(i) (CTRL(i) + 4U)
#define PHASE(i) (CTRL(i) + 8U)
#define DUTY(i) (CTRL(i) + 12U)
#define UPDATE 0x80000000U
#define HZ 50000000U

static const AthrillDeviceModelOps *const model = &athrill_device_rp1_pwm_model;

typedef struct {
	AthrillDeviceNode node;
	void *pwm;
	uint64 clock, rate;
	uint32 size, windows, hz, cells;
	uint32 levels;
	void (*edge)(char, uint64);
} World;

static sint32 get_reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	World *w = context;

	*base = BASE;
	*size = w->size;
	return index < w->windows ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	World *w = context;

	if (index) {
		return -1;
	}
	if (!strcmp(name, "#gpio-cells")) {
		*value = w->cells;
		return 0;
	}
	if (!strcmp(name, "clock-frequency")) {
		*value = w->hz;
		return 0;
	}
	return -1;
}

static uint64 time_now(void *context)
{
	return ((World *)context)->clock;
}

static uint64 frequency(void *context)
{
	return ((World *)context)->rate;
}

static sint32 resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	(void)context;
	TEST_CHECK(spec->provider == 1U && spec->cell_count == 2U && spec->cells[0] < 4U && !spec->cells[1]);
	line->value = spec->cells[0];
	return 0;
}

static sint32 publish(void *context, const AthrillDeviceGpioLine *line, uint32 count, uint32 level)
{
	World *w = context;
	uint32 bit = 1U << line->value;

	TEST_CHECK(count == 1U && line->value < 4U && level <= 1U);
	if (((w->levels & bit) != 0U) != level) {
		w->levels ^= bit;
		if (w->edge) {
			w->edge((char)('a' + line->value), level);
		}
	}
	return 0;
}

static sint32 create_pwm(World *w)
{
	static const AthrillDeviceNodeOps ops = {
		.struct_size = sizeof(ops), .get_reg = get_reg, .get_u32 = get_u32
	};
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .time_now = time_now, .time_frequency_hz = frequency
	};
	AthrillDeviceCreateArgs args = { &target, w, &w->node };

	w->node = (AthrillDeviceNode){ .id = 1U, .path = "/pwm", .matched_compatible = "raspberrypi,rp1-pwm",
		.ops = &ops, .context = w };
	return model->create(&args, &w->pwm);
}

static void setup(World *w)
{
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .gpio_resolve = resolve, .publish_gpio_outputs = publish
	};
	AthrillDeviceConnectArgs args = { &resources, w };

	w->size = 0x100U;
	w->windows = 1U;
	w->hz = HZ;
	w->cells = 2U;
	TEST_CHECK(create_pwm(w) == 0);
	TEST_CHECK(model->connect(w->pwm, &args) == 0);
	TEST_CHECK(model->reset(w->pwm) == 0);
}

#endif
