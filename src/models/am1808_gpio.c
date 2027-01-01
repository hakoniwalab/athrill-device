/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * AM1808 GPIO, SPRUH82C 20.2-20.3.
 */
#include "models.h"
#include "gen/am1808_gpio_regs.h"
#include "athrill_gpio_common_impl.h"

#include "gen/am1808_gpio_events.h"
#include "gen/am1808_gpio_state.h"

static sint32 am1808_gpio_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	Gpio *u = instance;
	return athrill_gpio_read(u, u->device.base, address, size, result,
		AM1808_GPIO_SIZE, AM1808_GPIO_SIZES, am1808_gpio_event_read);
}

static sint32 am1808_gpio_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	Gpio *u = instance;
	return athrill_gpio_write(u, u->device.base, address, size, data,
		AM1808_GPIO_SIZE, AM1808_GPIO_SIZES, am1808_gpio_event_write);
}

static sint32 am1808_gpio_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	(void)clock;
	am1808_gpio_event_tick(instance, result);
	return 0;
}

static void am1808_gpio_init(void *instance, const AthrillDeviceCreateArgs *args)
{
	Gpio *u = instance;
	u->group = (AthrillGpioGroup){ .device = &u->device, .pairs = u->pairs,
		.bank_enable = &u->bank_enable, .irq = u->irq, .lines = u->lines,
		.pins = u->pins, .count = AM1808_GPIO_PINS, .split = AM1808_GPIO_SPLIT };
	athrill_gpio_group_init(&u->group, args);
}

static sint32 am1808_gpio_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	return athrill_gpio_create(args, instance, sizeof(Gpio), AM1808_GPIO_MINIMUM_REGION,
		offsetof(Gpio, device.base), am1808_gpio_init);
}

static void am1808_gpio_destroy(void *instance)
{
	free(instance);
}

static sint32 am1808_gpio_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Gpio *u = instance;
	return athrill_gpio_group_connect(&u->group, args, athrill_gpio_group_input, "athrill,pull-up");
}

sint32 am1808_gpio_watch(void *instance, uint32 number,
	void (*changed)(void *, std_bool, std_bool), void *listener)
{
	Gpio *u = instance;
	return athrill_gpio_watch(&u->group, number, changed, listener);
}

static sint32 am1808_gpio_reset(void *instance)
{
	return am1808_gpio_event_reset(instance);
}

static void am1808_gpio_fields(void *instance, const AthrillStateIo *io)
{
	am1808_gpio_state_fields(instance, io);
}

static const AthrillDeviceMmioOps am1808_gpio_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), am1808_gpio_read, am1808_gpio_write
};

static const AthrillDeviceStateOps am1808_gpio_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "ti,dm6441-gpio", 1, NULL,
	am1808_gpio_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_am1808_gpio_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "am1808-gpio", "1", NULL,
	am1808_gpio_create, am1808_gpio_destroy, &am1808_gpio_mmio, NULL, NULL, NULL,
	am1808_gpio_connect, am1808_gpio_reset, am1808_gpio_tick, NULL, NULL, &am1808_gpio_state
};
