/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * The i.MX RT1064 GPIO controller (nxp,imx-gpio). Each node has 32 pins.
 * Interrupts cover the lower and upper halves. The fast banks can use one line.
 */
#include "models.h"
#include "gen/imx_gpio_regs.h"
#include "athrill_gpio_common_impl.h"

#include "gen/imx_gpio_events.h"
#include "gen/imx_gpio_state.h"

static sint32 imx_gpio_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	ImxGpio *u = instance;
	return athrill_gpio_read(u, u->base, address, size, result,
		IMX_GPIO_SIZE, IMX_GPIO_SIZES, imx_gpio_event_read);
}

static sint32 imx_gpio_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	ImxGpio *u = instance;
	return athrill_gpio_write(u, u->base, address, size, data,
		IMX_GPIO_SIZE, IMX_GPIO_SIZES, imx_gpio_event_write);
}

static sint32 imx_gpio_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	(void)clock;
	imx_gpio_event_tick(instance, result);
	return 0;
}

static void imx_gpio_init(void *instance, const AthrillDeviceCreateArgs *args)
{
	ImxGpio *u = instance;
	u->create = *args;
}

static sint32 imx_gpio_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	return athrill_gpio_create(args, instance, sizeof(ImxGpio), IMX_GPIO_MINIMUM_REGION,
		offsetof(ImxGpio, base), imx_gpio_init);
}

static void imx_gpio_destroy(void *instance)
{
	free(instance);
}

static sint32 imx_gpio_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	ImxGpio *u = instance;
	return athrill_gpio_connect(&u->bank, &u->create, args, IMX_GPIO_PINS, IMX_GPIO_SPLIT, 1, athrill_gpio_input);
}

static sint32 imx_gpio_reset(void *instance)
{
	return imx_gpio_event_reset(instance);
}

static void imx_gpio_fields(void *instance, const AthrillStateIo *io)
{
	imx_gpio_state_fields(instance, io);
}

static void imx_gpio_loaded(void *instance)
{
	imx_gpio_event_loaded(instance);
}

static const AthrillDeviceMmioOps imx_gpio_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), imx_gpio_read, imx_gpio_write
};

static const AthrillDeviceStateOps imx_gpio_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "nxp,imx-gpio", 1, NULL,
	imx_gpio_fields, imx_gpio_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_nxp_imx_gpio_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "nxp-imx-gpio", "1", NULL,
	imx_gpio_create, imx_gpio_destroy, &imx_gpio_mmio, NULL, NULL, NULL,
	imx_gpio_connect, imx_gpio_reset, imx_gpio_tick, NULL, NULL, &imx_gpio_state
};
