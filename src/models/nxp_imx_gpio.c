/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * The i.MX RT1064 GPIO controller (nxp,imx-gpio). Each node has 32 pins.
 * Interrupts cover the lower and upper halves. The fast banks can use one line.
 */
#include "models.h"
#include "gen/imx_gpio_regs.h"
#include "athrill_gpio_common_impl.h"
#include "athrill_part.h"

#include <stdlib.h>

typedef struct {
	AthrillGpioBank bank;
	uint64 base;
	AthrillDeviceCreateArgs create;
	ImxGpioRegs regs;
} ImxGpio;

#include "gen/imx_gpio_events.h"
#include "gen/imx_gpio_state.h"

static sint32 imx_gpio_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	ImxGpio *u = instance;
	ImxGpioAccess access;

	if (result == NULL || !imx_gpio_regs_access(u->base, address, size, &access)) {
		return -1;
	}
	*result = imx_gpio_regs_extract(&access, imx_gpio_event_read(u, access.offset));
	return 0;
}

static sint32 imx_gpio_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	ImxGpio *u = instance;
	ImxGpioAccess access;

	if (!imx_gpio_regs_access(u->base, address, size, &access)) {
		return -1;
	}
	return imx_gpio_event_write(u, access.offset, imx_gpio_regs_place(&access, data));
}

static sint32 imx_gpio_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	(void)clock;
	imx_gpio_event_tick(instance, result);
	return 0;
}

static sint32 imx_gpio_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	ImxGpio *u = calloc(1U, sizeof(*u));

	if (u == NULL || athrill_part_region(args->node, "nxp-imx-gpio", IMX_GPIO_MINIMUM_REGION, &u->base) != 0) {
		free(u);
		return -1;
	}
	u->create = *args;
	*instance = u;
	return 0;
}

static void imx_gpio_destroy(void *instance)
{
	free(instance);
}

static sint32 imx_gpio_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	ImxGpio *u = instance;
	std_bool combined = u->base == 0x42000000U || u->base == 0x42004000U || u->base == 0x42008000U || u->base == 0x4200c000U;

	return athrill_gpio_connect(&u->bank, &u->create, args,
		UINT32_MAX >> (32U - IMX_GPIO_PINS), (1U << IMX_GPIO_SPLIT) - 1U, combined);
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
