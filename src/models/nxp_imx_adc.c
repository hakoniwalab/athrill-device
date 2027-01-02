/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * The NXP ADC of the i.MX RT (nxp,imx-adc).
 * Software starts one conversion with each write of HC0. It can calibrate itself.
 */
#include "models.h"
#include "gen/imx_adc_regs.h"

#include "gen/imx_adc_events.h"
#include "gen/imx_adc_state.h"

static sint32 imx_adc_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	return athrill_adc_read(instance, address, size, result);
}

static sint32 imx_adc_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	return athrill_adc_write(instance, address, size, data);
}

static sint32 imx_adc_tick(void *instance, uint64 cycle, AthrillDeviceTickResult *result)
{
	return athrill_adc_tick(instance, cycle, result);
}

static sint32 imx_adc_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	return athrill_adc_connect(instance, args);
}

static sint32 imx_adc_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	return athrill_adc_create(args, instance, sizeof(AthrillAdc), &imx_adc_layout);
}

static void imx_adc_destroy(void *instance)
{
	free(instance);
}

static sint32 imx_adc_reset(void *instance)
{
	return athrill_adc_reset(instance);
}

static void imx_adc_fields(void *instance, const AthrillStateIo *io)
{
	imx_adc_state_fields(instance, io);
}

static void imx_adc_loaded(void *instance)
{
	athrill_adc_loaded(instance);
}

static const AthrillDeviceMmioOps imx_adc_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), imx_adc_read, imx_adc_write
};

static const AthrillDeviceStateOps imx_adc_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "nxp,imx-adc", 1, NULL,
	imx_adc_fields, imx_adc_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_nxp_imx_adc_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "nxp-imx-adc", "1", NULL,
	imx_adc_create, imx_adc_destroy, &imx_adc_mmio, NULL, NULL, NULL,
	imx_adc_connect, imx_adc_reset, imx_adc_tick, NULL, NULL, &imx_adc_state
};
