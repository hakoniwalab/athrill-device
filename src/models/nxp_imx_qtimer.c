/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * The i.MX RT1064 quad timer (nxp,imx-qtimer).
 * Four counters with compare, reload, and a shared interrupt.
 */
#include "models.h"
#include "gen/imx_qtimer_regs.h"

#include "gen/imx_qtimer_events.h"
#include "gen/imx_qtimer_state.h"

static sint32 imx_qtimer_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	ImxQtimer *u = instance;
	return athrill_reload_read(&u->timer, address, size, result, u, imx_qtimer_event_read);
}

static sint32 imx_qtimer_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	ImxQtimer *u = instance;
	return athrill_reload_write(&u->timer, address, size, data, u, imx_qtimer_event_write);
}

static sint32 imx_qtimer_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	ImxQtimer *u = instance;
	athrill_reload_tick(&u->timer, clock, result);
	return 0;
}

static sint32 imx_qtimer_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	return athrill_timer_create(args, instance, sizeof(ImxQtimer), IMX_QTIMER_MINIMUM_REGION,
		offsetof(ImxQtimer, timer.base), imx_qtimer_init);
}

static void imx_qtimer_destroy(void *instance)
{
	athrill_timer_destroy(instance);
}

static sint32 imx_qtimer_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	ImxQtimer *u = instance;
	return athrill_timer_connect(&u->timer.base, args);
}

static sint32 imx_qtimer_sample(void *instance, uint32 channel, AthrillDevicePwmSample *sample)
{
	ImxQtimer *u = instance;
	return athrill_reload_sample(&u->timer, channel, sample);
}

static const AthrillDevicePwmProviderOps imx_qtimer_pwm = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	offsetof(AthrillDevicePwmProviderOps, watch), imx_qtimer_sample
};

static sint32 imx_qtimer_reset(void *instance)
{
	return imx_qtimer_event_reset(instance);
}

static void imx_qtimer_fields(void *instance, const AthrillStateIo *io)
{
	imx_qtimer_state_fields(instance, io);
}

static void imx_qtimer_loaded(void *instance)
{
	imx_qtimer_event_loaded(instance);
}

static const AthrillDeviceMmioOps imx_qtimer_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), imx_qtimer_read, imx_qtimer_write
};

static const AthrillDeviceStateOps imx_qtimer_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "nxp,imx-qtimer", 1, NULL,
	imx_qtimer_fields, imx_qtimer_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_nxp_imx_qtimer_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "nxp-imx-qtimer", "1", NULL,
	imx_qtimer_create, imx_qtimer_destroy, &imx_qtimer_mmio, NULL, NULL, NULL,
	imx_qtimer_connect, imx_qtimer_reset, imx_qtimer_tick, &imx_qtimer_pwm, NULL, &imx_qtimer_state
};
