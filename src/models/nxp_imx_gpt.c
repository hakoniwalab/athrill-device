/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * The i.MX RT1064 general purpose timer (nxp,imx-gpt).
 * One free-running counter, three compare channels and a shared interrupt.
 */
#include "models.h"
#include "gen/imx_gpt_regs.h"

#include "gen/imx_gpt_events.h"
#include "gen/imx_gpt_state.h"

static sint32 imx_gpt_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	ImxGpt *u = instance;
	return athrill_timer_read(&u->timer, address, size, result, u, imx_gpt_event_read);
}

static sint32 imx_gpt_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	ImxGpt *u = instance;
	return athrill_timer_write(&u->timer, address, size, data, u, imx_gpt_event_write, imx_gpt_reset_words);
}

static sint32 imx_gpt_tick(void *instance, uint64 clock, AthrillDeviceTickResult *result)
{
	ImxGpt *u = instance;
	athrill_timer_tick(&u->timer, clock, result);
	return 0;
}

static sint32 imx_gpt_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	return athrill_timer_create(args, instance, sizeof(ImxGpt), IMX_GPT_MINIMUM_REGION,
		offsetof(ImxGpt, timer.base), imx_gpt_init);
}

static void imx_gpt_destroy(void *instance)
{
	athrill_timer_destroy(instance);
}

static sint32 imx_gpt_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	ImxGpt *u = instance;
	return athrill_timer_connect(&u->timer.base, args);
}

static sint32 imx_gpt_reset(void *instance)
{
	return imx_gpt_event_reset(instance);
}

static void imx_gpt_fields(void *instance, const AthrillStateIo *io)
{
	imx_gpt_state_fields(instance, io);
}

static void imx_gpt_loaded(void *instance)
{
	imx_gpt_event_loaded(instance);
}

static const AthrillDeviceMmioOps imx_gpt_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), imx_gpt_read, imx_gpt_write
};

static const AthrillDeviceStateOps imx_gpt_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "nxp,imx-gpt", 1, NULL,
	imx_gpt_fields, imx_gpt_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_nxp_imx_gpt_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "nxp-imx-gpt", "1", NULL,
	imx_gpt_create, imx_gpt_destroy, &imx_gpt_mmio, NULL, NULL, NULL,
	imx_gpt_connect, imx_gpt_reset, imx_gpt_tick, NULL, NULL, &imx_gpt_state
};
