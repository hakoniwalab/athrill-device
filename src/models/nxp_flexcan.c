/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * The NXP FlexCAN of the i.MX RT (nxp,imx-flexcan).
 * 64 mailboxes for classic CAN and CAN FD frames, and one interrupt,
 * on a bus between machines or alone.
 */
#include "models.h"
#include "gen/imx_flexcan_regs.h"

#include "gen/imx_flexcan_events.h"
#include "gen/imx_flexcan_state.h"

static sint32 imx_flexcan_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	return athrill_can_read(instance, address, size, result);
}

static sint32 imx_flexcan_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	return athrill_can_write(instance, address, size, data);
}

static sint32 imx_flexcan_tick(void *instance, uint64 cycle, AthrillDeviceTickResult *result)
{
	return athrill_can_tick(instance, cycle, result);
}

static sint32 imx_flexcan_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	return athrill_can_connect(instance, args);
}

static sint32 imx_flexcan_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	return athrill_can_create(args, instance, sizeof(AthrillCanMailboxes), &imx_flexcan_layout);
}

static void imx_flexcan_destroy(void *instance)
{
	free(instance);
}

static sint32 imx_flexcan_reset(void *instance)
{
	return athrill_can_reset(instance);
}

static void imx_flexcan_fields(void *instance, const AthrillStateIo *io)
{
	imx_flexcan_state_fields(instance, io);
}

static void imx_flexcan_loaded(void *instance)
{
	athrill_can_loaded(instance);
}

static const AthrillDeviceMmioOps imx_flexcan_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), imx_flexcan_read, imx_flexcan_write
};

static const AthrillDeviceStateOps imx_flexcan_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "nxp,imx-flexcan", 1, NULL,
	imx_flexcan_fields, imx_flexcan_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_nxp_flexcan_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "nxp-flexcan", "1", NULL,
	imx_flexcan_create, imx_flexcan_destroy, &imx_flexcan_mmio, NULL, NULL, NULL,
	imx_flexcan_connect, imx_flexcan_reset, imx_flexcan_tick, NULL, NULL, &imx_flexcan_state
};
