/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * The i.MX RT1064 eDMA and DMAMUX (nxp,imx-edma).
 * Two regions, 32 channels and 17 interrupts. Requests select a source
 * with one cell, or with the second of two. Transfers run on ticks.
 */
#include "models.h"
#include "gen/imx_edma_regs.h"

#include "gen/imx_edma_events.h"
#include "gen/imx_edma_state.h"

static sint32 imx_edma_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	return athrill_dma_read(instance, address, size, result);
}

static sint32 imx_edma_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	return athrill_dma_write(instance, address, size, data);
}

static sint32 imx_edma_tick(void *instance, uint64 cycle, AthrillDeviceTickResult *result)
{
	return athrill_dma_tick(instance, cycle, result);
}

static sint32 imx_edma_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	return athrill_dma_connect(instance, args);
}

static sint32 imx_edma_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	return athrill_dma_create(args, instance, sizeof(AthrillDmaDescriptor), &imx_edma_layout);
}

static void imx_edma_destroy(void *instance)
{
	free(instance);
}

static sint32 imx_edma_reset(void *instance)
{
	return athrill_dma_reset(instance);
}

static void imx_edma_fields(void *instance, const AthrillStateIo *io)
{
	imx_edma_state_fields(instance, io);
}

static void imx_edma_loaded(void *instance)
{
	athrill_dma_loaded(instance);
}

static const AthrillDeviceMmioOps imx_edma_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), imx_edma_read, imx_edma_write
};

static const AthrillDeviceStateOps imx_edma_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "nxp,imx-edma", 1, NULL,
	imx_edma_fields, imx_edma_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_nxp_imx_edma_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "nxp-imx-edma", "1", NULL,
	imx_edma_create, imx_edma_destroy, &imx_edma_mmio, NULL, NULL, NULL,
	imx_edma_connect, imx_edma_reset, imx_edma_tick, NULL, NULL, &imx_edma_state
};
