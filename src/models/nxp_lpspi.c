/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * The NXP LPSPI as a master (nxp,lpspi).
 * Two FIFOs of 16 words, one interrupt and two DMA requests. Words are
 * exchanged at once with the chip that its chip-select line has chosen.
 */
#include "models.h"
#include "gen/lpspi_regs.h"

#include "gen/lpspi_events.h"
#include "gen/lpspi_state.h"

static sint32 lpspi_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	return athrill_spi_read(instance, address, size, result);
}

static sint32 lpspi_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	return athrill_spi_write(instance, address, size, data);
}

static sint32 lpspi_tick(void *instance, uint64 cycle, AthrillDeviceTickResult *result)
{
	return athrill_spi_tick(instance, cycle, result);
}

static sint32 lpspi_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	return athrill_spi_connect(instance, args);
}

static sint32 lpspi_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	return athrill_spi_create(args, instance, sizeof(AthrillSpiFifo), &lpspi_layout);
}

static void lpspi_destroy(void *instance)
{
	athrill_spi_destroy(instance);
}

static sint32 lpspi_reset(void *instance)
{
	return athrill_spi_reset(instance);
}

static void lpspi_fields(void *instance, const AthrillStateIo *io)
{
	lpspi_state_fields(instance, io);
}

static void lpspi_loaded(void *instance)
{
	athrill_spi_loaded(instance);
}

static const AthrillDeviceMmioOps lpspi_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), lpspi_read, lpspi_write
};

static const AthrillDeviceStateOps lpspi_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "nxp,lpspi", 1, NULL,
	lpspi_fields, lpspi_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_nxp_lpspi_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "nxp-lpspi", "1", NULL,
	lpspi_create, lpspi_destroy, &lpspi_mmio, NULL, NULL, NULL,
	lpspi_connect, lpspi_reset, lpspi_tick, NULL, NULL, &lpspi_state
};
