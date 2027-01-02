/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * The NXP LPI2C as a master (nxp,lpi2c).
 * Commands and data wait in one FIFO of 4 words, and what is read in one of 4
 * bytes. One interrupt, and one DMA request for both. Every byte takes its time.
 */
#include "models.h"
#include "gen/lpi2c_regs.h"

#include "gen/lpi2c_events.h"
#include "gen/lpi2c_state.h"

static sint32 lpi2c_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	return athrill_i2c_read(instance, address, size, result);
}

static sint32 lpi2c_write(void *instance, uint64 address, uint32 size, uint64 data)
{
	return athrill_i2c_write(instance, address, size, data);
}

static sint32 lpi2c_tick(void *instance, uint64 cycle, AthrillDeviceTickResult *result)
{
	return athrill_i2c_tick(instance, cycle, result);
}

static sint32 lpi2c_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	return athrill_i2c_connect(instance, args);
}

static sint32 lpi2c_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	return athrill_i2c_create(args, instance, sizeof(AthrillI2cFifo), &lpi2c_layout);
}

static void lpi2c_destroy(void *instance)
{
	free(instance);
}

static sint32 lpi2c_reset(void *instance)
{
	return athrill_i2c_reset(instance);
}

static void lpi2c_fields(void *instance, const AthrillStateIo *io)
{
	lpi2c_state_fields(instance, io);
}

static void lpi2c_loaded(void *instance)
{
	athrill_i2c_loaded(instance);
}

static const AthrillDeviceMmioOps lpi2c_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), lpi2c_read, lpi2c_write
};

static const AthrillDeviceStateOps lpi2c_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "nxp,lpi2c", 1, NULL,
	lpi2c_fields, lpi2c_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_nxp_lpi2c_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "nxp-lpi2c", "1", NULL,
	lpi2c_create, lpi2c_destroy, &lpi2c_mmio, NULL, NULL, NULL,
	lpi2c_connect, lpi2c_reset, lpi2c_tick, NULL, NULL, &lpi2c_state
};
