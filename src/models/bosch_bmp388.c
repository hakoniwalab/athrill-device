/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * The Bosch BMP388 pressure and temperature chip on I2C (bosch,bmp388).
 * Single and repeated measurements. The coefficients are not those of a real chip.
 */
#include "models.h"
#include "gen/bmp388_regs.h"

#include "gen/bmp388_events.h"
#include "gen/bmp388_state.h"

static sint32 bmp388_transfer(void *instance, AthrillDeviceI2cMessage *messages, uint32 count)
{
	return athrill_pressure_transfer(instance, messages, count);
}

static std_bool bmp388_start(void *instance, std_bool read)
{
	return athrill_pressure_start(instance, read);
}

static void bmp388_write_byte(void *instance, uint8 data)
{
	athrill_pressure_write_byte(instance, data);
}

static uint8 bmp388_read_byte(void *instance)
{
	return athrill_pressure_read_byte(instance);
}

static void bmp388_stop(void *instance)
{
	athrill_pressure_stop(instance);
}

static sint32 bmp388_tick(void *instance, uint64 cycle, AthrillDeviceTickResult *result)
{
	return athrill_pressure_tick(instance, cycle, result);
}

static sint32 bmp388_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	return athrill_pressure_connect(instance, args);
}

static sint32 bmp388_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	return athrill_pressure_create(args, instance, sizeof(AthrillPressure), &bmp388_layout);
}

static void bmp388_destroy(void *instance)
{
	free(instance);
}

static sint32 bmp388_reset(void *instance)
{
	return athrill_pressure_reset(instance);
}

static void bmp388_fields(void *instance, const AthrillStateIo *io)
{
	bmp388_state_fields(instance, io);
}

static const AthrillDeviceI2cPeripheralOps bmp388_i2c = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceI2cPeripheralOps), bmp388_transfer,
	bmp388_start, bmp388_write_byte, bmp388_read_byte, bmp388_stop
};

static const AthrillDeviceStateOps bmp388_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "bosch,bmp388", 1, NULL,
	bmp388_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_bosch_bmp388_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bmp388", "1", NULL,
	bmp388_create, bmp388_destroy, NULL, NULL, &bmp388_i2c, NULL,
	bmp388_connect, bmp388_reset, bmp388_tick, NULL, NULL, &bmp388_state
};
