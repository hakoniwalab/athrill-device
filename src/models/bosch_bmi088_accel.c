/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
/*
 * The accelerometer of the Bosch BMI088 on SPI (bosch,bmi088-accel).
 */
#include "models.h"
#include "gen/bmi088_accel_regs.h"

#include "gen/bmi088_accel_events.h"
#include "gen/bmi088_accel_state.h"

static void bmi088_accel_select(void *instance, std_bool selected)
{
	athrill_imu_select(instance, selected);
}

static uint8 bmi088_accel_exchange(void *instance, uint8 mosi)
{
	return athrill_imu_exchange(instance, mosi);
}

static sint32 bmi088_accel_tick(void *instance, uint64 cycle, AthrillDeviceTickResult *result)
{
	return athrill_imu_tick(instance, cycle, result);
}

static sint32 bmi088_accel_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	return athrill_imu_connect(instance, args);
}

static sint32 bmi088_accel_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	return athrill_imu_create(args, instance, sizeof(AthrillImu), &bmi088_accel_layout);
}

static void bmi088_accel_destroy(void *instance)
{
	free(instance);
}

static sint32 bmi088_accel_reset(void *instance)
{
	return athrill_imu_reset(instance);
}

static void bmi088_accel_fields(void *instance, const AthrillStateIo *io)
{
	bmi088_accel_state_fields(instance, io);
}

static const AthrillDeviceSpiPeripheralOps bmi088_accel_spi = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceSpiPeripheralOps), bmi088_accel_select, bmi088_accel_exchange
};

static const AthrillDeviceStateOps bmi088_accel_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "bosch,bmi088-accel", 1, NULL,
	bmi088_accel_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_bosch_bmi088_accel_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bmi088-accel", "1", NULL,
	bmi088_accel_create, bmi088_accel_destroy, NULL, &bmi088_accel_spi, NULL, NULL,
	bmi088_accel_connect, bmi088_accel_reset, bmi088_accel_tick, NULL, NULL, &bmi088_accel_state
};
