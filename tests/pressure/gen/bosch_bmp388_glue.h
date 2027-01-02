/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef PRESSURE_GLUE_H
#define PRESSURE_GLUE_H

#include "athrill_device_if.h"

extern const AthrillDeviceModelOps athrill_device_bosch_bmp388_model;
static const AthrillDeviceModelOps *const model = &athrill_device_bosch_bmp388_model;
static const PressureRegister registers[] = {
	[REG_CHECKSUM] = {0x30, 0x0, 0x0, 0x0, 0xff},
	[REG_COEFFICIENTS] = {0x31, 0x0, 0x0, 0x0, 0xff},
	[REG_COMMAND] = {0x7e, 0x0, 0x0, 0x0, 0x0},
	[REG_DATA] = {0x4, 0x0, 0x0, 0x0, 0xff},
	[REG_ERROR] = {0x2, 0x0, 0x0, 0x0, 0x6},
	[REG_FILTER] = {0x1f, 0x0, 0x0, 0xe, 0x0},
	[REG_ID] = {0x0, 0x50, 0x0, 0x0, 0x0},
	[REG_POWER] = {0x1b, 0x0, 0x33, 0x0, 0x0},
	[REG_RATE] = {0x1d, 0x0, 0x1f, 0x0, 0x0},
	[REG_REVISION] = {0x1, 0x1, 0x0, 0x0, 0x0},
	[REG_STATUS] = {0x3, 0x0, 0x0, 0x0, 0x70},
	[REG_TIMES] = {0x1c, 0x0, 0x3f, 0x0, 0x0},
};

static const PressureSetting settings[] = {
	{offsetof(AthrillPressureLayout, least_degrees), (-40)},
	{offsetof(AthrillPressureLayout, most_degrees), 0x55U},
	{offsetof(AthrillPressureLayout, most_rate), 0x11U},
	{offsetof(AthrillPressureLayout, most_times), 0x5U},
	{offsetof(AthrillPressureLayout, p1), 0x6710U},
	{offsetof(AthrillPressureLayout, p10), 0x7U},
	{offsetof(AthrillPressureLayout, p11), 0x2U},
	{offsetof(AthrillPressureLayout, p2), 0x3C7CU},
	{offsetof(AthrillPressureLayout, p3), 0xCU},
	{offsetof(AthrillPressureLayout, p4), 0x3U},
	{offsetof(AthrillPressureLayout, p5), 0x5DCU},
	{offsetof(AthrillPressureLayout, p6), 0x2EE0U},
	{offsetof(AthrillPressureLayout, p7), 0x9U},
	{offsetof(AthrillPressureLayout, p8), (-4)},
	{offsetof(AthrillPressureLayout, p9), 0x190U},
	{offsetof(AthrillPressureLayout, period_us), 0x1388U},
	{offsetof(AthrillPressureLayout, restart), 0xB6U},
	{offsetof(AthrillPressureLayout, sample_us), 0x7D0U},
	{offsetof(AthrillPressureLayout, start_us), 0x384U},
	{offsetof(AthrillPressureLayout, t1), 0x6978U},
	{offsetof(AthrillPressureLayout, t2), 0x4650U},
	{offsetof(AthrillPressureLayout, t3), (-5)},
	{offsetof(AthrillPressureLayout, checksum), 0x30U},
	{offsetof(AthrillPressureLayout, coefficients), 0x31U},
	{offsetof(AthrillPressureLayout, command), 0x7EU},
	{offsetof(AthrillPressureLayout, data), 0x4U},
	{offsetof(AthrillPressureLayout, error), 0x2U},
	{offsetof(AthrillPressureLayout, filter), 0x1FU},
	{offsetof(AthrillPressureLayout, id), 0x0U},
	{offsetof(AthrillPressureLayout, power), 0x1BU},
	{offsetof(AthrillPressureLayout, rate), 0x1DU},
	{offsetof(AthrillPressureLayout, revision), 0x1U},
	{offsetof(AthrillPressureLayout, status), 0x3U},
	{offsetof(AthrillPressureLayout, times), 0x1CU},
	{offsetof(AthrillPressureLayout, command_error), 0x2U},
	{offsetof(AthrillPressureLayout, command_ready), 0x10U},
	{offsetof(AthrillPressureLayout, mode), 0x30U},
	{offsetof(AthrillPressureLayout, pressure_on), 0x1U},
	{offsetof(AthrillPressureLayout, pressure_ready), 0x20U},
	{offsetof(AthrillPressureLayout, pressure_times), 0x7U},
	{offsetof(AthrillPressureLayout, setting_error), 0x4U},
	{offsetof(AthrillPressureLayout, temperature_on), 0x2U},
	{offsetof(AthrillPressureLayout, temperature_ready), 0x40U},
	{offsetof(AthrillPressureLayout, temperature_times), 0x38U},
};

#define TEST_LEAST_DEGREES (-40)
#define TEST_MOST_DEGREES 0x55U
#define TEST_MOST_RATE 0x11U
#define TEST_MOST_TIMES 0x5U
#define TEST_P1 0x6710U
#define TEST_P10 0x7U
#define TEST_P11 0x2U
#define TEST_P2 0x3C7CU
#define TEST_P3 0xCU
#define TEST_P4 0x3U
#define TEST_P5 0x5DCU
#define TEST_P6 0x2EE0U
#define TEST_P7 0x9U
#define TEST_P8 (-4)
#define TEST_P9 0x190U
#define TEST_PERIOD_US 0x1388U
#define TEST_RESTART 0xB6U
#define TEST_SAMPLE_US 0x7D0U
#define TEST_START_US 0x384U
#define TEST_T1 0x6978U
#define TEST_T2 0x4650U
#define TEST_T3 (-5)
#define TEST_BYTE 0xFFU
#define TEST_COMMAND_ERROR 0x2U
#define TEST_COMMAND_READY 0x10U
#define TEST_MODE 0x30U
#define TEST_PRESSURE_ON 0x1U
#define TEST_PRESSURE_READY 0x20U
#define TEST_PRESSURE_TIMES 0x7U
#define TEST_RATES 0x1FU
#define TEST_SETTING_ERROR 0x4U
#define TEST_SMOOTHING 0xEU
#define TEST_TEMPERATURE_ON 0x2U
#define TEST_TEMPERATURE_READY 0x40U
#define TEST_TEMPERATURE_TIMES 0x38U

#endif
