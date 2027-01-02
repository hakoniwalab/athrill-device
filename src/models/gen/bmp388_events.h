/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef BMP388_EVENTS_H
#define BMP388_EVENTS_H

#include "athrill_device_if.h"

#include "../athrill_pressure_impl.h"

static const AthrillPressureLayout bmp388_layout = {
	.least_degrees = BMP388_LEAST_DEGREES,
	.most_degrees = BMP388_MOST_DEGREES,
	.most_rate = BMP388_MOST_RATE,
	.most_times = BMP388_MOST_TIMES,
	.p1 = BMP388_P1,
	.p10 = BMP388_P10,
	.p11 = BMP388_P11,
	.p2 = BMP388_P2,
	.p3 = BMP388_P3,
	.p4 = BMP388_P4,
	.p5 = BMP388_P5,
	.p6 = BMP388_P6,
	.p7 = BMP388_P7,
	.p8 = BMP388_P8,
	.p9 = BMP388_P9,
	.period_us = BMP388_PERIOD_US,
	.restart = BMP388_RESTART,
	.sample_us = BMP388_SAMPLE_US,
	.start_us = BMP388_START_US,
	.t1 = BMP388_T1,
	.t2 = BMP388_T2,
	.t3 = BMP388_T3,
	.checksum = BMP388_CHECKSUM,
	.coefficients = BMP388_COEFFICIENTS,
	.command = BMP388_COMMAND,
	.data = BMP388_DATA,
	.error = BMP388_ERROR,
	.filter = BMP388_FILTER,
	.id = BMP388_ID,
	.power = BMP388_POWER,
	.rate = BMP388_RATE,
	.revision = BMP388_REVISION,
	.status = BMP388_STATUS,
	.times = BMP388_TIMES,
	.command_error = BMP388_COMMAND_ERROR,
	.command_ready = BMP388_COMMAND_READY,
	.mode = BMP388_MODE,
	.pressure_on = BMP388_PRESSURE_ON,
	.pressure_ready = BMP388_PRESSURE_READY,
	.pressure_times = BMP388_PRESSURE_TIMES,
	.setting_error = BMP388_SETTING_ERROR,
	.temperature_on = BMP388_TEMPERATURE_ON,
	.temperature_ready = BMP388_TEMPERATURE_READY,
	.temperature_times = BMP388_TEMPERATURE_TIMES,
	.reset = {
		[BMP388_ID] = BMP388_ID_RESET,
		[BMP388_REVISION] = BMP388_REVISION_RESET,
	},
	.keep = {
		[BMP388_POWER] = BMP388_POWER_KEEP,
		[BMP388_TIMES] = BMP388_TIMES_KEEP,
		[BMP388_RATE] = BMP388_RATE_KEEP,
	},
	.refuse = {
		[BMP388_FILTER] = BMP388_FILTER_REFUSE,
	},
};

#endif
