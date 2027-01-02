/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef ADC_GLUE_H
#define ADC_GLUE_H

#include "athrill_device_if.h"

extern const AthrillDeviceModelOps athrill_device_nxp_imx_adc_model;
static const AthrillDeviceModelOps *const model = &athrill_device_nxp_imx_adc_model;
static const uint64 regions[] = {0x400c4000};
static const AdcRegister registers[] = {
	{0x58, 0x0, 0xf, 0x0, 0x0},
	{0x44, 0x200, 0x1c7ff, 0x3800, 0x0},
	{0x50, 0x0, 0xfff0fff, 0x0, 0x0},
	{0x48, 0x0, 0x2d, 0x52, 0x80},
	{0x4c, 0x0, 0x0, 0x0, 0x3},
	{0x0, 0x1f, 0x9f, 0x0, 0x0},
	{0x4, 0x1f, 0x9f, 0x0, 0x0},
	{0x8, 0x1f, 0x9f, 0x0, 0x0},
	{0xc, 0x1f, 0x9f, 0x0, 0x0},
	{0x10, 0x1f, 0x9f, 0x0, 0x0},
	{0x14, 0x1f, 0x9f, 0x0, 0x0},
	{0x18, 0x1f, 0x9f, 0x0, 0x0},
	{0x1c, 0x1f, 0x9f, 0x0, 0x0},
	{0x20, 0x0, 0x0, 0x0, 0x1},
	{0x54, 0x0, 0x0, 0x1fff, 0x0},
	{0x24, 0x0, 0x0, 0x0, 0x0},
};

static const AdcSetting settings[] = {
	{offsetof(AthrillAdcLayout, calibration), 0x2710U},
	{offsetof(AthrillAdcLayout, data_most), 0xFFFU},
	{offsetof(AthrillAdcLayout, first), 0x3U},
	{offsetof(AthrillAdcLayout, full_scale), 0x2000000U},
	{offsetof(AthrillAdcLayout, inputs), 0xFFFFU},
	{offsetof(AthrillAdcLayout, minimum_region), 0x5CU},
	{offsetof(AthrillAdcLayout, none), 0x80000000U},
	{offsetof(AthrillAdcLayout, read_clears), 0x1U},
	{offsetof(AthrillAdcLayout, result), 0x24U},
	{offsetof(AthrillAdcLayout, start_clears), 0x1U},
	{offsetof(AthrillAdcLayout, window), 0x5CU},
	{offsetof(AthrillAdcLayout, averaging.offset), 0x48U},
	{offsetof(AthrillAdcLayout, averaging.field), 0x20U},
	{offsetof(AthrillAdcLayout, calibrate.offset), 0x48U},
	{offsetof(AthrillAdcLayout, calibrate.field), 0x80U},
	{offsetof(AthrillAdcLayout, channel.offset), 0x0U},
	{offsetof(AthrillAdcLayout, channel.field), 0x1FU},
	{offsetof(AthrillAdcLayout, done.offset), 0x20U},
	{offsetof(AthrillAdcLayout, done.field), 0x1U},
	{offsetof(AthrillAdcLayout, enable.offset), 0x0U},
	{offsetof(AthrillAdcLayout, enable.field), 0x80U},
	{offsetof(AthrillAdcLayout, failed.offset), 0x4CU},
	{offsetof(AthrillAdcLayout, failed.field), 0x2U},
	{offsetof(AthrillAdcLayout, running.offset), 0x4CU},
	{offsetof(AthrillAdcLayout, running.field), 0x1U},
	{offsetof(AthrillAdcLayout, start.offset), 0x0U},
	{offsetof(AthrillAdcLayout, start.field), 0x0U},
	{offsetof(AthrillAdcLayout, bits.offset), 0x44U},
	{offsetof(AthrillAdcLayout, bits.field), 0xCU},
	{offsetof(AthrillAdcLayout, bits.gives[0]), 0x8U},
	{offsetof(AthrillAdcLayout, bits.gives[1]), 0xAU},
	{offsetof(AthrillAdcLayout, bits.gives[2]), 0xCU},
	{offsetof(AthrillAdcLayout, bits.gives[3]), 0x0U},
	{offsetof(AthrillAdcLayout, conversion.offset), 0x44U},
	{offsetof(AthrillAdcLayout, conversion.field), 0xCU},
	{offsetof(AthrillAdcLayout, conversion.gives[0]), 0x11U},
	{offsetof(AthrillAdcLayout, conversion.gives[1]), 0x15U},
	{offsetof(AthrillAdcLayout, conversion.gives[2]), 0x19U},
	{offsetof(AthrillAdcLayout, conversion.gives[3]), 0x0U},
	{offsetof(AthrillAdcLayout, divide.offset), 0x44U},
	{offsetof(AthrillAdcLayout, divide.field), 0x63U},
	{offsetof(AthrillAdcLayout, divide.gives[0]), 0x1U},
	{offsetof(AthrillAdcLayout, divide.gives[1]), 0x2U},
	{offsetof(AthrillAdcLayout, divide.gives[2]), 0x0U},
	{offsetof(AthrillAdcLayout, divide.gives[3]), 0x0U},
	{offsetof(AthrillAdcLayout, divide.gives[4]), 0x2U},
	{offsetof(AthrillAdcLayout, divide.gives[5]), 0x4U},
	{offsetof(AthrillAdcLayout, divide.gives[6]), 0x0U},
	{offsetof(AthrillAdcLayout, divide.gives[7]), 0x0U},
	{offsetof(AthrillAdcLayout, divide.gives[8]), 0x4U},
	{offsetof(AthrillAdcLayout, divide.gives[9]), 0x8U},
	{offsetof(AthrillAdcLayout, divide.gives[10]), 0x0U},
	{offsetof(AthrillAdcLayout, divide.gives[11]), 0x0U},
	{offsetof(AthrillAdcLayout, divide.gives[12]), 0x8U},
	{offsetof(AthrillAdcLayout, divide.gives[13]), 0x10U},
	{offsetof(AthrillAdcLayout, divide.gives[14]), 0x0U},
	{offsetof(AthrillAdcLayout, divide.gives[15]), 0x0U},
	{offsetof(AthrillAdcLayout, sample.offset), 0x44U},
	{offsetof(AthrillAdcLayout, sample.field), 0x310U},
	{offsetof(AthrillAdcLayout, sample.gives[0]), 0x3U},
	{offsetof(AthrillAdcLayout, sample.gives[1]), 0xDU},
	{offsetof(AthrillAdcLayout, sample.gives[2]), 0x5U},
	{offsetof(AthrillAdcLayout, sample.gives[3]), 0x11U},
	{offsetof(AthrillAdcLayout, sample.gives[4]), 0x7U},
	{offsetof(AthrillAdcLayout, sample.gives[5]), 0x15U},
	{offsetof(AthrillAdcLayout, sample.gives[6]), 0x9U},
	{offsetof(AthrillAdcLayout, sample.gives[7]), 0x19U},
	{offsetof(AthrillAdcLayout, samples.offset), 0x44U},
	{offsetof(AthrillAdcLayout, samples.field), 0xC000U},
	{offsetof(AthrillAdcLayout, samples.gives[0]), 0x4U},
	{offsetof(AthrillAdcLayout, samples.gives[1]), 0x8U},
	{offsetof(AthrillAdcLayout, samples.gives[2]), 0x10U},
	{offsetof(AthrillAdcLayout, samples.gives[3]), 0x20U},
	{offsetof(AthrillAdcLayout, stops[17]), 0x1U},
	{offsetof(AthrillAdcLayout, stops[18]), 0x1U},
};

#define TEST_CALIBRATION 0x2710U
#define TEST_DATA_MOST 0xFFFU
#define TEST_FIRST 0x3U
#define TEST_FULL_SCALE 0x2000000U
#define TEST_INPUTS 0xFFFFU
#define TEST_MINIMUM_REGION 0x5CU
#define TEST_NONE 0x80000000U
#define TEST_READ_CLEARS 0x1U
#define TEST_RESULT 0x24U
#define TEST_START_CLEARS 0x1U
#define TEST_WINDOW 0x5CU
#define TEST_ACFE 0x10U
#define TEST_ACFGT 0x8U
#define TEST_ACREN 0x4U
#define TEST_ADACKEN 0x1U
#define TEST_ADACT 0x1U
#define TEST_ADCH 0x1FU
#define TEST_ADCO 0x40U
#define TEST_ADHSC 0x400U
#define TEST_ADICLK 0x3U
#define TEST_ADIV 0x60U
#define TEST_ADLPC 0x80U
#define TEST_ADLSMP 0x10U
#define TEST_ADSTS 0x300U
#define TEST_ADTRG 0x2000U
#define TEST_AIEN 0x80U
#define TEST_AVGE 0x20U
#define TEST_AVGS 0xC000U
#define TEST_CAL_START 0x80U
#define TEST_CALF 0x2U
#define TEST_COCO 0x1U
#define TEST_CODE 0xFU
#define TEST_CV1 0xFFFU
#define TEST_CV2 0xFFF0000U
#define TEST_DMAEN 0x2U
#define TEST_MODE 0xCU
#define TEST_OFFSET 0x1FFFU
#define TEST_OVWREN 0x10000U
#define TEST_REFSEL 0x1800U

#endif
