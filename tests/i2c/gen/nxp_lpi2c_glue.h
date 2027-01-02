/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef I2C_GLUE_H
#define I2C_GLUE_H

#include "athrill_device_if.h"

extern const AthrillDeviceModelOps athrill_device_nxp_lpi2c_model;
static const AthrillDeviceModelOps *const model = &athrill_device_nxp_lpi2c_model;
static const uint64 regions[] = {0x403f0000};
static const I2cRegister registers[] = {
	[REG_CCR0] = {0x48, 0x0, 0x3f3f3f3f, 0x0, 0x0},
	[REG_CCR1] = {0x50, 0x0, 0x3f3f3f3f, 0x0, 0x0},
	[REG_CFGR0] = {0x20, 0x0, 0x6, 0x301, 0x0},
	[REG_CFGR1] = {0x24, 0x0, 0x707, 0x7070000, 0x0},
	[REG_CFGR2] = {0x28, 0x0, 0xf0f0fff, 0x0, 0x0},
	[REG_CFGR3] = {0x2c, 0x0, 0xfff00, 0x0, 0x0},
	[REG_CR] = {0x10, 0x0, 0xf, 0x0, 0x0},
	[REG_DER] = {0x1c, 0x0, 0x3, 0x0, 0x0},
	[REG_DMR] = {0x40, 0x0, 0xff00ff, 0x0, 0x0},
	[REG_FCR] = {0x58, 0x0, 0x30003, 0x0, 0x0},
	[REG_FSR] = {0x5c, 0x0, 0x0, 0x0, 0x70007},
	[REG_IER] = {0x18, 0x0, 0x7f03, 0x0, 0x0},
	[REG_PARAM] = {0x4, 0x202, 0x0, 0x0, 0x0},
	[REG_RDR] = {0x70, 0x0, 0x0, 0x0, 0x40ff},
	[REG_SR] = {0x14, 0x0, 0x1700, 0x0, 0x3000003},
	[REG_TDR] = {0x60, 0x0, 0x0, 0x0, 0x0},
	[REG_VERID] = {0x0, 0x1000003, 0x0, 0x0, 0x0},
};

static const I2cSetting settings[] = {
	{offsetof(AthrillI2cLayout, depth), 0x4U},
	{offsetof(AthrillI2cLayout, minimum_region), 0x74U},
	{offsetof(AthrillI2cLayout, window), 0x4000U},
	{offsetof(AthrillI2cLayout, ccr0), 0x48U},
	{offsetof(AthrillI2cLayout, ccr1), 0x50U},
	{offsetof(AthrillI2cLayout, cfgr0), 0x20U},
	{offsetof(AthrillI2cLayout, cfgr1), 0x24U},
	{offsetof(AthrillI2cLayout, cfgr2), 0x28U},
	{offsetof(AthrillI2cLayout, cfgr3), 0x2CU},
	{offsetof(AthrillI2cLayout, cr), 0x10U},
	{offsetof(AthrillI2cLayout, der), 0x1CU},
	{offsetof(AthrillI2cLayout, dmr), 0x40U},
	{offsetof(AthrillI2cLayout, fcr), 0x58U},
	{offsetof(AthrillI2cLayout, fsr), 0x5CU},
	{offsetof(AthrillI2cLayout, ier), 0x18U},
	{offsetof(AthrillI2cLayout, param), 0x4U},
	{offsetof(AthrillI2cLayout, rdr), 0x70U},
	{offsetof(AthrillI2cLayout, sr), 0x14U},
	{offsetof(AthrillI2cLayout, tdr), 0x60U},
	{offsetof(AthrillI2cLayout, verid), 0x0U},
	{offsetof(AthrillI2cLayout, autostop), 0x100U},
	{offsetof(AthrillI2cLayout, bbf), 0x2000000U},
	{offsetof(AthrillI2cLayout, clkhi), 0x3F00U},
	{offsetof(AthrillI2cLayout, clklo), 0x3FU},
	{offsetof(AthrillI2cLayout, epf), 0x100U},
	{offsetof(AthrillI2cLayout, fef), 0x1000U},
	{offsetof(AthrillI2cLayout, filtscl), 0xF0000U},
	{offsetof(AthrillI2cLayout, ignack), 0x200U},
	{offsetof(AthrillI2cLayout, mbf), 0x1000000U},
	{offsetof(AthrillI2cLayout, men), 0x1U},
	{offsetof(AthrillI2cLayout, ndf), 0x400U},
	{offsetof(AthrillI2cLayout, prescale), 0x7U},
	{offsetof(AthrillI2cLayout, rdde), 0x2U},
	{offsetof(AthrillI2cLayout, rdf), 0x2U},
	{offsetof(AthrillI2cLayout, rrf), 0x200U},
	{offsetof(AthrillI2cLayout, rst), 0x2U},
	{offsetof(AthrillI2cLayout, rtf), 0x100U},
	{offsetof(AthrillI2cLayout, rxcount), 0x70000U},
	{offsetof(AthrillI2cLayout, rxempty), 0x4000U},
	{offsetof(AthrillI2cLayout, rxwater), 0x30000U},
	{offsetof(AthrillI2cLayout, sdf), 0x200U},
	{offsetof(AthrillI2cLayout, tdde), 0x1U},
	{offsetof(AthrillI2cLayout, tdf), 0x1U},
	{offsetof(AthrillI2cLayout, txcount), 0x7U},
	{offsetof(AthrillI2cLayout, txwater), 0x3U},
};

#define TEST_DEPTH 0x4U
#define TEST_MINIMUM_REGION 0x74U
#define TEST_WINDOW 0x4000U
#define TEST_ALF 0x800U
#define TEST_AUTOSTOP 0x100U
#define TEST_BBF 0x2000000U
#define TEST_BUSIDLE 0xFFFU
#define TEST_CIRFIFO 0x100U
#define TEST_CLKHI 0x3F00U
#define TEST_CLKLO 0x3FU
#define TEST_DATA 0xFFU
#define TEST_DATAVD 0x3F000000U
#define TEST_DBGEN 0x8U
#define TEST_DMF 0x4000U
#define TEST_DOZEN 0x4U
#define TEST_EPF 0x100U
#define TEST_FEF 0x1000U
#define TEST_FILTSCL 0xF0000U
#define TEST_FILTSDA 0xF000000U
#define TEST_HREN 0x1U
#define TEST_HRPOL 0x2U
#define TEST_HRSEL 0x4U
#define TEST_IGNACK 0x200U
#define TEST_MATCFG 0x70000U
#define TEST_MATCH0 0xFFU
#define TEST_MATCH1 0xFF0000U
#define TEST_MBF 0x1000000U
#define TEST_MEN 0x1U
#define TEST_NDF 0x400U
#define TEST_PINCFG 0x7000000U
#define TEST_PINLOW 0xFFF00U
#define TEST_PLTF 0x2000U
#define TEST_PRESCALE 0x7U
#define TEST_RDDE 0x2U
#define TEST_RDF 0x2U
#define TEST_RDMO 0x200U
#define TEST_RRF 0x200U
#define TEST_RST 0x2U
#define TEST_RTF 0x100U
#define TEST_RXCOUNT 0x70000U
#define TEST_RXEMPTY 0x4000U
#define TEST_RXWATER 0x30000U
#define TEST_SDF 0x200U
#define TEST_SETHOLD 0x3F0000U
#define TEST_TDDE 0x1U
#define TEST_TDF 0x1U
#define TEST_TIMECFG 0x400U
#define TEST_TXCOUNT 0x7U
#define TEST_TXWATER 0x3U

#endif
