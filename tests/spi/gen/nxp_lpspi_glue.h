/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef SPI_GLUE_H
#define SPI_GLUE_H

#include "athrill_device_if.h"

extern const AthrillDeviceModelOps athrill_device_nxp_lpspi_model;
static const AthrillDeviceModelOps *const model = &athrill_device_nxp_lpspi_model;
static const uint64 regions[] = {0x4039c000};
static const SpiRegister registers[] = {
	[REG_CCR] = {0x40, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_CFGR0] = {0x20, 0x0, 0x6, 0x301, 0x0},
	[REG_CFGR1] = {0x24, 0x0, 0x4000f07, 0xb070008, 0x0},
	[REG_CR] = {0x10, 0x0, 0xf, 0x0, 0x0},
	[REG_DER] = {0x1c, 0x0, 0x3, 0x0, 0x0},
	[REG_DMR0] = {0x30, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_DMR1] = {0x34, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_FCR] = {0x58, 0x0, 0xf000f, 0x0, 0x0},
	[REG_FSR] = {0x5c, 0x0, 0x0, 0x0, 0x1f001f},
	[REG_IER] = {0x18, 0x0, 0x3f03, 0x0, 0x0},
	[REG_PARAM] = {0x4, 0x40404, 0x0, 0x0, 0x0},
	[REG_RDR] = {0x74, 0x0, 0x0, 0x0, 0xffffffff},
	[REG_RSR] = {0x70, 0x0, 0x0, 0x0, 0x3},
	[REG_SR] = {0x14, 0x0, 0x700, 0x0, 0x1000003},
	[REG_TCR] = {0x60, 0x1f, 0xfb000fff, 0xff0000, 0x0},
	[REG_TDR] = {0x64, 0x0, 0x0, 0x0, 0x0},
	[REG_VERID] = {0x0, 0x1020004, 0x0, 0x0, 0x0},
};

static const SpiSetting settings[] = {
	{offsetof(AthrillSpiLayout, depth), 0x10U},
	{offsetof(AthrillSpiLayout, minimum_region), 0x78U},
	{offsetof(AthrillSpiLayout, window), 0x4000U},
	{offsetof(AthrillSpiLayout, ccr), 0x40U},
	{offsetof(AthrillSpiLayout, cfgr0), 0x20U},
	{offsetof(AthrillSpiLayout, cfgr1), 0x24U},
	{offsetof(AthrillSpiLayout, cr), 0x10U},
	{offsetof(AthrillSpiLayout, der), 0x1CU},
	{offsetof(AthrillSpiLayout, dmr0), 0x30U},
	{offsetof(AthrillSpiLayout, dmr1), 0x34U},
	{offsetof(AthrillSpiLayout, fcr), 0x58U},
	{offsetof(AthrillSpiLayout, fsr), 0x5CU},
	{offsetof(AthrillSpiLayout, ier), 0x18U},
	{offsetof(AthrillSpiLayout, param), 0x4U},
	{offsetof(AthrillSpiLayout, rdr), 0x74U},
	{offsetof(AthrillSpiLayout, rsr), 0x70U},
	{offsetof(AthrillSpiLayout, sr), 0x14U},
	{offsetof(AthrillSpiLayout, tcr), 0x60U},
	{offsetof(AthrillSpiLayout, tdr), 0x64U},
	{offsetof(AthrillSpiLayout, verid), 0x0U},
	{offsetof(AthrillSpiLayout, fcf), 0x200U},
	{offsetof(AthrillSpiLayout, framesz), 0xFFFU},
	{offsetof(AthrillSpiLayout, master), 0x1U},
	{offsetof(AthrillSpiLayout, mbf), 0x1000000U},
	{offsetof(AthrillSpiLayout, men), 0x1U},
	{offsetof(AthrillSpiLayout, rdde), 0x2U},
	{offsetof(AthrillSpiLayout, rdf), 0x2U},
	{offsetof(AthrillSpiLayout, rrf), 0x200U},
	{offsetof(AthrillSpiLayout, rst), 0x2U},
	{offsetof(AthrillSpiLayout, rtf), 0x100U},
	{offsetof(AthrillSpiLayout, rxcount), 0x1F0000U},
	{offsetof(AthrillSpiLayout, rxempty), 0x2U},
	{offsetof(AthrillSpiLayout, rxwater), 0xF0000U},
	{offsetof(AthrillSpiLayout, sof), 0x1U},
	{offsetof(AthrillSpiLayout, tcf), 0x400U},
	{offsetof(AthrillSpiLayout, tdde), 0x1U},
	{offsetof(AthrillSpiLayout, tdf), 0x1U},
	{offsetof(AthrillSpiLayout, txcount), 0x1FU},
	{offsetof(AthrillSpiLayout, txwater), 0xFU},
	{offsetof(AthrillSpiLayout, wcf), 0x100U},
};

#define TEST_DEPTH 0x10U
#define TEST_MINIMUM_REGION 0x78U
#define TEST_WINDOW 0x4000U
#define TEST_AUTOPCS 0x4U
#define TEST_BYSW 0x400000U
#define TEST_CIRFIFO 0x100U
#define TEST_CONT 0x200000U
#define TEST_CONTC 0x100000U
#define TEST_CPHA 0x40000000U
#define TEST_CPOL 0x80000000U
#define TEST_DBGEN 0x8U
#define TEST_DMF 0x2000U
#define TEST_DOZEN 0x4U
#define TEST_FCF 0x200U
#define TEST_FRAMESZ 0xFFFU
#define TEST_FULL 0xFFFFFFFFU
#define TEST_HREN 0x1U
#define TEST_HRPOL 0x2U
#define TEST_HRSEL 0x4U
#define TEST_LSBF 0x800000U
#define TEST_MASTER 0x1U
#define TEST_MATCFG 0x70000U
#define TEST_MBF 0x1000000U
#define TEST_MEN 0x1U
#define TEST_NOSTALL 0x8U
#define TEST_OUTCFG 0x4000000U
#define TEST_PCS 0x3000000U
#define TEST_PCSCFG 0x8000000U
#define TEST_PCSPOL 0xF00U
#define TEST_PINCFG 0x3000000U
#define TEST_PRESCALE 0x38000000U
#define TEST_RDDE 0x2U
#define TEST_RDF 0x2U
#define TEST_RDMO 0x200U
#define TEST_REF 0x1000U
#define TEST_RRF 0x200U
#define TEST_RST 0x2U
#define TEST_RTF 0x100U
#define TEST_RXCOUNT 0x1F0000U
#define TEST_RXEMPTY 0x2U
#define TEST_RXMSK 0x80000U
#define TEST_RXWATER 0xF0000U
#define TEST_SAMPLE 0x2U
#define TEST_SOF 0x1U
#define TEST_TCF 0x400U
#define TEST_TDDE 0x1U
#define TEST_TDF 0x1U
#define TEST_TEF 0x800U
#define TEST_TXCOUNT 0x1FU
#define TEST_TXMSK 0x40000U
#define TEST_TXWATER 0xFU
#define TEST_WCF 0x100U
#define TEST_WIDTH 0x30000U

#endif
