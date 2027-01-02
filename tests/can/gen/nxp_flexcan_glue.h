/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef CAN_GLUE_H
#define CAN_GLUE_H

#include "athrill_device_if.h"

extern const AthrillDeviceModelOps athrill_device_nxp_flexcan_model;
static const AthrillDeviceModelOps *const model = &athrill_device_nxp_flexcan_model;
static const uint64 regions[] = {0x401d8000};
static const CanRegister registers[] = {
	[REG_CBT] = {0x50, 0x0, 0xffffffff, 0x0, 0x0, 0xffffffff},
	[REG_CTRL1] = {0x4, 0x0, 0xffffdcff, 0x0, 0x0, 0xffff10ff},
	[REG_CTRL2] = {0x34, 0x800000, 0xcfff5800, 0x8000, 0x0, 0xcfff5800},
	[REG_ECR] = {0x1c, 0x0, 0x0, 0x0, 0xffff, 0x0},
	[REG_ESR1] = {0x20, 0x0, 0x22002, 0x0, 0x403d0, 0x0},
	[REG_FDCBT] = {0xc04, 0x0, 0x3ff77ce7, 0x0, 0x0, 0x3ff77ce7},
	[REG_FDCTRL] = {0xc00, 0x80000100, 0x801b9f00, 0x0, 0x0, 0x1b9f00},
	[REG_IFLAG1] = {0x30, 0x0, 0xffffffff, 0x0, 0x0, 0x0},
	[REG_IFLAG2] = {0x2c, 0x0, 0xffffffff, 0x0, 0x0, 0x0},
	[REG_IMASK1] = {0x28, 0x0, 0xffffffff, 0x0, 0x0, 0x0},
	[REG_IMASK2] = {0x24, 0x0, 0xffffffff, 0x0, 0x0, 0x0},
	[REG_MCR] = {0x0, 0x5080000f, 0xd4ef3b7f, 0x20008000, 0x9100000, 0x233b7f},
	[REG_RX14MASK] = {0x14, 0x0, 0xffffffff, 0x0, 0x0, 0xffffffff},
	[REG_RX15MASK] = {0x18, 0x0, 0xffffffff, 0x0, 0x0, 0xffffffff},
	[REG_RXFGMASK] = {0x48, 0x0, 0xffffffff, 0x0, 0x0, 0xffffffff},
	[REG_RXMGMASK] = {0x10, 0x0, 0xffffffff, 0x0, 0x0, 0xffffffff},
	[REG_TIMER] = {0x8, 0x0, 0x0, 0x0, 0xffff, 0x0},
};

static const CanSetting settings[] = {
	{offsetof(AthrillCanLayout, mailboxes), 0x40U},
	{offsetof(AthrillCanLayout, minimum_region), 0xC08U},
	{offsetof(AthrillCanLayout, ram), 0x80U},
	{offsetof(AthrillCanLayout, rximr), 0x880U},
	{offsetof(AthrillCanLayout, window), 0x4000U},
	{offsetof(AthrillCanLayout, cbt), 0x50U},
	{offsetof(AthrillCanLayout, ctrl1), 0x4U},
	{offsetof(AthrillCanLayout, ctrl2), 0x34U},
	{offsetof(AthrillCanLayout, ecr), 0x1CU},
	{offsetof(AthrillCanLayout, esr1), 0x20U},
	{offsetof(AthrillCanLayout, fdcbt), 0xC04U},
	{offsetof(AthrillCanLayout, fdctrl), 0xC00U},
	{offsetof(AthrillCanLayout, iflag1), 0x30U},
	{offsetof(AthrillCanLayout, iflag2), 0x2CU},
	{offsetof(AthrillCanLayout, imask1), 0x28U},
	{offsetof(AthrillCanLayout, imask2), 0x24U},
	{offsetof(AthrillCanLayout, mcr), 0x0U},
	{offsetof(AthrillCanLayout, rx14mask), 0x14U},
	{offsetof(AthrillCanLayout, rx15mask), 0x18U},
	{offsetof(AthrillCanLayout, rxfgmask), 0x48U},
	{offsetof(AthrillCanLayout, rxmgmask), 0x10U},
	{offsetof(AthrillCanLayout, timer), 0x8U},
	{offsetof(AthrillCanLayout, ackerr), 0x2000U},
	{offsetof(AthrillCanLayout, aen), 0x1000U},
	{offsetof(AthrillCanLayout, btf), 0x80000000U},
	{offsetof(AthrillCanLayout, eacen), 0x10000U},
	{offsetof(AthrillCanLayout, epresdiv), 0x7FE00000U},
	{offsetof(AthrillCanLayout, epropseg), 0xFC00U},
	{offsetof(AthrillCanLayout, epseg1), 0x3E0U},
	{offsetof(AthrillCanLayout, epseg2), 0x1FU},
	{offsetof(AthrillCanLayout, errint), 0x2U},
	{offsetof(AthrillCanLayout, errmsk), 0x4000U},
	{offsetof(AthrillCanLayout, fden), 0x800U},
	{offsetof(AthrillCanLayout, fdrate), 0x80000000U},
	{offsetof(AthrillCanLayout, fltpas), 0x10U},
	{offsetof(AthrillCanLayout, fpresdiv), 0x3FF00000U},
	{offsetof(AthrillCanLayout, fpropseg), 0x7C00U},
	{offsetof(AthrillCanLayout, fpseg1), 0xE0U},
	{offsetof(AthrillCanLayout, fpseg2), 0x7U},
	{offsetof(AthrillCanLayout, frz), 0x40000000U},
	{offsetof(AthrillCanLayout, frzack), 0x1000000U},
	{offsetof(AthrillCanLayout, halt), 0x10000000U},
	{offsetof(AthrillCanLayout, idle), 0x80U},
	{offsetof(AthrillCanLayout, irmq), 0x10000U},
	{offsetof(AthrillCanLayout, lbuf), 0x10U},
	{offsetof(AthrillCanLayout, lom), 0x8U},
	{offsetof(AthrillCanLayout, lpb), 0x1000U},
	{offsetof(AthrillCanLayout, lpmack), 0x100000U},
	{offsetof(AthrillCanLayout, lprioen), 0x2000U},
	{offsetof(AthrillCanLayout, maxmb), 0x7FU},
	{offsetof(AthrillCanLayout, mbdsr0), 0x30000U},
	{offsetof(AthrillCanLayout, mbdsr1), 0x180000U},
	{offsetof(AthrillCanLayout, mdis), 0x80000000U},
	{offsetof(AthrillCanLayout, notrdy), 0x8000000U},
	{offsetof(AthrillCanLayout, presdiv), 0xFF000000U},
	{offsetof(AthrillCanLayout, propseg), 0x7U},
	{offsetof(AthrillCanLayout, pseg1), 0x380000U},
	{offsetof(AthrillCanLayout, pseg2), 0x70000U},
	{offsetof(AthrillCanLayout, rrs), 0x20000U},
	{offsetof(AthrillCanLayout, rxwrn), 0x100U},
	{offsetof(AthrillCanLayout, softrst), 0x2000000U},
	{offsetof(AthrillCanLayout, srxdis), 0x20000U},
	{offsetof(AthrillCanLayout, synch), 0x40000U},
	{offsetof(AthrillCanLayout, twrnint), 0x20000U},
	{offsetof(AthrillCanLayout, twrnmsk), 0x800U},
	{offsetof(AthrillCanLayout, tx), 0x40U},
	{offsetof(AthrillCanLayout, txwrn), 0x200U},
	{offsetof(AthrillCanLayout, wrnen), 0x200000U},
};

#define TEST_MAILBOXES 0x40U
#define TEST_MINIMUM_REGION 0xC08U
#define TEST_RAM 0x80U
#define TEST_RXIMR 0x880U
#define TEST_WINDOW 0x4000U
#define TEST_ACKERR 0x2000U
#define TEST_AEN 0x1000U
#define TEST_BOFFDONEMSK 0x40000000U
#define TEST_BOFFMSK 0x8000U
#define TEST_BOFFREC 0x40U
#define TEST_BTF 0x80000000U
#define TEST_DMA 0x8000U
#define TEST_DOZE 0x40000U
#define TEST_EACEN 0x10000U
#define TEST_EDFLTDIS 0x800U
#define TEST_EPRESDIV 0x7FE00000U
#define TEST_EPROPSEG 0xFC00U
#define TEST_EPSEG1 0x3E0U
#define TEST_EPSEG2 0x1FU
#define TEST_ERRINT 0x2U
#define TEST_ERRMSK 0x4000U
#define TEST_ERRMSKFAST 0x80000000U
#define TEST_FDEN 0x800U
#define TEST_FDRATE 0x80000000U
#define TEST_FLTPAS 0x10U
#define TEST_FPRESDIV 0x3FF00000U
#define TEST_FPROPSEG 0x7C00U
#define TEST_FPSEG1 0xE0U
#define TEST_FPSEG2 0x7U
#define TEST_FRJW 0x70000U
#define TEST_FRZ 0x40000000U
#define TEST_FRZACK 0x1000000U
#define TEST_FULL 0xFFFFFFFFU
#define TEST_HALF 0xFFFFU
#define TEST_HALT 0x10000000U
#define TEST_IDAM 0x300U
#define TEST_IDLE 0x80U
#define TEST_IRMQ 0x10000U
#define TEST_ISOCANFDEN 0x1000U
#define TEST_LBUF 0x10U
#define TEST_LOM 0x8U
#define TEST_LPB 0x1000U
#define TEST_LPMACK 0x100000U
#define TEST_LPRIOEN 0x2000U
#define TEST_MAXMB 0x7FU
#define TEST_MBDSR0 0x30000U
#define TEST_MBDSR1 0x180000U
#define TEST_MDIS 0x80000000U
#define TEST_MRP 0x40000U
#define TEST_NOTRDY 0x8000000U
#define TEST_PRESDIV 0xFF000000U
#define TEST_PREXCEN 0x4000U
#define TEST_PROPSEG 0x7U
#define TEST_PSEG1 0x380000U
#define TEST_PSEG2 0x70000U
#define TEST_RFEN 0x20000000U
#define TEST_RFFN 0xF000000U
#define TEST_RJW 0xC00000U
#define TEST_RRS 0x20000U
#define TEST_RWRNMSK 0x400U
#define TEST_RXERR 0xFF00U
#define TEST_RXWRN 0x100U
#define TEST_SLFWAK 0x400000U
#define TEST_SMP 0x80U
#define TEST_SOFTRST 0x2000000U
#define TEST_SRXDIS 0x20000U
#define TEST_SUPV 0x800000U
#define TEST_SYNCH 0x40000U
#define TEST_TASD 0xF80000U
#define TEST_TDCEN 0x8000U
#define TEST_TDCOFF 0x1F00U
#define TEST_TIMERSRC 0x8000U
#define TEST_TSYN 0x20U
#define TEST_TWRNINT 0x20000U
#define TEST_TWRNMSK 0x800U
#define TEST_TX 0x40U
#define TEST_TXERR 0xFFU
#define TEST_TXWRN 0x200U
#define TEST_WAKMSK 0x4000000U
#define TEST_WAKSRC 0x80000U
#define TEST_WRNEN 0x200000U

#endif
