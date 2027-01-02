/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef DMA_GLUE_H
#define DMA_GLUE_H

#include "athrill_device_if.h"

extern const AthrillDeviceModelOps athrill_device_nxp_imx_edma_model;
static const AthrillDeviceModelOps *const model = &athrill_device_nxp_imx_edma_model;
static const uint64 regions[] = {0x400e8000, 0x400ec000};
static const DmaRegister registers[] = {
	[REG_ATTR] = {0x4, 0x0, 0x707ffff, 0xf8f80000, 0x0},
	[REG_CDNE] = {0x1c, 0x0, 0x0, 0x0, 0x0},
	[REG_CEEI] = {0x18, 0x0, 0x0, 0x0, 0x0},
	[REG_CERQ] = {0x1a, 0x0, 0x0, 0x0, 0x0},
	[REG_CERR] = {0x1e, 0x0, 0x0, 0x0, 0x0},
	[REG_CHCFG] = {0x0, 0x0, 0x8000007f, 0x60000000, 0x0},
	[REG_CINT] = {0x1f, 0x0, 0x0, 0x0, 0x0},
	[REG_CITER] = {0x14, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_CR] = {0x0, 0x400, 0x532, 0x300cc, 0x80000000},
	[REG_CSR] = {0x1c, 0x0, 0xffffdfff, 0x0, 0x0},
	[REG_DADDR] = {0x10, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_DCHPRI] = {0x100, 0x0, 0xcf, 0x0, 0x30},
	[REG_DLASTSGA] = {0x18, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_EARS] = {0x44, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_EEI] = {0x14, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_ERQ] = {0xc, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_ERR] = {0x2c, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_ES] = {0x4, 0x0, 0xdfff, 0x0, 0x80000000},
	[REG_HRS] = {0x34, 0x0, 0x0, 0x0, 0xffffffff},
	[REG_IRQ_BITS] = {0x24, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_NBYTES] = {0x8, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_SADDR] = {0x0, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_SEEI] = {0x19, 0x0, 0x0, 0x0, 0x0},
	[REG_SERQ] = {0x1b, 0x0, 0x0, 0x0, 0x0},
	[REG_SLAST] = {0xc, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_SSRT] = {0x1d, 0x0, 0x0, 0x0, 0x0},
	[REG_TCD] = {0x1000, 0x0, 0x0, 0x0, 0x0},
};

static const DmaSetting settings[] = {
	{offsetof(AthrillDmaLayout, channels), 0x20U},
	{offsetof(AthrillDmaLayout, groups), 0x2U},
	{offsetof(AthrillDmaLayout, interrupts), 0x11U},
	{offsetof(AthrillDmaLayout, max_size_code), 0x2U},
	{offsetof(AthrillDmaLayout, minimum_mux), 0x80U},
	{offsetof(AthrillDmaLayout, minimum_region), 0x1400U},
	{offsetof(AthrillDmaLayout, priority_xor), 0x3U},
	{offsetof(AthrillDmaLayout, share), 0x1000U},
	{offsetof(AthrillDmaLayout, sources), 0x80U},
	{offsetof(AthrillDmaLayout, stride), 0x20U},
	{offsetof(AthrillDmaLayout, window), 0x4000U},
	{offsetof(AthrillDmaLayout, attr_refuse), 0xF8F80000U},
	{offsetof(AthrillDmaLayout, cdne), 0x1CU},
	{offsetof(AthrillDmaLayout, ceei), 0x18U},
	{offsetof(AthrillDmaLayout, cerq), 0x1AU},
	{offsetof(AthrillDmaLayout, cerr), 0x1EU},
	{offsetof(AthrillDmaLayout, chcfg), 0x0U},
	{offsetof(AthrillDmaLayout, chcfg_keep), 0x8000007FU},
	{offsetof(AthrillDmaLayout, chcfg_refuse), 0x60000000U},
	{offsetof(AthrillDmaLayout, cint), 0x1FU},
	{offsetof(AthrillDmaLayout, cr), 0x0U},
	{offsetof(AthrillDmaLayout, cr_reset), 0x400U},
	{offsetof(AthrillDmaLayout, cr_keep), 0x532U},
	{offsetof(AthrillDmaLayout, cr_refuse), 0x300CCU},
	{offsetof(AthrillDmaLayout, dchpri), 0x100U},
	{offsetof(AthrillDmaLayout, dchpri_keep), 0xCFU},
	{offsetof(AthrillDmaLayout, ears), 0x44U},
	{offsetof(AthrillDmaLayout, ears_keep), 0xFFFFFFFFU},
	{offsetof(AthrillDmaLayout, eei), 0x14U},
	{offsetof(AthrillDmaLayout, eei_keep), 0xFFFFFFFFU},
	{offsetof(AthrillDmaLayout, erq), 0xCU},
	{offsetof(AthrillDmaLayout, erq_keep), 0xFFFFFFFFU},
	{offsetof(AthrillDmaLayout, err), 0x2CU},
	{offsetof(AthrillDmaLayout, err_keep), 0xFFFFFFFFU},
	{offsetof(AthrillDmaLayout, es), 0x4U},
	{offsetof(AthrillDmaLayout, es_keep), 0xDFFFU},
	{offsetof(AthrillDmaLayout, hrs), 0x34U},
	{offsetof(AthrillDmaLayout, irq_bits), 0x24U},
	{offsetof(AthrillDmaLayout, irq_bits_keep), 0xFFFFFFFFU},
	{offsetof(AthrillDmaLayout, seei), 0x19U},
	{offsetof(AthrillDmaLayout, serq), 0x1BU},
	{offsetof(AthrillDmaLayout, ssrt), 0x1DU},
	{offsetof(AthrillDmaLayout, tcd), 0x1000U},
	{offsetof(AthrillDmaLayout, active), 0x80000000U},
	{offsetof(AthrillDmaLayout, biter), 0xFFFF0000U},
	{offsetof(AthrillDmaLayout, busy), 0x40U},
	{offsetof(AthrillDmaLayout, chpri), 0xFU},
	{offsetof(AthrillDmaLayout, command_all), 0x40U},
	{offsetof(AthrillDmaLayout, command_channel), 0x1FU},
	{offsetof(AthrillDmaLayout, count), 0x7FFF0000U},
	{offsetof(AthrillDmaLayout, cpe), 0x4000U},
	{offsetof(AthrillDmaLayout, dae), 0x20U},
	{offsetof(AthrillDmaLayout, dbe), 0x1U},
	{offsetof(AthrillDmaLayout, doe), 0x10U},
	{offsetof(AthrillDmaLayout, doff), 0xFFFFU},
	{offsetof(AthrillDmaLayout, done), 0x80U},
	{offsetof(AthrillDmaLayout, dreq), 0x8U},
	{offsetof(AthrillDmaLayout, dsize), 0x70000U},
	{offsetof(AthrillDmaLayout, elink), 0x80000000U},
	{offsetof(AthrillDmaLayout, enbl), 0x80000000U},
	{offsetof(AthrillDmaLayout, errchn), 0x1F00U},
	{offsetof(AthrillDmaLayout, esg), 0x10U},
	{offsetof(AthrillDmaLayout, gpe), 0x8000U},
	{offsetof(AthrillDmaLayout, grp0pri), 0x100U},
	{offsetof(AthrillDmaLayout, grp1pri), 0x400U},
	{offsetof(AthrillDmaLayout, grppri), 0x30U},
	{offsetof(AthrillDmaLayout, halt), 0x20U},
	{offsetof(AthrillDmaLayout, hoe), 0x10U},
	{offsetof(AthrillDmaLayout, inthalf), 0x4U},
	{offsetof(AthrillDmaLayout, intmajor), 0x2U},
	{offsetof(AthrillDmaLayout, linkch), 0x3E000000U},
	{offsetof(AthrillDmaLayout, linked_count), 0x1FF0000U},
	{offsetof(AthrillDmaLayout, majorelink), 0x20U},
	{offsetof(AthrillDmaLayout, majorlinkch), 0x1F00U},
	{offsetof(AthrillDmaLayout, nce), 0x8U},
	{offsetof(AthrillDmaLayout, nop), 0x80U},
	{offsetof(AthrillDmaLayout, sae), 0x80U},
	{offsetof(AthrillDmaLayout, sbe), 0x2U},
	{offsetof(AthrillDmaLayout, sge), 0x4U},
	{offsetof(AthrillDmaLayout, soe), 0x40U},
	{offsetof(AthrillDmaLayout, soff), 0xFFFFU},
	{offsetof(AthrillDmaLayout, source), 0x7FU},
	{offsetof(AthrillDmaLayout, ssize), 0x7000000U},
	{offsetof(AthrillDmaLayout, start), 0x1U},
	{offsetof(AthrillDmaLayout, vld), 0x80000000U},
	{offsetof(AthrillDmaLayout, word_mask) + 0, 0xFFFFFFFFU},
	{offsetof(AthrillDmaLayout, word_mask) + 4, 0x707FFFFU},
	{offsetof(AthrillDmaLayout, word_mask) + 8, 0xFFFFFFFFU},
	{offsetof(AthrillDmaLayout, word_mask) + 12, 0xFFFFFFFFU},
	{offsetof(AthrillDmaLayout, word_mask) + 16, 0xFFFFFFFFU},
	{offsetof(AthrillDmaLayout, word_mask) + 20, 0xFFFFFFFFU},
	{offsetof(AthrillDmaLayout, word_mask) + 24, 0xFFFFFFFFU},
	{offsetof(AthrillDmaLayout, word_mask) + 28, 0xFFFFDFFFU},
};

#define TEST_CHANNELS 0x20U
#define TEST_GROUPS 0x2U
#define TEST_INTERRUPTS 0x11U
#define TEST_MAX_SIZE_CODE 0x2U
#define TEST_MINIMUM_MUX 0x80U
#define TEST_MINIMUM_REGION 0x1400U
#define TEST_PRIORITY_XOR 0x3U
#define TEST_SHARE 0x1000U
#define TEST_SOURCES 0x80U
#define TEST_STRIDE 0x20U
#define TEST_WINDOW 0x4000U
#define TEST_A_ON 0x20000000U
#define TEST_ACTIVE 0x80000000U
#define TEST_BITER 0xFFFF0000U
#define TEST_BUSY 0x40U
#define TEST_BWC 0xC000U
#define TEST_CHPRI 0xFU
#define TEST_CLM 0x40U
#define TEST_COMMAND_ALL 0x40U
#define TEST_COMMAND_CHANNEL 0x1FU
#define TEST_COUNT 0x7FFF0000U
#define TEST_CPE 0x4000U
#define TEST_CX 0x20000U
#define TEST_DAE 0x20U
#define TEST_DBE 0x1U
#define TEST_DMOD 0xF80000U
#define TEST_DOE 0x10U
#define TEST_DOFF 0xFFFFU
#define TEST_DONE 0x80U
#define TEST_DPA 0x40U
#define TEST_DREQ 0x8U
#define TEST_DSIZE 0x70000U
#define TEST_ECP 0x80U
#define TEST_ECX 0x10000U
#define TEST_EDBG 0x2U
#define TEST_ELINK 0x80000000U
#define TEST_EMLM 0x80U
#define TEST_ENBL 0x80000000U
#define TEST_ERCA 0x4U
#define TEST_ERGA 0x8U
#define TEST_ERRCHN 0x1F00U
#define TEST_ESG 0x10U
#define TEST_FULL 0xFFFFFFFFU
#define TEST_GPE 0x8000U
#define TEST_GRP0PRI 0x100U
#define TEST_GRP1PRI 0x400U
#define TEST_GRPPRI 0x30U
#define TEST_HALT 0x20U
#define TEST_HOE 0x10U
#define TEST_INTHALF 0x4U
#define TEST_INTMAJOR 0x2U
#define TEST_LINKCH 0x3E000000U
#define TEST_LINKED_COUNT 0x1FF0000U
#define TEST_MAJORELINK 0x20U
#define TEST_MAJORLINKCH 0x1F00U
#define TEST_NCE 0x8U
#define TEST_NOP 0x80U
#define TEST_SAE 0x80U
#define TEST_SBE 0x2U
#define TEST_SGE 0x4U
#define TEST_SMOD 0xF8000000U
#define TEST_SOE 0x40U
#define TEST_SOFF 0xFFFFU
#define TEST_SOURCE 0x7FU
#define TEST_SSIZE 0x7000000U
#define TEST_START 0x1U
#define TEST_TRIG 0x40000000U
#define TEST_VLD 0x80000000U

#endif
