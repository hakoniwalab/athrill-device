/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef SDHCI_GLUE_H
#define SDHCI_GLUE_H

#include "athrill_device_if.h"

extern const AthrillDeviceModelOps athrill_device_nxp_usdhc_model;
static const AthrillDeviceModelOps *const model = &athrill_device_nxp_usdhc_model;
static const uint64 regions[] = {0x402c0000};
static const SdhciRegister registers[] = {
	[REG_ADMA] = {0x58, 0x0, 0xfffffffc, 0x0, 0x0},
	[REG_ADMA_ERROR] = {0x54, 0x0, 0xf, 0x0, 0x0},
	[REG_ARGUMENT] = {0x8, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_AUTO_ERROR] = {0x3c, 0x0, 0x2, 0xc00000, 0x0},
	[REG_BLOCK] = {0x4, 0x10000, 0xffff1fff, 0x0, 0x0},
	[REG_BOOT] = {0xc4, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_CAPABILITIES] = {0x40, 0x7f3b407, 0x0, 0x0, 0x0},
	[REG_CLOCK] = {0x2c, 0x80800f, 0x8fffff, 0x0, 0x0},
	[REG_COMMAND] = {0xc, 0x0, 0x3ffb0000, 0x0, 0x0},
	[REG_CONTROL] = {0x28, 0x8800020, 0x7f9c022e, 0x30110, 0x0},
	[REG_DATA] = {0x20, 0x0, 0x0, 0x0, 0x0},
	[REG_DLL] = {0x60, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_DLL_STATUS] = {0x64, 0x200, 0x0, 0x0, 0x0},
	[REG_ENABLE] = {0x34, 0x0, 0x157f51ff, 0x0, 0x0},
	[REG_FORCE] = {0x50, 0x0, 0x0, 0xffffffff, 0x0},
	[REG_MODE] = {0x48, 0x80000000, 0x82000037, 0x1c000c8, 0x0},
	[REG_PRESENT] = {0x24, 0x0, 0x0, 0x0, 0xffffffff},
	[REG_RESPONSE] = {0x10, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_RESPONSE1] = {0x14, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_RESPONSE2] = {0x18, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_RESPONSE3] = {0x1c, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_SDMA] = {0x0, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_SIGNAL] = {0x38, 0x0, 0x157f51ff, 0x0, 0x0},
	[REG_STATUS] = {0x30, 0x0, 0x1119003b, 0x0, 0x8000},
	[REG_TUNE] = {0x68, 0x0, 0xffffffff, 0x0, 0x0},
	[REG_TUNING_CONTROL] = {0xcc, 0x212800, 0xffffffff, 0x0, 0x0},
	[REG_VENDOR] = {0xc0, 0x30007809, 0xffffffff, 0x0, 0x0},
	[REG_VENDOR2] = {0xc8, 0x19006, 0xffffffff, 0x0, 0x0},
	[REG_WATERMARK] = {0x44, 0x8100810, 0xffffffff, 0x0, 0x0},
};

static const SdhciSetting settings[] = {
	{offsetof(AthrillSdhciLayout, bad_fetch), 0x9U},
	{offsetof(AthrillSdhciLayout, boundary_bytes), 0x0U},
	{offsetof(AthrillSdhciLayout, detect), 0x1U},
	{offsetof(AthrillSdhciLayout, idle), 0xFF808088U},
	{offsetof(AthrillSdhciLayout, least), 0x4U},
	{offsetof(AthrillSdhciLayout, minimum_region), 0xD0U},
	{offsetof(AthrillSdhciLayout, most), 0x1000U},
	{offsetof(AthrillSdhciLayout, ready_each), 0x1U},
	{offsetof(AthrillSdhciLayout, window), 0x4000U},
	{offsetof(AthrillSdhciLayout, adma), 0x58U},
	{offsetof(AthrillSdhciLayout, adma_error), 0x54U},
	{offsetof(AthrillSdhciLayout, argument), 0x8U},
	{offsetof(AthrillSdhciLayout, auto_error), 0x3CU},
	{offsetof(AthrillSdhciLayout, block), 0x4U},
	{offsetof(AthrillSdhciLayout, clock), 0x2CU},
	{offsetof(AthrillSdhciLayout, command), 0xCU},
	{offsetof(AthrillSdhciLayout, control), 0x28U},
	{offsetof(AthrillSdhciLayout, data), 0x20U},
	{offsetof(AthrillSdhciLayout, enable), 0x34U},
	{offsetof(AthrillSdhciLayout, mode), 0x48U},
	{offsetof(AthrillSdhciLayout, present), 0x24U},
	{offsetof(AthrillSdhciLayout, response), 0x10U},
	{offsetof(AthrillSdhciLayout, sdma), 0x0U},
	{offsetof(AthrillSdhciLayout, signal), 0x38U},
	{offsetof(AthrillSdhciLayout, status), 0x30U},
	{offsetof(AthrillSdhciLayout, action), 0x30U},
	{offsetof(AthrillSdhciLayout, adma2), 0x200U},
	{offsetof(AthrillSdhciLayout, answer), 0x30000U},
	{offsetof(AthrillSdhciLayout, auto12), 0x4U},
	{offsetof(AthrillSdhciLayout, auto_fail), 0x1000000U},
	{offsetof(AthrillSdhciLayout, auto_timeout), 0x2U},
	{offsetof(AthrillSdhciLayout, bad_length), 0x4U},
	{offsetof(AthrillSdhciLayout, bad_move), 0x3U},
	{offsetof(AthrillSdhciLayout, blocks), 0xFFFF0000U},
	{offsetof(AthrillSdhciLayout, busy), 0x6U},
	{offsetof(AthrillSdhciLayout, by_dma), 0x1U},
	{offsetof(AthrillSdhciLayout, can_read), 0x800U},
	{offsetof(AthrillSdhciLayout, can_write), 0x400U},
	{offsetof(AthrillSdhciLayout, card_in), 0x10000U},
	{offsetof(AthrillSdhciLayout, complete), 0x1U},
	{offsetof(AthrillSdhciLayout, count), 0x2U},
	{offsetof(AthrillSdhciLayout, dma_fail), 0x10000000U},
	{offsetof(AthrillSdhciLayout, dma_irq), 0x8U},
	{offsetof(AthrillSdhciLayout, dma_kind), 0x300U},
	{offsetof(AthrillSdhciLayout, ended), 0x2U},
	{offsetof(AthrillSdhciLayout, errors), 0x1FFF0000U},
	{offsetof(AthrillSdhciLayout, index), 0x3F000000U},
	{offsetof(AthrillSdhciLayout, index_check), 0x100000U},
	{offsetof(AthrillSdhciLayout, last), 0x2U},
	{offsetof(AthrillSdhciLayout, length), 0xFFFF0000U},
	{offsetof(AthrillSdhciLayout, links), 0x30U},
	{offsetof(AthrillSdhciLayout, little_endian), 0x20U},
	{offsetof(AthrillSdhciLayout, moves), 0x20U},
	{offsetof(AthrillSdhciLayout, multi), 0x20U},
	{offsetof(AthrillSdhciLayout, no_answer), 0x10000U},
	{offsetof(AthrillSdhciLayout, no_data), 0x100000U},
	{offsetof(AthrillSdhciLayout, read_ready), 0x20U},
	{offsetof(AthrillSdhciLayout, reading), 0x200U},
	{offsetof(AthrillSdhciLayout, reads), 0x10U},
	{offsetof(AthrillSdhciLayout, reset_all), 0x1000000U},
	{offsetof(AthrillSdhciLayout, reset_command), 0x2000000U},
	{offsetof(AthrillSdhciLayout, reset_data), 0x4000000U},
	{offsetof(AthrillSdhciLayout, size), 0x1FFFU},
	{offsetof(AthrillSdhciLayout, summary), 0x8000U},
	{offsetof(AthrillSdhciLayout, tells), 0x4U},
	{offsetof(AthrillSdhciLayout, type), 0xC00000U},
	{offsetof(AthrillSdhciLayout, valid), 0x1U},
	{offsetof(AthrillSdhciLayout, with_data), 0x200000U},
	{offsetof(AthrillSdhciLayout, write_ready), 0x10U},
	{offsetof(AthrillSdhciLayout, writing), 0x100U},
	{offsetof(AthrillSdhciLayout, wrong_index), 0x80000U},
};

#define TEST_BAD_FETCH 0x9U
#define TEST_BOUNDARY_BYTES 0x0U
#define TEST_DETECT 0x1U
#define TEST_IDLE 0xFF808088U
#define TEST_LEAST 0x4U
#define TEST_MINIMUM_REGION 0xD0U
#define TEST_MOST 0x1000U
#define TEST_READY_EACH 0x1U
#define TEST_WINDOW 0x4000U
#define TEST_ACTION 0x30U
#define TEST_ADMA1 0x100U
#define TEST_ADMA2 0x200U
#define TEST_ALWAYS 0x80000000U
#define TEST_ANSWER 0x30000U
#define TEST_AUTO12 0x4U
#define TEST_AUTO_23 0x80U
#define TEST_AUTO_FAIL 0x1000000U
#define TEST_AUTO_OTHERS 0xFFU
#define TEST_AUTO_TIMEOUT 0x2U
#define TEST_BAD_ENTRY 0x8U
#define TEST_BAD_LENGTH 0x4U
#define TEST_BAD_MOVE 0x3U
#define TEST_BLOCK_GAP 0x4U
#define TEST_BLOCKS 0xFFFF0000U
#define TEST_BURST 0x78000000U
#define TEST_BUSY 0x6U
#define TEST_BY_DMA 0x1U
#define TEST_CAN_READ 0x800U
#define TEST_CAN_WRITE 0x400U
#define TEST_CARD_EVENTS 0x1C0U
#define TEST_CARD_IN 0x10000U
#define TEST_COMPLETE 0x1U
#define TEST_COUNT 0x2U
#define TEST_CRC_CHECK 0x80000U
#define TEST_CRC_OR_END 0x60000U
#define TEST_DAT3_DETECT 0x8U
#define TEST_DATA_CRC_OR_END 0x600000U
#define TEST_DDR 0x8U
#define TEST_DIVIDERS 0xFFFF0U
#define TEST_DMA_FAIL 0x10000000U
#define TEST_DMA_IRQ 0x8U
#define TEST_DMA_KIND 0x300U
#define TEST_ENDED 0x2U
#define TEST_ERRORS 0x1FFF0000U
#define TEST_FEEDBACK 0x2000000U
#define TEST_FULL 0xFFFFFFFFU
#define TEST_HALF_BIG_ENDIAN 0x10U
#define TEST_INDEX 0x3F000000U
#define TEST_INDEX_CHECK 0x100000U
#define TEST_LAST 0x2U
#define TEST_LENGTH 0xFFFF0000U
#define TEST_LINKS 0x30U
#define TEST_LITTLE_ENDIAN 0x20U
#define TEST_MOVES 0x20U
#define TEST_MULTI 0x20U
#define TEST_NIBBLE 0x40U
#define TEST_NO_ANSWER 0x10000U
#define TEST_NO_DATA 0x100000U
#define TEST_READ_READY 0x20U
#define TEST_READ_WAIT 0x1C0000U
#define TEST_READING 0x200U
#define TEST_READS 0x10U
#define TEST_RES0 0xFU
#define TEST_RES23 0x800000U
#define TEST_RESET_ALL 0x1000000U
#define TEST_RESET_COMMAND 0x2000000U
#define TEST_RESET_DATA 0x4000000U
#define TEST_SIZE 0x1FFFU
#define TEST_STOP_AT_GAP 0x30000U
#define TEST_SUMMARY 0x8000U
#define TEST_TELLS 0x4U
#define TEST_TUNES 0x1C00000U
#define TEST_TUNING 0xC00000U
#define TEST_TUNING_EVENTS 0x1000U
#define TEST_TUNING_FAIL 0x4000000U
#define TEST_TUNING_PASSED 0x4000U
#define TEST_TYPE 0xC00000U
#define TEST_VALID 0x1U
#define TEST_WAKEUPS 0x7000000U
#define TEST_WIDTH 0x6U
#define TEST_WITH_DATA 0x200000U
#define TEST_WORD_ADDRESS 0xFFFFFFFCU
#define TEST_WRITE_READY 0x10U
#define TEST_WRITING 0x100U
#define TEST_WRONG_INDEX 0x80000U

#endif
