/*
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_ESP32S3_INTMTX_H
#define ATHRILL_ESP32S3_INTMTX_H

#include "athrill_state.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ATHRILL_ESP32S3_CORES 2U
#define ATHRILL_ESP32S3_INTMTX_SOURCES 99U

typedef struct {
	uint32_t src[4];
	uint8_t map[ATHRILL_ESP32S3_CORES][ATHRILL_ESP32S3_INTMTX_SOURCES];
	uint8_t gate[ATHRILL_ESP32S3_CORES];
	uint32_t date[ATHRILL_ESP32S3_CORES];

	/* Derived from the saved fields after each change and on load. */
	uint32_t lines[ATHRILL_ESP32S3_CORES];
} AthrillEsp32s3Intmtx;

void athrill_esp32s3_intmtx_reset(AthrillEsp32s3Intmtx *matrix);
void athrill_esp32s3_intmtx_set_source(AthrillEsp32s3Intmtx *matrix, uint32_t source, int asserted);
/* window 0: the interrupt matrix, 1: CPU_INTR_FROM_CPU_0 to 3. 0, or -1 for an access the matrix does not have. */
int athrill_esp32s3_intmtx_read(const AthrillEsp32s3Intmtx *matrix, uint32_t window, uint32_t offset, uint32_t size,
	uint32_t *value);
int athrill_esp32s3_intmtx_write(AthrillEsp32s3Intmtx *matrix, uint32_t window, uint32_t offset, uint32_t size,
	uint32_t value);
/* The levels of the 32 interrupt lines of a core. Those of interrupts that the core makes itself are 0. */
uint32_t athrill_esp32s3_intmtx_lines(const AthrillEsp32s3Intmtx *matrix, uint32_t core);
void athrill_esp32s3_intmtx_fields(AthrillEsp32s3Intmtx *matrix, const AthrillStateIo *io);

#ifdef __cplusplus
}
#endif
#endif
