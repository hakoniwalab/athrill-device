/*
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_ESP32C3_INTMTX_H
#define ATHRILL_ESP32C3_INTMTX_H

#include "athrill_state.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ATHRILL_ESP32C3_INTMTX_SOURCES 62U

typedef struct {
	uint64_t src;
	uint8_t map[ATHRILL_ESP32C3_INTMTX_SOURCES];
	uint32_t ena, edge, clear, seen;
	uint8_t pri[32], thresh, gate;
	uint32_t date;

	/* Derived from the saved fields after each change and on load. */
	uint32_t level, eip, chosen;
} AthrillEsp32c3Intmtx;

void athrill_esp32c3_intmtx_reset(AthrillEsp32c3Intmtx *controller);
void athrill_esp32c3_intmtx_set_source(AthrillEsp32c3Intmtx *controller, uint32_t source, int asserted);
/* window 0: the interrupt matrix, 1: CPU_INTR_FROM_CPU_0 to 3. 0, or -1 for an access the controller does not have. */
int athrill_esp32c3_intmtx_read(AthrillEsp32c3Intmtx *controller, uint32_t window, uint32_t offset, uint32_t size,
	uint32_t *value);
int athrill_esp32c3_intmtx_write(AthrillEsp32c3Intmtx *controller, uint32_t window, uint32_t offset, uint32_t size,
	uint32_t value);
/* The interrupt offered to the CPU, 1 to 31, or 0. */
uint32_t athrill_esp32c3_intmtx_chosen(const AthrillEsp32c3Intmtx *controller);
void athrill_esp32c3_intmtx_fields(AthrillEsp32c3Intmtx *controller, const AthrillStateIo *io);

#ifdef __cplusplus
}
#endif
#endif
