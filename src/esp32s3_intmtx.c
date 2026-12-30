/*
 * ESP32-S3 interrupt matrix and the interrupts between its cores.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_esp32s3_intmtx.h"

#include <string.h>

enum {
	FIRST_FROM_CPU = 79, END_FROM_CPU = 83,
	CORE_WINDOW = 0x800,
	STATUS = 0x18c, GATE = 0x19c, DATE = 0x7fc,
	NOWHERE = 16
};

/* The interrupts 6, 7, 11, 15, 16 and 29 are made in the core. */
#define CONNECTED 0xdffe773fU

void athrill_esp32s3_intmtx_reset(AthrillEsp32s3Intmtx *m)
{
	memset(m, 0, sizeof(*m));
	memset(m->map, NOWHERE, sizeof(m->map));
	for (unsigned core = 0; core < ATHRILL_ESP32S3_CORES; core++) {
		m->gate[core] = 1;
		m->date[core] = 0x2012300;
	}
}

static uint32_t source_bit(const AthrillEsp32s3Intmtx *m, unsigned source)
{
	return (m->src[source / 32] >> (source % 32)) & 1U;
}

static void route(AthrillEsp32s3Intmtx *m)
{
	memset(m->lines, 0, sizeof(m->lines));
	for (unsigned source = 0; source < ATHRILL_ESP32S3_INTMTX_SOURCES; source++) {
		if (source_bit(m, source)) {
			for (unsigned core = 0; core < ATHRILL_ESP32S3_CORES; core++) {
				m->lines[core] |= (1U << m->map[core][source]) & CONNECTED;
			}
		}
	}
}

static void set_level(AthrillEsp32s3Intmtx *m, uint32_t source, int asserted)
{
	if (source_bit(m, source) != (asserted != 0)) {
		m->src[source / 32] ^= 1U << (source % 32);
		route(m);
	}
}

void athrill_esp32s3_intmtx_set_source(AthrillEsp32s3Intmtx *m, uint32_t source, int asserted)
{
	if (source < ATHRILL_ESP32S3_INTMTX_SOURCES && (source < FIRST_FROM_CPU || source >= END_FROM_CPU)) {
		set_level(m, source, asserted);
	}
}

static int valid(uint32_t window, uint32_t offset, uint32_t size)
{
	return size == 4 && offset % 4 == 0 &&
		((window == 0 && offset < ATHRILL_ESP32S3_CORES * CORE_WINDOW) || (window == 1 && offset < 16));
}

static uint32_t read_core(const AthrillEsp32s3Intmtx *m, unsigned core, uint32_t offset)
{
	if (offset < STATUS) {
		return m->map[core][offset / 4];
	}
	if (offset < GATE) {
		return m->src[(offset - STATUS) / 4];
	}
	if (offset == GATE) {
		return m->gate[core];
	}
	return offset == DATE ? m->date[core] : 0;
}

int athrill_esp32s3_intmtx_read(const AthrillEsp32s3Intmtx *m, uint32_t window, uint32_t offset, uint32_t size,
	uint32_t *value)
{
	if (!valid(window, offset, size)) {
		return -1;
	}
	if (window == 1) {
		*value = source_bit(m, FIRST_FROM_CPU + offset / 4);
	} else {
		*value = read_core(m, offset / CORE_WINDOW, offset % CORE_WINDOW);
	}
	return 0;
}

static void write_core(AthrillEsp32s3Intmtx *m, unsigned core, uint32_t offset, uint32_t value)
{
	if (offset < STATUS) {
		m->map[core][offset / 4] = value & 31U;
		route(m);
	} else if (offset == GATE) {
		m->gate[core] = value & 1U;
	} else if (offset == DATE) {
		m->date[core] = value & 0xfffffffU;
	}
}

int athrill_esp32s3_intmtx_write(AthrillEsp32s3Intmtx *m, uint32_t window, uint32_t offset, uint32_t size,
	uint32_t value)
{
	if (!valid(window, offset, size)) {
		return -1;
	}
	if (window == 1) {
		set_level(m, FIRST_FROM_CPU + offset / 4, value & 1U);
	} else {
		write_core(m, offset / CORE_WINDOW, offset % CORE_WINDOW, value);
	}
	return 0;
}

uint32_t athrill_esp32s3_intmtx_lines(const AthrillEsp32s3Intmtx *m, uint32_t core)
{
	return m->lines[core];
}

void athrill_esp32s3_intmtx_fields(AthrillEsp32s3Intmtx *m, const AthrillStateIo *io)
{
	for (unsigned i = 0; i < 4; i++) {
		ATHRILL_STATE_U32(io, m, src[i], i == 3 ? 7U : UINT32_MAX);
	}
	for (unsigned core = 0; core < ATHRILL_ESP32S3_CORES; core++) {
		for (unsigned source = 0; source < ATHRILL_ESP32S3_INTMTX_SOURCES; source++) {
			ATHRILL_STATE_U8(io, m, map[core][source], 31);
		}
		ATHRILL_STATE_U8(io, m, gate[core], 1);
		ATHRILL_STATE_U32(io, m, date[core], 0xfffffffU);
	}
	if (io->mode == ATHRILL_STATE_LOAD) {
		route(m);
	}
}
