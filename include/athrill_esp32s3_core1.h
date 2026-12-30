/*
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_ESP32S3_CORE1_H
#define ATHRILL_ESP32S3_CORE1_H

#include "athrill_state.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
	ATHRILL_ESP32S3_CORE1_RUNS,
	ATHRILL_ESP32S3_CORE1_STANDS,	/* and goes on where it is */
	ATHRILL_ESP32S3_CORE1_RESET	/* and begins at its reset vector */
} AthrillEsp32s3Core1Mode;

typedef struct {
	uint32_t control, message;
} AthrillEsp32s3Core1;

void athrill_esp32s3_core1_reset(AthrillEsp32s3Core1 *control);
/* offset 0: CORE_1_CONTROL_0, 4: CORE_1_CONTROL_1. 0, or -1 for an access that they do not have. */
int athrill_esp32s3_core1_read(const AthrillEsp32s3Core1 *control, uint32_t offset, uint32_t size, uint32_t *value);
int athrill_esp32s3_core1_write(AthrillEsp32s3Core1 *control, uint32_t offset, uint32_t size, uint32_t value);
AthrillEsp32s3Core1Mode athrill_esp32s3_core1_mode(const AthrillEsp32s3Core1 *control);
void athrill_esp32s3_core1_fields(AthrillEsp32s3Core1 *control, const AthrillStateIo *io);

#ifdef __cplusplus
}
#endif
#endif
