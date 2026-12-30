/*
 * The registers with which core 0 of the ESP32-S3 starts and stops core 1.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_esp32s3_core1.h"

enum { CONTROL_0 = 0, CONTROL_1 = 4 };
enum { RUNSTALL = 1, CLKGATE_EN = 2, RESETING = 4, CONTROL_BITS = 7 };

void athrill_esp32s3_core1_reset(AthrillEsp32s3Core1 *c)
{
	c->control = RESETING;
	c->message = 0;
}

static int valid(uint32_t offset, uint32_t size)
{
	return size == 4 && (offset == CONTROL_0 || offset == CONTROL_1);
}

int athrill_esp32s3_core1_read(const AthrillEsp32s3Core1 *c, uint32_t offset, uint32_t size, uint32_t *value)
{
	if (!valid(offset, size)) {
		return -1;
	}
	*value = offset == CONTROL_0 ? c->control : c->message;
	return 0;
}

int athrill_esp32s3_core1_write(AthrillEsp32s3Core1 *c, uint32_t offset, uint32_t size, uint32_t value)
{
	if (!valid(offset, size)) {
		return -1;
	}
	if (offset == CONTROL_0) {
		c->control = value & CONTROL_BITS;
	} else {
		c->message = value;
	}
	return 0;
}

AthrillEsp32s3Core1Mode athrill_esp32s3_core1_mode(const AthrillEsp32s3Core1 *c)
{
	if (c->control & RESETING) {
		return ATHRILL_ESP32S3_CORE1_RESET;
	}
	return c->control == CLKGATE_EN ? ATHRILL_ESP32S3_CORE1_RUNS : ATHRILL_ESP32S3_CORE1_STANDS;
}

void athrill_esp32s3_core1_fields(AthrillEsp32s3Core1 *c, const AthrillStateIo *io)
{
	ATHRILL_STATE_U32(io, c, control, CONTROL_BITS);
	ATHRILL_STATE_U32(io, c, message, UINT32_MAX);
}
