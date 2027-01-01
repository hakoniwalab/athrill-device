/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef AM1808_GPIO_STATE_H
#define AM1808_GPIO_STATE_H

#include "athrill_device_if.h"

static void am1808_gpio_state_fields(Gpio *u, const AthrillStateIo *io)
{
	ATHRILL_GPIO_ARRAY_STATE(AM1808_GPIO_COUNT, AM1808_GPIO_LAST, i, mask,
		ATHRILL_STATE_U32(io, u, pairs[i].direction, mask);
		ATHRILL_STATE_U32(io, u, pairs[i].output, mask);
		ATHRILL_STATE_U32(io, u, pairs[i].input, mask);
		ATHRILL_STATE_U32(io, u, pairs[i].rising, mask);
		ATHRILL_STATE_U32(io, u, pairs[i].falling, mask);
		ATHRILL_STATE_U32(io, u, pairs[i].status, mask);
	);
	ATHRILL_STATE_U32(io, u, bank_enable, 511U);
}

#endif
