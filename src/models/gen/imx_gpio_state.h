/* SPDX-License-Identifier: MIT */
/* Generated. Please report a mistake as an issue or a pull request instead of editing this file. */
#ifndef IMX_GPIO_STATE_H
#define IMX_GPIO_STATE_H

#include "athrill_device_if.h"

static void imx_gpio_state_fields(ImxGpio *u, const AthrillStateIo *io)
{
	imx_gpio_regs_state(&u->regs, io);
	athrill_gpio_state(&u->bank, io);
}

#endif
