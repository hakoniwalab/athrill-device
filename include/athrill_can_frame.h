/*
 * What every CAN controller needs to put a frame on athrill-device-bus.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_CAN_FRAME_H
#define ATHRILL_CAN_FRAME_H

#include <stdint.h>

#include "athrill_device_bus.h"

/*
 * This file and can_frame.c need nothing else: no runtime of athrill-device, no allocation, no state. So a target with
 * device models of its own can use them.
 */
#ifdef __cplusplus
extern "C" {
#endif

/* clock_hz / (prescaler * time_quanta). time_quanta: all of a bit, with the synchronisation segment. 0: not possible. */
uint32_t athrill_can_bits_per_second(uint64_t clock_hz, uint32_t prescaler, uint32_t time_quanta);
/* Of the real bits, from the start of the frame to the end of the intermission. data_bps counts with bit_rate_switch
 * only. 0: not a frame. */
uint64_t athrill_can_frame_ns(const AthrillDeviceBusFrame *frame, uint32_t nominal_bps, uint32_t data_bps);
/* The arbitration field in the order on the line: the lower number wins. */
uint32_t athrill_can_priority(const AthrillDeviceBusCan *can);
/* The data length code of 0 to 64 bytes; 16 for a length that CAN does not have. */
uint8_t athrill_can_dlc(uint32_t length);
/* The bytes of a data length code. Classic CAN: codes over 8 are 8 bytes. */
uint32_t athrill_can_length(uint8_t dlc, uint8_t fd);

#ifdef __cplusplus
}
#endif

#endif
