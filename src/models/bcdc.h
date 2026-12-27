/* SPDX-License-Identifier: MIT */
#ifndef BCDC_H
#define BCDC_H

#include "athrill_device_if.h"

#define BCDC_HEADER 16U

typedef struct {
	uint32 command;
	uint16 id;
	uint8 interface;
	std_bool set;
	const uint8 *data;
	uint32 size;
} BcdcRequest;

typedef sint32 (*BcdcHandler)(void *context, const BcdcRequest *request, uint8 *answer, uint32 *size);

uint32 bcdc_exchange(const uint8 *data, uint32 size, uint8 *reply, uint32 capacity,
                     BcdcHandler handler, void *context);

#endif
