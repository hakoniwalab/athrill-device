/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#ifndef ATHRILL_USB_DEVICE_H
#define ATHRILL_USB_DEVICE_H

#include "athrill_device_if.h"

/* A transaction returns the number of bytes acknowledged (including zero),
 * or one of these handshakes. The host has already checked the address. */
#define USB_NAK (-1)
#define USB_STALL (-2)

typedef struct UsbDevice UsbDevice;
struct UsbDevice {
	void (*reset)(UsbDevice *device);
	uint8 (*address)(const UsbDevice *device);
	sint32 (*setup)(UsbDevice *device, const uint8 data[8]);
	sint32 (*in)(UsbDevice *device, uint8 endpoint, uint8 *data, uint32 size, uint64 ms);
	sint32 (*out)(UsbDevice *device, uint8 endpoint, const uint8 *data, uint32 size, uint64 ms);
};

UsbDevice *usb_input_create(void);
void usb_input_destroy(UsbDevice *device);

/* The input device on the calling CPU thread. Wheel is a relative step. */
void usb_input_key(uint8 usage, std_bool pressed);
void usb_input_pointer(sint32 x, sint32 y, uint8 buttons, sint32 wheel);

#endif
