/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#ifndef ATHRILL_USB_DEVICE_H
#define ATHRILL_USB_DEVICE_H

#include "athrill_device_if.h"
#include "athrill_state.h"

#define USB_NAK ATHRILL_DEVICE_USB_NAK
#define USB_STALL ATHRILL_DEVICE_USB_STALL

typedef AthrillDeviceUsbDevice UsbDevice;

UsbDevice *usb_input_create(void);
void usb_input_destroy(UsbDevice *device);
void usb_input_state(UsbDevice *device, const AthrillStateIo *io);

extern const AthrillDeviceInputOps usb_input_ops;

#endif
