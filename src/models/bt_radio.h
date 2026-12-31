/* SPDX-License-Identifier: MIT */
#ifndef BT_RADIO_H
#define BT_RADIO_H

#include "h4.h"

typedef struct {
	const AthrillDeviceTargetOps *ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	std_bool on_bus;
	uint64 air_end;
	Hci hci;
	H4 h4;
} BtRadio;

void bt_radio_init(BtRadio *chip, const AthrillDeviceCreateArgs *args);
sint32 bt_radio_connect(BtRadio *chip, const AthrillDeviceConnectArgs *args,
			const AthrillDeviceBusListenerOps *listener, void *instance);
void bt_radio_reset(BtRadio *chip, std_bool enabled);
void bt_radio_received(BtRadio *chip, const AthrillDeviceBusFrame *frame);
uint64 bt_radio_tick(BtRadio *chip, uint64 now);
void bt_radio_data(BtRadio *chip, const uint8 *packet, uint32 size);

#endif
