/* SPDX-License-Identifier: MIT */
#include "bt_radio.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

void bt_radio_data(BtRadio *chip, const uint8 *packet, uint32 size)
{
	/* The host may send one just before it hears of the end of the connection. */
	if (!le_connection_send(&chip->hci.le.connection, packet, size) && chip->hci.le.connection.open) {
		fprintf(stderr, "INFO: Bluetooth: a data packet that is not possible now\n");
	}
}

static uint64 radio_now(void *context)
{
	const BtRadio *chip = context;

	return chip->ops->time_now(chip->target);
}

static uint64 radio_send(void *context, const uint8 *data, uint32 size, uint32 usec)
{
	BtRadio *chip = context;
	const AthrillDeviceBusFrame frame = {.data = data, .size = size};
	const uint64 now = radio_now(chip), start = chip->air_end > now ? chip->air_end : now;
	const uint64 length = le_clocks(&chip->hci.le.port, usec);

	if (chip->on_bus) {
		(void)chip->resources->bus_submit(chip->context, start, length, &frame);
	}
	chip->air_end = start + length;
	return chip->air_end;
}

static std_bool to_host(void *context, uint8 type, const uint8 *packet, uint32 size, std_bool may_be_lost)
{
	BtRadio *chip = context;

	if (type == 4U && !hci_event_enabled(&chip->hci, packet[0])) {
		return TRUE;
	}
	if (!h4_to_host(&chip->h4, type, packet, size, may_be_lost)) {
		return FALSE;
	}
	chip->resources->request_tick(chip->context);
	return TRUE;
}

static void radio_wake(void *context)
{
	BtRadio *chip = context;

	chip->resources->request_tick(chip->context);
}

static const LePortOps radio = {radio_now, radio_send, to_host, radio_wake};

void bt_radio_init(BtRadio *chip, const AthrillDeviceCreateArgs *args)
{
	const AthrillDeviceNode *node = args->node;
	const void *address;
	uint32 size;

	chip->ops = args->target_ops;
	chip->target = args->target;
	if (node->ops->get_property && node->ops->get_property(node->context, "local-bd-address", &address, &size) == 0 &&
	    size == 6U) {
		for (uint32 i = 0; i < 6U; i++) {
			chip->hci.address[i] = ((const uint8 *)address)[5U - i];
		}
	}
	if (!memcmp(chip->hci.address, (uint8[6]){0}, 6U)) {
		memcpy(chip->hci.address, (uint8[6]){1, 0, 0, 0, 0, 2}, 6U);
	}
	chip->hci.le.port.ops = &radio;
	chip->hci.le.port.context = chip;
	chip->hci.le.port.rate.hz = chip->ops->time_frequency_hz(chip->target);
}

/* The air between machines: a bus of the kind radio */
sint32 bt_radio_connect(BtRadio *chip, const AthrillDeviceConnectArgs *args,
			const AthrillDeviceBusListenerOps *listener, void *instance)
{
	const AthrillDeviceResourceOps *resources = args->resources;
	sint32 connected;

	chip->resources = resources;
	chip->context = args->context;
	if (resources->struct_size < offsetof(AthrillDeviceResourceOps, bus_frame_start) + sizeof(resources->bus_frame_start) ||
	    resources->bus_connect == NULL) {
		return 0;
	}
	connected = resources->bus_connect(chip->context, ATHRILL_DEVICE_BUS_RADIO, listener, instance);
	chip->on_bus = connected == 1;
	return connected < 0 ? -1 : 0;
}

void bt_radio_reset(BtRadio *chip, std_bool enabled)
{
	memset(&chip->h4, 0, sizeof(chip->h4));
	hci_reset(&chip->hci);
	chip->air_end = 0U;
	if (chip->on_bus) {
		chip->resources->bus_set_state(chip->context, enabled ? ATHRILL_DEVICE_BUS_CAN_RECEIVE : 0U);
	}
}

void bt_radio_received(BtRadio *chip, const AthrillDeviceBusFrame *frame)
{
	le_link_receive(&chip->hci.le, chip->resources->bus_frame_start(chip->context), frame->data, frame->size);
}

uint64 bt_radio_tick(BtRadio *chip, uint64 now)
{
	const uint64 next = le_link_tick(&chip->hci.le, now);

	return next == ATHRILL_DEVICE_NO_EVENT ? next : next - now;
}
