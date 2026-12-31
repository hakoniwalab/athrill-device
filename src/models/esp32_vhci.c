/* Bluetooth LE over registers. SPDX-License-Identifier: MIT */
#include "models.h"
#include "bt_radio.h"

#include <stdlib.h>
#include <string.h>

enum {
	STATUS = 0x00, TX = 0x04, TX_READY = 0x08, RX_LENGTH = 0x0c, RX = 0x10, SENT = 0x14,
	WORD0 = 0x18, WORD3 = 0x24
};

enum { IDLE, INITIALISED, ENABLED };

typedef struct {
	uint64 base;
	uint32 status;
	std_bool sent;
	uint32 remaining;	/* bytes left after the first read of a packet */
	uint32 words[4];
	BtRadio radio;
} Vhci;

static void command(void *context, uint16 opcode, const uint8 *data, uint8 length, HciReply *reply)
{
	BtRadio *radio = context;

	if (opcode >= 0xfc00U) {
		reply->status = HCI_UNKNOWN;
		return;
	}
	hci_command(&radio->hci, opcode, data, length, reply);
}

static void data_packet(void *context, const uint8 *packet, uint32 size)
{
	bt_radio_data(context, packet, size);
}

static const H4Host host = {command, data_packet};

static void change_status(Vhci *v, uint32 status)
{
	if (status > ENABLED || (status != v->status + 1U && v->status != status + 1U)) {
		return;
	}
	if (status == ENABLED || v->status == ENABLED) {
		v->sent = FALSE;
		v->remaining = 0U;
		bt_radio_reset(&v->radio, status == ENABLED);
		v->radio.resources->request_tick(v->radio.context);
	}
	if (status == IDLE) {
		memset(v->words, 0, sizeof(v->words));
	}
	v->status = status;
}

/* H4 puts only whole events and ACL packets into the output. */
static uint32 rx_length(const Vhci *v)
{
	const H4 *h4 = &v->radio.h4;
	const uint8 *packet = h4->output + h4->head;
	uint32 size = v->remaining;

	if (size || !h4->count) {
		return size <= h4->count ? size : 0U;
	}
	if (h4->count >= 3U && packet[0] == 4U) {
		size = 3U + packet[2];
	}
	else if (h4->count >= 5U && packet[0] == 2U) {
		size = 5U + le_get16(packet + 3);
	}
	return size <= h4->count ? size : 0U;
}

static uint8 receive(Vhci *v)
{
	H4 *h4 = &v->radio.h4;
	uint32 length = rx_length(v);

	if (!length) {
		return 0U;
	}
	v->remaining = length - 1U;
	h4->count--;
	return h4->output[h4->head++];
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Vhci *v = instance;
	uint64 offset = address - v->base;

	if (!value || size != 4U || (offset & 3U) || offset > WORD3) {
		return -1;
	}
	switch (offset) {
	case STATUS: *value = v->status; break;
	case TX_READY: *value = v->status == ENABLED && h4_ready(&v->radio.h4); break;
	case RX_LENGTH: *value = rx_length(v); break;
	case RX: *value = receive(v); break;
	case SENT: *value = v->sent; break;
	case TX: return -1;
	default: *value = v->words[(offset - WORD0) / 4U]; break;
	}
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Vhci *v = instance;
	uint64 offset = address - v->base;

	if (size != 4U || (offset & 3U) || offset > WORD3) {
		return -1;
	}
	switch (offset) {
	case STATUS:
		change_status(v, (uint32)value);
		break;
	case TX:
		if (v->status == ENABLED && h4_receive(&v->radio.h4, (uint8)value, &host, &v->radio)) {
			v->sent = TRUE;
		}
		break;
	case SENT:
		if (value & 1U) {
			v->sent = FALSE;
		}
		break;
	case TX_READY: case RX_LENGTH: case RX:
		return -1;
	default:
		v->words[(offset - WORD0) / 4U] = (uint32)value;
	}
	return 0;
}

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(mmio), read_mmio, write_mmio
};

static void radio_received(void *instance, uint64 now, const AthrillDeviceBusFrame *frame)
{
	Vhci *v = instance;

	(void)now;
	if (v->status == ENABLED) {
		bt_radio_received(&v->radio, frame);
	}
}

static const AthrillDeviceBusListenerOps bus_listener = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(bus_listener), radio_received, NULL
};

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	uint64 base, size;

	if (!node->ops->get_reg || node->ops->get_reg(node->context, 0U, &base, &size) != 0 ||
	    (base & 3U) || size < WORD3 + 4U) {
		return -1;
	}
	Vhci *v = calloc(1U, sizeof(*v));

	if (!v) {
		return -1;
	}
	v->base = base;
	bt_radio_init(&v->radio, args);
	*instance = v;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Vhci *v = instance;

	return bt_radio_connect(&v->radio, args, &bus_listener, v);
}

static sint32 reset(void *instance)
{
	Vhci *v = instance;

	v->status = IDLE;
	v->sent = FALSE;
	v->remaining = 0U;
	memset(v->words, 0, sizeof(v->words));
	bt_radio_reset(&v->radio, FALSE);
	v->radio.resources->request_tick(v->radio.context);
	return 0;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Vhci *v = instance;

	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->next_event_interval = v->status == ENABLED ? bt_radio_tick(&v->radio, now) : ATHRILL_DEVICE_NO_EVENT;
	return 0;
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Vhci *v = instance;

	ATHRILL_STATE_U32(io, v, status, ENABLED);
	ATHRILL_STATE_BOOL(io, v, sent);
	ATHRILL_STATE_U32(io, v, remaining, H4_REPLY);
	for (uint32 i = 0; i < 4U; i++) {
		ATHRILL_STATE_U32(io, v, words[i], UINT32_MAX);
	}
	ATHRILL_STATE_U64(io, v, radio.air_end);
	h4_state(&v->radio.h4, io);
	hci_state(&v->radio.hci, io);
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "athrill,esp32-vhci", 1, NULL, fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_esp32_vhci_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "esp32-vhci", "1", NULL,
	create, free, &mmio, NULL, NULL, NULL, connect, reset, tick, NULL, NULL, &state
};
