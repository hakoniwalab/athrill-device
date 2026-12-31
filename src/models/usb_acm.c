/* A full-speed CDC ACM serial adapter on a bus between machines.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_clock_rate.h"
#include "serial_line.h"
#include "usb_device.h"

#include <stdlib.h>
#include <string.h>

enum { NOTIFY = 0x81, BULK_OUT = 0x02, BULK_IN = 0x82, PACKET = 64, FIFO_SIZE = 1024 };
enum { SET_LINE = 0x20, GET_LINE = 0x21, SET_CONTROL = 0x22, DTR = 1, RTS = 2 };
enum { IDLE, DATA_IN, LINE_OUT, STATUS_IN };

static const uint8 device_descriptor[] = {
	18, 1, 0, 2, 2, 0, 0, 8, 0, 0, 2, 0, 0, 1, 0, 0, 0, 1
};

static const uint8 configuration[] = {
	9, 2, 67, 0, 2, 1, 0, 0x80, 50,
	9, 4, 0, 0, 1, 2, 2, 0, 0,
	5, 0x24, 0, 0x20, 1,		/* CDC 1.20 */
	5, 0x24, 1, 0, 1,		/* call management */
	4, 0x24, 2, 2,			/* abstract control */
	5, 0x24, 6, 0, 1,		/* union */
	7, 5, NOTIFY, 3, 16, 0, 16,
	9, 4, 1, 0, 2, 0x0a, 0, 0, 0,
	7, 5, BULK_OUT, 2, PACKET, 0, 0,
	7, 5, BULK_IN, 2, PACKET, 0, 0
};

typedef struct {
	UsbDevice device;
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	AthrillClockRate rate;
	const AthrillDeviceResourceOps *resources;
	void *context;
	std_bool on_bus;

	uint8 address;
	std_bool configured;
	AthrillDeviceBusSerial line;
	uint8 control;
	std_bool halted[3];
	std_bool notify, overrun;
	uint64 busy_until;
	uint8 fifo[FIFO_SIZE];
	uint32 head, count;
	std_bool empty_packet;
	std_bool warned_line, warned_full, warned_missing;

	uint8 type, request;
	uint16 value, index, length;
	uint8 stage, sent;
	uint8 data[7];
	const uint8 *reply;
} UsbAcm;

static std_bool listening(const UsbAcm *u)
{
	return u->configured && (u->control & DTR);
}

static void tell_bus(UsbAcm *u, std_bool before)
{
	if (u->on_bus && before != listening(u)) {
		u->resources->bus_set_state(u->context, listening(u) ? ATHRILL_DEVICE_BUS_CAN_RECEIVE : 0U);
	}
}

static void clear_fifo(UsbAcm *u)
{
	u->head = 0;
	u->count = 0;
	u->empty_packet = FALSE;
}

static void acm_reset(UsbDevice *device)
{
	UsbAcm *u = (UsbAcm *)device;
	std_bool before = listening(u);

	/* The bus already owns the frames up to busy_until. */
	u->address = 0;
	u->configured = FALSE;
	u->line = (AthrillDeviceBusSerial){ .baud = 115200, .data_bits = 8, .stop_half_bits = 2 };
	u->control = 0;
	memset(u->halted, 0, sizeof(u->halted));
	u->notify = FALSE;
	u->overrun = FALSE;
	clear_fifo(u);
	u->stage = IDLE;
	u->sent = 0;
	u->type = 0;
	u->request = 0;
	u->value = 0;
	u->index = 0;
	u->length = 0;
	memset(u->data, 0, sizeof(u->data));
	u->reply = NULL;
	tell_bus(u, before);
}

static uint8 acm_address(const UsbDevice *device)
{
	return ((const UsbAcm *)device)->address;
}

static uint16 word(const uint8 *data)
{
	return (uint16)(data[0] | (data[1] << 8));
}

static int endpoint_index(uint16 address)
{
	switch (address) {
	case NOTIFY: return 0;
	case BULK_OUT: return 1;
	case BULK_IN: return 2;
	default: return -1;
	}
}

static std_bool status_request(const UsbAcm *u)
{
	if (u->value || u->length != 2) {
		return FALSE;
	}
	switch (u->type) {
	case 0x80: return u->index == 0;
	case 0x81: return u->configured && u->index < 2;
	case 0x82:
		return u->index == 0 || u->index == 0x80 || (u->configured && endpoint_index(u->index) >= 0);
	default: return FALSE;
	}
}

static uint8 standard_stage(const UsbAcm *u)
{
	switch (u->request) {
	case 0:
		return status_request(u) ? DATA_IN : IDLE;
	case 1:
	case 3:
		return u->type == 2 && u->configured && !u->value && !u->length &&
			endpoint_index(u->index) >= 0 ? STATUS_IN : IDLE;
	case 5:
		return !u->type && !u->index && !u->length && u->value < 128 ? STATUS_IN : IDLE;
	case 6:
		return u->type == 0x80 && !u->index && u->length &&
			(u->value == 0x100 || u->value == 0x200) ? DATA_IN : IDLE;
	case 8:
		return u->type == 0x80 && !u->index && !u->value && u->length == 1 ? DATA_IN : IDLE;
	case 9:
		return !u->type && !u->index && !u->length && u->value <= 1 ? STATUS_IN : IDLE;
	case 10:
	case 11:
		if (!u->configured || u->index >= 2 || u->value) {
			return IDLE;
		}
		if (u->request == 10) {
			return u->type == 0x81 && u->length == 1 ? DATA_IN : IDLE;
		}
		return u->type == 1 && !u->length ? STATUS_IN : IDLE;
	default:
		return IDLE;
	}
}

static uint8 request_stage(const UsbAcm *u)
{
	if (!(u->type & 0x60)) {
		return standard_stage(u);
	}
	if (!u->configured || u->index) {
		return IDLE;
	}
	if (u->type == 0x21 && u->request == SET_CONTROL && !u->length) {
		return STATUS_IN;
	}
	if (u->value || u->length != sizeof(u->data)) {
		return IDLE;
	}
	if (u->type == 0x21 && u->request == SET_LINE) {
		return LINE_OUT;
	}
	return u->type == 0xa1 && u->request == GET_LINE ? DATA_IN : IDLE;
}

static uint32 reply_size(const UsbAcm *u)
{
	if (u->request == 6) {
		uint32 size = u->value == 0x100 ? sizeof(device_descriptor) : sizeof(configuration);

		return size < u->length ? size : u->length;
	}
	return u->length;
}

static const uint8 *reply_data(const UsbAcm *u)
{
	if (u->request == 6) {
		return u->value == 0x100 ? device_descriptor : configuration;
	}
	return u->data;
}

static void prepare_reply(UsbAcm *u)
{
	if (u->request == GET_LINE) {
		for (uint32 i = 0; i < 4; i++) {
			u->data[i] = (uint8)(u->line.baud >> (8 * i));
		}
		u->data[4] = u->line.stop_half_bits - 2;
		u->data[5] = u->line.parity;
		u->data[6] = u->line.data_bits;
	} else if (u->request == 8) {
		u->data[0] = u->configured;
	} else if (u->request == 0 && u->type == 0x82 && endpoint_index(u->index) >= 0) {
		u->data[0] = u->halted[endpoint_index(u->index)];
	}
	u->reply = reply_data(u);
}

static sint32 acm_setup(UsbDevice *device, const uint8 data[8])
{
	UsbAcm *u = (UsbAcm *)device;

	u->type = data[0];
	u->request = data[1];
	u->value = word(&data[2]);
	u->index = word(&data[4]);
	u->length = word(&data[6]);
	u->sent = 0;
	u->reply = NULL;
	memset(u->data, 0, sizeof(u->data));
	u->stage = request_stage(u);
	if (u->stage == DATA_IN) {
		prepare_reply(u);
	}
	/* A refusal comes at the next packet. */
	return 8;
}

static sint32 set_line(UsbAcm *u)
{
	const uint8 *data = u->data;
	uint32 baud = word(data) | ((uint32)word(data + 2) << 16);

	if (!baud || data[4] > 2 || data[5] > 2 || data[6] < 5 || data[6] > 8) {
		return USB_STALL;
	}
	u->line.baud = baud;
	u->line.stop_half_bits = data[4] + 2;
	u->line.parity = data[5];
	u->line.data_bits = data[6];
	return 0;
}

static sint32 finish_request(UsbAcm *u)
{
	std_bool before = listening(u);

	u->stage = IDLE;
	switch (u->request) {
	case SET_LINE:
		return set_line(u);
	case SET_CONTROL:
		if (!(u->control & DTR) && (u->value & DTR)) {
			clear_fifo(u);
		}
		u->control = u->value & (DTR | RTS);
		break;
	case 1:
	case 3:
		u->halted[endpoint_index(u->index)] = u->request == 3;
		break;
	case 5:
		u->address = (uint8)u->value;
		u->configured = FALSE;
		break;
	case 9:
		u->configured = u->value != 0;
		memset(u->halted, 0, sizeof(u->halted));
		u->notify = u->configured;
		break;
	case 11:
		if (u->index == 0) {
			u->halted[0] = FALSE;
		} else {
			u->halted[1] = FALSE;
			u->halted[2] = FALSE;
		}
		break;
	}
	tell_bus(u, before);
	return 0;
}

static sint32 control_in(UsbAcm *u, uint8 *data, uint32 size)
{
	if (u->stage == STATUS_IN) {
		return finish_request(u);
	}
	if (u->stage != DATA_IN) {
		return USB_STALL;
	}
	uint32 count = reply_size(u) - u->sent;

	if (count > size) {
		count = size;
	}
	if (count) {
		memcpy(data, u->reply + u->sent, count);
		u->sent += (uint8)count;
	}
	return (sint32)count;
}

static sint32 control_out(UsbAcm *u, const uint8 *data, uint32 size)
{
	if (u->stage == DATA_IN && !size) {
		u->stage = IDLE;
		u->sent = 0;
		u->reply = NULL;
		return 0;
	}
	if (u->stage == LINE_OUT && size == sizeof(u->data)) {
		memcpy(u->data, data, size);
		u->stage = STATUS_IN;
		return (sint32)size;
	}
	return USB_STALL;
}

static sint32 notification(UsbAcm *u, uint8 *data, uint32 size)
{
	uint8 state[] = { 0xa1, 0x20, 0, 0, 0, 0, 2, 0, 3, 0 };

	if (u->halted[0] || size < sizeof(state)) {
		return USB_STALL;
	}
	if (!u->notify && !u->overrun) {
		return USB_NAK;
	}
	if (u->overrun) {
		state[8] |= 0x40;
	}
	memcpy(data, state, sizeof(state));
	u->notify = FALSE;
	u->overrun = FALSE;
	return sizeof(state);
}

static sint32 acm_in(UsbDevice *device, uint8 endpoint, uint8 *data, uint32 size, uint64 ms)
{
	UsbAcm *u = (UsbAcm *)device;

	(void)ms;
	if (!endpoint) {
		return control_in(u, data, size);
	}
	if (!u->configured) {
		return USB_STALL;
	}
	if (endpoint == 1) {
		return notification(u, data, size);
	}
	if (endpoint != 2 || u->halted[2]) {
		return USB_STALL;
	}
	if (!u->count && !u->empty_packet) {
		return USB_NAK;
	}
	uint32 count = size < PACKET ? size : PACKET;

	if (count > u->count) {
		count = u->count;
	}
	for (uint32 i = 0; i < count; i++) {
		data[i] = u->fifo[u->head];
		u->head = (u->head + 1) % FIFO_SIZE;
	}
	u->count -= count;
	u->empty_packet = count == PACKET && !u->count;
	return (sint32)count;
}

static uint64 character_clocks(const UsbAcm *u)
{
	const AthrillDeviceBusSerial *line = &u->line;
	uint32 halves = 2 * (1 + line->data_bits + (line->parity != 0)) + line->stop_half_bits;

	return athrill_clocks_of_counts(u->rate, halves, 2ULL * line->baud);
}

static sint32 transmit(UsbAcm *u, const uint8 *data, uint32 size)
{
	if (!size) {
		return 0;
	}
	if (!u->on_bus) {
		if (!u->warned_missing) {
			u->warned_missing = TRUE;
			fprintf(stderr, "WARNING: %s: characters are lost: no serial bus\n", u->node->path);
		}
		return (sint32)size;
	}
	uint64 now = u->target_ops->time_now(u->target);
	uint64 clocks = character_clocks(u);
	uint64 from = u->busy_until > now ? u->busy_until : now;
	uint64 booked = from - now;

	if (booked >= PACKET * clocks && booked >= athrill_clock_at_usec_up(u->rate, 2000)) {
		return USB_NAK;
	}
	uint8 byte;
	uint8 mask = (uint8)((1U << u->line.data_bits) - 1U);
	AthrillDeviceBusFrame frame = { .data = &byte, .size = 1, .as.serial = u->line };

	u->busy_until = from + size * clocks;
	for (uint32 i = 0; i < size; i++) {
		byte = data[i] & mask;
		(void)u->resources->bus_submit(u->context, from, clocks, &frame);
		from += clocks;
	}
	return (sint32)size;
}

static sint32 acm_out(UsbDevice *device, uint8 endpoint, const uint8 *data, uint32 size, uint64 ms)
{
	UsbAcm *u = (UsbAcm *)device;

	(void)ms;
	if (!endpoint) {
		return control_out(u, data, size);
	}
	if (!u->configured || endpoint != 2 || u->halted[1] || size > PACKET) {
		return USB_STALL;
	}
	return transmit(u, data, size);
}

static void received(void *instance, uint64 clock, const AthrillDeviceBusFrame *frame)
{
	UsbAcm *u = instance;

	(void)clock;
	if (!listening(u) || !frame->size) {
		return;
	}
	if (!serial_line_matches(&u->line, &frame->as.serial)) {
		serial_line_warn(&u->warned_line, u->node->path, &u->line, &frame->as.serial);
		return;
	}
	if (u->count == FIFO_SIZE) {
		u->overrun = TRUE;
		if (!u->warned_full) {
			u->warned_full = TRUE;
			fprintf(stderr, "WARNING: %s: characters are lost: receive FIFO full\n", u->node->path);
		}
		return;
	}
	u->fifo[(u->head + u->count) % FIFO_SIZE] = frame->data[0];
	u->count++;
	u->empty_packet = FALSE;
}

static const AthrillDeviceBusListenerOps listener = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(listener), received, NULL
};

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceTargetOps *ops = args->target_ops;

	if (!ops || !ops->time_now || !ops->time_frequency_hz) {
		return -1;
	}
	uint64 hz = ops->time_frequency_hz(args->target);

	if (!hz) {
		return -1;
	}
	UsbAcm *u = calloc(1, sizeof(*u));

	if (!u) {
		return -1;
	}
	u->device = (UsbDevice){ acm_reset, acm_address, acm_setup, acm_in, acm_out };
	u->node = args->node;
	u->target_ops = ops;
	u->target = args->target;
	u->rate.hz = hz;
	*instance = u;
	return 0;
}

static sint32 connect_bus(void *instance, const AthrillDeviceConnectArgs *args)
{
	UsbAcm *u = instance;
	const AthrillDeviceResourceOps *ops = args->resources;

	if (ops->struct_size < offsetof(AthrillDeviceResourceOps, bus_connect) + sizeof(ops->bus_connect) ||
	    !ops->bus_connect) {
		return -1;
	}
	sint32 connected = ops->bus_connect(args->context, ATHRILL_DEVICE_BUS_SERIAL, &listener, u);

	if (connected != 1) {
		return connected;
	}
	if (ops->struct_size < offsetof(AthrillDeviceResourceOps, bus_set_state) + sizeof(ops->bus_set_state) ||
	    !ops->bus_submit || !ops->bus_set_state) {
		return -1;
	}
	u->resources = ops;
	u->context = args->context;
	u->on_bus = TRUE;
	return 0;
}

static sint32 reset_model(void *instance)
{
	UsbAcm *u = instance;

	acm_reset(&u->device);
	u->busy_until = 0;	/* the runtime has reset the port: nothing is booked any more */
	return 0;
}

static UsbDevice *usb_device(void *instance)
{
	return &((UsbAcm *)instance)->device;
}

static void control_fields(UsbAcm *u, const AthrillStateIo *io, UsbAcm *saved)
{
	saved->type = ATHRILL_STATE_U8(io, u, type, UINT8_MAX);
	saved->request = ATHRILL_STATE_U8(io, u, request, UINT8_MAX);
	saved->value = ATHRILL_STATE_U16(io, u, value, UINT16_MAX);
	saved->index = ATHRILL_STATE_U16(io, u, index, UINT16_MAX);
	saved->length = ATHRILL_STATE_U16(io, u, length, UINT16_MAX);
	saved->stage = ATHRILL_STATE_U8(io, u, stage, STATUS_IN);
	saved->sent = ATHRILL_STATE_U8(io, u, sent, sizeof(configuration));
	ATHRILL_STATE_BYTES(io, u, data);

	uint8 stage = request_stage(saved);

	/* Once the seven bytes have arrived the line waits for its status. */
	if (saved->stage == STATUS_IN && stage == LINE_OUT) {
		stage = STATUS_IN;
	}
	if ((saved->stage != IDLE && saved->stage != stage) ||
	    (saved->sent && (saved->stage != DATA_IN || saved->sent > reply_size(saved)))) {
		io->refuse(io->context, "an impossible USB serial request");
	} else if (io->mode == ATHRILL_STATE_LOAD) {
		u->reply = u->stage == DATA_IN ? reply_data(u) : NULL;
	}
}

static void usb_acm_fields(void *instance, const AthrillStateIo *io)
{
	UsbAcm *u = instance;
	UsbAcm saved = {0};

	ATHRILL_STATE_U8(io, u, address, 127);
	saved.configured = ATHRILL_STATE_BOOL(io, u, configured);
	uint32 baud = ATHRILL_STATE_U32(io, u, line.baud, UINT32_MAX);
	uint8 bits = ATHRILL_STATE_U8(io, u, line.data_bits, 8);
	ATHRILL_STATE_U8(io, u, line.parity, 2);
	uint8 stops = ATHRILL_STATE_U8(io, u, line.stop_half_bits, 4);

	if (!baud || bits < 5 || stops < 2) {
		io->refuse(io->context, "an impossible USB serial line");
	}
	ATHRILL_STATE_U8(io, u, control, DTR | RTS);
	for (uint32 i = 0; i < 3; i++) {
		ATHRILL_STATE_BOOL(io, u, halted[i]);
	}
	ATHRILL_STATE_BOOL(io, u, notify);
	ATHRILL_STATE_BOOL(io, u, overrun);
	ATHRILL_STATE_U64(io, u, busy_until);
	if (io->mode == ATHRILL_STATE_LOAD) {
		u->head = 0;
	}
	uint32 count = ATHRILL_STATE_U32(io, u, count, FIFO_SIZE);

	for (uint32 i = 0; i < count; i++) {
		ATHRILL_STATE_U8(io, u, fifo[(u->head + i) % FIFO_SIZE], UINT8_MAX);
	}
	std_bool empty_packet = ATHRILL_STATE_BOOL(io, u, empty_packet);

	if (count && empty_packet) {
		io->refuse(io->context, "an impossible USB serial FIFO");
	}
	ATHRILL_STATE_BOOL(io, u, warned_line);
	ATHRILL_STATE_BOOL(io, u, warned_full);
	ATHRILL_STATE_BOOL(io, u, warned_missing);
	control_fields(u, io, &saved);
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "athrill,usb-serial", 1, NULL, usb_acm_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_usb_acm_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "usb-acm", "1", NULL,
	create, free, NULL, NULL, NULL, NULL, connect_bus, reset_model, NULL, NULL, NULL, &state,
	NULL, NULL, usb_device
};
