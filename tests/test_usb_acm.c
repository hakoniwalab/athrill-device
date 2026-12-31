/* CDC ACM through USB packets and the serial bus.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "state_check.h"
#include "test_check.h"

#include <string.h>
#ifdef _WIN32
#define dup _dup
#define dup2 _dup2
#define close _close
#define fileno _fileno
#else
#include <unistd.h>
#endif

enum { HZ = 12000000, FIFO = 1024 };
static const AthrillDeviceModelOps *model = &athrill_device_usb_acm_model;
static const uint8 initial[] = { 0x00, 0xc2, 1, 0, 0, 0, 8 };
static const uint8 slow[] = { 0x80, 0x25, 0, 0, 2, 2, 7 };
static const uint8 fast[] = { 0xc0, 0xc6, 0x2d, 0, 0, 0, 8 };

typedef struct {
	uint64 from, length;
	AthrillDeviceBusSerial line;
	uint8 byte;
} Booking;

static Booking bookings[1024];
static uint32 booked, bus_changes;
static uint64 now;
static std_bool connected;
static uint32 bus_state;
static const AthrillDeviceBusListenerOps *listener;
static void *receiver;
static void *instance;
static AthrillDeviceUsbDevice *usb;

static uint64 clock_now(void *target)
{
	(void)target;
	return now;
}

static uint64 frequency(void *target)
{
	(void)target;
	return HZ;
}

static sint32 connect_bus(void *context, AthrillDeviceBusKind kind,
	const AthrillDeviceBusListenerOps *ops, void *device)
{
	TEST_CHECK(context == &now && kind == ATHRILL_DEVICE_BUS_SERIAL);
	listener = ops;
	receiver = device;
	return connected;
}

static uint64 submit(void *context, uint64 from, uint64 length, const AthrillDeviceBusFrame *frame)
{
	TEST_CHECK(context == &now && connected && frame->size == 1 && booked < 1024);
	bookings[booked++] = (Booking){ from, length, frame->as.serial, frame->data[0] };
	return booked;
}

static void set_state(void *context, uint32 state)
{
	TEST_CHECK(context == &now && connected);
	bus_state = state;
	bus_changes++;
}

static void make(std_bool with_bus)
{
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .time_now = clock_now, .time_frequency_hz = frequency
	};
	static const AthrillDeviceNode node = { .path = "/usb/serial@2" };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .bus_connect = connect_bus, .bus_submit = submit,
		.bus_set_state = set_state
	};
	AthrillDeviceCreateArgs create = { &target, NULL, &node };
	AthrillDeviceConnectArgs connect = { &resources, &now };

	connected = with_bus;
	now = 0;
	booked = 0;
	bus_state = 0;
	bus_changes = 0;
	TEST_CHECK(!model->create(&create, &instance));
	TEST_CHECK(!model->connect(instance, &connect) && !model->reset(instance));
	usb = model->usb_device(instance);
	TEST_CHECK(usb && usb->address(usb) == 0);
}

static void setup(uint8 type, uint8 request, uint16 value, uint16 index, uint16 length)
{
	uint8 packet[] = {
		type, request, (uint8)value, (uint8)(value >> 8), (uint8)index, (uint8)(index >> 8),
		(uint8)length, (uint8)(length >> 8)
	};

	TEST_CHECK(usb->setup(usb, packet) == 8);
}

static sint32 in(uint8 endpoint, uint8 *data, uint32 size)
{
	return usb->in(usb, endpoint, data, size, 0);
}

static sint32 out(uint8 endpoint, const uint8 *data, uint32 size)
{
	return usb->out(usb, endpoint, data, size, 0);
}

static void command(uint8 type, uint8 request, uint16 value, uint16 index)
{
	setup(type, request, value, index, 0);
	TEST_CHECK(in(0, NULL, 0) == 0);
}

static void check_reply(uint8 type, uint8 request, uint16 value, uint16 index, const uint8 *expected, uint32 size)
{
	uint8 bytes[80];

	setup(type, request, value, index, (uint16)size);
	for (uint32 i = 0; i < size; i += 8) {
		uint32 n = size - i < 8 ? size - i : 8;

		TEST_CHECK(in(0, bytes + i, 8) == (sint32)n);
	}
	TEST_CHECK(!memcmp(bytes, expected, size) && out(0, NULL, 0) == 0);
}

static void configure(void)
{
	command(0, 9, 1, 0);
}

static void set_control(uint16 value)
{
	command(0x21, 0x22, value, 0);
}

static void set_line(const uint8 *line, sint32 status)
{
	setup(0x21, 0x20, 0, 0, 7);
	TEST_CHECK(out(0, line, 7) == 7);
	TEST_CHECK(in(0, NULL, 0) == status);
}

static void check_line(const uint8 *line)
{
	check_reply(0xa1, 0x21, 0, 0, line, 7);
}

static void notification(uint8 bits)
{
	uint8 data[16];
	uint8 expected[] = { 0xa1, 0x20, 0, 0, 0, 0, 2, 0, bits, 0 };

	TEST_CHECK(in(1, data, 9) == ATHRILL_DEVICE_USB_STALL);
	TEST_CHECK(in(1, data, sizeof(data)) == 10 && !memcmp(data, expected, 10));
	TEST_CHECK(in(1, data, sizeof(data)) == ATHRILL_DEVICE_USB_NAK);
}

static void enumerate(void)
{
	static const uint8 device[] = { 18, 1, 0, 2, 2, 0, 0, 8, 0, 0, 2, 0, 0, 1, 0, 0, 0, 1 };
	static const uint8 config[] = {
		9, 2, 67, 0, 2, 1, 0, 128, 50,
		9, 4, 0, 0, 1, 2, 2, 0, 0, 5, 36, 0, 32, 1, 5, 36, 1, 0, 1,
		4, 36, 2, 2, 5, 36, 6, 0, 1, 7, 5, 129, 3, 16, 0, 16,
		9, 4, 1, 0, 2, 10, 0, 0, 0, 7, 5, 2, 2, 64, 0, 0, 7, 5, 130, 2, 64, 0, 0
	};
	static const uint8 endpoints[] = { 0x81, 0x02, 0x82 };
	uint8 data[16];

	make(TRUE);
	check_reply(0x80, 6, 0x100, 0, device, 8);
	setup(0, 5, 7, 0, 0);
	TEST_CHECK(!usb->address(usb) && !in(0, NULL, 0) && usb->address(usb) == 7);
	check_reply(0x80, 6, 0x100, 0, device, sizeof(device));
	check_reply(0x80, 6, 0x200, 0, config, 9);
	check_reply(0x80, 6, 0x200, 0, config, sizeof(config));
	check_reply(0x80, 8, 0, 0, (const uint8 *)"\0", 1);
	TEST_CHECK(in(1, data, 16) == -2 && out(2, data, 1) == -2 && in(2, data, 1) == -2);
	setup(0xa1, 0x21, 0, 0, 7);
	TEST_CHECK(in(0, data, 7) == -2);
	setup(0x21, 0x20, 0, 0, 7);
	TEST_CHECK(out(0, slow, 7) == -2);
	setup(0x21, 0x22, 1, 0, 0);
	TEST_CHECK(in(0, NULL, 0) == -2);
	configure();
	check_reply(0x80, 8, 0, 0, (const uint8 *)"\1", 1);
	check_reply(0x80, 0, 0, 0, (const uint8 *)"\0\0", 2);
	check_reply(0x81, 10, 0, 1, (const uint8 *)"\0", 1);
	check_line(initial);
	notification(3);
	for (uint32 i = 0; i < sizeof(endpoints); i++) {
		uint8 address = endpoints[i];

		command(2, 3, 0, address);
		check_reply(0x82, 0, 0, address, (const uint8 *)"\1\0", 2);
		TEST_CHECK((address == 2 ? out(2, data, 1) : in(address & 15, data, 16)) == -2);
		command(2, 1, 0, address);
		check_reply(0x82, 0, 0, address, (const uint8 *)"\0\0", 2);
		command(2, 3, 0, address);
	}
	command(1, 11, 0, 1);
	TEST_CHECK(in(2, data, 16) == -1 && !out(2, NULL, 0) && in(1, data, 16) == -2);
	configure();
	notification(3);
	setup(0x80, 6, 0x300, 0, 8);
	TEST_CHECK(in(0, data, 8) == -2);
	model->destroy(instance);
}

static void class_requests(void)
{
	static const uint8 invalid[][7] = {
		{ 0, 0, 0, 0, 0, 0, 8 }, { 1, 0, 0, 0, 0, 0, 4 }, { 1, 0, 0, 0, 0, 0, 9 },
		{ 1, 0, 0, 0, 0, 3, 8 }, { 1, 0, 0, 0, 3, 0, 8 }
	};
	uint8 data[8];

	make(TRUE);
	configure();
	setup(0x21, 0x20, 0, 0, 7);
	TEST_CHECK(out(0, slow, 6) == -2 && out(0, slow, 7) == 7);
	TEST_CHECK(out(2, (const uint8 *)"\xff", 1) == 1);
	TEST_CHECK(bookings[0].line.baud == 115200 && bookings[0].byte == 255);
	TEST_CHECK(!in(0, NULL, 0));
	check_line(slow);
	for (uint32 i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
		set_line(invalid[i], -2);
		check_line(slow);
	}
	setup(0x21, 0x20, 0, 0, 7);
	TEST_CHECK(out(0, fast, 7) == 7);
	check_line(slow);	/* a new SETUP cancels the pending change */
	setup(0xa1, 0x21, 0, 1, 7);
	TEST_CHECK(in(0, data, 7) == -2);
	setup(0xa1, 0x21, 0, 0, 6);
	TEST_CHECK(in(0, data, 6) == -2);
	setup(0x21, 0x20, 0, 0, 8);
	TEST_CHECK(out(0, data, 8) == -2);
	setup(0x21, 0x22, 1, 0, 1);
	TEST_CHECK(in(0, NULL, 0) == -2);
	setup(0x21, 0x23, 0, 0, 0);
	TEST_CHECK(in(0, NULL, 0) == -2);
	set_control(2);
	TEST_CHECK(!bus_state && !bus_changes);
	setup(0x21, 0x22, 3, 0, 0);
	TEST_CHECK(!bus_state && !in(0, NULL, 0) && bus_state == ATHRILL_DEVICE_BUS_CAN_RECEIVE);
	set_control(1);
	TEST_CHECK(bus_changes == 1);
	TEST_CHECK(out(1, data, 1) == ATHRILL_DEVICE_USB_STALL);
	TEST_CHECK(in(3, data, 1) == ATHRILL_DEVICE_USB_STALL);
	TEST_CHECK(out(2, data, 65) == ATHRILL_DEVICE_USB_STALL);
	command(0, 9, 0, 0);
	TEST_CHECK(!bus_state && bus_changes == 2);
	model->destroy(instance);
}

static void transmit(void)
{
	uint8 packet[64];

	make(TRUE);
	configure();
	for (uint32 i = 0; i < sizeof(packet); i++) {
		packet[i] = (uint8)(0xc0 + i);
	}
	now = 17;
	TEST_CHECK(out(2, packet, 64) == 64 && booked == 64);
	for (uint32 i = 0; i < booked; i++) {
		Booking *b = &bookings[i];

		TEST_CHECK(b->from == 17 + i * 1041 && b->length == 1041 && b->byte == packet[i]);
		TEST_CHECK(b->line.baud == 115200 && b->line.data_bits == 8 && !b->line.parity);
		TEST_CHECK(b->line.stop_half_bits == 2 && !b->line.is_break);
	}
	TEST_CHECK(out(2, packet, 1) == -1 && booked == 64);
	now++;
	TEST_CHECK(out(2, packet, 1) == 1 && bookings[64].from == 17 + 64 * 1041);
	TEST_CHECK(out(2, packet, 1) == -1);
	now = 100000;
	set_line(slow, 0);
	TEST_CHECK(out(2, packet, 2) == 2 && booked == 67);
	for (uint32 i = 0; i < 2; i++) {
		Booking *b = &bookings[65 + i];

		TEST_CHECK(b->from == now + i * 13750 && b->length == 13750 && b->byte == 0x40 + i);
		TEST_CHECK(b->line.baud == 9600 && b->line.data_bits == 7 && b->line.parity == 2);
		TEST_CHECK(b->line.stop_half_bits == 4);
	}
	set_line((const uint8[]){ 0x80, 0x25, 0, 0, 1, 1, 5 }, 0);
	TEST_CHECK(out(2, packet + 63, 1) == 1 && bookings[67].length == 10625);
	TEST_CHECK(bookings[67].line.stop_half_bits == 3 && bookings[67].byte == 31);
	model->destroy(instance);

	make(TRUE);
	configure();
	set_line(fast, 0);
	for (uint32 i = 0; i < 9; i++) {
		TEST_CHECK(out(2, packet, 64) == 64);
	}
	TEST_CHECK(out(2, packet, 24) == 24 && booked == 600);
	TEST_CHECK(bookings[599].from == 23960 && bookings[599].length == 40);
	TEST_CHECK(out(2, packet, 1) == -1 && booked == 600);
	now++;
	TEST_CHECK(out(2, packet, 64) == 64 && bookings[600].from == 24000);
	model->destroy(instance);
}

static void receive(uint8 byte, uint32 baud)
{
	AthrillDeviceBusFrame frame = {
		.data = &byte, .size = 1, .as.serial = { .baud = baud, .data_bits = 8, .stop_half_bits = 2 }
	};

	listener->received(receiver, now, &frame);
}

static void fill(uint32 count)
{
	for (uint32 i = 0; i < count; i++) {
		receive((uint8)i, 115200);
	}
}

static void receive_packets(void)
{
	uint8 data[80];

	make(TRUE);
	receive(1, 115200);
	configure();
	notification(3);
	receive(2, 115200);
	set_control(1);
	TEST_CHECK(in(2, data, 64) == -1);
	receive(3, 9600);
	receive(4, 9600);
	TEST_CHECK(in(2, data, 64) == -1);
	receive(5, 115200);
	set_control(0);
	receive(6, 115200);
	TEST_CHECK(in(2, data, 64) == 1 && data[0] == 5);
	TEST_CHECK(in(2, data, 64) == -1);
	set_control(1);
	receive(7, 115200);
	set_control(0);
	set_control(1);
	TEST_CHECK(in(2, data, 64) == -1);

	fill(64);
	TEST_CHECK(in(2, data, 80) == 64 && data[0] == 0 && data[63] == 63);
	TEST_CHECK(in(2, data, 64) == 0 && in(2, data, 64) == -1);
	fill(65);
	TEST_CHECK(in(2, data, 80) == 64 && in(2, data, 64) == 1 && data[0] == 64);
	TEST_CHECK(in(2, data, 64) == -1);
	fill(64);
	TEST_CHECK(in(2, data, 64) == 64);
	receive(42, 115200);
	TEST_CHECK(in(2, data, 64) == 1 && data[0] == 42 && in(2, data, 64) == -1);
	fill(7);
	TEST_CHECK(in(2, data, 3) == 3 && data[2] == 2);
	TEST_CHECK(in(2, data, 64) == 4 && data[0] == 3 && data[3] == 6);
	model->destroy(instance);
}

static void resets(void)
{
	uint8 data[64] = { 0x41, 0x42 };

	make(FALSE);
	configure();
	TEST_CHECK(out(2, data, 64) == 64 && out(2, data, 64) == 64 && !booked);
	model->destroy(instance);

	make(TRUE);
	command(0, 5, 4, 0);
	configure();
	set_control(3);
	fill(8);
	set_line(slow, 0);
	TEST_CHECK(out(2, data, 2) == 2);
	command(2, 3, 0, 0x82);
	usb->reset(usb);
	TEST_CHECK(!bus_state && !usb->address(usb) && booked == 2 && bookings[1].byte == 0x42);
	TEST_CHECK(in(2, data, 64) == -2 && out(2, data, 1) == -2);
	configure();
	check_line(initial);
	TEST_CHECK(!bus_state && in(2, data, 64) == -1);
	TEST_CHECK(out(2, data, 1) == 1 && bookings[2].from == 27500);
	set_control(1);
	set_line(slow, 0);
	TEST_CHECK(!model->reset(instance) && !bus_state && booked == 3);
	configure();
	check_line(initial);
	TEST_CHECK(out(2, data, 1) == 1 && bookings[3].from == now);
	model->destroy(instance);
}

static void restore(void)
{
	void *old = instance;
	uint32 state = bus_state;
	uint64 clock = now;

	make(TRUE);
	now = clock;
	bus_state = state;
	state_check(model->state, old, instance);
	TEST_CHECK(!bus_changes && !booked);
	model->destroy(old);
}

static void snapshots(void)
{
	uint8 data[64];

	make(TRUE);
	configure();
	notification(3);
	setup(0x80, 6, 0x200, 0, 67);
	TEST_CHECK(in(0, data, 8) == 8);
	restore();
	TEST_CHECK(in(0, data, 8) == 8 && data[0] == 50 && data[1] == 9 && data[6] == 2);
	TEST_CHECK(!out(0, NULL, 0));
	setup(0x21, 0x20, 0, 0, 7);
	restore();
	TEST_CHECK(out(0, slow, 7) == 7);
	restore();
	TEST_CHECK(!in(0, NULL, 0));
	check_line(slow);
	set_line(initial, 0);
	set_control(1);
	fill(13);
	TEST_CHECK(in(2, data, 64) == 13);
	fill(FIFO);
	receive(0xff, 115200);
	receive(0xff, 115200);
	TEST_CHECK(out(2, data, 1) == 1);
	restore();
	notification(0x43);
	receive(0xff, 115200);
	notification(0x43);
	TEST_CHECK(out(2, data, 1) == 1 && bookings[0].from == 1041);
	for (uint32 i = 0; i < FIFO; i += 64) {
		TEST_CHECK(in(2, data, 64) == 64);
		for (uint32 j = 0; j < 64; j++) {
			TEST_CHECK(data[j] == (uint8)(i + j));
		}
	}
	restore();
	TEST_CHECK(in(2, data, 64) == 0 && in(2, data, 64) == -1);
	model->destroy(instance);
}

static void check_warnings(void)
{
	FILE *log = tmpfile();
	int saved = dup(fileno(stderr));
	char line[160];

	TEST_CHECK(log && saved >= 0 && fflush(stderr) == 0 && dup2(fileno(log), fileno(stderr)) >= 0);
	receive_packets();
	resets();
	snapshots();
	TEST_CHECK(fflush(stderr) == 0 && dup2(saved, fileno(stderr)) >= 0);
	close(saved);
	rewind(log);
	TEST_CHECK(fgets(line, sizeof(line), log) && strstr(line, "/usb/serial@2") && strstr(line, "9600 baud"));
	TEST_CHECK(fgets(line, sizeof(line), log) && strstr(line, "/usb/serial@2") && strstr(line, "no serial bus"));
	TEST_CHECK(fgets(line, sizeof(line), log) && strstr(line, "/usb/serial@2") && strstr(line, "FIFO full"));
	TEST_CHECK(!fgets(line, sizeof(line), log) && feof(log));
	fclose(log);
}

int main(void)
{
	TEST_CHECK(!model->mmio && !model->tick && model->state->version == 1);
	TEST_CHECK(!strcmp(model->state->type, "athrill,usb-serial"));
	enumerate();
	class_requests();
	transmit();
	check_warnings();
	puts("test_usb_acm: PASS");
	return 0;
}
