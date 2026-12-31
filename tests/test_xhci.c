/* xHCI and DWC3 through the device runtime. The driver uses the guest
 * layouts from xhcireg.h and xhci.h and the USB chapter 9 requests.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "test_check.h"
#include "xhci.h"	/* To connect devices for the tests. */

#include <string.h>

enum {
	BASE = 0x100000, HZ = 1000003, RAM = 0x10000,
	USBCMD = 0x20, USBSTS = 0x24, CRCR = 0x38, DCBAAP = 0x50, CONFIG = 0x58, PORTSC = 0x420,
	MFINDEX = 0x500, IMAN = 0x520, ERSTSZ = 0x528, ERSTBA = 0x530, ERDP = 0x538, DB = 0x600,
	DCBAA = 0x1000, INPUT = 0x2000, OUTPUT = 0x3000, TABLE = 0x4000, EVENTS = 0x5000, SECOND = 0x6000,
	COMMANDS = 0x7000, CONTROL = 0x8000, CONTROL_2 = 0x8400, KEYBOARD = 0x9000, POINTER = 0xa000, BUFFER = 0xb000,
	ENABLE = 9, DISABLE = 10, ADDRESS = 11, CONFIGURE = 12, EVALUATE = 13, RESET_EP = 14, STOP_EP = 15,
	DEQUEUE = 16, RESET_DEVICE = 17, NOOP = 23,
	NORMAL = 1, SETUP = 2, DATA = 3, STATUS = 4, LINK = 5, EVENT_DATA = 6, NOOP_TRANSFER = 7,
	TRANSFER = 32, COMPLETION = 33, PORT = 34,
	CYCLE = 1, TOGGLE = 2, SHORT = 4, CHAIN = 16, IOC = 32, IDT = 64, BEI = 512, IN = 0x10000
};

static AthrillDeviceRuntime *runtime;
static const AthrillDeviceMmioOps *mmio;
static void *instance;
static uint8 memory[RAM];
static uint64 now;
static std_bool irq;
static uint32 command_at, control_at, event_at, event_cycle, segments;
static uint32 reads, writes;

static uint64 rd(uint32 offset, uint32 size)
{
	uint64 value;

	TEST_CHECK(!mmio->read(instance, BASE + offset, size, &value));
	return value;
}

static uint32 reg(uint32 offset)
{
	return (uint32)rd(offset, 4);
}

static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(!mmio->write(instance, BASE + offset, 4, value));
}

static void wr64(uint32 offset, uint64 value)
{
	TEST_CHECK(!mmio->write(instance, BASE + offset, 8, value));
}

static sint32 register_window(void *target, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *device, AthrillDeviceMmioToken *token)
{
	(void)target;
	TEST_CHECK(address == BASE && size >= 0x1000 && !mmio);
	mmio = ops;
	instance = device;
	token->value = address;
	return 0;
}

static void unregister_window(void *target, AthrillDeviceMmioToken token)
{
	(void)target;
	TEST_CHECK(token.value == BASE && mmio);
	mmio = NULL;
	instance = NULL;
}

static sint32 resolve(void *target, const AthrillDeviceSpecifier *spec, AthrillDeviceIrqLine *line)
{
	(void)target;
	TEST_CHECK(spec->cell_count == 1);
	line->value = spec->cells[0];
	return 0;
}

static sint32 set_irq(void *target, AthrillDeviceIrqLine line, std_bool high)
{
	(void)target;
	TEST_CHECK(line.value == 9 && high != irq);
	irq = high;
	/* The interrupt handler can read the controller in the callback. */
	TEST_CHECK(high == ((reg(IMAN) & 3) == 3 && (reg(USBCMD) & 4)));
	return 0;
}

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

static sint32 memory_read(void *target, uint64 address, void *data, uint32 size)
{
	(void)target;
	reads++;
	if (address >= RAM || size > RAM - address) {
		return -1;
	}
	memcpy(data, memory + address, size);
	return 0;
}

static sint32 memory_write(void *target, uint64 address, const void *data, uint32 size)
{
	(void)target;
	writes++;
	if (address >= RAM || size > RAM - address) {
		return -1;
	}
	memcpy(memory + address, data, size);
	return 0;
}

static uint32 serial_bytes, serial_state;

static AthrillDeviceBusPort *serial_port(AthrillDeviceBus *bus, uint32 machine, const char *name,
	uint64 address, AthrillDeviceBusKind kind)
{
	(void)bus;
	TEST_CHECK(!machine && !strcmp(name, "robot") && kind == ATHRILL_DEVICE_BUS_SERIAL);
	TEST_CHECK(address != BASE);
	serial_bytes = 0;
	serial_state = 0;
	return (AthrillDeviceBusPort *)&serial_bytes;
}

static uint64 book_byte(AthrillDeviceBusPort *port, AthrillSimTime time, AthrillSimTime from,
	uint64 length, const AthrillDeviceBusFrame *frame)
{
	(void)port;
	TEST_CHECK(from.ns >= time.ns && length && frame->size == 1);
	TEST_CHECK(frame->data[0] == 0x41 + serial_bytes);
	return ++serial_bytes;
}

static void serial_listen(AthrillDeviceBusPort *port, AthrillSimTime time, uint32 state)
{
	(void)port;
	(void)time;
	serial_state = state;
}

static void serial_reset(AthrillDeviceBusPort *port, AthrillSimTime time)
{
	(void)port;
	(void)time;
	serial_bytes = 0;
	serial_state = 0;
}

static void serial_close(AthrillDeviceBusPort *port, AthrillSimTime time)
{
	(void)port;
	(void)time;
}

static const AthrillDeviceBusOps serial_bus = {
	.open = serial_port, .submit = book_byte, .set_state = serial_listen,
	.reset = serial_reset, .close = serial_close
};

static sint32 build(const char *host, const char *name)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .mmio_register = register_window, .mmio_unregister = unregister_window,
		.irq_resolve = resolve, .irq_set = set_irq, .time_now = clock_now, .time_frequency_hz = frequency,
		.memory_read = memory_read, .memory_write = memory_write
	};
	static const AthrillDeviceHostValue skip = { ATHRILL_DEVICE_TICK_SKIP_HOST_VALUE, "1" };
	char path[sizeof(TEST_DTB_DIR) + 48];
	AthrillDeviceBuildOptions options = { .dtb_path = path, .host_values = &skip, .host_value_count = 1 };

	if (!strcmp(name, "serial")) {
		options.bus.ops = &serial_bus;
	}
	snprintf(path, sizeof(path), TEST_DTB_DIR "/%s-%s.dtb", host, name);
	now = 0;
	irq = FALSE;
	reads = 0;
	writes = 0;
	memset(memory, 0, sizeof(memory));
	return athrill_device_build(&options, &ops, NULL, &runtime);
}

static void start(const char *host, const char *name)
{
	TEST_CHECK(!build(host, name) && mmio);
	TEST_CHECK(!athrill_device_reset(runtime) && !irq);
}

static void stop(void)
{
	athrill_device_destroy(runtime);
	runtime = NULL;
	TEST_CHECK(!mmio);
}

static uint64 tick(uint64 clock)
{
	AthrillDeviceTickResult result;

	now = clock;
	TEST_CHECK(!athrill_device_tick(runtime, now, &result));
	return result.next_event_interval;
}

static uint64 clock_at(uint32 frame)
{
	return ((uint64)frame * HZ + 7999) / 8000;
}

static void construction(const char *host)
{
	static const char *const bad[] = {
		"short", "no-irq", "two-irqs", "zero", "many", "overflow", "bad-usb2", "bad-usb3", "bad-input"
	};
	uint64 value;

	for (uint32 i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		TEST_CHECK(build(host, bad[i]) == -1 && !runtime && !mmio);
	}
	start(host, "empty");
	TEST_CHECK(reg(4) == 0x08000108 && reg(0x900) == 0x02000402 && reg(0x908) == 0x301);
	TEST_CHECK(reg(0x910) == 0x03000002 && reg(0x918) == 0x504);
	TEST_CHECK(reg(PORTSC) == 0x2a0 && reg(PORTSC + 7 * 16) == 0x2a0);
	TEST_CHECK(reg(0x480) == 0x2a0 && reg(0x490) == 0x2a0 && !reg(0x90c) && !reg(0x91c));
	wr(PORTSC + 7 * 16, (7 << 25) | (3 << 14));
	TEST_CHECK(reg(PORTSC + 7 * 16) == (7 << 25 | 0x2a0));
	wr(PORTSC + 48, 0x80000000);
	TEST_CHECK(reg(PORTSC + 48) == 0x2802a0);
	wr(PORTSC, 16);
	TEST_CHECK(reg(PORTSC) == 0x2002a0);
	TEST_CHECK(mmio->read(instance, BASE + 1, 2, &value) == -1);
	TEST_CHECK(mmio->read(instance, BASE + 4, 8, &value) == -1);
	TEST_CHECK(mmio->read(instance, BASE, 3, &value) == -1);
	TEST_CHECK(mmio->write(instance, BASE, 1, 0) == -1);
	TEST_CHECK(mmio->write(instance, BASE, 2, 0) == -1);
	TEST_CHECK(mmio->write(instance, BASE + 2, 4, 0) == -1);
	TEST_CHECK(mmio->write(instance, BASE + 4, 8, 0) == -1);
	TEST_CHECK(rd(0, 1) == 32 && rd(2, 2) == 0x110 && rd(0, 8) == 0x0800010801100020ULL);
	wr64(DCBAAP, 0x123456789abcdef0ULL);
	TEST_CHECK(rd(DCBAAP, 8) == 0x123456789abcdec0ULL);
	wr(CONFIG, 255);
	TEST_CHECK(reg(CONFIG) == 8);
	TEST_CHECK(reg(0x524) == 4000);
	wr(0x524, 1234);
	TEST_CHECK(reg(0x524) == 1234);
	wr(USBCMD, 0x300);
	TEST_CHECK(reg(USBSTS) == 0x411);
	wr(USBSTS, 0x400);
	wr(USBCMD, 0x30d);
	TEST_CHECK(reg(USBCMD) == 13 && reg(USBSTS) == 0x10);
	wr(USBSTS, 0x410);
	TEST_CHECK(!reg(USBSTS));
	now = clock_at(0x4001);
	TEST_CHECK(reg(MFINDEX) == 1);
	wr(USBCMD, 0);
	now = clock_at(0x4007);
	TEST_CHECK(reg(MFINDEX) == 1);
	wr(USBCMD, 1);
	now = clock_at(0x4008);
	TEST_CHECK(reg(MFINDEX) == 2);
	wr(USBCMD, 2);
	TEST_CHECK(reg(USBSTS) == 1 && !reg(MFINDEX) && !reg(CONFIG) && reg(0x524) == 4000);
	stop();
}

static void dwc3_registers(void)
{
	static const uint32 kept[] = {0xc100, 0xc110, 0xc11c, 0xc12c, 0xc200, 0xc2c0, 0xc630, 0xcffc};

	for (uint32 i = 0; i < sizeof(kept) / sizeof(kept[0]); i++) {
		wr(kept[i], 0x78901234);
		TEST_CHECK(reg(kept[i]) == 0x78901234);
	}
	wr(0xc120, 0);
	TEST_CHECK(reg(0xc120) == 0x5533330b && rd(0xc122, 2) == 0x5533);
	for (uint32 i = 0; i < 8; i++) {
		wr(0xc140 + 4 * i, UINT32_MAX);
		TEST_CHECK(reg(0xc140 + 4 * i) == (i == 0 ? 0x40000002 : i == 3 ? 5 : 0));
	}
	wr(0xc600, UINT32_MAX);
	TEST_CHECK(!reg(0xc600));
	wr64(0xc700, 0xf1234567abcdef01ULL);
	TEST_CHECK(rd(0xc700, 8) == 0xb1234567abcdef01ULL);
	wr(CONFIG, 4);
	wr(0xc704, 1U << 30);
	TEST_CHECK(!reg(0xc704) && reg(CONFIG) == 4);
	wr(USBCMD, 2);
	TEST_CHECK(reg(0xc110) == 0x78901234);
	TEST_CHECK(!athrill_device_reset(runtime) && !reg(0xc110));
}

static void word(uint32 address, uint32 value)
{
	memcpy(memory + address, &value, 4);
}

static uint32 get(uint32 address)
{
	uint32 value;

	memcpy(&value, memory + address, 4);
	return value;
}

static void trb(uint32 at, uint64 parameter, uint32 status, uint32 type, uint32 flags)
{
	word(at, (uint32)parameter);
	word(at + 4, (uint32)(parameter >> 32));
	word(at + 8, status);
	word(at + 12, (type << 10) | flags);
}

static void expect(uint64 parameter, uint32 code, uint32 left, uint32 type, uint32 s, uint32 d, uint32 flags)
{
	uint32 status = (code << 24) | left;
	uint32 control = (s << 24) | (d << 16) | (type << 10) | event_cycle | flags;

	if (get(event_at) != (uint32)parameter || get(event_at + 4) != (uint32)(parameter >> 32) ||
	    get(event_at + 8) != status || get(event_at + 12) != control) {
		fprintf(stderr, "Event at %x expected %llx %08x %08x, got %08x%08x %08x %08x\n",
			event_at, (unsigned long long)parameter, status, control, get(event_at + 4), get(event_at),
			get(event_at + 8), get(event_at + 12));
		TEST_CHECK(FALSE);
	}
	event_at += 16;
	if (segments == 2 && event_at == EVENTS + 256) {
		event_at = SECOND;
	} else if (event_at == (segments == 2 ? SECOND : EVENTS) + 256) {
		event_at = EVENTS;
		event_cycle ^= 1;
	}
}

static void acknowledge(void)
{
	wr(USBSTS, 8);
	wr(IMAN, 3);
	TEST_CHECK(!irq);
	wr(ERDP, event_at | 8);
}

static void rings(uint32 count)
{
	segments = count;
	event_at = EVENTS;
	event_cycle = 1;
	command_at = COMMANDS;
	control_at = CONTROL;
	word(DCBAA + 8, OUTPUT);
	word(TABLE, EVENTS);
	word(TABLE + 8, 16);
	word(TABLE + 16, SECOND);
	word(TABLE + 24, 16);
	wr64(DCBAAP, DCBAA);
	wr64(CRCR, COMMANDS | CYCLE);
	wr(CONFIG, 8);
	wr(ERSTSZ, count);
	wr64(ERDP, EVENTS);
	wr64(ERSTBA, TABLE);
	wr(IMAN, 2);
}

static void reset_port(uint32 p)
{
	uint32 offset = PORTSC + 16 * (p - 1);

	wr(offset, (1 << 17) | (3 << 14) | 16);
	TEST_CHECK(reg(offset) == 0x200603 && reg(USBSTS) == 24);
	expect(p << 24, 1, 0, PORT, 0, 0, 0);
	wr(offset, 1 << 21);
	wr(USBSTS, 16);
	acknowledge();
}

static void begin(uint32 count)
{
	wr(USBCMD, 0);
	TEST_CHECK(reg(USBSTS) & 1);
	wr(USBCMD, 2);
	TEST_CHECK(reg(0) == 0x01100020 && reg(4) == 0x01000108 && reg(8) == 0x40);
	TEST_CHECK(reg(16) == 0x02400605 && reg(20) == DB && reg(24) == MFINDEX);
	TEST_CHECK(reg(0x900) == 0x02000002 && reg(0x904) == 0x20425355 && reg(0x908) == 0x101);
	TEST_CHECK(!reg(0x910) && reg(PORTSC) == 0x202e1);
	rings(count);
	wr(USBCMD, 5);
	TEST_CHECK(irq && reg(USBSTS) == 8 && reg(IMAN) == 3);
	expect(1U << 24, 1, 0, PORT, 0, 0, 0);
	acknowledge();
	reset_port(1);
	TEST_CHECK(!reg(USBSTS) && !irq && tick(now) == ATHRILL_DEVICE_NO_EVENT);
}

static void issue(uint32 type, uint32 s, uint32 d, uint64 parameter, uint32 flags, uint32 code)
{
	trb(command_at, parameter, 0, type, CYCLE | (s << 24) | (d << 16) | flags);
	wr(DB, 0);
	expect(command_at, code, 0, COMPLETION, type == ENABLE && code == 1 ? 1 : s, 0, 0);
	/* Bit 9 of a command never means no interrupt. */
	TEST_CHECK(irq);
	command_at += 16;
	acknowledge();
}

static void endpoint(uint32 d, uint32 type, uint32 size, uint32 interval, uint32 ring)
{
	uint32 address = INPUT + (d + 1) * 64;

	word(address, interval << 16);
	word(address + 4, (size << 16) | (type << 3) | 6);
	word(address + 8, ring | CYCLE);
}

static void address_context(void)
{
	word(INPUT + 4, 3);
	word(INPUT + 64, (1U << 27) | (1U << 20));
	word(INPUT + 68, 1U << 16);
	endpoint(1, 4, 8, 0, CONTROL);
}

static void address_device(void)
{
	issue(ENABLE, 0, 0, 0, 0, 1);
	address_context();
	word(INPUT + 32, 0xffffffff);
	word(OUTPUT + 32, 0x12345678);
	word(OUTPUT + 96, 0xabcdef01);
	issue(ADDRESS, 1, 0, INPUT, 0, 1);
	TEST_CHECK(get(OUTPUT + 12) == 0x10000001 && get(OUTPUT + 64) == 1);
	TEST_CHECK(get(OUTPUT + 72) == (CONTROL | 1));
	TEST_CHECK(get(OUTPUT + 32) == 0x12345678 && get(OUTPUT + 96) == 0xabcdef01);
}

static uint32 setup(uint32 type, uint32 request, uint32 value, uint32 length)
{
	uint64 bytes = type | (request << 8) | (value << 16) | ((uint64)length << 48);
	uint32 direction = length ? ((type & 128) ? 3 : 2) : 0;

	trb(control_at, bytes, 8, SETUP, CYCLE | IDT | (direction << 16));
	control_at += 16;
	return control_at;
}

static void slot_status(uint32 slot, uint32 direction)
{
	trb(control_at, 0, 0, STATUS, CYCLE | IOC | direction);
	wr(DB + 4 * slot, 1);
	expect(control_at, 1, 0, TRANSFER, slot, 1, 0);
	control_at += 16;
	acknowledge();
}

static void status_stage(uint32 direction)
{
	slot_status(1, direction);
}

static void slot_read(uint32 slot, uint32 type, uint32 request, uint32 value, uint32 size)
{
	setup(type, request, value, size);
	trb(control_at, BUFFER, size, DATA, CYCLE | IN | SHORT);
	control_at += 16;
	slot_status(slot, 0);
}

static void read_request(uint32 type, uint32 request, uint32 value, uint32 size)
{
	slot_read(1, type, request, value, size);
}

static void enumerate(void)
{
	static const uint8 descriptor[] = {18, 1, 0, 2, 0, 0, 0, 8, 0, 0, 1, 0, 0, 1, 0, 0, 0, 1};

	address_device();
	read_request(0x80, 6, 0x100, 8);
	TEST_CHECK(!memcmp(memory + BUFFER, descriptor, 8));
	read_request(0x80, 6, 0x100, 18);
	TEST_CHECK(!memcmp(memory + BUFFER, descriptor, 18));
}

static void configure(void)
{
	static const uint8 descriptor[] = {
		9, 2, 59, 0, 2, 1, 0, 128, 50,
		9, 4, 0, 0, 1, 3, 1, 1, 0, 9, 33, 17, 1, 0, 1, 34, 64, 0, 7, 5, 129, 3, 8, 0, 10,
		9, 4, 1, 0, 1, 3, 0, 0, 0, 9, 33, 17, 1, 0, 1, 34, 63, 0, 7, 5, 130, 3, 6, 0, 10
	};

	read_request(0x80, 6, 0x200, 9);
	TEST_CHECK(!memcmp(memory + BUFFER, descriptor, 9));
	read_request(0x80, 6, 0x200, 59);
	TEST_CHECK(!memcmp(memory + BUFFER, descriptor, sizeof(descriptor)));
	setup(0, 9, 1, 0);
	status_stage(IN);
	word(INPUT + 4, 1 | (1 << 3) | (1 << 5));
	word(INPUT + 64, 5U << 27);
	endpoint(3, 7, 8, 6, KEYBOARD);
	endpoint(5, 7, 6, 7, POINTER);
	issue(CONFIGURE, 1, 0, INPUT, 0, 1);
	TEST_CHECK(get(OUTPUT + 12) == 0x18000001 && (get(OUTPUT) >> 27) == 5);
	TEST_CHECK(get(OUTPUT + 192) == 0x60001 && get(OUTPUT + 320) == 0x70001);
}

static void hid(void)
{
	/* The runtime has no public input lookup. Use the same input source
	 * as a screen, separately from the register driver. */
	Xhci *host = instance;
	UsbDevice *input = host->input;

	TEST_CHECK(input);
	trb(KEYBOARD, BUFFER, 8, NORMAL, CYCLE | IOC);
	trb(POINTER, BUFFER + 16, 6, NORMAL, CYCLE | IOC);
	wr(DB + 4, 3);
	wr(DB + 4, 5);
	TEST_CHECK(!irq && tick(0) == clock_at(64));
	usb_input_ops.key(input, 4, TRUE);
	usb_input_ops.pointer(input, 0x1234, 0x3456, 5, -2);
	TEST_CHECK(tick(clock_at(64) - 1) == 1 && !irq);
	TEST_CHECK(tick(clock_at(64)) == clock_at(128) - now);
	expect(KEYBOARD, 1, 0, TRANSFER, 1, 3, 0);
	TEST_CHECK(!memcmp(memory + BUFFER, "\0\0\4\0\0\0\0\0", 8));
	acknowledge();
	/* The pointer ring is still rung until its next poll sees the end. */
	TEST_CHECK(tick(clock_at(128)) == clock_at(256) - now);
	expect(POINTER, 1, 0, TRANSFER, 1, 5, 0);
	TEST_CHECK(!memcmp(memory + BUFFER + 16, "\x05\x34\x12\x56\x34\xfe", 6));
	acknowledge();

	setup(0x21, 9, 0x200, 1);
	trb(control_at, 5, 1, DATA, CYCLE | IDT);
	control_at += 16;
	status_stage(IN);
	read_request(0xa1, 1, 0x200, 1);
	TEST_CHECK(memory[BUFFER] == 5);
}

static void recover(void)
{
	uint32 stalled = setup(0x80, 6, 0x600, 10);

	trb(stalled, BUFFER, 10, DATA, CYCLE | IN | SHORT);
	trb(stalled + 16, 0, 0, STATUS, CYCLE | IOC);
	wr(DB + 4, 1);
	expect(stalled, 6, 10, TRANSFER, 1, 1, 0);
	TEST_CHECK(get(OUTPUT + 64) == 2 && get(OUTPUT + 72) == (stalled | 1));
	acknowledge();
	issue(RESET_EP, 1, 1, 0, 0, 1);
	TEST_CHECK(get(OUTPUT + 64) == 3);
	control_at += 32;
	issue(DEQUEUE, 1, 1, control_at | 1, 0, 1);
	TEST_CHECK(get(OUTPUT + 72) == (control_at | 1));
	read_request(0x80, 8, 0, 1);
	TEST_CHECK(memory[BUFFER] == 1 && get(OUTPUT + 64) == 1);
}

static void stop_transfer(uint32 d, uint32 at, uint32 code, uint32 left)
{
	trb(command_at, 0, 0, STOP_EP, CYCLE | (1 << 24) | (d << 16));
	wr(DB, 0);
	expect(at, code, left, TRANSFER, 1, d, 0);
	expect(command_at, 1, 0, COMPLETION, 1, 0, 0);
	command_at += 16;
	acknowledge();
}

static void stop_waiting(void)
{
	Xhci *host = instance;
	uint32 at = KEYBOARD + 16;

	trb(at, BUFFER, 8, NORMAL, CYCLE | IOC);
	wr(DB + 4, 3);
	TEST_CHECK(tick(now) == clock_at(192) - now);
	stop_transfer(3, at, 26, 8);
	TEST_CHECK((get(OUTPUT + 192) & 7) == 3 && get(OUTPUT + 200) == (at | 1));
	usb_input_ops.key(host->input, 4, FALSE);
	TEST_CHECK(tick(clock_at(192)) == clock_at(256) - now && !irq);
	wr(DB + 4, 3);
	expect(at, 1, 0, TRANSFER, 1, 3, 0);
	TEST_CHECK(!memory[BUFFER + 2]);
	acknowledge();
	stop_transfer(3, at + 16, 27, 0);
	issue(DEQUEUE, 1, 3, at + 32 + 1, 0, 1);
	TEST_CHECK(get(OUTPUT + 200) == (at + 32 + 1));
	issue(DISABLE, 1, 0, 0, 0, 1);
	TEST_CHECK(!get(OUTPUT + 12) && !(get(OUTPUT + 192) & 7) && !(get(OUTPUT + 320) & 7));
}

static void commands(void)
{
	start("xhci", "input");
	begin(1);
	trb(COMMANDS, 0, 0, NOOP, CYCLE);
	trb(COMMANDS + 16, COMMANDS + 0x100, 0, LINK, CYCLE | TOGGLE | IOC);
	trb(COMMANDS + 0x100, 0, 0, 47, 0);
	trb(COMMANDS + 0x110, 0, 0, 48, 0);
	trb(COMMANDS + 0x120, 0, 0, 63, 0);
	for (uint32 i = 0; i < 9; i++) {
		trb(COMMANDS + 0x130 + 16 * i, 0, 0, ENABLE, 0);
	}
	trb(COMMANDS + 0x1c0, 0, 0, NOOP, CYCLE);
	wr(DB, 0);
	expect(COMMANDS, 1, 0, COMPLETION, 0, 0, 0);
	expect(COMMANDS + 16, 1, 0, COMPLETION, 0, 0, 0);
	expect(COMMANDS + 0x100, 5, 0, COMPLETION, 0, 0, 0);
	expect(COMMANDS + 0x110, 1, 0, COMPLETION, 0, 0, 0);
	expect(COMMANDS + 0x120, 1, 0, COMPLETION, 0, 0, 0);
	for (uint32 i = 0; i < 9; i++) {
		expect(COMMANDS + 0x130 + 16 * i, i < 8 ? 1 : 9, 0, COMPLETION, i < 8 ? i + 1 : 0, 0, 0);
	}
	TEST_CHECK(reg(CRCR) == 8);
	wr(CRCR + 4, 1);
	wr(CRCR, 4);
	expect(COMMANDS + 0x1c0, 24, 0, COMPLETION, 0, 0, 0);
	TEST_CHECK(!reg(CRCR));
	acknowledge();
	word(COMMANDS + 0x100 + 12, (47 << 10) | CYCLE);
	wr64(CRCR, COMMANDS | 1);
	wr(DB, 0);
	expect(COMMANDS, 1, 0, COMPLETION, 0, 0, 0);
	expect(COMMANDS + 16, 1, 0, COMPLETION, 0, 0, 0);
	acknowledge();
	wr(CRCR, 2);
	expect(COMMANDS + 0x100, 24, 0, COMPLETION, 0, 0, 0);
	stop();
}

static void full_ring(void)
{
	start("xhci", "input");
	begin(2);
	wr(IMAN, 0);
	for (uint32 i = 0; i < 45; i++) {
		trb(COMMANDS + 16 * i, 0, 0, NOOP, CYCLE);
	}
	wr(DB, 0);
	TEST_CHECK(!irq && reg(IMAN) == 1 && (reg(ERDP) & 8));
	wr(IMAN, 2);
	TEST_CHECK(irq);
	for (uint32 i = 0; i < 30; i++) {
		expect(COMMANDS + 16 * i, 1, 0, COMPLETION, 0, 0, 0);
	}
	TEST_CHECK((get(event_at + 12) & CYCLE) != event_cycle);
	wr(IMAN, 3);
	wr(ERDP, EVENTS + 48 + 8);
	TEST_CHECK(irq && (reg(USBSTS) & 8));
	expect(COMMANDS + 30 * 16, 1, 0, COMPLETION, 0, 0, 0);
	TEST_CHECK((get(event_at + 12) & CYCLE) != event_cycle);
	acknowledge();
	for (uint32 i = 31; i < 45; i++) {
		expect(COMMANDS + 16 * i, 1, 0, COMPLETION, 0, 0, 0);
	}
	acknowledge();
	TEST_CHECK(!irq);
	stop();
}

static void split_packets(void)
{
	start("xhci", "input");
	begin(1);
	address_device();
	setup(0x80, 6, 0x100, 18);
	trb(control_at, BUFFER, 3, DATA, CYCLE | IN | CHAIN);
	trb(control_at + 16, BUFFER + 32, 5, NORMAL, CYCLE | CHAIN);
	trb(control_at + 32, BUFFER + 64, 10, NORMAL, CYCLE | CHAIN);
	trb(control_at + 48, 0xfedcba9876543210ULL, 0, EVENT_DATA, CYCLE | IOC | BEI);
	wr(DB + 4, 1);
	expect(0xfedcba9876543210ULL, 1, 18, TRANSFER, 1, 1, 4);
	TEST_CHECK(!irq && !memcmp(memory + BUFFER, "\x12\1\0", 3));
	TEST_CHECK(!memcmp(memory + BUFFER + 32, "\2\0\0\0\10", 5));
	TEST_CHECK(!memcmp(memory + BUFFER + 64, "\0\0\1\0\0\1\0\0\0\1", 10));
	acknowledge();
	control_at += 64;
	status_stage(0);

	setup(0x80, 6, 0x100, 64);
	trb(control_at, BUFFER, 8, DATA, CYCLE | IN | CHAIN);
	trb(control_at + 16, BUFFER + 8, 24, DATA, CYCLE | IN | CHAIN | SHORT);
	trb(control_at + 32, BUFFER + 32, 32, DATA, CYCLE | IN | CHAIN | IOC);
	trb(control_at + 48, 0x12345678, 0, EVENT_DATA, CYCLE | IOC);
	memset(memory + BUFFER, 0xcc, 64);
	wr(DB + 4, 1);
	expect(control_at + 16, 13, 14, TRANSFER, 1, 1, 0);
	expect(control_at + 32, 13, 14, TRANSFER, 1, 1, 0);
	expect(0x12345678, 13, 18, TRANSFER, 1, 1, 4);
	TEST_CHECK(memory[BUFFER + 17] == 1 && memory[BUFFER + 18] == 0xcc);
	acknowledge();
	control_at += 64;
	status_stage(0);
	stop();
}

static void packet_events(void)
{
	start("xhci", "input");
	begin(1);
	address_device();
	setup(0x80, 6, 0x100, 8);
	trb(control_at, BUFFER, 2, DATA, CYCLE | IN | CHAIN | IOC);
	trb(control_at + 16, BUFFER + 2, 2, NORMAL, CYCLE | CHAIN | IOC);
	trb(control_at + 32, BUFFER + 4, 4, NORMAL, CYCLE | IOC);
	for (uint32 i = 0; i < 12; i++) {
		trb(command_at + 16 * i, 0, 0, NOOP, CYCLE);
	}
	wr(DB, 0);
	wr(DB + 4, 1);
	for (uint32 i = 0; i < 12; i++) {
		expect(command_at + 16 * i, 1, 0, COMPLETION, 0, 0, 0);
	}
	expect(control_at, 1, 0, TRANSFER, 1, 1, 0);
	expect(control_at + 16, 1, 0, TRANSFER, 1, 1, 0);
	TEST_CHECK((get(event_at + 12) & CYCLE) != event_cycle && !memory[BUFFER + 7]);
	acknowledge();
	expect(control_at + 32, 1, 0, TRANSFER, 1, 1, 0);
	TEST_CHECK(memory[BUFFER + 7] == 8);
	acknowledge();
	control_at += 48;
	status_stage(0);
	stop();
}

static void short_events(void)
{
	start("xhci", "input");
	begin(1);
	address_device();
	for (uint32 i = 0; i < 3; i++) {
		setup(0x80, 6, 0x100, 64);
		trb(control_at, BUFFER, 32, DATA, CYCLE | IN | CHAIN | (i == 1 ? IOC : 0));
		trb(control_at + 16, RAM, 32, NORMAL, CYCLE | (i == 2 ? IOC : 0));
		wr(DB + 4, 1);
		if (i) {
			expect(control_at + 16 * (i - 1), 13, 14, TRANSFER, 1, 1, 0);
			acknowledge();
		}
		TEST_CHECK(!irq);
		control_at += 32;
		status_stage(0);
	}

	/* Reaching the end of the ring ends the skip even with Chain set. */
	setup(0x80, 6, 0x100, 64);
	trb(control_at, BUFFER, 64, DATA, CYCLE | IN | CHAIN);
	wr(DB + 4, 1);
	control_at += 16;
	status_stage(0);
	stop();
}

static void short_full_ring(void)
{
	start("xhci", "input");
	begin(1);
	address_device();
	setup(0x80, 6, 0x100, 64);
	trb(control_at, BUFFER, 32, DATA, CYCLE | IN | CHAIN | IOC);
	trb(control_at + 16, RAM, 8, NORMAL, CYCLE | CHAIN | IOC);
	trb(control_at + 32, 0x1234, 0, EVENT_DATA, CYCLE | CHAIN | IOC);
	trb(control_at + 48, 0xabcd, 0, EVENT_DATA, CYCLE | CHAIN | IOC);
	trb(control_at + 64, RAM, 24, NORMAL, CYCLE | IOC);
	for (uint32 i = 0; i < 13; i++) {
		trb(command_at + 16 * i, 0, 0, NOOP, CYCLE);
	}
	wr(DB, 0);
	wr(DB + 4, 1);
	for (uint32 i = 0; i < 13; i++) {
		expect(command_at, 1, 0, COMPLETION, 0, 0, 0);
		command_at += 16;
	}
	expect(control_at, 13, 14, TRANSFER, 1, 1, 0);
	TEST_CHECK((get(event_at + 12) & CYCLE) != event_cycle);
	TEST_CHECK(tick(now) == ATHRILL_DEVICE_NO_EVENT);
	/* Commands get the first two places when the guest frees space. */
	trb(command_at, 0, 0, STOP_EP, CYCLE | (1 << 24) | (1 << 16));
	wr(DB, 0);
	acknowledge();
	expect(control_at + 16, 28, 18, TRANSFER, 1, 1, 0);
	expect(command_at, 1, 0, COMPLETION, 1, 0, 0);
	command_at += 16;
	/* Leave two places for the next two events, then free the ring. */
	wr(ERDP, event_at + 64 + 8);
	wr(DB + 4, 1);
	expect(control_at + 16, 13, 14, TRANSFER, 1, 1, 0);
	expect(0x1234, 13, 18, TRANSFER, 1, 1, 4);
	TEST_CHECK((get(event_at + 12) & CYCLE) != event_cycle);
	acknowledge();
	expect(control_at + 64, 13, 14, TRANSFER, 1, 1, 0);
	acknowledge();
	TEST_CHECK(!irq);
	control_at += 80;
	status_stage(0);
	stop();
}

static void transfer_links(void)
{
	start("xhci", "input");
	begin(1);
	address_device();
	setup(0x80, 6, 0x100, 8);
	trb(control_at, BUFFER, 3, DATA, CYCLE | IN | CHAIN);
	trb(control_at + 16, CONTROL + 256, 0, LINK, CYCLE | CHAIN | IOC);
	control_at = CONTROL + 256;
	trb(control_at, BUFFER + 3, 5, NORMAL, CYCLE | CHAIN | IOC);
	trb(control_at + 16, 0, 0, 48, CYCLE | CHAIN);
	trb(control_at + 32, 0, 0, EVENT_DATA, CYCLE | CHAIN);
	trb(control_at + 48, 0x5678, 0, EVENT_DATA, CYCLE | IOC);
	wr(DB + 4, 1);
	expect(CONTROL + 32, 1, 0, TRANSFER, 1, 1, 0);
	expect(control_at, 1, 0, TRANSFER, 1, 1, 0);
	expect(0x5678, 1, 0, TRANSFER, 1, 1, 4);
	TEST_CHECK(!memcmp(memory + BUFFER, "\x12\1\0\2\0\0\0\10", 8));
	acknowledge();
	control_at += 64;
	status_stage(0);

	setup(0x80, 6, 0x100, 64);
	trb(control_at, BUFFER, 32, DATA, CYCLE | IN | CHAIN);
	trb(control_at + 16, CONTROL + 512, 0, LINK, CYCLE | IOC | CHAIN);
	trb(CONTROL + 512, RAM, 32, NORMAL, CYCLE | IOC);
	wr(DB + 4, 1);
	expect(control_at + 16, 1, 0, TRANSFER, 1, 1, 0);
	expect(CONTROL + 512, 13, 14, TRANSFER, 1, 1, 0);
	acknowledge();
	control_at = CONTROL + 528;
	status_stage(0);
	stop();
}

static void command_states(void)
{
	start("xhci", "input");
	begin(1);
	issue(ENABLE, 0, 0, 0, 0, 1);
	wr64(DCBAAP, RAM);
	issue(DISABLE, 1, 0, 0, 0, 1);
	wr64(DCBAAP, DCBAA);
	issue(ENABLE, 0, 0, 0, 0, 1);
	address_context();
	issue(ADDRESS, 1, 0, INPUT, 1 << 9, 1);
	issue(RESET_DEVICE, 1, 0, 0, 0, 19);
	TEST_CHECK(get(OUTPUT + 12) == 0x08000000 && get(OUTPUT + 64) == 1);
	issue(ADDRESS, 1, 0, INPUT, 0, 1);
	issue(ADDRESS, 1, 0, INPUT, 0, 19);
	issue(STOP_EP, 1, 0, 0, 0, 5);
	issue(STOP_EP, 1, 2, 0, 0, 19);
	configure();
	issue(CONFIGURE, 1, 0, 0, 1 << 9, 1);
	TEST_CHECK(get(OUTPUT + 12) == 0x10000001 && (get(OUTPUT) >> 27) == 1);
	TEST_CHECK(!(get(OUTPUT + 192) & 7) && !(get(OUTPUT + 320) & 7));
	issue(CONFIGURE, 1, 0, INPUT, 0, 1);
	trb(control_at, 0, 0, NORMAL, CYCLE);
	wr(DB + 4, 1);
	expect(control_at, 5, 0, TRANSFER, 1, 1, 0);
	acknowledge();
	issue(RESET_DEVICE, 1, 0, 0, 0, 1);
	TEST_CHECK(get(OUTPUT + 12) == 0x08000000 && (get(OUTPUT) >> 27) == 1 && get(OUTPUT + 64) == 1);
	TEST_CHECK(!(get(OUTPUT + 192) & 7) && !(get(OUTPUT + 320) & 7));
	issue(RESET_DEVICE, 1, 0, 0, 0, 19);
	/* The command tells the host of a reset. It does not reset the device. */
	address_context();
	issue(ADDRESS, 1, 0, INPUT, 0, 4);
	reset_port(1);
	issue(ADDRESS, 1, 0, INPUT, 0, 1);
	control_at = CONTROL;
	memset(memory + CONTROL, 0, 256);
	setup(0x80, 6, 0x100, 8);
	trb(control_at, BUFFER, 8, DATA, CYCLE | IN | CHAIN);
	wr(DB + 4, 1);
	issue(RESET_DEVICE, 1, 0, 0, 0, 1);
	trb(control_at + 16, BUFFER, 8, NORMAL, CYCLE | IOC);
	wr(DB + 4, 1);
	expect(control_at + 16, 5, 8, TRANSFER, 1, 1, 0);
	stop();
}

static void transfer_errors(void)
{
	start("xhci", "input");
	begin(1);
	address_device();
	setup(0, 5, 7, 0);
	wr(DB + 4, 1);
	expect(CONTROL, 5, 8, TRANSFER, 1, 1, 0);
	TEST_CHECK(get(OUTPUT + 64) == 4 && get(OUTPUT + 72) == (CONTROL | 1));
	acknowledge();
	issue(RESET_EP, 1, 1, 0, 0, 19);
	wr(DB + 4, 1);
	TEST_CHECK(!irq);
	trb(command_at, control_at | 1, 1 << 16, DEQUEUE, CYCLE | (1 << 24) | (1 << 16));
	wr(DB, 0);
	expect(command_at, 5, 0, COMPLETION, 1, 0, 0);
	command_at += 16;
	acknowledge();
	TEST_CHECK(get(OUTPUT + 64) == 4 && get(OUTPUT + 72) == (CONTROL | 1));
	issue(DEQUEUE, 1, 1, control_at | 1, 0, 1);
	TEST_CHECK(get(OUTPUT + 64) == 3 && get(OUTPUT + 72) == (control_at | 1));
	read_request(0x80, 6, 0x100, 8);
	TEST_CHECK(memory[BUFFER] == 18);
	wr(PORTSC, 2);
	trb(control_at, 0, 0, STATUS, CYCLE);
	wr(DB + 4, 1);
	expect(control_at, 4, 0, TRANSFER, 1, 1, 0);
	TEST_CHECK(get(OUTPUT + 64) == 2);
	stop();
}

static sint32 refuse_setup(UsbDevice *device, const uint8 bytes[8])
{
	(void)device;
	TEST_CHECK(bytes[0] == 0 && bytes[1] == 5 && bytes[2] == 1);
	return USB_STALL;
}

static void address_failure(void)
{
	start("xhci", "input");
	begin(1);
	issue(ENABLE, 0, 0, 0, 0, 1);
	address_context();
	Xhci *host = instance;
	sint32 (*setup)(UsbDevice *device, const uint8 data[8]) = host->input->setup;

	host->input->setup = refuse_setup;
	issue(ADDRESS, 1, 0, INPUT, 0, 4);
	host->input->setup = setup;
	TEST_CHECK(!get(OUTPUT) && !get(OUTPUT + 64));
	issue(ADDRESS, 1, 0, INPUT, 0, 1);
	TEST_CHECK(get(OUTPUT + 12) == 0x10000001);
	stop();
}

static uint8 packet_address(const UsbDevice *device)
{
	(void)device;
	return 1;
}

static sint32 split_out(UsbDevice *device, uint8 endpoint, const uint8 *data, uint32 size, uint64 ms)
{
	(void)device;
	TEST_CHECK(endpoint == 0 && ms == 0 && size == 8);
	TEST_CHECK(!memcmp(data, "abcdefgh", 8));
	return 8;
}

static sint32 partial_in(UsbDevice *device, uint8 endpoint, uint8 *data, uint32 size, uint64 ms)
{
	(void)device;
	TEST_CHECK(endpoint == 0 && size == 8);
	if (ms == 0 && memory[BUFFER] == 0) {
		memset(data, 1, size);
		return 8;
	}
	if (ms == 0) {
		return USB_STALL;
	}
	memset(data, 2, size);
	return 8;
}

typedef struct {
	UsbDevice device;
	uint8 address, pending;
	uint32 resets, setups, inputs, outputs;
} FakeDevice;

static void fake_reset(UsbDevice *device)
{
	FakeDevice *fake = (FakeDevice *)device;

	fake->resets++;
	fake->address = 0;
	fake->pending = 0;
}

static uint8 fake_address(const UsbDevice *device)
{
	return ((const FakeDevice *)device)->address;
}

static sint32 fake_setup(UsbDevice *device, const uint8 data[8])
{
	FakeDevice *fake = (FakeDevice *)device;

	fake->setups++;
	if (data[0] == 0 && data[1] == 5) {
		fake->pending = data[2];
		return 8;
	}
	if (data[0] == 0x80 && data[1] == 8 && data[6] == 1) {
		return 8;
	}
	return USB_STALL;
}

static sint32 fake_in(UsbDevice *device, uint8 endpoint, uint8 *data, uint32 size, uint64 ms)
{
	FakeDevice *fake = (FakeDevice *)device;

	(void)ms;
	fake->inputs++;
	if (!endpoint && !size && fake->pending) {
		fake->address = fake->pending;
		fake->pending = 0;
		return 0;
	}
	if (size == 1 && endpoint <= 1) {
		data[0] = endpoint ? 0x5a : 0;
		return 1;
	}
	return USB_STALL;
}

static sint32 fake_out(UsbDevice *device, uint8 endpoint, const uint8 *data, uint32 size, uint64 ms)
{
	FakeDevice *fake = (FakeDevice *)device;

	(void)data;
	(void)ms;
	fake->outputs++;
	return !endpoint && !size ? 0 : USB_STALL;
}

static void address_second(void)
{
	trb(command_at, 0, 0, ENABLE, CYCLE);
	wr(DB, 0);
	expect(command_at, 1, 0, COMPLETION, 2, 0, 0);
	command_at += 16;
	acknowledge();

	word(DCBAA + 16, OUTPUT + 0x800);
	address_context();
	word(INPUT + 68, 2 << 16);
	endpoint(1, 4, 8, 0, CONTROL_2);
	issue(ADDRESS, 2, 0, INPUT, 0, 1);
	TEST_CHECK(get(OUTPUT + 0x800 + 12) == 0x10000002);
}

static void configure_second(void)
{
	word(INPUT + 4, 1 | (1 << 3));
	word(INPUT + 64, 3U << 27);
	endpoint(3, 6, 8, 0, POINTER);
	issue(CONFIGURE, 2, 0, INPUT, 0, 1);
}

static void serial_child(const char *host)
{
	static const char *const bad[] = {
		"serial-zero", "serial-two-cells", "serial-duplicate", "serial-taken", "serial-usb3", "serial-outside"
	};
	static const uint8 descriptor[] = { 18, 1, 0, 2, 2, 0, 0, 8, 0, 0, 2, 0, 0, 1, 0, 0, 0, 1 };

	for (uint32 i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		TEST_CHECK(build(host, bad[i]) == -1 && !runtime && !mmio);
	}
	start(host, "serial");
	TEST_CHECK(reg(PORTSC) == 0x202e1 && reg(PORTSC + 16) == 0x202e1 && reg(PORTSC + 32) == 0x2a0);
	rings(2);
	wr(USBCMD, 5);
	expect(1U << 24, 1, 0, PORT, 0, 0, 0);
	expect(2U << 24, 1, 0, PORT, 0, 0, 0);
	acknowledge();
	reset_port(1);
	enumerate();
	configure();
	reset_port(2);
	address_second();
	uint32 first_control = control_at;

	control_at = CONTROL_2;
	slot_read(2, 0x80, 6, 0x100, 8);
	TEST_CHECK(!memcmp(memory + BUFFER, descriptor, 8));
	slot_read(2, 0x80, 6, 0x100, sizeof(descriptor));
	TEST_CHECK(!memcmp(memory + BUFFER, descriptor, sizeof(descriptor)));
	slot_read(2, 0x80, 6, 0x200, 67);
	TEST_CHECK(memory[BUFFER + 2] == 67 && memory[BUFFER + 60] == 7 && memory[BUFFER + 62] == 0x82);
	setup(0, 9, 1, 0);
	slot_status(2, IN);
	slot_read(2, 0xa1, 0x21, 0, 7);
	TEST_CHECK(!memcmp(memory + BUFFER, "\0\xc2\1\0\0\0\10", 7));
	setup(0x21, 0x22, 1, 0);
	slot_status(2, IN);
	TEST_CHECK(serial_state == ATHRILL_DEVICE_BUS_CAN_RECEIVE);
	control_at = first_control;
	read_request(0x80, 8, 0, 1);
	TEST_CHECK(memory[BUFFER] == 1);

	word(INPUT + 4, 1 | (1 << 4));
	word(INPUT + 64, 4U << 27);
	endpoint(4, 2, 64, 0, POINTER);
	issue(CONFIGURE, 2, 0, INPUT, 0, 1);
	trb(POINTER, 0x4241, 2, NORMAL, CYCLE | IOC | IDT);
	wr(DB + 8, 4);
	expect(POINTER, 1, 0, TRANSFER, 2, 4, 0);
	acknowledge();
	TEST_CHECK(serial_bytes == 2);
	TEST_CHECK(!athrill_device_reset(runtime) && !serial_state && !serial_bytes);
	stop();
}

static void second_transfers(void)
{
	uint32 first_control = control_at;

	control_at = CONTROL_2;
	setup(0x80, 8, 0, 1);
	trb(control_at, BUFFER, 1, DATA, CYCLE | IN);
	control_at += 16;
	trb(control_at, 0, 0, STATUS, CYCLE | IOC);
	wr(DB + 8, 1);
	expect(control_at, 1, 0, TRANSFER, 2, 1, 0);
	TEST_CHECK(memory[BUFFER] == 0);
	acknowledge();
	control_at = first_control;

	trb(POINTER, BUFFER, 1, NORMAL, CYCLE | IOC);
	wr(DB + 8, 3);
	expect(POINTER, 1, 0, TRANSFER, 2, 3, 0);
	TEST_CHECK(memory[BUFFER] == 0x5a);
	acknowledge();
}

static void two_devices(void)
{
	FakeDevice fake = { .device = { fake_reset, fake_address, fake_setup, fake_in, fake_out } };

	start("xhci", "input");
	Xhci *host = instance;
	UsbDevice *input = host->input;

	/* Use the input fixture with two USB 2 ports and one USB 3 port. */
	host->n2 = 2;
	host->n3 = 1;
	host->devices[1] = &fake.device;
	TEST_CHECK(input && host->devices[0] == input);
	TEST_CHECK(!athrill_device_reset(runtime) && fake.resets == 1);
	TEST_CHECK(reg(PORTSC) == 0x202e1 && reg(PORTSC + 16) == 0x202e1 && reg(PORTSC + 32) == 0x2a0);
	rings(2);
	wr(USBCMD, 5);
	expect(1U << 24, 1, 0, PORT, 0, 0, 0);
	expect(2U << 24, 1, 0, PORT, 0, 0, 0);
	acknowledge();
	reset_port(1);
	enumerate();
	configure();
	TEST_CHECK(fake.resets == 1 && !fake.setups && !fake.inputs && !fake.outputs);
	reset_port(2);
	TEST_CHECK(fake.resets == 2 && input->address(input) == 1);
	address_second();
	configure_second();
	TEST_CHECK(input->address(input) == 1 && fake.address == 2);
	second_transfers();
	TEST_CHECK(fake.setups == 2 && fake.inputs == 3 && fake.outputs == 1);

	wr(PORTSC + 16, 2);
	trb(POINTER + 16, BUFFER, 1, NORMAL, CYCLE | IOC);
	wr(DB + 8, 3);
	expect(POINTER + 16, 4, 1, TRANSFER, 2, 3, 0);
	acknowledge();
	read_request(0x80, 8, 0, 1);
	TEST_CHECK(memory[BUFFER] == 1);
	usb_input_ops.key(input, 4, TRUE);
	trb(KEYBOARD, BUFFER, 8, NORMAL, CYCLE | IOC);
	wr(DB + 4, 3);
	expect(KEYBOARD, 1, 0, TRANSFER, 1, 3, 0);
	TEST_CHECK(!memcmp(memory + BUFFER, "\0\0\4\0\0\0\0\0", 8));
	TEST_CHECK(fake.setups == 2 && fake.inputs == 3 && fake.outputs == 1);
	TEST_CHECK(!athrill_device_reset(runtime) && fake.resets == 3);
	TEST_CHECK(!input->address(input) && !fake.address);
	TEST_CHECK(reg(PORTSC) == 0x202e1 && reg(PORTSC + 16) == 0x202e1 && reg(PORTSC + 32) == 0x2a0);
	stop();
}

static void partial_transfer(void)
{
	start("xhci", "input");
	begin(1);
	address_device();
	Xhci *host = instance;
	UsbDevice device = { .address = packet_address, .out = split_out, .in = partial_in };

	host->devices[0] = &device;
	memcpy(memory + BUFFER, "abcdefgh", 8);
	trb(CONTROL, BUFFER, 3, DATA, CYCLE | CHAIN);
	trb(CONTROL + 16, BUFFER + 3, 5, NORMAL, CYCLE | IN | IOC);
	wr(DB + 4, 1);
	expect(CONTROL + 16, 1, 0, TRANSFER, 1, 1, 0);
	acknowledge();

	memset(memory + BUFFER, 0, 16);
	trb(CONTROL + 32, BUFFER, 16, DATA, CYCLE | IN | CHAIN);
	trb(CONTROL + 48, 0x1234, 0, EVENT_DATA, CYCLE | IOC);
	wr(DB + 4, 1);
	expect(CONTROL + 32, 6, 8, TRANSFER, 1, 1, 0);
	acknowledge();
	issue(RESET_EP, 1, 1, 0, 0, 1);
	TEST_CHECK(get(OUTPUT + 64) == 3 && get(OUTPUT + 72) == (CONTROL + 33));
	now = clock_at(8);
	wr(DB + 4, 1);
	expect(0x1234, 1, 16, TRANSFER, 1, 1, 4);
	TEST_CHECK(memory[BUFFER] == 1 && memory[BUFFER + 7] == 1 && memory[BUFFER + 8] == 2);
	host->devices[0] = host->input;
	stop();
}

static void stop_idle(void)
{
	static const uint32 types[] = { LINK, EVENT_DATA, NOOP_TRANSFER };

	start("xhci", "input");
	begin(1);
	address_device();
	for (uint32 i = 0; i < 3; i++) {
		uint32 at = CONTROL + 16 * i;

		trb(at, at + 16, 0, types[i], CYCLE | IOC);
		stop_transfer(1, at, 27, 0);
		TEST_CHECK(get(OUTPUT + 64) == 3 && get(OUTPUT + 72) == (at | 1));
		wr(DB + 4, 1);
		expect(i == 1 ? at + 16 : at, 1, 0, TRANSFER, 1, 1, i == 1 ? 4 : 0);
		acknowledge();
		TEST_CHECK(!irq && get(OUTPUT + 64) == 1);
	}
	stop();
}

static void memory_errors(void)
{
	for (uint32 i = 0; i < 8; i++) {
		start("xhci", "input");
		if (i < 3) {
			rings(1);
			if (i == 0) {
				wr64(ERSTBA, RAM);
			} else if (i == 1) {
				word(TABLE + 8, 15);
			} else {
				word(TABLE, RAM);
			}
			wr(USBCMD, 1);
		} else {
			begin(1);
			if (i == 3) {
				wr64(CRCR, RAM | 1);
				wr(DB, 0);
			} else {
				issue(ENABLE, 0, 0, 0, 0, 1);
				word(INPUT + 4, 3);
				word(INPUT + 68, 1 << 16);
				endpoint(1, 4, 8, 0, i == 7 ? RAM : CONTROL);
				if (i == 4) {
					wr64(DCBAAP, RAM);
				} else if (i == 5) {
					word(DCBAA + 8, RAM);
				}
				trb(command_at, i == 6 ? RAM : INPUT, 0, ADDRESS, CYCLE | (1 << 24));
				wr(DB, 0);
				if (i == 7) {
					wr(DB + 4, 1);
				}
			}
		}
		TEST_CHECK((reg(USBSTS) & 5) == 5 && !(reg(USBCMD) & 1));
		TEST_CHECK(tick(now) == ATHRILL_DEVICE_NO_EVENT);
		stop();
	}
	for (uint32 in = 0; in <= 1; in++) {
		start("xhci", "input");
		begin(1);
		address_device();
		setup(0x80, 6, 0x100, 8);
		trb(control_at, RAM, 8, DATA, CYCLE | (in ? IN : 0));
		wr(DB + 4, 1);
		expect(control_at, 2, 8, TRANSFER, 1, 1, 0);
		TEST_CHECK(!(reg(USBSTS) & 5) && get(OUTPUT + 64) == 2);
		stop();
	}
}

static void endless_rings(void)
{
	start("xhci", "input");
	begin(1);
	trb(COMMANDS, COMMANDS, 0, LINK, CYCLE);
	wr(DB, 0);
	TEST_CHECK(reg(USBSTS) == 0x1001 && !reg(CRCR));
	stop();

	start("xhci", "input");
	begin(1);
	address_device();
	trb(CONTROL, CONTROL, 0, LINK, CYCLE);
	wr(DB + 4, 1);
	TEST_CHECK(reg(USBSTS) == 0x1001);
	stop();

	start("xhci", "input");
	begin(1);
	address_device();
	trb(CONTROL, 0, 0, NOOP_TRANSFER, CYCLE);
	trb(CONTROL + 16, CONTROL, 0, LINK, CYCLE);
	wr(DB + 4, 1);
	TEST_CHECK(tick(0) == clock_at(1) && !irq);
	uint32 before = reads;

	/* Without the skipping of ticks the model looks for room, but not at the 1024 TRBs. */
	TEST_CHECK(tick(clock_at(1) - 1) == 1 && reads - before < 8);
	TEST_CHECK(tick(clock_at(1)) == clock_at(2) - now && reads > before);
	TEST_CHECK(!reg(USBSTS));
	stop();
}

int main(void)
{
	construction("xhci");
	construction("dwc3");
	start("dwc3", "input");
	dwc3_registers();
	begin(1);
	enumerate();
	stop();

	start("xhci", "input");
	begin(1);
	enumerate();
	configure();
	hid();
	recover();
	stop_waiting();
	stop();

	commands();
	full_ring();
	split_packets();
	packet_events();
	short_events();
	short_full_ring();
	transfer_links();
	command_states();
	transfer_errors();
	address_failure();
	stop_idle();
	partial_transfer();
	two_devices();
	TEST_CHECK(build("xhci", "serial-parent") == -1 && !runtime && !mmio);
	serial_child("xhci");
	serial_child("dwc3");
	memory_errors();
	endless_rings();
	puts("test_xhci: PASS");
	return 0;
}
