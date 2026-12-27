/* MCP2515 SPI commands and virtual time, DS20001801J.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "athrill_can_frame.h"
#include "test_check.h"

#include <string.h>

static const AthrillDeviceModelOps *model = &athrill_device_mcp2515_model;
static const AthrillDeviceBusListenerOps *listener;
static void *chip;
static uint64 now;
static uint64 length;
static uint64 request;
static uint64 cancelled;
static uint32 state;
static std_bool connected;
static std_bool high;
static AthrillDeviceBusFrame sent;
static uint8 bytes[8];

static uint64 frequency(void *context)
{
	(void)context;
	return 1000000;
}

static uint64 clock_now(void *context)
{
	(void)context;
	return now;
}

static sint32 oscillator(void *context, uint32 index, uint64 *hz)
{
	(void)context;
	TEST_CHECK(index == 0);
	*hz = 16000000;
	return 0;
}

static sint32 gpio(void *context, const char *key, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)context;
	TEST_CHECK(index == 0 && strcmp(key, "int-gpios") == 0);
	line->value = 24;
	return 0;
}

static sint32 drive(void *context, AthrillDeviceGpioLine line, std_bool level)
{
	(void)context;
	TEST_CHECK(line.value == 24);
	high = level;
	return 0;
}

static sint32 connect_bus(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *ops,
	void *instance)
{
	(void)context;
	TEST_CHECK(kind == ATHRILL_DEVICE_BUS_CAN && instance == chip);
	listener = ops;
	return connected;
}

static void set_state(void *context, uint32 flags)
{
	(void)context;
	state = flags;
}

static uint64 submit(void *context, uint64 from, uint64 clocks, const AthrillDeviceBusFrame *frame)
{
	(void)context;
	TEST_CHECK(from == now && frame->size <= sizeof(bytes));
	sent = *frame;
	if (frame->size != 0) {
		memcpy(bytes, frame->data, frame->size);
	}
	length = clocks;
	return ++request;
}

static void cancel(void *context, uint64 number)
{
	(void)context;
	cancelled = number;
}

static void request_tick(void *context)
{
	(void)context;
}

static void setup(std_bool bus)
{
	static const AthrillDeviceNode node = { .path = "/spi/mcp2515@1" };
	static const AthrillDeviceTargetOps target = { .time_now = clock_now, .time_frequency_hz = frequency };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(AthrillDeviceResourceOps),
		.get_gpio = gpio, .gpio_drive = drive, .get_fixed_clock = oscillator,
		.bus_connect = connect_bus, .bus_set_state = set_state, .bus_submit = submit,
		.bus_cancel = cancel, .request_tick = request_tick
	};
	AthrillDeviceCreateArgs create = { &target, NULL, &node };
	AthrillDeviceConnectArgs connect = { &resources, NULL };

	if (chip != NULL) {
		model->destroy(chip);
	}
	connected = bus;
	now = 0;
	state = 0;
	TEST_CHECK(model->create(&create, &chip) == 0);
	TEST_CHECK(model->connect(chip, &connect) == 0);
	TEST_CHECK(model->reset(chip) == 0 && high);
}

static uint8 transfer(uint8 byte)
{
	return model->spi->exchange_byte(chip, byte);
}

static void start(uint8 command)
{
	model->spi->set_chip_select(chip, TRUE);
	transfer(command);
}

static void end(void)
{
	model->spi->set_chip_select(chip, FALSE);
}

static void command(uint8 cmd)
{
	start(cmd);
	end();
}

static uint8 read_reg(uint8 address)
{
	uint8 value;

	start(3);
	transfer(address);
	value = transfer(0);
	end();
	return value;
}

static void write_reg(uint8 address, uint8 value)
{
	start(2);
	transfer(address);
	transfer(value);
	end();
}

static void modify(uint8 address, uint8 mask, uint8 value)
{
	start(5);
	transfer(address);
	transfer(mask);
	transfer(value);
	end();
}

static uint8 status(uint8 cmd)
{
	uint8 value;

	start(cmd);
	value = transfer(0);
	TEST_CHECK(transfer(0) == value);
	end();
	return value;
}

static uint64 tick(uint64 clock)
{
	AthrillDeviceTickResult result;

	now = clock;
	TEST_CHECK(model->tick(chip, now, &result) == 0);
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	return result.next_event_interval;
}

static void timing(void)
{
	start(2);
	transfer(0x28);
	transfer(1);
	transfer(0xb5);
	transfer(0);
	end();
}

static void load(uint8 command, uint8 id)
{
	start(command);
	transfer(id);
	transfer(0x60);
	transfer(0);
	transfer(0);
	transfer(3);
	transfer(1);
	transfer(2);
	transfer(3);
	end();
}

static void loopback(void)
{
	setup(FALSE);
	TEST_CHECK(read_reg(0x0f) == 0x87 && read_reg(0x7e) == 0x80);
	timing();
	write_reg(0x2b, 5);
	write_reg(0x0f, 0x40);
	write_reg(0x29, 0);
	TEST_CHECK(read_reg(0x29) == 0xb5);
	load(0x40, 0x24);
	command(0x81);
	TEST_CHECK(status(0xa0) == 4 && high);
	TEST_CHECK(tick(0) == 150 && tick(149) == 1);
	TEST_CHECK(tick(150) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(status(0xa0) == 9 && !high && read_reg(0x0e) == 0x46);
	TEST_CHECK(status(0xb0) == 0x40);
	start(0x90);
	TEST_CHECK(transfer(0) == 0x24 && transfer(0) == 0x60);
	end();
	TEST_CHECK(status(0xa0) == 8 && !high);
	modify(0x2c, 4, 0);
	TEST_CHECK(high);
	command(0xc0);
	TEST_CHECK(read_reg(0x0e) == 0x80 && read_reg(0x2b) == 0);
}

static void filters(void)
{
	uint8 data[] = {0x22, 0x55};
	AthrillDeviceBusFrame f = { .data = data, .size = 2, .as.can.id = 0x123 };

	setup(TRUE);
	write_reg(0x20, 0xff);
	write_reg(0x21, 0xe8);
	write_reg(0x22, 0xff);
	write_reg(0x24, 0xff);
	write_reg(0x25, 0xe8);
	write_reg(4, 0x24);
	write_reg(5, 0x60);
	write_reg(6, 0x22);
	write_reg(8, 0x24);
	write_reg(9, 0x68);
	write_reg(0x60, 4);
	write_reg(0x0f, 0x60);
	TEST_CHECK(state == ATHRILL_DEVICE_BUS_CAN_RECEIVE);
	data[0] = 0;
	listener->received(chip, now, &f);
	TEST_CHECK(status(0xb0) == 0);
	data[0] = 0x22;
	listener->received(chip, now, &f);
	TEST_CHECK(status(0xb0) == 0x41 && read_reg(0x60) == 7);
	listener->received(chip, now, &f);
	TEST_CHECK(read_reg(0x70) == 1);
	listener->received(chip, now, &f);
	TEST_CHECK(read_reg(0x2d) == 0x80 && read_reg(0x2c) == 0x23);
	command(0x92);
	TEST_CHECK(status(0xb0) == 0x87);
	start(0x96);
	TEST_CHECK(transfer(0) == 0x22 && transfer(0) == 0x55);
	end();
	f.as.can.extended = 1;
	f.as.can.id = 0x123U << 18;
	f.as.can.remote = 1;
	f.as.can.length = 8;
	f.size = 0;
	listener->received(chip, now, &f);
	TEST_CHECK(status(0xb0) == 0x9a && read_reg(0x75) == 0x48);
	command(0x94);
	TEST_CHECK(status(0xb0) == 0);
}

static void arbitration(void)
{
	setup(TRUE);
	timing();
	write_reg(0x0f, 0);
	TEST_CHECK(state == 3);
	load(0x40, 0x24);
	load(0x42, 0x45);
	start(0x43);
	transfer(0xaa);
	end();
	TEST_CHECK(read_reg(0x46) == 0xaa);
	load(0x44, 0x66);
	write_reg(0x30, 2);
	write_reg(0x40, 3);
	write_reg(0x50, 3);
	command(0x87);
	TEST_CHECK(sent.as.can.id == 0x333 && length == athrill_can_frame_ns(&sent, 500000, 0) / 1000);
	listener->send_event(chip, now, request, ATHRILL_DEVICE_BUS_ARBITRATION_LOST);
	TEST_CHECK(read_reg(0x50) == 0x2b);
	listener->send_event(chip, now, request, ATHRILL_DEVICE_BUS_STARTED);
	write_reg(0x0f, 0x90);
	TEST_CHECK(read_reg(0x30) == 0x42 && read_reg(0x40) == 0x43);
	TEST_CHECK((read_reg(0x0e) & 0xe0) == 0);
	listener->send_event(chip, now, request, ATHRILL_DEVICE_BUS_SENT);
	TEST_CHECK(read_reg(0x50) == 3 && read_reg(0x0e) == 0x80);
	write_reg(0x0f, 8);
	command(0x81);
	TEST_CHECK(sent.as.can.single_shot);
	listener->send_event(chip, now, request, ATHRILL_DEVICE_BUS_ARBITRATION_LOST);
	TEST_CHECK(read_reg(0x30) == 0x22);
	command(0x82);
	modify(0x40, 8, 0);
	TEST_CHECK(cancelled == request);
	listener->send_event(chip, now, request, ATHRILL_DEVICE_BUS_CANCELLED);
	TEST_CHECK(read_reg(0x40) == 0x43);
}

static void receive_errors(void)
{
	AthrillDeviceBusFrame frame = { .as.can.fd = 1 };

	setup(TRUE);
	write_reg(0x0f, 0);
	write_reg(0x2b, 0x80);
	for (unsigned i = 0; i < 128; i++) {
		listener->received(chip, now, &frame);
	}
	TEST_CHECK(read_reg(0x1d) == 128 && read_reg(0x2d) == 0x0b && !high);
	TEST_CHECK(status(0xb0) == 0);
	frame.as.can.fd = 0;
	listener->received(chip, now, &frame);
	TEST_CHECK(read_reg(0x1d) == 127 && read_reg(0x2d) == 3 && status(0xb0) == 0x40);
	write_reg(0x0f, 0x80);
	TEST_CHECK(read_reg(0x1d) == 0 && read_reg(0x2d) == 0);
}

static void errors_and_wake(void)
{
	setup(FALSE);
	timing();
	write_reg(0x0f, 0);
	load(0x40, 0x24);
	command(0x81);
	for (unsigned i = 1; i <= 32; i++) {
		TEST_CHECK(tick(150 * i) == 150);
		TEST_CHECK(read_reg(0x1c) == (i < 16 ? 8 * i : 128));
	}
	TEST_CHECK(read_reg(0x2d) == 0x15 && read_reg(0x2c) == 0xa0);
	command(0xc0);
	TEST_CHECK(tick(now) == ATHRILL_DEVICE_NO_EVENT);
	timing();
	write_reg(0x0f, 8);
	load(0x40, 0x24);
	command(0x81);
	TEST_CHECK(tick(now + 150) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(read_reg(0x30) == 0x10 && read_reg(0x1c) == 8);
	setup(TRUE);
	write_reg(0x0f, 0x20);
	write_reg(0x2b, 0x40);
	AthrillDeviceBusFrame f = {0};
	listener->received(chip, now, &f);
	TEST_CHECK(!high && tick(0) == 8 && tick(7) == 1);
	TEST_CHECK(tick(8) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(read_reg(0x0e) == 0x64 && state == ATHRILL_DEVICE_BUS_CAN_RECEIVE);
	TEST_CHECK(status(0xb0) == 0);
}

int main(void)
{
	loopback();
	filters();
	arbitration();
	receive_errors();
	errors_and_wake();
	model->destroy(chip);
	puts("test_mcp2515: PASS");
	return 0;
}
