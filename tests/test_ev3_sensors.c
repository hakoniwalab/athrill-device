/* SPDX-License-Identifier: MIT */
#include "am1808_board.h"
#include "athrill_protocol_uart.h"
#include "uart_flow.h"

#include <math.h>

enum { SPI = 0x01c41000, GPIO = 0x01e26000, UART0 = 0x01c42000, UART1 = 0x01d0c000, MCASP = 0x01d00000 };
enum { MS = 300000, START_CHAR = 1250000 };
static const char *sensor1, *sensor2, *sensor3, *sensor4, *events, *motor, *manifest;

static sint32 settings(void *instance, const char *key, const char **value)
{
	if (!strcmp(key, "DEVICE_CONFIG_EV3_BATTERY_MV") && manifest) {
		*value = "9000";
	} else if (!strcmp(key, "DEVICE_CONFIG_EV3_MANIFEST") && manifest) {
		*value = manifest;
	} else if (!strcmp(key, "DEVICE_CONFIG_EV3_SENSOR_1") && sensor1) {
		*value = sensor1;
	} else if (!strcmp(key, "DEVICE_CONFIG_EV3_SENSOR_2") && sensor2) {
		*value = sensor2;
	} else if (!strcmp(key, "DEVICE_CONFIG_EV3_SENSOR_3") && sensor3) {
		*value = sensor3;
	} else if (!strcmp(key, "DEVICE_CONFIG_EV3_SENSOR_4") && sensor4) {
		*value = sensor4;
	} else if (!strcmp(key, "DEVICE_CONFIG_EV3_INPUT_EVENTS") && events) {
		*value = events;
	} else if (!strcmp(key, "DEVICE_CONFIG_EV3_MOTOR_A") && motor) {
		*value = motor;
	} else {
		return host(instance, key, value);
	}
	return 0;
}

static AthrillDeviceRuntime *board(void)
{
	static AthrillDeviceTargetOps configured;
	configured = target;
	configured.host_value = settings;
	AthrillDeviceRuntime *runtime;
	TEST_CHECK(try_board(&configured, &runtime) == 0);
	return runtime;
}

static void setup_spi(void)
{
	write_reg(SPI, 1);
	write_reg(SPI + 4, 3);
	write_reg(SPI + 0x14, 0xe08);
	write_reg(SPI + 0x3c, 0);
	write_reg(SPI + 0x50, 0x14a10);
	write_reg(SPI + 0x48, 0x0a0a0a0a);
	write_reg(SPI + 0x4c, 8);
	write_reg(SPI + 4, 0x01000003);
}

static uint16 transfer(AthrillDeviceRuntime *runtime, uint16 word)
{
	write_reg(SPI + 0x38, word);
	board_tick(runtime, clock_now + 2423);
	TEST_CHECK(read_reg(SPI + 0x40) >> 31);
	board_tick(runtime, clock_now + 1);
	uint32 reply = read_reg(SPI + 0x40);
	TEST_CHECK(reply < 65536);
	board_tick(runtime, clock_now + 25);
	return (uint16)reply;
}

static std_bool high(unsigned pin)
{
	return (read_reg(GPIO + 0x20 + 0x28 * (pin / 32)) & (1U << (pin % 32))) != 0;
}

static void open_ports(void)
{
	AthrillDeviceRuntime *runtime = build_board();
	TEST_CHECK(high(34) && high(143) && high(123) && high(120));
	TEST_CHECK(high(2) && high(14) && high(12) && high(1));
	TEST_CHECK(!high(15) && !high(13) && !high(30) && !high(31));
	setup_spi();
	transfer(runtime, 0x1b40);
	transfer(runtime, 0x1ac0);
	TEST_CHECK(transfer(runtime, 0x1a40) == 0x6ffc);
	TEST_CHECK(transfer(runtime, 0x1a40) == 0x5000);
	TEST_CHECK(transfer(runtime, 0) == 0x4000);
	write_reg(GPIO + 0x10, ~(1U << 6));
	write_reg(GPIO + 0x18, 1U << 6);
	TEST_CHECK(transfer(runtime, 0) == 0x4ca0);
	athrill_device_destroy(runtime);
}

static void scan(void)
{
	sensor1 = "touch";
	sensor2 = "touch";
	motor = "large";
	events = "0:touch_1:1,2:touch_2:1,4:touch_2:0";
	AthrillDeviceRuntime *runtime = board();
	setup_spi();
	write_reg(GPIO + 0x10, ~(1U << 6));
	write_reg(GPIO + 0x18, 1U << 6);
	for (unsigned i = 0; i < 6; i++) {
		TEST_CHECK(transfer(runtime, 0x400f) == 0);
	}
	const uint16 requests[] = { 0x1b40, 0x1c40, 0x1d40, 0x1e40, 0x1ac0, 0x1bc0, 0x1cc0, 0x1dc0 };
	const uint16 pairs[] = { 0x1840, 0x1ec0, 0x1f40, 0x1940, 0x1fc0, 0x19c0, 0x1a40, 0x18c0 };
	const uint16 replies[] = { 0x6154, 0x8154, 0xaffc, 0xcffc, 0x5fd4, 0x7000, 0x9000, 0xb000 };
	const uint16 pair_replies[] = { 0, 0xd000, 0xe000, 0x2000, 0xf000, 0x3000, 0x4ca0, 0x1664 };
	uint16 previous = 0;
	for (unsigned i = 0; i < 8; i++) {
		for (unsigned j = 0; j < 10; j++) {
			uint16 request = j < 8 ? requests[j] : pairs[i];
			uint16 expected = j < 2 ? previous : replies[j - 2];
			TEST_CHECK(transfer(runtime, request) == expected);
		}
		previous = pair_replies[i];
	}
	TEST_CHECK(transfer(runtime, 0x1bc0) == previous);
	TEST_CHECK(transfer(runtime, 0x1bc0) == previous);
	TEST_CHECK(high(15) && !high(13) && !high(2) && !high(14));
	board_tick(runtime, 2 * MS - 1);
	TEST_CHECK(!high(13));
	board_tick(runtime, 2 * MS);
	TEST_CHECK(high(13));
	TEST_CHECK(transfer(runtime, 0) == 0x7fd4);
	board_tick(runtime, 4 * MS);
	TEST_CHECK(!high(13));
	TEST_CHECK(transfer(runtime, 0) == 0x7000);
	athrill_device_destroy(runtime);
	sensor1 = sensor2 = motor = events = NULL;
}

static void converter_modes(void)
{
	AthrillDeviceRuntime *runtime = build_board();
	setup_spi();
	transfer(runtime, 0x400f);
	transfer(runtime, 0x1b1a);
	TEST_CHECK(transfer(runtime, 0x1b40) == 0xa000);
	TEST_CHECK(transfer(runtime, 0x1b60) == 0x6ffc);
	TEST_CHECK(transfer(runtime, 0x1b40) == 0x6ffc);
	TEST_CHECK(transfer(runtime, 0) == 0);
	TEST_CHECK(transfer(runtime, 0) == 0x6ffc);
	transfer(runtime, 0x8000);
	transfer(runtime, 0x0024);
	transfer(runtime, 0x2800);
	transfer(runtime, 0);
	TEST_CHECK(transfer(runtime, 0) == 0x2000);
	TEST_CHECK(transfer(runtime, 0) == 0x5000);
	TEST_CHECK(transfer(runtime, 0) == 0x2000);
	transfer(runtime, 0x9080);
	transfer(runtime, 0x3800);
	transfer(runtime, 0);
	TEST_CHECK(transfer(runtime, 0) == 0x0000);
	TEST_CHECK(transfer(runtime, 0) == 0x1000);
	TEST_CHECK(transfer(runtime, 0) == 0x2000);
	TEST_CHECK(transfer(runtime, 0) == 0x0000);
	athrill_device_destroy(runtime);
}

/* Decode the wire independently of the sensor's mode table. */
typedef struct {
	const char *name, *symbol;
	float maximum, si;
	uint8 format[4];
} Expected;

static const Expected colour[] = {
	{ "COL-REFLECT", "pct", 100, 100, {1,0,3,0} },
	{ "COL-AMBIENT", "pct", 100, 100, {1,0,3,0} },
	{ "COL-COLOR", "col", 8, 8, {1,0,1,0} },
	{ "REF-RAW", "raw", 1020, 1020, {2,1,4,0} },
	{ "RGB-RAW", "raw", 1020, 1020, {3,1,4,0} },
	{ "COL-CAL", "raw", 1020, 1020, {4,1,4,0} }
};

static const Expected ultrasonic[] = {
	{ "US-DIST-CM", "cm", 2550, 255, {1,1,5,1} },
	{ "US-DIST-IN", "inch", 1003, 100.3f, {1,1,5,1} },
	{ "US-LISTEN", "bin", 1, 1, {1,0,1,0} },
	{ "US-SI-CM", "cm", 2550, 255, {1,1,5,1} },
	{ "US-SI-IN", "inch", 1003, 100.3f, {1,1,5,1} },
	{ "US-DC-CM", "cm", 2550, 255, {1,1,5,1} },
	{ "US-DC-IN", "inch", 1003, 100.3f, {1,1,5,1} }
};

typedef struct {
	uint8 bytes[512];
	uint64 times[512];
	unsigned size, cursor;
	uint64 due;
	AthrillDeviceNode node;
} Wire;

static sint32 output_byte(void *instance, uint8 byte)
{
	Wire *wire = instance;
	TEST_CHECK(wire->size < sizeof(wire->bytes));
	wire->times[wire->size] = clock_now;
	wire->bytes[wire->size++] = byte;
	return 0;
}

static sint32 sample(void *instance, uint64 clock, AthrillDeviceEv3Sample *value)
{
	(void)instance;
	*value = (AthrillDeviceEv3Sample){ .red = 1, .green = 0.5, .blue = 0.25,
		.distance = clock < 2300 * MS ? 2.5 : 0.5, .angle = 81, .rate = -22,
		.reflected = (clock / MS) % 100 };
	return 0;
}

static sint32 get_source(void *context, const char *name, const AthrillDeviceEv3InputOps **ops, void **instance)
{
	static const AthrillDeviceEv3InputOps source = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(source), sample, NULL, NULL
	};
	TEST_CHECK(!strcmp(name, "value-source"));
	*ops = &source;
	*instance = context;
	return 0;
}

/* Only a node of a board has a serial line behind it. The context of another node is not read. */
static void foreign_node(void)
{
	static const AthrillDeviceNodeOps other = { .struct_size = sizeof(other) };
	static union {
		AthrillDeviceNode node;
		uint8 bytes[4096];
	} foreign;
	static uint8 context[4096];
	memset(&foreign, 1, sizeof(foreign));
	memset(context, 1, sizeof(context));
	foreign.node.ops = &other;
	foreign.node.context = context;
	TEST_CHECK(athrill_uart_peer_set_baud(&foreign.node, 2400) == -1);
	foreign.node.ops = NULL;
	TEST_CHECK(athrill_uart_peer_set_baud(&foreign.node, 2400) == -1);
	TEST_CHECK(athrill_uart_peer_set_baud(NULL, 2400) == -1);
}

static const AthrillDeviceModelOps *serial = &athrill_device_ev3_uart_sensor_model;

static void *start(Wire *wire, const char *compatible)
{
	wire->node = (AthrillDeviceNode){ .matched_compatible = compatible };
	AthrillDeviceCreateArgs create = { &target, NULL, &wire->node };
	static const AthrillDeviceResourceOps resources = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources),
		.get_ev3_input = get_source, .uart_send = output_byte
	};
	AthrillDeviceConnectArgs connect = { &resources, wire };
	void *chip;
	clock_now = 0;
	TEST_CHECK(serial->create(&create, &chip) == 0);
	TEST_CHECK(serial->connect(chip, &connect) == 0);
	TEST_CHECK(serial->reset(chip) == 0);
	wire->due = 0;
	return chip;
}

static void tick_to(void *chip, Wire *wire, uint64 time)
{
	while (wire->due <= time) {
		AthrillDeviceTickResult result;
		clock_now = wire->due;
		TEST_CHECK(serial->tick(chip, clock_now, &result) == 0);
		TEST_CHECK(result.next_event_interval > 0);
		wire->due += result.next_event_interval;
	}
	clock_now = time;
}

static void send(void *chip, Wire *wire, uint8 byte)
{
	TEST_CHECK(serial->uart->receive_byte(chip, byte) == 0);
	wire->due = clock_now;
	tick_to(chip, wire, clock_now);
}

static void message(Wire *wire, uint8 kind, uint8 mode, int info, const void *payload, unsigned length)
{
	unsigned start = wire->cursor;
	TEST_CHECK(start < wire->size);
	uint8 header = wire->bytes[wire->cursor++];
	TEST_CHECK((header >> 6) == kind && (header & 7) == mode);
	unsigned size = 1U << ((header >> 3) & 7);
	TEST_CHECK(size >= length && (size == 1 || size / 2 < length));
	if (info >= 0) {
		TEST_CHECK(wire->bytes[wire->cursor++] == info);
	}
	TEST_CHECK(wire->cursor + size < wire->size);
	TEST_CHECK(!memcmp(wire->bytes + wire->cursor, payload, length));
	for (unsigned i = length; i < size; i++) {
		TEST_CHECK(!wire->bytes[wire->cursor + i]);
	}
	wire->cursor += size;
	uint8 check = 0xff;
	while (start < wire->cursor) {
		check ^= wire->bytes[start++];
	}
	TEST_CHECK(wire->bytes[wire->cursor++] == check);
}

static void startup(Wire *wire, uint8 type, const Expected *modes, unsigned count)
{
	uint8 counts[] = { count - 1, 2 };
	const uint8 speed[] = { 0, 225, 0, 0 };
	message(wire, 1, 0, -1, &type, 1);
	message(wire, 1, 1, -1, counts, 2);
	message(wire, 1, 2, -1, speed, 4);
	uint64 time = 500 * MS;
	for (unsigned i = count; i-- > 0;) {
		unsigned start = i == count - 1 ? 0 : wire->cursor;
		const Expected *mode = &modes[i];
		float raw[] = { 0, mode->maximum };
		float si[] = { 0, mode->si };
		message(wire, 2, i, 0, mode->name, strlen(mode->name));
		message(wire, 2, i, 1, raw, 8);
		message(wire, 2, i, 3, si, 8);
		message(wire, 2, i, 4, mode->symbol, strlen(mode->symbol));
		message(wire, 2, i, 128, mode->format, 4);
		if (!i) {
			TEST_CHECK(wire->bytes[wire->cursor++] == 4);
		}
		for (unsigned j = start; j < wire->cursor; j++) {
			TEST_CHECK(wire->times[j] == time + START_CHAR);
			time += START_CHAR;
		}
		time += 10 * MS;
	}
	TEST_CHECK(wire->cursor == wire->size);
}

static void sensor_protocol(void)
{
	Wire first = {0}, second = {0};
	void *light = start(&first, "lego,ev3-color-sensor");
	void *sonar = start(&second, "lego,ev3-ultrasonic-sensor");
	const AthrillDeviceUartLineOps *line = athrill_device_uart_line_ops(serial->uart);
	TEST_CHECK(line && line->line_state(light).break_active);
	tick_to(light, &first, 500 * MS - 1);
	TEST_CHECK(!first.size && line->line_state(light).break_active);
	tick_to(light, &first, 500 * MS);
	TEST_CHECK(!line->line_state(light).break_active && line->line_state(light).baud == 2400);
	tick_to(light, &first, 1900 * MS);
	startup(&first, 29, colour, 6);
	tick_to(sonar, &second, 2100 * MS);
	startup(&second, 30, ultrasonic, 7);
	uint64 end = first.times[first.size - 1];
	tick_to(light, &first, end + 80 * MS - 1);
	TEST_CHECK(!line->line_state(light).break_active);
	tick_to(light, &first, end + 80 * MS);
	TEST_CHECK(line->line_state(light).break_active);
	tick_to(light, &first, end + 580 * MS + START_CHAR);
	TEST_CHECK(first.bytes[first.cursor] == 0x40);
	serial->destroy(light);
	clock_now = 2100 * MS;
	send(sonar, &second, 4);
	TEST_CHECK(line->line_state(sonar).baud == 57600);
	tick_to(sonar, &second, 2101 * MS);
	const uint8 distance[] = { 0xc4, 9 };
	message(&second, 3, 0, -1, distance, 2);
	send(sonar, &second, 2);
	tick_to(sonar, &second, 2102 * MS);
	message(&second, 3, 0, -1, distance, 2);
	tick_to(sonar, &second, 2310 * MS);
	TEST_CHECK(second.cursor == second.size);
	tick_to(sonar, &second, 2311 * MS);
	const uint8 nearer[] = { 0xf4, 1 };
	message(&second, 3, 0, -1, nearer, 2);
	tick_to(sonar, &second, 3101 * MS - 1);
	TEST_CHECK(!line->line_state(sonar).break_active);
	tick_to(sonar, &second, 3101 * MS);
	TEST_CHECK(line->line_state(sonar).break_active);
	serial->destroy(sonar);
}

static void changes(void)
{
	Wire wire = {0};
	void *chip = start(&wire, "lego,ev3-color-sensor");
	tick_to(chip, &wire, 1900 * MS);
	wire.cursor = wire.size;
	send(chip, &wire, 4);
	tick_to(chip, &wire, 1904 * MS - 1);
	for (uint8 i = 0; i < 4; i++) {
		message(&wire, 3, 0, -1, &i, 1);
	}
	TEST_CHECK(wire.cursor == wire.size);
	send(chip, &wire, 0x43);
	send(chip, &wire, 4);
	send(chip, &wire, 0);
	tick_to(chip, &wire, 1905 * MS - 1);
	uint8 value = 4;
	message(&wire, 3, 0, -1, &value, 1);
	send(chip, &wire, 0x43);
	send(chip, &wire, 4);
	send(chip, &wire, 0xff ^ 0x43 ^ 4);
	tick_to(chip, &wire, 1907 * MS);
	const uint8 rgb[] = { 0xfc, 3, 0xfe, 1, 0xff, 0 };
	message(&wire, 3, 4, -1, rgb, 6);
	TEST_CHECK(wire.cursor == wire.size);
	serial->destroy(chip);
}

static void gyro_reset(void)
{
	Wire wire = {0};
	void *chip = start(&wire, "lego,ev3-gyro-sensor");
	tick_to(chip, &wire, 1650 * MS);
	TEST_CHECK(wire.size && wire.bytes[wire.size - 1] == 4);
	wire.cursor = wire.size;
	send(chip, &wire, 4);
	tick_to(chip, &wire, clock_now + MS);
	const uint8 angle[] = { 81, 0 };
	message(&wire, 3, 0, -1, angle, 2);
	send(chip, &wire, 0x43);
	send(chip, &wire, 3);
	send(chip, &wire, 0xff ^ 0x43 ^ 3);
	tick_to(chip, &wire, clock_now + 2 * MS);
	const uint8 both[] = { 81, 0, 234, 255 };
	message(&wire, 3, 3, -1, both, 4);
	send(chip, &wire, 0x44);
	send(chip, &wire, 1);
	send(chip, &wire, 0xff ^ 0x44 ^ 1);
	tick_to(chip, &wire, clock_now + 3 * MS);
	const uint8 zero[] = { 0, 0, 234, 255 };
	message(&wire, 3, 3, -1, zero, 4);
	TEST_CHECK(wire.cursor == wire.size);
	serial->destroy(chip);
}

static void two_ports(void)
{
	sensor1 = "colour";
	sensor2 = "ultrasonic";
	AthrillDeviceRuntime *runtime = board();
	console_count = 0;
	const unsigned uarts[] = { UART1, UART0 };
	for (unsigned i = 0; i < 2; i++) {
		unsigned uart = uarts[i];
		write_reg(uart + 0x30, 0x6001);
		write_reg(uart + 0x0c, 3);
		write_reg(uart + 8, 1);
		write_reg(uart + 0x20, 81);
	}
	write_reg(UART1, 'A');
	TEST_CHECK(console_count == 1 && console_bytes[0] == 'A');
	for (unsigned i = 0; i < 2; i++) {
		write_reg(uarts[i] + 0x20, 0x42);
		write_reg(uarts[i] + 0x24, 0x0f);
	}
	TEST_CHECK(!high(15) && !high(13));
	board_tick(runtime, 500 * MS);
	TEST_CHECK(high(15) && high(13));
	board_tick(runtime, 500 * MS + START_CHAR);
	TEST_CHECK(read_reg(UART1) == 0x40 && read_reg(UART0) == 0x40);
	board_tick(runtime, 500 * MS + 2 * START_CHAR);
	TEST_CHECK(read_reg(UART1) == 29 && read_reg(UART0) == 30);
	/* The console still observes TX. Only the sensor at the matching baud
	 * takes the ACK. The FIFO can be cleared after the startup messages. */
	board_tick(runtime, 1900 * MS);
	write_reg(UART1 + 8, 3);
	write_reg(UART1, 4);
	write_reg(UART1 + 0x20, 163);
	write_reg(UART1 + 0x24, 0);
	board_tick(runtime, 1901 * MS);
	TEST_CHECK(read_reg(UART1) == 0xc0);
	TEST_CHECK(read_reg(UART1) == 0);
	TEST_CHECK(read_reg(UART1) == 0x3f);
	TEST_CHECK(console_count == 2 && console_bytes[1] == 4);
	board_tick(runtime, 2100 * MS);
	write_reg(UART0 + 8, 3);
	write_reg(UART0, 4);
	board_tick(runtime, 2100 * MS + 1250000);
	write_reg(UART0 + 0x20, 163);
	write_reg(UART0 + 0x24, 0);
	board_tick(runtime, 2106 * MS);
	TEST_CHECK(read_reg(UART0) == 0xc8);
	TEST_CHECK(read_reg(UART0) == 0xf6 && read_reg(UART0) == 9);
	TEST_CHECK(read_reg(UART0) == (0xff ^ 0xc8 ^ 0xf6 ^ 9));
	athrill_device_destroy(runtime);
}

/* Port 3 has only the pins of the McASP: 4 to the sensor, 2 from it. */
static uint8 pin_byte(AthrillDeviceRuntime *runtime, unsigned bit_clocks)
{
	uint64 limit = clock_now + 2 * MS;
	while (read_reg(MCASP + 0x1c) & 4) {
		TEST_CHECK(clock_now < limit);
		board_tick(runtime, clock_now + bit_clocks / 50);
	}
	uint64 start = clock_now;
	uint8 byte = 0;
	for (unsigned bit = 0; bit < 8; bit++) {
		board_tick(runtime, start + (2 * bit + 3) * bit_clocks / 2);
		byte |= (read_reg(MCASP + 0x1c) >> 2 & 1) << bit;
	}
	board_tick(runtime, start + 19 * bit_clocks / 2);
	TEST_CHECK(read_reg(MCASP + 0x1c) & 4);
	return byte;
}

static void pin_port(void)
{
	sensor3 = "colour";
	AthrillDeviceRuntime *runtime = board();
	write_reg(MCASP + 0x18, 0x10);
	write_reg(MCASP + 0x10, 0x10);
	write_reg(MCASP + 0x14, 0x10);
	/* The McASP times each character of the sensor from the tick that offers it. */
	for (unsigned ms = 1; ms <= 1900; ms++) {
		board_tick(runtime, (uint64)ms * MS);
	}
	/* An ACK at 2400 baud: the start bit, 4 from its lowest bit, the stop bit. */
	for (unsigned bit = 0; bit < 10; bit++) {
		write_reg(MCASP + 0x18, 0x208 >> bit & 1 ? 0x10 : 0);
		board_tick(runtime, clock_now + 125000);
	}
	/* The sensor goes on at 57600 baud. */
	TEST_CHECK(pin_byte(runtime, 5208) == 0xc0);
	TEST_CHECK(pin_byte(runtime, 5208) == 0);
	TEST_CHECK(pin_byte(runtime, 5208) == 0x3f);
	athrill_device_destroy(runtime);
	sensor3 = NULL;
}

static void robot_ports(const char *path)
{
	manifest = "fake.json";
	sensor1 = "ultrasonic=sonar";
	sensor2 = "touch=bumper";
	sensor3 = "colour=camera";
	sensor4 = "gyro=imu";
	AthrillDevicePluginPath plugin = { "lego,ev3-body", path };
	AthrillDeviceTargetOps ops = target;
	ops.host_value = settings;
	AthrillDeviceRuntime *runtime;
	TEST_CHECK(try_board_with_plugin(&ops, &plugin, &runtime) == 0);
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	setup_spi();
	write_reg(GPIO + 0x10, ~(1U << 6));
	write_reg(GPIO + 0x18, 1U << 6);
	transfer(runtime, 0x1bc0);
	transfer(runtime, 0x1a40);
	TEST_CHECK(transfer(runtime, 0x1bc0) == 0x7000);
	TEST_CHECK(transfer(runtime, 0x1bc0) == 0x4e3c);
	board_tick(runtime, MS);
	TEST_CHECK(high(13));
	transfer(runtime, 0x1bc0);
	TEST_CHECK(transfer(runtime, 0x1bc0) == 0x7fd4);

	write_reg(UART1 + 0x30, 0x6001);
	write_reg(UART1 + 0x0c, 3);
	write_reg(UART1 + 8, 1);
	write_reg(UART1 + 0x20, 0x42);
	write_reg(UART1 + 0x24, 0x0f);
	board_tick(runtime, 2100 * MS);
	write_reg(UART1 + 8, 3);
	write_reg(UART1, 4);
	write_reg(UART1 + 0x20, 163);
	write_reg(UART1 + 0x24, 0);
	board_tick(runtime, 2106 * MS);
	TEST_CHECK(read_reg(UART1) == 0xc8);
	TEST_CHECK(read_reg(UART1) == 250 && read_reg(UART1) == 0);
	TEST_CHECK(read_reg(UART1) == (0xff ^ 0xc8 ^ 250));
	athrill_device_destroy(runtime);
}

int main(int argc, char **argv)
{
	if (argc == 2) {
		robot_ports(argv[1]);
		return 0;
	}
	TEST_CHECK(argc == 1);
	open_ports();
	scan();
	converter_modes();
	foreign_node();
	sensor_protocol();
	changes();
	gyro_reset();
	two_ports();
	pin_port();
	return 0;
}
