/* Register sequences with a 300 MHz target and a 24 MHz peripheral clock.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"
#include "uart_flow.h"

#include <string.h>

#define BASE 0x01c20000U

static const AthrillDeviceModelOps *model;
static void *device;
static uint64 clock_now;
static unsigned resets, requests, pulses[10], interrupts, irq_count;
static std_bool console, child, dma, combined;
static unsigned tx_dma, rx_dma, sent, published, last_pin;
static uint8 bytes[32];
static std_bool levels[144], last_level;
static AthrillDeviceGpioEdge edges[144];
static void *pins[144];
static UartFlow *flow;
static sint32 (*receiver)(void *, uint8);
static void *receiver_context;

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)context;
	(void)data;
	(void)size;
	return (console && !strcmp(name, "athrill,console")) || (dma && !strcmp(name, "dmas")) ? 0 : -1;
}

static sint32 number(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (!strcmp(name, "athrill,pull-up") && index == 0) {
		*value = 143;
		return 0;
	}
	if (!strcmp(name, "athrill,enabled-modules") && index == 0) {
		*value = 4;
		return 0;
	}
	return -1;
}

static sint32 string(void *context, const char *name, uint32 index, const char **value)
{
	(void)context;
	if (combined && !strcmp(name, "interrupt-names") && !index) {
		*value = "combined";
		return 0;
	}
	return -1;
}

static sint32 window(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	TEST_CHECK(index == 0);
	*address = BASE;
	*size = 0x1000;
	return 0;
}

static sint32 frequency(void *context, uint32 index, uint64 *hz)
{
	(void)context;
	TEST_CHECK(index == 0);
	*hz = 24000000;
	return 0;
}

static uint64 time_now(void *target)
{
	(void)target;
	return clock_now;
}

static uint64 time_frequency(void *target)
{
	(void)target;
	return 300000000;
}

static void reset_target(void *target, uint32 reason)
{
	(void)target;
	TEST_CHECK(reason == 0);
	resets++;
}

static void request_tick(void *context)
{
	(void)context;
	requests++;
}

static sint32 get_irq(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *irq)
{
	(void)context;
	TEST_CHECK(!name);
	if (index >= irq_count) {
		return -1;
	}
	irq->value = index;
	return 0;
}

static sint32 irq_set(void *target, AthrillDeviceIrqLine line, std_bool active)
{
	(void)target;
	TEST_CHECK(line.value < irq_count);
	unsigned bit = 1U << line.value;
	if (active && !(interrupts & bit)) {
		pulses[line.value]++;
	}
	interrupts = active ? interrupts | bit : interrupts & ~bit;
	return 0;
}

static sint32 dma_request(void *context, const char *name, std_bool active)
{
	(void)context;
	TEST_CHECK(dma);
	if (active) {
		if (!strcmp(name, "tx")) {
			tx_dma++;
		} else {
			TEST_CHECK(!strcmp(name, "rx"));
			rx_dma++;
		}
	}
	return 0;
}

static sint32 send_byte(void *context, uint8 value)
{
	(void)context;
	TEST_CHECK(sent < sizeof(bytes));
	bytes[sent++] = value;
	return 0;
}

static sint32 console_write(void *context, uint32 channel, uint8 value)
{
	TEST_CHECK(console && channel == 0);
	return send_byte(context, value);
}

static void bind(void *context, UartFlow *link)
{
	(void)context;
	flow = link;
}

static sint32 get_child(void *context, uint32 index, const AthrillDeviceUartPeripheralOps **ops, void **instance)
{
	static const UartFlowOps port = {
		{ ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(port), send_byte }, bind, NULL
	};
	if (!child || index) {
		return -1;
	}
	*ops = &port.uart;
	*instance = context;
	return 0;
}

static sint32 listen(void *context, sint32 (*callback)(void *, uint8), void *instance)
{
	(void)context;
	receiver = callback;
	receiver_context = instance;
	return 0;
}

static sint32 console_listen(void *context, uint32 channel, sint32 (*callback)(void *, uint8), void *instance)
{
	TEST_CHECK(console && channel == 0);
	return listen(context, callback, instance);
}

static sint32 resolve(void *context, const AthrillDeviceSpecifier *spec, AthrillDeviceGpioLine *line)
{
	(void)context;
	TEST_CHECK(spec->cell_count == 2 && spec->cells[0] < 144);
	line->value = spec->cells[0];
	return 0;
}

static sint32 subscribe(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge callback, void *instance)
{
	(void)context;
	edges[line.value] = callback;
	pins[line.value] = instance;
	return 0;
}

static sint32 drive(void *context, AthrillDeviceGpioLine line, std_bool high)
{
	(void)context;
	levels[line.value] = high;
	edges[line.value](pins[line.value], high);
	return 0;
}

static sint32 read_level(void *context, AthrillDeviceGpioLine line, std_bool *high)
{
	(void)context;
	*high = levels[line.value];
	return 0;
}

static sint32 publish(void *context, const AthrillDeviceGpioLine *lines, uint32 count, uint32 values)
{
	(void)context;
	for (unsigned i = 0; i < count; i++) {
		last_pin = lines[i].value;
		last_level = (values >> i) & 1U;
		published++;
	}
	return 0;
}

static const AthrillDeviceNodeOps node_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(node_ops),
	.get_property = property, .get_u32 = number, .get_string = string, .get_reg = window
};
static const AthrillDeviceTargetOps target_ops = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target_ops),
	.time_now = time_now, .time_frequency_hz = time_frequency, .irq_set = irq_set,
	.request_system_reset = reset_target, .console_write = console_write
};
static const AthrillDeviceResourceOps resources = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources),
	.get_fixed_clock = frequency, .get_interrupt = get_irq, .request_tick = request_tick,
	.get_uart_peripheral = get_child, .uart_listen = listen, .console_listen = console_listen,
	.dma_request = dma_request, .gpio_resolve = resolve, .gpio_subscribe = subscribe,
	.gpio_read = read_level, .gpio_drive = drive, .publish_gpio_outputs = publish
};

static void open_model(const AthrillDeviceModelOps *ops, const char *compatible, unsigned count)
{
	static AthrillDeviceNode node;
	node = (AthrillDeviceNode){ .matched_compatible = compatible, .ops = &node_ops };
	AthrillDeviceCreateArgs create = { &target_ops, NULL, &node };
	AthrillDeviceConnectArgs connect = { &resources, &node };
	clock_now = requests = resets = sent = tx_dma = rx_dma = interrupts = published = 0;
	memset(pulses, 0, sizeof(pulses));
	flow = NULL;
	receiver = NULL;
	irq_count = count;
	model = ops;
	TEST_CHECK(model->create(&create, &device) == 0);
	if (model->connect) {
		TEST_CHECK(model->connect(device, &connect) == 0);
	}
	TEST_CHECK(model->reset(device) == 0);
}

static void close_model(void)
{
	model->destroy(device);
}

static void write_reg(unsigned offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(device, BASE + offset, 4, value) == 0);
}

static uint32 read_reg(unsigned offset)
{
	uint64 value;
	TEST_CHECK(model->mmio->read(device, BASE + offset, 4, &value) == 0);
	return (uint32)value;
}

static uint64 tick(uint64 clock)
{
	clock_now = clock;
	AthrillDeviceTickResult result = { .can_skip = TRUE, .next_event_interval = ATHRILL_DEVICE_NO_EVENT };
	TEST_CHECK(model->tick(device, clock, &result) == 0);
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}

static uint64 timer_clock(uint64 ticks)
{
	return (ticks * 25 + 1) / 2;
}

static void periods(void)
{
	open_model(&athrill_device_am1808_timer_model, "ti,da830-timer", 2);
	write_reg(0x24, 0x17);
	write_reg(0x18, 6);
	write_reg(0x44, 1);
	write_reg(0x20, 0x80);
	TEST_CHECK(requests && tick(0) == 75);
	for (unsigned i = 0; i < 1000; i++) {
		uint64 when = timer_clock(7 * i + 6);
		TEST_CHECK(tick(when - 1) == 1 && read_reg(0x10) == 5 && !interrupts);
		TEST_CHECK(tick(when) == timer_clock(7 * i + 13) - when);
		TEST_CHECK(read_reg(0x10) == 6 && read_reg(0x44) == 3 && interrupts == 1);
		write_reg(0x44, 3);
		TEST_CHECK(!interrupts && read_reg(0x44) == 1);
	}
	TEST_CHECK(pulses[0] == 1000 && !pulses[1]);
	close_model();
}

static void timer_modes(void)
{
	open_model(&athrill_device_am1808_timer_model, "ti,da830-timer", 2);
	write_reg(0x24, 0x17);
	write_reg(0x18, 20);
	write_reg(0x20, 0x40);
	TEST_CHECK(tick(50) == 200 && read_reg(0x10) == 4);
	write_reg(0x18, 8);
	TEST_CHECK(tick(50) == 50);
	write_reg(0x20, 0);
	TEST_CHECK(tick(150) == ATHRILL_DEVICE_NO_EVENT && read_reg(0x10) == 4);
	write_reg(0x20, 0x40);
	TEST_CHECK(tick(150) == 50);
	TEST_CHECK(tick(200) == ATHRILL_DEVICE_NO_EVENT && read_reg(0x10) == 8);
	TEST_CHECK(read_reg(0x44) == 2 && !interrupts);
	write_reg(0x44, 1);
	TEST_CHECK(interrupts == 1);
	write_reg(0x44, 3);
	write_reg(0x24, 0x316);
	write_reg(0x1c, 2);
	write_reg(0x44, 0x10000);
	write_reg(0x20, 0x400000);
	TEST_CHECK(tick(250) == 50 && read_reg(0x14) == 1 && !read_reg(0x10));
	TEST_CHECK(tick(300) == ATHRILL_DEVICE_NO_EVENT && interrupts == 2);
	write_reg(0x44, 0x30000);
	write_reg(0x24, 0x15);
	write_reg(0x10, 0xfffffffe);
	write_reg(0x18, 1);
	write_reg(0x20, 0x80);
	TEST_CHECK(tick(300) == 38 && tick(325) == 13 && read_reg(0x10) == 0);
	TEST_CHECK(tick(338) == 25 && read_reg(0x10) == 1);
	write_reg(0x20, 0);
	write_reg(0x10, 0);
	write_reg(0x18, 3);
	write_reg(0x34, 5);
	write_reg(0x20, 0xc0);
	TEST_CHECK(tick(375) == 13 && read_reg(0x18) == 3);
	TEST_CHECK(tick(388) == 62 && read_reg(0x18) == 5 && !read_reg(0x10));
	close_model();
}

static void timer_wide(void)
{
	open_model(&athrill_device_am1808_timer_model, "ti,da830-timer", 2);
	write_reg(0x24, 3);
	write_reg(0x10, 0xfffffffe);
	write_reg(0x18, 1);
	write_reg(0x1c, 1);
	write_reg(0x20, 0x40);
	TEST_CHECK(tick(0) == 38 && tick(25) == 13);
	TEST_CHECK(read_reg(0x14) == 1 && read_reg(0x10) == 0);
	TEST_CHECK(tick(38) == ATHRILL_DEVICE_NO_EVENT && pulses[0] == 1);
	write_reg(0x24, 0xc);
	write_reg(0x24, 0xf);
	write_reg(0x1c, 2);
	write_reg(0x18, 3);
	write_reg(0x20, 0x80);
	TEST_CHECK(tick(38) == 112 && tick(100) == 50);
	TEST_CHECK(read_reg(0x14) == 2 && read_reg(0x10) == 1);
	TEST_CHECK(tick(150) == 150 && pulses[0] == 2 && pulses[1] == 0);
	write_reg(0x24, 8);
	write_reg(0x24, 11);
	write_reg(0x1c, 0);
	write_reg(0x18, 8);
	write_reg(0x28, 0xa5c64000);
	write_reg(0x28, 0xda7e4000);
	TEST_CHECK(tick(200) == 50);
	write_reg(0x28, 0xa5c64000);
	write_reg(0x28, 0xda7e4000);
	TEST_CHECK(tick(250) == 50 && resets == 0);
	TEST_CHECK(tick(300) == ATHRILL_DEVICE_NO_EVENT && resets == 1 && read_reg(0x28) == 0x8000);
	close_model();
}

static void timer_compare(void)
{
	combined = TRUE;
	open_model(&athrill_device_am1808_timer_model, "ti,da830-timer", 9);
	write_reg(0x24, 0x17);
	write_reg(0x18, 20);
	write_reg(0x1c, 4);
	write_reg(0x44, 0x10001);
	for (unsigned i = 0; i < 8; i++) {
		write_reg(0x60 + 4 * i, i + 1);
	}
	write_reg(0x20, 0x800080);
	for (unsigned i = 0; i < 8; i++) {
		tick(timer_clock(i + 1));
		TEST_CHECK(pulses[i + 1] == 1 && read_reg(0x10) == i + 1);
	}
	TEST_CHECK(interrupts == 1 && read_reg(0x44) == 0x30001);
	tick(250);
	write_reg(0x44, 0x30001);
	TEST_CHECK(interrupts == 1);
	write_reg(0x44, 0x10003);
	TEST_CHECK(!interrupts);
	close_model();
	combined = FALSE;
}

static void uart(void)
{
	child = dma = TRUE;
	open_model(&athrill_device_am1808_uart_model, "ti,da830-uart", 1);
	TEST_CHECK(flow && receiver && read_reg(0x28) == 0x11020002 && read_reg(0x14) == 0x60);
	write_reg(0xc, 0x83);
	write_reg(0, 2);
	write_reg(4, 0);
	TEST_CHECK(read_reg(0x20) == 2 && flow->baud == 750000);
	write_reg(0xc, 3);
	write_reg(8, 0x49);
	write_reg(0x30, 0x6001);
	TEST_CHECK(tx_dma == 1 && flow->rts);
	write_reg(4, 7);
	TEST_CHECK(interrupts && read_reg(8) == 0xc2 && !interrupts);
	write_reg(0, 'a');
	TEST_CHECK(read_reg(0x14) == 0x20 && read_reg(8) == 0xc2);
	write_reg(0, 'b');
	TEST_CHECK(!read_reg(0x14) && tick(0) == 4000);
	TEST_CHECK(tick(3999) == 1 && sent == 0);
	TEST_CHECK(tick(4000) == 4000 && sent == 1 && bytes[0] == 'a' && tx_dma == 3);
	TEST_CHECK(read_reg(0x14) == 0x20 && read_reg(8) == 0xc2);
	TEST_CHECK(tick(8000) == ATHRILL_DEVICE_NO_EVENT && read_reg(0x14) == 0x60);
	write_reg(0x34, 1);
	TEST_CHECK(flow->baud == 24000000 / 26);
	write_reg(0, 'c');
	TEST_CHECK(tick(8000) == 3250);
	tick(11250);
	TEST_CHECK(sent == 3 && bytes[2] == 'c');
	TEST_CHECK(receiver(receiver_context, 7) == 0);
	TEST_CHECK(tick(11250) == 14300 && read_reg(8) == 0xc2);
	TEST_CHECK(tick(25549) == 1 && !interrupts);
	tick(25550);
	TEST_CHECK(read_reg(8) == 0xcc && rx_dma == 1);
	TEST_CHECK(read_reg(0) == 7 && !interrupts);
	write_reg(0x10, 0x22);
	for (unsigned i = 0; i < 16; i++) {
		TEST_CHECK(receiver(receiver_context, i) == 0);
		TEST_CHECK(flow->rts == (i < 3));
	}
	TEST_CHECK(rx_dma == 2 && read_reg(8) == 0xc4);
	TEST_CHECK(receiver(receiver_context, 42) == -1 && read_reg(8) == 0xc6);
	TEST_CHECK(read_reg(0x14) == 0x63 && read_reg(8) == 0xc4);
	for (unsigned i = 0; i < 16; i++) {
		TEST_CHECK(read_reg(0) == i && flow->rts == (i == 15));
	}
	write_reg(0, 44);
	TEST_CHECK(tick(25550) == ATHRILL_DEVICE_NO_EVENT);
	flow->set_cts(flow->controller, TRUE);
	TEST_CHECK(tick(25550) == 3250);
	write_reg(8, 0x4d);
	tick(28800);
	TEST_CHECK(bytes[3] == 44 && sent == 4);
	write_reg(0x10, 0x10);
	write_reg(0, 55);
	tick(32050);
	TEST_CHECK(read_reg(0) == 55 && sent == 4);
	write_reg(0x30, 0);
	TEST_CHECK(receiver(receiver_context, 1) == -1 && read_reg(0x14) == 0x60);
	close_model();
	child = dma = FALSE;

	console = TRUE;
	open_model(&athrill_device_am1808_uart_model, "ti,da830-uart", 1);
	write_reg(0xc, 3);
	write_reg(0x30, 0x6000);
	write_reg(0, 'X');
	TEST_CHECK(sent == 1 && bytes[0] == 'X' && receiver);
	close_model();
	console = FALSE;
	open_model(&athrill_device_am1808_uart_model, "ti,da830-uart", 1);
	write_reg(0xc, 3);
	write_reg(0x30, 0x6000);
	write_reg(0, 'X');
	TEST_CHECK(!receiver && !sent);
	close_model();
}

static void uart_fifo(void)
{
	child = TRUE;
	open_model(&athrill_device_am1808_uart_model, "ti,da830-uart", 1);
	write_reg(0x20, 1);
	write_reg(0xc, 3);
	write_reg(0x30, 0x6000);
	write_reg(4, 3);
	write_reg(8, 0xc1);
	for (unsigned i = 0; i < 18; i++) {
		write_reg(0, i);
	}
	TEST_CHECK(!read_reg(0x14) && read_reg(8) == 0xc1);
	for (unsigned i = 0; i < 16; i++) {
		TEST_CHECK(tick(2000 * (i + 1)) == 2000 && bytes[i] == i && sent == i + 1);
	}
	TEST_CHECK(read_reg(0x14) == 0x20 && read_reg(8) == 0xc2);
	TEST_CHECK(tick(34000) == ATHRILL_DEVICE_NO_EVENT && sent == 17 && bytes[16] == 16);
	TEST_CHECK(read_reg(0x14) == 0x60);
	for (unsigned i = 0; i < 14; i++) {
		TEST_CHECK(receiver(receiver_context, i) == 0);
		TEST_CHECK(interrupts == (i == 13));
	}
	TEST_CHECK(read_reg(8) == 0xc4 && read_reg(0) == 0 && !interrupts);
	write_reg(8, 0x83);
	for (unsigned i = 0; i < 8; i++) {
		TEST_CHECK(receiver(receiver_context, i) == 0);
		TEST_CHECK(interrupts == (i == 7));
	}
	write_reg(8, 0x03);
	TEST_CHECK(!interrupts && receiver(receiver_context, 42) == 0 && interrupts);
	write_reg(8, 0);
	TEST_CHECK(!interrupts && read_reg(8) == 1);
	TEST_CHECK(receiver(receiver_context, 42) == 0 && read_reg(8) == 4);
	TEST_CHECK(read_reg(0) == 42 && !interrupts);
	TEST_CHECK(model->reset(device) == 0 && read_reg(0x20) == 1);
	close_model();
	child = FALSE;
}

static void gpio(void)
{
	open_model(&athrill_device_am1808_gpio_model, "ti,dm6441-gpio", 9);
	TEST_CHECK(read_reg(0x10) == UINT32_MAX && read_reg(0xb0) == 0xffff);
	TEST_CHECK(read_reg(0xc0) == 0x8000 && read_reg(0x20) == 0);
	write_reg(0x18, 2);
	TEST_CHECK(!published && read_reg(0x14) == 2);
	write_reg(0x10, ~2U);
	TEST_CHECK(published == 1 && last_pin == 1 && last_level && read_reg(0x20) == 2);
	write_reg(0x1c, 2);
	TEST_CHECK(!last_level && !read_reg(0x20));
	write_reg(0x14, 2);
	TEST_CHECK(last_level && read_reg(0x20) == 2);
	write_reg(0x24, 0x10001);
	write_reg(0x2c, 0x10000);
	drive(NULL, (AthrillDeviceGpioLine){16}, TRUE);
	TEST_CHECK(read_reg(0x34) == 0x10000 && !interrupts);
	write_reg(8, 3);
	TEST_CHECK(interrupts == 2);
	drive(NULL, (AthrillDeviceGpioLine){0}, TRUE);
	TEST_CHECK(interrupts == 3);
	write_reg(0x34, 0x10000);
	TEST_CHECK(interrupts == 1);
	drive(NULL, (AthrillDeviceGpioLine){16}, FALSE);
	TEST_CHECK(interrupts == 3);
	write_reg(0x28, 0x10001);
	write_reg(0x30, 0x10000);
	write_reg(0x34, UINT32_MAX);
	drive(NULL, (AthrillDeviceGpioLine){16}, TRUE);
	drive(NULL, (AthrillDeviceGpioLine){16}, FALSE);
	TEST_CHECK(!interrupts && !read_reg(0x34));
	write_reg(0xcc, 0x8000);
	write_reg(8, 0x100);
	drive(NULL, (AthrillDeviceGpioLine){143}, FALSE);
	TEST_CHECK(interrupts == 0x100 && read_reg(0xd4) == 0x8000);
	TEST_CHECK(model->reset(device) == 0 && !interrupts && read_reg(0x20) == 1);
	close_model();
}

static void control(void)
{
	const AthrillDeviceModelOps *ops = &athrill_device_am1808_control_model;
	open_model(ops, "ti,da850-psc0", 0);
	TEST_CHECK((read_reg(0x818) & 63) == 3 && (read_reg(0x810) & 63) == 3);
	TEST_CHECK((read_reg(0x824) & 63) == 0);
	write_reg(0xa24, 3);
	TEST_CHECK((read_reg(0x824) & 63) == 0);
	write_reg(0x120, 1);
	TEST_CHECK(read_reg(0x128) == 0 && (read_reg(0x824) & 0x143f) == 0x1403);
	write_reg(0xa24, 2);
	write_reg(0x120, 1);
	TEST_CHECK((read_reg(0x824) & 0x143f) == 0x402);
	close_model();
	open_model(ops, "ti,da850-psc1", 0);
	TEST_CHECK((read_reg(0x830) & 63) == 0 && (read_reg(0x87c) & 63) == 3);
	write_reg(0xa30, 3);
	write_reg(0x120, 1);
	TEST_CHECK((read_reg(0x830) & 63) == 3);
	close_model();
	open_model(ops, "ti,da850-pll0", 0);
	write_reg(0x110, 24);
	write_reg(0x168, 0x8001);
	TEST_CHECK(read_reg(0x110) == 24 && read_reg(0x144) == 32);
	write_reg(0x138, 1);
	TEST_CHECK(read_reg(0x13c) == 4 && !read_reg(0x144) && read_reg(0x150) == 127);
	write_reg(0x148, 1);
	TEST_CHECK(read_reg(0x14c) == 1);
	close_model();
	open_model(ops, "ti,da850-pll1", 0);
	write_reg(0x118, 0x8000);
	write_reg(0x138, 1);
	TEST_CHECK(read_reg(0x150) == 1 && read_reg(0x13c) == 4);
	close_model();
	open_model(ops, "ti,da850-syscfg0", 0);
	write_reg(0x120, 1);
	write_reg(0x3c, 0x95a4f1e0);
	write_reg(0x38, 0x83e70b13);
	write_reg(0x120, 2);
	TEST_CHECK(!read_reg(0x120));
	write_reg(0x3c, 0x95a4f1e0);
	TEST_CHECK(read_reg(0x38) == 0x83e70b13 && read_reg(0x3c) == 0x95a4f1e0);
	write_reg(0x120, 3);
	write_reg(0x16c, 4);
	write_reg(0x180, 5);
	write_reg(0x18, 0);
	write_reg(0x20, 1);
	write_reg(0x24, 0);
	TEST_CHECK(read_reg(0x120) == 3 && read_reg(0x16c) == 4 && read_reg(0x180) == 5);
	TEST_CHECK(read_reg(0x18) == 0x1b7d102f && !read_reg(0x20) && read_reg(0x24) == 4);
	write_reg(0x184, 0x400);
	TEST_CHECK(read_reg(0x184) == 0x400);
	write_reg(0x184, 0);
	TEST_CHECK(read_reg(0x184) == 0x20000);
	write_reg(0x38, 0);
	write_reg(0x120, 0);
	TEST_CHECK(read_reg(0x120) == 3);
	write_reg(0x38, 0x83e70b13);
	write_reg(0x3c, 0x95a4f1e0);
	write_reg(0x3c, 1);
	write_reg(0x120, 0);
	TEST_CHECK(read_reg(0x120) == 3);
	close_model();
	open_model(ops, "ti,da850-syscfg1", 0);
	write_reg(0, 0x2000);
	TEST_CHECK(read_reg(0) == 0xa000);
	write_reg(0xc, 17);
	TEST_CHECK(read_reg(0xc) == 17);
	close_model();
}

int main(void)
{
	periods();
	timer_modes();
	timer_wide();
	timer_compare();
	uart();
	uart_fifo();
	gpio();
	control();
	return 0;
}
