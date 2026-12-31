/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "test_check.h"

#include <string.h>

enum { DR = 0, FR = 0x18, IBRD = 0x24, LCR_H = 0x2c, CR = 0x30, IFLS = 0x34,
	IMSC = 0x38, RIS = 0x3c, MIS = 0x40, ICR = 0x44 };
enum { CTS = 2, RX = 0x10, TX = 0x20, RT = 0x40, OE = 0x400 };
enum { CONSOLE, CHIP, BUS };

static const AthrillDeviceModelOps *const model = &athrill_device_pl011_uart_model;
static void *dev;
static uint32 id;
static uint64 region;
static unsigned port;
static std_bool irq;
static sint32 (*input)(void *, uint8);
static AthrillDeviceUartFlow *flow;
static AthrillDeviceBusSerial settings;
static unsigned frames;

static sint32 get_reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	(void)context;
	*base = 0U;
	*size = region;
	return index == 0U ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	if (index == 0U && strcmp(name, "clock-frequency") == 0) {
		*value = 1843200U;
		return 0;
	}
	if (index == 0U && id && strcmp(name, "arm,primecell-periphid") == 0) {
		*value = id;
		return 0;
	}
	return -1;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)context;
	*data = NULL;
	*size = 0U;
	return port == CHIP && strcmp(name, "athrill,private-uart") == 0 ? 0 : -1;
}

static uint64 time_now(void *target)
{
	(void)target;
	return 0U;
}

static uint64 frequency(void *target)
{
	(void)target;
	return 1152000U;
}

static void notify(void *context)
{
	(void)context;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	line->value = 1U;
	return index == 0U ? 0 : -1;
}

static sint32 irq_set(void *target, AthrillDeviceIrqLine line, std_bool asserted)
{
	(void)target;
	TEST_CHECK(line.value == 1U);
	irq = asserted;
	return 0;
}

static sint32 console_write(void *target, uint32 channel, uint8 data)
{
	(void)target;
	(void)channel;
	(void)data;
	return 0;
}

static sint32 listen(void *context, sint32 (*receive)(void *, uint8), void *instance)
{
	(void)context;
	TEST_CHECK(instance == dev);
	input = receive;
	return 0;
}

static sint32 console_listen(void *context, uint32 channel, sint32 (*receive)(void *, uint8), void *instance)
{
	TEST_CHECK(channel == 0U);
	return listen(context, receive, instance);
}

static void bind_chip(void *child, AthrillDeviceUartFlow *link)
{
	(void)child;
	flow = link;
}

static sint32 get_chip(void *context, uint32 index, const AthrillDeviceUartPeripheralOps **ops, void **child)
{
	static const AthrillDeviceUartFlowOps chip = {
		.uart = { ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(chip), NULL },
		.bind = bind_chip
	};

	(void)context;
	*ops = &chip.uart;
	*child = &flow;
	return index == 0U && port == CHIP ? 0 : -1;
}

static sint32 bus_connect(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *ops, void *instance)
{
	(void)context;
	(void)ops;
	(void)instance;
	TEST_CHECK(kind == ATHRILL_DEVICE_BUS_SERIAL);
	return port == BUS;
}

static void bus_state(void *context, uint32 state)
{
	(void)context;
	(void)state;
}

static uint64 bus_submit(void *context, uint64 from, uint64 clocks, const AthrillDeviceBusFrame *frame)
{
	(void)context;
	(void)from;
	(void)clocks;
	TEST_CHECK(frame->size == 1U && frame->data[0] == 0x15U);
	settings = frame->as.serial;
	return ++frames;
}

static sint32 create(uint64 size)
{
	static const AthrillDeviceNodeOps node_ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(node_ops), .get_reg = get_reg, .get_u32 = get_u32, .get_property = get_property
	};
	static const AthrillDeviceNode node = { .path = "uart", .ops = &node_ops };
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(target), .time_now = time_now, .time_frequency_hz = frequency,
		.irq_set = irq_set, .console_write = console_write, .end_batch = notify
	};
	AthrillDeviceCreateArgs args = { .node = &node, .target_ops = &target };

	region = size;
	dev = NULL;
	return model->create(&args, &dev);
}

static void make(unsigned connection, uint32 periph_id)
{
	static const AthrillDeviceResourceOps resources = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .console_listen = console_listen,
		.get_uart_peripheral = get_chip, .uart_listen = listen, .request_tick = notify,
		.bus_connect = bus_connect, .bus_set_state = bus_state, .bus_submit = bus_submit
	};
	AthrillDeviceConnectArgs args = { .resources = &resources };

	port = connection;
	id = periph_id;
	input = NULL;
	flow = NULL;
	frames = 0U;
	TEST_CHECK(create(0x1000U) == 0);
	TEST_CHECK(model->connect(dev, &args) == 0);
	TEST_CHECK(model->reset(dev) == 0);
}

static uint64 rd(uint32 offset)
{
	uint64 value = 0U;

	TEST_CHECK(model->mmio->read(dev, offset, 4U, &value) == 0);
	return value;
}

static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(dev, offset, 4U, value) == 0);
}

static void identification(void)
{
	static const uint32 words[][8] = {
		{ 0x11, 0x10, 0x34, 0x00, 0x0d, 0xf0, 0x05, 0xb1 },
		{ 0x98, 0xba, 0xdc, 0xfe, 0x0d, 0xf0, 0x05, 0xb1 }
	};

	TEST_CHECK(create(0x200U) == 0);
	model->destroy(dev);
	TEST_CHECK(create(0x1ffU) == -1);
	for (unsigned i = 0U; i < 2U; i++) {
		make(CONSOLE, i ? 0xfedcba98U : 0U);
		for (unsigned j = 0U; j < 8U; j++) {
			TEST_CHECK(rd(0xfe0U + 4U * j) == words[i][j]);
		}
		model->destroy(dev);
	}
}

static void receiver(void)
{
	static const unsigned eighths[] = { 1, 2, 4, 6, 7, 7, 7, 7 };

	for (unsigned rev = 0U; rev < 16U; rev++) {
		unsigned depth = rev < 3U ? 16U : 32U;

		make(CONSOLE, 0xfe0cba98U | (rev << 20U));
		TEST_CHECK(input != NULL);
		for (unsigned select = 0U; select < 8U; select++) {
			unsigned level = depth * eighths[select] / 8U;

			TEST_CHECK(model->reset(dev) == 0);
			wr(CR, 0x301U);
			wr(LCR_H, 0x70U);
			wr(IFLS, select << 3U);
			wr(IMSC, RX);
			for (unsigned n = 1U; n <= depth; n++) {
				TEST_CHECK(input(dev, 'a') == 0);
				TEST_CHECK(irq == (n >= level));
				TEST_CHECK(rd(RIS) == (n >= level ? RX : 0U));
				TEST_CHECK((rd(FR) & 0x40U) == (n == depth ? 0x40U : 0U));
			}
			TEST_CHECK(input(dev, 'b') == -1);
		}
		model->destroy(dev);
	}
}

static void check_ris(uint32 expected)
{
	TEST_CHECK(rd(RIS) == expected && rd(MIS) == expected && irq);
	wr(RIS, 0U);
	TEST_CHECK(rd(RIS) == expected && rd(MIS) == expected && irq);
	wr(RIS, UINT32_MAX);
	TEST_CHECK(rd(RIS) == expected && rd(MIS) == expected && irq);
	wr(ICR, expected);
	TEST_CHECK(rd(RIS) == 0U && !irq);
}

static void raw_interrupts(void)
{
	AthrillDeviceTickResult tick = {0};

	make(CHIP, 0U);
	TEST_CHECK(flow != NULL && input != NULL);
	wr(CR, 0x301U);
	wr(IMSC, CTS | RX | RT | OE);
	flow->set_cts(flow->controller, TRUE);
	check_ris(CTS);
	wr(IMSC, CTS | RX | TX | RT | OE);
	check_ris(TX);
	TEST_CHECK(input(dev, 'a') == 0);
	check_ris(RX);
	TEST_CHECK(model->tick(dev, 320U, &tick) == 0);
	check_ris(RT);
	TEST_CHECK(input(dev, 'b') == -1);
	check_ris(OE);
	model->destroy(dev);
}

static void bus_characters(void)
{
	static const uint8 parity[] = { 0, 1, 0, 2 };	/* PEN and EPS, in that order */

	make(BUS, 0U);
	wr(IBRD, 1U);
	wr(CR, 0x301U);
	for (unsigned width = 0U; width < 4U; width++) {
		for (unsigned p = 0U; p < 4U; p++) {
			for (unsigned stop = 0U; stop < 2U; stop++) {
				unsigned before = frames;

				wr(LCR_H, (width << 5U) | (stop << 3U) | (p << 1U));
				wr(DR, 0x15U);
				TEST_CHECK(frames == before + 1U);
				TEST_CHECK(settings.baud == 115200U && settings.data_bits == 5U + width);
				TEST_CHECK(settings.parity == parity[p] && settings.stop_half_bits == 2U + 2U * stop);
			}
		}
	}
	model->destroy(dev);
}

int main(void)
{
	identification();
	receiver();
	raw_interrupts();
	bus_characters();
	return 0;
}
