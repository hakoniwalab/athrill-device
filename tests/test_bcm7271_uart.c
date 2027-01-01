/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "uart_flow.h"
#include "test_check.h"

#include <string.h>

enum { BASE = 0x1000, DATA = 0, IER = 4, IIR = 8, FCR = 8, LCR = 12, MCR = 16, LSR = 20, MSR = 24, SCR = 28 };

static const AthrillDeviceModelOps *const bt = &athrill_device_bcm_bt_model;

typedef struct {
	const AthrillDeviceModelOps *model;
	AthrillDeviceNode node;
	void *uart, *chip;
	uint32 number;
	std_bool fixed, irq;
	uint64 clock;
	UartFlow *flow;
	sint32 (*input)(void *, uint8);
	void *receiver;
	AthrillDeviceGpioEdge shutdown;
	uint8 sent[32];
	unsigned count;
} Link;

static uint64 now(void *context)
{
	return ((Link *)context)->clock;
}

static uint64 frequency(void *context)
{
	(void)context;
	return 96000000U;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	TEST_CHECK(line.value == 1U);
	((Link *)context)->irq = level;
	return 0;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	TEST_CHECK(!name && !index);
	line->value = 1U;
	return 0;
}

static sint32 get_reg(void *context, uint32 index, uint64 *base, uint64 *size)
{
	Link *link = context;
	*base = BASE;
	*size = link->model == &athrill_device_am1808_uart_model ? 0x1000U : 0x20U;
	return index ? -1 : 0;
}

static sint32 get_u32(void *context, const char *key, uint32 index, uint32 *value)
{
	Link *link = context;
	TEST_CHECK(!index);
	if (!strcmp(key, "clock-frequency") && !link->fixed) {
		*value = frequency(context);
		return 0;
	}
	if (!strcmp(key, "athrill,chip") && link->number) {
		*value = link->number;
		return 0;
	}
	return -1;
}

static sint32 get_property(void *context, const char *key, const void **data, uint32 *size)
{
	(void)context;
	(void)key;
	(void)data;
	(void)size;
	return -1;
}

static sint32 fixed_clock(void *context, uint32 index, uint64 *hz)
{
	TEST_CHECK(!index && ((Link *)context)->fixed);
	*hz = frequency(context);
	return 0;
}

static void wake(void *context)
{
	(void)context;
}

static void bind(void *instance, UartFlow *flow)
{
	((Link *)instance)->flow = flow;
}

static sint32 sent(void *instance, uint8 data)
{
	Link *link = instance;
	TEST_CHECK(link->count < sizeof(link->sent));
	link->sent[link->count++] = data;
	return 0;
}

static sint32 get_peer(void *context, uint32 index, const AthrillDeviceUartPeripheralOps **ops, void **instance)
{
	static const UartFlowOps peer = {
		{ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(peer), sent}, bind, NULL
	};
	Link *link = context;
	if (index != 0) {
		return -1;
	}
	*ops = link->chip ? bt->uart : &peer.uart;
	*instance = link->chip ? link->chip : link;
	return 0;
}

static sint32 listen(void *context, sint32 (*input)(void *, uint8), void *receiver)
{
	Link *link = context;
	link->input = input;
	link->receiver = receiver;
	return 0;
}

static sint32 send_byte(void *context, uint8 data)
{
	Link *link = context;
	return link->input(link->receiver, data);
}

static sint32 get_gpio(void *context, const char *key, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)context;
	TEST_CHECK(!strcmp(key, "shutdown-gpios") && !index);
	line->value = 1U;
	return 0;
}

static sint32 watch(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *instance)
{
	Link *link = context;
	TEST_CHECK(line.value == 1U && instance == link->chip);
	link->shutdown = edge;
	return 0;
}

static AthrillDeviceCreateArgs create_args(Link *link)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = now, .time_frequency_hz = frequency, .irq_set = irq_set
	};
	static const AthrillDeviceNodeOps node_ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(node_ops),
		.get_reg = get_reg, .get_u32 = get_u32, .get_property = get_property
	};
	link->node = (AthrillDeviceNode){.ops = &node_ops, .context = link};
	return (AthrillDeviceCreateArgs){&target, link, &link->node};
}

static void open_link(Link *link)
{
	static const AthrillDeviceResourceOps resources = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources),
		.get_interrupt = get_interrupt, .get_fixed_clock = fixed_clock, .get_uart_peripheral = get_peer,
		.uart_listen = listen, .uart_send = send_byte, .get_gpio = get_gpio, .watch_gpio = watch,
		.request_tick = wake
	};
	AthrillDeviceCreateArgs create = create_args(link);
	AthrillDeviceConnectArgs connect = {&resources, link};
	if (!link->model) {
		link->model = &athrill_device_bcm7271_uart_model;
	}
	if (link->number) {
		TEST_CHECK(bt->create(&create, &link->chip) == 0);
	}
	TEST_CHECK(link->model->create(&create, &link->uart) == 0);
	TEST_CHECK(link->model->connect(link->uart, &connect) == 0);
	if (link->chip) {
		TEST_CHECK(bt->connect(link->chip, &connect) == 0);
	}
	TEST_CHECK(link->model->reset(link->uart) == 0);
	if (link->chip) {
		TEST_CHECK(bt->reset(link->chip) == 0);
	}
}

static void close_link(Link *link)
{
	if (link->chip) {
		bt->destroy(link->chip);
	}
	link->model->destroy(link->uart);
}

static uint64 read_size(Link *link, unsigned offset, unsigned size)
{
	uint64 value;
	TEST_CHECK(link->model->mmio->read(link->uart, BASE + offset, size, &value) == 0);
	return value;
}

static uint64 read_reg(Link *link, unsigned offset)
{
	return read_size(link, offset, 4U);
}

static void write_reg(Link *link, unsigned offset, uint32 value)
{
	TEST_CHECK(link->model->mmio->write(link->uart, BASE + offset, 4U, value) == 0);
}

static void format(Link *link, unsigned divisor)
{
	write_reg(link, LCR, 0x83U);
	write_reg(link, DATA, divisor);
	write_reg(link, IER, divisor >> 8U);
	write_reg(link, LCR, 3U);
}

static uint64 tick(Link *link, unsigned clocks)
{
	AthrillDeviceTickResult result = {0};
	link->clock += clocks;
	TEST_CHECK(link->model->tick(link->uart, link->clock, &result) == 0);
	if (link->chip) {
		TEST_CHECK(bt->tick(link->chip, link->clock, &result) == 0);
	}
	return result.next_event_interval;
}

static void registers(void)
{
	Link link = {0};
	open_link(&link);
	TEST_CHECK(read_reg(&link, LSR) == 0x60U && read_reg(&link, IIR) == 1U);
	TEST_CHECK(link.flow->rts && !link.irq);
	for (unsigned size = 1U; size <= 4U; size *= 2U) {
		TEST_CHECK(link.model->mmio->write(link.uart, BASE + SCR, size, 0xffffff5aU) == 0);
		TEST_CHECK(read_size(&link, SCR, size) == 0x5aU);
	}
	TEST_CHECK(read_size(&link, SCR + 1U, 1U) == 0U && read_size(&link, SCR + 2U, 2U) == 0U);
	TEST_CHECK(link.model->mmio->write(link.uart, BASE + SCR + 1U, 1U, 0xffU) == 0);
	TEST_CHECK(read_reg(&link, SCR) == 0x5aU);
	TEST_CHECK(link.model->mmio->write(link.uart, BASE + 0x20U, 1U, 0U) < 0);
	TEST_CHECK(link.model->mmio->write(link.uart, BASE + 3U, 2U, 0U) < 0);
	TEST_CHECK(link.model->mmio->write(link.uart, BASE, 3U, 0U) < 0);
	write_reg(&link, LCR, 0x83U);
	write_reg(&link, IER, 0x12U);
	write_reg(&link, DATA, 0x34U);
	TEST_CHECK(read_reg(&link, DATA) == 0x34U && read_reg(&link, IER) == 0x12U);
	write_reg(&link, LCR, 3U);
	write_reg(&link, IER, 2U);
	TEST_CHECK(link.irq && read_reg(&link, IIR) == 2U && !link.irq);
	write_reg(&link, MCR, 0x1fU);
	TEST_CHECK(read_reg(&link, MCR) == 0x1fU && read_reg(&link, MSR) == 0xfbU);
	close_link(&link);
}

static void capacity(unsigned depth)
{
	Link link = {0};
	if (depth == 16U) {
		link.model = &athrill_device_am1808_uart_model;
	}
	open_link(&link);
	if (depth == 16U) {
		write_reg(&link, 0x30U, 0x6001U);
	}
	format(&link, 2U);
	write_reg(&link, FCR, 1U);
	write_reg(&link, MCR, 0x20U);
	for (unsigned i = 1U; i <= depth; i++) {
		TEST_CHECK(send_byte(&link, i) == 0);
		write_reg(&link, DATA, i);
	}
	TEST_CHECK(send_byte(&link, depth + 1U) < 0);
	write_reg(&link, DATA, depth + 1U);
	TEST_CHECK(read_reg(&link, LSR) == 3U);
	link.flow->set_cts(link.flow->controller, TRUE);
	for (unsigned i = 1U; i <= depth; i++) {
		TEST_CHECK(read_reg(&link, DATA) == i);
		tick(&link, 320U);
		TEST_CHECK(link.count == i && link.sent[i - 1U] == i);
	}
	tick(&link, 320U);
	TEST_CHECK(link.count == depth && read_reg(&link, LSR) == 0x60U);
	close_link(&link);
}

static void triggers(void)
{
	static const unsigned levels[] = {1U, 8U, 16U, 30U};
	Link link = {.fixed = TRUE};
	open_link(&link);
	format(&link, 2U);
	write_reg(&link, IER, 1U);
	write_reg(&link, MCR, 0x22U);
	for (unsigned i = 0U; i < 4U; i++) {
		write_reg(&link, FCR, 7U | (i << 6U));
		for (unsigned n = 1U; n <= levels[i]; n++) {
			TEST_CHECK(link.flow->rts && !link.irq);
			TEST_CHECK(send_byte(&link, n) == 0);
		}
		TEST_CHECK(!link.flow->rts && link.irq && read_reg(&link, IIR) == 0xc4U);
		for (unsigned n = 1U; n <= levels[i]; n++) {
			TEST_CHECK(read_reg(&link, DATA) == n && !link.irq);
			TEST_CHECK(link.flow->rts == (i == 3U || n == levels[i]));
		}
	}
	TEST_CHECK(send_byte(&link, 42U) == 0);
	TEST_CHECK(tick(&link, 1407U) == 1U && !link.irq);
	tick(&link, 1U);
	TEST_CHECK(link.irq && read_reg(&link, IIR) == 0xccU);
	TEST_CHECK(read_reg(&link, DATA) == 42U && !link.irq);
	close_link(&link);
}

static void transmit(void)
{
	Link link = {0};
	open_link(&link);
	format(&link, 2U);
	TEST_CHECK(link.flow->baud == 3000000U);
	write_reg(&link, MCR, 0x22U);
	write_reg(&link, FCR, 1U);
	write_reg(&link, DATA, 'A');
	write_reg(&link, DATA, 'B');
	tick(&link, 320U);
	TEST_CHECK(!link.count);
	link.flow->set_cts(link.flow->controller, TRUE);
	TEST_CHECK(tick(&link, 319U) == 1U && !link.count);
	link.flow->set_cts(link.flow->controller, FALSE);
	tick(&link, 1U);
	tick(&link, 320U);
	TEST_CHECK(link.count == 1U && link.sent[0] == 'A');
	link.flow->set_cts(link.flow->controller, TRUE);
	tick(&link, 320U);
	TEST_CHECK(link.count == 2U && link.sent[1] == 'B');
	close_link(&link);
}

static void command(Link *link, uint16 opcode, const uint8 *reply, unsigned size)
{
	const uint8 bytes[] = {1U, opcode & 0xffU, opcode >> 8U, 0U};
	const uint8 header[] = {4U, 14U, size + 4U, 1U, bytes[1], bytes[2], 0U};
	for (unsigned i = 0U; i < sizeof(bytes); i++) {
		write_reg(link, DATA, bytes[i]);
	}
	for (unsigned i = 0U; i < sizeof(bytes); i++) {
		tick(link, 8320U);
	}
	TEST_CHECK(!(read_reg(link, MSR) & 0x10U));
	for (unsigned i = 0U; i < sizeof(header) + size; i++) {
		/* Reading the previous byte raised RTS and woke the chip. */
		tick(link, 0U);
		tick(link, 8334U);
		TEST_CHECK(read_reg(link, LSR) & 1U);
		TEST_CHECK(read_reg(link, DATA) == (i < sizeof(header) ? header[i] : reply[i - sizeof(header)]));
	}
	TEST_CHECK(read_reg(link, MSR) & 0x10U);
}

static void bluetooth(uint32 number, const uint8 *version, uint8 vendor, uint8 features)
{
	Link link = {.number = number};
	open_link(&link);
	format(&link, 52U);
	write_reg(&link, FCR, 1U);
	write_reg(&link, MCR, 0x22U);
	link.shutdown(link.chip, TRUE);
	tick(&link, 96000U);
	command(&link, 0x0c03U, NULL, 0U);
	command(&link, 0x1001U, version, 8U);
	command(&link, 0xfc79U, (uint8[6]){vendor}, 6U);
	command(&link, 0xfc6eU, (uint8[8]){features}, 8U);
	close_link(&link);
}

int main(void)
{
	Link unsupported = {.number = 43456U};
	AthrillDeviceCreateArgs create = create_args(&unsupported);
	TEST_CHECK(bt->create(&create, &unsupported.chip) < 0 && !unsupported.chip);
	registers();
	capacity(32U);
	capacity(16U);
	triggers();
	transmit();
	bluetooth(43430U, (uint8[]){6U, 0U, 0x10U, 6U, 15U, 0U, 9U, 0x22U}, 0x42U, 0U);
	bluetooth(43455U, (uint8[]){7U, 0U, 0U, 7U, 15U, 0U, 0x19U, 0x61U}, 0x6bU, 0x2fU);
	return 0;
}
