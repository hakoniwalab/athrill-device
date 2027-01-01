/*
 * The PL011 model (src/models/pl011_uart.c). Expected values are worked out
 * from Arm's Technical Reference Manual DDI 0183 and the model's description,
 * not from running it.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>
#ifndef _WIN32
#include <unistd.h>
#endif

#define BASE 0x09000000ULL
#define DR 0x000U
#define RSR 0x004U
#define FR 0x018U
#define LCR_H 0x02CU
#define CR 0x030U
#define IFLS 0x034U
#define IMSC 0x038U
#define RIS 0x03CU
#define MIS 0x040U
#define ICR 0x044U
#define FREQUENCY 1152000U	/* a bit takes 10 clocks, a character 100, the timeout 320 */

static uint64 now;
static sint32 irq_level = -1;
static char console[64];
static uint32 console_count;
static const char *rx_path;
static const char *rx_prompt;
static uint32 periph_id;
static uint32 batches;
static sint32 (*listener)(void *instance, uint8 data);
static void *listener_instance;
static std_bool on_bus;
static uint32 abi_minor = ATHRILL_DEVICE_ABI_MINOR;
static size_t ops_size = sizeof(AthrillDeviceTargetOps);
static std_bool has_console_read = TRUE;
static const char *terminal;
static uint64 stamp;
static uint32 reads;

static std_bool console_read(void *t, uint32 channel, uint64 since, uint8 *data)
{
	(void)t;
	TEST_CHECK(channel == 0U);
	reads++;
	if (stamp < since) {
		terminal = NULL;
	}
	if (terminal == NULL || *terminal == '\0') {
		return FALSE;
	}
	*data = (uint8)*terminal;
	terminal++;
	return TRUE;
}

static void send_keys(const char *text, uint64 clock)
{
	terminal = text;
	stamp = clock;
	reads = 0U;
}

static sint32 get_property(void *c, const char *name, const void **data, uint32 *size)
{
	(void)c; (void)name; (void)data; (void)size;
	return -1;
}
static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)c;
	if (index != 0U) {
		return -1;
	}
	*address = BASE;
	*size = 0x1000U;
	return 0;
}
static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	(void)c;
	if (on_bus && strcmp(name, "clock-frequency") == 0) {
		*value = FREQUENCY;
		return 0;
	}
	if ((periph_id == 0U) || (index != 0U) || (strcmp(name, "arm,primecell-periphid") != 0)) {
		return -1;
	}
	*value = periph_id;
	return 0;
}
static const AthrillDeviceNodeOps node_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
	get_property, get_u32, NULL, NULL, get_reg
};
static uint64 time_now(void *t) { (void)t; return now; }
static uint64 time_frequency_hz(void *t) { (void)t; return FREQUENCY; }
static void end_batch(void *t) { (void)t; batches++; }
static sint32 irq_set(void *t, AthrillDeviceIrqLine line, std_bool asserted)
{
	(void)t;
	TEST_CHECK(line.value == 3U);
	irq_level = asserted ? 1 : 0;
	return 0;
}
static sint32 console_write(void *t, uint32 channel, uint8 data)
{
	(void)t;
	TEST_CHECK(channel == 0U && console_count < sizeof(console));
	console[console_count++] = (char)data;
	return 0;
}
static sint32 host_value(void *t, const char *key, const char **value)
{
	(void)t;
	if (rx_path != NULL && strcmp(key, "DEVICE_CONFIG_PL011_RX_FILE") == 0) {
		*value = rx_path;
		return 0;
	}
	if (rx_prompt != NULL && strcmp(key, "DEVICE_CONFIG_PL011_RX_PROMPT") == 0) {
		*value = rx_prompt;
		return 0;
	}
	return -1;
}
static sint32 get_interrupt(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)c; (void)name; (void)index;
	line->value = 3U;
	return 0;
}
static sint32 console_listen(void *c, uint32 channel, sint32 (*receive)(void *, uint8), void *instance)
{
	(void)c;
	TEST_CHECK(channel == 0U);
	listener = receive;
	listener_instance = instance;
	return 0;
}

static sint32 bus_connect(void *c, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *ops, void *instance)
{
	(void)c;
	(void)ops;
	(void)instance;
	TEST_CHECK(kind == ATHRILL_DEVICE_BUS_SERIAL);
	return on_bus ? 1 : 0;
}

static void bus_set_state(void *c, uint32 state)
{
	(void)c;
	(void)state;
}

static const AthrillDeviceModelOps *m = &athrill_device_pl011_uart_model;
static void *dev;

static uint32 rd(uint32 offset)
{
	uint64 value = 0U;
	TEST_CHECK(m->mmio->read(dev, BASE + offset, 4U, &value) == 0);
	return (uint32)value;
}
static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(m->mmio->write(dev, BASE + offset, 4U, value) == 0);
}
static uint64 tick(uint64 clock)
{
	AthrillDeviceTickResult result;
	now = clock;
	result.next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result.can_skip = TRUE;
	TEST_CHECK(m->tick(dev, clock, &result) == 0);
	return result.next_event_interval;
}

static void *make_with(sint32 reset_result)
{
	static AthrillDeviceTargetOps target_ops;
	static AthrillDeviceNode node;
	static AthrillDeviceResourceOps resources;
	AthrillDeviceCreateArgs args;
	AthrillDeviceConnectArgs connect;
	void *instance = NULL;

	memset(&target_ops, 0, sizeof(target_ops));
	target_ops.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
	target_ops.abi_minor = abi_minor;
	target_ops.struct_size = ops_size;
	target_ops.console_read = has_console_read ? console_read : NULL;
	target_ops.time_now = time_now;
	target_ops.time_frequency_hz = time_frequency_hz;
	target_ops.end_batch = end_batch;
	target_ops.irq_set = irq_set;
	target_ops.console_write = console_write;
	target_ops.host_value = host_value;
	node.path = "/pl011@9000000";
	node.matched_compatible = "arm,pl011";
	node.ops = &node_ops;
	memset(&resources, 0, sizeof(resources));
	resources.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
	resources.abi_minor = ATHRILL_DEVICE_ABI_MINOR;
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	resources.console_listen = console_listen;
	resources.bus_connect = bus_connect;
	resources.bus_set_state = bus_set_state;
	args.target_ops = &target_ops;
	args.target = NULL;
	args.node = &node;
	connect.resources = &resources;
	connect.context = NULL;
	now = 0U;
	send_keys(NULL, 0U);
	TEST_CHECK(m->create(&args, &instance) == 0);
	TEST_CHECK(m->connect(instance, &connect) == 0);
	TEST_CHECK(m->reset(instance) == reset_result);
	return instance;
}

static void *make(void)
{
	return make_with(0);
}

static void type(const char *text)
{
	while (*text != '\0') {
		TEST_CHECK(listener(listener_instance, (uint8)*text) == 0);
		text++;
	}
}

static void test_reset_values(void)
{
	static const uint32 id[8] = { 0x11U, 0x10U, 0x34U, 0x00U, 0x0DU, 0xF0U, 0x05U, 0xB1U };
	uint64 value = 0U;
	uint32 i;

	dev = make();
	TEST_CHECK(irq_level == 0);
	TEST_CHECK(rd(FR) == 0x90U);		/* both FIFOs are empty */
	TEST_CHECK(rd(CR) == 0x300U);
	TEST_CHECK(rd(IFLS) == 0x12U);
	TEST_CHECK(rd(LCR_H) == 0U);
	TEST_CHECK(rd(IMSC) == 0U);
	TEST_CHECK(rd(RIS) == 0U);
	for (i = 0U; i < 8U; i++) {
		TEST_CHECK(rd(0xFE0U + (4U * i)) == id[i]);
	}
	/* the bits a register has */
	wr(0x020U, 0xFFFFFFFFU);
	TEST_CHECK(rd(0x020U) == 0xFFU);
	wr(0x024U, 0xFFFFFFFFU);
	TEST_CHECK(rd(0x024U) == 0xFFFFU);
	wr(0x028U, 0xFFFFFFFFU);
	TEST_CHECK(rd(0x028U) == 0x3FU);
	wr(LCR_H, 0xFFFFFFFFU);
	TEST_CHECK(rd(LCR_H) == 0xFFU);
	wr(IFLS, 0xFFFFFFFFU);
	TEST_CHECK(rd(IFLS) == 0x3FU);
	wr(IMSC, 0xFFFFFFFFU);
	TEST_CHECK(rd(IMSC) == 0x7FFU);
	wr(0x048U, 0xFFFFFFFFU);
	TEST_CHECK(rd(0x048U) == 7U);
	wr(CR, 0xFFFFFFFFU);
	TEST_CHECK(rd(CR) == 0xFF87U);
	/* bytes and halfwords, but not over the end of a register */
	TEST_CHECK(m->mmio->read(dev, BASE + CR + 1U, 1U, &value) == 0 && value == 0xFFU);
	TEST_CHECK(m->mmio->read(dev, BASE + CR, 2U, &value) == 0 && value == 0xFF87U);
	TEST_CHECK(m->mmio->read(dev, BASE + CR + 2U, 4U, &value) == -1);
	TEST_CHECK(m->mmio->write(dev, BASE + 0x1000U, 4U, 0U) == -1);
	/* a reset brings them back */
	TEST_CHECK(m->reset(dev) == 0);
	TEST_CHECK(rd(CR) == 0x300U && rd(IMSC) == 0U && rd(LCR_H) == 0U);
	m->destroy(dev);
}

static void test_transmitter(void)
{
	dev = make();
	console_count = 0U;
	wr(DR, 'x');			/* the UART is off: lost */
	TEST_CHECK(console_count == 0U && rd(RIS) == 0U);
	wr(CR, 0x201U);			/* on, but the transmitter is off */
	wr(DR, 'x');
	TEST_CHECK(console_count == 0U && rd(RIS) == 0U);
	wr(CR, 0x301U);
	batches = 0U;
	wr(DR, 'A');
	TEST_CHECK(batches == 1U);
	TEST_CHECK(console_count == 1U && console[0] == 'A');
	TEST_CHECK(rd(FR) == 0x90U);
	/* its interrupt: raw, then enabled, then cleared */
	TEST_CHECK(rd(RIS) == 0x20U && rd(MIS) == 0U && irq_level == 0);
	wr(IMSC, 0x20U);
	TEST_CHECK(rd(MIS) == 0x20U && irq_level == 1);
	wr(ICR, 0x20U);
	TEST_CHECK(rd(RIS) == 0U && irq_level == 0);
	/* enabling it alone raises nothing: it comes with a character */
	wr(IMSC, 0U);
	wr(IMSC, 0x20U);
	TEST_CHECK(irq_level == 0);
	TEST_CHECK(tick(100U) == ATHRILL_DEVICE_NO_EVENT);
	m->destroy(dev);
}

static void test_receiver(void)
{
	uint32 i;

	dev = make();
	TEST_CHECK(listener(listener_instance, 'x') == -1);	/* off */
	wr(CR, 0x101U);
	TEST_CHECK(listener(listener_instance, 'x') == -1);	/* the receiver is off */

	/* without the FIFO: one character */
	wr(CR, 0x301U);
	wr(IMSC, 0x50U);
	type("a");
	TEST_CHECK(rd(FR) == 0xC0U);
	TEST_CHECK(rd(RIS) == 0x10U && irq_level == 1);
	TEST_CHECK(rd(DR) == 'a');
	TEST_CHECK(rd(FR) == 0x90U && rd(RIS) == 0U && irq_level == 0);
	TEST_CHECK(rd(DR) == 0U);
	/* the second one is lost; the one after it says so */
	type("b");
	TEST_CHECK(listener(listener_instance, 'c') == -1);
	TEST_CHECK(rd(RIS) == 0x410U && rd(RSR) == 8U);
	TEST_CHECK(rd(DR) == 'b' && rd(RSR) == 0U);
	type("d");
	TEST_CHECK(rd(DR) == (0x800U | 'd') && rd(RSR) == 8U);
	wr(RSR, 0U);
	TEST_CHECK(rd(RSR) == 0U);
	wr(ICR, 0x400U);
	TEST_CHECK(rd(RIS) == 0U);

	/* the FIFO of 32, interrupt at a half */
	wr(LCR_H, 0x70U);
	for (i = 0U; i < 15U; i++) {
		type("e");
	}
	TEST_CHECK(rd(RIS) == 0U && rd(FR) == 0x80U);
	type("f");
	TEST_CHECK(rd(RIS) == 0x10U && irq_level == 1);
	/* cleared, it stays so until the level is reached again */
	wr(ICR, 0x10U);
	type("g");
	TEST_CHECK(rd(RIS) == 0U && irq_level == 0);
	(void)rd(DR);
	(void)rd(DR);
	type("h");
	TEST_CHECK(rd(RIS) == 0x10U);
	(void)rd(DR);
	TEST_CHECK(rd(RIS) == 0U);
	for (i = 0U; i < 17U; i++) {
		type("i");
	}
	TEST_CHECK(rd(FR) == 0xC0U);
	TEST_CHECK(listener(listener_instance, 'j') == -1);
	/* a change of FEN empties it */
	wr(LCR_H, 0x60U);
	TEST_CHECK(rd(FR) == 0x90U && (rd(RIS) & 0x50U) == 0U);
	m->destroy(dev);
}

static void test_trigger_levels(void)
{
	static const uint32 level[2][5] = { { 2U, 4U, 8U, 12U, 14U }, { 4U, 8U, 16U, 24U, 28U } };
	uint32 size;
	uint32 select;
	uint32 i;

	for (size = 0U; size < 2U; size++) {
		periph_id = (size == 0U) ? 0x00141011U : 0U;
		dev = make();
		TEST_CHECK(rd(0xFE8U) == ((size == 0U) ? 0x14U : 0x34U));
		wr(CR, 0x301U);
		for (select = 0U; select < 5U; select++) {
			wr(LCR_H, 0x60U);
			wr(LCR_H, 0x70U);
			wr(IFLS, select << 3U);
			for (i = 1U; i < level[size][select]; i++) {
				type("a");
			}
			TEST_CHECK(rd(RIS) == 0U);
			type("a");
			TEST_CHECK(rd(RIS) == 0x10U);
		}
		m->destroy(dev);
	}
	periph_id = 0U;
}

static void test_timeout(void)
{
	dev = make();
	wr(CR, 0x301U);
	wr(LCR_H, 0x70U);
	wr(IMSC, 0x50U);
	now = 1000U;
	type("a");
	TEST_CHECK(tick(1000U) == 320U);
	now = 1100U;
	type("b");			/* the time starts again */
	TEST_CHECK(tick(1320U) == 100U && irq_level == 0);
	TEST_CHECK(tick(1419U) == 1U && irq_level == 0);
	TEST_CHECK(tick(1420U) == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(rd(RIS) == 0x40U && irq_level == 1);
	TEST_CHECK(rd(DR) == 'a' && irq_level == 1);
	TEST_CHECK(rd(DR) == 'b' && irq_level == 0 && rd(RIS) == 0U);
	/* read before the time: no interrupt */
	type("c");
	TEST_CHECK(rd(DR) == 'c');
	TEST_CHECK(tick(2000U) == ATHRILL_DEVICE_NO_EVENT && rd(RIS) == 0U);
	/* cleared with a character left: it does not come again */
	type("d");
	TEST_CHECK(tick(2320U) == ATHRILL_DEVICE_NO_EVENT && rd(RIS) == 0x40U);
	wr(ICR, 0x40U);
	TEST_CHECK(tick(5000U) == ATHRILL_DEVICE_NO_EVENT && rd(RIS) == 0U);
	m->destroy(dev);
}

static void test_terminal(void)
{
	static const char burst[] = "0123456789abcdefghijklmnopqrstuvw";
	uint32 i;

	dev = make();
	send_keys("x", 9U);
	TEST_CHECK(tick(10U) == ATHRILL_DEVICE_NO_EVENT && reads == 0U);
	wr(CR, 0x301U);
	TEST_CHECK(tick(11U) == ATHRILL_DEVICE_NO_EVENT && rd(FR) == 0x90U);
	send_keys("a", 10U);
	TEST_CHECK(tick(12U) == 320U && rd(DR) == 'a');
	TEST_CHECK(tick(112U) == ATHRILL_DEVICE_NO_EVENT);
	wr(LCR_H, 0x70U);
	send_keys("bc", 120U);
	TEST_CHECK(tick(120U) == 100U && reads == 1U);
	wr(CR, 0x101U);
	TEST_CHECK(tick(220U) == 220U && reads == 1U);
	wr(CR, 0x301U);
	TEST_CHECK(tick(221U) == 100U && rd(DR) == 'b' && rd(DR) == 'c');
	TEST_CHECK(tick(321U) == ATHRILL_DEVICE_NO_EVENT);
	send_keys("de", 400U);
	TEST_CHECK(tick(400U) == 100U);
	TEST_CHECK(tick(499U) == 1U && reads == 1U);
	TEST_CHECK(tick(500U) == 100U && rd(DR) == 'd' && rd(DR) == 'e');
	TEST_CHECK(tick(600U) == ATHRILL_DEVICE_NO_EVENT);
	send_keys(burst, 700U);
	for (i = 0U; i < 32U; i++) {
		(void)tick(700U + i * 100U);
	}
	TEST_CHECK(rd(FR) == 0xC0U && reads == 32U);
	TEST_CHECK(tick(3900U) == 220U && reads == 32U);
	TEST_CHECK(rd(DR) == '0');
	TEST_CHECK(tick(3901U) == 320U && reads == 33U);
	for (i = 1U; i < 33U; i++) {
		TEST_CHECK(rd(DR) == (uint8)burst[i]);
	}
	TEST_CHECK(rd(RIS) == 0U);
	TEST_CHECK(m->reset(dev) == 0);
	send_keys("z", 3901U);
	now = 4000U;
	wr(CR, 0x301U);
	TEST_CHECK(tick(4001U) == ATHRILL_DEVICE_NO_EVENT && rd(FR) == 0x90U);
	m->destroy(dev);
}

static void test_without_terminal(void)
{
	for (uint32 i = 0U; i < 4U; i++) {
		on_bus = (i == 0U);
		has_console_read = (i != 3U);
		abi_minor = (i == 1U) ? 24U : ATHRILL_DEVICE_ABI_MINOR;
		ops_size = (i == 2U) ? offsetof(AthrillDeviceTargetOps, console_read) : sizeof(AthrillDeviceTargetOps);
		listener = NULL;
		dev = make();
		TEST_CHECK((listener == NULL) == on_bus);
		wr(CR, 0x301U);
		send_keys("x", 0U);
		TEST_CHECK(tick(100U) == ATHRILL_DEVICE_NO_EVENT && reads == 0U);
		m->destroy(dev);
	}
	has_console_read = TRUE;
}

static void test_file(const char *path)
{
	FILE *file = fopen(path, "wb");

	TEST_CHECK(file != NULL);
	fputs("ab\nc", file);
	fclose(file);
	rx_path = path;

	/* from the time the receiver is on, a character each 100 clocks */
	dev = make();
	TEST_CHECK(tick(5000U) == ATHRILL_DEVICE_NO_EVENT);
	wr(CR, 0x301U);
	TEST_CHECK(tick(5001U) == 320U);	/* the FIFO is off, so there is no room: only the timeout */
	TEST_CHECK(rd(DR) == 'a');
	TEST_CHECK(tick(5050U) == 51U && (rd(FR) & 0x10U) != 0U);
	TEST_CHECK(tick(5101U) == 320U && rd(DR) == 'b');
	TEST_CHECK(tick(5201U) == 320U && rd(DR) == '\n');
	TEST_CHECK(tick(5301U) == 320U && rd(DR) == 'c');
	TEST_CHECK(tick(5401U) == ATHRILL_DEVICE_NO_EVENT && (rd(FR) & 0x10U) != 0U);
	/* a reset starts the file again */
	TEST_CHECK(m->reset(dev) == 0);
	wr(CR, 0x301U);
	(void)tick(6000U);
	TEST_CHECK(rd(DR) == 'a');
	m->destroy(dev);

	/* a line for each prompt */
	rx_prompt = "$%20";
	dev = make();
	console_count = 0U;
	wr(CR, 0x301U);
	wr(LCR_H, 0x70U);
	TEST_CHECK(tick(100U) == ATHRILL_DEVICE_NO_EVENT);
	wr(DR, '$');
	wr(DR, '$');
	TEST_CHECK(tick(200U) == ATHRILL_DEVICE_NO_EVENT);
	wr(DR, ' ');
	TEST_CHECK(tick(250U) == 50U);
	TEST_CHECK(tick(300U) == 100U);
	now = 350U;				/* the prompt within a line changes nothing */
	wr(DR, '$');
	wr(DR, ' ');
	TEST_CHECK(tick(350U) == 50U);
	TEST_CHECK(tick(400U) == 100U);
	TEST_CHECK(tick(500U) == 320U);		/* the line is complete */
	TEST_CHECK(rd(DR) == 'a' && rd(DR) == 'b' && rd(DR) == '\n' && (rd(FR) & 0x10U) != 0U);
	TEST_CHECK(tick(9000U) == ATHRILL_DEVICE_NO_EVENT && (rd(FR) & 0x10U) != 0U);
	wr(DR, '$');
	wr(DR, ' ');
	(void)tick(9100U);
	TEST_CHECK(rd(DR) == 'c');
	(void)tick(9200U);			/* the end of the file */
	wr(DR, '$');
	wr(DR, ' ');
	TEST_CHECK(tick(9300U) == ATHRILL_DEVICE_NO_EVENT && (rd(FR) & 0x10U) != 0U);
	m->destroy(dev);

	dev = make();
	wr(CR, 0x301U);
	wr(LCR_H, 0x70U);
	send_keys("x", 0U);
	TEST_CHECK(tick(100U) == 100U && rd(DR) == 'x');
	wr(DR, '$');
	wr(DR, ' ');
	send_keys("y", 150U);
	TEST_CHECK(tick(200U) == 100U && reads == 0U);
	TEST_CHECK(tick(300U) == 100U && reads == 0U);
	TEST_CHECK(tick(400U) == 100U && reads == 1U);
	TEST_CHECK(rd(DR) == 'a' && rd(DR) == 'b' && rd(DR) == '\n' && rd(DR) == 0U);
	TEST_CHECK(tick(500U) == 100U && rd(DR) == 'y');
	wr(DR, '$');
	wr(DR, ' ');
	send_keys("z", 550U);
	TEST_CHECK(tick(600U) == 100U && reads == 0U && rd(DR) == 'c');
	TEST_CHECK(tick(700U) == 100U && rd(DR) == 'z');
	m->destroy(dev);

	/* what cannot be used ends the start */
	rx_prompt = "";
	m->destroy(make_with(-1));
	rx_prompt = "%2";
	m->destroy(make_with(-1));
	rx_prompt = "%zz";
	m->destroy(make_with(-1));
	rx_prompt = "0123456789012345678901234567890123456789012345678901234567890123%41";
	m->destroy(make_with(-1));
	rx_prompt = NULL;
	remove(path);
	m->destroy(make_with(-1));
	rx_path = NULL;
}

int main(void)
{
	char path[] = TEST_TMP_DIR "/athrill-pl011-uart-XXXXXX";
	int file = mkstemp(path);

	TEST_CHECK(file >= 0);
	TEST_CHECK(close(file) == 0);	/* Windows does not remove an open file */
	test_reset_values();
	test_transmitter();
	test_receiver();
	test_trigger_levels();
	test_timeout();
	test_terminal();
	test_without_terminal();
	test_file(path);
	return 0;
}
