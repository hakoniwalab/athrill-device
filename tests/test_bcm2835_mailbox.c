/*
 * The mailbox to the Raspberry Pi's firmware (src/models/bcm2835_mailbox.c).
 * Expected values are worked out from Raspberry Pi's description of the property
 * interface and the model's own, not from running it.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define BASE 0x3F00B880ULL
#define READ 0x00U
#define PEEK 0x10U
#define STATUS 0x18U
#define CONFIG 0x1CU
#define WRITE 0x20U
#define STATUS1 0x38U
#define EMPTY 0x40000000U
#define FULL 0x80000000U
#define OK 0x80000000U
#define BAD 0x80000001U
#define MESSAGE 0x1000U
#define LETTER (0xC0000000U | MESSAGE | 8U)	/* as the GPU sees the memory */

static const AthrillDeviceModelOps *m = &athrill_device_bcm2835_mailbox_model;
static void *dev;
static uint32 memory[0x2000];		/* 32 KB from 0 */
static std_bool irq;
static const uint32 clocks[] = { 3U, 1000U, 600U, 1000U, 4U, 400U, 250U, 400U,
	1U, 50000000U, 0U, 50000000U, 2U, 48000000U, 0U, 48000000U };
static uint32 clock_cells = 8U;
static uint32 framebuffer_base;
static uint32 screen_width;
static const char *vnc_port;
static std_bool screen_input;

static sint32 host_value(void *target, const char *key, const char **value)
{
	(void)target;
	if ((vnc_port == NULL) || (strcmp(key, "DEVICE_CONFIG_SCREEN_VNC_PORT") != 0)) {
		return -1;
	}
	*value = vnc_port;
	return 0;
}

static sint32 memory_read(void *t, uint64 address, void *data, uint32 size)
{
	(void)t;
	if ((address + size) > sizeof(memory)) {
		return -1;
	}
	memcpy(data, (uint8 *)memory + address, size);
	return 0;
}
static sint32 memory_write(void *t, uint64 address, const void *data, uint32 size)
{
	(void)t;
	if ((address + size) > sizeof(memory)) {
		return -1;
	}
	memcpy((uint8 *)memory + address, data, size);
	return 0;
}
static sint32 irq_set(void *t, AthrillDeviceIrqLine line, std_bool asserted)
{
	(void)t;
	TEST_CHECK(line.value == 1U && irq != asserted);
	irq = asserted;
	return 0;
}
static sint32 get_interrupt(void *c, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)c; (void)name; (void)index;
	line->value = 1U;
	return 0;
}
static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	(void)c; (void)index;
	*address = BASE;
	*size = 0x40U;
	return 0;
}
static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	(void)c;
	if ((strcmp(name, "athrill,clock-rates") == 0) && (index < clock_cells)) {
		*value = clocks[index];
		return 0;
	}
	if (strcmp(name, "athrill,board-revision") == 0) {
		*value = 0x902120U;
		return 0;
	}
	if ((strcmp(name, "athrill,arm-memory") == 0) && (index < 2U)) {
		*value = (index == 0U) ? 0U : 0x1C000000U;
		return 0;
	}
	if ((framebuffer_base != 0U) && (strcmp(name, "athrill,framebuffer-memory") == 0) && (index < 2U)) {
		*value = (index == 0U) ? framebuffer_base : 0x400000U;
		return 0;
	}
	if ((screen_width != 0U) && (strcmp(name, "athrill,framebuffer-size") == 0) && (index < 2U)) {
		*value = (index == 0U) ? screen_width : 6U;
		return 0;
	}
	return -1;
}
static sint32 get_property(void *c, const char *name, const void **data, uint32 *size)
{
	static const uint32 phandle = 1U;

	(void)c;
	if (screen_input && (strcmp(name, "athrill,screen-input") == 0)) {
		*data = &phandle;
		*size = sizeof(phandle);
		return 0;
	}
	return -1;
}
static AthrillDeviceNodeOps node_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
	NULL, NULL, NULL, NULL, get_reg
};

static uint32 rd(uint32 offset)
{
	uint64 value = 0xDEADU;
	TEST_CHECK(m->mmio->read(dev, BASE + offset, 4U, &value) == 0);
	return (uint32)value;
}
static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(m->mmio->write(dev, BASE + offset, 4U, value) == 0);
}

/* A message with one tag that has room for `room` words; the answer is in `out`. */
static uint32 ask(uint32 tag, uint32 room, const uint32 *in, uint32 *out)
{
	uint32 *p = &memory[MESSAGE / 4U];

	p[0] = 4U * (room + 6U);
	p[1] = 0U;
	p[2] = tag;
	p[3] = 4U * room;
	p[4] = 0U;
	memcpy(&p[5], in, 4U * room);
	p[5U + room] = 0U;
	p[6U + room] = 0x5AU;			/* behind the message */
	wr(WRITE, LETTER);
	TEST_CHECK(rd(READ) == LETTER);
	TEST_CHECK(p[1] == OK && p[2] == tag && p[5U + room] == 0U && p[6U + room] == 0x5AU);
	memcpy(out, &p[5], 4U * room);
	return p[4];
}
static uint32 ask2(uint32 tag, uint32 a, uint32 b)
{
	uint32 v[2] = { a, b };
	TEST_CHECK(ask(tag, 2U, v, v) == (OK | 8U));
	return v[1];
}

static void test_letters(void)
{
	uint32 i;

	TEST_CHECK(rd(STATUS) == EMPTY && rd(STATUS1) == EMPTY && rd(READ) == 0U);
	memory[0x400] = 12U;			/* no tag */
	memory[0x401] = 0U;
	memory[0x402] = 0U;
	wr(WRITE, LETTER);
	TEST_CHECK(!irq && rd(STATUS) == 1U && memory[0x401] == OK);
	wr(CONFIG, 0xFFFFFFFFU);
	TEST_CHECK(irq && rd(CONFIG) == 1U);
	TEST_CHECK(rd(PEEK) == LETTER && rd(STATUS) == 1U);
	TEST_CHECK(rd(READ) == LETTER && !irq && rd(STATUS) == EMPTY);
	for (i = 0U; i < 8U; i++) {
		TEST_CHECK(rd(STATUS1) == EMPTY);
		wr(WRITE, LETTER);
	}
	TEST_CHECK(rd(STATUS1) == FULL && (rd(STATUS) & FULL) != 0U);
	for (i = 0U; i < 8U; i++) {
		TEST_CHECK(irq && rd(READ) == LETTER);
	}
	TEST_CHECK(!irq);
	wr(WRITE, 3U);				/* nobody on another channel */
	TEST_CHECK(rd(STATUS) == EMPTY);
}

static void test_wrong_messages(void)
{
	memory[0x400] = 4U * 6U;
	memory[0x402] = 0x00010002U;
	memory[0x403] = 8U;			/* longer than the message */
	wr(WRITE, LETTER);
	TEST_CHECK(rd(READ) == LETTER && memory[0x401] == BAD);
	memory[0x400] = 0x100000U;		/* larger than all messages */
	wr(WRITE, LETTER);
	TEST_CHECK(rd(READ) == LETTER && memory[0x401] == BAD);
	wr(WRITE, 0x3FFFFFF0U | 8U);		/* not in the memory */
	TEST_CHECK(rd(READ) == (0x3FFFFFF0U | 8U));
}

static void test_board(void)
{
	uint32 v[5] = { 9U, 9U, 9U, 9U, 9U };

	TEST_CHECK(ask(0x00010002U, 1U, v, v) == (OK | 4U) && v[0] == 0x902120U);
	TEST_CHECK(ask(0x00010003U, 2U, v, v) == (OK | 6U) && v[0] == 2U && v[1] == 0x100U);	/* 02:00:00:00:00:01 */
	TEST_CHECK(ask(0x00010005U, 2U, v, v) == (OK | 8U) && v[0] == 0U && v[1] == 0x1C000000U);
	TEST_CHECK(ask(0x00010006U, 2U, v, v) == (OK | 8U) && v[0] == 0x1C000000U && v[1] == 0U);
	/* the size of the whole answer, even when there is no room for it */
	v[4] = 7U;
	TEST_CHECK(ask(0x00010007U, 3U, v, v) == (OK | 16U) && v[0] == 0U && v[1] == 3U && v[2] == 0U && v[4] == 7U);
	v[0] = 5U;
	v[1] = 6U;
	TEST_CHECK(ask(0x00040013U, 1U, v, v) == (OK | 4U) && v[0] == 0U);
	TEST_CHECK(ask(0x00040003U, 2U, v, v) == 0U && v[0] == 0U && v[1] == 6U);
	TEST_CHECK(ask(0x00040001U, 2U, v, v) == 0U);
}

static void test_clocks_and_power(void)
{
	uint32 v[6] = { 0U };

	TEST_CHECK(ask2(0x00030002U, 3U, 0U) == 1000U && ask2(0x00030004U, 4U, 0U) == 400U && ask2(0x00030007U, 4U, 0U) == 250U);
	TEST_CHECK(ask2(0x00038002U, 3U, 700U) == 700U && ask2(0x00030002U, 3U, 0U) == 700U);
	TEST_CHECK(ask2(0x00038002U, 3U, 5U) == 600U && ask2(0x00038002U, 3U, 5000U) == 1000U);
	TEST_CHECK(ask2(0x00030002U, 9U, 1U) == 0U && ask2(0x00030001U, 9U, 0U) == 2U && ask2(0x00030001U, 3U, 0U) == 1U);
	TEST_CHECK(ask2(0x00030030U, 6U, 9U) == 0U && ask2(0x00038030U, 6U, 1U) == 1U && ask2(0x00030030U, 6U, 9U) == 1U);
	TEST_CHECK(ask2(0x00020001U, 6U, 9U) == 0U && ask2(0x00028001U, 6U, 3U) == 1U && ask2(0x00028001U, 6U, 2U) == 0U);
	TEST_CHECK(ask2(0x00030006U, 0U, 0U) == 45000U);
	/* the GPIO expander: a level, and a configuration with its level */
	TEST_CHECK(ask2(0x00038041U, 130U, 1U) == 1U && ask2(0x00030041U, 130U, 9U) == 1U && ask2(0x00030041U, 131U, 9U) == 0U);
	v[0] = 131U; v[1] = 1U; v[2] = 0U; v[3] = 1U; v[4] = 1U; v[5] = 1U;
	TEST_CHECK((ask(0x00038043U, 6U, v, v) & OK) != 0U && v[0] == 0U);
	TEST_CHECK(ask2(0x00030041U, 131U, 9U) == 1U);
	v[0] = 131U; v[1] = 9U; v[2] = 9U; v[3] = 9U; v[4] = 9U;
	TEST_CHECK(ask(0x00030043U, 5U, v, v) == (OK | 20U) && v[0] == 0U && v[1] == 1U && v[2] == 0U && v[3] == 1U && v[4] == 1U);
	v[0] = 5U; v[1] = 9U;
	(void)ask(0x00030041U, 2U, v, v);
	TEST_CHECK(v[0] == 5U);			/* no such pin */
}

static void command(const char *name, uint32 result, const char *expected)
{
	uint32 v[40] = { 0U };

	strcpy((char *)&v[1], name);
	TEST_CHECK(ask(0x00030080U, 40U, v, v) == (OK | sizeof(v)));
	TEST_CHECK(v[0] == result && strcmp((char *)&v[1], expected) == 0);
}

static void test_commands(void)
{
	uint32 *p = &memory[MESSAGE / 4U];
	char *text = (char *)&p[6];

	command("measure_temp", 0U, "temp=45.0'C");
	command("measure_clock arm", 0U, "frequency(48)=1000");
	command("measure_clock core", 0U, "frequency(1)=400");
	command("measure_clock uart", 0U, "frequency(22)=0");
	command("measure_clock emmc", 0U, "frequency(47)=0");
	command("measure_clock h264", 0U, "frequency(28)=0");
	command("measure_clock isp", 0U, "frequency(42)=0");
	command("measure_clock v3d", 0U, "frequency(43)=0");
	command("measure_clock pwm", 0U, "frequency(25)=0");
	command("measure_clock pixel", 0U, "frequency(29)=0");
	command("measure_clock vec", 0U, "frequency(10)=0");
	command("measure_clock hdmi", 0U, "frequency(9)=0");
	command("measure_clock dpi", 0U, "frequency(4)=0");
	TEST_CHECK(ask2(0x00038002U, 3U, 700U) == 700U);
	command("measure_clock arm", 0U, "frequency(48)=700");
	command("measure_volts", 0U, "volt=1.2000V");
	command("measure_volts core", 0U, "volt=1.2000V");
	command("measure_volts sdram_c", 0U, "volt=1.2000V");
	command("measure_volts sdram_i", 0U, "volt=1.2000V");
	command("measure_volts sdram_p", 0U, "volt=1.2000V");
	command("get_throttled", 0U, "throttled=0x0");
	command("get_mem arm", 0U, "arm=448M");
	command("get_mem gpu", 0U, "gpu=64M");
	command("version", 0U, "Athrill Raspberry Pi firmware model");
	command("commands", 0U, "commands=\"measure_temp, measure_clock, measure_volts, get_throttled, get_mem, version, commands\"");
	command("unknown", 1U, "error=1 error_msg=\"Command not registered\"");
	command("measure_clock unknown", 1U, "error=1 error_msg=\"Command not registered\"");

	/* Eight bytes for the string and one for its terminator. */
	p[0] = 40U;
	p[1] = 0U;
	p[2] = 0x00030080U;
	p[3] = 13U;
	p[4] = 0U;
	p[5] = 9U;
	memset(text, '!', 12U);
	strcpy(text, "version");
	p[9] = 0U;
	wr(WRITE, LETTER);
	TEST_CHECK(rd(READ) == LETTER && p[1] == OK && p[4] == (OK | 13U) && p[5] == 0U);
	TEST_CHECK(strcmp(text, "Athrill ") == 0 && text[9] == '!' && text[11] == '!');
	memset(text, 'x', 9U);
	wr(WRITE, LETTER);
	TEST_CHECK(rd(READ) == LETTER && p[5] == 1U && strcmp(text, "error=1 ") == 0 && text[9] == '!');
}

/* vcgencmd's message: since May 2026 it has room for 4 KiB of text. */
static void test_long_messages(void)
{
	static uint32 v[2042];
	uint32 *p = &memory[MESSAGE / 4U];

	strcpy((char *)&v[1], "measure_temp");
	TEST_CHECK(ask(0x00030080U, 1025U, v, v) == (OK | 4100U) && p[0] == 4124U);
	TEST_CHECK(v[0] == 0U && strcmp((char *)&v[1], "temp=45.0'C") == 0);
	/* the longest that is taken, and one word more */
	strcpy((char *)&v[1], "version");
	TEST_CHECK(ask(0x00030080U, 2042U, v, v) == (OK | 8168U) && p[0] == 8192U);
	TEST_CHECK(v[0] == 0U && strcmp((char *)&v[1], "Athrill Raspberry Pi firmware model") == 0);
	p[0] = 8196U;
	p[1] = 0U;
	wr(WRITE, LETTER);
	TEST_CHECK(rd(READ) == LETTER && p[1] == BAD);
}

static uint32 ask1(uint32 tag, uint32 value)
{
	TEST_CHECK(ask(tag, 1U, &value, &value) == (OK | 4U));
	return value;
}

static void test_allocation(void)
{
	/* Allocate before the SETs and read the pitch before them too.
	 * The virtual screen has 10 pixels of 3 bytes, padded to 32 per row. */
	uint32 request[] = {
		0U, 0U,
		0x00040001U, 8U, 4U, 4096U, 0U,
		0x00040008U, 4U, 0U, 0U,
		0x00048003U, 8U, 8U, 8U, 6U,
		0x00048004U, 8U, 8U, 10U, 12U,
		0x00048005U, 4U, 4U, 24U,
		0x00048009U, 8U, 8U, 2U, 6U,
		0U
	};
	uint32 *p = &memory[MESSAGE / 4U];
	uint32 settings[10] = { 0U };
	const uint32 expected[] = { 0U, 8U, 6U, 24U, 32U, 10U, 12U, 2U, 6U, 0xDC000000U };

	request[0] = sizeof(request);
	memcpy(p, request, sizeof(request));
	wr(WRITE, LETTER);
	TEST_CHECK(rd(READ) == LETTER && p[1] == OK);
	TEST_CHECK(p[4] == (OK | 8U) && p[5] == 0xDC000000U && p[6] == 384U);
	TEST_CHECK(p[9] == (OK | 4U) && p[10] == 32U);
	TEST_CHECK(ask(0x00040014U, 10U, settings, settings) == (OK | 40U));
	TEST_CHECK(memcmp(settings, expected, sizeof(expected)) == 0);
	TEST_CHECK(ask1(0x00048005U, 16U) == 24U);	/* needs another allocation */
	TEST_CHECK(ask2(0x00048009U, 0U, 7U) == 6U);
	TEST_CHECK(ask2(0x00048009U, 0U, 2U) == 2U);
	TEST_CHECK(ask2(0x00044009U, 1U, 5U) == 5U);
	TEST_CHECK(ask2(0x00040009U, 0U, 0U) == 2U);
	TEST_CHECK(ask2(0x00040001U, 3U, 0U) == 384U);
	TEST_CHECK(ask2(0x00048004U, 0xFFFFFFFFU, 0xFFFFFFFFU) == 12U);
	TEST_CHECK(ask(0x00048001U, 0U, settings, settings) == OK);
	TEST_CHECK(ask(0x00040014U, 10U, settings, settings) == (OK | 40U) && settings[9] == 0U);
	TEST_CHECK(ask1(0x00048005U, 16U) == 16U);
	TEST_CHECK(ask2(0x00040001U, 16U, 0U) == 240U);

	settings[0] = 0xD8500000U;		/* the Arm's own memory */
	settings[1] = 240U;
	TEST_CHECK(ask(0x00040001U, 2U, settings, settings) == (OK | 8U));
	TEST_CHECK(settings[0] == 0xD8500000U && settings[1] == 240U);
	TEST_CHECK(ask1(0x00048008U, 99U) == ask1(0x00040008U, 0U));
	settings[0] = 16U;
	TEST_CHECK(ask(0x00040001U, 2U, settings, settings) == (OK | 8U) && settings[0] == 0xDC000000U);
}

static void test_frame_tags(void)
{
	uint32 v[4] = { 1U, 2U, 1U, 2U };
	uint32 *p = &memory[MESSAGE / 4U];
	const uint32 mixed[] = { 44U, 0U, 0x00044005U, 4U, 4U, 16U, 0x00040005U, 4U, 0U, 0U, 0U };

	TEST_CHECK(ask1(0x00040013U, 0U) == 1U);
	TEST_CHECK(ask1(0x00040016U, 0U) == 0U);
	TEST_CHECK(ask1(0x00048013U, 0U) == 0U);
	TEST_CHECK(ask2(0x00044003U, 4U, 5U) == 5U && ask2(0x00040003U, 0U, 0U) == 6U);
	TEST_CHECK(ask2(0x00044004U, 16U, 12U) == 12U && ask2(0x00040004U, 0U, 0U) == 6U);
	TEST_CHECK(ask1(0x00044005U, 16U) == 16U && ask1(0x00040005U, 0U) == 32U);
	TEST_CHECK(ask1(0x00044005U, 8U) == 32U && ask1(0x00048005U, 8U) == 32U);
	TEST_CHECK(ask1(0x00044006U, 0U) == 0U && ask1(0x00040006U, 0U) == 1U);
	TEST_CHECK(ask1(0x00048006U, 0U) == 0U && ask1(0x00040006U, 1U) == 0U);
	TEST_CHECK(ask1(0x00044007U, 1U) == 1U && ask1(0x00040007U, 0U) == 2U);
	TEST_CHECK(ask1(0x00048007U, 0U) == 0U && ask1(0x00040007U, 2U) == 0U);
	TEST_CHECK(ask1(0x00040002U, 1U) == 1U && ask1(0x00040002U, 0U) == 0U);
	TEST_CHECK(ask(0x0004400AU, 4U, v, v) == (OK | 16U) && v[1] == 2U);
	TEST_CHECK(ask(0x0004800AU, 4U, v, v) == (OK | 16U) && v[3] == 2U);
	memset(v, 0, sizeof(v));
	TEST_CHECK(ask(0x0004000AU, 4U, v, v) == (OK | 16U) && v[0] == 1U && v[1] == 2U && v[2] == 1U && v[3] == 2U);
	v[0] = 254U;
	v[1] = 2U;
	TEST_CHECK(ask(0x0004800BU, 4U, v, v) == (OK | 4U) && v[0] == 0U);
	v[0] = 255U;
	TEST_CHECK(ask(0x0004800BU, 4U, v, v) == (OK | 4U) && v[0] == 1U);
	v[0] = 0U;
	TEST_CHECK(ask(0x0004800BU, 3U, v, v) == (OK | 4U) && v[0] == 1U);
	memcpy(p, mixed, sizeof(mixed));
	wr(WRITE, LETTER);
	TEST_CHECK(rd(READ) == LETTER && p[1] == BAD && p[4] == 4U && p[8] == 0U);
}

static void test_input_provider(AthrillDeviceCreateArgs *create, AthrillDeviceConnectArgs *connect)
{
	AthrillDeviceResourceOps resources = *connect->resources;
	AthrillDeviceConnectArgs old = { &resources, NULL };

	resources.struct_size = offsetof(AthrillDeviceResourceOps, input_provide);
	TEST_CHECK(m->create(create, &dev) == 0);
	TEST_CHECK(m->connect(dev, &old) == 0);
	m->destroy(dev);
	screen_input = TRUE;
	TEST_CHECK(m->create(create, &dev) == 0);
	TEST_CHECK(m->connect(dev, &old) != 0);
	TEST_CHECK(m->connect(dev, connect) != 0);
	m->destroy(dev);
	screen_input = FALSE;
}

static void test_display(AthrillDeviceCreateArgs *create, AthrillDeviceConnectArgs *connect)
{
	AthrillDeviceTickResult tick;
	uint32 v[2] = { 0U };

	framebuffer_base = 0x10000000U;
	TEST_CHECK(m->create(create, &dev) != 0);	/* overlaps the Arm */
	framebuffer_base = 0x1C000000U;
	clock_cells = 16U;
	TEST_CHECK(m->create(create, &dev) == 0);
	TEST_CHECK(m->connect(dev, connect) == 0 && m->reset(dev) == 0);
	TEST_CHECK(ask(0x00040003U, 2U, v, v) == (OK | 8U) && v[0] == 1280U && v[1] == 720U);
	TEST_CHECK(ask2(0x00040001U, 4096U, 0U) == 3686400U);
	TEST_CHECK(m->tick(dev, 0U, &tick) == 0 && tick.contract == ATHRILL_DEVICE_TICK_NONE);
	command("measure_clock uart", 0U, "frequency(22)=48000000");
	command("measure_clock emmc", 0U, "frequency(47)=50000000");
	m->destroy(dev);

	screen_width = 8U;
	TEST_CHECK(m->create(create, &dev) == 0);
	TEST_CHECK(m->connect(dev, connect) == 0 && m->reset(dev) == 0);
	test_frame_tags();
	test_allocation();
	TEST_CHECK(m->reset(dev) == 0 && ask1(0x00040005U, 0U) == 32U);
	TEST_CHECK(ask2(0x00040001U, 4096U, 0U) == 192U);
	m->destroy(dev);

	vnc_port = "65536";
	TEST_CHECK(m->create(create, &dev) == 0);
	TEST_CHECK(m->connect(dev, connect) != 0);
	m->destroy(dev);
}

int main(void)
{
	static AthrillDeviceTargetOps target;
	static AthrillDeviceNode node;
	static AthrillDeviceResourceOps resources;
	AthrillDeviceCreateArgs create;
	AthrillDeviceConnectArgs connect;

	target.memory_read = memory_read;
	target.memory_write = memory_write;
	target.irq_set = irq_set;
	target.host_value = host_value;
	node_ops.get_u32 = get_u32;
	node_ops.get_property = get_property;
	node.path = "/mailbox";
	node.ops = &node_ops;
	memset(&create, 0, sizeof(create));
	create.node = &node;
	create.target_ops = &target;
	clock_cells = 7U;
	TEST_CHECK(m->create(&create, &dev) != 0);
	clock_cells = 8U;
	TEST_CHECK(m->create(&create, &dev) == 0);
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	memset(&connect, 0, sizeof(connect));
	connect.resources = &resources;
	TEST_CHECK(m->connect(dev, &connect) == 0 && m->reset(dev) == 0);
	test_letters();
	test_wrong_messages();
	test_board();
	test_clocks_and_power();
	test_commands();
	test_long_messages();
	TEST_CHECK(m->reset(dev) == 0);
	TEST_CHECK(ask2(0x00030030U, 6U, 9U) == 0U && ask2(0x00030002U, 3U, 0U) == 1000U);
	m->destroy(dev);
	test_input_provider(&create, &connect);
	test_display(&create, &connect);
	printf("test_bcm2835_mailbox: PASS\n");
	return 0;
}
