/*
 * The mailbox to the Raspberry Pi's firmware (src/models/bcm2835_mailbox.c).
 * Expected values are worked out from Raspberry Pi's description of the property
 * interface and the model's own, not from running it.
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
static const uint32 clocks[] = { 3U, 1000U, 600U, 1000U, 4U, 400U, 250U, 400U };
static uint32 clock_cells = 8U;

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
	return -1;
}
static sint32 get_property(void *c, const char *name, const void **data, uint32 *size)
{
	(void)c; (void)name; (void)data; (void)size;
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
	TEST_CHECK(ask(0x00030080U, 2U, v, v) == 0U && v[0] == 5U && v[1] == 6U);	/* not known */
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
	TEST_CHECK(m->reset(dev) == 0);
	TEST_CHECK(ask2(0x00030030U, 6U, 9U) == 0U && ask2(0x00030002U, 3U, 0U) == 1000U);
	m->destroy(dev);
	printf("test_bcm2835_mailbox: PASS\n");
	return 0;
}
