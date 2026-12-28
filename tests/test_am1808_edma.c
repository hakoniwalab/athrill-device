/* SPRUH82C 17.2 and 17.4.2. Exercise both shadow views of the same controller.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "test_check.h"

#include <string.h>

enum { BASE = 0x01c00000, PARAM = 0x4000, GLOBAL = 0x1000, REGION0 = 0x2000, REGION1 = 0x2200 };
enum { AB = 4, STATIC = 8, COMPLETE = 1 << 20, INTERMEDIATE = 1 << 21,
	CHAIN = 1 << 22, CHAIN_INTERMEDIATE = 1 << 23 };

static const AthrillDeviceModelOps *model = &athrill_device_am1808_edma_model;
static const AthrillDeviceDmaProviderOps *provider;
static void *device;
static uint8 memory[1024];
static unsigned pulses[3], reads, writes;
static uint32 base = BASE;

static sint32 window(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	TEST_CHECK(index == 0);
	*address = base;
	*size = 0x8000;
	return 0;
}

static sint32 get_irq(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	if (index >= 3) {
		return -1;
	}
	line->value = index;
	return 0;
}

static sint32 irq(void *target, AthrillDeviceIrqLine line, std_bool active)
{
	(void)target;
	TEST_CHECK(line.value < 3);
	if (active) {
		pulses[line.value]++;
	}
	return 0;
}

static sint32 provide(void *context, const AthrillDeviceDmaProviderOps *ops, void *instance)
{
	(void)context;
	TEST_CHECK(instance == device);
	provider = ops;
	return 0;
}

static sint32 read_memory(void *target, uint64 address, void *data, uint32 size)
{
	(void)target;
	TEST_CHECK(address + size <= sizeof(memory));
	memcpy(data, memory + address, size);
	reads++;
	return 0;
}

static sint32 write_memory(void *target, uint64 address, const void *data, uint32 size)
{
	(void)target;
	TEST_CHECK(address + size <= sizeof(memory));
	memcpy(memory + address, data, size);
	writes++;
	return 0;
}

static void setup(void)
{
	static const AthrillDeviceNodeOps node_ops = { .get_reg = window };
	static const AthrillDeviceNode node = { .ops = &node_ops };
	static const AthrillDeviceTargetOps target = {
		.irq_set = irq, .memory_read = read_memory, .memory_write = write_memory
	};
	static const AthrillDeviceResourceOps resources = {
		.get_interrupt = get_irq, .dma_provide = provide
	};
	AthrillDeviceCreateArgs create = { .node = &node, .target_ops = &target };
	AthrillDeviceConnectArgs connect = { .resources = &resources };
	TEST_CHECK(model->create(&create, &device) == 0);
	TEST_CHECK(model->connect(device, &connect) == 0);
	TEST_CHECK(model->reset(device) == 0 && !model->tick);
}

static void clear(void)
{
	TEST_CHECK(model->reset(device) == 0);
	memset(pulses, 0, sizeof(pulses));
	memset(memory, 0, sizeof(memory));
	reads = writes = 0;
	for (unsigned i = 0; i < 256; i++) {
		memory[i] = i;
	}
}

static uint32 read_reg(unsigned offset)
{
	uint64 value;
	TEST_CHECK(model->mmio->read(device, base + offset, 4, &value) == 0);
	return value;
}

static void write_reg(unsigned offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(device, base + offset, 4, value) == 0);
}

static void program(unsigned channel, const uint32 words[8])
{
	for (unsigned i = 0; i < 8; i++) {
		write_reg(PARAM + 32 * channel + 4 * i, words[i]);
	}
}

static void event(unsigned channel)
{
	AthrillDeviceDmaRequestLine line = { .cell_count = 1, .cells = { channel } };
	TEST_CHECK(provider->request(device, &line, TRUE) == 0);
	TEST_CHECK(provider->request(device, &line, FALSE) == 0);
}

static void linked_transfer(void)
{
	clear();
	/* Two arrays in the first frame, three in the second. The last
	 * array of the first frame is the base for the signed C indexes. */
	program(2, (uint32[]){ COMPLETE | CHAIN | 5 << 12, 24, 0x20002, 300,
		0x0004fffc, 0x00034fe0, 0x000cfff8, 2 });
	program(127, (uint32[]){ STATIC, 1, 0x10001, 340, 0, 0xffff, 0, 1 });
	program(5, (uint32[]){ STATIC | COMPLETE | 7 << 12, 300, 0x10002, 350, 0, 0xffff, 0, 1 });
	write_reg(0x340, (1 << 2) | (1 << 5));
	write_reg(0x348, 1 << 7);
	write_reg(REGION0 + 0x60, (1 << 5) | (1 << 7));
	TEST_CHECK(read_reg(GLOBAL + 0x50) == (1 << 5));
	write_reg(REGION1 + 0x10, 1 << 2);
	TEST_CHECK(!writes);
	write_reg(REGION0 + 0x10, 1 << 2);
	TEST_CHECK(!read_reg(0x600) && !read_reg(0x400));
	TEST_CHECK(read_reg(PARAM + 0x44) == 20 && read_reg(PARAM + 0x48) == 0x10002);
	write_reg(REGION0 + 0x10, 1 << 2);
	TEST_CHECK(read_reg(PARAM + 0x44) == 12 && read_reg(PARAM + 0x48) == 0x30002);
	TEST_CHECK(read_reg(PARAM + 0x5c) == 1);
	for (unsigned i = 0; i < 3; i++) {
		write_reg(GLOBAL + 0x10, 1 << 2);
	}
	TEST_CHECK(!memcmp(memory + 300, (uint8[]){24,25,0,0,20,21}, 6));
	TEST_CHECK(!memcmp(memory + 316, (uint8[]){12,13,0,0,8,9,0,0,4,5}, 10));
	TEST_CHECK(memory[350] == 24 && memory[351] == 25);
	TEST_CHECK(read_reg(PARAM + 0x40) == STATIC);
	TEST_CHECK(read_reg(GLOBAL + 0x68) == ((1 << 5) | (1 << 7)));
	TEST_CHECK(read_reg(REGION1 + 0x68) == (1 << 7));
	TEST_CHECK(pulses[0] == 1 && pulses[1] == 0);
	write_reg(REGION1 + 0x60, 1 << 7);
	TEST_CHECK(pulses[1] == 1);
	write_reg(REGION1 + 0x78, 1);
	TEST_CHECK(pulses[1] == 2 && pulses[0] == 1);
	write_reg(REGION1 + 0x70, UINT32_MAX);
	TEST_CHECK(read_reg(GLOBAL + 0x68) == (1 << 5));
	write_reg(REGION0 + 0x70, 1 << 5);
	write_reg(REGION0 + 0x58, 1 << 5);
	TEST_CHECK(read_reg(GLOBAL + 0x50) == (1 << 7));
	write_reg(GLOBAL + 0x10, 1 << 2);
	TEST_CHECK(memory[340] == 1 && read_reg(PARAM + 0x44) == 1);
}

static void frames(void)
{
	clear();
	program(0, (uint32[]){ AB | INTERMEDIATE | CHAIN_INTERMEDIATE | 1 << 12, 2, 0x30002,
		300, 0x00040002, 0xffff, 0x0010000a, 2 });
	program(1, (uint32[]){ STATIC, 99, 0x10001, 500, 0, 0xffff, 0, 1 });
	write_reg(0x340, 3);
	write_reg(0x1060, 2);
	write_reg(0x1010, 1);
	TEST_CHECK(memory[500] == 99 && memory[308] == 6 && memory[309] == 7);
	TEST_CHECK(read_reg(PARAM + 4) == 12 && read_reg(PARAM + 8) == 0x30002);
	TEST_CHECK(read_reg(PARAM + 12) == 316 && read_reg(PARAM + 28) == 1);
	TEST_CHECK(pulses[0] == 1 && read_reg(0x1068) == 2);
	write_reg(0x1070, 2);
	write_reg(0x1010, 1);
	TEST_CHECK(memory[316] == 12 && memory[320] == 14 && memory[324] == 16);
	TEST_CHECK(read_reg(PARAM + 20) == 0xffff && read_reg(PARAM + 8) == 0);
	TEST_CHECK(pulses[0] == 1 && read_reg(0x1068) == 0);
}

static void errors(void)
{
	clear();
	event(3);
	event(3);
	TEST_CHECK(read_reg(0x1000) == 8 && read_reg(0x300) == 8 && pulses[2] == 1);
	write_reg(0x320, 1);
	TEST_CHECK(pulses[2] == 2);
	write_reg(0x1008, 8);
	write_reg(0x308, 8);
	TEST_CHECK(!read_reg(0x1000) && !read_reg(0x300));
	event(3);
	write_reg(0x1030, 8);
	TEST_CHECK(read_reg(0x1020) == 8 && !read_reg(0x1000));
	TEST_CHECK(read_reg(0x1038) == 8 && read_reg(0x300) == 8 && pulses[2] == 3);
	program(3, (uint32[]){ STATIC, 12, 0x10001, 300, 0, 0xffff, 0, 1 });
	write_reg(0x308, 8);
	event(3);
	TEST_CHECK(!writes && read_reg(0x1000) == 8);
	write_reg(0x1040, 8);
	TEST_CHECK(memory[300] == 12 && !read_reg(0x1038));
	write_reg(0x1028, 8);
	TEST_CHECK(!read_reg(0x1020));
	program(4, (uint32[]){ COMPLETE, 0, 0x10000, 0, 0, 0xffff, 0, 1 });
	write_reg(0x1010, 16);
	TEST_CHECK(!read_reg(0x300) && !read_reg(0x1038) && writes == 1 && reads == 1);
	TEST_CHECK(read_reg(0x1068) == 1 && !pulses[0]);
}

static void queues(void)
{
	clear();
	write_reg(0x240, 0x11);
	write_reg(0x620, 0x110);
	for (unsigned i = 0; i < 2; i++) {
		program(i, (uint32[]){ STATIC, i + 1, 0x10001, 300, 0, 0xffff, 0, 1 });
	}
	write_reg(0x1010, 3);
	TEST_CHECK(memory[300] == 2 && read_reg(0x440) == 0x41 && !read_reg(0x444));
	TEST_CHECK(read_reg(0x604) == 0x1010001 && read_reg(0x318) == 2 && pulses[2] == 1);
	write_reg(0x31c, 2);
	TEST_CHECK(!read_reg(0x318) && read_reg(0x604) == 1);
	write_reg(0x240, 0);
	write_reg(0x620, 0x1010);
	for (unsigned i = 0; i < 32; i++) {
		program(i, (uint32[]){ STATIC, i, 0x10001, 300 + i, 0, 0xffff, 0, 1 });
	}
	write_reg(0x1010, UINT32_MAX);
	TEST_CHECK(!memcmp(memory, memory + 300, 32));
	TEST_CHECK(read_reg(0x600) == 0x110000f && read_reg(0x318) == 1);
}

static void quick(void)
{
	clear();
	program(64, (uint32[]){ COMPLETE | 4 << 12, 10, 0x10001, 400, 0, 0x4820, 0, 1 });
	program(65, (uint32[]){ STATIC, 11, 0x10001, 401, 0, 0xffff, 0, 1 });
	write_reg(0x21c, (64 << 5) | (7 << 2));
	write_reg(0x260, 1U << 28);
	write_reg(0x380, 0x80);
	write_reg(0x228c, 0x80);
	TEST_CHECK(!read_reg(0x1084));
	write_reg(0x208c, 0x80);
	TEST_CHECK(read_reg(0x1084) == 0x80);
	write_reg(0x481c, 1);
	TEST_CHECK(memory[400] == 10 && memory[401] == 11 && read_reg(0x1068) == 16);
	TEST_CHECK(!read_reg(0x604) && !read_reg(0x440));
	write_reg(0x2088, 0x80);
	TEST_CHECK(!read_reg(0x1084));
	write_reg(0x21c, 0);
	write_reg(0x208c, 0x80);
	write_reg(PARAM, 0);
	TEST_CHECK(read_reg(0x310) == 0x80 && read_reg(0x2090) == 0x80);
	write_reg(0x314, 0x80);
	write_reg(0x2094, 0x80);
	TEST_CHECK(!read_reg(0x310) && !read_reg(0x1090));
}

static void constant_address(void)
{
	clear();
	program(0, (uint32[]){ STATIC | 1 | 1 << 8, 32, 0x10006, 300, 0, 0xffff, 0, 1 });
	write_reg(0x1010, 1);
	TEST_CHECK(!memcmp(memory + 300, (uint8[]){32,33,32,33,32,33}, 6));
	program(0, (uint32[]){ STATIC | 2 | 2 << 8, 12, 0x10008, 320, 0, 0xffff, 0, 1 });
	write_reg(0x1010, 1);
	TEST_CHECK(!memcmp(memory + 320, memory + 16, 4) && !memory[324]);
}

int main(void)
{
	setup();
	TEST_CHECK(read_reg(0) == 0x40015300 && read_reg(4) == 0x213344);
	write_reg(0x100, 0x1234);
	TEST_CHECK(!read_reg(0x100));
	linked_transfer();
	frames();
	errors();
	queues();
	quick();
	constant_address();
	model->destroy(device);
	base = 0x01e30000;
	setup();
	TEST_CHECK(read_reg(4) == 0x203344 && !read_reg(0x604));
	model->destroy(device);
	return 0;
}
