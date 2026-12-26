/*
 * The driver uses the layouts and values from VIRTIO 1.2, sections 2.7, 4.2
 * and 5.2. The image and the guest memory are independent of the model.
 * SPDX-License-Identifier: MIT
 */
#if !defined(_WIN32) && !defined(_FILE_OFFSET_BITS)
#define _FILE_OFFSET_BITS 64
#endif

#include "models.h"
#include "test_check.h"

#include <fcntl.h>
#include <stdint.h>
#include <string.h>
#ifdef _WIN32
#include <process.h>
#include <windows.h>
#include <winioctl.h>
#else
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
extern char **environ;
#endif

#define BASE 0x0A000200ULL
#define DESC 0x1000U
#define AVAILABLE 0x2000U
#define USED 0x3000U
#define HEADER 0x4000U
#define STATUS 0x5000U
#define DATA 0x6000U
#define NUM 16U
#define NEXT 1U
#define WRITE 2U
#define HIGH_SECTOR (0x100000000ULL / 512U + 3U)

static const AthrillDeviceModelOps *model = &athrill_device_virtio_block_model;
static AthrillDeviceTargetOps target_ops;
static AthrillDeviceResourceOps resources;
static AthrillDeviceNode node;
static void *dev;
static uint8 memory[0x10000U];
static std_bool irq;
static uint32 batches;
static const char *name = "root";
static uint32 name_size = sizeof("root");
static const char *path;
static std_bool read_only;
static char image[] = "virtio-block-XXXXXX";
static char other[] = "virtio-block-other-XXXXXX";
static std_bool other_created;

static sint32 get_property(void *context, const char *key, const void **data, uint32 *size)
{
	(void)context;
	if ((strcmp(key, "athrill,disk") == 0) && (name != NULL)) {
		*data = name;
		*size = name_size;
		return 0;
	}
	if ((strcmp(key, "read-only") == 0) && read_only) {
		*data = "";
		*size = 0U;
		return 0;
	}
	return -1;
}

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = BASE;
	*size = 0x200U;
	return (index == 0U) ? 0 : -1;
}

static const AthrillDeviceNodeOps node_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
	get_property, NULL, NULL, NULL, get_reg
};

static sint32 host_value(void *target, const char *key, const char **value)
{
	(void)target;
	TEST_CHECK(strncmp(key, "DEVICE_CONFIG_DISK_", 19U) == 0);
	TEST_CHECK(strcmp(key + 19U, name) == 0);
	*value = path;
	return (path == NULL) ? -1 : 0;
}

static sint32 get_interrupt(void *context, const char *key, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	TEST_CHECK(key == NULL && index == 0U);
	line->value = 17U;
	return 0;
}

static sint32 irq_set(void *target, AthrillDeviceIrqLine line, std_bool level)
{
	(void)target;
	TEST_CHECK(line.value == 17U);
	irq = level;
	return 0;
}

static void end_batch(void *target)
{
	(void)target;
	batches++;
}

static sint32 memory_read(void *target, uint64 address, void *data, uint32 size)
{
	(void)target;
	if ((address > sizeof(memory)) || (size > sizeof(memory) - address)) {
		return -1;
	}
	memcpy(data, memory + address, size);
	return 0;
}

static sint32 memory_write(void *target, uint64 address, const void *data, uint32 size)
{
	(void)target;
	if ((address > sizeof(memory)) || (size > sizeof(memory) - address)) {
		return -1;
	}
	memcpy(memory + address, data, size);
	return 0;
}

static sint32 create(void **instance)
{
	AthrillDeviceCreateArgs args = { &target_ops, NULL, &node };

	return model->create(&args, instance);
}

static void open_disk(void)
{
	AthrillDeviceConnectArgs args = { &resources, NULL };
	AthrillDeviceTickResult tick = {0};

	TEST_CHECK(create(&dev) == 0);
	TEST_CHECK(model->connect(dev, &args) == 0);
	TEST_CHECK(model->reset(dev) == 0);
	TEST_CHECK(model->tick(dev, 1234U, &tick) == 0);
	TEST_CHECK(tick.next_event_interval == ATHRILL_DEVICE_NO_EVENT);
}

static uint32 rd(uint32 offset)
{
	uint64 value;

	TEST_CHECK(model->mmio->read(dev, BASE + offset, 4U, &value) == 0);
	return (uint32)value;
}

static void wr(uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(dev, BASE + offset, 4U, value) == 0);
}

static void put(uint32 at, uint32 size, uint64 value)
{
	uint32 i;

	for (i = 0U; i < size; i++) {
		memory[at + i] = (uint8)(value >> (8U * i));
	}
}

static uint32 get(uint32 at, uint32 size)
{
	uint32 value = 0U;
	uint32 i;

	for (i = 0U; i < size; i++) {
		value |= (uint32)memory[at + i] << (8U * i);
	}
	return value;
}

static void descriptor(uint32 index, uint64 address, uint32 length, uint32 flags, uint32 next)
{
	uint32 at = DESC + 16U * index;

	put(at, 8U, address);
	put(at + 8U, 4U, length);
	put(at + 12U, 2U, flags);
	put(at + 14U, 2U, next);
}

static void offer(uint32 head)
{
	uint32 index = get(AVAILABLE + 2U, 2U);

	put(AVAILABLE + 4U + 2U * (index % NUM), 2U, head);
	put(AVAILABLE + 2U, 2U, index + 1U);
}

static void notify(void)
{
	uint32 before = batches;

	wr(0x050U, 0U);
	TEST_CHECK(batches == before + 1U);
}

static void check_used(uint32 index, uint32 head, uint32 length, uint8 status)
{
	uint32 at = USED + 4U + 8U * (index % NUM);

	TEST_CHECK(get(USED + 2U, 2U) == index + 1U);
	TEST_CHECK(get(at, 4U) == head);
	TEST_CHECK(get(at + 4U, 4U) == length);
	TEST_CHECK(memory[STATUS + head] == status);
	TEST_CHECK(rd(0x070U) == 15U);
}

static void start(uint64 sectors)
{
	uint32 features = (1U << 9) | (read_only ? (1U << 5) : 0U);

	wr(0x070U, 0U);
	memset(memory, 0, sizeof(memory));
	TEST_CHECK(!irq && rd(0x060U) == 0U && rd(0x044U) == 0U);
	TEST_CHECK(rd(0x000U) == 0x74726976U && rd(0x004U) == 2U && rd(0x008U) == 2U);
	TEST_CHECK(rd(0x100U) == (uint32)sectors && rd(0x104U) == (uint32)(sectors >> 32U));
	wr(0x100U, 0U);
	TEST_CHECK(rd(0x100U) == (uint32)sectors);
	wr(0x070U, 1U);
	wr(0x070U, 3U);
	TEST_CHECK(rd(0x010U) == features);
	wr(0x020U, features);
	wr(0x014U, 1U);
	wr(0x024U, 1U);
	TEST_CHECK(rd(0x010U) == 1U);
	wr(0x020U, 1U);
	wr(0x070U, 11U);
	TEST_CHECK(rd(0x070U) == 11U);
	wr(0x030U, 1U);
	TEST_CHECK(rd(0x034U) == 0U);
	wr(0x030U, 0U);
	TEST_CHECK(rd(0x034U) >= NUM);
	wr(0x038U, NUM);
	wr(0x080U, DESC);
	wr(0x090U, AVAILABLE);
	wr(0x0A0U, USED);
	wr(0x044U, 1U);
	TEST_CHECK(rd(0x044U) == 1U);
	wr(0x070U, 15U);
}

static void header(uint32 head, uint32 type, uint64 sector)
{
	uint32 address = HEADER + 16U * head;

	put(address, 4U, type);
	put(address + 4U, 4U, 0U);
	put(address + 8U, 8U, sector);
	memory[STATUS + head] = 0xffU;
}

static void request(uint32 head, uint32 type, uint64 sector, uint32 data, uint32 size)
{
	uint32 flags = (type == 0U || type == 8U) ? WRITE : 0U;
	uint32 last = head + 1U;

	header(head, type, sector);
	descriptor(head, HEADER + 16U * head, 16U, NEXT, last);
	if (size != 0U) {
		descriptor(last, data, size, flags | NEXT, last + 1U);
		last++;
	}
	descriptor(last, STATUS + head, 1U, WRITE, 0U);
	offer(head);
}

static void test_split(void)
{
	uint32 i;

	start(4U);
	for (i = 0U; i < 512U; i++) {
		memory[DATA + i] = (uint8)(i * 7U + 2U);
	}
	/* Split the header and the sector at different byte boundaries. */
	header(0U, 1U, 1U);
	descriptor(0U, HEADER, 5U, NEXT, 1U);
	descriptor(1U, HEADER + 5U, 11U, NEXT, 2U);
	descriptor(2U, DATA, 101U, NEXT, 3U);
	descriptor(3U, DATA + 101U, 411U, NEXT, 4U);
	descriptor(4U, STATUS, 1U, WRITE, 0U);
	offer(0U);
	request(5U, 4U, 0U, 0U, 0U);
	notify();
	TEST_CHECK(irq && rd(0x060U) == 1U);
	TEST_CHECK(get(USED + 2U, 2U) == 2U);
	TEST_CHECK(get(USED + 4U, 4U) == 0U && get(USED + 8U, 4U) == 1U);
	TEST_CHECK(memory[STATUS] == 0U);
	check_used(1U, 5U, 1U, 0U);
	wr(0x064U, 1U);
	TEST_CHECK(!irq);
	put(AVAILABLE, 2U, 1U);
	header(0U, 0U, 1U);
	descriptor(0U, HEADER, 16U, NEXT, 1U);
	descriptor(1U, DATA + 512U, 300U, WRITE | NEXT, 2U);
	descriptor(2U, DATA + 1200U, 213U, WRITE, 0U);
	memory[DATA + 1412U] = 0xffU;
	offer(0U);
	notify();
	TEST_CHECK(!irq && rd(0x060U) == 0U);
	TEST_CHECK(get(USED + 2U, 2U) == 3U && get(USED + 24U, 4U) == 513U);
	TEST_CHECK(memory[DATA + 1412U] == 0U);
	TEST_CHECK(memcmp(memory + DATA, memory + DATA + 512U, 300U) == 0);
	TEST_CHECK(memcmp(memory + DATA + 300U, memory + DATA + 1200U, 212U) == 0);
}

static void test_id_and_errors(void)
{
	static const uint8 id[20] = "root";
	uint32 i;

	start(4U);
	memset(memory + DATA, 0xff, 21U);
	request(0U, 8U, 0U, DATA, 20U);
	notify();
	check_used(0U, 0U, 21U, 0U);
	TEST_CHECK(memcmp(memory + DATA, id, sizeof(id)) == 0 && memory[DATA + 20U] == 0xffU);
	request(0U, 99U, 0U, 0U, 0U);
	notify();
	check_used(1U, 0U, 1U, 2U);
	request(0U, 0U, 4U, DATA, 512U);
	notify();
	check_used(2U, 0U, 1U, 1U);
	request(0U, 1U, 3U, DATA, 1024U);
	notify();
	check_used(3U, 0U, 1U, 1U);
	request(0U, 0U, UINT64_MAX, DATA, 512U);
	notify();
	check_used(4U, 0U, 1U, 1U);
	for (i = 5U; i < 20U; i++) {
		request(0U, 0U, 3U, DATA, 512U);
		notify();
		check_used(i, 0U, 513U, 0U);
	}
}

static void test_bad_chain(void)
{
	uint32 i;

	for (i = 0U; i < 8U; i++) {
		start(4U);
		request(0U, 0U, 1U, DATA, 512U);
		switch (i) {
		case 0U:
			descriptor(1U, DATA, 512U, WRITE | NEXT, 1U);
			break;
		case 1U:
			descriptor(0U, HEADER, 16U, NEXT, NUM);
			break;
		case 2U:
			descriptor(0U, HEADER, 15U, NEXT, 1U);
			break;
		case 3U:
			descriptor(1U, DATA, 512U, NEXT, 2U);
			break;
		case 4U:
			descriptor(2U, STATUS, 1U, 0U, 0U);
			break;
		case 5U:
			descriptor(1U, DATA, 512U, WRITE | NEXT | 4U, 2U);
			break;
		case 6U:
			descriptor(2U, STATUS, 0U, WRITE, 0U);
			break;
		case 7U:
			descriptor(0U, sizeof(memory), 16U, NEXT, 1U);
			break;
		}
		notify();
		TEST_CHECK(rd(0x070U) == (15U | 64U));
		TEST_CHECK(rd(0x060U) == 2U && irq);
		TEST_CHECK(get(USED + 2U, 2U) == 0U && memory[STATUS] == 0xffU);
		wr(0x064U, 2U);
		wr(0x070U, 15U);
		notify();
		TEST_CHECK(rd(0x070U) == (15U | 64U) && !irq);
	}
	TEST_CHECK(model->reset(dev) == 0);
	start(4U);
	request(0U, 0U, 1U, DATA, 512U);
	notify();
	check_used(0U, 0U, 513U, 0U);
	for (i = 0U; i < 512U; i++) {
		TEST_CHECK(memory[DATA + i] == (uint8)(i * 7U + 2U));
	}
}

#ifndef _WIN32
/* A short host read must leave the queue running. */
static void test_short_read(void)
{
	start(4U);
	TEST_CHECK(truncate(image, 1024) == 0);
	request(0U, 0U, 3U, DATA, 512U);
	notify();
	check_used(0U, 0U, 1U, 1U);
	request(0U, 0U, 1U, DATA, 512U);
	notify();
	check_used(1U, 0U, 513U, 0U);
	TEST_CHECK(truncate(image, 2048) == 0);
}
#endif

static void test_read_only(void)
{
	void *second;

	read_only = TRUE;
	open_disk();
	TEST_CHECK(create(&second) == 0);
	model->destroy(second);
	start(4U);
	request(0U, 1U, 1U, DATA, 512U);
	notify();
	check_used(0U, 0U, 1U, 1U);
	request(0U, 0U, 1U, DATA, 512U);
	notify();
	check_used(1U, 0U, 513U, 0U);
	TEST_CHECK(memory[DATA] == 2U && memory[DATA + 1U] == 9U);
	model->destroy(dev);
	read_only = FALSE;
}

static void test_large(void)
{
	uint32 i;
	void *first = dev;

	path = other;
	name = "_Disk0123456789Z";
	name_size = 17U;
	open_disk();
	start(HIGH_SECTOR + 2U);
	memset(memory + DATA, 0x5a, 1024U);
	request(0U, 1U, HIGH_SECTOR, DATA, 1024U);
	notify();
	check_used(0U, 0U, 1U, 0U);
	memset(memory + DATA, 0, 1024U);
	request(0U, 0U, HIGH_SECTOR, DATA, 1024U);
	notify();
	check_used(1U, 0U, 1025U, 0U);
	for (i = 0U; i < 1024U; i++) {
		TEST_CHECK(memory[DATA + i] == 0x5aU);
	}
	request(0U, 0U, 3U, DATA, 512U);
	notify();
	check_used(2U, 0U, 513U, 0U);
	TEST_CHECK(memory[DATA] == 0U);
	request(0U, 8U, 0U, DATA, 20U);
	notify();
	check_used(3U, 0U, 21U, 0U);
	TEST_CHECK(memcmp(memory + DATA, name, name_size) == 0);
	model->destroy(dev);
	dev = first;
	TEST_CHECK(rd(0x100U) == 4U);
	path = image;
	name = "root";
	name_size = sizeof("root");
}

static void test_settings(void)
{
	void *instance;

	name = NULL;
	TEST_CHECK(create(&instance) != 0);
	name = "";
	name_size = 1U;
	TEST_CHECK(create(&instance) != 0);
	name = "12345678901234567";
	name_size = 18U;
	TEST_CHECK(create(&instance) != 0);
	name = "a/b";
	name_size = 4U;
	TEST_CHECK(create(&instance) != 0);
	name = "root";
	name_size = 4U;
	TEST_CHECK(create(&instance) != 0);
	name_size = 5U;
	path = NULL;
	TEST_CHECK(create(&instance) != 0);
	path = image;
	TEST_CHECK(create(&instance) != 0);
}

static void test_exclusive(char *program)
{
	void *instance;
	char *args[] = { program, image, NULL };

	TEST_CHECK(create(&instance) != 0);
#ifdef _WIN32
	TEST_CHECK(_spawnv(_P_WAIT, program, (const char *const *)args) == 0);
#else
	pid_t child;
	int result;

	TEST_CHECK(posix_spawn(&child, program, NULL, NULL, args, environ) == 0);
	TEST_CHECK(waitpid(child, &result, 0) == child);
	TEST_CHECK(WIFEXITED(result) && WEXITSTATUS(result) == 0);
#endif
}

static void cleanup(void)
{
	remove(image);
	if (other_created) {
		remove(other);
	}
}

static void size_image(int fd, uint64 size)
{
	TEST_CHECK(fd >= 0);
#ifdef _WIN32
	if (size > 0x100000000ULL) {
		HANDLE file = (HANDLE)_get_osfhandle(fd);
		DWORD bytes;

		TEST_CHECK(DeviceIoControl(file, FSCTL_SET_SPARSE, NULL, 0, NULL, 0, &bytes, NULL));
	}
	TEST_CHECK(_chsize_s(fd, (int64_t)size) == 0);
	TEST_CHECK(_close(fd) == 0);
#else
	TEST_CHECK(ftruncate(fd, (off_t)size) == 0);
	TEST_CHECK(close(fd) == 0);
#endif
}

int main(int argc, char **argv)
{
	int fd;
	void *instance;
	FILE *file;
	uint32 i;

	target_ops.struct_size = sizeof(target_ops);
	target_ops.irq_set = irq_set;
	target_ops.end_batch = end_batch;
	target_ops.memory_read = memory_read;
	target_ops.memory_write = memory_write;
	target_ops.host_value = host_value;
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	node.path = "/disk@a000200";
	node.ops = &node_ops;
	if (argc == 2) {
		path = argv[1];
		TEST_CHECK(create(&instance) != 0);
		return 0;
	}
	test_settings();
	fd = mkstemp(image);
	TEST_CHECK(fd >= 0);
	TEST_CHECK(atexit(cleanup) == 0);
	size_image(fd, 0U);
	TEST_CHECK(create(&instance) != 0);
	size_image(open(image, O_RDWR), 513U);
	TEST_CHECK(create(&instance) != 0);
	size_image(open(image, O_RDWR), 2048U);
	open_disk();
	test_exclusive(argv[0]);
	test_split();
	test_id_and_errors();
	test_bad_chain();
#ifndef _WIN32
	test_short_read();
#endif
	fd = mkstemp(other);
	TEST_CHECK(fd >= 0);
	other_created = TRUE;
	size_image(fd, (HIGH_SECTOR + 2U) * 512U);
	test_large();
	model->destroy(dev);
	file = fopen(image, "rb");
	TEST_CHECK(file != NULL);
	TEST_CHECK(fseek(file, 512L, SEEK_SET) == 0);
	for (i = 0U; i < 512U; i++) {
		TEST_CHECK(fgetc(file) == (uint8)(i * 7U + 2U));
	}
	TEST_CHECK(fclose(file) == 0);
	test_read_only();
	TEST_CHECK(remove(other) == 0);
	other_created = FALSE;
	TEST_CHECK(remove(image) == 0);
	printf("test_virtio_block: PASS\n");
	return 0;
}
