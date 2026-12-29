/* Issue 298: virtio-block. SPDX-License-Identifier: MIT */
#define main block_test_main
#include "../test_virtio_block.c"
#undef main
#include "repro.h"

/* Two sectors of data, the second where no memory is */
static int partial_write(void)
{
	uint8 sector[512];
	FILE *file;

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
	path = image;
	size_image(mkstemp(image), 2048U);
	TEST_CHECK(atexit(cleanup) == 0);
	open_disk();
	start(4U);
	memset(&memory[DATA], 0x5A, 512U);
	header(0U, 1U, 1U);
	descriptor(0U, HEADER, 16U, NEXT, 1U);
	descriptor(1U, DATA, 512U, NEXT, 2U);
	descriptor(2U, sizeof(memory), 512U, NEXT, 3U);
	descriptor(3U, STATUS, 1U, WRITE, 0U);
	offer(0U);
	notify();
	file = fopen(image, "rb");
	TEST_CHECK(file != NULL && fseek(file, 512L, SEEK_SET) == 0 && fread(sector, 1U, 512U, file) == 512U);
	(void)fclose(file);
	return repro_result(sector[0] == 0x5AU, "STATUS 0x%x, status byte 0x%x, the first sector of the image has 0x%x",
		rd(0x070U), memory[STATUS], sector[0]);
}

static const ReproCase cases[] = { { "partial-write", partial_write } };
REPRO_MAIN(cases)
