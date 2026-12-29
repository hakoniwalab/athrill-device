/* Issue 296: the DMA and SDHOST of the Raspberry Pi. SPDX-License-Identifier: MIT */
#define main sdhost_test_main
#include "../test_bcm2835_sdhost.c"
#undef main
#include "repro.h"

static size_t refused_size;	/* calloc() of this size has no memory */
void *__real_calloc(size_t count, size_t size);
void *__wrap_calloc(size_t count, size_t size);
void *__wrap_calloc(size_t count, size_t size)
{
	if ((refused_size != 0U) && ((count * size) == refused_size)) {
		repro_count++;
		return NULL;
	}
	return __real_calloc(count, size);
}

static sint32 counted_read(void *t, uint64 address, void *data, uint32 size)
{
	repro_count++;
	return memory_read(t, address, data, size);
}

/* As sdhost_test_main() does it */
static void set_up(void)
{
	static AthrillDeviceNodeOps node_ops = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
		NULL, NULL, NULL, NULL, get_reg
	};
	static AthrillDeviceTargetOps target;
	static AthrillDeviceNode sd_node, dma_node;
	static AthrillDeviceResourceOps resources;
	static int one;
	AthrillDeviceCreateArgs create = { &target, NULL, &dma_node };
	AthrillDeviceConnectArgs connect = { &resources, &one };

	make_image();
	target.memory_read = counted_read;
	target.memory_write = memory_write;
	target.irq_set = irq_set;
	target.host_value = host_value;
	node_ops.get_u32 = get_u32;
	sd_node.path = "/mmc";
	sd_node.ops = &node_ops;
	dma_node.path = "/dma";
	dma_node.ops = &node_ops;
	dma_node.context = &one;
	resources.struct_size = sizeof(resources);
	resources.get_interrupt = get_interrupt;
	resources.sd_card_provide = sd_card_provide;
	resources.get_sd_card = get_sd_card;
	resources.dma_provide = dma_provide;
	resources.dma_request = dma_request;
	TEST_CHECK(dma->create(&create, &dma_dev) == 0 && dma->connect(dma_dev, &connect) == 0 && dma->reset(dma_dev) == 0);
	create.node = &sd_node;
	connect.context = NULL;
	TEST_CHECK(card->create(&create, &card_dev) == 0 && card->connect(card_dev, &connect) == 0 && card->reset(card_dev) == 0);
	TEST_CHECK(sd->create(&create, &sd_dev) == 0 && sd->connect(sd_dev, &connect) == 0 && sd->reset(sd_dev) == 0);
	(void)unlink(image);		/* the card has it open */
	start_card();
	repro_count = 0U;
}

static int dma_ring(void)
{
	set_up();
	block(0x100U, 0x110U, 0x3000U, 0x5000U, 4U, 0x120U);
	block(0x120U, 0x110U, 0x3000U, 0x5000U, 4U, 0x100U);
	wr(DMA + CH(0U) + 4U, 0x100U);
	repro_limit(3U);
	wr(DMA + CH(0U), ACTIVE);
	return repro_result(0, "the write of CS is back after %llu reads of the memory", repro_count);
}

static int sdhost_hbct_0(void)
{
	set_up();
	wr(SD + HBCT, 512U);
	wr(SD + HBLC, 1U);
	TEST_CHECK(command(READ | 17U, 1U) == 0U);
	(void)rd(SD + DATA);
	wr(SD + HBCT, 0U);
	printf("REPRO sdhost-hbct-0: HBCT is 0, now DATA is read\n");
	(void)rd(SD + DATA);
	return repro_result(0, "DATA was read");
}

static unsigned long long virtual_size(void)
{
	unsigned long long pages = 0U;
	FILE *f = fopen("/proc/self/statm", "r");

	TEST_CHECK((f != NULL) && (fscanf(f, "%llu", &pages) == 1));
	(void)fclose(f);
	return pages * (unsigned long long)sysconf(_SC_PAGESIZE);
}

static int sdhost_4gib(void)
{
	unsigned long long before;
	unsigned long long after;

	set_up();
	wr(SD + HBCT, 0xFFFFFFFCU);
	wr(SD + HBLC, 1U);
	before = virtual_size();
	TEST_CHECK(command(WRITE | 24U, 30U) == 0U);
	after = virtual_size();
	return repro_result((after - before) > (1ULL << 30U), "%llu MiB more after CMD24 with HBCT 0xfffffffc, HSTS 0x%x",
		(after - before) >> 20U, rd(SD + HSTS));
}

static int sdhost_hblc_0(void)
{
	uint32 i;

	set_up();
	wr(SD + HBCT, 512U);
	wr(SD + HBLC, 2U);
	TEST_CHECK(command(READ | 18U, 1U) == 0U);
	wr(SD + HBLC, 0U);
	for (i = 0U; i < 128U; i++) {
		(void)rd(SD + DATA);
	}
	return repro_result(rd(SD + HBLC) == 0xFFFFFFFFU, "HBLC is 0x%x after a block", rd(SD + HBLC));
}

static int sdhost_no_memory(void)
{
	sint32 result;

	set_up();
	refused_size = 24U;		/* struct AthrillSdProtocol of protocol_sd.c: two pointers, an enum and a flag */
	result = sd->reset(sd_dev);
	refused_size = 0U;
	TEST_CHECK(repro_count == 1U);
	return repro_result(result == 0, "reset() is %d without memory for the card's protocol, CMD8 then %s", result,
		(command(8U, 0x1AAU) != 0U) ? "has no answer" : "is answered");
}

static int dma_2d_again(void)
{
	uint32 first;

	set_up();
	memory[0x3000] = 0x5AU;
	block(0x100U, 0x112U, 0x3000U, 0x5000U, 8U, 0U);
	wr(DMA + CH(2U) + 4U, 0x100U);
	wr(DMA + CH(2U), ACTIVE);
	first = rd(DMA + CH(2U));
	TEST_CHECK((first & (ACTIVE | ERROR)) == ERROR && memory[0x5000] == 0U);
	wr(DMA + CH(2U), ACTIVE);
	return repro_result(memory[0x5000] == 0x5AU, "CS 0x%x after the refusal, 0x%x after ACTIVE again, the destination has 0x%x",
		first, rd(DMA + CH(2U)), memory[0x5000]);
}

static int dma_enable(void)
{
	set_up();
	memory[0x3000] = 0x5AU;
	wr(DMA + 0xFF0U, 0U);
	block(0x100U, 0x110U, 0x3000U, 0x5000U, 8U, 0U);
	wr(DMA + CH(2U) + 4U, 0x100U);
	wr(DMA + CH(2U), ACTIVE);
	return repro_result(memory[0x5000] == 0x5AU, "ENABLE reads 0x%x, the channel 2 has moved 0x%x",
		rd(DMA + 0xFF0U), memory[0x5000]);
}

static const ReproCase cases[] = {
	{ "dma-ring", dma_ring }, { "sdhost-hbct-0", sdhost_hbct_0 }, { "sdhost-4gib", sdhost_4gib },
	{ "sdhost-hblc-0", sdhost_hblc_0 }, { "sdhost-no-memory", sdhost_no_memory }, { "dma-2d-again", dma_2d_again },
	{ "dma-enable", dma_enable }
};
REPRO_MAIN(cases)
