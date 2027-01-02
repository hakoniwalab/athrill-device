/* SPDX-License-Identifier: MIT */
#include "test_check.h"
#include "athrill_device_if.h"

static unsigned allocations, releases;
static std_bool fail_allocation;

static void *counted_calloc(size_t count, size_t size)
{
	allocations++;
	return fail_allocation ? NULL : calloc(count, size);
}

static void counted_free(void *object)
{
	releases++;
	free(object);
}

#define calloc counted_calloc
#define free counted_free
#include "athrill_dma_descriptor_impl.h"
#undef calloc
#undef free
#include "dma/dma_world.h"

static const AthrillDmaLayout layout = {
	.channels = 32, .groups = 2, .interrupts = 17, .sources = 128, .window = 0x4000,
	.minimum_region = 0x1400, .minimum_mux = 0x80, .stride = 32, .share = 4096,
	.cr = 0, .es = 4, .erq = 12, .eei = 20, .irq_bits = 36, .err = 44, .hrs = 52, .ears = 68,
	.dchpri = 0x100, .tcd = 0x1000, .chcfg = 0,
	.ceei = 24, .seei = 25, .cerq = 26, .serq = 27, .cdne = 28, .ssrt = 29, .cerr = 30, .cint = 31,
	.cr_reset = 0x400, .cr_keep = 0x532, .cr_refuse = 0x300cc, .es_keep = 0xdfff,
	.erq_keep = UINT32_MAX, .eei_keep = UINT32_MAX, .ears_keep = UINT32_MAX,
	.irq_bits_keep = UINT32_MAX, .err_keep = UINT32_MAX, .priority_xor = 3,
	.dchpri_keep = 0xcf, .chcfg_keep = 0x8000007f, .chcfg_refuse = 0x60000000,
	.word_mask = {UINT32_MAX, 0x0707ffff, UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX, 0xffffdfff},
	.attr_refuse = 0xf8f80000, .max_size_code = 2,
	.active = 1U << 31, .halt = 32, .hoe = 16, .grp0pri = 0x100, .grp1pri = 0x400,
	.grppri = 0x30, .chpri = 15, .source = 127, .enbl = 1U << 31, .command_channel = 31,
	.command_all = 64, .nop = 128, .dbe = 1, .sbe = 2, .sge = 4, .nce = 8, .doe = 16,
	.dae = 32, .soe = 64, .sae = 128, .errchn = 0x1f00, .cpe = 0x4000, .gpe = 0x8000, .vld = 1U << 31,
	.soff = 0xffff, .doff = 0xffff, .ssize = 0x7000000, .dsize = 0x70000, .elink = 1U << 31,
	.count = 0x7fff0000, .linked_count = 0x1ff0000, .linkch = 0x3e000000, .start = 1, .intmajor = 2,
	.inthalf = 4, .dreq = 8, .esg = 16, .majorelink = 32, .busy = 64, .done = 128,
	.majorlinkch = 0x1f00, .biter = 0xffff0000
};

static DmaWorld world;
static AthrillDmaDescriptor *dma;

static void lifetime(void)
{
	world_init(&world, 0x10000, 0x20000, 0x1400, 0x80);
	AthrillDeviceTargetOps ops = target;
	AthrillDeviceCreateArgs create = {&ops, &world, &world.node};
	void *object = NULL;
	ops.irq_set = NULL;
	TEST_CHECK(athrill_dma_create(&create, &object, sizeof(*dma), &layout) == -1);
	ops = target;
	ops.irq_is_active = NULL;
	TEST_CHECK(athrill_dma_create(&create, &object, sizeof(*dma), &layout) == -1);
	ops = target;
	ops.memory_read = NULL;
	TEST_CHECK(athrill_dma_create(&create, &object, sizeof(*dma), &layout) == -1);
	ops = target;
	ops.memory_write = NULL;
	TEST_CHECK(athrill_dma_create(&create, &object, sizeof(*dma), &layout) == -1);
	TEST_CHECK(!allocations && !releases);
	ops = target;
	fail_allocation = TRUE;
	TEST_CHECK(athrill_dma_create(&create, &object, sizeof(*dma), &layout) == -1);
	TEST_CHECK(!object && allocations == 1 && !releases);
	fail_allocation = FALSE;
	for (uint32 i = 0; i < 2; i++) {
		uint64 size = world.size[i];
		world.size[i] = 0;
		TEST_CHECK(athrill_dma_create(&create, &object, sizeof(*dma), &layout) == -1);
		world.size[i] = size - 1U;
		TEST_CHECK(athrill_dma_create(&create, &object, sizeof(*dma), &layout) == -1);
		world.size[i] = size;
		world.base[i]++;
		TEST_CHECK(athrill_dma_create(&create, &object, sizeof(*dma), &layout) == -1);
		world.base[i]--;
	}
	TEST_CHECK(!object && allocations == 7 && releases == 6);
	TEST_CHECK(!athrill_dma_create(&create, &object, sizeof(*dma), &layout));
	AthrillDeviceResourceOps links = resources;
	AthrillDeviceConnectArgs connect = {&links, &world};
	links.dma_provide = NULL;
	TEST_CHECK(athrill_dma_connect(object, &connect) == -1);
	links = resources;
	links.request_tick = NULL;
	TEST_CHECK(athrill_dma_connect(object, &connect) == -1);
	links = resources;
	links.get_interrupt = NULL;
	TEST_CHECK(athrill_dma_connect(object, &connect) == -1);
	links = resources;
	links.struct_size = offsetof(AthrillDeviceResourceOps, request_tick);
	TEST_CHECK(athrill_dma_connect(object, &connect) == -1);
	links = resources;
	for (uint32 n = 0; n < 17; n++) {
		world.missing = n;
		world.connected = 0;
		TEST_CHECK(athrill_dma_connect(object, &connect) == -1 && !world.provider);
	}
	counted_free(object);
	TEST_CHECK(allocations == releases + 1U);
}

static void begin(void)
{
	world_init(&world, 0x10000, 0x20000, 0x4000, 0x4000);
	AthrillDeviceCreateArgs create = {&target, &world, &world.node};
	AthrillDeviceConnectArgs connect = {&resources, &world};
	void *object = NULL;
	TEST_CHECK(!athrill_dma_create(&create, &object, sizeof(*dma), &layout));
	dma = object;
	TEST_CHECK(!athrill_dma_connect(dma, &connect));
	TEST_CHECK(!athrill_dma_reset(dma));
	for (uint32 i = 0; i < 0x4000; i++) {
		world.ram[i] = (uint8)(i + 1U);
	}
}

static void end(void)
{
	counted_free(dma);
	TEST_CHECK(allocations == releases + 1U);
}

static uint64 tick(void)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!athrill_dma_tick(dma, 0, &result));
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	return result.next_event_interval;
}

static void put(uint32 address, uint32 width, uint32 value)
{
	TEST_CHECK(!athrill_dma_write(dma, dma->base + address, width, value));
}

static void setup(uint32 n, uint32 bytes, uint32 count, uint32 csr)
{
	uint32 *t = dma->tcd[n];
	t[DMA_SADDR] = 0x100;
	t[DMA_ATTR] = 1;
	t[DMA_NBYTES] = bytes;
	t[DMA_DADDR] = 0x4000 + n * 256U;
	t[DMA_CITER] = count << 16 | 1U;
	athrill_dma_csr(dma, n, count << 16 | csr);
}

static void enable(uint32 n, uint32 source)
{
	TEST_CHECK(!athrill_dma_write(dma, dma->mux + 4U * n, 4, layout.enbl | source));
	put(layout.serq, 1, n);
}

static void hooks(void)
{
	begin();
	AthrillDeviceTargetOps ops = target;
	dma->ops = &ops;
	ops.abi_minor = 9;
	put(layout.ears, 4, 1);
	TEST_CHECK(world.wakes == 1 && !world.batches);
	ops.abi_minor = 10;
	ops.struct_size = offsetof(AthrillDeviceTargetOps, end_batch);
	put(layout.ears, 4, 2);
	TEST_CHECK(world.wakes == 2 && !world.batches);
	ops.struct_size += sizeof(ops.end_batch);
	world.batches = 2;
	put(layout.ears, 4, 3);
	TEST_CHECK(world.batches == 3);
	end();
}

static uint32 priority_of(uint32 n)
{
	return layout.dchpri + (n ^ 3U);
}

static void errors(void)
{
	/* E01 and E02 */
	for (uint32 k = 0; k < 11; k++) {
		begin();
		uint32 n = 23;
		uint32 *t = dma->tcd[n];
		setup(n, 4, 1, layout.start);
		t[DMA_ATTR] = 0x02020004;
		t[DMA_CITER] = 0x10004;
		uint32 expected = layout.nce;
		if (k == 0 || k == 10) {
			put(layout.cr, 4, layout.hoe);
			expected = layout.gpe;
		}
		if (k == 1 || k == 10) {
			put(priority_of(n), 1, 6);
			expected = layout.cpe;
		}
		if (k == 2 || k == 10) {
			t[DMA_SADDR]++;
			expected = layout.sae;
		}
		if (k == 3 || k == 10) {
			t[DMA_DADDR]++;
			expected = layout.dae;
		}
		if (k == 4 || k == 10) {
			t[DMA_ATTR]++;
			expected = layout.soe;
		}
		if (k == 5 || k == 10) {
			t[DMA_CITER]++;
			expected = layout.doe;
		}
		if (k == 6 || k == 10) {
			t[DMA_NBYTES] = 0;
		}
		if (k == 7) {
			t[DMA_NBYTES] = 2;
		}
		if (k == 8) {
			t[DMA_CITER] = 4;
		}
		if (k == 9) {
			t[DMA_CSR] |= layout.elink;
		}
		if (k == 10) {
			expected = 0xc0f8;
		}
		enable(n, 3);
		send_request(&world, 3, TRUE);
		TEST_CHECK(tick() == 1 && !world.reads && !world.writes);
		TEST_CHECK(dma->es == (expected | n << 8) && dma->err == (1U << n));
		TEST_CHECK(dma->channel == 32 && !(t[DMA_CSR] & (layout.start | layout.busy)));
		TEST_CHECK(!!(dma->cr & layout.halt) == (k == 0 || k == 10));
		TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
		end();
	}
}

static void bus_errors(void)
{
	/* M01, M02 */
	for (uint32 k = 0; k < 2; k++) {
		begin();
		setup(0, 8, 1, layout.start);
		uint32 *t = dma->tcd[0];
		t[DMA_ATTR] = 0x02000004;
		t[DMA_CITER] = 0x10001;
		world.fail_read = k ? 0 : 2;
		world.fail_write = k ? 6 : 0;
		TEST_CHECK(tick() == 1 && world.reads == 2 && world.writes == (k ? 6 : 4));
		TEST_CHECK(dma->es == (k ? layout.dbe : layout.sbe) && dma->err == 1);
		TEST_CHECK(t[DMA_SADDR] == 0x100 && t[DMA_DADDR] == 0x4000 && t[DMA_CITER] == 0x10001);
		TEST_CHECK(t[DMA_CSR] == 0x10000 && dma->channel == 32);
		TEST_CHECK(!memcmp(world.ram + 0x4000, world.ram + 0x100, k ? 5 : 4));
		TEST_CHECK(!world.ram[0x4000 + (k ? 5 : 4)]);
		end();
	}
	begin();
	setup(1, 8, 1, layout.start);
	uint32 *t = dma->tcd[1];
	t[DMA_ATTR] = 0x0002ffff;
	t[DMA_CITER] = 0x1fffc;
	TEST_CHECK(tick() == 1 && world.reads == 8 && world.writes == 2);
	TEST_CHECK(world.addresses[4] == 0x4100 && world.widths[4] == 4);
	TEST_CHECK(world.addresses[9] == 0x40fc && world.widths[9] == 4);
	for (uint32 i = 0; i < 4; i++) {
		TEST_CHECK(world.ram[0x4100 + i] == world.ram[0x100 - i]);
		TEST_CHECK(world.ram[0x40fc + i] == world.ram[0xfc - i]);
	}
	TEST_CHECK(t[DMA_SADDR] == 0xf8 && t[DMA_DADDR] == 0x40f8);
	end();
}

static void loops(void)
{
	/* M03, J01, U7 */
	for (uint32 count = 1; count <= 5; count++) {
		begin();
		setup(2, 1, count, layout.inthalf | layout.intmajor);
		uint32 *t = dma->tcd[2];
		t[DMA_SLAST] = 0U - count;
		t[DMA_DLASTSGA] = 0U - count;
		for (uint32 step = 1; step <= count * 2U; step++) {
			put(layout.ssrt, 1, 2);
			TEST_CHECK(tick() == 1);
			uint32 remain = count - step % count;
			std_bool done = remain == count;
			TEST_CHECK(t[DMA_CITER] == (remain << 16 | 1U));
			TEST_CHECK(!!(t[DMA_CSR] & layout.done) == done);
			TEST_CHECK(!!dma->irq_bits == (done || remain == count / 2U));
			TEST_CHECK(t[DMA_SADDR] == 0x100 + step % count && t[DMA_DADDR] == 0x4200 + step % count);
			put(layout.cint, 1, 2);
		}
		TEST_CHECK(world.writes == count * 2U && !dma->err);
		end();
	}
	begin();
	setup(2, 1, 1024, layout.start);
	TEST_CHECK(tick() == 1 && dma->tcd[2][DMA_CITER] == 0x03ff0001 && !dma->irq_bits);
	setup(2, 1, 2, layout.start);
	TEST_CHECK(tick() == 1 && !dma->irq_bits);
	end();
}

static void links(void)
{
	/* M03, J01, W05 */
	begin();
	setup(0, 1, 2, layout.start | layout.majorelink | 0x300);
	setup(7, 1, 1, 0);
	setup(3, 1, 1, 0);
	uint32 *t = dma->tcd[0];
	t[DMA_CITER] |= layout.elink | 7U << 25;
	t[DMA_CSR] |= layout.elink | 7U << 25;
	TEST_CHECK(tick() == 1 && world.writes == 2);
	TEST_CHECK(world.addresses[3] == 0x4700 && t[DMA_CITER] == 0x8e010001);
	put(layout.ssrt, 1, 0);
	TEST_CHECK(tick() == 1 && world.writes == 4 && world.addresses[7] == 0x4300);
	TEST_CHECK(t[DMA_CITER] == 0x8e020001 && (t[DMA_CSR] & layout.done));
	uint32 csr = layout.tcd + 28;
	put(csr + 2, 2, 1);
	TEST_CHECK(t[DMA_CSR] & layout.majorelink);
	put(csr, 2, layout.done | layout.esg | layout.majorelink);
	TEST_CHECK(t[DMA_CSR] == 0x10080);
	put(csr, 2, layout.esg | layout.majorelink);
	TEST_CHECK(t[DMA_CSR] == 0x10000);
	put(csr, 2, layout.esg | layout.majorelink | layout.busy | layout.done);
	TEST_CHECK(t[DMA_CSR] == 0x10030);
	put(layout.cdne, 1, layout.command_all);
	TEST_CHECK(!(dma->tcd[3][DMA_CSR] & layout.done) && !(dma->tcd[7][DMA_CSR] & layout.done));
	end();
}

static void descriptor(uint32 address, uint32 source, uint32 next, uint32 flags)
{
	uint32 words[] = {source, 1, 1, 0, 0x4200 + source, 0x10001, next, 0x10000 | flags};
	for (uint32 i = 0; i < COUNT(words); i++) {
		for (uint32 j = 0; j < 4; j++) {
			world.ram[address + 4 * i + j] = (uint8)(words[i] >> (8U * j));
		}
	}
}

static void scatter(void)
{
	/* G01, D02 */
	for (uint32 k = 0; k < 4; k++) {
		begin();
		setup(0, 1, 1, layout.start | layout.esg | layout.intmajor);
		uint32 *t = dma->tcd[0];
		t[DMA_DLASTSGA] = k == 1 ? 0x201 : 0x200;
		descriptor(0x200, 0x120, 0, layout.busy | layout.done | 0x2000);
		if (k == 2) {
			world.fail_read = 5;
		}
		if (k == 3) {
			world.ram[0x207] = 3;
		}
		TEST_CHECK(tick() == 1 && world.writes == 1 && world.high == 1);
		TEST_CHECK(world.reads == (k == 1 ? 1 : k == 2 ? 5 : 9));
		for (uint32 i = 1; i < world.reads; i++) {
			TEST_CHECK(world.addresses[i + 1] == 0x200 + (i - 1) * 4 && world.widths[i + 1] == 4);
		}
		if (k) {
			TEST_CHECK(dma->err == 1 && dma->es == (k == 2 ? layout.sbe : layout.sge));
			TEST_CHECK(t[DMA_CSR] == 0x10092 && t[DMA_SADDR] == 0x101 && t[DMA_DADDR] == 0x4001);
		} else {
			TEST_CHECK(!dma->err && t[DMA_SADDR] == 0x120 && t[DMA_CSR] == 0x10000);
		}
		end();
	}
	begin();
	setup(0, 1, 1, layout.start | layout.esg);
	dma->tcd[0][DMA_DLASTSGA] = 0x200;
	descriptor(0x200, 0x110, 0x220, layout.esg | layout.start);
	descriptor(0x220, 0x120, 0x240, layout.esg | layout.start);
	descriptor(0x240, 0x130, 0, layout.start | layout.intmajor);
	TEST_CHECK(tick() == 1 && world.writes == 4 && world.reads == 28);
	TEST_CHECK(world.ram[0x4330] == 0x31 && world.high == 1 && !dma->err);
	end();
	begin();
	setup(0, 1, 1, layout.start | layout.esg);
	dma->tcd[0][DMA_DLASTSGA] = 0x200;
	descriptor(0x200, 0x110, 0x200, layout.esg | layout.start);
	TEST_CHECK(tick() == 1 && world.writes == 1365 && world.reads == 1365 * 9);
	TEST_CHECK(dma->channel == 0 && dma->left == 1);
	TEST_CHECK(tick() == 1 && world.writes == 2731 && !dma->err);
	end();
	begin();
	setup(0, 4095, 1, layout.start | layout.esg);
	dma->tcd[0][DMA_DLASTSGA] = 0x200;
	descriptor(0x200, 0x100, 0, 0);
	TEST_CHECK(tick() == 1 && world.writes == 4095 && world.reads == 4103);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	end();
	begin();
	setup(0, 4095, 2, layout.start | layout.esg);
	TEST_CHECK(tick() == 1 && world.writes == 4095 && dma->channel == 32);
	TEST_CHECK(dma->tcd[0][DMA_CITER] == 0x10001 && !dma->err);
	end();
	/* A descriptor that is not aligned is not read, so it takes nothing from the share. */
	begin();
	setup(0, 4094, 1, layout.start | layout.esg);
	dma->tcd[0][DMA_DLASTSGA] = 0x210;
	setup(1, 2, 1, layout.start);
	put(layout.cr, 4, layout.grp1pri);
	put(priority_of(0), 1, 9);
	put(priority_of(9), 1, 0);
	TEST_CHECK(tick() == 1 && world.writes == 4094 && dma->es == layout.sge && dma->channel == 1);
	end();
}

static void requests(void)
{
	/* C03, C04, C05, R01, D01 */
	begin();
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	setup(0, 1, 1, layout.dreq);
	setup(15, 1, 1, layout.dreq);
	setup(16, 1, 1, layout.dreq);
	enable(0, 127);
	enable(15, 127);
	enable(16, 127);
	send_request(&world, 127, TRUE);
	send_request(&world, 127, TRUE);
	TEST_CHECK(world.wakes == 8 && world.batches == 8 && !world.reads);
	TEST_CHECK(tick() == 1 && !dma->erq && world.writes == 3);
	TEST_CHECK(world.addresses[1] == 0x5000 && world.addresses[3] == 0x4f00 && world.addresses[5] == 0x4000);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	TEST_CHECK(!athrill_dma_reset(dma));
	enable(0, 127);
	TEST_CHECK(athrill_dma_requests(dma) == 1);
	send_request(&world, 127, FALSE);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	end();
	begin();
	setup(0, 1, 1, layout.start);
	setup(1, 1, 1, 0);
	enable(1, 65);
	world.source = 65;
	world.raise_at = 1;
	world.lower_at = 2;
	TEST_CHECK(tick() == 1 && world.writes == 2 && !athrill_dma_requests(dma));
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	send_request(&world, 65, TRUE);
	world.lower_at = 5;
	TEST_CHECK(tick() == 1 && world.writes == 5 && !athrill_dma_requests(dma));
	TEST_CHECK(dma->tcd[1][DMA_CSR] & layout.done);
	end();
}

static void priority_and_halt(void)
{
	/* C04, C05, E01, E02 */
	begin();
	setup(1, 1, 1, layout.start);
	setup(17, 1, 1, layout.start);
	put(layout.cr, 4, layout.halt | layout.grp0pri);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT && !world.reads);
	put(layout.cr, 4, layout.grp0pri);
	TEST_CHECK(tick() == 1 && world.writes == 2 && world.addresses[1] == 0x4100);
	put(priority_of(1U), 1, 2);
	put(priority_of(2U), 1, 1);
	setup(1, 1, 1, layout.start);
	setup(2, 1, 1, layout.start);
	TEST_CHECK(tick() == 1 && world.addresses[5] == 0x4100 && !dma->err);
	put(priority_of(1U), 1, 1);
	put(layout.cr, 4, layout.grp0pri | layout.hoe);
	setup(1, 1, 1, layout.start);
	setup(2, 1, 1, layout.start);
	TEST_CHECK(tick() == 1 && dma->err == 2 && dma->es == (layout.cpe | 0x100));
	TEST_CHECK(dma->starts == 4 && tick() == ATHRILL_DEVICE_NO_EVENT);
	put(layout.cr, 4, layout.grp1pri);
	TEST_CHECK(tick() == 1 && dma->err == 6 && dma->es == (layout.cpe | 0x200));
	put(priority_of(1U), 1, 2);
	put(layout.ssrt, 1, 1);
	TEST_CHECK(tick() == 1 && world.writes == 5 && dma->err == 6);
	put(layout.cr, 4, layout.hoe);
	setup(1, 1, 1, layout.start);
	setup(17, 1, 1, layout.start);
	TEST_CHECK(tick() == 1 && dma->es == (layout.gpe | 0x100));
	end();
	/* C05 with groups of the same priority: CHPRI decides between all channels. */
	begin();
	put(layout.cr, 4, layout.hoe);
	setup(1, 1, 1, layout.start);
	setup(18, 1, 1, layout.start);
	TEST_CHECK(tick() == 1 && dma->es == (layout.gpe | 0x1200) && dma->starts == 2);
	end();
}

static void restored(void)
{
	/* B01, C01, C03 and C04 */
	begin();
	setup(1, 1, 1, layout.start);
	enable(1, 5);
	send_request(&world, 5, TRUE);
	put(layout.eei, 4, 1);
	put(layout.ears, 4, 42);
	dma->irq_bits = 2;
	dma->err = 1;
	dma->es = layout.nce;
	dma->from = 2;
	dma->to = 3;
	dma->left = 4;
	athrill_dma_irq(dma, FALSE);
	TEST_CHECK(world.high == 0x10002);
	uint32 calls = world.calls;
	TEST_CHECK(!athrill_dma_reset(dma));
	TEST_CHECK(!world.high && world.calls == calls + 2);
	TEST_CHECK(!dma->es && !dma->err && !dma->eei && !dma->irq_bits && !dma->ears && !dma->erq);
	TEST_CHECK(!dma->from && !dma->to && !dma->left && !dma->starts);
	TEST_CHECK(!athrill_dma_requests(dma) && dma->requested[0] == 32);
	TEST_CHECK(!dma->routed[0] && !dma->routes[5]);
	enable(1, 5);
	enable(2, 5);
	enable(1, 6);
	TEST_CHECK(athrill_dma_requests(dma) == 4);
	enable(2, 6);
	TEST_CHECK(!athrill_dma_requests(dma) && dma->routed[0] == 64);
	setup(9, 1, 1, layout.start);
	dma->tcd[9][DMA_CSR] = 0;
	athrill_dma_loaded(dma);
	TEST_CHECK(!dma->starts);
	dma->tcd[9][DMA_CSR] = 0x10001;
	athrill_dma_loaded(dma);
	TEST_CHECK(dma->starts == 512 && tick() == 1 && world.writes == 1);
	end();
}

typedef struct {
	uint32 values[340];
	uint32 pos;
	AthrillStateMode mode;
} State;

static uint64 state_word(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
{
	State *state = context;
	(void)name;
	TEST_CHECK(state->pos < COUNT(state->values));
	uint32 *word = &state->values[state->pos++];
	if (state->mode == ATHRILL_STATE_SAVE) {
		*word = type == ATHRILL_STATE_TYPE_U8 ? *(uint8 *)field : *(uint32 *)field;
	}
	TEST_CHECK(*word <= most);
	if (state->mode == ATHRILL_STATE_LOAD) {
		if (type == ATHRILL_STATE_TYPE_U8) {
			*(uint8 *)field = (uint8)*word;
		} else {
			*(uint32 *)field = *word;
		}
	}
	return *word;
}

static void state_error(void *context, const char *reason)
{
	(void)context;
	fprintf(stderr, "unexpected refusal %s\n", reason);
	TEST_CHECK(FALSE);
}

static void progress(State *state, AthrillStateMode mode)
{
	state->pos = 0;
	state->mode = mode;
	AthrillStateIo io = {ATHRILL_STATE_ABI, sizeof(io), mode, state, state_word, NULL, state_error};
	uint32 channel = ATHRILL_STATE_U32(&io, dma, channel, 32U);
	uint32 left = ATHRILL_STATE_U32(&io, dma, left, UINT32_MAX);
	ATHRILL_STATE_U32(&io, dma, from, UINT32_MAX);
	ATHRILL_STATE_U32(&io, dma, to, UINT32_MAX);
	athrill_dma_state_arrays(dma, &io, channel, left);
	TEST_CHECK(state->pos == 328);
}

static void resume_minor(void)
{
	/* B01, C02 and U12 */
	begin();
	setup(6, 4097, 1, layout.start);
	TEST_CHECK(tick() == 1 && dma->channel == 6 && dma->left == 2);
	State image = {0};
	progress(&image, ATHRILL_STATE_SAVE);
	TEST_CHECK(!athrill_dma_reset(dma));
	progress(&image, ATHRILL_STATE_CHECK);
	TEST_CHECK(dma->channel == 32);
	progress(&image, ATHRILL_STATE_LOAD);
	athrill_dma_loaded(dma);
	TEST_CHECK(tick() == 1 && world.writes == 4097 && dma->channel == 32);
	TEST_CHECK(dma->tcd[6][DMA_SADDR] == 0x1101 && dma->tcd[6][DMA_DADDR] == 0x5601);
	TEST_CHECK(dma->tcd[6][DMA_CSR] & layout.done);
	end();
}

static void deadlines(void)
{
	/* S01, D01, D02, U12 */
	begin();
	setup(0, 4095, 1, layout.start);
	TEST_CHECK(tick() == 1 && world.writes == 4095 && dma->channel == 32);
	TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
	end();
	for (uint32 k = 0; k < 3; k++) {
		begin();
		setup(0, 8193, 1, layout.intmajor);
		enable(0, 1);
		send_request(&world, 1, TRUE);
		TEST_CHECK(tick() == 1 && world.writes == 4095 && dma->left == 4098);
		TEST_CHECK(dma->channel == 0 && dma->tcd[0][DMA_SADDR] == 0x100);
		put(layout.cerq, 1, 0);
		if (k == 1) {
			put(layout.tcd + 28, 2, 0);
			put(layout.tcd + 22, 2, 0);
			TEST_CHECK(dma->tcd[0][DMA_CSR] & layout.busy);
		}
		put(layout.cr, 4, layout.halt | layout.grp1pri);
		TEST_CHECK(tick() == 1 && world.writes == 8191 && dma->left == 2);
		if (k == 2) {
			put(layout.tcd + 6, 2, 0x0202);
		}
		TEST_CHECK(tick() == 1 && world.writes == (k == 2 ? 8192 : 8193));
		TEST_CHECK(dma->channel == 32 && !dma->left && !dma->err && !dma->erq);
		TEST_CHECK(!!dma->irq_bits == (k != 1));
		TEST_CHECK(dma->tcd[0][DMA_CSR] & layout.done);
		put(layout.cint, 1, 0);
		TEST_CHECK(tick() == ATHRILL_DEVICE_NO_EVENT);
		end();
	}
}

int main(void)
{
	lifetime();
	hooks();
	errors();
	bus_errors();
	loops();
	links();
	scatter();
	requests();
	priority_and_halt();
	restored();
	resume_minor();
	deadlines();
	return 0;
}
