/* DesignWare AXI DMA with a peripheral that can change requests within a move.
 * SPDX-License-Identifier: MIT
 */
#include "dw_axi_dmac_world.h"
#include "test_check.h"

#define RAM UINT64_C(0x1234567800000000)
#define PORT UINT64_C(0x8765432100000000)
#define SRC (RAM + 0x100U)
#define DST (RAM + 0x200U)

static Device d = { .channels = 8U, .cells = 1U, .interrupts = 1U, .size = 0xA00U };
static uint8 ram[1024];
static uint32 reads, writes, edges;
static std_bool irq, fifo, full;
static uint8 byte;
static uint32 sizes[32];

static void write_reg(uint32 offset, uint64 value)
{
	TEST_CHECK(model->mmio->write(d.dma, BASE + offset, 8U, value) == 0);
}

static void half(uint32 offset, uint32 value)
{
	TEST_CHECK(model->mmio->write(d.dma, BASE + offset, 4U, value) == 0);
}

static uint64 read_reg(uint32 offset)
{
	uint64 value;

	TEST_CHECK(model->mmio->read(d.dma, BASE + offset, 8U, &value) == 0);
	return value;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	TEST_CHECK(line.value == 17U && irq != level);
	irq = level;
	edges++;
	return 0;
}

static void fifo_requests(void)
{
	TEST_CHECK(request(&d, 63U, !full) == 0);
	TEST_CHECK(request(&d, 0U, full) == 0);
}

static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	(void)context;
	reads++;
	if (fifo && address == PORT) {
		TEST_CHECK(full && size == 1U);
		*(uint8 *)data = byte;
		full = FALSE;
		fifo_requests();
	} else if (address >= RAM && address - RAM <= sizeof(ram) - size) {
		memcpy(data, ram + (address - RAM), size);
	} else {
		return -1;
	}
	return 0;
}

static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	(void)context;
	TEST_CHECK(writes < sizeof(sizes) / sizeof(sizes[0]));
	sizes[writes++] = size;
	if (fifo && address == PORT) {
		TEST_CHECK(!full && size == 1U);
		byte = *(const uint8 *)data;
		full = TRUE;
		fifo_requests();
	} else if (address >= RAM && address - RAM <= sizeof(ram) - size) {
		memcpy(ram + (address - RAM), data, size);
	} else {
		return -1;
	}
	return 0;
}

static const AthrillDeviceTargetOps target = {
	.struct_size = sizeof(target), .irq_set = irq_set, .memory_read = memory_read, .memory_write = memory_write
};

static void reset(void)
{
	write_reg(RESET, 1U);
	TEST_CHECK(!irq && read_reg(RESET) == 0U && read_reg(CFG) == 0U && read_reg(CHEN) == 0U);
	fifo = FALSE;
	full = FALSE;
	reads = 0U;
	writes = 0U;
	edges = 0U;
	TEST_CHECK(request(&d, 0U, FALSE) == 0 && request(&d, 63U, FALSE) == 0);
	memset(ram, 0, sizeof(ram));
	for (uint32 i = 0U; i < 64U; i++) {
		ram[0x100U + i] = i + 1U;
	}
}

static void setup(uint32 n, uint64 src, uint64 dst, uint32 count, uint64 ctl, uint64 cfg)
{
	write_reg(CH(n) + SAR, src);
	write_reg(CH(n) + DAR, dst);
	write_reg(CH(n) + TS, count - 1U);
	write_reg(CH(n) + CTL, ctl);
	write_reg(CH(n) + CONFIG, cfg);
	write_reg(CH(n) + ENABLE, UINT32_MAX);
}

static void parameters(void)
{
	Device bad = d;

	bad.channels = 0U;
	TEST_CHECK(create(&bad, &target, NULL) == -1);
	bad.channels = 9U;
	TEST_CHECK(create(&bad, &target, NULL) == -1);
	bad.channels = 1U;
	bad.size = 0x1FFU;
	TEST_CHECK(create(&bad, &target, NULL) == -1);
	bad.size = 0x200U;
	bad.cells = 2U;
	TEST_CHECK(create(&bad, &target, NULL) == -1);
	bad.cells = 1U;
	bad.interrupts = 0U;
	TEST_CHECK(create(&bad, &target, NULL) == -1);
	bad.interrupts = 2U;
	TEST_CHECK(create(&bad, &target, NULL) == -1);
	bad.interrupts = 1U;
	TEST_CHECK(create(&bad, &target, NULL) == 0);
	model->destroy(bad.dma);
}

static void registers(void)
{
	uint64 value;
	static const uint32 invalid[] = {0U, 1U, 2U, 3U, 5U, 6U, 7U, 16U};

	reset();
	TEST_CHECK(read_reg(0U) == 0U && read_reg(8U) == 0x3130322AU);
	for (uint32 i = 0U; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
		TEST_CHECK(model->mmio->read(d.dma, BASE, invalid[i], &value) == -1);
		TEST_CHECK(model->mmio->write(d.dma, BASE, invalid[i], 0U) == -1);
	}
	TEST_CHECK(model->mmio->read(d.dma, BASE - 4U, 4U, &value) == -1);
	TEST_CHECK(model->mmio->write(d.dma, BASE + d.size, 4U, 0U) == -1);
	TEST_CHECK(model->mmio->read(d.dma, BASE + 4U, 8U, &value) == -1);
	TEST_CHECK(model->mmio->write(d.dma, BASE + 2U, 4U, 0U) == -1);
	TEST_CHECK(request(&d, 64U, TRUE) == -1 && request(&d, UINT32_MAX, FALSE) == -1);
	TEST_CHECK(d.provider->request(d.provider_instance, NULL, TRUE) == -1);
	write_reg(0x38U, UINT64_MAX);
	write_reg(0x40U, UINT64_MAX);
	write_reg(0x48U, UINT64_MAX);
	write_reg(0x50U, UINT64_MAX);
	write_reg(0x60U, UINT64_MAX);
	write_reg(CH(8), UINT64_MAX);
	TEST_CHECK(read_reg(0x38U) == 0U && read_reg(0x40U) == 0x10FU && read_reg(0x48U) == 0x10FU);
	TEST_CHECK(read_reg(0x50U) == 0U && read_reg(0x60U) == 0U && read_reg(CH(8)) == 0U);
	write_reg(CH(7) + TS, UINT64_MAX);
	write_reg(CH(7) + LLP, UINT64_MAX);
	write_reg(CH(7) + CTL, UINT64_MAX);
	write_reg(CH(7) + CONFIG, UINT64_MAX);
	write_reg(CH(7) + ENABLE, UINT64_MAX);
	write_reg(CH(7) + SIGNAL, UINT64_MAX);
	write_reg(CH(7) + FLAGS, UINT64_MAX);
	write_reg(CH(7) + STATUS, UINT64_MAX);
	TEST_CHECK(read_reg(CH(7) + TS) == 0x3FFFFFU && read_reg(CH(7) + LLP) == UINT64_MAX - 63U);
	TEST_CHECK(read_reg(CH(7) + CTL) == UINT64_MAX && read_reg(CH(7) + CONFIG) == UINT64_MAX);
	TEST_CHECK(read_reg(CH(7) + ENABLE) == UINT32_MAX && read_reg(CH(7) + SIGNAL) == UINT32_MAX);
	TEST_CHECK(read_reg(CH(7) + STATUS) == 0U && read_reg(CH(7) + FLAGS) == 0U);
	half(CH(7) + SAR + 4U, 0x12345678U);
	half(CH(7) + SAR, 0x87654321U);
	TEST_CHECK(read_reg(CH(7) + SAR) == UINT64_C(0x1234567887654321));
	TEST_CHECK(model->mmio->read(d.dma, BASE + CH(7) + SAR + 4U, 4U, &value) == 0 && value == 0x12345678U);
	write_reg(CHEN, 0x800080U | (UINT64_C(1) << 39));
	TEST_CHECK(read_reg(CHEN) == 0U);
	half(CHEN, GO(7) | SUSPEND(7));
	TEST_CHECK(read_reg(CHEN) == 0x800080U);
	half(CHEN + 4U, 0x80U);
	TEST_CHECK(read_reg(CHEN) == 0x800080U);
	half(CHEN + 4U, 0x8080U);
	TEST_CHECK(read_reg(CHEN) == 0x800000U);
	write_reg(RESET, 2U);
	TEST_CHECK(read_reg(CH(7) + CTL) == UINT64_MAX);
	write_reg(RESET, 1U);
	TEST_CHECK(read_reg(CHEN) == 0U && read_reg(CH(7) + CTL) == 0U && read_reg(0x40U) == 0U);
}

static void widths(void)
{
	reset();
	setup(0U, SRC, DST, 3U, 0x100U | 0x1000U | 0x3FC000U, TO(63));
	write_reg(CHEN, GO(0));
	TEST_CHECK(reads == 0U);
	write_reg(CFG, 1U);
	TEST_CHECK(reads == 0U);
	TEST_CHECK(request(&d, 63U, TRUE) == 0);
	TEST_CHECK(writes == 2U && sizes[0] == 4U && sizes[1] == 2U);
	TEST_CHECK(read_reg(CH(0) + STATUS) == 3U && read_reg(CH(0) + FLAGS) == 2U);
	TEST_CHECK(memcmp(ram + 0x100U, ram + 0x200U, 6U) == 0);
	setup(1U, SRC, DST, 2U, 0x400U | 0x40U, FROM(63));
	write_reg(CHEN, GO(1));
	TEST_CHECK(writes == 4U && sizes[2] == 16U && sizes[3] == 16U);
	TEST_CHECK(read_reg(CH(1) + DAR) == DST && read_reg(CH(1) + SAR) == SRC + 32U);
	TEST_CHECK(memcmp(ram + 0x110U, ram + 0x200U, 16U) == 0);
	setup(2U, SRC, DST, 3U, 0x210U | 0x2000U, UINT64_C(3) << 35);
	write_reg(CHEN, GO(2));
	TEST_CHECK(writes == 7U && sizes[6] == 4U && read_reg(CH(2) + SAR) == SRC);
	TEST_CHECK(memcmp(ram + 0x100U, ram + 0x208U, 4U) == 0);
}

static void fifo_transfer(void)
{
	reset();
	fifo = TRUE;
	setup(0U, PORT, DST, 12U, 0x10U, FROM(0));
	setup(1U, SRC, PORT, 12U, 0x40U, TO(63));
	write_reg(CHEN, GO(0) | GO(1));
	write_reg(CFG, 1U);
	TEST_CHECK(writes == 0U);
	fifo_requests();
	TEST_CHECK(writes == 24U && !full && read_reg(CHEN) == 0U);
	TEST_CHECK(memcmp(ram + 0x100U, ram + 0x200U, 12U) == 0);
	TEST_CHECK(read_reg(CH(0) + FLAGS) == 2U && read_reg(CH(1) + FLAGS) == 2U);
}

static void interrupts(void)
{
	reset();
	write_reg(CFG, 1U);
	for (uint32 n = 0U; n < 2U; n++) {
		setup(n, SRC, DST, 1U, IOC, 0U);
		write_reg(CH(n) + ENABLE, 1U << n);
		write_reg(CH(n) + SIGNAL, 3U);
	}
	write_reg(CHEN, GO(0) | GO(1));
	TEST_CHECK(read_reg(CH(0) + FLAGS) == 1U && read_reg(CH(1) + FLAGS) == 2U);
	TEST_CHECK(read_reg(INTS) == 3U && !irq);
	write_reg(CFG, 2U);
	TEST_CHECK(irq && edges == 1U);
	write_reg(CH(0) + ENABLE, 0U);
	write_reg(CH(0) + CLEAR, 2U);
	write_reg(CH(1) + SIGNAL, 0U);
	TEST_CHECK(irq && read_reg(INTS) == 1U && read_reg(CH(1) + FLAGS) == 2U);
	write_reg(CH(0) + CLEAR, 1U);
	TEST_CHECK(!irq && edges == 2U);
	write_reg(CH(1) + SIGNAL, 2U);
	TEST_CHECK(irq && edges == 3U);
	write_reg(RESET, 1U);
	TEST_CHECK(!irq && edges == 4U && read_reg(INTS) == 0U);
}

static void list(void)
{
	uint64 items[3][8] = {
		{SRC, DST, 0U, RAM + 0x40U, VALID | IOC},
		{SRC + 1U, DST + 1U, 1U, RAM + 0x80U, VALID},
		{SRC + 3U, DST + 3U, 2U, 0U, VALID | LAST | IOC}
	};

	reset();
	memcpy(ram, items, sizeof(items));
	setup(0U, 0U, 0U, 1U, 0U, 12U);
	write_reg(CH(0) + LLP, RAM | 3U);
	write_reg(CFG, 1U);
	write_reg(CHEN, GO(0));
	TEST_CHECK(reads == 9U && writes == 6U && read_reg(CHEN) == 0U);
	TEST_CHECK(memcmp(ram, items, sizeof(items)) == 0 && memcmp(ram + 0x100U, ram + 0x200U, 6U) == 0);
	TEST_CHECK(read_reg(CH(0) + SAR) == SRC + 6U && read_reg(CH(0) + DAR) == DST + 6U);
	TEST_CHECK(read_reg(CH(0) + CTL) == items[2][4] && read_reg(CH(0) + TS) == 2U);
	TEST_CHECK(read_reg(CH(0) + LLP) == 0U && read_reg(CH(0) + FLAGS) == 3U);
}

static void errors(void)
{
	static const uint64 mode[] = {1U, 8U, UINT64_C(7) << 32, TO(1) | (UINT64_C(1) << 36),
		FROM(1) | (UINT64_C(1) << 35)};
	static const uint64 width[] = {0x500U, 0x3000U};

	reset();
	write_reg(CFG, 1U);
	setup(0U, SRC, DST, 1U, 0U, 3U);
	write_reg(CH(0) + LLP, RAM);
	write_reg(CHEN, GO(0));
	TEST_CHECK(read_reg(CH(0) + FLAGS) == 0x200U && read_reg(CHEN) == 0U);
	write_reg(CH(0) + CLEAR, UINT32_MAX);
	write_reg(CH(0) + LLP, PORT);
	write_reg(CHEN, GO(0));
	TEST_CHECK(read_reg(CH(0) + FLAGS) == 0x200U && read_reg(CHEN) == 0U);
	setup(1U, PORT, DST, 1U, 0U, 0U);
	setup(2U, SRC, PORT, 1U, 0U, 0U);
	write_reg(CHEN, GO(1) | GO(2));
	TEST_CHECK(read_reg(CH(1) + FLAGS) == 0x20U && read_reg(CH(2) + FLAGS) == 0x40U);
	TEST_CHECK(read_reg(CH(2) + SAR) == SRC && read_reg(CHEN) == 0U);
	for (uint32 i = 0U; i < sizeof(mode) / sizeof(mode[0]); i++) {
		setup(3U, SRC, DST, 1U, 0U, mode[i]);
		write_reg(CH(3) + CLEAR, UINT32_MAX);
		write_reg(CHEN, GO(3));
		TEST_CHECK(read_reg(CH(3) + FLAGS) == 0x20U && read_reg(CHEN) == 0U);
	}
	for (uint32 i = 0U; i < sizeof(width) / sizeof(width[0]); i++) {
		setup(4U, SRC, DST, 1U, width[i], 0U);
		write_reg(CH(4) + CLEAR, UINT32_MAX);
		write_reg(CHEN, GO(4));
		TEST_CHECK(read_reg(CH(4) + FLAGS) == 0x20U && read_reg(CHEN) == 0U);
	}
	TEST_CHECK(reads == 4U && writes == 1U);
}

int main(void)
{
	parameters();
	TEST_CHECK(create(&d, &target, NULL) == 0);
	registers();
	widths();
	fifo_transfer();
	interrupts();
	list();
	errors();
	model->destroy(d.dma);
	return 0;
}
