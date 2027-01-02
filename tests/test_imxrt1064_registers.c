/*
 * The register blocks of the i.MX RT1064 (boards/mr-tropic/mr-tropic.dtb) against the two tables of
 * boards/nxp-imxrt/README.md: every word of every block keeps what is written to it, except the bits listed here.
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "libfdt.h"
#include "state_check.h"
#include "test_check.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

typedef struct {
	uint32 address, ones, zeros;	/* the bits that always read 1, and 0 */
} Answer;

typedef struct {
	uint32 address, value;
} Start;

static const Answer answers[] = {
	{0x40080000U, 1U << 31, 0U},		/* DCDC: the voltage is there */
	{0x400fc048U, 0U, UINT32_MAX},		/* CCM CDHIPR: a clock is changing */
	{0x400d8000U, 1U << 31, 0U},		/* CCM_ANALOG: the seven PLLs are stable */
	{0x400d8010U, 1U << 31, 0U},
	{0x400d8020U, 1U << 31, 0U},
	{0x400d8030U, 1U << 31, 0U},
	{0x400d8070U, 1U << 31, 0U},
	{0x400d80a0U, 1U << 31, 0U},
	{0x400d80e0U, 1U << 31, 0U},
	{0x400d90a0U, 1U << 31, 0U},		/* USB PHY 1: PLL stable */
	{0x402e0140U, 0U, 1U << 1},		/* USB 1: reset running */
	{0x402e01b0U, 0U, UINT32_MAX},		/* USB 1: endpoints being prepared, emptied */
	{0x402e01b4U, 0U, UINT32_MAX},
	{0x40394014U, 3U, 0U},			/* LPSPI1 to 4 SR: room to send, data received */
	{0x40398014U, 3U, 0U},
	{0x4039c014U, 3U, 0U},
	{0x403a0014U, 3U, 0U},
	{0x402c002cU, 0U, 0xfU << 24},		/* USDHC1: reset running */
	{0x402c0024U, 1U << 3, 0U},		/* USDHC1: clock stable */
};

static const Start starts[] = {
	{0x400d8010U, 0x80003040U},		/* the USB PLL runs, and bit 31 from the table above */
	{0x401f4410U, 0x00000001U},		/* OCOTP: the number of this chip */
	{0x401f4420U, 0x10640000U},
	{0x401f867cU, 0x00000010U},		/* IOMUXC: a pin of the flash inside */
};

static const AthrillDeviceModelOps *const model = &athrill_device_register_block_model;
static const void *blob;
static unsigned answers_seen, starts_seen;

static sint32 get_property(void *c, const char *name, const void **data, uint32 *size)
{
	int length;

	*data = fdt_getprop(blob, (int)(intptr_t)c, name, &length);
	*size = *data != NULL ? (uint32)length : 0U;
	return *data != NULL ? 0 : -1;
}

static sint32 get_u32(void *c, const char *name, uint32 index, uint32 *value)
{
	const void *cells;
	uint32 size;

	if (get_property(c, name, &cells, &size) != 0 || index >= size / 4U) {
		return -1;
	}
	*value = fdt32_to_cpu(((const fdt32_t *)cells)[index]);
	return 0;
}

static sint32 get_reg(void *c, uint32 index, uint64 *address, uint64 *size)
{
	uint32 a, s;

	if (get_u32(c, "reg", 2U * index, &a) != 0 || get_u32(c, "reg", 2U * index + 1U, &s) != 0) {
		return -1;
	}
	*address = a;
	*size = s;
	return 0;
}

static const AthrillDeviceNodeOps node_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceNodeOps),
	get_property, get_u32, NULL, NULL, get_reg
};

static void end_batch(void *target)
{
	(void)target;
}

static const void *read_dtb(const char *path)
{
	static _Alignas(8) char data[65536];
	FILE *file = fopen(path, "rb");

	TEST_CHECK(file != NULL);
	size_t size = fread(data, 1U, sizeof(data), file);
	(void)fclose(file);
	TEST_CHECK(size < sizeof(data) && fdt_check_full(data, size) == 0);
	return data;
}

static void *create(int offset)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .struct_size = sizeof(target), .end_batch = end_batch
	};
	AthrillDeviceNode node = {
		.path = fdt_get_name(blob, offset, NULL), .matched_compatible = "athrill,register-block",
		.ops = &node_ops, .context = (void *)(intptr_t)offset
	};
	AthrillDeviceCreateArgs args = {.target_ops = &target, .node = &node};
	void *block = NULL;

	TEST_CHECK(model->create(&args, &block) == 0 && model->reset(block) == 0);
	return block;
}

static void expect(void *block, uint32 address, uint32 mask, uint32 expected, const char *when)
{
	uint64 value = 0U;

	TEST_CHECK(model->mmio->read(block, address, 4U, &value) == 0);
	if (((uint32)value & mask) != expected) {
		fprintf(stderr, "0x%08" PRIx32 " %s: 0x%08" PRIx32 ", expected 0x%08" PRIx32 "\n",
			address, when, (uint32)value & mask, expected);
		exit(EXIT_FAILURE);
	}
}

static Answer answer_of(uint32 address)
{
	for (unsigned i = 0U; i < COUNT(answers); i++) {
		if (answers[i].address == address) {
			return answers[i];
		}
	}
	return (Answer){address, 0U, 0U};
}

/* The words written: all 0, all ones, then a different one at each address. */
static uint32 written(unsigned round, uint32 address)
{
	return round == 0U ? 0U : round == 1U ? UINT32_MAX : address * 0x9e3779b1U;
}

static void expect_written(void *block, uint32 base, uint32 size, unsigned round, const char *when)
{
	for (uint32 at = base; at - base < size; at += 4U) {
		Answer a = answer_of(at);
		expect(block, at, UINT32_MAX, (written(round, at) | a.ones) & ~a.zeros, when);
	}
}

static void check_after_reset(void *block, uint32 base, uint32 size)
{
	for (unsigned i = 0U; i < COUNT(answers); i++) {
		if (answers[i].address - base < size) {
			expect(block, answers[i].address, answers[i].ones | answers[i].zeros, answers[i].ones, "after reset");
			answers_seen++;
		}
	}
	for (unsigned i = 0U; i < COUNT(starts); i++) {
		if (starts[i].address - base < size) {
			expect(block, starts[i].address, UINT32_MAX, starts[i].value, "after reset");
			starts_seen++;
		}
	}
	/* IOMUXC: the other pins start at 0. */
	for (uint32 at = base; base == 0x401f8000U && at - base < size; at += 4U) {
		expect(block, at, UINT32_MAX, at == 0x401f867cU ? 0x10U : 0U, "after reset");
	}
}

static void check_block(int offset)
{
	void *block = create(offset), *restored = create(offset);
	uint64 base, size;

	for (uint32 i = 0U; get_reg((void *)(intptr_t)offset, i, &base, &size) == 0; i++) {
		check_after_reset(block, (uint32)base, (uint32)size);
		for (unsigned round = 0U; round < 3U; round++) {
			for (uint32 at = 0U; at < size; at += 4U) {
				uint32 address = (uint32)base + at;
				TEST_CHECK(model->mmio->write(block, address, 4U, written(round, address)) == 0);
			}
			expect_written(block, (uint32)base, (uint32)size, round, "after a write");
		}
	}
	state_check(model->state, block, restored);
	model->destroy(block);
	for (uint32 i = 0U; get_reg((void *)(intptr_t)offset, i, &base, &size) == 0; i++) {
		expect_written(restored, (uint32)base, (uint32)size, 2U, "after restore");
	}
	model->destroy(restored);
}

int main(int argc, char **argv)
{
	unsigned blocks = 0U;

	blob = read_dtb(argc > 1 ? argv[1] : MR_TROPIC_DTB);
	for (int at = 0, depth = 0; at >= 0 && depth >= 0; at = fdt_next_node(blob, at, &depth)) {
		const char *compatible = fdt_getprop(blob, at, "compatible", NULL);
		if (compatible != NULL && strcmp(compatible, "athrill,register-block") == 0) {
			check_block(at);
			blocks++;
		}
	}
	TEST_CHECK(answers_seen == COUNT(answers) && starts_seen == COUNT(starts));
	printf("i.MX RT1064 registers: ok, %u blocks\n", blocks);
	return 0;
}
