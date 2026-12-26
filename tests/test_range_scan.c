/*
 * ABI 1.28 scans of a LiDAR (range_scan_provide, get_range_scan) through the
 * runtime (tests/dtb range-scan.dtb, models in tests/test_plugin_range_scan.c):
 * - the reader gets the scans of the node that its value-source names, also
 *   when that node comes later in the tree;
 * - a node whose value-source offers no scans gets none;
 * - an offer without the function, or a second one, is refused;
 * - 1, 0 and -1 of range_scan and the distances arrive as they were given.
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define WINDOWS		8U
#define READER		0x1000U
#define UNWIRED		0x2000U

typedef struct {
	uint64 address[WINDOWS];
	uint64 size[WINDOWS];
	const AthrillDeviceMmioOps *ops[WINDOWS];
	void *instance[WINDOWS];
	uint32 registered;
} TestTarget;

static TestTarget target;

static sint32 mmio_register(void *context, uint64 address, uint64 size,
	const AthrillDeviceMmioOps *ops, void *instance, AthrillDeviceMmioToken *token)
{
	TestTarget *t = context;
	TEST_CHECK(t->registered < WINDOWS);
	t->address[t->registered] = address;
	t->size[t->registered] = size;
	t->ops[t->registered] = ops;
	t->instance[t->registered] = instance;
	t->registered++;
	token->value = t->registered;
	return 0;
}

static void mmio_unregister(void *context, AthrillDeviceMmioToken token)
{
	(void)context;
	(void)token;
}

static sint32 irq_resolve(void *context, const AthrillDeviceSpecifier *spec,
	AthrillDeviceIrqLine *line)
{
	(void)context;
	line->value = spec->cells[0];
	return 0;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool asserted)
{
	(void)context; (void)line; (void)asserted;
	return 0;
}

static std_bool irq_is_active(void *context, AthrillDeviceIrqLine line)
{
	(void)context; (void)line;
	return FALSE;
}

static uint64 time_now(void *context)
{
	(void)context;
	return 0U;
}

static const AthrillDeviceTargetOps target_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceTargetOps),
	.mmio_register = mmio_register,
	.mmio_unregister = mmio_unregister,
	.irq_resolve = irq_resolve,
	.irq_set = irq_set,
	.irq_is_active = irq_is_active,
	.time_now = time_now,
};

static uint32 window(uint64 address)
{
	uint32 i;
	for (i = 0U; i < target.registered; i++) {
		if (address >= target.address[i] && address < target.address[i] + target.size[i]) {
			return i;
		}
	}
	TEST_CHECK(0);
	return 0U;
}

static uint64 rd(uint64 address)
{
	uint32 w = window(address);
	uint64 value = 0U;
	TEST_CHECK(target.ops[w]->read(target.instance[w], address, 4U, &value) == 0);
	return value;
}

static void wr(uint64 address, uint64 value)
{
	uint32 w = window(address);
	TEST_CHECK(target.ops[w]->write(target.instance[w], address, 4U, value) == 0);
}

/* Asks for a scan with room for this number of distances. */
static sint32 scan(uint32 sequence, uint32 capacity)
{
	wr(READER, ((uint64)capacity << 16) | sequence);
	return (sint32)(uint32)rd(READER);
}

int main(int argc, char **argv)
{
	char dtb[1024];
	AthrillDevicePluginPath plugins[2];
	AthrillDeviceBuildOptions options;
	AthrillDeviceRuntime *runtime = NULL;
	uint32 i;

	TEST_CHECK(argc == 2);
	snprintf(dtb, sizeof(dtb), "%s/range-scan.dtb", TEST_DTB_DIR);
	plugins[0].compatible = "vendor,range-source";
	plugins[0].library_path = argv[1];
	plugins[1].compatible = "vendor,range-reader";
	plugins[1].library_path = argv[1];
	memset(&options, 0, sizeof(options));
	options.dtb_path = dtb;
	options.plugins = plugins;
	options.plugin_count = 2U;
	options.maximum_dtb_size = 1024U * 1024U;
	memset(&target, 0, sizeof(target));
	/* the source's own checks of a refused offer are part of the build */
	TEST_CHECK(athrill_device_build(&options, &target_ops, &target, &runtime) == 0);
	TEST_CHECK(runtime != NULL && target.registered == 3U);
	TEST_CHECK(athrill_device_reset(runtime) == 0);

	TEST_CHECK(rd(READER + 8U) == 1U);
	TEST_CHECK(rd(UNWIRED + 8U) == 0U);

	TEST_CHECK(scan(6U, 6U) == 0);
	TEST_CHECK(scan(4U, 6U) == -1);
	TEST_CHECK(scan(5U, 5U) == -1);
	TEST_CHECK(scan(5U, 6U) == 1);
	TEST_CHECK(rd(READER + 4U) == ((2U << 16) | 3U));
	for (i = 0U; i < 6U; i++) {
		TEST_CHECK(rd(READER + 0x10U + 4U * i) == 1000U * (i + 1U));
	}

	athrill_device_destroy(runtime);
	return 0;
}
