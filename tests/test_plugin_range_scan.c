/*
 * Test plugin for the ABI 1.28 scans of a LiDAR (tests/test_range_scan.c):
 *
 * - vendor,range-source: offers one scan, number 5, of 2 rows of 3 distances;
 *   a lower number is gone and a higher one is not there yet.
 * - vendor,range-reader: takes the scans of its value-source. A write of a
 *   number to its register 0 reads that scan with room for the count in bits
 *   16 up; register 0 is the result, 4 the counts (rows in bits 16 up), and
 *   0x10 on are the distances in millimetres. 8: 1 if it has a source.
 *
 * SPDX-License-Identifier: MIT
 */
#include "athrill_device_if.h"
#include <stdlib.h>

#define COLUMNS	3U
#define ROWS	2U
#define RAYS	(COLUMNS * ROWS)

typedef struct {
	uint64 base;
	const AthrillDeviceRangeScanOps *source;
	void *source_instance;
	AthrillDeviceRangeScan scan;
	float32 ranges[RAYS];
	sint32 result;
} TestRange;

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	TestRange *r = calloc(1U, sizeof(*r));
	uint32 base = 0U;

	if (r == NULL || args->node->ops->get_u32(args->node->context, "reg", 0U, &base) != 0) {
		free(r);
		return -1;
	}
	r->base = base;
	*instance = r;
	return 0;
}

static void destroy(void *instance)
{
	free(instance);
}

static sint32 range_scan(void *instance, uint64 sequence, AthrillDeviceRangeScan *scan,
	float32 *ranges, uint32 capacity)
{
	uint32 i;

	(void)instance;
	if (sequence > 5U) {
		return 0;
	}
	if (sequence < 5U || capacity < RAYS) {
		return -1;
	}
	scan->sequence = sequence;
	scan->horizontal_count = COLUMNS;
	scan->vertical_count = ROWS;
	for (i = 0U; i < RAYS; i++) {
		ranges[i] = 1.0f + (float32)i;
	}
	return 1;
}

static const AthrillDeviceRangeScanOps scan_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceRangeScanOps), range_scan
};
static const AthrillDeviceRangeScanOps empty_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceRangeScanOps), NULL
};

/* An offer without the function and a second offer are refused. */
static sint32 source_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	const AthrillDeviceResourceOps *resources = args->resources;

	if (resources->range_scan_provide(args->context, &empty_ops, instance) == 0) {
		return -1;
	}
	if (resources->range_scan_provide(args->context, &scan_ops, instance) != 0) {
		return -1;
	}
	return resources->range_scan_provide(args->context, &scan_ops, instance) == 0 ? -1 : 0;
}

static sint32 reader_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	TestRange *r = instance;

	(void)args->resources->get_range_scan(args->context, "value-source", &r->source, &r->source_instance);
	return 0;
}

static sint32 source_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	(void)instance; (void)address; (void)size;
	*result = 0U;
	return 0;
}

static sint32 source_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	(void)instance; (void)address; (void)size; (void)value;
	return 0;
}

static sint32 reader_read(void *instance, uint64 address, uint32 size, uint64 *result)
{
	const TestRange *r = instance;
	const uint64 offset = address - r->base;

	(void)size;
	*result = 0U;
	if (offset == 0U) {
		*result = (uint32)r->result;
	} else if (offset == 4U) {
		*result = (r->scan.vertical_count << 16) | r->scan.horizontal_count;
	} else if (offset == 8U) {
		*result = r->source != NULL ? 1U : 0U;
	} else if (offset >= 0x10U && offset < 0x10U + 4U * RAYS) {
		*result = (uint64)(r->ranges[(offset - 0x10U) / 4U] * 1000.0f);
	}
	return 0;
}

static sint32 reader_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	TestRange *r = instance;

	(void)size;
	if (address == r->base && r->source != NULL) {
		r->result = r->source->range_scan(r->source_instance, value & 0xffffU, &r->scan,
			r->ranges, (uint32)(value >> 16));
	}
	return 0;
}

static const AthrillDeviceMmioOps source_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), source_read, source_write
};
static const AthrillDeviceMmioOps reader_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), reader_read, reader_write
};

static const AthrillDeviceStateOps source_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "vendor,range-source", 0
};

static const AthrillDeviceModelOps source_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceModelOps),
	"test-range-source", "1", NULL, create, destroy,
	&source_mmio, NULL, NULL, NULL, source_connect, NULL, NULL, NULL, NULL, &source_state
};
static const AthrillDeviceModelOps reader_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceModelOps),
	"test-range-reader", "1", NULL, create, destroy,
	&reader_mmio, NULL, NULL, NULL, reader_connect, NULL, NULL, NULL, NULL
};
static const char *const source_compatibles[] = { "vendor,range-source" };
static const char *const reader_compatibles[] = { "vendor,range-reader" };
static const AthrillDeviceModelRegistration registrations[] = {
	{ source_compatibles, 1U, &source_ops },
	{ reader_compatibles, 1U, &reader_ops },
};

#if defined(__GNUC__)
__attribute__((visibility("default")))
#endif
#ifdef _WIN32
__declspec(dllexport) /* dlsym (GetProcAddress) finds only exported symbols */
#endif
const AthrillDevicePlugin athrill_device_plugin_v1 = {
	ATHRILL_DEVICE_PLUGIN_MAGIC, ATHRILL_DEVICE_ABI_MAJOR,
	ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDevicePlugin),
	"test-plugin-range-scan", "1", registrations, 2U
};
