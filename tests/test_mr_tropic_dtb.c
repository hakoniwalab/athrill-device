/*
 * The ESCs of the MR-Tropic (boards/mr-tropic): their pins, the serial port that they answer on, and the schedule
 * that can stop a motor.
 * SPDX-License-Identifier: MIT
 */
#include "libfdt.h"
#include "test_check.h"

#include <stdio.h>
#include <string.h>

#define ESC "/soc/serial@4019c000/dshot-esc"	/* LPUART7, which is /dev/ttyS5 */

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

static int node(const void *blob, const char *path)
{
	int offset = fdt_path_offset(blob, path);

	if (offset < 0) {
		fprintf(stderr, "%s: %s\n", path, fdt_strerror(offset));
	}
	TEST_CHECK(offset >= 0);
	return offset;
}

static uint32_t cell(const void *blob, int offset, const char *name, int index)
{
	int length;
	const fdt32_t *cells = fdt_getprop(blob, offset, name, &length);

	TEST_CHECK(cells != NULL && length > 4 * index);
	return fdt32_to_cpu(cells[index]);
}

static void expect_compatible(const void *blob, int offset, const char *compatible)
{
	const char *value = fdt_getprop(blob, offset, "compatible", NULL);

	TEST_CHECK(value != NULL && strcmp(value, compatible) == 0);
}

static void check(const char *path, const char *source, int aircraft)
{
	static const uint32_t pins[] = {6, 7, 8, 9, 2, 3, 4, 5};	/* outputs 1 to 8 */
	const void *blob = read_dtb(path);
	int esc = node(blob, ESC), fault = node(blob, "/esc-fault"), length, count = 0;
	uint32_t flexio = fdt_get_phandle(blob, node(blob, "/soc/flexio@401ac000"));

	expect_compatible(blob, esc, "athrill,dshot-esc");
	TEST_CHECK(fdt_getprop(blob, esc, "pwms", &length) != NULL && length == 8 * 8);
	for (int i = 0; i < 8; i++) {
		TEST_CHECK(cell(blob, esc, "pwms", 2 * i) == flexio && cell(blob, esc, "pwms", 2 * i + 1) == pins[i]);
	}
	TEST_CHECK(cell(blob, esc, "value-source", 0) == fdt_get_phandle(blob, node(blob, source)));
	TEST_CHECK((fdt_getprop(blob, esc, "athrill,tick-before-value-source", NULL) != NULL) == aircraft);
	expect_compatible(blob, fault, "athrill,esc-fault-schedule");
	TEST_CHECK(cell(blob, esc, "fault-model", 0) == fdt_get_phandle(blob, fault));
	TEST_CHECK(fdt_getprop(blob, fault, "athrill,motor-stop", NULL) == NULL);	/* no motor stops by itself */
	for (int at = 0, depth = 0; at >= 0 && depth >= 0; at = fdt_next_node(blob, at, &depth)) {
		const char *compatible = fdt_getprop(blob, at, "compatible", NULL);
		count += compatible != NULL && strcmp(compatible, "athrill,dshot-esc") == 0;
	}
	TEST_CHECK(count == 1);
}

int main(void)
{
	check(MR_TROPIC_DTB, "/bench-sensor-source", 0);
	check(MR_TROPIC_HAKONIWA_DTB, "/sensor-device", 1);
	puts("MR-Tropic: the ESCs are where PX4 drives and hears them");
	return 0;
}
