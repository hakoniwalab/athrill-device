/* docs/design/state/esp32c3-flash.md
 *
 * esp32s3_flash.c includes this file for the ESP32-S3, with ESP32S3 defined.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define BLOCK 65536U
#define SIZE (4U * BLOCK)

#ifdef ESP32S3
#define MODEL athrill_device_esp32s3_flash_model
#define ENTRIES 512U
#define EMPTY 0x4000U
#define ENTRY_VALUES 65536U
#define MOST_REGISTERS 65
#define FREEZE_AT 0x150U
#else
#define MODEL athrill_device_esp32c3_flash_model
#define ENTRIES 128U
#define EMPTY 0x100U
#define ENTRY_VALUES 512U
#define MOST_REGISTERS 45
#define FREEZE_AT 0xccU
#endif
#define WINDOW 0x42000000U
#define SPI1 0x60002000U
#define SPI0 0x60003000U
#define CACHE 0x600c4000U
#define TABLE 0x600c5000U
#define CMD SPI1
#define ADDR (SPI1 + 4U)
#define STATUS (SPI1 + 0x2cU)
#define DATA (SPI1 + 0x58U)
#define USER (SPI1 + 0x18U)
#define USR (1U << 18)
#define WREN (1U << 30)
#define PP (1U << 25)

enum { READ, WRITE, RESET };
enum { BLANK, IMAGE, TOO_LONG };
static const AthrillDeviceModelOps *const model = &MODEL;
static const uint32 bases[] = {SPI1, SPI0, CACHE, TABLE};
static const uint32 id[] = {0xc8, 0x40, 0x12};
static const uint32 size = SIZE, window = WINDOW;
static const uint8 initial[] = {0x12, 0x34, 0x56};
static const uint8 zero[BLOCK];
static const uint8 poison[BLOCK] = {0xa5};

typedef struct {
	void *flash;
	unsigned config;
	std_bool running;
	uint32 writes;
	const uint8 *memory[ENTRIES];
	uint8 *storage[ENTRIES];
} World;

static World *observed, *opening;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *length)
{
	(void)context;
	if (index >= PART_COUNT(bases)) {
		return -1;
	}
	*address = bases[index];
	*length = index == 3 ? 4 * ENTRIES : 1024;
	return 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *length)
{
	World *w = context;

	if (!strcmp(name, "size")) {
		*data = &size;
		*length = sizeof(size);
	} else if (!strcmp(name, "jedec-id")) {
		*data = id;
		*length = sizeof(id);
	} else if (!strcmp(name, "athrill,window")) {
		*data = &window;
		*length = sizeof(window);
	} else if (!strcmp(name, "athrill,flash") && w->config != BLANK) {
		*data = "test";
		*length = 5;
	} else {
		return -1;
	}
	return 0;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	const void *data;
	uint32 length;

	if (property(context, name, &data, &length) || index >= length / 4U) {
		return -1;
	}
	*value = ((const uint32 *)data)[index];
	return 0;
}

static sint32 host_value(void *context, const char *key, const char **value)
{
	World *w = context;
	if (strcmp(key, "DEVICE_CONFIG_FLASH_test")) {
		return -1;
	}
	*value = w->config == TOO_LONG ? TEST_DTB_DIR "/flash-long.bin" : TEST_DTB_DIR "/flash-short.bin";
	return 0;
}

static sint32 write_memory(void *context, uint64 address, const void *data, uint32 length)
{
	World *w = context;
	uint64 offset = address - WINDOW;

	if (offset >= ENTRIES * BLOCK || !length || length > BLOCK - offset % BLOCK) {
		part_fail("invalid window write");
	}
	if (w->running) {
		part_output('m', offset);
		part_output('n', length);
	} else if (length != BLOCK || offset != w->writes * BLOCK) {
		part_fail("expected a whole block at entry %u", w->writes);
	}
	/* Share the immutable zero block across empty entries and resets. */
	uint32 entry = offset / BLOCK;

	/* The first block of all is the model's constant for empty entries: compare it once. */
	static const void *empty;

	if (length == BLOCK && (data == empty || !memcmp(data, zero, BLOCK))) {
		if (!empty) {
			empty = data;
		}
		w->memory[entry] = zero;
	} else {
		if (!w->storage[entry]) {
			w->storage[entry] = malloc(BLOCK);
			if (!w->storage[entry]) {
				part_fail("no memory for a mapped block");
			}
		}
		if (w->memory[entry] != w->storage[entry]) {
			if (length != BLOCK) {
				memcpy(w->storage[entry], w->memory[entry], BLOCK);
			}
			w->memory[entry] = w->storage[entry];
		}
		memcpy(w->storage[entry] + offset % BLOCK, data, length);
	}
	w->writes++;
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node_ops = {
		.struct_size = sizeof(node_ops), .get_reg = get_reg, .get_property = property, .get_u32 = cell
	};
	static const AthrillDeviceTargetOps ops = {
		.struct_size = sizeof(ops), .memory_write = write_memory, .host_value = host_value
	};
	World *w = calloc(1, sizeof(*w));
	AthrillDeviceNode node = {.path = "/flash", .ops = &node_ops, .context = w};
	AthrillDeviceCreateArgs create = {&ops, w, &node};

	if (!w) {
		part_fail("no memory");
	}
	w->config = config;
	for (unsigned i = 0; i < ENTRIES; i++) {
		w->memory[i] = poison;
	}
	if (model->create(&create, &w->flash)) {
		free(w);
		if (config == TOO_LONG) {
			return NULL;
		}
		part_fail("the flash does not start");
	}
	if (model->reset(w->flash) || w->writes != ENTRIES) {
		part_fail("reset did not clear the window");
	}
	w->writes = 0;
	if (restoring) {
		/* The target can have arbitrary contents before the device is loaded. */
		for (unsigned i = 0; i < ENTRIES; i++) {
			w->memory[i] = poison;
		}
		opening = w;
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;

	model->destroy(w->flash);
	for (unsigned i = 0; i < ENTRIES; i++) {
		free(w->storage[i]);
	}
	free(w);
}

static void *instance(void *world)
{
	return ((World *)world)->flash;
}

#define ACCESS(address, length) ((uint32)(address) | ((uint64)(length) << 32))

static uint64 call(void *world, const PartEvent *event, uint64 clock)
{
	World *w = world;
	uint64 value = 0;
	uint32 address = event->a;
	uint32 length = event->a >> 32;
	sint32 result;

	(void)clock;
	observed = w;
	w->running = TRUE;
	if (event->op == READ) {
		result = model->mmio->read(w->flash, address, length, &value);
	} else if (event->op == WRITE) {
		result = model->mmio->write(w->flash, address, length, event->b);
	} else {
		result = model->reset(w->flash);
	}
	w->running = FALSE;
	return result ? UINT64_MAX : value;
}

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) \
	X(W01) X(W02) X(W03) X(W04) X(W05) X(M01) X(M02) X(M03) X(M04) X(M05) X(M06) X(M07) X(M08) \
	X(N01) X(N02) X(N03) X(N04) X(N05) X(N06) X(N07) X(N08) X(N09) X(N10) X(V01) X(V02)
PART_LINES(LINES);

/* F indexes the tables by word address. The order below is only for X. */
static const uint16 offsets[][MOST_REGISTERS] = {
#ifdef ESP32S3
	{
		8, 12, 16, 20, 24, 28, 32, 36, 40, 48, 52, 60, 152, 156, 160, 164, 168, 224, 232, 240, 1020,
	},
	{
		8, 12, 16, 20, 24, 28, 32, 44, 48, 52, 60, 64, 68, 72, 76, 80, 168, 172, 176, 180, 188, 192, 196, 200, 204,
		220, 224, 228, 232, 236, 240, 1020,
	},
	{
		0, 4, 8, 12, 16, 20, 24, 32, 36, 44, 48, 56, 60, 68, 72, 76, 80, 84, 88, 92, 96, 100, 104, 108, 112, 116, 120,
		128, 132, 140, 144, 152, 156, 160, 164, 168, 172, 176, 180, 184, 188, 192, 220, 232, 244, 296, 300, 308, 312,
		316, 320, 324, 328, 332, 336, 340, 344, 348, 352, 356, 384, 388, 392, 396, 1020,
	}
#else
	{8, 12, 20, 24, 28, 32, 36, 40, 52, 60, 152, 156, 160, 164, 168, 192, 220, 1020},
	{8, 12, 16, 20, 24, 28, 32, 44, 52, 60, 84, 168, 172, 176, 180, 220, 224, 1020},
	{0, 4, 8, 12, 16, 20, 24, 32, 36, 44, 48, 56, 60, 68, 72, 76, 80, 84, 88, 92, 96, 120,
		132, 168, 172, 180, 184, 188, 192, 196, 200, 208, 212, 216, 220, 224, 228, 232, 236,
		240, 244, 248, 252, 256, 1020}
#endif
};
static const uint32 masks[][256] = {
#ifdef ESP32S3
	{
		[2] = 0x1fceff8U, [3] = 0xfffU, [4] = 0x80000000U, [5] = 0x80ffffffU, [6] = 0xff00f200U, [7] = 0xfc00003fU,
		[8] = 0xf000ffffU, [9] = 0x3ffU, [10] = 0x3ffU, [12] = 0xffffffffU, [13] = 0xe03U, [15] = 0x1faU,
		[38] = 0xffffU, [39] = 0x3fU, [40] = 0x1ffffU, [41] = 0x7dU, [42] = 0x1eU, [56] = 0x7f7fcfffU, [58] = 0x1U,
		[60] = 0xfU, [255] = 0xfffffffU,
	},
	{
		[2] = 0x1bc63f8U, [3] = 0x40000003U, [4] = 0xfe007fffU, [5] = 0x80ffffffU, [6] = 0x240002c0U,
		[7] = 0xfc00003fU, [8] = 0xf000ffffU, [11] = 0xff0000U, [12] = 0xffffffffU, [13] = 0x780U, [15] = 0x1ffU,
		[16] = 0xfffcfffU, [17] = 0x7fffffU, [18] = 0xf000ffffU, [19] = 0xf000ffffU, [20] = 0x80ffffffU, [42] = 0x1fU,
		[43] = 0x7ffffffU, [44] = 0x3ffffU, [45] = 0x1ffU, [47] = 0x1fU, [48] = 0x7ffffffU, [49] = 0x3ffffU,
		[50] = 0x1ffU, [51] = 0x1ffU, [55] = 0x7f01ffffU, [56] = 0x7f7fffffU, [57] = 0x7f7fffffU, [58] = 0x1U,
		[59] = 0x3U, [60] = 0x14U, [255] = 0xfffffffU,
	},
	{
		[0] = 0x1dU, [1] = 0x3U, [2] = 0x7U, [3] = 0x3U, [4] = 0xffffffffU, [5] = 0xffffffffU, [6] = 0xffffffffU,
		[8] = 0xffffffffU, [9] = 0xffffU, [11] = 0xffffffffU, [12] = 0x7fffffU, [14] = 0xffffffffU, [15] = 0xffffU,
		[17] = 0xffffffffU, [18] = 0xffffU, [19] = 0x3f7U, [20] = 0xffffffffU, [21] = 0x7ffffffU, [22] = 0xffffffffU,
		[23] = 0x7ffffffU, [24] = 0xfU, [25] = 0x3U, [26] = 0x7U, [27] = 0x3U, [28] = 0xffffffffU, [29] = 0xffffffffU,
		[30] = 0xffffffffU, [32] = 0xffffffffU, [33] = 0xffffU, [35] = 0xffffffffU, [36] = 0x7fffffU,
		[38] = 0xffffffffU, [39] = 0xffffU, [40] = 0x3f7U, [41] = 0xffffffffU, [42] = 0x7ffffffU, [43] = 0xffffffffU,
		[44] = 0x7ffffffU, [45] = 0xffffffffU, [46] = 0xffffffffU, [47] = 0xffffffffU, [48] = 0xffffffffU,
		[55] = 0x1ffU, [58] = 0x1fU, [61] = 0x1fU, [74] = 0x3U, [75] = 0x7U, [77] = 0x3U, [78] = 0x7U, [79] = 0x1U,
		[80] = 0x12U, [81] = 0x12U, [82] = 0xffffffU, [83] = 0x7U, [84] = 0x3U, [85] = 0x3U, [86] = 0x1U, [87] = 0x1U,
		[88] = 0x1U, [89] = 0x1U, [96] = 0x3U, [97] = 0x7U, [98] = 0xffffffffU, [99] = 0xffffffffU,
		[255] = 0xfffffffU,
	}
#else
	{[2] = 0x1fced88, [3] = 0xfff, [5] = 0x80ffffff, [6] = 0xff00f200, [7] = 0xfc00003f,
		[8] = 0xf000ffff, [9] = 0x3ff, [10] = 0x3ff, [13] = 0x603, [15] = 0x1fa,
		[38] = 0xfffe, [39] = UINT32_MAX, [40] = UINT32_MAX, [41] = 255, [42] = 30,
		[48] = 31, [55] = 1, [255] = 0xfffffff},
	{[2] = 0x1bc6188, [3] = 3, [4] = 0x7e0003ff, [5] = 0x80ffffff, [6] = 0x240002c0,
		[7] = 0xfc00003f, [8] = 0xf000ffff, [11] = 0xff0000, [13] = 0x678, [15] = 0x1ff,
		[21] = 0xf80, [42] = 31, [43] = 255, [44] = 255, [45] = 15, [55] = 1, [56] = 3,
		[255] = 0xfffffff},
	{1, 3, 7, 3, UINT32_MAX, UINT32_MAX, UINT32_MAX, [8] = UINT32_MAX, [9] = 65535,
		[11] = UINT32_MAX, [12] = 0x7fffff, [14] = UINT32_MAX, [15] = 65535,
		[17] = UINT32_MAX, [18] = 0x7ffffff, [19] = UINT32_MAX, [20] = 0x7ffffff,
		[21] = UINT32_MAX, [22] = UINT32_MAX, [23] = UINT32_MAX, [24] = UINT32_MAX,
		[30] = 0x1a3, [33] = 63, [42] = 1, [43] = 7, [45] = 3, [46] = 7, [47] = 2, [48] = 2,
		[49] = 15, [50] = 7, [52] = 1, [53] = 1, [54] = 1, [55] = 4095, [56] = 4095,
		[57] = 4095, [58] = 255, [59] = 1, [60] = 4095, [61] = 4095, [62] = 4095,
		[63] = 15, [64] = 1, [255] = 0xfffffff}
#endif
};
static const uint32 resets[][256] = {
#ifdef ESP32S3
	{
		[2] = 0x2ca000U, [3] = 0xffcU, [5] = 0x30103U, [6] = 0x80000000U, [7] = 0x5c000007U, [8] = 0x70000000U,
		[13] = 0x2U, [38] = 0x14U, [40] = 0xeaf4U, [56] = 0x20U, [58] = 0x1U, [255] = 0x2101040U,
	},
	{
		[2] = 0x2c2000U, [4] = 0x2c21U, [5] = 0x30103U, [7] = 0x5c000007U, [8] = 0x70000000U, [16] = 0x55c070U,
		[20] = 0x30103U, [51] = 0xaU, [55] = 0xb084U, [56] = 0x3020U, [57] = 0x3020U, [58] = 0x1U, [255] = 0x2101040U,
	},
	{
		[1] = 0x3U, [2] = 0x5U, [19] = 0x8U, [25] = 0x3U, [26] = 0x5U, [40] = 0x8U, [45] = 0x44000000U,
		[46] = 0x47ffffffU, [75] = 0x5U, [78] = 0x7U, [83] = 0x7U, [84] = 0x4U, [85] = 0x4U, [86] = 0x1U, [87] = 0x1U,
		[89] = 0x1U, [255] = 0x2012310U,
	}
#else
	{[2] = 0x2ca000, [3] = 0xffc, [5] = 0x30103, [6] = 0x80000000, [7] = 0x5c000007,
		[8] = 0x70000000, [13] = 2, [38] = 20, [39] = 0x8002000, [40] = 0x5757a,
		[55] = 1, [255] = 0x2007170},
	{[2] = 0x2c2000, [4] = 0x21, [5] = 0x30103, [7] = 0x5c000007, [8] = 0x70000000,
		[21] = 0x200, [42] = 1, [55] = 1, [255] = 0x2007130},
	{[1] = 3, [2] = 5, [21] = 0x42000000, [22] = 0x427fffff, [23] = 0x3c000000,
		[24] = 0x3c7fffff, [43] = 5, [46] = 7, [50] = 7, [52] = 1, [56] = 2048,
		[57] = 2048, [58] = 255, [61] = 2048, [62] = 2048, [63] = 15, [64] = 1, [255] = 0x2007160}
#endif
};

typedef struct {
	uint8 mem[SIZE], sr[3];
	uint32 addr, status, w[16], k[3][256];
#ifndef ESP32S3
	uint32 autoload, freeze;
#endif
	uint16 map[ENTRIES];
} F;

static void show(unsigned i)
{
	L(V01);
	part_output('m', i * BLOCK);
	part_output('n', BLOCK);
}

static void reset(F *f)
{
	L(Z01);
	f->sr[0] &= 0xfd;
	f->addr = 0;
	f->status = 0;
	memset(f->w, 0, sizeof(f->w));
	memcpy(f->k, resets, sizeof(resets));
#ifndef ESP32S3
	f->autoload = 0;
	f->freeze = 0;
#endif
	for (unsigned i = 0; i < ENTRIES; i++) {
		f->map[i] = EMPTY;
		show(i);
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;

	memset(f->mem, 255, SIZE);
	if (config == IMAGE) {
		memcpy(f->mem, initial, sizeof(initial));
	}
	reset(f);
}

/* Compare the two images in command order, including a wrap to the same page. */
static void differences(const F *f, const uint8 *before, uint32 start, uint32 length)
{
	L(V02);
	for (uint32 i = start; i < start + length;) {
		if (before[i] == f->mem[i]) {
			i++;
			continue;
		}
		uint32 first = i;

		while (i < start + length && before[i] != f->mem[i]) {
			i++;
		}
		for (unsigned entry = 0; entry < ENTRIES; entry++) {
			uint32 from = f->map[entry] * BLOCK;
			uint32 to = from + BLOCK;

			if (first < to && i > from) {
				uint32 low = first > from ? first : from;
				uint32 high = i < to ? i : to;

				part_output('m', entry * BLOCK + low - from);
				part_output('n', high - low);
			}
		}
	}
}

static void change(F *f, unsigned op, uint32 at, const uint8 *out, uint32 sent)
{
	uint8 before[SIZE];
	uint32 length;

	memcpy(before, f->mem, SIZE);
	if (op == 2 || op == 0x32) {
		L(N04);
		uint32 page = at / 256 * 256;

		for (unsigned n = 0; n < sent; n++) {
			f->mem[page + (at + n) % 256] &= out[n];
		}
		uint32 first = 256 - at % 256;

		differences(f, before, at, sent < first ? sent : first);
		if (sent > first) {
			differences(f, before, page, sent - first);
		}
		return;
	}
	if (op == 0x60 || op == 0xc7) {
		L(N06);
		length = SIZE;
	} else {
		L(N05);
		length = op == 0x20 ? 4096 : op == 0x52 ? 32768 : 65536;
	}
	uint32 start = at / length * length;

	memset(f->mem + start, 255, length);
	differences(f, before, start, length);
}

static void nor(F *f, unsigned op, uint32 at, const uint8 *out, uint32 sent, uint8 *in, uint32 received)
{
	L(N01);
	memset(in, 255, received);
	at %= SIZE;
	switch (op) {
	case 6:
		L(N02);
		f->sr[0] |= 2;
		return;
	case 4:
		L(N03);
		f->sr[0] &= 0xfd;
		return;
	case 0x05:
	case 0x35:
	case 0x15:
		L(N08);
		for (unsigned i = 0; i < received; i++) {
			in[i] = f->sr[op == 5 ? 0 : op == 0x35 ? 1 : 2];
		}
		return;
	case 0x9f:
		L(N08);
		for (unsigned i = 0; i < received && i < 3; i++) {
			in[i] = id[i];
		}
		return;
	case 0x03:
	case 0x0b:
	case 0x3b:
	case 0x6b:
	case 0xbb:
	case 0xeb:
		L(N09);
		for (unsigned i = 0; i < received; i++) {
			in[i] = f->mem[(at + i) % SIZE];
		}
		return;
	case 0x4b:
		L(N09);
		memset(in, 0, received);
		return;
	case 0x5a:
		L(N09);
		return;
	case 0xb9:
	case 0xab:
	case 0x66:
	case 0x99:
	case 0x50:
		L(N10);
		if (op == 0xab && received) {
			in[0] = id[2] - 1;
		}
		if (op == 0x50) {
			f->sr[0] |= 2;
		}
		return;
	default:
		break;
	}
	if (!(f->sr[0] & 2)) {
		return;
	}
	switch (op) {
	case 2:
	case 0x32:
	case 0x20:
	case 0x52:
	case 0xd8:
	case 0x60:
	case 0xc7:
		change(f, op, at, out, sent);
		break;
	case 1:
	case 0x31:
	case 0x11:
		L(N07);
		if (sent && op == 1) {
			f->sr[0] = out[0] & 252;
			if (sent >= 2) {
				f->sr[1] = out[1];
			}
		} else if (sent) {
			f->sr[op == 0x31 ? 1 : 2] = out[0];
		}
		break;
	default:
		return;
	}
	f->sr[0] &= 0xfd;
}

static uint32 bits(uint32 v, unsigned high, unsigned low)
{
	return (v >> low) % (1U << (high - low + 1));
}

static void command(F *f, uint32 v)
{
	uint32 at = f->addr % 0x1000000;
	uint32 count = f->addr / 0x1000000;
	uint32 sent = 0, received = 0, tail = 0, tx = 0, rx = 0;
	uint8 out[64], in[64];
	unsigned op = 0;
	std_bool enabled = TRUE;

	L(M01);
	if (count > 64) {
		count = 64;
	}
	if (v >= 0x80000000U) {
		L(M02);
		op = 3;
		received = count;
	} else if (v >= 0x08000000U) {
		L(M03);
		if (v >= 0x40000000U) {
			op = 6;
		} else if (v >= 0x20000000U) {
			op = 4;
		} else if (v >= 0x10000000U) {
			f->w[0] = id[0] + 256 * id[1] + 65536 * id[2];
			return;
		} else {
			f->status = f->status / 65536 * 65536 + f->sr[0];
			return;
		}
	} else if (v >= 0x04000000U) {
		L(M04);
		out[0] = f->status % 256;
		out[1] = f->status / 256;
		nor(f, 1, 0, out, 1 + bits(f->k[0][2], 22, 22), in, 0);
		return;
	} else if (v >= 0x02000000U) {
		L(M05);
		op = 2;
		sent = count;
	} else if (v >= 0x00080000U) {
		L(M06);
		if (v < 0x00400000U) {
			return;
		}
		op = v >= 0x01000000U ? 0x20 : v >= 0x00800000U ? 0x52 : 0x60;
	} else if (v >= USR) {
		L(M07);
		uint32 user = f->k[0][6];
		uint32 width = 1 + bits(f->k[0][7], 31, 26);

		enabled = bits(user, 31, 31);
		op = f->k[0][8] % 256;
		at = 0;
		if (bits(user, 30, 30)) {
			if (width > 32) {
				width = 32;
			}
			at = f->addr % (1ULL << width);
			if (width > 24) {
				at /= 1U << (width - 24);
			}
		}
		tx = 32 * bits(user, 25, 25);
		rx = 32 * bits(user, 24, 24);
		if (bits(user, 27, 27)) {
			sent = (f->k[0][9] % 1024 + 1) / 8;
			if (sent + tx > 64) {
				sent = 64 - tx;
			}
		}
		if (bits(user, 28, 28)) {
			uint32 length = f->k[0][10] % 1024 + 1;

			if (length > (64 - rx) * 8) {
				length = (64 - rx) * 8;
			}
			received = (length + 7) / 8;
			tail = length % 8;
		}
	} else {
		if (v >= 0x20000) {
			L(M08);
		}
		return;
	}
	for (unsigned i = 0; i < sent; i++) {
		unsigned n = i + tx;

		out[i] = f->w[n / 4] >> (n % 4 * 8);
	}
	if (enabled) {
		nor(f, op, at, out, sent, in, received);
	} else {
		memset(in, 255, received);
	}
	if (tail) {
		in[received - 1] %= 1U << tail;
	}
	for (unsigned i = 0; i < received; i++) {
		unsigned n = i + rx;
		uint32 scale = 1U << (n % 4 * 8);

		f->w[n / 4] += (in[i] - (f->w[n / 4] / scale % 256)) * scale;
	}
}

static uint32 read(F *f, unsigned bank, unsigned word)
{
	if (bank == 3) {
		L(Q05);
		return f->map[word];
	}
	if (!bank) {
		if (!word) {
			L(Q01);
			return 0;
		}
		if (word == 1 || word == 11 || (word >= 22 && word < 38) || word == 50 || word == 51) {
			L(Q02);
			if (word == 1) {
				return f->addr;
			}
			if (word == 11) {
				return f->status;
			}
			return word < 38 ? f->w[word - 22] : 0;
		}
	}
	if (bank == 2) {
#ifdef ESP32S3
		/* Bits of locks, syncs, loads, freezes and the state of the caches */
		uint32 done = word == 7 || word == 31 ? 4 : word == 10 || word == 19 || word == 40 ? 8 :
			word == 13 || word == 16 || word == 34 || word == 37 ? 2 : word == 76 ? 0x1001 : 0;

		if (done) {
			L(Q03);
			return f->k[2][word] | done;
		}
		if (word == 84 || word == 85) {
			L(Q04);
			return f->k[2][word] | (4 * (f->k[2][word] % 2));
		}
#else
		if (word == 7 || word == 10 || word == 13 || word == 44) {
			L(Q03);
			return word == 7 ? 4 : word == 44 ? 1 : 2;
		}
		if (word == 16 || word == 51) {
			L(Q04);
			return word == 16 ? f->autoload + 8 : f->freeze + 4 * (f->freeze % 2);
		}
#endif
	}
	if (masks[bank][word]) {
		L(Q02);
		return f->k[bank][word];
	}
	L(Q06);
	return 0;
}

static void write(F *f, unsigned bank, unsigned word, uint32 v)
{
	if (bank == 3) {
		L(W04);
		if (f->map[word] != v % ENTRY_VALUES) {
			f->map[word] = v % ENTRY_VALUES;
			show(word);
		}
	} else if (!bank && (word == 1 || word == 11 || (word >= 22 && word < 38))) {
		L(W01);
		if (word == 1) {
			f->addr = v;
		} else if (word == 11) {
			f->status = v;
		} else {
			f->w[word - 22] = v;
		}
	} else if (masks[bank][word]) {
#ifdef ESP32S3
		if (bank == 2 && (word == 84 || word == 85)) {
			L(W03);
		}
#endif
		L(W02);
		f->k[bank][word] = v & masks[bank][word];
#ifndef ESP32S3
	} else if (bank == 2 && (word == 16 || word == 51)) {
		L(W03);
		if (word == 16) {
			f->autoload = v & 0x77;
		} else {
			f->freeze = v % 4;
		}
#endif
	} else {
		L(W05);
		if (!bank && !word) {
			command(f, v);
		}
	}
}

static uint64 formula(void *context, const PartEvent *event, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 address = event->a;

	(void)clock;
	(void)known;
	if (event->op == RESET) {
		reset(f);
		return 0;
	}
	if (event->a >> 32 == 4 && address % 4 == 0) {
		for (unsigned bank = 0; bank < 4; bank++) {
			uint32 word = (address - bases[bank]) / 4;

			if (word < (bank == 3 ? ENTRIES : 256U)) {
				if (event->op == READ) {
					return read(f, bank, word);
				}
				write(f, bank, word, event->b);
				return 0;
			}
		}
	}
	L(A01);
	return UINT64_MAX;
}

static void x(const void *context, PartX *to)
{
	static const char *const names[] = {"k1", "k0", "kc"};
	static const unsigned counts[] = {
#ifdef ESP32S3
		21, 32, 65
#else
		18, 18, 45
#endif
	};
	const F *f = context;

	part_x_bytes(to, "chip.mem", f->mem, SIZE);
	for (unsigned i = 0; i < 3; i++) {
		part_x(to, "chip.sr", f->sr[i]);
	}
	part_x(to, "addr", f->addr);
	part_x(to, "status", f->status);
	for (unsigned i = 0; i < 16; i++) {
		part_x(to, "w", f->w[i]);
	}
	for (unsigned bank = 0; bank < 3; bank++) {
		for (unsigned i = 0; i < counts[bank]; i++) {
			part_x(to, names[bank], f->k[bank][offsets[bank][i] / 4]);
		}
	}
#ifndef ESP32S3
	part_x(to, "autoload", f->autoload);
	part_x(to, "freeze", f->freeze);
#endif
	for (unsigned i = 0; i < ENTRIES; i++) {
		part_x(to, "map", f->map[i]);
	}
}

static std_bool matches(const World *w, const F *f, unsigned entry, uint32 map)
{
	const uint8 *expected = map < 4 ? f->mem + map * BLOCK : zero;

	return w->memory[entry] == expected || !memcmp(w->memory[entry], expected, BLOCK);
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;

	(void)clock;
	PART_CHECK(!(part_value(saved, "chip.sr[0]") & 1), "C01");
	for (unsigned i = 0; i < ENTRIES; i++) {
		char name[16];

		snprintf(name, sizeof(name), "map[%u]", i);
		PART_CHECK(matches(observed, f, i, part_value(saved, name)), "C02");
	}
}

static void restored(void *context, void *unbroken)
{
	const F *f = context;

	(void)unbroken;
	if (opening->writes != ENTRIES) {
		part_fail("restore wrote %u blocks", opening->writes);
	}
	for (unsigned i = 0; i < ENTRIES; i++) {
		if (!matches(opening, f, i, f->map[i])) {
			part_fail("restored window differs at entry %u", i);
		}
	}
}

static std_bool mapped(const void *context)
{
	const F *f = context;

	return f->map[0] == 0;
}

static const PartBad bad[] = {
	{"C01", "chip.sr[0]", 1, mapped},
#ifdef ESP32S3
	{"C02", "map", EMPTY, mapped}
#else
	{"C02", "map[0]", EMPTY, mapped}
#endif
};

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static std_bool every_step(const void *context, const PartEvent *event, uint64 clock)
{
	(void)context;
	(void)event;
	(void)clock;
	return TRUE;
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 commands[] = {WREN, WREN, PP, PP, 0x01000000, 0x80000000, 0x04000000, USR, USR};
	static const uint32 opcodes[] = {1, 3, 6, 0x32, 0x31, 0x9f, 0xeb, 0xd8, 0x15, 0x50, 0xab};
	static const uint32 flags[] = {0xd8000000, 0xc8000000, 0x93000000, 0xf9000000, 0x80000000};
	uint32 choice = part_random(random, 100);
	uint32 value = part_random(random, UINT32_MAX);
	uint32 address;

	(void)context;
	if (choice < 17) {
		address = TABLE + 4 * part_random(random, ENTRIES);
		value = part_random(random, 6);
	} else if (choice < 30) {
		address = ADDR;
		value = (value & 0xff03ffffU) | 0xf0;
	} else if (choice < 43) {
		address = DATA + 4 * part_random(random, 16);
	} else if (choice < 60) {
		address = CMD;
		value = PART_PICK(random, commands);
	} else if (choice < 68) {
		address = USER;
		value = PART_PICK(random, flags);
	} else if (choice < 76) {
		address = USER + 8;
		value = PART_PICK(random, opcodes);
	} else if (choice < 84) {
		address = USER + 4 * (1 + part_random(random, 4));
	} else if (choice < 98) {
		address = bases[part_random(random, 4)];
		address += 4 * part_random(random, 256);
		return (PartEvent){part_random(random, 2), ACCESS(address, 4), value};
	} else {
		return (PartEvent){RESET, 0, 0};
	}
	return (PartEvent){WRITE, ACCESS(address, 4), value};
}

#define W(addr, value) {0, {WRITE, ACCESS(addr, 4), value}, 0, NULL}
#define R(addr, value) {0, {READ, ACCESS(addr, 4), 0}, value, ""}
#define BAD(op, addr, length) {0, {op, ACCESS(addr, length), 1}, -1, ""}
#define C(bits) W(CMD, bits)
#define OP(code) W(USER + 8, code), C(USR)
#define TX(bytes) W(USER + 12, (bytes) * 8 - 1)
#define RX(bytes) W(USER + 16, (bytes) * 8 - 1)
#define CLEAR {0, {RESET, 0, 0}, 0, NULL}

/* F01 and F02 cover the gaps as well as the registers. */
#define REGISTERS (3 * 256 + ENTRIES)
static PartStep f01[REGISTERS], f02[2 * REGISTERS], map_entries[2 * ENTRIES];
#ifdef ESP32S3
static PartStep clear_registers[236];
#else
static PartStep clear_registers[162];
#endif

static void register_scripts(void)
{
	unsigned n = 0;
	unsigned used = 0;

	for (unsigned i = 0; i < ENTRIES; i++) {
		map_entries[2 * i] = (PartStep)W(TABLE + i * 4, EMPTY + 1);
		map_entries[2 * i + 1] = (PartStep)R(TABLE + i * 4, EMPTY + 1);
	}
	/* Some registers reset with every writable bit set. Exercise the other
	 * value too so that restoring the reset value makes a difference. */
	for (unsigned bank = 0; bank < 3; bank++) {
		for (unsigned i = 0; i < 256; i++) {
			if (masks[bank][i]) {
				uint32 address = bases[bank] + i * 4;

				clear_registers[used++] = (PartStep)W(address, 0);
				#ifdef ESP32S3
				clear_registers[used++] = (PartStep)R(address, bank == 2 && (i == 19 || i == 40) ? 8 : 0);
#else
				clear_registers[used++] = (PartStep)R(address, 0);
#endif
			}
		}
	}

	for (unsigned bank = 0; bank < 4; bank++) {
		for (unsigned i = 0; i < (bank == 3 ? ENTRIES : 256U); i++) {
			uint32 address = bases[bank] + i * 4;
			uint32 initial_value = bank == 3 ? EMPTY : resets[bank][i];
			uint32 all = bank == 3 ? ENTRY_VALUES - 1 : masks[bank][i];

			if (bank == 0 && (i == 1 || i == 11 || (i >= 22 && i < 38))) {
				all = UINT32_MAX;
			}
#ifdef ESP32S3
			if (bank == 2) {
				static const uint8 done[256] = {
					[7] = 4, [10] = 8, [13] = 2, [16] = 2, [19] = 8, [31] = 4, [34] = 2, [37] = 2, [40] = 8
				};
				uint32 ones = i == 76 ? 0x1001 : done[i];

				initial_value |= ones;
				all |= ones;
				if (i == 84 || i == 85) {	/* frozen at once */
					all = 7;
				}
			}
#else
			if (bank == 2) {
				switch (i) {
				case 7:
					initial_value = all = 4;
					break;
				case 10:
				case 13:
					initial_value = all = 2;
					break;
				case 16:
					initial_value = 8;
					all = 0x7f;
					break;
				case 44:
					initial_value = all = 1;
					break;
				case 51:
					all = 7;
					break;
				}
			}
#endif
			f01[n] = (PartStep)R(address, initial_value);
			f02[2 * n] = (PartStep)W(address, UINT32_MAX);
			f02[2 * n + 1] = (PartStep)R(address, all);
			n++;
		}
	}
}

static const PartStep invalid[] = {
	BAD(READ, SPI1, 0), BAD(WRITE, SPI0, 1), BAD(READ, CACHE, 2), BAD(WRITE, TABLE, 8),
	BAD(READ, SPI1 + 1, 4), BAD(WRITE, SPI0 + 2, 4), BAD(READ, CACHE + 3, 4),
	BAD(WRITE, SPI1 - 4, 4), BAD(READ, SPI1 + 0x400, 4), BAD(WRITE, SPI0 + 0x400, 4),
	BAD(READ, CACHE + 0x400, 4), BAD(WRITE, TABLE + 4 * ENTRIES, 4), BAD(READ, WINDOW, 4)
};

static const PartStep f03[] = {
#ifdef ESP32S3
	C(0x10000000), R(CMD, 0), W(CACHE + 0x28, 1), R(CACHE + 0x28, 8), W(CACHE + 0x1c, 3), R(CACHE + 0x1c, 4),
	W(CACHE + 0x34, 1), R(CACHE + 0x34, 2), W(CACHE + 0x40, 1), R(CACHE + 0x40, 2),
	W(CACHE + 0x4c, 4), R(CACHE + 0x4c, 12), W(CACHE + 0x7c, 3), R(CACHE + 0x7c, 4),
	W(CACHE + 0x88, 1), R(CACHE + 0x88, 2), W(CACHE + 0x94, 1), R(CACHE + 0x94, 2),
	W(CACHE + 0xa0, 4), R(CACHE + 0xa0, 12), R(CACHE + 0x130, 0x1001),
	W(CACHE + 0x150, 1), R(CACHE + 0x150, 5), W(CACHE + 0x150, 2), R(CACHE + 0x150, 2),
	W(CACHE + 0x154, 1), R(CACHE + 0x154, 5), R(CACHE + 0x150, 2)
#else
	C(0x10000000), R(CMD, 0), W(CACHE + 0x28, 1), R(CACHE + 0x28, 2),
	W(CACHE + 0x34, 1), R(CACHE + 0x34, 2), W(CACHE + 0x1c, 3), R(CACHE + 0x1c, 4),
	W(CACHE + 0x40, 1), R(CACHE + 0x40, 9), W(CACHE + 0xcc, 1), R(CACHE + 0xcc, 5),
	W(CACHE + 0xcc, 2), R(CACHE + 0xcc, 2), R(CACHE + 0xb0, 1)
#endif
};

static const PartStep f04[] = {
	W(STATUS, 0x1234ffff), C(0x10000000), R(DATA, 0x1240c8), C(WREN | 0x20000000),
	C(0x08000000), R(STATUS, 0x12340002), C(0x20000000), C(0x08000000), R(STATUS, 0x12340000),
	W(USER, 0x90000000), RX(5), OP(0x9f), R(DATA, 0xff1240c8), R(DATA + 4, 255),
	W(USER, 0x80000000), OP(6), W(USER, 0x90000000), OP(5), R(DATA, 0x02020202),
	W(USER, 0x80000000), OP(4), W(USER, 0x90000000), OP(5), R(DATA, 0)
};

static const PartStep f05[] = {
	W(ADDR, 0x01000000), C(0x80000000), R(DATA, 0x12), W(ADDR, 0x04000000), C(0x80000000),
	R(DATA, 0xff563412), W(ADDR, 0x0503fffe), C(0x80000000), R(DATA, 0x3412ffff), R(DATA + 4, 0x56),
	W(ADDR, 0x400000fe), C(0x80000000), R(DATA, UINT32_MAX), R(DATA + 60, UINT32_MAX),
	W(USER, 0xd0000000), W(ADDR, 0), RX(1), OP(3), R(DATA, 0xffffff12),
	RX(4), OP(0x0b), R(DATA, 0xff563412), W(ADDR, 0x3fffe), RX(5), OP(0x3b),
	R(DATA, 0x3412ffff), R(DATA + 4, 0xffffff56), W(ADDR, 0xff), RX(64), OP(0xbb),
	R(DATA, UINT32_MAX), R(DATA + 60, UINT32_MAX), OP(0x6b), OP(0xeb),
	W(ADDR, 0x00000000), C(0x80000000), R(DATA, UINT32_MAX)
};

static const PartStep f06[] = {
	W(ADDR, 0x040001fe), W(DATA, 0x11223344), C(PP), W(TABLE, 0), C(WREN), C(PP),
	W(DATA, UINT32_MAX), C(WREN), C(PP), C(0x80000000), R(DATA, 0xffff3344),
	W(ADDR, 0x020001fe), C(0x80000000), R(DATA, 0xffff3344), W(ADDR, 0x02000100),
	C(0x80000000), R(DATA, 0xffff1122), W(ADDR, 0x41000200), W(DATA, 0), W(DATA + 60, 0),
	C(WREN), C(PP), W(ADDR, 0x0500023c), C(0x80000000), R(DATA, 0), R(DATA + 4, 255),
	W(USER, 0xca000000), TX(2), W(DATA + 32, 0x3412), W(ADDR, 0x300), C(WREN), OP(0x32),
	W(ADDR, 0x02000300), C(0x80000000), R(DATA, 0x3412)
};

static const PartStep f07[] = {
	W(ADDR, 0x01001000), W(DATA, 0), C(WREN), C(PP), W(ADDR, 0x01002000), C(WREN), C(PP),
	W(ADDR, 0x01008000), C(WREN), C(PP), W(ADDR, 0x01010000), C(WREN), C(PP),
	W(ADDR, 0x01020000), C(WREN), C(PP), W(ADDR, 0x010019ab), C(WREN), C(0x01000000),
	W(ADDR, 0x01001000), C(0x80000000), R(DATA, 255), W(ADDR, 0x01002000), C(0x80000000), R(DATA, 0),
	W(ADDR, 0x01003abc), C(WREN), C(0x00800000), W(ADDR, 0x01002000), C(0x80000000), R(DATA, 255),
	W(ADDR, 0x01008000), C(0x80000000), R(DATA, 0), W(USER, 0xc0000000), W(ADDR, 0x10111),
	C(WREN), OP(0xd8), W(ADDR, 0x01010000), C(0x80000000), R(DATA, 255),
	W(ADDR, 0x01020000), C(0x80000000), R(DATA, 0), C(WREN), C(0x00400000), C(0x80000000), R(DATA, 255),
	C(WREN), OP(0x20), C(WREN), OP(0x52), C(WREN), OP(0xc7)
};

static const PartStep f08[] = {
	W(USER, 0x88000000), W(DATA, 0x66ff), TX(1), OP(0x50), OP(1), C(0x08000000), R(STATUS, 0xfc),
	C(WREN), TX(2), OP(1), W(USER, 0x90000000), RX(4), OP(0x35), R(DATA, 0x66666666),
	W(USER, 0x88000000), TX(1), W(DATA, 0x42), C(WREN), OP(0x31), W(DATA, 0x66), C(WREN), OP(0x11),
	W(USER, 0x90000000), OP(0x15), R(DATA, 0x66666666), OP(0x35), R(DATA, 0x42424242),
	W(STATUS, 0x5577), C(WREN), C(0x04000000), C(0x08000000), R(STATUS, 0x74), OP(0x35), R(DATA, 0x42424242),
	W(SPI1 + 8, 0x400000), W(STATUS, 0x2379), C(WREN), C(0x04000000), OP(0x35), R(DATA, 0x23232323),
	C(0x08000000), R(STATUS, 0x78)
};

static const PartStep f09[] = {
	W(DATA, 0x12345678), W(DATA + 32, 0xaabbccdd), W(USER, 0x91000000), W(USER + 16, 11),
	OP(0x9f), R(DATA, 0x12345678), R(DATA + 32, 0xaabb00c8), RX(64), OP(0x4b),
	R(DATA + 60, 0), R(DATA, 0x12345678)
};

static const PartStep f10[] = {
	W(TABLE, 0), W(TABLE, 1), {0, {WRITE, ACCESS(TABLE, 4), 4 * ENTRY_VALUES + 1}, 0, ""},
	W(TABLE, EMPTY), W(TABLE, 4), R(TABLE, 4), W(TABLE + 4 * ENTRIES - 4, 2), R(TABLE + 4 * ENTRIES - 4, 2)
};

static const PartStep f11[] = {
	W(TABLE, 1), W(TABLE + 4, 1), W(ADDR, 0x04010001), W(DATA, 0xff3412ff), C(WREN),
	{0, {WRITE, ACCESS(CMD, 4), PP}, 0, "m2 n2 m65538 n2"}, C(WREN),
	{0, {WRITE, ACCESS(CMD, 4), 0x01000000}, 0, "m2 n2 m65538 n2"}
};

static const PartStep f12[] = {
	W(TABLE, 0), W(ADDR, 0x04000000), C(0x80000000), R(DATA, 0xff563412),
	W(ADDR, 0x0403fffc), C(0x80000000), R(DATA, UINT32_MAX)
};

static const PartStep f12_blank[] = {
	W(TABLE, 0), W(ADDR, 0x04000000), C(0x80000000), R(DATA, UINT32_MAX)
};

static const PartStep f13[] = {
	W(USER, 0x90000000), RX(4), OP(0x99), OP(0x66), OP(0xb9), OP(0x5a), R(DATA, UINT32_MAX),
	OP(0xab), R(DATA, 0xffffff11), OP(0x78), R(DATA, UINT32_MAX), W(USER, 0x10000000),
	OP(0x4b), R(DATA, UINT32_MAX), W(USER, 0xd0000000), W(USER + 4, 27U << 26),
	W(ADDR, 0xf000001a), OP(3), R(DATA, 0xffff5634), C(0x20000), C(0x80000), C(0x100000), C(0x200000)
};

static const PartStep f14[] = {
	W(TABLE, 0), W(ADDR, 0x01000000), W(DATA, 0), C(WREN), C(PP), W(STATUS, 0x44),
	C(WREN), C(0x04000000), C(WREN), W(CACHE + FREEZE_AT, 3), CLEAR, R(TABLE, EMPTY),
	R(ADDR, 0), R(STATUS, 0), R(DATA, 0), R(CACHE + FREEZE_AT, FREEZE_AT == 0xccU ? 0 : 4), C(0x08000000), R(STATUS, 0x44),
	W(TABLE, 0), W(ADDR, 0x01000000), C(0x80000000), R(DATA, 0)
};

static const PartScript scripts[] = {
	PART_SLOW_SCRIPT("F02 map", BLANK, map_entries), PART_SLOW_SCRIPT("F02 clear", BLANK, clear_registers),
	PART_SLOW_SCRIPT("F02", BLANK, f02),
	PART_SLOW_SCRIPT("F01", BLANK, f01), PART_SCRIPT("F01 bad accesses", BLANK, invalid),
	PART_SCRIPT("F03", BLANK, f03),
	PART_SCRIPT("F04", BLANK, f04), PART_SCRIPT("F05", IMAGE, f05), PART_SCRIPT("F06", BLANK, f06),
	PART_SCRIPT("F07", BLANK, f07), PART_SCRIPT("F08", BLANK, f08), PART_SCRIPT("F09", BLANK, f09),
	PART_SCRIPT("F10", BLANK, f10), PART_SCRIPT("F11", BLANK, f11), PART_SCRIPT("F12", IMAGE, f12),
	PART_SCRIPT("F12 blank", BLANK, f12_blank), PART_SCRIPT("F13", IMAGE, f13), PART_SCRIPT("F14", BLANK, f14)
};

static void more(void)
{
	if (open_world(TOO_LONG, FALSE)) {
		part_fail("F12 accepted an image longer than the chip");
	}
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0};
	static const PartMoment moments[] = {{"After each event", every_step}};
#ifdef ESP32S3
	/* The 512 entries one by one would take minutes. The ESP32-C3's test does it, for the same lines of code. */
	static const char *const each[] = {"chip.sr", "w", "k1", "k0", "kc", NULL};
#else
	static const char *const each[] = {"chip.sr", "w", "k1", "k0", "kc", "map", NULL};
#endif
	const PartCheck check = {
#ifndef ESP32S3
		.name = "esp32c3-flash",
#else
		.name = "esp32s3-flash",
#endif
		.state = model->state, .configs = 2, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .restored = restored, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {READ, ACCESS(CMD, 4), 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .each = each, .more = more, .runs = 8, .steps = 80
	};

	register_scripts();
	return part_check_main(&check, argc, argv);
}
