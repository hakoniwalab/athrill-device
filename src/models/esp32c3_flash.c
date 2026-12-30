/* SPI flash, cache registers and flash window of the ESP32-C3 and the ESP32-S3.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "spi_nor.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define MOST_ENTRIES 512U
#define BLOCK_SIZE 65536U
#define NAME_MAX_LEN 16U

enum { SPI1, SPI0, CACHE, TABLE, WINDOWS };
enum {
	CMD = 0, ADDR = 4, CTRL = 8, USER = 0x18, USER1 = 0x1c, USER2 = 0x20,
	MOSI_DLEN = 0x24, MISO_DLEN = 0x28, RD_STATUS = 0x2c, W0 = 0x58
};
enum { AUTOLOAD = 0x40, FREEZE = 0xcc };	/* ESP32-C3 */

typedef struct {
	uint32 offset, mask, reset;
} Register;

static const Register spi1[] = {
	{CTRL, 0x1fced88, 0x2ca000}, {0xc, 0xfff, 0xffc}, {0x14, 0x80ffffff, 0x30103},
	{USER, 0xff00f200, 0x80000000}, {USER1, 0xfc00003f, 0x5c000007}, {USER2, 0xf000ffff, 0x70000000},
	{MOSI_DLEN, 0x3ff, 0}, {MISO_DLEN, 0x3ff, 0}, {0x34, 0x603, 2}, {0x3c, 0x1fa, 0},
	{0x98, 0xfffe, 0x14}, {0x9c, 0xffffffff, 0x8002000}, {0xa0, 0xffffffff, 0x5757a},
	{0xa4, 0xff, 0}, {0xa8, 0x1e, 0}, {0xc0, 0x1f, 0}, {0xdc, 1, 1}, {0x3fc, 0xfffffff, 0x2007170}
};

static const Register spi0[] = {
	{8, 0x1bc6188, 0x2c2000}, {0xc, 3, 0}, {0x10, 0x7e0003ff, 0x21}, {0x14, 0x80ffffff, 0x30103},
	{0x18, 0x240002c0, 0}, {0x1c, 0xfc00003f, 0x5c000007}, {0x20, 0xf000ffff, 0x70000000},
	{0x2c, 0xff0000, 0}, {0x34, 0x678, 0}, {0x3c, 0x1ff, 0}, {0x54, 0xf80, 0x200},
	{0xa8, 0x1f, 1}, {0xac, 0xff, 0}, {0xb0, 0xff, 0}, {0xb4, 0xf, 0}, {0xdc, 1, 1},
	{0xe0, 3, 0}, {0x3fc, 0xfffffff, 0x2007130}
};

static const Register cache[] = {
	{0, 1, 0}, {4, 3, 3}, {8, 7, 5}, {0xc, 3, 0},
	{0x10, 0xffffffff, 0}, {0x14, 0xffffffff, 0}, {0x18, 0xffffffff, 0},
	{0x20, 0xffffffff, 0}, {0x24, 0xffff, 0}, {0x2c, 0xffffffff, 0}, {0x30, 0x7fffff, 0},
	{0x38, 0xffffffff, 0}, {0x3c, 0xffff, 0}, {0x44, 0xffffffff, 0}, {0x48, 0x7ffffff, 0},
	{0x4c, 0xffffffff, 0}, {0x50, 0x7ffffff, 0},
	{0x54, 0xffffffff, 0x42000000}, {0x58, 0xffffffff, 0x427fffff},
	{0x5c, 0xffffffff, 0x3c000000}, {0x60, 0xffffffff, 0x3c7fffff},
	{0x78, 0x1a3, 0}, {0x84, 0x3f, 0}, {0xa8, 1, 0}, {0xac, 7, 5}, {0xb4, 3, 0},
	{0xb8, 7, 7}, {0xbc, 2, 0}, {0xc0, 2, 0}, {0xc4, 0xf, 0}, {0xc8, 7, 7},
	{0xd0, 1, 1}, {0xd4, 1, 0}, {0xd8, 1, 0}, {0xdc, 0xfff, 0}, {0xe0, 0xfff, 0x800},
	{0xe4, 0xfff, 0x800}, {0xe8, 0xff, 0xff}, {0xec, 1, 0}, {0xf0, 0xfff, 0},
	{0xf4, 0xfff, 0x800}, {0xf8, 0xfff, 0x800}, {0xfc, 0xf, 0xf}, {0x100, 1, 1},
	{0x3fc, 0xfffffff, 0x2007160}
};

static const Register s3_spi1[] = {
	{0x8, 0x1fceff8, 0x2ca000}, {0xc, 0xfff, 0xffc}, {0x10, 0x80000000, 0x0}, {0x14, 0x80ffffff, 0x30103},
	{0x18, 0xff00f200, 0x80000000}, {0x1c, 0xfc00003f, 0x5c000007}, {0x20, 0xf000ffff, 0x70000000},
	{0x24, 0x3ff, 0x0}, {0x28, 0x3ff, 0x0}, {0x30, 0xffffffff, 0x0}, {0x34, 0xe03, 0x2}, {0x3c, 0x1fa, 0x0},
	{0x98, 0xffff, 0x14}, {0x9c, 0x3f, 0x0}, {0xa0, 0x1ffff, 0xeaf4}, {0xa4, 0x7d, 0x0}, {0xa8, 0x1e, 0x0},
	{0xe0, 0x7f7fcfff, 0x20}, {0xe8, 0x1, 0x1}, {0xf0, 0xf, 0x0}, {0x3fc, 0xfffffff, 0x2101040}
};

static const Register s3_spi0[] = {
	{0x8, 0x1bc63f8, 0x2c2000}, {0xc, 0x40000003, 0x0}, {0x10, 0xfe007fff, 0x2c21},
	{0x14, 0x80ffffff, 0x30103}, {0x18, 0x240002c0, 0x0}, {0x1c, 0xfc00003f, 0x5c000007},
	{0x20, 0xf000ffff, 0x70000000}, {0x2c, 0xff0000, 0x0}, {0x30, 0xffffffff, 0x0}, {0x34, 0x780, 0x0},
	{0x3c, 0x1ff, 0x0}, {0x40, 0xfffcfff, 0x55c070}, {0x44, 0x7fffff, 0x0}, {0x48, 0xf000ffff, 0x0},
	{0x4c, 0xf000ffff, 0x0}, {0x50, 0x80ffffff, 0x30103}, {0xa8, 0x1f, 0x0}, {0xac, 0x7ffffff, 0x0},
	{0xb0, 0x3ffff, 0x0}, {0xb4, 0x1ff, 0x0}, {0xbc, 0x1f, 0x0}, {0xc0, 0x7ffffff, 0x0}, {0xc4, 0x3ffff, 0x0},
	{0xc8, 0x1ff, 0x0}, {0xcc, 0x1ff, 0xa}, {0xdc, 0x7f01ffff, 0xb084}, {0xe0, 0x7f7fffff, 0x3020},
	{0xe4, 0x7f7fffff, 0x3020}, {0xe8, 0x1, 0x1}, {0xec, 0x3, 0x0}, {0xf0, 0x14, 0x0},
	{0x3fc, 0xfffffff, 0x2101040}
};

/* Without the locks, syncs and the like, which are always done */
static const Register s3_cache[] = {
	{0x0, 0x1d, 0x0}, {0x4, 0x3, 0x3}, {0x8, 0x7, 0x5}, {0xc, 0x3, 0x0}, {0x10, 0xffffffff, 0x0},
	{0x14, 0xffffffff, 0x0}, {0x18, 0xffffffff, 0x0}, {0x20, 0xffffffff, 0x0}, {0x24, 0xffff, 0x0},
	{0x2c, 0xffffffff, 0x0}, {0x30, 0x7fffff, 0x0}, {0x38, 0xffffffff, 0x0}, {0x3c, 0xffff, 0x0},
	{0x44, 0xffffffff, 0x0}, {0x48, 0xffff, 0x0}, {0x4c, 0x3f7, 0x8}, {0x50, 0xffffffff, 0x0},
	{0x54, 0x7ffffff, 0x0}, {0x58, 0xffffffff, 0x0}, {0x5c, 0x7ffffff, 0x0}, {0x60, 0xf, 0x0},
	{0x64, 0x3, 0x3}, {0x68, 0x7, 0x5}, {0x6c, 0x3, 0x0}, {0x70, 0xffffffff, 0x0}, {0x74, 0xffffffff, 0x0},
	{0x78, 0xffffffff, 0x0}, {0x80, 0xffffffff, 0x0}, {0x84, 0xffff, 0x0}, {0x8c, 0xffffffff, 0x0},
	{0x90, 0x7fffff, 0x0}, {0x98, 0xffffffff, 0x0}, {0x9c, 0xffff, 0x0}, {0xa0, 0x3f7, 0x8},
	{0xa4, 0xffffffff, 0x0}, {0xa8, 0x7ffffff, 0x0}, {0xac, 0xffffffff, 0x0}, {0xb0, 0x7ffffff, 0x0},
	{0xb4, 0xffffffff, 0x44000000}, {0xb8, 0xffffffff, 0x47ffffff}, {0xbc, 0xffffffff, 0x0},
	{0xc0, 0xffffffff, 0x0}, {0xdc, 0x1ff, 0x0}, {0xe8, 0x1f, 0x0}, {0xf4, 0x1f, 0x0}, {0x128, 0x3, 0x0},
	{0x12c, 0x7, 0x5}, {0x134, 0x3, 0x0}, {0x138, 0x7, 0x7}, {0x13c, 0x1, 0x0}, {0x140, 0x12, 0x0},
	{0x144, 0x12, 0x0}, {0x148, 0xffffff, 0x0}, {0x14c, 0x7, 0x7}, {0x150, 0x3, 0x4}, {0x154, 0x3, 0x4},
	{0x158, 0x1, 0x1}, {0x15c, 0x1, 0x1}, {0x160, 0x1, 0x0}, {0x164, 0x1, 0x1}, {0x180, 0x3, 0x0},
	{0x184, 0x7, 0x0}, {0x188, 0xffffffff, 0x0}, {0x18c, 0xffffffff, 0x0}, {0x3fc, 0xfffffff, 0x2012310}
};

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

/* Bits that say: done, or idle */
typedef struct {
	uint32 offset, ones;
} Done;

static const Done c3_done[] = {{0x1c, 4}, {0x28, 2}, {0x34, 2}, {AUTOLOAD, 8}, {0xb0, 1}};
static const Done s3_done[] = {
	{0x1c, 4}, {0x28, 8}, {0x34, 2}, {0x40, 2}, {0x4c, 8}, {0x7c, 4}, {0x88, 2}, {0x94, 2}, {0xa0, 8}, {0x130, 0x1001}
};

typedef struct {
	const Register *tables[TABLE];
	uint32 counts[TABLE];
	const Done *done;
	uint32 done_count;
	uint32 freeze[2];	/* a cache each: frozen at once when bit 0 is written */
	uint32 entries;		/* of the address table */
	uint16 empty;		/* the bit of an entry that shows nothing; those above count, too */
	uint16 entry_mask;
	std_bool old_names;	/* AUTOLOAD and FREEZE have their own values */
} Chip;

static const Chip c3 = {
	.tables = {spi1, spi0, cache}, .counts = {COUNT(spi1), COUNT(spi0), COUNT(cache)},
	.done = c3_done, .done_count = COUNT(c3_done), .freeze = {FREEZE, FREEZE},
	.entries = 128, .empty = 0x100, .entry_mask = 0x1ff, .old_names = TRUE
};

/* Bit 15 of an entry: the external RAM, which is not there */
static const Chip s3 = {
	.tables = {s3_spi1, s3_spi0, s3_cache}, .counts = {COUNT(s3_spi1), COUNT(s3_spi0), COUNT(s3_cache)},
	.done = s3_done, .done_count = COUNT(s3_done), .freeze = {0x150, 0x154},
	.entries = MOST_ENTRIES, .empty = 0x4000, .entry_mask = 0xffff
};

typedef struct {
	const Chip *type;
	const AthrillDeviceTargetOps *ops;
	void *target;
	uint64 base[WINDOWS];
	uint32 window;
	SpiNor chip;
	uint32 addr, status, w[16];
	uint32 k1[32], k0[40], kc[80];
	uint32 autoload, freeze;
	uint16 map[MOST_ENTRIES];
} Flash;

static sint32 show_block(Flash *f, uint32 i)
{
	static const uint8 empty[BLOCK_SIZE];
	uint32 offset = f->map[i] * BLOCK_SIZE;
	const uint8 *block = offset < f->chip.size ? f->chip.mem + offset : empty;

	return f->ops->memory_write(f->target, f->window + i * BLOCK_SIZE, block, BLOCK_SIZE);
}

static sint32 show_window(Flash *f)
{
	for (uint32 i = 0; i < f->type->entries; i++) {
		if (show_block(f, i)) {
			return -1;
		}
	}
	return 0;
}

static void changed(void *context, uint32 offset, uint32 length)
{
	Flash *f = context;

	for (uint32 i = 0; i < f->type->entries; i++) {
		uint32 start = f->map[i] * BLOCK_SIZE;
		uint32 end = start + BLOCK_SIZE;

		if (start < offset + length && end > offset) {
			uint32 first = start > offset ? start : offset;
			uint32 last = end < offset + length ? end : offset + length;

			f->ops->memory_write(f->target, f->window + i * BLOCK_SIZE + first - start,
				f->chip.mem + first, last - first);
		}
	}
}

static void reset_table(uint32 *values, const Register *table, uint32 count)
{
	for (uint32 i = 0; i < count; i++) {
		values[i] = table[i].reset;
	}
}

static sint32 reset(void *instance)
{
	Flash *f = instance;

	f->chip.sr[0] &= ~2U;
	f->addr = 0;
	f->status = 0;
	memset(f->w, 0, sizeof(f->w));
	reset_table(f->k1, f->type->tables[SPI1], f->type->counts[SPI1]);
	reset_table(f->k0, f->type->tables[SPI0], f->type->counts[SPI0]);
	reset_table(f->kc, f->type->tables[CACHE], f->type->counts[CACHE]);
	f->autoload = 0;
	f->freeze = 0;
	for (uint32 i = 0; i < f->type->entries; i++) {
		f->map[i] = f->type->empty;
	}
	return show_window(f);
}

static uint32 *reg(Flash *f, uint32 bank, uint32 offset, uint32 *mask)
{
	const Register *table = f->type->tables[bank];
	uint32 *values[] = {f->k1, f->k0, f->kc};

	*mask = UINT32_MAX;
	if (bank == SPI1) {
		if (offset == ADDR) {
			return &f->addr;
		}
		if (offset == RD_STATUS) {
			return &f->status;
		}
		if (offset >= W0 && offset < W0 + sizeof(f->w)) {
			return &f->w[(offset - W0) / 4U];
		}
	}
	if (f->type->old_names && bank == CACHE && offset == AUTOLOAD) {
		*mask = 0x77;
		return &f->autoload;
	}
	if (f->type->old_names && bank == CACHE && offset == FREEZE) {
		*mask = 3;
		return &f->freeze;
	}
	for (uint32 i = 0; i < f->type->counts[bank]; i++) {
		if (table[i].offset == offset) {
			*mask = table[i].mask;
			return &values[bank][i];
		}
	}
	return NULL;
}

static uint32 setting(Flash *f, uint32 offset)
{
	uint32 mask;

	return *reg(f, SPI1, offset, &mask);
}

static void transfer(Flash *f, uint8 opcode, uint32 address, uint32 first_out, uint32 sent,
	uint32 first_in, uint32 bits, std_bool enabled)
{
	uint8 out[64], in[64];
	uint32 received = (bits + 7U) / 8U;

	for (uint32 i = 0; i < sent; i++) {
		out[i] = f->w[first_out + i / 4U] >> (8U * (i % 4U));
	}
	if (enabled) {
		spi_nor_command(&f->chip, opcode, address, out, sent, in, received, changed, f);
	} else {
		memset(in, 0xff, received);
	}
	if (bits % 8U) {
		in[received - 1U] &= (1U << (bits % 8U)) - 1U;
	}
	for (uint32 i = 0; i < received; i++) {
		uint32 *word = &f->w[first_in + i / 4U];
		uint32 shift = 8U * (i % 4U);

		*word = (*word & ~(0xffU << shift)) | ((uint32)in[i] << shift);
	}
}

static void user_command(Flash *f)
{
	uint32 user = setting(f, USER);
	uint32 address = 0;
	uint32 first_out = user & (1U << 25) ? 8U : 0U;
	uint32 first_in = user & (1U << 24) ? 8U : 0U;
	uint32 sent = user & (1U << 27) ? (setting(f, MOSI_DLEN) + 1U) / 8U : 0U;
	uint32 bits = user & (1U << 28) ? setting(f, MISO_DLEN) + 1U : 0U;

	if (user & (1U << 30)) {
		uint32 width = (setting(f, USER1) >> 26) + 1U;

		if (width >= 32U) {
			address = f->addr;
		} else {
			address = f->addr & ((1U << width) - 1U);
		}
		if (width > 24U) {
			address >>= width >= 32U ? 8U : width - 24U;
		}
	}
	if (sent > 64U - first_out * 4U) {
		sent = 64U - first_out * 4U;
	}
	if (bits > 512U - first_in * 32U) {
		bits = 512U - first_in * 32U;
	}
	transfer(f, setting(f, USER2), address, first_out, sent, first_in, bits, user & (1U << 31));
}

static void command(Flash *f, uint32 value)
{
	uint32 address = f->addr & 0xffffffU;
	uint32 length = f->addr >> 24;
	uint8 status[] = {f->status, f->status >> 8};
	uint8 opcode;

	if (length > 64U) {
		length = 64U;
	}
	/* The most significant command bit wins. */
	for (uint32 bit = 31; bit >= 17; bit--) {
		if (!(value & (1U << bit))) {
			continue;
		}
		switch (bit) {
		case 31:
			transfer(f, 0x03, address, 0, 0, 0, length * 8U, TRUE);
			return;
		case 30:
			opcode = 0x06;
			break;
		case 29:
			opcode = 0x04;
			break;
		case 28:
			f->w[0] = f->chip.id[0] | (f->chip.id[1] << 8) | (f->chip.id[2] << 16);
			return;
		case 27:
			f->status = (f->status & 0xffff0000U) | f->chip.sr[0];
			return;
		case 26:
			spi_nor_command(&f->chip, 0x01, 0, status, setting(f, CTRL) & (1U << 22) ? 2U : 1U,
				NULL, 0, changed, f);
			return;
		case 25:
			transfer(f, 0x02, address, 0, length, 0, 0, TRUE);
			return;
		case 24:
			opcode = 0x20;
			break;
		case 23:
			opcode = 0x52;
			break;
		case 22:
			opcode = 0x60;
			break;
		case 18:
			user_command(f);
			return;
		default:
			return;
		}
		spi_nor_command(&f->chip, opcode, address, NULL, 0, NULL, 0, changed, f);
		return;
	}
}

static sint32 decode(const Flash *f, uint64 address, uint32 size, uint32 *offset)
{
	if (size != 4U || address % 4U) {
		return -1;
	}
	for (uint32 bank = 0; bank < WINDOWS; bank++) {
		uint32 limit = bank == TABLE ? f->type->entries * 4U : 0x400U;

		if (address - f->base[bank] < limit) {
			*offset = address - f->base[bank];
			return bank;
		}
	}
	return -1;
}

static sint32 read_mmio(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Flash *f = instance;
	uint32 offset, mask;
	sint32 bank = decode(f, address, size, &offset);

	if (bank < 0 || !value) {
		return -1;
	}
	if (bank == TABLE) {
		*value = f->map[offset / 4U];
		return 0;
	}
	if (bank == SPI1 && offset == CMD) {
		*value = 0;
		return 0;
	}
	uint32 *word = reg(f, bank, offset, &mask);

	*value = word ? *word : 0;
	if (bank == CACHE) {
		for (uint32 i = 0; i < f->type->done_count; i++) {
			if (f->type->done[i].offset == offset) {
				*value |= f->type->done[i].ones;
			}
		}
		if (offset == f->type->freeze[0] || offset == f->type->freeze[1]) {
			*value |= (*value & 1U) << 2;
		}
	}
	return 0;
}

static sint32 write_mmio(void *instance, uint64 address, uint32 size, uint64 value)
{
	Flash *f = instance;
	uint32 offset, mask;
	sint32 bank = decode(f, address, size, &offset);

	if (bank < 0) {
		return -1;
	}
	if (bank == TABLE) {
		uint32 i = offset / 4U;
		uint16 entry = value & f->type->entry_mask;

		if (entry != f->map[i]) {
			f->map[i] = entry;
			return show_block(f, i);
		}
		return 0;
	}
	if (bank == SPI1 && offset == CMD) {
		command(f, value);
		return 0;
	}
	uint32 *word = reg(f, bank, offset, &mask);

	if (word) {
		*word = value & mask;
	}
	return 0;
}

static std_bool read_cells(const AthrillDeviceNode *node, const char *name, uint32 count, uint32 *cells)
{
	const void *data;
	uint32 length;

	if (node->ops->get_property(node->context, name, &data, &length) != 0 || length != count * 4U) {
		return FALSE;
	}
	for (uint32 i = 0; i < count; i++) {
		if (node->ops->get_u32(node->context, name, i, &cells[i]) != 0) {
			return FALSE;
		}
	}
	return TRUE;
}

static sint32 parameters(Flash *f, const AthrillDeviceNode *node)
{
	uint64 address, size;
	uint32 id[3];

	for (uint32 i = 0; i < WINDOWS; i++) {
		uint32 minimum = i == TABLE ? f->type->entries * 4U : 0x400U;

		if (node->ops->get_reg(node->context, i, &f->base[i], &size) != 0 ||
		    size < minimum || f->base[i] % 4U) {
			fprintf(stderr, "%s: reg needs SPI1, SPI0, cache and table windows\n", node->path);
			return -1;
		}
	}
	if (node->ops->get_reg(node->context, WINDOWS, &address, &size) == 0) {
		fprintf(stderr, "%s: reg needs exactly four windows\n", node->path);
		return -1;
	}
	if (!read_cells(node, "size", 1, &f->chip.size) || f->chip.size < BLOCK_SIZE ||
	    f->chip.size > 0x1000000U || (f->chip.size & (f->chip.size - 1U))) {
		fprintf(stderr, "%s: size must be a power of two from 64 KiB to 16 MiB\n", node->path);
		return -1;
	}
	if (!read_cells(node, "jedec-id", 3, id) || id[0] > 255U || id[1] > 255U || id[2] > 255U) {
		fprintf(stderr, "%s: jedec-id must be three bytes in three cells\n", node->path);
		return -1;
	}
	for (uint32 i = 0; i < 3U; i++) {
		f->chip.id[i] = id[i];
	}
	if (!read_cells(node, "athrill,window", 1, &f->window) || f->window % BLOCK_SIZE ||
	    f->window > UINT32_MAX - (f->type->entries * BLOCK_SIZE - 1U)) {
		fprintf(stderr, "%s: athrill,window must start a window of %u MiB aligned to 64 KiB\n", node->path,
			f->type->entries / 16U);
		return -1;
	}
	return 0;
}

static std_bool valid_name(const char *name, uint32 length)
{
	if (!name || length < 2U || length > NAME_MAX_LEN + 1U || name[length - 1U] != '\0') {
		return FALSE;
	}
	for (uint32 i = 0; i < length - 1U; i++) {
		char c = name[i];

		if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
		      (c >= '0' && c <= '9') || c == '_')) {
			return FALSE;
		}
	}
	return TRUE;
}

static sint32 load_image(Flash *f, const AthrillDeviceNode *node)
{
	char key[sizeof("DEVICE_CONFIG_FLASH_") + NAME_MAX_LEN];
	const void *property;
	uint32 length;
	const char *path = NULL;

	memset(f->chip.mem, 0xff, f->chip.size);
	if (node->ops->get_property(node->context, "athrill,flash", &property, &length) != 0) {
		return 0;
	}
	if (!valid_name(property, length)) {
		fprintf(stderr, "%s: athrill,flash must be 1 to 16 letters, digits or underscores\n", node->path);
		return -1;
	}
	(void)snprintf(key, sizeof(key), "DEVICE_CONFIG_FLASH_%s", (const char *)property);
	if (!f->ops->host_value || f->ops->host_value(f->target, key, &path) || !path) {
		return 0;
	}
	FILE *image = fopen(path, "rb");

	if (image) {
		size_t count = fread(f->chip.mem, 1, f->chip.size, image);
		std_bool ok = (count < f->chip.size || fgetc(image) == EOF) && !ferror(image);

		fclose(image);
		if (ok) {
			return 0;
		}
	}
	fprintf(stderr, "%s: %s needs a readable flash image of at most %u bytes\n", node->path, key, f->chip.size);
	return -1;
}

static void destroy(void *instance)
{
	Flash *f = instance;

	free(f->chip.mem);
	free(f);
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance, const Chip *type)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;

	if (!ops || !ops->memory_write || node->ops->struct_size < sizeof(*node->ops) ||
	    !node->ops->get_reg || !node->ops->get_property || !node->ops->get_u32) {
		return -1;
	}
	Flash *f = calloc(1, sizeof(*f));

	if (!f) {
		return -1;
	}
	f->type = type;
	f->ops = ops;
	f->target = args->target;
	if (parameters(f, node) != 0) {
		destroy(f);
		return -1;
	}
	f->chip.mem = malloc(f->chip.size);
	if (!f->chip.mem || load_image(f, node) != 0) {
		destroy(f);
		return -1;
	}
	*instance = f;
	return 0;
}

static sint32 create_c3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, instance, &c3);
}

static sint32 create_s3(const AthrillDeviceCreateArgs *args, void **instance)
{
	return create(args, instance, &s3);
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Flash *f = instance;

	io->bytes(io->context, "chip.mem", f->chip.mem, f->chip.size);
	for (uint32 i = 0; i < 3U; i++) {
		ATHRILL_STATE_U8(io, f, chip.sr[i], UINT8_MAX);
	}
	ATHRILL_STATE_U32(io, f, addr, UINT32_MAX);
	ATHRILL_STATE_U32(io, f, status, UINT32_MAX);
	for (uint32 i = 0; i < COUNT(f->w); i++) {
		ATHRILL_STATE_U32(io, f, w[i], UINT32_MAX);
	}
	for (uint32 i = 0; i < f->type->counts[SPI1]; i++) {
		ATHRILL_STATE_U32(io, f, k1[i], UINT32_MAX);
	}
	for (uint32 i = 0; i < f->type->counts[SPI0]; i++) {
		ATHRILL_STATE_U32(io, f, k0[i], UINT32_MAX);
	}
	for (uint32 i = 0; i < f->type->counts[CACHE]; i++) {
		ATHRILL_STATE_U32(io, f, kc[i], UINT32_MAX);
	}
	if (f->type->old_names) {
		ATHRILL_STATE_U32(io, f, autoload, UINT32_MAX);
		ATHRILL_STATE_U32(io, f, freeze, UINT32_MAX);
	}
	for (uint32 i = 0; i < f->type->entries; i++) {
		ATHRILL_STATE_U16(io, f, map[i], UINT16_MAX);
	}
}

static void loaded(void *instance)
{
	show_window(instance);
}

static const AthrillDeviceStateOps flash_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "espressif,esp32c3-flash", 1, NULL, fields, loaded, NULL
};

static const AthrillDeviceStateOps s3_flash_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "espressif,esp32s3-flash", 1, NULL, fields, loaded, NULL
};

static const AthrillDeviceMmioOps mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceMmioOps), read_mmio, write_mmio
};

const AthrillDeviceModelOps athrill_device_esp32c3_flash_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "esp32c3-flash",
	.model_version = "1",
	.create = create_c3,
	.destroy = destroy,
	.mmio = &mmio,
	.reset = reset,
	.state = &flash_state
};

const AthrillDeviceModelOps athrill_device_esp32s3_flash_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "esp32s3-flash",
	.model_version = "1",
	.create = create_s3,
	.destroy = destroy,
	.mmio = &mmio,
	.reset = reset,
	.state = &s3_flash_state
};
