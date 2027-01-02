/* SPDX-License-Identifier: MIT */
/* What any part asks of its node in the Devicetree when it is created. */
#ifndef ATHRILL_PART_H
#define ATHRILL_PART_H

#include "athrill_device_if.h"

#include <stdio.h>

static inline std_bool athrill_part_has(const AthrillDeviceNode *node, const char *property)
{
	const void *data;
	uint32 length;

	return node->ops->get_property != NULL && node->ops->get_property(node->context, property, &data, &length) == 0;
}

/* The first number of a property, or otherwise if there is none. */
static inline uint32 athrill_part_number(const AthrillDeviceNode *node, const char *property, uint32 otherwise)
{
	uint32 value;

	return node->ops->get_u32 != NULL && node->ops->get_u32(node->context, property, 0U, &value) == 0 ? value : otherwise;
}

/* Where the registers are: the first reg, of at least this many bytes and from a word on. -1 with a message if not. */
static inline sint32 athrill_part_region(const AthrillDeviceNode *node, const char *name, uint64 least, uint64 *base)
{
	uint64 size;

	if (node->ops->get_reg == NULL || node->ops->get_reg(node->context, 0U, base, &size) != 0 || size < least ||
	    (*base & 3U) != 0U) {
		fprintf(stderr, "%s %s: needs a reg of at least 0x%llx bytes, from a word on\n", name,
			node->path != NULL ? node->path : "", (unsigned long long)least);
		return -1;
	}
	return 0;
}

static inline void athrill_part_check_bits(const AthrillStateIo *io, uint32 word, uint32 mask, const char *reason)
{
	if (word & ~mask) {
		io->refuse(io->context, reason);
	}
}

#endif
