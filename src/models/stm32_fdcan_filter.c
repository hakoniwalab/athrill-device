/*
 * The acceptance filter of the FDCAN (RM0433 Rev 9; section numbers are in brackets).
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "stm32_fdcan_filter.h"

#include <string.h>

#define STANDARD_ELEMENTS	128U
#define EXTENDED_ELEMENTS	64U
#define STANDARD_MASK		0x7FFU
#define EXTENDED_MASK		0x1FFFFFFFU

#define GFC_RRFE	(1U << 0)
#define GFC_RRFS	(1U << 1)
#define GFC_ANFE_SHIFT	2U
#define GFC_ANFS_SHIFT	4U

enum { TYPE_RANGE, TYPE_DUAL, TYPE_CLASSIC, TYPE_3 };	/* 3: disabled; of 29 bits a range without XIDAM */
enum { TO_NOTHING, TO_FIFO_0, TO_FIFO_1, TO_REJECT, TO_PRIORITY, TO_PRIORITY_FIFO_0, TO_PRIORITY_FIFO_1, TO_BUFFER };

typedef struct {
	uint32 type;
	uint32 configuration;
	uint32 id1;
	uint32 id2;
} Element;

static sint32 read_element(Stm32FdcanRamRead read, void *context, const Stm32FdcanFilters *filters, std_bool extended,
	uint32 index, Element *element)
{
	uint32 word[2];

	if (!extended) {
		if (read(context, (filters->sidfc & 0xFFFCU) + (4U * index), &word[0]) != 0) {
			return -1;
		}
		element->type = word[0] >> 30U;
		element->configuration = (word[0] >> 27U) & 7U;
		element->id1 = (word[0] >> 16U) & STANDARD_MASK;
		element->id2 = word[0] & STANDARD_MASK;
		return 0;
	}
	if ((read(context, (filters->xidfc & 0xFFFCU) + (8U * index), &word[0]) != 0) ||
	    (read(context, (filters->xidfc & 0xFFFCU) + (8U * index) + 4U, &word[1]) != 0)) {
		return -1;
	}
	element->type = word[1] >> 30U;
	element->configuration = word[0] >> 29U;
	element->id1 = word[0] & EXTENDED_MASK;
	element->id2 = word[1] & EXTENDED_MASK;
	return 0;
}

static std_bool id_matches(const Element *element, std_bool extended, uint32 id, uint32 masked)
{
	switch (element->type) {
	case TYPE_RANGE:
		return (masked >= element->id1) && (masked <= element->id2);
	case TYPE_DUAL:
		return (masked == element->id1) || (masked == element->id2);
	case TYPE_CLASSIC:
		return ((masked ^ element->id1) & element->id2) == 0U;
	default:
		return extended && (id >= element->id1) && (id <= element->id2);
	}
}

/* A buffer whose new data has not been read does not match [56.4.3]. */
static std_bool buffer_matches(const Element *element, uint32 masked, uint64 new_data)
{
	return (masked == element->id1) && (((new_data >> (element->id2 & 0x3FU)) & 1U) == 0U);
}

static void set_action(const Element *element, Stm32FdcanMatch *match)
{
	match->matched = TRUE;
	switch (element->configuration) {
	case TO_FIFO_0:
	case TO_FIFO_1:
		match->action = FDCAN_TO_FIFO;
		match->target = element->configuration - TO_FIFO_0;
		break;
	case TO_PRIORITY_FIFO_0:
	case TO_PRIORITY_FIFO_1:
		match->action = FDCAN_TO_FIFO;
		match->target = element->configuration - TO_PRIORITY_FIFO_0;
		match->priority = TRUE;
		break;
	case TO_PRIORITY:
		match->priority = TRUE;
		break;
	case TO_BUFFER:
		match->action = FDCAN_TO_BUFFER;
		match->target = element->id2 & 0x3FU;
		match->debug = (element->id2 & 0x600U) != 0U;
		break;
	default:	/* TO_REJECT */
		break;
	}
}

sint32 stm32_fdcan_filter(Stm32FdcanRamRead read, void *context, const Stm32FdcanFilters *filters, uint32 id,
	std_bool extended, std_bool remote, Stm32FdcanMatch *match)
{
	const uint32 most = extended ? EXTENDED_ELEMENTS : STANDARD_ELEMENTS;
	const uint32 configured = ((extended ? filters->xidfc : filters->sidfc) >> 16U) & 0xFFU;
	const uint32 elements = (configured > most) ? most : configured;
	const uint32 masked = extended ? (id & filters->xidam) : id;
	uint32 non_matching, i;

	memset(match, 0, sizeof(*match));
	if (remote && ((filters->gfc & (extended ? GFC_RRFE : GFC_RRFS)) != 0U)) {
		return 0;
	}
	for (i = 0U; i < elements; i++) {
		Element element;

		if (read_element(read, context, filters, extended, i, &element) != 0) {
			return -1;
		}
		if ((element.configuration != TO_NOTHING) && ((element.configuration == TO_BUFFER)
		    ? buffer_matches(&element, masked, filters->new_data) : id_matches(&element, extended, id, masked))) {
			match->index = i;
			set_action(&element, match);
			return 0;
		}
	}
	non_matching = (filters->gfc >> (extended ? GFC_ANFE_SHIFT : GFC_ANFS_SHIFT)) & 3U;
	if (non_matching < 2U) {
		match->action = FDCAN_TO_FIFO;
		match->target = non_matching;
	}
	return 0;
}
