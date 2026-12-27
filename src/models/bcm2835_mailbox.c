/*
 * The mailboxes between the Raspberry Pi's Arm cores and its firmware
 * (brcm,bcm2835-mbox, the same up to the BCM2711), and the firmware behind
 * them as far as an operating system asks it while it starts: the property
 * channel (8) with its tags. Written from Raspberry Pi's public description of
 * the "Mailbox property interface" and the numbers of the tags that Linux uses.
 *
 * A message is answered as soon as it is written. The firmware is a table of
 * what the board has; nothing behind it changes: a clock, a power domain or a
 * pin of the GPIO expander remembers what it was set to, and that is all.
 *
 *   reg, interrupts
 *   athrill,board-revision = <code>            0 without it
 *   athrill,board-serial = <high low>          0
 *   athrill,firmware-revision = <seconds>      0
 *   athrill,arm-memory = <base size>           0 0
 *   athrill,dma-channels = <mask>              those that are free for the Arm
 *   athrill,clock-rates = <id rate min max>... in Hz; the clocks there are
 *   local-mac-address = [..]                   02:00:00:00:00:01
 *
 * Left out: the other channels (a message tells when one is used), displays
 * (there is none), sound, video, and running code on the GPU. A tag that is not
 * known is left unanswered, as the firmware does, and a message names it.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Mailbox 0 is from the firmware to the Arm, mailbox 1 the other way. */
#define MAIL0_READ 0x00U
#define MAIL0_PEEK 0x10U
#define MAIL0_STATUS 0x18U
#define MAIL0_CONFIG 0x1CU
#define MAIL1_WRITE 0x20U
#define MAIL1_STATUS 0x38U
#define MAILBOX_REGISTERS 0x40U
#define STATUS_FULL (1U << 31)
#define STATUS_EMPTY (1U << 30)
#define CONFIG_DATA_IRQ 1U

#define LETTERS 8U
#define CHANNEL_MASK 0xFU
#define CHANNEL_PROPERTY 8U

/* A message: its size, the code, tags, and a tag 0 at the end */
#define CODE_REQUEST 0U
#define CODE_SUCCESS 0x80000000U
#define CODE_ERROR 0x80000001U
#define TAG_ANSWERED 0x80000000U
#define MESSAGE_WORDS 1024U
#define MESSAGE_HEADER 2U
#define TAG_HEADER 3U
#define ARM_ADDRESS_MASK 0x3FFFFFFFU	/* without the alias that chooses the GPU's cache */

#define CLOCKS_MAX 20U
#define CLOCK_CELLS 4U
#define EXPANDER_FIRST 128U
#define EXPANDER_PINS 8U
#define EXPANDER_VALUES 5U		/* direction, polarity, pull on, pull up, level */
#define UNKNOWN_TAGS_TOLD 16U
#define MAC_SIZE 6U

#define VOLTAGE_MICROVOLT 1200000U
#define TEMPERATURE_MILLIDEGREE 45000U
#define TEMPERATURE_MAX_MILLIDEGREE 85000U

typedef struct {
	uint32 id;
	uint32 rate;
	uint32 minimum;
	uint32 maximum;
	uint32 rate_at_reset;
} FirmwareClock;

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	uint64 base;
	AthrillDeviceIrqLine irq;
	std_bool irq_level;
	uint32 config;
	uint32 letters[LETTERS];	/* for the Arm */
	uint32 first;
	uint32 count;
	uint32 board_revision;
	uint32 firmware_revision;
	uint32 serial[2];		/* low, high */
	uint32 arm_memory[2];
	uint32 dma_channels;
	uint8 mac[MAC_SIZE];
	uint32 clock_count;
	FirmwareClock clocks[CLOCKS_MAX];
	uint32 domains;			/* those that are on, a bit each */
	uint32 power;
	uint32 expander[EXPANDER_PINS][EXPANDER_VALUES];
	uint32 unknown_count;
	uint32 unknown[UNKNOWN_TAGS_TOLD];
	std_bool told_channel;
	uint32 message[MESSAGE_WORDS];
} Bcm2835Mailbox;

/* A tag's values: requests on the way in, the answer on the way out */
typedef struct {
	uint32 *values;
	uint32 count;			/* words that there is room for */
} TagValues;

/*
 * Answers a tag. The result is the size of the answer in bytes, which may be
 * more than there is room for; the values beyond the room are not written.
 */
typedef uint32 (*TagHandler)(Bcm2835Mailbox *m, uint32 tag, TagValues *v);

static uint32 get_value(const TagValues *v, uint32 index)
{
	return (index < v->count) ? v->values[index] : 0U;
}

static void set_value(TagValues *v, uint32 index, uint32 value)
{
	if (index < v->count) {
		v->values[index] = value;
	}
}

static uint32 answer_revisions(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	switch (tag) {
	case 0x00000001U:
		set_value(v, 0U, m->firmware_revision);
		break;
	case 0x00010002U:
		set_value(v, 0U, m->board_revision);
		break;
	case 0x00060001U:
		set_value(v, 0U, m->dma_channels);
		break;
	default:			/* the board's model and the firmware's variant */
		set_value(v, 0U, 0U);
		break;
	}
	return 4U;
}

static uint32 answer_hash(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	uint32 i;

	(void)m;
	(void)tag;
	for (i = 0U; i < 5U; i++) {
		set_value(v, i, 0U);
	}
	return 20U;
}

static uint32 answer_mac_address(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	(void)tag;
	set_value(v, 0U, (uint32)m->mac[0] | ((uint32)m->mac[1] << 8) | ((uint32)m->mac[2] << 16) | ((uint32)m->mac[3] << 24));
	set_value(v, 1U, (uint32)m->mac[4] | ((uint32)m->mac[5] << 8));
	return MAC_SIZE;
}

static uint32 answer_serial(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	(void)tag;
	set_value(v, 0U, m->serial[0]);
	set_value(v, 1U, m->serial[1]);
	return 8U;
}

/* The Arm's part of the memory; the GPU's is what follows it, and of no size here. */
static uint32 answer_memory(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	std_bool arm = (tag == 0x00010005U);

	set_value(v, 0U, arm ? m->arm_memory[0] : (m->arm_memory[0] + m->arm_memory[1]));
	set_value(v, 1U, arm ? m->arm_memory[1] : 0U);
	return 8U;
}

/* All the clocks: pairs of a parent, which is always 0, and an id */
static uint32 answer_clocks(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	uint32 i;

	(void)tag;
	for (i = 0U; i < m->clock_count; i++) {
		set_value(v, 2U * i, 0U);
		set_value(v, (2U * i) + 1U, m->clocks[i].id);
	}
	return 8U * m->clock_count;
}

static FirmwareClock *find_clock(Bcm2835Mailbox *m, uint32 id)
{
	uint32 i;

	for (i = 0U; i < m->clock_count; i++) {
		if (m->clocks[i].id == id) {
			return &m->clocks[i];
		}
	}
	return NULL;
}

/* A clock that is not there has the rate 0. */
static uint32 answer_clock_rate(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	FirmwareClock *clock = find_clock(m, get_value(v, 0U));
	uint32 rate = 0U;

	if (clock != NULL) {
		if (tag == 0x00038002U) {
			uint32 wanted = get_value(v, 1U);

			wanted = (wanted < clock->minimum) ? clock->minimum : wanted;
			clock->rate = (wanted > clock->maximum) ? clock->maximum : wanted;
		}
		rate = (tag == 0x00030004U) ? clock->maximum : ((tag == 0x00030007U) ? clock->minimum : clock->rate);
	}
	set_value(v, 1U, rate);
	return 8U;
}

/* The state of a clock: bit 0 on, bit 1 not there. They cannot be switched off. */
static uint32 answer_clock_state(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	(void)tag;
	set_value(v, 1U, (find_clock(m, get_value(v, 0U)) != NULL) ? 1U : 2U);
	return 8U;
}

/* The power of a device (bit 1 of the request: wait for it) or of a domain */
static uint32 answer_power(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	std_bool domain = ((tag & 0xFFU) == 0x30U);
	uint32 *on = domain ? &m->domains : &m->power;
	uint32 bit = 1U << (get_value(v, 0U) & 31U);

	if ((tag & 0x8000U) != 0U) {
		*on = ((get_value(v, 1U) & 1U) != 0U) ? (*on | bit) : (*on & ~bit);
	}
	set_value(v, 1U, ((*on & bit) != 0U) ? 1U : 0U);
	return 8U;
}

static uint32 answer_voltage(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	(void)m;
	(void)tag;
	set_value(v, 1U, VOLTAGE_MICROVOLT);
	return 8U;
}

static uint32 answer_temperature(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	(void)m;
	set_value(v, 1U, (tag == 0x0003000AU) ? TEMPERATURE_MAX_MILLIDEGREE : TEMPERATURE_MILLIDEGREE);
	return 8U;
}

/* Never too hot, no turbo, no flags for the next start, no display */
static uint32 answer_zero(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	(void)m;
	(void)tag;
	set_value(v, 0U, 0U);
	return 4U;
}

static uint32 answer_nothing(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	(void)m;
	(void)tag;
	(void)v;
	return 0U;
}

/* A pin of the GPIO expander. The first value of the answer is 0 when the pin is there. */
static uint32 answer_expander(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	std_bool configures = ((tag & 0xFFU) == 0x43U);
	uint32 values = configures ? (EXPANDER_VALUES - 1U) : 1U;
	uint32 first = configures ? 0U : (EXPANDER_VALUES - 1U);
	uint32 pin = get_value(v, 0U) - EXPANDER_FIRST;
	uint32 i;

	if (pin >= EXPANDER_PINS) {
		return 4U + (4U * values);
	}
	if ((tag & 0x8000U) != 0U) {
		values = configures ? EXPANDER_VALUES : 1U;	/* the level comes with a new configuration */
		for (i = 0U; i < values; i++) {
			m->expander[pin][first + i] = get_value(v, 1U + i);
		}
	} else {
		for (i = 0U; i < values; i++) {
			set_value(v, 1U + i, m->expander[pin][first + i]);
		}
	}
	set_value(v, 0U, 0U);
	return 4U + (4U * values);
}

static const struct {
	uint32 tag;
	TagHandler answer;
} tags[] = {
	{ 0x00000001U, answer_revisions },	/* the firmware's */
	{ 0x00000002U, answer_revisions },
	{ 0x00000003U, answer_hash },
	{ 0x00010001U, answer_revisions },
	{ 0x00010002U, answer_revisions },	/* the board's */
	{ 0x00010003U, answer_mac_address },
	{ 0x00010004U, answer_serial },
	{ 0x00010005U, answer_memory },
	{ 0x00010006U, answer_memory },
	{ 0x00010007U, answer_clocks },
	{ 0x00020001U, answer_power },
	{ 0x00028001U, answer_power },
	{ 0x00030001U, answer_clock_state },
	{ 0x00038001U, answer_clock_state },
	{ 0x00030002U, answer_clock_rate },
	{ 0x00030004U, answer_clock_rate },	/* the highest */
	{ 0x00030007U, answer_clock_rate },	/* the lowest */
	{ 0x00030047U, answer_clock_rate },	/* as measured */
	{ 0x00038002U, answer_clock_rate },
	{ 0x00030003U, answer_voltage },
	{ 0x00030005U, answer_voltage },
	{ 0x00030008U, answer_voltage },
	{ 0x00030006U, answer_temperature },
	{ 0x0003000AU, answer_temperature },
	{ 0x00030030U, answer_power },		/* of a domain */
	{ 0x00038030U, answer_power },
	{ 0x00030041U, answer_expander },
	{ 0x00038041U, answer_expander },
	{ 0x00030043U, answer_expander },
	{ 0x00038043U, answer_expander },
	{ 0x00030046U, answer_zero },		/* throttled */
	{ 0x00030064U, answer_zero },		/* the flags for the next start */
	{ 0x00040013U, answer_zero },		/* the number of displays */
	{ 0x00030048U, answer_nothing },	/* the system is about to restart */
	{ 0x00060001U, answer_revisions }	/* the DMA channels */
};

static void tell_unknown(Bcm2835Mailbox *m, uint32 tag)
{
	uint32 i;

	for (i = 0U; i < m->unknown_count; i++) {
		if (m->unknown[i] == tag) {
			return;
		}
	}
	if (m->unknown_count < UNKNOWN_TAGS_TOLD) {
		m->unknown[m->unknown_count] = tag;
		m->unknown_count++;
		fprintf(stderr, "INFO: %s: the property 0x%08x is not there, it stays unanswered\n", m->node->path, tag);
	}
}

/* Answers one tag, whose header is at `at`, with room for `words` values. */
static void answer_tag(Bcm2835Mailbox *m, uint32 at, uint32 words)
{
	uint32 tag = m->message[at];
	TagValues values = { &m->message[at + TAG_HEADER], words };
	uint32 i;

	for (i = 0U; i < (sizeof(tags) / sizeof(tags[0])); i++) {
		if (tags[i].tag == tag) {
			m->message[at + 2U] = TAG_ANSWERED | tags[i].answer(m, tag, &values);
			return;
		}
	}
	tell_unknown(m, tag);
}

/*
 * All tags of the message of `words` words; FALSE: it does not begin with one.
 * What follows a tag and is none ends the list: vcgencmd leaves there what was in its memory.
 */
static std_bool answer_tags(Bcm2835Mailbox *m, uint32 words)
{
	uint32 at = MESSAGE_HEADER;

	while ((at < words) && (m->message[at] != 0U)) {
		uint32 room = 0U;
		std_bool fits = ((words - at) > TAG_HEADER) ? TRUE : FALSE;

		if (fits) {
			room = (m->message[at + 1U] / 4U) + (((m->message[at + 1U] % 4U) != 0U) ? 1U : 0U);
			fits = (room <= (words - at - TAG_HEADER)) ? TRUE : FALSE;
		}
		if (!fits) {
			return (at != MESSAGE_HEADER) ? TRUE : FALSE;
		}
		answer_tag(m, at, room);
		at += TAG_HEADER + room;
	}
	return TRUE;
}

/* The message in the memory at the letter's address is answered in its place. */
static void answer_message(Bcm2835Mailbox *m, uint32 letter)
{
	uint64 address = letter & ARM_ADDRESS_MASK & ~CHANNEL_MASK;
	uint32 size = 0U;
	std_bool good;

	if ((m->target_ops->memory_read(m->target, address, &size, sizeof(size)) != 0) ||
	    (size < (4U * (MESSAGE_HEADER + 1U))) || (size > sizeof(m->message)) ||
	    (m->target_ops->memory_read(m->target, address, m->message, size & ~3U) != 0)) {
		size = 4U * MESSAGE_HEADER;
		m->message[0] = size;
		good = FALSE;
	} else {
		good = answer_tags(m, size / 4U);
	}
	m->message[1] = good ? CODE_SUCCESS : CODE_ERROR;
	if (!good) {
		fprintf(stderr, "WARNING: %s: a wrong message of %u bytes at 0x%08llx\n", m->node->path, size, (unsigned long long)address);
	}
	(void)m->target_ops->memory_write(m->target, address, m->message, size & ~3U);
}

static void update_irq(Bcm2835Mailbox *m)
{
	std_bool level = (((m->config & CONFIG_DATA_IRQ) != 0U) && (m->count != 0U)) ? TRUE : FALSE;

	if (level != m->irq_level) {
		m->irq_level = level;
		(void)m->target_ops->irq_set(m->target, m->irq, level);
	}
}

static uint32 take_letter(Bcm2835Mailbox *m)
{
	uint32 letter;

	if (m->count == 0U) {
		return 0U;
	}
	letter = m->letters[m->first];
	m->first = (m->first + 1U) % LETTERS;
	m->count--;
	return letter;
}

/* A letter from the Arm. The sender sees the mailbox 1 full while there is no room for the answer. */
static void receive_letter(Bcm2835Mailbox *m, uint32 letter)
{
	if ((letter & CHANNEL_MASK) != CHANNEL_PROPERTY) {
		if (!m->told_channel) {
			m->told_channel = TRUE;
			fprintf(stderr, "INFO: %s: nobody answers on the channel %u\n", m->node->path, letter & CHANNEL_MASK);
		}
		return;
	}
	if (m->count == LETTERS) {
		return;
	}
	answer_message(m, letter);
	m->letters[(m->first + m->count) % LETTERS] = letter;
	m->count++;
}

static std_bool access_is_valid(const Bcm2835Mailbox *m, uint64 address, uint32 size)
{
	return (address >= m->base) && (address < (m->base + MAILBOX_REGISTERS)) && (size == 4U) && ((address & 3U) == 0U);
}

static sint32 mailbox_mmio_read(void *instance, uint64 address, uint32 size, uint64 *value)
{
	Bcm2835Mailbox *m = instance;

	if (!access_is_valid(m, address, size)) {
		return -1;
	}
	switch ((uint32)(address - m->base)) {
	case MAIL0_READ:
		*value = take_letter(m);
		update_irq(m);
		break;
	case MAIL0_PEEK:
		*value = (m->count != 0U) ? m->letters[m->first] : 0U;
		break;
	case MAIL0_STATUS:
		*value = (m->count == 0U) ? STATUS_EMPTY : ((m->count == LETTERS) ? (STATUS_FULL | m->count) : m->count);
		break;
	case MAIL0_CONFIG:
		*value = m->config;
		break;
	case MAIL1_STATUS:
		*value = (m->count == LETTERS) ? STATUS_FULL : STATUS_EMPTY;
		break;
	default:
		*value = 0U;
		break;
	}
	return 0;
}

static sint32 mailbox_mmio_write(void *instance, uint64 address, uint32 size, uint64 value)
{
	Bcm2835Mailbox *m = instance;

	if (!access_is_valid(m, address, size)) {
		return -1;
	}
	if ((address - m->base) == MAIL0_CONFIG) {
		m->config = (uint32)value & CONFIG_DATA_IRQ;
	} else if ((address - m->base) == MAIL1_WRITE) {
		receive_letter(m, (uint32)value);
	}
	update_irq(m);
	return 0;
}

static const AthrillDeviceMmioOps mailbox_mmio = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceMmioOps), mailbox_mmio_read, mailbox_mmio_write
};

/* A cell of an optional property, 0 without it */
static uint32 cell(const AthrillDeviceNode *node, const char *property, uint32 index)
{
	uint32 value;

	return (node->ops->get_u32(node->context, property, index, &value) == 0) ? value : 0U;
}

static sint32 read_clocks(Bcm2835Mailbox *m)
{
	static const char *const property = "athrill,clock-rates";
	const AthrillDeviceNode *node = m->node;
	uint32 id;
	uint32 i;

	for (i = 0U; node->ops->get_u32(node->context, property, CLOCK_CELLS * i, &id) == 0; i++) {
		FirmwareClock *clock = &m->clocks[i % CLOCKS_MAX];

		if ((i == CLOCKS_MAX) || (node->ops->get_u32(node->context, property, (CLOCK_CELLS * i) + 3U, &clock->maximum) != 0)) {
			fprintf(stderr, "%s: %s needs four cells for each of at most %u clocks\n", node->path, property, CLOCKS_MAX);
			return -1;
		}
		clock->id = id;
		clock->rate_at_reset = cell(node, property, (CLOCK_CELLS * i) + 1U);
		clock->minimum = cell(node, property, (CLOCK_CELLS * i) + 2U);
		m->clock_count = i + 1U;
	}
	return 0;
}

static sint32 read_board(Bcm2835Mailbox *m)
{
	static const uint8 default_mac[MAC_SIZE] = { 0x02U, 0U, 0U, 0U, 0U, 1U };
	const AthrillDeviceNode *node = m->node;
	const void *mac = default_mac;
	uint32 mac_size = MAC_SIZE;

	m->board_revision = cell(node, "athrill,board-revision", 0U);
	m->serial[1] = cell(node, "athrill,board-serial", 0U);
	m->serial[0] = cell(node, "athrill,board-serial", 1U);
	m->firmware_revision = cell(node, "athrill,firmware-revision", 0U);
	m->arm_memory[0] = cell(node, "athrill,arm-memory", 0U);
	m->arm_memory[1] = cell(node, "athrill,arm-memory", 1U);
	m->dma_channels = cell(node, "athrill,dma-channels", 0U);
	if ((node->ops->get_property != NULL) &&
	    (node->ops->get_property(node->context, "local-mac-address", &mac, &mac_size) == 0) && (mac_size != MAC_SIZE)) {
		fprintf(stderr, "%s: local-mac-address needs 6 bytes\n", node->path);
		return -1;
	}
	memcpy(m->mac, mac, MAC_SIZE);
	return read_clocks(m);
}

static sint32 mailbox_create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const AthrillDeviceNode *node = args->node;
	const AthrillDeviceTargetOps *ops = args->target_ops;
	Bcm2835Mailbox *m;
	uint64 size;

	if ((ops == NULL) || (ops->memory_read == NULL) || (ops->memory_write == NULL) || (ops->irq_set == NULL) ||
	    (node->ops->struct_size < sizeof(AthrillDeviceNodeOps)) || (node->ops->get_reg == NULL)) {
		return -1;
	}
	m = calloc(1U, sizeof(*m));
	if (m == NULL) {
		return -1;
	}
	m->node = node;
	m->target_ops = ops;
	m->target = args->target;
	if ((node->ops->get_reg(node->context, 0U, &m->base, &size) != 0) || (size < MAILBOX_REGISTERS)) {
		fprintf(stderr, "%s: reg is missing or too small\n", node->path);
		free(m);
		return -1;
	}
	if (read_board(m) != 0) {
		free(m);
		return -1;
	}
	*instance = m;
	return 0;
}

static sint32 mailbox_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Bcm2835Mailbox *m = instance;

	return args->resources->get_interrupt(args->context, NULL, 0U, &m->irq);
}

static sint32 mailbox_reset(void *instance)
{
	Bcm2835Mailbox *m = instance;
	uint32 i;

	m->config = 0U;
	m->first = 0U;
	m->count = 0U;
	m->domains = 0U;
	m->power = 0U;
	memset(m->expander, 0, sizeof(m->expander));
	for (i = 0U; i < m->clock_count; i++) {
		m->clocks[i].rate = m->clocks[i].rate_at_reset;
	}
	update_irq(m);
	return 0;
}

static sint32 mailbox_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	(void)instance;
	(void)now;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	return 0;
}

const AthrillDeviceModelOps athrill_device_bcm2835_mailbox_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2835-mailbox", "1", NULL,
	mailbox_create, free, &mailbox_mmio, NULL, NULL, NULL,
	mailbox_connect, mailbox_reset, mailbox_tick
};
