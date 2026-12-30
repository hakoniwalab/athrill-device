/*
 * The mailboxes between the Raspberry Pi's Arm cores and its firmware
 * (brcm,bcm2835-mbox, the same up to the BCM2711), and the firmware behind
 * them as far as an operating system asks it while it starts: the property
 * channel (8) with its tags. Written from Raspberry Pi's public description of
 * the "Mailbox property interface" and the numbers of the tags that Linux uses.
 *
 * A message is answered as soon as it is written. The firmware remembers the
 * settings of the clocks, power domains, GPIO expander and optional display.
 *
 *   reg, interrupts
 *   athrill,board-revision = <code>            0 without it
 *   athrill,board-serial = <high low>          0
 *   athrill,firmware-revision = <seconds>      0
 *   athrill,arm-memory = <base size>           0 0
 *   athrill,framebuffer-memory = <base size>   no display without it
 *   athrill,framebuffer-size = <width height>  1280 720
 *   athrill,screen-input = <&usb>              view only without it
 *   athrill,dma-channels = <mask>              those that are free for the Arm
 *   athrill,clock-rates = <id rate min max>... in Hz; the clocks there are
 *   local-mac-address = [..]                   02:00:00:00:00:01
 *
 * Left out: the other channels (a message tells when one is used),
 * sound, video, and running code on the GPU. A tag that is not
 * known is left unanswered, as the firmware does, and a message names it.
 *
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "models.h"
#include "screen_input.h"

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
#define MESSAGE_WORDS 2048U		/* vcgencmd has sent 4124 bytes since May 2026 */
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
#define PALETTE_ENTRIES 256U
#define GPU_ALIAS 0xC0000000U
#define FB_DISPLAYS 0x00040013U

typedef struct {
	ScreenFrame frame;
	uint32 size;			/* zero when released */
} Framebuffer;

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
	const AthrillDeviceResourceOps *resources;	/* with a viewer's port only */
	void *context;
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
	uint32 framebuffer_memory[2];
	uint32 screen_width;
	uint32 screen_height;
	Framebuffer fb;
	uint32 palette[PALETTE_ENTRIES];
	ScreenVnc *screen;
	uint16 port;			/* the viewer's; 0: none */
	std_bool wait;
	std_bool restoring;		/* the screen opens in loaded() */
	uint64 screen_interval;		/* clocks from one look at the viewer to the next: 1 ms */
	ScreenInputQueue input;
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
	uint32 bytes;			/* without the padding of the last word */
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

/* Never too hot, no turbo, no flags for the next start */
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

/* New revision codes give the memory in powers of two from 256 MiB. */
static uint32 board_megabytes(uint32 revision)
{
	uint32 code = (revision >> 20) & 7U;

	if ((revision & 0x800000U) != 0U) {
		return (code < 7U) ? (256U << code) : 0U;
	}
	revision &= 0xFFFFU;
	if (((revision >= 2U) && (revision <= 9U)) || (revision == 0x12U)) {
		return 256U;
	}
	if ((revision >= 0xDU) && (revision <= 0x15U)) {
		return 512U;
	}
	return 0U;
}

/* The number printed by measure_clock is different from the property id. */
static std_bool measure_clock(Bcm2835Mailbox *m, const char *name, char *out, uint32 room)
{
	static const struct {
		const char *name;
		uint32 number;
		uint32 id;
	} clocks[] = {
		{ "arm", 48U, 3U }, { "core", 1U, 4U }, { "h264", 28U, 6U },
		{ "isp", 42U, 7U }, { "v3d", 43U, 5U }, { "uart", 22U, 2U },
		{ "pwm", 25U, 10U }, { "emmc", 47U, 1U }, { "pixel", 29U, 9U },
		{ "vec", 10U, 0U }, { "hdmi", 9U, 0U }, { "dpi", 4U, 0U }
	};
	uint32 i;

	for (i = 0U; i < sizeof(clocks) / sizeof(clocks[0]); i++) {
		if (strcmp(name, clocks[i].name) == 0) {
			FirmwareClock *clock = (clocks[i].id != 0U) ? find_clock(m, clocks[i].id) : NULL;

			snprintf(out, room, "frequency(%u)=%u", clocks[i].number, (clock != NULL) ? clock->rate : 0U);
			return TRUE;
		}
	}
	return FALSE;
}

static std_bool run_command(Bcm2835Mailbox *m, const char *command, char *out, uint32 room)
{
	uint32 arm = m->arm_memory[1] >> 20;
	uint64 total = (uint64)board_megabytes(m->board_revision) << 20;

	if (strcmp(command, "measure_temp") == 0) {
		snprintf(out, room, "temp=%u.%u'C", TEMPERATURE_MILLIDEGREE / 1000U, (TEMPERATURE_MILLIDEGREE / 100U) % 10U);
	} else if (strncmp(command, "measure_clock ", 14U) == 0) {
		return measure_clock(m, command + 14U, out, room);
	} else if ((strcmp(command, "measure_volts") == 0) || (strcmp(command, "measure_volts core") == 0) ||
		   (strcmp(command, "measure_volts sdram_c") == 0) || (strcmp(command, "measure_volts sdram_i") == 0) ||
		   (strcmp(command, "measure_volts sdram_p") == 0)) {
		snprintf(out, room, "volt=%u.%04uV", VOLTAGE_MICROVOLT / 1000000U, (VOLTAGE_MICROVOLT / 100U) % 10000U);
	} else if (strcmp(command, "get_throttled") == 0) {
		snprintf(out, room, "throttled=0x0");
	} else if (strcmp(command, "get_mem arm") == 0) {
		snprintf(out, room, "arm=%uM", arm);
	} else if (strcmp(command, "get_mem gpu") == 0) {
		uint64 gpu = (total > m->arm_memory[1]) ? total - m->arm_memory[1] : 0U;

		snprintf(out, room, "gpu=%uM", (uint32)(gpu >> 20));
	} else if (strcmp(command, "version") == 0) {
		snprintf(out, room, "Athrill Raspberry Pi firmware model");
	} else if (strcmp(command, "commands") == 0) {
		snprintf(out, room, "commands=\"measure_temp, measure_clock, measure_volts, get_throttled, get_mem, version, commands\"");
	} else {
		return FALSE;
	}
	return TRUE;
}

static uint32 answer_command(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	char *command = (char *)v->values + 4U;
	uint32 room;

	(void)tag;
	if (v->bytes < 4U) {
		return v->bytes;
	}
	room = v->bytes - 4U;
	if ((memchr(command, '\0', room) != NULL) && run_command(m, command, command, room)) {
		v->values[0] = 0U;
	} else {
		v->values[0] = 1U;
		snprintf(command, room, "error=1 error_msg=\"Command not registered\"");
	}
	return v->bytes;
}

static uint32 answer_displays(Bcm2835Mailbox *m, uint32 tag, TagValues *v)
{
	(void)tag;
	set_value(v, 0U, (m->framebuffer_memory[1] != 0U) ? 1U : 0U);
	return 4U;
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
	{ 0x00030080U, answer_command },
	{ FB_DISPLAYS, answer_displays },
	{ 0x00030048U, answer_nothing },	/* the system is about to restart */
	{ 0x00060001U, answer_revisions }	/* the DMA channels */
};

/* The framebuffer tags in one message describe a single operation. */
#define FB_ALLOCATE 0x00040001U
#define FB_BLANK 0x00040002U
#define FB_PITCH 0x00040008U
#define FB_PALETTE 0x0004800BU
#define FB_RELEASE 0x00048001U
#define FB_SETTINGS 0x00040014U
#define FB_ID 0x00040016U
#define FB_SELECT 0x00048013U
#define FB_TEST 0x4000U
#define FB_SET 0x8000U

static std_bool framebuffer_tag(uint32 tag)
{
	uint32 property = tag & ~(FB_TEST | FB_SET);

	if ((property >= 0x00040003U) && (property <= 0x0004000AU) && (property != FB_PITCH)) {
		return ((tag & (FB_TEST | FB_SET)) != (FB_TEST | FB_SET));
	}
	return (tag == FB_ALLOCATE) || (tag == FB_BLANK) || (property == FB_PITCH) ||
	       (tag == FB_PALETTE) || (tag == FB_RELEASE) ||
	       (tag == FB_SETTINGS) || (tag == FB_ID) || (tag == FB_SELECT);
}

/* The same fields go in both directions for GET, TEST and SET. */
static uint32 frame_fields(ScreenFrame *f, uint32 tag, TagValues *v, std_bool read)
{
	uint32 *fields[4];
	uint32 count = 1U;
	uint32 i;

	switch (tag & 0xFFU) {
	case 3U:
		fields[0] = &f->width;
		fields[1] = &f->height;
		count = 2U;
		break;
	case 4U:
		fields[0] = &f->virtual_width;
		fields[1] = &f->virtual_height;
		count = 2U;
		break;
	case 5U:
		fields[0] = &f->depth;
		break;
	case 6U:
		fields[0] = &f->order;
		break;
	case 7U:
		fields[0] = &f->alpha;
		break;
	case 8U:
		fields[0] = &f->pitch;
		break;
	case 9U:
		fields[0] = &f->x;
		fields[1] = &f->y;
		count = 2U;
		break;
	default:
		count = 4U;
		for (i = 0U; i < count; i++) {
			fields[i] = &f->overscan[i];
		}
		break;
	}
	for (i = 0U; i < count; i++) {
		if (read) {
			*fields[i] = get_value(v, i);
		} else {
			set_value(v, i, *fields[i]);
		}
	}
	return 4U * count;
}

static uint32 frame_bytes(const Bcm2835Mailbox *m, ScreenFrame *f)
{
	uint64 pitch;

	if ((f->width == 0U) || (f->height == 0U) || (f->width > m->screen_width) || (f->height > m->screen_height) ||
	    (f->virtual_width < f->width) || (f->virtual_height < f->height) ||
	    (f->x > f->virtual_width - f->width) || (f->y > f->virtual_height - f->height) ||
	    ((f->depth != 16U) && (f->depth != 24U) && (f->depth != 32U)) || (f->order > 1U) || (f->alpha > 2U) ||
	    ((uint64)f->overscan[0] + f->overscan[1] >= f->height) ||
	    ((uint64)f->overscan[2] + f->overscan[3] >= f->width)) {
		return 0U;
	}
	pitch = (((uint64)f->virtual_width * (f->depth / 8U)) + 3U) & ~3ULL;
	if (pitch > m->framebuffer_memory[1] / f->virtual_height) {
		return 0U;
	}
	f->pitch = (uint32)pitch;
	return f->pitch * f->virtual_height;
}

static uint32 bus_address(const Framebuffer *fb)
{
	return (fb->size != 0U) ? GPU_ALIAS | fb->frame.address : 0U;
}

static uint32 display_settings(const Framebuffer *fb, TagValues *v)
{
	const ScreenFrame *f = &fb->frame;

	set_value(v, 0U, 0U);
	set_value(v, 1U, f->width);
	set_value(v, 2U, f->height);
	set_value(v, 3U, f->depth);
	set_value(v, 4U, f->pitch);
	set_value(v, 5U, f->virtual_width);
	set_value(v, 6U, f->virtual_height);
	set_value(v, 7U, f->x);
	set_value(v, 8U, f->y);
	set_value(v, 9U, bus_address(fb));
	return 40U;
}

static uint32 answer_palette(Bcm2835Mailbox *m, TagValues *v, std_bool accepted)
{
	uint32 first = get_value(v, 0U);
	uint32 count = get_value(v, 1U);

	if (!accepted || (first >= PALETTE_ENTRIES) || (count == 0U) ||
	    (count > PALETTE_ENTRIES - first) || (count + 2U > v->count)) {
		set_value(v, 0U, 1U);
	} else {
		memcpy(&m->palette[first], &v->values[2], count * 4U);
		set_value(v, 0U, 0U);
	}
	return 4U;
}

static uint32 answer_frame(Bcm2835Mailbox *m, Framebuffer *fb, uint32 tag, TagValues *v, std_bool accepted)
{
	switch (tag) {
	case FB_ALLOCATE:
		set_value(v, 0U, bus_address(fb));
		set_value(v, 1U, fb->size);
		return 8U;
	case FB_RELEASE:
		return 0U;
	case FB_BLANK:
		set_value(v, 0U, fb->frame.blank);
		return 4U;
	case FB_PALETTE:
		return answer_palette(m, v, accepted);
	case FB_SETTINGS:
		return display_settings(fb, v);
	case FB_SELECT:
	case FB_ID:
		set_value(v, 0U, 0U);	/* the only display */
		return 4U;
	default:
		return frame_fields(&fb->frame, tag, v, FALSE);
	}
}

typedef struct {
	Framebuffer fb;
	std_bool test;
	std_bool other;
	std_bool allocate;
	std_bool release;
	std_bool valid;
} FrameRequest;

/*
 * The value is an alignment, or the bus address of memory that the Arm has for the
 * picture: Raspberry Pi's driver for Linux gives it.
 */
static std_bool choose_address(const Bcm2835Mailbox *m, ScreenFrame *f, uint32 value)
{
	if ((value & GPU_ALIAS) == GPU_ALIAS) {
		f->address = value & ARM_ADDRESS_MASK;
		return TRUE;
	}
	f->address = m->framebuffer_memory[0];
	return (value != 0U) && ((value & (value - 1U)) == 0U) && ((f->address % value) == 0U);
}

static void read_frame_tag(const Bcm2835Mailbox *m, FrameRequest *request, uint32 tag, TagValues *v)
{
	ScreenFrame *f = &request->fb.frame;

	if ((tag & FB_TEST) != 0U) {
		request->test = TRUE;
	} else {
		request->other = TRUE;
	}
	if (tag == FB_ALLOCATE) {
		request->allocate = TRUE;
		if (!choose_address(m, f, get_value(v, 0U))) {
			request->valid = FALSE;
		}
	} else if (tag == FB_RELEASE) {
		request->release = TRUE;
	} else if (tag == FB_BLANK) {
		f->blank = (get_value(v, 0U) & 1U) != 0U;
	} else if (((tag & (FB_SET | FB_TEST)) != 0U) && (tag != FB_PALETTE) && (tag != FB_SELECT)) {
		if (frame_fields(f, tag, v, TRUE) > v->bytes) {
			request->valid = FALSE;
		}
	}
}

/* The Arm can give a picture its own memory. An address where there is none would show nothing. */
static std_bool memory_is_there(const Bcm2835Mailbox *m, uint32 address, uint32 bytes)
{
	const uint32 *areas[] = { m->arm_memory, m->framebuffer_memory };
	uint32 i;

	for (i = 0U; i < 2U; i++) {
		if ((address >= areas[i][0]) && (((uint64)address + bytes) <= ((uint64)areas[i][0] + areas[i][1]))) {
			return TRUE;
		}
	}
	return FALSE;
}

static std_bool apply_frame(Bcm2835Mailbox *m, FrameRequest *request)
{
	uint32 bytes = frame_bytes(m, &request->fb.frame);

	if (!request->valid || (bytes == 0U) || (request->allocate && request->release)) {
		return FALSE;
	}
	if (request->allocate) {
		if (!memory_is_there(m, request->fb.frame.address, bytes)) {
			return FALSE;
		}
		request->fb.size = bytes;
	} else if (request->release) {
		request->fb.size = 0U;
	} else if (!request->test && (m->fb.size != 0U) && (bytes != m->fb.size)) {
		return FALSE;
	}
	if (!request->test) {
		m->fb = request->fb;
	}
	return TRUE;
}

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

/* Answers one tag whose header is at `at`. */
static void answer_tag(Bcm2835Mailbox *m, uint32 at, TagValues *values)
{
	uint32 tag = m->message[at];
	uint32 i;

	for (i = 0U; i < (sizeof(tags) / sizeof(tags[0])); i++) {
		if (tags[i].tag == tag) {
			m->message[at + 2U] = TAG_ANSWERED | tags[i].answer(m, tag, values);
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
	FrameRequest request = { .fb = m->fb, .valid = TRUE };
	std_bool display = (m->framebuffer_memory[1] != 0U);
	std_bool accepted = FALSE;
	uint32 at = MESSAGE_HEADER;
	uint32 end;

	while ((at < words) && (m->message[at] != 0U)) {
		uint32 bytes;
		uint32 room;

		if ((words - at) <= TAG_HEADER) {
			break;
		}
		bytes = m->message[at + 1U];
		room = (bytes / 4U) + ((bytes % 4U) != 0U);
		if (room > words - at - TAG_HEADER) {
			break;
		}
		if (display && (m->message[at] == FB_DISPLAYS)) {
			request.other = TRUE;
		} else if (display && framebuffer_tag(m->message[at])) {
			TagValues v = { &m->message[at + TAG_HEADER], bytes / 4U, bytes };

			read_frame_tag(m, &request, m->message[at], &v);
		}
		at += TAG_HEADER + room;
	}
	if ((at == MESSAGE_HEADER) && (m->message[at] != 0U)) {
		return FALSE;
	}
	if (request.test && request.other) {
		return FALSE;
	}
	if (request.test || request.other) {
		accepted = apply_frame(m, &request);
	}
	end = at;
	for (at = MESSAGE_HEADER; at < end; at += TAG_HEADER + (m->message[at + 1U] + 3U) / 4U) {
		uint32 tag = m->message[at];
		uint32 bytes = m->message[at + 1U];
		TagValues v = { &m->message[at + TAG_HEADER], bytes / 4U, bytes };

		if (display && framebuffer_tag(tag)) {
			Framebuffer *fb = accepted ? &request.fb : &m->fb;

			m->message[at + 2U] = TAG_ANSWERED | answer_frame(m, fb, tag, &v, accepted);
		} else {
			v.count = (bytes + 3U) / 4U;
			answer_tag(m, at, &v);
		}
	}
	return TRUE;
}

/* The message in the memory at the letter's address is answered in its place. */
static void answer_message(Bcm2835Mailbox *m, uint32 letter)
{
	uint64 address = letter & ARM_ADDRESS_MASK & ~CHANNEL_MASK;
	uint32 size;
	uint32 sent = 0U;
	std_bool good;

	if ((m->target_ops->memory_read(m->target, address, &sent, sizeof(sent)) != 0) ||
	    (sent < (4U * (MESSAGE_HEADER + 1U))) || (sent > sizeof(m->message)) ||
	    (m->target_ops->memory_read(m->target, address, m->message, sent & ~3U) != 0)) {
		size = 4U * MESSAGE_HEADER;
		m->message[0] = size;
		good = FALSE;
	} else {
		size = sent;
		good = answer_tags(m, size / 4U);
	}
	m->message[1] = good ? CODE_SUCCESS : CODE_ERROR;
	if (!good) {
		fprintf(stderr, "WARNING: %s: a wrong message of %u bytes at 0x%08llx\n", m->node->path, sent, (unsigned long long)address);
	}
	/* The letter comes back all the same: the GPU does not hear that nothing took its answer. */
	if ((m->target_ops->memory_write(m->target, address, m->message, size & ~3U) != 0) && good) {
		fprintf(stderr, "WARNING: %s: the answer at 0x%08llx cannot be written\n", m->node->path, (unsigned long long)address);
	}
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

static sint32 read_display(Bcm2835Mailbox *m)
{
	const AthrillDeviceNode *node = m->node;
	const char *memory = "athrill,framebuffer-memory";
	const char *size = "athrill,framebuffer-size";
	uint32 *base = &m->framebuffer_memory[0];
	uint32 *length = &m->framebuffer_memory[1];
	uint64 arm_end = (uint64)m->arm_memory[0] + m->arm_memory[1];
	uint32 extra;

	if (node->ops->get_u32(node->context, memory, 0U, base) != 0) {
		return 0;
	}
	m->screen_width = 1280U;
	m->screen_height = 720U;
	if ((node->ops->get_u32(node->context, memory, 1U, length) != 0) ||
	    (node->ops->get_u32(node->context, memory, 2U, &extra) == 0) ||
	    (*length == 0U) || ((uint64)*base + *length > ARM_ADDRESS_MASK + 1U) ||
	    ((*base < arm_end) && ((uint64)*base + *length > m->arm_memory[0]))) {
		fprintf(stderr, "%s: %s needs a base and size outside the Arm's memory\n", node->path, memory);
		return -1;
	}
	if (node->ops->get_u32(node->context, size, 0U, &m->screen_width) == 0) {
		if ((node->ops->get_u32(node->context, size, 1U, &m->screen_height) != 0) ||
		    (node->ops->get_u32(node->context, size, 2U, &extra) == 0) ||
		    (m->screen_width == 0U) || (m->screen_height == 0U) ||
		    (m->screen_width > 65535U) || (m->screen_height > 65535U) ||
		    ((uint64)m->screen_width * m->screen_height > UINT32_MAX / 4U)) {
			fprintf(stderr, "%s: %s has an invalid screen size\n", node->path, size);
			return -1;
		}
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
	if (read_display(m) != 0) {
		return -1;
	}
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
	if ((read_board(m) != 0) || (screen_input_init(&m->input) != 0)) {
		free(m);
		return -1;
	}
	*instance = m;
	return 0;
}

static void mailbox_destroy(void *instance)
{
	Bcm2835Mailbox *m = instance;

	screen_input_close(&m->input, m->screen);
	free(m);
}

static sint32 open_screen(Bcm2835Mailbox *m)
{
	if (m->port == 0U) {
		return 0;
	}
	m->screen = screen_vnc_open(&m->port, m->wait, m->screen_width, m->screen_height,
		m->input.ops != NULL ? screen_input_event : NULL, &m->input);
	return (m->screen != NULL) ? 0 : -1;
}

static sint32 mailbox_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Bcm2835Mailbox *m = instance;
	const AthrillDeviceTargetOps *ops = m->target_ops;

	if (args->resources->get_interrupt(args->context, NULL, 0U, &m->irq) != 0 ||
	    screen_input_connect(&m->input, m->node, args, m->screen_width, m->screen_height) != 0) {
		return -1;
	}
	if (m->framebuffer_memory[1] == 0U) {
		return 0;
	}
	if (screen_vnc_port(m->target_ops, m->target, m->node->path, &m->port, &m->wait) != 0) {
		return -1;
	}
	m->resources = args->resources;
	m->context = args->context;
	if (m->port == 0U) {
		return 0;
	}
	if (m->target_ops->time_frequency_hz == NULL) {
		return -1;
	}
	m->screen_interval = m->target_ops->time_frequency_hz(m->target) / 1000U;
	m->restoring = (ops->abi_minor >= 36U) && (ops->struct_size >= sizeof(*ops)) && (ops->restoring != NULL) &&
		ops->restoring(m->target);
	return m->restoring ? 0 : open_screen(m);
}

#if defined(ATHRILL_DEVICE_NET_TESTING) && !defined(_WIN32)
sint32 mailbox_test_open_screen(void *instance, NetSocket socket)
{
	Bcm2835Mailbox *m = instance;

	m->screen = screen_vnc_test_open(socket, m->screen_width, m->screen_height,
		m->input.ops != NULL ? screen_input_event : NULL, &m->input);
	return (m->screen != NULL) ? 0 : -1;
}
#endif

static sint32 mailbox_reset(void *instance)
{
	Bcm2835Mailbox *m = instance;
	uint32 i;

	m->config = 0U;
	m->first = 0U;
	m->count = 0U;
	m->domains = 0U;
	m->power = 0U;
	memset(&m->fb, 0, sizeof(m->fb));
	memset(m->palette, 0, sizeof(m->palette));
	m->fb.frame.address = m->framebuffer_memory[0];
	m->fb.frame.width = m->screen_width;
	m->fb.frame.height = m->screen_height;
	m->fb.frame.virtual_width = m->screen_width;
	m->fb.frame.virtual_height = m->screen_height;
	m->fb.frame.depth = 32U;
	m->fb.frame.order = 1U;
	m->fb.frame.alpha = 2U;
	m->fb.frame.pitch = m->screen_width * 4U;
	memset(m->expander, 0, sizeof(m->expander));
	for (i = 0U; i < m->clock_count; i++) {
		m->clocks[i].rate = m->clocks[i].rate_at_reset;
	}
	update_irq(m);
	return 0;
}

static sint32 mailbox_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Bcm2835Mailbox *m = instance;

	(void)now;
	result->can_skip = TRUE;
	if (m->screen == NULL) {
		result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
		result->contract = ATHRILL_DEVICE_TICK_NONE;
		return 0;
	}
	screen_input_tick(&m->input);
	screen_vnc_tick(m->screen, (m->fb.size != 0U) ? &m->fb.frame : NULL, m->target_ops, m->target);
	result->next_event_interval = m->screen_interval;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	return 0;
}

static void mailbox_ask(void *instance, const AthrillStateIo *io)
{
	Bcm2835Mailbox *m = instance;

	if (m->screen != NULL) {
		io->outside(io->context, "VNC screen", "DEVICE_CONFIG_SCREEN_VNC_PORT");
	}
}

static void frame_state(Bcm2835Mailbox *m, const AthrillStateIo *io)
{
	Framebuffer *fb = &m->fb;
	ScreenFrame f = fb->frame;
	uint32 pitch;
	uint32 size;
	uint32 bytes;
	uint32 i;

	f.width = ATHRILL_STATE_U32(io, fb, frame.width, UINT32_MAX);
	f.height = ATHRILL_STATE_U32(io, fb, frame.height, UINT32_MAX);
	f.virtual_width = ATHRILL_STATE_U32(io, fb, frame.virtual_width, UINT32_MAX);
	f.virtual_height = ATHRILL_STATE_U32(io, fb, frame.virtual_height, UINT32_MAX);
	f.depth = ATHRILL_STATE_U32(io, fb, frame.depth, UINT32_MAX);
	f.order = ATHRILL_STATE_U32(io, fb, frame.order, UINT32_MAX);
	f.alpha = ATHRILL_STATE_U32(io, fb, frame.alpha, UINT32_MAX);
	pitch = ATHRILL_STATE_U32(io, fb, frame.pitch, UINT32_MAX);
	f.x = ATHRILL_STATE_U32(io, fb, frame.x, UINT32_MAX);
	f.y = ATHRILL_STATE_U32(io, fb, frame.y, UINT32_MAX);
	for (i = 0U; i < 4U; i++) {
		f.overscan[i] = ATHRILL_STATE_U32(io, fb, frame.overscan[i], UINT32_MAX);
	}
	f.address = ATHRILL_STATE_U32(io, fb, frame.address, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, fb, frame.blank);
	size = ATHRILL_STATE_U32(io, fb, size, UINT32_MAX);
	if (size != 0U) {
		bytes = frame_bytes(m, &f);
		if ((bytes != size) || (f.pitch != pitch) || !memory_is_there(m, f.address, bytes)) {
			io->refuse(io->context, "invalid framebuffer");
		}
	}
}

static void mailbox_fields(void *instance, const AthrillStateIo *io)
{
	Bcm2835Mailbox *m = instance;
	uint32 first;
	uint32 count;
	uint32 i;
	uint32 k;

	ATHRILL_STATE_BOOL(io, m, irq_level);
	ATHRILL_STATE_U32(io, m, config, CONFIG_DATA_IRQ);
	first = ATHRILL_STATE_U32(io, m, first, LETTERS - 1U);
	count = ATHRILL_STATE_U32(io, m, count, LETTERS);
	for (i = 0U; i < count; i++) {
		ATHRILL_STATE_U32(io, m, letters[(first + i) % LETTERS], UINT32_MAX);
	}
	frame_state(m, io);
	for (i = 0U; i < m->clock_count; i++) {
		ATHRILL_STATE_U32(io, m, clocks[i].rate, UINT32_MAX);
	}
	ATHRILL_STATE_U32(io, m, domains, UINT32_MAX);
	ATHRILL_STATE_U32(io, m, power, UINT32_MAX);
	for (i = 0U; i < EXPANDER_PINS; i++) {
		for (k = 0U; k < EXPANDER_VALUES; k++) {
			ATHRILL_STATE_U32(io, m, expander[i][k], UINT32_MAX);
		}
	}
	count = ATHRILL_STATE_U32(io, m, unknown_count, UNKNOWN_TAGS_TOLD);
	for (i = 0U; i < count; i++) {
		ATHRILL_STATE_U32(io, m, unknown[i], UINT32_MAX);
	}
	ATHRILL_STATE_BOOL(io, m, told_channel);
	if (m->input.ops != NULL) {
		screen_input_state(&m->input, io);
	}
}

static void mailbox_loaded(void *instance)
{
	Bcm2835Mailbox *m = instance;

	if (m->input.ops != NULL) {
		screen_input_loaded(&m->input);
	}
	m->restoring = FALSE;
	(void)open_screen(m);
	if ((m->screen != NULL) && (m->resources->request_tick != NULL)) {
		m->resources->request_tick(m->context);	/* the saved run may have had no screen to look at */
	}
}

static const AthrillDeviceStateOps mailbox_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "brcm,bcm2835-mbox", 1, mailbox_ask, mailbox_fields, mailbox_loaded, NULL
};

const AthrillDeviceModelOps athrill_device_bcm2835_mailbox_model = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR,
	sizeof(AthrillDeviceModelOps), "bcm2835-mailbox", "1", NULL,
	mailbox_create, mailbox_destroy, &mailbox_mmio, NULL, NULL, NULL,
	mailbox_connect, mailbox_reset, mailbox_tick, NULL, NULL, &mailbox_state
};
