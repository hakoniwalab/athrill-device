/* docs/design/state/bcm2835-mailbox.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, RESET, TAG, LIST };
enum { TAKE = 0, PEEK = 0x10, STATUS = 0x18, CONFIG = 0x1c, SEND = 0x20, ROOM = 0x38, END = 0x40 };
enum { BARE, DISPLAY, CONFIG_COUNT };
enum { WORDS = 80, CLOCKS = 2, LETTERS = 8 };
#define BASE 0x3f00b880U
#define PLACE 0x1000U
#define FULL 0x80000000U
#define NOTHING 0x40000000U
#define ANSWERED 0x80000000U
#define PICTURES 0x1c000000U
#define GPU 0xc0000000U

/* P */
enum { REVISION = 0x902120, FIRMWARE = 0x68000000, SERIAL_HIGH = 0x10000000, SERIAL_LOW = 0x1234, ARM_SIZE = 0x1c000000, CHANNELS = 0x7f35 };
static const uint32 clocks[CLOCKS][4] = {{3, 1000, 600, 1200}, {4, 400, 250, 500}};	/* id, at reset, least, most */
static const uint8 mac[6] = {2, 0, 0, 0, 0, 1};

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_bcm2835_mailbox_model;

typedef struct {
	unsigned config;
	void *mailbox;
	uint64 size;
	uint32 memory[WORDS + 1];
	AthrillDeviceNode node;
	AthrillDeviceTargetOps target;
	AthrillDeviceResourceOps resources;
} World;

static sint32 get_reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	*address = BASE;
	*size = ((World *)context)->size;
	return index == 0U ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	static const struct { const char *name; uint32 count, cells[2]; } properties[] = {
		{"athrill,board-revision", 1, {REVISION}}, {"athrill,board-serial", 2, {SERIAL_HIGH, SERIAL_LOW}},
		{"athrill,firmware-revision", 1, {FIRMWARE}}, {"athrill,arm-memory", 2, {0, ARM_SIZE}},
		{"athrill,dma-channels", 1, {CHANNELS}}, {"athrill,framebuffer-memory", 2, {PICTURES, 0x1000000}}
	};
	const World *w = context;
	for (uint32 i = 0; i < PART_COUNT(properties); i++) {
		if (strcmp(name, properties[i].name) == 0) {
			if (index >= properties[i].count || (i == 5U && w->config != DISPLAY)) {
				return -1;
			}
			*value = properties[i].cells[index];
			return 0;
		}
	}
	if (strcmp(name, "athrill,clock-rates") == 0 && index < 4U * CLOCKS) {
		*value = clocks[index / 4U][index % 4U];
		return 0;
	}
	return -1;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	line->value = 5;
	return index == 0U ? 0 : -1;
}

static sint32 irq_set(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	(void)context;
	part_touch();
	part_output(level ? 'i' : 'j', line.value);
	return 0;
}

static sint32 memory_read(void *context, uint64 address, void *data, uint32 size)
{
	World *w = context;
	part_touch();
	if (address != PLACE || size > sizeof(w->memory)) {
		return -1;
	}
	memcpy(data, w->memory, size);
	return 0;
}

static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	World *w = context;
	part_touch();
	if (address != PLACE || size > sizeof(w->memory)) {
		return -1;
	}
	memcpy(w->memory, data, size);
	return 0;
}

static World *create_world(unsigned config, uint64 size)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_reg = get_reg, .get_u32 = get_u32 };
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->size = size;
	w->node = (AthrillDeviceNode){ .path = "/mailbox", .ops = &node, .context = w };
	w->target = (AthrillDeviceTargetOps){
		.struct_size = sizeof(w->target), .irq_set = irq_set, .memory_read = memory_read, .memory_write = memory_write
	};
	w->resources = (AthrillDeviceResourceOps){ .struct_size = sizeof(w->resources), .get_interrupt = get_interrupt };
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = create_world(config, END);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&w->resources, w};
	(void)restoring;
	if (model->create(&create, &w->mailbox) != 0 || model->connect(w->mailbox, &connect) != 0 || model->reset(w->mailbox) != 0) {
		part_fail("cannot create the mailbox");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->mailbox);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->mailbox; }
static void carry(void *from, void *to) { memcpy(((World *)to)->memory, ((World *)from)->memory, sizeof(((World *)to)->memory)); }

/* Messages with more than one tag, and wrong ones. The size is worked out where it is 0. */
#define T(tag, bytes) (tag), (bytes), 0
static const uint32 lists[][34] = {
	{0, 0, T(0x48003, 8), 640, 480, T(0x48004, 8), 656, 960, T(0x48005, 4), 16, T(0x40001, 8), 4096, 0, T(0x40008, 4), 0, 0},
	{0, 0, T(0x40001, 8), 16, 0, T(0x40014, 40), 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
	{0, 0, T(0x40001, 8), 0xdc100000, 0, 0},
	{0, 0, T(0x40001, 8), 3, 0, 0},
	{0, 0, T(0x48001, 0), 0},
	{0, 0, T(0x48001, 0), T(0x40001, 8), 16, 0, 0},
	{0, 0, T(0x44003, 8), 320, 200, T(0x44005, 4), 24, 0},
	{0, 0, T(0x44005, 4), 32, T(0x40013, 4), 0, 0},
	{0, 0, T(0x48009, 8), 8, 100, T(0x40009, 8), 0, 0, 0},
	{0, 0, T(0x4800a, 16), 1, 2, 3, 4, T(0x48006, 4), 0, T(0x48007, 4), 1, T(0x40002, 4), 1, T(0x40016, 4), 5, T(0x48013, 4), 5, 0},
	{0, 0, T(0x4800b, 16), 254, 2, 11, 22, T(0x4800b, 12), 255, 2, 33, 0},
	{0, 0, T(0x38041, 8), 130, 1, T(0x30041, 8), 130, 0, T(0x30043, 20), 130, 0, 0, 0, 0, 0},
	{0, 0, T(0x38043, 24), 133, 1, 0, 1, 1, 1, T(0x30043, 20), 133, 0, 0, 0, 0, T(0x30041, 8), 133, 0, 0},
	{0, 0, T(0x30041, 8), 127, 9, T(0x30041, 8), 136, 9, 0},
	{0, 0, T(0x1, 0xfffffffd), 5, 0},	/* longer than the message */
	{0, 0, 7, 0},				/* not a whole tag */
	{0, 0, T(0x1, 4), 0, 7, 0},		/* the same behind one */
	{8, 0, 0}, {0x2004, 0, 0}, {14, 0, 0, 0},
	{0, 0, T(0x48003, 4), 640, 0},
	{0, 0, T(0x1, 2), 0, 0}, {0, 0, T(0x10007, 8), 0, 0, 0}, {0, 0, 0},
	{0, 0, T(0x40006, 4), 0, T(0x40007, 4), 0, T(0x40009, 8), 0, 0, T(0x4000a, 16), 0, 0, 0, 0, 0},	/* what list 9 sets */
	{0, 0, T(0x48005, 4), 8, T(0x40002, 4), 0, T(0x40014, 40), 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},	/* refused: the old picture's */
	{0, 0, T(0x99001, 4), 0, T(0x99002, 4), 0, T(0x99001, 4), 0, 0}
};
static const char *const commands[] = {
	"measure_clock arm", "measure_clock core", "measure_clock hdmi", "measure_clock no", "measure_temp", "measure_volts core", "get_throttled",
	"get_mem arm", "get_mem gpu", "version", "commands", "no"
};
enum { FIRST_COMMAND = PART_COUNT(lists), TIGHT = FIRST_COMMAND + PART_COUNT(commands), SET_PINS, GET_PINS, GET_LEVELS, MESSAGES };

static void put_list(uint32 *memory, uint32 n)
{
	memset(memory, 0, WORDS * 4U);
	if (n < FIRST_COMMAND) {
		uint32 last = 33;
		memcpy(memory, lists[n], sizeof(lists[n]));
		while (last > 0U && lists[n][last] == 0U) {
			last--;
		}
		/* The end's 0, and for one or two that are all zeros behind it */
		memory[0] = memory[0] != 0U ? memory[0] : 4U * (last + 12U);
		return;
	}
	if (n > TIGHT) {	/* all pins of the expander */
		static const uint32 tag[] = {0x38043, 0x30043, 0x30041}, words[] = {6, 5, 2};
		uint32 at = 2, kind = n - SET_PINS;
		for (uint32 pin = 128; pin < 136U; pin++) {
			memory[at] = tag[kind];
			memory[at + 1U] = 4U * words[kind];
			memory[at + 3U] = pin;
			for (uint32 i = 1; kind == 0U && i < 6U; i++) {
				memory[at + 3U + i] = pin * 8U + i;
			}
			at += 3U + words[kind];
		}
		memory[0] = 4U * (at + 1U);
		return;
	}
	memory[0] = 36U * 4U;
	memory[2] = 0x30080;
	memory[3] = n == TIGHT ? 3U : 120U;
	strcpy((char *)&memory[6], commands[(n - FIRST_COMMAND) % PART_COUNT(commands)]);
}

static void put_message(uint32 *memory, const PartEvent *e)
{
	if (e->op == LIST) {
		put_list(memory, (uint32)e->a % MESSAGES);
		return;
	}
	memset(memory, 0, WORDS * 4U);
	memory[0] = 18U * 4U;
	memory[2] = (uint32)e->a;
	memory[3] = 40;
	memory[5] = (uint32)e->b;
	memory[6] = (uint32)(e->b >> 32);
}

static void show_message(const uint32 *memory)
{
	uint32 sum = 0;
	for (uint32 i = 0; i < WORDS; i++) {
		sum = sum * 31U + memory[i];
	}
	part_output('m', memory[1]);
	part_output('t', memory[4]);
	part_output('u', memory[5]);
	part_output('v', memory[6]);
	part_output('=', sum);
}

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

static uint64 apply(World *w, const PartEvent *e, uint64 clock)
{
	uint64 value = 0;
	AthrillDeviceTickResult result = {0};
	switch (e->op) {
	case TICK:
		if (model->tick(w->mailbox, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_NONE || !result.can_skip) {
			part_fail("the tick does something");
		}
		return result.next_event_interval;
	case READ:
		return model->mmio->read(w->mailbox, BASE + offset_of(e), size_of(e), &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->mailbox, BASE + offset_of(e), size_of(e), e->b);
	case TAG:
	case LIST:
		put_message(w->memory, e);
		(void)model->mmio->write(w->mailbox, BASE + SEND, 4, GPU | PLACE | 8U);
		show_message(w->memory);
		return 0;
	default:
		return (uint64)(int64_t)model->reset(w->mailbox);
	}
}

/* The notes on stderr show here: each comes once. */
static uint64 noted(World *w)
{
	PartX *saved = part_save(w);
	if (saved == NULL) {
		return 0;	/* a broken state cannot be saved */
	}
	uint64 value = part_value(saved, "told_channel") << 8 | part_value(saved, "unknown_count");
	part_free(saved);
	return value;
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	std_bool watched = w->config == BARE && e->op != READ && e->op != TICK && e->op != RESET;
	uint64 before = watched ? noted(w) : 0U, result = apply(w, e, clock), after = watched ? noted(w) : 0U;
	if (after != before) {
		part_output('n', after - before);
	}
	return result;
}

/* F */

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) X(W01) X(W02) X(W03) X(W04) X(W05) X(I01) \
	X(M01) X(M02) X(M03) X(M04) X(M05) X(M06) X(T01) X(T02) X(T03) X(T04) X(T05) X(T06) X(T07) X(T08) X(T09) X(T10) X(T11) X(T12) \
	X(V01) X(V02) X(V03) X(V04) X(G01) X(G02) X(G03) X(G04) X(G05) X(G06) X(G07) X(G08) X(G09) X(G10)
PART_LINES(LINES);

/* As the tags have them: 3 width, height; 4 virtual ones; 5 depth; 6 order; 7 alpha; 8 pitch; 9 x, y; 10 overscan */
enum { WIDE, HIGH, V_WIDE, V_HIGH, DEPTH, ORDER, ALPHA, PITCH, X_AT, Y_AT, TOP, BOTTOM, LEFT, RIGHT, FIELDS };
typedef struct {
	uint32 v[FIELDS], address, size;
	std_bool blank;
} Frame;

typedef struct {
	unsigned config;
	uint32 on, letters[LETTERS], first, count, rate[CLOCKS], domains, power, expander[8][5], unknown[16], unknowns, memory[WORDS + 1];
	Frame frame;
	std_bool irq, told;
} F;

static void interrupt(F *f)
{
	std_bool level = f->on && f->count != 0U;
	L(I01);
	if (level != f->irq) {
		f->irq = level;
		part_output(level ? 'i' : 'j', 5);
	}
}

static uint32 get(const uint32 *v, uint32 bytes, uint32 i) { return i < (bytes + 3U) / 4U ? v[i] : 0U; }
static void put(uint32 *v, uint32 bytes, uint32 i, uint32 value)
{
	if (i < (bytes + 3U) / 4U) {
		v[i] = value;
	}
}

static int clock_of(uint32 id) { return id == clocks[0][0] ? 0 : id == clocks[1][0] ? 1 : -1; }

static void command(const F *f, uint32 *v, uint32 bytes)
{
	char *text = (char *)&v[1], answer[128] = "";
	uint32 room = bytes - 4U;
	L(V01);
	if (memchr(text, 0, room) == NULL) {
		text = NULL;
	} else if (strcmp(text, "measure_clock arm") == 0) {
		L(V02);
		snprintf(answer, sizeof(answer), "frequency(48)=%u", (unsigned)f->rate[0]);
	} else if (strcmp(text, "measure_clock core") == 0) {
		snprintf(answer, sizeof(answer), "frequency(1)=%u", (unsigned)f->rate[1]);
	} else {
		static const char *const fixed[][2] = {
			{"measure_clock hdmi", "frequency(9)=0"}, {"measure_temp", "temp=45.0'C"}, {"measure_volts core", "volt=1.2000V"},
			{"get_throttled", "throttled=0x0"}, {"get_mem arm", "arm=448M"}, {"get_mem gpu", "gpu=64M"},
			{"version", "Athrill Raspberry Pi firmware model"},
			{"commands", "commands=\"measure_temp, measure_clock, measure_volts, get_throttled, get_mem, version, commands\""}
		};
		L(V03);
		for (uint32 i = 0; i < PART_COUNT(fixed); i++) {
			if (strcmp(text, fixed[i][0]) == 0) {
				strcpy(answer, fixed[i][1]);
			}
		}
	}
	v[0] = answer[0] == 0;
	if (v[0]) {
		L(V04);
		strcpy(answer, "error=1 error_msg=\"Command not registered\"");
	}
	if (room != 0U) {
		uint32 size = (uint32)strlen(answer) + 1U;
		memcpy((char *)&v[1], answer, size < room ? size : room);
		((char *)&v[1])[(size < room ? size : room) - 1U] = 0;
	}
}

/* The size of the answer, or UINT32_MAX: nobody knows the tag */
static uint32 answer(F *f, uint32 tag, uint32 *v, uint32 bytes)
{
	uint32 id = get(v, bytes, 0), wanted = get(v, bytes, 1);
	int c = clock_of(id);
	switch (tag) {
	case 0x1: case 0x2: case 0x10001: case 0x10002: case 0x60001: case 0x30046: case 0x30064: case 0x40013:
		L(T01);
		put(v, bytes, 0, tag == 1U ? FIRMWARE : tag == 0x10002U ? REVISION : tag == 0x60001U ? CHANNELS : 0U);
		return 4;
	case 0x3:
		for (uint32 i = 0; i < 5U; i++) {
			put(v, bytes, i, 0);
		}
		return 20;
	case 0x10003:
		L(T02);
		put(v, bytes, 0, mac[0] | (uint32)mac[1] << 8 | (uint32)mac[2] << 16 | (uint32)mac[3] << 24);
		put(v, bytes, 1, mac[4] | (uint32)mac[5] << 8);
		return 6;
	case 0x10004:
		put(v, bytes, 0, SERIAL_LOW);
		put(v, bytes, 1, SERIAL_HIGH);
		return 8;
	case 0x10005: case 0x10006:
		L(T03);
		put(v, bytes, 0, tag == 0x10005U ? 0 : ARM_SIZE);
		put(v, bytes, 1, tag == 0x10005U ? ARM_SIZE : 0);
		return 8;
	case 0x10007:
		L(T04);
		for (uint32 i = 0; i < CLOCKS; i++) {
			put(v, bytes, 2U * i, 0);
			put(v, bytes, 2U * i + 1U, clocks[i][0]);
		}
		return 8 * CLOCKS;
	case 0x20001: case 0x28001: case 0x30030: case 0x38030: {
		uint32 *on = (tag & 0xffU) == 0x30U ? &f->domains : &f->power, mask = 1U << (id & 31U);
		L(T05);
		if (tag & 0x8000U) {
			L(T06);
			*on = wanted & 1U ? *on | mask : *on & ~mask;
		}
		put(v, bytes, 1, (*on & mask) != 0U);
		return 8;
	}
	case 0x30001: case 0x38001:
		L(T07);
		put(v, bytes, 1, c >= 0 ? 1 : 2);
		return 8;
	case 0x38002:
		if (c >= 0) {
			L(T08);
			f->rate[c] = wanted < clocks[c][2] ? clocks[c][2] : wanted > clocks[c][3] ? clocks[c][3] : wanted;
		}
		/* fall through */
	case 0x30002: case 0x30047:
		put(v, bytes, 1, c >= 0 ? f->rate[c] : 0U);
		return 8;
	case 0x30004: case 0x30007:
		L(T09);
		put(v, bytes, 1, c >= 0 ? clocks[c][tag == 0x30004U ? 3 : 2] : 0U);
		return 8;
	case 0x30003: case 0x30005: case 0x30008: case 0x30006: case 0x3000a:
		L(T10);
		put(v, bytes, 1, tag == 0x30006U ? 45000 : tag == 0x3000aU ? 85000 : 1200000);
		return 8;
	case 0x30041: case 0x38041: case 0x30043: case 0x38043: {
		std_bool all = (tag & 0xffU) == 0x43U, sets = (tag & 0x8000U) != 0U;
		uint32 first = all ? 0U : 4U, count = all ? 4U : 1U;
		L(T11);
		if (id < 128U || id > 135U) {
			return 4U + 4U * count;
		}
		count = all && sets ? 5U : count;
		for (uint32 i = 0; i < count; i++) {
			if (sets) {
				f->expander[id - 128U][first + i] = get(v, bytes, 1U + i);
			} else {
				put(v, bytes, 1U + i, f->expander[id - 128U][first + i]);
			}
		}
		put(v, bytes, 0, 0);
		return 4U + 4U * count;
	}
	case 0x30048:
		return 0;
	case 0x30080:
		if (bytes >= 4U) {
			command(f, v, bytes);
		}
		return bytes;
	default:
		L(T12);
		return UINT32_MAX;
	}
}

/* The fields of a tag, from the first on */
static uint32 fields(uint32 tag, uint32 *first)
{
	static const uint8 at[] = {WIDE, V_WIDE, DEPTH, ORDER, ALPHA, PITCH, X_AT, TOP}, count[] = {2, 2, 1, 1, 1, 1, 2, 4};
	*first = at[(tag & 0xffU) - 3U];
	return count[(tag & 0xffU) - 3U];
}

static std_bool is_field(uint32 tag)
{
	uint32 what = tag & ~0xc000U;
	if (what < 0x40003U || what > 0x4000aU) {
		return FALSE;
	}
	return what == 0x40008U || (tag & 0xc000U) != 0xc000U;
}

static std_bool is_frame(uint32 tag)
{
	return is_field(tag) || tag == 0x40001U || tag == 0x40002U || tag == 0x4800bU || tag == 0x48001U || tag == 0x40014U || tag == 0x40016U ||
		tag == 0x48013U;
}

/* G04: the size of a picture, or 0 */
static uint32 fits(Frame *p)
{
	const uint32 *v = p->v;
	L(G04);
	if (v[WIDE] == 0U || v[HIGH] == 0U || v[WIDE] > 1280U || v[HIGH] > 720U || v[V_WIDE] < v[WIDE] || v[V_HIGH] < v[HIGH] ||
			v[X_AT] > v[V_WIDE] - v[WIDE] || v[Y_AT] > v[V_HIGH] - v[HIGH] || (v[DEPTH] != 16U && v[DEPTH] != 24U && v[DEPTH] != 32U) ||
			v[ORDER] > 1U || v[ALPHA] > 2U || (uint64)v[TOP] + v[BOTTOM] >= v[HIGH] || (uint64)v[LEFT] + v[RIGHT] >= v[WIDE]) {
		return 0;
	}
	uint64 pitch = ((uint64)v[V_WIDE] * (v[DEPTH] / 8U) + 3U) / 4U * 4U;
	if (pitch * v[V_HIGH] > 0x1000000U || pitch > 0x1000000U) {
		return 0;
	}
	p->v[PITCH] = (uint32)pitch;
	return (uint32)pitch * v[V_HIGH];
}

static uint32 frame_answer(Frame *p, uint32 tag, uint32 *v, uint32 bytes, std_bool accepted)
{
	uint32 first, room = bytes / 4U * 4U, bus = p->size != 0U ? GPU | p->address : 0U;
	if (is_field(tag)) {
		uint32 count = fields(tag, &first);
		L(G07);
		for (uint32 i = 0; i < count; i++) {
			put(v, room, i, p->v[first + i]);
		}
		return 4U * count;
	}
	switch (tag) {
	case 0x40001:
		L(G08);
		put(v, room, 0, bus);
		put(v, room, 1, p->size);
		return 8;
	case 0x48001:
		return 0;
	case 0x40002:
		put(v, room, 0, p->blank);
		return 4;
	case 0x4800b: {
		uint32 from = get(v, room, 0), count = get(v, room, 1);
		L(G09);		/* the colours are kept, and nobody can ask for them */
		put(v, room, 0, !(accepted && from < 256U && count != 0U && count <= 256U - from && count + 2U <= bytes / 4U));
		return 4;
	}
	case 0x40014: {
		const uint32 all[] = {0, p->v[WIDE], p->v[HIGH], p->v[DEPTH], p->v[PITCH], p->v[V_WIDE], p->v[V_HIGH], p->v[X_AT], p->v[Y_AT], bus};
		L(G10);
		for (uint32 i = 0; i < 10U; i++) {
			put(v, room, i, all[i]);
		}
		return 40;
	}
	default:
		put(v, room, 0, 0);
		return 4;
	}
}

/* G02: a picture lies in the memory of the Arm or in that for pictures */
static std_bool there(uint64 address, uint32 size)
{
	return address + size <= ARM_SIZE || (address >= PICTURES && address + size <= PICTURES + 0x1000000U);
}

/* M03 to M06, and the pictures: FALSE when the message is wrong */
static std_bool tags(F *f, uint32 *m, uint32 words)
{
	Frame wish = f->frame;
	std_bool display = f->config == DISPLAY, test = FALSE, other = FALSE, allocate = FALSE, release = FALSE, good = TRUE, accepted = FALSE;
	uint32 at = 2, end;
	while (at < words && m[at] != 0U && words - at > 3U) {
		uint32 tag = m[at], bytes = m[at + 1U], *v = &m[at + 3U], first;
		L(M03);
		if (((uint64)bytes + 3U) / 4U > words - at - 3U) {
			L(M04);
			break;
		}
		if (display && tag == 0x40013U) {
			other = TRUE;
		} else if (display && is_frame(tag)) {
			uint32 value = get(v, bytes / 4U * 4U, 0);
			L(G01);
			if (tag & 0x4000U) {
				test = TRUE;
			} else {
				other = TRUE;
			}
			if (tag == 0x40001U) {
				L(G02);
				allocate = TRUE;
				if (value >= GPU) {
					wish.address = value & ~GPU;
				} else {
					wish.address = PICTURES;
					good = good && value != 0U && (value & (value - 1U)) == 0U && PICTURES % value == 0U;
				}
			} else if (tag == 0x48001U) {
				release = TRUE;
			} else if (tag == 0x40002U) {
				wish.blank = value & 1U;
			} else if (is_field(tag) && (tag & 0xc000U) != 0U) {
				uint32 count = fields(tag, &first);
				L(G03);
				for (uint32 i = 0; i < count; i++) {
					wish.v[first + i] = get(v, bytes / 4U * 4U, i);
				}
				good = good && 4U * count <= bytes;
			}
		}
		at += 3U + (bytes + 3U) / 4U;
	}
	if ((at == 2U && m[2] != 0U) || (test && other)) {
		L(M05);
		return FALSE;
	}
	if (test || other) {
		uint32 size = fits(&wish);
		accepted = good && size != 0U && !(allocate && release) &&
			(!allocate || there(wish.address, size)) && (allocate || release || test || f->frame.size == 0U || size == f->frame.size);
		if (accepted) {
			L(G05);
			wish.size = allocate ? size : release ? 0U : wish.size;
			if (!test) {
				L(G06);
				f->frame = wish;
			}
		}
	}
	end = at;
	for (at = 2; at < end; at += 3U + (m[at + 1U] + 3U) / 4U) {
		uint32 tag = m[at], bytes = m[at + 1U], size;
		L(M06);
		if (display && is_frame(tag)) {
			Frame now = accepted ? wish : f->frame;
			size = frame_answer(&now, tag, &m[at + 3U], bytes, accepted);
		} else {
			size = display && tag == 0x40013U ? 4U : answer(f, tag, &m[at + 3U], bytes);
			if (display && tag == 0x40013U) {
				put(&m[at + 3U], bytes, 0, 1);
			}
		}
		if (size != UINT32_MAX) {
			m[at + 2U] = ANSWERED | size;
		} else {
			uint32 i = 0;
			while (i < f->unknowns && f->unknown[i] != tag) {
				i++;
			}
			if (i == f->unknowns && i < 16U) {
				f->unknown[f->unknowns++] = tag;
			}
		}
	}
	return TRUE;
}

static void message(F *f, uint32 letter)
{
	uint32 *m = f->memory, size = m[0];
	std_bool there = (letter & 0x3ffffff0U) == PLACE;
	L(M01);
	if (!there) {
		return;
	}
	if (size < 12U || size > sizeof(f->memory)) {
		L(M02);
		m[0] = 8;
		m[1] = 0x80000001U;
		return;
	}
	m[1] = tags(f, m, size / 4U) ? 0x80000000U : 0x80000001U;
}

static void send(F *f, uint32 letter)
{
	L(W01);
	if ((letter & 15U) != 8U) {
		L(W02);
		f->told = TRUE;
		return;
	}
	if (f->count == LETTERS) {
		L(W03);
		return;
	}
	L(W04);
	message(f, letter);
	f->letters[(f->first + f->count++) % LETTERS] = letter;
}

static void reset(F *f)
{
	static const uint32 frame[FIELDS] = {1280, 720, 1280, 720, 32, 1, 2, 5120};
	L(Z01);
	f->on = f->first = f->count = f->domains = f->power = 0;
	memset(f->expander, 0, sizeof(f->expander));
	memset(&f->frame, 0, sizeof(f->frame));
	if (f->config == DISPLAY) {
		memcpy(f->frame.v, frame, sizeof(frame));
		f->frame.address = PICTURES;
	} else {
		f->frame.v[DEPTH] = 32;
		f->frame.v[ORDER] = 1;
		f->frame.v[ALPHA] = 2;
	}
	for (uint32 i = 0; i < CLOCKS; i++) {
		f->rate[i] = clocks[i][1];
	}
	interrupt(f);
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	reset(f);
}

static uint64 read(F *f, uint32 offset)
{
	uint32 letter = f->count != 0U ? f->letters[f->first] : 0U;
	switch (offset) {
	case TAKE:
		L(Q01);
		if (f->count != 0U) {
			f->first = (f->first + 1U) % LETTERS;
			f->count--;
		}
		interrupt(f);
		return letter;
	case PEEK: L(Q02); return letter;
	case STATUS: L(Q03); return f->count == 0U ? NOTHING : f->count == LETTERS ? FULL | LETTERS : f->count;
	case CONFIG: L(Q04); return f->on;
	case ROOM: L(Q05); return f->count == LETTERS ? FULL : NOTHING;
	default: L(Q06); return 0;
	}
}

static uint64 apply_formula(F *f, const PartEvent *e)
{
	uint64 offset = offset_of(e);
	switch (e->op) {
	case TICK:
		return UINT64_MAX;
	case RESET:
		reset(f);
		return 0;
	case TAG:
	case LIST:
		put_message(f->memory, e);
		send(f, GPU | PLACE | 8U);
		interrupt(f);
		show_message(f->memory);
		return 0;
	default:
		break;
	}
	if (size_of(e) != 4U || offset >= END || offset % 4U != 0U) {
		L(A01);
		return UINT64_MAX;
	}
	if (e->op == READ) {
		return read(f, (uint32)offset);
	}
	if (offset == CONFIG) {
		L(W05);
		f->on = e->b & 1U;
	} else if (offset == SEND) {
		send(f, (uint32)e->b);
	}
	interrupt(f);
	return 0;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint32 told = f->told, unknowns = f->unknowns;
	uint64 result = apply_formula(f, e);
	(void)clock;
	(void)known;
	if (f->config == BARE && (f->told != told || f->unknowns != unknowns)) {
		part_output('n', (f->told - told) * 256U + f->unknowns - unknowns);
	}
	return result;
}

static void x(const void *context, PartX *to)
{
	static const char *const names[] = {
		"width", "height", "virtual_width", "virtual_height", "depth", "order", "alpha", "pitch", "x", "y", "overscan", "overscan", "overscan",
		"overscan"
	};
	const F *f = context;
	part_x(to, "irq_level", f->irq);
	part_x(to, "config", f->on);
	part_x(to, "first", f->first);
	part_x(to, "count", f->count);
	for (uint32 i = 0; i < f->count; i++) {
		part_x(to, "letters", f->letters[(f->first + i) % LETTERS]);
	}
	for (uint32 i = 0; i < FIELDS; i++) {
		char name[32] = "frame.";
		strcat(name, names[i]);
		part_x(to, name, f->frame.v[i]);
	}
	part_x(to, "frame.address", f->frame.address);
	part_x(to, "frame.blank", f->frame.blank);
	part_x(to, "size", f->frame.size);
	for (uint32 i = 0; i < CLOCKS; i++) {
		part_x(to, "clocks.rate", f->rate[i]);
	}
	part_x(to, "domains", f->domains);
	part_x(to, "power", f->power);
	for (uint32 i = 0; i < 40U; i++) {
		part_x(to, "expander", f->expander[i / 5U][i % 5U]);
	}
	part_x(to, "unknown_count", f->unknowns);
	for (uint32 i = 0; i < f->unknowns; i++) {
		part_x(to, "unknown", f->unknown[i]);
	}
	part_x(to, "told_channel", f->told);
}

static uint64 due(const void *context)
{
	(void)context;
	return PART_NO_CLOCK;
}

static void conditions(const PartX *saved, const void *context, uint64 clock)
{
	const F *f = context;
	(void)clock;
	PART_CHECK((part_value(saved, "irq_level") != 0U) == (part_value(saved, "config") != 0U && part_value(saved, "count") != 0U), "C01");
	PART_CHECK(part_value(saved, "count") <= LETTERS && part_value(saved, "first") < LETTERS, "C02");
	PART_CHECK(part_value(saved, "size") == 0U || part_value(saved, "size") ==
		part_value(saved, "frame.pitch") * part_value(saved, "frame.virtual_height"), "C03");
	PART_CHECK(part_value(saved, "clocks.rate[0]") <= clocks[0][3], "C04");
	PART_CHECK(f->config == DISPLAY || part_value(saved, "size") == 0U, "C05");
}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 plain[] = {
		0x1, 0x2, 0x3, 0x10001, 0x10002, 0x10003, 0x10004, 0x10005, 0x10006, 0x10007, 0x60001, 0x30001, 0x30003, 0x30004, 0x30006, 0x30007,
		0x3000a, 0x30046, 0x30048, 0x40013, 0x30080
	};
	static const uint32 states[] = {
		0x20001, 0x28001, 0x30030, 0x38030, 0x30002, 0x38002, 0x38002, 0x30041, 0x38041, 0x30043, 0x38043, 0x28001, 0x38030
	};
	static const uint32 ids[] = {3, 4, 5, 128, 129, 135, 136, 0}, values[] = {0, 1, 1, 300, 1100, 5000};
	static const uint32 offsets[] = {TAKE, TAKE, TAKE, PEEK, STATUS, CONFIG, ROOM, 4}, sizes[] = {4, 4, 4, 4, 4, 4, 2, 8};
	uint32 what = part_random(random, 100);
	(void)context;
	if (what < 25U) {
		uint64 v = PART_PICK(random, ids);
		uint32 tag = PART_PICK(random, states);
		return (PartEvent){TAG, tag, v | (uint64)PART_PICK(random, values) << 32};
	}
	if (what < 30U) {
		uint32 tag = part_random(random, 3) ? PART_PICK(random, plain) : 0x99000U + part_random(random, 20);
		return (PartEvent){TAG, tag, part_random(random, 9)};
	}
	if (what < 50U) {
		return (PartEvent){LIST, part_random(random, MESSAGES), 0};
	}
	if (what < 54U) {
		return (PartEvent){WRITE, AT_SIZE(SEND, 4), PART_PICK(random, values) == 0U ? 0x2008U : PLACE | 1U};
	}
	if (what < 62U) {
		return (PartEvent){WRITE, AT_SIZE(CONFIG, 4), part_random(random, 4)};
	}
	if (what < 98U) {
		uint32 offset = PART_PICK(random, offsets);
		return (PartEvent){READ, AT_SIZE(offset, PART_PICK(random, sizes)), 0};
	}
	return (PartEvent){what == 98U ? RESET : TICK, 0, 0};
}

/* What is said for F01 to F13 in the document */
#define W(offset, value, outputs) {0, {WRITE, AT_SIZE(offset, 4), value}, 0, outputs}
#define R(offset, result) {0, {READ, AT_SIZE(offset, 4), 0}, result, ""}
#define GET(result, outputs) {0, {READ, AT_SIZE(TAKE, 4), 0}, result, outputs}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 0}, -1, ""}
#define ASK(tag, v0, v1) {0, {TAG, tag, (v0) | (uint64)(v1) << 32}, 0, NULL}
#define SAY(n) {0, {LIST, n, 0}, 0, NULL}
#define DO_RESET {0, {RESET, 0, 0}, 0, NULL}
#define TAKEN {0, {READ, AT_SIZE(TAKE, 4), 0}, PART_ANY, NULL}
#define LETTER (GPU | PLACE | 8U)

static const PartStep f01[] = {
	R(TAKE, 0), R(PEEK, 0), R(STATUS, NOTHING), R(CONFIG, 0), R(ROOM, NOTHING), R(4, 0), BAD(READ, 0, 2), BAD(WRITE, 2, 4), BAD(READ, END, 4),
	BAD(WRITE, -4, 4), W(CONFIG, 3, ""), R(CONFIG, 1), W(4, 5, ""), {0, {TICK, 0, 0}, -1, ""}, W(SEND, 5, "n256"), W(SEND, 6, ""), DO_RESET,
	W(SEND, 6, ""), R(CONFIG, 0)
};
static const PartStep f02[] = {
	W(CONFIG, 1, ""), W(SEND, 0x2008, "i5"), W(SEND, 0x3008, ""), R(STATUS, 2), R(PEEK, 0x2008), GET(0x2008, ""), GET(0x3008, "j5"),
	W(SEND, 0x2008, "i5"), W(CONFIG, 0, "j5"), W(CONFIG, 1, "i5"), DO_RESET
};
static const PartStep f03[] = {
	W(SEND, 0x2008, ""), GET(0x2008, ""), W(SEND, 0x18, ""), W(SEND, 0x28, ""), W(SEND, 0x38, ""), W(SEND, 0x48, ""), W(SEND, 0x58, ""),
	W(SEND, 0x68, ""), W(SEND, 0x78, ""), R(ROOM, NOTHING), W(SEND, 0x88, ""), R(STATUS, FULL | 8), R(ROOM, FULL), ASK(1, 0, 0), GET(0x18, ""),
	GET(0x28, ""), GET(0x38, ""), GET(0x48, ""), GET(0x58, ""), GET(0x68, ""), GET(0x78, ""), GET(0x88, ""), GET(0, "")
};
/* The words behind the tag: the answer's size, and its first two values */
#define SAYS(tag, v0, v1, outputs) {0, {TAG, tag, (v0) | (uint64)(v1) << 32}, 0, outputs}, GET(LETTER, "")
static PartStep f04[160];
static const PartStep f05[] = {
	ASK(0x38002, 3, 5000), TAKEN, ASK(0x30002, 3, 0), TAKEN, ASK(0x38002, 4, 1), TAKEN, ASK(0x30002, 4, 0), TAKEN, SAY(FIRST_COMMAND), TAKEN,
	SAY(FIRST_COMMAND + 1), TAKEN, DO_RESET, ASK(0x30002, 3, 0), TAKEN, ASK(0x38002, 9, 7), TAKEN
};
static const PartStep f06[] = {
	ASK(0x28001, 3, 3), TAKEN, ASK(0x38030, 5, 1), TAKEN, ASK(0x20001, 3, 0), TAKEN, ASK(0x30030, 5, 0), TAKEN, ASK(0x20001, 5, 0), TAKEN,
	ASK(0x28001, 3, 0), TAKEN, ASK(0x20001, 3, 0), TAKEN
};
static const PartStep f07[] = {SAY(11), TAKEN, SAY(12), TAKEN, SAY(13), TAKEN, DO_RESET, SAY(11), TAKEN};
static const PartStep f08[] = {
	SAY(0), TAKEN, SAY(1), TAKEN, SAY(8), TAKEN, SAY(9), TAKEN, SAY(24), TAKEN, SAY(25), TAKEN, ASK(0x40002, 0, 0), TAKEN, SAY(6), TAKEN, SAY(7), TAKEN, SAY(2), TAKEN, SAY(3), TAKEN,
	SAY(5), TAKEN, SAY(4), TAKEN, SAY(1), TAKEN, DO_RESET, SAY(10), TAKEN
};
static const PartStep f09[] = {
	SAY(1), TAKEN, ASK(0x48003, 0, 480), TAKEN, ASK(0x48003, 1281, 480), TAKEN, ASK(0x48005, 8, 0), TAKEN, ASK(0x48005, 16, 0), TAKEN, ASK(0x48006, 2, 0),
	TAKEN, ASK(0x48007, 3, 0), TAKEN, ASK(0x48009, 1, 0), TAKEN, ASK(0x48004, 0x10000000, 720), TAKEN, ASK(0x4800a, 700, 20), TAKEN, SAY(20), TAKEN,
	ASK(0x40014, 0, 0), TAKEN,
	/* 1280 x 720 of 32 bits: in the Arm's memory, over its end, up to the end of the other one, over it, and where nothing is */
	ASK(0x40001, GPU | 0x100000, 0), TAKEN, ASK(0x40001, GPU | (PICTURES - 16), 0), TAKEN, ASK(0x40001, GPU | (PICTURES + 0x1000000 - 0x384000), 0), TAKEN,
	ASK(0x40001, GPU | (PICTURES + 0x1000000 - 0x383ff0), 0), TAKEN, ASK(0x40001, GPU | 0x30000000, 0), TAKEN, ASK(0x40014, 0, 0), TAKEN
};
static PartStep f10[2 * MESSAGES];
static const PartStep f11[] = {
	{0, {TAG, 0x99000, 0}, 0, NULL}, TAKEN, {0, {TAG, 0x99000, 0}, 0, NULL}, TAKEN, SAY(26), TAKEN, SAY(26), TAKEN
};
static PartStep f12[72];
/* Each value of the expander is given back. */
static const PartStep f13[] = {
	SAY(SET_PINS), TAKEN, SAY(GET_PINS), TAKEN, SAY(GET_LEVELS), TAKEN, DO_RESET, SAY(GET_PINS), TAKEN, SAY(GET_LEVELS), TAKEN
};

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, f->count > 1U && f->first != 0U)
AT(s02, f->count == LETTERS)
AT(s03, f->irq)
AT(s04, f->frame.size != 0U && f->frame.v[DEPTH] == 16U)
AT(s05, f->frame.size == 0U && f->frame.v[WIDE] == 640U)
AT(s06, f->rate[0] != clocks[0][1])
AT(s07, f->unknowns == 16U)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}
};

static std_bool empty(const void *context) { return ((const F *)context)->count == 0U; }
static std_bool has_picture(const void *context) { return ((const F *)context)->frame.size != 0U; }
static std_bool bare(const void *context) { return ((const F *)context)->config == BARE; }
static const PartBad bad[] = {
	{"C01", "irq_level", 1, empty}, {"C02", "first", 8, empty}, {"C03", "size", 4, has_picture}, {"C04", "clocks.rate[0]", 5000, bare},
	{"C05", "size", 4, bare}
};

static void more(void)
{
	World *w = create_world(BARE, END - 1U);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	if (model->create(&create, &w->mailbox) == 0) {
		part_fail("a short window is taken");
	}
	free(w);
}

static const PartNeedless needless[] = {
	{"limit config", "it is one bit, and nothing else looks at it"},
	{"refuse invalid framebuffer", "only the window reads the memory of the picture, and no test opens it"}
};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1};
	static const char *const checks[] = {"first", NULL};	/* where the letters are in their ring, which nobody sees */
	static const char *const each[] = {"letters", "clocks.rate", "expander", "frame.overscan", NULL};
	/* tag, what is asked, and what is answered: the size and two values */
	static const uint32 answers[][6] = {
		{0x1, 0, 0, 4, FIRMWARE, 0}, {0x2, 7, 0, 4, 0, 0}, {0x3, 7, 7, 20, 0, 0}, {0x10001, 7, 0, 4, 0, 0}, {0x10002, 0, 0, 4, REVISION, 0},
		{0x10003, 0, 0, 6, 2, 0x100}, {0x10004, 0, 0, 8, SERIAL_LOW, SERIAL_HIGH}, {0x10005, 7, 0, 8, 0, ARM_SIZE},
		{0x10006, 0, 7, 8, ARM_SIZE, 0}, {0x10007, 7, 0, 16, 0, 3}, {0x20001, 3, 7, 8, 3, 0}, {0x30001, 3, 0, 8, 3, 1}, {0x30001, 9, 0, 8, 9, 2},
		{0x30002, 3, 0, 8, 3, 1000}, {0x30002, 9, 7, 8, 9, 0}, {0x30004, 3, 0, 8, 3, 1200}, {0x30007, 3, 0, 8, 3, 600}, {0x30047, 4, 0, 8, 4, 400},
		{0x30003, 1, 0, 8, 1, 1200000}, {0x30005, 1, 0, 8, 1, 1200000}, {0x30008, 1, 0, 8, 1, 1200000}, {0x30006, 0, 0, 8, 0, 45000},
		{0x3000a, 0, 0, 8, 0, 85000}, {0x30030, 1, 7, 8, 1, 0}, {0x30041, 130, 7, 8, 0, 0}, {0x30046, 7, 0, 4, 0, 0}, {0x30064, 7, 0, 4, 0, 0},
		{0x30048, 7, 8, 0, 7, 8}, {0x60001, 0, 0, 4, CHANNELS, 0}, {0x40013, 7, 0, 4, 0, 0}
	};
	uint32 n12 = 0;
	for (uint32 i = 0; i < PART_COUNT(answers); i++) {
		const uint32 *a = answers[i];
		f04[2U * i] = (PartStep)ASK(a[0], a[1], a[2]);
		f04[2U * i + 1U] = (PartStep)TAKEN;
	}
	for (uint32 i = 0; i < MESSAGES; i++) {
		f10[2U * i] = (PartStep)SAY(i);
		f10[2U * i + 1U] = (PartStep)TAKEN;
	}
	for (uint32 i = 0; i < 18U; i++) {
		f12[n12++] = (PartStep)ASK(0x99010U + i, 0, 0);
		f12[n12++] = (PartStep)TAKEN;
		f12[n12++] = (PartStep)ASK(0x99010U + i, 0, 0);
		f12[n12++] = (PartStep)TAKEN;
	}
	const PartScript scripts[] = {
		PART_SCRIPT("F01", BARE, f01), PART_SCRIPT("F02", BARE, f02), PART_SCRIPT("F03", BARE, f03),
		{"F04", BARE, f04, 2U * PART_COUNT(answers), FALSE, FALSE}, PART_SCRIPT("F05", BARE, f05), PART_SCRIPT("F06", BARE, f06),
		PART_SCRIPT("F07", BARE, f07), PART_SCRIPT("F08", DISPLAY, f08), PART_SCRIPT("F09", DISPLAY, f09), PART_SCRIPT("F10", BARE, f10),
		PART_SCRIPT("F10 display", DISPLAY, f10), PART_SCRIPT("F11", BARE, f11), {"F12", BARE, f12, n12, FALSE, FALSE},
		PART_SCRIPT("F13", BARE, f13)
	};
	const PartCheck check = {
		.name = "bcm2835-mailbox", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x,
		.due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event, .tick = {TICK, 0, 0},
		.waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .bad = bad, .bad_count = PART_COUNT(bad), .needless = needless,
		.needless_count = PART_COUNT(needless), .each = each, .checks = checks,
		.more = more, .runs = 16
	};
	return part_check_main(&check, argc, argv);
}
