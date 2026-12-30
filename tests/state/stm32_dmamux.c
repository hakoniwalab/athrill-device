/* docs/design/state/stm32-dmamux.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { RESET, READ, READ_NULL, WRITE, LEVEL, BAD_LINE, ANSWER, CONNECT, TICK };
enum { BOTH, LATE, REFUSING, CONFIG_COUNT };	/* LATE: DMA2 is not there before CONNECT */
enum { BASE = 0x20800, NODE = 77, CHANNELS = 16, IDS = 256, STREAMS = 8, ANSWERS = 4 };

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

/* What the DMA does while the mux tells it a high level: it accesses a part, and that changes a request */
typedef struct {
	std_bool late;		/* DMA2 has come */
	struct { std_bool on; uint32 channel, id; std_bool level; } answer[ANSWERS];
} Outside;

static int answer_to(Outside *o, uint32 channel)
{
	for (int i = 0; i < ANSWERS; i++) {
		if (o->answer[i].on && o->answer[i].channel == channel) {
			o->answer[i].on = FALSE;
			return i;
		}
	}
	return -1;
}

static void set_answer(Outside *o, const PartEvent *e)
{
	uint32 i = (uint32)e->b;
	o->answer[i].on = TRUE;
	o->answer[i].channel = (uint32)e->a & 0xffU;
	o->answer[i].id = (uint32)(e->a >> 8 & 0xffU);
	o->answer[i].level = (e->a >> 16) != 0U;
}

/* The world around the model */

typedef struct World World;
typedef struct { World *world; uint32 first; } Master;
struct World {
	void *mux;
	unsigned config;
	Outside o;
	AthrillDeviceNode node;
	const AthrillDeviceDmaProviderOps *provider;
	Master masters[2];
};

static sint32 level(World *w, uint32 id, std_bool high)
{
	AthrillDeviceDmaRequestLine line = { .cell_count = 3 };
	line.cells[0] = 99;
	line.cells[1] = id;
	line.cells[2] = 5;
	return w->provider->request(w->mux, &line, high);
}

static sint32 master_request(void *instance, const AthrillDeviceDmaRequestLine *line, std_bool asserted)
{
	const Master *master = instance;
	World *w = master->world;
	uint32 c = line->index;
	part_output(asserted ? 'h' : 'l', c);
	if (line->requester != NODE || line->cell_count != 2U || line->cells[0] + master->first != c || line->cells[1] != 0U) {
		part_fail("channel %u: a wrong line", (unsigned)c);
	}
	int i = asserted ? answer_to(&w->o, c) : -1;
	if (i >= 0) {
		(void)level(w, w->o.answer[i].id, w->o.answer[i].level);
	}
	return w->config == REFUSING ? -1 : 0;
}

static sint32 get_dma_master(void *context, uint32 index, const AthrillDeviceDmaProviderOps **ops, void **instance, AthrillDeviceNodeId *node,
	uint32 *count)
{
	static const AthrillDeviceDmaProviderOps master = {
		ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(master), master_request
	};
	World *w = context;
	part_touch();
	if (index >= 2U || (index == 1U && w->config == LATE && !w->o.late)) {
		return -1;
	}
	*ops = &master;
	*instance = &w->masters[index];
	*node = index;
	*count = STREAMS;
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	part_touch();
	if (strcmp(name, "dma-channels") == 0 && index == 0U) {
		*value = CHANNELS;
		return 0;
	}
	*value = index == 0U ? BASE : 0x400U;
	return strcmp(name, "reg") == 0 && index < 2U ? 0 : -1;
}

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	(void)context;
	(void)name;
	line->value = index;
	return 0;
}

static sint32 dma_provide(void *context, const AthrillDeviceDmaProviderOps *ops, void *instance)
{
	(void)instance;
	((World *)context)->provider = ops;
	return 0;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = get_u32 };
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_interrupt = get_interrupt, .dma_provide = dma_provide, .get_dma_master = get_dma_master
	};
	static const AthrillDeviceTargetOps target = { .struct_size = sizeof(target) };
	const AthrillDeviceModelOps *model = &athrill_device_stm32_dmamux_model;
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->masters[0] = (Master){w, 0};
	w->masters[1] = (Master){w, STREAMS};
	w->node = (AthrillDeviceNode){ .id = NODE, .path = "/mux", .matched_compatible = "st,stm32-dmamux", .ops = &node, .context = w };
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->mux) != 0 || model->connect(w->mux, &connect) != 0 || model->reset(w->mux) != 0) {
		part_fail("cannot create the part");
	}
	return w;
}

static void close_world(void *world)
{
	athrill_device_stm32_dmamux_model.destroy(((World *)world)->mux);
	free(world);
}

static void *instance_of(void *world) { return ((World *)world)->mux; }
static void carry(void *from, void *to) { ((World *)to)->o = ((World *)from)->o; }

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	const AthrillDeviceModelOps *model = &athrill_device_stm32_dmamux_model;
	AthrillDeviceDmaRequestLine bad = { .cell_count = e->a == 1U ? 1U : 2U };
	uint64 slot = 0;
	(void)clock;
	switch (e->op) {
	case RESET:
		return (uint64)(int64_t)model->reset(w->mux);
	case READ:
	case READ_NULL:
		return model->mmio->read(w->mux, BASE + offset_of(e), size_of(e), e->op == READ ? &slot : NULL) == 0 ? slot : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->mux, BASE + offset_of(e), size_of(e), e->b);
	case LEVEL:
		return (uint64)(int64_t)level(w, (uint32)e->a, e->b != 0U);
	case BAD_LINE:
		bad.cells[1] = e->a == 2U ? IDS : 1U;
		return (uint64)(int64_t)w->provider->request(w->mux, e->a == 0U ? NULL : &bad, TRUE);
	case ANSWER:
		set_answer(&w->o, e);
		return 0;
	case CONNECT:
		w->o.late = TRUE;
		return 0;
	default:
		return 0;
	}
}

/* F */

enum { N31 = 1, N32 = 2 };
enum { CSR = 0x80, CFR = 0x84 };

#define LINES(X) X(Z11) X(V10) X(V11) X(V12) X(V13) X(V14) X(U11) X(U12) X(U13) X(U14) X(U15) X(U16)
PART_LINES(LINES);

typedef struct {
	unsigned config, known;
	uint32 word[256];
	std_bool high[128], last[CHANNELS];
	Outside o;
} F;

static uint32 id(const F *f, uint32 c) { return f->word[c] & 0x7fU; }
static std_bool out(const F *f, uint32 c) { return (id(f, c) != 0U || (f->known & N32)) && f->high[id(f, c)]; }

static void set_level(F *f, uint32 number, std_bool now);

static void pass(F *f)
{
	L(U13);
	for (uint32 c = 0; c < CHANNELS; c++) {
		std_bool now = out(f, c);
		if (now == f->last[c]) {
			continue;
		}
		f->last[c] = now;
		if (c >= STREAMS && f->config == LATE && !f->o.late) {
			L(U14);
			continue;
		}
		L(U15);
		part_output(now ? 'h' : 'l', c);
		int i = now ? answer_to(&f->o, c) : -1;
		if (i >= 0) {
			L(U16);
			set_level(f, f->o.answer[i].id, f->o.answer[i].level);
		}
	}
}

static void set_level(F *f, uint32 number, std_bool now)
{
	L(U12);
	if (number < 128U) {
		f->high[number] = now;
	}
	pass(f);
}

static void reset_part(F *f)
{
	L(Z11);
	memset(f->word, 0, sizeof(f->word));
	memset(f->high, 0, sizeof(f->high));
	memset(f->last, 0, sizeof(f->last));
}

static void start(void *context, unsigned config)
{
	((F *)context)->config = config;
	reset_part(context);
}

static uint64 access(F *f, const PartEvent *e)
{
	uint64 d = offset_of(e);
	uint32 k = size_of(e);
	if (d >= 0x400U || (k != 1U && k != 2U && k != 4U) || e->op == READ_NULL) {
		L(V10);
		return UINT64_MAX;
	}
	uint32 o = (uint32)d & ~3U, b = 8U * ((uint32)d & 3U), mask = (k == 4U ? UINT32_MAX : (1U << (8U * k)) - 1U) << b;
	uint32 w = (uint32)e->b << b & mask;
	std_bool flags = o == CSR || o == CFR;
	if (e->op == READ) {
		L(V11);
		return f->word[o / 4U] >> b;
	}
	if (o == CFR) {
		L(V12);
		f->word[CSR / 4U] &= ~w;
		return 0;
	}
	if (!flags || (f->known & N31)) {
		L(V13);
		f->word[o / 4U] = (f->word[o / 4U] & ~mask) | w;
	}
	L(V14);
	pass(f);
	return 0;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)clock;
	f->known = known;
	switch (e->op) {
	case RESET:
		reset_part(f);
		return 0;
	case READ:
	case READ_NULL:
	case WRITE:
		return access(f, e);
	case LEVEL:
		set_level(f, (uint32)e->a, e->b != 0U);
		return 0;
	case BAD_LINE:
		L(U11);
		return UINT64_MAX;
	case ANSWER:
		set_answer(&f->o, e);
		return 0;
	case CONNECT:
		f->o.late = TRUE;
		return 0;
	default:
		return 0;
	}
}

static void x(const void *context, PartX *to)
{
	const F *f = context;
	for (uint32 i = 0; i < 256U; i++) {
		if (i != CFR / 4U) {
			part_x(to, "regs", f->word[i]);
		}
	}
	for (uint32 i = 0; i < 128U; i++) {
		part_x(to, "requested", f->high[i]);
	}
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
	for (uint32 c = 0; c < CHANNELS; c++) {
		char sel[24], high[24];
		snprintf(sel, sizeof(sel), "regs[%u]", (unsigned)c);
		snprintf(high, sizeof(high), "requested[%u]", (unsigned)(part_value(saved, sel) & 0x7fU));
		PART_CHECK((part_value(saved, high) != 0U) == f->last[c], "C01");
	}
}

#define SEND(id, level, outputs) {0, {LEVEL, id, level}, 0, outputs}

static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 ids[] = {0, 1, 2, 37, 38, 127, 200}, sizes[] = {1, 2, 4};
	static const uint32 channels[] = {0, 0, 1, 3, 7, 8, 9, 15}, others[] = {CSR, CFR, CFR, 0x100, 0x11c, 0x140, 0x144, 0x3fc};
	uint32 what = part_random(random, 100), channel = PART_PICK(random, channels);
	(void)context;
	if (what < 40U) {
		uint32 id = PART_PICK(random, ids);
		return (PartEvent){LEVEL, id, part_random(random, 2)};
	}
	if (what < 65U) {
		return (PartEvent){WRITE, AT_SIZE(4U * channel, 4), PART_PICK(random, ids) & 0x7fU};
	}
	if (what < 75U) {
		uint32 offset = PART_PICK(random, others);
		offset += part_random(random, 4);
		uint32 size = PART_PICK(random, sizes);
		return (PartEvent){WRITE, AT_SIZE(offset, size), part_random(random, 0x10000)};
	}
	if (what < 88U) {
		uint32 offset;
		if (part_random(random, 3)) {
			offset = PART_PICK(random, others);
			offset += part_random(random, 4);
		} else {
			offset = part_random(random, 0x400);
		}
		return (PartEvent){READ, AT_SIZE(offset, PART_PICK(random, sizes)), 0};
	}
	if (what < 97U) {
		uint64 answer = channel | (uint64)(PART_PICK(random, ids) & 0x7fU) << 8;
		answer |= (uint64)part_random(random, 2) << 16;
		return (PartEvent){ANSWER, answer, part_random(random, ANSWERS)};
	}
	return (PartEvent){what == 97U ? RESET : CONNECT, 0, 0};
}

/* What is said for F31 to F43 in the document */
#define W(offset, size, value, outputs) {0, {WRITE, AT_SIZE(offset, size), value}, 0, outputs}
#define R(offset, size, result) {0, {READ, AT_SIZE(offset, size), 0}, result, ""}
#define SELECT(c, id, outputs) W(4 * (c), 4, id, outputs)
#define REPLY(i, c, id, level) {0, {ANSWER, (c) | (id) << 8 | (level) << 16, i}, 0, ""}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 0}, -1, ""}
#define BAD_CELLS(kind) {0, {BAD_LINE, kind, 0}, -1, ""}
#define DO_RESET {0, {RESET, 0, 0}, 0, ""}

static const PartStep f31[] = {
	W(60, 4, 0x07ff037f, ""), W(0x11c, 4, 0x00ff0107, ""), W(CSR, 4, 0xffff, ""), R(CSR, 4, 0), W(CFR, 4, 5, ""), W(CFR + 1, 1, 1, ""),
	R(60, 4, 0x07ff037f), R(0x11c, 4, 0x00ff0107), R(CSR, 4, 0), R(CFR, 4, 0), DO_RESET, R(60, 4, 0), R(0x11c, 4, 0)
};
static const PartStep f32[] = {
	SEND(37, 1, ""), W(0x20, 4, 0x05000000, ""), W(0x20, 2, 0x0300, ""), W(0x20, 1, 0xa5, "h8"), R(0x20, 4, 0x050003a5), R(0x21, 1, 0x050003)
};
static const PartStep f34[] = {
	SELECT(7, 37, ""), SELECT(8, 38, ""), SEND(38, 1, "h8"), SEND(38, 1, ""), SEND(38, 0, "l8"), SEND(37, 1, "h7")
};
static const PartStep f35[] = {SEND(37, 1, ""), SELECT(0, 37, "h0"), SELECT(0, 127, "l0"), SELECT(0, 37, "h0"), SEND(37, 0, "l0")};
static const PartStep f37[] = {
	SELECT(0, 38, ""), SELECT(9, 37, ""), REPLY(0, 9, 37, 0), REPLY(1, 0, 37, 1), SEND(38, 1, "h0 h9 l9"), SEND(37, 1, "h9")
};
static const PartStep f38[] = {SELECT(0, 37, ""), SELECT(8, 37, ""), REPLY(0, 8, 37, 0), SEND(37, 1, "h0 h8 l0 l8")};
static const PartStep f39[] = {
	BAD(READ, 0, 3), BAD(WRITE, -1, 1), BAD(READ, 0x400, 4), BAD(READ_NULL, 0, 4), BAD_CELLS(0), BAD_CELLS(1), BAD_CELLS(2), SEND(255, 1, "")
};
static const PartStep f40[] = {
	SEND(37, 1, ""), SEND(38, 1, ""), SELECT(3, 37, "h3"), SELECT(3, 38, ""), SEND(37, 0, ""), SEND(38, 0, "l3")
};
static const PartStep f41[] = {SEND(0, 1, ""), SEND(0, 0, "")};
static const PartStep f41_late[] = {SELECT(8, 37, ""), SEND(37, 1, ""), {0, {CONNECT, 0, 0}, 0, ""}, SEND(37, 1, ""), SEND(37, 0, "l8")};
static const PartStep f41_refused[] = {SELECT(8, 37, ""), SEND(37, 1, "h8"), SEND(37, 1, ""), SEND(37, 0, "l8")};
static const PartStep f42[] = {SELECT(0, 37, ""), SEND(37, 1, "h0"), DO_RESET, SELECT(0, 37, ""), SEND(37, 1, "h0")};

/* Filled in by main(): all words, and all numbers */
static PartStep f33[510], f36[127 * 3];

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last_event, uint64 t) \
	{ const F *f = context; (void)last_event; (void)t; return (condition); }
AT(s31, id(f, 0) != 0U && f->last[0])
AT(s32, f->word[255] != 0U && last_event->op == WRITE && (uint32)last_event->a == 0x3fcU)
AT(s33, f->high[127] && id(f, 0) == 0U && last_event->op == LEVEL)
AT(s34, f->config == LATE && !f->o.late && f->last[8])
AT(s35, (f->known & N31) && f->word[CSR / 4] != 0U)
AT(s36, f->high[0])
AT(s37, f->last[0] && f->last[8] && id(f, 0) == id(f, 8))
static const PartMoment moments[] = {{"S31", s31}, {"S32", s32}, {"S33", s33}, {"S34", s34}, {"S35", s35}, {"S36", s36}, {"S37", s37}};
static const PartKnown known[] = {{"N31", "#281"}, {"N32", "#311"}};

static std_bool selected(const void *context) { const F *f = context; return f->last[0] && !f->high[126]; }
static const PartBad bad[] = {{"C01", "regs[0]", 126, selected}};

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1};
	static const char *const each[] = {"regs", "requested", NULL};
	const PartScript scripts[] = {
		PART_SCRIPT("F31", BOTH, f31), PART_SCRIPT("F32", BOTH, f32), PART_APART_SCRIPT("F33", BOTH, f33), PART_SCRIPT("F34", BOTH, f34),
		PART_SCRIPT("F35", BOTH, f35), PART_APART_SCRIPT("F36", BOTH, f36), PART_SCRIPT("F37", BOTH, f37), PART_SCRIPT("F38", BOTH, f38),
		PART_SCRIPT("F39", BOTH, f39), PART_SCRIPT("F40", BOTH, f40), PART_SCRIPT("F41", BOTH, f41), PART_SCRIPT("F41 late", LATE, f41_late),
		PART_SCRIPT("F41 refused", REFUSING, f41_refused), PART_SCRIPT("F42", BOTH, f42)
	};
	const PartCheck check = {
		.name = "stm32-dmamux", .state = athrill_device_stm32_dmamux_model.state, .configs = CONFIG_COUNT, .open = open_world,
		.close = close_world, .instance = instance_of, .model = call, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event,
		.tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts, .script_count = PART_COUNT(scripts),
		.moments = moments, .moment_count = PART_COUNT(moments), .known = known, .known_count = PART_COUNT(known), .bad = bad,
		.bad_count = PART_COUNT(bad), .each = each, .runs = 8, .steps = 60, .broken = 800
	};
	uint32 n = 0;
	for (uint32 pass_number = 0; pass_number < 2U; pass_number++) {
		for (uint32 i = 0; i < 256U; i++) {
			if (i != CFR / 4U) {
				uint32 value = i == CSR / 4U ? 0U : 0x1000U + i;
				f33[n++] = pass_number == 0U ? (PartStep)W(4U * i, 4, value, "") : (PartStep)R(4U * i, 4, value);
			}
		}
	}
	for (uint32 i = 1; i < 128U; i++) {
		f36[i - 1U] = (PartStep)SEND(i, 1, "");
		f36[125U + 2U * i] = (PartStep)SELECT(0, i, "h0");
		f36[126U + 2U * i] = (PartStep)SELECT(0, 0, "l0");
	}
	return part_check_main(&check, argc, argv);
}
