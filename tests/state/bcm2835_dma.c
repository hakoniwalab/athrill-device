/* docs/design/state/bcm2835-dma.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "models.h"

#include <stdlib.h>
#include <string.h>

enum { TICK, READ, WRITE, RESET, ASK, POKE, REFUSE };
enum { CS = 0, CONBLK = 4, TI = 8, SOURCE = 12, DEST = 16, LENGTH = 20, STRIDE = 24, NEXT = 28, DEBUG = 32, INTS = 0xfe0, ENABLE = 0xff0 };
enum { ACTIVE = 1, END = 2, INT = 4, DREQ = 8, PAUSED = 16, ERROR = 0x100 };
enum { INTEN = 1, TWO_D = 2, D_INC = 0x10, D_DREQ = 0x40, D_IGNORE = 0x80, S_INC = 0x100, S_DREQ = 0x400, S_IGNORE = 0x800 };
enum { CHANNELS = 15, WORDS = 128, BUDGET = 5000 };
enum { OWN, SHARED, CONFIG_COUNT };
#define KEPT 0x30ff0000U
#define ABORT 0x40000000U
#define RESET_CHANNEL 0x80000000U
#define BASE 0x3f007000U
#define FOR(n) ((uint32)(n) << 16)
/* On the GPU's bus: the registers of two peripherals, and one that makes the first of them ask */
#define PORT(n) (0x7e000000U + 0x100U * (n))
#define BELL PORT(3)

/* P: the line of each channel */
static const struct { uint32 count, line[CHANNELS]; } parameters[CONFIG_COUNT] = {
	{15, {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14}}, {4, {0, 1, 1, 2}}
};

/* The memory and the peripherals, the same for the code and for F. A peripheral asks while it has credits. */
typedef struct {
	uint32 memory[WORDS], credits[3], next_value, accesses;
	void *owner;
	void (*line)(void *owner, uint32 number, std_bool level);
} Env;

static void start_env(Env *e, void *owner, void (*line)(void *owner, uint32 number, std_bool level))
{
	memset(e, 0, sizeof(*e));
	for (uint32 i = 64; i < WORDS; i++) {
		e->memory[i] = 0x01010101U * i;
	}
	e->owner = owner;
	e->line = line;
}

static void ask(Env *e, uint32 n, uint32 credits)
{
	std_bool before = e->credits[n] != 0U;
	e->credits[n] += credits;
	if (!before && credits != 0U) {
		e->line(e->owner, n, TRUE);
	}
}

static sint32 env_access(Env *e, uint64 address, void *data, uint32 size, std_bool write)
{
	part_output(write ? 'w' : 'r', address);
	if (++e->accesses > BUDGET) {
		return -1;
	}
	if (address + size <= sizeof(e->memory)) {
		uint8 *place = (uint8 *)e->memory + address;
		memcpy(write ? place : data, write ? data : place, size);
	} else if (address == 0x3f000100U || address == 0x3f000200U) {
		uint32 n = (uint32)(address >> 8) & 3U;
		if (size != 4U) {
			part_output('?', size);
		}
		if (!write) {
			e->next_value += 0x10001U;
			memcpy(data, &e->next_value, size);
		}
		if (e->credits[n] != 0U && --e->credits[n] == 0U) {
			e->line(e->owner, n, FALSE);
		}
	} else if (address == 0x3f000300U && write) {
		ask(e, 1, 1);
	} else {
		return -1;
	}
	if (write) {
		uint32 value = 0;
		memcpy(&value, data, size);
		part_output('=', value);
	}
	return 0;
}

/* The model and what is around it */

static const AthrillDeviceModelOps *const model = &athrill_device_bcm2835_dma_model;

typedef struct {
	unsigned config;
	void *dma;
	uint64 size;
	Env env;
	const AthrillDeviceDmaProviderOps *provider;
	void *provider_instance;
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

static sint32 get_interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	const World *w = context;
	(void)name;
	if (index >= parameters[w->config].count) {
		return -1;
	}
	line->value = parameters[w->config].line[index];
	return 0;
}

static sint32 provide(void *context, const AthrillDeviceDmaProviderOps *ops, void *provider)
{
	World *w = context;
	w->provider = ops;
	w->provider_instance = provider;
	return 0;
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
	part_touch();
	return env_access(&((World *)context)->env, address, data, size, FALSE);
}

static sint32 memory_write(void *context, uint64 address, const void *data, uint32 size)
{
	uint8 copy[32];
	part_touch();
	memcpy(copy, data, size);
	return env_access(&((World *)context)->env, address, copy, size, TRUE);
}

static void request(void *owner, uint32 number, std_bool level)
{
	World *w = owner;
	AthrillDeviceDmaRequestLine line = { .cell_count = 1, .cells = {number} };
	if (w->provider->request(w->provider_instance, &line, level) != 0) {
		part_fail("a request is refused");
	}
}

static World *create_world(unsigned config, uint64 size)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_reg = get_reg };
	World *w = calloc(1, sizeof(*w));
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->size = size;
	w->node = (AthrillDeviceNode){ .path = "/dma", .ops = &node, .context = w };
	w->target = (AthrillDeviceTargetOps){
		.struct_size = sizeof(w->target), .irq_set = irq_set, .memory_read = memory_read, .memory_write = memory_write
	};
	w->resources = (AthrillDeviceResourceOps){
		.struct_size = sizeof(w->resources), .get_interrupt = get_interrupt, .dma_provide = provide
	};
	start_env(&w->env, w, request);
	return w;
}

static void *open_world(unsigned config, std_bool restoring)
{
	World *w = create_world(config, 0x1000);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&w->resources, w};
	(void)restoring;
	if (model->create(&create, &w->dma) != 0 || model->connect(w->dma, &connect) != 0 || model->reset(w->dma) != 0) {
		part_fail("cannot create the controller");
	}
	return w;
}

static void close_world(void *world)
{
	World *w = world;
	model->destroy(w->dma);
	free(w);
}

static void *instance(void *world) { return ((World *)world)->dma; }

static void carry(void *from, void *to)
{
	World *w = to;
	w->env = ((World *)from)->env;
	w->env.owner = w;
}

/* The note on stderr shows here: it comes once. */
static std_bool told(World *w)
{
	PartX *saved = part_save(w);
	std_bool value = saved != NULL && part_value(saved, "told_2d") != 0U;	/* NULL: a broken state cannot be saved */
	part_free(saved);
	return value;
}

/* a of an access: the offset from the base, which can be negative, and above it the size */
#define AT_SIZE(offset, size) ((uint64)(uint32)(offset) | (uint64)(size) << 32)
static uint64 offset_of(const PartEvent *e) { return (uint64)(int64_t)(int32_t)(uint32)e->a; }
static uint32 size_of(const PartEvent *e) { return (uint32)(e->a >> 32); }

static uint64 apply(World *w, const PartEvent *e, uint64 clock)
{
	uint64 value = 0;
	AthrillDeviceTickResult result = {0};
	AthrillDeviceDmaRequestLine none = { .cell_count = 0 };
	w->env.accesses = 0;
	switch (e->op) {
	case TICK:
		if (model->tick(w->dma, clock, &result) != 0 || result.contract != ATHRILL_DEVICE_TICK_NONE || !result.can_skip) {
			part_fail("the tick does something");
		}
		return result.next_event_interval;
	case READ:
		return model->mmio->read(w->dma, BASE + offset_of(e), size_of(e), &value) == 0 ? value : UINT64_MAX;
	case WRITE:
		return (uint64)(int64_t)model->mmio->write(w->dma, BASE + offset_of(e), size_of(e), e->b);
	case ASK:
		ask(&w->env, (uint32)e->a, (uint32)e->b);
		return 0;
	case POKE:
		w->env.memory[e->a % WORDS] = (uint32)e->b;
		return 0;
	case REFUSE:
		return (uint64)(int64_t)w->provider->request(w->provider_instance, e->a ? &none : NULL, TRUE);
	default:
		return (uint64)(int64_t)model->reset(w->dma);
	}
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	std_bool watched = w->config == SHARED && (e->op == WRITE || e->op == ASK), before = watched && told(w);
	uint64 result = apply(w, e, clock);
	if (watched && !before && told(w)) {
		part_output('2', 0);
	}
	return result;
}

/* F */

#define LINES(X) X(Z01) X(A01) X(Q01) X(Q02) X(Q03) X(Q04) X(Q05) X(Q06) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) \
	X(R01) X(R02) X(R03) X(D01) X(D02) X(D03) X(D04) X(D05) X(D06) X(D07) X(D08) X(D09) X(E01) X(E02) X(E03) X(I01) X(H01)
PART_LINES(LINES);

typedef struct {
	uint32 cs, at, block[6], debug;	/* block: TI, source, destination, length, stride, next */
	std_bool loaded;
} Channel;

typedef struct {
	unsigned config;
	Env env;
	Channel c[CHANNELS];
	uint32 enable, requested;
	std_bool line[CHANNELS], working, told, tell;
} F;

static void interrupt(F *f, uint32 channel)
{
	if (channel < parameters[f->config].count) {
		uint32 line = parameters[f->config].line[channel];
		std_bool level = FALSE;
		L(I01);
		for (uint32 i = 0; i < parameters[f->config].count; i++) {
			level |= parameters[f->config].line[i] == line && (f->c[i].cs & INT) != 0U;
		}
		if (level != f->line[line]) {
			f->line[line] = level;
			part_output(level ? 'i' : 'j', line);
		}
	}
}

static uint64 physical(uint32 address)
{
	L(H01);
	return address >> 24 == 0x7eU ? 0x3f000000U | (address & 0xffffffU) : address & 0x3fffffffU;
}

static std_bool requested(const F *f, const Channel *c)
{
	return (c->block[0] & (S_DREQ | D_DREQ)) == 0U || (f->requested >> (c->block[0] >> 16 & 31U) & 1U) != 0U;
}

/* D03 to D05: 32 bits, or what is left */
static std_bool move(F *f, Channel *c)
{
	uint32 *b = c->block, part = b[3] < 4U ? b[3] : 4U, data = 0;
	if (!(b[0] & S_IGNORE)) {
		L(D03);
		if (env_access(&f->env, physical(b[1]), &data, b[0] & S_INC ? part : 4U, FALSE) != 0) {
			return FALSE;
		}
	}
	L(D04);
	b[3] -= part;
	b[1] += b[0] & S_INC ? part : 0U;
	if (!(b[0] & D_IGNORE)) {
		L(D05);
		if (env_access(&f->env, physical(b[2]), &data, b[0] & D_INC ? part : 4U, TRUE) != 0) {
			return FALSE;
		}
	}
	b[2] += b[0] & D_INC ? part : 0U;
	return TRUE;
}

static std_bool load(F *f, Channel *c)
{
	uint32 raw[6];
	L(D02);
	if (env_access(&f->env, physical(c->at), raw, sizeof(raw), FALSE) != 0) {
		return FALSE;
	}
	memcpy(c->block, raw, sizeof(raw));
	c->block[3] &= 0x3fffffffU;
	c->loaded = TRUE;
	if (c->block[0] & TWO_D) {
		L(E02);
		if (!f->told) {
			f->told = f->tell = TRUE;
		}
		c->loaded = FALSE;
		return FALSE;
	}
	return TRUE;
}

static void work(F *f)
{
	std_bool moved = TRUE;
	if (f->working) {
		L(R03);
		return;
	}
	f->working = TRUE;
	while (moved) {
		L(D01);
		moved = FALSE;
		for (uint32 i = 0; i < CHANNELS; i++) {
			Channel *c = &f->c[i];
			while (c->cs & ACTIVE) {
				std_bool fine = TRUE;
				if (!(f->enable >> i & 1U)) {
					L(D09);
					break;
				}
				if (!c->loaded) {
					fine = load(f, c);
				}
				if (fine && c->block[3] == 0U) {
					L(D07);
					c->cs |= END | (c->block[0] & INTEN ? INT : 0U);
					c->at = c->block[5];
					c->loaded = FALSE;
					if (c->at == 0U) {
						L(D08);
						c->cs &= ~(uint32)ACTIVE;
					}
					interrupt(f, i);
					moved = TRUE;
					continue;
				}
				if (fine && !requested(f, c)) {
					L(D06);
					break;
				}
				if (!fine || !move(f, c)) {
					L(E01);
					c->cs = (c->cs & ~(uint32)ACTIVE) | ERROR;
					c->debug |= 4U;
					break;
				}
				moved = TRUE;
			}
		}
	}
	f->working = FALSE;
}

static void line_changed(void *owner, uint32 number, std_bool level)
{
	F *f = owner;
	if (level) {
		L(R01);
		f->requested |= 1U << number;
		work(f);
	} else {
		L(R02);
		f->requested &= ~(1U << number);
	}
}

static void write_cs(F *f, uint32 i, uint32 value)
{
	Channel *c = &f->c[i];
	if (value & RESET_CHANNEL) {
		L(W02);
		memset(c, 0, sizeof(*c));
		interrupt(f, i);
		return;
	}
	L(W01);
	c->cs &= ~((value & (END | INT)) | KEPT | ACTIVE);
	c->cs |= value & KEPT;
	if ((value & ABORT) && c->loaded) {
		L(W03);
		c->at = c->block[5];
		c->loaded = FALSE;
	}
	if ((value & ACTIVE) && c->at != 0U) {
		L(W04);
		c->cs |= ACTIVE;
	}
	interrupt(f, i);
	work(f);
}

static void write(F *f, uint32 offset, uint32 value)
{
	Channel *c = &f->c[offset / 0x100U % CHANNELS];
	if (offset == ENABLE) {
		L(W07);
		f->enable = value;
		work(f);
	} else if (offset < CHANNELS * 0x100U) {
		switch (offset % 0x100U) {
		case CS:
			write_cs(f, offset / 0x100U, value);
			break;
		case CONBLK:
			L(W05);
			c->at = value;
			c->loaded = FALSE;
			break;
		case NEXT:
			L(W06);
			c->block[5] = value;
			break;
		case DEBUG:
			L(E03);
			c->debug &= ~value;
			if (c->debug == 0U) {
				c->cs &= ~(uint32)ERROR;
			}
			break;
		default:
			break;
		}
	}
}

static uint64 read(const F *f, uint32 offset)
{
	const Channel *c = &f->c[offset / 0x100U % CHANNELS];
	uint32 all = 0, at = offset % 0x100U;
	if (offset == ENABLE) {
		L(Q01);
		return f->enable;
	}
	if (offset == INTS) {
		L(Q02);
		for (uint32 i = 0; i < CHANNELS; i++) {
			all |= (f->c[i].cs & INT ? 1U : 0U) << i;
		}
		return all;
	}
	if (offset >= CHANNELS * 0x100U || at > DEBUG) {
		L(Q06);
		return 0;
	}
	if (at == CS) {
		L(Q03);
		return c->cs | (!(c->cs & ACTIVE) ? PAUSED : requested(f, c) ? DREQ : 0);
	}
	if (at >= TI && at <= NEXT) {
		L(Q04);
		return c->block[(at - TI) / 4U];
	}
	L(Q05);
	return at == CONBLK ? c->at : c->debug;
}

static void reset(F *f)
{
	L(Z01);
	f->enable = 0x7fff;
	for (uint32 i = 0; i < CHANNELS; i++) {
		memset(&f->c[i], 0, sizeof(f->c[i]));
		interrupt(f, i);
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;
	f->config = config;
	start_env(&f->env, NULL, line_changed);
	reset(f);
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
	case ASK:
		ask(&f->env, (uint32)e->a, (uint32)e->b);
		return 0;
	case POKE:
		f->env.memory[e->a % WORDS] = (uint32)e->b;
		return 0;
	case REFUSE:
		return UINT64_MAX;
	default:
		break;
	}
	if (size_of(e) != 4U || offset >= 0x1000U || offset % 4U != 0U) {
		L(A01);
		return UINT64_MAX;
	}
	if (e->op == READ) {
		return read(f, (uint32)offset);
	}
	write(f, (uint32)offset, (uint32)e->b);
	return 0;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	(void)known;
	(void)clock;
	f->env.owner = f;
	f->env.accesses = 0;
	f->tell = FALSE;
	uint64 result = apply_formula(f, e);
	f->env.owner = NULL;
	if (f->tell && f->config == SHARED) {
		part_output('2', 0);
	}
	return result;
}

static void x(const void *context, PartX *to)
{
	static const char *const names[] = {"ti", "source", "destination", "length", "stride", "next"};
	const F *f = context;
	uint32 levels = 0;
	for (uint32 i = 0; i < CHANNELS; i++) {
		part_x(to, "cs", f->c[i].cs);
		part_x(to, "block_address", f->c[i].at);
		for (uint32 n = 0; n < 6U; n++) {
			char name[32] = "block.";
			strcat(name, names[n]);
			part_x(to, name, f->c[i].block[n]);
		}
		part_x(to, "loaded", f->c[i].loaded);
		part_x(to, "debug", f->c[i].debug);
		levels |= i < parameters[f->config].count && (f->c[i].cs & INT) ? 1U << i : 0U;
	}
	part_x(to, "enable", f->enable);
	part_x(to, "requested", f->requested);
	part_x(to, "irq_levels", levels);
	part_x(to, "told_2d", f->told);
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
	PART_CHECK((part_value(saved, "cs[0]") & INT) >> 2 == (part_value(saved, "irq_levels") & 1U), "C01");
	PART_CHECK(part_value(saved, "block.length[0]") <= 0x3fffffffU, "C02");
	PART_CHECK(part_value(saved, "irq_levels") >> parameters[f->config].count == 0U, "C03");
}

#define BLOCK(n) (0x20U * (n))
#define PLACE(n, field) (8U * (n) + (field))

/* A block's next one is behind it: a list has an end. */
static PartEvent event(PartRandom *random, const void *context)
{
	static const uint32 info[] = {
		INTEN | S_INC | D_INC, S_INC | D_INC, INTEN | D_INC | S_DREQ | FOR(1), S_INC | D_DREQ | INTEN | FOR(2), S_INC | D_DREQ | FOR(1),
		S_IGNORE | D_INC, D_IGNORE | S_DREQ | FOR(2), TWO_D | INTEN, S_INC | INTEN
	};
	static const uint32 sources[] = {0x100, 0x142, 0x40000120, PORT(1), PORT(2), 0x1f8};
	static const uint32 destinations[] = {0x180, 0x80000191, 0x1a2, PORT(1), PORT(2), BELL, 0x2000};
	static const uint32 commands[] = {
		ACTIVE, ACTIVE, ACTIVE, ACTIVE | END | INT, ACTIVE | INT, 0, INT, END, ABORT | ACTIVE, ABORT, RESET_CHANNEL, 0x300f0001
	};
	static const uint32 channels[] = {0, 0, 1, 1, 2, 2, 3, 4, 14};
	uint32 n = part_random(random, 7), what = part_random(random, 100), channel = 0x100U * PART_PICK(random, channels);
	(void)context;
	if (what < 35U) {
		uint32 field = part_random(random, 6);
		uint32 value = field == 0U ? PART_PICK(random, info) : field == 1U ? PART_PICK(random, sources) :
			field == 2U ? PART_PICK(random, destinations) : field == 3U ? part_random(random, 24) : field == 4U ? 7U :
			part_random(random, 2) ? BLOCK(n + 1U + part_random(random, 7U - n)) : 0U;
		return (PartEvent){POKE, PLACE(n, field), value};
	}
	if (what < 47U) {
		return (PartEvent){WRITE, AT_SIZE(channel + CONBLK, 4), part_random(random, 12) ? BLOCK(n + 1U) : 0x1000U};
	}
	if (what < 65U) {
		return (PartEvent){WRITE, AT_SIZE(channel + CS, 4), PART_PICK(random, commands)};
	}
	if (what < 80U) {
		uint32 port = 1U + part_random(random, 2);
		return (PartEvent){ASK, port, part_random(random, 6)};
	}
	if (what < 85U) {
		uint32 offset = channel + (part_random(random, 2) ? NEXT : DEBUG);
		return (PartEvent){WRITE, AT_SIZE(offset, 4), part_random(random, 2) ? BLOCK(n) : 7U};
	}
	if (what < 98U) {
		uint32 offset = part_random(random, 4) ? channel + 4U * part_random(random, 10) : part_random(random, 2) ? INTS : ENABLE;
		return (PartEvent){READ, AT_SIZE(offset, part_random(random, 10) ? 4 : 2), 0};
	}
	return what == 98U ? (PartEvent){WRITE, AT_SIZE(ENABLE, 4), part_random(random, 0x8000)} : (PartEvent){RESET, 0, 0};
}

/* What is said for F01 to F12 in the document */
#define W(offset, value, outputs) {0, {WRITE, AT_SIZE(offset, 4), value}, 0, outputs}
#define R(offset, result) {0, {READ, AT_SIZE(offset, 4), 0}, result, ""}
#define BAD(op, offset, size) {0, {op, AT_SIZE(offset, size), 0}, -1, ""}
#define P(n, field, value) {0, {POKE, PLACE(n, field), value}, 0, ""}
#define ASKS(n, credits, outputs) {0, {ASK, n, credits}, 0, outputs}
#define FILL(n, ti, source, destination, length, next) \
	P(n, 0, ti), P(n, 1, source), P(n, 2, destination), P(n, 3, length), P(n, 4, 0), P(n, 5, next)
#define GO(channel, n, outputs) W(0x100 * (channel) + CONBLK, BLOCK(n), ""), W(0x100 * (channel) + CS, ACTIVE, outputs)

static const PartStep f01[] = {
	R(CS, PAUSED), R(CONBLK, 0), R(NEXT, 0), R(DEBUG, 0), R(0x24, 0), R(0xf00, 0), R(ENABLE, 0x7fff), R(INTS, 0), BAD(READ, CS, 2),
	BAD(WRITE, 2, 4), BAD(READ, 0x1000, 4), BAD(WRITE, -4, 4), {0, {REFUSE, 0, 0}, -1, ""}, {0, {REFUSE, 1, 0}, -1, ""}, W(TI, 5, ""), R(TI, 0),
	W(CS, ACTIVE, ""), R(CS, PAUSED), {0, {TICK, 0, 0}, -1, ""}
};
static const PartStep f02[] = {
	FILL(1, INTEN | S_INC | D_INC, 0x100, 0x40000180, 6, 0), GO(0, 1, "r32 r256 w384 =1077952576 r260 w388 =16705 i0"),
	R(CS, PAUSED | END | INT), R(CONBLK, 0), R(SOURCE, 0x106), R(DEST, 0x40000186), R(LENGTH, 0), R(INTS, 1), W(CS, INT, "j0"),
	R(CS, PAUSED | END), W(CS, END | 0x300f0000, ""), R(CS, PAUSED | 0x300f0000)
};
static const PartStep f03[] = {
	FILL(1, S_DREQ | D_INC | FOR(1), PORT(1), 0x180, 12, BLOCK(2)), FILL(2, INTEN | S_IGNORE | D_INC, 0, 0x190, 4, 0),
	GO(0, 1, "r32"), R(CS, ACTIVE), ASKS(1, 2, "r1056964864 w384 =65537 r1056964864 w388 =131074"), R(LENGTH, 4), R(CS, ACTIVE),
	ASKS(1, 2, "r1056964864 w392 =196611 r64 w400 =0 i0"), R(CS, PAUSED | END | INT)
};
static const PartStep f04[] = {
	FILL(1, S_INC | D_DREQ | FOR(2), 0x100, PORT(2), 8, 0), FILL(2, S_IGNORE | D_INC, 0, 0x180, 4, 0), GO(3, 1, "r32"),
	W(0x304, BLOCK(2), ""), R(0x300, ACTIVE), W(0x300, ACTIVE, "r64 w384 =0"), R(0x300, PAUSED | END)
};
static const PartStep f05[] = {
	FILL(1, INTEN | S_INC | D_INC, 0x100, 0x180, 0, 0), GO(1, 1, "r32 i1"), GO(2, 1, "r32"), R(INTS, 6), W(0x100, INT, ""), W(0x200, INT, "j1"),
	GO(1, 1, "r32 i1"), GO(2, 1, "r32"), {0, {RESET, 0, 0}, 0, "j1"}
};
static const PartStep f06[] = {
	FILL(1, S_DREQ | D_IGNORE | FOR(2), PORT(2), 0, 8, BLOCK(2)), FILL(2, S_IGNORE | D_INC, 0, 0x180, 4, 0), GO(0, 1, "r32"),
	W(CS, ABORT, ""), R(CONBLK, BLOCK(2)), W(CS, ABORT, ""), R(CONBLK, BLOCK(2)), W(CS, ACTIVE, "r64 w384 =0"), GO(0, 1, "r32"), W(NEXT, 0, ""),
	ASKS(2, 2, "r1056965120 r1056965120"), R(CS, PAUSED | END)
};
static const PartStep f07[] = {
	W(CONBLK, 0x1000, ""), W(CS, ACTIVE, "r4096"), R(CS, PAUSED | ERROR), R(DEBUG, 4), W(DEBUG, 1, ""), R(CS, PAUSED | ERROR), W(DEBUG, 4, ""),
	R(CS, PAUSED), FILL(1, S_INC | D_INC, 0x1fc, 0x180, 8, 0), GO(0, 1, "r32 r508 w384 =2139062143 r512"), R(LENGTH, 4), R(DEBUG, 4),
	FILL(2, S_INC, 0x100, 0x2000, 8, 0), GO(1, 2, "r64 r256 w8192"), R(0x114, 4), W(CS, RESET_CHANNEL, ""), R(DEBUG, 0), R(CONBLK, 0)
};
static const PartStep f08[] = {
	FILL(1, TWO_D | S_INC | D_INC, 0x100, 0x180, 4, 0), GO(0, 1, "r32 20"), R(CS, PAUSED | ERROR), W(CS, ACTIVE, "r32"), R(CS, PAUSED | ERROR), GO(1, 1, "r32")
};
static const PartStep f09[] = {
	FILL(1, S_IGNORE | D_INC, 0, 0x180, 4, 0), W(ENABLE, 0x7ffe, ""), R(ENABLE, 0x7ffe), GO(0, 1, ""), W(ENABLE, 0x7fff, "r32 w384 =0"),
	FILL(1, S_DREQ | D_IGNORE | FOR(1), PORT(1), 0, 8, 0), GO(0, 1, "r32"), ASKS(1, 1, "r1056964864"),
	W(ENABLE, 0x7ffe, ""), ASKS(1, 1, ""), R(LENGTH, 4), W(ENABLE, 0x7fff, "r1056964864"), R(CS, PAUSED | END)
};
static const PartStep f10[] = {
	FILL(1, S_DREQ | D_INC | FOR(1), PORT(1), 0x180, 4, 0), FILL(2, S_IGNORE, 0, BELL, 4, 0), GO(0, 1, "r32"),
	GO(1, 2, "r64 w1056965376 =0 r1056964864 w384 =65537"), R(CS, PAUSED | END), R(0x100, PAUSED | END)
};
static const PartStep f11[] = {
	FILL(1, S_DREQ | D_IGNORE | FOR(1), PORT(1), 0, 4, 0), ASKS(1, 1, ""), GO(0, 1, "r32 r1056964864"), GO(0, 1, "r32"), {0, {RESET, 0, 0}, 0, ""},
	ASKS(1, 1, ""), {0, {RESET, 0, 0}, 0, ""}, GO(0, 1, "r32 r1056964864")
};
static const PartStep f12[] = {
	FILL(1, S_DREQ | D_IGNORE | FOR(1), PORT(1), 0, 4, BLOCK(1)), GO(0, 1, "r32"),
	ASKS(1, 3, "r1056964864 r32 r1056964864 r32 r1056964864 r32"), R(CS, ACTIVE | END)
};
/* Filled in by main(): on each channel a block that waits, and then its registers */
static PartStep f13[8 * 8 + CHANNELS * 14];

#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 t) \
	{ const F *f = context; (void)last; (void)t; return (condition); }
AT(s01, (f->c[0].cs & ACTIVE) && f->c[0].loaded && f->c[0].block[3] == 4U && last->op == ASK)
AT(s02, (f->c[3].cs & ACTIVE) && !f->c[3].loaded)
AT(s03, f->config == SHARED && f->line[1] && (f->c[1].cs & INT) == 0U)
AT(s04, f->c[0].debug != 0U && (f->c[0].cs & ERROR))
AT(s05, (f->requested & 2U) && !(f->c[0].cs & ACTIVE))
AT(s06, !(f->c[0].cs & ACTIVE) && f->c[0].loaded)
AT(s07, f->told)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04", s04}, {"S05", s05}, {"S06", s06}, {"S07", s07}
};

static std_bool no_interrupt(const void *context) { return !(((const F *)context)->c[0].cs & INT); }
static std_bool always(const void *context) { return context != NULL; }
static const PartBad bad[] = {
	{"C01", "cs[0]", INT, no_interrupt}, {"C02", "block.length[0]", 0x40000000, always},
	{"C03", "irq_levels", 0x10000, always}
};

static std_bool enough(void *world) { return ((World *)world)->env.accesses > BUDGET; }

static void more(void)
{
	World *w = create_world(OWN, 0xeff);
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	if (model->create(&create, &w->dma) == 0) {
		part_fail("a short window is taken");
	}
	free(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1};
	static const char *const each[] = {
		"cs", "block_address", "block.ti", "block.source", "block.destination",
		"block.length", "block.stride", "block.next", "loaded", "debug", NULL
	};
	static const PartStep block[] = {
		P(1, 0, S_DREQ | D_IGNORE | FOR(1)), P(1, 1, PORT(1)), P(1, 2, 0x180), P(1, 3, 4), P(1, 4, 9), P(1, 5, BLOCK(1))
	};
	uint32 n = PART_COUNT(block);
	memcpy(f13, block, sizeof(block));
	for (uint32 i = 0; i < CHANNELS; i++) {
		static const uint32 registers[] = {CS, CONBLK, TI, SOURCE, DEST, LENGTH, STRIDE, NEXT, DEBUG};
		static const uint32 values[] = {ACTIVE, BLOCK(1), S_DREQ | D_IGNORE | FOR(1), PORT(1), 0x180, 4, 9, BLOCK(1), 0};
		f13[n++] = (PartStep)W(0x100U * i + CONBLK, BLOCK(1), "");
		f13[n++] = (PartStep)W(0x100U * i + CS, ACTIVE, "r32");
		for (uint32 k = 0; k < PART_COUNT(registers); k++) {
			f13[n++] = (PartStep)R(0x100U * i + registers[k], values[k]);
		}
	}
	for (uint32 i = 0; i < CHANNELS; i++) {
		f13[n++] = (PartStep)W(0x100U * i + CONBLK, 0x1000, "");
		f13[n++] = (PartStep)W(0x100U * i + CS, ACTIVE, "r4096");
		f13[n++] = (PartStep)R(0x100U * i + DEBUG, 4);
	}
	const PartScript scripts[] = {
		PART_SCRIPT("F01", OWN, f01), PART_SCRIPT("F02", OWN, f02), PART_SCRIPT("F03", OWN, f03), PART_SCRIPT("F04", OWN, f04),
		PART_SCRIPT("F05", SHARED, f05), PART_SCRIPT("F06", OWN, f06), PART_SCRIPT("F07", OWN, f07), PART_SCRIPT("F08", SHARED, f08),
		PART_SCRIPT("F09", OWN, f09), PART_SCRIPT("F10", OWN, f10), PART_SCRIPT("F11", OWN, f11), PART_SCRIPT("F12", OWN, f12),
		{"F13", OWN, f13, n, TRUE, FALSE}
	};
	const PartCheck check = {
		.name = "bcm2835-dma", .state = model->state, .configs = CONFIG_COUNT, .open = open_world, .close = close_world,
		.instance = instance, .model = call, .enough = enough, .carry = carry, .formula_size = sizeof(F), .start = start,
		.formula = formula, .x = x, .due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts,
		.script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments), .bad = bad,
		.bad_count = PART_COUNT(bad), .each = each, .more = more, .runs = 10, .steps = 250
	};
	return part_check_main(&check, argc, argv);
}
