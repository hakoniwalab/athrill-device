/* SPDX-License-Identifier: MIT */
#include "uart_world.h"
#ifdef SNAPSHOT
#include SNAPSHOT
#endif

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef BROKEN
#define BROKEN 0
#endif

enum { RUNS = 200, STEPS = 400, FOLLOW = 256, PLACES = 64, MAX_FIELDS = 128, MAX_VALUES = 2304 };

typedef struct {
	uint64 bits;
	unsigned field;
} Value;

typedef struct {
	Value values[MAX_VALUES];
	size_t count;
} Image;

typedef struct {
	Image *image;
	AthrillStateMode mode;
	uint64 scalar[MAX_FIELDS];
	size_t at, field, element, omit;
	std_bool refused;
} Pass;

static World a, b, probe;
static Image reset, saved, other, older;
static uint32 seed = 0x6d2b79f5;
static unsigned events, restores, trials, accepted;
static std_bool seen[MAX_VALUES];

/* Lists before it can have another length than in the reset state. */
static uint64 at_reset(Value v, size_t element)
{
	for (size_t i = 0; i < reset.count; i++) {
		if (reset.values[i].field == v.field) {
			return reset.values[i + element].bits;
		}
	}
	return 0;		/* of a list, which is empty */
}

static uint32 pick(uint32 n)
{
	return (uint32)(((uint64)random32(&seed) * n) >> 32);
}

static uint64 limit(const Field *f, uint64 gate)
{
	return f->gate && !(gate & f->gate_mask) ? f->low_limit : f->limit;
}

static size_t length(const Field *f, const uint64 *scalar)
{
	if (f->repeat) {
		return (size_t)(scalar ? scalar[f->repeat - 1] : part.fields[f->repeat - 1].limit);
	}
	return f->block ? f->block : 1;
}

static const Field *next(Pass *p)
{
	while (p->field < part.field_count) {
		const Field *f = &part.fields[p->field];
		if (p->element < length(f, p->scalar)) {
			return f;
		}
		/* Omitting a count leaves the reset list empty. Skip its old contents in the input. */
		if (p->omit != SIZE_MAX && f->repeat == p->image->values[p->omit].field + 1) {
			p->at += (size_t)p->image->values[p->omit].bits;
		}
		p->element = 0;
		p->field++;
	}
	return NULL;
}

static uint64 transfer(AthrillStateType type, void *field, uint64 bits, std_bool loading)
{
#define MOVE(T) \
	do { \
		if (loading) { \
			*(T *)field = (T)bits; \
		} \
		return *(T *)field; \
	} while (0)
	switch (type) {
	case ATHRILL_STATE_TYPE_U8:
		MOVE(uint8);
	case ATHRILL_STATE_TYPE_U16:
		MOVE(uint16);
	case ATHRILL_STATE_TYPE_U32:
		MOVE(uint32);
	case ATHRILL_STATE_TYPE_U64:
		MOVE(uint64);
	case ATHRILL_STATE_TYPE_BOOL:
		MOVE(std_bool);
	default:
		fail("unsupported type", "state");
		return 0;
	}
#undef MOVE
}

static uint64 value(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
{
	Pass *p = context;
	const Field *f = next(p);
	if (!f || strcmp(f->name, name) || type != f->type ||
	    limit(f, f->gate ? p->scalar[f->gate - 1] : 0) != most) {
		fail("unexpected name, type, order or limit", name);
	}
	if (p->at >= MAX_VALUES) {
		fail("too many values", name);
	}
	size_t at = p->at++;
	Value *v = &p->image->values[at];
	uint64 bits = 0;
	if (p->mode == ATHRILL_STATE_SAVE || p->mode == ATHRILL_STATE_ASK) {
		bits = transfer(type, field, 0, FALSE);
		*v = (Value){bits, (unsigned)p->field};
		p->image->count = p->at;
		if (f->mask && (bits & ~f->mask)) {
			fail("unexpected saved bits", name);
		}
	} else if (at >= p->image->count || v->field != p->field) {
		p->refused = TRUE;
	} else {
		bits = v->bits;
	}
	if (at == p->omit) {
		bits = at_reset(*v, f->repeat ? 0 : p->element);
	}
	if (bits > most) {
		p->refused = TRUE;
		bits = 0;
	}
	if (p->mode == ATHRILL_STATE_LOAD && field && !p->refused) {
		transfer(type, field, bits, TRUE);
	}
	p->scalar[p->field] = bits;
	p->element++;
	return bits;
}

static void refuse(void *context, const char *reason)
{
	(void)reason;
	((Pass *)context)->refused = TRUE;
}

static void bytes(void *context, const char *name, void *data, uint64 size)
{
	Pass *p = context;
	const Field *f = next(p);
	if (!f || !f->block || size != f->block) {
		fail("unexpected byte block", name);
	}
	for (size_t i = 0; i < size; i++) {
		value(p, name, ATHRILL_STATE_TYPE_U8, data ? (uint8 *)data + i : NULL, UINT8_MAX);
	}
}

static void outside(void *context, const char *kind, const char *need)
{
	(void)context;
	(void)kind;
	(void)need;
}

static void setting(void *context, const char *name)
{
	(void)context;
	(void)name;
}

static std_bool pass(World *w, Image *image, AthrillStateMode mode, size_t omit)
{
	const AthrillDeviceStateOps *state = part.model->state;
	Pass p = {.image = image, .mode = mode, .omit = omit};
	AthrillStateIo io = {ATHRILL_STATE_ABI, sizeof(io), mode, &p, value, bytes, refuse, outside, outside, setting};
	w->saving = TRUE;
	if (mode == ATHRILL_STATE_ASK && state->ask) {
		state->ask(w->instance, &io);
	}
	state->fields(w->instance, &io);
	if (mode == ATHRILL_STATE_LOAD && !p.refused && state->loaded) {
		state->loaded(w->instance);
	}
	w->saving = FALSE;
	w->restoring = FALSE;
	return !p.refused && !next(&p) && (omit != SIZE_MAX || p.at == image->count);
}

static void save(World *w, Image *image)
{
	if (!pass(w, image, ATHRILL_STATE_SAVE, SIZE_MAX)) {
		fail("save refused or incomplete", part.model->model_name);
	}
}

static std_bool restore(World *w, Image *image, size_t omit)
{
	restores++;
	return pass(w, image, ATHRILL_STATE_CHECK, omit) && pass(w, image, ATHRILL_STATE_LOAD, omit);
}

static void compare(World *w)
{
	save(w, &other);
	if (saved.count != other.count) {
		fail("saved length changed", part.model->model_name);
	}
	for (size_t i = 0; i < saved.count; i++) {
		if (saved.values[i].bits != other.values[i].bits || saved.values[i].field != other.values[i].field) {
			fail("saved value changed", part.fields[saved.values[i].field].name);
		}
	}
}

static Event event(const World *w)
{
	uint64 clock = w->outside.clock;
	uint64 wait = w->outside.interval;
	uint32 choice = pick(16);
	Event e = {READ, clock, 0, 1U << pick(3), random32(&seed)};
	const Register *reg = &part.registers[pick((uint32)part.register_count)];
	e.offset = reg->offset;
	if (choice < 4) {
		e.action = TICK;
		if (wait == ATHRILL_DEVICE_NO_EVENT) {
			e.clock += pick(1024);
		} else {
			e.clock += wait - (choice == 0 && wait) + (choice >= 2);
		}
	} else if (choice == 4 && w->flow) {
		e.action = CTS;
	} else if (choice == 5 && w->bus) {
		e.action = BUS;
	} else if (choice < 8 && w->receive) {
		e.action = CHIP;
	} else if (choice < 8 && w->type) {
		e.action = choice == 7 ? TYPE : KEY;
	} else if (choice < 12) {
		e.offset = choice < 10 ? part.rx : reg->offset;
	} else {
		e.action = WRITE;
		if (choice == 12) {
			for (reg = part.registers; reg->offset != part.tx || !(reg->mask & 1U); reg++) {
			}
			e.offset = part.tx;
		}
		if (reg->choices && pick(4)) {
			e.value = reg->often[pick((uint32)reg->choices)];
		} else if (pick(2)) {
			e.value &= reg->mask;
		}
	}
	return e;
}

static void apply(World *w, Event e)
{
	step(w, e);
	events++;
}

static void begin_run(Config c)
{
	open_world(&a, c, NULL);
	save(&a, &reset);
	for (size_t i = 0; i < part.start_count; i++) {
		Write s = part.start[i];
		apply(&a, (Event){WRITE, 1, s.offset, s.width, s.value});
	}
}

/* Whether a state could be loaded is asked while the model runs. It must not change for it. */
static void look_at_older(void)
{
	save(&a, &saved);
	if (older.count) {
		(void)pass(&a, &older, ATHRILL_STATE_CHECK, SIZE_MAX);
		compare(&a);
	}
	older = saved;
}

static void replace(void)
{
	look_at_older();
	if (!pass(&a, &other, ATHRILL_STATE_ASK, SIZE_MAX)) {
		fail("asking refused", part.model->model_name);
	}
	if (b.instance) {
		close_world(&b);
	}
	open_world(&b, a.config, &a.outside);
	if (!restore(&b, &saved, SIZE_MAX)) {
		fail("restore refused", part.model->model_name);
	}
	compare(&b);
}

static void round_trip(void)
{
	for (unsigned run = 0; run < RUNS; run++) {
		Config c = part.configs[run % part.config_count];
		begin_run(c);
		older.count = 0;
		for (unsigned i = 0; i < STEPS; i++) {
			if (!i || !pick(16)) {
				replace();
			}
			Event e = event(&a);
			apply(&a, e);
			step(&b, e);
			const char *what = difference(&a, &b);
			if (what) {
				fprintf(stderr, "run %u event %u clock %llu\n", run, i, (unsigned long long)e.clock);
				fail("different outputs", what);
			}
			save(&a, &saved);
			compare(&b);
		}
		close_world(&b);
		close_world(&a);
	}
}

/* Each place of a list has to make a difference, a block as a whole. Of a longer list, the first ones:
 * that its other places are saved is a matter of the shared code, test_athrill_uart_common. */
static size_t places(const Field *f)
{
	size_t n = length(f, NULL);
	return f->block ? 1 : f->repeat && n > PLACES ? PLACES : n;
}

static size_t slot(size_t index)
{
	size_t n = 0;
	for (size_t i = 0; i < index; i++) {
		n += places(&part.fields[i]);
	}
	return n;
}

static Event follow(const Field *f, unsigned i)
{
	if (!f->repeat || i >= 2 * places(f)) {
		return event(&b);
	}
	Event e = {READ, b.outside.clock, part.rx, 1, 0};
	if (i % 2) {
		e.action = TICK;
		e.clock += b.outside.interval == ATHRILL_DEVICE_NO_EVENT ? 1024 : b.outside.interval;
	}
	return e;
}

static void omit(size_t at, size_t element, size_t id)
{
	const Field *f = &part.fields[saved.values[at].field];
	uint64 original = saved.values[at].bits;
	if (seen[id] || original == at_reset(saved.values[at], f->repeat ? 0 : element)) {
		return;
	}
	trials++;
	open_world(&b, a.config, &a.outside);
	open_world(&probe, a.config, &a.outside);
	if (!restore(&b, &saved, SIZE_MAX)) {
		fail("restore refused", f->name);
	}
	if (restore(&probe, &saved, at)) {
		for (unsigned i = 0; i < FOLLOW; i++) {
			Event e = follow(f, i);
			apply(&b, e);
			step(&probe, e);
			if (difference(&b, &probe)) {
				seen[id] = TRUE;
				break;
			}
		}
	} else {
		seen[id] = TRUE;	/* it is missed at once */
	}
	close_world(&probe);
	close_world(&b);
}

/* The machine may be another one, where the input file is missing. Then a save of a part that still needs it is refused.
 * One that is taken goes on as before. */
static void without_file(void)
{
	Config config = a.config;
	if (!config.file) {
		return;
	}
	config.file = FALSE;
	open_world(&b, a.config, &a.outside);
	open_world(&probe, config, &a.outside);
	if (!restore(&b, &saved, SIZE_MAX)) {
		fail("restore refused", part.model->model_name);
	}
	if (restore(&probe, &saved, SIZE_MAX)) {
		for (unsigned i = 0; i < FOLLOW; i++) {
			Event e = event(&b);
			apply(&b, e);
			step(&probe, e);
			if (difference(&b, &probe)) {
				fail("taken without its input file", part.model->model_name);
			}
		}
	}
	close_world(&probe);
	close_world(&b);
}

static void fill(void)
{
	size_t count = slot(part.field_count);
	for (size_t i = 0; i < count; i++) {
		Event e = {WRITE, a.outside.clock, part.tx, 1, 1 + pick(255)};
		apply(&a, e);
		if (a.receive) {
			e.action = CHIP;
			apply(&a, e);
		}
	}
}

static void try_omissions(void)
{
	save(&a, &saved);
	without_file();
	size_t element = 0;
	for (size_t j = 0; j < saved.count; j++) {
		unsigned field = saved.values[j].field;
		element = j && field == saved.values[j - 1].field ? element + 1 : 0;
		if (!part.fields[field].block && element >= places(&part.fields[field])) {
			continue;
		}
		omit(j, element, slot(field) + (part.fields[field].block ? 0 : element));
	}
}

static void leave_out(void)
{
	for (unsigned run = 0; run < RUNS; run++) {
		begin_run(part.configs[run % part.config_count]);
		fill();
		try_omissions();
		for (unsigned i = 0; i < STEPS; i++) {
			apply(&a, event(&a));
			if (!pick(12)) {
				try_omissions();
			}
		}
		close_world(&a);
	}
}

static void broken(void)
{
	trials++;
	open_world(&b, a.config, &a.outside);
	if (restore(&b, &other, SIZE_MAX)) {
		accepted++;
		for (unsigned i = 0; i < FOLLOW; i++) {
			apply(&b, event(&b));
		}
	}
	close_world(&b);
}

static void damage(void)
{
	save(&a, &saved);
	for (size_t j = 0; j < saved.count; j++) {
		const Field *f = &part.fields[saved.values[j].field];
		uint64 max = limit(f, f->gate ? saved.values[f->gate - 1].bits : 0);
		uint64 random = (uint64)random32(&seed) << 32;
		random |= random32(&seed);
		uint64 cases[] = {0, 1, max, max == UINT64_MAX ? max - 1 : max + 1, random, random & max};
		for (size_t k = 0; k < COUNT(cases); k++) {
			other = saved;
			other.values[j].bits = cases[k];
			broken();
		}
	}
	for (unsigned i = 0; i < 32; i++) {
		other = saved;
		for (unsigned j = 0; j < 4; j++) {
			Value *v = &other.values[pick((uint32)other.count)];
			v->bits = random32(&seed) & part.fields[v->field].limit;
		}
		broken();
	}
}

static void corrupt(void)
{
	for (size_t i = 0; i < part.config_count; i++) {
		begin_run(part.configs[i]);
		fill();
		damage();
		for (unsigned j = 0; j < STEPS; j++) {
			apply(&a, event(&a));
			if (j % 50 == 49) {
				damage();
			}
		}
		close_world(&a);
	}
}

/* A bit that no field has does not come from the part. */
static void foreign_bits(void)
{
	begin_run(part.configs[0]);
	save(&a, &saved);
	for (size_t j = 0; j < saved.count; j++) {
		const Field *f = &part.fields[saved.values[j].field];
		for (uint64 bit = 1; f->whole && bit <= f->limit; bit <<= 1) {
			if (bit & f->mask) {
				continue;
			}
			other = saved;
			other.values[j].bits = bit;
			open_world(&b, a.config, &a.outside);
			if (restore(&b, &other, SIZE_MAX)) {
				fail("a bit that no field has is taken", f->name);
			}
			close_world(&b);
		}
	}
	close_world(&a);
}

static std_bool asks_for_a_key(void)
{
	std_bool asked = FALSE;
	for (unsigned i = 0; i < 4; i++) {
		uint64 wait = a.outside.interval == ATHRILL_DEVICE_NO_EVENT ? 1024 : a.outside.interval;
		apply(&a, (Event){KEY, a.outside.clock, 0, 0, 'k'});
		apply(&a, (Event){TICK, a.outside.clock + wait, 0, 0, 0});
		for (size_t j = 0; j < a.count; j++) {
			asked |= !strcmp(a.output[j].name, "console read");
		}
	}
	return asked;
}

/* The part that got the terminal first leaves it to the next one. */
static void release(void)
{
	size_t i = 0;
	if (!part.release) {
		return;
	}
	while (!part.configs[i].console || part.configs[i].file || part.configs[i].bus || part.configs[i].chip) {
		if (++i == part.config_count) {
			fail("no configuration with only a terminal", part.model->model_name);
		}
	}
	begin_run(part.configs[i]);
	if (!asks_for_a_key()) {
		fail("the terminal is not read", part.model->model_name);
	}
	part.release(a.instance);
	if (asks_for_a_key()) {
		fail("the terminal is read after it was given away", part.model->model_name);
	}
	close_world(&a);
}

static int coverage(void)
{
	int status = EXIT_SUCCESS;
	for (size_t i = 0; i < part.field_count; i++) {
		const Field *f = &part.fields[i];
		for (size_t j = slot(i); j < slot(i + 1); j++) {
			if (seen[j] == (f->reason != NULL)) {
				fprintf(stderr, "%s[%zu]: %s\n", f->name, j - slot(i), seen[j] ? "unneeded reason" : "no difference");
				status = EXIT_FAILURE;
			}
		}
	}
	return status;
}

int main(void)
{
	if (part.field_count > MAX_FIELDS || slot(part.field_count) > MAX_VALUES) {
		fail("state too large", part.model->model_name);
	}
	if (BROKEN) {
		corrupt();
	} else {
		round_trip();
		leave_out();
		foreign_bits();
		release();
	}
	printf("%s: %u events, %u restores, %u trials, %zu values", part.model->model_name,
		events, restores, trials, slot(part.field_count));
	if (BROKEN) {
		printf(", %u accepted, %u refused\n", accepted, trials - accepted);
		return EXIT_SUCCESS;
	}
	puts("");
	return coverage();
}
