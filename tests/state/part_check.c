/* SPDX-License-Identifier: MIT */
#include "part_check.h"

#include <inttypes.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* What happened in one event */
typedef struct {
	unsigned count, wakes;
	struct { char kind; uint64 value; } entries[1024];
} Outputs;

/* One saved value. Its name is without the index: values of one name follow in their order. */
typedef struct {
	char name[48];
	unsigned index;			/* among those of the same name */
	AthrillStateType type;
	uint64 bits, most;
	uint8 *data;
	uint64 size;
	std_bool any;
} Entry;

struct PartX {
	Entry *entries;
	size_t count, room;
};

struct PartRandom {
	uint64 state;
};

typedef struct {
	PartX *x;
	size_t at;
	AthrillStateMode mode;
	const char *omit;		/* keeps the value that a new part has */
	size_t change;			/* put changed_to in place of this entry */
	uint64 changed_to;
	std_bool refused, misplaced;
} Pass;

typedef struct {
	const PartScript *script;	/* NULL: random */
	unsigned seed, known;
	std_bool formula;		/* compare F and the code */
	std_bool restore;
	const char *omit;
} Run;

typedef struct {
	PartEvent event;
	uint64 clock;
} Past;

static const PartCheck *part;
static Outputs *output;
static std_bool saving;
static jmp_buf *stop;		/* a difference is what we look for */
static unsigned long *line_hits, *moment_hits, bad_tries[64];
static std_bool counting;
static char where[96];
static Past past[8];
static unsigned past_count;

void part_fail(const char *format, ...)
{
	if (stop != NULL) {
		longjmp(*stop, 1);
	}
	va_list args;
	va_start(args, format);
	fprintf(stderr, "%s: %s: ", part->name, where);
	vfprintf(stderr, format, args);
	va_end(args);
	fprintf(stderr, "\n  the last events, op a b at clock:\n");
	for (unsigned i = past_count > PART_COUNT(past) ? past_count - PART_COUNT(past) : 0; i < past_count; i++) {
		const Past *p = &past[i % PART_COUNT(past)];
		fprintf(stderr, "  %u 0x%" PRIx64 " 0x%" PRIx64 " at %" PRIu64 "\n",
			p->event.op, (uint64_t)p->event.a, (uint64_t)p->event.b, (uint64_t)p->clock);
	}
	exit(EXIT_FAILURE);
}

/* A mistake of the test itself, never a difference that is looked for */
static void broken(const char *what, const char *name)
{
	stop = NULL;
	part_fail("%s: %s", what, name);
}

static void *room(void *data, size_t size)
{
	void *result = realloc(data, size);
	if (result == NULL) {
		broken("no memory", "");
	}
	return result;
}

void part_line(unsigned line)
{
	if (counting) {
		line_hits[line]++;
	}
}

void part_touch(void)
{
	if (saving) {
		broken("the state function called somebody", part->state->type);
	}
}

void part_output(char kind, uint64 value)
{
	part_touch();
	if (output == NULL) {
		return;
	}
	if (output->count == PART_COUNT(output->entries)) {
		broken("too many outputs", "");
	}
	output->entries[output->count].kind = kind;
	output->entries[output->count++].value = value;
}

void part_wake(void)
{
	part_touch();
	if (output != NULL) {
		output->wakes++;
	}
}

uint32 part_random(PartRandom *random, uint32 below)
{
	/* splitmix64 */
	uint64 z = random->state += 0x9e3779b97f4a7c15ULL;
	z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
	z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
	return (uint32)((z ^ (z >> 31)) % below);
}

/* X, as F or the code has it */

static Entry *add(PartX *x, const char *name)
{
	if (x->count == x->room) {
		x->room = x->room * 2U + 16U;
		x->entries = room(x->entries, x->room * sizeof(Entry));
	}
	Entry *e = &x->entries[x->count++];
	memset(e, 0, sizeof(*e));
	/* rx.bytes[(head + i) % 16] and data[i].word: only the names of the members */
	size_t length = 0;
	unsigned depth = 0;
	for (const char *c = name; *c != '\0'; c++) {
		depth += *c == '[';
		if (depth == 0 && *c != ' ' && length + 1U < sizeof(e->name)) {
			e->name[length++] = *c;
		}
		depth -= *c == ']';
	}
	for (size_t i = 0; i + 1U < x->count; i++) {
		e->index += strcmp(x->entries[i].name, e->name) == 0;
	}
	return e;
}

static std_bool listed(const char *const *list, const char *name)
{
	while (list != NULL && *list != NULL && strcmp(*list, name) != 0) {
		list++;
	}
	return list != NULL && *list != NULL;
}

/* What is left out at once: a member, or one element of it */
static void unit(const Entry *e, char *text, size_t size)
{
	snprintf(text, size, listed(part->each, e->name) ? "%s[%u]" : "%s", e->name, e->index);
}

static void clear(PartX *x)
{
	for (size_t i = 0; i < x->count; i++) {
		free(x->entries[i].data);
	}
	x->count = 0;
}

void part_x(PartX *x, const char *name, uint64 value)
{
	add(x, name)->bits = value;
}

void part_x_any(PartX *x, const char *name)
{
	add(x, name)->any = TRUE;
}

void part_x_bytes(PartX *x, const char *name, const void *data, size_t size)
{
	Entry *e = add(x, name);
	e->size = size;
	e->data = room(NULL, size + 1U);
	memcpy(e->data, data, size);
}

static const unsigned widths[] = {1, 2, 4, 8, 4, 8, 4, 8, sizeof(int)};

static uint64 get(AthrillStateType type, const void *field)
{
	uint8 u8; uint16 u16; uint32 u32; uint64 u64; int flag;
	switch (widths[type]) {
	case 1:
		memcpy(&u8, field, 1);
		return u8;
	case 2:
		memcpy(&u16, field, 2);
		return u16;
	case 4:
		if (type == ATHRILL_STATE_TYPE_BOOL) {
			memcpy(&flag, field, sizeof(flag));
			return (uint64)(unsigned)flag;
		}
		memcpy(&u32, field, 4);
		return u32;
	default:
		memcpy(&u64, field, 8);
		return u64;
	}
}

static void put(AthrillStateType type, void *field, uint64 bits)
{
	uint8 u8 = (uint8)bits; uint16 u16 = (uint16)bits; uint32 u32 = (uint32)bits;
	const void *from[] = {&u8, &u16, NULL, &u32, NULL, NULL, NULL, &bits};
	memcpy(field, from[widths[type] - 1U], widths[type]);
}

/* The saved value that belongs to this call. Without an omitted member all of them have to be in place. */
static Entry *saved(Pass *p, const char *name)
{
	PartX wanted = {0};
	Entry key = *add(&wanted, name);
	free(wanted.entries);
	for (size_t i = p->at; i < p->x->count; i++) {
		if (strcmp(p->x->entries[i].name, key.name) == 0) {
			p->misplaced |= i != p->at;
			p->at = i + 1U;
			return &p->x->entries[i];
		}
	}
	p->misplaced = TRUE;
	return NULL;
}

static std_bool omitted(const Pass *p, const Entry *e)
{
	char name[64];
	if (p->omit == NULL) {
		return FALSE;
	}
	unit(e, name, sizeof(name));
	return strcmp(p->omit, name) == 0;
}

static uint64_t pass_value(void *context, const char *name, AthrillStateType type, void *field, uint64_t most)
{
	Pass *p = context;
	std_bool number = type != ATHRILL_STATE_TYPE_F32 && type != ATHRILL_STATE_TYPE_F64;
	if (p->mode == ATHRILL_STATE_ASK || p->mode == ATHRILL_STATE_SAVE) {
		uint64 bits = get(type, field);
		if (bits > most && type != ATHRILL_STATE_TYPE_S32 && type != ATHRILL_STATE_TYPE_S64 && number) {
			p->refused = TRUE;
			return 0;
		}
		if (p->mode == ATHRILL_STATE_SAVE) {
			Entry *e = add(p->x, name);
			e->type = type;
			e->bits = bits;
			e->most = most;
		}
		return number ? bits : 0;
	}
	Entry *e = saved(p, name);
	if (e == NULL) {
		return 0;
	}
	uint64 bits = e->bits;
	if (p->change == (size_t)(e - p->x->entries)) {
		bits = p->changed_to;
	}
	if (omitted(p, e) && field != NULL) {
		return number ? get(type, field) : 0;
	}
	if (bits > most && number) {
		p->refused = TRUE;
		return 0;
	}
	if (p->mode == ATHRILL_STATE_LOAD && field != NULL) {
		put(type, field, bits);
	}
	return number ? bits : 0;
}

static void pass_bytes(void *context, const char *name, void *data, uint64_t size)
{
	Pass *p = context;
	if (p->mode == ATHRILL_STATE_ASK) {
		return;
	}
	if (p->mode == ATHRILL_STATE_SAVE) {
		part_x_bytes(p->x, name, data, (size_t)size);
		return;
	}
	Entry *e = saved(p, name);
	if (e != NULL && e->size != size) {
		p->misplaced = TRUE;
	} else if (e != NULL && p->mode == ATHRILL_STATE_LOAD && data != NULL && !omitted(p, e)) {
		memcpy(data, e->data, (size_t)size);
	}
}

static void pass_refuse(void *context, const char *reason)
{
	(void)reason;
	((Pass *)context)->refused = TRUE;
}

static void pass_outside(void *context, const char *kind, const char *need)
{
	(void)context;
	(void)kind;
	(void)need;
}

static void go_through(Pass *p, AthrillStateMode mode, void *world)
{
	AthrillStateIo io = {ATHRILL_STATE_ABI, sizeof(io), mode, p, pass_value, pass_bytes, pass_refuse, pass_outside,
		pass_outside};
	void *instance = part->instance(world);
	p->mode = mode;
	p->at = 0;
	if (mode == ATHRILL_STATE_SAVE) {
		clear(p->x);
	}
	if (mode == ATHRILL_STATE_ASK && part->state->ask != NULL) {
		part->state->ask(instance, &io);
	}
	saving = TRUE;
	part->state->fields(instance, &io);
	if (mode == ATHRILL_STATE_LOAD && part->state->loaded != NULL) {
		part->state->loaded(instance);
	}
	saving = FALSE;
}

static Pass pass(PartX *x, const char *omit)
{
	return (Pass){ .x = x, .omit = omit, .change = SIZE_MAX };
}

static void save(void *world, PartX *x)
{
	Pass p = pass(x, NULL);
	go_through(&p, ATHRILL_STATE_SAVE, world);
	if (p.refused) {
		part_fail("a reached state is refused");
	}
}

/* A new part that goes on in place of the old one */
static void *restore(void *old, unsigned config, PartX *x, const char *omit)
{
	Pass p = pass(x, omit);
	Outputs opening = {0};
	save(old, x);
	output = &opening;
	void *world = part->open(config, TRUE);
	output = NULL;
	if (part->carry != NULL) {
		part->carry(old, world);
	}
	go_through(&p, ATHRILL_STATE_CHECK, world);
	if (omit == NULL && (p.refused || p.misplaced || p.at != x->count)) {
		broken("checking does not take what was saved", part->state->type);
	}
	p = pass(x, omit);
	go_through(&p, ATHRILL_STATE_LOAD, world);
	if (omit == NULL && (p.refused || p.misplaced || p.at != x->count)) {
		broken("loading does not take what was saved", part->state->type);
	}
	part->close(old);
	return world;
}

/* wanted may leave open what has no meaning now */
static void compare_x(const char *what, const PartX *wanted, const PartX *x)
{
	for (size_t i = 0; i < wanted->count && i < x->count; i++) {
		const Entry *a = &wanted->entries[i], *b = &x->entries[i];
		if (strcmp(a->name, b->name) != 0) {
			part_fail("%s: %s where the code saves %s", what, a->name, b->name);
		}
		if (!a->any && (a->bits != b->bits || a->size != b->size ||
				(a->size != 0U && memcmp(a->data, b->data, (size_t)a->size) != 0))) {
			part_fail("%s: %s is 0x%" PRIx64 ", but 0x%" PRIx64 " in the code", what, a->name,
				(uint64_t)a->bits, (uint64_t)b->bits);
		}
	}
	if (wanted->count != x->count) {
		part_fail("%s: %zu values, but %zu in the code", what, wanted->count, x->count);
	}
}

static void compare_outputs(const char *what, uint64 result, const Outputs *a, uint64 other, const Outputs *b)
{
	if (result != other) {
		part_fail("%s: 0x%" PRIx64 ", but 0x%" PRIx64, what, (uint64_t)result, (uint64_t)other);
	}
	for (unsigned i = 0; i < a->count && i < b->count; i++) {
		if (a->entries[i].kind != b->entries[i].kind || a->entries[i].value != b->entries[i].value) {
			part_fail("%s: output %u is %c%" PRIu64 ", but %c%" PRIu64, what, i, a->entries[i].kind,
				(uint64_t)a->entries[i].value, b->entries[i].kind, (uint64_t)b->entries[i].value);
		}
	}
	if (a->count != b->count) {
		part_fail("%s: %u outputs, but %u", what, a->count, b->count);
	}
}

/* T4 */
static void refuses(void *world, unsigned config, PartX *x, size_t entry, uint64 value, const char *condition,
	const char *accepted)
{
	Pass p = pass(x, NULL);
	p.change = entry;
	p.changed_to = value;
	void *other = part->open(config, TRUE);
	if (part->carry != NULL) {
		part->carry(world, other);
	}
	go_through(&p, ATHRILL_STATE_CHECK, other);
	part->close(other);
	if (p.refused == (accepted != NULL)) {
		part_fail(p.refused ? "%s: %s = 0x%" PRIx64 " is refused now, remove it from the known ones" :
			"%s: %s = 0x%" PRIx64 " is not refused", condition, x->entries[entry].name, (uint64_t)value);
	}
}

static void check_limits(void *world, unsigned config, PartX *x)
{
	static const uint64 largest[] = {UINT8_MAX, UINT16_MAX, UINT32_MAX, UINT64_MAX, 0, 0, 0, 0, UINT8_MAX};
	for (size_t i = 0; i < x->count; i++) {
		const Entry *e = &x->entries[i];
		if (e->data == NULL && e->most < largest[e->type]) {
			refuses(world, config, x, i, e->most + 1U, "limit", NULL);
		}
	}
}

static void check_bad(void *world, unsigned config, PartX *x, const void *f)
{
	for (size_t b = 0; b < part->bad_count; b++) {
		const PartBad *bad = &part->bad[b];
		if (bad_tries[b] >= 20U || !bad->when(f)) {
			continue;
		}
		size_t i = 0;
		while (i < x->count) {
			char name[64];
			unit(&x->entries[i], name, sizeof(name));
			if (strcmp(name, bad->member) == 0) {
				break;
			}
			i++;
		}
		if (i == x->count) {
			broken("no such member", bad->member);
		}
		bad_tries[b]++;
		refuses(world, config, x, i, bad->value, bad->condition, bad->accepted);
	}
}

static void check_expected(const PartStep *s, uint64 result, const Outputs *o)
{
	if (s->result != PART_ANY && (uint64)s->result != result) {
		part_fail("F gives 0x%" PRIx64 ", expected 0x%" PRIx64, (uint64_t)result, (uint64_t)s->result);
	}
	if (s->outputs != NULL) {
		char text[1024] = "";
		size_t length = 0;
		for (unsigned i = 0; i < o->count && length < sizeof(text) - 32U; i++) {
			length += (size_t)snprintf(text + length, sizeof(text) - length, "%s%c%" PRIu64, i ? " " : "",
				o->entries[i].kind, (uint64_t)o->entries[i].value);
		}
		if (strcmp(text, s->outputs) != 0) {
			part_fail("F tells \"%s\", expected \"%s\"", text, s->outputs);
		}
	}
}

typedef struct {
	void *f, *unbroken, *restored;
	PartX x, x2, xf;
	Outputs of, oa, ob;
} Machines;

/* The same events for F, the model, and a model that is replaced by a restored one again and again */
static void run_events(const Run *run, Machines *m)
{
	PartRandom random = { run->seed * 1000003ULL + 17U };
	unsigned config = run->script != NULL ? run->script->config : run->seed % part->configs;
	size_t steps = run->script != NULL ? run->script->count : part->begin_count + (part->steps ? part->steps : 400U);
	uint64 clock = run->script != NULL ? 0 : 1;
	std_bool compared = run->formula && run->omit == NULL;

	part->start(m->f, config);
	output = &m->oa;
	m->unbroken = part->open(config, FALSE);
	if (run->restore) {
		m->restored = part->open(config, FALSE);
	}
	past_count = 0;
	for (size_t i = 0; i < steps; i++) {
		const PartStep *s = NULL;
		PartEvent event;
		if (run->script != NULL) {
			s = &run->script->steps[i];
		} else if (i < part->begin_count) {
			s = &part->begin[i];
		}
		if (s != NULL) {
			clock += s->wait;
			event = s->event;
		} else {
			uint64 next = clock + part->waits[part_random(&random, (uint32)part->wait_count)];
			uint64 due = part->due(m->f);
			event = part->event(&random, m->f);
			/* Often to the clock before a due one, and mostly the tick comes first there */
			if (due != PART_NO_CLOCK && due > clock + 1U && part_random(&random, 8) == 0) {
				next = due - 1U;
			}
			if (due != PART_NO_CLOCK && next >= due) {
				next = due;
				if (part_random(&random, 10) < 7U) {
					event = part->tick;
				}
			}
			clock = next;
		}
		snprintf(where, sizeof(where), "%s %u, step %zu, clock %" PRIu64,
			run->script != NULL ? run->script->name : "run", run->seed, i, (uint64_t)clock);
		past[past_count++ % PART_COUNT(past)] = (Past){event, clock};

		m->of.count = m->oa.count = m->ob.count = 0;
		m->oa.wakes = m->ob.wakes = 0;
		output = &m->of;
		uint64 rf = part->formula(m->f, &event, clock, run->known);
		output = &m->oa;
		uint64 ra = part->model(m->unbroken, &event, clock);
		output = NULL;
		save(m->unbroken, &m->x);
		if (s != NULL && run->script != NULL && run->known == 0U) {
			check_expected(s, rf, &m->of);
		}
		if (compared) {
			part->conditions(m->f, clock);
			compare_outputs("F and the code", rf, &m->of, ra, &m->oa);
			clear(&m->xf);
			part->x(m->f, &m->xf);
			compare_x("F", &m->xf, &m->x);
		}
		if (!run->restore) {
			continue;
		}
		output = &m->ob;
		uint64 rb = part->model(m->restored, &event, clock);
		output = NULL;
		compare_outputs("unbroken and restored", ra, &m->oa, rb, &m->ob);
		if (m->oa.wakes != m->ob.wakes) {
			part_fail("unbroken and restored: %u requests for a tick, but %u", m->oa.wakes, m->ob.wakes);
		}
		if (run->omit == NULL) {
			save(m->restored, &m->x2);
			compare_x("unbroken and restored", &m->x, &m->x2);
		}
		std_bool now = run->script != NULL || part_random(&random, 5) == 0;
		for (size_t k = 0; k < part->moment_count; k++) {
			if (part->moments[k].at(m->f, &event, clock)) {
				now = TRUE;
				moment_hits[k] += counting;
			}
		}
		if (now) {
			if (counting) {
				check_bad(m->unbroken, config, &m->x, m->f);
				if (i % 50U == 0U) {
					Pass p = pass(&m->x, NULL);
					check_limits(m->unbroken, config, &m->x);
					go_through(&p, ATHRILL_STATE_ASK, m->restored);
					if (p.refused) {
						part_fail("asking refuses");
					}
				}
			}
			m->restored = restore(m->restored, config, &m->x2, run->omit);
		}
	}
}

static void free_x(PartX *x)
{
	clear(x);
	free(x->entries);
}

static void done(Machines *m)
{
	output = NULL;
	saving = FALSE;
	if (m->unbroken != NULL) {
		part->close(m->unbroken);
	}
	if (m->restored != NULL) {
		part->close(m->restored);
	}
	free_x(&m->x);
	free_x(&m->x2);
	free_x(&m->xf);
	free(m->f);
	free(m);
}

static Machines *machines(void)
{
	Machines *m = room(NULL, sizeof(*m));
	memset(m, 0, sizeof(*m));
	m->f = room(NULL, part->formula_size);
	memset(m->f, 0, part->formula_size);
	return m;
}

/* TRUE: there was a difference */
static std_bool differs(const Run *run)
{
	Machines *volatile m = machines();
	jmp_buf here;
	volatile std_bool result = TRUE;
	stop = &here;
	if (setjmp(here) == 0) {
		run_events(run, m);
		result = FALSE;
	}
	stop = NULL;
	done(m);
	return result;
}

static void has_to_agree(const Run *run)
{
	Machines *m = machines();
	run_events(run, m);
	done(m);
}

/* In how many of all runs and scripts */
static unsigned count_differing(Run run, unsigned runs, unsigned *of)
{
	unsigned count = 0;
	for (size_t i = 0; i < part->script_count; i++) {
		run.script = &part->scripts[i];
		count += differs(&run);
	}
	run.script = NULL;
	for (run.seed = 0; run.seed < runs; run.seed++) {
		count += differs(&run);
	}
	*of = runs + (unsigned)part->script_count;
	return count;
}

/* The names of all values that were ever saved */
typedef struct {
	char (*names)[64];
	size_t count;
} Names;

static void collect_names(Names *names)
{
	for (unsigned config = 0; config < part->configs + part->script_count; config++) {
		Machines *m = machines();
		Run run = { .seed = config, .known = ~0U };
		if (config >= part->configs) {
			run.script = &part->scripts[config - part->configs];
		}
		run_events(&run, m);
		for (size_t i = 0; i < m->x.count; i++) {
			char name[64];
			unit(&m->x.entries[i], name, sizeof(name));
			size_t k = 0;
			while (k < names->count && strcmp(names->names[k], name) != 0) {
				k++;
			}
			if (k == names->count) {
				names->names = room(names->names, (k + 1U) * sizeof(*names->names));
				memcpy(names->names[names->count++], name, sizeof(name));
			}
		}
		done(m);
	}
}

int part_check_main(const PartCheck *check, int argc, char **argv)
{
	unsigned missing = 0, of;
	part = check;
	unsigned runs = argc > 1 ? (unsigned)strtoul(argv[1], NULL, 0) : part->runs ? part->runs : 60U;
	if (part->bad_count > PART_COUNT(bad_tries) || part->known_count > 31U) {
		broken("too many entries", "");
	}
	line_hits = calloc(part->line_count + 1U, sizeof(*line_hits));
	moment_hits = calloc(part->moment_count + 1U, sizeof(*moment_hits));
	if (line_hits == NULL || moment_hits == NULL) {
		broken("no memory", "");
	}
	const unsigned all = (1U << part->known_count) - 1U;

	counting = TRUE;
	/* F says what the specification expects */
	for (size_t i = 0; i < part->script_count; i++) {
		Machines *m = machines();
		run_events(&(Run){ .script = &part->scripts[i] }, m);
		done(m);
	}
	/* T1, T2, T4 */
	for (size_t i = 0; i < part->script_count; i++) {
		has_to_agree(&(Run){ .script = &part->scripts[i], .known = all, .formula = TRUE, .restore = TRUE });
	}
	for (unsigned seed = 0; seed < runs; seed++) {
		has_to_agree(&(Run){ .seed = seed, .known = all, .formula = TRUE, .restore = TRUE });
	}
	counting = FALSE;
	printf("%s: F = code and restored = unbroken in %u runs and %zu scripts\n", part->name, runs, part->script_count);

	for (size_t i = 0; i < part->line_count; i++) {
		if (line_hits[i] == 0U) {
			missing++;
			printf("  line %s of F was never applied\n", part->lines[i]);
		}
	}
	for (size_t i = 0; i < part->moment_count; i++) {
		if (moment_hits[i] == 0U) {
			missing++;
			printf("  moment %s was never met\n", part->moments[i].name);
		}
	}
	for (size_t i = 0; i < part->bad_count; i++) {
		if (bad_tries[i] == 0U) {
			missing++;
			printf("  condition %s was never tried with %s\n", part->bad[i].condition, part->bad[i].member);
		} else if (part->bad[i].accepted != NULL) {
			printf("  condition %s: %s = 0x%" PRIx64 " is accepted, %s\n", part->bad[i].condition, part->bad[i].member,
				(uint64_t)part->bad[i].value, part->bad[i].accepted);
		}
	}
	/* Existing bugs: they are still there */
	for (size_t i = 0; i < part->known_count; i++) {
		unsigned count = count_differing((Run){ .known = all & ~(1U << i), .formula = TRUE }, runs, &of);
		printf("  %s (%s) differs in %u of %u\n", part->known[i].name, part->known[i].issue, count, of);
		if (count == 0U) {
			missing++;
			printf("  %s does not show: corrected, or no event reaches it\n", part->known[i].name);
		}
	}
	/* T3 */
	Names names = {0};
	collect_names(&names);
	for (size_t i = 0; i < names.count; i++) {
		const char *name = names.names[i];
		if (listed(part->checks, name)) {
			continue;
		}
		unsigned count = count_differing((Run){ .known = all, .restore = TRUE, .omit = name }, runs, &of);
		printf("  without %s: %u of %u\n", name, count, of);
		if (count == 0U) {
			missing++;
			printf("  %s can be left out: not state, or the events are too weak\n", name);
		}
	}
	printf("%s: %zu lines, %zu moments, %zu values, %u missing\n", part->name, part->line_count, part->moment_count,
		names.count, missing);
	free(names.names);
	free(line_hits);
	free(moment_hits);
	return missing != 0U;
}
