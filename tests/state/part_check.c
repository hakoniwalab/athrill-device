/* SPDX-License-Identifier: MIT */
#include "part_check.h"

#include <inttypes.h>
#include <limits.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* What happened in one event */
typedef struct {
	unsigned count, wakes;
	struct { char kind; uint64 value; } entries[4096];
} Outputs;

/* One saved value. Its name is without the index: values of one name follow in their order. */
typedef struct {
	char name[48];
	const char *literal;		/* the name as the state function gave it, or NULL */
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
	size_t *latest;			/* of each name */
	size_t found;			/* the name of the last entry: mostly the same or the next follows */
	size_t names, name_room;
};

typedef struct {
	PartX *x;			/* NULL while saving: only the value named only */
	const char *only;
	uint64 value;
	std_bool found;
	size_t at;
	AthrillStateMode mode;
	const char *omit;		/* keeps the value that a new part has */
	size_t omit_length;		/* of the name, without [index] */
	unsigned omit_index;		/* UINT_MAX: all */
	size_t change;			/* put changed_to in place of this entry */
	uint64 changed_to;
	const char *without;		/* the check that is switched off */
	const char *reason;		/* of the last refusal, NULL for a limit */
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

/* The names of all values that were ever saved */
typedef struct {
	char (*names)[64];
	size_t count;
} Names;

static const PartCheck *part;
static Outputs *output;
static std_bool saving;
static jmp_buf *stop;		/* a difference is what we look for */
static unsigned long *line_hits, *moment_hits, bad_tries[64];
static const char *probing;	/* the condition that a changed value has to break */
static std_bool probed;
static std_bool counting;
static unsigned refusals;	/* of a restore with a member left out */
static Names *collecting;
static const PartBad *wanted;	/* run_events ends where this value would be wrong */
static void collect(Names *names, const PartX *x);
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

void part_condition(std_bool holds, const char *name)
{
	if (holds) {
		return;
	}
	if (probing == NULL) {
		part_fail("%s does not hold in what was saved", name);
	}
	probed |= strcmp(probing, name) == 0;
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

/* rx.bytes[(head + i) % 16] and data[i].word: only the names of the members */
static void member(const char *name, char *text, size_t size)
{
	size_t length = 0;
	unsigned depth = 0;
	for (const char *c = name; *c != '\0'; c++) {
		depth += *c == '[';
		if (depth == 0 && *c != ' ' && length + 1U < size) {
			text[length++] = *c;
		}
		depth -= *c == ']';
	}
	text[length] = '\0';
}

static Entry *next_entry(PartX *x)
{
	if (x->count == x->room) {
		x->room = x->room * 2U + 16U;
		x->entries = room(x->entries, x->room * sizeof(Entry));
	}
	Entry *e = &x->entries[x->count++];
	memset(e, 0, sizeof(*e));
	return e;
}

static Entry *numbered(PartX *x, Entry *e)
{
	for (size_t k = 0, i = x->found; k < x->names; k++, i = i + 1U < x->names ? i + 1U : 0U) {
		const Entry *before = &x->entries[x->latest[i]];
		if (strcmp(before->name, e->name) == 0) {
			e->index = before->index + 1U;
			x->latest[i] = x->count - 1U;
			x->found = i;
			return e;
		}
	}
	if (x->names == x->name_room) {
		x->name_room = x->name_room * 2U + 16U;
		x->latest = room(x->latest, x->name_room * sizeof(*x->latest));
	}
	x->found = x->names;
	x->latest[x->names++] = x->count - 1U;
	return e;
}

static Entry *add(PartX *x, const char *name)
{
	Entry *e = next_entry(x);
	member(name, e->name, sizeof(e->name));
	return numbered(x, e);
}

/* The names of a state function are literals: the same pointer is the same name. */
static Entry *add_literal(PartX *x, const char *name)
{
	Entry *e = next_entry(x);
	e->literal = name;
	for (size_t k = 0, i = x->found; k < x->names; k++, i = i + 1U < x->names ? i + 1U : 0U) {
		const Entry *before = &x->entries[x->latest[i]];
		if (before->literal == name) {
			memcpy(e->name, before->name, sizeof(e->name));
			e->index = before->index + 1U;
			x->latest[i] = x->count - 1U;
			x->found = i;
			return e;
		}
	}
	member(name, e->name, sizeof(e->name));
	return numbered(x, e);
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

uint64 part_value(const PartX *saved, const char *name)
{
	const char *bracket = strchr(name, '[');
	size_t length = bracket != NULL ? (size_t)(bracket - name) : strlen(name);
	unsigned index = bracket != NULL ? (unsigned)strtoul(bracket + 1, NULL, 10) : 0U;
	for (size_t i = 0; i < saved->count; i++) {
		const Entry *e = &saved->entries[i];
		if (e->index == index && strlen(e->name) == length && memcmp(e->name, name, length) == 0) {
			return e->bits;
		}
	}
	broken("no such member", name);
	return 0;
}

uint64 part_next_value(const PartX *saved, size_t *at, const char *name)
{
	if (*at >= saved->count || strcmp(saved->entries[*at].name, name) != 0) {
		broken("no such member here", name);
	}
	return saved->entries[(*at)++].bits;
}

static void clear(PartX *x)
{
	for (size_t i = 0; i < x->count; i++) {
		free(x->entries[i].data);
	}
	x->count = x->names = x->found = 0;
}

static void free_x(PartX *x)
{
	clear(x);
	free(x->entries);
	free(x->latest);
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
	char key[sizeof(p->x->entries->name)];
	if (p->at < p->x->count && p->x->entries[p->at].literal == name) {
		return &p->x->entries[p->at++];
	}
	member(name, key, sizeof(key));
	for (size_t i = p->at; i < p->x->count; i++) {
		if (strcmp(p->x->entries[i].name, key) == 0) {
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
	return p->omit != NULL && (p->omit_index == UINT_MAX || p->omit_index == e->index) &&
		strncmp(p->omit, e->name, p->omit_length) == 0 && e->name[p->omit_length] == '\0';
}

static std_bool switched_off(const Pass *p, const char *kind, const char *name)
{
	size_t length = strlen(kind);
	return p->without != NULL && strncmp(p->without, kind, length) == 0 && strcmp(p->without + length, name) == 0;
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
		if (p->mode == ATHRILL_STATE_SAVE && p->x == NULL) {
			if (!p->found && *name == *p->only && strcmp(name, p->only) == 0) {
				p->found = TRUE;
				p->value = bits;
			}
		} else if (p->mode == ATHRILL_STATE_SAVE) {
			Entry *e = add_literal(p->x, name);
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
	if (bits > most && number && !switched_off(p, "limit ", e->name)) {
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
		/* Copied in any case: the sanitizers check that all of it can be read */
		PartX unused = {0};
		part_x_bytes(p->x != NULL ? p->x : &unused, name, data, (size_t)size);
		if (p->x == NULL) {
			free_x(&unused);
		}
		return;
	}
	Entry *e = saved(p, name);
	if (e != NULL && e->size != size) {
		p->misplaced = TRUE;
	} else if (e != NULL && p->mode == ATHRILL_STATE_LOAD && data != NULL && !omitted(p, e)) {
		memcpy(data, e->data, (size_t)size);
	}
}

/* A reason belongs to the part, and can have numbers in it: one check is one text, with # for a number. */
static const char *kept(const char *reason)
{
	static char texts[32][200];
	static unsigned count;
	char text[200];
	size_t length = 0;
	for (const char *c = reason; *c != '\0' && length + 1U < sizeof(text); c++) {
		std_bool digit = *c >= '0' && *c <= '9';
		if (!digit || length == 0U || text[length - 1U] != '#') {
			text[length++] = digit ? '#' : *c;
		}
	}
	text[length] = '\0';
	for (unsigned i = 0; i < count; i++) {
		if (strcmp(texts[i], text) == 0) {
			return texts[i];
		}
	}
	if (count == PART_COUNT(texts)) {
		broken("too many reasons", text);
	}
	return strcpy(texts[count++], text);
}

static void pass_refuse(void *context, const char *reason)
{
	Pass *p = context;
	reason = kept(reason);
	if (!switched_off(p, "refuse ", reason)) {
		p->reason = reason;
		p->refused = TRUE;
	}
}

static void pass_outside(void *context, const char *kind, const char *need)
{
	(void)context;
	(void)kind;
	(void)need;
}

static void pass_disk(void *context, const char *setting, const char *path)
{
	if (setting == NULL || path == NULL) {
		((Pass *)context)->refused = TRUE;
	}
}

static void pass_own_setting(void *context, const char *setting)
{
	if (setting == NULL) {
		((Pass *)context)->refused = TRUE;
	}
}

static void go_through(Pass *p, AthrillStateMode mode, void *world)
{
	AthrillStateIo io = {ATHRILL_STATE_ABI, sizeof(io), mode, p, pass_value, pass_bytes, pass_refuse, pass_outside,
		pass_disk, pass_own_setting};
	void *instance = part->instance(world);
	p->mode = mode;
	p->at = 0;
	if (mode == ATHRILL_STATE_SAVE && p->x != NULL) {
		clear(p->x);
	}
	if (mode == ATHRILL_STATE_ASK && part->state->ask != NULL) {
		part->state->ask(instance, &io);
	}
	saving = TRUE;
	if (part->state->fields != NULL) {	/* version 0: nothing to save */
		part->state->fields(instance, &io);
	}
	if (mode == ATHRILL_STATE_LOAD && part->state->loaded != NULL) {
		part->state->loaded(instance);
	}
	saving = FALSE;
}

static Pass pass(PartX *x, const char *omit)
{
	Pass p = { .x = x, .omit = omit, .omit_index = UINT_MAX, .change = SIZE_MAX };
	if (omit != NULL) {	/* as unit() writes it */
		p.omit_length = strcspn(omit, "[");
		if (omit[p.omit_length] == '[') {
			p.omit_index = (unsigned)strtoul(omit + p.omit_length + 1U, NULL, 10);
		}
	}
	return p;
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
	if (p.refused) {
		/* What is refused is never loaded, and could do harm. Another moment may show a difference. */
		refusals++;
		part->close(world);
		return old;
	}
	p = pass(x, omit);
	go_through(&p, ATHRILL_STATE_LOAD, world);
	if (omit == NULL && (p.refused || p.misplaced || p.at != x->count)) {
		broken("loading does not take what was saved", part->state->type);
	}
	part->close(old);
	return world;
}

PartX *part_save(void *world)
{
	PartX *x = room(NULL, sizeof(*x));
	memset(x, 0, sizeof(*x));
	Pass p = pass(x, NULL);
	go_through(&p, ATHRILL_STATE_SAVE, world);
	if (p.refused) {
		part_free(x);
		return NULL;
	}
	return x;
}

uint64 part_saved(void *world, const char *name, uint64 refused)
{
	Pass p = pass(NULL, NULL);
	p.only = name;
	go_through(&p, ATHRILL_STATE_SAVE, world);
	if (p.refused) {
		return refused;
	}
	if (!p.found) {
		broken("no such member", name);
	}
	return p.value;
}

void part_load(void *world, PartX *x)
{
	for (AthrillStateMode mode = ATHRILL_STATE_CHECK; mode <= ATHRILL_STATE_LOAD; mode++) {
		Pass p = pass(x, NULL);
		go_through(&p, mode, world);
		if (p.refused || p.misplaced || p.at != x->count) {
			broken("what was saved is not taken", part->state->type);
		}
	}
}

const char *part_refusal(void *world, PartX *x)
{
	Pass p = pass(x, NULL);
	go_through(&p, ATHRILL_STATE_CHECK, world);
	return !p.refused ? NULL : p.reason != NULL ? p.reason : "limit";
}

void part_free(PartX *x)
{
	clear(x);
	free(x->entries);
	free(x->latest);
	free(x);
}

/* wanted may leave open what has no meaning now */
void part_compare_x(const char *what, const PartX *wanted, const PartX *x)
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

void part_compare(const char *name, void *a, void *b, const PartEvent *event, uint64 clock)
{
	Outputs first = {0}, second = {0};
	output = &first;
	uint64 ra = part->model(a, event, clock);
	output = &second;
	uint64 rb = part->model(b, event, clock);
	output = NULL;
	compare_outputs(name, ra, &first, rb, &second);
}

/* A value over its limit is refused */
static void refuses(void *world, unsigned config, PartX *x, size_t entry, uint64 value)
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
	if (!p.refused) {
		part_fail("%s = 0x%" PRIx64 " is not refused", x->entries[entry].name, (uint64_t)value);
	}
}

static std_bool limited(const Entry *e)
{
	static const uint64 largest[] = {UINT8_MAX, UINT16_MAX, UINT32_MAX, UINT64_MAX, 0, 0, 0, 0, UINT8_MAX};
	return e->data == NULL && e->most < largest[e->type];
}

static void check_limits(void *world, unsigned config, PartX *x)
{
	for (size_t i = 0; i < x->count; i++) {
		if (limited(&x->entries[i])) {
			refuses(world, config, x, i, x->entries[i].most + 1U);
		}
	}
}

/* The conditions see what is wrong with a value */
static void check_bad(PartX *x, const void *f, uint64 clock)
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
		uint64 bits = x->entries[i].bits;
		x->entries[i].bits = bad->value;
		probing = bad->condition;
		probed = FALSE;
		part->conditions(x, f, clock);
		probing = NULL;
		x->entries[i].bits = bits;
		if (!probed) {
			part_fail("%s holds with %s = 0x%" PRIx64, bad->condition, bad->member, (uint64_t)bad->value);
		}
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
		std_bool reached = wanted != NULL && wanted->when(m->f);
		/* Without a comparison only the X at the end counts */
		if (compared || (run->restore && run->omit == NULL) || collecting != NULL || reached || i + 1U == steps) {
			save(m->unbroken, &m->x);
		}
		if (collecting != NULL) {
			collect(collecting, &m->x);
		}
		if (s != NULL && run->script != NULL && run->known == 0U) {
			check_expected(s, rf, &m->of);
		}
		if (reached) {
			return;
		}
		if (compared) {
			compare_outputs("F and the code", rf, &m->of, ra, &m->oa);
			clear(&m->xf);
			part->x(m->f, &m->xf);
			part_compare_x("F", &m->xf, &m->x);
			part->conditions(&m->x, m->f, clock);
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
			part_compare_x("unbroken and restored", &m->x, &m->x2);
		}
		std_bool now = run->script != NULL ? !run->script->apart : part_random(&random, 5) == 0;
		for (size_t k = 0; k < part->moment_count; k++) {
			if (part->moments[k].at(m->f, &event, clock)) {
				now = TRUE;
				moment_hits[k] += counting;
			}
		}
		if (now) {
			if (counting) {
				check_bad(&m->x, m->f, clock);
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
			if (part->restored != NULL) {
				part->restored(m->f, m->unbroken);
			}
		}
	}
}

/* The memory of the last machines, for the next ones */
static PartX spare[3];

static void put_back(PartX *x, PartX *place)
{
	clear(x);
	free_x(place);
	*place = *x;
}

static PartX take(PartX *place)
{
	PartX x = *place;
	memset(place, 0, sizeof(*place));
	return x;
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
	put_back(&m->x, &spare[0]);
	put_back(&m->x2, &spare[1]);
	put_back(&m->xf, &spare[2]);
	free(m->f);
	free(m);
}

static Machines *machines(void)
{
	Machines *m = room(NULL, sizeof(*m));
	memset(m, 0, sizeof(*m));
	m->f = room(NULL, part->formula_size);
	memset(m->f, 0, part->formula_size);
	m->x = take(&spare[0]);
	m->x2 = take(&spare[1]);
	m->xf = take(&spare[2]);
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
		count += !run.script->slow && differs(&run);
	}
	run.script = NULL;
	for (run.seed = 0; run.seed < runs; run.seed++) {
		count += differs(&run);
	}
	run.seed = 0;
	for (size_t i = 0; i < part->script_count && count == 0U; i++) {
		run.script = &part->scripts[i];
		count += run.script->slow && differs(&run);
	}
	*of = runs + (unsigned)part->script_count;
	return count;
}

static void collect(Names *names, const PartX *x)
{
	char last[64] = "";
	for (size_t i = 0; i < x->count; i++) {
		char name[64];
		unit(&x->entries[i], name, sizeof(name));
		if (strcmp(name, last) == 0) {
			continue;
		}
		memcpy(last, name, sizeof(name));
		size_t k = 0;
		while (k < names->count && strcmp(names->names[k], name) != 0) {
			k++;
		}
		if (k == names->count) {
			names->names = room(names->names, (k + 1U) * sizeof(*names->names));
			memcpy(names->names[names->count++], name, sizeof(name));
		}
	}
}

static void collect_names(Names *names)
{
	collecting = names;
	for (unsigned config = 0; config < part->configs + part->script_count; config++) {
		Machines *m = machines();
		Run run = { .seed = config, .known = ~0U };
		if (config >= part->configs) {
			run.script = &part->scripts[config - part->configs];
		}
		run_events(&run, m);
		done(m);
	}
	collecting = NULL;
}

/* T4: broken values are refused, or the part goes on without harm. The sanitizers look for the harm. */

#if defined(__SANITIZE_ADDRESS__)
#define SANITIZED TRUE
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
#define SANITIZED TRUE
#endif
#endif
#ifndef SANITIZED
#define SANITIZED FALSE
#endif

typedef struct {
	const char *without;
	unsigned tried, accepted;
	const char *reasons[32];
	unsigned reason_count;
} Broken;

static uint64 broken_value(PartRandom *r, const Entry *e, std_bool over)
{
	static const uint64 odd[] = {0, 1, 2, 7, 15, 16, 17, 63, 64, 65, 255, 256, 65535, 0x7fffffff, 0x80000000, UINT32_MAX,
		1ULL << 63, UINT64_MAX - 1U, UINT64_MAX};
	static const uint64 widest[] = {UINT8_MAX, UINT16_MAX, UINT32_MAX, UINT64_MAX, UINT32_MAX, UINT64_MAX, UINT32_MAX,
		UINT64_MAX, UINT8_MAX};
	uint64 value;
	switch (part_random(r, 4)) {
	case 0:
		value = PART_PICK(r, odd);
		break;
	case 1:
		value = e->bits + 1U - 2U * part_random(r, 2);
		break;
	case 2:
		value = e->most - part_random(r, 3);
		break;
	default:
		/* In two steps: compilers differ in which side of << comes first */
		value = part_random(r, UINT32_MAX);
		value <<= part_random(r, 33);
		break;
	}
	if (over) {
		return e->most + 1U + value % (widest[e->type] - e->most);
	}
	value &= widest[e->type];
	return value <= e->most ? value : value % (e->most + 1U);
}

static std_bool of_member(const PartBad *bad, const char *member)
{
	size_t length = strcspn(bad->member, "[");
	return member == NULL || (strlen(member) == length && strncmp(bad->member, member, length) == 0);
}

/* A script with a place where one of the values that break a condition fits. With a member, only one of that. */
static const PartBad *fitting(unsigned seed, Run *run, const char *member)
{
	const PartBad *bad = NULL;
	size_t count = 0;
	for (size_t i = 0; i < part->bad_count; i++) {
		count += of_member(&part->bad[i], member);
	}
	if (seed < 3U * count) {
		size_t skip = seed % count;
		for (size_t i = 0; bad == NULL; i++) {
			if (of_member(&part->bad[i], member) && skip-- == 0U) {
				bad = &part->bad[i];
			}
		}
	}
	const PartBad *found = NULL;
	for (size_t i = 0; bad != NULL && found == NULL && i < 2U * part->script_count; i++) {
		run->script = &part->scripts[(i + seed) % part->script_count];
		if (run->script->slow == (i >= part->script_count)) {
			Machines *m = machines();
			wanted = bad;
			run_events(run, m);
			wanted = NULL;
			found = bad->when(m->f) ? bad : NULL;
			done(m);
		}
	}
	if (found == NULL) {
		run->script = NULL;
	}
	return found;
}

static void go_on_broken(unsigned seed, Broken *b)
{
	PartRandom r = { seed * 77777ULL + 5U };
	unsigned config = seed % part->configs;
	Machines *m = machines();
	Run run = { .seed = seed, .known = ~0U };
	std_bool aimed = b->without != NULL && strncmp(b->without, "limit ", 6) == 0;
	const PartBad *bad = fitting(seed, &run, aimed ? b->without + 6 : NULL);
	unsigned script = part_random(&r, (uint32)part->script_count + 4U);
	if (bad != NULL) {
		config = run.script->config;
	} else if (script < part->script_count && !part->scripts[script].slow) {
		run.script = &part->scripts[script];
		config = run.script->config;
	}
	wanted = bad;
	run_events(&run, m);
	wanted = NULL;
	uint64 clock = past_count ? past[(past_count - 1U) % PART_COUNT(past)].clock : 0U;
	unsigned changes = aimed || bad != NULL ? 1U : 1U + part_random(&r, 3);
	for (unsigned k = 0; k < changes && m->x.count != 0U; k++) {
		/* First a name, so that a long array does not hide the others */
		Entry *e = &m->x.entries[m->x.latest[part_random(&r, (uint32)m->x.names)]];
		uint32 back = part_random(&r, e->index + 1U);
		for (Entry *other = e; back != 0U; back--) {
			do {
				other--;
			} while (strcmp(other->name, e->name) != 0);
			if (back == 1U) {
				e = other;
			}
		}
		std_bool over = FALSE;
		if (aimed && k == 0U) {
			uint32 from = part_random(&r, (uint32)m->x.count);
			for (size_t i = 0; i < m->x.count && !over; i++) {
				e = &m->x.entries[(from + i) % m->x.count];
				over = strcmp(e->name, b->without + 6) == 0 && limited(e);
			}
		}
		if (bad != NULL) {
			char name[64] = "";
			for (size_t i = 0; i < m->x.count && strcmp(name, bad->member) != 0; i++) {
				e = &m->x.entries[i];
				unit(e, name, sizeof(name));
			}
			e->bits = bad->value;
		} else if (e->data != NULL && e->size == 0U) {
			continue;	/* no data yet */
		} else if (e->data != NULL) {
			/* Clang draws the byte before the index in the assignment. */
			uint8 value = (uint8)part_random(&r, 256);
			e->data[part_random(&r, (uint32)e->size)] = value;
		} else {
			e->bits = broken_value(&r, e, over);
		}
	}
	void *world = part->open(config, TRUE);
	if (part->carry != NULL) {
		part->carry(m->unbroken, world);
	}
	Pass p = pass(&m->x, NULL);
	p.without = b->without;
	go_through(&p, ATHRILL_STATE_CHECK, world);
	b->tried++;
	if (p.reason != NULL) {
		unsigned i = 0;
		while (i < b->reason_count && strcmp(b->reasons[i], p.reason) != 0) {
			i++;
		}
		if (i == b->reason_count && i < PART_COUNT(b->reasons)) {
			b->reasons[b->reason_count++] = p.reason;
		}
	}
	if (!p.refused) {
		b->accepted++;
		p = pass(&m->x, NULL);
		p.without = b->without;
		go_through(&p, ATHRILL_STATE_LOAD, world);
		/* First the rest of the script, which can lead to where the value is used */
		for (size_t i = past_count; bad != NULL && i < run.script->count; i++) {
			clock += run.script->steps[i].wait;
			part->model(world, &run.script->steps[i].event, clock);
		}
		unsigned events = part_random(&r, 10) == 0 ? 400 : 40;
		for (unsigned i = 0; i < events && (part->enough == NULL || !part->enough(world)); i++) {
			PartEvent event = part->event(&r, m->f);
			clock += part->waits[part_random(&r, (uint32)part->wait_count)];
			part->model(world, part_random(&r, 4) == 0 ? &part->tick : &event, clock);
		}
		/* It can be saved again, or says that it cannot */
		PartX again = {0};
		p = pass(&again, NULL);
		go_through(&p, ATHRILL_STATE_SAVE, world);
		free_x(&again);
	}
	part->close(world);
	done(m);
}

/* --checks lists what the state function checks. A bool is always limited, as its macro does it. */
static int list_checks(void)
{
	static const char *names[256];
	size_t count = 0;
	Broken b = {0};
	for (unsigned seed = 0; seed < (part->broken ? part->broken : 2000U); seed++) {
		go_on_broken(seed, &b);
	}
	for (unsigned config = 0; config < part->configs + part->script_count; config++) {
		Machines *m = machines();
		Run run = { .seed = config, .known = ~0U };
		if (config >= part->configs) {
			run.script = &part->scripts[config - part->configs];
			if (run.script->slow) {
				done(m);
				continue;
			}
		}
		run_events(&run, m);
		for (size_t i = 0; i < m->x.count; i++) {
			const Entry *e = &m->x.entries[i];
			size_t k = 0;
			while (k < count && strcmp(names[k], e->name) != 0) {
				k++;
			}
			if (k == count && count < PART_COUNT(names) && limited(e) && e->type != ATHRILL_STATE_TYPE_BOOL) {
				char *copy = room(NULL, sizeof(e->name));
				memcpy(copy, e->name, sizeof(e->name));
				names[count++] = copy;
			}
		}
		done(m);
	}
	printf("%s\nstates %u\n", SANITIZED ? "sanitized" : "not sanitized", part->broken ? part->broken : 2000U);
	for (size_t i = 0; i < count; i++) {
		printf("check limit %s\n", names[i]);
		free((void *)names[i]);
	}
	for (unsigned i = 0; i < b.reason_count; i++) {
		printf("check refuse %s\n", b.reasons[i]);
	}
	for (size_t i = 0; i < part->needless_count; i++) {
		printf("needless %s\t%s\n", part->needless[i].check, part->needless[i].reason);
	}
	return EXIT_SUCCESS;
}

/* --broken from to [check]: goes on with broken values, with one check switched off */
static int go_on_all_broken(int argc, char **argv)
{
	unsigned from = (unsigned)strtoul(argv[2], NULL, 0), to = (unsigned)strtoul(argv[3], NULL, 0);
	Broken b = { .without = argc > 4 ? argv[4] : NULL };
	for (unsigned seed = from; seed < to; seed++) {
		go_on_broken(seed, &b);
	}
	printf("%s: %u broken states, %u accepted, no harm\n", part->name, b.tried, b.accepted);
	return EXIT_SUCCESS;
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
	if (argc > 1 && strcmp(argv[1], "--checks") == 0) {
		return list_checks();
	}
	if (argc > 3 && strcmp(argv[1], "--broken") == 0) {
		return go_on_all_broken(argc, argv);
	}
	const unsigned all = ((1U << part->known_count) - 1U) | PART_COMPARED;

	counting = TRUE;
	/* F says what the specification expects */
	for (size_t i = 0; i < part->script_count; i++) {
		Machines *m = machines();
		run_events(&(Run){ .script = &part->scripts[i] }, m);
		done(m);
	}
	/* T1 and T2, with the conditions of all that is saved */
	for (size_t i = 0; i < part->script_count; i++) {
		has_to_agree(&(Run){ .script = &part->scripts[i], .known = all, .formula = TRUE, .restore = TRUE });
	}
	for (unsigned seed = 0; seed < runs; seed++) {
		has_to_agree(&(Run){ .seed = seed, .known = all, .formula = TRUE, .restore = TRUE });
	}
	if (part->more != NULL) {
		snprintf(where, sizeof(where), "more");
		past_count = 0;
		part->more();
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
		refusals = 0;
		unsigned count = count_differing((Run){ .known = all, .restore = TRUE, .omit = name }, runs, &of);
		if (count == 0U && refusals != 0U) {
			printf("  without %s: refused\n", name);
			continue;
		}
		printf("  without %s: %u of %u\n", name, count, of);
		if (count == 0U) {
			missing++;
			printf("  %s can be left out: not state, or the events are too weak\n", name);
		}
	}
	printf("%s: %zu lines, %zu moments, %zu values, %u missing\n", part->name, part->line_count, part->moment_count,
		names.count, missing);
	for (size_t i = 0; i < PART_COUNT(spare); i++) {
		free_x(&spare[i]);
	}
	free(names.names);
	free(line_hits);
	free(moment_hits);
	return missing != 0U;
}
