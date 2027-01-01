/* One test for the state of all parts. A part gives its tables, part_check_main() does the rest.
 * docs/design/state/README.md describes what a specification has. F, X, P and T are explained there.
 * SPDX-License-Identifier: MIT
 */
#ifndef PART_CHECK_H
#define PART_CHECK_H

#include "athrill_device_if.h"

#define PART_COUNT(a) (sizeof(a) / sizeof((a)[0]))
#define PART_NO_CLOCK UINT64_MAX

/* What a part gets from outside: a register access, a byte, a tick */
typedef struct {
	unsigned op;
	uint64 a, b;
} PartEvent;

/* One step of a named moment. The clock moves on by wait first. */
typedef struct {
	uint64 wait;
	PartEvent event;
	int64_t result;		/* what F returns, or PART_ANY */
	const char *outputs;	/* what F tells others, as "i1 d0", or NULL if it does not matter */
} PartStep;
#define PART_ANY INT64_MIN

typedef struct {
	const char *name;
	unsigned config;
	const PartStep *steps;
	size_t count;
	std_bool slow;		/* leaving out values uses it only if the others show nothing, and broken values never */
	std_bool apart;		/* restored only at the moments, not after each step: a restore changes what follows */
} PartScript;
#define PART_SCRIPT(name, config, steps) {name, config, steps, PART_COUNT(steps), FALSE, FALSE}
#define PART_SLOW_SCRIPT(name, config, steps) {name, config, steps, PART_COUNT(steps), TRUE, FALSE}
#define PART_APART_SCRIPT(name, config, steps) {name, config, steps, PART_COUNT(steps), FALSE, TRUE}

/* A moment that a run has to meet. It is looked at after each event, and a restore is made there. */
typedef struct {
	const char *name;
	std_bool (*at)(const void *f, const PartEvent *last, uint64 clock);
} PartMoment;

/* An existing bug. While its bit is set, the formula takes the way of the code. */
#define PART_COMPARED 0x80000000U	/* set too when F is compared with the code, not with the specification's examples */
typedef struct {
	const char *name;
	const char *issue;
} PartKnown;

/* X that breaks a condition: the value is put in place of the one saved, when the moment fits. It shows that
 * conditions() would see a mistake in what is saved. A restore need not refuse it. */
typedef struct {
	const char *condition;
	const char *member;
	uint64 value;
	std_bool (*when)(const void *f);
} PartBad;

/* A check of the state function that no broken value proves to be needed, and why it stays */
typedef struct {
	const char *check;	/* "limit rx.count", or "refuse " and its reason */
	const char *reason;
} PartNeedless;

typedef struct PartX PartX;
typedef struct PartRandom { uint64 state; } PartRandom;

typedef struct {
	const char *name;
	const AthrillDeviceStateOps *state;
	unsigned configs;

	/* The model with a world around it. The callbacks of the world use part_output and part_touch. */
	void *(*open)(unsigned config, std_bool restoring);
	void (*close)(void *world);
	void *(*instance)(void *world);
	uint64 (*model)(void *world, const PartEvent *event, uint64 clock);
	/* For broken values: the part has done so much that more events show nothing new, only take long, as with a chain
	 * without an end that is started by each of them. The rest is left out. NULL: never */
	std_bool (*enough)(void *world);
	/* What belongs to the world and not to the part, as a disk. NULL: nothing */
	void (*carry)(void *from, void *to);
	/* What a restore does on purpose, as ending a viewer's session. F and the unbroken model are told of each
	 * restore and do the same. NULL: a restore changes nothing */
	void (*restored)(void *f, void *unbroken);

	/* F. Its state is one struct without pointers to itself. */
	size_t formula_size;
	void (*start)(void *f, unsigned config);
	uint64 (*formula)(void *f, const PartEvent *event, uint64 clock, unsigned known);
	void (*x)(const void *f, PartX *x);
	uint64 (*due)(const void *f);	/* What F has to do at a clock, or PART_NO_CLOCK. The clock does not pass it. */
	/* PART_CHECK for each condition of X, on what was saved. F helps with P and with what is worked out. */
	void (*conditions)(const PartX *saved, const void *f, uint64 clock);
	const char *const *lines;
	size_t line_count;

	PartEvent (*event)(PartRandom *random, const void *f);
	PartEvent tick;
	const uint32 *waits;
	size_t wait_count;
	const PartStep *begin;	/* before the random events */
	size_t begin_count;

	const PartScript *scripts;
	size_t script_count;
	const PartMoment *moments;
	size_t moment_count;
	const PartKnown *known;
	size_t known_count;
	const PartBad *bad;
	size_t bad_count;
	const PartNeedless *needless;
	size_t needless_count;
	/* Saved only to be compared, so that leaving it out changes nothing. NULL-terminated, or NULL */
	const char *const *checks;
	/* Arrays whose elements are state of their own, as registers. They are left out one by one, and in checks
	 * an element is "reg[3]". NULL-terminated, or NULL */
	const char *const *each;
	/* Checks that do not fit into the tables. The lines of F that they apply count. NULL: none */
	void (*more)(void);
	/* The runs, 0: 60 of 400 events */
	unsigned runs, steps;
	unsigned broken;	/* states with broken values, 0: 2000 */
} PartCheck;

int part_check_main(const PartCheck *part, int argc, char **argv);

/* The part tells somebody something. kind is one letter. */
void part_output(char kind, uint64 value);
/* The part asks for a tick. F does not speak of it, but an unbroken and a restored part do it alike. */
void part_wake(void);
/* The part looks at something outside. It must not while its state is saved or loaded. */
void part_touch(void);

/* The lines of F: #define LINES(X) X(A01) X(A02) ..., PART_LINES(LINES), then L(A01) where the line is applied */
#define PART_LINE_ID(id) LINE_##id,
#define PART_LINE_NAME(id) #id,
#define PART_LINES(list) enum { list(PART_LINE_ID) LINE_COUNT }; static const char *const line_names[] = { list(PART_LINE_NAME) }
#define L(id) part_line(LINE_##id)
void part_line(unsigned line);

/* The values of X, under the names and in the order of the code's state function. any: F gives it no meaning now. */
void part_x(PartX *x, const char *name, uint64 value);
void part_x_any(PartX *x, const char *name);
void part_x_bytes(PartX *x, const char *name, const void *data, size_t size);

/* What was saved: "divisor", or "reg[8]" for one of several */
uint64 part_value(const PartX *saved, const char *name);
/* Walk a large array of records in save order, checking each member name. */
uint64 part_next_value(const PartX *saved, size_t *at, const char *name);

/* For more(). NULL: the part refused. part_load takes a new part, as after a restore. */
PartX *part_save(void *world);
/* One value of what part_save() gives, or refused in place of NULL. The part's state function does the same, but only this
 * value is kept: for a look at each event. */
uint64 part_saved(void *world, const char *name, uint64 refused);
void part_load(void *world, PartX *x);
void part_free(PartX *x);
/* Why a restore refuses it, or NULL. The part stays as it is. */
const char *part_refusal(void *world, PartX *x);
/* Compare a step in two worlds and all saved values, including the bytes. */
void part_compare(const char *name, void *a, void *b, const PartEvent *event, uint64 clock);
void part_compare_x(const char *name, const PartX *a, const PartX *b);

/* Always the same numbers on every platform */
uint32 part_random(PartRandom *random, uint32 below);
#define PART_PICK(random, array) ((array)[part_random(random, PART_COUNT(array))])

void part_fail(const char *format, ...);
void part_condition(std_bool holds, const char *name);
#define PART_CHECK(condition, name) part_condition(condition, name)

#endif
