/*
 * Points of an issue that were found by reading, one process for each. A test
 * wants the right behaviour: it fails (or crashes, or is over its time) as long
 * as the point is there. The line that starts with REPRO has what was seen.
 * SPDX-License-Identifier: MIT
 */
#ifndef ATHRILL_DEVICE_REPRO_H
#define ATHRILL_DEVICE_REPRO_H

#include <signal.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "athrill_device_if.h"

static const char *repro_name = "?";
static volatile unsigned long long repro_count;	/* what goes on without an end */

static void repro_late(int signal)
{
	char text[160];
	int size = snprintf(text, sizeof(text), "REPRO %s: HAPPENS: not back after the time limit (count %llu)\n",
		repro_name, repro_count);

	(void)signal;
	(void)!write(1, text, (size_t)size);
	_exit(1);
}

/* The call that follows has to be back in time. */
static __attribute__((unused)) void repro_limit(unsigned seconds)
{
	(void)signal(SIGALRM, repro_late);
	(void)alarm(seconds);
}

static __attribute__((unused, format(printf, 2, 3))) int repro_result(int happens, const char *format, ...)
{
	va_list args;

	(void)alarm(0U);
	printf("REPRO %s: %s: ", repro_name, happens ? "HAPPENS" : "no");
	va_start(args, format);
	(void)vprintf(format, args);
	va_end(args);
	printf("\n");
	(void)fflush(stdout);
	return happens ? 1 : 0;
}

typedef struct {
	const char *name;
	int (*run)(void);
} ReproCase;

static __attribute__((unused)) int repro_main(int argc, char **argv, const ReproCase *cases, unsigned count)
{
	unsigned i;

	for (i = 0U; (argc == 2) && (i < count); i++) {
		if (strcmp(argv[1], cases[i].name) == 0) {
			repro_name = cases[i].name;
			(void)setvbuf(stdout, NULL, _IOLBF, 0U);
			return cases[i].run();
		}
	}
	fprintf(stderr, "usage: one of the cases\n");
	return 2;
}
#define REPRO_MAIN(cases) \
	int main(int argc, char **argv) { return repro_main(argc, argv, cases, sizeof(cases) / sizeof((cases)[0])); }

#endif
