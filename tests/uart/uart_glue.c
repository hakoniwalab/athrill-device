/* SPDX-License-Identifier: MIT */
#include "uart_world.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

typedef struct {
	unsigned name;
	uint64 value;
} Expected;

typedef struct {
	Event event;
	size_t count;
} Operation;

typedef struct {
	unsigned config;
	size_t count;
} Sequence;

#include GLUE

/* Only what the caller or another device sees. */
static const char *const names[] = {
	"read", "status", "level", "console write", "byte", "chip byte", "speed", "received",
	"typed", "rts", "rx", "tx", "bus state", "submit", "length", "baud", "format", "break",
	"size", "data", "interval", "irq", "skip", "contract", "request_tick", "end_batch"
};

static size_t observable(const char *name)
{
	for (size_t i = 0; i < COUNT(names); i++) {
		if (!strcmp(names[i], name)) {
			return i;
		}
	}
	return COUNT(names);
}

static int compare(const World *w, size_t sequence, size_t operation, const Expected *want, size_t count)
{
	size_t j = 0;
	for (size_t i = 0; i < w->count; i++) {
		Output got = w->output[i];
		size_t name = observable(got.name);
		if (name == COUNT(names)) {
			continue;
		}
		if (j == count || want[j].name != name || want[j].value != got.value) {
			fprintf(stderr, "sequence %zu operation %zu expected %s %" PRIu64 ", actual %s %" PRIu64 "\n",
				sequence, operation, j == count ? "end" : names[want[j].name],
				j == count ? 0 : (uint64_t)want[j].value, got.name, (uint64_t)got.value);
			return 1;
		}
		j++;
	}
	if (j < count) {
		fprintf(stderr, "sequence %zu operation %zu expected %s %" PRIu64 ", actual end\n",
			sequence, operation, names[want[j].name], (uint64_t)want[j].value);
		return 1;
	}
	return 0;
}

int main(void)
{
	World world = {0};
	size_t op = 0, out = 0;
	int failed = 0;
	for (size_t i = 0; i < COUNT(sequences); i++) {
		Sequence s = sequences[i];
		open_world(&world, configs[s.config], NULL);
		for (size_t j = 0; j < s.count; j++) {
			Operation current = operations[op++];
			step(&world, current.event);
			failed |= compare(&world, i + 1, j + 1, expected + out, current.count);
			out += current.count;
		}
		close_world(&world);
	}
	return failed;
}
