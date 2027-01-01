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

static uint64 region[2];

static sint32 get_region(void *context, uint32 index, uint64 *address, uint64 *size)
{
	(void)context;
	*address = region[0];
	*size = region[1];
	return index || region[1] == UINT64_MAX ? -1 : 0;
}

/* A part that cannot be created says so and leaves nothing behind. Here: registers that it does not get or that cannot
 * be reached, no memory, and a target that cannot tell the time. */
static int refuses(void)
{
	static const uint64 wrong[][2] = {{0, UINT64_MAX}, {0, LEAST - 1U}, {0, 0}, {1, part.window}, {2, part.window}};
	World world = {0};
	open_world(&world, configs[0], NULL);
	AthrillDeviceNodeOps ops = *world.node.ops;
	ops.get_reg = get_region;
	AthrillDeviceNode node = world.node;
	node.ops = &ops;
	const AthrillDeviceCreateArgs create = {&world.target, &world, &node};
	void *instance = NULL;
	int failed = 0;
	for (size_t i = 0; i < COUNT(wrong); i++) {
		region[0] = wrong[i][0];
		region[1] = wrong[i][1];
		if (!part.model->create(&create, &instance)) {
			fprintf(stderr, "region %zu is accepted\n", i);
			part.model->destroy(instance);
			failed = 1;
		}
	}
	region[0] = 4;
	region[1] = LEAST;
	no_memory = TRUE;
	if (!part.model->create(&create, &instance)) {
		fprintf(stderr, "created without memory\n");
		return 1;
	}
	no_memory = FALSE;
	AthrillDeviceTargetOps poor = world.target;
	poor.time_now = NULL;
	const AthrillDeviceCreateArgs without_time = {&poor, &world, &node};
	if (!part.model->create(&without_time, &instance)) {
		fprintf(stderr, "created without a clock\n");
		part.model->destroy(instance);
		failed = 1;
	}
	if (part.model->create(&create, &instance)) {
		fprintf(stderr, "a region that is just enough is refused\n");
		return 1;
	}
	part.model->destroy(instance);
	close_world(&world);
	return failed;
}

int main(void)
{
	World world = {0};
	size_t op = 0, out = 0;
	int failed = refuses();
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
	if (part_holds) {
		fprintf(stderr, "%zu blocks of memory or files are not given back\n", part_holds);
		failed = 1;
	}
	return failed;
}
