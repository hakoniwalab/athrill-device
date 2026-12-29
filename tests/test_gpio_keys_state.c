/* SPDX-License-Identifier: MIT */
#include "state_check.h"
#include "test_check.h"

/* Check the two sources separately, even while they drive the same level. */
#include "gpio_keys.c"

typedef struct {
	const char *label;
	uint32 code, flags, pin;
} Key;

static Key left = {"left", 105, 0, 102}, back = {"back", 1, 1, 106};

typedef struct {
	void *keys;
	AthrillDeviceNode node;
	const AthrillDeviceInputOps *input;
	std_bool checking, restoring;
	uint64 clock;
	unsigned calls, pins[8];
	std_bool levels[8];
} Target;

static Target *target(void *context)
{
	Target *t = context;
	TEST_CHECK(!t->checking);
	return t;
}

static std_bool restoring(void *context)
{
	return target(context)->restoring;
}

/* Saving reads the clock. */
static uint64 now(void *context)
{
	return ((Target *)context)->clock;
}

static uint64 frequency(void *context)
{
	(void)target(context);
	return 1000000;
}

static sint32 host(void *context, const char *name, const char **text)
{
	(void)target(context);
	TEST_CHECK(!strcmp(name, "DEVICE_CONFIG_BUTTON_EVENTS"));
	*text = "1:left:down,2:back:down,3:left:up,3:back:up,5:left:down,7:left:up";
	return 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	*data = context;
	*size = !strcmp(name, "gpios") ? 12 : 4;
	return strcmp(name, "zephyr,code") ? 0 : -1;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	Key *k = context;
	if (!strcmp(name, "linux,code") && !index) {
		*value = k->code;
	} else {
		TEST_CHECK(!strcmp(name, "gpios") && index == 2);
		*value = k->flags;
	}
	return 0;
}

static sint32 get_string(void *context, const char *name, uint32 index, const char **value)
{
	TEST_CHECK(!strcmp(name, "label") && !index);
	*value = ((Key *)context)->label;
	return 0;
}

const AthrillDeviceNode *athrill_device_next_child(const AthrillDeviceNode *parent, uint32 *cursor)
{
	static const AthrillDeviceNodeOps ops = {
		.get_property = property, .get_u32 = get_u32, .get_string = get_string
	};
	static const AthrillDeviceNode nodes[] = {
		{.path = "/left", .ops = &ops, .context = &left},
		{.path = "/back", .ops = &ops, .context = &back}
	};
	(void)target(parent->context);
	return *cursor < 2 ? &nodes[(*cursor)++] : NULL;
}

static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	TEST_CHECK(!strcmp(name, "gpios") && !index);
	line->value = ((Key *)context)->pin;
	return 0;
}

static sint32 gpio_drive(void *context, AthrillDeviceGpioLine line, std_bool level)
{
	Target *t = target(context);
	TEST_CHECK(!t->restoring && t->calls < 8);
	t->pins[t->calls] = line.value;
	t->levels[t->calls++] = level;
	return 0;
}

/* Asked for by loaded */
static void request_tick(void *context)
{
	(void)context;
}

static sint32 provide(void *context, const AthrillDeviceInputOps *ops, void *instance)
{
	Target *t = target(context);
	TEST_CHECK(instance == t->keys);
	t->input = ops;
	return 0;
}

static const AthrillDeviceModelOps *model = &athrill_device_gpio_keys_model;

static void start(Target *t, std_bool restore)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops),
		.time_now = now, .time_frequency_hz = frequency, .host_value = host, .restoring = restoring
	};
	static const AthrillDeviceResourceOps resources = {
		.get_gpio = get_gpio, .gpio_drive = gpio_drive, .input_provide = provide,
		.request_tick = request_tick
	};
	t->node = (AthrillDeviceNode){ .path = "/keys", .context = t };
	AthrillDeviceCreateArgs create = { &ops, t, &t->node };
	AthrillDeviceConnectArgs connect = { &resources, t };
	t->restoring = restore;
	TEST_CHECK(!model->create(&create, &t->keys));
	TEST_CHECK(!model->connect(t->keys, &connect));
	TEST_CHECK(!model->reset(t->keys));
	TEST_CHECK(t->calls == (restore ? 0U : 2U));
	t->calls = 0;
}

static const struct {
	uint64 clock;
	uint8 usage;
	std_bool pressed;
} steps[] = {
	{0, 0, 0}, {500, 0x50, TRUE}, {1000, 0, 0}, {1500, 0x50, FALSE},
	{2000, 0, 0}, {2100, 0x29, TRUE}, {2200, 0x50, TRUE}, {3000, 0, 0},
	{3100, 0x29, FALSE}, {4000, 0x50, FALSE}, {5000, 0, 0}, {6000, 0x50, TRUE},
	{7000, 0, 0}, {8000, 0x50, FALSE}, {9000, 0, 0}
};

static uint64 step(Target *t, size_t i)
{
	t->clock = steps[i].clock;
	t->calls = 0;
	if (steps[i].usage) {
		t->input->key(t->keys, steps[i].usage, steps[i].pressed);
		return 0;
	}
	AthrillDeviceTickResult tick = {0};
	TEST_CHECK(!model->tick(t->keys, t->clock, &tick));
	TEST_CHECK(tick.can_skip);
	TEST_CHECK(tick.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	if (t->clock == 3000) {
		TEST_CHECK(t->calls == 2 && t->pins[0] == 102 && t->pins[1] == 106);
		TEST_CHECK(t->levels[0] && !t->levels[1]);
	}
	return tick.next_event_interval;
}

static void compare(const Target *a, const Target *b)
{
	const GpioKeys *x = a->keys, *y = b->keys;
	TEST_CHECK(x->next == y->next && x->count == y->count);
	for (uint32 i = 0; i < x->count; i++) {
		TEST_CHECK(x->buttons[i].viewer == y->buttons[i].viewer);
		TEST_CHECK(x->buttons[i].scripted == y->buttons[i].scripted);
	}
	TEST_CHECK(a->calls == b->calls);
	for (unsigned i = 0; i < a->calls; i++) {
		TEST_CHECK(a->pins[i] == b->pins[i] && a->levels[i] == b->levels[i]);
	}
}

int main(void)
{
	size_t count = sizeof(steps) / sizeof(steps[0]);
	for (size_t cut = 0; cut <= count; cut++) {
		Target a = {0}, b = {0};
		start(&a, FALSE);
		for (size_t i = 0; i < cut; i++) {
			(void)step(&a, i);
		}
		start(&b, TRUE);
		b.clock = a.clock;
		a.checking = b.checking = TRUE;
		state_check(model->state, a.keys, b.keys);
		a.checking = b.checking = b.restoring = FALSE;
		a.calls = 0;
		compare(&a, &b);
		for (size_t i = cut; i < count; i++) {
			uint64 result = step(&a, i);
			TEST_CHECK(step(&b, i) == result);
			compare(&a, &b);
		}
		model->destroy(a.keys);
		model->destroy(b.keys);
	}
	return 0;
}
