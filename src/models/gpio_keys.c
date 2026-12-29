/* GPIO buttons with Linux key codes. SPDX-License-Identifier: MIT */
#include "models.h"
#include "athrill_clock_rate.h"
#include "input_list.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define EVENTS_SETTING "DEVICE_CONFIG_BUTTON_EVENTS"

typedef struct {
	const char *label;
	AthrillDeviceGpioLine line;
	uint8 usage;
	std_bool active_low, viewer, scripted;
} Button;

typedef struct {
	uint64 clock;
	Button *button;
	std_bool down;
} ButtonEvent;

typedef struct {
	const AthrillDeviceNode *node;
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	Button *buttons;
	uint32 count;
	ButtonEvent *events;
	uint64 next;
	size_t event_count;
	const char *text;	/* events as they were given, or NULL */
	AthrillClockRate rate;
} GpioKeys;

/* The screen queue has already translated the viewer's key to HID page 7. */
static uint8 key_usage(uint32 code)
{
	switch (code) {
	case 1:
		return 0x29;	/* Escape */
	case 28:
		return 0x28;	/* Enter */
	case 103:
		return 0x52;	/* Up */
	case 105:
		return 0x50;	/* Left */
	case 106:
		return 0x4f;	/* Right */
	case 108:
		return 0x51;	/* Down */
	default:
		return 0;
	}
}

static Button *find_button(GpioKeys *keys, const char *label, size_t length)
{
	for (uint32 i = 0; i < keys->count; i++) {
		Button *button = &keys->buttons[i];
		if (strlen(button->label) == length && !memcmp(button->label, label, length)) {
			return button;
		}
	}
	return NULL;
}

static sint32 add_button(GpioKeys *keys, const AthrillDeviceNode *child)
{
	const AthrillDeviceNodeOps *ops = child->ops;
	void *context = child->context;
	uint32 code, flags;
	const char *label;
	const void *data;
	uint32 size;

	/* Zephyr boards describe their own buttons with zephyr,code. */
	if (ops->get_property(context, "zephyr,code", &data, &size) == 0) {
		return 0;
	}
	if (ops->get_property(context, "linux,code", &data, &size) != 0) {
		return -1;
	}
	if (size != sizeof(uint32) || ops->get_u32(context, "linux,code", 0, &code) != 0 ||
	    ops->get_string(context, "label", 0, &label) != 0 || strpbrk(label, ":,") ||
	    find_button(keys, label, strlen(label)) ||
	    ops->get_u32(context, "gpios", 2, &flags) != 0 ||
	    ops->get_property(context, "gpios", &data, &size) != 0 || size != 3 * sizeof(uint32)) {
		return -1;
	}
	Button *button = &keys->buttons[keys->count++];
	button->label = label;
	button->usage = key_usage(code);
	button->active_low = (flags & 1U) != 0;
	return keys->resources->get_gpio(context, "gpios", 0, &button->line);
}

static const char *parse_event(GpioKeys *keys, const char *text, AthrillClockRate rate, uint64 *previous)
{
	char *end;
	errno = 0;
	uint64 ms = strtoull(text, &end, 10);
	if (*text < '0' || *text > '9' || errno || *end != ':' || ms < *previous ||
	    ms / ATHRILL_MSEC_PER_SECOND >= UINT64_MAX / rate.hz) {
		return NULL;
	}
	*previous = ms;
	const char *label = end + 1;
	const char *separator = strchr(label, ':');
	if (!separator) {
		return NULL;
	}
	ButtonEvent *event = &keys->events[keys->event_count++];
	event->button = find_button(keys, label, separator - label);
	if (!event->button) {
		return NULL;
	}
	event->clock = athrill_clock_at_units_up(rate, ms, ATHRILL_MSEC_PER_SECOND);
	text = separator + 1;
	if (!strncmp(text, "down", 4)) {
		event->down = TRUE;
		return text + 4;
	}
	if (!strncmp(text, "up", 2)) {
		event->down = FALSE;
		return text + 2;
	}
	return NULL;
}

static sint32 parse_events(GpioKeys *keys)
{
	const char *text = keys->text;
	AthrillClockRate rate = keys->rate;
	if (!text || !rate.hz || rate.hz > UINT64_MAX / ATHRILL_MSEC_PER_SECOND) {
		return -1;
	}
	size_t count = 1;
	for (const char *p = text; *p; p++) {
		if (*p == ',') {
			count++;
		}
	}
	keys->events = calloc(count, sizeof(*keys->events));
	if (!keys->events) {
		return -1;
	}
	uint64 previous = 0;
	for (;;) {
		text = parse_event(keys, text, rate, &previous);
		if (!text || (*text && *text != ',')) {
			return -1;
		}
		if (!*text) {
			return 0;
		}
		text++;
	}
}

static void destroy(void *instance)
{
	GpioKeys *keys = instance;
	free(keys->buttons);
	free(keys->events);
	free(keys);
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	GpioKeys *keys = calloc(1, sizeof(*keys));
	if (!keys) {
		return -1;
	}
	keys->node = args->node;
	keys->target_ops = args->target_ops;
	keys->target = args->target;
	*instance = keys;
	return 0;
}

static sint32 drive(GpioKeys *keys, const Button *button)
{
	std_bool pressed = button->viewer || button->scripted;
	return keys->resources->gpio_drive(keys->context, button->line, pressed != button->active_low);
}

static void key(void *instance, uint8 usage, std_bool pressed)
{
	GpioKeys *keys = instance;
	for (uint32 i = 0; i < keys->count; i++) {
		Button *button = &keys->buttons[i];
		if (usage && button->usage == usage) {
			button->viewer = pressed;
			drive(keys, button);
		}
	}
}

static void pointer(void *instance, sint32 x, sint32 y, uint8 buttons, sint32 wheel)
{
	(void)instance;
	(void)x;
	(void)y;
	(void)buttons;
	(void)wheel;
}

static const AthrillDeviceInputOps input = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(input), key, pointer
};

static sint32 connect_model(void *instance, const AthrillDeviceConnectArgs *args)
{
	GpioKeys *keys = instance;
	keys->resources = args->resources;
	keys->context = args->context;
	uint32 cursor = 0;
	uint32 count = 0;
	while (athrill_device_next_child(keys->node, &cursor)) {
		count++;
	}
	keys->buttons = calloc(count, sizeof(*keys->buttons));
	if (count && !keys->buttons) {
		return -1;
	}
	cursor = 0;
	const AthrillDeviceNode *child;
	while ((child = athrill_device_next_child(keys->node, &cursor))) {
		if (add_button(keys, child) != 0) {
			fprintf(stderr, "%s: invalid GPIO button\n", child->path);
			return -1;
		}
	}
	const AthrillDeviceTargetOps *ops = keys->target_ops;
	if (ops->time_frequency_hz) {
		keys->rate.hz = ops->time_frequency_hz(keys->target);
	}
	if (ops->host_value && ops->host_value(keys->target, EVENTS_SETTING, &keys->text) == 0 && parse_events(keys) != 0) {
		fprintf(stderr, "%s: invalid %s\n", keys->node->path, EVENTS_SETTING);
		return -1;
	}
	return args->resources->input_provide(args->context, &input, keys);
}

static sint32 reset(void *instance)
{
	GpioKeys *keys = instance;
	keys->next = 0;
	const AthrillDeviceTargetOps *ops = keys->target_ops;
	std_bool restoring = ops->abi_minor >= 36U && ops->struct_size >= sizeof(*ops) &&
		ops->restoring && ops->restoring(keys->target);
	for (uint32 i = 0; i < keys->count; i++) {
		Button *button = &keys->buttons[i];
		button->viewer = FALSE;
		button->scripted = FALSE;
		if (!restoring && drive(keys, button) != 0) {
			return -1;
		}
	}
	return 0;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	GpioKeys *keys = instance;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	while (keys->next < keys->event_count) {
		const ButtonEvent *event = &keys->events[keys->next];
		if (event->clock > now) {
			result->next_event_interval = event->clock - now;
			return 0;
		}
		event->button->scripted = event->down;
		if (drive(keys, event->button) != 0) {
			return -1;
		}
		keys->next++;
	}
	/* Not NONE: that is never called again, and a restore can bring later events. */
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	return 0;
}

static void fields(void *instance, const AthrillStateIo *io)
{
	GpioKeys *keys = instance;
	const AthrillDeviceTargetOps *ops = keys->target_ops;
	uint64 now = keys->rate.hz && ops->time_now ? athrill_clock_to_usec(keys->rate, ops->time_now(keys->target)) : 0;
	input_list_state(io, EVENTS_SETTING, keys->text, now);
	(void)ATHRILL_STATE_U64(io, keys, next);
	for (uint32 i = 0; i < keys->count; i++) {
		Button *button = &keys->buttons[i];
		ATHRILL_STATE_BOOL(io, button, viewer);
		ATHRILL_STATE_BOOL(io, button, scripted);
	}
}

/* The saved time of the next tick is that of the old list. */
static void loaded(void *instance)
{
	GpioKeys *keys = instance;
	keys->resources->request_tick(keys->context);
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "gpio-keys", 2, NULL, fields, loaded, NULL
};

const AthrillDeviceModelOps athrill_device_gpio_keys_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "gpio-keys",
	.model_version = "1",
	.create = create,
	.destroy = destroy,
	.connect = connect_model,
	.reset = reset,
	.tick = tick,
	.state = &state
};
