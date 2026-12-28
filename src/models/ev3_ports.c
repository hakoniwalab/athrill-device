/* SPDX-License-Identifier: MIT
 * EV3 kit §§3.1, 4.1, 4.4, 11. Port wiring and ADC order in ev3-board.md.
 */
#include "ev3_ports.h"
#include "athrill_clock_rate.h"

#include <errno.h>
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { PORTS = 4, NO_MOTOR = 0, LARGE, MEDIUM };

typedef struct {
	uint64 clock;
	AthrillDeviceEv3Sample sample;
} Event;

typedef struct {
	Event *events;
	size_t count;
} Script;

typedef struct {
	SensorKind kind;
	AthrillDeviceGpioLine pin2, pin5, pin6;
} Port;

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	Ev3Source source;
	Port ports[PORTS];
	unsigned motor[PORTS];
	AthrillDeviceGpioLine direction[PORTS], battery_enable;
	uint32 battery_mv;
	uint64 hz;
} Board;

static const char *setting(const AthrillDeviceCreateArgs *args, const char *key, const char *fallback)
{
	const char *text;
	if (args->target_ops->host_value && args->target_ops->host_value(args->target, key, &text) == 0) {
		return text;
	}
	return fallback;
}

static int choice(const char *value, const char *const names[], unsigned count)
{
	for (unsigned i = 0; i < count; i++) {
		if (!strcmp(value, names[i])) {
			return (int)i;
		}
	}
	return -1;
}

sint32 ev3_sensor_kind(const AthrillDeviceCreateArgs *args, unsigned port, SensorKind *kind)
{
	static const char *const names[] = { "none", "touch_1", "touch_2", "colour", "gyro", "ultrasonic" };
	char key[32];
	snprintf(key, sizeof(key), "DEVICE_CONFIG_EV3_SENSOR_%u", port);
	int value = choice(setting(args, key, "none"), names, 6);
	if (value < 0) {
		fprintf(stderr, "%s: invalid %s\n", args->node->path, key);
		return -1;
	}
	*kind = (SensorKind)value;
	return 0;
}

sint32 ev3_source(const AthrillDeviceConnectArgs *args, Ev3Source *source)
{
	const AthrillDeviceResourceOps *resources = args->resources;
	if (resources->abi_minor < 35 || resources->struct_size < sizeof(*resources) ||
	    !resources->get_ev3_input ||
	    resources->get_ev3_input(args->context, "value-source", &source->ops, &source->instance) != 0 ||
	    source->ops->abi_minor < 35 || source->ops->struct_size < offsetof(AthrillDeviceEv3InputOps, next_change) ||
	    !source->ops->sample_at) {
		return -1;
	}
	return 0;
}

static sint32 update(AthrillDeviceEv3Sample *sample, const char *name, size_t length, double value)
{
	static const char *const names[] = {
		"touch_1", "touch_2", "reflected", "ambient", "red", "green", "blue", "distance_mm", "angle", "rate"
	};
	double *fields[] = { &sample->reflected, &sample->ambient, &sample->red, &sample->green,
		&sample->blue, &sample->distance, &sample->angle, &sample->rate };
	for (unsigned i = 0; i < 10; i++) {
		if (strlen(names[i]) != length || strncmp(name, names[i], length)) {
			continue;
		}
		if (i < 2) {
			if (value != 0 && value != 1) {
				return -1;
			}
			sample->touch[i] = value != 0;
			return 0;
		}
		if ((i < 4 && (value < 0 || value > 100)) ||
		    (i >= 4 && i < 7 && (value < 0 || value > 1)) ||
		    (i == 7 && value < 0) || (i != 7 && !isfinite(value))) {
			return -1;
		}
		*fields[i - 2] = i == 7 ? value / 1000 : value;
		return 0;
	}
	return -1;
}

static sint32 parse(Script *script, const char *text, AthrillClockRate rate)
{
	size_t count = 1;
	if (text) {
		count++;
		for (const char *p = text; *p; p++) {
			count += *p == ',';
		}
	}
	script->events = calloc(count, sizeof(Event));
	if (!script->events || !rate.hz) {
		return -1;
	}
	script->events[0].sample.distance = INFINITY;
	script->count = 1;
	uint64 previous = 0;
	while (text) {
		char *end;
		errno = 0;
		uint64 ms = strtoull(text, &end, 10);
		if (*text < '0' || *text > '9' || errno || *end != ':' || ms < previous ||
		    ms / 1000 >= UINT64_MAX / rate.hz) {
			return -1;
		}
		previous = ms;
		const char *name = end + 1;
		const char *separator = strchr(name, ':');
		if (!separator || !separator[1] || separator[1] == ' ') {
			return -1;
		}
		double value = strtod(separator + 1, &end);
		Event *event = &script->events[script->count++];
		*event = event[-1];
		event->clock = athrill_clock_at_units_up(rate, ms, ATHRILL_MSEC_PER_SECOND);
		if (errno || isnan(value) || (*end && *end != ',') ||
		    update(&event->sample, name, (size_t)(separator - name), value) != 0) {
			return -1;
		}
		text = *end ? end + 1 : NULL;
	}
	return 0;
}

/* A source can be read out of order when a device catches up after a skip. */
static size_t at(const Script *script, uint64 clock)
{
	size_t low = 0, high = script->count;
	while (high - low > 1) {
		size_t middle = low + (high - low) / 2;
		if (script->events[middle].clock <= clock) {
			low = middle;
		} else {
			high = middle;
		}
	}
	return low;
}

static sint32 sample_at(void *instance, uint64 clock, AthrillDeviceEv3Sample *sample)
{
	const Script *script = instance;
	*sample = script->events[at(script, clock)].sample;
	return 0;
}

static uint64 next_change(void *instance, uint64 clock)
{
	const Script *script = instance;
	size_t next = at(script, clock) + 1;
	return next < script->count ? script->events[next].clock : ATHRILL_DEVICE_NO_EVENT;
}

static const AthrillDeviceEv3InputOps input_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(input_ops), sample_at, next_change, NULL
};

static void destroy_script(void *instance)
{
	Script *script = instance;
	free(script->events);
	free(script);
}

static sint32 create_script(const AthrillDeviceCreateArgs *args, void **instance)
{
	Script *script = calloc(1, sizeof(*script));
	if (!script) {
		return -1;
	}
	const char *text = setting(args, "DEVICE_CONFIG_EV3_INPUT_EVENTS", NULL);
	if (!args->target_ops->time_frequency_hz ||
	    parse(script, text, (AthrillClockRate){ args->target_ops->time_frequency_hz(args->target) }) != 0) {
		fprintf(stderr, "%s: invalid DEVICE_CONFIG_EV3_INPUT_EVENTS\n", args->node->path);
		destroy_script(script);
		return -1;
	}
	*instance = script;
	return 0;
}

static sint32 connect_script(void *instance, const AthrillDeviceConnectArgs *args)
{
	const AthrillDeviceResourceOps *resources = args->resources;
	if (resources->abi_minor < 35 || resources->struct_size < sizeof(*resources) || !resources->ev3_input_provide) {
		return -1;
	}
	return resources->ev3_input_provide(args->context, &input_ops, instance);
}

const AthrillDeviceModelOps athrill_device_ev3_input_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "ev3-input", .model_version = "1", .create = create_script, .destroy = destroy_script,
	.connect = connect_script
};

static sint32 configure(Board *board, const AthrillDeviceCreateArgs *args)
{
	static const char *const names[] = { "none", "large", "medium" };
	for (unsigned i = 0; i < PORTS; i++) {
		if (ev3_sensor_kind(args, i + 1, &board->ports[i].kind) != 0) {
			return -1;
		}
		char key[32];
		snprintf(key, sizeof(key), "DEVICE_CONFIG_EV3_MOTOR_%c", 'A' + i);
		int motor = choice(setting(args, key, "none"), names, 3);
		if (motor < 0) {
			return -1;
		}
		board->motor[i] = (unsigned)motor;
	}
	const char *text = setting(args, "DEVICE_CONFIG_EV3_BATTERY_MV", "8000");
	char *end;
	errno = 0;
	unsigned long mv = strtoul(text, &end, 10);
	if (*text < '0' || *text > '9' || *end || errno || mv > UINT32_MAX / 500) {
		return -1;
	}
	board->battery_mv = (uint32)mv;
	return 0;
}

static sint32 create_board(const AthrillDeviceCreateArgs *args, void **instance)
{
	if (!args->target_ops->time_now || !args->target_ops->time_frequency_hz) {
		return -1;
	}
	Board *board = calloc(1, sizeof(*board));
	if (!board) {
		return -1;
	}
	board->target_ops = args->target_ops;
	board->target = args->target;
	board->hz = board->target_ops->time_frequency_hz(board->target);
	if (!board->hz || configure(board, args) != 0) {
		free(board);
		return -1;
	}
	*instance = board;
	return 0;
}

static std_bool touch(const Port *port)
{
	return port->kind == TOUCH_1 || port->kind == TOUCH_2;
}

static sint32 pin_voltage(Board *board, unsigned channel, uint32 *voltage)
{
	const Port *port = &board->ports[(channel - 5) / 2];
	if (!(channel & 1)) {
		*voltage = port->kind == OPEN_PORT ? 5000000 : touch(port) ? 417000 : 0;
	} else if (touch(port)) {
		AthrillDeviceEv3Sample sample;
		uint64 now = board->target_ops->time_now(board->target);
		if (board->source.ops->sample_at(board->source.instance, now, &sample) != 0) {
			return -1;
		}
		*voltage = sample.touch[port->kind - TOUCH_1] ? 4950000 : 0;
	} else if (port->kind != OPEN_PORT) {
		std_bool high;
		if (board->resources->gpio_read(board->context, port->pin6, &high) != 0) {
			return -1;
		}
		*voltage = high ? 3300000 : 0;
	}
	return 0;
}

static sint32 analog_input(void *instance, uint32 channel, uint32 *voltage)
{
	Board *board = instance;
	*voltage = 0;
	if (channel >= 16) {
		return -1;
	}
	if (channel >= 5 && channel <= 12) {
		return pin_voltage(board, channel, voltage);
	}
	if (channel == 4) {
		std_bool enabled;
		if (board->resources->gpio_read(board->context, board->battery_enable, &enabled) != 0) {
			return -1;
		}
		const Ev3Source *source = &board->source;
		uint32 mv = board->battery_mv;
		if (source->ops->struct_size >= sizeof(*source->ops) && source->ops->battery_mv) {
			mv = source->ops->battery_mv(source->instance);
		}
		if (enabled && mv > 100) {
			*voltage = mv * 500 - 50000;
		}
	} else if (channel == 0 || channel == 1 || channel == 13 || channel == 14) {
		unsigned motor = channel < 2 ? 1 - channel : channel - 11;
		std_bool inverted;
		if (board->resources->gpio_read(board->context, board->direction[motor], &inverted) != 0) {
			return -1;
		}
		if (board->motor[motor] == LARGE) {
			*voltage = inverted ? 1600000 : 2000000;
		} else if (board->motor[motor] == MEDIUM) {
			*voltage = inverted ? 250000 : 450000;
		}
	}
	return 0;
}

static const AthrillDeviceAnalogInputOps analog_ops = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(analog_ops), analog_input
};

static sint32 connect_board(void *instance, const AthrillDeviceConnectArgs *args)
{
	Board *board = instance;
	const AthrillDeviceResourceOps *r = args->resources;
	void *context = args->context;
	board->resources = r;
	board->context = context;
	if (!r->get_gpio || !r->gpio_read || !r->gpio_drive || !r->analog_input_provide ||
	    ev3_source(args, &board->source) != 0 ||
	    r->get_gpio(context, "battery-enable-gpios", 0, &board->battery_enable) != 0) {
		return -1;
	}
	for (unsigned i = 0; i < PORTS; i++) {
		Port *port = &board->ports[i];
		if (r->get_gpio(context, "pin2-gpios", i, &port->pin2) != 0 ||
		    r->get_gpio(context, "pin5-gpios", i, &port->pin5) != 0 ||
		    r->get_gpio(context, "pin6-gpios", i, &port->pin6) != 0 ||
		    r->get_gpio(context, "motor-direction-gpios", i, &board->direction[i]) != 0) {
			return -1;
		}
	}
	return r->analog_input_provide(context, &analog_ops, board);
}

static sint32 reset_board(void *instance)
{
	Board *board = instance;
	for (unsigned i = 0; i < PORTS; i++) {
		Port *port = &board->ports[i];
		if (board->resources->gpio_drive(board->context, port->pin2, TRUE) != 0 ||
		    board->resources->gpio_drive(board->context, port->pin5, !touch(port)) != 0 ||
		    (port->kind < COLOUR && board->resources->gpio_drive(board->context, port->pin6, FALSE) != 0)) {
			return -1;
		}
	}
	return 0;
}

static sint32 tick_board(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Board *board = instance;
	const Ev3Source *source = &board->source;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	AthrillDeviceEv3Sample sample;
	for (unsigned i = 0; i < PORTS; i++) {
		const Port *port = &board->ports[i];
		if (touch(port)) {
			if (result->contract == ATHRILL_DEVICE_TICK_NONE &&
			    source->ops->sample_at(source->instance, now, &sample) != 0) {
				return -1;
			}
			if (board->resources->gpio_drive(board->context, port->pin6, sample.touch[port->kind - TOUCH_1]) != 0) {
				return -1;
			}
			result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
		}
	}
	if (result->contract == ATHRILL_DEVICE_TICK_DEADLINE) {
		if (source->ops->struct_size >= offsetof(AthrillDeviceEv3InputOps, battery_mv) &&
		    source->ops->next_change) {
			uint64 next = source->ops->next_change(source->instance, now);
			if (next != ATHRILL_DEVICE_NO_EVENT) {
				result->next_event_interval = next - now;
			}
		} else {
			result->next_event_interval = athrill_clocks_of_counts_up((AthrillClockRate){ board->hz }, 1, 1000);
		}
	}
	return 0;
}

const AthrillDeviceModelOps athrill_device_ev3_ports_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "ev3-ports", .model_version = "1", .create = create_board, .destroy = free,
	.connect = connect_board, .reset = reset_board, .tick = tick_board
};
