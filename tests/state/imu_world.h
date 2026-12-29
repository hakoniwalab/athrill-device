/* The world around an IMU on SPI, for tests/state. Before it a test has model and parameters[] with hz, ideal, turned and simple.
 * SPDX-License-Identifier: MIT
 */
#ifndef IMU_WORLD_H
#define IMU_WORLD_H

#include <stdlib.h>

enum { TICK, SELECT, BYTE, RESET, AIR, KEEP, WAIT };
enum { KNOWN_CLOCKS = 200000 };	/* The source knows so much of the past, if a script says nothing else */

#ifndef MODEL
#define MODEL(config) ((void)(config), model)
#endif
#ifndef COMPATIBLE
#define COMPATIBLE(config) NULL
#endif

/* The model and what is around it. */
typedef struct {
	void *chip;
	AthrillDeviceNode node;
	unsigned config;
	uint64 clock;
	Air air;
} World;

static World *world_of(void *context)
{
	World *w = context;
	part_touch();
	w->air.now = w->clock;
	return w;
}

static uint64 frequency(void *context) { return parameters[((World *)context)->config].hz; }
static uint64 time_now(void *context) { return ((World *)context)->clock; }
static sint32 sample(void *context, AthrillDeviceSensorSample *value) { return air_latest(&world_of(context)->air, value); }

static sint32 sample_at(void *context, uint64 time, AthrillDeviceSensorSample *value)
{
	return air_history(&world_of(context)->air, time, value);
}

static sint32 get_source(void *context, const char *name, AthrillDeviceValueSource *source)
{
	static const AthrillDeviceValueProviderOps ops = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops),
		.sensor_sample = sample, .sensor_sample_at = sample_at
	};
	static const AthrillDeviceValueProviderOps old = {.sensor_sample = sample};
	(void)name;
	*source = (AthrillDeviceValueSource){parameters[((World *)context)->config].simple ? &old : &ops, context};
	return 0;
}

static sint32 sample_period(void *context, uint32 kind, uint64 ns)
{
	(void)world_of(context);
	told_period(kind, ns);
	return 0;
}

static sint32 get_sample_period(void *context, const char *name, const AthrillDeviceSamplePeriodOps **ops, void **instance)
{
	static const AthrillDeviceSamplePeriodOps periods = {.struct_size = sizeof(periods), .sample_period = sample_period};
	(void)name;
	*ops = &periods;
	*instance = context;
	return parameters[((World *)context)->config].simple ? -1 : 0;
}

static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)context;
	*line = (AthrillDeviceGpioLine){7};
	return strcmp(name, "int-gpios") == 0 && index == 0U ? 0 : -1;
}

static sint32 gpio_drive(void *context, AthrillDeviceGpioLine line, std_bool level)
{
	(void)world_of(context);
	part_output('p', line.value == 7U && level);
	return 0;
}

static void request_tick(void *context)
{
	(void)context;
	part_wake();
	part_output('t', 0);
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	static const uint32 source = 1;
	unsigned config = ((World *)context)->config;
	*data = &source;
	*size = sizeof(source);
	return strcmp(name, "value-source") == 0 || (parameters[config].ideal && strcmp(name, "athrill,ideal-filters") == 0) ||
		(parameters[config].turned && strcmp(name, "axis-align-x") == 0) ? 0 : -1;
}

static sint32 get_string(void *context, const char *name, uint32 index, const char **value)
{
	(void)index;
	*value = "yaw-90";
	return parameters[((World *)context)->config].turned && strcmp(name, "athrill,mount-rotation") == 0 ? 0 : -1;
}

static void *open_world(unsigned config, std_bool restoring)
{
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_property = get_property, .get_string = get_string
	};
	static const AthrillDeviceTargetOps target = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target), .time_frequency_hz = frequency, .time_now = time_now
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_value_source = get_source, .get_sample_period = get_sample_period,
		.get_gpio = get_gpio, .gpio_drive = gpio_drive, .request_tick = request_tick
	};
	World *w = calloc(1, sizeof(*w));
	(void)restoring;
	if (w == NULL) {
		part_fail("no memory");
	}
	w->config = config;
	w->air = (Air){.keep = KNOWN_CLOCKS, .simple = parameters[config].simple};
	w->node = (AthrillDeviceNode){.path = "/imu", .ops = &node, .context = w, .matched_compatible = COMPATIBLE(config)};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (MODEL(config)->create(&create, &w->chip) != 0 || MODEL(config)->connect(w->chip, &connect) != 0 || MODEL(config)->reset(w->chip) != 0) {
		part_fail("cannot create the chip");
	}
	return w;
}

static void close_world(void *world)
{
	MODEL(((World *)world)->config)->destroy(((World *)world)->chip);
	free(world);
}

static void *instance(void *world) { return ((World *)world)->chip; }
static void carry(void *from, void *to) { ((World *)to)->air = ((World *)from)->air; }

static void outside(Air *a, const PartEvent *e)
{
	if (e->op == AIR) {
		a->kind = (unsigned)e->a;
		a->at = e->b;
	} else if (e->op == KEEP) {
		a->keep = e->a;
	}
}

static uint64 call(void *world, const PartEvent *e, uint64 clock)
{
	World *w = world;
	AthrillDeviceTickResult result = {.contract = ATHRILL_DEVICE_TICK_NONE};
	w->clock = w->air.now = clock;
	switch (e->op) {
	case TICK:
		if (MODEL(w->config)->tick(w->chip, clock, &result) != 0) {
			part_fail("the tick fails");
		}
		part_output('d', result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
		part_output('i', result.next_event_interval);
		return 0;
	case SELECT:
		MODEL(w->config)->spi->set_chip_select(w->chip, (std_bool)e->a);
		return 0;
	case BYTE:
		return MODEL(w->config)->spi->exchange_byte(w->chip, (uint8)e->a);
	case RESET:
		return (uint64)(int64_t)MODEL(w->config)->reset(w->chip);
	default:
		outside(&w->air, e);
		return 0;
	}
}

/* The axes of a chip that the board turns by 90 degrees, or not */
static inline void turn(unsigned config, const float32 *from, float32 *to)
{
	std_bool turned = parameters[config].turned;
	to[0] = from[turned ? 1 : 0];
	to[1] = turned ? from[0] : -from[1];
	to[2] = -from[2];
}

/* Steps of a script */
#define PAUSE(clocks) {clocks, {WAIT, 0, 0}, 0, ""}
#define S(kind, at) {0, {AIR, kind, at}, 0, ""}
#define K(clocks) {0, {KEEP, clocks, 0}, 0, ""}
#define R(address) {0, {SELECT, 1, 0}, 0, ""}, {0, {BYTE, 0x80 | (address), 0}, 0, ""}
#define V(value) {0, {BYTE, 0, 0}, value, NULL}
#define W(address, value) {0, {SELECT, 1, 0}, 0, ""}, {0, {BYTE, address, 0}, 0, ""}, {0, {BYTE, value, 0}, 0, NULL}
#define T(wait, outputs) {wait, {TICK, 0, 0}, 0, outputs}

static inline uint64 saved_of(const PartX *saved, const char *member, unsigned index)
{
	char name[48];
	(void)snprintf(name, sizeof(name), "%s[%u]", member, index);
	return part_value(saved, name);
}

#endif
