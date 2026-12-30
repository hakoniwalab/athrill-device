/* ev3-body.md
 * SPDX-License-Identifier: MIT
 */
#include "part_check.h"
#include "athrill_physics.h"
#include "hako_sensor_device_link_robot_runtime.h"
#include "hako_sensor_physics_module.h"
#include <hakoniwa/robot_runtime/embedded/link.h>
#include <hakoniwa/robot_runtime/embedded/state.h>

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

extern const AthrillDevicePlugin athrill_device_plugin_v1;
const AthrillPhysicsModule *athrill_physics_module(void);

enum { D = 3000, STEP = 200000, MOTORS = 4 };
enum { NORMAL, ONE, THREE, CYCLE, SCRIPT, GYRO, CONFIGS, FOUR, BACK, FIVE, TOO_FAR, FAIL, FAIL_AHEAD, TWO_TOUCH };
enum { TICK, INPUT, DETECT, PWM, BOUNDARY, RESET, SAMPLE, NEXT, PROBE };
enum { RELEASED, LOW, HIGH, UNKNOWN };
enum { N1 = 1 };
#define PI 3.14159265358979323846
#define ERROR UINT64_MAX

typedef AthrillDeviceEv3Sample Sample;
static const unsigned times[] = {0, 1, 1, 4};	/* ms, of the commands */
typedef struct {
	unsigned config, ahead, cycle, keep;
	std_bool motor[MOTORS], colour, range, touch[2], script;
} P;

static P parameters(unsigned config)
{
	P p = { .config = config, .ahead = config == ONE ? 1 : config == THREE || config == FAIL_AHEAD ? 3 : 0,
		.cycle = config == CYCLE ? 3 : 0, .script = config == SCRIPT };
	p.keep = 7 + p.cycle;
	p.motor[0] = TRUE;
	p.motor[2] = p.colour = p.range = config != GYRO;
	p.touch[0] = config != GYRO;
	p.touch[1] = config == TWO_TOUCH;
	p.range = !p.touch[1] && p.range;
	return p;
}

static uint64 bits(double value)
{
	uint64 word;
	memcpy(&word, &value, sizeof(word));
	return word;
}

static void sample_output(const Sample *s)
{
	part_output('t', s->touch[0] + 2 * s->touch[1]);
	part_output('l', lround(s->reflected * 1000));
	part_output('a', lround(s->ambient));
	part_output('r', lround(s->red * 255));
	part_output('g', lround(s->green * 255));
	part_output('b', lround(s->blue * 255));
	part_output('d', isfinite(s->distance) ? lround(s->distance * 100) : 999);
	part_output('y', lround(s->angle * 100));
	part_output('v', lround(s->rate));
}

/* The world supplies these readings to both machines. */
typedef struct {
	uint64 step;
	double angle[MOTORS], speed[MOTORS], arm;
} Plant;

static void travel(Plant *w, unsigned config)
{
	static const double back[] = {0, 0.51, 0.49, 0.51};
	static const double five[] = {0, 2.6, 0.1, 2.6};
	w->step++;
	for (unsigned m = 0; m < MOTORS; m++) {
		w->angle[m] += w->speed[m] * 0.2;
	}
	double degrees;
	switch (config) {
	case FOUR: degrees = 2.1; break;
	case BACK: degrees = back[w->step <= 3 ? w->step : 3]; break;
	case FIVE: degrees = five[w->step <= 3 ? w->step : 3]; break;
	case TOO_FAR: degrees = 1501; break;
	default: return;
	}
	w->angle[0] = degrees * PI / 180;
}

static double range(uint64 step)
{
	static const double values[] = {2.55, 2.56, NAN, INFINITY};
	return step <= 4 ? values[step - 1] : (step % 100) / 100.0;
}

static uint64 reading_time(uint64 step)
{
	return (step + 1) / 2 * 2000;
}

static unsigned red(uint64 step)
{
	return step % 200;
}

/* The Runtime */
struct HakoRobotRuntimeIo {
	const char *name;
	unsigned index, type;
};
struct HakoRobotRuntimeTypedIo {
	const HakoRobotRuntimeIo *port;
};
struct HakoRobotRuntimeLink {
	HakoRobotRuntime *runtime;
};
struct HakoRobotRuntime {
	Plant plant;
	unsigned config;
	HakoRobotRuntimeLink link;
	HakoRobotRuntimeTypedIo bindings[12];
	uint8 pixels[45];
	HakoRobotRuntimeRgbCameraImageV1 cameras[2];
	struct { char kind; uint64 value; } changes[64];
	unsigned count;
};

static const HakoRobotRuntimeIo ports[] = {
	{"left", 0, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1},
	{"right", 2, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1},
	{"arm", 4, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1},
	{"left", 0, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1},
	{"right", 2, HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1},
	{"bumper", 0, HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1},
	{"rear", 1, HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1},
	{"sonar", 0, HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1},
	{"camera", 0, HAKO_ROBOT_RUNTIME_TYPE_RGB_IMAGES_V1},
	{"imu", 0, HAKO_ROBOT_RUNTIME_TYPE_IMU_V1},
	{"chassis", 0, HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1}
};

static HakoRobotRuntime *created;

uint32_t hako_robot_runtime_abi_version(void)
{
	part_touch();
	return HAKO_ROBOT_RUNTIME_EMBEDDED_ABI_VERSION;
}

const char *hako_robot_runtime_last_error(void)
{
	part_touch();
	return "step refused";
}

int32_t hako_robot_runtime_create(const char *path, HakoRobotRuntime **out)
{
	part_touch();
	HakoRobotRuntime *r = calloc(1, sizeof(*r));
	if (!r) {
		return HAKO_ROBOT_RUNTIME_ERROR;
	}
	r->config = (unsigned)strtoul(path, NULL, 10);
	r->link.runtime = r;
	*out = created = r;
	return HAKO_ROBOT_RUNTIME_OK;
}

void hako_robot_runtime_destroy(HakoRobotRuntime *r)
{
	part_touch();
	free(r);
}

int32_t hako_robot_runtime_get_time(const HakoRobotRuntime *r, uint64_t *time, uint64_t *step)
{
	part_touch();
	*time = r->plant.step * STEP;
	*step = STEP;
	return 0;
}

int32_t hako_robot_runtime_find_io(const HakoRobotRuntime *r, HakoRobotRuntimeIoKind kind, const char *name,
	const HakoRobotRuntimeIo **out)
{
	part_touch();
	(void)r;
	for (unsigned i = 0; i < PART_COUNT(ports); i++) {
		const HakoRobotRuntimeIo *port = &ports[i];
		unsigned type = port->type;
		unsigned k = type == HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1 ? HAKO_ROBOT_RUNTIME_IO_BODY_STATE :
			type >= HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1 ? HAKO_ROBOT_RUNTIME_IO_SENSOR : type;
		if (k == kind && !strcmp(port->name, name)) {
			*out = port;
			return 0;
		}
	}
	return HAKO_ROBOT_RUNTIME_NOT_FOUND;
}

int32_t hako_robot_runtime_get_io_info(const HakoRobotRuntime *r, const HakoRobotRuntimeIo *io,
	HakoRobotRuntimeIoInfoV1 *info, size_t size)
{
	part_touch();
	(void)r;
	if (size != sizeof(*info)) {
		return HAKO_ROBOT_RUNTIME_ERROR;
	}
	info->command_type = io->index == 4 ? HAKO_ROBOT_RUNTIME_COMMAND_POSITION : HAKO_ROBOT_RUNTIME_COMMAND_VELOCITY;
	return 0;
}

int32_t hako_robot_runtime_bind_io(HakoRobotRuntime *r, const HakoRobotRuntimeIo *io, HakoRobotRuntimeIoDirection dir,
	HakoRobotRuntimeDataType type, HakoRobotRuntimeDataLayout layout, size_t size, const HakoRobotRuntimeTypedIo **out)
{
	part_touch();
	if (type != io->type || !size || layout != HAKO_ROBOT_RUNTIME_DATA_FIXED ||
		(dir == HAKO_ROBOT_RUNTIME_IO_WRITE) != (type == HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_COMMAND_V1)) {
		return HAKO_ROBOT_RUNTIME_TYPE_MISMATCH;
	}
	HakoRobotRuntimeTypedIo *binding = &r->bindings[io - ports];
	binding->port = io;
	*out = binding;
	return 0;
}

/* The worker records its calls until ask has joined it. */
static void record(HakoRobotRuntime *r, char kind, uint64 value)
{
	if (r->count >= PART_COUNT(r->changes)) {
		abort();
	}
	r->changes[r->count].kind = kind;
	r->changes[r->count++].value = value;
}

int32_t hako_robot_runtime_write_typed(HakoRobotRuntime *r, const HakoRobotRuntimeTypedIo *io,
	const void *data, size_t size)
{
	part_touch();
	const HakoRobotRuntimeActuatorCommandV1 *command = data;
	unsigned m = io->port->index;
	if (size != sizeof(*command)) {
		return HAKO_ROBOT_RUNTIME_ERROR;
	}
	if (m == 4) {
		r->plant.arm = command->value;
		record(r, 'c', (uint64)command->value);
	} else {
		r->plant.speed[m] = command->value;
		record(r, 'A' + m, bits(command->value));
	}
	return 0;
}

int32_t hako_robot_runtime_step(HakoRobotRuntime *r, uint32_t count)
{
	part_touch();
	if (count != 1 || ((r->config == FAIL || r->config == FAIL_AHEAD) && r->plant.step == 1)) {
		return HAKO_ROBOT_RUNTIME_ERROR;
	}
	travel(&r->plant, r->config);
	return 0;
}

static void image(HakoRobotRuntime *r, HakoRobotRuntimeRgbImagesV1 *images)
{
	memset(r->pixels, 255, sizeof(r->pixels));
	for (unsigned i = 0; i < 15; i++) {
		if (i % 5 != 0 && i % 5 != 4) {
			r->pixels[3 * i] = red(r->plant.step);
			r->pixels[3 * i + 1] = 51;
			r->pixels[3 * i + 2] = 153;
		}
	}
	r->cameras[0] = (HakoRobotRuntimeRgbCameraImageV1){5, 3, r->pixels, sizeof(r->pixels)};
	*images = (HakoRobotRuntimeRgbImagesV1){reading_time(r->plant.step), r->cameras, 2};
}

int32_t hako_robot_runtime_read_typed(const HakoRobotRuntime *handle, const HakoRobotRuntimeTypedIo *io,
	void *data, size_t size)
{
	part_touch();
	const Plant *w = &handle->plant;
	unsigned index = io->port->index;
	if (io->port->type == HAKO_ROBOT_RUNTIME_TYPE_ACTUATOR_STATE_V1) {
		*(HakoRobotRuntimeActuatorStateV1 *)data = (HakoRobotRuntimeActuatorStateV1){w->angle[index], w->speed[index]};
		return 0;
	}
	if (!w->step) {
		return HAKO_ROBOT_RUNTIME_NOT_READY;
	}
	(void)size;
	switch (io->port->type) {
	case HAKO_ROBOT_RUNTIME_TYPE_TOUCH_V1:
		*(HakoRobotRuntimeTouchV1 *)data = (HakoRobotRuntimeTouchV1){(w->step + index) % 2};
		break;
	case HAKO_ROBOT_RUNTIME_TYPE_RANGE_V1:
		*(HakoRobotRuntimeRangeV1 *)data = (HakoRobotRuntimeRangeV1){range(w->step)};
		break;
	case HAKO_ROBOT_RUNTIME_TYPE_RGB_IMAGES_V1:
		image((HakoRobotRuntime *)handle, data);
		break;
	case HAKO_ROBOT_RUNTIME_TYPE_IMU_V1:
		*(HakoRobotRuntimeImuV1 *)data = (HakoRobotRuntimeImuV1){reading_time(w->step), {1, 2, -PI}};
		break;
	case HAKO_ROBOT_RUNTIME_TYPE_BODY_STATE_V1:
		*(HakoRobotRuntimeBodyStateV1 *)data = (HakoRobotRuntimeBodyStateV1){{1, 2, 3}, {0, 0, 0, 1}};
		record((HakoRobotRuntime *)handle, 'r', w->step);
		break;
	default:
		return HAKO_ROBOT_RUNTIME_ERROR;
	}
	return 0;
}

int32_t hako_robot_runtime_link_open(const HakoRobotRuntime *r, const char *path, HakoRobotRuntimeLink **out)
{
	part_touch();
	(void)path;
	*out = &((HakoRobotRuntime *)r)->link;
	return 0;
}

int32_t hako_robot_runtime_link_send(HakoRobotRuntimeLink *link)
{
	part_touch();
	record(link->runtime, 's', link->runtime->plant.step);
	return 0;
}

void hako_robot_runtime_link_close(HakoRobotRuntimeLink *link)
{
	part_touch();
	(void)link;
}

const char *hako_robot_runtime_link_last_error(void)
{
	part_touch();
	return "send refused";
}

int32_t hako_robot_runtime_state(HakoRobotRuntime *r, const HakoRobotRuntimeStateParts *parts)
{
	const HakoRobotRuntimeStateIo *io = parts->begin(parts->context, "runtime", "robot", "plant", 1);
	if (io) {
		Plant *w = &r->plant;
		io->value(io->context, "step", HAKO_ROBOT_RUNTIME_STATE_U64, &w->step, UINT64_MAX);
		io->bytes(io->context, "angles", w->angle, sizeof(w->angle));
		io->bytes(io->context, "speeds", w->speed, sizeof(w->speed));
		io->value(io->context, "arm", HAKO_ROBOT_RUNTIME_STATE_F64, &w->arm, UINT64_MAX);
		parts->end(parts->context);
	}
	return 0;
}

typedef struct {
	uint64 clock;
	unsigned duty;
} Interval;

typedef struct {
	unsigned in[2], det, duty;
	std_bool dir, interrupt;
	Interval net[64];
	unsigned count;
} Pins;

static void change_net(Pins *p, uint64 clock, unsigned duty)
{
	if (p->count == PART_COUNT(p->net)) {
		part_fail("too many PWM changes");
	}
	p->net[p->count++] = (Interval){clock, duty};
	p->duty = duty;
}

typedef struct {
	void (*changed)(void *, std_bool, std_bool);
	void *listener;
} Watch;

typedef struct {
	P p;
	Pins pins[MOTORS];
	Watch watches[MOTORS][3];
	AthrillDeviceNode node;
	const AthrillDeviceEv3InputOps *input;
	void *body;
	HakoRobotRuntime *runtime;
	uint64 clock;
	std_bool restoring, refused, stopped;
	char manifest[16], trace[32];
	long trace_at;
} World;

static const AthrillDeviceModelOps *model;
static const AthrillPhysicsModule *physics;
static uint64 boundary_clock;

static uint64 now(void *context)
{
	part_touch();
	World *w = context;
	if (boundary_clock) {
		part_fail("clock read at a boundary");
	}
	return w->clock;
}

static uint64 frequency(void *context)
{
	part_touch();
	(void)context;
	return 15000;
}

static std_bool restoring(void *context)
{
	part_touch();
	return ((World *)context)->restoring;
}

static const char *const commands_list[] = {"0:arm:position:1", "1:arm:position:2", "1:arm:position:3", "4:arm:position:4"};
#define COMMANDS "0:arm:position:1,1:arm:position:2,1:arm:position:3,4:arm:position:4"
static const char *script = COMMANDS;

static sint32 host(void *context, const char *name, const char **value)
{
	World *w = context;
	/* loaded reopens the trace, with the host's settings still available. */
	if (w->restoring && !strcmp(name, "DEVICE_CONFIG_EV3_TRACE_FILE")) {
		w->restoring = FALSE;
	} else {
		part_touch();
	}
	const P *p = &w->p;
	const char *keys[] = {"DEVICE_CONFIG_EV3_MANIFEST", "DEVICE_CONFIG_EV3_BATTERY_MV",
		"DEVICE_CONFIG_ROBOT_RUNTIME_PARALLEL", "DEVICE_CONFIG_ROBOT_RUNTIME_COMMANDS",
		"DEVICE_CONFIG_ROBOT_RUNTIME_SEND", "DEVICE_CONFIG_EV3_BODY", "DEVICE_CONFIG_EV3_TRACE_FILE",
		"DEVICE_CONFIG_EV3_MOTOR_A", "DEVICE_CONFIG_EV3_MOTOR_C", "DEVICE_CONFIG_EV3_SENSOR_1",
		"DEVICE_CONFIG_EV3_SENSOR_2", "DEVICE_CONFIG_EV3_SENSOR_3", "DEVICE_CONFIG_EV3_SENSOR_4"};
	const char *settings[] = {w->manifest, "9000", p->ahead == 3 ? "3" : p->ahead ? "1" : "0",
		p->script ? script : NULL,
		"1", "chassis", *w->trace ? w->trace : NULL, "large=left", p->motor[2] ? "medium=right" : NULL,
		p->touch[0] ? "touch=bumper" : NULL, p->touch[1] ? "touch=rear" : p->range ? "ultrasonic=sonar" : NULL,
		p->colour ? "colour=camera" : NULL, "gyro=imu"};
	for (unsigned i = 0; i < PART_COUNT(keys); i++) {
		if (settings[i] && !strcmp(name, keys[i])) {
			*value = settings[i];
			return 0;
		}
	}
	return -1;
}

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	part_touch();
	(void)context;
	*value = index == 2;
	return strcmp(name, "athrill,forward-inputs") && strcmp(name, "athrill,dir-equals-tacho-on-forward");
}

static sint32 watch(void *context, const char *name, uint32 index,
	void (*changed)(void *, std_bool, std_bool), void *listener)
{
	part_touch();
	World *w = context;
	unsigned pin = !strcmp(name, "in0-gpios") ? 0 : !strcmp(name, "in1-gpios") ? 1 : 2;
	w->watches[index][pin] = (Watch){changed, listener};
	changed(listener, FALSE, FALSE);
	return 0;
}

static sint32 gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	part_touch();
	(void)context;
	line->value = 2 * index + !strcmp(name, "dir-gpios");
	return 0;
}

static void drive(std_bool *line, unsigned index, std_bool high)
{
	if (*line != high) {
		*line = high;
		part_output('g', index * 2 + high);
	}
}

static sint32 gpio_drive(void *context, AthrillDeviceGpioLine line, std_bool high)
{
	part_touch();
	World *w = context;
	unsigned m = line.value / 2;
	if (boundary_clock || !w->p.motor[m]) {
		part_fail("unexpected GPIO drive");
	}
	Pins *p = &w->pins[m];
	drive(line.value % 2 ? &p->dir : &p->interrupt, line.value, high);
	return 0;
}

static uint64 high_until(uint64 clock, unsigned duty)
{
	return clock / 100 * duty + (clock % 100 < duty ? clock % 100 : duty);
}

static sint32 high_time(void *context, uint32 channel, uint64 from, uint64 to, uint64 *high)
{
	part_touch();
	World *w = context;
	const Pins *p = &w->pins[channel];
	*high = 0;
	if (to > (boundary_clock ? boundary_clock : w->clock)) {
		return -1;
	}
	for (unsigned i = 0; i < p->count && from < to; i++) {
		uint64 end = i + 1 < p->count ? p->net[i + 1].clock : to;
		if (end <= from) {
			continue;
		}
		if (end > to) {
			end = to;
		}
		unsigned duty = p->net[i].duty;
		if (duty > 100) {
			return -1;
		}
		*high += high_until(end, duty) - high_until(from, duty);
		from = end;
	}
	return 0;
}

static sint32 at_boundary(void *context, uint32 channel, uint64 from, uint64 to, uint64 *high)
{
	part_touch();
	if (!boundary_clock) {
		part_fail("PWM outside a boundary");
	}
	return high_time(context, channel, from, to, high);
}

static sint32 pwm(void *context, const char *name, uint32 index, AthrillDevicePwmChannel *channel)
{
	part_touch();
	static const AthrillDevicePwmProviderOps ops = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops),
		.high_time = high_time, .high_time_at_boundary = at_boundary
	};
	*channel = (AthrillDevicePwmChannel){&ops, context, index};
	return strcmp(name, "pwms");
}

static sint32 provide(void *context, const AthrillDeviceEv3InputOps *ops, void *instance)
{
	part_touch();
	World *w = context;
	w->input = ops;
	return instance != w->body;
}

static void refused(void *context, const char *reason)
{
	(void)reason;
	*(std_bool *)context = TRUE;
}

static void ask(World *w)
{
	AthrillStateIo io = { .mode = ATHRILL_STATE_ASK, .context = &w->refused, .refuse = refused };
	w->refused = FALSE;
	model->state->ask(w->body, &io);
}

static void *open_world(unsigned config, std_bool restore)
{
	static const AthrillDeviceNodeOps node = { .struct_size = sizeof(node), .get_u32 = property };
	static const AthrillDeviceTargetOps target = {
		.struct_size = sizeof(target), .time_now = now, .time_frequency_hz = frequency,
		.host_value = host, .restoring = restoring
	};
	static const AthrillDeviceResourceOps resources = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources),
		.get_gpio = gpio, .gpio_drive = gpio_drive, .watch_gpio_drive = watch,
		.get_pwm = pwm, .ev3_input_provide = provide
	};
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	w->p = parameters(config);
	w->restoring = restore;
	w->node = (AthrillDeviceNode){ .ops = &node, .context = w, .path = "/robot" };
	snprintf(w->manifest, sizeof(w->manifest), "%u", config);
	if (w->p.script || w->p.cycle) {
		strcpy(w->trace, "ev3-trace-XXXXXX");
		int fd = mkstemp(w->trace);
		if (fd < 0) {
			part_fail("cannot create trace");
		}
		close(fd);
	}
	if (w->p.cycle) {
		physics->open(3ULL * STEP * 1000);
	}
	for (unsigned m = 0; m < MOTORS; m++) {
		change_net(&w->pins[m], 0, 0);
		w->pins[m].dir = restore && m == 2 && w->p.motor[m];
	}
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->body) || model->connect(w->body, &connect) || model->reset(w->body)) {
		part_fail("cannot start the robot");
	}
	w->runtime = created;
	created = NULL;
	ask(w);
	if (restore && (w->runtime->count || w->runtime->plant.step || w->refused)) {
		part_fail("work during restore");
	}
	w->runtime->count = 0;
	return w;
}

static void close_world(void *context)
{
	World *w = context;
	model->destroy(w->body);
	if (*w->trace) {
		remove(w->trace);
	}
	if (w->p.cycle && !hako_sensor_device_take_on(0, 0)) {
		physics->close();
	}
	free(w);
}

static void *instance(void *context)
{
	return ((World *)context)->body;
}

typedef struct {
	AthrillStateIo io;
	Plant saved;
	unsigned fields;
} Snapshot;

static uint64_t value(void *context, const char *name, AthrillStateType type, void *field, uint64_t most)
{
	Snapshot *s = context;
	(void)most;
	if (type == ATHRILL_STATE_TYPE_U64 && !strcmp(name, "step")) {
		if (s->io.mode == ATHRILL_STATE_SAVE) {
			s->saved.step = *(uint64 *)field;
		} else if (s->io.mode == ATHRILL_STATE_LOAD) {
			*(uint64 *)field = s->saved.step;
		}
	} else if (type == ATHRILL_STATE_TYPE_F64 && !strcmp(name, "arm")) {
		if (s->io.mode == ATHRILL_STATE_SAVE) {
			s->saved.arm = *(double *)field;
		} else if (s->io.mode == ATHRILL_STATE_LOAD) {
			*(double *)field = s->saved.arm;
		}
	} else {
		part_fail("unexpected world field %s", name);
	}
	s->fields++;
	return s->saved.step;
}

static void bytes(void *context, const char *name, void *field, uint64_t size)
{
	Snapshot *s = context;
	double *data = !strcmp(name, "angles") ? s->saved.angle : s->saved.speed;
	if (size != sizeof(s->saved.angle)) {
		part_fail("wrong wheel state size");
	}
	if (s->io.mode == ATHRILL_STATE_SAVE) {
		memcpy(data, field, size);
	} else if (s->io.mode == ATHRILL_STATE_LOAD) {
		memcpy(field, data, size);
	}
	s->fields++;
}

static const AthrillStateIo *begin(void *context, const char *kind, const char *name, const char *type, uint32_t version)
{
	Snapshot *s = context;
	if (strcmp(kind, "runtime") || strcmp(name, "robot") || strcmp(type, "plant") || version != 1) {
		part_fail("wrong world part");
	}
	return s->io.mode == ATHRILL_STATE_LOADED ? NULL : &s->io;
}

static void end(void *context)
{
	if (((Snapshot *)context)->fields != 4) {
		part_fail("incomplete world");
	}
}

static void reject(void *context, const char *kind, const char *name, const char *reason)
{
	(void)context;
	part_fail("%s %s: %s", kind, name, reason);
}

static void carry(void *from, void *to)
{
	World *old = from, *w = to;
	w->clock = old->clock;
	memcpy(w->pins, old->pins, sizeof(w->pins));
	Snapshot s = { .io = {ATHRILL_STATE_ABI, sizeof(s.io), 0, &s, value, bytes} };
	AthrillStateParts parts = {ATHRILL_STATE_ABI, sizeof(parts), 0, &s, begin, end, NULL, reject};
	for (AthrillStateMode mode = ATHRILL_STATE_ASK; mode <= ATHRILL_STATE_LOADED; mode++) {
		World *owner = mode <= ATHRILL_STATE_SAVE ? old : w;
		parts.mode = s.io.mode = mode;
		s.fields = 0;
		/* The conductor's entry point requires a single body. Without a cycle each body gives its own world. */
		if (owner->p.cycle) {
			physics->close();
		}
		model->state->parts(owner->body, &parts);
		if (owner->p.cycle) {
			physics->open(3ULL * STEP * 1000);
		}
		if (mode != ATHRILL_STATE_LOADED && s.fields != 4) {
			part_fail("missing world state");
		}
	}
}

static void trace_row(World *w, uint64 step)
{
	fflush(NULL);
	FILE *file = fopen(w->trace, "r");
	char row[1024];
	if (!file || fseek(file, w->trace_at, SEEK_SET) || (!w->trace_at && !fgets(row, sizeof(row), file)) ||
		!fgets(row, sizeof(row), file)) {
		part_fail("missing trace row");
	}
	w->trace_at = ftell(file);
	fclose(file);
	char *end;
	if (strtoull(row, &end, 10) != step * STEP) {
		part_fail("wrong trace time");
	}
	const char fields[] = "ubo";
	for (unsigned i = 0; i < 12; i++) {
		if (*end != ',') {
			part_fail("short trace row");
		}
		double value = strtod(end + 1, &end);
		if (i % 6 < 3) {
			part_output(fields[i % 6], bits(value));
		}
	}
}

static uint64 probe(unsigned config, std_bool real, unsigned known);

static uint64 apply(void *context, const PartEvent *e, uint64 clock)
{
	World *w = context;
	w->restoring = FALSE;
	w->clock = clock;
	if (w->stopped) {
		ask(w);
		return ERROR;
	}
	uint64 result = 0;
	switch (e->op) {
	case PROBE:
		result = probe(e->a, TRUE, N1);
		break;
	case INPUT:
	case DETECT: {
		unsigned m = e->a / 2, pin = e->op == DETECT ? 2 : e->a % 2;
		Pins *p = &w->pins[m];
		if (pin == 2) {
			p->det = e->b;
		} else {
			p->in[pin] = e->b;
		}
		Watch *watch = &w->watches[m][pin];
		watch->changed(watch->listener, e->b != RELEASED, e->b == HIGH);
		break;
	}
	case PWM:
		change_net(&w->pins[e->a], clock, e->b);
		break;
	case TICK: {
		AthrillDeviceTickResult tick = {0};
		if (model->tick(w->body, clock, &tick)) {
			result = ERROR;
			/* The host stops at a failed tick. Only the failure scripts try another. */
			w->stopped = w->p.config < TOO_FAR;
		} else if (tick.contract != ATHRILL_DEVICE_TICK_DEADLINE || !tick.can_skip || !tick.next_event_interval) {
			part_fail("bad tick");
		} else {
			result = clock + tick.next_event_interval;
		}
		break;
	}
	case BOUNDARY: {
		uint64 begin = clock * 1000000 / 15000;
		boundary_clock = clock;
		hako_sensor_device_take_on(begin, begin + 3 * STEP);
		boundary_clock = 0;
		break;
	}
	case RESET:
		result = model->reset(w->body) ? ERROR : 0;
		break;
	case SAMPLE: {
		Sample sample;
		if (w->input->sample_at(w->body, e->a, &sample)) {
			result = ERROR;
		} else {
			sample_output(&sample);
			result = lround(sample.angle * 100);
		}
		break;
	}
	case NEXT:
		result = w->input->next_change(w->body, e->a);
		break;
	}
	ask(w);
	HakoRobotRuntime *r = w->runtime;
	for (unsigned i = 0; i < r->count; i++) {
		part_output(r->changes[i].kind, r->changes[i].value);
		if (r->changes[i].kind == 'r') {
			trace_row(w, r->changes[i].value);
		}
	}
	r->count = 0;
	if (e->op == TICK && !w->refused && (w->p.config == FAIL || w->p.config == TOO_FAR)) {
		PartX *saved = part_save(w);
		w->refused = saved == NULL;
		if (saved) {
			part_free(saved);
		}
	}
	if (w->refused) {
		part_output('!', 1);
	}
	return result;
}

/* F */
#define LINES(X) X(M01) X(M02) X(M03) X(M04) X(M05) X(M06) X(M07) X(M08) X(M09) X(M10) X(M11) X(M12) \
	X(R01) X(R02) X(R03) X(R04) X(R05) X(R06) X(R07) X(R08) X(R09) X(R10) X(R11) X(R12) X(R13) X(R14) \
	X(B01) X(B02) X(B03) X(B04) X(B05) X(B06) X(B07) X(B08) X(B09) X(B10) X(B11) X(B12) X(B13) X(B14) \
	X(B15) X(B16) X(B17) X(B18)
PART_LINES(LINES);

typedef struct {
	double duty, brake, coast;
} Command;

typedef struct {
	Command motor[MOTORS];
} Commands;

typedef struct {
	Sample sample;
	double angle[MOTORS];
	std_bool failed;
} Result;

typedef struct {
	Pins pins;
	uint64 share[4], start, done;
	int64_t at, to;
	double zero, speed;
	std_bool failed;
} Motor;

typedef struct {
	P p;
	Plant world;
	Motor motor[MOTORS];
	uint64 origin, n, end, next;
	Sample past[10];
	Commands queue[4];
	Result early[3];
	unsigned count;
	uint64 gyro_time, image_time;
	double angle, rgb[3];
	std_bool seen, failed, broken, refused;
} F;

static uint64 sum(const Motor *m)
{
	return m->share[0] + m->share[1] + m->share[2] + m->share[3];
}

static void count(Motor *m, uint64 end, uint64 t)
{
	Pins *p = &m->pins;
	uint64 since = end - D + sum(m);
	L(M02);
	unsigned i = 0;
	for (uint64 c = since; c < t; c++) {
		while (i + 1 < p->count && p->net[i + 1].clock <= c) {
			i++;
		}
		unsigned duty = p->net[i].duty;
		if (duty > 100 && (!p->in[0] || !p->in[1])) {
			L(M04); m->failed = TRUE;
			return;
		}
		L(M03);
		unsigned b0 = p->in[0] ? p->in[0] == HIGH : c % 100 < duty;
		unsigned b1 = p->in[1] ? p->in[1] == HIGH : c % 100 < duty;
		m->share[b0 + 2 * b1]++;
	}
}

static Command measure(Motor *m, unsigned index, uint64 end)
{
	L(M05); count(m, end, end);
	unsigned forward = index == 2 ? 2 : 1;
	double duty = ((double)m->share[forward] - m->share[3 - forward]) / D;
	L(M06);
	Command cmd = {duty, (double)m->share[3] / D, (double)m->share[0] / D};
	memset(m->share, 0, sizeof(m->share));
	return cmd;
}

static void lines(Motor *m, unsigned index)
{
	L(M07);
	unsigned phase = (unsigned)m->at % 4;
	drive(&m->pins.dir, 2 * index + 1, (phase >= 2) ^ (index == 2));
	drive(&m->pins.interrupt, 2 * index, m->pins.det == HIGH || phase == 1 || phase == 2);
}

static std_bool turn(F *f, const double angles[])
{
	for (unsigned i = 0; i < MOTORS; i++) {
		if (!f->p.motor[i]) {
			continue;
		}
		Motor *m = &f->motor[i];
		L(M09);
		double target = floor((angles[i] - m->zero) * 360 / PI);
		m->start = f->end - D;
		m->done = 0;
		if (isfinite(target)) {
			m->to = (int64_t)target;
		}
		if (!isfinite(target) || fabs(target - m->at) > D) {
			L(M10); m->failed = TRUE; return FALSE;
		}
	}
	return TRUE;
}

static uint64 pulse(const Motor *m)
{
	if (m->at == m->to) {
		return PART_NO_CLOCK;
	}
	L(M11);
	uint64 total = m->done + llabs(m->to - m->at);
	return m->start + D * (2 * m->done + 1) / (2 * total);
}

static uint64 due(const void *context)
{
	const F *f = context;
	uint64 next = f->end;
	for (unsigned i = 0; i < MOTORS; i++) {
		uint64 edge = pulse(&f->motor[i]);
		if (edge < next) {
			next = edge;
		}
	}
	return next;
}

static Sample read_world(F *f)
{
	L(R07);
	const Plant *w = &f->world;
	for (unsigned m = 0; m < MOTORS; m++) {
		f->motor[m].speed = w->speed[m];
	}
	Sample s = { .distance = INFINITY };
	if (!w->step) {
		return s;
	}
	L(R08);
	for (unsigned i = 0; i < 2; i++) {
		s.touch[i] = f->p.touch[i] && (w->step + i) % 2;
	}
	L(R09);
	double distance = range(w->step);
	if (f->p.range && isfinite(distance) && distance <= 2.55) {
		s.distance = distance;
	}
	uint64 time = reading_time(w->step);
	if (f->p.colour) {
		if (!f->seen || f->image_time != time) {
			L(R10);
			f->rgb[0] = red(w->step) / 255.0;
			f->rgb[1] = 0.2;
			f->rgb[2] = 0.6;
			f->image_time = time;
			f->seen = TRUE;
		}
		L(R11);
		s.red = f->rgb[0];
		s.green = f->rgb[1];
		s.blue = f->rgb[2];
		s.reflected = 100 * s.red;
	}
	L(R12); s.rate = 180;
	if (time > f->gyro_time) {
		L(R13);
		f->angle += s.rate * (time - f->gyro_time) / 1000000.0;
		f->gyro_time = time;
	}
	s.angle = f->angle;
	return s;
}

static Result step(F *f, const Commands *cmd)
{
	Plant *w = &f->world;
	if (f->broken && f->p.ahead) {
		return (Result){ .failed = TRUE };
	}
	for (unsigned m = 0; m < MOTORS; m++) {
		if (!f->p.motor[m]) {
			continue;
		}
		L(R01);
		double rpm = m == 2 ? 260 : 175;
		double i0 = m == 2 ? 0.080 : 0.060;
		double stall = m == 2 ? 0.8 : 1.8;
		L(R02);
		double ke = (9 - i0 * 9 / stall) / (rpm * (2 * PI / 60));
		L(R03);
		const Command *c = &cmd->motor[m];
		w->speed[m] = c->duty * 9 / ke + c->coast * f->motor[m].speed;
		part_output('A' + m, bits(w->speed[m]));
	}
	while (f->p.script && f->next < PART_COUNT(times) && times[f->next] * 1000 <= w->step * STEP) {
		L(R04);
		w->arm = ++f->next;
		part_output('c', f->next);
	}
	L(R05);
	if (f->broken) {
		return (Result){ .failed = TRUE };
	}
	if ((f->p.config == FAIL || f->p.config == FAIL_AHEAD) && w->step == 1) {
		L(R06); f->broken = TRUE;
		return (Result){ .failed = TRUE };
	}
	travel(w, f->p.config);
	part_output('s', w->step);
	Result r = { .sample = read_world(f) };
	memcpy(r.angle, w->angle, sizeof(r.angle));
	if (f->p.script || f->p.cycle) {
		L(R14); part_output('r', w->step);
		for (unsigned m = 0; m < MOTORS; m++) {
			if (f->p.motor[m]) {
				const Command *c = &cmd->motor[m];
				part_output('u', bits(c->duty));
				part_output('b', bits(c->brake));
				part_output('o', bits(c->coast));
			}
		}
	}
	return r;
}

static void reset(F *f, uint64 clock)
{
	L(B01);
	f->origin = clock;
	f->end = clock + D;
	f->n = 1;
	f->count = 0;
	f->failed = FALSE;
	L(B02);
	f->angle = 0;
	f->gyro_time = f->world.step * STEP;
	f->seen = FALSE;
	f->past[0] = read_world(f);
	Commands coast = {0};
	for (unsigned i = 0; i < MOTORS; i++) {
		if (f->p.motor[i]) {
			L(B03);
			Motor *m = &f->motor[i];
			memset(m->share, 0, sizeof(m->share));
			m->zero = f->world.angle[i];
			m->at = m->to = m->done = 0;
			m->failed = FALSE;
			lines(m, i);
			coast.motor[i].coast = 1;
		}
	}
	for (unsigned i = 0; i < f->p.ahead; i++) {
		L(B04); f->early[i] = step(f, &coast);
	}
}

static void start(void *context, unsigned config)
{
	F *f = context;
	*f = (F){ .p = parameters(config) };
	for (unsigned i = 0; i < MOTORS; i++) {
		change_net(&f->motor[i].pins, 0, 0);
	}
	reset(f, 0);
}

static void keep(F *f, Sample s)
{
	unsigned i = f->n < f->p.keep ? f->n : f->p.keep - 1;
	if (f->n >= f->p.keep) {
		memmove(f->past, f->past + 1, i * sizeof(*f->past));
	}
	f->past[i] = s;
	f->n++;
}

static std_bool finish(F *f)
{
	L(B08);
	Commands cmd = {0};
	for (unsigned i = 0; i < MOTORS; i++) {
		if (f->p.motor[i]) {
			cmd.motor[i] = measure(&f->motor[i], i, f->end);
			if (f->motor[i].failed) {
				return FALSE;
			}
		}
	}
	f->end += D;
	if (f->p.cycle) {
		L(B12); f->queue[f->count++] = cmd;
		return TRUE;
	}
	if (!f->p.ahead) {
		L(B09);
		Result r = step(f, &cmd);
		if (r.failed) {
			return FALSE;
		}
		keep(f, r.sample);
		return turn(f, r.angle);
	}
	L(B10);
	Result oldest = f->early[0];
	if (oldest.failed) {
		f->failed = TRUE;
		return FALSE;
	}
	L(B11);
	keep(f, oldest.sample);
	if (!turn(f, oldest.angle)) {
		return FALSE;
	}
	for (unsigned i = 1; i < f->p.ahead; i++) {
		f->early[i - 1] = f->early[i];
	}
	f->early[f->p.ahead - 1] = step(f, &cmd);
	return TRUE;
}

static void boundary(F *f, uint64 clock)
{
	L(B13);
	while (f->end <= clock && !f->failed) {
		f->failed = !finish(f);
	}
	Result last = {0};
	for (unsigned i = 0; i < f->count && !f->failed; i++) {
		L(B14);
		last = step(f, &f->queue[i]);
		f->failed = last.failed;
		if (!f->failed) {
			keep(f, last.sample);
		}
	}
	if (f->count && !f->failed) {
		L(B15); f->failed = !turn(f, last.angle);
	}
	f->count = 0;
}

static uint64 tick(F *f, uint64 clock, unsigned known)
{
	while (!f->failed) {
		L(B05);
		for (unsigned i = 0; i < MOTORS; i++) {
			Motor *m = &f->motor[i];
			while (pulse(m) <= clock) {
				L(M12);
				m->at += m->to > m->at ? 1 : -1;
				m->done++;
				lines(m, i);
			}
		}
		if (f->end > clock) {
			L(B07); return due(f);
		}
		L(B06);
		if (!finish(f)) {
			L(B16);
			if (!(known & N1)) {
				f->failed = TRUE;
			}
			return ERROR;
		}
	}
	return ERROR;
}

static uint64 formula(void *context, const PartEvent *e, uint64 clock, unsigned known)
{
	F *f = context;
	uint64 result = 0;
	unsigned index = e->a / 2;
	switch (e->op) {
	case PROBE:
		result = probe(e->a, FALSE, known);
		break;
	case INPUT: {
		Motor *m = &f->motor[index];
		L(M01); count(m, f->end, clock);
		m->pins.in[e->a % 2] = e->b;
		break;
	}
	case DETECT: {
		Motor *m = &f->motor[index];
		L(M08); m->pins.det = e->b;
		lines(m, index);
		break;
	}
	case PWM:
		change_net(&f->motor[e->a].pins, clock, e->b);
		break;
	case TICK:
		result = tick(f, clock, known);
		break;
	case BOUNDARY:
		boundary(f, clock);
		break;
	case RESET:
		reset(f, clock);
		break;
	case SAMPLE: {
		L(B17);
		uint64 i = e->a < f->origin ? 0 : (e->a - f->origin) / D;
		if (i >= f->n) {
			i = f->n - 1;
		}
		uint64 first = f->n > f->p.keep ? f->n - f->p.keep : 0;
		if (i < first) {
			result = ERROR;
		} else {
			const Sample *s = &f->past[i - first];
			sample_output(s);
			result = lround(s->angle * 100);
		}
		break;
	}
	case NEXT:
		L(B18);
		result = e->a < f->origin ? f->origin : f->origin + ((e->a - f->origin) / D + 1) * D;
		break;
	}
	f->refused = f->failed || f->broken;
	for (unsigned m = 0; m < MOTORS; m++) {
		f->refused |= f->motor[m].failed;
	}
	if (f->refused) {
		part_output('!', 1);
	}
	return result;
}

/* The saved list is ordered by sample number, then by the steps still ahead. */
static void save_sample(PartX *x, const Sample *s)
{
	part_x(x, "touch", s->touch[0]);
	part_x(x, "touch", s->touch[1]);
	part_x(x, "reflected", bits(s->reflected));
	part_x(x, "red", bits(s->red));
	part_x(x, "green", bits(s->green));
	part_x(x, "blue", bits(s->blue));
	part_x(x, "distance", bits(s->distance));
	part_x(x, "angle", bits(s->angle));
	part_x(x, "rate", bits(s->rate));
}

static void x(const void *context, PartX *x)
{
	const F *f = context;
	part_x(x, "origin", f->origin);
	part_x(x, "sample_count", f->n);
	part_x(x, "count", f->count);
	for (unsigned i = 0; i < f->count; i++) {
		for (unsigned m = 0; m < MOTORS; m++) {
			if (f->p.motor[m]) {
				const Command *c = &f->queue[i].motor[m];
				part_x(x, "commands.duty", bits(c->duty));
				part_x(x, "commands.brake", bits(c->brake));
				part_x(x, "commands.coast", bits(c->coast));
			}
		}
	}
	for (unsigned i = 0; i < f->n && i < f->p.keep; i++) {
		save_sample(x, f->past + i);
	}
	for (unsigned i = 0; i < f->p.ahead; i++) {
		save_sample(x, &f->early[i].sample);
		for (unsigned m = 0; m < MOTORS; m++) {
			if (f->p.motor[m]) {
				part_x(x, "wheels.angle", bits(f->early[i].angle[m]));
			}
		}
	}
	for (unsigned i = 0; i < MOTORS; i++) {
		if (!f->p.motor[i]) {
			continue;
		}
		const Motor *m = &f->motor[i];
		for (unsigned j = 0; j < 2; j++) {
			part_x(x, "inputs.output", m->pins.in[j] != RELEASED);
			if (m->pins.in[j]) {
				part_x(x, "inputs.high", m->pins.in[j] == HIGH);
			}
		}
		part_x(x, "detect", m->pins.det == HIGH);
		for (unsigned j = 0; j < 4; j++) {
			part_x(x, "clocks", m->share[j]);
		}
		part_x(x, "origin", bits(m->zero));
		part_x(x, "phase", m->at);
		part_x(x, "destination", m->to);
		if (m->at == m->to) {
			part_x_any(x, "start");
			part_x_any(x, "emitted");
		} else {
			part_x(x, "start", m->start);
			part_x(x, "emitted", m->done);
		}
	}
	/* The commands until the last step cannot change after a restore: FNV-1a of their text. */
	uint64 until = f->world.step * STEP, entries = 14695981039346656037ULL;
	for (unsigned i = 0; f->p.script && i < PART_COUNT(times) && times[i] * 1000 <= until; i++) {
		for (const char *c = commands_list[i]; *c; c++) {
			entries = (entries ^ (uint8)*c) * 1099511628211ULL;
		}
		entries = (entries ^ ',') * 1099511628211ULL;
	}
	part_x(x, "input_list.until", until);
	part_x(x, "input_list.entries", entries);
	part_x(x, "next_command", f->next);
	for (unsigned i = 0; i < MOTORS; i++) {
		if (f->p.motor[i]) {
			part_x(x, "wheels.speed", bits(f->motor[i].speed));
		}
	}
	if (f->p.colour) {
		part_x(x, "sensors.sampled", f->seen);
		if (f->seen) {
			part_x(x, "sensors.time_usec", f->image_time);
			for (unsigned i = 0; i < 3; i++) {
				part_x(x, "sensors.rgb", bits(f->rgb[i]));
			}
		}
	}
	part_x(x, "sensors.angle", bits(f->angle));
	part_x(x, "sensors.time_usec", f->gyro_time);
}

static uint64 at(const PartX *x, const char *name, unsigned index)
{
	char key[48];
	snprintf(key, sizeof(key), "%s[%u]", name, index);
	return part_value(x, key);
}

static void conditions(const PartX *x, const void *context, uint64 clock)
{
	const F *f = context;
	uint64 n = part_value(x, "sample_count"), count = part_value(x, "count");
	uint64 origin = part_value(x, "origin");
	unsigned kept = f->n < f->p.keep ? f->n : f->p.keep;
	PART_CHECK(n && n == f->n && origin == f->origin, "C01");
	for (unsigned i = 0; i < kept; i++) {
		PART_CHECK(at(x, "angle", i) == bits(f->past[i].angle), "C01");
	}
	PART_CHECK(count == f->count && (!count || (f->p.cycle && origin + (n + count - 1) * D <= clock)), "C02");
	for (unsigned i = 0; i < f->p.ahead; i++) {
		PART_CHECK(at(x, "angle", kept + i) == bits(f->early[i].sample.angle), "C03");
		PART_CHECK(at(x, "wheels.angle", 2 * i) == bits(f->early[i].angle[0]), "C03");
	}
	unsigned motor = 0, high = 0;
	for (unsigned i = 0; i < MOTORS; i++) {
		if (!f->p.motor[i]) {
			continue;
		}
		const Motor *m = &f->motor[i];
		uint64 share = 0;
		for (unsigned j = 0; j < 4; j++) {
			share += at(x, "clocks", motor * 4 + j);
		}
		PART_CHECK(share <= D && (share != D || clock == f->end), "C04");
		uint64 phase = at(x, "phase", motor), to = at(x, "destination", motor);
		uint64 done = at(x, "emitted", motor);
		uint64 left = (int64_t)phase < (int64_t)to ? to - phase : phase - to;
		PART_CHECK(done <= D && left <= D - done, "C05");
		PART_CHECK(at(x, "detect", motor) == (m->pins.det == HIGH), "C07");
		for (unsigned j = 0; j < 2; j++) {
			unsigned level = m->pins.in[j];
			PART_CHECK(at(x, "inputs.output", 2 * motor + j) == (level != RELEASED), "C07");
			if (level) {
				PART_CHECK(at(x, "inputs.high", high++) == (level == HIGH), "C07");
			}
		}
		unsigned p = phase % 4;
		PART_CHECK(m->pins.dir == ((p >= 2) ^ (i == 2)), "C07");
		PART_CHECK(m->pins.interrupt == (m->pins.det == HIGH || p == 1 || p == 2), "C07");
		uint64 since = origin + (n + count - 1) * D + share;
		PART_CHECK(since <= clock && m->pins.net[0].clock <= since, "C08");
		for (unsigned j = 0; j < m->pins.count; j++) {
			PART_CHECK(m->pins.net[j].duty <= 100, "C08");
		}
		motor++;
	}
	unsigned next = 0;
	if (f->p.script && f->world.step) {
		next = f->world.step == 1 ? 1 : 4;
	}
	PART_CHECK(part_value(x, "next_command") == next, "C06");
	PART_CHECK(!f->refused, "C09");
}

/* A refused save ends a run of part_check. Exercise the whole failure on a fresh robot. */
static uint64 probe(unsigned config, std_bool real, unsigned known)
{
	F f = { .p = parameters(config) };
	World *w = real ? open_world(config, TRUE) : NULL;
	for (unsigned i = 0; i < MOTORS; i++) {
		change_net(&f.motor[i].pins, 0, 0);
		f.motor[i].pins.dir = i == 2;
	}
	const PartEvent events[] = {{RESET, 0, 0}, {TICK, 0, 0}, {TICK, 0, 0}, {TICK, 0, 0}};
	unsigned failure = config == TOO_FAR ? 1 : 2;
	for (unsigned i = 0; i <= failure + 1; i++) {
		uint64 clock = i <= failure ? i * D : failure * D + 1;
		uint64 result = real ? apply(w, events + i, clock) : formula(&f, events + i, clock, known);
		part_output('k', result);
		std_bool refused = real ? w->refused : f.refused;
		if (refused != (config == FAIL_AHEAD || i >= failure)) {
			part_fail("wrong refusal at step %u", i);
		}
		if (i <= failure && result != (i == failure ? ERROR : i ? 2 * D : 0)) {
			part_fail("wrong result at step %u", i);
		}
		if (i > failure && !known && result != ERROR) {
			part_fail("tick after failure");
		}
	}
	if (real) {
		close_world(w);
	}
	return 0;
}

#define E(wait, op, a, b) {wait, {op, a, b}, 0, NULL}
#define PIN(wait, pin, level) E(wait, INPUT, pin, level)
#define NET(wait, duty) E(wait, PWM, 0, duty)
#define T(wait, next) {wait, {TICK, 0, 0}, next, NULL}
#define EDGE(wait, next, out) {wait, {TICK, 0, 0}, next, out}
#define READ(clock, angle, out) {0, {SAMPLE, clock, 0}, angle, out}
#define NEXT_AT(clock, next) {0, {NEXT, clock, 0}, next, ""}
#define FAIL_AT(config) {0, {PROBE, config, 0}, 0, NULL}

static const PartStep f01[] = {
	PIN(0, 1, LOW), NET(0, 37), T(D, 3009), T(D, PART_ANY), T(D, PART_ANY)
};
static const PartStep f02[] = {
	PIN(0, 0, HIGH), PIN(0, 1, HIGH), T(D, 2 * D),
	PIN(0, 0, LOW), PIN(0, 1, LOW), T(D, 3 * D)
};
static const PartStep f03[] = {PIN(0, 0, LOW), NET(0, 37), T(D, 3009), T(D, PART_ANY)};
static const PartStep f04[] = {
	PIN(0, 0, HIGH), PIN(300, 1, LOW), PIN(400, 0, LOW), NET(100, 37),
	PIN(300, 1, RELEASED), PIN(900, 0, HIGH), PIN(700, 1, HIGH), T(300, PART_ANY),
	PIN(0, 4, LOW), NET(0, 0), PIN(100, 5, HIGH), T(2900, PART_ANY), T(D, PART_ANY)
};
static const PartStep f05[] = {
	T(D, 3375), EDGE(375, 4125, "g1"), EDGE(750, 4875, "g3"), EDGE(750, 5625, "g0"),
	EDGE(750, 6000, "g2"), T(375, 9000)
};
static const PartStep f06[] = {
	T(D, 4500), EDGE(1500, 6000, "g1"), T(1500, 7500), EDGE(1500, 9000, "g0"),
	T(1500, 10500), EDGE(1500, 12000, "g1")
};
static const PartStep f07[] = {
	{0, {DETECT, 0, HIGH}, 0, "g1"}, T(D, 3375), EDGE(375, 4125, ""),
	EDGE(750, 4875, "g3"), EDGE(750, 5625, ""), {0, {DETECT, 0, RELEASED}, 0, "g0"}
};
static const PartStep f08[] = {FAIL_AT(TOO_FAR)};
#define FIRST "t1 l392 a0 r1 g51 b153 d255 y36 v180"
#define SECOND "t0 l392 a0 r1 g51 b153 d999 y36 v180"
#define THIRD "t1 l1176 a0 r3 g51 b153 d999 y72 v180"
#define FOURTH "t0 l1176 a0 r3 g51 b153 d999 y72 v180"
#define INITIAL "t0 l0 a0 r0 g0 b0 d999 y0 v0"
static const PartStep f09[] = {
	T(D, 6000), READ(D, 36, FIRST), T(D, 9000), READ(2 * D, 36, SECOND)
};
static const PartStep f10[] = {
	T(D, 6000), READ(D, 36, NULL), T(D, 9000), READ(2 * D, 36, NULL), T(D, 12000), READ(3 * D, 72, NULL)
};
static const PartStep f11[] = {
	T(D, 6000), READ(D, 36, FIRST), T(D, 9000), READ(2 * D, 36, SECOND),
	T(D, 12000), READ(3 * D, 72, THIRD), T(D, 15000), READ(4 * D, 72, FOURTH)
};
static const PartStep f12[] = {
	PIN(0, 1, LOW), NET(0, 1), T(D, 6000), NET(0, 2), PIN(0, 4, HIGH), PIN(0, 5, HIGH),
	T(D, 9000), PIN(0, 4, LOW), PIN(0, 5, LOW), READ(2 * D, 0, INITIAL),
	NET(0, 3), E(D, BOUNDARY, 0, 0), READ(D, 36, FIRST), READ(2 * D, 36, SECOND), READ(3 * D, 72, THIRD),
	T(0, PART_ANY), T(D, 15000), T(D, 18000), T(D, 21000), E(0, BOUNDARY, 0, 0), T(D, 24000),
	T(D, 27000), E(D, BOUNDARY, 0, 0), T(D, 33000), T(D, 36000), E(D, BOUNDARY, 0, 0)
};
static const PartStep f13[] = {
	PIN(0, 1, LOW), NET(0, 1), T(D, 6000), READ(D, 36, FIRST),
	T(D, 9000), READ(2 * D, 36, SECOND), T(D, 12000), READ(3 * D, 72, THIRD),
	T(D, PART_ANY), READ(4 * D, 72, FOURTH), T(D, PART_ANY), T(D, PART_ANY)
};
static const PartStep f14[] = {
	E(100, RESET, 0, 0), READ(99, 0, INITIAL), NEXT_AT(99, 100), NEXT_AT(100, 3100),
	T(D, 6100), READ(3099, 0, INITIAL), READ(3100, 36, FIRST), NEXT_AT(3099, 3100), NEXT_AT(3100, 6100),
	T(D, 9100), T(D, 12100), T(D, 15100), T(D, 18100), T(D, 21100), T(D, 24100), T(D, 27100),
	READ(9299, 72, THIRD), READ(6099, -1, ""), READ(6100, 36, SECOND), READ(99999, 144, NULL)
};
static const PartStep f15[] = {
	PIN(0, 1, LOW), NET(0, 1), T(D, PART_ANY), T(500, PART_ANY), E(100, RESET, 0, 0),
	READ(3600, 0, "t1 l392 a0 r1 g51 b153 d255 y0 v180"), NEXT_AT(3600, 6600),
	T(D, PART_ANY), T(D, PART_ANY)
};
static const PartStep f16[] = {FAIL_AT(FAIL)};
static const PartStep f16_ahead[] = {FAIL_AT(FAIL_AHEAD)};
#define COAST " u0 b0 o4607182418800017408 u0 b0 o4607182418800017408"
static const PartStep f17[] = {
	EDGE(D, 6000, "A0 C0 c1 s1 r1" COAST), EDGE(D, 9000, "A0 C0 c2 c3 c4 s2 r2" COAST),
	EDGE(D, 12000, "A0 C0 s3 r3" COAST)
};
static const PartStep five[] = {
	T(D, 3300), EDGE(300, 3900, "g1"), EDGE(600, 4500, "g3"), T(300, 4500), T(1800, 6300),
	EDGE(300, 6900, "g0"), EDGE(600, 7500, "g3"), T(300, 7500), T(1800, 9300)
};
static const PartStep coast[] = {
	PIN(0, 1, LOW), NET(0, 1), T(D, PART_ANY), PIN(0, 0, LOW), T(D, PART_ANY), T(D, PART_ANY)
};
static const PartStep unknown[] = {NET(0, 101), PIN(100, 1, LOW)};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", NORMAL, f01), PART_SCRIPT("F02", NORMAL, f02), PART_SCRIPT("F03", NORMAL, f03),
	PART_SCRIPT("F04", NORMAL, f04), PART_SCRIPT("F05", FOUR, f05), PART_SCRIPT("F06", BACK, f06),
	PART_SCRIPT("F07", FOUR, f07), PART_SCRIPT("F08", NORMAL, f08), PART_SCRIPT("F09", NORMAL, f09),
	PART_SCRIPT("F10", GYRO, f10), PART_SCRIPT("F11", NORMAL, f11), PART_SCRIPT("F12", CYCLE, f12),
	PART_SCRIPT("F13", THREE, f13), PART_SCRIPT("F14", NORMAL, f14), PART_SCRIPT("F15", NORMAL, f15),
	PART_SCRIPT("F16", NORMAL, f16), PART_SCRIPT("F16 ahead", NORMAL, f16_ahead), PART_SCRIPT("F17", SCRIPT, f17),
	PART_SCRIPT("S02", FIVE, five), PART_SCRIPT("S04", NORMAL, coast), PART_SCRIPT("two touches", TWO_TOUCH, f10)
};

#define MOMENT(name, test) static std_bool name(const void *context, const PartEvent *e, uint64 clock) \
	{ const F *f = context; const Motor *m = f->motor; (void)e; (void)clock; (void)m; return test; }
MOMENT(s01, e->op == INPUT && sum(m) > 0 && sum(m) < D)
MOMENT(s02, m->done == 2 && llabs(m->to - m->at) == 3 && m->at < m->to && clock > m->start + 900)
MOMENT(s02_back, m->done == 2 && llabs(m->to - m->at) == 3 && m->at > m->to && clock > m->start + 900)
MOMENT(s03, e->op == RESET && m->zero != 0)
MOMENT(s04, m->speed != 0 && m->pins.in[0] == LOW && m->pins.in[1] == LOW)
MOMENT(s05, f->seen && f->world.step == 1 && f->angle > 0)
MOMENT(s06, f->p.cycle && f->count == 2)
MOMENT(s07, f->p.ahead == 3 && f->world.step == 3 && f->n == 1)
MOMENT(s08, f->n > f->p.keep)
MOMENT(s09, e->op == SAMPLE && clock > e->a && clock - e->a > 4 * D && clock - e->a < 5 * D)
MOMENT(s10, m->pins.det == HIGH)
MOMENT(s12, f->p.script && f->next == 1)
static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S02 backwards", s02_back}, {"S03", s03}, {"S04", s04}, {"S05", s05},
	{"S06", s06}, {"S07", s07}, {"S08", s08}, {"S09", s09}, {"S10", s10}, {"S12", s12}
};

#define WHEN(name, test) static std_bool name(const void *context) { const F *f = context; return test; }
WHEN(always, f != NULL)
WHEN(early, f->p.ahead && f->n == 1)
WHEN(queued, f->count == 2)
WHEN(commands, f->p.script && f->next == 1)
WHEN(still, f->motor[0].to == 0 && !f->motor[0].done && !f->motor[0].at)
WHEN(pressed, f->motor[0].pins.det == HIGH)

static const PartBad bad[] = {
	{"C01", "sample_count", 0, always}, {"C01", "angle", 1, always},
	{"C02", "count", 5, queued}, {"C03", "wheels.angle", 1, early},
	{"C04", "clocks", D + 1, always}, {"C05", "phase", 1ULL << 63, still},
	{"C05", "destination", 1ULL << 62, still}, {"C05", "emitted", D + 1, always},
	{"C06", "next_command", 5, commands}, {"C07", "detect", 0, pressed},
	{"C08", "clocks", D, always}
};
static const PartNeedless needless[] = {
	{"refuse DEVICE_CONFIG_ROBOT_RUNTIME_COMMANDS: the entries until # ms have to be the same, later ones can differ",
		"it tells another list, whose entries would be made too late"}
};
static const PartKnown known[] = {{"N1", "hakoniwalab/athrill-device#290"}};

static PartEvent event(PartRandom *r, const void *context)
{
	const F *f = context;
	unsigned m = f->p.motor[2] && part_random(r, 2) ? 2 : 0;
	unsigned op = part_random(r, 10);
	if (op < 3) {
		unsigned pin = 2 * m + part_random(r, 2);
		return (PartEvent){INPUT, pin, part_random(r, 3)};
	}
	if (op == 3) {
		return (PartEvent){DETECT, 2 * m, part_random(r, 3)};
	}
	if (op == 4) {
		return (PartEvent){PWM, m, part_random(r, 101)};
	}
	if (op == 5 && !f->p.cycle) {
		return (PartEvent){RESET, 0, 0};
	}
	if (op == 6) {
		return (PartEvent){SAMPLE, f->origin + part_random(r, 3 * D), 0};
	}
	if (op == 7) {
		return (PartEvent){NEXT, part_random(r, 3 * D), 0};
	}
	return (PartEvent){TICK, 0, 0};
}

enum { REFUSED = -1 };

/* Saved after the first step, when the world is at 200 ms, and gone on with other commands from then on. */
static void later_commands(const char *before, const char *after, double arm)
{
	const PartEvent tick = {TICK, 0, 0};
	script = before;
	World *w = open_world(SCRIPT, FALSE);
	apply(w, &(PartEvent){RESET, 0, 0}, 0);
	apply(w, &tick, D);
	PartX *x = part_save(w);
	script = after;
	World *other = open_world(SCRIPT, TRUE);
	const char *reason = part_refusal(other, x);
	if (arm == REFUSED) {
		if (!reason || !strstr(reason, "DEVICE_CONFIG_ROBOT_RUNTIME_COMMANDS: the entries until # ms")) {
			part_fail("%s was not refused", after ? after : "none");
		}
	} else {
		carry(w, other);
		part_load(other, x);
	}
	for (unsigned i = 2; i < 5 && arm != REFUSED; i++) {
		apply(other, &tick, i * D);
	}
	if (arm != REFUSED && other->runtime->plant.arm != arm) {
		part_fail("%s: the arm is at %g", after ? after : "none", other->runtime->plant.arm);
	}
	part_free(x);
	close_world(w);
	close_world(other);
	script = COMMANDS;
}

static void more(void)
{
	later_commands("0:arm:position:1,300:arm:position:2", "0:arm:position:1,301:arm:position:3,390:arm:position:4", 4);
	later_commands("0:arm:position:1,300:arm:position:2", "0:arm:position:1", 1);
	later_commands("0:arm:position:1", "0:arm:position:1,300:arm:position:5", 5);
	later_commands(NULL, "300:arm:position:6", 6);
	later_commands("300:arm:position:6", NULL, 0);
	static const char *const others[] = {
		NULL, "1:arm:position:1", "0:arm:position:2", "300:arm:position:2",
		"0:arm:position:1,150:arm:position:2", "0:arm:position:1,200:arm:position:2"
	};
	for (unsigned i = 0; i < PART_COUNT(others); i++) {
		later_commands("0:arm:position:1,300:arm:position:2", others[i], REFUSED);
	}
	later_commands(NULL, "200:arm:position:1", REFUSED);
	World *w = open_world(NORMAL, FALSE);
	F f;
	start(&f, NORMAL);
	for (unsigned i = 0; i < PART_COUNT(unknown); i++) {
		const PartStep *s = &unknown[i];
		apply(w, &s->event, s->wait);
		formula(&f, &s->event, s->wait, N1);
	}
	if (!f.refused || !w->refused) {
		part_fail("unknown PWM history was accepted");
	}
	close_world(w);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 37, 100, 333, 500, 1000, D};
	static const char *const checks[] = {"input_list.until", "input_list.entries", NULL};
	static const PartCheck check = {
		.name = "ev3-body", .checks = checks, .configs = CONFIGS, .open = open_world, .close = close_world, .instance = instance,
		.model = apply, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x,
		.due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT,
		.event = event, .tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits),
		.scripts = scripts, .script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.known = known, .known_count = PART_COUNT(known), .bad = bad, .bad_count = PART_COUNT(bad),
		.needless = needless, .needless_count = PART_COUNT(needless),
		.more = more,
		.runs = 6, .steps = 18, .broken = 200
	};
	model = athrill_device_plugin_v1.models[0].ops;
	physics = athrill_physics_module();
	PartCheck test = check;
	test.state = model->state;
	return part_check_main(&test, argc, argv);
}
