/* SPDX-License-Identifier: MIT */
#include "ev3/fake_world.h"
#include "athrill_physics.h"
#include "test_check.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifndef _WIN32
#include <unistd.h>
#endif

extern const AthrillDevicePlugin athrill_device_plugin_v1;
const AthrillPhysicsModule *athrill_physics_module(void);

enum { STEP = 3000 };
enum { IN0, IN1, DET };
static const AthrillDeviceEv3InputOps *input_ops;
static const char *ports[] = { "ultrasonic", "touch_2", "colour", "gyro" };
static const AthrillDeviceModelOps *model;
static void *body;
static uint64 clock_now;
static std_bool conducting;

static uint64 now(void *target)
{
	(void)target;
	TEST_CHECK(!conducting);
	return clock_now;
}

static uint64 frequency(void *target)
{
	(void)target;
	return 3000000;
}

static sint32 host(void *target, const char *name, const char **value)
{
	(void)target;
	for (unsigned i = 0; i < 4; i++) {
		char key[32];
		snprintf(key, sizeof(key), "DEVICE_CONFIG_EV3_SENSOR_%u", i + 1);
		if (!strcmp(name, key)) {
			*value = ports[i];
			return 0;
		}
	}
	return -1;
}

static sint32 property(void *context, const char *name, uint32 index, uint32 *value)
{
	(void)context;
	TEST_CHECK(index < 4);
	*value = index == 1;
	return strcmp(name, "athrill,forward-inputs") && strcmp(name, "athrill,dir-equals-tacho-on-forward");
}

typedef struct {
	void (*changed)(void *, std_bool, std_bool);
	void *listener;
} Watch;

static Watch watches[4][3];
static std_bool levels[8];
static int counts[4];
static uint64 edges[4][STEPS * 4];
static unsigned edge_count[4];

static sint32 watch(void *context, const char *name, uint32 index,
	void (*changed)(void *, std_bool, std_bool), void *listener)
{
	(void)context;
	unsigned pin = !strcmp(name, "in0-gpios") ? IN0 : !strcmp(name, "in1-gpios") ? IN1 : DET;
	watches[index][pin] = (Watch){ changed, listener };
	changed(listener, FALSE, FALSE);
	return 0;
}

static void input(unsigned motor, unsigned pin, int level)
{
	Watch *w = &watches[motor][pin];
	w->changed(w->listener, level >= 0, level > 0);
}

static sint32 gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)context;
	line->value = 2 * index + !strcmp(name, "dir-gpios");
	return 0;
}

static sint32 drive(void *context, AthrillDeviceGpioLine line, std_bool high)
{
	(void)context;
	TEST_CHECK(!conducting && line.value < 8);
	unsigned motor = line.value / 2;
	if (levels[line.value] != high && line.value % 2 == 0) {
		std_bool equal = levels[line.value + 1] == high;
		counts[motor] += equal == (motor == 1) ? 1 : -1;
		TEST_CHECK(edge_count[motor] < STEPS * 4);
		edges[motor][edge_count[motor]++] = clock_now;
	}
	levels[line.value] = high;
	return 0;
}

static unsigned duty = 100;
static uint64 change_at = UINT64_MAX;

static std_bool pwm_level(uint64 time)
{
	return time % 100 < (time < change_at ? duty : 73);
}

static sint32 high_time(void *instance, uint32 channel, uint64 from, uint64 to, uint64 *high)
{
	(void)instance;
	TEST_CHECK(channel == 1 && to <= clock_now);
	*high = 0;
	for (uint64 time = from; time < to; time++) {
		*high += pwm_level(time);
	}
	return 0;
}

static sint32 pwm(void *context, const char *name, uint32 index, AthrillDevicePwmChannel *channel)
{
	(void)context;
	TEST_CHECK(!strcmp(name, "pwms") && index < 4);
	static const AthrillDevicePwmProviderOps ops = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops),
		.high_time = high_time, .high_time_at_boundary = high_time
	};
	*channel = (AthrillDevicePwmChannel){ &ops, NULL, 1 };
	return 0;
}

static sint32 provide(void *context, const AthrillDeviceEv3InputOps *ops, void *instance)
{
	(void)context;
	TEST_CHECK(instance == body && ops->abi_minor >= 35 && ops->struct_size >= sizeof(*ops));
	input_ops = ops;
	return 0;
}

static void check_sample(uint64 clock, unsigned step, uint64 next)
{
	AthrillDeviceEv3Sample sample;
	TEST_CHECK(input_ops->sample_at(body, clock, &sample) == 0);
	TEST_CHECK(input_ops->next_change(body, clock) == next);
	TEST_CHECK(input_ops->battery_mv(body) == 9000);
	TEST_CHECK(sample.touch[touch_kind == EV3_SENSOR_TOUCH_2] == step % 2);
	TEST_CHECK(!sample.touch[touch_kind == EV3_SENSOR_TOUCH_1]);
	TEST_CHECK(sample.reflected == step % 100 && sample.ambient == 2);
	TEST_CHECK(sample.red == 0.25 && sample.green == 0.5 && sample.blue == 0.75);
	TEST_CHECK(sample.distance == (step ? 0.25 : INFINITY));
	TEST_CHECK(sample.angle == step && sample.rate == -5);
}

static sint32 connect(std_bool with_input)
{
	static const AthrillDeviceNodeOps node_ops = { .get_u32 = property };
	static const AthrillDeviceNode node = { .ops = &node_ops };
	static const AthrillDeviceTargetOps target = {
		.time_now = now, .time_frequency_hz = frequency, .host_value = host
	};
	static AthrillDeviceResourceOps resources = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources), .get_gpio = gpio, .get_pwm = pwm,
		.watch_gpio_drive = watch, .gpio_drive = drive, .ev3_input_provide = provide
	};
	resources.ev3_input_provide = with_input ? provide : NULL;
	AthrillDeviceCreateArgs create = { &target, NULL, &node };
	AthrillDeviceConnectArgs connect = { &resources, NULL };
	clock_now = 0;
	duty = 100;
	change_at = UINT64_MAX;
	memset(counts, 0, sizeof(counts));
	memset(levels, 0, sizeof(levels));
	memset(edge_count, 0, sizeof(edge_count));
	model = athrill_device_plugin_v1.models[0].ops;
	TEST_CHECK(model->create(&create, &body) == 0);
	input_ops = NULL;
	return model->connect(body, &connect);
}

static void start(void)
{
	TEST_CHECK(connect(TRUE) == 0);
	TEST_CHECK(input_ops);
	check_sample(0, 0, STEP);
	TEST_CHECK(model->reset(body) == 0);
	check_sample(0, 0, STEP);
}

static uint64 tick(void)
{
	AthrillDeviceTickResult result = { 0 };
	TEST_CHECK(model->tick(body, clock_now, &result) == 0);
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.next_event_interval > 0);
	return result.next_event_interval;
}

static void until(uint64 end)
{
	while (clock_now < end) {
		uint64 interval = tick();
		clock_now += interval < end - clock_now ? interval : end - clock_now;
	}
	tick();
}

static void check_command(unsigned step, unsigned motor, double expected, int stop)
{
	Ev3MotorCommandV1 cmd = world.commands[step][motor];
	if (cmd.duty != expected || cmd.stop != stop) {
		fprintf(stderr, "step %u motor %u got %.17g/%d expected %.17g/%d\n",
			step, motor, cmd.duty, cmd.stop, expected, stop);
	}
	TEST_CHECK(cmd.duty == expected && cmd.stop == stop && !cmd.reserved);
}

static void bridge(void)
{
	start();
	input(0, IN1, 0);
	input(1, IN0, 0);
	input(2, IN0, 1);
	input(2, IN1, 1);
	until(STEP);
	check_command(0, 0, 1, EV3_STOP_FLOAT);
	check_command(0, 1, 1, EV3_STOP_FLOAT);
	check_command(0, 2, 0, EV3_STOP_BRAKE);
	check_command(0, 3, 0, EV3_STOP_FLOAT);
	input(0, IN0, 0);
	input(0, IN1, -1);
	input(1, IN0, -1);
	input(1, IN1, 0);
	input(2, IN0, 0);
	input(2, IN1, 0);
	until(2 * STEP);
	check_command(1, 0, -1, EV3_STOP_FLOAT);
	check_command(1, 1, -1, EV3_STOP_FLOAT);
	check_command(1, 2, 0, EV3_STOP_FLOAT);
	duty = 37;
	change_at = 2 * STEP + 1372;
	const int states[][2] = { { -1, 0 }, { 1, -1 }, { -1, -1 }, { 0, -1 }, { 1, 1 }, { 0, 0 } };
	const unsigned times[] = { 0, 301, 714, 1153, 2199, 2730 };
	unsigned clocks[4] = { 0 };
	unsigned on = 0;
	unsigned state = 0;
	for (unsigned i = 0; i < STEP; i++) {
		clock_now = 2 * STEP + i;
		on += pwm_level(clock_now);
		if (state < 6 && i == times[state]) {
			input(0, IN0, states[state][0]);
			input(0, IN1, states[state][1]);
			state++;
		}
		unsigned bits = 0;
		for (unsigned pin = 0; pin < 2; pin++) {
			int level = states[state - 1][pin];
			if (level < 0 ? pwm_level(clock_now) : level) {
				bits |= 1U << pin;
			}
		}
		clocks[bits]++;
	}
	until(3 * STEP);
	check_command(2, 0, ((double)clocks[1] - clocks[2]) / STEP,
		clocks[3] > clocks[0] ? EV3_STOP_BRAKE : EV3_STOP_FLOAT);
	check_command(2, 1, -(double)on / STEP, EV3_STOP_FLOAT);
	check_sample(3 * STEP, 3, 4 * STEP);
	check_sample(2 * STEP - 1, 1, 2 * STEP);
	check_sample(0, 0, STEP);
	model->destroy(body);
}

static void tacho(void)
{
	start();
	const double positions[] = { 0, 0.49, 0.51, 0.49, 0.51, 0.49, 0, -0.51, -0.49, -0.51, 0 };
	unsigned length = sizeof(positions) / sizeof(positions[0]);
	memcpy(world.angle, positions, sizeof(positions));
	for (unsigned i = length; i <= 200; i++) {
		world.angle[i] = world.angle[i - 1] + (i < 100 ? 2.1 : -2.1);
	}
	world.angle[201] = world.angle[200];
	until(STEP);
	TEST_CHECK(!edge_count[0]);
	for (unsigned i = 1; i <= 200; i++) {
		unsigned first = edge_count[0];
		until((i + 1) * STEP);
		int expected = (int)floor(world.angle[i] + 0.5);
		TEST_CHECK(counts[0] == expected && counts[1] == expected && counts[2] == expected);
		TEST_CHECK(!edge_count[3]);
		int from = (int)floor(2 * world.angle[i - 1]);
		int to = (int)floor(2 * world.angle[i]);
		unsigned transitions = (unsigned)abs(to - from);
		for (unsigned j = 0; j < transitions; j++) {
			int phase = from + (to > from ? (int)j + 1 : -(int)j);
			if (phase % 2) {
				TEST_CHECK(edges[0][first++] == i * STEP + STEP * (2 * j + 1) / (2 * transitions));
			}
		}
		TEST_CHECK(first == edge_count[0]);
	}
	model->destroy(body);
}

static void detect(void)
{
	start();
	input(0, DET, 1);
	TEST_CHECK(levels[0]);
	world.angle[1] = 2.2;
	world.angle[2] = 2.2;
	until(2 * STEP);
	TEST_CHECK(levels[0] && edge_count[0] == 1);
	input(0, DET, -1);
	TEST_CHECK(!levels[0] && edge_count[0] == 2);
	model->destroy(body);
}

static void conductor(void)
{
	const AthrillPhysicsModule *physics = athrill_physics_module();
	TEST_CHECK(physics->open(1000000) == 1);
	start();
	TEST_CHECK(physics->ready() == 1);
	input(0, IN1, 0);
	duty = 50;
	for (unsigned i = 1; i <= 10; i++) {
		world.angle[i] = i * 1.1;
		until(i * STEP - 1);
		clock_now++;
		TEST_CHECK(world.steps == i - 1);
		conducting = TRUE;
		physics->work((AthrillSimTime){ i * 1000000ULL });
		conducting = FALSE;
		TEST_CHECK(world.steps == i);
		check_sample(clock_now - 1, i - 1, clock_now);
		check_sample(clock_now, i, clock_now + STEP);
		check_command(i - 1, 0, 0.5, EV3_STOP_FLOAT);
		TEST_CHECK(counts[0] == (int)floor((i - 1) * 1.1 + 0.5));
	}
	model->destroy(body);
	physics->close();
}

static void samples(std_bool with_conductor)
{
	const AthrillPhysicsModule *physics = athrill_physics_module();
	if (with_conductor) {
		TEST_CHECK(physics->open(3000000) == 1);
	}
	start();
	until(3 * STEP);
	if (with_conductor) {
		check_sample(STEP, 0, 2 * STEP);
		conducting = TRUE;
		physics->work((AthrillSimTime){ 3000000 });
		conducting = FALSE;
	}
	for (unsigned i = 0; i <= 3; i++) {
		check_sample(i * STEP, i, (i + 1) * STEP);
		check_sample((i + 1) * STEP - 1, i, (i + 1) * STEP);
	}
	clock_now += 17;
	TEST_CHECK(model->reset(body) == 0);
	check_sample(clock_now, 3, clock_now + STEP);
	until(clock_now + STEP);
	if (with_conductor) {
		conducting = TRUE;
		physics->work((AthrillSimTime){ 4000000 });
		conducting = FALSE;
		physics->close();
	}
	check_sample(clock_now, 4, clock_now + STEP);
	model->destroy(body);
}

static void rejected(std_bool with_input, const char *message)
{
	FILE *log = tmpfile();
	TEST_CHECK(log);
	int saved = dup(fileno(stderr));
	TEST_CHECK(saved >= 0 && dup2(fileno(log), fileno(stderr)) >= 0);
	sint32 result = connect(with_input);
	fflush(stderr);
	TEST_CHECK(dup2(saved, fileno(stderr)) >= 0);
	close(saved);
	TEST_CHECK(result != 0 && !input_ops);
	rewind(log);
	char line[128];
	TEST_CHECK(fgets(line, sizeof(line), log) && strstr(line, message));
	TEST_CHECK(fgetc(log) == EOF);
	fclose(log);
	model->destroy(body);
}

int main(void)
{
	rejected(FALSE, "ev3_input_provide");
	ports[1] = "none";
	rejected(TRUE, "port 2: world touch_2, device tree none");
	ports[1] = "touch_2";
	touch_kind = EV3_SENSOR_NONE;
	rejected(TRUE, "port 2: world none, device tree touch_2");
	touch_kind = EV3_SENSOR_TOUCH_2;
	samples(FALSE);
	samples(TRUE);
	touch_kind = EV3_SENSOR_TOUCH_1;
	ports[1] = "touch_1";
	samples(FALSE);
	samples(TRUE);
	bridge();
	detect();
	conductor();
	uint64 first[STEPS * 4];
	unsigned count = 0;
	for (unsigned run = 0; run < 3; run++) {
		tacho();
		if (!run) {
			count = edge_count[0];
			memcpy(first, edges[0], sizeof(first));
		}
		TEST_CHECK(count == edge_count[0] && !memcmp(first, edges[0], count * sizeof(first[0])));
	}
	return 0;
}
