/* SPDX-License-Identifier: MIT */
#include "athrill_device_if.h"
#include "ev3/body_fixture.h"
#include "athrill_physics.h"
#include "raspimouse_world.h"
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

static const AthrillDeviceEv3InputOps *input_ops;
static const char *ports[] = { "ultrasonic=sonar", "touch=bumper", "colour=camera", "gyro=imu" };
static const char *motors[] = { "large=left", "medium=middle", "large=right", NULL };
static const char *manifest = "fake.json", *battery = "9000", *commands, *pose;
const char *parallel, *runtime_send, *trace;
unsigned reset_step;
const AthrillDeviceModelOps *model;
void *body;
uint64 clock_now;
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
	const char *keys[] = { "DEVICE_CONFIG_EV3_MANIFEST", "DEVICE_CONFIG_EV3_BATTERY_MV",
		"DEVICE_CONFIG_ROBOT_RUNTIME_COMMANDS", "DEVICE_CONFIG_ROBOT_RUNTIME_SEND",
		"DEVICE_CONFIG_EV3_TRACE_FILE", "DEVICE_CONFIG_EV3_BODY", "DEVICE_CONFIG_ROBOT_RUNTIME_PARALLEL" };
	const char *settings[] = { manifest, battery, commands, runtime_send, trace, pose, parallel };
	for (unsigned i = 0; i < sizeof(keys) / sizeof(keys[0]); i++) {
		if (!strcmp(name, keys[i]) && settings[i]) {
			*value = settings[i];
			return 0;
		}
	}
	for (unsigned i = 0; i < 4; i++) {
		char key[32];
		snprintf(key, sizeof(key), "DEVICE_CONFIG_EV3_MOTOR_%c", 'A' + i);
		if (!strcmp(name, key) && motors[i]) {
			*value = motors[i];
			return 0;
		}
		snprintf(key, sizeof(key), "DEVICE_CONFIG_EV3_SENSOR_%u", i + 1);
		if (!strcmp(name, key) && ports[i]) {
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
uint64 edges[4][STEPS * 4];
unsigned edge_count[4];

static sint32 watch(void *context, const char *name, uint32 index,
	void (*changed)(void *, std_bool, std_bool), void *listener)
{
	(void)context;
	unsigned pin = !strcmp(name, "in0-gpios") ? IN0 : !strcmp(name, "in1-gpios") ? IN1 : DET;
	watches[index][pin] = (Watch){ changed, listener };
	changed(listener, FALSE, FALSE);
	return 0;
}

void input(unsigned motor, unsigned pin, int level)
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

unsigned duty = 100;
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

void check_sample(uint64 clock, unsigned step, uint64 next)
{
	AthrillDeviceEv3Sample sample;
	TEST_CHECK(input_ops->sample_at(body, clock, &sample) == 0);
	TEST_CHECK(input_ops->next_change(body, clock) == next);
	TEST_CHECK(input_ops->battery_mv(body) == 9000);
	TEST_CHECK(sample.touch[0] == step % 2 && !sample.touch[1]);
	double red = step ? ((step - 1) / 2 * 2 + 1) % 100 / 255.0 : 0;
	TEST_CHECK(sample.reflected == 100 * red && sample.ambient == 0);
	TEST_CHECK(sample.red == red && sample.green == (step ? 0.2 : 0) && sample.blue == (step ? 0.6 : 0));
	double distance = step == 2 ? 2.55 : step && (step == 1 || step > 5) ? 0.25 : INFINITY;
	TEST_CHECK(sample.distance == distance);
	unsigned measured = step / 2 * 2;
	double angle = measured > reset_step ? (measured - reset_step) * 0.18 : 0;
	TEST_CHECK(fabs(sample.angle - angle) < 1e-8);
	TEST_CHECK(sample.rate == (step ? 180 : 0));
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
	input_ops = NULL;
	body = NULL;
	reset_step = 0;
	if (model->create(&create, &body) != 0) {
		return -1;
	}
	return model->connect(body, &connect);
}

void start(void)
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

void until(uint64 end)
{
	while (clock_now < end) {
		uint64 interval = tick();
		clock_now += interval < end - clock_now ? interval : end - clock_now;
	}
	tick();
}

void check_command(unsigned step, unsigned motor, double duty, double coast)
{
	double rpm = motor == 1 ? 260 : 175;
	double current_ratio = motor == 1 ? 0.080 / 0.8 : 0.060 / 1.8;
	double voltage = battery ? 9 : 8;
	double target = duty * voltage * rpm * (2 * 3.14159265358979323846 / 60) /
		(9 * (1 - current_ratio)) + coast * (2 + motor + step);
	TEST_CHECK(fabs(world.targets[step][motor] - target) < 1e-12);
}

static void bridge(void)
{
	start();
	input(0, IN1, 0);
	input(1, IN0, 0);
	input(2, IN0, 1);
	input(2, IN1, 1);
	until(STEP);
	check_command(0, 0, 1, 0);
	check_command(0, 1, 1, 0);
	check_command(0, 2, 0, 0);
	TEST_CHECK(!edge_count[3]);
	input(0, IN0, 0);
	input(0, IN1, -1);
	input(1, IN0, -1);
	input(1, IN1, 0);
	input(2, IN0, 0);
	input(2, IN1, 0);
	until(2 * STEP);
	check_command(1, 0, -1, 0);
	check_command(1, 1, -1, 0);
	check_command(1, 2, 0, 1);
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
		(double)clocks[0] / STEP);
	check_command(2, 1, -(double)on / STEP, (double)(STEP - on) / STEP);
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
		check_command(i - 1, 0, 0.5, 0.5);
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
	reset_step = 3;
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

void rejected(std_bool with_input, const char *message)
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
	if (body) {
		model->destroy(body);
	}
}

static void invalid_settings(void)
{
	rejected(FALSE, "ev3_input_provide");
	const char *invalid[] = { "none", "touch_1", "touch_2", "touch", "touch=", "touch=one=two", "other=bumper" };
	for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); i++) {
		ports[1] = invalid[i];
		rejected(TRUE, "DEVICE_CONFIG_EV3_SENSOR_2");
	}
	ports[1] = "touch=missing";
	rejected(TRUE, "port 2");
	ports[1] = "touch=sonar";
	rejected(TRUE, "port 2");
	ports[1] = "touch=bumper";
	motors[0] = "large";
	rejected(TRUE, "DEVICE_CONFIG_EV3_MOTOR_A");
	motors[0] = "large=missing";
	rejected(TRUE, "missing");
	motors[0] = "large=arm";
	rejected(TRUE, "velocity actuator");
	motors[0] = "large=left";
	pose = "missing";
	rejected(TRUE, "unknown body");
	pose = NULL;
	battery = "-1";
	rejected(TRUE, "BATTERY_MV");
	battery = "9000";
	manifest = NULL;
	rejected(TRUE, "EV3_MANIFEST");
	manifest = "bad.json";
	runtime_send = "1";
	rejected(TRUE, "missing endpoint");
	manifest = "fake.json";
	runtime_send = "missing.json";
	rejected(TRUE, "ROBOT_RUNTIME_SEND: cannot send with missing.json");
	runtime_send = NULL;
	const char *bad[] = { "", "1:arm:position:1,", "0:arm:position:1,,1:arm:position:1",
		"1:arm:position:1,0:arm:position:2", "0:unknown:position:1", "0:arm:velocity:1",
		"0:arm:other:1", "-1:arm:position:1", "0:arm:position:NaN", "0:arm:position:1x",
		"0:arm:position:", "0::effort:1", "18446744073709552:arm:position:1" };
	for (unsigned i = 0; i < sizeof(bad) / sizeof(bad[0]); i++) {
		commands = bad[i];
		rejected(TRUE, "ROBOT_RUNTIME_COMMANDS");
	}
	commands = NULL;
}

static void history(void)
{
	start();
	until(6000 * STEP);
	check_sample(6000 * STEP, 6000, 6001 * STEP);
	check_sample(5000 * STEP, 5000, 5001 * STEP);
	AthrillDeviceEv3Sample sample;
	TEST_CHECK(input_ops->sample_at(body, 0, &sample) != 0);
	TEST_CHECK(input_ops->sample_at(body, 4998 * STEP, &sample) != 0);
	check_sample(4999 * STEP, 4999, 5000 * STEP);
	model->destroy(body);
}

static void time_modes(void)
{
	char path[] = TEST_TMP_DIR "/ev3-trace-XXXXXX";
	int fd = mkstemp(path);
	TEST_CHECK(fd >= 0);
	close(fd);
	trace = path;
	pose = "chassis";
	commands = "0:arm:position:-2,1:load:effort:1.25,1:arm:position:3,4:left:velocity:6";
	const AthrillPhysicsModule *physics = athrill_physics_module();
	char first[4096], second[4096];
	size_t length = 0;
	const char *destinations[] = { "0", "1", "window/other.json" };
	for (unsigned mode = 0; mode < 3; mode++) {
		if (mode) {
			TEST_CHECK(physics->open(3000000) == 1);
		}
		runtime_send = destinations[mode];
		start();
		input(0, IN1, 0);
		duty = 37;
		for (unsigned i = 1; i <= 6; i++) {
			until(i * STEP);
			if (mode && i % 3 == 0) {
				conducting = TRUE;
				physics->work((AthrillSimTime){ i * 1000000ULL });
				conducting = FALSE;
			}
		}
		for (unsigned i = 1; i <= 6; i++) {
			check_sample(i * STEP, i, (i + 1) * STEP);
			TEST_CHECK(world.position[i - 1] == (i == 1 ? -2 : 3));
			TEST_CHECK(world.effort[i - 1] == (i == 1 ? 0 : 1.25));
			if (i != 5) {
				check_command(i - 1, 0, 0.37, 0.63);
			}
		}
		TEST_CHECK(world.targets[4][0] == 6 && world.writes == 3 && world.sent == (mode ? 6 : 0));
		TEST_CHECK(!strcmp(world.destination, mode == 0 ? "" : mode == 1 ? manifest : runtime_send));
		model->destroy(body);
		physics->close();
		FILE *file = fopen(path, "r");
		TEST_CHECK(file);
		char *data = mode ? second : first;
		size_t bytes = fread(data, 1, sizeof(first) - 1, file);
		TEST_CHECK(feof(file));
		fclose(file);
		data[bytes] = 0;
		TEST_CHECK(strstr(data, "A_duty,A_brake,A_coast,A_target_rad_s,A_angle_rad,A_speed_rad_s"));
		TEST_CHECK(strstr(data, "1_distance_m,2_pressed,3_reflected,3_ambient,3_red,3_green,3_blue"));
		TEST_CHECK(strstr(data, ",1,2,3,0,0,0\n"));
		if (mode) {
			TEST_CHECK(bytes == length && !memcmp(first, second, bytes));
		}
		length = bytes;
	}
	remove(path);
	trace = pose = commands = runtime_send = NULL;
}

static void two_touches(void)
{
	ports[0] = "touch=rear";
	ports[1] = "touch=bumper";
	battery = NULL;
	TEST_CHECK(connect(TRUE) == 0 && model->reset(body) == 0);
	TEST_CHECK(input_ops->battery_mv(body) == 8000);
	input(0, IN1, 0);
	until(STEP);
	check_command(0, 0, 1, 0);
	AthrillDeviceEv3Sample sample;
	TEST_CHECK(input_ops->sample_at(body, STEP, &sample) == 0);
	TEST_CHECK(!sample.touch[0] && sample.touch[1]);
	model->destroy(body);
	ports[0] = "ultrasonic=sonar";
	battery = "9000";
}

static sint32 mouse_host(void *target, const char *name, const char **value)
{
	if (!strcmp(name, "DEVICE_CONFIG_RASPIMOUSE_MANIFEST")) {
		*value = "fake.json";
	} else if (!strcmp(name, "DEVICE_CONFIG_RASPIMOUSE_TRACE_FILE")) {
		*value = trace;
	} else {
		return host(target, name, value);
	}
	return 0;
}

static void mouse_trace(void)
{
	char path[] = TEST_TMP_DIR "/mouse-trace-XXXXXX";
	int fd = mkstemp(path);
	TEST_CHECK(fd >= 0);
	close(fd);
	trace = path;
	commands = "0:arm:position:2";
	runtime_send = "1";
	AthrillDeviceTargetOps ops = { .host_value = mouse_host };
	RaspimouseWorld *mouse = raspimouse_world_open(&ops, NULL);
	TEST_CHECK(mouse);
	const double speeds[] = { 1.25, -2 };
	TEST_CHECK(raspimouse_world_step(mouse, speeds) == 0);
	TEST_CHECK(world.position[0] == 2 && world.sent == 1);
	raspimouse_world_close(mouse);
	FILE *file = fopen(path, "r");
	TEST_CHECK(file);
	char data[512];
	size_t bytes = fread(data, 1, sizeof(data) - 1, file);
	data[bytes] = 0;
	fclose(file);
	remove(path);
	TEST_CHECK(!strcmp(data, "time_usec,left_command_rad_s,right_command_rad_s,left_wheel_rad,right_wheel_rad,"
		"x_m,y_m,yaw_rad,left_m,left_front_m,right_front_m,right_m\n"
		"1000,1.25,-2,0,0,0,0,0,inf,inf,inf,inf\n"));
	trace = commands = runtime_send = NULL;
}

int main(int argc, char **argv)
{
	if (argc == 2 && !strcmp(argv[1], "parallel")) {
		test_parallel();
		return 0;
	}
	mouse_trace();
	invalid_settings();
	samples(FALSE);
	samples(TRUE);
	two_touches();
	time_modes();
	history();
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
