/* SPDX-License-Identifier: MIT */
#include "body_fixture.h"
#include "athrill_physics.h"
#include "../test_check.h"

#include <string.h>
#ifdef _WIN32
#include <windows.h>
static DWORD cpu;
#else
#include <pthread.h>
#include <time.h>
#include <unistd.h>
static pthread_t cpu;
#endif

const AthrillPhysicsModule *athrill_physics_module(void);

static unsigned run;

static void delay(unsigned milliseconds)
{
#ifdef _WIN32
	TEST_CHECK(GetCurrentThreadId() != cpu);
	Sleep(milliseconds);
#else
	TEST_CHECK(!pthread_equal(pthread_self(), cpu));
	struct timespec duration = { 0, milliseconds * 1000000L };
	TEST_CHECK(nanosleep(&duration, NULL) == 0);
#endif
}

static int32_t moving_step(unsigned step)
{
	if (parallel[0] == '1') {
		delay((step + run) % 3);
	}
	world.angle[step + 1] = (step + 1) * 1.1;
	return HAKO_ROBOT_RUNTIME_OK;
}

static void check_coast(unsigned step)
{
	for (unsigned motor = 0; motor < 3; motor++) {
		check_command(step, motor, 0, 1);
	}
}

static void records(void)
{
	const unsigned pwm[] = { 100, 50, 0, 25, 75, 100, 0, 50 };
	char path[] = TEST_TMP_DIR "/ev3-parallel-XXXXXX";
	int fd = mkstemp(path);
	TEST_CHECK(fd >= 0);
	close(fd);
	trace = path;
	runtime_send = "1";
	fake_step_hook = moving_step;
	char reference[4096], data[4096];
	uint64 synchronous_edges[32];
	unsigned count = 0;
	for (run = 0; run <= 3; run++) {
		parallel = run ? "1" : "0";
		start();
		input(0, IN1, 0);
		input(1, IN0, 1);
		input(1, IN1, 1);
		input(2, IN0, 0);
		input(2, IN1, 0);
		for (unsigned i = 0; i < sizeof(pwm) / sizeof(pwm[0]); i++) {
			duty = pwm[i];
			uint64 boundary = (i + 1) * STEP;
			until(boundary - 1);
			check_sample(boundary - 1, i, boundary);
			check_sample(boundary, i, boundary + STEP);
			until(boundary);
			check_sample(boundary, i + 1, boundary + STEP);
			check_sample(boundary - 1, i, boundary);
		}
		model->destroy(body);
		TEST_CHECK(world.steps == 8 + (run != 0) && world.sent == world.steps);
		if (run) {
			check_coast(0);
		}
		for (unsigned i = 0; i < 8; i++) {
			unsigned step = i + (run != 0);
			check_command(step, 0, pwm[i] / 100.0, 1 - pwm[i] / 100.0);
			check_command(step, 1, 0, 0);
			check_command(step, 2, 0, 1);
		}
		if (!run) {
			count = edge_count[0];
			TEST_CHECK(count > 0 && count <= 32);
			memcpy(synchronous_edges, edges[0], count * sizeof(uint64));
		}
		TEST_CHECK(edge_count[0] == count && !memcmp(synchronous_edges, edges[0], count * sizeof(uint64)));
		FILE *file = fopen(path, "r");
		TEST_CHECK(file);
		size_t bytes = fread(data, 1, sizeof(data) - 1, file);
		TEST_CHECK(feof(file));
		fclose(file);
		data[bytes] = 0;
		if (run == 1) {
			TEST_CHECK(strstr(data, "\n1000,0,0,1,2,") && strstr(data, "\n2000,1,0,0,"));
			memcpy(reference, data, bytes + 1);
		} else if (run > 1) {
			TEST_CHECK(!strcmp(data, reference));
		}
	}
	remove(path);
	trace = runtime_send = NULL;
}

static int32_t slow_step(unsigned step)
{
	(void)step;
	delay(2);
	return HAKO_ROBOT_RUNTIME_OK;
}

static void lifecycle(void)
{
	fake_step_hook = slow_step;
	start();
	input(0, IN1, 0);
	until(17);
	reset_step = 1;
	TEST_CHECK(model->reset(body) == 0);
	check_sample(clock_now, 1, clock_now + STEP);
	until(clock_now + STEP);
	check_sample(clock_now, 2, clock_now + STEP);
	model->destroy(body);
	TEST_CHECK(world.steps == 3);
	check_coast(0);
	check_coast(1);
	check_command(2, 0, 1, 0);
}

static int32_t fail_step(unsigned step)
{
	return step == 1 ? HAKO_ROBOT_RUNTIME_ERROR : HAKO_ROBOT_RUNTIME_OK;
}

static void failure(void)
{
	fake_step_hook = fail_step;
	FILE *log = tmpfile();
	TEST_CHECK(log);
	int saved = dup(fileno(stderr));
	TEST_CHECK(saved >= 0 && dup2(fileno(log), fileno(stderr)) >= 0);
	start();
	until(2 * STEP - 1);
	check_sample(2 * STEP, 1, 3 * STEP);
	fflush(stderr);
	TEST_CHECK(ftell(log) == 0);
	AthrillDeviceTickResult result = { 0 };
	clock_now++;
	TEST_CHECK(model->tick(body, clock_now, &result) != 0);
	TEST_CHECK(model->tick(body, clock_now + STEP, &result) != 0);
	check_sample(clock_now, 1, 3 * STEP);
	model->destroy(body);
	TEST_CHECK(world.steps == 1);
	fflush(stderr);
	TEST_CHECK(dup2(saved, fileno(stderr)) >= 0);
	close(saved);
	rewind(log);
	char line[128];
	TEST_CHECK(fgets(line, sizeof(line), log));
	TEST_CHECK(!strcmp(line, "ev3-body: Robot Runtime: unknown or incompatible port\n"));
	TEST_CHECK(fgetc(log) == EOF);
	fclose(log);
}

void test_parallel(void)
{
#ifdef _WIN32
	cpu = GetCurrentThreadId();
#else
	cpu = pthread_self();
#endif
	parallel = "2";
	rejected(TRUE, "DEVICE_CONFIG_ROBOT_RUNTIME_PARALLEL");
	parallel = "";
	rejected(TRUE, "DEVICE_CONFIG_ROBOT_RUNTIME_PARALLEL");
	parallel = "1";
	const AthrillPhysicsModule *physics = athrill_physics_module();
	TEST_CHECK(physics->open(1000000) == 1);
	rejected(TRUE, "--physics");
	physics->close();
	records();
	lifecycle();
	failure();
}
