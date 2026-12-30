/* ADV-SENSOR-HOST-006: which implementation a sensor instance gets.
 *   test_sensor_host_implementations <1|2|3> <library of "one"> <library of "two"> */
#include "hako_sensor_host_runtime.hpp"

#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <initializer_list>
#include <iostream>
#include <sstream>
#include <string>

namespace {

int failures = 0;
std::string scratch;	/* the start of the names of this test's files: CTest runs the tests at the same time */

void check(bool condition, const std::string& what)
{
	if (!condition) {
		std::fprintf(stderr, "FAIL: %s\n", what.c_str());
		++failures;
	}
}

std::string sensor(const std::string& name, const std::string& type, const std::string& implementation)
{
	return "{\"name\": \"" + name + "\", \"type\": \"" + type + "\", \"implementation\": \"" + implementation
		+ "\", \"config\": \"" + scratch + "sensor.json\"}";
}

/* Starts the runtime with this configuration; what it wrote to std::cerr is in errors. */
bool start(SensorHostRuntime& runtime, const std::string& implementations, const std::string& sensors, std::string& errors)
{
	const std::string file = scratch + "sensors.json";
	std::ofstream(file) << "{\"implementations\": {" << implementations << "}, \"sensors\": [" << sensors << "]}\n";
	std::ostringstream captured;
	std::streambuf *previous = std::cerr.rdbuf(captured.rdbuf());
	const bool started = runtime.loadConfiguration(file) && runtime.initialize(1000U, {});
	std::cerr.rdbuf(previous);
	errors = captured.str();
	return started;
}

std::string entry(const std::string& name, const std::string& path)
{
	return "\"" + name + "\": \"" + path + "\"";
}

void checkChosen(const std::string& one, const std::string& two)
{
	SensorHostRuntime runtime;
	for (const char *run : {"first start", "start after a reset"}) {
		std::string errors;
		check(start(runtime, entry("one", one) + ", " + entry("two", two),
			sensor("a", "imu", "two") + ", " + sensor("b", "imu", "built_in") + ", " + sensor("c", "imu", "one"),
			errors), std::string(run) + ": " + errors);
		check(runtime.step(0U, {}, {}), "step");
		runtime.prepare(1000U);
		runtime.latch();
		uint32_t index = 0U;
		for (const float expected : {3.0F, 1.0F, 2.0F}) {
			HakoSensorSample value{};
			HakoGpsSample gps{};
			bool has_gps = false;
			check(runtime.read(index, &value, &gps, &has_gps) && value.acc[0] == expected,
				std::string(run) + ": instance " + std::to_string(index) + " reads "
				+ std::to_string(value.acc[0]));
			index++;
		}
		runtime.cleanup();
	}
}

void checkRefused(const std::string& one)
{
	const struct {
		const char *what;
		std::string implementations;
		std::string sensors;
		std::initializer_list<const char *> expected;
	} cases[] = {
		{"not registered", entry("one", one), sensor("imu0", "imu", "other"),
			{"sensor imu0", "other", "not registered", "built_in", "one"}},
		{"library missing", entry("other", "no-such-library.so"), sensor("imu0", "imu", "other"),
			{"sensor imu0", "other", "no-such-library.so"}},
		{"no adapter of the type", entry("one", one), sensor("mag0", "mag", "one"),
			{"sensor mag0", "one", "has no mag adapter"}},
		{"built in and listed", entry("built_in", one), sensor("imu0", "imu", "built_in"),
			{"built_in"}},
	};
	for (const auto& c : cases) {
		SensorHostRuntime runtime;
		std::string errors;
		check(!start(runtime, c.implementations, c.sensors, errors),
			std::string(c.what) + ": it must not start");
		for (const char *word : c.expected) {
			check(errors.find(word) != std::string::npos, std::string(c.what) + ": \"" + word + "\" is not in: " + errors);
		}
		std::printf("%s: %s", c.what, errors.c_str());
	}
}

void checkUnused()
{
	SensorHostRuntime runtime;
	std::string errors;
	check(start(runtime, entry("other", "no-such-library.so"),
		sensor("imu0", "imu", "built_in"), errors), "it starts: " + errors);
}

}  // namespace

int main(int argc, char **argv)
{
	if (argc != 4) {
		std::fprintf(stderr, "usage: %s <1|2|3> <library of one> <library of two>\n", argv[0]);
		return 2;
	}
	scratch = std::string("sensor-host-006-") + argv[1] + "-";
	std::ofstream(scratch + "sensor.json") << "{}\n";	/* the made-up sensors do not read it */
	switch (std::atoi(argv[1])) {
	case 1: checkChosen(argv[2], argv[3]); break;
	case 2: checkRefused(argv[2]); break;
	default: checkUnused(); break;
	}
	return failures == 0 ? 0 : 1;
}
