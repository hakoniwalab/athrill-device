/*
 * The LiDAR of the Gazebo link, 2D and 3D, against distances worked out from the obstacles' places:
 *   hako_sensor_gz_lidar_test <libhako_sensor_device_gz> <PX4 gazebo models directory> <work directory>
 *     [<hakoniwa_gazebo_sensors>]
 * The last one is the library of hakoniwa-sensor-adapter-gazebo, which has the rays, for a device built without it.
 * The vehicle stands on the ground, level and at the origin, with boxes around it; one of
 * them is turned. The expected distance of a ray is that to the nearest box or the ground.
 * SPDX-License-Identifier: MIT
 */
#include "gz_device_host.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <memory>
#include <vector>

namespace {

constexpr double radian = 3.14159265358979323846 / 180.0;
constexpr double sensor_x = 0.10;
constexpr double sensor_y = -0.05;
constexpr double min_range = 0.1;
constexpr double max_range = 30.0;
constexpr double box_height = 3.0;

struct Box {
	double x;
	double y;
	double size_x;
	double size_y;
	double yaw_deg;
};

const std::vector<Box> boxes = {
	{5.0, 0.0, 0.2, 4.0, 0.0},	/* ahead: its face is at x = 4.9 */
	{0.0, 3.0, 6.0, 0.2, 0.0},	/* left */
	{2.0, -4.0, 1.0, 1.0, 30.0},	/* right, turned */
	{-40.0, 0.0, 0.2, 80.0, 0.0},	/* behind, out of range */
};

struct Sensor {
	uint32_t samples;
	uint32_t channels;
	double min_elevation_deg;
	double max_elevation_deg;
};

constexpr Sensor flat{1081U, 1U, 0.0, 0.0};
constexpr Sensor spatial{1800U, 16U, -15.0, 15.0};

/* The distance from the sensor along a ray to a box that stands on the ground; infinity: no hit. */
double distance_to(const Box& box, double sensor_height, double angle, double elevation)
{
	const double yaw = box.yaw_deg * radian;
	const double dx = sensor_x - box.x;
	const double dy = sensor_y - box.y;
	const double start[3] = {std::cos(yaw) * dx + std::sin(yaw) * dy, -std::sin(yaw) * dx + std::cos(yaw) * dy,
		sensor_height - box_height / 2.0};
	const double direction[3] = {std::cos(elevation) * std::cos(angle - yaw), std::cos(elevation) * std::sin(angle - yaw),
		std::sin(elevation)};
	const double half[3] = {box.size_x / 2.0, box.size_y / 2.0, box_height / 2.0};
	double enter = 0.0;
	double leave = std::numeric_limits<double>::infinity();
	for (int axis = 0; axis < 3; axis++) {
		const double a = (-half[axis] - start[axis]) / direction[axis];
		const double b = (half[axis] - start[axis]) / direction[axis];
		enter = std::max(enter, std::min(a, b));
		leave = std::min(leave, std::max(a, b));
	}
	return enter <= leave ? enter : std::numeric_limits<double>::infinity();
}

double expected_distance(double sensor_height, double angle, double elevation)
{
	double nearest = std::numeric_limits<double>::infinity();
	if (elevation < 0.0) {
		nearest = sensor_height / -std::sin(elevation);
	}
	for (const Box& box : boxes) {
		nearest = std::min(nearest, distance_to(box, sensor_height, angle, elevation));
	}
	return nearest < max_range + 0.5 ? nearest : std::numeric_limits<double>::infinity();
}

bool is_about(double measured, double expected)
{
	return std::isinf(measured) || std::isinf(expected) ? measured == expected : std::fabs(measured - expected) < 0.05;
}

/* The world and, next to it, the sensors with the LiDAR */
bool write_configuration(const std::string& directory, const std::string& models, const std::string& rays,
	const Sensor& sensor)
{
	std::ofstream world(directory + "/gz-lidar-test.json");
	world << "{\"resourcePath\": \"" << models << "\", \"rayStartM\": " << min_range << ", \"obstacles\": [";
	for (size_t i = 0; i < boxes.size(); i++) {
		const Box& b = boxes[i];
		world << (i == 0 ? "" : ", ") << "{\"center\": [" << b.x << ", " << b.y << ", 1.5], \"size\": [" << b.size_x
			<< ", " << b.size_y << ", 3.0], \"yawDeg\": " << b.yaw_deg << "}";
	}
	world << "]}\n";
	std::ofstream lidar(directory + "/gz-lidar-test-lidar.json");
	lidar.precision(17);
	lidar << "{\"type\": \"lidar\", \"update_rate\": 20, \"scan_mode\": \"instant\", \"scan\": {\"horizontal\": {\"samples\": "
		<< sensor.samples << ", \"min_angle\": " << -135.0 * radian << ", \"max_angle\": " << 135.0 * radian
		<< "}, \"vertical\": {\"samples\": " << sensor.channels << ", \"min_angle\": " << sensor.min_elevation_deg * radian
		<< ", \"max_angle\": " << sensor.max_elevation_deg * radian << "}}, \"range\": {\"min\": " << min_range
		<< ", \"max\": " << max_range << "}}\n";
	/* the mount is in FRD */
	std::ofstream sensors(directory + "/gz-lidar-test-sensors.json");
	sensors << "{" << (rays.empty() ? std::string() : "\"implementations\": {\"gazebo\": \"" + rays + "\"}, ")
		<< "\"sensors\": [{\"name\": \"lidar\", \"type\": \"lidar\", \"implementation\": \"reference\", \"config\":"
		" \"gz-lidar-test-lidar.json\", \"mount\": {\"positionM\": [" << sensor_x << ", " << -sensor_y << ", -0.3]}}]}\n";
	return world.good() && lidar.good() && sensors.good();
}

/* The vehicle's height is not in the scan: the ground's own distances give the sensor's height. */
double sensor_height(const AthrillDeviceRangeScan& scan, const std::vector<float>& ranges)
{
	std::vector<double> heights;
	if (scan.vertical_count == 1U) {
		return 0.5;		/* no ray leaves the plane, so any height below the boxes' will do */
	}
	for (uint32_t i = 0; i < scan.horizontal_count; i++) {
		if (std::isfinite(ranges[i])) {
			heights.push_back(static_cast<double>(ranges[i]) * -std::sin(static_cast<double>(scan.vertical_angle_min)));
		}
	}
	std::sort(heights.begin(), heights.end());
	return heights.empty() ? 0.0 : heights[heights.size() / 2U];
}

void check_scan(const AthrillDeviceRangeScan& scan, const std::vector<float>& ranges)
{
	const double height = sensor_height(scan, ranges);
	double largest = 0.0;
	int hits = 0;
	int misses = 0;
	int edges = 0;
	int wrong = 0;
	int close = 0;
	for (uint32_t i = 0; i < scan.horizontal_count * scan.vertical_count; i++) {
		const double angle = static_cast<double>(scan.angle_min)
			+ static_cast<double>(scan.angle_increment) * (i % scan.horizontal_count);
		const double elevation = static_cast<double>(scan.vertical_angle_min)
			+ static_cast<double>(scan.vertical_angle_increment) * (i / scan.horizontal_count);
		const double expected = expected_distance(height, angle, elevation);
		const double measured = static_cast<double>(ranges[i]);
		if (std::fabs(expected - max_range) < 0.5) {
			continue;	/* at the end of the range either answer is right */
		}
		if (!is_about(measured, expected)) {
			/* Bullet rounds the edges of a box, and a ray that grazes one may even end behind it */
			const double near_by = 5.0 * static_cast<double>(scan.angle_increment);
			const double rise = static_cast<double>(scan.vertical_angle_increment) / 10.0;
			const bool grazes = !is_about(expected_distance(height, angle - near_by, elevation), expected)
				|| !is_about(expected_distance(height, angle + near_by, elevation), expected)
				|| !is_about(expected_distance(height, angle, elevation - rise), expected)
				|| !is_about(expected_distance(height, angle, elevation + rise), expected);
			edges += grazes ? 1 : 0;
			wrong += grazes ? 0 : 1;
			continue;
		}
		if (std::isinf(expected)) {
			misses++;
			continue;
		}
		hits++;
		largest = std::max(largest, std::fabs(measured - expected));
		close += std::fabs(measured - expected) < 0.0001 ? 1 : 0;
	}
	std::printf("sensor at %.4f m: ", height);
	std::printf("%d rays hit (%d right to 0.1 mm), %d met nothing, %d at an edge; largest difference %.6f m\n",
		hits, close, misses, edges, largest);
	/* Bullet's ray casting is iterative: a few rays end some millimetres early, and more on the ground's large boxes */
	check(scan.vertical_count > 1U || close * 100 >= hits * 99, "99 % of a 2D LiDAR's distances are right to 0.1 mm");
	check(largest < (scan.vertical_count > 1U ? 0.02 : 0.01), "every distance is right to 10 mm, on the ground to 20 mm");
	check(wrong == 0 && edges * 100 < hits, "no box is missed or seen where there is none");
}

/* Another machine of the process, with no more than a node for the LiDAR */
struct Reader {
	const AthrillDeviceRangeScanOps *ops{nullptr};
	void *source{nullptr};
	void *instance{nullptr};
	const AthrillDeviceModelOps& model;

	explicit Reader(const AthrillDeviceModelOps& instance_model) : model(instance_model) {}
	~Reader()
	{
		if (instance != nullptr) {
			model.destroy(instance);
		}
	}
	bool connect(const char *path)
	{
		AthrillDeviceNode node{};
		AthrillDeviceResourceOps resources{};
		node.path = path;
		resources.struct_size = sizeof(resources);
		resources.range_scan_provide = [](void *context, const AthrillDeviceRangeScanOps *offered, void *offered_by) -> sint32 {
			static_cast<Reader *>(context)->ops = offered;
			static_cast<Reader *>(context)->source = offered_by;
			return 0;
		};
		const AthrillDeviceTargetOps target = targetOps();
		const AthrillDeviceCreateArgs create{&target, this, &node};
		const AthrillDeviceConnectArgs args{&resources, this};
		return model.create(&create, &instance) == 0 && model.connect(instance, &args) == 0 && ops != nullptr;
	}
};

/* A vehicle with this LiDAR stands on the ground for a second. */
void check_sensor(const AthrillDeviceModelOps& ops, const AthrillDeviceModelOps& instance_model, char *argv[], const Sensor& sensor)
{
	const std::string directory = argv[3];
	Settings settings{
		{"HAKO_AIRCRAFT_CONFIG_PATH", directory + "/gz-lidar-test.json"},
		{"HAKO_SENSOR_DEVICE_SENSORS", directory + "/gz-lidar-test-sensors.json"},
		{"HAKO_AIRCRAFT_PHYSICS_STEP_USEC", "500"},
	};
	const AthrillDeviceTargetOps target = targetOps();
	const AthrillDeviceCreateArgs args{&target, &settings, nullptr};
	const uint32_t rays = sensor.samples * sensor.channels;
	std::vector<float> ranges(rays);
	AthrillDeviceRangeScan scan{};
	void *vehicle = nullptr;
	Reader early(instance_model);
	Reader other(instance_model);
	Reader reader(instance_model);
	const auto read = [&](uint64_t sequence, uint32_t capacity) {
		return reader.ops->range_scan(reader.source, sequence, &scan, ranges.data(), capacity);
	};

	check(write_configuration(directory, argv[2], argv[4] != nullptr ? argv[4] : "", sensor), "writes the configuration");
	check(!early.connect("/world/lidar"), "there is no LiDAR without a vehicle");
	check(ops.create(&args, &vehicle) == 0 && vehicle != nullptr, "creates the vehicle");
	if (vehicle == nullptr) {
		return;
	}
	check(!other.connect("/world/sonar"), "another name is refused");
	check(reader.connect("/world/lidar"), "another machine finds the LiDAR by its name");
	if (reader.ops == nullptr) {
		ops.destroy(vehicle);
		return;
	}
	check(read(0U, rays) == 0, "the first scan is not there yet");
	check(ops.reset(vehicle) == 0 && runs(ops, vehicle, 0U, 1010000U), "the vehicle runs for a second");
	check(read(0U, rays) == -1, "an old scan is gone");
	check(read(20U, rays) == 0, "20 scans in a second");
	check(read(19U, rays - 1U) == -1, "no scan without room for it");
	check(read(19U, rays) == 1 && scan.sequence == 19U && scan.sample_time_ns == 1000000000U && scan.horizontal_count == sensor.samples
		&& scan.vertical_count == sensor.channels, "the last scan has its number, time and size");
	check_scan(scan, ranges);
	ops.destroy(vehicle);
	check(read(19U, rays) == -1, "no scan once the vehicle is gone");
}

}  // namespace

int main(int argc, char *argv[])
{
	if (argc != 4 && argc != 5) {
		std::fprintf(stderr, "usage: %s <libhako_sensor_device_gz> <models> <work directory> [<hakoniwa_gazebo_sensors>]\n", argv[0]);
		return 2;
	}
	void *library = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
	if (library == nullptr) {
		std::fprintf(stderr, "%s\n", dlerror());
		return 2;
	}
	const auto *plugin = static_cast<const AthrillDevicePlugin *>(dlsym(library, "athrill_device_plugin_v1"));
	const AthrillDeviceModelOps *instance_model = nullptr;
	for (uint32 i = 0; plugin != nullptr && i < plugin->model_count; i++) {
		if (std::string(plugin->models[i].compatibles[0]) == "hakoniwa,sensor-instance") {
			instance_model = plugin->models[i].ops;
		}
	}
	if (instance_model == nullptr) {
		std::fprintf(stderr, "the plugin is missing\n");
		return 2;
	}
	check_sensor(*plugin->models[0].ops, *instance_model, argv, flat);
	check_sensor(*plugin->models[0].ops, *instance_model, argv, spatial);

	std::printf("%d failure(s)\n", failures);
	return failures == 0 ? 0 : 1;
}
