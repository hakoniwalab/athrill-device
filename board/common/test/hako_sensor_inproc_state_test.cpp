/* Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT */
#include "athrill_device_if.h"
#include "athrill_physics.h"

#include <algorithm>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

extern "C" {
#ifdef _WIN32
__declspec(dllimport)
#endif
extern const AthrillDevicePlugin athrill_device_plugin_v1;
const AthrillPhysicsModule *athrill_physics_module(void);
void athrill_physics_state(const AthrillStateParts *parts);
}

namespace {
constexpr uint64 clocks_per_usec = 200;
constexpr uint64 never = UINT64_MAX;

void require(bool ok, const char *reason)
{
	if (!ok) {
		throw std::runtime_error(reason);
	}
}

uint64 number(const std::string& text)
{
	size_t used;
	auto n = std::stoull(text, &used);
	require(used == text.size() && n < never / clocks_per_usec, "invalid time");
	return n;
}

uint64 digest(const std::string& data)
{
	uint64 result = 14695981039346656037ULL;
	for (unsigned char byte : data) {
		result = (result ^ byte) * 1099511628211ULL;
	}
	return result;
}

/* Each part has its own size. CHECK must finish the whole file before LOAD starts. */
struct File {
	std::string data;
	size_t pos = 0, limit = 0, size_at = 0;
	bool failed = false;
	AthrillStateParts parts{};
	AthrillStateIo io{};

	static void refuse(void *context, const char *reason)
	{
		auto& file = *static_cast<File *>(context);
		file.failed = true;
		std::cerr << reason << '\n';
	}

	static void own_setting(void *, const char *) {}

	static void reject(void *context, const char *kind, const char *name, const char *reason)
	{
		std::cerr << kind << " " << name << " ";
		refuse(context, reason);
	}

	void transfer(void *field, uint64 size)
	{
		if (failed || parts.mode == ATHRILL_STATE_ASK || size == 0) {
			return;
		}
		if (parts.mode == ATHRILL_STATE_SAVE) {
			data.append(static_cast<const char *>(field), size);
		} else if (size > limit - pos) {
			refuse(this, "short snapshot part");
		} else {
			if (parts.mode == ATHRILL_STATE_LOAD && field) {
				std::memcpy(field, data.data() + pos, size);
			}
			pos += size;
		}
	}

	static void bytes(void *context, const char *, void *field, uint64 size)
	{
		static_cast<File *>(context)->transfer(field, size);
	}

	static uint64 value(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
	{
		auto& file = *static_cast<File *>(context);
		static const size_t widths[] = {1, 2, 4, 8, 4, 8, 4, 8, 1};
		size_t width = widths[type];
		uint64 bits = 0;
		if (file.failed) {
			return 0;
		}
		if (file.parts.mode == ATHRILL_STATE_SAVE || file.parts.mode == ATHRILL_STATE_ASK) {
			if (type == ATHRILL_STATE_TYPE_BOOL) {
				bits = *static_cast<int *>(field);
			} else {
				std::memcpy(&bits, field, width);
			}
			file.transfer(&bits, width);
		} else if (width > file.limit - file.pos) {
			refuse(context, "short snapshot value");
			return 0;
		} else {
			std::memcpy(&bits, file.data.data() + file.pos, width);
			file.pos += width;
		}
		if (bits > most) {
			refuse(context, name);
			return 0;
		}
		if (file.parts.mode == ATHRILL_STATE_LOAD && field) {
			if (type == ATHRILL_STATE_TYPE_BOOL) {
				*static_cast<int *>(field) = static_cast<int>(bits);
			} else {
				std::memcpy(field, &bits, width);
			}
		}
		return type == ATHRILL_STATE_TYPE_F32 || type == ATHRILL_STATE_TYPE_F64 ? 0 : bits;
	}

	static const AthrillStateIo *begin(void *context, const char *kind, const char *name, const char *type,
		uint32 version)
	{
		auto& file = *static_cast<File *>(context);
		if (file.failed || file.parts.mode == ATHRILL_STATE_LOADED) {
			return nullptr;
		}
		if (file.parts.mode == ATHRILL_STATE_ASK) {
			return &file.io;
		}
		std::string header;
		for (auto label : {kind, name, type}) {
			header.append(label, std::strlen(label) + 1);
		}
		header.append(reinterpret_cast<const char *>(&version), sizeof(version));
		if (file.parts.mode == ATHRILL_STATE_SAVE) {
			file.data += header;
			file.size_at = file.data.size();
			file.data.resize(file.size_at + sizeof(uint64));
		} else {
			uint64 size;
			if (file.data.compare(file.pos, header.size(), header) != 0 ||
				file.data.size() - file.pos < header.size() + sizeof(size)) {
				reject(context, kind, name, "snapshot part differs");
				return nullptr;
			}
			file.pos += header.size();
			std::memcpy(&size, file.data.data() + file.pos, sizeof(size));
			file.pos += sizeof(size);
			if (size > file.data.size() - file.pos) {
				refuse(context, "invalid part size");
				return nullptr;
			}
			file.limit = file.pos + size;
		}
		return &file.io;
	}

	static void end(void *context)
	{
		auto& file = *static_cast<File *>(context);
		if (file.parts.mode == ATHRILL_STATE_ASK) {
			return;
		}
		if (file.parts.mode == ATHRILL_STATE_SAVE) {
			uint64 size = file.data.size() - file.size_at - sizeof(uint64);
			std::memcpy(file.data.data() + file.size_at, &size, sizeof(size));
		} else if (file.pos != file.limit) {
			refuse(context, "unused part data");
		}
	}

	void start(AthrillStateMode mode)
	{
		pos = limit = 0;
		parts = {ATHRILL_STATE_ABI, sizeof(parts), mode, this, begin, end, nullptr, reject, nullptr};
		io = {ATHRILL_STATE_ABI, sizeof(io), mode, this, value, bytes, refuse, nullptr, nullptr, own_setting};
	}
};

struct Machine {
	const AthrillDeviceModelOps *ops = nullptr;
	void *device = nullptr;
	const AthrillDeviceMotorStatusOps *motors = nullptr;
	const AthrillPhysicsModule *physics = nullptr;
	std::string config, worker, wind;
	bool restoring = false;
	uint64 now = 0, next_tick = 0, next_work = never, cycle = 0;

	static sint32 host_value(void *context, const char *key, const char **value)
	{
		auto& m = *static_cast<Machine *>(context);
		if (!std::strcmp(key, "HAKO_AIRCRAFT_CONFIG_PATH")) {
			*value = m.config.c_str();
		} else if (!std::strcmp(key, "HAKO_AIRCRAFT_WORKER")) {
			*value = m.worker.c_str();
		} else if (!std::strcmp(key, "HAKO_AIRCRAFT_WIND") && !m.wind.empty()) {
			*value = m.wind.c_str();
		} else {
			return -1;
		}
		return 0;
	}

	void start(const std::string& form)
	{
		require(form == "worker" || form == "sync" || form.find("physics:") == 0, "unknown form");
		worker = form == "sync" ? "0" : "1";
		if (form.find("physics:") == 0) {
			cycle = number(form.substr(8));
			physics = athrill_physics_module();
			require(cycle && physics->open(cycle * 1000), "physics open failed");
			next_work = 0;
		}
		for (uint32 i = 0; i < athrill_device_plugin_v1.model_count; ++i) {
			auto& model = athrill_device_plugin_v1.models[i];
			if (!std::strcmp(model.compatibles[0], "hakoniwa,sensor-device")) {
				ops = model.ops;
			}
		}
		require(ops && ops->state, "no sensor device state");
		static const auto target = [] {
			AthrillDeviceTargetOps t{};
			t.abi_major = ATHRILL_DEVICE_ABI_MAJOR;
			t.abi_minor = ATHRILL_DEVICE_ABI_MINOR;
			t.struct_size = sizeof(t);
			t.time_frequency_hz = [](void *) -> uint64 { return clocks_per_usec * 1000000; };
			t.time_now = [](void *p) { return static_cast<Machine *>(p)->now * clocks_per_usec; };
			t.host_value = host_value;
			t.restoring = [](void *p) -> std_bool { return static_cast<Machine *>(p)->restoring; };
			return t;
		}();
		AthrillDeviceNode node{};
		node.path = "/sensor";
		AthrillDeviceCreateArgs args{&target, this, &node};
		require(!ops->create(&args, &device), "device creation failed");
		if (ops->connect) {
			AthrillDeviceResourceOps resources{};
			resources.struct_size = sizeof(resources);
			resources.esc_fault_provide = [](void *, const AthrillDeviceEscFaultOps *, void *) { return 0; };
			resources.motor_status_provide = [](void *p, const AthrillDeviceMotorStatusOps *ops, void *) {
				static_cast<Machine *>(p)->motors = ops;
				return 0;
			};
			AthrillDeviceConnectArgs connect{&resources, this};
			require(!ops->connect(device, &connect), "connect failed");
		}
		require(!ops->reset(device) && (!physics || physics->ready()), "device reset failed");
	}

	~Machine()
	{
		if (device) {
			ops->destroy(device);
		}
		if (physics) {
			physics->close();
		}
	}

	void state(File& file, AthrillStateMode mode)
	{
		file.start(mode);
		auto *parts = &file.parts;
		if (auto *io = parts->begin(&file, "machine", "", "clock", 1)) {
			ATHRILL_STATE_U64(io, this, now);
			ATHRILL_STATE_U64(io, this, next_tick);
			ATHRILL_STATE_U64(io, this, next_work);
			parts->end(&file);
		}
		auto *state = ops->state;
		if (mode == ATHRILL_STATE_LOADED) {
			state->loaded(device);
		} else if (auto *io = parts->begin(&file, "device", "/sensor", state->type, state->version)) {
			if (mode == ATHRILL_STATE_ASK) {
				state->ask(device, io);
			}
			state->fields(device, io);
			parts->end(&file);
		}
		state->parts(device, parts);
		if (physics) {
			athrill_physics_state(parts);
		}
		require(!file.failed, "snapshot refused");
		if (mode == ATHRILL_STATE_CHECK || mode == ATHRILL_STATE_LOAD) {
			require(file.pos == file.data.size(), "extra snapshot parts");
		}
	}

	std::string save()
	{
		File file;
		state(file, ATHRILL_STATE_ASK);
		state(file, ATHRILL_STATE_SAVE);
		return file.data;
	}

	void restore(const std::string& path)
	{
		std::ifstream input(path, std::ios::binary);
		require(input.good(), "cannot read snapshot");
		File file;
		file.data.assign(std::istreambuf_iterator<char>(input), {});
		require(file.data.size() >= sizeof(uint64), "short snapshot");
		uint64 sum;
		std::memcpy(&sum, file.data.data() + file.data.size() - sizeof(sum), sizeof(sum));
		file.data.resize(file.data.size() - sizeof(sum));
		require(digest(file.data) == sum, "damaged snapshot");
		state(file, ATHRILL_STATE_CHECK);
		state(file, ATHRILL_STATE_LOAD);
		state(file, ATHRILL_STATE_LOADED);
		restoring = false;
	}

	void tick(std::ostream& out)
	{
		float thrust = now < 200000 ? 0.68F : now < 600000 ? 0.57F : now < 800000 ? 0.55F : 0.35F;
		float tilt = now >= 600000 && now < 800000 ? 0.04F : 0.0F;
		float command[] = {thrust + tilt, thrust - tilt, thrust - tilt, thrust + tilt};
		require(!ops->values->actuator_output(device, command, 4), "command failed");
		AthrillDeviceTickResult result{};
		require(!ops->tick(device, now * clocks_per_usec, &result), "tick failed");
		require(result.next_event_interval && result.next_event_interval % clocks_per_usec == 0, "invalid tick");
		next_tick = now + result.next_event_interval / clocks_per_usec;
		AthrillDeviceSensorSample s{};
		if (ops->values->sensor_sample_at(device, now * clocks_per_usec, &s) != 0) {
			return;
		}
		out << std::dec << now << std::hex;
		auto bits = [&out](float f) {
			uint32 word;
			std::memcpy(&word, &f, sizeof(word));
			out << ' ' << word;
		};
		for (auto f : s.acceleration) bits(f);
		for (auto f : s.angular_velocity) bits(f);
		for (auto f : s.magnetic_field) bits(f);
		bits(s.pressure_hpa);
		bits(s.temperature_c);
		AthrillDeviceGpsSample g{};
		if (!ops->values->gps_sample(device, &g)) {
			out << " gps " << g.time_usec << ' ' << g.latitude_deg_e7 << ' ' << g.longitude_deg_e7
				<< ' ' << g.altitude_mm << ' ' << g.horizontal_accuracy_cm << ' ' << g.vertical_accuracy_cm
				<< ' ' << g.speed_cm_s << ' ' << g.velocity_north_cm_s << ' ' << g.velocity_east_cm_s
				<< ' ' << g.velocity_down_cm_s << ' ' << g.course_cdeg << ' ' << g.fix_type << ' ' << g.satellites;
		}
		AthrillDeviceMotorStatus motor{};
		for (uint32 i = 0; motors && !motors->motor_status(device, i, &motor); ++i) {
			out << " motor";
			bits(motor.rpm);
			bits(motor.current_a);
			bits(motor.voltage_v);
			bits(motor.duty);
			out << ' ' << motor.has_current;
		}
		out << '\n';
	}
};

void run(int argc, char **argv)
{
	require(argc >= 5, "run CONFIG FORM END_USEC RECORD [--wind LIST] [--save USEC:FILE ...] [--restore FILE]");
	Machine m;
	m.config = argv[1];
	uint64 end = number(argv[3]);
	std::multimap<uint64, std::string> saves;
	std::string restore;
	for (int i = 5; i < argc; i += 2) {
		require(i + 1 < argc, "missing option argument");
		std::string arg = argv[i + 1];
		if (!std::strcmp(argv[i], "--save")) {
			auto split = arg.find(':');
			require(split != std::string::npos, "missing snapshot path");
			saves.emplace(number(arg.substr(0, split)), arg.substr(split + 1));
		} else if (!std::strcmp(argv[i], "--wind")) {
			m.wind = arg;
		} else {
			require(!std::strcmp(argv[i], "--restore") && restore.empty(), "invalid option");
			restore = arg;
		}
	}
	m.restoring = !restore.empty();
	m.start(argv[2]);
	if (m.restoring) {
		m.restore(restore);
	}
	std::ofstream record(argv[4]);
	require(record.good() && end >= m.now, "invalid record or end time");
	for (;;) {
		uint64 cut = saves.empty() ? never : saves.begin()->first;
		require(cut >= m.now, "save precedes restore");
		m.now = std::min({m.next_tick, m.next_work, cut, end});
		const bool initial = m.now == 0 && m.next_tick == 0 && cut == 0;
		if (!initial && m.now == m.next_work) {
			m.physics->work({m.now * 1000});
			m.next_work += m.cycle;
		}
		if (!initial && m.now == m.next_tick) {
			m.tick(record);
		}
		while (!saves.empty() && m.now == saves.begin()->first) {
			std::ofstream output(saves.begin()->second, std::ios::binary);
			auto data = m.save();
			uint64 sum = digest(data);
			output.write(data.data(), data.size());
			output.write(reinterpret_cast<const char *>(&sum), sizeof(sum));
			output.close();
			require(output.good(), "cannot write snapshot");
			saves.erase(saves.begin());
		}
		if (!initial && m.now == end) {
			break;
		}
	}
	require(saves.empty(), "save after end");
	record << "state " << std::hex << digest(m.save()) << '\n';
	record.close();
	require(record.good(), "cannot write record");
}
}

int main(int argc, char **argv)
{
	try {
		run(argc, argv);
		return 0;
	} catch (const std::exception& error) {
		std::cerr << error.what() << '\n';
		return 1;
	}
}
