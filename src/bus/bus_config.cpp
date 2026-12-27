/*
 * Reads the definition of the buses. JSON is a part of YAML, so libyaml reads it.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "bus_config.h"

#include <cstdio>
#include <memory>
#include <set>

#include <yaml.h>

namespace {
constexpr uint64_t LONGEST_RADIO_CYCLE = 5000U;	// the shortest connection interval of Bluetooth LE is 7.5 ms
constexpr uint64_t LARGEST_NUMBER = 1000000000U;	// 1000 s in us: far from an overflow in ns

// The file while it is read, and where to tell what is wrong with it.
class Reader {
public:
	Reader(const char *file_path, uint64_t conductor_window_ns) : path(file_path), window_ns(conductor_window_ns) {}
	Reader(const Reader &) = delete;
	Reader &operator=(const Reader &) = delete;
	~Reader()
	{
		if (loaded) {
			yaml_document_delete(&document);
		}
	}

	bool read(std::vector<BusConfig> &buses);

private:
	using Pair = yaml_node_pair_t;

	bool load();
	bool fail(const yaml_node_t *node, const std::string &reason) const;
	yaml_node_t *node(int id) { return yaml_document_get_node(&document, id); }
	static std::string text(const yaml_node_t *node);
	bool read_number(const std::string &key, const yaml_node_t *value, uint64_t least, uint64_t &number) const;
	bool read_kind(const yaml_node_t *value, AthrillDeviceBusKind &kind) const;
	bool read_entry(const std::string &key, const yaml_node_t *value, BusConfig &bus) const;
	bool read_bus(yaml_node_t *mapping, BusConfig &bus);

	const char *path;
	const uint64_t window_ns;
	yaml_document_t document{};
	bool loaded = false;
};

bool Reader::fail(const yaml_node_t *at, const std::string &reason) const
{
	std::fprintf(stderr, "ERROR: device bus: %s", path);
	if (at != nullptr) {
		std::fprintf(stderr, ":%zu", at->start_mark.line + 1U);
	}
	std::fprintf(stderr, ": %s\n", reason.c_str());
	return false;
}

bool Reader::load()
{
	struct Close {
		void operator()(std::FILE *file) const { std::fclose(file); }
	};
	std::unique_ptr<std::FILE, Close> file(std::fopen(path, "rb"));
	yaml_parser_t parser;

	if (file == nullptr) {
		return fail(nullptr, "cannot be opened");
	}
	if (yaml_parser_initialize(&parser) == 0) {
		return fail(nullptr, "no memory");
	}
	yaml_parser_set_input_file(&parser, file.get());
	loaded = yaml_parser_load(&parser, &document) != 0;
	const size_t line = parser.problem_mark.line + 1U;
	yaml_parser_delete(&parser);
	return loaded || fail(nullptr, "is not JSON, at line " + std::to_string(line));
}

// The text of a scalar, empty for anything else.
std::string Reader::text(const yaml_node_t *scalar)
{
	if (scalar == nullptr || scalar->type != YAML_SCALAR_NODE) {
		return "";
	}
	return {reinterpret_cast<const char *>(scalar->data.scalar.value), scalar->data.scalar.length};
}

bool Reader::read_number(const std::string &key, const yaml_node_t *value, uint64_t least, uint64_t &number) const
{
	const std::string digits = text(value);

	if (!digits.empty() && digits.size() <= 10U && digits.find_first_not_of("0123456789") == std::string::npos) {
		number = std::stoull(digits);
		if (number >= least && number <= LARGEST_NUMBER) {
			return true;
		}
	}
	return fail(value, key + " needs a whole number from " + std::to_string(least) + " to " +
		std::to_string(LARGEST_NUMBER));
}

bool Reader::read_kind(const yaml_node_t *value, AthrillDeviceBusKind &kind) const
{
	const std::string name = text(value);

	if (name == "serial") {
		kind = ATHRILL_DEVICE_BUS_SERIAL;
		return true;
	}
	if (name == "ethernet") {
		kind = ATHRILL_DEVICE_BUS_ETHERNET;
		return true;
	}
	if (name == "can") {
		kind = ATHRILL_DEVICE_BUS_CAN;
		return true;
	}
	if (name == "radio") {
		kind = ATHRILL_DEVICE_BUS_RADIO;
		return true;
	}
	return fail(value, "type needs serial, ethernet, can or radio");
}

bool Reader::read_entry(const std::string &key, const yaml_node_t *value, BusConfig &bus) const
{
	if (key == "name") {
		bus.name = text(value);
		return !bus.name.empty() || fail(value, "a bus needs a name");
	}
	if (key == "type") {
		return read_kind(value, bus.kind);
	}
	if (key == "cycle_us") {
		return read_number(key, value, 1U, bus.cycle_us);
	}
	if (key == "delay_us") {
		return read_number(key, value, 0U, bus.delay_us);
	}
	if (key == "bits_per_second") {
		return read_number(key, value, 1U, bus.bits_per_second);
	}
	if (key == "speed_mbps") {
		return read_number(key, value, 1U, bus.speed_mbps);
	}
	return fail(value, "a bus has no entry \"" + key + "\"");
}

bool Reader::read_bus(yaml_node_t *mapping, BusConfig &bus)
{
	std::set<std::string> keys;

	if (mapping->type != YAML_MAPPING_NODE) {
		return fail(mapping, "a bus needs { }");
	}
	for (Pair *pair = mapping->data.mapping.pairs.start; pair < mapping->data.mapping.pairs.top; pair++) {
		const std::string key = text(node(pair->key));

		if (!keys.insert(key).second) {
			return fail(node(pair->key), "\"" + key + "\" is there twice");
		}
		if (!read_entry(key, node(pair->value), bus)) {
			return false;
		}
	}
	if (keys.count("name") == 0U || keys.count("type") == 0U) {
		return fail(mapping, "a bus needs name and type");
	}
	if (keys.count("bits_per_second") != 0U && bus.kind != ATHRILL_DEVICE_BUS_CAN) {
		return fail(mapping, "bus " + bus.name + ": bits_per_second is for can only");
	}
	if (keys.count("speed_mbps") != 0U && bus.kind != ATHRILL_DEVICE_BUS_ETHERNET) {
		return fail(mapping, "bus " + bus.name + ": speed_mbps is for ethernet only");
	}
	if (bus.kind == ATHRILL_DEVICE_BUS_RADIO) {
		if (keys.count("delay_us") == 0U) {
			bus.delay_us = 0U;
		}
		if (window_ns == 0U) {
			return fail(mapping, "bus " + bus.name + ": a radio needs a common time, not --max-delay-usec 0");
		}
		if (bus.cycle_us + bus.delay_us > LONGEST_RADIO_CYCLE) {
			return fail(mapping, "bus " + bus.name + ": cycle_us and delay_us of a radio are at most " +
				std::to_string(LONGEST_RADIO_CYCLE) + " together");
		}
	}
	if (window_ns != 0U && (bus.cycle_us * 1000U) % window_ns != 0U) {
		return fail(mapping, "bus " + bus.name + ": cycle_us must be a multiple of the conductor's window, " +
			std::to_string(window_ns / 1000U) + " us (--max-delay-usec)");
	}
	return true;
}

bool Reader::read(std::vector<BusConfig> &buses)
{
	std::set<std::string> names;

	if (!load()) {
		return false;
	}
	yaml_node_t *root = yaml_document_get_root_node(&document);
	if (root == nullptr || root->type != YAML_MAPPING_NODE ||
	    root->data.mapping.pairs.top - root->data.mapping.pairs.start != 1 ||
	    text(node(root->data.mapping.pairs.start->key)) != "buses") {
		return fail(root, "needs { \"buses\": [ ... ] }");
	}
	yaml_node_t *list = node(root->data.mapping.pairs.start->value);
	if (list->type != YAML_SEQUENCE_NODE) {
		return fail(list, "buses needs [ ]");
	}
	for (yaml_node_item_t *item = list->data.sequence.items.start; item < list->data.sequence.items.top; item++) {
		BusConfig bus;

		if (!read_bus(node(*item), bus)) {
			return false;
		}
		if (!names.insert(bus.name).second) {
			return fail(node(*item), "bus " + bus.name + " is there twice");
		}
		buses.push_back(bus);
	}
	return true;
}
}

bool read_bus_config(const char *path, uint64_t window_ns, std::vector<BusConfig> &buses)
{
	return Reader(path, window_ns).read(buses);
}
