/*
 * athrill-device-bus: what the devices of different machines send to each other. Serial lines, Ethernet, CAN and radio.
 * The rules (DB-..) are in docs/device-bus.md, the interface in include/athrill_device_bus.h.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_can_frame.h"
#include "athrill_device_bus.h"

#include <algorithm>
#include <cinttypes>
#include <cstdio>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <tuple>
#include <vector>

#include "bus_config.h"

namespace {
constexpr uint64_t NEVER = UINT64_MAX;
constexpr size_t MOST_KEPT = 65536;	// events for a port without a common time (DB-31)

struct Bus;

struct Request {
	uint64_t number;
	uint64_t from;
	uint64_t length;
	AthrillDeviceBusFrame frame;	// its data is in bytes
	std::string bytes;
};

// What a port tells apart from its requests.
struct Notice {
	enum class Kind { cancel, state, reset, close };
	Kind kind;
	uint64_t time;
	uint64_t value;			// cancel: the request; state: the state; reset, close: the first request after it
};

struct Event {
	AthrillDeviceBusEvent event;	// its frame's data is in bytes
	std::string bytes;
};

// DB-23
struct Earlier {
	static auto key(const AthrillDeviceBusEvent &event)
	{
		return std::make_tuple(event.time.ns, event.sender, event.request, event.kind);
	}
	bool operator()(const Event &a, const Event &b) const { return key(a.event) < key(b.event); }
};
}

struct AthrillDeviceBusPort {
	Bus *bus = nullptr;
	uint32_t machine = 0;
	uint64_t address = 0;
	uint32_t number = 0;

	// Written by the machine while it runs, read and emptied by the bus while the machine waits.
	std::deque<Request> requests;
	std::deque<Notice> notices;
	uint64_t next_request = 0;
	uint64_t life_start = 0;	// the first request since the last reset
	uint64_t last_reset = 0;	// its time

	// The bus's: as of the time up to which it has worked.
	uint32_t state = 0;
	bool closed = false;
	uint64_t line_free = 0;

	// Written by the bus while the machine waits, emptied by the machine.
	std::set<Event, Earlier> events;
	Event taken{};

	struct {
		uint64_t sent = 0;
		uint64_t received = 0;
		uint64_t nobody = 0;		// sent, but the other machine had ended or there is none
		uint64_t deaf = 0;		// sent, but the other port did not receive
		uint64_t cancelled = 0;		// by the device, a reset or the end of the machine
		uint64_t overflow = 0;		// DB-31
		uint64_t late = 0;		// DB-27
		uint64_t lost = 0;
		uint64_t ties = 0;
		uint64_t unacknowledged = 0;
		uint64_t short_frames = 0;	// Ethernet: less than a header
	} count;
};

namespace {
struct Bus {
	BusConfig config;
	bool common_time = false;
	uint64_t can_free = 0;		// CAN occupies the whole line
	uint64_t worked = 0;		// the last boundary at which it worked
	std::vector<std::unique_ptr<AthrillDeviceBusPort>> ports;
	std::map<std::string, AthrillDeviceBusPort *> addresses;	// Ethernet: the last port to send from each MAC
	std::mutex mutex;		// without a common time only
};

// Without a common time the other machines run while a port is used. With it nobody else does, so no lock is needed.
class Guard {
public:
	explicit Guard(const AthrillDeviceBusPort *port) : lock(port->bus->mutex, std::defer_lock)
	{
		if (!port->bus->common_time) {
			lock.lock();
		}
	}

private:
	std::unique_lock<std::mutex> lock;
};

const char *kind_name(AthrillDeviceBusKind kind)
{
	switch (kind) {
	case ATHRILL_DEVICE_BUS_SERIAL:
		return "serial";
	case ATHRILL_DEVICE_BUS_ETHERNET:
		return "ethernet";
	case ATHRILL_DEVICE_BUS_CAN:
		return "can";
	case ATHRILL_DEVICE_BUS_RADIO:
		return "radio";
	}
	return "unknown";
}

// Returns false when it was not kept.
bool give(AthrillDeviceBusPort &to, const AthrillDeviceBusPort &sender, const Request &request,
	AthrillDeviceBusEventKind kind, uint64_t time, uint64_t start, uint64_t end)
{
	Event event{{kind, {time}, {start}, {end}, sender.number, request.number, {}}, {}};

	if (kind == ATHRILL_DEVICE_BUS_RECEIVED) {
		event.event.frame = request.frame;
		event.bytes = request.bytes;
	}
	else if (request.number < to.life_start) {
		return false;		// DB-03
	}
	if (!to.bus->common_time && to.events.size() >= MOST_KEPT) {
		to.count.overflow++;
		return false;
	}
	to.events.insert(std::move(event));
	return true;
}

// Learn at the start of the frame. A group or unknown destination goes to all other ports.
AthrillDeviceBusPort *destination(AthrillDeviceBusPort &sender, const std::string &bytes)
{
	auto &addresses = sender.bus->addresses;

	if ((bytes[6] & 1U) == 0U) {
		addresses[bytes.substr(6, 6)] = &sender;
	}
	if ((bytes[0] & 1U) != 0U) {
		return nullptr;
	}
	const auto found = addresses.find(bytes.substr(0, 6));
	return found == addresses.end() ? nullptr : found->second;
}

// Who receives it is decided at the start (DB-14).
bool forward(AthrillDeviceBusPort &sender, const Request &request, uint64_t start, uint64_t end)
{
	Bus &bus = *sender.bus;
	const uint64_t arrival = end + bus.config.delay_us * 1000U;
	AthrillDeviceBusPort *to = nullptr;
	bool somebody = false;
	bool ack = bus.config.kind != ATHRILL_DEVICE_BUS_CAN;

	if (bus.config.kind == ATHRILL_DEVICE_BUS_ETHERNET) {
		if (request.bytes.size() < 14U) {
			sender.count.short_frames++;
			return true;
		}
		to = destination(sender, request.bytes);
		if (to == &sender) {
			return true;
		}
	}
	for (auto &port : bus.ports) {
		if (port.get() == &sender || port->closed || (to != nullptr && port.get() != to)) {
			continue;
		}
		somebody = true;
		ack |= (port->state & ATHRILL_DEVICE_BUS_CAN_ACKNOWLEDGE) != 0U;
		if ((port->state & ATHRILL_DEVICE_BUS_CAN_RECEIVE) == 0U) {
			sender.count.deaf++;
		}
		// DB-30: without a common time it is seen at once
		else if (give(*port, sender, request, ATHRILL_DEVICE_BUS_RECEIVED, bus.common_time ? arrival : 0U, start, end)) {
			port->count.received++;
		}
	}
	if (!somebody) {
		sender.count.nobody++;
	}
	return ack;
}

void send(AthrillDeviceBusPort &sender, const Request &request, uint64_t start)
{
	const uint64_t end = start + request.length;		// DB-11

	sender.line_free = end;
	if (sender.bus->config.kind == ATHRILL_DEVICE_BUS_CAN) {
		sender.bus->can_free = end;
		give(sender, sender, request, ATHRILL_DEVICE_BUS_STARTED, start, start, end);
	}
	if (forward(sender, request, start, end)) {
		sender.count.sent++;
		give(sender, sender, request, ATHRILL_DEVICE_BUS_SENT, end, start, end);
	}
	else {
		sender.count.unacknowledged++;
		give(sender, sender, request, ATHRILL_DEVICE_BUS_NOT_ACKNOWLEDGED, end, start, end);
	}
}

// The requests before number that have not started are cancelled, without an answer (DB-15).
void drop_requests(AthrillDeviceBusPort &port, uint64_t number)
{
	while (!port.requests.empty() && port.requests.front().number < number) {
		port.requests.pop_front();
		port.count.cancelled++;
	}
}

void cancel_request(AthrillDeviceBusPort &port, uint64_t time, uint64_t number)
{
	const auto request = std::find_if(port.requests.begin(), port.requests.end(),
		[number](const Request &one) { return one.number == number; });

	if (request == port.requests.end()) {
		return;		// it has started: its end is the answer
	}
	give(port, port, *request, ATHRILL_DEVICE_BUS_CANCELLED, time, time, time);
	port.requests.erase(request);
	port.count.cancelled++;
}

void apply(AthrillDeviceBusPort &port, const Notice &notice)
{
	switch (notice.kind) {
	case Notice::Kind::cancel:
		cancel_request(port, notice.time, notice.value);
		break;
	case Notice::Kind::state:
		port.state = static_cast<uint32_t>(notice.value);
		break;
	case Notice::Kind::reset:
	case Notice::Kind::close:
		port.state = 0;
		if (notice.kind == Notice::Kind::close) {
			port.closed = true;
		}
		drop_requests(port, notice.value);
		auto &addresses = port.bus->addresses;
		for (auto it = addresses.begin(); it != addresses.end();) {
			it = it->second == &port ? addresses.erase(it) : std::next(it);
		}
		break;
	}
}

uint64_t next_start(const AthrillDeviceBusPort &port)
{
	if (port.requests.empty()) {
		return NEVER;
	}
	if (port.bus->config.kind != ATHRILL_DEVICE_BUS_CAN) {
		return std::max(port.requests.front().from, port.line_free);
	}
	uint64_t first = NEVER;
	for (const auto &request : port.requests) {
		first = std::min(first, request.from);
	}
	return std::max(first, port.bus->can_free);
}

uint64_t next_notice(const AthrillDeviceBusPort &port)
{
	return port.notices.empty() ? NEVER : port.notices.front().time;
}

// DB-42
uint32_t arbitration(const Request &request)
{
	return athrill_can_priority(&request.frame.as.can);
}

// A controller can drive only one frame at a time. Its other bookings wait.
auto contender(AthrillDeviceBusPort &port, uint64_t start)
{
	auto best = port.requests.end();
	for (auto it = port.requests.begin(); it != port.requests.end(); ++it) {
		if (it->from <= start && (best == port.requests.end() || arbitration(*it) < arbitration(*best))) {
			best = it;
		}
	}
	return best;
}

void arbitrate(Bus &bus, uint64_t start)
{
	AthrillDeviceBusPort *winner = nullptr;
	std::deque<Request>::iterator first;
	for (auto &port : bus.ports) {
		auto request = contender(*port, start);
		if (request != port->requests.end() && (winner == nullptr || arbitration(*request) < arbitration(*first))) {
			first = request;
			winner = port.get();
		}
	}
	for (auto &port : bus.ports) {
		auto request = contender(*port, start);
		if (request == port->requests.end() || port.get() == winner) {
			continue;
		}
		if (arbitration(*request) == arbitration(*first)) {
			port->count.ties++;
			std::fprintf(stderr, "WARNING: device bus: %s: equal CAN arbitration at %" PRIu64
				" ns, port %u before port %u\n", bus.config.name.c_str(), start, winner->number, port->number);
		}
		port->count.lost++;
		give(*port, *port, *request, ATHRILL_DEVICE_BUS_ARBITRATION_LOST, start, start, start);
		if (request->frame.as.can.single_shot) {
			port->requests.erase(request);
		}
	}
	send(*winner, *first, start);
	winner->requests.erase(first);
}

// Everything before the boundary, in the order of time; at the same time notices go first (DB-13), then lower ports.
void work_on(Bus &bus, uint64_t boundary)
{
	for (;;) {
		AthrillDeviceBusPort *teller = nullptr;
		AthrillDeviceBusPort *sender = nullptr;

		for (auto &port : bus.ports) {
			if (next_notice(*port) < (teller == nullptr ? NEVER : next_notice(*teller))) {
				teller = port.get();
			}
			if (next_start(*port) < (sender == nullptr ? NEVER : next_start(*sender))) {
				sender = port.get();
			}
		}
		const uint64_t start = sender == nullptr ? NEVER : next_start(*sender);
		if (teller != nullptr && next_notice(*teller) <= start && next_notice(*teller) < boundary) {
			const Notice notice = teller->notices.front();

			teller->notices.pop_front();
			apply(*teller, notice);
		}
		else if (start < boundary) {		// DB-21
			if (bus.config.kind == ATHRILL_DEVICE_BUS_CAN) {
				arbitrate(bus, start);
				continue;
			}
			const Request request = std::move(sender->requests.front());

			sender->requests.pop_front();
			send(*sender, request, start);
		}
		else {
			break;
		}
	}
	bus.worked = boundary;
}

void tell(AthrillDeviceBusPort *port, Notice::Kind kind, AthrillSimTime now, uint64_t value)
{
	const Notice notice{kind, now.ns, value};

	if (port->bus->common_time) {
		port->notices.push_back(notice);
	}
	else {
		apply(*port, notice);
	}
}
}

struct AthrillDeviceBus {
	std::vector<std::unique_ptr<Bus>> buses;
	uint32_t machine_num = 0;
	bool is_ready = false;
	bool failed = false;		// an open failed
};

namespace {
AthrillDeviceBusPort *find_port(AthrillDeviceBus &all, uint32_t machine, uint64_t address)
{
	for (auto &bus : all.buses) {
		for (auto &port : bus->ports) {
			if (port->machine == machine && port->address == address) {
				return port.get();
			}
		}
	}
	return nullptr;
}

AthrillDeviceBusPort *refuse(AthrillDeviceBus &all, uint32_t machine, uint64_t address, const std::string &reason)
{
	std::fprintf(stderr, "ERROR: device bus: machine %" PRIu32 ", device 0x%" PRIx64 ": %s\n", machine, address,
		reason.c_str());
	all.failed = true;
	return nullptr;
}

AthrillDeviceBusPort *open_port(AthrillDeviceBus *all, uint32_t machine, const char *bus_name, uint64_t address,
	AthrillDeviceBusKind kind)
{
	AthrillDeviceBusPort *known = find_port(*all, machine, address);
	const auto bus = std::find_if(all->buses.begin(), all->buses.end(),
		[bus_name](const std::unique_ptr<Bus> &one) { return one->config.name == bus_name; });

	if (known != nullptr && known->bus->config.name == bus_name && known->bus->config.kind == kind) {
		return known;
	}
	if (known != nullptr) {
		return refuse(*all, machine, address, "is on bus " + known->bus->config.name + " already");
	}
	if (all->is_ready) {
		return refuse(*all, machine, address, "a new port while the machines run");
	}
	if (machine >= all->machine_num) {
		return refuse(*all, machine, address, "there is no such machine");
	}
	if (bus == all->buses.end()) {
		return refuse(*all, machine, address, std::string("there is no bus ") + bus_name);
	}
	if ((*bus)->config.kind != kind) {
		return refuse(*all, machine, address, std::string("a ") + kind_name(kind) + " device on bus " + bus_name +
			", which is " + kind_name((*bus)->config.kind));
	}
	if (kind == ATHRILL_DEVICE_BUS_SERIAL && (*bus)->ports.size() == 2U) {
		return refuse(*all, machine, address, std::string("serial bus ") + bus_name + " has two ports already");
	}
	auto port = std::make_unique<AthrillDeviceBusPort>();
	port->bus = bus->get();
	port->machine = machine;
	port->address = address;
	(*bus)->ports.push_back(std::move(port));
	return (*bus)->ports.back().get();
}

uint64_t bits_per_second(const AthrillDeviceBusPort *port)
{
	if (port->bus->config.kind == ATHRILL_DEVICE_BUS_CAN) {
		return port->bus->config.bits_per_second;
	}
	return port->bus->config.speed_mbps * 1000000U;
}

uint64_t submit(AthrillDeviceBusPort *port, AthrillSimTime, AthrillSimTime from, uint64_t length_ns,
	const AthrillDeviceBusFrame *frame)
{
	const Guard guard(port);
	Request request{port->next_request, from.ns, length_ns, *frame, {}};
	if (frame->size != 0U) {
		request.bytes.assign(reinterpret_cast<const char *>(frame->data), frame->size);
	}

	port->next_request++;
	if (!port->bus->common_time) {
		const uint64_t free = port->bus->config.kind == ATHRILL_DEVICE_BUS_CAN ?
			port->bus->can_free : port->line_free;
		send(*port, request, std::max(from.ns, free));
		return request.number;
	}
	const uint64_t earliest = std::max(port->bus->worked, port->last_reset);
	if (request.from < earliest) {		// DB-27
		request.from = earliest;
		port->count.late++;
	}
	port->requests.push_back(std::move(request));
	return port->next_request - 1U;
}

void cancel(AthrillDeviceBusPort *port, AthrillSimTime now, uint64_t request)
{
	const Guard guard(port);

	tell(port, Notice::Kind::cancel, now, request);
}

void set_state(AthrillDeviceBusPort *port, AthrillSimTime now, uint32_t state)
{
	const Guard guard(port);

	tell(port, Notice::Kind::state, now, state);
}

void reset(AthrillDeviceBusPort *port, AthrillSimTime now)
{
	const Guard guard(port);

	// what the old life still had to be told (DB-03); what it receives still arrives
	port->life_start = port->next_request;
	port->last_reset = now.ns;
	for (auto event = port->events.begin(); event != port->events.end();) {
		event = event->event.kind == ATHRILL_DEVICE_BUS_RECEIVED ? std::next(event) : port->events.erase(event);
	}
	tell(port, Notice::Kind::reset, now, port->next_request);
}

void close_port(AthrillDeviceBusPort *port, AthrillSimTime now)
{
	const Guard guard(port);

	tell(port, Notice::Kind::close, now, port->next_request);
}

AthrillSimTime next_event(const AthrillDeviceBusPort *port)
{
	const Guard guard(port);

	return {port->events.empty() ? NEVER : port->events.begin()->event.time.ns};
}

int take(AthrillDeviceBusPort *port, AthrillSimTime now, AthrillDeviceBusEvent *event)
{
	const Guard guard(port);

	if (port->events.empty() || port->events.begin()->event.time.ns > now.ns) {
		return 0;
	}
	port->taken = std::move(port->events.extract(port->events.begin()).value());
	*event = port->taken.event;
	event->frame.data = reinterpret_cast<const uint8_t *>(port->taken.bytes.data());
	return 1;
}

const AthrillDeviceBusOps ops = {
	open_port, bits_per_second, submit, cancel, set_state, reset, close_port, next_event, take,
};

AthrillDeviceBus *create(const char *config_path, uint32_t machine_num, uint64_t window_ns)
{
	std::vector<BusConfig> configs;

	if (!read_bus_config(config_path, window_ns, configs)) {
		return nullptr;
	}
	auto all = std::make_unique<AthrillDeviceBus>();
	all->machine_num = machine_num;
	for (const auto &config : configs) {
		auto bus = std::make_unique<Bus>();

		bus->config = config;
		bus->common_time = window_ns != 0U;
		all->buses.push_back(std::move(bus));
	}
	return all.release();
}

int ready(AthrillDeviceBus *all)
{
	for (auto &bus : all->buses) {
		std::sort(bus->ports.begin(), bus->ports.end(), [](const auto &a, const auto &b) {
			return std::tie(a->machine, a->address) < std::tie(b->machine, b->address);
		});
		for (size_t i = 0; i < bus->ports.size(); i++) {
			bus->ports[i]->number = static_cast<uint32_t>(i);
		}
		if (bus->ports.size() < 2U) {
			std::fprintf(stderr, "WARNING: device bus: bus %s has %zu port%s\n", bus->config.name.c_str(),
				bus->ports.size(), bus->ports.size() == 1U ? "" : "s");
		}
	}
	all->is_ready = true;
	return all->failed ? 0 : 1;
}

void work(AthrillDeviceBus *all, AthrillSimTime boundary)
{
	for (auto &bus : all->buses) {
		if (boundary.ns % (bus->config.cycle_us * 1000U) == 0U) {
			work_on(*bus, boundary.ns);
		}
	}
}

// DB-17
void destroy(AthrillDeviceBus *all)
{
	for (const auto &bus : all->buses) {
		for (const auto &port : bus->ports) {
			const auto &count = port->count;
			std::string extra = bus->config.kind == ATHRILL_DEVICE_BUS_ETHERNET ?
				", too short " + std::to_string(count.short_frames) : "";
			if (bus->config.kind == ATHRILL_DEVICE_BUS_CAN) {
				extra = ", unacknowledged " + std::to_string(count.unacknowledged) +
					", arbitration lost " + std::to_string(count.lost) +
					", equal arbitration " + std::to_string(count.ties);
			}
			const auto waiting = std::count_if(port->events.begin(), port->events.end(),
				[](const Event &event) { return event.event.kind == ATHRILL_DEVICE_BUS_RECEIVED; });

			std::fprintf(stderr, "INFO: device bus: bus %s, machine %" PRIu32 ", device 0x%" PRIx64 ": sent %" PRIu64
				", received %" PRIu64 " (%td not seen), nobody there %" PRIu64 ", other not receiving %" PRIu64
				", cancelled %" PRIu64 ", not started %zu, overflow %" PRIu64
				", told late %" PRIu64 "%s\n",
				bus->config.name.c_str(), port->machine, port->address, count.sent, count.received,
				static_cast<ptrdiff_t>(waiting), count.nobody, count.deaf, count.cancelled, port->requests.size(),
				count.overflow, count.late, extra.c_str());
		}
	}
	delete all;
}

const AthrillDeviceBusModule module = {
	ATHRILL_DEVICE_BUS_MODULE_MAGIC, ATHRILL_DEVICE_BUS_MODULE_ABI, create, &ops, ready, work, destroy,
};
}

#ifdef _WIN32
#define ATHRILL_DEVICE_BUS_EXPORT __declspec(dllexport)
#else
#define ATHRILL_DEVICE_BUS_EXPORT __attribute__((visibility("default")))
#endif

extern "C" ATHRILL_DEVICE_BUS_EXPORT const AthrillDeviceBusModule *athrill_device_bus_module(void)
{
	return &module;
}
