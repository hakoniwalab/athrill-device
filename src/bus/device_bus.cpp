/*
 * athrill-device-bus: what the devices of different machines send to each other. Serial lines, Ethernet, CAN and radio.
 * The rules (DB-..) are in docs/device-bus.md, the interface in include/athrill_device_bus.h.
 * Copyright 2026 Hakoniwa Laboratory
 * SPDX-License-Identifier: MIT
 */
#include "athrill_can_frame.h"
#include "athrill_device_bus.h"
#include "athrill_state.h"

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
	enum class Kind { cancel = 1, state, reset, close };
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
	int closed = 0;			// an int, as athrill_state.h has it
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
		uint64_t cut = 0;
	} count;
};

namespace {
struct Bus {
	BusConfig config;
	bool common_time = false;
	uint64_t can_free = 0;		// CAN occupies the whole line
	uint64_t worked = 0;		// the last boundary at which it worked
	uint32_t cut = 0;
	size_t next_fault = 0;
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

// DB-48: all before the time, in the order of the list.
void apply_faults(Bus &bus, uint64_t before)
{
	const auto &faults = bus.config.faults;
	while (bus.next_fault < faults.size() && faults[bus.next_fault].time < before) {
		const Fault &fault = faults[bus.next_fault++];
		if (fault.cut) {
			bus.cut |= fault.ports;
		}
		else {
			bus.cut &= ~fault.ports;
		}
	}
}

// Who receives it is decided at the start (DB-14).
bool forward(AthrillDeviceBusPort &sender, const Request &request, uint64_t start, uint64_t end)
{
	Bus &bus = *sender.bus;
	const uint64_t arrival = end + bus.config.delay_us * 1000U;
	AthrillDeviceBusPort *to = nullptr;
	bool somebody = false;
	bool ack = bus.config.kind != ATHRILL_DEVICE_BUS_CAN;

	// A saved cut can outlive the list (N04). Test both with one comparison.
	if ((bus.config.faults.size() | bus.cut) != 0U) {
		apply_faults(bus, start + 1U);		// DB-48: also at the start
		if ((bus.cut & (1U << sender.number)) != 0U) {
			sender.count.cut++;
			return true;
		}
	}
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
			port.closed = 1;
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
	apply_faults(bus, boundary);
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
	for (auto &config : configs) {
		auto bus = std::make_unique<Bus>();

		bus->config = std::move(config);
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
			if (bus->config.kind == ATHRILL_DEVICE_BUS_SERIAL && !bus->config.faults_file.empty()) {
				extra = ", lost by a cut " + std::to_string(count.cut);
			}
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

/*
 * The state, for snapshots (docs/design/state/device-bus.md). Each list has its length first. On checking, an element
 * is read into a new one that nobody uses; its functions return false for one that cannot be, as after the end of a file.
 */
bool is_saving(const AthrillStateIo *io)
{
	return io->mode == ATHRILL_STATE_ASK || io->mode == ATHRILL_STATE_SAVE;
}

void frame_fields(const AthrillStateIo *io, AthrillDeviceBusKind kind, AthrillDeviceBusFrame &frame, std::string &bytes)
{
	const uint64_t most = kind == ATHRILL_DEVICE_BUS_SERIAL ? 2U : kind == ATHRILL_DEVICE_BUS_CAN ? 64U : 65535U;
	const uint32_t size = ATHRILL_STATE_U32(io, &frame, size, most);

	if (kind == ATHRILL_DEVICE_BUS_SERIAL) {
		ATHRILL_STATE_U32(io, &frame, as.serial.baud, UINT32_MAX);
		ATHRILL_STATE_U8(io, &frame, as.serial.data_bits, UINT8_MAX);
		ATHRILL_STATE_U8(io, &frame, as.serial.parity, UINT8_MAX);
		ATHRILL_STATE_U8(io, &frame, as.serial.stop_half_bits, UINT8_MAX);
		ATHRILL_STATE_U8(io, &frame, as.serial.is_break, UINT8_MAX);
	}
	else if (kind == ATHRILL_DEVICE_BUS_CAN) {
		ATHRILL_STATE_U32(io, &frame, as.can.id, UINT32_MAX);
		ATHRILL_STATE_U8(io, &frame, as.can.extended, UINT8_MAX);
		ATHRILL_STATE_U8(io, &frame, as.can.remote, UINT8_MAX);
		ATHRILL_STATE_U8(io, &frame, as.can.fd, UINT8_MAX);
		ATHRILL_STATE_U8(io, &frame, as.can.bit_rate_switch, UINT8_MAX);
		ATHRILL_STATE_U8(io, &frame, as.can.single_shot, UINT8_MAX);
		ATHRILL_STATE_U32(io, &frame, as.can.length, UINT32_MAX);
	}
	if (io->mode == ATHRILL_STATE_LOAD) {
		bytes.resize(size);
	}
	io->bytes(io->context, "bytes", is_saving(io) || io->mode == ATHRILL_STATE_LOAD ? &bytes[0] : nullptr, size);
}

bool request_fields(const AthrillStateIo *io, AthrillDeviceBusKind kind, Request &request)
{
	ATHRILL_STATE_U64(io, &request, number);
	ATHRILL_STATE_U64(io, &request, from);
	const uint64_t length = ATHRILL_STATE_U64(io, &request, length);

	frame_fields(io, kind, request.frame, request.bytes);
	return length != 0U;
}

bool notice_fields(const AthrillStateIo *io, Notice &notice)
{
	const uint32_t kind = ATHRILL_STATE_U32(io, &notice, kind, 4U);

	ATHRILL_STATE_U64(io, &notice, time);
	ATHRILL_STATE_U64(io, &notice, value);
	return kind != 0U;
}

bool event_fields(const AthrillStateIo *io, AthrillDeviceBusKind bus_kind, Event &event)
{
	const uint32_t kind = ATHRILL_STATE_U32(io, &event, event.kind, ATHRILL_DEVICE_BUS_ARBITRATION_LOST);

	ATHRILL_STATE_U64(io, &event, event.time.ns);
	ATHRILL_STATE_U64(io, &event, event.start.ns);
	ATHRILL_STATE_U64(io, &event, event.end.ns);
	ATHRILL_STATE_U32(io, &event, event.sender, UINT32_MAX);
	ATHRILL_STATE_U64(io, &event, event.request);
	if (kind == ATHRILL_DEVICE_BUS_RECEIVED) {
		frame_fields(io, bus_kind, event.event.frame, event.bytes);
	}
	return kind != 0U;
}

void refuse_element(const AthrillStateIo *io, const char *reason)
{
	if (io->mode == ATHRILL_STATE_CHECK) {
		io->refuse(io->context, reason);
	}
}

void port_fields(const AthrillStateIo *io, AthrillDeviceBusPort &port)
{
	const AthrillDeviceBusKind kind = port.bus->config.kind;
	const bool loading = io->mode == ATHRILL_STATE_LOAD;
	uint64_t count = port.requests.size();

	count = io->value(io->context, "requests.count", ATHRILL_STATE_TYPE_U64, &count, UINT64_MAX);
	if (loading) {
		port.requests.clear();		// a new machine has told the bus of its start already
	}
	for (uint64_t i = 0; i < count; i++) {
		Request request = is_saving(io) ? port.requests[i] : Request{};

		if (!request_fields(io, kind, request) && !is_saving(io)) {
			refuse_element(io, "a request without a length");
			break;
		}
		if (loading) {
			port.requests.push_back(std::move(request));
		}
	}
	count = port.notices.size();
	count = io->value(io->context, "notices.count", ATHRILL_STATE_TYPE_U64, &count, UINT64_MAX);
	if (loading) {
		port.notices.clear();
	}
	for (uint64_t i = 0; i < count; i++) {
		Notice notice = is_saving(io) ? port.notices[i] : Notice{};

		if (!notice_fields(io, notice)) {
			refuse_element(io, "a notice without a kind");
			break;
		}
		if (loading) {
			port.notices.push_back(notice);
		}
	}
	ATHRILL_STATE_U64(io, &port, next_request);
	ATHRILL_STATE_U64(io, &port, life_start);
	ATHRILL_STATE_U64(io, &port, last_reset);
	ATHRILL_STATE_U32(io, &port, state, UINT32_MAX);
	ATHRILL_STATE_BOOL(io, &port, closed);
	ATHRILL_STATE_U64(io, &port, line_free);
	count = port.events.size();
	count = io->value(io->context, "events.count", ATHRILL_STATE_TYPE_U64, &count, UINT64_MAX);
	if (loading) {
		port.events.clear();
	}
	auto known = port.events.begin();
	for (uint64_t i = 0; i < count; i++) {
		Event event = is_saving(io) ? *known++ : Event{};

		if (!event_fields(io, kind, event)) {
			refuse_element(io, "an event without a kind");
			break;
		}
		if (loading) {
			port.events.insert(std::move(event));
		}
	}
	ATHRILL_STATE_U64(io, &port, count.sent);
	ATHRILL_STATE_U64(io, &port, count.received);
	ATHRILL_STATE_U64(io, &port, count.nobody);
	ATHRILL_STATE_U64(io, &port, count.deaf);
	ATHRILL_STATE_U64(io, &port, count.cancelled);
	ATHRILL_STATE_U64(io, &port, count.overflow);
	ATHRILL_STATE_U64(io, &port, count.late);
	ATHRILL_STATE_U64(io, &port, count.lost);
	ATHRILL_STATE_U64(io, &port, count.ties);
	ATHRILL_STATE_U64(io, &port, count.unacknowledged);
	ATHRILL_STATE_U64(io, &port, count.short_frames);
	ATHRILL_STATE_U64(io, &port, count.cut);
}

// A MAC address and the number of its port
struct Address {
	uint8_t mac[6];
	uint32_t port;
};

void address_fields(const AthrillStateIo *io, Bus &bus)
{
	uint64_t count = bus.addresses.size();

	count = io->value(io->context, "addresses.count", ATHRILL_STATE_TYPE_U64, &count, 65536U);
	auto known = bus.addresses.begin();
	std::map<std::string, AthrillDeviceBusPort *> loaded;
	for (uint64_t i = 0; i < count; i++) {
		Address address{};

		if (is_saving(io)) {
			known->first.copy(reinterpret_cast<char *>(address.mac), sizeof(address.mac));
			address.port = known->second->number;
			++known;
		}
		ATHRILL_STATE_BYTES(io, &address, mac);
		ATHRILL_STATE_U32(io, &address, port, bus.ports.size() - 1U);
		if (io->mode == ATHRILL_STATE_LOAD) {
			loaded[std::string(reinterpret_cast<const char *>(address.mac), sizeof(address.mac))] =
				bus.ports[address.port].get();
		}
	}
	if (io->mode == ATHRILL_STATE_LOAD) {
		bus.addresses = std::move(loaded);
	}
}

void bus_fields(const AthrillStateIo *io, Bus &bus)
{
	ATHRILL_STATE_U64(io, &bus, can_free);
	const uint64_t worked = ATHRILL_STATE_U64(io, &bus, worked);
	const uint32_t cut = ATHRILL_STATE_U32(io, &bus, cut, bus.config.kind == ATHRILL_DEVICE_BUS_SERIAL ? 3U : 0U);
	if (!is_saving(io)) {
		const auto &faults = bus.config.faults;
		const auto next = std::lower_bound(faults.begin(), faults.end(), worked,
			[](const Fault &fault, uint64_t time) { return fault.time < time; });
		if (io->mode == ATHRILL_STATE_LOAD) {
			bus.next_fault = next - faults.begin();
		}
		else {
			// Only the last entry for each direction before worked counts.
			uint32_t unchecked = 3U;
			for (auto it = next; it != faults.begin() && unchecked != 0U;) {
				const Fault &fault = *--it;
				const uint32_t ports = fault.ports & unchecked;
				if ((cut & ports) != (fault.cut ? ports : 0U)) {
					io->refuse(io->context, "the faults disagree with the saved cut");
					break;
				}
				unchecked &= ~ports;
			}
		}
	}
	for (auto &port : bus.ports) {
		port_fields(io, *port);
	}
	address_fields(io, bus);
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

extern "C" ATHRILL_DEVICE_BUS_EXPORT void athrill_device_bus_state(AthrillDeviceBus *all, const AthrillStateParts *parts)
{
	if (parts->abi != ATHRILL_STATE_ABI) {
		parts->refuse(parts->context, "bus", "", "athrill3 and athrill-device-bus have different versions of athrill_state.h");
		return;
	}
	const AthrillStateIo *io = parts->begin(parts->context, "bus", "", "athrill-device-bus", 2);
	if (io != nullptr) {
		for (auto &bus : all->buses) {
			bus_fields(io, *bus);
		}
		parts->end(parts->context);
	}
}
