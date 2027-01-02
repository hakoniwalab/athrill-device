/* SPDX-License-Identifier: MIT */
#include "uart_world.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ABI(type) ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(type)

void fail(const char *message, const char *name)
{
	fprintf(stderr, "%s: %s\n", message, name);
	exit(EXIT_FAILURE);
}

uint32 random32(uint32 *seed)
{
	*seed = *seed * 1664525U + 1013904223U;
	return *seed;
}

static uint64 record(World *w, const char *name, uint64 value)
{
	if (w->saving) {
		fail("state touched the world", name);
	}
	if (w->count == COUNT(w->output)) {
		fail("too many calls", name);
	}
	w->output[w->count++] = (Output){name, value};
	return value;
}

static uint64 now(void *context)
{
	World *w = context;
	return record(w, "clock", w->outside.clock);
}

static uint64 frequency(void *context)
{
	return record(context, "frequency", 1000000);
}

static std_bool restoring(void *context)
{
	World *w = context;
	record(w, "restoring", w->restoring);
	return w->restoring;
}

static sint32 reg(void *context, uint32 index, uint64 *address, uint64 *size)
{
	record(context, "reg", index);
	*address = 0;
	*size = part.window;
	return index ? -1 : 0;
}

/* Who is at the other end. */
static World *peer(void *context, const char *call)
{
	World *w = context;
	if (w->alone) {
		fail("called after it is gone", call);
	}
	return w;
}

/* 31250 baud, which a clock of 1 MHz and a divisor of 2 give, not inverted */
#define PEER_LINE(parity, stop_bits) {0, 0, 0x7a, 0x12, 0, 0, 0, 8, 0, 0, 0, parity, 0, 0, 0, stop_bits, 0, 0, 0, 0}
static const uint8 peer_lines[][20] = {PEER_LINE(0, 1), PEER_LINE(1, 1), PEER_LINE(2, 2)};

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	World *w = context;
	record(w, name, 0);
	if (!strcmp(name, "athrill,peer-line")) {
		*data = w->config.peer_line ? peer_lines[w->config.peer_line - 1] : NULL;
		*size = sizeof(peer_lines[0]);
		return w->config.peer_line ? 0 : -1;
	}
	*data = "";
	*size = 0;
	return (w->config.console && !strcmp(name, "athrill,console")) ||
		(w->config.chip && !strcmp(name, "athrill,private-uart")) ||
		(w->config.dma && !strcmp(name, "dmas")) ? 0 : -1;
}

static sint32 cell(void *context, const char *name, uint32 index, uint32 *value)
{
	World *w = context;
	record(w, name, index);
	if (!index && w->config.periph_id && !strcmp(name, "arm,primecell-periphid")) {
		*value = w->config.periph_id;
		return 0;
	}
	if (w->config.peer_line && !strcmp(name, "athrill,peer-line") && index < sizeof(peer_lines[0]) / 4) {
		const uint8 *b = &peer_lines[w->config.peer_line - 1][index * 4];
		*value = (uint32)b[0] << 24 | (uint32)b[1] << 16 | (uint32)b[2] << 8 | b[3];
		return 0;
	}
	*value = w->config.own_clock ? 3000000 : 1000000;
	return !index && !strcmp(name, "clock-frequency") ? 0 : -1;
}

static sint32 fixed(void *context, uint32 index, uint64 *value)
{
	record(context, "fixed clock", index);
	*value = 1000000;
	return index ? -1 : 0;
}

#ifdef BROKEN
#define INPUT_NAME "broken"
#elif defined(GLUE)
#define INPUT_NAME "glue"
#else
#define INPUT_NAME "input"
#endif

/* One for each test: they run at the same time. */
static char input_path[64];

static void remove_input(void)
{
	remove(input_path);
}

static void prepare_input(void)
{
	static std_bool ready;
	if (ready) {
		return;
	}
	(void)snprintf(input_path, sizeof(input_path), "%s-%s.txt", part.model->model_name, INPUT_NAME);
	FILE *file = fopen(input_path, "wb");
	if (!file || atexit(remove_input)) {
		fail("creating input", input_path);
	}
	if (fputs("a\nb\n", file) < 0 || fclose(file)) {
		fail("writing input", input_path);
	}
	ready = TRUE;
}

static sint32 host(void *context, const char *key, const char **value)
{
	World *w = context;
	std_bool file = strstr(key, "FILE") != NULL;
	record(w, "host value", file);
	if (w->config.prompt && strstr(key, "PROMPT")) {
		*value = "aa";		/* two, so that the first one has to be remembered */
		return 0;
	}
	if (!file) {
		return -1;
	}
	prepare_input();
	*value = input_path;
	return 0;
}

static sint32 interrupt(void *context, const char *name, uint32 index, AthrillDeviceIrqLine *line)
{
	record(context, name ? name : "interrupt", index);
	line->value = 1;
	return index ? -1 : 0;
}

static sint32 irq(void *context, AthrillDeviceIrqLine line, std_bool level)
{
	World *w = context;
	record(w, "irq", line.value);
	record(w, "level", level);
	w->outside.irq = level;
	return 0;
}

static std_bool active(void *context, AthrillDeviceIrqLine line)
{
	World *w = context;
	record(w, "active", line.value);
	return w->outside.irq;
}

static void wake(void *context)
{
	record(context, "request_tick", 0);
}

static void batch(void *context)
{
	record(context, "end_batch", 0);
}

static sint32 console_write(void *context, uint32 channel, uint8 byte)
{
	record(context, "console write", channel);
	record(context, "byte", byte);
	return 0;
}

static std_bool console_read(void *context, uint32 channel, uint64 since, uint8 *byte)
{
	World *w = context;
	Outside *o = &w->outside;
	record(w, "console read", channel);
	record(w, "since", since);
	std_bool ready = o->pending && o->stamp >= since;
	o->pending = FALSE;
	if (ready) {
		*byte = o->key;
	}
	return ready;
}

static sint32 listen(void *context, uint32 channel, sint32 (*receive)(void *, uint8), void *instance)
{
	World *w = context;
	record(w, "console listen", channel);
	w->console = instance;
	w->type = receive;
	return 0;
}

static void record_speed(World *w)
{
	if (w->flow) {
		record(w, "speed", w->flow->baud);
	}
}

static sint32 chip_byte(void *context, uint8 byte)
{
	record(peer(context, "chip byte"), "chip byte", byte);
	record_speed(context);
	return 0;
}

static void bind(void *context, AthrillDeviceUartFlow *flow)
{
	World *w = peer(context, "bind");
	record(w, "bind", flow != NULL);
	w->flow = flow;
}

static void rts(void *context)
{
	World *w = peer(context, "rts");
	record(w, "rts", w->flow->rts);
}

static sint32 peripheral(void *context, uint32 index, const AthrillDeviceUartPeripheralOps **ops, void **instance)
{
	static const AthrillDeviceUartFlowOps chip = {{ABI(chip), chip_byte}, bind, rts};
	record(context, "chip", index);
	*ops = &chip.uart;
	*instance = context;
	return index ? -1 : 0;
}

static sint32 chip_listen(void *context, sint32 (*receive)(void *, uint8), void *instance)
{
	World *w = context;
	record(w, "chip listen", 0);
	w->chip = instance;
	w->receive = receive;
	return 0;
}

static sint32 connect_bus(void *context, AthrillDeviceBusKind kind, const AthrillDeviceBusListenerOps *ops,
	void *instance)
{
	World *w = context;
	record(w, "bus", kind);
	w->bus = ops;
	w->listener = instance;
	return 1;
}

static void bus_state(void *context, uint32 state)
{
	record(peer(context, "bus state"), "bus state", state);
}

static uint64 frame_start(void *context)
{
	World *w = context;
	return record(w, "frame start", w->outside.clock);
}

static uint64 submit(void *context, uint64 from, uint64 length, const AthrillDeviceBusFrame *frame)
{
	World *w = peer(context, "submit");
	AthrillDeviceBusSerial s = frame->as.serial;
	record(w, "submit", from);
	record(w, "length", length);
	record(w, "baud", s.baud);
	record(w, "format", s.data_bits | s.parity << 8 | s.stop_half_bits << 16);
	record(w, "break", s.is_break);
	record(w, "size", frame->size);
	for (uint32 i = 0; i < frame->size; i++) {
		record(w, "data", frame->data[i]);
	}
	w->outside.serial = s;
	return ++w->outside.request;
}

static void access(World *w, Event e)
{
	const AthrillDeviceMmioOps *ops = part.model->mmio;
	uint64 value = 0;
	sint32 status;
	if (e.action == READ) {
		status = ops->read(w->instance, e.offset, e.width, &value);
		record(w, "read", value);
	} else {
		status = ops->write(w->instance, e.offset, e.width, e.value);
	}
	record(w, "status", (uint32)status);
}

static sint32 dma(void *context, const char *name, std_bool high)
{
	World *w = context;
	record(w, name, high);
	if (high && !w->in_dma && (random32(&w->outside.random) >> 30) == 0) {
		std_bool receive = !strcmp(name, "rx");
		Event e = {receive ? READ : WRITE, w->outside.clock, receive ? part.rx : part.tx, 1,
			random32(&w->outside.random) >> 24};
		w->in_dma = TRUE;
		access(w, e);
		w->in_dma = FALSE;
	}
	return 0;
}

void open_world(World *w, Config c, const Outside *outside)
{
	static const AthrillDeviceNodeOps node = {
		ABI(node), .get_reg = reg, .get_property = property, .get_u32 = cell
	};
	w->count = 0;
	w->receive = NULL;
	w->type = NULL;
	w->flow = NULL;
	w->bus = NULL;
	w->config = c;
	w->alone = FALSE;
	w->restoring = outside != NULL;
	w->outside = (Outside){.interval = ATHRILL_DEVICE_NO_EVENT, .random = 1, .serial = {31250, 8, 0, 2, 0}};
	static const AthrillDeviceNodeOps fixed_node = {ABI(fixed_node), .get_reg = reg, .get_property = property};
	w->node = (AthrillDeviceNode){.ops = c.fixed_clock ? &fixed_node : &node, .context = w};
	w->target = (AthrillDeviceTargetOps){
		ABI(w->target), .time_now = now, .time_frequency_hz = frequency, .irq_set = irq, .irq_is_active = active,
		.console_write = c.console ? console_write : NULL, .console_read = c.console ? console_read : NULL,
		.restoring = restoring, .host_value = c.file ? host : NULL, .end_batch = batch
	};
	w->resources = (AthrillDeviceResourceOps){
		ABI(w->resources), .get_interrupt = interrupt, .request_tick = wake, .dma_request = c.dma ? dma : NULL,
		.get_uart_peripheral = c.chip ? peripheral : NULL, .uart_listen = c.chip ? chip_listen : NULL,
		.console_listen = c.console ? listen : NULL, .get_fixed_clock = c.fixed_clock ? fixed : NULL,
		.bus_connect = c.bus ? connect_bus : NULL, .bus_submit = c.bus ? submit : NULL,
		.bus_set_state = c.bus ? bus_state : NULL, .bus_frame_start = c.bus ? frame_start : NULL
	};
	AthrillDeviceCreateArgs create = {&w->target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&w->resources, w};
	if (part.model->create(&create, &w->instance) || part.model->connect(w->instance, &connect) ||
	    part.model->reset(w->instance)) {
		fail("opening", part.model->model_name);
	}
	if (outside) {
		w->outside = *outside;
	}
}

void close_world(World *w)
{
	w->alone = TRUE;
	part.model->destroy(w->instance);
	w->instance = NULL;
}

static uint64 image_word(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
{
	World *w = context;
	(void)name;
	(void)most;
	if (w->cursor >= COUNT(w->image) || (type > ATHRILL_STATE_TYPE_U64 && type != ATHRILL_STATE_TYPE_BOOL)) {
		fail("invalid field", name);
	}
	uint64 *word = &w->image[w->cursor++];
	size_t bytes = type == ATHRILL_STATE_TYPE_BOOL ? sizeof(int) : 1U << type;
	if (w->saving) {
		memcpy(word, field, bytes);
	} else {
		memcpy(field, word, bytes);
	}
	return *word;
}

void step(World *w, Event e)
{
	Outside *o = &w->outside;
	w->count = 0;
	o->clock = e.clock;
	switch (e.action) {
	case READ:
	case WRITE:
		access(w, e);
		break;
	case CHIP:
		record_speed(w);
		record(w, "received", (uint32)w->receive(w->chip, (uint8)e.value));
		break;
	case BUS: {
		uint8 byte = (uint8)e.value;
		AthrillDeviceBusFrame frame = {.data = &byte, .size = 1, .as.serial = o->serial};
		w->bus->received(w->listener, e.clock, &frame);
		break;
	}
	case TYPE:
		record(w, "typed", (uint32)w->type(w->console, (uint8)e.value));
		break;
	case KEY:
		o->stamp = e.clock;
		o->key = (uint8)e.value;
		o->pending = TRUE;
		break;
	case CTS:
		w->flow->set_cts(w->flow->controller, e.value & 1U);
		break;
	case SAVE:
	case LOAD: {
		const AthrillDeviceStateOps *state = part.model->state;
		AthrillStateIo io = {ATHRILL_STATE_ABI, sizeof(io), e.action == SAVE ? ATHRILL_STATE_SAVE : ATHRILL_STATE_LOAD,
			w, image_word};
		w->cursor = 0;
		w->saving = e.action == SAVE;
		state->fields(w->instance, &io);
		w->saving = FALSE;
		if (e.action == LOAD) {
			state->loaded(w->instance);
		}
		break;
	}
	case RESET:
		record(w, "status", (uint32)part.model->reset(w->instance));
		break;
	case TICK: {
		AthrillDeviceTickResult result = {0};
		if (part.model->tick(w->instance, e.clock, &result)) {
			fail("tick", part.model->model_name);
		}
		o->interval = result.next_event_interval;
		record(w, "interval", o->interval);
		record(w, "skip", result.can_skip);
		record(w, "contract", result.contract);
		break;
	}
	}
}

const char *difference(const World *a, const World *b)
{
	size_t n = a->count < b->count ? a->count : b->count;
	for (size_t i = 0; i < n; i++) {
		if (a->output[i].value != b->output[i].value || strcmp(a->output[i].name, b->output[i].name)) {
			return a->output[i].name;
		}
	}
	return a->count == b->count ? NULL : "output count";
}
