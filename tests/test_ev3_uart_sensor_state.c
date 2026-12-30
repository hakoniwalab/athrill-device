/* SPDX-License-Identifier: MIT */
#include "serial_state.h"

/* Inspect the private cursors and substitute the controller's baud callback. */
#define athrill_uart_peer_set_baud peer_baud
#include "ev3_uart_sensor.c"
#undef athrill_uart_peer_set_baud

static const AthrillDeviceModelOps *model = &athrill_device_ev3_uart_sensor_model;

sint32 peer_baud(const AthrillDeviceNode *node, uint32 baud)
{
	record(target(node->context), 'B', baud);
	return 0;
}

static sint32 sample_at(void *context, uint64 clock, AthrillDeviceEv3Sample *sample)
{
	Target *t = target(context);
	TEST_CHECK(clock <= t->clock);
	record(t, 'S', 0);
	t->events[t->count - 1].clock = clock;
	*sample = (AthrillDeviceEv3Sample){.angle = 123, .rate = -17, .distance = 0.4, .red = 0.5};
	return 0;
}

static sint32 source(void *context, const char *name, const AthrillDeviceEv3InputOps **ops, void **instance)
{
	static const AthrillDeviceEv3InputOps input = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(input), .sample_at = sample_at
	};
	TEST_CHECK(!strcmp(name, "value-source"));
	*ops = &input;
	*instance = context;
	return 0;
}

static sint32 gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	(void)target(context);
	TEST_CHECK(!strcmp(name, "tx-gpios") && index == 0);
	line->value = 9;
	return 0;
}

static sint32 drive(void *context, AthrillDeviceGpioLine line, std_bool level)
{
	TEST_CHECK(line.value == 9);
	record(target(context), 'G', level);
	return 0;
}

/* What a controller does that first runs up to now: a byte of the EV3 arrives while the sensor sends. */
static int arriving = -1;

static sint32 output(void *context, uint8 byte)
{
	if (arriving >= 0) {
		uint8 data = (uint8)arriving;
		arriving = -1;
		TEST_CHECK(model->uart->receive_byte(target(context)->chip, data) == 0);
	}
	record(target(context), 'T', byte);
	return 0;
}

static void open_sensor(Target *t, const char *kind, std_bool restoring_now)
{
	static const AthrillDeviceTargetOps ops = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops),
		.time_now = time_now, .time_frequency_hz = frequency, .restoring = restoring
	};
	static const AthrillDeviceResourceOps resources = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources),
		.get_ev3_input = source, .get_gpio = gpio, .gpio_drive = drive, .uart_send = output, .request_tick = wake
	};
	t->node = (AthrillDeviceNode){.matched_compatible = kind, .context = t};
	t->restoring = restoring_now;
	start(t, model, &ops, &t->node, &resources);
	TEST_CHECK(model->reset(t->chip) == 0);
	TEST_CHECK(t->count == (restoring_now ? 0U : 2U));
}

static void compare(const Target *a, const Target *b)
{
	compare_calls(a, b);
	const Sensor *s = a->chip, *r = b->chip;
	TEST_CHECK(s->line.baud == r->line.baud && s->line.break_active == r->line.break_active);
	TEST_CHECK(s->phase == r->phase && s->mode == r->mode && s->zero == r->zero);
	TEST_CHECK(s->due == r->due && s->remainder == r->remainder && s->watchdog == r->watchdog);
	TEST_CHECK(s->measure_due == r->measure_due && s->force == r->force && s->repeat == r->repeat);
	TEST_CHECK(s->written == r->written && s->sent == r->sent);
	TEST_CHECK(!memcmp(s->output + s->sent, r->output + r->sent, s->written - s->sent));
	TEST_CHECK(s->received == r->received && s->expected == r->expected);
	TEST_CHECK(!memcmp(s->command, r->command, s->received));
	TEST_CHECK(s->length == r->length && !memcmp(s->last, r->last, s->length));
}

static void send(Target *t, uint8 byte)
{
	TEST_CHECK(model->uart->receive_byte(t->chip, byte) == 0);
}

static void tick_next(Target *t)
{
	t->clock = deadline(t->chip);
	uint64 interval = tick_at(model, t);
	TEST_CHECK(interval == deadline(t->chip) - t->clock);
}

/* Each entry is a separate input or tick, including the last byte of a frame. */
static const int commands[] = {
	ACK, -1, -1, NACK, -1, -1, -1, -1, -1, -1, -1,
	0x43, 3, 0xff ^ 0x43 ^ 3, -1, -1, -1, -1, -1, -1, -1,
	0x44, 1, 0xff ^ 0x44 ^ 1, -1, -1, -1, -1, -1, -1, -1, -1,
	0x43, 4, 0xff ^ 0x43 ^ 4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1
};

static void operation(Target *t, int command_byte)
{
	if (command_byte == -1) {
		tick_next(t);
	} else {
		send(t, (uint8)command_byte);
	}
}

static void run(const char *kind, std_bool handshake)
{
	for (unsigned cut = 0; ; cut++) {
		Target a = {0}, b = {0};
		open_sensor(&a, kind, FALSE);
		Sensor *s = a.chip;
		unsigned step = 0;
		while (s->phase != WAIT_ACK) {
			if (step++ == cut) {
				open_sensor(&b, kind, TRUE);
				restore(model, &a, &b);
				compare(&a, &b);
			}
			tick_next(&a);
			if (b.chip) {
				tick_next(&b);
				compare(&a, &b);
			}
		}
		TEST_CHECK(a.events[a.count - 1].value == ACK);
		unsigned count = handshake ? sizeof(commands) / sizeof(commands[0]) : 0;
		for (unsigned i = 0; i <= count; i++) {
			if (step++ == cut) {
				open_sensor(&b, kind, TRUE);
				restore(model, &a, &b);
				compare(&a, &b);
			}
			if (i == count) {
				a.clock = s->watchdog;
				if (b.chip) {
					b.clock = a.clock;
					TEST_CHECK(tick_at(model, &b) == milliseconds(s, 500));
				}
				TEST_CHECK(tick_at(model, &a) == milliseconds(s, 500));
			} else {
				operation(&a, commands[i]);
				if (b.chip) {
					operation(&b, commands[i]);
				}
			}
			if (b.chip) {
				compare(&a, &b);
			}
		}
		TEST_CHECK(s->phase == BREAK && s->line.break_active);
		model->destroy(a.chip);
		if (!b.chip) {
			break;
		}
		model->destroy(b.chip);
	}
}

/* The four bytes of a distance, the last one with a NACK on its way. Then the same distance again. */
static void nack_while_sending(void)
{
	Target t = {0};
	open_sensor(&t, "lego,ev3-ultrasonic-sensor", FALSE);
	Sensor *s = t.chip;
	while (s->phase != WAIT_ACK) {
		tick_next(&t);
	}
	send(&t, ACK);
	while (s->written == 0 || s->sent != s->written - 1) {
		tick_next(&t);
	}
	unsigned before = t.count;
	arriving = NACK;
	while (t.count < before + 20) {
		tick_next(&t);
	}
	uint8 sent[8] = {0};
	unsigned count = 0;
	for (unsigned i = before; i < t.count && count < 8; i++) {
		if (t.events[i].call == 'T') {
			sent[count++] = (uint8)t.events[i].value;
		}
	}
	static const uint8 distance[] = {0xff ^ 0xc8 ^ 0x90 ^ 1, 0xc8, 0x90, 1, 0xff ^ 0xc8 ^ 0x90 ^ 1};
	TEST_CHECK(count >= 5 && !memcmp(sent, distance, 5));
	model->destroy(t.chip);
}

int main(void)
{
	nack_while_sending();
	run("lego,ev3-gyro-sensor", TRUE);
	run("lego,ev3-color-sensor", FALSE);
	run("lego,ev3-ultrasonic-sensor", FALSE);
	return 0;
}
