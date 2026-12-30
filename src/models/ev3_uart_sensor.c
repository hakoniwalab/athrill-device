/* SPDX-License-Identifier: MIT
 * EV3 kit §§4.4, 12, 14, 15. Message layout and mode names in docs/design/state/ev3-uart-sensor.md.
 */
#include "ev3_ports.h"
#include "athrill_clock_rate.h"
#include "athrill_protocol_uart.h"
#include "uart_flow.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

enum { START_BAUD = 2400, DATA_BAUD = 57600 };
enum { NACK = 2, ACK = 4, SELECT = 3, WRITE = 4 };
enum { NAME = 0, RAW = 1, SI = 3, SYMBOL = 4, FORMAT = 128 };
enum { BYTE = 0, SHORT = 1, WHITE_RAW = 1020 };

typedef struct {
	const char *name, *symbol;
	float minimum, maximum, scale;
	uint8 count, type, digits, decimals;
} Mode;

static const Mode colour[] = {
	{ "COL-REFLECT", "pct", 0, 100, 1, 1, BYTE, 3, 0 },
	{ "COL-AMBIENT", "pct", 0, 100, 1, 1, BYTE, 3, 0 },
	{ "COL-COLOR", "col", 0, 8, 1, 1, BYTE, 1, 0 },
	{ "REF-RAW", "raw", 0, WHITE_RAW, 1, 2, SHORT, 4, 0 },
	{ "RGB-RAW", "raw", 0, WHITE_RAW, 1, 3, SHORT, 4, 0 },
	{ "COL-CAL", "raw", 0, WHITE_RAW, 1, 4, SHORT, 4, 0 }
};

static const Mode ultrasonic[] = {
	{ "US-DIST-CM", "cm", 0, 2550, 0.1f, 1, SHORT, 5, 1 },
	{ "US-DIST-IN", "inch", 0, 1003, 0.1f, 1, SHORT, 5, 1 },
	{ "US-LISTEN", "bin", 0, 1, 1, 1, BYTE, 1, 0 },
	{ "US-SI-CM", "cm", 0, 2550, 0.1f, 1, SHORT, 5, 1 },
	{ "US-SI-IN", "inch", 0, 1003, 0.1f, 1, SHORT, 5, 1 },
	{ "US-DC-CM", "cm", 0, 2550, 0.1f, 1, SHORT, 5, 1 },
	{ "US-DC-IN", "inch", 0, 1003, 0.1f, 1, SHORT, 5, 1 }
};

static const Mode gyro[] = {
	{ "GYRO-ANG", "deg", -32768, 32767, 1, 1, SHORT, 5, 0 },
	{ "GYRO-RATE", "d/s", -440, 440, 1, 1, SHORT, 4, 0 },
	{ "GYRO-FAS", "d/s", -440, 440, 1, 1, SHORT, 4, 0 },
	{ "GYRO-G&A", "deg", -32768, 32767, 1, 2, SHORT, 5, 0 },
	{ "GYRO-CAL", "raw", -32768, 32767, 1, 4, SHORT, 5, 0 }
};

typedef struct {
	const Mode *modes;
	uint8 type, count, views;
} Description;

static const Description descriptions[] = {
	[COLOUR] = { colour, 29, 6, 3 },
	[ULTRASONIC] = { ultrasonic, 30, 7, 3 },
	[GYRO] = { gyro, 32, 5, 3 }
};

typedef enum { BREAK, ANNOUNCING, WAIT_ACK, RUNNING } Phase;

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceNode *node;
	const AthrillDeviceResourceOps *resources;
	void *context;
	Ev3Source source;
	const Description *description;
	UartFlow *flow;
	AthrillClockRate rate;
	AthrillDeviceGpioLine tx_pin;
	AthrillDeviceUartLine line;
	Phase phase;
	SensorKind kind;
	uint64 due, remainder, watchdog, measure_due;
	uint8 mode, output[128], written, sent;
	uint8 command[34], received, expected;
	uint8 last[8], length;
	std_bool repeat, force;
	double zero;
} Sensor;

static uint64 milliseconds(const Sensor *sensor, unsigned ms)
{
	return athrill_clocks_of_counts_up(sensor->rate, ms, 1000);
}

static void put32(uint8 *bytes, uint32 value)
{
	for (unsigned i = 0; i < 4; i++) {
		bytes[i] = value >> (i * 8);
	}
}

static void put_float(uint8 *bytes, float value)
{
	uint32 bits;
	memcpy(&bits, &value, sizeof(bits));
	put32(bytes, bits);
}

static void append(Sensor *sensor, uint8 header, uint8 info, const uint8 *payload, unsigned length)
{
	uint8 *out = &sensor->output[sensor->written];
	unsigned size = 1;
	while (size < length) {
		size *= 2;
		header += 8;
	}
	*out++ = header;
	uint8 check = 0xff ^ header;
	if ((header & 0xc0) == 0x80) {
		*out++ = info;
		check ^= info;
	}
	for (unsigned i = 0; i < size; i++) {
		uint8 byte = i < length ? payload[i] : 0;
		*out++ = byte;
		check ^= byte;
	}
	*out++ = check;
	sensor->written = (uint8)(out - sensor->output);
}

static void announce_type(Sensor *sensor)
{
	const Description *description = sensor->description;
	uint8 modes[] = { description->count - 1, description->views - 1 };
	uint8 speed[4];
	put32(speed, DATA_BAUD);
	append(sensor, 0x40, 0, &description->type, 1);
	append(sensor, 0x41, 0, modes, 2);
	append(sensor, 0x42, 0, speed, 4);
}

static void announce_mode(Sensor *sensor)
{
	const Mode *mode = &sensor->description->modes[sensor->mode];
	uint8 header = 0x80 | sensor->mode;
	uint8 range[8];
	uint8 format[] = { mode->count, mode->type, mode->digits, mode->decimals };
	append(sensor, header, NAME, (const uint8 *)mode->name, strlen(mode->name));
	put_float(range, mode->minimum);
	put_float(range + 4, mode->maximum);
	append(sensor, header, RAW, range, 8);
	put_float(range, mode->minimum * mode->scale);
	put_float(range + 4, mode->maximum * mode->scale);
	append(sensor, header, SI, range, 8);
	append(sensor, header, SYMBOL, (const uint8 *)mode->symbol, strlen(mode->symbol));
	append(sensor, header, FORMAT, format, 4);
	if (!sensor->mode) {
		sensor->output[sensor->written++] = ACK;
	}
}

/* A restored state can have a NaN as the origin of the angle: it reads as 0. */
static int rounded(double value)
{
	if (isnan(value)) {
		return 0;
	}
	if (value <= -32768) {
		return -32768;
	}
	if (value >= 32767) {
		return 32767;
	}
	return (int)round(value);
}

/* Zero light means no target. Dim neutral surfaces are black, bright ones
 * white. Use the dominant primary, with red plus green for yellow or brown. */
static int colour_number(const AthrillDeviceEv3Sample *sample)
{
	double red = sample->red, green = sample->green, blue = sample->blue;
	double peak = fmax(red, fmax(green, blue));
	if (peak == 0) {
		return 0;
	}
	if (peak < 0.1) {
		return 1;
	}
	if (fmin(red, fmin(green, blue)) >= peak * 0.8) {
		return 6;
	}
	if (blue == peak) {
		return 2;
	}
	if (red >= peak * 0.6 && green >= peak * 0.6 && blue < peak * 0.6) {
		return peak < 0.5 ? 7 : 4;
	}
	return green > red ? 3 : 5;
}

static void colour_data(const Sensor *sensor, const AthrillDeviceEv3Sample *sample, int *values)
{
	/* Scale a white floor to the advertised full scale, 1020 per component. */
	switch (sensor->mode) {
	case 0:
		values[0] = rounded(sample->reflected);
		break;
	case 1:
		values[0] = rounded(sample->ambient);
		break;
	case 2:
		values[0] = colour_number(sample);
		break;
	case 3:
		values[0] = rounded(sample->reflected * WHITE_RAW / 100);
		values[1] = rounded(sample->ambient * WHITE_RAW / 100);
		break;
	case 4:
		values[0] = rounded(sample->red * WHITE_RAW);
		values[1] = rounded(sample->green * WHITE_RAW);
		values[2] = rounded(sample->blue * WHITE_RAW);
		break;
	default:
		break;
	}
}

static void gyro_data(const Sensor *sensor, const AthrillDeviceEv3Sample *sample, int *values)
{
	int angle = rounded(sample->angle - sensor->zero);
	int rate = rounded(fmax(-440, fmin(440, sample->rate)));
	switch (sensor->mode) {
	case 0:
		values[0] = angle;
		break;
	case 1:
	case 2:
		values[0] = rate;
		break;
	case 3:
		values[0] = angle;
		values[1] = rate;
		break;
	default:
		break;
	}
}

static unsigned distance_mm(const AthrillDeviceEv3Sample *sample)
{
	return sample->distance >= 2.55 ? 2550 : (unsigned)rounded(sample->distance * 1000);
}

static uint64 measure_time(const Sensor *sensor, const AthrillDeviceEv3Sample *sample)
{
	if (sensor->kind != ULTRASONIC || sensor->mode == 2) {
		return milliseconds(sensor, 1);
	}
	/* Round trip at about 333 m/s, with a minimum interval of 1 ms. */
	unsigned usec = distance_mm(sample) * 6;
	return athrill_clocks_of_counts_up(sensor->rate, usec < 1000 ? 1000 : usec, 1000000);
}

static void encode(const Sensor *sensor, const AthrillDeviceEv3Sample *sample, uint8 *data)
{
	int values[4] = {0};
	const Mode *mode = &sensor->description->modes[sensor->mode];
	if (sensor->kind == COLOUR) {
		colour_data(sensor, sample, values);
	} else if (sensor->kind == GYRO) {
		gyro_data(sensor, sample, values);
	} else if (sensor->mode != 2) {
		unsigned mm = distance_mm(sample);
		values[0] = (sensor->mode & 1) ? rounded(mm / 2.54) : (int)mm;
	}
	for (unsigned i = 0; i < mode->count; i++) {
		if (mode->type == BYTE) {
			data[i] = (uint8)values[i];
		} else {
			data[2 * i] = (uint8)values[i];
			data[2 * i + 1] = (uint16)values[i] >> 8;
		}
	}
}

static void schedule_byte(Sensor *sensor, uint64 clock)
{
	sensor->due = clock + athrill_clocks_of_counts_rest(sensor->rate, 10,
		sensor->line.baud, &sensor->remainder);
}

static void send_value(Sensor *sensor, uint64 clock)
{
	sensor->written = sensor->sent = 0;
	append(sensor, 0xc0 | sensor->mode, 0, sensor->last, sensor->length);
	sensor->repeat = FALSE;
	schedule_byte(sensor, clock);
}

static sint32 measure(Sensor *sensor, uint64 clock)
{
	AthrillDeviceEv3Sample sample;
	if (sensor->source.ops->sample_at(sensor->source.instance, clock, &sample) != 0) {
		return -1;
	}
	const Mode *mode = &sensor->description->modes[sensor->mode];
	uint8 data[8] = {0};
	encode(sensor, &sample, data);
	unsigned length = mode->count * (mode->type + 1);
	if (sensor->force || length != sensor->length || memcmp(data, sensor->last, length)) {
		memcpy(sensor->last, data, length);
		sensor->length = length;
		sensor->force = FALSE;
		sensor->repeat = TRUE;
	}
	sensor->measure_due = clock + measure_time(sensor, &sample);
	if (sensor->repeat && sensor->due == ATHRILL_DEVICE_NO_EVENT) {
		send_value(sensor, clock);
	}
	return 0;
}

static void set_break(Sensor *sensor, std_bool active)
{
	sensor->line.break_active = active;
	if (sensor->tx_pin.value) {
		sensor->resources->gpio_drive(sensor->context, sensor->tx_pin, !active);
	}
}

/* A pin-level controller times the characters itself. The others use the
 * rate of line_state, and the call has no effect there. */
static void set_baud(Sensor *sensor, uint32 baud)
{
	sensor->line.baud = baud;
	athrill_uart_peer_set_baud(sensor->node, baud);
}

static void restart(Sensor *sensor, uint64 clock)
{
	sensor->phase = BREAK;
	set_baud(sensor, START_BAUD);
	sensor->due = clock + milliseconds(sensor, 500);
	sensor->watchdog = sensor->measure_due = ATHRILL_DEVICE_NO_EVENT;
	sensor->written = sensor->sent = sensor->received = sensor->length = 0;
	sensor->repeat = sensor->force = FALSE;
	sensor->zero = 0;
	set_break(sensor, TRUE);
}

static void begin_mode(Sensor *sensor, uint64 clock)
{
	if (sensor->phase == BREAK) {
		set_break(sensor, FALSE);
		sensor->phase = ANNOUNCING;
		sensor->mode = sensor->description->count - 1;
		announce_type(sensor);
	}
	announce_mode(sensor);
	/* Round the cumulative character time, including fractional clocks. */
	sensor->remainder = sensor->line.baud - 1;
	schedule_byte(sensor, clock);
}

static std_bool matches_baud(const Sensor *sensor)
{
	if (!sensor->flow) {
		return TRUE;
	}
	uint32 baud = sensor->flow->baud;
	uint32 expected = sensor->line.baud;
	return baud >= expected * 97 / 100 && baud <= expected * 103 / 100;
}

/* Sending can bring a byte of the EV3 here, which asks for what is due. So the state goes on first. */
static void transmit(Sensor *sensor, uint64 clock)
{
	uint8 byte = sensor->output[sensor->sent++];
	if (sensor->sent < sensor->written) {
		schedule_byte(sensor, clock);
	} else {
		sensor->sent = sensor->written = 0;
		sensor->due = ATHRILL_DEVICE_NO_EVENT;
		if (sensor->phase == ANNOUNCING) {
			if (sensor->mode) {
				sensor->mode--;
				sensor->due = clock + milliseconds(sensor, 10);
			} else {
				sensor->phase = WAIT_ACK;
				sensor->watchdog = clock + milliseconds(sensor, 80);
			}
		} else if (sensor->repeat && sensor->length) {
			send_value(sensor, clock);
		}
	}
	if (matches_baud(sensor)) {
		sensor->resources->uart_send(sensor->context, byte);
	}
}

static uint64 deadline(const Sensor *sensor)
{
	uint64 due = sensor->due;
	if (sensor->watchdog < due) {
		due = sensor->watchdog;
	}
	return sensor->measure_due < due ? sensor->measure_due : due;
}

static sint32 advance(Sensor *sensor, uint64 now)
{
	uint64 clock;
	while ((clock = deadline(sensor)) <= now && clock != ATHRILL_DEVICE_NO_EVENT) {
		if (clock == sensor->watchdog) {
			restart(sensor, clock);
		} else if (clock == sensor->measure_due) {
			if (measure(sensor, clock) != 0) {
				return -1;
			}
		} else if (!sensor->written) {
			begin_mode(sensor, clock);
		} else {
			transmit(sensor, clock);
		}
	}
	return 0;
}

static sint32 command(Sensor *sensor, uint64 clock)
{
	const uint8 *bytes = sensor->command;
	uint8 check = 0xff;
	for (unsigned i = 0; i < sensor->expected; i++) {
		check ^= bytes[i];
	}
	if (check) {
		return 0;
	}
	if (bytes[0] == (0x40 | SELECT) && bytes[1] < sensor->description->count) {
		sensor->mode = bytes[1];
		sensor->force = TRUE;
		sensor->repeat = FALSE;
		sensor->length = 0;
		sensor->measure_due = clock;
	} else if ((bytes[0] & 0xc7) == (0x40 | WRITE) && sensor->kind == GYRO &&
	           (bytes[1] == 0 || bytes[1] == 1 || bytes[1] == 0x11)) {
		/* A reset changes the origin of the relative angle. */
		AthrillDeviceEv3Sample sample;
		if (sensor->source.ops->sample_at(sensor->source.instance, clock, &sample) != 0) {
			return -1;
		}
		sensor->zero = sample.angle;
		sensor->force = TRUE;
	}
	return 0;
}

static sint32 receive_byte(void *instance, uint8 data)
{
	Sensor *sensor = instance;
	if (!sensor->description) {
		return 0;
	}
	uint64 clock = sensor->target_ops->time_now(sensor->target);
	if (advance(sensor, clock) != 0) {
		return -1;
	}
	if (!matches_baud(sensor)) {
		return 0;
	}
	if (!sensor->received && sensor->phase == WAIT_ACK && data == ACK) {
		sensor->phase = RUNNING;
		set_baud(sensor, DATA_BAUD);
		sensor->remainder = DATA_BAUD - 1;
		sensor->watchdog = clock + milliseconds(sensor, EV3_WATCHDOG_MS);
		sensor->measure_due = clock;
		sensor->force = TRUE;
	} else if (sensor->phase != RUNNING) {
		return 0;
	} else if (!sensor->received && data == NACK) {
		sensor->watchdog = clock + milliseconds(sensor, EV3_WATCHDOG_MS);
		if (sensor->length) {
			sensor->repeat = TRUE;
			if (sensor->due == ATHRILL_DEVICE_NO_EVENT) {
				send_value(sensor, clock);
			}
		}
	} else {
		if (!sensor->received) {
			if ((data & 0xc0) != 0x40 || ((data >> 3) & 7) > 5) {
				return 0;
			}
			sensor->expected = 2 + (1U << ((data >> 3) & 7));
		}
		sensor->command[sensor->received++] = data;
		if (sensor->received == sensor->expected) {
			sensor->received = 0;
			if (command(sensor, clock) != 0) {
				return -1;
			}
		}
	}
	if (sensor->resources->request_tick) {
		sensor->resources->request_tick(sensor->context);
	}
	return 0;
}

static void bind(void *instance, UartFlow *flow)
{
	Sensor *sensor = instance;
	sensor->flow = flow;
}

static AthrillDeviceUartLine line_state(void *instance)
{
	const Sensor *sensor = instance;
	return sensor->line;
}

static const AthrillDeviceUartLineOps uart = {
	{ { ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(uart), receive_byte }, bind, NULL },
	line_state
};

static sint32 identify(const AthrillDeviceCreateArgs *args, SensorKind *kind)
{
	const AthrillDeviceNode *node = args->node;
	if (!strcmp(node->matched_compatible, "lego,ev3-color-sensor")) {
		*kind = COLOUR;
	} else if (!strcmp(node->matched_compatible, "lego,ev3-gyro-sensor")) {
		*kind = GYRO;
	} else if (!strcmp(node->matched_compatible, "lego,ev3-ultrasonic-sensor")) {
		*kind = ULTRASONIC;
	} else {
		uint32 port;
		if (node->ops->get_u32(node->context, "athrill,port", 0, &port) != 0 || !port || port > 4) {
			return -1;
		}
		return ev3_sensor_kind(args, port, kind);
	}
	return 0;
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	if (!args->target_ops->time_now || !args->target_ops->time_frequency_hz) {
		return -1;
	}
	Sensor *sensor = calloc(1, sizeof(*sensor));
	if (!sensor) {
		return -1;
	}
	sensor->target_ops = args->target_ops;
	sensor->target = args->target;
	sensor->node = args->node;
	sensor->rate.hz = sensor->target_ops->time_frequency_hz(sensor->target);
	if (!sensor->rate.hz || identify(args, &sensor->kind) != 0) {
		free(sensor);
		return -1;
	}
	if (sensor->kind >= COLOUR) {
		sensor->description = &descriptions[sensor->kind];
		sensor->line.baud = START_BAUD;
	}
	*instance = sensor;
	return 0;
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Sensor *sensor = instance;
	sensor->resources = args->resources;
	sensor->context = args->context;
	if (!sensor->description) {
		return 0;
	}
	if (ev3_source(args, &sensor->source) != 0 || !args->resources->uart_send) {
		return -1;
	}
	if (args->resources->get_gpio && args->resources->gpio_drive) {
		args->resources->get_gpio(args->context, "tx-gpios", 0, &sensor->tx_pin);
	}
	return 0;
}

static sint32 reset(void *instance)
{
	Sensor *sensor = instance;
	if (sensor->description) {
		const AthrillDeviceTargetOps *ops = sensor->target_ops;
		if (ops->abi_minor >= 36U && ops->struct_size >= sizeof(*ops) &&
		    ops->restoring && ops->restoring(sensor->target)) {
			return 0;
		}
		restart(sensor, sensor->target_ops->time_now(sensor->target));
	}
	return 0;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Sensor *sensor = instance;
	result->can_skip = TRUE;
	result->contract = ATHRILL_DEVICE_TICK_NONE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	if (sensor->description) {
		if (advance(sensor, now) != 0) {
			return -1;
		}
		result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
		result->next_event_interval = deadline(sensor) - now;
	}
	return 0;
}

static void sensor_fields(void *instance, const AthrillStateIo *io)
{
	Sensor *sensor = instance;
	if (!sensor->description) {
		return;
	}
	uint32 baud = ATHRILL_STATE_U32(io, sensor, line.baud, DATA_BAUD);
	if (!baud) {
		io->refuse(io->context, "zero sensor baud");
	}
	ATHRILL_STATE_BOOL(io, sensor, line.break_active);
	ATHRILL_STATE_U32(io, sensor, phase, RUNNING);
	ATHRILL_STATE_U64(io, sensor, due);
	ATHRILL_STATE_U64(io, sensor, remainder);
	ATHRILL_STATE_U64(io, sensor, watchdog);
	ATHRILL_STATE_U64(io, sensor, measure_due);
	ATHRILL_STATE_U8(io, sensor, mode, sensor->description->count - 1);
	unsigned written = ATHRILL_STATE_U8(io, sensor, written, sizeof(sensor->output));
	unsigned sent = ATHRILL_STATE_U8(io, sensor, sent, written);
	if (written && sent == written) {
		io->refuse(io->context, "empty sensor transmission");
	}
	for (unsigned i = sent; i < written; i++) {
		ATHRILL_STATE_U8(io, sensor, output[i], UINT8_MAX);
	}
	unsigned expected = ATHRILL_STATE_U8(io, sensor, expected, sizeof(sensor->command));
	unsigned received = ATHRILL_STATE_U8(io, sensor, received, sizeof(sensor->command) - 1);
	if (received && received >= expected) {
		io->refuse(io->context, "invalid partial sensor command");
	}
	for (unsigned i = 0; i < received; i++) {
		ATHRILL_STATE_U8(io, sensor, command[i], UINT8_MAX);
	}
	unsigned length = ATHRILL_STATE_U8(io, sensor, length, sizeof(sensor->last));
	for (unsigned i = 0; i < length; i++) {
		ATHRILL_STATE_U8(io, sensor, last[i], UINT8_MAX);
	}
	ATHRILL_STATE_BOOL(io, sensor, repeat);
	ATHRILL_STATE_BOOL(io, sensor, force);
	ATHRILL_STATE_F64(io, sensor, zero);
}

static const AthrillDeviceStateOps sensor_state = {
	ATHRILL_STATE_ABI, sizeof(AthrillDeviceStateOps), "lego,ev3-color-sensor", 1, NULL, sensor_fields, NULL, NULL
};

const AthrillDeviceModelOps athrill_device_ev3_uart_sensor_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "ev3-uart-sensor", .model_version = "1", .create = create, .destroy = free,
	.uart = &uart.flow.uart, .connect = connect, .reset = reset, .tick = tick, .state = &sensor_state
};
