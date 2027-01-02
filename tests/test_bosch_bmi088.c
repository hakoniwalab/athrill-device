/* SPDX-License-Identifier: MIT */
/* docs/design/state/bosch-bmi088.md, whose numbers stand here. */
#include "models.h"
#include "state_image.h"

#include <math.h>
#include <stddef.h>

enum { HZ = 64000000 };
enum { ACCEL, GYRO };

typedef struct {
	AthrillDeviceNode node;
	void *instance;
	uint64 now, period;
	float32 acceleration[3], angular_velocity[3], temperature;
	uint32 pins, periods, ticks, kind;
	std_bool pin, ideal, turned, latest_only, moving;
} World;

static const AthrillDeviceModelOps *const models[] = {&athrill_device_bosch_bmi088_accel_model, &athrill_device_bosch_bmi088_gyro_model};
static const AthrillDeviceModelOps *model = &athrill_device_bosch_bmi088_gyro_model;		/* of the world that began last */
static uint64 zero_hz = HZ;

static sint32 property(void *context, const char *name, const void **data, uint32 *length)
{
	static const uint32 phandle = 1;
	const World *w = context;
	*data = &phandle;
	*length = sizeof(phandle);
	return !strcmp(name, "value-source") || (!strcmp(name, "athrill,ideal-filters") && w->ideal) ? 0 : -1;
}

static sint32 string(void *context, const char *name, uint32 index, const char **value)
{
	*value = "yaw-90";
	return strcmp(name, "athrill,mount-rotation") || index || !((World *)context)->turned ? -1 : 0;
}

static uint64 now(void *context) { return ((World *)context)->now; }
static uint64 frequency(void *context) { (void)context; return zero_hz; }

static void values_at(const World *w, uint64 time, AthrillDeviceSensorSample *sample)
{
	memcpy(sample->acceleration, w->acceleration, sizeof(w->acceleration));
	memcpy(sample->angular_velocity, w->angular_velocity, sizeof(w->angular_velocity));
	sample->temperature_c = w->temperature;
	if (w->moving) {		/* the number of the sample period it is in */
		sample->acceleration[0] = (float32)(time / 40000U) * 9.80665F * 24.0F / 32768.0F;
		sample->angular_velocity[0] = (float32)(time / 32000U) / 16.384F / 57.29577951F;
	}
}

static sint32 latest(void *instance, AthrillDeviceSensorSample *sample)
{
	values_at(instance, ((World *)instance)->now, sample);
	return 0;
}

static sint32 at_time(void *instance, uint64 time, AthrillDeviceSensorSample *sample)
{
	TEST_CHECK(time <= ((World *)instance)->now);
	values_at(instance, time, sample);
	return 0;
}

static const AthrillDeviceTargetOps target = {
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target), .time_now = now, .time_frequency_hz = frequency
};
static const AthrillDeviceValueProviderOps history = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(history),
	.sensor_sample = latest, .sensor_sample_at = at_time
};

static sint32 value_source(void *context, const char *name, AthrillDeviceValueSource *source)
{
	source->ops = &history;
	source->instance = context;
	return strcmp(name, "value-source") ? -1 : 0;
}

static sint32 gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	line->value = 7;
	return strcmp(name, "int-gpios") || index || ((World *)context)->latest_only ? -1 : 0;
}

static sint32 drive(void *context, AthrillDeviceGpioLine line, std_bool level)
{
	World *w = context;
	TEST_CHECK(line.value == 7U);
	w->pin = level;
	w->pins++;
	return 0;
}

static void wake(void *context) { ((World *)context)->ticks++; }

static sint32 sample_period(void *instance, uint32 kind, uint64 period)
{
	World *w = instance;
	w->kind = kind;
	w->period = period;
	w->periods++;
	return 0;
}

static const AthrillDeviceSamplePeriodOps periods = {
	ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(AthrillDeviceSamplePeriodOps), sample_period
};

static sint32 period_of(void *context, const char *name, const AthrillDeviceSamplePeriodOps **ops, void **instance)
{
	*ops = &periods;
	*instance = context;
	return strcmp(name, "value-source") ? -1 : 0;
}

static const AthrillDeviceResourceOps resources = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(resources),
	.get_value_source = value_source, .get_gpio = gpio, .gpio_drive = drive, .request_tick = wake, .get_sample_period = period_of
};

static void begin(World *w, uint32 which)
{
	model = models[which];
	static const AthrillDeviceNodeOps ops = {.get_property = property, .get_string = string};
	w->node = (AthrillDeviceNode){.ops = &ops, .context = w, .matched_compatible = which == ACCEL ? "bosch,bmi088-accel" : "bosch,bmi088-gyro"};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	TEST_CHECK(!model->create(&create, &w->instance));
	TEST_CHECK(!model->connect(w->instance, &connect) && !model->reset(w->instance));
	TEST_CHECK(w->pins == 1U && w->pin == (which == ACCEL));		/* Z01: told in any case, not active */
}

static void stop(World *w) { model->destroy(w->instance); }
static void chip_select(World *w, std_bool on) { model->spi->set_chip_select(w->instance, on); }
static uint8 byte(World *w, uint8 mosi) { return model->spi->exchange_byte(w->instance, mosi); }

static void command(World *w, uint32 which, uint8 address)
{
	chip_select(w, TRUE);
	TEST_CHECK(byte(w, 0x80U | address) == 0U && (which == GYRO || byte(w, 0x55) == 0U));
}

/* U9 */
static void to_spi(World *w)
{
	chip_select(w, TRUE);
	chip_select(w, FALSE);
}

static uint8 get(World *w, uint32 which, uint8 address)
{
	command(w, which, address);
	uint8 value = byte(w, 0);
	chip_select(w, FALSE);
	return value;
}

static void put(World *w, uint8 address, uint8 value)
{
	chip_select(w, TRUE);
	TEST_CHECK(byte(w, address) == 0U && byte(w, value) == 0U);
	chip_select(w, FALSE);
}

static uint64 tick(World *w)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!model->tick(w->instance, w->now, &result));
	TEST_CHECK(result.contract == ATHRILL_DEVICE_TICK_DEADLINE && result.can_skip);
	return result.next_event_interval;
}

static sint32 word(World *w)
{
	uint8 low = byte(w, 0);
	return (int16_t)(low | byte(w, 0) << 8);
}

/* As PX4 sets each of them: 5 samples of 1600 Hz, or of 2000 Hz. */
static void set_up(World *w, uint32 which)
{
	static const uint8 accel[][2] = {
		{0x7c, 0}, {0x7d, 4}, {0x40, 0xac}, {0x41, 3}, {0x46, 35}, {0x47, 0}, {0x48, 3}, {0x49, 0x50}, {0x53, 8}, {0x58, 2}
	};
	static const uint8 gyro[][2] = {
		{0x0f, 0}, {0x10, 0}, {0x15, 0x40}, {0x16, 0x0c}, {0x18, 4}, {0x1e, 0x88}, {0x3d, 5}, {0x3e, 0x40}
	};
	if (which == ACCEL) {
		to_spi(w);
		for (uint32 n = 0; n < sizeof(accel) / sizeof(accel[0]); n++) {
			put(w, accel[n][0], accel[n][1]);
		}
	} else {
		for (uint32 n = 0; n < sizeof(gyro) / sizeof(gyro[0]); n++) {
			put(w, gyro[n][0], gyro[n][1]);
		}
	}
}

/* T1 The registers: after a reset, what each keeps, and what is refused. */
typedef struct { uint8 at, reset, keep, good; } Row;
static const Row rows[2][12] = {
	{{0x40, 0xa8, 0xff, 0xac}, {0x41, 1, 3, 2}, {0x45, 0x80, 0x80, 0x80}, {0x46, 0, 0xff, 0x5a}, {0x47, 2, 0x1f, 0x15}, {0x48, 2, 3, 1},
	 {0x49, 0x10, 0x50, 0x40}, {0x53, 0, 0x0e, 0x0a}, {0x54, 0, 0x0e, 0x04}, {0x58, 0, 2, 2}, {0x7c, 3, 3, 1}, {0x7d, 0, 4, 4}},
	{{0x0f, 0, 7, 4}, {0x10, 0x80, 0x87, 0x83}, {0x11, 0, 0x80, 0x80}, {0x15, 0, 0x40, 0x40}, {0x16, 0x0f, 0x0f, 6}, {0x18, 0, 4, 4},
	 {0x1e, 8, 0x88, 0x80}, {0x3d, 0, 0x7f, 0x55}, {0x3e, 0, 0xc0, 0x80}}
};
static const uint32 row_count[2] = {12, 9};

static std_bool allowed(uint32 which, uint8 at, uint8 value)
{
	if (which == ACCEL) {
		return at != 0x40U || ((value & 0x0fU) >= 5U && (value & 0x0fU) <= 0x0cU && value >= 0x80U && value < 0xb0U);
	}
	return !(at == 0x0fU && (value & 7U) > 4U) && !(at == 0x3eU && (value & 0xc0U) == 0xc0U);
}

static void registers(uint32 which)
{
	World w = {0};
	begin(&w, which);
	if (which == ACCEL) {			/* T05 */
		chip_select(&w, TRUE);
		TEST_CHECK(byte(&w, 0x41) == 0xffU && byte(&w, 3) == 0xffU);
		chip_select(&w, FALSE);
	}
	for (uint32 at = 0; at < 128U; at++) {
		uint32 r = 0;
		while (r < row_count[which] && rows[which][r].at != at) {
			r++;
		}
		if (r < row_count[which]) {
			const Row *row = &rows[which][r];
			TEST_CHECK(get(&w, which, (uint8)at) == row->reset);
			for (uint32 value = 0; value < 256U; value++) {
				uint8 kept = (uint8)((value | (at == 0x10U && which == GYRO ? 0x80U : 0U)) & row->keep);
				put(&w, (uint8)at, row->good);
				put(&w, (uint8)at, (uint8)value);
				TEST_CHECK(get(&w, which, (uint8)at) == (allowed(which, (uint8)at, kept) ? kept : row->good));
			}
			put(&w, which == ACCEL ? 0x7e : 0x14, 0xb5);			/* not the reset */
			put(&w, (uint8)at, row->good);
			TEST_CHECK(get(&w, which, (uint8)at) == row->good);
			put(&w, which == ACCEL ? 0x7e : 0x14, 0xb6);
			TEST_CHECK(get(&w, which, (uint8)at) == row->reset);
		} else {
			uint8 is = at == 0U ? (which == ACCEL ? 0x1eU : 0x0fU) : 0U;
			if (which == ACCEL) {
				is = at == 3U ? 0x10U : at == 0x25U || at == 0x26U || at == 0x22U ? 0x80U : is;
			} else {
				is = at == 0x0aU ? 0x80U : at == 0x3cU ? 0x10U : is;
			}
			TEST_CHECK(get(&w, which, (uint8)at) == is);
			put(&w, (uint8)at, 0x21);
			TEST_CHECK(get(&w, which, (uint8)at) == is);
		}
	}
	TEST_CHECK(!w.periods || which == GYRO);
	stop(&w);
}

/* T02 to T04: the address goes on, and W04: an error is kept until a reset. */
static void transactions(void)
{
	World w = {0};
	begin(&w, ACCEL);
	to_spi(&w);
	chip_select(&w, TRUE);
	TEST_CHECK(byte(&w, 0x46) == 0U && byte(&w, 0x12) == 0U && byte(&w, 0x13) == 0U && byte(&w, 1) == 0U);
	chip_select(&w, FALSE);
	command(&w, ACCEL, 0x45);
	TEST_CHECK(byte(&w, 0) == 0x80U && byte(&w, 0) == 0x12U && byte(&w, 0) == 0x13U && byte(&w, 0) == 1U && byte(&w, 0) == 0x10U);
	chip_select(&w, FALSE);
	command(&w, ACCEL, 0x7d);
	TEST_CHECK(byte(&w, 0) == 0U && byte(&w, 0) == 0U && byte(&w, 0) == 0U && byte(&w, 0) == 0x1eU);	/* 7F, then 00 */
	chip_select(&w, FALSE);
	TEST_CHECK(get(&w, ACCEL, 2) == 0U);
	put(&w, 0x40, 0xa4);
	TEST_CHECK(get(&w, ACCEL, 2) == 4U && get(&w, ACCEL, 0x40) == 0xa8U);
	put(&w, 0x40, 0xa9);
	TEST_CHECK(get(&w, ACCEL, 2) == 4U && get(&w, ACCEL, 0x40) == 0xa9U);
	put(&w, 0x7e, 0xb6);
	TEST_CHECK(get(&w, ACCEL, 2) == 0U && get(&w, ACCEL, 0x40) == 0xa8U);
	stop(&w);
	w = (World){0};
	begin(&w, GYRO);
	put(&w, 0x0f, 7);
	TEST_CHECK(get(&w, GYRO, 2) == 0U && get(&w, GYRO, 0x0f) == 0U);
	command(&w, GYRO, 0x3f);
	TEST_CHECK(byte(&w, 0) == 0U && byte(&w, 0) == 0U);		/* U5 */
	chip_select(&w, FALSE);
	stop(&w);
}

/* V01 V02: scales, axes, limits, temperature and time. */
static void values(void)
{
	static const float32 g = 9.80665F, degree = 1.0F / 57.29577951F;
	for (uint32 turned = 0; turned < 2U; turned++) {
		World w = {.ideal = TRUE, .turned = turned};
		begin(&w, ACCEL);
		set_up(&w, ACCEL);
		w.acceleration[0] = g;
		w.acceleration[1] = -g / 2.0F;
		w.acceleration[2] = 2.0F * g;
		w.temperature = 31.06F;
		w.now = 3 * (uint64)HZ + HZ / 4 + 1;
		for (uint32 range = 0; range < 4U; range++) {
			sint32 one = 32768 / (3 << range), scaled = (32768 * 2 / (3 << range) + 1) / 2;
			put(&w, 0x41, (uint8)range);
			command(&w, ACCEL, 0x12);
			sint32 x = word(&w), y = word(&w), z = word(&w);
			if (turned) {			/* the chip's x is the board's y, its y the board's -x */
				sint32 old = x;
				x = y;
				y = old;
				TEST_CHECK(y == -(scaled / 2) || y == -((scaled + 1) / 2));
				TEST_CHECK(x == one || x == scaled);
			} else {
				TEST_CHECK((x == one || x == scaled) && (y == scaled / 2 || y == (scaled + 1) / 2));
			}
			TEST_CHECK(z == -(32768 * 2 * 2 / (3 << range) + 1) / 2);
			uint32 time = byte(&w, 0);
			time |= (uint32)byte(&w, 0) << 8;
			time |= (uint32)byte(&w, 0) << 16;
			TEST_CHECK(time == 83200U);		/* 3.25 s of 25600 Hz */
			chip_select(&w, FALSE);
		}
		TEST_CHECK(get(&w, ACCEL, 0x22) == 0x08U && get(&w, ACCEL, 0x23) == 0U);		/* 8.06 x 8 = 64 */
		w.temperature = 22.87F;
		TEST_CHECK(get(&w, ACCEL, 0x22) == 0xffU && get(&w, ACCEL, 0x23) == 0xe0U);
		w.temperature = 500.0F;
		TEST_CHECK(get(&w, ACCEL, 0x22) == 0x7fU && get(&w, ACCEL, 0x23) == 0xe0U);
		w.temperature = -500.0F;
		TEST_CHECK(get(&w, ACCEL, 0x22) == 0x80U && get(&w, ACCEL, 0x23) == 0x20U);
		w.acceleration[0] = 1000.0F;
		w.acceleration[1] = 1000.0F;
		w.acceleration[2] = 1000.0F;
		command(&w, ACCEL, 0x12);
		TEST_CHECK(word(&w) == 32767 && word(&w) == (turned ? 32767 : -32768) && word(&w) == -32768);
		chip_select(&w, FALSE);
		w.acceleration[0] = w.acceleration[1] = w.acceleration[2] = NAN;
		command(&w, ACCEL, 0x12);
		TEST_CHECK(word(&w) == -32768 && word(&w) == -32768 && word(&w) == -32768);
		chip_select(&w, FALSE);
		stop(&w);
	}
	World w = {.ideal = TRUE};
	begin(&w, GYRO);
	w.angular_velocity[0] = 100.0F * degree;
	w.angular_velocity[1] = 10.0F * degree;
	w.angular_velocity[2] = -50.0F * degree;
	w.now = HZ;
	for (uint32 range = 0; range < 5U; range++) {
		static const sint32 x[] = {1638, 3277, 6554, 13107, 26214}, y[] = {-164, -328, -655, -1311, -2621}, z[] = {819, 1638, 3277, 6554, 13107};
		put(&w, 0x0f, (uint8)range);
		command(&w, GYRO, 2);
		TEST_CHECK(word(&w) == x[range] && word(&w) == y[range] && word(&w) == z[range]);
		chip_select(&w, FALSE);
	}
	put(&w, 0x11, 0x80);			/* U10 */
	TEST_CHECK(get(&w, GYRO, 2) == 0U && get(&w, GYRO, 0x0a) == 0U);
	stop(&w);
}

static void source_changes(void)
{
	World w = {.ideal = TRUE};
	begin(&w, ACCEL);
	set_up(&w, ACCEL);
	w.acceleration[0] = w.acceleration[1] = 9.80665F;
	w.now = HZ;
	command(&w, ACCEL, 0x12);
	TEST_CHECK(word(&w) == 1365);
	w.acceleration[1] = 0.0F;
	w.now += HZ;
	TEST_CHECK(word(&w) == -1365);
	chip_select(&w, FALSE);
	command(&w, ACCEL, 0x14);
	TEST_CHECK(word(&w) == 0);
	chip_select(&w, FALSE);
	stop(&w);
}

/* C04: the time of a sample for every rate, and W08. */
static void rates(void)
{
	static const uint32 gyro[8] = {2000, 2000, 1000, 400, 200, 100, 200, 100};
	for (uint32 which = 0; which < 2U; which++) {
		World w = {0};
		begin(&w, which);
		set_up(&w, which);
		TEST_CHECK(w.period == (which == ACCEL ? 625000U : 500000U) && w.periods == 1U);
		TEST_CHECK(w.kind == (which == ACCEL ? ATHRILL_DEVICE_SAMPLE_ACCEL : ATHRILL_DEVICE_SAMPLE_GYRO));
		for (uint32 n = 0; n < 8U; n++) {
			uint64 step = which == ACCEL ? 5120000U >> n : HZ / gyro[n];
			w.now += 12345;
			put(&w, which == ACCEL ? 0x40 : 0x10, (uint8)(which == ACCEL ? 0xa5U + (n ^ 1U) : n ^ 1U));
			put(&w, which == ACCEL ? 0x40 : 0x10, (uint8)(which == ACCEL ? 0xa5U + n : n));
			put(&w, which == ACCEL ? 0x7e : 0x3e, which == ACCEL ? 0xb0 : 0x40);
			TEST_CHECK(w.period == step * 1000U / 64U);
			TEST_CHECK(tick(&w) == 5U * step);
			w.now += step - 1U;
			TEST_CHECK(get(&w, which, which == ACCEL ? 0x24 : 0x0e) == 0U);
			w.now++;
			TEST_CHECK(get(&w, which, which == ACCEL ? 0x24 : 0x0e) == (which == ACCEL ? 7U : 1U));
			TEST_CHECK(tick(&w) == 4U * step);
		}
		stop(&w);
	}
}

/* V03: the gain at the bandwidth is 1/sqrt(2) for a sine, and the filter is off with the property. */
static float32 wave_hz;
static sint32 wave(void *instance, uint64 time, AthrillDeviceSensorSample *sample)
{
	(void)instance;
	float32 value = sinf((float32)(6.283185307 * fmod((double)time / HZ * (double)wave_hz, 1.0)));
	sample->acceleration[0] = value * 9.80665F * 12.0F;
	sample->angular_velocity[0] = value * 1000.0F / 57.29577951F;
	sample->acceleration[1] = sample->acceleration[2] = sample->angular_velocity[1] = sample->angular_velocity[2] = 0.0F;
	sample->temperature_c = 20.0F;
	return 0;
}

static const AthrillDeviceValueProviderOps waves = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(waves),
	.sensor_sample = latest, .sensor_sample_at = wave
};

static sint32 wave_source(void *context, const char *name, AthrillDeviceValueSource *source)
{
	(void)name;
	source->ops = &waves;
	source->instance = context;
	return 0;
}

static void bandwidths(void)
{
	static const uint16 accel[3][8] = {{1, 3, 5, 10, 20, 40, 80, 145}, {2, 5, 9, 19, 38, 75, 140, 234}, {5, 10, 20, 40, 80, 145, 230, 280}};
	static const uint16 gyro[8] = {532, 230, 116, 47, 23, 12, 64, 32};
	AthrillDeviceResourceOps with_waves = resources;
	with_waves.get_value_source = wave_source;
	for (uint32 n = 0; n < 32U; n++) {
		uint32 which = n < 24U ? ACCEL : GYRO;
		World w = {0};
		AthrillDeviceConnectArgs connect = {&with_waves, &w};
		begin(&w, which);
		TEST_CHECK(!model->connect(w.instance, &connect));
		set_up(&w, which);
		put(&w, which == ACCEL ? 0x40 : 0x10, (uint8)(which == ACCEL ? (8U + n / 8U) << 4 | (5U + n % 8U) : n - 24U));
		wave_hz = (float32)(which == ACCEL ? accel[n / 8U][n % 8U] : gyro[n - 24U]);
		uint64 step = w.period * 64U / 1000U, squares = 0;
		for (uint32 at = 0; at < 600U; at++) {
			w.now += step;
			command(&w, which, which == ACCEL ? 0x12 : 2);
			sint32 value = word(&w);
			chip_select(&w, FALSE);
			squares += at >= 300U ? (uint64)((int64_t)value * value) : 0U;
		}
		double height = sqrt((double)squares / 150.0);		/* of 300 samples */
		TEST_CHECK(height > 11470.0 && height < 11700.0);		/* 16384 x 0.7071 = 11585 */
		stop(&w);
	}
}

static void count_is(World *w, uint32 which, uint32 count)
{
	command(w, which, which == ACCEL ? 0x24 : 0x0e);
	if (which == ACCEL) {
		TEST_CHECK((uint32)word(w) == (count ? 7U * count : (uint32)(sint32)-32768));
	} else {
		TEST_CHECK(byte(w, 0) == count);
	}
	chip_select(w, FALSE);
}

static uint64 begin_fifo(World *w, uint32 which)
{
	*w = (World){.ideal = TRUE, .moving = TRUE};
	begin(w, which);
	set_up(w, which);
	return which == ACCEL ? 40000U : 32000U;
}

/* N03 L01 L02 I01 I02: as PX4 reads it, 5 samples at a time from the interrupt. */
static void fifo(uint32 which)
{
	World w;
	uint64 step = begin_fifo(&w, which);
	sint32 expected = 1;
	TEST_CHECK(w.pin && w.pins == (which == ACCEL ? 1U : 2U));
	for (uint32 round = 0; round < 50U; round++) {
		uint64 wait = tick(&w);
		TEST_CHECK(wait == step * 5U && w.pin);
		w.now += wait - 1U;
		TEST_CHECK(tick(&w) == 1U && w.pin);
		w.now++;
		TEST_CHECK(tick(&w) == ATHRILL_DEVICE_NO_EVENT && !w.pin);
		count_is(&w, which, 5);
		TEST_CHECK(!w.pin);
		TEST_CHECK(which == ACCEL || get(&w, GYRO, 0x0a) == 0x90U);
		uint32 pins = w.pins;
		command(&w, which, which == ACCEL ? 0x26 : 0x3f);
		TEST_CHECK(w.pin == (which == ACCEL));		/* I01: quiet while it is read */
		for (uint32 n = 0; n < 5U; n++) {
			TEST_CHECK(which == GYRO || byte(&w, 0) == 0x84U);
			TEST_CHECK(word(&w) == expected++ && word(&w) == 0 && word(&w) == 0);
			TEST_CHECK(w.pin);
		}
		if (which == ACCEL) {		/* L01: the time, then nothing */
			uint32 time = (uint32)(w.now * 2U / 5000U);
			TEST_CHECK(byte(&w, 0) == 0x44U && byte(&w, 0) == (uint8)time && byte(&w, 0) == (uint8)(time >> 8));
			TEST_CHECK(byte(&w, 0) == (uint8)(time >> 16));
			TEST_CHECK(byte(&w, 0) == 0x80U && byte(&w, 0) == 0U && byte(&w, 0) == 0x80U && byte(&w, 0) == 0U);
		} else {
			TEST_CHECK(byte(&w, 0) == 0U);
		}
		uint32 ticks = w.ticks;
		chip_select(&w, FALSE);
		TEST_CHECK(w.pin && w.pins == pins + 1U && w.ticks == ticks + 1U);
		count_is(&w, which, 0);
	}
	/* U2: what is left over enough gives a new edge. A starts again only after the transaction */
	w.now += 12U * step;
	TEST_CHECK(tick(&w) == ATHRILL_DEVICE_NO_EVENT && !w.pin);
	command(&w, which, which == ACCEL ? 0x26 : 0x3f);
	for (uint32 n = 0; n < (which == ACCEL ? 35U : 30U); n++) {
		(void)byte(&w, 0);
	}
	TEST_CHECK(w.pin == (which == ACCEL));
	chip_select(&w, FALSE);
	TEST_CHECK(!w.pin);
	count_is(&w, which, 7);
	stop(&w);
}

/* A piece that is read in part: A says it again, G loses it. U1: what comes during a transaction is seen after it. */
static void parts(uint32 which)
{
	World w;
	uint64 step = begin_fifo(&w, which);
	w.now += 3U * step;
	command(&w, which, which == ACCEL ? 0x26 : 0x3f);
	TEST_CHECK(which == GYRO || byte(&w, 0) == 0x84U);
	TEST_CHECK(word(&w) == 1);
	w.now += 4U * step;
	TEST_CHECK(word(&w) == 0 && word(&w) == 0 && (which == GYRO || byte(&w, 0) == 0x84U) && byte(&w, 0) == 2U);
	TEST_CHECK(w.pin == (which == ACCEL));		/* but the pin knows of them */
	chip_select(&w, FALSE);
	TEST_CHECK(!w.pin);
	count_is(&w, which, which == ACCEL ? 6 : 5);
	command(&w, which, which == ACCEL ? 0x26 : 0x3f);
	TEST_CHECK(which == GYRO || byte(&w, 0) == 0x84U);
	TEST_CHECK(word(&w) == (which == ACCEL ? 2 : 3));
	chip_select(&w, FALSE);
	stop(&w);
}

/* C03: full, and what is lost. */
static void full(uint32 which, std_bool stops)
{
	World w;
	uint64 step = begin_fifo(&w, which);
	uint32 most = which == ACCEL ? 146U : stops ? 100U : 99U;
	put(&w, which == ACCEL ? 0x48 : 0x3e, which == ACCEL ? (stops ? 3 : 2) : stops ? 0x40 : 0x80);
	w.now += most * step;
	count_is(&w, which, most);
	w.now += 3U * step;
	command(&w, which, which == ACCEL ? 0x26 : 0x0e);
	if (which == ACCEL) {
		TEST_CHECK(byte(&w, 0) == 0x40U && byte(&w, 0) == 3U && byte(&w, 0) == 0x84U);
	} else {
		TEST_CHECK(byte(&w, 0) == (most | 0x80U));
		chip_select(&w, FALSE);
		command(&w, which, 0x3f);
	}
	TEST_CHECK(word(&w) == (stops ? 1 : 4) && word(&w) == 0 && word(&w) == 0);
	chip_select(&w, FALSE);
	w.now += 1000U * step;			/* far more than there is room for */
	command(&w, which, which == ACCEL ? 0x26 : 0x0e);
	if (which == ACCEL) {
		TEST_CHECK(byte(&w, 0) == 0x40U && byte(&w, 0) == 0xffU && byte(&w, 0) == 0x84U);
	} else {
		TEST_CHECK(byte(&w, 0) == (most | 0x80U));
		chip_select(&w, FALSE);
		command(&w, which, 0x3f);
	}
	TEST_CHECK(word(&w) == (stops ? 2 : (sint32)(most + 1003U - most + 1U)));
	chip_select(&w, FALSE);
	put(&w, which == ACCEL ? 0x7e : 0x3d, which == ACCEL ? 0xb0 : 5);		/* N01 */
	count_is(&w, which, 0);
	TEST_CHECK(w.pin && tick(&w) == step * 5U);
	stop(&w);
}

/* L05 */
static void watermarks(void)
{
	World w;
	uint64 step = begin_fifo(&w, ACCEL);
	static const struct { uint32 bytes, samples; } levels[] = {{0, 1}, {1, 1}, {7, 1}, {8, 2}, {0x100, 37}, {1022, 146}, {1023, 0}, {0x1fff, 0}};
	for (uint32 n = 0; n < sizeof(levels) / sizeof(levels[0]); n++) {
		put(&w, 0x46, (uint8)levels[n].bytes);
		put(&w, 0x47, (uint8)(levels[n].bytes >> 8));
		put(&w, 0x40, 0xab);
		put(&w, 0x40, 0xac);
		put(&w, 0x7e, 0xb0);
		TEST_CHECK(tick(&w) == (levels[n].samples ? levels[n].samples * step : ATHRILL_DEVICE_NO_EVENT));
	}
	stop(&w);
	step = begin_fifo(&w, GYRO);
	for (uint32 n = 0; n < 128U; n++) {
		put(&w, 0x10, 2);
		put(&w, 0x10, 0);
		put(&w, 0x3d, (uint8)n);
		TEST_CHECK(tick(&w) == (n > 100U ? ATHRILL_DEVICE_NO_EVENT : (n ? n : 1U) * step));
	}
	put(&w, 0x1e, 8);
	TEST_CHECK(tick(&w) == 100U * step);
	put(&w, 0x3e, 0x80);
	TEST_CHECK(tick(&w) == 99U * step);
	stop(&w);
}

/* I01: each setting that the pin needs, and its polarity. */
static void pin(uint32 which)
{
	static const uint8 needs[2][4][3] = {
		{{0x49, 0x10, 0x50}, {0x53, 0, 8}, {0x58, 0, 2}, {0x53, 6, 8}}, {{0x3e, 0, 0x40}, {0x15, 0, 0x40}, {0x18, 0, 4}, {0x15, 0, 0x40}}
	};
	World w;
	uint64 step = begin_fifo(&w, which);
	w.now += 20U * step;
	(void)tick(&w);
	TEST_CHECK(!w.pin);
	for (uint32 n = 0; n < 4U; n++) {
		put(&w, needs[which][n][0], needs[which][n][1]);
		TEST_CHECK(w.pin == !(which == ACCEL && n == 3U));
		uint32 ticks = w.ticks;
		TEST_CHECK(tick(&w) == ATHRILL_DEVICE_NO_EVENT);
		chip_select(&w, TRUE);
		chip_select(&w, FALSE);
		TEST_CHECK(w.ticks == ticks);
		put(&w, needs[which][n][0], needs[which][n][2]);
		w.now += 20U * step;
		(void)tick(&w);
		TEST_CHECK(!w.pin);
	}
	put(&w, which == ACCEL ? 0x53 : 0x16, which == ACCEL ? 0x0a : 0x01);
	TEST_CHECK(w.pin);
	put(&w, which == ACCEL ? 0x53 : 0x16, which == ACCEL ? 0x0c : 0x0e);
	TEST_CHECK(!w.pin);
	TEST_CHECK(!model->reset(w.instance) && w.pin == (which == ACCEL));
	TEST_CHECK(tick(&w) == ATHRILL_DEVICE_NO_EVENT);
	stop(&w);
}

/* W05 W06: what starts the samples again, and what empties the FIFO. */
static void new_starts(uint32 which)
{
	static const uint8 writes[2][6][4] = {		/* address, value, starts again, empties */
		{{0x40, 0xac, 0, 0}, {0x40, 0x9c, 1, 0}, {0x41, 1, 0, 0}, {0x46, 35, 0, 0}, {0x7e, 0xb0, 0, 1}, {0x7c, 0, 0, 0}},
		{{0x10, 0, 0, 0}, {0x10, 1, 1, 0}, {0x0f, 1, 0, 0}, {0x3d, 5, 0, 1}, {0x3e, 0x40, 0, 1}, {0x11, 0, 0, 0}}
	};
	for (uint32 n = 0; n < 6U; n++) {
		const uint8 *row = writes[which][n];
		World w;
		uint64 step = begin_fifo(&w, which);
		w.now += 2U * step + 100U;
		put(&w, row[0], row[1]);
		count_is(&w, which, row[3] ? 0 : 2);
		TEST_CHECK(tick(&w) == (row[3] ? 5U : 3U) * step - (row[2] ? 0U : 100U));
		stop(&w);
	}
	World w;
	uint64 step = begin_fifo(&w, which);
	w.now += 2U * step;
	put(&w, which == ACCEL ? 0x7c : 0x11, which == ACCEL ? 2 : 0x80);		/* C01 */
	w.now += 20U * step;
	count_is(&w, which, 2);
	TEST_CHECK(tick(&w) == ATHRILL_DEVICE_NO_EVENT && w.periods == 1U);
	put(&w, which == ACCEL ? 0x7c : 0x11, 0);
	TEST_CHECK(tick(&w) == 3U * step && w.periods == 1U);
	TEST_CHECK(which == GYRO || (get(&w, ACCEL, 3) == 0x90U && get(&w, ACCEL, 0x1d) == 0x80U));
	if (which == ACCEL) {
		put(&w, 0x7d, 0);
		TEST_CHECK(get(&w, ACCEL, 3) == 0x10U && get(&w, ACCEL, 0x1d) == 0U && get(&w, ACCEL, 0x12) == 0U);
	}
	stop(&w);
}

/* T3 What is saved: the names, each bit, and that both go on the same way from any moment. */
static uint32 checked;
static std_bool setting_allowed(const StateImage *image)
{
	for (uint32 n = 0; n < row_count[checked]; n++) {
		uint64 value = image->words[n];
		if ((value & ~(uint64)rows[checked][n].keep) || !allowed(checked, rows[checked][n].at, (uint8)value) ||
		    (checked == GYRO && n == 1U && !(value & 0x80U))) {
			return FALSE;
		}
	}
	return image->words[state_image_find(image, "count", 0)] <= 99U;
}

static const StateField fields[] = {
	{"regs[n]", 1, 0}, {"error", 1, 0}, {"next", 1, 0}, {"count", 1, 0}, {"frames[at]", 0, 0xff}, {"lost", 1, 0},
	{"phase", 1, 0}, {"reading", 1, 0}, {"address", 1, 0}, {"spi", 1, 0}, {"pos", 1, 0}, {"ended", 1, 0}, {"taken", 1, 0},
	{"shown", 1, 0xff}, {"told[n]", 1, UINT64_MAX}, {"line", 1, 1}
};

static std_bool takes(World *w, const StateImage *good, const char *name, uint32 n, uint64 value)
{
	StateImage image = *good;
	image.words[state_image_find(&image, name, n)] = value;
	return state_image_pass(model, w->instance, &image, ATHRILL_STATE_CHECK);
}

static void both(World *a, World *b, uint8 mosi)
{
	TEST_CHECK(byte(a, mosi) == byte(b, mosi) && a->pin == b->pin);
}

static void saved(uint32 which)
{
	World w, other;
	StateImage image = {0};
	uint64 step = begin_fifo(&w, which);
	checked = which;
	w.now += 3U * step;
	TEST_CHECK(get(&w, which, 0) != 0U && state_image_pass(model, w.instance, &image, ATHRILL_STATE_SAVE));
	uint32 row = 0;
	for (uint32 at = 0; at < image.cursor; at++) {		/* the names and their order; then those of the filter */
		const char *name = image.names[at];
		if (row < sizeof(fields) / sizeof(fields[0]) && at && strcmp(name, image.names[at - 1U])) {
			row++;
		}
		TEST_CHECK(row == sizeof(fields) / sizeof(fields[0]) || !strcmp(name, fields[row].name));
	}
	TEST_CHECK(row == sizeof(fields) / sizeof(fields[0]));
	for (uint32 n = 0; n < row_count[which]; n++) {
		for (uint32 value = 0; value < 256U; value++) {
			StateImage changed = image;
			changed.words[n] = value;
			std_bool on = which == ACCEL ? changed.words[11] && !changed.words[10] : !changed.words[2];
			TEST_CHECK(takes(&w, &image, "regs[n]", n, value) == (setting_allowed(&changed) && on));
		}
	}
	/* C06 */
	TEST_CHECK(!takes(&w, &image, "next", 0, 0) && takes(&w, &image, "next", 0, 1));
	TEST_CHECK(takes(&w, &image, "error", 0, 1) == (which == ACCEL) && !takes(&w, &image, "error", 0, 2));
	TEST_CHECK(takes(&w, &image, "lost", 0, 1) && takes(&w, &image, "lost", 0, 2) == (which == ACCEL) && !takes(&w, &image, "lost", 0, 256));
	TEST_CHECK(!takes(&w, &image, "phase", 0, 1) && takes(&w, &image, "phase", 0, 2) && !takes(&w, &image, "phase", 0, 3));
	TEST_CHECK(takes(&w, &image, "address", 0, 127) && !takes(&w, &image, "address", 0, 128));
	TEST_CHECK(takes(&w, &image, "spi", 0, 0) == (which == ACCEL));
	TEST_CHECK(!takes(&w, &image, "pos", 0, 1) && !takes(&w, &image, "ended", 0, 1) && !takes(&w, &image, "taken", 0, 1));
	TEST_CHECK(!takes(&w, &image, "line", 0, 2));
	StateImage read = image;
	read.words[state_image_find(&read, "phase", 0)] = 1;
	read.words[state_image_find(&read, "reading", 0)] = 1;
	TEST_CHECK(state_image_pass(model, w.instance, &read, ATHRILL_STATE_CHECK) == (which == ACCEL));
	read.words[state_image_find(&read, "phase", 0)] = 2;
	TEST_CHECK(takes(&w, &read, "taken", 0, 1) && !takes(&w, &read, "pos", 0, 1));
	read.words[state_image_find(&read, "address", 0)] = which == ACCEL ? 0x26 : 0x3f;
	TEST_CHECK(takes(&w, &read, "pos", 0, 5) && takes(&w, &read, "pos", 0, 6) == (which == ACCEL) && !takes(&w, &read, "pos", 0, 7));
	TEST_CHECK(!takes(&w, &read, "ended", 0, 1));
	if (which == ACCEL) {
		StateImage lost = read;
		lost.words[state_image_find(&lost, "lost", 0)] = 9;
		TEST_CHECK(takes(&w, &lost, "pos", 0, 1) && !takes(&w, &lost, "pos", 0, 2));
	}
	/* an image of an empty FIFO */
	command(&w, which, which == ACCEL ? 0x26 : 0x3f);
	for (uint32 n = 0; n < (which == ACCEL ? 21U : 18U); n++) {
		(void)byte(&w, 0);
	}
	StateImage empty = {0};
	TEST_CHECK(state_image_pass(model, w.instance, &empty, ATHRILL_STATE_SAVE));
	if (which == ACCEL) {
		TEST_CHECK(empty.words[state_image_find(&empty, "ended", 0)] == 1U);
		TEST_CHECK(takes(&w, &empty, "pos", 0, 3) && !takes(&w, &empty, "pos", 0, 4) && takes(&w, &empty, "ended", 0, 2));
		TEST_CHECK(!takes(&w, &empty, "ended", 0, 3));
		empty.words[state_image_find(&empty, "ended", 0)] = 2;
		TEST_CHECK(takes(&w, &empty, "pos", 0, 1) && !takes(&w, &empty, "pos", 0, 2));
	} else {
		TEST_CHECK(!takes(&w, &empty, "pos", 0, 1) && !takes(&w, &empty, "ended", 0, 1));
	}
	stop(&w);
	/* room: 99 samples of G when the oldest go */
	(void)begin_fifo(&w, which);
	(void)begin_fifo(&other, which);
	stop(&other);
	stop(&w);
}

/* A whole image, of any size, and both go on. */
typedef struct { uint8 bytes[2000]; uint32 at; AthrillStateMode mode; std_bool refused; } Whole;
static void whole_bytes(void *context, const char *name, void *field, uint64 size)
{
	Whole *image = context;
	(void)name;
	TEST_CHECK(image->at + size <= sizeof(image->bytes));
	if (image->mode == ATHRILL_STATE_SAVE) {
		memcpy(&image->bytes[image->at], field, size);
	} else if (image->mode == ATHRILL_STATE_LOAD) {
		memcpy(field, &image->bytes[image->at], size);
	}
	image->at += (uint32)size;
}

static uint64 whole_value(void *context, const char *name, AthrillStateType type, void *field, uint64 most)
{
	uint32 size = type == ATHRILL_STATE_TYPE_U8 ? 1U : type == ATHRILL_STATE_TYPE_U16 ? 2U :
		type == ATHRILL_STATE_TYPE_U64 || type == ATHRILL_STATE_TYPE_S64 || type == ATHRILL_STATE_TYPE_F64 ? 8U : 4U;
	Whole *image = context;
	uint64 value = 0;
	uint32 at = image->at;
	whole_bytes(context, name, field, size);
	memcpy(&value, &image->bytes[at], size);
	image->refused = image->refused || value > most;
	return value;
}

static void whole_refuse(void *context, const char *reason)
{
	TEST_CHECK(reason != NULL);
	((Whole *)context)->refused = TRUE;
}

static void pass(World *w, Whole *image, AthrillStateMode mode)
{
	AthrillStateIo io = {
		.abi = ATHRILL_STATE_ABI, .struct_size = sizeof(AthrillStateIo), .mode = mode, .context = image,
		.value = whole_value, .bytes = whole_bytes, .refuse = whole_refuse
	};
	image->at = 0;
	image->mode = mode;
	image->refused = FALSE;
	model->state->fields(w->instance, &io);
	TEST_CHECK(!image->refused);
}

static void goes_on(uint32 which, std_bool ideal)
{
	uint32 seed = 1;
	World a = {.ideal = ideal, .moving = TRUE, .acceleration = {1, 2, 3}, .angular_velocity = {1, 2, 3}, .temperature = 30};
	begin(&a, which);
	set_up(&a, which);
	put(&a, which == ACCEL ? 0x48 : 0x3e, which == ACCEL ? 2 : 0x80);
	for (uint32 round = 0; round < 400U; round++) {
		static const uint8 at[2][6] = {{0x26, 0x12, 0x24, 0x26, 0x22, 0x18}, {0x3f, 0x02, 0x0e, 0x3f, 0x0a, 0x3f}};
		seed = seed * 1103515245U + 12345U;
		uint32 dice = seed >> 16;
		a.now += dice % 9U ? dice % 300000U : 7000000U;
		if (dice % 50U == 0U) {
			put(&a, which == ACCEL ? 0x40 : 0x10, which == ACCEL ? (dice & 64U ? 0xab : 0x9c) : (uint8)(dice >> 8 & 3U));
		}
		command(&a, which, at[which][dice % 6U]);
		for (uint32 n = dice / 7U % 31U; n; n--) {
			(void)byte(&a, 0);
		}
		if (dice % 3U) {
			chip_select(&a, FALSE);
		}
		World b = {.ideal = ideal};
		begin(&b, which);
		if (dice & 32U) {				/* it has lived before */
			set_up(&b, which);
			b.now = 1000000;
			(void)get(&b, which, which == ACCEL ? 0x26 : 0x3f);
		}
		static Whole image, again;
		memset(&image, 0, sizeof(image));
		memset(&again, 0, sizeof(again));
		pass(&a, &image, ATHRILL_STATE_SAVE);
		pass(&b, &image, ATHRILL_STATE_CHECK);
		pass(&b, &image, ATHRILL_STATE_LOAD);
		pass(&b, &again, ATHRILL_STATE_SAVE);
		TEST_CHECK(image.at == again.at && !memcmp(image.bytes, again.bytes, image.at));
		void *instance = b.instance;
		AthrillDeviceNode node = b.node;
		b = a;
		b.instance = instance;
		b.node = node;
		b.node.context = &b;
		/* b has its own world from here on, but the instance was made for the address of b */
		TEST_CHECK(tick(&a) == tick(&b) && a.pin == b.pin);
		for (uint32 n = 0; n < 12U; n++) {
			both(&a, &b, 0);
		}
		chip_select(&a, FALSE);
		chip_select(&b, FALSE);
		a.now += 100000;
		b.now += 100000;
		TEST_CHECK(tick(&a) == tick(&b) && a.pin == b.pin);
		for (uint32 n = 0; n < 2U; n++) {
			command(&a, which, which == ACCEL ? 0x26 - 2 : 0x0e + 0x31);
			command(&b, which, which == ACCEL ? 0x26 - 2 : 0x0e + 0x31);
			for (uint32 m = 0; m < 20U; m++) {
				both(&a, &b, 0);
			}
			chip_select(&a, FALSE);
			chip_select(&b, FALSE);
		}
		put(&a, which == ACCEL ? 0x46 : 0x0f, 1);
		put(&b, which == ACCEL ? 0x46 : 0x0f, 1);
		TEST_CHECK(a.periods == b.periods && a.pins == b.pins && a.ticks == b.ticks);
		stop(&b);
	}
	stop(&a);
}

/* A machine that cannot have it, and one whose source cannot hear of periods. */
static void connections(void)
{
	World w = {.latest_only = TRUE};
	static const AthrillDeviceNodeOps ops = {.get_property = property, .get_string = string};
	w.node = (AthrillDeviceNode){.ops = &ops, .context = &w, .matched_compatible = "bosch,bmi088-gyro"};
	AthrillDeviceCreateArgs create = {&target, &w, &w.node};
	AthrillDeviceResourceOps without = resources;
	AthrillDeviceConnectArgs connect = {&resources, &w};
	TEST_CHECK(!model->create(&create, &w.instance) && model->connect(w.instance, &connect));
	w.latest_only = FALSE;
	without.struct_size = offsetof(AthrillDeviceResourceOps, get_sample_period);
	connect.resources = &without;
	TEST_CHECK(!model->connect(w.instance, &connect) && !model->reset(w.instance));
	set_up(&w, GYRO);
	TEST_CHECK(w.periods == 0U && tick(&w) == 5U * 32000U);
	stop(&w);
	zero_hz = 0;
	TEST_CHECK(model->create(&create, &w.instance));
	zero_hz = 1;			/* slower than the chip: a clock for each sample */
	TEST_CHECK(!model->create(&create, &w.instance) && !model->connect(w.instance, &connect) && !model->reset(w.instance));
	set_up(&w, GYRO);
	TEST_CHECK(tick(&w) == 5U);
	stop(&w);
	zero_hz = HZ;
}

int main(void)
{
	transactions();
	values();
	source_changes();
	rates();
	bandwidths();
	watermarks();
	connections();
	for (uint32 which = 0; which < 2U; which++) {
		registers(which);
		fifo(which);
		parts(which);
		full(which, FALSE);
		full(which, TRUE);
		pin(which);
		new_starts(which);
		saved(which);
		goes_on(which, FALSE);
		goes_on(which, TRUE);
	}
	return 0;
}
