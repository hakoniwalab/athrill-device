/* SPDX-License-Identifier: MIT */
/* The shared IMU with a layout of its own: two sensors in one chip, and what no chip from a table uses yet. No address or bit
 * of a real part can hide in the C. */
#include "models.h"
#include "athrill_imu_impl.h"
#include "state_image.h"

#include <math.h>

enum { HZ = 1000000, ID = 0x33, CONF_A = 0x05, CONF_G = 0x06, MODE = 0x07, MARK_LOW = 0x08, MARK_HIGH = 0x09, PIN = 0x0a, DATA = 0x20,
	TEMPERATURE = 0x2c, LENGTH = 0x30, FIFO = 0x31, STATUS = 0x32, RESTART = 0x40 };
enum { STEP = 500 };		/* of the gyroscope at 2 kHz, which gives the samples */

/* CONF_A: rate bits 0, 1, range 2, 3, no filter 7. CONF_G the same. MODE: on 0, store 1, stop when full 2, 3 = 7 never, and bit 7 is 1. */
static const AthrillImuLayout layout = {
	.name = "two in one",
	.reset = {[ID] = 0x5a, [MODE] = 0x80, [STATUS] = 0x01},
	.keep = {[CONF_A] = 0x8f, [CONF_G] = 0x8f, [MODE] = 0x8f, [MARK_LOW] = 0x0f, [MARK_HIGH] = 0x03, [PIN] = 0x03},
	.ones = {[MODE] = 0x80},
	.does = {[CONF_A] = ATHRILL_IMU_RESTARTS, [CONF_G] = ATHRILL_IMU_RESTARTS, [MODE] = ATHRILL_IMU_RESTARTS | ATHRILL_IMU_EMPTIES},
	.supplies = {[LENGTH] = 1U << ATHRILL_IMU_LENGTH_LOW, [STATUS] = 1U << ATHRILL_IMU_ENOUGH | 1U << ATHRILL_IMU_ANY_LOST},
	.flags = {[ATHRILL_IMU_ENOUGH] = 0x10, [ATHRILL_IMU_ANY_LOST] = 0x20, [ATHRILL_IMU_LENGTH_LOW] = 0xff},
	.shows = {[DATA] = 0x201, 0x200, 0x203, 0x202, 0x205, 0x204, 0x207, 0x206, 0x209, 0x208, 0x20b, 0x20a,
		[TEMPERATURE] = 0x20c, 0x20d},
	.fifo = FIFO,
	.sensor_count = 2,
	.sensors = {
		{.kind = IMU_FILTER_ACCEL, .rate = {CONF_A, 0x03}, .range = {CONF_A, 0x0c}, .width = {CONF_A, 0x03},
			.rate_mhz = {1000000, 500000, 250000}, .counts = {1000.0F, 2000.0F, 3000.0F}, .width_hz = {{100, 50, 25}},
			.unfiltered = {1, {{CONF_A, 0x80, 0x80, FALSE}}}, .unfiltered_mhz = 4000000},
		{.kind = IMU_FILTER_GYRO, .rate = {CONF_G, 0x03}, .range = {CONF_G, 0x0c}, .width = {CONF_G, 0x03},
			.rate_mhz = {2000000, 1000000, 500000}, .counts = {10.0F, 20.0F, 30.0F}, .width_hz = {{200, 100, 50}},
			.unfiltered = {1, {{CONF_G, 0x80, 0x80, FALSE}}}, .unfiltered_mhz = 8000000}
	},
	.measures = {1, {{MODE, 0x01, 0x01, FALSE}}}, .stores = {1, {{MODE, 0x02, 0x02, FALSE}}}, .stops = {1, {{MODE, 0x04, 0x04, FALSE}}},
	.never = {1, {{MODE, 0x08, 0x08, FALSE}}}, .pin = {1, {{PIN, 0x01, 0x01, FALSE}}}, .high = {1, {{PIN, 0x02, 0x00, TRUE}}},
	.commands = {{RESTART, 0x11, ATHRILL_IMU_RESET_ALL}, {RESTART, 0x22, ATHRILL_IMU_EMPTY_FIFO}},
	.sample = {14, {0x77, 0x101, 0x100, 0x103, 0x102, 0x105, 0x104, 0x107, 0x106, 0x109, 0x108, 0x10b, 0x10a, 0x88}},
	.empty = {1, {0x99}},
	.room_stops = 6, .room_drops = 4, .most_lost = 200,
	.mark_low = {MARK_LOW, 0x0f}, .mark_high = {MARK_HIGH, 0x03},
	.shown = 14, .temperature_at = 12, .temperature_zero = 20.0F, .temperature_counts = 4.0F, .temperature_most = 500
};

typedef struct {
	AthrillDeviceNode node;
	AthrillImu *c;
	uint64 now, told[2];
	uint32 pins, periods;
	std_bool pin, ideal, moving;
} World;

static sint32 at_time(void *context, uint64 time, AthrillDeviceSensorSample *s)
{
	const World *w = context;
	float32 k = w->moving ? (float32)(time / STEP) : 100.0F;
	*s = (AthrillDeviceSensorSample){.temperature_c = 50.0F};
	s->acceleration[0] = k * 9.80665F / 1000.0F;
	s->acceleration[1] = 2.0F * 9.80665F;
	s->angular_velocity[2] = k / 10.0F / 57.29577951F;
	return 0;
}
static sint32 latest(void *context, AthrillDeviceSensorSample *s) { return at_time(context, ((World *)context)->now, s); }
static uint64 now(void *context) { return ((World *)context)->now; }
static uint64 hz(void *context) { (void)context; return HZ; }
static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	*data = context;
	*size = 4;
	return strcmp(name, "value-source") && (!((World *)context)->ideal || strcmp(name, "athrill,ideal-filters")) ? -1 : 0;
}
static sint32 source(void *context, const char *name, AthrillDeviceValueSource *found)
{
	static const AthrillDeviceValueProviderOps ops = {.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR,
		.struct_size = sizeof(ops), .sensor_sample = latest, .sensor_sample_at = at_time};
	*found = (AthrillDeviceValueSource){.ops = &ops, .instance = context};
	return strcmp(name, "value-source") ? -1 : 0;
}
static sint32 line(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *found)
{
	(void)context;
	found->value = 1;
	return strcmp(name, "int-gpios") || index ? -1 : 0;
}
static sint32 drive(void *context, AthrillDeviceGpioLine l, std_bool level)
{
	(void)l;
	((World *)context)->pin = level;
	((World *)context)->pins++;
	return 0;
}
static sint32 period(void *context, uint32 sort, uint64 ns)
{
	((World *)context)->told[sort == ATHRILL_DEVICE_SAMPLE_GYRO] = ns;
	((World *)context)->periods++;
	return 0;
}
static sint32 period_of(void *context, const char *name, const AthrillDeviceSamplePeriodOps **ops, void **instance)
{
	static const AthrillDeviceSamplePeriodOps sink = {ATHRILL_DEVICE_ABI_MAJOR, ATHRILL_DEVICE_ABI_MINOR, sizeof(sink), period};
	(void)name;
	*ops = &sink;
	*instance = context;
	return 0;
}

static void begin(World *w)
{
	static const AthrillDeviceNodeOps node_ops = {.get_property = property};
	static const AthrillDeviceTargetOps target = {.struct_size = sizeof(target), .time_now = now, .time_frequency_hz = hz};
	static const AthrillDeviceResourceOps resources = {.struct_size = sizeof(resources), .get_value_source = source,
		.get_gpio = line, .gpio_drive = drive, .get_sample_period = period_of};
	w->node = (AthrillDeviceNode){.ops = &node_ops, .context = w, .path = "here"};
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	TEST_CHECK(!athrill_imu_create(&create, (void **)&w->c, sizeof(AthrillImu), &layout));
	TEST_CHECK(!athrill_imu_connect(w->c, &connect) && !athrill_imu_reset(w->c));
}

static void put(World *w, uint8 at, uint8 value)
{
	athrill_imu_select(w->c, TRUE);
	TEST_CHECK(!athrill_imu_exchange(w->c, at) && !athrill_imu_exchange(w->c, value));
	athrill_imu_select(w->c, FALSE);
}

static void command(World *w, uint8 at)
{
	athrill_imu_select(w->c, TRUE);
	TEST_CHECK(!athrill_imu_exchange(w->c, 0x80U | at));		/* it does not sleep: no FF */
}

static uint8 get(World *w, uint8 at)
{
	command(w, at);
	uint8 value = athrill_imu_exchange(w->c, 0);		/* no gap */
	athrill_imu_select(w->c, FALSE);
	return value;
}

static uint32 word(World *w)
{
	uint32 high = athrill_imu_exchange(w->c, 0);
	return high << 8 | athrill_imu_exchange(w->c, 0);
}

/* One packet: which sample it is, by its first value. */
static uint32 packet(World *w, uint32 accel_counts, uint32 gyro_counts)
{
	TEST_CHECK(athrill_imu_exchange(w->c, 0) == 0x77U);
	uint32 x = word(w);
	TEST_CHECK(word(w) == (uint16)(0U - 2U * accel_counts) && !word(w) && !word(w) && !word(w));
	TEST_CHECK(word(w) == (uint16)(0U - x * 1000U / accel_counts * gyro_counts / 10U) && athrill_imu_exchange(w->c, 0) == 0x88U);
	return x * 1000U / accel_counts;
}

static void registers(void)
{
	World w = {.ideal = TRUE};
	begin(&w);
	TEST_CHECK(get(&w, ID) == 0x5aU && get(&w, STATUS) == 1U && get(&w, MODE) == 0x80U && !get(&w, 0x7f) && w.pin && w.pins == 1U);
	put(&w, MODE, 0x05);
	TEST_CHECK(get(&w, MODE) == 0x85U);		/* the bit that is always 1 */
	put(&w, MODE, 0x09);
	put(&w, CONF_A, 0x03);				/* no such rate, no such range */
	put(&w, CONF_G, 0x0c);
	TEST_CHECK(get(&w, MODE) == 0x85U && !get(&w, CONF_A) && !get(&w, CONF_G) && !w.c->error);
	put(&w, CONF_A, 0x79);				/* bits that it does not keep */
	TEST_CHECK(get(&w, CONF_A) == 0x09U);
	put(&w, RESTART, 0x33);
	TEST_CHECK(get(&w, CONF_A) == 0x09U);
	put(&w, RESTART, 0x11);
	TEST_CHECK(!get(&w, CONF_A) && get(&w, MODE) == 0x80U);
	free(w.c);
}

static void two_sensors(void)
{
	World w = {.ideal = TRUE, .moving = TRUE};
	begin(&w);
	put(&w, CONF_A, 0x05);				/* 500 Hz, 2000 counts */
	TEST_CHECK(!w.periods);
	put(&w, MODE, 0x03);
	TEST_CHECK(w.periods == 2U && w.told[0] == 2000000U && w.told[1] == 500000U);
	w.now = 3U * STEP;				/* the gyroscope gives the rate */
	TEST_CHECK(get(&w, LENGTH) == 42U);
	command(&w, FIFO);
	for (uint32 n = 1; n <= 3U; n++) {
		TEST_CHECK(packet(&w, 2000, 10) == n);
	}
	TEST_CHECK(athrill_imu_exchange(w.c, 0) == 0x99U && athrill_imu_exchange(w.c, 0) == 0x99U);
	athrill_imu_select(w.c, FALSE);
	w.now += STEP + STEP / 2U;
	command(&w, DATA);
	TEST_CHECK(word(&w) == 8U && word(&w) == (uint16)-4000 && !word(&w) && !word(&w) && !word(&w) && word(&w) == (uint16)-4);
	TEST_CHECK(word(&w) == 120U);			/* (50 - 20) x 4 */
	athrill_imu_select(w.c, FALSE);
	put(&w, CONF_G, 0x84);				/* 8 kHz, without the filter, 20 counts */
	TEST_CHECK(w.told[1] == 125000U && w.periods == 3U);
	w.now += 250U;
	TEST_CHECK(get(&w, LENGTH) == 42U);		/* the sample from before stays, and two more */
	free(w.c);
}

/* A part of a sample that was read comes again. */
static void parts(void)
{
	World w = {.ideal = TRUE, .moving = TRUE};
	begin(&w);
	put(&w, MODE, 0x03);
	w.now = 2U * STEP;
	command(&w, FIFO);
	(void)word(&w);
	command(&w, FIFO);
	TEST_CHECK(packet(&w, 1000, 10) == 1U && packet(&w, 1000, 10) == 2U);
	free(w.c);
}

static void full(void)
{
	World w = {.ideal = TRUE, .moving = TRUE};
	begin(&w);
	put(&w, MODE, 0x03);
	w.now = 9U * STEP;
	TEST_CHECK(get(&w, LENGTH) == 4U * 14U && get(&w, STATUS) == 0x31U && w.c->lost == 5U);
	command(&w, FIFO);
	TEST_CHECK(packet(&w, 1000, 10) == 6U);
	athrill_imu_select(w.c, FALSE);
	TEST_CHECK(get(&w, STATUS) == 0x31U);		/* no piece says it, so it stays */
	w.now += 300U * STEP;
	TEST_CHECK(get(&w, LENGTH) == 4U * 14U && w.c->lost == 200U);
	put(&w, RESTART, 0x22);
	TEST_CHECK(!get(&w, LENGTH) && get(&w, STATUS) == 1U);
	put(&w, MODE, 0x07);				/* it stops */
	uint64 began = w.now / STEP;
	w.now += 9U * STEP;
	TEST_CHECK(get(&w, LENGTH) == 6U * 14U && w.c->lost == 3U);
	command(&w, FIFO);
	TEST_CHECK(packet(&w, 1000, 10) == began + 1U);
	free(w.c);
}

static uint64 tick(World *w)
{
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!athrill_imu_tick(w->c, w->now, &result) && result.can_skip && result.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	return result.next_event_interval;
}

/* The mark counts samples, in two registers. */
static void pin(void)
{
	World w = {.ideal = TRUE};
	begin(&w);
	put(&w, MARK_LOW, 3);
	put(&w, MODE, 0x03);
	TEST_CHECK(tick(&w) == ATHRILL_DEVICE_NO_EVENT);
	put(&w, PIN, 0x01);
	TEST_CHECK(w.pin && tick(&w) == 3U * STEP);
	w.now = 3U * STEP;
	TEST_CHECK(tick(&w) == ATHRILL_DEVICE_NO_EVENT && !w.pin);
	command(&w, FIFO);
	(void)packet(&w, 1000, 10);
	TEST_CHECK(w.pin && tick(&w) == STEP);		/* also while it is read */
	athrill_imu_select(w.c, FALSE);
	put(&w, PIN, 0x03);
	TEST_CHECK(!w.pin && tick(&w) == STEP);
	put(&w, MARK_HIGH, 1);				/* 259: more than there is room for */
	TEST_CHECK(!w.pin && tick(&w) == ATHRILL_DEVICE_NO_EVENT);
	free(w.c);
}

/* Each sensor has its own filter. 0: none. */
static void filters(void)
{
	for (uint32 way = 0; way < 4U; way++) {
		World w = {0};
		begin(&w);
		put(&w, CONF_A, way & 1U ? 0x80U : 0U);
		put(&w, CONF_G, way & 2U ? 0x80U : 0U);
		TEST_CHECK(w.c->filter[0].stages[0].count == !(way & 1U) && w.c->filter[1].stages[0].count == !(way & 2U));
		TEST_CHECK(w.c->filter[0].period == (way & 1U ? 250U : 1000U) && w.c->filter[1].period == (way & 2U ? 125U : 500U));
		free(w.c);
	}
}

static std_bool pass(World *w, StateImage *image, AthrillStateMode mode)
{
	AthrillStateIo io = state_image_io(image, mode);
	athrill_imu_state_arrays(w->c, &io);
	return !image->refused;
}

static void saved(void)
{
	for (uint32 at = 0; at < 32U; at++) {
		World w = {.moving = TRUE}, other = {.moving = TRUE};
		StateImage image = {0}, a = {0}, b = {0};
		begin(&w);
		begin(&other);
		put(&other, CONF_G, 0x01);
		put(&w, MODE, 0x03);
		put(&w, PIN, 0x01);
		put(&w, MARK_LOW, 2);
		w.now = 2U * STEP + 7U;
		command(&w, FIFO);
		for (uint32 n = 0; n < at; n++) {
			(void)athrill_imu_exchange(w.c, 0);
		}
		TEST_CHECK(pass(&w, &image, ATHRILL_STATE_SAVE) && pass(&other, &image, ATHRILL_STATE_LOAD));
		other.now = w.now;
		for (uint32 n = at; n < 40U; n++) {
			TEST_CHECK(athrill_imu_exchange(w.c, 0) == athrill_imu_exchange(other.c, 0));
		}
		athrill_imu_select(w.c, FALSE);
		athrill_imu_select(other.c, FALSE);
		w.now = other.now = w.now + 3U * STEP;
		TEST_CHECK(tick(&w) == tick(&other) && get(&w, FIFO) == get(&other, FIFO) && get(&w, DATA) == get(&other, DATA));
		TEST_CHECK(pass(&w, &a, ATHRILL_STATE_SAVE) && pass(&other, &b, ATHRILL_STATE_SAVE) && a.cursor == b.cursor);
		for (uint32 n = 0; n < a.cursor; n++) {
			TEST_CHECK(a.words[n] == b.words[n]);
		}
		image.words[2] &= 0x7fU;			/* MODE without the bit that is always 1 */
		TEST_CHECK(!pass(&other, &image, ATHRILL_STATE_CHECK));
		free(w.c);
		free(other.c);
	}
}

int main(void)
{
	registers();
	two_sensors();
	parts();
	full();
	pin();
	filters();
	saved();
	return 0;
}
