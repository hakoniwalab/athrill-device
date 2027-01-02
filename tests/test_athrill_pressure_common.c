/* SPDX-License-Identifier: MIT */
/* The shared pressure chip with a layout of its own, so that no address or bit of a real part can hide in the C. */
#include "models.h"
#include "athrill_pressure_impl.h"
#include "state_image.h"

enum {
	ID = 0x50, REVISION = 0x51, ERROR = 0x10, STATUS = 0x11, DATA = 0x20, POWER = 0x02, TIMES = 0x03, RATE = 0x04, FILTER = 0x05,
	CHECKSUM = 0x60, COEFFICIENTS = 0x61, COMMAND = 0x06, READY = 1, PRESSURE_READY = 2, TEMPERATURE_READY = 4,
	COMMAND_ERROR = 8, SETTING_ERROR = 16, PRESSURE = 0x40, TEMPERATURE = 0x80, MODE = 3, PRESSURE_TIMES = 0x70,
	TEMPERATURE_TIMES = 7, RESTART = 0x5a, ONCE = 1, AGAIN = 3
};

static const AthrillPressureLayout layout = {
	.id = ID, .revision = REVISION, .error = ERROR, .status = STATUS, .data = DATA, .power = POWER, .times = TIMES, .rate = RATE,
	.filter = FILTER, .checksum = CHECKSUM, .coefficients = COEFFICIENTS, .command = COMMAND, .command_ready = READY,
	.pressure_ready = PRESSURE_READY, .temperature_ready = TEMPERATURE_READY, .command_error = COMMAND_ERROR,
	.setting_error = SETTING_ERROR, .pressure_on = PRESSURE, .temperature_on = TEMPERATURE, .mode = MODE,
	.pressure_times = PRESSURE_TIMES, .temperature_times = TEMPERATURE_TIMES, .most_times = 4, .most_rate = 6,
	.start_us = 10, .sample_us = 20, .period_us = 100, .least_degrees = -41, .most_degrees = 90, .restart = RESTART,
	.t1 = 28000, .t2 = 17000, .t3 = -7, .p1 = 26000, .p2 = 15600, .p3 = 9, .p4 = 2, .p5 = 1700, .p6 = 11500, .p7 = 11, .p8 = -6,
	.p9 = 350, .p10 = 5, .p11 = 3,
	.reset = {[ID] = 0x77, [REVISION] = 3},
	.keep = {[POWER] = PRESSURE | TEMPERATURE | MODE, [TIMES] = PRESSURE_TIMES | TEMPERATURE_TIMES, [RATE] = 0xf},
	.refuse = {[FILTER] = 0x0c}
};

typedef struct {
	AthrillPressure *c;
	uint64 now;
	uint32 asked;
	AthrillDeviceSensorSample sample;
	std_bool no_source, bad_source, none;
} Host;

static Host host;

static sint32 sample(void *instance, AthrillDeviceSensorSample *value)
{
	TEST_CHECK(instance == &host);
	host.asked++;
	*value = host.sample;
	return host.none ? -1 : 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)context;
	TEST_CHECK(!strcmp(name, "value-source"));
	*data = &host;
	*size = 4;
	return host.no_source ? -1 : 0;
}

static sint32 source(void *context, const char *name, AthrillDeviceValueSource *found)
{
	static const AthrillDeviceValueProviderOps ops = {.struct_size = sizeof(ops), .sensor_sample = sample};
	(void)context;
	TEST_CHECK(!strcmp(name, "value-source"));
	*found = (AthrillDeviceValueSource){.ops = &ops, .instance = &host};
	return host.bad_source ? -1 : 0;
}

static uint64 now(void *context) { (void)context; return host.now; }
static uint64 frequency(void *context) { (void)context; return 2000000; }	/* 2 clocks for each us */

static void begin(void)
{
	static const AthrillDeviceNodeOps node_ops = {.get_property = property};
	static const AthrillDeviceNode node = {.ops = &node_ops};
	static const AthrillDeviceTargetOps target = {.time_now = now, .time_frequency_hz = frequency}, empty = {0};
	static const AthrillDeviceResourceOps resources = {.get_value_source = source};
	AthrillDeviceCreateArgs create = {&empty, NULL, &node};
	AthrillDeviceConnectArgs connect = {&resources, NULL};
	void *instance;
	free(host.c);
	TEST_CHECK(athrill_pressure_create(&create, &instance, sizeof(AthrillPressure), &layout) == -1);
	create.target_ops = &target;
	TEST_CHECK(!athrill_pressure_create(&create, &instance, sizeof(AthrillPressure), &layout));
	host = (Host){.c = instance, .now = 1000, .sample = {.pressure_hpa = 1000.0F, .temperature_c = 25.0F}};
	host.bad_source = TRUE;
	TEST_CHECK(athrill_pressure_connect(host.c, &connect) == -1);
	host.bad_source = FALSE;
	TEST_CHECK(!athrill_pressure_connect(host.c, &connect) && !athrill_pressure_reset(host.c));
}

static void put(uint8 at, uint8 value)
{
	TEST_CHECK(athrill_pressure_start(host.c, FALSE));
	athrill_pressure_write_byte(host.c, at);
	athrill_pressure_write_byte(host.c, value);
	athrill_pressure_stop(host.c);
}

static void get(uint8 at, uint8 *data, uint32 size)
{
	AthrillDeviceI2cMessage messages[2] = {{.data = &at, .size = 1}, {.data = data, .size = size, .read = TRUE, .stop = TRUE}};
	TEST_CHECK(!athrill_pressure_transfer(host.c, messages, 2));
}

static uint8 one(uint8 at)
{
	uint8 value;
	get(at, &value, 1);
	return value;
}

/* The formulas without their rounding: what a driver works out from the two raw values. */
static void work_out(double *pressure, double *temperature)
{
	uint8 b[6];
	get(DATA, b, 6);
	double p = b[0] | b[1] << 8 | b[2] << 16, r = b[3] | b[4] << 8 | b[5] << 16, d = r - 256.0 * layout.t1;
	double t = (layout.t2 * d * 262144.0 + layout.t3 * d * d) / 4294967296.0, t3 = t * t * t / 16384.0;
	double offset = layout.p5 * 0x1p47 + layout.p6 * t * 0x1p22 + layout.p7 * t * t * 16.0 + layout.p8 * t3 / 32.0;
	double slope = (layout.p1 - 16384) * 0x1p46 + (layout.p2 - 16384) * t * 0x1p21 + layout.p3 * t * t * 4.0 + layout.p4 * t3 / 32.0;
	double sum = offset / 4.0 + slope / 0x1p24 * p + (layout.p10 * t + layout.p9 * 65536.0) * p * p / 0x1p22 +
		layout.p11 * p * p * p / 0x1p23;
	*temperature = t / 65536.0;
	*pressure = sum * 25.0 / 0x1p40 / 10000.0;
}

static void registers(void)	/* Z01 S01 W01 R01 K01 K02 K03 */
{
	uint8 b[24];
	AthrillDeviceI2cMessage wrong = {.data = NULL, .size = 1};
	begin();
	TEST_CHECK(one(ID) == 0x77U && one(REVISION) == 3U && one(STATUS) == READY && !one(ERROR) && !one(0xff) && !one(0x80));
	get(0xff, b, 4);
	TEST_CHECK(!b[0] && !b[1] && !b[2] && !b[3] && athrill_pressure_transfer(host.c, &wrong, 1) == -1);
	TEST_CHECK(athrill_pressure_transfer(host.c, NULL, 1) == -1 && !athrill_pressure_transfer(host.c, NULL, 0));
	put(TIMES, 0xff);
	put(RATE, 0xff);
	put(FILTER, 0xf3);
	put(ID, 1);
	put(0x07, 1);
	put(0x80, 1);
	put(FILTER, 4);
	get(POWER, b, 4);
	TEST_CHECK(!b[0] && b[1] == (PRESSURE_TIMES | TEMPERATURE_TIMES) && b[2] == 0xfU && !b[3] && one(ID) == 0x77U && !one(7));
	put(COMMAND, 1);
	TEST_CHECK(one(ERROR) == COMMAND_ERROR && !one(ERROR));
	uint8 pairs[4] = {TIMES, 0x12, RATE, 5}, more;
	AthrillDeviceI2cMessage message = {.data = pairs, .size = 4};
	TEST_CHECK(!athrill_pressure_transfer(host.c, &message, 1) && athrill_pressure_start(host.c, TRUE));
	more = athrill_pressure_read_byte(host.c);
	TEST_CHECK(more == 5U && one(TIMES) == 0x12U);
	TEST_CHECK(athrill_pressure_start(host.c, FALSE));
	athrill_pressure_write_byte(host.c, COMMAND);
	athrill_pressure_write_byte(host.c, RESTART);
	athrill_pressure_write_byte(host.c, TIMES);	/* goes on with the next pair */
	athrill_pressure_write_byte(host.c, 0x21);
	TEST_CHECK(one(TIMES) == 0x21U && !one(RATE));
	static const uint8 want[] = {0x60, 0x6d, 0x68, 0x42, 0xf9, 0x90, 0x65, 0xf0, 0x3c, 9, 2, 0xa4, 0x06, 0xec, 0x2c, 11, 0xfa,
		0x5e, 1, 5, 3};
	get(COEFFICIENTS, b, 21);
	TEST_CHECK(!memcmp(b, want, 21) && one(CHECKSUM) == 0xdbU);
}

static void once(void)		/* B01 C03 E01 D01 U7 */
{
	double p, t;
	uint8 b[6];
	for (uint32 on = 0; on < 4U; on++) {
		uint32 flags = (on & 1U ? PRESSURE_READY : 0U) | (on & 2U ? TEMPERATURE_READY : 0U);
		uint32 length = 10U + (on & 1U ? 20U << 3 : 0U) + (on & 2U ? 20U << 1 : 0U);
		begin();
		put(TIMES, 0x31);
		put(POWER, (uint8)(ONCE + on % 2U) | (uint8)(on << 6));
		host.sample.pressure_hpa = 500.0F;
		host.now += length * 2U - 1U;
		TEST_CHECK(one(STATUS) == READY && one(POWER) == (ONCE + on % 2U) + (on << 6) && host.asked == 1U);
		host.now++;
		TEST_CHECK(one(STATUS) == (READY | flags) && one(POWER) == on << 6 && host.asked == 1U);
		get(DATA + 1, b, 1);
		TEST_CHECK(one(STATUS) == (READY | (flags & TEMPERATURE_READY)));
		if (on == 3U) {
			work_out(&p, &t);
			TEST_CHECK(fabs(p - 1000.0) < 0.0002 && fabs(t - 25.0) < 0.0001 && one(STATUS) == READY);
		} else {
			get(DATA, b, 6);
			TEST_CHECK((b[0] | b[1] | b[2]) == 0 ? !(on & 1U) : (on & 1U) != 0U);
			TEST_CHECK((b[3] | b[4] | b[5]) == 0 ? !(on & 2U) : (on & 2U) != 0U);
		}
		host.now += 100000;
		TEST_CHECK(one(STATUS) == READY && host.asked == 1U);
	}
	put(POWER, PRESSURE | ONCE);
	put(POWER, PRESSURE);		/* to sleep in the middle */
	host.now += 100000;
	TEST_CHECK(one(STATUS) == READY);
	put(POWER, PRESSURE | ONCE);
	host.now += 400;
	put(POWER, 0);			/* over, and nobody looked before */
	TEST_CHECK(one(STATUS) == (READY | PRESSURE_READY) && one(DATA + 2));
	put(TIMES, 0x50);
	put(POWER, PRESSURE | ONCE);
	TEST_CHECK(one(ERROR) == SETTING_ERROR && one(POWER) == (PRESSURE | ONCE));
	put(TIMES, 0x05);
	put(POWER, PRESSURE | ONCE);
	TEST_CHECK(one(ERROR) == SETTING_ERROR);
	put(TIMES, 0x44);
	put(RATE, 7);
	put(POWER, PRESSURE | ONCE);
	TEST_CHECK(!one(ERROR));
}

static void again(void)		/* E01 with mode 3, K01 */
{
	double p, t;
	begin();
	put(RATE, 1);			/* each 200 us */
	put(POWER, PRESSURE | TEMPERATURE | AGAIN);
	host.now += 99;
	TEST_CHECK(one(STATUS) == READY && host.asked == 1U);
	host.sample.pressure_hpa = 900.0F;
	host.now++;
	TEST_CHECK(one(STATUS) == (READY | PRESSURE_READY | TEMPERATURE_READY) && host.asked == 2U);
	work_out(&p, &t);
	TEST_CHECK(fabs(p - 900.0) < 0.0002 && one(STATUS) == READY);
	host.now += 399;
	TEST_CHECK(one(STATUS) == READY);
	host.now++;
	TEST_CHECK(one(STATUS) != READY && host.asked == 3U);
	host.now += 4000 + 399;		/* eleven more in between, and the value is that of now */
	host.sample.pressure_hpa = 800.0F;
	work_out(&p, &t);
	TEST_CHECK(fabs(p - 800.0) < 0.0002 && host.asked == 4U);
	TEST_CHECK(one(STATUS) == READY);
	host.now++;
	TEST_CHECK(one(STATUS) != READY);
	put(RATE, 0);			/* begins again */
	host.now += 99;
	(void)one(DATA);
	(void)one(DATA + 3);
	TEST_CHECK(one(STATUS) == READY && !one(ERROR));
	host.now++;
	TEST_CHECK(one(STATUS) != READY);
	put(TIMES, 0x20);		/* 110 us do not fit in 100 */
	TEST_CHECK(one(ERROR) == SETTING_ERROR);
	put(RATE, 7);
	TEST_CHECK(one(ERROR) == SETTING_ERROR);
	put(RATE, 6);
	TEST_CHECK(!one(ERROR));
	put(COMMAND, RESTART);
	host.now += 100000;
	TEST_CHECK(one(STATUS) == READY && !one(POWER) && !one(DATA) && !one(DATA + 5));
}

static void values(void)	/* V01 */
{
	double p, t;
	for (float32 temperature = -40.0F; temperature <= 85.0F; temperature += 12.5F) {
		for (float32 pressure = 300.0F; pressure <= 1100.0F; pressure += 53.21F) {
			begin();
			host.sample = (AthrillDeviceSensorSample){.pressure_hpa = pressure, .temperature_c = temperature};
			put(POWER, PRESSURE | TEMPERATURE | ONCE);
			host.now += 100;
			work_out(&p, &t);
			TEST_CHECK(fabs(p - (double)pressure) < 0.0002 && fabs(t - (double)temperature) < 0.0001);
		}
	}
	static const struct { float32 pressure, temperature; uint32 raw[2]; } exact[] = {	/* worked out apart from the C */
		{1000.0F, 25.0F, {0x8871edU, 0x858779U}}, {1099.5F, -39.5F, {0xaa93acU, 0x47744eU}}, {301.25F, 84.75F, {0x1d967U, 0xbfc0adU}}
	};
	for (uint32 i = 0; i < 3U; i++) {
		uint8 b[6];
		begin();
		host.sample = (AthrillDeviceSensorSample){.pressure_hpa = exact[i].pressure, .temperature_c = exact[i].temperature};
		put(POWER, PRESSURE | TEMPERATURE | ONCE);
		host.now += 100;
		get(DATA, b, 6);
		TEST_CHECK((b[0] | (uint32)b[1] << 8 | (uint32)b[2] << 16) == exact[i].raw[0]);
		TEST_CHECK((b[3] | (uint32)b[4] << 8 | (uint32)b[5] << 16) == exact[i].raw[1]);
	}
	begin();
	host.sample.pressure_hpa = 99999.0F;
	put(POWER, PRESSURE | ONCE);
	host.now += 100;
	TEST_CHECK(one(DATA) == 0xffU && one(DATA + 1) == 0xffU && one(DATA + 2) == 0xffU);
	begin();
	host.none = TRUE;		/* nothing to give */
	put(POWER, PRESSURE | TEMPERATURE | ONCE);
	host.now += 100;
	work_out(&p, &t);
	TEST_CHECK(fabs(p - 1013.25) < 0.0002 && fabs(t - 20.0) < 0.0001);
	host.none = FALSE;
	for (uint32 i = 0; i < 2U; i++) {
		host.sample.temperature_c = i ? 1000.0F : -1000.0F;
		put(POWER, TEMPERATURE | ONCE);
		host.now += 100;
		work_out(&p, &t);
		TEST_CHECK(fabs(t - (i ? 90.0 : -41.0)) < 0.0001);
	}
	host.c->source.ops = NULL;	/* nobody gives values */
	put(POWER, PRESSURE | TEMPERATURE | ONCE);
	host.now += 100;
	work_out(&p, &t);
	TEST_CHECK(fabs(p - 1013.25) < 0.0002 && fabs(t - 20.0) < 0.0001);
}

static std_bool pass(StateImage *image, AthrillStateMode mode)
{
	AthrillStateIo io = state_image_io(image, mode);
	uint32 asked = host.asked;
	athrill_pressure_state_arrays(host.c, &io);
	TEST_CHECK(asked == host.asked);
	return !image->refused;
}

static void saved(void)		/* B02 C01 */
{
	StateImage image = {0}, sleeping = {0};
	double p, t;
	begin();
	TEST_CHECK(pass(&sleeping, ATHRILL_STATE_SAVE) && !sleeping.words[state_image_find(&sleeping, "address_next", 0)]);
	put(RATE, 7);		/* too high for MODE 3 only */
	put(POWER, PRESSURE | ONCE);
	TEST_CHECK(pass(&image, ATHRILL_STATE_SAVE) && !athrill_pressure_reset(host.c));
	put(POWER, PRESSURE | ONCE);	/* a restart and a reset leave nothing of a measurement */
	put(COMMAND, RESTART);
	TEST_CHECK(pass(&image, ATHRILL_STATE_SAVE) && pass(&image, ATHRILL_STATE_CHECK) && image.cursor == sleeping.cursor);
	TEST_CHECK(athrill_pressure_start(host.c, FALSE) && !athrill_pressure_reset(host.c));
	TEST_CHECK(pass(&image, ATHRILL_STATE_SAVE) && !memcmp(image.words, sleeping.words, image.cursor * 8U));
	put(COMMAND, 1);
	put(RATE, 6);
	put(POWER, PRESSURE | TEMPERATURE | ONCE);
	host.now += 60;
	TEST_CHECK(athrill_pressure_start(host.c, FALSE));	/* in the middle of a write too */
	athrill_pressure_write_byte(host.c, TIMES);
	TEST_CHECK(pass(&image, ATHRILL_STATE_SAVE));
	begin();
	TEST_CHECK(pass(&image, ATHRILL_STATE_LOAD));
	host.sample.pressure_hpa = 700.0F;
	athrill_pressure_write_byte(host.c, 0x23);
	TEST_CHECK(one(TIMES) == 0x23U);
	host.now = 1099;
	TEST_CHECK(one(STATUS) == READY && one(ERROR) == COMMAND_ERROR);
	host.now++;
	TEST_CHECK(one(STATUS) == (READY | PRESSURE_READY | TEMPERATURE_READY));
	TEST_CHECK(pass(&image, ATHRILL_STATE_SAVE));
	begin();
	TEST_CHECK(pass(&image, ATHRILL_STATE_LOAD) && one(STATUS) == (READY | PRESSURE_READY | TEMPERATURE_READY));
	work_out(&p, &t);
	TEST_CHECK(fabs(p - 1000.0) < 0.0002 && fabs(t - 25.0) < 0.0001);
	put(POWER, PRESSURE | AGAIN);
	TEST_CHECK(pass(&image, ATHRILL_STATE_SAVE));
	static const struct { const char *name; uint32 n; uint64 value; std_bool ok; } rows[] = {
		{"regs[n]", 2, 6, TRUE}, {"regs[n]", 2, 7, FALSE}, {"regs[n]", 0, PRESSURE, FALSE}, {"regs[n]", 0, 0x20 | AGAIN, FALSE},
		{"ready", 0, READY, FALSE}, {"ready", 0, TEMPERATURE_READY, TRUE}, {"error", 0, READY, FALSE},
		{"error", 0, SETTING_ERROR | COMMAND_ERROR, TRUE}, {"address_next", 0, 2, FALSE}, {"pointer", 0, 0xff, TRUE}
	};
	for (uint32 i = 0; i < sizeof(rows) / sizeof(rows[0]); i++) {
		StateImage changed = image;
		changed.words[state_image_find(&image, rows[i].name, rows[i].n)] = rows[i].value;
		TEST_CHECK(pass(&changed, ATHRILL_STATE_CHECK) == rows[i].ok);
	}
	sleeping.words[state_image_find(&sleeping, "regs[n]", 2)] = 7;
	TEST_CHECK(pass(&sleeping, ATHRILL_STATE_CHECK));
}

int main(void)
{
	registers();
	once();
	again();
	values();
	saved();
	AthrillDeviceTickResult result = {0};
	TEST_CHECK(!athrill_pressure_tick(host.c, 5, &result) && result.contract == ATHRILL_DEVICE_TICK_NONE && result.can_skip &&
		result.next_event_interval == ATHRILL_DEVICE_NO_EVENT);
	free(host.c);
	return 0;
}
