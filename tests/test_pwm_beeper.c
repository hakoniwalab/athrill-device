/* SPDX-License-Identifier: MIT */
#include "am1808_board.h"
#include "pwm_beeper_speaker.h"

#ifdef _WIN32
#include <io.h>
#define dup _dup
#define dup2 _dup2
#define close _close
#define fileno _fileno
#endif

#define HEADER "time_ns,frequency_hz,duty,on\n"
#define SILENT HEADER "0,0,0,0\n"
#define HZ1000 "1000.000,0.250000,1\n"

enum {
	PINMUX = 0x01c1412c, GATE = 0x01c14180, PWM = 0x01f00000,
	GPIO = 0x01e26088, ENABLE = 1 << 15, TIMER = 0x40000800,
	CLOCKS = 6250, PERIOD = 300000, HIGH = 75000
};

static char csv[] = "beeper-XXXXXX";
static char wav[] = "beeper-XXXXXX";
static const char *record_path, *wav_path, *speaker;
static AthrillDeviceRuntime *runtime;
static unsigned batches;

static sint32 settings(void *context, const char *key, const char **value)
{
	if (!strcmp(key, "DEVICE_CONFIG_BUZZER_FILE") && record_path) {
		*value = record_path;
	} else if (!strcmp(key, "DEVICE_CONFIG_BUZZER_WAV") && wav_path) {
		*value = wav_path;
	} else if (!strcmp(key, "DEVICE_CONFIG_BUZZER_SPEAKER") && speaker) {
		*value = speaker;
	} else {
		return host(context, key, value);
	}
	return 0;
}

static std_bool irq_active(void *context, AthrillDeviceIrqLine line)
{
	(void)context;
	return active[line.value];
}

static void batch(void *context)
{
	(void)context;
	batches++;
}

static sint32 build(const char *dtb)
{
	static AthrillDeviceTargetOps ops;
	ops = target;
	ops.host_value = settings;
	ops.irq_is_active = irq_active;
	ops.end_batch = batch;
	batches = 0;
	memset(active, 0, sizeof(active));
	return rebuild_board(dtb, &ops, NULL, runtime, &runtime);
}

static void destroy(void)
{
	athrill_device_destroy(runtime);
	runtime = NULL;
}

static void put(unsigned offset, uint16 value)
{
	TEST_CHECK(memory_write(NULL, PWM + offset, &value, 2) == 0);
}

static void start(unsigned period, unsigned high)
{
	write_reg(PINMUX, 0x20);
	write_reg(GATE, 0x1000);
	put(0, 0x80b);
	put(14, 0x40);
	put(24, 0x102);
	put(10, period / 8 - 1);
	put(20, high / 8);
	put(0, 0x808);
}

static void enable(std_bool on)
{
	write_reg(GPIO, ~ENABLE);
	write_reg(GPIO + (on ? 8 : 12), ENABLE);
}

static size_t read_file(const char *path, void *bytes, size_t size)
{
	FILE *file = fopen(path, "rb");
	TEST_CHECK(file);
	size_t length = fread(bytes, 1, size, file);
	TEST_CHECK(length < size && feof(file));
	TEST_CHECK(fclose(file) == 0);
	return length;
}

static void check_record(const char *expected)
{
	char actual[1024];
	size_t length = read_file(csv, actual, sizeof(actual));
	TEST_CHECK(length == strlen(expected) && !memcmp(actual, expected, length));
}

static uint32 little(const uint8 *bytes)
{
	return bytes[0] | (bytes[1] << 8) | (bytes[2] << 16) | ((uint32)bytes[3] << 24);
}

static uint8 audio[32768];

static size_t check_wav(unsigned samples)
{
	size_t size = read_file(wav, audio, sizeof(audio));
	TEST_CHECK(size == 44 + 2 * samples);
	TEST_CHECK(!memcmp(audio, "RIFF", 4) && !memcmp(audio + 8, "WAVEfmt ", 8));
	TEST_CHECK(little(audio + 4) == size - 8 && little(audio + 16) == 16);
	TEST_CHECK(little(audio + 20) == 0x10001 && little(audio + 24) == 48000);
	TEST_CHECK(little(audio + 28) == 96000 && little(audio + 32) == 0x100002);
	TEST_CHECK(!memcmp(audio + 36, "data", 4) && little(audio + 40) == size - 44);
	return size;
}

static int sample(unsigned index)
{
	const uint8 *p = audio + 44 + 2 * index;
	return (int16_t)(p[0] | (p[1] << 8));
}

typedef struct {
	AthrillDeviceTickResult tick;
	uint32 counter, gpio;
	unsigned irq, batches;
	std_bool active;
} Step;

static void observe(Step *step, unsigned time)
{
	clock_now = time;
	TEST_CHECK(athrill_device_tick(runtime, time, &step->tick) == 0);
	step->counter = read_reg(PWM + 8);
	step->gpio = read_reg(GPIO + 16);
	step->irq = interrupts[63];
	step->active = active[63];
	step->batches = batches;
}

static void script(Step *steps)
{
	TEST_CHECK(build(TEST_DTB_DIR "/pwm-beeper.dtb") == 0);
	start(PERIOD, HIGH);
	enable(TRUE);
	put(0x32, 0xa);
	put(0x34, 1);
	observe(steps, 0);
	clock_now = 30000;
	put(10, 18749);
	observe(steps + 1, 30000);
	clock_now = 60000;
	put(20, 6250);
	put(20, 6250);
	observe(steps + 2, 60000);
	clock_now = 90000;
	enable(FALSE);
	observe(steps + 3, 90000);
	clock_now = 120000;
	enable(TRUE);
	observe(steps + 4, 120000);
	clock_now = 180000;
	put(0, 0x80b);
	observe(steps + 5, 180000);
	destroy();
}

static void outputs(void)
{
	Step reference[6] = { 0 };
	Step actual[6] = { 0 };
	script(reference);
	TEST_CHECK(reference[5].irq > 0);
	record_path = csv;
	script(actual);
	check_record(SILENT "0," HZ1000
		"100000,2000.000,0.500000,1\n"
		"200000,2000.000,0.333333,1\n"
		"300000,0,0,0\n"
		"400000,2000.000,0.333333,1\n"
		"600000,0,0,0\n");
	TEST_CHECK(!memcmp(actual, reference, sizeof(actual)));
	record_path = NULL;
	wav_path = wav;
	script(actual);
	TEST_CHECK(!memcmp(actual, reference, sizeof(actual)));
	check_wav(180000 / CLOCKS);
}

static void enable_lines(void)
{
	record_path = csv;
	TEST_CHECK(build(TEST_DTB_DIR "/pwm-beeper-low.dtb") == 0);
	start(PERIOD, HIGH);
	clock_now = 3000;
	enable(TRUE);
	clock_now = 6000;
	enable(FALSE);
	check_record(SILENT "0," HZ1000 "10000,0,0,0\n" "20000," HZ1000);

	TEST_CHECK(build(TEST_DTB_DIR "/pwm-beeper-plain.dtb") == 0);
	start(PERIOD, HIGH);
	enable(TRUE);
	check_record(SILENT "0," HZ1000);

	/* A shadow transfer is due at the next zero. The GPIO write
	 * catches up the timer without an intervening tick. */
	TEST_CHECK(build(TEST_DTB_DIR "/pwm-beeper.dtb") == 0);
	enable(TRUE);
	start(PERIOD, HIGH);
	clock_now = 3000;
	put(14, 0);
	put(20, 18750);
	clock_now = 360000;
	enable(FALSE);
	check_record(SILENT "0," HZ1000 "1000026,1000.000,0.500000,1\n" "1200000,0,0,0\n");
	destroy();
}

static int expected(unsigned index, unsigned change)
{
	int sum = 0;
	for (unsigned t = index * CLOCKS; t < (index + 1) * CLOCKS; t++) {
		unsigned phase = t < change ? t : t - change;
		unsigned high = t < change ? HIGH : PERIOD / 2;
		sum += (phase % PERIOD < high ? 16384 : 0) - (t < change ? 4096 : 8192);
	}
	return sum < 0 ? (sum - CLOCKS / 2) / CLOCKS : (sum + CLOCKS / 2) / CLOCKS;
}

static void waveform(void)
{
	uint8 previous[sizeof(audio)];
	char text[256], previous_text[sizeof(text)];
	size_t text_size = 0;
	const unsigned change = PERIOD + 2500;
	for (unsigned run = 0; run < 3; run++) {
		TEST_CHECK(build(TEST_DTB_DIR "/pwm-beeper-plain.dtb") == 0);
		start(PERIOD, HIGH);
		clock_now = change;
		put(20, 18750);
		check_wav(48);
		clock_now = 4 * PERIOD;
		athrill_device_finish(runtime);
		size_t size = check_wav(192);
		clock_now += PERIOD;
		destroy();
		check_wav(192);
		size_t length = read_file(csv, text, sizeof(text));
		if (run) {
			TEST_CHECK(!memcmp(previous, audio, size));
			TEST_CHECK(length == text_size && !memcmp(previous_text, text, length));
		}
		memcpy(previous, audio, size);
		memcpy(previous_text, text, length);
		text_size = length;
	}
	for (unsigned i = 0; i < 192; i++) {
		TEST_CHECK(sample(i) == expected(i, change));
	}

	TEST_CHECK(build(TEST_DTB_DIR "/pwm-beeper-plain.dtb") == 0);
	start(PERIOD, HIGH);
	clock_now = 100 * PERIOD;
	destroy();
	check_wav(4800);
	int sum = 0;
	unsigned crossings = 0;
	for (unsigned i = 0; i < 4800; i++) {
		sum += sample(i);
		if (i && (sample(i) > 0) != (sample(i - 1) > 0)) {
			crossings++;
		}
	}
	TEST_CHECK(sum == 0 && crossings == 199);
}

static void reset_files(void)
{
	TEST_CHECK(build(TEST_DTB_DIR "/pwm-beeper-plain.dtb") == 0);
	start(PERIOD, HIGH);
	clock_now = PERIOD + 2500;
	put(20, 0);
	clock_now = 2 * PERIOD;
	put(20, 37500);
	clock_now += PERIOD;
	put(20, 0);
	athrill_device_finish(runtime);
	check_wav(144);
	TEST_CHECK(sample(48) == 4915);
	for (unsigned i = 49; i < 144; i++) {
		TEST_CHECK(sample(i) == 0);
	}
	check_record(SILENT "0," HZ1000 "1008333,0,0,0\n");
	TEST_CHECK(athrill_device_reset(runtime) == 0);
	check_record(HEADER "3000000,0,0,0\n");
	check_wav(0);
	clock_now += CLOCKS;
	TEST_CHECK(build(TEST_DTB_DIR "/pwm-beeper-plain.dtb") == 0);
	check_record(SILENT);
	check_wav(0);
	destroy();
}

static void timer(void)
{
	TEST_CHECK(build(TEST_DTB_DIR "/pwm-beeper-timer.dtb") == 0);
	write_reg(TIMER + 0x28, 2);
	write_reg(TIMER + 0x2c, 49999);
	write_reg(TIMER + 0x34, 12500);
	write_reg(TIMER + 0x18, 0x60);
	write_reg(TIMER + 0x20, 1);
	write_reg(TIMER + 0x14, 1);
	write_reg(TIMER, 1);
	board_tick(runtime, 3000);
	write_reg(TIMER, 0);
	board_tick(runtime, 6000);
	check_record(SILENT "10000," HZ1000 "20000,0,0,0\n");
	destroy();
}

/* Exercise periods beyond the register range and a clock that does
 * not divide into whole audio samples. */
static AthrillDevicePwmSample pin;

static uint64 uneven_rate(void *context)
{
	(void)context;
	return 1000003;
}

static sint32 read_pin(void *context, uint32 channel, AthrillDevicePwmSample *out)
{
	(void)context;
	(void)channel;
	*out = pin;
	return 0;
}

static sint32 get_pin(void *context, const char *name, uint32 index, AthrillDevicePwmChannel *out)
{
	static const AthrillDevicePwmProviderOps pwm = {
		.abi_minor = 35, .struct_size = offsetof(AthrillDevicePwmProviderOps, watch_changes),
		.sample = read_pin
	};
	(void)context;
	TEST_CHECK(!strcmp(name, "pwms") && index == 0);
	*out = (AthrillDevicePwmChannel){ .ops = &pwm, .channel = 1 };
	return 0;
}

static sint32 absent(void *context, const char *name, const void **data, uint32 *size)
{
	(void)context;
	(void)name;
	(void)data;
	(void)size;
	return -1;
}

static void limits(void)
{
	AthrillDeviceNodeOps properties = { .get_property = absent };
	AthrillDeviceNode node = { .ops = &properties };
	AthrillDeviceTargetOps ops = target;
	ops.host_value = settings;
	ops.time_frequency_hz = uneven_rate;
	AthrillDeviceCreateArgs create = { &ops, NULL, &node };
	AthrillDeviceResourceOps resources = { .get_pwm = get_pin };
	AthrillDeviceConnectArgs connect = { &resources, NULL };
	const AthrillDeviceModelOps *model = &athrill_device_pwm_beeper_model;
	void *instance;
	TEST_CHECK(model->create(&create, &instance) == 0);
	TEST_CHECK(model->connect(instance, &connect) == 0);
	clock_now = 123;
	pin = (AthrillDevicePwmSample){ TRUE, UINT64_MAX, UINT64_MAX - 1 };
	TEST_CHECK(model->reset(instance) == 0);
	check_record(HEADER "122999,0.000,0.999999,1\n");
	clock_now += 100;
	pin = (AthrillDevicePwmSample){ TRUE, 100, 50 };
	AthrillDeviceTickResult tick;
	TEST_CHECK(model->tick(instance, clock_now, &tick) == 0);
	TEST_CHECK(tick.can_skip && tick.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	TEST_CHECK(tick.next_event_interval == ATHRILL_DEVICE_NO_EVENT);
	clock_now += 10000;
	model->destroy(instance);
	check_wav(484);
	for (unsigned i = 0; i < 484; i++) {
		/* Sum the overlap with each target clock, in 1/48000 clocks. */
		unsigned begin = i * 1000003;
		unsigned end = begin + 1000003;
		int64_t sum = 0;
		for (unsigned t = begin / 48000; t * 48000 < end; t++) {
			unsigned left = t * 48000 > begin ? t * 48000 : begin;
			unsigned right = (t + 1) * 48000 < end ? (t + 1) * 48000 : end;
			if (t >= 100) {
				sum += (right - left) * ((t % 100 < 50) ? 8192LL : -8192LL);
			}
		}
		TEST_CHECK(sample(i) == (sum + (sum < 0 ? -500001 : 500001)) / 1000003);
	}
}

static void errors(void)
{
	FILE *messages = tmpfile();
	TEST_CHECK(messages);
	int saved = dup(fileno(stderr));
	TEST_CHECK(saved >= 0 && dup2(fileno(messages), fileno(stderr)) >= 0);
	speaker = "2";
	TEST_CHECK(build(TEST_DTB_DIR "/pwm-beeper.dtb") != 0 && !runtime);
	speaker = "0";
	record_path = "missing-directory/record";
	TEST_CHECK(build(TEST_DTB_DIR "/pwm-beeper.dtb") != 0 && !runtime);
	record_path = csv;
	wav_path = "missing-directory/audio";
	TEST_CHECK(build(TEST_DTB_DIR "/pwm-beeper.dtb") != 0 && !runtime);
	wav_path = wav;
	TEST_CHECK(build(TEST_DTB_DIR "/pwm-beeper-plain.dtb") == 0);
	start(10000, 5000);
	clock_now = 10000;
	put(20, 250);
	clock_now = 20000;
	destroy();
	TEST_CHECK(fflush(stderr) == 0 && dup2(saved, fileno(stderr)) >= 0);
	close(saved);
	rewind(messages);
	char lines[4096];
	size_t size = fread(lines, 1, sizeof(lines) - 1, messages);
	lines[size] = 0;
	fclose(messages);
	TEST_CHECK(strstr(lines, "DEVICE_CONFIG_BUZZER_SPEAKER"));
	TEST_CHECK(strstr(lines, "DEVICE_CONFIG_BUZZER_FILE missing-directory/record"));
	TEST_CHECK(strstr(lines, "DEVICE_CONFIG_BUZZER_WAV missing-directory/audio"));
	const char *warning = strstr(lines, "PWM carrier");
	TEST_CHECK(warning && !strstr(warning + 1, "PWM carrier"));
	check_record(SILENT "0,30000.000,0.500000,1\n" "33333,30000.000,0.200000,1\n");
	check_wav(3);
	TEST_CHECK(!sample(0) && !sample(1) && !sample(2));
}

static void voice(void)
{
	BeeperVoice state = { 0 };
	int16_t buffer[4800];
	pwm_beeper_fill(&state, 0, buffer, 4800);
	for (unsigned i = 0; i < 4800; i++) {
		TEST_CHECK(!buffer[i]);
	}
	uint64 tone = ((uint64)1000000 << 32) | 500000;
	pwm_beeper_fill(&state, tone, buffer, 4800);
	unsigned crossings = 0;
	for (unsigned i = 0; i < 4800; i++) {
		TEST_CHECK(abs(buffer[i]) <= 4096);
		if (i && (buffer[i] > 0) != (buffer[i - 1] > 0)) {
			crossings++;
		}
	}
	TEST_CHECK(crossings == 199 && buffer[0] > 0 && buffer[0] < 44);
	int last = buffer[4799];
	pwm_beeper_fill(&state, ((uint64)500000 << 32) | 250000, buffer, 4800);
	TEST_CHECK(abs(buffer[0] - last) <= 44 && buffer[0] != 0);
	TEST_CHECK(buffer[192] == 4096 && buffer[204] == -4096);
	last = buffer[4799];
	pwm_beeper_fill(&state, 0, buffer, 4800);
	TEST_CHECK(abs(buffer[0] - last) <= 44 && !buffer[191] && !buffer[4799]);
}

int main(void)
{
	int file = mkstemp(csv);
	TEST_CHECK(file >= 0);
	close(file);
	file = mkstemp(wav);
	TEST_CHECK(file >= 0);
	close(file);
	outputs();
	enable_lines();
	waveform();
	reset_files();
	timer();
	limits();
	errors();
	voice();
	remove(csv);
	remove(wav);
	return 0;
}
