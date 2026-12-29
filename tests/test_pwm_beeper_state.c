/* SPDX-License-Identifier: MIT */
#include "state_check.h"
#include "test_check.h"

/* The fallback provider has no watch. Inspect the held tone between polls. */
#include "pwm_beeper.c"

#ifdef _WIN32
#define close _close
#else
#include <unistd.h>
#endif

typedef struct {
	void *beeper;
	std_bool checking, restoring;
	uint64 clock;
	AthrillDevicePwmSample sample;
	unsigned polls;
	const char *csv, *wav, *speaker;
} Target;

static Target *target(void *context)
{
	Target *t = context;
	TEST_CHECK(!t->checking);
	return t;
}

static std_bool is_restoring(void *context)
{
	return target(context)->restoring;
}

static uint64 now(void *context)
{
	return target(context)->clock;
}

static uint64 frequency(void *context)
{
	(void)target(context);
	return 1000000;
}

static sint32 host(void *context, const char *key, const char **value)
{
	Target *t = target(context);
	if (!strcmp(key, RECORD_KEY)) {
		*value = t->csv;
	} else if (!strcmp(key, WAV_KEY)) {
		*value = t->wav;
	} else {
		TEST_CHECK(!strcmp(key, SPEAKER_KEY));
		*value = t->speaker;
	}
	return *value ? 0 : -1;
}

static sint32 sample(void *context, uint32 channel, AthrillDevicePwmSample *out)
{
	Target *t = target(context);
	TEST_CHECK(channel == 1 && !t->restoring);
	t->polls++;
	*out = t->sample;
	return 0;
}

static sint32 get_pwm(void *context, const char *name, uint32 index, AthrillDevicePwmChannel *out)
{
	static const AthrillDevicePwmProviderOps provider = {
		.abi_minor = 34, .struct_size = offsetof(AthrillDevicePwmProviderOps, watch_changes),
		.sample = sample
	};
	TEST_CHECK(!strcmp(name, "pwms") && !index);
	*out = (AthrillDevicePwmChannel){ .ops = &provider, .instance = target(context), .channel = 1 };
	return 0;
}

static sint32 property(void *context, const char *name, const void **data, uint32 *size)
{
	(void)target(context);
	(void)data;
	(void)size;
	TEST_CHECK(!strcmp(name, "enable-gpios"));
	return -1;
}

static const AthrillDeviceModelOps *model = &athrill_device_pwm_beeper_model;

static void start(Target *t, std_bool restore)
{
	static const AthrillDeviceNodeOps node_ops = { .get_property = property };
	static const AthrillDeviceTargetOps ops = {
		.abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(ops),
		.time_now = now, .time_frequency_hz = frequency, .host_value = host, .restoring = is_restoring
	};
	static const AthrillDeviceResourceOps resources = { .get_pwm = get_pwm };
	AthrillDeviceNode node = { .ops = &node_ops, .context = t };
	AthrillDeviceCreateArgs create = { &ops, t, &node };
	AthrillDeviceConnectArgs connect = { &resources, t };
	t->restoring = restore;
	TEST_CHECK(!model->create(&create, &t->beeper));
	TEST_CHECK(!model->connect(t->beeper, &connect));
	TEST_CHECK(!model->reset(t->beeper));
	TEST_CHECK(t->polls == (restore ? 0U : 1U));
}

static const AthrillDevicePwmSample steps[] = {
	{TRUE, 1000, 250}, {TRUE, 1000, 250}, {TRUE, 40, 20}, {TRUE, 20, 8},
	{TRUE, 2000, 700}, {TRUE, 2000000, 1000000}, {TRUE, 10, 0}, {FALSE, 100, 50},
	{TRUE, 100, 75}, {TRUE, 100, 100}
};

static void step(Target *t, size_t i)
{
	t->clock = 10 + 37 * i;
	t->sample = steps[i];
	AthrillDeviceTickResult tick = {0};
	TEST_CHECK(!model->tick(t->beeper, t->clock, &tick));
	TEST_CHECK(tick.can_skip && tick.contract == ATHRILL_DEVICE_TICK_DEADLINE);
	TEST_CHECK(tick.next_event_interval == ATHRILL_DEVICE_NO_EVENT);
}

static void compare(const Target *a, const Target *b)
{
	const Beeper *x = a->beeper, *y = b->beeper;
	TEST_CHECK(a->polls == b->polls);
	TEST_CHECK(x->enabled == y->enabled && x->running == y->running && x->warned == y->warned);
	TEST_CHECK(x->since == y->since && x->period == y->period && x->high == y->high);
	TEST_CHECK(x->audible == y->audible);
}

static void replay(void)
{
	size_t count = sizeof(steps) / sizeof(steps[0]);
	for (size_t cut = 0; cut <= count; cut++) {
		Target a = {0}, b = {0};
		start(&a, FALSE);
		for (size_t i = 0; i < cut; i++) {
			step(&a, i);
		}
		start(&b, TRUE);
		b.clock = a.clock;
		b.polls = a.polls;
		a.checking = b.checking = TRUE;
		state_check(model->state, a.beeper, b.beeper);
		a.checking = b.checking = b.restoring = FALSE;
		compare(&a, &b);
		for (size_t i = cut; i < count; i++) {
			step(&a, i);
			step(&b, i);
			compare(&a, &b);
		}
		model->destroy(a.beeper);
		model->destroy(b.beeper);
	}
}

/* The host speaker is a new connection. Exercise it without a sound device. */
static unsigned opens, closes, tones;
static uint32 last_period, last_high;

int pwm_beeper_speaker_open(void)
{
	opens++;
	return 0;
}

void pwm_beeper_speaker_set(uint32 period, uint32 high)
{
	tones++;
	last_period = period;
	last_high = high;
}

void pwm_beeper_speaker_close(void)
{
	closes++;
}

static void outside(void *context, const char *kind, const char *need)
{
	TEST_CHECK(!strcmp(kind, "sound") && !strcmp(need, SPEAKER_KEY));
	(*(unsigned *)context)++;
}

static void speaker(void)
{
	Target a = {.speaker = "1", .sample = steps[0]}, b = {.speaker = "1"};
	start(&a, FALSE);
	TEST_CHECK(opens == 1 && tones == 1);
	unsigned notices = 0;
	AthrillStateIo io = { .context = &notices, .mode = ATHRILL_STATE_ASK, .outside = outside };
	model->state->ask(a.beeper, &io);
	TEST_CHECK(notices == 1);
	start(&b, TRUE);
	TEST_CHECK(opens == 1 && tones == 1);
	StateBuffer saved = {0};
	io = state_io(&saved, ATHRILL_STATE_SAVE);
	model->state->fields(a.beeper, &io);
	model->destroy(a.beeper);
	b.checking = TRUE;
	io = state_io(&saved, ATHRILL_STATE_CHECK);
	model->state->fields(b.beeper, &io);
	io = state_io(&saved, ATHRILL_STATE_LOAD);
	model->state->fields(b.beeper, &io);
	TEST_CHECK(opens == 1 && tones == 2 && closes == 1);
	model->state->loaded(b.beeper);
	TEST_CHECK(opens == 2 && tones == 3 && last_period == 1000000 && last_high == 250000);
	b.checking = b.restoring = FALSE;
	model->destroy(b.beeper);
	TEST_CHECK(closes == 2);
	free(saved.data);
}

static size_t read_file(const char *path, char *data, size_t size)
{
	FILE *file = fopen(path, "rb");
	TEST_CHECK(file);
	size_t bytes = fread(data, 1, size, file);
	TEST_CHECK(feof(file) && !fclose(file));
	return bytes;
}

static void recordings(void)
{
	char csv[] = "beeper-csv-XXXXXX", wav[] = "beeper-wav-XXXXXX";
	char new_csv[64], new_wav[64], data[256];
	int fd = mkstemp(csv);
	TEST_CHECK(fd >= 0 && !close(fd));
	fd = mkstemp(wav);
	TEST_CHECK(fd >= 0 && !close(fd));
	snprintf(new_csv, sizeof(new_csv), "%s.restore-1", csv);
	snprintf(new_wav, sizeof(new_wav), "%s.restore-1", wav);
	Target a = {.csv = csv, .wav = wav, .sample = steps[0]}, b = {.csv = csv, .wav = wav};
	start(&a, FALSE);
	step(&a, 4);
	a.clock += 73;
	size_t before = read_file(csv, data, sizeof(data));
	start(&b, TRUE);
	TEST_CHECK(read_file(csv, data, sizeof(data)) == before);
	TEST_CHECK(read_file(wav, data, sizeof(data)) > 44);
	b.clock = a.clock;
	state_check(model->state, a.beeper, b.beeper);
	b.restoring = FALSE;
	TEST_CHECK(read_file(csv, data, sizeof(data)) == before);
	TEST_CHECK(read_file(new_csv, data, sizeof(data)) > 0);
	TEST_CHECK(read_file(new_wav, data, sizeof(data)) == 44);
	a.clock += 1000;
	b.clock += 1000;
	model->destroy(a.beeper);
	model->destroy(b.beeper);
	TEST_CHECK(read_file(new_wav, data, sizeof(data)) == 44 + 96);
	TEST_CHECK(!memcmp(data, "RIFF", 4) && !memcmp(data + 8, "WAVE", 4));
	TEST_CHECK(!remove(new_csv) && !remove(new_wav) && !remove(csv) && !remove(wav));
}

int main(void)
{
	replay();
	speaker();
	recordings();
	return 0;
}
