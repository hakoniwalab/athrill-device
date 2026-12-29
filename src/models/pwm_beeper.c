/* SPDX-License-Identifier: MIT */
#include "models.h"
#include "athrill_clock_rate.h"
#include "pwm_beeper_speaker.h"

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define RECORD_KEY "DEVICE_CONFIG_BUZZER_FILE"
#define WAV_KEY "DEVICE_CONFIG_BUZZER_WAV"
#define SPEAKER_KEY "DEVICE_CONFIG_BUZZER_SPEAKER"
#define MAX_SAMPLES ((UINT32_MAX - 44U) / 2U)

typedef struct {
	const AthrillDeviceTargetOps *target_ops;
	void *target;
	const AthrillDeviceResourceOps *resources;
	void *context;
	AthrillClockRate rate;
	AthrillDevicePwmChannel pwm;
	AthrillDeviceGpioLine enable;
	std_bool has_enable, active_low, enabled, watched;
	std_bool running, speaker, warned, audible;
	std_bool restore_speaker, restore_record, restore_wav;
	uint64 start, since, period, high;
	uint64 first_tone;
	FILE *record, *wav;
	uint32 samples;
	int64_t area;
	uint64 denominator, duty_num, duty_den;
} Beeper;

/* floor(a * b / divisor). Use long division when the product would
 * overflow, including for a full-width PWM period. */
static uint64 fraction(uint64 a, uint64 b, uint64 divisor)
{
	if (!a || b <= UINT64_MAX / a) {
		return a * b / divisor;
	}
	uint64 whole = a / divisor * b;
	a %= divisor;
	uint64 result = 0;
	uint64 rest = 0;
	for (unsigned bit = 64; bit-- > 0;) {
		result *= 2;
		if (rest >= divisor - rest) {
			rest -= divisor - rest;
			result++;
		} else {
			rest += rest;
		}
		if ((b >> bit) & 1) {
			if (rest >= divisor - a) {
				rest -= divisor - a;
				result++;
			} else {
				rest += a;
			}
		}
	}
	return whole + result;
}

static void failed(FILE **file, const char *key)
{
	fprintf(stderr, "pwm-beeper: cannot write %s\n", key);
	fclose(*file);
	*file = NULL;
}

static void record(Beeper *b, uint64 now)
{
	uint64 time = athrill_clock_to_time(b->rate, now).ns;
	int written;
	if (b->period) {
		uint64 hz = b->rate.hz / b->period;
		uint64 milli = fraction(b->rate.hz % b->period, 1000, b->period);
		uint64 duty = fraction(b->high, 1000000, b->period);
		written = fprintf(b->record, "%" PRIu64 ",%" PRIu64 ".%03" PRIu64
			",0.%06" PRIu64 ",1\n", time, hz, milli, duty);
	} else {
		written = fprintf(b->record, "%" PRIu64 ",0,0,0\n", time);
	}
	if (written < 0 || fflush(b->record)) {
		failed(&b->record, RECORD_KEY);
	}
}

static void little_endian(uint8 *bytes, uint32 value)
{
	for (unsigned i = 0; i < 4; i++) {
		bytes[i] = value >> (8 * i);
	}
}

static void header(Beeper *b)
{
	uint8 bytes[44] = {
		'R', 'I', 'F', 'F', 0, 0, 0, 0, 'W', 'A', 'V', 'E',
		'f', 'm', 't', ' ', 16, 0, 0, 0, 1, 0, 1, 0,
		0, 0, 0, 0, 0, 0, 0, 0, 2, 0, 16, 0, 'd', 'a', 't', 'a'
	};
	little_endian(bytes + 4, 36 + 2 * b->samples);
	little_endian(bytes + 24, BEEPER_RATE);
	little_endian(bytes + 28, 2 * BEEPER_RATE);
	little_endian(bytes + 40, 2 * b->samples);
	if (fseek(b->wav, 0, SEEK_SET) || fwrite(bytes, 1, sizeof(bytes), b->wav) != sizeof(bytes) ||
	    fseek(b->wav, 0, SEEK_END) || fflush(b->wav)) {
		failed(&b->wav, WAV_KEY);
	}
}

static uint64 gcd(uint64 a, uint64 b)
{
	while (b) {
		uint64 rest = a % b;
		a = b;
		b = rest;
	}
	return a;
}

/* Time is in 1/48000 of a target clock. The sample is at most half
 * a period long, so it intersects at most two high intervals. */
static void integrate(Beeper *b, uint64 phase, uint64 length)
{
	uint64 period = b->period * BEEPER_RATE;
	uint64 high = b->high * BEEPER_RATE;
	uint64 end = phase + length;
	uint64 on = 0;
	if (phase < high) {
		on = (end < high ? end : high) - phase;
	}
	if (end > period) {
		uint64 wrap = end - period;
		on += wrap < high ? wrap : high;
	}

	/* Keep a common denominator across changes inside a sample.
	 * The magnitude of the area is at most one sample times that denominator. */
	uint64 factor = b->duty_den;
	if (b->denominator != 1) {
		factor /= gcd(b->denominator, factor);
	}
	uint64 limit = INT64_MAX / b->rate.hz;
	if (factor <= limit / b->denominator) {
		b->area *= (int64_t)factor;
		b->denominator *= factor;
		b->area += (int64_t)(on * b->denominator);
		b->area -= (int64_t)(length * (b->denominator / b->duty_den) * b->duty_num);
	} else {
		/* For very large, relatively prime periods retain the finest
		 * fixed-point clock fraction that fits in the accumulator. */
		uint64 magnitude = b->area < 0 ? -b->area : b->area;
		int64_t scaled = (int64_t)fraction(magnitude, limit, b->denominator);
		b->area = b->area < 0 ? -scaled : scaled;
		b->denominator = limit;
		b->area += (int64_t)(on * limit);
		b->area -= (int64_t)fraction(b->duty_num, length * limit, b->duty_den);
	}
}

static uint16 pcm(Beeper *b)
{
	uint64 magnitude = b->area < 0 ? -b->area : b->area;
	uint64 value = (fraction(magnitude, 32768, b->rate.hz * b->denominator) + 1) / 2;
	uint16 result = b->area < 0 ? -value : value;
	b->area = 0;
	b->denominator = 1;
	return result;
}

static void write_wav(Beeper *b, uint64 now)
{
	uint8 block[4096];
	unsigned used = 0;
	uint64 rate = b->rate.hz;
	uint64 elapsed = now - b->start;
	uint64 seconds = elapsed / rate;
	uint64 end = seconds > MAX_SAMPLES / BEEPER_RATE ? MAX_SAMPLES :
		athrill_clock_to_units(b->rate, elapsed, BEEPER_RATE);
	if (end > MAX_SAMPLES) {
		end = MAX_SAMPLES;
	}
	uint64 offset = ((b->since - b->start) % rate * BEEPER_RATE) % rate;
	uint64 phase = 0;
	while (b->samples < end) {
		uint64 length = rate - offset;
		unsigned count = 1;
		if (b->audible) {
			integrate(b, phase, length);
			phase = (phase + length) % (b->period * BEEPER_RATE);
		}
		if (!b->audible && !b->area) {
			unsigned space = (sizeof(block) - used) / 2;
			count = end - b->samples < space ? end - b->samples : space;
			memset(block + used, 0, 2 * count);
		} else {
			uint16 value = pcm(b);
			block[used] = value;
			block[used + 1] = value >> 8;
		}
		used += 2 * count;
		b->samples += count;
		offset = 0;
		if (used == sizeof(block) || b->samples == end) {
			if (fwrite(block, 1, used, b->wav) != used) {
				failed(&b->wav, WAV_KEY);
				return;
			}
			used = 0;
		}
	}
	if (end == MAX_SAMPLES) {
		header(b);
		if (b->wav) {
			fprintf(stderr, "pwm-beeper: WAV reached the 4 GiB limit\n");
			fclose(b->wav);
			b->wav = NULL;
		}
		return;
	}
	uint64 tail = (elapsed % rate * BEEPER_RATE) % rate;
	if (b->audible && tail > offset) {
		integrate(b, phase, tail - offset);
	}
	header(b);
}

static inline void set_tone(Beeper *b)
{
	if (!b->audible) {
		pwm_beeper_speaker_set(0, 0);
	} else {
		pwm_beeper_speaker_set(athrill_clock_to_time(b->rate, b->period).ns,
			athrill_clock_to_time(b->rate, b->high).ns);
	}
}

static void change(Beeper *b, uint64 now, const AthrillDevicePwmSample *sample)
{
	uint64 period = sample->period_clocks;
	uint64 high = sample->high_clocks;
	if (!b->enabled || !sample->enabled || !high || high >= period) {
		period = 0;
		high = 0;
	}
	if (b->running && b->period == period && b->high == high) {
		return;
	}
	if (b->running && now < b->since) {
		now = b->since;
	}
	if (b->running && b->wav) {
		write_wav(b, now);
	}
	b->running = TRUE;
	b->since = now;
	b->period = period;
	b->high = high;
	if (b->record) {
		record(b, now);
	}
	std_bool carrier = period && period <= (b->rate.hz - 1) / (BEEPER_RATE / 2);
	b->audible = period && !carrier && period <= b->rate.hz;
	if (b->audible && b->wav) {
		uint64 common = gcd(period, high);
		b->duty_num = high / common;
		b->duty_den = period / common;
	}
	if (carrier && !b->warned) {
		fprintf(stderr, "pwm-beeper: PWM carrier above 24 kHz is unsupported\n");
		b->warned = TRUE;
	}
	if (b->speaker) {
		set_tone(b);
	}
}

static void pwm_changed(void *instance, uint32 channel, uint64 time, const AthrillDevicePwmSample *sample)
{
	Beeper *b = instance;
	(void)channel;
	if (b->running) {
		change(b, time, sample);
	}
}

static void enable_changed(void *instance, std_bool high)
{
	Beeper *b = instance;
	AthrillDevicePwmSample sample;
	/* Sampling can deliver earlier shadow transfers under the old enable. */
	if (b->running && !b->pwm.ops->sample(b->pwm.instance, b->pwm.channel, &sample)) {
		b->enabled = high != b->active_low;
		change(b, b->target_ops->time_now(b->target), &sample);
	}
}

static sint32 connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Beeper *b = instance;
	b->resources = args->resources;
	b->context = args->context;
	if (b->resources->get_pwm(b->context, "pwms", 0, &b->pwm) != 0) {
		return -1;
	}
	const AthrillDevicePwmProviderOps *ops = b->pwm.ops;
	b->watched = ops->abi_minor >= 35 &&
		ops->struct_size >= offsetof(AthrillDevicePwmProviderOps, watch_changes) + sizeof(ops->watch_changes) &&
		ops->watch_changes;
	if (b->watched && ops->watch_changes(b->pwm.instance, b->pwm.channel, pwm_changed, b) != 0) {
		return -1;
	}
	if (b->has_enable && (b->resources->get_gpio(b->context, "enable-gpios", 0, &b->enable) != 0 ||
	    b->resources->watch_gpio(b->context, b->enable, enable_changed, b) != 0)) {
		return -1;
	}
	return 0;
}

static sint32 tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Beeper *b = instance;
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->can_skip = TRUE;
	result->next_event_interval = ATHRILL_DEVICE_NO_EVENT;
	if (!b->watched && b->running) {
		AthrillDevicePwmSample sample;
		if (!b->pwm.ops->sample(b->pwm.instance, b->pwm.channel, &sample)) {
			change(b, now, &sample);
		}
	}
	return 0;
}

static std_bool restoring(const Beeper *b)
{
	const AthrillDeviceTargetOps *ops = b->target_ops;
	return ops->abi_minor >= 36U && ops->struct_size >= sizeof(*ops) &&
		ops->restoring && ops->restoring(b->target);
}

/* A restore can run alongside the original, or be repeated. */
static FILE *new_file(const char *path)
{
	FILE *file = fopen(path, "wbx");
	if (file || errno != EEXIST) {
		return file;
	}
	size_t size = strlen(path) + sizeof(".restore-4294967295");
	char *name = malloc(size);
	if (!name) {
		return NULL;
	}
	for (uint32 i = 1; i != 0; i++) {
		snprintf(name, size, "%s.restore-%" PRIu32, path, i);
		file = fopen(name, "wbx");
		if (file || errno != EEXIST) {
			break;
		}
	}
	free(name);
	return file;
}

static const char *path_for(Beeper *b, const char *key)
{
	const char *path;
	if (!b->target_ops->host_value || b->target_ops->host_value(b->target, key, &path)) {
		return NULL;
	}
	return path;
}

static sint32 open_file(Beeper *b, const char *key, FILE **file, std_bool fresh)
{
	if (*file) {
		fclose(*file);
		*file = NULL;
	}
	const char *path = path_for(b, key);
	if (!path) {
		return 0;
	}
	*file = fresh ? new_file(path) : fopen(path, "wb");
	if (!*file) {
		fprintf(stderr, "pwm-beeper: cannot open %s %s\n", key, path);
		return -1;
	}
	return 0;
}

static sint32 reset(void *instance)
{
	Beeper *b = instance;
	AthrillDevicePwmSample sample;
	std_bool high = FALSE;
	b->running = FALSE;
	if (restoring(b)) {
		b->restore_record = path_for(b, RECORD_KEY) != NULL;
		b->restore_wav = path_for(b, WAV_KEY) != NULL;
		return 0;
	}
	if ((b->has_enable && b->resources->gpio_read(b->context, b->enable, &high) != 0) ||
	    b->pwm.ops->sample(b->pwm.instance, b->pwm.channel, &sample) != 0) {
		return -1;
	}
	b->enabled = !b->has_enable || high != b->active_low;
	if (open_file(b, RECORD_KEY, &b->record, FALSE) || open_file(b, WAV_KEY, &b->wav, FALSE)) {
		return -1;
	}
	b->start = b->target_ops->time_now(b->target);
	b->since = b->start;
	b->first_tone = b->since;
	b->samples = 0;
	b->area = 0;
	b->denominator = 1;
	if (b->wav) {
		header(b);
	}
	if (b->record && fputs("time_ns,frequency_hz,duty,on\n", b->record) < 0) {
		failed(&b->record, RECORD_KEY);
	}
	change(b, b->start, &sample);
	return 0;
}

void pwm_beeper_finish(void *instance)
{
	Beeper *b = instance;
	if (b->running && b->wav) {
		uint64 now = b->target_ops->time_now(b->target);
		if (now >= b->since) {
			write_wav(b, now);
		}
	}
	b->running = FALSE;
	if (b->speaker) {
		pwm_beeper_speaker_set(0, 0);
	}
}

static void destroy(void *instance)
{
	Beeper *b = instance;
	pwm_beeper_finish(b);
	if (b->record) {
		fclose(b->record);
	}
	if (b->wav) {
		fclose(b->wav);
	}
	if (b->speaker) {
		pwm_beeper_speaker_close();
	}
	free(b);
}

static sint32 create(const AthrillDeviceCreateArgs *args, void **instance)
{
	const char *speaker = NULL;
	if (args->target_ops->host_value && args->target_ops->host_value(args->target, SPEAKER_KEY, &speaker)) {
		speaker = NULL;
	}
	if (speaker && strcmp(speaker, "0") && strcmp(speaker, "1")) {
		fprintf(stderr, "pwm-beeper: %s must be 0 or 1\n", SPEAKER_KEY);
		return -1;
	}
	Beeper *b = calloc(1, sizeof(*b));
	if (!b || !args->target_ops->time_now || !args->target_ops->time_frequency_hz ||
	    !(b->rate.hz = args->target_ops->time_frequency_hz(args->target))) {
		free(b);
		return -1;
	}
	b->target_ops = args->target_ops;
	b->target = args->target;
	const AthrillDeviceNode *node = args->node;
	uint32 flags;
	const void *data;
	uint32 size;
	b->has_enable = !node->ops->get_property(node->context, "enable-gpios", &data, &size);
	if (b->has_enable && node->ops->get_u32(node->context, "enable-gpios", 2, &flags) != 0) {
		free(b);
		return -1;
	}
	b->active_low = b->has_enable && (flags & 1);
	if (speaker && *speaker == '1') {
		b->restore_speaker = restoring(b);
		b->speaker = !b->restore_speaker && !pwm_beeper_speaker_open();
	}
	*instance = b;
	return 0;
}

static void ask(void *instance, const AthrillStateIo *io)
{
	Beeper *b = instance;
	if (b->speaker) {
		io->outside(io->context, "sound", SPEAKER_KEY);
	}
}

static void fields(void *instance, const AthrillStateIo *io)
{
	Beeper *b = instance;
	ATHRILL_STATE_BOOL(io, b, enabled);
	ATHRILL_STATE_BOOL(io, b, running);
	ATHRILL_STATE_BOOL(io, b, warned);
	/* The first tone of a new WAV can have begun before the recording. */
	Beeper tone = {0};
	if (io->mode == ATHRILL_STATE_ASK || io->mode == ATHRILL_STATE_SAVE) {
		tone.since = b->wav && b->since == b->start ? b->first_tone : b->since;
	}
	uint64 since = ATHRILL_STATE_U64(io, &tone, since);
	if (io->mode == ATHRILL_STATE_LOAD) {
		b->since = since;
	}
	ATHRILL_STATE_U64(io, b, period);
	ATHRILL_STATE_U64(io, b, high);
}

static void loaded(void *instance)
{
	Beeper *b = instance;
	b->audible = b->period > (b->rate.hz - 1) / (BEEPER_RATE / 2) && b->period <= b->rate.hz;
	if (b->restore_speaker) {
		b->speaker = !pwm_beeper_speaker_open();
		if (b->speaker && b->running) {
			set_tone(b);
		}
	}
	if (!b->running || (!b->restore_record && !b->restore_wav)) {
		return;
	}
	uint64 now = b->target_ops->time_now(b->target);
	if (b->restore_record && !open_file(b, RECORD_KEY, &b->record, TRUE) && b->record) {
		if (fputs("time_ns,frequency_hz,duty,on\n", b->record) < 0) {
			failed(&b->record, RECORD_KEY);
		} else {
			record(b, now);
		}
	}
	if (b->restore_wav && !open_file(b, WAV_KEY, &b->wav, TRUE) && b->wav) {
		/* Start a new sample at the restore clock, with the held tone. */
		b->first_tone = b->since;
		b->start = b->since = now;
		b->samples = 0;
		b->area = 0;
		b->denominator = 1;
		if (b->audible) {
			uint64 common = gcd(b->period, b->high);
			b->duty_num = b->high / common;
			b->duty_den = b->period / common;
		}
		header(b);
	}
}

static const AthrillDeviceStateOps state = {
	ATHRILL_STATE_ABI, sizeof(state), "pwm-beeper", 1, ask, fields, loaded, NULL
};

const AthrillDeviceModelOps athrill_device_pwm_beeper_model = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDeviceModelOps),
	.model_name = "pwm-beeper",
	.model_version = "1",
	.create = create,
	.destroy = destroy,
	.connect = connect,
	.reset = reset,
	.tick = tick,
	.state = &state
};
