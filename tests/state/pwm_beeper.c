/* docs/design/state/pwm-beeper.md
 * SPDX-License-Identifier: MIT
 */
#define _XOPEN_SOURCE 700
#define _DARWIN_C_SOURCE
#include "part_check.h"
#include "models.h"
#include "pwm_beeper_speaker.h"

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef _WIN32
#include <direct.h>
#include <process.h>
#define make_dir(path) mkdir(path)
#define TEST_DIR "."
#else
#include <sys/stat.h>
#include <unistd.h>
#define make_dir(path) mkdir(path, 0700)
#define TEST_DIR "/tmp"
#endif

enum { TICK, RESET, PWM, GATE, PENDING, FAIL, FINISH, RESTORE, RENDER, LATE, SAVE };
enum { PLAIN = 1, POLL = 2, LOW = 4, OFF = 8, GHZ = 16, TEXT = 32 };
enum { R = 48000, CAP = 2147483625 };

typedef struct {
	uint64 H;
	std_bool gate, low, watch, text, wav, live;
} P;

static P parameters(unsigned config)
{
	return (P){config & GHZ ? 1000000000U : 48000000U, !(config & PLAIN), !!(config & LOW),
		!(config & POLL), !(config & OFF), !(config & (OFF | TEXT)), !(config & OFF)};
}

/* The provider owns the wave, including a transfer due on the next sample. */
typedef struct {
	AthrillDevicePwmSample wave;
	std_bool gate, fail, pending;
	uint64 time;
} Links;

static AthrillDevicePwmSample wave(const PartEvent *e)
{
	return (AthrillDevicePwmSample){e->a != 0, e->a, e->b};
}

typedef struct {
	P p;
	Links links;
	void *beeper;
	AthrillDeviceNode node;
	AthrillDevicePwmProviderOps pwm;
	AthrillDevicePwmChangeCallback change;
	AthrillDeviceGpioEdge edge;
	void *listener, *pin;
	uint64 clock, command;
	std_bool restoring, files, opening, speaker;
	unsigned calls, samples, reads, commands, opens, closes;
	char csv[512], wav[512];
	BeeperVoice voice;
} World;

static const AthrillDeviceModelOps *const model = &athrill_device_pwm_beeper_model;
static World *host;

static World *world_of(void *context)
{
	World *w = context;
	w->calls++;
	part_touch();
	return w;
}

/* loaded() is allowed to ask for the time and paths and to start the speaker. */
static World *output_of(World *w)
{
	if (w->opening) {
		w->calls++;
		return w;
	}
	return world_of(w);
}

static uint64 time_now(void *context) { return output_of(context)->clock; }
static uint64 frequency(void *context) { return world_of(context)->p.H; }
static std_bool restoring(void *context) { return world_of(context)->restoring; }

static sint32 host_value(void *context, const char *key, const char **value)
{
	World *w = output_of(context);
	if (!strcmp(key, "DEVICE_CONFIG_BUZZER_SPEAKER") && w->p.live) {
		*value = "1";
	} else if (w->files && w->p.text && !strcmp(key, "DEVICE_CONFIG_BUZZER_FILE")) {
		*value = w->csv;
	} else if (w->files && w->p.wav && !strcmp(key, "DEVICE_CONFIG_BUZZER_WAV")) {
		*value = w->wav;
	} else {
		return -1;
	}
	return 0;
}

static sint32 get_property(void *context, const char *name, const void **data, uint32 *size)
{
	World *w = world_of(context);
	if (!w->p.gate || strcmp(name, "enable-gpios")) {
		return -1;
	}
	*data = &w->p.low;
	*size = sizeof(w->p.low);
	return 0;
}

static sint32 get_u32(void *context, const char *name, uint32 index, uint32 *value)
{
	World *w = world_of(context);
	if (!w->p.gate || strcmp(name, "enable-gpios") || index != 2U) {
		return -1;
	}
	*value = w->p.low;
	return 0;
}

static sint32 get_gpio(void *context, const char *name, uint32 index, AthrillDeviceGpioLine *line)
{
	World *w = world_of(context);
	if (!w->p.gate || strcmp(name, "enable-gpios") || index != 0U) {
		return -1;
	}
	line->value = 111;
	return 0;
}

static sint32 watch_gpio(void *context, AthrillDeviceGpioLine line, AthrillDeviceGpioEdge edge, void *pin)
{
	World *w = world_of(context);
	if (line.value != 111U) {
		return -1;
	}
	w->edge = edge;
	w->pin = pin;
	return 0;
}

static sint32 gpio_read(void *context, AthrillDeviceGpioLine line, std_bool *level)
{
	World *w = world_of(context);
	w->reads++;
	if (line.value != 111U) {
		return -1;
	}
	*level = w->links.gate != w->p.low;
	return 0;
}

static sint32 sample(void *context, uint32 channel, AthrillDevicePwmSample *out)
{
	World *w = world_of(context);
	w->samples++;
	if (channel != 2U || w->links.fail) {
		w->links.fail = FALSE;
		return -1;
	}
	if (w->links.pending) {
		w->links.pending = FALSE;
		if (w->change) {
			w->change(w->listener, channel, w->links.time, &w->links.wave);
		}
	}
	*out = w->links.wave;
	return 0;
}

static sint32 watch_changes(void *context, uint32 channel, AthrillDevicePwmChangeCallback change, void *listener)
{
	World *w = world_of(context);
	if (channel != 2U) {
		return -1;
	}
	w->change = change;
	w->listener = listener;
	return 0;
}

static sint32 get_pwm(void *context, const char *name, uint32 index, AthrillDevicePwmChannel *channel)
{
	World *w = world_of(context);
	if (strcmp(name, "pwms") || index != 0U) {
		return -1;
	}
	*channel = (AthrillDevicePwmChannel){&w->pwm, w, 2};
	return 0;
}

/* One fresh host per world. The stand-in has no audio device. */
int pwm_beeper_speaker_open(void)
{
	World *w = output_of(host);
	w->opens++;
	if (w->speaker) {
		return -1;
	}
	w->speaker = TRUE;
	w->voice = (BeeperVoice){0};
	return 0;
}

void pwm_beeper_speaker_set(uint32_t period, uint32_t high)
{
	World *w = output_of(host);
	w->commands++;
	w->command = (uint64)period << 32 | high;
	if (!w->opening) {
		part_output('p', period);
		part_output('h', high);
	}
}

void pwm_beeper_speaker_close(void)
{
	World *w = world_of(host);
	w->closes++;
	w->speaker = FALSE;
}

void pwm_beeper_fill(BeeperVoice *v, uint64_t tone, int16_t *samples, size_t count)
{
	uint32 p = tone >> 32, h = (uint32)tone;
	if (v->tone != tone) {
		uint32 old = v->tone >> 32;
		v->phase = old ? v->phase / old * p : 0;
		v->tone = tone;
		v->previous = v->level;
		v->ramp = 192;
	}
	int32_t low = p ? -(int32_t)((uint64)h * 8192U / p) : 0;
	for (size_t i = 0; i < count; i++) {
		int32_t value = low;
		if (p) {
			if (v->phase < (uint64)h * R) {
				value += 8192;
			}
			v->phase = (v->phase + 1000000000U) % ((uint64)p * R);
		}
		if (v->ramp) {
			int32_t left = --v->ramp;
			value = (v->previous * left + value * (192 - left)) / 192;
		}
		samples[i] = (int16_t)(v->level = value);
	}
}

static char directory[448];

static void start_model(World *w, std_bool restore)
{
	static const AthrillDeviceTargetOps target = {
		.abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = ATHRILL_DEVICE_ABI_MINOR, .struct_size = sizeof(target),
		.time_now = time_now, .time_frequency_hz = frequency, .restoring = restoring, .host_value = host_value
	};
	static const AthrillDeviceNodeOps node = {
		.struct_size = sizeof(node), .get_property = get_property, .get_u32 = get_u32
	};
	static const AthrillDeviceResourceOps resources = {
		.struct_size = sizeof(resources), .get_pwm = get_pwm, .get_gpio = get_gpio, .watch_gpio = watch_gpio,
		.gpio_read = gpio_read
	};
	w->node = (AthrillDeviceNode){ .path = "/beeper", .ops = &node, .context = w };
	w->pwm = (AthrillDevicePwmProviderOps){ .abi_major = ATHRILL_DEVICE_ABI_MAJOR, .abi_minor = 35,
		.struct_size = sizeof(w->pwm), .sample = sample, .watch_changes = w->p.watch ? watch_changes : NULL };
	w->restoring = restore;
	w->opening = FALSE;
	host = w;
	AthrillDeviceCreateArgs create = {&target, w, &w->node};
	AthrillDeviceConnectArgs connect = {&resources, w};
	if (model->create(&create, &w->beeper) || model->connect(w->beeper, &connect) || model->reset(w->beeper)) {
		part_fail("the model does not start");
	}
	w->restoring = FALSE;
	w->opening = restore;
	if (restore && (w->samples || w->reads || w->commands || w->opens)) {
		part_fail("restore sampled or started an output");
	}
}

static World *open_beeper(unsigned config, std_bool restore, std_bool files)
{
	World *w = calloc(1, sizeof(*w));
	if (!w) {
		part_fail("no memory");
	}
	w->p = parameters(config);
	w->files = files;
	if (files) {
		snprintf(w->csv, sizeof(w->csv), "%s/tone", directory);
		snprintf(w->wav, sizeof(w->wav), "%s/wave", directory);
	}
	start_model(w, restore);
	return w;
}

static void *open_world(unsigned config, std_bool restore) { return open_beeper(config, restore, FALSE); }
static void *instance(void *world) { return ((World *)world)->beeper; }

static void close_world(void *world)
{
	World *w = world;
	host = w;
	w->opening = FALSE;
	model->destroy(w->beeper);
	if (w->speaker) {
		part_fail("speaker left open");
	}
	free(w);
}

static void carry(void *from, void *to)
{
	World *old = from, *w = to;
	w->links = old->links;
	w->clock = old->clock;
	host = w;
}

static uint64 apply(void *world, const PartEvent *e, uint64 T)
{
	World *w = world;
	host = w;
	w->opening = FALSE;
	w->clock = T;
	switch (e->op) {
	case TICK: {
		AthrillDeviceTickResult result = {0};
		if (model->tick(w->beeper, T, &result) || result.contract != ATHRILL_DEVICE_TICK_DEADLINE ||
				!result.can_skip) {
			part_fail("tick contract");
		}
		return result.next_event_interval;
	}
	case RESET:
		return (uint64)(int64_t)model->reset(w->beeper);
	case PWM:
	case PENDING:
		w->links.wave = wave(e);
		w->links.pending = e->op == PENDING;
		w->links.time = T;
		if (!w->links.pending && w->change) {
			w->change(w->listener, 2, T, &w->links.wave);
		}
		break;
	case GATE:
		w->links.gate = e->a != 0;
		if (w->edge) {
			w->edge(w->pin, w->links.gate != w->p.low);
		}
		break;
	case FAIL:
		w->links.fail = TRUE;
		break;
	case LATE:
		w->links.wave = (AthrillDevicePwmSample){0};
		w->change(w->listener, 2, e->a, &w->links.wave);
		break;
	case FINISH:
		pwm_beeper_finish(w->beeper);
		break;
	case RENDER: {
		int16_t samples[192];
		pwm_beeper_fill(&w->voice, w->command, samples, e->a);
		return (uint64)(int64_t)samples[e->a - 1U];
	}
	case RESTORE:
		/* The ordinary runs already restore at every script step. */
		break;
	case SAVE: {
		PartX *saved = part_save(w);
		uint64 value = part_value(saved, e->a ? "warned" : "since");
		part_free(saved);
		return value;
	}
	}
	return 0;
}

/* F, line by line */

#define LINES(X) X(Z01) X(Z02) X(Z03) X(Z04) X(G01) X(G02) X(G03) X(G04) X(G05) \
	X(B01) X(B02) X(B03) X(B04) X(B05) X(B06) X(B07) X(W01) X(W02) X(W03) X(W04) X(W05) X(W06) X(W07) X(W08) \
	X(I01) X(I02) X(I03) X(I04) X(I05) X(S01) X(S02) X(S03) X(S04) X(S05) X(S06) X(E01) X(E02) X(E03) \
	X(L01) X(L02) X(L03) X(L04) X(L05)
PART_LINES(LINES);

typedef struct {
	std_bool enabled, running, warned;
	uint64 p, h, last, origin;
	/* P and the world */
	P device;
	Links links;
	uint64 start, count, D, command;
	int64_t A;
	std_bool files, closed;
	char text[1024];
	uint8 pcm[1024];
	BeeperVoice voice;
} F;

static uint64 gcd(uint64 a, uint64 b)
{
	while (b) {
		uint64 r = a % b;
		a = b;
		b = r;
	}
	return a;
}

/* Divide a*b by d, keeping the quotient and the remainder separately. */
static uint64 ratio(uint64 a, uint64 b, uint64 d)
{
	if (!a || b <= UINT64_MAX / a) {
		return a * b / d;
	}
	uint64 q = 0, r = 0;
	for (unsigned i = 64; i--;) {
		q *= 2;
		r *= 2;
		if ((b >> i) & 1U) {
			r += a;
		}
		q += r / d;
		r %= d;
	}
	return q;
}

static uint64 ns(const F *f, uint64 t) { return t * 1000000000U / f->device.H; }
static std_bool fast(const F *f) { return f->p && f->p <= (f->device.H - 1U) / 24000U; }
static std_bool audible(const F *f) { return f->p && !fast(f) && f->p <= f->device.H; }
static std_bool wav(const F *f) { return f->files && f->device.wav && !f->closed; }
static uint64 part(const F *f, uint64 t) { return (t - f->start) * R % f->device.H; }

static void I(F *f, uint64 *phase, uint64 length)
{
	L(I01);
	if (!audible(f)) {
		return;
	}
	uint64 P = f->p * R, Q = f->h * R, end = *phase + length;
	L(I02);
	uint64 u = *phase < Q ? (end < Q ? end : Q) - *phase : 0;
	if (end > P) {
		u += end - P < Q ? end - P : Q;
	}
	*phase = end % P;
	L(I03);
	uint64 g = gcd(f->h, f->p), a = f->h / g, d = f->p / g;
	uint64 M = INT64_MAX / f->device.H, factor = d / gcd(f->D, d);
	if (factor <= M / f->D) {
		L(I04);
		f->A *= (int64_t)factor;
		f->D *= factor;
		f->A += (int64_t)(u * f->D) - (int64_t)(length * (f->D / d) * a);
	} else {
		L(I05);
		uint64 magnitude = f->A < 0 ? (uint64)-f->A : (uint64)f->A;
		int64_t scaled = (int64_t)ratio(magnitude, M, f->D);
		f->A = f->A < 0 ? -scaled : scaled;
		f->D = M;
		f->A += (int64_t)(u * M) - (int64_t)ratio(a, length * M, d);
	}
}

static void W(F *f, uint64 t)
{
	L(W02);
	uint64 offset = part(f, f->last), phase = 0;
	uint64 whole = (t - f->start) * R / f->device.H;
	if (whole > CAP) {
		whole = CAP;
	}
	while (f->count < whole) {
		L(W03); I(f, &phase, f->device.H - offset);
		L(W04);
		uint64 magnitude = f->A < 0 ? (uint64)-f->A : (uint64)f->A;
		uint64 n = (ratio(magnitude, 32768, f->device.H * f->D) + 1U) / 2U;
		uint16 sample = (uint16)(f->A < 0 ? -n : n);
		if (f->count < PART_COUNT(f->pcm) / 2U) {
			f->pcm[2U * f->count] = (uint8)sample;
			f->pcm[2U * f->count + 1U] = (uint8)(sample >> 8);
		}
		L(W05);
		f->count++;
		f->A = 0;
		f->D = 1;
		offset = 0;
	}
	if (f->count == CAP) {
		L(W06); f->closed = TRUE;
		return;
	}
	if (part(f, t) > offset) {
		L(W07); I(f, &phase, part(f, t) - offset);
	}
	L(W08); f->last = t;
}

static void open_wav(F *f, uint64 T)
{
	L(W01);
	f->start = f->last = T;
	f->count = f->A = 0;
	f->D = 1;
	f->closed = FALSE;
}

static void line(F *f, uint64 t)
{
	size_t used = strlen(f->text);
	char *row = f->text + used;
	size_t room = sizeof(f->text) - used;
	if (f->p) {
		uint64 pitch = f->device.H * 1000U / f->p;
		snprintf(row, room, "%" PRIu64 ",%" PRIu64 ".%03" PRIu64 ",0.%06" PRIu64 ",1\n",
			ns(f, t), pitch / 1000U, pitch % 1000U, f->h * 1000000U / f->p);
	} else {
		snprintf(row, room, "%" PRIu64 ",0,0,0\n", ns(f, t));
	}
}

static void command(F *f)
{
	L(B07);
	uint64 p = audible(f) ? ns(f, f->p) : 0, h = audible(f) ? ns(f, f->h) : 0;
	f->command = p << 32 | h;
	part_output('p', p);
	part_output('h', h);
}

static void B(F *f, uint64 t)
{
	AthrillDevicePwmSample s = f->links.wave;
	L(B01);
	std_bool on = f->enabled && s.enabled && s.high_clocks && s.high_clocks < s.period_clocks;
	uint64 p = on ? s.period_clocks : 0, h = on ? s.high_clocks : 0;
	if (f->running && f->p == p && f->h == h) {
		L(B02);
		return;
	}
	if (f->running) {
		L(B03);
		if (t < f->last) {
			t = f->last;
		}
		if (wav(f)) {
			W(f, t);
		}
	}
	L(B04);
	f->running = TRUE;
	f->last = t;
	f->p = p;
	f->h = h;
	if (f->files && f->device.text) {
		L(B05); line(f, t);
	}
	if (fast(f) && !f->warned) {
		L(B06); f->warned = TRUE;
	}
	if (f->device.live) {
		command(f);
	}
}

static void header(F *f)
{
	strcpy(f->text, "time_ns,frequency_hz,duty,on\n");
}

static std_bool read_pwm(F *f)
{
	if (f->links.fail) {
		f->links.fail = FALSE;
		return FALSE;
	}
	if (f->links.pending) {
		f->links.pending = FALSE;
		if (f->device.watch && f->running) {
			L(G03); B(f, f->links.time);
		}
	}
	return TRUE;
}

static uint64 reset(F *f, uint64 T)
{
	L(Z01);
	f->running = FALSE;
	if (!read_pwm(f)) {
		return (uint64)-1;
	}
	L(Z02); f->enabled = !f->device.gate || f->links.gate;
	L(Z03);
	if (f->files && f->device.text) {
		header(f);
	}
	if (f->files && f->device.wav) {
		open_wav(f, T);
	}
	L(Z04);
	f->origin = T;
	B(f, T);
	return 0;
}

static void finish(F *f, uint64 T)
{
	if (f->running && wav(f) && T >= f->last) {
		L(E01); W(f, T);
		f->A = 0;
		f->D = 1;
	}
	L(E02);
	f->running = FALSE;
	if (f->device.live) {
		f->command = 0;
		part_output('p', 0);
		part_output('h', 0);
	}
}

static uint64 saved_clock(const F *f)
{
	L(L05);
	return wav(f) && f->last == f->start ? f->origin : f->last;
}

static void loaded(F *f, uint64 T)
{
	L(L01);
	L(L02);
	f->voice = (BeeperVoice){0};
	if (f->running && f->device.live) {
		command(f);
	}
	if (f->running && f->device.text) {
		L(L03);
		header(f);
		line(f, T);
	}
	if (f->running && f->device.wav) {
		L(L04);
		f->origin = saved_clock(f);
		open_wav(f, T);
	}
}

static uint64 render(F *f, unsigned count)
{
	BeeperVoice *v = &f->voice;
	uint64 p = f->command >> 32, h = (uint32)f->command;
	L(S01);
	if (v->tone != f->command) {
		uint64 old = v->tone >> 32;
		v->phase = old ? v->phase / old * p : 0;
		L(S02);
		v->previous = v->level;
		v->ramp = 192;
		v->tone = f->command;
	}
	while (count--) {
		L(S03);
		int32_t value = p ? (v->phase < h * R ? 8192 : 0) - (int32_t)(8192 * h / p) : 0;
		if (p) {
			L(S04); v->phase = (v->phase + 1000000000U) % (p * R);
		}
		if (v->ramp) {
			L(S05);
			int32_t left = --v->ramp;
			value = (v->previous * left + value * (192 - left)) / 192;
		}
		L(S06); v->level = value;
	}
	return (uint64)(int64_t)v->level;
}

static uint64 formula(void *context, const PartEvent *e, uint64 T, unsigned known)
{
	F *f = context;
	(void)known;
	switch (e->op) {
	case RESET:
		return reset(f, T);
	case TICK:
		L(G04);
		if (f->running && !f->device.watch) {
			if (read_pwm(f)) {
				B(f, T);
			} else {
				L(G05);
			}
		}
		return ATHRILL_DEVICE_NO_EVENT;
	case PWM:
	case PENDING:
		f->links.wave = wave(e);
		f->links.pending = e->op == PENDING;
		f->links.time = T;
		if (f->device.watch && !f->links.pending) {
			if (f->running) {
				L(G03); B(f, T);
			} else {
				L(G05);
			}
		}
		break;
	case GATE:
		f->links.gate = e->a != 0;
		if (f->device.gate && f->running) {
			L(G01);
			if (read_pwm(f)) {
				L(G02);
				f->enabled = f->links.gate;
				B(f, T);
				break;
			}
		}
		L(G05);
		break;
	case FAIL:
		f->links.fail = TRUE;
		break;
	case LATE:
		f->links.wave = (AthrillDevicePwmSample){0};
		L(G03); B(f, e->a);
		break;
	case FINISH:
		finish(f, T);
		break;
	case RESTORE:
		if (f->files) {
			loaded(f, T);
		}
		break;
	case RENDER:
		return render(f, (unsigned)e->a);
	case SAVE:
		return e->a ? (uint64)f->warned : saved_clock(f);
	}
	return 0;
}

static void start(void *context, unsigned config)
{
	F *f = context;
	*f = (F){ .device = parameters(config) };
	reset(f, 0);
}

static uint64 due(const void *context) { (void)context; return PART_NO_CLOCK; }

static void x(const void *context, PartX *to)
{
	const F *f = context;
	part_x(to, "enabled", f->enabled);
	part_x(to, "running", f->running);
	part_x(to, "warned", f->warned);
	part_x(to, "since", saved_clock(f));
	part_x(to, "period", f->p);
	part_x(to, "high", f->h);
}

#define UNCHECKED " accepted by the state function"

static void conditions(const PartX *saved, const void *context, uint64 T)
{
#define V(name) part_value(saved, name)
	const F *f = context;
	uint64 p = V("period"), h = V("high");
	PART_CHECK(V("enabled") <= 1 && V("running") <= 1 && V("warned") <= 1, "range");
	PART_CHECK((!p && !h) || (V("enabled") && h && h < p), "C01" UNCHECKED);
	PART_CHECK(V("enabled") == (uint64)f->enabled, "C02" UNCHECKED);
	PART_CHECK(!V("running") || !p || p > (f->device.H - 1U) / 24000U || V("warned"), "C03" UNCHECKED);
	PART_CHECK(p == f->p && h == f->h, "C03" UNCHECKED);
	PART_CHECK(V("since") <= T, "C04" UNCHECKED);
	PART_CHECK(!wav(f) || (f->last >= f->start && f->count == (f->last - f->start) * R / f->device.H), "C05");
#undef V
}

static PartEvent next_event(PartRandom *random, const F *f)
{
	static const uint32 periods[] = {0, 800, 1000, 2000, 2500, 3000, 24000, 48000, 96000, 3000000, 48000000, 96000000};
	unsigned kind = part_random(random, 32);
	if (kind < 8U) {
		return (PartEvent){TICK, 0, 0};
	}
	if (kind < 12U && f->device.gate) {
		return (PartEvent){GATE, !f->links.gate, 0};
	}
	if (kind == 12U) {
		return (PartEvent){FAIL, 0, 0};
	}
	if (kind == 13U) {
		return (PartEvent){FINISH, 0, 0};
	}
	if (kind < 17U) {
		return (PartEvent){RESET, 0, 0};
	}
	uint32 p = PART_PICK(random, periods);
	unsigned choice = part_random(random, 6);
	uint32 h = choice == 0 ? 0 : choice == 1 ? p : choice == 2 ? p / 2U : part_random(random, p + 1U);
	return (PartEvent){kind < 20U ? PENDING : PWM, p, h};
}

/* Keep a short set of random calls for the fresh file grids in more(). */
static PartStep recorded[32];
static size_t used;

static PartEvent event(PartRandom *random, const void *context)
{
	const F *f = context;
	PartEvent e = next_event(random, f);
	if (used < PART_COUNT(recorded) && !f->device.gate && f->device.watch) {
		recorded[used++] = (PartStep){part_random(random, 1000), e, PART_ANY, NULL};
	}
	return e;
}

/* F01 to F20. The file contents are checked in more(). */
#define STEP(wait, op, a, b, out) {wait, {op, a, b}, 0, out}
#define PWM_(wait, p, h, out) STEP(wait, PWM, p, h, out)
#define ON(wait, out) STEP(wait, GATE, 1, 0, out)
#define OFF_(wait, out) STEP(wait, GATE, 0, 0, out)
#define T_(wait, out) {wait, {TICK, 0, 0}, -1, out}
#define END(wait) STEP(wait, FINISH, 0, 0, SILENCE)
#define LOAD(wait) STEP(wait, RESTORE, 0, 0, NULL)
#define SILENCE "p0 h0"
#define TONE "p2000000 h125000"
#define START(p, h, out) PWM_(0, p, h, NULL), STEP(0, RESET, 0, 0, out)
#define F03 START(96000, 6000, TONE)
#define RENDER_(n, value) {0, {RENDER, n, 0}, value, ""}

static const PartStep f01[] = {STEP(0, RESET, 0, 0, SILENCE), STEP(48, RESET, 0, 0, SILENCE)};
static const PartStep f02[] = {START(48000, 12000, SILENCE), ON(48, "p1000000 h250000"), T_(48, ""),
	PWM_(48, 48000, 24000, "p1000000 h500000"), OFF_(48, SILENCE)};
static const PartStep f03[] = {F03, T_(0, ""), END(7000)};
static const PartStep f04[] = {ON(0, ""), PWM_(48, 48000000, 24000000, "p1000000000 h500000000"),
	PWM_(48, 2000, 1000, "p41666 h20833"), PWM_(48, 96000000, 48000000, SILENCE), PWM_(48, 1000, 500, SILENCE),
	{0, {SAVE, 1, 0}, 1, ""}, PWM_(48, 800, 400, SILENCE)};
static const PartStep f05[] = {START(48000, 12000, ""), ON(48, ""), T_(48, ""), PWM_(48, 48000, 24000, ""),
	T_(0, ""), OFF_(48, ""), STEP(0, FINISH, 0, 0, ""), ON(1, ""), T_(0, "")};
static const PartStep f06[] = {T_(250, ""), T_(1500, ""), END(1750)};
static const PartStep f07[] = {PWM_(500, 24000, 6000, ""), ON(500, "p500000 h125000")};
static const PartStep f08[] = {START(96000, 6000, SILENCE), ON(0, TONE), OFF_(250, SILENCE), T_(250, ""), END(500)};
static const PartStep f09[] = {LOAD(750), END(2000)};
static const PartStep f10[] = {PWM_(0, 2000, 0, ""), ON(0, ""), PWM_(0, 2000, 2000, ""), PWM_(0, 0, 0, ""),
	PWM_(0, 2000, 500, "p41666 h10416"), END(2000)};
static const PartStep f11[] = {START(96000, 6000, SILENCE), ON(0, TONE), LOAD(48000), OFF_(1000, SILENCE)};
static const PartStep f12[] = {START(96000, 6000, SILENCE), ON(0, TONE), STEP(90, PENDING, 3000, 1000, ""),
	OFF_(10, "p62500 h20833 p0 h0")};
static const PartStep same_time[] = {START(96000, 6000, SILENCE), ON(0, TONE), STEP(100, PENDING, 3000, 1000, ""),
	OFF_(0, "p62500 h20833 p0 h0")};
static const PartStep failed[] = {START(96000, 6000, SILENCE), ON(0, TONE), STEP(100, FAIL, 0, 0, ""), OFF_(0, ""),
	PWM_(1, 3000, 1000, "p62500 h20833")};
static const PartStep f13[] = {START(2500, 250, "p52083 h5208"), END(5000)};
static const PartStep f14[] = {START(999999999, 1, "p999999999 h1"), PWM_(1, 999999998, 1, "p999999998 h1"),
	PWM_(1, 0, 0, SILENCE)};
static const PartStep f16[] = {START(48000, 24000, "p1000000 h500000"), RENDER_(1, 21), RENDER_(23, 512),
	RENDER_(1, -533), RENDER_(167, -4096), PWM_(0, 0, 0, SILENCE), RENDER_(1, -4074), RENDER_(191, 0)};
static const PartStep f17[] = {START(3000000, 1, "p62500000 h20"), PWM_(1, 3000000, 2, ""), T_(0, "p62500000 h41"),
	LOAD(0), LOAD(0)};
static const PartStep f18[] = {F03, LOAD(48000), STEP(0, LATE, 47000, 0, SILENCE)};
static const PartStep f19[] = {START(48000, 24000, "p1000000 h500000"), RENDER_(12, 256),
	PWM_(0, 96000, 48000, "p2000000 h1000000"), RENDER_(1, 276)};
static const PartStep f20[] = {START(2500, 100, "p52083 h2083"), END(3000)};
static const PartStep clamp[] = {PWM_(0, 48000, 12000, ""), ON(48, "p1000000 h250000"), STEP(1, LATE, 0, 0, SILENCE),
	{0, {SAVE, 0, 0}, 48, ""}};
static const PartStep stopped[] = {STEP(1, FAIL, 0, 0, ""), {0, {RESET, 0, 0}, -1, ""}, T_(0, ""), PWM_(0, 2000, 500, ""),
	ON(0, ""), LOAD(0)};
static const PartStep no_poll[] = {STEP(0, FAIL, 0, 0, ""), T_(0, ""), T_(0, "")};
static const PartStep s03_grid[] = {START(96000, 6000, SILENCE), ON(0, TONE), OFF_(250, SILENCE),
	LOAD(250), END(1000)};
static const PartStep s06_grid[] = {ON(0, ""), PWM_(192, 1000, 500, SILENCE), LOAD(0), PWM_(48, 800, 400, SILENCE)};

static const PartScript scripts[] = {
	PART_SCRIPT("F01", 0, f01), PART_SCRIPT("F02", 0, f02), PART_SCRIPT("F03", PLAIN, f03),
	PART_SCRIPT("F04", 0, f04), PART_SCRIPT("F05", OFF | POLL, f05), PART_SCRIPT("F06", 0, f06),
	PART_SCRIPT("F07", 0, f07), PART_SCRIPT("F08", 0, f08), PART_SCRIPT("F09", 0, f09), PART_SCRIPT("F10", 0, f10),
	PART_SCRIPT("F11", 0, f11), PART_SCRIPT("F12", 0, f12), PART_SCRIPT("F12, same time", 0, same_time),
	PART_SCRIPT("F12, failure", 0, failed), PART_SCRIPT("F13", PLAIN, f13), PART_SCRIPT("F14", PLAIN | GHZ, f14),
	PART_SCRIPT("F17", PLAIN | POLL, f17), PART_SCRIPT("F18", PLAIN, f18), PART_SCRIPT("F18, text", PLAIN | TEXT, f18),
	PART_SCRIPT("F20", PLAIN, f20), PART_SCRIPT("C04", 0, clamp), PART_SCRIPT("Z01", 0, stopped),
	PART_SCRIPT("G05", POLL, no_poll)
};

/* S01 to S08 */
#define AT(name, condition) static std_bool name(const void *context, const PartEvent *last, uint64 T) \
	{ const F *f = context; (void)last; (void)T; return (condition); }
AT(s01, f->p == 48000 && f->h == 12000 && T == 48)
AT(s02, f->p == 96000 && f->h == 6000 && T == 48000)
AT(s03, !f->p && f->last == 250 && T == 500)
AT(s04_off, !f->enabled && f->links.wave.period_clocks == 24000 && T == 500)
AT(s04_on, f->enabled && !f->p && f->links.wave.period_clocks == 2000)
AT(s05, f->links.pending || (!f->device.watch && f->links.wave.high_clocks != f->h && f->enabled))
AT(s06, fast(f) && f->warned && T == 192)
AT(s07, last->op == GATE && !f->enabled && f->last == 100 && f->links.wave.period_clocks == 3000)
AT(s08, last->op == FINISH && !f->running)

static const PartMoment moments[] = {
	{"S01", s01}, {"S02", s02}, {"S03", s03}, {"S04, off", s04_off}, {"S04, on", s04_on},
	{"S05", s05}, {"S06", s06}, {"S07", s07}, {"S08", s08}
};

#define WHEN(name, condition) static std_bool name(const void *context) { const F *f = context; return (condition); }
WHEN(always, f != NULL)
WHEN(tone, f->p != 0)
WHEN(silent, !f->p)
WHEN(two, f->p == 2000 && f->h == 500)
WHEN(carrier, f->running && fast(f))
WHEN(failed_gate, f->enabled && !f->links.gate && f->device.gate && !f->p)
WHEN(changed, f->last != 0)
WHEN(text, f->device.text && !f->device.wav && f->running)

static const PartBad bad[] = {
	{"range", "enabled", 2, always}, {"range", "running", 2, always}, {"range", "warned", 2, always},
	{"C01" UNCHECKED, "enabled", 0, tone}, {"C01" UNCHECKED, "high", 1, silent},
	{"C01" UNCHECKED, "high", 0, two}, {"C01" UNCHECKED, "high", 2001, two},
	{"C02" UNCHECKED, "enabled", 0, failed_gate}, {"C03" UNCHECKED, "warned", 0, carrier},
	{"C03" UNCHECKED, "high", 2, two}, {"C04" UNCHECKED, "since", UINT64_MAX, changed},
	{"C04" UNCHECKED, "since", UINT64_MAX, text}
};

/* Fresh outputs belong to the new host. Check the bytes at every call, including the header
 * before finish. The usual runs have no files, so they can restore after every step. */
#define CHECK(condition) do { if (!(condition)) part_fail("%s", #condition); } while (0)

static void path(char *name, const char *base, unsigned number)
{
	if (number) {
		snprintf(name, 560, "%s.restore-%u", base, number);
	} else {
		snprintf(name, 560, "%s", base);
	}
}

static uint32 word(const uint8 *p)
{
	return p[0] | (uint32)p[1] << 8 | (uint32)p[2] << 16 | (uint32)p[3] << 24;
}

static void files(const World *w, const F *f, unsigned number)
{
	char name[560];
	uint8 bytes[1100];
	if (w->p.text) {
		path(name, w->csv, number);
		FILE *file = fopen(name, "rb");
		CHECK(file);
		size_t n = fread(bytes, 1, sizeof(bytes), file);
		CHECK(!fclose(file) && n == strlen(f->text) && !memcmp(bytes, f->text, n));
	}
	if (w->p.wav) {
		path(name, w->wav, number);
		FILE *file = fopen(name, "rb");
		CHECK(file);
		size_t n = fread(bytes, 1, sizeof(bytes), file);
		CHECK(!fclose(file) && n == 44 + 2 * f->count);
		CHECK(!memcmp(bytes, "RIFF", 4) && !memcmp(bytes + 8, "WAVEfmt ", 8) && !memcmp(bytes + 36, "data", 4));
		CHECK(word(bytes + 4) == 36 + 2 * f->count && word(bytes + 16) == 16 && word(bytes + 20) == 0x10001);
		CHECK(word(bytes + 24) == 48000 && word(bytes + 28) == 96000 && word(bytes + 32) == 0x100002);
		CHECK(word(bytes + 40) == 2 * f->count && !memcmp(bytes + 44, f->pcm, n - 44));
	}
}

static void remove_files(const World *w, unsigned number)
{
	char name[560];
	for (unsigned i = 0; i <= number; i++) {
		path(name, w->csv, i);
		if (w->p.text) {
			CHECK(!remove(name));
		}
		path(name, w->wav, i);
		if (w->p.wav) {
			CHECK(!remove(name));
		}
	}
}

static void restore_output(World **world, unsigned config, F *f, uint64 T)
{
	World *old = *world;
	PartX *saved = part_save(old);
	World *w = open_beeper(config, TRUE, TRUE);
	carry(old, w);
	w->clock = T;
	unsigned calls = w->calls;
	part_load(w, saved);
	w->opening = FALSE;
	CHECK(!w->samples && !w->reads && w->opens == (unsigned)f->device.live);
	CHECK(w->commands == (unsigned)(f->running && f->device.live));
	CHECK(w->calls - calls == w->opens + w->commands +
		(f->running && f->device.text ? 2U + f->device.wav : 0U));
	PartX *again = part_save(w);
	static const char *const names[] = {"enabled", "running", "warned", "since", "period", "high"};
	for (size_t i = 0; i < PART_COUNT(names); i++) {
		CHECK(part_value(again, names[i]) == part_value(saved, names[i]));
	}
	part_free(again);
	part_free(saved);
	close_world(old);
	*world = w;
}

static void pcm(const F *f, const int *expected, size_t count)
{
	CHECK(f->count == count);
	for (size_t i = 0; i < count; i++) {
		CHECK((uint16)expected[i] == (uint16)(f->pcm[2 * i] | f->pcm[2 * i + 1] << 8));
	}
}

#define PCM(f, ...) pcm(f, (const int[]){__VA_ARGS__}, PART_COUNT(((const int[]){__VA_ARGS__})))
#define HEADER "time_ns,frequency_hz,duty,on\n"
#define QUIET HEADER "0,0,0,0\n"
#define HELD "0,500.000,0.062500,1\n"

static void expected(const PartStep *steps, size_t i, const F *f)
{
	if (steps == f01) {
		CHECK(!strcmp(f->text, i ? HEADER "1000,0,0,0\n" : QUIET) && !f->count);
	} else if (steps == f02 && i == 5) {
		CHECK(!strcmp(f->text, QUIET "1000,1000.000,0.250000,1\n3000,1000.000,0.500000,1\n4000,0,0,0\n"));
	} else if (steps == f03 && i == 3) {
		CHECK(!strcmp(f->text, HEADER HELD));
		PCM(f, 15360, 15360, 15360, 15360, 15360, 15360, -1024);
	} else if (steps == f04 && i == 6) {
		CHECK(!strcmp(f->text, QUIET "1000,1.000,0.500000,1\n2000,24000.000,0.500000,1\n"
			"3000,0.500,0.500000,1\n4000,48000.000,0.500000,1\n5000,60000.000,0.500000,1\n"));
	} else if (steps == f06) {
		if (i < 2) {
			CHECK(!f->count);
		} else {
			PCM(f, 0, 0, 0);
		}
	} else if (steps == f07) {
		CHECK(!strcmp(f->text, i ? QUIET "20833,2000.000,0.250000,1\n" : QUIET));
		if (i) {
			PCM(f, 0);
		}
	} else if (steps == f08 && i == 3) {
		CHECK(f->A == 180000000 && f->D == 16);
	} else if (steps == f08 && i == 5) {
		PCM(f, 3840);
	} else if (steps == s03_grid && i == 5) {
		PCM(f, 0);
	} else if (steps == s06_grid && i == 3) {
		CHECK(f->warned && !strcmp(f->text, HEADER "4000,48000.000,0.500000,1\n5000,60000.000,0.500000,1\n"));
	} else if (steps == f09) {
		CHECK(!strcmp(f->text, HEADER "15625,0,0,0\n") && f->start == 750);
		if (i) {
			PCM(f, 0, 0);
		}
	} else if (steps == f10 && i == 5) {
		PCM(f, 4096, -4096);
	} else if (steps == f11 && i == 3) {
		CHECK(saved_clock(f) == 0 && f->start == 48000);
	} else if (steps == f11 && i == 4) {
		PCM(f, 15360);
	} else if (steps == f12 && i == 4) {
		CHECK(!strcmp(f->text, QUIET HELD "1875,16000.000,0.333333,1\n2083,0,0,0\n"));
	} else if (steps == same_time && i == 4) {
		CHECK(!strcmp(f->text, QUIET HELD "2083,16000.000,0.333333,1\n2083,0,0,0\n"));
	} else if (steps == f13 && i == 2) {
		PCM(f, 2458, -1638, 2458, -1638, -1638);
	} else if (steps == f14 && i == 2) {
		CHECK(f->A == 47999999904000 && f->D == 999999999);
	} else if (steps == f14 && i == 3) {
		CHECK(f->A == 885443714570557 && f->D == 9223372036);
	} else if (steps == f17 && i == 3) {
		CHECK(!strcmp(f->text, HEADER "0,16.000,0.000000,1\n20,16.000,0.000000,1\n"));
	} else if (steps == f18 && i == 3) {
		CHECK(!f->count && !strcmp(f->text, f->device.wav ?
			HEADER "1000000,500.000,0.062500,1\n1000000,0,0,0\n" :
			HEADER "1000000,500.000,0.062500,1\n979166,0,0,0\n"));
	} else if (steps == f19 && i == 4) {
		CHECK(f->voice.phase == 25000000000 && f->voice.previous == 256);
	} else if (steps == f20 && i == 2) {
		PCM(f, 983, -655, 983);
	}
}

static void check_outputs(const PartScript *script)
{
	F f = { .device = parameters(script->config), .files = TRUE };
	reset(&f, 0);
	World *w = open_beeper(script->config, FALSE, TRUE);
	uint64 T = 0;
	unsigned number = 0;
	for (size_t i = 0; i < script->count; i++) {
		const PartStep *s = &script->steps[i];
		T += s->wait;
		if (s->event.op == RESTORE) {
			restore_output(&w, script->config, &f, T);
			number += f.running && f.device.text;
		}
		uint64 result = formula(&f, &s->event, T, 0);
		if (result != apply(w, &s->event, T) || (s->result != PART_ANY && result != (uint64)s->result) ||
				f.command != w->command) {
			part_fail("%s step %zu", script->name, i);
		}
		CHECK(f.voice.phase == w->voice.phase && f.voice.level == w->voice.level);
		if (f.running || s->event.op != RESTORE) {
			files(w, &f, number);
		}
		expected(script->steps, i, &f);
	}
	L(E03);
	finish(&f, T);
	World files_of = *w;
	close_world(w);	/* Windows removes no open file */
	remove_files(&files_of, number);
}

static void cleanup(void)
{
	if (!directory[0]) {
		return;
	}
	char name[560], base[512];
	for (unsigned i = 0; i < 2; i++) {
		snprintf(base, sizeof(base), "%s/%s", directory, i ? "wave" : "tone");
		for (unsigned n = 0; n <= 2; n++) {
			path(name, base, n);
			remove(name);
		}
	}
	rmdir(directory);
}

static void more(void)
{
	CHECK(snprintf(directory, sizeof(directory), TEST_DIR "/athrill-beeper-%d", (int)getpid()) < (int)sizeof(directory));
	CHECK(!make_dir(directory));
	CHECK(!atexit(cleanup));
	for (size_t i = 0; i < PART_COUNT(scripts); i++) {
		check_outputs(&scripts[i]);
	}
	check_outputs(&(PartScript)PART_SCRIPT("F16", PLAIN, f16));
	check_outputs(&(PartScript)PART_SCRIPT("F19", PLAIN, f19));
	check_outputs(&(PartScript)PART_SCRIPT("S03", 0, s03_grid));
	check_outputs(&(PartScript)PART_SCRIPT("S06", 0, s06_grid));
	check_outputs(&(PartScript){"random files", PLAIN, recorded, used, FALSE});
	CHECK(!rmdir(directory));
	directory[0] = 0;

	/* F15. The count is private to the output, so only F can be put at this boundary. */
	F f = { .device = parameters(0), .files = TRUE, .running = TRUE, .D = 1,
		.count = CAP - 1, .last = 2147483624000ULL };
	finish(&f, 2147483625000ULL);
	CHECK(f.closed && 2 * f.count == 4294967250U);
}

int main(int argc, char **argv)
{
	static const uint32 waits[] = {0, 1, 48, 100, 250, 500, 1000};
	static const PartCheck check = {
		.name = "pwm-beeper", .configs = 16, .open = open_world, .close = close_world, .instance = instance,
		.model = apply, .carry = carry, .formula_size = sizeof(F), .start = start, .formula = formula, .x = x,
		.due = due, .conditions = conditions, .lines = line_names, .line_count = LINE_COUNT, .event = event,
		.tick = {TICK, 0, 0}, .waits = waits, .wait_count = PART_COUNT(waits), .scripts = scripts,
		.script_count = PART_COUNT(scripts), .moments = moments, .moment_count = PART_COUNT(moments),
		.bad = bad, .bad_count = PART_COUNT(bad), .more = more, .runs = 32, .steps = 120
	};
	PartCheck with_state = check;
	with_state.state = model->state;
	return part_check_main(&with_state, argc, argv);
}
