/* Shared AM1808 PWM time base and pin outputs. SPDX-License-Identifier: MIT */
#include "am1808_pwm.h"

#include <stdlib.h>
#include <string.h>

void am1808_pwm_destroy(void *instance)
{
	free(instance);
}

sint32 am1808_pwm_init(Am1808Pwm *p, const AthrillDeviceCreateArgs *args,
	unsigned channels, const PwmFunctions *functions)
{
	if (am1808_init(&p->device, args, 0x1000) != 0) {
		return -1;
	}
	p->channels = channels;
	p->functions = functions;
	const AthrillDeviceNode *node = args->node;
	const void *data;
	uint32 size;
	if (!node->ops->get_property ||
	    node->ops->get_property(node->context, "athrill,pinmux", &data, &size) != 0 ||
	    size != channels * 12) {
		return -1;
	}
	for (unsigned i = 0; i < channels; i++) {
		for (unsigned j = 0; j < 3; j++) {
			if (node->ops->get_u32(node->context, "athrill,pinmux", 3 * i + j, &p->mux[i][j]) != 0) {
				return -1;
			}
		}
		if (p->mux[i][0] >= 20 || p->mux[i][1] >= 8 || p->mux[i][2] == 0 || p->mux[i][2] > 15) {
			return -1;
		}
	}
	return 0;
}

sint32 am1808_pwm_connect(void *instance, const AthrillDeviceConnectArgs *args)
{
	Am1808Pwm *p = instance;
	am1808_connect(&p->device, args);
	uint64 hz = am1808_frequency(&p->device);
	uint64 rate = p->device.target_ops->time_frequency_hz(p->device.target);
	if (!hz || !rate || rate % hz || rate / hz > UINT32_MAX) {
		return -1;
	}
	p->clock = rate / hz;
	return args->resources->get_interrupt(args->context, NULL, 0, &p->irq);
}

int am1808_pwm_bind(void *instance, void *syscfg)
{
	return syscfg ? am1808_syscfg_attach(syscfg, instance) : -1;
}

void am1808_pwm_reset(Am1808Pwm *p)
{
	p->history_next = 0;
	p->history_count = 0;
	p->reset_time = am1808_pwm_now(p);
	p->wave = (PwmWave){ .start = p->reset_time };
	p->ticks = 0;
	p->step = p->clock;
	p->next = p->reset_time;
	p->running = FALSE;
	p->due = UINT64_MAX;
	memset(p->level, 0, sizeof(p->level));
	p->device.target_ops->irq_set(p->device.target, p->irq, FALSE);
	am1808_pwm_commit(p, p->reset_time, 0);
}

void am1808_pwm_pulse(Am1808Pwm *p)
{
	p->device.target_ops->irq_set(p->device.target, p->irq, TRUE);
	p->device.target_ops->irq_set(p->device.target, p->irq, FALSE);
}

/* Edges are ordered from the first tick in this span. A later action
 * at the same phase replaces an earlier one of lower priority. */
uint64 am1808_pwm_distance(const Am1808Pwm *p, uint64 phase)
{
	const PwmWave *w = &p->wave;
	return (phase + w->period - w->phase) % w->period;
}

void am1808_pwm_edge(Am1808Pwm *p, uint64 phase, unsigned channel, unsigned action)
{
	if (!action) {
		return;
	}
	PwmWave *w = &p->wave;
	uint64 distance = am1808_pwm_distance(p, phase);
	unsigned i = 0;
	while (i < w->count && w->edges[i].phase < distance) {
		i++;
	}
	if (i == w->count || w->edges[i].phase != distance) {
		memmove(&w->edges[i + 1], &w->edges[i], (w->count - i) * sizeof(PwmEdge));
		w->edges[i] = (PwmEdge){ .phase = distance };
		w->count++;
	}
	w->edges[i].action[channel] = action;
}

void am1808_pwm_deadline(Am1808Pwm *p, uint64 distance)
{
	if (distance <= (UINT64_MAX - p->next) / p->step) {
		uint64 due = p->next + distance * p->step;
		if (due < p->due) {
			p->due = due;
		}
	}
}

/* One traversal is a Boolean map of the initial level. It either
 * preserves, inverts or fixes that level, so two traversals suffice. */
static uint64 traverse(const PwmWave *w, unsigned channel, uint64 clocks, std_bool *level)
{
	uint64 high = 0;
	uint64 previous = 0;
	for (unsigned i = 0; i < w->count; i++) {
		uint64 edge = w->edges[i].phase * w->step;
		if (edge >= clocks) {
			break;
		}
		if (*level) {
			high += edge - previous;
		}
		*level = am1808_pwm_action(*level, w->edges[i].action[channel]);
		previous = edge;
	}
	return high + (*level ? clocks - previous : 0);
}

static uint64 integral(const PwmWave *w, unsigned channel, uint64 end, std_bool *level)
{
	*level = w->level[channel];
	uint64 clocks = end - w->start;
	if (!w->running || end <= w->first) {
		return *level ? clocks : 0;
	}
	uint64 high = *level ? w->first - w->start : 0;
	clocks = end - w->first;
	uint64 period = w->period * w->step;
	if (clocks >= period) {
		std_bool initial = *level;
		uint64 first = traverse(w, channel, period, level);
		clocks -= period;
		high += first;
		if (clocks >= period) {
			std_bool after = *level;
			uint64 second = traverse(w, channel, period, level);
			uint64 cycles = clocks / period;
			if (*level != after) {
				high += (cycles / 2) * (first + second) + (cycles & 1) * second;
				*level = cycles & 1 ? initial : after;
			} else {
				high += cycles * second;
			}
			clocks %= period;
		}
	}
	return high + traverse(w, channel, clocks, level);
}

static void sample_wave(const PwmWave *w, unsigned channel, AthrillDevicePwmSample *sample)
{
	*sample = (AthrillDevicePwmSample){ 0 };
	if (!w->selected[channel] || !w->running) {
		return;
	}
	std_bool level = w->level[channel];
	uint64 period = w->period * w->step;
	traverse(w, channel, period, &level);
	std_bool initial = level;
	uint64 high = traverse(w, channel, period, &level);
	if (level != initial) {
		high += traverse(w, channel, period, &level);
		period *= 2;
	}
	*sample = (AthrillDevicePwmSample){ TRUE, period, w->inverted ? period - high : high };
}

static void advance(Am1808Pwm *p, uint64 now)
{
	const PwmWave *w = &p->wave;
	if (!w->running || now < p->next) {
		return;
	}
	uint64 ticks = (now - p->next) / p->step + 1;
	for (unsigned i = 0; i < p->channels; i++) {
		if (now == p->due) {
			integral(w, i, now, &p->before[i]);
		}
		integral(w, i, now + 1, &p->level[i]);
	}
	p->functions->advance(p, ticks);
	p->ticks += ticks;
	p->next += ticks * p->step;
}

void am1808_pwm_update(Am1808Pwm *p, uint64 now)
{
	while (p->due != UINT64_MAX && p->due <= now) {
		uint64 time = p->due;
		advance(p, time);
		unsigned changed = p->functions->transfer(p);
		am1808_pwm_commit(p, time, changed);
	}
	advance(p, now);
}

void am1808_pwm_start(Am1808Pwm *p, std_bool running, uint64 step)
{
	if (running && (!p->running || p->step != step)) {
		p->next = p->wave.start + step;
	}
	p->step = step;
	p->running = running;
}

void am1808_pwm_commit(Am1808Pwm *p, uint64 now, unsigned changed)
{
	PwmWave old = p->wave;
	p->wave = (PwmWave){ .start = now };
	memcpy(p->wave.selected, p->selected, sizeof(p->selected));
	p->due = UINT64_MAX;
	p->ticks = 0;
	p->functions->plan(p);
	PwmWave *w = &p->wave;
	w->first = p->next;
	w->running = p->running;
	w->step = p->step;
	memcpy(w->level, p->level, sizeof(w->level));
	if (now > old.start) {
		p->history[p->history_next] = old;
		p->history_next = (p->history_next + 1) % AM1808_PWM_HISTORY;
		if (p->history_count < AM1808_PWM_HISTORY) {
			p->history_count++;
		}
	}
	for (unsigned i = 0; i < p->channels; i++) {
		if (p->callback[i] && (old.selected[i] != w->selected[i] ||
		    (w->selected[i] && (old.running != w->running || (w->running && (changed & (1U << i))))))) {
			AthrillDevicePwmSample sample;
			sample_wave(w, i, &sample);
			p->callback[i](p->listener[i], i + 1, now, &sample);
		}
	}
	am1808_reschedule(&p->device);
}

void am1808_pwm_syscfg(Am1808Pwm *p, const uint32 *registers)
{
	std_bool gate = p->channels == 1 || (registers[0x180 / 4] & 0x1000) != 0;
	std_bool selected[2] = { FALSE, FALSE };
	for (unsigned i = 0; i < p->channels; i++) {
		const uint32 *mux = p->mux[i];
		uint32 word = registers[0x120 / 4 + mux[0]];
		selected[i] = ((word >> (4 * mux[1])) & 15) == mux[2];
	}
	if (gate == p->gate && !memcmp(selected, p->selected, sizeof(selected))) {
		return;
	}
	if (!p->step) {
		p->gate = gate;
		memcpy(p->selected, selected, sizeof(selected));
		return;
	}
	uint64 now = am1808_pwm_now(p);
	am1808_pwm_update(p, now);
	p->gate = gate;
	memcpy(p->selected, selected, sizeof(selected));
	am1808_pwm_commit(p, now, 0);
}

sint32 am1808_pwm_tick(void *instance, uint64 now, AthrillDeviceTickResult *result)
{
	Am1808Pwm *p = instance;
	if (p->due <= now && p->due != UINT64_MAX) {
		am1808_pwm_update(p, now);
	}
	result->contract = ATHRILL_DEVICE_TICK_DEADLINE;
	result->next_event_interval = p->due == UINT64_MAX ? UINT64_MAX : p->due - now;
	return 0;
}

static sint32 sample(void *instance, uint32 channel, AthrillDevicePwmSample *out)
{
	Am1808Pwm *p = instance;
	if (!out || !channel || channel > p->channels) {
		return -1;
	}
	am1808_pwm_update(p, am1808_pwm_now(p));
	sample_wave(&p->wave, channel - 1, out);
	return 0;
}

static sint32 high_time_at_boundary(void *instance, uint32 channel, uint64 from, uint64 to, uint64 *high)
{
	Am1808Pwm *p = instance;
	if (!high || !channel || channel > p->channels || from < p->reset_time || to < from || p->due < to) {
		return -1;
	}
	unsigned oldest = (p->history_next + AM1808_PWM_HISTORY - p->history_count) % AM1808_PWM_HISTORY;
	if (p->history_count && from < p->history[oldest].start) {
		return -1;
	}
	*high = 0;
	const PwmWave *wave = &p->wave;
	unsigned index = p->history_next;
	while (to > from) {
		while (wave->start >= to) {
			index = (index + AM1808_PWM_HISTORY - 1) % AM1808_PWM_HISTORY;
			wave = &p->history[index];
		}
		uint64 begin = from > wave->start ? from : wave->start;
		if (wave->selected[channel - 1]) {
			std_bool level;
			uint64 part = integral(wave, channel - 1, to, &level) -
				integral(wave, channel - 1, begin, &level);
			*high += wave->inverted ? to - begin - part : part;
		}
		to = begin;
	}
	return 0;
}

static sint32 high_time(void *instance, uint32 channel, uint64 from, uint64 to, uint64 *high)
{
	Am1808Pwm *p = instance;
	uint64 now = am1808_pwm_now(p);
	if (to > now) {
		return -1;
	}
	am1808_pwm_update(p, now);
	return high_time_at_boundary(p, channel, from, to, high);
}

static sint32 watch_changes(void *instance, uint32 channel,
	AthrillDevicePwmChangeCallback callback, void *listener)
{
	Am1808Pwm *p = instance;
	if (!channel || channel > p->channels) {
		return -1;
	}
	am1808_pwm_update(p, am1808_pwm_now(p));
	p->callback[channel - 1] = callback;
	p->listener[channel - 1] = listener;
	return 0;
}

const AthrillDevicePwmProviderOps am1808_pwm_ops = {
	.abi_major = ATHRILL_DEVICE_ABI_MAJOR,
	.abi_minor = ATHRILL_DEVICE_ABI_MINOR,
	.struct_size = sizeof(AthrillDevicePwmProviderOps),
	.sample = sample,
	.high_time = high_time,
	.watch_changes = watch_changes,
	.high_time_at_boundary = high_time_at_boundary
};
