/* SPDX-License-Identifier: MIT */
#ifndef AM1808_PWM_H
#define AM1808_PWM_H

#include "am1808.h"

enum { PWM_KEEP, PWM_LOW, PWM_HIGH, PWM_TOGGLE };
enum { PWM_A = 1, PWM_B = 2, PWM_BOTH = 3 };

typedef struct {
	uint64 phase;
	uint8 action[2];
} PwmEdge;

typedef struct {
	uint64 start, first, step, period, phase;
	PwmEdge edges[6];
	unsigned count;
	std_bool level[2], selected[2], running, inverted;
} PwmWave;

/* high_time retains the current span and the last 4096 non-empty spans.
 * The oldest retained start is inclusive, even after the ring wraps. */
#define AM1808_PWM_HISTORY 4096U
typedef struct Am1808Pwm Am1808Pwm;

typedef struct {
	void (*plan)(Am1808Pwm *p);
	void (*advance)(Am1808Pwm *p, uint64 ticks);
	unsigned (*transfer)(Am1808Pwm *p);
} PwmFunctions;

struct Am1808Pwm {
	Am1808Device device;
	const PwmFunctions *functions;
	AthrillDeviceIrqLine irq;
	unsigned channels;
	uint32 mux[2][3];
	std_bool gate, selected[2], level[2], running;
	uint64 clock, next, step, due, ticks, reset_time;
	std_bool before[2];
	PwmWave wave;
	PwmWave history[AM1808_PWM_HISTORY];
	unsigned history_next, history_count;
	AthrillDevicePwmChangeCallback callback[2];
	void *listener[2];
};

extern const AthrillDevicePwmProviderOps am1808_pwm_ops;
sint32 am1808_pwm_init(Am1808Pwm *p, const AthrillDeviceCreateArgs *args,
	unsigned channels, const PwmFunctions *functions);
sint32 am1808_pwm_connect(void *instance, const AthrillDeviceConnectArgs *args);
void am1808_pwm_reset(Am1808Pwm *p);
void am1808_pwm_destroy(void *instance);
sint32 am1808_pwm_tick(void *instance, uint64 now, AthrillDeviceTickResult *result);
void am1808_pwm_update(Am1808Pwm *p, uint64 now);
void am1808_pwm_commit(Am1808Pwm *p, uint64 now, unsigned changed);
void am1808_pwm_start(Am1808Pwm *p, std_bool running, uint64 step);
void am1808_pwm_edge(Am1808Pwm *p, uint64 phase, unsigned channel, unsigned action);
uint64 am1808_pwm_distance(const Am1808Pwm *p, uint64 phase);
void am1808_pwm_deadline(Am1808Pwm *p, uint64 distance);
void am1808_pwm_pulse(Am1808Pwm *p);
void am1808_pwm_syscfg(Am1808Pwm *p, const uint32 *registers);
int am1808_syscfg_attach(void *syscfg, Am1808Pwm *p);

static inline uint64 am1808_pwm_now(const Am1808Pwm *p)
{
	return p->device.target_ops->time_now(p->device.target);
}

static inline std_bool am1808_pwm_action(std_bool level, unsigned action)
{
	if (action == PWM_TOGGLE) {
		return !level;
	}
	return action == PWM_KEEP ? level : action == PWM_HIGH;
}

/* A span keeps its own timing and pin state, even after the registers change. */
static inline uint64 pwm_wave_state(PwmWave *w, const AthrillStateIo *io, std_bool *running)
{
	uint64 start = ATHRILL_STATE_U64(io, w, start);
	ATHRILL_STATE_U64(io, w, first);
	uint64 step = ATHRILL_STATE_U64(io, w, step);
	uint64 period = ATHRILL_STATE_U64(io, w, period);
	ATHRILL_STATE_U64(io, w, phase);
	unsigned count = ATHRILL_STATE_U32(io, w, count, sizeof(w->edges) / sizeof(w->edges[0]));
	for (unsigned i = 0; i < count; i++) {
		ATHRILL_STATE_U64(io, w, edges[i].phase);
		for (unsigned j = 0; j < 2; j++) {
			ATHRILL_STATE_U8(io, w, edges[i].action[j], PWM_TOGGLE);
		}
	}
	for (unsigned i = 0; i < 2; i++) {
		ATHRILL_STATE_BOOL(io, w, level[i]);
		ATHRILL_STATE_BOOL(io, w, selected[i]);
	}
	*running = ATHRILL_STATE_BOOL(io, w, running);
	ATHRILL_STATE_BOOL(io, w, inverted);
	if (*running && (!step || !period || period > UINT64_MAX / step)) {
		io->refuse(io->context, "invalid PWM span");
	}
	return start;
}

static inline void am1808_pwm_state(Am1808Pwm *p, const AthrillStateIo *io)
{
	ATHRILL_STATE_BOOL(io, p, gate);
	for (unsigned i = 0; i < 2; i++) {
		ATHRILL_STATE_BOOL(io, p, selected[i]);
		ATHRILL_STATE_BOOL(io, p, level[i]);
		ATHRILL_STATE_BOOL(io, p, before[i]);
	}
	std_bool running = ATHRILL_STATE_BOOL(io, p, running);
	uint64 next = ATHRILL_STATE_U64(io, p, next);
	uint64 step = ATHRILL_STATE_U64(io, p, step);
	uint64 due = ATHRILL_STATE_U64(io, p, due);
	ATHRILL_STATE_U64(io, p, ticks);
	uint64 reset = ATHRILL_STATE_U64(io, p, reset_time);
	std_bool active;
	uint64 start = pwm_wave_state(&p->wave, io, &active);
	if (running != active || (active && !step) ||
	    (due != UINT64_MAX && (!active || due < next))) {
		io->refuse(io->context, "invalid PWM deadline");
	}

	/* Only the order is visible. On restore the oldest span goes in slot zero. */
	unsigned count = ATHRILL_STATE_U32(io, p, history_count, AM1808_PWM_HISTORY);
	unsigned oldest = 0;
	if (io->mode == ATHRILL_STATE_ASK || io->mode == ATHRILL_STATE_SAVE) {
		oldest = (p->history_next + AM1808_PWM_HISTORY - count) % AM1808_PWM_HISTORY;
	} else if (io->mode == ATHRILL_STATE_LOAD) {
		p->history_next = count % AM1808_PWM_HISTORY;
	}
	uint64 previous = reset;
	for (unsigned i = 0; i < count; i++) {
		unsigned index = (oldest + i) % AM1808_PWM_HISTORY;
		uint64 time = pwm_wave_state(&p->history[index], io, &active);
		if (time < previous || (i && time == previous)) {
			io->refuse(io->context, "invalid PWM history order");
		}
		previous = time;
	}
	/* high_time walks backwards until it finds a span covering the request. */
	if (start < previous || (count && start == previous) || (!count && start != reset)) {
		io->refuse(io->context, "invalid PWM history start");
	}
}

#endif
