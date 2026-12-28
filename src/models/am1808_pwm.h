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

#endif
