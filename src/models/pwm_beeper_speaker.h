/* SPDX-License-Identifier: MIT */
#ifndef PWM_BEEPER_SPEAKER_H
#define PWM_BEEPER_SPEAKER_H

#include <stddef.h>
#include <stdint.h>

#define BEEPER_RATE 48000U

typedef struct {
	uint64_t tone;
	uint64_t phase;
	int32_t previous;
	int32_t level;
	unsigned ramp;
} BeeperVoice;

void pwm_beeper_fill(BeeperVoice *voice, uint64_t tone, int16_t *samples, size_t count);
int pwm_beeper_speaker_open(void);
void pwm_beeper_speaker_set(uint32_t period_ns, uint32_t high_ns);
void pwm_beeper_speaker_close(void);

#endif
