/* SPDX-License-Identifier: MIT */
#include "pwm_beeper_speaker.h"

#include <stdio.h>

#define RAMP (BEEPER_RATE / 250)
#define LEVEL 8192

/* Phase is in 1/48000 ns. Keep the phase across pitch changes and
 * interpolate from the last output for 4 ms, including into silence. */
void pwm_beeper_fill(BeeperVoice *voice, uint64_t tone, int16_t *samples, size_t count)
{
	uint32_t period = tone >> 32;
	uint32_t high = (uint32_t)tone;
	if (tone != voice->tone) {
		uint32_t old = voice->tone >> 32;
		voice->phase = old ? voice->phase / old * period : 0;
		voice->tone = tone;
		voice->previous = voice->level;
		voice->ramp = RAMP;
	}
	int32_t low = period ? -(int32_t)((uint64_t)high * LEVEL / period) : 0;
	for (size_t i = 0; i < count; i++) {
		int32_t value = low;
		if (period) {
			if (voice->phase < (uint64_t)high * BEEPER_RATE) {
				value += LEVEL;
			}
			voice->phase += 1000000000U;
			voice->phase %= (uint64_t)period * BEEPER_RATE;
		}
		if (voice->ramp) {
			voice->ramp--;
			int32_t left = voice->ramp;
			value = (voice->previous * left + value * ((int32_t)RAMP - left)) / (int32_t)RAMP;
		}
		voice->level = value;
		samples[i] = (int16_t)value;
	}
}

#ifdef __APPLE__
#include <AudioToolbox/AudioToolbox.h>
#include <stdatomic.h>

_Static_assert(ATOMIC_LLONG_LOCK_FREE == 2, "The speaker needs a lock-free tone");
static _Atomic uint64_t current;
static AudioUnit unit;
static BeeperVoice voice;

static OSStatus render(void *context, AudioUnitRenderActionFlags *flags,
	const AudioTimeStamp *time, UInt32 bus, UInt32 frames, AudioBufferList *buffers)
{
	(void)context;
	(void)flags;
	(void)time;
	(void)bus;
	uint64_t tone = atomic_load_explicit(&current, memory_order_relaxed);
	pwm_beeper_fill(&voice, tone, buffers->mBuffers[0].mData, frames);
	return noErr;
}

int pwm_beeper_speaker_open(void)
{
	AudioComponentDescription description = {
		.componentType = kAudioUnitType_Output,
		.componentSubType = kAudioUnitSubType_DefaultOutput,
		.componentManufacturer = kAudioUnitManufacturer_Apple
	};
	AudioStreamBasicDescription format = {
		.mSampleRate = BEEPER_RATE,
		.mFormatID = kAudioFormatLinearPCM,
		.mFormatFlags = kAudioFormatFlagIsSignedInteger | kAudioFormatFlagIsPacked,
		.mBytesPerPacket = 2,
		.mFramesPerPacket = 1,
		.mBytesPerFrame = 2,
		.mChannelsPerFrame = 1,
		.mBitsPerChannel = 16
	};
	AURenderCallbackStruct callback = { render, NULL };
	AudioComponent component = AudioComponentFindNext(NULL, &description);
	if (!unit && component && AudioComponentInstanceNew(component, &unit) == noErr) {
		voice = (BeeperVoice){ 0 };
		if (AudioUnitSetProperty(unit, kAudioUnitProperty_StreamFormat, kAudioUnitScope_Input,
		    0, &format, sizeof(format)) == noErr &&
		    AudioUnitSetProperty(unit, kAudioUnitProperty_SetRenderCallback, kAudioUnitScope_Input,
		    0, &callback, sizeof(callback)) == noErr &&
		    AudioUnitInitialize(unit) == noErr && AudioOutputUnitStart(unit) == noErr) {
			return 0;
		}
		pwm_beeper_speaker_close();
	}
	fprintf(stderr, "pwm-beeper: cannot open speaker\n");
	return -1;
}

void pwm_beeper_speaker_set(uint32_t period_ns, uint32_t high_ns)
{
	atomic_store_explicit(&current, ((uint64_t)period_ns << 32) | high_ns, memory_order_relaxed);
}

void pwm_beeper_speaker_close(void)
{
	pwm_beeper_speaker_set(0, 0);
	AudioOutputUnitStop(unit);
	AudioUnitUninitialize(unit);
	AudioComponentInstanceDispose(unit);
	unit = NULL;
}
#else
int pwm_beeper_speaker_open(void)
{
	fprintf(stderr, "pwm-beeper: no speaker on this system\n");
	return -1;
}

void pwm_beeper_speaker_set(uint32_t period_ns, uint32_t high_ns)
{
	(void)period_ns;
	(void)high_ns;
}

void pwm_beeper_speaker_close(void)
{
}
#endif
