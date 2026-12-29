/****************************************************************************
 *
 *   Copyright (C) 2013-2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file ToneAlarmInterface.cpp
 *
 * Tone alarm for SITL: plays the notes as a square wave on the host's
 * audio output. Opt-in with the environment variable PX4_SIM_AUDIO=1.
 *
 * Linux: libpulse-simple is loaded at runtime (PulseAudio or PipeWire), so
 * there is no build dependency and no failure if it is missing.
 * macOS: AudioToolbox.
 */

#include <drivers/drv_tone_alarm.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/log.h>

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#if defined(__APPLE__)
#include <AudioToolbox/AudioToolbox.h>
#elif defined(__linux__)
#include <dlfcn.h>
#include <pthread.h>
#endif

namespace ToneAlarmInterface
{

static constexpr unsigned SAMPLE_RATE = 22050;
static constexpr int16_t AMPLITUDE = 4000;

static std::atomic<unsigned> _frequency{0};
static float _phase{0.f};

// Fill a buffer with a square wave at the current frequency, silence if 0.
[[maybe_unused]] static void generate(int16_t *buffer, unsigned samples)
{
	const unsigned frequency = _frequency.load();

	if (frequency == 0) {
		memset(buffer, 0, samples * sizeof(int16_t));
		_phase = 0.f;
		return;
	}

	const float step = static_cast<float>(frequency) / SAMPLE_RATE;

	for (unsigned i = 0; i < samples; ++i) {
		buffer[i] = (_phase < 0.5f) ? AMPLITUDE : -AMPLITUDE;
		_phase += step;

		if (_phase >= 1.f) {
			_phase -= 1.f;
		}
	}
}

#if defined(__APPLE__)

static constexpr unsigned BUFFER_SAMPLES = SAMPLE_RATE / 100; // 10 ms
static constexpr unsigned NUM_BUFFERS = 3;

static void audio_queue_callback(void *, AudioQueueRef queue, AudioQueueBufferRef buffer)
{
	generate(static_cast<int16_t *>(buffer->mAudioData), BUFFER_SAMPLES);
	buffer->mAudioDataByteSize = BUFFER_SAMPLES * sizeof(int16_t);
	AudioQueueEnqueueBuffer(queue, buffer, 0, nullptr);
}

static bool start_audio()
{
	AudioStreamBasicDescription format{};
	format.mSampleRate = SAMPLE_RATE;
	format.mFormatID = kAudioFormatLinearPCM;
	format.mFormatFlags = kLinearPCMFormatFlagIsSignedInteger | kLinearPCMFormatFlagIsPacked;
	format.mBitsPerChannel = 16;
	format.mChannelsPerFrame = 1;
	format.mBytesPerFrame = sizeof(int16_t);
	format.mFramesPerPacket = 1;
	format.mBytesPerPacket = sizeof(int16_t);

	AudioQueueRef queue;

	// A null run loop makes the queue call back on its own internal thread.
	if (AudioQueueNewOutput(&format, audio_queue_callback, nullptr, nullptr, nullptr, 0, &queue) != noErr) {
		return false;
	}

	for (unsigned i = 0; i < NUM_BUFFERS; ++i) {
		AudioQueueBufferRef buffer;

		if (AudioQueueAllocateBuffer(queue, BUFFER_SAMPLES * sizeof(int16_t), &buffer) != noErr) {
			AudioQueueDispose(queue, true);
			return false;
		}

		audio_queue_callback(nullptr, queue, buffer);
	}

	if (AudioQueueStart(queue, nullptr) != noErr) {
		AudioQueueDispose(queue, true);
		return false;
	}

	return true;
}

#elif defined(__linux__)

// Minimal declarations from <pulse/simple.h> so that the headers are not needed to build.
struct pa_simple;

struct pa_sample_spec {
	int format;
	uint32_t rate;
	uint8_t channels;
};

struct pa_buffer_attr {
	uint32_t maxlength;
	uint32_t tlength;
	uint32_t prebuf;
	uint32_t minreq;
	uint32_t fragsize;
};

static constexpr int PA_SAMPLE_S16LE = 3;
static constexpr int PA_STREAM_PLAYBACK = 1;

using pa_simple_new_t = pa_simple * (*)(const char *server, const char *name, int dir, const char *dev,
					const char *stream_name, const pa_sample_spec *ss, const void *map,
					const pa_buffer_attr *attr, int *error);
using pa_simple_write_t = int (*)(pa_simple *s, const void *data, size_t bytes, int *error);

static pa_simple_write_t _pa_simple_write{nullptr};
static pa_simple *_pa{nullptr};

static constexpr unsigned BUFFER_SAMPLES = SAMPLE_RATE / 100; // 10 ms

static void *audio_thread(void *)
{
	int16_t buffer[BUFFER_SAMPLES];

	while (true) {
		generate(buffer, BUFFER_SAMPLES);

		// Blocks until the server has room, which paces this loop.
		if (_pa_simple_write(_pa, buffer, sizeof(buffer), nullptr) < 0) {
			PX4_WARN("tone alarm audio write failed, stopping audio");
			return nullptr;
		}
	}
}

static bool start_audio()
{
	void *lib = dlopen("libpulse-simple.so.0", RTLD_NOW);

	if (lib == nullptr) {
		return false;
	}

	auto pa_simple_new = reinterpret_cast<pa_simple_new_t>(dlsym(lib, "pa_simple_new"));
	_pa_simple_write = reinterpret_cast<pa_simple_write_t>(dlsym(lib, "pa_simple_write"));

	if (pa_simple_new == nullptr || _pa_simple_write == nullptr) {
		return false;
	}

	const pa_sample_spec spec{PA_SAMPLE_S16LE, SAMPLE_RATE, 1};

	// Without a target length the server buffers around 2 s, which delays every note.
	pa_buffer_attr attr{};
	attr.maxlength = UINT32_MAX;
	attr.tlength = 3 * BUFFER_SAMPLES * sizeof(int16_t);
	attr.prebuf = UINT32_MAX;
	attr.minreq = UINT32_MAX;
	attr.fragsize = UINT32_MAX;

	int error = 0;
	_pa = pa_simple_new(nullptr, "PX4 SITL", PA_STREAM_PLAYBACK, nullptr, "tone alarm", &spec, nullptr, &attr, &error);

	if (_pa == nullptr) {
		return false;
	}

	pthread_t thread;

	if (pthread_create(&thread, nullptr, audio_thread, nullptr) != 0) {
		return false;
	}

	pthread_detach(thread);
	return true;
}

#else

static bool start_audio()
{
	return false;
}

#endif

void init()
{
	// The audio output outlives the driver, don't open it twice on restart.
	static bool initialized = false;

	if (initialized) {
		return;
	}

	initialized = true;

	const char *enabled = getenv("PX4_SIM_AUDIO");

	if (enabled == nullptr || strcmp(enabled, "1") != 0) {
		return;
	}

	if (start_audio()) {
		PX4_INFO("tone alarm audio output enabled");

	} else {
		PX4_WARN("PX4_SIM_AUDIO=1 but no audio output available");
	}
}

hrt_abstime start_note(unsigned frequency)
{
	_frequency.store(frequency);

	// Report the note as started even without audio, so that ToneAlarm
	// schedules the rest of the tune.
	return hrt_absolute_time();
}

void stop_note()
{
	_frequency.store(0);
}

} /* namespace ToneAlarmInterface */
