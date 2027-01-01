/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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

#pragma once

#include "NotchFilter.hpp"
#include <cstring>

namespace math
{

namespace notch
{

struct Stage {
	Parameters params;
	uint8_t initialized; // One bit per channel, seeded from that channel's first input.
	uint8_t position; // Packed index while enabled.
};

float initializeChannel(float sample, Stage settings[], int capacity, uint8_t channel_bit,
			const float coefficients[], float state[]);

inline void applyScalar(float *__restrict samples, int count, int stages, const float *__restrict coefficients,
			float *__restrict state)
{
	for (; stages > 0; --stages, coefficients += CoefficientCount, state += StateCount) {
		float x1 = state[X1];
		float x2 = state[X2];
		float y1 = state[Y1];
		float y2 = state[Y2];
		int n = 0;

#ifdef MATHLIB_NOTCH_UNROLL

		// Rotate the two DF1 delays in pairs, retaining the scalar accumulation order.
		for (; n + 1 < count; n += 2) {
			const float a = samples[n];
			const float b = samples[n + 1];
			y2 = filterSample(coefficients, a, x1, x2, y1, y2);
			y1 = filterSample(coefficients, b, a, x1, y2, y1);
			x2 = a;
			x1 = b;
			samples[n] = y2;
			samples[n + 1] = y1;
		}

#endif

		for (; n < count; ++n) {
			const float y = filterSample(coefficients, samples[n], x1, x2, y1, y2);
			x2 = x1;
			x1 = samples[n];
			y2 = y1;
			y1 = y;
			samples[n] = y;
		}

		state[X1] = x1;
		state[X2] = x2;
		state[Y1] = y1;
		state[Y2] = y2;
	}
}

template<int N, int Channels>
struct BankStorage {
	static_assert(N > 0 && N <= UINT8_MAX, "Invalid number of biquad stages");
	static constexpr int _capacity = N;
	Stage _settings[N] {};
	float _coefficients[CoefficientCount * N] {};
	float _state[Channels][StateCount * N] {};
};

// A bank in a runtime-sized array borrows its slices from the array.
template<int Channels>
struct BankStorage<0, Channels> {
	uint8_t _capacity{};
	Stage *_settings{};
	float *_coefficients{};
	float *_state[Channels] {};
};

} // namespace notch

// Channels share the packed DF1 coefficients, never the delay elements.
template<int N, int Channels = 1>
class NotchFilterBank : private notch::BankStorage<N, Channels>
{
	template<int, int> friend class NotchFilterBankArray;
	using Storage = notch::BankStorage<N, Channels>;
	using Storage::_capacity;
	using Storage::_settings;
	using Storage::_coefficients;
	using Storage::_state;

	static_assert(Channels > 0 && Channels <= 8, "Invalid number of notch channels");
	static constexpr uint8_t ALL_CHANNELS = (1u << Channels) - 1;

public:
	float getNotchFreq(int i) const { return _settings[i].params.frequency; }
	float getBandwidth(int i) const { return _settings[i].params.bandwidth; }
	bool initialized(int i) const { return _settings[i].initialized == ALL_CHANNELS; }

	void disable(int i)
	{
		if (getNotchFreq(i) > 0.f) {
			removeStage(i);
		}
	}

	void reset(int i)
	{
		if (_settings[i].initialized) {
			_settings[i].initialized = 0;
			_needs_initialization = ALL_CHANNELS;
		}
	}

	bool setParameters(int i, float sample_freq, float notch_freq, float bandwidth)
	{
		auto &settings = _settings[i];

		if (settings.params.frequency <= 0.f) {
			return insertStage(i, sample_freq, notch_freq, bandwidth);
		}

		const auto update = settings.params.set(sample_freq, notch_freq, bandwidth,
							&_coefficients[notch::CoefficientCount * settings.position]);

		if (update == notch::Parameters::Update::Invalid) {
			removeStage(i);
			return false;
		}

		if (update == notch::Parameters::Update::Reset) {
			reset(i);
		}

		return true;
	}

	void applyArray(float samples[], int count, int channel = 0)
	{
		if (count <= 0 || _active_count == 0 || channel < 0 || channel >= Channels) {
			return;
		}

		const uint8_t bit = 1u << channel;

		if (_needs_initialization & bit) {
			samples[0] = notch::initializeChannel(samples[0], _settings, _capacity, bit, _coefficients, _state[channel]);
			_needs_initialization &= ~bit;

			if (--count == 0) {
				return;
			}

			++samples;
		}

		if (count == 1) {
			// Carry one sample through the cascade without writing intermediate results to the FIFO.
			float sample = samples[0];
			notch::applyScalar(&sample, 1, _active_count, _coefficients, _state[channel]);
			samples[0] = sample;

		} else {
			notch::applyScalar(samples, count, _active_count, _coefficients, _state[channel]);
		}
	}

private:
	__attribute__((noinline)) bool insertStage(int i, float sample_freq, float notch_freq, float bandwidth)
	{
		// Above-Nyquist harmonics can be rejected on every ESC update. Don't move live stages for them.
		auto &settings = _settings[i];
		float coefficients[notch::CoefficientCount] {};

		if (settings.params.set(sample_freq, notch_freq, bandwidth, coefficients) == notch::Parameters::Update::Invalid) {
			settings.params = {};
			return false;
		}

		shiftStages(i, true);
		memcpy(&_coefficients[notch::CoefficientCount * settings.position], coefficients, sizeof(coefficients));
		_needs_initialization = ALL_CHANNELS;
		return true;
	}

	void removeStage(int i)
	{
		shiftStages(i, false);
		_settings[i].params = {};
		_settings[i].initialized = 0;
	}

	__attribute__((noinline)) void shiftStages(int i, bool insert)
	{
		if (insert) {
			// Insertion normally follows the previous harmonic. Disabled slots need no rank updates.
			int previous = i - 1;

			while (previous >= 0 && getNotchFreq(previous) <= 0.f) {
				--previous;
			}

			_settings[i].position = previous >= 0 ? _settings[previous].position + 1 : 0;
		}

		const int position = _settings[i].position;
		const int from = insert ? position : position + 1;
		const int to = insert ? position + 1 : position;
		const int moved = _active_count - from;
		const int delta = insert ? 1 : -1;
		_active_count += delta;

		if (moved > 0) {
			memmove(&_coefficients[notch::CoefficientCount * to], &_coefficients[notch::CoefficientCount * from],
				notch::CoefficientCount * moved * sizeof(float));

			for (auto &state : _state) {
				memmove(&state[notch::StateCount * to], &state[notch::StateCount * from],
					notch::StateCount * moved * sizeof(float));
			}

			for (int j = i + 1; j < _capacity; ++j) {
				if (getNotchFreq(j) > 0.f) {
					_settings[j].position += delta;
				}
			}
		}
	}

	uint8_t _active_count{0};
	uint8_t _needs_initialization{0};
};

// Allocate settings and filter data once for the entire array, never per stage or channel.
template<int Count, int Channels>
class NotchFilterBankArray
{
	static_assert(Count > 0, "Invalid number of filter banks");

public:
	explicit NotchFilterBankArray(uint8_t capacity) :
		_settings(new notch::Stage[Count * capacity] {}),
		  _data(new float[Count * capacity * FloatsPerStage] {})
	{
		if (!capacity || !_settings || !_data) {
			return;
		}

		for (int i = 0; i < Count; ++i) {
			auto &bank = _banks[i];
			bank._capacity = capacity;
			bank._settings = &_settings[i * capacity];
			bank._coefficients = &_data[i * capacity * FloatsPerStage];

			for (int channel = 0; channel < Channels; ++channel) {
				bank._state[channel] = bank._coefficients + capacity * (notch::CoefficientCount + channel * notch::StateCount);
			}
		}
	}

	~NotchFilterBankArray()
	{
		delete[] _settings;
		delete[] _data;
	}

	NotchFilterBankArray(const NotchFilterBankArray &) = delete;
	NotchFilterBankArray &operator=(const NotchFilterBankArray &) = delete;

	bool valid() const { return capacity() > 0; }
	int capacity() const { return _banks[0]._capacity; }
	NotchFilterBank<0, Channels> &operator[](int i) { return _banks[i]; }

private:
	static constexpr int FloatsPerStage = notch::CoefficientCount + Channels * notch::StateCount;
	NotchFilterBank<0, Channels> _banks[Count] {};
	notch::Stage *_settings;
	float *_data;
};

} // namespace math
