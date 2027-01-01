/****************************************************************************
 *
 *   Copyright (C) 2019-2021 PX4 Development Team. All rights reserved.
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

/*
 * @file NotchFilter.hpp
 *
 * @brief Implementation of a Notch filter.
 *
 * @author Mathieu Bresciani <brescianimathieu@gmail.com>
 * @author Samuel Garcin <samuel.garcin@wecorpindustries.com>
 */

#pragma once

#include <mathlib/math/Functions.hpp>
#include <cmath>
#include <cstdint>
#include <float.h>
#include <matrix/math.hpp>

namespace math
{

namespace notch
{

// DF1 order: b0, b1, b2, -a1, -a2. The feedback terms are added.
enum Coefficient { CoeffB0, CoeffB1, CoeffB2, Feedback1, Feedback2, CoefficientCount };
enum State { X1, X2, Y1, Y2, StateCount };

struct Parameters {
	float sample_freq{};
	float frequency{};
	float bandwidth{};

	enum class Update { Invalid, Preserve, Reset };

	// Share the coefficient calculation across scalar filters and all bank specializations.
	__attribute__((noinline)) Update set(float rate, float freq, float width, float *coefficients)
	{
		if (rate <= 0.f || freq <= 0.f || width <= 0.f || freq >= rate / 2.f
		    || !isFinite(rate) || !isFinite(freq) || !isFinite(width)) {
			return Update::Invalid;
		}

		const float minimum = rate * 0.001f;
		freq = math::max(freq, minimum);
		width = math::max(width, minimum);
		const float rate_diff = fabsf(rate - sample_freq);
		const float width_diff = fabsf(width - bandwidth);
		bool reset;

		if (sample_freq > 0.f && rate_diff <= FLT_EPSILON && width_diff <= FLT_EPSILON) {
			const float delta = fabsf(freq - frequency);

			if (delta <= FLT_EPSILON) {
				return Update::Preserve;
			}

			reset = delta > bandwidth;

		} else {
			sample_freq = rate;
			bandwidth = width;
			const float alpha = tanf(M_PI_F * bandwidth / sample_freq);
			const float gain = 1.f / (alpha + 1.f);
			coefficients[CoeffB0] = coefficients[CoeffB2] = gain;
			coefficients[Feedback2] = -((1.f - alpha) * gain);

			if (!isFinite(gain) || !isFinite(coefficients[Feedback2])) {
				return Update::Invalid;
			}

			reset = width_diff > 0.01f * bandwidth || rate_diff > 0.01f * sample_freq;
		}

		// Frequency-only retunes leave the gain and second feedback coefficient untouched.
		frequency = freq;
		const float beta = -cosf(2.f * M_PI_F * frequency / sample_freq);
		coefficients[CoeffB1] = 2.f * beta * coefficients[CoeffB0];
		coefficients[Feedback1] = -coefficients[CoeffB1];

		if (!isFinite(coefficients[CoeffB1])) {
			return Update::Invalid;
		}

		return reset ? Update::Reset : Update::Preserve;
	}
};

template<typename T>
void seed(T *state, const float *coefficients, const T &sample)
{
	const T input = isFinite(sample) ? sample : T{};
	state[X1] = state[X2] = input;
	state[Y1] = state[Y2] = input * (coefficients[CoeffB0] + coefficients[CoeffB1] + coefficients[CoeffB2])
				/ (1.f - coefficients[Feedback1] - coefficients[Feedback2]);
}

template<typename T>
inline T filterSample(const float *c, const T &x, const T &x1, const T &x2, const T &y1, const T &y2)
{
	return c[CoeffB0] * x + c[CoeffB1] * x1 + c[CoeffB2] * x2 + c[Feedback1] * y1 + c[Feedback2] * y2;
}

template<typename T>
inline T applySample(T *state, const float *coefficients, const T &sample)
{
	const T output = filterSample(coefficients, sample, state[X1], state[X2], state[Y1], state[Y2]);
	state[X2] = state[X1];
	state[X1] = sample;
	state[Y2] = state[Y1];
	state[Y1] = output;
	return output;
}

} // namespace notch

template<typename T>
class NotchFilter
{
public:
	NotchFilter() = default;
	~NotchFilter() = default;

	bool setParameters(float sample_freq, float notch_freq, float bandwidth)
	{
		const auto update = _params.set(sample_freq, notch_freq, bandwidth, _coefficients);

		if (update == notch::Parameters::Update::Invalid) {
			disable();
			return false;
		}

		if (update == notch::Parameters::Update::Reset) {
			reset();
		}

		return true;
	}

	/**
	 * Add a new raw value to the filter using the Direct Form I
	 *
	 * @return retrieve the filtered result
	 */
	inline T apply(const T &sample)
	{
		if (!_initialized) {
			reset(sample);
		}

		return applyInternal(sample);
	}

	// Filter array of samples in place using the direct form I
	inline void applyArray(T samples[], int num_samples)
	{
		if (num_samples <= 0) {
			return;
		}

		if (!_initialized) {
			reset(samples[0]);
		}

		for (int n = 0; n < num_samples; n++) {
			samples[n] = applyInternal(samples[n]);
		}
	}

	float getNotchFreq() const { return _params.frequency; }
	float getBandwidth() const { return _params.bandwidth; }

	void getCoefficients(float a[3], float b[3]) const
	{
		a[0] = 1.f;
		a[1] = -_coefficients[notch::Feedback1];
		a[2] = -_coefficients[notch::Feedback2];
		b[0] = _coefficients[notch::CoeffB0];
		b[1] = _coefficients[notch::CoeffB1];
		b[2] = _coefficients[notch::CoeffB2];
	}

	float getMagnitudeResponse(float frequency) const
	{
		float w = 2.f * M_PI_F * frequency / _params.sample_freq;
		float a[3], b[3];
		getCoefficients(a, b);

		float numerator = b[0] * b[0] + b[1] * b[1] + b[2] * b[2]
				  + 2.f * (b[0] * b[1] + b[1] * b[2]) * cosf(w) + 2.f * b[0] * b[2] * cosf(2.f * w);

		float denominator = 1.f + a[1] * a[1] + a[2] * a[2] + 2.f * (a[1] + a[1] * a[2]) * cosf(w) + 2.f * a[2] * cosf(2.f * w);

		return sqrtf(numerator / denominator);
	}

	/**
	 * Bypasses the filter update to directly set different filter coefficients.
	 * Note: the filtered frequency and quality factor saved on the filter lose their
	 * physical meaning if you use this method to change the filter's coefficients.
	 * Used for creating clones of a specific filter.
	 */
	void setCoefficients(float a[2], float b[3])
	{
		_coefficients[notch::Feedback1] = -a[0];
		_coefficients[notch::Feedback2] = -a[1];
		_coefficients[notch::CoeffB0] = b[0];
		_coefficients[notch::CoeffB1] = b[1];
		_coefficients[notch::CoeffB2] = b[2];
	}

	bool initialized() const { return _initialized; }

	void reset() { _initialized = false; }

	void reset(const T &sample)
	{
		notch::seed(_state, _coefficients, sample);
		_initialized = true;
	}

	void disable()
	{
		_params = {};
		_coefficients[notch::CoeffB0] = 1.f;
		_coefficients[notch::CoeffB1] = _coefficients[notch::CoeffB2] = 0.f;
		_coefficients[notch::Feedback1] = _coefficients[notch::Feedback2] = 0.f;
		_initialized = false;
	}

protected:
	inline T applyInternal(const T &sample)
	{
		return notch::applySample(_state, _coefficients, sample);
	}

	T _state[notch::StateCount] {};
	float _coefficients[notch::CoefficientCount] {1.f};
	notch::Parameters _params{};
	bool _initialized{false};
};

} // namespace math
