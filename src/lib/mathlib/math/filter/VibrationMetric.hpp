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


/**
 * @file VibrationMetric.hpp
 *
 * Amplitude of the signal content above 50 Hz: sqrt(2) * RMS of the norm of the 1st order high-passed vector.
 */

#pragma once

#include <mathlib/math/filter/AlphaFilter.hpp>

class VibrationMetric
{
public:
	void update(const matrix::Vector3f &sample, float dt_s)
	{
		if (!_initialized) {
			_low_pass.reset(sample);
			_initialized = true;
		}

		// skip samples with timestamps going backwards
		if (dt_s >= 0.f) {
			// dt is usually constant, e.g. within a FIFO batch
			if (fabsf(dt_s - _dt_s) > FLT_EPSILON) {
				_dt_s = dt_s;
				// bilinear transform of a 1st order high-pass
				const float alpha = 2.f * dt_s / (2.f * LOW_PASS_TIME_CONSTANT_S + dt_s);
				_low_pass.setAlpha(alpha);
				_high_pass_gain = 1.f - alpha / 2.f;
				_mean_square.setParameters(dt_s, MEAN_SQUARE_TIME_CONSTANT_S);
			}

			const matrix::Vector3f high_passed = (sample - _low_pass.getState()) * _high_pass_gain;
			_low_pass.update(sample);
			_mean_square.update(high_passed.norm_squared());
		}
	}

	// sqrt(2) * RMS equals the amplitude of a sinusoid
	float get() const { return sqrtf(2.f * _mean_square.getState()); }

private:
	static constexpr float CUTOFF_FREQUENCY_HZ{50.f};
	static constexpr float LOW_PASS_TIME_CONSTANT_S{1.f / (M_TWOPI_F * CUTOFF_FREQUENCY_HZ)};
	static constexpr float MEAN_SQUARE_TIME_CONSTANT_S{0.5f};

	AlphaFilter<matrix::Vector3f> _low_pass{}; // input minus its previous state is the high-pass
	AlphaFilter<float> _mean_square{};
	float _dt_s{0.f};
	float _high_pass_gain{1.f};
	bool _initialized{false};
};
