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

#include <gtest/gtest.h>
#include <cmath>

#include <lib/mathlib/math/filter/VibrationMetric.hpp>

using matrix::Vector3f;

// Metric after 5 s of a sine plus gravity, sampled at 8 kHz, relative to the
// sine amplitude times the gain of an ideal 1st order 50 Hz high-pass, minus 1
static float relativeError(float frequency_hz)
{
	const float amplitude = 2.f;
	VibrationMetric vibration_metric;

	for (int k = 0; k < 5 * 8000; k++) {
		const double phase = 2.0 * M_PI * static_cast<double>(frequency_hz) * k / 8000.0;
		vibration_metric.update(Vector3f{amplitude * static_cast<float>(sin(phase)), 0.f, 9.81f}, 1.f / 8000.f);
	}

	const float high_pass_gain = frequency_hz / sqrtf(frequency_hz * frequency_hz + 50.f * 50.f);
	return vibration_metric.get() / (amplitude * high_pass_gain) - 1.f;
}

TEST(VibrationMetricTest, sineBelowCutoff)
{
	// ripple of the mean square at twice the sine frequency
	EXPECT_LT(fabsf(relativeError(5.f)), 0.025f);
}

TEST(VibrationMetricTest, sineAtCutoff)
{
	EXPECT_LT(fabsf(relativeError(50.f)), 0.005f);
}

TEST(VibrationMetricTest, sineAboveCutoff)
{
	EXPECT_LT(fabsf(relativeError(1000.f)), 0.002f);
}
