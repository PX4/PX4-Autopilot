/****************************************************************************
 *
 *   Copyright (C) 2021 PX4 Development Team. All rights reserved.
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
#include <random>
#include <lib/matrix/matrix/math.hpp>
#include "WelfordMeanVector.hpp"

using namespace math;
using matrix::Vector3f;

TEST(WelfordMeanVectorTest, NoisySignal)
{
	// GIVEN: the samples come from the standard library, which can differ for the same seed.
	std::default_random_engine generator{42};
	std::normal_distribution<float> noise{0.f, 3.f};
	constexpr int count = 1000;
	double sum = 0.;
	double sum_of_squares = 0.;
	WelfordMeanVector<float, 3> welford{};

	// WHEN: feed the same samples to Welford and an independent calculation in double precision.
	for (int i = 0; i < count; ++i) {
		const float sample = noise(generator);
		welford.update(Vector3f(sample, 2.f * sample - 1.f, 1.f - sample));
		const double x = static_cast<double>(sample);
		sum += x;
		sum_of_squares += x * x;
	}

	// THEN: compare with the sample variance. Dividing by count would be off by about 0.009.
	ASSERT_TRUE(welford.valid());
	EXPECT_EQ(welford.count(), count);
	const double mean = sum / count;
	const double variance = (sum_of_squares - sum * mean) / (count - 1);

	EXPECT_NEAR(welford.mean()(0), mean, 1e-5);
	EXPECT_NEAR(welford.mean()(1), 2. * mean - 1., 1e-5);
	EXPECT_NEAR(welford.mean()(2), 1. - mean, 1e-5);
	EXPECT_NEAR(welford.variance()(0), variance, 1e-4);
	EXPECT_NEAR(welford.variance()(1), 4. * variance, 1e-4);
	EXPECT_NEAR(welford.variance()(2), variance, 1e-4);
	EXPECT_NEAR(welford.covariance(0, 1), 2. * variance, 1e-4);
	EXPECT_NEAR(welford.covariance(2, 0), -variance, 1e-4);
}
