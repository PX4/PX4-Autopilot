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
 * Test the innovation sequence monitoring of the bias estimator
 */

#include <gtest/gtest.h>
#include "EKF/bias_estimator/bias_estimator.hpp"

class EkfBiasEstimatorTest : public ::testing::TestWithParam<int>
{
public:
	static constexpr float kDt = 0.01f; // default EKF update interval

	// Run the filter until the process noise gets boosted
	// and return the time it took, or a negative value if it never happened
	template <typename Measurement>
	float timeToDetection(int updates_per_sample, Measurement measurement)
	{
		BiasEstimator estimator(0.f, sq(0.01f));
		estimator.setProcessNoiseSpectralDensity(0.01f);
		estimator.setMaxStateNoise(1.f);

		for (int i = 1; i <= 6000; i++) {
			estimator.predict(kDt);

			// Without a boost the variance only grows by 6e-3 during the entire test
			if (estimator.getBiasVar() > 0.02f) {
				return i * kDt;
			}

			if (i % updates_per_sample == 0) {
				estimator.fuseBias(measurement(estimator, i / updates_per_sample), 1.f);
			}
		}

		return -1.f;
	}
};

TEST_P(EkfBiasEstimatorTest, detectsInnovationsOfConstantSign)
{
	// WHEN: the innovations are too small to matter on average but always have the same sign
	const float detection_time = timeToDetection(GetParam(), [](const BiasEstimator & estimator, int) {
		return estimator.getBias() + 0.1f;
	});

	// THEN: the offset is detected after 10 s, at any measurement rate
	EXPECT_NEAR(detection_time, 10.f, 0.6f);
}

TEST_P(EkfBiasEstimatorTest, detectsLargeAverageInnovation)
{
	// WHEN: the innovations are large on average, but regularly change sign
	const float detection_time = timeToDetection(GetParam(), [](const BiasEstimator & estimator, int sample) {
		return estimator.getBias() + ((sample % 5 == 0) ? -0.1f : 2.5f);
	});

	// THEN: the filtered test ratio (0.8 * 2.5^2 / 3^2 = 0.56) exceeds its threshold (0.2)
	// after -10 * ln(1 - 0.2 / 0.56) = 4.4 s, at any measurement rate
	EXPECT_NEAR(detection_time, 4.4f, 0.6f);
}

TEST_P(EkfBiasEstimatorTest, ignoresZeroMeanInnovations)
{
	// WHEN: the innovations are large but have zero mean
	const float detection_time = timeToDetection(GetParam(), [](const BiasEstimator & estimator, int sample) {
		return estimator.getBias() + ((sample % 2 == 0) ? -2.f : 2.f);
	});

	// THEN: no offset is detected
	EXPECT_LT(detection_time, 0.f);
}

TEST(EkfBiasEstimatorGapTest, ignoresSingleInnovationAfterGap)
{
	BiasEstimator estimator(0.f, sq(0.01f));
	estimator.setProcessNoiseSpectralDensity(0.01f);
	estimator.setMaxStateNoise(1.f);

	// GIVEN: no measurement for longer than the detection time
	for (int i = 0; i < 1500; i++) {
		estimator.predict(EkfBiasEstimatorTest::kDt);
	}

	// WHEN: a single measurement has a large innovation
	estimator.fuseBias(estimator.getBias() + 2.5f, 1.f);
	const float bias_var = estimator.getBiasVar();
	estimator.predict(EkfBiasEstimatorTest::kDt);

	// THEN: no offset is detected and the variance grows without a boost
	EXPECT_NEAR(estimator.getBiasVar() - bias_var, sq(0.01f) * EkfBiasEstimatorTest::kDt, 1e-6f);
}

// EKF updates per measurement: 100, 20 and 5 Hz
INSTANTIATE_TEST_SUITE_P(MeasurementRates, EkfBiasEstimatorTest, ::testing::Values(1, 5, 20));
