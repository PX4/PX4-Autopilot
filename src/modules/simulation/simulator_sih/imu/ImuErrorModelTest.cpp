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
 * @file ImuErrorModelTest.cpp
 * The statistics of the IMU error model must not depend on the sample time.
 */

#include <gtest/gtest.h>

#include "ImuErrorModel.hpp"

#include <cmath>
#include <cstdlib>
#include <vector>

using matrix::Vector3f;

class ImuErrorModelTest : public ::testing::Test
{
protected:
	void SetUp() override { srand(1234); }
};

TEST_F(ImuErrorModelTest, DisabledGivesNoError)
{
	ImuErrorModel model;
	model.configure(0.f, 0.f, 100.f);

	for (int i = 0; i < 100; i++) {
		EXPECT_EQ(model.sample(0.005f), Vector3f());
	}
}

TEST_F(ImuErrorModelTest, NoiseDensityIndependentOfSampleTime)
{
	static constexpr float density = 0.007f;
	static constexpr int samples = 40000;

	for (const float dt : {0.0025f, 0.005f, 0.02f}) {
		ImuErrorModel model;
		model.configure(density, 0.f, 100.f);

		double sum_sq = 0.0;

		for (int i = 0; i < samples; i++) {
			sum_sq += static_cast<double>(model.sample(dt).norm_squared());
		}

		const float sample_std = static_cast<float>(sqrt(sum_sq / (3 * samples)));
		EXPECT_NEAR(sample_std * sqrtf(dt), density, 0.02f * density) << "dt " << dt;
	}
}

TEST_F(ImuErrorModelTest, BiasStatisticsIndependentOfSampleTime)
{
	// propagate many independent biases over about one correlation time: they keep
	// their standard deviation and their correlation with the start is exp(-t / tau)
	static constexpr float bias_std = 0.003f;
	static constexpr float tau = 1.f;
	static constexpr int models = 3000;

	for (const bool irregular : {false, true}) {
		for (const float dt : {0.0025f, 0.01f, 0.05f}) {
			std::vector<ImuErrorModel> model(models);
			std::vector<Vector3f> start(models);

			for (int m = 0; m < models; m++) {
				model[m].configure(0.f, bias_std, tau);
				start[m] = model[m].bias();
			}

			float t = 0.f;

			while (t < tau) {
				// irregular steps between 0.5 dt and 1.5 dt
				const float step = irregular ? dt * (0.5f + static_cast<float>(rand()) / static_cast<float>(RAND_MAX)) : dt;

				for (int m = 0; m < models; m++) {
					model[m].sample(step);
				}

				t += step;
			}

			double sum_sq = 0.0;
			double sum_sq_start = 0.0;
			double sum_cross = 0.0;

			for (int m = 0; m < models; m++) {
				sum_sq += static_cast<double>(model[m].bias().norm_squared());
				sum_sq_start += static_cast<double>(start[m].norm_squared());
				sum_cross += static_cast<double>(model[m].bias().dot(start[m]));
			}

			const float std_end = static_cast<float>(sqrt(sum_sq / (3 * models)));
			const float correlation = static_cast<float>(sum_cross / sqrt(sum_sq * sum_sq_start));

			EXPECT_NEAR(std_end, bias_std, 0.05f * bias_std) << "dt " << dt << " irregular " << irregular;
			EXPECT_NEAR(correlation, expf(-t / tau), 0.04f) << "dt " << dt << " irregular " << irregular;
		}
	}
}

TEST_F(ImuErrorModelTest, BiasFollowsStandardDeviationChanges)
{
	ImuErrorModel model;
	model.configure(0.f, 0.003f, 100.f);
	const Vector3f bias = model.bias();
	EXPECT_GT(bias.norm(), 0.f);

	// rescaled, not redrawn
	model.configure(0.f, 0.006f, 100.f);
	EXPECT_LT((model.bias() - 2.f * bias).norm(), 1e-7f);

	model.configure(0.f, 0.f, 100.f);
	EXPECT_EQ(model.bias(), Vector3f());
}
