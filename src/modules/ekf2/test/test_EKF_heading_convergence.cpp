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
 * Heading convergence from GNSS velocity and position during horizontal acceleration.
 *
 * Scenario:
 *  - the vehicle hovers, GNSS velocity and position are the only aiding sources
 *  - the heading is set off by a given error, with the largest uncertainty the filter keeps
 *  - the vehicle flies velocity legs to the north, east, south and west
 *
 * A heading error rotates the velocity that the filter integrates away from the measured one. The
 * filter only models that rotation to first order, so the part of the difference that is along the
 * velocity goes to the tilt and the accel bias instead, the more so the gentler the acceleration.
 * It therefore recovers moderate errors quickly and takes longer the closer the heading is to
 * reversed. The yaw emergency estimator is kept out of the way: it would reset the largest errors
 * before the filter has shown what it does on its own.
 *
 * Each case states how long the recovery may take, so that a change of the convergence shows up here.
 */

#include <gtest/gtest.h>
#include "EKF/ekf.h"
#include "sensor_simulator/sensor_simulator.h"
#include "sensor_simulator/ekf_wrapper.h"

struct HeadingErrorCase {
	float heading_error_deg;
	float leg_acceleration; // m/s^2
	float max_convergence_time_s;
	float max_final_tilt_error_deg;
};

class EkfHeadingConvergenceTest : public ::testing::TestWithParam<HeadingErrorCase>
{
public:
	EkfHeadingConvergenceTest(): ::testing::TestWithParam<HeadingErrorCase>(),
		_ekf{std::make_shared<Ekf>()},
		_sensor_simulator(_ekf),
		_ekf_wrapper(_ekf) {};

	std::shared_ptr<Ekf> _ekf;
	SensorSimulator _sensor_simulator;
	EkfWrapper _ekf_wrapper;

	static constexpr float kHeadingTrue = math::radians(40.f);

	// attitude variance limit of Ekf::constrainStateVariances()
	static constexpr float kHeadingStd = 1.f; // rad

	static constexpr float kConvergedHeadingError = math::radians(10.f);

	static constexpr float kLegSpeed = 4.f; // m/s
	static constexpr uint32_t kLegDurationUs = 3'000'000;
	static constexpr int kLegCount = 20;

	void SetUp() override
	{
		_ekf->init(0);
		_sensor_simulator.runSeconds(0.1);
		_ekf->set_in_air_status(false);
		_ekf->set_vehicle_at_rest(true);

		_sensor_simulator.runSeconds(2);
		_ekf_wrapper.enableGpsFusion();
		_sensor_simulator.startGps();
		_sensor_simulator.runSeconds(11);

		_ekf->set_in_air_status(true);
		_ekf->set_vehicle_at_rest(false);
		_ekf_wrapper.setMagFuseTypeNone();

		_sensor_simulator.setOrientation(Dcmf{Eulerf(0.f, 0.f, kHeadingTrue)});

		for (auto &axis : _sensor_simulator._trajectory) {
			axis.setMaxAccel(GetParam().leg_acceleration);
		}

		_sensor_simulator.runTrajectorySeconds(1.f);
	}

	// The filter limits the heading variance while the heading is not observable (at rest or without
	// horizontal aiding), so the error has to be set in flight with GNSS aiding running
	void setHeading(float heading, float heading_std)
	{
		_ekf->resetQuatStateYaw(heading, sq(heading_std));
	}

	float headingError() const
	{
		return matrix::wrap_pi(_ekf_wrapper.getYawAngle() - kHeadingTrue);
	}

	// The vehicle is level, so the tilt error is the angle between the estimated and the true down axis
	float tiltError() const
	{
		return acosf(math::constrain(Dcmf(_ekf->getQuaternion())(2, 2), -1.f, 1.f));
	}

	// Returns the time after which the heading error stays below kConvergedHeadingError
	float flyLegsAndMeasureConvergenceTime()
	{
		const Vector3f leg_velocities[] {
			Vector3f(kLegSpeed, 0.f, 0.f), Vector3f(0.f, kLegSpeed, 0.f),
			Vector3f(-kLegSpeed, 0.f, 0.f), Vector3f(0.f, -kLegSpeed, 0.f)
		};
		static constexpr uint32_t kSamplePeriodUs = 10'000;

		const uint64_t time_start = _sensor_simulator.getTime();
		float convergence_time = 0.f;

		for (int leg = 0; leg < kLegCount; leg++) {
			_sensor_simulator.setTrajectoryTargetVelocity(leg_velocities[leg % 4]);

			for (uint32_t time_in_leg = 0; time_in_leg < kLegDurationUs; time_in_leg += kSamplePeriodUs) {
				_sensor_simulator.runTrajectoryMicroseconds(kSamplePeriodUs);
				// an estimate that never converges cannot trigger the emergency yaw reset
				_ekf->_yawEstimator.reset();

				if (fabsf(headingError()) > kConvergedHeadingError) {
					convergence_time = (_sensor_simulator.getTime() - time_start) * 1e-6f;
				}
			}
		}

		return convergence_time;
	}
};

TEST_P(EkfHeadingConvergenceTest, convergesDuringHorizontalAcceleration)
{
	const HeadingErrorCase &heading_error_case = GetParam();

	// GIVEN: a hovering vehicle aided by GNSS only
	ASSERT_TRUE(_ekf->control_status_flags().gnss_vel);
	ASSERT_TRUE(_ekf->control_status_flags().gnss_pos);
	ASSERT_FALSE(_ekf->control_status_flags().mag_hdg);
	ASSERT_FALSE(_ekf->control_status_flags().mag_3D);

	// AND: a wrong heading with a large uncertainty
	setHeading(matrix::wrap_pi(kHeadingTrue + math::radians(heading_error_case.heading_error_deg)), kHeadingStd);
	const int reset_counter_before = _ekf_wrapper.getQuaternionResetCounter();

	// WHEN: the vehicle accelerates horizontally in changing directions
	const float convergence_time = flyLegsAndMeasureConvergenceTime();

	printf("heading error %4.0f deg at %.0f m/s^2: converged after %5.1f s, final heading error %4.1f deg, tilt error %.2f deg\n",
	       (double)heading_error_case.heading_error_deg, (double)heading_error_case.leg_acceleration,
	       (double)convergence_time, (double)math::degrees(headingError()), (double)math::degrees(tiltError()));

	// THEN: the heading converges in the expected time, without a reset
	EXPECT_LT(convergence_time, heading_error_case.max_convergence_time_s);
	EXPECT_NEAR(headingError(), 0.f, math::radians(5.f));
	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), reset_counter_before);

	// AND: the part of the heading error that went into the tilt is recovered as well
	EXPECT_LT(math::degrees(tiltError()), heading_error_case.max_final_tilt_error_deg);
}

static std::string headingErrorName(const ::testing::TestParamInfo<HeadingErrorCase> &info)
{
	const int heading_error_deg = static_cast<int>(info.param.heading_error_deg);
	return std::string(heading_error_deg < 0 ? "Minus" : "") + std::to_string(abs(heading_error_deg)) + "DegAt"
	       + std::to_string(static_cast<int>(info.param.leg_acceleration)) + "Mps2";
}

// {heading error deg, leg acceleration m/s^2, max convergence time s, max final tilt error deg}
INSTANTIATE_TEST_SUITE_P(HeadingErrors, EkfHeadingConvergenceTest,
			 ::testing::Values(
				 HeadingErrorCase{0.f, 3.f, 1.f, 0.5f},
				 HeadingErrorCase{45.f, 3.f, 2.f, 0.5f},
				 HeadingErrorCase{90.f, 3.f, 2.f, 1.f},
				 HeadingErrorCase{-90.f, 3.f, 2.f, 0.5f},
				 HeadingErrorCase{120.f, 3.f, 10.f, 1.5f},
				 HeadingErrorCase{135.f, 3.f, 12.f, 1.5f},
				 HeadingErrorCase{-135.f, 3.f, 3.f, 2.f},
				 HeadingErrorCase{150.f, 3.f, 20.f, 1.5f},
				 HeadingErrorCase{60.f, 1.f, 3.f, 0.5f},
				 HeadingErrorCase{120.f, 1.f, 15.f, 2.f}),
			 headingErrorName);
