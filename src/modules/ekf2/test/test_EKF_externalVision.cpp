/****************************************************************************
 *
 *   Copyright (c) 2019-2023 PX4 Development Team. All rights reserved.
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
 * Test the external vision functionality
 * @author Kamil Ritz <ka.ritz@hotmail.com>
 */

#include <gtest/gtest.h>
#include "EKF/ekf.h"
#include "sensor_simulator/sensor_simulator.h"
#include "sensor_simulator/ekf_wrapper.h"
#include "test_helper/reset_logging_checker.h"


class EkfExternalVisionTest : public ::testing::Test
{
public:

	EkfExternalVisionTest(): ::testing::Test(),
		_ekf{std::make_shared<Ekf>()},
		_sensor_simulator(_ekf),
		_ekf_wrapper(_ekf) {};

	std::shared_ptr<Ekf> _ekf;
	SensorSimulator _sensor_simulator;
	EkfWrapper _ekf_wrapper;

	static constexpr float _tilt_align_time = 7.f;

	// Setup the Ekf with synthetic measurements
	void SetUp() override
	{
		// Init, then manually set in air and at rest (default for a real vehicle)
		_ekf->init(0);
		_ekf->set_in_air_status(false);
		_ekf->set_vehicle_at_rest(true);
	}

	// Use this method to clean up any memory, network etc. after each test
	void TearDown() override
	{
	}
};

TEST_F(EkfExternalVisionTest, visionNedBiasSurvivesYawAlignmentLoss)
{
	_sensor_simulator.runSeconds(_tilt_align_time);
	_ekf_wrapper.enableGpsFusion();
	_sensor_simulator.startGps();
	_sensor_simulator.runSeconds(12.f);
	ASSERT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
	_sensor_simulator._vio.setPositionFrameToLocalNED();
	_sensor_simulator._vio.setPosition(Vector3f(10.f, -5.f, 0.f));
	_ekf_wrapper.enableExternalVisionPositionFusion();
	_sensor_simulator.startExternalVision();
	_sensor_simulator.runSeconds(5.f);
	ASSERT_TRUE(_ekf_wrapper.isIntendingExternalVisionPositionFusion());
	const Vector3f before = _ekf->getPosition();

	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(3.f);
	_sensor_simulator.stopExternalVision();
	_sensor_simulator.runSeconds(3.f);
	_sensor_simulator._mag.stop();
	_sensor_simulator.runSeconds(2.f);
	ASSERT_FALSE(_ekf->control_status_flags().yaw_align);
	_sensor_simulator.startExternalVision();
	_sensor_simulator.runSeconds(0.5f);
	ASSERT_FALSE(_ekf_wrapper.isIntendingExternalVisionPositionFusion());
	_sensor_simulator._mag.start();
	_sensor_simulator.runSeconds(2.f);
	ASSERT_TRUE(_ekf->control_status_flags().yaw_align);
	ASSERT_TRUE(_ekf_wrapper.isIntendingExternalVisionPositionFusion());
	EXPECT_NEAR(_ekf->getPosition()(0), before(0), 0.2f);
	EXPECT_NEAR(_ekf->getPosition()(1), before(1), 0.2f);
}

TEST_F(EkfExternalVisionTest, checkVisionFusionLogic)
{
	_sensor_simulator.runSeconds(_tilt_align_time); // Let the tilt align
	_ekf_wrapper.enableExternalVisionPositionFusion();
	_sensor_simulator._vio.setPositionFrameToLocalNED();
	_sensor_simulator.startExternalVision();
	_sensor_simulator.runSeconds(2);

	EXPECT_TRUE(_ekf_wrapper.isIntendingExternalVisionPositionFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingExternalVisionVelocityFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingExternalVisionHeadingFusion());

	EXPECT_TRUE(_ekf->isLocalHorizontalPositionValid());
	EXPECT_FALSE(_ekf->isGlobalHorizontalPositionValid());

	_ekf_wrapper.enableExternalVisionVelocityFusion();
	_sensor_simulator.runSeconds(2);

	EXPECT_TRUE(_ekf_wrapper.isIntendingExternalVisionPositionFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingExternalVisionVelocityFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingExternalVisionHeadingFusion());

	EXPECT_TRUE(_ekf->isLocalHorizontalPositionValid());
	EXPECT_FALSE(_ekf->isGlobalHorizontalPositionValid());

	_ekf_wrapper.enableExternalVisionHeadingFusion();
	_sensor_simulator.runSeconds(2);

	EXPECT_TRUE(_ekf_wrapper.isIntendingExternalVisionPositionFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingExternalVisionVelocityFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingExternalVisionHeadingFusion());

	EXPECT_TRUE(_ekf->isLocalHorizontalPositionValid());
	EXPECT_FALSE(_ekf->isGlobalHorizontalPositionValid());
}

TEST_F(EkfExternalVisionTest, visionVelocityReset)
{
	_sensor_simulator.runSeconds(_tilt_align_time);
	ResetLoggingChecker reset_logging_checker(_ekf);
	reset_logging_checker.capturePreResetState();

	const Vector3f simulated_velocity(0.3f, -1.0f, 0.4f);

	_sensor_simulator._vio.setVelocity(simulated_velocity);
	_ekf_wrapper.enableExternalVisionVelocityFusion();
	_sensor_simulator.startExternalVision();
	// Note: test duration needs to allow time for tilt alignment to complete
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runMicroseconds(2e5);

	// THEN: a reset to Vision velocity should be done
	// Note: velocity will drift after reset due to INAV errors so the tolerance needs to allow for this
	const Vector3f estimated_velocity = _ekf->getVelocity();
	EXPECT_TRUE(isEqual(estimated_velocity, simulated_velocity, 0.01f));

	// AND: the reset in velocity should be saved correctly
	reset_logging_checker.capturePostResetState();
	EXPECT_TRUE(reset_logging_checker.isHorizontalVelocityResetCounterIncreasedBy(1));
	EXPECT_TRUE(reset_logging_checker.isVerticalVelocityResetCounterIncreasedBy(1));
	EXPECT_TRUE(reset_logging_checker.isVelocityDeltaLoggedCorrectly(0.01f));
}

TEST_F(EkfExternalVisionTest, visionVelocityResetWithAlignment)
{
	_sensor_simulator.runSeconds(_tilt_align_time);
	ResetLoggingChecker reset_logging_checker(_ekf);
	reset_logging_checker.capturePreResetState();
	// GIVEN: Drone is pointing north, and we use mag (ROTATE_EV)
	//        Heading of drone in EKF frame is 0°

	// WHEN: Vision frame is rotate +90°. The reported heading is -90°
	Quatf vision_to_ekf(Eulerf(0.0f, 0.0f, math::radians(-90.0f)));
	_sensor_simulator._vio.setOrientation(vision_to_ekf.inversed());

	const Vector3f simulated_velocity_in_vision_frame(0.3f, -1.0f, 0.4f);
	const Vector3f simulated_velocity_in_ekf_frame =
		Dcmf(vision_to_ekf) * simulated_velocity_in_vision_frame;
	_sensor_simulator._vio.setVelocity(simulated_velocity_in_vision_frame);
	_ekf_wrapper.enableExternalVisionVelocityFusion();
	_sensor_simulator.startExternalVision();
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runMicroseconds(2e5);

	// THEN: a reset to Vision velocity should be done
	const Vector3f estimated_velocity_in_ekf_frame = _ekf->getVelocity();
	EXPECT_TRUE(isEqual(estimated_velocity_in_ekf_frame, simulated_velocity_in_ekf_frame, 0.01f));
	// And: the frame offset should be estimated correctly
	// Quatf estimatedExternalVisionFrameOffset = _ekf->getVisionAlignmentQuaternion();
	// EXPECT_TRUE(matrix::isEqual(vision_to_ekf.canonical(),
	// 			    estimatedExternalVisionFrameOffset.canonical()));

	// AND: the reset in velocity should be saved correctly
	reset_logging_checker.capturePostResetState();
	EXPECT_TRUE(reset_logging_checker.isHorizontalVelocityResetCounterIncreasedBy(1));
	EXPECT_TRUE(reset_logging_checker.isVerticalVelocityResetCounterIncreasedBy(1));
	EXPECT_TRUE(reset_logging_checker.isVelocityDeltaLoggedCorrectly(0.01f));
}

TEST_F(EkfExternalVisionTest, visionHorizontalPositionReset)
{
	_sensor_simulator.runSeconds(_tilt_align_time);
	const Vector3f simulated_position(8.3f, -1.0f, 0.0f);

	_sensor_simulator._vio.setPosition(simulated_position);
	_sensor_simulator._vio.setPositionFrameToLocalNED();
	_ekf_wrapper.enableExternalVisionPositionFusion();
	_sensor_simulator.startExternalVision();
	_sensor_simulator.runMicroseconds(2e5);

	// THEN: a reset to Vision velocity should be done
	const Vector3f estimated_position = _ekf->getPosition();
	EXPECT_TRUE(isEqual(estimated_position, simulated_position, 1e-5f));
}

TEST_F(EkfExternalVisionTest, visionHorizontalPositionResetWithAlignment)
{
	_sensor_simulator.runSeconds(_tilt_align_time);
	// GIVEN: Drone is pointing north, and we use mag (ROTATE_EV)
	//        Heading of drone in EKF frame is 0°

	// WHEN: Vision frame is rotate +90°. The reported heading is -90°
	Quatf vision_to_ekf(Eulerf(0.0f, 0.0f, math::radians(-90.0f)));
	_sensor_simulator._vio.setOrientation(vision_to_ekf.inversed());

	const Vector3f simulated_position_in_vision_frame(8.3f, -1.0f, 0.0f);
	const Vector3f simulated_position_in_ekf_frame =
		Dcmf(vision_to_ekf) * simulated_position_in_vision_frame;
	_sensor_simulator._vio.setPosition(simulated_position_in_vision_frame);
	_ekf_wrapper.enableExternalVisionPositionFusion();
	_sensor_simulator.startExternalVision();
	_sensor_simulator.runMicroseconds(2e5);

	// THEN: a reset to Vision velocity should be done
	const Vector3f estimated_position_in_ekf_frame = _ekf->getPosition();
	EXPECT_TRUE(isEqual(estimated_position_in_ekf_frame, simulated_position_in_ekf_frame, 1e-2f));
}

TEST_F(EkfExternalVisionTest, visionVarianceCheck)
{
	_sensor_simulator.runSeconds(_tilt_align_time);
	const Vector3f velVar_init = _ekf->getVelocityVariance();
	EXPECT_NEAR(velVar_init(0), velVar_init(1), 0.0001);

	_sensor_simulator._vio.setVelocityVariance(Vector3f{2.0f, 0.01f, 0.01f});
	_ekf_wrapper.enableExternalVisionVelocityFusion();
	_sensor_simulator.startExternalVision();
	_sensor_simulator.runSeconds(4);

	const Vector3f velVar_new = _ekf->getVelocityVariance();
	EXPECT_TRUE(velVar_new(0) > velVar_new(1));
}

TEST_F(EkfExternalVisionTest, visionAlignment)
{
	_sensor_simulator.runSeconds(_tilt_align_time);
	// GIVEN: Drone is pointing north, and we use mag (ROTATE_EV)
	//        Heading of drone in EKF frame is 0°

	// WHEN: Vision frame is rotate +90°. The reported heading is -90°
	Quatf externalVisionFrameOffset(Eulerf(0.0f, 0.0f, math::radians(90.0f)));
	_sensor_simulator._vio.setOrientation(externalVisionFrameOffset.inversed());

	// Simulate high uncertainty on vision x axis which is in this case
	// the y EKF frame axis
	_sensor_simulator._vio.setVelocityVariance(Vector3f{2.0f, 0.01f, 0.01f});
	_ekf_wrapper.enableExternalVisionVelocityFusion();
	_sensor_simulator.startExternalVision();

	const Vector3f velVar_init = _ekf->getVelocityVariance();
	EXPECT_NEAR(velVar_init(0), velVar_init(1), 0.0001);

	_sensor_simulator.runSeconds(4);

	// THEN: velocity uncertainty in y should be bigger
	const Vector3f velVar_new = _ekf->getVelocityVariance();
	EXPECT_TRUE(velVar_new(1) > velVar_new(0));

	// THEN: the frame offset should be estimated correctly
	// Quatf estimatedExternalVisionFrameOffset = _ekf->getVisionAlignmentQuaternion();
	// EXPECT_TRUE(matrix::isEqual(externalVisionFrameOffset.canonical(),
	// 			    estimatedExternalVisionFrameOffset.canonical()));
}

TEST_F(EkfExternalVisionTest, velocityFrameBody)
{
	_ekf_wrapper.setMagFuseTypeNone();
	_sensor_simulator.runSeconds(_tilt_align_time);
	_ekf->set_vehicle_at_rest(false);

	float yaw_var0 = _ekf->getYawVar();

	const Vector3f vel_cov_body(2.0f, 0.01f, 0.01f);
	const Vector3f vel_body(1.0f, 0.0f, 0.0f);
	_sensor_simulator._vio.setVelocityFrameToBody();
	_sensor_simulator._vio.setVelocityVariance(vel_cov_body);
	_sensor_simulator._vio.setVelocity(vel_body);
	_ekf_wrapper.enableExternalVisionVelocityFusion();
	_sensor_simulator.startExternalVision();
	_sensor_simulator.runSeconds(4);

	const Vector3f vel_var = _ekf->getVelocityVariance();
	EXPECT_TRUE(yaw_var0 < _ekf->getYawVar());
	EXPECT_TRUE(vel_var(1) < vel_var(0));
}

TEST_F(EkfExternalVisionTest, velocityFrameLocal)
{
	// GIVEN: Drone is turned 90 degrees
	const Quatf quat_sim(Eulerf(0.0f, 0.0f, math::radians(90.0f)));
	_sensor_simulator.simulateOrientation(quat_sim);
	_sensor_simulator.runSeconds(_tilt_align_time);

	// Without any measurement x and y velocity variance are close
	const Vector3f velVar_init = _ekf->getVelocityVariance();
	EXPECT_NEAR(velVar_init(0), velVar_init(1), 0.0001);

	// WHEN: measurement is given in LOCAL-FRAME and
	//       x variance is bigger than y variance
	_sensor_simulator._vio.setVelocityFrameToLocalNED();

	const Vector3f vel_cov_earth{2.f, 0.01f, 0.01f};
	const Vector3f vel_earth(1.0f, 0.0f, 0.0f);
	_sensor_simulator._vio.setVelocityVariance(vel_cov_earth);
	_sensor_simulator._vio.setVelocity(vel_earth);
	_ekf_wrapper.enableExternalVisionVelocityFusion();
	_sensor_simulator.startExternalVision();
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(4);

	// THEN: Independently on drones heading, velocity variance
	//       along local x axis is expected to be bigger
	const Vector3f velVar_new = _ekf->getVelocityVariance();
	EXPECT_NEAR(velVar_new(0) / velVar_new(1), 30.f, 15.f);

	const Vector3f vel_earth_est = _ekf->getVelocity();
	EXPECT_NEAR(vel_earth_est(0), 1.0f, 0.1f);
	EXPECT_NEAR(vel_earth_est(1), 0.0f, 0.1f);
}

TEST_F(EkfExternalVisionTest, positionFrameLocal)
{
	// GIVEN: Drone is turned 90 degrees
	const Quatf quat_sim(Eulerf(0.0f, 0.0f, math::radians(90.0f)));
	_sensor_simulator.simulateOrientation(quat_sim);
	_sensor_simulator.runSeconds(_tilt_align_time);

	_ekf->set_vehicle_at_rest(false);

	// WHEN: using EV yaw fusion and rotate EV is set
	Quatf vision_to_ekf(Eulerf(0.0f, 0.0f, 0.f));
	_sensor_simulator._vio.setOrientation(vision_to_ekf.inversed());
	_ekf_wrapper.enableExternalVisionHeadingFusion(); // EV_YAW

	// AND WHEN: using EV position aiding
	const Vector3f pos_var_earth(0.01f, 0.01f, 0.01f);
	Vector3f pos_earth(0.0f, 0.0f, 0.0f);
	_sensor_simulator._vio.setPositionVariance(pos_var_earth);
	_sensor_simulator._vio.setPosition(pos_earth);
	_ekf_wrapper.enableExternalVisionPositionFusion(); // EV_POS
	_sensor_simulator.startExternalVision();
	_sensor_simulator.runSeconds(4);

	// THEN: the fusions should start and the position should not drift
	EXPECT_TRUE(_ekf_wrapper.isIntendingExternalVisionHeadingFusion());
	Vector3f pos_earth_est = _ekf->getPosition();
	EXPECT_NEAR(pos_earth_est(0), pos_earth(0), 0.01f);
	EXPECT_NEAR(pos_earth_est(1), pos_earth(1), 0.01f);

	// WHEN: the measurement in EV FRD frame changes
	pos_earth = Vector3f(0.3f, 0.0f, 0.0f);
	_sensor_simulator._vio.setPosition(pos_earth);

	_sensor_simulator.runSeconds(12);

	// THEN: the position should converge to the EV position
	// Note that the estimate is now in the EV frame because it is
	// the reference frame
	pos_earth_est = _ekf->getPosition();
	EXPECT_NEAR(pos_earth_est(0), pos_earth(0), 0.1f);
	EXPECT_NEAR(pos_earth_est(1), pos_earth(1), 0.1f);
}

TEST_F(EkfExternalVisionTest, localFrdVelocityOrientationVariance)
{
	_sensor_simulator.runSeconds(_tilt_align_time);
	_ekf->set_vehicle_at_rest(false);
	_ekf->set_in_air_status(true);

	// The vehicle faces north and the vision X axis points east.
	auto sample = _sensor_simulator._vio.dataAtRest();
	sample.quat = Quatf(Eulerf(0.f, 0.f, math::radians(-90.f)));
	sample.vel = Vector3f(4.f, 0.f, 0.f);
	sample.velocity_var.setAll(0.04f);
	sample.orientation_var = Vector3f(0.01f, 0.0025f, 0.04f);
	_sensor_simulator._vio.setData(sample);
	_ekf_wrapper.enableExternalVisionVelocityFusion();
	_sensor_simulator.startExternalVision();
	_sensor_simulator.runSeconds(1.f);

	ASSERT_TRUE(_ekf_wrapper.isIntendingExternalVisionVelocityFusion());
	const auto &vel = _ekf->aid_src_ev_vel();
	ASSERT_NEAR(vel.observation[1], 4.f, 0.01f);
	// Yaw uncertainty acts across the velocity, roll uncertainty acts down.
	EXPECT_NEAR(vel.observation_variance[0], 0.04f + 16.f * 0.04f, 0.001f);
	EXPECT_NEAR(vel.observation_variance[1], 0.04f, 0.001f);
	EXPECT_NEAR(vel.observation_variance[2], 0.04f + 16.f * 0.01f, 0.001f);
}

TEST_F(EkfExternalVisionTest, localFrdPositionOrientationVariance)
{
	_sensor_simulator.runSeconds(_tilt_align_time);
	_ekf_wrapper.setExternalVisionHeightRef();
	_ekf_wrapper.enableExternalVisionHeightFusion();
	_ekf_wrapper.enableExternalVisionPositionFusion();

	// Five metres east of the vision origin, with the vehicle facing north.
	auto sample = _sensor_simulator._vio.dataAtRest();
	sample.quat = Quatf(Eulerf(0.f, 0.f, math::radians(-90.f)));
	sample.pos = Vector3f(5.f, 0.f, 0.f);
	sample.position_var.setAll(0.04f);
	sample.orientation_var = Vector3f(0.01f, 0.0025f, 0.04f);
	_sensor_simulator._vio.setData(sample);
	_sensor_simulator.startExternalVision();
	_sensor_simulator.runSeconds(1.f);

	ASSERT_TRUE(_ekf_wrapper.isIntendingExternalVisionPositionFusion());
	ASSERT_TRUE(_ekf_wrapper.isIntendingExternalVisionHeightFusion());
	const auto &pos = _ekf->aid_src_ev_pos();
	EXPECT_NEAR(pos.observation_variance[0], 0.04f + 25.f * 0.04f, 0.001f);
	EXPECT_NEAR(pos.observation_variance[1], 0.04f, 0.001f);
	EXPECT_NEAR(_ekf->aid_src_ev_hgt().observation_variance, 0.04f + 25.f * 0.01f, 0.001f);
}

TEST_F(EkfExternalVisionTest, tiltedLocalFrdVelocityVariance)
{
	const Quatf attitude(Eulerf(math::radians(30.f), 0.f, 0.f));
	_sensor_simulator.simulateOrientation(attitude);
	_sensor_simulator.runSeconds(_tilt_align_time);
	_ekf->set_vehicle_at_rest(false);
	_ekf->set_in_air_status(true);

	auto sample = _sensor_simulator._vio.dataAtRest();
	sample.quat = attitude;
	sample.vel = Vector3f(4.f, 0.f, 0.f);
	sample.velocity_var.setAll(0.04f);
	sample.orientation_var = Vector3f(0.01f, 0.0025f, 0.04f);
	_sensor_simulator._vio.setData(sample);
	_ekf_wrapper.enableExternalVisionVelocityFusion();
	_sensor_simulator.startExternalVision();
	_sensor_simulator.runSeconds(1.f);

	ASSERT_TRUE(_ekf_wrapper.isIntendingExternalVisionVelocityFusion());
	const auto &vel = _ekf->aid_src_ev_vel();
	ASSERT_NEAR(vel.observation[0], 4.f, 0.01f);
	// At 30 degrees of roll, the body pitch and yaw axes contribute with squared weights 1/4 and 3/4.
	EXPECT_NEAR(vel.observation_variance[1], 0.04f + 16.f * (0.25f * 0.0025f + 0.75f * 0.04f), 0.001f);
	EXPECT_NEAR(vel.observation_variance[2], 0.04f + 16.f * (0.75f * 0.0025f + 0.25f * 0.04f), 0.001f);
}
