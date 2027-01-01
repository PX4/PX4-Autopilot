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
 * Test the gps fusion
 * @author Kamil Ritz <ka.ritz@hotmail.com>
 */

#include <gtest/gtest.h>
#include "EKF/ekf.h"
#include "sensor_simulator/sensor_simulator.h"
#include "sensor_simulator/ekf_wrapper.h"
#include "test_helper/reset_logging_checker.h"

class EkfGpsTest : public ::testing::Test
{
public:

	EkfGpsTest(): ::testing::Test(),
		_ekf{std::make_shared<Ekf>()},
		_sensor_simulator(_ekf),
		_ekf_wrapper(_ekf) {};

	std::shared_ptr<Ekf> _ekf;
	SensorSimulator _sensor_simulator;
	EkfWrapper _ekf_wrapper;

	// Setup the Ekf with synthetic measurements
	void SetUp() override
	{
		// run briefly to init, then manually set in air and at rest (default for a real vehicle)
		_ekf->init(0);
		_sensor_simulator.runSeconds(0.1);
		_ekf->set_in_air_status(false);
		_ekf->set_vehicle_at_rest(true);

		_sensor_simulator.runSeconds(2);
		_ekf_wrapper.enableGpsFusion();
		_sensor_simulator.startGps();
		_sensor_simulator.runSeconds(11);
	}

	// Use this method to clean up any memory, network etc. after each test
	void TearDown() override
	{
	}
};

TEST_F(EkfGpsTest, gpsTimeout)
{
	// GIVEN:EKF that fuses GPS
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());

	// In air the simplified checks are used which do not include satellite count
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);

	// WHEN: the number of satellites drops below the minimum
	_sensor_simulator._gps.setNumberOfSatellites(3);

	// THEN: the GNSS fusion does not stop because other metrics are good enough
	_sensor_simulator.runSeconds(8);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());

	// WHEN: the fix type drops
	_sensor_simulator._gps.setFixType(0);

	// THEN: the GNSS fusion stops after some time
	_sensor_simulator.runSeconds(8);
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsFusion());

	// BUT WHEN: the fix type is good again
	_sensor_simulator._gps.setFixType(3);

	// THEN: the GNSS fusion restarts
	_sensor_simulator.runSeconds(6);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
}

TEST_F(EkfGpsTest, gnssRestartWithoutWaitAfterFusionStop)
{
	// GIVEN: an EKF fusing GNSS in flight
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(1);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());

	// WHEN: fusion stops while the GNSS checks keep passing, and is allowed again right away
	_ekf_wrapper.disableGpsFusion();
	_sensor_simulator.runSeconds(0.2);
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsFusion());
	_ekf_wrapper.enableGpsFusion();

	// THEN: fusion restarts with the next samples, as they already passed the checks for GNSS_REQ_TIME
	_sensor_simulator.runSeconds(0.5);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
}

TEST_F(EkfGpsTest, gnssStrictChecksWhileParked)
{
	// GIVEN: a disarmed vehicle on the ground fusing GNSS
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());

	// WHEN: the number of satellites drops below the minimum
	_sensor_simulator._gps.setNumberOfSatellites(3);

	// THEN: the strict checks fail and the GNSS fusion stops
	_sensor_simulator.runSeconds(10);
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsFusion());
}

TEST_F(EkfGpsTest, gnssSimplifiedChecksWhenArmedOnGround)
{
	// GIVEN: a vehicle that armed with a healthy GNSS but has not taken off yet
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
	_ekf->set_armed_status(true);
	_sensor_simulator.runSeconds(1);

	// WHEN: the number of satellites drops below the minimum
	_sensor_simulator._gps.setNumberOfSatellites(3);

	// THEN: the simplified checks are used and the GNSS fusion continues
	_sensor_simulator.runSeconds(10);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
}

TEST_F(EkfGpsTest, gpsFixLoss)
{
	// GIVEN:EKF that fuses GPS
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());

	// WHEN: the fix is loss
	_sensor_simulator._gps.setFixType(0);

	// THEN: after dead-reconing for a couple of seconds, the local position gets invalidated
	_sensor_simulator.runSeconds(6);
	EXPECT_TRUE(_ekf->control_status_flags().inertial_dead_reckoning);
	EXPECT_FALSE(_ekf->isLocalHorizontalPositionValid());

	// The control logic takes a bit more time to deactivate the GNSS fusion completely
	_sensor_simulator.runSeconds(5);
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsFusion());
}

TEST_F(EkfGpsTest, resetToGpsVelocity)
{
	ResetLoggingChecker reset_logging_checker(_ekf);
	// GIVEN:EKF that fuses GPS
	// and has gps checks already passed

	// WHEN: stopping GPS fusion
	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(11);

	reset_logging_checker.capturePreResetState();

	// AND: simulate constant velocity gps samples for short time
	_sensor_simulator.startGps();
	const Vector3f simulated_velocity(10.5f, 1.0f, -5.3f);
	_sensor_simulator._gps.setVelocity(simulated_velocity);
	const uint64_t dt_us = 1e5;
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(simulated_velocity) * dt_us * 1e-6);
	_sensor_simulator._gps.stepHeightByMeters(simulated_velocity(2) * dt_us * 1e-6f);

	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(1.11); // required to pass the checks
	_sensor_simulator.runMicroseconds(dt_us);

	// THEN: a reset to GPS velocity should be done
	const Vector3f estimated_velocity = _ekf->getVelocity();
	EXPECT_NEAR(estimated_velocity(0), simulated_velocity(0), 1e-3f);
	EXPECT_NEAR(estimated_velocity(1), simulated_velocity(1), 1e-3f);
	EXPECT_NEAR(estimated_velocity(2), simulated_velocity(2), 1e-3f);

	// AND: the reset in velocity should be saved correctly
	reset_logging_checker.capturePostResetState();
	EXPECT_TRUE(reset_logging_checker.isHorizontalVelocityResetCounterIncreasedBy(1));
	EXPECT_TRUE(reset_logging_checker.isVerticalVelocityResetCounterIncreasedBy(1));
	EXPECT_TRUE(reset_logging_checker.isVelocityDeltaLoggedCorrectly(1e-2f));
}

TEST_F(EkfGpsTest, resetToGpsPosition)
{
	// GIVEN:EKF that fuses GPS
	// and has gps checks already passed
	const Vector3f previous_position = _ekf->getPosition();

	// WHEN: stopping GPS fusion
	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(11);

	// AND: simulate jump in position
	_sensor_simulator.startGps();
	const Vector3f simulated_position_change(20.0f, -1.0f, 0.f);
	_sensor_simulator._gps.stepHorizontalPositionByMeters(
		Vector2f(simulated_position_change));
	_sensor_simulator.runSeconds(11);

	// THEN: a reset to the new GPS position should be done
	const Vector3f estimated_position = _ekf->getPosition();
	EXPECT_TRUE(isEqual(estimated_position,
			    previous_position + simulated_position_change, 1e-2f));
}

TEST_F(EkfGpsTest, receiverChangeResetsPosition)
{
	// GIVEN: EKF that fuses GNSS position, with GNSS as the height reference
	_ekf_wrapper.setGpsHeightRef();
	_ekf_wrapper.enableGpsHeightFusion();
	_sensor_simulator.runSeconds(1);

	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::GNSS);

	const Vector3f previous_position = _ekf->getPosition();
	ResetLoggingChecker reset_logging_checker(_ekf);
	reset_logging_checker.capturePreResetState();

	// WHEN: another receiver is selected, which reports an offset position
	gnssSample gps_data = _sensor_simulator._gps.getData();
	gps_data.selection_count++;
	_sensor_simulator._gps.setData(gps_data);

	const Vector3f simulated_position_change(2.f, -1.f, -0.5f);
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(simulated_position_change));
	_sensor_simulator._gps.stepHeightByMeters(-simulated_position_change(2));
	_sensor_simulator.runSeconds(1);

	// THEN: the position is reset once to the new receiver
	reset_logging_checker.capturePostResetState();
	EXPECT_TRUE(reset_logging_checker.isHorizontalPositionResetCounterIncreasedBy(1));
	EXPECT_TRUE(reset_logging_checker.isVerticalPositionResetCounterIncreasedBy(1));
	EXPECT_TRUE(isEqual(_ekf->getPosition(), previous_position + simulated_position_change, 0.1f));
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
}

TEST_F(EkfGpsTest, receiverChangeKeepsBaroHeight)
{
	// GIVEN: EKF that fuses GNSS position and height, with baro as the height reference
	_ekf_wrapper.enableGpsHeightFusion();
	_sensor_simulator.runSeconds(1);

	EXPECT_TRUE(_ekf->getHeightSensorRef() == HeightSensor::BARO);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());

	const float previous_height = _ekf->getPosition()(2);
	const float previous_gnss_hgt_bias = _ekf->getGpsHgtBiasEstimatorStatus().bias;

	// WHEN: another receiver is selected, which reports an offset height
	gnssSample gps_data = _sensor_simulator._gps.getData();
	gps_data.selection_count++;
	_sensor_simulator._gps.setData(gps_data);

	const float simulated_height_change = 2.f;
	_sensor_simulator._gps.stepHeightByMeters(simulated_height_change);
	_sensor_simulator.runSeconds(1);

	// THEN: the height estimate is kept and the offset goes into the GNSS height bias
	EXPECT_NEAR(_ekf->getPosition()(2), previous_height, 0.05f);
	EXPECT_NEAR(_ekf->getGpsHgtBiasEstimatorStatus().bias, previous_gnss_hgt_bias + simulated_height_change, 0.1f);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
}

TEST_F(EkfGpsTest, gpsHgtToBaroFallback)
{
	// GIVEN: EKF that fuses GPS and flow, and in GPS height mode
	_sensor_simulator._flow.setData(_sensor_simulator._flow.dataAtRest());
	_ekf_wrapper.enableFlowFusion();
	_sensor_simulator.startFlow();
	_sensor_simulator.startRangeFinder();

	_ekf_wrapper.enableGpsHeightFusion();

	_sensor_simulator.runSeconds(1);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingFlowFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());

	// WHEN: stopping GPS fusion
	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(11);

	// THEN: the height source should automatically change to baro
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingBaroHeightFusion());
}

TEST_F(EkfGpsTest, gnssHeightOnlyStopsWhenChecksFail)
{
	// GIVEN: GNSS height fusion is active in flight while position and velocity fusion are disabled
	_ekf_wrapper.enableGpsHeightFusion();
	_sensor_simulator.runSeconds(1);
	ASSERT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());

	_ekf_wrapper.disableGpsFusion();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(2);
	ASSERT_FALSE(_ekf_wrapper.isIntendingGpsFusion());
	ASSERT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());

	// WHEN: the receiver fails the in-flight checks for longer than the fusion timeout
	_sensor_simulator._gps.setFixType(2);
	_sensor_simulator.runSeconds(8);

	// THEN: height fusion stops instead of staying latched on a receiver whose samples are skipped
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());
}

TEST_F(EkfGpsTest, altitudeDrift)
{
	// GIVEN: a drifting GNSS altitude
	const float dt = 0.2f;
	const float height_rate = 0.15f;
	const float duration = 80.f;

	// WHEN: running on ground
	for (int i = 0; i < (duration / dt); i++) {
		_sensor_simulator._gps.stepHeightByMeters(height_rate * dt);
		_sensor_simulator.runSeconds(dt);
	}

	float baro_innov = _ekf->aid_src_baro_hgt().innovation;
	BiasEstimator::status status = _ekf->getBaroBiasEstimatorStatus();

	printf("baro innov = %f\n", (double)baro_innov);
	printf("bias: %f, innov bias = %f\n", (double)status.bias, (double)status.innov);

	// THEN: the baro and local position should follow it
	EXPECT_LT(fabsf(baro_innov), 0.1f);
}

TEST_F(EkfGpsTest, gnssJumpDetectionDRMode)
{
	// Dead-reckoning mode allows the EKF to reject GNSS data if another source
	// of horizontal aiding is used (e.g.: airspped)
	_ekf_wrapper.setGnssDeadReckonMode();
	_ekf_wrapper.enableGpsHeightFusion();

	// GIVEN:EKF that fuses GNSS and airspeed
	const Vector3f previous_position = _ekf->getPosition();
	const Vector3f simulated_velocity_earth(1.f, 0.5f, 0.0f);
	const Vector2f airspeed_body(15.f, 0.0f);
	_sensor_simulator._gps.setVelocity(simulated_velocity_earth);

	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_ekf->set_is_fixed_wing(true);

	_sensor_simulator.startAirspeedSensor();
	_sensor_simulator._airspeed.setData(airspeed_body(0), airspeed_body(0));
	_sensor_simulator.runSeconds(1);

	EXPECT_TRUE(_ekf_wrapper.isWindVelocityEstimated());

	// AND: simulate jump in position
	const Vector3f simulated_position_change(500.0f, -1.0f, 0.f);
	_sensor_simulator._gps.stepHorizontalPositionByMeters(
		Vector2f(simulated_position_change));
	_sensor_simulator.runSeconds(15);

	// THEN: the GNSS jump should trigger the fault detection
	// and stop the fusion (including height and velocity)
	const Vector3f estimated_position = _ekf->getPosition();
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsFusion());
	EXPECT_TRUE(_ekf_wrapper.isGnssFaultDetected());

	// The position is obtained through dead-reckoning
	EXPECT_TRUE(isEqual(estimated_position,
			    previous_position, 25.f));

	// BUT WHEN: the position data goes back to normal
	_sensor_simulator._gps.stepHorizontalPositionByMeters(
		-Vector2f(simulated_position_change) + Vector2f(20.f, 10.f));
	_sensor_simulator.runSeconds(1);

	// THEN: the fault is cleared an dfusion restarts
	EXPECT_FALSE(_ekf_wrapper.isGnssFaultDetected());
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
}

TEST_F(EkfGpsTest, gnssIntermittentSaccFailureDisablesFusion)
{
	// GIVEN: EKF that fuses GPS on the ground after passing the initial checks
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());

	// WHEN: speed accuracy fails most of the time but briefly passes 1 sample every 2s.
	// Each good sample passes runInitialFixChecks() but run() still returns false because
	// the last failure is too recent (min_health_time_us = 10s not satisfied).
	// The fusion must therefore never actually fuse any data.
	const float bad_sacc = 5.0f;   // fails the checks' req_sacc (1.0 m/s in the simulator)
	const float good_sacc = 0.2f;  // passes it

	for (int i = 0; i < 4; i++) {
		gnssSample gps_data = _sensor_simulator._gps.getData();
		gps_data.sacc = bad_sacc;
		_sensor_simulator._gps.setData(gps_data);
		_sensor_simulator.runSeconds(1.8f);

		gps_data = _sensor_simulator._gps.getData();
		gps_data.sacc = good_sacc;
		_sensor_simulator._gps.setData(gps_data);
		_sensor_simulator.runSeconds(0.2f);  // 1 GPS sample at 5 Hz
	}

	// THEN: GNSS fusion must be disabled because the checks never truly pass
	// and reset_timeout_max was exceeded since the last real pass.
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsFusion());
}

TEST_F(EkfGpsTest, velocityAboveLimitIsNotFused)
{
	// GIVEN: an airborne EKF that fuses GPS with the optional quality checks disabled
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator._gps.setCheckMask(0);

	// WHEN: the receiver reports a velocity above EKF2_VEL_LIM (100 m/s by default)
	_sensor_simulator._gps.setVelocity(Vector3f(150.f, 0.f, 0.f));
	_sensor_simulator.runSeconds(1);

	// THEN: the samples are skipped, nothing is fused while the fusion is still intended
	const uint64_t time_last_vel_fuse = _ekf->aid_src_gnss_vel().time_last_fuse;
	const uint64_t time_last_pos_fuse = _ekf->aid_src_gnss_pos().time_last_fuse;
	_sensor_simulator.runSeconds(1);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
	EXPECT_EQ(_ekf->aid_src_gnss_vel().time_last_fuse, time_last_vel_fuse);
	EXPECT_EQ(_ekf->aid_src_gnss_pos().time_last_fuse, time_last_pos_fuse);

	// AND: the GNSS fusion stops once samples have been skipped for longer than the timeout
	_sensor_simulator.runSeconds(6);
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsFusion());

	// AND: valid samples restart the fusion
	_sensor_simulator._gps.setVelocity(Vector3f{});
	_sensor_simulator.runSeconds(5);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
}

TEST_F(EkfGpsTest, invalidVelocityIsSkipped)
{
	// GIVEN: an airborne EKF that fuses GPS with the optional quality checks disabled
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator._gps.setCheckMask(0);
	const float velocity_limit = _ekf->getParamHandle()->ekf2_vel_lim;
	const Vector3f invalid_velocities[] {
		{velocity_limit + 1.f, 0.f, 0.f},
		{0.f, -velocity_limit - 1.f, 0.f},
		{0.f, 0.f, velocity_limit + 1.f},
		{0.f, 0.f, -velocity_limit - 1.f},
		{NAN, 0.f, 0.f},
		{0.f, INFINITY, 0.f},
		{0.f, 0.f, -INFINITY},
	};

	for (const Vector3f &velocity : invalid_velocities) {
		ASSERT_TRUE(_ekf_wrapper.isIntendingGpsFusion());

		// WHEN: the receiver reports an over-limit or non-finite velocity for longer than the fusion timeout
		_sensor_simulator._gps.setVelocity(velocity);
		_sensor_simulator.runSeconds(1); // the valid samples still in the buffer get fused
		const uint64_t time_last_vel_fuse = _ekf->aid_src_gnss_vel().time_last_fuse;
		const uint64_t time_last_pos_fuse = _ekf->aid_src_gnss_pos().time_last_fuse;
		_sensor_simulator.runSeconds(7);

		// THEN: nothing was fused and the fusion stopped instead of resetting to the sample
		EXPECT_EQ(_ekf->aid_src_gnss_vel().time_last_fuse, time_last_vel_fuse);
		EXPECT_EQ(_ekf->aid_src_gnss_pos().time_last_fuse, time_last_pos_fuse);
		EXPECT_FALSE(_ekf_wrapper.isIntendingGpsFusion());

		// AND: valid samples restart it
		_sensor_simulator._gps.setVelocity(Vector3f{});
		_sensor_simulator.runSeconds(5);
		EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
	}
}

TEST_F(EkfGpsTest, velocityAtLimitIsNotSkipped)
{
	// GIVEN: an airborne EKF that fuses GPS
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	const float velocity_limit = _ekf->getParamHandle()->ekf2_vel_lim;

	// WHEN: every component of the reported velocity sits exactly at EKF2_VEL_LIM for longer than the fusion timeout
	_sensor_simulator._gps.setVelocity(Vector3f(velocity_limit, -velocity_limit, velocity_limit));
	_sensor_simulator.runSeconds(1);
	const uint64_t time_last_vel_fuse = _ekf->aid_src_gnss_vel().time_last_fuse;
	_sensor_simulator.runSeconds(7);

	// THEN: the velocity state can hold it, so the samples reach the fusion: the innovation failure resets to the
	// sample instead of the skip timeout stopping the fusion
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
	EXPECT_GT(_ekf->aid_src_gnss_vel().time_last_fuse, time_last_vel_fuse);
}

class EkfGnssStepTest : public EkfGpsTest
{
public:
	// Fly with a tightly tuned RTK fixed solution, the regime in which an ambiguity resolution step
	// falls outside the innovation gate
	void flyWithRtkFixed(bool compensate_steps)
	{
		parameters *params = _ekf->getParamHandle();
		params->ekf2_gps_stp_en = compensate_steps ? 1 : 0;
		params->ekf2_gps_p_noise = 0.02f;

		_sensor_simulator._gps.setFixType(6);
		gnssSample gps_data = _sensor_simulator._gps.getData();
		gps_data.hacc = 0.02f;
		gps_data.vacc = 0.03f;
		gps_data.sacc = 0.05f;
		_sensor_simulator._gps.setData(gps_data);

		_ekf->set_in_air_status(true);
		_ekf->set_vehicle_at_rest(false);
		_sensor_simulator.runSeconds(5);
	}

	// An RTK fixed to float transition that steps the reported position
	void degradeToRtkFloatWithStep(const Vector2f &step_ne)
	{
		_sensor_simulator._gps.setFixType(5);
		_sensor_simulator._gps.stepHorizontalPositionByMeters(step_ne);
		_sensor_simulator.runSeconds(1);
	}

	void useGnssHeight()
	{
		_ekf_wrapper.setGpsHeightRef();
		_ekf_wrapper.enableGpsHeightFusion();
	}
};

TEST_F(EkfGnssStepTest, disabledByDefault)
{
	// GIVEN: an airborne vehicle fusing an RTK fixed solution with the compensation disabled
	flyWithRtkFixed(false);

	// WHEN: the reported position steps
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(0.6f, 0.f));
	_sensor_simulator.runSeconds(1);

	// THEN: no offset is latched and the sample is rejected as before
	EXPECT_FLOAT_EQ(_ekf->gnssPosOffset()(0), 0.f);
	EXPECT_TRUE(_ekf->aid_src_gnss_pos().innovation_rejected);
}

TEST_F(EkfGnssStepTest, stepWithoutFixTypeChangeIsCompensated)
{
	// GIVEN: an airborne vehicle with step compensation enabled
	flyWithRtkFixed(true);
	const Vector3f position_before = _ekf->getPosition();
	ResetLoggingChecker reset_logging_checker(_ekf);
	reset_logging_checker.capturePreResetState();

	// WHEN: the reported position steps without the fix type changing
	const float step_m = 0.6f;
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(step_m, 0.f));
	_sensor_simulator.runSeconds(1);

	// THEN: the Doppler velocity disagreement identifies the step and it is latched as an offset
	EXPECT_NEAR(_ekf->gnssPosOffset()(0), step_m, 0.1f);
	EXPECT_FALSE(_ekf->aid_src_gnss_pos().innovation_rejected);

	// AND: the estimated position does not follow the step, without needing a reset
	EXPECT_NEAR(_ekf->getPosition()(0), position_before(0), 0.1f);
	reset_logging_checker.capturePostResetState();
	EXPECT_TRUE(reset_logging_checker.isHorizontalPositionResetCounterIncreasedBy(0));

	// AND: the GNSS keeps aiding afterwards
	_sensor_simulator.runSeconds(10);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
	EXPECT_NEAR(_ekf->getPosition()(0), position_before(0), 0.1f);
}

TEST_F(EkfGnssStepTest, heightStepIsCompensated)
{
	// GIVEN: an airborne vehicle also fusing the RTK fixed height
	useGnssHeight();
	flyWithRtkFixed(true);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	const float altitude_before = _ekf->getPosition()(2);

	// WHEN: the reported altitude steps
	const float step_m = 1.f;
	_sensor_simulator._gps.stepHeightByMeters(step_m);
	_sensor_simulator.runSeconds(1);

	// THEN: the step is latched as a height offset and the estimated height does not follow it
	EXPECT_NEAR(_ekf->gnssHgtOffset(), step_m, 0.2f);
	EXPECT_FALSE(_ekf->aid_src_gnss_hgt().innovation_rejected);
	EXPECT_NEAR(_ekf->getPosition()(2), altitude_before, 0.2f);
}

TEST_F(EkfGnssStepTest, stepOntoAFixFromALooseSolutionIsCompensated)
{
	// GIVEN: an airborne vehicle with step compensation on an RTK float solution
	flyWithRtkFixed(true);
	_sensor_simulator._gps.setFixType(5);
	gnssSample gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.3f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(2);
	const Vector3f position_before = _ekf->getPosition();

	// WHEN: the solution fixes and steps, while the previous sample still reports the float accuracy
	_sensor_simulator._gps.setFixType(6);
	gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.02f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(0.6f, 0.f));
	_sensor_simulator.runSeconds(1);

	// THEN: the step is compensated, the reported accuracy does not describe the change from one
	// sample to the next
	EXPECT_NEAR(_ekf->gnssPosOffset()(0), 0.6f, 0.1f);
	EXPECT_NEAR(_ekf->getPosition()(0), position_before(0), 0.1f);
}

TEST_F(EkfGnssStepTest, heightOffsetIsKeptOverAShortGnssGap)
{
	// GIVEN: an airborne vehicle using the GNSS height that holds a height offset
	useGnssHeight();
	flyWithRtkFixed(true);
	_sensor_simulator._gps.stepHeightByMeters(1.f);
	_sensor_simulator.runSeconds(1);
	EXPECT_NEAR(_ekf->gnssHgtOffset(), 1.f, 0.1f);
	const float altitude_before = _ekf->getPosition()(2);

	// WHEN: the GNSS data stops for long enough to stop the height fusion, but not the GNSS fusion
	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(2);
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());
	_sensor_simulator.startGps();
	_sensor_simulator.runSeconds(2);

	// THEN: the height fusion restarts with the offset instead of resetting onto the stepped height
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_NEAR(_ekf->gnssHgtOffset(), 1.f, 0.1f);
	EXPECT_NEAR(_ekf->getPosition()(2), altitude_before, 0.2f);
}

TEST_F(EkfGnssStepTest, motionTheVelocityExplainsIsNotAStep)
{
	// GIVEN: an airborne vehicle with step compensation enabled
	flyWithRtkFixed(true);

	// WHEN: the vehicle accelerates and the reported position moves at a rate the reported velocity
	// accounts for
	for (float speed = 0.5f; speed <= 3.f; speed += 0.5f) {
		const Vector3f velocity(speed, 0.f, 0.f);
		_sensor_simulator._gps.setVelocity(velocity);
		_sensor_simulator._gps.setPositionRateNED(velocity);
		_sensor_simulator.runSeconds(0.4f);
	}

	_sensor_simulator.runSeconds(5);

	// THEN: real motion is not mistaken for a solution step
	EXPECT_FLOAT_EQ(_ekf->gnssPosOffset()(0), 0.f);
	EXPECT_FLOAT_EQ(_ekf->gnssHgtOffset(), 0.f);
}

TEST_F(EkfGnssStepTest, aStepOntoABetterFixAccumulatesIntoTheOffset)
{
	// GIVEN: an airborne vehicle holding an offset
	flyWithRtkFixed(true);
	degradeToRtkFloatWithStep(Vector2f(0.6f, 0.f));
	const Vector3f position_before = _ekf->getPosition();

	// WHEN: the fix type improves again, with another step
	_sensor_simulator._gps.setFixType(6);
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(-0.4f, 0.f));
	_sensor_simulator.runSeconds(1);

	// THEN: the steps accumulate into the offset and the estimate stays put
	EXPECT_NEAR(_ekf->gnssPosOffset()(0), 0.2f, 0.1f);
	EXPECT_NEAR(_ekf->getPosition()(0), position_before(0), 0.1f);
}

TEST_F(EkfGnssStepTest, accumulatedOffsetIsLimited)
{
	// GIVEN: an airborne vehicle that has already stepped most of the way to the offset limit
	flyWithRtkFixed(true);
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(4.f, 0.f));
	_sensor_simulator.runSeconds(1);
	EXPECT_NEAR(_ekf->gnssPosOffset()(0), 4.f, 0.1f);

	// WHEN: another step would take the accumulated offset past EKF2_GPS_OFF_MAX
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(2.f, 0.f));
	_sensor_simulator.runSeconds(1);

	// THEN: it is treated as a fault and left to the normal innovation gate
	EXPECT_NEAR(_ekf->gnssPosOffset()(0), 4.f, 0.1f);
	EXPECT_TRUE(_ekf->aid_src_gnss_pos().innovation_rejected);
}

TEST_F(EkfGnssStepTest, aReceiverThatKeepsSteppingStillReachesTheAidingTimeout)
{
	// GIVEN: an airborne vehicle with step compensation enabled
	flyWithRtkFixed(true);
	ResetLoggingChecker reset_logging_checker(_ekf);
	reset_logging_checker.capturePreResetState();

	// WHEN: the receiver walks away in repeated steps, past the offset limit
	for (int i = 0; i < 8; i++) {
		_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(1.f, 0.f));
		_sensor_simulator.runSeconds(1);
	}

	// THEN: compensation stops at the limit rather than following the receiver indefinitely
	EXPECT_LE(_ekf->gnssPosOffset().norm(), 5.f);

	// AND: the existing aiding timeout and reset still recover, this feature only ever defers to it
	_sensor_simulator.runSeconds(20);
	reset_logging_checker.capturePostResetState();
	EXPECT_TRUE(reset_logging_checker.isHorizontalPositionResetCounterIncreasedBy(1));
}

TEST_F(EkfGnssStepTest, receiverChangeIsNotAStep)
{
	// GIVEN: an airborne vehicle with step compensation enabled
	flyWithRtkFixed(true);
	ResetLoggingChecker reset_logging_checker(_ekf);
	reset_logging_checker.capturePreResetState();

	// WHEN: another receiver is selected, which reports an offset position
	gnssSample gps_data = _sensor_simulator._gps.getData();
	gps_data.selection_count++;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(0.6f, 0.f));
	_sensor_simulator.runSeconds(1);

	// THEN: the position control's receiver change reset handles it, nothing is latched as a step
	EXPECT_FLOAT_EQ(_ekf->gnssPosOffset()(0), 0.f);
	reset_logging_checker.capturePostResetState();
	EXPECT_TRUE(reset_logging_checker.isHorizontalPositionResetCounterIncreasedBy(1));
}

TEST_F(EkfGnssStepTest, receiverChangeClearsTheOffset)
{
	// GIVEN: an airborne vehicle holding an offset
	flyWithRtkFixed(true);
	degradeToRtkFloatWithStep(Vector2f(0.6f, 0.f));
	EXPECT_GT(fabsf(_ekf->gnssPosOffset()(0)), 0.f);

	// WHEN: another receiver is selected
	gnssSample gps_data = _sensor_simulator._gps.getData();
	gps_data.selection_count++;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(1);

	// THEN: the offset, referenced to the previous receiver's solution, is dropped
	EXPECT_FLOAT_EQ(_ekf->gnssPosOffset()(0), 0.f);
	EXPECT_FALSE(_ekf->aid_src_gnss_pos().innovation_rejected);
}

TEST_F(EkfGnssStepTest, offsetIsClearedWhenGnssFusionStops)
{
	// GIVEN: an airborne vehicle holding an offset
	flyWithRtkFixed(true);
	degradeToRtkFloatWithStep(Vector2f(0.6f, 0.f));
	EXPECT_GT(fabsf(_ekf->gnssPosOffset()(0)), 0.f);

	// WHEN: the GNSS stops being used
	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(12);
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsFusion());

	// THEN: a new acquisition must not inherit an offset referenced to the previous one
	EXPECT_FLOAT_EQ(_ekf->gnssPosOffset()(0), 0.f);
}

TEST_F(EkfGnssStepTest, offsetIsClearedOnTheGround)
{
	// GIVEN: an airborne vehicle holding an offset
	flyWithRtkFixed(true);
	degradeToRtkFloatWithStep(Vector2f(0.6f, 0.f));
	EXPECT_GT(fabsf(_ekf->gnssPosOffset()(0)), 0.f);

	// WHEN: it lands
	_ekf->set_in_air_status(false);
	_sensor_simulator.runSeconds(1);

	// THEN: the raw solution is used again, so that the next takeoff starts uncompensated
	EXPECT_FLOAT_EQ(_ekf->gnssPosOffset()(0), 0.f);
}

TEST_F(EkfGnssStepTest, offsetIsHeldForTheRestOfTheFlight)
{
	// GIVEN: an airborne vehicle holding an offset
	flyWithRtkFixed(true);
	degradeToRtkFloatWithStep(Vector2f(0.6f, 0.f));
	const float offset_latched = _ekf->gnssPosOffset()(0);
	EXPECT_GT(fabsf(offset_latched), 0.f);

	// THEN: nothing drops it while the vehicle stays airborne. An offset that expires on a timer would
	// re-introduce the step it was latched to prevent, at a time unrelated to the receiver
	_sensor_simulator.runSeconds(60);
	EXPECT_FLOAT_EQ(_ekf->gnssPosOffset()(0), offset_latched);
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());
}

TEST_F(EkfGnssStepTest, anchoredOffsetMakesTheObservationAgreeWithTheState)
{
	// GIVEN: an airborne vehicle with the accuracy hold, which sets the offset from the state, and a
	// solution accurate enough to be fused
	flyWithRtkFixed(true);
	_ekf->getParamHandle()->ekf2_gps_eph_max = 0.05f;
	const Vector3f position_before = _ekf->getPosition();

	// WHEN: the reported position steps
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(0.6f, 0.f));
	_sensor_simulator.runSeconds(1);

	// THEN: the offset is what separates the observation from the state, so the innovation is zero
	EXPECT_NEAR(_ekf->gnssPosOffset()(0), 0.6f, 0.1f);
	EXPECT_NEAR(_ekf->aid_src_gnss_pos().innovation[0], 0.f, 0.05f);
	EXPECT_NEAR(_ekf->getPosition()(0), position_before(0), 0.1f);
}

TEST_F(EkfGnssStepTest, positionIsHeldWhileTheAccuracyIsPoorAndVelocityIsStillFused)
{
	// GIVEN: an airborne vehicle that holds the GNSS position above a horizontal accuracy
	flyWithRtkFixed(true);
	_ekf->getParamHandle()->ekf2_gps_eph_max = 0.05f;
	ResetLoggingChecker reset_logging_checker(_ekf);
	reset_logging_checker.capturePreResetState();

	// WHEN: the reported accuracy degrades for longer than the aiding timeout and the solution wanders
	gnssSample gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.5f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(1.f, 0.f));
	_sensor_simulator.runSeconds(10);

	// THEN: the position fusion is stopped, not reset onto the wandering solution
	reset_logging_checker.capturePostResetState();
	EXPECT_TRUE(reset_logging_checker.isHorizontalPositionResetCounterIncreasedBy(0));
	EXPECT_FALSE(_ekf->control_status_flags().gnss_pos);

	// AND: the velocity keeps being fused
	EXPECT_TRUE(_ekf->control_status_flags().gnss_vel);
	EXPECT_TRUE(_ekf->aid_src_gnss_vel().fused);
}

TEST_F(EkfGnssStepTest, anchoredOffsetCoversAStepDuringAnAccuracyHold)
{
	// GIVEN: an airborne vehicle that holds the position on poor accuracy
	flyWithRtkFixed(true);
	_ekf->getParamHandle()->ekf2_gps_eph_max = 0.05f;
	const Vector3f position_before = _ekf->getPosition();

	// WHEN: the solution steps while the position is held, where the detector does not see it
	gnssSample gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.5f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(1);
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(1.f, 0.f));
	_sensor_simulator.runSeconds(2);

	// AND: the accuracy recovers for longer than the resume time
	gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.02f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(2);

	// THEN: the resumed position fusion is anchored to the state instead of following the step
	EXPECT_TRUE(_ekf->control_status_flags().gnss_pos);
	EXPECT_NEAR(_ekf->gnssPosOffset()(0), 1.f, 0.15f);
	EXPECT_FALSE(_ekf->aid_src_gnss_pos().innovation_rejected);
	EXPECT_NEAR(_ekf->getPosition()(0), position_before(0), 0.15f);
}

TEST_F(EkfGnssStepTest, stepBackFromAHeldSolutionIsNotCompensated)
{
	// GIVEN: an airborne vehicle that holds the position on poor accuracy
	flyWithRtkFixed(true);
	_ekf->getParamHandle()->ekf2_gps_eph_max = 0.05f;
	const Vector3f position_before = _ekf->getPosition();

	// WHEN: the solution wanders off while it is held, too slowly for the detector to see
	gnssSample gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.1f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator._gps.setPositionRateNED(Vector3f(0.25f, 0.f, 0.f));
	_sensor_simulator.runSeconds(4);
	_sensor_simulator._gps.setPositionRateNED(Vector3f());

	// AND: it steps back with a tight accuracy, for longer than the resume time
	gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.02f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(-1.f, 0.f));
	_sensor_simulator.runSeconds(2);

	// THEN: the fusion resumes anchored to the state, which the solution stepped back onto, so there is
	// no offset left and nothing moves
	EXPECT_TRUE(_ekf->control_status_flags().gnss_pos);
	EXPECT_NEAR(_ekf->gnssPosOffset()(0), 0.f, 0.15f);
	EXPECT_NEAR(_ekf->getPosition()(0), position_before(0), 0.15f);
}

TEST_F(EkfGnssStepTest, accuracyHoldNeedsStepCompensation)
{
	// GIVEN: an airborne vehicle with an accuracy limit but without step compensation
	flyWithRtkFixed(false);
	_ekf->getParamHandle()->ekf2_gps_eph_max = 0.05f;

	// WHEN: the reported accuracy degrades beyond it
	gnssSample gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.5f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(2);

	// THEN: the position keeps being fused, a hold without the anchored resumption would follow the
	// solution the moment it ends
	EXPECT_TRUE(_ekf->control_status_flags().gnss_pos);
}

TEST_F(EkfGnssStepTest, heightHoldResumesAnchoredToTheState)
{
	// GIVEN: an airborne vehicle using the GNSS height that holds it on poor vertical accuracy
	useGnssHeight();
	flyWithRtkFixed(true);
	_ekf->getParamHandle()->ekf2_gps_epv_max = 0.08f;
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	const float altitude_before = _ekf->getPosition()(2);

	// WHEN: the vertical accuracy degrades and the height steps while it is held
	gnssSample gps_data = _sensor_simulator._gps.getData();
	gps_data.vacc = 0.5f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(1);
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsHeightFusion());
	_sensor_simulator._gps.stepHeightByMeters(1.f);
	_sensor_simulator.runSeconds(2);

	// AND: the accuracy recovers for longer than the resume time
	gps_data = _sensor_simulator._gps.getData();
	gps_data.vacc = 0.03f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(2);

	// THEN: the GNSS height is the reference again, anchored to the state instead of following the step
	EXPECT_TRUE(_ekf_wrapper.isIntendingGpsHeightFusion());
	EXPECT_NEAR(_ekf->gnssHgtOffset(), 1.f, 0.2f);
	EXPECT_NEAR(_ekf->getPosition()(2), altitude_before, 0.2f);
}

TEST_F(EkfGnssStepTest, aHoldLongerThanTheLimitResumesOnTheRawSolution)
{
	// GIVEN: an airborne vehicle that holds the position on poor accuracy for at most a few seconds
	flyWithRtkFixed(true);
	parameters *params = _ekf->getParamHandle();
	params->ekf2_gps_eph_max = 0.05f;
	params->ekf2_gps_holdmax = 3.f;
	const Vector3f position_before = _ekf->getPosition();

	// WHEN: the accuracy stays poor for longer than that, and the solution has stepped meanwhile
	gnssSample gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.5f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(1);
	EXPECT_FALSE(_ekf->control_status_flags().gnss_pos);
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(1.f, 0.f));
	_sensor_simulator.runSeconds(4);

	// THEN: the position fusion resumes on the solution as it would without the hold, the dead
	// reckoned state is not trusted to anchor it any more
	EXPECT_TRUE(_ekf->control_status_flags().gnss_pos);
	EXPECT_FLOAT_EQ(_ekf->gnssPosOffset()(0), 0.f);
	EXPECT_NEAR(_ekf->getPosition()(0), position_before(0) + 1.f, 0.15f);
}

TEST_F(EkfGnssStepTest, anAccuracyHoveringAtTheLimitKeepsTheHoldWithinItsLimit)
{
	// GIVEN: an airborne vehicle that holds the position on poor accuracy for at most a few seconds
	flyWithRtkFixed(true);
	parameters *params = _ekf->getParamHandle();
	params->ekf2_gps_eph_max = 0.05f;
	params->ekf2_gps_holdmax = 3.f;
	const Vector3f position_before = _ekf->getPosition();

	// WHEN: the reported accuracy alternates around the limit, shorter than the resume time each, and
	// the solution steps meanwhile
	gnssSample gps_data = _sensor_simulator._gps.getData();

	for (int i = 0; i < 16; i++) {
		gps_data.hacc = (i % 2 == 0) ? 0.5f : 0.02f;
		_sensor_simulator._gps.setData(gps_data);

		if (i == 2) {
			_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(1.f, 0.f));
			gps_data = _sensor_simulator._gps.getData();
		}

		_sensor_simulator.runMicroseconds(400'000);

		// THEN: the position stays held through the good stretches instead of restarting on each
		if (i > 0 && i < 6) {
			EXPECT_FALSE(_ekf->control_status_flags().gnss_pos);
		}
	}

	// AND: the hold still ends after EKF2_GPS_HOLDMAX, on the raw solution
	EXPECT_TRUE(_ekf->control_status_flags().gnss_pos);
	EXPECT_FLOAT_EQ(_ekf->gnssPosOffset()(0), 0.f);
	EXPECT_NEAR(_ekf->getPosition()(0), position_before(0) + 1.f, 0.15f);
}

TEST_F(EkfGnssStepTest, repeatedHoldsAddUpTowardsTheLimit)
{
	// GIVEN: an airborne vehicle that holds the position on poor accuracy for at most a few seconds
	flyWithRtkFixed(true);
	parameters *params = _ekf->getParamHandle();
	params->ekf2_gps_eph_max = 0.05f;
	params->ekf2_gps_holdmax = 3.f;
	gnssSample gps_data = _sensor_simulator._gps.getData();

	// WHEN: a hold shorter than the limit, during which the solution steps, ends in a good stretch just
	// longer than the resume time
	gps_data.hacc = 0.5f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(1);
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(1.f, 0.f));
	_sensor_simulator.runSeconds(0.6f);
	gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.02f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(1.4f);
	EXPECT_TRUE(_ekf->control_status_flags().gnss_pos);
	EXPECT_NEAR(_ekf->gnssPosOffset()(0), 1.f, 0.15f);

	// AND: the accuracy degrades again, for less than the limit on its own
	gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.5f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(1.6f);

	// THEN: the anchored resumption did not restart the limit, the position is fused on the raw solution
	EXPECT_TRUE(_ekf->control_status_flags().gnss_pos);
	EXPECT_FLOAT_EQ(_ekf->gnssPosOffset()(0), 0.f);
}

TEST_F(EkfGnssStepTest, noHoldWithoutGnssVelocity)
{
	// GIVEN: an airborne vehicle with an accuracy limit that does not fuse the GNSS velocity
	parameters *params = _ekf->getParamHandle();
	params->ekf2_gps_ctrl = static_cast<int32_t>(GnssCtrl::HPOS) | static_cast<int32_t>(GnssCtrl::VPOS);
	flyWithRtkFixed(true);
	params->ekf2_gps_eph_max = 0.05f;
	EXPECT_FALSE(_ekf->control_status_flags().gnss_vel);
	EXPECT_TRUE(_ekf->control_status_flags().gnss_pos);

	// WHEN: the reported accuracy degrades beyond it
	gnssSample gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.5f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(2);

	// THEN: the position keeps being fused, a hold would leave nothing to constrain the state
	EXPECT_TRUE(_ekf->control_status_flags().gnss_pos);
}

TEST_F(EkfGnssStepTest, aReceiverChangeDuringAHoldResumesOnTheRawSolution)
{
	// GIVEN: an airborne vehicle whose position is held on poor accuracy
	flyWithRtkFixed(true);
	_ekf->getParamHandle()->ekf2_gps_eph_max = 0.05f;
	const Vector3f position_before = _ekf->getPosition();
	gnssSample gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.5f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(1);
	EXPECT_FALSE(_ekf->control_status_flags().gnss_pos);

	// WHEN: another, accurate receiver with an offset position is selected
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(1.f, 0.f));
	gps_data = _sensor_simulator._gps.getData();
	gps_data.selection_count++;
	gps_data.hacc = 0.02f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(3);

	// THEN: its solution is not anchored to the state that dead reckoned on the previous receiver
	EXPECT_TRUE(_ekf->control_status_flags().gnss_pos);
	EXPECT_FLOAT_EQ(_ekf->gnssPosOffset()(0), 0.f);
	EXPECT_NEAR(_ekf->getPosition()(0), position_before(0) + 1.f, 0.15f);
}

TEST_F(EkfGnssStepTest, aGnssOutageAfterAHoldResumesOnTheRawSolution)
{
	// GIVEN: an airborne vehicle whose position is held on poor accuracy
	flyWithRtkFixed(true);
	_ekf->getParamHandle()->ekf2_gps_eph_max = 0.05f;
	const Vector3f position_before = _ekf->getPosition();
	gnssSample gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.5f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.runSeconds(1);
	EXPECT_FALSE(_ekf->control_status_flags().gnss_pos);

	// WHEN: the GNSS is lost long enough for its fusion to stop, and comes back accurate and stepped
	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(12);
	EXPECT_FALSE(_ekf_wrapper.isIntendingGpsFusion());
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(1.f, 0.f));
	gps_data = _sensor_simulator._gps.getData();
	gps_data.hacc = 0.02f;
	_sensor_simulator._gps.setData(gps_data);
	_sensor_simulator.startGps();
	_sensor_simulator.runSeconds(3);

	// THEN: the new acquisition is not anchored to the state that dead reckoned through the outage
	EXPECT_TRUE(_ekf->control_status_flags().gnss_pos);
	EXPECT_FLOAT_EQ(_ekf->gnssPosOffset()(0), 0.f);
	EXPECT_NEAR(_ekf->getPosition()(0), position_before(0) + 1.f, 0.3f);
}

TEST_F(EkfGnssStepTest, offsetDrainsOntoAnAccurateSolutionAtTheConfiguredRate)
{
	// GIVEN: an airborne vehicle that drains the offsets at 0.1 m/s onto a solution within the accuracy limit
	flyWithRtkFixed(true);
	parameters *params = _ekf->getParamHandle();
	params->ekf2_gps_eph_max = 0.05f;
	params->ekf2_gps_offrate = 0.1f;
	const Vector3f position_before = _ekf->getPosition();

	// WHEN: the reported position steps
	const float step_m = 0.6f;
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(step_m, 0.f));
	_sensor_simulator.runSeconds(1);

	// THEN: the step is compensated at once and the offset then shrinks at the rate
	EXPECT_NEAR(_ekf->gnssPosOffset()(0), step_m - 0.1f, 0.05f);
	EXPECT_NEAR(_ekf->getPosition()(0), position_before(0) + 0.1f, 0.05f);
	_sensor_simulator.runSeconds(2);
	EXPECT_NEAR(_ekf->gnssPosOffset()(0), step_m - 0.3f, 0.05f);

	// AND: the estimate ends up on the solution, without a reset
	_sensor_simulator.runSeconds(5);
	EXPECT_FLOAT_EQ(_ekf->gnssPosOffset()(0), 0.f);
	EXPECT_NEAR(_ekf->getPosition()(0), position_before(0) + step_m, 0.05f);
	EXPECT_FALSE(_ekf->aid_src_gnss_pos().innovation_rejected);
}

TEST_F(EkfGnssStepTest, offsetIsNotDrainedWithoutAnAccuracyLimitForItsAxis)
{
	// GIVEN: an airborne vehicle with a drain rate and only a vertical accuracy limit
	flyWithRtkFixed(true);
	parameters *params = _ekf->getParamHandle();
	params->ekf2_gps_epv_max = 0.08f;
	params->ekf2_gps_offrate = 0.1f;

	// WHEN: the reported position steps horizontally
	_sensor_simulator._gps.stepHorizontalPositionByMeters(Vector2f(0.6f, 0.f));
	_sensor_simulator.runSeconds(5);

	// THEN: nothing tells a trustworthy horizontal solution from a loose one, so the offset is held
	EXPECT_NEAR(_ekf->gnssPosOffset()(0), 0.6f, 0.1f);
}

TEST_F(EkfGnssStepTest, heightOffsetDrainsAtTheConfiguredRate)
{
	// GIVEN: an airborne vehicle using the GNSS height that drains its offset at 0.1 m/s
	useGnssHeight();
	flyWithRtkFixed(true);
	parameters *params = _ekf->getParamHandle();
	params->ekf2_gps_epv_max = 0.08f;
	params->ekf2_gps_offrate = 0.1f;

	// WHEN: the reported altitude steps
	_sensor_simulator._gps.stepHeightByMeters(1.f);
	_sensor_simulator.runSeconds(4);

	// THEN: the offset shrinks at the rate
	EXPECT_NEAR(_ekf->gnssHgtOffset(), 0.6f, 0.2f);
	_sensor_simulator.runSeconds(8);
	EXPECT_FLOAT_EQ(_ekf->gnssHgtOffset(), 0.f);
}
