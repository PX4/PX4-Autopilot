/****************************************************************************
 *
 *   Copyright (c) 2020-2023 PX4 Development Team. All rights reserved.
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
 * Test the terrain estimate
 */

#include <gtest/gtest.h>
#include "EKF/ekf.h"
#include "sensor_simulator/sensor_simulator.h"
#include "sensor_simulator/ekf_wrapper.h"
#include "test_helper/reset_logging_checker.h"

class EkfTerrainTest : public ::testing::Test
{
public:

	EkfTerrainTest(): ::testing::Test(),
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
	}

	// Use this method to clean up any memory, network etc. after each test
	void TearDown() override
	{
	}

	void runFlowAndRngScenario(const float rng_height, const float flow_height)
	{
		_sensor_simulator.startGps();

		_sensor_simulator._gps.setMinRequiredGnssHealthTime(1e6);
		_ekf->set_in_air_status(false);
		_ekf->set_vehicle_at_rest(true);

		_ekf_wrapper.enableGpsFusion();
		_sensor_simulator.runSeconds(1.5); // Run to pass the GPS checks
		EXPECT_TRUE(_ekf_wrapper.isIntendingGpsFusion());

		const Vector3f simulated_velocity(0.5f, -1.0f, 0.f);

		// Configure GPS simulator data
		_sensor_simulator._gps.setVelocity(simulated_velocity);
		_sensor_simulator._gps.setPositionRateNED(simulated_velocity);

		// Configure range finder simulator data
		_sensor_simulator._rng.setData(rng_height, 100);
		_sensor_simulator._rng.setLimits(0.1f, 20.f);
		_sensor_simulator.startRangeFinder();

		// Configure optical flow simulator data
		flowSample flow_sample = _sensor_simulator._flow.dataAtRest();
		flow_sample.flow_rate =
			Vector2f(simulated_velocity(1) / flow_height,
				 -simulated_velocity(0) / flow_height);
		_sensor_simulator._flow.setData(flow_sample);
		const float max_flow_rate = 5.f;
		const float min_ground_distance = 0.f;
		const float max_ground_distance = 50.f;
		_ekf->flowSource(0).setLimits(max_flow_rate, min_ground_distance, max_ground_distance);
		_sensor_simulator.startFlow();

		_ekf->set_in_air_status(true);
		_ekf->set_vehicle_at_rest(false);

		_sensor_simulator.runSeconds(10);
	}
};

TEST_F(EkfTerrainTest, setFlowAndRangeTerrainFusion)
{
	// GIVEN: flow and range are enabled
	_ekf_wrapper.enableFlowFusion();
	_ekf_wrapper.enableRangeHeightFusion();

	// WHEN: simulate being 5m above ground
	const float simulated_distance_to_ground = 1.f;
	runFlowAndRngScenario(simulated_distance_to_ground, simulated_distance_to_ground);

	// THEN: both should start terrain aiding
	EXPECT_TRUE(_ekf_wrapper.isIntendingTerrainRngFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingTerrainFlowFusion());
	const float estimated_distance_to_ground = _ekf->getHagl();
	EXPECT_NEAR(estimated_distance_to_ground, simulated_distance_to_ground, 0.02);

	// WHEN: rng fusion is disabled
	_ekf_wrapper.disableRangeHeightFusion();
	_sensor_simulator.runSeconds(5.1);

	// THEN: rng fusion should be disabled and flow fusion should take over
	EXPECT_FALSE(_ekf_wrapper.isIntendingTerrainRngFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingTerrainFlowFusion());

	// WHEN: flow is now diabled
	_ekf_wrapper.disableFlowFusion();
	_sensor_simulator.runSeconds(0.2);

	// THEN: flow is now also disabled
	EXPECT_FALSE(_ekf_wrapper.isIntendingTerrainRngFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingTerrainFlowFusion());
}

TEST_F(EkfTerrainTest, testFlowForTerrainFusion)
{
	// GIVEN: flow for terrain enabled but not range finder
	_ekf_wrapper.enableFlowFusion();
	_ekf_wrapper.disableRangeHeightFusion();

	// WHEN: the sensors do not agree
	const float rng_height = 1.f;
	const float flow_height = 8.f;
	runFlowAndRngScenario(rng_height, flow_height);

	// THEN: the estimator should use flow for terrain and the estimated terrain height
	// should converge to the simulated height
	EXPECT_FALSE(_ekf_wrapper.isIntendingTerrainRngFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingTerrainFlowFusion());
	EXPECT_TRUE(_ekf->isTerrainEstimateValid());

	const float estimated_distance_to_ground = _ekf->getHagl();
	EXPECT_NEAR(estimated_distance_to_ground, flow_height, 0.9f);
}

TEST_F(EkfTerrainTest, testRngForTerrainFusion)
{
	// GIVEN: rng for terrain but not flow
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.enableRangeHeightFusion();

	// WHEN: the sensors do not agree
	const float rng_height = 1.f;
	const float flow_height = 8.f;
	runFlowAndRngScenario(rng_height, flow_height);

	// THEN: the estimator should use rng for terrain and the estimated terrain height
	// should converge to the simulated height
	EXPECT_TRUE(_ekf_wrapper.isIntendingTerrainRngFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingTerrainFlowFusion());
	EXPECT_TRUE(_ekf->isTerrainEstimateValid());

	const float estimated_distance_to_ground = _ekf->getHagl();
	EXPECT_NEAR(estimated_distance_to_ground, rng_height, 0.01f);
}

TEST_F(EkfTerrainTest, testHeightReset)
{
	// GIVEN: rng for terrain but not flow
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.enableRangeHeightFusion();

	const float rng_height = 1.f;
	const float flow_height = 1.f;
	runFlowAndRngScenario(rng_height, flow_height);

	const float estimated_distance_to_ground = _ekf->getHagl();

	ResetLoggingChecker reset_logging_checker(_ekf);
	reset_logging_checker.capturePreResetState();

	// WHEN: the baro height is suddenly changed while the range finder keeps fusing height
	const float new_baro_height = _sensor_simulator._baro.getData() + 50.f;
	_sensor_simulator._baro.setData(new_baro_height);
	_sensor_simulator.stopGps(); // prevent from switching to GNSS height
	_sensor_simulator.runSeconds(10);

	// THEN: the range finder still fuses height, so the height is not reset to the faulty baro.
	// The baro is latched faulty instead and the estimated distance to the ground stays constant.
	reset_logging_checker.capturePostResetState();
	EXPECT_TRUE(reset_logging_checker.isVerticalPositionResetCounterIncreasedBy(0));
	EXPECT_TRUE(_ekf->control_status_flags().baro_fault);
	EXPECT_NEAR(estimated_distance_to_ground, _ekf->getHagl(), 1e-3f);
}

TEST_F(EkfTerrainTest, testRngStartInAir)
{
	// GIVEN: rng for terrain but not flow
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.enableRangeHeightFusion();

	const float rng_height = 18;
	const float flow_height = 1.f;
	runFlowAndRngScenario(rng_height, flow_height);

	// THEN: the terrain should reset using rng
	EXPECT_NEAR(rng_height, _ekf->getHagl(), 2e-2f);

	// AND: the terrain state should be highly correlated with the other height states
	auto P = _ekf->covariances();
	const float var_terrain = _ekf->getTerrainVariance();

	const float corr_terrain_vz = P(State::vel.idx + 2,
					State::terrain.idx) / sqrtf(_ekf->getVelocityVariance()(2) * var_terrain);
	// Removing the duplicate height variance from range measurement noise tightens terrain-height correlation.
	EXPECT_NEAR(corr_terrain_vz, 0.675f, 0.03f);

	const float corr_terrain_z = P(State::pos.idx + 2,
				       State::terrain.idx) / sqrtf(_ekf->getPositionVariance()(2) * var_terrain);
	EXPECT_NEAR(corr_terrain_z, 0.918f, 0.03f);

	const float corr_terrain_abias_z = P(State::accel_bias.idx + 2,
					     State::terrain.idx) / sqrtf(_ekf->getAccelBiasVariance()(2) * var_terrain);
	EXPECT_NEAR(corr_terrain_abias_z, -0.3f, 0.03f);
}


TEST_F(EkfTerrainTest, rangeStepResetsTerrainWithoutMovingHeight)
{
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.enableConditionalRangeHeightFusion();
	_sensor_simulator.startGps();
	_ekf_wrapper.enableGpsFusion();
	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(8.f, 100);
	_sensor_simulator.startRangeFinder();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(4.f);

	ASSERT_NEAR(_ekf->getHagl(), 8.f, 0.05f);
	const float z_before = _ekf->state().pos(2);
	ResetLoggingChecker reset_checker(_ekf);
	reset_checker.capturePreResetState();

	// Step from 8 m to 2 m (e.g., flying over an elevated platform) while hovering.
	_sensor_simulator._rng.setData(2.f, 100);
	_sensor_simulator.runSeconds(1.f);

	reset_checker.capturePostResetState();
	EXPECT_NEAR(_ekf->getHagl(), 2.f, 0.05f);
	EXPECT_NEAR(_ekf->state().pos(2), z_before, 0.05f);
	EXPECT_TRUE(reset_checker.isVerticalPositionResetCounterIncreasedBy(0));
	EXPECT_GT(_ekf->get_hagl_reset_count(), 0);
	EXPECT_TRUE(_ekf->control_status_flags().rng_kin_consistent);
}

TEST_F(EkfTerrainTest, cruiseOntoRoofResetsTerrainInsteadOfFogBlocking)
{
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.enableConditionalRangeHeightFusion();
	_sensor_simulator.startGps();
	_ekf_wrapper.enableGpsFusion();
	_sensor_simulator._gps.setVelocity(Vector3f(5.f, 0.f, 0.f));
	_sensor_simulator._gps.setPositionRateNED(Vector3f(5.f, 0.f, 0.f));
	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(10.f, 100);
	_sensor_simulator.startRangeFinder();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(4.f);

	ASSERT_NEAR(_ekf->getHagl(), 10.f, 0.1f);

	// Cruise onto an 8 m roof (distance drops from 10 m to 2 m).
	_sensor_simulator._rng.setData(2.f, 100);
	_sensor_simulator.runSeconds(1.f);

	EXPECT_NEAR(_ekf->getHagl(), 2.f, 0.1f);
	EXPECT_TRUE(_ekf->control_status_flags().rng_kin_consistent);
}

TEST_F(EkfTerrainTest, inconsistentRangeDoesNotTimeoutResetTerrain)
{
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.enableConditionalRangeHeightFusion();
	_sensor_simulator.startGps();
	_ekf_wrapper.enableGpsFusion();
	_sensor_simulator._rng.setLimits(0.1f, 50.f);
	_sensor_simulator._rng.setData(3.3f, 100);
	_sensor_simulator.startRangeFinder();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(4.f);

	ASSERT_NEAR(_ekf->getHagl(), 3.3f, 0.05f);
	const uint8_t resets_before = _ekf->get_hagl_reset_count();

	// Alternate 3.3 m and 40 m for 6 s (> 5 s height fusion timeout): must never reset terrain to 40 m.
	for (int i = 0; i < 120; i++) {
		_sensor_simulator._rng.setData((i % 2 == 0) ? 40.f : 3.3f, 100);
		_sensor_simulator.runSeconds(0.05f);
		EXPECT_LT(_ekf->getHagl(), 10.f);
	}

	EXPECT_EQ(_ekf->get_hagl_reset_count(), resets_before);
	EXPECT_FALSE(_ekf->control_status_flags().rng_kin_consistent);
}

TEST_F(EkfTerrainTest, rangeRefReentryAfterRoofStepPreservesHeightAndTerrain)
{
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.enableRangeHeightFusion();
	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(8.f, 100);
	_sensor_simulator.startRangeFinder();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(4.f);

	ASSERT_TRUE(_ekf->control_status_flags().rng_hgt);
	ASSERT_NEAR(_ekf->getHagl(), 8.f, 0.1f);
	const float z_before_step = _ekf->state().pos(2);

	// Step onto +6 m platform: HAGL becomes 2 m while z stays unchanged.
	_sensor_simulator._rng.setData(2.f, 100);
	_sensor_simulator.runSeconds(1.f);
	ASSERT_NEAR(_ekf->getHagl(), 2.f, 0.1f);
	ASSERT_NEAR(_ekf->state().pos(2), z_before_step, 0.1f);

	const float z_before_reentry = _ekf->state().pos(2);
	const float terrain_before_reentry = _ekf->getTerrainVertPos();
	const uint8_t hagl_resets_before = _ekf->get_hagl_reset_count();
	ResetLoggingChecker reset_checker(_ekf);
	reset_checker.capturePreResetState();

	// Brief NO_RETURN (0.6 s) followed by clean 2 m return past recovery + 1 s height-aid dwell.
	_sensor_simulator._rng.setState(RangeState::NO_RETURN);
	_sensor_simulator.runSeconds(0.6f);
	_sensor_simulator._rng.setState(RangeState::VALID);
	_sensor_simulator._rng.setData(2.f, 100);

	for (int i = 0; i < 60; i++) {
		_sensor_simulator.runSeconds(0.05f);
		EXPECT_NEAR(_ekf->state().pos(2), z_before_reentry, 0.25f);
	}

	reset_checker.capturePostResetState();
	EXPECT_TRUE(_ekf->control_status_flags().rng_hgt);
	EXPECT_NEAR(_ekf->state().pos(2), z_before_reentry, 0.25f);
	EXPECT_NEAR(_ekf->getTerrainVertPos(), terrain_before_reentry, 0.25f);
	EXPECT_NEAR(_ekf->getHagl(), 2.f, 0.15f);
	EXPECT_TRUE(reset_checker.isVerticalPositionResetCounterIncreasedBy(0));
	EXPECT_EQ(_ekf->get_hagl_reset_count(), hagl_resets_before);
}

TEST_F(EkfTerrainTest, sustainedTiltRevokesRangeRolesAndHeightRef)
{
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.enableRangeHeightFusion();
	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(3.f, 100);
	_sensor_simulator.startRangeFinder();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(4.f);

	ASSERT_TRUE(_ekf->control_status_flags().rng_hgt);
	ASSERT_EQ(_ekf->getHeightSensorRef(), HeightSensor::RANGE);

	// Feed steep beam tilt (cos_tilt = 0.6 <= cos_max_tilt ~ 0.707) with valid heartbeat > 2*RNG_MAX_INTERVAL.
	_sensor_simulator._rng.setBeamDirection(Vector3f(0.8f, 0.f, 0.6f));
	_sensor_simulator.runSeconds(3.f);

	EXPECT_FALSE(_ekf->control_status_flags().rng_hgt);
	EXPECT_FALSE(_ekf->control_status_flags().rng_terrain);
	EXPECT_NE(_ekf->getHeightSensorRef(), HeightSensor::RANGE);
	EXPECT_EQ(_ekf->getRngFusionState(), RngFusionState::TILT);
}

TEST_F(EkfTerrainTest, disabledRangeAndConditionalDwellAbortPreserveRoles)
{
	// Part A: CTRL=0, HGT_REF=RANGE, at rest on ground with TOO_CLOSE must stay INACTIVE.
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.disableRangeHeightFusion();
	_sensor_simulator._rng.setState(RangeState::TOO_CLOSE);
	_sensor_simulator.startRangeFinder();
	_ekf->set_in_air_status(false);
	_ekf->set_vehicle_at_rest(true);
	_sensor_simulator.runSeconds(2.f);
	EXPECT_EQ(_ekf->getRngFusionState(), RngFusionState::INACTIVE);
	EXPECT_FALSE(_ekf->control_status_flags().rng_hgt);

	// Part B: CTRL=1, HGT_REF=BARO, abort before 1 s height-aid dwell must not leak HeightSensor::RANGE.
	_ekf_wrapper.setBaroHeightRef();
	_ekf_wrapper.enableConditionalRangeHeightFusion();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator._rng.setState(RangeState::VALID);
	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(2.f, 100);
	_sensor_simulator.runSeconds(0.8f); // becomes consistent (~0.55 s) but < 1 s height-aid dwell
	_sensor_simulator.stopRangeFinder();
	_sensor_simulator.runSeconds(1.f);
	EXPECT_FALSE(_ekf->control_status_flags().rng_hgt);
	EXPECT_NE(_ekf->getHeightSensorRef(), HeightSensor::RANGE);
}

TEST_F(EkfTerrainTest, unknownRangeLimitsDoNotExportZeroMaxHagl)
{
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.disableBaroHeightFusion();
	_ekf_wrapper.enableConditionalRangeHeightFusion();
	_sensor_simulator._rng.setLimits(NAN, NAN);
	_sensor_simulator._rng.setData(2.f, 100);
	_sensor_simulator.startRangeFinder();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(3.f);

	ASSERT_TRUE(_ekf->control_status_flags().rng_hgt);
	float vxy_max = 0.f;
	float vz_max = 0.f;
	float hagl_min = 0.f;
	float hagl_max_z = 0.f;
	float hagl_max_xy = 0.f;
	_ekf->get_ekf_ctrl_limits(&vxy_max, &vz_max, &hagl_min, &hagl_max_z, &hagl_max_xy);
	EXPECT_FALSE(PX4_ISFINITE(hagl_min));
	EXPECT_FALSE(PX4_ISFINITE(hagl_max_z));
}

TEST_F(EkfTerrainTest, conditionalRangeExitsWhenUnsuitableWithoutExternalRef)
{
	// GIVEN: sole rng_hgt source in CTRL=CONDITIONAL, HGT_REF=RANGE, airborne, horizontal aiding active
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.disableBaroHeightFusion();
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.enableConditionalRangeHeightFusion();
	_sensor_simulator.startGps();
	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(2.f, 100);
	_sensor_simulator.startRangeFinder();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(3.f);

	ASSERT_TRUE(_ekf->control_status_flags().rng_hgt);
	ASSERT_EQ(_ekf->getHeightSensorRef(), HeightSensor::RANGE);

	// Stop baro and GNSS vertical velocity (> 2 s) so VerticalReference loses external aiding.
	// Keep EV horizontal velocity active so conditional speed limit can be evaluated.
	_sensor_simulator.stopBaro();
	_sensor_simulator.stopGps();
	_sensor_simulator.startExternalVision();
	_ekf_wrapper.enableExternalVisionVelocityFusion();
	_sensor_simulator._vio.setVelocity(Vector3f(0.f, 0.f, 0.f));
	_sensor_simulator.runSeconds(2.5f);

	// Sole compliant conditional range source may continue degraded height fusion while stationary.
	EXPECT_TRUE(_ekf->control_status_flags().rng_hgt);

	// WHEN: horizontal speed ramps smoothly to 3 m/s (above default 1 m/s conditional limit) while external ref is absent
	for (int step = 1; step <= 10; step++) {
		_sensor_simulator._vio.setVelocity(Vector3f(0.3f * static_cast<float>(step), 0.f, 0.f));
		_sensor_simulator.runSeconds(0.15f);
	}

	_sensor_simulator.runSeconds(0.5f);
	ASSERT_GT(_ekf->getVelocity().xy().norm(), 1.5f);

	// THEN: conditional exit condition is enforced, releasing rng_hgt and HeightSensor::RANGE
	EXPECT_FALSE(_ekf->control_status_flags().rng_hgt);
	EXPECT_FALSE(_ekf->control_status_flags().rng_terrain);
	EXPECT_NE(_ekf->getHeightSensorRef(), HeightSensor::RANGE);
	EXPECT_EQ(_ekf->getRngFusionState(), RngFusionState::INACTIVE);

	// Returning to hover without external reference must not re-acquire rng_hgt
	_sensor_simulator._vio.setVelocity(Vector3f(0.f, 0.f, 0.f));
	_sensor_simulator.runSeconds(1.5f);
	EXPECT_FALSE(_ekf->control_status_flags().rng_hgt);
}

TEST_F(EkfTerrainTest, multiSourceRangeReleasesRefAndRoleWithoutExternalRef)
{
	// GIVEN: RANGE as height ref AND EV height actively fusing alongside baro/GNSS external ref
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.disableBaroHeightFusion();
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.enableRangeHeightFusion();
	_sensor_simulator.startExternalVision();
	_ekf_wrapper.enableExternalVisionHeightFusion();
	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(2.f, 100);
	_sensor_simulator.startRangeFinder();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(3.f);

	ASSERT_TRUE(_ekf->control_status_flags().rng_hgt);
	ASSERT_TRUE(_ekf->control_status_flags().ev_hgt);
	ASSERT_EQ(_ekf->getHeightSensorRef(), HeightSensor::RANGE);

	// WHEN: independent baro and GNSS stop for > 2.5 s while EV height and range continue
	_sensor_simulator.stopBaro();
	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(2.5f);

	// THEN: range stops fusing, releases rng_hgt/rng_terrain, and height ref falls back to EV
	EXPECT_FALSE(_ekf->control_status_flags().rng_hgt);
	EXPECT_FALSE(_ekf->control_status_flags().rng_terrain);
	EXPECT_EQ(_ekf->getHeightSensorRef(), HeightSensor::EV);
	EXPECT_EQ(_ekf->getRngFusionState(), RngFusionState::INACTIVE);

	// AND: if EV height subsequently stops while external ref is still absent, range does not silently re-enter
	_ekf->getParamHandle()->ekf2_ev_ctrl &= ~static_cast<int32_t>(EvCtrl::VPOS);
	_sensor_simulator.runSeconds(1.f);
	EXPECT_FALSE(_ekf->control_status_flags().rng_hgt);
}

TEST_F(EkfTerrainTest, rejectionTimerResetsAcrossExternalRefOutage)
{
	// GIVEN: sole rng_hgt source (CTRL=ENABLED, HGT_REF=RANGE, baro/flow disabled) so rng_hgt remains active
	// across an external-reference outage without triggering role re-entry terrain reset.
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.disableBaroHeightFusion();
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.enableRangeHeightFusion();
	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(2.f, 100);
	_sensor_simulator.startRangeFinder();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(3.f);

	ASSERT_TRUE(_ekf->control_status_flags().rng_hgt);

	// Tighten primary innovation gate while widening validator gate so a moderate offset triggers
	// primary innovation rejection without triggering validator STEP/INCONSISTENT.
	_ekf->getParamHandle()->ekf2_rng_gate = 1.f;
	_ekf->getParamHandle()->ekf2_rng_k_gate = 10.f;
	_sensor_simulator._rng.setData(3.0f, 100);
	_sensor_simulator.runSeconds(0.3f);
	ASSERT_EQ(_ekf->getRngFusionState(), RngFusionState::REJECTED);

	// Remove external vertical reference (raw baro + GNSS) for > 5.5 s (> hgt_fusion_timeout_max = 5 s).
	_sensor_simulator.stopBaro();
	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(5.5f);
	ASSERT_TRUE(_ekf->control_status_flags().rng_hgt);

	// WHEN: independent raw baro resumes (without baro height fusion) with primary innovation still outside gate
	const uint8_t hagl_resets_before = _ekf->get_hagl_reset_count();
	_sensor_simulator.startBaro();
	_sensor_simulator.runSeconds(0.3f);

	// THEN: rejection timer was cleared during outage, so no immediate timeout terrain reset occurs on recovery
	EXPECT_EQ(_ekf->get_hagl_reset_count(), hagl_resets_before);
	EXPECT_EQ(_ekf->getRngFusionState(), RngFusionState::REJECTED);
}

TEST_F(EkfTerrainTest, rangeHeightEntryRequiresExternalAidingDuringDwell)
{
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.enableRangeHeightFusion();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.stopGps();
	_sensor_simulator.stopBaro();
	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(2.f, 100);
	_sensor_simulator.runSeconds(2.6f);
	_sensor_simulator.startRangeFinder();

	// A short burst qualifies the reference but expires before the entry dwell completes.
	_sensor_simulator.startBaro();
	_sensor_simulator.runSeconds(0.3f);
	_sensor_simulator.stopBaro();
	_sensor_simulator.runSeconds(1.7f);
	ASSERT_TRUE(_ekf->control_status_flags().rng_terrain);
	EXPECT_FALSE(_ekf->control_status_flags().rng_hgt);

	_sensor_simulator.startBaro();
	_sensor_simulator.runSeconds(3.f);
	EXPECT_TRUE(_ekf->control_status_flags().rng_hgt);
}

TEST_F(EkfTerrainTest, recoveryWithoutExternalRefReportsInactiveNotInconsistent)
{
	// GIVEN: previously consistent range finder
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.enableRangeHeightFusion();
	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(2.f, 100);
	_sensor_simulator.startRangeFinder();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(3.f);
	ASSERT_TRUE(_ekf->control_status_flags().rng_kin_consistent);

	// Drop range > 0.6 s and let external aiding time out (> 2.5 s)
	_sensor_simulator.stopRangeFinder();
	_sensor_simulator.stopBaro();
	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(2.5f);

	// WHEN: healthy range resumes while external aiding is still absent (validator remains in RECOVERY)
	_sensor_simulator.startRangeFinder();
	_sensor_simulator.runSeconds(0.5f);

	// THEN: state reports INACTIVE (waiting for reference), not INCONSISTENT (sensor fault)
	EXPECT_EQ(_ekf->getRngFusionState(), RngFusionState::INACTIVE);
}

TEST_F(EkfTerrainTest, rangeRefRecoversTracksStepsAndRevokesTerrainValidity)
{
	// GIVEN: RANGE primary height reference (K_T = 0, rng_terrain disabled once rng_hgt activates)
	// with terrain validity initially false after a pre-takeoff range dropout.
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.enableRangeHeightFusion();
	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(8.f, 100);
	_sensor_simulator.stopRangeFinder();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(2.f);

	ASSERT_FALSE(_ekf->isTerrainEstimateValid());

	// WHEN: healthy range starts airborne and promotes to RANGE primary reference (rng_hgt=1, rng_terrain=0)
	_sensor_simulator.startRangeFinder();
	_sensor_simulator.runSeconds(3.f);

	// THEN: HAGL validity recovers via actively fusing rng_hgt even with rng_terrain=false (K_T=0)
	ASSERT_TRUE(_ekf->control_status_flags().rng_hgt);
	ASSERT_FALSE(_ekf->control_status_flags().rng_terrain);
	EXPECT_EQ(_ekf->getHeightSensorRef(), HeightSensor::RANGE);
	EXPECT_TRUE(_ekf->isTerrainEstimateValid());
	EXPECT_NEAR(_ekf->getHagl(), 8.f, 0.25f);

	// WHEN: bidirectional terrain step (8 m -> 2 m -> 8 m) occurs under RANGE primary reference
	const uint8_t resets_before_up = _ekf->get_hagl_reset_count();
	_sensor_simulator._rng.setData(2.f, 100);
	_sensor_simulator.runSeconds(1.2f);
	EXPECT_GT(_ekf->get_hagl_reset_count(), resets_before_up);
	EXPECT_TRUE(_ekf->isTerrainEstimateValid());
	EXPECT_NEAR(_ekf->getHagl(), 2.f, 0.25f);

	const uint8_t resets_before_down = _ekf->get_hagl_reset_count();
	_sensor_simulator._rng.setData(8.f, 100);
	_sensor_simulator.runSeconds(1.2f);
	EXPECT_GT(_ekf->get_hagl_reset_count(), resets_before_down);
	EXPECT_TRUE(_ekf->isTerrainEstimateValid());
	EXPECT_NEAR(_ekf->getHagl(), 8.f, 0.25f);

	// WHEN: primary innovation gate rejects range continuously while external ref is absent (disable baro height
	// fusion so rng_hgt remains sole height source across the outage and baro re-convergence without role re-entry)
	_ekf_wrapper.disableBaroHeightFusion();
	_ekf->getParamHandle()->ekf2_rng_gate = 1.f;
	_ekf->getParamHandle()->ekf2_rng_k_gate = 10.f;
	_sensor_simulator._rng.setData(10.f, 100);
	_sensor_simulator.stopBaro();
	_sensor_simulator.stopGps();
	_sensor_simulator.runSeconds(5.5f);

	// THEN: validity is revoked after hgt_fusion_timeout_max despite rng_hgt remaining true
	EXPECT_TRUE(_ekf->control_status_flags().rng_hgt);
	EXPECT_TRUE(_ekf->aid_src_rng_hgt().innovation_rejected);
	EXPECT_FALSE(_ekf->isTerrainEstimateValid());

	// AND: still rejected when external ref returns briefly -> does not falsely re-assert validity
	_sensor_simulator.startBaro();
	_sensor_simulator.runSeconds(0.5f);
	EXPECT_FALSE(_ekf->isTerrainEstimateValid());

	// WHEN: range returns within gate and fuses cleanly -> validity recovers again
	_sensor_simulator._rng.setData(8.f, 100);
	_sensor_simulator.runSeconds(0.5f);
	EXPECT_FALSE(_ekf->aid_src_rng_hgt().innovation_rejected);
	EXPECT_TRUE(_ekf->isTerrainEstimateValid());
}

TEST_F(EkfTerrainTest, rangeRefRecoversTerrainValidityWithoutRngTerrainRole)
{
	// Reproduces S1/S6: under EKF2_HGT_REF=RANGE, rng_hgt activates and disables rng_terrain (K_T=0).
	// If terrain validity becomes false (e.g., negative HAGL on ground or timeout), subsequent valid
	// rng_hgt fusion / terrain step resets must restore isTerrainEstimateValid() without re-enabling rng_terrain.
	_ekf_wrapper.disableFlowFusion();
	_ekf_wrapper.disableBaroHeightFusion();
	_ekf_wrapper.setRangeHeightRef();
	_ekf_wrapper.enableRangeHeightFusion();
	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(2.f, 100);
	_sensor_simulator.startRangeFinder();
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator.runSeconds(3.f);

	ASSERT_TRUE(_ekf->control_status_flags().rng_hgt);
	ASSERT_FALSE(_ekf->control_status_flags().rng_terrain);

	// Cause _terrain_valid to drop false via brief negative HAGL (e.g. ground-level height dip while
	// rng_hgt remains active and rng_terrain stays false), reproducing the S1/S6 invalidation path.
	_sensor_simulator._rng.setLimits(-1.f, 20.f);
	_sensor_simulator._rng.setData(-0.2f, 100);
	_sensor_simulator.runSeconds(1.2f);
	ASSERT_FALSE(_ekf->isTerrainEstimateValid());
	ASSERT_TRUE(_ekf->control_status_flags().rng_hgt);
	ASSERT_FALSE(_ekf->control_status_flags().rng_terrain);

	// WHEN: valid positive range resumes (2.0 m) while rng_terrain remains false
	_sensor_simulator._rng.setLimits(0.1f, 20.f);
	_sensor_simulator._rng.setData(2.f, 100);
	_sensor_simulator.runSeconds(1.5f);

	// THEN: HAGL validity recovers via rng_hgt while K_T remains locked (rng_terrain=false)
	EXPECT_TRUE(_ekf->control_status_flags().rng_hgt);
	EXPECT_FALSE(_ekf->control_status_flags().rng_terrain);
	EXPECT_TRUE(_ekf->isTerrainEstimateValid());
	EXPECT_NEAR(_ekf->getHagl(), 2.f, 0.25f);
}
