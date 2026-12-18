/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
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
 * Test the mag fusion
 */

#include <gtest/gtest.h>
#include "EKF/ekf.h"
#include "sensor_simulator/sensor_simulator.h"
#include "sensor_simulator/ekf_wrapper.h"
#include "test_helper/reset_logging_checker.h"
#include <lib/world_magnetic_model/geo_mag_declination.h>

class EkfMagTest : public ::testing::Test
{
public:

	EkfMagTest(): ::testing::Test(),
		_ekf{std::make_shared<Ekf>()},
		_sensor_simulator(_ekf),
		_ekf_wrapper(_ekf) {};

	std::shared_ptr<Ekf> _ekf;
	SensorSimulator _sensor_simulator;
	EkfWrapper _ekf_wrapper;

	// Setup the Ekf with synthetic measurements
	void SetUp() override
	{
		// Init, then manually set in air and at rest (default for a real vehicle)
		_ekf->init(0);
		_ekf->set_in_air_status(false);
		_ekf->set_vehicle_at_rest(true);
	}

	const uint32_t _init_duration_s{6};

	// Climb at 1 m/s until the in-flight alignment at 1.5 m, with an onboard source disturbing the
	// field from 1 m (as when the actuators are enabled at launch)
	void climbToInFlightAlignment(const Vector3f &onboard_disturbance)
	{
		_ekf->set_in_air_status(true);
		_ekf->set_vehicle_at_rest(false);

		float baro_height = _sensor_simulator._baro.getData();
		bool disturbance_started = false;
		int iterations = 0;

		while (!_ekf->control_status_flags().mag_aligned_in_flight && (iterations++ < 1000)) {
			baro_height += 0.01f;
			_sensor_simulator._baro.setData(baro_height);
			_sensor_simulator.runMicroseconds(10000);

			if (!disturbance_started && (_ekf->getHagl() > 1.f)) {
				_sensor_simulator._mag.setBias(onboard_disturbance);
				disturbance_started = true;
			}
		}

		ASSERT_TRUE(disturbance_started);
		ASSERT_TRUE(_ekf->control_status_flags().mag_aligned_in_flight);
	}

	Vector3f getWmmEarthField()
	{
		const gnssSample gnss = _sensor_simulator._gps.getDefaultGpsData();
		const float declination = radians(get_mag_declination_degrees(gnss.lat, gnss.lon));
		const float inclination = radians(get_mag_inclination_degrees(gnss.lat, gnss.lon));
		const float strength = get_mag_strength_gauss(gnss.lat, gnss.lon);
		return Dcmf(Eulerf(0.f, -inclination, declination)) * Vector3f(strength, 0.f, 0.f);
	}

	// Look up the WMM from GNSS while aligning on the ground, then lose GNSS before takeoff
	void alignOnGroundWithWmmThenLoseGnss()
	{
		_sensor_simulator._gps.setMinRequiredGnssHealthTime(1e6);
		_ekf_wrapper.enableGpsFusion();
		_sensor_simulator.startGps();
		_sensor_simulator.runSeconds(_init_duration_s);
		_sensor_simulator.stopGps();
		_sensor_simulator.runSeconds(10); // GNSS fusion stops after the 7 s reset timeout
	}

	// Yaw at a constant rate while level, updating the true heading
	void yawAtConstantRate(float yaw_rate, float duration_s, const Vector3f &mag_earth, float &heading)
	{
		static constexpr uint32_t dt_us = 10000;
		const Vector3f specific_force(0.f, 0.f, -CONSTANTS_ONE_G);
		_sensor_simulator._imu.setData(specific_force, Vector3f(0.f, 0.f, yaw_rate));

		for (int i = 0; i < static_cast<int>(duration_s * 1e6f / dt_us); i++) {
			heading = wrap_pi(heading + yaw_rate * dt_us * 1e-6f);
			_sensor_simulator._mag.setData(Dcmf(Eulerf(0.f, 0.f, heading)).transpose() * mag_earth);
			_sensor_simulator.runMicroseconds(dt_us);
		}

		_sensor_simulator._imu.setData(specific_force, Vector3f());
	}

	// The heading is aligned on the ground with a field shifted by 30 degrees, with the WMM known
	// but GNSS lost before takeoff. The ground disturbance is either onboard and stays in flight,
	// or comes from the ground and disappears during the climb.
	void checkInFlightRecoveryFromGroundHeadingError(bool is_disturbance_onboard)
	{
		const Vector3f mag_earth_wmm = getWmmEarthField();
		_sensor_simulator._mag.setData(mag_earth_wmm);

		// on the ground the vehicle does not rotate, so a ground anomaly is simulated in the body frame
		const float heading_error = radians(30.f);
		const Vector3f ground_disturbance = Dcmf(Eulerf(0.f, 0.f, heading_error)).transpose() * mag_earth_wmm - mag_earth_wmm;
		const Vector3f flight_disturbance = is_disturbance_onboard ? ground_disturbance : Vector3f();
		_sensor_simulator._mag.setBias(ground_disturbance);
		alignOnGroundWithWmmThenLoseGnss();

		ASSERT_FALSE(_ekf->isNorthEastAidingActive());
		ASSERT_NEAR(_ekf_wrapper.getYawAngle(), heading_error, radians(1.f));
		const int quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();

		ASSERT_NO_FATAL_FAILURE(climbToInFlightAlignment(flight_disturbance));

		// the wrong heading is kept, as nothing in the field shows it is wrong yet
		EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), quat_reset_counter);
		EXPECT_NEAR(_ekf_wrapper.getYawAngle(), heading_error, radians(1.f));

		// yawing makes the bias observable
		float heading = 0.f;
		yawAtConstantRate(radians(10.f), 120.f, mag_earth_wmm, heading);

		// the bias is learned and declination fusion keeps the earth field, so the heading
		// converges to the true one without being reset
		EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), quat_reset_counter);
		EXPECT_NEAR(wrap_pi(_ekf_wrapper.getYawAngle() - heading), 0.f, radians(2.f))
				<< "Yaw: " << degrees(_ekf_wrapper.getYawAngle()) << " deg, true: " << degrees(heading) << " deg";

		const Vector3f mag_bias = _ekf->getMagBias();
		EXPECT_TRUE(isEqual(mag_bias, flight_disturbance, 0.02f))
				<< "Mag bias: " << mag_bias(0) << ", " << mag_bias(1) << ", " << mag_bias(2);

		const Vector3f mag_earth = _ekf->getMagEarthField();
		EXPECT_NEAR(atan2f(mag_earth(1), mag_earth(0)), atan2f(mag_earth_wmm(1), mag_earth_wmm(0)), radians(1.f));
	}

	// The mag stops for good in flight without North-East aiding and the heading drifts, then
	// GNSS fusion starts while the vehicle accelerates horizontally
	void checkGnssStartAfterMagLossInFlight(float heading_drift, int expected_yaw_emergency_resets)
	{
		_sensor_simulator._mag.setData(Vector3f(0.218f, 0.f, 0.43f));
		_sensor_simulator.runSeconds(_init_duration_s);
		ASSERT_NO_FATAL_FAILURE(climbToInFlightAlignment(Vector3f()));
		_sensor_simulator.runSeconds(5);

		ASSERT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(1.f));

		_sensor_simulator._mag.stop();
		_sensor_simulator.runSeconds(2);

		const float drift_rate = radians(10.f);
		const Vector3f specific_force(0.f, 0.f, -CONSTANTS_ONE_G);
		_sensor_simulator._imu.setData(specific_force, Vector3f(0.f, 0.f, drift_rate));
		_sensor_simulator.runSeconds(heading_drift / drift_rate);
		_sensor_simulator._imu.setData(specific_force, Vector3f());

		// the wrong heading is still considered aligned
		ASSERT_TRUE(_ekf->control_status_flags().yaw_align);
		ASSERT_NEAR(wrap_pi(_ekf_wrapper.getYawAngle() - heading_drift), 0.f, radians(1.f));
		const int quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();

		_sensor_simulator._gps.setMinRequiredGnssHealthTime(1e6);
		_ekf_wrapper.enableGpsFusion();
		_sensor_simulator.startGps();

		const Vector3f velocity_targets[] = {{5.f, 0.f, 0.f}, {0.f, 5.f, 0.f}, {-5.f, 0.f, 0.f}, {0.f, -5.f, 0.f}};
		bool yaw_emergency_reset = false;

		for (int i = 0; i < 40; i++) {
			_sensor_simulator.setTrajectoryTargetVelocity(velocity_targets[(i / 5) % 4]);

			for (int k = 0; k < 100; k++) {
				_sensor_simulator.runTrajectorySeconds(0.01f);

				yaw_emergency_reset = yaw_emergency_reset || _ekf->information_event_flags().yaw_aligned_to_imu_gps;
			}
		}

		EXPECT_EQ(yaw_emergency_reset, expected_yaw_emergency_resets > 0);
		EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), quat_reset_counter + expected_yaw_emergency_resets);
		EXPECT_TRUE(_ekf->control_status_flags().gnss_vel);
		EXPECT_TRUE(_ekf->control_status_flags().gnss_pos);
		EXPECT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(5.f))
				<< "Yaw: " << degrees(_ekf_wrapper.getYawAngle()) << " deg";
	}
};

TEST_F(EkfMagTest, fusionStartWithReset)
{
	_sensor_simulator._gps.setMinRequiredGnssHealthTime(5e6);
	// GIVEN: some meaningful mag data
	const float mag_heading = M_PI_F / 3.f;
	const float incl = 63.1f;
	const Vector3f mag_data(0.2f * cosf(mag_heading), -0.2f * sinf(mag_heading),
				0.4f * sinf(incl) * sqrtf(0.2f * 0.2f + 0.4f * 0.4f));
	_sensor_simulator._mag.setData(mag_data);

	const int initial_quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();
	_sensor_simulator.runSeconds(_init_duration_s);

	// THEN: the fusion initializes using the mag data and runs normally
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), mag_heading, radians(1.f));
	EXPECT_TRUE(_ekf_wrapper.isIntendingMagHeadingFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingMag3DFusion());

	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), initial_quat_reset_counter + 1);
	// AND WHEN: GNSS fusion starts
	_ekf_wrapper.enableGpsFusion();
	_sensor_simulator.startGps();
	_sensor_simulator.runSeconds(6);

	// THEN: the earth mag field is reset to the WMM
	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), initial_quat_reset_counter + 2);

	Vector3f mag_earth = _ekf->getMagEarthField();
	float mag_decl = atan2f(mag_earth(1), mag_earth(0));
	float mag_decl_wmm_deg = 0.f;
	_ekf->get_mag_decl_deg(mag_decl_wmm_deg);
	EXPECT_NEAR(degrees(mag_decl), mag_decl_wmm_deg, 1e-5f);

	float mag_incl = asinf(mag_earth(2) / fmaxf(mag_earth.norm(), 1e-4f));
	float mag_incl_wmm_deg = 0.f;
	_ekf->get_mag_inc_deg(mag_incl_wmm_deg);
	EXPECT_NEAR(degrees(mag_incl), mag_incl_wmm_deg, 1e-5f);
}

TEST_F(EkfMagTest, noInitLargeStrength)
{
	// GIVEN: a really large magnetic field
	_ekf_wrapper.enableMagStrengthCheck();
	const Vector3f mag_data(1.f, 1.f, 1.f);
	_sensor_simulator._mag.setData(mag_data);

	const int initial_quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();
	_sensor_simulator.runSeconds(_init_duration_s);

	// THEN: the fusion shouldn't start
	EXPECT_FALSE(_ekf_wrapper.isIntendingMagHeadingFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingMag3DFusion());
	EXPECT_EQ(0, (int) _ekf->control_status_flags().yaw_align);
	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), initial_quat_reset_counter);
}

TEST_F(EkfMagTest, suddenLargeStrength)
{
	_ekf_wrapper.enableMagStrengthCheck();

	// GIVEN: some meaningful mag data
	const float mag_heading = -M_PI_F / 7.f;
	Vector3f mag_data(0.2f * cosf(mag_heading), -0.2f * sinf(mag_heading), 0.4f);
	_sensor_simulator._mag.setData(mag_data);

	_sensor_simulator.runSeconds(_init_duration_s);

	// THEN: the fusion initializes using the mag data and runs normally
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), mag_heading, radians(1.f));
	EXPECT_TRUE(_ekf_wrapper.isIntendingMagHeadingFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingMag3DFusion());

	// BUT WHEN: the mag field norm is suddenly too large
	mag_data *= 5.f;
	_sensor_simulator._mag.setData(mag_data);
	_sensor_simulator.runSeconds(6.f);

	// THEN: the mag fusion should stop after some time
	EXPECT_FALSE(_ekf_wrapper.isIntendingMagHeadingFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingMag3DFusion());
}

TEST_F(EkfMagTest, noInitLargeInclination)
{
	// GIVEN: a really large magnetic field
	_ekf_wrapper.enableMagInclinationCheck();
	// To prevent an early pass of the inclination check, "force WMM" must be set
	_ekf_wrapper.enableMagCheckForceWMM();
	_sensor_simulator.startGps();
	Vector3f mag_data(0.4f, 0.f, 0.f);
	_sensor_simulator._mag.setData(mag_data);

	const int initial_quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();
	_sensor_simulator.runSeconds(_init_duration_s + 10.f); // live some extra time fo GNSS checks to pass

	// THEN: the fusion shouldn't start
	EXPECT_FALSE(_ekf_wrapper.isIntendingMagHeadingFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingMag3DFusion());
	EXPECT_EQ(0, (int) _ekf->control_status_flags().yaw_align);
	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), initial_quat_reset_counter);

	// BUT then: as soon as there is some meaningful data
	const float mag_heading = -M_PI_F / 7.f;
	mag_data = Vector3f(0.2f * cosf(mag_heading), -0.2f * sinf(mag_heading), 0.4f);
	_sensor_simulator._mag.setData(mag_data);

	_sensor_simulator.runSeconds(2.f);

	float decl_deg = 0.f;
	_ekf->get_mag_decl_deg(decl_deg);

	// THEN: the fusion initializes using the mag data and runs normally
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), mag_heading + radians(decl_deg), radians(1.f));
	EXPECT_TRUE(_ekf_wrapper.isIntendingMagHeadingFusion());
	EXPECT_EQ(1, (int) _ekf->control_status_flags().yaw_align);
	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), initial_quat_reset_counter + 1);
}

TEST_F(EkfMagTest, suddenInclinationChange)
{
	_ekf_wrapper.enableMagInclinationCheck();
	_ekf_wrapper.enableMagCheckForceWMM();
	_sensor_simulator.startGps();

	// GIVEN: some meaningful mag data
	const float mag_heading = -M_PI_F / 7.f;
	Vector3f mag_data(0.2f * cosf(mag_heading), -0.2f * sinf(mag_heading), 0.4f);
	_sensor_simulator._mag.setData(mag_data);

	_sensor_simulator.runSeconds(_init_duration_s + 10.f);

	float decl_deg = 0.f;
	_ekf->get_mag_decl_deg(decl_deg);

	// THEN: the fusion initializes using the mag data and runs normally
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), mag_heading + radians(decl_deg), radians(1.f));
	EXPECT_TRUE(_ekf_wrapper.isIntendingMagHeadingFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingMag3DFusion());

	// BUT WHEN: the mag field inclination suddenly changes
	mag_data(2) = -mag_data(2);
	_sensor_simulator._mag.setData(mag_data);
	_sensor_simulator.runSeconds(6.f);

	// THEN: the mag fusion should stop after some time
	EXPECT_FALSE(_ekf_wrapper.isIntendingMagHeadingFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingMag3DFusion());
}

TEST_F(EkfMagTest, velocityRotationOnYawReset)
{
	// GIVEN: Mag fusion is active and vehicle is flying with airspeed
	const float initial_mag_heading = M_PI_F / 4.f; // 45 degrees
	Vector3f mag_data(0.2f * cosf(initial_mag_heading), -0.2f * sinf(initial_mag_heading), 0.4f);
	_sensor_simulator._mag.setData(mag_data);
	_sensor_simulator.runSeconds(_init_duration_s);

	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_ekf->set_is_fixed_wing(true);

	const float airspeed_body = 15.0f; // 15 m/s airspeed in body X direction
	_sensor_simulator.startAirspeedSensor();
	_sensor_simulator._airspeed.setData(airspeed_body, airspeed_body);

	_ekf_wrapper.enableBetaFusion();
	_sensor_simulator.runSeconds(3);

	// initial state
	const Vector3f vel_before = _ekf->getVelocity();
	const float yaw_before = _ekf_wrapper.getYawAngle();
	const matrix::Dcm2f R_ned_to_body_before(-yaw_before);
	const Vector2f vel_body_before = R_ned_to_body_before * Vector2f(vel_before);

	// WHEN: GNSS yaw fusion starts with a heading that differs by more than 0.3 rad (90 degrees)
	const float new_heading = yaw_before + M_PI_F / 2.f;
	_ekf_wrapper.enableGpsHeadingFusion();
	_sensor_simulator._gnss_yaw.setYaw(new_heading);
	_sensor_simulator.startGnssYaw();
	_sensor_simulator.runSeconds(2.f);

	ASSERT_FALSE(_ekf->isNorthEastAidingActive());

	// THEN: the yaw should be reset to the GNSS heading
	const float yaw_after = _ekf_wrapper.getYawAngle();
	EXPECT_NEAR(yaw_after, new_heading, radians(5.0f))
			<< "Yaw after: " << degrees(yaw_after)
			<< " Expected: " << degrees(new_heading);

	// AND: the NED velocity should be rotated to maintain consistent body-frame velocity
	const Vector3f vel_after = _ekf->getVelocity();

	// Calculate body-frame velocity after reset
	const matrix::Dcm2f R_ned_to_body_after(-yaw_after);
	const Vector2f vel_body_after = R_ned_to_body_after * Vector2f(vel_after);

	// Body-frame velocity should remain approximately the same
	EXPECT_NEAR(vel_body_before(0), vel_body_after(0), 1.0f)
			<< "Body-frame velocity X before: " << vel_body_before(0)
			<< " after: " << vel_body_after(0);
	EXPECT_NEAR(vel_body_before(1), vel_body_after(1), 1.0f)
			<< "Body-frame velocity Y before: " << vel_body_before(1)
			<< " after: " << vel_body_after(1);

	// Verify that the yaw change was sufficient to trigger velocity rotation (> 0.3 rad)
	const float yaw_change = fabsf(wrap_pi(yaw_after - yaw_before));
	EXPECT_GT(yaw_change, 0.3f) << "Yaw change: " << degrees(yaw_change) << " deg";
}

TEST_F(EkfMagTest, manualYawSurvivesWithGnssAidingOnly)
{
	// GIVEN: the vehicle sits on the ground with GNSS velocity and position fused
	const float mag_heading = M_PI_F / 4.f;
	_sensor_simulator._mag.setData(Vector3f(0.2f * cosf(mag_heading), -0.2f * sinf(mag_heading), 0.4f));
	_sensor_simulator.runSeconds(_init_duration_s);

	_sensor_simulator._gps.setMinRequiredGnssHealthTime(1e6);
	_ekf_wrapper.enableGpsFusion();
	_sensor_simulator.startGps();
	_sensor_simulator.runSeconds(10.f);

	ASSERT_TRUE(_ekf->control_status_flags().gnss_vel);
	ASSERT_TRUE(_ekf->control_status_flags().gnss_pos);

	// WHEN: the heading is set manually, which stops the mag from being used as heading source
	_ekf->resetHeadingToExternalObservation(mag_heading + radians(30.f), radians(2.f));
	_sensor_simulator.runSeconds(2.f);

	ASSERT_FALSE(_ekf_wrapper.isIntendingMagHeadingFusion());
	ASSERT_FALSE(_ekf_wrapper.isIntendingMag3DFusion());

	// THEN: GNSS aiding alone does not observe the heading of a vehicle that is not
	// accelerating laterally, so the manual heading is kept indefinitely
	_sensor_simulator.runSeconds(60.f);
	EXPECT_TRUE(_ekf->control_status_flags().yaw_manual);
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), mag_heading + radians(30.f), radians(2.f));
}

TEST_F(EkfMagTest, manualYawOnGroundBlocksMagHeadingFusionIndefinitely)
{
	// GIVEN: the mag is the heading source of a vehicle that has not taken off yet
	const float mag_heading = M_PI_F / 4.f;
	_sensor_simulator._mag.setData(Vector3f(0.2f * cosf(mag_heading), -0.2f * sinf(mag_heading), 0.4f));
	_sensor_simulator.runSeconds(_init_duration_s);

	ASSERT_TRUE(_ekf_wrapper.isIntendingMagHeadingFusion());

	// WHEN: the heading is set manually while still on the ground
	const float manual_heading = mag_heading + radians(30.f);
	_ekf->resetHeadingToExternalObservation(manual_heading, radians(2.f));
	_sensor_simulator.runSeconds(2.f);

	// THEN: the mag is no longer used as heading source, because in-flight mag alignment is the
	// only condition that lets mag heading fusion resume after a manual heading reset
	EXPECT_TRUE(_ekf->control_status_flags().yaw_manual);
	EXPECT_FALSE(_ekf_wrapper.isIntendingMagHeadingFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingMag3DFusion());

	// AND: this does not resolve itself while the vehicle stays on the ground
	_sensor_simulator.runSeconds(120.f);

	EXPECT_TRUE(_ekf->control_status_flags().yaw_manual);
	EXPECT_FALSE(_ekf_wrapper.isIntendingMagHeadingFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingMag3DFusion());

	// AND: the manual heading is never overridden by the mag
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), manual_heading, radians(3.f));
	// AND: the missing in-flight alignment is the only thing holding heading fusion off; the mag
	// itself is still healthy and being fused into the field states
	EXPECT_FALSE(_ekf->control_status_flags().mag_aligned_in_flight);
	EXPECT_TRUE(_ekf->control_status_flags().mag);
	EXPECT_TRUE(_ekf->control_status_flags().yaw_align);
	EXPECT_FALSE(_ekf->control_status_flags().mag_fault);
	EXPECT_FALSE(_ekf->control_status_flags().mag_field_disturbed);
}

TEST_F(EkfMagTest, manualYawSurvivesTakeoffAndMagFusion)
{
	// GIVEN: the heading was set manually on the ground, before any in-flight mag alignment
	const float mag_heading = M_PI_F / 4.f;
	_sensor_simulator._mag.setData(Vector3f(0.2f * cosf(mag_heading), -0.2f * sinf(mag_heading), 0.4f));
	_sensor_simulator.runSeconds(_init_duration_s);

	const float manual_heading = mag_heading + radians(30.f);
	_ekf->resetHeadingToExternalObservation(manual_heading, radians(2.f));
	_sensor_simulator.runSeconds(2.f);

	ASSERT_TRUE(_ekf->control_status_flags().yaw_manual);
	ASSERT_FALSE(_ekf->control_status_flags().mag_aligned_in_flight);

	// WHEN: the vehicle takes off and climbs above the height of the ground mag anomalies,
	// which triggers the in-flight mag alignment
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);
	_sensor_simulator._rng.setData(5.f, 100);
	_sensor_simulator.startRangeFinder();
	_sensor_simulator.runSeconds(5.f);

	// THEN: the mag becomes the heading source again, without overriding the manual heading
	EXPECT_TRUE(_ekf->control_status_flags().mag_aligned_in_flight);
	EXPECT_TRUE(_ekf_wrapper.isIntendingMag3DFusion());
	EXPECT_TRUE(_ekf->control_status_flags().yaw_manual);
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), manual_heading, radians(1.f));

	// AND WHEN: the mag keeps being fused as heading source for a long time
	_sensor_simulator.runSeconds(60.f);

	// THEN: the manual heading is still kept
	EXPECT_TRUE(_ekf_wrapper.isIntendingMag3DFusion());
	EXPECT_TRUE(_ekf->control_status_flags().yaw_manual);
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), manual_heading, radians(1.f));
}

TEST_F(EkfMagTest, magHeadingChangeRateLimited)
{
	// GIVEN: EKF just had its initial yaw alignment from mag, setting heading variance to
	// sq(ekf2_head_noise). At this point, a wrong mag measurement would cause a heading
	// jump without the rate limit.
	const Vector3f correct_mag(0.2f, 0.f, 0.4f);
	_sensor_simulator._mag.setData(correct_mag);

	const int initial_quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();
	_sensor_simulator.runSeconds(1.f);

	ASSERT_GT(_ekf_wrapper.getQuaternionResetCounter(), initial_quat_reset_counter)
			<< "Initial yaw reset should have occurred";
	ASSERT_TRUE(_ekf_wrapper.isIntendingMagFusion());

	// WHEN: mag suddenly changes direction (within innovation gate, but enough to trigger the rate limit)
	const float wrong_angle = radians(15.f);
	const Vector3f wrong_mag(0.2f * cosf(wrong_angle), -0.2f * sinf(wrong_angle), 0.4f);
	_sensor_simulator._mag.setData(wrong_mag);

	// allow the EKF delay buffer to flush so wrong mag data starts being processed
	const float step_dt = 0.1f;
	_sensor_simulator.runSeconds(3.f * step_dt);

	// THEN: per-step heading change is bounded
	const float max_rate_rad_per_s = radians(1.f);
	float yaw_prev = _ekf_wrapper.getYawAngle();

	for (int i = 0; i < 10; i++) {
		_sensor_simulator.runSeconds(step_dt);
		const float yaw_curr = _ekf_wrapper.getYawAngle();
		const float rate = fabsf(wrap_pi(yaw_curr - yaw_prev)) / step_dt;
		EXPECT_NEAR(rate, max_rate_rad_per_s, radians(0.1f)) << "step " << i << ": heading rate "
				<< degrees(rate) << " deg/s";
		yaw_prev = yaw_curr;
	}

	// AND: heading eventually converges to the wrong heading despite being rate-limited
	_sensor_simulator.runSeconds(30.f);
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), wrong_angle, radians(4.f));
}

TEST_F(EkfMagTest, magFaultCleared)
{
	// GIVEN: biased mag data
	_sensor_simulator._mag.setBias(Vector3f(-0.3f, 0.2f, 0.f));
	_ekf_wrapper.enableGpsFusion();
	_sensor_simulator.startGps();
	_sensor_simulator.runSeconds(11);

	// THEN: the initial heading is incorrect
	EXPECT_NEAR(degrees(_ekf_wrapper.getYawAngle()), -110.f, 5.f);
	EXPECT_TRUE(_ekf_wrapper.isIntendingMagHeadingFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingMag3DFusion());

	// WHEN: motion allows the yaw estimator to converge
	_sensor_simulator.setTrajectoryTargetVelocity(Vector3f(2.f, -2.f, -1.f));
	_ekf->set_in_air_status(true);

	_sensor_simulator.runTrajectorySeconds(3.f);

	// THEN: the heading error is detected, solved and mag is declared faulty
	EXPECT_FALSE(_ekf_wrapper.isIntendingMagHeadingFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingMag3DFusion());
	EXPECT_TRUE(_ekf_wrapper.isMagFaultDetected());

	// BUT when: the mag disturbance is gone
	_sensor_simulator._mag.setBias(Vector3f());
	_sensor_simulator.setTrajectoryTargetVelocity(Vector3f(0.f, 0.f, 0.f));

	_sensor_simulator.runTrajectorySeconds(7.f);

	// THEN: the fault is cleared and mag fusion restarts
	EXPECT_FALSE(_ekf_wrapper.isMagFaultDetected());
	EXPECT_TRUE(_ekf_wrapper.isMagHeadingConsistent());
	EXPECT_TRUE(_ekf_wrapper.isIntendingMagFusion());
	EXPECT_TRUE(_ekf_wrapper.isIntendingMagHeadingFusion());
	EXPECT_FALSE(_ekf_wrapper.isIntendingMag3DFusion()); // because in-flight alignment is required
}

TEST_F(EkfMagTest, inFlightResetUsesCurrentFieldAtLowMagRate)
{
	// GIVEN: a magnetometer at a realistic 15 Hz, much slower than the EKF update rate
	_sensor_simulator._mag.setRateHz(15);

	const auto mag_from_heading = [](float heading) {
		return Vector3f(0.2f * cosf(heading), -0.2f * sinf(heading), 0.4f);
	};

	_sensor_simulator._mag.setData(mag_from_heading(0.f));
	_sensor_simulator.runSeconds(_init_duration_s);

	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);

	// WHEN: the vehicle climbs at 1 m/s, and the field seen by the sensor rotates by 20 degrees
	// (as when the vehicle pitches during takeoff) just before the in-flight reset at 1.5 m
	const float new_heading = radians(20.f);
	float baro_height = _sensor_simulator._baro.getData();
	bool field_changed = false;
	int iterations = 0;

	while (!_ekf->control_status_flags().mag_aligned_in_flight && (iterations++ < 1000)) {
		baro_height += 0.01f;
		_sensor_simulator._baro.setData(baro_height);
		_sensor_simulator.runMicroseconds(10000);

		if (!field_changed && (_ekf->getHagl() > 1.f)) {
			_sensor_simulator._mag.setData(mag_from_heading(new_heading));
			field_changed = true;
		}
	}

	ASSERT_TRUE(field_changed);
	ASSERT_TRUE(_ekf->control_status_flags().mag_aligned_in_flight);

	// THEN: the reset used the field measured shortly before, not a stale one
	// (a filter that lags by ~0.6 s leaves a ~9 degree error here)
	const Vector3f mag_earth = _ekf->getMagEarthField();
	const float mag_earth_heading = -atan2f(mag_earth(1), mag_earth(0));
	EXPECT_NEAR(mag_earth_heading, new_heading, radians(2.f))
			<< "Earth field heading after reset: " << degrees(mag_earth_heading) << " deg";
}

TEST_F(EkfMagTest, inFlightAlignmentKeepsHeading)
{
	// GIVEN: the heading was aligned on the ground with an undisturbed field and no WMM
	const Vector3f mag_earth_ground(0.2f, 0.f, 0.4f);
	_sensor_simulator._mag.setData(mag_earth_ground);
	_sensor_simulator.runSeconds(_init_duration_s);

	ASSERT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(1.f));
	const int quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();

	// WHEN: an onboard source shifts the measured heading by 45 degrees just before the alignment
	const Vector3f onboard_disturbance(0.f, -0.2f, 0.f);
	ASSERT_NO_FATAL_FAILURE(climbToInFlightAlignment(onboard_disturbance));

	// THEN: the heading is not reset to the disturbed field
	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), quat_reset_counter);
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(1.f))
			<< "Yaw after alignment: " << degrees(_ekf_wrapper.getYawAngle()) << " deg";

	// AND: without a WMM, the calibration is trusted and the disturbance is rotated into the earth field
	const Vector3f mag_earth = _ekf->getMagEarthField();
	const Vector3f mag_bias = _ekf->getMagBias();
	EXPECT_TRUE(isEqual(mag_bias, Vector3f()))
			<< "Mag bias: " << mag_bias(0) << ", " << mag_bias(1) << ", " << mag_bias(2);
	EXPECT_TRUE(isEqual(mag_earth, mag_earth_ground + onboard_disturbance, 0.01f))
			<< "Earth field: " << mag_earth(0) << ", " << mag_earth(1) << ", " << mag_earth(2);
}

TEST_F(EkfMagTest, inFlightAlignmentWithWmmKeepsHeading)
{
	// GIVEN: the WMM was looked up from GNSS and the heading aligned with an undisturbed field on
	// the ground, then GNSS was lost before takeoff
	const Vector3f mag_earth_wmm = getWmmEarthField();
	_sensor_simulator._mag.setData(mag_earth_wmm);
	alignOnGroundWithWmmThenLoseGnss();

	ASSERT_FALSE(_ekf->isNorthEastAidingActive());
	ASSERT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(1.f));
	const int quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();

	// WHEN: an onboard source shifts the measured heading by 45 degrees just before the alignment
	const Vector3f onboard_disturbance = Dcmf(Eulerf(0.f, 0.f, radians(45.f))).transpose() * mag_earth_wmm - mag_earth_wmm;
	ASSERT_NO_FATAL_FAILURE(climbToInFlightAlignment(onboard_disturbance));

	// THEN: the heading is not reset to the disturbed field
	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), quat_reset_counter);
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(1.f))
			<< "Yaw after alignment: " << degrees(_ekf_wrapper.getYawAngle()) << " deg";

	// AND: with a WMM, the heading is trusted and the disturbance is attributed to the body
	Vector3f mag_bias = _ekf->getMagBias();
	EXPECT_TRUE(isEqual(mag_bias, onboard_disturbance, 0.01f))
			<< "Mag bias: " << mag_bias(0) << ", " << mag_bias(1) << ", " << mag_bias(2);

	// AND: the mag fusion keeps accepting the disturbed field, so no fusion-failing reset follows
	_sensor_simulator.runSeconds(30);

	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), quat_reset_counter);
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(1.f))
			<< "Yaw 30 s after alignment: " << degrees(_ekf_wrapper.getYawAngle()) << " deg";
	mag_bias = _ekf->getMagBias();
	EXPECT_TRUE(isEqual(mag_bias, onboard_disturbance, 0.01f))
			<< "Mag bias: " << mag_bias(0) << ", " << mag_bias(1) << ", " << mag_bias(2);
}

TEST_F(EkfMagTest, inFlightRecoveryFromHardIronHeadingError)
{
	// GIVEN: an uncalibrated hard iron offset made the heading aligned on the ground wrong
	// WHEN: the vehicle takes off with the offset still present and yaws
	// THEN: the heading converges to the true one as the offset is learned
	checkInFlightRecoveryFromGroundHeadingError(true);
}

TEST_F(EkfMagTest, inFlightRecoveryFromGroundAnomalyHeadingError)
{
	// GIVEN: a ground magnetic anomaly made the heading aligned on the ground wrong
	// WHEN: the vehicle climbs away from the anomaly and yaws
	// THEN: the heading converges to the true one as the bias learned at the alignment decays
	checkInFlightRecoveryFromGroundHeadingError(false);
}

TEST_F(EkfMagTest, fusionFailingKeepsHeading)
{
	// GIVEN: a vehicle flying without North-East aiding, fusing the mag in 3D with the WMM known
	const Vector3f mag_earth_wmm = getWmmEarthField();
	_sensor_simulator._mag.setData(mag_earth_wmm);
	alignOnGroundWithWmmThenLoseGnss();
	ASSERT_NO_FATAL_FAILURE(climbToInFlightAlignment(Vector3f()));
	_sensor_simulator.runSeconds(5);

	ASSERT_FALSE(_ekf->isNorthEastAidingActive());
	ASSERT_TRUE(_ekf_wrapper.isIntendingMag3DFusion());
	ASSERT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(1.f));
	const int quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();

	// WHEN: the measured field suddenly rotates by 90 degrees, so that the fusion fails
	const Vector3f disturbance = Dcmf(Eulerf(0.f, 0.f, radians(90.f))).transpose() * mag_earth_wmm - mag_earth_wmm;
	_sensor_simulator._mag.setBias(disturbance);
	_sensor_simulator.runSeconds(30);

	// THEN: the heading is not reset to the disturbed field
	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), quat_reset_counter);
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(1.f))
			<< "Yaw: " << degrees(_ekf_wrapper.getYawAngle()) << " deg";

	// AND: the disturbance is attributed to the body
	const Vector3f mag_bias = _ekf->getMagBias();
	EXPECT_TRUE(isEqual(mag_bias, disturbance, 0.01f))
			<< "Mag bias: " << mag_bias(0) << ", " << mag_bias(1) << ", " << mag_bias(2);
}

TEST_F(EkfMagTest, fusionFailingWithoutWmmKeepsHeading)
{
	// GIVEN: a vehicle flying without North-East aiding, fusing the mag in 3D without a WMM
	const Vector3f mag_earth(0.2f, 0.f, 0.4f);
	_sensor_simulator._mag.setData(mag_earth);
	_sensor_simulator.runSeconds(_init_duration_s);
	ASSERT_NO_FATAL_FAILURE(climbToInFlightAlignment(Vector3f()));
	_sensor_simulator.runSeconds(5);

	ASSERT_TRUE(_ekf_wrapper.isIntendingMag3DFusion());
	ASSERT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(1.f));
	const int quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();

	// WHEN: the measured field suddenly rotates by 90 degrees, so that the fusion fails
	_sensor_simulator._mag.setData(Dcmf(Eulerf(0.f, 0.f, radians(90.f))).transpose() * mag_earth);

	// THEN: the heading is not reset to the disturbed field. The declination fusion then
	// only pulls it by a few degrees
	for (int i = 0; i < 40; i++) {
		_sensor_simulator.runSeconds(2);
		EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), quat_reset_counter);
		EXPECT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(10.f))
				<< "Yaw: " << degrees(_ekf_wrapper.getYawAngle()) << " deg";
	}
}

TEST_F(EkfMagTest, wmmUpdateInFlightKeepsHeading)
{
	// GIVEN: a heading aligned on the ground without a WMM, using a saved declination that is 20
	// degrees off, and a vehicle then flying without North-East aiding
	const gnssSample gnss = _sensor_simulator._gps.getDefaultGpsData();
	const float declination_error = radians(20.f);
	_ekf->getParamHandle()->ekf2_mag_decl = get_mag_declination_degrees(gnss.lat, gnss.lon) - degrees(declination_error);

	const Vector3f mag_earth_wmm = getWmmEarthField();
	_sensor_simulator._mag.setRateHz(15);
	_sensor_simulator._mag.setData(mag_earth_wmm);
	_sensor_simulator.runSeconds(_init_duration_s);
	ASSERT_NO_FATAL_FAILURE(climbToInFlightAlignment(Vector3f()));
	_sensor_simulator.runSeconds(10);

	ASSERT_FALSE(_ekf->isNorthEastAidingActive());
	ASSERT_TRUE(_ekf_wrapper.isIntendingMag3DFusion());
	ASSERT_NEAR(_ekf_wrapper.getYawAngle(), -declination_error, radians(1.f));
	const int quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();

	// WHEN: the origin is set, which makes the WMM available
	ASSERT_TRUE(_ekf->setEkfGlobalOrigin(gnss.lat, gnss.lon, gnss.alt));
	_sensor_simulator.runSeconds(10);

	// THEN: the earth field is reset to the WMM, without resetting the heading
	Vector3f mag_earth = _ekf->getMagEarthField();
	EXPECT_NEAR(atan2f(mag_earth(1), mag_earth(0)), atan2f(mag_earth_wmm(1), mag_earth_wmm(0)), radians(1.f));
	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), quat_reset_counter);
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), -declination_error, radians(1.f))
			<< "Yaw: " << degrees(_ekf_wrapper.getYawAngle()) << " deg";

	// AND WHEN: the vehicle yaws
	float heading = 0.f;
	yawAtConstantRate(radians(10.f), 60.f, mag_earth_wmm, heading);

	// THEN: the heading converges to the true one without being reset
	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), quat_reset_counter);
	EXPECT_NEAR(wrap_pi(_ekf_wrapper.getYawAngle() - heading), 0.f, radians(2.f))
			<< "Yaw: " << degrees(_ekf_wrapper.getYawAngle()) << " deg, true: " << degrees(heading) << " deg";
}

TEST_F(EkfMagTest, wmmUpdateOnGroundKeepsManualHeading)
{
	// GIVEN: a vehicle on the ground without a WMM, with the heading set manually
	const gnssSample gnss = _sensor_simulator._gps.getDefaultGpsData();
	const Vector3f mag_earth_wmm = getWmmEarthField();
	_sensor_simulator._mag.setRateHz(15);
	_sensor_simulator._mag.setData(mag_earth_wmm);
	_sensor_simulator.runSeconds(_init_duration_s);

	const float manual_heading = radians(30.f);
	_ekf->resetHeadingToExternalObservation(manual_heading, radians(2.f));
	_sensor_simulator.runSeconds(2);
	const int quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();

	// WHEN: the origin is set, which makes the WMM available
	ASSERT_TRUE(_ekf->setEkfGlobalOrigin(gnss.lat, gnss.lon, gnss.alt));
	_sensor_simulator.runSeconds(10);

	// THEN: the earth field is reset to the WMM, and the manual heading is kept
	const Vector3f mag_earth = _ekf->getMagEarthField();
	EXPECT_NEAR(atan2f(mag_earth(1), mag_earth(0)), atan2f(mag_earth_wmm(1), mag_earth_wmm(0)), radians(1.f));
	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), quat_reset_counter);
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), manual_heading, radians(1.f))
			<< "Yaw: " << degrees(_ekf_wrapper.getYawAngle()) << " deg";
}

TEST_F(EkfMagTest, magDropoutInFlightKeepsHeading)
{
	// GIVEN: a vehicle flying without North-East aiding, with the mag as heading source
	const Vector3f mag_earth(0.2f, 0.f, 0.4f);
	_sensor_simulator._mag.setData(mag_earth);
	_sensor_simulator.runSeconds(_init_duration_s);
	ASSERT_NO_FATAL_FAILURE(climbToInFlightAlignment(Vector3f()));
	_sensor_simulator.runSeconds(5);

	ASSERT_TRUE(_ekf_wrapper.isIntendingMag3DFusion());
	ASSERT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(1.f));
	const int quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();

	// WHEN: the mag data stops
	_sensor_simulator._mag.stop();
	_sensor_simulator.runSeconds(2);

	// THEN: the mag fusion stops, and the heading is still considered aligned
	EXPECT_FALSE(_ekf->control_status_flags().mag);
	EXPECT_TRUE(_ekf->control_status_flags().yaw_align);

	// AND WHEN: the mag data comes back with the field rotated by 90 degrees
	_sensor_simulator._mag.setData(Dcmf(Eulerf(0.f, 0.f, radians(90.f))).transpose() * mag_earth);
	_sensor_simulator._mag.start();
	_sensor_simulator.runSeconds(10);

	// THEN: the mag fusion resumes without resetting the heading to the new field
	EXPECT_TRUE(_ekf_wrapper.isIntendingMag3DFusion());
	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), quat_reset_counter);
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(5.f))
			<< "Yaw: " << degrees(_ekf_wrapper.getYawAngle()) << " deg";
}

TEST_F(EkfMagTest, magDropoutOnGroundRealignsHeading)
{
	// GIVEN: a vehicle on the ground without North-East aiding, with the mag as heading source
	const Vector3f mag_earth(0.2f, 0.f, 0.4f);
	_sensor_simulator._mag.setData(mag_earth);
	_sensor_simulator.runSeconds(_init_duration_s);

	ASSERT_TRUE(_ekf_wrapper.isIntendingMagHeadingFusion());
	ASSERT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(1.f));

	// WHEN: the mag data stops
	_sensor_simulator._mag.stop();
	_sensor_simulator.runSeconds(2);

	// THEN: the heading is no longer considered aligned
	EXPECT_FALSE(_ekf->control_status_flags().yaw_align);

	// AND WHEN: the mag data comes back with the field rotated by 90 degrees
	_sensor_simulator._mag.setData(Dcmf(Eulerf(0.f, 0.f, radians(90.f))).transpose() * mag_earth);
	_sensor_simulator._mag.start();
	_sensor_simulator.runSeconds(2);

	// THEN: the heading is re-aligned to the new field
	EXPECT_TRUE(_ekf->control_status_flags().yaw_align);
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), radians(90.f), radians(2.f))
			<< "Yaw: " << degrees(_ekf_wrapper.getYawAngle()) << " deg";
}

TEST_F(EkfMagTest, magDropoutOnGroundKeepsManualHeading)
{
	// GIVEN: a heading set manually, then a flight that made the mag the heading source, and the
	// vehicle back on the ground without North-East aiding
	const Vector3f mag_earth(0.2f, 0.f, 0.4f);
	_sensor_simulator._mag.setData(mag_earth);
	_sensor_simulator.runSeconds(_init_duration_s);

	const float manual_heading = radians(30.f);
	_ekf->resetHeadingToExternalObservation(manual_heading, radians(2.f));
	_sensor_simulator.runSeconds(2);
	ASSERT_NO_FATAL_FAILURE(climbToInFlightAlignment(Vector3f()));
	_sensor_simulator.runSeconds(5);

	_ekf->set_in_air_status(false);
	_ekf->set_vehicle_at_rest(true);
	_sensor_simulator.runSeconds(5);

	ASSERT_TRUE(_ekf->control_status_flags().yaw_manual);
	ASSERT_TRUE(_ekf_wrapper.isIntendingMag3DFusion());
	ASSERT_NEAR(_ekf_wrapper.getYawAngle(), manual_heading, radians(1.f));
	const int quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();

	// WHEN: the mag data stops
	_sensor_simulator._mag.stop();
	_sensor_simulator.runSeconds(2);

	// THEN: the mag fusion stops, and the heading is still considered aligned
	EXPECT_FALSE(_ekf->control_status_flags().mag);
	EXPECT_TRUE(_ekf->control_status_flags().yaw_align);

	// AND WHEN: the mag data comes back with the field rotated by 90 degrees
	_sensor_simulator._mag.setData(Dcmf(Eulerf(0.f, 0.f, radians(90.f))).transpose() * mag_earth);
	_sensor_simulator._mag.start();
	_sensor_simulator.runSeconds(10);

	// THEN: the manual heading is kept
	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), quat_reset_counter);
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), manual_heading, radians(5.f))
			<< "Yaw: " << degrees(_ekf_wrapper.getYawAngle()) << " deg";
}

TEST_F(EkfMagTest, gnssStartAfterMagLossInFlightCorrectsHeadingError)
{
	// GIVEN: a mag lost in flight without North-East aiding, and a heading that drifted by 60 degrees
	// WHEN: GNSS fusion starts while the vehicle accelerates horizontally
	// THEN: the GNSS data is accepted and corrects the heading without a reset
	checkGnssStartAfterMagLossInFlight(radians(60.f), 0);
}

TEST_F(EkfMagTest, gnssStartAfterMagLossInFlightResetsReversedHeading)
{
	// GIVEN: a mag lost in flight without North-East aiding, and a heading that drifted by 180 degrees
	// WHEN: GNSS fusion starts while the vehicle accelerates horizontally
	// THEN: the GNSS data is rejected and a single yaw emergency reset recovers the heading
	checkGnssStartAfterMagLossInFlight(radians(180.f), 1);
}

TEST_F(EkfMagTest, magBiasObservableAfterYawing)
{
	// GIVEN: a vehicle hovering after the in-flight alignment
	const Vector3f mag_earth_wmm = getWmmEarthField();
	_sensor_simulator._mag.setData(mag_earth_wmm);
	alignOnGroundWithWmmThenLoseGnss();
	ASSERT_NO_FATAL_FAILURE(climbToInFlightAlignment(Vector3f()));
	_sensor_simulator.runSeconds(30);

	ASSERT_FALSE(_ekf->isMagBiasObservable());

	// WHEN: it yaws by 100 degrees
	float heading = 0.f;
	yawAtConstantRate(radians(10.f), 10.f, mag_earth_wmm, heading);

	// THEN: the mag bias is observable
	EXPECT_TRUE(_ekf->isMagBiasObservable());

	// AND: it stays so when the vehicle yaws back
	yawAtConstantRate(radians(-10.f), 10.f, mag_earth_wmm, heading);
	EXPECT_TRUE(_ekf->isMagBiasObservable());
}

TEST_F(EkfMagTest, magBiasNotObservableWhenYawingBackAndForth)
{
	// GIVEN: a vehicle hovering after the in-flight alignment
	const Vector3f mag_earth_wmm = getWmmEarthField();
	_sensor_simulator._mag.setData(mag_earth_wmm);
	alignOnGroundWithWmmThenLoseGnss();
	ASSERT_NO_FATAL_FAILURE(climbToInFlightAlignment(Vector3f()));

	// WHEN: it keeps yawing back and forth by 5 degrees
	float heading = 0.f;

	for (int i = 0; i < 20; i++) {
		yawAtConstantRate(radians(10.f), 0.5f, mag_earth_wmm, heading);
		yawAtConstantRate(radians(-10.f), 1.f, mag_earth_wmm, heading);
		yawAtConstantRate(radians(10.f), 0.5f, mag_earth_wmm, heading);
	}

	// THEN: the mag bias is not observable
	EXPECT_FALSE(_ekf->isMagBiasObservable());
}

TEST_F(EkfMagTest, fusionFailingMakesMagBiasUnobservable)
{
	// GIVEN: a vehicle flying without North-East aiding, that yawed a full turn
	const Vector3f mag_earth_wmm = getWmmEarthField();
	_sensor_simulator._mag.setData(mag_earth_wmm);
	alignOnGroundWithWmmThenLoseGnss();
	ASSERT_NO_FATAL_FAILURE(climbToInFlightAlignment(Vector3f()));
	float heading = 0.f;
	yawAtConstantRate(radians(20.f), 18.f, mag_earth_wmm, heading);

	ASSERT_TRUE(_ekf->isMagBiasObservable());

	// WHEN: the measured field suddenly rotates by 90 degrees, so that the fusion fails and the
	// error is attributed to the mag bias
	const Vector3f disturbance = Dcmf(Eulerf(0.f, 0.f, radians(90.f))).transpose() * mag_earth_wmm - mag_earth_wmm;
	_sensor_simulator._mag.setBias(disturbance);
	_sensor_simulator.runSeconds(30);

	ASSERT_TRUE(isEqual(_ekf->getMagBias(), disturbance, 0.01f));

	// THEN: the new mag bias is not observable
	EXPECT_FALSE(_ekf->isMagBiasObservable());

	// AND: it becomes observable once the vehicle yaws again
	yawAtConstantRate(radians(10.f), 10.f, mag_earth_wmm, heading);
	EXPECT_TRUE(_ekf->isMagBiasObservable());
}

TEST_F(EkfMagTest, headingResetDoesNotMakeMagBiasObservable)
{
	// GIVEN: a vehicle hovering after the in-flight alignment
	const Vector3f mag_earth_wmm = getWmmEarthField();
	_sensor_simulator._mag.setData(mag_earth_wmm);
	alignOnGroundWithWmmThenLoseGnss();
	ASSERT_NO_FATAL_FAILURE(climbToInFlightAlignment(Vector3f()));

	ASSERT_FALSE(_ekf->isMagBiasObservable());

	// WHEN: the heading is reset by 120 degrees without the vehicle rotating, and the mag is fused
	// at the new heading
	const float heading = radians(120.f);
	_ekf->resetHeadingToExternalObservation(heading, radians(2.f));
	_sensor_simulator._mag.setData(Dcmf(Eulerf(0.f, 0.f, heading)).transpose() * mag_earth_wmm);
	_sensor_simulator.runSeconds(5);

	ASSERT_NEAR(_ekf_wrapper.getYawAngle(), heading, radians(2.f));
	ASSERT_TRUE(_ekf->aid_src_mag().fused);

	// THEN: the mag bias is not observable
	EXPECT_FALSE(_ekf->isMagBiasObservable());
}

TEST_F(EkfMagTest, gnssCorrectsHeadingAfterYawingInDisturbedGroundField)
{
	// GIVEN: a vehicle aided by GNSS on the ground, where the field is rotated by 30 degrees
	const Vector3f mag_earth(0.218f, 0.f, 0.43f);
	const float heading_error = radians(30.f);
	const Vector3f mag_earth_ground = Dcmf(Eulerf(0.f, 0.f, heading_error)).transpose() * mag_earth;
	_sensor_simulator._mag.setData(mag_earth_ground);
	_sensor_simulator._gps.setMinRequiredGnssHealthTime(1e6);
	_ekf_wrapper.enableGpsFusion();
	_sensor_simulator.startGps();
	_sensor_simulator.runSeconds(_init_duration_s);

	// AND: a full turn in that field, which makes the mag bias observable
	_ekf->set_vehicle_at_rest(false);
	float heading = 0.f;
	yawAtConstantRate(radians(30.f), 12.f, mag_earth_ground, heading);
	_ekf->set_vehicle_at_rest(true);
	_sensor_simulator.runSeconds(10);

	ASSERT_TRUE(_ekf->control_status_flags().gnss_vel);
	ASSERT_TRUE(_ekf->isMagBiasObservable());
	ASSERT_NEAR(_ekf_wrapper.getYawAngle(), heading_error, radians(5.f));
	const int quat_reset_counter = _ekf_wrapper.getQuaternionResetCounter();

	// WHEN: it takes off into the undisturbed field and accelerates horizontally for 6 seconds
	_ekf->set_in_air_status(true);
	_ekf->set_vehicle_at_rest(false);

	for (const Vector3f &velocity_target : {Vector3f(5.f, 0.f, 0.f), Vector3f(0.f, 5.f, 0.f)}) {
		_sensor_simulator.setTrajectoryTargetVelocity(velocity_target);
		_sensor_simulator.runTrajectorySeconds(3.f);
	}

	// THEN: GNSS has corrected the heading, without a reset
	EXPECT_EQ(_ekf_wrapper.getQuaternionResetCounter(), quat_reset_counter);
	EXPECT_NEAR(_ekf_wrapper.getYawAngle(), 0.f, radians(5.f))
			<< "Yaw: " << degrees(_ekf_wrapper.getYawAngle()) << " deg";
}
