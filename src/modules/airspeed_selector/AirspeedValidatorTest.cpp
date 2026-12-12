/****************************************************************************
 *
 *   Copyright (C) 2026 PX4 Development Team. All rights reserved.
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

#include <lib/geo/geo.h>

#include "AirspeedValidator.hpp"

using namespace time_literals;

class AirspeedValidatorLoadFactorTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		_validator.set_airspeed_stall(kStallAirspeed);
		_validator.set_checks_fail_delay(kChecksFailDelay);
		_validator.set_enable_load_factor_check(true);

		// run on ground first such that the checks have passed once before the flight starts
		for (int i = 0; i < 10; i++) {
			update(0.f, 1.f, false);
		}

		ASSERT_TRUE(_validator.get_airspeed_valid());
	}

	void update(float indicated_airspeed, float load_factor, bool in_fixed_wing_flight, bool ground_contact = false)
	{
		_timestamp += kSampleInterval;

		airspeed_validator_update_data input_data{};
		input_data.timestamp = _timestamp;
		input_data.airspeed_indicated_raw = indicated_airspeed;
		input_data.airspeed_true_raw = indicated_airspeed;
		input_data.airspeed_timestamp = _timestamp;
		input_data.q_att = matrix::Quatf();
		input_data.air_pressure_pa = 101325.f;
		input_data.air_temperature_celsius = 15.f;
		input_data.accel_z = -load_factor * CONSTANTS_ONE_G;
		input_data.in_fixed_wing_flight = in_fixed_wing_flight;
		input_data.ground_contact = ground_contact;

		_validator.update_airspeed_validator(input_data);
	}

	static constexpr float kStallAirspeed = 17.f;
	static constexpr float kCruiseAirspeed = 20.f;
	static constexpr float kChecksFailDelay = 1.f;
	static constexpr uint64_t kSampleInterval = 100_ms;

	AirspeedValidator _validator;
	uint64_t _timestamp{1_s};
};

TEST_F(AirspeedValidatorLoadFactorTest, singleLowAirspeedSampleAfterLaunch)
{
	// GIVEN: the check starts right after launch, while the airspeed reading has not caught up yet
	update(2.4f, 1.7f, true);

	// WHEN: all following samples are at cruise airspeed in level flight
	for (int i = 0; i < 50; i++) {
		update(kCruiseAirspeed, 1.f, true);

		// THEN: the single sample does not invalidate the airspeed
		EXPECT_TRUE(_validator.get_airspeed_valid()) << "sample " << i;
	}
}

TEST_F(AirspeedValidatorLoadFactorTest, blockedSensorInCruise)
{
	// GIVEN: level cruise flight with a healthy sensor
	for (int i = 0; i < 50; i++) {
		update(kCruiseAirspeed, 1.f, true);
	}

	ASSERT_TRUE(_validator.get_airspeed_valid());

	// WHEN: the airspeed reading drops to zero
	const uint64_t time_blocked = _timestamp;

	while (_validator.get_airspeed_valid() && (_timestamp - time_blocked) < 5_s) {
		update(0.f, 1.f, true);
	}

	// THEN: the airspeed is invalidated shortly after the fail delay
	EXPECT_FALSE(_validator.get_airspeed_valid());
	EXPECT_LE(_timestamp - time_blocked, static_cast<uint64_t>(kChecksFailDelay * 1_s) + 500_ms);
}

TEST_F(AirspeedValidatorLoadFactorTest, groundContactDisablesCheck)
{
	// GIVEN: level cruise flight with a healthy sensor
	for (int i = 0; i < 80; i++) {
		update(kCruiseAirspeed, 1.f, true);
	}

	ASSERT_TRUE(_validator.get_airspeed_valid());

	// WHEN: the land detector reports ground contact, the airspeed collapses and the vehicle is still considered flying
	const uint64_t time_contact = _timestamp;

	while ((_timestamp - time_contact) < 5_s) {
		update(0.f, 1.5f, true, true);

		// THEN: the load factor check does not invalidate the airspeed
		EXPECT_TRUE(_validator.get_airspeed_valid());
	}
}

TEST_F(AirspeedValidatorLoadFactorTest, checkResumesAfterGroundContact)
{
	// GIVEN: ground contact was reported in flight
	for (int i = 0; i < 80; i++) {
		update(kCruiseAirspeed, 1.f, true);
	}

	for (int i = 0; i < 30; i++) {
		update(0.f, 1.f, true, true);
	}

	ASSERT_TRUE(_validator.get_airspeed_valid());

	// WHEN: ground contact is no longer reported and the airspeed stays at zero
	const uint64_t time_cleared = _timestamp;

	while ((_timestamp - time_cleared) < 6_s) {
		update(0.f, 1.f, true);
	}

	// THEN: the load factor check is active again and invalidates the airspeed
	EXPECT_FALSE(_validator.get_airspeed_valid());
}

class AirspeedValidatorScaleCheckTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		_validator.set_tas_scale_apply(2);
		_validator.set_wind_estimator_tas_scale_init(kScaleInit);
		_validator.set_scale_init(kScaleInit);
		_validator.set_CAS_scale_validated(kScaleInit);
	}

	// fly with constant true airspeed and wind, with a sensor that under-reads by kScaleTrue
	void fly(float duration_s, float roll, float yaw_rate)
	{
		const int steps = static_cast<int>(duration_s / kDt);

		for (int i = 0; i < steps; i++) {
			_timestamp += kSampleInterval;
			_heading = matrix::wrap_pi(_heading + yaw_rate * kDt);

			const float airspeed_raw = kTrueAirspeed / kScaleTrue;

			airspeed_validator_update_data input_data{};
			input_data.timestamp = _timestamp;
			input_data.airspeed_indicated_raw = airspeed_raw;
			input_data.airspeed_true_raw = airspeed_raw;
			input_data.airspeed_timestamp = _timestamp;
			input_data.ground_velocity = matrix::Vector3f(kTrueAirspeed * cosf(_heading) + _wind_north,
						     kTrueAirspeed * sinf(_heading) + _wind_east, 0.f);
			input_data.gnss_valid = true;
			input_data.lpos_evh = 0.3f;
			input_data.lpos_evv = 0.3f;
			input_data.q_att = matrix::Quatf(matrix::Eulerf(roll, 0.f, _heading));
			input_data.air_pressure_pa = 101325.f;
			input_data.air_temperature_celsius = 15.f;
			input_data.accel_z = -CONSTANTS_ONE_G;
			input_data.in_fixed_wing_flight = true;

			_validator.update_airspeed_validator(input_data);
		}
	}

	void flyStraight(float duration_s) { fly(duration_s, 0.f, 0.f); }

	// coordinated turn to the right by the given heading change
	void turn(float heading_change)
	{
		const float yaw_rate = CONSTANTS_ONE_G * tanf(kTurnRoll) / kTrueAirspeed;
		fly(heading_change / yaw_rate, kTurnRoll, yaw_rate);
	}

	static constexpr float kScaleInit = 1.f;
	static constexpr float kScaleTrue = 1.15f;
	static constexpr float kTrueAirspeed = 20.f;
	static constexpr float kTurnRoll = math::radians(30.f);
	static constexpr float kDt = 0.1f;
	static constexpr uint64_t kSampleInterval = 100_ms;

	AirspeedValidator _validator;
	uint64_t _timestamp{1_s};
	float _heading{0.f};
	float _wind_north{3.f};
	float _wind_east{-4.f};
};

TEST_F(AirspeedValidatorScaleCheckTest, straightFlightDoesNotUpdateScale)
{
	// WHEN: flying straight for longer than the scale check window
	flyStraight(250.f);

	// THEN: neither the full circle nor the partial check can run, the scale is not updated
	EXPECT_FLOAT_EQ(_validator.get_CAS_scale_validated(), kScaleInit);
}

TEST_F(AirspeedValidatorScaleCheckTest, smallHeadingChangeDoesNotUpdateScale)
{
	// WHEN: the legs flown within the scale check window span only 30° of heading
	flyStraight(20.f);
	turn(math::radians(15.f));
	flyStraight(20.f);
	turn(math::radians(15.f));
	flyStraight(100.f);

	// THEN: the partial check does not run, the scale is not updated
	EXPECT_FLOAT_EQ(_validator.get_CAS_scale_validated(), kScaleInit);
}

TEST_F(AirspeedValidatorScaleCheckTest, partialCircleUpdatesScale)
{
	// WHEN: three legs spanning 80° of heading are flown within the scale check window
	flyStraight(20.f);
	turn(math::radians(40.f));
	flyStraight(20.f);
	turn(math::radians(40.f));
	flyStraight(20.f);

	// THEN: the scale is not updated before the window has elapsed
	EXPECT_FLOAT_EQ(_validator.get_CAS_scale_validated(), kScaleInit);

	// WHEN: the window elapses
	flyStraight(60.f);

	// THEN: the partial check moves the scale towards the true one, limited to a single step
	EXPECT_GT(_validator.get_CAS_scale_validated(), kScaleInit);
	EXPECT_LE(_validator.get_CAS_scale_validated(), kScaleInit + 0.05f + FLT_EPSILON);
}

TEST_F(AirspeedValidatorScaleCheckTest, changingWindDoesNotUpdateScale)
{
	// WHEN: the same three legs are flown, but the wind changes between them
	flyStraight(20.f);
	turn(math::radians(40.f));
	_wind_north += 3.f;
	flyStraight(20.f);
	turn(math::radians(40.f));
	_wind_east += 3.f;
	flyStraight(80.f);

	// THEN: the legs do not agree on one scale and wind, the scale is not updated
	EXPECT_FLOAT_EQ(_validator.get_CAS_scale_validated(), kScaleInit);
}

TEST_F(AirspeedValidatorScaleCheckTest, fullCircleUpdatesScale)
{
	// WHEN: full circles are flown within the scale check window
	turn(math::radians(360.f * 4.f));

	// THEN: the full circle check moves the scale towards the true one
	EXPECT_GT(_validator.get_CAS_scale_validated(), kScaleInit);
	EXPECT_LE(_validator.get_CAS_scale_validated(), kScaleTrue + 0.05f);
}
