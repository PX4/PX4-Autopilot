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
		_validator.set_enabled_checks(airspeed_validator_status_s::AIRSPEED_CHECK_LOAD_FACTOR);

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

class AirspeedValidatorFirstPrincipleTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		_validator.set_checks_fail_delay(kChecksFailDelay);
		_validator.set_enabled_checks(airspeed_validator_status_s::AIRSPEED_CHECK_FIRST_PRINCIPLE);
		_validator.set_fp_limits(0.1f, -0.1f);
	}

	void fly(float duration_s, float throttle_integ, float pitch_integ, bool level_flight = true)
	{
		for (long i = 0; i < lroundf(duration_s * 10.f); i++) {
			_timestamp += 100_ms;

			airspeed_validator_update_data input_data{};
			input_data.timestamp = _timestamp;
			input_data.airspeed_indicated_raw = 20.f;
			input_data.airspeed_true_raw = 20.f;
			input_data.airspeed_timestamp = _timestamp;
			input_data.q_att = matrix::Quatf();
			input_data.air_pressure_pa = 101325.f;
			input_data.air_temperature_celsius = 15.f;
			input_data.accel_z = -CONSTANTS_ONE_G;
			input_data.in_fixed_wing_flight = true;
			input_data.fp_conditions_met = level_flight;
			input_data.tecs_throttle_integ = throttle_integ;
			input_data.tecs_pitch_integ = pitch_integ;

			_validator.update_airspeed_validator(input_data);
		}
	}

	static constexpr float kChecksFailDelay = 1.f;

	AirspeedValidator _validator;
	uint64_t _timestamp{1_s};
};

TEST_F(AirspeedValidatorFirstPrincipleTest, failsBeyondBothLimitsAfterLevelFlightTime)
{
	// GIVEN: both integrators beyond their limits
	// WHEN: level flight is shorter than the required level flight time
	fly(30.f, 0.15f, -0.15f);

	// THEN: the check is not active yet
	EXPECT_TRUE(_validator.get_airspeed_valid());

	// WHEN: level flight continues past it
	fly(35.f, 0.15f, -0.15f);

	// THEN: the airspeed is invalidated
	EXPECT_FALSE(_validator.get_airspeed_valid());
}

TEST_F(AirspeedValidatorFirstPrincipleTest, passesBeyondOneLimitAndOutsideLevelFlight)
{
	// GIVEN: only the throttle integrator beyond its limit
	fly(90.f, 1.f, -0.09f);
	EXPECT_TRUE(_validator.get_airspeed_valid());

	// GIVEN: only the pitch integrator beyond its limit
	fly(90.f, 0.09f, -1.f);
	EXPECT_TRUE(_validator.get_airspeed_valid());

	// GIVEN: both integrators beyond their limits, but no level flight
	fly(90.f, 0.2f, -0.2f, false);
	EXPECT_TRUE(_validator.get_airspeed_valid());

	// GIVEN: invalid integrators
	fly(90.f, NAN, NAN);
	EXPECT_TRUE(_validator.get_airspeed_valid());
}

TEST_F(AirspeedValidatorFirstPrincipleTest, levelFlightTimeRestartsAfterInterruption)
{
	// level flight (or sensor use) interrupted for one sample, then integrators beyond their limits for 50 s
	fly(65.f, 0.f, 0.f);
	fly(0.1f, 0.f, 0.f, false);
	fly(50.f, 0.15f, -0.15f);
	EXPECT_TRUE(_validator.get_airspeed_valid());
}

TEST_F(AirspeedValidatorFirstPrincipleTest, exceedanceShorterThanFailDelayPasses)
{
	fly(65.f, 0.f, 0.f);
	fly(kChecksFailDelay / 2.f, 0.15f, -0.15f);
	fly(30.f, 0.f, 0.f);
	EXPECT_TRUE(_validator.get_airspeed_valid());
}

TEST_F(AirspeedValidatorFirstPrincipleTest, failurePersistsUntilDisabled)
{
	_validator.set_checks_clear_delay(1.f);
	fly(65.f, 0.15f, -0.15f);
	fly(30.f, 0.f, 0.f, false);
	EXPECT_FALSE(_validator.get_airspeed_valid());

	_validator.set_enabled_checks(0);
	EXPECT_TRUE(_validator.get_airspeed_valid());

	_validator.set_enabled_checks(airspeed_validator_status_s::AIRSPEED_CHECK_FIRST_PRINCIPLE);
	fly(30.f, 0.15f, -0.15f);
	EXPECT_TRUE(_validator.get_airspeed_valid());
	fly(35.f, 0.15f, -0.15f);
	EXPECT_FALSE(_validator.get_airspeed_valid());
}

TEST_F(AirspeedValidatorLoadFactorTest, failureClearsAfterFixedWingFlight)
{
	// GIVEN: the load factor check invalidated the airspeed in flight
	static constexpr float kChecksClearDelay = 2.f;
	_validator.set_checks_clear_delay(kChecksClearDelay);

	for (int i = 0; i < 30; i++) {
		update(0.f, 1.f, true);
	}

	ASSERT_FALSE(_validator.get_airspeed_valid());

	// WHEN: the vehicle is no longer in fixed-wing flight for longer than the clear delay
	const uint64_t time_flight_end = _timestamp;

	while (_timestamp < time_flight_end + static_cast<uint64_t>(kChecksClearDelay * 1_s) + 500_ms) {
		update(0.f, 1.f, false);
	}

	// THEN: the airspeed is valid again
	EXPECT_TRUE(_validator.get_airspeed_valid());
}

TEST_F(AirspeedValidatorLoadFactorTest, disablingChecksRevalidates)
{
	// GIVEN: the load factor check invalidated the airspeed
	for (int i = 0; i < 30; i++) {
		update(0.f, 1.f, true);
	}

	ASSERT_FALSE(_validator.get_airspeed_valid());

	// WHEN: another check is disabled
	_validator.set_enabled_checks(airspeed_validator_status_s::AIRSPEED_CHECK_LOAD_FACTOR);

	// THEN: the airspeed stays invalid
	EXPECT_FALSE(_validator.get_airspeed_valid());

	// WHEN: the load factor check is disabled
	_validator.set_enabled_checks(0);

	// THEN: the airspeed is valid again
	EXPECT_TRUE(_validator.get_airspeed_valid());

	// WHEN: data is missing
	_validator.set_data_missing(_timestamp);
	_validator.set_enabled_checks(0);

	// THEN: the airspeed stays invalid even with all checks disabled and new data, until the clear delay has passed
	update(0.f, 1.f, true);
	EXPECT_FALSE(_validator.get_airspeed_valid());

	_validator.set_checks_clear_delay(1.f);

	for (int i = 0; i < 15; i++) {
		update(0.f, 1.f, true);
	}

	EXPECT_TRUE(_validator.get_airspeed_valid());

	// WHEN: the load factor check is enabled again
	_validator.set_enabled_checks(airspeed_validator_status_s::AIRSPEED_CHECK_LOAD_FACTOR);

	// THEN: it fails again after the fail delay
	update(0.f, 1.f, true);
	EXPECT_TRUE(_validator.get_airspeed_valid());

	for (int i = 0; i < 30; i++) {
		update(0.f, 1.f, true);
	}

	EXPECT_FALSE(_validator.get_airspeed_valid());
}
