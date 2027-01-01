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

#include "GroundImpactDetector.hpp"

using namespace land_detector;
using namespace time_literals;

class GroundImpactDetectorTest : public ::testing::Test
{
public:
	bool update(float load_factor, bool landed = kNotLanded, bool speed_indicates_flight = kSpeedLow)
	{
		_now += kUpdateInterval;
		return _detector.update(_now, load_factor * CONSTANTS_ONE_G, _armed, landed, speed_indicates_flight);
	}

	bool updateFor(hrt_abstime duration, float load_factor, bool landed = kNotLanded,
		       bool speed_indicates_flight = kSpeedLow)
	{
		return updateUntil(_now + duration, load_factor, landed, speed_indicates_flight);
	}

	bool updateUntil(hrt_abstime time, float load_factor, bool landed = kNotLanded,
			 bool speed_indicates_flight = kSpeedLow)
	{
		bool ground_contact = false;

		while (_now < time) {
			ground_contact = update(load_factor, landed, speed_indicates_flight);
		}

		return ground_contact;
	}

	void cruise()
	{
		// level flight for longer than the arm time
		ASSERT_FALSE(updateFor(10_s, 1.f, kNotLanded, kSpeedHigh));
		ASSERT_FALSE(_detector.impactDetected());
	}

	// @return time of the impact
	hrt_abstime impactAfterCruise()
	{
		cruise();
		EXPECT_TRUE(update(6.f));
		return _now;
	}

	static constexpr bool kLanded = true;
	static constexpr bool kNotLanded = false;
	static constexpr bool kSpeedHigh = true;
	static constexpr bool kSpeedLow = false;

	static constexpr hrt_abstime kUpdateInterval = 50_ms; // slowest rate the land detector runs at

	GroundImpactDetector _detector;
	hrt_abstime _now{1_s};
	bool _armed{true};
};

TEST_F(GroundImpactDetectorTest, noGroundContactInLevelFlight)
{
	cruise();
}

TEST_F(GroundImpactDetectorTest, impactHeldUntilLanded)
{
	// GIVEN: cruise flight
	cruise();

	// WHEN: there is an impact of a single sample and the vehicle then lies still
	EXPECT_TRUE(update(6.f));
	const hrt_abstime time_impact = _now;

	// THEN: ground contact is held while the vehicle is not landed
	while (_now < time_impact + GroundImpactDetector::kGroundContactTimeout) {
		EXPECT_TRUE(update(1.f));
	}

	// AND: it ends once the vehicle is landed
	EXPECT_FALSE(update(1.f, kLanded));
}

TEST_F(GroundImpactDetectorTest, impactTimesOutWithoutLanding)
{
	// GIVEN: an impact after cruise flight
	cruise();
	EXPECT_TRUE(update(6.f));

	// WHEN: the vehicle is never detected as landed
	EXPECT_TRUE(updateFor(GroundImpactDetector::kGroundContactTimeout - 2 * kUpdateInterval, 1.f));

	// THEN: ground contact ends after the timeout
	EXPECT_FALSE(updateFor(4 * kUpdateInterval, 1.f));
}

TEST_F(GroundImpactDetectorTest, fastPullUpIsNoImpact)
{
	// GIVEN: cruise flight
	cruise();

	// WHEN: the load factor rises to 5 g within 0.3 s
	for (int i = 1; i <= 6; i++) {
		// THEN: no impact is detected
		EXPECT_FALSE(update(1.f + 4.f * i / 6.f, kNotLanded, kSpeedHigh));
	}

	EXPECT_FALSE(updateFor(1_s, 5.f, kNotLanded, kSpeedHigh));
}

TEST_F(GroundImpactDetectorTest, jumpInFlightIsRejectedBySpeed)
{
	// GIVEN: cruise flight
	cruise();

	// WHEN: the specific force jumps like in an impact but the vehicle keeps flying
	EXPECT_TRUE(update(6.f, kNotLanded, kSpeedHigh));

	// THEN: it is rejected after the confirmation time because the speed still indicates flight
	EXPECT_TRUE(updateFor(GroundImpactDetector::kSpeedRejectDelay - 2 * kUpdateInterval, 1.f, kNotLanded, kSpeedHigh));
	EXPECT_FALSE(updateFor(4 * kUpdateInterval, 1.f, kNotLanded, kSpeedHigh));
}

TEST_F(GroundImpactDetectorTest, impactKeptIfSpeedDropsBeforeConfirmation)
{
	// GIVEN: an impact after cruise flight
	cruise();
	EXPECT_TRUE(update(6.f, kNotLanded, kSpeedHigh));

	// WHEN: the vehicle is still fast for a moment and then comes to a stop
	EXPECT_TRUE(updateFor(1_s, 1.f, kNotLanded, kSpeedHigh));

	// THEN: ground contact is kept beyond the confirmation time
	EXPECT_TRUE(updateFor(GroundImpactDetector::kSpeedRejectDelay - 500_ms, 1.f, kNotLanded, kSpeedLow));
}

TEST_F(GroundImpactDetectorTest, slowLoadFactorRampIsNoImpact)
{
	// GIVEN: cruise flight
	cruise();

	// WHEN: the load factor ramps up to 5 g over 2 s and stays there
	for (int i = 1; i <= 40; i++) {
		EXPECT_FALSE(update(1.f + 0.1f * i, kNotLanded, kSpeedHigh));
	}

	// THEN: no impact is detected
	EXPECT_FALSE(updateFor(2_s, 5.f, kNotLanded, kSpeedHigh));
}

TEST_F(GroundImpactDetectorTest, launchAccelerationIsNoImpact)
{
	// GIVEN: the vehicle just left the ground
	EXPECT_FALSE(updateFor(1_s, 1.f, kLanded));
	EXPECT_FALSE(update(1.f));

	// WHEN: there is a large acceleration before the arm time has passed
	EXPECT_FALSE(update(10.f));

	// THEN: no impact is detected
	EXPECT_FALSE(updateFor(GroundImpactDetector::kArmTime - 1_s, 1.f));
}

TEST_F(GroundImpactDetectorTest, secondImpactRestartsTimeout)
{
	// GIVEN: an impact after cruise flight
	cruise();
	EXPECT_TRUE(update(6.f));

	// WHEN: the vehicle bounces and hits the ground again shortly before the timeout
	EXPECT_TRUE(updateFor(GroundImpactDetector::kGroundContactTimeout - 1_s, 1.f));
	EXPECT_TRUE(update(6.f));

	// THEN: ground contact is held beyond the timeout of the first impact
	EXPECT_TRUE(updateFor(2_s, 1.f));
}

TEST_F(GroundImpactDetectorTest, impactOutlastsGroundContactTimeout)
{
	// GIVEN: an impact after cruise flight
	const hrt_abstime time_impact = impactAfterCruise();
	EXPECT_TRUE(_detector.impactDetected());

	// WHEN: the vehicle stays slow and is not detected as landed before the ground contact timeout
	EXPECT_TRUE(updateUntil(time_impact + GroundImpactDetector::kGroundContactTimeout, 1.f));
	EXPECT_FALSE(updateFor(2_s, 1.f));

	// THEN: the impact is still reported
	EXPECT_TRUE(_detector.impactDetected());
}

TEST_F(GroundImpactDetectorTest, impactKeptWhileLandedUntilDisarm)
{
	// GIVEN: an impact after cruise flight and the vehicle detected as landed
	impactAfterCruise();
	EXPECT_FALSE(updateFor(10_s, 1.f, kLanded));

	// THEN: the impact is kept while landed and armed
	EXPECT_TRUE(_detector.impactDetected());

	// AND: it ends at disarm
	_armed = false;
	update(1.f, kLanded);
	EXPECT_FALSE(_detector.impactDetected());
}

TEST_F(GroundImpactDetectorTest, impactEndsAtTakeoffWhileLanded)
{
	// GIVEN: an impact after cruise flight and the vehicle detected as landed
	impactAfterCruise();
	updateFor(10_s, 1.f, kLanded);
	EXPECT_TRUE(_detector.impactDetected());

	// WHEN: the speed indicates flight again, e.g. during a takeoff run
	update(1.f, kLanded, kSpeedHigh);

	// THEN: the impact ends
	EXPECT_FALSE(_detector.impactDetected());
}

TEST_F(GroundImpactDetectorTest, impactRejectedBySpeed)
{
	// GIVEN: cruise flight
	cruise();

	// WHEN: the specific force jumps like in an impact but the vehicle keeps flying
	update(6.f, kNotLanded, kSpeedHigh);
	const hrt_abstime time_impact = _now;

	// THEN: the impact is reported until the speed can reject it
	updateUntil(time_impact + GroundImpactDetector::kSpeedRejectDelay, 1.f, kNotLanded, kSpeedHigh);
	EXPECT_TRUE(_detector.impactDetected());

	// AND: it ends once the speed rejects it
	update(1.f, kNotLanded, kSpeedHigh);
	EXPECT_FALSE(_detector.impactDetected());
}

TEST_F(GroundImpactDetectorTest, impactRejectedBySpeedAfterGroundContactTimeout)
{
	// GIVEN: an impact after cruise flight and low speed beyond the ground contact timeout
	const hrt_abstime time_impact = impactAfterCruise();
	updateUntil(time_impact + GroundImpactDetector::kGroundContactTimeout + 2_s, 1.f);
	EXPECT_TRUE(_detector.impactDetected());

	// WHEN: the speed indicates flight again
	update(1.f, kNotLanded, kSpeedHigh);

	// THEN: the impact ends without a new delay
	EXPECT_FALSE(_detector.impactDetected());
}

TEST_F(GroundImpactDetectorTest, noImpactDuringLaunch)
{
	// GIVEN: the vehicle just left the ground
	EXPECT_FALSE(updateFor(1_s, 1.f, kLanded));
	EXPECT_FALSE(update(1.f));

	// WHEN: there is a large acceleration before the arm time has passed
	EXPECT_FALSE(update(10.f));

	// THEN: no impact is reported
	EXPECT_FALSE(_detector.impactDetected());
}
