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

#include <gtest/gtest.h>

#include "KinematicAirspeed.hpp"

#include <lib/geo/geo.h>

using matrix::Dcmf;
using matrix::Eulerf;
using matrix::Quatf;
using matrix::Vector3f;

static constexpr uint64_t kDtUs = 100000;

// Coordinated level turn at constant bank angle and true airspeed, zero angle of attack
static void coordinatedTurn(float airspeed, float bank, float heading, Vector3f &angular_velocity,
			    Vector3f &specific_force, Quatf &q)
{
	const float turn_rate = CONSTANTS_ONE_G * tanf(bank) / airspeed;
	angular_velocity = Vector3f(0.f, turn_rate * sinf(bank), turn_rate * cosf(bank));
	q = Quatf(Eulerf(bank, 0.f, heading));
	const Vector3f acceleration = angular_velocity.cross(Vector3f(airspeed, 0.f, 0.f));
	specific_force = acceleration - Dcmf(q).transpose() * Vector3f(0.f, 0.f, CONSTANTS_ONE_G);
}

TEST(KinematicAirspeedTest, CoordinatedTurn)
{
	KinematicAirspeed estimator;
	const float airspeed = 18.f;
	const float bank = math::radians(25.f);
	uint64_t t = 1000000;
	float heading = 0.f;

	for (int i = 0; i < 300; i++) {
		Vector3f angular_velocity, specific_force;
		Quatf q;
		coordinatedTurn(airspeed, bank, heading, angular_velocity, specific_force, q);
		estimator.update(t, angular_velocity, specific_force, q, true);
		heading += CONSTANTS_ONE_G * tanf(bank) / airspeed * kDtUs * 1e-6f;
		t += kDtUs;

		// the first sample initializes, then 10 s warm-up
		EXPECT_EQ(PX4_ISFINITE(estimator.getTrueAirspeed()), i >= 100) << i;
	}

	EXPECT_NEAR(estimator.getTrueAirspeed(), airspeed, 0.01f * airspeed);
	EXPECT_LT(estimator.getTrueAirspeedStd(), 0.05f * airspeed);
}

TEST(KinematicAirspeedTest, StraightFlightIsUncertain)
{
	KinematicAirspeed estimator;
	uint64_t t = 1000000;
	uint32_t seed = 1;
	auto uniform_noise = [&seed]() {
		seed = seed * 1664525u + 1013904223u;
		return static_cast<float>(seed >> 8) / static_cast<float>(1u << 24) - 0.5f;
	};

	for (int i = 0; i < 300; i++) {
		// independent sensor noise only, no turn
		const Vector3f angular_velocity(0.f, 0.02f * uniform_noise(), 0.02f * uniform_noise());
		const Vector3f accel_noise(0.f, 0.2f * uniform_noise(), 0.2f * uniform_noise());
		const Quatf q(Eulerf(0.f, math::radians(3.f), 0.f));
		const Vector3f specific_force = -(Dcmf(q).transpose() * Vector3f(0.f, 0.f, CONSTANTS_ONE_G)) + accel_noise;
		estimator.update(t, angular_velocity, specific_force, q, true);
		t += kDtUs;
	}

	// no reliable estimate without excitation
	const float airspeed = estimator.getTrueAirspeed();
	const float airspeed_std = estimator.getTrueAirspeedStd();
	EXPECT_TRUE(!PX4_ISFINITE(airspeed) || airspeed_std > 0.2f * fabsf(airspeed));
}

TEST(KinematicAirspeedTest, ResetOutsideFixedWingFlight)
{
	KinematicAirspeed estimator;
	uint64_t t = 1000000;
	float heading = 0.f;

	for (int i = 0; i < 200; i++) {
		Vector3f angular_velocity, specific_force;
		Quatf q;
		coordinatedTurn(16.f, math::radians(30.f), heading, angular_velocity, specific_force, q);
		estimator.update(t, angular_velocity, specific_force, q, true);
		t += kDtUs;
	}

	EXPECT_TRUE(PX4_ISFINITE(estimator.getTrueAirspeed()));

	estimator.update(t, Vector3f(), Vector3f(0.f, 0.f, -CONSTANTS_ONE_G), Quatf(), false);
	EXPECT_FALSE(PX4_ISFINITE(estimator.getTrueAirspeed()));
	EXPECT_FALSE(PX4_ISFINITE(estimator.getTrueAirspeedStd()));
}

TEST(KinematicAirspeedTest, JitterKeepsEstimateGapResets)
{
	KinematicAirspeed estimator;
	uint64_t t = 1000000;
	Vector3f angular_velocity, specific_force;
	Quatf q;
	coordinatedTurn(16.f, math::radians(30.f), 0.f, angular_velocity, specific_force, q);

	for (int i = 0; i < 200; i++) {
		estimator.update(t, angular_velocity, specific_force, q, true);
		t += kDtUs;
	}

	// one cycle 60 ms late, the next one on schedule
	t += 60000;
	estimator.update(t, angular_velocity, specific_force, q, true);
	t += kDtUs - 60000;
	estimator.update(t, angular_velocity, specific_force, q, true);
	EXPECT_TRUE(PX4_ISFINITE(estimator.getTrueAirspeed()));

	t += 5 * kDtUs;
	estimator.update(t, angular_velocity, specific_force, q, true);
	EXPECT_FALSE(PX4_ISFINITE(estimator.getTrueAirspeed()));
}

TEST(KinematicAirspeedTest, HoldsEstimateAfterTurn)
{
	KinematicAirspeed estimator;
	const float airspeed = 20.f;
	uint64_t t = 1000000;
	float heading = 0.f;

	for (int i = 0; i < 300; i++) {
		Vector3f angular_velocity, specific_force;
		Quatf q;
		coordinatedTurn(airspeed, math::radians(25.f), heading, angular_velocity, specific_force, q);
		estimator.update(t, angular_velocity, specific_force, q, true);
		heading += CONSTANTS_ONE_G * tanf(math::radians(25.f)) / airspeed * kDtUs * 1e-6f;
		t += kDtUs;
	}

	const float std_turn = estimator.getTrueAirspeedStd();

	// 30 s straight and level: no information, the estimate holds and its uncertainty grows
	for (int i = 0; i < 300; i++) {
		const Quatf q(Eulerf(0.f, 0.f, heading));
		estimator.update(t, Vector3f(), -(Dcmf(q).transpose() * Vector3f(0.f, 0.f, CONSTANTS_ONE_G)), q, true);
		t += kDtUs;
	}

	EXPECT_NEAR(estimator.getTrueAirspeed(), airspeed, 0.1f);
	EXPECT_GT(estimator.getTrueAirspeedStd(), std_turn);
}
