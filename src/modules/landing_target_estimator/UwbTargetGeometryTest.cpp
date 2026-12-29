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
 * @file UwbTargetGeometryTest.cpp
 * Unit tests for the UWB range and angle of arrival to body frame conversion.
 *
 * The bench cases put the landing pad 1.5 m below the antenna (reference mount, vehicle level).
 * The expected angles are the values the uwb_sr150 driver publishes for these positions.
 */

#include <gtest/gtest.h>

#include <lib/conversion/rotation.h>

#include "UwbTargetGeometry.hpp"

using landing_target_estimator::uwbTargetPositionBody;
using matrix::Dcmf;
using matrix::Vector3f;

namespace
{

constexpr float kMaxAngleDeg = 60.f;
constexpr float kTolM = 1e-3f;

// Angles that place the target at p_body for the reference mount (inverse of the conversion)
struct UwbSample {
	float range_m;
	float azimuth_deg;
	float elevation_deg;
};

UwbSample sampleFor(const Vector3f &p_body)
{
	const float r = p_body.norm();
	return UwbSample{r, math::degrees(atan2f(-p_body(1), p_body(2))), math::degrees(asinf(p_body(0) / r))};
}

void expectNear(const Vector3f &actual, const Vector3f &expected)
{
	EXPECT_NEAR(actual(0), expected(0), kTolM);
	EXPECT_NEAR(actual(1), expected(1), kTolM);
	EXPECT_NEAR(actual(2), expected(2), kTolM);
}

const Dcmf kNoRotation = get_rot_matrix(ROTATION_NONE);
const Vector3f kNoOffset{0.f, 0.f, 0.f};

} // namespace

TEST(UwbTargetGeometry, TargetOnBoresightIsBelow)
{
	// GIVEN: zero angles (target on the antenna boresight)
	Vector3f p;

	// WHEN: converting
	ASSERT_TRUE(uwbTargetPositionBody(1.5f, 0.f, 0.f, kMaxAngleDeg, kNoRotation, kNoOffset, p));

	// THEN: the target is straight down in body FRD
	expectNear(p, Vector3f{0.f, 0.f, 1.5f});
}

TEST(UwbTargetGeometry, BenchCasesReferenceMount)
{
	// Bench positions in body FRD: forward, left (negative y), and forward-left
	const Vector3f positions[] = {
		{1.f, 0.f, 1.5f},
		{0.f, -1.f, 1.5f},
		{1.f, -1.f, 1.5f},
	};

	for (const Vector3f &expected : positions) {
		const UwbSample s = sampleFor(expected);
		Vector3f p;
		ASSERT_TRUE(uwbTargetPositionBody(s.range_m, s.azimuth_deg, s.elevation_deg, kMaxAngleDeg, kNoRotation, kNoOffset,
						  p));
		expectNear(p, expected);
	}
}

TEST(UwbTargetGeometry, BenchCaseAnglesAreSpherical)
{
	// GIVEN: the forward-left bench position (1 m forward, 1 m left, 1.5 m below)
	const UwbSample s = sampleFor(Vector3f{1.f, -1.f, 1.5f});

	// THEN: azimuth is measured in the y-z plane and elevation out of it (not both 33.69 deg)
	EXPECT_NEAR(s.range_m, 2.0616f, 1e-3f);
	EXPECT_NEAR(s.azimuth_deg, 33.69f, 1e-2f);
	EXPECT_NEAR(s.elevation_deg, 29.02f, 1e-2f);
}

TEST(UwbTargetGeometry, SignConvention)
{
	Vector3f p;

	// Positive azimuth (driver convention): target on the left, negative y
	ASSERT_TRUE(uwbTargetPositionBody(2.f, 20.f, 0.f, kMaxAngleDeg, kNoRotation, kNoOffset, p));
	EXPECT_LT(p(1), 0.f);
	EXPECT_NEAR(p(0), 0.f, kTolM);

	// Positive elevation: target in front, positive x
	ASSERT_TRUE(uwbTargetPositionBody(2.f, 0.f, 20.f, kMaxAngleDeg, kNoRotation, kNoOffset, p));
	EXPECT_GT(p(0), 0.f);
	EXPECT_NEAR(p(1), 0.f, kTolM);
}

TEST(UwbTargetGeometry, KnownExample)
{
	// GIVEN: r = 1 m, azimuth 35 deg, elevation 25 deg (worked example of the design notes)
	Vector3f p;
	ASSERT_TRUE(uwbTargetPositionBody(1.f, 35.f, 25.f, kMaxAngleDeg, kNoRotation, kNoOffset, p));

	// THEN: x = sin(25), y = -cos(25) sin(35), z = cos(25) cos(35)
	expectNear(p, Vector3f{0.4226f, -0.5198f, 0.7424f});
	EXPECT_NEAR(p.norm(), 1.f, 1e-5f);
}

TEST(UwbTargetGeometry, RangeIsPreserved)
{
	// The conversion only rotates the measurement, so the length equals the range for every accepted angle
	for (float az = -60.f; az <= 60.f; az += 15.f) {
		for (float el = -60.f; el <= 60.f; el += 15.f) {
			Vector3f p;
			ASSERT_TRUE(uwbTargetPositionBody(3.f, az, el, kMaxAngleDeg, kNoRotation, kNoOffset, p));
			EXPECT_NEAR(p.norm(), 3.f, 1e-4f);
		}
	}
}

TEST(UwbTargetGeometry, LeverArmIsAddedInBodyFrame)
{
	// GIVEN: the antenna is 0.1 m forward and 0.05 m right of the vehicle center
	const Vector3f offset{0.1f, 0.05f, 0.f};
	Vector3f p;

	// WHEN: the target is straight below the antenna
	ASSERT_TRUE(uwbTargetPositionBody(1.5f, 0.f, 0.f, kMaxAngleDeg, kNoRotation, offset, p));

	// THEN: the target relative to the vehicle center includes the offset
	expectNear(p, Vector3f{0.1f, 0.05f, 1.5f});
}

TEST(UwbTargetGeometry, MountRotationIsAppliedSensorToBody)
{
	// GIVEN: the sensor is mounted with yaw 90 deg (sensor x points to body right)
	const Dcmf R_mount = get_rot_matrix(ROTATION_YAW_90);
	const UwbSample s = sampleFor(Vector3f{1.f, 0.f, 1.5f}); // 1 m along sensor x
	Vector3f p;

	// WHEN: converting
	ASSERT_TRUE(uwbTargetPositionBody(s.range_m, s.azimuth_deg, s.elevation_deg, kMaxAngleDeg, R_mount, kNoOffset, p));

	// THEN: the target is 1 m to the right of the vehicle
	expectNear(p, Vector3f{0.f, 1.f, 1.5f});
}

TEST(UwbTargetGeometry, AngleGate)
{
	Vector3f p;

	// Limits are inclusive
	EXPECT_TRUE(uwbTargetPositionBody(2.f, 60.f, -60.f, kMaxAngleDeg, kNoRotation, kNoOffset, p));

	// Outside the measuring range of the antenna
	EXPECT_FALSE(uwbTargetPositionBody(2.f, 60.5f, 0.f, kMaxAngleDeg, kNoRotation, kNoOffset, p));
	EXPECT_FALSE(uwbTargetPositionBody(2.f, -60.5f, 0.f, kMaxAngleDeg, kNoRotation, kNoOffset, p));
	EXPECT_FALSE(uwbTargetPositionBody(2.f, 0.f, 60.5f, kMaxAngleDeg, kNoRotation, kNoOffset, p));
	EXPECT_FALSE(uwbTargetPositionBody(2.f, 0.f, -60.5f, kMaxAngleDeg, kNoRotation, kNoOffset, p));
}

TEST(UwbTargetGeometry, NonFiniteInputIsRejected)
{
	const float nan = NAN;
	const float inf = INFINITY;
	const Vector3f untouched{7.f, 8.f, 9.f};

	const UwbSample bad_samples[] = {
		{nan, 0.f, 0.f},
		{1.f, nan, 0.f},
		{1.f, 0.f, nan},
		{inf, 0.f, 0.f},
		{1.f, inf, 0.f},
		{1.f, 0.f, -inf},
	};

	for (const UwbSample &s : bad_samples) {
		Vector3f p = untouched;
		EXPECT_FALSE(uwbTargetPositionBody(s.range_m, s.azimuth_deg, s.elevation_deg, kMaxAngleDeg, kNoRotation, kNoOffset,
						   p));
		// The output is not written for a rejected sample
		expectNear(p, untouched);
	}
}
