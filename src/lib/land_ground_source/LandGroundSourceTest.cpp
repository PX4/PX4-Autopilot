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

#include "LandGroundSource.hpp"

static constexpr int32_t kAllSources = 0b11111;
static constexpr float kVehicleZ = -50.f;

static LandGroundReferences allValid()
{
	LandGroundReferences references;
	references.dist_bottom = 48.f;
	references.landing_target_z = 3.f;
	references.landing_waypoint_z = 2.f;
	references.home_z = 1.f;
	return references;
}

static void expectSource(const HeightAboveGround &result, LandGroundSource source, float height)
{
	EXPECT_EQ(result.source, source);
	EXPECT_FLOAT_EQ(result.height, height);
}

TEST(LandGroundSourceTest, PriorityOrder)
{
	LandGroundReferences references = allValid();
	expectSource(selectHeightAboveGround(kAllSources, kVehicleZ, references), LandGroundSource::DistanceSensor, 48.f);

	references.dist_bottom = NAN;
	expectSource(selectHeightAboveGround(kAllSources, kVehicleZ, references), LandGroundSource::LandingTarget, 53.f);

	references.landing_target_z = NAN;
	expectSource(selectHeightAboveGround(kAllSources, kVehicleZ, references), LandGroundSource::LandingWaypoint, 52.f);

	references.landing_waypoint_z = NAN;
	expectSource(selectHeightAboveGround(kAllSources, kVehicleZ, references), LandGroundSource::Home, 51.f);

	references.home_z = NAN;
	expectSource(selectHeightAboveGround(kAllSources, kVehicleZ, references), LandGroundSource::EKFStart, 50.f);
}

TEST(LandGroundSourceTest, DisabledSourcesSkipped)
{
	const LandGroundReferences references = allValid();
	const int32_t home_only = static_cast<int32_t>(LandGroundSource::Home);
	expectSource(selectHeightAboveGround(home_only, kVehicleZ, references), LandGroundSource::Home, 51.f);

	const int32_t target_and_ekf = static_cast<int32_t>(LandGroundSource::LandingTarget)
				       | static_cast<int32_t>(LandGroundSource::EKFStart);
	expectSource(selectHeightAboveGround(target_and_ekf, kVehicleZ, references), LandGroundSource::LandingTarget, 53.f);
}

TEST(LandGroundSourceTest, NoValidSource)
{
	const HeightAboveGround none_enabled = selectHeightAboveGround(0, kVehicleZ, allValid());
	EXPECT_EQ(none_enabled.source, LandGroundSource::None);
	EXPECT_TRUE(std::isnan(none_enabled.height));

	const int32_t distance_sensor_and_home = static_cast<int32_t>(LandGroundSource::DistanceSensor)
			| static_cast<int32_t>(LandGroundSource::Home);
	const HeightAboveGround all_invalid = selectHeightAboveGround(distance_sensor_and_home, kVehicleZ,
					      LandGroundReferences{});
	EXPECT_EQ(all_invalid.source, LandGroundSource::None);
	EXPECT_TRUE(std::isnan(all_invalid.height));
}

TEST(LandGroundSourceTest, InvalidVehicleZ)
{
	// The distance sensor does not need the local position
	LandGroundReferences references = allValid();
	expectSource(selectHeightAboveGround(kAllSources, NAN, references), LandGroundSource::DistanceSensor, 48.f);

	references.dist_bottom = NAN;
	const HeightAboveGround result = selectHeightAboveGround(kAllSources, NAN, references);
	EXPECT_EQ(result.source, LandGroundSource::None);
	EXPECT_TRUE(std::isnan(result.height));
}

static constexpr hrt_abstime kNow = 10'000'000;

static vehicle_local_position_s validLocalPosition()
{
	vehicle_local_position_s lpos{};
	lpos.z_valid = true;
	lpos.z = kVehicleZ;
	lpos.dist_bottom_valid = true;
	lpos.dist_bottom_sensor_bitfield = vehicle_local_position_s::DIST_BOTTOM_SENSOR_RANGE;
	lpos.dist_bottom = 48.f;
	return lpos;
}

static landing_target_pose_s validTarget()
{
	landing_target_pose_s target{};
	target.timestamp = kNow - kDefaultLandGroundTargetTimeout / 2;
	target.abs_pos_valid = true;
	target.z_abs = 3.f;
	return target;
}

static home_position_s validHome()
{
	home_position_s home{};
	home.valid_alt = true;
	home.z = 1.f;
	return home;
}

TEST(LandGroundSourceTest, ReferencesAllValid)
{
	const LandGroundReferences references = makeLandGroundReferences(validLocalPosition(), validTarget(), validHome(),
						2.f, kDefaultLandGroundTargetTimeout, kNow);
	EXPECT_FLOAT_EQ(references.dist_bottom, 48.f);
	EXPECT_FLOAT_EQ(references.landing_target_z, 3.f);
	EXPECT_FLOAT_EQ(references.landing_waypoint_z, 2.f);
	EXPECT_FLOAT_EQ(references.home_z, 1.f);
}

TEST(LandGroundSourceTest, DistanceSensorChecks)
{
	vehicle_local_position_s lpos = validLocalPosition();
	lpos.dist_bottom_sensor_bitfield = 0; // terrain estimate without a range sensor
	EXPECT_TRUE(std::isnan(makeLandGroundReferences(lpos, validTarget(), validHome(), 2.f, kDefaultLandGroundTargetTimeout, kNow).dist_bottom));

	lpos = validLocalPosition();
	lpos.dist_bottom_valid = false;
	EXPECT_TRUE(std::isnan(makeLandGroundReferences(lpos, validTarget(), validHome(), 2.f, kDefaultLandGroundTargetTimeout, kNow).dist_bottom));
}

TEST(LandGroundSourceTest, LandingTargetChecks)
{
	landing_target_pose_s target = validTarget();
	target.abs_pos_valid = false;
	EXPECT_TRUE(std::isnan(makeLandGroundReferences(validLocalPosition(), target, validHome(), 2.f, kDefaultLandGroundTargetTimeout,
			       kNow).landing_target_z));

	target = validTarget();
	target.timestamp = kNow - kDefaultLandGroundTargetTimeout;
	EXPECT_TRUE(std::isnan(makeLandGroundReferences(validLocalPosition(), target, validHome(), 2.f, kDefaultLandGroundTargetTimeout,
			       kNow).landing_target_z));

	target = validTarget();
	target.timestamp = 0;
	EXPECT_TRUE(std::isnan(makeLandGroundReferences(validLocalPosition(), target, validHome(), 2.f, kDefaultLandGroundTargetTimeout,
			       kNow).landing_target_z));

	target = validTarget();
	target.z_abs = kVehicleZ - 1.f; // above the vehicle
	EXPECT_TRUE(std::isnan(makeLandGroundReferences(validLocalPosition(), target, validHome(), 2.f, kDefaultLandGroundTargetTimeout,
			       kNow).landing_target_z));
}

TEST(LandGroundSourceTest, LandingWaypointChecks)
{
	EXPECT_TRUE(std::isnan(makeLandGroundReferences(validLocalPosition(), validTarget(), validHome(), NAN, kDefaultLandGroundTargetTimeout,
			       kNow).landing_waypoint_z));

	// above the vehicle
	EXPECT_TRUE(std::isnan(makeLandGroundReferences(validLocalPosition(), validTarget(), validHome(), kVehicleZ - 1.f,
			       kDefaultLandGroundTargetTimeout,
			       kNow).landing_waypoint_z));
}

TEST(LandGroundSourceTest, HomeChecks)
{
	home_position_s home = validHome();
	home.valid_alt = false;
	EXPECT_TRUE(std::isnan(makeLandGroundReferences(validLocalPosition(), validTarget(), home, 2.f, kDefaultLandGroundTargetTimeout,
			       kNow).home_z));
}

TEST(LandGroundSourceTest, InvalidVehicleAltitudeRejectsReferencesBelowVehicle)
{
	vehicle_local_position_s lpos = validLocalPosition();
	lpos.z_valid = false;
	const LandGroundReferences references = makeLandGroundReferences(lpos, validTarget(), validHome(), 2.f, kDefaultLandGroundTargetTimeout,
						kNow);
	EXPECT_FLOAT_EQ(references.dist_bottom, 48.f);
	EXPECT_TRUE(std::isnan(references.landing_target_z));
	EXPECT_TRUE(std::isnan(references.landing_waypoint_z));
	EXPECT_FLOAT_EQ(references.home_z, 1.f);
}

TEST(LandGroundSourceTest, LandingTargetTimeout)
{
	static constexpr hrt_abstime kShortTimeout = 500'000;
	static constexpr hrt_abstime kLongTimeout = 5'000'000;
	landing_target_pose_s target = validTarget();
	target.timestamp = kNow - 1'000'000;
	EXPECT_TRUE(std::isnan(makeLandGroundReferences(validLocalPosition(), target, validHome(), 2.f,
			       kShortTimeout, kNow).landing_target_z));
	EXPECT_FLOAT_EQ(makeLandGroundReferences(validLocalPosition(), target, validHome(), 2.f, kLongTimeout,
			kNow).landing_target_z, 3.f);
}
