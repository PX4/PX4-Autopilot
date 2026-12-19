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

#include "AltitudeReference.hpp"

using Report = HoldingAltitudeResolver::Report;

static position_setpoint_s amsl(float alt)
{
	position_setpoint_s sp{};
	sp.valid = true;
	set_setpoint_altitude_amsl(sp, alt);
	return sp;
}

static position_setpoint_s terrain(float alt)
{
	position_setpoint_s sp{};
	sp.valid = true;
	set_setpoint_altitude_terrain(sp, alt);
	return sp;
}

TEST(AltitudeReferenceTest, SetpointHelpers)
{
	position_setpoint_s unset{};
	unset.alt = 480.f;
	EXPECT_FALSE(setpoint_altitude_is_valid(unset));
	EXPECT_FALSE(setpoint_altitude_is_amsl(unset));
	EXPECT_FALSE(setpoint_altitude_is_terrain(unset));

	EXPECT_TRUE(setpoint_altitude_is_amsl(amsl(500.f)));
	EXPECT_TRUE(setpoint_altitude_is_terrain(terrain(30.f)));
	EXPECT_FALSE(setpoint_altitude_is_valid(amsl(NAN)));

	position_setpoint_s position = terrain(30.f);
	position.lat = 47.0;
	position.lon = 8.0;
	EXPECT_TRUE(setpoint_position_is_finite(position));
	position.lon = static_cast<double>(NAN);
	EXPECT_FALSE(setpoint_position_is_finite(position));
}

TEST(AltitudeReferenceTest, ReferenceFromGlobalPosition)
{
	vehicle_global_position_s global_position{};
	global_position.alt = 450.f;
	global_position.terrain_alt = 430.f;
	global_position.terrain_alt_valid = true;
	AltitudeReference reference = AltitudeReference::fromGlobalPosition(global_position);
	EXPECT_FLOAT_EQ(reference.vehicle_amsl, 450.f);
	EXPECT_FLOAT_EQ(reference.terrain_amsl, 430.f);

	// an estimate that is not valid is never used
	global_position.terrain_alt_valid = false;
	reference = AltitudeReference::fromGlobalPosition(global_position);
	EXPECT_FALSE(PX4_ISFINITE(reference.terrain_amsl));
}

TEST(AltitudeReferenceTest, ReferenceResolvesSetpoints)
{
	const AltitudeReference reference{450.f, 430.f};

	EXPECT_FLOAT_EQ(reference.setpointAmsl(amsl(500.f)), 500.f);
	EXPECT_FLOAT_EQ(reference.setpointAboveVehicle(amsl(500.f)), 50.f);
	EXPECT_FLOAT_EQ(reference.setpointAboveTerrain(amsl(500.f)), 70.f);

	EXPECT_FLOAT_EQ(reference.setpointAmsl(terrain(30.f)), 460.f);
	EXPECT_FLOAT_EQ(reference.setpointAboveVehicle(terrain(30.f)), 10.f);
	EXPECT_FLOAT_EQ(reference.setpointAboveTerrain(terrain(30.f)), 30.f);

	EXPECT_FLOAT_EQ(reference.vehicleAboveTerrain(), 20.f);

	// an unset reference has no altitude
	position_setpoint_s unset{};
	unset.alt = 480.f;
	EXPECT_FALSE(PX4_ISFINITE(reference.setpointAmsl(unset)));
}

TEST(AltitudeReferenceTest, ReferenceWithoutTerrain)
{
	const AltitudeReference reference{450.f, NAN};

	// only what does not depend on the terrain is known
	EXPECT_FLOAT_EQ(reference.setpointAmsl(amsl(500.f)), 500.f);
	EXPECT_FALSE(PX4_ISFINITE(reference.setpointAboveTerrain(amsl(500.f))));
	EXPECT_FALSE(PX4_ISFINITE(reference.setpointAmsl(terrain(30.f))));
	EXPECT_FALSE(PX4_ISFINITE(reference.setpointAboveVehicle(terrain(30.f))));
	EXPECT_FLOAT_EQ(reference.setpointAboveTerrain(terrain(30.f)), 30.f);
	EXPECT_FALSE(PX4_ISFINITE(reference.vehicleAboveTerrain()));
}

TEST(HoldingAltitudeResolverTest, AmslSetpointUnchanged)
{
	HoldingAltitudeResolver resolver;
	resolver.update({450.f, 430.f}, amsl(500.f));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(amsl(500.f)), 500.f);
	EXPECT_FLOAT_EQ(resolver.setpointAboveVehicle(amsl(500.f)), 50.f);
	EXPECT_FALSE(resolver.followsTerrain(amsl(500.f)));
	EXPECT_FLOAT_EQ(resolver.setpointInReference(amsl(500.f)), 500.f);
	EXPECT_FALSE(PX4_ISFINITE(resolver.followedTerrainAltitude(amsl(500.f))));
	EXPECT_EQ(resolver.takeReport(), Report::kNone);
}

TEST(HoldingAltitudeResolverTest, FollowsTerrain)
{
	HoldingAltitudeResolver resolver;
	const position_setpoint_s current = terrain(30.f);
	resolver.update({450.f, 430.f}, current);

	EXPECT_TRUE(resolver.followsTerrain(current));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(current), 460.f);
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(terrain(40.f)), 470.f); // e.g. the next setpoint
	EXPECT_FLOAT_EQ(resolver.setpointAboveVehicle(current), 10.f);
	EXPECT_FLOAT_EQ(resolver.setpointInReference(current), 30.f);
	EXPECT_FLOAT_EQ(resolver.followedTerrainAltitude(current), 430.f);

	// the same setpoint follows the terrain on the next updates
	resolver.update({450.f, 410.f}, current);
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(current), 440.f);
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(amsl(500.f)), 500.f);
	EXPECT_EQ(resolver.takeReport(), Report::kNone);
}

TEST(HoldingAltitudeResolverTest, InvalidSetpointDoesNotHold)
{
	HoldingAltitudeResolver resolver;

	// an invalid terrain-relative current setpoint is not flown: nothing is held
	position_setpoint_s invalid = terrain(30.f);
	invalid.valid = false;
	resolver.update({450.f, NAN}, invalid);
	EXPECT_FALSE(PX4_ISFINITE(resolver.holdAltitude()));
	EXPECT_EQ(resolver.takeReport(), Report::kNone);

	// an unset reference has no altitude to fly
	position_setpoint_s unset{};
	unset.valid = true;
	unset.alt = 480.f;
	EXPECT_FALSE(resolver.followsTerrain(unset));
	EXPECT_FALSE(PX4_ISFINITE(resolver.setpointAmsl(unset)));
}

TEST(HoldingAltitudeResolverTest, HoldVehicleAltitudeWithoutTerrain)
{
	HoldingAltitudeResolver resolver;
	resolver.update({450.f, NAN}, terrain(30.f)); // never a terrain estimate

	// the terrain-relative setpoints hold the vehicle altitude, not the previous setpoint
	EXPECT_FALSE(resolver.followsTerrain(terrain(30.f)));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(terrain(30.f)), 450.f);
	EXPECT_FLOAT_EQ(resolver.setpointInReference(terrain(30.f)), 450.f); // AMSL while holding
	EXPECT_FALSE(PX4_ISFINITE(resolver.followedTerrainAltitude(terrain(30.f))));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(terrain(40.f)), 450.f);
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(amsl(500.f)), 500.f);
	EXPECT_FLOAT_EQ(resolver.holdAltitude(), 450.f);
	EXPECT_EQ(resolver.takeReport(), Report::kHoldingAltitude);
	EXPECT_EQ(resolver.takeReport(), Report::kNone);

	// the held altitude does not follow the vehicle
	resolver.update({460.f, NAN}, terrain(30.f));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(terrain(30.f)), 450.f);
	EXPECT_FLOAT_EQ(resolver.setpointAboveVehicle(terrain(30.f)), -10.f);

	// nor change on the next terrain-relative item, reported only once
	resolver.update({460.f, NAN}, terrain(20.f));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(terrain(20.f)), 450.f);
	EXPECT_EQ(resolver.takeReport(), Report::kNone);
}

TEST(HoldingAltitudeResolverTest, HoldEndsWhenTerrainValid)
{
	HoldingAltitudeResolver resolver;
	resolver.update({450.f, NAN}, terrain(30.f));
	EXPECT_EQ(resolver.takeReport(), Report::kHoldingAltitude);

	resolver.update({450.f, 410.f}, terrain(30.f));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(terrain(30.f)), 440.f);
	EXPECT_FALSE(PX4_ISFINITE(resolver.holdAltitude()));
	EXPECT_EQ(resolver.takeReport(), Report::kTerrainRegained);

	resolver.update({450.f, 410.f}, terrain(30.f));
	EXPECT_EQ(resolver.takeReport(), Report::kNone);
}

TEST(HoldingAltitudeResolverTest, LostWhileFollowingTerrainHoldsAltitude)
{
	HoldingAltitudeResolver resolver;
	resolver.update({450.f, 430.f}, terrain(30.f));
	EXPECT_EQ(resolver.takeReport(), Report::kNone);

	// lost with the vehicle at 470 m: all terrain-relative setpoints hold it, a lower one does not descend
	resolver.update({470.f, NAN}, terrain(30.f));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(terrain(30.f)), 470.f);
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(terrain(40.f)), 470.f);
	EXPECT_FLOAT_EQ(resolver.holdAltitude(), 470.f);
	EXPECT_EQ(resolver.takeReport(), Report::kHoldingAltitude);

	resolver.update({470.f, NAN}, terrain(10.f));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(terrain(10.f)), 470.f);
	EXPECT_EQ(resolver.takeReport(), Report::kNone);

	// valid again: reported once
	resolver.update({470.f, 430.f}, terrain(30.f));
	EXPECT_EQ(resolver.takeReport(), Report::kTerrainRegained);
	resolver.update({470.f, 430.f}, terrain(30.f));
	EXPECT_EQ(resolver.takeReport(), Report::kNone);

	// the next loss holds the vehicle altitude at that moment
	resolver.update({460.f, NAN}, terrain(30.f));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(terrain(30.f)), 460.f);
	EXPECT_EQ(resolver.takeReport(), Report::kHoldingAltitude);
}

TEST(HoldingAltitudeResolverTest, LostWhileFlyingAmslHoldsOnTerrainLeg)
{
	HoldingAltitudeResolver resolver;
	resolver.update({450.f, 430.f}, amsl(500.f));

	// lost while flying AMSL: nothing to report until a terrain leg needs it
	resolver.update({500.f, NAN}, amsl(500.f));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(amsl(500.f)), 500.f);
	EXPECT_EQ(resolver.takeReport(), Report::kNone);

	resolver.update({500.f, NAN}, terrain(30.f));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(terrain(30.f)), 500.f);
	EXPECT_EQ(resolver.takeReport(), Report::kHoldingAltitude);
}

TEST(HoldingAltitudeResolverTest, HoldRestartsAfterAmslSetpoint)
{
	HoldingAltitudeResolver resolver;
	resolver.update({450.f, NAN}, terrain(30.f));
	EXPECT_EQ(resolver.takeReport(), Report::kHoldingAltitude);

	resolver.update({450.f, NAN}, amsl(520.f));
	EXPECT_FALSE(PX4_ISFINITE(resolver.holdAltitude()));

	// the next terrain leg holds the vehicle altitude it starts at
	resolver.update({520.f, NAN}, terrain(30.f));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(terrain(30.f)), 520.f);
	EXPECT_EQ(resolver.takeReport(), Report::kHoldingAltitude);
}

TEST(HoldingAltitudeResolverTest, TerrainRelativeNotCurrentFollowsVehicle)
{
	HoldingAltitudeResolver resolver;

	// without terrain, a terrain-relative setpoint other than the current one has nothing held: the vehicle altitude
	resolver.update({450.f, NAN}, amsl(500.f));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(terrain(40.f)), 450.f);
	EXPECT_EQ(resolver.takeReport(), Report::kNone);
}

TEST(HoldingAltitudeResolverTest, NoVehicleAltitude)
{
	HoldingAltitudeResolver resolver;
	resolver.update({NAN, NAN}, terrain(30.f));

	// nothing to hold and no terrain: the terrain-relative setpoints have no valid altitude
	EXPECT_FALSE(PX4_ISFINITE(resolver.setpointAmsl(terrain(30.f))));
	EXPECT_FLOAT_EQ(resolver.setpointAmsl(amsl(500.f)), 500.f);
	EXPECT_EQ(resolver.takeReport(), Report::kNone);
}
