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

#include "TerrainAltitudeLatch.hpp"

using Report = TerrainAltitudeLatch::Report;

static vehicle_local_position_s localPosition(bool dist_bottom_valid, float dist_bottom, float z = -50.f)
{
	vehicle_local_position_s local_pos{};
	local_pos.z_global = true;
	local_pos.ref_alt = 400.f;
	local_pos.z = z; // 450 m AMSL by default
	local_pos.dist_bottom_valid = dist_bottom_valid;
	local_pos.dist_bottom = dist_bottom;
	return local_pos;
}

static position_setpoint_s amsl(float alt)
{
	position_setpoint_s sp{};
	sp.valid = true;
	sp.alt = alt;
	sp.alt_ref = position_setpoint_s::ALT_REF_AMSL;
	return sp;
}

static position_setpoint_s terrain(float alt)
{
	position_setpoint_s sp{};
	sp.valid = true;
	sp.alt = alt;
	sp.alt_ref = position_setpoint_s::ALT_REF_TERRAIN;
	return sp;
}

static position_setpoint_triplet_s terrainTriplet()
{
	position_setpoint_triplet_s triplet{};
	triplet.previous = amsl(500.f); // the AMSL item just completed
	triplet.current = terrain(30.f);
	triplet.next = terrain(40.f);
	return triplet;
}

TEST(TerrainAltitudeLatchTest, NeverValid)
{
	TerrainAltitudeLatch latch;
	EXPECT_FALSE(PX4_ISFINITE(latch.terrainAltitude()));
	EXPECT_FALSE(latch.isTerrainAltitudeValid());

	latch.toAmsl(terrainTriplet(), localPosition(false, 20.f));
	EXPECT_FALSE(PX4_ISFINITE(latch.terrainAltitude()));
}

TEST(TerrainAltitudeLatchTest, ValidThenLost)
{
	TerrainAltitudeLatch latch;
	latch.toAmsl(terrainTriplet(), localPosition(true, 20.f));
	EXPECT_TRUE(latch.isTerrainAltitudeValid());
	EXPECT_FLOAT_EQ(latch.terrainAltitude(), 430.f);

	// the estimate is lost: the last valid terrain altitude is not kept
	latch.toAmsl(terrainTriplet(), localPosition(false, 35.f));
	EXPECT_FALSE(latch.isTerrainAltitudeValid());
	EXPECT_FALSE(PX4_ISFINITE(latch.terrainAltitude()));

	// and known again once valid
	latch.toAmsl(terrainTriplet(), localPosition(true, 35.f));
	EXPECT_FLOAT_EQ(latch.terrainAltitude(), 415.f);
}

TEST(TerrainAltitudeLatchTest, NoGlobalReference)
{
	TerrainAltitudeLatch latch;
	vehicle_local_position_s local_pos = localPosition(true, 20.f);
	local_pos.z_global = false;
	latch.toAmsl(terrainTriplet(), local_pos);
	EXPECT_FALSE(latch.isTerrainAltitudeValid());
	EXPECT_FALSE(PX4_ISFINITE(latch.terrainAltitude()));
}

TEST(TerrainAltitudeLatchTest, ToAmsl)
{
	TerrainAltitudeLatch latch;
	vehicle_local_position_s local_pos = localPosition(true, 20.f); // terrain at 430 m

	const position_setpoint_triplet_s received = terrainTriplet();
	const position_setpoint_triplet_s triplet = latch.toAmsl(received, local_pos);

	// the received triplet is not changed
	EXPECT_FLOAT_EQ(received.current.alt, 30.f);
	EXPECT_EQ(received.current.alt_ref, position_setpoint_s::ALT_REF_TERRAIN);

	// only the terrain-relative setpoints change, all are AMSL afterwards
	EXPECT_FLOAT_EQ(triplet.previous.alt, 500.f);
	EXPECT_FLOAT_EQ(triplet.current.alt, 460.f);
	EXPECT_FLOAT_EQ(triplet.next.alt, 470.f);
	EXPECT_EQ(triplet.previous.alt_ref, position_setpoint_s::ALT_REF_AMSL);
	EXPECT_EQ(triplet.current.alt_ref, position_setpoint_s::ALT_REF_AMSL);
	EXPECT_EQ(triplet.next.alt_ref, position_setpoint_s::ALT_REF_AMSL);
	EXPECT_FLOAT_EQ(latch.currentSetpointHeight(), 30.f);
	EXPECT_TRUE(latch.isFollowingTerrain());
}

TEST(TerrainAltitudeLatchTest, SameTripletFollowsTerrain)
{
	TerrainAltitudeLatch latch;
	vehicle_local_position_s local_pos = localPosition(true, 20.f); // terrain at 430 m

	const position_setpoint_triplet_s received = terrainTriplet();
	position_setpoint_triplet_s triplet = latch.toAmsl(received, local_pos);
	EXPECT_FLOAT_EQ(triplet.current.alt, 460.f);

	// the same received triplet follows the terrain on the next updates
	local_pos = localPosition(true, 40.f); // terrain at 410 m
	triplet = latch.toAmsl(received, local_pos);
	EXPECT_FLOAT_EQ(triplet.current.alt, 440.f);
	EXPECT_FLOAT_EQ(triplet.next.alt, 450.f);
	EXPECT_FLOAT_EQ(triplet.previous.alt, 500.f);
}

TEST(TerrainAltitudeLatchTest, InvalidSetpointNotConverted)
{
	TerrainAltitudeLatch latch;
	vehicle_local_position_s local_pos = localPosition(true, 20.f);

	// a zero-initialized setpoint has an unset reference, it must not become a setpoint on the terrain
	position_setpoint_triplet_s triplet{};
	triplet.current.valid = true;
	triplet.current.alt = 480.f;
	triplet = latch.toAmsl(triplet, local_pos);
	EXPECT_FLOAT_EQ(triplet.current.alt, 480.f);
	EXPECT_EQ(triplet.current.alt_ref, position_setpoint_s::ALT_REF_UNSET);
	EXPECT_FALSE(PX4_ISFINITE(latch.currentSetpointHeight()));
	EXPECT_FALSE(latch.isFollowingTerrain());

	// neither does an invalid terrain-relative setpoint
	triplet = terrainTriplet();
	triplet.current.valid = false;
	triplet = latch.toAmsl(triplet, local_pos);
	EXPECT_FLOAT_EQ(triplet.current.alt, 30.f);
	EXPECT_FALSE(latch.isFollowingTerrain());
}

TEST(TerrainAltitudeLatchTest, NothingKeptFromPreviousTriplet)
{
	TerrainAltitudeLatch latch;
	vehicle_local_position_s local_pos = localPosition(true, 20.f); // terrain at 430 m
	latch.toAmsl(terrainTriplet(), local_pos);
	EXPECT_TRUE(latch.isFollowingTerrain());

	// an AMSL triplet right after a terrain-relative one is not touched
	position_setpoint_triplet_s amsl_triplet{};
	amsl_triplet.current = amsl(500.f);
	EXPECT_FLOAT_EQ(latch.toAmsl(amsl_triplet, local_pos).current.alt, 500.f);
	EXPECT_FALSE(latch.isFollowingTerrain());
	EXPECT_FALSE(PX4_ISFINITE(latch.currentSetpointHeight()));
}

TEST(TerrainAltitudeLatchTest, HoldVehicleAltitudeWithoutTerrain)
{
	TerrainAltitudeLatch latch;
	vehicle_local_position_s local_pos = localPosition(false, 0.f); // vehicle at 450 m, never a terrain estimate

	position_setpoint_triplet_s triplet = latch.toAmsl(terrainTriplet(), local_pos);

	// the terrain-relative setpoints hold the vehicle altitude, not the previous setpoint
	EXPECT_FLOAT_EQ(triplet.previous.alt, 500.f);
	EXPECT_FLOAT_EQ(triplet.current.alt, 450.f);
	EXPECT_FLOAT_EQ(triplet.next.alt, 450.f);
	EXPECT_EQ(triplet.current.alt_ref, position_setpoint_s::ALT_REF_AMSL);
	EXPECT_TRUE(latch.isHoldingAltitude());
	EXPECT_FLOAT_EQ(latch.holdAltitude(), 450.f);
	EXPECT_EQ(latch.takeReport(), Report::kHoldingAltitude);
	EXPECT_EQ(latch.takeReport(), Report::kNone);

	// the held altitude does not follow the vehicle
	local_pos = localPosition(false, 0.f, -60.f);
	triplet = latch.toAmsl(terrainTriplet(), local_pos);
	EXPECT_FLOAT_EQ(triplet.current.alt, 450.f);

	// nor change on the next terrain-relative item, reported only once
	position_setpoint_triplet_s next_item = terrainTriplet();
	next_item.current = terrain(20.f);
	triplet = latch.toAmsl(next_item, local_pos);
	EXPECT_FLOAT_EQ(triplet.current.alt, 450.f);
	EXPECT_EQ(latch.takeReport(), Report::kNone);
}

TEST(TerrainAltitudeLatchTest, HoldEndsWhenTerrainValid)
{
	TerrainAltitudeLatch latch;
	vehicle_local_position_s local_pos = localPosition(false, 0.f);

	const position_setpoint_triplet_s received = terrainTriplet();
	position_setpoint_triplet_s triplet = latch.toAmsl(received, local_pos);
	EXPECT_FLOAT_EQ(triplet.current.alt, 450.f);
	EXPECT_FALSE(latch.isFollowingTerrain());
	EXPECT_EQ(latch.takeReport(), Report::kHoldingAltitude);

	local_pos = localPosition(true, 40.f); // terrain at 410 m
	triplet = latch.toAmsl(received, local_pos);
	EXPECT_TRUE(latch.isFollowingTerrain());
	EXPECT_FLOAT_EQ(triplet.current.alt, 440.f);
	EXPECT_FLOAT_EQ(triplet.next.alt, 450.f);
	EXPECT_FALSE(latch.isHoldingAltitude());
	EXPECT_FALSE(PX4_ISFINITE(latch.holdAltitude()));
	EXPECT_EQ(latch.takeReport(), Report::kTerrainRegained);

	latch.toAmsl(received, local_pos);
	EXPECT_EQ(latch.takeReport(), Report::kNone);
}

TEST(TerrainAltitudeLatchTest, LostWhileFollowingTerrainHoldsAltitude)
{
	TerrainAltitudeLatch latch;
	vehicle_local_position_s local_pos = localPosition(true, 20.f); // terrain at 430 m

	const position_setpoint_triplet_s received = terrainTriplet();
	position_setpoint_triplet_s triplet = latch.toAmsl(received, local_pos);
	EXPECT_FLOAT_EQ(triplet.current.alt, 460.f);
	EXPECT_EQ(latch.takeReport(), Report::kNone);

	// lost with the vehicle at 470 m: all terrain-relative setpoints hold it, a lower one does not descend
	local_pos = localPosition(false, 0.f, -70.f);
	triplet = latch.toAmsl(received, local_pos);
	EXPECT_FLOAT_EQ(triplet.current.alt, 470.f);
	EXPECT_FLOAT_EQ(triplet.next.alt, 470.f);
	EXPECT_FLOAT_EQ(latch.holdAltitude(), 470.f);
	EXPECT_EQ(latch.takeReport(), Report::kHoldingAltitude);

	position_setpoint_triplet_s lower_item = terrainTriplet();
	lower_item.current = terrain(10.f);
	EXPECT_FLOAT_EQ(latch.toAmsl(lower_item, local_pos).current.alt, 470.f);
	EXPECT_EQ(latch.takeReport(), Report::kNone);

	// valid again: reported once
	local_pos = localPosition(true, 20.f);
	latch.toAmsl(received, local_pos);
	EXPECT_EQ(latch.takeReport(), Report::kTerrainRegained);
	latch.toAmsl(received, local_pos);
	EXPECT_EQ(latch.takeReport(), Report::kNone);

	// the next loss holds the vehicle altitude at that moment
	local_pos = localPosition(false, 0.f, -60.f);
	triplet = latch.toAmsl(received, local_pos);
	EXPECT_FLOAT_EQ(triplet.current.alt, 460.f);
	EXPECT_EQ(latch.takeReport(), Report::kHoldingAltitude);
}

TEST(TerrainAltitudeLatchTest, LostWhileFlyingAmslHoldsOnTerrainLeg)
{
	TerrainAltitudeLatch latch;
	vehicle_local_position_s local_pos = localPosition(true, 20.f); // terrain at 430 m

	position_setpoint_triplet_s amsl_triplet{};
	amsl_triplet.current = amsl(500.f);
	latch.toAmsl(amsl_triplet, local_pos);

	// lost while flying AMSL: nothing to report until a terrain leg needs it
	local_pos = localPosition(false, 0.f, -100.f); // vehicle at 500 m
	EXPECT_FLOAT_EQ(latch.toAmsl(amsl_triplet, local_pos).current.alt, 500.f);
	EXPECT_EQ(latch.takeReport(), Report::kNone);

	const position_setpoint_triplet_s triplet = latch.toAmsl(terrainTriplet(), local_pos);
	EXPECT_FLOAT_EQ(triplet.current.alt, 500.f);
	EXPECT_EQ(latch.takeReport(), Report::kHoldingAltitude);
}

TEST(TerrainAltitudeLatchTest, HoldRestartsAfterAmslSetpoint)
{
	TerrainAltitudeLatch latch;
	vehicle_local_position_s local_pos = localPosition(false, 0.f);

	latch.toAmsl(terrainTriplet(), local_pos);
	EXPECT_EQ(latch.takeReport(), Report::kHoldingAltitude);

	position_setpoint_triplet_s amsl_triplet{};
	amsl_triplet.current = amsl(520.f);
	latch.toAmsl(amsl_triplet, local_pos);
	EXPECT_FALSE(PX4_ISFINITE(latch.holdAltitude()));

	// the next terrain leg holds the vehicle altitude it starts at
	local_pos = localPosition(false, 0.f, -120.f);
	const position_setpoint_triplet_s triplet = latch.toAmsl(terrainTriplet(), local_pos);
	EXPECT_FLOAT_EQ(triplet.current.alt, 520.f);
	EXPECT_EQ(latch.takeReport(), Report::kHoldingAltitude);
}

TEST(TerrainAltitudeLatchTest, NoVehicleAltitude)
{
	TerrainAltitudeLatch latch;
	vehicle_local_position_s local_pos = localPosition(false, 0.f);
	local_pos.z_global = false;

	// nothing to hold and no terrain: the terrain-relative setpoints have no valid altitude
	const position_setpoint_triplet_s triplet = latch.toAmsl(terrainTriplet(), local_pos);
	EXPECT_FALSE(PX4_ISFINITE(triplet.current.alt));
	EXPECT_FLOAT_EQ(triplet.previous.alt, 500.f);
	EXPECT_EQ(latch.takeReport(), Report::kNone);
}
