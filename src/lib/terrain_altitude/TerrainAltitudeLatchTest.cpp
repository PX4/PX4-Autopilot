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

// a new triplet, as received from navigator
static position_setpoint_triplet_s receive(TerrainAltitudeLatch &latch, const position_setpoint_triplet_s &triplet)
{
	position_setpoint_triplet_s converted = triplet;
	latch.setTriplet(converted);
	latch.convertTriplet(converted);
	return converted;
}

TEST(TerrainAltitudeLatchTest, NeverValid)
{
	TerrainAltitudeLatch latch;
	EXPECT_FALSE(PX4_ISFINITE(latch.get()));
	EXPECT_FALSE(latch.isValid());
	EXPECT_FALSE(latch.isLatched());

	latch.update(localPosition(false, 20.f));
	EXPECT_FALSE(PX4_ISFINITE(latch.get()));
	EXPECT_FALSE(latch.isLatched());
}

TEST(TerrainAltitudeLatchTest, ValidThenLatched)
{
	TerrainAltitudeLatch latch;
	latch.update(localPosition(true, 20.f));
	EXPECT_TRUE(latch.isValid());
	EXPECT_FALSE(latch.isLatched());
	EXPECT_FLOAT_EQ(latch.get(), 430.f);

	// the estimate is lost: the last valid terrain altitude is kept
	latch.update(localPosition(false, 35.f));
	EXPECT_FALSE(latch.isValid());
	EXPECT_TRUE(latch.isLatched());
	EXPECT_FLOAT_EQ(latch.get(), 430.f);

	// and updated again once valid
	latch.update(localPosition(true, 35.f));
	EXPECT_FALSE(latch.isLatched());
	EXPECT_FLOAT_EQ(latch.get(), 415.f);
}

TEST(TerrainAltitudeLatchTest, NoGlobalReference)
{
	TerrainAltitudeLatch latch;
	vehicle_local_position_s local_pos = localPosition(true, 20.f);
	local_pos.z_global = false;
	latch.update(local_pos);
	EXPECT_FALSE(latch.isValid());
	EXPECT_FALSE(PX4_ISFINITE(latch.get()));
}

TEST(TerrainAltitudeLatchTest, ConvertTriplet)
{
	TerrainAltitudeLatch latch;
	latch.update(localPosition(true, 20.f)); // terrain at 430 m

	const position_setpoint_triplet_s triplet = receive(latch, terrainTriplet());

	// only the terrain-relative setpoints change, all are AMSL afterwards
	EXPECT_FLOAT_EQ(triplet.previous.alt, 500.f);
	EXPECT_FLOAT_EQ(triplet.current.alt, 460.f);
	EXPECT_FLOAT_EQ(triplet.next.alt, 470.f);
	EXPECT_EQ(triplet.previous.alt_ref, position_setpoint_s::ALT_REF_AMSL);
	EXPECT_EQ(triplet.current.alt_ref, position_setpoint_s::ALT_REF_AMSL);
	EXPECT_EQ(triplet.next.alt_ref, position_setpoint_s::ALT_REF_AMSL);
	EXPECT_FLOAT_EQ(latch.currentAltitudeAboveTerrain(), 30.f);
}

TEST(TerrainAltitudeLatchTest, ConvertedInPlaceFollowsTerrain)
{
	TerrainAltitudeLatch latch;
	latch.update(localPosition(true, 20.f)); // terrain at 430 m

	position_setpoint_triplet_s triplet = terrainTriplet();
	latch.setTriplet(triplet);
	latch.convertTriplet(triplet);
	EXPECT_FLOAT_EQ(triplet.current.alt, 460.f);

	// the same triplet, already converted, follows the terrain on the next updates
	latch.update(localPosition(true, 40.f)); // terrain at 410 m
	latch.convertTriplet(triplet);
	EXPECT_FLOAT_EQ(triplet.current.alt, 440.f);
	EXPECT_FLOAT_EQ(triplet.next.alt, 450.f);
	EXPECT_FLOAT_EQ(triplet.previous.alt, 500.f);
}

TEST(TerrainAltitudeLatchTest, InvalidSetpointNotConverted)
{
	TerrainAltitudeLatch latch;
	latch.update(localPosition(true, 20.f));

	// a zero-initialized setpoint has an unset reference, it must not become a setpoint on the terrain
	position_setpoint_triplet_s triplet{};
	triplet.current.valid = true;
	triplet.current.alt = 480.f;
	triplet = receive(latch, triplet);
	EXPECT_FLOAT_EQ(triplet.current.alt, 480.f);
	EXPECT_EQ(triplet.current.alt_ref, position_setpoint_s::ALT_REF_UNSET);
	EXPECT_FALSE(PX4_ISFINITE(latch.currentAltitudeAboveTerrain()));

	// neither does an invalid terrain-relative setpoint
	triplet = terrainTriplet();
	triplet.current.valid = false;
	triplet = receive(latch, triplet);
	EXPECT_FLOAT_EQ(triplet.current.alt, 30.f);
}

TEST(TerrainAltitudeLatchTest, HoldVehicleAltitudeWithoutTerrain)
{
	TerrainAltitudeLatch latch;
	latch.update(localPosition(false, 0.f)); // vehicle at 450 m, never a terrain estimate

	position_setpoint_triplet_s triplet = receive(latch, terrainTriplet());

	// the terrain-relative setpoints hold the vehicle altitude, not the previous setpoint
	EXPECT_FLOAT_EQ(triplet.previous.alt, 500.f);
	EXPECT_FLOAT_EQ(triplet.current.alt, 450.f);
	EXPECT_FLOAT_EQ(triplet.next.alt, 450.f);
	EXPECT_EQ(triplet.current.alt_ref, position_setpoint_s::ALT_REF_AMSL);
	EXPECT_FLOAT_EQ(latch.holdAltitude(), 450.f);
	EXPECT_EQ(latch.takeReport(), Report::kHoldingAltitude);
	EXPECT_EQ(latch.takeReport(), Report::kNone);

	// the held altitude does not follow the vehicle
	latch.update(localPosition(false, 0.f, -60.f));
	triplet = receive(latch, terrainTriplet());
	EXPECT_FLOAT_EQ(triplet.current.alt, 450.f);

	// nor change on the next terrain-relative item, reported only once
	position_setpoint_triplet_s next_item = terrainTriplet();
	next_item.current = terrain(20.f);
	triplet = receive(latch, next_item);
	EXPECT_FLOAT_EQ(triplet.current.alt, 450.f);
	EXPECT_EQ(latch.takeReport(), Report::kNone);
}

TEST(TerrainAltitudeLatchTest, HoldEndsWhenTerrainValid)
{
	TerrainAltitudeLatch latch;
	latch.update(localPosition(false, 0.f));

	position_setpoint_triplet_s triplet = terrainTriplet();
	latch.setTriplet(triplet);
	latch.convertTriplet(triplet);
	EXPECT_FLOAT_EQ(triplet.current.alt, 450.f);
	EXPECT_EQ(latch.takeReport(), Report::kHoldingAltitude);

	latch.update(localPosition(true, 40.f)); // terrain at 410 m
	latch.convertTriplet(triplet);
	EXPECT_FLOAT_EQ(triplet.current.alt, 440.f);
	EXPECT_FLOAT_EQ(triplet.next.alt, 450.f);
	EXPECT_FALSE(PX4_ISFINITE(latch.holdAltitude()));
	EXPECT_EQ(latch.takeReport(), Report::kTerrainRegained);

	latch.convertTriplet(triplet);
	EXPECT_EQ(latch.takeReport(), Report::kNone);
}

TEST(TerrainAltitudeLatchTest, LostWhileFollowingTerrainKeepsLastTerrain)
{
	TerrainAltitudeLatch latch;
	latch.update(localPosition(true, 20.f)); // terrain at 430 m

	position_setpoint_triplet_s triplet = terrainTriplet();
	latch.setTriplet(triplet);
	latch.convertTriplet(triplet);
	EXPECT_EQ(latch.takeReport(), Report::kNone);

	latch.update(localPosition(false, 0.f, -70.f));
	latch.convertTriplet(triplet);
	EXPECT_FLOAT_EQ(triplet.current.alt, 460.f);
	EXPECT_EQ(latch.takeReport(), Report::kTerrainLost);

	latch.convertTriplet(triplet);
	EXPECT_EQ(latch.takeReport(), Report::kNone);

	// valid again: reported once
	latch.update(localPosition(true, 20.f));
	latch.convertTriplet(triplet);
	EXPECT_EQ(latch.takeReport(), Report::kTerrainRegained);
	latch.convertTriplet(triplet);
	EXPECT_EQ(latch.takeReport(), Report::kNone);

	// reported again after the next loss
	latch.update(localPosition(false, 0.f));
	latch.convertTriplet(triplet);
	EXPECT_EQ(latch.takeReport(), Report::kTerrainLost);
}

TEST(TerrainAltitudeLatchTest, RegainedOnlyAfterWarningOnTheTerrainLeg)
{
	TerrainAltitudeLatch latch;

	// a terrain estimate that was never lost on the terrain leg is not reported
	latch.update(localPosition(true, 20.f));
	position_setpoint_triplet_s triplet = receive(latch, terrainTriplet());
	EXPECT_EQ(latch.takeReport(), Report::kNone);

	// lost on the terrain leg, then the leg ends before it is valid again: nothing to report on the AMSL leg
	latch.update(localPosition(false, 0.f));
	latch.convertTriplet(triplet);
	EXPECT_EQ(latch.takeReport(), Report::kTerrainLost);

	position_setpoint_triplet_s amsl_triplet{};
	amsl_triplet.current = amsl(500.f);
	amsl_triplet = receive(latch, amsl_triplet);
	latch.update(localPosition(true, 20.f));
	latch.convertTriplet(amsl_triplet);
	EXPECT_EQ(latch.takeReport(), Report::kNone);

	// nor on the next terrain leg, which starts with a valid estimate
	triplet = receive(latch, terrainTriplet());
	EXPECT_EQ(latch.takeReport(), Report::kNone);
}

TEST(TerrainAltitudeLatchTest, LostWhileFlyingAmslIsForgotten)
{
	TerrainAltitudeLatch latch;
	latch.update(localPosition(true, 20.f)); // terrain at 430 m

	position_setpoint_triplet_s amsl_triplet{};
	amsl_triplet.current = amsl(500.f);
	amsl_triplet = receive(latch, amsl_triplet);
	EXPECT_FLOAT_EQ(latch.get(), 430.f);

	// lost while flying AMSL: the terrain altitude is dropped, it may be far from where the next terrain leg starts
	latch.update(localPosition(false, 0.f, -100.f)); // vehicle at 500 m
	latch.convertTriplet(amsl_triplet);
	EXPECT_FALSE(PX4_ISFINITE(latch.get()));
	EXPECT_FLOAT_EQ(amsl_triplet.current.alt, 500.f);

	const position_setpoint_triplet_s triplet = receive(latch, terrainTriplet());
	EXPECT_FLOAT_EQ(triplet.current.alt, 500.f);
	EXPECT_EQ(latch.takeReport(), Report::kHoldingAltitude);
}

TEST(TerrainAltitudeLatchTest, HoldRestartsAfterAmslSetpoint)
{
	TerrainAltitudeLatch latch;
	latch.update(localPosition(false, 0.f));

	receive(latch, terrainTriplet());
	EXPECT_EQ(latch.takeReport(), Report::kHoldingAltitude);

	position_setpoint_triplet_s amsl_triplet{};
	amsl_triplet.current = amsl(520.f);
	receive(latch, amsl_triplet);
	EXPECT_FALSE(PX4_ISFINITE(latch.holdAltitude()));

	// the next terrain leg holds the vehicle altitude it starts at
	latch.update(localPosition(false, 0.f, -120.f));
	const position_setpoint_triplet_s triplet = receive(latch, terrainTriplet());
	EXPECT_FLOAT_EQ(triplet.current.alt, 520.f);
	EXPECT_EQ(latch.takeReport(), Report::kHoldingAltitude);
}

TEST(TerrainAltitudeLatchTest, NoVehicleAltitude)
{
	TerrainAltitudeLatch latch;
	vehicle_local_position_s local_pos = localPosition(false, 0.f);
	local_pos.z_global = false;
	latch.update(local_pos);

	// nothing to hold and no terrain: the terrain-relative setpoints have no valid altitude
	const position_setpoint_triplet_s triplet = receive(latch, terrainTriplet());
	EXPECT_FALSE(PX4_ISFINITE(triplet.current.alt));
	EXPECT_FLOAT_EQ(triplet.previous.alt, 500.f);
	EXPECT_EQ(latch.takeReport(), Report::kNone);
}
