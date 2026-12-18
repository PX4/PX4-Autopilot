/****************************************************************************
 *
 *   Copyright (C) 2022-2023 PX4 Development Team. All rights reserved.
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
#include "FeasibilityChecker.hpp"
#include <lib/geo/geo.h>


// to run: make tests TESTFILTER=FeasibilityChecker
class FeasibilityCheckerTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		param_control_autosave(false);
		param_reset_all();
	}
};

class TestFeasibilityChecker : public FeasibilityChecker
{
public:
	TestFeasibilityChecker() : FeasibilityChecker(nullptr) {}
	void paramsChanged() {FeasibilityChecker::updateParamsImpl();}

	void publishHomePosition(double lat, double lon, float alt)
	{
		home_position_s home = {};
		home.alt = alt;
		home.valid_alt = true;
		home.lat = lat;
		home.lon = lon;
		home.valid_hpos = true;
		orb_advert_t home_pub = orb_advertise(ORB_ID(home_position), &home);
		orb_publish(ORB_ID(home_position), home_pub, &home);
	}

	void publishInvalidHome()
	{
		home_position_s home = {};
		home.alt = 0.f;
		home.valid_alt = false;
		home.lat = 0.;
		home.lon = 0.;
		home.valid_hpos = false;
		orb_advert_t home_pub = orb_advertise(ORB_ID(home_position), &home);
		orb_publish(ORB_ID(home_position), home_pub, &home);
	}

	void publishCurrentPosition(double lat, double lon)
	{
		vehicle_global_position_s gpos = {};
		gpos.lat = lat;
		gpos.lon = lon;
		orb_advert_t gpos_pub = orb_advertise(ORB_ID(vehicle_global_position), &gpos);
		orb_publish(ORB_ID(vehicle_global_position), gpos_pub, &gpos);
	}

	void publishLanded(bool landed)
	{
		vehicle_land_detected_s land_detected = {};
		land_detected.landed = true;
		orb_advert_t landed_pub = orb_advertise(ORB_ID(vehicle_land_detected), &land_detected);
		orb_publish(ORB_ID(vehicle_land_detected), landed_pub, &land_detected);
	}

	void publishVehicleType(int vehicle_type, bool is_vtol = false)
	{
		vehicle_status_s status = {};
		status.vehicle_type = vehicle_type;
		status.is_vtol = is_vtol;
		orb_advert_t status_pub = orb_advertise(ORB_ID(vehicle_status), &status);
		orb_publish(ORB_ID(vehicle_status), status_pub, &status);
	}

};

TEST_F(FeasibilityCheckerTest, instantiation)
{
	FeasibilityChecker checker(nullptr);
}

TEST_F(FeasibilityCheckerTest, mission_item_validity)
{
	TestFeasibilityChecker checker;


	checker.publishLanded(true);

	// supported mission item should pass
	mission_item_s mission_item = {};
	mission_item.nav_cmd = NAV_CMD_WAYPOINT;
	checker.processNextItem(mission_item, 0, 1);
	ASSERT_EQ(checker.someCheckFailed(), false);

	// when landed the first item cannot be a land item
	checker.reset();
	checker.publishHomePosition(0, 0, 100.f);
	checker.publishLanded(true);
	mission_item.nav_cmd = NAV_CMD_LAND;
	bool ret = checker.processNextItem(mission_item, 0, 1);
	ASSERT_EQ(checker.someCheckFailed(), true);

	// mission item validity failed
	ASSERT_EQ(ret, false);

	checker.reset();
	checker.publishInvalidHome();
	mission_item.nav_cmd = NAV_CMD_TAKEOFF;
	mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT;
	ret = checker.processNextItem(mission_item, 0, 5);

	// home alt is not valid but we have a relative mission item, should fail immediately
	ASSERT_EQ(ret, false);
}

TEST_F(FeasibilityCheckerTest, terrain_relative_altitude)
{
	struct TerrainFrameCase {
		uint16_t nav_cmd;
		bool accepted;
	};

	// only waypoints and loiters can be flown with a terrain-relative altitude
	const TerrainFrameCase cases[] = {
		{NAV_CMD_WAYPOINT, true},
		{NAV_CMD_LOITER_UNLIMITED, true},
		{NAV_CMD_LOITER_TIME_LIMIT, true},
		{NAV_CMD_TAKEOFF, false},
		{NAV_CMD_VTOL_TAKEOFF, false},
		{NAV_CMD_LAND, false},
		{NAV_CMD_VTOL_LAND, false},
		{NAV_CMD_LOITER_TO_ALT, false},
		{NAV_CMD_DO_SET_ROI_LOCATION, false},
	};

	// the deprecated _INT synonym is stored as uploaded and handled the same
	for (const uint8_t frame : {navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT, navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT_INT}) {
		for (const TerrainFrameCase &terrain_case : cases) {
			TestFeasibilityChecker checker;
			checker.publishLanded(true);
			checker.publishHomePosition(0, 0, 100.f);
			checker.publishVehicleType(vehicle_status_s::VEHICLE_TYPE_FIXED_WING);

			mission_item_s mission_item = {};
			mission_item.nav_cmd = terrain_case.nav_cmd;
			mission_item.altitude = 30.f;
			mission_item.frame = frame;

			checker.processNextItem(mission_item, 0, 1);
			EXPECT_EQ(checker.someCheckFailed(), !terrain_case.accepted)
					<< "nav_cmd " << terrain_case.nav_cmd << ", frame " << (int)frame;
		}
	}
}

TEST_F(FeasibilityCheckerTest, terrain_relative_altitude_below_min_ground_distance)
{
	struct MinGroundDistanceCase {
		float nav_min_gnd_dist;
		uint8_t frame;
		float altitude;
		bool accepted;
	};

	const MinGroundDistanceCase cases[] = {
		{-1.f, navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT, 5.f, true}, // disabled
		{10.f, navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT, 5.f, false},
		{10.f, navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT, 10.f, true},
		{10.f, navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT, 30.f, true},
		{10.f, navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT, 5.f, true}, // the height above ground of other frames is unknown
	};

	for (const MinGroundDistanceCase &test_case : cases) {
		param_set(param_handle(px4::params::NAV_MIN_GND_DIST), &test_case.nav_min_gnd_dist);

		TestFeasibilityChecker checker;
		checker.publishLanded(true);
		checker.publishHomePosition(0, 0, 100.f);
		checker.publishVehicleType(vehicle_status_s::VEHICLE_TYPE_FIXED_WING);

		mission_item_s mission_item = {};
		mission_item.nav_cmd = NAV_CMD_WAYPOINT;
		mission_item.altitude = test_case.altitude;
		mission_item.frame = test_case.frame;

		checker.processNextItem(mission_item, 0, 1);
		EXPECT_EQ(checker.someCheckFailed(), !test_case.accepted)
				<< "NAV_MIN_GND_DIST " << test_case.nav_min_gnd_dist << ", frame " << (int)test_case.frame
				<< ", altitude " << test_case.altitude;
	}
}

TEST_F(FeasibilityCheckerTest, terrain_relative_altitude_vehicle_type)
{
	struct VehicleTypeCase {
		uint8_t vehicle_type;
		bool is_vtol;
		uint8_t frame;
		bool accepted;
	};

	// only the fixed-wing mode manager follows terrain-relative setpoints, VTOLs are rejected also in fixed-wing mode
	const VehicleTypeCase cases[] = {
		{vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false, navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT, true},
		{vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, false, navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT, false},
		{vehicle_status_s::VEHICLE_TYPE_FIXED_WING, true, navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT, false},
		{vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, true, navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT, false},
		{vehicle_status_s::VEHICLE_TYPE_ROVER, false, navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT, false},
		{vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, false, navigator_mission_item_s::FRAME_GLOBAL, true},
	};

	for (const VehicleTypeCase &test_case : cases) {
		TestFeasibilityChecker checker;
		checker.publishLanded(true);
		checker.publishHomePosition(0, 0, 100.f);
		checker.publishVehicleType(test_case.vehicle_type, test_case.is_vtol);

		mission_item_s mission_item = {};
		mission_item.nav_cmd = NAV_CMD_WAYPOINT;
		mission_item.altitude = 130.f;
		mission_item.frame = test_case.frame;

		checker.processNextItem(mission_item, 0, 1);
		EXPECT_EQ(checker.someCheckFailed(), !test_case.accepted)
				<< "vehicle_type " << (int)test_case.vehicle_type << ", is_vtol " << test_case.is_vtol
				<< ", frame " << (int)test_case.frame;
	}
}

TEST_F(FeasibilityCheckerTest, fixed_wing_land_approach_terrain_relative)
{
	for (const uint8_t approach_frame : {navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT, navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT}) {
		TestFeasibilityChecker checker;
		checker.publishLanded(true);
		checker.publishHomePosition(0, 0, 100);
		checker.publishVehicleType(vehicle_status_s::VEHICLE_TYPE_FIXED_WING);

		mission_item_s mission_item = {};
		mission_item.nav_cmd = NAV_CMD_WAYPOINT;
		mission_item.altitude = 50;
		mission_item.frame = approach_frame;
		checker.processNextItem(mission_item, 0, 2);

		waypoint_from_heading_and_distance(0, 0, 0, 1000, &mission_item.lat, &mission_item.lon);
		mission_item.nav_cmd = NAV_CMD_LAND;
		mission_item.altitude = 0;
		mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT;
		checker.processNextItem(mission_item, 1, 2);

		// the approach altitude above the landing point can not be checked with a terrain-relative approach waypoint
		EXPECT_EQ(checker.someCheckFailed(), approach_frame == navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT);
	}
}

TEST_F(FeasibilityCheckerTest, do_jump_requires_earlier_target)
{
	struct JumpTargetCase {
		int current_index;
		int16_t target_index;
		bool accepted;
	};

	static constexpr int mission_count = 4;
	const JumpTargetCase cases[] = {
		{0, 0, false}, // A first-item jump cannot point to an earlier item.
		{0, 1, false},
		{2, -1, false},
		{2, 0, true}, // Both the first and immediately preceding item are valid targets.
		{2, 1, true},
		{2, 2, false}, // Self-jump.
		{2, 3, false}, // Even the immediately following item is not a backward target.
		{2, mission_count, false}, // Out-of-range target.
	};

	struct JumpRepeatCase {
		uint16_t repeat_count;
		uint16_t current_count;
	};

	const JumpRepeatCase repeat_cases[] = {
		{3, 0}, // Active jump.
		{0, 0}, // Disabled jump.
		{3, 3}, // Exhausted jump: validity must not depend on execution history.
	};

	for (const auto &test_case : cases) {
		SCOPED_TRACE(::testing::Message() << "index=" << test_case.current_index << " target=" << test_case.target_index);

		for (const auto &repeat_case : repeat_cases) {
			SCOPED_TRACE(::testing::Message() << "repeats=" << repeat_case.repeat_count << " count=" << repeat_case.current_count);
			TestFeasibilityChecker checker;
			checker.publishVehicleType(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
			checker.publishHomePosition(0., 0., 0.f);

			mission_item_s waypoint{};
			waypoint.nav_cmd = NAV_CMD_WAYPOINT;

			for (int index = 0; index < test_case.current_index; ++index) {
				ASSERT_TRUE(checker.processNextItem(waypoint, index, mission_count));
				ASSERT_FALSE(checker.someCheckFailed());
			}

			mission_item_s jump{};
			jump.nav_cmd = NAV_CMD_DO_JUMP;
			jump.do_jump_mission_index = test_case.target_index;
			jump.do_jump_repeat_count = repeat_case.repeat_count;
			jump.do_jump_current_count = repeat_case.current_count;

			EXPECT_EQ(checker.processNextItem(jump, test_case.current_index, mission_count), test_case.accepted);
			EXPECT_EQ(checker.someCheckFailed(), !test_case.accepted);

			// A later valid item must not clear a rejected mission's failure.
			EXPECT_EQ(checker.processNextItem(waypoint, test_case.current_index + 1, mission_count), test_case.accepted);
			EXPECT_EQ(checker.someCheckFailed(), !test_case.accepted);
		}
	}
}

TEST_F(FeasibilityCheckerTest, relative_altitude_int_frame_requires_home)
{
	// the deprecated _INT synonym is stored as uploaded and is relative to home as well
	for (const uint8_t frame : {navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT, navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT_INT}) {
		TestFeasibilityChecker checker;
		checker.publishLanded(true);
		checker.publishInvalidHome();

		mission_item_s mission_item = {};
		mission_item.nav_cmd = NAV_CMD_WAYPOINT;
		mission_item.altitude = 30.f;
		mission_item.frame = frame;

		EXPECT_FALSE(checker.processNextItem(mission_item, 0, 1)) << "frame " << (int)frame;
	}
}

TEST_F(FeasibilityCheckerTest, check_dist_first_waypoint)
{
	// GIVEN: MIS_DIST_1WP set to 500m
	TestFeasibilityChecker checker;
	checker.publishLanded(true);
	param_t param = param_handle(px4::params::MIS_DIST_1WP);
	float max_dist = 500.0f;
	param_set(param, &max_dist);
	checker.paramsChanged();
	mission_item_s mission_item = {};
	mission_item.nav_cmd = NAV_CMD_WAYPOINT;
	double lat_new, lon_new;

	// GIVEN: no valid Current position

	// THEN: always pass
	checker.processNextItem(mission_item, 0, 1);
	ASSERT_EQ(checker.someCheckFailed(), false);

	// BUT WHEN: valid current position, first WP 501m away from current pos
	checker.reset();
	checker.publishLanded(true);
	checker.publishCurrentPosition(0, 0);
	waypoint_from_heading_and_distance(0, 0, 0, 501, &lat_new, &lon_new);
	mission_item.lat = lat_new;
	mission_item.lon = lon_new;

	// THEN: pass
	checker.processNextItem(mission_item, 0, 1);
	ASSERT_EQ(checker.someCheckFailed(), false);

	// BUT WHEN: valid current position fist WP 499m away from current
	checker.reset();
	checker.publishLanded(true);
	checker.publishCurrentPosition(0, 0);
	waypoint_from_heading_and_distance(0, 0, 0, 499, &lat_new, &lon_new);
	mission_item.lat = lat_new;
	mission_item.lon = lon_new;

	// THEN: pass
	checker.processNextItem(mission_item, 0, 1);
	ASSERT_EQ(checker.someCheckFailed(), false);
}

TEST_F(FeasibilityCheckerTest, check_below_home)
{
	TestFeasibilityChecker checker;
	checker.publishLanded(true);
	//checker.publishHomePosition(0,0,100);


	mission_item_s mission_item = {};
	mission_item.nav_cmd = NAV_CMD_WAYPOINT;
	mission_item.altitude = 50;
	mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT;

	checker.processNextItem(mission_item, 0, 1);

	// this is done to invalidate the home position
	checker.reset();
	checker.publishInvalidHome();
	checker.publishLanded(true);
	checker.processNextItem(mission_item, 0, 1);

	// cannot have relative altitude without valid home position
	ASSERT_EQ(checker.someCheckFailed(), true);
}

TEST_F(FeasibilityCheckerTest, check_takeoff)
{
	TestFeasibilityChecker checker;
	checker.publishLanded(true);
	checker.publishHomePosition(0, 0, 100);


	// takeoff altitude is smaller than acceptance radius, should fail
	mission_item_s mission_item = {};
	mission_item.nav_cmd = NAV_CMD_TAKEOFF;
	mission_item.altitude = -5.0f;
	mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT;

	checker.processNextItem(mission_item, 0, 1);

	ASSERT_EQ(checker.someCheckFailed(), true);

	checker.reset();
	checker.publishLanded(true);
	checker.publishHomePosition(0, 0, 100);


	// takeoff altitude is larger than home altitude, should pass
	mission_item.altitude = 0.1f;
	checker.processNextItem(mission_item, 0, 1);

	ASSERT_EQ(checker.someCheckFailed(), false);


	// takeoff item needs to be first item
	checker.reset();
	checker.publishLanded(true);
	checker.publishHomePosition(0, 0, 100);

	mission_item.nav_cmd = NAV_CMD_WAYPOINT;

	checker.processNextItem(mission_item, 0, 2);

	mission_item.nav_cmd = NAV_CMD_TAKEOFF;

	checker.processNextItem(mission_item, 1, 2);

	ASSERT_EQ(checker.someCheckFailed(), true);
}

TEST_F(FeasibilityCheckerTest, fixed_wing_land_approach)
{
	TestFeasibilityChecker checker;
	checker.publishLanded(true);
	checker.publishHomePosition(0, 0, 100);
	checker.publishVehicleType(vehicle_status_s::VEHICLE_TYPE_FIXED_WING);

	mission_item_s mission_item = {};
	mission_item.nav_cmd = NAV_CMD_WAYPOINT;
	mission_item.altitude = 50;
	mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT;

	checker.processNextItem(mission_item, 0, 2);

	mission_item.nav_cmd = NAV_CMD_LAND;
	mission_item.altitude = 60;
	checker.processNextItem(mission_item, 1, 2);

	ASSERT_EQ(checker.someCheckFailed(), true);


	// landing point should not be within loiter radius of previous waypoint
	checker.reset();
	checker.publishLanded(true);
	checker.publishVehicleType(vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	checker.publishHomePosition(0, 0, 100);
	mission_item.nav_cmd = NAV_CMD_LOITER_TO_ALT;
	mission_item.altitude = 50;
	mission_item.loiter_radius = 100;

	checker.processNextItem(mission_item, 0, 2);

	double lat_new, lon_new;
	waypoint_from_heading_and_distance(mission_item.lat, mission_item.lon, 0, 99, &lat_new, &lon_new);
	mission_item.lat = lat_new;
	mission_item.lon = lon_new;
	mission_item.nav_cmd = NAV_CMD_LAND;
	mission_item.altitude = 40;

	checker.processNextItem(mission_item, 1, 2);

	ASSERT_EQ(checker.someCheckFailed(), true);

	// only loiter to alt or plain waypoint type are allowed before landing
	checker.reset();
	checker.publishLanded(true);
	checker.publishVehicleType(vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	checker.publishHomePosition(0, 0, 100);
	mission_item.nav_cmd = NAV_CMD_LOITER_TIME_LIMIT;
	mission_item.altitude = 50;
	mission_item.loiter_radius = 50;

	checker.processNextItem(mission_item, 0, 2);

	waypoint_from_heading_and_distance(mission_item.lat, mission_item.lon, 0, 99, &lat_new, &lon_new);
	mission_item.lat = lat_new;
	mission_item.lon = lon_new;
	mission_item.nav_cmd = NAV_CMD_LAND;
	mission_item.altitude = 40;

	checker.processNextItem(mission_item, 1, 2);

	ASSERT_EQ(checker.someCheckFailed(), true);

	// fail the glide slope
	checker.reset();
	checker.publishLanded(true);
	checker.publishVehicleType(vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	checker.publishHomePosition(0, 0, 100);
	mission_item.nav_cmd = NAV_CMD_WAYPOINT;
	mission_item.altitude = 50;
	mission_item.loiter_radius = 50;

	checker.processNextItem(mission_item, 0, 2);

	waypoint_from_heading_and_distance(mission_item.lat, mission_item.lon, 0, 1, &lat_new, &lon_new);
	mission_item.lat = lat_new;
	mission_item.lon = lon_new;
	mission_item.nav_cmd = NAV_CMD_LAND;
	mission_item.altitude = 40;

	checker.processNextItem(mission_item, 1, 2);

	ASSERT_EQ(checker.someCheckFailed(), true);

	// fixed wing land approach checks should not be executed for rotary wing
	checker.publishVehicleType(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	checker.reset();
	checker.publishLanded(true);
	checker.publishHomePosition(0, 0, 100);
	mission_item.nav_cmd = NAV_CMD_WAYPOINT;
	mission_item.altitude = 50;
	mission_item.loiter_radius = 50;

	checker.processNextItem(mission_item, 0, 2);

	waypoint_from_heading_and_distance(mission_item.lat, mission_item.lon, 0, 1, &lat_new, &lon_new);
	mission_item.lat = lat_new;
	mission_item.lon = lon_new;
	mission_item.nav_cmd = NAV_CMD_LAND;
	mission_item.altitude = 40;

	checker.processNextItem(mission_item, 1, 2);

	ASSERT_EQ(checker.someCheckFailed(), false);
}

TEST_F(FeasibilityCheckerTest, fixed_wing_landing)
{
	// multiple do land start are not allowed
	TestFeasibilityChecker checker;
	checker.publishLanded(true);
	checker.publishHomePosition(0, 0, 100);
	checker.publishVehicleType(vehicle_status_s::VEHICLE_TYPE_FIXED_WING);

	mission_item_s mission_item = {};
	mission_item.nav_cmd = NAV_CMD_DO_LAND_START;

	checker.processNextItem(mission_item, 0, 2);
	checker.processNextItem(mission_item, 1, 2);

	ASSERT_EQ(checker.someCheckFailed(), true);


	// cannot start with land waypoint
	checker.reset();
	checker.publishVehicleType(vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	mission_item.nav_cmd = NAV_CMD_LAND;
	checker.processNextItem(mission_item, 0, 2);
	ASSERT_EQ(checker.someCheckFailed(), true);

	// cannot have land start before Return
	checker.reset();
	checker.publishVehicleType(vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	mission_item.nav_cmd = NAV_CMD_DO_LAND_START;
	checker.processNextItem(mission_item, 0, 2);

	mission_item.nav_cmd = NAV_CMD_RETURN_TO_LAUNCH;
	checker.processNextItem(mission_item, 1, 2);
	ASSERT_EQ(checker.someCheckFailed(), true);

	// cannot have land start after landing waypoint
	checker.reset();
	checker.publishHomePosition(0, 0, 100);
	checker.publishVehicleType(vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	mission_item.nav_cmd = NAV_CMD_WAYPOINT;
	mission_item.altitude = 10;
	mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT;
	checker.processNextItem(mission_item, 0, 3);

	mission_item.nav_cmd = NAV_CMD_LAND;
	mission_item.altitude = 0;
	double lat_new, lon_new;
	waypoint_from_heading_and_distance(mission_item.lat, mission_item.lon, 0, 200, &lat_new, &lon_new);
	mission_item.lat = lat_new;
	mission_item.lon = lon_new;
	checker.processNextItem(mission_item, 1, 3);

	mission_item.nav_cmd = NAV_CMD_DO_LAND_START;
	checker.processNextItem(mission_item, 2, 3);
	ASSERT_EQ(checker.someCheckFailed(), true);


	checker.reset();
	param_t param = param_handle(px4::params::MIS_TKO_LAND_REQ);
	// not takeoff land requiremntes, check should pass
	int param_val = 0;
	param_set(param, &param_val);
	checker.paramsChanged();
	checker.publishHomePosition(0, 0, 100);
	checker.publishVehicleType(vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	mission_item.nav_cmd = NAV_CMD_WAYPOINT;
	checker.processNextItem(mission_item, 0, 3);
	mission_item.nav_cmd = NAV_CMD_DO_LAND_START;
	checker.processNextItem(mission_item, 1, 3);
	mission_item.nav_cmd = NAV_CMD_LAND;
	checker.processNextItem(mission_item, 2, 3);
	ASSERT_EQ(checker.someCheckFailed(), false);
}

TEST_F(FeasibilityCheckerTest, check_takeoff_land_requirements)
{

	TestFeasibilityChecker checker;
	checker.publishLanded(true);
	checker.publishHomePosition(0, 0, 0);

	param_t param = param_handle(px4::params::MIS_TKO_LAND_REQ);

	// not takeoff land requiremntes, check should pass
	int param_val = 0;
	param_set(param, &param_val);
	checker.paramsChanged();

	mission_item_s mission_item = {};
	mission_item.nav_cmd = NAV_CMD_WAYPOINT;

	checker.processNextItem(mission_item, 0, 1);
	ASSERT_EQ(checker.someCheckFailed(), false);

	// require takeoff, check should fail
	param_val = 1;
	param_set(param, &param_val);
	checker.paramsChanged();
	checker.processNextItem(mission_item, 0, 1);
	ASSERT_EQ(checker.someCheckFailed(), true);

	// require landing, check should fail
	param_val = 2;
	param_set(param, &param_val);
	checker.paramsChanged();
	checker.processNextItem(mission_item, 0, 1);
	ASSERT_EQ(checker.someCheckFailed(), true);

	// require both takeoff and landing, check should fail
	param_val = 3;
	param_set(param, &param_val);
	checker.paramsChanged();
	checker.processNextItem(mission_item, 0, 1);
	ASSERT_EQ(checker.someCheckFailed(), true);

	// require takeoff and land or none, this should pass as we don't have either
	param_val = 4;
	param_set(param, &param_val);
	checker.paramsChanged();
	checker.processNextItem(mission_item, 0, 1);
	ASSERT_EQ(checker.someCheckFailed(), false);
}
