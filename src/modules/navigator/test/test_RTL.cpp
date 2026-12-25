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
 * @file test_RTL.cpp
 *
 * @author Jonas Perolini <jonspero@me.com>
 *
 */

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <tuple>
#include <vector>

#include <drivers/drv_hrt.h>
#include <lib/geo/geo.h>
#include <lib/rtl/rtl_time_estimator.h>
#include <parameters/param.h>
#include <px4_platform_common/posix.h>
#include <uORB/Subscription.hpp>
#include <uORB/uORB.h>
#include <uORB/topics/mission.h>
#include <uORB/topics/navigator_mission_item.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/home_position.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/position_controller_landing_status.h>
#include <uORB/topics/wind.h>

#include "MissionFeasibility/FeasibilityChecker.hpp"
#include "mission.h"
#include "navigator.h"
#include "rtl.h"
#include "rtl_direct_mission_land.h"
#include "rtl_mission_fast.h"
#include "rtl_mission_fast_reverse.h"
#include "mission_route_land_approaches.h"
#include "mission_route_types.h"
#include "support/event_recorder.h"
#include "support/mission_route_cache_test_peer.h"
#include "support/mission_route_test_helpers.h"
#include "support/vector_mission_item_store.h"

namespace
{

constexpr double kBaseLat = 47.397742;
constexpr double kBaseLon = 8.545594;
constexpr float kAlt = 500.f;
constexpr double kNanDouble = static_cast<double>(NAN);
constexpr float kApproachRadius = 50.f;

mission_item_s makeSafePointItem(double lat, double lon, float altitude, uint8_t frame,
				 NAV_CMD nav_cmd = NAV_CMD_RALLY_POINT)
{
	mission_item_s item{};
	item.nav_cmd = nav_cmd;
	item.frame = frame;
	item.lat = lat;
	item.lon = lon;
	item.altitude = altitude;
	return item;
}

mission_item_s makeLandApproachItem(double lat, double lon, float altitude, float loiter_radius_m,
				    uint8_t frame = navigator_mission_item_s::FRAME_GLOBAL)
{
	mission_item_s item{};
	item.nav_cmd = NAV_CMD_LOITER_TO_ALT;
	item.frame = frame;
	item.lat = lat;
	item.lon = lon;
	item.altitude = altitude;
	item.loiter_radius = loiter_radius_m;
	return item;
}

PositionYawSetpoint makePositionYawSetpointFromOffset(double base_lat, double base_lon, float north_m, float east_m,
		float alt)
{
	MapProjection ref{base_lat, base_lon};
	PositionYawSetpoint position{};
	ref.reproject(north_m, east_m, position.lat, position.lon);
	position.alt = alt;
	position.yaw = NAN;
	return position;
}

loiter_point_s makeLoiterPoint(const PositionYawSetpoint &position, float loiter_radius_m = kApproachRadius)
{
	loiter_point_s loiter_point{};
	loiter_point.lat = position.lat;
	loiter_point.lon = position.lon;
	loiter_point.height_m = position.alt;
	loiter_point.loiter_radius_m = loiter_radius_m;
	return loiter_point;
}

wind_s makeWind(float windspeed_north, float windspeed_east)
{
	wind_s wind{};
	wind.windspeed_north = windspeed_north;
	wind.windspeed_east = windspeed_east;
	return wind;
}

uint8_t countValidApproaches(const land_approaches_s &vtol_land_approaches)
{
	uint8_t count = 0;

	for (uint8_t i = 0; i < land_approaches_s::num_approaches_max; ++i) {
		if (vtol_land_approaches.approaches[i].isValid()) {
			++count;
		}
	}

	return count;
}

void expectLoiterPointNear(const loiter_point_s &actual, const PositionYawSetpoint &expected,
			   float loiter_radius_m = kApproachRadius)
{
	ASSERT_TRUE(actual.isValid());
	EXPECT_NEAR(actual.lat, expected.lat, 1e-9);
	EXPECT_NEAR(actual.lon, expected.lon, 1e-9);
	EXPECT_NEAR(actual.height_m, expected.alt, 0.01f);
	EXPECT_NEAR(actual.loiter_radius_m, loiter_radius_m, 0.01f);
}

struct ExtractValidSafePointPositionCase {
	const char *test_name;
	mission_item_s item;
	float home_altitude_amsl;
	bool expected_valid;
	double expected_lat;
	double expected_lon;
	float expected_alt;
};

struct ApproachGeometry {
	PositionYawSetpoint land;
	PositionYawSetpoint north;
	PositionYawSetpoint south;
	PositionYawSetpoint east;
	PositionYawSetpoint west;
};

ApproachGeometry makeApproachGeometry()
{
	return ApproachGeometry{
		makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt),
		makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 150.f, 100.f, kAlt + 20.f),
		makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 50.f, 100.f, kAlt + 20.f),
		makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f, 150.f, kAlt + 20.f),
		makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f, 50.f, kAlt + 20.f),
	};
}

struct VehicleStateCase {
	const char *test_name;
	bool is_vtol;
	uint8_t vehicle_type;
	bool expect_valid;
};

struct ReadFailureCase {
	const char *test_name;
	int32_t failure_index;
	bool expected_found;
	uint8_t expected_count;
};

struct StopAtCurrentPositionCase {
	const char *test_name;
	bool is_vtol;
	uint8_t vehicle_type;
};

} // namespace

class RTLTestPeer : public RTL
{
public:
	explicit RTLTestPeer(Navigator *navigator) : RTL(navigator) {}

	bool extractValidSafePointPositionForTest(const mission_item_s &safe_point_item, float home_altitude_amsl,
			mission_route::Position &position) const
	{
		return mission_route::extractSafePointPosition(safe_point_item, home_altitude_amsl, position);
	}

	loiter_point_s selectLandingApproachForTest(const PositionYawSetpoint &destination)
	{
		_home_pos_sub.update();
		_vehicle_status_sub.update();
		_wind_sub.update();
		return selectLandingApproach(destination);
	}

	bool hasValidMissionForTest()
	{
		_mission_sub.update();
		_home_pos_sub.update();
		return hasValidMission();
	}

	// parameters are read on a parameter update notification, which the tests do not publish
	void updateParamsForTest() { updateParams(); }

	// the return type is re-decided every few seconds of inactive time, which a test does not have
	void decideRtlTypeForTest()
	{
		_mission_sub.update();
		_home_pos_sub.update();
		setRtlTypeAndDestination();
	}

	RtlType rtlTypeForTest() const { return _rtl_type; }
	bool directActiveForTest() { return _rtl_direct.isActive(); }

	// an inactive evaluation of the given RTL_TYPE with the latest vehicle state
	float evaluateReturnTypeForTest(int32_t rtl_type)
	{
		_param_rtl_type.set(rtl_type);
		_global_pos_sub.update();
		_vehicle_status_sub.update();
		_mission_sub.update();
		_home_pos_sub.update();
		_wind_sub.update();
		const ReturnSelection selection = selectReturn();
		applyReturn(selection);
		return selection.fallback_safe_time_estimate;
	}

	void activateReturnTypeForTest(int32_t rtl_type)
	{
		_param_rtl_type.set(rtl_type);
		run(true);
	}

	// the estimate RTL publishes while the return type is a direct Return
	rtl_time_estimate_s directEstimateForTest() { return _rtl_direct.calc_rtl_time_estimate(); }

	// RTL publishes its estimate every few seconds, after it selected the destination
	void publishTimeEstimateForTest(float fallback) { publishRemainingTimeEstimate(fallback); }

	// the estimate RTL publishes while the return type is mission-based
	rtl_time_estimate_s missionEstimateForTest() { return _rtl_mission_type_handle->calc_rtl_time_estimate(); }
};

template <typename RtlMissionType>
class RtlMissionTestPeer : public RtlMissionType
{
public:
	RtlMissionTestPeer(Navigator *navigator, const mission_s &mission) :
		RtlMissionType(navigator, mission) {}

	const mission_s &mission() const { return this->_mission; }

	void loadTestMission(const std::vector<mission_item_s> &items)
	{
		_mission_store.setItems(items);
		this->_mission.count = static_cast<int32_t>(_mission_store.itemCount());
	}

	// RTL::on_activation() refreshes the mode's mission copy right before it activates the mode
	void activateForTest()
	{
		this->_vehicle_status_sub.update();
		this->refreshMission();
		this->on_activation();
	}

	uint16_t activeNavCommand() const { return this->_mission_item.nav_cmd; }
	bool isClimbing() const { return this->_work_item_type == RtlMissionType::WorkItemType::WORK_ITEM_TYPE_CLIMB; }
	const mission_item_s &activeItem() const { return this->_mission_item; }
	bool activeItemValid() const { return this->_is_current_planned_mission_item_valid; }

	float activeYaw() const { return this->_mission_item.yaw; }

	using WorkItemType = typename RtlMissionType::WorkItemType;

	WorkItemType activeWorkItemType() const { return this->_work_item_type; }

protected:
	bool loadMissionItemFromCache(int32_t index, mission_item_s &mission_item) override
	{
		return _mission_store.loadItem(index, mission_item);
	}

private:
	navigator_test::VectorMissionItemStore _mission_store{};
};

using RtlDirectMissionLandTestPeer = RtlMissionTestPeer<RtlDirectMissionLand>;
using RtlMissionFastTestPeer = RtlMissionTestPeer<RtlMissionFast>;
using RtlMissionFastReverseTestPeer = RtlMissionTestPeer<RtlMissionFastReverse>;

// Applies changed Navigator parameters.
class RTLTestNavigator : public Navigator
{
public:
	using Navigator::updateParams;
};

class RTLTest : public NavigatorDatamanTestBase
{
protected:
	RTLTestNavigator _navigator{};
	RTLTestPeer _rtl{&_navigator};

	void SetUp() override
	{
		param_control_autosave(false);
		param_reset_all();

		ASSERT_TRUE(_dataman_client.clearSync(DM_KEY_SAFE_POINTS_0));

		mission_stats_entry_s empty_stats{};
		ASSERT_TRUE(_dataman_client.writeSync(DM_KEY_SAFE_POINTS_STATE, 0,
						      reinterpret_cast<uint8_t *>(&empty_stats), sizeof(empty_stats)));

		publishHomePosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt));
		publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
		publishWind(0.f, 0.f);
	}

	void TearDown() override
	{
		if (_home_pub != nullptr) {
			orb_unadvertise(_home_pub);
			_home_pub = nullptr;
		}

		if (_vehicle_status_pub != nullptr) {
			orb_unadvertise(_vehicle_status_pub);
			_vehicle_status_pub = nullptr;
		}

		if (_wind_pub != nullptr) {
			orb_unadvertise(_wind_pub);
			_wind_pub = nullptr;
		}

		if (_mission_pub != nullptr) {
			orb_unadvertise(_mission_pub);
			_mission_pub = nullptr;
		}

		if (_global_position_pub != nullptr) {
			orb_unadvertise(_global_position_pub);
			_global_position_pub = nullptr;
		}

		if (_land_detected_pub != nullptr) {
			orb_unadvertise(_land_detected_pub);
			_land_detected_pub = nullptr;
		}

		// The next fixture constructs its RTL, which reads the parameters, before its SetUp() resets them
		param_reset_all();
		param_control_autosave(true);
	}

	// Also loads the land item of a mission with a landing, which Return reads when it selects.
	void loadSafePointsIntoRouteCache(const std::vector<mission_item_s> &items, mission_s mission = {})
	{
		for (size_t i = 0; i < items.size(); ++i) {
			mission_item_s copy = items[i];
			ASSERT_TRUE(_dataman_client.writeSync(DM_KEY_SAFE_POINTS_0, static_cast<uint32_t>(i),
							      reinterpret_cast<uint8_t *>(&copy), sizeof(copy)));
		}

		mission_stats_entry_s stats{};
		stats.num_items = static_cast<uint16_t>(items.size());
		stats.opaque_id = ++_safe_points_opaque_id;
		stats.dataman_id = DM_KEY_SAFE_POINTS_0;
		ASSERT_TRUE(_dataman_client.writeSync(DM_KEY_SAFE_POINTS_STATE, 0,
						      reinterpret_cast<uint8_t *>(&stats), sizeof(stats)));

		mission.timestamp = hrt_absolute_time();
		mission.safe_points_id = ++_safe_points_id;
		mission.safepoint_dataman_id = DM_KEY_SAFE_POINTS_0;
		const bool has_land_item = mission.land_index >= 0 && mission.land_index < mission.count;

		MissionRouteCache &mission_route_cache = _navigator.get_mission_route_cache();
		ASSERT_TRUE(MissionRouteCacheTestPeer::runCacheUntil(mission_route_cache, mission,
				[&] { return mission_route_cache.safePointsReady() && (!has_land_item || mission_route_cache.missionLandItemReady()); }))
				<< "the route cache did not load";
	}

	void publishHomePosition(const PositionYawSetpoint &position, uint32_t update_count = 0, bool valid = true)
	{
		home_position_s home{};
		home.timestamp = hrt_absolute_time();
		home.lat = position.lat;
		home.lon = position.lon;
		home.alt = position.alt;
		home.valid_hpos = valid;
		home.valid_alt = valid;
		home.update_count = update_count;

		if (_home_pub == nullptr) {
			_home_pub = orb_advertise(ORB_ID(home_position), &home);

		} else {
			orb_publish(ORB_ID(home_position), _home_pub, &home);
		}
	}

	void publishMission(const mission_s &mission)
	{
		if (_mission_pub == nullptr) {
			_mission_pub = orb_advertise(ORB_ID(mission), &mission);

		} else {
			orb_publish(ORB_ID(mission), _mission_pub, &mission);
		}
	}

	void publishVehicleStatus(bool is_vtol, uint8_t vehicle_type,
				  uint8_t nav_state = vehicle_status_s::NAVIGATION_STATE_MANUAL,
				  uint8_t arming_state = vehicle_status_s::ARMING_STATE_DISARMED, hrt_abstime takeoff_time = 0)
	{
		vehicle_status_s status{};
		status.timestamp = hrt_absolute_time();
		status.is_vtol = is_vtol;
		status.vehicle_type = vehicle_type;
		status.nav_state = nav_state;
		status.arming_state = arming_state;
		status.takeoff_time = takeoff_time;

		if (_vehicle_status_pub == nullptr) {
			_vehicle_status_pub = orb_advertise(ORB_ID(vehicle_status), &status);

		} else {
			orb_publish(ORB_ID(vehicle_status), _vehicle_status_pub, &status);
		}
	}

	void publishGlobalPosition(double lat, double lon, float altitude)
	{
		vehicle_global_position_s global_position{};
		global_position.timestamp = hrt_absolute_time();
		global_position.lat = lat;
		global_position.lon = lon;
		global_position.alt = altitude;

		if (_global_position_pub == nullptr) {
			_global_position_pub = orb_advertise(ORB_ID(vehicle_global_position), &global_position);

		} else {
			orb_publish(ORB_ID(vehicle_global_position), _global_position_pub, &global_position);
		}
	}

	void publishGlobalPosition(const PositionYawSetpoint &position)
	{
		publishGlobalPosition(position.lat, position.lon, position.alt);
	}

	void publishLandDetected(bool landed)
	{
		vehicle_land_detected_s land_detected{};
		land_detected.timestamp = hrt_absolute_time();
		land_detected.landed = landed;

		if (_land_detected_pub == nullptr) {
			_land_detected_pub = orb_advertise(ORB_ID(vehicle_land_detected), &land_detected);

		} else {
			orb_publish(ORB_ID(vehicle_land_detected), _land_detected_pub, &land_detected);
		}
	}

	// the items of one mission, in the dataman slot the mission header names
	void writeMissionToDataman(dm_item_t slot, const std::vector<mission_item_s> &items)
	{
		for (size_t index = 0; index < items.size(); index++) {
			mission_item_s item = items[index];
			ASSERT_TRUE(_dataman_client.writeSync(slot, index, reinterpret_cast<uint8_t *>(&item), sizeof(item)));
		}
	}

	// what the mission module reports once it has checked a mission
	void setMissionResultValid(const mission_s &mission)
	{
		mission_result_s *result = _navigator.get_mission_result();
		result->valid = true;
		result->mission_id = mission.mission_id;
		result->geofence_id = mission.geofence_id;
		result->home_position_counter = 0;
	}

	// the vehicle state Navigator copies in its own cycle, which the tests do not run
	void primeNavigatorState()
	{
		uORB::Subscription vehicle_sub{ORB_ID(vehicle_status)};
		uORB::Subscription global_sub{ORB_ID(vehicle_global_position)};
		uORB::Subscription home_sub{ORB_ID(home_position)};
		uORB::Subscription land_sub{ORB_ID(vehicle_land_detected)};
		ASSERT_TRUE(vehicle_sub.copy(_navigator.get_vstatus()));
		ASSERT_TRUE(global_sub.copy(_navigator.get_global_position()));
		ASSERT_TRUE(home_sub.copy(_navigator.get_home_position()));
		ASSERT_TRUE(land_sub.copy(_navigator.get_land_detected()));
	}

	// Navigator copies Home before it runs the modes
	void setHome(uint32_t update_count, float alt)
	{
		publishHomePosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, alt), update_count);
		uORB::Subscription home_sub{ORB_ID(home_position)};
		home_sub.copy(_navigator.get_home_position());
	}

	// A Home that was never set, as before the first position fix
	void publishInvalidHome()
	{
		publishHomePosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, 0.f), 0, false);
		uORB::Subscription home_sub{ORB_ID(home_position)};
		home_sub.copy(_navigator.get_home_position());
	}

	// the mission check waits for the fence, here an empty one
	bool loadEmptyFence()
	{
		mission_stats_entry_s no_fence{};

		if (!_dataman_client.writeSync(DM_KEY_FENCE_POINTS_STATE, 0, reinterpret_cast<uint8_t *>(&no_fence),
					       sizeof(no_fence))) {
			return false;
		}

		Geofence &fence = _navigator.get_geofence();
		const hrt_abstime start = hrt_absolute_time();

		while (!fence.isReadyForPathChecks() && hrt_elapsed_time(&start) < 1_s) {
			fence.run();
			px4_usleep(1000);
		}

		return fence.isReadyForPathChecks();
	}

	RTL::RtlType decideReturnType(int32_t rtl_type)
	{
		param_set(param_find("RTL_TYPE"), &rtl_type);
		_rtl.updateParamsForTest();
		_rtl.decideRtlTypeForTest();
		return _rtl.rtlTypeForTest();
	}

	// Three waypoints, then a fixed-wing landing relative to Home after an absolute approach 20 m above kAlt:
	// the landing check passes only while Home is below the approach.
	mission_s writeFixedWingLandingMission()
	{
		const PositionYawSetpoint north = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 2000.f, 0.f, kAlt);
		const PositionYawSetpoint north_east = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 2000.f, 2000.f, kAlt);
		const PositionYawSetpoint east = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 2000.f, kAlt);
		const PositionYawSetpoint approach = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 500.f, 0.f, kAlt);
		mission_item_s land_start{};
		land_start.nav_cmd = NAV_CMD_DO_LAND_START;
		mission_item_s land = makeSafePointItem(kBaseLat, kBaseLon, 0.f, navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT, NAV_CMD_LAND);
		land.frame = navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT;
		writeMissionToDataman(DM_KEY_WAYPOINTS_OFFBOARD_0, {
			makeSafePointItem(north.lat, north.lon, kAlt + 100.f, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_WAYPOINT),
			makeSafePointItem(north_east.lat, north_east.lon, kAlt + 100.f, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_WAYPOINT),
			makeSafePointItem(east.lat, east.lon, kAlt + 100.f, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_WAYPOINT),
			land_start,
			makeSafePointItem(approach.lat, approach.lon, kAlt + 20.f, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_WAYPOINT),
			land
		});

		mission_s mission{};
		mission.timestamp = hrt_absolute_time();
		mission.mission_id = 9;
		mission.count = 6;
		mission.land_start_index = 3;
		mission.land_index = 5;
		mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_0;
		return mission;
	}

	// Record the mission target through the normal inactive cycle before switching to RTL.
	template <typename Mode>
	void flyMissionThenTriggerReturn(Mode &mode, const mission_s &mission)
	{
		publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION);
		publishMission(mission);
		mode.on_inactive();
		publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
	}

	void publishWind(float windspeed_north, float windspeed_east)
	{
		wind_s wind{};
		wind.timestamp = hrt_absolute_time();
		wind.windspeed_north = windspeed_north;
		wind.windspeed_east = windspeed_east;

		if (_wind_pub == nullptr) {
			_wind_pub = orb_advertise(ORB_ID(wind), &wind);

		} else {
			orb_publish(ORB_ID(wind), _wind_pub, &wind);
		}
	}

	orb_advert_t _home_pub{nullptr};
	orb_advert_t _vehicle_status_pub{nullptr};
	orb_advert_t _wind_pub{nullptr};
	orb_advert_t _mission_pub{nullptr};
	orb_advert_t _global_position_pub{nullptr};
	orb_advert_t _land_detected_pub{nullptr};
	DatamanClient _dataman_client{};
	uint32_t _safe_points_id{0};
	uint32_t _safe_points_opaque_id{0};
};

TEST_F(RTLTest, MissionValidityMatchesMissionAndFence)
{
	mission_s mission{};
	mission.timestamp = hrt_absolute_time();
	mission.mission_id = 42;
	mission.geofence_id = 7;
	const uint32_t home_update_count = 3;
	publishHomePosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt), home_update_count);
	publishMission(mission);

	mission_result_s *mission_result = _navigator.get_mission_result();
	mission_result->valid = true;
	mission_result->mission_id = mission.mission_id - 1;
	EXPECT_FALSE(_rtl.hasValidMissionForTest());

	mission_result->mission_id = mission.mission_id;
	mission_result->geofence_id = mission.geofence_id - 1;
	EXPECT_FALSE(_rtl.hasValidMissionForTest());

	// RTL does not compare Home, so a verdict from an older Home still holds
	mission_result->geofence_id = mission.geofence_id;
	mission_result->home_position_counter = home_update_count - 1;
	EXPECT_TRUE(_rtl.hasValidMissionForTest());
}

TEST_F(RTLTest, DirectMissionLandStartsWithCurrentMission)
{
	mission_s mission{};
	mission.mission_id = 43;
	mission.count = 4;
	mission.land_start_index = 2;
	mission.land_index = 3;
	mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_1;

	RtlDirectMissionLandTestPeer direct_mission_land{&_navigator, mission};
	EXPECT_EQ(direct_mission_land.mission().mission_id, mission.mission_id);
	EXPECT_EQ(direct_mission_land.mission().count, mission.count);
	EXPECT_EQ(direct_mission_land.mission().land_start_index, mission.land_start_index);
	EXPECT_EQ(direct_mission_land.mission().land_index, mission.land_index);
	EXPECT_EQ(direct_mission_land.mission().mission_dataman_id, mission.mission_dataman_id);
}

TEST_F(RTLTest, DirectMissionLandKeepsVtolInMulticopterMode)
{
	mission_s mission{};
	mission.timestamp = hrt_absolute_time();
	mission.current_seq = 0;
	mission.land_start_index = 0;
	mission.land_index = 2;
	mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_1;

	mission_item_s land_start{};
	land_start.nav_cmd = NAV_CMD_DO_LAND_START;
	land_start.autocontinue = true;

	mission_item_s approach = makeLandApproachItem(kBaseLat, kBaseLon, kAlt, kApproachRadius);
	approach.autocontinue = true;

	mission_item_s land = makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_VTOL_LAND);
	land.autocontinue = true;

	publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);
	publishLandDetected(false);
	_navigator.get_mission_result()->valid = true;

	RtlDirectMissionLandTestPeer direct_mission_land{&_navigator, mission};
	direct_mission_land.loadTestMission({land_start, approach, land});
	direct_mission_land.setRtlAlt(kAlt);

	// the mode refreshes the mission from the topic at activation, so publish the injected one
	mission.count = 3;
	publishMission(mission);

	direct_mission_land.activateForTest();

	EXPECT_EQ(direct_mission_land.activeNavCommand(), NAV_CMD_DO_LAND_START);
}

namespace
{

enum ReturnVehicle : uint8_t { kMulticopter, kVtolInHover, kVtolInFixedWing };
enum ReturnGoal : uint8_t { kHome, kRallyPoint, kRallyPointApproach, kHere, kExecutorOnly };

constexpr uint8_t kDirect = rtl_status_s::RTL_STATUS_TYPE_DIRECT_SAFE_POINT;
constexpr uint8_t kMissionLand = rtl_status_s::RTL_STATUS_TYPE_DIRECT_MISSION_LAND;
constexpr uint8_t kFollow = rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION;
constexpr uint8_t kReverse = rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_REVERSE;

// Positions are meters north of the vehicle; NAN leaves the item out.
struct ReturnSelectionCase {
	const char *test_name;
	int32_t rtl_type;
	ReturnVehicle vehicle;
	float home_north_m;
	float rally_north_m;
	bool mission;
	float land_north_m;
	int32_t current_seq;
	float battery_remaining_s;
	int32_t approach_force;
	uint8_t executor;
	ReturnGoal goal;
	bool rally_approach{true}; // only a VTOL in fixed-wing flight gets one
};

} // namespace

class RTLSelectionTest : public RTLTest, public ::testing::WithParamInterface<ReturnSelectionCase>
{
protected:
	void TearDown() override
	{
		for (orb_advert_t &battery_pub : _battery_pubs) {
			if (battery_pub != nullptr) {
				orb_unadvertise(battery_pub);
				battery_pub = nullptr;
			}
		}

		// the dataman is shared by every case in this binary
		EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_WAYPOINTS_OFFBOARD_0));
		RTLTest::TearDown();
	}

	orb_advert_t _battery_pubs[3] {};
};

// WHY: each RTL_TYPE chooses between Home, rally points and the mission landing in its own way.
// WHAT: cases for each RTL_TYPE and for what tells types 0, 1 and 3 apart. Return starts 100 m above the
// scene, so its first setpoint is the destination.
TEST_P(RTLSelectionTest, ReturnTypeChoosesItsDestination)
{
	const ReturnSelectionCase &c = GetParam();
	const auto north = [](float north_m, float alt) { return makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, north_m, 0.f, alt); };
	// Types 2 and 4 follow the mission; the others only read its landing, from the route cache.
	const bool mission_path = c.rtl_type == 2 || c.rtl_type == 4;

	int32_t rtl_type = c.rtl_type;
	int32_t approach_force = c.approach_force;
	ASSERT_EQ(param_set(param_find("RTL_TYPE"), &rtl_type), PX4_OK);
	ASSERT_EQ(param_set(param_find("RTL_APPR_FORCE"), &approach_force), PX4_OK);
	_rtl.updateParamsForTest();

	publishVehicleStatus(c.vehicle != kMulticopter, c.vehicle == kVtolInFixedWing ?
			     vehicle_status_s::VEHICLE_TYPE_FIXED_WING : vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt + 100.f);
	publishLandDetected(false);
	const PositionYawSetpoint home = north(c.home_north_m, kAlt);
	publishHomePosition(home);

	// GIVEN: the mission, the rally point and the battery of the case
	mission_s mission{};
	mission.land_start_index = -1;
	mission.land_index = -1;

	if (c.mission) {
		std::vector<mission_item_s> items;

		if (mission_path) {
			for (float north_m : {100.f, 150.f, 200.f}) {
				const PositionYawSetpoint waypoint = north(north_m, kAlt + 50.f);
				items.push_back(makeSafePointItem(waypoint.lat, waypoint.lon, waypoint.alt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_WAYPOINT));
			}
		}

		if (PX4_ISFINITE(c.land_north_m)) {
			const PositionYawSetpoint land = north(c.land_north_m, kAlt);
			mission.land_start_index = static_cast<int32_t>(items.size());
			items.push_back(makeSafePointItem(0., 0., 0.f, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_DO_LAND_START));
			mission.land_index = static_cast<int32_t>(items.size());
			items.push_back(makeSafePointItem(land.lat, land.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_LAND));
		}

		for (mission_item_s &item : items) {
			item.autocontinue = true;
		}

		writeMissionToDataman(DM_KEY_WAYPOINTS_OFFBOARD_0, items);
		mission.timestamp = hrt_absolute_time();
		mission.mission_id = 61;
		mission.count = static_cast<uint16_t>(items.size());
		mission.current_seq = c.current_seq;
		mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_0;
		setMissionResultValid(mission);
	}

	std::vector<mission_item_s> rally_points;

	if (PX4_ISFINITE(c.rally_north_m)) {
		const PositionYawSetpoint rally_point = north(c.rally_north_m, kAlt);
		rally_points.push_back(makeSafePointItem(rally_point.lat, rally_point.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL));

		if (c.vehicle == kVtolInFixedWing && c.rally_approach) {
			// with RTL_APPR_FORCE, a VTOL in fixed-wing flight only takes a rally point with a landing approach
			const PositionYawSetpoint approach = north(c.rally_north_m + 50.f, kAlt + 20.f);
			rally_points.push_back(makeLandApproachItem(approach.lat, approach.lon, approach.alt, kApproachRadius));
		}
	}

	// Loading a mission into the cache takes a while, and the mission path types do not need it there.
	loadSafePointsIntoRouteCache(rally_points, mission_path ? mission_s{} : mission);
	publishMission(mission);

	if (c.rtl_type == 6) {
		// Type 6 judges Home by the battery that runs out first, here the middle one of three,
		// so reading only the first or the last battery fails.
		const float others_s = PX4_ISFINITE(c.battery_remaining_s) ? 3600.f : NAN;
		const float time_remaining_s[3] {others_s, c.battery_remaining_s, others_s};

		for (int i = 0; i < 3; ++i) {
			battery_status_s battery{};
			battery.timestamp = hrt_absolute_time();
			battery.connected = true;
			battery.time_remaining_s = time_remaining_s[i];
			int instance = 0;
			_battery_pubs[i] = orb_advertise_multi(ORB_ID(battery_status), &battery, &instance);
		}
	}

	// WHEN: Return is inactive for a cycle, then activates
	uORB::SubscriptionData<rtl_status_s> rtl_status_sub{ORB_ID(rtl_status)};
	_rtl.run(false);
	_rtl.run(true);

	// THEN: it reports its executor and rally point, and a direct Return flies to the destination first
	ASSERT_TRUE(rtl_status_sub.update());
	EXPECT_EQ(rtl_status_sub.get().rtl_type, c.executor);
	EXPECT_EQ(rtl_status_sub.get().safe_point_index, (c.goal == kRallyPoint || c.goal == kRallyPointApproach) ? 0 : UINT8_MAX);

	if (c.goal != kExecutorOnly) {
		const float expected_north_m = c.goal == kHome ? c.home_north_m : c.goal == kRallyPoint ? c.rally_north_m
					       : c.goal == kRallyPointApproach ? c.rally_north_m + 50.f : 0.f;
		const PositionYawSetpoint expected = north(expected_north_m, kAlt);
		const position_setpoint_s &current = _navigator.get_position_setpoint_triplet()->current;
		ASSERT_TRUE(current.valid);
		EXPECT_NEAR(current.lat, expected.lat, 1e-7);
		EXPECT_NEAR(current.lon, expected.lon, 1e-7);
	}
}

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RTLSelectionTest,
	::testing::Values(
		// name, RTL_TYPE, vehicle, Home, rally point, mission, its landing, its current item, battery s, RTL_APPR_FORCE, executor, goal[, rally point approach]
		ReturnSelectionCase{"Type0IgnoresCloserMissionLanding", 0, kMulticopter, -100.f, 300.f, true, 50.f, 0, NAN, 0, kDirect, kHome},
		ReturnSelectionCase{"Type0ClosestIsRallyPoint", 0, kMulticopter, -300.f, 100.f, false, NAN, 0, NAN, 0, kDirect, kRallyPoint},
		ReturnSelectionCase{"Type0IgnoresRallyPointNearHome", 0, kMulticopter, -300.f, -291.f, false, NAN, 0, NAN, 0, kDirect, kHome},
		ReturnSelectionCase{"Type0VtolWithoutHomeApproachUsesMissionLanding", 0, kVtolInFixedWing, -100.f, NAN, true, 300.f, 0, NAN, 1, kMissionLand, kExecutorOnly},
		ReturnSelectionCase{"Type0VtolWithHomeApproachIgnoresMissionLanding", 0, kVtolInFixedWing, -100.f, -100.f, true, 50.f, 0, NAN, 1, kDirect, kExecutorOnly},
		ReturnSelectionCase{"Type0VtolPrefersRallyPointToLastResortLanding", 0, kVtolInFixedWing, -100.f, 300.f, true, 100.f, 0, NAN, 1, kDirect, kRallyPointApproach},
		ReturnSelectionCase{"Type7VtolPrefersRallyPointToLastResortLanding", 7, kVtolInFixedWing, -100.f, 300.f, true, 100.f, 0, NAN, 1, kDirect, kRallyPointApproach},
		ReturnSelectionCase{"Type0VtolSkipsRallyPointWithoutApproach", 0, kVtolInFixedWing, -100.f, 300.f, true, 100.f, 0, NAN, 1, kMissionLand, kExecutorOnly, false},
		ReturnSelectionCase{"Type1PrefersRallyPoint", 1, kMulticopter, -100.f, 300.f, false, NAN, 0, NAN, 0, kDirect, kRallyPoint},
		ReturnSelectionCase{"Type1PrefersMissionLandingToCloserHome", 1, kMulticopter, -100.f, 300.f, true, 200.f, 0, NAN, 0, kMissionLand, kExecutorOnly},
		ReturnSelectionCase{"Type1VtolInHoverTakesCloserHome", 1, kVtolInHover, -100.f, 300.f, false, NAN, 0, NAN, 0, kDirect, kHome},
		ReturnSelectionCase{"Type2FollowsMissionToItsLanding", 2, kMulticopter, -100.f, NAN, true, 300.f, 0, NAN, 0, kFollow, kExecutorOnly},
		ReturnSelectionCase{"Type2ReversesMissionWithoutLanding", 2, kMulticopter, -100.f, NAN, true, NAN, 0, NAN, 0, kReverse, kExecutorOnly},
		ReturnSelectionCase{"Type2WithoutMissionGoesHome", 2, kMulticopter, -100.f, NAN, false, NAN, 0, NAN, 0, kDirect, kHome},
		ReturnSelectionCase{"Type3ClosestIsMissionLanding", 3, kMulticopter, -200.f, 300.f, true, 100.f, 0, NAN, 0, kMissionLand, kExecutorOnly},
		ReturnSelectionCase{"Type3TakesCloserHome", 3, kMulticopter, -100.f, 300.f, true, 200.f, 0, NAN, 0, kDirect, kHome},
		ReturnSelectionCase{"Type4FollowsShorterWayToLanding", 4, kMulticopter, -100.f, NAN, true, 300.f, 2, NAN, 0, kFollow, kExecutorOnly},
		ReturnSelectionCase{"Type4ReversesShorterWayToStart", 4, kMulticopter, -100.f, NAN, true, 300.f, 1, NAN, 0, kReverse, kExecutorOnly},
		ReturnSelectionCase{"Type5IgnoresCloserHome", 5, kMulticopter, -100.f, 300.f, false, NAN, 0, NAN, 0, kDirect, kRallyPoint},
		ReturnSelectionCase{"Type5KeepsRallyPointNearHome", 5, kMulticopter, -300.f, -291.f, false, NAN, 0, NAN, 0, kDirect, kRallyPoint},
		ReturnSelectionCase{"Type5WithoutRallyPointStaysHere", 5, kMulticopter, -100.f, NAN, false, NAN, 0, NAN, 0, kDirect, kHere},
		ReturnSelectionCase{"Type6GoesHomeWithinBattery", 6, kMulticopter, -300.f, 100.f, false, NAN, 0, 3600.f, 0, kDirect, kHome},
		ReturnSelectionCase{"Type6TakesRallyPointBeyondBattery", 6, kMulticopter, -300.f, -291.f, false, NAN, 0, 1.f, 0, kDirect, kRallyPoint},
		ReturnSelectionCase{"Type6WithoutRallyPointGoesHomeBeyondBattery", 6, kMulticopter, -100.f, NAN, false, NAN, 0, 1.f, 0, kDirect, kHome},
		ReturnSelectionCase{"Type6WithoutBatteryEstimateTakesClosest", 6, kMulticopter, -300.f, 100.f, false, NAN, 0, NAN, 0, kDirect, kRallyPoint},
		ReturnSelectionCase{"Type6WithoutBatteryEstimateGoesHomeWhenCloser", 6, kMulticopter, -100.f, 300.f, false, NAN, 0, NAN, 0, kDirect, kHome}),
	[](const ::testing::TestParamInfo<RTLSelectionTest::ParamType> &param_info)
{
	return std::string(param_info.param.test_name);
});

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE == 0
// RTL_TYPE 7 needs the route cache. Without it a multicopter returns as with RTL_TYPE 0.
INSTANTIATE_TEST_SUITE_P(
	RTLWithoutRouteCache,
	RTLSelectionTest,
	::testing::Values(
		ReturnSelectionCase{"Type7ClosestIsRallyPoint", 7, kMulticopter, -300.f, 100.f, false, NAN, 0, NAN, 0, kDirect, kRallyPoint}),
	[](const ::testing::TestParamInfo<RTLSelectionTest::ParamType> &param_info)
{
	return std::string(param_info.param.test_name);
});
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

#if defined(CONFIG_MODULES_VTOL_ATT_CONTROL) && CONFIG_MODULES_VTOL_ATT_CONTROL
// WHY: the mission check reads rtl_status.has_vtol_approach for the Return type in use. It is set when Home
// or any rally point the type checks has an approach, not only the destination.
// WHAT: RTL_TYPE 6 going Home reports Home's approach, with no rally point searched.
TEST_F(RTLTest, Type6ReportsTheApproachAtHome)
{
	const ApproachGeometry geometry = makeApproachGeometry();
	publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt + 100.f);
	publishLandDetected(false);
	publishHomePosition(geometry.land);
	loadSafePointsIntoRouteCache({
		makeSafePointItem(geometry.land.lat, geometry.land.lon, geometry.land.alt, navigator_mission_item_s::FRAME_GLOBAL),
		makeLandApproachItem(geometry.north.lat, geometry.north.lon, geometry.north.alt, kApproachRadius),
	});
	battery_status_s battery{};
	battery.timestamp = hrt_absolute_time();
	battery.connected = true;
	battery.time_remaining_s = 3600.f;
	orb_advert_t battery_pub = orb_advertise(ORB_ID(battery_status), &battery);
	uORB::SubscriptionData<rtl_status_s> rtl_status_sub{ORB_ID(rtl_status)};

	_rtl.evaluateReturnTypeForTest(6);

	EXPECT_TRUE(rtl_status_sub.update());
	EXPECT_EQ(rtl_status_sub.get().safe_point_index, UINT8_MAX);
	EXPECT_TRUE(rtl_status_sub.get().has_vtol_approach);
	orb_unadvertise(battery_pub);
}

// WHY: the mission check reads rtl_status.has_vtol_approach for the Return type in use.
// WHAT: RTL_TYPE 5, and 6 beyond the battery, report the approach of a rally point they check.
TEST_F(RTLTest, Types5And6ReportTheApproachAtTheRallyPoint)
{
	const ApproachGeometry geometry = makeApproachGeometry();
	publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt + 100.f);
	publishLandDetected(false);
	// Home farther than the rally point, which return.md requires for type 6 to take it
	publishHomePosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, -300.f, 0.f, kAlt));
	loadSafePointsIntoRouteCache({
		makeSafePointItem(geometry.land.lat, geometry.land.lon, geometry.land.alt, navigator_mission_item_s::FRAME_GLOBAL),
		makeLandApproachItem(geometry.north.lat, geometry.north.lon, geometry.north.alt, kApproachRadius),
	});
	battery_status_s battery{};
	battery.timestamp = hrt_absolute_time();
	battery.connected = true;
	battery.time_remaining_s = 1.f;
	orb_advert_t battery_pub = orb_advertise(ORB_ID(battery_status), &battery);
	uORB::SubscriptionData<rtl_status_s> rtl_status_sub{ORB_ID(rtl_status)};

	for (const int32_t rtl_type : {5, 6}) {
		SCOPED_TRACE(::testing::Message() << "RTL_TYPE=" << rtl_type);
		_rtl.evaluateReturnTypeForTest(rtl_type);

		EXPECT_TRUE(rtl_status_sub.update());
		EXPECT_EQ(rtl_status_sub.get().safe_point_index, 0);
		EXPECT_TRUE(rtl_status_sub.get().has_vtol_approach);
	}

	orb_unadvertise(battery_pub);
}
#endif

// WHY: a rally point Return never flies to Home, but a rally point relative to Home has no altitude without one.
// WHAT: without a Home altitude, RTL_TYPE 5 skips the relative rally point for the absolute one and still
// estimates the return; with only the relative one it reports no rally point, which blocks Return.
TEST_F(RTLTest, RallyPointReturnWithoutHomeTakesOnlyAbsoluteRallyPoints)
{
	int32_t rtl_type = 5;
	ASSERT_EQ(param_set(param_find("RTL_TYPE"), &rtl_type), PX4_OK);
	_rtl.updateParamsForTest();
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt + 100.f);
	publishLandDetected(false);
	publishInvalidHome();

	// GIVEN: a rally point 100 m north relative to Home and one 300 m north at an absolute altitude
	const PositionYawSetpoint relative = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, 50.f);
	const PositionYawSetpoint absolute = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt);
	const mission_item_s relative_item = makeSafePointItem(relative.lat, relative.lon, 50.f,
					     navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT);
	const mission_item_s absolute_item = makeSafePointItem(absolute.lat, absolute.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL);
	ASSERT_NO_FATAL_FAILURE(loadSafePointsIntoRouteCache({relative_item, absolute_item}));

	// WHEN: Return evaluates while inactive
	uORB::SubscriptionData<rtl_status_s> rtl_status_sub{ORB_ID(rtl_status)};
	uORB::SubscriptionData<rtl_time_estimate_s> estimate_sub{ORB_ID(rtl_time_estimate)};
	_rtl.run(false);

	// THEN: it takes the absolute rally point and estimates the return without a Home
	ASSERT_TRUE(rtl_status_sub.update());
	EXPECT_EQ(rtl_status_sub.get().safe_point_index, 1);
	ASSERT_TRUE(estimate_sub.update());
	EXPECT_TRUE(estimate_sub.get().valid);

	// WHEN: only the relative rally point is left, THEN: there is no rally point to return to
	ASSERT_NO_FATAL_FAILURE(loadSafePointsIntoRouteCache({relative_item}));
	_rtl.decideRtlTypeForTest();
	ASSERT_TRUE(rtl_status_sub.update());
	EXPECT_EQ(rtl_status_sub.get().safe_point_index, UINT8_MAX);
}

class RTLClimbUpdateTest : public RTLTest, public ::testing::WithParamInterface<std::tuple<bool, uint8_t>> {};

TEST_P(RTLClimbUpdateTest, KeepsPendingClimbAcrossCursorUpdates)
{
	const bool is_vtol = std::get<0>(GetParam());
	const uint8_t vehicle_type = std::get<1>(GetParam());
	const float return_alt = kAlt + 60.f;
	publishVehicleStatus(is_vtol, vehicle_type);
	publishLandDetected(false);
	_navigator.get_vstatus()->is_vtol = is_vtol;
	_navigator.get_vstatus()->vehicle_type = vehicle_type;
	_navigator.get_land_detected()->landed = false;
	_navigator.get_mission_result()->valid = true;

	auto setAltitude = [&](float alt) {
		publishGlobalPosition(kBaseLat, kBaseLon, alt);
		_navigator.get_global_position()->lat = kBaseLat;
		_navigator.get_global_position()->lon = kBaseLon;
		_navigator.get_global_position()->alt = alt;
	};
	setAltitude(kAlt);

	mission_item_s land_start{};
	land_start.nav_cmd = NAV_CMD_DO_LAND_START;
	land_start.autocontinue = true;
	const auto first_position = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt + 30.f);
	mission_item_s first = makeSafePointItem(first_position.lat, first_position.lon, first_position.alt,
			       navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_WAYPOINT);
	first.autocontinue = true;
	mission_item_s second = first;
	second.lat += 0.001;
	mission_item_s land = second;
	land.nav_cmd = NAV_CMD_LAND;
	std::vector<mission_item_s> items{land_start, first, second, land};

	mission_s mission{};
	mission.timestamp = hrt_absolute_time();
	mission.count = items.size();
	mission.land_start_index = 0;
	mission.land_index = 3;
	mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_1;

	for (size_t i = 0; i < items.size(); ++i) {
		ASSERT_TRUE(_dataman_client.writeSync(DM_KEY_WAYPOINTS_OFFBOARD_1, i,
						      reinterpret_cast<uint8_t *>(&items[i]), sizeof(items[i])));
	}

	publishMission(mission);
	RtlDirectMissionLandTestPeer rtl{&_navigator, mission};
	rtl.loadTestMission(items);
	rtl.setRtlAlt(return_alt);
	rtl.run(false);
	rtl.run(true);
	ASSERT_TRUE(rtl.isClimbing());

	// Real mission-topic updates must preserve the climb and accept the new cursor.
	for (int32_t index : {1, 2, 1}) {
		mission.current_seq = index;
		mission.timestamp = hrt_absolute_time();
		publishMission(mission);
		rtl.run(true);
		EXPECT_EQ(rtl.mission().current_seq, index);
		EXPECT_TRUE(rtl.isClimbing());
		const auto &setpoint = _navigator.get_position_setpoint_triplet()->current;
		EXPECT_TRUE(setpoint.valid);
		EXPECT_NEAR(setpoint.lat, kBaseLat, 1e-9);
		EXPECT_NEAR(setpoint.lon, kBaseLon, 1e-9);
		EXPECT_FLOAT_EQ(setpoint.alt, return_alt);
	}

	// Reaching the climb altitude resumes the selected item without skipping it.
	setAltitude(return_alt);
	rtl.run(true);
	EXPECT_FALSE(rtl.isClimbing());
	EXPECT_EQ(rtl.mission().current_seq, 1);
	EXPECT_NEAR(_navigator.get_position_setpoint_triplet()->current.lat, first.lat, 1e-9);
	rtl.run(true);
	EXPECT_EQ(rtl.mission().current_seq, 1);

	// A later cursor update below the return altitude must not restart the initial climb.
	setAltitude(kAlt);
	mission.current_seq = 2;
	mission.timestamp = hrt_absolute_time();
	publishMission(mission);
	rtl.run(true);
	EXPECT_FALSE(rtl.isClimbing());
	EXPECT_NEAR(_navigator.get_position_setpoint_triplet()->current.lat, second.lat, 1e-9);

	// Re-entering RTL recomputes the requirement from the current altitude.
	rtl.run(false);
	rtl.run(true);
	EXPECT_TRUE(rtl.isClimbing());
	rtl.run(false);
	setAltitude(return_alt + 10.f);
	rtl.run(true);
	EXPECT_FALSE(rtl.isClimbing());
}

INSTANTIATE_TEST_SUITE_P(VehicleTypes, RTLClimbUpdateTest,
			 ::testing::Combine(::testing::Bool(),
					 ::testing::Values(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING,
							 vehicle_status_s::VEHICLE_TYPE_FIXED_WING)));

using LandingStep = RtlDirectMissionLandTestPeer::WorkItemType;

struct LandingAfterClimbCase {
	const char *name;
	bool is_vtol;
	uint8_t vehicle_type;
	NAV_CMD land_cmd;
	float landing_north_m; // from the vehicle
	float landing_yaw; // NAN when not commanded
	LandingStep first_step; // WORK_ITEM_TYPE_DEFAULT is the landing itself
};

// Mission with the test's items, activated without the forced feasibility check of Mission::on_activation()
class MissionTestPeer : public Mission
{
public:
	using Mission::Mission;
	using WorkItemType = Mission::WorkItemType;

	void loadTestMission(const std::vector<mission_item_s> &items) { _mission_store.setItems(items); }
	// Mission::on_activation() would run the forced feasibility check on dataman, not on the items of this test
	void activateForTest() { MissionBase::on_activation(); } // NOLINT(bugprone-parent-virtual-call)
	WorkItemType activeWorkItemType() const { return _work_item_type; }

protected:
	bool loadMissionItemFromCache(int32_t index, mission_item_s &mission_item) override
	{
		return _mission_store.loadItem(index, mission_item);
	}

private:
	navigator_test::VectorMissionItemStore _mission_store{};
};

// A vehicle 15 m below the climb altitude, with a mission that is only a landing (no DO_LAND_START)
class LandingAfterClimbTest : public RTLTest, public ::testing::WithParamInterface<LandingAfterClimbCase>
{
protected:
	using WorkItemType = LandingStep;
	static constexpr float kClimbAlt = kAlt + 30.f;

	void SetUp() override
	{
		RTLTest::SetUp();
		_landing = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, GetParam().landing_north_m, 0.f, kAlt);
		publishVehicleStatus(GetParam().is_vtol, GetParam().vehicle_type);
		publishLandDetected(false);
		_navigator.get_vstatus()->is_vtol = GetParam().is_vtol;
		_navigator.get_vstatus()->vehicle_type = GetParam().vehicle_type;
		_navigator.get_land_detected()->landed = false;
		_navigator.get_mission_result()->valid = true;
		setAltitude(kClimbAlt - 15.f);

		_mission.timestamp = hrt_absolute_time();
		_mission.count = 1;
		_mission.land_start_index = 0;
		_mission.land_index = 0;
		_mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_1;
		publishMission(_mission);
	}

	void setAltitude(float alt)
	{
		publishGlobalPosition(kBaseLat, kBaseLon, alt);
		_navigator.get_global_position()->lat = kBaseLat;
		_navigator.get_global_position()->lon = kBaseLon;
		_navigator.get_global_position()->alt = alt;
	}

	// A climb counts as reached inside the altitude acceptance radius: stop 0.5 m below, inside it for every vehicle
	void reachClimbAltitude() { setAltitude(kClimbAlt - 0.5f); }

	mission_item_s makeLanding(float alt) const
	{
		mission_item_s land = makeSafePointItem(_landing.lat, _landing.lon, alt, navigator_mission_item_s::FRAME_GLOBAL, GetParam().land_cmd);
		land.yaw = GetParam().landing_yaw;
		land.autocontinue = true;
		return land;
	}

	// Once the climb is reached, the first landing step happens at the climb altitude, or the landing starts at once
	void expectLandingStart(WorkItemType work_item_type)
	{
		const position_setpoint_s &current = _navigator.get_position_setpoint_triplet()->current;
		ASSERT_TRUE(current.valid);
		EXPECT_NEAR(current.lat, _landing.lat, 1e-9);
		EXPECT_NEAR(current.lon, _landing.lon, 1e-9);
		EXPECT_EQ(work_item_type, GetParam().first_step);

		if (GetParam().first_step == WorkItemType::WORK_ITEM_TYPE_DEFAULT) {
			EXPECT_EQ(current.type, position_setpoint_s::SETPOINT_TYPE_LAND);

		} else {
			EXPECT_EQ(current.type, position_setpoint_s::SETPOINT_TYPE_POSITION);
			EXPECT_FLOAT_EQ(current.alt, kClimbAlt);
		}
	}

	PositionYawSetpoint _landing{};
	mission_s _mission{};
};

// WHY: a land setpoint descends at once, so a multicopter, or a VTOL before its back-transition, first moves to the
// landing at altitude, and turns to a commanded landing yaw. After Return's climb those steps were skipped, and the
// vehicle could touch down short.
// WHAT: once the climb is reached, Return flies to the landing at the return altitude, or aligns there when it climbed
// above the landing; a fixed-wing still gets its landing directly.
TEST_P(LandingAfterClimbTest, ReturnStartsTheLandingStepsAtTheReturnAltitude)
{
	// GIVEN: Return heads for the mission landing below the return altitude
	RtlDirectMissionLandTestPeer rtl{&_navigator, _mission};
	rtl.loadTestMission({makeLanding(kAlt)});
	rtl.setRtlAlt(kClimbAlt);
	rtl.run(false);
	rtl.run(true);
	ASSERT_TRUE(rtl.isClimbing());

	// WHEN: the climb is reached (a fixed-wing first enters its loiter, then climbs in it)
	rtl.run(true);
	reachClimbAltitude();
	rtl.run(true);
	ASSERT_FALSE(rtl.isClimbing());

	// THEN: the landing steps start at the return altitude, or a fixed-wing lands directly
	expectLandingStart(rtl.activeWorkItemType());
}

// WHY: Mission also climbs first when it starts or resumes below its next item, a landing included, and then takes
// the same landing steps.
// WHAT: once that climb is reached, the landing steps start at the climb altitude; a fixed-wing still gets its
// landing directly.
TEST_P(LandingAfterClimbTest, MissionStartsTheLandingStepsAtTheClimbAltitude)
{
	// GIVEN: Mission resumes in the air on a landing item above the vehicle
	MissionTestPeer mission{&_navigator};
	mission.loadTestMission({makeLanding(kClimbAlt)});
	mission.on_inactive();
	mission.activateForTest();
	ASSERT_EQ(mission.activeWorkItemType(), WorkItemType::WORK_ITEM_TYPE_CLIMB);

	// WHEN: the climb is reached
	mission.on_active();
	reachClimbAltitude();
	mission.on_active();
	ASSERT_NE(mission.activeWorkItemType(), WorkItemType::WORK_ITEM_TYPE_CLIMB);

	// THEN: the landing steps start at the climb altitude, or a fixed-wing lands directly
	expectLandingStart(mission.activeWorkItemType());
}

constexpr uint8_t kRotaryWing = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
constexpr uint8_t kFixedWing = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
constexpr LandingStep kMoveToLand = LandingStep::WORK_ITEM_TYPE_MOVE_TO_LAND;
constexpr LandingStep kAlignToLand = LandingStep::WORK_ITEM_TYPE_ALIGN_TO_LAND;
constexpr LandingStep kLandAtOnce = LandingStep::WORK_ITEM_TYPE_DEFAULT;

INSTANTIATE_TEST_SUITE_P(
	Vehicles, LandingAfterClimbTest,
	::testing::Values(
		LandingAfterClimbCase{"Multicopter", false, kRotaryWing, NAV_CMD_LAND, 200.f, NAN, kMoveToLand},
		LandingAfterClimbCase{"MulticopterAboveTheLanding", false, kRotaryWing, NAV_CMD_LAND, 0.f, -0.7f, kAlignToLand},
		LandingAfterClimbCase{"VtolInHover", true, kRotaryWing, NAV_CMD_VTOL_LAND, 200.f, NAN, kMoveToLand},
		LandingAfterClimbCase{"VtolInFixedWing", true, kFixedWing, NAV_CMD_VTOL_LAND, 200.f, NAN, kMoveToLand},
		LandingAfterClimbCase{"FixedWing", false, kFixedWing, NAV_CMD_LAND, 200.f, NAN, kLandAtOnce}),
	[](const ::testing::TestParamInfo<LandingAfterClimbTest::ParamType> &param_info)
{
	return std::string(param_info.param.name);
});

// WHY: A VTOL landing with finite yaw, must rotate before proceeding with its landing, however it must
// also widend its acceptance heights for the landing waypoint to account for the back-transition
// WHAT: A VTOL_LAND item with a finite yaw is driven through MOVE_TO_LAND, the back-transition,
// ALIGN_TO_LAND, and back to VTOL_LAND.
TEST_F(RTLTest, DirectMissionLandAlignsToCommandedYawBeforeDescending)
{
	using WorkItemType = RtlDirectMissionLandTestPeer::WorkItemType;
	constexpr float kLandYaw = 1.2f;

	mission_s mission{};
	mission.timestamp = hrt_absolute_time();
	mission.current_seq = 0;
	mission.count = 1;
	mission.land_start_index = 0;
	mission.land_index = 0;
	mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_1;

	mission_item_s land = makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_VTOL_LAND);
	land.autocontinue = true;
	land.yaw = kLandYaw;

	// GIVEN: A VTOL approaching its land point as a fixed wing, with a commanded landing yaw.
	// Publish the mission itself too: unlike a single activation check, this test calls
	// on_active() repeatedly, and MissionBase::updateMavlinkMission() reads the real `mission`
	// topic there. Without this, a fresh Subscription's first update() picks up whatever another
	// test last left on that (process-wide) topic and clobbers _mission with unrelated data.
	publishMission(mission);
	publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);
	publishLandDetected(false);
	_navigator.get_mission_result()->valid = true;

	// is_mission_item_reached_or_completed() reads the navigator's own cached vehicle state
	// rather than MissionBase's subscriptions, so both must be kept in sync by the test.
	_navigator.get_global_position()->lat = kBaseLat;
	_navigator.get_global_position()->lon = kBaseLon;
	_navigator.get_global_position()->alt = kAlt;
	_navigator.get_global_position()->timestamp = hrt_absolute_time();
	_navigator.get_land_detected()->landed = false;
	_navigator.get_vstatus()->vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	_navigator.get_vstatus()->is_vtol = true;
	_navigator.get_vstatus()->in_transition_mode = false;

	RtlDirectMissionLandTestPeer direct_mission_land{&_navigator, mission};
	direct_mission_land.loadTestMission({land});
	direct_mission_land.setRtlAlt(kAlt);

	// WHEN: The mission activates.
	direct_mission_land.activateForTest();

	// THEN: It moves to the land waypoint first as a fixed wing, with yaw ignored.
	ASSERT_EQ(direct_mission_land.activeWorkItemType(), WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND);
	EXPECT_EQ(direct_mission_land.activeNavCommand(), NAV_CMD_WAYPOINT);
	EXPECT_TRUE(std::isnan(direct_mission_land.activeYaw()));

	// WHEN: The vehicle reaches the land point and requests the back-transition to multicopter.
	direct_mission_land.on_active();

	ASSERT_EQ(direct_mission_land.activeWorkItemType(), WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND_AFTER_TRANSITION);
	EXPECT_EQ(direct_mission_land.activeNavCommand(), NAV_CMD_DO_VTOL_TRANSITION);

	// WHEN: The back-transition completes.
	publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	_navigator.get_vstatus()->vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	_navigator.get_vstatus()->is_vtol = true;
	_navigator.get_vstatus()->in_transition_mode = false;
	direct_mission_land.on_active();

	// THEN: It aligns to the commanded landing yaw before descending, holding the current
	// altitude, and widens the altitude acceptance radius the same way MOVE_TO_LAND does.
	ASSERT_EQ(direct_mission_land.activeWorkItemType(), WorkItemType::WORK_ITEM_TYPE_ALIGN_TO_LAND);
	EXPECT_EQ(direct_mission_land.activeNavCommand(), NAV_CMD_WAYPOINT);
	EXPECT_FLOAT_EQ(direct_mission_land.activeYaw(), kLandYaw);
	EXPECT_FLOAT_EQ(_navigator.get_position_setpoint_triplet()->current.alt_acceptance_radius, FLT_MAX);

	// WHEN: The vehicle finishes rotating to the commanded landing yaw.
	_navigator.get_local_position()->heading = kLandYaw;
	_navigator.get_local_position()->heading_good_for_control = true;
	direct_mission_land.on_active();

	// THEN: It falls through to the real landing item with the commanded yaw intact.
	EXPECT_EQ(direct_mission_land.activeWorkItemType(), WorkItemType::WORK_ITEM_TYPE_DEFAULT);
	EXPECT_EQ(direct_mission_land.activeNavCommand(), NAV_CMD_VTOL_LAND);
	EXPECT_FLOAT_EQ(direct_mission_land.activeYaw(), kLandYaw);
}

// WHY: With no commanded landing yaw there is nothing to align to, so the mission must
// go straight from the back-transition to the real landing item, never stopping to rotate.
// WHAT: A VTOL_LAND item with yaw = NaN skips ALIGN_TO_LAND entirely.
TEST_F(RTLTest, DirectMissionLandSkipsAlignWhenYawNotCommanded)
{
	using WorkItemType = RtlDirectMissionLandTestPeer::WorkItemType;

	mission_s mission{};
	mission.timestamp = hrt_absolute_time();
	mission.current_seq = 0;
	mission.count = 1;
	mission.land_start_index = 0;
	mission.land_index = 0;
	mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_1;

	mission_item_s land = makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_VTOL_LAND);
	land.autocontinue = true;
	land.yaw = NAN;

	// GIVEN: A VTOL approaching its land point as a fixed wing, with no commanded landing yaw.
	publishMission(mission);
	publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);
	publishLandDetected(false);
	_navigator.get_mission_result()->valid = true;

	_navigator.get_global_position()->lat = kBaseLat;
	_navigator.get_global_position()->lon = kBaseLon;
	_navigator.get_global_position()->alt = kAlt;
	_navigator.get_global_position()->timestamp = hrt_absolute_time();
	_navigator.get_land_detected()->landed = false;
	_navigator.get_vstatus()->vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	_navigator.get_vstatus()->is_vtol = true;
	_navigator.get_vstatus()->in_transition_mode = false;

	RtlDirectMissionLandTestPeer direct_mission_land{&_navigator, mission};
	direct_mission_land.loadTestMission({land});
	direct_mission_land.setRtlAlt(kAlt);

	// WHEN: The mission activates and the vehicle reaches the land point to request the
	// back-transition, exactly as in the commanded-yaw case.
	direct_mission_land.activateForTest();
	ASSERT_EQ(direct_mission_land.activeWorkItemType(), WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND);

	direct_mission_land.on_active();
	ASSERT_EQ(direct_mission_land.activeWorkItemType(), WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND_AFTER_TRANSITION);
	EXPECT_EQ(direct_mission_land.activeNavCommand(), NAV_CMD_DO_VTOL_TRANSITION);

	// WHEN: The back-transition completes.
	publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	_navigator.get_vstatus()->vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	_navigator.get_vstatus()->is_vtol = true;
	_navigator.get_vstatus()->in_transition_mode = false;
	direct_mission_land.on_active();

	// THEN: With no yaw to align to, it lands directly -- no ALIGN_TO_LAND stop in between.
	EXPECT_EQ(direct_mission_land.activeWorkItemType(), WorkItemType::WORK_ITEM_TYPE_DEFAULT);
	EXPECT_EQ(direct_mission_land.activeNavCommand(), NAV_CMD_VTOL_LAND);
	EXPECT_TRUE(std::isnan(direct_mission_land.activeYaw()));
}

// WHY: for a pure multicopter, if a mission item defines the yaw setpoint, the multicopter should
// rotate to the commanded yaw, before descending
// WHAT: A LAND item with a finite yaw is driven through MOVE_TO_LAND and ALIGN_TO_LAND to LAND
// for a pure multicopter, with no back-transition step in between.
TEST_F(RTLTest, DirectMissionLandMcOnlyAlignsToCommandedYawBeforeDescending)
{
	using WorkItemType = RtlDirectMissionLandTestPeer::WorkItemType;
	constexpr float kLandYaw = -0.7f;

	mission_s mission{};
	mission.timestamp = hrt_absolute_time();
	mission.current_seq = 0;
	mission.count = 1;
	mission.land_start_index = 0;
	mission.land_index = 0;
	mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_1;

	mission_item_s land = makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_LAND);
	land.autocontinue = true;
	land.yaw = kLandYaw;

	// GIVEN: A pure multicopter (never VTOL) starting 100 m from the land point.
	const PositionYawSetpoint far_position = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt);

	publishMission(mission);
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(far_position.lat, far_position.lon, kAlt);
	publishLandDetected(false);
	_navigator.get_mission_result()->valid = true;

	_navigator.get_global_position()->lat = far_position.lat;
	_navigator.get_global_position()->lon = far_position.lon;
	_navigator.get_global_position()->alt = kAlt;
	_navigator.get_global_position()->timestamp = hrt_absolute_time();
	_navigator.get_land_detected()->landed = false;
	_navigator.get_vstatus()->vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	_navigator.get_vstatus()->is_vtol = false;

	RtlDirectMissionLandTestPeer direct_mission_land{&_navigator, mission};
	direct_mission_land.loadTestMission({land});
	direct_mission_land.setRtlAlt(kAlt);

	// WHEN: The mission activates while the vehicle is still far from the land point.
	direct_mission_land.activateForTest();

	// THEN: It moves to the land waypoint first (too far away), with yaw ignored.
	ASSERT_EQ(direct_mission_land.activeWorkItemType(), WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND);
	EXPECT_EQ(direct_mission_land.activeNavCommand(), NAV_CMD_WAYPOINT);
	EXPECT_TRUE(std::isnan(direct_mission_land.activeYaw()));

	// WHEN: The vehicle arrives at the land point.
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);
	_navigator.get_global_position()->lat = kBaseLat;
	_navigator.get_global_position()->lon = kBaseLon;
	direct_mission_land.on_active();

	// THEN: With no VTOL back-transition to wait for, it goes straight from MOVE_TO_LAND to
	// aligning on the commanded landing yaw while holding the current altitude.
	ASSERT_EQ(direct_mission_land.activeWorkItemType(), WorkItemType::WORK_ITEM_TYPE_ALIGN_TO_LAND);
	EXPECT_EQ(direct_mission_land.activeNavCommand(), NAV_CMD_WAYPOINT);
	EXPECT_FLOAT_EQ(direct_mission_land.activeYaw(), kLandYaw);

	// WHEN: The vehicle finishes rotating to the commanded landing yaw.
	_navigator.get_local_position()->heading = kLandYaw;
	_navigator.get_local_position()->heading_good_for_control = true;
	direct_mission_land.on_active();

	// THEN: It falls through to the real landing item with the commanded yaw intact.
	EXPECT_EQ(direct_mission_land.activeWorkItemType(), WorkItemType::WORK_ITEM_TYPE_DEFAULT);
	EXPECT_EQ(direct_mission_land.activeNavCommand(), NAV_CMD_LAND);
	EXPECT_FLOAT_EQ(direct_mission_land.activeYaw(), kLandYaw);
}

// WHY: for a pure multicopter: no commanded yaw means no ALIGN_TO_LAND stop.
// WHAT: A LAND item with yaw = NaN skips ALIGN_TO_LAND and lands directly after MOVE_TO_LAND.
TEST_F(RTLTest, DirectMissionLandMcOnlySkipsAlignWhenYawNotCommanded)
{
	using WorkItemType = RtlDirectMissionLandTestPeer::WorkItemType;

	mission_s mission{};
	mission.timestamp = hrt_absolute_time();
	mission.current_seq = 0;
	mission.count = 1;
	mission.land_start_index = 0;
	mission.land_index = 0;
	mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_1;

	mission_item_s land = makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_LAND);
	land.autocontinue = true;
	land.yaw = NAN;

	// GIVEN: A pure multicopter (never VTOL) starting 100 m from the land point, with no
	// commanded landing yaw.
	const PositionYawSetpoint far_position = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt);

	publishMission(mission);
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(far_position.lat, far_position.lon, kAlt);
	publishLandDetected(false);
	_navigator.get_mission_result()->valid = true;

	_navigator.get_global_position()->lat = far_position.lat;
	_navigator.get_global_position()->lon = far_position.lon;
	_navigator.get_global_position()->alt = kAlt;
	_navigator.get_global_position()->timestamp = hrt_absolute_time();
	_navigator.get_land_detected()->landed = false;
	_navigator.get_vstatus()->vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	_navigator.get_vstatus()->is_vtol = false;

	RtlDirectMissionLandTestPeer direct_mission_land{&_navigator, mission};
	direct_mission_land.loadTestMission({land});
	direct_mission_land.setRtlAlt(kAlt);

	// WHEN: The mission activates while still far from the land point.
	direct_mission_land.activateForTest();
	ASSERT_EQ(direct_mission_land.activeWorkItemType(), WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND);

	// WHEN: The vehicle arrives at the land point.
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);
	_navigator.get_global_position()->lat = kBaseLat;
	_navigator.get_global_position()->lon = kBaseLon;
	direct_mission_land.on_active();

	// THEN: With no yaw to align to, it lands directly -- no ALIGN_TO_LAND stop in between.
	EXPECT_EQ(direct_mission_land.activeWorkItemType(), WorkItemType::WORK_ITEM_TYPE_DEFAULT);
	EXPECT_EQ(direct_mission_land.activeNavCommand(), NAV_CMD_LAND);
	EXPECT_TRUE(std::isnan(direct_mission_land.activeYaw()));
}

// WHY: the mission-landing executor kept the return altitude of its creation, here on the ground at the landing.
// WHAT: with the default cone, a multicopter's Return to the mission landing climbs to RTL_RETURN_ALT.
TEST_F(RTLTest, MissionLandingReturnSelectedOnTheGroundClimbsToReturnAltitude)
{
	int32_t rtl_type = 1; // the mission landing before Home
	int32_t cone_angle = 45; // the default
	float return_alt = 60.f; // the parameter default; multicopter airframes start at 30
	ASSERT_EQ(param_set(param_find("RTL_TYPE"), &rtl_type), PX4_OK);
	ASSERT_EQ(param_set(param_find("RTL_CONE_ANG"), &cone_angle), PX4_OK);
	ASSERT_EQ(param_set(param_find("RTL_RETURN_ALT"), &return_alt), PX4_OK);
	_rtl.updateParamsForTest();

	// GIVEN: a multicopter landed at Home, where its mission lands, which created the mission-landing executor
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);
	publishLandDetected(true);

	mission_item_s land_start = makeSafePointItem(0., 0., 0.f, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_DO_LAND_START);
	mission_item_s land_item = makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_LAND);
	land_start.autocontinue = true;
	land_item.autocontinue = true;
	writeMissionToDataman(DM_KEY_WAYPOINTS_OFFBOARD_0, {land_start, land_item});

	mission_s mission{};
	mission.timestamp = hrt_absolute_time();
	mission.mission_id = 72;
	mission.count = 2;
	mission.land_start_index = 0;
	mission.land_index = 1;
	mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_0;
	publishMission(mission);
	setMissionResultValid(mission);

	MissionRouteCache &mission_route_cache = _navigator.get_mission_route_cache();
	ASSERT_TRUE(MissionRouteCacheTestPeer::runCacheUntil(mission_route_cache, mission,
			[&] { return mission_route_cache.missionLandItemReady(); }));

	_rtl.on_inactive();
	_rtl.decideRtlTypeForTest();
	ASSERT_EQ(_rtl.rtlTypeForTest(), RTL::RtlType::RTL_DIRECT_MISSION_LAND);

	// WHEN: Return starts 500 m away, 30 m above the landing
	publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 500.f, 0.f, kAlt + 30.f));
	publishLandDetected(false);
	_rtl.run(true);

	// THEN: it first climbs to RTL_RETURN_ALT above the landing
	const position_setpoint_s &current = _navigator.get_position_setpoint_triplet()->current;
	ASSERT_TRUE(current.valid);
	EXPECT_NEAR(current.alt, kAlt + return_alt, 0.1f);

	// the dataman is shared by every case in this binary
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_WAYPOINTS_OFFBOARD_0));
}

// WHY: Return recomputes its altitude at every evaluation, but the mission-landing executor only got it when created.
// WHAT: a mission-landing Return climbs to the latest return altitude, here after RTL_RETURN_ALT was raised.
TEST_F(RTLTest, MissionLandingReturnClimbsToTheLatestReturnAltitude)
{
	int32_t rtl_type = 3; // RTL_TYPE_DIRECT_WITH_MISSION_LAND
	float return_alt = 60.f;
	ASSERT_EQ(param_set(param_find("RTL_TYPE"), &rtl_type), PX4_OK);
	ASSERT_EQ(param_set(param_find("RTL_RETURN_ALT"), &return_alt), PX4_OK);
	_rtl.updateParamsForTest();

	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt + 30.f);
	publishLandDetected(false);
	publishHomePosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, -300.f, 0.f, kAlt));

	// GIVEN: a mission landing 100 m away, closer than Home, which created the mission-landing executor
	const PositionYawSetpoint land = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt);
	mission_item_s land_start = makeSafePointItem(0., 0., 0.f, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_DO_LAND_START);
	mission_item_s land_item = makeSafePointItem(land.lat, land.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_LAND);
	land_start.autocontinue = true;
	land_item.autocontinue = true;
	writeMissionToDataman(DM_KEY_WAYPOINTS_OFFBOARD_0, {land_start, land_item});

	mission_s mission{};
	mission.timestamp = hrt_absolute_time();
	mission.mission_id = 71;
	mission.count = 2;
	mission.land_start_index = 0;
	mission.land_index = 1;
	mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_0;
	publishMission(mission);
	setMissionResultValid(mission);

	MissionRouteCache &mission_route_cache = _navigator.get_mission_route_cache();
	ASSERT_TRUE(MissionRouteCacheTestPeer::runCacheUntil(mission_route_cache, mission,
			[&] { return mission_route_cache.missionLandItemReady(); }));

	_rtl.on_inactive();
	_rtl.decideRtlTypeForTest();
	ASSERT_EQ(_rtl.rtlTypeForTest(), RTL::RtlType::RTL_DIRECT_MISSION_LAND);
	const rtl_time_estimate_s estimate_before = _rtl.missionEstimateForTest();

	// WHEN: the return altitude is raised, then Return starts
	return_alt = 120.f;
	ASSERT_EQ(param_set(param_find("RTL_RETURN_ALT"), &return_alt), PX4_OK);
	_rtl.updateParamsForTest();

	// THEN: the estimate published before Return starts already includes the higher climb
	_rtl.decideRtlTypeForTest();
	const rtl_time_estimate_s estimate_after = _rtl.missionEstimateForTest();
	ASSERT_TRUE(estimate_before.valid && estimate_after.valid);
	EXPECT_GT(estimate_after.time_estimate, estimate_before.time_estimate);

	_rtl.run(true);

	// AND: it climbs to the new return altitude, not the one from when the executor was created
	const position_setpoint_s &current = _navigator.get_position_setpoint_triplet()->current;
	ASSERT_TRUE(current.valid);
	EXPECT_NEAR(current.alt, kAlt + return_alt, 0.1f);

	// the dataman is shared by every case in this binary
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_WAYPOINTS_OFFBOARD_0));
}

TEST_F(RTLTest, MissionFastKeepsVtolInMulticopterMode)
{
	// A VTOL flying in multicopter mode continues the mission as a multicopter.
	// The attitude controller refuses a transition to fixed wing during RTL, so
	// asking for one here left the vehicle waiting on it forever.
	mission_s mission{};
	mission.timestamp = hrt_absolute_time();
	mission.current_seq = 0;
	mission.land_start_index = -1;
	mission.land_index = -1;
	mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_1;

	const PositionYawSetpoint second_position = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt);
	mission_item_s first = makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_WAYPOINT);
	first.autocontinue = true;
	mission_item_s second = makeSafePointItem(second_position.lat, second_position.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL,
				NAV_CMD_WAYPOINT);
	second.autocontinue = true;

	publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);
	publishLandDetected(false);
	_navigator.get_mission_result()->valid = true;

	RtlMissionFastTestPeer mission_fast{&_navigator, mission};
	mission_fast.loadTestMission({first, second});

	// the mode refreshes the mission from the topic at activation, so publish the injected one
	mission.count = 2;
	publishMission(mission);

	mission_fast.activateForTest();

	EXPECT_EQ(mission_fast.activeNavCommand(), NAV_CMD_WAYPOINT);
}

TEST_F(RTLTest, MissionFastReverseKeepsVtolInMulticopterMode)
{
	mission_s mission{};
	mission.timestamp = hrt_absolute_time();
	mission.current_seq = 0;
	mission.land_start_index = -1;
	mission.land_index = -1;
	mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_1;

	const PositionYawSetpoint second_position = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt);
	mission_item_s first = makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_WAYPOINT);
	first.autocontinue = true;
	mission_item_s second = makeSafePointItem(second_position.lat, second_position.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL,
				NAV_CMD_WAYPOINT);
	second.autocontinue = true;

	// At the second waypoint, so the reverse mission has a previous item to fly to
	publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(second_position.lat, second_position.lon, kAlt);
	publishLandDetected(false);
	_navigator.get_mission_result()->valid = true;

	RtlMissionFastReverseTestPeer mission_fast_reverse{&_navigator, mission};
	mission_fast_reverse.loadTestMission({first, second});

	// the mode refreshes the mission from the topic at activation, so publish the injected one
	mission.count = 2;
	publishMission(mission);

	mission_fast_reverse.activateForTest();

	EXPECT_EQ(mission_fast_reverse.activeNavCommand(), NAV_CMD_WAYPOINT);
}

// WHY: No land point means no usable approach bearing.
// WHAT: The chooser should return an invalid loiter.
TEST(RtlLandingApproachTest, RequiresLandLocation)
{
	// GIVEN: A valid loiter and no land point.
	const PositionYawSetpoint north_approach = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 50.f, 0.f, kAlt + 20.f);
	land_approaches_s vtol_land_approaches{};
	vtol_land_approaches.approaches[0] = makeLoiterPoint(north_approach);

	// WHEN: The chooser runs.
	const loiter_point_s selected_approach = mission_route::chooseBestLandingApproach(vtol_land_approaches,
			makeWind(1.f, 0.f));

	// THEN: It returns no approach.
	EXPECT_FALSE(selected_approach.isValid());
}

// WHY: Approach bearing is measured from the land point.
// WHAT: The approach downwind of the land point should be selected.
TEST(RtlLandingApproachTest, UsesLandLocationAsBearingOrigin)
{
	// GIVEN: Two approaches on opposite sides of the land point and a 60 degree wind.
	const wind_s wind = makeWind(1.f, std::sqrt(3.0f));
	const ApproachGeometry geometry = makeApproachGeometry();
	land_approaches_s vtol_land_approaches{};
	vtol_land_approaches.land_location_lat_lon(0) = geometry.land.lat;
	vtol_land_approaches.land_location_lat_lon(1) = geometry.land.lon;
	vtol_land_approaches.approaches[0] = makeLoiterPoint(geometry.north);
	vtol_land_approaches.approaches[1] = makeLoiterPoint(geometry.south);

	// WHEN: The chooser evaluates the block.
	const loiter_point_s selected_approach = mission_route::chooseBestLandingApproach(vtol_land_approaches, wind);

	// THEN: The north approach is selected.
	expectLoiterPointNear(selected_approach, geometry.north);
}

// WHY: The wind velocity points where the wind blows toward, and the vehicle should land into the wind.
// WHAT: The approach downwind of the land point should be selected; two winds rule out swapped or mirrored axes.
TEST(RtlLandingApproachTest, SelectsApproachDownwindOfLandPoint)
{
	// GIVEN: Approaches north, east, south and west of the land point.
	const ApproachGeometry geometry = makeApproachGeometry();
	land_approaches_s approaches{};
	approaches.land_location_lat_lon = matrix::Vector2d(geometry.land.lat, geometry.land.lon);
	approaches.approaches[0] = makeLoiterPoint(geometry.north);
	approaches.approaches[1] = makeLoiterPoint(geometry.east);
	approaches.approaches[2] = makeLoiterPoint(geometry.south);
	approaches.approaches[3] = makeLoiterPoint(geometry.west);

	// WHEN: The wind blows toward 30 degrees.
	const wind_s wind_toward_30_deg = makeWind(std::sqrt(3.0f), 1.f);

	// THEN: The north approach is selected.
	expectLoiterPointNear(mission_route::chooseBestLandingApproach(approaches, wind_toward_30_deg), geometry.north);

	// WHEN: The wind blows toward 120 degrees.
	const wind_s wind_toward_120_deg = makeWind(-1.f, std::sqrt(3.0f));

	// THEN: The east approach is selected.
	expectLoiterPointNear(mission_route::chooseBestLandingApproach(approaches, wind_toward_120_deg), geometry.east);
}

// WHY: An invalid slot must never win, and ties must not depend on anything but the slot order.
// WHAT: The first of two equally aligned valid approaches should win; a NaN wind or a block without one gives none.
TEST(RtlLandingApproachTest, KeepsFirstApproachOnEqualBearings)
{
	// GIVEN: Three approaches on the same bearing: the first without a height, the third 10 m higher.
	const ApproachGeometry geometry = makeApproachGeometry();
	land_approaches_s approaches{};
	approaches.land_location_lat_lon = matrix::Vector2d(geometry.land.lat, geometry.land.lon);
	approaches.approaches[0] = makeLoiterPoint(geometry.north);
	approaches.approaches[0].height_m = NAN;
	approaches.approaches[1] = makeLoiterPoint(geometry.north);
	approaches.approaches[2] = makeLoiterPoint(geometry.north);
	approaches.approaches[2].height_m += 10.f;

	// WHEN: The chooser evaluates the block.
	const wind_s wind_toward_north = makeWind(1.f, 0.f);
	const loiter_point_s selected_approach = mission_route::chooseBestLandingApproach(approaches, wind_toward_north);

	// THEN: It skips the approach without a height and keeps the first of the two valid ones.
	expectLoiterPointNear(selected_approach, geometry.north);

	// WHEN: The wind estimate is NaN.
	const loiter_point_s nan_wind_approach = mission_route::chooseBestLandingApproach(approaches, makeWind(NAN, NAN));

	// THEN: The chooser returns no approach, so RTL loiters over the land point.
	EXPECT_FALSE(nan_wind_approach.isValid());

	// WHEN: No slot holds a valid approach.
	approaches.resetAllApproaches();

	// THEN: The chooser returns no approach.
	EXPECT_FALSE(mission_route::chooseBestLandingApproach(approaches, wind_toward_north).isValid());
}

class SelectLandingApproachVehicleStateTest :
	public RTLTest,
	public ::testing::WithParamInterface<VehicleStateCase>
{
};

// WHY: Only VTOL in FW mode should use an approach loiter.
// WHAT: All other vehicle states should reject it.
TEST_P(SelectLandingApproachVehicleStateTest, SelectLandingApproachHonorsVehicleState)
{
	const VehicleStateCase &test_case = GetParam();

	// GIVEN: One valid approach block, a 60 degree wind, and one vehicle state.
	const ApproachGeometry geometry = makeApproachGeometry();
	loadSafePointsIntoRouteCache({
		makeSafePointItem(geometry.land.lat, geometry.land.lon, geometry.land.alt, navigator_mission_item_s::FRAME_GLOBAL),
		makeLandApproachItem(geometry.north.lat, geometry.north.lon, geometry.north.alt, kApproachRadius),
		makeLandApproachItem(geometry.south.lat, geometry.south.lon, geometry.south.alt, kApproachRadius),
	});
	publishWind(1.f, std::sqrt(3.0f));
	publishVehicleStatus(test_case.is_vtol, test_case.vehicle_type);

	// WHEN: selectLandingApproach evaluates the destination.
	const loiter_point_s selected_approach = _rtl.selectLandingApproachForTest(geometry.land);

	// THEN: Only VTOL FW gets the selected approach.
	if (test_case.expect_valid) {
		expectLoiterPointNear(selected_approach, geometry.north);

	} else {
		EXPECT_FALSE(selected_approach.isValid());
	}
}

INSTANTIATE_TEST_SUITE_P(
	RTL,
	SelectLandingApproachVehicleStateTest,
	::testing::Values(
		VehicleStateCase{"VtolRotaryWing", true, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, false},
		VehicleStateCase{"NonVtolFixedWing", false, vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false},
		VehicleStateCase{"VtolFixedWing", true, vehicle_status_s::VEHICLE_TYPE_FIXED_WING, true}),
	[](const ::testing::TestParamInfo<SelectLandingApproachVehicleStateTest::ParamType> &param_info)
{
	return std::string(param_info.param.test_name);
});

class RtlDirectTestPeer : public RtlDirect
{
public:
	using RtlDirect::RtlDirect;
	const mission_item_s &missionItem() const { return _mission_item; }
};

// WHY: On the land approach loiter force_heading makes a fixed-wing leave the circle on course to the landing point.
// A multicopter, e.g. a VTOL that back-transitioned during the Return, would read it as a heading it must reach.
// WHAT: Return forces the heading on the descend loiter only in fixed-wing flight, and the flag does not carry over
// to a later Return.
TEST_F(RTLTest, LandApproachForcesHeadingOnlyInFixedWingFlight)
{
	float land_delay = 1.f; // a multicopter only descends on the loiter with a land delay
	ASSERT_EQ(param_set(param_find("RTL_LAND_DELAY"), &land_delay), PX4_OK);

	const PositionYawSetpoint destination = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt);
	const PositionYawSetpoint approach = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt + 40.f);
	const float rtl_alt = kAlt + 80.f;
	RtlDirectTestPeer rtl_direct{&_navigator}; // its mission item outlives each Return

	for (const uint8_t vehicle_type : {vehicle_status_s::VEHICLE_TYPE_FIXED_WING, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING}) {
		publishVehicleStatus(true, vehicle_type, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
		_navigator.get_vstatus()->is_vtol = true;
		_navigator.get_vstatus()->vehicle_type = vehicle_type;
		publishLandDetected(false);
		_navigator.get_land_detected()->landed = false;

		// at the approach at Return altitude, so the next item is the descend loiter
		publishGlobalPosition(approach.lat, approach.lon, rtl_alt);
		_navigator.get_global_position()->lat = approach.lat;
		_navigator.get_global_position()->lon = approach.lon;
		_navigator.get_global_position()->alt = rtl_alt;

		rtl_direct.setRtlAlt(rtl_alt);
		rtl_direct.setRtlPosition(destination, makeLoiterPoint(approach));
		rtl_direct.on_activation();
		rtl_direct.on_active();

		ASSERT_EQ(rtl_direct.missionItem().nav_cmd, NAV_CMD_LOITER_TO_ALT);
		EXPECT_EQ(rtl_direct.missionItem().force_heading, vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	}
}

// WHY: RTL must pass its wind estimate to the chooser.
// WHAT: A wind that puts the south approach downwind should select it.
TEST_F(RTLTest, SelectLandingApproachUsesWindEstimate)
{
	// GIVEN: Approaches north and south of the land point and a VTOL in fixed-wing mode.
	const ApproachGeometry geometry = makeApproachGeometry();
	loadSafePointsIntoRouteCache({
		makeSafePointItem(geometry.land.lat, geometry.land.lon, geometry.land.alt, navigator_mission_item_s::FRAME_GLOBAL),
		makeLandApproachItem(geometry.north.lat, geometry.north.lon, geometry.north.alt, kApproachRadius),
		makeLandApproachItem(geometry.south.lat, geometry.south.lon, geometry.south.alt, kApproachRadius),
	});
	publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);

	// WHEN: The wind blows toward 120 degrees.
	publishWind(-1.f, std::sqrt(3.0f));

	// THEN: The south approach is selected, which a zero wind would not do.
	expectLoiterPointNear(_rtl.selectLandingApproachForTest(geometry.land), geometry.south);
}

// WHY: Each rally point owns the loiters that follow it.
// WHAT: Scanning should stop at the next rally point.
TEST_F(RTLTest, GetVtolLandApproachesAtSafePointStopsAtNextRallyPoint)
{
	// GIVEN: One block with two loiters, then a new rally point.
	const PositionYawSetpoint land_1 = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt);
	const PositionYawSetpoint loiter_1 = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 50.f, 0.f, kAlt + 20.f);
	const PositionYawSetpoint loiter_2 = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 50.f, kAlt + 30.f);
	const PositionYawSetpoint land_2 = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt);
	const PositionYawSetpoint loiter_3 = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 250.f, 0.f, kAlt + 40.f);

	VectorProvider provider({
		makeSafePointItem(land_1.lat, land_1.lon, land_1.alt, navigator_mission_item_s::FRAME_GLOBAL),
		makeLandApproachItem(loiter_1.lat, loiter_1.lon, loiter_1.alt, kApproachRadius),
		makeLandApproachItem(loiter_2.lat, loiter_2.lon, loiter_2.alt, kApproachRadius),
		makeSafePointItem(land_2.lat, land_2.lon, land_2.alt, navigator_mission_item_s::FRAME_GLOBAL),
		makeLandApproachItem(loiter_3.lat, loiter_3.lon, loiter_3.alt, kApproachRadius),
	});

	// WHEN: The first block is requested.
	const land_approaches_s scanned_block =
		mission_route::getVtolLandApproachesAtSafePointIndex(provider, 0, kAlt);

	// THEN: Only the first two loiters are returned.
	ASSERT_TRUE(scanned_block.isAnyApproachValid());
	EXPECT_EQ(countValidApproaches(scanned_block), 2);
	expectLoiterPointNear(scanned_block.approaches[0], loiter_1);
	expectLoiterPointNear(scanned_block.approaches[1], loiter_2);
	EXPECT_FALSE(scanned_block.approaches[2].isValid());
}

// WHY: The result array has a fixed size.
// WHAT: Extra loiters should be ignored once it is full.
TEST_F(RTLTest, GetVtolLandApproachesAtSafePointCapsApproachCount)
{
	// GIVEN: More valid loiters than the block can hold.
	const PositionYawSetpoint land = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt);
	std::vector<mission_item_s> mission_items{
		makeSafePointItem(land.lat, land.lon, land.alt, navigator_mission_item_s::FRAME_GLOBAL),
	};

	PositionYawSetpoint last_included{};

	for (uint8_t i = 0; i < land_approaches_s::num_approaches_max + 2; ++i) {
		const PositionYawSetpoint approach = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 25.f * (i + 1), 0.f,
						     kAlt + 10.f + i);

		if (i == land_approaches_s::num_approaches_max - 1) {
			last_included = approach;
		}

		mission_items.push_back(makeLandApproachItem(approach.lat, approach.lon, approach.alt, kApproachRadius));
	}

	VectorProvider provider(mission_items);

	// WHEN: The block is requested.
	const land_approaches_s scanned_block =
		mission_route::getVtolLandApproachesAtSafePointIndex(provider, 0, kAlt);

	// THEN: The result stops at the hard limit.
	ASSERT_TRUE(scanned_block.isAnyApproachValid());
	EXPECT_EQ(countValidApproaches(scanned_block), land_approaches_s::num_approaches_max);
	expectLoiterPointNear(scanned_block.approaches[0], makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 25.f, 0.f, kAlt + 10.f));
	expectLoiterPointNear(scanned_block.approaches[land_approaches_s::num_approaches_max - 1], last_included);
}

// WHY: A rally point can own an empty block.
// WHAT: Another rally point right after it should keep the block empty.
TEST_F(RTLTest, GetVtolLandApproachesAtSafePointHandlesEmptyBlockBeforeNextRallyPoint)
{
	// GIVEN: A rally point followed immediately by another rally point.
	const PositionYawSetpoint land_1 = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt);
	const PositionYawSetpoint land_2 = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt);
	const PositionYawSetpoint loiter = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 150.f, 0.f, kAlt + 20.f);

	VectorProvider provider({
		makeSafePointItem(land_1.lat, land_1.lon, land_1.alt, navigator_mission_item_s::FRAME_GLOBAL),
		makeSafePointItem(land_2.lat, land_2.lon, land_2.alt, navigator_mission_item_s::FRAME_GLOBAL),
		makeLandApproachItem(loiter.lat, loiter.lon, loiter.alt, kApproachRadius),
	});

	// WHEN: The first block is requested.
	const land_approaches_s scanned_block =
		mission_route::getVtolLandApproachesAtSafePointIndex(provider, 0, kAlt);

	// THEN: It stays empty.
	EXPECT_FALSE(scanned_block.isAnyApproachValid());
	EXPECT_EQ(countValidApproaches(scanned_block), 0);
}

// WHY: End-of-mission is the other empty-block case.
// WHAT: A final rally point should also return zero approaches.
TEST_F(RTLTest, GetVtolLandApproachesAtSafePointHandlesEmptyBlockAtMissionEnd)
{
	// GIVEN: A mission that ends with a rally point.
	const PositionYawSetpoint land = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt);

	VectorProvider provider({
		makeSafePointItem(land.lat, land.lon, land.alt, navigator_mission_item_s::FRAME_GLOBAL),
	});

	// WHEN: Its block is requested.
	const land_approaches_s scanned_block =
		mission_route::getVtolLandApproachesAtSafePointIndex(provider, 0, kAlt);

	// THEN: It is empty.
	EXPECT_FALSE(scanned_block.isAnyApproachValid());
	EXPECT_EQ(countValidApproaches(scanned_block), 0);
}

TEST_F(RTLTest, IndexedLandApproachQueriesRequireValidRallyAnchor)
{
	const mission_item_s approach = makeLandApproachItem(kBaseLat, kBaseLon, kAlt + 30.f, kApproachRadius);
	VectorProvider provider({
		approach,                                                       // 0: loiter with no rally before it
		makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL),  // 1: valid rally
		approach,                                                       // 2: loiter in rally 1's block
		approach,                                                       // 3: loiter in rally 1's block
		makeSafePointItem(91.0, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL),      // 4: rally with an invalid latitude
		approach,                                                       // 5
		makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_MISSION), // 6: rally with an unsupported frame
		approach,                                                       // 7
	});

	// No block for anything that is not a valid rally point, even when a loiter follows it:
	// -1 and safePointCount() are out of range, 0 and 2 are loiter items, 4 and 6 are unusable rally points.
	for (const int index : {-1, 0, 2, 4, 6, provider.safePointCount()}) {
		SCOPED_TRACE(index);
		EXPECT_FALSE(mission_route::hasVtolLandApproachesAtSafePointIndex(provider, index, kAlt));
		const land_approaches_s block = mission_route::getVtolLandApproachesAtSafePointIndex(provider, index, kAlt);
		EXPECT_FALSE(block.isAnyApproachValid());
		EXPECT_FALSE(block.land_location_lat_lon.isAllFinite());
	}

	EXPECT_TRUE(mission_route::hasVtolLandApproachesAtSafePointIndex(provider, 1, kAlt));
	EXPECT_TRUE(mission_route::getVtolLandApproachesAtSafePointIndex(provider, 1, kAlt).isAnyApproachValid());
}

TEST_F(RTLTest, IndexedLandApproachQueriesRequireReadableRallyAnchor)
{
	VectorProvider provider({
		makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL),
		makeLandApproachItem(kBaseLat, kBaseLon, kAlt + 30.f, kApproachRadius),
	}, {0});

	// A readable approach cannot be used when the rally point before it failed to load.
	EXPECT_FALSE(mission_route::hasVtolLandApproachesAtSafePointIndex(provider, 0, kAlt));
	const land_approaches_s block = mission_route::getVtolLandApproachesAtSafePointIndex(provider, 0, kAlt);
	EXPECT_FALSE(block.isAnyApproachValid());
	EXPECT_FALSE(block.land_location_lat_lon.isAllFinite());
}

/**
 * @brief Read-failure cases while scanning a safe-point approach block.
 */
class GetVtolLandApproachesAtSafePointReadFailureTest :
	public RTLTest,
	public ::testing::WithParamInterface<ReadFailureCase>
{
};

// WHY: A read failure ends the current approach block; entries loaded before it remain available.
// WHAT: Scanning should stop cleanly on a broken item.
TEST_P(GetVtolLandApproachesAtSafePointReadFailureTest, HandlesReadFailures)
{
	const ReadFailureCase &test_case = GetParam();

	// GIVEN: One rally point with two loiters.
	const PositionYawSetpoint land = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt);
	const PositionYawSetpoint loiter_1 = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 50.f, 0.f, kAlt + 20.f);
	const PositionYawSetpoint loiter_2 = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 30.f);
	const std::vector<mission_item_s> mission_items{
		makeSafePointItem(land.lat, land.lon, land.alt, navigator_mission_item_s::FRAME_GLOBAL),
		makeLandApproachItem(loiter_1.lat, loiter_1.lon, loiter_1.alt, kApproachRadius),
		makeLandApproachItem(loiter_2.lat, loiter_2.lon, loiter_2.alt, kApproachRadius),
	};

	VectorProvider provider(mission_items, {test_case.failure_index});

	// WHEN: Reading the block hits a load failure.
	const land_approaches_s scanned_block =
		mission_route::getVtolLandApproachesAtSafePointIndex(provider, 0, kAlt);

	// THEN: The scan stops without inventing extra approaches.
	EXPECT_EQ(scanned_block.isAnyApproachValid(), test_case.expected_found);
	EXPECT_EQ(countValidApproaches(scanned_block), test_case.expected_count);

	if (test_case.expected_count > 0) {
		expectLoiterPointNear(scanned_block.approaches[0], loiter_1);
	}

	EXPECT_FALSE(scanned_block.approaches[1].isValid());
}

INSTANTIATE_TEST_SUITE_P(
	RTL,
	GetVtolLandApproachesAtSafePointReadFailureTest,
	::testing::Values(
		ReadFailureCase{"FirstLoiter", 1, false, 0},
		ReadFailureCase{"SecondLoiter", 2, true, 1}),
	[](const ::testing::TestParamInfo<GetVtolLandApproachesAtSafePointReadFailureTest::ParamType> &param_info)
{
	return std::string(param_info.param.test_name);
});

class FindAssociatedSafePointTest : public ::testing::Test {};

// WHY: Association is distance-limited.
// WHAT: A rally point outside the 10 m window should be skipped.
TEST_F(FindAssociatedSafePointTest, FindAssociatedSafePointIndexRejectsFarSafePoints)
{
	// GIVEN: One rally point outside the threshold and one inside.
	const PositionYawSetpoint rtl_destination = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt);
	const PositionYawSetpoint outside_safe_point = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 10.25f, 0.f, kAlt);
	const PositionYawSetpoint inside_safe_point = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 9.75f, kAlt);

	VectorProvider provider({
		makeSafePointItem(outside_safe_point.lat, outside_safe_point.lon, outside_safe_point.alt, navigator_mission_item_s::FRAME_GLOBAL),
		makeSafePointItem(inside_safe_point.lat, inside_safe_point.lon, inside_safe_point.alt, navigator_mission_item_s::FRAME_GLOBAL),
	});

	// WHEN: The association lookup runs.
	const land_approaches_s vtol_land_approaches =
		mission_route::getVtolLandApproachesNearLocation(provider, rtl_destination, kAlt);

	// THEN: The nearby rally point is selected.
	ASSERT_TRUE(vtol_land_approaches.land_location_lat_lon.isAllFinite());
	EXPECT_NEAR(vtol_land_approaches.land_location_lat_lon(0), inside_safe_point.lat, 1e-9);
	EXPECT_NEAR(vtol_land_approaches.land_location_lat_lon(1), inside_safe_point.lon, 1e-9);
}

// WHY: The first valid nearby rally point owns the block.
// WHAT: A later match should not replace it.
TEST_F(FindAssociatedSafePointTest, FindAssociatedSafePointIndexReturnsFirstMatch)
{
	// GIVEN: Two nearby valid rally points.
	const PositionYawSetpoint rtl_destination = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt);
	const PositionYawSetpoint first_safe_point = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 4.f, 0.f, kAlt);
	const PositionYawSetpoint second_safe_point = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 5.f, kAlt);

	VectorProvider provider({
		makeSafePointItem(first_safe_point.lat, first_safe_point.lon, first_safe_point.alt, navigator_mission_item_s::FRAME_GLOBAL),
		makeSafePointItem(second_safe_point.lat, second_safe_point.lon, second_safe_point.alt, navigator_mission_item_s::FRAME_GLOBAL),
	});

	// WHEN: The association lookup runs.
	const land_approaches_s vtol_land_approaches =
		mission_route::getVtolLandApproachesNearLocation(provider, rtl_destination, kAlt);

	// THEN: The first match is returned.
	ASSERT_TRUE(vtol_land_approaches.land_location_lat_lon.isAllFinite());
	EXPECT_NEAR(vtol_land_approaches.land_location_lat_lon(0), first_safe_point.lat, 1e-9);
	EXPECT_NEAR(vtol_land_approaches.land_location_lat_lon(1), first_safe_point.lon, 1e-9);
}

// WHY: Association reads can fail too.
// WHAT: A failed load should stop the search and return no match.
TEST_F(FindAssociatedSafePointTest, FindAssociatedSafePointIndexHandlesReadFailure)
{
	// GIVEN: A matching rally point hidden behind a failed read.
	const PositionYawSetpoint rtl_destination = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt);
	const PositionYawSetpoint skipped_safe_point = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 4.f, 0.f, kAlt);
	const PositionYawSetpoint later_safe_point = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 5.f, kAlt);

	const std::vector<mission_item_s> safe_points{
		makeSafePointItem(skipped_safe_point.lat, skipped_safe_point.lon, skipped_safe_point.alt, navigator_mission_item_s::FRAME_GLOBAL),
		makeSafePointItem(later_safe_point.lat, later_safe_point.lon, later_safe_point.alt, navigator_mission_item_s::FRAME_GLOBAL),
	};
	VectorProvider provider(safe_points, {0});

	// WHEN: The association lookup hits the failed read.
	const land_approaches_s vtol_land_approaches =
		mission_route::getVtolLandApproachesNearLocation(provider, rtl_destination, kAlt);

	// THEN: The search stops and reports no match.
	EXPECT_FALSE(vtol_land_approaches.land_location_lat_lon.isAllFinite());
}

// WHY: An invalid rally point should not block the next one.
// WHAT: Association should skip bad entries and keep scanning.
TEST_F(FindAssociatedSafePointTest, FindAssociatedSafePointIndexSkipsInvalidRallyPoints)
{
	// GIVEN: One invalid nearby rally point followed by a valid nearby rally point.
	const PositionYawSetpoint rtl_destination = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt);
	const PositionYawSetpoint valid_safe_point = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 5.f, kAlt);

	VectorProvider provider({
		makeSafePointItem(91.0, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL),
		makeSafePointItem(valid_safe_point.lat, valid_safe_point.lon, valid_safe_point.alt, navigator_mission_item_s::FRAME_GLOBAL),
	});

	// WHEN: The association lookup runs.
	const land_approaches_s vtol_land_approaches =
		mission_route::getVtolLandApproachesNearLocation(provider, rtl_destination, kAlt);

	// THEN: The valid rally point is returned.
	ASSERT_TRUE(vtol_land_approaches.land_location_lat_lon.isAllFinite());
	EXPECT_NEAR(vtol_land_approaches.land_location_lat_lon(0), valid_safe_point.lat, 1e-9);
	EXPECT_NEAR(vtol_land_approaches.land_location_lat_lon(1), valid_safe_point.lon, 1e-9);
}

class ExtractValidSafePointPositionTest :
	public RTLTest,
	public ::testing::WithParamInterface<ExtractValidSafePointPositionCase>
{
};

// WHY: Safe-point parsing should fail fast on bad input.
// WHAT: Valid frames pass; bad commands, frames and coordinates do not.
TEST_P(ExtractValidSafePointPositionTest, ExtractValidSafePointPositionValidatesInput)
{
	const ExtractValidSafePointPositionCase &test_case = GetParam();
	mission_route::Position extracted_position{};

	// GIVEN: One safe-point item.
	// WHEN: The parser runs.
	const bool is_valid = _rtl.extractValidSafePointPositionForTest(test_case.item, test_case.home_altitude_amsl,
			      extracted_position);

	// THEN: Only valid items are accepted.
	EXPECT_EQ(is_valid, test_case.expected_valid);

	if (test_case.expected_valid) {
		EXPECT_NEAR(extracted_position.lat, test_case.expected_lat, 1e-9);
		EXPECT_NEAR(extracted_position.lon, test_case.expected_lon, 1e-9);
		EXPECT_NEAR(extracted_position.alt, test_case.expected_alt, 0.01f);
	}
}

INSTANTIATE_TEST_SUITE_P(
	RTL,
	ExtractValidSafePointPositionTest,
	::testing::Values(
ExtractValidSafePointPositionCase{
	"GlobalAbsoluteRallyPoint",
	makeSafePointItem(kBaseLat, kBaseLon, 510.f, navigator_mission_item_s::FRAME_GLOBAL),
	kAlt,
	true,
	kBaseLat,
	kBaseLon,
	510.f,
},
ExtractValidSafePointPositionCase{
	"GlobalIntRallyPoint",
	makeSafePointItem(kBaseLat, kBaseLon, 510.f, navigator_mission_item_s::FRAME_GLOBAL_INT),
	kAlt,
	true,
	kBaseLat,
	kBaseLon,
	510.f,
},
ExtractValidSafePointPositionCase{
	"GlobalRelativeRallyPoint",
	makeSafePointItem(kBaseLat, kBaseLon, 25.f, navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT),
	kAlt,
	true,
	kBaseLat,
	kBaseLon,
	kAlt + 25.f,
},
ExtractValidSafePointPositionCase{
	"GlobalRelativeIntRallyPoint",
	makeSafePointItem(kBaseLat, kBaseLon, 25.f, navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT_INT),
	kAlt,
	true,
	kBaseLat,
	kBaseLon,
	kAlt + 25.f,
},
ExtractValidSafePointPositionCase{
	"RelativeRallyPointWithoutHomeAltitude",
	makeSafePointItem(kBaseLat, kBaseLon, 25.f, navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT),
	NAN,
	false,
	kNanDouble,
	kNanDouble,
	NAN,
},
ExtractValidSafePointPositionCase{
	"UnsupportedFrame",
	makeSafePointItem(kBaseLat, kBaseLon, 510.f, navigator_mission_item_s::FRAME_MISSION),
	kAlt,
	false,
	kNanDouble,
	kNanDouble,
	NAN,
},
ExtractValidSafePointPositionCase{
	"NonRallyCommand",
	makeSafePointItem(kBaseLat, kBaseLon, 510.f, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_WAYPOINT),
	kAlt,
	false,
	kNanDouble,
	kNanDouble,
	NAN,
},
ExtractValidSafePointPositionCase{
	"NanLatitude",
	makeSafePointItem(kNanDouble, kBaseLon, 510.f, navigator_mission_item_s::FRAME_GLOBAL),
	kAlt,
	false,
	kNanDouble,
	kNanDouble,
	NAN,
},
ExtractValidSafePointPositionCase{
	"NullIsland",
	makeSafePointItem(0.0, 0.0, 510.f, navigator_mission_item_s::FRAME_GLOBAL),
	kAlt,
	false,
	kNanDouble,
	kNanDouble,
	NAN,
},
ExtractValidSafePointPositionCase{
	"LatitudeOutOfRange",
	makeSafePointItem(91.0, kBaseLon, 510.f, navigator_mission_item_s::FRAME_GLOBAL),
	kAlt,
	false,
	kNanDouble,
	kNanDouble,
	NAN,
},
ExtractValidSafePointPositionCase{
	"LongitudeOutOfRange",
	makeSafePointItem(kBaseLat, 181.0, 510.f, navigator_mission_item_s::FRAME_GLOBAL),
	kAlt,
	false,
	kNanDouble,
	kNanDouble,
	NAN,
}),
[](const ::testing::TestParamInfo<ExtractValidSafePointPositionTest::ParamType> &param_info)
{
	return std::string(param_info.param.test_name);
});

// WHY: Approach altitude can be absolute or relative.
// WHAT: Relative altitude should add home altitude; absolute altitude should not.
TEST_F(RTLTest, MakeVtolLandApproachPointConvertsRelativeAndAbsoluteAltitude)
{
	// GIVEN: Absolute and relative loiter items in both MAVLink frame variants.
	const PositionYawSetpoint absolute_position = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 40.f, 0.f, 530.f);
	const PositionYawSetpoint relative_position = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 40.f, NAN);

	const mission_item_s absolute_item = makeLandApproachItem(absolute_position.lat, absolute_position.lon,
					     absolute_position.alt, kApproachRadius);
	const mission_item_s absolute_int_item = makeLandApproachItem(absolute_position.lat, absolute_position.lon,
			absolute_position.alt, kApproachRadius, navigator_mission_item_s::FRAME_GLOBAL_INT);
	const mission_item_s relative_item = makeLandApproachItem(relative_position.lat, relative_position.lon, 25.f,
					     kApproachRadius, navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT);
	const mission_item_s relative_int_item = makeLandApproachItem(relative_position.lat, relative_position.lon, 25.f,
			kApproachRadius, navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT_INT);

	VectorProvider provider({
		makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL),
		absolute_item,
		absolute_int_item,
		relative_item,
		relative_int_item,
	});

	// WHEN: The mission items are converted while reading the approach block.
	const land_approaches_s vtol_land_approaches =
		mission_route::getVtolLandApproachesAtSafePointIndex(provider, 0, kAlt);
	const loiter_point_s absolute_point = vtol_land_approaches.approaches[0];
	const loiter_point_s absolute_int_point = vtol_land_approaches.approaches[1];
	const loiter_point_s relative_point = vtol_land_approaches.approaches[2];
	const loiter_point_s relative_int_point = vtol_land_approaches.approaches[3];

	// THEN: The AMSL altitude is resolved correctly.
	ASSERT_TRUE(absolute_point.isValid());
	ASSERT_TRUE(absolute_int_point.isValid());
	ASSERT_TRUE(relative_point.isValid());
	ASSERT_TRUE(relative_int_point.isValid());
	EXPECT_NEAR(absolute_point.height_m, 530.f, 0.01f);
	EXPECT_NEAR(absolute_int_point.height_m, 530.f, 0.01f);
	EXPECT_NEAR(relative_point.height_m, kAlt + 25.f, 0.01f);
	EXPECT_NEAR(relative_int_point.height_m, kAlt + 25.f, 0.01f);
	EXPECT_NEAR(absolute_point.loiter_radius_m, kApproachRadius, 0.01f);
	EXPECT_NEAR(absolute_int_point.loiter_radius_m, kApproachRadius, 0.01f);
	EXPECT_NEAR(relative_point.loiter_radius_m, kApproachRadius, 0.01f);
	EXPECT_NEAR(relative_int_point.loiter_radius_m, kApproachRadius, 0.01f);
}

TEST_F(RTLTest, MakeVtolLandApproachPointRejectsInvalidInput)
{
	const mission_item_s invalid_latitude = makeLandApproachItem(91.0, kBaseLon, kAlt, kApproachRadius);
	const mission_item_s invalid_longitude = makeLandApproachItem(kBaseLat, 181.0, kAlt, kApproachRadius);
	const mission_item_s invalid_altitude = makeLandApproachItem(kBaseLat, kBaseLon, NAN, kApproachRadius);
	const mission_item_s invalid_radius = makeLandApproachItem(kBaseLat, kBaseLon, kAlt, NAN);

	EXPECT_FALSE(mission_route::makeVtolLandApproachPoint(invalid_latitude, kAlt).isValid());
	EXPECT_FALSE(mission_route::makeVtolLandApproachPoint(invalid_longitude, kAlt).isValid());
	EXPECT_FALSE(mission_route::makeVtolLandApproachPoint(invalid_altitude, kAlt).isValid());
	EXPECT_FALSE(mission_route::makeVtolLandApproachPoint(invalid_radius, kAlt).isValid());
}

// WHY: activation skips the inactive update, so a cached mission can miss a newly published land start.
// WHAT: direct mission landing uses the land start published since its last inactive cycle.
TEST_F(RTLTest, DirectMissionLandUsesMissionPublishedBeforeActivation)
{
	mission_s stale{};
	stale.timestamp = hrt_absolute_time();
	stale.mission_id = 7;
	stale.current_seq = 0;
	stale.land_start_index = -1;
	stale.land_index = -1;
	stale.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_1;

	mission_item_s land_start{};
	land_start.nav_cmd = NAV_CMD_DO_LAND_START;
	land_start.autocontinue = true;

	mission_item_s approach = makeLandApproachItem(kBaseLat, kBaseLon, kAlt, kApproachRadius);
	approach.autocontinue = true;

	mission_item_s land = makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_VTOL_LAND);
	land.autocontinue = true;

	publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);
	publishLandDetected(false);

	RtlDirectMissionLandTestPeer direct_mission_land{&_navigator, stale};
	direct_mission_land.loadTestMission({land_start, approach, land});
	direct_mission_land.setRtlAlt(kAlt);

	// GIVEN: a newer mission with a land start is published after the mode last ran inactive
	mission_s fresh = stale;
	fresh.timestamp = hrt_absolute_time();
	fresh.mission_id = 8;
	fresh.land_start_index = 0;
	fresh.land_index = 2;
	fresh.count = 3;
	publishMission(fresh);
	setMissionResultValid(fresh);

	// WHEN: the mode is activated on the next cycle
	direct_mission_land.activateForTest();

	// THEN: it flies the published mission from its land start, not the stale copy
	EXPECT_EQ(direct_mission_land.mission().mission_id, fresh.mission_id);
	EXPECT_EQ(direct_mission_land.mission().land_start_index, 0);
	EXPECT_EQ(direct_mission_land.activeNavCommand(), NAV_CMD_DO_LAND_START);
}

// Two waypoints at the given offsets north of the base position
static std::vector<mission_item_s> makeTwoWaypointMission(float first_north_m, float second_north_m)
{
	const PositionYawSetpoint first_position = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, first_north_m, 0.f,
			kAlt);
	const PositionYawSetpoint second_position = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, second_north_m, 0.f,
			kAlt);
	mission_item_s first = makeSafePointItem(first_position.lat, first_position.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL,
			       NAV_CMD_WAYPOINT);
	first.autocontinue = true;
	mission_item_s second = makeSafePointItem(second_position.lat, second_position.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL,
				NAV_CMD_WAYPOINT);
	second.autocontinue = true;
	return {first, second};
}

static mission_s makeMissionHeader(uint32_t mission_id, int32_t current_seq, uint16_t count)
{
	mission_s mission{};
	mission.timestamp = hrt_absolute_time();
	mission.mission_id = mission_id;
	mission.current_seq = current_seq;
	mission.count = count;
	mission.land_start_index = -1;
	mission.land_index = -1;
	mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_1;
	return mission;
}

// WHY: both fast RTL modes can hold a stale mission when activation begins.
// WHAT: both fly the mission published since the last inactive cycle. They share a fixture because
// dataman client IDs are not reused and this binary is close to the limit.
TEST_F(RTLTest, MissionFastUsesMissionPublishedBeforeActivation)
{
	publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);
	publishLandDetected(false);

	auto fliesThePublishedMission = [&](auto & mission_fast) {
		// the copy the mode holds: two waypoints north of the vehicle
		mission_fast.loadTestMission(makeTwoWaypointMission(200.f, 400.f));

		// GIVEN: a newer mission with different waypoints is published after the mode last ran inactive
		const std::vector<mission_item_s> fresh_items = makeTwoWaypointMission(1000.f, 1200.f);
		mission_fast.loadTestMission(fresh_items);
		const mission_s fresh = makeMissionHeader(8, 0, 2);
		publishMission(fresh);
		setMissionResultValid(fresh);

		// WHEN: the mode is activated on the next cycle
		mission_fast.activateForTest();

		// THEN: it flies the closest item of the published mission
		EXPECT_EQ(mission_fast.mission().mission_id, 8u);
		EXPECT_EQ(mission_fast.activeNavCommand(), NAV_CMD_WAYPOINT);
		EXPECT_DOUBLE_EQ(mission_fast.activeItem().lat, fresh_items[0].lat);
		EXPECT_DOUBLE_EQ(mission_fast.activeItem().lon, fresh_items[0].lon);
	};

	RtlMissionFastTestPeer mission_fast{&_navigator, makeMissionHeader(7, 0, 2)};
	fliesThePublishedMission(mission_fast);

	RtlMissionFastReverseTestPeer mission_fast_reverse{&_navigator, makeMissionHeader(7, 0, 2)};
	fliesThePublishedMission(mission_fast_reverse);
}

// WHY: the recorded target is valid only for its original mission, even if that mission's cursor changes.
// WHAT: both RTL directions keep it for the same mission and select the closest waypoint after replacement.
// The cases share a fixture because dataman client IDs are not reused.
TEST_F(RTLTest, MissionFastModesKeepThePriorIndexOnlyForTheSameMission)
{
	publishLandDetected(false);
	setMissionResultValid(makeMissionHeader(7, 1, 2));

	{
		SCOPED_TRACE("same mission");
		publishGlobalPosition(kBaseLat, kBaseLon, kAlt);

		RtlMissionFastTestPeer mission_fast{&_navigator, makeMissionHeader(7, 1, 2)};
		const std::vector<mission_item_s> items = makeTwoWaypointMission(200.f, 400.f);
		mission_fast.loadTestMission(items);

		// GIVEN: the vehicle was flying towards item 1 when RTL was triggered, then the cursor moved
		flyMissionThenTriggerReturn(mission_fast, makeMissionHeader(7, 1, 2));
		publishMission(makeMissionHeader(7, 0, 2));

		mission_fast.activateForTest();

		// THEN: forward RTL keeps target 1, not the closest item 0
		EXPECT_TRUE(mission_fast.activeItemValid());
		EXPECT_DOUBLE_EQ(mission_fast.activeItem().lat, items[1].lat);
		EXPECT_DOUBLE_EQ(mission_fast.activeItem().lon, items[1].lon);

		// GIVEN: reverse RTL starts between the waypoints, closer to item 1
		const PositionYawSetpoint vehicle = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 350.f, 0.f, kAlt);
		publishGlobalPosition(vehicle.lat, vehicle.lon, kAlt);
		RtlMissionFastReverseTestPeer mission_fast_reverse{&_navigator, makeMissionHeader(7, 1, 2)};
		mission_fast_reverse.loadTestMission(items);
		flyMissionThenTriggerReturn(mission_fast_reverse, makeMissionHeader(7, 1, 2));
		publishMission(makeMissionHeader(7, 0, 2));

		mission_fast_reverse.activateForTest();

		// THEN: reverse RTL goes back to item 0, before the recorded target 1
		EXPECT_TRUE(mission_fast_reverse.activeItemValid());
		EXPECT_EQ(mission_fast_reverse.mission().current_seq, 0);
		EXPECT_DOUBLE_EQ(mission_fast_reverse.activeItem().lat, items[0].lat);
		EXPECT_DOUBLE_EQ(mission_fast_reverse.activeItem().lon, items[0].lon);
	}

	{
		SCOPED_TRACE("replacement mission");
		publishGlobalPosition(kBaseLat, kBaseLon, kAlt);

		const std::vector<mission_item_s> fresh_items = makeTwoWaypointMission(1000.f, 1200.f);
		auto dropsThePriorIndex = [&](auto & mode, const mission_s & prior_mission) {
			setMissionResultValid(prior_mission);
			flyMissionThenTriggerReturn(mode, prior_mission);

			// GIVEN: a two-item mission replaced the recorded mission before RTL activated
			mode.loadTestMission(fresh_items);
			const mission_s fresh = makeMissionHeader(8, 0, 2);
			publishMission(fresh);
			setMissionResultValid(fresh);

			mode.activateForTest();

			// THEN: choose the closest item 0; reusing the saved index would select item 1
			EXPECT_TRUE(mode.activeItemValid());
			EXPECT_EQ(mode.mission().current_seq, 0);
			EXPECT_DOUBLE_EQ(mode.activeItem().lat, fresh_items[0].lat);
			EXPECT_DOUBLE_EQ(mode.activeItem().lon, fresh_items[0].lon);
		};

		RtlMissionFastTestPeer mission_fast{&_navigator, makeMissionHeader(7, 1, 3)};
		dropsThePriorIndex(mission_fast, makeMissionHeader(7, 1, 3));

		RtlMissionFastReverseTestPeer mission_fast_reverse{&_navigator, makeMissionHeader(7, 2, 3)};
		dropsThePriorIndex(mission_fast_reverse, makeMissionHeader(7, 2, 3));
	}
}

// WHY: A fixed-wing landing takes the land setpoint altitude as the ground, and the reverse Return builds its land
// point from the first mission item, whose hold time shares its storage with the landing abort altitude.
// WHAT: A fixed-wing lands against the home altitude, and an aborted landing holds MIS_LND_ABRT_ALT above home.
TEST_F(RTLTest, MissionFastReverseLandsFixedWingAtTheHomeAltitude)
{
	auto setPosition = [&](double lat, double lon, float alt) {
		publishGlobalPosition(lat, lon, alt);
		_navigator.get_global_position()->lat = lat;
		_navigator.get_global_position()->lon = lon;
		_navigator.get_global_position()->alt = alt;
	};

	// GIVEN: a pure fixed-wing at the end of a mission flown 100 m above home, with a hold time at the first waypoint
	std::vector<mission_item_s> items = makeTwoWaypointMission(500.f, 1000.f);
	items[0].altitude = kAlt + 100.f;
	items[0].time_inside = 5.f;
	items[1].altitude = kAlt + 100.f;
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_FIXED_WING, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
	_navigator.get_vstatus()->vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	publishLandDetected(false);
	setPosition(items[1].lat, items[1].lon, items[1].altitude);
	const mission_s mission = makeMissionHeader(9, 1, 2);
	setMissionResultValid(mission);
	publishMission(mission);
	RtlMissionFastReverseTestPeer mission_fast_reverse{&_navigator, mission};
	mission_fast_reverse.loadTestMission(items);

	// WHEN: it flies the mission back, reaching each setpoint
	mission_fast_reverse.activateForTest();
	const position_setpoint_s &current = _navigator.get_position_setpoint_triplet()->current;

	for (int cycle = 0; (cycle < 20) && (current.type != position_setpoint_s::SETPOINT_TYPE_LAND); ++cycle) {
		setPosition(current.lat, current.lon, current.alt);
		mission_fast_reverse.on_active();
	}

	// THEN: it lands against the home altitude
	ASSERT_EQ(current.type, position_setpoint_s::SETPOINT_TYPE_LAND);
	EXPECT_FLOAT_EQ(current.alt, kAlt);

	// WHEN: the fixed-wing position controller aborts the landing 3 m above home
	setPosition(kBaseLat, kBaseLon, kAlt + 3.f);
	position_controller_landing_status_s landing_status{};
	landing_status.timestamp = hrt_absolute_time();
	landing_status.abort_status = position_controller_landing_status_s::ABORTED_BY_OPERATOR;
	orb_advert_t landing_status_pub = orb_advertise(ORB_ID(position_controller_landing_status), &landing_status);
	mission_fast_reverse.on_active();

	// the cases that run later in this binary must not see the abort
	landing_status.abort_status = position_controller_landing_status_s::NOT_ABORTED;
	orb_publish(ORB_ID(position_controller_landing_status), landing_status_pub, &landing_status);
	orb_unadvertise(landing_status_pub);

	// THEN: it holds MIS_LND_ABRT_ALT above home
	EXPECT_EQ(mission_fast_reverse.activeNavCommand(), NAV_CMD_LOITER_UNLIMITED);
	EXPECT_FLOAT_EQ(current.alt, kAlt + _navigator.get_landing_abort_min_alt());
}

// WHY: Return's mission modes do not fly when they activate on the ground, but each later mission check reloads
// their items: the first check of a mode created at activation, or one after a geofence upload.
// WHAT: Return selected on the ground keeps the vehicle there through both reloads.
TEST_F(RTLTest, ReturnOnTheGroundDoesNotTakeOff)
{
	int32_t rtl_type = 2; // RTL_TYPE_MISSION_FAST
	param_set(param_find("RTL_TYPE"), &rtl_type);
	_rtl.updateParamsForTest();

	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);
	publishLandDetected(true);

	// the mission check runs once Home, a position and the mission's geofence are there
	home_position_s *home = _navigator.get_home_position();
	home->lat = kBaseLat;
	home->lon = kBaseLon;
	home->alt = kAlt;
	home->valid_hpos = true;
	home->valid_alt = true;
	_navigator.get_global_position()->timestamp = hrt_absolute_time();

	auto loadEmptyFence = [&](uint32_t fence_id) {
		mission_stats_entry_s stats{};
		stats.opaque_id = fence_id;
		stats.dataman_id = DM_KEY_FENCE_POINTS_0;

		if (!_dataman_client.writeSync(DM_KEY_FENCE_POINTS_STATE, 0, reinterpret_cast<uint8_t *>(&stats), sizeof(stats))) {
			return false;
		}

		Geofence &fence = _navigator.get_geofence();
		fence.updateFence();
		const hrt_abstime start = hrt_absolute_time();

		while (fence.isFenceUpdatePending() && (hrt_elapsed_time(&start) < 1_s)) {
			fence.run();
			px4_usleep(1000);
		}

		return fence.isReadyForPathChecks();
	};

	// a waypoint 30 m above the ground, then a landing
	const PositionYawSetpoint waypoint_position = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt);
	const PositionYawSetpoint land_position = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt);
	mission_item_s waypoint = makeSafePointItem(waypoint_position.lat, waypoint_position.lon, kAlt + 30.f,
				  navigator_mission_item_s::FRAME_GLOBAL,
				  NAV_CMD_WAYPOINT);
	waypoint.autocontinue = true;
	mission_item_s land_start{};
	land_start.nav_cmd = NAV_CMD_DO_LAND_START;
	land_start.autocontinue = true;
	mission_item_s land = makeSafePointItem(land_position.lat, land_position.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_LAND);
	land.autocontinue = true;
	writeMissionToDataman(DM_KEY_WAYPOINTS_OFFBOARD_0, {waypoint, land_start, land});

	mission_s mission = makeMissionHeader(9, 0, 3);
	mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_0;
	mission.land_start_index = 1;
	mission.land_index = 2;
	ASSERT_TRUE(loadEmptyFence(mission.geofence_id));
	publishMission(mission);
	setMissionResultValid(mission);

	const position_setpoint_s &current = _navigator.get_position_setpoint_triplet()->current;

	// WHEN: Return is selected on the ground, so it creates its mission mode as it activates
	for (int cycle = 0; cycle < 3; ++cycle) {
		_rtl.run(true);
	}

	// THEN: the vehicle stays on the ground
	EXPECT_EQ(_rtl.rtlTypeForTest(), RTL::RtlType::RTL_MISSION_FAST);
	EXPECT_TRUE(!current.valid || (current.type == position_setpoint_s::SETPOINT_TYPE_IDLE));

	// WHEN: a geofence is uploaded, and Mission checks the mission against it
	mission.geofence_id = 1;
	ASSERT_TRUE(loadEmptyFence(mission.geofence_id));
	publishMission(mission);
	setMissionResultValid(mission);

	for (int cycle = 0; cycle < 3; ++cycle) {
		_rtl.run(true);
	}

	// THEN: the vehicle still stays on the ground
	EXPECT_TRUE(!current.valid || (current.type == position_setpoint_s::SETPOINT_TYPE_IDLE));

	// the dataman is shared by every case in this binary, so leave the slots as they were found
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_WAYPOINTS_OFFBOARD_0));
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_FENCE_POINTS_STATE));
}

// WHY: the controller must refresh an existing mode's mission before destination selection and activation.
// WHAT: a mission replaced after the last inactive cycle supplies the waypoint flown on RTL activation.
TEST_F(RTLTest, ReturnActivationFliesTheMissionPublishedSinceTheLastInactiveCycle)
{
	int32_t rtl_type = 2; // RTL_TYPE_MISSION_FAST, follows the mission to its landing, so it needs a land start
	param_set(param_find("RTL_TYPE"), &rtl_type);
	RTLTestPeer &rtl = _rtl;
	rtl.updateParamsForTest();

	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);
	publishLandDetected(false);

	mission_item_s land_start{};
	land_start.nav_cmd = NAV_CMD_DO_LAND_START;
	land_start.autocontinue = true;

	auto make_mission = [&](uint32_t mission_id, dm_item_t slot, float waypoint_north_m, float land_north_m) {
		const PositionYawSetpoint waypoint_position = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon,
				waypoint_north_m, 0.f, kAlt);
		const PositionYawSetpoint land_position = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, land_north_m, 0.f,
				kAlt);
		mission_item_s waypoint = makeSafePointItem(waypoint_position.lat, waypoint_position.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL,
					  NAV_CMD_WAYPOINT);
		waypoint.autocontinue = true;
		mission_item_s land = makeSafePointItem(land_position.lat, land_position.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_LAND);
		land.autocontinue = true;
		writeMissionToDataman(slot, {waypoint, land_start, land});

		mission_s mission = makeMissionHeader(mission_id, 0, 3);
		mission.mission_dataman_id = slot;
		mission.land_start_index = 1;
		mission.land_index = 2;
		return mission;
	};

	// the controller ran inactive with mission 7, a waypoint 4 km north of the vehicle, and prepared
	// the mission fast mode from it
	const mission_s stale = make_mission(7, DM_KEY_WAYPOINTS_OFFBOARD_1, 4000.f, 5000.f);
	publishMission(stale);
	setMissionResultValid(stale);
	rtl.on_inactive();
	rtl.decideRtlTypeForTest();
	ASSERT_EQ(rtl.rtlTypeForTest(), RTL::RtlType::RTL_MISSION_FAST);

	// GIVEN: mission 8 replaced it before the return activated, with a waypoint 1 km north
	const mission_s fresh = make_mission(8, DM_KEY_WAYPOINTS_OFFBOARD_0, 1000.f, 6000.f);
	publishMission(fresh);
	setMissionResultValid(fresh);

	// WHEN: the return activates
	rtl.on_activation();

	// THEN: it flies to mission 8's waypoint, neither mission 7's nor a loiter where it is
	const PositionYawSetpoint fresh_waypoint = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt);
	const position_setpoint_s &current = _navigator.get_position_setpoint_triplet()->current;
	EXPECT_TRUE(current.valid);
	EXPECT_EQ(current.type, position_setpoint_s::SETPOINT_TYPE_POSITION);
	EXPECT_NEAR(current.lat, fresh_waypoint.lat, 1e-7);
	EXPECT_NEAR(current.lon, fresh_waypoint.lon, 1e-7);

	// the dataman is shared by every case in this binary, so leave the mission slots as they were found
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_WAYPOINTS_OFFBOARD_0));
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_WAYPOINTS_OFFBOARD_1));
}

// WHY: Navigator activates the next mode, e.g. a precision landing, in the cycle that leaves Return.
// WHAT: Return stops its executors in that cycle, so none stops the new mode a cycle later.
TEST_F(RTLTest, ReturnExitStopsItsExecutorsBeforeTheNextMode)
{
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt + 100.f));
	publishLandDetected(false);
	primeNavigatorState();
	_rtl.activateReturnTypeForTest(0);
	ASSERT_TRUE(_rtl.directActiveForTest());

	// GIVEN: Return is left for precision landing, and Navigator runs Return's exit cycle first
	PrecLand &precland = *_navigator.get_precland();
	_rtl.run(false);
	EXPECT_FALSE(_rtl.directActiveForTest());
	precland.run(true);
	ASSERT_TRUE(precland.is_activated());

	// WHEN: Return runs its next inactive cycle
	_rtl.run(false);

	// THEN: the precision landing keeps running
	EXPECT_TRUE(precland.is_activated());
}

// WHY: leaving Return and selecting it again in the next cycle skips Return's inactive cycle in between.
// WHAT: the new activation flies to its own destination, not to the one of the previous activation.
TEST_F(RTLTest, QuickReturnReentryFliesToTheNewDestination)
{
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt + 100.f));
	publishLandDetected(false);
	primeNavigatorState();
	_rtl.activateReturnTypeForTest(0);
	const position_setpoint_s &current = _navigator.get_position_setpoint_triplet()->current;
	ASSERT_TRUE(current.valid);
	ASSERT_NEAR(current.lat, kBaseLat, 1e-7);
	ASSERT_NEAR(current.lon, kBaseLon, 1e-7);

	// GIVEN: Return is left for one cycle, in which Home moves
	_rtl.run(false);
	const PositionYawSetpoint new_home = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 300.f, kAlt);
	publishHomePosition(new_home);
	primeNavigatorState();

	// WHEN: Return is selected again
	_rtl.run(true);

	// THEN: it returns to the new Home
	EXPECT_TRUE(current.valid);
	EXPECT_NEAR(current.lat, new_home.lat, 1e-7);
	EXPECT_NEAR(current.lon, new_home.lon, 1e-7);
}

// WHY: a mission-fast Return continues from the item Mission was flying to, which its executor records while inactive.
// WHAT: Return selected again right after it was left starts at the item closest to the vehicle, not from that record.
TEST_F(RTLTest, QuickReturnReentryFollowsTheMissionFromTheClosestItem)
{
	// five waypoints 100 m apart to the north, then the mission landing
	std::vector<mission_item_s> items;

	for (int i = 0; i < 5; ++i) {
		const PositionYawSetpoint waypoint = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f * (i + 1), 0.f, kAlt);
		items.push_back(makeSafePointItem(waypoint.lat, waypoint.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_WAYPOINT));
		items.back().autocontinue = true;
	}

	mission_item_s land_start{};
	land_start.nav_cmd = NAV_CMD_DO_LAND_START;
	land_start.autocontinue = true;
	items.push_back(land_start);
	const PositionYawSetpoint land = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 600.f, 0.f, kAlt);
	items.push_back(makeSafePointItem(land.lat, land.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_LAND));
	writeMissionToDataman(DM_KEY_WAYPOINTS_OFFBOARD_0, items);

	const struct {
		int32_t rtl_type;
		RTL::RtlType executor;
		int32_t mission_seq; // the item Mission flies to when Return starts
		float mission_north;
		int32_t return_seq; // the item Return flies to when it is left
		float return_north;
		size_t closest_item;
	} cases[] {
		{2, RTL::RtlType::RTL_MISSION_FAST, 1, 150.f, 3, 330.f, 2},
		{4, RTL::RtlType::RTL_MISSION_FAST_REVERSE, 2, 250.f, 0, 120.f, 0},
	};

	const position_setpoint_s &current = _navigator.get_position_setpoint_triplet()->current;

	for (const auto &c : cases) {
		SCOPED_TRACE(::testing::Message() << "RTL_TYPE=" << c.rtl_type);
		int32_t rtl_type = c.rtl_type;
		ASSERT_EQ(param_set(param_find("RTL_TYPE"), &rtl_type), PX4_OK);
		_rtl.updateParamsForTest();

		mission_s mission = makeMissionHeader(21, c.mission_seq, static_cast<uint16_t>(items.size()));
		mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_0;
		mission.land_start_index = 5;
		mission.land_index = 6;
		publishMission(mission);
		setMissionResultValid(mission);

		// GIVEN: Return started from Mission, and its executor went on to a later item
		publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION);
		publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, c.mission_north, 0.f, kAlt));
		publishLandDetected(false);
		primeNavigatorState();
		_rtl.evaluateReturnTypeForTest(c.rtl_type);
		ASSERT_EQ(_rtl.rtlTypeForTest(), c.executor);
		_rtl.run(false);

		publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
		primeNavigatorState();
		_rtl.run(true);
		mission.current_seq = c.return_seq;
		mission.timestamp = hrt_absolute_time();
		publishMission(mission);
		publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, c.return_north, 0.f, kAlt));
		primeNavigatorState();
		_rtl.run(true);
		ASSERT_NEAR(current.lat, items[c.return_seq].lat, 1e-7);

		// WHEN: Return is left for one cycle and selected again
		_rtl.run(false);
		_rtl.run(true);

		// THEN: it flies to the item closest to the vehicle
		EXPECT_EQ(_rtl.rtlTypeForTest(), c.executor);
		EXPECT_NEAR(current.lat, items[c.closest_item].lat, 1e-7);
		_rtl.run(false);
	}

	// the dataman is shared by every case in this binary, so leave the mission slot as it was found
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_WAYPOINTS_OFFBOARD_0));
}

// Mission Return of a VTOL in hover, which flies the mission path without the route cache.
class MissionReturnTest : public RTLTest
{
protected:
	// Home, waypoints 0 to 3 at 100, 200, 300 and 400 m north of it, then the landing (item 5) at 500 m
	static constexpr float kPathAlt = kAlt + 50.f;

	void SetUp() override
	{
		RTLTest::SetUp();

		for (int i = 0; i < 4; ++i) {
			const PositionYawSetpoint waypoint = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f * (i + 1), 0.f, kPathAlt);
			_items.push_back(makeSafePointItem(waypoint.lat, waypoint.lon, kPathAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_WAYPOINT));
		}

		mission_item_s land_start{};
		land_start.nav_cmd = NAV_CMD_DO_LAND_START;
		_items.push_back(land_start);
		const PositionYawSetpoint land = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 500.f, 0.f, kAlt);
		_items.push_back(makeSafePointItem(land.lat, land.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_LAND));

		for (mission_item_s &item : _items) {
			item.autocontinue = true;
		}

		writeMissionToDataman(DM_KEY_WAYPOINTS_OFFBOARD_0, _items);
		publishLandDetected(false);
	}

	// A delivery: the mission lands at item 2, 300 m north of Home, then flies on
	void landOnTheWay()
	{
		_items[2].nav_cmd = NAV_CMD_LAND;
		_items[2].altitude = kAlt;
		_items[2].yaw = NAN;
		writeMissionToDataman(DM_KEY_WAYPOINTS_OFFBOARD_0, _items);
		_land_start_index = _land_index = 2;
	}

	void TearDown() override
	{
		// the dataman is shared by every case in this binary
		EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_WAYPOINTS_OFFBOARD_0));
		RTLTest::TearDown();
	}

	void setParam(const char *name, int32_t value)
	{
		ASSERT_EQ(param_set(param_find(name), &value), PX4_OK);
		_navigator.updateParams();
		_rtl.updateParamsForTest();
	}

	void setNavState(uint8_t nav_state, uint8_t nav_state_user_intention, bool failsafe = false)
	{
		publishVehicleStatus(true, _vehicle_type, nav_state);
		primeNavigatorState();
		_navigator.get_vstatus()->nav_state_user_intention = nav_state_user_intention;
		_navigator.get_vstatus()->failsafe = failsafe;
	}

	// The last cycle before Mission Return, with the mission at this item
	void runBefore(float north_m, int32_t current_seq, uint8_t nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION,
		       float alt = kPathAlt, uint32_t mission_id = 41)
	{
		mission_s mission = makeMissionHeader(mission_id, current_seq, 6);
		mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_0;
		mission.land_start_index = _land_start_index;
		mission.land_index = _land_index;
		publishMission(mission);
		setMissionResultValid(mission);
		publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, north_m, 0.f, alt));
		setNavState(nav_state, nav_state);
		_rtl.run(false);
	}

	void runMissionReturn(bool failsafe = false)
	{
		setNavState(vehicle_status_s::NAVIGATION_STATE_AUTO_RTL, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION_RETURN, failsafe);
		_rtl.run(true);
	}

	void expectFliesTo(float north_m, float alt)
	{
		const PositionYawSetpoint expected = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, north_m, 0.f, alt);
		const position_setpoint_s &current = _navigator.get_position_setpoint_triplet()->current;
		EXPECT_TRUE(current.valid);
		EXPECT_NEAR(current.lat, expected.lat, 1e-7);
		EXPECT_NEAR(current.lon, expected.lon, 1e-7);
		EXPECT_NEAR(current.alt, expected.alt, 0.1f);
	}

	std::vector<mission_item_s> _items;
	int32_t _land_start_index{4};
	int32_t _land_index{5};
	uint8_t _vehicle_type{vehicle_status_s::VEHICLE_TYPE_ROTARY_WING};
};

// WHY: Mission Return flies along the mission with every RTL_TYPE. MIS_RTN_GOAL sets where it ends, and says so to the
// operator. The checks that read rtl_status need the Return that RTL_TYPE sets.
// WHAT: goal 0 flies back to Home, also when the landing is closer. Goal 1 takes the closer end. rtl_status stays.
TEST_F(MissionReturnTest, FollowsTheMissionToItsGoalWithEveryReturnType)
{
	const struct {
		int32_t goal;
		int32_t current_seq;
		bool to_landing;
	} cases[] {{0, 1, false}, {0, 3, false}, {1, 1, false}, {1, 3, true}};

	for (const int32_t rtl_type : {0, 2, 4, 5, 7}) {
		for (const auto &c : cases) {
			SCOPED_TRACE(::testing::Message() << "RTL_TYPE " << rtl_type << ", MIS_RTN_GOAL " << c.goal << ", item " << c.current_seq);
			setParam("RTL_TYPE", rtl_type);
			setParam("MIS_RTN_GOAL", c.goal);
			runBefore(100.f * c.current_seq + 50.f, c.current_seq);
			uORB::SubscriptionData<rtl_status_s> rtl_status_sub{ORB_ID(rtl_status)};
			navigator_test::EventRecorder events;

			runMissionReturn();

			EXPECT_EQ(_rtl.rtlTypeForTest(), c.to_landing ? RTL::RtlType::RTL_MISSION_FAST : RTL::RtlType::RTL_MISSION_FAST_REVERSE);
			EXPECT_TRUE(events.sent(c.to_landing ? events::ID("rtl_mission_return_to_landing") : events::ID("rtl_mission_return_to_home")));
			EXPECT_FALSE(rtl_status_sub.update());
			_rtl.run(false);
		}
	}

	// On the ground it does not fly anywhere
	publishLandDetected(true);
	runBefore(0.f, 0);
	navigator_test::EventRecorder events;
	runMissionReturn();
	EXPECT_FALSE(events.sent(events::ID("rtl_mission_return_to_home")));
}

// WHY: started from Mission, also after a pause in Hold, the vehicle is between two waypoints and must not first fly on
// to the wrong one. The mission can end close to its start: the way back must not begin at a waypoint far ahead.
// WHAT: from Mission it starts at the waypoint behind or ahead, also when the other one is closer. From another mode it
// starts at the closest waypoint. For the way back, the ones after the current item do not count, unless it is the first.
TEST_F(MissionReturnTest, StartsAtTheWaypointBehindOrAhead)
{
	static constexpr uint8_t kMission = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	static constexpr uint8_t kHold = vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER;
	static constexpr uint8_t kPosition = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	const struct {
		int32_t goal;
		int32_t current_seq;
		uint8_t nav_states_before[2];
		float north_m;
		float first_waypoint_m;
	} cases[] {
		{0, 2, {kMission, kMission}, 280.f, 200.f},
		{0, 2, {kMission, kHold}, 280.f, 200.f},
		{0, 2, {kPosition, kPosition}, 280.f, 300.f},
		{0, 2, {kPosition, kHold}, 280.f, 300.f},
		{0, 1, {kPosition, kPosition}, 390.f, 200.f},
		{0, 0, {kPosition, kPosition}, 390.f, 400.f},
		{0, 5, {kPosition, kPosition}, 500.f, 400.f}, // not the landing
		{1, 3, {kMission, kMission}, 320.f, 400.f},
		{1, 3, {kMission, kHold}, 320.f, 400.f},
		{1, 3, {kPosition, kPosition}, 320.f, 300.f},
	};

	// With RTL_TYPE 4, the executor of the last Return is still there when Mission Return starts
	for (const int32_t rtl_type : {0, 4}) {
		for (const auto &c : cases) {
			SCOPED_TRACE(::testing::Message() << "RTL_TYPE " << rtl_type << ", MIS_RTN_GOAL " << c.goal << ", " << c.north_m
				     << " m north, nav_state " << (int)c.nav_states_before[0] << " then " << (int)c.nav_states_before[1]);
			setParam("RTL_TYPE", rtl_type);
			setParam("MIS_RTN_GOAL", c.goal);

			for (const uint8_t nav_state : c.nav_states_before) {
				runBefore(c.north_m, c.current_seq, nav_state);
			}

			runMissionReturn();

			expectFliesTo(c.first_waypoint_m, kPathAlt);
			_rtl.run(false);
		}
	}
}

// WHY: Commander can publish the new mode while Navigator still runs its last cycle in Mission mode.
// WHAT: the vehicle still starts at the waypoint behind it, not at the closest one.
TEST_F(MissionReturnTest, StartsBehindWhenTheModeChangesDuringACycle)
{
	runBefore(280.f, 2);
	publishVehicleStatus(true, _vehicle_type, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
	_rtl.run(false);

	runMissionReturn();
	expectFliesTo(200.f, kPathAlt);
}

// WHY: an upload sets the current item to 0. Taken as progress, the vehicle would fly straight to the first waypoint.
// WHAT: after an upload during a pause it starts at the closest waypoint. The same mission again changes nothing.
TEST_F(MissionReturnTest, StartsAtTheClosestWaypointAfterAnUpload)
{
	const struct {
		uint32_t mission_id;
		float first_waypoint_m;
	} cases[] {{42, 300.f}, {41, 200.f}};

	for (const auto &c : cases) {
		SCOPED_TRACE(::testing::Message() << "uploaded mission " << c.mission_id);
		runBefore(280.f, 2);
		runBefore(280.f, 0, vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER, kPathAlt, c.mission_id);
		runMissionReturn();
		expectFliesTo(c.first_waypoint_m, kPathAlt);
		_rtl.run(false);
	}
}

// WHY: the operator can also pause Mission Return itself, and PX4 lands or descends while the position is lost. If the
// mission ends close to its first leg, the closest waypoint can be the last one: the whole mission backwards.
// WHAT: after the pause it goes on to the same waypoint, also on the last leg.
TEST_F(MissionReturnTest, GoesOnAfterAPause)
{
	_items[3].lat = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 150.f, 0.f, kPathAlt).lat;
	writeMissionToDataman(DM_KEY_WAYPOINTS_OFFBOARD_0, _items);
	runBefore(280.f, 2);
	runMissionReturn();
	expectFliesTo(200.f, kPathAlt);

	runBefore(240.f, 1, vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER);
	runMissionReturn();
	expectFliesTo(200.f, kPathAlt);

	publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kPathAlt));
	runMissionReturn();
	expectFliesTo(100.f, kPathAlt);

	for (const uint8_t pause : {
		     vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER, vehicle_status_s::NAVIGATION_STATE_AUTO_LAND,
		     vehicle_status_s::NAVIGATION_STATE_DESCEND
	     }) {
		SCOPED_TRACE(::testing::Message() << "nav_state " << (int)pause);
		runBefore(160.f, 0, pause);
		runBefore(160.f, 0, pause);
		runMissionReturn();
		expectFliesTo(100.f, kPathAlt);
	}
}

// WHY: above Home the vehicle has arrived, for example when the operator stops the mission during the takeoff.
// WHAT: a vehicle that hovers there lands at once, from any mode and at any item.
TEST_F(MissionReturnTest, LandsWhenItHoversAboveHome)
{
	const struct {
		uint8_t nav_state;
		int32_t current_seq;
	} cases[] {
		{vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION, 0},
		{vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION, 3},
		{vehicle_status_s::NAVIGATION_STATE_POSCTL, 0},
	};

	for (const auto &c : cases) {
		SCOPED_TRACE(::testing::Message() << "nav_state " << (int)c.nav_state << ", item " << c.current_seq);
		runBefore(2.f, c.current_seq, c.nav_state, kAlt + 20.f);
		runMissionReturn();
		expectFliesTo(0.f, kAlt);
		EXPECT_EQ(_navigator.get_position_setpoint_triplet()->current.type, position_setpoint_s::SETPOINT_TYPE_LAND);
		_rtl.run(false);
	}
}

// WHY: a direct flight to Home would leave the mission path. A fixed-wing needs height and distance before it turns.
// WHAT: before the first waypoint, the vehicle turns back at this waypoint, a fixed-wing also when it is above Home.
TEST_F(MissionReturnTest, TurnsBackAtTheFirstWaypoint)
{
	runBefore(50.f, 0);
	runMissionReturn();
	expectFliesTo(100.f, kPathAlt);
	_rtl.run(false);

	_vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	runBefore(2.f, 0, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION, kAlt + 20.f);
	runMissionReturn();
	expectFliesTo(100.f, kPathAlt);
}

// WHY: a delivery mission lands at the customer and flies on. On the way back that landing is only a point on the path.
// WHAT: the vehicle flies over it at the altitude of the waypoint before it, or stays higher, then flies on. It climbs to
// that altitude if it starts there close to the ground.
TEST_F(MissionReturnTest, FliesOverALandingOnTheWayBack)
{
	landOnTheWay();

	for (const float alt : {kPathAlt + 30.f, kPathAlt, kAlt + 5.f}) {
		SCOPED_TRACE(::testing::Message() << "starts " << alt - kAlt << " m high");
		const float alt_over_landing = std::max(alt, kPathAlt);
		runBefore(320.f, 3, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION, alt);
		runMissionReturn();
		expectFliesTo(300.f, alt_over_landing);
		const position_setpoint_s &next = _navigator.get_position_setpoint_triplet()->next; // it does not stop above the landing
		EXPECT_TRUE(next.valid);
		EXPECT_NEAR(next.lat, makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kPathAlt).lat, 1e-7);

		publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, alt_over_landing));
		runMissionReturn();
		expectFliesTo(200.f, kPathAlt);
		_rtl.run(false);
	}
}

// WHY: a landing often starts with a loiter that descends. Mission flew there higher, for example over a hill.
// WHAT: on the way back to the loiter, the vehicle climbs to the altitude of the waypoint before it, then flies on.
TEST_F(MissionReturnTest, ClimbsToALoiterThatDescended)
{
	_items[3].nav_cmd = NAV_CMD_LOITER_TO_ALT;
	_items[3].altitude = kAlt + 20.f;
	writeMissionToDataman(DM_KEY_WAYPOINTS_OFFBOARD_0, _items);
	runBefore(450.f, 5, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION, kAlt + 20.f);
	runMissionReturn();
	expectFliesTo(400.f, kPathAlt);

	publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kPathAlt));
	runMissionReturn();
	expectFliesTo(300.f, kPathAlt);
}

// WHY: Mission takes off again after a delivery. Mission Return ends at the landing, where people can be close.
// WHAT: with goal 1 the vehicle lands at the customer and stays on the ground.
TEST_F(MissionReturnTest, StaysOnTheGroundAfterALandingOnTheWay)
{
	landOnTheWay();
	setParam("MIS_RTN_GOAL", 1);
	runBefore(300.f, 2);
	runMissionReturn();
	EXPECT_EQ(_navigator.get_position_setpoint_triplet()->current.type, position_setpoint_s::SETPOINT_TYPE_LAND);

	publishLandDetected(true);
	runMissionReturn();
	EXPECT_EQ(_navigator.get_position_setpoint_triplet()->current.type, position_setpoint_s::SETPOINT_TYPE_LAND);
}

// WHY: while Mission checks a new geofence, Return flies directly to Home. Mission Return never leaves the mission path.
// WHAT: with a geofence that Mission has not checked yet, it still flies back over the waypoints.
TEST_F(MissionReturnTest, FollowsTheMissionWhileAGeofenceLoads)
{
	runBefore(280.f, 2);
	mission_s mission = uORB::SubscriptionData<mission_s> {ORB_ID(mission)}.get();
	mission.geofence_id++;
	publishMission(mission);

	runMissionReturn();
	EXPECT_EQ(_rtl.rtlTypeForTest(), RTL::RtlType::RTL_MISSION_FAST_REVERSE);
	expectFliesTo(200.f, kPathAlt);
}

// WHY: the operator can start Mission Return to Home just above the landing, where obstacles can be close.
// WHAT: below the waypoint it flies back to, the vehicle climbs in place first.
TEST_F(MissionReturnTest, ClimbsBeforeItLeavesTheLanding)
{
	runBefore(500.f, 5, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION, kAlt + 2.f);
	runMissionReturn();
	runMissionReturn();
	expectFliesTo(500.f, kPathAlt);

	publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 500.f, 0.f, kPathAlt));
	runMissionReturn();
	expectFliesTo(400.f, kPathAlt);
}

// WHY: the first waypoint can be away from Home. A direct flight to Home after the climb would leave the mission path.
// WHAT: below the last leg, the vehicle climbs in place, then flies to the first waypoint, then to Home.
TEST_F(MissionReturnTest, FliesOverTheFirstWaypointAfterTheClimb)
{
	runBefore(150.f, 1, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION, kAlt + 2.f);
	runMissionReturn();
	runMissionReturn();
	expectFliesTo(150.f, kPathAlt);

	publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 150.f, 0.f, kPathAlt));
	runMissionReturn();
	expectFliesTo(100.f, kPathAlt);

	publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kPathAlt));
	runMissionReturn();
	expectFliesTo(0.f, kPathAlt);
}

// WHY: a VTOL climbs on its way in forward flight. A climb to the altitude of the first leg once it hovers costs energy.
// WHAT: it starts in forward flight below the path, hovers after a quad-chute and flies on without a climb.
TEST_F(MissionReturnTest, ClimbsOnlyAtTheStart)
{
	_vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	runBefore(280.f, 2, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION, kAlt + 20.f);
	runMissionReturn();
	expectFliesTo(200.f, kPathAlt);

	_vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kPathAlt));
	runMissionReturn();
	expectFliesTo(100.f, kPathAlt);
}

// WHY: Mission Return and Return share the nav_state, so for Navigator a change between them is no mode change.
// WHAT: a failsafe starts the Return of RTL_TYPE, here direct to Home. After it, Mission Return starts at the closest waypoint.
TEST_F(MissionReturnTest, FailsafeReplacesItWithTheReturnOfReturnType)
{
	runBefore(280.f, 2);
	runMissionReturn();
	ASSERT_EQ(_rtl.rtlTypeForTest(), RTL::RtlType::RTL_MISSION_FAST_REVERSE);

	runMissionReturn(true);
	EXPECT_EQ(_rtl.rtlTypeForTest(), RTL::RtlType::RTL_DIRECT);
	EXPECT_TRUE(_rtl.directActiveForTest());

	publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 120.f, 0.f, kPathAlt));
	runMissionReturn();
	EXPECT_EQ(_rtl.rtlTypeForTest(), RTL::RtlType::RTL_MISSION_FAST_REVERSE);
	EXPECT_FALSE(_rtl.directActiveForTest());
	expectFliesTo(100.f, kPathAlt);
}

#if defined(CONFIG_MODULES_VTOL_ATT_CONTROL) && CONFIG_MODULES_VTOL_ATT_CONTROL
// WHY: rtl_status.has_vtol_approach tells the mission check whether Return can land a VTOL on an approach.
// WHAT: a Return type that does not look for approaches reports none, whatever an earlier type found.
TEST_F(RTLTest, ReturnTypeChangesDiscardPreviousApproachStatus)
{
	uORB::SubscriptionData<rtl_status_s> rtl_status_sub{ORB_ID(rtl_status)};
	const ApproachGeometry geometry = makeApproachGeometry();
	publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);

	for (const bool approach_at_home : {true, false}) {
		publishHomePosition(approach_at_home ? geometry.land :
				    makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt));

		// Mission-fast types do not inspect approaches; rally-only Return does not inspect home.
		for (const int32_t rtl_type : {2, 4, 5}) {
			SCOPED_TRACE(::testing::Message() << "RTL_TYPE=" << rtl_type << ", approach at home=" << approach_at_home);
			loadSafePointsIntoRouteCache({
				makeSafePointItem(geometry.land.lat, geometry.land.lon, geometry.land.alt, navigator_mission_item_s::FRAME_GLOBAL),
				makeLandApproachItem(geometry.north.lat, geometry.north.lon, geometry.north.alt, kApproachRadius),
			});

			_rtl.evaluateReturnTypeForTest(3);
			ASSERT_TRUE(rtl_status_sub.update());
			ASSERT_TRUE(rtl_status_sub.get().has_vtol_approach);

			loadSafePointsIntoRouteCache({});
			_rtl.evaluateReturnTypeForTest(rtl_type);
			ASSERT_TRUE(rtl_status_sub.update());
			EXPECT_FALSE(rtl_status_sub.get().has_vtol_approach);
		}
	}
}

// WHY: with MIS_TKO_LAND_REQ=5, an in-air VTOL mission needs a landing unless Return has a VTOL approach.
// WHAT: an approach found for an earlier RTL_TYPE no longer lets a mission without a landing pass.
TEST_F(RTLTest, MissionWithoutLandingNeedsAnApproachOfTheCurrentReturnType)
{
	int32_t takeoff_land_req = 5;
	ASSERT_EQ(param_set(param_find("MIS_TKO_LAND_REQ"), &takeoff_land_req), PX4_OK);
	publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);
	publishLandDetected(false);

	// a rally point with a landing approach, away from Home
	const ApproachGeometry geometry = makeApproachGeometry();
	loadSafePointsIntoRouteCache({
		makeSafePointItem(geometry.land.lat, geometry.land.lon, geometry.land.alt, navigator_mission_item_s::FRAME_GLOBAL),
		makeLandApproachItem(geometry.north.lat, geometry.north.lon, geometry.north.alt, kApproachRadius),
	});

	FeasibilityChecker checker(nullptr);
	const auto acceptsMissionWithoutLanding = [&]() {
		mission_item_s waypoint = makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_WAYPOINT);
		checker.processNextItem(waypoint, 0, 1);
		return !checker.someCheckFailed();
	};

	// GIVEN: Return type 3 can land at the rally point with its approach
	_rtl.evaluateReturnTypeForTest(3);
	ASSERT_TRUE(acceptsMissionWithoutLanding());

	// WHEN: RTL_TYPE changes to 2, which follows the mission and uses no approach
	_rtl.evaluateReturnTypeForTest(2);

	// THEN: the mission needs its own landing again
	EXPECT_FALSE(acceptsMissionWithoutLanding());
}
#endif

// WHY: Commander sets Home again at arming, at takeoff and after a GNSS altitude correction.
// WHAT: Mission rechecks the mission once armed on the ground, where it stays valid, and the return keeps following
// the checked mission after each of these Home updates.
TEST_F(RTLTest, ReturnFollowsTheCheckedMissionAfterHomeUpdates)
{
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishLandDetected(true);
	_navigator.get_global_position()->timestamp = hrt_absolute_time(); // the mission check waits for a position
	ASSERT_TRUE(loadEmptyFence());

	// a waypoint 500 m north, then a mission landing at Home
	const PositionYawSetpoint waypoint = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 500.f, 0.f, kAlt);
	mission_item_s land_start{};
	land_start.nav_cmd = NAV_CMD_DO_LAND_START;
	writeMissionToDataman(DM_KEY_WAYPOINTS_OFFBOARD_0, {
		makeSafePointItem(waypoint.lat, waypoint.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_WAYPOINT),
		land_start,
		makeSafePointItem(kBaseLat, kBaseLon, kAlt, navigator_mission_item_s::FRAME_GLOBAL, NAV_CMD_LAND)
	});
	mission_s mission = makeMissionHeader(9, 0, 3);
	mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_0;
	mission.land_start_index = 1;
	mission.land_index = 2;
	publishMission(mission);

	// RTL_TYPE 1 takes the mission landing from the route cache
	MissionRouteCache &cache = _navigator.get_mission_route_cache();
	ASSERT_TRUE(MissionRouteCacheTestPeer::runCacheUntil(cache, mission, [&] { return cache.missionLandItemReady(); }));

	Mission mission_mode{&_navigator};

	// GIVEN: the mission was checked on the ground with the first Home
	setHome(1, kAlt);
	mission_mode.run(false);
	ASSERT_TRUE(_navigator.get_mission_result()->valid);
	EXPECT_EQ(decideReturnType(1), RTL::RtlType::RTL_DIRECT_MISSION_LAND);
	EXPECT_EQ(decideReturnType(2), RTL::RtlType::RTL_MISSION_FAST);

	// WHEN: Home is set again at arming, outside Mission
	// THEN: Mission rechecks the mission with it, and the return still uses the mission
	setHome(2, kAlt);
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, vehicle_status_s::NAVIGATION_STATE_MANUAL,
			     vehicle_status_s::ARMING_STATE_ARMED);
	mission_mode.run(false);
	EXPECT_TRUE(_navigator.get_mission_result()->valid);
	EXPECT_EQ(_navigator.get_mission_result()->home_position_counter, 2u);
	EXPECT_EQ(decideReturnType(1), RTL::RtlType::RTL_DIRECT_MISSION_LAND);
	EXPECT_EQ(decideReturnType(2), RTL::RtlType::RTL_MISSION_FAST);

	// WHEN: Home is set again at takeoff, outside Mission
	// THEN: the verdict is kept, and the return still uses the mission
	setHome(3, kAlt);
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, vehicle_status_s::NAVIGATION_STATE_MANUAL,
			     vehicle_status_s::ARMING_STATE_ARMED, hrt_absolute_time());
	publishLandDetected(false);
	mission_mode.run(false);
	EXPECT_EQ(_navigator.get_mission_result()->home_position_counter, 2u);
	EXPECT_EQ(decideReturnType(2), RTL::RtlType::RTL_MISSION_FAST);
	EXPECT_EQ(decideReturnType(4), RTL::RtlType::RTL_MISSION_FAST_REVERSE);

	// WHEN: Mission flies and a GNSS altitude correction moves Home
	// THEN: the verdict from Mission's start, with the takeoff Home, is kept
	mission_mode.run(true);
	setHome(4, kAlt - 1.5f);
	mission_mode.run(true);
	EXPECT_EQ(_navigator.get_mission_result()->home_position_counter, 3u);
	EXPECT_EQ(decideReturnType(2), RTL::RtlType::RTL_MISSION_FAST);

	// WHEN: the return is triggered from Mission, whose inactivation runs first in that cycle
	mission_mode.run(false);
	EXPECT_EQ(decideReturnType(2), RTL::RtlType::RTL_MISSION_FAST);

	// the dataman is shared by every case in this binary, so leave the slots as they were found
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_WAYPOINTS_OFFBOARD_0));
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_FENCE_POINTS_STATE));
}

// WHY: a mode created at Return activation reloaded its items in its first active cycle. On the ground that started
// the mission landing that its activation had just declined because the vehicle is landed.
// WHAT: a Return triggered while armed on the ground does not start the mission landing.
TEST_F(RTLTest, ReturnOnTheGroundDoesNotStartTheMissionLanding)
{
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	publishLandDetected(true);
	_navigator.get_global_position()->timestamp = hrt_absolute_time(); // the mission check waits for a position
	ASSERT_TRUE(loadEmptyFence());
	const mission_s mission = writeFixedWingLandingMission();
	publishMission(mission);

	// RTL_TYPE 1 takes the mission landing from the route cache
	MissionRouteCache &cache = _navigator.get_mission_route_cache();
	ASSERT_TRUE(MissionRouteCacheTestPeer::runCacheUntil(cache, mission, [&] { return cache.missionLandItemReady(); }));

	// GIVEN: a checked mission with a landing, and RTL_TYPE 1
	Mission mission_mode{&_navigator};
	setHome(1, kAlt);
	mission_mode.run(false);
	ASSERT_TRUE(_navigator.get_mission_result()->valid);
	int32_t rtl_type = 1;
	param_set(param_find("RTL_TYPE"), &rtl_type);
	_rtl.updateParamsForTest();

	// WHEN: Return is triggered while armed on the ground, and runs a few cycles
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_FIXED_WING, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL,
			     vehicle_status_s::ARMING_STATE_ARMED);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);

	for (int cycle = 0; cycle < 3; ++cycle) {
		_rtl.run(true);
	}

	// THEN: it selected the mission landing but does not fly it from the ground
	EXPECT_EQ(_rtl.rtlTypeForTest(), RTL::RtlType::RTL_DIRECT_MISSION_LAND);
	const position_setpoint_s &current = _navigator.get_position_setpoint_triplet()->current;
	EXPECT_TRUE(!current.valid || current.type == position_setpoint_s::SETPOINT_TYPE_IDLE);

	// the dataman is shared by every case in this binary, so leave the slots as they were found
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_WAYPOINTS_OFFBOARD_0));
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_FENCE_POINTS_STATE));
}

// WHY: RTL creates a new mission mode whenever the return type changes, for example when RTL_TYPE 4 switches
// to the forward mission once the mission passes its middle. That mode used to recheck the mission in its first
// cycle, also in flight, where a Home update can make the recheck fail.
// WHAT: a mode created in flight after a Home update keeps Mission's verdict.
TEST_F(RTLTest, NewReturnModeKeepsTheMissionVerdictInFlight)
{
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	_navigator.get_global_position()->timestamp = hrt_absolute_time(); // the mission check waits for a position
	ASSERT_TRUE(loadEmptyFence());
	mission_s mission = writeFixedWingLandingMission();
	publishMission(mission);
	Mission mission_mode{&_navigator};

	// GIVEN: the mission was checked on the ground with Home at kAlt
	setHome(1, kAlt);
	mission_mode.run(false);
	ASSERT_TRUE(_navigator.get_mission_result()->valid);

	// GIVEN: in flight, the return follows the reverse mission
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_FIXED_WING, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION,
			     vehicle_status_s::ARMING_STATE_ARMED, hrt_absolute_time());
	publishLandDetected(false);
	EXPECT_EQ(decideReturnType(4), RTL::RtlType::RTL_MISSION_FAST_REVERSE);

	// WHEN: Home moves 25 m up, which puts the landing above its approach
	setHome(2, kAlt + 25.f);

	// WHEN: the mission passes its middle, so the return switches to a new forward mission mode
	mission.current_seq = 2;
	publishMission(mission);
	EXPECT_EQ(decideReturnType(4), RTL::RtlType::RTL_MISSION_FAST);
	_rtl.run(false);

	// THEN: the new mode keeps Mission's verdict, and the return still follows the mission
	EXPECT_TRUE(_navigator.get_mission_result()->valid);
	EXPECT_EQ(_navigator.get_mission_result()->home_position_counter, 1u);
	EXPECT_EQ(decideReturnType(4), RTL::RtlType::RTL_MISSION_FAST);

	// the dataman is shared by every case in this binary, so leave the slots as they were found
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_WAYPOINTS_OFFBOARD_0));
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_FENCE_POINTS_STATE));
}

// WHY: Home follows the disarmed vehicle and is set again at arming, and a landing relative to Home moves with it,
// so a mission checked earlier can fail the check with the Home the vehicle takes off from.
// WHAT: once armed on the ground, Mission rechecks with the latest Home, and Return drops the rejected landing.
TEST_F(RTLTest, ArmingRechecksTheMissionWithTheLatestHome)
{
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	publishLandDetected(true);
	_navigator.get_global_position()->timestamp = hrt_absolute_time(); // the mission check waits for a position
	ASSERT_TRUE(loadEmptyFence());
	const mission_s mission = writeFixedWingLandingMission();
	publishMission(mission);

	// RTL_TYPE 1 takes the mission landing from the route cache
	MissionRouteCache &cache = _navigator.get_mission_route_cache();
	ASSERT_TRUE(MissionRouteCacheTestPeer::runCacheUntil(cache, mission, [&] { return cache.missionLandItemReady(); }));

	Mission mission_mode{&_navigator};

	// GIVEN: the mission was checked on the ground with Home at kAlt
	setHome(1, kAlt);
	mission_mode.run(false);
	ASSERT_TRUE(_navigator.get_mission_result()->valid);
	EXPECT_EQ(decideReturnType(1), RTL::RtlType::RTL_DIRECT_MISSION_LAND);

	// WHEN: the disarmed vehicle is carried 25 m up, which puts the landing above its approach
	// THEN: the verdict is kept while disarmed
	setHome(2, kAlt + 25.f);
	mission_mode.run(false);
	EXPECT_TRUE(_navigator.get_mission_result()->valid);

	// WHEN: Commander sets Home at arming, then publishes the armed state
	setHome(3, kAlt + 25.f);
	mission_mode.run(false);
	EXPECT_TRUE(_navigator.get_mission_result()->valid);
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_FIXED_WING, vehicle_status_s::NAVIGATION_STATE_MANUAL,
			     vehicle_status_s::ARMING_STATE_ARMED);
	mission_mode.run(false);

	// THEN: Mission rechecks with the arming Home and rejects the landing
	EXPECT_FALSE(_navigator.get_mission_result()->valid);
	EXPECT_EQ(_navigator.get_mission_result()->home_position_counter, 3u);

	// WHEN: Return is triggered after takeoff
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_FIXED_WING, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL,
			     vehicle_status_s::ARMING_STATE_ARMED, hrt_absolute_time());
	publishLandDetected(false);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt + 125.f);
	mission_mode.run(false);
	_rtl.run(false);
	_rtl.run(true);

	// THEN: it returns directly instead of flying the rejected mission landing
	EXPECT_EQ(_rtl.rtlTypeForTest(), RTL::RtlType::RTL_DIRECT);

	// the dataman is shared by every case in this binary, so leave the slots as they were found
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_WAYPOINTS_OFFBOARD_0));
	EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_FENCE_POINTS_STATE));
}

class RTLStopAtCurrentPositionTest :
	public RTLTest,
	public ::testing::WithParamInterface<StopAtCurrentPositionCase>
{
};

// WHY: RTL_TYPE 5 without a rally point stops where the vehicle is, which is not an approved landing spot.
// WHAT: Every vehicle type holds above the stop instead of landing, whatever RTL_LAND_DELAY is.
TEST_P(RTLStopAtCurrentPositionTest, RallyPointReturnWithoutRallyPointHoldsEveryVehicleType)
{
	const StopAtCurrentPositionCase &test_case = GetParam();

	auto setVehicleType = [&](bool is_vtol, uint8_t vehicle_type) {
		publishVehicleStatus(is_vtol, vehicle_type, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
		_navigator.get_vstatus()->is_vtol = is_vtol;
		_navigator.get_vstatus()->vehicle_type = vehicle_type;
	};

	auto setPosition = [&](double lat, double lon, float alt) {
		publishGlobalPosition(lat, lon, alt);
		_navigator.get_global_position()->lat = lat;
		_navigator.get_global_position()->lon = lon;
		_navigator.get_global_position()->alt = alt;
	};

	// GIVEN: RTL_TYPE 5 with no rally point and the default RTL_LAND_DELAY of 0, while flying 2 km from home
	int32_t rtl_type = 5; // RTL_TYPE_SAFE_POINT_DIRECT
	param_set(param_find("RTL_TYPE"), &rtl_type);
	_rtl.updateParamsForTest();
	loadSafePointsIntoRouteCache({});

	const PositionYawSetpoint stop = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 2000.f, 0.f, kAlt + 100.f);
	setVehicleType(test_case.is_vtol, test_case.vehicle_type);
	setPosition(stop.lat, stop.lon, stop.alt);
	publishLandDetected(false);
	_navigator.get_land_detected()->landed = false;

	uORB::Subscription vehicle_command_sub{ORB_ID(vehicle_command)};
	vehicle_command_s vehicle_command{};

	while (vehicle_command_sub.update(&vehicle_command)) {}

	// WHEN: Return starts and the vehicle reaches every setpoint it gets
	_rtl.on_activation();
	ASSERT_EQ(_rtl.rtlTypeForTest(), RTL::RtlType::RTL_DIRECT);
	const position_setpoint_s &current = _navigator.get_position_setpoint_triplet()->current;

	for (int cycle = 0; cycle < 20; ++cycle) {
		ASSERT_TRUE(current.valid);
		setPosition(current.lat, current.lon, current.alt);

		// a VTOL completes the back transition it is commanded
		while (vehicle_command_sub.update(&vehicle_command)) {
			if (vehicle_command.command == vehicle_command_s::VEHICLE_CMD_DO_VTOL_TRANSITION) {
				setVehicleType(true, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
			}
		}

		_rtl.on_active();
	}

	// THEN: it holds at the stop indefinitely, whatever RTL_LAND_DELAY is: a landing there would be at an
	// unplanned spot. A fixed-wing climbs to its return altitude first and loiters RTL_DESCEND_ALT above the stop,
	// a hovering vehicle is already at its destination and stays at its altitude.
	float descend_alt = NAN;
	param_get(param_find("RTL_DESCEND_ALT"), &descend_alt);
	const bool is_fixed_wing = test_case.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	const float hold_alt = is_fixed_wing ? stop.alt + descend_alt : stop.alt;
	navigator_mission_item_s mission_item{};
	uORB::Subscription{ORB_ID(navigator_mission_item)}.copy(&mission_item);
	EXPECT_NEAR(current.lat, stop.lat, 1e-7);
	EXPECT_NEAR(current.lon, stop.lon, 1e-7);
	EXPECT_EQ(current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	EXPECT_FLOAT_EQ(current.alt, hold_alt);
	EXPECT_EQ(mission_item.nav_cmd, NAV_CMD_LOITER_UNLIMITED);
}

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RTLStopAtCurrentPositionTest,
	::testing::Values(
		StopAtCurrentPositionCase{"FixedWing", false, vehicle_status_s::VEHICLE_TYPE_FIXED_WING},
		StopAtCurrentPositionCase{"Multicopter", false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING},
		StopAtCurrentPositionCase{"VtolFixedWing", true, vehicle_status_s::VEHICLE_TYPE_FIXED_WING},
		StopAtCurrentPositionCase{"VtolRotaryWing", true, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING}),
	[](const ::testing::TestParamInfo<RTLStopAtCurrentPositionTest::ParamType> &param_info)
{
	return std::string(param_info.param.test_name);
});

#if CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE
class RTLGeofenceAvoidanceTest : public RTLTest
{
protected:
	void TearDown() override
	{
		mission_stats_entry_s no_fence{};
		EXPECT_TRUE(_dataman_client.clearSync(DM_KEY_FENCE_POINTS_0));
		EXPECT_TRUE(_dataman_client.writeSync(DM_KEY_FENCE_POINTS_STATE, 0, reinterpret_cast<uint8_t *>(&no_fence),
						      sizeof(no_fence)));
		RTLTest::TearDown();
	}

	// an exclusion zone with corners in meters north and east of Home, and the avoidance graph Navigator builds
	void loadExclusionZone(const std::vector<matrix::Vector2f> &corners)
	{
		for (size_t i = 0; i < corners.size(); ++i) {
			const PositionYawSetpoint corner = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, corners[i](0),
							   corners[i](1), kAlt);
			mission_fence_point_s point{};
			point.nav_cmd = NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION;
			point.frame = navigator_mission_item_s::FRAME_GLOBAL;
			point.lat = corner.lat;
			point.lon = corner.lon;
			point.vertex_count = static_cast<uint16_t>(corners.size());
			ASSERT_TRUE(_dataman_client.writeSync(DM_KEY_FENCE_POINTS_0, static_cast<uint32_t>(i),
							      reinterpret_cast<uint8_t *>(&point), sizeof(point)));
		}

		mission_stats_entry_s stats{};
		stats.num_items = static_cast<uint16_t>(corners.size());
		stats.opaque_id = 1;
		stats.dataman_id = DM_KEY_FENCE_POINTS_0;
		ASSERT_TRUE(_dataman_client.writeSync(DM_KEY_FENCE_POINTS_STATE, 0, reinterpret_cast<uint8_t *>(&stats),
						      sizeof(stats)));

		Geofence &fence = _navigator.get_geofence();
		fence.updateFence();
		const hrt_abstime start = hrt_absolute_time();

		while (!fence.isReadyForPathChecks() && hrt_elapsed_time(&start) < 1_s) {
			fence.run();
			px4_usleep(1000);
		}

		ASSERT_TRUE(fence.isReadyForPathChecks());
		GeofenceAvoidancePlanner &planner = _navigator.get_geofence_avoidance_planner();
		planner.updateGraphFromGeofence(fence, 10.f);
		ASSERT_EQ(planner.status(), GeofenceAvoidancePlanner::Status::Success);
	}
};

// WHY: Around a geofence, Return flies to the last corner of the detour and from there to the destination.
// WHAT: The direct Return estimate grows by the extra distance of the detour around an exclusion zone.
TEST_F(RTLGeofenceAvoidanceTest, DirectEstimateCoversTheWayAroundTheGeofence)
{
	// GIVEN: a multicopter 200 m north of Home
	const PositionYawSetpoint home = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt);
	const PositionYawSetpoint vehicle = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt + 100.f);
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(vehicle);
	publishLandDetected(false);

	auto estimateReturnToHome = [&]() {
		_rtl.on_inactive(); // RtlDirect reads the vehicle type, which sets its cruise speed
		_rtl.evaluateReturnTypeForTest(0);
		return _rtl.directEstimateForTest();
	};

	const rtl_time_estimate_s direct = estimateReturnToHome();

	// WHEN: an exclusion zone 800 m wide lies between the vehicle and Home
	ASSERT_NO_FATAL_FAILURE(loadExclusionZone({{80.f, -400.f}, {120.f, -400.f}, {120.f, 400.f}, {80.f, 400.f}}));
	const rtl_time_estimate_s around = estimateReturnToHome();

	// THEN: the estimate grows by the extra distance at MPC_XY_CRUISE, including the leg from the last corner to Home
	const GeofenceAvoidancePlanner &planner = _navigator.get_geofence_avoidance_planner();
	ASSERT_GT(planner.get_num_waypoints(), 0);
	matrix::Vector2d from{vehicle.lat, vehicle.lon};
	float around_m = 0.f;

	for (int i = 0; i < planner.get_num_waypoints(); ++i) {
		const matrix::Vector2d corner = planner.waypointAtIndex(i);
		around_m += get_distance_to_next_waypoint(from(0), from(1), corner(0), corner(1));
		from = corner;
	}

	around_m += get_distance_to_next_waypoint(from(0), from(1), home.lat, home.lon);
	const float direct_m = get_distance_to_next_waypoint(vehicle.lat, vehicle.lon, home.lat, home.lon);
	float cruise_speed = NAN;
	param_get(param_find("MPC_XY_CRUISE"), &cruise_speed);
	ASSERT_TRUE(direct.valid && around.valid);
	EXPECT_NEAR(around.time_estimate - direct.time_estimate, (around_m - direct_m) / cruise_speed, 0.1f);
}

TEST_F(RTLGeofenceAvoidanceTest, Type6UsesDirectRallyEstimateWhileHomeHasADetour)
{
	// Home is 600 m south of the vehicle. The two rally positions will be on opposite sides of the fence.
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 600.f, 0.f, kAlt + 100.f));
	publishLandDetected(false);
	primeNavigatorState();
	const auto setRallyPoint = [&](float north_of_home) {
		const auto rally = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, north_of_home, 0.f, kAlt);
		loadSafePointsIntoRouteCache({makeSafePointItem(rally.lat, rally.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL)});
	};
	_rtl.on_inactive();
	const auto directEstimateWithoutFence = [&](float north_of_home) {
		setRallyPoint(north_of_home);
		_rtl.evaluateReturnTypeForTest(5);
		return _rtl.directEstimateForTest();
	};
	const rtl_time_estimate_s clear_leg = directEstimateWithoutFence(700.f);
	const rtl_time_estimate_s blocked_leg = directEstimateWithoutFence(200.f);
	ASSERT_TRUE(clear_leg.valid && blocked_leg.valid);
	ASSERT_NO_FATAL_FAILURE(loadExclusionZone({{280.f, -400.f}, {320.f, -400.f}, {320.f, 400.f}, {280.f, 400.f}}));

	battery_status_s battery{};
	battery.timestamp = hrt_absolute_time();
	battery.connected = true;
	battery.time_remaining_s = 3600.f;
	orb_advert_t battery_pub = orb_advertise(ORB_ID(battery_status), &battery);

	// One inactive cycle installs Home's route. The next estimates the rally point with that route in the planner.
	setRallyPoint(700.f);
	_rtl.evaluateReturnTypeForTest(6);
	EXPECT_GT(_navigator.get_geofence_avoidance_planner().get_num_waypoints(), 0);
	const float fallback = _rtl.evaluateReturnTypeForTest(6);
	EXPECT_FLOAT_EQ(fallback, clear_leg.safe_time_estimate);
	EXPECT_LT(fallback, _rtl.directEstimateForTest().safe_time_estimate);

	// Even across the fence, the fallback uses the direct leg to the rally point.
	setRallyPoint(200.f);
	EXPECT_FLOAT_EQ(_rtl.evaluateReturnTypeForTest(6), blocked_leg.safe_time_estimate);
	orb_unadvertise(battery_pub);
}
#endif // CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE

// WHY: The time estimator keeps its parameters between updates, so a change must reach the next estimate.
// WHAT: The same cruise, climb and descent take half the time after the multicopter speeds double. A new margin applies too.
TEST_F(RTLTest, TimeEstimateFollowsChangedParameters)
{
	const auto set_speeds = [](float cruise, float climb, float descent) {
		ASSERT_EQ(param_set(param_find("MPC_XY_CRUISE"), &cruise), PX4_OK);
		ASSERT_EQ(param_set(param_find("MPC_Z_V_AUTO_UP"), &climb), PX4_OK);
		ASSERT_EQ(param_set(param_find("MPC_Z_V_AUTO_DN"), &descent), PX4_OK);
	};

	ASSERT_NO_FATAL_FAILURE(set_speeds(5.f, 2.f, 1.f));
	RtlTimeEstimator estimator; // reads the parameters on construction
	const auto estimate = [&estimator]() {
		estimator.reset();
		estimator.addDistance(100.f, {}, 0.f);
		estimator.addVertDistance(20.f);
		estimator.addVertDistance(-10.f);
		return estimator.getEstimate().time_estimate;
	};
	EXPECT_FLOAT_EQ(estimate(), 20.f + 10.f + 10.f);
	const int32_t margin = 1000;
	EXPECT_LT(estimator.getEstimate().safe_time_estimate, margin);

	ASSERT_NO_FATAL_FAILURE(set_speeds(10.f, 4.f, 2.f));
	ASSERT_EQ(param_set(param_find("RTL_TIME_MARGIN"), &margin), PX4_OK);
	estimator.update();
	EXPECT_FLOAT_EQ(estimate(), 10.f + 5.f + 5.f);
	EXPECT_GT(estimator.getEstimate().safe_time_estimate, margin);
}

// WHY: A VTOL cruises as a fixed-wing and lands as a multicopter within one Return estimate.
// WHAT: Each leg takes the time given by the parameters of the vehicle type that flies it.
TEST_F(RTLTest, VtolTimeEstimateUsesTheSpeedsOfEachVehicleType)
{
	const auto set_speed = [](const char *name, float speed) { ASSERT_EQ(param_set(param_find(name), &speed), PX4_OK); };
	ASSERT_NO_FATAL_FAILURE(set_speed("FW_AIRSPD_TRIM", 15.f));
	ASSERT_NO_FATAL_FAILURE(set_speed("FW_GND_SPD_MIN", 6.f));
	ASSERT_NO_FATAL_FAILURE(set_speed("FW_T_CLMB_R_SP", 5.f));
	ASSERT_NO_FATAL_FAILURE(set_speed("FW_T_SINK_R_SP", 4.f));
	ASSERT_NO_FATAL_FAILURE(set_speed("MPC_Z_V_AUTO_DN", 1.f));

	RtlTimeEstimator estimator;
	estimator.setVehicleType(vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	publishWind(-5.f, 0.f);
	estimator.addDistance(150.f, {1.f, 0.f}, 0.f); // 15 m/s airspeed - 5 m/s headwind
	publishWind(-12.f, 0.f);
	estimator.addDistance(150.f, {1.f, 0.f}, 0.f); // the minimum ground speed applies
	estimator.addVertDistance(20.f);
	estimator.addVertDistance(-8.f);
	estimator.setVehicleType(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	estimator.addVertDistance(-10.f);
	EXPECT_FLOAT_EQ(estimator.getEstimate().time_estimate, 15.f + 25.f + 4.f + 2.f + 10.f);
}

// WHY: A stop that never lands must not count a landing in the remaining time estimate.
// WHAT: The RTL_TYPE 5 stop of a multicopter with RTL_CONE_ANG 0 has the same estimate with RTL_LAND_DELAY 0 as with -1.
TEST_F(RTLTest, RallyPointReturnWithoutRallyPointEstimatesNoLanding)
{
	// GIVEN: RTL_TYPE 5 with no rally point, while a multicopter flies 2 km from home
	int32_t rtl_type = 5; // RTL_TYPE_SAFE_POINT_DIRECT
	param_set(param_find("RTL_TYPE"), &rtl_type);
	int32_t cone_angle = 0; // with the default cone the stop has no climb, no descent and no landing to count
	param_set(param_find("RTL_CONE_ANG"), &cone_angle);
	loadSafePointsIntoRouteCache({});

	const PositionYawSetpoint stop = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 2000.f, 0.f, kAlt + 100.f);
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(stop.lat, stop.lon, stop.alt);
	publishLandDetected(false);

	auto estimateWithLandDelay = [&](float land_delay) {
		param_set(param_find("RTL_LAND_DELAY"), &land_delay);
		RTLTestPeer rtl{&_navigator}; // reads the parameters on construction
		rtl.on_inactive();
		rtl.decideRtlTypeForTest();
		return rtl.directEstimateForTest();
	};

	// WHEN: the inactive Return estimates its time with RTL_LAND_DELAY 0 and with -1
	const rtl_time_estimate_s no_delay = estimateWithLandDelay(0.f);
	const rtl_time_estimate_s hold = estimateWithLandDelay(-1.f);

	// THEN: both end at the hold
	ASSERT_TRUE(no_delay.valid && hold.valid);
	EXPECT_FLOAT_EQ(no_delay.time_estimate, hold.time_estimate);
}

// WHY: Return compares destinations only by straight-line distance,
// so it has no reason to prefer a rally point that is farther away than Home.
// WHAT: RTL_TYPE 6 keeps Home while the battery reaches it. When the battery does not reach Home,
// it takes a rally point only if it is closer than Home.
TEST_F(RTLTest, Type6BeyondBatteryTakesOnlyCloserRallyPoint)
{
	// GIVEN: Home 300 m away
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt + 100.f);
	publishLandDetected(false);
	publishHomePosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, -300.f, 0.f, kAlt));
	battery_status_s battery{};
	battery.timestamp = hrt_absolute_time();
	battery.connected = true;
	orb_advert_t battery_pub = orb_advertise(ORB_ID(battery_status), &battery);
	uORB::SubscriptionData<rtl_status_s> rtl_status_sub{ORB_ID(rtl_status)};

	const struct {
		float battery_remaining_s;
		float rally_north_m;
		bool takes_rally_point;
	} cases[] {
		{3600.f, 200.f, false}, // the battery reaches Home
		{1.f, 400.f, false},
		{1.f, 200.f, true},
	};

	for (const auto &c : cases) {
		SCOPED_TRACE(::testing::Message() << "battery " << c.battery_remaining_s << " s, rally point " << c.rally_north_m << " m away");
		battery.timestamp = hrt_absolute_time();
		battery.time_remaining_s = c.battery_remaining_s;
		orb_publish(ORB_ID(battery_status), battery_pub, &battery);
		const PositionYawSetpoint rally_point = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, c.rally_north_m, 0.f, kAlt);
		loadSafePointsIntoRouteCache({makeSafePointItem(rally_point.lat, rally_point.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL)});

		// WHEN: Return evaluates type 6
		_rtl.evaluateReturnTypeForTest(6);

		// THEN: it keeps Home unless the battery does not reach Home and the rally point is closer
		EXPECT_TRUE(rtl_status_sub.update());
		EXPECT_EQ(rtl_status_sub.get().safe_point_index, c.takes_rally_point ? 0 : UINT8_MAX);
	}

	orb_unadvertise(battery_pub);
}

// WHY: a rover drives the whole Return, so its estimate has to measure the drive to the destination being evaluated,
// not to the one selected last.
// WHAT: RTL_TYPE 6 on a rover keeps the rally point while only the rally point is within battery reach, and
// reports the drive to it as the fallback once the battery reaches Home.
TEST_F(RTLTest, Type6RoverEstimatesTheDestinationItEvaluates)
{
	// GIVEN: a rover at 2 m/s, Home 300 m away and a rally point 100 m away
	const float rover_speed = 2.f;
	ASSERT_EQ(param_set(param_find("RO_SPEED_LIM"), &rover_speed), PX4_OK);
	publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROVER);
	publishGlobalPosition(kBaseLat, kBaseLon, kAlt);
	publishLandDetected(false);
	publishHomePosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, -300.f, 0.f, kAlt));
	primeNavigatorState();
	const PositionYawSetpoint rally_point = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt);
	loadSafePointsIntoRouteCache({makeSafePointItem(rally_point.lat, rally_point.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL)});

	float time_factor = NAN;
	int32_t time_margin = 0;
	ASSERT_EQ(param_get(param_find("RTL_TIME_FACTOR"), &time_factor), PX4_OK);
	ASSERT_EQ(param_get(param_find("RTL_TIME_MARGIN"), &time_margin), PX4_OK);
	const auto safe_drive_time = [&](float distance_m) { return time_factor * distance_m / rover_speed + time_margin; };

	// the battery reaches the rally point but not Home
	battery_status_s battery{};
	battery.timestamp = hrt_absolute_time();
	battery.connected = true;
	battery.time_remaining_s = 0.5f * (safe_drive_time(100.f) + safe_drive_time(300.f));
	orb_advert_t battery_pub = orb_advertise(ORB_ID(battery_status), &battery);
	uORB::SubscriptionData<rtl_status_s> rtl_status_sub{ORB_ID(rtl_status)};

	// RtlDirect reads the vehicle type, which sets the speed of its estimate, in its own inactive cycle
	_rtl.run(false);

	for (int evaluation = 0; evaluation < 3; ++evaluation) {
		SCOPED_TRACE(::testing::Message() << "evaluation " << evaluation);

		// WHEN: Return evaluates type 6, also after it selected the rally point
		_rtl.evaluateReturnTypeForTest(6);

		// THEN: Home stays out of reach, so it keeps the rally point
		EXPECT_TRUE(rtl_status_sub.update());
		EXPECT_EQ(rtl_status_sub.get().safe_point_index, 0);
	}

	// WHEN: the battery reaches Home
	battery.timestamp = hrt_absolute_time();
	battery.time_remaining_s = 3600.f;
	orb_publish(ORB_ID(battery_status), battery_pub, &battery);
	const float fallback = _rtl.evaluateReturnTypeForTest(6);

	// THEN: it goes Home, with the drive to the rally point as the fallback
	EXPECT_TRUE(rtl_status_sub.update());
	EXPECT_EQ(rtl_status_sub.get().safe_point_index, UINT8_MAX);
	EXPECT_NEAR(fallback, safe_drive_time(100.f), 0.5f);

	orb_unadvertise(battery_pub);
}

// A multicopter with a rally point 100 m away, closer than Home 300 m away.
class RTLLowestEstimateTest : public RTLTest
{
protected:
	void SetUp() override
	{
		RTLTest::SetUp();
		publishVehicleStatus(false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
		publishGlobalPosition(kBaseLat, kBaseLon, kAlt + 100.f);
		publishLandDetected(false);
		publishHomePosition(makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, -300.f, 0.f, kAlt));
		primeNavigatorState();
		const PositionYawSetpoint rally_point = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt);
		loadSafePointsIntoRouteCache({makeSafePointItem(rally_point.lat, rally_point.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL)});
		_battery.connected = true;
		_battery_pub = orb_advertise(ORB_ID(battery_status), &_battery);

		// RtlDirect reads the vehicle type, which sets the speeds of its estimate, in its own inactive cycle
		_rtl.run(false);
	}

	void TearDown() override
	{
		orb_unadvertise(_battery_pub);
		RTLTest::TearDown();
	}

	void publishBatteryTimeRemaining(float time_remaining_s)
	{
		_battery.timestamp = hrt_absolute_time();
		_battery.time_remaining_s = time_remaining_s;
		orb_publish(ORB_ID(battery_status), _battery_pub, &_battery);
	}

	// the estimate RTL publishes after an evaluation
	rtl_time_estimate_s publishedEstimate(float fallback)
	{
		_rtl.publishTimeEstimateForTest(fallback);
		EXPECT_TRUE(_estimate_sub.update());
		EXPECT_TRUE(_estimate_sub.get().valid);
		return _estimate_sub.get();
	}

	bool selectsRallyPoint()
	{
		EXPECT_TRUE(_rtl_status_sub.update());
		return _rtl_status_sub.get().safe_point_index != UINT8_MAX;
	}

	battery_status_s _battery{};
	orb_advert_t _battery_pub{nullptr};
	uORB::SubscriptionData<rtl_status_s> _rtl_status_sub{ORB_ID(rtl_status)};
	uORB::SubscriptionData<rtl_time_estimate_s> _estimate_sub{ORB_ID(rtl_time_estimate)};
};

// WHY: the distance-aware return failsafe must not trigger at the Home crossing while a rally point is within reach.
// WHAT: the lowest estimate RTL_TYPE 6 publishes is the same whether the battery reaches Home or not.
TEST_F(RTLLowestEstimateTest, Type6LowestEstimateDoesNotDependOnTheBattery)
{
	// WHEN: the battery reaches Home
	publishBatteryTimeRemaining(3600.f);
	const float home_fallback = _rtl.evaluateReturnTypeForTest(6);
	ASSERT_FALSE(selectsRallyPoint());
	const rtl_time_estimate_s to_home = publishedEstimate(home_fallback);

	// WHEN: the battery does not reach Home
	publishBatteryTimeRemaining(1.f);
	const float rally_fallback = _rtl.evaluateReturnTypeForTest(6);
	ASSERT_TRUE(selectsRallyPoint());
	const rtl_time_estimate_s to_rally_point = publishedEstimate(rally_fallback);

	// THEN: the selected estimate drops from Home's to the rally point's, the lowest one stays the rally point's
	EXPECT_GT(to_home.safe_time_estimate, to_rally_point.safe_time_estimate + 1.f);
	EXPECT_FLOAT_EQ(to_home.min_safe_time_estimate, to_rally_point.safe_time_estimate);
	EXPECT_FLOAT_EQ(to_rally_point.min_safe_time_estimate, to_rally_point.safe_time_estimate);
}

TEST_F(RTLLowestEstimateTest, CloserButSlowerRallyDoesNotProvideFallbackTime)
{
	const PositionYawSetpoint rally = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 500.f);
	loadSafePointsIntoRouteCache({makeSafePointItem(rally.lat, rally.lon, rally.alt, navigator_mission_item_s::FRAME_GLOBAL)});

	publishBatteryTimeRemaining(3600.f);
	const float fallback = _rtl.evaluateReturnTypeForTest(6);
	ASSERT_FALSE(selectsRallyPoint());
	EXPECT_TRUE(std::isnan(fallback));
	const rtl_time_estimate_s home = publishedEstimate(fallback);
	EXPECT_FLOAT_EQ(home.min_safe_time_estimate, home.safe_time_estimate);

	publishBatteryTimeRemaining(1.f);
	const float selected_rally_fallback = _rtl.evaluateReturnTypeForTest(6);
	ASSERT_TRUE(selectsRallyPoint());
	const rtl_time_estimate_s selected_rally = publishedEstimate(selected_rally_fallback);
	EXPECT_GT(selected_rally.safe_time_estimate, home.safe_time_estimate);
	EXPECT_FLOAT_EQ(selected_rally.min_safe_time_estimate, selected_rally.safe_time_estimate);
}

// WHY: only RTL_TYPE 6 chooses between two destinations by the battery.
// WHAT: without a second destination, the lowest estimate is the one to the selected destination.
TEST_F(RTLLowestEstimateTest, LowestEstimateIsTheSelectedOneWithoutAnotherDestination)
{
	// GIVEN: RTL_TYPE 6 going Home with the rally point as the other destination
	publishBatteryTimeRemaining(3600.f);
	const float home_fallback = _rtl.evaluateReturnTypeForTest(6);
	const rtl_time_estimate_s with_rally_point = publishedEstimate(home_fallback);
	ASSERT_LT(with_rally_point.min_safe_time_estimate, with_rally_point.safe_time_estimate);

	// WHEN: RTL_TYPE 0 takes the closest destination, the rally point
	const float closest_fallback = _rtl.evaluateReturnTypeForTest(0);
	ASSERT_TRUE(selectsRallyPoint());
	const rtl_time_estimate_s closest = publishedEstimate(closest_fallback);

	// THEN: its estimate is also the lowest one
	EXPECT_FLOAT_EQ(closest.min_safe_time_estimate, closest.safe_time_estimate);
	EXPECT_FLOAT_EQ(closest.safe_time_estimate, with_rally_point.min_safe_time_estimate);

	// WHEN: RTL_TYPE 6 has no rally point closer than Home
	const PositionYawSetpoint far_rally_point = makePositionYawSetpointFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt);
	loadSafePointsIntoRouteCache({makeSafePointItem(far_rally_point.lat, far_rally_point.lon, kAlt, navigator_mission_item_s::FRAME_GLOBAL)});
	const float home_only_fallback = _rtl.evaluateReturnTypeForTest(6);
	ASSERT_FALSE(selectsRallyPoint());
	const rtl_time_estimate_s home_only = publishedEstimate(home_only_fallback);

	// THEN: Home's estimate is also the lowest one
	EXPECT_FLOAT_EQ(home_only.min_safe_time_estimate, home_only.safe_time_estimate);
	EXPECT_FLOAT_EQ(home_only.safe_time_estimate, with_rally_point.safe_time_estimate);
}

// WHY: an active Return keeps its destination, so the battery has to reach that one.
// WHAT: once RTL_TYPE 6 flies Home, the lowest estimate is Home's although the rally point is closer.
TEST_F(RTLLowestEstimateTest, Type6LowestEstimateFollowsTheActiveReturn)
{
	// GIVEN: the battery reaches Home, and the rally point's estimate is the lowest one
	publishBatteryTimeRemaining(3600.f);
	const float home_fallback = _rtl.evaluateReturnTypeForTest(6);
	const rtl_time_estimate_s inactive = publishedEstimate(home_fallback);
	ASSERT_LT(inactive.min_safe_time_estimate, inactive.safe_time_estimate);

	// WHEN: Return activates
	_rtl.activateReturnTypeForTest(6);
	ASSERT_FALSE(selectsRallyPoint());
	const rtl_time_estimate_s active = publishedEstimate(NAN);

	// THEN: the lowest estimate is the one to Home
	EXPECT_FLOAT_EQ(active.min_safe_time_estimate, active.safe_time_estimate);
	EXPECT_FLOAT_EQ(active.safe_time_estimate, inactive.safe_time_estimate);
}
