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
 * @file test_mission_route_join.cpp
 *
 * Mission route join integration tests.
 *
 * @author Jonas Perolini <jonspero@me.com>
 *
 */

#include <gtest/gtest.h>

#include "mission.h"
#include "mission_item_utils.h"
#include "navigator.h"
#include "support/event_recorder.h"
#include "support/mission_route_cache_test_peer.h"
#include "support/mission_route_test_helpers.h"
#include "support/navigator_dataman_test.h"

#include <drivers/drv_hrt.h>
#include <parameters/param.h>
#include <px4_platform_common/events.h>
#include <px4_platform_common/posix.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/fixed_wing_takeoff_status.h>
#include <uORB/topics/home_position.h>
#include <uORB/topics/mission.h>
#include <uORB/topics/takeoff_status.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

#include <cstdio>
#include <ostream>
#include <string>
#include <vector>

/* EVENT
 * @skip-file
 */

static constexpr double kBaseLat = 47.0;
static constexpr double kBaseLon = 8.0;
static constexpr float kAlt = 100.f;

static mission_item_s makeCameraTriggerItem(float distance_m)
{
	mission_item_s item{};
	item.nav_cmd = NAV_CMD_DO_SET_CAM_TRIGG_DIST;
	item.params[0] = distance_m;
	item.autocontinue = true;
	return item;
}

// Navigator's friend for the mission tests.
class MissionBaseTestNavigator : public Navigator
{
public:
	using Navigator::updateParams;
	void setFrontTransitionInhibited(bool inhibited) { _front_transition_inhibited = inhibited; }
	void setBackTransitionDeceleration(float deceleration) { _param_back_trans_dec_mss = deceleration; } // no VTOL module in this build
};

/**
 * @brief Mission peer that exposes smart-rejoin state for navigator-level tests.
 */
class MissionTestPeer : public Mission
{
public:
	explicit MissionTestPeer(Navigator *navigator) : Mission(navigator) {}

	using MissionBase::WorkItemType;

	const mission_route::ActiveJumpAnchor &jumpAnchorForTest() const { return _active_jump_anchor; }
	bool plannedItemValidForTest() const { return _is_current_planned_mission_item_valid; }

	// Read changed parameters now, instead of on the next parameter_update.
	void refreshParametersForTest() { updateParams(); }

	// A pending check, as after a geofence upload; on_active() completes it with the current verdict.
	void requestFeasibilityCheckForTest() { _mission_check_state = MissionCheckState::Unchecked; }
	const mission_item_s &currentMissionItemForTest() const { return _mission_item; }

	WorkItemType workItemTypeForTest() const { return _work_item_type; }
	int32_t currentSequenceForTest() const { return _mission.current_seq; }
	const mission_route::Position &joinPositionForTest() const { return _route_join_position; }
};

/**
 * @brief End-to-end fixture driving the real Mission class with dataman-backed mission data.
 */
class MissionRouteJoinTest : public NavigatorDatamanTestBase
{
protected:
	void SetUp() override
	{
		param_reset_all();
		const hrt_abstime now = hrt_absolute_time();

		mission_s mission{};
		mission.timestamp = now;
		_mission_pub.publish(mission);

		vehicle_status_s vehicle_status{};
		vehicle_status.timestamp = now;
		vehicle_status.arming_state = vehicle_status_s::ARMING_STATE_DISARMED;
		vehicle_status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_UNSPECIFIED;
		_vehicle_status_pub.publish(vehicle_status);
		_vehicle_status = vehicle_status;

		vehicle_land_detected_s land_detected{};
		land_detected.timestamp = now;
		land_detected.landed = true;
		_land_detected_pub.publish(land_detected);
		_land_detected = land_detected;

		vehicle_global_position_s global_position{};
		global_position.timestamp = now;
		global_position.lat = static_cast<double>(NAN);
		global_position.lon = static_cast<double>(NAN);
		global_position.alt = NAN;
		_vehicle_global_position_pub.publish(global_position);
		_global_position = global_position;

		vehicle_local_position_s local_position{};
		local_position.timestamp = now;
		local_position.heading = NAN;
		local_position.vx = NAN;
		local_position.vy = NAN;
		_vehicle_local_position_pub.publish(local_position);
		_local_position = local_position;

		home_position_s home_position{};
		home_position.timestamp = now;
		_home_position_pub.publish(home_position);
		_home_position = home_position;

		// Mission activation forces a feasibility check, which requires a completed fence load.
		loadStoredFence(0);
	}

	void loadStoredFence(uint16_t num_items, uint32_t fence_id = 0)
	{
		mission_stats_entry_s fence_stats{};
		fence_stats.dataman_id = DM_KEY_FENCE_POINTS_0;
		fence_stats.num_items = num_items;
		fence_stats.opaque_id = fence_id;
		ASSERT_TRUE(_dataman_client.writeSync(DM_KEY_FENCE_POINTS_STATE, 0,
						      reinterpret_cast<uint8_t *>(&fence_stats), sizeof(fence_stats)));
		_navigator.get_geofence().updateFence();
		waitForFence();
	}

	void waitForFence()
	{
		Geofence &fence = _navigator.get_geofence();
		const hrt_abstime start = hrt_absolute_time();

		while (!fence.isReadyForPathChecks() && hrt_elapsed_time(&start) < 1_s) {
			fence.run();
			px4_usleep(1000);
		}

		ASSERT_TRUE(fence.isReadyForPathChecks());
	}

	void TearDown() override { param_reset_all(); }

	void setIntParam(const char *name, int32_t value)
	{
		const param_t handle = param_find(name);
		ASSERT_NE(handle, PARAM_INVALID) << name;
		ASSERT_EQ(param_set(handle, &value), PX4_OK) << name;
	}

	void writeMissionItems(const std::vector<mission_item_s> &items, dm_item_t dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_0)
	{
		for (size_t i = 0; i < items.size(); ++i) {
			mission_item_s item = items[i];
			ASSERT_TRUE(_dataman_client.writeSync(dataman_id, i, reinterpret_cast<uint8_t *>(&item), sizeof(item)));
		}
	}

	// Stores the items with an empty rally set and publishes their mission state.
	mission_s publishMissionItems(const std::vector<mission_item_s> &items, uint32_t mission_id, int32_t current_seq,
				      int32_t land_index = -1, dm_item_t dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_0)
	{
		writeMissionItems(items, dataman_id);
		mission_stats_entry_s rally_stats{};
		rally_stats.opaque_id = mission_id;
		rally_stats.dataman_id = DM_KEY_SAFE_POINTS_0;
		EXPECT_TRUE(_dataman_client.writeSync(DM_KEY_SAFE_POINTS_STATE, 0,
						      reinterpret_cast<uint8_t *>(&rally_stats), sizeof(rally_stats)));
		mission_s state{};
		state.timestamp = hrt_absolute_time();
		state.current_seq = current_seq;
		state.land_start_index = land_index;
		state.land_index = land_index;
		state.mission_id = mission_id;
		state.safe_points_id = mission_id;
		state.count = items.size();
		state.mission_dataman_id = dataman_id;
		state.fence_dataman_id = DM_KEY_FENCE_POINTS_0;
		state.safepoint_dataman_id = DM_KEY_SAFE_POINTS_0;
		publishMission(state);
		return state;
	}

	void publishMission(const mission_s &mission)
	{
		_mission_pub.publish(mission);
		_mission_state = mission;
	}

	// As commander publishes it: a VTOL reports ROTARY_WING in both transitions.
	void publishVehicleStatus(bool is_vtol, uint8_t vehicle_type, bool in_transition_to_fw = false,
				  bool in_back_transition = false)
	{
		vehicle_status_s status{};
		status.timestamp = hrt_absolute_time();
		status.is_vtol = is_vtol;
		status.vehicle_type = vehicle_type;
		status.in_transition_mode = in_transition_to_fw || in_back_transition;
		status.in_transition_to_fw = in_transition_to_fw;
		status.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
		_vehicle_status_pub.publish(status);
		_vehicle_status = status;
	}

	// The fence of this mission is loaded, as after an upload.
	void publishFenceReady(const mission_s &mission)
	{
		geofence_status_s fence_status{};
		fence_status.timestamp = hrt_absolute_time();
		fence_status.geofence_id = mission.geofence_id;
		fence_status.status = geofence_status_s::GF_STATUS_READY;
		_fence_status_pub.publish(fence_status);
	}

	void publishNavState(uint8_t nav_state)
	{
		_vehicle_status.timestamp = hrt_absolute_time();

		if (_vehicle_status.nav_state != nav_state) {
			_vehicle_status.nav_state_timestamp = _vehicle_status.timestamp;
		}

		_vehicle_status.nav_state = nav_state;
		_vehicle_status_pub.publish(_vehicle_status);
		*_navigator.get_vstatus() = _vehicle_status;
	}

	void publishLandDetected(bool landed)
	{
		vehicle_land_detected_s land_detected{};
		land_detected.timestamp = hrt_absolute_time();
		land_detected.landed = landed;
		_land_detected_pub.publish(land_detected);
		_land_detected = land_detected;
	}

	void publishGlobalPosition(const mission_route::Position &position)
	{
		vehicle_global_position_s global_position{};
		global_position.timestamp = hrt_absolute_time();
		global_position.lat = position.lat;
		global_position.lon = position.lon;
		global_position.alt = position.alt;
		_vehicle_global_position_pub.publish(global_position);
		_global_position = global_position;
	}

	void publishLocalPosition(float heading_rad = 0.f, float vx = 0.f, float vy = 0.f)
	{
		vehicle_local_position_s local_position{};
		local_position.timestamp = hrt_absolute_time();
		local_position.xy_valid = true;
		local_position.v_xy_valid = true;
		local_position.z_valid = true;
		local_position.heading = heading_rad;
		local_position.heading_good_for_control = true;
		local_position.vx = vx;
		local_position.vy = vy;
		_vehicle_local_position_pub.publish(local_position);
		_local_position = local_position;
	}

	void publishHomePosition(const mission_route::Position &position)
	{
		home_position_s home_position{};
		home_position.timestamp = hrt_absolute_time();
		home_position.valid_hpos = true;
		home_position.valid_alt = true;
		home_position.lat = position.lat;
		home_position.lon = position.lon;
		home_position.alt = position.alt;
		_home_position_pub.publish(home_position);
		_home_position = home_position;
	}

	void primeNavigatorState()
	{
		*_navigator.get_vstatus() = _vehicle_status;
		*_navigator.get_land_detected() = _land_detected;
		*_navigator.get_global_position() = _global_position;
		*_navigator.get_local_position() = _local_position;
		*_navigator.get_home_position() = _home_position;
	}

	void markMissionResultValid()
	{
		*_navigator.get_mission_result() = mission_result_s{};
		_navigator.get_mission_result()->valid = true;
		_navigator.get_mission_result()->mission_id = _mission_state.mission_id;
		_navigator.get_mission_result()->geofence_id = _mission_state.geofence_id;
		_navigator.get_mission_result()->home_position_counter = _home_position.update_count;
	}

	void updateRouteCacheUntilReady(const mission_s &mission)
	{
		MissionRouteCache &route_cache = _navigator.get_mission_route_cache();
		ASSERT_TRUE(MissionRouteCacheTestPeer::runCacheUntil(route_cache, mission,
				[&] { return route_cache.missionItemsReady(mission) && route_cache.safePointsReady(); }))
				<< "MissionRouteCache did not become ready within the deterministic cache driver timeout";
	}

	// Drive Navigator's active Mission cycles until a pending join finds a route.
	void waitForJoin(MissionTestPeer &mission)
	{
		const hrt_abstime start = hrt_absolute_time();

		while (!mission.joinPositionForTest().valid() && hrt_elapsed_time(&start) < 3_s) {
			mission.run(true);
			px4_usleep(10000);
		}

		ASSERT_TRUE(mission.joinPositionForTest().valid());
	}

	// Publishes the mission, fills the route cache with it and lets Mission read it while inactive.
	mission_s loadMission(MissionTestPeer &mission, const std::vector<mission_item_s> &items, uint32_t mission_id,
			      int32_t current_seq, int32_t land_index = -1)
	{
		const mission_s state = publishMissionItems(items, mission_id, current_seq, land_index);
		updateRouteCacheUntilReady(state);
		mission.on_inactive();
		markMissionResultValid();
		return state;
	}

	// Activates the mission at item 1, flies it to pause_index and pauses with the vehicle at resume_position.
	void pauseMission(MissionTestPeer &mission, const std::vector<mission_item_s> &items, int32_t pause_index,
			  const mission_route::Position &resume_position)
	{
		publishAirborneMulticopter(makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 0.f, kAlt));
		loadMission(mission, items, 71, 1);
		activateWithoutJoin(mission);

		for (int step = 0; (step < 20) && (mission.currentSequenceForTest() < pause_index); ++step) {
			reachCurrentItem(mission);
		}

		ASSERT_EQ(mission.currentSequenceForTest(), pause_index);
		pauseAt(mission, resume_position);
	}

	// Pauses Mission and moves the vehicle to position, ready for the next activation.
	void pauseAt(MissionTestPeer &mission, const mission_route::Position &position)
	{
		mission.on_inactivation();
		publishGlobalPosition(position);
		primeNavigatorState();
		mission.on_inactive();
		markMissionResultValid();
	}

	// A loop around Home: the first leg starts 300 m away, the last leg ends at Home.
	static std::vector<mission_item_s> loopAroundHome()
	{
		return {
			makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 300.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 300.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		};
	}

	// Out on 0, 1, 2 and back 20 m east on the last three items. The loop adds a DO_JUMP at 3 that flies 1, 2 once more.
	static std::vector<mission_item_s> outAndBackLanes(bool with_loop = false)
	{
		std::vector<mission_item_s> items{
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 20.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 20.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 20.f, kAlt),
		};

		if (with_loop) {
			items.insert(items.begin() + 3, makeDoJump(1, 1, 0));
		}

		return items;
	}

	void publishAirborneVehicle(uint8_t vehicle_type, const mission_route::Position &position,
				    const mission_route::Position &home, bool is_vtol = false, bool in_transition_to_fw = false)
	{
		publishVehicleStatus(is_vtol, vehicle_type, in_transition_to_fw);
		publishLandDetected(false);
		publishGlobalPosition(position);
		publishLocalPosition(0.f, 15.f, 0.f);
		publishHomePosition(home);
		primeNavigatorState();
	}

	void publishAirborneMulticopter(const mission_route::Position &position,
					const mission_route::Position &home = makePositionFromOffset(kBaseLat, kBaseLon, -50.f, 0.f, kAlt))
	{
		publishAirborneVehicle(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, position, home);
		// The multicopter takeoff state machine reports flight once airborne
		_navigator.get_takeoff_status()->takeoff_state = takeoff_status_s::TAKEOFF_STATE_FLIGHT;
	}

	// An airborne fixed-wing at position, with Home 60 m below the missions of the tests.
	void publishAirborneFixedWing(const mission_route::Position &position)
	{
		publishAirborneVehicle(vehicle_status_s::VEHICLE_TYPE_FIXED_WING, position,
				       makePositionFromOffset(kBaseLat, kBaseLon, -50.f, 0.f, kAlt - 60.f));
	}

	// An airborne VTOL at position, with Home as for a fixed-wing. It reports ROTARY_WING in hover and in both transitions.
	void publishAirborneVtol(const mission_route::Position &position, uint8_t vehicle_type, bool in_transition_to_fw = false)
	{
		publishAirborneVehicle(vehicle_type, position, makePositionFromOffset(kBaseLat, kBaseLon, -50.f, 0.f, kAlt - 60.f),
				       true, in_transition_to_fw);
		_navigator.get_takeoff_status()->takeoff_state = takeoff_status_s::TAKEOFF_STATE_FLIGHT;
	}

	void publishArmed(bool armed)
	{
		_vehicle_status.timestamp = hrt_absolute_time();
		_vehicle_status.arming_state = armed ? vehicle_status_s::ARMING_STATE_ARMED : vehicle_status_s::ARMING_STATE_DISARMED;
		_vehicle_status_pub.publish(_vehicle_status);
		*_navigator.get_vstatus() = _vehicle_status;
	}

	// Flies the vehicle onto the published setpoint until Mission reports the current item reached.
	void reachCurrentItem(MissionTestPeer &mission)
	{
		const int32_t index = mission.currentSequenceForTest();

		for (int cycle = 0; (cycle < 10) && (_navigator.get_mission_result()->seq_reached != index); ++cycle) {
			const position_setpoint_s &setpoint = _navigator.get_position_setpoint_triplet()->current;

			if (mission_item_contains_position(mission.currentMissionItemForTest()) && setpoint.valid) {
				publishGlobalPosition({setpoint.lat, setpoint.lon, setpoint.alt});
				primeNavigatorState();
			}

			mission.on_active();
		}

		ASSERT_EQ(_navigator.get_mission_result()->seq_reached, index);
	}

	// Flies the vehicle onto the published setpoint until Mission leaves the current work item.
	void reachWorkItem(MissionTestPeer &mission)
	{
		const MissionTestPeer::WorkItemType work_item = mission.workItemTypeForTest();

		for (int cycle = 0; (cycle < 10) && (mission.workItemTypeForTest() == work_item); ++cycle) {
			const position_setpoint_s &setpoint = _navigator.get_position_setpoint_triplet()->current;
			publishGlobalPosition({setpoint.lat, setpoint.lon, setpoint.alt});
			primeNavigatorState();
			mission.on_active();
		}

		ASSERT_NE(mission.workItemTypeForTest(), work_item);
	}

	// Activates Mission at its current item without a join, as a setup step. MIS_ROUTE_JOIN is restored after.
	void activateWithoutJoin(MissionTestPeer &mission)
	{
		int32_t route_join = 0;
		ASSERT_EQ(param_get(param_find("MIS_ROUTE_JOIN"), &route_join), PX4_OK);
		setIntParam("MIS_ROUTE_JOIN", 0);
		mission.refreshParametersForTest();
		mission.on_activation();
		setIntParam("MIS_ROUTE_JOIN", route_join);
		mission.refreshParametersForTest();
	}

	// Reaches the current item, then pauses on the way to the next one at resume_position.
	void startReachAndPause(MissionTestPeer &mission, const mission_route::Position &resume_position)
	{
		activateWithoutJoin(mission);
		reachCurrentItem(mission);
		pauseAt(mission, resume_position);
	}

	mission_s _mission_state{};
	MissionBaseTestNavigator _navigator{};
	DatamanClient _dataman_client{};
	uORB::Publication<mission_s> _mission_pub{ORB_ID(mission)};
	uORB::Publication<vehicle_status_s> _vehicle_status_pub{ORB_ID(vehicle_status)};
	uORB::Publication<vehicle_land_detected_s> _land_detected_pub{ORB_ID(vehicle_land_detected)};
	uORB::Publication<vehicle_global_position_s> _vehicle_global_position_pub{ORB_ID(vehicle_global_position)};
	uORB::Publication<vehicle_local_position_s> _vehicle_local_position_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<home_position_s> _home_position_pub{ORB_ID(home_position)};
	uORB::Publication<geofence_status_s> _fence_status_pub{ORB_ID(geofence_status)};

	vehicle_status_s _vehicle_status{};
	vehicle_land_detected_s _land_detected{};
	vehicle_global_position_s _global_position{};
	vehicle_local_position_s _local_position{};
	home_position_s _home_position{};
};

TEST_F(MissionRouteJoinTest, HoldsUntilTheCurrentMissionAndFenceAreReady)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	MissionTestPeer mission(&_navigator);

	// A 3-waypoint DO_JUMP loop plus a landing item, moved east_m to the east.
	const auto loop_mission = [](float east_m) {
		return std::vector<mission_item_s> {
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, east_m, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, east_m, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 300.f + east_m, kAlt),
			makeDoJump(0, 2, 2),
			makeLandItemFromOffset(kBaseLat, kBaseLon, 200.f, east_m, kAlt - 10.f),
		};
	};

	const mission_s mission_state = publishMissionItems(loop_mission(0.f), 21, 0, 4);
	const mission_route::Position near_wp2 = makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 290.f, kAlt);
	publishAirborneMulticopter(near_wp2, makePositionFromOffset(kBaseLat, kBaseLon, -200.f, 0.f, kAlt));
	mission.on_inactive();
	navigator_test::EventRecorder events;

	// Start at WP0 without a join, so nothing is planned while the cache loads. Reach it and pause near WP2.
	startReachAndPause(mission, near_wp2);
	EXPECT_FALSE(events.sent(events::ID("mission_route_rejoin_unavailable")));

	// Resume while the cache is loading.
	mission.run(true);
	const auto &triplet = *_navigator.get_position_setpoint_triplet();
	ASSERT_TRUE(triplet.current.valid);
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	EXPECT_FALSE(triplet.next.valid);
	EXPECT_EQ(mission.currentSequenceForTest(), 1);
	EXPECT_FALSE(_navigator.get_mission_result()->finished);
	// The hold is reported only if the first timed retry fails.
	EXPECT_FALSE(events.sent(events::ID("mission_route_rejoin_unavailable")));

	// A position update during braking keeps the original stopping point and current item.
	const position_setpoint_s hold = triplet.current;
	publishGlobalPosition(makePositionFromOffset(kBaseLat, kBaseLon, 95.f, 270.f, kAlt + 2.f));
	primeNavigatorState();
	mission.run(true);
	EXPECT_DOUBLE_EQ(triplet.current.lat, hold.lat);
	EXPECT_DOUBLE_EQ(triplet.current.lon, hold.lon);
	EXPECT_FLOAT_EQ(triplet.current.alt, hold.alt);
	EXPECT_EQ(mission.currentSequenceForTest(), 1);
	EXPECT_FALSE(events.sent(events::ID("mission_route_rejoin_unavailable")));

	// A landed report keeps the hold, also once the cache is ready: Mission joins only in the air.
	publishLandDetected(true);
	primeNavigatorState();
	updateRouteCacheUntilReady(mission_state);
	mission.run(true);
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	EXPECT_EQ(mission.currentSequenceForTest(), 1);

	publishLandDetected(false);
	primeNavigatorState();
	mission.run(true); // The first airborne cycle with the cached mission can already join.
	EXPECT_FALSE(events.sent(events::ID("mission_route_rejoin_unavailable")));
	EXPECT_EQ(mission.currentSequenceForTest(), 2);
	EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);

	// Resume with an old cache, leave Mission during the hold, then resume again while the fence reloads.
	mission.run(false);
	publishMissionItems(loop_mission(50.f), 22, 1, 4);
	mission.run(false);
	markMissionResultValid();
	mission.run(true);
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	EXPECT_EQ(mission.currentSequenceForTest(), 1);
	EXPECT_FALSE(events.sent(events::ID("mission_route_rejoin_unavailable")));

	// A pilot selection changes the current item, a jump-counter reset keeps it; both keep the hold setpoint.
	const hrt_abstime hold_time = triplet.current.timestamp;
	ASSERT_TRUE(mission.set_current_mission_index(2));
	EXPECT_EQ(mission.currentSequenceForTest(), 2);
	EXPECT_EQ(_navigator.get_mission_result()->seq_current, 2);
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	ASSERT_TRUE(mission.set_current_mission_index(-1, true));
	EXPECT_EQ(_navigator.get_mission_result()->seq_current, 2);
	EXPECT_EQ(triplet.current.timestamp, hold_time);
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);

	// A replacement upload while Mission is active changes the current item but must not send the vehicle to WP0.
	const mission_s replacement = publishMissionItems(loop_mission(75.f), 23, 0, 4, DM_KEY_WAYPOINTS_OFFBOARD_1);
	mission.run(true);
	EXPECT_EQ(mission.currentSequenceForTest(), 0);
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	EXPECT_FALSE(triplet.next.valid);
	mission.run(false);
	updateRouteCacheUntilReady(replacement);
	_navigator.get_geofence().updateFence();
	mission.run(true);
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	EXPECT_EQ(mission.currentSequenceForTest(), 0);
	EXPECT_FALSE(events.sent(events::ID("mission_route_rejoin_unavailable")));

	waitForFence();
	// The mission announces a newer fence while the previous one still reports ready and the mission verdict is valid.
	mission_s new_fence = replacement;
	++new_fence.geofence_id;
	new_fence.timestamp = hrt_absolute_time();
	publishMission(new_fence);
	px4_usleep(2_s); // Let the timed retry fail while only the outdated fence is loaded.
	mission.run(true);
	ASSERT_TRUE(_navigator.get_mission_result()->valid);
	EXPECT_NE(_navigator.get_mission_result()->geofence_id, new_fence.geofence_id);
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	EXPECT_EQ(mission.currentSequenceForTest(), 0);
	EXPECT_TRUE(events.sent(events::ID("mission_route_rejoin_unavailable")));

	// Selecting Mission again forces a feasibility check while that same, outdated fence is still ready.
	mission.run(false);
	mission.run(true);
	EXPECT_NE(_navigator.get_mission_result()->geofence_id, new_fence.geofence_id);
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	EXPECT_EQ(mission.currentSequenceForTest(), 0);
	EXPECT_FALSE(events.sent(events::ID("mission_route_rejoin_unavailable")));

	loadStoredFence(0, new_fence.geofence_id);
	mission.run(true); // The matching fence and feasibility verdict are now available.
	EXPECT_EQ(_navigator.get_mission_result()->geofence_id, new_fence.geofence_id);
	EXPECT_EQ(mission.currentSequenceForTest(), 2);
	EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
}

TEST_F(MissionRouteJoinTest, RejectedMissionEndsTheWaitBeforeTheNextRetry)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	MissionTestPeer mission(&_navigator);
	publishAirborneMulticopter(makePositionFromOffset(kBaseLat, kBaseLon, 5.f, 150.f, kAlt));
	auto items = loopAroundHome();
	publishMissionItems(items, 27, 1);
	mission.run(false);
	mission.run(true);
	ASSERT_TRUE(_navigator.get_mission_result()->valid);
	ASSERT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_WAIT_FOR_ROUTE);

	// The current waypoint still exists, but a later DO_JUMP targets an item outside the replacement mission.
	items.push_back(makeDoJump(99, 1));
	const mission_s replacement = publishMissionItems(items, 28, 1, -1, DM_KEY_WAYPOINTS_OFFBOARD_1);
	mission.run(true);

	const auto &result = *_navigator.get_mission_result();
	ASSERT_EQ(result.mission_id, replacement.mission_id);
	ASSERT_FALSE(result.valid);
	ASSERT_TRUE(mission.plannedItemValidForTest());
	EXPECT_EQ(mission.currentSequenceForTest(), 1);
	EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_DEFAULT);
	EXPECT_TRUE(result.finished);
	EXPECT_FALSE(mission.joinPositionForTest().valid());
	EXPECT_EQ(_navigator.get_position_setpoint_triplet()->current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
}

TEST_F(MissionRouteJoinTest, DisablingJoinWhileWaitingResumesAtTheSelectedItem)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	MissionTestPeer mission(&_navigator);
	// Beside the last leg, a smart join would select item 3.
	publishAirborneMulticopter(makePositionFromOffset(kBaseLat, kBaseLon, 5.f, 150.f, kAlt));
	const auto items = loopAroundHome();
	const mission_s state = publishMissionItems(items, 26, 0);
	mission.run(false);
	mission.run(true);
	ASSERT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_WAIT_FOR_ROUTE);

	setIntParam("MIS_ROUTE_JOIN", 0);
	mission.refreshParametersForTest();
	updateRouteCacheUntilReady(state);
	mission.run(true);

	EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_DEFAULT);
	EXPECT_FALSE(mission.joinPositionForTest().valid());
	EXPECT_EQ(mission.currentSequenceForTest(), 0);
	const auto &target = _navigator.get_position_setpoint_triplet()->current;
	ASSERT_EQ(target.type, position_setpoint_s::SETPOINT_TYPE_POSITION);
	EXPECT_DOUBLE_EQ(target.lat, items[0].lat);
	EXPECT_DOUBLE_EQ(target.lon, items[0].lon);
}

TEST_F(MissionRouteJoinTest, BlockedJoinHoldsUntilTheVehicleHasAClearPath)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	MissionTestPeer mission(&_navigator);
	const auto position = [](float north, float east) {
		return makePositionFromOffset(kBaseLat, kBaseLon, north, east, kAlt);
	};
	publishAirborneMulticopter(position(0.f, 0.f), position(0.f, 200.f));

	// The mission stays 200 m east of the vehicle. An exclusion circle halfway between them blocks the join.
	const auto centre = position(0.f, 100.f);
	mission_fence_point_s circle{};
	circle.nav_cmd = NAV_CMD_FENCE_CIRCLE_EXCLUSION;
	circle.frame = navigator_mission_item_s::FRAME_GLOBAL;
	circle.lat = centre.lat;
	circle.lon = centre.lon;
	circle.circle_radius = 50.f;
	ASSERT_TRUE(_dataman_client.writeSync(DM_KEY_FENCE_POINTS_0, 0, reinterpret_cast<uint8_t *>(&circle), sizeof(circle)));
	loadStoredFence(1);
	mission_item_s land_start{};
	land_start.nav_cmd = NAV_CMD_DO_LAND_START;
	mission_s state = publishMissionItems({
		land_start,
		makePositionItemFromOffset(kBaseLat, kBaseLon, -40.f, 200.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 40.f, 200.f, kAlt - 10.f),
	}, 24, 2, 2);
	state.land_start_index = 0;
	publishMission(state);
	updateRouteCacheUntilReady(state);
	mission.run(false);
	markMissionResultValid();
	mission.run(true);

	ASSERT_TRUE(_navigator.get_mission_result()->valid);
	const auto &triplet = *_navigator.get_position_setpoint_triplet();
	ASSERT_TRUE(triplet.current.valid);
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	EXPECT_FALSE(triplet.next.valid);
	EXPECT_EQ(mission.currentSequenceForTest(), 2);
	EXPECT_FALSE(mission.joinPositionForTest().valid());
	// Return must be able to take over: the current item is LAND, but Mission is holding outside the landing pattern.
	EXPECT_FALSE(mission.isLanding());

	// A reloaded fence is ready for path checks, but its exclusion circle still blocks this join.
	_navigator.get_geofence().updateFence();
	mission.run(true);
	waitForFence();
	mission.run(true);
	EXPECT_FALSE(mission.joinPositionForTest().valid());

	// The same mission and fence allow a join from the other side of the circle on the next retry.
	publishGlobalPosition(position(20.f, 180.f));
	primeNavigatorState();
	mission.run(true);
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	waitForJoin(mission);
	EXPECT_EQ(mission.currentSequenceForTest(), 2);
	EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
	const auto expected = position(20.f, 200.f);
	EXPECT_LT(get_distance_to_next_waypoint(triplet.current.lat, triplet.current.lon, expected.lat, expected.lon), 1.f);
	// The vehicle is still flying to the branch-in point, so Return can still take over.
	EXPECT_FALSE(mission.isLanding());
	reachWorkItem(mission);
	EXPECT_TRUE(mission.isLanding());
}

TEST_F(MissionRouteJoinTest, AirborneMissionWithOneWaypointHoldsWithoutARouteLeg)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	MissionTestPeer mission(&_navigator);
	publishAirborneMulticopter(makePositionFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt));
	loadMission(mission, {makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt)}, 25, 0);
	mission.run(true);

	ASSERT_TRUE(_navigator.get_mission_result()->valid);
	EXPECT_FALSE(_navigator.get_mission_result()->finished);
	EXPECT_EQ(mission.currentSequenceForTest(), 0);
	const auto &triplet = *_navigator.get_position_setpoint_triplet();
	ASSERT_TRUE(triplet.current.valid);
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	EXPECT_FALSE(triplet.next.valid);

	// During the same wait the land detector reports touchdown, then flight 10 m lower. The hold point stays, as in Hold
	// mode, so the vehicle climbs back.
	const position_setpoint_s hold = triplet.current;
	const auto expect_hold = [&] {
		ASSERT_TRUE(triplet.current.valid);
		EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
		EXPECT_DOUBLE_EQ(triplet.current.lat, hold.lat);
		EXPECT_DOUBLE_EQ(triplet.current.lon, hold.lon);
		EXPECT_FLOAT_EQ(triplet.current.alt, hold.alt);
		EXPECT_FALSE(triplet.next.valid);
	};
	publishLandDetected(true);
	primeNavigatorState();
	mission.run(true);
	expect_hold();

	publishLandDetected(false);
	publishGlobalPosition(makePositionFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt - 10.f));
	publishLocalPosition();
	primeNavigatorState();
	mission.run(true);
	expect_hold();
	EXPECT_EQ(mission.currentSequenceForTest(), 0);

	// Clearing the mission ends the wait immediately, even while the fence reloads.
	ASSERT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_WAIT_FOR_ROUTE);
	_navigator.get_geofence().updateFence();
	publishMissionItems({}, 0, 0);
	mission.run(true);
	EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_DEFAULT);
	EXPECT_TRUE(_navigator.get_mission_result()->finished);
	EXPECT_FALSE(mission.joinPositionForTest().valid());
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
}

// Leaving a loop ends its jump edge, so a later join does not go back to the loop.
TEST_F(MissionRouteJoinTest, LeavingTheLoopEndsItsJumpEdge)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	MissionTestPeer mission(&_navigator);
	publishAirborneMulticopter(makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt));
	loadMission(mission, outAndBackLanes(true), 951, 1);
	activateWithoutJoin(mission);

	// Following the loop back to item 1 anchors its jump.
	reachCurrentItem(mission);
	reachCurrentItem(mission);
	ASSERT_EQ(mission.currentSequenceForTest(), 1);
	ASSERT_EQ(mission.jumpAnchorForTest().jump_item_index, 3);

	// The vehicle leaves the loop onto the return lane.
	for (int reached = 0; reached < 3; ++reached) {
		reachCurrentItem(mission);
	}

	ASSERT_EQ(mission.currentSequenceForTest(), 5);
	EXPECT_TRUE(mission.jumpAnchorForTest().empty());

	// A resume beside the return lane joins that lane, not the loop edge.
	pauseAt(mission, makePositionFromOffset(kBaseLat, kBaseLon, 150.f, 12.f, kAlt));
	mission.on_activation();

	EXPECT_EQ(mission.currentSequenceForTest(), 5);
	ASSERT_TRUE(mission.joinPositionForTest().valid());
	float north = NAN;
	float east = NAN;
	get_vector_to_next_waypoint(kBaseLat, kBaseLon, mission.joinPositionForTest().lat,
				    mission.joinPositionForTest().lon, &north, &east);
	EXPECT_NEAR(east, 20.f, 1.f);
}

// The jump edge lasts through the commands at the jump target until its position.
TEST_F(MissionRouteJoinTest, JumpEdgeLastsUntilTheTargetPosition)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	MissionTestPeer mission(&_navigator);
	// The loop jumps back to the camera trigger at 1, before its position at 2.
	const std::vector<mission_item_s> items{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makeCameraTriggerItem(10.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt),
		makeDoJump(1, 2, 0),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 100.f, kAlt),
	};
	publishAirborneMulticopter(makePositionFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt));
	loadMission(mission, items, 954, 0);
	activateWithoutJoin(mission);

	// Items 0 to 3, then the jump back to the camera trigger and on to its position.
	for (int reached = 0; reached < 5; ++reached) {
		reachCurrentItem(mission);
	}

	ASSERT_EQ(mission.currentSequenceForTest(), 2);
	EXPECT_EQ(mission.jumpAnchorForTest().jump_item_index, 4);
}

TEST_F(MissionRouteJoinTest, FinishedMissionHoldsWithoutJoin)
{
	// A mission finished in the air holds when Mission is selected again, as without the join.
	setIntParam("MIS_ROUTE_JOIN", 1);
	MissionTestPeer mission(&_navigator);
	const std::vector<mission_item_s> items{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt),
	};
	publishAirborneMulticopter(makePositionFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt));
	loadMission(mission, items, 53, 3);
	activateWithoutJoin(mission);

	// The last item is reached: the mission is finished.
	reachCurrentItem(mission);
	ASSERT_FALSE(mission.plannedItemValidForTest());
	ASSERT_TRUE(_navigator.get_mission_result()->finished);

	// Mission is selected again from beside the first leg.
	mission.on_inactivation();
	publishGlobalPosition(makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 10.f, kAlt));
	primeNavigatorState();
	mission.run(false);
	mission.run(true);

	EXPECT_EQ(mission.currentSequenceForTest(), 3);
	EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_DEFAULT);
	EXPECT_FALSE(mission.joinPositionForTest().valid());
	EXPECT_FALSE(mission.plannedItemValidForTest());

	// Select the finished mission during a fence reload. The completed check must not restart it.
	mission.run(false);
	_navigator.get_geofence().updateFence();
	mission.run(true);
	const auto &triplet = *_navigator.get_position_setpoint_triplet();
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	waitForFence();
	px4_usleep(2_s);
	mission.run(true);
	EXPECT_TRUE(_navigator.get_mission_result()->finished);
	EXPECT_FALSE(mission.plannedItemValidForTest());
	EXPECT_FALSE(mission.joinPositionForTest().valid());
	EXPECT_EQ(mission.currentSequenceForTest(), 3);
	EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	EXPECT_FALSE(triplet.next.valid);
}

// More than NAV_MC_ALT_RAD below the branch-in point, the join climbs in place first, as Mission does before a higher
// item. It climbs only to the branch-in altitude, on this ascending leg 10 m: the rest is climbed along the leg. Less
// far below or from above, it flies straight to the branch-in point, without a descent in place. The joined item is
// the next setpoint of the branch-in waypoint, so a multicopter does not stop there.
TEST_F(MissionRouteJoinTest, JoinClimbsInPlaceToTheBranchInAltitude)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	const std::vector<mission_item_s> items{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt + 40.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt + 40.f),
	};
	const position_setpoint_triplet_s &triplet = *_navigator.get_position_setpoint_triplet();
	uint32_t mission_id = 61;

	struct Row {
		float above_branch_in_m;
		bool climbs;
	};

	// 5 m below, 0.5 m below (inside NAV_MC_ALT_RAD, 0.8 m) and 20 m above the branch-in point.
	for (const Row &row : {Row{-5.f, true}, Row{-0.5f, false}, Row{20.f, false}}) {
		SCOPED_TRACE(row.above_branch_in_m);
		MissionTestPeer mission(&_navigator);
		const mission_route::Position beside_leg = makePositionFromOffset(kBaseLat, kBaseLon, 150.f, 10.f,
				kAlt + 10.f + row.above_branch_in_m);
		publishAirborneMulticopter(beside_leg);
		loadMission(mission, items, ++mission_id, 1);
		startReachAndPause(mission, beside_leg);

		mission.on_activation();

		ASSERT_EQ(mission.currentSequenceForTest(), 2);
		const mission_route::Position join = mission.joinPositionForTest();
		ASSERT_TRUE(join.valid());
		EXPECT_NEAR(join.alt, kAlt + 10.f, 1.f);

		if (row.climbs) {
			// 1. Climb at the current position, with the branch-in waypoint next.
			ASSERT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_CLIMB);
			const mission_item_s &climb = mission.currentMissionItemForTest();
			EXPECT_EQ(climb.nav_cmd, NAV_CMD_LOITER_TO_ALT);
			EXPECT_DOUBLE_EQ(climb.lat, beside_leg.lat);
			EXPECT_DOUBLE_EQ(climb.lon, beside_leg.lon);
			EXPECT_FLOAT_EQ(climb.altitude, join.alt);
			EXPECT_DOUBLE_EQ(triplet.current.lat, beside_leg.lat);
			ASSERT_TRUE(triplet.next.valid);
			EXPECT_DOUBLE_EQ(triplet.next.lat, join.lat);
			EXPECT_DOUBLE_EQ(triplet.next.lon, join.lon);
			EXPECT_FLOAT_EQ(triplet.next.alt, join.alt);
			reachWorkItem(mission);
		}

		// 2. The branch-in waypoint, with the joined item next.
		ASSERT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
		EXPECT_DOUBLE_EQ(triplet.current.lat, join.lat);
		EXPECT_DOUBLE_EQ(triplet.current.lon, join.lon);
		EXPECT_FLOAT_EQ(triplet.current.alt, join.alt);
		ASSERT_TRUE(triplet.next.valid);
		EXPECT_DOUBLE_EQ(triplet.next.lat, items[2].lat);
		EXPECT_DOUBLE_EQ(triplet.next.lon, items[2].lon);
		EXPECT_FLOAT_EQ(triplet.next.alt, items[2].altitude);
		reachWorkItem(mission);

		// 3. The joined item at its own altitude. Neither the climb nor the branch-in point reports an item reached.
		EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_DEFAULT);
		EXPECT_FALSE(mission.joinPositionForTest().valid());
		EXPECT_EQ(mission.currentSequenceForTest(), 2);
		EXPECT_DOUBLE_EQ(triplet.current.lat, items[2].lat);
		EXPECT_FLOAT_EQ(triplet.current.alt, items[2].altitude);
		EXPECT_EQ(triplet.current.type, position_setpoint_s::SETPOINT_TYPE_POSITION);
		EXPECT_EQ(_navigator.get_mission_result()->seq_reached, -1);
	}
}

// Every airborne start joins: the first one after an upload, also from a later leg, and one after a pause before
// any item was reached. A start on the ground keeps the current item. After a landing and a disarm, the airborne
// start of the next flight restarts the finished mission and joins it again, without a second restart after the join.
TEST_F(MissionRouteJoinTest, EveryAirborneStartJoinsButNotAGroundStart)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	MissionTestPeer mission(&_navigator);
	// Taken off in Position mode, 5 m beside the last leg.
	const mission_route::Position beside_last_leg = makePositionFromOffset(kBaseLat, kBaseLon, 5.f, 150.f, kAlt);
	publishAirborneMulticopter(beside_last_leg, makePositionFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt));
	loadMission(mission, loopAroundHome(), 54, 0);
	navigator_test::EventRecorder events;

	mission.on_activation();
	EXPECT_EQ(mission.currentSequenceForTest(), 3);
	EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
	EXPECT_TRUE(mission.joinPositionForTest().valid());
	EXPECT_FALSE(events.sent(events::ID("mission_route_rejoin_unavailable")));

	// Landed, then Mission starts on the ground.
	mission.on_inactivation();
	publishLandDetected(true);
	primeNavigatorState();
	mission.on_inactive();
	mission.on_activation();
	EXPECT_EQ(mission.currentSequenceForTest(), 3);
	EXPECT_NE(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_WAIT_FOR_ROUTE);
	EXPECT_FALSE(mission.joinPositionForTest().valid());

	// Paused before reaching the item, then resumed after a manual takeoff.
	mission.on_inactivation();
	publishLandDetected(false);
	primeNavigatorState();
	mission.on_inactive();
	mission.on_activation();
	EXPECT_EQ(mission.currentSequenceForTest(), 3);
	EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);

	// The last item is reached: the mission is finished.
	reachWorkItem(mission);
	reachCurrentItem(mission);
	ASSERT_FALSE(mission.plannedItemValidForTest());

	// Landed and disarmed while Mission is inactive, then armed and taken off beside the last leg again. Only the
	// restart to item 0 lets the finished mission join, here the last leg again.
	mission.on_inactivation();
	publishLandDetected(true);
	publishArmed(false);
	mission.on_inactive();
	publishArmed(true);
	publishLandDetected(false);
	publishGlobalPosition(beside_last_leg);
	primeNavigatorState();
	mission.on_inactive();
	mission.on_activation();
	EXPECT_EQ(mission.currentSequenceForTest(), 3);
	EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
}

// An item selected while Mission is paused is the current item of the join, like any resume.
TEST_F(MissionRouteJoinTest, ItemSelectedWhilePausedJoins)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	MissionTestPeer mission(&_navigator);
	// Between the lanes, closer to the way back.
	const mission_route::Position between_lanes = makePositionFromOffset(kBaseLat, kBaseLon, 150.f, 12.f, kAlt);
	publishAirborneMulticopter(between_lanes);
	uint32_t mission_id = 77;

	// Item 1 reached, then paused between the lanes.
	const auto start_and_pause = [&]() {
		const mission_s state = loadMission(mission, outAndBackLanes(), ++mission_id, 1);
		startReachAndPause(mission, between_lanes);
		return state;
	};

	// Without a selection, the resume joins the leg it was flying.
	start_and_pause();
	mission.on_activation();
	ASSERT_EQ(mission.currentSequenceForTest(), 2);
	ASSERT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
	mission.on_inactivation();

	// Selecting 4 makes the way back the leg to join. DO_SET_MISSION_CURRENT and MISSION_START select
	// through set_current_mission_index(), MISSION_SET_CURRENT through the mission topic.
	for (const bool from_mission_topic : {false, true}) {
		SCOPED_TRACE(from_mission_topic);
		const mission_s state = start_and_pause();

		if (from_mission_topic) {
			mission_s selected = state;
			selected.timestamp = hrt_absolute_time();
			selected.current_seq = 4;
			publishMission(selected);
			mission.on_inactive();

		} else {
			ASSERT_TRUE(mission.set_current_mission_index(4));
		}

		mission.on_activation();

		EXPECT_EQ(mission.currentSequenceForTest(), 4);
		EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
		mission.on_inactivation();
	}
}

// A selection that arrives in the cycle Mission starts is read before the join is planned. Otherwise the mission
// publish of the join would replace it: the mission topic keeps only its last message.
TEST_F(MissionRouteJoinTest, SelectionInTheActivationCycleIsJoined)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	MissionTestPeer mission(&_navigator);
	const mission_route::Position between_lanes = makePositionFromOffset(kBaseLat, kBaseLon, 150.f, 12.f, kAlt);
	publishAirborneMulticopter(between_lanes);
	const mission_s state = loadMission(mission, outAndBackLanes(), 85, 4);

	// Item 4 reached on the way back, then paused between the lanes. A resume would join the way back at item 4.
	startReachAndPause(mission, between_lanes);
	ASSERT_EQ(mission.currentSequenceForTest(), 5);

	// MISSION_SET_CURRENT(2) arrives in the cycle Mission starts.
	mission_s selected = state;
	selected.timestamp = hrt_absolute_time();
	selected.current_seq = 2;
	publishMission(selected);

	mission.on_activation();
	EXPECT_EQ(mission.currentSequenceForTest(), 2);
	EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);

	// Still the selected item one cycle later.
	mission.on_active();
	EXPECT_EQ(mission.currentSequenceForTest(), 2);
	EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
}

// A selection while Mission is active flies to the item directly: it cancels a pending join and ends the jump edge.
// So does a jump counter reset, which keeps the current item.
TEST_F(MissionRouteJoinTest, SelectionOrCounterResetInFlightCancelsJoin)
{
	const std::vector<mission_item_s> items = outAndBackLanes(true);
	// The joined item, given as its index.
	static constexpr int32_t kJoinedItem{-2};
	uint32_t mission_id = 952;

	// Select item 5. Reset the jump counters at the joined item, given as -1 or as its index.
	for (const int32_t selected : {int32_t{5}, int32_t{-1}, kJoinedItem}) {
		SCOPED_TRACE(selected);
		setIntParam("MIS_ROUTE_JOIN", 0);
		MissionTestPeer mission(&_navigator);
		const mission_s mission_state = publishMissionItems(items, ++mission_id, 1);
		publishAirborneMulticopter(makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt));
		updateRouteCacheUntilReady(mission_state);

		// Run Mission as Navigator does, so that it is active while it handles the selection. Start without a join.
		mission.run(false);
		markMissionResultValid();
		mission.run(true);
		reachCurrentItem(mission);
		reachCurrentItem(mission);
		ASSERT_EQ(mission.jumpAnchorForTest().jump_item_index, 3);

		// Paused beside the jump edge, then resumed with the join on.
		setIntParam("MIS_ROUTE_JOIN", 1);
		mission.refreshParametersForTest();
		mission.run(false);
		publishGlobalPosition(makePositionFromOffset(kBaseLat, kBaseLon, 150.f, -15.f, kAlt));
		primeNavigatorState();
		mission.run(false);
		mission.run(true);
		ASSERT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
		ASSERT_EQ(mission.jumpAnchorForTest().jump_item_index, 3);
		const int32_t joined_index = mission.currentSequenceForTest();

		const bool reset_jump_counters = selected != 5;
		ASSERT_TRUE(mission.set_current_mission_index(selected == kJoinedItem ? joined_index : selected,
				reset_jump_counters));

		const int32_t flown_index = reset_jump_counters ? joined_index : selected;
		EXPECT_EQ(mission.currentSequenceForTest(), flown_index);
		EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_DEFAULT);
		EXPECT_FALSE(mission.joinPositionForTest().valid());
		EXPECT_TRUE(mission.jumpAnchorForTest().empty());
		EXPECT_DOUBLE_EQ(_navigator.get_position_setpoint_triplet()->current.lat, items[flown_index].lat);
		EXPECT_DOUBLE_EQ(_navigator.get_position_setpoint_triplet()->current.lon, items[flown_index].lon);
		mission_item_s stored_jump{};
		ASSERT_TRUE(_dataman_client.readSync(DM_KEY_WAYPOINTS_OFFBOARD_0, 3,
						     reinterpret_cast<uint8_t *>(&stored_jump), sizeof(stored_jump)));
		EXPECT_EQ(stored_jump.do_jump_current_count, reset_jump_counters ? 0 : 1);
	}
}

// With the join, a survey paused while the camera triggers is joined like any mission, not flown back to the previous
// survey waypoint. The camera trigger restarts once the joined item is reached.
TEST_F(MissionRouteJoinTest, PausedCameraSurveyIsJoined)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	MissionTestPeer mission(&_navigator);
	const std::vector<mission_item_s> items{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makeCameraTriggerItem(10.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt),
	};

	// Paused on the survey leg 3-4 while the camera triggers, resumed beside that leg.
	pauseMission(mission, items, 4, makePositionFromOffset(kBaseLat, kBaseLon, 250.f, 10.f, kAlt));
	uORB::Subscription commands{ORB_ID(vehicle_command)};
	vehicle_command_s command{};
	const auto trigger_sent = [&]() {
		bool sent = false;

		while (commands.update(&command)) {
			sent |= command.command == NAV_CMD_DO_SET_CAM_TRIGG_DIST;
		}

		return sent;
	};

	while (commands.update(&command)) {}

	mission.on_activation();

	// Not rewound to item 3: the join flies its branch-in point on leg 3-4.
	EXPECT_EQ(mission.currentSequenceForTest(), 4);
	ASSERT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);

	// No heading alignment of a rewind is pending: facing east, one cycle at the branch-in point flies on to item 4.
	publishGlobalPosition(mission.joinPositionForTest());
	publishLocalPosition(1.5f);
	primeNavigatorState();
	mission.on_active();
	EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_DEFAULT);

	// The camera trigger restarts once item 4 is reached, not before.
	publishLocalPosition();
	reachCurrentItem(mission);
	EXPECT_FALSE(trigger_sent());
	mission.on_active();
	EXPECT_TRUE(trigger_sent());
}

// A resume within the acceptance radius of the landing lands there directly, also when the landing is not the
// paused item. Farther away, the vehicle climbs in place back to the approach altitude and rejoins the route. From a
// branch-in point on the landing leg, it then moves to the landing at that altitude, as after any waypoint.
TEST_F(MissionRouteJoinTest, PausedLandingLandsNearbyOrClimbsBackToTheApproach)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	MissionTestPeer mission(&_navigator);
	uORB::Subscription commands{ORB_ID(vehicle_command)};
	vehicle_command_s command{};
	const float descent_altitude = kAlt + 2.f;
	const float approach_altitude = kAlt + 50.f;
	uint32_t mission_id = 431;

	struct Row {
		const char *name;
		bool paused_descending;
		float before_land_m; // NAN: after a GoTo near the first leg
		bool lands_directly;
		int32_t target_index;
	};

	// NAV_ACC_RAD is 10 m and MIS_MC_SEG_DIST 30 m.
	const Row rows[] {
		{"0 m before LAND", true, 0.f, true, 2},
		{"5 m before LAND", true, 5.f, true, 2},
		{"15 m before LAND", true, 15.f, false, 2},
		{"GoTo near the first leg", true, NAN, false, 1},
		{"50 m before LAND", true, 50.f, false, 2},
		{"5 m before LAND, paused before the approach waypoint", false, 5.f, true, 2},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		auto takeoff = makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, approach_altitude);
		auto land = makeLandItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt);
		land.yaw = NAN;

		const std::vector<mission_item_s> items{
			takeoff, makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, approach_altitude), land
		};
		publishAirborneMulticopter({items[1].lat, items[1].lon, approach_altitude},
					   makePositionFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt));
		publishNavState(vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION);
		loadMission(mission, items, ++mission_id, 1, 2);
		activateWithoutJoin(mission);
		auto &sp = _navigator.get_position_setpoint_triplet()->current;

		if (row.paused_descending) {
			// Fly the approach waypoint and the move to the landing point, then descend.
			reachCurrentItem(mission);
			reachCurrentItem(mission);
			publishGlobalPosition({land.lat, land.lon, descent_altitude});
			primeNavigatorState();
			ASSERT_EQ(sp.type, position_setpoint_s::SETPOINT_TYPE_LAND);
		}

		pauseAt(mission, PX4_ISFINITE(row.before_land_m)
			? makePositionFromOffset(land.lat, land.lon, -row.before_land_m, 0.f, descent_altitude)
			: makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 50.f, descent_altitude));

		while (commands.update(&command)) {}

		mission.on_activation();
		// After the GoTo the nearest leg is the earlier one, and Mission continues from there.
		EXPECT_EQ(mission.currentSequenceForTest(), row.target_index);

		if (row.lands_directly) {
			EXPECT_FALSE(mission.joinPositionForTest().valid());
			EXPECT_EQ(sp.type, position_setpoint_s::SETPOINT_TYPE_LAND);
			EXPECT_DOUBLE_EQ(sp.lat, land.lat);
			EXPECT_DOUBLE_EQ(sp.lon, land.lon);

		} else {
			// Climbs in place back to the approach altitude first.
			ASSERT_TRUE(mission.joinPositionForTest().valid());
			EXPECT_FLOAT_EQ(mission.joinPositionForTest().alt, approach_altitude);
			EXPECT_EQ(mission.currentMissionItemForTest().nav_cmd, NAV_CMD_LOITER_TO_ALT);
			EXPECT_FLOAT_EQ(mission.currentMissionItemForTest().altitude, approach_altitude);
		}

		// At the paused descent altitude the vehicle keeps landing, or keeps climbing.
		for (int i = 0; i < 3; ++i) {
			mission.on_active();
			EXPECT_EQ(mission.workItemTypeForTest(), row.lands_directly ? MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_DEFAULT
				  : MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_CLIMB);
			EXPECT_EQ(sp.type, row.lands_directly ? position_setpoint_s::SETPOINT_TYPE_LAND
				  : position_setpoint_s::SETPOINT_TYPE_LOITER);
			EXPECT_EQ(mission.currentSequenceForTest(), row.target_index);
		}

		if (!row.lands_directly) {
			// Then it flies to the branch-in point at the approach altitude.
			reachWorkItem(mission);
			EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
			EXPECT_EQ(sp.type, position_setpoint_s::SETPOINT_TYPE_POSITION);
			EXPECT_FLOAT_EQ(sp.alt, approach_altitude);

			if (row.target_index == 2) {
				reachWorkItem(mission);
				EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND);
				EXPECT_FLOAT_EQ(sp.alt, approach_altitude);
			}
		}

		while (commands.update(&command)) {
			EXPECT_NE(command.command, vehicle_command_s::VEHICLE_CMD_DO_VTOL_TRANSITION);
		}
	}
}

// A fixed-wing joins the nearest leg like a multicopter, but never inside its landing sequence: there it flies to the
// current item at once, without holding. The sequence starts at DO_LAND_START, or at the LAND item without that marker.
TEST_F(MissionRouteJoinTest, FixedWingJoinsOutsideItsLandingSequence)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	mission_item_s land_start{};
	land_start.nav_cmd = NAV_CMD_DO_LAND_START;
	land_start.autocontinue = true;
	std::vector<mission_item_s> items{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
		land_start,
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 1500.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 0.f, 1500.f, kAlt - 60.f),
	};

	struct Offset {
		float north_m;
		float east_m;
	};

	const Offset beside_first_leg{500.f, 100.f};
	const Offset beside_second_leg{900.f, 700.f};
	const Offset beside_final_approach{300.f, 1400.f};
	const Offset none{NAN, NAN};

	struct Row {
		const char *name;
		int32_t current_item;
		Offset vehicle;
		float altitude;
		Offset branch_in; // none: no join
		int32_t target_index;
		bool land_start_marker;
	};

	const Row rows[] {
		{"first leg", 1, beside_first_leg, kAlt, {500.f, 0.f}, 1, true},
		{"first leg, 20 m too low", 1, beside_first_leg, kAlt - 20.f, {500.f, 0.f}, 1, true},
		{"first leg, landing paused", 4, beside_first_leg, kAlt, {500.f, 0.f}, 1, true},
		{"leg to the landing sequence", 1, beside_second_leg, kAlt, none, 1, true},
		{"final approach", 1, beside_final_approach, kAlt, none, 1, true},
		{"final approach, landing aborted", 2, beside_final_approach, kAlt, none, 3, true},
		{"final approach, landing paused", 4, beside_final_approach, kAlt, none, 4, true},
		{"no marker, second leg", 1, beside_second_leg, kAlt, {1000.f, 700.f}, 3, false},
		{"no marker, final approach", 1, beside_final_approach, kAlt, none, 1, false},
	};

	const position_setpoint_s &setpoint = _navigator.get_position_setpoint_triplet()->current;
	uint32_t mission_id = 500;

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		const bool joins = PX4_ISFINITE(row.branch_in.north_m);
		MissionTestPeer mission(&_navigator);
		publishAirborneFixedWing(makePositionFromOffset(kBaseLat, kBaseLon, row.vehicle.north_m, row.vehicle.east_m, row.altitude));
		items[2] = row.land_start_marker ? land_start : makeCameraTriggerItem(0.f);
		mission_s state = publishMissionItems(items, ++mission_id, row.current_item, 4);
		state.land_start_index = row.land_start_marker ? 2 : 4;
		publishMission(state);
		updateRouteCacheUntilReady(state);
		mission.on_inactive();
		markMissionResultValid();

		mission.on_activation();

		EXPECT_NE(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_WAIT_FOR_ROUTE);
		EXPECT_EQ(mission.joinPositionForTest().valid(), joins);
		EXPECT_EQ(_navigator.get_position_setpoint_triplet()->previous.valid, joins); // only a join needs a line from here

		if (joins) {
			const mission_route::Position branch_in = makePositionFromOffset(kBaseLat, kBaseLon, row.branch_in.north_m,
					row.branch_in.east_m, kAlt);

			if (row.altitude < kAlt) {
				// Climbs on a circle first.
				EXPECT_EQ(setpoint.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
				EXPECT_EQ(mission.currentMissionItemForTest().nav_cmd, NAV_CMD_LOITER_TO_ALT);
				EXPECT_FLOAT_EQ(mission.currentMissionItemForTest().altitude, kAlt);
				reachWorkItem(mission);
			}

			ASSERT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
			EXPECT_LT(get_distance_to_next_waypoint(setpoint.lat, setpoint.lon, branch_in.lat, branch_in.lon), 1.f);
			reachWorkItem(mission);
		}

		if (mission.currentMissionItemForTest().nav_cmd == NAV_CMD_DO_LAND_START) {
			mission.on_active();
		}

		EXPECT_EQ(mission.currentSequenceForTest(), row.target_index);
		EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_DEFAULT);
		EXPECT_EQ(setpoint.type, row.target_index == 4 ? position_setpoint_s::SETPOINT_TYPE_LAND
			  : position_setpoint_s::SETPOINT_TYPE_POSITION);
		EXPECT_DOUBLE_EQ(setpoint.lat, items[row.target_index].lat);
		EXPECT_DOUBLE_EQ(setpoint.lon, items[row.target_index].lon);
	}
}

// NAV_FORCE_VT makes LAND vertical. VTOL_LAND is always vertical, even if the join includes a front transition.
TEST_F(MissionRouteJoinTest, VtolJoinsItsLandingSequenceOnlyToLandVertically)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	static constexpr uint8_t kHover = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	static constexpr uint8_t kForwardFlight = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	// Hover on 0-1, forward flight to the landing on 1-3.
	std::vector<mission_item_s> items{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
		makeVtolTransitionItem(vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 1000.f, 1500.f, kAlt - 60.f),
	};

	struct Row {
		const char *name;
		uint8_t vehicle_type;
		bool in_transition_to_fw;
		bool force_vertical_landing;
		bool joins;
		uint16_t land_cmd{NAV_CMD_LAND};
	};

	const Row rows[] {
		{"forward flight, lands vertically", kForwardFlight, false, true, true},
		{"forward flight", kForwardFlight, false, false, false},
		{"front transition, lands vertically", kHover, true, true, true},
		{"front transition", kHover, true, false, false},
		{"hover, lands vertically", kHover, false, true, true},
		{"hover", kHover, false, false, false},
		{"forward flight, VTOL_LAND", kForwardFlight, false, false, true, NAV_CMD_VTOL_LAND},
		{"front transition, VTOL_LAND", kHover, true, false, true, NAV_CMD_VTOL_LAND},
		{"hover, join starts front transition, VTOL_LAND", kHover, false, false, true, NAV_CMD_VTOL_LAND},
	};

	uint32_t mission_id = 580;

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		setIntParam("NAV_FORCE_VT", row.force_vertical_landing);
		_navigator.updateParams();
		items.back().nav_cmd = row.land_cmd;
		MissionTestPeer mission(&_navigator);
		publishAirborneVtol(makePositionFromOffset(kBaseLat, kBaseLon, 980.f, 700.f, kAlt), row.vehicle_type, row.in_transition_to_fw);
		loadMission(mission, items, ++mission_id, 1, 3);
		mission.on_activation();
		EXPECT_EQ(mission.joinPositionForTest().valid(), row.joins);
		EXPECT_EQ(mission.currentSequenceForTest(), row.joins ? 3 : 1);
	}
}

// An airborne rejoin can select a vertical landing even if the mission still targets takeoff.
TEST_F(MissionRouteJoinTest, AirborneRejoinCanSkipTakeoffAndLand)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	static constexpr uint8_t kHover = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	static constexpr uint8_t kForwardFlight = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;

	struct Row {
		const char *name;
		bool is_vtol;
		uint8_t vehicle_type;
		float north_m; // of Home
		int32_t current_item;
		int32_t first_item;
		float landing_north_m{0.f};
	};

	const Row rows[] {
		{"multicopter, takeoff current", false, kHover, 0.f, 1, 4},
		{"multicopter, command before takeoff", false, kHover, 0.f, 0, 4},
		{"multicopter, GoTo near distant landing", false, kHover, 50000.f, 1, 4, 50000.f},
		{"multicopter, takeoff done", false, kHover, 0.f, 2, 4},
		{"multicopter, beside the leg after takeoff", false, kHover, 800.f, 1, 2},
		{"VTOL in hover, takeoff current", true, kHover, 0.f, 1, 4},
		{"VTOL in hover, command before takeoff", true, kHover, 0.f, 0, 4},
		{"VTOL in hover, GoTo near distant landing", true, kHover, 50000.f, 1, 4, 50000.f},
		{"VTOL in hover, takeoff done", true, kHover, 0.f, 2, 4},
		{"VTOL in hover, beside the leg after takeoff", true, kHover, 800.f, 1, 2},
		{"VTOL in forward flight, takeoff current", true, kForwardFlight, 0.f, 1, 4},
		{"VTOL in forward flight, takeoff done", true, kForwardFlight, 0.f, 2, 4},
		{"fixed-wing, takeoff current", false, kForwardFlight, 0.f, 1, 2},
	};

	uint32_t mission_id = 600;
	const auto home = makePositionFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt - 60.f);

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		MissionTestPeer mission(&_navigator);
		const auto position = makePositionFromOffset(kBaseLat, kBaseLon, row.north_m, 5.f, kAlt - 40.f);
		publishAirborneVehicle(row.vehicle_type, position, home, row.is_vtol);
		_navigator.get_takeoff_status()->takeoff_state = takeoff_status_s::TAKEOFF_STATE_FLIGHT;
		const std::vector<mission_item_s> items{
			makeCameraTriggerItem(0.f),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt, row.is_vtol ? NAV_CMD_VTOL_TAKEOFF : NAV_CMD_TAKEOFF),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 1300.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, row.landing_north_m, 1000.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, row.landing_north_m, 0.f, kAlt - 60.f, row.is_vtol ? NAV_CMD_VTOL_LAND : NAV_CMD_LAND),
		};
		loadMission(mission, items, ++mission_id, row.current_item, 4);
		mission.on_activation();
		EXPECT_EQ(mission.currentSequenceForTest(), row.first_item);
	}
}

// A VTOL flies to the branch-in point in its current flight mode and changes there to the mode of the joined leg. It turns
// towards the joined item before a front transition, and starts a back transition early enough to stop at the point.
TEST_F(MissionRouteJoinTest, VtolChangesToTheFlightModeOfTheJoinedLeg)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	using WorkItem = MissionTestPeer::WorkItemType;
	static constexpr uint8_t kHover = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	static constexpr uint8_t kForwardFlight = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	static constexpr uint8_t kNone = vtol_vehicle_status_s::VEHICLE_VTOL_STATE_UNDEFINED;
	static constexpr uint8_t kToHover = vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC;
	static constexpr uint8_t kToForwardFlight = vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW;

	// Hover north on 0-1, forward flight east on 1-3, hover south to the landing on 3-5.
	const std::vector<mission_item_s> items{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
		makeVtolTransitionItem(kToForwardFlight),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 1000.f, kAlt),
		makeVtolTransitionItem(kToHover),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 0.f, 1000.f, kAlt - 60.f),
	};

	struct Leg {
		int32_t end_item;
		mission_route::Position vehicle;
		mission_route::Position branch_in;
	};

	const Leg hover_leg{1, makePositionFromOffset(kBaseLat, kBaseLon, 500.f, 20.f, kAlt), makePositionFromOffset(kBaseLat, kBaseLon, 500.f, 0.f, kAlt)};
	const Leg end_of_hover_leg{1, makePositionFromOffset(kBaseLat, kBaseLon, 995.f, -20.f, kAlt), makePositionFromOffset(kBaseLat, kBaseLon, 995.f, 0.f, kAlt)};
	const Leg forward_flight_leg{3, makePositionFromOffset(kBaseLat, kBaseLon, 980.f, 500.f, kAlt), makePositionFromOffset(kBaseLat, kBaseLon, 1000.f, 500.f, kAlt)};
	const Leg landing_leg{5, makePositionFromOffset(kBaseLat, kBaseLon, 200.f, 980.f, kAlt), makePositionFromOffset(kBaseLat, kBaseLon, 200.f, 1000.f, kAlt)};

	struct Row {
		const char *name;
		uint8_t vehicle_type;
		bool in_transition_to_fw;
		const Leg &leg;
		uint8_t transition;
	};

	const Row rows[] {
		{"hover, forward-flight leg", kHover, false, forward_flight_leg, kToForwardFlight},
		{"forward flight, hover leg", kForwardFlight, false, hover_leg, kToHover},
		{"forward flight, hover leg to LAND", kForwardFlight, false, landing_leg, kToHover},
		{"hover, hover leg", kHover, false, hover_leg, kNone},
		{"hover, 5 m before the end of a hover leg", kHover, false, end_of_hover_leg, kNone},
		{"forward flight, forward-flight leg", kForwardFlight, false, forward_flight_leg, kNone},
		{"front transition running, forward-flight leg", kHover, true, forward_flight_leg, kNone},
	};

	const position_setpoint_triplet_s &triplet = *_navigator.get_position_setpoint_triplet();
	uORB::Subscription commands{ORB_ID(vehicle_command)};
	vehicle_command_s command{};
	uint32_t mission_id = 540;

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		const mission_route::Position &branch_in = row.leg.branch_in;
		const mission_item_s &joined_item = items[row.leg.end_item];
		MissionTestPeer mission(&_navigator);
		publishAirborneVtol(row.leg.vehicle, row.vehicle_type, row.in_transition_to_fw);
		loadMission(mission, items, ++mission_id, 1, 5);

		while (commands.update(&command)) {}

		mission.on_activation();

		ASSERT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_JOIN_ROUTE);
		EXPECT_EQ(mission.currentSequenceForTest(), row.leg.end_item);
		EXPECT_EQ(mission.currentMissionItemForTest().vtol_back_transition, row.transition == kToHover);
		// In hover it flies to the point, otherwise it follows the line to it, like a fixed-wing.
		EXPECT_EQ(triplet.previous.valid, row.vehicle_type == kForwardFlight || row.in_transition_to_fw);

		// Only the turn for a front transition needs a stop there. Otherwise it flies on to the joined item.
		EXPECT_EQ(triplet.next.valid, row.transition != kToForwardFlight);

		if (triplet.next.valid) {
			EXPECT_DOUBLE_EQ(triplet.next.lat, joined_item.lat);
			EXPECT_DOUBLE_EQ(triplet.next.lon, joined_item.lon);
		}

		if (row.transition == kToForwardFlight) {
			// 5 m before the point it still flies there, although NAV_ACC_RAD is 10 m.
			publishGlobalPosition(makePositionFromOffset(kBaseLat, kBaseLon, 995.f, 500.f, kAlt));
			primeNavigatorState();
			mission.on_active();
			ASSERT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_JOIN_ROUTE);
		}

		reachWorkItem(mission);

		if (row.transition == kToForwardFlight) {
			ASSERT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_ALIGN_HEADING);
			EXPECT_NEAR(triplet.current.yaw, M_PI_2_F, 1e-3f);
			// It turns in place.
			publishLocalPosition(triplet.current.yaw);
			primeNavigatorState();
			mission.on_active();
		}

		if (row.transition != kNone) {
			// The transition starts at the branch-in point.
			ASSERT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_ROUTE_TRANSITION);
			EXPECT_LT(get_distance_to_next_waypoint(triplet.current.lat, triplet.current.lon, branch_in.lat, branch_in.lon), 1.f);
			publishVehicleStatus(true, row.transition == kToForwardFlight ? kForwardFlight : kHover);
			primeNavigatorState();
			mission.on_active();
		}

		// Then it flies along the leg. A landing begins as after any waypoint, with the flight to the point above LAND.
		EXPECT_DOUBLE_EQ(triplet.current.lat, joined_item.lat);
		EXPECT_DOUBLE_EQ(triplet.current.lon, joined_item.lon);

		if (joined_item.nav_cmd == NAV_CMD_LAND) {
			EXPECT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_MOVE_TO_LAND);

		} else {
			EXPECT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_DEFAULT);
			EXPECT_LT(get_distance_to_next_waypoint(triplet.previous.lat, triplet.previous.lon, branch_in.lat, branch_in.lon), 1.f);
		}

		// No step of the join reports the joined item.
		EXPECT_EQ(_navigator.get_mission_result()->seq_reached, -1);
		std::vector<int> transitions;

		while (commands.update(&command)) {
			if (command.command == vehicle_command_s::VEHICLE_CMD_DO_VTOL_TRANSITION) {
				transitions.push_back(static_cast<int>(command.param1));
			}
		}

		EXPECT_EQ(transitions, row.transition == kNone ? std::vector<int> {} : std::vector<int> {row.transition});
	}
}

// A front transition flies straight on, so next to a waypoint the VTOL turns towards the one after it. Then it flies to the
// waypoint, for example to run a delay item there.
TEST_F(MissionRouteJoinTest, VtolTurnsAlongTheRouteNextToAWaypoint)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	using WorkItem = MissionTestPeer::WorkItemType;

	mission_item_s delay{};
	delay.nav_cmd = NAV_CMD_DELAY;
	delay.time_inside = 20.f;
	delay.autocontinue = true;

	// A triangle in forward flight, flown twice: north to 2 with a delay there, east to 4, back to 0.
	const std::vector<mission_item_s> items{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makeVtolTransitionItem(vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
		delay,
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 1000.f, kAlt),
		makeDoJump(0, 1),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 3000.f, kAlt),
	};

	struct Row {
		const char *name;
		int32_t current_item;
		float north_m;
		float east_m;
		int32_t joined_item;
		float heading_deg;
	};

	const Row rows[] {
		{"20 m before the corner: towards the corner", 2, 980.f, 0.f, 2, 0.f},
		{"5 m before the corner: along the next leg", 2, 995.f, 0.f, 2, 90.f},
		{"3 m past the corner, back for the delay: along the leg", 3, 1000.f, 3.f, 2, 90.f},
		{"5 m before the waypoint before the jump: along the jump edge", 4, 1000.f, 995.f, 4, -135.f},
		{"5 m before the last waypoint: towards it", 6, 1000.f, 2995.f, 6, 90.f},
	};

	const position_setpoint_triplet_s &triplet = *_navigator.get_position_setpoint_triplet();
	uint32_t mission_id = 580;

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		const mission_item_s &joined_item = items[row.joined_item];
		MissionTestPeer mission(&_navigator);
		publishAirborneVtol(makePositionFromOffset(kBaseLat, kBaseLon, row.north_m, row.east_m, kAlt),
				    vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
		loadMission(mission, items, ++mission_id, row.current_item);
		mission.on_activation();
		ASSERT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_JOIN_ROUTE);
		ASSERT_EQ(mission.currentSequenceForTest(), row.joined_item);

		reachWorkItem(mission);
		ASSERT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_ALIGN_HEADING);
		EXPECT_NEAR(triplet.current.yaw, math::radians(row.heading_deg), 0.01f);

		publishLocalPosition(triplet.current.yaw);
		primeNavigatorState();
		mission.on_active();
		ASSERT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_ROUTE_TRANSITION);

		publishVehicleStatus(true, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
		primeNavigatorState();
		mission.on_active();
		EXPECT_EQ(mission.currentSequenceForTest(), row.joined_item);
		EXPECT_DOUBLE_EQ(triplet.current.lat, joined_item.lat);
		EXPECT_DOUBLE_EQ(triplet.current.lon, joined_item.lon);
	}
}

// After a quad-chute, also one while the VTOL turns towards the joined item, the join skips its front transition and the
// mission goes on in hover.
TEST_F(MissionRouteJoinTest, VtolJoinSkipsItsFrontTransitionAfterAQuadchute)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	const std::vector<mission_item_s> items{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makeVtolTransitionItem(vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
	};
	uORB::Subscription commands{ORB_ID(vehicle_command)};
	vehicle_command_s command{};
	uint32_t mission_id = 560;

	for (const bool while_turning : {false, true}) {
		SCOPED_TRACE(while_turning);
		MissionTestPeer mission(&_navigator);
		publishAirborneVtol(makePositionFromOffset(kBaseLat, kBaseLon, 500.f, 20.f, kAlt), vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
		loadMission(mission, items, ++mission_id, 2);
		mission.on_activation();

		if (while_turning) {
			reachWorkItem(mission);
			ASSERT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING);
		}

		while (commands.update(&command)) {}

		navigator_test::EventRecorder events;
		_navigator.setFrontTransitionInhibited(true);
		reachWorkItem(mission);

		EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_ROUTE_TRANSITION);
		EXPECT_TRUE(events.sent(events::ID("navigator_front_transition_skipped")));
		reachWorkItem(mission);
		EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_DEFAULT);
		EXPECT_DOUBLE_EQ(_navigator.get_position_setpoint_triplet()->current.lat, items[2].lat);

		while (commands.update(&command)) {
			EXPECT_NE(command.command, vehicle_command_s::VEHICLE_CMD_DO_VTOL_TRANSITION);
		}

		_navigator.setFrontTransitionInhibited(false);
	}
}

// The vehicle flies south, away from the route: a leg 3000 m north, with a vertical landing 100 m farther.
class MissionRouteUTurnStepsTest : public MissionRouteJoinTest
{
protected:
	using WorkItem = MissionTestPeer::WorkItemType;
	static constexpr uint8_t kHover = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
	static constexpr uint8_t kForwardFlight = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;

	void SetUp() override
	{
		MissionRouteJoinTest::SetUp();
		setIntParam("MIS_ROUTE_JOIN", 1);
		_items[2].loiter_exit_xtrack = true; // as in a landing pattern: leaves its own circle on the tangent
	}

	void startAwayFromTheRoute(MissionTestPeer &mission, float north_m, float altitude = kAlt, bool is_vtol = true)
	{
		publishAirborneVtol(makePositionFromOffset(kBaseLat, kBaseLon, north_m, 40.f, altitude), kForwardFlight);
		publishVehicleStatus(is_vtol, kForwardFlight);
		publishLocalPosition(M_PI_F, -15.f, 0.f);
		primeNavigatorState();

		if (is_vtol) {
			loadMission(mission, _items, ++_mission_id, 2, 3);

		} else {
			loadMission(mission, {_items[0], _items[2]}, ++_mission_id, 1);
		}

		mission.run(true);
		ASSERT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_U_TURN);
	}

	// Another place and course, at 15 m/s.
	void flyOn(MissionTestPeer &mission, const mission_route::Position &position, float course)
	{
		publishGlobalPosition(position);
		publishLocalPosition(course, 15.f * cosf(course), 15.f * sinf(course));
		primeNavigatorState();
		mission.run(true);
	}

	static void expectSetpoint(const position_setpoint_s &setpoint, float north_m, float east_m, float altitude = kAlt)
	{
		const mission_route::Position expected = makePositionFromOffset(kBaseLat, kBaseLon, north_m, east_m, altitude);
		EXPECT_TRUE(setpoint.valid);
		EXPECT_LT(get_distance_to_next_waypoint(setpoint.lat, setpoint.lon, expected.lat, expected.lon), 1.f);
		EXPECT_NEAR(setpoint.alt, expected.alt, 0.1f);
	}

	void expectCircle(float north_m, float east_m, float radius_m, bool counter_clockwise)
	{
		expectSetpoint(_triplet.current, north_m, east_m);
		EXPECT_EQ(_triplet.current.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
		EXPECT_FLOAT_EQ(_triplet.current.loiter_radius, radius_m);
		EXPECT_EQ(_triplet.current.loiter_direction_counter_clockwise, counter_clockwise);
	}

	std::vector<mission_item_s> _items{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makeVtolTransitionItem(vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 3000.f, 0.f, kAlt, NAV_CMD_LOITER_TO_ALT),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 3100.f, 0.f, kAlt - 30.f, NAV_CMD_VTOL_LAND),
	};
	uint32_t _mission_id{600};
	const position_setpoint_triplet_s &_triplet{*_navigator.get_position_setpoint_triplet()};
};

// WHY: in forward flight, a vehicle that flies away from the route needs space to turn around.
// WHAT: it first flies a circle ahead, also to climb. It leaves the circle at the altitude of the route, once its course is within
// 45° of the line from the centre to the branch-in point, and follows this line.
TEST_F(MissionRouteUTurnStepsTest, TurnsOnACircle)
{
	// The circle is 96 m ahead. From there, the branch-in point is 96 m north and 40 m west.
	const float exit_course = atan2f(-40.f, 96.f);
	const auto on_circle = [](float altitude) { return makePositionFromOffset(kBaseLat, kBaseLon, 904.f, -40.f, altitude); };

	for (const bool is_vtol : {false, true}) {
		SCOPED_TRACE(is_vtol);
		MissionTestPeer mission(&_navigator);
		navigator_test::EventRecorder events;
		startAwayFromTheRoute(mission, 1000.f, kAlt - 30.f, is_vtol);
		EXPECT_TRUE(events.sent(events::ID("mission_route_u_turn")));
		expectCircle(904.f, 40.f, 80.f, false);
		expectSetpoint(_triplet.next, 1000.f, 0.f);

		flyOn(mission, on_circle(kAlt - 11.f), exit_course);
		EXPECT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_U_TURN);

		for (const float off_course_deg : {46.f, -46.f}) {
			flyOn(mission, on_circle(kAlt), exit_course + math::radians(off_course_deg));
			EXPECT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_U_TURN);
		}

		flyOn(mission, on_circle(kAlt), exit_course + math::radians(44.f));
		ASSERT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_JOIN_ROUTE);
		expectSetpoint(_triplet.previous, 904.f, 40.f);
		expectSetpoint(_triplet.current, 1000.f, 0.f);
		expectSetpoint(_triplet.next, 3000.f, 0.f);

		reachWorkItem(mission);
		EXPECT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_DEFAULT);
		expectSetpoint(_triplet.current, 3000.f, 0.f);
	}
}

// WHY: without space for the circle, a VTOL turns in hover.
// WHAT: it brakes straight ahead, stops where the back transition ends, climbs, turns towards the branch-in point and changes to
// forward flight on the way there. The transition takes it past the point and higher, and it does not turn back.
// If it stops next to the branch-in point, it turns along the route instead.
TEST_F(MissionRouteUTurnStepsTest, VtolTurnsInHover)
{
	setIntParam("MIS_UTURN_TYPE", 1);
	_navigator.setBackTransitionDeceleration(2.f);
	constexpr WorkItem kStop = WorkItem::WORK_ITEM_TYPE_CLIMB;
	constexpr WorkItem kAlign = WorkItem::WORK_ITEM_TYPE_ALIGN_HEADING;
	constexpr WorkItem kTransition = WorkItem::WORK_ITEM_TYPE_ROUTE_TRANSITION;
	constexpr WorkItem kJoin = WorkItem::WORK_ITEM_TYPE_JOIN_ROUTE;

	struct Row {
		const char *name;
		float north_m;
		mission_route::Position stop;
		std::vector<WorkItem> steps;
		float heading_deg;
	};

	const auto stop = [](float north_m, float east_m) { return makePositionFromOffset(kBaseLat, kBaseLon, north_m, east_m, kAlt - 30.f); };
	const Row rows[] {
		{"far from the landing", 1000.f, stop(960.f, 40.f), {kStop, kAlign, kTransition, kJoin}, -45.f},
		{"200 m before the landing", 2900.f, stop(2860.f, 40.f), {kStop, kAlign, kTransition, kJoin}, -45.f},
		{"stops 9 m from the branch-in point", 1000.f, stop(991.f, 0.f), {kStop, kJoin, kAlign, kTransition}, 0.f},
	};

	uORB::Subscription commands{ORB_ID(vehicle_command)};
	std::vector<int> transitions;
	const auto readTransitions = [&]() {
		vehicle_command_s command{};

		while (commands.update(&command)) {
			if (command.command == vehicle_command_s::VEHICLE_CMD_DO_VTOL_TRANSITION) {
				transitions.push_back(static_cast<int>(command.param1));
			}
		}
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		_navigator.get_position_setpoint_triplet()->current.valid = false; // not near the loiter point of the row before
		MissionTestPeer mission(&_navigator);
		readTransitions();
		transitions.clear();
		startAwayFromTheRoute(mission, row.north_m, kAlt - 30.f);
		readTransitions();
		EXPECT_EQ(transitions, std::vector<int>({vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC}));
		// It brakes from 15 m/s with 2 m/s^2.
		expectSetpoint(_triplet.current, row.north_m - 56.f, 40.f);
		publishVehicleStatus(true, kHover, false, true);
		primeNavigatorState();
		mission.run(true);
		EXPECT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_U_TURN);

		publishGlobalPosition(row.stop);
		publishLocalPosition(M_PI_F);
		publishVehicleStatus(true, kHover);
		primeNavigatorState();
		mission.run(true);

		const mission_route::Position past_branch_in = makePositionFromOffset(kBaseLat, kBaseLon, row.north_m + 60.f, -60.f, kAlt + 40.f);

		for (const WorkItem step : row.steps) {
			ASSERT_EQ(mission.workItemTypeForTest(), step);
			mission_route::Position after_step{_triplet.current.lat, _triplet.current.lon, _triplet.current.alt};

			if (step == kStop) {
				EXPECT_LT(get_distance_to_next_waypoint(_triplet.current.lat, _triplet.current.lon, row.stop.lat, row.stop.lon), 1.f);
				EXPECT_FLOAT_EQ(_triplet.current.alt, kAlt);
				EXPECT_FALSE(_triplet.next.valid);

				// It does not turn before it is back within 2 m, for example after a gust.
				double lat{0.0};
				double lon{0.0};
				waypoint_from_heading_and_distance(row.stop.lat, row.stop.lon, 0.f, 3.f, &lat, &lon);
				publishGlobalPosition({lat, lon, kAlt});
				primeNavigatorState();
				mission.run(true);
				EXPECT_EQ(mission.workItemTypeForTest(), kStop);

			} else if (step == kAlign) {
				EXPECT_NEAR(_triplet.current.yaw, math::radians(row.heading_deg), 0.02f);
				publishLocalPosition(_triplet.current.yaw);

			} else if (step == kTransition) {
				publishVehicleStatus(true, kForwardFlight);
				after_step = past_branch_in;

			} else if (_navigator.get_vstatus()->vehicle_type == kForwardFlight) {
				expectSetpoint(_triplet.current, row.north_m, 0.f, kAlt + 40.f);
				after_step = past_branch_in;

			} else {
				expectSetpoint(_triplet.current, row.north_m, 0.f);
			}

			publishGlobalPosition(after_step);
			primeNavigatorState();
			mission.run(true);
		}

		EXPECT_FALSE(mission.joinPositionForTest().valid());
		readTransitions();
		ASSERT_EQ(transitions.size(), 2u);
		EXPECT_EQ(transitions.back(), vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW);
	}
}

// A front transition away from the route changes back to hover first, without turning.
TEST_F(MissionRouteUTurnStepsTest, FrontTransitionStopsBeforeTheTurn)
{
	MissionTestPeer mission(&_navigator);
	publishAirborneVtol(makePositionFromOffset(kBaseLat, kBaseLon, 1000.f, 40.f, kAlt), kHover, true);
	publishLocalPosition(M_PI_F, -15.f, 0.f);
	primeNavigatorState();
	loadMission(mission, _items, ++_mission_id, 2, 3);
	mission.run(true);
	EXPECT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_U_TURN);
	EXPECT_EQ(mission.currentMissionItemForTest().nav_cmd, NAV_CMD_DO_VTOL_TRANSITION);
	EXPECT_FLOAT_EQ(mission.currentMissionItemForTest().params[0], vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC);
}

// A quad-chute ends the circle at once: the VTOL hovers to the branch-in point, not to the centre of the circle.
TEST_F(MissionRouteUTurnStepsTest, QuadchuteEndsTheCircle)
{
	MissionTestPeer mission(&_navigator);
	startAwayFromTheRoute(mission, 1000.f, kAlt - 30.f);
	publishVehicleStatus(true, kHover);
	primeNavigatorState();
	mission.run(true);
	EXPECT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_JOIN_ROUTE);
	expectSetpoint(_triplet.current, 1000.f, 0.f);
}

// WHY: the turn is one step of the join, so whatever keeps or ends the join does the same with the turn.
// WHAT: a new mission check starts the same turn again. After a pause, the vehicle stays on the circle of the pause, here a larger,
// counter-clockwise one. Another item ends the turn.
TEST_F(MissionRouteUTurnStepsTest, TurnGoesOnAfterACheckAndAPause)
{
	MissionTestPeer mission(&_navigator);
	startAwayFromTheRoute(mission, 1000.f);
	flyOn(mission, makePositionFromOffset(kBaseLat, kBaseLon, 904.f, 120.f, kAlt), math::radians(135.f));
	publishFenceReady(_mission_state);
	mission.requestFeasibilityCheckForTest();
	mission.run(true);
	EXPECT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_U_TURN);
	expectCircle(904.f, 40.f, 80.f, false);

	mission.run(false);
	position_setpoint_s &hold = _navigator.get_position_setpoint_triplet()->current;
	const mission_route::Position hold_center = makePositionFromOffset(kBaseLat, kBaseLon, 904.f, 220.f, kAlt);
	hold.lat = hold_center.lat;
	hold.lon = hold_center.lon;
	hold.loiter_radius = 100.f;
	hold.loiter_direction_counter_clockwise = true;
	mission.run(true);
	EXPECT_EQ(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_U_TURN);
	expectCircle(904.f, 220.f, 100.f, true);

	ASSERT_TRUE(mission.set_current_mission_index(3));
	EXPECT_EQ(mission.currentSequenceForTest(), 3);
	EXPECT_NE(mission.workItemTypeForTest(), WorkItem::WORK_ITEM_TYPE_U_TURN);
	EXPECT_FALSE(mission.joinPositionForTest().valid());
}

// WHY: at high speed, the first lap around a Hold point is wide. In SIH at 29 m/s it went to 264 m from the centre, with a radius of 150 m.
// WHAT: up to twice the radius from the centre, the vehicle is on this circle and stays on it. Farther away, or on the way to a waypoint,
// it flies a new one ahead.
TEST_F(MissionRouteUTurnStepsTest, StaysOnTheCircleInAWideFirstLap)
{
	struct Row {
		float from_center_m;
		uint8_t type;
		bool stays;
	};

	for (const Row &row : {
		     Row{158.f, position_setpoint_s::SETPOINT_TYPE_LOITER, true},
		     Row{162.f, position_setpoint_s::SETPOINT_TYPE_LOITER, false},
		     Row{100.f, position_setpoint_s::SETPOINT_TYPE_POSITION, false}
	     }) {
		SCOPED_TRACE(row.from_center_m);
		position_setpoint_s &hold = _navigator.get_position_setpoint_triplet()->current;
		const mission_route::Position center = makePositionFromOffset(kBaseLat, kBaseLon, 1000.f + row.from_center_m, 40.f, kAlt);
		hold = {};
		hold.valid = true;
		hold.type = row.type;
		hold.lat = center.lat;
		hold.lon = center.lon;
		hold.alt = center.alt;
		hold.loiter_radius = 80.f;

		MissionTestPeer mission(&_navigator);
		startAwayFromTheRoute(mission, 1000.f);
		expectCircle(row.stays ? 1000.f + row.from_center_m : 904.f, 40.f, 80.f, false);
	}
}

// A fixed-wing that does not join leaves the hold for its current item as soon as the route cache is loaded: beside its
// final approach, and in a mission with a terrain-relative waypoint, whose altitude the planner does not know.
TEST_F(MissionRouteJoinTest, FixedWingThatDoesNotJoinLeavesTheHold)
{
	struct Row {
		const char *name;
		float north_m;
		float east_m;
		uint8_t first_waypoint_frame;
	};
	constexpr Row rows[] {
		{"beside the final approach", 300.f, 1400.f, navigator_mission_item_s::FRAME_GLOBAL},
		{"terrain-relative waypoint", 500.f, 100.f, navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT},
	};
	setIntParam("MIS_ROUTE_JOIN", 1);
	uint32_t mission_id = 540;

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		std::vector<mission_item_s> items{
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 1500.f, kAlt),
			makeLandItemFromOffset(kBaseLat, kBaseLon, 0.f, 1500.f, kAlt - 60.f),
		};
		items[0].frame = row.first_waypoint_frame;
		MissionTestPeer mission(&_navigator);
		publishAirborneFixedWing(makePositionFromOffset(kBaseLat, kBaseLon, row.north_m, row.east_m, kAlt));
		const mission_s state = publishMissionItems(items, ++mission_id, 1, 3);
		mission.on_inactive();
		markMissionResultValid();
		mission.on_activation();
		ASSERT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_WAIT_FOR_ROUTE);

		updateRouteCacheUntilReady(state);
		mission.on_active();

		EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_DEFAULT);
		EXPECT_FALSE(mission.joinPositionForTest().valid());
		EXPECT_EQ(mission.currentSequenceForTest(), 1);
		const position_setpoint_s &setpoint = _navigator.get_position_setpoint_triplet()->current;
		EXPECT_DOUBLE_EQ(setpoint.lat, items[1].lat);
		EXPECT_DOUBLE_EQ(setpoint.lon, items[1].lon);
	}
}

// Mission started during a takeoff does not join: a multicopter still ramps up, for example on a moving deck, or a
// fixed-wing still climbs out in Takeoff mode and would circle near the ground.
TEST_F(MissionRouteJoinTest, JoinsOnlyAfterTheTakeoff)
{
	struct Row {
		const char *name;
		uint8_t vehicle_type;
		bool takeoff_completed;
		int32_t target_index;
		uint8_t setpoint_type;
	};
	constexpr Row rows[] {
		{"multicopter ramps up", vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, false, 0, position_setpoint_s::SETPOINT_TYPE_TAKEOFF},
		{"fixed-wing climbs out", vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false, 1, position_setpoint_s::SETPOINT_TYPE_POSITION},
		{"fixed-wing after its climbout", vehicle_status_s::VEHICLE_TYPE_FIXED_WING, true, 1, position_setpoint_s::SETPOINT_TYPE_LOITER},
	};
	setIntParam("MIS_ROUTE_JOIN", 1);
	const std::vector<mission_item_s> items{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 1000.f, kAlt),
	};
	uORB::Publication<fixed_wing_takeoff_status_s> takeoff_status_pub{ORB_ID(fixed_wing_takeoff_status)};
	const mission_route::Position position = makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt - 40.f);
	const mission_route::Position home = makePositionFromOffset(kBaseLat, kBaseLon, -50.f, 0.f, kAlt - 60.f);
	uint32_t mission_id = 520;

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		MissionTestPeer mission(&_navigator);
		publishAirborneVehicle(row.vehicle_type, position, home);
		loadMission(mission, items, ++mission_id, 0);
		position_setpoint_triplet_s &triplet = *_navigator.get_position_setpoint_triplet();
		triplet.timestamp = hrt_absolute_time();
		triplet.current.type = position_setpoint_s::SETPOINT_TYPE_TAKEOFF;
		triplet.current.valid = true;
		_navigator.get_takeoff_status()->takeoff_state = row.takeoff_completed ? takeoff_status_s::TAKEOFF_STATE_FLIGHT
				: takeoff_status_s::TAKEOFF_STATE_RAMPUP;
		fixed_wing_takeoff_status_s takeoff_status{};
		takeoff_status.climbout_completed = row.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING || row.takeoff_completed;
		takeoff_status.timestamp = triplet.timestamp + 1;
		takeoff_status_pub.publish(takeoff_status);

		mission.on_activation();

		EXPECT_EQ(mission.joinPositionForTest().valid(), row.takeoff_completed);
		EXPECT_EQ(mission.currentSequenceForTest(), row.target_index);
		EXPECT_EQ(triplet.current.type, row.setpoint_type);
	}
}

// A feasibility check during the join, for example after a fence upload, keeps the join. A check during the climb
// before the branch-in point still climbs to the branch-in altitude, not to the altitude of the item.
TEST_F(MissionRouteJoinTest, FeasibilityRefreshKeepsJoin)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	// The leg to item 2 climbs 40 m, so its branch-in point beside the vehicle lies 10 m above item 1.
	const std::vector<mission_item_s> items{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt + 40.f),
	};
	uint32_t mission_id = 301;

	for (const bool climbing : {false, true}) {
		SCOPED_TRACE(climbing ? "during the climb" : "during the branch-in waypoint");
		MissionTestPeer mission(&_navigator);
		const mission_route::Position beside_leg = makePositionFromOffset(kBaseLat, kBaseLon, 150.f, 40.f,
				climbing ? kAlt - 20.f : kAlt + 10.f);
		publishAirborneMulticopter(beside_leg);
		const mission_s mission_state = loadMission(mission, items, ++mission_id, 0);
		startReachAndPause(mission, beside_leg);

		// run() makes isActive() true, as for the feasibility refresh in flight.
		mission.run(true);
		const MissionTestPeer::WorkItemType work_item = climbing ? MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_CLIMB
				: MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE;
		ASSERT_EQ(mission.workItemTypeForTest(), work_item);
		ASSERT_EQ(mission.currentSequenceForTest(), 2);
		const mission_item_s flown = mission.currentMissionItemForTest();

		publishFenceReady(mission_state);
		mission.requestFeasibilityCheckForTest();

		mission.run(true);

		EXPECT_EQ(mission.workItemTypeForTest(), work_item);
		EXPECT_EQ(mission.currentSequenceForTest(), 2);
		EXPECT_DOUBLE_EQ(mission.currentMissionItemForTest().lat, flown.lat);
		EXPECT_DOUBLE_EQ(mission.currentMissionItemForTest().lon, flown.lon);
		EXPECT_FLOAT_EQ(mission.currentMissionItemForTest().altitude, flown.altitude);
		EXPECT_NEAR(flown.altitude, kAlt + 10.f, 1.f);
	}
}

// WHY: a fixed-wing that passes beside a point and turns back to it can circle around it for good, so it follows a line to
// the branch-in point.
// WHAT: a geofence upload sets the branch-in point again, here with a new speed, and then the first waypoint is at the same
// place. Both keep the line. Passing the point 39 m beside it reaches both.
TEST_F(MissionRouteJoinTest, FixedWingFollowsOneLineToTheBranchInPoint)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	const std::vector<mission_item_s> items{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
	};
	const mission_route::Position start = makePositionFromOffset(kBaseLat, kBaseLon, 1060.f, 40.f, kAlt);
	const position_setpoint_triplet_s &triplet = *_navigator.get_position_setpoint_triplet();
	MissionTestPeer mission(&_navigator);
	publishAirborneFixedWing(start);
	const mission_s state = loadMission(mission, items, 520, 1);

	const auto expectLineFromStart = [&](MissionTestPeer::WorkItemType work_item) {
		EXPECT_EQ(mission.workItemTypeForTest(), work_item);
		EXPECT_LT(get_distance_to_next_waypoint(triplet.current.lat, triplet.current.lon, items[1].lat, items[1].lon), 1.f);
		EXPECT_DOUBLE_EQ(triplet.previous.lat, start.lat);
		EXPECT_DOUBLE_EQ(triplet.previous.lon, start.lon);
	};

	mission.run(true);
	expectLineFromStart(MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);

	_navigator.set_cruising_speed(20.f);
	publishFenceReady(state);
	mission.requestFeasibilityCheckForTest();
	mission.run(true);
	expectLineFromStart(MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
	EXPECT_FLOAT_EQ(triplet.current.cruising_speed, 20.f);

	publishGlobalPosition(makePositionFromOffset(kBaseLat, kBaseLon, 975.f, -30.f, kAlt));
	primeNavigatorState();
	mission.run(true);
	expectLineFromStart(MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_DEFAULT);

	mission.run(true);
	EXPECT_EQ(_navigator.get_mission_result()->seq_reached, 1);
}

TEST_F(MissionRouteJoinTest, ExhaustedJumpRejoinResumesNominalExecutionWithoutAnotherRepeat)
{
	setIntParam("MIS_ROUTE_JOIN", 1);
	MissionTestPeer mission(&_navigator);
	const std::vector<mission_item_s> items{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 200.f, kAlt),
		makeDoJump(0, 3, 2),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 400.f, 200.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 500.f, 200.f, kAlt - 20.f),
	};
	const mission_route::Position on_loop_edge = makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt);
	publishAirborneMulticopter(on_loop_edge, makePositionFromOffset(kBaseLat, kBaseLon, -50.f, 0.f, kAlt - 20.f));
	loadMission(mission, items, 41, 2, 5);

	// Paused before reaching waypoint 2, the vehicle has not taken the jump. A resume on the loop edge joins it with
	// the jump edge from the plan, and flies the repeat that is left from the jump target.
	activateWithoutJoin(mission);
	pauseAt(mission, on_loop_edge);
	mission.on_activation();
	EXPECT_EQ(mission.currentSequenceForTest(), 0);
	EXPECT_EQ(mission.jumpAnchorForTest().jump_item_index, 3);
	mission.on_inactivation();
	ASSERT_TRUE(mission.set_current_mission_index(2));

	// Reaching waypoint 2 follows the last repeat back to item 0; paused on that loop edge.
	startReachAndPause(mission, on_loop_edge);
	ASSERT_EQ(mission.currentSequenceForTest(), 0);
	ASSERT_EQ(mission.jumpAnchorForTest().jump_item_index, 3);

	mission.on_activation();

	ASSERT_EQ(mission.currentSequenceForTest(), 2);
	ASSERT_TRUE(mission.joinPositionForTest().valid());
	ASSERT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);

	reachWorkItem(mission);

	EXPECT_EQ(mission.currentSequenceForTest(), 2);
	EXPECT_EQ(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_DEFAULT);
	EXPECT_EQ(_navigator.get_mission_result()->seq_reached, -1);
	EXPECT_DOUBLE_EQ(_navigator.get_position_setpoint_triplet()->current.lat, items[2].lat);

	reachCurrentItem(mission);

	EXPECT_EQ(mission.currentSequenceForTest(), 4);
	EXPECT_EQ(_navigator.get_mission_result()->seq_reached, 2);
	EXPECT_DOUBLE_EQ(_navigator.get_position_setpoint_triplet()->current.lat, items[4].lat);
	mission_item_s exhausted_jump{};
	ASSERT_TRUE(_dataman_client.readSync(DM_KEY_WAYPOINTS_OFFBOARD_0, 3,
					     reinterpret_cast<uint8_t *>(&exhausted_jump), sizeof(exhausted_jump)));
	EXPECT_EQ(exhausted_jump.do_jump_current_count, 3);
}

// A vehicle without the join, as commander publishes it: a VTOL reports ROTARY_WING in hover. The gate reads only
// the vehicle type. The rover also flies with MIS_ROUTE_JOIN on; the other rows have it off.
struct UntouchedVehicle {
	const char *name;
	bool is_vtol;
	uint8_t vehicle_type;
	bool also_with_join_param;
};

// Row names instead of raw bytes in failure messages.
static void PrintTo(const UntouchedVehicle &vehicle, std::ostream *os)
{
	*os << vehicle.name;
}

class MissionRouteJoinUntouchedTest : public MissionRouteJoinTest, public ::testing::WithParamInterface<UntouchedVehicle>
{
protected:
	// The mission index, the work item and the published triplet.
	std::string snapshot(const MissionTestPeer &mission)
	{
		const position_setpoint_triplet_s &triplet = *_navigator.get_position_setpoint_triplet();
		std::string line = "seq " + std::to_string(mission.currentSequenceForTest())
				   + " work " + std::to_string(static_cast<int>(mission.workItemTypeForTest()));

		for (const position_setpoint_s *setpoint : {&triplet.previous, &triplet.current, &triplet.next}) {
			char text[128];
			snprintf(text, sizeof(text), " | %d %d %.7f %.7f %.2f %.3f", setpoint->valid, setpoint->type, setpoint->lat,
				 setpoint->lon, static_cast<double>(setpoint->alt), static_cast<double>(setpoint->yaw));
			line += text;
		}

		return line;
	}

	// Flies items 1 to 4, follows the loop back to 3, pauses beside the first leg and resumes there.
	// With the camera on, the paused item is selected again before the resume.
	void flyPauseAndResume(bool join, bool camera_and_reselect, uint32_t mission_id, std::vector<std::string> &trace)
	{
		const UntouchedVehicle &vehicle = GetParam();

		// Off is the default.
		if (join) {
			setIntParam("MIS_ROUTE_JOIN", 1);

		} else {
			param_reset(param_find("MIS_ROUTE_JOIN"));
		}

		MissionTestPeer mission(&_navigator);
		const std::vector<mission_item_s> items{
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
			makeCameraTriggerItem(camera_and_reselect ? 10.f : 0.f),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt),
			makeDoJump(3, 1, 0),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt),
		};
		publishVehicleStatus(vehicle.is_vtol, vehicle.vehicle_type);
		publishLandDetected(false);
		publishGlobalPosition(makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt));
		publishLocalPosition();
		publishHomePosition(makePositionFromOffset(kBaseLat, kBaseLon, -50.f, 0.f, kAlt));
		primeNavigatorState();
		loadMission(mission, items, mission_id, 1);
		navigator_test::EventRecorder rejoin_events;
		navigator_test::EventRecorder unavailable_events;

		const auto record = [&]() {
			EXPECT_NE(mission.workItemTypeForTest(), MissionTestPeer::WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
			trace.push_back(snapshot(mission));
		};

		ASSERT_TRUE(mission.set_current_mission_index(1));
		mission.on_activation();
		record();

		// Reaching item 4 follows the loop back to item 3.
		for (const int32_t index : {1, 2, 3, 4}) {
			ASSERT_EQ(mission.currentSequenceForTest(), index);
			reachCurrentItem(mission);
			record();
		}

		ASSERT_EQ(mission.currentSequenceForTest(), 3);

		// Pause on the loop edge, then resume beside the first leg, where a multicopter would join.
		pauseAt(mission, makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 10.f, kAlt));

		if (camera_and_reselect) {
			ASSERT_TRUE(mission.set_current_mission_index(3));
			mission.on_inactive();
		}

		mission.on_activation();
		record();

		// Without the camera, Mission resumes at the paused item; with it, at the position item before it.
		EXPECT_EQ(mission.currentSequenceForTest(), camera_and_reselect ? 1 : 3);

		for (int cycle = 0; cycle < 3; ++cycle) {
			mission.on_active();
			record();
		}

		EXPECT_FALSE(rejoin_events.sent(events::ID("mission_route_rejoin")));
		EXPECT_FALSE(unavailable_events.sent(events::ID("mission_route_rejoin_unavailable")));
	}

	// Selections, uploads and a restart, run through NavigatorMode::run() so that isActive() is real.
	// The expected indices are main's for the same steps.
	void flyMainPath(uint32_t mission_id)
	{
		const UntouchedVehicle &vehicle = GetParam();
		setIntParam("MIS_ROUTE_JOIN", vehicle.also_with_join_param ? 1 : 0);
		MissionTestPeer mission(&_navigator);
		const auto lane = [](float east_m) {
			std::vector<mission_item_s> items;
			items.reserve(4);

			for (int index = 0; index < 4; ++index) {
				items.push_back(makePositionItemFromOffset(kBaseLat, kBaseLon, index * 100.f, east_m, kAlt));
			}

			return items;
		};
		const auto select = [&](int32_t seq) {
			mission_s selected = _mission_state;
			selected.timestamp = hrt_absolute_time();
			selected.current_seq = seq;
			publishMission(selected);
		};

		// The first mission while the route cache holds no mission: no join and no warning.
		publishMissionItems(lane(0.f), mission_id, 0);
		publishVehicleStatus(vehicle.is_vtol, vehicle.vehicle_type);
		publishNavState(vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER);
		publishLandDetected(false);
		publishGlobalPosition(makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 10.f, kAlt));
		publishLocalPosition();
		publishHomePosition(makePositionFromOffset(kBaseLat, kBaseLon, -50.f, 0.f, kAlt));
		primeNavigatorState();
		mission.run(false);
		markMissionResultValid();
		navigator_test::EventRecorder unavailable_events;
		publishNavState(vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION);
		mission.run(true);
		EXPECT_EQ(mission.currentSequenceForTest(), 0);
		EXPECT_FALSE(unavailable_events.sent(events::ID("mission_route_rejoin_unavailable")));

		// Selecting the current item while active, by MAVLink and by command, does not replan.
		reachCurrentItem(mission);
		mission.run(true);
		const std::string flying = snapshot(mission);
		select(1);
		mission.run(true);
		EXPECT_EQ(snapshot(mission), flying);
		ASSERT_TRUE(mission.set_current_mission_index(1));
		mission.run(true);
		EXPECT_EQ(snapshot(mission), flying);

		// MISSION_SET_CURRENT(3) and DO_SET_MISSION_CURRENT(1) in the same cycle: Mission flies 3.
		select(3);
		ASSERT_TRUE(mission.set_current_mission_index(1));
		mission.run(true);
		EXPECT_EQ(mission.currentSequenceForTest(), 3);

		// An upload while active flies the new mission from its current item.
		publishMissionItems(lane(100.f), mission_id + 1, 2, -1, DM_KEY_WAYPOINTS_OFFBOARD_1);
		mission.run(true);
		EXPECT_EQ(mission.currentSequenceForTest(), 2);

		// Finished, landed and disarmed while paused, then airborne again: Mission restarts at item 0.
		reachCurrentItem(mission);
		reachCurrentItem(mission);
		publishNavState(vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER);
		mission.run(false);
		publishArmed(false);
		publishLandDetected(true);
		primeNavigatorState();
		mission.run(false);
		mission.run(false);
		publishArmed(true);
		publishLandDetected(false);
		primeNavigatorState();
		mission.run(false);
		publishNavState(vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION);
		mission.run(true);
		EXPECT_EQ(mission.currentSequenceForTest(), 0);

		// An upload in the cycle that switches to Mission is read one cycle later.
		reachCurrentItem(mission);
		publishNavState(vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER);
		mission.run(false);
		mission.run(false);
		publishMissionItems(lane(200.f), mission_id + 2, 3);
		publishNavState(vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION);
		mission.run(true);
		EXPECT_EQ(mission.currentSequenceForTest(), 1);
		mission.run(true);
		EXPECT_EQ(mission.currentSequenceForTest(), 3);
	}
};

// Vehicles without the join run Mission as on boards without the mission cache.
TEST_P(MissionRouteJoinUntouchedTest, MissionRunsAsWithoutTheJoin)
{
	uint32_t mission_id = 300;

	for (const bool camera_and_reselect : {false, true}) {
		SCOPED_TRACE(camera_and_reselect ? "camera on, paused item selected again" : "plain resume");
		std::vector<std::string> without_join;
		flyPauseAndResume(false, camera_and_reselect, ++mission_id, without_join);

		if (GetParam().also_with_join_param) {
			std::vector<std::string> with_join;
			flyPauseAndResume(true, camera_and_reselect, ++mission_id, with_join);
			EXPECT_EQ(with_join, without_join);
		}
	}

	SCOPED_TRACE("selections, uploads and a restart");
	flyMainPath(400);
}

static std::string untouchedVehicleName(const ::testing::TestParamInfo<UntouchedVehicle> &row)
{
	return row.param.name;
}

INSTANTIATE_TEST_SUITE_P(Vehicles, MissionRouteJoinUntouchedTest, ::testing::Values(
				 UntouchedVehicle{"FixedWingJoinOff", false, vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false},
				 UntouchedVehicle{"VtolHoverJoinOff", true, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, false},
				 UntouchedVehicle{"VtolForwardFlightJoinOff", true, vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false},
				 UntouchedVehicle{"Rover", false, vehicle_status_s::VEHICLE_TYPE_ROVER, true},
				 UntouchedVehicle{"MulticopterJoinOff", false, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, false}),
			 untouchedVehicleName);
