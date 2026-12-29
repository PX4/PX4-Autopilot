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
 * @file test_RTL_mission_safe_point_follow.cpp
 *
 * Return along the mission route (RTL_TYPE 7): the follower's steps, and when RTL plans.
 * The planner's choice of the goal is tested in test_mission_route_planner.cpp.
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#include <gtest/gtest.h>

#include "navigator.h"
#include "rtl.h"
#include "rtl_mission_safe_point_follow.h"
#include "support/event_recorder.h"
#include "support/mission_route_cache_test_peer.h"
#include "support/mission_route_test_helpers.h"
#include "support/navigator_dataman_test.h"

#include <drivers/drv_hrt.h>
#include <lib/geo/geo.h>
#include <parameters/param.h>
#include <px4_platform_common/events.h>
#include <px4_platform_common/posix.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/home_position.h>
#include <uORB/topics/mission.h>
#include <uORB/topics/mode_completed.h>
#include <uORB/topics/position_controller_landing_status.h>
#include <uORB/topics/rtl_status.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/wind.h>

#include <string>
#include <vector>

/* EVENT
 * @skip-file
 */

static constexpr double kBaseLat = 47.0;
static constexpr double kBaseLon = 8.0;
static constexpr float kHomeAlt = 100.f;
static constexpr float kRouteAlt = 160.f;

static mission_item_s rallyPoint(float north_m, float east_m, float alt = kHomeAlt)
{
	return makeSafePointFromOffset(kBaseLat, kBaseLon, north_m, east_m, alt);
}

// Reads the state of a follower, also of the one RTL creates.
class RtlMissionSafePointFollowTestPeer : public RtlMissionSafePointFollow
{
public:
	using MissionBase::WorkItemType;

	static WorkItemType workItem(const RtlMissionSafePointFollow &follower) { return follower._work_item_type; }
	static const mission_item_s &missionItem(const RtlMissionSafePointFollow &follower) { return follower._mission_item; }
	static int32_t index(const RtlMissionSafePointFollow &follower) { return follower._mission.current_seq; }
	static uint32_t missionId(const RtlMissionSafePointFollow &follower) { return follower._mission.mission_id; }
	static bool isDescending(const RtlMissionSafePointFollow &follower) { return follower.isDescending(); }

	// LAND_DELAY counts real time once its point is reached.
	static void ageWaypointReached(RtlMissionSafePointFollow &follower, float seconds)
	{
		if (follower._time_wp_reached != 0) {
			follower._time_wp_reached -= static_cast<hrt_abstime>(seconds * 1e6f);
		}
	}

	// The current step started this much earlier.
	static void ageStep(RtlMissionSafePointFollow &follower, float seconds)
	{
		if (follower._time_item_started != 0) {
			follower._time_item_started -= static_cast<hrt_abstime>(seconds * 1e6f);
		}
	}
};

using FollowerPeer = RtlMissionSafePointFollowTestPeer;

// Applies changed Navigator parameters, also the geofence's. Navigator's friend for the mission tests.
class MissionBaseTestNavigator : public Navigator
{
public:
	using Navigator::updateParams;
	RTL &rtl() { return _rtl; }
	Mission &mission() { return _mission; }
	MissionReturn &missionReturn() { return _mission_return; }
	RtlMissionSafePointFollow *missionFollower() { return _mission_return._route_follower; }
	using Navigator::selectReturnMode;
	using Navigator::runNavigationModes;
	using Navigator::publish_navigator_status;
	void setFrontTransitionInhibited(bool inhibited) { _front_transition_inhibited = inhibited; }
	void setBackTransitionDeceleration(float deceleration) { _param_back_trans_dec_mss = deceleration; } // no VTOL module in this build
	void setRollLimit(float roll_limit_deg) { _param_fw_r_lim = roll_limit_deg; }
};

class RTLTestPeer : public RTL
{
public:
	explicit RTLTestPeer(Navigator *navigator) : RTL(navigator) {}

	void refreshParametersForTest() { updateParams(); }

	// The inactive evaluation RTL runs every 2 s.
	void evaluateForTest()
	{
		_global_pos_sub.update();
		_vehicle_status_sub.update();
		_mission_sub.update();
		_home_pos_sub.update();
		setRtlTypeAndDestination();
	}

	// The 2 s interval of the inactive evaluation starts now.
	void startEvaluationIntervalForTest() { _destination_check_time = hrt_absolute_time(); }

	// The retry interval without a route starts now, or has passed.
	void startRetryIntervalForTest() { _route_follower->_route_retry_start = hrt_absolute_time(); }
	void expireRetryIntervalForTest() { _route_follower->_route_retry_start = hrt_absolute_time() - 3_s; }
	hrt_abstime retryStartForTest() const { return _route_follower->_route_retry_start; }

	RtlType rtlTypeForTest() const { return _rtl_type; }

	RtlMissionSafePointFollow &follower() { return *_route_follower; }

	static void expireEvaluation(RTL &rtl) { rtl._destination_check_time = hrt_absolute_time() - 3_s; }
	static RtlMissionSafePointFollow *routeFollower(RTL &rtl) { return rtl._route_follower; }
};

namespace
{

enum class Step : uint8_t {
	UTurn, Climb, Join, Route, BranchOff, MoveToLand, MoveToLoiter, Wait, Land, PrecisionLand,
	Align, FrontTransition, BackTransition, TransitionToLand, UTurnInHover, Stop // only a VTOL
};

struct ExpectedStep {
	Step step;
	float north_m;
	float east_m;
	float alt;
	int32_t index; ///< mission index while the step is flown
	bool reports_reached; ///< reaching it reports the index reached
};

const char *stepName(Step step)
{
	switch (step) {
	case Step::UTurn: return "u-turn";

	case Step::Climb: return "climb";

	case Step::Join: return "join";

	case Step::Route: return "route";

	case Step::BranchOff: return "branch-off";

	case Step::MoveToLand: return "move to land";

	case Step::MoveToLoiter: return "move to loiter";

	case Step::Wait: return "wait";

	case Step::Land: return "land";

	case Step::PrecisionLand: return "precision land";

	case Step::Align: return "align";

	case Step::FrontTransition: return "front transition";

	case Step::BackTransition: return "back transition";

	case Step::TransitionToLand: return "transition to land";

	case Step::UTurnInHover: return "u-turn in hover";

	case Step::Stop: return "stop";
	}

	return "?";
}

} // namespace

class RtlRouteTest : public NavigatorDatamanTestBase
{
protected:
	using WorkItemType = FollowerPeer::WorkItemType;

	void SetUp() override
	{
		param_control_autosave(false);
		param_reset_all();

		publishVehicle(false);
		publishLocalPosition();
		publishHomePosition(makePositionFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kHomeAlt));
		publishGlobalPosition(makePositionFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kRouteAlt));

		// The planner checks its legs against the loaded geofence, here an empty one.
		mission_stats_entry_s fence_stats{};
		fence_stats.dataman_id = DM_KEY_FENCE_POINTS_0;
		ASSERT_TRUE(_dataman_client.writeSync(DM_KEY_FENCE_POINTS_STATE, 0, reinterpret_cast<uint8_t *>(&fence_stats),
						      sizeof(fence_stats)));
		_navigator.get_geofence().updateFence();
		loadFence();
	}

	void TearDown() override
	{
		param_reset_all();
		param_control_autosave(true);
	}

	// Waits until the fence is loaded, at most as long as the route cache loads: each lost Dataman request costs 100 ms.
	void loadFence()
	{
		Geofence &fence = _navigator.get_geofence();
		const hrt_abstime timeout = MissionRouteCacheTestPeer::kDefaultCacheTestTimeoutUs;
		const hrt_abstime start_time = hrt_absolute_time();

		while (!fence.isReadyForPathChecks() && hrt_elapsed_time(&start_time) < timeout) {
			fence.run();
			px4_usleep(1000);
		}

		ASSERT_TRUE(fence.isReadyForPathChecks());
	}

	void setParam(const char *name, float value)
	{
		const param_t handle = param_find(name);
		ASSERT_NE(handle, PARAM_INVALID) << name;
		ASSERT_EQ(param_set(handle, &value), PX4_OK) << name;
	}

	void setParam(const char *name, int32_t value)
	{
		const param_t handle = param_find(name);
		ASSERT_NE(handle, PARAM_INVALID) << name;
		ASSERT_EQ(param_set(handle, &value), PX4_OK) << name;
	}

	// Takeoff at Home, a square of three waypoints 60 m above Home, and a landing between Home and the last one.
	// Mission holds 5 s at item 2.
	static std::vector<mission_item_s> squareMission()
	{
		std::vector<mission_item_s> items{
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kRouteAlt, NAV_CMD_TAKEOFF),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kRouteAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 200.f, kRouteAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 200.f, kRouteAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 100.f, kHomeAlt, NAV_CMD_LAND),
		};

		for (mission_item_s &item : items) {
			item.yaw = NAN;
		}

		items[2].time_inside = 5.f;
		return items;
	}

	// The mission and rally points in Dataman and in the route cache, and the mission checked by Mission.
	mission_s loadRoute(const std::vector<mission_item_s> &items, const std::vector<mission_item_s> &rally_points,
			    int32_t current_seq, uint32_t mission_id = 31, dm_item_t dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_0)
	{
		mission_s mission = writeRoute(items, rally_points, current_seq, mission_id, dataman_id);
		loadRouteCache(mission);
		markMissionChecked(mission);
		return mission;
	}

	// Only stores and publishes, as an upload does: the route cache and the mission check follow later.
	mission_s writeRoute(const std::vector<mission_item_s> &items, const std::vector<mission_item_s> &rally_points,
			     int32_t current_seq, uint32_t mission_id = 31, dm_item_t dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_0)
	{
		for (size_t i = 0; i < items.size(); ++i) {
			mission_item_s item = items[i];
			EXPECT_TRUE(_dataman_client.writeSync(dataman_id, i, reinterpret_cast<uint8_t *>(&item), sizeof(item)));
		}

		writeRallyPoints(rally_points, mission_id);

		mission_s mission{};
		mission.timestamp = hrt_absolute_time();
		mission.current_seq = current_seq;
		mission.count = items.size();
		mission.land_start_index = -1;
		mission.land_index = -1;

		for (size_t i = 0; i < items.size(); ++i) {
			if (items[i].nav_cmd == NAV_CMD_DO_LAND_START) {
				mission.land_start_index = i;

			} else if (mission_route::isLandingCmd(items[i].nav_cmd)) {
				mission.land_start_index = mission.land_start_index < 0 ? i : mission.land_start_index;
				mission.land_index = i;
			}
		}

		mission.mission_id = mission_id;
		mission.safe_points_id = mission_id;
		mission.geofence_id = 0;
		mission.mission_dataman_id = dataman_id;
		mission.fence_dataman_id = DM_KEY_FENCE_POINTS_0;
		mission.safepoint_dataman_id = DM_KEY_SAFE_POINTS_0;
		publishMission(mission);
		return mission;
	}

	void writeRallyPoints(const std::vector<mission_item_s> &rally_points, uint32_t safe_points_id)
	{
		for (size_t i = 0; i < rally_points.size(); ++i) {
			mission_item_s item = rally_points[i];
			EXPECT_TRUE(_dataman_client.writeSync(DM_KEY_SAFE_POINTS_0, i, reinterpret_cast<uint8_t *>(&item), sizeof(item)));
		}

		mission_stats_entry_s stats{};
		stats.num_items = rally_points.size();
		stats.opaque_id = safe_points_id;
		stats.dataman_id = DM_KEY_SAFE_POINTS_0;
		EXPECT_TRUE(_dataman_client.writeSync(DM_KEY_SAFE_POINTS_STATE, 0, reinterpret_cast<uint8_t *>(&stats),
						      sizeof(stats)));
	}

	// Also the landing item, which has its own Dataman read: until it is in, rtl_status reports a pending evaluation.
	void loadRouteCache(const mission_s &mission)
	{
		MissionRouteCache &route_cache = _navigator.get_mission_route_cache();
		EXPECT_TRUE(MissionRouteCacheTestPeer::runCacheUntil(route_cache, mission, [&] {
			const bool route_inputs_ready = route_cache.missionItemsReady(mission) && route_cache.safePointsReady();
			return route_inputs_ready && !route_cache.missionLandItemUpdatePending();
		})) << "the route cache did not load";
	}

	void markMissionChecked(const mission_s &mission)
	{
		mission_result_s &result = *_navigator.get_mission_result();
		result = {};
		result.valid = true;
		result.mission_id = mission.mission_id;
		result.geofence_id = mission.geofence_id;
	}

	void publishMission(const mission_s &mission) { _mission_pub.publish(mission); }

	void publishVehicle(bool landed, bool armed = true, uint8_t vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING,
			    bool is_vtol = false)
	{
		vehicle_status_s status{};
		status.timestamp = hrt_absolute_time();
		status.vehicle_type = vehicle_type;
		status.is_vtol = is_vtol;
		status.arming_state = armed ? vehicle_status_s::ARMING_STATE_ARMED : vehicle_status_s::ARMING_STATE_DISARMED;
		status.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_RTL;
		_vehicle_status_pub.publish(status);
		*_navigator.get_vstatus() = status;

		vehicle_land_detected_s land_detected{};
		land_detected.timestamp = hrt_absolute_time();
		land_detected.landed = landed;
		_land_detected_pub.publish(land_detected);
		*_navigator.get_land_detected() = land_detected;
	}

	void publishGlobalPosition(const mission_route::Position &position)
	{
		vehicle_global_position_s global_position{};
		global_position.timestamp = hrt_absolute_time();
		global_position.lat = position.lat;
		global_position.lon = position.lon;
		global_position.alt = position.alt;
		_global_position_pub.publish(global_position);
		*_navigator.get_global_position() = global_position;
	}

	void publishLocalPosition(float velocity_east_m_s = 0.f)
	{
		vehicle_local_position_s local_position{};
		local_position.timestamp = hrt_absolute_time();
		local_position.vy = velocity_east_m_s;
		local_position.xy_valid = true;
		local_position.v_xy_valid = true;
		local_position.z_valid = true;
		local_position.heading_good_for_control = true;
		_local_position_pub.publish(local_position);
		*_navigator.get_local_position() = local_position;
	}

	void publishHomePosition(const mission_route::Position &position)
	{
		home_position_s home{};
		home.timestamp = hrt_absolute_time();
		home.valid_hpos = true;
		home.valid_alt = true;
		home.lat = position.lat;
		home.lon = position.lon;
		home.alt = position.alt;
		_home_pub.publish(home);
		*_navigator.get_home_position() = home;
	}

	void moveTo(float north_m, float east_m, float alt)
	{
		publishGlobalPosition(makePositionFromOffset(kBaseLat, kBaseLon, north_m, east_m, alt));
	}

	const position_setpoint_s &currentSetpoint() { return _navigator.get_position_setpoint_triplet()->current; }

	// Plans on the mission and starts the follower, as RTL does at activation.
	void start(RtlMissionSafePointFollow &follower, const mission_s &mission)
	{
		follower.run(false);
		follower.planRoute(mission);
		ASSERT_TRUE(follower.plan().valid());
		follower.run(true);
	}

	void expectStep(const ExpectedStep &expected, const RtlMissionSafePointFollow &follower, float land_delay = 0.f)
	{
		const mission_item_s &item = FollowerPeer::missionItem(follower);
		WorkItemType work_item{WorkItemType::WORK_ITEM_TYPE_DEFAULT};
		uint16_t nav_cmd{NAV_CMD_WAYPOINT};

		switch (expected.step) {
		case Step::UTurn: work_item = WorkItemType::WORK_ITEM_TYPE_U_TURN; nav_cmd = NAV_CMD_LOITER_TIME_LIMIT; break;

		case Step::UTurnInHover: work_item = WorkItemType::WORK_ITEM_TYPE_U_TURN; nav_cmd = NAV_CMD_DO_VTOL_TRANSITION; break;

		case Step::Stop: work_item = WorkItemType::WORK_ITEM_TYPE_CLIMB; break;

		case Step::Climb: work_item = WorkItemType::WORK_ITEM_TYPE_CLIMB; nav_cmd = NAV_CMD_LOITER_TO_ALT; break;

		case Step::Join: work_item = WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE; break;

		case Step::Route: break;

		case Step::BranchOff: work_item = WorkItemType::WORK_ITEM_TYPE_BRANCH_OFF; break;

		case Step::MoveToLand: work_item = WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND; break;

		case Step::MoveToLoiter: work_item = WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LOITER; nav_cmd = NAV_CMD_LOITER_TIME_LIMIT; break;

		case Step::Wait:
			work_item = WorkItemType::WORK_ITEM_TYPE_LAND_DELAY;
			nav_cmd = land_delay < 0.f ? NAV_CMD_LOITER_UNLIMITED : NAV_CMD_LOITER_TIME_LIMIT;
			break;

		case Step::Land:
		case Step::PrecisionLand:
			work_item = expected.step == Step::Land ? WorkItemType::WORK_ITEM_TYPE_DEFAULT : WorkItemType::WORK_ITEM_TYPE_PRECISION_LAND;
			// The mission landing keeps its LAND item, also for a VTOL that hovers.
			nav_cmd = _navigator.get_vstatus()->is_vtol && follower.plan().branchesOff() ? NAV_CMD_VTOL_LAND : NAV_CMD_LAND;
			break;

		case Step::Align: work_item = WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING; break;

		case Step::FrontTransition:
		case Step::BackTransition:
			work_item = WorkItemType::WORK_ITEM_TYPE_ROUTE_TRANSITION;
			nav_cmd = NAV_CMD_DO_VTOL_TRANSITION;
			break;

		case Step::TransitionToLand:
			work_item = WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND_AFTER_TRANSITION;
			nav_cmd = NAV_CMD_DO_VTOL_TRANSITION;
			break;
		}

		EXPECT_EQ(FollowerPeer::workItem(follower), work_item);
		EXPECT_EQ(item.nav_cmd, nav_cmd);
		EXPECT_EQ(FollowerPeer::index(follower), expected.index);
		float north_m = NAN;
		float east_m = NAN;

		if (nav_cmd == NAV_CMD_DO_VTOL_TRANSITION) {
			// The setpoint stays where the transition starts.
			offsetOf(currentSetpoint().lat, currentSetpoint().lon, north_m, east_m);
			EXPECT_NEAR(currentSetpoint().alt, expected.alt, 0.5f);
			EXPECT_FLOAT_EQ(item.params[0], expected.step == Step::FrontTransition ? kVtolFw : kVtolMc);

		} else {
			offsetOf(item.lat, item.lon, north_m, east_m);
			EXPECT_NEAR(MissionBlock::get_absolute_altitude_for_item(item, kHomeAlt), expected.alt, 0.5f);
		}

		EXPECT_NEAR(north_m, expected.north_m, 1.f);
		EXPECT_NEAR(east_m, expected.east_m, 1.f);

		// Route items are flown through, without their hold time.
		if (expected.step == Step::Route) {
			EXPECT_FLOAT_EQ(item.time_inside, 0.f);
		}
	}

	// Flies onto the current setpoint, or touches down for a landing, until the follower moves on.
	// run_cycle runs the follower, or RTL with it.
	template<typename RunCycle>
	void reachStep(RtlMissionSafePointFollow &follower, RunCycle run_cycle)
	{
		const WorkItemType work_item = FollowerPeer::workItem(follower);
		const int32_t index = FollowerPeer::index(follower);
		const uint16_t nav_cmd = FollowerPeer::missionItem(follower).nav_cmd;
		const uint8_t vehicle_type = _navigator.get_vstatus()->vehicle_type;

		for (int cycle = 0; cycle < 10; ++cycle) {
			const position_setpoint_s &setpoint = currentSetpoint();

			if (mission_route::isLandingCmd(nav_cmd)) {
				publishVehicle(true, true, vehicle_type, _navigator.get_vstatus()->is_vtol);

			} else if (vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING
				   && setpoint.type == position_setpoint_s::SETPOINT_TYPE_LOITER) {
				// A fixed-wing flies on the circle, here 3 m low.
				mission_route::Position on_circle{setpoint.lat, setpoint.lon, setpoint.alt - 3.f};
				waypoint_from_heading_and_distance(setpoint.lat, setpoint.lon, 0.f, setpoint.loiter_radius, &on_circle.lat, &on_circle.lon);
				publishGlobalPosition(on_circle);

			} else {
				publishGlobalPosition({setpoint.lat, setpoint.lon, setpoint.alt});
			}

			run_cycle();
			FollowerPeer::ageWaypointReached(follower, 10.f);

			if ((FollowerPeer::workItem(follower) != work_item) || (FollowerPeer::index(follower) != index)
			    || (FollowerPeer::missionItem(follower).nav_cmd != nav_cmd)) {
				return;
			}
		}
	}

	void reachStep(RtlMissionSafePointFollow &follower) { reachStep(follower, [&] { follower.run(true); }); }

	// Meters north and east of the base point.
	static void offsetOf(double lat, double lon, float &north_m, float &east_m)
	{
		get_vector_to_next_waypoint(kBaseLat, kBaseLon, lat, lon, &north_m, &east_m);
	}

	MissionBaseTestNavigator _navigator{};
	DatamanClient _dataman_client{};
	uORB::Publication<mission_s> _mission_pub{ORB_ID(mission)};
	uORB::Publication<vehicle_status_s> _vehicle_status_pub{ORB_ID(vehicle_status)};
	uORB::Publication<vehicle_land_detected_s> _land_detected_pub{ORB_ID(vehicle_land_detected)};
	uORB::Publication<vehicle_global_position_s> _global_position_pub{ORB_ID(vehicle_global_position)};
	uORB::Publication<vehicle_local_position_s> _local_position_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<home_position_s> _home_pub{ORB_ID(home_position)};
};

struct RouteCase {
	const char *test_name;
	float vehicle_north_m;
	float vehicle_east_m;
	float vehicle_alt;
	int32_t current_seq;
	std::vector<mission_item_s> rally_points;
	float land_delay;
	float descend_alt;
	std::vector<ExpectedStep> steps;
	int32_t precision_land{0};
	float home_east_m{0.f}; ///< Home east of the TAKEOFF item
};

class RtlRouteStepTest : public RtlRouteTest, public ::testing::WithParamInterface<RouteCase> {};

// WHY: the follower decides which steps the Return flies; MissionBase decides when each is reached.
// WHAT: each goal of the planner, with RTL_LAND_DELAY 0, 5 s and -1, flown to touchdown or to the hold.
TEST_P(RtlRouteStepTest, FliesTheStepsToTheGoal)
{
	const RouteCase &c = GetParam();
	setParam("RTL_LAND_DELAY", c.land_delay);
	setParam("RTL_DESCEND_ALT", c.descend_alt);
	setParam("RTL_PLD_MD", c.precision_land);
	RtlMissionSafePointFollow follower{&_navigator};
	publishHomePosition(makePositionFromOffset(kBaseLat, kBaseLon, 0.f, c.home_east_m, kHomeAlt));
	moveTo(c.vehicle_north_m, c.vehicle_east_m, c.vehicle_alt);
	const mission_s mission = loadRoute(squareMission(), c.rally_points, c.current_seq);
	uORB::SubscriptionData<mode_completed_s> mode_completed_sub{ORB_ID(mode_completed)};
	(void)mode_completed_sub.update(); // a completion from an earlier test

	// WHEN: Return starts and the vehicle reaches each step
	start(follower, mission);
	int32_t reported = _navigator.get_mission_result()->seq_reached;

	for (size_t i = 0; i < c.steps.size(); ++i) {
		const ExpectedStep &expected = c.steps[i];
		SCOPED_TRACE(::testing::Message() << "step " << i << ": " << stepName(expected.step));

		// THEN: it flies the step, and reports the uploaded item reached only where one was reached
		expectStep(expected, follower, c.land_delay);
		const position_setpoint_triplet_s &triplet = *_navigator.get_position_setpoint_triplet();
		float north_m = NAN;
		float east_m = NAN;

		// The next setpoint is the next step: the branch-off point in place of its route item, toward a route item or
		// the branch-off point also at its altitude. The wait and the landing have none.
		if ((i + 1 < c.steps.size()) && (expected.step != Step::Wait) && (expected.step != Step::Land)
		    && (expected.step != Step::PrecisionLand)) {
			const ExpectedStep &following = c.steps[i + 1];
			offsetOf(triplet.next.lat, triplet.next.lon, north_m, east_m);
			EXPECT_TRUE(triplet.next.valid);
			EXPECT_NEAR(north_m, following.north_m, 1.f);
			EXPECT_NEAR(east_m, following.east_m, 1.f);

			if ((following.step == Step::Join) || (following.step == Step::Route) || (following.step == Step::BranchOff)
			    || (following.step == Step::MoveToLand)) {
				EXPECT_NEAR(triplet.next.alt, following.alt, 0.5f);
			}
		}

		if (expected.step == Step::Wait) {
			EXPECT_FALSE(triplet.next.valid);
		}

		if ((expected.step == Step::Join) && (i == 0)) {
			// Only a fixed-wing follows a line to the branch-in point.
			EXPECT_FALSE(triplet.previous.valid);
		}

		// On the route the previous setpoint is where the leg starts, so the vehicle follows the leg.
		if (((expected.step == Step::Route) || (expected.step == Step::BranchOff)) && (i > 0)
		    && ((c.steps[i - 1].step == Step::Join) || (c.steps[i - 1].step == Step::Route))) {
			offsetOf(triplet.previous.lat, triplet.previous.lon, north_m, east_m);
			EXPECT_TRUE(triplet.previous.valid);
			EXPECT_NEAR(north_m, c.steps[i - 1].north_m, 1.f);
			EXPECT_NEAR(east_m, c.steps[i - 1].east_m, 1.f);
		}

		if ((expected.step == Step::Wait) && (c.land_delay < 0.f)) {
			// An unlimited delay holds above the goal and never lands.
			reachStep(follower);
			expectStep(expected, follower, c.land_delay);
			EXPECT_FALSE(mode_completed_sub.update());
			return;
		}

		reachStep(follower);
		reported = expected.reports_reached ? expected.index : reported;
		EXPECT_EQ(_navigator.get_mission_result()->seq_reached, reported);
	}

	// Touchdown completes Return, with nothing left to estimate.
	EXPECT_EQ(FollowerPeer::missionItem(follower).nav_cmd, NAV_CMD_IDLE);
	EXPECT_FALSE(follower.calc_rtl_time_estimate().valid);
	EXPECT_EQ(_navigator.get_mission_result()->finished, follower.plan().goal_type == mission_route::GoalType::kMissionLand);
	ASSERT_TRUE(mode_completed_sub.update());
	EXPECT_EQ(mode_completed_sub.get().nav_state, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
}

static const RouteCase kRouteCases[] = {
	// Beside the second leg, flying to item 2: on to the rally point beside the third leg, which branches off at 3.
	{
		"ForwardToRallyPoint", 200.f, 60.f, kRouteAlt, 2, {rallyPoint(100.f, 230.f)}, 0.f, 30.f, {
			{Step::Join, 200.f, 60.f, kRouteAlt, 2, false},
			{Step::Route, 200.f, 200.f, kRouteAlt, 2, true},
			{Step::BranchOff, 100.f, 200.f, kRouteAlt, 3, false},
			{Step::MoveToLand, 100.f, 230.f, kRouteAlt, 3, false},
			{Step::Land, 100.f, 230.f, kHomeAlt, 3, false},
		}
	},
	{
		"ForwardToRallyPointWaits", 200.f, 60.f, kRouteAlt, 2, {rallyPoint(100.f, 230.f)}, 5.f, 30.f, {
			{Step::Join, 200.f, 60.f, kRouteAlt, 2, false},
			{Step::Route, 200.f, 200.f, kRouteAlt, 2, true},
			{Step::BranchOff, 100.f, 200.f, kRouteAlt, 3, false},
			{Step::MoveToLand, 100.f, 230.f, kRouteAlt, 3, false},
			{Step::Wait, 100.f, 230.f, kHomeAlt + 30.f, 3, false},
			{Step::Land, 100.f, 230.f, kHomeAlt, 3, false},
		}
	},
	// RTL_DESCEND_ALT above the route: it climbs to that height above the rally point before it leaves the route, and
	// holds there.
	{
		"ForwardToRallyPointHolds", 200.f, 60.f, kRouteAlt, 2, {rallyPoint(100.f, 230.f)}, -1.f, 100.f, {
			{Step::Join, 200.f, 60.f, kRouteAlt, 2, false},
			{Step::Route, 200.f, 200.f, kRouteAlt, 2, true},
			{Step::BranchOff, 100.f, 200.f, kHomeAlt + 100.f, 3, false},
			{Step::MoveToLand, 100.f, 230.f, kHomeAlt + 100.f, 3, false},
			{Step::Wait, 100.f, 230.f, kHomeAlt + 100.f, 3, false},
		}
	},
	// Already above the rally point, lower than RTL_DESCEND_ALT above it: the wait never climbs.
	{
		"WaitsBelowTheDescentHeight", 101.f, 226.f, kRouteAlt, 3, {rallyPoint(100.f, 230.f)}, 5.f, 100.f, {
			{Step::Wait, 100.f, 230.f, kRouteAlt, 3, false},
			{Step::Land, 100.f, 230.f, kHomeAlt, 3, false},
		}
	},
	// A rally point 20 m above the route: Return climbs to RTL_DESCEND_ALT above it on the way to the branch-off point.
	{
		"RallyPointAboveTheRoute", 200.f, 60.f, kRouteAlt, 2, {rallyPoint(100.f, 230.f, kRouteAlt + 20.f)}, 5.f, 30.f, {
			{Step::Join, 200.f, 60.f, kRouteAlt, 2, false},
			{Step::Route, 200.f, 200.f, kRouteAlt, 2, true},
			{Step::BranchOff, 100.f, 200.f, kRouteAlt + 50.f, 3, false},
			{Step::MoveToLand, 100.f, 230.f, kRouteAlt + 50.f, 3, false},
			{Step::Wait, 100.f, 230.f, kRouteAlt + 50.f, 3, false},
			{Step::Land, 100.f, 230.f, kRouteAlt + 20.f, 3, false},
		}
	},
	// A route far above its rally point keeps its altitude to above the rally point: no early descent.
	{
		"RouteFarAboveItsRallyPoint", 200.f, 60.f, kRouteAlt, 2, {rallyPoint(100.f, 230.f)}, 5.f, 10.f, {
			{Step::Join, 200.f, 60.f, kRouteAlt, 2, false},
			{Step::Route, 200.f, 200.f, kRouteAlt, 2, true},
			{Step::BranchOff, 100.f, 200.f, kRouteAlt, 3, false},
			{Step::MoveToLand, 100.f, 230.f, kRouteAlt, 3, false},
			{Step::Wait, 100.f, 230.f, kHomeAlt + 10.f, 3, false},
			{Step::Land, 100.f, 230.f, kHomeAlt, 3, false},
		}
	},
	// A route only 10 m above its rally point: it climbs to RTL_DESCEND_ALT above the rally point on its last leg.
	{
		"RouteLowAboveItsRallyPoint", 200.f, 60.f, kRouteAlt, 2, {rallyPoint(100.f, 230.f, kRouteAlt - 10.f)}, 5.f, 30.f, {
			{Step::Join, 200.f, 60.f, kRouteAlt, 2, false},
			{Step::Route, 200.f, 200.f, kRouteAlt, 2, true},
			{Step::BranchOff, 100.f, 200.f, kRouteAlt + 20.f, 3, false},
			{Step::MoveToLand, 100.f, 230.f, kRouteAlt + 20.f, 3, false},
			{Step::Wait, 100.f, 230.f, kRouteAlt + 20.f, 3, false},
			{Step::Land, 100.f, 230.f, kRouteAlt - 10.f, 3, false},
		}
	},
	// Already on the final leg but below its altitude: climb here and fly level straight to the rally point.
	{
		"BranchOffLegBelowARallyPointAboveTheRoute", 101.f, 215.f, kRouteAlt, 3, {rallyPoint(100.f, 230.f, kRouteAlt + 20.f)}, 0.f, 30.f, {
			{Step::Climb, 101.f, 215.f, kRouteAlt + 50.f, 3, false},
			{Step::MoveToLand, 100.f, 230.f, kRouteAlt + 50.f, 3, false},
			{Step::Land, 100.f, 230.f, kRouteAlt + 20.f, 3, false},
		}
	},
	// The same leg at the height the leg is flown: straight to the rally point.
	{
		"BranchOffLegAtARallyPointAboveTheRoute", 101.f, 215.f, kRouteAlt + 50.f, 3, {rallyPoint(100.f, 230.f, kRouteAlt + 20.f)}, 0.f, 30.f, {
			{Step::MoveToLand, 100.f, 230.f, kRouteAlt + 50.f, 3, false},
			{Step::Land, 100.f, 230.f, kRouteAlt + 20.f, 3, false},
		}
	},
	// Joined on the leg where Return leaves the route: from the branch-in point on toward the branch-off point.
	{
		"JoinOnTheBranchOffLeg", 180.f, 190.f, kRouteAlt, 3, {rallyPoint(100.f, 230.f)}, 0.f, 30.f, {
			{Step::Join, 180.f, 200.f, kRouteAlt, 3, false},
			{Step::BranchOff, 100.f, 200.f, kRouteAlt, 3, false},
			{Step::MoveToLand, 100.f, 230.f, kRouteAlt, 3, false},
			{Step::Land, 100.f, 230.f, kHomeAlt, 3, false},
		}
	},
	// Beside the third leg: back along the route to the rally point beside the first leg, left at item 0.
	{
		"ReverseToRallyPoint", 100.f, 210.f, kRouteAlt, 3, {rallyPoint(100.f, -30.f)}, 0.f, 30.f, {
			{Step::Join, 100.f, 200.f, kRouteAlt, 2, false},
			{Step::Route, 200.f, 200.f, kRouteAlt, 2, true},
			{Step::Route, 200.f, 0.f, kRouteAlt, 1, true},
			{Step::BranchOff, 100.f, 0.f, kRouteAlt, 0, false},
			{Step::MoveToLand, 100.f, -30.f, kRouteAlt, 0, false},
			{Step::Land, 100.f, -30.f, kHomeAlt, 0, false},
		}
	},
	// 20 m below the first leg without rally points: a climb in place, then back to the TAKEOFF item above Home.
	{
		"ReverseToHomeFromBelow", 60.f, 10.f, kRouteAlt - 20.f, 1, {}, 5.f, 30.f, {
			{Step::Climb, 60.f, 10.f, kRouteAlt, 0, false},
			{Step::Join, 60.f, 0.f, kRouteAlt, 0, false},
			{Step::BranchOff, 0.f, 0.f, kRouteAlt, 0, false},
			{Step::Wait, 0.f, 0.f, kHomeAlt + 30.f, 0, false},
			{Step::Land, 0.f, 0.f, kHomeAlt, 0, false},
		}
	},
	// Home 50 m west of the TAKEOFF item: back to the item at its altitude, level to Home, and the landing at Home.
	{
		"ReverseToHomeBesideTheRoute", 60.f, 10.f, kRouteAlt - 20.f, 1, {}, 5.f, 30.f, {
			{Step::Climb, 60.f, 10.f, kRouteAlt, 0, false},
			{Step::Join, 60.f, 0.f, kRouteAlt, 0, false},
			{Step::BranchOff, 0.f, 0.f, kRouteAlt, 0, false},
			{Step::MoveToLand, 0.f, -50.f, kRouteAlt, 0, false},
			{Step::Wait, 0.f, -50.f, kHomeAlt + 30.f, 0, false},
			{Step::Land, 0.f, -50.f, kHomeAlt, 0, false},
		}, 0, -50.f
	},
	// Halfway from TAKEOFF to Home, 20 m below the final leg: climb here, then fly level to Home.
	{
		"ClimbOntoHomeLeg", 0.f, -25.f, kRouteAlt - 20.f, 1, {}, 0.f, 30.f, {
			{Step::Climb, 0.f, -25.f, kRouteAlt, 0, false},
			{Step::MoveToLand, 0.f, -50.f, kRouteAlt, 0, false},
			{Step::Land, 0.f, -50.f, kHomeAlt, 0, false},
		}, 0, -50.f
	},
	// In the takeoff climb, 10 m above Home: it waits there and lands, without a climb to the route.
	{
		"DirectToHomeInTheTakeoffClimb", 2.f, 1.f, kHomeAlt + 10.f, 0, {}, 5.f, 30.f, {
			{Step::Wait, 0.f, 0.f, kHomeAlt + 10.f, 0, false},
			{Step::Land, 0.f, 0.f, kHomeAlt, 0, false},
		}
	},
	// Beside the third leg without rally points: on to the mission landing, which lands without the delay.
	{
		"MissionLanding", 50.f, 210.f, kRouteAlt, 3, {}, 5.f, 30.f, {
			{Step::Join, 50.f, 200.f, kRouteAlt, 3, false},
			{Step::Route, 0.f, 200.f, kRouteAlt, 3, true},
			{Step::MoveToLand, 0.f, 100.f, kRouteAlt, 4, false},
			{Step::Land, 0.f, 100.f, kHomeAlt, 4, true},
		}
	},
	// On the leg from the branch-off point to the rally point: straight to it. The plan still names item 3.
	{
		"DirectToRallyPoint", 101.f, 215.f, kRouteAlt, 3, {rallyPoint(100.f, 230.f)}, 5.f, 30.f, {
			{Step::MoveToLand, 100.f, 230.f, kRouteAlt, 3, false},
			{Step::Wait, 100.f, 230.f, kHomeAlt + 30.f, 3, false},
			{Step::Land, 100.f, 230.f, kHomeAlt, 3, false},
		}
	},
	// Within NAV_ACC_RAD of a rally point beside the corner at item 2: it lands there, although its own leg ends at 2
	// and the rally point leaves the route from the next leg.
	{
		"DirectToRallyPointFromAnotherLeg", 201.f, 198.f, kRouteAlt, 2, {rallyPoint(195.f, 205.f)}, 0.f, 30.f, {
			{Step::Land, 195.f, 205.f, kHomeAlt, 2, false},
		}
	},
	// Already above the rally point: it waits there at once, without reporting an item reached.
	{
		"WaitsAtOnceAboveRallyPoint", 101.f, 226.f, kRouteAlt, 3, {rallyPoint(100.f, 230.f)}, 5.f, 30.f, {
			{Step::Wait, 100.f, 230.f, kHomeAlt + 30.f, 3, false},
			{Step::Land, 100.f, 230.f, kHomeAlt, 3, false},
		}
	},
	// With RTL_PLD_MD a precision landing follows the wait. Its touchdown completes Return, it does not wait again.
	{
		"PrecisionLandAfterTheWait", 101.f, 215.f, kRouteAlt, 3, {rallyPoint(100.f, 230.f)}, 5.f, 30.f, {
			{Step::MoveToLand, 100.f, 230.f, kRouteAlt, 3, false},
			{Step::Wait, 100.f, 230.f, kHomeAlt + 30.f, 3, false},
			{Step::PrecisionLand, 100.f, 230.f, kHomeAlt, 3, false},
		}, 1
	},
	// Above the mission landing, during its descent: lands there at once.
	{
		"DirectToMissionLanding", 0.f, 105.f, kHomeAlt + 20.f, 4, {}, 5.f, 30.f, {
			{Step::Land, 0.f, 100.f, kHomeAlt, 4, true},
		}
	},
};

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RtlRouteStepTest,
	::testing::ValuesIn(kRouteCases),
	[](const ::testing::TestParamInfo<RouteCase> &param_info)
{
	return std::string(param_info.param.test_name);
});

// WHY: MissionBase restarts a finished mission after a disarm. Return flies its plan instead.
// WHAT: after a disarm while Return is inactive, a Return planned on the last mission item starts there.
TEST_F(RtlRouteTest, DisarmBeforeReturnKeepsThePlannedItem)
{
	RtlMissionSafePointFollow follower{&_navigator};
	// Above the mission landing during its descent: the plan starts at the landing, the last item.
	moveTo(0.f, 105.f, kHomeAlt + 20.f);
	const mission_s mission = loadRoute(squareMission(), {}, 4);
	start(follower, mission);
	follower.run(false);

	// GIVEN: a disarm while Return is inactive, then a new flight
	publishVehicle(false, false);
	follower.run(false);
	publishVehicle(false);

	// WHEN: Return starts again
	start(follower, mission);

	// THEN: it lands at the mission landing, not at the first mission item
	EXPECT_EQ(FollowerPeer::index(follower), 4);
	EXPECT_EQ(FollowerPeer::missionItem(follower).nav_cmd, NAV_CMD_LAND);
}

// WHY: RTL hands the follower its mission when it plans. MissionBase would restart the current item when the mission
// topic changes: a ground station selects an item, a geofence or a mission is uploaded.
// WHAT: during the wait above the rally point, none of them changes the step.
TEST_F(RtlRouteTest, StepIgnoresTheMissionTopic)
{
	setParam("RTL_LAND_DELAY", -1.f);
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(101.f, 215.f, kRouteAlt);
	const mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 3);
	start(follower, mission);
	reachStep(follower);
	ASSERT_EQ(FollowerPeer::workItem(follower), WorkItemType::WORK_ITEM_TYPE_LAND_DELAY);
	const position_setpoint_s hold = currentSetpoint();

	mission_s selected = mission;
	selected.current_seq = 1;
	mission_s fence_upload = mission;
	fence_upload.geofence_id = 7;
	mission_s mission_upload = mission;
	mission_upload.mission_id = 77;

	mission_s changes[] {selected, fence_upload, mission_upload};

	for (mission_s &changed : changes) {
		changed.timestamp = hrt_absolute_time();
		publishMission(changed);
		follower.run(true);

		EXPECT_EQ(FollowerPeer::workItem(follower), WorkItemType::WORK_ITEM_TYPE_LAND_DELAY);
		EXPECT_EQ(FollowerPeer::index(follower), 3);
		EXPECT_DOUBLE_EQ(currentSetpoint().lat, hold.lat);
		EXPECT_DOUBLE_EQ(currentSetpoint().lon, hold.lon);
		EXPECT_FLOAT_EQ(currentSetpoint().alt, hold.alt);
	}
}

// WHY: Return follows the route as geometry. Flying a loop again would lead away from the goal and use up its repeats.
// WHAT: after the last item of a loop it goes on to the item after the DO_JUMP, which keeps its repeat count.
TEST_F(RtlRouteTest, RouteSkipsLoopsWithoutCountingThem)
{
	// The square mission with a DO_JUMP after item 2 back to item 1, one repeat already used.
	std::vector<mission_item_s> items = squareMission();
	items.insert(items.begin() + 3, makeDoJump(1, 2, 1));
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(200.f, 180.f, kRouteAlt);
	const mission_s mission = loadRoute(items, {}, 2);
	start(follower, mission);
	reachStep(follower);
	ASSERT_EQ(FollowerPeer::index(follower), 2);

	// WHEN: the vehicle reaches the last item of the loop
	reachStep(follower);

	// THEN: it flies to the item after the jump, without counting a repeat
	EXPECT_EQ(FollowerPeer::index(follower), 4);
	const mission_item_s *jump = _navigator.get_mission_route_cache().missionItem(3);
	ASSERT_NE(jump, nullptr);
	EXPECT_EQ(jump->do_jump_current_count, 1);

	// A Return to the last mission item also leaves consumed repeats intact when it lands.
	for (int step = 0; step < 5 && FollowerPeer::missionItem(follower).nav_cmd != NAV_CMD_IDLE; ++step) {
		reachStep(follower);
	}

	ASSERT_EQ(FollowerPeer::missionItem(follower).nav_cmd, NAV_CMD_IDLE);
	EXPECT_EQ(jump->do_jump_current_count, 1);
	mission_item_s stored{};
	ASSERT_TRUE(_dataman_client.readSync(DM_KEY_WAYPOINTS_OFFBOARD_0, 3, reinterpret_cast<uint8_t *>(&stored),
					     sizeof(stored)));
	EXPECT_EQ(stored.do_jump_current_count, 1);
}

TEST_F(RtlRouteTest, UploadedLandingWithAutocontinueDisabledCompletesReturn)
{
	auto items = squareMission();
	items.back().autocontinue = false;
	items.back().land_precision = 1;
	moveTo(0.f, 100.f, kHomeAlt + 20.f);
	RtlMissionSafePointFollow follower{&_navigator};
	start(follower, loadRoute(items, {}, 4));

	ASSERT_EQ(FollowerPeer::workItem(follower), WorkItemType::WORK_ITEM_TYPE_PRECISION_LAND);
	uORB::SubscriptionData<mode_completed_s> completed{ORB_ID(mode_completed)};
	reachStep(follower);

	EXPECT_EQ(FollowerPeer::missionItem(follower).nav_cmd, NAV_CMD_IDLE);
	ASSERT_TRUE(completed.update());
	EXPECT_EQ(completed.get().nav_state, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
}

namespace
{

struct Leg {
	float horizontal_m;
	float vertical_m; ///< positive up
	float wait_s;
};

struct EstimateCase {
	const char *test_name;
	float vehicle_north_m;
	float vehicle_east_m;
	float vehicle_alt;
	int32_t current_seq;
	std::vector<mission_item_s> rally_points;
	float land_delay;
	std::vector<Leg> legs;
	float descend_alt{30.f};
	float home_east_m{0.f}; ///< Home east of the TAKEOFF item
};

} // namespace

// Each leg takes the longer of its horizontal and vertical time, as RtlTimeEstimator counts it.
static float expectedTime(const std::vector<Leg> &legs)
{
	float cruise_speed = NAN;
	float climb_rate = NAN;
	float descent_rate = NAN;
	param_get(param_find("MPC_XY_CRUISE"), &cruise_speed);
	param_get(param_find("MPC_Z_V_AUTO_UP"), &climb_rate);
	param_get(param_find("MPC_Z_V_AUTO_DN"), &descent_rate);
	float time_s = 0.f;

	for (const Leg &leg : legs) {
		const float vertical_s = leg.vertical_m > 0.f ? leg.vertical_m / climb_rate : -leg.vertical_m / descent_rate;
		time_s += math::max(leg.horizontal_m / cruise_speed, vertical_s) + leg.wait_s;
	}

	return time_s;
}

class RtlRouteEstimateTest : public RtlRouteTest, public ::testing::WithParamInterface<EstimateCase> {};

// WHY: the distance-aware return failsafe compares the battery with this estimate before Return starts.
// WHAT: the estimate of each plan counts the climb before the join, the route, the branch-off, the move above the goal,
// RTL_LAND_DELAY and the descent; an unlimited delay ends it at the hold.
TEST_P(RtlRouteEstimateTest, EstimatesThePlannedReturn)
{
	const EstimateCase &c = GetParam();
	setParam("RTL_LAND_DELAY", c.land_delay);
	setParam("RTL_DESCEND_ALT", c.descend_alt);
	RtlMissionSafePointFollow follower{&_navigator};
	publishHomePosition(makePositionFromOffset(kBaseLat, kBaseLon, 0.f, c.home_east_m, kHomeAlt));
	moveTo(c.vehicle_north_m, c.vehicle_east_m, c.vehicle_alt);
	const mission_s mission = loadRoute(squareMission(), c.rally_points, c.current_seq);
	follower.run(false);
	follower.planRoute(mission);
	ASSERT_TRUE(follower.plan().valid());

	const rtl_time_estimate_s estimate = follower.calc_rtl_time_estimate();

	ASSERT_TRUE(estimate.valid);
	EXPECT_NEAR(estimate.time_estimate, expectedTime(c.legs), 0.1f);
}

// The plans of the step table, with the legs flown from the vehicle: {horizontal, vertical, wait}.
static const EstimateCase kEstimateCases[] = {
	EstimateCase{"ForwardToRallyPoint", 200.f, 60.f, kRouteAlt, 2, {rallyPoint(100.f, 230.f)}, 0.f, {{140.f, 0.f, 0.f}, {100.f, 0.f, 0.f}, {30.f, 0.f, 0.f}, {0.f, -60.f, 0.f}}},
	EstimateCase{"ForwardToRallyPointWaits", 200.f, 60.f, kRouteAlt, 2, {rallyPoint(100.f, 230.f)}, 5.f, {{140.f, 0.f, 0.f}, {100.f, 0.f, 0.f}, {30.f, 0.f, 0.f}, {0.f, -30.f, 5.f}, {0.f, -30.f, 0.f}}},
	EstimateCase{"ForwardToRallyPointHolds", 200.f, 60.f, kRouteAlt, 2, {rallyPoint(100.f, 230.f)}, -1.f, {{140.f, 0.f, 0.f}, {100.f, 0.f, 0.f}, {30.f, 0.f, 0.f}, {0.f, -30.f, 0.f}}},
	// With RTL_DESCEND_ALT above the route, it climbs to that height on the way to the branch-off point and waits there.
	EstimateCase{"ForwardToRallyPointWaitsAtArrival", 200.f, 60.f, kRouteAlt, 2, {rallyPoint(100.f, 230.f)}, 5.f, {{140.f, 0.f, 0.f}, {100.f, 40.f, 0.f}, {30.f, 0.f, 5.f}, {0.f, -100.f, 0.f}}, 100.f},
	EstimateCase{"ReverseToHomeFromBelow", 60.f, 10.f, kRouteAlt - 20.f, 1, {}, 5.f, {{0.f, 20.f, 0.f}, {10.f, 0.f, 0.f}, {60.f, 0.f, 0.f}, {0.f, -30.f, 5.f}, {0.f, -30.f, 0.f}}},
	// Home 50 m west of the TAKEOFF item: the leg from the item to Home counts too.
	EstimateCase{"ReverseToHomeBesideTheRoute", 60.f, 10.f, kRouteAlt - 20.f, 1, {}, 5.f, {{0.f, 20.f, 0.f}, {10.f, 0.f, 0.f}, {60.f, 0.f, 0.f}, {50.f, 0.f, 0.f}, {0.f, -30.f, 5.f}, {0.f, -30.f, 0.f}}, 30.f, -50.f},
	EstimateCase{"MissionLanding", 50.f, 210.f, kRouteAlt, 3, {}, 5.f, {{10.f, 0.f, 0.f}, {50.f, 0.f, 0.f}, {100.f, 0.f, 0.f}, {0.f, -60.f, 0.f}}},
	EstimateCase{"BelowMissionLanding", 0.f, 105.f, kHomeAlt - 10.f, 4, {}, 0.f, {{5.f, 0.f, 0.f}}},
	EstimateCase{"DirectToRallyPoint", 101.f, 215.f, kRouteAlt, 3, {rallyPoint(100.f, 230.f)}, 5.f, {{15.03f, 0.f, 0.f}, {0.f, -30.f, 5.f}, {0.f, -30.f, 0.f}}},
	EstimateCase{"DescendToRallyLeg", 101.f, 215.f, kRouteAlt + 20.f, 3, {rallyPoint(100.f, 230.f)}, 5.f, {{15.03f, -20.f, 0.f}, {0.f, -30.f, 5.f}, {0.f, -30.f, 0.f}}},
	EstimateCase{"ClimbToRallyLeg", 101.f, 215.f, kRouteAlt, 3, {rallyPoint(100.f, 230.f, kRouteAlt + 20.f)}, 0.f, {{0.f, 50.f, 0.f}, {15.03f, 0.f, 0.f}, {0.f, -30.f, 0.f}}},
	// Above the route: the join leg descends on the way, no separate descent.
	EstimateCase{"JoinFromAbove", 220.f, 60.f, kRouteAlt + 20.f, 2, {rallyPoint(100.f, 230.f)}, 0.f, {{20.f, -20.f, 0.f}, {140.f, 0.f, 0.f}, {100.f, 0.f, 0.f}, {30.f, 0.f, 0.f}, {0.f, -60.f, 0.f}}},
	// A rally point 20 m above the route: the climb to RTL_DESCEND_ALT above it on the way to the branch-off point.
	EstimateCase{"RallyPointAboveTheRoute", 200.f, 60.f, kRouteAlt, 2, {rallyPoint(100.f, 230.f, kRouteAlt + 20.f)}, 0.f, {{140.f, 0.f, 0.f}, {100.f, 50.f, 0.f}, {30.f, 0.f, 0.f}, {0.f, -30.f, 0.f}}},
	// Next to a rally point that is 20 m above the vehicle: the landing adds no climb.
	EstimateCase{"BelowARallyPointAboveGround", 101.f, 226.f, kRouteAlt, 3, {rallyPoint(100.f, 230.f, kRouteAlt + 20.f)}, 0.f, {{4.12f, 0.f, 0.f}}},
};

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RtlRouteEstimateTest,
	::testing::ValuesIn(kEstimateCases),
	[](const ::testing::TestParamInfo<EstimateCase> &param_info)
{
	return std::string(param_info.param.test_name);
});

// WHY: during Return the estimate must shrink with the flown steps, or the failsafe would act on legs already flown.
// WHAT: on the way to the branch-off point, after 3 s of a 5 s wait above the rally point, and in the descent.
TEST_F(RtlRouteTest, EstimateCountsOnlyTheRemainingSteps)
{
	setParam("RTL_LAND_DELAY", 5.f);
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(200.f, 60.f, kRouteAlt);
	start(follower, loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2));
	reachStep(follower);
	reachStep(follower);
	ASSERT_EQ(FollowerPeer::workItem(follower), WorkItemType::WORK_ITEM_TYPE_BRANCH_OFF);

	const float to_branch_off_s = expectedTime({{100.f, 0.f, 0.f}, {30.f, 0.f, 0.f}, {0.f, -30.f, 5.f}, {0.f, -30.f, 0.f}});
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, to_branch_off_s, 0.1f);

	reachStep(follower);
	reachStep(follower);
	ASSERT_EQ(FollowerPeer::workItem(follower), WorkItemType::WORK_ITEM_TYPE_LAND_DELAY);
	moveTo(100.f, 230.f, kHomeAlt + 30.f);
	follower.run(true);
	FollowerPeer::ageWaypointReached(follower, 3.f);

	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, expectedTime({{0.f, -30.f, 2.f}}), 0.1f);

	reachStep(follower);
	ASSERT_EQ(FollowerPeer::missionItem(follower).nav_cmd, NAV_CMD_LAND);

	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, expectedTime({{0.f, -30.f, 0.f}}), 0.1f);
}

// WHY: wind can push a multicopter away from the goal during RTL_LAND_DELAY, and it must not descend beside it.
// WHAT: 30 m beside the rally point when the wait ends, it flies back above it, does not wait again, and lands.
TEST_F(RtlRouteTest, LandsFromAboveTheGoalAfterADrift)
{
	setParam("RTL_LAND_DELAY", 5.f);
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(100.f, 230.f, kHomeAlt + 30.f);
	start(follower, loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 3));
	expectStep({Step::Wait, 100.f, 230.f, kHomeAlt + 30.f, 3, false}, follower, 5.f);

	follower.run(true);
	FollowerPeer::ageWaypointReached(follower, 10.f);
	moveTo(100.f, 260.f, kHomeAlt + 30.f);
	follower.run(true);
	expectStep({Step::MoveToLand, 100.f, 230.f, kHomeAlt + 30.f, 3, false}, follower);

	reachStep(follower);
	expectStep({Step::Land, 100.f, 230.f, kHomeAlt, 3, false}, follower);
}

TEST_F(RtlRouteTest, MissionLandingEstimateUsesTheCommandedApproachAltitude)
{
	setParam("NAV_MC_ALT_RAD", 20.f);
	_navigator.updateParams();
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(50.f, 210.f, kRouteAlt);
	start(follower, loadRoute(squareMission(), {}, 3));
	reachStep(follower);
	expectStep({Step::Route, 0.f, 200.f, kRouteAlt, 3, true}, follower);

	// Item 3 is accepted 19 m low. The 100 m approach still targets 60 m above the landing.
	moveTo(0.f, 200.f, kRouteAlt - 19.f);
	follower.run(true);
	expectStep({Step::MoveToLand, 0.f, 100.f, kRouteAlt, 4, false}, follower);
	const float remaining_s = expectedTime({{100.f, 19.f, 0.f}, {0.f, -60.f, 0.f}});
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, remaining_s, 0.1f);
}

TEST_F(RtlRouteTest, BranchInEstimateCountsTheClimbOnTheWay)
{
	setParam("NAV_MC_ALT_RAD", 20.f);
	setParam("RTL_LAND_DELAY", 0.f);
	_navigator.updateParams();
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(60.f, 40.f, kRouteAlt - 19.f);
	const mission_s mission = loadRoute(squareMission(), {}, 1);
	follower.run(false);
	follower.planRoute(mission);
	ASSERT_TRUE(follower.plan().valid());

	// Gain 19 m on the 40 m leg to the branch-in, then fly 60 m along the route to Home and land.
	const float expected_s = expectedTime({{40.f, 19.f, 0.f}, {60.f, 0.f, 0.f}, {0.f, -60.f, 0.f}});
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, expected_s, 0.1f);
	follower.run(true);
	expectStep({Step::Join, 60.f, 0.f, kRouteAlt, 0, false}, follower);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, expected_s, 0.1f);

	// Losing height during the approach keeps the same waypoint and increases the climb on the remaining leg.
	moveTo(60.f, 30.f, kRouteAlt - 25.f);
	follower.run(true);
	expectStep({Step::Join, 60.f, 0.f, kRouteAlt, 0, false}, follower);
	const float remaining_s = expectedTime({{30.f, 25.f, 0.f}, {60.f, 0.f, 0.f}, {0.f, -60.f, 0.f}});
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, remaining_s, 0.1f);
}

TEST_F(RtlRouteTest, ShortcutEstimateCountsOnlyTheRemainingClimb)
{
	setParam("RTL_LAND_DELAY", 0.f);
	setParam("RTL_DESCEND_ALT", 30.f);
	setParam("NAV_MC_ALT_RAD", 20.f);
	_navigator.updateParams();
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(101.f, 215.f, kRouteAlt);
	start(follower, loadRoute(squareMission(), {rallyPoint(100.f, 230.f, kRouteAlt + 20.f)}, 3));
	ASSERT_EQ(FollowerPeer::workItem(follower), WorkItemType::WORK_ITEM_TYPE_CLIMB);
	follower.run(true); // Set the loiter altitude while the vehicle is still at the start of the climb.

	moveTo(101.f, 215.f, kRouteAlt + 20.f);
	follower.run(true);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate,
	expectedTime({{0.f, 30.f, 0.f}, {15.03f, 0.f, 0.f}, {0.f, -30.f, 0.f}}), 0.1f);

	// Once inside the altitude acceptance radius, finish the remaining 19 m of climb on the way to the rally point.
	moveTo(101.f, 215.f, kRouteAlt + 31.f);
	follower.run(true);
	expectStep({Step::MoveToLand, 100.f, 230.f, kRouteAlt + 50.f, 3, false}, follower);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, expectedTime({{15.03f, 19.f, 0.f}, {0.f, -30.f, 0.f}}), 0.1f);
}

TEST_F(RtlRouteTest, WithinAltitudeRadiusClimbsOnTheWayToTheRallyPoint)
{
	setParam("NAV_MC_ALT_RAD", 20.f);
	setParam("RTL_LAND_DELAY", 0.f);
	_navigator.updateParams();
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(101.f, 215.f, kRouteAlt - 19.f);
	const mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 3);
	follower.run(false);
	follower.planRoute(mission);
	ASSERT_TRUE(follower.plan().valid());
	const float expected_s = expectedTime({{15.03f, 19.f, 0.f}, {0.f, -60.f, 0.f}});
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, expected_s, 0.1f);

	follower.run(true);
	expectStep({Step::MoveToLand, 100.f, 230.f, kRouteAlt, 3, false}, follower);
	EXPECT_FLOAT_EQ(currentSetpoint().alt, kRouteAlt);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, expected_s, 0.1f);
}

// WHY: Return waits RTL_DESCEND_ALT above a rally point. A rally point it cannot wait above inside the fence ceiling is
// not a goal.
// WHAT: a rally point 50 m above Home under a 70 m ceiling: used with RTL_DESCEND_ALT 10 m, not with 30 m.
TEST_F(RtlRouteTest, RallyPointNeedsRoomBelowTheFenceCeiling)
{
	setParam("GF_MAX_VER_DIST", 70.f);
	moveTo(200.f, 60.f, kRouteAlt);
	const mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f, kHomeAlt + 50.f)}, 2);

	for (const float descend_alt : {10.f, 30.f}) {
		SCOPED_TRACE(::testing::Message() << "RTL_DESCEND_ALT " << descend_alt);
		setParam("RTL_DESCEND_ALT", descend_alt);
		_navigator.updateParams();
		RtlMissionSafePointFollow follower{&_navigator};
		follower.planRoute(mission);

		ASSERT_TRUE(follower.plan().valid());
		EXPECT_EQ(follower.plan().goal_type == mission_route::GoalType::kSafePoint, descend_alt < 20.f);
	}
}

TEST_F(RtlRouteTest, AboveTheCeilingDescendsTowardsTheRallyPoint)
{
	setParam("GF_MAX_VER_DIST", 70.f);
	setParam("RTL_LAND_DELAY", 0.f);
	_navigator.updateParams();
	const mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 3);
	RtlMissionSafePointFollow follower{&_navigator};

	// The leg is 60 m above Home and the fence ceiling is 70 m above Home.
	moveTo(101.f, 215.f, kHomeAlt + 65.f);
	start(follower, mission);
	expectStep({Step::MoveToLand, 100.f, 230.f, kRouteAlt, 3, false}, follower);

	moveTo(101.f, 215.f, kHomeAlt + 75.f);
	start(follower, mission);
	expectStep({Step::MoveToLand, 100.f, 230.f, kRouteAlt, 3, false}, follower);

	// Already over the rally point, Return can descend directly back inside the fence.
	moveTo(100.f, 230.f, kHomeAlt + 75.f);
	start(follower, mission);
	expectStep({Step::Land, 100.f, 230.f, kHomeAlt, 3, false}, follower);
}

// WHY: Home is a goal only with a valid Home position.
// WHAT: near the start of the route Home is the shorter flight. Without a valid Home position the landing is the goal.
TEST_F(RtlRouteTest, HomeWithoutAValidPositionIsNoGoal)
{
	moveTo(60.f, 0.f, kRouteAlt);
	const mission_s mission = loadRoute(squareMission(), {}, 1);

	for (const bool valid_hpos : {true, false}) {
		SCOPED_TRACE(::testing::Message() << "valid_hpos " << valid_hpos);
		_navigator.get_home_position()->valid_hpos = valid_hpos;
		RtlMissionSafePointFollow follower{&_navigator};
		follower.planRoute(mission);

		ASSERT_TRUE(follower.plan().valid());
		EXPECT_EQ(follower.plan().goal_type,
			  valid_hpos ? mission_route::GoalType::kHome : mission_route::GoalType::kMissionLand);
	}
}

// WHY: during Return the estimate walks from the route item the vehicle flies toward, not from the start of the plan.
// WHAT: on a route flown backwards, past its first item: no join leg and no leg already flown.
TEST_F(RtlRouteTest, EstimateWalksFromTheCurrentRouteItem)
{
	setParam("RTL_LAND_DELAY", 0.f);
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(100.f, 210.f, kRouteAlt);
	start(follower, loadRoute(squareMission(), {rallyPoint(100.f, -30.f)}, 3));
	reachStep(follower);
	reachStep(follower);
	ASSERT_EQ(FollowerPeer::index(follower), 1);

	// Halfway along the leg to item 1.
	moveTo(200.f, 100.f, kRouteAlt);

	const float remaining_s = expectedTime({{100.f, 0.f, 0.f}, {100.f, 0.f, 0.f}, {30.f, 0.f, 0.f}, {0.f, -60.f, 0.f}});
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, remaining_s, 0.1f);
}

TEST_F(RtlRouteTest, MissingLandingInvalidatesTheEntireEstimate)
{
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(50.f, 210.f, kRouteAlt);
	const auto items = squareMission();
	const mission_s mission = loadRoute(items, {}, 3);
	start(follower, mission);
	ASSERT_EQ(follower.plan().goal_type, mission_route::GoalType::kMissionLand);
	const rtl_time_estimate_s estimate = follower.calc_rtl_time_estimate();
	ASSERT_TRUE(estimate.valid);

	// Force an inconsistent cache. The walk reaches the end after counting the join and the waypoints.
	MissionRouteCache &cache = _navigator.get_mission_route_cache();
	cache.syncMissionItem(mission, mission.land_index, items[3]);
	EXPECT_FALSE(follower.calc_rtl_time_estimate().valid);
	expectStep({Step::Join, 50.f, 200.f, kRouteAlt, 3, false}, follower);

	cache.syncMissionItem(mission, mission.land_index, items.back());
	EXPECT_FLOAT_EQ(follower.calc_rtl_time_estimate().time_estimate, estimate.time_estimate);
}

TEST_F(RtlRouteTest, EstimateApproachesLoiterBeforeChangingAltitude)
{
	setParam("RTL_LAND_DELAY", 0.f);
	auto items = squareMission();
	items[2].nav_cmd = NAV_CMD_LOITER_TO_ALT;
	items[2].altitude += 60.f;

	// Join 30% along the leg to the loiter, 18 m above its start and 140 m from its end.
	moveTo(200.f, 60.f, kRouteAlt + 18.f);
	const mission_s mission = loadRoute(items, {rallyPoint(100.f, 230.f)}, 2);
	RtlMissionSafePointFollow follower{&_navigator};
	follower.run(false);
	follower.planRoute(mission);
	ASSERT_TRUE(follower.plan().valid());

	const float branch_alt = follower.plan().branch_off_position.alt;
	const float expected_s = expectedTime({{140.f, 0.f, 0.f}, {0.f, 42.f, 0.f},
		{100.f, branch_alt - items[2].altitude, 0.f}, {30.f, 0.f, 0.f}, {0.f, kHomeAlt - branch_alt, 0.f}});
	const rtl_time_estimate_s estimate = follower.calc_rtl_time_estimate();
	ASSERT_TRUE(estimate.valid);
	EXPECT_NEAR(estimate.time_estimate, expected_s, 0.1f);
}

// WHY: Return flies at the default cruise speed, which its time estimate assumes, and does not restart a survey camera.
// WHAT: a speed change and a camera trigger before the first route item are not sent again, also not past that item,
// and the first setpoint already has the default speed.
TEST_F(RtlRouteTest, ReturnReplaysNoMissionItem)
{
	// The square mission with a speed change to 2 m/s and a camera trigger every 10 m after item 1.
	std::vector<mission_item_s> items = squareMission();
	mission_item_s speed{};
	speed.nav_cmd = NAV_CMD_DO_CHANGE_SPEED;
	speed.params[0] = 1.f;
	speed.params[1] = 2.f;
	speed.params[2] = -1.f;
	speed.autocontinue = true;
	mission_item_s camera{};
	camera.nav_cmd = NAV_CMD_DO_SET_CAM_TRIGG_DIST;
	camera.params[0] = 10.f;
	camera.autocontinue = true;
	items.insert(items.begin() + 2, {speed, camera});
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(100.f, 210.f, kRouteAlt);
	const mission_s mission = loadRoute(items, {}, 5);

	// GIVEN: the mission speed in force, and the commands Mission sent before
	_navigator.set_cruising_speed(2.f);
	uORB::Subscription vehicle_command_sub{ORB_ID(vehicle_command)};
	vehicle_command_s vehicle_command{};

	while (vehicle_command_sub.update(&vehicle_command)) {}

	// WHEN: Return starts beside the last leg and flies past its first route item, item 5
	start(follower, mission);
	EXPECT_LT(currentSetpoint().cruising_speed, 0.f);
	reachStep(follower);
	reachStep(follower);
	ASSERT_EQ(FollowerPeer::index(follower), 6);
	follower.run(true);

	// THEN: neither command is sent, and the default speed stays
	bool replayed = false;

	while (vehicle_command_sub.update(&vehicle_command)) {
		replayed |= (vehicle_command.command == vehicle_command_s::VEHICLE_CMD_DO_CHANGE_SPEED)
			    || (vehicle_command.command == vehicle_command_s::VEHICLE_CMD_DO_SET_CAM_TRIGG_DIST);
	}

	EXPECT_FALSE(replayed);
	EXPECT_LT(_navigator.get_cruising_speed(), 0.f);
}

namespace
{

struct FixedWingCase {
	const char *test_name;
	float vehicle_north_m;
	float vehicle_east_m;
	float vehicle_alt;
	int32_t current_seq;
	std::vector<mission_item_s> rally_points;
	float land_delay;
	float descend_alt;
	std::vector<ExpectedStep> steps;
};

} // namespace

class RtlRouteFixedWingTest : public RtlRouteTest, public ::testing::WithParamInterface<FixedWingCase>
{
protected:
	static constexpr float kLoiterRadius = 60.f;
	static constexpr float kAirspeed = 15.f;
	static constexpr float kClimbRate = 2.f;
	static constexpr float kSinkRate = 3.f;

	void SetUp() override
	{
		RtlRouteTest::SetUp();
		publishVehicle(false, true, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
		setParam("RTL_LOITER_RAD", kLoiterRadius);
		setParam("FW_AIRSPD_TRIM", kAirspeed);
		setParam("FW_T_CLMB_R_SP", kClimbRate);
		setParam("FW_T_SINK_R_SP", kSinkRate);
		publishWindFromTheEast(0.f);
	}

	void publishWindFromTheEast(float speed_m_s)
	{
		wind_s wind{};
		wind.timestamp = hrt_absolute_time();
		wind.windspeed_east = -speed_m_s;
		_wind_pub.publish(wind);
	}

	// The square mission with a landing sequence: item 4 starts it, item 5 is 30 m lower, halfway to the landing.
	static std::vector<mission_item_s> landingSequenceMission()
	{
		std::vector<mission_item_s> items = squareMission();
		mission_item_s land_start{};
		land_start.nav_cmd = NAV_CMD_DO_LAND_START;
		land_start.autocontinue = true;
		items.insert(items.begin() + 3, land_start);
		items.insert(items.begin() + 5, makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 150.f, kRouteAlt - 30.f));
		return items;
	}

	void expectLineFrom(float expected_north_m, float expected_east_m)
	{
		const position_setpoint_s &previous = _navigator.get_position_setpoint_triplet()->previous;
		ASSERT_TRUE(previous.valid);
		float north_m = NAN;
		float east_m = NAN;
		offsetOf(previous.lat, previous.lon, north_m, east_m);
		EXPECT_NEAR(north_m, expected_north_m, 0.1f);
		EXPECT_NEAR(east_m, expected_east_m, 0.1f);
	}

	uORB::Publication<wind_s> _wind_pub{ORB_ID(wind)};
};

// WHY: a fixed-wing cannot stop above its goal, and it must not descend on the way there.
// WHAT: it flies to a circle around the goal at the altitude of the final leg, descends and waits on that circle and lands
// on it: from the route, from the final leg and from the circle, with RTL_LAND_DELAY 0, 5 s and -1.
TEST_P(RtlRouteFixedWingTest, DescendsAndLandsOnACircleAroundTheGoal)
{
	const FixedWingCase &c = GetParam();
	setParam("RTL_LAND_DELAY", c.land_delay);
	setParam("RTL_DESCEND_ALT", c.descend_alt);
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(c.vehicle_north_m, c.vehicle_east_m, c.vehicle_alt);
	start(follower, loadRoute(squareMission(), c.rally_points, c.current_seq));

	for (size_t i = 0; i < c.steps.size(); ++i) {
		const ExpectedStep &expected = c.steps[i];
		SCOPED_TRACE(::testing::Message() << "step " << i << ": " << stepName(expected.step));
		expectStep(expected, follower, c.land_delay);

		const position_setpoint_triplet_s &triplet = *_navigator.get_position_setpoint_triplet();
		const bool waits = expected.step == Step::Wait;
		const bool lands = expected.step == Step::Land;
		const bool at_goal = waits || lands || expected.step == Step::MoveToLoiter;
		EXPECT_NEAR(triplet.current.alt, expected.alt, 0.1f);
		EXPECT_EQ(follower.isLanding(), at_goal);

		if (i == 0) {
			// Only the way to a branch-in point is a line from where the vehicle starts.
			EXPECT_EQ(triplet.previous.valid, expected.step == Step::Join);
		}

		if (at_goal) {
			EXPECT_FLOAT_EQ(triplet.current.loiter_radius, kLoiterRadius);
			EXPECT_FLOAT_EQ(FollowerPeer::missionItem(follower).time_inside, waits ? math::max(c.land_delay, 0.f) : 0.f);
			// The landing is the next setpoint only if the vehicle lands after this step.
			EXPECT_EQ(triplet.next.valid, waits && c.land_delay >= 0.f);
			EXPECT_EQ(triplet.next.type == position_setpoint_s::SETPOINT_TYPE_LAND, triplet.next.valid);
		}

		if (lands) {
			// With a previous setpoint the controller would fly a straight landing.
			EXPECT_FALSE(PX4_ISFINITE(triplet.previous.lat) || PX4_ISFINITE(triplet.previous.lon));
		}

		reachStep(follower);
	}

	if (c.land_delay < 0.f) {
		expectStep(c.steps.back(), follower, c.land_delay);

	} else {
		EXPECT_EQ(FollowerPeer::missionItem(follower).nav_cmd, NAV_CMD_IDLE);
	}
}

static const FixedWingCase kFixedWingCases[] = {
	{
		"RouteToRallyPoint", 200.f, 60.f, kRouteAlt, 2, {rallyPoint(100.f, 230.f)}, 5.f, 30.f, {
			{Step::Join, 200.f, 60.f, kRouteAlt, 2, false},
			{Step::Route, 200.f, 200.f, kRouteAlt, 2, true},
			{Step::BranchOff, 100.f, 200.f, kRouteAlt, 3, false},
			{Step::MoveToLoiter, 100.f, 230.f, kRouteAlt, 3, false},
			{Step::Wait, 100.f, 230.f, kHomeAlt + 30.f, 3, false},
			{Step::Land, 100.f, 230.f, kHomeAlt, 3, false},
		}
	},
	// Without a delay it still descends on the circle before it lands.
	{
		"FinalLegToRallyPointWithoutDelay", 101.f, 215.f, kRouteAlt, 3, {rallyPoint(100.f, 330.f)}, 0.f, 30.f, {
			{Step::MoveToLoiter, 100.f, 330.f, kRouteAlt, 3, false},
			{Step::Wait, 100.f, 330.f, kHomeAlt + 30.f, 3, false},
			{Step::Land, 100.f, 330.f, kHomeAlt, 3, false},
		}
	},
	{
		"FinalLegToRallyPointHolds", 101.f, 215.f, kRouteAlt, 3, {rallyPoint(100.f, 330.f)}, -1.f, 30.f, {
			{Step::MoveToLoiter, 100.f, 330.f, kRouteAlt, 3, false},
			{Step::Wait, 100.f, 330.f, kHomeAlt + 30.f, 3, false},
		}
	},
	// Already on the circle, 10 m above the rally point: it climbs there to the altitude of the wait.
	{
		"LowOnTheCircle", 100.f, 230.f + 60.f, kHomeAlt + 10.f, 3, {rallyPoint(100.f, 230.f)}, 0.f, 30.f, {
			{Step::Wait, 100.f, 230.f, kHomeAlt + 30.f, 3, false},
			{Step::Land, 100.f, 230.f, kHomeAlt, 3, false},
		}
	},
	// The route is lower than RTL_DESCEND_ALT above Home: it climbs on the last route leg, before the leg to Home.
	{
		"ReverseToHome", 160.f, 10.f, kRouteAlt, 1, {}, 5.f, 100.f, {
			{Step::Join, 160.f, 0.f, kRouteAlt, 0, false},
			{Step::BranchOff, 0.f, 0.f, kHomeAlt + 100.f, 0, false},
			{Step::MoveToLoiter, 0.f, 0.f, kHomeAlt + 100.f, 0, false},
			{Step::Wait, 0.f, 0.f, kHomeAlt + 100.f, 0, false},
			{Step::Land, 0.f, 0.f, kHomeAlt, 0, false},
		}
	},
};

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RtlRouteFixedWingTest,
	::testing::ValuesIn(kFixedWingCases),
	[](const ::testing::TestParamInfo<FixedWingCase> &param_info)
{
	return std::string(param_info.param.test_name);
});

// WHY: a fixed-wing flies the landing sequence of a mission as one straight approach, as in Mission.
// WHAT: within the sequence it accepts a waypoint at any altitude, instead of circling there, and the landing starts from
// the waypoint before it.
TEST_F(RtlRouteFixedWingTest, FliesTheMissionLandingAsAStraightApproach)
{
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(50.f, 210.f, kRouteAlt);
	start(follower, loadRoute(landingSequenceMission(), {}, 4));
	const position_setpoint_triplet_s &triplet = *_navigator.get_position_setpoint_triplet();
	expectStep({Step::Join, 50.f, 200.f, kRouteAlt, 4, false}, follower);
	reachStep(follower);

	expectStep({Step::Route, 0.f, 200.f, kRouteAlt, 4, true}, follower);
	EXPECT_FALSE(PX4_ISFINITE(triplet.current.alt_acceptance_radius));
	reachStep(follower);

	expectStep({Step::Route, 0.f, 150.f, kRouteAlt - 30.f, 5, true}, follower);
	EXPECT_FLOAT_EQ(triplet.current.alt_acceptance_radius, FLT_MAX);
	EXPECT_EQ(triplet.next.type, position_setpoint_s::SETPOINT_TYPE_LAND);
	EXPECT_TRUE(follower.isLanding());
	const position_setpoint_s approach = triplet.current;
	reachStep(follower);

	expectStep({Step::Land, 0.f, 100.f, kHomeAlt, 6, true}, follower);
	EXPECT_DOUBLE_EQ(triplet.previous.lat, approach.lat);
	EXPECT_DOUBLE_EQ(triplet.previous.lon, approach.lon);
	EXPECT_FALSE(triplet.next.valid);
}

// WHAT: a multicopter reaches the altitude of each waypoint of the same sequence.
TEST_F(RtlRouteFixedWingTest, MulticopterReachesTheAltitudeOfAnApproachWaypoint)
{
	publishVehicle(false, true, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING);
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(50.f, 210.f, kRouteAlt);
	start(follower, loadRoute(landingSequenceMission(), {}, 4));
	reachStep(follower);
	reachStep(follower);

	expectStep({Step::Route, 0.f, 150.f, kRouteAlt - 30.f, 5, true}, follower);
	EXPECT_FALSE(PX4_ISFINITE(currentSetpoint().alt_acceptance_radius));
	EXPECT_FALSE(follower.isLanding());
}

// WHY: a fixed-wing with a wide turn could circle around a branch-in point close beside it for good.
// WHAT: it follows the line from where it starts to that point, and goes on when it passes the point 30 m beside it.
TEST_F(RtlRouteFixedWingTest, PassingTheBranchInPointEndsTheJoin)
{
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(260.f, 60.f, kRouteAlt);
	start(follower, loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2));
	expectStep({Step::Join, 200.f, 60.f, kRouteAlt, 2, false}, follower);
	expectLineFrom(260.f, 60.f);

	moveTo(205.f, 90.f, kRouteAlt);
	follower.run(true);
	expectStep({Step::Join, 200.f, 60.f, kRouteAlt, 2, false}, follower);

	moveTo(195.f, 90.f, kRouteAlt);
	follower.run(true);
	expectStep({Step::Route, 200.f, 200.f, kRouteAlt, 2, true}, follower);
}

// Join the landing leg, fly back to the approach waypoint and start the descent from there.
TEST_F(RtlRouteFixedWingTest, PassingTheApproachWaypointStartsTheLanding)
{
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(30.f, 120.f, kRouteAlt);
	navigator_test::EventRecorder route_events;
	follower.run(false);
	follower.planRoute(loadRoute(squareMission(), {}, 4));
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, (30.f + 80.f) / kAirspeed + 60.f / kSinkRate, 0.1f);
	EXPECT_FALSE(route_events.sent(events::ID("rtl_route_back_to_approach")));

	follower.run(true);
	expectStep({Step::Join, 0.f, 120.f, kRouteAlt, 3, false}, follower);
	EXPECT_TRUE(route_events.sent(events::ID("rtl_route_back_to_approach")));
	reachStep(follower);

	expectStep({Step::Route, 0.f, 200.f, kRouteAlt, 3, true}, follower);
	expectLineFrom(0.f, 120.f);

	moveTo(30.f, 205.f, kRouteAlt);
	follower.run(true);
	expectStep({Step::Land, 0.f, 100.f, kHomeAlt, 4, true}, follower);
	expectLineFrom(0.f, 200.f);
	EXPECT_FALSE(route_events.sent(events::ID("rtl_route_back_to_approach")));
}

// The aircraft passes the branch-in point flying west, but is still south of the corner.
TEST_F(RtlRouteFixedWingTest, OnlyACoincidentCornerKeepsTheJoinLine)
{
	const mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, -30.f)}, 3);
	const struct {
		float distance_to_corner_m;
		bool keep_join_line;
	} cases[] = {{0.f, true}, {0.04f, true}, {0.06f, false}, {0.5f, false}};

	for (const auto &c : cases) {
		SCOPED_TRACE(c.distance_to_corner_m);
		RtlMissionSafePointFollow follower{&_navigator};
		const float north_m = 200.f - c.distance_to_corner_m;
		moveTo(north_m, 230.f, kRouteAlt);
		start(follower, mission);
		expectStep({Step::Join, north_m, 200.f, kRouteAlt, 2, false}, follower);

		moveTo(170.f, 195.f, kRouteAlt);
		follower.run(true);
		expectStep({Step::Route, 200.f, 200.f, kRouteAlt, 2, true}, follower);
		const auto &join = follower.plan().join_position;
		EXPECT_NEAR(get_distance_to_next_waypoint(join.lat, join.lon, currentSetpoint().lat, currentSetpoint().lon),
			    c.distance_to_corner_m, 0.005f);

		if (c.keep_join_line) {
			expectLineFrom(north_m, 230.f);

		} else {
			// The short leg runs north. The aircraft still has to pass the corner in that direction.
			expectLineFrom(north_m, 200.f);
			follower.run(true);
			expectStep({Step::Route, 200.f, 200.f, kRouteAlt, 2, true}, follower);
			moveTo(205.f, 170.f, kRouteAlt);
		}

		follower.run(true);
		expectStep({Step::Route, 200.f, 0.f, kRouteAlt, 1, true}, follower);
	}
}

// WHAT: after the join each line starts at the last waypoint, as in Mission, also if the next one is at the same place.
TEST_F(RtlRouteFixedWingTest, LineAfterTheJoinStartsAtTheLastWaypoint)
{
	std::vector<mission_item_s> items = squareMission();
	items.insert(items.begin() + 2, items[2]);
	items[3].acceptance_radius = 25.f; // so the setpoints of the two waypoints differ
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(220.f, 150.f, kRouteAlt);
	start(follower, loadRoute(items, {rallyPoint(100.f, 230.f)}, 2));
	expectStep({Step::Join, 200.f, 150.f, kRouteAlt, 2, false}, follower);

	reachStep(follower);
	expectStep({Step::Route, 200.f, 200.f, kRouteAlt, 2, true}, follower);
	expectLineFrom(200.f, 150.f);

	reachStep(follower);
	expectStep({Step::Route, 200.f, 200.f, kRouteAlt, 3, true}, follower);
	expectLineFrom(200.f, 200.f);
}

// WHAT: after a climb on a circle the line starts at the centre of the circle, from where the path was checked.
TEST_F(RtlRouteFixedWingTest, LineAfterAClimbStartsAtTheCentreOfTheCircle)
{
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(260.f, 60.f, kRouteAlt - 40.f);
	start(follower, loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2));
	expectStep({Step::Climb, 260.f, 60.f, kRouteAlt, 2, false}, follower);

	reachStep(follower);
	expectStep({Step::Join, 200.f, 60.f, kRouteAlt, 2, false}, follower);
	expectLineFrom(260.f, 60.f);
}

// WHY: a fixed-wing circles around its goal, so a goal close to the fence does not suit it.
// WHAT: a rally point 29 m inside the maximum distance to Home: a multicopter uses it, a fixed-wing on a 60 m circle not, nor
// a VTOL that hovers now, as it can arrive in forward flight. After a quad-chute it cannot.
TEST_F(RtlRouteFixedWingTest, RallyPointNeedsRoomForTheCircle)
{
	setParam("GF_MAX_HOR_DIST", 280.f);
	_navigator.updateParams();
	moveTo(200.f, 60.f, kRouteAlt);
	const mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);

	struct Vehicle {
		uint8_t type;
		bool is_vtol;
		bool quadchute;
		bool uses_rally_point;
	};

	for (const Vehicle &vehicle : {
		     Vehicle{vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, false, false, true},
		     Vehicle{vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false, false, false},
		     Vehicle{vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, true, false, false},
		     Vehicle{vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, true, true, true}
	     }) {
		SCOPED_TRACE(::testing::Message() << "vehicle type " << static_cast<int>(vehicle.type) << ", VTOL " << vehicle.is_vtol
			     << ", quad-chute " << vehicle.quadchute);
		publishVehicle(false, true, vehicle.type, vehicle.is_vtol);
		_navigator.setFrontTransitionInhibited(vehicle.quadchute);
		RtlMissionSafePointFollow follower{&_navigator};
		follower.planRoute(mission);

		ASSERT_TRUE(follower.plan().valid());
		EXPECT_EQ(follower.plan().goal_type == mission_route::GoalType::kSafePoint, vehicle.uses_rally_point);
	}
}

// WHY: the distance-aware return failsafe compares the battery with this estimate, and a headwind makes the flight longer.
// WHAT: the route east, south and east to a rally point against 5 m/s from the east, at the airspeed of a fixed-wing.
TEST_F(RtlRouteFixedWingTest, EstimateCountsTheWindOnEachLeg)
{
	setParam("RTL_LAND_DELAY", 0.f);
	publishWindFromTheEast(5.f);
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(200.f, 60.f, kRouteAlt);
	const mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	follower.run(false);
	follower.planRoute(mission);
	ASSERT_TRUE(follower.plan().valid());

	const float headwind_speed = kAirspeed - 5.f;
	const float crosswind_speed = sqrtf(kAirspeed * kAirspeed - 5.f * 5.f);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate,
		    (140.f + 30.f) / headwind_speed + 100.f / crosswind_speed + 60.f / kSinkRate, 0.2f);
}

// WHAT: on the way to the circle only the 15 m left, the descent, the wait and the landing count.
TEST_F(RtlRouteFixedWingTest, EstimateOnTheWayToTheCircleCountsTheRemainingSteps)
{
	setParam("RTL_LAND_DELAY", 5.f);
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(200.f, 60.f, kRouteAlt);
	start(follower, loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2));

	for (int step = 0; step < 3; ++step) {
		reachStep(follower);
	}

	expectStep({Step::MoveToLoiter, 100.f, 230.f, kRouteAlt, 3, false}, follower);
	moveTo(100.f, 215.f, kRouteAlt);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, 15.f / kAirspeed + 60.f / kSinkRate + 5.f, 0.1f);
}

// On a shortcut from above the final leg, descent starts on the way to the circle, also in the active estimate.
TEST_F(RtlRouteFixedWingTest, EstimateKeepsTheDescentOnTheWayToTheCircle)
{
	setParam("RTL_LAND_DELAY", 0.f);
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(101.f, 215.f, kRouteAlt + 60.f);
	follower.run(false);
	follower.planRoute(loadRoute(squareMission(), {rallyPoint(100.f, 330.f)}, 3));
	const auto before = follower.calc_rtl_time_estimate();
	ASSERT_TRUE(before.valid);
	follower.run(true);
	ASSERT_EQ(FollowerPeer::workItem(follower), WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LOITER);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, before.time_estimate, 0.1f);
}

// WHAT: 10 m above the rally point it climbs to RTL_DESCEND_ALT on the circle before it lands, also without a delay.
TEST_F(RtlRouteFixedWingTest, EstimateCountsTheClimbOnTheCircle)
{
	setParam("RTL_LAND_DELAY", 0.f);
	setParam("RTL_DESCEND_ALT", 30.f);
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(100.f, 230.f + kLoiterRadius, kHomeAlt + 10.f);
	start(follower, loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 3));

	expectStep({Step::Wait, 100.f, 230.f, kHomeAlt + 30.f, 3, false}, follower);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate,
		    kLoiterRadius / kAirspeed + 20.f / kClimbRate + 30.f / kSinkRate, 0.1f);
}

// WHAT: at the mission landing it descends on the last leg, so the 100 m of that leg do not count on top of the descent.
TEST_F(RtlRouteFixedWingTest, EstimateCountsTheLandingLegOnce)
{
	RtlMissionSafePointFollow follower{&_navigator};
	moveTo(50.f, 210.f, kRouteAlt);
	const mission_s mission = loadRoute(squareMission(), {}, 3);
	follower.run(false);
	follower.planRoute(mission);
	ASSERT_EQ(follower.plan().goal_type, mission_route::GoalType::kMissionLand);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, (10.f + 50.f) / kAirspeed + 60.f / kSinkRate, 0.1f);
}

namespace
{

// Takeoff at Home and 500 m in hover, forward flight around a corner, 500 m in hover again and a landing.
std::vector<mission_item_s> vtolMission()
{
	std::vector<mission_item_s> items{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kRouteAlt, NAV_CMD_TAKEOFF),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 500.f, kRouteAlt),
		makeVtolTransitionItem(kVtolFw),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 1500.f, kRouteAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 500.f, 1500.f, kRouteAlt),
		makeVtolTransitionItem(kVtolMc),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 500.f, 1000.f, kRouteAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 500.f, 800.f, kHomeAlt, NAV_CMD_LAND),
	};

	for (mission_item_s &item : items) {
		item.yaw = NAN;
	}

	return items;
}

// The same without the change to hover: forward flight to above the landing.
std::vector<mission_item_s> vtolMissionInForwardFlight()
{
	std::vector<mission_item_s> items = vtolMission();
	items.erase(items.begin() + 5);
	return items;
}

// A landing approach of the rally point before it in the list, with a circle of 80 m.
mission_item_s landingApproach(float north_m, float east_m, float alt)
{
	mission_item_s item = makePositionItemFromOffset(kBaseLat, kBaseLon, north_m, east_m, alt, NAV_CMD_LOITER_TO_ALT);
	item.loiter_radius = 80.f;
	return item;
}

struct VtolCase {
	const char *test_name;
	std::vector<mission_item_s> items;
	bool in_forward_flight;
	float vehicle_north_m;
	float vehicle_east_m;
	int32_t current_seq;
	std::vector<mission_item_s> rally_points;
	float land_delay;
	std::vector<ExpectedStep> steps;
};

bool isTransition(Step step)
{
	return step == Step::FrontTransition || step == Step::BackTransition || step == Step::TransitionToLand;
}

} // namespace

class RtlRouteVtolTest : public RtlRouteTest, public ::testing::WithParamInterface<VtolCase>
{
protected:
	static constexpr float kLoiterRadius = 60.f;
	static constexpr float kAirspeed = 15.f;
	static constexpr float kSinkRate = 3.f;

	void SetUp() override
	{
		RtlRouteTest::SetUp();
		setParam("RTL_LOITER_RAD", kLoiterRadius);
		setParam("RTL_DESCEND_ALT", 30.f);
		setParam("FW_AIRSPD_TRIM", kAirspeed);
		setParam("FW_T_SINK_R_SP", kSinkRate);
	}

	void setFlightMode(bool forward_flight)
	{
		publishVehicle(false, true, forward_flight ? vehicle_status_s::VEHICLE_TYPE_FIXED_WING
			       : vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, true);
	}

	void setFrontTransition()
	{
		setFlightMode(false);
		_navigator.get_vstatus()->in_transition_to_fw = true;
		_navigator.get_vstatus()->in_transition_mode = true;
		_vehicle_status_pub.publish(*_navigator.get_vstatus());
	}

	void loadExclusionCircle(float north_m, float east_m, float radius_m)
	{
		const mission_route::Position center = makePositionFromOffset(kBaseLat, kBaseLon, north_m, east_m, 0.f);
		mission_fence_point_s circle{};
		circle.nav_cmd = NAV_CMD_FENCE_CIRCLE_EXCLUSION;
		circle.frame = navigator_mission_item_s::FRAME_GLOBAL;
		circle.lat = center.lat;
		circle.lon = center.lon;
		circle.circle_radius = radius_m;
		mission_stats_entry_s stats{};
		stats.opaque_id = ++_fence_id;
		stats.num_items = 1;
		stats.dataman_id = DM_KEY_FENCE_POINTS_0;
		ASSERT_TRUE(_dataman_client.writeSync(DM_KEY_FENCE_POINTS_0, 0, reinterpret_cast<uint8_t *>(&circle), sizeof(circle)));
		ASSERT_TRUE(_dataman_client.writeSync(DM_KEY_FENCE_POINTS_STATE, 0, reinterpret_cast<uint8_t *>(&stats), sizeof(stats)));
		_navigator.get_geofence().updateFence();
		loadFence();
	}

	// Also turns to the heading of the step and changes the flight mode.
	void reachVtolStep(RtlMissionSafePointFollow &follower)
	{
		const mission_item_s &item = FollowerPeer::missionItem(follower);

		if (item.nav_cmd == NAV_CMD_DO_VTOL_TRANSITION) {
			setFlightMode(item.params[0] > kVtolMc);
			follower.run(true);
			return;
		}

		if (PX4_ISFINITE(item.yaw)) {
			_navigator.get_local_position()->heading = item.yaw;
		}

		reachStep(follower);
	}

	uint32_t _fence_id{0}; ///< an upload has its own, else the geofence keeps the loaded items
};

// WHY: a VTOL returns along its mission in the flight mode of each leg, and lands vertically like the direct Return.
// WHAT: it changes the flight mode where the mission does, backward in reverse, and turns to the next leg before a change to
// forward flight. In forward flight it descends and waits on a circle around the goal, then changes to hover above it.
TEST_P(RtlRouteVtolTest, FliesEachLegInItsFlightModeAndLandsInHover)
{
	const VtolCase &c = GetParam();
	setParam("RTL_LAND_DELAY", c.land_delay);
	RtlMissionSafePointFollow follower{&_navigator};
	setFlightMode(c.in_forward_flight);
	moveTo(c.vehicle_north_m, c.vehicle_east_m, kRouteAlt);
	start(follower, loadRoute(c.items, c.rally_points, c.current_seq));
	int32_t reported = _navigator.get_mission_result()->seq_reached;

	for (size_t i = 0; i < c.steps.size(); ++i) {
		const ExpectedStep &expected = c.steps[i];
		SCOPED_TRACE(::testing::Message() << "step " << i << ": " << stepName(expected.step));
		expectStep(expected, follower, c.land_delay);

		// The point flown to after this step: a turn and a transition happen on the way there.
		const ExpectedStep *flown_next = nullptr;

		for (size_t j = i + 1; j < c.steps.size() && !flown_next; ++j) {
			flown_next = (c.steps[j].step == Step::Align || isTransition(c.steps[j].step)) ? nullptr : &c.steps[j];
		}

		const position_setpoint_s &next = _navigator.get_position_setpoint_triplet()->next;

		if (expected.step == Step::Align || expected.step == Step::FrontTransition || expected.step == Step::BackTransition
		    || (expected.step == Step::Join && c.steps[i + 1].step == Step::Align)) {
			// It stops at the branch-in point and stands still while it turns.
			EXPECT_FALSE(next.valid);

		} else if (expected.step == Step::Join || expected.step == Step::Route || expected.step == Step::BranchOff) {
			float north_m = NAN;
			float east_m = NAN;
			offsetOf(next.lat, next.lon, north_m, east_m);
			EXPECT_TRUE(next.valid);
			EXPECT_NEAR(north_m, flown_next->north_m, 1.f);
			EXPECT_NEAR(east_m, flown_next->east_m, 1.f);
		}

		const mission_item_s &item = FollowerPeer::missionItem(follower);

		if (expected.step == Step::Align) {
			EXPECT_TRUE(item.force_heading);
			EXPECT_NEAR(matrix::wrap_pi(item.yaw - atan2f(flown_next->east_m - expected.east_m, flown_next->north_m - expected.north_m)),
				    0.f, 0.01f);

		} else if (!isTransition(expected.step)) {
			// Only before a change to hover it slows down on the way to the point.
			const Step following = i + 1 < c.steps.size() ? c.steps[i + 1].step : Step::Land;
			EXPECT_EQ(item.vtol_back_transition, following == Step::BackTransition || following == Step::TransitionToLand);
		}

		EXPECT_EQ(follower.isLanding(), expected.step == Step::MoveToLoiter || expected.step == Step::Wait
			  || expected.step == Step::MoveToLand || expected.step == Step::TransitionToLand || expected.step == Step::Land);

		reachVtolStep(follower);
		reported = expected.reports_reached ? expected.index : reported;
		EXPECT_EQ(_navigator.get_mission_result()->seq_reached, reported);
	}

	if (c.land_delay < 0.f) {
		expectStep(c.steps.back(), follower, c.land_delay);

	} else {
		EXPECT_EQ(FollowerPeer::missionItem(follower).nav_cmd, NAV_CMD_IDLE);
	}
}

static const VtolCase kVtolCases[] = {
	{
		"ForwardFlightToRallyPoint", vtolMission(), true, 10.f, 1000.f, 3, {rallyPoint(300.f, 1530.f)}, 5.f, {
			{Step::Join, 0.f, 1000.f, kRouteAlt, 3, false},
			{Step::Route, 0.f, 1500.f, kRouteAlt, 3, true},
			{Step::BranchOff, 300.f, 1500.f, kRouteAlt, 4, false},
			{Step::MoveToLoiter, 300.f, 1530.f, kRouteAlt, 4, false},
			{Step::Wait, 300.f, 1530.f, kHomeAlt + 30.f, 4, false},
			// The vehicle is 3 m low on the circle. Above the goal it does not wait again.
			{Step::MoveToLand, 300.f, 1530.f, kHomeAlt + 27.f, 4, false},
			{Step::TransitionToLand, 300.f, 1530.f, kHomeAlt + 27.f, 4, false},
			{Step::Land, 300.f, 1530.f, kHomeAlt, 4, false},
		}
	},
	{
		"ForwardFlightToRallyPointHolds", vtolMission(), true, 10.f, 1000.f, 3, {rallyPoint(300.f, 1530.f)}, -1.f, {
			{Step::Join, 0.f, 1000.f, kRouteAlt, 3, false},
			{Step::Route, 0.f, 1500.f, kRouteAlt, 3, true},
			{Step::BranchOff, 300.f, 1500.f, kRouteAlt, 4, false},
			{Step::MoveToLoiter, 300.f, 1530.f, kRouteAlt, 4, false},
			{Step::Wait, 300.f, 1530.f, kHomeAlt + 30.f, 4, false},
		}
	},
	// Started on the leg to the rally point: it does not climb back to that leg after the circle.
	{
		"ForwardFlightOnTheLegToTheRallyPoint", vtolMission(), true, 300.f, 1600.f, 4, {rallyPoint(300.f, 1800.f)}, 5.f, {
			{Step::MoveToLoiter, 300.f, 1800.f, kRouteAlt, 4, false},
			{Step::Wait, 300.f, 1800.f, kHomeAlt + 30.f, 4, false},
			{Step::MoveToLand, 300.f, 1800.f, kHomeAlt + 27.f, 4, false},
			{Step::TransitionToLand, 300.f, 1800.f, kHomeAlt + 27.f, 4, false},
			{Step::Land, 300.f, 1800.f, kHomeAlt, 4, false},
		}
	},
	{
		"ForwardFlightToHoverNearTheRallyPoint", vtolMission(), true, 0.f, 1000.f, 3, {rallyPoint(470.f, 1350.f)}, 0.f, {
			{Step::Join, 0.f, 1000.f, kRouteAlt, 3, false},
			{Step::Route, 0.f, 1500.f, kRouteAlt, 3, true},
			{Step::Route, 500.f, 1500.f, kRouteAlt, 4, true},
			{Step::BackTransition, 500.f, 1500.f, kRouteAlt, 6, false},
			{Step::BranchOff, 500.f, 1350.f, kRouteAlt, 6, false},
			{Step::MoveToLand, 470.f, 1350.f, kRouteAlt, 6, false},
			{Step::Land, 470.f, 1350.f, kHomeAlt, 6, false},
		}
	},
	// Backward, the change to forward flight at item 1 becomes a change to hover.
	{
		"ForwardFlightBackToHoverAndHome", vtolMission(), true, 0.f, 1000.f, 3, {}, 5.f, {
			{Step::Join, 0.f, 1000.f, kRouteAlt, 1, false},
			{Step::Route, 0.f, 500.f, kRouteAlt, 1, true},
			{Step::BackTransition, 0.f, 500.f, kRouteAlt, 0, false},
			{Step::BranchOff, 0.f, 0.f, kRouteAlt, 0, false},
			{Step::Wait, 0.f, 0.f, kHomeAlt + 30.f, 0, false},
			{Step::Land, 0.f, 0.f, kHomeAlt, 0, false},
		}
	},
	// Backward, the change to hover at item 4 becomes a change to forward flight.
	{
		"HoverBackToForwardFlight", vtolMission(), false, 500.f, 1200.f, 6, {rallyPoint(-30.f, 800.f)}, 0.f, {
			{Step::Join, 500.f, 1200.f, kRouteAlt, 4, false},
			{Step::Route, 500.f, 1500.f, kRouteAlt, 4, true},
			{Step::Align, 500.f, 1500.f, kRouteAlt, 3, false},
			{Step::FrontTransition, 500.f, 1500.f, kRouteAlt, 3, false},
			{Step::Route, 0.f, 1500.f, kRouteAlt, 3, true},
			{Step::BranchOff, 0.f, 800.f, kRouteAlt, 1, false},
			{Step::MoveToLoiter, -30.f, 800.f, kRouteAlt, 1, false},
			{Step::Wait, -30.f, 800.f, kHomeAlt + 30.f, 1, false},
			{Step::MoveToLand, -30.f, 800.f, kHomeAlt + 27.f, 1, false},
			{Step::TransitionToLand, -30.f, 800.f, kHomeAlt + 27.f, 1, false},
			{Step::Land, -30.f, 800.f, kHomeAlt, 1, false},
		}
	},
	// In hover beside a forward flight leg, for example after Hold: it joins the leg, then changes the flight mode twice.
	{
		"HoverToMissionLanding", vtolMission(), false, 100.f, 1510.f, 4, {}, 5.f, {
			{Step::Join, 100.f, 1500.f, kRouteAlt, 4, false},
			{Step::Align, 100.f, 1500.f, kRouteAlt, 4, false},
			{Step::FrontTransition, 100.f, 1500.f, kRouteAlt, 4, false},
			{Step::Route, 500.f, 1500.f, kRouteAlt, 4, true},
			{Step::BackTransition, 500.f, 1500.f, kRouteAlt, 6, false},
			{Step::Route, 500.f, 1000.f, kRouteAlt, 6, true},
			{Step::MoveToLand, 500.f, 800.f, kRouteAlt, 7, false},
			{Step::Land, 500.f, 800.f, kHomeAlt, 7, true},
		}
	},
	// Joined on the leg where Return leaves the route.
	{
		"HoverOnTheBranchOffLeg", vtolMission(), false, 0.f, 1400.f, 3, {rallyPoint(-30.f, 800.f)}, -1.f, {
			{Step::Join, 0.f, 1400.f, kRouteAlt, 1, false},
			{Step::Align, 0.f, 1400.f, kRouteAlt, 1, false},
			{Step::FrontTransition, 0.f, 1400.f, kRouteAlt, 1, false},
			{Step::BranchOff, 0.f, 800.f, kRouteAlt, 1, false},
			{Step::MoveToLoiter, -30.f, 800.f, kRouteAlt, 1, false},
			{Step::Wait, -30.f, 800.f, kHomeAlt + 30.f, 1, false},
		}
	},
	{
		"ForwardFlightOntoAHoverLeg", vtolMission(), true, 490.f, 1200.f, 6, {}, 0.f, {
			{Step::Join, 500.f, 1200.f, kRouteAlt, 6, false},
			{Step::BackTransition, 500.f, 1200.f, kRouteAlt, 6, false},
			{Step::Route, 500.f, 1000.f, kRouteAlt, 6, true},
			{Step::MoveToLand, 500.f, 800.f, kRouteAlt, 7, false},
			{Step::Land, 500.f, 800.f, kHomeAlt, 7, true},
		}
	},
	{
		"ForwardFlightToMissionLanding", vtolMissionInForwardFlight(), true, 500.f, 1200.f, 5, {}, 5.f, {
			{Step::Join, 500.f, 1200.f, kRouteAlt, 5, false},
			{Step::Route, 500.f, 1000.f, kRouteAlt, 5, true},
			{Step::MoveToLand, 500.f, 800.f, kRouteAlt, 6, false},
			{Step::TransitionToLand, 500.f, 800.f, kRouteAlt, 6, false},
			{Step::Land, 500.f, 800.f, kHomeAlt, 6, true},
		}
	},
	// Return starts on a fixed-wing leg with only 130 m left to the rally point.
	{
		"HoverNearTheRallyPoint", vtolMission(), false, 0.f, 900.f, 3, {rallyPoint(30.f, 800.f)}, 5.f, {
			{Step::Join, 0.f, 900.f, kRouteAlt, 1, false},
			{Step::Align, 0.f, 900.f, kRouteAlt, 1, false},
			{Step::FrontTransition, 0.f, 900.f, kRouteAlt, 1, false},
			{Step::BranchOff, 0.f, 800.f, kRouteAlt, 1, false},
			{Step::MoveToLoiter, 30.f, 800.f, kRouteAlt, 1, false},
			{Step::Wait, 30.f, 800.f, kHomeAlt + 30.f, 1, false},
			{Step::MoveToLand, 30.f, 800.f, kHomeAlt + 27.f, 1, false},
			{Step::TransitionToLand, 30.f, 800.f, kHomeAlt + 27.f, 1, false},
			{Step::Land, 30.f, 800.f, kHomeAlt, 1, false},
		}
	},
	// Flying back over the hover leg, Return switches to fixed-wing mode at the waypoint.
	{
		"HoverBackToARallyPointNearby", vtolMission(), false, 500.f, 1200.f, 6, {rallyPoint(400.f, 1530.f)}, 0.f, {
			{Step::Join, 500.f, 1200.f, kRouteAlt, 4, false},
			{Step::Route, 500.f, 1500.f, kRouteAlt, 4, true},
			{Step::Align, 500.f, 1500.f, kRouteAlt, 3, false},
			{Step::FrontTransition, 500.f, 1500.f, kRouteAlt, 3, false},
			{Step::BranchOff, 400.f, 1500.f, kRouteAlt, 3, false},
			{Step::MoveToLoiter, 400.f, 1530.f, kRouteAlt, 3, false},
			{Step::Wait, 400.f, 1530.f, kHomeAlt + 30.f, 3, false},
			{Step::MoveToLand, 400.f, 1530.f, kHomeAlt + 27.f, 3, false},
			{Step::TransitionToLand, 400.f, 1530.f, kHomeAlt + 27.f, 3, false},
			{Step::Land, 400.f, 1530.f, kHomeAlt, 3, false},
		}
	},
	// 42 m from the rally point: in hover it is not at the goal yet, in forward flight it is already on the circle.
	{
		"HoverBesideTheRallyPoint", vtolMission(), false, 60.f, 830.f, 3, {rallyPoint(30.f, 800.f)}, 0.f, {
			{Step::Join, 0.f, 830.f, kRouteAlt, 1, false},
			{Step::Align, 0.f, 830.f, kRouteAlt, 1, false},
			{Step::FrontTransition, 0.f, 830.f, kRouteAlt, 1, false},
			{Step::BranchOff, 0.f, 800.f, kRouteAlt, 1, false},
			{Step::MoveToLoiter, 30.f, 800.f, kRouteAlt, 1, false},
			{Step::Wait, 30.f, 800.f, kHomeAlt + 30.f, 1, false},
			{Step::MoveToLand, 30.f, 800.f, kHomeAlt + 27.f, 1, false},
			{Step::TransitionToLand, 30.f, 800.f, kHomeAlt + 27.f, 1, false},
			{Step::Land, 30.f, 800.f, kHomeAlt, 1, false},
		}
	},
	{
		"ForwardFlightBesideTheRallyPoint", vtolMission(), true, 60.f, 830.f, 3, {rallyPoint(30.f, 800.f)}, 0.f, {
			{Step::Wait, 30.f, 800.f, kHomeAlt + 30.f, 1, false},
			{Step::MoveToLand, 30.f, 800.f, kHomeAlt + 27.f, 1, false},
			{Step::TransitionToLand, 30.f, 800.f, kHomeAlt + 27.f, 1, false},
			{Step::Land, 30.f, 800.f, kHomeAlt, 1, false},
		}
	},
	// With a landing approach it first flies level to the circle there.
	{
		"ForwardFlightBesideTheRallyPointWithAnApproach", vtolMission(), true, 60.f, 830.f, 3,
		{rallyPoint(30.f, 800.f), landingApproach(30.f, 1100.f, kHomeAlt + 20.f)}, -1.f, {
			{Step::MoveToLoiter, 30.f, 1100.f, kRouteAlt, 1, false},
			{Step::Wait, 30.f, 1100.f, kHomeAlt + 20.f, 1, false},
		}
	},
};

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RtlRouteVtolTest,
	::testing::ValuesIn(kVtolCases),
	[](const ::testing::TestParamInfo<VtolCase> &param_info)
{
	return std::string(param_info.param.test_name);
});

// Within the waypoint acceptance radius, face the following waypoint before a front transition.
// At a branch-off point, the VTOL still turns along the route before flying to the branch-off point.
TEST_F(RtlRouteVtolTest, TurnsAlongTheRouteBeforeAFrontTransition)
{
	struct Row {
		const char *name;
		float north_m;
		float east_m;
		mission_item_s rally_point;
		float heading_deg;
		ExpectedStep after_transition;
	};

	const Row rows[] {
		{"20 m before the corner", -20.f, 1480.f, rallyPoint(300.f, 1530.f), 90.f, {Step::Route, 0.f, 1500.f, kRouteAlt, 3, true}},
		{"5 m before the corner", -20.f, 1495.f, rallyPoint(300.f, 1530.f), 0.f, {Step::BranchOff, 300.f, 1500.f, kRouteAlt, 4, false}},
		{"5 m before the corner, backward", 5.f, 1520.f, rallyPoint(-30.f, 800.f), -90.f, {Step::BranchOff, 0.f, 800.f, kRouteAlt, 1, false}},
		{"5 m before the corner, near the branch-off point", 20.f, 1495.f, rallyPoint(-400.f, 1497.f), 0.f, {Step::BranchOff, 0.f, 1497.f, kRouteAlt, 3, false}},
		{"at the branch-off point", 480.f, 1300.f, rallyPoint(900.f, 1300.f), -90.f, {Step::BranchOff, 500.f, 1300.f, kRouteAlt, 5, false}},
	};

	uint32_t mission_id = 40;

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		RtlMissionSafePointFollow follower{&_navigator};
		setFlightMode(false);
		moveTo(row.north_m, row.east_m, kRouteAlt);
		start(follower, loadRoute(vtolMissionInForwardFlight(), {row.rally_point}, 3, ++mission_id));
		ASSERT_EQ(follower.plan().vtol_transition_action, mission_route::VtolTransitionAction::kFrontTransition);

		reachVtolStep(follower);
		const mission_item_s &item = FollowerPeer::missionItem(follower);
		EXPECT_TRUE(item.force_heading);
		EXPECT_NEAR(item.yaw, math::radians(row.heading_deg), 0.02f);

		reachVtolStep(follower);
		reachVtolStep(follower);
		expectStep(row.after_transition, follower);
	}
}

// WHY: a quad-chute can happen at any time, also on the circle around the goal, and the vehicle must still land at the goal.
// WHAT: after a quad-chute on the way to the circle or on it, the VTOL waits once above the goal in hover and lands there.
TEST_F(RtlRouteVtolTest, QuadchuteNearTheGoalLandsInHover)
{
	setParam("RTL_LAND_DELAY", 5.f);
	const mission_s mission = loadRoute(vtolMission(), {rallyPoint(300.f, 1530.f)}, 3);

	for (const Step quadchute_step : {Step::MoveToLoiter, Step::Wait}) {
		SCOPED_TRACE(stepName(quadchute_step));
		RtlMissionSafePointFollow follower{&_navigator};
		setFlightMode(true);
		moveTo(0.f, 1000.f, kRouteAlt);
		start(follower, mission);

		for (int step = 0; step < (quadchute_step == Step::Wait ? 4 : 3); ++step) {
			reachVtolStep(follower);
		}

		setFlightMode(false);

		if (quadchute_step == Step::MoveToLoiter) {
			expectStep({Step::MoveToLoiter, 300.f, 1530.f, kRouteAlt, 4, false}, follower);
			reachVtolStep(follower);
		}

		expectStep({Step::Wait, 300.f, 1530.f, kHomeAlt + 30.f, 4, false}, follower, 5.f);
		reachVtolStep(follower);
		expectStep({Step::Land, 300.f, 1530.f, kHomeAlt, 4, false}, follower);
	}
}

// WHY: the back transition can end beside the goal, and lower than it started.
// WHAT: 40 m beside the goal and 5 m low, the VTOL hovers to above the goal at any altitude, does not wait again, and lands,
// with RTL_PLD_MD as a precision landing. The next Return waits again.
TEST_F(RtlRouteVtolTest, BackTransitionBesideTheGoalLandsAboveIt)
{
	setParam("RTL_LAND_DELAY", 5.f);
	const mission_s mission = loadRoute(vtolMission(), {rallyPoint(300.f, 1530.f)}, 4);
	RtlMissionSafePointFollow follower{&_navigator};

	for (const int32_t precision_landing : {0, 1}) {
		SCOPED_TRACE(precision_landing);
		setParam("RTL_PLD_MD", precision_landing);
		setFlightMode(true);
		moveTo(300.f, 1530.f + kLoiterRadius, kHomeAlt + 30.f);
		start(follower, mission);
		expectStep({Step::Wait, 300.f, 1530.f, kHomeAlt + 30.f, 3, false}, follower, 5.f);
		reachVtolStep(follower);
		reachVtolStep(follower);
		expectStep({Step::TransitionToLand, 300.f, 1530.f, kHomeAlt + 27.f, 3, false}, follower);

		moveTo(300.f, 1490.f, kHomeAlt + 22.f);
		setFlightMode(false);
		follower.run(true);
		expectStep({Step::MoveToLand, 300.f, 1530.f, kHomeAlt + 27.f, 3, false}, follower);
		EXPECT_FLOAT_EQ(currentSetpoint().alt_acceptance_radius, FLT_MAX);
		EXPECT_FALSE(_navigator.get_position_setpoint_triplet()->previous.valid);

		reachVtolStep(follower);
		expectStep({precision_landing ? Step::PrecisionLand : Step::Land, 300.f, 1530.f, kHomeAlt, 3, false}, follower);
	}
}

// WHY: landing approaches let a VTOL come in against the wind, and the direct Return uses them too.
// WHAT: in forward flight, it descends and waits at the approach downwind of the rally point, and leaves the circle towards the
// rally point. In hover, it flies straight to the rally point and waits there. A fixed-wing has no use for the approaches.
TEST_F(RtlRouteVtolTest, ForwardFlightDescendsAtTheLandingApproach)
{
	setParam("RTL_LAND_DELAY", 5.f);
	uORB::Publication<wind_s> wind_pub{ORB_ID(wind)};
	wind_s wind{};
	wind.windspeed_east = -5.f;
	wind_pub.publish(wind);
	RtlMissionSafePointFollow follower{&_navigator};
	wind.windspeed_east = 5.f; // it turns before Return is planned
	wind_pub.publish(wind);
	const mission_s mission = loadRoute(vtolMission(), {rallyPoint(300.f, 1530.f), landingApproach(300.f, 1230.f, kHomeAlt + 20.f),
					    landingApproach(300.f, 1830.f, kHomeAlt + 40.f)
							   }, 3);
	setFlightMode(true);
	moveTo(0.f, 1000.f, kRouteAlt);
	follower.run(false);
	follower.planRoute(mission);
	// To the branch-off point, to the approach, 20 m down on its circle, 5 s, to the rally point and down in hover.
	const std::vector<Leg> hover_descent{{0.f, -40.f, 0.f}};
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate,
		    (500.f + 300.f + 330.f) / kAirspeed + 20.f / kSinkRate + 5.f + 300.f / kAirspeed + expectedTime(hover_descent), 0.2f);

	start(follower, mission);
	reachVtolStep(follower);
	reachVtolStep(follower);
	reachVtolStep(follower);
	expectStep({Step::MoveToLoiter, 300.f, 1830.f, kRouteAlt, 4, false}, follower);
	EXPECT_FLOAT_EQ(currentSetpoint().loiter_radius, 80.f);
	reachVtolStep(follower);
	expectStep({Step::Wait, 300.f, 1830.f, kHomeAlt + 40.f, 4, false}, follower, 5.f);
	EXPECT_FLOAT_EQ(currentSetpoint().loiter_radius, 80.f);

	// The wait is over, but it still flies away from the rally point.
	_navigator.get_local_position()->vy = kAirspeed;
	reachVtolStep(follower);
	expectStep({Step::Wait, 300.f, 1830.f, kHomeAlt + 40.f, 4, false}, follower, 5.f);
	_navigator.get_local_position()->vy = -kAirspeed;
	_navigator.get_local_position()->vx = -4.f;
	reachVtolStep(follower);
	expectStep({Step::MoveToLand, 300.f, 1530.f, kHomeAlt + 37.f, 4, false}, follower);
	EXPECT_TRUE(FollowerPeer::missionItem(follower).vtol_back_transition);

	// Start in hover at the branch-off point, with only the leg to the rally point left.
	setFlightMode(false);
	moveTo(300.f, 1500.f, kRouteAlt);
	start(follower, mission);
	expectStep({Step::MoveToLand, 300.f, 1530.f, kRouteAlt, 4, false}, follower);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate,
	expectedTime({{30.f, 0.f, 0.f}, {0.f, -30.f, 5.f}, {0.f, -30.f, 0.f}}), 0.2f);
	reachVtolStep(follower);
	expectStep({Step::Wait, 300.f, 1530.f, kHomeAlt + 30.f, 4, false}, follower, 5.f);

	publishVehicle(false, true, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	publishLocalPosition(kAirspeed);
	moveTo(0.f, 1000.f, kRouteAlt);
	start(follower, mission);
	reachStep(follower);
	reachStep(follower);
	reachStep(follower);
	expectStep({Step::MoveToLoiter, 300.f, 1530.f, kRouteAlt, 4, false}, follower);
}

// WHY: Return often goes back where the vehicle came from. In forward flight, that needs space to turn around.
// WHAT: 24 m from an area beside its circle, a VTOL turns on the circle in calm air. With 6 m/s of wind, towards the area or along it,
// without a wind estimate, or with a roll limit that only allows wide turns, the circle does not fit, so it turns in hover. If it
// cannot reach the heading there, it goes on in hover.
TEST_F(RtlRouteVtolTest, TurnsAroundBeforeTheRoute)
{
	struct Row {
		const char *name;
		bool wind_known;
		float wind_north;
		float wind_east;
		bool heading_reached;
		std::vector<ExpectedStep> steps;
		float roll_limit_deg{50.f};
	};

	const ExpectedStep circle{Step::UTurn, 0.f, 1396.f, kRouteAlt, 1, false};
	const ExpectedStep brake{Step::UTurnInHover, 0.f, 1356.f, kRouteAlt, 1, false};
	const ExpectedStep stop{Step::Stop, 0.f, 1350.f, kRouteAlt, 1, false};
	const ExpectedStep align{Step::Align, 0.f, 1350.f, kRouteAlt, 1, false};
	const ExpectedStep front_transition{Step::FrontTransition, 0.f, 1350.f, kRouteAlt, 1, false};
	const ExpectedStep join{Step::Join, 0.f, 1300.f, kRouteAlt, 1, false};
	const ExpectedStep branch_off{Step::BranchOff, 0.f, 600.f, kRouteAlt, 1, false};
	const Row rows[] {
		{"calm", true, 0.f, 0.f, true, {circle, join, branch_off}},
		{"6 m/s of wind towards the area", true, 0.f, 6.f, true, {brake, stop, align, front_transition, join, branch_off}},
		{"6 m/s of wind along the area", true, 6.f, 0.f, true, {brake, stop, align, front_transition, join, branch_off}},
		{"6 m/s of wind away from the area", true, 0.f, -6.f, true, {circle, join, branch_off}},
		{"wind unknown", false, 0.f, 0.f, true, {brake, stop, align, front_transition, join, branch_off}},
		{"6 m/s of wind, heading not reached", true, 0.f, 6.f, false, {brake, stop, align, join, branch_off}},
		{"calm, 20 degrees of roll", true, 0.f, 0.f, true, {brake, stop, align, front_transition, join, branch_off}, 20.f},
	};

	loadExclusionCircle(0.f, 1600.f, 100.f);
	_navigator.setBackTransitionDeceleration(2.f);
	uORB::Publication<wind_s> wind_pub{ORB_ID(wind)};
	uint32_t mission_id = 60;

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		wind_s wind{};
		wind.timestamp = row.wind_known ? hrt_absolute_time() : 0;
		wind.windspeed_north = row.wind_north;
		wind.windspeed_east = row.wind_east;
		wind_pub.publish(wind);
		_navigator.setRollLimit(row.roll_limit_deg);

		// Flying east, with the rally point behind.
		RtlMissionSafePointFollow follower{&_navigator};
		setFlightMode(true);
		moveTo(0.f, 1300.f, kRouteAlt);
		publishLocalPosition(kAirspeed);
		start(follower, loadRoute(vtolMissionInForwardFlight(), {rallyPoint(100.f, 600.f)}, 3, ++mission_id));

		for (const ExpectedStep &step : row.steps) {
			SCOPED_TRACE(stepName(step.step));
			expectStep(step, follower);

			if (step.step == Step::UTurn) {
				// It leaves the circle towards the branch-in point, not towards the branch-off point after it.
				float north_m = NAN;
				float east_m = NAN;
				offsetOf(_navigator.get_position_setpoint_triplet()->next.lat, _navigator.get_position_setpoint_triplet()->next.lon,
					 north_m, east_m);
				EXPECT_NEAR(east_m, join.east_m, 1.f);
				publishLocalPosition(-kAirspeed);

			} else if (step.step == Step::UTurnInHover) {
				moveTo(0.f, stop.east_m, kRouteAlt);
				publishLocalPosition();

			} else if (step.step == Step::Align) {
				EXPECT_NEAR(FollowerPeer::missionItem(follower).yaw, -M_PI_2_F, 0.01f);
			}

			if (step.step == Step::Align && !row.heading_reached) {
				follower.run(true); // the timeout starts
				setParam("MIS_YAW_TMT", 0.f);
				_navigator.updateParams();
				follower.run(true);

			} else {
				reachVtolStep(follower);
			}
		}
	}
}

// WHY: a quad-chute can happen 300 m beside the rally point, on the way to its landing approach or on the circle there.
// WHAT: the VTOL hovers from the approach to above the rally point before it lands.
TEST_F(RtlRouteVtolTest, QuadchuteAtTheLandingApproachLandsAtTheRallyPoint)
{
	setParam("RTL_LAND_DELAY", 0.f);
	const mission_s mission = loadRoute(vtolMission(), {rallyPoint(300.f, 1530.f), landingApproach(300.f, 1830.f, kHomeAlt + 40.f)}, 3);

	for (const Step quadchute_step : {Step::MoveToLoiter, Step::Wait}) {
		SCOPED_TRACE(stepName(quadchute_step));
		const float approach_alt = quadchute_step == Step::Wait ? kHomeAlt + 40.f : kRouteAlt;
		RtlMissionSafePointFollow follower{&_navigator};
		setFlightMode(true);
		moveTo(0.f, 1000.f, kRouteAlt);
		start(follower, mission);

		for (int step = 0; step < (quadchute_step == Step::Wait ? 4 : 3); ++step) {
			reachVtolStep(follower);
		}

		setFlightMode(false);
		expectStep({quadchute_step, 300.f, 1830.f, approach_alt, 4, false}, follower);
		reachVtolStep(follower);
		expectStep({Step::MoveToLand, 300.f, 1530.f, approach_alt, 4, false}, follower);
		reachVtolStep(follower);
		expectStep({Step::Land, 300.f, 1530.f, kHomeAlt, 4, false}, follower);
	}
}

// WHY: Return adds the legs over a landing approach to the route, so they must keep inside the fence like its other legs.
// WHAT: with an exclusion area on the leg to the approach, on its circle, or on the leg from there to the rally point, the VTOL
// circles around the rally point instead. The approach is uploaded without a radius, so its circle has RTL_LOITER_RAD. It is
// higher than the leg to it, and the VTOL does not climb.
TEST_F(RtlRouteVtolTest, FenceBlocksALandingApproach)
{
	mission_item_s approach = landingApproach(0.f, 1700.f, kRouteAlt + 20.f);
	approach.loiter_radius = 0.f;
	const mission_s mission = loadRoute(vtolMission(), {rallyPoint(300.f, 1700.f), approach}, 3);

	struct Row {
		const char *exclusion_area;
		float north_m;
		float east_m;
		bool starts_on_rally_leg; // and flies straight from there to the approach
		bool uses_approach;
	};

	for (const Row &row : {
		     Row{"far away", 1000.f, 0.f, false, true}, Row{"on the leg to the approach", 150.f, 1600.f, false, false},
		     Row{"on its circle", -70.f, 1700.f, false, false}, Row{"on the leg to the rally point", 150.f, 1700.f, false, false},
		     Row{"on the way to the approach", 150.f, 1650.f, true, false},
		     Row{"on the leg from the route", 150.f, 1600.f, true, true}
	     }) {
		SCOPED_TRACE(row.exclusion_area);
		loadExclusionCircle(row.north_m, row.east_m, 20.f);
		RtlMissionSafePointFollow follower{&_navigator};
		setFlightMode(true);
		moveTo(row.starts_on_rally_leg ? 300.f : 0.f, row.starts_on_rally_leg ? 1600.f : 1000.f, kRouteAlt);
		start(follower, mission);

		if (!row.starts_on_rally_leg) {
			reachVtolStep(follower);
			reachVtolStep(follower);
			expectStep({Step::BranchOff, 300.f, 1500.f, kRouteAlt, 4, false}, follower);
			reachVtolStep(follower);
		}

		const float circle_north_m = row.uses_approach ? 0.f : 300.f;
		expectStep({Step::MoveToLoiter, circle_north_m, 1700.f, kRouteAlt, 4, false}, follower);
		EXPECT_FLOAT_EQ(currentSetpoint().loiter_radius, kLoiterRadius);
		reachVtolStep(follower);
		expectStep({Step::Wait, circle_north_m, 1700.f, row.uses_approach ? kRouteAlt : kHomeAlt + 30.f, 4, false}, follower);
	}
}

// WHY: with RTL_APPR_FORCE 1, a VTOL in forward flight only lands where it has a landing approach. A VTOL that hovers after a
// quad-chute needs none, and takes the closest rally point. So does a fixed-wing.
TEST_F(RtlRouteVtolTest, ForcedLandingApproachSkipsOtherRallyPoints)
{
	const mission_s mission = loadRoute(vtolMission(), {rallyPoint(30.f, 1200.f), rallyPoint(300.f, 1530.f),
					    landingApproach(300.f, 1830.f, kHomeAlt + 40.f)
							   }, 3);
	moveTo(0.f, 1000.f, kRouteAlt);

	struct Row {
		int32_t force_approach;
		bool is_vtol;
		bool quadchute;
		int safe_point_index;
	};

	for (const Row &row : {Row{0, true, false, 0}, Row{1, true, false, 1}, Row{1, true, true, 0}, Row{1, false, false, 0}}) {
		SCOPED_TRACE(::testing::Message() << "RTL_APPR_FORCE " << row.force_approach << ", VTOL " << row.is_vtol << ", quad-chute "
			     << row.quadchute);
		setParam("RTL_APPR_FORCE", row.force_approach);
		_navigator.setFrontTransitionInhibited(row.quadchute);
		publishVehicle(false, true, row.quadchute ? vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
			       : vehicle_status_s::VEHICLE_TYPE_FIXED_WING, row.is_vtol);
		RtlMissionSafePointFollow follower{&_navigator};
		follower.planRoute(mission);
		ASSERT_EQ(follower.plan().goal_type, mission_route::GoalType::kSafePoint);
		EXPECT_EQ(follower.plan().safe_point_index, row.safe_point_index);
	}
}

// WHY: a VTOL already accelerating along the route can finish its front transition.
// WHAT: it joins and flies on without a new transition, even after planning again. It brakes at the later hover leg.
TEST_F(RtlRouteVtolTest, ContinuesFrontTransitionAlongRoute)
{
	RtlMissionSafePointFollow follower{&_navigator};
	setFrontTransition();
	publishLocalPosition(kAirspeed);
	moveTo(0.f, 1000.f, kRouteAlt);
	const mission_s mission = loadRoute(vtolMission(), {rallyPoint(470.f, 1350.f)}, 3);
	start(follower, mission);
	expectStep({Step::Join, 0.f, 1000.f, kRouteAlt, 3, false}, follower);
	follower.planRoute(mission);
	EXPECT_EQ(follower.plan().vtol_transition_action, mission_route::VtolTransitionAction::kNone);
	reachVtolStep(follower);
	expectStep({Step::Route, 0.f, 1500.f, kRouteAlt, 3, true}, follower);
	setFlightMode(true);
	reachVtolStep(follower);
	reachVtolStep(follower);
	expectStep({Step::BackTransition, 500.f, 1500.f, kRouteAlt, 6, false}, follower);
}

TEST_F(RtlRouteVtolTest, BrakesBeforeTheHoverLegWhileStillInFrontTransition)
{
	RtlMissionSafePointFollow follower{&_navigator};
	setFrontTransition();
	publishLocalPosition(kAirspeed);
	_navigator.setBackTransitionDeceleration(2.f);
	moveTo(0.f, 1000.f, kRouteAlt);
	start(follower, loadRoute(vtolMission(), {rallyPoint(470.f, 1350.f)}, 3));
	reachVtolStep(follower);
	reachVtolStep(follower);
	ASSERT_TRUE(FollowerPeer::missionItem(follower).vtol_back_transition);

	// Still 40 m short of the waypoint, inside the 56 m braking distance at 15 m/s.
	moveTo(460.f, 1500.f, kRouteAlt);
	follower.run(true);
	EXPECT_EQ(FollowerPeer::missionItem(follower).nav_cmd, NAV_CMD_DO_VTOL_TRANSITION);
	EXPECT_FLOAT_EQ(FollowerPeer::missionItem(follower).params[0], kVtolMc);
}

TEST_F(RtlRouteVtolTest, FrontTransitionReportedAfterEntryBrakesForHold)
{
	RtlMissionSafePointFollow follower{&_navigator};
	setFlightMode(false);
	follower.planRoute({});
	follower.run(true);
	ASSERT_EQ(FollowerPeer::missionItem(follower).nav_cmd, NAV_CMD_LOITER_UNLIMITED);
	setFrontTransition();
	follower.updateRoute({});
	follower.run(true);
	EXPECT_EQ(FollowerPeer::missionItem(follower).nav_cmd, NAV_CMD_DO_VTOL_TRANSITION);
	EXPECT_FLOAT_EQ(FollowerPeer::missionItem(follower).params[0], kVtolMc);
}

// WHY: entering a hover leg during a front transition needs a confirmed change to hover, as does a braking hold.
// WHAT: keep a valid setpoint until the VTOL confirms hover, then join without a duplicate command or hold for a plan.
TEST_F(RtlRouteVtolTest, BrakesBeforeHoverLegOrHold)
{
	const mission_s mission = loadRoute(vtolMission(), {}, 6);

	for (const bool has_route : {true, false}) {
		RtlMissionSafePointFollow follower{&_navigator};
		setFrontTransition();
		moveTo(500.f, 1200.f, kRouteAlt);
		follower.run(false);
		follower.planRoute(has_route ? mission : mission_s{});
		follower.run(true);
		follower.run(true);
		ASSERT_EQ(FollowerPeer::missionItem(follower).nav_cmd, NAV_CMD_DO_VTOL_TRANSITION);
		EXPECT_FLOAT_EQ(FollowerPeer::missionItem(follower).params[0], kVtolMc);
		EXPECT_TRUE(currentSetpoint().valid);

		// Even if the front transition finishes before the request arrives, wait for hover.
		setFlightMode(true);
		FollowerPeer::ageStep(follower, 1.1f);
		follower.run(true);
		EXPECT_EQ(FollowerPeer::missionItem(follower).nav_cmd, NAV_CMD_DO_VTOL_TRANSITION);
		reachVtolStep(follower);

		if (has_route) {
			expectStep({Step::Join, 500.f, 1200.f, kRouteAlt, 6, false}, follower);
			reachVtolStep(follower);
			expectStep({Step::Route, 500.f, 1000.f, kRouteAlt, 6, true}, follower);

		} else {
			EXPECT_EQ(FollowerPeer::missionItem(follower).nav_cmd, NAV_CMD_LOITER_UNLIMITED);
		}
	}
}

// WHY: Mission Return compares the flight distances to the two ends, even when it must turn in hover.
// WHAT: Home is 1000 m away, the landing 1700 m. Ignore the closer rally point, a rally upload and the turn penalty.
TEST_F(RtlRouteVtolTest, MissionReturnChoosesNearerEndAndBrakesForTurn)
{
	setParam("MIS_RTN_GOAL", 1);
	_navigator.updateParams();
	RtlMissionSafePointFollow follower{&_navigator, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION_RETURN};
	setFrontTransition();
	publishLocalPosition(kAirspeed);
	moveTo(0.f, 1000.f, kRouteAlt);
	mission_s mission = loadRoute(vtolMission(), {rallyPoint(300.f, 1530.f)}, 3);
	start(follower, mission);
	EXPECT_EQ(follower.plan().goal_type, mission_route::GoalType::kHome);
	EXPECT_EQ(FollowerPeer::workItem(follower), WorkItemType::WORK_ITEM_TYPE_U_TURN);
	ASSERT_EQ(FollowerPeer::missionItem(follower).nav_cmd, NAV_CMD_DO_VTOL_TRANSITION);
	EXPECT_FLOAT_EQ(FollowerPeer::missionItem(follower).params[0], kVtolMc);

	++mission.safe_points_id;
	EXPECT_TRUE(follower.isPlanUpToDate(mission));
	follower.planRoute(mission);
	EXPECT_EQ(follower.plan().goal_type, mission_route::GoalType::kHome);
}

// WHY: after a quad-chute no front transition starts by itself.
// WHAT: the VTOL follows the route in hover, without turning towards each leg first.
TEST_F(RtlRouteVtolTest, HoversAlongTheRouteAfterAQuadchute)
{
	_navigator.setFrontTransitionInhibited(true);
	RtlMissionSafePointFollow follower{&_navigator};
	setFlightMode(false);
	moveTo(0.f, 1000.f, kRouteAlt);
	start(follower, loadRoute(vtolMission(), {rallyPoint(300.f, 1530.f)}, 3));
	expectStep({Step::Join, 0.f, 1000.f, kRouteAlt, 3, false}, follower);
	reachStep(follower);
	expectStep({Step::FrontTransition, 0.f, 1000.f, kRouteAlt, 3, false}, follower);
	reachStep(follower); // skipped
	expectStep({Step::Route, 0.f, 1500.f, kRouteAlt, 3, true}, follower);
}

// WHY: a mission fails if the vehicle cannot turn for a front transition, for example in strong wind. Return then needs the
// same turn, and would wait for it until the battery is empty.
// WHAT: Return waits MIS_YAW_TMT, then follows the route in hover.
TEST_F(RtlRouteVtolTest, HoversAlongTheRouteIfItCannotTurn)
{
	RtlMissionSafePointFollow follower{&_navigator};
	setFlightMode(false);
	moveTo(0.f, 1000.f, kRouteAlt);
	start(follower, loadRoute(vtolMission(), {rallyPoint(300.f, 1530.f)}, 3));
	reachStep(follower);
	follower.run(true);
	expectStep({Step::Align, 0.f, 1000.f, kRouteAlt, 3, false}, follower);

	setParam("MIS_YAW_TMT", 0.f);
	_navigator.updateParams();
	follower.run(true);
	expectStep({Step::Route, 0.f, 1500.f, kRouteAlt, 3, true}, follower);

	// Only a turn has this limit.
	reachStep(follower);
	follower.run(true);
	follower.run(true);
	expectStep({Step::BranchOff, 300.f, 1500.f, kRouteAlt, 4, false}, follower);
}

// If the turn times out at a waypoint, fly to the branch-off point in hover before leaving the route.
TEST_F(RtlRouteVtolTest, FliesToBranchOffInHoverIfTurnAtWaypointTimesOut)
{
	RtlMissionSafePointFollow follower{&_navigator};
	setFlightMode(false);
	moveTo(500.f, 1200.f, kRouteAlt);
	start(follower, loadRoute(vtolMission(), {rallyPoint(400.f, 1530.f)}, 6));
	reachStep(follower);
	expectStep({Step::Route, 500.f, 1500.f, kRouteAlt, 4, true}, follower);
	reachStep(follower);
	follower.run(true);
	expectStep({Step::Align, 500.f, 1500.f, kRouteAlt, 3, false}, follower);

	setParam("MIS_YAW_TMT", 0.f);
	_navigator.updateParams();
	follower.run(true);
	expectStep({Step::BranchOff, 400.f, 1500.f, kRouteAlt, 3, false}, follower);
	EXPECT_EQ(_navigator.get_mission_result()->seq_reached, 4);
}

// WHY: the operator can stop the front transition of Return, but cannot command another one: only Return may start one.
// WHAT: Return waits 1 s for its transition to start, and as long as it goes on. Once it is stopped, Return goes on in hover.
TEST_F(RtlRouteVtolTest, HoversAlongTheRouteIfItsTransitionIsStopped)
{
	RtlMissionSafePointFollow follower{&_navigator};
	setFlightMode(false);
	moveTo(0.f, 1000.f, kRouteAlt);
	start(follower, loadRoute(vtolMission(), {rallyPoint(300.f, 1530.f)}, 3));
	reachVtolStep(follower);
	reachVtolStep(follower);
	const ExpectedStep transition{Step::FrontTransition, 0.f, 1000.f, kRouteAlt, 3, false};
	expectStep(transition, follower);

	const auto runLater = [&follower](float seconds) {
		follower.run(true);
		FollowerPeer::ageStep(follower, seconds);
		follower.run(true);
	};

	runLater(0.9f);
	expectStep(transition, follower);

	vehicle_status_s &status = *_navigator.get_vstatus();
	status.in_transition_mode = true;
	status.in_transition_to_fw = true;
	runLater(10.f);
	expectStep(transition, follower);

	status.in_transition_mode = false;
	status.in_transition_to_fw = false;
	runLater(0.f);
	expectStep({Step::Route, 0.f, 1500.f, kRouteAlt, 3, true}, follower);
}

// WHY: with NAV_FORCE_VT 0 a VTOL lands at a LAND item as a fixed-wing, which needs the whole last leg to descend.
// Both join at the projection. Only a runway landing goes back to the approach waypoint (item 5) before LAND.
TEST_F(RtlRouteVtolTest, RunwayLandingStartsWithTheWholeLastLeg)
{
	const mission_s mission = loadRoute(vtolMissionInForwardFlight(), {}, 6);

	for (const int32_t force_vtol_landing : {0, 1}) {
		SCOPED_TRACE(force_vtol_landing);
		setParam("NAV_FORCE_VT", force_vtol_landing);
		_navigator.updateParams();
		RtlMissionSafePointFollow follower{&_navigator};
		setFlightMode(true);
		moveTo(500.f, 900.f, kRouteAlt);
		start(follower, mission);

		expectStep({Step::Join, 500.f, 900.f, kRouteAlt, force_vtol_landing ? 6 : 5, false}, follower);

		// Both fly 100 m first. A runway landing then descends along the 200 m final leg.
		const float descent_s = force_vtol_landing ? expectedTime({{0.f, -60.f, 0.f}})
			: math::max(200.f / kAirspeed, 60.f / kSinkRate);
		EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, 100.f / kAirspeed + descent_s, 0.2f);
	}
}

// WHY: the distance-aware return failsafe compares the battery with this estimate, and hover legs are flown slower.
// WHAT: from the hover leg, 300 m in hover and 1200 m in forward flight to a rally point, then the descent and the wait on the
// circle, and the landing in hover. Later only the legs left count. This mission also ends with a vertical landing.
TEST_F(RtlRouteVtolTest, EstimateCountsEachLegInItsFlightMode)
{
	static constexpr float kWait = 5.f;
	setParam("RTL_LAND_DELAY", kWait);
	RtlMissionSafePointFollow follower{&_navigator};
	setFlightMode(false);
	moveTo(500.f, 1200.f, kRouteAlt);
	const mission_s mission = loadRoute(vtolMission(), {rallyPoint(-30.f, 800.f)}, 6);
	follower.run(false);
	follower.planRoute(mission);
	const float landing_s = 30.f / kSinkRate + kWait + expectedTime({{0.f, -30.f, 0.f}});
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate,
	expectedTime({{300.f, 0.f, 0.f}}) + (500.f + 700.f + 30.f) / kAirspeed + landing_s, 0.2f);

	// During the turn before the front transition.
	start(follower, mission);
	reachVtolStep(follower);
	reachVtolStep(follower);
	expectStep({Step::Align, 500.f, 1500.f, kRouteAlt, 3, false}, follower);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, (500.f + 700.f + 30.f) / kAirspeed + landing_s, 0.2f);

	// After a quad-chute the rest is flown in hover.
	_navigator.setFrontTransitionInhibited(true);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate,
	expectedTime({{500.f + 700.f + 30.f, 0.f, 0.f}, {0.f, -30.f, kWait}, {0.f, -30.f, 0.f}}), 0.2f);
	_navigator.setFrontTransitionInhibited(false);

	// After the wait on the circle, then above the rally point.
	for (int step = 0; step < 6; ++step) {
		reachVtolStep(follower);
	}

	expectStep({Step::MoveToLand, -30.f, 800.f, kHomeAlt + 27.f, 1, false}, follower);
	const float descent_s = expectedTime({{0.f, -27.f, 0.f}});
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, kLoiterRadius / kAirspeed + descent_s, 0.2f);
	reachVtolStep(follower);
	expectStep({Step::TransitionToLand, -30.f, 800.f, kHomeAlt + 27.f, 1, false}, follower);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, descent_s, 0.2f);

	// VTOL_LAND still requires a vertical descent with NAV_FORCE_VT disabled.
	setParam("NAV_FORCE_VT", int32_t{0});
	_navigator.updateParams();
	setFlightMode(true);
	moveTo(500.f, 1200.f, kRouteAlt);
	auto items = vtolMissionInForwardFlight();
	items.back().nav_cmd = NAV_CMD_VTOL_LAND;
	const mission_s mission_with_landing = loadRoute(items, {}, 5, 32);
	follower.run(false);
	follower.planRoute(mission_with_landing);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, 400.f / kAirspeed + expectedTime({{0.f, -60.f, 0.f}}), 0.2f);
}

// After a U-turn in hover, the estimate uses the planned fixed-wing speed even on a short leg.
TEST_F(RtlRouteVtolTest, EstimateCountsForwardFlightAfterATurnInHover)
{
	setParam("MIS_UTURN_TYPE", int32_t{1});
	setParam("RTL_LAND_DELAY", 5.f);
	setParam("MPC_XY_CRUISE", 5.f);
	_navigator.updateParams();
	_navigator.setBackTransitionDeceleration(2.f);
	RtlMissionSafePointFollow follower{&_navigator};
	setFlightMode(true);
	moveTo(0.f, 1300.f, kRouteAlt);
	publishLocalPosition(kAirspeed);
	const mission_s mission = loadRoute(vtolMissionInForwardFlight(), {rallyPoint(5.f, 1062.f)}, 3);
	follower.run(false);
	follower.planRoute(mission);
	ASSERT_EQ(follower.plan().goal_type, mission_route::GoalType::kSafePoint);
	ASSERT_EQ(follower.plan().u_turn.type, mission_route::UTurnType::kHover);
	ASSERT_EQ(follower.plan().vtol_transition_action, mission_route::VtolTransitionAction::kFrontTransition);
	const float landing_s = 30.f / kSinkRate + 5.f + expectedTime({{0.f, -30.f, 0.f}});
	const float short_leg_s = 243.f / kAirspeed + landing_s;
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, short_leg_s, 0.2f);
	setFlightMode(false);
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, short_leg_s, 0.2f);

	// From beside the route, include the 500 m to the branch-in point.
	setFlightMode(true);
	moveTo(250.f, 2000.f, kRouteAlt);
	follower.run(false);
	follower.planRoute(mission);
	ASSERT_EQ(follower.plan().u_turn.type, mission_route::UTurnType::kHover);
	ASSERT_EQ(follower.plan().vtol_transition_action, mission_route::VtolTransitionAction::kFrontTransition);
	const float forward_s = (500.f + 250.f + 438.f + 5.f) / kAirspeed + landing_s;
	EXPECT_NEAR(follower.calc_rtl_time_estimate().time_estimate, forward_s, 0.2f);
}

// Return with RTL_TYPE 7, on a multicopter unless a test sets the vehicle type.
class RtlRouteReturnTest : public RtlRouteTest
{
protected:
	void SetUp() override
	{
		RtlRouteTest::SetUp();
		setParam("RTL_TYPE", int32_t{7});
		_rtl.refreshParametersForTest();
	}

	const rtl_status_s &status()
	{
		_rtl_status_sub.update();
		return _rtl_status_sub.get();
	}

	// The same items in a Dataman slot, published as a new upload.
	mission_s uploadCopy(const mission_s &mission, uint32_t mission_id, dm_item_t dataman_id)
	{
		const std::vector<mission_item_s> items = squareMission();

		for (size_t i = 0; i < items.size(); ++i) {
			mission_item_s item = items[i];
			EXPECT_TRUE(_dataman_client.writeSync(dataman_id, i, reinterpret_cast<uint8_t *>(&item), sizeof(item)));
		}

		mission_s copy = mission;
		copy.timestamp = hrt_absolute_time();
		copy.mission_id = mission_id;
		copy.mission_dataman_id = dataman_id;
		publishMission(copy);
		return copy;
	}

	// New rally points in Dataman, published with the mission.
	mission_s uploadRallyPoints(mission_s mission, uint32_t safe_points_id)
	{
		writeRallyPoints({rallyPoint(100.f, 230.f)}, safe_points_id);
		mission.timestamp = hrt_absolute_time();
		mission.safe_points_id = safe_points_id;
		publishMission(mission);
		return mission;
	}

	void reachStep() { RtlRouteTest::reachStep(_rtl.follower(), [&] { _rtl.run(true); }); }

	void fly(NavigatorMode &mode)
	{
		vehicle_status_s &status = *_navigator.get_vstatus();
		status.nav_state = mode.getNavigatorStateId();
		status.timestamp = hrt_absolute_time();
		_vehicle_status_pub.publish(status);
		_navigator.runNavigationModes(_navigator.selectReturnMode());
		_navigator.publish_navigator_status();
	}

	void expectHold()
	{
		EXPECT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_NONE);
		EXPECT_EQ(status().safe_point_index, UINT8_MAX);
		EXPECT_EQ(FollowerPeer::missionItem(_rtl.follower()).nav_cmd, NAV_CMD_LOITER_UNLIMITED);
	}

	RTLTestPeer _rtl{&_navigator};
	uORB::SubscriptionData<rtl_status_s> _rtl_status_sub{ORB_ID(rtl_status)};
};

namespace
{

struct ActivationCase {
	const char *test_name;
	float vehicle_north_m;
	float vehicle_east_m;
	int32_t current_seq;
	std::vector<mission_item_s> rally_points;
	ExpectedStep first_step;
	uint8_t safe_point_index;
	float mis_mc_seg_dist{30.f};
	float rtl_rp_seg_dist{30.f};
	uint8_t vehicle_type{vehicle_status_s::VEHICLE_TYPE_ROTARY_WING};
	float mis_fw_seg_dist{30.f};
	float velocity_east{0.f};
	float mis_fw_uturn_pen{4000.f};
};

} // namespace

class RtlRouteActivationTest : public RtlRouteReturnTest, public ::testing::WithParamInterface<ActivationCase> {};

// WHY: RTL decides which Return runs, the follower which steps it flies. It plans from Mission's current item with the
// search margin of the vehicle type and the one of the rally points, and for a fixed-wing with the cost of a U-turn.
// WHAT: Return creates the follower, plans and flies the first step, and reports the route and its rally point.
TEST_P(RtlRouteActivationTest, ActivationFliesTheRoute)
{
	const ActivationCase &c = GetParam();
	setParam("MIS_MC_SEG_DIST", c.mis_mc_seg_dist);
	setParam("RTL_RP_SEG_DIST", c.rtl_rp_seg_dist);
	setParam("MIS_FW_SEG_DIST", c.mis_fw_seg_dist);
	setParam("MIS_FW_UTURN_PEN", c.mis_fw_uturn_pen);
	publishVehicle(false, true, c.vehicle_type);
	moveTo(c.vehicle_north_m, c.vehicle_east_m, kRouteAlt);
	_navigator.get_local_position()->vy = c.velocity_east;
	loadRoute(squareMission(), c.rally_points, c.current_seq);

	_rtl.run(true);

	ASSERT_EQ(_rtl.rtlTypeForTest(), RTL::RtlType::RTL_MISSION_SAFE_POINT_FOLLOW);
	EXPECT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT);
	EXPECT_EQ(status().safe_point_index, c.safe_point_index);
	expectStep(c.first_step, _rtl.follower());
}

static constexpr uint8_t kMulticopter = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
static constexpr uint8_t kFixedWing = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RtlRouteActivationTest,
	::testing::Values(
		ActivationCase{"RouteToRallyPoint", 200.f, 60.f, 2, {rallyPoint(100.f, 230.f)}, {Step::Join, 200.f, 60.f, kRouteAlt, 2, false}, 0},
		ActivationCase{"DirectToRallyPoint", 101.f, 215.f, 3, {rallyPoint(100.f, 230.f)}, {Step::MoveToLand, 100.f, 230.f, kRouteAlt, 3, false}, 0},
		ActivationCase{"RouteToMissionLanding", 50.f, 210.f, 3, {}, {Step::Join, 50.f, 200.f, kRouteAlt, 3, false}, UINT8_MAX},
		// 30 m beside the first leg, which Mission flew, and 20 m beside the second: the first is within MIS_MC_SEG_DIST.
		ActivationCase{"VehicleMarginKeepsTheCurrentLeg", 180.f, 30.f, 1, {rallyPoint(100.f, 230.f)}, {Step::Join, 180.f, 0.f, kRouteAlt, 1, false}, 0, 50.f, 0.f},
		// With 5 m only the nearer second leg is within the margin.
		ActivationCase{"VehicleMarginBelowTheLegGap", 180.f, 30.f, 1, {rallyPoint(100.f, 230.f)}, {Step::Join, 200.f, 30.f, kRouteAlt, 2, false}, 0, 5.f, 0.f},
		// The same place while Mission flew the second leg: it joins that one.
		ActivationCase{"CurrentItemPicksTheLeg", 180.f, 30.f, 2, {rallyPoint(100.f, 230.f)}, {Step::Join, 200.f, 30.f, kRouteAlt, 2, false}, 0, 50.f, 0.f},
		// A rally point 80 m from the third leg and 120 m from the first, next to the vehicle: within RTL_RP_SEG_DIST it
		// leaves the first leg, here at once.
		ActivationCase{"RallyMarginReachesANearLeg", 100.f, 10.f, 1, {rallyPoint(100.f, 120.f)}, {Step::MoveToLand, 100.f, 120.f, kRouteAlt, 1, false}, 0, 0.f, 50.f},
		// The two leg margins of the case above on a fixed-wing: only MIS_FW_SEG_DIST counts.
		ActivationCase{"FixedWingMarginKeepsTheCurrentLeg", 180.f, 30.f, 1, {rallyPoint(100.f, 230.f)}, {Step::Join, 180.f, 0.f, kRouteAlt, 1, false}, 0, 5.f, 0.f, kFixedWing, 50.f},
		ActivationCase{"FixedWingMarginBelowTheLegGap", 180.f, 30.f, 1, {rallyPoint(100.f, 230.f)}, {Step::Join, 200.f, 30.f, kRouteAlt, 2, false}, 0, 50.f, 0.f, kFixedWing, 5.f},
		// Flying east on the second leg, one rally point 180 m back and one 230 m ahead: a U-turn costs a fixed-wing
		// MIS_FW_UTURN_PEN of extra route, a multicopter nothing.
		ActivationCase{"FixedWingFliesOnInsteadOfAUTurn", 200.f, 100.f, 2, {rallyPoint(150.f, -30.f), rallyPoint(100.f, 230.f)}, {Step::Join, 200.f, 100.f, kRouteAlt, 2, false}, 1, 30.f, 50.f, kFixedWing, 30.f, 15.f},
		ActivationCase{"FixedWingTurnsForACheapUTurn", 200.f, 100.f, 2, {rallyPoint(150.f, -30.f), rallyPoint(100.f, 230.f)}, {Step::UTurn, 200.f, 196.f, kRouteAlt, 1, false}, 0, 30.f, 50.f, kFixedWing, 30.f, 15.f, 20.f},
		ActivationCase{"MulticopterTurnsBack", 200.f, 100.f, 2, {rallyPoint(150.f, -30.f), rallyPoint(100.f, 230.f)}, {Step::Join, 200.f, 100.f, kRouteAlt, 1, false}, 0, 30.f, 50.f, kMulticopter, 30.f, 15.f},
		// The join stays halfway along the landing leg and the first mission item is the approach waypoint.
		ActivationCase{"FixedWingStartsTheApproachAgain", 0.f, 150.f, 4, {}, {Step::Join, 0.f, 150.f, kRouteAlt, 3, false}, UINT8_MAX, 30.f, 30.f, kFixedWing}),
	[](const ::testing::TestParamInfo<ActivationCase> &param_info)
{
	return std::string(param_info.param.test_name);
});

TEST_F(RtlRouteTest, RestartDropsThePreviousFollowersPlan)
{
	setParam("RTL_TYPE", int32_t{7});
	moveTo(200.f, 60.f, kRouteAlt);
	loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);

	{
		RTLTestPeer first{&_navigator};
		first.run(true);
		ASSERT_EQ(first.rtlTypeForTest(), RTL::RtlType::RTL_MISSION_SAFE_POINT_FOLLOW);
		ASSERT_TRUE(first.follower().plan().valid());
		first.run(false);
	}

	// The new upload has not loaded yet. Return must hold instead of following the previous plan.
	writeRoute(squareMission(), {}, 2, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
	RTLTestPeer restarted{&_navigator};
	restarted.run(true);
	ASSERT_EQ(restarted.rtlTypeForTest(), RTL::RtlType::RTL_MISSION_SAFE_POINT_FOLLOW);
	EXPECT_FALSE(restarted.follower().plan().valid());
	EXPECT_EQ(FollowerPeer::missionItem(restarted.follower()).nav_cmd, NAV_CMD_LOITER_UNLIMITED);
	EXPECT_FLOAT_EQ(currentSetpoint().alt, kRouteAlt);
}

TEST_F(RtlRouteReturnTest, EstablishedLandingReportsTheModeThatOwnsIt)
{
	setParam("MIS_RTN_GOAL", int32_t{1});
	_navigator.updateParams();
	moveTo(0.f, 100.f, kRouteAlt);
	auto items = squareMission();
	mission_item_s start{};
	start.nav_cmd = NAV_CMD_DO_LAND_START;
	start.autocontinue = true;
	items.insert(items.begin() + 2, start);
	loadRoute(items, {}, 5);
	_navigator.get_vstatus()->nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	_vehicle_status_pub.publish(*_navigator.get_vstatus());
	_navigator.runNavigationModes(nullptr);
	_navigator.runNavigationModes(&_navigator.mission());
	ASSERT_TRUE(_navigator.mission().isLanding());

	uORB::SubscriptionData<navigator_status_s> status_sub{ORB_ID(navigator_status)};
	fly(_navigator.missionReturn());
	ASSERT_TRUE(_navigator.mission().isActive());
	ASSERT_TRUE(status_sub.update());
	EXPECT_EQ(status_sub.get().nav_state, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION_RETURN);

	uORB::SubscriptionData<mode_completed_s> completed{ORB_ID(mode_completed)};
	publishVehicle(true);
	fly(_navigator.rtl());
	ASSERT_TRUE(completed.update());
	EXPECT_EQ(completed.get().nav_state, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
}

// Both routes select the same landing. The aircraft is already flying its final descent.
TEST_F(RtlRouteReturnTest, FixedWingKeepsMissionReturnFinalOnFailsafe)
{
	setParam("MIS_RTN_GOAL", int32_t{1});
	_navigator.updateParams();

	enum class Change { None, SetCurrent, Reupload };
	const struct {
		Change change;
		bool touchdown_at_switch;
	} cases[] {
		{Change::None, false}, {Change::None, true}, {Change::SetCurrent, false},
		{Change::Reupload, false}, {Change::Reupload, true},
	};

	for (const auto &c : cases) {
		SCOPED_TRACE(::testing::PrintToString(c.change) + (c.touchdown_at_switch ? " at touchdown" : " on final"));
		publishVehicle(false, true, kFixedWing);
		moveTo(0.f, 210.f, kRouteAlt);
		mission_s mission = loadRoute(squareMission(), {}, 4);
		fly(_navigator.missionReturn());
		ASSERT_NE(_navigator.missionFollower(), nullptr);
		auto &follower = *_navigator.missionFollower();

		for (int step = 0; step < 6 && !FollowerPeer::isDescending(follower); ++step) {
			RtlRouteTest::reachStep(follower, [&] { fly(_navigator.missionReturn()); });
		}

		ASSERT_TRUE(follower.isCommittedToLand());
		ASSERT_EQ(follower.plan().goal_type, mission_route::GoalType::kMissionLand);
		moveTo(0.f, 110.f, kHomeAlt + 5.f);
		fly(_navigator.missionReturn());
		ASSERT_EQ(currentSetpoint().type, position_setpoint_s::SETPOINT_TYPE_LAND);
		const auto previous = _navigator.get_position_setpoint_triplet()->previous;
		ASSERT_TRUE(previous.valid);

		if (c.change == Change::SetCurrent) {
			mission.timestamp = hrt_absolute_time();
			mission.current_seq = 3;
			publishMission(mission);

		} else if (c.change == Change::Reupload) {
			loadRoute(squareMission(), {}, 4, mission.mission_id, DM_KEY_WAYPOINTS_OFFBOARD_1);
		}

		fly(_navigator.missionReturn());
		ASSERT_TRUE(follower.isCommittedToLand());

		if (!c.touchdown_at_switch) {
			_navigator.get_vstatus()->failsafe = true;
			fly(_navigator.rtl());
			ASSERT_TRUE(_navigator.rtl().isActive());
			ASSERT_NE(RTLTestPeer::routeFollower(_navigator.rtl()), nullptr);
			EXPECT_EQ(RTLTestPeer::routeFollower(_navigator.rtl())->plan().goal_type, mission_route::GoalType::kMissionLand);
			EXPECT_EQ(currentSetpoint().type, position_setpoint_s::SETPOINT_TYPE_LAND);
			fly(_navigator.rtl());
			EXPECT_EQ(currentSetpoint().type, position_setpoint_s::SETPOINT_TYPE_LAND);
			const auto &approach = _navigator.get_position_setpoint_triplet()->previous;
			EXPECT_TRUE(approach.valid);
			EXPECT_DOUBLE_EQ(approach.lat, previous.lat);
			EXPECT_DOUBLE_EQ(approach.lon, previous.lon);
		}

		uORB::SubscriptionData<mode_completed_s> completed{ORB_ID(mode_completed)};
		(void)completed.update();
		publishVehicle(true, true, kFixedWing);
		_navigator.get_vstatus()->failsafe = true;
		fly(_navigator.rtl());
		ASSERT_TRUE(completed.update());
		EXPECT_EQ(completed.get().nav_state, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
		EXPECT_EQ(_navigator.get_mission_result()->seq_reached, c.change == Change::Reupload ? -1 : 4);
		EXPECT_EQ(_navigator.get_mission_result()->finished, c.change != Change::Reupload);
		fly(_navigator.rtl());
		EXPECT_FALSE(completed.update());
		_navigator.runNavigationModes(nullptr);
	}
}

TEST_F(RtlRouteReturnTest, MissionReturnFollowsTheRouteToItsGoal)
{
	uORB::SubscriptionData<mode_completed_s> completed{ORB_ID(mode_completed)};

	for (const int32_t goal : {0, 1}) {
		SCOPED_TRACE(goal);
		setParam("MIS_RTN_GOAL", goal);
		_navigator.updateParams();
		publishVehicle(false);
		moveTo(50.f, 200.f, kRouteAlt);
		mission_s mission = loadRoute(squareMission(), {rallyPoint(50.f, 230.f)}, 3);
		(void)completed.update();
		navigator_test::EventRecorder events;

		fly(_navigator.missionReturn());

		ASSERT_NE(_navigator.missionFollower(), nullptr);
		auto &follower = *_navigator.missionFollower();
		ASSERT_TRUE(follower.plan().valid());
		EXPECT_EQ(follower.plan().goal_type, goal == 1 ? mission_route::GoalType::kMissionLand : mission_route::GoalType::kHome);
		const uint32_t goal_event = goal == 1 ? events::ID("rtl_mission_return_to_landing") : events::ID("rtl_mission_return_to_home");
		EXPECT_TRUE(events.sent(goal_event));

		mission = uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
		loadRouteCache(mission);
		markMissionChecked(mission);
		fly(_navigator.missionReturn());
		EXPECT_TRUE(events.sent(goal_event));

		// A rally upload changes the emergency destination. Mission Return must preserve it as it advances.
		mission = uploadRallyPoints(mission, 77);
		loadRouteCache(mission);
		uORB::SubscriptionData<mission_s> progress{ORB_ID(mission)};

		for (int step = 0; step < 10 && !follower.isIdle(); ++step) {
			RtlRouteTest::reachStep(follower, [&] { fly(_navigator.missionReturn()); });
		}

		ASSERT_TRUE(progress.update());
		EXPECT_EQ(progress.get().safe_points_id, mission.safe_points_id);
		ASSERT_TRUE(completed.update());
		EXPECT_EQ(completed.get().nav_state, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION_RETURN);
		_navigator.runNavigationModes(nullptr);
	}
}

// The two modes use the same follower implementation, with different goals even at the same position.
TEST_F(RtlRouteReturnTest, MissionReturnAndEmergencyReturnSwitchRoutesInBothDirections)
{
	_navigator.updateParams();
	moveTo(101.f, 215.f, kRouteAlt);
	loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 3);
	RTL &rtl = _navigator.rtl();
	RTLTestPeer::expireEvaluation(rtl);
	fly(_navigator.missionReturn());
	ASSERT_NE(_navigator.missionFollower(), nullptr);
	EXPECT_EQ(_navigator.missionFollower()->plan().goal_type, mission_route::GoalType::kHome);
	EXPECT_EQ(status().safe_point_index, 0);

	_navigator.get_vstatus()->failsafe = true;
	fly(rtl);
	EXPECT_EQ(_navigator.missionFollower(), nullptr);
	ASSERT_NE(RTLTestPeer::routeFollower(rtl), nullptr);
	EXPECT_EQ(RTLTestPeer::routeFollower(rtl)->plan().goal_type, mission_route::GoalType::kSafePoint);
	expectStep({Step::MoveToLand, 100.f, 230.f, kRouteAlt, 3, false}, *RTLTestPeer::routeFollower(rtl));

	_navigator.get_vstatus()->failsafe = false;
	fly(_navigator.missionReturn());
	EXPECT_FALSE(rtl.isActive());
	ASSERT_NE(_navigator.missionFollower(), nullptr);
	EXPECT_EQ(_navigator.missionFollower()->plan().goal_type, mission_route::GoalType::kHome);
}

// A failsafe changes the destination during a front transition. Both routes start along the same forward-flight leg.
TEST_F(RtlRouteReturnTest, EmergencyReturnKeepsFrontTransitionButChangesGoal)
{
	setParam("MIS_RTN_GOAL", int32_t{1});
	_navigator.updateParams();
	publishVehicle(false, true, kMulticopter, true);
	_navigator.get_vstatus()->in_transition_mode = true;
	_navigator.get_vstatus()->in_transition_to_fw = true;
	publishLocalPosition(15.f);
	moveTo(0.f, 1400.f, kRouteAlt);
	loadRoute(vtolMission(), {rallyPoint(300.f, 1530.f)}, 3);
	const ExpectedStep join{Step::Join, 0.f, 1400.f, kRouteAlt, 3, false};
	fly(_navigator.missionReturn());
	ASSERT_NE(_navigator.missionFollower(), nullptr);
	EXPECT_EQ(_navigator.missionFollower()->plan().goal_type, mission_route::GoalType::kMissionLand);
	EXPECT_EQ(_navigator.missionFollower()->plan().vtol_transition_action, mission_route::VtolTransitionAction::kNone);
	expectStep(join, *_navigator.missionFollower());

	_navigator.get_vstatus()->failsafe = true;
	fly(_navigator.rtl());
	const auto *follower = RTLTestPeer::routeFollower(_navigator.rtl());
	ASSERT_NE(follower, nullptr);
	EXPECT_EQ(follower->plan().goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(follower->plan().vtol_transition_action, mission_route::VtolTransitionAction::kNone);
	expectStep(join, *follower);
}

// The battery action switches to RTL_TYPE 5. Its reserve must cover the rally point even near the mission landing.
TEST_F(RtlRouteReturnTest, MissionReturnReservesTimeForFailsafeDestination)
{
	setParam("RTL_TYPE", int32_t{5});
	setParam("MIS_RTN_GOAL", int32_t{1});
	_navigator.updateParams();
	moveTo(50.f, 200.f, kRouteAlt);
	loadRoute(squareMission(), {rallyPoint(1000.f, 230.f)}, 3);
	RTL &rtl = _navigator.rtl();
	uORB::SubscriptionData<rtl_time_estimate_s> reports{ORB_ID(rtl_time_estimate)};
	RTLTestPeer::expireEvaluation(rtl);
	fly(_navigator.missionReturn());
	ASSERT_NE(_navigator.missionFollower(), nullptr);
	ASSERT_EQ(_navigator.missionFollower()->plan().goal_type, mission_route::GoalType::kMissionLand);
	const rtl_time_estimate_s landing = _navigator.missionFollower()->calc_rtl_time_estimate();
	ASSERT_TRUE(landing.valid);
	ASSERT_TRUE(reports.update());
	ASSERT_TRUE(reports.get().valid);
	const float reserve = reports.get().min_safe_time_estimate;
	EXPECT_GT(reserve, landing.safe_time_estimate);
	EXPECT_EQ(status().safe_point_index, 0);

	_navigator.get_vstatus()->failsafe = true;
	fly(rtl);
	RTLTestPeer::expireEvaluation(rtl);
	fly(rtl);
	ASSERT_TRUE(reports.update());
	ASSERT_TRUE(reports.get().valid);
	EXPECT_NEAR(reserve, reports.get().min_safe_time_estimate, 0.1f);
}

// WHY: the RTL_TYPE 7 arming check uses the last route status, which must not stay on the route of the previous mission.
// WHAT: disarmed, an upload within the 2 s interval replans at once: no route while the new mission loads.
TEST_F(RtlRouteReturnTest, DisarmedUploadReplansAtOnce)
{
	publishVehicle(true, false);
	moveTo(0.f, 0.f, kHomeAlt);
	const mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 0);
	_rtl.run(false); // Reads the parameter update of SetUp, which also plans: below, only the upload can plan.
	_rtl.evaluateForTest();
	_rtl.startEvaluationIntervalForTest();
	ASSERT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT);

	uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
	_rtl.run(false);

	EXPECT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_NONE);
}

// WHY: with MIS_TKO_LAND_REQ 5, a mission without a landing is accepted in the air only with a VTOL landing approach.
// WHAT: rtl_status reports a rally point with an approach, also if Return takes another rally point.
TEST_F(RtlRouteReturnTest, StatusReportsALandingApproach)
{
	moveTo(200.f, 60.f, kRouteAlt);
	std::vector<mission_item_s> rally_points{rallyPoint(100.f, 230.f), rallyPoint(-500.f, 0.f)};

	for (const bool has_approach : {false, true}) {
		if (has_approach) {
			rally_points.push_back(landingApproach(-500.f, 300.f, kRouteAlt));
		}

		loadRoute(squareMission(), rally_points, 2, has_approach ? 32 : 31);
		_rtl.evaluateForTest();
		EXPECT_EQ(status().safe_point_index, 0);
		EXPECT_EQ(status().has_vtol_approach, has_approach);
	}
}

TEST_F(RtlRouteReturnTest, ActivationReplansAfterAnUnsuccessfulInactiveEvaluation)
{
	moveTo(220.f, 60.f, kRouteAlt);
	loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_navigator.get_geofence().updateFence();
	_rtl.evaluateForTest();
	ASSERT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_NONE);

	// The fence finishes loading after the last status and before the pilot or failsafe selects Return.
	loadFence();
	_rtl.run(true);

	EXPECT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT);
	expectStep({Step::Join, 200.f, 60.f, kRouteAlt, 2, false}, _rtl.follower());
}

// WHY: without a route Return holds and goes on once one is found. It neither flies direct, nor tells an external mode
// executor or a ground station that Return or the mission is done.
// WHAT: without a mission, Return brakes and holds where the vehicle stops, at its altitude also below
// NAV_MIN_LTR_ALT, without a message yet, without the mission alarm, without completing Return or the mission.
TEST_F(RtlRouteReturnTest, WithoutARouteHoldsWithoutCompletingReturn)
{
	setParam("NAV_MIN_LTR_ALT", 100.f);
	_navigator.updateParams();
	moveTo(200.f, 60.f, kRouteAlt);
	// Flying east at 5 m/s: with the default MPC limits it stops about 7 m further.
	_navigator.get_local_position()->vy = 5.f;
	mission_s no_mission{};
	no_mission.timestamp = hrt_absolute_time();
	publishMission(no_mission);
	navigator_test::EventRecorder route_events;
	navigator_test::EventRecorder mission_events;
	uORB::SubscriptionData<mode_completed_s> mode_completed_sub{ORB_ID(mode_completed)};
	(void)mode_completed_sub.update();

	_rtl.run(true);

	expectHold();
	const position_setpoint_s &hold = currentSetpoint();
	float north_m = NAN;
	float east_m = NAN;
	offsetOf(hold.lat, hold.lon, north_m, east_m);
	EXPECT_TRUE(hold.valid);
	EXPECT_NEAR(north_m, 200.f, 0.1f);
	EXPECT_GT(east_m, 65.f);
	EXPECT_LT(east_m, 70.f);
	EXPECT_NEAR(hold.alt, kRouteAlt, 0.1f);
	EXPECT_FALSE(route_events.sent(events::ID("rtl_route_unavailable")));
	EXPECT_FALSE(mission_events.sent(events::ID("mission_not_valid_loiter")));
	EXPECT_FALSE(mode_completed_sub.update());
	EXPECT_FALSE(_navigator.get_mission_result()->finished);
}

namespace
{

enum class MissingInput : uint8_t { MissionCheck, CheckWithThisFence, MissionInRouteCache, RallyPointsLoaded, RallyPointsSeen, Geofence };

struct HoldCase {
	const char *test_name;
	MissingInput missing;
};

} // namespace

class RtlRouteHoldTest : public RtlRouteReturnTest, public ::testing::WithParamInterface<HoldCase> {};

// WHY: RTL plans only on a checked mission with its items, rally points and fence loaded. Without a route it plans in
// the cycle an upload is loaded, and every 2 s.
// WHAT: Return holds while one input is missing. It flies the route in the cycle after the input is there.
TEST_P(RtlRouteHoldTest, HoldResumesOnceTheRouteCanBePlanned)
{
	// 20 m beside the route, so the join point is not reached in the cycle that plans it.
	moveTo(220.f, 60.f, kRouteAlt);
	mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);

	// GIVEN: one input of the plan missing
	switch (GetParam().missing) {
	case MissingInput::MissionCheck:
		_navigator.get_mission_result()->valid = false;
		break;

	case MissingInput::CheckWithThisFence:
		mission.geofence_id = 5;
		publishMission(mission);
		break;

	case MissingInput::MissionInRouteCache:
		// The route cache still holds the mission before this upload.
		mission = uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
		markMissionChecked(mission);
		break;

	case MissingInput::RallyPointsLoaded:
		mission = uploadRallyPoints(mission, 33);
		_navigator.get_mission_route_cache().update(mission);
		break;

	case MissingInput::RallyPointsSeen:
		mission = uploadRallyPoints(mission, 33);
		break;

	case MissingInput::Geofence:
		_navigator.get_geofence().updateFence();
		break;
	}

	// WHEN: Return starts
	navigator_test::EventRecorder hold_events;
	_rtl.run(true);

	// THEN: it holds, and tells while rally points load
	expectHold();
	EXPECT_EQ(status().is_evaluation_pending, GetParam().missing == MissingInput::RallyPointsLoaded);

	// WHEN: the input arrives, the retry not due
	switch (GetParam().missing) {
	case MissingInput::MissionCheck:
	case MissingInput::CheckWithThisFence:
		markMissionChecked(mission);
		break;

	case MissingInput::MissionInRouteCache:
	case MissingInput::RallyPointsLoaded:
	case MissingInput::RallyPointsSeen:
		loadRouteCache(mission);
		break;

	case MissingInput::Geofence:
		loadFence();
		break;
	}

	navigator_test::EventRecorder events;
	_rtl.startRetryIntervalForTest();
	_rtl.run(true);

	// THEN: it flies the route to the rally point. The hold ended at its first plan, so nothing was reported.
	EXPECT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT);
	EXPECT_EQ(status().safe_point_index, 0);
	EXPECT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
	EXPECT_FALSE(events.sent(events::ID("rtl_route_found")));
	EXPECT_FALSE(hold_events.sent(events::ID("rtl_route_unavailable")));
}

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RtlRouteHoldTest,
	::testing::Values(
		HoldCase{"MissionNotChecked", MissingInput::MissionCheck},
		HoldCase{"MissionCheckedWithOtherFence", MissingInput::CheckWithThisFence},
		HoldCase{"MissionNotInRouteCache", MissingInput::MissionInRouteCache},
		HoldCase{"RallyPointsLoading", MissingInput::RallyPointsLoaded},
		HoldCase{"RallyPointsNotSeenByRouteCache", MissingInput::RallyPointsSeen},
		HoldCase{"GeofenceLoading", MissingInput::Geofence}),
	[](const ::testing::TestParamInfo<HoldCase> &param_info)
{
	return std::string(param_info.param.test_name);
});

// WHY: a hold that moved at each failed plan would drift with the vehicle.
// WHAT: neither a failed retry nor an upload that brings no route moves the hold point.
TEST_F(RtlRouteReturnTest, HoldKeepsItsPointUntilARouteIsFound)
{
	moveTo(200.f, 60.f, kRouteAlt);
	mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_navigator.get_mission_result()->valid = false;
	_rtl.run(true);
	const position_setpoint_s hold = currentSetpoint();

	// GIVEN: the vehicle drifts from the hold point
	moveTo(210.f, 70.f, kRouteAlt - 2.f);

	// WHEN: a retry fails, then rally points arrive while the mission is still unchecked
	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);
	mission = uploadRallyPoints(mission, 34);
	loadRouteCache(mission);
	_rtl.run(true);

	// THEN: it still holds at the first point
	expectHold();
	EXPECT_DOUBLE_EQ(currentSetpoint().lat, hold.lat);
	EXPECT_DOUBLE_EQ(currentSetpoint().lon, hold.lon);
	EXPECT_FLOAT_EQ(currentSetpoint().alt, hold.alt);
}

// WHY: planning costs CPU time, so Return does not repeat a failed plan in every cycle.
// WHAT: Home is above the first waypoint, so Return has no goal and holds. Once commander corrects the Home altitude,
// Return flies to Home at the next 2 s retry, not before.
TEST_F(RtlRouteReturnTest, FailedPlanIsRepeatedOnlyAtTheRetry)
{
	std::vector<mission_item_s> mission_without_landing = squareMission();
	mission_without_landing.pop_back();
	publishHomePosition(makePositionFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kRouteAlt + 10.f));
	moveTo(60.f, 0.f, kRouteAlt);
	loadRoute(mission_without_landing, {}, 1);
	_rtl.run(true);
	expectHold();

	publishHomePosition(makePositionFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kHomeAlt));
	_rtl.run(true);
	expectHold();

	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);
	EXPECT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT);
	EXPECT_EQ(_rtl.follower().plan().goal_type, mission_route::GoalType::kHome);
}

// WHY: an upload is usually loaded and checked within moments. A critical message for that short hold would alarm
// the operator about something expected, so the hold is reported only if the retry 2 s later fails too.
// WHAT: no message when the hold starts, one when the first retry fails, none at the next failed retry, and
// "route found" once the route is back. A second hold is reported in the same way.
TEST_F(RtlRouteReturnTest, HoldIsReportedOnceItsFirstRetryFails)
{
	moveTo(220.f, 60.f, kRouteAlt);
	mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_navigator.get_mission_result()->valid = false;
	navigator_test::EventRecorder hold_events;
	navigator_test::EventRecorder found_events;

	// GIVEN: Return holds without a route, the retry not due yet
	_rtl.run(true);
	expectHold();
	_rtl.run(true);
	EXPECT_FALSE(_rtl_status_sub.updated()); // Each retry publishes a status.
	EXPECT_FALSE(hold_events.sent(events::ID("rtl_route_unavailable")));

	// WHEN: the first retry fails, then the second, a full interval later
	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);
	EXPECT_TRUE(hold_events.sent(events::ID("rtl_route_unavailable")));
	EXPECT_TRUE(_rtl_status_sub.update());
	_rtl.run(true);
	EXPECT_FALSE(_rtl_status_sub.updated());
	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);

	// THEN: the hold is reported once
	expectHold();
	EXPECT_FALSE(hold_events.sent(events::ID("rtl_route_unavailable")));
	EXPECT_FALSE(found_events.sent(events::ID("rtl_route_found")));

	// WHEN: the route is found
	markMissionChecked(mission);
	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);

	// THEN: Return says so and flies it
	EXPECT_TRUE(found_events.sent(events::ID("rtl_route_found")));
	EXPECT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT);

	// WHEN: a geofence upload that Mission has not checked yet ends the route again, and its retry fails
	mission.geofence_id = 5;
	publishMission(mission);
	_rtl.run(true);
	expectHold();
	EXPECT_FALSE(hold_events.sent(events::ID("rtl_route_unavailable")));
	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);

	// THEN: the second hold is reported too, and no route is announced
	EXPECT_TRUE(hold_events.sent(events::ID("rtl_route_unavailable")));
	EXPECT_FALSE(found_events.sent(events::ID("rtl_route_found")));
}

// WHY: each Return reports its own hold. A hold reported by a Return that the operator then left must not silence
// the next one.
// WHAT: Return ends during a reported hold; the next Return without a route reports its hold again.
TEST_F(RtlRouteReturnTest, NextReturnReportsItsOwnHold)
{
	moveTo(220.f, 60.f, kRouteAlt);
	loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_navigator.get_mission_result()->valid = false;
	navigator_test::EventRecorder hold_events;

	// GIVEN: a Return that reported its hold
	_rtl.run(true);
	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);
	ASSERT_TRUE(hold_events.sent(events::ID("rtl_route_unavailable")));

	// WHEN: Return ends and starts again, still without a route
	_rtl.run(false);
	_rtl.run(true);
	expectHold();
	EXPECT_FALSE(hold_events.sent(events::ID("rtl_route_unavailable")));
	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);

	// THEN: the new hold is reported
	EXPECT_TRUE(hold_events.sent(events::ID("rtl_route_unavailable")));
}

// WHY: Return does not start a route on the ground. A landed report keeps the hold, as Hold mode keeps its point.
// WHAT: while landed during the hold, a route that becomes available is not planned, and the hold point stays.
TEST_F(RtlRouteReturnTest, HoldDoesNotPlanWhileLanded)
{
	moveTo(200.f, 60.f, kRouteAlt);
	const mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_navigator.get_mission_result()->valid = false;
	_rtl.run(true);
	const position_setpoint_s hold = currentSetpoint();

	// GIVEN: the vehicle is on the ground under the hold point
	moveTo(200.f, 60.f, kHomeAlt);
	publishVehicle(true);

	// WHEN: a route becomes available and the retry is due
	markMissionChecked(mission);
	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);

	// THEN: no plan, and the hold point stays
	EXPECT_FALSE(_rtl.follower().plan().valid());
	expectHold();
	EXPECT_DOUBLE_EQ(currentSetpoint().lat, hold.lat);
	EXPECT_DOUBLE_EQ(currentSetpoint().lon, hold.lon);
	EXPECT_FLOAT_EQ(currentSetpoint().alt, hold.alt);
}

// WHY: Return does not plan on the ground, also not for an upload.
// WHAT: after touchdown during the hold, an upload that is then loaded and checked is not planned.
TEST_F(RtlRouteReturnTest, UploadLoadedAfterTouchdownIsNotPlanned)
{
	moveTo(200.f, 60.f, kRouteAlt);
	mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_navigator.get_mission_result()->valid = false;
	_rtl.run(true);

	// GIVEN: an upload still loads when the vehicle touches down
	mission = uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
	_rtl.run(true);
	publishVehicle(true);

	// WHEN: it is loaded and checked
	loadRouteCache(mission);
	markMissionChecked(mission);
	_rtl.run(true);

	// THEN: Return stays without a route
	EXPECT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_NONE);
	EXPECT_FALSE(_rtl.follower().plan().valid());
}

namespace
{

enum class Upload : uint8_t { Mission, SameMissionOtherSlot, RallyPoints, Geofence };

struct UploadCase {
	const char *test_name;
	Upload upload;
};

} // namespace

class RtlRouteUploadTest : public RtlRouteReturnTest, public ::testing::WithParamInterface<UploadCase> {};

// WHY: the route is planned on one mission, rally points and fence. A new one makes the route outdated.
// WHAT: an upload while Return follows the route replans at once. It flies the new route, or holds while the new
// geofence is not yet checked against the mission, and reports that hold only when the retry 2 s later fails too.
TEST_P(RtlRouteUploadTest, UploadDuringTheRouteReplans)
{
	moveTo(200.f, 60.f, kRouteAlt);
	mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_rtl.run(true);
	reachStep();
	ASSERT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_DEFAULT);
	ASSERT_EQ(FollowerPeer::index(_rtl.follower()), 2);

	// WHEN: 20 m beside the route, an upload, loaded and checked unless it is a geofence
	moveTo(220.f, 100.f, kRouteAlt);

	switch (GetParam().upload) {
	case Upload::Mission:
		mission = uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_0);
		break;

	case Upload::SameMissionOtherSlot:
		mission = uploadCopy(mission, 31, DM_KEY_WAYPOINTS_OFFBOARD_1);
		break;

	case Upload::RallyPoints:
		mission = uploadRallyPoints(mission, 33);
		break;

	case Upload::Geofence:
		mission.geofence_id = 5;
		publishMission(mission);
		break;
	}

	if (GetParam().upload != Upload::Geofence) {
		loadRouteCache(mission);
		markMissionChecked(mission);
	}

	navigator_test::EventRecorder events;
	navigator_test::EventRecorder hold_events;
	// The route was flown for longer than the retry interval when the upload arrives.
	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);
	// "route found" only ends a reported hold.
	EXPECT_FALSE(events.sent(events::ID("rtl_route_found")));

	// THEN: Return starts again on the new route, or holds where the vehicle is
	if (GetParam().upload == Upload::Geofence) {
		expectHold();
		float north_m = NAN;
		float east_m = NAN;
		offsetOf(currentSetpoint().lat, currentSetpoint().lon, north_m, east_m);
		EXPECT_NEAR(north_m, 220.f, 0.1f);
		EXPECT_NEAR(east_m, 100.f, 0.1f);

		// The hold is not reported at the replan, and its retry comes a full interval later.
		_rtl.run(true);
		EXPECT_FALSE(hold_events.sent(events::ID("rtl_route_unavailable")));
		_rtl.expireRetryIntervalForTest();
		_rtl.run(true);
		expectHold();
		EXPECT_TRUE(hold_events.sent(events::ID("rtl_route_unavailable")));

	} else {
		EXPECT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT);
		EXPECT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
		EXPECT_EQ(FollowerPeer::missionId(_rtl.follower()), mission.mission_id);
		EXPECT_TRUE(_rtl.follower().isPlanUpToDate(mission));
	}
}

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RtlRouteUploadTest,
	::testing::Values(
		UploadCase{"Mission", Upload::Mission},
		UploadCase{"SameMissionToOtherSlot", Upload::SameMissionOtherSlot},
		UploadCase{"RallyPoints", Upload::RallyPoints},
		UploadCase{"Geofence", Upload::Geofence}),
	[](const ::testing::TestParamInfo<UploadCase> &param_info)
{
	return std::string(param_info.param.test_name);
});

// WHY: Home can be a goal, and it can move during Return. Example: MAV_CMD_DO_SET_HOME.
// WHAT: a new Home replans at once, like an upload, and Return flies to the new Home.
TEST_F(RtlRouteReturnTest, NewHomeDuringTheRouteReplans)
{
	moveTo(60.f, 0.f, kRouteAlt);
	const mission_s mission = loadRoute(squareMission(), {}, 1);
	_rtl.run(true);
	reachStep();
	ASSERT_EQ(_rtl.follower().plan().goal_type, mission_route::GoalType::kHome);
	ASSERT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_BRANCH_OFF);

	// WHEN: Home moves 50 m west, published as commander does
	const mission_route::Position new_home = makePositionFromOffset(kBaseLat, kBaseLon, 0.f, -50.f, kHomeAlt);
	home_position_s home = *_navigator.get_home_position();
	home.lat = new_home.lat;
	home.lon = new_home.lon;
	home.update_count++;
	_home_pub.publish(home);
	*_navigator.get_home_position() = home;
	_rtl.run(true);

	// THEN: Return starts again, to the new Home
	const mission_route::RtlRoutePlan &plan = _rtl.follower().plan();
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kHome);
	EXPECT_NEAR(plan.goal_position.lat, new_home.lat, 1e-7);
	EXPECT_NEAR(plan.goal_position.lon, new_home.lon, 1e-7);
	EXPECT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
	EXPECT_TRUE(_rtl.follower().isPlanUpToDate(mission));
}

// Commander can correct the Home altitude after takeoff. A new plan would pick up the corrected Home altitude.
TEST_F(RtlRouteReturnTest, HomeAltitudeCorrectionKeepsThePlan)
{
	publishHomePosition(makePositionFromOffset(kBaseLat, kBaseLon, 0.f, -100.f, kHomeAlt));
	moveTo(60.f, 0.f, kRouteAlt);
	const mission_s mission = loadRoute(squareMission(), {}, 1);
	_rtl.run(true);
	reachStep();
	reachStep();
	ASSERT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND);
	ASSERT_EQ(_rtl.follower().plan().goal_type, mission_route::GoalType::kHome);
	ASSERT_FLOAT_EQ(_rtl.follower().plan().goal_position.alt, kHomeAlt);
	moveTo(0.f, -50.f, kRouteAlt);
	_rtl.run(true);

	// WHEN: commander corrects the Home altitude by 1.5 m
	home_position_s home = *_navigator.get_home_position();
	home.alt += 1.5f;
	home.update_count++;
	_home_pub.publish(home);
	*_navigator.get_home_position() = home;
	_rtl.run(true);

	// THEN: no replan, the vehicle flies on to Home
	EXPECT_FLOAT_EQ(_rtl.follower().plan().goal_position.alt, kHomeAlt);
	EXPECT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND);
	EXPECT_TRUE(_rtl.follower().isPlanUpToDate(mission));
}

class RtlRouteLoadingTest : public RtlRouteReturnTest, public ::testing::WithParamInterface<HoldCase> {};

// WHY: an upload makes the route outdated at once, and is loaded and checked within moments. Return holds only for
// that time, not until its retry 2 s later.
// WHAT: an upload during the route with one part missing: Return holds where the vehicle is, without a message. In the
// cycle after the part arrives, the retry not due, Return flies the new route, without a message.
TEST_P(RtlRouteLoadingTest, UploadIsFlownOnceItIsLoaded)
{
	moveTo(200.f, 60.f, kRouteAlt);
	mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_rtl.run(true);
	reachStep();
	ASSERT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_DEFAULT);
	ASSERT_EQ(FollowerPeer::index(_rtl.follower()), 2);

	// GIVEN: 20 m beside the route, an upload with one part missing
	moveTo(220.f, 100.f, kRouteAlt);

	switch (GetParam().missing) {
	case MissingInput::MissionCheck:
		// Mission still names the mission before this upload.
		mission = uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
		loadRouteCache(mission);
		break;

	case MissingInput::CheckWithThisFence:
		mission.geofence_id = 5;
		publishMission(mission);
		break;

	case MissingInput::MissionInRouteCache:
		mission = uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
		markMissionChecked(mission);
		break;

	case MissingInput::RallyPointsLoaded:
		mission = uploadRallyPoints(mission, 33);
		_navigator.get_mission_route_cache().update(mission);
		break;

	case MissingInput::RallyPointsSeen:
		mission = uploadRallyPoints(mission, 33);
		break;

	case MissingInput::Geofence:
		// Mission's check already names this fence, as after an upload that is taken back, but the fence loads.
		mission.geofence_id = 5;
		publishMission(mission);
		markMissionChecked(mission);
		_navigator.get_geofence().updateFence();
		break;
	}

	navigator_test::EventRecorder hold_events;
	navigator_test::EventRecorder found_events;

	// WHEN: RTL runs, twice
	_rtl.run(true);
	_rtl.run(true);

	// THEN: Return holds where the vehicle is
	expectHold();
	float north_m = NAN;
	float east_m = NAN;
	offsetOf(currentSetpoint().lat, currentSetpoint().lon, north_m, east_m);
	EXPECT_NEAR(north_m, 220.f, 0.1f);
	EXPECT_NEAR(east_m, 100.f, 0.1f);

	// WHEN: the part arrives, the retry not due
	switch (GetParam().missing) {
	case MissingInput::MissionCheck:
	case MissingInput::CheckWithThisFence:
		markMissionChecked(mission);
		break;

	case MissingInput::Geofence:
		loadFence();
		break;

	default:
		loadRouteCache(mission);
		break;
	}

	_rtl.startRetryIntervalForTest();
	_rtl.run(true);

	// THEN: Return flies the new route, without a message
	EXPECT_TRUE(_rtl.follower().isPlanUpToDate(mission));
	EXPECT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT);
	EXPECT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
	EXPECT_FALSE(hold_events.sent(events::ID("rtl_route_unavailable")));
	EXPECT_FALSE(found_events.sent(events::ID("rtl_route_found")));
}

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RtlRouteLoadingTest,
	::testing::Values(
		HoldCase{"MissionNotChecked", MissingInput::MissionCheck},
		HoldCase{"MissionCheckedWithOtherFence", MissingInput::CheckWithThisFence},
		HoldCase{"MissionNotInRouteCache", MissingInput::MissionInRouteCache},
		HoldCase{"RallyPointsLoading", MissingInput::RallyPointsLoaded},
		HoldCase{"RallyPointsNotSeenByRouteCache", MissingInput::RallyPointsSeen},
		HoldCase{"GeofenceLoading", MissingInput::Geofence}),
	[](const ::testing::TestParamInfo<HoldCase> &param_info)
{
	return std::string(param_info.param.test_name);
});

// WHY: an upload during the hold is the usual way to give Return a route again, so it is planned once it is loaded.
// WHAT: Return holds with a rejected mission, and its hold is reported. A new mission is uploaded: in the cycle after
// it is loaded and checked, the retry not due, Return flies its route and says so.
TEST_F(RtlRouteReturnTest, UploadDuringTheHoldIsFlownOnceItIsLoaded)
{
	moveTo(220.f, 60.f, kRouteAlt);
	mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_navigator.get_mission_result()->valid = false;
	navigator_test::EventRecorder found_events;

	// GIVEN: a reported hold
	_rtl.run(true);
	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);
	expectHold();

	// WHEN: a mission is uploaded, and RTL runs while it loads
	mission = uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
	_rtl.run(true);
	expectHold();

	// WHEN: it is loaded and checked, the retry not due
	loadRouteCache(mission);
	markMissionChecked(mission);
	_rtl.startRetryIntervalForTest();
	_rtl.run(true);

	// THEN: Return flies the route and reports it
	EXPECT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT);
	EXPECT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE);
	EXPECT_TRUE(_rtl.follower().isPlanUpToDate(mission));
	EXPECT_TRUE(found_events.sent(events::ID("rtl_route_found")));
}

// WHY: a ground station uploads the mission, the geofence and the rally points one after the other. A plan can fail
// on the first part and succeed once the last one is loaded. So a failed plan on a loaded upload changes nothing: no
// message, no status, the same hold point, and the retry that reports the hold is not postponed.
// WHAT: a mission upload during the route that Mission rejects once it is loaded, then a geofence upload with which
// Mission accepts it: Return holds at the same point without a message or a status, then flies the route.
TEST_F(RtlRouteReturnTest, FailedPlanOnALoadedUploadChangesNothing)
{
	moveTo(200.f, 60.f, kRouteAlt);
	mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_rtl.run(true);
	navigator_test::EventRecorder hold_events;
	navigator_test::EventRecorder found_events;

	// GIVEN: a mission upload that still loads ended the route
	mission = uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
	_rtl.run(true);
	expectHold();
	const position_setpoint_s hold = currentSetpoint();

	// WHEN: it is loaded and Mission rejects it, the vehicle 10 m further
	loadRouteCache(mission);
	markMissionChecked(mission);
	_navigator.get_mission_result()->valid = false;
	moveTo(210.f, 60.f, kRouteAlt);
	_rtl.startRetryIntervalForTest();
	const hrt_abstime retry_start = _rtl.retryStartForTest();
	(void)status();
	_rtl.run(true);

	// THEN: Return holds at the same point, without a status, and the retry is not postponed
	EXPECT_FALSE(_rtl_status_sub.updated());
	EXPECT_EQ(_rtl.retryStartForTest(), retry_start);
	expectHold();
	EXPECT_DOUBLE_EQ(currentSetpoint().lat, hold.lat);
	EXPECT_DOUBLE_EQ(currentSetpoint().lon, hold.lon);

	// WHEN: a geofence upload follows, and Mission accepts the mission with it
	mission.geofence_id = 5;
	publishMission(mission);
	_rtl.run(true);
	markMissionChecked(mission);
	_rtl.run(true);

	// THEN: Return flies the route, and the hold had no message
	EXPECT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT);
	EXPECT_TRUE(_rtl.follower().isPlanUpToDate(mission));
	EXPECT_FALSE(hold_events.sent(events::ID("rtl_route_unavailable")));
	EXPECT_FALSE(found_events.sent(events::ID("rtl_route_found")));
}

// WHY: a failed plan on a loaded upload has no message, but it must not silence the hold: the retry still reports it.
// WHAT: an upload during the route that Mission rejects once it is loaded: no message in that cycle, and the hold is
// reported when the retry fails too.
TEST_F(RtlRouteReturnTest, HoldAfterAFailedPlanOnALoadedUploadIsReported)
{
	moveTo(200.f, 60.f, kRouteAlt);
	mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_rtl.run(true);
	navigator_test::EventRecorder hold_events;

	// GIVEN: an upload ended the route, and Mission rejected it once it was loaded
	mission = uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
	_rtl.run(true);
	loadRouteCache(mission);
	markMissionChecked(mission);
	_navigator.get_mission_result()->valid = false;
	_rtl.startRetryIntervalForTest();
	_rtl.run(true);
	expectHold();
	EXPECT_FALSE(hold_events.sent(events::ID("rtl_route_unavailable")));

	// WHEN: the retry fails too
	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);

	// THEN: the hold is reported
	EXPECT_TRUE(hold_events.sent(events::ID("rtl_route_unavailable")));
}

namespace
{

struct LandingCase {
	const char *test_name;
	std::vector<mission_item_s> rally_points;
	int32_t precision_land;
};

} // namespace

class RtlRouteLandingTest : public RtlRouteReturnTest, public ::testing::WithParamInterface<LandingCase> {};

TEST_P(RtlRouteLandingTest, RallyUploadDuringDescentHoldsThenFliesToTheNewSite)
{
	const LandingCase &c = GetParam();
	setParam("RTL_LAND_DELAY", 0.f);
	setParam("RTL_PLD_MD", c.precision_land);
	// Start directly above the landing site, 10 m above touchdown.
	moveTo(0.f, 100.f, kHomeAlt + 10.f);
	mission_s mission = loadRoute(squareMission(), c.rally_points, 4);
	_rtl.run(true);
	ASSERT_TRUE(FollowerPeer::isDescending(_rtl.follower()));
	ASSERT_EQ(_navigator.get_precland()->is_activated(), c.precision_land != 0);

	mission = uploadRallyPoints(mission, 35);
	_rtl.run(true);
	expectHold();
	EXPECT_FALSE(_navigator.get_precland()->is_activated());

	loadRouteCache(mission);
	_rtl.run(true);

	const auto &plan = _rtl.follower().plan();
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_TRUE(_rtl.follower().isPlanUpToDate(mission));
	ASSERT_FALSE(FollowerPeer::isDescending(_rtl.follower()));

	for (int step = 0; step < 10 && !FollowerPeer::isDescending(_rtl.follower()); ++step) {
		reachStep();
	}

	ASSERT_TRUE(FollowerPeer::isDescending(_rtl.follower()));
	const mission_item_s new_site = rallyPoint(100.f, 230.f);
	EXPECT_DOUBLE_EQ(FollowerPeer::missionItem(_rtl.follower()).lat, new_site.lat);
	EXPECT_DOUBLE_EQ(FollowerPeer::missionItem(_rtl.follower()).lon, new_site.lon);
	EXPECT_FALSE(_navigator.get_mission_result()->finished);
}

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RtlRouteLandingTest,
	::testing::Values(
		LandingCase{"LandAtRallyPoint", {rallyPoint(0.f, 100.f)}, 0},
		LandingCase{"PrecisionLandAtRallyPoint", {rallyPoint(0.f, 100.f)}, 1},
		LandingCase{"LandAtMissionLanding", {}, 0}),
	[](const ::testing::TestParamInfo<LandingCase> &param_info)
{
	return std::string(param_info.param.test_name);
});

class RtlRouteLandingUploadTest : public RtlRouteReturnTest, public ::testing::WithParamInterface<bool> {};

TEST_P(RtlRouteLandingUploadTest, UploadAndTouchdownInTheSameCyclePreserveTheReplacementMission)
{
	moveTo(0.f, 100.f, kHomeAlt + 20.f);
	auto items = squareMission();
	items.back().land_precision = 1;
	loadRoute(items, {}, 4);
	_rtl.run(true);
	ASSERT_TRUE(FollowerPeer::isDescending(_rtl.follower()));
	ASSERT_TRUE(_navigator.get_precland()->is_activated());
	const rtl_time_estimate_s before_upload = _rtl.follower().calc_rtl_time_estimate();
	ASSERT_TRUE(before_upload.valid);

	// A MAVLink upload starts its own cursor, including when its checksum matches the completed landing's mission.
	const bool same_items = GetParam();

	if (!same_items) {
		items.resize(2);
	}

	const mission_s mission = loadRoute(items, {}, 0, same_items ? 31 : 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
	const rtl_time_estimate_s after_upload = _rtl.follower().calc_rtl_time_estimate();
	EXPECT_TRUE(after_upload.valid);
	EXPECT_FLOAT_EQ(after_upload.time_estimate, before_upload.time_estimate);
	mission_result_s &result = *_navigator.get_mission_result();
	result.seq_reached = -1;
	reachStep();

	EXPECT_EQ(FollowerPeer::missionItem(_rtl.follower()).nav_cmd, NAV_CMD_IDLE);
	EXPECT_EQ(result.mission_id, mission.mission_id);
	EXPECT_EQ(result.seq_reached, -1);
	EXPECT_FALSE(result.finished);
	EXPECT_FALSE(_navigator.get_precland()->is_activated());
}

INSTANTIATE_TEST_SUITE_P(DifferentAndIdenticalContents, RtlRouteLandingUploadTest, ::testing::Bool());

TEST_F(RtlRouteReturnTest, MovingHomeDuringTheFinalDescentReplansToTheNewHome)
{
	setParam("RTL_LAND_DELAY", 0.f);
	moveTo(0.f, 0.f, kHomeAlt + 10.f);
	const mission_s mission = loadRoute(squareMission(), {}, 0);
	_rtl.run(true);
	ASSERT_EQ(_rtl.follower().plan().goal_type, mission_route::GoalType::kHome);
	ASSERT_TRUE(FollowerPeer::isDescending(_rtl.follower()));
	const auto new_home = makePositionFromOffset(kBaseLat, kBaseLon, 0.f, -100.f, kHomeAlt);
	publishHomePosition(new_home);
	_rtl.run(true);

	const auto &plan = _rtl.follower().plan();
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kHome);
	EXPECT_DOUBLE_EQ(plan.goal_position.lat, new_home.lat);
	EXPECT_DOUBLE_EQ(plan.goal_position.lon, new_home.lon);
	EXPECT_TRUE(_rtl.follower().isPlanUpToDate(mission));
	EXPECT_FALSE(FollowerPeer::isDescending(_rtl.follower()));
}

// WHY: a Return that has its route keeps it. Replanning it every 2 s would start each time with a new join.
// WHAT: without an upload, the retry interval passing does not restart the route.
TEST_F(RtlRouteReturnTest, RouteIsNotReplannedWithoutAnUpload)
{
	moveTo(220.f, 60.f, kRouteAlt);
	loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_rtl.run(true);
	reachStep();
	ASSERT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_DEFAULT);
	moveTo(220.f, 100.f, kRouteAlt);
	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);

	EXPECT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_DEFAULT);
	EXPECT_EQ(FollowerPeer::index(_rtl.follower()), 2);
}

namespace
{

enum class MissionChange : uint8_t { Upload, Clear, FenceRejectsMission };

struct GoalStepCase {
	const char *test_name;
	float vehicle_north_m;
	float vehicle_east_m;
	int32_t current_seq;
	std::vector<mission_item_s> rally_points;
	float landing_yaw;
	float land_delay;
	FollowerPeer::WorkItemType step;
	MissionChange change;
	ExpectedStep after; ///< the step after the replan, unless it holds
	bool holds;
	uint8_t vehicle_type{kMulticopter};
};

} // namespace

class RtlRouteGoalStepTest : public RtlRouteReturnTest, public ::testing::WithParamInterface<GoalStepCase> {};

// WHY: above the goal Return still follows uploads: a new or cleared mission makes the plan outdated. It replans at once,
// as on the route, and neither completes Return nor marks the mission finished.
// WHAT: a mission upload during the move, the turn above a mission landing, the wait or the circle of a fixed-wing, a
// mission clear and a fence that makes Mission reject the mission during the wait: Return flies the new plan from where
// the vehicle is, or holds.
TEST_P(RtlRouteGoalStepTest, MissionChangeAboveTheGoalReplansAtOnce)
{
	const GoalStepCase &c = GetParam();
	setParam("RTL_LAND_DELAY", c.land_delay);
	publishVehicle(false, true, c.vehicle_type);
	std::vector<mission_item_s> items = squareMission();
	items[4].yaw = c.landing_yaw;
	moveTo(c.vehicle_north_m, c.vehicle_east_m, kRouteAlt);
	mission_s mission = loadRoute(items, c.rally_points, c.current_seq);
	uORB::SubscriptionData<mode_completed_s> mode_completed_sub{ORB_ID(mode_completed)};
	(void)mode_completed_sub.update();
	_rtl.run(true);

	for (int step = 0; (step < 6) && (FollowerPeer::workItem(_rtl.follower()) != c.step); ++step) {
		reachStep();
	}

	ASSERT_EQ(FollowerPeer::workItem(_rtl.follower()), c.step);

	// GIVEN: a new mission, loaded and checked, a cleared one, or a new fence that Mission rejects the mission with
	if (c.change == MissionChange::Upload) {
		mission = uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
		loadRouteCache(mission);
		markMissionChecked(mission);

	} else if (c.change == MissionChange::FenceRejectsMission) {
		mission.geofence_id = 5;
		mission.timestamp = hrt_absolute_time();
		publishMission(mission);
		markMissionChecked(mission);
		_navigator.get_mission_result()->valid = false;

	} else {
		mission_s cleared{};
		cleared.timestamp = hrt_absolute_time();
		cleared.land_start_index = -1;
		cleared.land_index = -1;
		cleared.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_1;
		publishMission(cleared);
		*_navigator.get_mission_result() = {};
	}

	navigator_test::EventRecorder events;

	// WHEN: RTL runs
	_rtl.run(true);

	// THEN: Return flies the new route from where the vehicle is, or holds there, without completing anything
	if (c.holds) {
		expectHold();
		// Reported once the retry fails too, not at the replan.
		EXPECT_FALSE(events.sent(events::ID("rtl_route_unavailable")));
		_rtl.expireRetryIntervalForTest();
		_rtl.run(true);
		expectHold();
		EXPECT_TRUE(events.sent(events::ID("rtl_route_unavailable")));

	} else {
		EXPECT_EQ(FollowerPeer::missionId(_rtl.follower()), 32u);
		EXPECT_EQ(status().rtl_type, rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT);
		expectStep(c.after, _rtl.follower(), c.land_delay);
	}

	EXPECT_FALSE(mode_completed_sub.update());
	EXPECT_FALSE(_navigator.get_mission_result()->finished);
}

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RtlRouteGoalStepTest,
	::testing::Values(
		GoalStepCase{"MissionUploadDuringTheMove", 101.f, 215.f, 3, {rallyPoint(100.f, 230.f)}, NAN, 0.f, FollowerPeer::WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND, MissionChange::Upload, {Step::MoveToLand, 100.f, 230.f, kRouteAlt, 3, false}, false},
		// The turn to the heading of a mission landing; the uploaded landing has none.
		GoalStepCase{"MissionUploadDuringTheTurn", 50.f, 210.f, 3, {}, 1.5f, 0.f, FollowerPeer::WorkItemType::WORK_ITEM_TYPE_ALIGN_TO_LAND, MissionChange::Upload, {Step::Land, 0.f, 100.f, kHomeAlt, 4, true}, false},
		GoalStepCase{"MissionUploadDuringTheWait", 101.f, 215.f, 3, {rallyPoint(100.f, 230.f)}, NAN, 5.f, FollowerPeer::WorkItemType::WORK_ITEM_TYPE_LAND_DELAY, MissionChange::Upload, {Step::Wait, 100.f, 230.f, kHomeAlt + 30.f, 3, false}, false},
		// A fixed-wing circles around the rally point during the wait, and stays there.
		GoalStepCase{"MissionUploadOnTheCircle", 101.f, 215.f, 3, {rallyPoint(100.f, 230.f)}, NAN, 5.f, FollowerPeer::WorkItemType::WORK_ITEM_TYPE_LAND_DELAY, MissionChange::Upload, {Step::Wait, 100.f, 230.f, kHomeAlt + 30.f, 3, false}, false, kFixedWing},
		GoalStepCase{"MissionClearDuringTheWait", 101.f, 215.f, 3, {rallyPoint(100.f, 230.f)}, NAN, 5.f, FollowerPeer::WorkItemType::WORK_ITEM_TYPE_LAND_DELAY, MissionChange::Clear, {}, true},
		GoalStepCase{"FenceRejectsTheMissionDuringTheWait", 101.f, 215.f, 3, {rallyPoint(100.f, 230.f)}, NAN, 5.f, FollowerPeer::WorkItemType::WORK_ITEM_TYPE_LAND_DELAY, MissionChange::FenceRejectsMission, {}, true}),
	[](const ::testing::TestParamInfo<GoalStepCase> &param_info)
{
	return std::string(param_info.param.test_name);
});

// WHY: Return never takes off again on its own, and a ground station may upload after the landing.
// WHAT: after touchdown, a new mission, loaded and checked, does not replan.
TEST_F(RtlRouteReturnTest, UploadAfterTouchdownDoesNotReplan)
{
	setParam("RTL_LAND_DELAY", 0.f);
	moveTo(101.f, 226.f, kRouteAlt);
	mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 3);
	_rtl.run(true);
	reachStep();
	ASSERT_EQ(FollowerPeer::missionItem(_rtl.follower()).nav_cmd, NAV_CMD_IDLE);
	navigator_test::EventRecorder events;

	mission = uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
	loadRouteCache(mission);
	markMissionChecked(mission);
	_rtl.run(true);

	EXPECT_EQ(FollowerPeer::missionId(_rtl.follower()), 31u);
	EXPECT_EQ(FollowerPeer::missionItem(_rtl.follower()).nav_cmd, NAV_CMD_IDLE);
	EXPECT_FALSE(events.sent(events::ID("rtl_route_unavailable")));
}

namespace
{

enum class Idle : uint8_t { StartedWithoutRoute, StartedWithRoute, AfterTouchdown };

struct GroundCase {
	const char *test_name;
	Idle idle;
};

} // namespace

class RtlRouteGroundTest : public RtlRouteReturnTest, public ::testing::WithParamInterface<GroundCase> {};

// WHY: Return never takes off. On the ground it reports itself complete, as the other Return types do, and stays idle,
// also when the land detector then reports a takeoff. Example: a vehicle lifted by hand, a moving deck.
// WHAT: started on the ground without and with a route, and after touchdown at the goal: idle, completed once, no
// message; then a takeoff report with a new route or upload and the retry due: still idle.
TEST_P(RtlRouteGroundTest, IdleOnTheGroundStaysThere)
{
	setParam("RTL_LAND_DELAY", 0.f);
	uORB::SubscriptionData<mode_completed_s> mode_completed_sub{ORB_ID(mode_completed)};
	(void)mode_completed_sub.update();
	navigator_test::EventRecorder hold_events;
	navigator_test::EventRecorder refuse_events;
	mission_s mission{};

	switch (GetParam().idle) {
	case Idle::StartedWithoutRoute:
		publishVehicle(true);
		moveTo(0.f, 0.f, kHomeAlt);
		mission.timestamp = hrt_absolute_time();
		publishMission(mission);
		_rtl.run(true);
		break;

	case Idle::StartedWithRoute:
		publishVehicle(true);
		moveTo(0.f, 0.f, kHomeAlt);
		mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 0);
		_rtl.run(true);
		EXPECT_TRUE(_rtl.follower().plan().valid());
		break;

	case Idle::AfterTouchdown:
		moveTo(101.f, 226.f, kRouteAlt);
		mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 3);
		_rtl.run(true);
		reachStep();
		break;
	}

	// THEN: idle, Return completed once, without a message
	ASSERT_EQ(FollowerPeer::missionItem(_rtl.follower()).nav_cmd, NAV_CMD_IDLE);
	EXPECT_FALSE(_navigator.get_mission_result()->finished);
	ASSERT_TRUE(mode_completed_sub.update());
	EXPECT_EQ(mode_completed_sub.get().nav_state, vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);
	EXPECT_FALSE(refuse_events.sent(events::ID("mission_not_valid_refuse")));
	EXPECT_FALSE(hold_events.sent(events::ID("rtl_route_unavailable")));

	// WHEN: the land detector reports a takeoff, a route becomes available or a new mission arrives, and the retry is due
	publishVehicle(false);

	if (mission.count == 0) {
		loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 0);

	} else {
		mission = uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
		loadRouteCache(mission);
		markMissionChecked(mission);
	}

	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);
	_rtl.run(true);

	// THEN: Return stays idle
	EXPECT_EQ(FollowerPeer::missionItem(_rtl.follower()).nav_cmd, NAV_CMD_IDLE);
	EXPECT_FALSE(hold_events.sent(events::ID("rtl_route_unavailable")));
	EXPECT_FALSE(mode_completed_sub.update());
}

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RtlRouteGroundTest,
	::testing::Values(
		GroundCase{"StartedWithoutRoute", Idle::StartedWithoutRoute},
		GroundCase{"StartedWithRoute", Idle::StartedWithRoute},
		GroundCase{"AfterTouchdown", Idle::AfterTouchdown}),
	[](const ::testing::TestParamInfo<GroundCase> &param_info)
{
	return std::string(param_info.param.test_name);
});

// WHY: the branch-off point is still on the route, so an upload there replans at once, as on the route.
// WHAT: a new mission during the branch-off step restarts Return on it.
TEST_F(RtlRouteReturnTest, UploadDuringTheBranchOffReplans)
{
	moveTo(200.f, 60.f, kRouteAlt);
	mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_rtl.run(true);
	reachStep();
	reachStep();
	ASSERT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_BRANCH_OFF);

	moveTo(150.f, 200.f, kRouteAlt);
	mission = uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
	loadRouteCache(mission);
	markMissionChecked(mission);
	_rtl.run(true);

	EXPECT_EQ(FollowerPeer::missionId(_rtl.follower()), 32u);
	EXPECT_TRUE(_rtl.follower().isPlanUpToDate(mission));
}

// WHY: RTL plans before the follower runs. Otherwise the follower would first advance on the old mission and publish it
// over the upload.
// WHAT: an upload in the cycle the vehicle reaches a route item: the mission topic keeps the upload.
TEST_F(RtlRouteReturnTest, UploadWhileReachingARouteItemKeepsTheUpload)
{
	moveTo(200.f, 60.f, kRouteAlt);
	mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_rtl.run(true);
	reachStep();
	ASSERT_EQ(FollowerPeer::index(_rtl.follower()), 2);

	// GIVEN: the vehicle at item 2, and a new mission with the same current item
	moveTo(200.f, 200.f, kRouteAlt);
	mission = uploadCopy(mission, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
	loadRouteCache(mission);
	markMissionChecked(mission);

	// WHEN: RTL runs
	_rtl.run(true);

	// THEN: the mission topic names the upload
	uORB::SubscriptionData<mission_s> mission_sub{ORB_ID(mission)};
	mission_sub.update();
	EXPECT_EQ(mission_sub.get().mission_id, 32u);
}

// WHY: a pause leaves the route. Return plans again from where the vehicle is when it continues.
// WHAT: paused on the route and moved 20 m aside, Return joins the route again beside the vehicle.
TEST_F(RtlRouteReturnTest, ResumeAfterAPauseJoinsTheRouteAgain)
{
	moveTo(200.f, 60.f, kRouteAlt);
	loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_rtl.run(true);
	reachStep();
	ASSERT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_DEFAULT);

	_rtl.run(false);
	moveTo(220.f, 120.f, kRouteAlt);
	_rtl.run(true);

	expectStep({Step::Join, 200.f, 120.f, kRouteAlt, 2, false}, _rtl.follower());
}

TEST_F(RtlRouteReturnTest, ResumeAboveTheRallyLegDescendsOnTheWayToTheRallyPoint)
{
	setParam("RTL_LAND_DELAY", 5.f);
	setParam("RTL_DESCEND_ALT", 30.f);
	moveTo(180.f, 190.f, kRouteAlt);
	loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 3);
	_rtl.run(true);
	reachStep();
	ASSERT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_BRANCH_OFF);
	reachStep();
	expectStep({Step::MoveToLand, 100.f, 230.f, kRouteAlt, 3, false}, _rtl.follower());

	// Hold halfway along the final leg and use GoTo to climb 20 m before selecting Return again.
	moveTo(101.f, 215.f, kRouteAlt);
	_rtl.run(false);
	moveTo(101.f, 215.f, kRouteAlt + 20.f);
	_rtl.run(true);

	expectStep({Step::MoveToLand, 100.f, 230.f, kRouteAlt, 3, false}, _rtl.follower());
	const float remaining_s = expectedTime({{15.03f, -20.f, 0.f}, {0.f, -30.f, 5.f}, {0.f, -30.f, 0.f}});
	EXPECT_NEAR(_rtl.follower().calc_rtl_time_estimate().time_estimate, remaining_s, 0.1f);
	reachStep();
	expectStep({Step::Wait, 100.f, 230.f, kHomeAlt + 30.f, 3, false}, _rtl.follower(), 5.f);
}

TEST_F(RtlRouteReturnTest, ResumeAboveTheHomeLegDescendsOnTheWayToHome)
{
	setParam("RTL_LAND_DELAY", 5.f);
	setParam("RTL_DESCEND_ALT", 30.f);
	publishHomePosition(makePositionFromOffset(kBaseLat, kBaseLon, 0.f, -100.f, kHomeAlt));
	moveTo(0.f, -50.f, kRouteAlt);
	loadRoute(squareMission(), {}, 1);
	_rtl.run(true);
	expectStep({Step::MoveToLand, 0.f, -100.f, kRouteAlt, 0, false}, _rtl.follower());

	// Hold halfway from TAKEOFF to Home, use GoTo to climb 30 m, then resume Return.
	_rtl.run(false);
	moveTo(0.f, -50.f, kRouteAlt + 30.f);
	_rtl.run(true);

	expectStep({Step::MoveToLand, 0.f, -100.f, kRouteAlt, 0, false}, _rtl.follower());
	reachStep();
	expectStep({Step::Wait, 0.f, -100.f, kHomeAlt + 30.f, 0, false}, _rtl.follower(), 5.f);
	reachStep();
	expectStep({Step::Land, 0.f, -100.f, kHomeAlt, 0, false}, _rtl.follower());
}

TEST_F(RtlRouteReturnTest, ResumingLandingNearTheRallyPointTakesPriorityAboveTheFinalLeg)
{
	setParam("RTL_LAND_DELAY", 0.f);
	moveTo(100.f, 229.f, kRouteAlt + 50.f);
	loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 3);
	_rtl.run(true);
	expectStep({Step::Land, 100.f, 230.f, kHomeAlt, 3, false}, _rtl.follower());

	// Pause the descent while still 30 m above the final leg and one metre from the rally point.
	moveTo(100.f, 229.f, kRouteAlt + 30.f);
	_rtl.run(false);
	_rtl.run(true);
	expectStep({Step::Land, 100.f, 230.f, kHomeAlt, 3, false}, _rtl.follower());
}

// WHY: a pause ends the wait. Return plans again from above the goal when it continues (a documented limit).
// WHAT: paused after 3 s of a 5 s wait, Return waits the whole delay again, then lands.
TEST_F(RtlRouteReturnTest, ResumeDuringTheWaitWaitsAgain)
{
	setParam("RTL_LAND_DELAY", 5.f);
	moveTo(101.f, 215.f, kRouteAlt);
	loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 3);
	_rtl.run(true);
	reachStep();
	ASSERT_EQ(FollowerPeer::workItem(_rtl.follower()), WorkItemType::WORK_ITEM_TYPE_LAND_DELAY);
	moveTo(100.f, 230.f, kHomeAlt + 30.f);
	_rtl.run(true);
	FollowerPeer::ageWaypointReached(_rtl.follower(), 3.f);

	_rtl.run(false);
	_rtl.run(true);

	expectStep({Step::Wait, 100.f, 230.f, kHomeAlt + 30.f, 3, false}, _rtl.follower(), 5.f);
	const float wait_and_landing_s = expectedTime({{0.f, 0.f, 5.f}, {0.f, -30.f, 0.f}});
	EXPECT_NEAR(_rtl.follower().calc_rtl_time_estimate().time_estimate, wait_and_landing_s, 0.1f);
	reachStep();
	EXPECT_EQ(FollowerPeer::missionItem(_rtl.follower()).nav_cmd, NAV_CMD_LAND);
}

// WHY: a fixed-wing cannot stop near the ground to wait for a new route.
// WHAT: rally points uploaded during the final descent do not change the landing, which completes Return.
TEST_F(RtlRouteReturnTest, FixedWingFinishesItsLandingAfterAnUpload)
{
	setParam("RTL_LAND_DELAY", 0.f);
	publishVehicle(false, true, kFixedWing);
	moveTo(0.f, 210.f, kRouteAlt);
	const mission_s mission = loadRoute(squareMission(), {}, 4);
	_rtl.run(true);

	for (int step = 0; step < 4 && !FollowerPeer::isDescending(_rtl.follower()); ++step) {
		reachStep();
	}

	expectStep({Step::Land, 0.f, 100.f, kHomeAlt, 4, true}, _rtl.follower());

	loadRouteCache(uploadRallyPoints(mission, 35));
	_rtl.run(true);
	expectStep({Step::Land, 0.f, 100.f, kHomeAlt, 4, true}, _rtl.follower());

	reachStep();
	EXPECT_EQ(FollowerPeer::missionItem(_rtl.follower()).nav_cmd, NAV_CMD_IDLE);
}

// WHY: a fixed-wing without a route cannot stop either.
// WHAT: it circles around its position, without the braking distance of a multicopter, keeps that circle at a failed
// retry, and flies the route once it is found.
TEST_F(RtlRouteReturnTest, FixedWingCirclesUntilARouteIsFound)
{
	publishVehicle(false, true, kFixedWing);
	publishLocalPosition(15.f);
	moveTo(220.f, 60.f, kRouteAlt);
	const mission_s mission = loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	_navigator.get_mission_result()->valid = false;
	_rtl.run(true);
	expectHold();
	const position_setpoint_s circle = currentSetpoint();
	EXPECT_EQ(circle.type, position_setpoint_s::SETPOINT_TYPE_LOITER);
	EXPECT_FLOAT_EQ(circle.loiter_radius, _navigator.get_default_loiter_rad());
	float north_m = NAN;
	float east_m = NAN;
	offsetOf(circle.lat, circle.lon, north_m, east_m);
	EXPECT_NEAR(north_m, 220.f, 0.1f);
	EXPECT_NEAR(east_m, 60.f, 0.1f);

	moveTo(220.f, 140.f, kRouteAlt);
	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);
	expectHold();
	EXPECT_DOUBLE_EQ(currentSetpoint().lat, circle.lat);
	EXPECT_DOUBLE_EQ(currentSetpoint().lon, circle.lon);

	markMissionChecked(mission);
	_rtl.expireRetryIntervalForTest();
	_rtl.run(true);
	// The leg is 20 m beside the centre and leaves the circle 88 m from it.
	expectStep({Step::Join, 200.f, 145.7f, kRouteAlt, 2, false}, _rtl.follower());
}

namespace
{

struct AbortCase {
	const char *test_name;
	float vehicle_north_m;
	float vehicle_east_m;
	int32_t current_seq;
	std::vector<mission_item_s> rally_points;
	bool upload; ///< a mission arrives during the final descent
	int32_t index_after_abort;
};

} // namespace

class RtlRouteAbortTest : public RtlRouteReturnTest, public ::testing::WithParamInterface<AbortCase> {};

// WHY: after an aborted mission landing, Mission and Return start its approach again. A rally point or Home is not in the
// mission, and an uploaded mission has its own current item.
// WHAT: the vehicle holds above the landing. Only the abort of the landing of the uploaded mission changes its current item.
TEST_P(RtlRouteAbortTest, LandingAbortMovesOnlyTheIndexOfItsOwnMission)
{
	const AbortCase &c = GetParam();
	setParam("RTL_LAND_DELAY", 0.f);
	publishVehicle(false, true, kFixedWing);
	std::vector<mission_item_s> items = squareMission();
	mission_item_s land_start{};
	land_start.nav_cmd = NAV_CMD_DO_LAND_START;
	land_start.autocontinue = true;
	items.insert(items.begin() + 3, land_start);
	moveTo(c.vehicle_north_m, c.vehicle_east_m, kRouteAlt);
	mission_s mission = loadRoute(items, c.rally_points, c.current_seq);
	_rtl.run(true);

	for (int step = 0; step < 5 && !FollowerPeer::isDescending(_rtl.follower()); ++step) {
		reachStep();
	}

	ASSERT_TRUE(FollowerPeer::isDescending(_rtl.follower()));

	if (c.upload) {
		mission = writeRoute(items, c.rally_points, 1, 32, DM_KEY_WAYPOINTS_OFFBOARD_1);
	}

	uORB::SubscriptionData<vehicle_command_s> command_sub{ORB_ID(vehicle_command)};
	uORB::Publication<position_controller_landing_status_s> landing_status_pub{ORB_ID(position_controller_landing_status)};
	position_controller_landing_status_s landing_status{};
	landing_status.timestamp = hrt_absolute_time();
	landing_status.abort_status = position_controller_landing_status_s::ABORTED_BY_OPERATOR;
	landing_status_pub.publish(landing_status);
	_rtl.run(true);

	EXPECT_EQ(FollowerPeer::missionItem(_rtl.follower()).nav_cmd, NAV_CMD_LOITER_UNLIMITED);
	command_sub.update();
	EXPECT_EQ(command_sub.get().command, vehicle_command_s::VEHICLE_CMD_DO_REPOSITION);
	uORB::SubscriptionData<mission_s> mission_sub{ORB_ID(mission)};
	EXPECT_EQ(mission_sub.get().mission_id, mission.mission_id);
	EXPECT_EQ(mission_sub.get().current_seq, c.index_after_abort);

	// End the abort for the tests that follow.
	landing_status.abort_status = position_controller_landing_status_s::NOT_ABORTED;
	landing_status_pub.publish(landing_status);
}

// The landing sequence starts at item 3, with its first waypoint at item 4 and the landing at item 5.
INSTANTIATE_TEST_SUITE_P(
	RTL,
	RtlRouteAbortTest,
	::testing::Values(
		AbortCase{"MissionLanding", 50.f, 210.f, 4, {}, false, 3},
		AbortCase{"MissionLandingAfterAnUpload", 50.f, 210.f, 4, {}, true, 1},
		AbortCase{"RallyPoint", 60.f, 210.f, 4, {rallyPoint(30.f, 230.f)}, false, 4},
		AbortCase{"Home", 0.f, 0.f, 1, {}, false, 0}),
	[](const ::testing::TestParamInfo<AbortCase> &param_info)
{
	return std::string(param_info.param.test_name);
});

namespace
{

struct VehicleCase {
	const char *test_name;
	uint8_t vehicle_type;
	bool is_vtol;
};

} // namespace

class RtlRouteVehicleTest : public RtlRouteReturnTest, public ::testing::WithParamInterface<VehicleCase> {};

// WHY: route-following Return is for vehicles that fly. A rover uses the type 0 destination rules.
// WHAT: with RTL_TYPE 7 a VTOL follows the route in each flight mode. A rover selects as with RTL_TYPE 0: here the closer rally
// point, driven to directly.
TEST_P(RtlRouteVehicleTest, OnlyARoverReturnsAsWithType0)
{
	moveTo(200.f, 60.f, kRouteAlt);
	loadRoute(squareMission(), {rallyPoint(100.f, 230.f)}, 2);
	publishVehicle(false, true, GetParam().vehicle_type, GetParam().is_vtol);

	for (const int32_t rtl_type : {0, 7}) {
		SCOPED_TRACE(::testing::Message() << "RTL_TYPE " << rtl_type);
		setParam("RTL_TYPE", rtl_type);
		_rtl.refreshParametersForTest();
		_rtl.evaluateForTest();

		const bool follows_route = (rtl_type == 7) && GetParam().is_vtol;
		EXPECT_EQ(_rtl.rtlTypeForTest(), follows_route ? RTL::RtlType::RTL_MISSION_SAFE_POINT_FOLLOW : RTL::RtlType::RTL_DIRECT);
		EXPECT_EQ(status().rtl_type, follows_route ? rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT
			  : rtl_status_s::RTL_STATUS_TYPE_DIRECT_SAFE_POINT);
		EXPECT_EQ(status().safe_point_index, 0);
	}
}

INSTANTIATE_TEST_SUITE_P(
	RTL,
	RtlRouteVehicleTest,
	::testing::Values(
		VehicleCase{"VtolInHover", vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, true},
		VehicleCase{"VtolInFixedWing", vehicle_status_s::VEHICLE_TYPE_FIXED_WING, true},
		VehicleCase{"Rover", vehicle_status_s::VEHICLE_TYPE_ROVER, false}),
	[](const ::testing::TestParamInfo<VehicleCase> &param_info)
{
	return std::string(param_info.param.test_name);
});
