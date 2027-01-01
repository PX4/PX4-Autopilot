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
 * @file rtl_mission_safe_point_follow.h
 *
 * Return along the mission route (RTL_TYPE 7): join the route, follow it to the mission landing or leave it for a rally point
 * or Home, and land there. A VTOL flies each leg in its planned flight mode and lands vertically. Built only with the mission
 * route cache.
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#pragma once

#include "mission_route_types.h"
#include "rtl_base.h"
#include "safe_point_land.hpp"

#include <lib/rtl/rtl_time_estimator.h>
#include <uORB/topics/wind.h>

class RtlMissionSafePointFollow : public RtlBase
{
public:
	explicit RtlMissionSafePointFollow(Navigator *navigator, uint8_t nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_RTL);

	void on_activation() override;
	void on_inactivation() override;
	void on_active() override;

	/** The move to the landing point, the wait and the descent. Navigator turns on the distance sensor then. */
	bool isLanding() override;

	/** Idle on the ground: Return started there or landed at its goal. */
	bool isIdle() const { return _mission_item.nav_cmd == NAV_CMD_IDLE; }

	/** A fixed-wing on its final descent. It cannot stop near the ground, so it lands even if the route is outdated. */
	bool isCommittedToLand() const { return isFixedWing() && isDescending(); }

	rtl_time_estimate_s calc_rtl_time_estimate() override;

	/**
	 * Plan the route on this mission from the vehicle position, if Mission accepted it and it is loaded.
	 * Without a route, Return holds.
	 */
	void planRoute(const mission_s &mission);

	/** Replan a changed route or retry a missing one. Returns true when the owner should report the result. */
	bool updateRoute(const mission_s &mission);

	static bool supportsVehicle(const vehicle_status_s &status)
	{
		// A VTOL reports one of these types, depending on its flight phase.
		return status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
		       || status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
	}

	const mission_route::RtlRoutePlan &plan() const { return _plan; }

	/** Why the last planRoute() found no route, kNone if it found one. */
	mission_route::FailureReason planFailure() const { return _plan_failure; }

	/** The last plan, found or not, used this mission, these rally points, this fence and this Home position. */
	bool isPlanUpToDate(const mission_s &mission) const;

private:
	friend class RtlMissionSafePointFollowTestPeer;
	friend class RTLTestPeer;

	hrt_abstime _route_retry_start{0};
	bool _route_hold_reported{false};
	bool _planned_in_front_transition{false};

	/** Fly the plan, or hold for one, after any required change to hover. */
	void startRoute();

	/** A missed request must not leave Return waiting for hover indefinitely without warning. */
	void checkBackTransition();

	/** Commander still reports rotary wing during a front transition. Plan the next legs in forward flight. */
	bool inForwardFlight() const;

	/** Also sets up a planned VTOL transition at the waypoint just reached. handleJoinRoute() then sets its steps. */
	bool setNextMissionItem() override;
	void setActiveMissionItems() override;
	void onMissionItemReached() override;
	bool shouldRewindMissionOnLandingAbort() override;

	/** Only the final descent onto the goal, also a precision landing. */
	bool isDescending() const;

	static bool isLandingStep(WorkItemType step);

	/**
	 * Report Return complete on the ground: after touchdown at any goal, or when Return starts landed.
	 * Only touchdown at the landing of the flown mission also marks it finished.
	 */
	void completeReturnOnGround(bool mark_mission_finished);

	/** A fixed-wing on the approach waypoints or the final descent of the mission landing. */
	bool isOnFixedWingMissionLanding();

	bool matchesMissionSource(const mission_s &mission) const;

	/** Choose the landing approach of the planned rally point for a VTOL, none if the geofence blocks it. */
	loiter_point_s selectLandingApproach(const mission_route::RtlRouteRequest &request) const;

	/** False once an upload replaced the flown mission, even if it is the same one again. */
	bool fliesUploadedMission();

	/** RTL supplies the mission when it replans, including after an upload. */
	void updateMavlinkMission() override {}

	/** Read an item of the planned mission from the route cache; fails once an upload replaced that mission. */
	bool loadMissionItemFromCache(int32_t index, mission_item_s &mission_item) override;

	/**
	 * The route item where the goal steps start: the branch-off item, the landing item, or any item when a
	 * shortcut skips the route.
	 */
	bool isGoal(int32_t index, const mission_item_s &mission_item) const;

	/** The next position item in the direction of the plan, DO_JUMP items ignored. */
	bool findAdjacentRouteIndex(int32_t from_index, int32_t &adjacent_index);

	/** Transition to the flight mode of the next leg in the direction of Return. */
	mission_route::VtolTransitionAction transitionAfterWaypoint(int32_t index, bool in_forward_flight) const;

	/**
	 * Set the lookahead to what Return flies next: the route waypoint, the branch-off point, or for the mission landing
	 * the point above it (in hover) or the landing itself (in forward flight).
	 */
	void prepareRouteLookahead(int32_t index, mission_item_s &item) const;

	/** A climb in place before flying to the branch-in waypoint or directly to a rally point or Home. */
	void handleInitialClimb(WorkItemType &new_work_item_type, mission_item_s next_mission_items[], size_t &num_found_items);

	/**
	 * The steps at the goal: the branch-off point, the move above the goal (in forward flight: to the circle),
	 * RTL_LAND_DELAY and the landing. A VTOL on the circle changes to hover above the goal.
	 */
	void handleGoal(WorkItemType &new_work_item_type, mission_item_s next_mission_items[], size_t &num_found_items);

	/** The landing at a rally point or at Home. */
	void setGoalLandItem(mission_item_s &mission_item) const;

	/**
	 * Wait RTL_DESCEND_ALT above the goal, or in forward flight at the landing approach of a VTOL. In hover, a vehicle that
	 * arrives lower waits there instead of climbing.
	 */
	PositionYawSetpoint waitPosition(bool forward_flight, float vehicle_altitude) const;

	void addRemainingLegsToTimeEstimate();

	mission_route::RtlRoutePlan _plan{};
	mission_route::FailureReason _plan_failure{mission_route::FailureReason::kInputsNotReady};
	matrix::Vector2d _planned_home_lat_lon{}; ///< Home position the route was planned with [deg]
	loiter_point_s _landing_approach{}; ///< Of the planned rally point, for a VTOL. Not valid without one.
	bool _waited_at_goal{false}; ///< The wait is over. A VTOL that waited on the circle does not wait again in hover.
	uint8_t _transition_retries{0};

	RtlTimeEstimator _rtl_time_estimator;
	uORB::SubscriptionData<wind_s> _wind_sub{ORB_ID(wind)};

	DEFINE_PARAMETERS_CUSTOM_PARENT(
		RtlBase,
		(ParamFloat<px4::params::MIS_MC_SEG_DIST>) _param_mis_mc_seg_dist,
		(ParamFloat<px4::params::MIS_FW_SEG_DIST>) _param_mis_fw_seg_dist,
		(ParamFloat<px4::params::MIS_FW_UTURN_PEN>) _param_mis_fw_uturn_pen,
		(ParamInt<px4::params::MIS_UTURN_TYPE>)    _param_mis_uturn_type,
		(ParamFloat<px4::params::RTL_RP_SEG_DIST>) _param_rtl_rp_seg_dist,
		(ParamFloat<px4::params::RTL_DESCEND_ALT>) _param_rtl_descend_alt,
		(ParamFloat<px4::params::RTL_LAND_DELAY>) _param_rtl_land_delay,
		(ParamFloat<px4::params::RTL_LOITER_RAD>) _param_rtl_loiter_rad,
		(ParamInt<px4::params::RTL_PLD_MD>) _param_rtl_pld_md,
		(ParamInt<px4::params::RTL_APPR_FORCE>) _param_rtl_appr_force
	)
};
