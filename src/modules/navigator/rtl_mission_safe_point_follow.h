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
 * Return along the uploaded mission route (RTL_TYPE 7, multicopters). It joins the route, follows it to where it
 * branches off to a rally point or to Home, or to the mission landing, and lands there.
 * Built only with the mission route cache.
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#pragma once

#include "mission_route_types.h"
#include "rtl_base.h"

#include <lib/rtl/rtl_time_estimator.h>

class RtlMissionSafePointFollow : public RtlBase
{
public:
	explicit RtlMissionSafePointFollow(Navigator *navigator);

	void on_activation() override;

	/** From the move to the landing point on. */
	bool isLanding() override;

	/** Idle on the ground: Return started there or landed at its goal. */
	bool isIdle() const { return _mission_item.nav_cmd == NAV_CMD_IDLE; }

	rtl_time_estimate_s calc_rtl_time_estimate() override;

	enum class PlanState : uint8_t { kLoading, kFailed, kReady };

	/**
	 * Plan the route on this mission from the vehicle position. Without a route the Return holds.
	 * Only a mission that Mission accepted and that is loaded, see uploadLoaded(), gets one.
	 */
	PlanState planRoute(const mission_s &mission);

	const mission_route::RtlRoutePlan &plan() const { return _plan; }
	hrt_abstime plannedMissionTimestamp() const { return _planned_mission_timestamp; }

	/** Planner diagnostic. kNone if the inputs were still loading or Mission rejected the upload before planning. */
	mission_route::FailureReason planFailure() const { return _plan_failure; }

	/** The route was planned on this mission, these rally points, this fence and this Home position. */
	bool plannedOn(const mission_s &mission) const;

	/** Mission has checked this mission against its fence, and the fence, items and rally points are loaded. */
	bool uploadLoaded(const mission_s &mission) const;

private:
	friend class RtlMissionSafePointFollowTestPeer;

	bool setNextMissionItem() override;
	void setActiveMissionItems() override;
	void onMissionItemReached() override;

	/** The final descent onto the goal, also a precision landing. */
	bool isDescending() const;

	/** Report Return complete. Only touchdown at the uploaded mission landing also finishes the mission. */
	void completeLandedReturn(bool mark_mission_finished);

	bool matchesMissionSource(const mission_s &mission) const;

	/** RTL supplies the mission when it replans, including after an upload. */
	void updateMavlinkMission() override {}

	/** Read the planned mission from the route cache. Once it is replaced, its items no longer load. */
	bool loadMissionItemFromCache(int32_t index, mission_item_s &mission_item) override;

	/** A virtual leg leaves the mission index unchanged. Only a route leg advances to another position item. */
	enum class Leg : uint8_t { kClimb, kJoin, kRoute, kBranchOff, kApproach, kWait, kDescent };

	struct RouteCursor {
		int32_t index;
		Leg leg;
	};

	RouteCursor firstCursor() const;

	/** Decode the work item alone. On reload the old command has already been replaced by the uploaded item. */
	RouteCursor workItemCursor() const;

	/** Resolve the next leg once its mission item has been loaded. */
	Leg nextLeg(const RouteCursor &cursor, const mission_item_s &item) const;
	mission_route::Position legTarget(Leg leg, const mission_item_s &item, float entry_alt) const;

	/** Advance a private copy for lookahead or estimation, without publishing mission progress. */
	bool advanceCursor(RouteCursor &cursor, mission_item_s &item);

	/** The next position item in the direction of the plan, DO_JUMP items ignored. */
	bool findAdjacentRouteIndex(int32_t from_index, int32_t &adjacent_index);

	/** MissionBase controls the landing approach, alignment and descent. Only rally points and Home can add a wait. */
	void handleGoal(Leg leg, WorkItemType &new_work_item_type, mission_item_s next_mission_items[], size_t &num_found_items);

	bool waitsAtGoal() const;

	/** The landing at a rally point or at Home. */
	void setGoalLandItem(mission_item_s &mission_item) const;

	/** Wait at the lower of the arrival altitude and RTL_DESCEND_ALT above the goal. */
	float waitAltitude(float arrival_altitude) const;

	void addRemainingLegsToTimeEstimate();

	mission_route::RtlRoutePlan _plan{};
	hrt_abstime _planned_mission_timestamp{0};
	mission_route::FailureReason _plan_failure{mission_route::FailureReason::kNone};
	matrix::Vector2d _planned_home_lat_lon{}; ///< Home at the plan, in degrees. Example: DO_SET_HOME elsewhere outdates it.

	RtlTimeEstimator _rtl_time_estimator;

	DEFINE_PARAMETERS_CUSTOM_PARENT(
		RtlBase,
		(ParamFloat<px4::params::MIS_MC_SEG_DIST>) _param_mis_mc_seg_dist,
		(ParamFloat<px4::params::RTL_RP_SEG_DIST>) _param_rtl_rp_seg_dist,
		(ParamFloat<px4::params::RTL_DESCEND_ALT>) _param_rtl_descend_alt,
		(ParamFloat<px4::params::RTL_LAND_DELAY>) _param_rtl_land_delay,
		(ParamInt<px4::params::RTL_PLD_MD>) _param_rtl_pld_md
	)
};
