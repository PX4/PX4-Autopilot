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
 * @file mission_route_types.h
 *
 * Public MissionRoutePlanner requests, plans, status, and shared value types.
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#pragma once

#include "navigation.h"
#include "safe_point_land.hpp"

#include <math.h>
#include <stdint.h>

#include <px4_platform_common/defines.h>

namespace mission_route
{

static constexpr float kLandApproachAssociationDistanceM{10.f};

enum class GoalType : uint8_t {
	kNone = 0,
	kSafePoint,
	kMissionLand,
	kHome
};

/** @brief How the vehicle skips the route when it is near the goal or on the final leg to it. */
enum class RouteShortcut : uint8_t {
	kNone, /**< No shortcut: Return follows the route. */
	kDirect, /**< Start the landing sequence at once when already near the goal. */
	kDirectToLegAltitude, /**< Fly straight to the point above the goal at branch_off_position.alt. */
	kClimbThenDirect /**< Climb in place to branch_off_position.alt first, then as kDirectToLegAltitude. */
};

/** @brief Transition needed before the vehicle joins the route. */
enum class VtolTransitionAction : uint8_t {
	kNone = 0,
	kFrontTransition,
	kBackTransition
};

/** @brief How a vehicle that flies away from the route turns around before the branch-in point. */
enum class UTurnType : uint8_t {
	kNone = 0, /**< Fly straight to the branch-in point. */
	kCircle, /**< Fly a circle and leave it towards the branch-in point. */
	kHover /**< VTOL: stop, turn on the spot and speed up again. */
};

enum class FailureReason : uint8_t {
	kNone = 0,
	kInputsNotReady,
	kNoValidGlobalPos,
	kInvalidRequest,
	kNoValidWaypoints,
	kNoValidSafePoints,
	kNoValidPath,
	kInternalError,
	kLoadFailed,
	kPositionItemInvalid,
	kNoValidCandidateFound,
	kGeofenceUnavailable
};

/** @brief global position used by the route planner. */
struct Position {
	double lat{static_cast<double>(NAN)};
	double lon{static_cast<double>(NAN)};
	float alt{NAN};

	bool valid() const;
};

/** @brief Current/selected DO_JUMP identity, valid while the mission index space is unchanged. */
struct ActiveJumpAnchor {
	int32_t jump_item_index{-1}; /**< Index of the DO_JUMP mission item. */

	bool empty() const;
	bool valid() const;
};

/** @brief A planned U-turn. */
struct UTurn {
	UTurnType type{UTurnType::kNone};
	Position position{}; /**< Centre of the circle, or the point straight ahead where a VTOL stops. */
	float radius_m{0.f}; /**< Of the circle. Negative: counter-clockwise, as in a mission item. */
};

/** @brief Inputs for planning a join back into the mission route, shared with RTL route planning. */
struct MissionResumeRequest {
	Position vehicle_position{};
	int32_t mission_index{-1};
	bool current_route_direction_reversed{false}; /**< Route direction being flown before replanning. */
	ActiveJumpAnchor active_jump_anchor{};
	/** May be NAN for absolute-altitude items; required for Home as an RTL goal. */
	float home_altitude_amsl{NAN};
	float projection_search_distance_m{0.f};
	float acceptance_radius_m{0.f};
	bool is_fixed_wing{false};
	bool in_transition_to_fw{false};
	bool is_vtol{false};
	float velocity_north_m_s{NAN}; /**< NAN when horizontal velocity is unavailable. */
	float velocity_east_m_s{NAN}; /**< NAN when horizontal velocity is unavailable. */
	float fw_u_turn_penalty_m{4000.f}; /**< FW-only cost of a u-turn, default estimated from turn time and route deviation. */
	float loiter_radius_m{0.f}; /**< Radius of a new U-turn circle, which is flown clockwise. */
	float fw_roll_limit_rad{0.87f}; /**< FW_R_LIM, 50 degrees by default. */
	UTurn current_circle{}; /**< The circle that a fixed-wing is on already, for example in Hold. */
	bool u_turn_in_hover{false}; /**< A VTOL turns in hover also where a circle fits. */
	float braking_distance_m{0.f}; /**< Of a VTOL, from its speed now to hover. */
	float wind_north_m_s{NAN}; /**< NAN without a wind estimate. */
	float wind_east_m_s{NAN}; /**< NAN without a wind estimate. */
};

/** @brief Inputs for the RTL route-following return: the join inputs plus goal selection. */
struct RtlRouteRequest : MissionResumeRequest {
	float safe_point_projection_search_distance_m{0.f};
	/** The leg to a rally point, for a fixed-wing or VTOL also the leg to Home, is flown at least this high above it. */
	float safe_point_arrival_height_m{0.f};
	float direct_goal_acceptance_radius_m{0.f};
	float altitude_acceptance_radius_m{0.f};
	bool lands_as_fixed_wing{false}; /**< At a LAND item of the mission. A VTOL usually lands vertically (NAV_FORCE_VT). */
	bool require_vtol_approach{false}; /**< Skip rally points without a VTOL landing approach (RTL_APPR_FORCE). */
	/** Home position, a goal only without a usable safe point (altitude: home_altitude_amsl). NAN without Home. */
	double home_lat{static_cast<double>(NAN)};
	double home_lon{static_cast<double>(NAN)};
};

/** @brief Mission join plan produced by the planner. */
struct MissionResumePlan {
	Position join_position{};
	int32_t first_mission_item_index{-1};
	bool direction_reversed{false};
	bool use_current_altitude{false}; /**< Join at current altitude near LAND or a TAKEOFF approached in reverse. */
	ActiveJumpAnchor active_jump_anchor{};
	VtolTransitionAction vtol_transition_action{VtolTransitionAction::kNone}; /**< Transition to command when joining the route. */
	UTurn u_turn{}; /**< Flown first. */

	bool valid() const;

	/** Where a front transition starts: where the vehicle turns in hover, else at the branch-in point. */
	const Position &frontTransitionPosition() const { return u_turn.type == UTurnType::kHover ? u_turn.position : join_position; }
};

/** @brief RTL route-following plan produced by the planner: the route join plus the selected goal. */
struct RtlRoutePlan : MissionResumePlan {
	GoalType goal_type{GoalType::kNone};
	Position goal_position{};
	int32_t safe_point_index{-1}; /**< Set only when goal_type is kSafePoint. */
	/** Where the vehicle leaves the route for a safe point or Home. For Home: the first position item of the route. */
	Position branch_off_position{};
	/** Mission item replaced by branch_off_position: segment end nominally, segment start in reverse. */
	int32_t branch_off_mission_item_index{-1};
	RouteShortcut shortcut{RouteShortcut::kNone};

	bool skipsRoute() const { return shortcut != RouteShortcut::kNone; }

	bool usesFinalLegShortcut() const
	{
		return shortcut == RouteShortcut::kDirectToLegAltitude || shortcut == RouteShortcut::kClimbThenDirect;
	}

	/** The goal is beside the route: the vehicle leaves the route at branch_off_position and flies level to it. */
	bool branchesOff() const { return goal_type == GoalType::kSafePoint || goal_type == GoalType::kHome; }

	/** End of the final leg above the rally point or Home, before any wait or landing descent. */
	Position finalApproachPosition() const { return {goal_position.lat, goal_position.lon, branch_off_position.alt}; }

	bool valid() const;
};

bool isLandingCmd(uint16_t nav_cmd);
bool isTakeoffCmd(uint16_t nav_cmd);

/** True when the vehicle must climb in place before flying towards the branch-in or final-leg target. */
inline bool requiresInitialClimb(float height_above_vehicle_m, float altitude_acceptance_radius_m)
{
	return height_above_vehicle_m > altitude_acceptance_radius_m;
}

/** @brief Transition a VTOL needs to reach target_vtol_state; kNone when it matches or is unknown. */
VtolTransitionAction vtolTransitionActionForState(uint8_t target_vtol_state, bool fw_like);

/**
 * Decode a VTOL mode command. With before_transition, infer the mode before an explicit transition.
 * Returns true for DO_VTOL_TRANSITION, and for VTOL_TAKEOFF without before_transition. An invalid target keeps state.
 */
bool updateVtolStateFromMissionItem(const mission_item_s &mission_item, uint8_t &state, bool before_transition = false);

float getAbsoluteAltitudeForMissionItem(const mission_item_s &mission_item, float home_altitude_amsl);

/** @brief Extract the attached valid position from a mission item, if it carries one. */
bool extractMissionPosition(const mission_item_s &mission_item, float home_altitude_amsl, Position &position);

/** @brief Extract the valid position from a rally-point safe-point item. */
bool extractSafePointPosition(const mission_item_s &safe_point_item, float home_altitude_amsl, Position &position);

/** @brief Convert one LOITER_TO_ALT safe-point item into a concrete landing-approach point. */
loiter_point_s makeVtolLandApproachPoint(const mission_item_s &mission_item, float home_altitude_amsl);

} // namespace mission_route
