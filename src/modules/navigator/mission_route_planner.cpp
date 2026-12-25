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
 * @file mission_route_planner.cpp
 *
 * Route planning policy: projects the vehicle onto the mission route, scores candidate
 * paths and goals, and returns plain plans. Reads data through a Provider, publishes nothing.
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#include "mission_route_planner.h"

#include "mission_item_utils.h"
#include "mission_route_land_approaches.h"
#include "mission_route_path_checker.h"
#include "mission_route_projection.h"
#include "mission_route_provider.h"

#include <float.h>
#include <new>

#include <lib/geo/geo.h>
#include <mathlib/mathlib.h>
#include <matrix/math.hpp>

#include <px4_platform_common/log.h>

using namespace mission_route;

namespace
{

// Dictates how the direction is chosen (nominal or reverse)
enum class PathDirectionMode : uint8_t {
	kAuto = 0, // used when the goal is a safe point that can be in front or behind
	kForceNominal, // used when the goal is land
	kForceReverse, // used when the goal is Home, reached through the route start
	kResume // Mission resume: nominal, and keeps a loop with repeats left
};

// Where the goal projects onto the route (for safe points: the branch-off segment), relative
// to the vehicle's active loop jump. A goal outside the loop requires exiting the loop first.
enum class GoalProjectionLocation : uint8_t {
	kOutsideActiveLoopJump = 0,
	kOnActiveLoopJump
};

// Scratch shared by vehicle projection and safe-point selection, too big for the task stack.
// Placement new keeps it in .bss; a plain static would land in .data and cost flash.
ProjectionReferenceBatch &plannerScratchBatch()
{
	alignas(ProjectionReferenceBatch) static uint8_t storage[sizeof(ProjectionReferenceBatch)];
	static ProjectionReferenceBatch *batch = new (storage) ProjectionReferenceBatch{};

	return *batch;
}

bool validDistance(float distance_m)
{
	return PX4_ISFINITE(distance_m) && distance_m >= 0.f;
}

// home_altitude_amsl is not checked: NAN is valid for absolute-altitude missions.
bool validJoinRequest(const MissionResumeRequest &request)
{
	return validDistance(request.projection_search_distance_m) && validDistance(request.acceptance_radius_m)
	       && validDistance(request.fw_u_turn_penalty_m) && validDistance(request.loiter_radius_m)
	       && validDistance(request.braking_distance_m);
}

bool validRtlRequest(const RtlRouteRequest &request)
{
	return validJoinRequest(request) && validDistance(request.safe_point_projection_search_distance_m)
	       && validDistance(request.safe_point_arrival_height_m)
	       && validDistance(request.direct_goal_acceptance_radius_m) && validDistance(request.altitude_acceptance_radius_m);
}

bool mustFlyReverse(float goal_dist_along_route_m, float proj_dist_along_route_m,
		    PathDirectionMode direction_mode)
{
	switch (direction_mode) {
	case PathDirectionMode::kForceNominal:
	case PathDirectionMode::kResume:
		return false;

	case PathDirectionMode::kForceReverse:
		return true;

	case PathDirectionMode::kAuto:
	default:
		return goal_dist_along_route_m < proj_dist_along_route_m;
	}
}

/**
 * Course the vehicle is about to fly, compared against its velocity to detect a needed u-turn:
 *    - Far from the route (or on a degenerate segment): follow the vector to the branch-in projection,
 *      since the vehicle joins the route first
 *    - Close to route, also within the loiter radius beside it: follow the current route leg
 */
matrix::Vector2f computeDesiredCourseVector(const MissionResumeRequest &request,
		const ProjectionContext &projection_context, bool will_fly_reverse)
{
	static constexpr float kSmallLengthM = 5.f;
	const float far_from_route_m = math::max(request.acceptance_radius_m, request.loiter_radius_m, kSmallLengthM);
	matrix::Vector2f desired_course_vec{};

	if (projection_context.route_projection.dist.segment_length_m < kSmallLengthM
	    || projection_context.route_projection.dist.xtrack_m > far_from_route_m) {
		get_vector_to_next_waypoint(request.vehicle_position.lat, request.vehicle_position.lon,
					    projection_context.route_projection.projection.lat,
					    projection_context.route_projection.projection.lon,
					    &desired_course_vec(0), &desired_course_vec(1));

	} else {
		const Position &segment_start = will_fly_reverse ? projection_context.route_segment_positions.end
						: projection_context.route_segment_positions.start;
		const Position &segment_end = will_fly_reverse ? projection_context.route_segment_positions.start
					      : projection_context.route_segment_positions.end;

		get_vector_to_next_waypoint(segment_start.lat, segment_start.lon,
					    segment_end.lat, segment_end.lon,
					    &desired_course_vec(0), &desired_course_vec(1));
	}

	return desired_course_vec;
}

bool uTurnRequired(const MissionResumeRequest &request, const ProjectionContext &projection_context,
		   bool will_fly_reverse)
{
	// When in MC or in back transition, no need for u-turn
	if (!(request.is_fixed_wing || request.in_transition_to_fw)) {
		return false;
	}

	// When projected onto a MC segment we will reach it in MC, no u-turn needed
	if (projection_context.projected_segment_vtol_state == vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC) {
		return false;
	}

	// Without valid vel, cannot compare current course to desired course
	if (!request.velocity_ne_m_s.isAllFinite()) {
		return false;
	}

	const matrix::Vector2f desired_course = computeDesiredCourseVector(request, projection_context, will_fly_reverse);

	if (!desired_course.isAllFinite()) {
		return false;
	}

	// If static, u-turn is done in place
	if (request.velocity_ne_m_s.norm_squared() <= FLT_EPSILON || desired_course.norm_squared() <= FLT_EPSILON) {
		return false;
	}

	// Velocity opposing the desired course requires a u-turn.
	return request.velocity_ne_m_s.dot(desired_course) < 0.f;
}

FirstRouteItem firstRouteItem(const SegmentEndpoint &endpoint, const Position &position)
{
	FirstRouteItem item{};
	item.index = endpoint.idx;
	item.nav_cmd = endpoint.nav_cmd;
	item.position = position;
	return item;
}

RoutePath solveShortestRoutePath(float goal_dist_along_route_m, const MissionResumeRequest &request,
				 const ProjectionContext &projection_context, PathDirectionMode direction_mode)
{
	RoutePath path{};

	const bool will_fly_reverse = mustFlyReverse(goal_dist_along_route_m,
				      projection_context.route_projection.dist.along_route_m,
				      direction_mode);
	const float abs_distance_projection_to_goal =
		fabsf(goal_dist_along_route_m - projection_context.route_projection.dist.along_route_m);

	path.direction_reversed = will_fly_reverse;
	path.leg_reversed = will_fly_reverse;
	path.total_cost_m = abs_distance_projection_to_goal
			    + (will_fly_reverse ? projection_context.u_turn_cost_reverse_m : projection_context.u_turn_cost_nominal_m);

	// Choose which segment endpoint becomes the first target for route following.
	bool choose_segment_start = false;
	const bool direction_change = (request.current_route_direction_reversed != will_fly_reverse);

	if (!direction_change
	    && isIndexInProjectionSegment(projection_context.route_projection.segment, request.mission_index,
					  request.current_route_direction_reversed)) {

		// Flying in reverse, the item ahead is the start: segment [6, 8] flown backwards targets 6.
		// Flying forward, it is the end. With a current command inside the segment, e.g. release 7 on [6, 8], it is 6
		// only from a branch-in point within the acceptance radius of 6, so 7 runs there; farther along, 7 is skipped.
		choose_segment_start = request.current_route_direction_reversed
				       || (request.mission_index < projection_context.route_projection.segment.end.idx
					   && projection_context.route_projection.dist.along_segment_m < request.acceptance_radius_m);

	} else {
		// Direction change or off-segment: choose start when reversing, end when nominal.
		choose_segment_start = will_fly_reverse;
	}

	const RouteProjectionCandidate &route_projection = projection_context.route_projection;
	path.first_item = choose_segment_start
			  ? firstRouteItem(route_projection.segment.start, projection_context.route_segment_positions.start)
			  : firstRouteItem(route_projection.segment.end, projection_context.route_segment_positions.end);

	return path;
}

RoutePath solveShortestRoutePathFromActiveLoop(float goal_dist_along_route_m, const MissionResumeRequest &request,
		const ProjectionContext &projection_context, PathDirectionMode direction_mode)
{
	// The u-turn check uses the direction flown on the loop jump itself, not the direction
	// after leaving it.

	// Path A: complete the remaining loop distance, then continue to the goal.
	const float dist_jump_remaining = fabsf(projection_context.route_projection.dist.segment_length_m
						- projection_context.route_projection.dist.along_segment_m);
	const float path_a_cost = dist_jump_remaining
				  + fabsf(goal_dist_along_route_m - projection_context.loop_bounds.end_dist_along_route_m)
				  + projection_context.u_turn_cost_nominal_m;

	// Path B: backtrack the already-travelled loop distance, then continue to the goal.
	const float dist_jump_travelled = projection_context.route_projection.dist.along_segment_m;
	const float path_b_cost = dist_jump_travelled
				  + fabsf(goal_dist_along_route_m - projection_context.loop_bounds.start_dist_along_route_m)
				  + projection_context.u_turn_cost_reverse_m;

	const RouteProjectionCandidate &loop_edge = projection_context.route_projection;
	const bool resume = direction_mode == PathDirectionMode::kResume;

	// With repeats left, backtracking to the jump source would only jump back. The pass in progress
	// is not counted, so a pause on the last pass may skip it. Return ignores repeats.
	const bool path_a_is_better = (resume && loop_edge.segment.has_remaining_repeats) || path_a_cost < path_b_cost;

	// Near the waypoint before the jump, a VTOL goes back there until it has taken the jump. Example: paused while a winch runs
	// there, before or behind the DO_JUMP item. After the jump it flies on, so that the winch does not run twice.
	const bool jump_taken = request.active_jump_anchor.jump_item_index == loop_edge.segment.jump_item_index;
	const bool vtol_flies_on = jump_taken || dist_jump_travelled >= request.acceptance_radius_m;

	const bool use_path_a = (resume && request.is_vtol) ? vtol_flies_on : path_a_is_better;
	RoutePath path{};

	if (use_path_a) {
		path.first_item = firstRouteItem(loop_edge.segment.end, projection_context.route_segment_positions.end);
		path.direction_reversed = mustFlyReverse(goal_dist_along_route_m,
					  projection_context.loop_bounds.end_dist_along_route_m, direction_mode);
		path.total_cost_m = path_a_cost;

	} else {
		path.first_item = firstRouteItem(loop_edge.segment.start, projection_context.route_segment_positions.start);
		path.direction_reversed = mustFlyReverse(goal_dist_along_route_m,
					  projection_context.loop_bounds.start_dist_along_route_m, direction_mode);
		path.leg_reversed = true;
		path.total_cost_m = path_b_cost;
	}

	return path;
}

RoutePath findShortestPathAlongRoute(float goal_dist_along_route_m, const MissionResumeRequest &request,
				     const ProjectionContext &projection_context, PathDirectionMode direction_mode,
				     GoalProjectionLocation goal_projection_location)
{
	const bool on_jump_segment_and_goal_elsewhere = projection_context.route_projection.segment.isLoop()
			&& goal_projection_location != GoalProjectionLocation::kOnActiveLoopJump;

	return on_jump_segment_and_goal_elsewhere
	       ? solveShortestRoutePathFromActiveLoop(goal_dist_along_route_m, request, projection_context, direction_mode)
	       : solveShortestRoutePath(goal_dist_along_route_m, request, projection_context, direction_mode);
}

void loadSafePointBatch(const Provider &provider,
			const RtlRouteRequest &request,
			int &safe_point_cursor,
			ProjectionReferenceBatch &batch)
{
	batch.source = ProjectionSource::kSafePoint;
	batch.count = 0;
	batch.safe_point_arrival_height_m = request.safe_point_arrival_height_m;

	const int safe_point_item_count = provider.safePointCount();

	// The cursor persists across calls to resume from the previous batch.
	for (; safe_point_cursor < safe_point_item_count && batch.count < kMaxSafePointBatch; ++safe_point_cursor) {
		const int safe_point_index = safe_point_cursor;
		mission_item_s safe_point_item{};

		if (!provider.loadSafePointItem(safe_point_index, safe_point_item)) {
			PX4_WARN("Safe point %d read failed", safe_point_index);
			continue;
		}

		Position safe_point_position{};

		if (!extractSafePointPosition(safe_point_item, request.home_altitude_amsl, safe_point_position)) {
			PX4_DEBUG("Route safe point %d skipped, invalid position or frame", safe_point_index);
			continue;
		}

		if (request.require_vtol_approach
		    && !hasVtolLandApproachesAtSafePointIndex(provider, safe_point_index, request.home_altitude_amsl)) {
			continue;
		}

		batch.items[batch.count].position = safe_point_position;
		batch.items[batch.count].safe_point_index = safe_point_index;
		batch.count++;
	}
}

RoutePath scoreBranchOffCandidate(const RtlRouteRequest &request, const ProjectionContext &projection_context,
				  const RouteProjectionCandidate &branch_off)
{
	const Segment &vehicle_segment = projection_context.route_projection.segment;
	// The safe point scan keeps the nominal twin in place of a jump edge, so it also stands for the vehicle's own.
	const bool same_active_loop = vehicle_segment.isLoop()
				      && (branch_off.segment.jump_item_index == vehicle_segment.jump_item_index
					  || branch_off.segment.isTwin(vehicle_segment));

	// A loop edge is only reachable from the vehicle's own active loop.
	if (branch_off.segment.isLoop() && !same_active_loop) {
		return {};
	}

	const GoalProjectionLocation goal_projection_location = same_active_loop ? GoalProjectionLocation::kOnActiveLoopJump
			: GoalProjectionLocation::kOutsideActiveLoopJump;

	RoutePath path = findShortestPathAlongRoute(branch_off.dist.along_route_m, request, projection_context,
			 PathDirectionMode::kAuto, goal_projection_location);

	if (!path.valid()) {
		return {};
	}

	path.total_cost_m += branch_off.dist.xtrack_m;
	return path;
}

// Fold one projected batch into the plan, which keeps the cheapest safe point; the first one wins a tie.
void selectLowestCostSafePoint(const RtlRouteRequest &request, const ProjectionContext &projection_context,
			       const ProjectionReferenceBatch &batch, RtlRoutePlan &plan, RoutePath &goal_path)
{
	for (uint8_t batch_index = 0; batch_index < batch.count; ++batch_index) {
		const ProjectionReference &reference = batch.items[batch_index];
		const ProjectionCandidateBuffer &candidate_buffer = reference.candidate_buffer;

		for (uint8_t candidate_index = 0; candidate_index < candidate_buffer.count; ++candidate_index) {
			const RouteProjectionCandidate &branch_off = candidate_buffer.candidates[candidate_index];
			const RoutePath path = scoreBranchOffCandidate(request, projection_context, branch_off);

			if (path.valid() && path.total_cost_m < goal_path.total_cost_m) {
				goal_path = path;
				plan.goal_type = GoalType::kSafePoint;
				plan.goal_position = reference.position;
				plan.safe_point_index = reference.safe_point_index;
				plan.branch_off_position = branch_off.projection;
				// The leg to the rally point is flown level, at least the arrival height above it. Example: a rally
				// point on a hill above the route.
				plan.branch_off_position.alt = math::max(branch_off.projection.alt,
							       reference.position.alt + request.safe_point_arrival_height_m);
				// The branch-off point replaces the item flown toward on its segment.
				plan.branch_off_mission_item_index = path.direction_reversed ? branch_off.segment.start.idx
								     : branch_off.segment.end.idx;
			}
		}
	}
}

// plan must start empty and is only meaningful when kNone is returned.
FailureReason selectSafePoint(const Provider &provider,
			      const MissionRouteProjection &projection,
			      const RtlRouteRequest &request,
			      const ProjectionContext &projection_context,
			      ProjectionReferenceBatch &batch,
			      RtlRoutePlan &plan,
			      RoutePath &goal_path)
{
	const int safe_point_count = provider.safePointCount();

	if (safe_point_count <= 0) {
		return FailureReason::kNoValidSafePoints;
	}

	ProjectionScanRequest scan_request{};
	scan_request.home_altitude_amsl = request.home_altitude_amsl;
	scan_request.xtrack_margin_m = request.safe_point_projection_search_distance_m;
	// Every jump edge is projected, flown or not, so the candidates match the pre-flight projections.
	// Scoring rejects a jump edge the vehicle is not on.

	FailureReason scan_failure_reason = FailureReason::kNoValidCandidateFound;
	int safe_point_cursor = 0;

	// The branch-in point is already chosen: project safe points in batches and score the paths from it.
	while (safe_point_cursor < safe_point_count) {
		// Always advances the cursor, so every pass makes progress.
		loadSafePointBatch(provider, request, safe_point_cursor, batch);

		if (batch.count == 0) {
			continue;
		}

		RouteDistanceSummary distance_summary{};
		const FailureReason scan_status = projection.findProjectionCandidates(scan_request, batch, distance_summary);

		if (scan_status == FailureReason::kGeofenceUnavailable) {
			return scan_status;
		}

		if (scan_status != FailureReason::kNone) {
			scan_failure_reason = scan_status;
			continue;
		}

		selectLowestCostSafePoint(request, projection_context, batch, plan, goal_path);
	}

	return plan.goal_type != GoalType::kNone ? FailureReason::kNone : scan_failure_reason;
}

// Fill the empty plan with Home or the mission landing, whichever is the shorter flight.
// Returns kGeofenceUnavailable when the leg to Home cannot be checked.
FailureReason selectHomeOrMissionLanding(const Provider &provider,
		const PathChecker *path_checker,
		const RtlRouteRequest &request,
		const ProjectionContext &projection_context,
		RtlRoutePlan &plan,
		RoutePath &goal_path)
{
	const float home_altitude_amsl = request.home_altitude_amsl;
	const Position home{request.home_lat, request.home_lon, home_altitude_amsl};
	Position route_start{};
	const mission_item_s *start_item = home.valid() ? provider.missionItem(projection_context.route_start_index) : nullptr;

	// As RTL_TYPE 2 and 4: back along the route to its first position item, then level to Home. That item must be
	// above Home, as the leg to Home is flown at its altitude.
	if (start_item != nullptr && extractMissionPosition(*start_item, home_altitude_amsl, route_start)
	    && (route_start.alt > home.alt)) {
		if (request.is_fixed_wing || request.is_vtol) {
			// It circles above Home, so it arrives as high as above a rally point. Example: not at the 25 m of a TAKEOFF item.
			// A VTOL that hovers now can arrive in forward flight.
			route_start.alt = math::max(route_start.alt, home.alt + request.safe_point_arrival_height_m);
		}

		bool leg_clear = true;

		if (path_checker && !path_checker->checkGoalLeg(route_start, home, leg_clear)) {
			return FailureReason::kGeofenceUnavailable;
		}

		if (leg_clear) {
			plan.goal_type = GoalType::kHome;
			plan.goal_position = home;
			plan.branch_off_position = route_start;
			plan.branch_off_mission_item_index = projection_context.route_start_index;
			goal_path = findShortestPathAlongRoute(0.f, request, projection_context, PathDirectionMode::kForceReverse,
							       GoalProjectionLocation::kOutsideActiveLoopJump);
			goal_path.total_cost_m += get_distance_to_next_waypoint(route_start.lat, route_start.lon, home.lat, home.lon);
		}
	}

	const mission_item_s *land_item = provider.missionItem(projection_context.route_end_index);
	Position land_position{};

	// The route ends at the first landing item, if the mission has one.
	if (land_item != nullptr
	    && isLandingCmd(land_item->nav_cmd)
	    && extractMissionPosition(*land_item, home_altitude_amsl, land_position)) {
		const RoutePath path_to_land = findShortestPathAlongRoute(projection_context.route_length, request,
					       projection_context, PathDirectionMode::kForceNominal,
					       GoalProjectionLocation::kOutsideActiveLoopJump);

		// The landing wins a tie.
		if (plan.goal_type == GoalType::kNone || path_to_land.total_cost_m <= goal_path.total_cost_m) {
			plan.goal_type = GoalType::kMissionLand;
			plan.goal_position = land_position;
			plan.branch_off_position = {};
			plan.branch_off_mission_item_index = -1;
			goal_path = path_to_land;
		}
	}

	return FailureReason::kNone;
}

// Lowest-cost safe point, else Home or the mission landing.
FailureReason selectBestGoal(const Provider &provider,
			     const MissionRouteProjection &projection,
			     const PathChecker *path_checker,
			     const RtlRouteRequest &request,
			     const ProjectionContext &projection_context,
			     ProjectionReferenceBatch &batch,
			     RtlRoutePlan &plan,
			     RoutePath &goal_path)
{
	const FailureReason safe_point_status = selectSafePoint(provider, projection, request, projection_context, batch,
						plan, goal_path);

	if (safe_point_status == FailureReason::kNone || safe_point_status == FailureReason::kGeofenceUnavailable) {
		return safe_point_status;
	}

	const FailureReason fallback_status = selectHomeOrMissionLanding(provider, path_checker, request, projection_context,
					      plan, goal_path);

	if (fallback_status != FailureReason::kNone) {
		return fallback_status;
	}

	return plan.goal_type != GoalType::kNone ? FailureReason::kNone : safe_point_status;
}

// A landing item, and a TAKEOFF item flown in reverse, end the route: keep the vehicle altitude when it is already
// inside the item's acceptance radius. Example: Return during the takeoff climb, above the TAKEOFF item.
bool canUseCurrentAltitudeForJoinTarget(const RoutePath &path, const Position &vehicle_position,
					float acceptance_radius_m)
{
	if (!isLandingCmd(path.first_item.nav_cmd)
	    && !(path.direction_reversed && isTakeoffCmd(path.first_item.nav_cmd))) {
		return false;
	}

	const float dist_to_first_item = get_distance_to_next_waypoint(path.first_item.position.lat,
					 path.first_item.position.lon, vehicle_position.lat, vehicle_position.lon);
	return PX4_ISFINITE(dist_to_first_item) && dist_to_first_item < acceptance_radius_m;
}

// Check a segment that candidate pruning did not cover: kNoValidPath when it fails.
FailureReason checkDirectPath(const PathChecker &path_checker, const Position &start, const Position &end)
{
	bool clear = false;

	if (!path_checker.checkPath(start, end, clear)) {
		return FailureReason::kGeofenceUnavailable;
	}

	return clear ? FailureReason::kNone : FailureReason::kNoValidPath;
}

RouteShortcut shortcutToSelectedGoal(const RtlRouteRequest &request, const RtlRoutePlan &plan)
{
	const Position &vehicle_position = request.vehicle_position;

	if (!plan.branchesOff()) {
		return plan.use_current_altitude ? RouteShortcut::kDirect : RouteShortcut::kNone;
	}

	// Already over a rally point or Home, start the landing sequence at once.
	const float dist_to_goal_m = get_distance_to_next_waypoint(vehicle_position.lat, vehicle_position.lon,
				     plan.goal_position.lat, plan.goal_position.lon);

	if (PX4_ISFINITE(dist_to_goal_m) && dist_to_goal_m < request.direct_goal_acceptance_radius_m) {
		return RouteShortcut::kDirect;
	}

	// Within the acceptance radius of the branch-off leg, fly straight to the point above the goal.
	const Position &branch_off_projection = plan.branch_off_position;
	const Position approach = plan.finalApproachPosition();

	// Compare the vehicle and branch-off leg in the same local north/east frame.
	matrix::Vector2f branch_vector{};   // branch-off projection -> goal (safe point or Home)
	matrix::Vector2f position_vector{}; // branch-off projection -> vehicle position
	get_vector_to_next_waypoint(branch_off_projection.lat, branch_off_projection.lon,
				    approach.lat, approach.lon,
				    &branch_vector(0), &branch_vector(1));
	get_vector_to_next_waypoint(branch_off_projection.lat, branch_off_projection.lon,
				    vehicle_position.lat, vehicle_position.lon,
				    &position_vector(0), &position_vector(1));

	// Along-track fraction, clamped so the projection stays on the branch-off leg.
	const float branch_length_sq = branch_vector.norm_squared();
	const float t = (branch_length_sq > FLT_EPSILON)
			? math::constrain(position_vector.dot(branch_vector) / branch_length_sq, 0.f, 1.f)
			: 0.f;
	const float xtrack_m = static_cast<matrix::Vector2f>(position_vector - branch_vector * t).norm();

	const float climb_m = approach.alt - vehicle_position.alt;

	if (!PX4_ISFINITE(xtrack_m) || xtrack_m >= request.acceptance_radius_m || !PX4_ISFINITE(climb_m)) {
		return RouteShortcut::kNone;
	}

	// Both approaches target the checked leg altitude. planRtlRoute() checks the path from the vehicle to the goal.
	return requiresInitialClimb(climb_m, request.altitude_acceptance_radius_m)
	       ? RouteShortcut::kClimbThenDirect : RouteShortcut::kDirectToLegAltitude;
}

void fillRouteJoinPlan(MissionResumePlan &plan, const MissionResumeRequest &request,
		       const ProjectionContext &projection_context, const RoutePath &path)
{
	plan.join_position = projection_context.route_projection.projection;
	plan.first_mission_item_index = path.first_item.index;
	plan.direction_reversed = path.direction_reversed;
	plan.use_current_altitude = canUseCurrentAltitudeForJoinTarget(path, request.vehicle_position,
				    request.acceptance_radius_m);
	// Nominal segments carry -1: the plan names a jump only when the branch-in is on its edge.
	plan.active_jump_anchor = {projection_context.route_projection.segment.jump_item_index};
	plan.vtol_transition_action = request.is_vtol
				      ? vtolTransitionActionForState(projection_context.projected_segment_vtol_state,
						      request.is_fixed_wing || request.in_transition_to_fw)
				      : VtolTransitionAction::kNone;

	if (plan.use_current_altitude) {
		plan.join_position.alt = request.vehicle_position.alt;
	}
}

// A point straight ahead on the ground course, at the altitude of the vehicle.
Position positionAhead(const MissionResumeRequest &request, float distance_m)
{
	const float course = atan2f(request.velocity_ne_m_s(1), request.velocity_ne_m_s(0));
	Position ahead = request.vehicle_position;
	waypoint_from_heading_and_distance(ahead.lat, ahead.lon, course, distance_m, &ahead.lat, &ahead.lon);
	return ahead;
}

// The vehicle joins the route where the leg leaves the circle, or at the branch-in point if that comes later. Example: a failsafe
// Return starts after 5 s of Hold, and the branch-in point is still inside the Hold circle.
Position branchInAfterCircle(const UTurn &circle, const Position &branch_in, const Position &leg_end)
{
	matrix::Vector2f leg{};
	matrix::Vector2f from_center{};
	get_vector_to_next_waypoint(branch_in.lat, branch_in.lon, leg_end.lat, leg_end.lon, &leg(0), &leg(1));
	get_vector_to_next_waypoint(circle.position.lat, circle.position.lon, branch_in.lat, branch_in.lon,
				    &from_center(0), &from_center(1));

	const matrix::Vector2f direction = leg.unit_or_zero();
	const float beside_m = from_center.cross(direction);
	static constexpr float kOutsideFactor = 1.1f; // clearly more than leadsTo() asks for
	const float outside_m = kOutsideFactor * circle.radius_m;
	const float exit_m = sqrtf(math::max(outside_m * outside_m - beside_m * beside_m, 0.f)); // along the leg, from the centre
	const float distance_m = math::constrain(exit_m - from_center.dot(direction), 0.f, leg.norm());

	Position after_circle = branch_in;
	add_vector_to_global_position(branch_in.lat, branch_in.lon, distance_m * direction(0), distance_m * direction(1),
				      &after_circle.lat, &after_circle.lon);
	after_circle.alt = math::interpolate(distance_m, 0.f, leg.norm(), branch_in.alt, leg_end.alt);
	return after_circle;
}

// No circle leads to a point inside of it. MissionBlock has the same limit for the exit of a loiter.
bool leadsTo(const UTurn &circle, const Position &position)
{
	static constexpr float kReachableFactor = 1.05f;
	return get_distance_to_next_waypoint(circle.position.lat, circle.position.lon, position.lat, position.lon)
	       > kReachableFactor * fabsf(circle.radius_m);
}

// The next waypoint of a Return, which runs no commands.
int32_t nextWaypoint(const Provider &provider, int32_t index, bool direction_reversed)
{
	const mission_item_s *item{nullptr};

	do {
		index += direction_reversed ? -1 : 1;
		item = provider.missionItem(index);
	} while (item != nullptr && !mission_item_contains_position(*item));

	return index;
}

// On a circle, for example in Hold, the vehicle joins the route where the route leaves the circle. To the point beside it, it would fly
// at a right angle: at 29 m/s it then flew 160 m past the route.
// Return runs no commands, so it goes past the waypoints inside of the circle, up to last. It does not go past a landing or a change of
// the flight mode, and does not join on a landing leg. Mission sets last to first.
// If the way there is blocked, it returns kNoValidPath and changes nothing.
FailureReason joinFromCircle(const Provider &provider, const PathChecker *path_checker, const MissionResumeRequest &request,
			     const FirstRouteItem &last, MissionResumePlan &plan, FirstRouteItem &first)
{
	Position leg_start = plan.join_position;
	FirstRouteItem waypoint = first;

	while (waypoint.index != last.index && !leadsTo(request.current_circle, waypoint.position)) {
		const bool mode_changes = vtolStateAfterWaypoint(provider, waypoint.index, plan.direction_reversed)
					  != vtol_vehicle_status_s::VEHICLE_VTOL_STATE_UNDEFINED;
		FirstRouteItem next{nextWaypoint(provider, waypoint.index, plan.direction_reversed)};
		const mission_item_s *next_item = provider.missionItem(next.index);

		if (mode_changes || isLandingCmd(waypoint.nav_cmd) || next_item == nullptr || isLandingCmd(next_item->nav_cmd)
		    || !extractMissionPosition(*next_item, request.home_altitude_amsl, next.position)) {
			break;
		}

		next.nav_cmd = next_item->nav_cmd;
		leg_start = waypoint.position;
		waypoint = next;
	}

	const Position &leg_end = waypoint.index == last.index ? last.position : waypoint.position;
	const Position join_position = branchInAfterCircle(request.current_circle, leg_start, leg_end);
	const FailureReason status = path_checker ? checkDirectPath(*path_checker, request.vehicle_position, join_position)
				     : FailureReason::kNone;

	if (status == FailureReason::kNone) {
		plan.join_position = join_position;
		plan.first_mission_item_index = waypoint.index;
		first = waypoint;
	}

	return status;
}

// The checked circle is at least twice as wide as the tightest turn: the vehicle flies straight at the centre and then has to swing onto
// the circle. Example: 29 m/s with 35° of roll need 245 m. In wind it is larger: 15 m/s, or an unknown wind, doubles the radius. A known
// wind also moves it downwind by the added length. Example: 6 m/s make a circle of 80 m 112 m wide and move it by 32 m.
UTurn checkedCircle(const MissionResumeRequest &request, const UTurn &circle)
{
	static constexpr float kTightestTurnFactor = 2.f;
	static constexpr float kDoubleRadiusWindSpeed = 15.f;
	const bool wind_known = request.wind_ne_m_s.isAllFinite();
	const matrix::Vector2f wind = wind_known ? request.wind_ne_m_s : matrix::Vector2f{};
	const float airspeed_squared = (request.velocity_ne_m_s - wind).norm_squared();
	const float tightest_radius_m = airspeed_squared / (CONSTANTS_ONE_G * tanf(request.fw_roll_limit_rad));
	const float radius_m = math::max(circle.radius_m, kTightestTurnFactor * tightest_radius_m);
	const float added_radius_m = radius_m * (wind_known ? math::min(wind.norm() / kDoubleRadiusWindSpeed, 1.f) : 1.f);
	const matrix::Vector2f downwind_m = wind.unit_or_zero() * added_radius_m;

	UTurn checked_circle{UTurnType::kCircle, circle.position, radius_m + added_radius_m};
	add_vector_to_global_position(circle.position.lat, circle.position.lon, downwind_m(0), downwind_m(1),
				      &checked_circle.position.lat, &checked_circle.position.lon);
	return checked_circle;
}

// The vehicle flies away from the route: turn around at a place that is known and checked. Without space for the circle, a VTOL turns
// in hover and a fixed-wing flies straight to the branch-in point.
FailureReason planUTurn(const PathChecker *path_checker, const MissionResumeRequest &request, const Position &leg_end,
			MissionResumePlan &plan)
{
	// Stay on the current circle, for example in Hold. If the branch-in point is inside of it, fly a new one, centred slightly farther
	// ahead than its radius, so that the vehicle flies onto it without crossing it.
	static constexpr float kLookaheadFactor = 1.2f;
	const float ahead_m = kLookaheadFactor * math::max(request.loiter_radius_m, request.acceptance_radius_m);
	const bool is_new = request.current_circle.type == UTurnType::kNone || !leadsTo(request.current_circle, plan.join_position);
	const UTurn circle = is_new ? UTurn{UTurnType::kCircle, positionAhead(request, ahead_m), request.loiter_radius_m}
			     : request.current_circle;
	const UTurn checked_circle = is_new ? checkedCircle(request, circle) : UTurn{}; // the vehicle is on the current one already
	const Position after_circle = is_new ? branchInAfterCircle(circle, plan.join_position, leg_end) : plan.join_position;

	// A front transition also goes back to hover.
	const bool turns_in_hover = request.is_vtol && (request.u_turn_in_hover || request.in_transition_to_fw);
	const bool try_circle = !turns_in_hover && leadsTo(circle, after_circle);
	bool circle_clear = true;

	if (try_circle && path_checker
	    && !path_checker->checkUTurn(request.vehicle_position, checked_circle, circle.position, after_circle, circle_clear)) {
		return FailureReason::kGeofenceUnavailable;
	}

	if (try_circle && circle_clear) {
		plan.u_turn = circle;
		plan.join_position = after_circle;

	} else if (request.is_vtol) {
		// Brake straight ahead, turn, and speed up on the way to the branch-in point.
		plan.u_turn = {UTurnType::kHover, positionAhead(request, request.braking_distance_m), 0.f};
		plan.vtol_transition_action = VtolTransitionAction::kFrontTransition;

	} else {
		return FailureReason::kNone;
	}

	// Climb during the turn, but descend only at the branch-in point: the ground on the way there is unknown.
	const Position &vehicle = request.vehicle_position;
	const Position &branch_in = plan.join_position;
	const bool near_branch_in = get_distance_to_next_waypoint(vehicle.lat, vehicle.lon, branch_in.lat, branch_in.lon)
				    < request.acceptance_radius_m;
	plan.u_turn.position.alt = near_branch_in ? branch_in.alt : math::max(vehicle.alt, branch_in.alt);
	return FailureReason::kNone;
}

// In forward flight a vehicle needs space to turn onto the route: on a circle, it joins the route where the route leaves the circle. If
// it flies away from the route, it makes a U-turn first.
FailureReason planTurnOntoRoute(const Provider &provider, const PathChecker *path_checker, const MissionResumeRequest &request,
				const ProjectionContext &projection_context, const FirstRouteItem &last, MissionResumePlan &plan,
				RoutePath &path)
{
	FirstRouteItem &first = path.first_item;
	// Asked again: the branch-in point, or the flight mode there, may have changed since the costs were computed.
	bool u_turn_required = uTurnRequired(request, projection_context, path.leg_reversed);

	// Not on a leg planned in hover: the VTOL slows down where it joins that leg.
	if (request.current_circle.type != UTurnType::kNone && plan.vtol_transition_action != VtolTransitionAction::kBackTransition) {
		const FailureReason status = joinFromCircle(provider, path_checker, request, last, plan, first);

		if (status == FailureReason::kGeofenceUnavailable) {
			return status;
		}

		// If the way is blocked, it joins beside the vehicle: that way is clear.
		if (status == FailureReason::kNone) {
			// The branch-in point has moved along the route, so the way to it counts, not the direction of the leg.
			matrix::Vector2f to_branch_in{};
			get_vector_to_next_waypoint(request.vehicle_position.lat, request.vehicle_position.lon, plan.join_position.lat,
						    plan.join_position.lon, &to_branch_in(0), &to_branch_in(1));
			u_turn_required = to_branch_in.dot(request.velocity_ne_m_s) < 0.f;
		}
	}

	if (!u_turn_required) {
		return FailureReason::kNone;
	}

	return planUTurn(path_checker, request, first.index == last.index ? last.position : first.position, plan);
}

// A front transition takes about 120 m, and slowing down for a change to hover or for the landing up to 100 m. With less
// forward flight ahead, a VTOL stays in hover. Example: paused 100 m before a delivery point, it would fly past the point.
static constexpr float kMinForwardFlightDistanceM = 300.f;

bool enoughForwardFlightAhead(const Provider &provider, const MissionResumePlan &plan)
{
	Position last_position = plan.frontTransitionPosition();
	float distance_m = 0.f;

	for (int32_t i = plan.first_mission_item_index; i < provider.missionCount(); ++i) {
		const mission_item_s *item = provider.missionItem(i);

		if (item == nullptr) {
			return false;
		}

		if (mission_item_contains_position(*item)) {
			distance_m += get_distance_to_next_waypoint(last_position.lat, last_position.lon, item->lat, item->lon);
			last_position.lat = item->lat;
			last_position.lon = item->lon;
		}

		// A loop that is flown again counts as enough, so that the vehicle does not hover through it.
		const bool repeats_loop = item->nav_cmd == NAV_CMD_DO_JUMP && item->do_jump_current_count < item->do_jump_repeat_count;

		if (repeats_loop || distance_m >= kMinForwardFlightDistanceM) {
			return true;
		}

		uint8_t vtol_state = vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW;
		updateVtolStateFromMissionItem(*item, vtol_state);

		if (vtol_state == vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC || isLandingCmd(item->nav_cmd)) {
			return false;
		}
	}

	return true; // the mission ends in forward flight
}

// A current-altitude join can skip the branch-in and fly straight to the first item.
FailureReason checkJoinShortcut(const PathChecker *path_checker, const MissionResumePlan &plan,
				const Position &vehicle_position, const RoutePath &path)
{
	if (path_checker && plan.use_current_altitude) {
		return checkDirectPath(*path_checker, vehicle_position, path.first_item.position);
	}

	return FailureReason::kNone;
}

// First stage of both plans: project the vehicle, resolve the segment's VTOL state and the u-turn costs.
FailureReason buildProjectionContext(const Provider &provider, const MissionResumeRequest &request,
				     ProjectionReferenceBatch &batch, ProjectionContext &projection_context,
				     const PathChecker *path_checker)
{
	const MissionRouteProjection projection{provider, path_checker};
	const FailureReason projection_status = projection.collectVehicleProjection(request, batch, projection_context);

	if (projection_status != FailureReason::kNone) {
		return projection_status;
	}

	// Only VTOLs read the segment state: the u-turn check and plan assembly use it.
	if (request.is_vtol) {
		projection_context.projected_segment_vtol_state = vtolStateForSegment(provider,
				projection_context.route_projection.segment);
	}

	// The u-turn check only depends on the direction flown from the projection.
	const float u_turn_penalty_m = request.fw_u_turn_penalty_m;
	projection_context.u_turn_cost_nominal_m = uTurnRequired(request, projection_context, false) ? u_turn_penalty_m : 0.f;
	projection_context.u_turn_cost_reverse_m = uTurnRequired(request, projection_context, true) ? u_turn_penalty_m : 0.f;

	return FailureReason::kNone;
}

} // namespace

namespace mission_route
{

// The same limit as for a rejoin. Example: with a rally point beside the start of a hover leg, a VTOL that comes back over
// that leg stays in hover for the last metres.
bool enoughForwardFlightToGoal(const Provider &provider, const RtlRoutePlan &plan, const Position &position, int32_t next_index)
{
	Position last_position = position;
	float distance_m = 0.f;

	const auto fly_to = [&](double lat, double lon) {
		distance_m += get_distance_to_next_waypoint(last_position.lat, last_position.lon, lat, lon);
		last_position.lat = lat;
		last_position.lon = lon;
	};

	for (int32_t i = next_index; i != plan.branch_off_mission_item_index; i += plan.direction_reversed ? -1 : 1) {
		const mission_item_s *item = provider.missionItem(i);

		if (item == nullptr) {
			return false;
		}

		if (!mission_item_contains_position(*item)) {
			continue;
		}

		fly_to(item->lat, item->lon);

		if (distance_m >= kMinForwardFlightDistanceM) {
			return true;
		}

		if (isLandingCmd(item->nav_cmd)
		    || vtolStateAfterWaypoint(provider, i, plan.direction_reversed) == vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC) {
			return false;
		}
	}

	// The vehicle leaves the route for a rally point or Home.
	fly_to(plan.branch_off_position.lat, plan.branch_off_position.lon);
	fly_to(plan.goal_position.lat, plan.goal_position.lon);
	return distance_m >= kMinForwardFlightDistanceM;
}

} // namespace mission_route

MissionRoutePlanner::MissionRoutePlanner(const Provider &provider, const PathChecker *path_checker) :
	_provider(provider), _path_checker(path_checker)
{
}

FailureReason MissionRoutePlanner::planMissionResumeJoin(const MissionResumeRequest &request,
		MissionResumePlan &plan) const
{
	plan = {};

	if (!validJoinRequest(request)) {
		return FailureReason::kInvalidRequest;
	}

	ProjectionContext projection_context{};
	const FailureReason projection_status = buildProjectionContext(_provider, request, plannerScratchBatch(),
						projection_context, _path_checker);

	if (projection_status != FailureReason::kNone) {
		return projection_status;
	}

	RoutePath path = findShortestPathAlongRoute(projection_context.route_length, request, projection_context,
			 PathDirectionMode::kResume, GoalProjectionLocation::kOutsideActiveLoopJump);

	Segment &joined_segment = projection_context.route_projection.segment;

	if (request.is_vtol && path.first_item.index == joined_segment.start.idx) {
		// The VTOL goes back to the start of its leg, for example to run a winch again. This needs the flight mode in which the
		// mission arrives there, so leave out the transition items after the waypoint. The plan names no jump: it is not taken yet.
		joined_segment.end.idx = joined_segment.start.idx + 1;
		joined_segment.jump_item_index = -1;
		joined_segment.has_remaining_repeats = false;
		projection_context.projected_segment_vtol_state = vtolStateForSegment(_provider, joined_segment);
	}

	MissionResumePlan candidate{};
	fillRouteJoinPlan(candidate, request, projection_context, path);

	if (!candidate.valid()) {
		return FailureReason::kNoValidPath;
	}

	FailureReason status = checkJoinShortcut(_path_checker, candidate, request.vehicle_position, path);

	if (status == FailureReason::kNone && !candidate.use_current_altitude) {
		const FirstRouteItem last = path.first_item; // Mission flies to every waypoint
		status = planTurnOntoRoute(_provider, _path_checker, request, projection_context, last, candidate, path);
	}

	if (candidate.vtol_transition_action == VtolTransitionAction::kFrontTransition
	    && !enoughForwardFlightAhead(_provider, candidate)) {
		candidate.vtol_transition_action = VtolTransitionAction::kNone;
	}

	if (status == FailureReason::kNone) {
		plan = candidate;
	}

	return status;
}

FailureReason MissionRoutePlanner::planRtlRoute(const RtlRouteRequest &request,
		RtlRoutePlan &plan) const
{
	plan = {};

	if (!validRtlRequest(request)) {
		return FailureReason::kInvalidRequest;
	}

	ProjectionReferenceBatch &reference_batch = plannerScratchBatch();
	ProjectionContext projection_context{};
	const FailureReason projection_status = buildProjectionContext(_provider, request, reference_batch,
						projection_context, _path_checker);

	if (projection_status != FailureReason::kNone) {
		return projection_status;
	}

	// Find the lowest-cost safe point, falling back to Home or the mission landing if none is usable.
	const MissionRouteProjection projection{_provider, _path_checker};
	RtlRoutePlan candidate{};
	RoutePath goal_path{};
	const FailureReason selection_status = selectBestGoal(_provider, projection, _path_checker, request,
					       projection_context, reference_batch, candidate, goal_path);

	if (selection_status != FailureReason::kNone) {
		return selection_status;
	}

	// A fixed-wing needs the whole leg to the LAND item to line up and descend, so it joins at the start of that leg,
	// never halfway. Example: circling above the land point after an aborted landing. A VTOL in hover stays in hover there and
	// lands vertically. A VTOL_LAND item is always landed vertically.
	const bool joins_on_final_approach = request.lands_as_fixed_wing && candidate.goal_type == GoalType::kMissionLand
					     && goal_path.first_item.nav_cmd == NAV_CMD_LAND;

	if (joins_on_final_approach && request.is_fixed_wing) {
		const Position &approach_start = projection_context.route_segment_positions.start;
		goal_path.first_item = firstRouteItem(projection_context.route_projection.segment.start, approach_start);
		projection_context.route_projection.projection = approach_start;
		projection_context.route_projection.dist.xtrack_m = get_distance_to_next_waypoint(request.vehicle_position.lat,
				request.vehicle_position.lon, approach_start.lat, approach_start.lon);

		// Pruning only checked the path to the replaced branch-in point.
		if (_path_checker) {
			const FailureReason approach_status = checkDirectPath(*_path_checker, request.vehicle_position, approach_start);

			if (approach_status != FailureReason::kNone) {
				return approach_status;
			}
		}
	}

	fillRouteJoinPlan(candidate, request, projection_context, goal_path);

	if (!candidate.valid()) {
		return FailureReason::kNoValidPath;
	}

	candidate.shortcut = shortcutToSelectedGoal(request, candidate);
	FailureReason status = FailureReason::kNone;

	if (_path_checker && candidate.skipsRoute()) {
		status = checkDirectPath(*_path_checker, request.vehicle_position, candidate.goal_position);

		// A blocked shortcut to Home or a rally point can still use the route to reach that goal.
		if (status == FailureReason::kNoValidPath && candidate.branchesOff()) {
			candidate.shortcut = RouteShortcut::kNone;
		}
	}

	if (!candidate.skipsRoute()) {
		status = checkJoinShortcut(_path_checker, candidate, request.vehicle_position, goal_path);

		if (status == FailureReason::kNone) {
			const FirstRouteItem last{candidate.branch_off_mission_item_index, NAV_CMD_INVALID, candidate.branch_off_position};
			status = planTurnOntoRoute(_provider, _path_checker, request, projection_context, last, candidate, goal_path);
		}
	}

	if (candidate.vtol_transition_action == VtolTransitionAction::kFrontTransition
	    && ((joins_on_final_approach && !request.is_fixed_wing)
		|| !enoughForwardFlightToGoal(_provider, candidate, candidate.frontTransitionPosition(), candidate.first_mission_item_index))) {
		candidate.vtol_transition_action = VtolTransitionAction::kNone;
	}

	// After a turn in hover the transition starts elsewhere, so ask here if forward flight goes on after the waypoint. Example: not
	// after the landing.
	const Position &first_waypoint = goal_path.first_item.position;
	const bool transitions_at_waypoint = candidate.vtol_transition_action == VtolTransitionAction::kFrontTransition
					     && get_distance_to_next_waypoint(candidate.join_position.lat, candidate.join_position.lon,
							     first_waypoint.lat, first_waypoint.lon) < request.acceptance_radius_m
					     && enoughForwardFlightToGoal(_provider, candidate, candidate.join_position, candidate.first_mission_item_index);

	if (transitions_at_waypoint && candidate.first_mission_item_index != candidate.branch_off_mission_item_index) {
		// The front transition flies about 120 m past this waypoint. Return runs no commands, so it goes on to the next one
		// instead of coming back. Example: Return starts above a delivery point.
		candidate.first_mission_item_index = nextWaypoint(_provider, candidate.first_mission_item_index, candidate.direction_reversed);
	}

	if (status == FailureReason::kNone) {
		plan = candidate;
	}

	return status;
}
