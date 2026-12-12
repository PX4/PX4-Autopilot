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
 * @file mission_route_projection.cpp
 *
 * Mission segment scanning, projection math, candidate buffering, and vehicle
 * branch-in selection for mission-route planning.
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#include "mission_route_projection.h"

#include "mission_item_utils.h"
#include "mission_route_path_checker.h"

#include <float.h>
#include <lib/geo/geo.h>
#include <mathlib/mathlib.h>

#include <px4_platform_common/log.h>

#if CONFIG_NAVIGATOR_RALLY_PROJECTION_CACHE
#include <new>
#include <string.h>
#endif

using namespace math;

namespace mission_route
{

namespace
{

struct LoadedPosition {
	SegmentEndpoint endpoint{};
	Position position{};
};

enum class CursorItemType : uint8_t {
	kEnd,
	kPosition,
	kJump
};

struct CursorItem {
	CursorItemType type{CursorItemType::kEnd};
	int32_t index{-1};
	const mission_item_s *mission_item{nullptr};
	LoadedPosition loaded_position{};
};

/** @brief Raw local projection of a reference point onto one route segment. */
struct RawSegmentProjection {
	bool valid{false};

	float xtrack_m{NAN};
	float along_segment_m{NAN};
	// Normalized position of the projection along the segment, clamped to [0, 1] (0 = start, 1 = end).
	float along_fraction{NAN};

	bool projection_on_start{false};
	bool projection_on_end{false};

	matrix::Vector2f projection_vector{0.f, 0.f};
};

// Within the corner tolerance: the segment between the two points is vertical.
bool sameLatLon(const Position &a, const Position &b)
{
	return fabs(a.lat - b.lat) <= kCornerLatLonTolDeg && fabs(a.lon - b.lon) <= kCornerLatLonTolDeg;
}

// Cross-track lower bound without projection trig: the distance to the segment start, at least the latitude
// difference and the distance to the start's meridian plane, less the segment length.
float crossTrackLowerBound(const Position &reference_position, float cos_lat, const RouteSegmentView &segment_view)
{
	// A zero-length segment measures the distance to its end.
	const Position &start = segment_view.zero_length_xy ? segment_view.positions.end : segment_view.positions.start;
	const double d_lat = fabs(math::radians(reference_position.lat - start.lat));
	const double d_lon = fabs(math::radians(reference_position.lon - start.lon));
	double angle = d_lat;

	if (d_lon < 1.0) {
		// sin x >= x - x^3 / 6
		angle = fmax(angle, static_cast<double>(cos_lat) * d_lon * (1.0 - d_lon * d_lon / 6.0));
	}

	return static_cast<float>(angle * CONSTANTS_RADIUS_OF_EARTH) - segment_view.length_m;
}

RawSegmentProjection projectReferenceToSegment(const ProjectionReference &reference,
		const RouteSegmentView &segment_view)
{
	const Position &reference_position = reference.position;
	const SegmentPositions &segment_positions = segment_view.positions;
	const matrix::Vector2f &segment_vector = segment_view.segment_vector;
	const float segment_length_m = segment_view.length_m;
	RawSegmentProjection projection{};

	if (segment_view.zero_length_xy) {
		// If the segment is a point, the projection is the point itself.
		projection.xtrack_m = get_distance_to_next_waypoint(reference_position.lat, reference_position.lon,
				      segment_positions.end.lat, segment_positions.end.lon);
		projection.along_segment_m = 0.f;
		projection.along_fraction = 0.f;
		projection.projection_on_start = true;
		projection.projection_on_end = true;
		projection.valid = PX4_ISFINITE(projection.xtrack_m) && projection.xtrack_m >= 0.f;
		return projection;
	}

	// Orthogonal projection of the reference point P onto the segment A (start) -> B (end).
	matrix::Vector2f reference_vector; // A to P

	segment_view.map_projection.project(reference.latitude, reference_position.lon,
					    reference_vector(0), reference_vector(1));

	// t = dot(A to P, A to B) / |A to B|^2, unclamped.
	const float path_len_sq = segment_vector.norm_squared();
	const float t = (path_len_sq > FLT_EPSILON) ? (reference_vector.dot(segment_vector) / path_len_sq) : 0.f;

	// t < 0 makes (t * len) negative, so projections before the start also count as on-start.
	static constexpr float kCornerToleranceM = 0.05f;
	projection.projection_on_start = (t * segment_length_m) < kCornerToleranceM;
	projection.projection_on_end = ((1.f - t) * segment_length_m) < kCornerToleranceM;

	projection.along_fraction = constrain(t, 0.f, 1.f);
	projection.projection_vector = segment_vector * projection.along_fraction;
	projection.along_segment_m = projection.along_fraction * segment_length_m;
	projection.xtrack_m = static_cast<matrix::Vector2f>(reference_vector - projection.projection_vector).norm();
	projection.valid = PX4_ISFINITE(projection.xtrack_m) && projection.xtrack_m >= 0.f;

	return projection;
}

bool buildProjectionCandidate(const RouteSegmentView &segment_view,
			      const RawSegmentProjection &projection,
			      RouteProjectionCandidate &candidate)
{
	const SegmentPositions &segment_positions = segment_view.positions;
	candidate.segment = segment_view.segment;
	candidate.dist.xtrack_m = projection.xtrack_m;
	candidate.dist.along_route_m = segment_view.start_dist_along_route_m + projection.along_segment_m;
	candidate.dist.segment_length_m = segment_view.length_m;
	candidate.dist.along_segment_m = min(projection.along_segment_m, segment_view.length_m);

	if (segment_view.zero_length_xy) {
		candidate.projection = segment_positions.end;
		return candidate.valid();
	}

	// Invert the same map projection used for the segment and reference vectors.
	double lat_res;
	double lon_res;
	segment_view.map_projection.reproject(projection.projection_vector(0), projection.projection_vector(1),
					      lat_res, lon_res);
	candidate.projection.lat = lat_res;
	candidate.projection.lon = matrix::wrap(lon_res, -180.0, 180.0);
	candidate.projection.alt = segment_positions.start.alt
				   + projection.along_fraction * (segment_positions.end.alt - segment_positions.start.alt);

	return candidate.valid();
}

// Landing descent starts after reaching the waypoint, so a landing leg keeps its start altitude.
void applyLandingLegAltitude(SegmentPositions &positions, uint16_t end_nav_cmd)
{
	if (isLandingCmd(end_nav_cmd)) {
		positions.end.alt = positions.start.alt;
	}
}

// Candidates do not keep their segment's positions: only the chosen branch-in needs them.
FailureReason loadSegmentPositions(const Provider &provider, float home_altitude_amsl, const Segment &segment,
				   SegmentPositions &positions)
{
	const mission_item_s *start_item = provider.missionItem(segment.start.idx);
	const mission_item_s *end_item = (start_item != nullptr) ? provider.missionItem(segment.end.idx) : nullptr;

	if (start_item == nullptr || end_item == nullptr) {
		return FailureReason::kLoadFailed;
	}

	if (!extractMissionPosition(*start_item, home_altitude_amsl, positions.start)
	    || !extractMissionPosition(*end_item, home_altitude_amsl, positions.end)) {
		return FailureReason::kPositionItemInvalid;
	}

	applyLandingLegAltitude(positions, segment.end.nav_cmd);
	return FailureReason::kNone;
}

bool extractIndexedPosition(int32_t index, const mission_item_s &mission_item, float home_altitude_amsl,
			    LoadedPosition &loaded_position)
{
	loaded_position = {};
	loaded_position.endpoint.idx = index;
	loaded_position.endpoint.nav_cmd = mission_item.nav_cmd;
	return extractMissionPosition(mission_item, home_altitude_amsl, loaded_position.position);
}

FailureReason scanNextCursorItem(const Provider &provider, float home_altitude_amsl,
				 int32_t &next_index, CursorItem &item)
{
	item = {};

	while (next_index < provider.missionCount()) {
		item.index = next_index++;
		item.mission_item = provider.missionItem(item.index);

		if (item.mission_item == nullptr) {
			return FailureReason::kLoadFailed;
		}

		if (mission_item_contains_position(*item.mission_item)) {
			if (!extractIndexedPosition(item.index, *item.mission_item, home_altitude_amsl, item.loaded_position)) {
				return FailureReason::kPositionItemInvalid;
			}

			item.type = CursorItemType::kPosition;
			return FailureReason::kNone;
		}

		if (item.mission_item->nav_cmd == NAV_CMD_DO_JUMP) {
			item.type = CursorItemType::kJump;
			return FailureReason::kNone;
		}
	}

	return FailureReason::kNone;
}

// Finds the first position item at or after start_index; not_found_reason is returned when there is none.
FailureReason findNextMissionPosition(const Provider &provider, float home_altitude_amsl, int32_t start_index,
				      LoadedPosition &loaded_position, FailureReason not_found_reason)
{
	loaded_position = {};

	if (start_index < 0) {
		return not_found_reason;
	}

	for (int32_t index = start_index; index < provider.missionCount(); ++index) {
		const mission_item_s *mission_item = provider.missionItem(index);

		if (mission_item == nullptr) {
			return FailureReason::kLoadFailed;
		}

		if (!mission_item_contains_position(*mission_item)) {
			continue;
		}

		if (!extractIndexedPosition(index, *mission_item, home_altitude_amsl, loaded_position)) {
			return FailureReason::kPositionItemInvalid;
		}

		return FailureReason::kNone;
	}

	return not_found_reason;
}

struct ActiveJumpContext {
	int32_t jump_item_index{-1};
	int32_t target_index{-1};

	bool valid() const { return jump_item_index >= 0 && target_index >= 0; }
};

// The anchor only names the DO_JUMP item. Locating the vehicle's current segment on a loop also
// needs the item the jump lands on, so resolve and validate both once before walking the route.
FailureReason resolveActiveJump(const Provider &provider, float home_altitude_amsl,
				const ActiveJumpAnchor &anchor, ActiveJumpContext &context)
{
	context = {};

	if (anchor.empty()) {
		return FailureReason::kNone;
	}

	if (!anchor.valid() || anchor.jump_item_index >= provider.missionCount()) {
		return FailureReason::kInvalidRequest;
	}

	const mission_item_s *jump_item = provider.missionItem(anchor.jump_item_index);

	if (jump_item == nullptr) {
		return FailureReason::kLoadFailed;
	}

	if (jump_item->nav_cmd != NAV_CMD_DO_JUMP) {
		return FailureReason::kInvalidRequest;
	}

	if (jump_item->do_jump_mission_index < 0) {
		return FailureReason::kInternalError;
	}

	LoadedPosition target{};
	const FailureReason target_status = findNextMissionPosition(provider, home_altitude_amsl,
					    jump_item->do_jump_mission_index, target, FailureReason::kNone);

	if (target_status != FailureReason::kNone) {
		return target_status;
	}

	// Without a position at or after its target the jump adds no edge, so the vehicle cannot fly it.
	if (target.endpoint.idx < 0) {
		return FailureReason::kNone;
	}

	context.jump_item_index = anchor.jump_item_index;
	context.target_index = target.endpoint.idx;
	return FailureReason::kNone;
}

// Finds the along-route interval of the segment the vehicle flies, which branch-in selection
// prefers for continuity. Segments arrive in route order; returns true once it is found.
bool locateCurrentSegment(const RouteSegmentView &segment_view, const ProjectionScanRequest &request,
			  const ActiveJumpContext &active_jump, SegmentDistanceAlong &bounds)
{
	const Segment &segment = segment_view.segment;

	if (active_jump.valid()) {
		if (segment.isLoop() && segment.jump_item_index == active_jump.jump_item_index) {
			bounds.start_dist_along_route_m = segment_view.start_dist_along_route_m;

		} else if (!segment.isLoop() && segment.start.idx == active_jump.target_index) {
			bounds.end_dist_along_route_m = segment_view.start_dist_along_route_m;

		} else if (!segment.isLoop() && segment.end.idx == active_jump.target_index) {
			bounds.end_dist_along_route_m = segment_view.start_dist_along_route_m + segment_view.length_m;
		}

		return bounds.valid();
	}

	if (segment.isLoop()) {
		return false;
	}

	// Before the first position item, nominal flight has not entered the route yet.
	if (segment_view.first_segment && !request.is_flying_reverse && request.mission_index <= segment.start.idx) {
		bounds.start_dist_along_route_m = 0.f;
		bounds.end_dist_along_route_m = 0.f;
		return true;
	}

	// A trailing command in nominal flight retains the last flown segment, so continuity
	// is measured from its nearer endpoint, just as for an index within the segment.
	const bool after_last_position = segment_view.last_segment && !request.is_flying_reverse
					 && request.mission_index > segment.end.idx;

	if (after_last_position || isIndexInProjectionSegment(segment, request.mission_index, request.is_flying_reverse)) {
		bounds.start_dist_along_route_m = segment_view.start_dist_along_route_m;
		bounds.end_dist_along_route_m = segment_view.start_dist_along_route_m + segment_view.length_m;
		return true;
	}

	return false;
}

} // namespace

bool RouteSegmentCursor::fail(FailureReason failure_reason)
{
	_failure_reason = failure_reason;
	_done = true;
	return false;
}

void RouteSegmentCursor::prepareSegmentView(bool last_segment, RouteSegmentView &view)
{
	applyLandingLegAltitude(_positions, _segment.end.nav_cmd);

	view = {};
	view.segment = _segment;
	view.positions = _positions;
	view.start_dist_along_route_m = _dist_along_route_m;
	view.first_segment = (_segment.start.idx == _first_position_index);
	view.last_segment = last_segment;
	view.zero_length_xy = sameLatLon(_positions.start, _positions.end);

	if (!view.zero_length_xy) {
		view.map_projection.initReference(_positions.start.lat, _positions.start.lon);
		view.map_projection.project(_positions.end.lat, _positions.end.lon,
					    view.segment_vector(0), view.segment_vector(1));
		view.length_m = view.segment_vector.norm();
	}
}

void RouteSegmentCursor::prepareNominalSegment(const SegmentEndpoint &end, const Position &end_position,
		bool last_segment, RouteSegmentView &view)
{
	_segment.end = end;
	_segment.jump_item_index = -1;
	_segment.has_remaining_repeats = false;
	_positions.end = end_position;
	prepareSegmentView(last_segment, view);

	_dist_along_route_m += view.length_m;
	_segment.start = _segment.end;
	_positions.start = _positions.end;
}

// Returns false without failing for a jump with no position at or after its target: it adds no edge.
// The mission check rejects such a jump.
bool RouteSegmentCursor::prepareJumpSegment(int32_t index, const mission_item_s &jump_item,
		RouteSegmentView &view)
{
	if (jump_item.do_jump_mission_index < 0) {
		PX4_ERR("Invalid DO_JUMP target %d", static_cast<int>(jump_item.do_jump_mission_index));
		return fail(FailureReason::kInternalError);
	}

	LoadedPosition target{};
	const FailureReason target_status = findNextMissionPosition(_provider, _home_altitude_amsl,
					    jump_item.do_jump_mission_index, target, FailureReason::kNone);

	if (target_status != FailureReason::kNone) {
		return fail(target_status);
	}

	if (target.endpoint.idx < 0) {
		return false;
	}

	_segment.end = target.endpoint;
	_segment.jump_item_index = index;
	_segment.has_remaining_repeats = jump_item.do_jump_current_count < jump_item.do_jump_repeat_count;
	_positions.end = target.position;
	prepareSegmentView(false, view);
	return true;
}

bool RouteSegmentCursor::init()
{
	LoadedPosition first{};
	const FailureReason first_status = findNextMissionPosition(_provider, _home_altitude_amsl, 0, first,
					   FailureReason::kNoValidWaypoints);

	if (first_status != FailureReason::kNone) {
		return fail(first_status);
	}

	_segment.start = first.endpoint;
	_positions.start = first.position;
	_first_position_index = first.endpoint.idx;
	_index = first.endpoint.idx + 1;
	_done = isLandingCmd(first.endpoint.nav_cmd);
	return true;
}

bool RouteSegmentCursor::next(RouteSegmentView &view)
{
	if (_done) {
		return false;
	}

	LoadedPosition segment_end{};
	CursorItem item{};

	if (_next_position_cached) {
		segment_end.endpoint = _next_endpoint;
		segment_end.position = _next_position;
		_next_position_cached = false;

	} else {
		// Scan on past jumps that add no edge.
		while (true) {
			const FailureReason scan_failure = scanNextCursorItem(_provider, _home_altitude_amsl, _index, item);

			if (scan_failure != FailureReason::kNone) {
				return fail(scan_failure);
			}

			if (item.type == CursorItemType::kEnd) {
				_done = true;
				return false;
			}

			if (item.type == CursorItemType::kPosition) {
				segment_end = item.loaded_position;
				break;
			}

			if (prepareJumpSegment(item.index, *item.mission_item, view)) {
				return true;
			}

			if (failed()) {
				return false;
			}
		}
	}

	if (isLandingCmd(segment_end.endpoint.nav_cmd)) {
		prepareNominalSegment(segment_end.endpoint, segment_end.position, true, view);
		_done = true;
		return true;
	}

	// Look ahead so the route endpoint can be marked as a local minimum.
	bool last_segment = true;
	bool next_zero_length_xy = false;
	const FailureReason scan_failure = scanNextCursorItem(_provider, _home_altitude_amsl, _index, item);

	if (scan_failure != FailureReason::kNone) {
		return fail(scan_failure);
	}

	switch (item.type) {
	case CursorItemType::kEnd:
		break;

	case CursorItemType::kPosition:
		_next_endpoint = item.loaded_position.endpoint;
		_next_position = item.loaded_position.position;
		_next_position_cached = true;
		last_segment = false;
		next_zero_length_xy = sameLatLon(segment_end.position, _next_position);
		break;

	case CursorItemType::kJump: {
			// Process the jump on the next call, after the nominal segment.
			_index = item.index;

			// Jump corners belong to nominal segments, so only a later nominal position
			// makes this endpoint intermediate. Terminal jumps must keep this endpoint final.
			LoadedPosition next_position{};
			const FailureReason next_position_status = findNextMissionPosition(_provider, _home_altitude_amsl,
					item.index + 1, next_position, FailureReason::kNone);

			if (next_position_status != FailureReason::kNone) {
				return fail(next_position_status);
			}

			if (next_position.endpoint.idx >= 0) {
				last_segment = false;
				next_zero_length_xy = sameLatLon(segment_end.position, next_position.position);
			}

			break;
		}
	}

	prepareNominalSegment(segment_end.endpoint, segment_end.position, last_segment, view);
	view.next_zero_length_xy = next_zero_length_xy;
	_done = item.type == CursorItemType::kEnd;
	return true;
}

// A projection is kept only at a local minimum of the distance to the route: an interior point,
// a V-corner shared with the previous leg, or the route end.
static bool localMinimumOnSegment(bool proj_on_start, bool proj_on_end, bool prev_proj_on_end, bool jumping,
				  bool last_segment)
{
	const bool proj_on_corner = proj_on_start || proj_on_end;

	// Loop-edge corners already belong to their nominal route segments.
	if (jumping) {
		return !proj_on_corner;
	}

	// The terminal route endpoint has no following segment to compare against.
	if (last_segment && proj_on_end) {
		return true;
	}

	// Interior projection, or a V-corner shared with the previous segment.
	return !proj_on_corner || (proj_on_start && prev_proj_on_end);
}

static void insertCandidateSorted(ProjectionCandidateBuffer &candidate_buffer,
				  const RouteProjectionCandidate &candidate)
{
	uint8_t insert_index = 0;
	const uint8_t buffer_size = min(candidate_buffer.count, kMaxSegmentCandidates);

	while (insert_index < buffer_size
	       && candidate_buffer.candidates[insert_index].dist.xtrack_m <= candidate.dist.xtrack_m) {
		++insert_index;
	}

	if (insert_index >= kMaxSegmentCandidates) {
		return;
	}

	int16_t shift_dest = (buffer_size == kMaxSegmentCandidates) ? buffer_size - 1 : buffer_size;

	for (int16_t j = shift_dest; j > insert_index; --j) {
		candidate_buffer.candidates[j] = candidate_buffer.candidates[j - 1];
	}

	candidate_buffer.candidates[insert_index] = candidate;
	candidate_buffer.count = min(static_cast<uint8_t>(buffer_size + 1), kMaxSegmentCandidates);
}

bool isIndexInProjectionSegment(const Segment &projection_segment, int32_t mission_index, bool is_flying_reverse)
{
	// Mission-index ranges identify nominal segments. Jump edges are identified by their active anchor.
	if (!projection_segment.valid() || projection_segment.isLoop()) {
		return false;
	}

	// Segments span consecutive position items in nominal direction [start, end].
	// E.g. on segment [2 -> 4] with 3 a non-position item: flying nominal the
	// vehicle targets 3 or 4, flying reverse it targets 2 or 3.
	if (is_flying_reverse) {
		return mission_index >= projection_segment.start.idx && mission_index < projection_segment.end.idx;
	}

	return mission_index > projection_segment.start.idx && mission_index <= projection_segment.end.idx;
}

// The segment the vehicle flies: the one holding mission_index, or while the initial TAKEOFF is
// current, the vertical segment above it (nothing precedes that TAKEOFF).
static bool isVehicleSegment(const Segment &segment, float along_route_m, float segment_length_m,
			     int32_t mission_index, bool is_flying_reverse)
{
	const bool climb_above_first_takeoff = !is_flying_reverse && !segment.isLoop() && isTakeoffCmd(segment.start.nav_cmd)
					       && mission_index == segment.start.idx && along_route_m <= 0.f && segment_length_m <= 0.f;
	return climb_above_first_takeoff || isIndexInProjectionSegment(segment, mission_index, is_flying_reverse);
}

// Infer the required mode from mission commands, independently of the vehicle mode at upload.
uint8_t vtolStateForSegment(const Provider &provider, const Segment &segment)
{
	const int mission_count = provider.missionCount();

	if (!segment.valid() || mission_count <= 0
	    || segment.start.idx >= mission_count || segment.end.idx >= mission_count
	    || segment.jump_item_index >= mission_count) {
		return vtol_vehicle_status_s::VEHICLE_VTOL_STATE_UNDEFINED;
	}

	uint8_t state = vtol_vehicle_status_s::VEHICLE_VTOL_STATE_UNDEFINED;

	bool lookback_complete = true;

	// The last transition in an executed command range determines the state, if there is one.
	auto resolve_state_in_range = [&](int32_t first_index, int32_t end_index) {
		for (int32_t i = end_index - 1; i >= first_index; --i) {
			const mission_item_s *mission_item = provider.missionItem(i);

			if (mission_item == nullptr) {
				PX4_WARN("VTOL state: item %d read failed", static_cast<int>(i));
				lookback_complete = false;
				continue;
			}

			if (updateVtolStateFromMissionItem(*mission_item, state)) {
				return true;
			}
		}

		return false;
	};

	if (segment.isLoop()) {
		const mission_item_s *jump_item = provider.missionItem(segment.jump_item_index);

		if (jump_item == nullptr) {
			PX4_WARN("VTOL state: jump item %d read failed", static_cast<int>(segment.jump_item_index));
			return state;
		}

		if (jump_item->nav_cmd != NAV_CMD_DO_JUMP || jump_item->do_jump_mission_index < 0) {
			return state;
		}

		// The jump may target commands before its resolved waypoint. Those commands run last,
		// so their transitions override the state reached before DO_JUMP.
		if (resolve_state_in_range(jump_item->do_jump_mission_index, segment.end.idx)) {
			return state;
		}
	}

	// Include every command between the source waypoint and DO_JUMP when there was no target transition.
	if (resolve_state_in_range(0, segment.isLoop() ? segment.jump_item_index : segment.end.idx)
	    || !lookback_complete) {
		return state;
	}

	// Only an undefined prefix uses lookahead, in nominal order even when RTL flies in reverse.
	// Ignore DO_JUMP repeats and targets, scanning as if all repeats were consumed.
	for (int32_t index = segment.end.idx; index < mission_count; ++index) {
		const mission_item_s *mission_item = provider.missionItem(index);

		if (mission_item == nullptr) {
			break;
		}

		// Do not infer a mode from another takeoff or landing section.
		if (isTakeoffCmd(mission_item->nav_cmd) || isLandingCmd(mission_item->nav_cmd)) {
			break;
		}

		if (updateVtolStateFromMissionItem(*mission_item, state, true)) {
			break;
		}
	}

	return state;
}

// After the geofence check, the closest candidate left sets the search window. Positive margins include the
// boundary. Zero margin keeps only that candidate and the nominal twin of a jump edge: without its anchor the
// jump edge is not flown, nor scored as a branch-off.
static void keepWithinWindow(ProjectionCandidateBuffer &candidate_buffer, float xtrack_margin_m)
{
	if (candidate_buffer.count == 0) {
		return;
	}

	const RouteProjectionCandidate &closest = candidate_buffer.candidates[0];

	if (xtrack_margin_m > 0.f) {
		// Sorted closest first: drop the trailing candidates outside the window.
		const float xtrack_limit_m = closest.dist.xtrack_m + xtrack_margin_m;

		while (candidate_buffer.count > 1
		       && candidate_buffer.candidates[candidate_buffer.count - 1].dist.xtrack_m > xtrack_limit_m) {
			--candidate_buffer.count;
		}

		return;
	}

	uint8_t kept = 1;

	for (uint8_t i = 1; i < candidate_buffer.count; ++i) {
		if (closest.segment.isTwin(candidate_buffer.candidates[i].segment)) {
			candidate_buffer.candidates[kept++] = candidate_buffer.candidates[i];
			break;
		}
	}

	candidate_buffer.count = kept;
}

// The nominal twin replaces a jump edge the vehicle does not fly, which would otherwise win their tie.
// Taking the edge's slot keeps the twin even when closer candidates fill the buffer.
static bool replaceUnflownJumpTwin(ProjectionCandidateBuffer &candidate_buffer,
				   const RouteProjectionCandidate &candidate, int32_t flown_jump_item_index)
{
	if (candidate.segment.isLoop()) {
		return false;
	}

	for (uint8_t i = 0; i < candidate_buffer.count; ++i) {
		RouteProjectionCandidate &other = candidate_buffer.candidates[i];

		if (other.segment.isTwin(candidate.segment) && other.segment.jump_item_index != flown_jump_item_index) {
			other = candidate;
			return true;
		}
	}

	return false;
}

void MissionRouteProjection::processCandidateForSegment(ProjectionReference &reference,
		const RouteSegmentView &segment_view,
		bool force_candidate,
		int32_t flown_jump_item_index) const
{
	ProjectionCandidateBuffer &candidate_buffer = reference.candidate_buffer;
	const bool full = candidate_buffer.count == kMaxSegmentCandidates;
	const float xtrack_limit_m = full ? candidate_buffer.candidates[kMaxSegmentCandidates - 1].dist.xtrack_m : FLT_MAX;

	// Most references are far from most segments: skip the projection trig of a segment that cannot beat the
	// farthest kept candidate. Its corner state only matters at its end, out of reach too, unless vertical
	// segments carry it further.
	static constexpr float kLowerBoundMarginM = 2.f; // rounding
	const bool out_of_reach = full && !segment_view.next_zero_length_xy
				  && crossTrackLowerBound(reference.position, static_cast<float>(reference.latitude.cos_lat), segment_view)
				  > xtrack_limit_m + kLowerBoundMarginM;
	const RawSegmentProjection projection = out_of_reach ? RawSegmentProjection{}
						: projectReferenceToSegment(reference, segment_view);

	const bool prev_projection_on_end = reference.prev_projection_on_end;

	// Only horizontal nominal legs carry the corner state to the next segment.
	if (!segment_view.segment.isLoop() && !segment_view.zero_length_xy) {
		reference.prev_projection_on_end = projection.projection_on_end;
	}

	if (out_of_reach) {
		return;
	}

	if (!force_candidate) {
		// The final two waypoints may share latitude/longitude, e.g. a waypoint directly above LAND.
		// Keep that location only when the reference projects onto the end of the incoming horizontal leg.
		// For an entirely vertical route, the initial corner state keeps the final point.
		if (segment_view.zero_length_xy && segment_view.last_segment && !prev_projection_on_end) {
			return;
		}

		if (!localMinimumOnSegment(projection.projection_on_start, projection.projection_on_end,
					   prev_projection_on_end, segment_view.segment.isLoop(), segment_view.last_segment)) {
			return;
		}
	}

	if (!projection.valid || projection.xtrack_m > xtrack_limit_m) {
		return;
	}

	RouteProjectionCandidate candidate{};

	if (!buildProjectionCandidate(segment_view, projection, candidate)) {
		return;
	}

	if (replaceUnflownJumpTwin(candidate_buffer, candidate, flown_jump_item_index)) {
		return;
	}

	// No search window yet: a candidate the geofence rejects must not hide a farther one.
	insertCandidateSorted(candidate_buffer, candidate);
}

#if CONFIG_NAVIGATOR_RALLY_PROJECTION_CACHE
namespace
{

// Slots follow the uploaded record indices, including gaps for approach items and invalid points.
// A batch is always copied out before the path checker compacts it.
struct RallyProjectionCache {
	static_assert(DM_KEY_SAFE_POINTS_MAX <= 32, "Rally projection validity mask is too small");
	ProjectionCandidateBuffer raw[DM_KEY_SAFE_POINTS_MAX] {};
	RouteDistanceSummary summary{};
	uint64_t generation{0};
	float home_altitude_amsl{NAN};
	uint32_t valid_slots{0};

	bool restore(const Provider &provider, const ProjectionScanRequest &request, ProjectionReferenceBatch &batch)
	{
		// Absolute-altitude missions also allow an unset (NaN) Home altitude.
		if (generation != request.rally_projection_generation
		    || memcmp(&home_altitude_amsl, &request.home_altitude_amsl, sizeof(float)) != 0) {
			generation = request.rally_projection_generation;
			home_altitude_amsl = request.home_altitude_amsl;
			valid_slots = 0;
			return false;
		}

		for (uint8_t i = 0; i < batch.count; ++i) {
			ProjectionReference &reference = batch.items[i];
			const auto index = static_cast<unsigned>(reference.source_index);

			if (index >= DM_KEY_SAFE_POINTS_MAX || !(valid_slots & (1u << index))) {
				return false;
			}

			ProjectionCandidateBuffer &buffer = reference.candidate_buffer;
			buffer = raw[index];

			// In-place mission writes can change the jump count without replacing the route.
			for (uint8_t j = 0; j < buffer.count; ++j) {
				Segment &segment = buffer.candidates[j].segment;

				if (segment.isLoop()) {
					const mission_item_s *jump = provider.missionItem(segment.jump_item_index);

					if (!jump || jump->nav_cmd != NAV_CMD_DO_JUMP) {
						return false;
					}

					segment.has_remaining_repeats = jump->do_jump_current_count < jump->do_jump_repeat_count;
				}
			}
		}

		return true;
	}

	void store(const ProjectionReferenceBatch &batch, const RouteDistanceSummary &distance_summary)
	{
		summary = distance_summary;

		for (uint8_t i = 0; i < batch.count; ++i) {
			const auto index = static_cast<unsigned>(batch.items[i].source_index);

			if (index < DM_KEY_SAFE_POINTS_MAX) {
				raw[index] = batch.items[i].candidate_buffer;
				valid_slots |= 1u << index;
			}
		}
	}
};

RallyProjectionCache &rallyProjectionCache()
{
	// As for plannerScratchBatch(), keep the storage in .bss and off the Navigator stack.
	alignas(RallyProjectionCache) static uint8_t storage[sizeof(RallyProjectionCache)];
	static RallyProjectionCache *cache = new (storage) RallyProjectionCache{};
	return *cache;
}

} // namespace
#endif // CONFIG_NAVIGATOR_RALLY_PROJECTION_CACHE

static FailureReason filterCandidates(const PathChecker *path_checker, ProjectionReferenceBatch &batch,
				      float margin_m, bool any_segment)
{
	// A farther candidate is only lost when the kMaxSegmentCandidates closest of its point all fail.
	if (path_checker && !path_checker->pruneCandidates(batch)) {
		return FailureReason::kGeofenceUnavailable;
	}

	bool any_candidate_found = false;

	for (uint8_t i = 0; i < batch.count; ++i) {
		keepWithinWindow(batch.items[i].candidate_buffer, margin_m);
		any_candidate_found |= batch.items[i].candidate_buffer.count > 0;
	}

	if (any_candidate_found) {
		return FailureReason::kNone;
	}

	return any_segment ? FailureReason::kNoValidCandidateFound : FailureReason::kNoValidWaypoints;
}

FailureReason MissionRouteProjection::findProjectionCandidates(const ProjectionScanRequest &request,
		ProjectionReferenceBatch &batch, RouteDistanceSummary &distance_summary) const
{
	distance_summary = {};

	if (batch.count == 0 || batch.count > kMaxSafePointBatch
	    || !PX4_ISFINITE(request.xtrack_margin_m) || request.xtrack_margin_m < 0.f) {
		return FailureReason::kInvalidRequest;
	}

#if CONFIG_NAVIGATOR_RALLY_PROJECTION_CACHE
	RallyProjectionCache *cache = request.rally_projection_generation != 0 ? &rallyProjectionCache() : nullptr;

	if (cache && cache->restore(_provider, request, batch)) {
		const FailureReason status = filterCandidates(_path_checker, batch, request.xtrack_margin_m, true);

		if (status == FailureReason::kNone) {
			distance_summary = cache->summary;
		}

		return status;
	}

#endif

	// Clear each reference's candidates and window before the walk.
	for (uint8_t i = 0; i < batch.count; ++i) {
		ProjectionReference &reference = batch.items[i];
		reference.candidate_buffer.count = 0;
		reference.prev_projection_on_end = true;
		reference.latitude = MapProjection::Latitude{reference.position.lat};
	}

	ActiveJumpContext active_jump{};
	const FailureReason active_jump_status = resolveActiveJump(_provider, request.home_altitude_amsl,
			request.active_jump_anchor, active_jump);

	if (active_jump_status != FailureReason::kNone) {
		return active_jump_status;
	}

	SegmentDistanceAlong current_segment_bounds{};
	bool current_segment_located = request.mission_index < 0;
	bool any_segment = false;
	RouteSegmentView segment_view{};
	RouteSegmentCursor cursor(_provider, request.home_altitude_amsl);

	if (!cursor.init()) {
		return cursor.failureReason();
	}

	while (cursor.next(segment_view)) {
		any_segment = true;

		if (!current_segment_located) {
			current_segment_located = locateCurrentSegment(segment_view, request, active_jump, current_segment_bounds);
		}

		// Keep the vertical segment the vehicle flies (e.g. B' -> LAND while descending) despite a small
		// drift toward the horizontal leg. During a jump the vehicle flies the jump edge instead.
		const bool flying_vertical_segment = segment_view.zero_length_xy && !segment_view.segment.isLoop()
						     && !active_jump.valid()
						     && isVehicleSegment(segment_view.segment, segment_view.start_dist_along_route_m,
								     segment_view.length_m, request.mission_index, request.is_flying_reverse);

		// Skip other vertical segments; the next horizontal leg provides the candidate at their
		// location. Preserve the previous corner state, including true at the route start.
		if (segment_view.zero_length_xy && !segment_view.last_segment && !flying_vertical_segment) {
			continue;
		}

		for (uint8_t i = 0; i < batch.count; ++i) {
			processCandidateForSegment(batch.items[i], segment_view, flying_vertical_segment,
						   active_jump.jump_item_index);
		}
	}

	if (cursor.failed()) {
		return cursor.failureReason();
	}

	distance_summary.current_segment_bounds = current_segment_bounds;
	distance_summary.route_length = cursor.routeLength();
	distance_summary.route_start_index = cursor.firstPositionIndex();
	distance_summary.route_end_index = cursor.nominalPositionIndex();
	distance_summary.flown_jump_item_index = active_jump.jump_item_index;

#if CONFIG_NAVIGATOR_RALLY_PROJECTION_CACHE

	if (cache && any_segment) {
		cache->store(batch, distance_summary);
	}

#endif

	const FailureReason status = filterCandidates(_path_checker, batch, request.xtrack_margin_m, any_segment);

	if (status != FailureReason::kNone) {
		distance_summary = {};
	}

	return status;
}

// Returns the index of the branch-in candidate, or -1 when no candidate has a finite score.
static int selectBranchInCandidate(const ProjectionCandidateBuffer &candidate_buffer,
				   const SegmentDistanceAlong &current_segment_bounds, int32_t mission_index,
				   bool is_flying_reverse, int32_t flown_jump_item_index)
{
	int best_candidate_index = -1;
	float min_path_distance_m = FLT_MAX;
	SegmentDistanceAlong segment_bounds = current_segment_bounds;

	if (!segment_bounds.valid()) {
		PX4_WARN("Invalid current segment (idx %d), using 0",
			 static_cast<int>(mission_index));
		segment_bounds.start_dist_along_route_m = 0.f;
		segment_bounds.end_dist_along_route_m = 0.f;
	}

	for (uint8_t i = 0; i < candidate_buffer.count; ++i) {
		const RouteProjectionCandidate &candidate = candidate_buffer.candidates[i];
		const float dist_to_start_m = fabsf(candidate.dist.along_route_m - segment_bounds.start_dist_along_route_m);
		const float dist_to_end_m = fabsf(candidate.dist.along_route_m - segment_bounds.end_dist_along_route_m);
		const float projection_to_segment_dist_m = fminf(dist_to_start_m, dist_to_end_m);
		const float candidate_path_distance_m = candidate.dist.xtrack_m + projection_to_segment_dist_m;

		if (!PX4_ISFINITE(candidate_path_distance_m)) {
			continue;
		}

		// The leg being flown wins outright: the flown jump edge, else the leg of the current item (isVehicleSegment()).
		// Scores alone can tie. Example: TAKEOFF current with a waypoint straight above it, the vehicle 2 m along the
		// first leg: the vertical leg and the first leg both score 2 m, and the closer first leg would win the tie.
		const bool priority_match = flown_jump_item_index >= 0
					    ? (candidate.segment.isLoop() && candidate.segment.jump_item_index == flown_jump_item_index)
					    : isVehicleSegment(candidate.segment, candidate.dist.along_route_m,
							    candidate.dist.segment_length_m, mission_index, is_flying_reverse);

		const bool is_shorter_path = candidate_path_distance_m < min_path_distance_m;

		if (priority_match || is_shorter_path) {
			min_path_distance_m = candidate_path_distance_m;
			best_candidate_index = i;

			if (priority_match) {
				break;
			}
		}
	}

	return best_candidate_index;
}

FailureReason MissionRouteProjection::collectVehicleProjection(const MissionResumeRequest &request,
		ProjectionReferenceBatch &batch, ProjectionContext &projection_context) const
{
	const int32_t mission_index = request.mission_index;

	if (!request.vehicle_position.valid()) {
		return FailureReason::kNoValidGlobalPos;
	}

	if (_provider.missionCount() <= 0) {
		return FailureReason::kNoValidWaypoints;
	}

	if (mission_index < 0 || mission_index >= _provider.missionCount()) {
		PX4_ERR("Invalid mission idx: %d (count %d)",
			static_cast<int>(mission_index), static_cast<int>(_provider.missionCount()));
		return FailureReason::kInvalidRequest;
	}

	// The vehicle reuses the batched safe point scan as a batch of one, which resets its candidates.
	batch.count = 1;
	batch.items[0].position = request.vehicle_position;
	batch.items[0].source_index = -1;

	// The vehicle scan also locates the current segment used for the branch-in selection score.
	ProjectionScanRequest scan_request{};
	scan_request.home_altitude_amsl = request.home_altitude_amsl;
	scan_request.xtrack_margin_m = request.projection_search_distance_m;
	scan_request.mission_index = mission_index;
	scan_request.is_flying_reverse = request.current_route_direction_reversed;
	scan_request.active_jump_anchor = request.active_jump_anchor;

	RouteDistanceSummary distance_summary{};
	const FailureReason scan_status = findProjectionCandidates(scan_request, batch, distance_summary);

	if (scan_status != FailureReason::kNone) {
		return scan_status;
	}

	const ProjectionCandidateBuffer &candidate_buffer = batch.items[0].candidate_buffer;

	PX4_DEBUG("Route vehicle projection: cands=%u current_segment[%.1f, %.1f] idx=%d",
		  static_cast<unsigned>(candidate_buffer.count),
		  static_cast<double>(distance_summary.current_segment_bounds.start_dist_along_route_m),
		  static_cast<double>(distance_summary.current_segment_bounds.end_dist_along_route_m),
		  static_cast<int>(mission_index));

	const int branch_in_index = selectBranchInCandidate(candidate_buffer, distance_summary.current_segment_bounds,
				    mission_index, request.current_route_direction_reversed, distance_summary.flown_jump_item_index);

	if (branch_in_index < 0) {
		PX4_ERR("Route projection: no candidate");
		return FailureReason::kNoValidCandidateFound;
	}

	projection_context.route_projection = candidate_buffer.candidates[branch_in_index];
	projection_context.route_length = distance_summary.route_length;
	projection_context.route_start_index = distance_summary.route_start_index;
	projection_context.route_end_index = distance_summary.route_end_index;

	const FailureReason positions_status = loadSegmentPositions(_provider, request.home_altitude_amsl,
					       projection_context.route_projection.segment, projection_context.route_segment_positions);

	if (positions_status != FailureReason::kNone) {
		return positions_status;
	}

	if (projection_context.route_projection.segment.isLoop()) {
		const FailureReason loop_status = findLoopBounds(projection_context.route_projection,
						  request.home_altitude_amsl, projection_context.loop_bounds);

		if (loop_status != FailureReason::kNone) {
			return loop_status;
		}
	}

	return FailureReason::kNone;
}

// On a loop jump segment the path solver weighs both exits as route distances:
// the loop start (where the vehicle entered the jump) and the loop end.
FailureReason MissionRouteProjection::findLoopBounds(const RouteProjectionCandidate &vehicle_projection,
		float home_altitude_amsl, SegmentDistanceAlong &loop_bounds) const
{
	loop_bounds = {};

	const int32_t target_index = vehicle_projection.segment.end.idx;
	RouteSegmentCursor cursor(_provider, home_altitude_amsl);

	if (!cursor.init()) {
		return cursor.failureReason();
	}

	RouteSegmentView segment_view{};

	while (cursor.nominalPositionIndex() != target_index && cursor.next(segment_view)) {
	}

	if (cursor.failed()) {
		return cursor.failureReason();
	}

	if (cursor.nominalPositionIndex() != target_index) {
		return FailureReason::kNoValidPath;
	}

	loop_bounds.start_dist_along_route_m = vehicle_projection.dist.along_route_m - vehicle_projection.dist.along_segment_m;
	loop_bounds.end_dist_along_route_m = cursor.routeLength();
	return FailureReason::kNone;
}

} // namespace mission_route
