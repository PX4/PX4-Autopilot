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
 * @file mission_route_geofence.cpp
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#include "mission_route_geofence.h"

#include "geofence.h"
#include "mission_route_projection.h"

namespace mission_route
{
namespace
{

constexpr size_t kPathBatchSize = Geofence::MAX_PATH_CHECKS;
static_assert(kMaxSegmentCandidates <= 8, "Candidate validity must fit in a byte");

struct PathBatch {
	Geofence::PathCheck paths[kPathBatchSize];
	bool results[kPathBatchSize];
	uint8_t reference_indices[kPathBatchSize];
	uint8_t candidate_indices[kPathBatchSize];
	uint8_t valid_masks[kMaxSafePointBatch];
	size_t count{0};
};

bool checkBatch(Geofence &geofence, PathBatch &batch)
{
	if (batch.count == 0) {
		return true;
	}

	if (!geofence.checkPathBatch(batch.paths, batch.count, batch.results)) {
		return false;
	}

	for (size_t i = 0; i < batch.count; ++i) {
		if (batch.results[i]) {
			batch.valid_masks[batch.reference_indices[i]] |= 1U << batch.candidate_indices[i];
		}
	}

	batch.count = 0;
	return true;
}

// The vehicle arrives above the goal and lands on it: both points must respect every geofence limit.
bool isGoalInsideFence(Geofence &geofence, const Position &goal, float arrival_altitude)
{
	return geofence.isWithinAltitudeBand(goal.alt)
	       && geofence.checkPointAgainstAllGeofences(goal.lat, goal.lon, arrival_altitude)
	       && geofence.isCloserThanContMaxDistToHome(goal.lat, goal.lon);
}

} // namespace

bool GeofencePathChecker::vehiclePathNeedsCheck(const Position &vehicle, float &margin) const
{
	// A vehicle outside an inclusion area or inside an exclusion area must cross its boundary to recover.
	if (!_geofence.isInsideHorizontalFences(vehicle.lat, vehicle.lon, vehicle.alt)) {
		return false;
	}

	// Inside the emergency fence but already within its contingency margin, the path may use that margin.
	margin = _geofence.isInsideContGeofence(vehicle.lat, vehicle.lon) ? _geofence.getContGeofencePlanMargin() : 0.f;
	return true;
}

bool GeofencePathChecker::checkGoalLeg(const Position &start, const Position &goal, bool &clear) const
{
	clear = false;

	if (!_geofence.isReadyForPathChecks()) {
		return false;
	}

	if (!start.valid() || !goal.valid() || !isGoalInsideFence(_geofence, goal, start.alt)) {
		return true;
	}

	const float margin = _geofence.getContGeofencePlanMargin();
	const Geofence::PathCheck path{{start.lat, start.lon}, {goal.lat, goal.lon}, _goal_circle_radius_m, margin};
	return _geofence.checkPathBatch(&path, 1, &clear);
}

bool GeofencePathChecker::pruneCandidates(ProjectionReferenceBatch &batch) const
{
	if (!_geofence.isReadyForPathChecks()) {
		return false;
	}

	// One buffer for every call, off the task stack. All-zero defaults keep it in .bss.
	static PathBatch shared_paths{};
	shared_paths.count = 0;

	for (uint8_t i = 0; i < batch.count; ++i) {
		shared_paths.valid_masks[i] = 0;
	}

	for (uint8_t i = 0; i < batch.count; ++i) {
		const ProjectionReference &reference = batch.items[i];
		const Position &anchor = reference.position;

		if (reference.candidate_buffer.count == 0 || !anchor.valid()) {
			continue;
		}

		float margin{0.f};
		float circle_radius_m{0.f};

		if (batch.source == ProjectionSource::kVehicle) {
			// A vehicle in recovery keeps all its candidates unchecked: set bits 0 to count - 1.
			if (!vehiclePathNeedsCheck(anchor, margin)) {
				shared_paths.valid_masks[i] = static_cast<uint8_t>((1U << reference.candidate_buffer.count) - 1U);
				continue;
			}

		} else {
			if (!isGoalInsideFence(_geofence, anchor, anchor.alt + batch.safe_point_arrival_height_m)) {
				continue;
			}

			margin = _geofence.getContGeofencePlanMargin();
			circle_radius_m = _goal_circle_radius_m;
		}

		for (uint8_t j = 0; j < reference.candidate_buffer.count; ++j) {
			const Position &projection = reference.candidate_buffer.candidates[j].projection;

			if (!projection.valid()) {
				continue;
			}

			shared_paths.paths[shared_paths.count] = {{projection.lat, projection.lon}, {anchor.lat, anchor.lon}, circle_radius_m, margin};
			shared_paths.reference_indices[shared_paths.count] = i;
			shared_paths.candidate_indices[shared_paths.count] = j;
			++shared_paths.count;

			if (shared_paths.count == kPathBatchSize && !checkBatch(_geofence, shared_paths)) {
				return false;
			}
		}
	}

	if (!checkBatch(_geofence, shared_paths)) {
		return false;
	}

	// Compact only after every chunk succeeds, preserving the cross-track order
	// and the mapping for references whose candidates span two path batches.
	for (uint8_t i = 0; i < batch.count; ++i) {
		ProjectionCandidateBuffer &candidates = batch.items[i].candidate_buffer;
		uint8_t retained = 0;

		for (uint8_t j = 0; j < candidates.count; ++j) {
			if (shared_paths.valid_masks[i] & (1U << j)) {
				candidates.candidates[retained++] = candidates.candidates[j];
			}
		}

		candidates.count = retained;
	}

	return true;
}

bool GeofencePathChecker::checkPath(const Position &vehicle, const Position &end, bool &clear) const
{
	clear = false;

	if (!_geofence.isReadyForPathChecks()) {
		return false;
	}

	if (!vehicle.valid() || !end.valid()) {
		return true;
	}

	float margin{0.f};

	if (!vehiclePathNeedsCheck(vehicle, margin)) {
		clear = true;
		return true;
	}

	const Geofence::PathCheck path{{vehicle.lat, vehicle.lon}, {end.lat, end.lon}, 0.f, margin};
	return _geofence.checkPathBatch(&path, 1, &clear);
}

bool GeofencePathChecker::checkUTurn(const Position &vehicle, const UTurn &new_circle, const Position &exit_start,
				     const Position &branch_in, bool &clear) const
{
	clear = false;

	if (!_geofence.isReadyForPathChecks()) {
		return false;
	}

	float margin{0.f};

	if (!vehiclePathNeedsCheck(vehicle, margin)) {
		clear = true;
		return true;
	}

	// The vehicle is sent to exit_start, the centre of the flown circle. In a known wind, new_circle lies downwind of it.
	const Geofence::PathCheck paths[] {
		{{exit_start.lat, exit_start.lon}, {branch_in.lat, branch_in.lon}, 0.f, margin},
		{{vehicle.lat, vehicle.lon}, {new_circle.position.lat, new_circle.position.lon}, new_circle.radius_m, margin},
		{{vehicle.lat, vehicle.lon}, {exit_start.lat, exit_start.lon}, 0.f, margin}
	};
	const bool has_new_circle = new_circle.type != UTurnType::kNone;
	bool results[3] {false, !has_new_circle, !has_new_circle};
	const bool available = _geofence.checkPathBatch(paths, has_new_circle ? 3 : 1, results);
	clear = results[0] && results[1] && results[2];
	return available;
}

} // namespace mission_route
