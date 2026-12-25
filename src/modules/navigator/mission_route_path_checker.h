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

#pragma once

namespace mission_route
{

struct Position;
struct ProjectionReferenceBatch;
struct UTurn;

/**
 * Path checks used by the planner, independent of the Navigator geofence implementation.
 */
class PathChecker
{
public:
	virtual ~PathChecker() = default;

	/**
	 * Remove candidates whose segments fail the geofence checks, keeping the remaining order.
	 * Discarded candidates are not replaced. Return false if checks are unavailable.
	 */
	virtual bool pruneCandidates(ProjectionReferenceBatch &batch) const = 0;

	/**
	 * Check that the vehicle can fly level from the first route point to Home, or to and from a VTOL landing approach,
	 * while keeping the contingency margin. The goal must be inside the geofence
	 * at both the arrival and landing altitudes.
	 * Return false if unavailable. Otherwise, clear indicates whether all checks pass.
	 */
	virtual bool checkGoalLeg(const Position &start, const Position &goal, bool &clear) const = 0;

	/**
	 * Check one segment from the vehicle. Return false if unavailable; otherwise clear says whether it passes.
	 * Never pass another start point: a vehicle in breach may pass unchecked so it can recover.
	 */
	virtual bool checkPath(const Position &vehicle, const Position &end, bool &clear) const = 0;

	/**
	 * Check a U-turn of the vehicle: the line from exit_start to the branch-in point, on which it leaves the circle, and a new
	 * circle with the ways to its centre and to exit_start, the centre of the circle that is flown. Type kNone if the vehicle is
	 * on its circle already. Return false if unavailable; otherwise clear says whether all of them pass.
	 */
	virtual bool checkUTurn(const Position &vehicle, const UTurn &new_circle, const Position &exit_start, const Position &branch_in,
				bool &clear) const = 0;
};

} // namespace mission_route
