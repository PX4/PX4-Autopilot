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

#include "FirstOrderHoldAltitude.hpp"

#include <math.h>

#include <lib/geo/geo.h>
#include <lib/mathlib/mathlib.h>

float calculateFirstOrderHoldAltitude(const double target_lat, const double target_lon, const float target_altitude,
				      const double current_lat, const double current_lon, const float current_altitude,
				      const float acc_rad, FirstOrderHoldAltitudeState &state, const float terrain_altitude)
{
	// A terrain-relative target is ramped in height above the terrain, converted back to AMSL on return.
	const bool terrain_relative = PX4_ISFINITE(terrain_altitude);
	const float reference_altitude = terrain_relative ? terrain_altitude : 0.f;
	const float vehicle_altitude = current_altitude - reference_altitude;

	// The target altitude is considered reached within the acceptance radius of the target.
	const float completion_radius = acc_rad;

	const float d_curr = get_distance_to_next_waypoint(target_lat, target_lon, current_lat, current_lon);

	// Start a new ramp whenever the target altitude changes (a genuinely new altitude setpoint). Ramp updates
	// that keep the same target altitude leave the ongoing ramp untouched so it keeps progressing smoothly.
	// The same number in another reference (AMSL or above the terrain) is a different altitude.
	const bool new_target = !PX4_ISFINITE(state.target_altitude)
				|| (terrain_relative != state.terrain_relative)
				|| fabsf(target_altitude - state.target_altitude) > FLT_EPSILON;

	if (new_target) {
		state.target_altitude = target_altitude;
		state.terrain_relative = terrain_relative;
		// Always start the ramp from the current (measured) altitude.
		state.ramp_start_altitude = vehicle_altitude;
		state.ramp_start_distance = d_curr;
		state.min_distance = d_curr;
	}

	// Track the closest horizontal approach so the ramp only ever progresses toward the target.
	state.min_distance = math::min(state.min_distance, d_curr);

	float position_sp_alt = target_altitude;

	// Only ramp if the target was still outside the completion radius when the ramp started, otherwise there is
	// no meaningful distance to interpolate over and we command the target altitude directly.
	if (state.ramp_start_distance > completion_radius) {
		// The setpoint is interpolated linearly from the ramp start altitude (at the ramp start distance) to the
		// target altitude (reached at the completion radius around the target).
		const float grad = (target_altitude - state.ramp_start_altitude) / (completion_radius - state.ramp_start_distance);
		const float progress_distance = math::constrain(state.min_distance, completion_radius, state.ramp_start_distance);
		position_sp_alt = target_altitude + grad * (progress_distance - completion_radius);
	}

	return position_sp_alt + reference_altitude;
}
