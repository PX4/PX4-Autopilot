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

#include "LandGroundSource.hpp"

#include <px4_platform_common/defines.h>

static bool isEnabled(int32_t enabled_sources, LandGroundSource source)
{
	return (enabled_sources & static_cast<int32_t>(source)) != 0;
}

HeightAboveGround selectHeightAboveGround(int32_t enabled_sources, float vehicle_z,
		const LandGroundReferences &references)
{
	if (isEnabled(enabled_sources, LandGroundSource::DistanceSensor) && PX4_ISFINITE(references.dist_bottom)) {
		return {references.dist_bottom, LandGroundSource::DistanceSensor};
	}

	// All other sources are positions in the local frame
	if (!PX4_ISFINITE(vehicle_z)) {
		return {};
	}

	struct {
		LandGroundSource source;
		float ground_z;
	} const local_sources[] = {

		{LandGroundSource::LandingTarget, references.landing_target_z},
		{LandGroundSource::LandingWaypoint, references.landing_waypoint_z},
		{LandGroundSource::Home, references.home_z},
		{LandGroundSource::EKFStart, 0.f},
	};

	for (const auto &candidate : local_sources) {
		if (isEnabled(enabled_sources, candidate.source) && PX4_ISFINITE(candidate.ground_z)) {
			return {candidate.ground_z - vehicle_z, candidate.source};
		}
	}

	return {};
}

float landGroundVehicleZ(const vehicle_local_position_s &lpos)
{
	return lpos.z_valid ? lpos.z : NAN;
}

LandGroundReferences makeLandGroundReferences(const vehicle_local_position_s &lpos,
		const landing_target_pose_s &target, const home_position_s &home, float landing_waypoint_z,
		hrt_abstime target_timeout, hrt_abstime now)
{
	LandGroundReferences references;
	const float vehicle_z = landGroundVehicleZ(lpos);

	if (lpos.dist_bottom_valid && (lpos.dist_bottom_sensor_bitfield & vehicle_local_position_s::DIST_BOTTOM_SENSOR_RANGE)
	    && PX4_ISFINITE(lpos.dist_bottom)) {
		references.dist_bottom = lpos.dist_bottom;
	}

	const bool target_recent = (target.timestamp != 0) && (now >= target.timestamp)
				   && (now - target.timestamp < target_timeout);

	// comparisons with a NAN vehicle_z are false, a reference below the vehicle requires a valid altitude
	if (target.abs_pos_valid && target_recent && PX4_ISFINITE(target.z_abs) && (target.z_abs > vehicle_z)) {
		references.landing_target_z = target.z_abs;
	}

	if (PX4_ISFINITE(landing_waypoint_z) && (landing_waypoint_z > vehicle_z)) {
		references.landing_waypoint_z = landing_waypoint_z;
	}

	if (home.valid_alt && PX4_ISFINITE(home.z)) {
		references.home_z = home.z;
	}

	return references;
}
