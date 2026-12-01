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
 * @file LandGroundSource.hpp
 *
 * Selection of the height above ground used during automatic landing,
 * shared by the multicopter land setpoints and precision landing.
 */

#pragma once

#include <cmath>
#include <cstdint>

#include <drivers/drv_hrt.h>
#include <lib/parameters/param.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_config.h>
#include <uORB/topics/home_position.h>
#include <uORB/topics/landing_target_pose.h>
#include <uORB/topics/vehicle_local_position.h>

/** Bits of the landing ground source bitmask, in priority order (lowest bit first) */
enum class LandGroundSource : uint8_t {
	None = 0,
	DistanceSensor = (1 << 0),
	LandingTarget = (1 << 1),
	LandingWaypoint = (1 << 2),
	Home = (1 << 3),
	EKFStart = (1 << 4)
};

/** Maximum age of the landing target to be used as ground reference when PLD_BTOUT is not available */
static constexpr hrt_abstime kDefaultLandGroundTargetTimeout{5000000}; ///< [us]

/**
 * Candidate ground references, NAN when unavailable.
 */
struct LandGroundReferences {
	float dist_bottom{NAN};        ///< distance sensor height above ground [m]
	float landing_target_z{NAN};   ///< landing target down position in the local frame [m]
	float landing_waypoint_z{NAN}; ///< landing waypoint down position in the local frame [m]
	float home_z{NAN};             ///< home down position in the local frame [m]
};

struct HeightAboveGround {
	float height{NAN}; ///< height above ground [m], NAN if no enabled source is valid
	LandGroundSource source{LandGroundSource::None};
};

/**
 * Returns the height above ground from the first valid source enabled in the bitmask.
 * The EKF start source assumes the ground is at the origin of the local frame.
 *
 * @param enabled_sources bitmask of LandGroundSource
 * @param vehicle_z vehicle down position in the local frame [m], NAN if invalid
 * @param references candidate ground references
 */
HeightAboveGround selectHeightAboveGround(int32_t enabled_sources, float vehicle_z,
		const LandGroundReferences &references);

/**
 * Builds the ground references from the raw data, NAN for each invalid source
 *
 * @param lpos vehicle local position
 * @param target landing target pose
 * @param home home position
 * @param landing_waypoint_z landing waypoint down position in the local frame [m],
 *                           NAN if the current mode does not provide a landing altitude
 * @param target_timeout maximum age of the landing target [us]
 * @param now current time
 */
LandGroundReferences makeLandGroundReferences(const vehicle_local_position_s &lpos,
		const landing_target_pose_s &target, const home_position_s &home, float landing_waypoint_z,
		hrt_abstime target_timeout, hrt_abstime now);

/** Vehicle down position in the local frame [m], NAN if invalid */
float landGroundVehicleZ(const vehicle_local_position_s &lpos);

/**
 * Selects the height above ground with the sources enabled in LND_GND_SRC.
 */
class LandGroundSourceSelector : public ModuleParams
{
public:
	explicit LandGroundSourceSelector(ModuleParams *parent);

	void updateParams() override;

	HeightAboveGround select(const vehicle_local_position_s &lpos, const landing_target_pose_s &target,
				 const home_position_s &home, float landing_waypoint_z, hrt_abstime now) const
	{
		return selectHeightAboveGround(_param_lnd_gnd_src.get(), landGroundVehicleZ(lpos),
					       makeLandGroundReferences(lpos, target, home, landing_waypoint_z, _target_timeout, now));
	}

	int32_t enabledSources() const { return _param_lnd_gnd_src.get(); }

	hrt_abstime targetTimeout() const { return _target_timeout; }

private:
	param_t _param_pld_btout_handle{PARAM_INVALID}; ///< owned by precision landing in navigator
	hrt_abstime _target_timeout{kDefaultLandGroundTargetTimeout}; ///< [us]

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::LND_GND_SRC>) _param_lnd_gnd_src
	)
};
