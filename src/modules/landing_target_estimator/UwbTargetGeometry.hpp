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
 * @file UwbTargetGeometry.hpp
 * Conversion of one UWB range and angle of arrival sample to the target position in the body frame.
 *
 * Kept free of uORB and parameters so that it can be unit tested.
 */

#pragma once

#include <mathlib/mathlib.h>
#include <matrix/math.hpp>

namespace landing_target_estimator
{

/**
 * Convert one UWB sample to the target position relative to the vehicle, in body FRD.
 *
 * Sensor frame: equal to body FRD for the reference mount (antennas facing down, board parallel
 * to the body, azimuth axis aligned with forward).
 *   x_s: forward, positive elevation tilts the ray forward
 *   y_s: right
 *   z_s: down, antenna boresight (azimuth = elevation = 0)
 * Sign: the uwb_sr150 driver negates the raw SR150 angles. With that convention a positive
 * azimuth means the target is on the left, so y_s gets a minus sign.
 *
 * @param range_m        UWB range [m]
 * @param azimuth_deg    angle of arrival, azimuth [deg]
 * @param elevation_deg  angle of arrival, elevation [deg]
 * @param max_angle_deg  largest accepted absolute azimuth and elevation [deg]
 * @param R_mount        rotation from the sensor frame to the body frame
 * @param offset_body    antenna position relative to the vehicle, body FRD [m]
 * @param p_body         output: target position relative to the vehicle, body FRD [m]
 * @return false if the sample is not finite or outside the accepted angle range; p_body is not changed then
 */
inline bool uwbTargetPositionBody(float range_m, float azimuth_deg, float elevation_deg, float max_angle_deg,
				  const matrix::Dcmf &R_mount, const matrix::Vector3f &offset_body, matrix::Vector3f &p_body)
{
	if (!PX4_ISFINITE(range_m) || !PX4_ISFINITE(azimuth_deg) || !PX4_ISFINITE(elevation_deg)) {
		return false;
	}

	// Reject angles outside of the usable measuring range of the antenna
	if (fabsf(azimuth_deg) > max_angle_deg || fabsf(elevation_deg) > max_angle_deg) {
		return false;
	}

	const float az = math::radians(azimuth_deg);
	const float el = math::radians(elevation_deg);

	// Spherical (range, azimuth, elevation) to cartesian, in the sensor frame
	const matrix::Vector3f p_sensor{
		range_m * sinf(el),
		-range_m * cosf(el) *sinf(az),
		range_m * cosf(el) *cosf(az)};

	// Mount rotation (sensor frame to body frame), then the antenna lever arm in body frame
	p_body = R_mount * p_sensor + offset_body;
	return true;
}

} // namespace landing_target_estimator
