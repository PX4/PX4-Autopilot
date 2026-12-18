/****************************************************************************
 *
 *   Copyright (C) 2024 PX4 Development Team. All rights reserved.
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
 * @file rtl_time_estimator.cpp
 *
 * Helper class to calculate the remaining time estimate to go to Return landing point.
 *
 */

#include "rtl_time_estimator.h"

#include <float.h>
#include <math.h>

#include <px4_platform_common/defines.h>
#include <drivers/drv_hrt.h>
#include <uORB/topics/vehicle_status.h>

RtlTimeEstimator::RtlTimeEstimator() : ModuleParams(nullptr)
{
	_param_mpc_z_v_auto_up = param_find("MPC_Z_V_AUTO_UP");
	_param_mpc_z_v_auto_dn = param_find("MPC_Z_V_AUTO_DN");
	_param_fw_climb_rate = param_find("FW_T_CLMB_R_SP");
	_param_fw_sink_rate = param_find("FW_T_SINK_R_SP");
	_param_fw_airspeed_trim = param_find("FW_AIRSPD_TRIM");
	_param_fw_gnd_spd_min = param_find("FW_GND_SPD_MIN");
	_param_mpc_xy_cruise = param_find("MPC_XY_CRUISE");
	_param_rover_cruise_speed = param_find("RO_SPEED_LIM");
};

rtl_time_estimate_s RtlTimeEstimator::getEstimate() const
{
	rtl_time_estimate_s time_estimate{};

	if (_is_valid && PX4_ISFINITE(_time_estimate)) {
		time_estimate.valid = true;
		time_estimate.time_estimate = _time_estimate;
		// Use actual time estimate to compute the safer time estimate with additional scale factor and a margin
		time_estimate.safe_time_estimate = _param_rtl_time_factor.get() * _time_estimate + _param_rtl_time_margin.get();

	} else {
		time_estimate.valid = false;
	}

	time_estimate.timestamp = hrt_absolute_time();
	return time_estimate;
}

void RtlTimeEstimator::update()
{
	_wind_sub.update();

	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);

		// If any parameter updated, call updateParams() to check if
		// this class attributes need updating (and do so).
		updateParams();
	}
}

void RtlTimeEstimator::addVertDistance(float alt)
{
	if (PX4_ISFINITE(alt)) {
		_is_valid = true;

		_time_estimate += calcVertTimeEstimate(alt);
	}
}

void RtlTimeEstimator::addDistance(float hor_dist, const matrix::Vector2f &direction, float vert_dist)
{
	if (PX4_ISFINITE(hor_dist) && PX4_ISFINITE(vert_dist)) {
		_is_valid = true;

		float hor_time_estimate{0.f};

		if (hor_dist > FLT_EPSILON && PX4_ISFINITE(hor_dist)) {
			hor_time_estimate = hor_dist / getCruiseGroundSpeed(direction);
		}

		float ver_time_estimate{calcVertTimeEstimate(vert_dist)};

		_time_estimate += math::max(hor_time_estimate, ver_time_estimate);

	}
}

void RtlTimeEstimator::addWait(float time_s)
{
	if (PX4_ISFINITE(time_s)) {
		_is_valid = true;

		if (time_s > FLT_EPSILON) {
			_time_estimate += time_s;
		}
	}
}

// Preserve the existing near-zero travel time for an unavailable rate.
static constexpr float kUnavailableRate = 1e6f;

static float readRate(param_t handle)
{
	float rate{};
	return (handle != PARAM_INVALID && param_get(handle, &rate) == PX4_OK) ? rate : kUnavailableRate;
}

void RtlTimeEstimator::loadMulticopterRates()
{
	if (!_mc_rates.loaded) {
		_mc_rates.cruise_speed = readRate(_param_mpc_xy_cruise);
		_mc_rates.climb_rate = readRate(_param_mpc_z_v_auto_up);
		_mc_rates.descent_rate = readRate(_param_mpc_z_v_auto_dn);
		_mc_rates.loaded = true;
	}
}

float RtlTimeEstimator::getCruiseGroundSpeed(const matrix::Vector2f &direction)
{
	if (_vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) {
		loadMulticopterRates();
		return _mc_rates.cruise_speed;
	}

	if (_vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) {
		const float cruise_speed = readRate(_param_fw_airspeed_trim);
		const matrix::Vector2f direction_norm = direction.normalized();
		matrix::Vector2f wind = get_wind();

		const float wind_along_dir = wind.dot(direction_norm);
		const float wind_across_dir = matrix::Vector2f(wind - direction_norm * wind_along_dir).norm();

		// Note: use fminf so that we don't _rely_ on tailwind towards direction to make Return more efficient
		const float ground_speed = sqrtf(cruise_speed * cruise_speed - wind_across_dir * wind_across_dir) + fminf(
						   0.f, wind_along_dir);

		// Assume that minimum ground speed is always satisfied. If
		//   windspeed < cas2tas(FW_AIRSPD_MAX) - FW_GND_SPD_MIN
		// the assumption always holds. Otherwise it breaks down when
		// flying upwind, and the return time estimate is optimistic.

		float fw_gnd_spd_min = 5.0f;

		if (_param_fw_gnd_spd_min != PARAM_INVALID) {
			param_get(_param_fw_gnd_spd_min, &fw_gnd_spd_min);
		}

		return fmaxf(ground_speed, fw_gnd_spd_min);
	}

	if (_vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROVER) {
		return readRate(_param_rover_cruise_speed);
	}

	return kUnavailableRate;
}

float RtlTimeEstimator::calcVertTimeEstimate(float alt)
{
	const float distance = fabsf(alt);

	if (distance <= FLT_EPSILON) {
		return 0.f;
	}

	float rate = kUnavailableRate;

	if (_vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) {
		loadMulticopterRates();
		rate = alt > 0.f ? _mc_rates.climb_rate : _mc_rates.descent_rate;

	} else if (_vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) {
		rate = readRate(alt > 0.f ? _param_fw_climb_rate : _param_fw_sink_rate);
	}

	return distance / rate;
}

matrix::Vector2f RtlTimeEstimator::get_wind()
{
	_wind_sub.update();
	matrix::Vector2f wind{};

	if (hrt_absolute_time() < _wind_sub.get().timestamp + 1_s) {
		wind(0) = _wind_sub.get().windspeed_north;
		wind(1) = _wind_sub.get().windspeed_east;
	}

	return wind;
}
