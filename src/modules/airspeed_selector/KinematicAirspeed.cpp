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

#include "KinematicAirspeed.hpp"

#include <lib/geo/geo.h>

using matrix::Dcmf;
using matrix::Quatf;
using matrix::Vector3f;

void KinematicAirspeed::reset()
{
	_running = false;
	_true_airspeed = NAN;
	_true_airspeed_std = NAN;
}

void KinematicAirspeed::resetFilters(const Vector3f &angular_velocity, const Vector3f &acceleration)
{
	_pitch_rate_lpf.reset(angular_velocity(1));
	_accel_z_lpf.reset(acceleration(2));
	_yaw_rate_lpf.reset(angular_velocity(2));
	_accel_y_lpf.reset(acceleration(1));
	_pitch_rate_lagged.reset(angular_velocity(1));
	_state = 0.f;
	_state_var = kInitialAirspeedStd * kInitialAirspeedStd;
	_pitch_residual_var = kInitialPitchResidualStd * kInitialPitchResidualStd;
	_yaw_residual_var = kInitialYawResidualStd * kInitialYawResidualStd;
}

void KinematicAirspeed::fuse(float rate, float accel, float samples_per_independent, float &residual_var)
{
	const float measurement_var = residual_var * samples_per_independent;
	const float gain = _state_var * rate / (rate * rate * _state_var + measurement_var);
	_state += gain * (accel - rate * _state);
	_state_var *= 1.f - gain * rate;

	const float residual = accel - rate * _state;
	const float alpha = 1.f / (kResidualTime * kSampleFrequency + 1.f);
	residual_var += alpha * (residual * residual - residual_var);
}

void KinematicAirspeed::update(uint64_t timestamp_us, const Vector3f &angular_velocity, const Vector3f &specific_force,
			       const Quatf &q_att, bool in_fixed_wing_flight)
{
	const float dt = (timestamp_us - _time_last_update_us) * 1e-6f;
	_time_last_update_us = timestamp_us;

	if (!in_fixed_wing_flight || !angular_velocity.isAllFinite() || !specific_force.isAllFinite() || !q_att.isAllFinite()) {
		reset();
		return;
	}

	// inertial acceleration in the body frame
	const Vector3f acceleration = specific_force + Dcmf(q_att).transpose() * Vector3f(0.f, 0.f, CONSTANTS_ONE_G);

	// the filters assume a fixed sample rate: restart after a gap, but tolerate scheduling jitter
	const float nominal_dt = 1.f / kSampleFrequency;

	if (!_running || dt > 2.f * nominal_dt) {
		resetFilters(angular_velocity, acceleration);
		_time_start_us = timestamp_us;
		_running = true;
		_true_airspeed = NAN;
		_true_airspeed_std = NAN;
		return;
	}

	const float pitch_rate = _pitch_rate_lagged.update(_pitch_rate_lpf.apply(angular_velocity(1)));
	const float accel_z = -_accel_z_lpf.apply(acceleration(2));
	const float yaw_rate = _yaw_rate_lpf.apply(angular_velocity(2));
	const float accel_y = _accel_y_lpf.apply(acceleration(1));

	_state_var += kAirspeedProcessNoise * kAirspeedProcessNoise * nominal_dt;

	// low-passed residuals are correlated over about half a period of the cutoff
	fuse(pitch_rate, accel_z, math::max(1.f, kSampleFrequency / (2.f * kPitchCutoff)), _pitch_residual_var);
	fuse(yaw_rate, accel_y, math::max(1.f, kSampleFrequency / (2.f * kYawCutoff)), _yaw_residual_var);

	if ((timestamp_us - _time_start_us) * 1e-6f < kWarmupTime || _state <= 0.f) {
		_true_airspeed = NAN;
		_true_airspeed_std = NAN;
		return;
	}

	_true_airspeed = _state;
	_true_airspeed_std = sqrtf(_state_var);
}
