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
 * @file KinematicAirspeed.hpp
 * True airspeed from the turn rate and the specific force, without an airspeed sensor.
 *
 * With steady wind and constant angle of attack and sideslip, the inertial acceleration
 * f + g = omega x v_air gives in the body frame:
 *   pitch plane:  -(f_z + g_z) = TAS * q
 *   yaw plane:      f_y + g_y  = TAS * r
 * Pitch rate turns the flight path only after the incidence lag, so q is lagged in the pitch plane.
 * A scalar Kalman filter estimates TAS as a random walk, fusing both planes as measurements
 * with residual variances estimated online.
 */

#pragma once

#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <lib/mathlib/math/filter/LowPassFilter2p.hpp>
#include <matrix/math.hpp>

class KinematicAirspeed
{
public:
	/**
	 * @param timestamp_us sample time
	 * @param angular_velocity [rad/s] body frame
	 * @param specific_force [m/s^2] body frame, as measured by the accelerometer
	 * @param q_att attitude, body to NED
	 * @param in_fixed_wing_flight estimate only in fixed-wing flight, resets otherwise
	 */
	void update(uint64_t timestamp_us, const matrix::Vector3f &angular_velocity, const matrix::Vector3f &specific_force,
		    const matrix::Quatf &q_att, bool in_fixed_wing_flight);

	void reset();

	/** @return [m/s] true airspeed, NAN if not available */
	float getTrueAirspeed() const { return _true_airspeed; }

	/** @return [m/s] standard deviation of the true airspeed, NAN if not available */
	float getTrueAirspeedStd() const { return _true_airspeed_std; }

	static constexpr float kSampleFrequency = 10.f; ///< [Hz] expected update rate

private:
	// Tuned on a large log dataset of one airframe, against airspeed_validated where it agrees with the GNSS wind and scale estimate
	// TODO: expose as parameters or validate on other airframes
	static constexpr float kPitchCutoff = 0.8f; ///< [Hz] above this, gusts and the short period dominate f_z
	static constexpr float kYawCutoff = 0.1f; ///< [Hz] above this, sideslip and roll errors dominate f_y
	static constexpr float kIncidenceLag = 0.25f; ///< [s] lag of the flight path rate behind the pitch rate
	static constexpr float kAirspeedProcessNoise = 0.5f; ///< [m/s/sqrt(s)] random walk of TAS
	static constexpr float kInitialAirspeedStd = 100.f; ///< [m/s]
	static constexpr float kResidualTime = 10.f; ///< [s] time constant of the residual variance estimates
	static constexpr float kInitialPitchResidualStd = 0.3f; ///< [m/s^2]
	static constexpr float kInitialYawResidualStd = 0.1f; ///< [m/s^2]
	static constexpr float kWarmupTime = 10.f; ///< [s] no output until the filters and the residual variances have settled

	void resetFilters(const matrix::Vector3f &angular_velocity, const matrix::Vector3f &acceleration);

	/**
	 * Fuse accel = TAS * rate
	 * @param samples_per_independent the low-passed residuals are correlated, inflate their variance accordingly
	 * @param residual_var running estimate of the residual variance of this channel, updated
	 */
	void fuse(float rate, float accel, float samples_per_independent, float &residual_var);

	math::LowPassFilter2p<float> _pitch_rate_lpf{kSampleFrequency, kPitchCutoff};
	math::LowPassFilter2p<float> _accel_z_lpf{kSampleFrequency, kPitchCutoff};
	math::LowPassFilter2p<float> _yaw_rate_lpf{kSampleFrequency, kYawCutoff};
	math::LowPassFilter2p<float> _accel_y_lpf{kSampleFrequency, kYawCutoff};
	AlphaFilter<float> _pitch_rate_lagged{1.f / kSampleFrequency, kIncidenceLag};

	// Kalman filter state
	float _state{0.f}; ///< [m/s] TAS
	float _state_var{0.f}; ///< [(m/s)^2]
	float _pitch_residual_var{0.f}; ///< [(m/s^2)^2]
	float _yaw_residual_var{0.f}; ///< [(m/s^2)^2]

	uint64_t _time_start_us{0};
	uint64_t _time_last_update_us{0};
	bool _running{false};

	float _true_airspeed{NAN};
	float _true_airspeed_std{NAN};
};
