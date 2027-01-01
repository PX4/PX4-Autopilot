/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the disclaimer following this.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the disclaimer in the
 *    accompanying documentation.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT HOLDERS OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, LOSS OF USE, DATA, OR PROFITS, OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER
 * IN AN ACTION OF CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
 * NEGLIGENCE) OR OTHERWISE, ARISING IN ANY WAY OUT OF THE USE OF THIS
 * SOFTWARE OR ANY REPRODUCTION OF the SOFTWARE.
 *
 ****************************************************************************/

/**
 * @file wheel_encoders_control.cpp
 * Control functions for EKF wheel encoder fusion
 */

#include "../../ekf.h"
#include <mathlib/mathlib.h>
#include <ekf_derivation/generated/compute_wheel_vel_innov_var_and_h.h>

void Ekf::controlWheelEncoderFusion(const imuSample &imu_delayed)
{
	_fc.wheel.available = (_params.ekf2_wheel_ctrl != 0);

	if (!_wheel_encoder_buffer || !_fc.wheel.intended()) {
		stopWheelEncoderFusion();
		return;
	}

	wheelEncoderSample sample_delayed{};
	const bool wheel_data_ready = _wheel_encoder_buffer->pop_first_older_than(
					      imu_delayed.time_us, &sample_delayed);

	bool force_reset = false;

	if (wheel_data_ready) {
		force_reset = true;
		fuseWheelEncoders(sample_delayed, imu_delayed, force_reset);
		_time_last_wheel_ready = sample_delayed.time_us;

	} else {
		if (_time_last_wheel_ready != 0 && ((imu_delayed.time_us - _time_last_wheel_ready) > (uint64_t)10e6)) {
			ECL_INFO("Wheel enc: no data ready. IMU: %llu, Newest: %llu",
				 (unsigned long long)imu_delayed.time_us,
				 (unsigned long long)_wheel_encoder_buffer->get_newest().time_us);

		}
	}

	if (_control_status.flags.fuse_wheel
	    && isTimedOut(_aid_src_wheel_encoders.time_last_fuse, _params.reset_timeout_max)) {

		if (force_reset) {
			ECL_WARN("Wheel Encoder fusion timeout, resetting");
			resetVelocityToWheelEnc(_aid_src_wheel_encoders);

		} else {
			stopWheelEncoderFusion();

		}

	}
}

void Ekf::resetVelocityToWheelEnc(estimator_aid_source2d_s &aid_src)
{
	_information_events.flags.reset_vel_to_wheel = true;

	// Rotate body frame velocity (X, Y) to NED frame
	Vector3f vel_body(aid_src.observation[0], aid_src.observation[1], 0.0f);
	Vector3f vel_ned = _R_to_earth * vel_body;

	resetVelocityTo2D(Vector2f(vel_ned(0), vel_ned(1)), Vector2f(aid_src.observation_variance));

	resetAidSourceStatusZeroInnovation(aid_src);
}


void Ekf::fuseWheelEncoders(const wheelEncoderSample &sample, const imuSample &imu, const bool force_reset)
{
	// Input sample.delta_sr/sl are now linear velocities in m/s
	const float v_body_x = (sample.delta_sr + sample.delta_sl) / 2.0f;
	const float v_body_y = 0.0f; // Differential drive assumes no lateral slip
	const Vector2f meas_vel_body(v_body_x, v_body_y);

	// Compute rotational component of IMU velocity
	const Vector3f axle_to_imu = _params.imu_pos_body - _params.axle_pos_body;
	const Vector3f angular_rate = imu.delta_ang / imu.delta_ang_dt;
	const Vector3f angular_velocity = angular_rate - _state.gyro_bias;
	const Vector3f rotational_velocity = angular_velocity % axle_to_imu;

	// Predict velocity at the axle, where the no-lateral-slip constraint applies.
	const Vector3f vel_body_3d = _R_to_earth.transpose() * _state.vel - rotational_velocity;
	const Vector2f pred_vel(vel_body_3d(0), vel_body_3d(1));

	const Vector2f innovation = pred_vel - meas_vel_body;

	float R_val = fmaxf(sqrt(_params.ekf2_wheel_noise), 1e-3f);

	// Artificially inflate the variance if we are stationary/turning
	if (v_body_x < 0.1f) {
		const float noise_scale = 1.f / (v_body_x + 0.00001f);
		R_val = fmaxf(_params.ekf2_wheel_noise, 1e-3f * noise_scale);
	}

	const Vector2f R(R_val, R_val);

	matrix::Vector2f innov_var;
	VectorState Hx, Hy;

	// Linearisation point for both axes (same approach as gravity_fusion.cpp)
	sym::ComputeWheelVelInnovVarAndH(_state.vector(), P, R, angular_rate, axle_to_imu, &innov_var, &Hx, &Hy);
	updateAidSourceStatus(_aid_src_wheel_encoders,
			      sample.time_us,
			      meas_vel_body,
			      R,
			      innovation,
			      innov_var,
			      _params.ekf2_wheel_gate);

	if (_aid_src_wheel_encoders.innovation_rejected) {
		return;
	}

	// Fuse Vx: innovation, variance and H were computed above at the prior state
	VectorState Kx = computeKalmanGain(Hx, _aid_src_wheel_encoders.innovation_variance[0]);
	measurementUpdate(Kx, Hx, R(0), _aid_src_wheel_encoders.innovation[0]);
	// Fuse Vy: the Vx update changed P and the state (velocity, yaw, gyro bias), so recompute
	// the innovation variance with the updated P (H linearised at the same prior state) ...
	sym::ComputeWheelVelInnovVarAndH(_state.vector(), P, R, angular_rate, axle_to_imu, &innov_var, &Hx, &Hy);
	_aid_src_wheel_encoders.innovation_variance[1] = innov_var(1);
	// ... and the innovation from the updated state. _R_to_earth is only refreshed once per
	// EKF step, so rotate with the updated quaternion directly.
	const Vector3f rotational_velocity_upd = (angular_rate - _state.gyro_bias) % axle_to_imu;
	const Vector3f vel_body_upd = _state.quat_nominal.rotateVectorInverse(_state.vel) - rotational_velocity_upd;
	_aid_src_wheel_encoders.innovation[1] = vel_body_upd(1) - meas_vel_body(1);
	VectorState Ky = computeKalmanGain(Hy, _aid_src_wheel_encoders.innovation_variance[1]);
	measurementUpdate(Ky, Hy, R(1), _aid_src_wheel_encoders.innovation[1]);

	_aid_src_wheel_encoders.fused = true;
	_aid_src_wheel_encoders.time_last_fuse = _time_delayed_us;
	_time_last_hor_vel_fuse = _time_delayed_us;

	if (!_control_status.flags.fuse_wheel) {
		ECL_INFO("starting wheel encoder fusion");
		_control_status.flags.fuse_wheel = true;
	}
}
void Ekf::stopWheelEncoderFusion()
{
	_control_status.flags.fuse_wheel = false;
}
