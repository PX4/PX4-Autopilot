/****************************************************************************
 *
 *   Copyright (c) 2018 PX4 Development Team. All rights reserved.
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
* @file FailureDetector.cpp
*
* @author Mathieu Bresciani	<brescianimathieu@gmail.com>
*
*/

#include "FailureDetector.hpp"
#include "../HealthAndArmingChecks/HealthAndArmingChecks.hpp"

using namespace time_literals;

FailureDetector::FailureDetector(ModuleParams *parent) :
	ModuleParams(parent)
{
}

bool FailureDetector::update(const vehicle_status_s &vehicle_status, const vehicle_control_mode_s &vehicle_control_mode,
			     const vehicle_land_detected_s &vehicle_land_detected)
{
	if (_failure_injection_config.update()) {
		_injected_motor_masks = failure_injection::process_motor(_failure_injection_config);
	}

	failure_detector_status_u status_prev = _failure_detector_status;
	const hrt_abstime now = hrt_absolute_time();

	// VTOL recovering from fixed-wing flight after switching to multicopter without back-transition, e.g. quad-chute
	const bool vtol_skipped_back_transition = checkVtolSkippedBackTransition(now);

	// Each check runs only when what it compares against is controlled, and is otherwise reset to start over.

	// Tilt against the attitude setpoint, or level without one: needs attitude control, e.g. not in Acro.
	if (_param_fd_tilt_error.get() > FLT_EPSILON && vehicle_control_mode.flag_control_attitude_enabled
	    && !vtol_skipped_back_transition) {
		updateAttitudeStatus(vehicle_status);

	} else {
		_tilt_failure_hysteresis.set_state_and_update(false, now);
		_failure_detector_status.flags.tilt = false;
	}

	// Rate against the rate setpoint, also in Acro. Not on the ground, where the vehicle is not expected to follow
	// e.g. stick input, and not in a VTOL transition, where blended actuation at changing airspeed tracks worse.
	if (_param_fd_rate_err.get() > FLT_EPSILON && vehicle_control_mode.flag_control_rates_enabled
	    && !vehicle_land_detected.landed && !vehicle_status.in_transition_mode && !vtol_skipped_back_transition) {
		updateRateTrackingStatus(vehicle_status);

	} else {
		_rate_failure_hysteresis.set_state_and_update(false, now);
		_rate_tracking_error = 0.f;
		_failure_detector_status.flags.rate = false;
	}

	// Altitude against the vertical position or velocity setpoint
	if (_param_fd_alt_loss.get() > FLT_EPSILON && vehicle_control_mode.flag_control_climb_rate_enabled
	    && vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) {
		updateAltitudeStatus();

	} else {
		_alt_loss_ref_z = NAN;
		_alt_loss_hysteresis.set_state_and_update(false, now);
		_failure_detector_status.flags.alt = false;
	}

	// External automatic trigger system: independent of any setpoint, so in all modes
	if (_param_fd_ext_ats_en.get()) {
		updateExternalAtsStatus();

	} else {
		_ext_ats_failure_hysteresis.set_state_and_update(false, now);
		_failure_detector_status.flags.ext = false;
	}

	if (_param_fd_imb_prop_thr.get() > 0) {
		updateImbalancedPropStatus();
	}

	return _failure_detector_status.value != status_prev.value;
}

void FailureDetector::publishStatus(bool esc_arm_status, uint16_t motor_failure_mask)
{
	const uint16_t injected_motor_failure_mask = _injected_motor_masks.failure_mask;

	failure_detector_status_s failure_detector_status{};
	failure_detector_status.fd_tilt = _failure_detector_status.flags.tilt;
	failure_detector_status.fd_alt = _failure_detector_status.flags.alt;
	failure_detector_status.fd_rate = _failure_detector_status.flags.rate;
	failure_detector_status.fd_ext = _failure_detector_status.flags.ext;
	failure_detector_status.fd_arm_escs = esc_arm_status || (motor_failure_mask != 0);
	failure_detector_status.fd_battery = _failure_detector_status.flags.battery;
	failure_detector_status.fd_imbalanced_prop = _failure_detector_status.flags.imbalanced_prop;
	failure_detector_status.fd_motor = (motor_failure_mask != 0) || (injected_motor_failure_mask != 0);
	failure_detector_status.rate_tracking_error = _rate_tracking_error;
	failure_detector_status.imbalanced_prop_metric = _imbalanced_prop_lpf.getState();
	failure_detector_status.motor_failure_mask = motor_failure_mask | injected_motor_failure_mask;
	failure_detector_status.motor_stop_mask = _injected_motor_masks.stop_mask;
	failure_detector_status.timestamp = hrt_absolute_time();
	_failure_detector_status_pub.publish(failure_detector_status);
}

bool FailureDetector::checkVtolSkippedBackTransition(hrt_abstime now)
{
	vtol_vehicle_status_s vtol_vehicle_status;

	if (_vtol_vehicle_status_sub.update(&vtol_vehicle_status)) {
		const bool from_fixed_wing = (_vtol_state_prev == vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW)
					     || (_vtol_state_prev == vtol_vehicle_status_s::VEHICLE_VTOL_STATE_TRANSITION_TO_FW);

		if (from_fixed_wing && (vtol_vehicle_status.vehicle_vtol_state == vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC)) {
			_vtol_skipped_back_transition_timestamp = vtol_vehicle_status.timestamp;
		}

		_vtol_state_prev = vtol_vehicle_status.vehicle_vtol_state;
	}

	return (_vtol_skipped_back_transition_timestamp != 0) && (now < _vtol_skipped_back_transition_timestamp + 5_s);
}

void FailureDetector::updateAttitudeStatus(const vehicle_status_s &vehicle_status)
{
	vehicle_attitude_s attitude;

	if (_vehicle_attitude_sub.update(&attitude)) {

		matrix::Quatf q(attitude.q);

		if (vehicle_status.is_vtol_tailsitter && !vehicle_status.in_transition_mode
		    && vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) {
			// tailsitter FW attitude setpoints are in the FW frame, rotated by 90° around pitch
			q = q * matrix::Quatf(matrix::Eulerf(0.f, M_PI_2_F, 0.f));
		}

		vehicle_attitude_setpoint_s attitude_setpoint{};
		_vehicle_attitude_setpoint_sub.copy(&attitude_setpoint);
		// level unless there is a recent attitude setpoint, e.g. on rovers
		matrix::Vector3f z_setpoint(0.f, 0.f, 1.f);

		if (attitude.timestamp < attitude_setpoint.timestamp + 500_ms) {
			z_setpoint = matrix::Quatf(attitude_setpoint.q_d).dcm_z();
		}

		const float max_tilt_error_deg = _param_fd_tilt_error.get();
		const float tilt_error = acosf(math::constrain(q.dcm_z().dot(z_setpoint), -1.f, 1.f));
		const bool tilt_status = tilt_error > math::radians(max_tilt_error_deg);

		_tilt_failure_hysteresis.set_hysteresis_time_from(false, (hrt_abstime)(1_s * _param_fd_tilt_error_t.get()));
		_tilt_failure_hysteresis.set_state_and_update(tilt_status, attitude.timestamp);
		_failure_detector_status.flags.tilt = _tilt_failure_hysteresis.get_state();
	}
}

// True for 5 s after a VTOL switched to multicopter without back-transition, i.e. a quad-chute or an aborted
// front transition, while it recovers from fixed-wing flight with a large tilt error
void FailureDetector::updateRateTrackingStatus(const vehicle_status_s &vehicle_status)
{
	vehicle_angular_velocity_s angular_velocity;

	if (_vehicle_angular_velocity_sub.update(&angular_velocity)) {
		const hrt_abstime now = hrt_absolute_time();
		vehicle_rates_setpoint_s rates_setpoint{};
		_vehicle_rates_setpoint_sub.copy(&rates_setpoint);

		// roll and pitch only: yaw has the least control authority and is given up first, e.g. after a motor failure
		const matrix::Vector3f rate_error = matrix::Vector3f(rates_setpoint.roll, rates_setpoint.pitch, rates_setpoint.yaw)
						    - matrix::Vector3f(angular_velocity.xyz);

		if (vehicle_status.is_vtol_tailsitter && vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) {
			// both are in the multicopter frame, rotated by 90° around pitch: fixed-wing roll is multicopter yaw
			_rate_tracking_error = matrix::Vector2f(rate_error(1), rate_error(2)).norm();

		} else {
			_rate_tracking_error = matrix::Vector2f(rate_error(0), rate_error(1)).norm();
		}

		const bool setpoint_fresh = now < rates_setpoint.timestamp + 100_ms;
		const bool rate_failure = setpoint_fresh && PX4_ISFINITE(_rate_tracking_error)
					  && (_rate_tracking_error > math::radians(_param_fd_rate_err.get()));

		_rate_failure_hysteresis.set_hysteresis_time_from(false, (hrt_abstime)(1_s * _param_fd_rate_err_t.get()));
		_rate_failure_hysteresis.set_state_and_update(rate_failure, now);
	}

	_failure_detector_status.flags.rate = _rate_failure_hysteresis.get_state();
}

void FailureDetector::updateAltitudeStatus()
{
	vehicle_local_position_s lpos{};
	vehicle_local_position_setpoint_s lpos_sp{};
	_vehicle_local_position_sub.copy(&lpos);
	_vehicle_local_position_setpoint_sub.copy(&lpos_sp);

	// Adjust reference on EKF z reset to avoid false triggers
	if (lpos.z_reset_counter != _alt_loss_z_reset_counter) {
		if (PX4_ISFINITE(_alt_loss_ref_z)) {
			_alt_loss_ref_z += lpos.delta_z;
		}

		_alt_loss_z_reset_counter = lpos.z_reset_counter;
	}

	const hrt_abstime now = hrt_absolute_time();

	const float dt = (_alt_loss_timestamp_prev > 0 && lpos.timestamp > _alt_loss_timestamp_prev)
			 ? math::min((lpos.timestamp - _alt_loss_timestamp_prev) * 1e-6f, 1.f) : 0.f;
	_alt_loss_timestamp_prev = lpos.timestamp;

	// A commanded descent lowers the reference with a margin on the descent rate, so a small velocity tracking
	// error does not accumulate into a trigger over a long descent.
	// A stale setpoint must not keep lowering the reference, as that could mask a real altitude loss.
	const bool setpoint_fresh = lpos.timestamp < lpos_sp.timestamp + kAltLossSetpointTimeout;
	const float commanded_descent_rate = (setpoint_fresh && PX4_ISFINITE(lpos_sp.vz) && lpos_sp.vz > 0.f)
					     ? lpos_sp.vz + kAltLossDescentRateMargin : 0.f;

	bool reference_valid = false;

	if (PX4_ISFINITE(lpos_sp.z)) {
		if (lpos.z > lpos_sp.z
		    || (lpos.v_z_valid && lpos.vz > commanded_descent_rate)) {
			// Ratcheting NED-z reference: tracks the highest altitude reached while below setpoint, or while
			// falling faster than allowed.
			if (!PX4_ISFINITE(_alt_loss_ref_z)) {
				_alt_loss_ref_z = lpos.z;
			}

			// The setpoint must not drag the reference down, emergency braking keeps it on the vehicle
			_alt_loss_ref_z = math::min(_alt_loss_ref_z + commanded_descent_rate * dt, lpos.z);
			reference_valid = true;
		}

	} else if (PX4_ISFINITE(lpos_sp.vz)) {
		// No height target (e.g. pilot moving the throttle stick): the reference remembers the highest
		// altitude reached and only moves down at the commanded descent rate, so a climb or hold command
		// keeps it fixed.
		if (!PX4_ISFINITE(_alt_loss_ref_z)) {
			_alt_loss_ref_z = lpos.z;
		}

		_alt_loss_ref_z = math::min(_alt_loss_ref_z + commanded_descent_rate * dt, lpos.z);
		reference_valid = true;
	}

	if (reference_valid) {
		const bool is_below_threshold = (lpos.z - _alt_loss_ref_z) > _param_fd_alt_loss.get();
		_alt_loss_hysteresis.set_hysteresis_time_from(false, (hrt_abstime)(1_s * _param_fd_alt_loss_t.get()));
		_alt_loss_hysteresis.set_state_and_update(is_below_threshold, now);

	} else {
		_alt_loss_ref_z = NAN;
		_alt_loss_hysteresis.set_state_and_update(false, now);
	}

	_failure_detector_status.flags.alt = _alt_loss_hysteresis.get_state();
}

void FailureDetector::updateExternalAtsStatus()
{
	pwm_input_s pwm_input;

	if (_pwm_input_sub.update(&pwm_input)) {

		uint32_t pulse_width = pwm_input.pulse_width;
		bool ats_trigger_status = (pulse_width >= (uint32_t)_param_fd_ext_ats_trig.get()) && (pulse_width < 3_ms);

		// Update hysteresis
		_ext_ats_failure_hysteresis.set_hysteresis_time_from(false, 100_ms); // 5 consecutive pulses at 50hz
		_ext_ats_failure_hysteresis.set_state_and_update(ats_trigger_status, hrt_absolute_time());

		_failure_detector_status.flags.ext = _ext_ats_failure_hysteresis.get_state();
	}
}


void FailureDetector::updateImbalancedPropStatus()
{

	if (_sensor_selection_sub.updated()) {
		sensor_selection_s selection;

		if (_sensor_selection_sub.copy(&selection)) {
			_selected_accel_device_id = selection.accel_device_id;
		}
	}

	const bool updated = _vehicle_imu_status_sub.updated(); // save before doing a copy

	// Find the imu_status instance corresponding to the selected accelerometer
	vehicle_imu_status_s imu_status{};
	_vehicle_imu_status_sub.copy(&imu_status);

	if (imu_status.accel_device_id != _selected_accel_device_id) {

		for (unsigned i = 0; i < ORB_MULTI_MAX_INSTANCES; i++) {
			if (!_vehicle_imu_status_sub.ChangeInstance(i)) {
				continue;
			}

			if (_vehicle_imu_status_sub.copy(&imu_status)
			    && (imu_status.accel_device_id == _selected_accel_device_id)) {
				// instance found
				break;
			}
		}
	}

	if (updated) {

		if (_vehicle_imu_status_sub.copy(&imu_status)) {

			if ((imu_status.accel_device_id != 0)
			    && (imu_status.accel_device_id == _selected_accel_device_id)) {
				const hrt_abstime dt_us = math::constrain(imu_status.timestamp - _imu_status_timestamp_prev, 10_ms, 1_s);
				_imu_status_timestamp_prev = imu_status.timestamp;

				_imbalanced_prop_lpf.setParameters(dt_us, _imbalanced_prop_lpf_time_constant);

				const float std_x = sqrtf(math::max(imu_status.var_accel[0], 0.f));
				const float std_y = sqrtf(math::max(imu_status.var_accel[1], 0.f));
				const float std_z = sqrtf(math::max(imu_status.var_accel[2], 0.f));

				// Note: the metric is done using standard deviations instead of variances to be linear
				const float metric = (std_x + std_y) / 2.f - std_z;
				const float metric_lpf = _imbalanced_prop_lpf.update(metric);

				const bool is_imbalanced = metric_lpf > _param_fd_imb_prop_thr.get();
				_failure_detector_status.flags.imbalanced_prop = is_imbalanced;
			}
		}
	}
}
