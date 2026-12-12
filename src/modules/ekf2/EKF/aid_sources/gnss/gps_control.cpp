/****************************************************************************
 *
 *   Copyright (c) 2021-2022 PX4 Development Team. All rights reserved.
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
 * @file gps_control.cpp
 * Control functions for ekf GNSS fusion
 */

#include "ekf.h"
#include <mathlib/mathlib.h>

// Floor on the step the detector compensates, for when EKF2_GPS_P_NOISE * EKF2_GPS_P_GATE is tiny (m)
static constexpr float kGnssMinCompensatedStep{0.05f};

// Floor on the speed accuracy the detector scales its gate with, a receiver is free to report zero (m/s)
static constexpr float kGnssStepMinAccuracy{0.01f};

// Change in a solution's error from one sample to the next without a step (m). It is a few centimetres
// whatever accuracy the receiver reports, which describes the absolute error and widens to metres
// exactly at the fix changes that step
static constexpr float kGnssStepPosNoise{0.03f};
static constexpr float kGnssStepHgtNoise{0.05f};

// Error in the time between two GNSS samples (s), the vehicle moves by its speed times it
static constexpr float kGnssStepTimingNoise{0.01f};

// Time the reported accuracy must stay within its limit before a hold ends, so that an accuracy
// hovering at the limit does not stop and restart fusion on every sample (us)
static constexpr uint64_t kGnssAccuracyResumeTime_us{1'000'000};

// Jerk the step detector tolerates between two GNSS samples without calling it a step (m/s^3). The
// trapezoidal rule cannot see jerk within an interval and that error grows with its cube, so carrying
// it as noise is what makes the test rate aware: negligible at 5 Hz, it widens the gate to a few
// metres at 1 Hz, where two velocity samples no longer describe the motion between them.
static constexpr float kGnssStepJerkAllowance{10.f};

void Ekf::controlGpsFusion(const imuSample &imu_delayed)
{
	_fc.gps.available = (_params.ekf2_gps_ctrl != 0);

#if defined(CONFIG_EKF2_GNSS_YAW)
	controlGnssYawFusion(imu_delayed);
#endif // CONFIG_EKF2_GNSS_YAW

	if (!_gps_buffer) {
		stopGnssFusion();
		return;
	}

	if (!gyro_bias_inhibited()) {
		_yawEstimator.setGyroBias(getGyroBias(), _control_status.flags.vehicle_at_rest);
	}

	_yawEstimator.predict(imu_delayed.delta_ang, imu_delayed.delta_ang_dt,
			      imu_delayed.delta_vel, imu_delayed.delta_vel_dt,
			      (_control_status.flags.in_air && !_control_status.flags.vehicle_at_rest));

	if (!_fc.gps.intended()) {
		stopGnssFusion();
		return;
	}

	_gps_intermittent = !isNewestSampleRecent(_time_last_gps_buffer_push, 2 * GNSS_MAX_INTERVAL);

	// check for arrival of new sensor data at the fusion time horizon
	_gps_data_ready = _gps_buffer->pop_first_older_than(imu_delayed.time_us, &_gps_sample_delayed);

	if (_gps_data_ready) {
		const gnssSample &gnss_sample = _gps_sample_delayed;

		// The sensors module stamps each sample with its check result
		_gnss_usable = gnss_sample.usable;

		if (gnss_sample.usable && !_gnss_checks_passed_reported) {
			// First time checks are passing, latching.
			_information_events.flags.gps_checks_passed = true;
			_gnss_checks_passed_reported = true;
		}

		// Each axis of the velocity state is constrained to EKF2_VEL_LIM, so a sample beyond it cannot be fused
		const bool vel_within_limit = gnss_sample.vel.isAllFinite()
					      && (gnss_sample.vel.abs().max() <= _params.ekf2_vel_lim);

		if (gnss_sample.usable && vel_within_limit) {
			_time_last_gnss_sample_accepted_us = _time_delayed_us;
			updateGnssAccuracyHold(gnss_sample);

		} else {
			// Skip this sample
			_gps_data_ready = false;

			const bool using_gnss = _control_status.flags.gnss_vel || _control_status.flags.gnss_pos
						|| _control_status.flags.gps_hgt;
			const bool gnss_sample_accepted_timeout = isTimedOut(_time_last_gnss_sample_accepted_us, _params.reset_timeout_max);

			if (using_gnss && gnss_sample_accepted_timeout) {
				stopGnssFusion();

				if (gnss_sample.usable) {
					ECL_WARN("GNSS velocity above limit - stopping use");

				} else {
					ECL_WARN("GNSS quality poor - stopping use");
				}
			}
		}

		// must run before the aid sources, it updates the offsets they subtract
		controlGnssPositionStep(gnss_sample);

		updateGnssPos(gnss_sample, _aid_src_gnss_pos);
		updateGnssVel(imu_delayed, gnss_sample, _aid_src_gnss_vel);

	} else if (_control_status.flags.gnss_vel || _control_status.flags.gnss_pos) {
		if (!isNewestSampleRecent(_time_last_gps_buffer_push, _params.reset_timeout_max)) {
			stopGnssFusion();
			ECL_WARN("GNSS data stopped");
		}
	}

	if (_gps_data_ready) {
		controlGnssYawEstimator(_aid_src_gnss_vel);

		bool do_vel_pos_reset = false;

		if (!_control_status.flags.gnss_fault && _control_status.flags.in_air && isYawFailure()) {
			const bool velocity_fusion_failure =  _aid_src_gnss_vel.innovation_rejected
							      && isTimedOut(_time_last_hor_vel_fuse, _params.EKFGSF_reset_delay)
							      && (_time_last_hor_vel_fuse > _time_last_on_ground_us);

			const bool position_fusion_failure =  _aid_src_gnss_pos.innovation_rejected
							      && isTimedOut(_time_last_hor_pos_fuse, _params.EKFGSF_reset_delay)
							      && (_time_last_hor_pos_fuse > _time_last_on_ground_us);

			if ((_control_status.flags.gnss_vel && velocity_fusion_failure)
			    || (_control_status.flags.gnss_pos && position_fusion_failure)) {
				do_vel_pos_reset = tryYawEmergencyReset();
			}
		}

		controlGnssVelFusion(_aid_src_gnss_vel, do_vel_pos_reset);
		controlGnssPosFusion(_aid_src_gnss_pos, do_vel_pos_reset);
	}
}

void Ekf::controlGnssVelFusion(estimator_aid_source3d_s &aid_src, const bool force_reset)
{
	const bool continuing_conditions_passing = (_params.ekf2_gps_ctrl & static_cast<int32_t>(GnssCtrl::VEL))
			&& _control_status.flags.tilt_align
			&& _control_status.flags.yaw_align
			&& !_control_status.flags.gnss_fault
			&& !_control_status.flags.gnss_hgt_fault;
	const bool starting_conditions_passing = continuing_conditions_passing;

	if (_control_status.flags.gnss_vel) {
		if (continuing_conditions_passing) {
			fuseVelocity(aid_src);

			const bool fusion_timeout = isTimedOut(aid_src.time_last_fuse, _params.reset_timeout_max);

			if (fusion_timeout || force_reset) {
				if (isGnssVelResetAllowed() || force_reset) {
					ECL_WARN("GNSS fusion timeout, resetting");
					resetVelocityToGnss(aid_src);

				} else {
					stopGnssVelFusion();
				}
			}

		} else {
			stopGnssVelFusion();
		}

	} else {
		if (starting_conditions_passing) {
			bool fused = false;

			const bool do_reset = force_reset || !_control_status_prev.flags.yaw_align;

			// Start fusing the data without reset if possible to avoid disturbing the filter
			if (!do_reset && aid_src.test_ratio[0] < 1.f && aid_src.test_ratio[1] < 1.f) {
				fused = fuseVelocity(aid_src);
			}

			bool reset = false;

			if (!fused && (isGnssVelResetAllowed() || force_reset)) {
				resetVelocityToGnss(aid_src);
				reset = true;
			}

			if (fused || reset) {
				ECL_INFO("starting GNSS velocity fusion");
				_information_events.flags.starting_gps_fusion = true;
				_control_status.flags.gnss_vel = true;
			}
		}
	}
}

void Ekf::controlGnssPosFusion(estimator_aid_source2d_s &aid_src, const bool force_reset)
{
	const bool gnss_pos_enabled = (_params.ekf2_gps_ctrl & static_cast<int32_t>(GnssCtrl::HPOS));

	const bool continuing_conditions_passing = gnss_pos_enabled
			&& _control_status.flags.tilt_align
			&& _control_status.flags.yaw_align
			&& !_control_status.flags.gnss_hgt_fault;
	const bool starting_conditions_passing = continuing_conditions_passing;

	// The new receiver can report a position offset from the previous one (different correction source)
	const bool receiver_changed = (_gps_sample_delayed.selection_count != _gnss_pos_selection_count);
	_gnss_pos_selection_count = _gps_sample_delayed.selection_count;

	if (_control_status.flags.gnss_pos) {
		if (continuing_conditions_passing && receiver_changed) {
			if (isGnssPosResetAllowed()) {
				ECL_INFO("GNSS receiver changed, resetting position");
				resetHorizontalPositionToGnss(aid_src);

			} else {
				// Another source constrains the position: restart once the new receiver is consistent with it
				ECL_WARN("GNSS receiver changed, restarting position fusion");
				stopGnssPosFusion();
			}

		} else if (continuing_conditions_passing && _gnss_pos_accuracy_hold) {
			ECL_INFO("GNSS horizontal accuracy too poor, stopping position fusion");
			stopGnssPosFusion();
			_gnss_pos_stopped_for_accuracy = true;

			// the resumption sets the offset from the state, or uses the raw solution once the hold expires
			_gnss_pos_offset.setZero();

		} else if (continuing_conditions_passing) {
			// skipping the sample a step was latched on keeps the aiding timeout running, so a
			// receiver that keeps stepping is not followed indefinitely
			if (!_gnss_step_skip_pos_fusion) {
				fuseHorizontalPosition(aid_src);
			}

			const bool fusion_timeout = isTimedOut(aid_src.time_last_fuse, _params.reset_timeout_max);

			if (fusion_timeout || force_reset) {
				if (isGnssPosResetAllowed()) {
					ECL_WARN("GNSS fusion timeout, resetting");
					resetHorizontalPositionToGnss(aid_src);

				} else {
					stopGnssPosFusion();
					_control_status.flags.gnss_fault = true;
				}
			}

		} else {
			stopGnssPosFusion();
		}

	} else {
		if (starting_conditions_passing && !_gnss_pos_accuracy_hold) {
			bool fused = false;

			const bool do_reset = force_reset || !_control_status_prev.flags.yaw_align;

			// Start fusing the data without reset if possible to avoid disturbing the filter
			if (_local_origin_lat_lon.isInitialized()
			    && !do_reset
			    && aid_src.test_ratio[0] < 1.f && aid_src.test_ratio[1] < 1.f) {
				fused = fuseHorizontalPosition(aid_src);
			}

			bool reset = false;

			if ((!fused && isGnssPosResetAllowed()) || !_local_origin_lat_lon.isInitialized()) {
				resetHorizontalPositionToGnss(aid_src);
				reset = true;
			}

			if (fused || reset) {
				ECL_INFO("starting GNSS position fusion");
				_information_events.flags.starting_gps_fusion = true;
				_control_status.flags.gnss_pos = true;
				_control_status.flags.gnss_fault = false;
				_gnss_pos_stopped_for_accuracy = false;
			}

		} else if (gnss_pos_enabled && !_local_origin_lat_lon.isInitialized()) {
			resetHorizontalPositionToGnss(aid_src);
		}
	}
}

bool Ekf::isGnssVelResetAllowed() const
{
	if (_control_status.flags.gnss_fault) {
		return false;
	}

	bool allowed = true;

	switch (static_cast<GnssMode>(_params.ekf2_gps_mode)) {
	case GnssMode::kAuto:
		if (isOtherSourceOfHorizontalVelocityAidingThan(_control_status.flags.gnss_vel)
		    && !_control_status.flags.wind_dead_reckoning) {
			allowed = false;
		}

		break;

	case GnssMode::kDeadReckoning:
		if (isOtherSourceOfHorizontalAidingThan(_control_status.flags.gnss_vel)) {
			allowed = false;
		}

		break;
	}

	return allowed;
}

bool Ekf::isGnssPosResetAllowed() const
{
	if (_control_status.flags.gnss_fault) {
		return false;
	}

	bool allowed = true;

	switch (static_cast<GnssMode>(_params.ekf2_gps_mode)) {
	case GnssMode::kAuto:
		if (isOtherSourceOfHorizontalPositionAidingThan(_control_status.flags.gnss_pos)) {
			allowed = false;
		}

		break;

	case GnssMode::kDeadReckoning:
		if (isOtherSourceOfHorizontalAidingThan(_control_status.flags.gnss_pos)) {
			allowed = false;
		}

		break;
	}

	return allowed;
}

void Ekf::updateGnssVel(const imuSample &imu_sample, const gnssSample &gnss_sample, estimator_aid_source3d_s &aid_src)
{
	// correct velocity for offset relative to IMU
	const Vector3f pos_offset_body = gnss_sample.pos_body - _params.imu_pos_body;

	const Vector3f angular_velocity = imu_sample.delta_ang / imu_sample.delta_ang_dt - _state.gyro_bias;
	const Vector3f vel_offset_body = angular_velocity % pos_offset_body;
	const Vector3f vel_offset_earth = _R_to_earth * vel_offset_body;
	const Vector3f velocity = gnss_sample.vel - vel_offset_earth;

	const float vel_var = sq(math::max(gnss_sample.sacc, _params.ekf2_gps_v_noise, 0.01f));
	const Vector3f vel_obs_var(vel_var, vel_var, vel_var * sq(1.5f));

	const float innovation_gate = math::max(_params.ekf2_gps_v_gate, 1.f);

	updateAidSourceStatus(aid_src,
			      gnss_sample.time_us,                  // sample timestamp
			      velocity,                             // observation
			      vel_obs_var,                          // observation variance
			      _state.vel - velocity,                // innovation
			      getVelocityVariance() + vel_obs_var,  // innovation variance
			      innovation_gate);                     // innovation gate

	// vz special case if there is bad vertical acceleration data, then don't reject measurement if the GNSS speed accuracy
	// passes the strict check, but limit innovation to prevent spikes that could destabilise the filter
	bool bad_acc_vz_rejected = _fault_status.flags.bad_acc_vertical
				   && (aid_src.test_ratio[2] > 1.f)                                   // vz rejected
				   && (aid_src.test_ratio[0] < 1.f) && (aid_src.test_ratio[1] < 1.f); // vx & vy accepted

	if (bad_acc_vz_rejected
	    && gnss_sample.sacc_passes_strict
	   ) {
		const float innov_limit = innovation_gate * sqrtf(aid_src.innovation_variance[2]);
		aid_src.innovation[2] = math::constrain(aid_src.innovation[2], -innov_limit, innov_limit);
		aid_src.innovation_rejected = false;
	}
}

void Ekf::updateGnssPos(const gnssSample &gnss_sample, estimator_aid_source2d_s &aid_src)
{
	// correct position and height for offset relative to IMU
	const Vector3f pos_offset_body = gnss_sample.pos_body - _params.imu_pos_body;
	const Vector3f pos_offset_earth = Vector3f(_R_to_earth * pos_offset_body);
	const LatLonAlt measurement(gnss_sample.lat, gnss_sample.lon, gnss_sample.alt);
	LatLonAlt measurement_corrected = measurement + (-pos_offset_earth);
	measurement_corrected += Vector2f(-_gnss_pos_offset);
	const Vector2f innovation = (_gpos - measurement_corrected).xy();

	// relax the upper observation noise limit which prevents bad GPS perturbing the position estimate
	float pos_noise = math::max(gnss_sample.hacc, _params.ekf2_gps_p_noise);

	if (!isOtherSourceOfHorizontalAidingThan(_control_status.flags.gnss_pos)) {
		// if we are not using another source of aiding, then we are reliant on the GNSS
		// observations to constrain attitude errors and must limit the observation noise value.
		if (pos_noise > _params.ekf2_noaid_noise) {
			pos_noise = _params.ekf2_noaid_noise;
		}
	}

	const float pos_var = math::max(sq(pos_noise), sq(0.01f));
	const Vector2f pos_obs_var(pos_var, pos_var);
	const matrix::Vector2d observation(measurement_corrected.latitude_deg(), measurement_corrected.longitude_deg());

	updateAidSourceStatus(aid_src,
			      gnss_sample.time_us,                                    // sample timestamp
			      observation,                                            // observation
			      pos_obs_var,                                            // observation variance
			      innovation,                                             // innovation
			      Vector2f(getStateVariance<State::pos>()) + pos_obs_var, // innovation variance
			      math::max(_params.ekf2_gps_p_gate, 1.f));            // innovation gate
}

void Ekf::controlGnssYawEstimator(estimator_aid_source3d_s &aid_src_vel)
{
	// update yaw estimator velocity (basic sanity check on GNSS velocity data)
	const float vel_var = aid_src_vel.observation_variance[0];
	const float vel_accuracy = sqrtf(vel_var);
	const Vector2f vel_xy(aid_src_vel.observation);

	if ((vel_var > 0.f)
	    && _gps_sample_delayed.sacc_passes_strict
	    && vel_xy.isAllFinite()) {

		_yawEstimator.fuseVelocity(vel_xy, vel_accuracy, _control_status.flags.in_air);

		if (_yawEstimator.isActive()) {
			if (_time_yaw_estimator_activated_us == 0) {
				_time_yaw_estimator_activated_us = _time_delayed_us;
				_yaw_estimator_restarted_in_air = _control_status.flags.in_air
								  && _yaw_estimator_was_active_in_air;
			}

			if (_control_status.flags.in_air) {
				_yaw_estimator_was_active_in_air = true;
			}

		} else {
			_time_yaw_estimator_activated_us = 0;
		}

		if (!_control_status.flags.in_air) {
			_yaw_estimator_was_active_in_air = false;
			_yaw_estimator_restarted_in_air = false;
		}

		// Try to align yaw using estimate if available
		if (((_params.ekf2_gps_ctrl & static_cast<int32_t>(GnssCtrl::VEL))
		     || (_params.ekf2_gps_ctrl & static_cast<int32_t>(GnssCtrl::HPOS)))
		    && !_control_status.flags.yaw_align
		    && _control_status.flags.tilt_align) {
			if (resetYawToEKFGSF()) {
				ECL_INFO("GPS yaw aligned using IMU");
			}
		}
	}
}

bool Ekf::tryYawEmergencyReset()
{
	bool success = false;

	/* A rapid reset to the yaw emergency estimate is performed if horizontal velocity innovation checks continuously
	 * fails while the difference between the yaw emergency estimator and the yaw estimate is large.
	 * This enables recovery from a bad yaw estimate. A reset is not performed if the fault condition was
	 * present before flight to prevent triggering due to GPS glitches or other sensor errors.
	 */
	if (resetYawToEKFGSF()) {
		ECL_WARN("GPS emergency yaw reset");

		// in-flight yaw rescue is a signal that gyro_bias_z could be wrong
		// bump its variance so new observations will correct it faster
		resetGyroBiasZCov();

		if (_control_status.flags.mag_hdg || _control_status.flags.mag_3D) {
			// stop using the magnetometer in the main EKF otherwise its fusion could drag the yaw around
			// and cause another navigation failure
			_control_status.flags.mag_fault = true;
		}

#if defined(CONFIG_EKF2_GNSS_YAW)

		if (_control_status.flags.gnss_yaw) {
			_control_status.flags.gnss_yaw_fault = true;
		}

#endif // CONFIG_EKF2_GNSS_YAW

#if defined(CONFIG_EKF2_EXTERNAL_VISION)

		if (_control_status.flags.ev_yaw) {
			_control_status.flags.ev_yaw_fault = true;
		}

#endif // CONFIG_EKF2_EXTERNAL_VISION

		success = true;
	}

	return success;
}

void Ekf::resetVelocityToGnss(estimator_aid_source3d_s &aid_src)
{
	_information_events.flags.reset_vel_to_gps = true;
	resetVelocityTo(Vector3f(aid_src.observation), Vector3f(aid_src.observation_variance));

	resetAidSourceStatusZeroInnovation(aid_src);
}

void Ekf::resetHorizontalPositionToGnss(estimator_aid_source2d_s &aid_src)
{
	_information_events.flags.reset_pos_to_gps = true;
	resetLatLonTo(aid_src.observation[0], aid_src.observation[1],
		      aid_src.observation_variance[0] +
		      aid_src.observation_variance[1]);

	resetAidSourceStatusZeroInnovation(aid_src);
}

void Ekf::stopGnssFusion()
{
	stopGnssVelFusion();
	stopGnssPosFusion();
	stopGpsHgtFusion();

	// a new acquisition must not be compared against a sample from before the outage, nor carry an
	// offset or be anchored to a state that dead reckoned through it
	_gnss_step_prev_time_us = 0;
	clearGnssPosStepOffsets();
	resetGnssAccuracyHold();

	_yawEstimator.reset();
	_time_yaw_estimator_activated_us = 0;
}

void Ekf::stopGnssVelFusion()
{
	if (_control_status.flags.gnss_vel) {
		ECL_INFO("stopping GNSS velocity fusion");
		_control_status.flags.gnss_vel = false;

	}
}

void Ekf::stopGnssPosFusion()
{
	if (_control_status.flags.gnss_pos) {
		ECL_INFO("stopping GNSS position fusion");
		_control_status.flags.gnss_pos = false;
	}
}

void Ekf::controlGnssPositionStep(const gnssSample &gnss_sample)
{
	_gnss_step_skip_pos_fusion = false;
	_gnss_step_skip_hgt_fusion = false;

	if (!_gps_data_ready) {
		// cleared for a sample that is not usable, it must neither define a step nor become the
		// reference the next sample is compared against
		return;
	}

	if (gnss_sample.selection_count != _gnss_step_prev_selection_count) {
		// another receiver's solution is unrelated to the previous one's, the position and height
		// control move onto it and it is not a step
		_gnss_step_prev_selection_count = gnss_sample.selection_count;
		_gnss_step_prev_time_us = 0;
		clearGnssPosStepOffsets();

		// nor is it anchored to a state that dead reckoned through a hold of the previous receiver
		_gnss_pos_stopped_for_accuracy = false;
		_gnss_hgt_stopped_for_accuracy = false;
	}

	// on the ground the raw solution is used directly, so that every takeoff starts uncompensated
	if ((_params.ekf2_gps_stp_en != 1) || !_control_status.flags.in_air) {
		clearGnssPosStepOffsets();
		storeGnssStepDetectorSample(gnss_sample);
		return;
	}

	Vector3f step_ned{};
	const bool step_detected = detectGnssPositionStep(gnss_sample, step_ned);

	const bool consecutive = (_gnss_step_prev_time_us != 0) && (gnss_sample.time_us > _gnss_step_prev_time_us)
				 && (gnss_sample.time_us - _gnss_step_prev_time_us <= 2 * GNSS_MAX_INTERVAL);
	const float dt = consecutive ? 1e-6f * (float)(gnss_sample.time_us - _gnss_step_prev_time_us) : 0.f;

	storeGnssStepDetectorSample(gnss_sample);

	// the solution can have moved while it was held off in ways the detector cannot see, so resuming
	// on it is anchored to the state, which also covers a step detected on the same sample
	const bool pos_resuming = _gnss_pos_stopped_for_accuracy && !_gnss_pos_accuracy_hold;
	const bool hgt_resuming = _gnss_hgt_stopped_for_accuracy && !_gnss_hgt_accuracy_hold
				  && (_params.ekf2_hgt_ref == static_cast<int32_t>(HeightSensor::GNSS));

	if (pos_resuming || hgt_resuming) {
		anchorGnssOffsetsToState(gnss_sample, pos_resuming, hgt_resuming);
	}

	if (step_detected) {
		// the offset is referenced to the state, which only follows the GNSS while it is fused
		if (!_control_status.flags.gnss_pos) {
			step_ned.xy() = Vector2f();
		}

		// with another height reference _gps_hgt_b_est already tracks the GNSS altitude against it, a second
		// offset on top of it would fight that estimator
		if (!_control_status.flags.gps_hgt || (_height_sensor_ref != HeightSensor::GNSS)) {
			step_ned(2) = 0.f;
		}

		if (step_ned.norm_squared() > 0.f) {
			latchGnssOffset(gnss_sample, step_ned);
		}
	}

	drainGnssOffsets(dt, pos_resuming, hgt_resuming);
}

void Ekf::drainGnssOffsets(float dt, bool pos_anchored, bool hgt_anchored)
{
	const float max_change = _params.ekf2_gps_offrate * dt;

	if (max_change <= 0.f) {
		return;
	}

	// only onto a solution within the accuracy limit, a loose one is held off rather than drained onto
	const bool drain_pos = (_params.ekf2_gps_eph_max > 0.f) && _control_status.flags.gnss_pos
			       && !_gnss_pos_accuracy_hold && !pos_anchored && !_gnss_step_skip_pos_fusion;

	if (drain_pos) {
		const float offset = _gnss_pos_offset.norm();
		_gnss_pos_offset *= (offset > max_change) ? (1.f - max_change / offset) : 0.f;
	}

	const bool drain_hgt = (_params.ekf2_gps_epv_max > 0.f) && _control_status.flags.gps_hgt
			       && !_gnss_hgt_accuracy_hold && !hgt_anchored && !_gnss_step_skip_hgt_fusion;

	if (drain_hgt) {
		_gnss_hgt_offset = matrix::sign(_gnss_hgt_offset) * math::max(fabsf(_gnss_hgt_offset) - max_change, 0.f);
	}
}

bool Ekf::detectGnssPositionStep(const gnssSample &gnss_sample, Vector3f &step_ned) const
{
	step_ned.setZero();

	if ((_gnss_step_prev_time_us == 0) || (gnss_sample.time_us <= _gnss_step_prev_time_us) || _gps_intermittent) {
		return false;
	}

	const uint64_t dt_us = gnss_sample.time_us - _gnss_step_prev_time_us;

	if (dt_us > 2 * GNSS_MAX_INTERVAL) {
		// over a gap the vehicle can have moved in ways the two velocity samples do not describe
		return false;
	}

	const float dt = 1e-6f * (float)dt_us;
	const LatLonAlt position(gnss_sample.lat, gnss_sample.lon, gnss_sample.alt);

	// position and velocity are both taken at the antenna, so the lever arm cancels here. Doppler is
	// measured on the carrier frequency, not its phase, so it keeps describing the real motion across
	// an ambiguity resolution step
	const Vector3f velocity_avg = 0.5f * (gnss_sample.vel + _gnss_step_prev_vel);
	const Vector3f residual = (position - _gnss_step_prev_lla) - velocity_avg * dt;

	const float jerk_var = sq(kGnssStepJerkAllowance * dt * dt * dt / 12.f);
	const float vel_var = sq(math::max(gnss_sample.sacc, kGnssStepMinAccuracy) * dt) + jerk_var;
	const float hor_var = 2.f * sq(kGnssStepPosNoise) + vel_var
			      + sq(kGnssStepTimingNoise) * velocity_avg.xy().norm_squared();
	const float ver_var = 2.f * sq(kGnssStepHgtNoise) + vel_var + sq(kGnssStepTimingNoise * velocity_avg(2));
	const float gate_sq = sq(math::max(_params.ekf2_gps_stpgate, 1.f));

	// only a step the position innovation gate would have rejected is compensated, a
	// smaller one fuses smoothly and moves nothing
	const float min_step = math::max(_params.ekf2_gps_p_noise * math::max(_params.ekf2_gps_p_gate, 1.f),
					 kGnssMinCompensatedStep);

	const Vector2f residual_ne(residual.xy());

	if ((residual_ne.norm_squared() > gate_sq * hor_var) && (residual_ne.norm() > min_step)) {
		step_ned.xy() = residual_ne;
	}

	if ((sq(residual(2)) > gate_sq * ver_var) && (fabsf(residual(2)) > min_step)) {
		step_ned(2) = residual(2);
	}

	return step_ned.norm_squared() > 0.f;
}

void Ekf::latchGnssOffset(const gnssSample &gnss_sample, const Vector3f &step_ned)
{
	const Vector2f step_ne(step_ned.xy());
	// with the accuracy hold the offset is set from the state, as it is when fusion resumes, which
	// also removes what the Doppler residual of a loose solution leaves
	const bool anchor = isGnssAccuracyHoldEnabled();

	if (step_ne.norm_squared() > 0.f) {
		// a solution losing its ambiguity resolution commonly steps more than once before it settles
		const Vector2f offset = anchor ? gnssPosOffsetToState(gnss_sample) : _gnss_pos_offset + step_ne;

		if (offset.norm() <= _params.ekf2_gps_off_max) {
			// only the first step is reported, a receiver that keeps stepping would flood the log
			if (!isGnssPosStepOffsetActive()) {
				ECL_INFO("GNSS position step %.2f, %.2f m compensated", (double)step_ne(0), (double)step_ne(1));
			}

			_gnss_pos_offset = offset;
			_gnss_step_skip_pos_fusion = true;

		} else {
			// more likely a fault than an ambiguity resolution, leave it to the innovation gate
			// and the aiding timeout
			ECL_WARN("GNSS position step exceeds the offset limit, not compensated");
		}
	}

	if (fabsf(step_ned(2)) > 0.f) {
		// the offset is removed from the reported altitude, the step is a NED down displacement
		const float offset = anchor ? gnssHgtOffsetToState(gnss_sample) : _gnss_hgt_offset - step_ned(2);

		if (fabsf(offset) <= _params.ekf2_gps_off_max) {
			if (!isGnssPosStepOffsetActive()) {
				ECL_INFO("GNSS height step %.2f m compensated", (double)(-step_ned(2)));
			}

			_gnss_hgt_offset = offset;
			_gnss_step_skip_hgt_fusion = true;

		} else {
			ECL_WARN("GNSS height step exceeds the offset limit, not compensated");
		}
	}
}

void Ekf::updateGnssAccuracyHold(const gnssSample &gnss_sample)
{
	// without the GNSS velocity nothing else constrains the state while the position is held
	if (!isGnssAccuracyHoldEnabled() || !_control_status.flags.in_air || !_control_status.flags.gnss_vel) {
		resetGnssAccuracyHold();
		return;
	}

	const bool hacc_poor = (_params.ekf2_gps_eph_max > 0.f) && (gnss_sample.hacc > _params.ekf2_gps_eph_max);
	const bool vacc_poor = (_params.ekf2_gps_epv_max > 0.f) && (gnss_sample.vacc > _params.ekf2_gps_epv_max);

	const bool pos_fusing_raw = _control_status.flags.gnss_pos && !(_gnss_pos_offset.norm_squared() > 0.f);
	const bool hgt_fusing_raw = _control_status.flags.gps_hgt && !(fabsf(_gnss_hgt_offset) > 0.f);

	_gnss_pos_accuracy_hold = isGnssAccuracyHeld(hacc_poor, pos_fusing_raw, _gnss_pos_hold_state,
				  _gnss_pos_stopped_for_accuracy);
	_gnss_hgt_accuracy_hold = isGnssAccuracyHeld(vacc_poor, hgt_fusing_raw, _gnss_hgt_hold_state,
				  _gnss_hgt_stopped_for_accuracy);
}

void Ekf::resetGnssAccuracyHold()
{
	_gnss_pos_accuracy_hold = false;
	_gnss_hgt_accuracy_hold = false;
	_gnss_pos_stopped_for_accuracy = false;
	_gnss_hgt_stopped_for_accuracy = false;
	_gnss_pos_hold_state = {};
	_gnss_hgt_hold_state = {};
}

bool Ekf::isGnssAccuracyHeld(bool accuracy_poor, bool fusing_raw_solution, GnssAccuracyHold &hold,
			     bool &stopped_for_accuracy)
{
	if (hold.active && (hold.last_update_us != 0) && (_time_delayed_us > hold.last_update_us)) {
		hold.held_us += _time_delayed_us - hold.last_update_us;
	}

	hold.last_update_us = _time_delayed_us;

	if (accuracy_poor) {
		hold.active = true;
		hold.good_since_us = 0;

	} else if (hold.active) {
		if (hold.good_since_us == 0) {
			hold.good_since_us = _time_delayed_us;
		}

		if (isTimedOut(hold.good_since_us, kGnssAccuracyResumeTime_us)) {
			hold.active = false;
			hold.good_since_us = 0;
		}
	}

	if (!hold.active) {
		// an anchored resumption carries the error dead reckoned through every hold before it, the time
		// only restarts once the state is tied to the raw solution again
		if (fusing_raw_solution) {
			hold.held_us = 0;
		}

		return false;
	}

	if (hold.held_us <= (uint64_t)(1e6f * _params.ekf2_gps_holdmax)) {
		return true;
	}

	// the state has dead reckoned for too long to anchor the solution to it, resume on the raw
	// solution through the gate or a reset instead
	stopped_for_accuracy = false;
	return false;
}

Vector2f Ekf::gnssPosOffsetToState(const gnssSample &gnss_sample) const
{
	// the same lever arm correction as updateGnssPos(), so the innovation with this offset is zero
	const Vector3f pos_offset_earth = _R_to_earth * (gnss_sample.pos_body - _params.imu_pos_body);
	const LatLonAlt measurement = LatLonAlt(gnss_sample.lat, gnss_sample.lon, gnss_sample.alt) + (-pos_offset_earth);
	return Vector2f((measurement - _gpos).xy());
}

float Ekf::gnssHgtOffsetToState(const gnssSample &gnss_sample) const
{
	// the same lever arm and bias as controlGnssHeightFusion(), so the innovation with this offset is zero
	const Vector3f pos_offset_earth = _R_to_earth * (gnss_sample.pos_body - _params.imu_pos_body);
	return gnss_sample.alt + pos_offset_earth(2) - _gps_hgt_b_est.getBias() - _gpos.altitude();
}

void Ekf::anchorGnssOffsetsToState(const gnssSample &gnss_sample, bool pos, bool hgt)
{
	if (pos) {
		const Vector2f offset = gnssPosOffsetToState(gnss_sample);

		_gnss_pos_offset = (offset.norm() <= _params.ekf2_gps_off_max) ? offset : Vector2f();
	}

	if (hgt) {
		const float offset = gnssHgtOffsetToState(gnss_sample);
		_gnss_hgt_offset = (fabsf(offset) <= _params.ekf2_gps_off_max) ? offset : 0.f;
	}
}

void Ekf::clearGnssPosStepOffsets()
{
	if (isGnssPosStepOffsetActive()) {
		ECL_INFO("GNSS step offset cleared");
	}

	_gnss_pos_offset.setZero();
	_gnss_hgt_offset = 0.f;
}

void Ekf::storeGnssStepDetectorSample(const gnssSample &gnss_sample)
{
	_gnss_step_prev_lla = LatLonAlt(gnss_sample.lat, gnss_sample.lon, gnss_sample.alt);
	_gnss_step_prev_vel = gnss_sample.vel;
	_gnss_step_prev_time_us = gnss_sample.time_us;
}

bool Ekf::isYawEmergencyEstimateAvailable() const
{
	// don't allow reet using the EKF-GSF estimate until the filter has started fusing velocity
	// data and the yaw estimate has converged
	if (!_yawEstimator.isActive()) {
		return false;
	}

	const float yaw_var = _yawEstimator.getYawVar();

	return (yaw_var > 0.f)
	       && (yaw_var < sq(_params.EKFGSF_yaw_err_max))
	       && PX4_ISFINITE(yaw_var);
}

bool Ekf::isYawFailure() const
{
	if (!isYawEmergencyEstimateAvailable()) {
		return false;
	}

	if (_yaw_estimator_restarted_in_air
	    && ((_time_yaw_estimator_activated_us == 0)
		|| !isTimedOut(_time_yaw_estimator_activated_us, _params.EKFGSF_min_active_time))) {
		return false;
	}

	const float euler_yaw = getEulerYaw(_R_to_earth);
	const float yaw_error = wrap_pi(euler_yaw - _yawEstimator.getYaw());

	return fabsf(yaw_error) > math::radians(25.f);
}

bool Ekf::resetYawToEKFGSF()
{
	if (!isYawEmergencyEstimateAvailable()) {
		return false;
	}

	ECL_INFO("yaw estimator reset heading %.3f -> %.3f rad",
		 (double)getEulerYaw(_R_to_earth), (double)_yawEstimator.getYaw());

	resetQuatStateYaw(_yawEstimator.getYaw(), _yawEstimator.getYawVar());

	_control_status.flags.yaw_align = true;
	_information_events.flags.yaw_aligned_to_imu_gps = true;

	return true;
}

bool Ekf::getDataEKFGSF(float *yaw_composite, float *yaw_variance, float yaw[N_MODELS_EKFGSF],
			float innov_VN[N_MODELS_EKFGSF], float innov_VE[N_MODELS_EKFGSF], float weight[N_MODELS_EKFGSF])
{
	return _yawEstimator.getLogData(yaw_composite, yaw_variance, yaw, innov_VN, innov_VE, weight);
}
