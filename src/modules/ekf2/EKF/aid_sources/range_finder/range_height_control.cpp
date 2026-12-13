/****************************************************************************
 *
 *   Copyright (c) 2022-2026 PX4 Development Team. All rights reserved.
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
 * @file range_height_control.cpp
 * Control functions for ekf range finder height and terrain fusion
 */

#include "ekf.h"
#include "ekf_derivation/generated/compute_hagl_h.h"
#include "ekf_derivation/generated/compute_hagl_innov_var.h"

void Ekf::handleUnavailableRangeSample(uint64_t time_us, RngFusionState reason, bool allow_ground_hold)
{
	_range_validator.onInvalidSample(time_us);
	_control_status.flags.rng_kin_consistent = _range_validator.isConsistent();
	_rng_consistent_start_us = 0;
	_rng_innov_reject_since_us = 0;

	if ((_time_last_valid_rng_us == 0) || isTimedOut(_time_last_valid_rng_us, 2 * RNG_MAX_INTERVAL)) {
		stopRngHgtFusion();
		stopRngTerrFusion();
	}

	if (!_fc.rng.intended() || !_control_status.flags.tilt_align) {
		stopRngHgtFusion();
		stopRngTerrFusion();
		_rng_fusion_state = RngFusionState::INACTIVE;
		return;
	}

	_rng_fusion_state = reason;

	if (allow_ground_hold) {
		updateRangeGroundContactHold(time_us);
	}
}

void Ekf::controlRangeHaglFusion(const imuSample &imu_sample)
{
	static constexpr const char *HGT_SRC_NAME = "RNG";
	static constexpr uint64_t kHeightAidDwellUs = 1000000;

	_fc.rng.available = (_params.ekf2_rng_ctrl != static_cast<int32_t>(RngCtrl::DISABLED));

	if (_control_status.flags.in_air || !_control_status.flags.vehicle_at_rest) {
		_rng_ground_contact_latched = false;
	}

	const bool rng_data_ready = _range_buffer
				    && _range_buffer->pop_first_older_than(imu_sample.time_us, &_range_sample_delayed);

	if (!rng_data_ready) {
		if (!_fc.rng.intended() || !_control_status.flags.tilt_align) {
			stopRngHgtFusion();
			stopRngTerrFusion();
			_rng_fusion_state = RngFusionState::INACTIVE;
			_control_status.flags.rng_kin_consistent = false;
			return;
		}

		const bool buffer_stale = !isNewestSampleRecent(_time_last_range_buffer_push, 2 * RNG_MAX_INTERVAL);
		const bool sample_stale = (_range_sample_delayed.time_us == 0)
					  || isTimedOut(_range_sample_delayed.time_us, 2 * RNG_MAX_INTERVAL);
		const bool usable_stale = (_time_last_valid_rng_us == 0)
					  || isTimedOut(_time_last_valid_rng_us, 2 * RNG_MAX_INTERVAL);

		if (buffer_stale || sample_stale || usable_stale) {
			if (_control_status.flags.rng_hgt || _control_status.flags.rng_terrain) {
				ECL_WARN("stopping %s fusion, %s", HGT_SRC_NAME, buffer_stale ? "no data" : "data not usable");
				stopRngHgtFusion();
				stopRngTerrFusion();
			}

			_rng_consistent_start_us = 0;
			_rng_innov_reject_since_us = 0;

			if (buffer_stale || sample_stale) {
				_rng_fusion_state = RngFusionState::NO_DATA;
				_control_status.flags.rng_kin_consistent = false;
			}
		}

		updateRangeGroundContactHold(imu_sample.time_us);
		return;
	}

	// Track self-describing sensor limits per selected source.
	if (!_rng_limits_valid || (_range_sample_delayed.selection_count != _rng_limits_selection_count)) {
		_rng_limits_selection_count = _range_sample_delayed.selection_count;
		_rng_limits_valid = false;
	}

	if (PX4_ISFINITE(_range_sample_delayed.min_distance)
	    && PX4_ISFINITE(_range_sample_delayed.max_distance)
	    && (_range_sample_delayed.max_distance > _range_sample_delayed.min_distance)) {
		_rng_hagl_min = _range_sample_delayed.min_distance;
		_rng_hagl_max = _range_sample_delayed.max_distance;
		_rng_limits_valid = true;
	}

	// Reject samples whose timestamp is already stale behind the delayed horizon (#30300).
	if (!isNewestSampleRecent(_time_last_range_buffer_push, 2 * RNG_MAX_INTERVAL)
	    || isTimedOut(_range_sample_delayed.time_us, 2 * RNG_MAX_INTERVAL)) {
		if (_control_status.flags.rng_hgt || _control_status.flags.rng_terrain) {
			ECL_WARN("stopping %s fusion, data not usable", HGT_SRC_NAME);
			stopRngHgtFusion();
			stopRngTerrFusion();
		}

		_rng_consistent_start_us = 0;
		_rng_innov_reject_since_us = 0;
		_rng_fusion_state = RngFusionState::NO_DATA;
		_control_status.flags.rng_kin_consistent = false;
		return;
	}

	// Non-valid returns from VehicleDistanceSensor never enter the filter.
	if (_range_sample_delayed.state != RangeState::VALID) {
		handleUnavailableRangeSample(_range_sample_delayed.time_us, RngFusionState::NOT_VALID, true);
		return;
	}

	// Project along beam direction and apply lever arm at the delayed time horizon.
	const Vector3f beam = _range_sample_delayed.beam_direction;
	const float beam_norm = beam.norm();

	if (!PX4_ISFINITE(beam_norm) || (beam_norm <= 1e-3f)) {
		handleUnavailableRangeSample(_range_sample_delayed.time_us, RngFusionState::NOT_VALID, false);
		return;
	}

	const Vector3f beam_earth = _R_to_earth * (beam / beam_norm);
	const float cos_tilt = beam_earth(2);

	if (!PX4_ISFINITE(cos_tilt) || (cos_tilt <= _params.range_cos_max_tilt)) {
		handleUnavailableRangeSample(_range_sample_delayed.time_us, RngFusionState::TILT, false);
		return;
	}

	const Vector3f pos_offset_body = _range_sample_delayed.pos_body - _params.imu_pos_body;
	const Vector3f pos_offset_earth = _R_to_earth * pos_offset_body;
	const float dist_bottom = pos_offset_earth(2) + _range_sample_delayed.rng * cos_tilt;

	const float model_var = sq(_params.ekf2_rng_noise) + sq(_params.ekf2_rng_sfe * _range_sample_delayed.rng);
	const float driver_var = (PX4_ISFINITE(_range_sample_delayed.variance) && (_range_sample_delayed.variance > 0.f))
				 ? _range_sample_delayed.variance : 0.f;
	const float measurement_variance = math::max(1e-4f, sq(cos_tilt) * math::max(model_var, driver_var));

	if (!PX4_ISFINITE(dist_bottom) || !PX4_ISFINITE(measurement_variance)) {
		handleUnavailableRangeSample(_range_sample_delayed.time_us, RngFusionState::NOT_VALID, false);
		return;
	}

	_time_last_valid_rng_us = _range_sample_delayed.time_us;

	// Run the vertical-motion range validator continuously while aligned so enabling EKF2_RNG_CTRL
	// can use an already-qualified sensor without unnecessary delay.
	const float horz_speed = _state.vel.xy().norm();
	const auto val_res = _range_validator.update(_range_sample_delayed.time_us, dist_bottom, measurement_variance,
			     _vertical_ref, _params.ekf2_acc_noise, horz_speed, _params.ekf2_terr_grad,
			     _params.ekf2_rng_k_gate, _range_sample_delayed.selection_count);

	const bool is_consistent = (val_res.state == RangeValidator::State::CONSISTENT);
	_control_status.flags.rng_kin_consistent = is_consistent;

	if (is_consistent && val_res.allow_fusion && val_res.ref_healthy) {
		if (_rng_consistent_start_us == 0) {
			_rng_consistent_start_us = _range_sample_delayed.time_us;
		}

	} else {
		_rng_consistent_start_us = 0;
	}

	auto &aid_src = _aid_src_rng_hgt;
	float innovation_variance = NAN;
	sym::ComputeHaglInnovVar(P, measurement_variance, &innovation_variance);

	const float innov_gate = math::max(_params.ekf2_rng_gate, 1.f);
	updateAidSourceStatus(aid_src,
			      _range_sample_delayed.time_us,
			      dist_bottom,
			      measurement_variance,
			      getHagl() - dist_bottom,
			      innovation_variance,
			      innov_gate);

	if (!_fc.rng.intended() || !_control_status.flags.tilt_align) {
		stopRngHgtFusion();
		stopRngTerrFusion();
		_rng_innov_reject_since_us = 0;
		_rng_fusion_state = RngFusionState::INACTIVE;
		return;
	}

	// Confirmed terrain step: reset terrain only without perturbing height or vertical velocity.
	if (val_res.step_confirmed) {
		resetTerrainToRng(val_res.step_dist_bottom, val_res.step_var);
		resetAidSourceStatusZeroInnovation(aid_src);
		_rng_innov_reject_since_us = 0;
		_rng_consistent_start_us = _range_sample_delayed.time_us;
		_rng_fusion_state = RngFusionState::STEP;
		return;
	}

	if (val_res.state == RangeValidator::State::STEP) {
		// Wait for step confirmation: do not fuse or timeout-reset.
		_rng_innov_reject_since_us = 0;
		_rng_fusion_state = RngFusionState::STEP;
		return;
	}

	if (val_res.state == RangeValidator::State::INCONSISTENT) {
		if (_control_status.flags.rng_hgt || _control_status.flags.rng_terrain) {
			ECL_WARN("stopping %s fusion, validator inconsistent", HGT_SRC_NAME);
			stopRngHgtFusion();
			stopRngTerrFusion();
		}

		_rng_innov_reject_since_us = 0;
		_rng_fusion_state = RngFusionState::INCONSISTENT;
		return;
	}

	if (val_res.state == RangeValidator::State::RECOVERY) {
		stopRngHgtFusion();
		stopRngTerrFusion();
		_rng_innov_reject_since_us = 0;
		_rng_fusion_state = RngFusionState::INACTIVE;
		return;
	}

	const bool conditional_mode = (_params.ekf2_rng_ctrl == static_cast<int32_t>(RngCtrl::CONDITIONAL));
	const bool enabled_mode = (_params.ekf2_rng_ctrl == static_cast<int32_t>(RngCtrl::ENABLED));
	const bool conditional_suitable = conditional_mode && isConditionalRangeAidSuitable();

	// Validator is CONSISTENT. Without a healthy external reference, never start new roles,
	// confirm steps, or timeout-reset; only continue already-active sole height aiding while its
	// mode conditions still hold, releasing roles and reference ownership otherwise.
	if (!val_res.ref_healthy) {
		_rng_innov_reject_since_us = 0;

		static constexpr uint64_t kOtherHgtRecentUs = 1000000;
		const bool other_hgt_fusing =
#if defined(CONFIG_EKF2_BAROMETER)
			(_control_status.flags.baro_hgt && isRecent(_aid_src_baro_hgt.time_last_fuse, kOtherHgtRecentUs)) ||
#endif
#if defined(CONFIG_EKF2_GNSS)
			(_control_status.flags.gps_hgt && isRecent(_aid_src_gnss_hgt.time_last_fuse, kOtherHgtRecentUs)) ||
#endif
#if defined(CONFIG_EKF2_EXTERNAL_VISION)
			(_control_status.flags.ev_hgt && isRecent(_aid_src_ev_hgt.time_last_fuse, kOtherHgtRecentUs)) ||
#endif
			false;

		if (_control_status.flags.rng_hgt && (conditional_suitable || enabled_mode) && !other_hgt_fusing) {
			stopRngTerrFusion();
			_rng_fusion_state = fuseHaglRng(aid_src, true, false)
					    ? RngFusionState::FUSED : RngFusionState::REJECTED;

		} else {
			stopRngHgtFusion();
			stopRngTerrFusion();
			_rng_fusion_state = RngFusionState::INACTIVE;
		}

		return;
	}

	// Immediately stop fusing while a moving-with-vehicle fault is suspected (before persistence expires).
	if (!val_res.allow_fusion) {
		_rng_innov_reject_since_us = 0;
		_rng_fusion_state = RngFusionState::REJECTED;
		return;
	}

	const bool measurement_valid = PX4_ISFINITE(aid_src.observation) && PX4_ISFINITE(aid_src.observation_variance);

	if (!measurement_valid) {
		stopRngHgtFusion();
		stopRngTerrFusion();
		_rng_innov_reject_since_us = 0;
		_rng_fusion_state = RngFusionState::NOT_VALID;
		return;
	}

	// Bad vertical acceleration mitigation is only permitted when the validator reports consistent data.
	if (_fault_status.flags.bad_acc_vertical && aid_src.innovation_rejected) {
		const float innov_limit = innov_gate * sqrtf(aid_src.innovation_variance);
		aid_src.innovation = math::constrain(aid_src.innovation, -innov_limit, innov_limit);
		aid_src.innovation_rejected = false;
	}

	const bool consistent_dwell_met = (_rng_consistent_start_us > 0)
					  && (_range_sample_delayed.time_us >= _rng_consistent_start_us)
					  && ((_range_sample_delayed.time_us - _rng_consistent_start_us) >= kHeightAidDwellUs);

	// Ensure terrain role is active when consistent.
	bool did_reset = false;

	if (!_control_status.flags.rng_hgt && !_control_status.flags.rng_terrain) {
		if (_control_status.flags.opt_flow_terrain) {
			if (!aid_src.innovation_rejected) {
				_control_status.flags.rng_terrain = true;

			} else {
				_rng_fusion_state = RngFusionState::REJECTED;
			}

		} else {
			if (!isTerrainEstimateValid() || aid_src.innovation_rejected) {
				resetTerrainToRng(aid_src.observation, aid_src.observation_variance);
				resetAidSourceStatusZeroInnovation(aid_src);
				did_reset = true;
			}

			_control_status.flags.rng_terrain = true;
		}
	}

	const bool rng_active = _control_status.flags.rng_terrain || _control_status.flags.rng_hgt;
	const bool do_conditional_range_aid = rng_active && conditional_suitable;
	const bool do_range_aid = rng_active && enabled_mode;

	if (_control_status.flags.rng_hgt) {
		if (!(do_conditional_range_aid || do_range_aid)) {
			ECL_INFO("stopping %s height aiding", HGT_SRC_NAME);
			stopRngHgtFusion();
			_control_status.flags.rng_terrain = true;
		}

	} else if (consistent_dwell_met && (do_conditional_range_aid || do_range_aid)
		   && isRecent(_vertical_ref.lastExternalUpdateUs(), kHeightAidDwellUs)) {
		// Distinguish an already-established vertical coordinate frame from boot-time fake_hgt.
		const bool has_height_datum = _rng_hgt_has_datum
					      || PX4_ISFINITE(_local_origin_alt)
#if defined(CONFIG_EKF2_BAROMETER)
					      || (_aid_src_baro_hgt.time_last_fuse > 0)
#endif
#if defined(CONFIG_EKF2_GNSS)
					      || (_aid_src_gnss_hgt.time_last_fuse > 0)
#endif
#if defined(CONFIG_EKF2_EXTERNAL_VISION)
					      || (_aid_src_ev_hgt.time_last_fuse > 0)
#endif
					      || isVerticalPositionAidingActive();

		if ((_params.ekf2_hgt_ref == static_cast<int32_t>(HeightSensor::RANGE)) && do_range_aid && !has_height_datum) {
			// Establish initial height datum only before any vertical coordinate frame exists.
			ECL_INFO("starting %s height fusion, resetting height", HGT_SRC_NAME);
			_height_sensor_ref = HeightSensor::RANGE;
			_control_status.flags.rng_hgt = true;
			_rng_hgt_has_datum = true;
			stopRngTerrFusion();
			_information_events.flags.reset_hgt_to_rng = true;
			resetAltitudeTo(aid_src.observation, aid_src.observation_variance);
			_state.terrain = 0.f;
			resetAidSourceStatusZeroInnovation(aid_src);
			aid_src.time_last_fuse = imu_sample.time_us;
			_time_last_terrain_fuse = _time_delayed_us;
			did_reset = true;

		} else {
			ECL_INFO("starting %s height fusion", HGT_SRC_NAME);
			_control_status.flags.rng_hgt = true;
			_rng_hgt_has_datum = true;

			if ((_params.ekf2_hgt_ref == static_cast<int32_t>(HeightSensor::RANGE)) || do_conditional_range_aid) {
				_height_sensor_ref = HeightSensor::RANGE;
			}

			if (_params.ekf2_hgt_ref == static_cast<int32_t>(HeightSensor::RANGE)) {
				stopRngTerrFusion();
			}

			if (!did_reset && !_control_status.flags.opt_flow_terrain && aid_src.innovation_rejected) {
				resetTerrainToRng(aid_src.observation, aid_src.observation_variance);
				resetAidSourceStatusZeroInnovation(aid_src);
				did_reset = true;
			}
		}
	}

	// Never fuse the same measurement again after a state reset on this tick.
	if (did_reset) {
		_rng_innov_reject_since_us = 0;
		_rng_fusion_state = RngFusionState::FUSED;
		return;
	}

	if (_control_status.flags.rng_hgt || _control_status.flags.rng_terrain) {
		// Only claim HeightSensor::RANGE while range height aiding is actually active.
		if (_control_status.flags.rng_hgt && do_conditional_range_aid) {
			_height_sensor_ref = HeightSensor::RANGE;

		} else if ((_height_sensor_ref == HeightSensor::RANGE)
			   && (!_control_status.flags.rng_hgt
			       || (_params.ekf2_hgt_ref != static_cast<int32_t>(HeightSensor::RANGE)))) {
			_height_sensor_ref = HeightSensor::UNKNOWN;
		}

		if (fuseHaglRng(aid_src, _control_status.flags.rng_hgt, _control_status.flags.rng_terrain)) {
			_rng_innov_reject_since_us = 0;
			_rng_fusion_state = RngFusionState::FUSED;

		} else {
			if (_rng_innov_reject_since_us == 0) {
				_rng_innov_reject_since_us = _range_sample_delayed.time_us;
			}

			_rng_fusion_state = RngFusionState::REJECTED;

			const bool sustained_rejection = (_range_sample_delayed.time_us >= _rng_innov_reject_since_us)
							 && ((_range_sample_delayed.time_us - _rng_innov_reject_since_us)
							     >= _params.hgt_fusion_timeout_max);

			if (sustained_rejection) {
				if (_control_status.flags.opt_flow_terrain && isTerrainEstimateValid()) {
					ECL_WARN("stopping %s fusion, sustained rejection", HGT_SRC_NAME);
					stopRngHgtFusion();
					stopRngTerrFusion();

				} else {
					resetTerrainToRng(aid_src.observation, aid_src.observation_variance);
					resetAidSourceStatusZeroInnovation(aid_src);
				}

				_rng_innov_reject_since_us = 0;
			}
		}
	}
}

void Ekf::updateRangeGroundContactHold(uint64_t time_us)
{
	if (!_fc.rng.intended() || !_control_status.flags.tilt_align
	    || _control_status.flags.in_air || !_control_status.flags.vehicle_at_rest
	    || (_params.ekf2_hgt_ref != static_cast<int32_t>(HeightSensor::RANGE))) {
		_rng_ground_contact_latched = false;
		return;
	}

	if (!_rng_ground_contact_latched) {
		_rng_ground_contact_z = -_gpos.altitude();
		_rng_ground_contact_latched = true;
		_time_last_rng_ground_fuse = time_us;
		return;
	}

	static constexpr uint64_t kGroundHoldIntervalUs = 200000; // 5 Hz

	if ((time_us >= _time_last_rng_ground_fuse) && ((time_us - _time_last_rng_ground_fuse) >= kGroundHoldIntervalUs)) {
		static constexpr float kGroundHoldVar = 0.01f; // (0.1 m)^2
		const float innov = (-_gpos.altitude()) - _rng_ground_contact_z;
		const float innov_var = P(State::pos.idx + 2, State::pos.idx + 2) + kGroundHoldVar;

		if (PX4_ISFINITE(innov) && PX4_ISFINITE(innov_var) && (innov_var > 0.f)) {
			fuseDirectStateMeasurement(innov, innov_var, kGroundHoldVar, State::pos.idx + 2);
			_time_last_rng_ground_fuse = time_us;
		}
	}
}

void Ekf::resetTerrainToRng(float dist_bottom, float meas_var)
{
	if (!PX4_ISFINITE(dist_bottom) || !PX4_ISFINITE(meas_var)) {
		return;
	}

	// Since the distance is not a direct observation of the terrain state but is based
	// on the height state, a reset injects all innovation into the terrain state and
	// establishes the correct height-terrain correlation via measurementUpdate().
	const float obs_var = math::max(meas_var, 1e-4f);
	const float innovation = getHagl() - dist_bottom;

	P.uncorrelateCovarianceSetVariance<State::terrain.dof>(State::terrain.idx, 0.f);

	const float old_terrain = _state.terrain;

	VectorState H;
	sym::ComputeHaglH(&H);

	VectorState K;
	K(State::terrain.idx) = 1.f;

	measurementUpdate(K, H, obs_var, innovation);

	const float delta_terrain = _state.terrain - old_terrain;

	if (_state_reset_status.reset_count.hagl == _state_reset_count_prev.hagl) {
		_state_reset_status.hagl_change = delta_terrain;

	} else {
		_state_reset_status.hagl_change += delta_terrain;
	}

	_state_reset_status.reset_count.hagl++;
	_aid_src_rng_hgt.time_last_fuse = _time_delayed_us;
	_time_last_terrain_fuse = _time_delayed_us;
}

bool Ekf::isConditionalRangeAidSuitable()
{
	// check if we can use range finder measurements to estimate height, use hysteresis to avoid rapid switching
	float range_hagl_max = _params.ekf2_rng_a_hmax;
	float max_vel_xy = _params.ekf2_rng_a_vmax;

	const float hagl_test_ratio = _aid_src_rng_hgt.test_ratio;

	bool is_hagl_stable = (hagl_test_ratio < 1.f);

	if (!_control_status.flags.rng_hgt) {
		range_hagl_max = 0.7f * _params.ekf2_rng_a_hmax;
		max_vel_xy = 0.7f * _params.ekf2_rng_a_vmax;
		is_hagl_stable = (hagl_test_ratio < 0.01f);
	}

	const bool is_in_range = (getHagl() < range_hagl_max);

	bool is_below_max_speed = true;

	if (isHorizontalAidingActive()) {
		is_below_max_speed = !_state.vel.xy().longerThan(max_vel_xy);
	}

	return is_in_range && is_hagl_stable && is_below_max_speed;
}

void Ekf::stopRngHgtFusion()
{
	if (_control_status.flags.rng_hgt) {

		if (_height_sensor_ref == HeightSensor::RANGE) {
			_height_sensor_ref = HeightSensor::UNKNOWN;
		}

		_control_status.flags.rng_hgt = false;
	}
}

void Ekf::stopRngTerrFusion()
{
	_control_status.flags.rng_terrain = false;
}
