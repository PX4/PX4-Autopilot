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

#include "aid_sources/range_finder/range_validator.hpp"

#include <math.h>

namespace estimator
{

namespace
{
// Without prior tracking, only use motion supported by both the raw and corrected reference.
float removeBaroPull(float raw, float pull)
{
	return math::constrain(raw - pull, math::min(raw, 0.f), math::max(raw, 0.f));
}

// A range that changes little while the vehicle moves vertically appears to move with it.
bool followsVehicle(float dd, float dz, float tolerance = 0.08f)
{
	return fabsf(dd) <= math::max(tolerance, 0.20f * fabsf(dz)) && fabsf(dd) <= 0.30f * fabsf(dz);
}
} // namespace

void VerticalReference::reset()
{
	const uint32_t count = _reset_count;
	*this = VerticalReference{};
	_reset_count = count + 1;
}

void VerticalReference::predict(uint64_t time_us, float delta_vel_down, float dt_s, float acc_noise,
				bool in_air, bool at_rest)
{
	if (!PX4_ISFINITE(delta_vel_down) || !PX4_ISFINITE(dt_s) || dt_s <= 0.f) {
		return;
	}

	if (_initialized && (_last_predict_us > 0) && (time_us > _last_predict_us)
	    && ((time_us - _last_predict_us) > kMaxDtUs)) {
		reset();
	}

	if (!_initialized) {
		if (at_rest) {
			_p[1][1] = 0.01f;
		}

		_initialized = true;
		_in_air_prev = in_air;
		_last_predict_us = time_us;

		if (!in_air && at_rest) {
			_last_ext_update_us = time_us;
			_ext_obs_count = kMinBaroUpdates;
		}

		return;
	}

	if (!_in_air_prev && in_air) {
		_takeoff_time_us = time_us;
	}

	_in_air_prev = in_air;
	_last_predict_us = time_us;

	const float dv_corr = delta_vel_down - _b * dt_s;
	_z += _v * dt_s + 0.5f * dv_corr * dt_s;
	_v += dv_corr;

	// Retain baro track pull across multi-second pressure steps when it drives _v, while
	// decaying opposing startup bias transients quickly; keep motion pull shorter-memory.
	_baro_z_track += _baro_v_track * dt_s;
	const float tau_track = ((_baro_v_track * _v) > 0.f) ? kBaroTrackTauS : kBaroTrackOppTauS;
	_baro_v_track *= expf(-dt_s / tau_track);

	_baro_z_motion += _baro_v_motion * dt_s;
	_baro_v_motion *= expf(-dt_s / kBaroMotionTauS);

	const float qa = math::max(acc_noise, kMinAccNoise) * math::max(acc_noise, kMinAccNoise);
	const float qb = kBiasRwSigma * kBiasRwSigma;
	const float dt2 = dt_s * dt_s;
	const float F[3][3] = {
		{1.f, dt_s, -0.5f * dt2},
		{0.f, 1.f, -dt_s},
		{0.f, 0.f, 1.f}
	};

	float fp[3][3] {};

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			fp[i][j] = F[i][0] * _p[0][j] + F[i][1] * _p[1][j] + F[i][2] * _p[2][j];
		}
	}

	float pn[3][3] {};

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			pn[i][j] = fp[i][0] * F[j][0] + fp[i][1] * F[j][1] + fp[i][2] * F[j][2];
		}
	}

	pn[0][0] += qa * (dt2 * dt_s / 3.f);
	pn[0][1] += qa * (0.5f * dt2);
	pn[1][0] += qa * (0.5f * dt2);
	pn[1][1] += qa * dt_s;
	pn[2][2] += qb * dt_s;

	if (!PX4_ISFINITE(pn[0][0]) || !PX4_ISFINITE(pn[0][1]) || !PX4_ISFINITE(pn[0][2])
	    || !PX4_ISFINITE(pn[1][1]) || !PX4_ISFINITE(pn[1][2]) || !PX4_ISFINITE(pn[2][2])
	    || pn[0][0] <= 0.f || pn[1][1] <= 0.f || pn[2][2] <= 0.f) {
		reset();
		return;
	}

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			_p[i][j] = pn[i][j];
		}
	}

	if ((_last_ext_update_us > 0) && (time_us > _last_ext_update_us)
	    && ((time_us - _last_ext_update_us) > kExtTimeoutUs)) {
		_ext_obs_count = 0;
	}

	if (!in_air && at_rest) {
		if (scalarUpdate(0.f, 1.f, 0.f, 0.01f, 5.f, false)) {
			_ext_obs_count = kMinBaroUpdates;
			_last_ext_update_us = math::max(_last_ext_update_us, time_us);
		}
	}
}

void VerticalReference::fuseBaro(uint64_t time_us, float baro_alt_up, float baro_noise, bool baro_reset,
				 bool in_air, bool at_rest)
{
	if (!_initialized || !PX4_ISFINITE(baro_alt_up)) {
		return;
	}

	if (!_baro_anchored || baro_reset) {
		_baro_offset = baro_alt_up + _z;
		_baro_anchored = true;
		return;
	}

	const bool near_ground = !in_air || at_rest
				 || ((_takeoff_time_us > 0) && (time_us >= _takeoff_time_us)
				     && ((time_us - _takeoff_time_us) < kTakeoffGndEffectUs));
	const float noise = math::max(baro_noise, 0.5f);
	const float meas_var = noise * noise * (near_ground ? 16.f : 1.f);
	const float z_meas = _baro_offset - baro_alt_up;

	if (scalarUpdate(1.f, 0.f, z_meas, meas_var, 5.f, true)) {
		if ((_last_ext_update_us > 0) && (time_us > _last_ext_update_us)
		    && ((time_us - _last_ext_update_us) > kExtTimeoutUs)) {
			_ext_obs_count = 0;
		}

		if (_ext_obs_count < kMinBaroUpdates) {
			_ext_obs_count++;
		}

		_last_ext_update_us = math::max(_last_ext_update_us, time_us);
	}
}

void VerticalReference::fuseGnssVelDown(uint64_t time_us, float vel_down, float sacc, float gps_v_noise)
{
	if (!_initialized || !PX4_ISFINITE(vel_down)) {
		return;
	}

	const float s_in = (PX4_ISFINITE(sacc) && sacc > 0.f) ? sacc : math::max(gps_v_noise, 0.5f);
	const float std_v = 1.5f * math::max(s_in, math::max(gps_v_noise, 0.01f));
	const float meas_var = std_v * std_v;

	if (scalarUpdate(0.f, 1.f, vel_down, meas_var, 5.f, false)) {
		_ext_obs_count = kMinBaroUpdates;
		_last_ext_update_us = math::max(_last_ext_update_us, time_us);
	}
}

bool VerticalReference::isExternalAidingHealthy(uint64_t time_us) const
{
	const uint64_t ref_now = math::max(time_us, _last_predict_us);
	return _initialized
	       && (_last_ext_update_us > 0)
	       && (ref_now >= _last_ext_update_us)
	       && ((ref_now - _last_ext_update_us) <= kExtTimeoutUs)
	       && (_ext_obs_count >= kMinBaroUpdates)
	       && (_p[1][1] <= kMaxVelStd * kMaxVelStd);
}

float VerticalReference::relDispStd(float dt_window_s, float acc_noise) const
{
	const float t = math::max(dt_window_s, 0.f);
	const float qa = math::max(acc_noise, kMinAccNoise) * math::max(acc_noise, kMinAccNoise);
	const float v_var = math::max(_p[1][1], 0.0025f);
	const float b_var = math::max(_p[2][2], kResidualBiasSigma * kResidualBiasSigma);
	const float imu_std = sqrtf(v_var * t * t + qa * t * t * t / 3.f + 0.25f * b_var * t * t * t * t);
	return math::min(imu_std, sqrtf(2.f * math::max(_p[0][0], 0.01f)));
}

bool VerticalReference::scalarUpdate(float h0, float h1, float meas, float meas_var, float gate_sigma, bool is_baro)
{
	if (!PX4_ISFINITE(meas) || !PX4_ISFINITE(meas_var) || meas_var <= 0.f) {
		return false;
	}

	const float innov = meas - (h0 * _z + h1 * _v);
	const float ph0 = _p[0][0] * h0 + _p[0][1] * h1;
	const float ph1 = _p[1][0] * h0 + _p[1][1] * h1;
	const float ph2 = _p[2][0] * h0 + _p[2][1] * h1;
	const float S = h0 * ph0 + h1 * ph1 + meas_var;

	if (!PX4_ISFINITE(S) || S <= 0.f) {
		return false;
	}

	if ((innov * innov) > (gate_sigma * gate_sigma * S)) {
		return false;
	}

	float K[3] = {ph0 / S, ph1 / S, ph2 / S};

	if (is_baro) {
		// Smooth Cauchy downweighting prevents multi-meter baro pressure steps from corrupting
		// the residual accel bias estimate while keeping full bias observability at small innovations.
		const float r = innov / kBiasInnovScale;
		K[2] /= (1.f + r * r);
	}

	const float dz = K[0] * innov;
	const float dv = K[1] * innov;
	const float db = K[2] * innov;
	_z += dz;
	_v += dv;
	_b = math::constrain(_b + db, -kMaxAccelBias, kMaxAccelBias);

	if (is_baro) {
		_baro_z_track += dz;
		_baro_v_track += dv;
		_baro_z_motion += dz;
		_baro_v_motion += dv;

	} else {
		const float e_track = h0 * _baro_z_track + h1 * _baro_v_track;
		_baro_z_track -= K[0] * e_track;
		_baro_v_track -= K[1] * e_track;

		const float e_motion = h0 * _baro_z_motion + h1 * _baro_v_motion;
		_baro_z_motion -= K[0] * e_motion;
		_baro_v_motion -= K[1] * e_motion;
	}

	// Joseph form covariance update: P = (I - K H) P (I - K H)^T + K R K^T
	const float H[3] = {h0, h1, 0.f};
	float a[3][3] {};

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			a[i][j] = ((i == j) ? 1.f : 0.f) - K[i] * H[j];
		}
	}

	float ap[3][3] {};

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			ap[i][j] = a[i][0] * _p[0][j] + a[i][1] * _p[1][j] + a[i][2] * _p[2][j];
		}
	}

	float pn[3][3] {};

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			pn[i][j] = ap[i][0] * a[j][0] + ap[i][1] * a[j][1] + ap[i][2] * a[j][2] + K[i] * K[j] * meas_var;
		}
	}

	for (int i = 0; i < 3; i++) {
		for (int j = i + 1; j < 3; j++) {
			const float avg = 0.5f * (pn[i][j] + pn[j][i]);
			pn[i][j] = avg;
			pn[j][i] = avg;
		}
	}

	if (!PX4_ISFINITE(pn[0][0]) || !PX4_ISFINITE(pn[0][1]) || !PX4_ISFINITE(pn[0][2])
	    || !PX4_ISFINITE(pn[1][1]) || !PX4_ISFINITE(pn[1][2]) || !PX4_ISFINITE(pn[2][2])
	    || pn[0][0] <= 0.f || pn[1][1] <= 0.f || pn[2][2] <= 0.f) {
		reset();
		return false;
	}

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			_p[i][j] = pn[i][j];
		}
	}

	return true;
}

void RangeValidator::resetStuckAnchor()
{
	_last_motion_us = 0;
	_motion_tracked = false;
}

void RangeValidator::setStuckAnchor(uint64_t time_us, float z_ref, float zb, float v_ref, float dist_bottom)
{
	_stuck_anchor_us = time_us;
	_stuck_anchor_z_ref = z_ref;
	_stuck_anchor_zb = zb;
	_stuck_anchor_horz = _horz_dist_cum;
	_stuck_anchor_v = v_ref;
	_stuck_anchor_d = dist_bottom;
}

void RangeValidator::reset()
{
	clearBuckets();
	resetStuckAnchor();
	_state = State::RECOVERY;
	_last_result = Result{};
	_track_y = 0.f;
	_track_var = 0.f;
	_last_baro_z_pull = 0.f;
	_track_valid = false;
	_horz_dist_cum = 0.f;
	_cand_entry_gate = 0.f;
	_cand_entry_horz = 0.f;
	_last_valid_us = 0;
	_cand_start_us = 0;
	_fault_since_us = 0;
	_aborted_step_window_us = 0;
	_aborted_step_count = 0;
	_last_ref_reset_count = 0;
	_last_selection_count = 0;
	_has_seen_source = false;
}

void RangeValidator::resetOnReferenceReset()
{
	clearBuckets();
	resetStuckAnchor();
	_state = State::RECOVERY;
	_last_result = Result{};
	_track_valid = false;
	_cand_start_us = 0;
	_fault_since_us = 0;
	_aborted_step_window_us = 0;
	_aborted_step_count = 0;
}

void RangeValidator::onInvalidSample(uint64_t time_us)
{
	// Clear stale innovation reporting when no valid measurement was evaluated.
	_last_result.innov = NAN;
	_last_result.innov_var = NAN;
	_last_result.test_ratio = NAN;
	_last_result.allow_fusion = false;

	// Invalid samples interrupt recovery and step confirmation continuity.
	if ((_state == State::STEP) || (_state == State::RECOVERY)) {
		_cand_start_us = 0;
	}

	if ((_last_valid_us > 0) && (time_us > _last_valid_us) && ((time_us - _last_valid_us) > kGapInvalidateUs)) {
		clearBuckets();
		resetStuckAnchor();
		_track_valid = false;
		_cand_start_us = 0;
		_fault_since_us = 0;

		if (_state != State::INCONSISTENT) {
			_state = State::RECOVERY;
		}
	}
}

void RangeValidator::clearBuckets()
{
	_bucket_head = 0;
	_bucket_count = 0;
	_last_bucket_start_us = 0;
}

void RangeValidator::pushBucket(uint64_t time_us, float z_ref, float v_ref, float baro_z_pull, float baro_z_motion,
				float baro_v_pull, float d, float y, float meas_var, float horz_dist)
{
	if (_bucket_count > 0) {
		const uint8_t last_idx = static_cast<uint8_t>((_bucket_head + kMaxBuckets - 1) % kMaxBuckets);

		if ((time_us >= _last_bucket_start_us) && ((time_us - _last_bucket_start_us) < kBucketPeriodUs)) {
			_buckets[last_idx] = Bucket{time_us, z_ref, v_ref, baro_z_pull, baro_z_motion, baro_v_pull, d, y, meas_var, horz_dist};
			return;
		}
	}

	_last_bucket_start_us = time_us;
	_buckets[_bucket_head] = Bucket{time_us, z_ref, v_ref, baro_z_pull, baro_z_motion, baro_v_pull, d, y, meas_var, horz_dist};
	_bucket_head = static_cast<uint8_t>((_bucket_head + 1) % kMaxBuckets);

	if (_bucket_count < kMaxBuckets) {
		_bucket_count++;
	}
}

const RangeValidator::Bucket &RangeValidator::bucketAt(uint8_t age_from_oldest) const
{
	const uint8_t oldest = static_cast<uint8_t>((_bucket_head + kMaxBuckets - _bucket_count) % kMaxBuckets);
	const uint8_t idx = static_cast<uint8_t>((oldest + age_from_oldest) % kMaxBuckets);
	return _buckets[idx];
}

const RangeValidator::Bucket &RangeValidator::recoveryWindowStart(uint64_t time_us) const
{
	// Walk back from the current sample until the window spans the confirmation time.
	uint8_t first = _bucket_count - 1;

	while (first > 0 && time_us - bucketAt(first).time_us < kConfirmDurationUs) {
		const uint64_t prev = bucketAt(first - 1).time_us;

		if (prev < _cand_start_us || time_us - prev > kMaxStepWaitUs) {
			break;
		}

		--first;
	}

	return bucketAt(first);
}

float RangeValidator::computeMedian(float *vals, uint8_t n)
{
	if (n == 0) {
		return NAN;
	}

	for (uint8_t i = 1; i < n; i++) {
		const float key = vals[i];
		int j = static_cast<int>(i) - 1;

		while (j >= 0 && vals[j] > key) {
			vals[j + 1] = vals[j];
			j--;
		}

		vals[j + 1] = key;
	}

	if ((n % 2) == 1) {
		return vals[n / 2];
	}

	return 0.5f * (vals[n / 2 - 1] + vals[n / 2]);
}

bool RangeValidator::checkMovingWithVehicle(uint64_t time_us, uint64_t min_time_us,
		const VerticalReference &ref, float acc_noise, float terr_grad, float k_gate) const
{
	static constexpr uint64_t kWindowsUs[3] = {250000, 500000, 1000000};
	const float g_t = math::max(terr_grad, 0.f);

	for (uint8_t w_idx = 0; w_idx < 3; w_idx++) {
		const uint64_t w_start = (time_us > kWindowsUs[w_idx]) ? (time_us - kWindowsUs[w_idx]) : 0;
		const uint64_t start_bound = math::max(w_start, min_time_us);

		uint8_t indices[kMaxBuckets];
		uint8_t n = 0;

		for (uint8_t i = 0; i < _bucket_count; i++) {
			if (bucketAt(i).time_us >= start_bound) {
				indices[n++] = i;
			}
		}

		if (n < kMinConfirmBuckets) {
			continue;
		}

		const uint8_t m = math::max<uint8_t>(1, n / 4);
		float z_early = 0.f;
		float zb_early = 0.f;
		float d_early = 0.f;
		float x_early = 0.f;
		double t_early = 0.0;

		float z_late = 0.f;
		float zb_late = 0.f;
		float d_late = 0.f;
		float x_late = 0.f;
		double t_late = 0.0;

		for (uint8_t i = 0; i < m; i++) {
			const Bucket &be = bucketAt(indices[i]);
			z_early += be.z_ref;
			zb_early += be.baro_z_motion;
			d_early += be.d;
			x_early += be.horz_dist;
			t_early += static_cast<double>(be.time_us);

			const Bucket &bl = bucketAt(indices[n - m + i]);
			z_late += bl.z_ref;
			zb_late += bl.baro_z_motion;
			d_late += bl.d;
			x_late += bl.horz_dist;
			t_late += static_cast<double>(bl.time_us);
		}

		const float inv_m = 1.f / static_cast<float>(m);
		const float dz = removeBaroPull((z_late - z_early) * inv_m, (zb_late - zb_early) * inv_m);
		const float dd = (d_late - d_early) * inv_m;
		const float dy = dz + dd;
		const float dx_horz = math::max((x_late - x_early) * inv_m, 0.f);
		const float dt_w = static_cast<float>((t_late - t_early) * static_cast<double>(inv_m) * 1e-6);

		if (dt_w < 0.15f) {
			continue;
		}

		const float s_z = ref.relDispStd(dt_w, acc_noise);

		if (fabsf(dz) < math::max(0.30f, 2.f * s_z)) {
			continue;
		}

		// Require inertially/GNSS-supported vertical velocity so a baro step while hovering cannot mimic climb.
		float v_sum = 0.f;
		float vb_sum = 0.f;

		for (uint8_t i = 0; i < n; i++) {
			const Bucket &b = bucketAt(indices[i]);
			v_sum += b.v_ref;
			vb_sum += b.baro_v_pull;
		}

		const float inv_n = 1.f / static_cast<float>(n);
		const float v_mean = v_sum * inv_n;
		const float vb_mean = vb_sum * inv_n;
		const float v_eff = removeBaroPull(v_mean, vb_mean);

		if (((v_eff * dz) <= 0.f) || (fabsf(v_eff) < 0.25f)) {
			continue;
		}

		float sigmas[kMaxBuckets];
		float d_min = bucketAt(indices[0]).d;
		float d_max = d_min;

		for (uint8_t i = 0; i < n; i++) {
			const Bucket &b = bucketAt(indices[i]);
			sigmas[i] = sqrtf(math::max(b.meas_var, 1e-4f));
			d_min = math::min(d_min, b.d);
			d_max = math::max(d_max, b.d);
		}

		const float sigma_d = computeMedian(sigmas, n);
		const float sigma_delta = sqrtf(s_z * s_z + sigma_d * sigma_d * (2.f * inv_m));

		if (!followsVehicle(dd, dz)) {
			continue;
		}

		const bool strict_stuck = (d_max - d_min) <= 0.05f;

		if (strict_stuck && (fabsf(dz) > (g_t * dx_horz + math::max(0.30f, 2.f * k_gate * s_z)))) {
			return true;
		}

		if (fabsf(dy) > (g_t * dx_horz + math::max(0.20f, 2.f * k_gate * sigma_delta))) {
			return true;
		}
	}

	// Multi-second sustained motion-vs-range check: catches slow or noisy stuck climbs even when
	// baro-only high-EKF2_ACC_NOISE velocity uncertainty exceeds the <=1 s window displacement gate.
	if ((_last_motion_us == time_us) && (_bucket_count > 0) && (time_us >= _stuck_anchor_us) && (_stuck_anchor_us >= min_time_us)) {
		const float dt_a = static_cast<float>(time_us - _stuck_anchor_us) * 1e-6f;

		// Preserve the anchor through a transient, but do not declare a new
		// motion fault on residual pull alone once the vehicle has stopped.
		if (dt_a >= 0.5f && fabsf(ref.v()) >= 0.25f) {
			const Bucket &latest = bucketAt(_bucket_count - 1);
			const float dz_raw = ref.z() - _stuck_anchor_z_ref;
			const float dz_b = ref.baroZPullMotion() - _stuck_anchor_zb;

			// Once range has tracked this motion, preserve its signed displacement
			// even if a pressure transient briefly reverses the raw reference.
			const float dz_inert_a = _motion_tracked ? dz_raw - dz_b : removeBaroPull(dz_raw, dz_b);
			const float dd_a = latest.d - _stuck_anchor_d;
			const float dy_a = dz_inert_a + dd_a;
			const float dx_a = math::max(_horz_dist_cum - _stuck_anchor_horz, 0.f);
			const float s_z_a = ref.relDispStd(dt_a, acc_noise);
			const float r_d_a = math::max(latest.meas_var, 1e-4f);
			const float sigma_d_a = sqrtf(r_d_a);
			const float sigma_delta_a = sqrtf(s_z_a * s_z_a + 2.f * r_d_a);

			if (followsVehicle(dd_a, dz_inert_a, math::max(0.15f, 3.f * sigma_d_a))
			    && (_stuck_anchor_v * dz_inert_a > 0.f)
			    && (fabsf(dy_a) > (g_t * dx_a + math::max(0.40f, 2.f * k_gate * sigma_delta_a)))) {
				return true;
			}
		}
	}

	return false;
}

RangeValidator::ClusterStats RangeValidator::computeClusterStats(uint64_t min_time_us, float terr_grad,
		float k_gate) const
{
	ClusterStats stats{};
	float xs[kMaxBuckets];
	float ys[kMaxBuckets];
	float zbs[kMaxBuckets];
	float sigmas[kMaxBuckets];
	uint64_t prev_t = 0;

	for (uint8_t i = 0; i < _bucket_count; i++) {
		const Bucket &b = bucketAt(i);

		if (b.time_us < min_time_us) {
			continue;
		}

		if (stats.count == 0) {
			stats.first_time_us = b.time_us;

		} else if (b.time_us > prev_t) {
			stats.max_gap_us = math::max(stats.max_gap_us, b.time_us - prev_t);
		}

		prev_t = b.time_us;
		xs[stats.count] = b.horz_dist;
		ys[stats.count] = b.y;
		zbs[stats.count] = b.baro_z_pull;
		sigmas[stats.count] = sqrtf(math::max(b.meas_var, 1e-4f));
		stats.count++;
	}

	if (stats.count == 0) {
		return stats;
	}

	stats.valid = true;

	// Remove baro-pull position drift linearly across the window without depending on range
	// noise, so pressure steps during hover or climb do not inflate scatter or trigger steps.
	const float zb_ref = zbs[stats.count - 1];

	for (uint8_t i = 0; i < stats.count; i++) {
		ys[i] -= (zbs[i] - zb_ref);
	}

	// Fit a slope constrained to [-terr_grad, +terr_grad] over horizontal travel so flying over
	// a valid slope is not misclassified as measurement scatter.
	float slope = 0.f;
	const float g_t = math::max(terr_grad, 0.f);
	const float x_span = xs[stats.count - 1] - xs[0];

	if ((stats.count >= 2) && (g_t > 0.f) && (x_span > 0.05f)) {
		float x_mean = 0.f;
		float y_mean = 0.f;

		for (uint8_t i = 0; i < stats.count; i++) {
			x_mean += xs[i];
			y_mean += ys[i];
		}

		const float inv_c = 1.f / static_cast<float>(stats.count);
		x_mean *= inv_c;
		y_mean *= inv_c;

		float s_xx = 0.f;
		float s_xy = 0.f;

		for (uint8_t i = 0; i < stats.count; i++) {
			const float dx = xs[i] - x_mean;
			s_xx += dx * dx;
			s_xy += dx * (ys[i] - y_mean);
		}

		if (s_xx > 1e-4f) {
			slope = math::constrain(s_xy / s_xx, -g_t, g_t);
		}
	}

	const float x_ref = xs[stats.count - 1];
	float detrended[kMaxBuckets];
	float detrended_copy[kMaxBuckets];

	for (uint8_t i = 0; i < stats.count; i++) {
		detrended[i] = ys[i] - slope * (xs[i] - x_ref);
		detrended_copy[i] = detrended[i];
	}

	stats.y_latest_fit = computeMedian(detrended_copy, stats.count);
	stats.median_sigma_d = computeMedian(sigmas, stats.count);

	float abs_res[kMaxBuckets];
	uint8_t outliers = 0;
	const float outlier_thr = math::max(0.25f, 3.f * k_gate * stats.median_sigma_d);

	for (uint8_t i = 0; i < stats.count; i++) {
		const float r = fabsf(detrended[i] - stats.y_latest_fit);
		abs_res[i] = r;
		stats.max_abs_res = math::max(stats.max_abs_res, r);

		if (r > outlier_thr) {
			outliers++;
		}
	}

	stats.robust_sigma = 1.4826f * computeMedian(abs_res, stats.count);
	stats.outlier_frac = static_cast<float>(outliers) / static_cast<float>(stats.count);
	return stats;
}

RangeValidator::Result RangeValidator::update(uint64_t time_us, float dist_bottom, float meas_var,
		const VerticalReference &ref, float acc_noise, float horz_speed,
		float terr_grad, float k_gate, uint8_t selection_count)
{
	Result res{};
	const float gate = math::max(k_gate, 0.1f);
	const float g_t = math::max(terr_grad, 0.f);
	const float u = PX4_ISFINITE(horz_speed) ? math::max(horz_speed, 0.f) : 0.f;
	const float R_d = math::max(meas_var, 1e-4f);

	if (ref.resetCount() != _last_ref_reset_count) {
		resetOnReferenceReset();
		_last_ref_reset_count = ref.resetCount();
	}

	if (!PX4_ISFINITE(dist_bottom) || !ref.isInitialized()) {
		_state = State::RECOVERY;
		res.state = _state;
		_last_result = res;
		return res;
	}

	const bool ref_healthy = ref.isExternalAidingHealthy(time_us);
	res.ref_healthy = ref_healthy;

	// Source switch clears history and restarts qualification in RECOVERY.
	if (_has_seen_source && (selection_count != _last_selection_count)) {
		clearBuckets();
		resetStuckAnchor();
		_track_valid = false;
		_state = State::RECOVERY;
		_cand_start_us = 0;
		_fault_since_us = 0;
		_aborted_step_count = 0;
		_aborted_step_window_us = 0;
	}

	_has_seen_source = true;
	_last_selection_count = selection_count;

	// Time discontinuity or long outage invalidates the previous terrain track.
	float dt_s = 0.02f;

	if (_last_valid_us > 0) {
		if (time_us < _last_valid_us) {
			clearBuckets();
			resetStuckAnchor();
			_track_valid = false;
			_state = State::RECOVERY;
			_cand_start_us = 0;
			_fault_since_us = 0;

		} else {
			const uint64_t gap_us = time_us - _last_valid_us;
			dt_s = math::constrain(static_cast<float>(gap_us) * 1e-6f, 1e-3f, 0.4f);

			if (gap_us > kGapInvalidateUs) {
				clearBuckets();
				resetStuckAnchor();
				_track_valid = false;
				_cand_start_us = 0;
				_fault_since_us = 0;

				if (_state != State::INCONSISTENT) {
					_state = State::RECOVERY;
				}
			}
		}
	}

	_last_valid_us = time_us;
	_horz_dist_cum += u * dt_s;

	const float z_ref = ref.z();
	const float zb = ref.baroZPull();
	const float y = z_ref + dist_bottom;

	// Without a healthy external vertical reference we cannot validate new consistency or steps,
	// nor should unreferenced samples enter the qualification ring buffer.
	if (!ref_healthy) {
		clearBuckets();
		resetStuckAnchor();
		_cand_start_us = 0;
		_fault_since_us = 0;
		_last_baro_z_pull = zb;

		if (_state == State::STEP) {
			_state = State::RECOVERY;
		}

		res.state = _state;
		res.allow_fusion = false;
		_last_result = res;
		return res;
	}

	if (_track_valid) {
		_track_y += (zb - _last_baro_z_pull);
	}

	_last_baro_z_pull = zb;

	const float zb_motion = ref.baroZPullMotion();
	pushBucket(time_us, z_ref, ref.v(), zb, zb_motion, ref.baroVelPull(), dist_bottom, y, R_d, _horz_dist_cum);

	// Subtract the same pressure correction from velocity and displacement. A baro
	// reversal alone must not reset an established inertial motion segment.
	const float v_eff = ref.v() - ref.baroVelPull();

	if (_last_motion_us && ((time_us - _last_motion_us > kGapInvalidateUs) || (_stuck_anchor_v * v_eff < 0.f))) {
		resetStuckAnchor();
	}

	const bool motion_supported = fabsf(removeBaroPull(ref.v(), ref.baroVelPull())) >= 0.25f;
	const bool continue_motion = _motion_tracked && (v_eff * _stuck_anchor_v > 0.f);

	if (motion_supported || continue_motion) {
		const float dz = (z_ref - _stuck_anchor_z_ref) - (zb_motion - _stuck_anchor_zb);
		const float dd = dist_bottom - _stuck_anchor_d;

		// Require tracking of the displacement, not just a slow drift in the right direction.
		const bool tracking = (fabsf(dd) > math::max(0.25f, 3.f * sqrtf(R_d))) && (fabsf(dd + dz) <= 0.5f * fabsf(dz));

		if ((_last_motion_us == 0) || tracking) {
			_motion_tracked = (_last_motion_us != 0);
			setStuckAnchor(time_us, z_ref, zb_motion, v_eff, dist_bottom);
		}

		_last_motion_us = time_us;
	}

	// 1. Stuck / moving-with-vehicle check has priority over learning and immediately gates fusion.
	const uint64_t motion_min_t = (_state == State::STEP && _cand_start_us > 0) ? _cand_start_us : 0;
	const bool moving_with_vehicle = checkMovingWithVehicle(time_us, motion_min_t, ref, acc_noise, g_t, gate);

	if (moving_with_vehicle) {
		if (_fault_since_us == 0) {
			_fault_since_us = time_us;
		}

		if ((time_us - _fault_since_us) >= kFaultPersistUs) {
			resetStuckAnchor();
			_state = State::INCONSISTENT;
			_track_valid = false;
			_cand_start_us = 0;
		}

		res.state = _state;
		res.allow_fusion = false;
		_last_result = res;
		return res;
	}

	const float w = g_t * u;

	// A confirmed freeze needs evidence of recovery. Do not learn a stationary
	// range again just because the short motion test has lost significance.
	if ((_state == State::INCONSISTENT) && _fault_since_us) {
		const Bucket &first = recoveryWindowStart(time_us);
		const float dd = dist_bottom - first.d;
		const float dt = static_cast<float>(time_us - first.time_us) * 1e-6f;
		const float limit = math::max(0.25f, w);
		const float dv = v_eff - (first.v_ref - first.baro_v_pull);

		// A raw velocity zero crossing alone can be caused by baro. Require
		// corroborating deceleration or sustained motion within the slope bound.
		const bool braking = fabsf(dv) > limit && first.v_ref * dv < 0.f;
		const bool within_slope = fabsf(v_eff) <= limit && fabsf(z_ref - first.z_ref) <= limit * dt;
		const bool stopped_or_on_slope = fabsf(ref.v()) <= limit && (braking || within_slope);
		const bool tracking = fabsf(dd) > 0.15f && (dd * v_eff < 0.f || dd * ref.v() < 0.f);

		if (!stopped_or_on_slope && !tracking) {
			resetStuckAnchor();
			res.state = _state;
			_last_result = res;
			return res;
		}
	}

	_fault_since_us = 0;

	// Compute instant innovation against the active terrain track when available.
	const float tau = math::constrain(0.45f / (1.f + w), 0.08f, 0.45f);
	const float alpha = 1.f - expf(-dt_s / tau);
	const float v_pred = _track_var + (w * dt_s) * (w * dt_s) + (0.03f * 0.03f) * dt_s;
	const float rel_std = ref.relDispStd(dt_s, acc_noise);
	const float S_L = v_pred + R_d + rel_std * rel_std + (w * tau) * (w * tau);
	const float D = math::max(0.20f, 3.f * gate * sqrtf(S_L));

	if (_track_valid) {
		res.innov = _track_y - y;
		res.innov_var = S_L;
		res.test_ratio = (res.innov * res.innov) / (D * D);
	}

	auto mark_inconsistent = [&]() {
		_state = State::INCONSISTENT;
		_track_valid = false;
		_cand_start_us = 0;
	};

	// 2. State transitions
	if (_state == State::INCONSISTENT) {
		// First clean sample starts zero-motion recovery on a fresh bucket window.
		clearBuckets();
		resetStuckAnchor();
		pushBucket(time_us, z_ref, ref.v(), zb, zb_motion, ref.baroVelPull(), dist_bottom, y, R_d, _horz_dist_cum);
		_state = State::RECOVERY;
		_cand_start_us = time_us;
		res.state = _state;
		_last_result = res;
		return res;
	}

	if (_state == State::RECOVERY) {
		if (_cand_start_us == 0) {
			_cand_start_us = time_us;
		}

		const Bucket &first = recoveryWindowStart(time_us);
		const ClusterStats stats = computeClusterStats(first.time_us, g_t, gate);

		if (stats.isScattered(gate)) {
			mark_inconsistent();

		} else if (stats.isPlateau(time_us, gate)) {
			const float dz = removeBaroPull(z_ref - first.z_ref, zb_motion - first.baro_z_motion);
			const float dd = dist_bottom - first.d;
			const float dx = _horz_dist_cum - first.horz_dist;
			const bool frozen = motion_supported && v_eff * dz > 0.f && fabsf(dz) >= 0.25f
					    && followsVehicle(dd, dz) && fabsf(dz + dd) > g_t * dx + 0.20f;

			if (frozen) {
				if ((time_us - _cand_start_us) >= kMaxStepWaitUs) {
					mark_inconsistent();
				}

			} else {
				_track_y = stats.y_latest_fit;
				_track_var = math::max(R_d, stats.robust_sigma * stats.robust_sigma);
				_track_valid = true;
				_state = State::CONSISTENT;
				_cand_start_us = 0;

				res.innov = _track_y - y;
				res.innov_var = S_L;
				res.test_ratio = (res.innov * res.innov) / (D * D);
				res.allow_fusion = true;
			}

		} else if ((time_us - _cand_start_us) >= kMaxStepWaitUs) {
			mark_inconsistent();
		}

		res.state = _state;
		_last_result = res;
		return res;
	}

	if (_state == State::CONSISTENT) {
		if (res.test_ratio <= 1.f) {
			const uint64_t win_start = (time_us > kConfirmDurationUs) ? (time_us - kConfirmDurationUs) : 0;
			const ClusterStats stats = computeClusterStats(win_start, g_t, gate);

			if (stats.isScattered(gate)) {
				mark_inconsistent();

			} else {
				_track_y -= alpha * res.innov;
				_track_var = (1.f - alpha) * (1.f - alpha) * v_pred + alpha * alpha * R_d;
				res.allow_fusion = true;
			}

		} else {
			// Outside instant gate: freeze track and open step candidate window.
			_state = State::STEP;
			_cand_start_us = time_us;
			_cand_entry_gate = D;
			_cand_entry_horz = _horz_dist_cum;
		}

		res.state = _state;
		_last_result = res;
		return res;
	}

	// _state == State::STEP
	const float allowed_band = _cand_entry_gate + g_t * math::max(_horz_dist_cum - _cand_entry_horz, 0.f);

	if (fabsf(y - _track_y) <= allowed_band) {
		// Returned to old terrain band: tolerate an isolated spike, reject repeated chatter.
		if ((_aborted_step_window_us == 0) || ((time_us - _aborted_step_window_us) > kMaxStepWaitUs)) {
			_aborted_step_window_us = time_us;
			_aborted_step_count = 1;

		} else {
			_aborted_step_count++;
		}

		if (_aborted_step_count >= 3) {
			mark_inconsistent();
			_aborted_step_count = 0;
			_aborted_step_window_us = 0;

		} else {
			_state = State::CONSISTENT;
			_cand_start_us = 0;
			res.allow_fusion = true;
		}

		res.state = _state;
		_last_result = res;
		return res;
	}

	if (_cand_start_us == 0) {
		_cand_start_us = time_us;
	}

	const ClusterStats stats = computeClusterStats(_cand_start_us, g_t, gate);

	if (stats.isScattered(gate)) {
		mark_inconsistent();

	} else if (stats.isPlateau(time_us, gate) && (fabsf(stats.y_latest_fit - _track_y) > allowed_band)) {
		res.step_confirmed = true;
		res.step_delta_terrain = stats.y_latest_fit - _track_y;
		res.step_dist_bottom = stats.y_latest_fit - z_ref;
		res.step_var = math::max(R_d, stats.robust_sigma * stats.robust_sigma);

		_track_y = stats.y_latest_fit;
		_track_var = res.step_var;
		_state = State::CONSISTENT;
		_cand_start_us = 0;
		_aborted_step_count = 0;
		_aborted_step_window_us = 0;

	} else if ((time_us - _cand_start_us) >= kMaxStepWaitUs) {
		mark_inconsistent();
	}

	res.state = _state;
	_last_result = res;
	return res;
}

} // namespace estimator
