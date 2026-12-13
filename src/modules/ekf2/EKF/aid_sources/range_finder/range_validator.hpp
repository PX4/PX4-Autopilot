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

#pragma once

#include <stdint.h>
#include <mathlib/mathlib.h>

namespace estimator
{

// Independent 3-state vertical reference (z_ref, v_ref, residual accel bias b_ref in NED, Down positive).
// Driven only by IMU vertical specific force, raw baro height, and raw GNSS vertical velocity.
// Never accepts range finder or optical flow measurements.
class VerticalReference
{
public:
	void reset();

	void predict(uint64_t time_us, float delta_vel_down, float dt_s, float acc_noise, bool in_air, bool at_rest);
	void fuseBaro(uint64_t time_us, float baro_alt_up, float baro_noise, bool baro_reset, bool in_air, bool at_rest);
	void fuseGnssVelDown(uint64_t time_us, float vel_down, float sacc, float gps_v_noise);

	bool isInitialized() const { return _initialized; }
	bool isExternalAidingHealthy(uint64_t time_us) const;
	uint64_t lastExternalUpdateUs() const { return _last_ext_update_us; }
	uint32_t resetCount() const { return _reset_count; }
	float z() const { return _z; }
	float v() const { return _v; }
	float baroZPull() const { return _baro_z_track; }
	float baroZPullMotion() const { return _baro_z_motion; }
	float baroVelPull() const { return _baro_v_motion; }
	float relDispStd(float dt_window_s, float acc_noise) const;

private:
	bool scalarUpdate(float h0, float h1, float meas, float meas_var, float gate_sigma, bool is_baro);

	static constexpr uint64_t kMaxDtUs = 100000;
	static constexpr uint64_t kExtTimeoutUs = 2000000;
	static constexpr uint64_t kTakeoffGndEffectUs = 1000000;
	static constexpr uint8_t kMinBaroUpdates = 5;
	static constexpr float kMinAccNoise = 0.30f;
	static constexpr float kResidualBiasSigma = 0.05f;
	static constexpr float kInitBiasSigma = 0.20f;
	static constexpr float kBiasRwSigma = 0.015f;
	static constexpr float kMaxAccelBias = 0.50f;
	static constexpr float kBiasInnovScale = 0.60f;
	static constexpr float kMaxVelStd = 2.0f;
	static constexpr float kBaroTrackTauS = 40.f;
	static constexpr float kBaroTrackOppTauS = 2.f;
	static constexpr float kBaroMotionTauS = 10.f;

	float _z{0.f};
	float _v{0.f};
	float _b{0.f};
	float _p[3][3] {{1.f, 0.f, 0.f}, {0.f, 9.f, 0.f}, {0.f, 0.f, kInitBiasSigma * kInitBiasSigma}};
	float _baro_z_track{0.f};
	float _baro_v_track{0.f};
	float _baro_z_motion{0.f};
	float _baro_v_motion{0.f};

	float _baro_offset{0.f};
	bool _baro_anchored{false};
	bool _initialized{false};
	bool _in_air_prev{false};

	uint32_t _reset_count{0};
	uint64_t _last_predict_us{0};
	uint64_t _last_ext_update_us{0};
	uint64_t _takeoff_time_us{0};
	uint8_t _ext_obs_count{0};
};

// Validates downward range measurements against VerticalReference motion.
// Replaces the legacy kinematic consistency, fog, and stuck checks.
class RangeValidator
{
public:
	enum class State : uint8_t {
		RECOVERY = 0,
		CONSISTENT = 1,
		STEP = 2,
		INCONSISTENT = 3,
	};

	struct Result {
		State state{State::RECOVERY};
		bool ref_healthy{false};       ///< true when VerticalReference has healthy external aiding
		bool allow_fusion{false};      ///< true when safe to fuse this sample (false during suspected motion fault)
		bool step_confirmed{false};
		float step_delta_terrain{0.f}; ///< signed Down change (negative when terrain steps higher)
		float step_dist_bottom{NAN};   ///< confirmed HAGL at current sample (m)
		float step_var{0.f};           ///< conservative reset variance (m^2)
		float innov{NAN};              ///< L - y (m)
		float innov_var{NAN};          ///< S_L (m^2)
		float test_ratio{NAN};         ///< i_L^2 / D^2 (dimensionless)
	};

	void reset();
	void resetOnReferenceReset();
	void onInvalidSample(uint64_t time_us);

	Result update(uint64_t time_us, float dist_bottom, float meas_var,
		      const VerticalReference &ref, float acc_noise, float horz_speed,
		      float terr_grad, float k_gate, uint8_t selection_count);

	State state() const { return _state; }
	bool isConsistent() const { return _state == State::CONSISTENT; }
	float lastInnov() const { return _last_result.innov; }
	float lastInnovVar() const { return _last_result.innov_var; }
	float lastTestRatio() const { return _last_result.test_ratio; }

private:
	struct Bucket {
		uint64_t time_us{0};
		float z_ref{0.f};
		float v_ref{0.f};
		float baro_z_pull{0.f};
		float baro_z_motion{0.f};
		float baro_v_pull{0.f};
		float d{0.f};
		float y{0.f};
		float meas_var{0.f};
		float horz_dist{0.f};
	};

	struct ClusterStats {
		float y_latest_fit{0.f};
		float robust_sigma{0.f};
		float max_abs_res{0.f};
		float median_sigma_d{0.f};
		float outlier_frac{0.f};
		uint64_t first_time_us{0};
		uint64_t max_gap_us{0};
		uint8_t count{0};
		bool valid{false};

		bool isScattered(float gate) const
		{
			return valid && (count >= 5)
			       && ((robust_sigma > math::max(0.15f, 2.5f * gate * median_sigma_d)) || (outlier_frac >= 0.40f));
		}

		bool isPlateau(uint64_t time_us, float gate) const
		{
			return valid && (count >= kMinConfirmBuckets)
			       && (time_us >= first_time_us) && ((time_us - first_time_us) >= kConfirmDurationUs)
			       && (max_gap_us <= kMaxStepGapUs)
			       && (robust_sigma <= math::max(0.08f, 1.5f * gate * median_sigma_d))
			       && (max_abs_res <= math::max(0.20f, 3.f * gate * median_sigma_d));
		}
	};

	static constexpr uint8_t kMaxBuckets = 24;
	static constexpr uint64_t kBucketPeriodUs = 50000;
	static constexpr uint64_t kGapInvalidateUs = 400000;
	static constexpr uint64_t kMaxStepGapUs = 200000;
	static constexpr uint64_t kConfirmDurationUs = 500000;
	static constexpr uint64_t kMaxStepWaitUs = 1000000;
	static constexpr uint64_t kFaultPersistUs = 150000;
	static constexpr uint8_t kMinConfirmBuckets = 4;

	void clearBuckets();
	void resetStuckAnchor();
	void setStuckAnchor(uint64_t time_us, float z_ref, float zb, float v_ref, float dist_bottom);
	void pushBucket(uint64_t time_us, float z_ref, float v_ref, float baro_z_pull, float baro_z_motion,
			float baro_v_pull, float d, float y, float meas_var, float horz_dist);
	const Bucket &bucketAt(uint8_t age_from_oldest) const;

	bool checkMovingWithVehicle(uint64_t time_us, uint64_t min_time_us, const VerticalReference &ref,
				    float acc_noise, float terr_grad, float k_gate) const;
	ClusterStats computeClusterStats(uint64_t min_time_us, float terr_grad, float k_gate) const;
	const Bucket &recoveryWindowStart(uint64_t time_us) const;
	static float computeMedian(float *vals, uint8_t n);

	Bucket _buckets[kMaxBuckets] {};
	uint8_t _bucket_head{0};
	uint8_t _bucket_count{0};
	uint64_t _last_bucket_start_us{0};

	State _state{State::RECOVERY};
	Result _last_result{};

	float _track_y{0.f};
	float _track_var{0.f};
	float _last_baro_z_pull{0.f};
	bool _track_valid{false};

	float _horz_dist_cum{0.f};
	float _cand_entry_gate{0.f};
	float _cand_entry_horz{0.f};

	uint64_t _last_valid_us{0};
	uint64_t _cand_start_us{0};
	uint64_t _fault_since_us{0};
	uint64_t _aborted_step_window_us{0};
	uint8_t _aborted_step_count{0};
	uint32_t _last_ref_reset_count{0};
	uint8_t _last_selection_count{0};
	bool _has_seen_source{false};

	bool _motion_tracked{false}; ///< range followed the current vertical motion before the latest anchor
	uint64_t _last_motion_us{0};
	uint64_t _stuck_anchor_us{0};
	float _stuck_anchor_z_ref{0.f};
	float _stuck_anchor_zb{0.f};
	float _stuck_anchor_horz{0.f};
	float _stuck_anchor_v{0.f};
	float _stuck_anchor_d{0.f};
};

} // namespace estimator
