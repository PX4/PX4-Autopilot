/****************************************************************************
 *
 *   Copyright (c) 2019-2023 PX4 Development Team. All rights reserved.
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

#include "estimatorCheck.hpp"

using namespace time_literals;

EstimatorChecks::EstimatorChecks()
{
	// initially set to failed
	_last_lpos_fail_time_us = hrt_absolute_time();
	_last_lpos_relaxed_fail_time_us = _last_lpos_fail_time_us;
	_last_gpos_fail_time_us = _last_lpos_fail_time_us;
	_last_lvel_fail_time_us = _last_lpos_fail_time_us;
}

void EstimatorChecks::checkAndReport(const Context &context, Report &reporter)
{
	vehicle_gnss_s vehicle_gnss;

	if (_vehicle_gnss_sub.copy(&vehicle_gnss)) {
		checkGnss(context, reporter, vehicle_gnss);

	} else {
		vehicle_gnss = {};
	}

	vehicle_local_position_s lpos;

	if (!_vehicle_local_position_sub.copy(&lpos)) {
		lpos = {};
	}

	bool pre_flt_fail_innov_vel_horiz = false;
	bool pre_flt_fail_innov_pos_horiz = false;
	bool missing_data = false;
	const NavModes required_groups = (NavModes)reporter.failsafeFlags().mode_req_attitude;

	// Without a report from the estimator, GNSS counts as not in use
	estimator_status_flags_s estimator_status_flags{};
	estimator_status_flags.gnss_fusion_state = estimator_status_flags_s::GNSS_FUSION_INACTIVE;

	// Change topics to primary estimator instance
	if ((_param_sens_imu_mode.get() == 0) || (_param_sens_imu_mode.get() == 3)) { // multi-ekf
		estimator_selector_status_s estimator_selector_status;

		if (_estimator_selector_status_sub.copy(&estimator_selector_status)) {
			bool instance_changed = _estimator_status_sub.ChangeInstance(estimator_selector_status.primary_instance)
						&& _estimator_sensor_bias_sub.ChangeInstance(estimator_selector_status.primary_instance)
						&& _estimator_status_flags_sub.ChangeInstance(estimator_selector_status.primary_instance);

			if (!instance_changed) {
				missing_data = true;
			}

		} else {
			missing_data = true;
		}
	}

	if (!missing_data) {
		estimator_status_flags_s flags;

		if (_estimator_status_flags_sub.copy(&flags) && (hrt_elapsed_time(&flags.timestamp) < kEstimatorStatusFlagsTimeout)) {
			estimator_status_flags = flags;
		}

		estimator_status_s estimator_status;

		if (_estimator_status_sub.copy(&estimator_status)) {
			pre_flt_fail_innov_vel_horiz = estimator_status.pre_flt_fail_innov_vel_horiz;
			pre_flt_fail_innov_pos_horiz = estimator_status.pre_flt_fail_innov_pos_horiz;

			checkEstimatorStatus(context, reporter, estimator_status, estimator_status_flags, vehicle_gnss, required_groups);
			checkEstimatorStatusFlags(context, reporter, estimator_status, lpos);

		} else {
			missing_data = true;
		}
	}

	param_t param_ekf2_en_handle = param_find_no_notification("EKF2_EN");
	int32_t param_ekf2_en = 0;

	if (param_ekf2_en_handle != PARAM_INVALID) {
		param_get(param_ekf2_en_handle, &param_ekf2_en);
	}

	if (missing_data && (param_ekf2_en == 1)) {
		if (_estimator_status_sub.advertised()) {
			/* EVENT
			 */
			reporter.armingCheckFailure(required_groups, health_component_t::local_position_estimate,
						    events::ID("check_estimator_missing_data"),
						    events::Log::Info, "Waiting for estimator to initialize");
		}

	} else {
		reporter.setIsPresent(health_component_t::local_position_estimate);
		checkSensorBias(context, reporter, required_groups);
	}

	// set mode requirements
	setModeRequirementFlags(context, pre_flt_fail_innov_vel_horiz, pre_flt_fail_innov_pos_horiz, lpos,
				vehicle_gnss, estimator_status_flags, reporter.failsafeFlags(), reporter);

	lowPositionAccuracy(context, reporter, lpos);
}

void EstimatorChecks::checkEstimatorStatus(const Context &context, Report &reporter,
		const estimator_status_s &estimator_status, const estimator_status_flags_s &estimator_status_flags,
		const vehicle_gnss_s &vehicle_gnss, NavModes required_groups)
{
	checkInnovationsPreflight(context, reporter, estimator_status, required_groups);
	checkMagneticInterferencePreflight(context, reporter, estimator_status, required_groups);

	// If GPS aiding is required, declare fault condition if the required GPS quality checks are failing
	if (_param_sys_has_gps.get()) {
		checkGnssFusion(context, reporter, estimator_status, estimator_status_flags, vehicle_gnss);
	}
}

void EstimatorChecks::checkInnovationsPreflight(const Context &context, Report &reporter,
		const estimator_status_s &estimator_status, NavModes required_groups)
{
	// Skip the checks to avoid warnings during calibration (they recover once the vehicle is still again)
	if (context.isArmed() || context.status().calibration_enabled) {
		return;
	}

	// Heading is required to arm for all modes that need any form of local position, plus FW AUTO_TAKEOFF
	const NavModes heading_required_groups = (NavModes)(
				reporter.failsafeFlags().mode_req_local_position |
				reporter.failsafeFlags().mode_req_local_position_relaxed |
				(1u << vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF));

	// Only the first failing innovation is reported
	if (estimator_status.pre_flt_fail_innov_heading) {
		/* EVENT
		 * @description
		 * Recalibrate compass or perform manual heading reset.
		 */
		reporter.armingCheckFailure(heading_required_groups, health_component_t::local_position_estimate,
					    events::ID("check_estimator_heading_not_stable"),
					    events::Log::Error, "Heading estimate invalid");

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: heading estimate invalid");
		}

	} else if (estimator_status.pre_flt_fail_innov_vel_horiz) {
		/* EVENT
		 */
		reporter.armingCheckFailure(required_groups, health_component_t::local_position_estimate,
					    events::ID("check_estimator_hor_vel_not_stable"),
					    events::Log::Error, "Horizontal velocity unstable");

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: horizontal velocity unstable");
		}

	} else if (estimator_status.pre_flt_fail_innov_vel_vert) {
		/* EVENT
		 */
		reporter.armingCheckFailure(required_groups, health_component_t::local_position_estimate,
					    events::ID("check_estimator_vert_vel_not_stable"),
					    events::Log::Error, "Vertical velocity unstable");

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: vertical velocity unstable");
		}

	} else if (estimator_status.pre_flt_fail_innov_pos_horiz) {
		/* EVENT
		 */
		reporter.armingCheckFailure(required_groups, health_component_t::local_position_estimate,
					    events::ID("check_estimator_hor_pos_not_stable"),
					    events::Log::Error, "Horizontal position unstable");

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: horizontal position unstable");
		}

	} else if (estimator_status.pre_flt_fail_innov_height) {
		/* EVENT
		 */
		reporter.armingCheckFailure(required_groups, health_component_t::local_position_estimate,
					    events::ID("check_estimator_hgt_not_stable"),
					    events::Log::Error, "Height estimate not stable");

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: height estimate not stable");
		}
	}
}

void EstimatorChecks::checkMagneticInterferencePreflight(const Context &context, Report &reporter,
		const estimator_status_s &estimator_status, NavModes required_groups)
{
	if (!_param_com_arm_mag_str.get() || context.isArmed() || !estimator_status.pre_flt_fail_mag_field_disturbed) {
		return;
	}

	const MagArmingCheck mag_arming_check = static_cast<MagArmingCheck>(_param_com_arm_mag_str.get());

	// optional unless arming is denied
	const NavModes required_groups_mag = (mag_arming_check == MagArmingCheck::DenyArming) ? required_groups : NavModes::None;

	/* EVENT
	 * @description
	 * <profile name="dev">
	 * Measured strength: {1:.3}, expected: {2:.3} ± <param>EKF2_MAG_CHK_STR</param>
	 * Measured inclination: {3:.3}, expected: {4:.3} ± <param>EKF2_MAG_CHK_INC</param>
	 * This check can be configured via <param>COM_ARM_MAG_STR</param> and <param>EKF2_MAG_CHECK</param> parameters.
	 * </profile>
	 */
	reporter.armingCheckFailure<float, float, float, float>(required_groups_mag,
			health_component_t::local_position_estimate,
			events::ID("check_estimator_mag_interference"),
			events::Log::Warning, "Strong magnetic interference",
			estimator_status.mag_strength_gs, estimator_status.mag_strength_ref_gs,
			estimator_status.mag_inclination_deg, estimator_status.mag_inclination_ref_deg);

	if (reporter.mavlink_log_pub()) {
		const char *message = "Preflight%s: Strong magnetic interference";

		if (mag_arming_check == MagArmingCheck::DenyArming) {
			mavlink_log_critical(reporter.mavlink_log_pub(), message, " Fail");

		} else {
			mavlink_log_warning(reporter.mavlink_log_pub(), message, "");
		}
	}
}

void EstimatorChecks::checkGnssFusion(const Context &context, Report &reporter, const estimator_status_s &estimator_status,
				      const estimator_status_flags_s &estimator_status_flags, const vehicle_gnss_s &vehicle_gnss)
{
	const bool gnss_fused = estimator_status.control_mode_flags & (1 << estimator_status_s::CS_GNSS_POS);

	// The checks that decide whether the sample is usable
	const uint16_t deciding_checks = vehicle_gnss.strict ? vehicle_gnss.failed_strict_checks
					 : vehicle_gnss.failed_relaxed_checks;

	// A sample is marked usable again only after its checks passed for a while, and the estimator, a sample delay
	// behind, keeps fusing for longer still, so the check that kept GNSS out may have passed again by the time the
	// position goes. Each check is remembered for a while after it last failed, on its own, so one that keeps failing
	// doesn't keep the others alive.
	for (int i = 0; i < kNumGnssChecks; i++) {
		if (deciding_checks & (1 << i)) {
			_last_gnss_check_fail_time_us[i] = vehicle_gnss.timestamp;
		}
	}

	// The receiver's checks are reported only while the estimator intends to use GNSS and has data. A receiver
	// the estimator ignores must not block arming.
	const uint8_t gnss_fusion_state = estimator_status_flags.gnss_fusion_state;
	const bool gnss_checks_apply = (gnss_fusion_state != estimator_status_flags_s::GNSS_FUSION_INACTIVE)
				       && (gnss_fusion_state != estimator_status_flags_s::GNSS_FUSION_NO_DATA);
	const uint16_t failed_checks = gnss_checks_apply ? deciding_checks : 0;

	if (gnss_fused) {
		reporter.setIsPresent(health_component_t::gps); // should be based on the sensor data directly
		_last_gnss_fusion_time_us = hrt_absolute_time();
	}

	reportGnssFusionChange(context, reporter, gnss_fused);
	reportGnssInterference(reporter, failed_checks);

	if (!context.isArmed()) {
		reportGnssPreflight(reporter, gnss_fusion_state, failed_checks);
	}
}

void EstimatorChecks::reportGnssFusionChange(const Context &context, Report &reporter, bool gnss_fused)
{
	if (context.isArmed()) {

		if (_gps_was_fused && !gnss_fused) {
			if (reporter.mavlink_log_pub()) {
				mavlink_log_warning(reporter.mavlink_log_pub(), "GNSS data fusion stopped\t");
			}

			// only report this failure as critical if not already in a local position invalid state
			events::Log log_level = reporter.failsafeFlags().local_position_invalid ? events::Log::Info : events::Log::Error;
			events::send(events::ID("check_estimator_gnss_fusion_stopped"), {log_level, events::LogInternal::Info},
				     "GNSS data fusion stopped");

		} else if (!_gps_was_fused && gnss_fused) {

			if (reporter.mavlink_log_pub()) {
				mavlink_log_info(reporter.mavlink_log_pub(), "GNSS data fusion started\t");
			}

			events::send(events::ID("check_estimator_gnss_fusion_started"), {events::Log::Info, events::LogInternal::Info},
				     "GNSS data fusion started");
		}
	}

	_gps_was_fused = gnss_fused;
}

void EstimatorChecks::reportGnssInterference(Report &reporter, uint16_t failed_checks)
{
	// Each is reported once, when it starts
	const bool spoofed = failed_checks & vehicle_gnss_s::CHECK_SPOOFED;

	if (spoofed && !_gnss_spoofed) {
		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "GNSS signal spoofed\t");
		}

		events::send(events::ID("check_estimator_gnss_warning_spoofing"), {events::Log::Alert, events::LogInternal::Info},
			     "GNSS signal spoofed");
	}

	_gnss_spoofed = spoofed;

	const bool jammed = failed_checks & vehicle_gnss_s::CHECK_JAMMED;

	if (jammed && !_gnss_jammed) {
		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "GNSS signal jammed\t");
		}

		events::send(events::ID("check_estimator_gnss_warning_jamming"), {events::Log::Alert, events::LogInternal::Info},
			     "GNSS signal jammed");
	}

	_gnss_jammed = jammed;
}

void EstimatorChecks::reportGnssPreflight(Report &reporter, uint8_t gnss_fusion_state, uint16_t failed_checks)
{
	const bool rejected = (gnss_fusion_state == estimator_status_flags_s::GNSS_FUSION_REJECTED)
			      || (gnss_fusion_state == estimator_status_flags_s::GNSS_FUSION_VEL_LIMIT);

	if ((failed_checks == 0) && !rejected) {
		return;
	}

	// What COM_ARM_WO_GPS makes of a failing check: the modes it blocks and how loudly it is reported
	NavModesMessageFail required_modes;
	events::Log log_level;

	switch (static_cast<GnssArmingCheck>(_param_com_arm_wo_gps.get())) {
	default:

	/* FALLTHROUGH */
	case GnssArmingCheck::DenyArming:
		required_modes.message_modes = required_modes.fail_modes = NavModes::All;
		log_level = events::Log::Error;
		break;

	case GnssArmingCheck::WarningOnly:
		required_modes.message_modes = (NavModes)(reporter.failsafeFlags().mode_req_local_position
					       | reporter.failsafeFlags().mode_req_local_position_relaxed
					       | reporter.failsafeFlags().mode_req_global_position);
		// Only warn and don't block arming because there could still be a valid position estimate from another source e.g. optical flow, VIO
		required_modes.fail_modes = NavModes::None;
		log_level = events::Log::Warning;
		break;

	case GnssArmingCheck::Disabled:
		required_modes.message_modes = required_modes.fail_modes = NavModes::None;
		log_level = events::Log::Disabled;
		break;
	}

	// Only report the first failure to avoid spamming
	const char *message = nullptr;

	if (failed_checks & vehicle_gnss_s::CHECK_FIX) {
		message = "Preflight%s: GPS fix too low";
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * Can be configured with <param>GNSS_CHECK</param> and <param>COM_ARM_WO_GPS</param>.
		 * </profile>
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_fix_too_low"),
					    log_level, "GPS fix too low");

	} else if (failed_checks & vehicle_gnss_s::CHECK_NSATS) {
		message = "Preflight%s: not enough GPS Satellites";
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * Can be configured with <param>GNSS_CHECK</param> and <param>COM_ARM_WO_GPS</param>.
		 * </profile>
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_num_sats_too_low"),
					    log_level, "Not enough GPS Satellites");

	} else if (failed_checks & vehicle_gnss_s::CHECK_PDOP) {
		message = "Preflight%s: GPS PDOP too high";
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * Can be configured with <param>GNSS_CHECK</param> and <param>COM_ARM_WO_GPS</param>.
		 * </profile>
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_pdop_too_high"),
					    log_level, "GPS PDOP too high");

	} else if (failed_checks & vehicle_gnss_s::CHECK_EPH) {
		message = "Preflight%s: GPS Horizontal Pos Error too high";
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * Can be configured with <param>GNSS_CHECK</param> and <param>COM_ARM_WO_GPS</param>.
		 * </profile>
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_hor_pos_err_too_high"),
					    log_level, "GPS Horizontal Position Error too high");

	} else if (failed_checks & vehicle_gnss_s::CHECK_EPV) {
		message = "Preflight%s: GPS Vertical Pos Error too high";
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * Can be configured with <param>GNSS_CHECK</param> and <param>COM_ARM_WO_GPS</param>.
		 * </profile>
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_vert_pos_err_too_high"),
					    log_level, "GPS Vertical Position Error too high");

	} else if (failed_checks & vehicle_gnss_s::CHECK_SACC) {
		message = "Preflight%s: GPS Speed Accuracy too low";
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * Can be configured with <param>GNSS_CHECK</param> and <param>COM_ARM_WO_GPS</param>.
		 * </profile>
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_speed_acc_too_low"),
					    log_level, "GPS Speed Accuracy too low");

	} else if (failed_checks & vehicle_gnss_s::CHECK_HDRIFT) {
		message = "Preflight%s: GPS Horizontal Pos Drift too high";
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * Can be configured with <param>GNSS_CHECK</param> and <param>COM_ARM_WO_GPS</param>.
		 * </profile>
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_hor_pos_drift_too_high"),
					    log_level, "GPS Horizontal Position Drift too high");

	} else if (failed_checks & vehicle_gnss_s::CHECK_VDRIFT) {
		message = "Preflight%s: GPS Vertical Pos Drift too high";
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * Can be configured with <param>GNSS_CHECK</param> and <param>COM_ARM_WO_GPS</param>.
		 * </profile>
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_vert_pos_drift_too_high"),
					    log_level, "GPS Vertical Position Drift too high");

	} else if (failed_checks & vehicle_gnss_s::CHECK_HSPEED) {
		message = "Preflight%s: GPS Hor Speed Drift too high";
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * Can be configured with <param>GNSS_CHECK</param> and <param>COM_ARM_WO_GPS</param>.
		 * </profile>
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_hor_speed_drift_too_high"),
					    log_level, "GPS Horizontal Speed Drift too high");

	} else if (failed_checks & vehicle_gnss_s::CHECK_VSPEED) {
		message = "Preflight%s: GPS Vert Speed Drift too high";
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * Can be configured with <param>GNSS_CHECK</param> and <param>COM_ARM_WO_GPS</param>.
		 * </profile>
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_vert_speed_drift_too_high"),
					    log_level, "GPS Vertical Speed Drift too high");

	} else if (failed_checks & vehicle_gnss_s::CHECK_SPOOFED) {
		message = "Preflight%s: GPS signal spoofed";
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * Can be configured with <param>GNSS_CHECK</param> and <param>COM_ARM_WO_GPS</param>.
		 * </profile>
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_spoofed"),
					    log_level, "GPS signal spoofed");

	} else if (failed_checks & vehicle_gnss_s::CHECK_JAMMED) {
		message = "Preflight%s: GPS signal jammed";
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * Can be configured with <param>GNSS_CHECK</param> and <param>COM_ARM_WO_GPS</param>.
		 * </profile>
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_jammed"),
					    log_level, "GPS signal jammed");

	} else if (failed_checks & vehicle_gnss_s::CHECK_HKIN) {
		message = "Preflight%s: GPS position inconsistent with velocity";
		/* EVENT
		 * @description
		 * The change of the reported horizontal position does not match the reported velocity, as with multipath.
		 *
		 * <profile name="dev">
		 * Can be configured with <param>GNSS_REQ_HKIN</param>, <param>GNSS_CHECK</param> and <param>COM_ARM_WO_GPS</param>.
		 * </profile>
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_hkin"),
					    log_level, "GPS position inconsistent with velocity");

	} else if (rejected) {
		message = "Preflight%s: Estimator not using GPS";
		/* EVENT
		 * @description
		 * The receiver passes its checks, but the estimator rejects its samples: they disagree with the estimate,
		 * or report a velocity above <param>EKF2_VEL_LIM</param>.
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_not_fusing"),
					    log_level, "Estimator not using GPS");

	} else {
		// if we land here there was a new flag added and the code not updated. Show a generic message.
		message = "Preflight%s: Poor GPS Quality";
		/* EVENT
		 */
		reporter.armingCheckFailure(required_modes, health_component_t::gps,
					    events::ID("check_estimator_gps_generic"),
					    log_level, "Poor GPS Quality");
	}

	if (reporter.mavlink_log_pub()) {
		if (log_level == events::Log::Error) {
			mavlink_log_critical(reporter.mavlink_log_pub(), message, " Fail");

		} else if (log_level == events::Log::Warning) {
			mavlink_log_warning(reporter.mavlink_log_pub(), message, "");
		}
	}
}

void EstimatorChecks::checkSensorBias(const Context &context, Report &reporter, NavModes required_groups)
{
	// Skip the check to avoid warnings during calibration
	if (context.status().calibration_enabled) {
		return;
	}

	// _estimator_sensor_bias_sub instance got changed above already
	estimator_sensor_bias_s bias;

	if (!_estimator_sensor_bias_sub.copy(&bias) || (hrt_elapsed_time(&bias.timestamp) >= 30_s)) {
		return;
	}

	// check accelerometer bias estimates
	if (bias.accel_bias_valid) {
		const float ekf_ab_test_limit = 0.75f * bias.accel_bias_limit;

		for (int axis_index = 0; axis_index < 3; axis_index++) {
			// allow for higher uncertainty in estimates for axes that are less observable to prevent false positives
			// adjust test threshold by 3-sigma
			const float test_uncertainty = 3.0f * sqrtf(fmaxf(bias.accel_bias_variance[axis_index], 0.0f));

			if (fabsf(bias.accel_bias[axis_index]) > ekf_ab_test_limit + test_uncertainty) {
				/* EVENT
				 * @description
				 * An accelerometer recalibration might help.
				 *
				 * <profile name="dev">
				 * Axis {1}: |{2:.8}| \> {3:.8} + {4:.8}
				 *
				 * This check can be configured via <param>EKF2_ABL_LIM</param> parameter.
				 * </profile>
				 */
				reporter.armingCheckFailure<uint8_t, float, float, float>(required_groups, health_component_t::local_position_estimate,
						events::ID("check_estimator_high_accel_bias"),
						events::Log::Error, "High Accelerometer Bias", axis_index,
						bias.accel_bias[axis_index], ekf_ab_test_limit, test_uncertainty);

				if (reporter.mavlink_log_pub()) {
					mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: High Accelerometer Bias");
				}

				return; // avoid showing more than one error
			}
		}
	}

	// check gyro bias estimates
	if (bias.gyro_bias_valid) {
		const float ekf_gb_test_limit = 0.75f * bias.gyro_bias_limit;

		for (int axis_index = 0; axis_index < 3; axis_index++) {
			// allow for higher uncertainty in estimates for axes that are less observable to prevent false positives
			// adjust test threshold by 3-sigma
			const float test_uncertainty = 3.0f * sqrtf(fmaxf(bias.gyro_bias_variance[axis_index], 0.0f));

			if (fabsf(bias.gyro_bias[axis_index]) > ekf_gb_test_limit + test_uncertainty) {
				/* EVENT
				 * @description
				 * A Gyro recalibration might help.
				 *
				 * <profile name="dev">
				 * Axis {1}: |{2:.8}| \> {3:.8} + {4:.8}
				 *
				 * This check can be configured via <param>EKF2_ABL_GYRLIM</param> parameter.
				 * </profile>
				 */
				reporter.armingCheckFailure<uint8_t, float, float, float>(required_groups, health_component_t::local_position_estimate,
						events::ID("check_estimator_high_gyro_bias"),
						events::Log::Error, "High Gyro Bias", axis_index,
						bias.gyro_bias[axis_index], ekf_gb_test_limit, test_uncertainty);

				if (reporter.mavlink_log_pub()) {
					mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: High Gyro Bias");
				}

				return; // avoid showing more than one error
			}
		}
	}
}

void EstimatorChecks::checkEstimatorStatusFlags(const Context &context, Report &reporter,
		const estimator_status_s &estimator_status, const vehicle_local_position_s &lpos)
{
	estimator_status_flags_s estimator_status_flags;

	if (!_estimator_status_flags_sub.copy(&estimator_status_flags)) {
		return;
	}

	// Check for a magnetometer fault and notify the user
	if (estimator_status_flags.cs_mag_fault) {
		/* EVENT
		 * @description
		 * Land and calibrate the compass.
		 */
		reporter.armingCheckFailure(NavModes::All, health_component_t::local_position_estimate,
					    events::ID("check_estimator_mag_fault"),
					    events::Log::Critical, "Stopping compass use");

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "Compass needs calibration - Land now!\t");
		}
	}

	if (estimator_status_flags.cs_gnss_yaw_fault) {
		/* EVENT
		 * @description
		 * Land now
		 */
		reporter.armingCheckFailure(NavModes::All, health_component_t::local_position_estimate,
					    events::ID("check_estimator_gnss_fault"),
					    events::Log::Critical, "GNSS heading not reliable");

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "GNSS heading not reliable - Land now!\t");
		}
	}

	// Only require a heading reference when a global origin is set (i.e. global ops are intended)
	if (!context.isArmed()
	    && (hrt_absolute_time() - estimator_status_flags.timestamp < 5_s)
	    && !estimator_status_flags.cs_yaw_align
	    && lpos.xy_global) {

		const NavModes heading_required_groups = (NavModes)(
					reporter.failsafeFlags().mode_req_local_position |
					reporter.failsafeFlags().mode_req_local_position_relaxed |
					(1u << vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF));

		/* EVENT
		 * @description
		 * No heading source has aligned the EKF yaw
		 */
		reporter.armingCheckFailure(heading_required_groups, health_component_t::local_position_estimate,
					    events::ID("check_estimator_heading_no_source"),
					    events::Log::Error, "No heading reference");

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: no heading reference");
		}
	}
}

void EstimatorChecks::checkGnss(const Context &context, Report &reporter, const vehicle_gnss_s &vehicle_gnss) const
{
	if (vehicle_gnss.receiver.jamming_state == sensor_gnss_s::JAMMING_STATE_DETECTED) {
		/* EVENT
		 */
		reporter.armingCheckFailure(NavModes::None, health_component_t::gps,
					    events::ID("check_estimator_gps_jamming_critical"),
					    events::Log::Notice, "GPS jamming detected");

		if (reporter.mavlink_log_pub()) {
			mavlink_log_warning(reporter.mavlink_log_pub(), "GPS jamming detected\t");
		}
	}
}

void EstimatorChecks::reportGnssReasonForPositionLoss(const Context &context, Report &reporter,
		const hrt_abstime &now, const vehicle_gnss_s &vehicle_gnss, const estimator_status_flags_s &estimator_status_flags) const
{
	// In flight only, and only when GNSS was in use. Without GNSS in the loop nothing about it explains why the
	// estimate went.
	if (!context.isArmed() || (now > _last_gnss_fusion_time_us + kGnssRecentlyFusedTimeout)) {
		return;
	}

	const uint8_t receiver = vehicle_gnss.selected_instance;
	const uint8_t state = estimator_status_flags.gnss_fusion_state;

	// The estimator declares a fault after rejecting the samples for too long
	const bool rejected = (state == estimator_status_flags_s::GNSS_FUSION_REJECTED)
			      || ((state == estimator_status_flags_s::GNSS_FUSION_INACTIVE)
				  && (estimator_status_flags.cs_gnss_fault || estimator_status_flags.cs_gnss_hgt_fault));

	if (state == estimator_status_flags_s::GNSS_FUSION_NO_DATA) {
		/* EVENT
		 * @description
		 * The receiver had stopped delivering samples when the local position estimate became invalid.
		 */
		events::send<uint8_t>(events::ID("check_estimator_position_lost_gnss_no_data"), events::Log::Error,
				      "Local position lost, no data from GPS {1}", receiver);

	} else if (state == estimator_status_flags_s::GNSS_FUSION_UNUSABLE) {
		uint16_t failed_checks = 0;

		for (int i = 0; i < kNumGnssChecks; i++) {
			if ((_last_gnss_check_fail_time_us[i] != 0) && (now <= _last_gnss_check_fail_time_us[i] + kGnssRecentlyFusedTimeout)) {
				failed_checks |= 1 << i;
			}
		}

		/* EVENT
		 * @description
		 * The receiver checks that failed in the run up to the local position estimate becoming invalid.
		 * In flight they test the fix type, the horizontal, vertical and speed accuracy, spoofing and jamming.
		 *
		 * <profile name="dev">
		 * The checks are selected with <param>GNSS_CHECK</param>.
		 * </profile>
		 */
		events::send<uint8_t, events::px4::enums::gnss_check_fail_t>(events::ID("check_estimator_position_lost_gnss_reason"),
				events::Log::Error, "Local position lost, GPS {1} check failed: {2}", receiver,
				static_cast<events::px4::enums::gnss_check_fail_t>(failed_checks));

	} else if (rejected) {
		/* EVENT
		 * @description
		 * The receiver passed its checks, but its samples disagreed with the estimate, and the estimator could not
		 * reset to them while another source constrained the position.
		 */
		events::send<uint8_t>(events::ID("check_estimator_position_lost_gnss_rejected"), events::Log::Error,
				      "Local position lost, GPS {1} rejected by the estimator", receiver);

	} else if (state == estimator_status_flags_s::GNSS_FUSION_VEL_LIMIT) {
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * The receiver reported a velocity above <param>EKF2_VEL_LIM</param>.
		 * </profile>
		 */
		events::send<uint8_t>(events::ID("check_estimator_position_lost_gnss_vel_limit"), events::Log::Error,
				      "Local position lost, GPS {1} velocity above the limit", receiver);
	}
}

void EstimatorChecks::lowPositionAccuracy(const Context &context, Report &reporter,
		const vehicle_local_position_s &lpos) const
{

	bool position_valid_but_low_accuracy = false;

	if ((reporter.failsafeFlags().mode_req_global_position && !reporter.failsafeFlags().global_position_invalid) ||
	    (reporter.failsafeFlags().mode_req_global_position_relaxed
	     && !reporter.failsafeFlags().global_position_invalid_relaxed) ||
	    (reporter.failsafeFlags().mode_req_local_position && !reporter.failsafeFlags().local_position_invalid)) {

		position_valid_but_low_accuracy = (_param_com_pos_low_eph.get() > FLT_EPSILON && lpos.eph > _param_com_pos_low_eph.get());
	}

	if (position_valid_but_low_accuracy && _param_com_pos_low_act.get()) {

		// only report if armed
		if (context.isArmed()) {
			/* EVENT
			 * @description Local position estimate valid but has low accuracy. Warn user.
			 *
			 * <profile name="dev">
			 * This check can be configured via <param>COM_POS_LOW_EPH</param> and <param>COM_POS_LOW_ACT</param> parameters.
			 * </profile>
			 */
			reporter.armingCheckFailure(NavModes::All, health_component_t::local_position_estimate,
						    events::ID("check_estimator_low_position_accuracy"),
						    events::Log::Error, "Position estimate has low accuracy");

			if (reporter.mavlink_log_pub()) {
				mavlink_log_warning(reporter.mavlink_log_pub(), "Position estimate has low accuracy\t");
			}
		}
	}

	reporter.failsafeFlags().position_accuracy_low = position_valid_but_low_accuracy;
}

void EstimatorChecks::setModeRequirementFlags(const Context &context, bool pre_flt_fail_innov_vel_horiz,
		bool pre_flt_fail_innov_pos_horiz, const vehicle_local_position_s &lpos, const vehicle_gnss_s &vehicle_gnss,
		const estimator_status_flags_s &estimator_status_flags, failsafe_flags_s &failsafe_flags, Report &reporter)
{
	// The following flags correspond to mode requirements, and are reported in the corresponding mode checks
	vehicle_global_position_s gpos;

	if (!_vehicle_global_position_sub.copy(&gpos)) {
		gpos = {};
	}

	const hrt_abstime now = hrt_absolute_time();

	// run position and velocity accuracy checks
	// Check if quality checking of position accuracy and consistency is to be performed
	const float lpos_eph_threshold = (_param_com_pos_fs_eph.get() < 0) ? INFINITY : _param_com_pos_fs_eph.get();

	bool xy_valid = lpos.xy_valid;
	bool v_xy_valid = lpos.v_xy_valid;

	if (!context.isArmed()) {
		if (pre_flt_fail_innov_pos_horiz) {
			xy_valid = false;
		}

		if (pre_flt_fail_innov_vel_horiz) {
			v_xy_valid = false;
		}
	}

	// global position
	const bool global_pos_valid = gpos.lat_lon_valid && gpos.alt_valid;

	failsafe_flags.global_position_invalid =
		!checkPosVelValidity(now, global_pos_valid, gpos.eph, lpos_eph_threshold, gpos.timestamp,
				     _last_gpos_fail_time_us, !failsafe_flags.global_position_invalid);

	// for relaxed global condition we don't have any accuracy requirement
	const float pos_eph_relaxed_treshold = INFINITY;
	failsafe_flags.global_position_invalid_relaxed = !checkPosVelValidity(now, global_pos_valid, gpos.eph,
			pos_eph_relaxed_treshold, gpos.timestamp, _last_gpos_relaxed_fail_time_us,
			!failsafe_flags.global_position_invalid_relaxed);

	warnOfImminentPositionFailure(reporter, now, gpos, lpos_eph_threshold, failsafe_flags);

	// local position
	const bool local_position_was_valid = !failsafe_flags.local_position_invalid;

	failsafe_flags.local_position_invalid =
		!checkPosVelValidity(now, xy_valid, lpos.eph, lpos_eph_threshold, lpos.timestamp,
				     _last_lpos_fail_time_us, !failsafe_flags.local_position_invalid);

	if (local_position_was_valid && failsafe_flags.local_position_invalid) {
		reportGnssReasonForPositionLoss(context, reporter, now, vehicle_gnss, estimator_status_flags);
	}

	// In some modes we assume that the operator will compensate for the drift so we do not need to check the position error
	const float lpos_eph_threshold_relaxed = INFINITY;

	failsafe_flags.local_position_invalid_relaxed =
		!checkPosVelValidity(now, xy_valid, lpos.eph, lpos_eph_threshold_relaxed, lpos.timestamp,
				     _last_lpos_relaxed_fail_time_us, !failsafe_flags.local_position_invalid_relaxed);

	failsafe_flags.local_velocity_invalid =
		!checkPosVelValidity(now, v_xy_valid, lpos.evh, _param_com_vel_fs_evh.get(), lpos.timestamp,
				     _last_lvel_fail_time_us, !failsafe_flags.local_velocity_invalid);

	// altitude
	failsafe_flags.local_altitude_invalid = !lpos.z_valid || (now > lpos.timestamp + 1_s);

	// attitude
	vehicle_attitude_s attitude;

	if (_vehicle_attitude_sub.copy(&attitude)) {
		const matrix::Quatf q{attitude.q};
		const float eps = 1e-5f;
		const bool no_element_larger_than_one = (fabsf(q(0)) <= 1.f + eps)
							&& (fabsf(q(1)) <= 1.f + eps)
							&& (fabsf(q(2)) <= 1.f + eps)
							&& (fabsf(q(3)) <= 1.f + eps);
		const bool norm_in_tolerance = fabsf(1.f - q.norm()) <= eps;

		failsafe_flags.attitude_invalid = (now > attitude.timestamp + 1_s) || !norm_in_tolerance
						  || !no_element_larger_than_one;

	} else {
		failsafe_flags.attitude_invalid = true;
	}

	// angular velocity
	vehicle_angular_velocity_s angular_velocity{};
	_vehicle_angular_velocity_sub.copy(&angular_velocity);
	const bool condition_angular_velocity_time_valid = angular_velocity.timestamp != 0
			&& (now < angular_velocity.timestamp + 1_s);
	const bool condition_angular_velocity_finite = matrix::Vector3f(angular_velocity.xyz).isAllFinite();
	const bool angular_velocity_invalid = !condition_angular_velocity_time_valid
					      || !condition_angular_velocity_finite;

	if (!failsafe_flags.angular_velocity_invalid && angular_velocity_invalid) {
		const char err_str[] {"angular velocity no longer valid"};

		if (!condition_angular_velocity_time_valid && angular_velocity.timestamp != 0) {
			PX4_ERR("%s (timeout)", err_str);

		} else if (!condition_angular_velocity_finite) {
			PX4_ERR("%s (non-finite values)", err_str);
		}
	}

	failsafe_flags.angular_velocity_invalid = angular_velocity_invalid;
}

void EstimatorChecks::warnOfImminentPositionFailure(Report &reporter, const hrt_abstime &now,
		const vehicle_global_position_s &gpos, float lpos_eph_threshold, const failsafe_flags_s &failsafe_flags)
{
	// Additional warning if the system is about to enter position-loss failsafe after dead-reckoning period,
	// only with recent estimator status flags (less than 5 seconds old)
	estimator_status_flags_s estimator_status_flags;

	if (!_estimator_status_flags_sub.copy(&estimator_status_flags) || (now - estimator_status_flags.timestamp >= 5_s)) {
		return;
	}

	const bool dead_reckoning = estimator_status_flags.cs_inertial_dead_reckoning
				    || estimator_status_flags.cs_wind_dead_reckoning;

	if (!dead_reckoning) {
		_nav_failure_imminent_warned = false;
		return;
	}

	const float eph_critical = 2.5f * lpos_eph_threshold; // threshold used to trigger the navigation failsafe
	const float gpos_critical_warning_thrld = math::max(0.9f * eph_critical, math::max(eph_critical - 10.f, 0.f));

	if (!failsafe_flags.global_position_invalid
	    && failsafe_flags.mode_req_global_position
	    && !_nav_failure_imminent_warned
	    && gpos.eph > gpos_critical_warning_thrld) {
		/* EVENT
		* @description
		* Switch to manual mode recommended.
		*
		* <profile name="dev">
		* This warning is triggered when the position error estimate is 90% of (or only 10m below) <param>COM_POS_FS_EPH</param> parameter.
		* </profile>
		*/
		events::send(events::ID("check_estimator_position_failure_imminent"), {events::Log::Error, events::LogInternal::Info},
			     "Estimated position error is approaching the failsafe threshold");

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(),
					     "Estimated position error is approaching the failsafe threshold\t");
		}

		_nav_failure_imminent_warned = true;
	}
}

bool EstimatorChecks::checkPosVelValidity(const hrt_abstime &now, const bool data_valid, const float data_accuracy,
		const float required_accuracy,
		const hrt_abstime &data_timestamp_us, hrt_abstime &last_fail_time_us,
		const bool was_valid) const
{
	bool valid = was_valid;
	const bool data_stale = (now > data_timestamp_us + 1_s) || (data_timestamp_us == 0);
	const float req_accuracy = (was_valid ? required_accuracy * 2.5f : required_accuracy);
	const bool level_check_pass = data_valid && !data_stale && (data_accuracy < req_accuracy);

	// Check accuracy with hysteresis in both test level and time
	if (level_check_pass) {
		if (!was_valid) {
			// check if probation period has elapsed
			if (now > last_fail_time_us + 1_s) {
				valid = true;
			}
		}

	} else {
		// level check failed
		if (was_valid) {
			// FAILURE! no longer valid
			valid = false;
		}

		last_fail_time_us = now;
	}

	return valid;
}
