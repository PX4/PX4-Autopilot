/****************************************************************************
 *
 *   Copyright (c) 2022 PX4 Development Team. All rights reserved.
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

#include "escCheck.hpp"
#include <lib/circuit_breaker/circuit_breaker.h>
#include <px4_platform_common/events.h>
#include <uORB/topics/actuator_motors.h>

using namespace time_literals;

using esc_fault_reason_t = events::px4::enums::esc_fault_reason_t;
static_assert(esc_report_s::ESC_FAILURE_COUNT == (static_cast<uint8_t>(esc_fault_reason_t::_max) + 1)
	      , "ESC fault flags mismatch!");
static constexpr const char *esc_fault_reason_str(esc_fault_reason_t esc_fault_reason)
{
	switch (esc_fault_reason) {
	case esc_fault_reason_t::over_current: return "over current";

	case esc_fault_reason_t::over_voltage: return "over voltage";

	case esc_fault_reason_t::motor_over_temp: return "motor critical temperature";

	case esc_fault_reason_t::over_rpm: return "over RPM";

	case esc_fault_reason_t::inconsistent_cmd: return "control failure";

	case esc_fault_reason_t::motor_stuck: return "motor stall";

	case esc_fault_reason_t::failure_generic: return "hardware failure";

	case esc_fault_reason_t::motor_warn_temp: return "motor over temperature";

	case esc_fault_reason_t::esc_warn_temp: return "over temperature";

	case esc_fault_reason_t::esc_over_temp: return "critical temperature";
	}

	return "";
};


void EscChecks::checkAndReport(const Context &context, Report &reporter)
{
	const hrt_abstime now = hrt_absolute_time();

	reporter.failsafeFlags().fd_motor_stuck_failure = false;

	// On ground a missing required battery is reported and blocks arming: skip the ESC checks, its ESCs are unpowered,
	// and give them ESC_INIT_TIME_US to boot once it connects, during which arming stays blocked.
	// CBRK_BAT_CHK disables that report, so the ESC checks then stay the only ones to block arming.
	if (!context.isArmed() && !circuit_breaker_enabled_by_val(_param_cbrk_bat_chk.get(), CBRK_BAT_CHK_KEY)) {
		bool required_battery_missing = false;

		for (auto &battery_sub : _battery_status_subs) {
			battery_status_s battery;

			if (battery_sub.copy(&battery) && battery.is_required && !battery.connected) {
				required_battery_missing = true;
			}
		}

		if (_required_battery_missing && !required_battery_missing) {
			_escs_init_end = now + ESC_INIT_TIME_US;
		}

		_required_battery_missing = required_battery_missing;

		if (required_battery_missing || now < _escs_init_end) {
			// Clear what the disarmed checks clear, a failure from before the battery dropped would otherwise stay set
			_motor_failure_mask = 0;
			_motor_failure_detector.reset();
			_esc_arm_hysteresis.set_state_and_update(false, now);
			reporter.failsafeFlags().fd_motor_failure = false;
			reporter.failsafeFlags().fd_esc_arming_failure = false;

			// The battery check no longer blocks arming once the battery connects: block it until the ESCs booted
			if (!required_battery_missing && _param_com_arm_chk_escs.get() > 0) {
				/* EVENT
				 * @description
				 * The ESCs get time to boot once a required battery connects.
				 *
				 * <profile name="dev">
				 * This check can be configured via <param>COM_ARM_CHK_ESCS</param> parameter.
				 * </profile>
				 */
				reporter.armingCheckFailure(NavModes::All, health_component_t::motors_escs,
							    events::ID("check_escs_initializing"),
							    events::Log::Info, "Waiting for ESCs to initialize");
			}

			return;
		}
	}

	esc_status_s esc_status;

	// Run motor status checks even when no new ESC data arrives (to detect timeouts)
	if (_esc_status_sub.copy(&esc_status)) {
		if (esc_status.esc_count <= 0) {
			return;
		}

		uint16_t mask = 0;

		if (_param_com_arm_chk_escs.get() > 0) {
			mask |= checkEscOnline(context, reporter, esc_status, now);
			mask |= checkEscStatus(context, reporter, esc_status);
			reporter.failsafeFlags().fd_motor_stuck_failure = checkSpinupAfterArm(context, reporter, esc_status, now);
		}

		if (_param_fd_act_en.get() > 0) {
			updateEscsStatus(context, reporter, esc_status, now);
			mask |= checkMotorStatus(context, reporter, esc_status);

		} else {
			_motor_failure_detector.reset();
		}

		if (_param_esc_temp_warn_th.get() >= FLT_EPSILON) {
			checkEscTemperature(reporter, esc_status);
		}

		_motor_failure_mask = mask;
		reporter.setIsPresent(health_component_t::motors_escs);
		reporter.failsafeFlags().fd_motor_failure = (mask != 0);

	} else if ((_param_com_arm_chk_escs.get() > 0) && now > _start_time + ESC_INIT_TIME_US) { // Allow ESCs to init
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * This check can be configured via <param>COM_ARM_CHK_ESCS</param> parameter.
		 * </profile>
		 */
		reporter.healthFailure(NavModes::All, health_component_t::motors_escs, events::ID("check_escs_telem_missing"),
				       events::Log::Critical, "ESC telemetry missing");

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: ESC telemetry missing");
		}
	}
}

uint16_t EscChecks::checkEscOnline(const Context &context, Report &reporter, const esc_status_s &esc_status, hrt_abstime now)
{
	// Check if one or more the ESCs are offline
	uint16_t mask = 0;
	char esc_fail_msg[esc_status_s::CONNECTED_ESC_MAX * 12 + 1] = "";

	for (int esc_index = 0; esc_index < esc_status_s::CONNECTED_ESC_MAX; esc_index++) {
		if (!math::isInRange(esc_status.esc[esc_index].actuator_function,
				     esc_report_s::ACTUATOR_FUNCTION_MOTOR1, esc_report_s::ACTUATOR_FUNCTION_MOTOR_MAX)) {
			continue; // Skip unmapped ESC status entries
		}

		const uint8_t actuator_function_index = esc_status.esc[esc_index].actuator_function - esc_report_s::ACTUATOR_FUNCTION_MOTOR1;
		const bool esc_telemetry_timeout = now > esc_status.esc[esc_index].timestamp + ESC_OFFLINE_TIMEOUT_US;
		const bool is_offline = (esc_status.esc_online_flags & (1 << esc_index)) == 0;

		// Set failure bits for this motor
		if (esc_telemetry_timeout || is_offline) {
			mask |= (1u << actuator_function_index);

			// The motor number alone would not tell two ESCs on the same motor apart
			const uint8_t esc_nr = esc_index + 1;
			const uint8_t motor_nr = actuator_function_index + 1;
			/* EVENT
			 * @description
			 * <profile name="dev">
			 * This check can be configured via <param>COM_ARM_CHK_ESCS</param> parameter.
			 * </profile>
			 */
			reporter.healthFailure<uint8_t, uint8_t>(NavModes::All, health_component_t::motors_escs, events::ID("check_escs_offline"),
					events::Log::Critical, "ESC {1} (Motor {2}) offline", esc_nr, motor_nr);
			snprintf(esc_fail_msg + strlen(esc_fail_msg), sizeof(esc_fail_msg) - strlen(esc_fail_msg), "ESC%d (M%d) ", esc_nr, motor_nr);
			esc_fail_msg[sizeof(esc_fail_msg) - 1] = '\0';
		}
	}

	if (reporter.mavlink_log_pub() && esc_fail_msg[0] != '\0') {
		mavlink_log_critical(reporter.mavlink_log_pub(), "%soffline. %s\t", esc_fail_msg, context.isArmed() ? "Land now!" : "");
	}

	return mask;
}

uint16_t EscChecks::checkEscStatus(const Context &context, Report &reporter, const esc_status_s &esc_status)
{
	uint16_t mask = 0;

	for (int esc_index = 0; esc_index < esc_status_s::CONNECTED_ESC_MAX; esc_index++) {
		if (!math::isInRange(esc_status.esc[esc_index].actuator_function,
				     esc_report_s::ACTUATOR_FUNCTION_MOTOR1, esc_report_s::ACTUATOR_FUNCTION_MOTOR_MAX)) {
			continue; // Skip unmapped ESC status entries
		}

		const uint8_t actuator_function_index = esc_status.esc[esc_index].actuator_function - esc_report_s::ACTUATOR_FUNCTION_MOTOR1;

		if (esc_status.esc[esc_index].failures == 0) {
			continue;

		} else {
			mask |= (1u << actuator_function_index); // Set bit in mask
		}

		for (uint8_t fault_index = 0; fault_index <= static_cast<uint8_t>(esc_fault_reason_t::_max); fault_index++) {
			if (!(esc_status.esc[esc_index].failures & (1 << fault_index))) {
				continue;
			}

			esc_fault_reason_t fault_reason_index = static_cast<esc_fault_reason_t>(fault_index);
			const char *user_action = "";
			events::px4::enums::suggested_action_t action = events::px4::enums::suggested_action_t::none;

			if (context.isArmed()) {
				if (fault_reason_index == esc_fault_reason_t::motor_warn_temp
				    || fault_reason_index == esc_fault_reason_t::esc_warn_temp
				    || fault_reason_index == esc_fault_reason_t::over_rpm) {
					user_action = "Reduce throttle";
					action = events::px4::enums::suggested_action_t::reduce_throttle;

				} else {
					user_action = "Land now!";
					action = events::px4::enums::suggested_action_t::land;
				}
			}

			/* EVENT
			 * @description
			 * {3}
			 *
			 * <profile name="dev">
			 * This check can be configured via <param>COM_ARM_CHK_ESCS</param> parameter.
			 * </profile>
			 */
			reporter.healthFailure<uint8_t, events::px4::enums::esc_fault_reason_t, events::px4::enums::suggested_action_t, uint8_t>(
				NavModes::All, health_component_t::motors_escs, events::ID("check_failure_detector_arm_esc"),
				events::Log::Critical, "ESC {1} (Motor {4}): {2}", esc_index + 1, fault_reason_index, action, actuator_function_index + 1);

			if (reporter.mavlink_log_pub()) {
				mavlink_log_emergency(reporter.mavlink_log_pub(), "ESC%d (Motor %d): %s. %s \t", esc_index + 1, actuator_function_index + 1,
						      esc_fault_reason_str(fault_reason_index), user_action);
			}
		}
	}

	return mask;
}

uint16_t EscChecks::motorsNotSpinningMask(const esc_status_s &esc_status, const actuator_motors_s &actuator_motors)
{
	uint16_t mask = 0;

	for (uint8_t i = 0; i < esc_status_s::CONNECTED_ESC_MAX; i++) {
		const esc_report_s &esc = esc_status.esc[i];

		if (!math::isInRange(esc.actuator_function,
				     esc_report_s::ACTUATOR_FUNCTION_MOTOR1, esc_report_s::ACTUATOR_FUNCTION_MOTOR_MAX)) {
			continue; // Skip unmapped ESC status entries
		}

		const uint8_t motor_index = esc.actuator_function - esc_report_s::ACTUATOR_FUNCTION_MOTOR1;

		if (motor_index >= actuator_motors_s::NUM_CONTROLS || !PX4_ISFINITE(actuator_motors.control[motor_index])) {
			continue;
		}

		const bool stuck = esc.failures & (1u << esc_report_s::FAILURE_MOTOR_STUCK);

		if (stuck || esc.esc_rpm == 0) {
			mask |= (1u << motor_index);
		}
	}

	return mask;
}

bool EscChecks::checkSpinupAfterArm(const Context &context, Report &reporter, const esc_status_s &esc_status,
				    hrt_abstime now)
{
	const vehicle_status_s &status = context.status();
	const hrt_abstime spoolup = static_cast<hrt_abstime>(_param_com_spoolup_time.get() * 1_s);
	const hrt_abstime window_start = status.armed_time + static_cast<hrt_abstime>(spoolup * ESC_SPINUP_GRACE_FRACTION);
	const hrt_abstime decision_time = status.armed_time + static_cast<hrt_abstime>(spoolup * ESC_SPINUP_DECISION_FRACTION);

	// Only while spooling up, still on the ground, and for multicopters, whose idle command spins the motors
	actuator_motors_s actuator_motors{};
	const bool evaluate = context.isArmed()
			      && (status.armed_time != 0)
			      && (status.takeoff_time == 0)
			      && (status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING)
			      && (spoolup > 0)
			      && (now >= window_start)
			      && (now < status.armed_time + spoolup)
			      && _actuator_motors_sub.copy(&actuator_motors)
			      && (now <= actuator_motors.timestamp + ESC_OFFLINE_TIMEOUT_US); // no decision on stale commands

	if (!evaluate) {
		_motor_stuck_seen_ok_mask = 0;
		return false;
	}

	const uint16_t not_spinning_mask = motorsNotSpinningMask(esc_status, actuator_motors);

	if (now < decision_time) {
		// Any motor that spins at some point while the window is open is considered started
		_motor_stuck_seen_ok_mask |= ~not_spinning_mask;
		return false;
	}

	// Decide at the first check from the decision time on and keep the result for the rest of the window,
	// so the failsafe, which only acts during spool-up, always has time to see it
	const uint16_t failed_mask = not_spinning_mask & ~_motor_stuck_seen_ok_mask;

	for (uint8_t i = 0; i < esc_status_s::CONNECTED_ESC_MAX; i++) {
		if (!(failed_mask & (1u << i))) {
			continue;
		}

		/* EVENT
		 * @description
		 * The motor reports no RPM or a stuck fault after arming and the vehicle is disarmed.
		 *
		 * <profile name="dev">
		 * This check can be configured via <param>COM_ARM_CHK_ESCS</param> parameter.
		 * </profile>
		 */
		reporter.healthFailure<uint8_t>(NavModes::All, health_component_t::motors_escs,
						events::ID("check_esc_motor_not_spinning"),
						events::Log::Critical, "Motor {1} not spinning", i + 1);

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "Motor %d not spinning after arming\t", i + 1);
		}
	}

	return failed_mask != 0;
}

void EscChecks::checkEscTemperature(Report &reporter, const esc_status_s &esc_status)
{
	const float warn_temp = _param_esc_temp_warn_th.get();

	uint8_t hottest_esc_index = UINT8_MAX;
	float max_temperature = -FLT_MAX;

	for (uint8_t esc_index = 0; esc_index < esc_status_s::CONNECTED_ESC_MAX; esc_index++) {
		if (!math::isInRange(esc_status.esc[esc_index].actuator_function,
				     esc_report_s::ACTUATOR_FUNCTION_MOTOR1, esc_report_s::ACTUATOR_FUNCTION_MOTOR_MAX)) {
			continue;
		}

		const uint8_t actuator_function_index = esc_status.esc[esc_index].actuator_function - esc_report_s::ACTUATOR_FUNCTION_MOTOR1;
		const float temperature = esc_status.esc[esc_index].esc_temperature;

		if (!PX4_ISFINITE(temperature)) {
			continue;
		}

		if (temperature > max_temperature) {
			max_temperature = temperature;
			hottest_esc_index = esc_index;
		}

		if (temperature > warn_temp) {
			/* EVENT
			* @description
			* <profile name="dev">
			* Configured by <param>ESC_TEMP_WARN_TH</param>
			* </profile>
			*/
			reporter.healthFailure<uint8_t, uint8_t, uint8_t>(NavModes::None, health_component_t::motors_escs,
					events::ID("check_esc_over_temperature"),
					events::Log::Warning,
					"ESC {1} (Motor {3}) temperature warning, {2:C}",
					static_cast<uint8_t>(esc_index + 1), static_cast<uint8_t>(temperature),
					static_cast<uint8_t>(actuator_function_index + 1));
		}
	}

	if (hottest_esc_index == UINT8_MAX) {
		return;
	}

	if (max_temperature >= warn_temp) {
		if (!_esc_over_temp_warned && reporter.mavlink_log_pub()) {
			mavlink_log_warning(reporter.mavlink_log_pub(), "High ESC temperature. Reduce throttle!\t");
			_esc_over_temp_warned = true;
		}

	} else if (max_temperature < warn_temp - 5.f) {
		_esc_over_temp_warned = false;
	}
}

uint16_t EscChecks::checkMotorStatus(const Context &context, Report &reporter, const esc_status_s &esc_status)
{
	uint16_t mask = 0;

	if (context.status().arming_state == vehicle_status_s::ARMING_STATE_ARMED) {
		actuator_motors_s actuator_motors{};
		_actuator_motors_sub.copy(&actuator_motors);

		// The detector is indexed by ESC slot, so every ESC is checked even if several share a motor function.
		// The motor index (actuator_function - MOTOR1) selects the command and is what gets reported.
		static_assert(esc_status_s::CONNECTED_ESC_MAX <= MotorFailureDetector::kMaxMotors, "ESC slots exceed kMaxMotors");
		static_assert(esc_report_s::ACTUATOR_FUNCTION_MOTOR_MAX - esc_report_s::ACTUATOR_FUNCTION_MOTOR1
			      < actuator_motors_s::NUM_CONTROLS, "ESC motor-function range exceeds actuator_motors controls");
		static_assert((hrt_abstime)(MotorFailureDetector::kMaxGap * 1e6f) == ESC_OFFLINE_TIMEOUT_US,
			      "an ESC that is online but too slow for the detector would silently not be checked");

		for (uint8_t i = 0; i < esc_status_s::CONNECTED_ESC_MAX; ++i) {
			if (!math::isInRange(esc_status.esc[i].actuator_function,
					     esc_report_s::ACTUATOR_FUNCTION_MOTOR1, esc_report_s::ACTUATOR_FUNCTION_MOTOR_MAX)) {
				continue; // Skip unmapped ESC status entries
			}

			const uint8_t motor = esc_status.esc[i].actuator_function - esc_report_s::ACTUATOR_FUNCTION_MOTOR1;
			const float measured_current = esc_status.esc[i].esc_current;

			// Wait for the ESC to start reporting current before judging it.
			if (measured_current > FLT_EPSILON) {
				_esc_has_reported_current[i] = true;
			}

			if (!_esc_has_reported_current[i]) {
				continue;
			}

			// The current model only describes forward thrust: a reversible motor is not evaluated.
			const bool reversible = (actuator_motors.reversible_flags >> motor) & 1;
			const float command = reversible ? NAN : actuator_motors.control[motor];

			// Drive the detector off this ESC's own sample time: esc_status is published whenever any ESC
			// reports, so the other slots may still hold an older sample, which must not count again.
			_motor_failure_detector.update(i, esc_status.esc[i].timestamp, command, measured_current);

			// The latch outlives handling the failure, which stops evaluating its own motor (NAN command).
			const MotorFailureDetector::Failure failure = _motor_failure_detector.failure(i);

			if (failure != MotorFailureDetector::Failure::None) {
				mask |= (1u << motor);
			}

			if (failure == MotorFailureDetector::Failure::Undercurrent) {
				/* EVENT
				 * @description
				 * <profile name="dev">
				 * This check can be configured via <param>FD_ACT_EN</param> parameter.
				 * </profile>
				 */
				reporter.healthFailure<uint8_t>(NavModes::All, health_component_t::motors_escs,
								events::ID("check_motor_undercurrent"),
								events::Log::Critical, "Motor {1} undercurrent detected", motor + 1);

				if (reporter.mavlink_log_pub()) {
					mavlink_log_critical(reporter.mavlink_log_pub(), "Motor failure: Motor %d undercurrent detected\t", motor + 1);
				}

			} else if (failure == MotorFailureDetector::Failure::Overcurrent) {
				/* EVENT
				 * @description
				 * <profile name="dev">
				 * This check can be configured via <param>FD_ACT_EN</param> parameter.
				 * </profile>
				 */
				reporter.healthFailure<uint8_t>(NavModes::All, health_component_t::motors_escs,
								events::ID("check_motor_overcurrent"),
								events::Log::Critical, "Motor {1} overcurrent detected", motor + 1);

				if (reporter.mavlink_log_pub()) {
					mavlink_log_critical(reporter.mavlink_log_pub(), "Motor failure: Motor %d overcurrent detected\t", motor + 1);
				}
			}
		}

	} else {
		_motor_failure_detector.reset();
	}

	return mask;
}

void EscChecks::updateParams()
{
	HealthAndArmingCheckBase::updateParams();

	MotorFailureDetector::Config cfg{};
	cfg.current_slope_a = _param_motfail_c2t.get();
	cfg.current_idle_a = _param_motfail_idle.get();
	cfg.overcurrent_threshold_a = _param_motfail_over.get();
	cfg.overcurrent_trigger_time_s = _param_motfail_ovr_time.get();
	cfg.undercurrent_threshold_a = _param_motfail_under.get();
	cfg.undercurrent_trigger_time_s = _param_motfail_und_time.get();
	_motor_failure_detector.configure(cfg);
}

void EscChecks::updateEscsStatus(const Context &context, Report &reporter, const esc_status_s &esc_status, hrt_abstime now)
{
	if (context.status().arming_state == vehicle_status_s::ARMING_STATE_ARMED) {
		const int limited_esc_count = math::min(esc_status.esc_count, esc_status_s::CONNECTED_ESC_MAX);
		// The used entries can have gaps, so the armed bits are not necessarily the first esc_count ones
		const bool is_all_escs_armed = math::countSetBits(esc_status.esc_armed_flags) >= limited_esc_count;

		_esc_arm_hysteresis.set_hysteresis_time_from(false, ESC_ARMING_TIMEOUT_US);
		_esc_arm_hysteresis.set_state_and_update(!is_all_escs_armed, now);

		if (_esc_arm_hysteresis.get_state()) {
			/* EVENT
			 * @description
			 * <profile name="dev">
			 * This check can be configured via <param>COM_ARM_CHK_ESCS</param> parameter.
			 * </profile>
			 */
			reporter.healthFailure(NavModes::All, health_component_t::motors_escs,
					       events::ID("check_escs_not_all_armed"),
					       events::Log::Critical, "Not all ESCs are armed");

			if (reporter.mavlink_log_pub()) {
				mavlink_log_critical(reporter.mavlink_log_pub(), "ESC failure: Not all ESCs are armed. Land now!\t");
			}

			reporter.failsafeFlags().fd_esc_arming_failure = true;
		}

	} else {
		// reset ESC bitfield
		_esc_arm_hysteresis.set_state_and_update(false, now);
		reporter.failsafeFlags().fd_esc_arming_failure = false;
	}
}
