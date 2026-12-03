/****************************************************************************
 *
 *   Copyright (c) 2019-2020 PX4 Development Team. All rights reserved.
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

#include "batteryCheck.hpp"
#include <lib/circuit_breaker/circuit_breaker.h>

#include <px4_platform_common/events.h>

using namespace time_literals;

using battery_fault_reason_t = events::px4::enums::battery_fault_reason_t;
static_assert(battery_status_s::FAULT_COUNT == (static_cast<uint8_t>(battery_fault_reason_t::_max) + 1)
	      , "Battery fault flags mismatch!");

static constexpr const char *battery_fault_reason_str(battery_fault_reason_t battery_fault_reason)
{
	switch (battery_fault_reason) {
	case battery_fault_reason_t::deep_discharge: return "under voltage";

	case battery_fault_reason_t::voltage_spikes: return "over voltage";

	case battery_fault_reason_t::cell_fail: return "cell fault";

	case battery_fault_reason_t::over_current: return "over current";

	case battery_fault_reason_t::over_temperature: return "over temperature";

	case battery_fault_reason_t::under_temperature: return "under temperature";

	case battery_fault_reason_t::incompatible_voltage: return "voltage mismatch";

	case battery_fault_reason_t::incompatible_firmware: return "incompatible firmware";

	case battery_fault_reason_t::incompatible_model: return "incompatible model";

	case battery_fault_reason_t::hardware_fault: return "hardware fault";

	case battery_fault_reason_t::failed_to_arm: return "failed to arm";

	}

	return "";
};

void BatteryChecks::checkAndReport(const Context &context, Report &reporter)
{
	if (circuit_breaker_enabled_by_val(_param_cbrk_supply_chk.get(), CBRK_SUPPLY_CHK_KEY)) {
		// Reset related failsafe flags otherwise failures from before disabling the check cause failsafes without reported reason
		reporter.failsafeFlags().battery_unhealthy = false;
		reporter.failsafeFlags().battery_low_remaining_time = false;
		reporter.failsafeFlags().battery_warning = battery_status_s::WARNING_NONE;
		return;
	}

	bool battery_has_fault = false;
	// There are possibly multiple batteries, and we can't know which ones serve which purpose. So the safest
	// option is to check if ANY of them have a warning, and specifically find which one has the most
	// urgent warning.
	uint8_t worst_warning = battery_status_s::WARNING_NONE;
	float worst_battery_remaining = 1.f;
	const hrt_abstime now = hrt_absolute_time();
	bool battery_stale{false};
	float worst_battery_time_s{NAN};
	int num_connected_batteries{0};
	int num_reporting_batteries{0}; // connected and not stale
	bool is_required_battery_missing{false};

	for (auto &battery_sub : _battery_status_subs) {
		int index = battery_sub.get_instance();
		battery_status_s battery;

		if (!battery_sub.copy(&battery)) {
			continue;
		}

		if (battery.is_required && !battery.connected) {
			is_required_battery_missing = true;
			/* EVENT
			 * @description
			 * Make sure all required batteries are connected.
			 */
			reporter.healthFailure<uint8_t>(NavModes::All, health_component_t::battery, events::ID("check_battery_missing"),
							events::Log::Error, "Battery {1} missing", index + 1);

			if (reporter.mavlink_log_pub()) {
				mavlink_log_critical(reporter.mavlink_log_pub(), "Battery %i missing\t", index + 1);
			}
		}

		if (!_last_armed && context.isArmed()) {
			_battery_connected_at_arming[index] = battery.connected;
		}

		if (context.isArmed() && !battery.connected && _battery_connected_at_arming[index]) { // If disconnected after arming
			/* EVENT
			 */
			reporter.healthFailure<uint8_t>(NavModes::All, health_component_t::battery, events::ID("check_battery_disconnected"),
							events::Log::Emergency, "Battery {1} disconnected", index + 1);

			if (reporter.mavlink_log_pub()) {
				mavlink_log_critical(reporter.mavlink_log_pub(), "Battery %i disconnected\t", index + 1);
			}

			// trigger a battery failsafe action if a battery disconnects in flight, without hiding a
			// worse warning from another battery
			if (worst_warning < battery_status_s::WARNING_CRITICAL) {
				worst_warning = battery_status_s::WARNING_CRITICAL;
			}
		}

		if (battery.connected) {
			++num_connected_batteries;
			const bool stale = now > battery.timestamp + STALE_TIMEOUT;

			if (!stale) {
				++num_reporting_batteries;
			}

			// charging is a state, not a severity, so it must not outrank or latch over a real warning
			const uint8_t warning = (battery.warning == battery_status_s::WARNING_CHARGING) ?
						battery_status_s::WARNING_NONE : battery.warning;

			if (warning > worst_warning) {
				worst_warning = warning;
			}

			if (battery.remaining < worst_battery_remaining) {
				worst_battery_remaining = battery.remaining;
			}

			// arming failures have no effect while armed, so don't repeat the status text in flight
			if (!context.isArmed() && (battery.remaining < 0.f)) {
				unknownChargeCheck(reporter, battery, index);
			}

			// make sure that all connected batteries are being regularly reported
			if (stale) {
				battery_stale = true;
				/* EVENT
				 * @description
				 * The battery's status wasn't updated for more than 5 seconds.
				 */
				reporter.healthFailure<uint8_t>(NavModes::All, health_component_t::battery, events::ID("check_battery_stale"),
								events::Log::Error, "Battery {1} timed out", index + 1);

				if (reporter.mavlink_log_pub()) {
					mavlink_log_critical(reporter.mavlink_log_pub(), "Battery %i timed out\t", index + 1);
				}
			}

			if (battery.faults > 0) {
				battery_has_fault = true;

				for (uint8_t fault_index = 0; fault_index <= static_cast<uint8_t>(battery_fault_reason_t::_max); fault_index++) {
					if (battery.faults & (1 << fault_index)) {
						events::px4::enums::suggested_action_t action = context.isArmed() ?
								events::px4::enums::suggested_action_t::land :
								events::px4::enums::suggested_action_t::none;

						/* EVENT
						 * @description
						 * The battery reported a failure which might be dangerous to fly with.
						 */
						reporter.healthFailure<uint8_t, battery_fault_reason_t, events::px4::enums::suggested_action_t>
						(NavModes::All, health_component_t::battery, events::ID("check_battery_fault"), {events::Log::Emergency, events::LogInternal::Warning},
						 "Battery {1}: {2}. {3}", index + 1, static_cast<battery_fault_reason_t>(fault_index), action);

						if (reporter.mavlink_log_pub()) {
							mavlink_log_emergency(reporter.mavlink_log_pub(), "Battery %d: %s. %s \t", index + 1,
									      battery_fault_reason_str(
										      static_cast<battery_fault_reason_t>(fault_index)),
									      context.isArmed() ? "Land now!" : "");
						}
					}
				}
			}

			if (PX4_ISFINITE(battery.time_remaining_s)
			    && (!PX4_ISFINITE(worst_battery_time_s)
				|| (PX4_ISFINITE(worst_battery_time_s) && (battery.time_remaining_s < worst_battery_time_s)))) {
				worst_battery_time_s = battery.time_remaining_s;
			}
		}
	}

	batteryCountCheck(context, reporter, num_reporting_batteries, worst_warning);

	if (context.isArmed()) {
		// if armed, only allow increase of battery warning severity
		if (worst_warning > reporter.failsafeFlags().battery_warning) {
			reporter.failsafeFlags().battery_warning = worst_warning;
		}

	} else {
		reporter.failsafeFlags().battery_warning = worst_warning;
	}

	const bool battery_warning = reporter.failsafeFlags().battery_warning > battery_status_s::WARNING_NONE
				     && reporter.failsafeFlags().battery_warning < battery_status_s::WARNING_FAILED;
	const bool configured_arm_threshold_in_use = !context.isArmed() && (_param_com_arm_bat_min.get() >= -FLT_EPSILON);
	const bool below_configured_arm_threshold = (worst_battery_remaining < _param_com_arm_bat_min.get());

	if (battery_warning || (configured_arm_threshold_in_use && below_configured_arm_threshold)) {
		const bool critical_or_higher = reporter.failsafeFlags().battery_warning >= battery_status_s::WARNING_CRITICAL;
		NavModes affected_modes = (!configured_arm_threshold_in_use && critical_or_higher)
					  || (configured_arm_threshold_in_use && below_configured_arm_threshold) ? NavModes::All : NavModes::None;

		switch (reporter.failsafeFlags().battery_warning) {
		default:
		case battery_status_s::WARNING_LOW:
			// This is declared critical so QGC displays a yellow box and reads "low battery" out loud making the user aware

			/* EVENT
			 * @description
			 * The lowest battery state of charge is below the low threshold.
			 *
			 * <profile name="dev">
			 * Can be configured with <param>BAT_LOW_THR</param>.
			 * </profile>
			 */
			reporter.armingCheckFailure(affected_modes, health_component_t::battery, events::ID("check_battery_low"),
						    events::Log::Critical, "Low battery");

			if (reporter.mavlink_log_pub()) {
				mavlink_log_critical(reporter.mavlink_log_pub(), "Low battery\t");
			}

			break;

		case battery_status_s::WARNING_CRITICAL:
			/* EVENT
			 * @description
			 * The lowest battery state of charge is below the critical threshold.
			 *
			 * <profile name="dev">
			 * Can be configured with <param>BAT_CRIT_THR</param> and from when to disalow arming with <param>COM_ARM_BAT_MIN</param>.
			 * </profile>
			 */
			reporter.armingCheckFailure(affected_modes, health_component_t::battery, events::ID("check_battery_critical"),
						    events::Log::Critical, "Critical battery");

			if (reporter.mavlink_log_pub()) {
				mavlink_log_critical(reporter.mavlink_log_pub(), "Critical battery\t");
			}

			break;

		case battery_status_s::WARNING_EMERGENCY:
			/* EVENT
			 * @description
			 * The lowest battery state of charge is below the emergency threshold.
			 *
			 * <profile name="dev">
			 * Can be configured with <param>BAT_EMERGEN_THR</param>.
			 * </profile>
			 */
			reporter.armingCheckFailure(affected_modes, health_component_t::battery, events::ID("check_battery_emergency"),
						    events::Log::Emergency, "Emergency battery level");

			if (reporter.mavlink_log_pub()) {
				mavlink_log_emergency(reporter.mavlink_log_pub(), "Emergency battery level\t");
			}

			break;
		}

	}

	rtlEstimateCheck(context, reporter, worst_battery_time_s);

	reporter.failsafeFlags().battery_unhealthy =
		// All connected batteries are regularly being published
		battery_stale
		// There is a required battery that's missing
		|| is_required_battery_missing
		// No currently-connected batteries have any fault
		|| battery_has_fault
		|| reporter.failsafeFlags().battery_warning == battery_status_s::WARNING_FAILED;

	if (reporter.failsafeFlags().battery_unhealthy
	    && !is_required_battery_missing && !battery_has_fault && !battery_stale) { // reported above already
		/* EVENT
		 * @description
		 * Make sure all batteries are operational.
		 */
		reporter.healthFailure(NavModes::All, health_component_t::battery, events::ID("check_battery_unhealthy"),
				       events::Log::Error, "Battery unhealthy");

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: Battery unhealthy");
		}
	}

	if (num_connected_batteries > 0) {
		reporter.setIsPresent(health_component_t::battery);
	}

	_last_armed = context.isArmed();
}

void BatteryChecks::batteryCountCheck(const Context &context, Report &reporter, int num_reporting_batteries,
				      uint8_t &worst_warning)
{
	const int num_required = _param_sys_has_num_bat.get();

	if (!_last_armed && context.isArmed()) {
		_num_batteries_at_arming = num_reporting_batteries;
	}

	if (num_reporting_batteries >= num_required) {
		return;
	}

	if (!context.isArmed()) {
		/* EVENT
		 * @description
		 * Fewer batteries are connected and reporting than the vehicle is configured to have.
		 *
		 * <profile name="dev">
		 * This check can be configured via <param>SYS_HAS_NUM_BAT</param> parameter.
		 * </profile>
		 */
		reporter.armingCheckFailure<uint8_t, uint8_t>(NavModes::All, health_component_t::battery,
				events::ID("check_battery_count_low"), events::Log::Error, "{1} of {2} batteries connected",
				num_reporting_batteries, num_required);

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: %i of %i batteries connected\t",
					     num_reporting_batteries, num_required);
		}

	} else if (_num_batteries_at_arming >= num_required) {
		/* EVENT
		 * @description
		 * A battery was lost in flight.
		 *
		 * <profile name="dev">
		 * This check can be configured via <param>SYS_HAS_NUM_BAT</param> parameter.
		 * </profile>
		 */
		reporter.healthFailure<uint8_t, uint8_t>(NavModes::All, health_component_t::battery,
				events::ID("check_battery_count_lost"), events::Log::Emergency, "{1} of {2} batteries connected",
				num_reporting_batteries, num_required);

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "%i of %i batteries connected\t", num_reporting_batteries,
					     num_required);
		}

		// trigger a battery failsafe action, without hiding a worse warning
		if (worst_warning < battery_status_s::WARNING_CRITICAL) {
			worst_warning = battery_status_s::WARNING_CRITICAL;
		}
	}
}

void BatteryChecks::unknownChargeCheck(Report &reporter, const battery_status_s &battery, int index)
{
	// an unknown state of charge must block arming, the warning it gets is up to the source
	// the battery library estimates the charge from the cell count, and sets the id to the BATn index
	const bool estimated = (battery.source == battery_status_s::SOURCE_POWER_MODULE)
			       || (battery.source == battery_status_s::SOURCE_ESCS);

	if (estimated) {
		/* EVENT
		 * @description
		 * The state of charge can't be estimated without knowing the number of cells.
		 *
		 * <profile name="dev">
		 * Configure the cell count with <param>BAT1_N_CELLS</param> (or the respective battery's parameter).
		 * </profile>
		 */
		reporter.armingCheckFailure<uint8_t>(NavModes::All, health_component_t::battery,
						     events::ID("check_battery_cell_count_unknown"),
						     events::Log::Error, "Battery {1}: charge unknown, set BAT{1}_N_CELLS", battery.id);

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: Battery %u charge unknown, set BAT%u_N_CELLS\t",
					     battery.id, battery.id);
		}

	} else {
		/* EVENT
		 * @description
		 * The battery doesn't report its state of charge.
		 *
		 * <profile name="dev">
		 * A DroneCAN battery with <param>UAVCAN_SUB_BAT</param> set to filter the data is estimated from its cell count:
		 * configure it with <param>BAT1_N_CELLS</param> (or the respective battery's parameter).
		 * </profile>
		 */
		reporter.armingCheckFailure<uint8_t>(NavModes::All, health_component_t::battery,
						     events::ID("check_battery_charge_unknown"),
						     events::Log::Error, "Battery {1}: charge unknown", index + 1);

		if (reporter.mavlink_log_pub()) {
			mavlink_log_critical(reporter.mavlink_log_pub(), "Preflight Fail: Battery %i charge unknown\t", index + 1);
		}
	}
}

void BatteryChecks::rtlEstimateCheck(const Context &context, Report &reporter, float worst_battery_time_s)
{
	rtl_time_estimate_s rtl_time_estimate;

	// Compare estimate of return time to estimate of remaining flight time
	// add hysteresis: if already in the condition, only get out of it if the remaining flight time is significantly higher again
	const float hysteresis_factor = reporter.failsafeFlags().battery_low_remaining_time ? 1.1f : 1.0f;

	reporter.failsafeFlags().battery_low_remaining_time = _rtl_time_estimate_sub.copy(&rtl_time_estimate)
			&& (hrt_absolute_time() - rtl_time_estimate.timestamp) < 3_s
			&& rtl_time_estimate.valid
			&& context.isArmed()
			&& PX4_ISFINITE(worst_battery_time_s)
			&& rtl_time_estimate.safe_time_estimate * hysteresis_factor >= worst_battery_time_s;


	// Every COM_LOW_BAT_ACT option at least warns on low remaining flight time (distance-aware return options return)
	if (reporter.failsafeFlags().battery_low_remaining_time) {
		/* EVENT
		 * @description
		 * <profile name="dev">
		 * The action (warning or distance-aware return) can be configured via <param>COM_LOW_BAT_ACT</param> parameter.
		 * </profile>
		 */
		reporter.armingCheckFailure(NavModes::All, health_component_t::battery, events::ID("check_battery_rem_flight_time_low"),
					    events::Log::Error, "Remaining flight time low");
	}

}
