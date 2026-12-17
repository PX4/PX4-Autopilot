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

#pragma once

#include "framework.h"

#include <px4_boardconfig.h>

#if CONFIG_NAVIGATOR_ADSB
#include <uORB/topics/detect_and_avoid.h>
#endif // CONFIG_NAVIGATOR_ADSB


class Failsafe : public FailsafeBase
{
public:
	Failsafe(ModuleParams *parent) : FailsafeBase(parent) {}

protected:

	void checkStateAndMode(const hrt_abstime &time_us, const State &state,
			       const failsafe_flags_s &status_flags) override;
	Action checkModeFallback(const failsafe_flags_s &status_flags, uint8_t user_intended_mode) const override;

	uint8_t modifyUserIntendedMode(Action previous_action, Action current_action,
				       uint8_t user_intended_mode) const override;

private:
	void updateArmingState(const hrt_abstime &time_us, bool armed, const failsafe_flags_s &status_flags);

	enum class LinkLossExceptionBits : int32_t {
		Mission = (1 << 0),
		AutoModes = (1 << 1),
		Offboard = (1 << 2),
		ExternalMode = (1 << 3),
		AltitudeCruise = (1 << 4)
	};

	// COM_LOW_BAT_ACT parameter values
	enum class LowBatteryAction : int32_t {
		Warning = 0, // Warning
		Return = 1, // Return mode (deprecated)
		Land = 2, // Land mode
		ReturnOrLand = 3, // Return mode at critically low level, Land mode at current position if reaching dangerously low levels, plus distance-aware return
		ReturnOrTerminate = 4, // Return mode at critically low level, Terminate if reaching dangerously low levels, plus distance-aware return
		ReturnOrLandWithoutDistanceAwareReturn = 5, // ReturnOrLand, but only warn when the remaining flight time is only just enough to return
		ReturnOrTerminateWithoutDistanceAwareReturn = 6 // ReturnOrTerminate, but only warn when the remaining flight time is only just enough to return
	};

	enum class offboard_loss_failsafe_mode : int32_t {
		Position_mode = 0,
		Altitude_mode = 1,
		Stabilized = 2,
		Return_mode = 3,
		Land_mode = 4,
		Hold_mode = 5,
		Terminate = 6,
		Disarm = 7,
	};

	enum class actuator_failure_failsafe_mode : int32_t {
		Warning_only = 0,
		Hold_mode = 1,
		Land_mode = 2,
		Return_mode = 3,
		Terminate = 4,
	};

	enum class geofence_violation_action : int32_t {
		None = 0,
		Warning = 1,
		Hold_mode = 2,
		Return_mode = 3,
		Terminate = 4,
		Land_mode = 5,
	};

	enum class gcs_connection_loss_failsafe_mode : int32_t {
		Disabled = 0,
		Hold_mode = 1,
		Return_mode = 2,
		Land_mode = 3,
		Terminate = 5,
		Disarm = 6,
		Hold_mode_no_failsafe = 7, ///< No failsafe: Commander switches to Hold as a regular mode change (NAV_RCL_ACT only)
	};

	enum class command_after_quadchute : int32_t {
		Warning_only = -1,
		Return_mode = 0,
		Land_mode = 1,
		Hold_mode = 2,
	};

	// COM_RC_IN_MODE parameter values
	enum class RcInMode : int32_t {
		RcOnly = 0,
		MavLinkOnly = 1,
		RcOrMavlinkWithFallback = 2,
		RcOrMavlinkKeepFirst = 3,
		DisableManualControl = 4,
		PriorityRcThenMavlinkAscending = 5,
		PriorityMavlinkAscendingThenRc = 6,
		PriorityRcThenMavlinkDescending = 7,
		PriorityMavlinkDescendingThenRc = 8
	};

	enum class command_after_high_wind_failsafe : int32_t {
		None = 0,
		Warning = 1,
		Hold_mode = 2,
		Return_mode = 3,
		Terminate = 4,
		Land_mode = 5
	};

	enum class command_after_pos_low_failsafe : int32_t {
		None = 0,
		Warning = 1,
		Hold_mode = 2,
		Return_mode = 3,
		Terminate = 4,
		Land_mode = 5
	};

	enum class open_drone_id_failsafe_mode : int32_t {
		None = 0,
		Warning = 1,
		Error = 2,
		Return_mode = 3,
		Land_mode = 4,
		Terminate = 5,
	};

	enum class parachute_unhealthy_failsafe_mode : int32_t {
		Disabled = 0,
		Warning = 1,
		Error = 2,
		Return = 3,
		Land = 4,
	};

	enum class gps_redundancy_failsafe_mode : int32_t {
		Warning = 0,
		Return_mode = 1,
		Land_mode = 2,
		Terminate = 3,
		Block_arming = 4,
	};

	static ActionOptions fromNavDllOrRclActParam(int param_value);

	static ActionOptions fromGfActParam(int param_value);
	static ActionOptions fromGfContActParam(int param_value);
	static ActionOptions fromActuatorFailureActParam(int param_value);
	static ActionOptions fromBatteryWarningActParam(int param_value, uint8_t battery_warning);
	static ActionOptions fromQuadchuteActParam(int param_value);
	static Action fromOffboardLossActParam(int param_value, uint8_t &user_intended_mode);
	static ActionOptions fromHighWindLimitActParam(int param_value);
	static ActionOptions fromPosLowActParam(int param_value);
	static ActionOptions fromOdidFailActParam(int param_value);
	static ActionOptions fromParachuteActParam(int param_value);
	static ActionOptions fromTrafficAvoidanceActParam(int param_value);
#if CONFIG_NAVIGATOR_ADSB
	static ActionOptions fromTrafficConflictAction(uint8_t traffic_conflict_action);
#endif // CONFIG_NAVIGATOR_ADSB
	static ActionOptions fromGnssLossActParam(int param_value);

	static bool isFailsafeIgnored(uint8_t user_intended_mode, int32_t exception_mask_parameter);

	Action manualControlLossFallbackAction() const
	{
		// A NAV_RCL_ACT value with no failsafe action of its own, like "Hold mode (no failsafe)", still has to
		// replace a manual mode that cannot be flown without manual control. Hold is what that setting promises
		// for the manual case, and the action cascade escalates from there if Hold cannot run.
		const Action action = fromNavDllOrRclActParam(_param_nav_rcl_act.get()).action;
		return (action == Action::None) ? Action::Hold : action;
	}

	const int _caller_id_mode_fallback{genCallerId()};
	bool _last_state_mode_fallback{false};

	const int _caller_id_battery_warning_low{genCallerId()}; ///< battery warning caller ID's: use different ID's as they have different actions
	bool _last_state_battery_warning_low{false};
	const int _caller_id_battery_warning_critical{genCallerId()};
	bool _last_state_battery_warning_critical{false};
	const int _caller_id_battery_warning_emergency{genCallerId()};
	bool _last_state_battery_warning_emergency{false};
	const int _caller_id_fd_esc_arming{genCallerId()};
	bool _last_state_fd_esc_arming{false};
	const int _caller_id_fd_motor_stuck{genCallerId()};
	bool _last_state_fd_motor_stuck{false};
	const int _caller_id_battery_unhealthy_spoolup{genCallerId()};
	bool _last_state_battery_unhealthy_spoolup{false};

#if CONFIG_NAVIGATOR_ADSB
	// Traffic conflict caller ID's, one per conflict level (low, medium, high, critical): a higher level is a new
	// failsafe, so it acts again after the pilot took over
	static constexpr int kTrafficConflictLevels{detect_and_avoid_s::DAA_CONFLICT_LVL_CRITICAL};
	static_assert(kTrafficConflictLevels == 4, "one genCallerId() per conflict level");
	const int _caller_id_traffic_conflict[kTrafficConflictLevels] {genCallerId(), genCallerId(), genCallerId(), genCallerId()};
	bool _last_state_traffic_conflict[kTrafficConflictLevels] {};
#endif // CONFIG_NAVIGATOR_ADSB

	hrt_abstime _armed_time{0};
	bool _was_armed{false};
	bool _manual_control_lost_at_arming{false}; ///< true if manual control was lost at arming time
	uint8_t _battery_warning_at_arming{0}; ///< low battery state at arming time

	DEFINE_PARAMETERS_CUSTOM_PARENT(FailsafeBase,
					(ParamInt<px4::params::NAV_DLL_ACT>) 	_param_nav_dll_act,
					(ParamInt<px4::params::NAV_RCL_ACT>) 	_param_nav_rcl_act,
					(ParamInt<px4::params::COM_RCL_EXCEPT>) _param_com_rcl_except,
					(ParamInt<px4::params::COM_DLL_EXCEPT>) _param_com_dll_except,
					(ParamInt<px4::params::COM_RC_IN_MODE>) _param_com_rc_in_mode,
					(ParamInt<px4::params::GF_ACTION>)  	_param_gf_action,
					(ParamInt<px4::params::GF_CONT_ACTION>) _param_gf_cont_action,
					(ParamFloat<px4::params::COM_SPOOLUP_TIME>) _param_com_spoolup_time,
					(ParamInt<px4::params::CBRK_FLIGHTTERM>) _param_cbrk_flightterm,
					(ParamInt<px4::params::COM_ACT_FAIL_ACT>) _param_com_act_fail_act,
					(ParamInt<px4::params::COM_LOW_BAT_ACT>) _param_com_low_bat_act,
					(ParamInt<px4::params::COM_OBL_RC_ACT>) _param_com_obl_rc_act,
					(ParamInt<px4::params::COM_QC_ACT>) _param_com_qc_act,
					(ParamInt<px4::params::COM_WIND_MAX_ACT>) _param_com_wind_max_act,
					(ParamInt<px4::params::COM_POS_LOW_ACT>) _param_com_pos_low_act,
					(ParamInt<px4::params::COM_ARM_ODID>) _param_com_arm_odid,
					(ParamInt<px4::params::COM_PARACHUTE>) _param_com_parachute,
					(ParamInt<px4::params::COM_TRAFF_AVOID>) _param_com_traff_avoid,
					(ParamInt<px4::params::COM_GNSSLOSS_ACT>) _param_com_gnssloss_act
				       );

};
