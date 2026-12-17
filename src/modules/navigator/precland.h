/***************************************************************************
 *
 *   Copyright (c) 2017 PX4 Development Team. All rights reserved.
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
 * @file precland.h
 *
 * Helper class to do precision landing with a landing target
 *
 * @author Nicolas de Palezieux (Sunflower Labs) <ndepal@gmail.com>
 */

#pragma once

#include <matrix/math.hpp>
#include <lib/geo/geo.h>
#include <px4_platform_common/module_params.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/landing_target_pose.h>

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
#include <uORB/topics/prec_land_status.h>
#include <uORB/topics/vte_orientation.h>
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

#include "navigator_mode.h"
#include "mission_block.h"

enum class PrecLandState {
	Start, // Starting state
	DescendWithoutTarget, // Descend while the target is not seen, to PLD_SRCH_ALT if search is enabled, else to touchdown
	Search, // Search for landing target
	HorizontalApproach, // Positioning over landing target while maintaining altitude
	DescendAboveTarget, // Stay over landing target while descending
	FinalApproach, // Final landing approach, even without landing target
	Fallback, // Fallback landing method
	Done // Done landing
};

enum class PrecLandMode {
	Opportunistic = 1, // land normally and use the landing target if it becomes visible, never search
	Required = 2 // search for the landing target below PLD_SRCH_ALT if it is not visible
};

class PrecLand : public MissionBlock, public ModuleParams
{
public:
	PrecLand(Navigator *navigator);
	~PrecLand() override = default;

	void on_activation() override;
	void on_active() override;
	void on_inactivation() override;

	/**
	 * Start a new precision landing at the given landing point. Call after on_activation().
	 * @param alt_amsl landing altitude [m AMSL] given by the landing waypoint, NAN to use the ground below
	 */
	void start(PrecLandMode mode, double lat, double lon, float alt_amsl);

	PrecLandMode get_mode() { return _mode; };

	bool is_activated() { return _is_activated; };

private:

	void updateParams() override;

	// run the control loop for each state
	void run_state_start();
	void run_state_descend_without_target();
	void run_state_horizontal_approach();
	void run_state_descend_above_target();
	void run_state_final_approach();
	void run_state_search();
	void run_state_fallback();

	// switch to the given state, capturing the state specific setpoints (hold altitude, aim point)
	void switch_to_state(PrecLandState state);

	// search again from the current position if searches are left, fall back otherwise
	void target_lost();

	// land at the given local position, at the landing waypoint altitude
	void land_at(matrix::Vector2f xy, bool track_target_yaw);

	// hold the given local position and altitude
	void hold_at(matrix::Vector2f xy, float alt);

	/**
	 * Compute the horizontal landing-target position setpoint in the local NED frame.
	 *
	 * For a static target, returns the latest absolute target position.
	 * For a moving target (only when the vision target estimator is built with
	 * CONFIG_VTEST_MOVING and the target velocity is valid), shifts the position forward along
	 * the estimated absolute target velocity by an intersection time bounded by
	 * PLD_MOVING_T_MIN / PLD_MOVING_T_MAX, so the vehicle aims at where the target will be at
	 * touchdown rather than where it was last seen.
	 */
	matrix::Vector2f get_target_position_setpoint();

	// limit the velocity and acceleration of the horizontal setpoint, returns the limited setpoint
	matrix::Vector2f slewrate(const matrix::Vector2f &sp);
	void clear_current_yaw_setpoint();

	// time since the current state was entered [s]
	float time_in_state();

	// horizontal target position setpoint in the local frame
	matrix::Vector2f target_xy();

	// horizontal vehicle position in the local frame
	matrix::Vector2f vehicle_xy();

	// true if a landing target position was received within PLD_BTOUT, its absolute position is valid
	// and it is expressed relative to the current local origin
	bool target_valid();

	// re-initialize _map_ref when the local origin changes and carry _aim_xy into the new frame
	void update_map_ref();

	// true if the target is valid and was seen in the past 0.5 s
	bool target_seen();

	// true if the vehicle is horizontally within r of the target position setpoint
	bool target_within(float r);

	// true if searching for the target is enabled in the current mode
	bool search_enabled();

	// true if the vehicle is horizontally within the acceptance radius of the aim point
	bool at_land_point();

	// AMSL of the vehicle
	float vehicle_alt();

	// height of the vehicle above the landing target [m], NAN if the target or the vehicle altitude is invalid
	float height_above_target();

	// height of the vehicle above the ground [m] from the sources enabled in MPC_LAND_GND_SRC
	float height_above_ground();

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	void update_current_yaw_setpoint();
	void reset_target_yaw_state();
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	landing_target_pose_s _target_pose{}; /**< precision landing target position */

	uORB::Subscription _target_pose_sub{ORB_ID(landing_target_pose)};

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	uORB::Subscription _target_orientation_sub {ORB_ID(vte_orientation)};
	float _target_yaw{0.f};
	bool _target_yaw_valid{false};
	hrt_abstime _last_target_yaw_update{0};
	uORB::Publication<prec_land_status_s> _prec_land_status_pub {ORB_ID(prec_land_status)};
	void publish_prec_land_status(uint8_t state);
	static uint8_t map_prec_land_state(PrecLandState state);
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	bool _target_pose_valid{false}; /**< whether we have received a landing target position message */
	MapProjection _map_ref{}; /**< class for local/global projections */

	uint64_t _state_start_time{0}; /**< time when we entered current state */
	uint64_t _last_slewrate_time{0}; /**< time when we last limited setpoint changes */
	hrt_abstime _centered_since{0}; /**< time since when the vehicle is seen centered above the target */

	int _search_cnt{0}; /**< counter of how many times we had to search for the landing target */
	float _hold_alt{0.0f}; /**< Altitude at which to hold the drone when calling hold_at() */
	float _land_alt{NAN}; /**< Landing altitude AMSL of the landing waypoint or of the ground at the start, NAN if unknown */
	matrix::Vector2f _aim_xy{}; /**< Local position to land at or hold above */

	matrix::Vector2f _sp_pev;
	matrix::Vector2f _sp_pev_prev;

	PrecLandState _state{PrecLandState::Start};

	PrecLandMode _mode{PrecLandMode::Opportunistic};

	bool _is_activated {false}; /**< indicates if precland is activated */

	DEFINE_PARAMETERS(
#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
		(ParamInt<px4::params::PLD_YAW_EN>) _param_pld_yaw_en,
# if defined(CONFIG_VTEST_MOVING)
		(ParamFloat<px4::params::PLD_MOVING_T_MAX>) _param_pld_moving_t_max,
		(ParamFloat<px4::params::PLD_MOVING_T_MIN>) _param_pld_moving_t_min,
# endif // CONFIG_VTEST_MOVING
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
		(ParamFloat<px4::params::PLD_BTOUT>) _param_pld_btout,
		(ParamFloat<px4::params::PLD_HACC_RAD>) _param_pld_hacc_rad,
		(ParamFloat<px4::params::PLD_DRIFT_RAD>) _param_pld_drift_rad,
		(ParamFloat<px4::params::PLD_FAPPR_ALT>) _param_pld_fappr_alt,
		(ParamFloat<px4::params::PLD_SRCH_ALT>) _param_pld_srch_alt,
		(ParamFloat<px4::params::PLD_SRCH_TOUT>) _param_pld_srch_tout,
		(ParamInt<px4::params::PLD_MAX_SRCH>) _param_pld_max_srch
	)

	// non-navigator parameters
	param_t	_handle_param_acceleration_hor{PARAM_INVALID};
	param_t	_handle_param_xy_vel_cruise{PARAM_INVALID};
	param_t	_handle_param_mpc_land_gnd_src{PARAM_INVALID};
	float	_param_acceleration_hor{0.0f};
	float	_param_xy_vel_cruise{0.0f};
	int32_t	_param_mpc_land_gnd_src{25}; ///< MPC_LAND_GND_SRC default, used when mc_pos_control is not built

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
# if defined(CONFIG_VTEST_MOVING)
	param_t	_handle_param_z_v_auto_dn {PARAM_INVALID};
	float	_param_z_v_auto_dn{0.0f};
# endif // CONFIG_VTEST_MOVING
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

};
