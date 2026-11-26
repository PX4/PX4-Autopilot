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
	HorizontalApproach, // Positioning over landing target while maintaining altitude
	DescendAboveTarget, // Stay over landing target while descending
	FinalApproach, // Final landing approach, even without landing target
	Search, // Search for landing target
	Fallback, // Fallback landing method
	Done // Done landing
};

enum class PrecLandMode {
	Opportunistic = 1, // only do precision landing if landing target visible at the beginning
	Required = 2 // try to find landing target if not visible at the beginning
};

enum class VerticalAid {
	None = 0, // Remaining in landing and do not change the vertical behavior
	HoldAlt = 1, // Hold current altitude
	ClimbToSearch = 2 // Climb to SEARCH_ALT above ground level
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
	 * @param alt_amsl landing altitude [m AMSL] given by the landing waypoint, NAN if none
	 */
	void start(PrecLandMode mode, double lat, double lon, float alt_amsl);

	PrecLandMode get_mode() { return _mode; };

	bool is_activated() { return _is_activated; };

private:

	void updateParams() override;

	// run the control loop for each state
	void run_state_start();
	void run_state_horizontal_approach();
	void run_state_descend_above_target();
	void run_state_final_approach();
	void run_state_search();
	void run_state_fallback();

	// attempt to switch to a different state. Returns true if state change was successful, false otherwise
	bool switch_to_state_start();
	bool switch_to_state_horizontal_approach();
	bool switch_to_state_descend_above_target();
	bool switch_to_state_final_approach();
	bool switch_to_state_search();
	bool switch_to_state_fallback();
	bool switch_to_state_done();

	void print_state_switch_message(const char *state_name);

	// check if a given state could be changed into. Return true if possible to transition to state, false otherwise
	bool check_state_conditions(PrecLandState state);

	/**
	 * @brief Reset the current setpoint to the landing latitude, longitude, and altitude, and the setpoint type to LAND.
	 */
	void reset_to_landing_setpoint();

	/**
	 * @brief Correct the current setpoint using the target position
	 * @param vertical_aid behavior to adopt along the vertical axis (see VerticalAid for options)
	 * @param match_target_yaw whether to replace the current's setpoint with the target yaw
	 * @param use_slewrate_limit whether to apply a slew rate limit to x and y requested movement
	 */
	void aid_horizontally(VerticalAid vertical_aid, bool match_target_yaw, bool use_slewrate_limit);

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
	void slewrate(float &sp_x, float &sp_y);
	void clear_current_yaw_setpoint();

	// true if the landing target position is valid and not timed out
	bool target_acquired();

	// true if the vehicle is horizontally within PLD_HACC_RAD of the target position setpoint
	bool within_acceptance_radius();

	// true if the vehicle is horizontally within PLD_DRIFT_RAD of the target position setpoint, or PLD_DRIFT_RAD is 0
	bool within_drift_radius();

	// true if the vehicle is lower than PLD_FAPPR_ALT above the ground estimate
	bool below_final_approach_alt();

	/**
	 * @brief Update ground altitude using this order : target altitude, distance sensor altitude, landing waypoint altitude, home altitude, 0 AMSL
	 */
	void update_ground_alt();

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
	bool _target_pose_updated{false}; /**< wether the landing target position message is updated */

	MapProjection _map_ref{}; /**< class for local/global projections */

	uint64_t _state_start_time{0}; /**< time when we entered current state */
	uint64_t _last_slewrate_time{0}; /**< time when we last limited setpoint changes */
	uint64_t _target_acquired_time{0}; /**< time when we first saw the landing target during search */
	uint64_t _point_reached_time{0}; /**< time when we reached a setpoint */

	int _search_cnt{0}; /**< counter of how many times we had to search for the landing target */
	float _start_alt{0.0f}; /**< Altitude at start of precision landing */
	bool _landing_sp_captured{false}; /**< Is the landing waypoint captured */
	bool _landing_alt_valid{false}; /**< Whether the original setpoint gave a valid landing altitude */
	float _landing_alt{0.0f}; /**< Landing altitude given by the landing waypoint */
	double _landing_lat{0.0};  /**< Landing latitude given by the landing waypoint and updated with the target */
	double _landing_lon{0.0};  /**< Landing longitude given by the landing waypoint and updated with the target*/
	float _ground_alt{0.0f}; /**< Current estimate of ground altitude */
	float _land_alt{NAN}; /**< Landing altitude AMSL given by the landing waypoint, NAN if none */
	float _hold_alt{0.0f}; /**< Altitude captured when entering VerticalAid::HoldAlt */
	bool _below_search_alt{false}; /**< Whether the vehicle has been below the search altitude during the current search */
	bool _fallback_xy_frozen{false}; /**< Whether the fallback landing stopped following the target close to the ground */
	VerticalAid _last_vertical_aid{VerticalAid::None}; /**< Vertical aid applied by the previous setpoint update */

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
	float	_param_acceleration_hor{0.0f};
	float	_param_xy_vel_cruise{0.0f};

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
# if defined(CONFIG_VTEST_MOVING)
	param_t	_handle_param_z_v_auto_dn {PARAM_INVALID};
	float	_param_z_v_auto_dn{0.0f};
# endif // CONFIG_VTEST_MOVING
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

};
