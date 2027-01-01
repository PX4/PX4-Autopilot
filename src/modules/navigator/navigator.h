/***************************************************************************
 *
 *   Copyright (c) 2013-2017 PX4 Development Team. All rights reserved.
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
 * @file navigator.h
 * Helper class to access missions
 * @author Julian Oes <julian@oes.ch>
 * @author Anton Babushkin <anton.babushkin@me.com>
 * @author Thomas Gubler <thomasgubler@gmail.com>
 * @author Lorenz Meier <lorenz@px4.io>
 */

#pragma once

#include "course.h"
#include "geofence.h"
#include "land.h"
#include "precland.h"
#include "loiter.h"
#include "mission_route_cache.h"
#include "mission.h"
#include "navigator_mode.h"
#include "rtl.h"
#include "mission_return.h"
#include "takeoff.h"
#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
#include "prec_takeoff.h"
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
#if CONFIG_NAVIGATOR_ADSB
#include "DetectAndAvoid/detect_and_avoid.h"
#endif // CONFIG_NAVIGATOR_ADSB
#if CONFIG_MODE_NAVIGATOR_VTOL_TAKEOFF
#include "vtol_takeoff.h"
#endif //CONFIG_MODE_NAVIGATOR_VTOL_TAKEOFF

#include "navigation.h"

#if CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE
#include "RTLPlanner/geofence_avoidance_planner.h"
#endif // CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE

#include <uORB/SubscriptionMultiArray.hpp>
#include <uORB/topics/telemetry_status.h>

#include <lib/perf/perf_counter.h>
#include <px4_platform_common/events.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/distance_sensor_mode_change_request.h>
#include <uORB/topics/fixed_wing_lateral_guidance_status.h>
#include <uORB/topics/fixed_wing_takeoff_status.h>
#include <uORB/topics/geofence_result.h>
#include <uORB/topics/gimbal_manager_set_attitude.h>
#include <uORB/topics/home_position.h>
#include <uORB/topics/mission.h>
#include <uORB/topics/mission_result.h>
#include <uORB/topics/navigator_status.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/position_controller_landing_status.h>
#include <uORB/topics/position_controller_status.h>
#include <uORB/topics/position_setpoint_triplet.h>
#include <uORB/topics/takeoff_status.h>
#include <uORB/topics/transponder_report.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_command_ack.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_gnss.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_roi.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vtol_vehicle_status.h>
#include <uORB/topics/mode_completed.h>
#include <uORB/uORB.h>

using namespace time_literals;

/**
 * Number of navigation modes that need on_active/on_inactive calls
 */
#define NAVIGATOR_MODE_ARRAY_SIZE 9

class Navigator : public ModuleBase, public ModuleParams
{
public:
	static Descriptor desc;

	Navigator();
	~Navigator() override;

	Navigator(const Navigator &) = delete;
	Navigator operator=(const Navigator &) = delete;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int run_trampoline(int argc, char *argv[]);

	/** @see ModuleBase */
	static Navigator *instantiate(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	/** @see ModuleBase::run() */
	void run() override;

	/** @see ModuleBase::print_status() */
	int print_status() override;

	/**
	 * Load fence from file
	 */
	void load_fence_from_file(const char *filename);

	/**
	 * @brief Publish a given specified vehicle command
	 *
	 * Fill in timestamp, source and target IDs.
	 * target_component special handling (e.g. For Camera control, set camera ID)
	 *
	 * @param vehicle_command Vehicle command to publish
	 */
	void publish_vehicle_command(vehicle_command_s &vehicle_command);
	void abort_front_transition();
	void hold_current_position() { _loiter.set_loiter_position({}); }

#if CONFIG_NAVIGATOR_ADSB
	/**
	 * Check nearby traffic for potential collisions
	 */
	void check_traffic();
#endif // CONFIG_NAVIGATOR_ADSB
#if CONFIG_NAVIGATOR_ADSB_FAKE_TRAFFIC
	void run_fake_traffic(DetectAndAvoid::FakeTraffMode mode = DetectAndAvoid::FakeTraffMode::kUniqueIds);
	void stop_fake_traffic();
#endif // CONFIG_NAVIGATOR_ADSB_FAKE_TRAFFIC

	/**
	 * Setters
	 */
	void set_position_setpoint_triplet_updated() { _pos_sp_triplet_updated = true; }
	void set_mission_result_updated() { _mission_result_updated = true; }

	/**
	 * Getters
	 */
	home_position_s             *get_home_position() { return &_home_pos; }
	mission_result_s            *get_mission_result() { return &_mission_result; }
	position_setpoint_triplet_s *get_position_setpoint_triplet() { return &_pos_sp_triplet; }
	position_setpoint_triplet_s *get_reposition_triplet() { return &_reposition_triplet; }
	position_setpoint_triplet_s *get_takeoff_triplet() { return &_takeoff_triplet; }
	vehicle_global_position_s   *get_global_position() { return &_global_pos; }
	vehicle_land_detected_s     *get_land_detected() { return &_land_detected; }
	takeoff_status_s            *get_takeoff_status() { return &_takeoff_status; }
	vehicle_local_position_s    *get_local_position() { return &_local_pos; }
	vehicle_status_s            *get_vstatus() { return &_vstatus; }
	MissionRouteCache           &get_mission_route_cache() { return _mission_route_cache; }

	PrecLand *get_precland() { return &_precland; } /**< allow others, e.g. Mission, to use the precision land block */
#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	PrecTakeoff *get_prec_takeoff() { return &_prec_takeoff; } /**< used by MissionBlock during vertical takeoffs */
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	Course *get_course() { return &_course; }
#if CONFIG_NAVIGATOR_ADSB
	DetectAndAvoid *get_detect_and_avoid() { return &_detect_and_avoid; }
#endif // CONFIG_NAVIGATOR_ADSB

	const PositionYawSetpoint &get_last_pos_with_gcs_heartbeat() const { return _last_pos_with_gcs_heartbeat; }

	const vehicle_roi_s &get_vroi() { return _vroi; }

	void reset_vroi() { _vroi = {}; }

	bool home_alt_valid() { return (_home_pos.valid_alt); }

	bool home_global_position_valid() { return (_home_pos.valid_alt && _home_pos.valid_hpos); }

	/**
	 * Whether the fixed-wing mode manager has finished the climbout of the current takeoff.
	 * Falls back to the given altitude when no takeoff is being flown.
	 */
	bool fw_climbout_completed(float fallback_altitude_amsl);

	/**
	 * Whether a multicopter's takeoff state machine reports flight, always true for other vehicle types.
	 * The land detector alone can report flying as soon as a multicopter is armed on a moving platform.
	 */
	bool mc_takeoff_completed() const;

	Geofence &get_geofence() { return _geofence; }

#if CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE
	GeofenceAvoidancePlanner &get_geofence_avoidance_planner() { return _geofence_avoidance_planner; }

	/**
	 * Margin (m) by which the geofence avoidance planner shrinks inclusion
	 * polygons and expands exclusion polygons.
	 */
	float geofence_avoidance_margin() const;
#endif // CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE

	float get_default_loiter_rad() const { return fabsf(_param_nav_loiter_rad.get()); }
	bool get_default_loiter_CCW() { return _param_nav_loiter_rad.get() < -FLT_EPSILON; }

	/**
	 * Returns the default acceptance radius defined by the parameter
	 */
	float get_default_acceptance_radius() const;

	/**
	 * Get the acceptance radius
	 *
	 * @return the distance at which the next waypoint should be used
	 */
	float get_acceptance_radius() const;

	/**
	 * Check whether the vehicle is currently established on a circular loiter (orbit)
	 * defined by the given setpoint.
	 *
	 * True only if the setpoint is a valid ORBIT-pattern loiter and the vehicle is within
	 * one acceptance radius of the loiter circle. Used to decide whether a Hold/pause,
	 * geofence loiter or return climb should continue the existing orbit instead of
	 * re-centering it on the current position.
	 *
	 * @param sp the loiter setpoint to test against
	 * @return true if the vehicle is established on the orbit described by sp
	 */
	bool is_established_on_loiter(const position_setpoint_s &sp) const;

	/**
	 * Get the altitude acceptance radius
	 *
	 * @return the distance from the target altitude before considering the waypoint reached
	 */
	float get_altitude_acceptance_radius();

	/**
	 * Get the cruising speed
	 *
	 * @return the desired cruising speed for this mission
	 */
	float get_cruising_speed() { return _cruising_speed_current_mode; }

	/**
	 * Set the cruising speed
	 *
	 * Passing a negative value will reset the cruising speed
	 * to its default value. Will automatically be reset to default
	 * on mode switch.
	 */
	void set_cruising_speed(float desired_speed) { _cruising_speed_current_mode = desired_speed; }

	/**
	 * Reset cruising speed to default values
	 */
	void reset_cruising_speed() { _cruising_speed_current_mode = -1.f; }

	/**
	 *  Set triplets to invalid
	 */
	void reset_triplets();

	/**
	 *  Set position setpoint to safe defaults
	 */
	void reset_position_setpoint(position_setpoint_s &sp);

	/**
	 * Get the target throttle
	 *
	 * @return the desired throttle for this mission
	 */
	float get_cruising_throttle();

	/**
	 * Set the target throttle
	 */
	void set_cruising_throttle(float throttle = NAN) { _mission_throttle = throttle; }

	/**
	 * Get if the yaw acceptance is required at the current mission item
	 *
	 * @param mission_item_yaw the yaw to use in case the controller-derived radius is finite
	 *
	 * @return true if the yaw acceptance is required, false if not required
	 */
	bool get_yaw_to_be_accepted(float mission_item_yaw);

	orb_advert_t *get_mavlink_log_pub() { return &_mavlink_log_pub; }

	void set_mission_failure_heading_timeout();

	bool get_mission_start_land_available() { return _mission.get_land_start_available(); }

	// Return
	bool in_rtl_state() const { return _vstatus.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_RTL; }
	bool missionReturnConsidersLanding() const { return _param_mis_rtn_goal.get() == 1; }

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	/** The final approach handed from one Return mode to the other during a mode change. */
	struct ReturnLanding {
		mission_s mission;
		mission_item_s item;
	};
	ReturnLanding &returnLanding() { return _return_landing; }
#endif

	bool abort_landing();

	void geofence_breach_check();

	// Param access
	int get_loiter_min_alt() const { return _param_nav_min_ltr_alt.get(); }
	int get_landing_abort_min_alt() const { return _param_mis_lnd_abrt_alt.get(); }
	float get_param_mis_takeoff_alt() const { return _param_mis_takeoff_alt.get(); }
	float get_yaw_timeout() const { return _param_mis_yaw_tmt.get(); }
	float get_yaw_threshold() const { return math::radians(_param_mis_yaw_err.get()); }
	float get_nav_min_gnd_dist_param() const { return _param_nav_min_gnd_dist.get(); }
	bool get_nav_force_vt_param() const { return _param_nav_force_vt.get(); }

	float get_vtol_back_trans_deceleration() const { return _param_back_trans_dec_mss; }

	float get_fw_roll_limit() const { return math::radians(_param_fw_r_lim); }

	bool force_vtol();

	/**
	 * After a quadchute the next front transition would likely fail too, so navigator does not command one.
	 * The quadchute stays latched until a front transition is commanded (e.g. by the pilot) or the vehicle reboots.
	 */
	bool front_transition_inhibited() const { return _front_transition_inhibited; }

	void acquire_gimbal_control();
	void release_gimbal_control();
	void set_gimbal_neutral();

	/* Set gimbal to neutral position (level with horizon) to reduce risk of damage on landing.
	The commands are executed after time delay. */
	void neutralize_gimbal_if_control_activated();
	/* Accepts a new timestamp only if the current timestamp is UINT64_MAX, preventing the
	timer from resetting during an ongoing neutral command. */
	void activate_set_gimbal_neutral_timer(const hrt_abstime timestamp);

	void preproject_stop_point(double &lat, double &lon);

	void stop_capturing_images();
	void disable_camera_trigger();

	void mode_completed(uint8_t nav_state, uint8_t result = mode_completed_s::RESULT_SUCCESS);

	void set_failsafe_status(uint8_t nav_state, bool failsafe);

	void sendWarningDescentStoppedDueToTerrain();

	void trigger_hagl_failsafe(uint8_t nav_state);

private:
	NavigatorMode *selectReturnMode();
	void runNavigationModes(NavigatorMode *next);

	friend class MissionBaseTestNavigator;

	orb_sub_t _local_pos_sub{ORB_SUB_INVALID};
	orb_sub_t _mission_sub{ORB_SUB_INVALID};
	orb_sub_t _vehicle_status_sub{ORB_SUB_INVALID};

	uORB::SubscriptionData<position_controller_status_s> _position_controller_status_sub{ORB_ID(position_controller_status)};
	uORB::SubscriptionData<fixed_wing_lateral_guidance_status_s> _fw_lateral_guidance_status_sub{ORB_ID(fixed_wing_lateral_guidance_status)};
	uORB::Subscription _takeoff_status_sub{ORB_ID(takeoff_status)};

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::Subscription _global_pos_sub{ORB_ID(vehicle_global_position)};	/**< global position subscription */
	uORB::Subscription _vehicle_gnss_sub{ORB_ID(vehicle_gnss)};		/**< gps position subscription */
	uORB::Subscription _home_pos_sub{ORB_ID(home_position)};		/**< home position subscription */
	uORB::Subscription _land_detected_sub{ORB_ID(vehicle_land_detected)};	/**< vehicle land detected subscription */
	uORB::Subscription _pos_ctrl_landing_status_sub{ORB_ID(position_controller_landing_status)};	/**< position controller landing status subscription */
	uORB::Subscription _fw_takeoff_status_sub{ORB_ID(fixed_wing_takeoff_status)};	/**< fixed-wing takeoff status subscription */
	uORB::Subscription _vehicle_command_sub{ORB_ID(vehicle_command)};	/**< vehicle commands (onboard and offboard) */
	uORB::Subscription _vtol_vehicle_status_sub{ORB_ID(vtol_vehicle_status)};

	uORB::Publication<geofence_result_s>		_geofence_result_pub{ORB_ID(geofence_result)};
	uORB::Publication<mission_result_s>		_mission_result_pub{ORB_ID(mission_result)};
	uORB::Publication<navigator_status_s>		_navigator_status_pub{ORB_ID(navigator_status)};
	uORB::Publication<position_setpoint_triplet_s>	_pos_sp_triplet_pub{ORB_ID(position_setpoint_triplet)};
	uORB::Publication<vehicle_command_ack_s>	_vehicle_cmd_ack_pub{ORB_ID(vehicle_command_ack)};
	uORB::Publication<vehicle_command_s>		_vehicle_cmd_pub{ORB_ID(vehicle_command)};
	uORB::Publication<vehicle_roi_s>		_vehicle_roi_pub{ORB_ID(vehicle_roi)};
	uORB::Publication<mode_completed_s> _mode_completed_pub{ORB_ID(mode_completed)};
	uORB::PublicationData<distance_sensor_mode_change_request_s> _distance_sensor_mode_change_request_pub{ORB_ID(distance_sensor_mode_change_request)};

	orb_advert_t	_mavlink_log_pub{nullptr};	/**< the uORB advert to send messages over mavlink */

	// Subscriptions
	home_position_s					_home_pos{};		/**< home position for Return */
	mission_result_s				_mission_result{};
	vehicle_global_position_s			_global_pos{};		/**< global vehicle position */
	vehicle_gnss_s				_vehicle_gnss{};	/**< gps position */
	vehicle_land_detected_s				_land_detected{};	/**< vehicle land_detected */
	takeoff_status_s				_takeoff_status{};	/**< multicopter takeoff state machine */
	vehicle_local_position_s			_local_pos{};		/**< local vehicle position */
	vehicle_status_s				_vstatus{};		/**< vehicle status */
	bool _front_transition_inhibited{false};

	// Publications
	geofence_result_s				_geofence_result{};
	navigator_status_s				_navigator_status{};
	position_setpoint_triplet_s			_pos_sp_triplet{};	/**< triplet of position setpoints */
	position_setpoint_triplet_s			_reposition_triplet{};	/**< triplet for non-mission direct position command */
	position_setpoint_triplet_s			_takeoff_triplet{};	/**< triplet for non-mission direct takeoff command */
	vehicle_roi_s					_vroi{};		/**< vehicle ROI */


	perf_counter_t	_loop_perf;			/**< loop performance counter */

	Geofence	_geofence;			/**< class that handles the geofence */
	hrt_abstime _last_geofence_check{0};
	bool _geofence_emer_reposition_sent{false};	/**< reposition triplet sent for the current emergency geofence breach */
	bool _geofence_cont_reposition_sent{false};	/**< reposition triplet sent for the current contingency geofence breach */
	bool _geofence_emer_breach_reported{false};	/**< the last check found a reported emergency geofence breach */
	bool _geofence_cont_breach_reported{false};	/**< the last check found a reported contingency geofence breach */
	hrt_abstime _time_loitering_after_gf_breach{0};	/**< latches breach state while loitering, prevents reposition center walking */
#if CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE
	GeofenceAvoidancePlanner _geofence_avoidance_planner; /**< Return path planner that routes around fences (visibility graph + Dijkstra) */
	float _last_geofence_avoidance_margin{NAN}; /**< margin used for the last polygon rebuild; rebuild when it changes */
#endif // CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE

	bool _navigator_status_updated{false};
	hrt_abstime _last_navigator_status_publication{0};

	hrt_abstime _wait_for_vehicle_status_timestamp{0}; /**< If non-zero, wait for vehicle_status update before processing next cmd */

	bool		_pos_sp_triplet_updated{false};			/**< flags if position SP triplet needs to be published */
	bool 		_pos_sp_triplet_published_invalid_once{false};	/**< flags if position SP triplet has been published once to UORB */
	bool		_mission_result_updated{false};			/**< flags if mission result has seen an update */

	MissionRouteCache _mission_route_cache{&_mavlink_log_pub};
	Mission		_mission;			/**< class that handles the missions */
	Loiter		_loiter;			/**< class that handles loiter */
	Takeoff		_takeoff;			/**< class for handling takeoff commands */
#if CONFIG_MODE_NAVIGATOR_VTOL_TAKEOFF
	VtolTakeoff	_vtol_takeoff;			/**< class for handling VEHICLE_CMD_NAV_VTOL_TAKEOFF command */
#endif //CONFIG_MODE_NAVIGATOR_VTOL_TAKEOFF
	Land		_land;			/**< class for handling land commands */
	PrecLand	_precland;			/**< class for handling precision land commands */
#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	PrecTakeoff	_prec_takeoff;			/**< keeps vertical takeoffs over the landing target */
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	RTL 		_rtl;				/**< class that handles Return */
	MissionReturn	_mission_return;
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	ReturnLanding _return_landing {};
#endif
	Course		_course;			/**< class that handles course */
#if CONFIG_NAVIGATOR_ADSB
	DetectAndAvoid _detect_and_avoid;
#endif // CONFIG_NAVIGATOR_ADSB

	NavigatorMode *_navigation_mode{nullptr};	/**< abstract pointer to current navigation mode class */
	NavigatorMode *_navigation_mode_array[NAVIGATOR_MODE_ARRAY_SIZE] {};	/**< array of navigation modes */

	param_t _handle_back_trans_dec_mss{PARAM_INVALID};
	param_t _handle_fw_r_lim{PARAM_INVALID};
	param_t _handle_mpc_jerk_auto{PARAM_INVALID};
	param_t _handle_mpc_acc_hor{PARAM_INVALID};

	float _param_back_trans_dec_mss{0.f};
	float _param_fw_r_lim{50.f};
	float _param_mpc_jerk_auto{4.f}; 	/**< initialized with the default jerk auto value to prevent division by 0 if the parameter is accidentally set to 0 */
	float _param_mpc_acc_hor{3.f};		/**< initialized with the default horizontal acc value to prevent division by 0 if the parameter is accidentally set to 0 */

	float _cruising_speed_current_mode{-1.0f};
	float _mission_throttle{NAN};

	bool _is_capturing_images{false}; // keep track if we need to stop capturing images
	uint8_t _capturing_camera_component_id{0}; // camera that is capturing images

	uORB::SubscriptionMultiArray<telemetry_status_s> _telemetry_status_subs{ORB_ID::telemetry_status};
	PositionYawSetpoint _last_pos_with_gcs_heartbeat{(double)NAN, (double)NAN, NAN, NAN};


	// timer to trigger a delayed set gimbal neutral command
	hrt_abstime _gimbal_neutral_activation_time{UINT64_MAX};

	// update subscriptions
	void params_update();

	/**
	 * Publish a new position setpoint triplet for position controllers
	 */
	void publish_position_setpoint_triplet();

	/**
	 * Publish the mission result so commander and mavlink know what is going on
	 */
	void publish_mission_result();

	void publish_navigator_status();

	void publish_vehicle_command_ack(const vehicle_command_s &cmd, uint8_t result);

	void publish_distance_sensor_mode_request();

	bool geofence_emer_allows_position(const vehicle_global_position_s &pos);
	bool geofence_cont_allows_position(const vehicle_global_position_s &pos);

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::NAV_LOITER_RAD>)   _param_nav_loiter_rad,	/**< loiter radius for fixedwing */
		(ParamFloat<px4::params::NAV_ACC_RAD>)      _param_nav_acc_rad,		/**< acceptance for takeoff */
		(ParamFloat<px4::params::NAV_FW_ALT_RAD>)   _param_nav_fw_alt_rad,	/**< acceptance rad for fixedwing alt */
		(ParamFloat<px4::params::NAV_FW_ALTL_RAD>)
		_param_nav_fw_altl_rad,	/**< acceptance rad for fixedwing alt before landing*/
		(ParamFloat<px4::params::NAV_MC_ALT_RAD>)   _param_nav_mc_alt_rad,	/**< acceptance rad for multicopter alt */
		(ParamInt<px4::params::NAV_FORCE_VT>)       _param_nav_force_vt,	/**< acceptance radius for multicopter alt */
		(ParamFloat<px4::params::NAV_MIN_LTR_ALT>)   _param_nav_min_ltr_alt,	/**< minimum altitude in Loiter mode*/
		(ParamFloat<px4::params::NAV_MIN_GND_DIST>)
		_param_nav_min_gnd_dist,	/**< minimum distance to ground (Mission and Return)*/

		// non-navigator parameters: Mission (MIS_*)
		(ParamFloat<px4::params::MIS_TAKEOFF_ALT>)    _param_mis_takeoff_alt,
		(ParamFloat<px4::params::MIS_YAW_TMT>)        _param_mis_yaw_tmt,
		(ParamFloat<px4::params::MIS_YAW_ERR>)        _param_mis_yaw_err,
		(ParamInt<px4::params::MIS_LND_ABRT_ALT>)     _param_mis_lnd_abrt_alt,
		(ParamInt<px4::params::MIS_RTN_GOAL>)         _param_mis_rtn_goal,
		(ParamFloat<px4::params::MIS_COMMAND_TOUT>) _param_mis_command_tout
	)
};
