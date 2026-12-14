/****************************************************************************
 *
 *   Copyright (c) 2018-2026 PX4 Development Team. All rights reserved.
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
 * @file FlightTaskAuto.hpp
 *
 * Map from global triplet to local quadruple.
 */

#pragma once

#include "FlightTask.hpp"
#include <uORB/topics/position_setpoint_triplet.h>
#include <uORB/topics/position_setpoint.h>
#include <uORB/topics/home_position.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/landing_target_pose.h>
#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
#include <uORB/topics/takeoff_status.h>
#include <uORB/topics/prec_takeoff_status.h>
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
#include <lib/geo/geo.h>
#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <lib/motion_planning/HeadingSmoothing.hpp>
#include <lib/motion_planning/PositionSmoothing.hpp>
#include <lib/sticks/Sticks.hpp>
#include <lib/stick_yaw/StickYaw.hpp>
#include <lib/weather_vane/WeatherVane.hpp>
#include "StickAccelerationXY.hpp"

/**
 * This enum has to agree with position_setpoint_s type definition
 * The only reason for not using the struct position_setpoint is because
 * of the size
 */
enum class WaypointType : int {
	position = position_setpoint_s::SETPOINT_TYPE_POSITION,
	velocity = position_setpoint_s::SETPOINT_TYPE_VELOCITY,
	loiter = position_setpoint_s::SETPOINT_TYPE_LOITER,
	takeoff = position_setpoint_s::SETPOINT_TYPE_TAKEOFF,
	land = position_setpoint_s::SETPOINT_TYPE_LAND,
	idle = position_setpoint_s::SETPOINT_TYPE_IDLE
};

enum class yaw_mode : int32_t {
	towards_waypoint = 0,
	towards_home = 1,
	away_from_home = 2,
	along_trajectory = 3,
	towards_waypoint_yaw_first = 4,
	yaw_fixed = 5,
};

class FlightTaskAuto : public FlightTask
{
public:
	FlightTaskAuto() = default;
	virtual ~FlightTaskAuto() = default;
	bool activate(const trajectory_setpoint_s &last_setpoint) override;
	void reActivate() override;
	bool updateInitialize() override;
	bool update() override;

	void overrideCruiseSpeed(const float cruise_speed_m_s) override;

protected:
	bool _compute_heading_from_2D_vector(float &heading, matrix::Vector2f v); /**< Computes and sets heading a 2D vector */

	/** Reset position or velocity setpoints in case of EKF reset event */
	void _ekfResetHandlerPositionXY(const matrix::Vector2f &delta_xy) override;
	void _ekfResetHandlerVelocityXY(const matrix::Vector2f &delta_vxy) override;
	void _ekfResetHandlerPositionZ(float delta_z) override;
	void _ekfResetHandlerHagl(float delta_hagl) override;
	void _ekfResetHandlerVelocityZ(float delta_vz) override;
	void _ekfResetHandlerHeading(float delta_psi) override;

	void _checkEmergencyBraking();
	bool _generateHeadingAlongTraj(); /**< Generates heading along trajectory. */
	bool isTargetModified() const;
	void _updateTrajConstraints();

	void rcHelpModifyYaw(float &yaw_sp);

	/** determines when to trigger a takeoff (ignored in flight) */
	bool _checkTakeoff() override { return _want_takeoff; };

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	/** Hold the liftoff position during a precision takeoff, the only takeoff not run by FlightTaskTakeoff */
	void _preparePrecisionTakeoffSetpoints();

	/** true once airborne for MIS_TKO_PREC_DLY and navigator has adjusted the takeoff setpoint using a valid target */
	bool _followPrecisionTakeoffTarget() const;
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	void _prepareLandSetpoints();

	void updateParams() override; /**< See ModuleParam class */

	bool _prev_was_valid{false};
	bool _next_was_valid{false};
	float _mc_cruise_speed{NAN}; /**< Requested cruise speed. If not valid, default cruise speed is used. */
	WaypointType _type{WaypointType::idle}; /**< Type of current target triplet. */

	uORB::SubscriptionData<position_setpoint_triplet_s> _position_setpoint_triplet_sub{ORB_ID(position_setpoint_triplet)};
	uORB::SubscriptionData<home_position_s> _sub_home_position{ORB_ID(home_position)};
	uORB::SubscriptionData<vehicle_status_s> _sub_vehicle_status{ORB_ID(vehicle_status)};
	uORB::SubscriptionData<landing_target_pose_s> _landing_target_pose_sub{ORB_ID(landing_target_pose)};
#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	uORB::SubscriptionData<takeoff_status_s> _takeoff_status_sub {ORB_ID(takeoff_status)};
	uORB::SubscriptionData<prec_takeoff_status_s> _prec_takeoff_status_sub {ORB_ID(prec_takeoff_status)};
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	float _target_acceptance_radius{0.0f}; /**< Acceptances radius of the target */

	float _yaw_setpoint_previous{NAN}; /**< Used because _yaw_setpoint is overwritten in multiple places */
	float _triplet_yaw{NAN}; /**< Last yaw from position_setpoint_triplet, to detect navigator changes */
	bool _manual_yaw_active{false};
	uint8_t _nav_state_prev{0};
	HeadingSmoothing _heading_smoothing;
	bool _yaw_sp_aligned{false};

	PositionSmoothing _position_smoothing;
	Vector3f _unsmoothed_velocity_setpoint;
	Sticks _sticks{this};
	StickAccelerationXY _stick_acceleration_xy{this};
	StickYaw _stick_yaw{this};
	matrix::Vector3f _land_position;
	WaypointType _type_previous{WaypointType::idle}; /**< Previous type of current target triplet. */
	bool _is_emergency_braking_active{false};
	float _emergency_braking_best_speed{0.f}; /**< lowest speed reached since braking was activated */
	hrt_abstime _emergency_braking_progress_timestamp{}; /**< last time the braking was still slowing down */
	bool _want_takeoff{false};

	DEFINE_PARAMETERS_CUSTOM_PARENT(FlightTask,
					(ParamFloat<px4::params::MPC_XY_CRUISE>) _param_mpc_xy_cruise,
					(ParamFloat<px4::params::NAV_MC_ALT_RAD>)
					_param_nav_mc_alt_rad, //vertical acceptance radius at which waypoints are updated
					(ParamInt<px4::params::MPC_YAW_MODE>) _param_mpc_yaw_mode, // defines how heading is executed,
					(ParamFloat<px4::params::MPC_YAWRAUTO_ACC>) _param_mpc_yawrauto_acc,
					(ParamFloat<px4::params::MPC_YAWRAUTO_MAX>) _param_mpc_yawrauto_max,
					(ParamFloat<px4::params::MIS_YAW_ERR>) _param_mis_yaw_err, // yaw-error threshold
					(ParamFloat<px4::params::MPC_ACC_HOR>) _param_mpc_acc_hor, // acceleration in flight
					(ParamFloat<px4::params::MPC_ACC_UP_MAX>) _param_mpc_acc_up_max,
					(ParamFloat<px4::params::MPC_ACC_DOWN_MAX>) _param_mpc_acc_down_max,
					(ParamFloat<px4::params::MPC_JERK_AUTO>) _param_mpc_jerk_auto,
					(ParamFloat<px4::params::MPC_XY_TRAJ_P>) _param_mpc_xy_traj_p,
					(ParamFloat<px4::params::MPC_XY_ERR_MAX>) _param_mpc_xy_err_max,
					(ParamFloat<px4::params::MPC_Z_ERR_MAX>) _param_mpc_z_err_max,
					(ParamFloat<px4::params::MPC_LAND_SPEED>) _param_mpc_land_speed,
					(ParamFloat<px4::params::MPC_LAND_CRWL>) _param_mpc_land_crwl,
					(ParamInt<px4::params::MPC_AUTO_NUDGING>) _param_mpc_auto_nudging,
					(ParamFloat<px4::params::MPC_LAND_RADIUS>) _param_mpc_land_radius,
					(ParamFloat<px4::params::MPC_LAND_ALT1>) _param_mpc_land_alt1,
					(ParamFloat<px4::params::MPC_LAND_ALT2>) _param_mpc_land_alt2,
					(ParamFloat<px4::params::MPC_LAND_ALT3>) _param_mpc_land_alt3,
					(ParamInt<px4::params::MPC_LAND_GND_SRC>) _param_mpc_land_gnd_src,
					(ParamFloat<px4::params::MPC_Z_V_AUTO_UP>) _param_mpc_z_v_auto_up,
					(ParamFloat<px4::params::MPC_Z_V_AUTO_DN>) _param_mpc_z_v_auto_dn,
#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
					(ParamFloat<px4::params::MIS_TKO_PREC_DLY>) _param_mis_tko_prec_dly,
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
					(ParamFloat<px4::params::MPC_TKO_SPEED>) _param_mpc_tko_speed,
					(ParamFloat<px4::params::MPC_TKO_RAMP_T>) _param_mpc_tko_ramp_t
				       );

private:
	matrix::Vector2f _lock_position_xy; /**< if no valid triplet is received, lock positition to current position */
#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	matrix::Vector3f _takeoff_liftoff_position; /**< tracks the position state during the takeoff ramp and is frozen at FLIGHT */
	hrt_abstime _time_stamp_airborne{0}; /**< when the takeoff state reached FLIGHT, 0 while on the ground */
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	bool _yaw_lock {false}; /**< if within acceptance radius, lock yaw to current yaw */

	matrix::Vector3f _triplet_previous; ///< previous waypoint in triplet from navigator
	matrix::Vector3f _triplet_current; ///< current waypoint in triplet from navigator
	matrix::Vector3f _triplet_next; ///< next waypoint in triplet from navigator

	hrt_abstime _time_last_cruise_speed_override{0}; ///< timestamp the cruise speed was last time overridden using DO_CHANGE_SPEED

	MapProjection _reference_position{}; /**< Class used to project lat/lon setpoint into local frame. */
	float _reference_altitude{NAN}; /**< Altitude relative to ground. */
	double _reference_lat{static_cast<double>(NAN)}; /**< latitude the projection reference was initialized with */
	double _reference_lon{static_cast<double>(NAN)}; /**< longitude the projection reference was initialized with */

	WeatherVane _weathervane{this}; /**< weathervane library, used to implement a yaw control law that turns the vehicle nose into the wind */

	matrix::Vector3f _initial_land_position;

	/** MPC_LAND_GND_SRC bit index of each height above ground source, lowest index has the highest priority */
	enum class LandGroundSource : uint8_t {
		kDistanceSensor = 0,
		kLandingTarget,
		kLandingWaypoint,
		kHome,
		kEkfOrigin,
		kNone /**< no enabled source is valid */
	};

	/** Sets _dist_to_ground from the highest priority valid source enabled in MPC_LAND_GND_SRC and returns that source */
	LandGroundSource _evaluateHeightAboveGround();

	LandGroundSource _land_best_ground_source{LandGroundSource::kNone}; /**< highest priority source used during the current landing */
	float _land_fallback_speed_limit{INFINITY}; /**< descent speed limit while a lower priority source than _land_best_ground_source is used */
	float _land_ground_z{NAN}; /**< local z of the ground last given by _land_best_ground_source */
	hrt_abstime _land_ground_z_timestamp{0}; /**< when _land_ground_z was last updated */

	void _smoothYaw(); /**< Smoothen the yaw setpoint. */
	bool _evaluatePositionSetpointTriplet();
	bool _isFinite(const position_setpoint_s &sp); /**< Checks if all waypoint triplets are finite. */
	bool _evaluateGlobalReference(); /**< Check is global reference is available. */
	bool _hasPassedCurrentWaypoint() const; /**< True if the vehicle is past the current waypoint */
	void _set_heading_from_mode(); /**< @see  MPC_YAW_MODE */
};
