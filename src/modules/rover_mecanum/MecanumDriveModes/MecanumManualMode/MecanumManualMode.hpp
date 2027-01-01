/****************************************************************************
 *
 *   Copyright (c) 2025 PX4 Development Team. All rights reserved.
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

// PX4 includes
#include <px4_platform_common/module_params.h>

// Libraries
#include <lib/rover_control/RoverSticks.hpp>
#include <lib/rover_control/RoverStickYaw.hpp>
#include <math.h>
#include <matrix/matrix/math.hpp>

// uORB includes
#include <uORB/Subscription.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/surface_vehicle_thrust_setpoint.h>
#include <uORB/topics/surface_vehicle_steering_setpoint.h>
#include <uORB/topics/surface_vehicle_rate_setpoint.h>
#include <uORB/topics/surface_vehicle_attitude_setpoint.h>
#include <uORB/topics/surface_vehicle_speed_setpoint.h>
#include <uORB/topics/surface_vehicle_position_setpoint.h>

using namespace matrix;

/**
 * @brief Class for Mecanum manual mode.
 */
class MecanumManualMode : public ModuleParams
{
public:
	/**
	 * @brief Constructor for MecanumManualMode.
	 * @param parent The parent ModuleParams object.
	 */
	MecanumManualMode(ModuleParams *parent);
	~MecanumManualMode() = default;

	/**
	 * @brief Publish surfaceVehicleThrustSetpoint and surfaceVehicleSteeringSetpoint from manualControlSetpoint.
	 */
	void manual();

	/**
	 * @brief Publish surfaceVehicleThrustSetpoint and surfaceVehicleSteeringSetpoint from manualControlSetpoint for
	 * tank-style control with reduced throttle: the left stick drives the left motors, the right stick the right motors
	 * and the right stick left/right drives the rover sideways.
	 */
	void manualParking();

	/**
	 * @brief Generate and publish surfaceVehicleThrustSetpoint/SurfaceVehicleRateSetpoint from manualControlSetpoint.
	 */
	void acro();

	/**
	 * @brief Generate and publish roverSetpoints from manualControlSetpoint.
	 * @param dt time since the last call [s]
	 */
	void stab(float dt);

	/**
	 * @brief Generate and publish roverSetpoints from manualControlSetpoint.
	 * @param dt time since the last call [s]
	 */
	void position(float dt);

	/**
	 * @brief Reset manual mode variables.
	 */
	void reset();

protected:
	/**
	 * @brief Update the parameters of the module.
	 */
	void updateParams() override;

private:
	/**
	 * @brief Update the position and the yaw estimate state from vehicle_local_position, and move the held heading
	 * along with heading resets.
	 */
	void updateLocalPosition();

	// uORB subscriptions
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};

	// uORB publications
	uORB::Publication<surface_vehicle_thrust_setpoint_s> _surface_vehicle_thrust_setpoint_pub{ORB_ID(surface_vehicle_thrust_setpoint)};
	uORB::Publication<surface_vehicle_steering_setpoint_s> _surface_vehicle_steering_setpoint_pub{ORB_ID(surface_vehicle_steering_setpoint)};
	uORB::Publication<surface_vehicle_rate_setpoint_s>     _surface_vehicle_rate_setpoint_pub{ORB_ID(surface_vehicle_rate_setpoint)};
	uORB::Publication<surface_vehicle_attitude_setpoint_s> _surface_vehicle_attitude_setpoint_pub{ORB_ID(surface_vehicle_attitude_setpoint)};
	uORB::Publication<surface_vehicle_speed_setpoint_s> _surface_vehicle_speed_setpoint_pub{ORB_ID(surface_vehicle_speed_setpoint)};
	uORB::Publication<surface_vehicle_position_setpoint_s> _surface_vehicle_position_setpoint_pub{ORB_ID(surface_vehicle_position_setpoint)};

	RoverSticks _sticks{this};
	RoverStickYaw _stick_yaw{this};

	// Variables
	Vector2f _pos_ctl_bearing_direction{NAN, NAN}; // Unit vector of the bearing from the start position to the target, i.e. the direction of the desired track
	Vector2f _pos_ctl_start_position_ned{NAN, NAN};
	Vector2f _curr_pos_ned{NAN, NAN};
	Quatf _vehicle_attitude_quaternion;
	float _pos_ctl_yaw_setpoint{NAN};
	float _stab_yaw_setpoint{NAN};
	float _vehicle_yaw{NAN};
	float _unaided_heading_offset{NAN}; // Heading minus unaided heading of the yaw estimate, NAN until it is published [rad]
	uint8_t _heading_reset_counter{0};
	float _max_yaw_rate{NAN};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::RO_YAW_RATE_LIM>)  _param_ro_yaw_rate_lim,
		(ParamFloat<px4::params::RO_YAW_EXPO>)      _param_ro_yaw_expo,
		(ParamFloat<px4::params::RO_YAW_SUPEXPO>)   _param_ro_yaw_supexpo,
		(ParamFloat<px4::params::RM_YAW_STK_GAIN>)  _param_rm_yaw_stk_gain,
		(ParamFloat<px4::params::RO_PARK_THR_MAX>)  _param_ro_park_thr_max,
		(ParamFloat<px4::params::RO_SPEED_LIM>)     _param_ro_speed_lim,
		(ParamFloat<px4::params::RM_COURSE_CTL_TH>) _param_rm_course_ctl_th,
		(ParamFloat<px4::params::PP_LOOKAHD_MAX>)   _param_pp_lookahd_max
	)
};
