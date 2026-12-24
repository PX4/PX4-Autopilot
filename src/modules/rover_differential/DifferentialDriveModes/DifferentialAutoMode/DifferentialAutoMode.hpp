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
#include <lib/rover_control/RoverControl.hpp>
#include <math.h>

// uORB includes
#include <uORB/Subscription.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/position_setpoint_triplet.h>
#include <uORB/topics/surface_vehicle_position_setpoint.h>
#include <uORB/topics/surface_vehicle_course_setpoint.h>
#include <uORB/topics/surface_vehicle_thrust_setpoint.h>
#include <uORB/topics/surface_vehicle_steering_setpoint.h>

/**
 * @brief Class for differential auto mode.
 */
class DifferentialAutoMode : public ModuleParams
{
public:
	/**
	 * @brief Constructor for auto mode.
	 * @param parent The parent ModuleParams object.
	 */
	DifferentialAutoMode(ModuleParams *parent);
	~DifferentialAutoMode() = default;

	/**
	 * @brief Generate and publish surfaceVehiclePositionSetpoint from positionSetpointTriplet.
	 */
	void autoControl();

	/**
	 * @brief Generate and publish surfaceVehicleCourseSetpoint from the course of the positionSetpointTriplet (Guided Course mode).
	 * Like the fixed wing course hold, only the course over ground is controlled, there is no desired track to return to after a sideways offset.
	 */
	void guidedCourse();

	/**
	 * @brief Brake to a stop and stay there (Hold mode).
	 */
	void hold();

	/**
	 * @brief Set the Guided Course speed (MAV_CMD_DO_CHANGE_SPEED), zero stops the rover.
	 * @param speed Speed [m/s], negative values are treated as zero.
	 */
	void setCourseSpeed(const float speed) { _course_speed = math::max(speed, 0.f); }

	/**
	 * @brief Reset the Guided Course speed, so it is taken from the forward speed again on the next course setpoint.
	 */
	void reset() { _course_speed = NAN; }

protected:
	/**
	 * @brief Update the parameters of the module.
	 */
	void updateParams() override;

private:
	/**
	 * @brief Calculate the speed at which the rover should arrive at the current waypoint. During waypoint transition the speed is restricted to
	 * Maximum_speed * (1 - normalized_transition_angle * RM_MISS_VEL_GAIN).
	 * @param cruising_speed Cruising speed [m/s].
	 * @param waypoint_transition_angle Angle between the prevWP-currWP and currWP-nextWP line segments [rad]
	 * @param max_speed Maximum speed setpoint [m/s]
	 * @param trans_drv_trn Heading error threshold to switch from driving to turning [rad].
	 * @param speed_red Tuning parameter for the speed reduction during waypoint transition.
	 * @param curr_wp_type Type of the current waypoint.
	 * @return Speed setpoint [m/s].
	 */
	float arrivalSpeed(const float cruising_speed, const float waypoint_transition_angle, const float max_speed,
			   const float trans_drv_trn, const float speed_red, int curr_wp_type);

	// uORB subscriptions
	uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _position_setpoint_triplet_sub{ORB_ID(position_setpoint_triplet)};
	uORB::Subscription _course_position_setpoint_triplet_sub{ORB_ID(position_setpoint_triplet)}; ///< Separate, so an update for autoControl() is not consumed

	// uORB publications
	uORB::Publication<surface_vehicle_position_setpoint_s>    _surface_vehicle_position_setpoint_pub{ORB_ID(surface_vehicle_position_setpoint)};
	uORB::Publication<surface_vehicle_course_setpoint_s>    _surface_vehicle_course_setpoint_pub{ORB_ID(surface_vehicle_course_setpoint)};
	uORB::Publication<surface_vehicle_thrust_setpoint_s>    _surface_vehicle_thrust_setpoint_pub{ORB_ID(surface_vehicle_thrust_setpoint)};
	uORB::Publication<surface_vehicle_steering_setpoint_s>  _surface_vehicle_steering_setpoint_pub{ORB_ID(surface_vehicle_steering_setpoint)};

	// Variables
	float _course_speed{NAN}; // Guided Course speed [m/s], NAN until latched from the forward speed on the first course setpoint

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::RO_SPEED_LIM>)     _param_ro_speed_lim,
		(ParamFloat<px4::params::RO_SPEED_RED>)     _param_ro_speed_red,
		(ParamFloat<px4::params::RD_TRANS_DRV_TRN>) _param_rd_trans_drv_trn
	)
};
