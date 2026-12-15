/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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

#ifndef MODULE_NAME
#define MODULE_NAME "ModeUtil"
#endif

#include "setpoint_types.hpp"
#include <uORB/topics/vehicle_status.h>
#include <px4_platform_common/log.h>

namespace mode_util
{
void getControlMode(SetpointType setpoint_type, vehicle_control_mode_s &control_mode)
{
	switch (setpoint_type) {
	case SetpointType::Invalid:
		PX4_ERR("Invalid setpoint type");
		break;

	case SetpointType::DirectActuators:
		// Nothing enabled
		break;

	case SetpointType::Goto:
		control_mode.flag_control_allocation_enabled = true;
		control_mode.flag_control_rates_enabled = true;
		control_mode.flag_control_attitude_enabled = true;
		control_mode.flag_control_altitude_enabled = true;
		control_mode.flag_control_velocity_enabled = true;
		control_mode.flag_control_position_enabled = true;
		control_mode.flag_control_climb_rate_enabled = true;
		break;

	case SetpointType::FixedwingLateralLongitudinal:
		control_mode.flag_control_allocation_enabled = true;
		control_mode.flag_control_rates_enabled = true;
		control_mode.flag_control_attitude_enabled = true;
		control_mode.flag_control_altitude_enabled = true;
		control_mode.flag_control_velocity_enabled = true;
		control_mode.flag_control_position_enabled = true;
		control_mode.flag_control_climb_rate_enabled = true;
		break;

	case SetpointType::Trajectory:
		control_mode.flag_control_allocation_enabled = true;
		control_mode.flag_control_rates_enabled = true;
		control_mode.flag_control_attitude_enabled = true;
		control_mode.flag_control_altitude_enabled = true;
		control_mode.flag_control_velocity_enabled = true;
		control_mode.flag_control_position_enabled = true;
		control_mode.flag_control_climb_rate_enabled = true;
		break;

	case SetpointType::Rates:
		control_mode.flag_control_allocation_enabled = true;
		control_mode.flag_control_rates_enabled = true;
		break;

	case SetpointType::Attitude:
		control_mode.flag_control_allocation_enabled = true;
		control_mode.flag_control_rates_enabled = true;
		control_mode.flag_control_attitude_enabled = true;
		break;

	case SetpointType::SurfaceVehiclePosition:
		control_mode.flag_control_allocation_enabled = true;
		control_mode.flag_control_rates_enabled = true;
		control_mode.flag_control_attitude_enabled = true;
		control_mode.flag_control_velocity_enabled = true;
		control_mode.flag_control_position_enabled = true;
		break;

	case SetpointType::SurfaceVehicleSpeedAttitude:
		control_mode.flag_control_allocation_enabled = true;
		control_mode.flag_control_rates_enabled = true;
		control_mode.flag_control_attitude_enabled = true;
		control_mode.flag_control_velocity_enabled = true;
		break;

	case SetpointType::SurfaceVehicleSpeedRate:
		control_mode.flag_control_allocation_enabled = true;
		control_mode.flag_control_rates_enabled = true;
		control_mode.flag_control_velocity_enabled = true;
		break;

	case SetpointType::SurfaceVehicleSpeedSteering:
		control_mode.flag_control_allocation_enabled = true;
		control_mode.flag_control_velocity_enabled = true;
		break;

	case SetpointType::SurfaceVehicleThrustAttitude:
		control_mode.flag_control_allocation_enabled = true;
		control_mode.flag_control_rates_enabled = true;
		control_mode.flag_control_attitude_enabled = true;
		break;

	case SetpointType::SurfaceVehicleThrustRate:
		control_mode.flag_control_allocation_enabled = true;
		control_mode.flag_control_rates_enabled = true;
		break;

	case SetpointType::SurfaceVehicleThrustSteering:
		control_mode.flag_control_allocation_enabled = true;
		break;

	case SetpointType::Trajectory_6dof:
		control_mode.flag_control_allocation_enabled = true;
		control_mode.flag_control_rates_enabled = true;
		control_mode.flag_control_attitude_enabled = true;
		control_mode.flag_control_altitude_enabled = true;
		control_mode.flag_control_velocity_enabled = true;
		control_mode.flag_control_position_enabled = true;
		control_mode.flag_control_climb_rate_enabled = true;
		break;

	case SetpointType::ThrustAndTorque:
		control_mode.flag_control_allocation_enabled = true;
		break;

	case SetpointType::PositionTriplet:
		control_mode.flag_control_allocation_enabled = true;
		control_mode.flag_control_rates_enabled = true;
		control_mode.flag_control_attitude_enabled = true;
		control_mode.flag_control_altitude_enabled = true;
		control_mode.flag_control_velocity_enabled = true;
		control_mode.flag_control_position_enabled = true;
		control_mode.flag_control_climb_rate_enabled = true;
		control_mode.flag_control_auto_enabled = true;
		break;
	}
}

SetpointTypeResult isSetpointTypeValid(SetpointType setpoint_type, uint8_t vehicle_type, bool is_vtol)
{
	switch (setpoint_type) {
	case SetpointType::Invalid:
		return SetpointTypeResult::Unknown;

	case SetpointType::DirectActuators:
		return SetpointTypeResult::Success;

	case SetpointType::Goto:
		if (vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) {
			return SetpointTypeResult::Success;
		}

		return SetpointTypeResult::Unsupported;

	case SetpointType::FixedwingLateralLongitudinal:
		if (vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING || is_vtol) {
			return SetpointTypeResult::Success;
		}

		return SetpointTypeResult::Unsupported;

	case SetpointType::Trajectory:
	case SetpointType::Rates:
	case SetpointType::Attitude:
	case SetpointType::ThrustAndTorque:
	case SetpointType::PositionTriplet:

		// In external modes the rover modules only run the controllers fed by the surface vehicle setpoints
		if (vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROVER) {
			return SetpointTypeResult::Unsupported;
		}

		return SetpointTypeResult::Success;

	case SetpointType::SurfaceVehiclePosition:
	case SetpointType::SurfaceVehicleSpeedAttitude:
	case SetpointType::SurfaceVehicleSpeedRate:
	case SetpointType::SurfaceVehicleSpeedSteering:
	case SetpointType::SurfaceVehicleThrustAttitude:
	case SetpointType::SurfaceVehicleThrustRate:
	case SetpointType::SurfaceVehicleThrustSteering:
		if (vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROVER) {
			return SetpointTypeResult::Success;
		}

		return SetpointTypeResult::Unsupported;

	case SetpointType::Trajectory_6dof:

		// Used by spacecraft but that does not seem to set the vehicle_type
		if (vehicle_type == vehicle_status_s::VEHICLE_TYPE_UNSPECIFIED) {
			return SetpointTypeResult::Success;
		}

		return SetpointTypeResult::Unsupported;
	}

	return SetpointTypeResult::Unknown;
}

void getSetpointTopics(SetpointType setpoint_type, SetpointTopics &topics)
{
	for (ORB_ID &topic : topics) {
		topic = ORB_ID::INVALID;
	}

	switch (setpoint_type) {
	case SetpointType::Invalid:
		break;

	case SetpointType::DirectActuators:
		topics[0] = ORB_ID::actuator_motors;
		topics[1] = ORB_ID::actuator_servos;
		break;

	case SetpointType::Goto:
		topics[0] = ORB_ID::goto_setpoint;
		break;

	case SetpointType::FixedwingLateralLongitudinal:
		topics[0] = ORB_ID::fixed_wing_lateral_setpoint;
		topics[1] = ORB_ID::fixed_wing_longitudinal_setpoint;
		break;

	case SetpointType::Trajectory:
		topics[0] = ORB_ID::trajectory_setpoint;
		break;

	case SetpointType::Rates:
		topics[0] = ORB_ID::vehicle_rates_setpoint;
		break;

	case SetpointType::Attitude:
		topics[0] = ORB_ID::vehicle_attitude_setpoint;
		break;

	case SetpointType::SurfaceVehiclePosition:
		topics[0] = ORB_ID::surface_vehicle_position_setpoint;
		break;

	case SetpointType::SurfaceVehicleSpeedAttitude:
		topics[0] = ORB_ID::surface_vehicle_speed_setpoint;
		topics[1] = ORB_ID::surface_vehicle_attitude_setpoint;
		break;

	case SetpointType::SurfaceVehicleSpeedRate:
		topics[0] = ORB_ID::surface_vehicle_speed_setpoint;
		topics[1] = ORB_ID::surface_vehicle_rate_setpoint;
		break;

	case SetpointType::SurfaceVehicleSpeedSteering:
		topics[0] = ORB_ID::surface_vehicle_speed_setpoint;
		topics[1] = ORB_ID::surface_vehicle_steering_setpoint;
		break;

	case SetpointType::SurfaceVehicleThrustAttitude:
		topics[0] = ORB_ID::surface_vehicle_thrust_setpoint;
		topics[1] = ORB_ID::surface_vehicle_attitude_setpoint;
		break;

	case SetpointType::SurfaceVehicleThrustRate:
		topics[0] = ORB_ID::surface_vehicle_thrust_setpoint;
		topics[1] = ORB_ID::surface_vehicle_rate_setpoint;
		break;

	case SetpointType::SurfaceVehicleThrustSteering:
		topics[0] = ORB_ID::surface_vehicle_thrust_setpoint;
		topics[1] = ORB_ID::surface_vehicle_steering_setpoint;
		break;

	case SetpointType::Trajectory_6dof:
		topics[0] = ORB_ID::trajectory_setpoint6dof;
		break;

	case SetpointType::ThrustAndTorque:
		topics[0] = ORB_ID::vehicle_thrust_setpoint;
		topics[1] = ORB_ID::vehicle_torque_setpoint;
		break;

	case SetpointType::PositionTriplet:
		topics[0] = ORB_ID::position_setpoint_triplet;
		break;
	}
}
} // namespace mode_util
