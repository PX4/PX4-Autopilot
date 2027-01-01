/****************************************************************************
*
*   Copyright (c) 2016-2022 PX4 Development Team. All rights reserved.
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

#include "common.h"
#include "gimbal_params.h"
#include <drivers/drv_hrt.h>
#include <lib/geo/geo.h>
#include <mathlib/math/filter/AlphaFilter.hpp>
#include <matrix/Vector3.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/mount_orientation.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_land_detected.h>

namespace gimbal
{

class OutputBase
{
public:
	OutputBase() = delete;
	explicit OutputBase(const Parameters &parameters);
	virtual ~OutputBase() = default;

	virtual void update(const ControlData &control_data, bool new_setpoints, uint8_t &gimbal_device_id) = 0;

	virtual void print_status() const = 0;

	/**
	 * Whether this output publishes the estimated mount orientation itself.
	 * MAVLink gimbals report their own orientation, so only non-MAVLink
	 * outputs (e.g. AUX) need the driver to publish it.
	 */
	virtual bool publishes_mount_orientation() const { return false; }

	void publish();

	void set_stabilize(bool roll_stabilize, bool pitch_stabilize, bool yaw_stabilize);

	/**
	 * Time out if setpoint that should be streamed stops
	 * @param control_data setpoint to check timestamp of and amend upon timeout
	 * @param now Current system timestamp
	 * @return true iff setpoint was amended because of timeout
	 */
	bool check_and_handle_setpoint_timeout(ControlData &control_data, const hrt_abstime &now);

protected:
	float _calculate_pitch(double lon, double lat, float altitude,
			       const vehicle_global_position_s &global_position);

	MapProjection _projection_reference{}; ///< class to convert (lon, lat) to local [m]

	const Parameters &_parameters;

	/** set angle setpoints, speeds & stabilize flags */
	void _set_angle_setpoints(const ControlData &control_data);

	void _handle_position_update(const ControlData &control_data, bool force_update = false);

	float _q_setpoint[4] = { NAN, NAN, NAN, NAN }; ///< can be NAN if not specifically set
	float _angle_velocity[3] = { NAN, NAN, NAN }; //< [rad/s], can be NAN if not specifically set

	bool _stabilize[3] = { false, false, false };

	// Pitch and role are by default aligned with the horizon.
	// Yaw follows the vehicle (not lock/absolute mode).
	bool _absolute_angle[3] = {true, true, false };

	// Axes without an actuator are held at zero, whatever the setpoint.
	bool _axis_actuated[3] = {true, true, true};

	AlphaFilter<matrix::Vector3f> _angle_outputs_filtered;
	float _angle_outputs_unfiltered[3] = { 0.f, 0.f, 0.f }; ///< _angle_outputs before the filter [rad]

	/** calculate the _angle_outputs (with speed) and stabilize if needed */
	void _calculate_angle_output(const hrt_abstime &t);

	/**
	 * The angular velocity setpoint modifies the angle setpoint.
	 * To correctly track and lock onto the desired orientation, the resulting change in angle
	 * must be incorporated into the world-frame attitude setpoint. Depending on MNT_DO_STAB and
	 * the received MAVLink command, the last valid setpoint is updated to account for the vehicle attitude.
	 *
	 * @param compensate Boolean per axis (roll, pitch, yaw). If true, the vehicle attitude is taken into account.
	 * @param euler_vehicle Reference to Euler float
	 */
	void set_last_valid_setpoint(const bool compensate[3], const matrix::Eulerf &euler_vehicle);

	float _angle_outputs[3] = { 0.f, 0.f, 0.f }; ///< calculated output angles (roll, pitch, yaw) [rad]

	// Quaternion float last valid setpoint.
	// Depending on MNT_DO_STAB and mavlink command the setpoint can be relative to vehicle or in the world frame
	matrix::Eulerf _last_valid_setpoint;
	hrt_abstime _last_update;

private:
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_global_position_sub{ORB_ID(vehicle_global_position)};
	uORB::Subscription _vehicle_land_detected_sub{ORB_ID(vehicle_land_detected)};

	uORB::Publication<mount_orientation_s> _mount_orientation_pub{ORB_ID(mount_orientation)};

	bool _landed{true};
};


} /* namespace gimbal */
