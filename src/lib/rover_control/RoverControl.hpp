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

/**
 * @file RoverControl.hpp
 *
 * Functions that are shared among the different rover modules.
 * Also includes the parameters that are shared among the rover modules.
 */

#pragma once
#include <lib/slew_rate/SlewRate.hpp>
#include <lib/slew_rate/SlewRateYaw.hpp>
#include <lib/pid/PID.hpp>
#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <drivers/drv_hrt.h>
#include <matrix/matrix/math.hpp>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/position_setpoint_triplet.h>
#include <uORB/topics/vehicle_local_position.h>
#include <lib/geo/geo.h>

using namespace matrix;
namespace RoverControl
{
/**
 * Stick inputs assigned to the rover motion.
 */
struct ManualSticks {
	float forward; ///< [-1, 1] Forwards/backwards
	float lateral; ///< [-1, 1] Right/left, only used by rovers that can drive sideways
	float yaw; ///< [-1, 1] Turn right/left
};

/**
 * Stick mappings selectable with RO_STICK_MAP, following the RC transmitter modes 1-4
 * with pitch mapped to forward, roll to lateral and yaw to yaw motion.
 */
enum class StickMapping : int32_t {
	Mode1 = 1,
	Mode2 = 2,
	Mode3 = 3,
	Mode4 = 4
};

/**
 * Assigns the stick inputs to forward, lateral and yaw motion.
 * @param manual_control_setpoint Stick inputs
 * @param stick_map Selected mapping (RO_STICK_MAP), unknown values use StickMapping::Mode3
 * @return Stick inputs per motion axis
 */
ManualSticks mapSticks(const manual_control_setpoint_s &manual_control_setpoint, int32_t stick_map);

/**
 * Assigns the stick axes of a mode 2 transmitter to forward, lateral and yaw motion.
 * @param roll Right horizontal stick [-1, 1]
 * @param pitch Right vertical stick [-1, 1]
 * @param yaw Left horizontal stick [-1, 1]
 * @param throttle Left vertical stick [-1, 1]
 * @param stick_map Selected mapping (RO_STICK_MAP), unknown values use StickMapping::Mode3
 * @return Stick inputs per motion axis
 */
ManualSticks mapStickAxes(float roll, float pitch, float yaw, float throttle, int32_t stick_map);

/**
 * Checks whether the sticks command the rover to drive, used to deny arming with sticks off center.
 * @param manual_control_setpoint Stick inputs
 * @param stick_map Selected mapping (RO_STICK_MAP), unknown values use StickMapping::Mode3
 * @param can_drive_sideways True for rovers that use the lateral stick (mecanum)
 * @param tank_style_sticks True in manual parking on differential and mecanum rovers, where the left and right
 *                    vertical sticks drive the left and right wheels instead of the stick mapping
 * @return True if a stick that drives the wheels is deflected by 0.2 or more
 */
bool sticksCommandMotion(const manual_control_setpoint_s &manual_control_setpoint, int32_t stick_map, bool can_drive_sideways,
			 bool tank_style_sticks);

/**
 * Applies acceleration/deceleration slew rate to a throttle setpoint.
 * @param motor_setpoint Throttle setpoint with applied slew rate [-1, 1] (Updated by this function)
 * @param throttle_setpoint Throttle setpoint pre slew rate [-1, 1]
 * @param current_motor_setpoint Currently applied motor input [-1, 1]
 * @param max_accel Maximum allowed acceleration [m/s^2]
 * @param max_decel Maximum allowed deceleration [m/s^2]
 * @param max_thr_spd Speed the rover drives at maximum throttle [m/s]
 * @param dt Time since last update [s]
 * @return Motor Setpoint [-1, 1]
 */
float throttleControl(SlewRate<float> &motor_setpoint, float throttle_setpoint, float current_motor_setpoint,
		      float max_accel, float max_decel, float max_thr_spd, float dt);

/**
 * Applies yaw rate slew rate to a yaw setpoint and calculates the necessary yaw rate setpoint
 * using a PID controller.
 * @param adjusted_yaw_setpoint Yaw setpoint with applied slew rate [-1, 1] (Updated by this function)
 * @param pid_yaw Yaw PID (Updated by this function)
 * @param yaw_slew_rate Yaw slew rate [rad/s]
 * @param vehicle_yaw Measured vehicle yaw [rad]
 * @param yaw_setpoint Yaw setpoint [rad]
 * @param dt Time since last update [s]
 * @return Yaw rate setpoint [rad/s]
 */
float attitudeControl(SlewRateYaw<float> &adjusted_yaw_setpoint, PID &pid_yaw, float yaw_slew_rate,
		      float vehicle_yaw, float yaw_setpoint, float dt);
/**
 * Applies acceleration/deceleration slew rate to a speed setpoint and calculates the necessary throttle setpoint
 * using a feed forward term and PID controller.
 * @param speed_with_rate_limit Speed setpoint with applied slew rate [-1, 1] (Updated by this function)
 * @param pid_speed Speed PID (Updated by this function)
 * @param speed_setpoint Speed setpoint [m/s]
 * @param vehicle_speed Measured vehicle speed [m/s]
 * @param max_accel Maximum allowed acceleration [m/s^2]
 * @param max_decel Maximum allowed deceleration [m/s^2]
 * @param max_thr_speed Speed at maximum throttle [m/s]
 * @param dt Time since last update [s]
 * @return Throttle setpoint [-1, 1]
 */
float speedControl(SlewRate<float> &speed_with_rate_limit, PID &pid_speed, float speed_setpoint,
		   float vehicle_speed, float max_accel, float max_decel, float max_thr_speed, float dt);

/**
 * Applies yaw acceleration slew rate to a yaw rate setpoint and calculates the necessary speed diff setpoint
 * using a feedforward term and/or a PID controller.
 * Note: This function is only for rovers that control the rate through a speed difference between the left/right wheels.
 * @param adjusted_yaw_rate_setpoint Yaw rate setpoint with applied slew rate [-1, 1] (Updated by this function).
 * @param pid_yaw_rate Yaw rate PID (Updated by this function).
 * @param yaw_rate_setpoint Yaw rate setpoint [rad/s].
 * @param vehicle_yaw_rate Measured vehicle yaw rate [rad/s].
 * @param max_thr_speed Speed at maximum throttle [m/s].
 * @param yaw_rate_corr Yaw rate correction factor to convert yaw rate to speed difference.
 * @param max_yaw_accel Maximum allowed yaw acceleration [rad/s^2].
 * @param max_yaw_decel Maximum allowed yaw deceleration [rad/s^2].
 * @param wheel_track Distance from the center of the right wheel to the center of the left wheel [m].
 * @param dt Time since last update [s].
 * @return Normalized speed difference setpoint [-1, 1].
 */
float rateControl(SlewRate<float> &adjusted_yaw_rate_setpoint, PID &pid_yaw_rate,
		  float yaw_rate_setpoint, float vehicle_yaw_rate, float max_thr_speed, float yaw_rate_corr, float max_yaw_accel,
		  float max_yaw_decel,
		  float wheel_track, float dt);

/**
 * Projects positionSetpointTriplet waypoints from global to ned frame.
 * @param curr_wp_ned Current waypoint in NED frame (Updated by this function)
 * @param prev_wp_ned Previous waypoint in NED frame (Updated by this function)
 * @param next_wp_ned Next waypoint in NED frame (Updated by this function)
 * @param position_setpoint_triplet Position Setpoint Triplet
 * @param curr_pos Current position of the rover in global frame
 * @param global_ned_proj_ref Global to ned projection
 */
void globalToLocalSetpointTriplet(Vector2f &curr_wp_ned, Vector2f &prev_wp_ned, Vector2f &next_wp_ned,
				  position_setpoint_triplet_s position_setpoint_triplet, Vector2f &curr_pos_ned,
				  MapProjection &global_ned_proj_ref);

/**
 * Calculate and return the angle between the prevWP-currWP and currWP-nextWP line segments [rad]
 * @param prev_wp_ned Previous waypoint in NED frame
 * @param curr_wp_ned Current waypoint in NED frame
 * @param next_wp_ned Next waypoint in NED frame
 * @return Waypoint transition angle [rad]
 */
float calcWaypointTransitionAngle(Vector2f &prev_wp_ned, Vector2f &curr_wp_ned, Vector2f &next_wp_ned);

/**
 * Estimates the drift angle, the angle from the heading to the course over ground, while driving forwards.
 * Course control subtracts it from the course to get the heading setpoint, like the fixed wing corrects its
 * course setpoint for the wind, so the vehicle moves over ground along the course despite wheel slip.
 */
class DriftAngleEstimator
{
public:
	/**
	 * Update the estimate from the angle between the ground velocity and the heading.
	 * Only updated while driving forwards fast enough for the velocity direction to be meaningful, kept otherwise.
	 * @param vehicle_local_position Local position with the velocity and heading estimate
	 */
	void update(const vehicle_local_position_s &vehicle_local_position);

	/**
	 * @return Drift angle [rad], 0 until estimated since the last reset
	 */
	float getDriftAngle() const { return _valid ? _filter.getState() : 0.f; }

	void reset() { _valid = false; }

	static constexpr float MIN_SPEED{.5f}; ///< [m/s] Forward speed below which the velocity direction is noise
	static constexpr float EVH_FACTOR{3.f}; ///< Factor of the velocity standard deviation the forward speed has to exceed
	static constexpr float MAX_DRIFT_ANGLE{M_PI_F / 4.f}; ///< [rad] Limits the heading offset from the course

private:
	static constexpr uint64_t TIME_CONSTANT_US{1000000}; ///< Filters the yaw oscillations of the vehicle
	static constexpr uint64_t MAX_DT_US{100000}; ///< Sample interval limit, as the estimate pauses at low speed

	AlphaFilter<float> _filter{TIME_CONSTANT_US};
	bool _valid{false};
	hrt_abstime _timestamp{0};
};

}
