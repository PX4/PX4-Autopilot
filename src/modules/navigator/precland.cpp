/****************************************************************************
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
 * @file precland.cpp
 *
 * Helper class to do precision landing with a landing target
 *
 * @author Nicolas de Palezieux (Sunflower Labs) <ndepal@gmail.com>
 */

#include "precland.h"
#include "navigator.h"

#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <fcntl.h>

#include <lib/mathlib/mathlib.h>
#include <px4_platform_common/defines.h>
#include <systemlib/err.h>
#include <systemlib/mavlink_log.h>

#include <uORB/uORB.h>
#include <uORB/topics/position_setpoint_triplet.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_command.h>

#define SEC2USEC 1000000.0f

#define STATE_TIMEOUT 10000000 // [us] Maximum time to spend in any state

static constexpr const char *LOST_TARGET_ERROR_MESSAGE = "Lost landing target while landing";

PrecLand::PrecLand(Navigator *navigator) :
	MissionBlock(navigator, vehicle_status_s::NAVIGATION_STATE_AUTO_PRECLAND),
	ModuleParams(navigator)
{
	_handle_param_acceleration_hor = param_find("MPC_ACC_HOR");
	_handle_param_xy_vel_cruise = param_find("MPC_XY_CRUISE");
	_handle_param_mpc_land_gnd_src = param_find("MPC_LAND_GND_SRC");

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
# if defined(CONFIG_VTEST_MOVING)
	_handle_param_z_v_auto_dn = param_find("MPC_Z_V_AUTO_DN");
# endif // CONFIG_VTEST_MOVING
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	updateParams();
}

void
PrecLand::on_activation()
{
	update_map_ref();

	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();

	// Keep the setpoint the active mode left, then reset the triplet. Started by Mission or Return, that
	// setpoint is the one before the landing: the caller writes its land setpoint right after and passes
	// the land point to start(). Selected as its own mode, the setpoint belongs to the previous mode and
	// we start at the current position.
	const position_setpoint_s previous_setpoint = pos_sp_triplet->current;
	const bool entered_as_mode = (_navigator->get_vstatus()->nav_state == getNavigatorStateId());
	_navigator->reset_triplets();

	if (previous_setpoint.valid && !entered_as_mode) {
		pos_sp_triplet->current = previous_setpoint;

	} else {
		PX4_WARN("Reset");
		pos_sp_triplet->current.lat = _navigator->get_global_position()->lat;
		pos_sp_triplet->current.lon = _navigator->get_global_position()->lon;
		pos_sp_triplet->current.alt = _navigator->get_global_position()->alt;
		pos_sp_triplet->current.valid = true;
		pos_sp_triplet->current.timestamp = hrt_absolute_time();
	}

	_is_activated = true;

	if (entered_as_mode) {
		start(PrecLandMode::Required, _navigator->get_global_position()->lat, _navigator->get_global_position()->lon, NAN);
	}
}

void PrecLand::start(PrecLandMode mode, double lat, double lon, float alt_amsl)
{
	_mode = mode;
	_search_cnt = 0;
	_sp_pev = matrix::Vector2f(0, 0);
	_sp_pev_prev = matrix::Vector2f(0, 0);
	_last_slewrate_time = 0;

	_aim_xy = _map_ref.project(lat, lon);
	_land_alt = alt_amsl;
	_hold_alt = vehicle_alt();

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	reset_target_yaw_state();
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	switch_to_state(PrecLandState::Start);
}

void
PrecLand::on_active()
{
	if (_target_pose_sub.update(&_target_pose)) {
		_target_pose_valid = true;
	}

	if ((hrt_elapsed_time(&_target_pose.timestamp) / 1e6f) > _param_pld_btout.get()) {
		_target_pose_valid = false;
	}

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	// get orientation measurement
	if (_param_pld_yaw_en.get()) {
		vte_orientation_s target_orientation;

		if (_target_orientation_sub.update(&target_orientation)) {
			if (target_orientation.orientation_valid) {
				_target_yaw_valid = true;
				_last_target_yaw_update = target_orientation.timestamp;
				_target_yaw = target_orientation.yaw;

			} else {
				reset_target_yaw_state();
			}
		}

		if (_target_yaw_valid && ((hrt_elapsed_time(&_last_target_yaw_update) / 1e6f) > _param_pld_btout.get())) {
			reset_target_yaw_state();
		}

	} else {
		reset_target_yaw_state();
	}

#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	update_map_ref();

	// stop if we are landed
	if (_navigator->get_land_detected()->landed && _state != PrecLandState::Done) {
		switch_to_state(PrecLandState::Done);
	}

	switch (_state) {
	case PrecLandState::Start:
		run_state_start();
		break;

	case PrecLandState::DescendWithoutTarget:
		run_state_descend_without_target();
		break;

	case PrecLandState::HorizontalApproach:
		run_state_horizontal_approach();
		break;

	case PrecLandState::DescendAboveTarget:
		run_state_descend_above_target();
		break;

	case PrecLandState::FinalApproach:
		run_state_final_approach();
		break;

	case PrecLandState::Search:
		run_state_search();
		break;

	case PrecLandState::Fallback:
		run_state_fallback();
		break;

	case PrecLandState::Done:
		// nothing to do
		break;

	default:
		// unknown state
		break;
	}

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	publish_prec_land_status(map_prec_land_state(_state));
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
}

void
PrecLand::on_inactivation()
{
	clear_current_yaw_setpoint();
	_navigator->set_position_setpoint_triplet_updated();

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	reset_target_yaw_state();
	publish_prec_land_status(prec_land_status_s::PREC_LAND_STATE_STOPPED);
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	_is_activated = false;
}

void
PrecLand::updateParams()
{
	ModuleParams::updateParams();

	if (_handle_param_acceleration_hor != PARAM_INVALID) {
		param_get(_handle_param_acceleration_hor, &_param_acceleration_hor);
	}

	if (_handle_param_xy_vel_cruise != PARAM_INVALID) {
		param_get(_handle_param_xy_vel_cruise, &_param_xy_vel_cruise);
	}

	if (_handle_param_mpc_land_gnd_src != PARAM_INVALID) {
		param_get(_handle_param_mpc_land_gnd_src, &_param_mpc_land_gnd_src);
	}

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
# if defined(CONFIG_VTEST_MOVING)

	if (_handle_param_z_v_auto_dn != PARAM_INVALID) {
		param_get(_handle_param_z_v_auto_dn, &_param_z_v_auto_dn);
	}

# endif // CONFIG_VTEST_MOVING
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
}

void
PrecLand::run_state_start()
{
	if (target_seen() || at_land_point()) {
		switch_to_state(PrecLandState::DescendWithoutTarget);

	} else {
		// hold at current altitude and go to land point
		hold_at(_aim_xy, _hold_alt);
	}
}

void
PrecLand::run_state_descend_without_target()
{
	const float hagl = height_above_ground();
	const bool at_or_below_search_alt = PX4_ISFINITE(hagl) && hagl < _param_pld_srch_alt.get();

	if (target_seen() && at_or_below_search_alt) {
		switch_to_state(PrecLandState::HorizontalApproach);

	} else if (target_seen()) {
		_aim_xy = target_xy();
		land_at(target_xy(), true);

	} else if (search_enabled() && at_or_below_search_alt) {
		switch_to_state(PrecLandState::Search);

	} else {
		land_at(_aim_xy, false);
	}
}

void
PrecLand::run_state_search()
{
	if (target_seen()) {
		switch_to_state(PrecLandState::HorizontalApproach);

	} else if (time_in_state() > _param_pld_srch_tout.get()) {
		switch_to_state(PrecLandState::Fallback);

	} else {
		hold_at(_aim_xy, _hold_alt);
	}
}


void
PrecLand::run_state_horizontal_approach()
{
	const bool at_target = target_within(_param_pld_hacc_rad.get());

	if (!(target_seen() && at_target)) {
		_centered_since = hrt_absolute_time();
	}

	if (height_above_target() < _param_pld_fappr_alt.get()) {
		switch_to_state(PrecLandState::FinalApproach);

	} else if (at_target && !target_valid()) {
		target_lost();

	} else if (hrt_absolute_time() - _centered_since > 2000000) {
		switch_to_state(PrecLandState::DescendAboveTarget);

	} else {
		hold_at(slewrate(target_xy()), _hold_alt);
	}
}

void
PrecLand::run_state_descend_above_target()
{
	// a drift radius is at least acceptance radius to prevent alternating between horizontal approach and descend above target
	const float drift_radius = math::max(_param_pld_drift_rad.get(), _param_pld_hacc_rad.get());
	const bool drifted = _param_pld_drift_rad.get() > 0 && !target_within(drift_radius);

	if (height_above_target() < _param_pld_fappr_alt.get())  {
		switch_to_state(PrecLandState::FinalApproach);

	} else if (!target_valid()) {
		target_lost();

	} else if (drifted) {
		switch_to_state(PrecLandState::HorizontalApproach);

	} else {
		land_at(target_xy(), true);
	}
}

void
PrecLand::run_state_final_approach()
{
	land_at(_aim_xy, false);
}

void
PrecLand::run_state_fallback()
{
	land_at(_aim_xy, false);
}

void PrecLand::target_lost()
{
	if (_search_cnt < _param_pld_max_srch.get()) {
		_search_cnt++;
		PX4_WARN("%s, state: %i, searching again (%i/%i)", LOST_TARGET_ERROR_MESSAGE, (int)_state, _search_cnt,
			 (int)_param_pld_max_srch.get());
		_aim_xy = vehicle_xy();
		switch_to_state(PrecLandState::DescendWithoutTarget);

	} else {
		PX4_WARN("%s, state: %i, no search left, falling back", LOST_TARGET_ERROR_MESSAGE, (int)_state);
		switch_to_state(PrecLandState::Fallback);
	}
}

void PrecLand::switch_to_state(PrecLandState state)
{
	switch (state) {
	case PrecLandState::HorizontalApproach:
		_last_slewrate_time = 0;
		_hold_alt = vehicle_alt();
		_centered_since = hrt_absolute_time();
		break;

	case PrecLandState::Search:
		_hold_alt = vehicle_alt() - height_above_ground() + _param_pld_srch_alt.get();
		break;

	case PrecLandState::FinalApproach:
		_aim_xy = target_xy();  // no more corrections from here
		break;

	case PrecLandState::Fallback:
		_aim_xy = vehicle_xy();  // land where the vehicle is
		break;

	default:
		break;
	}

	_state = state;
	_state_start_time = hrt_absolute_time();
}

matrix::Vector2f PrecLand::get_target_position_setpoint()
{
	matrix::Vector2f target_position_sp(_target_pose.x_abs, _target_pose.y_abs);

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
# if defined(CONFIG_VTEST_MOVING)
	vehicle_local_position_s *vehicle_local_position = _navigator->get_local_position();

	if (_target_pose.is_static || !_target_pose.rel_vel_valid || !vehicle_local_position->v_xy_valid) {
		return target_position_sp;
	}

	const matrix::Vector2f target_rel_velocity(_target_pose.vx_rel, _target_pose.vy_rel);
	const matrix::Vector2f vehicle_velocity(vehicle_local_position->vx, vehicle_local_position->vy);

	if (!PX4_ISFINITE(_target_pose.z_rel) || !target_rel_velocity.isAllFinite() || !vehicle_velocity.isAllFinite()) {
		return target_position_sp;
	}

	float mpc_z_v_auto_dn = _param_z_v_auto_dn;
	static constexpr float kMinAbsMpcZVAutoDnMps = 1e-3f;

	if (fabsf(mpc_z_v_auto_dn) < kMinAbsMpcZVAutoDnMps) {
		mpc_z_v_auto_dn = (mpc_z_v_auto_dn >= 0.f) ? kMinAbsMpcZVAutoDnMps : -kMinAbsMpcZVAutoDnMps;
	}

	// Reconstruct the absolute target velocity in the local NED frame from the relative
	// velocity published by the VTE and the EKF2 vehicle velocity.
	const matrix::Vector2f target_velocity = target_rel_velocity + vehicle_velocity;
	const float min_prediction_time = math::min(_param_pld_moving_t_min.get(), _param_pld_moving_t_max.get());
	const float max_prediction_time = math::max(_param_pld_moving_t_min.get(), _param_pld_moving_t_max.get());
	float intersection_time_s = fabsf(_target_pose.z_rel / mpc_z_v_auto_dn);
	intersection_time_s = math::constrain(intersection_time_s, min_prediction_time, max_prediction_time);

	target_position_sp += target_velocity * intersection_time_s;
# endif // CONFIG_VTEST_MOVING
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	return target_position_sp;
}

float PrecLand::time_in_state()
{
	return hrt_elapsed_time(&_state_start_time) * 1e-6f;
}

matrix::Vector2f PrecLand::target_xy()
{
	return get_target_position_setpoint();
}

matrix::Vector2f PrecLand::vehicle_xy()
{
	const vehicle_local_position_s *lpos = _navigator->get_local_position();
	return matrix::Vector2f(lpos->x, lpos->y);
}

bool PrecLand::target_valid()
{
	// a pose older than the current local origin is expressed relative to the previous one
	const uint64_t ref_timestamp = _navigator->get_local_position()->ref_timestamp;
	const bool target_uses_current_origin = ref_timestamp > 0 && _target_pose.timestamp >= ref_timestamp;

	return _target_pose_valid && _target_pose.abs_pos_valid && target_uses_current_origin;
}

void PrecLand::update_map_ref()
{
	const vehicle_local_position_s *lpos = _navigator->get_local_position();

	if (_map_ref.isInitialized() && _map_ref.getProjectionReferenceTimestamp() == lpos->ref_timestamp) {
		return;
	}

	// keep the aim point on the same spot on the ground across a local origin change
	const bool carry_aim = _map_ref.isInitialized() && _aim_xy.isAllFinite();
	double aim_lat = NAN;
	double aim_lon = NAN;

	if (carry_aim) {
		_map_ref.reproject(_aim_xy(0), _aim_xy(1), aim_lat, aim_lon);
	}

	_map_ref.initReference(lpos->ref_lat, lpos->ref_lon, lpos->ref_timestamp);

	if (carry_aim) {
		_aim_xy = _map_ref.project(aim_lat, aim_lon);
	}

	// re-seed the slew rate limiter in the new frame
	_last_slewrate_time = 0;
}

bool PrecLand::target_seen()
{
	return target_valid() && (hrt_absolute_time() - _target_pose.timestamp) < 500000; // Seen in the past 0.5s
}

bool PrecLand::target_within(float r)
{
	return (target_xy() - vehicle_xy()).norm_squared() < r * r;
}

bool PrecLand::search_enabled()
{
	return _mode == PrecLandMode::Required && _param_pld_srch_tout.get() > FLT_EPSILON;
}

bool PrecLand::at_land_point()
{
	const float r = _navigator->get_acceptance_radius();

	return (_aim_xy - vehicle_xy()).norm_squared() < r * r;
}

float PrecLand::vehicle_alt()
{
	// above mean sea level, the frame of the setpoint altitude used by hold_at()
	const vehicle_local_position_s *lpos = _navigator->get_local_position();
	return lpos->ref_alt - lpos->z;
}

float PrecLand::height_above_target()
{
	const vehicle_local_position_s *lpos = _navigator->get_local_position();

	if (!target_valid() || !lpos->z_valid || !PX4_ISFINITE(_target_pose.z_abs)) {
		return NAN;
	}

	// down axis, positive when the vehicle is above the target
	return _target_pose.z_abs - lpos->z;
}

float PrecLand::height_above_ground()
{
	// Keep the source selection identical to FlightTaskAuto::_evaluateHeightAboveGround().

	// MPC_LAND_GND_SRC bits, in priority order (lowest bit first)
	enum GroundSource : int32_t {
		DistanceSensor = (1 << 0),
		LandingTarget = (1 << 1),
		LandingWaypoint = (1 << 2),
		Home = (1 << 3),
		EKFStart = (1 << 4)
	};

	const int32_t sources = _param_mpc_land_gnd_src;
	const vehicle_local_position_s *lpos = _navigator->get_local_position();
	const home_position_s *home = _navigator->get_home_position();

	if ((sources & DistanceSensor) && lpos->dist_bottom_valid
	    && (lpos->dist_bottom_sensor_bitfield & vehicle_local_position_s::DIST_BOTTOM_SENSOR_RANGE)
	    && PX4_ISFINITE(lpos->dist_bottom)) {
		return lpos->dist_bottom;
	}

	// all other sources are positions in the local frame
	if (!lpos->z_valid || !PX4_ISFINITE(lpos->z)) {
		return NAN;
	}

	// the landing target and the landing waypoint are only trusted below the vehicle
	if ((sources & LandingTarget) && target_seen() && PX4_ISFINITE(_target_pose.z_abs)
	    && (_target_pose.z_abs > lpos->z)) {
		return _target_pose.z_abs - lpos->z;
	}

	// only a landing started by Mission or Return provides a landing altitude
	const float landing_waypoint_z = PX4_ISFINITE(_land_alt) ? lpos->ref_alt - _land_alt : NAN;

	if ((sources & LandingWaypoint) && PX4_ISFINITE(landing_waypoint_z) && (landing_waypoint_z > lpos->z)) {
		return landing_waypoint_z - lpos->z;
	}

	if ((sources & Home) && home->valid_alt && PX4_ISFINITE(home->z)) {
		return home->z - lpos->z;
	}

	// the ground is at the origin of the local frame
	if (sources & EKFStart) {
		return -lpos->z;
	}

	return NAN;
}

void PrecLand::land_at(matrix::Vector2f xy, bool track_target_yaw)
{
	// type LAND, altitude _land_alt (current altitude if NAN)
	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();
	_map_ref.reproject(xy(0), xy(1), pos_sp_triplet->current.lat, pos_sp_triplet->current.lon);

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	if (track_target_yaw) {
		update_current_yaw_setpoint();

	} else {
		clear_current_yaw_setpoint();
	}

#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	pos_sp_triplet->current.alt = PX4_ISFINITE(_land_alt) ? _land_alt : vehicle_alt();
	pos_sp_triplet->current.type = position_setpoint_s::SETPOINT_TYPE_LAND;
	_navigator->set_position_setpoint_triplet_updated();
}

void PrecLand::hold_at(matrix::Vector2f xy, float alt)
{
	// type POSITION // also corrects yaw if enabled
	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();
	_map_ref.reproject(xy(0), xy(1), pos_sp_triplet->current.lat, pos_sp_triplet->current.lon);

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	update_current_yaw_setpoint();
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

	pos_sp_triplet->current.alt = alt;
	pos_sp_triplet->current.type = position_setpoint_s::SETPOINT_TYPE_POSITION;
	_navigator->set_position_setpoint_triplet_updated();
}

matrix::Vector2f PrecLand::slewrate(const matrix::Vector2f &sp)
{
	matrix::Vector2f sp_curr = sp;
	uint64_t now = hrt_absolute_time();

	float dt = (now - _last_slewrate_time);

	if (dt < 1) {
		// bad dt, can't divide by it
		return sp;
	}

	dt /= SEC2USEC;

	if (!_last_slewrate_time) {
		// running the first time since switching to precland

		// assume dt will be about 50000us
		dt = 50000 / SEC2USEC;

		// set a best guess for previous setpoints for smooth transition
		_sp_pev = _map_ref.project(_navigator->get_position_setpoint_triplet()->current.lat,
					   _navigator->get_position_setpoint_triplet()->current.lon);
		_sp_pev_prev(0) = _sp_pev(0) - _navigator->get_local_position()->vx * dt;
		_sp_pev_prev(1) = _sp_pev(1) - _navigator->get_local_position()->vy * dt;
	}

	_last_slewrate_time = now;

	// limit the setpoint speed to the maximum cruise speed
	matrix::Vector2f sp_vel = (sp_curr - _sp_pev) / dt; // velocity of the setpoints

	if (sp_vel.length() > _param_xy_vel_cruise) {
		sp_vel = sp_vel.normalized() * _param_xy_vel_cruise;
		sp_curr = _sp_pev + sp_vel * dt;
	}

	// limit the setpoint acceleration to the maximum acceleration
	matrix::Vector2f sp_acc = (sp_curr - _sp_pev * 2 + _sp_pev_prev) / (dt * dt); // acceleration of the setpoints

	if (sp_acc.length() > _param_acceleration_hor) {
		sp_acc = sp_acc.normalized() * _param_acceleration_hor;
		sp_curr = _sp_pev * 2 - _sp_pev_prev + sp_acc * (dt * dt);
	}

	// limit the setpoint speed such that we can stop at the setpoint given the maximum acceleration/deceleration
	float max_spd = sqrtf(_param_acceleration_hor * (_sp_pev - sp).length());
	sp_vel = (sp_curr - _sp_pev) / dt; // velocity of the setpoints

	if (sp_vel.length() > max_spd) {
		sp_vel = sp_vel.normalized() * max_spd;
		sp_curr = _sp_pev + sp_vel * dt;
	}

	_sp_pev_prev = _sp_pev;
	_sp_pev = sp_curr;

	return sp_curr;
}

void PrecLand::clear_current_yaw_setpoint()
{
	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();
	pos_sp_triplet->current.yaw = NAN;
}

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
void PrecLand::update_current_yaw_setpoint()
{
	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();
	pos_sp_triplet->current.yaw = (_param_pld_yaw_en.get() && _target_yaw_valid) ? _target_yaw : NAN;
}

void PrecLand::reset_target_yaw_state()
{
	_target_yaw = 0.f;
	_target_yaw_valid = false;
	_last_target_yaw_update = 0;
}

uint8_t PrecLand::map_prec_land_state(PrecLandState state)
{
	switch (state) {
	case PrecLandState::Start: return prec_land_status_s::PREC_LAND_STATE_START;

	case PrecLandState::HorizontalApproach: return prec_land_status_s::PREC_LAND_STATE_HORIZONTAL;

	case PrecLandState::DescendAboveTarget: return prec_land_status_s::PREC_LAND_STATE_DESCEND;

	case PrecLandState::FinalApproach: return prec_land_status_s::PREC_LAND_STATE_FINAL;

	case PrecLandState::DescendWithoutTarget: return prec_land_status_s::PREC_LAND_STATE_DESCEND_WO_TARGET;

	case PrecLandState::Search: return prec_land_status_s::PREC_LAND_STATE_SEARCH;

	case PrecLandState::Fallback: return prec_land_status_s::PREC_LAND_STATE_FALLBACK;

	case PrecLandState::Done: return prec_land_status_s::PREC_LAND_STATE_DONE;
	}

	return prec_land_status_s::PREC_LAND_STATE_STOPPED;
}

void PrecLand::publish_prec_land_status(uint8_t state)
{
	prec_land_status_s prec_land_status{};
	prec_land_status.timestamp = hrt_absolute_time();
	prec_land_status.state = state;
	_prec_land_status_pub.publish(prec_land_status);
}

#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
