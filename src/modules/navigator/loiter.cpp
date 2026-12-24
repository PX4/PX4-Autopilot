/****************************************************************************
 *
 *   Copyright (c) 2013-2014 PX4 Development Team. All rights reserved.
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
 * @file loiter.cpp
 *
 * Helper class to loiter
 *
 * @author Julian Oes <julian@oes.ch>
 * @author Anton Babushkin <anton.babushkin@me.com>
 */

#include "loiter.h"
#include "navigator.h"

ModuleBase::Descriptor Navigator::desc{task_spawn, custom_command, print_usage};

Loiter::Loiter(Navigator *navigator) :
	MissionBlock(navigator, vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER),
	ModuleParams(navigator)
{
}

void
Loiter::on_activation()
{
	// Snapshot the setpoint the previous mode left before resetting the triplet, so we can continue
	// an already-established loiter (used by set_loiter_position()).
	const position_setpoint_s previous_setpoint = _navigator->get_position_setpoint_triplet()->current;
	_navigator->reset_triplets();
	_reposition_yaw_timestamp = 0;
	_position_reset_state.update(*_navigator->get_local_position());

	// the previous mode's setpoint counts as a commanded target when a reposition keeps it
	_follow_xy_resets = false;
	_follow_z_resets = false;

	if (_navigator->get_reposition_triplet()->current.valid
	    && hrt_elapsed_time(&_navigator->get_reposition_triplet()->current.timestamp) < 500_ms) {
		reposition();

	} else {
		// this is executed when the flight mode is switched to Hold manually, not through a reposition
		set_loiter_position(previous_setpoint);
	}

	// reset cruising speed to default
	_navigator->reset_cruising_speed();
}

void
Loiter::on_active()
{
	if (_navigator->get_reposition_triplet()->current.valid
	    && hrt_elapsed_time(&_navigator->get_reposition_triplet()->current.timestamp) < 500_ms) {
		reposition();
	}

	if (_param_nav_ltr_last_dl.get() && _navigator->get_vstatus()->failsafe && _navigator->get_vstatus()->gcs_connection_lost) {
		if (!_loiter_at_last_link_position_executed) {
			// if we already were in hold (e.g. GoTo), we need to reset the position setpoint
			set_loiter_position(_navigator->get_position_setpoint_triplet()->current);
			_loiter_at_last_link_position_executed = true;
		}

	} else {
		_loiter_at_last_link_position_executed = false;
	}

	updateHeadingToRoi();
}

void
Loiter::on_inactive()
{
	_loiter_at_last_link_position_executed = false;
}

void
Loiter::updateHeadingToRoi()
{
	// With mount yaw control enabled the gimbal yaws towards the ROI instead of the vehicle
	if (_param_mis_mnt_yaw_ctl.get()
	    || _navigator->get_vstatus()->vehicle_type != vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
	    || _navigator->get_land_detected()->landed
	    || _navigator->get_vroi().mode != vehicle_roi_s::ROI_LOCATION) {
		return;
	}

	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();

	if (!pos_sp_triplet->current.valid || pos_sp_triplet->current.type == position_setpoint_s::SETPOINT_TYPE_IDLE) {
		return;
	}

	// A reposition with an explicit yaw sent after the ROI takes precedence
	if (_reposition_yaw_timestamp > _navigator->get_vroi().timestamp) {
		return;
	}

	const double lat = _navigator->get_global_position()->lat;
	const double lon = _navigator->get_global_position()->lon;
	const double roi_lat = _navigator->get_vroi().lat;
	const double roi_lon = _navigator->get_vroi().lon;

	// Keep the last heading when close to the ROI to prevent excessive yawing
	if (get_distance_to_next_waypoint(lat, lon, roi_lat, roi_lon) <= _navigator->get_acceptance_radius()) {
		return;
	}

	pos_sp_triplet->current.yaw = get_bearing_to_next_waypoint(lat, lon, roi_lat, roi_lon);
	_navigator->set_position_setpoint_triplet_updated();
}

void
Loiter::set_loiter_position(const position_setpoint_s &reference_setpoint)
{
	if (_navigator->get_vstatus()->arming_state != vehicle_status_s::ARMING_STATE_ARMED &&
	    _navigator->get_land_detected()->landed) {

		// Not setting loiter position if disarmed and landed, instead mark the current
		// setpoint as invalid and idle (both, just to be sure).

		_navigator->get_position_setpoint_triplet()->current.type = position_setpoint_s::SETPOINT_TYPE_IDLE;
		_navigator->set_position_setpoint_triplet_updated();
		return;
	}

	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();

	// Hold keeps the vehicle where it is, also when it continues a loiter it was already on
	_follow_xy_resets = true;
	_follow_z_resets = true;

	if (_navigator->get_land_detected()->landed) {
		_mission_item.nav_cmd = NAV_CMD_IDLE;

	} else {
		// Check if we already loiter on a circle and are on the loiter pattern.
		bool on_loiter{false};

		if (reference_setpoint.valid && reference_setpoint.type == position_setpoint_s::SETPOINT_TYPE_LOITER
		    && reference_setpoint.loiter_pattern == position_setpoint_s::LOITER_TYPE_ORBIT) {
			const float d_current = get_distance_to_next_waypoint(reference_setpoint.lat, reference_setpoint.lon,
						_navigator->get_global_position()->lat, _navigator->get_global_position()->lon);
			on_loiter = d_current <= (_navigator->get_acceptance_radius() + reference_setpoint.loiter_radius);
		}

		if (_navigator->get_vstatus()->failsafe && _navigator->get_vstatus()->gcs_connection_lost && _param_nav_ltr_last_dl.get()) {

			setLoiterFromLastLink(&_mission_item);

		} else if (on_loiter) {
			setLoiterItemFromCurrentPositionSetpoint(_mission_item, reference_setpoint);

		} else if (_navigator->get_vstatus()->vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) {
			setLoiterItemFromCurrentPositionWithBraking(&_mission_item);

		} else {
			setLoiterItemFromCurrentPosition(_mission_item);
		}
	}

	// convert mission item to current setpoint
	pos_sp_triplet->previous.valid = false;
	mission_item_to_position_setpoint(_mission_item, &pos_sp_triplet->current);
	pos_sp_triplet->next.valid = false;

	_navigator->set_position_setpoint_triplet_updated();
}

void
Loiter::reposition()
{
	// we can't reposition if we are not armed yet
	if (_navigator->get_vstatus()->arming_state != vehicle_status_s::ARMING_STATE_ARMED) {
		return;
	}

	struct position_setpoint_triplet_s *rep = _navigator->get_reposition_triplet();

	if (rep->current.valid) {
		// set loiter position based on reposition command. A commanded target stays through a reset of the estimate,
		// one taken from the vehicle position moves with it, and a kept setpoint keeps its behavior.
		_reposition_yaw_timestamp = PX4_ISFINITE(rep->current.yaw) ? rep->current.timestamp : 0;
		const Navigator::RepositionSources &sources = *_navigator->get_reposition_sources();

		if (sources.xy != Navigator::RepositionSource::Setpoint) {
			_follow_xy_resets = (sources.xy == Navigator::RepositionSource::Vehicle);
		}

		if (sources.z != Navigator::RepositionSource::Setpoint) {
			_follow_z_resets = (sources.z == Navigator::RepositionSource::Vehicle);
		}

		// convert mission item to current setpoint
		struct position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();
		pos_sp_triplet->previous.yaw = _navigator->get_local_position()->heading;
		pos_sp_triplet->previous.lat = _navigator->get_global_position()->lat;
		pos_sp_triplet->previous.lon = _navigator->get_global_position()->lon;
		set_setpoint_altitude_amsl(pos_sp_triplet->previous, _navigator->get_global_position()->alt);
		memcpy(&pos_sp_triplet->current, &rep->current, sizeof(rep->current));
		pos_sp_triplet->next.valid = false;

		_navigator->set_position_setpoint_triplet_updated();

		// mark this as done: reset instead of zeroing so unset fields (yaw, course)
		// stay NaN when the triplet is repopulated by a partial reposition command
		_navigator->reset_position_setpoint(rep->previous);
		_navigator->reset_position_setpoint(rep->current);
		_navigator->reset_position_setpoint(rep->next);
		*_navigator->get_reposition_sources() = {};
	}
}

void
Loiter::followPositionResets()
{
	const vehicle_local_position_s &local_pos = *_navigator->get_local_position();
	position_setpoint_s &current = _navigator->get_position_setpoint_triplet()->current;
	bool updated = false;

	// A moved origin also counts as a reset of the local position, but the global position the setpoint is in stays
	const bool lat_lon_origin_moved = (local_pos.ref_timestamp != _position_reset_state.ref_timestamp);
	const bool alt_origin_moved = !(fabsf(local_pos.ref_alt - _position_reset_state.ref_alt) < FLT_EPSILON);

	// Fixed-wing Hold has no position accuracy requirement and can dead-reckon on wind for minutes, so a horizontal
	// reset may correct a drift of any size. Its orbit is too large for an offset between receivers to matter, so it
	// keeps flying back to the hold position.
	const bool follow_xy_resets = _follow_xy_resets
				      && (_navigator->get_vstatus()->vehicle_type != vehicle_status_s::VEHICLE_TYPE_FIXED_WING);

	if (current.valid) {
		if (follow_xy_resets && (local_pos.xy_reset_counter != _position_reset_state.xy_reset_counter) && !lat_lon_origin_moved
		    && PX4_ISFINITE(local_pos.delta_xy[0]) && PX4_ISFINITE(local_pos.delta_xy[1])) {
			add_vector_to_global_position(current.lat, current.lon, local_pos.delta_xy[0], local_pos.delta_xy[1],
						      &current.lat, &current.lon);
			updated = true;
		}

		// The terrain estimate moves with an altitude reset, so a height above the terrain stays
		if (_follow_z_resets && (local_pos.z_reset_counter != _position_reset_state.z_reset_counter) && !alt_origin_moved
		    && setpoint_altitude_is_amsl(current) && PX4_ISFINITE(local_pos.delta_z)) {
			current.alt -= local_pos.delta_z;
			updated = true;
		}
	}

	_position_reset_state.update(local_pos);

	if (updated) {
		_navigator->set_position_setpoint_triplet_updated();
	}
}
