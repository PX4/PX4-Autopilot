/***************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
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
 * @file rtl_mission_fast_reverse.cpp
 *
 * Helper class for Return
 *
 * @author Julian Oes <julian@oes.ch>
 * @author Anton Babushkin <anton.babushkin@me.com>
 */

#include "rtl_mission_fast_reverse.h"
#include "mission_item_utils.h"
#include "mission_route_types.h"
#include "navigator.h"

#include <drivers/drv_hrt.h>

static constexpr int32_t DEFAULT_MISSION_FAST_REVERSE_CACHE_SIZE = 5;

RtlMissionFastReverse::RtlMissionFastReverse(Navigator *navigator, mission_s mission, uint8_t nav_state) :
	RtlBase(navigator, -DEFAULT_MISSION_FAST_REVERSE_CACHE_SIZE, nav_state)
{
	_mission = mission;
}

void RtlMissionFastReverse::on_inactive()
{
	MissionBase::on_inactive();
	_vehicle_status_sub.update();
	_mission_index_prior_rtl = _vehicle_status_sub.get().nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION ?
				   _mission.current_seq : INT32_C(-1);
	_mission_id_prior_rtl = _mission.mission_id;
}

void RtlMissionFastReverse::on_inactivation()
{
	MissionBase::on_inactivation();
	_in_landing_phase = false;
}

void RtlMissionFastReverse::on_activation()
{
	_home_pos_sub.update();
	const vehicle_status_s &status = _vehicle_status_sub.get();
	_above_home = isMissionReturn() && status.vehicle_type != vehicle_status_s::VEHICLE_TYPE_FIXED_WING
		      && !status.in_transition_to_fw
		      && get_distance_to_next_waypoint(_global_pos_sub.get().lat, _global_pos_sub.get().lon,
				      _home_pos_sub.get().lat, _home_pos_sub.get().lon) < _navigator->get_acceptance_radius();

	// Discard the saved index if the mission was replaced.
	if (_mission.mission_id != _mission_id_prior_rtl) {
		_mission_index_prior_rtl = INT32_C(-1);
	}

	if (_above_home) {
		// Already there, for example during the takeoff: do not fly to a waypoint first.
		_mission_index_prior_rtl = 0;
	}

	// set mission item to closest item if not already in mission. If we are in mission, set to the previous item.
	if (_mission_index_prior_rtl < INT32_C(0)) {
		_is_current_planned_mission_item_valid = setMissionToClosestItem(_global_pos_sub.get().lat, _global_pos_sub.get().lon,
				_global_pos_sub.get().alt, _home_pos_sub.get().alt, status, isMissionReturn()) == PX4_OK;

	} else {
		int32_t start_index;
		size_t num_found_items{0U};
		getPreviousPositionItems(_mission_index_prior_rtl, &start_index, num_found_items, UINT8_C(1));

		if (num_found_items == 0U && isMissionReturn()) {
			// No waypoint passed yet: turn at the first one.
			getNextPositionItems(_mission_index_prior_rtl, &start_index, num_found_items, UINT8_C(1));
		}

		if (num_found_items > 0U) {
			setMissionIndex(start_index);
			_is_current_planned_mission_item_valid = isMissionValid();

		} else {
			// No prior position items, so try to go to the first one.
			_is_current_planned_mission_item_valid = (goToNextPositionItem() == PX4_OK);
		}
	}

	// Used once: an activation without an inactive cycle before it starts at the closest item.
	_mission_index_prior_rtl = INT32_C(-1);

	if (_land_detected_sub.get().landed) {
		// already landed, no need to do anything, invalidate the position mission item.
		_is_current_planned_mission_item_valid = false;
	}

	MissionBase::on_activation();
}

void RtlMissionFastReverse::on_active()
{
	_home_pos_sub.update();
	MissionBase::on_active();
}

bool RtlMissionFastReverse::setNextMissionItem()
{
	return (goToPreviousPositionItem() == PX4_OK);
}

void RtlMissionFastReverse::setActiveMissionItems()
{
	WorkItemType new_work_item_type{WorkItemType::WORK_ITEM_TYPE_DEFAULT};
	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();

	if (mission_item_contains_position(_mission_item)) {
		int32_t next_mission_item_index;
		size_t num_found_items = 0;
		getPreviousPositionItems(_mission.current_seq, &next_mission_item_index, num_found_items, 1u);

		mission_item_s next_mission_item{};
		const bool has_next_item = num_found_items > 0 && loadMissionItemFromCache(next_mission_item_index, next_mission_item);

		if (isMissionReturn()
		    && (_mission_item.nav_cmd == NAV_CMD_LOITER_TO_ALT || mission_route::isLandingCmd(_mission_item.nav_cmd))) {
			// Fly over a delivery or descending loiter at least as high as the outbound approach.
			_mission_item.nav_cmd = NAV_CMD_WAYPOINT;
			_mission_item.altitude = math::max(get_absolute_altitude_for_item(_mission_item), _global_pos_sub.get().alt);
			_mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL;

			if (has_next_item) {
				_mission_item.altitude = math::max(get_absolute_altitude_for_item(next_mission_item), _mission_item.altitude);
			}
		}

		// During activation, climb in place to the transit altitude, which can be higher than the landing or loiter.
		if (!isActive() && isMissionReturn() && !_above_home && !_vehicle_status_sub.get().in_transition_to_fw
		    && _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) {
			const float target_alt = get_absolute_altitude_for_item(_mission_item);
			const vehicle_global_position_s &position = *_navigator->get_global_position();

			if (mission_route::requiresInitialClimb(target_alt - position.alt, _navigator->get_altitude_acceptance_radius())) {
				setLoiterToAltMissionItem(_mission_item, {position.lat, position.lon, target_alt, NAN},
							  _navigator->get_default_loiter_rad());
				mission_item_to_position_setpoint(_mission_item, &pos_sp_triplet->current);
				activateWorkItem(WorkItemType::WORK_ITEM_TYPE_CLIMB);
				return;
			}
		}

		// If the current item is a takeoff item or there is no further position item start landing.
		if (_mission_item.nav_cmd == NAV_CMD_TAKEOFF ||
		    _mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF ||
		    num_found_items == 0) {
			if (isMissionReturn() && !_in_landing_phase) {
				// The first landing step flies to this item, also after a climb in place. The next one flies to Home.
				_work_item_type = _above_home ? WorkItemType::WORK_ITEM_TYPE_CLIMB : WorkItemType::WORK_ITEM_TYPE_DEFAULT;
			}

			handleLanding(new_work_item_type);
			_in_landing_phase = true;

		} else {
			makeRtlPositionItem(_mission_item);

			pos_sp_triplet->previous = pos_sp_triplet->current;

			_in_landing_phase = false;
		}

		if (has_next_item) {
			mission_item_to_position_setpoint(next_mission_item, &pos_sp_triplet->next);
		}

		mission_item_to_position_setpoint(_mission_item, &pos_sp_triplet->current);
		const bool mc_landing_after_transition = _vehicle_status_sub.get().vehicle_type ==
				vehicle_status_s::VEHICLE_TYPE_ROTARY_WING && _vehicle_status_sub.get().is_vtol &&
				new_work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND;

		if (mc_landing_after_transition) {
			pos_sp_triplet->current.alt_acceptance_radius = FLT_MAX;
		}
	}

	activateWorkItem(new_work_item_type);
}

void RtlMissionFastReverse::handleLanding(WorkItemType &new_work_item_type)
{

	if (_land_detected_sub.get().landed) {
		return;
	}

	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();

	if (_work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT) {
		// Go to Take off location
		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_CLIMB;

		if (!PX4_ISFINITE(_mission_item.altitude)) {
			_mission_item.altitude = _global_pos_sub.get().alt;
			_mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL;
		}

		_mission_item.nav_cmd = NAV_CMD_WAYPOINT;
		_mission_item.autocontinue = true;
		_mission_item.time_inside = 0.0f;
		_mission_item.vtol_back_transition = true;

		pos_sp_triplet->previous = pos_sp_triplet->current;
	}

	const vehicle_status_s &status = _vehicle_status_sub.get();
	const bool vtol_in_fw = status.is_vtol && (status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING
				|| (isMissionReturn() && status.in_transition_to_fw));

	if (vtol_in_fw) {
		if (_work_item_type == WorkItemType::WORK_ITEM_TYPE_CLIMB) {
			// Go to home location
			new_work_item_type = WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND;

			float altitude = _global_pos_sub.get().alt;

			if (pos_sp_triplet->current.valid && pos_sp_triplet->current.type == position_setpoint_s::SETPOINT_TYPE_POSITION) {
				altitude = get_setpoint_altitude_amsl(pos_sp_triplet->current);
			}

			_mission_item.lat = _home_pos_sub.get().lat;
			_mission_item.lon = _home_pos_sub.get().lon;
			_mission_item.altitude = altitude;
			_mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL;
			_mission_item.nav_cmd = NAV_CMD_WAYPOINT;
			_mission_item.autocontinue = true;
			_mission_item.time_inside = 0.0f;
			_mission_item.vtol_back_transition = true;

			pos_sp_triplet->previous = pos_sp_triplet->current;
		}

		/* transition to MC */
		if (_work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND) {

			set_vtol_transition_item(&_mission_item, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC);
			_mission_item.altitude = _global_pos_sub.get().alt;
			_mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL;
			_mission_item.yaw = NAN;

			new_work_item_type = WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND_AFTER_TRANSITION;

			// make previous setpoint invalid, such that there will be no prev-current line following
			// if the vehicle drifted off the path during back-transition it should just go straight to the landing point
			_navigator->reset_position_setpoint(pos_sp_triplet->previous);
		}

	} else if ((_work_item_type == WorkItemType::WORK_ITEM_TYPE_CLIMB ||
		    _work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND ||
		    _work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND_AFTER_TRANSITION)) {

		_mission_item.lat = _home_pos_sub.get().lat;
		_mission_item.lon = _home_pos_sub.get().lon;
		_mission_item.yaw = NAN;
		_mission_item.altitude = _global_pos_sub.get().alt;
		_mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL;

		// make previous and next setpoints invalid, such that there will be no line following.
		// If the vehicle drifted off the path during back-transition it should just go straight to the landing point.
		_navigator->reset_position_setpoint(pos_sp_triplet->previous);
		_navigator->reset_position_setpoint(pos_sp_triplet->next);

		if ((_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) &&
		    do_need_move_to_item()) {
			new_work_item_type = WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND;

			_mission_item.nav_cmd = NAV_CMD_WAYPOINT;
			_mission_item.autocontinue = true;
			_mission_item.time_inside = 0.0f;

		} else {
			_mission_item.nav_cmd = NAV_CMD_LAND;
			// A fixed-wing landing takes this altitude as the ground; a multicopter ignores it.
			_mission_item.altitude = _home_pos_sub.get().alt;
			// 0 aborts to MIS_LND_ABRT_ALT. The field also holds the hold time of the reloaded mission item.
			_mission_item.land_abort_min_alt = 0.0f;

			if (_param_rtl_land_delay.get() < -FLT_EPSILON) { // parameter negative -> loiter indefinitely instead of landing
				_mission_item.altitude = _home_pos_sub.get().alt + _param_rtl_descend_alt.get();
				_mission_item.nav_cmd = NAV_CMD_WAYPOINT;
				_mission_item.land_precision = 0;

			} else {
				_mission_item.land_precision = _param_rtl_pld_md.get();

				if (_mission_item.land_precision > 0) {
					startPrecLand();
					new_work_item_type = WorkItemType::WORK_ITEM_TYPE_PRECISION_LAND;
				}
			}
		}
	}
}

rtl_time_estimate_s RtlMissionFastReverse::calc_rtl_time_estimate()
{
	rtl_time_estimate_s time_estimate{};
	time_estimate.valid = false;
	time_estimate.timestamp = hrt_absolute_time();

	return time_estimate;
}
