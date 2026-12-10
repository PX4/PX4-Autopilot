/****************************************************************************
 *
 *   Copyright (c) 2013-2021 PX4 Development Team. All rights reserved.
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
 * @file mission.cpp
 *
 * Helper class to access missions
 *
 * @author Julian Oes <julian@oes.ch>
 * @author Thomas Gubler <thomasgubler@gmail.com>
 * @author Anton Babushkin <anton.babushkin@me.com>
 * @author Ban Siesta <bansiesta@gmail.com>
 * @author Simon Wilks <simon@uaventure.com>
 * @author Andreas Antener <andreas@uaventure.com>
 * @author Sander Smeets <sander@droneslab.com>
 * @author Lorenz Meier <lorenz@px4.io>
 */

#include "mission.h"
#include "mission_item_utils.h"
#include "navigator.h"

#include <string.h>
#include <drivers/drv_hrt.h>
#include <systemlib/mavlink_log.h>
#include <systemlib/err.h>
#include <lib/geo/geo.h>
#include <navigator/navigation.h>
#include <uORB/uORB.h>
#include <uORB/topics/mission.h>
#include <uORB/topics/mission_result.h>
#include <px4_platform_common/events.h>

using namespace time_literals;

static constexpr int32_t DEFAULT_MISSION_CACHE_SIZE = 10;

Mission::Mission(Navigator *navigator) :
	MissionBase(navigator, DEFAULT_MISSION_CACHE_SIZE, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION)
{
	param_set_used(param_handle(px4::params::MIS_DIST_1WP));
	param_set_used(param_handle(px4::params::MIS_TKO_LAND_REQ));
}

void
Mission::on_inactive()
{
	_vehicle_status_sub.update();
	_land_detected_sub.update();
	recheckAfterHomeUpdateOnGround();

	if (_need_mission_save && _vehicle_status_sub.get().arming_state != vehicle_status_s::ARMING_STATE_ARMED) {
		save_mission_state();
	}

	MissionBase::on_inactive();
}

void
Mission::on_inactivation()
{
	// The previous item is a front transition item that completed when its transition started, and that
	// transition still runs. Resume at that item: it sends the transition again in case it gets stopped meanwhile.
	mission_item_s previous_item;

	if (_navigator->get_vstatus()->in_transition_to_fw
	    && loadMissionItemFromCache(_mission.current_seq - 1, previous_item)
	    && previous_item.nav_cmd == NAV_CMD_DO_VTOL_TRANSITION
	    && int(previous_item.params[0]) == vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW) {
		setMissionIndex(_mission.current_seq - 1);
	}

	MissionBase::on_inactivation();
}

void
Mission::on_activation()
{
	_need_mission_save = true;

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	// Without the join, Mission activates exactly as it does without the mission cache.
	const bool route_join_enabled = routeJoinEnabled();

	if (route_join_enabled) {
		_global_pos_sub.update();
		_vehicle_status_sub.update();
		_land_detected_sub.update();
		// Read an upload or a selection before the join: its own mission publish would replace them, as the
		// mission topic keeps only its last message.
		updateMavlinkMission();
	}

#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	check_mission_valid(true);

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

	if (route_join_enabled) {
		// Restart before choosing where to join. MissionBase must not restart again after we pick a target.
		checkMissionRestart();
		_system_disarmed_while_inactive = false;
		trySetRouteJoinOnActivation();
	}

#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	MissionBase::on_activation();
}

void
Mission::on_active()
{
	_vehicle_status_sub.update();
	_land_detected_sub.update();
	recheckAfterHomeUpdateOnGround();

	MissionBase::on_active();
}

void
Mission::recheckAfterHomeUpdateOnGround()
{
	// takeoff_time is cleared only at disarm, and the land detector reports the takeoff
	// before Commander sets Home for it, so Home updates in flight keep the verdict.
	const vehicle_status_s &status = _vehicle_status_sub.get();

	// At takeoff Navigator sees 1. landed = false 2. the takeoff Home 3. takeoff_time in vehicle_status.
	// landed covers the gap between 2 and 3, takeoff_time covers a landing (it stays set until disarm).
	const bool on_ground_before_first_takeoff = (status.takeoff_time == 0) && _land_detected_sub.get().landed;

	if ((status.arming_state == vehicle_status_s::ARMING_STATE_ARMED) && on_ground_before_first_takeoff
	    && (_mission_check_state == MissionCheckState::Complete)
	    && (_navigator->get_mission_result()->home_position_counter != _navigator->get_home_position()->update_count)) {
		_mission_check_state = MissionCheckState::Unchecked;
	}
}


bool
Mission::set_current_mission_index(int32_t index, bool reset_jump_counters)
{
	if (!_navigator->get_mission_result()->valid || (_mission.count == 0)) {
		return false;
	}

	if ((index != -1) && ((index < 0) || (index >= _mission.count))) {
		return false;
	}

	if ((index == -1) || (index == _mission.current_seq)) {
		// Keep the current mission item unchanged.
		if (reset_jump_counters) {
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
			resetJoinRouteState();
			_active_jump_anchor = {};
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE
			resetMissionJumpCounter();

			// A reset can bring a finished mission back to a resumable state (mirrors
			// checkMissionRestart()'s use of the same assignment).
			_is_current_planned_mission_item_valid = isMissionValid();

			if (isActive()) {
				update_mission();
				set_mission_items();
			}
		}

		return true;
	}

	if (goToItem(index, MissionTraversalType::FollowMissionControlFlow) != PX4_OK) {
		// Keep the old mission index (it was not updated by the interface) and report back.
		return false;
	}

	if (reset_jump_counters) {
		resetMissionJumpCounter();
	}

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	// A new selection cancels the pending join and the current DO_JUMP leg.
	resetJoinRouteState();
	_active_jump_anchor = {};
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	_is_current_planned_mission_item_valid = true;

	// we start from the first item so can reset the cache
	if (_mission.current_seq == 0) {
		resetItemCache();
	}

	// update mission items if already in active mission
	if (isActive()) {
		// prevent following "previous - current" line
		_navigator->reset_triplets();
		update_mission();
		set_mission_items();
	}

	// User has actively set new index, reset.
	_inactivation_index = -1;

	return true;
}

bool Mission::setNextMissionItem()
{
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

	// A reached position ends the jump edge. goToNextItem() records the next one.
	if (mission_item_contains_position(_mission_item)) {
		_active_jump_anchor = {};
	}

#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	return (goToNextItem() == PX4_OK);
}

bool
Mission::do_need_move_to_takeoff()
{
	if (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
	    && _mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF) {

		float d_current = get_distance_to_next_waypoint(_mission_item.lat, _mission_item.lon,
				  _global_pos_sub.get().lat, _global_pos_sub.get().lon);

		return d_current > _navigator->get_acceptance_radius();
	}

	return false;
}

void Mission::setActiveMissionItems()
{
	/* Get mission item that comes after current if available */
	static constexpr size_t max_num_next_items{2u};
	int32_t next_mission_items_index[max_num_next_items];
	size_t num_found_items;

	getNextPositionItems(_mission.current_seq + 1, next_mission_items_index, num_found_items, max_num_next_items);

	mission_item_s next_mission_items[max_num_next_items];
	const dm_item_t mission_dataman_id = static_cast<dm_item_t>(_mission.mission_dataman_id);

	for (size_t i = 0U; i < num_found_items; i++) {
		mission_item_s next_mission_item;
		bool success = _dataman_cache.loadWait(mission_dataman_id, next_mission_items_index[i],
						       reinterpret_cast<uint8_t *>(&next_mission_item), sizeof(next_mission_item), MAX_DATAMAN_LOAD_WAIT);

		if (success) {
			next_mission_items[i] = next_mission_item;

		} else {
			num_found_items = i;
			break;
		}
	}

	// During a VTOL front transition the mission only goes on to a waypoint that directly follows.
	// Any other item starts in fixed-wing flight.
	const bool waypoint_follows = num_found_items > 0u && next_mission_items_index[0u] == _mission.current_seq + 1
				      && next_mission_items[0u].nav_cmd == NAV_CMD_WAYPOINT;

	/*********************************** handle mission item *********************************************/
	WorkItemType new_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;

	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();
	const position_setpoint_s current_setpoint_copy = pos_sp_triplet->current;

	/* Skip VTOL/FW Takeoff item if in air, fixed-wing and didn't start the takeoff already*/
	if ((_mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF || _mission_item.nav_cmd == NAV_CMD_TAKEOFF) &&
	    (_work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT) &&
	    (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) &&
	    !_land_detected_sub.get().landed) {
		if (setNextMissionItem()) {
			if (!loadCurrentMissionItem()) {
				setEndOfMissionItems();
				return;
			}

		} else {
			setEndOfMissionItems();
			return;
		}
	}

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	// Swaps the loaded item for the branch-in waypoint, like handleTakeoff() for its climb. The join only loads position
	// items, so it needs no position check, and it comes first so that a climb in place precedes the branch-in point.
	handleJoinRoute(new_work_item_type, next_mission_items, num_found_items);
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	if (mission_item_contains_position(_mission_item)) {

		handleTakeoff(new_work_item_type, next_mission_items, num_found_items);

		handleLanding(new_work_item_type, next_mission_items, num_found_items);

		// TODO Precision land needs to be refactored: https://github.com/PX4/Firmware/issues/14320
		if (new_work_item_type != WorkItemType::WORK_ITEM_TYPE_PRECISION_LAND) {
			mission_item_to_position_setpoint(_mission_item, &pos_sp_triplet->current);
		}

		// The steps of a work item follow each other during a front transition too, e.g. a VTOL takeoff then
		// flies to its waypoint. On top of that waypoint the takeoff completes in fixed-wing flight: it did not
		// turn towards the next one.
		_mission_item.reached_in_transition = (waypoint_follows && _mission_item.nav_cmd == NAV_CMD_WAYPOINT)
						      || new_work_item_type != WorkItemType::WORK_ITEM_TYPE_DEFAULT;

		// prevent fixed wing lateral guidance from loitering at a waypoint as part of a mission landing if the altitude
		// is not achieved.
		const bool fw_on_mission_landing = _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING
						   && isLanding() &&
						   _mission_item.nav_cmd == NAV_CMD_WAYPOINT;
		const bool mc_landing_after_transition = _vehicle_status_sub.get().vehicle_type ==
				vehicle_status_s::VEHICLE_TYPE_ROTARY_WING && _vehicle_status_sub.get().is_vtol &&
				(new_work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND ||
				 new_work_item_type == WorkItemType::WORK_ITEM_TYPE_ALIGN_TO_LAND);

		if (fw_on_mission_landing || mc_landing_after_transition) {
			pos_sp_triplet->current.alt_acceptance_radius = FLT_MAX;
		}

		// Allow a rotary wing vehicle to decelerate before reaching a wp with a hold time or a timeout
		// This is done by setting the position triplet's next position's valid flag to false,
		// which makes the FlightTask disregard the next position
		// TODO: Setting the next waypoint's validity flag to handle braking / correct waypoint behavior
		// seems hacky, handle this more properly.
		const bool brake_for_hold = _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
					    && (get_time_inside(_mission_item) > FLT_EPSILON || item_has_timeout(_mission_item));

		if (_mission_item.autocontinue && !brake_for_hold) {
			/* try to process next mission item */
			if (num_found_items >= 1u) {
				/* got next mission item, update setpoint triplet */
				mission_item_to_position_setpoint(next_mission_items[0u], &pos_sp_triplet->next);

			} else {
				/* next mission item is not available */
				pos_sp_triplet->next.valid = false;
			}

		} else {
			/* vehicle will be paused on current waypoint, don't set next item */
			pos_sp_triplet->next.valid = false;
		}

	} else if (item_contains_gate(_mission_item)) {
		// The mission item is a gate, let's check if the next item in the list provides
		// a position to go towards.

		if (num_found_items > 0u) {
			// We have a position, convert it to the setpoint and update setpoint triplet
			mission_item_to_position_setpoint(next_mission_items[0u], &pos_sp_triplet->current);
		}

		if (num_found_items >= 2u) {
			/* got next mission item, update setpoint triplet */
			mission_item_to_position_setpoint(next_mission_items[1u], &pos_sp_triplet->next);

		} else {
			pos_sp_triplet->next.valid = false;
		}

	} else if (_mission_item.nav_cmd == NAV_CMD_DELAY) {
		// Invalidate next waypoint to ensure vehicle holds position and doesn't try to track ahead
		pos_sp_triplet->next.valid = false;

	} else if (_mission_item.nav_cmd == NAV_CMD_DO_VTOL_TRANSITION) {
		handleVtolTransition(new_work_item_type, next_mission_items, num_found_items);
		_mission_item.reached_in_transition = waypoint_follows;
	}

	// A VTOL transition command keeps the setpoints of its handler.
	if (_mission_item.nav_cmd != NAV_CMD_DO_VTOL_TRANSITION) {
		updatePreviousSetpointIfChanged(current_setpoint_copy);
	}

	activateWorkItem(new_work_item_type);
}

void Mission::handleTakeoff(WorkItemType &new_work_item_type, mission_item_s next_mission_items[],
			    size_t &num_found_items)
{
	/* do climb before going to setpoint if needed and not already executing climb */
	/* in fixed-wing this whole block will be ignored and a takeoff item is always propagated */
	if (PX4_ISFINITE(_mission_init_climb_altitude_amsl) &&
	    _work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT) {

		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_CLIMB;

		/* use current mission item as next position item */
		num_found_items = 1u;
		next_mission_items[0u] = _mission_item;
		next_mission_items[0u].nav_cmd = NAV_CMD_WAYPOINT;

		mavlink_log_info(_navigator->get_mavlink_log_pub(), "Climb to %.1f meters above home\t",
				 (double)(_mission_init_climb_altitude_amsl - _navigator->get_home_position()->alt));
		events::send<float>(events::ID("mission_climb_before_start"), events::Log::Info,
				    "Climb to {1:.1m_v} above home", _mission_init_climb_altitude_amsl - _navigator->get_home_position()->alt);

		if (_land_detected_sub.get().landed) {
			_mission_item.nav_cmd = NAV_CMD_TAKEOFF;

		} else {
			_mission_item.nav_cmd = NAV_CMD_LOITER_TO_ALT;
		}

		_mission_item.lat = _global_pos_sub.get().lat;
		_mission_item.lon = _global_pos_sub.get().lon;
		_mission_item.yaw = NAN; // FlightTaskAuto handles yaw directly
		_mission_item.altitude = _mission_init_climb_altitude_amsl;
		_mission_item.altitude_is_relative = false;
		_mission_item.autocontinue = true;
		_mission_item.time_inside = 0.0f;

		_mission_init_climb_altitude_amsl = NAN;

	} else if (_mission_item.nav_cmd == NAV_CMD_TAKEOFF
		   && _work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT
		   && _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) {

		/* if there is no need to do a takeoff but we have a takeoff item, treat is as waypoint */
		_mission_item.nav_cmd = NAV_CMD_WAYPOINT;
		/* ignore yaw here, otherwise it might yaw before heading_sp_update takes over */
		_mission_item.yaw = NAN;

	} else if (_mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF
		   && _work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT) {
		// if the vehicle is already in fixed wing mode then the current mission item
		// will be accepted immediately and the work items will be skipped
		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_CLIMB;


		/* ignore yaw here, otherwise it might yaw before heading_sp_update takes over */
		_mission_item.yaw = NAN;
	}

	/* if we just did a normal takeoff, or a VTOL takeoff without transition after a quadchute, navigate to the actual waypoint now */
	if ((_mission_item.nav_cmd == NAV_CMD_TAKEOFF
	     || (_mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF && _navigator->front_transition_inhibited()))
	    && (_work_item_type == WorkItemType::WORK_ITEM_TYPE_CLIMB || _work_item_type == WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING)) {

		if (_mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF) {
			send_front_transition_skipped();
		}

		_mission_item.nav_cmd = NAV_CMD_WAYPOINT;
		/* ignore yaw here, otherwise it might yaw before heading_sp_update takes over */
		_mission_item.yaw = NAN;
	}

	/* after the VTOL takeoff climb, turn towards the takeoff waypoint, then send the front transition */
	if (_mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF &&
	    (_work_item_type == WorkItemType::WORK_ITEM_TYPE_CLIMB
	     || _work_item_type == WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING) &&
	    _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING &&
	    !_land_detected_sub.get().landed) {
		handleVtolTransition(new_work_item_type, next_mission_items, num_found_items);
	}

	/* takeoff completed and transitioned, move to takeoff wp as fixed wing */
	if (_mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF
	    && _work_item_type == WorkItemType::WORK_ITEM_TYPE_TRANSITION_AFTER_TAKEOFF) {

		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;
		_mission_item.nav_cmd = NAV_CMD_WAYPOINT;
		_mission_item.autocontinue = true;
		_mission_item.time_inside = 0.0f;
	}
}

void Mission::handleVtolTransition(WorkItemType &new_work_item_type, mission_item_s next_mission_items[],
				   size_t &num_found_items)
{
	// Only front transitions need special handling. Back transitions are handled via the normal issue_command() logic
	const bool vtol_takeoff = _mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF;
	const bool front_transition = vtol_takeoff || (_mission_item.nav_cmd == NAV_CMD_DO_VTOL_TRANSITION
				      && int(_mission_item.params[0]) == vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW);

	if (!front_transition || _navigator->front_transition_inhibited() || _land_detected_sub.get().landed) {
		return;
	}

	// If the vehicle is already executing a front transition or already in FW, there's nothing to do.
	if (_vehicle_status_sub.get().in_transition_to_fw || _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) {
		if (vtol_takeoff && do_need_move_to_takeoff()) {
			new_work_item_type = WorkItemType::WORK_ITEM_TYPE_TRANSITION_AFTER_TAKEOFF;
		}

		_mission_item.yaw = NAN;
		_mission_item.force_heading = false;
		return;
	}

	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();

	// A VTOL takeoff turns towards its own waypoint, a DO_VTOL_TRANSITION item towards the next one.
	// Once turned, the work item is ALIGN_HEADING and the reloaded item sends the transition.
	if (_work_item_type != WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING) {
		if (vtol_takeoff || num_found_items > 0u) {

			new_work_item_type = WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING;

			if (vtol_takeoff) {
				/* set yaw setpoint to heading of VTOL_TAKEOFF wp against current position */
				_mission_item.yaw = get_bearing_to_next_waypoint(
							    _global_pos_sub.get().lat, _global_pos_sub.get().lon,
							    _mission_item.lat, _mission_item.lon);

				_mission_item.force_heading = true;

				/* set position setpoint to current while aligning */
				_mission_item.lat = _global_pos_sub.get().lat;
				_mission_item.lon = _global_pos_sub.get().lon;

			} else {
				set_align_mission_item(&_mission_item, &next_mission_items[0u]);

				/* align heading towards the next waypoint on the way to it */
				mission_item_to_position_setpoint(_mission_item, &pos_sp_triplet->current);
			}

		} else if (front_transition && _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) {
			// Sent without turning first. The transition holds its heading, it has no leg to follow.
			pos_sp_triplet->previous = pos_sp_triplet->current;
		}

	} else {
		/* heading is aligned now, prepare transition */
		if (vtol_takeoff) {
			/* check if the vtol_takeoff waypoint is on top of us */
			if (do_need_move_to_takeoff()) {
				new_work_item_type = WorkItemType::WORK_ITEM_TYPE_TRANSITION_AFTER_TAKEOFF;
			}

			set_vtol_transition_item(&_mission_item, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW);
			_mission_item.yaw = NAN;

		} else {
			// The vehicle kept flying while it turned: the transition starts where it is now.
			pos_sp_triplet->current.lat = _global_pos_sub.get().lat;
			pos_sp_triplet->current.lon = _global_pos_sub.get().lon;
			pos_sp_triplet->current.alt = _global_pos_sub.get().alt;
		}

		// the FW position controller generates the wp to track during transition from the current setpoint
		pos_sp_triplet->current.type = position_setpoint_s::SETPOINT_TYPE_POSITION;
		// It follows the leg from the previous setpoint: there is none until the mission goes on.
		pos_sp_triplet->previous = pos_sp_triplet->current;
	}
}

void
Mission::save_mission_state()
{
	if (_vehicle_status_sub.get().arming_state == vehicle_status_s::ARMING_STATE_ARMED) {
		// Save only while disarmed, as this is a blocking operation
		_need_mission_save = true;
		return;
	}

	_need_mission_save = false;
	mission_s mission_state = {};

	/* read current state */
	bool success = _dataman_client.readSync(DM_KEY_MISSION_STATE, 0, reinterpret_cast<uint8_t *>(&mission_state),
						sizeof(mission_s));

	if (success) {
		/* data read successfully, check dataman ID and items count */
		if (mission_state.mission_dataman_id == _mission.mission_dataman_id && mission_state.count == _mission.count
		    && mission_state.mission_id == _mission.mission_id) {
			/* navigator may modify only sequence, write modified state only if it changed */
			if (mission_state.current_seq != _mission.current_seq) {
				mission_state = _mission;

				success = _dataman_client.writeSync(DM_KEY_MISSION_STATE, 0, reinterpret_cast<uint8_t *>(&mission_state),
								    sizeof(mission_s));

				if (!success) {

					PX4_ERR("Can't save mission state");
				}
			}
		}

	} else {
		/* invalid data, this must not happen and indicates error in mission publisher */
		mission_state = _mission;

		mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Invalid mission state.\t");
		/* EVENT
		 * @description No mission or storage failure
		 */
		events::send(events::ID("mission_invalid_mission_state"), events::Log::Error, "Invalid mission state");

		/* write modified state only if changed */
		success = _dataman_client.writeSync(DM_KEY_MISSION_STATE, 0, reinterpret_cast<uint8_t *>(&mission_state),
						    sizeof(mission_s));

		if (!success) {

			PX4_ERR("Can't save mission state");
		}
	}
}
