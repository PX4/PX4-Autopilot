/****************************************************************************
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
 * @file mission_base.cpp
 *
 * Mission base mode class that can be used for modes interacting with a mission.
 *
 */

#include <cmath>

#include "mission_base.h"

#include "mission_item_utils.h"
#include "px4_platform_common/defines.h"

#include "navigator.h"

#include <uORB/topics/wind.h>

MissionBase::MissionBase(Navigator *navigator, int32_t dataman_cache_size_signed, uint8_t navigator_state_id) :
	MissionBlock(navigator, navigator_state_id),
	ModuleParams(navigator),
	_dataman_cache_size_signed(dataman_cache_size_signed),
	_dataman_cache("mission_dm_cache_miss", abs(dataman_cache_size_signed))
{
	// Reset _mission here, and listen on changes on the uorb topic instead of initialize from dataman.
	_mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_0;
	_mission.fence_dataman_id = DM_KEY_FENCE_POINTS_0;
	_mission.safepoint_dataman_id = DM_KEY_SAFE_POINTS_0;
	_mission.count = 0;
	_mission.current_seq = 0;
	_mission.land_start_index = -1;
	_mission.land_index = -1;
	_mission.mission_id = 0;
	_mission.geofence_id = 0;
	_mission.safe_points_id = 0;

	_mission_pub.advertise();
}

void
MissionBase::updateDatamanCache()
{
	if ((_mission.count > 0) && (_mission.current_seq != _load_mission_index)) {

		const int32_t start_index = math::constrain(_mission.current_seq, int32_t{0}, int32_t(_mission.count) - 1);
		const int32_t end_index = math::constrain(start_index + _dataman_cache_size_signed, int32_t{0},
					  int32_t(_mission.count) - 1);

		for (int32_t index = start_index; index != end_index; index += math::signNoZero(_dataman_cache_size_signed)) {

			_dataman_cache.load(static_cast<dm_item_t>(_mission.mission_dataman_id), index);
		}

		_load_mission_index = _mission.current_seq;
	}

	_dataman_cache.update();
}

void MissionBase::updateMavlinkMission()
{
	if (!_mission_sub.updated()) {
		return;
	}

	mission_s new_mission;
	_mission_sub.update(&new_mission);

	if (new_mission.current_seq < 0) {
		new_mission.current_seq = math::constrain(_mission.current_seq, int32_t{0},
					  static_cast<int32_t>(new_mission.count) - 1);
	}

	const bool mission_items_changed = (new_mission.mission_id != _mission.mission_id) || (new_mission.count != _mission.count);
	const bool geofence_changed = (new_mission.geofence_id != _mission.geofence_id);
	const bool mission_data_changed = mission_items_changed
					  || (new_mission.mission_dataman_id != _mission.mission_dataman_id)
					  || (new_mission.current_seq != _mission.current_seq);
	_mission = new_mission;

	if (mission_items_changed) {
		_dataman_cache.invalidate();
		_load_mission_index = -1;

		// New contents replace any pending check request.
		_mission_check_state = MissionCheckState::Unchecked;
		check_mission_valid();

	} else if (geofence_changed && _mission_check_state == MissionCheckState::Complete) {
		// Recheck against the new fence. A deferred check stays forced.
		_mission_check_state = MissionCheckState::Unchecked;
	}

	/* Relevant mission items updated externally*/
	if (mission_data_changed) {
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
		// A replacement mission or an external sequence change invalidates the join and the flown jump edge.
		resetJoinRouteState();
		_active_jump_anchor = {};
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

		if (missionItemsActive()) {
			_mission_has_been_activated = true;
			_navigator->reset_triplets();
			update_mission();
			set_mission_items();

		} else if (mission_items_changed) {
			_mission_has_been_activated = false;
		}

		_is_current_planned_mission_item_valid = _mission.current_seq >= 0 && _mission.current_seq < _mission.count;

		// reset as when we update mission we don't want to proceed at previous index
		_inactivation_index = -1;
	}
}

void MissionBase::updateMissionInputs()
{
	_land_detected_sub.update();
	_vehicle_status_sub.update();
	_global_pos_sub.update();

	parameters_update();

	updateMavlinkMission();

	/* Check the mission */
	if (_mission_check_state != MissionCheckState::Complete) {
		check_mission_valid();
	}
}

void
MissionBase::on_inactive()
{
	updateMissionInputs();

	if (_vehicle_status_sub.get().arming_state != vehicle_status_s::ARMING_STATE_ARMED) {
		_system_disarmed_while_inactive = true;
	}
}

void
MissionBase::on_inactivation()
{
	_navigator->disable_camera_trigger();

	_navigator->stop_capturing_images();

	if (!_navigator->get_land_detected()->landed) {
		_navigator->activate_set_gimbal_neutral_timer(hrt_absolute_time());
	}

	if (_navigator->get_precland()->is_activated()) {
		_navigator->get_precland()->on_inactivation();
	}

	/* reset so current mission item gets restarted if mission was paused */
	_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	// A pause drops a pending join: the next activation plans a new one.
	resetJoinRouteState();
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	/* reset so MISSION_ITEM_REACHED isn't published */
	_navigator->get_mission_result()->seq_reached = -1;

	_mission_type = MissionType::MISSION_TYPE_NONE;

	_inactivation_index = _mission.current_seq;
}

void
MissionBase::on_activation()
{
	// reset triplets, modes should be explicit about which fields they want to set
	_navigator->reset_triplets();

	/* reset the current mission to the start sequence if needed.*/
	checkMissionRestart();

	_mission_has_been_activated = true;
	_system_disarmed_while_inactive = false;

	update_mission();

	// reset the cache and fill it with the items up to the previous item. The cache contains
	// commands that are valid for the whole mission, not just a single waypoint.
	if (_mission.current_seq > 0) {
		resetItemCache();
		updateCachedItemsUpToIndex(_mission.current_seq - 1);
	}

	int32_t resume_index = _inactivation_index > 0 ? _inactivation_index : 0;

	bool resume_mission_on_previous = false;

	// The Return types share this activation but have no images to protect
	if (_inactivation_index > 0 && cameraWasTriggering()
	    && getNavigatorStateId() == vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION) {
		size_t num_found_items{0U};
		getPreviousPositionItems(_inactivation_index, &resume_index, num_found_items, 1U);

		if (num_found_items == 1U) {
			// The mission we are resuming had camera triggering enabled. In order to not lose any images
			// we restart the mission at the previous position item.
			// We will replay the cached commands once we reach the previous position item and have yaw aligned.
			setMissionIndex(resume_index);

			_align_heading_necessary = true;
			resume_mission_on_previous = true;
		}
	}

	if (!resume_mission_on_previous) {
		// Only replay speed changes immediately if we are not resuming the mission at the previous position item.
		// Otherwise it must be handled in the on_active() method once we reach the previous position item.
		replayCachedSpeedChangeItems();
	}

	checkClimbRequired(_mission.current_seq);
	set_mission_items();

	_mission_activation_index = _mission.current_seq;
	_inactivation_index = -1; // reset

	// reset cruise speed
	_navigator->reset_cruising_speed();
}

void
MissionBase::on_active()
{
	_land_detected_sub.update();
	_vehicle_status_sub.update();
	_global_pos_sub.update();

	parameters_update();

	updateMavlinkMission();
	updateDatamanCache();
	updateMissionAltAfterHomeChanged();

	/* Check the mission */
	if (_mission_check_state != MissionCheckState::Complete) {
		check_mission_valid();

		if (_mission_check_state == MissionCheckState::Complete) {
			update_mission();
			set_mission_items();
		}
	}

	// check if heading alignment is necessary, and add it to the current mission item if necessary
	if (_align_heading_necessary && is_mission_item_reached_or_completed()) {

		// add yaw alignment requirement on the current mission item
		int32_t next_mission_item_index;
		size_t num_found_items{0U};
		getNextPositionItems(_mission.current_seq + 1, &next_mission_item_index, num_found_items, 1U);

		if (num_found_items == 1U && !PX4_ISFINITE(_mission_item.yaw)) {
			mission_item_s next_position_mission_item;
			const bool success = loadMissionItemFromCache(next_mission_item_index, next_position_mission_item);

			if (success) {
				_mission_item.yaw = matrix::wrap_pi(get_bearing_to_next_waypoint(_mission_item.lat, _mission_item.lon,
								    next_position_mission_item.lat, next_position_mission_item.lon));
				_mission_item.force_heading = true; // note: doesn't have effect in fixed-wing mode
			}
		}

		mission_item_to_position_setpoint(_mission_item, &_navigator->get_position_setpoint_triplet()->current);

		reset_mission_item_reached();

		_navigator->set_position_setpoint_triplet_updated();
		_align_heading_necessary = false;
	}

	// Replay camera mode commands immediately upon mission resume
	replayCachedCameraModeItems();

	// Replay cached gimbal commands immediately upon mission resume, but only after the vehicle has reached the final target altitude
	if (_work_item_type != WorkItemType::WORK_ITEM_TYPE_CLIMB) {
		replayCachedGimbalItems();
	}

	// Replay cached trigger and deferred speed commands after reaching the mission's resume waypoint.
	if (_mission.current_seq > _mission_activation_index) {
		if (cameraWasTriggering()) {
			replayCachedTriggerItems();
		}

		// Replaying clears the cached command, so subsequent cycles have nothing to repeat.
		replayCachedSpeedChangeItems();
	}

	/* lets check if we reached the current mission item */
	if (_mission_type != MissionType::MISSION_TYPE_NONE && is_mission_item_reached_or_completed()) {
		onMissionItemReached();
	}

	/* see if we need to update the current yaw heading */
	if (!_param_mis_mnt_yaw_ctl.get()
	    && (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING)
	    && (_navigator->get_vroi().mode != vehicle_roi_s::ROI_NONE)
	    && !(_mission_item.nav_cmd == NAV_CMD_TAKEOFF
		 || _mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF
		 || _mission_item.nav_cmd == NAV_CMD_DO_VTOL_TRANSITION
		 || _mission_item.nav_cmd == NAV_CMD_LAND
		 || _mission_item.nav_cmd == NAV_CMD_VTOL_LAND
		 || _work_item_type == WorkItemType::WORK_ITEM_TYPE_ALIGN_TO_LAND
		 || _work_item_type == WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING)) {
		// Mount control is disabled If the vehicle is in ROI-mode, the vehicle
		// needs to rotate such that ROI is in the field of view.
		// ROI only makes sense for multicopters.
		heading_sp_update();
	}

	// TODO: Add vtol heading update method if required.
	// Question: Why does vtol ever have to update heading?

	/* check if landing needs to be aborted */
	if ((_mission_item.nav_cmd == NAV_CMD_LAND)
	    && (_navigator->abort_landing())) {

		do_abort_landing();
	}

	if (_work_item_type == WorkItemType::WORK_ITEM_TYPE_PRECISION_LAND) {
		_navigator->get_precland()->on_active();

	} else if (_navigator->get_precland()->is_activated()) {
		_navigator->get_precland()->on_inactivation();
	}

	updateAltToAvoidTerrainCollisionAndRepublishTriplet(_mission_item);
}

bool
MissionBase::isLanding()
{
	// Holding for a join or flying to its branch-in point is not landing, even if the current item is in the landing
	// sequence, so Return can still take over.
	if (!joiningRoute() && hasMissionLandStart() && (_mission.current_seq > _mission.land_start_index)
	    && (_mission.current_seq <= _mission.land_index)) {
		static constexpr size_t max_num_next_items{1u};
		int32_t next_mission_items_index[max_num_next_items];
		size_t num_found_items;

		getNextPositionItems(_mission.land_start_index + 1, next_mission_items_index, num_found_items, max_num_next_items);

		// vehicle is currently landing if
		//  mission valid, still flying, and in the landing portion of mission (past land start marker)
		bool on_landing_stage = (num_found_items > 0U) &&  _mission.current_seq > next_mission_items_index[0U];

		// special case: if the land start index is at a LOITER_TO_ALT WP, then we're in the landing sequence already when the
		// distance to the WP is below the loiter radius + acceptance.
		if ((num_found_items > 0U) && _mission.current_seq == next_mission_items_index[0U]
		    && _mission_item.nav_cmd == NAV_CMD_LOITER_TO_ALT) {
			const float d_current = get_distance_to_next_waypoint(_mission_item.lat, _mission_item.lon,
						_navigator->get_global_position()->lat, _navigator->get_global_position()->lon);

			// consider mission_item.loiter_radius invalid if NAN or 0, use default value in this case.
			const float mission_item_loiter_radius_abs = (PX4_ISFINITE(_mission_item.loiter_radius)
					&& fabsf(_mission_item.loiter_radius) > FLT_EPSILON) ? fabsf(_mission_item.loiter_radius) :
					_navigator->get_default_loiter_rad();

			on_landing_stage = d_current <= (_navigator->get_acceptance_radius() + mission_item_loiter_radius_abs);
		}

		return _navigator->get_mission_result()->valid && on_landing_stage;

	} else {
		return false;
	}
}

void MissionBase::update_mission()
{
	if (_mission.count == 0u || !_is_current_planned_mission_item_valid || !isMissionValid() || !canStartMission()) {
		if (_land_detected_sub.get().landed) {
			/* landed, refusing to take off without a mission */
			mavlink_log_critical(_navigator->get_mavlink_log_pub(), "No valid mission available, refusing takeoff\t");
			events::send(events::ID("mission_not_valid_refuse"), {events::Log::Error, events::LogInternal::Disabled},
				     "No valid mission available, refusing takeoff");

		} else {
			mavlink_log_critical(_navigator->get_mavlink_log_pub(), "No valid mission available, loitering\t");
			events::send(events::ID("mission_not_valid_loiter"), {events::Log::Error, events::LogInternal::Disabled},
				     "No valid mission available, loitering");
		}

		_mission_type = MissionType::MISSION_TYPE_NONE;

	} else {
		if (_mission_type == MissionType::MISSION_TYPE_NONE) {
			mavlink_log_info(_navigator->get_mavlink_log_pub(), "Executing Mission\t");
			events::send(events::ID("mission_execute"), events::Log::Info, "Executing Mission");
		}

		_mission_type = MissionType::MISSION_TYPE_MISSION;
	}

	/* Reset vehicle_roi
	 * Missions that do not explicitly configure ROI would not override
	 * an existing ROI setting from previous missions */
	_navigator->reset_vroi();

	if (_navigator->get_mission_result()->valid) {
		/* re-issue the climb ticket on cursor change while in takeoff phase */
		if (_land_detected_sub.get().landed || _work_item_type == WorkItemType::WORK_ITEM_TYPE_CLIMB) {
			checkClimbRequired(_mission.current_seq);
		}

		/* reset work item if new mission has been accepted */
		_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;

		/* reset mission failure if we have an updated valid mission */
		_navigator->get_mission_result()->failure = false;

		/* reset sequence info as well */
		_navigator->get_mission_result()->seq_reached = -1;
		_navigator->get_mission_result()->seq_total = _mission.count;
	}

	// we start from the first item so can reset the cache
	if (_mission.current_seq == 0) {
		resetItemCache();
	}

	set_mission_result();
}

void
MissionBase::advance_mission()
{
	/* do not advance mission item if we're processing sub mission work items */
	if (_work_item_type != WorkItemType::WORK_ITEM_TYPE_DEFAULT) {
		return;
	}

	if (_mission_type == MissionType::MISSION_TYPE_MISSION) {
		_is_current_planned_mission_item_valid = setNextMissionItem();

		if (!_is_current_planned_mission_item_valid) {
			// Mission ended
			if (_land_detected_sub.get().landed) {
				reportMissionFinishedLanded();

			} else {
				/* https://en.wikipedia.org/wiki/Loiter_(aeronautics) */
				mavlink_log_info(_navigator->get_mavlink_log_pub(), "Mission finished, loitering\t");

				events::send(events::ID("mission_finished_loiter"), events::Log::Info, "Mission finished, loitering");
			}

			// Reset jump counter if the mission was completed
			if ((_mission.current_seq + 1) == _mission.count) {
				resetMissionJumpCounter();
			}
		}
	}
}

void
MissionBase::set_mission_items()
{
	bool set_end_of_mission{false};

	if (_is_current_planned_mission_item_valid && _mission_type == MissionType::MISSION_TYPE_MISSION && isMissionValid()) {
		/* By default set the mission item to the current planned mission item. Depending on request, it can be altered. */
		if (loadCurrentMissionItem()) {
			/* force vtol land */
			if (_navigator->force_vtol() && _mission_item.nav_cmd == NAV_CMD_LAND) {
				_mission_item.nav_cmd = NAV_CMD_VTOL_LAND;
			}

			setActiveMissionItems();

		} else {
			set_end_of_mission = true;
		}

	} else {
		set_end_of_mission = true;
	}

	if (set_end_of_mission) {
		setEndOfMissionItems();
		_navigator->mode_completed(getNavigatorStateId());
	}
}

void MissionBase::updatePreviousSetpointIfChanged(const position_setpoint_s &old_current, bool joining_route)
{
	position_setpoint_triplet_s *triplet = _navigator->get_position_setpoint_triplet();

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

	if (joining_route && (isFixedWing() || _navigator->get_vstatus()->in_transition_to_fw)) {
		// The first route item can be at the branch-in point, for example at a route corner. Keep the line to it: a vehicle
		// that passed beside the point would otherwise turn back to it.
		static constexpr float kSamePointM = 1.f;
		const bool same_point = get_distance_to_next_waypoint(old_current.lat, old_current.lon, triplet->current.lat,
					triplet->current.lon) < kSamePointM;

		if (!same_point) {
			triplet->previous = old_current;
		}

		if (!triplet->previous.valid) {
			// Follow the line to the branch-in point that was checked against the geofence. Without it, a vehicle that
			// turns wide can keep circling around a point close beside it.
			const vehicle_global_position_s &position = *_navigator->get_global_position();
			triplet->previous.lat = position.lat;
			triplet->previous.lon = position.lon;
			set_setpoint_altitude_amsl(triplet->previous, position.alt);
			triplet->previous.type = position_setpoint_s::SETPOINT_TYPE_POSITION;
			triplet->previous.valid = true;
		}

		return;
	}

#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	// Keep the landing approach's previous setpoint as we leave either of these work items.
	if ((_work_item_type != WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND) &&
	    (_work_item_type != WorkItemType::WORK_ITEM_TYPE_ALIGN_TO_LAND) &&
	    !position_setpoint_equal(&triplet->current, &old_current)) {
		triplet->previous = old_current;
	}
}

void MissionBase::activateWorkItem(WorkItemType work_item_type)
{
	issue_command(_mission_item);
	_work_item_type = work_item_type;
	reset_mission_item_reached();

	if (_mission_type == MissionType::MISSION_TYPE_MISSION) {
		set_mission_result();
	}

	publish_navigator_mission_item();
	_navigator->set_position_setpoint_triplet_updated();
}

bool MissionBase::loadCurrentMissionItem()
{
	// _mission.current_seq may point directly at a DO_JUMP item: it can be set verbatim by an
	// external MISSION_SET_CURRENT (which does no jump resolution), or returned by a jump
	// resolution that gave up. A DO_JUMP is not an executable current item, so resolve it to the
	// next non-jump item here. We follow the jump to its target but do NOT consume a repetition
	// (write_jumps == false), since a set-current is an out-of-band action, not a normal traversal.
	// For an already-resolved (non-jump) current item this is a no-op.
	int32_t resolved_index = _mission.current_seq;
	mission_item_s resolved_item;

	const bool success = getNonJumpItem(resolved_index, resolved_item, MissionTraversalType::FollowMissionControlFlow,
					    /*write_jumps*/ false, /*mission_direction_backward*/ false) == PX4_OK;

	if (!success) {
		mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Mission item could not be set.\t");
		events::send(events::ID("mission_item_set_failed"), events::Log::Error,
			     "Mission item could not be set");
		return false;
	}

	// Persist the resolved index (republishes the mission topic only if it actually changed).
	setMissionIndex(resolved_index);
	_mission_item = resolved_item;

	return true;
}

void MissionBase::setEndOfMissionItems(bool mark_mission_finished)
{
	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();

	if (_land_detected_sub.get().landed) {
		_mission_item.nav_cmd = NAV_CMD_IDLE;

	} else {
		if (pos_sp_triplet->current.valid &&
		    (pos_sp_triplet->current.type == position_setpoint_s::SETPOINT_TYPE_LOITER ||
		     pos_sp_triplet->current.type == position_setpoint_s::SETPOINT_TYPE_POSITION)) {
			setLoiterItemFromCurrentPositionSetpoint(_mission_item, pos_sp_triplet->current);

		} else {
			setLoiterItemFromCurrentPosition(_mission_item);
		}
	}

	/* update position setpoint triplet  */
	pos_sp_triplet->previous.valid = false;
	mission_item_to_position_setpoint(_mission_item, &pos_sp_triplet->current);
	pos_sp_triplet->next.valid = false;

	if (mark_mission_finished) {
		_navigator->get_mission_result()->finished = true;
		_navigator->set_mission_result_updated();
	}

	publish_navigator_mission_item(); // for logging
	_navigator->set_position_setpoint_triplet_updated();

	_mission_type = MissionType::MISSION_TYPE_NONE;
}

void MissionBase::reportMissionFinishedLanded()
{
	mavlink_log_info(_navigator->get_mavlink_log_pub(), "Mission finished, landed\t");
	events::send(events::ID("mission_finished"), events::Log::Info, "Mission finished, landed");
}

void
MissionBase::set_mission_item_reached()
{
	_navigator->get_mission_result()->seq_reached = _mission.current_seq;
	_navigator->set_mission_result_updated();

	reset_mission_item_reached();
}

void MissionBase::onMissionItemReached()
{
	bool report_reached = _work_item_type != WorkItemType::WORK_ITEM_TYPE_CLIMB;
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	// The current item is only reached after the steps of a join.
	report_reached &= !_route_join_position.valid();
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE
	finishReachedItem(report_reached);
}

void MissionBase::finishReachedItem(bool report_reached)
{
	if (report_reached) {
		set_mission_item_reached();
	}

	if (_mission_item.autocontinue) {
		advance_mission();
		set_mission_items();
	}
}

void
MissionBase::set_mission_result()
{
	_navigator->get_mission_result()->finished = false;
	_navigator->get_mission_result()->seq_current = _mission.current_seq > 0 ? _mission.current_seq : 0;

	_navigator->set_mission_result_updated();
}

bool MissionBase::do_need_move_to_item()
{
	float d_current = get_distance_to_next_waypoint(_mission_item.lat, _mission_item.lon,
			  _global_pos_sub.get().lat, _global_pos_sub.get().lon);

	return d_current > _navigator->get_acceptance_radius();
}

bool MissionBase::do_need_move_to_takeoff()
{
	if (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
	    && _mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF) {

		float d_current = get_distance_to_next_waypoint(_mission_item.lat, _mission_item.lon,
				  _global_pos_sub.get().lat, _global_pos_sub.get().lon);

		return d_current > _navigator->get_acceptance_radius();
	}

	return false;
}

void MissionBase::handleLanding(WorkItemType &new_work_item_type, mission_item_s next_mission_items[],
				size_t &num_found_items)
{
	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();

	bool needs_to_land = !_land_detected_sub.get().landed &&
			     ((_mission_item.nav_cmd == NAV_CMD_VTOL_LAND)
			      || (_mission_item.nav_cmd == NAV_CMD_LAND));

	bool needs_vtol_landing = _vehicle_status_sub.get().is_vtol &&
				  (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) &&
				  (_mission_item.nav_cmd == NAV_CMD_VTOL_LAND) &&
				  !_land_detected_sub.get().landed;

	// Start the approach on entry to the landing item, after an inserted climb, or after Return's branch-off, circle or wait.
	// Outside the landing site's acceptance radius, MOVE_TO_LAND flies the multicopter level to a point above the site.
	const bool starts_landing = _work_item_type == WorkItemType::WORK_ITEM_TYPE_DEFAULT
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
				    || _work_item_type == WorkItemType::WORK_ITEM_TYPE_BRANCH_OFF
				    || _work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LOITER
				    || _work_item_type == WorkItemType::WORK_ITEM_TYPE_LAND_DELAY
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE
				    || _work_item_type == WorkItemType::WORK_ITEM_TYPE_CLIMB;

	// The steps before the descent keep the altitude of the position setpoint or of the climb just reached:
	// a loiter climb counts as reached within the altitude acceptance radius, below its target.
	float altitude = _global_pos_sub.get().alt;

	if (pos_sp_triplet->current.valid
	    && (pos_sp_triplet->current.type == position_setpoint_s::SETPOINT_TYPE_POSITION
		|| _work_item_type == WorkItemType::WORK_ITEM_TYPE_CLIMB)) {
		altitude = get_setpoint_altitude_amsl(pos_sp_triplet->current);
	}

	/* move to land wp as fixed wing */
	if (needs_vtol_landing) {
		if (starts_landing) {

			new_work_item_type = WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND;

			/* use current mission item as next position item */
			num_found_items = 1u;
			next_mission_items[0u] = _mission_item;

			_mission_item.altitude = altitude;
			_mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL;
			_mission_item.nav_cmd = NAV_CMD_WAYPOINT;
			_mission_item.autocontinue = true;
			_mission_item.time_inside = 0.0f;
			_mission_item.vtol_back_transition = true;
			_mission_item.yaw = NAN;

			_navigator->reset_position_setpoint(pos_sp_triplet->previous);
		}

		/* transition to MC */
		if (_work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND) {

			set_vtol_transition_item(&_mission_item, vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC);

			new_work_item_type = WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND_AFTER_TRANSITION;
		}

	} else if (needs_to_land) {
		/* move to landing waypoint before descent if necessary */
		if ((_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) &&
		    do_need_move_to_item() &&
		    (starts_landing || _work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND_AFTER_TRANSITION)) {

			new_work_item_type = WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND;

			/* use current mission item as next position item */
			num_found_items = 1u;
			next_mission_items[0u] = _mission_item; // contains NAV_CMD_LAND

			/*
				* Ignoring waypoint altitude:
				* Set altitude to the same as we have now to prevent descending too fast into
				* the ground. Actual landing will descend anyway until it touches down.
				* XXX: We might want to change that at some point if it is clear to the user
				* what the altitude means on this waypoint type.
				*/
			_mission_item.altitude = altitude;
			_mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL;
			_mission_item.nav_cmd = NAV_CMD_WAYPOINT;
			_mission_item.autocontinue = true;
			_mission_item.yaw = NAN;

			// have to reset here because these field were used in set_vtol_transition_item
			_mission_item.time_inside = 0.f;
			_mission_item.acceptance_radius = _navigator->get_acceptance_radius();

			// make previous setpoint invalid, such that there will be no prev-current line following.
			// if the vehicle drifted off the path during back-transition it should just go straight to the landing point
			_navigator->reset_position_setpoint(pos_sp_triplet->previous);

			_navigator->activate_set_gimbal_neutral_timer(hrt_absolute_time());

		} else if ((_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) &&
			   !do_need_move_to_item() &&
			   PX4_ISFINITE(_mission_item.yaw) && (_mission_item.land_precision == 0) &&
			   (starts_landing ||
			    _work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND ||
			    _work_item_type == WorkItemType::WORK_ITEM_TYPE_MOVE_TO_LAND_AFTER_TRANSITION)) {

			new_work_item_type = WorkItemType::WORK_ITEM_TYPE_ALIGN_TO_LAND;

			num_found_items = 1u;
			next_mission_items[0u] = _mission_item; // contains NAV_CMD_LAND

			_mission_item.altitude = altitude;
			_mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL;
			_mission_item.nav_cmd = NAV_CMD_WAYPOINT;
			_mission_item.autocontinue = true;

			// have to reset here because these field were used in set_vtol_transition_item
			_mission_item.time_inside = 0.f;
			_mission_item.acceptance_radius = _navigator->get_acceptance_radius();

			// make previous setpoint invalid, such that there will be no prev-current line following.
			// if the vehicle drifted off the path during back-transition it should just go straight to the landing point
			_navigator->reset_position_setpoint(pos_sp_triplet->previous);

			_navigator->activate_set_gimbal_neutral_timer(hrt_absolute_time());

		} else {

			if (_mission_item.land_precision > 0 && _mission_item.land_precision < 3) {
				new_work_item_type = WorkItemType::WORK_ITEM_TYPE_PRECISION_LAND;

				startPrecLand();
			}
		}
	}
}

void MissionBase::handleVtolTransition(WorkItemType &new_work_item_type, mission_item_s next_mission_items[],
				       size_t &num_found_items)
{
	position_setpoint_triplet_s *pos_sp_triplet = _navigator->get_position_setpoint_triplet();

	// A VTOL takeoff turns towards its own waypoint, a DO_VTOL_TRANSITION item towards the next one.
	// Once turned, the work item is ALIGN_HEADING and the reloaded item sends the transition.
	const bool vtol_takeoff = _mission_item.nav_cmd == NAV_CMD_VTOL_TAKEOFF;

	if (_work_item_type != WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING) {
		/* turn towards the waypoint before MC to FW transition, unless it is skipped after a quadchute */
		if (_vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
		    && !_land_detected_sub.get().landed
		    && (vtol_takeoff || num_found_items > 0u)
		    && !_navigator->front_transition_inhibited()) {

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

				/* hold position and align heading towards the next waypoint */
				mission_item_to_position_setpoint(_mission_item, &pos_sp_triplet->current);
			}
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
			pos_sp_triplet->previous = pos_sp_triplet->current;
		}

		// keep current setpoints (FW position controller generates wp to track during transition)
		pos_sp_triplet->current.type = position_setpoint_s::SETPOINT_TYPE_POSITION;
	}
}

bool MissionBase::position_setpoint_equal(const position_setpoint_s *p1, const position_setpoint_s *p2) const
{
	return ((p1->valid == p2->valid) &&
		(p1->type == p2->type) &&
		(fabsf(p1->vx - p2->vx) < FLT_EPSILON) &&
		(fabsf(p1->vy - p2->vy) < FLT_EPSILON) &&
		(fabsf(p1->vz - p2->vz) < FLT_EPSILON) &&
		(fabs(p1->lat - p2->lat) < DBL_EPSILON) &&
		(fabs(p1->lon - p2->lon) < DBL_EPSILON) &&
		(fabsf(p1->alt - p2->alt) < FLT_EPSILON) &&
		(p1->alt_ref == p2->alt_ref) &&
		((fabsf(p1->yaw - p2->yaw) < FLT_EPSILON) || (!PX4_ISFINITE(p1->yaw) && !PX4_ISFINITE(p2->yaw))) &&
		(fabsf(p1->loiter_radius - p2->loiter_radius) < FLT_EPSILON) &&
		(p1->loiter_direction_counter_clockwise == p2->loiter_direction_counter_clockwise) &&
		(fabsf(p1->acceptance_radius - p2->acceptance_radius) < FLT_EPSILON) &&
		(fabsf(p1->cruising_speed - p2->cruising_speed) < FLT_EPSILON) &&
		((fabsf(p1->cruising_throttle - p2->cruising_throttle) < FLT_EPSILON) || (!PX4_ISFINITE(p1->cruising_throttle)
				&& !PX4_ISFINITE(p2->cruising_throttle))));

}

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
void MissionBase::holdForRoute()
{
	if (isFixedWing()) {
		setLoiterItemFromCurrentPosition(_mission_item);

	} else {
		setLoiterItemFromCurrentPositionWithBraking(&_mission_item);
	}

	// The current altitude, without Hold mode's climb to at least NAV_MIN_LTR_ALT above Home.
	_mission_item.altitude = _navigator->get_global_position()->alt;
	mission_item_to_position_setpoint(_mission_item, &_navigator->get_position_setpoint_triplet()->current);
	_navigator->set_position_setpoint_triplet_updated();
}

bool MissionBase::isFixedWing() const
{
	return _navigator->get_vstatus()->vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
}

void MissionBase::fillRouteRequest(mission_route::MissionResumeRequest &request) const
{
	const vehicle_global_position_s &global_position = *_navigator->get_global_position();
	const vehicle_local_position_s &local_position = *_navigator->get_local_position();
	const home_position_s &home_position = *_navigator->get_home_position();

	request.vehicle_position = {global_position.lat, global_position.lon, global_position.alt};
	request.home_altitude_amsl = home_position.valid_alt ? home_position.alt : NAN;
	request.acceptance_radius_m = _navigator->get_acceptance_radius();
	request.is_fixed_wing = isFixedWing();
	request.is_vtol = _navigator->get_vstatus()->is_vtol;
	request.in_transition_to_fw = _navigator->get_vstatus()->in_transition_to_fw;
	request.projection_search_distance_m = request.is_fixed_wing ? _param_mis_fw_seg_dist.get()
					       : _param_mis_mc_seg_dist.get();
	request.fw_u_turn_penalty_m = _param_mis_fw_uturn_pen.get();
	request.loiter_radius_m = _navigator->get_default_loiter_rad();
	request.fw_roll_limit_rad = _navigator->get_fw_roll_limit();
	request.u_turn_in_hover = _param_mis_uturn_type.get() == 1;

	if (local_position.v_xy_valid) {
		request.velocity_ne_m_s = {local_position.vx, local_position.vy};

		const float speed_squared = request.velocity_ne_m_s.norm_squared();
		const float deceleration = _navigator->get_vtol_back_trans_deceleration();
		request.braking_distance_m = deceleration > FLT_EPSILON ? speed_squared / (2.f * deceleration) : 0.f;
	}

	// On a circle, or on its first lap, which is wide at high speed: 264 m from the centre at 29 m/s with a radius of 150 m.
	static constexpr float kFirstLapFactor = 2.f;
	const position_setpoint_s &setpoint = _navigator->get_position_setpoint_triplet()->current;
	const float near_circle_m = kFirstLapFactor * setpoint.loiter_radius;

	if (request.is_fixed_wing && setpoint.valid && setpoint.type == position_setpoint_s::SETPOINT_TYPE_LOITER
	    && setpoint.loiter_pattern == position_setpoint_s::LOITER_TYPE_ORBIT
	    && get_distance_to_next_waypoint(setpoint.lat, setpoint.lon, global_position.lat, global_position.lon) < near_circle_m) {
		const float radius_m = setpoint.loiter_direction_counter_clockwise ? -setpoint.loiter_radius : setpoint.loiter_radius;
		request.current_circle = {mission_route::UTurnType::kCircle, {setpoint.lat, setpoint.lon, global_position.alt}, radius_m};
	}

	const uORB::SubscriptionData<wind_s> wind_sub{ORB_ID(wind)};

	if (wind_sub.get().timestamp != 0) {
		request.wind_ne_m_s = {wind_sub.get().windspeed_north, wind_sub.get().windspeed_east};
	}
}

void MissionBase::resetJoinRouteState()
{
	_route_join_position = {};
	_route_join_transition = mission_route::VtolTransitionAction::kNone;
	_route_u_turn = {};

	if (_work_item_type == WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE
	    || _work_item_type == WorkItemType::WORK_ITEM_TYPE_ROUTE_TRANSITION) {
		_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;
	}
}

void MissionBase::handleJoinRoute(WorkItemType &new_work_item_type, mission_item_s next_mission_items[],
				  size_t &num_found_items)
{
	// The steps of a join are work items: JOIN_ROUTE to the branch-in point, then ROUTE_TRANSITION if a transition is planned there.
	// Other handlers can put CLIMB before the first and ALIGN_HEADING before the second. Each call sets the step after _work_item_type.
	if (!_route_join_position.valid()) {
		return;
	}

	// A planned U-turn comes before JOIN_ROUTE. In hover it can include the front transition: ROUTE_TRANSITION then comes before
	// JOIN_ROUTE, not after it.
	if (_route_u_turn.type != mission_route::UTurnType::kNone) {
		if (handleUTurn(new_work_item_type, next_mission_items, num_found_items)) {
			return;
		}

		if (_work_item_type == WorkItemType::WORK_ITEM_TYPE_ROUTE_TRANSITION) {
			// Any altitude will do at the branch-in point, as after a planned transition. Example: the vehicle flew past the point and
			// climbed 20 m meanwhile. It flies on along the route, and does not turn back to descend.
			_route_join_position.alt = _navigator->get_global_position()->alt;
			_route_join_transition = mission_route::VtolTransitionAction::kNone;
		}

		// The turn is over: the branch-in point comes next.
		_route_u_turn = {};
		_work_item_type = WorkItemType::WORK_ITEM_TYPE_DEFAULT;
	}

	const bool at_branch_in = _work_item_type == WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE
				  || _work_item_type == WorkItemType::WORK_ITEM_TYPE_ALIGN_HEADING;

	// Reloaded after the last step of the join: fly the item as a fresh one.
	if ((at_branch_in && _route_join_transition == mission_route::VtolTransitionAction::kNone)
	    || _work_item_type == WorkItemType::WORK_ITEM_TYPE_ROUTE_TRANSITION) {
		resetJoinRouteState();
		return;
	}

	const bool front_transition = _route_join_transition == mission_route::VtolTransitionAction::kFrontTransition;

	if (at_branch_in) {
		// Flown by handleVtolTransition(). It can set ALIGN_HEADING instead, to turn the vehicle towards the next item first.
		// After that turn, this step is set again.
		new_work_item_type = WorkItemType::WORK_ITEM_TYPE_ROUTE_TRANSITION;

		// A front transition flies straight on for about 120 m, so it goes along the route: next to a waypoint, the vehicle turns
		// towards the one after it. Example: it hovers 3 m past waypoint 6 and goes back there for a delay item, so it turns to 8.
		const bool turns_to_following_item = num_found_items > 0u
						     && get_distance_to_next_waypoint(_route_join_position.lat, _route_join_position.lon,
								     _mission_item.lat, _mission_item.lon) < _navigator->get_acceptance_radius();

		if (!turns_to_following_item) {
			num_found_items = 1u;
			next_mission_items[0u] = _mission_item;
		}

		set_vtol_transition_item(&_mission_item, front_transition ? vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW
					 : vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC);
		return;
	}

	new_work_item_type = WorkItemType::WORK_ITEM_TYPE_JOIN_ROUTE;

	// Fly the branch-in waypoint first, with the loaded item as the next one.
	num_found_items = 1u;
	next_mission_items[0u] = _mission_item;
	setWaypointMissionItem(_mission_item, _route_join_position);
	_mission_item.vtol_back_transition = _route_join_transition == mission_route::VtolTransitionAction::kBackTransition;

	if (front_transition) {
		// Stop at the point (no next item) before the turn: in sideways flight the airflow can hold the nose until
		// MIS_YAW_TMT fails the mission.
		_mission_item.acceptance_radius = kStopRadiusM;
		num_found_items = 0u;
	}
}

void MissionBase::setWaypointMissionItem(mission_item_s &mission_item, const mission_route::Position &position) const
{
	mission_item = {};
	mission_item.nav_cmd = NAV_CMD_WAYPOINT;
	mission_item.lat = position.lat;
	mission_item.lon = position.lon;
	mission_item.altitude = position.alt;
	mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL;
	mission_item.acceptance_radius = _navigator->get_acceptance_radius();
	mission_item.yaw = NAN;
	mission_item.autocontinue = true;
	mission_item.origin = navigator_mission_item_s::ORIGIN_ONBOARD;
}
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

void
MissionBase::report_do_jump_mission_changed(int index, int do_jumps_remaining)
{
	/* inform about the change */
	_navigator->get_mission_result()->item_do_jump_changed = true;
	_navigator->get_mission_result()->item_changed_index = index;
	_navigator->get_mission_result()->item_do_jump_remaining = do_jumps_remaining;

	_navigator->set_mission_result_updated();
}

void
MissionBase::checkMissionRestart()
{
	// A Return never restarts the mission. It runs this activation after picking its own start item, which can be
	// the last item, for example the land item of a mission without DO_LAND_START.
	if ((getNavigatorStateId() != vehicle_status_s::NAVIGATION_STATE_AUTO_RTL)
	    && _system_disarmed_while_inactive && _mission_has_been_activated && (_mission.count > 0U)
	    && ((_mission.current_seq + 1) == _mission.count)) {
		setMissionIndex(0);
		_inactivation_index = -1; // reset
		_is_current_planned_mission_item_valid = true;
		resetMissionJumpCounter();
		_navigator->reset_cruising_speed();
		_navigator->reset_vroi();
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
		// A restarted mission is not on a jump edge.
		_active_jump_anchor = {};
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE
	}
}

void
MissionBase::check_mission_valid(bool forced)
{
	mission_result_s &result = *_navigator->get_mission_result();
	Geofence &geofence = _navigator->get_geofence();
	const bool mission_changed = result.mission_id != _mission.mission_id;

	// A replaced mission must not inherit the previous verdict.
	if (mission_changed && result.valid) {
		result.valid = false;
		_navigator->set_mission_result_updated();
	}

	const bool fence_ready = geofence.isReadyForPathChecks();
	_geofence_status_sub.update();
	const geofence_status_s &fence_status = _geofence_status_sub.get();
	// Wait for the mission's fence: the mission topic can name a new geofence_id before Navigator starts loading it.
	// After a fence load failed for good, skip the match and let the checker reject the mission.
	const bool fence_mismatch = fence_ready && (fence_status.geofence_id != _mission.geofence_id
				    || fence_status.status != geofence_status_s::GF_STATUS_READY);

	if (geofence.isFenceUpdatePending() || fence_mismatch) {
		// Keep the last verdict and recheck once the fence is loaded: an invalid mission now
		// would make Commander treat it as missing and fail over out of Mission mode.
		// Only a forced request must run again with matching inputs.
		if (forced) {
			_mission_check_state = MissionCheckState::Deferred;
		}

		return;
	}

	if (!forced && (!_navigator->home_global_position_valid() || _navigator->get_global_position()->timestamp == 0)) {
		return;
	}

	const bool inputs_changed = mission_changed
				    || (result.geofence_id != _mission.geofence_id)
				    || (result.home_position_counter != _navigator->get_home_position()->update_count);

	// Parameter changes are not tracked, so forced and deferred checks always run.
	// A failed fence must reject a cached valid verdict even when the IDs match.
	if (forced || _mission_check_state == MissionCheckState::Deferred || inputs_changed || (!fence_ready && result.valid)) {
		result.mission_id = _mission.mission_id;
		result.geofence_id = _mission.geofence_id;
		result.home_position_counter = _navigator->get_home_position()->update_count;

		result.valid = _mission_feasibility_checker.checkMissionFeasible(_mission);
		result.seq_total = _mission.count;
		result.seq_reached = -1;
		result.failure = false;

		set_mission_result();

		// only warn if the check failed on merit
		if (!result.valid && _mission.count > 0U) {
			PX4_WARN("mission check failed");
		}
	}

	_mission_check_state = MissionCheckState::Complete;
}

void
MissionBase::heading_sp_update()
{
	struct position_setpoint_triplet_s *pos_sp_triplet =
		_navigator->get_position_setpoint_triplet();

	// Only update if current triplet is valid
	if (pos_sp_triplet->current.valid) {

		double point_from_latlon[2] = { _global_pos_sub.get().lat,
						_global_pos_sub.get().lon
					      };
		double point_to_latlon[2] = { _global_pos_sub.get().lat,
					      _global_pos_sub.get().lon
					    };
		float yaw_offset = 0.0f;

		// Depending on ROI-mode, update heading
		switch (_navigator->get_vroi().mode) {
		case vehicle_roi_s::ROI_LOCATION: {
				// ROI is a fixed location. Vehicle needs to point towards that location
				point_to_latlon[0] = _navigator->get_vroi().lat;
				point_to_latlon[1] = _navigator->get_vroi().lon;
				// No yaw offset required
				yaw_offset = 0.0f;
				break;
			}

		case vehicle_roi_s::ROI_WPNEXT: {
				// ROI is current waypoint. Vehcile needs to point towards current waypoint
				point_to_latlon[0] = pos_sp_triplet->current.lat;
				point_to_latlon[1] = pos_sp_triplet->current.lon;
				// Add the gimbal's yaw offset
				yaw_offset = _navigator->get_vroi().yaw_offset;
				break;
			}

		case vehicle_roi_s::ROI_NONE:
		case vehicle_roi_s::ROI_WPINDEX:
		case vehicle_roi_s::ROI_TARGET:
		case vehicle_roi_s::ROI_ENUM_END:
		default: {
				return;
			}
		}

		// Get desired heading and update it.
		// However, only update if distance to desired heading is
		// larger than acceptance radius to prevent excessive yawing
		float d_current = get_distance_to_next_waypoint(point_from_latlon[0],
				  point_from_latlon[1], point_to_latlon[0], point_to_latlon[1]);

		if (d_current > _navigator->get_acceptance_radius()) {
			float yaw = matrix::wrap_pi(
					    get_bearing_to_next_waypoint(point_from_latlon[0],
							    point_from_latlon[1], point_to_latlon[0],
							    point_to_latlon[1]) + yaw_offset);

			_mission_item.yaw = yaw;
			pos_sp_triplet->current.yaw = _mission_item.yaw;

		} else {
			if (!PX4_ISFINITE(pos_sp_triplet->current.yaw)) {
				_mission_item.yaw = NAN;
				pos_sp_triplet->current.yaw = _mission_item.yaw;
			}
		}

		// we set yaw directly so we can run this in parallel to the FOH update
		publish_navigator_mission_item();
		_navigator->set_position_setpoint_triplet_updated();
	}
}

void
MissionBase::do_abort_landing()
{
	// Abort FW landing, loiter above landing site in at least MIS_LND_ABRT_ALT
	if (_mission_type == MissionType::MISSION_TYPE_NONE) {
		return;
	}

	if (_mission_item.nav_cmd != NAV_CMD_LAND) {
		return;
	}

	const float alt_landing = get_absolute_altitude_for_item(_mission_item);

	// Use the landing item's per-item abort altitude (NAV_CMD_LAND param1) if specified,
	// otherwise fall back to the global MIS_LND_ABRT_ALT parameter.
	float abort_min_alt = _navigator->get_landing_abort_min_alt();

	if (PX4_ISFINITE(_mission_item.land_abort_min_alt) && _mission_item.land_abort_min_alt > FLT_EPSILON) {
		abort_min_alt = _mission_item.land_abort_min_alt;
	}

	const float alt_sp = math::max(alt_landing + abort_min_alt, _global_pos_sub.get().alt);

	// turn current landing waypoint into an indefinite loiter
	_mission_item.nav_cmd = NAV_CMD_LOITER_UNLIMITED;
	_mission_item.frame = navigator_mission_item_s::FRAME_GLOBAL;
	_mission_item.altitude = alt_sp;
	_mission_item.loiter_radius = _navigator->get_default_loiter_rad();
	_mission_item.acceptance_radius = _navigator->get_acceptance_radius();
	_mission_item.autocontinue = false;
	_mission_item.origin = navigator_mission_item_s::ORIGIN_ONBOARD;

	mission_item_to_position_setpoint(_mission_item, &_navigator->get_position_setpoint_triplet()->current);

	// XXX: this is a hack to invalidate the "next" position setpoint for the fixed-wing position controller during
	// the landing abort hold. otherwise, the "next" setpoint would still register as a "LAND" point, and trigger
	// the early landing configuration (flaps and landing airspeed) during the hold.
	_navigator->get_position_setpoint_triplet()->next.lat = (double)NAN;
	_navigator->get_position_setpoint_triplet()->next.lon = (double)NAN;
	set_setpoint_altitude_amsl(_navigator->get_position_setpoint_triplet()->next, NAN);

	publish_navigator_mission_item(); // for logging
	_navigator->set_position_setpoint_triplet_updated();

	mavlink_log_info(_navigator->get_mavlink_log_pub(), "Holding at %d m above landing waypoint.\t",
			 (int)(alt_sp - alt_landing));
	events::send<float>(events::ID("mission_holding_above_landing"), events::Log::Info,
			    "Holding at {1:.0m_v} above landing waypoint", alt_sp - alt_landing);

	// reset mission index to start of landing
	if (abortRestartsMissionLanding()) {
		if (hasMissionLandStart()) {
			_is_current_planned_mission_item_valid = true;
			setMissionIndex(_mission.land_start_index);

		} else {
			// move mission index back (landing approach point)
			_is_current_planned_mission_item_valid = (goToPreviousItem(MissionTraversalType::IgnoreDoJump) == PX4_OK);
		}
	}

	// send reposition cmd to get out of mission
	vehicle_command_s vehicle_command{};
	vehicle_command.command = vehicle_command_s::VEHICLE_CMD_DO_REPOSITION;
	vehicle_command.param1 = -1.f; // Default speed
	vehicle_command.param2 = 1.f; // Modes should switch, not setting this is unsupported
	vehicle_command.param4 = NAN;
	vehicle_command.param5 = _mission_item.lat;
	vehicle_command.param6 = _mission_item.lon;
	vehicle_command.param7 = alt_sp;
	_navigator->publish_vehicle_command(vehicle_command);
}

void MissionBase::publish_navigator_mission_item()
{
	navigator_mission_item_s navigator_mission_item{};

	navigator_mission_item.sequence_current = _mission.current_seq;
	navigator_mission_item.nav_cmd = _mission_item.nav_cmd;
	navigator_mission_item.latitude = _mission_item.lat;
	navigator_mission_item.longitude = _mission_item.lon;
	navigator_mission_item.altitude = _mission_item.altitude;

	navigator_mission_item.time_inside = get_time_inside(_mission_item);
	navigator_mission_item.acceptance_radius = _mission_item.acceptance_radius;
	navigator_mission_item.loiter_radius = _mission_item.loiter_radius;
	navigator_mission_item.yaw = _mission_item.yaw;

	navigator_mission_item.frame = _mission_item.frame;
	navigator_mission_item.origin = _mission_item.origin;

	navigator_mission_item.loiter_exit_xtrack = _mission_item.loiter_exit_xtrack;
	navigator_mission_item.force_heading = _mission_item.force_heading;
	navigator_mission_item.autocontinue = _mission_item.autocontinue;
	navigator_mission_item.vtol_back_transition = _mission_item.vtol_back_transition;

	navigator_mission_item.timestamp = hrt_absolute_time();

	_navigator_mission_item_pub.publish(navigator_mission_item);
}

bool MissionBase::isMissionValid() const
{
	bool ret_val{false};

	if (((_mission.current_seq < _mission.count) || (_mission.count == 0U && _mission.current_seq <= 0)) &&
	    (_mission.mission_dataman_id == DM_KEY_WAYPOINTS_OFFBOARD_0 ||
	     _mission.mission_dataman_id == DM_KEY_WAYPOINTS_OFFBOARD_1) &&
	    (_mission.timestamp != 0u) &&
	    (_navigator->get_mission_result()->mission_id == _mission.mission_id) &&
	    (_navigator->get_mission_result()->valid)) {
		ret_val = true;
	}

	return ret_val;
}

int MissionBase::getNonJumpItem(int32_t &mission_index, mission_item_s &mission, MissionTraversalType traversal_type,
				bool write_jumps, bool mission_direction_backward)
{
	if (mission_index >= _mission.count || mission_index < 0) {
		return PX4_ERROR;
	}

	int32_t new_mission_index{mission_index};
	mission_item_s new_mission;

	for (uint16_t jump_count = 0u; jump_count < MAX_JUMP_ITERATION; jump_count++) {
		if (new_mission_index >= _mission.count || new_mission_index < 0) {
			// Running off either end of the mission while skipping over jumps is a normal
			// outcome, for example when the last item is a DO_JUMP that has used up its
			// repeats. Report it the same way an out of range index is reported on entry
			// rather than as a storage failure.
			return PX4_ERROR;
		}

		/* read mission item from datamanager */
		bool success = loadMissionItemFromCache(new_mission_index, new_mission);

		if (!success) {
			/* not supposed to happen unless the datamanager can't access the SD card, etc. */
			mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Waypoint could not be read.\t");
			events::send<uint16_t>(events::ID("mission_failed_to_read_wp"), events::Log::Error,
					       "Waypoint {1} could not be read from storage", new_mission_index);
			return PX4_ERROR;
		}

		if (new_mission.nav_cmd == NAV_CMD_DO_JUMP) {
			if (new_mission.do_jump_mission_index >= _mission.count || new_mission.do_jump_mission_index < 0) {
				PX4_ERR("Do Jump mission index is out of bounds.");
				return PX4_ERROR;
			}

			const bool jump_active = (new_mission.do_jump_current_count < new_mission.do_jump_repeat_count)
						 && traversal_type == MissionTraversalType::FollowMissionControlFlow;
			bool follow_jump = jump_active;

			if (jump_active && write_jumps) {
				new_mission.do_jump_current_count++;

				if (writeMissionItemToCache(new_mission_index, new_mission)) {
					syncMissionRouteCacheItem(new_mission_index, new_mission);
					report_do_jump_mission_changed(new_mission_index, new_mission.do_jump_repeat_count - new_mission.do_jump_current_count);

				} else {
					/* not supposed to happen unless the datamanager can't access the dataman */
					mavlink_log_critical(_navigator->get_mavlink_log_pub(), "DO JUMP could not be saved, continuing without the jump.\t");
					events::send(events::ID("mission_failed_to_write_do_jump"), events::Log::Error,
						     "DO JUMP could not be saved, continuing without the jump");
					// The repetition cannot be counted, so following the jump would repeat it on
					// every pass over this item. Continue with the item after the jump instead.
					follow_jump = false;
				}
			}

			if (follow_jump) {
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

				// A counted repeat starts the jump edge, flown until the position item the jump leads to.
				if (write_jumps) {
					_active_jump_anchor = {new_mission_index};
				}

#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE
				new_mission_index = new_mission.do_jump_mission_index;

			} else if (mission_direction_backward) {
				new_mission_index--;

			} else {
				new_mission_index++;
			}

		} else {
			break;
		}
	}

	if (new_mission.nav_cmd == NAV_CMD_DO_JUMP) {
		// Ran out of iterations while still on a DO_JUMP (MAX_JUMP_ITERATION DO_JUMPs in a row, or the
		// loop or chain of a mission that failed its check). Report failure instead of returning an
		// unresolved jump as a valid item, which would otherwise be loaded as the current mission item.
		PX4_ERR("Do Jump could not be resolved within %u iterations.", MAX_JUMP_ITERATION);
		return PX4_ERROR;
	}

	mission_index = new_mission_index;
	mission = new_mission;

	return PX4_OK;
}

int MissionBase::goToItem(int32_t index, MissionTraversalType traversal_type, bool mission_direction_backward)
{
	mission_item_s mission_item;

	if (getNonJumpItem(index, mission_item, traversal_type, true, mission_direction_backward) == PX4_OK) {
		setMissionIndex(index);
		return PX4_OK;

	} else {
		return PX4_ERROR;
	}
}

void MissionBase::setMissionIndex(int32_t index)
{
	if (index != _mission.current_seq) {
		_mission.current_seq = index;
		_mission.timestamp = hrt_absolute_time();
		_mission_pub.publish(_mission);
	}
}

bool MissionBase::loadMissionItemFromCache(int32_t index, mission_item_s &mission_item)
{
	return index >= 0
	       && index < _mission.count
	       && _dataman_cache.loadWait(static_cast<dm_item_t>(_mission.mission_dataman_id), index,
					  reinterpret_cast<uint8_t *>(&mission_item), sizeof(mission_item),
					  MAX_DATAMAN_LOAD_WAIT);
}

bool MissionBase::writeMissionItemToCache(int32_t index, mission_item_s &mission_item)
{
	const dm_item_t mission_dataman_id = static_cast<dm_item_t>(_mission.mission_dataman_id);

	return _dataman_cache.writeWait(mission_dataman_id, static_cast<uint32_t>(index),
					reinterpret_cast<uint8_t *>(&mission_item), sizeof(mission_item_s));
}

void MissionBase::syncMissionRouteCacheItem(int32_t index, const mission_item_s &mission_item)
{
	if (_navigator != nullptr) {
		_navigator->get_mission_route_cache().syncMissionItem(_mission, index, mission_item);
	}
}

bool MissionBase::findNextPositionIndex(int32_t start_index, int32_t &next_index,
					MissionTraversalType traversal_type)
{
	for (int32_t mission_index = start_index; mission_index < _mission.count;) {
		int32_t traversed_index = mission_index;
		mission_item_s mission_item{};

		if (!loadTraversalItem(traversed_index, mission_item, traversal_type, false)) {
			return false;
		}

		if (mission_item_contains_position(mission_item)) {
			next_index = traversed_index;
			return true;
		}

		mission_index = traversed_index + 1;
	}

	return false;
}

bool MissionBase::findPreviousPositionIndex(int32_t start_index, int32_t &previous_index,
		MissionTraversalType traversal_type)
{
	for (int32_t mission_index = start_index - 1; mission_index >= 0;) {
		int32_t traversed_index = mission_index;
		mission_item_s mission_item{};

		if (!loadTraversalItem(traversed_index, mission_item, traversal_type, true)) {
			return false;
		}

		if (mission_item_contains_position(mission_item)) {
			previous_index = traversed_index;
			return true;
		}

		mission_index = traversed_index - 1;
	}

	return false;
}

bool MissionBase::loadTraversalItem(int32_t &mission_index, mission_item_s &mission_item,
				    MissionTraversalType traversal_type, bool direction_backward)
{
	if (traversal_type == MissionTraversalType::FollowMissionControlFlow) {
		return getNonJumpItem(mission_index, mission_item, MissionTraversalType::FollowMissionControlFlow,
				      false, direction_backward) == PX4_OK;
	}

	return loadMissionItemFromCache(mission_index, mission_item);
}

void MissionBase::getPreviousPositionItems(int32_t start_index, int32_t items_index[],
		size_t &num_found_items, uint8_t max_num_items)
{
	getPreviousPositionItems(start_index, items_index, num_found_items, max_num_items, traversalType());
}

void MissionBase::getPreviousPositionItems(int32_t start_index, int32_t items_index[],
		size_t &num_found_items, uint8_t max_num_items, MissionTraversalType traversal_type)
{
	num_found_items = 0u;

	int32_t search_index{start_index};

	for (size_t item_idx = 0u; item_idx < max_num_items; item_idx++) {
		if (search_index < 0) {
			break;
		}

		int32_t previous_position_index{-1};

		if (findPreviousPositionIndex(search_index, previous_position_index, traversal_type)) {
			items_index[item_idx] = previous_position_index;
			num_found_items = item_idx + 1;
			search_index = previous_position_index;

		} else {
			break;
		}
	}
}

void MissionBase::getNextPositionItems(int32_t start_index, int32_t items_index[],
				       size_t &num_found_items, uint8_t max_num_items)
{
	getNextPositionItems(start_index, items_index, num_found_items, max_num_items, traversalType());
}

void MissionBase::getNextPositionItems(int32_t start_index, int32_t items_index[],
				       size_t &num_found_items, uint8_t max_num_items,
				       MissionTraversalType traversal_type)
{
	// Make sure vector does not contain any preexisting elements.
	num_found_items = 0u;

	int32_t search_index{start_index};

	for (size_t item_idx = 0u; item_idx < max_num_items; item_idx++) {
		if (search_index >= _mission.count) {
			break;
		}

		int32_t next_position_index{-1};

		if (findNextPositionIndex(search_index, next_position_index, traversal_type)) {
			items_index[item_idx] = next_position_index;
			num_found_items = item_idx + 1;
			search_index = next_position_index + 1;

		} else {
			break;
		}
	}
}

int MissionBase::goToNextItem()
{
	return goToNextItem(traversalType());
}

int MissionBase::goToNextItem(MissionTraversalType traversal_type)
{
	if (_mission.current_seq + 1 >= (_mission.count)) {
		return PX4_ERROR;
	}

	return goToItem(_mission.current_seq + 1, traversal_type);
}

int MissionBase::goToPreviousItem()
{
	return goToPreviousItem(traversalType());
}

int MissionBase::goToPreviousItem(MissionTraversalType traversal_type)
{
	if (_mission.current_seq <= 0) {
		return PX4_ERROR;
	}

	return goToItem(_mission.current_seq - 1, traversal_type, true);
}

int MissionBase::goToPreviousPositionItem()
{
	return goToPreviousPositionItem(traversalType());
}

int MissionBase::goToPreviousPositionItem(MissionTraversalType traversal_type)
{
	int32_t previous_position_item_index{-1};

	if (findPreviousPositionIndex(_mission.current_seq, previous_position_item_index, traversal_type)) {
		setMissionIndex(previous_position_item_index);
		return PX4_OK;

	} else {
		return PX4_ERROR;
	}
}

int MissionBase::goToNextPositionItem()
{
	return goToNextPositionItem(traversalType());
}

int MissionBase::goToNextPositionItem(MissionTraversalType traversal_type)
{
	int32_t next_position_item_index{-1};

	if (findNextPositionIndex(_mission.current_seq + 1, next_position_item_index, traversal_type)) {
		setMissionIndex(next_position_item_index);
		return PX4_OK;

	} else {
		return PX4_ERROR;
	}
}

int MissionBase::setMissionToClosestItem(double lat, double lon, float alt, float home_alt,
		const vehicle_status_s &vehicle_status)
{
	int32_t min_dist_index(-1);
	float min_dist(FLT_MAX), dist_xy(FLT_MAX), dist_z(FLT_MAX);

	for (int32_t mission_item_index = 0; mission_item_index < _mission.count; mission_item_index++) {
		mission_item_s mission;

		const bool success = loadMissionItemFromCache(mission_item_index, mission);

		if (!success) {
			/* not supposed to happen unless the datamanager can't access the SD card, etc. */
			mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Could not set mission closest to position.\t");
			events::send(events::ID("mission_failed_set_closest"), events::Log::Error,
				     "Could not set mission closest to position");
			return PX4_ERROR;
		}

		if (mission_item_contains_position(mission)) {
			// do not consider land waypoints for a fw
			if (!((mission.nav_cmd == NAV_CMD_LAND) &&
			      (vehicle_status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) &&
			      (!vehicle_status.is_vtol))) {
				float dist = get_distance_to_point_global_wgs84(mission.lat, mission.lon,
						MissionBlock::get_absolute_altitude_for_item(mission, home_alt),
						lat,
						lon,
						alt,
						&dist_xy, &dist_z);

				// an item without AMSL altitude (terrain-relative) is compared horizontally
				if (!PX4_ISFINITE(dist)) {
					dist = dist_xy;
				}

				if (dist < min_dist) {
					min_dist = dist;
					min_dist_index = mission_item_index;
				}
			}
		}
	}

	setMissionIndex(min_dist_index);

	return PX4_OK;
}

void MissionBase::resetMissionJumpCounter()
{
	for (size_t mission_index = 0u; mission_index < _mission.count; mission_index++) {
		mission_item_s mission_item;

		const bool success = loadMissionItemFromCache(mission_index, mission_item);

		if (!success) {
			/* not supposed to happen unless the datamanager can't access the SD card, etc. */
			mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Mission could not reset jump count.\t");
			events::send(events::ID("mission_failed_set_jump_count"), events::Log::Error,
				     "Mission could not reset jump count");
			break;
		}

		if (mission_item.nav_cmd == NAV_CMD_DO_JUMP) {
			mission_item.do_jump_current_count = 0u;

			if (!writeMissionItemToCache(static_cast<int32_t>(mission_index), mission_item)) {
				PX4_ERR("Could not write mission item for jump count reset.");
				break;
			}

			syncMissionRouteCacheItem(static_cast<int32_t>(mission_index), mission_item);
		}
	}
}

void MissionBase::cacheItem(const mission_item_s &mission_item)
{
	switch (mission_item.nav_cmd) {
	case NAV_CMD_DO_GIMBAL_MANAGER_CONFIGURE:
		_last_gimbal_configure_item = mission_item;
		break;

	case NAV_CMD_DO_GIMBAL_MANAGER_PITCHYAW:
		_last_gimbal_control_item = mission_item;
		break;

	case NAV_CMD_SET_CAMERA_MODE:
		_last_camera_mode_item = mission_item;
		break;

	case NAV_CMD_DO_SET_CAM_TRIGG_DIST:
	case NAV_CMD_DO_TRIGGER_CONTROL:
	case NAV_CMD_IMAGE_START_CAPTURE:
	case NAV_CMD_IMAGE_STOP_CAPTURE:
		_last_camera_trigger_item = mission_item;
		break;

	case NAV_CMD_DO_CHANGE_SPEED:
		_last_speed_change_item = mission_item;
		break;

	case NAV_CMD_DO_VTOL_TRANSITION:
		// delete speed changes after a VTOL transition
		_last_speed_change_item = {};
		break;

	default:
		break;
	}
}

void MissionBase::replayCachedGimbalItems()
{
	if (_last_gimbal_configure_item.nav_cmd > 0) {
		issue_command(_last_gimbal_configure_item);
		_last_gimbal_configure_item = {}; // delete cached item
	}

	if (_last_gimbal_control_item.nav_cmd > 0) {
		issue_command(_last_gimbal_control_item);
		_last_gimbal_control_item = {}; // delete cached item
	}
}

void MissionBase::replayCachedCameraModeItems()
{
	if (_last_camera_mode_item.nav_cmd > 0) {
		issue_command(_last_camera_mode_item);
		_last_camera_mode_item = {}; // delete cached item
	}
}

void MissionBase::replayCachedTriggerItems()
{
	if (_last_camera_trigger_item.nav_cmd > 0) {
		issue_command(_last_camera_trigger_item);
		_last_camera_trigger_item = {}; // delete cached item
	}
}

void MissionBase::replayCachedSpeedChangeItems()
{
	if (_last_speed_change_item.nav_cmd == NAV_CMD_DO_CHANGE_SPEED) {
		issue_command(_last_speed_change_item);
		_last_speed_change_item = {}; // delete cached item
	}
}

void MissionBase::resetItemCache()
{
	_last_gimbal_configure_item = {};
	_last_gimbal_control_item = {};
	_last_camera_mode_item = {};
	_last_camera_trigger_item = {};
}

bool MissionBase::cameraWasTriggering()
{
	return (_last_camera_trigger_item.nav_cmd == NAV_CMD_DO_TRIGGER_CONTROL
		&& static_cast<int>(lround(_last_camera_trigger_item.params[0])) == 1) ||
	       (_last_camera_trigger_item.nav_cmd == NAV_CMD_IMAGE_START_CAPTURE) ||
	       (_last_camera_trigger_item.nav_cmd == NAV_CMD_DO_SET_CAM_TRIGG_DIST
		&& _last_camera_trigger_item.params[0] > FLT_EPSILON);
}

void MissionBase::updateCachedItemsUpToIndex(const int end_index)
{
	for (int i = 0; i <= end_index; i++) {
		mission_item_s mission_item;

		if (loadMissionItemFromCache(i, mission_item)) {
			cacheItem(mission_item);
		}
	}
}

void MissionBase::parameters_update()
{
	if (_parameter_update_sub.updated()) {
		parameter_update_s param_update;
		_parameter_update_sub.copy(&param_update);

		// If any parameter updated, call updateParams() to check if
		// this class attributes need updating (and do so).
		updateParams();
	}
}

void MissionBase::checkClimbRequired(int32_t mission_item_index)
{
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

	// Below the branch-in point of a join, climb in place to its altitude first, as before a higher item.
	// Not to the item's altitude: the leg to the item starts at the branch-in point.
	if (_route_join_position.valid()) {
		// A U-turn climbs too, so it needs no climb before.
		const float below_branch_in_m = _route_join_position.alt - _navigator->get_global_position()->alt;
		const bool climb = _route_u_turn.type == mission_route::UTurnType::kNone
				   && mission_route::requiresInitialClimb(below_branch_in_m, _navigator->get_altitude_acceptance_radius());
		_mission_init_climb_altitude_amsl = climb ? _route_join_position.alt : NAN;
		return;
	}

#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	int32_t next_mission_item_index;
	size_t num_found_items{0U};
	getNextPositionItems(mission_item_index, &next_mission_item_index, num_found_items, 1U);

	if (num_found_items > 0U) {

		mission_item_s mission;
		_mission_init_climb_altitude_amsl = NAN; // default to NAN, overwrite below if applicable

		const bool success = loadMissionItemFromCache(next_mission_item_index, mission);

		const bool is_fw_and_takeoff = mission.nav_cmd == NAV_CMD_TAKEOFF
					       && _vehicle_status_sub.get().vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING;

		// for FW when on a Takeoff item do not require climb before mission, as we need to keep course to takeoff item straight
		if (success && !is_fw_and_takeoff) {
			const float altitude_amsl_next_position_item = MissionBlock::get_absolute_altitude_for_item(mission);
			const float error_below_setpoint = altitude_amsl_next_position_item -
							   _navigator->get_global_position()->alt;

			if (error_below_setpoint > _navigator->get_altitude_acceptance_radius()) {

				_mission_init_climb_altitude_amsl = altitude_amsl_next_position_item;
			}
		}
	}
}

void MissionBase::updateMissionAltAfterHomeChanged()
{
	if (_navigator->get_home_position()->update_count > _home_update_counter) {

		// PrecLand controls the setpoint altitude while it acquires and follows its target.
		// A terrain-relative altitude does not depend on home.
		if (_work_item_type != WorkItemType::WORK_ITEM_TYPE_PRECISION_LAND && mission_item_contains_position(_mission_item)
		    && !mission_item_altitude_is_terrain(_mission_item)) {
			const float new_alt = get_absolute_altitude_for_item(_mission_item);
			const float altitude_diff = new_alt - _navigator->get_position_setpoint_triplet()->current.alt;

			if (_navigator->get_position_setpoint_triplet()->previous.valid
			    && setpoint_altitude_is_amsl(_navigator->get_position_setpoint_triplet()->previous)) {
				_navigator->get_position_setpoint_triplet()->previous.alt += altitude_diff;
			}

			_navigator->get_position_setpoint_triplet()->current.alt += altitude_diff;

			if (_navigator->get_position_setpoint_triplet()->next.valid
			    && setpoint_altitude_is_amsl(_navigator->get_position_setpoint_triplet()->next)) {
				_navigator->get_position_setpoint_triplet()->next.alt += altitude_diff;
			}

			_navigator->set_position_setpoint_triplet_updated();
		}

		_home_update_counter = _navigator->get_home_position()->update_count;
	}
}
