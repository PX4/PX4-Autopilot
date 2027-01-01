/****************************************************************************
 *
 *   Copyright (c) 2013-2019 PX4 Development Team. All rights reserved.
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
 * @file mission_feasibility_checker.cpp
 * Provides checks if mission is feasible given the navigation capabilities
 *
 * @author Lorenz Meier <lm@inf.ethz.ch>
 * @author Thomas Gubler <thomasgubler@student.ethz.ch>
 * @author Sander Smeets <sander@droneslab.com>
 * @author Nuno Marques <nuno.marques@dronesolutions.io>
 */

#include "mission_feasibility_checker.h"
#include "mission_route_types.h"

#include "mission_item_utils.h"
#include "navigator.h"

#include <drivers/drv_pwm_output.h>
#include <lib/geo/geo.h>
#include <lib/mathlib/mathlib.h>
#include <systemlib/mavlink_log.h>
#include <uORB/Subscription.hpp>
#include <px4_platform_common/events.h>

MissionFeasibilityChecker::MissionFeasibilityChecker(Navigator *navigator, DatamanClient &dataman_client) :
	ModuleParams(nullptr),
	_navigator(navigator),
	_dataman_client(dataman_client),
	_feasibility_checker(navigator->get_mavlink_log_pub())
{
}

bool
MissionFeasibilityChecker::checkMissionFeasible(const mission_s &mission)
{
	// Reset warning flag
	_navigator->get_mission_result()->warning = false;

	// first check if we have a valid position
	const bool home_valid = _navigator->home_global_position_valid();
	const bool home_alt_valid = _navigator->home_alt_valid();

	// An empty mission is the normal "no mission loaded" state, not a rejection: the commander
	// surfaces auto_mission_missing via arming checks when mission mode is actually requested.
	if ((int)mission.count <= 0) {
		return false;
	}

	if (!home_alt_valid) {
		mavlink_log_info(_navigator->get_mavlink_log_pub(), "Not yet ready for mission, no position lock.\t");
		events::send(events::ID("navigator_mis_no_pos_lock"), events::Log::Info, "Not yet ready for mission, no position lock");
		return false;
	}

	bool failed = false;

	for (size_t i = 0; i < mission.count; i++) {
		if (!readSyncMissionItem(mission, i, _checked_item)) {
			_navigator->get_mission_result()->warning = true;
			/* not supposed to happen unless the datamanager can't access the SD card, etc. */
			logDatamanReadFailure(i, mission.mission_dataman_id);
			return false;
		}

		if (!_feasibility_checker.processNextItem(_checked_item, i, mission.count)) {
			failed = true;
			break;
		}

		if (_checked_item.nav_cmd == NAV_CMD_DO_JUMP && !checkJumpTarget(mission, _checked_item, i)) {
			failed = true;
			break;
		}
	}

	failed |= _feasibility_checker.someCheckFailed();

	failed |= !checkMissionAgainstGeofence(mission, _navigator->get_home_position()->alt, home_valid);

	_navigator->get_mission_result()->warning = failed;

	return !failed;
}

bool
MissionFeasibilityChecker::checkMissionAgainstGeofence(const mission_s &mission, float home_alt, bool home_valid)
{
	Geofence &geofence = _navigator->get_geofence();

	if (geofence.isHomeRequired() && !home_valid) {
		mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Geofence requires valid home position\t");
		events::send(events::ID("navigator_mis_geofence_no_home"), {events::Log::Error, events::LogInternal::Info},
			     "Geofence requires a valid home position");
		return false;
	}

	if (!geofence.isReadyForPathChecks()) {
		logGeofenceUnavailable();
		return false;
	}

	if (!geofence.valid()) {
		return true;
	}

	enum class Failure { None, DatamanRead, NoHome, Waypoint } failure = Failure::None;
	size_t failed_item = 0;
#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)
	const vehicle_status_s &status = *_navigator->get_vstatus();
	// A VTOL may transition to fixed-wing after upload.
	const bool circling_vehicle = status.is_vtol || status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING;

	/* Check mission positions and the paths between them. */
	static GeofencePathBatch batch{}; // keep the shared batch off the stack.
	batch.count = 0;
	matrix::Vector2d previous_position{};
	bool have_previous_position = false;
	// Radius of the loiter flown at the last position if the mission ends there, see setEndOfMissionItems().
	float end_loiter_radius = 0.f;
	size_t end_loiter_item = 0;
#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS

	for (size_t i = 0; i < mission.count; i++) {
		mission_item_s &missionitem = _checked_item;

		if (!readSyncMissionItem(mission, i, missionitem)) {
			failure = Failure::DatamanRead;
			failed_item = i;
			break;
		}

#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)

		if (missionitem.nav_cmd == NAV_CMD_DO_JUMP) {
			// Only a jump with repeats flies its leg; checkJumpTarget() checks every target.
			// Ignore do_jump_current_count: a mission reset re-arms a spent jump.
			if (missionitem.do_jump_repeat_count == 0 || !have_previous_position) {
				continue;
			}

			size_t index = 0;
			const JumpTarget target = findJumpTarget(mission, missionitem.do_jump_mission_index, i, index, _jump_candidate);

			if (target == JumpTarget::ReadFailed) {
				failure = Failure::DatamanRead;
				failed_item = index;
				break;
			}

			// The mission check rejects a target that reaches a jump instead of a position.
			if (target == JumpTarget::Position
			    && !addGeofencePath(batch, previous_position, {_jump_candidate.lat, _jump_candidate.lon}, i, 0.f, true)) {
				return false;
			}

			continue;
		}

#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS

		if (!mission_item_contains_position(missionitem)) {
			continue;
		}

		if (mission_item_altitude_is_relative(missionitem) && !home_valid) {
			failure = Failure::NoHome;
			failed_item = i;
			break;
		}

		// The AMSL altitude of a terrain-relative item depends on the terrain below it, which is not known before the
		// flight: only its horizontal position is checked here, the geofence altitude limits are enforced in flight.
		const bool check_altitude = !mission_item_altitude_is_terrain(missionitem);
		const float altitude = MissionBlock::get_absolute_altitude_for_item(missionitem, home_alt);
		const bool altitude_valid = !check_altitude || (PX4_ISFINITE(altitude) && geofence.isBelowMaxAltitude(altitude)
					    && geofence.isWithinAltitudeBand(altitude));

		bool point_valid = PX4_ISFINITE(missionitem.lat) && PX4_ISFINITE(missionitem.lon)
				   && PX4_ISFINITE(missionitem.altitude)
				   && fabs(missionitem.lat) <= 90.0 && fabs(missionitem.lon) <= 180.0
				   && altitude_valid && geofence.isCloserThanMaxDistToHome(missionitem.lat, missionitem.lon, altitude);

#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)
		// Check polygon membership once; the paths check all later positions.
		point_valid = point_valid && (have_previous_position
					      || geofence.isInsideHorizontalFences(missionitem.lat, missionitem.lon, altitude));
#else
		// Without path checks every position is checked against the whole fence.
		point_valid = point_valid && geofence.isInsideHorizontalFences(missionitem.lat, missionitem.lon, altitude);
#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS

		// As for the emergency geofence above, the contingency geofence distance to Home is
		// checked at every position. Its margin to the plan is checked with the paths, see addGeofencePath().
		point_valid = point_valid && geofence.isCloserThanContMaxDistToHome(missionitem.lat, missionitem.lon);

		if (!point_valid) {
			failure = Failure::Waypoint;
			failed_item = i;
			break;
		}

#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)
		const matrix::Vector2d position {missionitem.lat, missionitem.lon};

		if (!have_previous_position) {
			// A zero-length path also rejects a lone waypoint on a fence boundary.
			previous_position = position;
			have_previous_position = true;
		}

		if (!addGeofencePath(batch, previous_position, position, i)) {
			return false;
		}

		previous_position = position;
		end_loiter_radius = 0.f;

		if (!circling_vehicle || missionitem.nav_cmd == NAV_CMD_LAND || missionitem.nav_cmd == NAV_CMD_VTOL_LAND) {
			continue;
		}

		// Same radius as mission_item_to_position_setpoint().
		const float radius = fabsf(missionitem.loiter_radius) > FLT_EPSILON ? fabsf(missionitem.loiter_radius) :
				     _navigator->get_default_loiter_rad();

		if (missionitem.nav_cmd == NAV_CMD_LOITER_UNLIMITED || missionitem.nav_cmd == NAV_CMD_LOITER_TIME_LIMIT
		    || missionitem.nav_cmd == NAV_CMD_LOITER_TO_ALT) {
			// Keep the circle after its incoming leg so the first breach is reported in mission order.
			if (!addGeofencePath(batch, position, position, i, radius)) {
				return false;
			}

		} else {
			end_loiter_radius = radius;
			end_loiter_item = i;
		}

#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS
	}

#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)

	// A NaN radius stays pending so the path check rejects it.
	if (failure == Failure::None && !(end_loiter_radius <= 0.f)
	    && !addGeofencePath(batch, previous_position, previous_position, end_loiter_item, end_loiter_radius)) {
		return false;
	}

	// Report an earlier buffered path breach before the current item's failure.
	if (!checkGeofencePathBatch(batch)) {
		return false;
	}

#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS

	switch (failure) {
	case Failure::None:
		return true;

	case Failure::DatamanRead:
		logDatamanReadFailure(failed_item, mission.mission_dataman_id);
		break;

	case Failure::NoHome:
		mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Geofence requires valid home position\t");
		events::send(events::ID("navigator_mis_geofence_no_home2"), {events::Log::Error, events::LogInternal::Info},
			     "Geofence requires a valid home position");
		break;

	case Failure::Waypoint:
		mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Geofence breach for waypoint %zu\t", failed_item + 1);
		events::send<int16_t>(events::ID("navigator_mis_geofence_violation"), {events::Log::Error, events::LogInternal::Info},
				      "Geofence breach for waypoint {1}", failed_item + 1);
		break;
	}

	return false;
}

bool
MissionFeasibilityChecker::checkSafePointsFeasible(uint8_t dataman_id, uint16_t count, bool *point_valid)
{
	Geofence &geofence = _navigator->get_geofence();

	for (uint16_t i = 0; i < count; i++) {
		point_valid[i] = true;
	}

	if (count == 0 || !geofence.valid()) {
		return true;
	}

	const float home_alt = _navigator->get_home_position()->alt;
#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)
	const vehicle_status_s &status = *_navigator->get_vstatus();
	// A VTOL may transition to fixed-wing after upload.
	const bool circling_vehicle = status.is_vtol || status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS

	for (uint16_t i = 0; i < count; i++) {
		mission_item_s item{};

		if (!_dataman_client.readSync(static_cast<dm_item_t>(dataman_id), i, reinterpret_cast<uint8_t *>(&item),
					      sizeof(item))) {
			logDatamanReadFailure(i, dataman_id);
			return false;
		}

		mission_route::Position position{};

		if (!mission_route::extractSafePointPosition(item, home_alt, position)) {
			continue; // not a rally point with a usable position, never flown to: keep it
		}

		// Emergency fence at the point, and the contingency distance to Home as for mission positions.
		bool point_valid_here = geofence.checkPointAgainstAllGeofences(position.lat, position.lon, position.alt)
					&& geofence.isCloserThanContMaxDistToHome(position.lat, position.lon);

#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)

		if (point_valid_here) {
			// The vehicle loiters at a rally point: the circle must stay clear of every polygon and circle by the
			// contingency margin, and inside the Home distance.
			Geofence::PathCheck path{};
			path.start = {position.lat, position.lon};
			path.end = path.start;
			// Return loiters at a rally point with RTL_LOITER_RAD when the item has no radius (RtlDirect::sanitizeLandApproach),
			// not with NAV_LOITER_RAD as missions do.
			float rtl_loiter_rad = 0.f;
			param_get(param_handle(px4::params::RTL_LOITER_RAD), &rtl_loiter_rad);
			path.end_radius = circling_vehicle ? (fabsf(item.loiter_radius) > FLT_EPSILON ? fabsf(item.loiter_radius) :
							      fabsf(rtl_loiter_rad)) : 0.f;
			path.margin = geofence.getContGeofencePlanMargin();
			bool clear = false;

			if (!geofence.checkPathBatch(&path, 1, &clear)) {
				logGeofenceUnavailable();
				return false;
			}

			point_valid_here = clear;
		}

#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS

		if (!point_valid_here) {
			mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Rally point %u breaches the geofence, removed\t", i + 1);
			events::send<uint16_t>(events::ID("navigator_rally_geofence_violation"),
			{events::Log::Error, events::LogInternal::Info},
			"Rally point {1} breaches the geofence, removed", i + 1);
		}

		point_valid[i] = point_valid_here;
	}

	return true;
}

MissionFeasibilityChecker::JumpTarget MissionFeasibilityChecker::findJumpTarget(const mission_s &mission,
		int32_t target_index, size_t jump_index, size_t &index, mission_item_s &item)
{
	// A target outside [0, jump_index) fails the item checks; it reaches no position here.
	for (int32_t i = target_index; i >= 0 && i < static_cast<int32_t>(jump_index); ++i) {
		index = static_cast<size_t>(i);

		if (!readSyncMissionItem(mission, index, item)) {
			return JumpTarget::ReadFailed;
		}

		if (item.nav_cmd == NAV_CMD_DO_JUMP) {
			return JumpTarget::Jump;
		}

		if (mission_item_contains_position(item)) {
			return JumpTarget::Position;
		}
	}

	return JumpTarget::Jump;
}

// Reject a DO_JUMP reached before a position, the checked jump included, even with 0 repeats:
// a loop of commands hangs the lookahead, and a chain of jumps can end the mission early.
bool MissionFeasibilityChecker::checkJumpTarget(const mission_s &mission, const mission_item_s &jump_item,
		size_t jump_index)
{
	size_t index = 0;

	switch (findJumpTarget(mission, jump_item.do_jump_mission_index, jump_index, index, _jump_candidate)) {
	case JumpTarget::Position:
		return true;

	case JumpTarget::Jump:
		mavlink_log_critical(_navigator->get_mavlink_log_pub(),
				     "Mission rejected: DO_JUMP %zu target reaches a DO_JUMP before a waypoint\t", jump_index + 1);
		events::send<uint16_t>(events::ID("navigator_mis_jump_no_waypoint"), {events::Log::Error, events::LogInternal::Info},
				       "Mission rejected: DO_JUMP {1} target reaches a DO_JUMP before a waypoint",
				       static_cast<uint16_t>(jump_index + 1));
		return false;

	case JumpTarget::ReadFailed:
		logDatamanReadFailure(index, mission.mission_dataman_id);
		return false;
	}

	return false;
}

#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)
bool MissionFeasibilityChecker::addGeofencePath(GeofencePathBatch &batch, const matrix::Vector2d &start,
		const matrix::Vector2d &end, size_t mission_index, float end_radius, bool is_jump)
{
	// Fill the slot in place, a PathCheck temporary would stay on the stack of the nested callers.
	Geofence::PathCheck &path = batch.paths[batch.count];
	path.start = start;
	path.end = end;
	path.end_radius = end_radius;
	// The contingency geofence margin triggers GF_CONT_ACTION in flight, so paths and loiter circles keep it too.
	path.margin = _navigator->get_geofence().getContGeofencePlanMargin();
	batch.is_jump[batch.count] = is_jump;
	batch.mission_indices[batch.count++] = static_cast<uint16_t>(mission_index);
	return batch.count < kGeofencePathBatchSize || checkGeofencePathBatch(batch);
}

bool MissionFeasibilityChecker::checkGeofencePathBatch(GeofencePathBatch &batch)
{
	if (batch.count == 0) {
		return true;
	}

	if (!_navigator->get_geofence().checkPathBatch(batch.paths, batch.count, batch.results)) {
		logGeofenceUnavailable();
		return false;
	}

	for (size_t i = 0; i < batch.count; ++i) {
		if (!batch.results[i]) {
			logGeofencePathBreach(batch, i);
			return false;
		}
	}

	batch.count = 0;
	return true;
}

// Keep out of checkGeofencePathBatch(): inlined, the event buffers would stay
// on its stack while the path checks run.
void MissionFeasibilityChecker::logGeofencePathBreach(const GeofencePathBatch &batch, size_t index)
{
	const uint16_t waypoint = batch.mission_indices[index] + 1;

	if (batch.paths[index].end_radius > 0.f) {
		mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Geofence breach by loiter circle of waypoint %u\t",
				     static_cast<unsigned>(waypoint));
		events::send<uint16_t>(events::ID("navigator_mis_geofence_loiter_breach"),
		{events::Log::Error, events::LogInternal::Info},
		"Geofence breach by loiter circle of waypoint {1}", waypoint);

	} else if (batch.is_jump[index]) {
		mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Geofence breach on DO_JUMP %u path\t",
				     static_cast<unsigned>(waypoint));
		events::send<uint16_t>(events::ID("navigator_mis_geofence_jump_breach"),
		{events::Log::Error, events::LogInternal::Info},
		"Geofence breach on DO_JUMP {1} path", waypoint);

	} else {
		mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Geofence breach on path to waypoint %u\t",
				     static_cast<unsigned>(waypoint));
		events::send<uint16_t>(events::ID("navigator_mis_geofence_path_violation"),
		{events::Log::Error, events::LogInternal::Info},
		"Geofence breach on path to waypoint {1}", waypoint);
	}
}

#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS

bool MissionFeasibilityChecker::readSyncMissionItem(const mission_s &mission, size_t index, mission_item_s &item)
{
	return _dataman_client.readSync(static_cast<dm_item_t>(mission.mission_dataman_id), index,
					reinterpret_cast<uint8_t *>(&item), sizeof(item));
}

void MissionFeasibilityChecker::logGeofenceUnavailable()
{
	mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Mission rejected: geofence path check unavailable\t");
	events::send(events::ID("navigator_mis_geofence_unavailable"), {events::Log::Error, events::LogInternal::Info},
		     "Mission rejected: geofence path check unavailable");
}

void MissionFeasibilityChecker::logDatamanReadFailure(const size_t mission_item, const uint8_t dataman_id)
{
	mavlink_log_critical(_navigator->get_mavlink_log_pub(), "Mission rejected: dataman read failed at item %zu (dm_id=%u)\t", mission_item,
			     static_cast<unsigned>(dataman_id));
	events::send<uint16_t, uint8_t>(events::ID("navigator_mis_dm_read_fail"), {events::Log::Error, events::LogInternal::Info},
					"Mission rejected: dataman read failed at item {1} (dm_id={2})", static_cast<uint16_t>(mission_item), dataman_id);
}
