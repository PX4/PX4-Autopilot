/****************************************************************************
 *
 *   Copyright (c) 2013-2022 PX4 Development Team. All rights reserved.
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
 * @file mission_feasibility_checker.h
 * Provides checks if mission is feasible given the navigation capabilities
 *
 * @author Lorenz Meier <lm@inf.ethz.ch>
 * @author Thomas Gubler <thomasgubler@student.ethz.ch>
 * @author Sander Smeets <sander@droneslab.com>
 * @author Nuno Marques <nuno.marques@dronesolutions.io>
 */

#pragma once

#include <dataman_client/DatamanClient.hpp>
#include <uORB/topics/mission.h>
#include <px4_platform_common/module_params.h>
#include "MissionFeasibility/FeasibilityChecker.hpp"
#include "geofence.h"

class Navigator;

class MissionFeasibilityChecker: public ModuleParams
{
private:
#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)
	static constexpr size_t kGeofencePathBatchSize = Geofence::MAX_PATH_CHECKS;
	struct GeofencePathBatch {
		Geofence::PathCheck paths[kGeofencePathBatchSize];
		uint16_t mission_indices[kGeofencePathBatchSize];
		bool results[kGeofencePathBatchSize];
		bool is_jump[kGeofencePathBatchSize];
		size_t count{0};
	};
#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS

	enum class JumpTarget { Position, Jump, ReadFailed };

	Navigator *_navigator{nullptr};
	DatamanClient &_dataman_client;
	FeasibilityChecker _feasibility_checker;

	// Members, not locals, so they are not on the stack during the nested geofence path checks.
	// Left uninitialized to save flash: each call writes them before reading them.
	mission_item_s _checked_item;
	mission_item_s _jump_candidate;

	/**
	 * Read from a DO_JUMP's target to the first position item or DO_JUMP, the jump itself included.
	 * @param index The position item, or the item that could not be read.
	 */
	JumpTarget findJumpTarget(const mission_s &mission, int32_t target_index, size_t jump_index, size_t &index,
				  mission_item_s &item);
	bool checkJumpTarget(const mission_s &mission, const mission_item_s &jump_item, size_t jump_index);
	bool checkMissionAgainstGeofence(const mission_s &mission, float home_alt, bool home_valid);
#if defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)
	bool addGeofencePath(GeofencePathBatch &batch, const matrix::Vector2d &start, const matrix::Vector2d &end,
			     size_t mission_index, float end_radius = 0.f, bool is_jump = false);
	bool checkGeofencePathBatch(GeofencePathBatch &batch);
	void logGeofencePathBreach(const GeofencePathBatch &batch, size_t index);
#endif // CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS
	bool readSyncMissionItem(const mission_s &mission, size_t index, mission_item_s &item);
	void logGeofenceUnavailable();
	void logDatamanReadFailure(const size_t mission_item, const uint8_t dataman_id);

public:
	MissionFeasibilityChecker(Navigator *navigator, DatamanClient &dataman_client);
	~MissionFeasibilityChecker() = default;

	MissionFeasibilityChecker(const MissionFeasibilityChecker &) = delete;
	MissionFeasibilityChecker &operator=(const MissionFeasibilityChecker &) = delete;

	/*
	 * Returns true if mission is feasible and false otherwise
	 */
	bool checkMissionFeasible(const mission_s &mission);

	/**
	 * Check each rally point against the geofence: the point itself, the contingency distance to Home, and
	 * its loiter circle plus the contingency margin. Breaching points are reported to the user.
	 * @param dataman_id dataman storage holding the rally points
	 * @param count number of rally points stored
	 * @param point_valid set to true for each of the count points that passes, false for each that breaches
	 * @return false if the points could not be checked (storage read or geofence unavailable), true otherwise
	 */
	bool checkSafePointsFeasible(uint8_t dataman_id, uint16_t count, bool *point_valid);
};
