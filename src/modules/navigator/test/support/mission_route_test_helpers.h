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

/**
 * @file mission_route_test_helpers.h
 *
 * Shared mission-route test helpers.
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#pragma once

#include <gtest/gtest.h>

#include "mission_route_provider.h"
#include "mission_route_types.h"
#include "vector_mission_item_store.h"

#include <lib/geo/geo.h>
#include <uORB/topics/vtol_vehicle_status.h>

#include <vector>

namespace mission_route
{

inline const char *failureReasonString(FailureReason failure_reason)
{
	switch (failure_reason) {
	case FailureReason::kNone:
		return "None";

	case FailureReason::kInputsNotReady:
		return "InputsNotReady";

	case FailureReason::kNoValidGlobalPos:
		return "NoValidGlobalPos";

	case FailureReason::kInvalidRequest:
		return "InvalidRequest";

	case FailureReason::kNoValidWaypoints:
		return "NoValidWaypoints";

	case FailureReason::kNoValidSafePoints:
		return "NoValidSafePoints";

	case FailureReason::kNoValidPath:
		return "NoValidPath";

	case FailureReason::kInternalError:
		return "InternalError";

	case FailureReason::kLoadFailed:
		return "LoadFailed";

	case FailureReason::kPositionItemInvalid:
		return "PositionItemInvalid";

	case FailureReason::kNoValidCandidateFound:
		return "NoValidCandidateFound";

	case FailureReason::kGeofenceUnavailable:
		return "GeofenceUnavailable";

	default:
		return "Unknown";
	}
}

} // namespace mission_route

namespace navigator_test
{

class VectorMissionRouteProvider : public mission_route::Provider
{
public:
	VectorMissionRouteProvider() = default;

	// Safe-point-only provider, used by the RTL land-approach tests.
	VectorMissionRouteProvider(const std::vector<mission_item_s> &safe_point_items,
				   const std::vector<int32_t> &faulty_safe_point_indices = {})
	{
		_safe_point_items.setItems(safe_point_items);
		_safe_point_items.setLoadFailureIndices(faulty_safe_point_indices);
	}

	void setMissionItems(const std::vector<mission_item_s> &items) { _mission_items.setItems(items); }
	void setSafePointItems(const std::vector<mission_item_s> &items) { _safe_point_items.setItems(items); }
	void setMissionLoadFailures(const std::vector<int32_t> &indices) { _mission_items.setLoadFailureIndices(indices); }

	int missionCount() const override { return static_cast<int>(_mission_items.itemCount()); }

	const mission_item_s *missionItem(int index) const override
	{
		++_mission_load_count;
		return _mission_items.item(index);
	}

	/** Number of missionItem() calls, failed ones included. */
	int missionLoadCount() const { return _mission_load_count; }

	int safePointCount() const override { return static_cast<int>(_safe_point_items.itemCount()); }

	bool loadSafePointItem(int index, mission_item_s &safe_point_item) const override
	{
		return _safe_point_items.loadItem(index, safe_point_item);
	}

private:
	VectorMissionItemStore _mission_items{};
	VectorMissionItemStore _safe_point_items{};
	mutable int _mission_load_count{0};
};

// Provider over a mission route with optional safe points, the common planner-test setup.
static inline VectorMissionRouteProvider makeRouteProvider(const std::vector<mission_item_s> &mission_items,
		const std::vector<mission_item_s> &safe_point_items = {})
{
	VectorMissionRouteProvider provider;
	provider.setMissionItems(mission_items);
	provider.setSafePointItems(safe_point_items);
	return provider;
}

static inline mission_item_s makePositionItem(double lat, double lon, float alt,
		uint16_t nav_cmd = NAV_CMD_WAYPOINT)
{
	mission_item_s item{};
	item.lat = lat;
	item.lon = lon;
	item.altitude = alt;
	item.nav_cmd = nav_cmd;
	item.frame = navigator_mission_item_s::FRAME_GLOBAL;
	item.autocontinue = true;
	return item;
}

static inline mission_item_s makePositionItemFromOffset(double base_lat, double base_lon,
		float north_m, float east_m, float alt, uint16_t nav_cmd = NAV_CMD_WAYPOINT, bool autocontinue = true)
{
	double lat = base_lat;
	double lon = base_lon;
	add_vector_to_global_position(base_lat, base_lon, north_m, east_m, &lat, &lon);

	mission_item_s item = makePositionItem(lat, lon, alt, nav_cmd);
	item.autocontinue = autocontinue;
	return item;
}

static inline mission_item_s makeTakeoffItemFromOffset(double base_lat, double base_lon,
		float north_m, float east_m, float alt)
{
	return makePositionItemFromOffset(base_lat, base_lon, north_m, east_m, alt, NAV_CMD_TAKEOFF, false);
}

static inline mission_item_s makeLandItemFromOffset(double base_lat, double base_lon,
		float north_m, float east_m, float alt)
{
	return makePositionItemFromOffset(base_lat, base_lon, north_m, east_m, alt, NAV_CMD_LAND, false);
}

static inline mission_item_s makeTakeoffItem(double lat, double lon, float alt)
{
	mission_item_s item = makePositionItem(lat, lon, alt, NAV_CMD_TAKEOFF);
	item.autocontinue = false;
	return item;
}

static inline mission_item_s makeLandItem(double lat, double lon, float alt)
{
	mission_item_s item = makePositionItem(lat, lon, alt, NAV_CMD_LAND);
	item.autocontinue = false;
	return item;
}

static inline mission_item_s makeDoJump(int16_t jump_target_index, uint16_t repeat_count,
					uint16_t current_count = 0)
{
	mission_item_s item{};
	item.nav_cmd = NAV_CMD_DO_JUMP;
	item.do_jump_mission_index = jump_target_index;
	item.do_jump_repeat_count = repeat_count;
	item.do_jump_current_count = current_count;
	return item;
}

static constexpr uint8_t kVtolUndefined{vtol_vehicle_status_s::VEHICLE_VTOL_STATE_UNDEFINED};
static constexpr uint8_t kVtolMc{vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC};
static constexpr uint8_t kVtolFw{vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW};

static inline mission_item_s makeVtolTransitionItem(uint8_t target_state)
{
	mission_item_s item{};
	item.nav_cmd = NAV_CMD_DO_VTOL_TRANSITION;
	item.params[0] = static_cast<float>(target_state);
	return item;
}

static inline mission_item_s makeSafePointFromOffset(double base_lat, double base_lon,
		float north_m, float east_m, float alt, uint8_t frame = navigator_mission_item_s::FRAME_GLOBAL)
{
	mission_item_s item = makePositionItemFromOffset(base_lat, base_lon, north_m, east_m, alt, NAV_CMD_RALLY_POINT);
	item.frame = frame;
	return item;
}

static inline mission_item_s makeSafePointAbsolute(double lat, double lon, float alt,
		uint8_t frame = navigator_mission_item_s::FRAME_GLOBAL)
{
	mission_item_s item = makePositionItem(lat, lon, alt, NAV_CMD_RALLY_POINT);
	item.frame = frame;
	return item;
}

static inline mission_route::Position makePositionFromOffset(double base_lat, double base_lon,
		float north_m, float east_m, float alt)
{
	mission_route::Position position{};
	add_vector_to_global_position(base_lat, base_lon, north_m, east_m, &position.lat, &position.lon);
	position.alt = alt;
	return position;
}

static inline mission_route::Position makePositionAbsolute(double lat, double lon, float alt)
{
	return mission_route::Position{lat, lon, alt};
}

namespace route_test_reference
{
static constexpr double kBaseLat = 47.397742;
static constexpr double kBaseLon = 8.545594;
static constexpr float kAlt = 500.f;
}

static constexpr double kLatLonToleranceDeg = 1e-7;
static constexpr float kAltitudeTolerance = 2.0f;
static constexpr float kDistanceTolerance = 5.0f;

} // namespace navigator_test

using VectorProvider = navigator_test::VectorMissionRouteProvider;
using navigator_test::kAltitudeTolerance;
using navigator_test::kDistanceTolerance;
using navigator_test::kLatLonToleranceDeg;
using navigator_test::kVtolFw;
using navigator_test::kVtolMc;
using navigator_test::kVtolUndefined;
using navigator_test::makeDoJump;
using navigator_test::makeRouteProvider;
using navigator_test::makeLandItem;
using navigator_test::makeLandItemFromOffset;
using navigator_test::makePositionAbsolute;
using navigator_test::makePositionFromOffset;
using navigator_test::makePositionItem;
using navigator_test::makePositionItemFromOffset;
using navigator_test::makeSafePointAbsolute;
using navigator_test::makeSafePointFromOffset;
using navigator_test::makeTakeoffItem;
using navigator_test::makeTakeoffItemFromOffset;
using navigator_test::makeVtolTransitionItem;
