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
 * @file test_mission_route_planner.cpp
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#include "mission_route_planner.h"
#include "mission_route_path_checker.h"
#include "mission_route_projection.h"
#include "support/mission_route_test_helpers.h"
#include "test_mission_route_data.h"

#include <functional>

using mission_route::ProjectionSource;
using mission_route::RouteShortcut;
using navigator_test::route_test_reference::kAlt;
using navigator_test::route_test_reference::kBaseLat;
using navigator_test::route_test_reference::kBaseLon;

static constexpr uint16_t kSafePointBatchSize{CONFIG_NAVIGATOR_SAFE_POINT_BATCH_SIZE};

class MissionRoutePlannerTest : public ::testing::Test {};

class RecordingPathChecker : public mission_route::PathChecker
{
public:
	std::function<bool(const mission_route::RouteProjectionCandidate &)>
	vehicle_candidate_clear = [](const auto &) { return true; };
	std::function<bool(int32_t)> safe_point_clear = [](int32_t) { return true; };
	std::function<bool(const mission_route::ProjectionReferenceBatch &)>
	batch_available = [](const auto &) { return true; };
	std::function<bool(const mission_route::Position &)> endpoint_clear = [](const auto &) { return true; };
	bool path_available{true};
	bool path_clear{true};
	mutable std::vector<unsigned> batch_sizes;
	mutable unsigned path_checks{0};
	mutable mission_route::Position checked_start{};
	mutable mission_route::Position checked_end{};

	bool home_leg_available{true};
	bool home_leg_clear{true};
	mutable mission_route::Position checked_home{};
	mutable mission_route::Position checked_home_leg_start{};

	bool u_turn_available{true};
	bool u_turn_clear{true};
	mutable mission_route::Position checked_u_turn_vehicle{};
	mutable mission_route::UTurn checked_u_turn{};
	mutable mission_route::Position checked_exit_start{};
	mutable mission_route::Position checked_exit_end{};

	bool pruneCandidates(mission_route::ProjectionReferenceBatch &batch) const override
	{
		batch_sizes.push_back(batch.count);

		if (!batch_available(batch)) {
			return false;
		}

		for (uint8_t i = 0; i < batch.count; ++i) {
			auto &reference = batch.items[i];
			auto &buffer = reference.candidate_buffer;
			uint8_t retained = 0;

			for (uint8_t j = 0; j < buffer.count; ++j) {
				const bool clear = batch.source == ProjectionSource::kVehicle
						   ? vehicle_candidate_clear(buffer.candidates[j]) : safe_point_clear(reference.safe_point_index);

				if (clear) {
					buffer.candidates[retained++] = buffer.candidates[j];
				}
			}

			buffer.count = retained;
		}

		return true;
	}

	bool checkGoalLeg(const mission_route::Position &route_start, const mission_route::Position &home, bool &clear) const override
	{
		checked_home = home;
		checked_home_leg_start = route_start;
		clear = home_leg_available && home_leg_clear;
		return home_leg_available;
	}

	bool checkPath(const mission_route::Position &start, const mission_route::Position &end, bool &clear) const override
	{
		++path_checks;
		checked_start = start;
		checked_end = end;
		clear = path_available && path_clear && endpoint_clear(end);
		return path_available;
	}

	bool checkUTurn(const mission_route::Position &vehicle, const mission_route::UTurn &new_circle,
			const mission_route::Position &exit_start, const mission_route::Position &branch_in, bool &clear) const override
	{
		checked_u_turn_vehicle = vehicle;
		checked_u_turn = new_circle;
		checked_exit_start = exit_start;
		checked_exit_end = branch_in;
		clear = u_turn_available && u_turn_clear;
		return u_turn_available;
	}
};

static mission_route::MissionResumeRequest makeMissionResumeRequest(const mission_route::Position &vehicle_position,
		int32_t mission_index)
{
	mission_route::MissionResumeRequest request{};
	request.vehicle_position = vehicle_position;
	request.mission_index = mission_index;
	request.home_altitude_amsl = 500.f;
	request.projection_search_distance_m = 60.f;
	request.acceptance_radius_m = 10.f;
	return request;
}

static mission_route::RtlRouteRequest makeRtlRouteRequest(const mission_route::Position &vehicle_position,
		int32_t mission_index)
{
	mission_route::RtlRouteRequest request{};
	request.vehicle_position = vehicle_position;
	request.mission_index = mission_index;
	request.home_altitude_amsl = 500.f;
	request.projection_search_distance_m = 60.f;
	request.safe_point_projection_search_distance_m = 60.f;
	request.acceptance_radius_m = 10.f;
	request.direct_goal_acceptance_radius_m = 10.f;
	request.altitude_acceptance_radius_m = 10.f;
	return request;
}

// Home at an offset from the base position. A request without it has no Home position, so Home is no goal.
static void setHome(mission_route::RtlRouteRequest &request, float north_m, float east_m, float altitude)
{
	const mission_route::Position home = makePositionFromOffset(kBaseLat, kBaseLon, north_m, east_m, altitude);
	request.home_lat = home.lat;
	request.home_lon = home.lon;
	request.home_altitude_amsl = home.alt;
}

// Injects one mission read failure after a chosen safe-point record is loaded.
class OneShotSafePointScanFailureProvider : public mission_route::Provider
{
public:
	OneShotSafePointScanFailureProvider(const std::vector<mission_item_s> &mission_items,
					    const std::vector<mission_item_s> &safe_point_items,
					    int32_t failed_mission_index,
					    int32_t arm_at_safe_point_index = 0) :
		_failed_mission_index(failed_mission_index),
		_arm_at_safe_point_index(arm_at_safe_point_index)
	{
		_delegate.setMissionItems(mission_items);
		_delegate.setSafePointItems(safe_point_items);
	}

	int missionCount() const override { return _delegate.missionCount(); }

	const mission_item_s *missionItem(int index) const override
	{
		if (_failure_armed && !_failure_injected && index == _failed_mission_index) {
			_failure_injected = true;
			return nullptr;
		}

		return _delegate.missionItem(index);
	}

	int safePointCount() const override { return _delegate.safePointCount(); }

	bool loadSafePointItem(int index, mission_item_s &safe_point_item) const override
	{
		const bool success = _delegate.loadSafePointItem(index, safe_point_item);

		if (success && index >= _arm_at_safe_point_index) {
			_failure_armed = true;
		}

		return success;
	}

	bool failureInjected() const { return _failure_injected; }

private:
	VectorProvider _delegate{};
	int32_t _failed_mission_index{-1};
	int32_t _arm_at_safe_point_index{0};
	mutable bool _failure_armed{false};
	mutable bool _failure_injected{false};
};

static mission_item_s makeVtolApproachFromOffset(float north_m, float east_m, float altitude)
{
	mission_item_s item = makePositionItemFromOffset(kBaseLat, kBaseLon, north_m, east_m, altitude,
			      NAV_CMD_LOITER_TO_ALT);
	item.loiter_radius = 30.f;
	return item;
}

// Vehicle on the first route segment, 10 m past the start (these missions run north at east 0).
static mission_route::Position vehicleOnFirstSegment()
{
	return makePositionFromOffset(kBaseLat, kBaseLon, 10.f, 0.f, kAlt);
}

// Owns a vector-backed provider and a planner bound to it: the common one-line test setup.
class TestPlanner
{
public:
	explicit TestPlanner(const std::vector<mission_item_s> &mission_items,
			     const std::vector<mission_item_s> &safe_point_items = {}) :
		_provider(makeRouteProvider(mission_items, safe_point_items)),
		_planner(_provider)
	{}

	mission_route::FailureReason planRtlRoute(const mission_route::RtlRouteRequest &request,
			mission_route::RtlRoutePlan &plan)
	{
		return _planner.planRtlRoute(request, plan);
	}

	mission_route::FailureReason planMissionResumeJoin(const mission_route::MissionResumeRequest &request,
			mission_route::MissionResumePlan &plan)
	{
		return _planner.planMissionResumeJoin(request, plan);
	}

	VectorProvider &provider() { return _provider; }

private:
	VectorProvider _provider;
	MissionRoutePlanner _planner;
};

TEST_F(MissionRoutePlannerTest, GeofencePrunesVehicleCandidatesBeforeContinuitySelection)
{
	// Two nearby parallel legs: each remains usable when the preferred leg is blocked.
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 1000.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 1000.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
	};
	VectorProvider provider = makeRouteProvider(mission, {});
	const auto vehicle = makePositionFromOffset(kBaseLat, kBaseLon, 10.f, 500.f, kAlt);

	for (int32_t blocked_end : {1, 3}) {
		SCOPED_TRACE(blocked_end);
		auto request = makeMissionResumeRequest(vehicle, blocked_end);
		request.projection_search_distance_m = 150.f;
		mission_route::MissionResumePlan baseline{};
		ASSERT_EQ(MissionRoutePlanner{provider}.planMissionResumeJoin(request, baseline), mission_route::FailureReason::kNone);
		ASSERT_EQ(baseline.first_mission_item_index, blocked_end);

		RecordingPathChecker checker;
		checker.vehicle_candidate_clear = [blocked_end](const auto & candidate) {
			return candidate.segment.end.idx != blocked_end;
		};
		MissionRoutePlanner planner{provider, &checker};
		mission_route::MissionResumePlan plan{};
		ASSERT_EQ(planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
		ASSERT_TRUE(plan.valid());
		EXPECT_EQ(plan.first_mission_item_index, blocked_end == 1 ? 3 : 1);
		EXPECT_EQ(checker.batch_sizes, std::vector<unsigned>({1}));
	}
}

// The prune removes every vehicle candidate: no route, and no second walk of the route.
TEST_F(MissionRoutePlannerTest, GeofenceRejectsAllVehicleCandidates)
{
	const std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt),
	};
	VectorProvider baseline_provider = makeRouteProvider(mission);
	const auto request = makeMissionResumeRequest(vehicleOnFirstSegment(), 1);
	mission_route::MissionResumePlan plan{};
	ASSERT_EQ(MissionRoutePlanner{baseline_provider}.planMissionResumeJoin(request, plan),
		  mission_route::FailureReason::kNone);

	RecordingPathChecker checker;
	checker.vehicle_candidate_clear = [](const auto &) { return false; };
	VectorProvider provider = makeRouteProvider(mission);
	MissionRoutePlanner planner{provider, &checker};
	EXPECT_EQ(planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNoValidCandidateFound);
	EXPECT_FALSE(plan.valid());
	EXPECT_LE(provider.missionLoadCount(), baseline_provider.missionLoadCount());

	auto rtl_request = makeRtlRouteRequest(request.vehicle_position, 1);
	mission_route::RtlRoutePlan rtl_plan{};
	EXPECT_EQ(planner.planRtlRoute(rtl_request, rtl_plan), mission_route::FailureReason::kNoValidCandidateFound);
	EXPECT_FALSE(rtl_plan.valid());
}

TEST_F(MissionRoutePlannerTest, UnavailableGeofenceRejectsVehicleJoinForMissionAndRtl)
{
	const std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
	};
	VectorProvider provider = makeRouteProvider(mission, {});
	RecordingPathChecker checker;
	checker.batch_available = [](const auto &) { return false; };
	MissionRoutePlanner planner{provider, &checker};
	mission_route::MissionResumePlan mission_plan{};
	EXPECT_EQ(planner.planMissionResumeJoin(makeMissionResumeRequest(vehicleOnFirstSegment(), 1), mission_plan),
		  mission_route::FailureReason::kGeofenceUnavailable);
	EXPECT_FALSE(mission_plan.valid());

	auto request = makeRtlRouteRequest(vehicleOnFirstSegment(), 1);
	mission_route::RtlRoutePlan rtl_plan{};
	EXPECT_EQ(planner.planRtlRoute(request, rtl_plan), mission_route::FailureReason::kGeofenceUnavailable);
	EXPECT_FALSE(rtl_plan.valid());
}

// Blocked safe points in the first batch lose to a clear one in the next batch, with one walk per batch.
TEST_F(MissionRoutePlannerTest, GeofencePrunesCheaperSafePointsAcrossBatches)
{
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
	};
	std::vector<mission_item_s> safe_points;

	for (uint16_t i = 0; i < kSafePointBatchSize; ++i) {
		safe_points.push_back(makeSafePointFromOffset(kBaseLat, kBaseLon, 110.f, 5.f, kAlt));
	}

	safe_points.push_back(makeSafePointFromOffset(kBaseLat, kBaseLon, 200.f, 20.f, kAlt));
	const auto vehicle = makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt);
	const auto request = makeRtlRouteRequest(vehicle, 1);
	VectorProvider baseline_provider = makeRouteProvider(mission, safe_points);
	mission_route::RtlRoutePlan baseline{};
	ASSERT_EQ(MissionRoutePlanner{baseline_provider}.planRtlRoute(request, baseline), mission_route::FailureReason::kNone);
	ASSERT_LT(baseline.safe_point_index, kSafePointBatchSize);

	RecordingPathChecker checker;
	checker.safe_point_clear = [](int32_t index) { return index >= kSafePointBatchSize; };
	VectorProvider provider = makeRouteProvider(mission, safe_points);
	MissionRoutePlanner planner{provider, &checker};
	mission_route::RtlRoutePlan plan{};
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, kSafePointBatchSize);
	EXPECT_EQ(checker.batch_sizes, std::vector<unsigned>({1, kSafePointBatchSize, 1}));
	EXPECT_LE(provider.missionLoadCount(), baseline_provider.missionLoadCount());
}

TEST_F(MissionRoutePlannerTest, GeofenceBlockedSafePointsFallBackToMissionLand)
{
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt),
	};
	VectorProvider provider = makeRouteProvider(mission,
	{makeSafePointFromOffset(kBaseLat, kBaseLon, 100.f, 20.f, kAlt)});
	RecordingPathChecker checker;
	checker.safe_point_clear = [](int32_t) { return false; };
	MissionRoutePlanner planner{provider, &checker};
	auto request = makeRtlRouteRequest(vehicleOnFirstSegment(), 1);
	mission_route::RtlRoutePlan plan{};
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kMissionLand);
	EXPECT_EQ(plan.safe_point_index, -1);
}

TEST_F(MissionRoutePlannerTest, UnavailableLaterGeofenceBatchDiscardsEarlierWinnerAndEndpointFallback)
{
	const std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt),
	};
	const std::vector<mission_item_s> safe_points(static_cast<size_t>(kSafePointBatchSize) + 1,
			makeSafePointFromOffset(kBaseLat, kBaseLon, 100.f, 20.f, kAlt));
	VectorProvider provider = makeRouteProvider(mission, safe_points);
	RecordingPathChecker checker;
	checker.batch_available = [](const auto & batch) {
		return batch.source == ProjectionSource::kVehicle || batch.items[0].safe_point_index < kSafePointBatchSize;
	};
	MissionRoutePlanner planner{provider, &checker};
	auto request = makeRtlRouteRequest(vehicleOnFirstSegment(), 1);
	mission_route::RtlRoutePlan plan{};
	ASSERT_EQ(MissionRoutePlanner{provider}.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	ASSERT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kGeofenceUnavailable);
	EXPECT_FALSE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kNone);
	EXPECT_EQ(checker.batch_sizes, std::vector<unsigned>({1, kSafePointBatchSize, 1}));
}

TEST_F(MissionRoutePlannerTest, GeofenceChecksDirectShortcutFromVehicleToSelectedGoal)
{
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
	};
	VectorProvider provider = makeRouteProvider(mission,
	{makeSafePointFromOffset(kBaseLat, kBaseLon, 12.f, 1.f, kAlt)});
	RecordingPathChecker checker;
	MissionRoutePlanner planner{provider, &checker};
	const auto request = makeRtlRouteRequest(vehicleOnFirstSegment(), 1);
	mission_route::RtlRoutePlan plan{};
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	ASSERT_TRUE(plan.skipsRoute());
	ASSERT_EQ(checker.path_checks, 1u);
	EXPECT_DOUBLE_EQ(checker.checked_start.lat, request.vehicle_position.lat);
	EXPECT_DOUBLE_EQ(checker.checked_start.lon, request.vehicle_position.lon);
	EXPECT_FLOAT_EQ(checker.checked_start.alt, request.vehicle_position.alt);
	EXPECT_DOUBLE_EQ(checker.checked_end.lat, plan.goal_position.lat);
	EXPECT_DOUBLE_EQ(checker.checked_end.lon, plan.goal_position.lon);
	EXPECT_FLOAT_EQ(checker.checked_end.alt, plan.goal_position.alt);

	checker.path_clear = false;
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	EXPECT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_FALSE(plan.skipsRoute());

	checker.path_available = false;
	EXPECT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kGeofenceUnavailable);
	EXPECT_FALSE(plan.valid());
}

TEST_F(MissionRoutePlannerTest, BlockedShortcutToHomeChecksTheJoinToTakeoff)
{
	const std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
	};
	const auto provider = makeRouteProvider(mission);
	RecordingPathChecker checker;
	MissionRoutePlanner planner{provider, &checker};
	// Within 10 m of both TAKEOFF and its final leg to Home, 300 m east.
	auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 3.f, 4.f, kAlt + 20.f), 1);
	setHome(request, 0.f, 300.f, kAlt - 50.f);
	mission_route::RtlRoutePlan plan{};

	// A clear shortcut to Home never checks the unused join to TAKEOFF.
	checker.endpoint_clear = [&](const auto & end) { return fabs(end.lon - request.home_lon) < kLatLonToleranceDeg; };
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	ASSERT_EQ(plan.goal_type, mission_route::GoalType::kHome);
	EXPECT_EQ(plan.shortcut, RouteShortcut::kDirectToLegAltitude);
	EXPECT_EQ(checker.path_checks, 1u);

	// A blocked shortcut can still reach Home by joining the route at TAKEOFF.
	checker.path_checks = 0;
	checker.endpoint_clear = [&](const auto & end) { return fabs(end.lon - mission[0].lon) < kLatLonToleranceDeg; };
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kHome);
	EXPECT_EQ(plan.shortcut, RouteShortcut::kNone);
	EXPECT_EQ(plan.first_mission_item_index, 0);
	EXPECT_TRUE(plan.use_current_altitude);
	EXPECT_EQ(checker.path_checks, 2u);
	EXPECT_DOUBLE_EQ(checker.checked_end.lon, mission[0].lon);

	checker.path_checks = 0;
	checker.path_clear = false;
	EXPECT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNoValidPath);
	EXPECT_FALSE(plan.valid());
	EXPECT_EQ(checker.path_checks, 2u);
}

// Near LAND the join keeps the live altitude and flies to the landing item. That segment gets its own fence check,
// ending above the item at the landing leg's altitude.
TEST_F(MissionRoutePlannerTest, GeofenceChecksMissionLandingShortcutAtCurrentAltitude)
{
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt - 50.f),
	};
	VectorProvider provider = makeRouteProvider(mission, {});
	const auto vehicle = makePositionFromOffset(kBaseLat, kBaseLon, 95.f, 0.f, kAlt + 75.f);
	const auto request = makeMissionResumeRequest(vehicle, 1);
	mission_route::MissionResumePlan plan{};

	// Without a fence checker the join is the same, with nothing to check.
	ASSERT_EQ(MissionRoutePlanner{provider}.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
	EXPECT_TRUE(plan.use_current_altitude);

	RecordingPathChecker checker;
	MissionRoutePlanner planner{provider, &checker};
	ASSERT_EQ(planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
	ASSERT_TRUE(plan.use_current_altitude);
	EXPECT_EQ(plan.first_mission_item_index, 1);
	EXPECT_FLOAT_EQ(plan.join_position.alt, vehicle.alt);
	ASSERT_EQ(checker.path_checks, 1u);
	EXPECT_FLOAT_EQ(checker.checked_start.alt, vehicle.alt);
	EXPECT_FLOAT_EQ(checker.checked_end.alt, kAlt); // the landing leg's altitude
	EXPECT_DOUBLE_EQ(checker.checked_end.lat, mission[1].lat);
	EXPECT_DOUBLE_EQ(checker.checked_end.lon, mission[1].lon);

	checker.path_clear = false;
	EXPECT_EQ(planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNoValidPath);
	EXPECT_FALSE(plan.valid());

	checker.path_available = false;
	EXPECT_EQ(planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kGeofenceUnavailable);
	EXPECT_FALSE(plan.valid());
}

TEST_F(MissionRoutePlannerTest, OverflyingTheLandingSiteKeepsTheWaypointAhead)
{
	// The outbound leg passes over LAND and continues 100 m before turning back.
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt - 50.f),
	};
	TestPlanner planner(mission);
	auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt), 1);
	setHome(request, -500.f, 0.f, kAlt - 50.f);
	mission_route::RtlRoutePlan plan{};
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kMissionLand);
	EXPECT_EQ(plan.first_mission_item_index, 1);
	EXPECT_FALSE(plan.skipsRoute());

	// At the same position on the inbound leg, LAND is next and Return can land immediately.
	request.mission_index = 2;
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kMissionLand);
	EXPECT_EQ(plan.first_mission_item_index, 2);
	EXPECT_EQ(plan.shortcut, RouteShortcut::kDirect);
}

TEST_F(MissionRoutePlannerTest, BlockedDirectLandingCannotFallBackToAnAlreadyReachedRouteJoin)
{
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt - 50.f),
	};
	VectorProvider provider = makeRouteProvider(mission, {});
	const auto vehicle = makePositionFromOffset(kBaseLat, kBaseLon, 95.f, 0.f, kAlt + 75.f);
	auto request = makeRtlRouteRequest(vehicle, 1);
	mission_route::RtlRoutePlan plan{};
	ASSERT_EQ(MissionRoutePlanner{provider}.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	ASSERT_TRUE(plan.skipsRoute());
	ASSERT_TRUE(plan.use_current_altitude);
	ASSERT_EQ(plan.goal_type, mission_route::GoalType::kMissionLand);

	// Model an altitude restriction: joining horizontally at current altitude is clear,
	// but descending to the selected endpoint is blocked. The nearby join cannot detour it.
	class NoDescentPathChecker : public RecordingPathChecker
	{
	public:
		bool checkPath(const mission_route::Position &start, const mission_route::Position &end, bool &clear) const override
		{
			const bool available = RecordingPathChecker::checkPath(start, end, clear);
			clear = clear && end.alt >= start.alt;
			return available;
		}
	} checker;
	MissionRoutePlanner planner{provider, &checker};
	EXPECT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNoValidPath);
	EXPECT_FALSE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kNone);
}

// A fixed-wing joins at the projection and flies back to the approach waypoint before LAND.
// A multicopter or a VTOL landing vertically can go straight from the projection to LAND.
TEST_F(MissionRoutePlannerTest, FixedWingFliesTheWholeLandingLeg)
{
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 600.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 800.f, 600.f, kAlt - 50.f),
	};
	const VectorProvider provider = makeRouteProvider(mission, {});
	mission_route::RtlRoutePlan plan{};

	for (const float north_m : {5.f, 400.f, 800.f}) {
		SCOPED_TRACE(north_m);
		const auto projection = makePositionFromOffset(kBaseLat, kBaseLon, north_m, 600.f, kAlt);
		auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, north_m, 605.f, kAlt), 2);
		const bool at_approach_waypoint = north_m <= request.acceptance_radius_m;
		ASSERT_EQ(MissionRoutePlanner{provider}.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.first_mission_item_index, 2);
		EXPECT_FALSE(plan.returns_to_approach);

		request.is_fixed_wing = true; // a VTOL in forward flight
		ASSERT_EQ(MissionRoutePlanner{provider}.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.first_mission_item_index, 2);

		request.lands_as_fixed_wing = true;
		RecordingPathChecker checker;
		const MissionRoutePlanner planner{provider, &checker};
		ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.goal_type, mission_route::GoalType::kMissionLand);
		EXPECT_EQ(plan.first_mission_item_index, 1);
		EXPECT_FALSE(plan.skipsRoute());
		EXPECT_FALSE(plan.direction_reversed);
		EXPECT_EQ(plan.returns_to_approach, !at_approach_waypoint);
		EXPECT_NEAR(plan.join_position.lat, projection.lat, 1e-7);
		EXPECT_NEAR(plan.join_position.lon, projection.lon, 1e-7);
		EXPECT_FLOAT_EQ(plan.join_position.alt, projection.alt);
		EXPECT_EQ(checker.path_checks, 0u);

		// Home is 600 m from the approach waypoint and LAND is 800 m away. Within 10 m of the waypoint,
		// only Home needs a U-turn, so the aircraft continues towards LAND.
		setHome(request, 0.f, 0.f, kAlt - 50.f);
		request.velocity_ne_m_s = {15.f, 0.f};
		ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.goal_type, at_approach_waypoint ? mission_route::GoalType::kMissionLand : mission_route::GoalType::kHome);
		EXPECT_FALSE(plan.returns_to_approach);
	}

	auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 5.f, 300.f, kAlt), 1);
	request.is_fixed_wing = true;
	request.lands_as_fixed_wing = true;
	ASSERT_EQ(MissionRoutePlanner{provider}.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.first_mission_item_index, 1);
	EXPECT_NEAR(plan.join_position.lon, makePositionFromOffset(kBaseLat, kBaseLon, 0.f, 300.f, kAlt).lon, 1e-6);
}

// ---- Mission resume join ----

// Mission resume follows the route in nominal direction toward the mission endpoint.
TEST_F(MissionRoutePlannerTest, PlansNominalMissionResumeJoinToNextItem)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt),
	};
	TestPlanner planner(mission);
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 20.f, kAlt);
	const mission_route::MissionResumeRequest request = makeMissionResumeRequest(vehicle_position, 1);
	mission_route::MissionResumePlan plan{};

	const mission_route::FailureReason status = planner.planMissionResumeJoin(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_TRUE(plan.valid());
	EXPECT_TRUE(plan.join_position.valid());
	EXPECT_FALSE(plan.direction_reversed);
	EXPECT_EQ(plan.first_mission_item_index, 1);
	EXPECT_FALSE(plan.use_current_altitude);
}

// An exhausted selected jump keeps its identity without forcing another repeat.
TEST_F(MissionRoutePlannerTest, ExhaustedJumpKeepsIdentityWithoutForcingRepeat)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 200.f, kAlt),
		makeDoJump(0, 3, 3),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 400.f, 200.f, kAlt),
	};

	TestPlanner planner(mission);
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt);
	mission_route::MissionResumeRequest request = makeMissionResumeRequest(vehicle_position, 0);
	request.active_jump_anchor = {3};
	mission_route::MissionResumePlan plan{};

	const mission_route::FailureReason status = planner.planMissionResumeJoin(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.active_jump_anchor.jump_item_index, 3);
	EXPECT_EQ(plan.first_mission_item_index, 2);
	EXPECT_FALSE(plan.direction_reversed);

	// A fixed-wing flying along that jump edge flies the loop once more, 400 m longer, unless a U-turn costs less.
	request.is_fixed_wing = true;
	request.velocity_ne_m_s = {-10.f, -10.f};

	for (const float u_turn_penalty_m : {500.f, 300.f}) {
		SCOPED_TRACE(u_turn_penalty_m);
		request.fw_u_turn_penalty_m = u_turn_penalty_m;
		ASSERT_EQ(planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.first_mission_item_index, u_turn_penalty_m > 400.f ? 0 : 2);
		EXPECT_EQ(plan.u_turn.type, u_turn_penalty_m > 400.f ? mission_route::UTurnType::kNone : mission_route::UTurnType::kCircle);
	}

	// Return to a rally point behind the loop does the same.
	TestPlanner rtl_planner(mission, {makeSafePointFromOffset(kBaseLat, kBaseLon, 400.f, 210.f, kAlt)});
	mission_route::RtlRouteRequest rtl_request = makeRtlRouteRequest(vehicle_position, 0);
	rtl_request.active_jump_anchor = {3};
	rtl_request.is_fixed_wing = true;
	rtl_request.velocity_ne_m_s = {-10.f, -10.f};
	rtl_request.fw_u_turn_penalty_m = 300.f;
	mission_route::RtlRoutePlan rtl_plan{};
	ASSERT_EQ(rtl_planner.planRtlRoute(rtl_request, rtl_plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(rtl_plan.first_mission_item_index, 2);
	EXPECT_EQ(rtl_plan.u_turn.type, mission_route::UTurnType::kCircle);
}

// Paused during a release at 1, on leg 1-3: the join runs it at 1 only from a branch-in point within the acceptance
// radius (10 m) of 1. Farther along the leg it continues to 3 and skips the release, instead of flying back.
TEST_F(MissionRoutePlannerTest, CurrentCommandRunsOnlyWithoutFlyingBack)
{
	mission_item_s release{};
	release.nav_cmd = NAV_CMD_DO_GRIPPER;
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		release,
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 200.f, kAlt),
	};
	TestPlanner planner(mission);

	struct Row {
		float along_m;
		int32_t first_item;
	};

	for (const Row &row : {Row{1.f, 1}, Row{9.f, 1}, Row{11.f, 3}, Row{100.f, 3}}) {
		SCOPED_TRACE(row.along_m);
		// 5 m off leg 1-3.
		const auto vehicle = makePositionFromOffset(kBaseLat, kBaseLon, 205.f, row.along_m, kAlt);
		mission_route::MissionResumePlan plan{};
		ASSERT_EQ(planner.planMissionResumeJoin(makeMissionResumeRequest(vehicle, 2), plan),
			  mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.first_mission_item_index, row.first_item);
	}
}

// Paused during the descent onto a stacked LAND, 2 m aside: the join lands from the current altitude, without a climb.
TEST_F(MissionRoutePlannerTest, JoinDuringStackedLandingKeepsCurrentAltitude)
{
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 75.f),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt - 50.f),
	};
	TestPlanner planner(mission);
	const auto vehicle = makePositionFromOffset(kBaseLat, kBaseLon, 98.f, 0.5f, kAlt + 10.f);
	mission_route::MissionResumePlan plan{};

	ASSERT_EQ(planner.planMissionResumeJoin(makeMissionResumeRequest(vehicle, 3), plan),
		  mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.first_mission_item_index, 3);
	EXPECT_TRUE(plan.use_current_altitude);
	EXPECT_FLOAT_EQ(plan.join_position.alt, vehicle.alt);
}

// ---- Safe-point cost selection ----

// Cost includes the branch-off leg, so the near-route safe point beats the near-along one.
TEST_F(MissionRoutePlannerTest, SelectsSafePointWithLowestTotalCostIncludingBranchOffLeg)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt),
	};

	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 15.f, 80.f, kAlt), // near along-route distance, 80 m branch-off leg
		makeSafePointFromOffset(kBaseLat, kBaseLon, 60.f, 5.f, kAlt),  // near-route: 5 m branch-off leg, lowest total cost
	};

	TestPlanner planner(mission, safe_points);
	const mission_route::Position vehicle_position = vehicleOnFirstSegment();
	const mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, 1);
	EXPECT_EQ(plan.branch_off_mission_item_index, 1);
}

// With several direct shortcuts available, the lowest-cost safe point still wins.
TEST_F(MissionRoutePlannerTest, DirectShortcutUsesSelectedSafePointNotUploadOrder)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
	};

	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 10.f, 19.f, kAlt), // first in upload order, 19 m from the vehicle
		makeSafePointFromOffset(kBaseLat, kBaseLon, 12.f, 1.f, kAlt),  // lowest cost, ~2 m away: selected and flown direct
	};

	TestPlanner planner(mission, safe_points);
	const mission_route::Position vehicle_position = vehicleOnFirstSegment();
	const mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_TRUE(plan.skipsRoute());
	EXPECT_EQ(plan.safe_point_index, 1);
}

// A lower-cost safe point in a later scan batch must beat valid candidates from the first batch.
TEST_F(MissionRoutePlannerTest, LowerCostSafePointInLaterBatchWins)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
	};

	// The single best (near-route) rally point: ~5 m off-route next to the vehicle projection.
	const mission_item_s best_safe_point = makeSafePointFromOffset(kBaseLat, kBaseLon, 100.f, 5.f, kAlt);

	// Fill the first scan batch, then add the winner as the only item in the second batch.
	std::vector<mission_item_s> safe_points;
	safe_points.reserve(static_cast<size_t>(kSafePointBatchSize) + 1);

	for (uint16_t i = 0; i < kSafePointBatchSize; ++i) {
		safe_points.push_back(makeSafePointFromOffset(kBaseLat, kBaseLon, 50.f + 5.f * i, 500.f, kAlt));
	}

	const int32_t best_index = static_cast<int32_t>(kSafePointBatchSize);
	safe_points.push_back(best_safe_point);

	TestPlanner planner(mission, safe_points);
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt);
	const mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, best_index);
}

TEST_F(MissionRoutePlannerTest, SelectedRallyLegShortcutRequiresHorizontalProximity)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 600.f, 0.f, kAlt),
	};

	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 300.f, 50.f, kAlt),
	};

	TestPlanner planner(mission, safe_points);

	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 300.f, 10.f, kAlt);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 0);
	request.direct_goal_acceptance_radius_m = 20.f;
	request.acceptance_radius_m = 20.f;
	request.velocity_ne_m_s = {5.f, 0.f};
	mission_route::RtlRoutePlan close_plan{};

	const mission_route::FailureReason close_status = planner.planRtlRoute(request, close_plan);
	ASSERT_EQ(close_status, mission_route::FailureReason::kNone)
			<< mission_route::failureReasonString(close_status);
	ASSERT_EQ(close_plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_FALSE(get_distance_to_next_waypoint(vehicle_position.lat, vehicle_position.lon,
			close_plan.goal_position.lat, close_plan.goal_position.lon)
		     < request.direct_goal_acceptance_radius_m);
	EXPECT_TRUE(close_plan.skipsRoute());

	// At the correct altitude but outside the cross-track tolerance, no skip.
	const mission_route::Position off_leg_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 350.f, 10.f, kAlt);
	request.vehicle_position = off_leg_position;
	mission_route::RtlRoutePlan off_leg_plan{};
	const mission_route::FailureReason off_leg_status = planner.planRtlRoute(request, off_leg_plan);
	ASSERT_EQ(off_leg_status, mission_route::FailureReason::kNone)
			<< mission_route::failureReasonString(off_leg_status);
	ASSERT_EQ(off_leg_plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_FALSE(get_distance_to_next_waypoint(off_leg_position.lat, off_leg_position.lon,
			off_leg_plan.goal_position.lat, off_leg_plan.goal_position.lon)
		     < request.direct_goal_acceptance_radius_m);
	EXPECT_FALSE(off_leg_plan.skipsRoute());

	// From above the leg, descend towards its planned altitude on the way to the rally point.
	mission_route::Position high_position = vehicle_position;
	high_position.alt += 5.f * request.altitude_acceptance_radius_m;
	request.vehicle_position = high_position;
	mission_route::RtlRoutePlan high_plan{};
	const mission_route::FailureReason high_status = planner.planRtlRoute(request, high_plan);
	ASSERT_EQ(high_status, mission_route::FailureReason::kNone)
			<< mission_route::failureReasonString(high_status);
	ASSERT_EQ(high_plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(high_plan.shortcut, RouteShortcut::kDirectToLegAltitude);
}

// On the rally leg, approach at the branch-off altitude. Near the goal, land from any altitude.
TEST_F(MissionRoutePlannerTest, BranchLegShortcutUsesBranchOffAltitude)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 600.f, 0.f, kAlt),
	};

	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 300.f, 50.f, kAlt - 50.f),
	};

	VectorProvider provider = makeRouteProvider(mission, safe_points);
	RecordingPathChecker checker;
	MissionRoutePlanner planner{provider, &checker};

	// Halfway along the leg at the branch-off altitude.
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(
				makePositionFromOffset(kBaseLat, kBaseLon, 300.f, 25.f, kAlt), 0);
	request.direct_goal_acceptance_radius_m = 20.f;
	request.acceptance_radius_m = 20.f;
	mission_route::RtlRoutePlan plan{};
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	ASSERT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.shortcut, RouteShortcut::kDirectToLegAltitude);

	// Below the level leg, climb in place before taking the shortcut.
	request.vehicle_position.alt = kAlt - 25.f;
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	ASSERT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.shortcut, RouteShortcut::kClimbThenDirect);
	EXPECT_FLOAT_EQ(plan.branch_off_position.alt, kAlt);

	// A fence blocking the direct path keeps the original route.
	checker.path_clear = false;
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.shortcut, RouteShortcut::kNone);

	checker.path_clear = true;
	request.vehicle_position = makePositionFromOffset(kBaseLat, kBaseLon, 300.f, 49.f, kAlt - 25.f);
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.shortcut, RouteShortcut::kDirect);
}

TEST_F(MissionRoutePlannerTest, CloserRallyPointWinsWithoutALandingApproach)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
	};

	mission_item_s invalid_relative_approach = makeVtolApproachFromOffset(45.f, 15.f, 20.f);
	invalid_relative_approach.frame = navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT;
	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 120.f, 10.f, kAlt),
		invalid_relative_approach,
		makeVtolApproachFromOffset(55.f, 20.f, kAlt + 20.f),
		makeSafePointFromOffset(kBaseLat, kBaseLon, 30.f, 15.f, kAlt),
	};

	TestPlanner planner(mission, safe_points);
	const mission_route::Position vehicle_position = vehicleOnFirstSegment();
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	request.home_altitude_amsl = NAN;
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	ASSERT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, 3); // The closer rally has no approach records.
}

// Approach records do not consume rally-point slots in a projection batch.
TEST_F(MissionRoutePlannerTest, ApproachRecordsDoNotConsumeSafePointBatchCapacity)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
	};
	std::vector<mission_item_s> safe_points;
	safe_points.reserve(2 * static_cast<size_t>(kSafePointBatchSize));

	for (uint16_t i = 0; i < kSafePointBatchSize; ++i) {
		safe_points.push_back(makeSafePointFromOffset(kBaseLat, kBaseLon, 20.f + i, 20.f, kAlt));
		safe_points.push_back(makeVtolApproachFromOffset(20.f + i, 30.f, kAlt + 20.f));
	}

	VectorProvider provider = makeRouteProvider(mission, safe_points);
	MissionRoutePlanner planner{provider};
	const mission_route::Position vehicle_position = vehicleOnFirstSegment();
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_LE(provider.missionLoadCount(), 4 * static_cast<int>(mission.size()));
}

// ---- Home and mission landing fallback ----

// WHY: Mission climbs where the vehicle stands and then flies to the first position item, so a TAKEOFF item can be far
// from Home and is no place to land. Return to Home flies that leg back, as RTL_TYPE 2 and 4 do.
// WHAT: Home 300 m east of the first position item, a TAKEOFF or a waypoint: back along the route to the item at its
// altitude, then to Home.
TEST_F(MissionRoutePlannerTest, HomeIsReachedThroughTheFirstPositionItem)
{
	for (const uint16_t first_cmd : {NAV_CMD_TAKEOFF, NAV_CMD_WAYPOINT}) {
		for (const bool preceding_command : {false, true}) {
			SCOPED_TRACE(::testing::Message() << "first item " << first_cmd << ", preceding command " << preceding_command);
			std::vector<mission_item_s> mission{
				makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt, first_cmd),
				makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
			};

			if (preceding_command) {
				mission_item_s speed_change{};
				speed_change.nav_cmd = NAV_CMD_DO_CHANGE_SPEED;
				mission.insert(mission.begin(), speed_change);
			}

			const int32_t first_index = preceding_command ? 1 : 0;
			TestPlanner planner(mission);
			mission_route::RtlRouteRequest request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 0.f,
					kAlt), first_index + 1);
			setHome(request, 0.f, 300.f, kAlt - 100.f);
			mission_route::RtlRoutePlan plan{};

			ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
			ASSERT_TRUE(plan.valid());
			EXPECT_EQ(plan.goal_type, mission_route::GoalType::kHome);
			EXPECT_EQ(plan.safe_point_index, -1);
			EXPECT_NEAR(plan.goal_position.lat, request.home_lat, kLatLonToleranceDeg);
			EXPECT_NEAR(plan.goal_position.lon, request.home_lon, kLatLonToleranceDeg);
			EXPECT_FLOAT_EQ(plan.goal_position.alt, request.home_altitude_amsl);
			EXPECT_TRUE(plan.direction_reversed);
			EXPECT_FALSE(plan.skipsRoute());
			EXPECT_EQ(plan.first_mission_item_index, first_index);
			EXPECT_EQ(plan.branch_off_mission_item_index, first_index);
			EXPECT_NEAR(plan.branch_off_position.lat, mission[first_index].lat, kLatLonToleranceDeg);
			EXPECT_NEAR(plan.branch_off_position.lon, mission[first_index].lon, kLatLonToleranceDeg);
			EXPECT_FLOAT_EQ(plan.branch_off_position.alt, kAlt);
		}
	}
}

// WHY: the leg from the first position item to Home is flown level. From an item at or below Home's altitude it would
// end in the ground, for example from a first waypoint in a valley below Home.
// WHAT: Home is a goal only with a position, an altitude, and a first position item above it.
TEST_F(MissionRoutePlannerTest, HomeIsAGoalOnlyBelowTheFirstPositionItem)
{
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
	};
	TestPlanner planner(mission);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 0.f,
			kAlt), 1);
	mission_route::RtlRoutePlan plan{};

	// GIVEN: no Home position
	request.home_altitude_amsl = kAlt - 100.f;
	EXPECT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNoValidSafePoints);
	EXPECT_FALSE(plan.valid());

	// GIVEN: Home without an altitude, above the item, at its altitude and 1 m below it
	for (const float home_alt : {NAN, kAlt + 1.f, kAlt, kAlt - 1.f}) {
		SCOPED_TRACE(::testing::Message() << "Home altitude " << home_alt);
		setHome(request, 0.f, 300.f, home_alt);
		const bool home_is_goal = home_alt < kAlt;

		EXPECT_EQ(planner.planRtlRoute(request, plan), home_is_goal ? mission_route::FailureReason::kNone
			  : mission_route::FailureReason::kNoValidSafePoints);
		EXPECT_EQ(plan.goal_type, home_is_goal ? mission_route::GoalType::kHome : mission_route::GoalType::kNone);

		if (home_is_goal) {
			EXPECT_FLOAT_EQ(plan.branch_off_position.alt, kAlt);
		}
	}
}

// WHY: a fixed-wing circles above Home, and a TAKEOFF item can be only 25 m above it.
// WHAT: its leg to Home is flown, and checked against the fence, as high above Home as a leg to a rally point, or at the
// altitude of a higher first item. The same for a VTOL, also if it hovers when Return starts. A multicopter keeps the
// altitude of the first item.
TEST_F(MissionRoutePlannerTest, FixedWingArrivesAtHomeAsHighAsAtARallyPoint)
{
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt, NAV_CMD_TAKEOFF),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
	};
	const VectorProvider provider = makeRouteProvider(mission, {});
	const RecordingPathChecker checker;
	const MissionRoutePlanner planner{provider, &checker};
	auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 150.f, 0.f, kAlt), 1);
	setHome(request, 0.f, 300.f, kAlt - 25.f);

	struct Case {
		bool is_fixed_wing;
		bool is_vtol;
		float arrival_height_m;
		float leg_altitude;
	};

	for (const Case &c : {
		     Case{false, false, 100.f, kAlt}, Case{true, false, 100.f, kAlt + 75.f},
		     Case{true, false, 10.f, kAlt}, Case{false, true, 100.f, kAlt + 75.f}
	     }) {
		SCOPED_TRACE(::testing::Message() << "fixed-wing " << c.is_fixed_wing << ", VTOL " << c.is_vtol << ", arrival height " <<
			     c.arrival_height_m);
		request.is_fixed_wing = c.is_fixed_wing;
		request.is_vtol = c.is_vtol;
		request.safe_point_arrival_height_m = c.arrival_height_m;
		mission_route::RtlRoutePlan plan{};

		ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.goal_type, mission_route::GoalType::kHome);
		EXPECT_FLOAT_EQ(plan.branch_off_position.alt, c.leg_altitude);
		EXPECT_FLOAT_EQ(checker.checked_home_leg_start.alt, c.leg_altitude);
	}
}

// WHY: the flight to Home does not end at the first position item: the leg from there to Home counts too.
// WHAT: Home 300 m east of the first item of a 400 m route to a landing. 150 m along the route the landing is the
// shorter flight (250 m against 450 m); 20 m along it Home is (320 m against 380 m).
TEST_F(MissionRoutePlannerTest, HomeAndMissionLandingCompareTheWholeFlight)
{
	constexpr float land_north_m = 400.f;
	constexpr float home_east_m = 300.f;
	const std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, land_north_m, 0.f, kAlt - 100.f),
	};
	TestPlanner planner(mission);

	for (const float north_m : {20.f, 75.f, 150.f}) {
		SCOPED_TRACE(::testing::Message() << north_m << " m along the route");
		mission_route::RtlRouteRequest request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, north_m, 0.f,
				kAlt), 1);
		setHome(request, 0.f, home_east_m, kAlt - 100.f);
		mission_route::RtlRoutePlan plan{};
		const bool home_is_shorter = north_m + home_east_m < land_north_m - north_m;

		ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		ASSERT_TRUE(plan.valid());
		EXPECT_EQ(plan.goal_type, home_is_shorter ? mission_route::GoalType::kHome : mission_route::GoalType::kMissionLand);
		EXPECT_EQ(plan.direction_reversed, home_is_shorter);
		EXPECT_EQ(plan.branch_off_mission_item_index, home_is_shorter ? 0 : -1);
	}
}

// WHY: Mission Return never ends at a rally point, and with MIS_RTN_GOAL 0 only at Home.
// WHAT: the rally point is the closest goal, then the landing, then Home. With only Home allowed, no Home means no plan.
TEST_F(MissionRoutePlannerTest, RequestCanExcludeRallyPointsAndTheMissionLanding)
{
	TestPlanner planner({
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt - 100.f),
	}, {makeSafePointFromOffset(kBaseLat, kBaseLon, 260.f, 20.f, kAlt - 100.f)});
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 250.f, 0.f,
			kAlt), 2);
	setHome(request, 0.f, 0.f, kAlt - 100.f);
	mission_route::RtlRoutePlan plan{};

	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);

	request.goals = mission_route::RtlRouteRequest::Goals::kHomeOrMissionLanding;
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kMissionLand);

	request.goals = mission_route::RtlRouteRequest::Goals::kHome;
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kHome);

	request.home_lat = static_cast<double>(NAN);
	EXPECT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNoValidCandidateFound);
	EXPECT_FALSE(plan.valid());
}

// WHY: no mission leg runs from the first position item to Home, so only Return can check that leg against the
// geofence. It is flown level, so the point above Home is at the altitude of the item.
// WHAT: the leg is checked as the leg to a rally point is. Blocked, Return has no route or lands at the mission
// landing; with the geofence unavailable it has no route.
TEST_F(MissionRoutePlannerTest, GeofenceChecksTheLegToHome)
{
	std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
	};
	VectorProvider provider = makeRouteProvider(mission);
	RecordingPathChecker checker;
	MissionRoutePlanner planner{provider, &checker};
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 0.f,
			kAlt), 1);
	setHome(request, 0.f, 300.f, kAlt - 100.f);
	mission_route::RtlRoutePlan plan{};

	// WHEN: the leg is clear
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);

	// THEN: Home is the goal, checked from the item to Home with the point above Home at the item's altitude
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kHome);
	EXPECT_NEAR(checker.checked_home.lat, request.home_lat, kLatLonToleranceDeg);
	EXPECT_NEAR(checker.checked_home.lon, request.home_lon, kLatLonToleranceDeg);
	EXPECT_FLOAT_EQ(checker.checked_home.alt, request.home_altitude_amsl);
	EXPECT_NEAR(checker.checked_home_leg_start.lat, mission[0].lat, kLatLonToleranceDeg);
	EXPECT_NEAR(checker.checked_home_leg_start.lon, mission[0].lon, kLatLonToleranceDeg);
	EXPECT_FLOAT_EQ(checker.checked_home_leg_start.alt, kAlt);
	EXPECT_EQ(checker.batch_sizes, std::vector<unsigned>({1})); // Only the vehicle needs projection candidates.

	// WHEN: the leg is blocked, without and with a mission landing
	checker.home_leg_clear = false;
	EXPECT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNoValidSafePoints);
	EXPECT_FALSE(plan.valid());

	mission.push_back(makeLandItemFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt - 100.f));
	provider.setMissionItems(mission);
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kMissionLand);

	// WHEN: the leg cannot be checked
	checker.home_leg_available = false;
	EXPECT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kGeofenceUnavailable);
	EXPECT_FALSE(plan.valid());
}

// WHY: next to Home, or on the leg between Home and the first position item, flying back to the route first is a
// detour. Example: Return on the way from Home to a TAKEOFF item 300 m away.
TEST_F(MissionRoutePlannerTest, ShortcutToHomeUsesTheFinalLeg)
{
	// Home 300 m south of the TAKEOFF item and 100 m below it.
	const std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 500.f, 0.f, kAlt),
	};
	VectorProvider provider = makeRouteProvider(mission);
	RecordingPathChecker checker;
	MissionRoutePlanner planner{provider, &checker};

	const struct {
		const char *vehicle;
		float north_m;
		float alt;
		RouteShortcut expected;
	} cases[] {
		{"climbing above Home", 2.f, kAlt - 90.f, RouteShortcut::kDirect},
		{"near Home and 19 m below the leg", 2.f, kAlt - 19.f, RouteShortcut::kDirect},
		{"near Home and 30 m above the leg", 2.f, kAlt + 30.f, RouteShortcut::kDirect},
		{"within braking distance", 25.f, kAlt, RouteShortcut::kDirectToLegAltitude},
		{"on the leg to Home", 150.f, kAlt, RouteShortcut::kDirectToLegAltitude},
		{"19 m below the leg", 150.f, kAlt - 19.f, RouteShortcut::kDirectToLegAltitude},
		{"20 m below the leg", 150.f, kAlt - 20.f, RouteShortcut::kDirectToLegAltitude},
		{"21 m below the leg", 150.f, kAlt - 21.f, RouteShortcut::kClimbThenDirect},
		{"30 m above the leg", 150.f, kAlt + 30.f, RouteShortcut::kDirectToLegAltitude},
	};

	for (const auto &c : cases) {
		SCOPED_TRACE(c.vehicle);
		mission_route::RtlRouteRequest request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, c.north_m,
				0.f, c.alt), 0);
		setHome(request, 0.f, 0.f, kAlt - 100.f);
		request.altitude_acceptance_radius_m = 20.f;
		mission_route::RtlRoutePlan plan{};

		checker.path_clear = true;
		ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.goal_type, mission_route::GoalType::kHome);
		EXPECT_EQ(plan.shortcut, c.expected);

		checker.path_clear = false;
		ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.goal_type, mission_route::GoalType::kHome);
		EXPECT_FALSE(plan.skipsRoute());
		EXPECT_EQ(plan.branch_off_mission_item_index, 0);

		// A VTOL already accelerating can finish its transition on the 150 m final leg unless it needs to climb first.
		checker.path_clear = true;
		request.is_vtol = true;
		request.in_transition_to_fw = true;
		request.braking_distance_m = 30.f;
		request.velocity_ne_m_s = {-15.f, 0.f};
		ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.start_in_hover, c.expected != RouteShortcut::kDirectToLegAltitude || c.north_m < request.braking_distance_m);

		request.velocity_ne_m_s = {15.f, 0.f};
		ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		EXPECT_TRUE(plan.start_in_hover);
	}
}

// Without the Home altitude Home is no goal. An absolute-altitude LAND is, also when the route start is closer.
TEST_F(MissionRoutePlannerTest, MissingHomeAltitudeKeepsAbsoluteMissionLandFallback)
{
	std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt - 100.f),
	};
	TestPlanner planner(mission);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicleOnFirstSegment(), 1);
	setHome(request, 0.f, 0.f, NAN);
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kMissionLand);
	EXPECT_FALSE(plan.direction_reversed);
	EXPECT_FLOAT_EQ(plan.goal_position.alt, mission[2].altitude);
}

// Missing home altitude does not reject a usable rally point with an absolute altitude.
TEST_F(MissionRoutePlannerTest, MissingHomeAltitudeKeepsAbsoluteSafePointGoal)
{
	std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
	};
	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 100.f, 50.f, kAlt - 100.f),
	};
	TestPlanner planner(mission, safe_points);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicleOnFirstSegment(), 1);
	request.home_altitude_amsl = NAN;
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, 0);
	EXPECT_FLOAT_EQ(plan.goal_position.alt, safe_points[0].altitude);
}

// The route ends at the first LAND item, not at the last uploaded item.
TEST_F(MissionRoutePlannerTest, MissionEndpointFallbackUsesLandRouteDistance)
{
	std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makeVtolTransitionItem(kVtolFw),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt - 10.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
	};
	const int32_t land_index = 3;

	VectorProvider provider = makeRouteProvider(mission);
	provider.setMissionLoadFailures({4}); // reading the waypoint after LAND would fail the plan
	MissionRoutePlanner planner{provider};
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 350.f, 0.f, kAlt);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 2);
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kMissionLand);
	EXPECT_FALSE(plan.direction_reversed);
	EXPECT_NEAR(plan.goal_position.lat, mission[land_index].lat, kLatLonToleranceDeg);
	EXPECT_NEAR(plan.goal_position.lon, mission[land_index].lon, kLatLonToleranceDeg);
	// One route scan, the branch-in segment's two items and the landing lookup.
	EXPECT_LE(provider.missionLoadCount(), 7);
}

// LAND as the first position leaves no route segment to plan.
TEST_F(MissionRoutePlannerTest, MissionLandAsFirstPositionHasNoRouteSegment)
{
	std::vector<mission_item_s> mission{
		makeVtolTransitionItem(kVtolMc),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 500.f, 0.f, kAlt),
	};
	const int32_t land_index = 1;

	TestPlanner planner(mission);
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, land_index);
	mission_route::RtlRoutePlan plan{};
	plan.goal_type = mission_route::GoalType::kMissionLand;

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	EXPECT_EQ(status, mission_route::FailureReason::kNoValidWaypoints);
	EXPECT_FALSE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kNone);
}

// Items after LAND cannot move a safe-point branch beyond the LAND endpoint.
TEST_F(MissionRoutePlannerTest, SafePointAfterMissionLandBranchesFromLandEndpoint)
{
	std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt - 10.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
	};
	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 900.f, 10.f, kAlt),
	};
	const int32_t land_index = 2;

	TestPlanner planner(mission, safe_points);
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 350.f, 0.f, kAlt);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, 0);
	EXPECT_EQ(plan.branch_off_mission_item_index, land_index);
	EXPECT_NEAR(plan.branch_off_position.lat, mission[land_index].lat, kLatLonToleranceDeg);
	EXPECT_NEAR(plan.branch_off_position.lon, mission[land_index].lon, kLatLonToleranceDeg);
}

// Waypoints above LAND share its latitude/longitude. They must not create an extra branch-off
// at LAND when the rally's closest point on the incoming leg is inside that leg.
TEST_F(MissionRoutePlannerTest, StackedLandKeepsInteriorSafePointBranchOff)
{
	// Top view, north increases to the right (metres). B, B' and LAND differ only in altitude.
	// A(0) -------- Q(50) -------- B/B'/LAND(100) -- V(105)
	//               |
	//               R (10 m east)
	// Expected return: V -> landing location -> Q -> R.
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 75.f),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt - 50.f),
	};
	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 50.f, 10.f, kAlt),
	};
	TestPlanner planner(mission, safe_points);
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 105.f, 0.f, kAlt + 75.f);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 2);
	request.current_route_direction_reversed = true;
	request.safe_point_projection_search_distance_m = 50.f; // Would admit the ~51 m endpoint candidate.
	request.fw_u_turn_penalty_m = 0.f;
	// Disable route-skip shortcuts to test branch-off selection itself.
	request.acceptance_radius_m = 0.f;
	request.direct_goal_acceptance_radius_m = 0.f;
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, 0);
	EXPECT_FALSE(plan.skipsRoute());
	EXPECT_TRUE(plan.direction_reversed);
	// In reverse, Q replaces the target A (index 0) on the A -> B segment.
	EXPECT_EQ(plan.branch_off_mission_item_index, 0);
	EXPECT_NEAR(plan.branch_off_position.lat, safe_points[0].lat, kLatLonToleranceDeg);
	EXPECT_NEAR(plan.branch_off_position.lon, mission[0].lon, kLatLonToleranceDeg);
}

// Takeoff and its next two waypoints share latitude/longitude. The rally must project onto
// the outgoing horizontal leg, without an extra branch-off at the takeoff location.
TEST_F(MissionRoutePlannerTest, StackedTakeoffKeepsInteriorSafePointBranchOff)
{
	// Top view, north increases to the right (metres). T/T1/T2 are the vertical climb.
	// V(-5) -- T/T1/T2(0) -------- Q(50) -------- C(100)
	//                              |
	//                              R (10 m east)
	// Expected return: V -> takeoff location at T2's altitude -> Q -> R.
	std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 75.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 75.f),
	};
	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 50.f, 10.f, kAlt + 75.f),
	};
	TestPlanner planner(mission, safe_points);
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, -5.f, 0.f, kAlt + 75.f);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	request.safe_point_projection_search_distance_m = 50.f; // Would admit the ~51 m takeoff candidate.
	request.fw_u_turn_penalty_m = 0.f;
	// Disable route-skip shortcuts to test branch-off selection itself.
	request.acceptance_radius_m = 0.f;
	request.direct_goal_acceptance_radius_m = 0.f;
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, 0);
	EXPECT_FALSE(plan.skipsRoute());
	EXPECT_FALSE(plan.direction_reversed);
	// In nominal direction, Q replaces the target C (index 3) on the T2 -> C segment.
	EXPECT_EQ(plan.branch_off_mission_item_index, 3);
	EXPECT_NEAR(plan.branch_off_position.lat, safe_points[0].lat, kLatLonToleranceDeg);
	EXPECT_NEAR(plan.branch_off_position.lon, mission[0].lon, kLatLonToleranceDeg);
}

// WHY: Return flies the leg from the branch-off point to the rally point level and waits there. Arriving lower than the
// arrival height above the rally point, it would reach a rally point on a hill at ground level.
// WHAT: the branch-off point is at the route altitude, or the arrival height above the rally point if that is higher.
TEST_F(MissionRoutePlannerTest, BranchOffIsAtLeastTheArrivalHeightAboveItsRallyPoint)
{
	// A (0) ------- Q (100) ------- B (200), 50 m above kAlt, with the rally point R 30 m east of Q.
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt + 50.f),
	};

	// Far below the route, 10 m below it, above it.
	for (const float rally_alt : {kAlt, kAlt + 40.f, kAlt + 70.f}) {
		SCOPED_TRACE(::testing::Message() << "rally point " << rally_alt - kAlt << " m above kAlt");
		const std::vector<mission_item_s> safe_points{makeSafePointFromOffset(kBaseLat, kBaseLon, 100.f, 30.f, rally_alt)};
		TestPlanner planner(mission, safe_points);
		mission_route::RtlRouteRequest request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 20.f, 0.f,
				kAlt + 50.f), 1);
		request.safe_point_arrival_height_m = 30.f;
		mission_route::RtlRoutePlan plan{};

		ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		ASSERT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
		EXPECT_FALSE(plan.skipsRoute());
		EXPECT_NEAR(plan.branch_off_position.alt, math::max(kAlt + 50.f, rally_alt + 30.f), 0.01f);
	}
}

TEST_F(MissionRoutePlannerTest, RejectsInvalidSafePointArrivalHeight)
{
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt, NAV_CMD_LAND),
	};
	TestPlanner planner(mission);
	auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 20.f, 0.f, kAlt), 1);
	mission_route::RtlRoutePlan plan{};

	for (const float height : {-1.f, NAN, INFINITY}) {
		request.safe_point_arrival_height_m = height;
		EXPECT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kInvalidRequest);
		EXPECT_FALSE(plan.valid());
	}
}

// RTL during the descent onto a stacked LAND with the mission landing as goal: a small drift toward
// the approach leg must not turn the join into a climb. LAND stays the target at the current altitude.
TEST_F(MissionRoutePlannerTest, RtlDuringStackedLandingKeepsCurrentAltitude)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 75.f),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt - 50.f),
	};
	TestPlanner planner(mission);
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 98.f, 0.5f, kAlt + 10.f);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 3);
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kMissionLand);
	EXPECT_EQ(plan.first_mission_item_index, 3);
	EXPECT_FALSE(plan.direction_reversed);
	EXPECT_TRUE(plan.use_current_altitude);
	EXPECT_TRUE(plan.skipsRoute());
	EXPECT_FLOAT_EQ(plan.join_position.alt, vehicle_position.alt);
}

// While TAKEOFF is the current item no segment contains its index, since nothing precedes it.
// Inward drift above Home must still fly straight to Home instead of joining the route first.
TEST_F(MissionRoutePlannerTest, RtlDuringInitialStackedTakeoffFliesStraightToHome)
{
	for (const bool preceding_command : {false, true}) {
		std::vector<mission_item_s> mission{
			makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 25.f),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 50.f),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 75.f),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 75.f),
		};

		if (preceding_command) {
			mission_item_s speed_change{};
			speed_change.nav_cmd = NAV_CMD_DO_CHANGE_SPEED;
			mission.insert(mission.begin(), speed_change);
		}

		const int32_t takeoff_index = preceding_command ? 1 : 0;
		TestPlanner planner(mission);

		// Cover drift directly along the route as well as slightly off to one side.
		for (const float east_m : {0.f, 0.5f}) {
			SCOPED_TRACE(::testing::Message() << "TAKEOFF index=" << takeoff_index << ", east=" << east_m);
			const auto vehicle_position = makePositionFromOffset(kBaseLat, kBaseLon, 2.f, east_m, kAlt + 10.f);
			auto request = makeRtlRouteRequest(vehicle_position, takeoff_index);
			setHome(request, 0.f, 0.f, kAlt);
			mission_route::RtlRoutePlan plan{};
			ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
			ASSERT_TRUE(plan.valid());
			EXPECT_EQ(plan.goal_type, mission_route::GoalType::kHome);
			EXPECT_EQ(plan.first_mission_item_index, takeoff_index);
			EXPECT_TRUE(plan.direction_reversed);
			EXPECT_TRUE(plan.use_current_altitude);
			EXPECT_TRUE(plan.skipsRoute());
			EXPECT_FLOAT_EQ(plan.join_position.alt, vehicle_position.alt);
		}
	}
}

// RTL during the climb above TAKEOFF with Home below it as goal: the vehicle flies straight to Home
// instead of first climbing to the top of the stack.
TEST_F(MissionRoutePlannerTest, RtlDuringStackedTakeoffClimbFliesStraightToHome)
{
	std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 75.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 75.f),
	};
	TestPlanner planner(mission);
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 2.f, 0.5f, kAlt + 20.f);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	setHome(request, 0.f, 0.f, kAlt - 10.f);
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kHome);
	EXPECT_EQ(plan.first_mission_item_index, 0);
	EXPECT_TRUE(plan.direction_reversed);
	EXPECT_TRUE(plan.use_current_altitude);
	EXPECT_TRUE(plan.skipsRoute());
	EXPECT_FLOAT_EQ(plan.join_position.alt, vehicle_position.alt);
}

// Above the TAKEOFF end of the Home leg, Return descends towards that leg's altitude on the way to Home.
TEST_F(MissionRoutePlannerTest, RtlDuringStackedTakeoffClimbToFarHomeTargetsLegAltitude)
{
	std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 75.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 75.f),
	};
	TestPlanner planner(mission);
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 2.f, 0.5f, kAlt + 20.f);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	setHome(request, -300.f, 0.f, kAlt - 10.f);
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kHome);
	EXPECT_EQ(plan.first_mission_item_index, 0);
	EXPECT_EQ(plan.branch_off_mission_item_index, 0);
	EXPECT_TRUE(plan.direction_reversed);
	EXPECT_EQ(plan.shortcut, RouteShortcut::kDirectToLegAltitude);
	EXPECT_TRUE(plan.use_current_altitude);
	EXPECT_FLOAT_EQ(plan.join_position.alt, vehicle_position.alt);
	EXPECT_FLOAT_EQ(plan.branch_off_position.alt, mission[0].altitude);
}

// All safe points have an invalid frame and no mission endpoint is available as a fallback.
TEST_F(MissionRoutePlannerTest, FailsWhenAllSafePointsAreInvalidAndNoEndpointExists)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt),
	};

	std::vector<mission_item_s> invalid_safe_points;

	for (int i = 0; i < 3; ++i) {
		mission_item_s item{};
		item.nav_cmd = NAV_CMD_RALLY_POINT;
		item.lat = kBaseLat;
		item.lon = kBaseLon;
		item.altitude = kAlt;
		item.frame = 15; // Invalid frame
		invalid_safe_points.push_back(item);
	}

	TestPlanner planner(mission, invalid_safe_points);
	const mission_route::Position vehicle_position = vehicleOnFirstSegment();
	const mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	mission_route::RtlRoutePlan plan{};
	plan.goal_type = mission_route::GoalType::kSafePoint;

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	EXPECT_EQ(status, mission_route::FailureReason::kNoValidCandidateFound);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kNone);
}

// ---- Robustness to bad data and read failures ----

// A failed safe-point route scan does not suppress a valid mission endpoint fallback.
TEST_F(MissionRoutePlannerTest, SafePointScanFailureFallsBackToMissionEndpoint)
{
	std::vector<mission_item_s> mission{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 400.f, 0.f, kAlt - 10.f),
	};
	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 250.f, 10.f, kAlt),
	};
	const int32_t land_index = 2;
	OneShotSafePointScanFailureProvider provider{mission, safe_points, 1};
	MissionRoutePlanner planner{provider};
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 350.f, 0.f, kAlt);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_TRUE(provider.failureInjected());
	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kMissionLand);
	EXPECT_NEAR(plan.goal_position.lat, mission[land_index].lat, kLatLonToleranceDeg);
	EXPECT_NEAR(plan.goal_position.lon, mission[land_index].lon, kLatLonToleranceDeg);
}

// A later safe-point scan can still provide the winner after an earlier scan failed.
TEST_F(MissionRoutePlannerTest, LaterSafePointWinnerSurvivesEarlierScanFailure)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
	};
	std::vector<mission_item_s> safe_points;
	safe_points.reserve(static_cast<size_t>(kSafePointBatchSize) + 1);

	for (uint16_t i = 0; i < kSafePointBatchSize; ++i) {
		safe_points.push_back(makeSafePointFromOffset(kBaseLat, kBaseLon, 100.f + i, 500.f, kAlt));
	}

	const int32_t winner_index = static_cast<int32_t>(safe_points.size());
	safe_points.push_back(makeSafePointFromOffset(kBaseLat, kBaseLon, 100.f, 5.f, kAlt));
	OneShotSafePointScanFailureProvider provider{mission, safe_points, 1};
	MissionRoutePlanner planner{provider};
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt);
	const mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_TRUE(provider.failureInjected());
	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, winner_index);
}

// A valid first-batch winner survives a later batch scan failure.
TEST_F(MissionRoutePlannerTest, EarlierSafePointWinnerSurvivesLaterScanFailure)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
	};
	std::vector<mission_item_s> safe_points;
	safe_points.reserve(static_cast<size_t>(kSafePointBatchSize) + 1);
	safe_points.push_back(makeSafePointFromOffset(kBaseLat, kBaseLon, 100.f, 5.f, kAlt));

	for (uint16_t i = 1; i <= kSafePointBatchSize; ++i) {
		safe_points.push_back(makeSafePointFromOffset(kBaseLat, kBaseLon, 100.f + i, 500.f, kAlt));
	}

	OneShotSafePointScanFailureProvider provider{mission, safe_points, 1, kSafePointBatchSize};
	MissionRoutePlanner planner{provider};
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt);
	const mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_TRUE(provider.failureInjected());
	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, 0);
}

// A corrupted rally (NaN lat) is skipped; selection falls back to another valid rally.
TEST_F(MissionRoutePlannerTest, DefaultMissionInvalidRallyPointSkipped)
{
	auto safe_points = default_dataset::safePoints();
	TestPlanner planner(default_dataset::mission(), safe_points);

	const mission_route::Position vehicle_position =
		makePositionAbsolute(46.11057010025454, 2.2972410253925846, 461.4f);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 13);
	request.velocity_ne_m_s = {-15.f, 15.f};

	// Baseline: with valid data rally 2 is the winner.
	mission_route::RtlRoutePlan baseline_plan{};
	const mission_route::FailureReason baseline_status = planner.planRtlRoute(request, baseline_plan);
	ASSERT_EQ(baseline_status, mission_route::FailureReason::kNone)
			<< mission_route::failureReasonString(baseline_status);
	ASSERT_EQ(baseline_plan.safe_point_index, 2);

	// Corrupt the winner: it must be skipped and the plan must stay finite.
	safe_points[2].lat = static_cast<double>(NAN);
	planner.provider().setSafePointItems(safe_points);
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_NE(plan.safe_point_index, 2);
	EXPECT_TRUE(std::isfinite(plan.branch_off_position.lat));
	EXPECT_TRUE(std::isfinite(plan.branch_off_position.lon));
}

// A relative-altitude safe point is converted to AMSL using home altitude.
TEST_F(MissionRoutePlannerTest, RelativeAltitudeSafePointUsesHomeAltitude)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
	};

	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 90.f, 15.f, 40.f, navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT),
	};

	TestPlanner planner(mission, safe_points);
	const mission_route::Position vehicle_position = vehicleOnFirstSegment();
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	request.home_altitude_amsl = 620.f;
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, 0);
	EXPECT_NEAR(plan.goal_position.alt, 660.f, kAltitudeTolerance); // 620 m home + 40 m relative
}

// ---- DO_JUMP handling ----

// Active jump identity must be empty or a valid mission item index.
TEST_F(MissionRoutePlannerTest, RejectsInvalidActiveJumpAnchorsAndClearsPlans)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
	};
	TestPlanner planner(mission);
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 0.f, kAlt);
	const mission_route::ActiveJumpAnchor invalid_anchors[] {{-2}, {3}};

	for (const mission_route::ActiveJumpAnchor &anchor : invalid_anchors) {
		mission_route::MissionResumeRequest mission_request = makeMissionResumeRequest(vehicle_position, 1);
		mission_request.active_jump_anchor = anchor;
		mission_route::MissionResumePlan mission_plan{};
		mission_plan.join_position = vehicle_position;
		mission_plan.first_mission_item_index = 1;
		ASSERT_TRUE(mission_plan.valid());

		const mission_route::FailureReason mission_status =
			planner.planMissionResumeJoin(mission_request, mission_plan);

		EXPECT_EQ(mission_status, mission_route::FailureReason::kInvalidRequest);
		EXPECT_FALSE(mission_plan.valid());
		EXPECT_EQ(mission_plan.first_mission_item_index, -1);
		EXPECT_TRUE(mission_plan.active_jump_anchor.empty());

		mission_route::RtlRouteRequest route_request = makeRtlRouteRequest(vehicle_position, 1);
		route_request.active_jump_anchor = anchor;
		mission_route::RtlRoutePlan route_plan{};
		route_plan.join_position = vehicle_position;
		route_plan.first_mission_item_index = 1;
		route_plan.goal_type = mission_route::GoalType::kMissionLand;
		route_plan.goal_position = vehicle_position;
		ASSERT_TRUE(route_plan.valid());

		const mission_route::FailureReason route_status = planner.planRtlRoute(route_request, route_plan);

		EXPECT_EQ(route_status, mission_route::FailureReason::kInvalidRequest);
		EXPECT_FALSE(route_plan.valid());
		EXPECT_EQ(route_plan.first_mission_item_index, -1);
		EXPECT_TRUE(route_plan.active_jump_anchor.empty());
		EXPECT_EQ(route_plan.goal_type, mission_route::GoalType::kNone);
	}
}

// A stored jump index is rejected if that mission command has changed.
TEST_F(MissionRoutePlannerTest, RejectsStaleJumpAnchorAfterCommandChanges)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 200.f, kAlt),
		makeDoJump(0, 3, 0),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 400.f, 200.f, kAlt),
	};
	TestPlanner planner(mission);
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt);
	mission_route::MissionResumeRequest mission_request = makeMissionResumeRequest(vehicle_position, 0);
	mission_request.active_jump_anchor = {3};
	mission_route::RtlRouteRequest route_request = makeRtlRouteRequest(vehicle_position, 0);
	route_request.active_jump_anchor = {3};

	mission[3].nav_cmd = NAV_CMD_DO_CHANGE_SPEED;
	planner.provider().setMissionItems(mission);

	mission_route::MissionResumePlan mission_plan{};
	mission_plan.join_position = vehicle_position;
	mission_plan.first_mission_item_index = 1;
	ASSERT_TRUE(mission_plan.valid());
	mission_route::RtlRoutePlan route_plan{};
	route_plan.join_position = vehicle_position;
	route_plan.first_mission_item_index = 1;
	route_plan.goal_type = mission_route::GoalType::kMissionLand;
	route_plan.goal_position = vehicle_position;
	ASSERT_TRUE(route_plan.valid());

	const mission_route::FailureReason mission_status =
		planner.planMissionResumeJoin(mission_request, mission_plan);
	const mission_route::FailureReason route_status = planner.planRtlRoute(route_request, route_plan);

	EXPECT_EQ(mission_status, mission_route::FailureReason::kInvalidRequest);
	EXPECT_FALSE(mission_plan.valid());
	EXPECT_EQ(mission_plan.first_mission_item_index, -1);
	EXPECT_TRUE(mission_plan.active_jump_anchor.empty());
	EXPECT_EQ(route_status, mission_route::FailureReason::kInvalidRequest);
	EXPECT_FALSE(route_plan.valid());
	EXPECT_EQ(route_plan.first_mission_item_index, -1);
	EXPECT_TRUE(route_plan.active_jump_anchor.empty());
	EXPECT_EQ(route_plan.goal_type, mission_route::GoalType::kNone);
}

// Mission completes the active repeat; RTL chooses the shorter exit from the same jump.
TEST_F(MissionRoutePlannerTest, MissionHonorsAndRtlIgnoresActiveJumpRepeats)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),     // 0
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),   // 1
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 200.f, kAlt), // 2
		makeDoJump(0, 3, 0),                                                // 3
		makePositionItemFromOffset(kBaseLat, kBaseLon, 400.f, 200.f, kAlt), // 4
	};
	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 205.f, 100.f, kAlt),
	};
	TestPlanner planner(mission, safe_points);

	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt);
	mission_route::MissionResumeRequest mission_request = makeMissionResumeRequest(vehicle_position, 0);
	mission_request.active_jump_anchor = {3};
	mission_route::RtlRouteRequest rtl_request = makeRtlRouteRequest(vehicle_position, 0);
	rtl_request.active_jump_anchor = {3};
	mission_route::MissionResumePlan mission_plan{};
	mission_route::RtlRoutePlan rtl_plan{};

	const mission_route::FailureReason mission_status = planner.planMissionResumeJoin(mission_request, mission_plan);
	const mission_route::FailureReason rtl_status = planner.planRtlRoute(rtl_request, rtl_plan);

	ASSERT_EQ(mission_status, mission_route::FailureReason::kNone)
			<< mission_route::failureReasonString(mission_status);
	ASSERT_EQ(rtl_status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(rtl_status);
	ASSERT_TRUE(mission_plan.active_jump_anchor.valid());
	EXPECT_EQ(mission_plan.active_jump_anchor.jump_item_index, 3);
	ASSERT_TRUE(rtl_plan.active_jump_anchor.valid());
	EXPECT_EQ(rtl_plan.active_jump_anchor.jump_item_index, 3);

	// Mission completes the active [2->0] jump before continuing toward the route end.
	EXPECT_EQ(mission_plan.first_mission_item_index, 0);
	EXPECT_FALSE(mission_plan.direction_reversed);

	// RTL ignores pending repeats and takes the cheaper reverse path to the safe point on [1->2].
	EXPECT_EQ(rtl_plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(rtl_plan.first_mission_item_index, 2);
	EXPECT_TRUE(rtl_plan.direction_reversed);
	EXPECT_EQ(rtl_plan.branch_off_mission_item_index, 1);

	// Return also ignores the repeat count for a VTOL.
	rtl_request.is_vtol = true;
	mission_route::RtlRoutePlan vtol_plan{};
	ASSERT_EQ(planner.planRtlRoute(rtl_request, vtol_plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(vtol_plan.first_mission_item_index, 2);
}

// Even an unusable jump defines the geometric search window, matching pre-flight projections.
// Once the vehicle flies the jump, the jump is also a usable branch-off.
TEST_F(MissionRoutePlannerTest, JumpDefinesSafePointProjectionWindow)
{
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 1000.f, kAlt),
		makeDoJump(0, 3, 0),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 1000.f, kAlt),
	};
	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 300.f, 300.f, kAlt),
	};
	TestPlanner planner(mission, safe_points);
	const mission_route::Position vehicle_position =
		makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt);
	mission_route::RtlRouteRequest request = makeRtlRouteRequest(vehicle_position, 1);
	request.safe_point_projection_search_distance_m = 0.f;
	mission_route::RtlRoutePlan plan{};

	// With zero margin only the jump remains. It cannot be used from the nominal vehicle segment.
	EXPECT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNoValidCandidateFound);
	EXPECT_FALSE(plan.valid());

	// A wider geometric window also admits the nominal leg, which has a usable return path.
	request.safe_point_projection_search_distance_m = 400.f;
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, 0);
	EXPECT_EQ(plan.branch_off_mission_item_index, 1);
	EXPECT_TRUE(plan.active_jump_anchor.empty());

	// Zero margin again, with the vehicle on the jump it flies: vehicle and safe point both project onto it.
	request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt), 0);
	request.active_jump_anchor = {3};
	request.safe_point_projection_search_distance_m = 0.f;
	ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, 0);
	EXPECT_EQ(plan.active_jump_anchor.jump_item_index, 3);
	EXPECT_TRUE(plan.direction_reversed);
	EXPECT_EQ(plan.first_mission_item_index, 2);
	EXPECT_EQ(plan.branch_off_mission_item_index, 2);
}

// Square A-B-C-D closed by a DO_JUMP from D back to A, then on to E.
static std::vector<mission_item_s> squareLoopMission()
{
	return {
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),     // 0 A
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 200.f, kAlt),   // 1 B
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 200.f, kAlt), // 2 C
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),   // 3 D
		makeDoJump(0, 3, 0),                                                // 4 jump D -> A
		makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt),   // 5 E
	};
}

// The closing edge bounds the window as before the flight, and on the vehicle's own loop it is also a branch-off.
// From just past D, corner D (102 m off) costs less than the edge (20 m off), but only a wide margin admits it.
TEST_F(MissionRoutePlannerTest, ActiveJumpStillNarrowsSafePointProjectionWindow)
{
	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 100.f, -20.f, kAlt),
	};
	TestPlanner planner(squareLoopMission(), safe_points);
	mission_route::RtlRouteRequest request =
		makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 199.f, 0.f, kAlt), 0);
	request.active_jump_anchor = {4};

	struct MarginCase {
		float margin_m;
		int32_t first_mission_item_index;
		int32_t branch_off_mission_item_index;
	};

	// 30 m: along the jump edge toward A. 200 m: back to D, then branch off at corner D on [D-E].
	for (const MarginCase &margin_case : {MarginCase{30.f, 0, 0}, MarginCase{200.f, 3, 5}}) {
		SCOPED_TRACE(::testing::Message() << "margin " << margin_case.margin_m);
		request.safe_point_projection_search_distance_m = margin_case.margin_m;
		mission_route::RtlRoutePlan plan{};
		const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

		ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
		ASSERT_TRUE(plan.valid());
		EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
		EXPECT_EQ(plan.safe_point_index, 0);
		EXPECT_EQ(plan.active_jump_anchor.jump_item_index, 4);
		EXPECT_FALSE(plan.direction_reversed);
		EXPECT_EQ(plan.first_mission_item_index, margin_case.first_mission_item_index);
		EXPECT_EQ(plan.branch_off_mission_item_index, margin_case.branch_off_mission_item_index);
	}
}

// A DO_JUMP over commands only: its edge [1->4] and the nominal leg [1->4] are twins. On either, the safe
// point branches off ahead on [1->4], not after flying to item 4 and back.
TEST_F(MissionRoutePlannerTest, ActiveJumpEdgeTwinBranchesOffAhead)
{
	mission_item_s speed_change{};
	speed_change.nav_cmd = NAV_CMD_DO_CHANGE_SPEED;
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),   // 0
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt), // 1
		speed_change,                                                     // 2 jump target
		makeDoJump(2, 2, 2),                                              // 3 exhausted, edge [1->4]
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt), // 4
	};
	std::vector<mission_item_s> safe_points{
		makeSafePointFromOffset(kBaseLat, kBaseLon, 175.f, 40.f, kAlt),
	};
	TestPlanner planner(mission, safe_points);
	mission_route::RtlRouteRequest request =
		makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 150.f, 5.f, kAlt), 4);

	for (const int32_t anchor : {3, -1}) {
		SCOPED_TRACE(::testing::Message() << "anchor " << anchor);
		request.active_jump_anchor = {anchor};
		mission_route::RtlRoutePlan plan{};
		const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

		ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
		ASSERT_TRUE(plan.valid());
		EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
		EXPECT_EQ(plan.active_jump_anchor.jump_item_index, anchor);
		EXPECT_FALSE(plan.direction_reversed);
		EXPECT_EQ(plan.first_mission_item_index, 4);
		EXPECT_EQ(plan.branch_off_mission_item_index, 4);
	}
}

// ---- Realistic dataset scenarios ----

struct DatasetScenario {
	const char *name;
	bool corner_mission; // otherwise the default mission
	mission_route::Position vehicle_position;
	int32_t mission_index;
	float velocity_north;
	float velocity_east;
	bool is_fixed_wing;
	bool flying_reverse;
	int32_t active_jump_item_index; // -1: no jump flown
	int expected_safe_point_index;
	int expected_reversed; // -1: not checked
	int32_t expected_branch_off_index; // -1: not checked
};

class MissionRoutePlannerDatasetTest : public ::testing::Test,
	public ::testing::WithParamInterface<DatasetScenario> {};

TEST_P(MissionRoutePlannerDatasetTest, SelectsExpectedRally)
{
	const DatasetScenario &scenario = GetParam();
	TestPlanner planner(scenario.corner_mission ? corner_dataset::mission() : default_dataset::mission(),
			    scenario.corner_mission ? corner_dataset::safePoints() : default_dataset::safePoints());

	mission_route::RtlRouteRequest request = makeRtlRouteRequest(scenario.vehicle_position, scenario.mission_index);
	request.velocity_ne_m_s = {scenario.velocity_north, scenario.velocity_east};
	request.is_fixed_wing = scenario.is_fixed_wing;
	request.current_route_direction_reversed = scenario.flying_reverse;
	request.active_jump_anchor = {scenario.active_jump_item_index};
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, scenario.expected_safe_point_index);
	EXPECT_TRUE(plan.goal_position.valid());
	EXPECT_EQ(plan.active_jump_anchor.jump_item_index, scenario.active_jump_item_index);

	if (scenario.expected_reversed >= 0) {
		EXPECT_EQ(plan.direction_reversed, scenario.expected_reversed == 1);
	}

	if (scenario.expected_branch_off_index >= 0) {
		EXPECT_EQ(plan.branch_off_mission_item_index, scenario.expected_branch_off_index);
		EXPECT_TRUE(plan.branch_off_position.valid());
	}
}

static constexpr float kVelDiag{corner_dataset::kVelDiag};

INSTANTIATE_TEST_SUITE_P(Datasets, MissionRoutePlannerDatasetTest, ::testing::Values(
// Loop case where the cheapest path is nominal: rally 3, branch-off on [7-9].
// A safe point lies on the active jump segment 7->2 while the vehicle is inside that loop.
DatasetScenario{
	"LoopScenarioSelectsRally3OnSegment7To9", true, {46.10225, 2.31670, kAlt + 150.f}, 7,
	kVelDiag, kVelDiag, false, false, 8, 3, -1, 9
},
// MC picks the closest rally even when it is behind the vehicle (rally 1, reversed).
DatasetScenario{
	"DefaultMissionClosestBehindReverseMC", false, {46.10508903154495, 2.302372024012729, 463.f}, 2,
	15.f, 15.f, false, false, -1, 1, 1, -1
},
// MC picks the closest rally when it is ahead (rally 0).
DatasetScenario{
	"DefaultMissionClosestForwardAheadMC", false, {46.10795279737903, 2.299475977516394, 454.4f}, 5,
	15.f, -15.f, false, false, -1, 0, 0, -1
},
// All rallies are behind, so MC picks the closest one in reverse (rally 0).
DatasetScenario{
	"DefaultMissionAllBehindMC", false, {46.112843317707494, 2.3059421291432525, 455.4f}, 15,
	15.f, 15.f, false, false, -1, 0, 1, -1
},
// On the corner mission, MC picks the closest rally in reverse (rally 1).
DatasetScenario{
	"CornerMissionRallyOnCornerMC", true, {46.103348739288705, 2.3235968076446945, 600.f}, 2,
	-kVelDiag, -kVelDiag, false, false, -1, 1, 1, -1
},
// Same vehicle as above as FW: it picks the route-nearer rally 0 and branches off on [4-5].
DatasetScenario{
	"CornerMissionCornerProjectionHandledFW", true, {46.103348739288705, 2.3235968076446945, 600.f}, 2,
	-kVelDiag, -kVelDiag, true, false, -1, 0, 0, 5
},
// Near a transition boundary, a rally with an invalid loop candidate still wins via its nominal projection (rally 3).
DatasetScenario{
	"CornerMissionBackNoTransitionMC", true, {46.102107841234414, 2.31680521490218, 650.f}, 7,
	kVelDiag, -kVelDiag, false, false, -1, 3, -1, -1
},
// Small end-of-mission segments must not hide valid rally points (rally 5).
DatasetScenario{
	"CornerMissionSmallSegmentFrontMC", true, {46.10361319095525, 2.3183349874167636, 510.f}, 13,
	kVelDiag, kVelDiag, false, false, -1, 5, -1, -1
},
// Reverse-flight corner case: rally 2, branch-off on [5-7].
DatasetScenario{
	"CornerMissionReverseCornerScenarioSelectsRally2OnSegment5To7", true, {46.10205080248656, 2.318838207366314, 650.f}, 5,
	-kVelDiag, -kVelDiag, false, true, -1, 2, -1, 7
},
// A rally can branch from a stacked zero-length LAND segment.
DatasetScenario{
	"CornerMissionLandCornerScenarioSelectsRally6OnSegment14To15", true, {46.10368934085859, 2.3183612137416754, 510.f}, 13,
	kVelDiag, kVelDiag, true, false, -1, 6, -1, 15
}), [](const ::testing::TestParamInfo<DatasetScenario> &param_info)
{
	return param_info.param.name;
});

enum class UturnVehicle { Multicopter, FixedWing, TransitionToFw };

struct UturnPenaltyCase {
	const char *name;
	UturnVehicle vehicle;
	float velocity_north;
	float velocity_east;
	int expected_safe_point_index;
	bool expected_reversed;
};

class MissionRoutePlannerUturnPenaltyTest : public ::testing::Test,
	public ::testing::WithParamInterface<UturnPenaltyCase> {};

TEST_P(MissionRoutePlannerUturnPenaltyTest, SelectsRallyAccordingToUturnPenalty)
{
	const UturnPenaltyCase &scenario = GetParam();
	TestPlanner planner(uturn_penalty_dataset::mission(), uturn_penalty_dataset::safePoints());

	const mission_route::Position vehicle_position = uturn_penalty_dataset::vehiclePosition();
	mission_route::RtlRouteRequest request =
		makeRtlRouteRequest(vehicle_position, uturn_penalty_dataset::kMissionIndex);
	request.is_fixed_wing = scenario.vehicle == UturnVehicle::FixedWing;
	request.in_transition_to_fw = scenario.vehicle == UturnVehicle::TransitionToFw;
	request.velocity_ne_m_s = {scenario.velocity_north, scenario.velocity_east};
	mission_route::RtlRoutePlan plan{};

	const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_EQ(plan.goal_type, mission_route::GoalType::kSafePoint);
	EXPECT_EQ(plan.safe_point_index, scenario.expected_safe_point_index);
	EXPECT_EQ(plan.direction_reversed, scenario.expected_reversed);
}

INSTANTIATE_TEST_SUITE_P(UturnPenalty, MissionRoutePlannerUturnPenaltyTest, ::testing::Values(
// FW penalty: closer reverse rally A is dropped for the farther forward rally B.
UturnPenaltyCase{
	"FixedWingPenaltySelectsForwardOverCloserReverse",
	UturnVehicle::FixedWing, 15.f, 0.f, 1, false
},
// A VTOL already transitioning to FW applies the same penalty as a fixed-wing.
UturnPenaltyCase{
	"TransitionToFwUsesFixedWingPenalty",
	UturnVehicle::TransitionToFw, 15.f, 0.f, 1, false
},
// MC has no penalty, so it keeps the closest (reverse) rally A.
UturnPenaltyCase{
	"MulticopterNoPenaltySelectsClosestReverse",
	UturnVehicle::Multicopter, 15.f, 0.f, 0, true
},
// Without a usable velocity, FW cannot detect a u-turn and falls back to the closest rally A.
UturnPenaltyCase{
	"FixedWingInvalidVelocitySelectsClosestReverse",
	UturnVehicle::FixedWing, NAN, NAN, 0, true
},
// Velocity orthogonal to the route is not a u-turn, so no penalty is applied.
UturnPenaltyCase{
	"FixedWingOrthogonalVelocityHasNoUturn",
	UturnVehicle::FixedWing, 0.f, 15.f, 0, true
}), [](const ::testing::TestParamInfo<UturnPenaltyCase> &param_info)
{
	return param_info.param.name;
});

// ---- VTOL transition actions ----

// U-turn penalty mission (straight north, rallies behind and ahead), with an optional
// DO_VTOL_TRANSITION inserted at index 1 so every segment past the takeoff shares its state.
static std::vector<mission_item_s> uturnMissionWithTransition(uint8_t transition_target)
{
	std::vector<mission_item_s> mission = uturn_penalty_dataset::mission();

	if (transition_target != kVtolUndefined) {
		mission.insert(mission.begin() + 1, makeVtolTransitionItem(transition_target));
	}

	return mission;
}

// MC segments and MC vehicles never take the u-turn penalty: the vehicle is, or will be, in MC
// for the turn. A back transition reports as MC (Commander sets the rotary-wing type), so the MC
// rows cover it. FW keeps the penalty only toward FW or unknown segments. Plans also expose the
// transition missed at branch-in.
TEST_F(MissionRoutePlannerTest, VtolUturnPenaltyAcrossTransitionStates)
{
	struct VtolUturnCase {
		const char *name;
		bool is_vtol;
		bool is_fixed_wing;
		bool in_transition_to_fw;
		uint8_t transition_target; // kVtolUndefined = no transition item in the mission
		int expected_safe_point_index;
		bool expected_reversed;
		mission_route::VtolTransitionAction expected_action;
		bool start_in_hover{false};
	};

	using Action = mission_route::VtolTransitionAction;

	const VtolUturnCase cases[] = {
		// FW on an MC segment: no penalty (a u-turn would BT + FT, then re-BT at the segment).
		{"FwOnMcSegmentSkipsPenalty", true, true, false, kVtolMc, 0, true, Action::kBackTransition},
		// Already transitioning: brake now, without a second request at the join.
		{"TransitionToFwOnMcSegmentSkipsPenalty", true, false, true, kVtolMc, 0, true, Action::kNone, true},
		// MC never u-turns and needs no transition for an MC segment.
		{"McOnMcSegmentNoPenaltyNoAction", true, false, false, kVtolMc, 0, true, Action::kNone},
		// MC toward a FW segment: still no penalty, the front transition comes at branch-in.
		{"McOnFwSegmentRequestsFrontTransition", true, false, false, kVtolFw, 0, true, Action::kFrontTransition},
		// Without transition items, the vehicle stays in MC and keeps the closest route.
		{"McWithUndefinedSegmentStateNoAction", true, false, false, kVtolUndefined, 0, true, Action::kNone},
		// FW on a FW segment: penalty applies, nothing to transition.
		{"FwOnFwSegmentKeepsPenalty", true, true, false, kVtolFw, 1, false, Action::kNone},
		// Unknown segment state never suppresses the penalty or requests a transition.
		{"FwWithUnknownSegmentStateKeepsPenalty", true, true, false, kVtolUndefined, 1, false, Action::kNone},
		// Non-VTOL: the segment state stays unresolved, so transition items change nothing.
		{"NonVtolKeepsPenaltyOnMcSegment", false, true, false, kVtolMc, 1, false, Action::kNone},
	};

	for (const VtolUturnCase &test_case : cases) {
		SCOPED_TRACE(test_case.name);
		TestPlanner planner(uturnMissionWithTransition(test_case.transition_target),
				    uturn_penalty_dataset::safePoints());

		// The inserted transition item shifts the targeted waypoint by one.
		const int32_t mission_index = (test_case.transition_target == kVtolUndefined) ? 1 : 2;
		mission_route::RtlRouteRequest request =
			makeRtlRouteRequest(uturn_penalty_dataset::vehiclePosition(), mission_index);
		request.is_vtol = test_case.is_vtol;
		request.is_fixed_wing = test_case.is_fixed_wing;
		request.in_transition_to_fw = test_case.in_transition_to_fw;
		request.velocity_ne_m_s = {15.f, 0.f};
		mission_route::RtlRoutePlan plan{};

		const mission_route::FailureReason status = planner.planRtlRoute(request, plan);

		ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
		EXPECT_EQ(plan.safe_point_index, test_case.expected_safe_point_index);
		EXPECT_EQ(plan.direction_reversed, test_case.expected_reversed);
		EXPECT_EQ(plan.vtol_transition_action, test_case.expected_action);
		EXPECT_EQ(plan.start_in_hover, test_case.start_in_hover);
	}
}

// A MC VTOL resuming onto a FW segment gets the missing front transition in the resume plan.
TEST_F(MissionRoutePlannerTest, MissionResumePlanRequestsFrontTransitionOnFwSegment)
{
	TestPlanner planner(uturnMissionWithTransition(kVtolFw));

	mission_route::MissionResumeRequest request =
		makeMissionResumeRequest(uturn_penalty_dataset::vehiclePosition(), 2);
	request.is_vtol = true;
	mission_route::MissionResumePlan plan{};

	ASSERT_EQ(planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.vtol_transition_action, mission_route::VtolTransitionAction::kFrontTransition);

	// Same vehicle without the VTOL capability gets no transition request.
	request.is_vtol = false;

	ASSERT_EQ(planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.vtol_transition_action, mission_route::VtolTransitionAction::kNone);
}

// Returning to the initial route prefix restores the mode before its first transition.
TEST_F(MissionRoutePlannerTest, MissionAndRtlJoinInferModeBeforeFirstTransition)
{
	for (const uint8_t transition_target : {kVtolFw, kVtolMc}) {
		SCOPED_TRACE(static_cast<int>(transition_target));
		TestPlanner planner({
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 500.f, 0.f, kAlt),
			makeVtolTransitionItem(transition_target),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 700.f, 0.f, kAlt),
		}, {
			makeSafePointFromOffset(kBaseLat, kBaseLon, 450.f, 20.f, kAlt),
		});
		const mission_route::Position vehicle_position =
			makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 20.f, kAlt);
		const bool is_fixed_wing = transition_target == kVtolFw;
		const auto expected_action = is_fixed_wing ? mission_route::VtolTransitionAction::kBackTransition :
					     mission_route::VtolTransitionAction::kFrontTransition;
		mission_route::MissionResumeRequest resume_request = makeMissionResumeRequest(vehicle_position, 1);
		resume_request.is_vtol = true;
		resume_request.is_fixed_wing = is_fixed_wing;
		mission_route::MissionResumePlan resume_plan{};

		ASSERT_EQ(planner.planMissionResumeJoin(resume_request, resume_plan), mission_route::FailureReason::kNone);
		ASSERT_TRUE(resume_plan.valid());
		EXPECT_EQ(resume_plan.first_mission_item_index, 1);
		EXPECT_EQ(resume_plan.vtol_transition_action, expected_action);

		mission_route::RtlRouteRequest rtl_request = makeRtlRouteRequest(vehicle_position, 1);
		rtl_request.is_vtol = true;
		rtl_request.is_fixed_wing = is_fixed_wing;
		mission_route::RtlRoutePlan rtl_plan{};

		ASSERT_EQ(planner.planRtlRoute(rtl_request, rtl_plan), mission_route::FailureReason::kNone);
		ASSERT_TRUE(rtl_plan.valid());
		EXPECT_FALSE(rtl_plan.skipsRoute());
		EXPECT_EQ(rtl_plan.first_mission_item_index, 1);
		EXPECT_EQ(rtl_plan.vtol_transition_action, expected_action);
	}
}

// Within the acceptance radius (10 m) past its waypoint, a current command runs again there, in the flight mode in which the
// mission arrives there. Example: the operator paused with the winch out, and changed to forward flight.
TEST_F(MissionRoutePlannerTest, CurrentCommandRunsAgainInItsFlightMode)
{
	using Action = mission_route::VtolTransitionAction;
	const auto item = [](float north_m, uint16_t nav_cmd = NAV_CMD_WAYPOINT) {
		return makePositionItemFromOffset(kBaseLat, kBaseLon, north_m, 0.f, kAlt, nav_cmd);
	};
	mission_item_s winch{};
	winch.nav_cmd = NAV_CMD_DO_WINCH;

	// The winch (3) runs in hover at 200 m, then the mission changes to forward flight.
	TestPlanner delivery({
		item(0.f, NAV_CMD_VTOL_TAKEOFF), makeVtolTransitionItem(kVtolMc), item(200.f), winch, makeVtolTransitionItem(kVtolFw), item(1000.f),
	});
	// The delay (2) runs in forward flight at 1000 m.
	mission_item_s delay{};
	delay.nav_cmd = NAV_CMD_DELAY;
	TestPlanner delay_in_forward_flight({item(0.f, NAV_CMD_VTOL_TAKEOFF), item(1000.f), delay, item(6000.f)});
	// The mission arrives at 1000 m in forward flight, then changes to hover (2).
	TestPlanner change_to_hover({item(0.f, NAV_CMD_VTOL_TAKEOFF), item(1000.f), makeVtolTransitionItem(kVtolMc), item(1200.f)});

	struct Row {
		const char *name;
		TestPlanner &planner;
		int32_t current_item;
		float along_m; // 5 m beside the route
		bool in_forward_flight;
		int32_t first_item;
		Action action;
	};

	const Row rows[] {
		{"hover, 3 m past the winch", delivery, 3, 203.f, false, 2, Action::kNone},
		{"hover, 11 m past the winch, which is skipped", delivery, 3, 211.f, false, 5, Action::kFrontTransition},
		{"forward flight, 3 m before the winch", delivery, 3, 197.f, true, 2, Action::kBackTransition},
		{"forward flight, 3 m past the winch", delivery, 3, 203.f, true, 2, Action::kBackTransition},
		{"forward flight, 3 m past the delay", delay_in_forward_flight, 2, 1003.f, true, 1, Action::kNone},
		{"hover, 3 m past the delay", delay_in_forward_flight, 2, 1003.f, false, 1, Action::kFrontTransition},
		{"forward flight, 3 m past the waypoint before the change to hover", change_to_hover, 2, 1003.f, true, 1, Action::kNone},
		{"hover, 3 m past the waypoint before the change to hover", change_to_hover, 2, 1003.f, false, 1, Action::kFrontTransition},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		auto request = makeMissionResumeRequest(makePositionFromOffset(kBaseLat, kBaseLon, row.along_m, 5.f, kAlt), row.current_item);
		request.is_vtol = true;
		request.is_fixed_wing = row.in_forward_flight;
		mission_route::MissionResumePlan plan{};
		ASSERT_EQ(row.planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.first_mission_item_index, row.first_item);
		EXPECT_EQ(plan.vtol_transition_action, row.action);
	}
}

// The jump leg is flown in fixed-wing mode, but the VTOL arrives at the winch in hover.
// Halfway along the jump, continuing around the loop adds 400 m compared with returning to the winch.
TEST_F(MissionRoutePlannerTest, VtolRejoinsJumpInTheModeOfTheSelectedWaypoint)
{
	using Action = mission_route::VtolTransitionAction;
	const auto item = [](float north_m, float east_m) {
		return makePositionItemFromOffset(kBaseLat, kBaseLon, north_m, east_m, kAlt);
	};
	mission_item_s winch{};
	winch.nav_cmd = NAV_CMD_DO_WINCH;

	// Pause during the winch command, then move 9 m along the jump leg before resuming.
	const float near_winch = 200.f - 9.f * M_SQRT1_2_F;
	const auto before_jump = makeMissionResumeRequest(makePositionFromOffset(kBaseLat, kBaseLon, near_winch, near_winch, kAlt), 4);
	auto on_jump = makeMissionResumeRequest(makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt), 0);
	on_jump.active_jump_anchor = {6};

	struct Row {
		const char *name;
		const mission_route::MissionResumeRequest &paused;
		uint16_t flown_repeats;
		bool in_forward_flight;
		float penalty_m;
		int32_t first_item;
		Action action;
	};

	const Row rows[] {
		{"hover, interrupted winch, repeat left", before_jump, 1, false, 500.f, 0, Action::kFrontTransition},
		{"hover, repeat left", on_jump, 1, false, 500.f, 0, Action::kFrontTransition},
		{"hover, no repeats", on_jump, 2, false, 500.f, 3, Action::kNone},
		{"forward flight, cheaper to turn back", on_jump, 2, true, 300.f, 3, Action::kBackTransition},
		{"forward flight, cheaper to continue", on_jump, 2, true, 500.f, 0, Action::kNone},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		TestPlanner planner({
			item(0.f, 0.f), item(200.f, 0.f), makeVtolTransitionItem(kVtolMc), item(200.f, 200.f),
			winch, makeVtolTransitionItem(kVtolFw), makeDoJump(0, 2, row.flown_repeats), item(400.f, 200.f),
		});
		auto request = row.paused;
		request.is_vtol = true;
		request.is_fixed_wing = row.in_forward_flight;
		request.velocity_ne_m_s = {-10.f, -10.f};
		request.fw_u_turn_penalty_m = row.penalty_m;

		// Pause again before reaching the selected waypoint. The same jump leg must still have priority.
		for (int i = 0; i < 2; ++i) {
			mission_route::MissionResumePlan plan{};
			ASSERT_EQ(planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
			EXPECT_EQ(plan.active_jump_anchor.jump_item_index, 6);
			EXPECT_EQ(plan.first_mission_item_index, row.first_item);
			EXPECT_EQ(plan.vtol_transition_action, row.action);
			request.mission_index = plan.first_mission_item_index;
			request.active_jump_anchor = plan.active_jump_anchor;
		}
	}
}

TEST_F(MissionRoutePlannerTest, RejoinsInForwardFlightEvenNearABackTransitionOrLanding)
{
	const auto item = [](float north_m, uint16_t nav_cmd = NAV_CMD_WAYPOINT) {
		return makePositionItemFromOffset(kBaseLat, kBaseLon, north_m, 0.f, kAlt, nav_cmd);
	};

	// Forward flight to 1000 m, a delivery in hover at 1200 m, then forward flight to the landing at 3000 m.
	TestPlanner planner({
		item(0.f, NAV_CMD_VTOL_TAKEOFF), item(1000.f), makeVtolTransitionItem(kVtolMc), item(1200.f),
		makeVtolTransitionItem(kVtolFw), item(2900.f), item(3000.f, NAV_CMD_VTOL_LAND),
	});

	struct Row {
		const char *name;
		float along_m; // 5 m beside the route
		int32_t first_item;
	};

	constexpr Row rows[] {
		{"100 m before the change to hover", 900.f, 1},
		{"15 m before the landing", 2985.f, 6},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		auto request = makeMissionResumeRequest(makePositionFromOffset(kBaseLat, kBaseLon, row.along_m, 5.f, kAlt), row.first_item);
		request.is_vtol = true;
		mission_route::MissionResumePlan plan{};
		ASSERT_EQ(planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.first_mission_item_index, row.first_item);
		EXPECT_EQ(plan.vtol_transition_action, mission_route::VtolTransitionAction::kFrontTransition);
	}
}

// A short fixed-wing leg still calls for a front transition. Within the waypoint acceptance radius,
// Return can skip a regular waypoint but must keep a landing or a change to hover.
TEST_F(MissionRoutePlannerTest, ReturnFollowsThePlannedModeOnShortLegs)
{
	using Action = mission_route::VtolTransitionAction;
	using Goal = mission_route::GoalType;
	mission_item_s speed_change{};
	speed_change.nav_cmd = NAV_CMD_DO_CHANGE_SPEED;
	std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt, NAV_CMD_VTOL_TAKEOFF),
		speed_change,
		makePositionItemFromOffset(kBaseLat, kBaseLon, 600.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1500.f, 0.f, kAlt),
		makeVtolTransitionItem(vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1700.f, 0.f, kAlt),
		makeVtolTransitionItem(vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 2600.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 3100.f, 0.f, kAlt - 50.f, NAV_CMD_VTOL_LAND),
	};
	const std::vector<mission_item_s> south{makeSafePointFromOffset(kBaseLat, kBaseLon, 1000.f, 100.f, kAlt - 50.f)};
	const std::vector<mission_item_s> north{makeSafePointFromOffset(kBaseLat, kBaseLon, 2900.f, 100.f, kAlt - 50.f)};
	const std::vector<mission_item_s> behind_waypoint{makeSafePointFromOffset(kBaseLat, kBaseLon, 500.f, 50.f, kAlt - 50.f)};
	const std::vector<mission_item_s> none{};

	struct Row {
		const char *name;
		const std::vector<mission_item_s> &rally_points;
		float along_m;
		int32_t mission_index;
		Goal goal;
		Action action;
		bool lands_as_fixed_wing;
		int32_t first_item;
		bool in_forward_flight{false};
		uint16_t landing_cmd{NAV_CMD_VTOL_LAND};
	};

	const Row rows[] {
		{"15 m before the landing", none, 3085.f, 8, Goal::kMissionLand, Action::kFrontTransition, false, 8},
		{"5 m before the landing, keep the landing item", none, 3095.f, 8, Goal::kMissionLand, Action::kNone, false, 8},
		{"VTOL_LAND, NAV_FORCE_VT 0", none, 3000.f, 8, Goal::kMissionLand, Action::kFrontTransition, true, 8},
		{"LAND, NAV_FORCE_VT 1", none, 3000.f, 8, Goal::kMissionLand, Action::kFrontTransition, false, 8, false, NAV_CMD_LAND},
		{"LAND, NAV_FORCE_VT 0", none, 3000.f, 8, Goal::kMissionLand, Action::kNone, true, 8, false, NAV_CMD_LAND},
		{"rally point beside the last leg, NAV_FORCE_VT 0", north, 2800.f, 8, Goal::kSafePoint, Action::kFrontTransition, true, 8, false, NAV_CMD_LAND},
		{"short leg to Home", none, 100.f, 2, Goal::kHome, Action::kFrontTransition, false, 0},
		{"15 m before a change to hover", north, 1485.f, 3, Goal::kSafePoint, Action::kFrontTransition, false, 3},
		{"5 m before a change to hover", north, 1495.f, 3, Goal::kSafePoint, Action::kNone, false, 3},
		{"15 m before a change to hover, backward", south, 1715.f, 7, Goal::kSafePoint, Action::kFrontTransition, false, 5},
		{"5 m before a change to hover, backward", south, 1705.f, 7, Goal::kSafePoint, Action::kNone, false, 5},
		{"250 m to the goal, backward past a waypoint", behind_waypoint, 700.f, 3, Goal::kSafePoint, Action::kFrontTransition, false, 2},
		{"above a waypoint, flown past", south, 600.f, 3, Goal::kSafePoint, Action::kFrontTransition, false, 3},
		{"15 m before a waypoint", south, 585.f, 2, Goal::kSafePoint, Action::kFrontTransition, false, 2},
		{"5 m before a waypoint", south, 595.f, 2, Goal::kSafePoint, Action::kFrontTransition, false, 3},
		{"5 m before a waypoint, backward", south, 2605.f, 8, Goal::kSafePoint, Action::kFrontTransition, false, 5},
		{"5 m before a waypoint, still on the leg in hover", none, 1695.f, 5, Goal::kMissionLand, Action::kNone, false, 5},
		{"the same in forward flight", none, 1695.f, 5, Goal::kMissionLand, Action::kBackTransition, false, 5, true},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		mission[8].nav_cmd = row.landing_cmd;
		TestPlanner planner(mission, row.rally_points);
		auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, row.along_m, -20.f, kAlt), row.mission_index);
		request.is_vtol = true;
		request.is_fixed_wing = row.in_forward_flight;
		request.lands_as_fixed_wing = row.lands_as_fixed_wing;
		setHome(request, 0.f, -100.f, kAlt - 50.f);
		mission_route::RtlRoutePlan plan{};
		ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		ASSERT_TRUE(plan.valid());
		EXPECT_EQ(plan.goal_type, row.goal);
		EXPECT_FALSE(plan.skipsRoute());
		EXPECT_EQ(plan.vtol_transition_action, row.action);
		EXPECT_EQ(plan.first_mission_item_index, row.first_item);
		// Also in hover it joins the route where it is, not at the start of the last leg.
		EXPECT_NEAR(plan.join_position.lat, request.vehicle_position.lat, 1e-6);
	}
}

// Return skips the speed change and DO_JUMP even when the jump has repeats left.
TEST_F(MissionRoutePlannerTest, FrontTransitionSkipsCommandsInBothDirections)
{
	mission_item_s speed_change{};
	speed_change.nav_cmd = NAV_CMD_DO_CHANGE_SPEED;
	const std::vector<mission_item_s> mission{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt, NAV_CMD_VTOL_TAKEOFF),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 600.f, 0.f, kAlt),
		speed_change,
		makeDoJump(0, 2, 0),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1500.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 2100.f, 0.f, kAlt, NAV_CMD_VTOL_LAND),
	};
	TestPlanner planner(mission, {makeSafePointFromOffset(kBaseLat, kBaseLon, 1000.f, 100.f, kAlt - 50.f)});

	for (bool reverse : {false, true}) {
		SCOPED_TRACE(reverse);
		const float along_m = reverse ? 1505.f : 595.f;
		auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, along_m, -20.f, kAlt), reverse ? 5 : 1);
		request.is_vtol = true;
		mission_route::RtlRoutePlan plan{};
		ASSERT_EQ(planner.planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.direction_reversed, reverse);
		EXPECT_EQ(plan.vtol_transition_action, mission_route::VtolTransitionAction::kFrontTransition);
		EXPECT_EQ(plan.first_mission_item_index, reverse ? 1 : 4);
	}
}

// ---- U-turn before the branch-in point ----

// Forward flight 3000 m north, then the landing 1000 m farther. The vehicle joins 1000 m along the first leg.
class MissionRouteUTurnTest : public ::testing::Test
{
protected:
	using UTurnType = mission_route::UTurnType;

	static std::vector<mission_item_s> northMission(uint16_t land_cmd = NAV_CMD_VTOL_LAND)
	{
		return {
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt, NAV_CMD_VTOL_TAKEOFF),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 3000.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 4000.f, 0.f, kAlt, land_cmd),
		};
	}

	// In forward flight at 15 m/s, with a loiter radius of 80 m, in calm air.
	template<typename Request>
	static void setForwardFlight(Request &request, bool is_vtol, float velocity_north, float velocity_east)
	{
		request.is_vtol = is_vtol;
		request.is_fixed_wing = true;
		request.velocity_ne_m_s = {velocity_north, velocity_east};
		request.acceptance_radius_m = 34.f;
		request.loiter_radius_m = 80.f;
		request.braking_distance_m = 56.f;
		request.wind_ne_m_s = {0.f, 0.f};
	}

	static mission_route::MissionResumeRequest flyingSouth(bool is_vtol, float east_m = 0.f, float climb_m = 0.f)
	{
		auto request = makeMissionResumeRequest(makePositionFromOffset(kBaseLat, kBaseLon, 1000.f, east_m, kAlt + climb_m), 1);
		setForwardFlight(request, is_vtol, -15.f, 0.f);
		return request;
	}

	static mission_route::UTurn circleAt(float north_m, float east_m, float radius_m)
	{
		return {UTurnType::kCircle, makePositionFromOffset(kBaseLat, kBaseLon, north_m, east_m, kAlt), radius_m};
	}

	static void expectPosition(const mission_route::Position &position, float north_m, float east_m, float altitude)
	{
		const mission_route::Position expected = makePositionFromOffset(kBaseLat, kBaseLon, north_m, east_m, altitude);
		EXPECT_LT(get_distance_to_next_waypoint(position.lat, position.lon, expected.lat, expected.lon), 0.5f);
		EXPECT_NEAR(position.alt, expected.alt, 0.1f);
	}

	VectorProvider _provider{makeRouteProvider(northMission())};
	RecordingPathChecker _checker;
	MissionRoutePlanner _planner{_provider, &_checker};
};

// WHY: in forward flight, a vehicle that flies away from the route needs space to turn around.
// WHAT: more than 90° off, it turns first. Within the loiter radius beside the leg, the direction of the leg counts, farther away
// the direction to the branch-in point. In hover it turns on the spot.
TEST_F(MissionRouteUTurnTest, TurnsWhenItFliesAwayFromTheRoute)
{
	enum class Vehicle { kAirplane, kForwardFlight, kFrontTransition, kHover, kMulticopter };

	struct Row {
		const char *name;
		Vehicle vehicle;
		float east_m;
		float velocity_north;
		float velocity_east;
		UTurnType u_turn;
		float join_north_m{1000.f};
	};

	const Row rows[] {
		{"airplane, against the leg", Vehicle::kAirplane, 0.f, -15.f, 0.f, UTurnType::kCircle},
		{"VTOL, against the leg", Vehicle::kForwardFlight, 0.f, -15.f, 0.f, UTurnType::kCircle},
		{"VTOL in a front transition, against the leg", Vehicle::kFrontTransition, 0.f, -15.f, 0.f, UTurnType::kHover},
		{"VTOL in hover, against the leg", Vehicle::kHover, 0.f, -15.f, 0.f, UTurnType::kNone},
		{"multicopter, against the leg", Vehicle::kMulticopter, 0.f, -15.f, 0.f, UTurnType::kNone},
		{"along the leg", Vehicle::kForwardFlight, 0.f, 15.f, 0.f, UTurnType::kNone},
		{"89 degrees off", Vehicle::kForwardFlight, 0.f, 0.3f, 15.f, UTurnType::kNone},
		{"91 degrees off", Vehicle::kForwardFlight, 0.f, -0.3f, 15.f, UTurnType::kCircle},
		{"78 m beside, against the leg and towards it", Vehicle::kForwardFlight, 78.f, -15.f, -1.f, UTurnType::kCircle},
		{"82 m beside, against the leg and towards it", Vehicle::kForwardFlight, 82.f, -15.f, -1.f, UTurnType::kNone},
		{"78 m beside, along the leg and away from it", Vehicle::kForwardFlight, 78.f, 15.f, 1.f, UTurnType::kNone},
		{"82 m beside, along the leg and away from it", Vehicle::kForwardFlight, 82.f, 15.f, 1.f, UTurnType::kCircle, 1095.8f},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		auto request = flyingSouth(row.vehicle != Vehicle::kAirplane && row.vehicle != Vehicle::kMulticopter, row.east_m);
		request.is_fixed_wing = row.vehicle == Vehicle::kAirplane || row.vehicle == Vehicle::kForwardFlight;
		request.in_transition_to_fw = row.vehicle == Vehicle::kFrontTransition;
		request.velocity_ne_m_s = {row.velocity_north, row.velocity_east};
		mission_route::MissionResumePlan plan{};
		ASSERT_EQ(_planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.u_turn.type, row.u_turn);
		// Also after the turn it joins the route where it was, or beside the centre of its circle if that comes later.
		expectPosition(plan.join_position, row.join_north_m, 0.f, kAlt);
	}
}

// Within the acceptance radius of its landing, the vehicle lands without a branch-in point, so there is nothing to turn to.
TEST_F(MissionRouteUTurnTest, NoTurnNextToTheLanding)
{
	for (const float to_landing_m : {30.f, 40.f}) {
		SCOPED_TRACE(to_landing_m);
		auto request = flyingSouth(true);
		request.vehicle_position = makePositionFromOffset(kBaseLat, kBaseLon, 4000.f - to_landing_m, 0.f, kAlt);
		request.mission_index = 2;
		mission_route::MissionResumePlan plan{};
		ASSERT_EQ(_planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.use_current_altitude, to_landing_m < 34.f);
		EXPECT_EQ(plan.u_turn.type, to_landing_m < 34.f ? UTurnType::kNone : UTurnType::kCircle);
	}
}

// WHY: the place of the turn is known before it starts.
// WHAT: a clockwise circle, its centre 1.2 times the larger of radius and acceptance radius ahead. It climbs to a higher branch-in
// point, and keeps the altitude above a lower one, unless that is within the acceptance radius (34 m).
TEST_F(MissionRouteUTurnTest, CircleLiesAheadAndClimbs)
{
	struct Row {
		const char *name;
		float east_m;
		float climb_m;
		float acceptance_radius_m;
		float ahead_m;
		float circle_climb_m;
	};

	const Row rows[] {
		{"at the altitude of the route", 40.f, 0.f, 34.f, 96.f, 0.f},
		{"60 m below the route", 40.f, -60.f, 34.f, 96.f, 0.f},
		{"60 m above the route, 40 m beside it", 40.f, 60.f, 34.f, 96.f, 60.f},
		{"60 m above the route, 30 m beside it", 30.f, 60.f, 34.f, 96.f, 0.f},
		{"with an acceptance radius of 100 m", 40.f, 0.f, 100.f, 120.f, 0.f},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		auto request = flyingSouth(true, row.east_m, row.climb_m);
		request.velocity_ne_m_s = {-12.f, 9.f};
		request.acceptance_radius_m = row.acceptance_radius_m;
		mission_route::MissionResumePlan plan{};
		ASSERT_EQ(_planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
		ASSERT_EQ(plan.u_turn.type, UTurnType::kCircle);
		EXPECT_FLOAT_EQ(plan.u_turn.radius_m, 80.f);
		expectPosition(plan.u_turn.position, 1000.f - 0.8f * row.ahead_m, row.east_m + 0.6f * row.ahead_m, kAlt + row.circle_climb_m);
	}
}

// WHY: every failsafe Return starts after some seconds of Hold. The vehicle then is on a circle, or still inside of it, and a new
// circle would need more space.
// WHAT: it stays on this circle and leaves it along the leg. It joins 1.1 times the radius from the centre, where the leg leaves the
// circle, or at the branch-in point if that comes later. Only the line on which it leaves the circle is checked. No circle leads to a
// point inside of it, so if the leg ends there, the vehicle flies a new circle ahead and joins at the end of the leg.
TEST_F(MissionRouteUTurnTest, StaysOnTheCircleItIsOn)
{
	struct Row {
		const char *name;
		float north_m;
		float east_m;
		float center_north_m;
		float center_east_m;
		float radius_m;
		float join_north_m;
		bool stays{true};
		bool way_clear{true};
	};

	const Row rows[] {
		{"5 s after Hold started on the leg", 1000.f, 0.f, 1075.f, 0.f, 80.f, 1163.f},
		{"leg 60 m beside the centre", 1000.f, 20.f, 1000.f, -60.f, 80.f, 1064.4f},
		{"counter-clockwise", 1000.f, -20.f, 1000.f, 60.f, -80.f, 1064.4f},
		{"leg beside the circle, centre ahead", 1000.f, -26.f, 1030.f, -100.f, 80.f, 1030.f},
		{"leg beside the circle, centre behind", 1000.f, -26.f, 970.f, -100.f, 80.f, 1000.f},
		{"leg ends 85 m from the centre", 2915.f, 0.f, 2915.f, 0.f, -80.f, 3000.f},
		{"leg ends 83 m from the centre", 2917.f, 0.f, 2917.f, 0.f, -80.f, 3000.f, false},
		{"way out blocked, circle 120 m ahead on the leg", 1000.f, 0.f, 1120.f, 0.f, 80.f, 1000.f, true, false},
	};

	// The first leg climbs 100 m per 1000 m.
	std::vector<mission_item_s> mission = northMission();
	mission[1].altitude += 300.f;
	mission[2].altitude += 300.f;
	const VectorProvider provider = makeRouteProvider(mission);
	const MissionRoutePlanner planner{provider, &_checker};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		_checker.path_clear = row.way_clear;
		auto request = flyingSouth(true);
		request.vehicle_position = makePositionFromOffset(kBaseLat, kBaseLon, row.north_m, row.east_m, kAlt + 0.1f * row.north_m);
		request.current_circle = circleAt(row.center_north_m, row.center_east_m, row.radius_m);
		mission_route::MissionResumePlan plan{};
		ASSERT_EQ(planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
		ASSERT_EQ(plan.u_turn.type, UTurnType::kCircle);
		expectPosition(plan.join_position, row.join_north_m, 0.f, kAlt + 0.1f * row.join_north_m);
		const float center_north_m = row.stays ? row.center_north_m : row.north_m - 96.f;
		expectPosition(plan.u_turn.position, center_north_m, row.center_east_m, plan.join_position.alt);
		EXPECT_FLOAT_EQ(plan.u_turn.radius_m, row.stays ? row.radius_m : 80.f);

		EXPECT_EQ(_checker.checked_u_turn.type, row.stays ? UTurnType::kNone : UTurnType::kCircle);
		expectPosition(_checker.checked_exit_start, center_north_m, row.center_east_m, _checker.checked_exit_start.alt);
		expectPosition(_checker.checked_exit_end, row.join_north_m, 0.f, plan.join_position.alt);
	}
}

// A new circle can contain the branch-in point, too: here the vehicle is 70 m beside the leg and flies towards it, against the route.
TEST_F(MissionRouteUTurnTest, JoinsWhereTheLegLeavesANewCircle)
{
	auto request = flyingSouth(true, 70.f);
	request.velocity_ne_m_s = {-10.f, -10.f};
	mission_route::MissionResumePlan plan{};
	ASSERT_EQ(_planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
	ASSERT_EQ(plan.u_turn.type, UTurnType::kCircle);
	expectPosition(plan.u_turn.position, 1000.f - 67.9f, 70.f - 67.9f, kAlt);
	expectPosition(plan.join_position, 1000.f - 67.9f + 88.f, 0.f, kAlt);
	expectPosition(_checker.checked_exit_end, 1000.f - 67.9f + 88.f, 0.f, kAlt);
}

// The vehicle flies across the route, and Return leaves the route 20 m farther on. The circle ahead contains both points, so it leads to
// neither: a VTOL turns in hover, and an airplane flies straight to the branch-in point.
TEST_F(MissionRouteUTurnTest, NoCircleAroundThePartOfTheRouteThatReturnFlies)
{
	const VectorProvider provider = makeRouteProvider(northMission(), {makeSafePointFromOffset(kBaseLat, kBaseLon, 1480.f, 300.f, kAlt - 50.f)});

	for (const bool is_vtol : {true, false}) {
		SCOPED_TRACE(is_vtol);
		auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 1500.f, -60.f, kAlt), 1);
		setForwardFlight(request, is_vtol, 2.6f, 14.8f);
		request.fw_u_turn_penalty_m = 0.f;
		mission_route::RtlRoutePlan plan{};
		ASSERT_EQ(MissionRoutePlanner(provider, &_checker).planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		ASSERT_FALSE(plan.skipsRoute());
		EXPECT_EQ(plan.u_turn.type, is_vtol ? UTurnType::kHover : UTurnType::kNone);
		expectPosition(plan.join_position, 1500.f, 0.f, kAlt);
	}
}

// 5 s after Hold started on the leg, Return goes back to a rally point behind the vehicle. If it leaves the route inside the circle, it
// flies a new one ahead.
TEST_F(MissionRouteUTurnTest, LeavesTheCircleBeforeReturnLeavesTheRoute)
{
	struct Row {
		const char *name;
		float north_m;
		float rally_north_m;
		float center_north_m;
		float join_north_m;
	};

	const Row rows[] {
		{"leaves the route after the circle", 2000.f, 1700.f, 1925.f, 1837.f},
		{"leaves the route where the circle ends", 2000.f, 1839.f, 1925.f, 1839.f},
		{"leaves the route inside the circle", 2000.f, 1843.f, 2096.f, 1843.f},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		const VectorProvider provider = makeRouteProvider(northMission(), {makeSafePointFromOffset(kBaseLat, kBaseLon, row.rally_north_m, 300.f, kAlt - 50.f)});
		auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, row.north_m, 0.f, kAlt), 1);
		setForwardFlight(request, false, 15.f, 0.f);
		request.current_circle = circleAt(row.north_m - 75.f, 0.f, 80.f);
		request.fw_u_turn_penalty_m = 0.f;
		mission_route::RtlRoutePlan plan{};
		ASSERT_EQ(MissionRoutePlanner(provider, &_checker).planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		ASSERT_FALSE(plan.skipsRoute());
		ASSERT_EQ(plan.u_turn.type, UTurnType::kCircle);
		expectPosition(plan.u_turn.position, row.center_north_m, 0.f, kAlt);
		expectPosition(plan.join_position, row.join_north_m, 0.f, kAlt);
	}
}

// WHY: with a waypoint inside the Hold circle, a new circle needs more space, and a turn in hover starts beside the route. In SIH at
// 29 m/s, the front transition after such a turn flew across the route and out of the geofence.
// WHAT: Return runs no commands, so it goes past the waypoint and leaves the circle along the next leg. Not past a landing, a change of
// the flight mode or the point where it leaves the route, and not onto a landing leg.
TEST_F(MissionRouteUTurnTest, ReturnGoesPastWaypointsInsideItsCircle)
{
	const auto waypoint = [](float north_m, uint16_t nav_cmd = NAV_CMD_WAYPOINT) { return makePositionItemFromOffset(kBaseLat, kBaseLon, north_m, 0.f, kAlt, nav_cmd); };
	const mission_item_s takeoff = waypoint(0.f, NAV_CMD_VTOL_TAKEOFF);
	mission_item_s landing = waypoint(4000.f, NAV_CMD_VTOL_LAND);
	landing.altitude -= 50.f;
	const std::vector<mission_item_s> plain{takeoff, waypoint(1000.f), waypoint(3000.f), landing};
	mission_item_s winch{};
	winch.nav_cmd = NAV_CMD_DO_WINCH;

	struct Row {
		const char *name;
		std::vector<mission_item_s> mission;
		float rally_north_m; // NAN: Return goes to the mission landing
		float north_m; // flies away from the goal, Hold started 75 m earlier
		float join_north_m;
		int32_t first_index;
		bool stays{true};
		bool in_hover{false};
	};

	const Row rows[] {
		{"one waypoint", plain, 500.f, 1090.f, 927.f, 0},
		{"two waypoints and a command", {takeoff, waypoint(500.f), waypoint(1000.f), winch, waypoint(1060.f), waypoint(3000.f), landing}, 200.f, 1090.f, 927.f, 1},
		{"waypoint outside", plain, 500.f, 1160.f, 1000.f, 1},
		{"towards the landing", plain, NAN, 910.f, 1073.f, 2},
		{"leaves the route before the waypoint", plain, 1005.f, 1090.f, 1005.f, 1, false},
		{"planned in hover after the waypoint", {takeoff, makeVtolTransitionItem(kVtolMc), waypoint(1000.f), makeVtolTransitionItem(kVtolFw), waypoint(3000.f), landing}, 500.f, 1090.f, 1000.f, 2, false},
		{"landing leg after the waypoint", plain, NAN, 2910.f, 3000.f, 2, false},
		{"landing, and the mission goes on", {takeoff, waypoint(3000.f), landing, waypoint(5000.f), waypoint(6000.f)}, NAN, 3910.f, 4000.f, 2, false},
		{"turns in hover", plain, 500.f, 1090.f, 927.f, 0, false, true},
		{"turns in hover, joins close to the waypoint", {takeoff, waypoint(500.f), waypoint(955.f), waypoint(3000.f), landing}, 200.f, 1090.f, 927.f, 1, false, true},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		std::vector<mission_item_s> rally_points{};

		if (PX4_ISFINITE(row.rally_north_m)) {
			rally_points.push_back(makeSafePointFromOffset(kBaseLat, kBaseLon, row.rally_north_m, 300.f, kAlt - 50.f));
		}

		const float away = rally_points.empty() ? -1.f : 1.f;
		const VectorProvider provider = makeRouteProvider(row.mission, rally_points);
		auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, row.north_m, 0.f, kAlt), 1);
		setForwardFlight(request, true, away * 15.f, 0.f);
		request.current_circle = circleAt(row.north_m - away * 75.f, 0.f, 80.f);
		request.fw_u_turn_penalty_m = 0.f;
		request.u_turn_in_hover = row.in_hover;
		mission_route::RtlRoutePlan plan{};
		ASSERT_EQ(MissionRoutePlanner(provider, &_checker).planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		ASSERT_FALSE(plan.skipsRoute());
		EXPECT_EQ(plan.first_mission_item_index, row.first_index);
		expectPosition(plan.join_position, row.join_north_m, 0.f, kAlt);
		ASSERT_EQ(plan.u_turn.type, row.in_hover ? UTurnType::kHover : UTurnType::kCircle);

		if (!row.in_hover) {
			expectPosition(plan.u_turn.position, row.stays ? row.north_m - away * 75.f : row.north_m + away * 96.f, 0.f, kAlt);
		}
	}
}

// WHY: on a circle, the point of the route beside the vehicle is too close. In SIH at 29 m/s, a VTOL flew there at a right angle, and
// then 160 m past the route.
// WHAT: it joins where the route leaves the circle, also if it needs no U-turn. A VTOL still joins a leg planned in hover beside it,
// because it slows down there. If the way is blocked, it joins beside it too, goes past no waypoint and needs no turn along the leg.
TEST_F(MissionRouteUTurnTest, JoinsAfterTheCircleWithoutATurn)
{
	using mission_route::FailureReason;
	const auto waypoint = [](float north_m, uint16_t nav_cmd = NAV_CMD_WAYPOINT) { return makePositionItemFromOffset(kBaseLat, kBaseLon, north_m, 0.f, kAlt, nav_cmd); };
	const mission_item_s takeoff = waypoint(0.f, NAV_CMD_VTOL_TAKEOFF);
	const mission_item_s landing = waypoint(4000.f, NAV_CMD_VTOL_LAND);
	const std::vector<mission_item_s> plain{takeoff, waypoint(1000.f), waypoint(3000.f), landing};
	const std::vector<mission_item_s> in_hover{takeoff, makeVtolTransitionItem(kVtolMc), waypoint(1000.f), waypoint(3000.f), landing};

	struct Row {
		const char *name;
		std::vector<mission_item_s> mission;
		float center_north_m;
		float join_north_m;
		int32_t first_index;
		bool way_clear{true};
		bool fence_available{true};
		float vehicle_east_m{80.f};
		float velocity_east_m_s{-2.6f}; // slightly towards the route
	};

	const Row rows[] {
		{"waypoint outside", plain, 1160.f, 1072.f, 1},
		{"waypoint inside", plain, 1040.f, 952.f, 0},
		{"waypoint inside, way blocked", plain, 1040.f, 1040.f, 1, false},
		{"way blocked, slightly away from the route", plain, 1040.f, 1040.f, 1, false, true, 70.f, 2.6f},
		{"no fence to check against", plain, 1040.f, NAN, -1, false, false},
		{"leg planned in hover", in_hover, 1040.f, 1040.f, 2},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		_checker.path_clear = row.way_clear;
		_checker.path_available = row.fence_available;
		const VectorProvider provider = makeRouteProvider(row.mission, {makeSafePointFromOffset(kBaseLat, kBaseLon, 500.f, 300.f, kAlt - 50.f)});
		// East of the centre, on the way south.
		auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, row.center_north_m, row.vehicle_east_m, kAlt), 3);
		setForwardFlight(request, true, -14.8f, row.velocity_east_m_s);
		request.current_circle = circleAt(row.center_north_m, 0.f, 80.f);
		mission_route::RtlRoutePlan plan{};
		ASSERT_EQ(MissionRoutePlanner(provider, &_checker).planRtlRoute(request, plan),
			  row.fence_available ? FailureReason::kNone : FailureReason::kGeofenceUnavailable);
		EXPECT_EQ(plan.first_mission_item_index, row.first_index);
		EXPECT_EQ(plan.u_turn.type, UTurnType::kNone);

		if (row.fence_available) {
			expectPosition(plan.join_position, row.join_north_m, 0.f, kAlt);
		}
	}
}

// Mission runs the commands of every waypoint, so it joins at the one inside of its circle at the latest.
TEST_F(MissionRouteUTurnTest, MissionJoinsAfterTheCircleWithoutATurn)
{
	struct Row {
		const char *name;
		float center_north_m;
		float join_north_m;
	};

	for (const Row &row : {Row{"waypoint outside", 1000.f, 1088.f}, Row{"waypoint inside", 2960.f, 3000.f}}) {
		SCOPED_TRACE(row.name);
		// West of the centre, on the way north.
		auto request = makeMissionResumeRequest(makePositionFromOffset(kBaseLat, kBaseLon, row.center_north_m, -80.f, kAlt), 1);
		setForwardFlight(request, true, 15.f, 0.f);
		request.current_circle = circleAt(row.center_north_m, 0.f, 80.f);
		mission_route::MissionResumePlan plan{};
		ASSERT_EQ(_planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.first_mission_item_index, 1);
		EXPECT_EQ(plan.u_turn.type, UTurnType::kNone);
		expectPosition(plan.join_position, row.join_north_m, 0.f, kAlt);
	}
}

// The vehicle circles at a sharp corner of the route and flies along the present leg, but the next leg leads back behind it. It stays on
// the circle until its course fits, and joins that leg.
TEST_F(MissionRouteUTurnTest, TurnsTowardsTheLegAfterTheCorner)
{
	const VectorProvider provider = makeRouteProvider({
		makePositionItemFromOffset(kBaseLat, kBaseLon, 2000.f, -300.f, kAlt, NAV_CMD_VTOL_TAKEOFF),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 3000.f, 0.f, kAlt),
	}, {makeSafePointFromOffset(kBaseLat, kBaseLon, 1900.f, -500.f, kAlt - 50.f)});
	auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 1040.f, 70.f, kAlt), 2);
	setForwardFlight(request, true, -15.f, 0.f);
	request.projection_search_distance_m = 0.f;
	request.current_circle = circleAt(1040.f, 0.f, 80.f);
	mission_route::RtlRoutePlan plan{};
	ASSERT_EQ(MissionRoutePlanner(provider, &_checker).planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.first_mission_item_index, 0);
	expectPosition(plan.join_position, 1120.2f, -36.f, kAlt);
	ASSERT_EQ(plan.u_turn.type, UTurnType::kCircle);
	expectPosition(plan.u_turn.position, 1040.f, 0.f, kAlt);
}

// WHY: a VTOL can also turn in hover, an airplane cannot.
// WHAT: without space for the circle, or with MIS_UTURN_TYPE 1, a VTOL brakes straight ahead, turns, and speeds up again. An
// airplane without space flies straight to the branch-in point. The same if a vehicle is in Hold and the way from its circle is
// blocked. Without a fence to check against there is no plan.
TEST_F(MissionRouteUTurnTest, VtolTurnsInHoverWithoutSpaceForTheCircle)
{
	struct Row {
		const char *name;
		bool is_vtol;
		bool in_hover;
		bool fits;
		UTurnType u_turn;
	};

	const Row rows[] {
		{"VTOL, the circle fits", true, false, true, UTurnType::kCircle},
		{"VTOL, no space", true, false, false, UTurnType::kHover},
		{"VTOL, in hover by parameter", true, true, true, UTurnType::kHover},
		{"airplane, no space", false, false, false, UTurnType::kNone},
		{"airplane, in hover by parameter", false, true, true, UTurnType::kCircle},
	};

	for (const bool in_hold : {false, true}) {
		for (const Row &row : rows) {
			SCOPED_TRACE(::testing::Message() << row.name << ", in Hold " << in_hold);
			_checker.u_turn_clear = row.fits;
			auto request = flyingSouth(row.is_vtol);
			request.u_turn_in_hover = row.in_hover;

			if (in_hold) {
				request.current_circle = circleAt(1075.f, 0.f, 80.f);
			}

			mission_route::MissionResumePlan plan{};
			ASSERT_EQ(_planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
			ASSERT_EQ(plan.u_turn.type, row.u_turn);
			expectPosition(plan.join_position, in_hold ? 1163.f : 1000.f, 0.f, kAlt);
			const bool turns_in_hover = row.u_turn == UTurnType::kHover;
			EXPECT_EQ(plan.vtol_transition_action, turns_in_hover ? mission_route::VtolTransitionAction::kFrontTransition
				  : mission_route::VtolTransitionAction::kNone);

			if (turns_in_hover) {
				expectPosition(plan.u_turn.position, 1000.f - 56.f, 0.f, kAlt);
				continue;
			}

			_checker.u_turn_available = false;
			EXPECT_EQ(_planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kGeofenceUnavailable);
			EXPECT_FALSE(plan.valid());
			_checker.u_turn_available = true;
		}
	}
}

// With MIS_UTURN_TYPE 1 a VTOL flies no circle, so the fence check of the circle is not asked.
TEST_F(MissionRouteUTurnTest, TurnInHoverByParameterAsksNoCircleCheck)
{
	_checker.u_turn_available = false;
	auto request = flyingSouth(true);
	request.u_turn_in_hover = true;
	mission_route::MissionResumePlan plan{};
	ASSERT_EQ(_planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.u_turn.type, UTurnType::kHover);
	EXPECT_FALSE(_checker.checked_u_turn_vehicle.valid());
}

// WHY: a fast vehicle that flies straight at the centre cannot swing onto the circle in time, and crosses it.
// WHAT: the checked circle is at least twice as wide as its tightest turn. The flown circle stays the same.
TEST_F(MissionRouteUTurnTest, CheckedCircleHasRoomForTheTightestTurn)
{
	struct Row {
		const char *name;
		float airspeed;
		float roll_limit_deg;
		float wind_north;
		float radius_m;
	};

	const Row rows[] {
		{"15 m/s, 50 degrees: 19 m", 15.f, 50.f, 0.f, 80.f},
		{"29 m/s, 35 degrees: 122 m", 29.f, 35.f, 0.f, 244.9f},
		{"the same with 7.5 m/s from ahead", 29.f, 35.f, 7.5f, 1.5f * 244.9f},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		auto request = flyingSouth(true);
		request.velocity_ne_m_s = {-row.airspeed + row.wind_north, 0.f};
		request.fw_roll_limit_rad = math::radians(row.roll_limit_deg);
		request.wind_ne_m_s = {row.wind_north, 0.f};
		mission_route::MissionResumePlan plan{};
		ASSERT_EQ(_planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
		EXPECT_NEAR(_checker.checked_u_turn.radius_m, row.radius_m, 0.5f);
		EXPECT_FLOAT_EQ(plan.u_turn.radius_m, 80.f);
	}
}

// WHY: wind carries the vehicle out of its circle.
// WHAT: the checked circle is larger, 15 m/s or an unknown wind double it, and lies downwind by the added length. The flown circle
// stays the same, and so does the checked line from its centre to the branch-in point, on which the vehicle leaves it.
TEST_F(MissionRouteUTurnTest, CheckedCircleGrowsWithTheWind)
{
	struct Row {
		const char *name;
		float wind_north;
		float wind_east;
		float radius_m;
		float north_m;
		float east_m;
	};

	const Row rows[] {
		{"calm", 0.f, 0.f, 80.f, 0.f, 0.f},
		{"6 m/s to the east", 0.f, 6.f, 112.f, 0.f, 32.f},
		{"5 m/s to the south-west", -3.f, -4.f, 106.7f, -16.f, -21.3f},
		{"30 m/s to the south", -30.f, 0.f, 160.f, -80.f, 0.f},
		{"unknown", NAN, NAN, 160.f, 0.f, 0.f},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		auto request = flyingSouth(true);
		request.wind_ne_m_s = {row.wind_north, row.wind_east};
		mission_route::MissionResumePlan plan{};
		ASSERT_EQ(_planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
		expectPosition(_checker.checked_u_turn_vehicle, 1000.f, 0.f, kAlt);
		EXPECT_NEAR(_checker.checked_u_turn.radius_m, row.radius_m, 0.1f);
		expectPosition(_checker.checked_u_turn.position, 1000.f - 96.f + row.north_m, row.east_m, kAlt);
		expectPosition(_checker.checked_exit_start, 1000.f - 96.f, 0.f, kAlt);
		expectPosition(_checker.checked_exit_end, 1000.f, 0.f, kAlt);
		EXPECT_FLOAT_EQ(plan.u_turn.radius_m, 80.f);
		expectPosition(plan.u_turn.position, 1000.f - 96.f, 0.f, kAlt);
	}
}

// Back to a command that runs in hover, the VTOL brakes before the branch-in point, so it needs no turn. Back to one that runs in
// forward flight, it does.
TEST_F(MissionRouteUTurnTest, NoTurnBeforeACommandInHover)
{
	mission_item_s winch{};
	winch.nav_cmd = NAV_CMD_DO_WINCH;

	for (const uint8_t vtol_state : {kVtolMc, kVtolFw}) {
		SCOPED_TRACE(static_cast<int>(vtol_state));
		// The winch runs at 200 m, then the mission flies on in forward flight.
		TestPlanner planner({
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt, NAV_CMD_VTOL_TAKEOFF), makeVtolTransitionItem(vtol_state),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt), winch, makeVtolTransitionItem(kVtolFw),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 2000.f, 0.f, kAlt),
		});
		auto request = makeMissionResumeRequest(makePositionFromOffset(kBaseLat, kBaseLon, 203.f, 0.f, kAlt), 3);
		setForwardFlight(request, true, -15.f, 0.f);
		mission_route::MissionResumePlan plan{};
		ASSERT_EQ(planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.first_mission_item_index, 2);
		EXPECT_EQ(plan.u_turn.type, vtol_state == kVtolFw ? UTurnType::kCircle : UTurnType::kNone);
	}
}

// A VTOL resumes forward flight after the turn even on a short leg.
TEST_F(MissionRouteUTurnTest, ResumesForwardFlightAfterTurningInHoverOnAShortLeg)
{
	const std::vector<mission_item_s> rally_point{makeSafePointFromOffset(kBaseLat, kBaseLon, 1000.f, 5.f, kAlt - 50.f)};
	_checker.u_turn_clear = false;

	auto request = flyingSouth(true);
	request.vehicle_position = makePositionFromOffset(kBaseLat, kBaseLon, 3900.f, 0.f, kAlt);
	request.mission_index = 2;
	mission_route::MissionResumePlan plan{};
	ASSERT_EQ(_planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
	EXPECT_EQ(plan.u_turn.type, UTurnType::kHover);
	EXPECT_EQ(plan.vtol_transition_action, mission_route::VtolTransitionAction::kFrontTransition);

	// The same for Return, back to a rally point 5 m beside the route.
	const VectorProvider provider = makeRouteProvider(northMission(), rally_point);
	auto rtl_request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 1100.f, 0.f, kAlt), 1);
	setForwardFlight(rtl_request, true, 15.f, 0.f);
	mission_route::RtlRoutePlan rtl_plan{};
	ASSERT_EQ(MissionRoutePlanner(provider, &_checker).planRtlRoute(rtl_request, rtl_plan), mission_route::FailureReason::kNone);
	ASSERT_FALSE(rtl_plan.skipsRoute());
	EXPECT_EQ(rtl_plan.u_turn.type, UTurnType::kHover);
	EXPECT_EQ(rtl_plan.vtol_transition_action, mission_route::VtolTransitionAction::kFrontTransition);
}

// WHY: after a turn in hover, the front transition starts far from the branch-in point. A waypoint at this point is flown past, but
// it can also be the landing, or the place where the mission changes to hover.
// WHAT: Return goes on to the next waypoint only if forward flight goes on there, too.
TEST_F(MissionRouteUTurnTest, TurnInHoverKeepsAWaypointThatEndsForwardFlight)
{
	const auto waypoint = [](float north_m, float east_m, uint16_t nav_cmd = NAV_CMD_WAYPOINT) {
		return makePositionItemFromOffset(kBaseLat, kBaseLon, north_m, east_m, kAlt, nav_cmd);
	};

	struct Row {
		const char *name;
		float north_m;
		float east_m;
		float velocity_east;
		uint16_t landing_cmd;
		int32_t first_item;
	};

	// In the first three cases, the vehicle joins near a waypoint. On the runway landing leg it goes back to item 6.
	const Row rows[] {
		{"forward flight goes on", 990.f, 500.f, 15.f, NAV_CMD_VTOL_LAND, 2},
		{"change to hover", 1990.f, 500.f, 15.f, NAV_CMD_VTOL_LAND, 2},
		{"landing", 2000.f, -2900.f, -15.f, NAV_CMD_VTOL_LAND, 7},
		{"runway approach waypoint behind", 2000.f, -1900.f, -15.f, NAV_CMD_LAND, 6},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		const VectorProvider provider = makeRouteProvider({
			waypoint(0.f, 0.f, NAV_CMD_VTOL_TAKEOFF), waypoint(1000.f, 0.f), waypoint(2000.f, 0.f), makeVtolTransitionItem(kVtolMc),
			waypoint(2000.f, -400.f), makeVtolTransitionItem(kVtolFw), waypoint(2000.f, -1400.f), waypoint(2000.f, -2400.f, row.landing_cmd),
		});
		auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, row.north_m, row.east_m, kAlt), row.first_item);
		setForwardFlight(request, true, 0.f, row.velocity_east);
		request.u_turn_in_hover = true;
		request.lands_as_fixed_wing = true;
		mission_route::RtlRoutePlan plan{};
		ASSERT_EQ(MissionRoutePlanner(provider, &_checker).planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.goal_type, mission_route::GoalType::kMissionLand);
		EXPECT_EQ(plan.u_turn.type, UTurnType::kHover);
		EXPECT_EQ(plan.vtol_transition_action, mission_route::VtolTransitionAction::kFrontTransition);
		EXPECT_EQ(plan.first_mission_item_index, row.first_item);
	}
}

// Braking for a climb on the landing leg must not trigger another front transition.
TEST_F(MissionRouteUTurnTest, NoFrontTransitionAfterBrakingOnTheLandingLeg)
{
	const VectorProvider provider = makeRouteProvider(northMission(NAV_CMD_LAND));
	auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 3500.f, 0.f, kAlt - 50.f), 2);
	request.is_vtol = true;
	request.in_transition_to_fw = true;
	request.lands_as_fixed_wing = true;
	mission_route::RtlRoutePlan plan{};
	ASSERT_EQ(MissionRoutePlanner(provider, &_checker).planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	EXPECT_TRUE(plan.start_in_hover);
	EXPECT_EQ(plan.first_mission_item_index, 1);
	EXPECT_EQ(plan.vtol_transition_action, mission_route::VtolTransitionAction::kNone);
}

TEST_F(MissionRouteUTurnTest, NoFrontTransitionAfterBrakingForVerticalLanding)
{
	const VectorProvider provider = makeRouteProvider(northMission());
	auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, 3960.f, 0.f, kAlt), 2);
	request.is_vtol = true;
	request.in_transition_to_fw = true;
	request.braking_distance_m = 56.f;
	mission_route::RtlRoutePlan plan{};
	ASSERT_EQ(MissionRoutePlanner(provider, &_checker).planRtlRoute(request, plan), mission_route::FailureReason::kNone);
	EXPECT_TRUE(plan.start_in_hover);
	EXPECT_EQ(plan.first_mission_item_index, 2);
	EXPECT_EQ(plan.vtol_transition_action, mission_route::VtolTransitionAction::kNone);
}

// WHY: Return follows the route in both directions, or flies straight to a near goal.
// WHAT: flying north, it turns for a goal behind it, not for one ahead, and not for a straight flight. A fixed-wing that goes back
// to the start of its final approach turns, too: this point is behind it, although the approach goes in its direction.
TEST_F(MissionRouteUTurnTest, ReturnTurnsForAGoalBehind)
{
	struct Row {
		const char *name;
		float north_m;
		std::vector<mission_item_s> rally_points;
		bool skips_route;
		float join_north_m;
		UTurnType u_turn;
	};

	const Row rows[] {
		{"rally point behind", 2000.f, {makeSafePointFromOffset(kBaseLat, kBaseLon, 500.f, 60.f, kAlt)}, false, 2000.f, UTurnType::kCircle},
		{"rally point ahead", 1000.f, {makeSafePointFromOffset(kBaseLat, kBaseLon, 2500.f, 60.f, kAlt)}, false, 1000.f, UTurnType::kNone},
		{"rally point behind, 20 m from the vehicle", 2000.f, {makeSafePointFromOffset(kBaseLat, kBaseLon, 1980.f, 0.f, kAlt)}, true, 2000.f, UTurnType::kNone},
		{"runway approach waypoint behind", 3500.f, {}, false, 3500.f, UTurnType::kCircle},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		const VectorProvider provider = makeRouteProvider(northMission(NAV_CMD_LAND), row.rally_points);
		auto request = makeRtlRouteRequest(makePositionFromOffset(kBaseLat, kBaseLon, row.north_m, 0.f, kAlt), row.north_m > 3000.f ? 2 : 1);
		setForwardFlight(request, false, 15.f, 0.f);
		request.direct_goal_acceptance_radius_m = request.acceptance_radius_m;
		request.lands_as_fixed_wing = true;
		request.fw_u_turn_penalty_m = 0.f;
		mission_route::RtlRoutePlan plan{};
		ASSERT_EQ(MissionRoutePlanner(provider, &_checker).planRtlRoute(request, plan), mission_route::FailureReason::kNone);
		EXPECT_EQ(plan.skipsRoute(), row.skips_route);
		expectPosition(plan.join_position, row.join_north_m, 0.f, kAlt);
		EXPECT_EQ(plan.u_turn.type, row.u_turn);
	}
}

// VTOL takeoff defines the following segments as FW.
TEST_F(MissionRoutePlannerTest, MissionResumeAfterVtolTakeoffKeepsFw)
{
	std::vector<mission_item_s> mission = uturn_penalty_dataset::mission();
	mission[0].nav_cmd = NAV_CMD_VTOL_TAKEOFF;
	TestPlanner planner(mission);
	mission_route::MissionResumeRequest request =
		makeMissionResumeRequest(uturn_penalty_dataset::vehiclePosition(), 1);
	request.is_vtol = true;
	request.is_fixed_wing = true;
	mission_route::MissionResumePlan plan{};

	ASSERT_EQ(planner.planMissionResumeJoin(request, plan), mission_route::FailureReason::kNone);
	ASSERT_TRUE(plan.valid());
	EXPECT_EQ(plan.vtol_transition_action, mission_route::VtolTransitionAction::kNone);
}
