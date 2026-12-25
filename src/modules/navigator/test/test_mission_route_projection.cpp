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
 * @file test_mission_route_projection.cpp
 *
 * Mission-route scanner, projection, and candidate selection tests.
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#include "mission_route_projection.h"
#include "support/mission_route_test_helpers.h"
#include "test_mission_route_data.h"

#include <array>
#include <cmath>
#include <vector>

using navigator_test::route_test_reference::kAlt;
using navigator_test::route_test_reference::kBaseLat;
using navigator_test::route_test_reference::kBaseLon;

static mission_route::RtlRouteRequest defaultProjectionConfig()
{
	mission_route::RtlRouteRequest config{};
	config.projection_search_distance_m = 60.f;
	config.safe_point_projection_search_distance_m = 60.f;
	config.acceptance_radius_m = 10.f;
	config.direct_goal_acceptance_radius_m = 10.f;
	config.altitude_acceptance_radius_m = 10.f;
	config.home_altitude_amsl = 500.f;
	return config;
}

class MissionRouteProjectionTestBase : public ::testing::Test
{
protected:
	mission_route::ProjectionReferenceBatch singleReferenceBatch(const mission_route::Position &position) const
	{
		mission_route::ProjectionReferenceBatch batch{};
		batch.count = 1;
		batch.items[0].position = position;
		return batch;
	}

	mission_route::ProjectionScanRequest scanRequest(float xtrack_margin_m) const
	{
		mission_route::ProjectionScanRequest request{};
		request.home_altitude_amsl = config.home_altitude_amsl;
		request.xtrack_margin_m = xtrack_margin_m;
		return request;
	}

	const mission_route::RouteProjectionCandidate *findCandidate(
		const mission_route::ProjectionCandidateBuffer &candidate_buffer,
		int32_t start_index, int32_t end_index) const
	{
		for (uint8_t i = 0; i < candidate_buffer.count; ++i) {
			const mission_route::RouteProjectionCandidate &candidate = candidate_buffer.candidates[i];

			if (candidate.segment.start.idx == start_index && candidate.segment.end.idx == end_index) {
				return &candidate;
			}
		}

		return nullptr;
	}

	mission_route::RtlRouteRequest config{defaultProjectionConfig()};
};

class MissionRouteProjectionLocalSegmentTest : public MissionRouteProjectionTestBase {};
class MissionRouteProjectionCandidateSelectionTest : public MissionRouteProjectionTestBase {};
class MissionRouteProjectionEdgeCaseTest : public MissionRouteProjectionTestBase {};
class RouteSegmentCursorTest : public MissionRouteProjectionTestBase {};

// Owns a vector-backed provider and a projection bound to it: the common one-line test setup.
class TestProjection
{
public:
	explicit TestProjection(const std::vector<mission_item_s> &mission_items) :
		_provider(makeRouteProvider(mission_items)),
		_projection(_provider)
	{}

	mission_route::FailureReason collectVehicleProjection(const mission_route::Position &vehicle_position,
			int32_t mission_index, const mission_route::MissionResumeRequest &config,
			mission_route::ProjectionReferenceBatch &batch,
			mission_route::ProjectionContext &projection_context) const
	{
		mission_route::MissionResumeRequest request = config;
		request.vehicle_position = vehicle_position;
		request.mission_index = mission_index;
		return _projection.collectVehicleProjection(request, batch, projection_context);
	}

	mission_route::FailureReason findProjectionCandidates(const mission_route::ProjectionScanRequest &request,
			mission_route::ProjectionReferenceBatch &batch,
			mission_route::RouteDistanceSummary &distance_summary) const
	{
		return _projection.findProjectionCandidates(request, batch, distance_summary);
	}

	VectorProvider &provider() { return _provider; }

private:
	VectorProvider _provider;
	mission_route::MissionRouteProjection _projection;
};

struct ProjectionCoordinateCase {
	const char *name;
	double lat;
	double lon;
	float north_m;
	float east_m;
};

class MissionRouteProjectionCoordinateTest : public MissionRouteProjectionTestBase,
	public ::testing::WithParamInterface<ProjectionCoordinateCase> {};

// An exact endpoint must reconstruct to itself, including on long legs and across the date line.
TEST_P(MissionRouteProjectionCoordinateTest, PreservesExactEndpoints)
{
	const auto &scenario = GetParam();
	mission_item_s end = makePositionItemFromOffset(scenario.lat, scenario.lon, scenario.north_m, scenario.east_m, kAlt + 100.f);
	end.lon = matrix::wrap(end.lon, -180.0, 180.0);
	const std::vector<mission_item_s> mission = {
		makePositionItem(scenario.lat, scenario.lon, kAlt),
		end,
	};
	TestProjection projection(mission);

	for (int endpoint_index = 0; endpoint_index < 2; ++endpoint_index) {
		SCOPED_TRACE(endpoint_index);
		const mission_item_s &endpoint = mission[endpoint_index];
		auto batch = singleReferenceBatch({endpoint.lat, endpoint.lon, endpoint.altitude});
		mission_route::RouteDistanceSummary distance_summary{};
		ASSERT_EQ(projection.findProjectionCandidates(scanRequest(60.f), batch, distance_summary),
			  mission_route::FailureReason::kNone);
		ASSERT_EQ(batch.items[0].candidate_buffer.count, 1);
		const auto &candidate = batch.items[0].candidate_buffer.candidates[0];
		EXPECT_NEAR(candidate.dist.xtrack_m, 0.f, 0.01f);
		EXPECT_LT(get_distance_to_next_waypoint(endpoint.lat, endpoint.lon,
							candidate.projection.lat, candidate.projection.lon), 0.01f);
		EXPECT_FLOAT_EQ(candidate.projection.alt, endpoint.altitude);
		EXPECT_NEAR(candidate.dist.along_segment_m, endpoint_index * candidate.dist.segment_length_m, 0.01f);
	}
}

// An independently computed interior point also catches a bad inverse hidden by endpoint handling.
TEST_P(MissionRouteProjectionCoordinateTest, PreservesGreatCircleMidpoint)
{
	const auto &scenario = GetParam();
	mission_item_s end = makePositionItemFromOffset(scenario.lat, scenario.lon, scenario.north_m, scenario.east_m, kAlt + 100.f);
	end.lon = matrix::wrap(end.lon, -180.0, 180.0);
	TestProjection projection({makePositionItem(scenario.lat, scenario.lon, kAlt), end});
	const float length_m = get_distance_to_next_waypoint(scenario.lat, scenario.lon, end.lat, end.lon);
	mission_route::Position midpoint{};
	create_waypoint_from_line_and_dist(scenario.lat, scenario.lon, end.lat, end.lon,
					   length_m * 0.5f, &midpoint.lat, &midpoint.lon);
	midpoint.lon = matrix::wrap(midpoint.lon, -180.0, 180.0);
	midpoint.alt = kAlt + 50.f;
	auto batch = singleReferenceBatch(midpoint);
	mission_route::RouteDistanceSummary distance_summary{};
	ASSERT_EQ(projection.findProjectionCandidates(scanRequest(60.f), batch, distance_summary),
		  mission_route::FailureReason::kNone);
	ASSERT_EQ(batch.items[0].candidate_buffer.count, 1);
	const auto &candidate = batch.items[0].candidate_buffer.candidates[0];
	EXPECT_NEAR(candidate.dist.xtrack_m, 0.f, 0.01f);
	EXPECT_LT(get_distance_to_next_waypoint(midpoint.lat, midpoint.lon,
						candidate.projection.lat, candidate.projection.lon), 0.01f);
	EXPECT_NEAR(candidate.dist.along_segment_m, length_m * 0.5f, 0.01f);
	EXPECT_NEAR(candidate.projection.alt, midpoint.alt, 0.01f);
}

INSTANTIATE_TEST_SUITE_P(
	LongLegs,
	MissionRouteProjectionCoordinateTest,
	::testing::Values(
		ProjectionCoordinateCase{"Eastward", 47.4, 8.5, 0.f, 20000.f},
		ProjectionCoordinateCase{"Northward", 47.4, 8.5, 20000.f, 0.f},
		ProjectionCoordinateCase{"HighLatitude", 75.0, 8.5, 0.f, 20000.f},
		ProjectionCoordinateCase{"AcrossAntimeridian", 47.4, 179.9, 0.f, 20000.f}
	),
	[](const ::testing::TestParamInfo<ProjectionCoordinateCase> &param_info)
{
	return param_info.param.name;
}
);

// ---- Vehicle projection segment selection ----

// After the final waypoint, a trailing command retains the whole last leg as the continuity reference.
TEST_F(MissionRouteProjectionLocalSegmentTest, TrailingCommandRetainsLastSegmentBounds)
{
	// D(3) <--------- C(2)
	//                  ^
	//        P         |
	// A(0) ---------> B(1)
	// Assume C -> D was completed before a GoTo to P; item 4 is the transition after D.
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 1000.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 1000.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makeVtolTransitionItem(kVtolMc),
	};
	TestProjection projection(mission);
	const auto vehicle = makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 500.f, kAlt);
	config.projection_search_distance_m = 100.f;

	auto batch = singleReferenceBatch(vehicle);
	auto request = scanRequest(config.projection_search_distance_m);
	request.mission_index = 4;
	mission_route::RouteDistanceSummary summary{};
	ASSERT_EQ(projection.findProjectionCandidates(request, batch, summary), mission_route::FailureReason::kNone);
	ASSERT_TRUE(summary.current_segment_bounds.valid());
	// Both endpoints of C -> D are needed: using only D would also select that leg in this example.
	EXPECT_NEAR(summary.current_segment_bounds.start_dist_along_route_m, 1100.f, kDistanceTolerance);
	EXPECT_NEAR(summary.current_segment_bounds.end_dist_along_route_m, 2100.f, kDistanceTolerance);

	mission_route::ProjectionContext context{};
	ASSERT_EQ(projection.collectVehicleProjection(vehicle, request.mission_index, config, batch, context),
		  mission_route::FailureReason::kNone);
	EXPECT_EQ(context.route_projection.segment.start.idx, 2);
	EXPECT_EQ(context.route_projection.segment.end.idx, 3);
}

// When two route legs are nearby, prefer the one that owns mission_index over the geometrically closer leg.
TEST_F(MissionRouteProjectionLocalSegmentTest, PrefersCurrentMissionSegmentOverCloserAlternative)
{
	// 3 -------- 2
	//            |
	//      P     |
	// 0 -------- 1
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f,    0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f, 1000.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 1000.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f,    0.f, kAlt),
	};
	TestProjection projection(mission);
	auto batch = singleReferenceBatch({});
	const mission_route::Position vehicle = makePositionFromOffset(kBaseLat, kBaseLon, 10.f, 500.f, kAlt);
	config.projection_search_distance_m = 150.f;

	mission_route::ProjectionContext projection_context{};
	const mission_route::FailureReason status =
		projection.collectVehicleProjection(vehicle, 3, config, batch, projection_context);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_NE(findCandidate(batch.items[0].candidate_buffer, 0, 1), nullptr);
	EXPECT_NE(findCandidate(batch.items[0].candidate_buffer, 2, 3), nullptr);
	EXPECT_EQ(projection_context.route_projection.segment.start.idx, 2);
	EXPECT_EQ(projection_context.route_projection.segment.end.idx, 3);
	EXPECT_NEAR(projection_context.route_projection.dist.xtrack_m, 90.f, kDistanceTolerance);
}

// Reverse route following changes which segment owns a boundary waypoint.
TEST_F(MissionRouteProjectionLocalSegmentTest, ReverseFlightPrefersReverseCurrentSegment)
{
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f,   0.f, kAlt), // id 0
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f,   0.f, kAlt), // id 1
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt), // id 2
	};
	TestProjection projection(mission);
	auto batch = singleReferenceBatch({});
	config.current_route_direction_reversed = true;
	const mission_route::Position vehicle = makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 10.f, kAlt);

	mission_route::ProjectionContext projection_context{};
	const mission_route::FailureReason status =
		projection.collectVehicleProjection(vehicle, 1, config, batch, projection_context);

	// Expected segment is 1-2 because flying reverse and targeting idx 1 (would have been 0-1 if flying nominal)
	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_EQ(projection_context.route_projection.segment.start.idx, 1);
	EXPECT_EQ(projection_context.route_projection.segment.end.idx, 2);
}

// DO_JUMP targets an earlier command, but the next position is after the jump. Its edge shares the
// nominal segment's endpoints. Keep it only with its active anchor, including at zero search margin.
TEST_F(MissionRouteProjectionLocalSegmentTest, JumpEdgeWithNominalTwinRespectsAnchor)
{
	mission_item_s speed_change{};
	speed_change.nav_cmd = NAV_CMD_DO_CHANGE_SPEED;
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f, 0.f, kAlt), // id 0
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt), // id 1: jump source
		speed_change,                                                     // id 2: jump target
		makeDoJump(2, 2, 2),                                              // id 3: exhausted, edge [1->4]
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt), // id 4
	};
	TestProjection projection(mission);
	const mission_route::Position vehicle = makePositionFromOffset(kBaseLat, kBaseLon, 150.f, 10.f, kAlt);

	for (const float margin : {0.f, 60.f}) {
		config.projection_search_distance_m = margin;

		for (const bool anchored : {false, true}) {
			config.active_jump_anchor.jump_item_index = anchored ? 3 : -1;

			// Index 4 lies in the nominal segment; index 1 only gives both candidates the same score.
			for (const int32_t mission_index : {4, 1}) {
				SCOPED_TRACE(::testing::Message() << "margin " << margin << " anchored " << anchored
					     << " mission index " << mission_index);
				auto batch = singleReferenceBatch({});
				mission_route::ProjectionContext projection_context{};
				const mission_route::FailureReason status =
					projection.collectVehicleProjection(vehicle, mission_index, config, batch, projection_context);

				ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
				EXPECT_EQ(batch.source, mission_route::ProjectionSource::kVehicle);
				EXPECT_EQ(projection_context.route_projection.segment.isLoop(), anchored);
				EXPECT_EQ(projection_context.route_projection.segment.jump_item_index, anchored ? 3 : -1);
				EXPECT_EQ(projection_context.route_projection.segment.start.idx, 1);
				EXPECT_EQ(projection_context.route_projection.segment.end.idx, 4);
				EXPECT_EQ(projection_context.loop_bounds.valid(), anchored);
			}
		}
	}

	// A safe point scan has no anchor: at the same point it keeps only the nominal twin, whatever the vehicle flies.
	auto batch = singleReferenceBatch(vehicle);
	batch.source = mission_route::ProjectionSource::kSafePoint;
	mission_route::RouteDistanceSummary distances{};
	ASSERT_EQ(projection.findProjectionCandidates(scanRequest(0.f), batch, distances),
		  mission_route::FailureReason::kNone);
	ASSERT_EQ(batch.items[0].candidate_buffer.count, 1);
	EXPECT_EQ(batch.items[0].candidate_buffer.candidates[0].segment.jump_item_index, -1);
}

// Closer legs fill the candidate buffer. The nominal twin must keep its place there: dropping it
// would let the unanchored jump edge win the branch-in.
TEST_F(MissionRouteProjectionLocalSegmentTest, JumpEdgeTwinSurvivesFullCandidateBuffer)
{
	mission_item_s speed_change{};
	speed_change.nav_cmd = NAV_CMD_DO_CHANGE_SPEED;
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f,  0.f, kAlt), // id 0
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f,  0.f, kAlt), // id 1: jump source
		speed_change,                                                      // id 2: jump target
		makeDoJump(2, 2, 2),                                               // id 3: exhausted, edge [1->4]
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f,  0.f, kAlt), // id 4: [1->4] 10 m away
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 18.f, kAlt), // id 5
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 18.f, kAlt), // id 6: [5->6] 8 m away
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 14.f, kAlt), // id 7
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 14.f, kAlt), // id 8: [7->8] 4 m away
	};
	TestProjection projection(mission);
	const mission_route::Position vehicle = makePositionFromOffset(kBaseLat, kBaseLon, 150.f, 10.f, kAlt);

	for (const bool anchored : {false, true}) {
		SCOPED_TRACE(::testing::Message() << "anchored " << anchored);
		config.active_jump_anchor.jump_item_index = anchored ? 3 : -1;
		auto batch = singleReferenceBatch({});
		mission_route::ProjectionContext projection_context{};
		const mission_route::FailureReason status =
			projection.collectVehicleProjection(vehicle, 4, config, batch, projection_context);

		ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
		EXPECT_EQ(projection_context.route_projection.segment.jump_item_index, anchored ? 3 : -1);
		EXPECT_EQ(projection_context.route_projection.segment.start.idx, 1);
		EXPECT_EQ(projection_context.route_projection.segment.end.idx, 4);
	}
}

// The anchor records that the vehicle is currently executing the DO_JUMP at idx 3, i.e. flying
// the [2->0] return leg toward target idx 0. Projection must stay on that leg (~46 m away) even
// though nominal [0-1] is only 10 m away: switching legs would silently drop the pending repeats.
TEST_F(MissionRouteProjectionLocalSegmentTest, PrefersStoredLoopAnchor)
{
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f,   0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f,   0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt),
		makeDoJump(0, 2, 0),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f,   0.f, kAlt),
	};
	TestProjection projection(mission);
	auto batch = singleReferenceBatch({});

	config.active_jump_anchor.jump_item_index = 3; // mid-jump: the vehicle flies [2->0], not [0-1]

	const mission_route::Position vehicle = makePositionFromOffset(kBaseLat, kBaseLon, 75.f, 10.f, kAlt);
	mission_route::ProjectionContext projection_context{};
	const mission_route::FailureReason status =
		projection.collectVehicleProjection(vehicle, 0, config, batch, projection_context);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_TRUE(projection_context.route_projection.segment.isLoop());
	EXPECT_EQ(projection_context.route_projection.segment.jump_item_index, 3);
	EXPECT_TRUE(projection_context.route_projection.segment.has_remaining_repeats);
	EXPECT_EQ(projection_context.route_projection.segment.start.idx, 2);
	EXPECT_EQ(projection_context.route_projection.segment.end.idx, 0);
	ASSERT_TRUE(projection_context.loop_bounds.valid());
	EXPECT_NEAR(projection_context.loop_bounds.start_dist_along_route_m, 200.f, kDistanceTolerance);
	EXPECT_NEAR(projection_context.loop_bounds.end_dist_along_route_m, 0.f, kDistanceTolerance);
}

// A leading non-position item shifts the route start; pre-route mission indices still get start bounds.
TEST_F(MissionRouteProjectionLocalSegmentTest, PreRouteMissionIndexResolvesRouteStartBounds)
{
	const std::vector<mission_item_s> mission = {
		makeVtolTransitionItem(kVtolMc), // 0: before the route
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f, 0.f, kAlt),     // 1
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),     // 2
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),     // 3
	};
	TestProjection projection(mission);

	for (const int32_t mission_index : {0, 1}) {
		SCOPED_TRACE(::testing::Message() << "mission index " << mission_index);
		auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 10.f, kAlt));
		mission_route::ProjectionScanRequest request = scanRequest(60.f);
		request.mission_index = mission_index;

		mission_route::RouteDistanceSummary distance_summary{};
		const mission_route::FailureReason status =
			projection.findProjectionCandidates(request, batch, distance_summary);

		ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
		ASSERT_TRUE(distance_summary.current_segment_bounds.valid());
		EXPECT_FLOAT_EQ(distance_summary.current_segment_bounds.start_dist_along_route_m, 0.f);
		EXPECT_FLOAT_EQ(distance_summary.current_segment_bounds.end_dist_along_route_m, 0.f);
	}
}

// Segment ownership differs at nominal and reverse boundaries.
TEST_F(MissionRouteProjectionLocalSegmentTest, IsIndexInProjectionSegmentHandlesDirectionBoundaries)
{
	mission_route::Segment segment{};
	segment.start.idx = 2;
	segment.start.nav_cmd = NAV_CMD_WAYPOINT;
	segment.end.idx = 4;
	segment.end.nav_cmd = NAV_CMD_WAYPOINT;

	auto expect_match = [&](int32_t mission_index, bool reverse, bool expected) {
		EXPECT_EQ(mission_route::isIndexInProjectionSegment(segment, mission_index, reverse), expected)
				<< "mission_index=" << mission_index << " reverse=" << reverse;
	};

	// nominal direction ]2, 4]
	expect_match(1, false, false);
	expect_match(2, false, false);
	expect_match(3, false, true);
	expect_match(4, false, true);
	expect_match(5, false, false);
	expect_match(-1, false, false);

	// reverse direction [2, 4[
	expect_match(1, true, false);
	expect_match(2, true, true);
	expect_match(3, true, true);
	expect_match(4, true, false);
	expect_match(5, true, false);
	expect_match(-1, true, false);
}

struct ProjectionDatasetCase {
	const char *name;
	bool use_corner_dataset;
	double lat;
	double lon;
	float alt;
	int32_t mission_index;
	int32_t expected_start_idx;
	int32_t expected_end_idx;
};

static constexpr std::array<ProjectionDatasetCase, 8> kProjectionDatasetCases{{
		{"DefaultOnCurrentSegment", false, 46.10508903154495, 2.302372024012729, 463.0f, 2, 1, 2},
		{"DefaultOnSameSegment", false, 46.098944316424465, 2.2977800821792327, 475.6f, 1, 0, 1},
		{"DefaultFrontBackDifferentSegment", false, 46.10795279737903, 2.299475977516394, 454.4f, 5, 4, 5},
		{"DefaultCoincidingSegments", false, 46.11174050459439, 2.2876843642852362, 475.9f, 8, 7, 8},
		{"DefaultAtRouteEnd", false, 46.112843317707494, 2.3059421291432525, 455.4f, 15, 14, 15},
		{"CornerOnSeg1To2", true, 46.103348739288705, 2.3235968076446945, 479.7f, 2, 1, 2},
		{"CornerOnSeg4To5", true, 46.10205080248656, 2.318838207366314, 462.1f, 5, 4, 5},
		{"CornerOnSmallSegment", true, 46.10361319095525, 2.3183349874167636, 462.6f, 13, 12, 13},
	}};

class MissionRouteProjectionDatasetTest : public MissionRouteProjectionTestBase,
	public ::testing::WithParamInterface<ProjectionDatasetCase> {};

TEST_P(MissionRouteProjectionDatasetTest, SelectsExpectedSegment)
{
	const ProjectionDatasetCase &scenario = GetParam();
	const std::vector<mission_item_s> mission =
		scenario.use_corner_dataset ? corner_dataset::mission() : default_dataset::mission();
	TestProjection projection(mission);
	auto batch = singleReferenceBatch({});
	const mission_route::Position vehicle = makePositionAbsolute(scenario.lat, scenario.lon, scenario.alt);

	mission_route::ProjectionContext projection_context{};
	const mission_route::FailureReason status =
		projection.collectVehicleProjection(vehicle, scenario.mission_index, config, batch, projection_context);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	EXPECT_EQ(projection_context.route_projection.segment.start.idx, scenario.expected_start_idx);
	EXPECT_EQ(projection_context.route_projection.segment.end.idx, scenario.expected_end_idx);
}

INSTANTIATE_TEST_SUITE_P(
	RealWorldGeometry,
	MissionRouteProjectionDatasetTest,
	::testing::ValuesIn(kProjectionDatasetCases),
	[](const ::testing::TestParamInfo<ProjectionDatasetCase> &param_info)
{
	return param_info.param.name;
}
);

// ---- Candidate scanning and local minima ----

enum class SegmentLengthExpectation {
	kNonzero,
	kZero,
};

struct EndpointLocalMinimumCase {
	const char *name;
	std::vector<mission_item_s> mission;
	mission_route::Position reference;
	double expected_projection_lat;
	double expected_projection_lon;
	float expected_projection_alt;
	int32_t expected_segment_start;
	int32_t expected_segment_end;
	SegmentLengthExpectation expected_segment_length;
};

class MissionRouteProjectionEndpointLocalMinimumTest : public MissionRouteProjectionTestBase,
	public ::testing::WithParamInterface<EndpointLocalMinimumCase> {};

// References beyond the route keep endpoint projections. Leading stacks use the outgoing leg
// at the top-of-stack altitude; terminal LAND stacks keep the preceding waypoint's altitude.
TEST_P(MissionRouteProjectionEndpointLocalMinimumTest, KeepsEndpointCandidate)
{
	const EndpointLocalMinimumCase &scenario = GetParam();
	TestProjection projection(scenario.mission);
	auto batch = singleReferenceBatch(scenario.reference);

	mission_route::RouteDistanceSummary distance_summary{};
	const mission_route::FailureReason status =
		projection.findProjectionCandidates(scanRequest(config.safe_point_projection_search_distance_m), batch,
				distance_summary);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	const mission_route::RouteProjectionCandidate *candidate =
		findCandidate(batch.items[0].candidate_buffer, scenario.expected_segment_start, scenario.expected_segment_end);
	ASSERT_NE(candidate, nullptr);
	EXPECT_NEAR(candidate->projection.lat, scenario.expected_projection_lat, kLatLonToleranceDeg);
	EXPECT_NEAR(candidate->projection.lon, scenario.expected_projection_lon, kLatLonToleranceDeg);
	EXPECT_NEAR(candidate->projection.alt, scenario.expected_projection_alt, 0.01f);
	EXPECT_EQ(candidate->dist.segment_length_m <= FLT_EPSILON,
		  scenario.expected_segment_length == SegmentLengthExpectation::kZero);
}

INSTANTIATE_TEST_SUITE_P(
	EndpointLocalMinima,
	MissionRouteProjectionEndpointLocalMinimumTest,
	::testing::Values(
EndpointLocalMinimumCase{
	"RallyBehindTakeoff",
	{
		makeTakeoffItem(47.0000000, 8.0000000, 500.f),
		makePositionItem(47.0000000, 8.0010000, 500.f),
		makeVtolTransitionItem(kVtolFw),
		makePositionItem(47.0000000, 8.0020000, 500.f),
	},
	makePositionAbsolute(47.0000000, 7.9990000, 500.f),
	47.0, 8.0, 500.f, 0, 1, SegmentLengthExpectation::kNonzero
},
EndpointLocalMinimumCase{
	"StackedWaypointAboveTakeoff",
	{
		makeTakeoffItem(47.0000000, 8.0000000, 500.f),
		makePositionItem(47.0000000, 8.0000000, 550.f),
		makeVtolTransitionItem(kVtolFw),
		makePositionItem(47.0000000, 8.0020000, 500.f),
	},
	makePositionAbsolute(47.0000000, 7.9990000, 500.f),
	47.0, 8.0, 550.f, 1, 3, SegmentLengthExpectation::kNonzero
},
EndpointLocalMinimumCase{
	"StackedWaypointAboveLand",
	{
		makeTakeoffItem(47.0000000, 8.0000000, 500.f),
		makePositionItem(47.0000000, 8.0010000, 500.f),
		makePositionItem(47.0000000, 8.0020000, 550.f),
		makeLandItem(47.0000000, 8.0020000, 500.f),
	},
	makePositionAbsolute(47.0000000, 8.0030000, 500.f),
	47.0, 8.002, 550.f, 2, 3, SegmentLengthExpectation::kZero
},
EndpointLocalMinimumCase{
	"RallyBeyondRouteEnd",
	{
		makeTakeoffItem(47.0000000, 8.0000000, 500.f),
		makePositionItem(47.0000000, 8.0010000, 500.f),
		makePositionItem(47.0000000, 8.0020000, 500.f),
	},
	makePositionAbsolute(47.0000000, 8.0030000, 500.f),
	47.0, 8.002, 500.f, 1, 2, SegmentLengthExpectation::kNonzero
}
	),
[](const ::testing::TestParamInfo<EndpointLocalMinimumCase> &param_info)
{
	return param_info.param.name;
}
);

// Both V legs project the reference onto the shared apex. The corner is a genuine local
// minimum and must be kept, but only once.
TEST_F(MissionRouteProjectionCandidateSelectionTest, KeepsPositiveVCornerLocalMinimum)
{
	//      P
	//
	//      1
	//     / \  legs [0-1] and [1-2]
	//    0   2
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f, -100.f, kAlt), // 0: left foot
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f,    0.f, kAlt), // 1: apex
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f,  100.f, kAlt), // 2: right foot
	};
	TestProjection projection(mission);
	auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt));

	mission_route::RouteDistanceSummary distance_summary{};
	const mission_route::FailureReason status =
		projection.findProjectionCandidates(scanRequest(60.f), batch, distance_summary);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	ASSERT_EQ(batch.items[0].candidate_buffer.count, 1U);
	const mission_route::RouteProjectionCandidate &candidate = batch.items[0].candidate_buffer.candidates[0];
	EXPECT_EQ(candidate.segment.start.idx, 1);
	EXPECT_EQ(candidate.segment.end.idx, 2);
	EXPECT_NEAR(candidate.projection.lat, mission[1].lat, kLatLonToleranceDeg);
	EXPECT_NEAR(candidate.projection.lon, mission[1].lon, kLatLonToleranceDeg);
	EXPECT_NEAR(candidate.dist.xtrack_m, 100.f, kDistanceTolerance);
}

// Intermediate waypoints on a straight line are not real local minima.
TEST_F(MissionRouteProjectionCandidateSelectionTest, StraightLineIgnoresNonMinCorners)
{
	std::vector<mission_item_s> mission;

	for (int i = 0; i < 10; ++i) {
		mission.push_back(makePositionItemFromOffset(kBaseLat, kBaseLon,
				  static_cast<float>(i * 100), 0.f, kAlt));
	}

	TestProjection projection(mission);
	auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, 450.f, 50.f, kAlt));

	mission_route::RouteDistanceSummary distance_summary{};
	const mission_route::FailureReason status =
		projection.findProjectionCandidates(scanRequest(60.f), batch, distance_summary);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	ASSERT_EQ(batch.items[0].candidate_buffer.count, 1U);
	EXPECT_EQ(batch.items[0].candidate_buffer.candidates[0].segment.start.idx, 4);
	EXPECT_EQ(batch.items[0].candidate_buffer.candidates[0].segment.end.idx, 5);
}

// A positive search margin includes its boundary regardless of which segment is scanned first.
TEST_F(MissionRouteProjectionCandidateSelectionTest, KeepsCandidateExactlyOnPositiveSearchMargin)
{
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 100.f, kAlt),
	};
	TestProjection projection(mission);
	auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 25.f, kAlt));
	mission_route::RouteDistanceSummary summary{};
	ASSERT_EQ(projection.findProjectionCandidates(scanRequest(200.f), batch, summary), mission_route::FailureReason::kNone);
	const auto *near_candidate = findCandidate(batch.items[0].candidate_buffer, 0, 1);
	const auto *far_candidate = findCandidate(batch.items[0].candidate_buffer, 2, 3);
	ASSERT_NE(near_candidate, nullptr);
	ASSERT_NE(far_candidate, nullptr);
	const float margin = far_candidate->dist.xtrack_m - near_candidate->dist.xtrack_m;
	ASSERT_GT(margin, 0.f);

	ASSERT_EQ(projection.findProjectionCandidates(scanRequest(margin), batch, summary), mission_route::FailureReason::kNone);
	EXPECT_NE(findCandidate(batch.items[0].candidate_buffer, 0, 1), nullptr);
	EXPECT_NE(findCandidate(batch.items[0].candidate_buffer, 2, 3), nullptr);
}

// Zero margin keeps the first closest candidate
TEST_F(MissionRouteProjectionCandidateSelectionTest, ZeroMarginKeepsFirstExactClosestCandidate)
{
	// Two jump edges with identical geometry make the scan-order tie visible.
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f,   0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f,   0.f, kAlt),
		makeDoJump(0, 3, 1), // scanned first: wins the tie
		makeDoJump(0, 3, 1), // identical geometry scanned second: dropped
		makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 100.f, kAlt),
	};
	TestProjection projection(mission);
	auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt));

	mission_route::RouteDistanceSummary distance_summary{};
	const mission_route::FailureReason status =
		projection.findProjectionCandidates(scanRequest(0.f), batch, distance_summary);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	const mission_route::ProjectionCandidateBuffer &candidates = batch.items[0].candidate_buffer;
	ASSERT_EQ(candidates.count, 1U);
	const mission_route::RouteProjectionCandidate &candidate = candidates.candidates[0];
	EXPECT_TRUE(candidate.segment.isLoop());
	EXPECT_EQ(candidate.segment.jump_item_index, 3);
	EXPECT_EQ(candidate.segment.start.idx, 2);
	EXPECT_EQ(candidate.segment.end.idx, 0);
	EXPECT_NEAR(candidate.dist.xtrack_m, 0.f, kDistanceTolerance);
}

// A DO_JUMP with all repeats consumed is no longer an obligation, but its return leg is still
// flyable route geometry: the scan must keep projecting onto it, only without the repeat duty.
TEST_F(MissionRouteProjectionCandidateSelectionTest, ExhaustedJumpEdgeRemainsRouteGeometry)
{
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f,   0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f,   0.f, kAlt),
		makeDoJump(0, 3, 3), // exhausted: 3 of 3 repeats done
		makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 100.f, kAlt),
	};
	TestProjection projection(mission);
	auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt));

	mission_route::RouteDistanceSummary distance_summary{};
	const mission_route::FailureReason status =
		projection.findProjectionCandidates(scanRequest(60.f), batch, distance_summary);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	const mission_route::RouteProjectionCandidate *candidate = findCandidate(batch.items[0].candidate_buffer, 2, 0);
	ASSERT_NE(candidate, nullptr);
	EXPECT_TRUE(candidate->segment.isLoop());
	EXPECT_EQ(candidate->segment.jump_item_index, 3);
	EXPECT_FALSE(candidate->segment.has_remaining_repeats);
	EXPECT_NEAR(candidate->dist.xtrack_m, 0.f, kDistanceTolerance);
}

// With a wide margin the scanner keeps all four sides of the rectangle, closest first.
TEST_F(MissionRouteProjectionCandidateSelectionTest, KeepsFourClosestRectangleSides)
{
	// 3 -------- 2
	// |  P       |
	// 4/0 ------ 1
	//
	// Waypoint 4 closes the left side by returning to waypoint 0's position.
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,    0.f,    0.f, kAlt), // 0: bottom-left
		makePositionItemFromOffset(kBaseLat, kBaseLon,    0.f, 1000.f, kAlt), // 1: bottom-right
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 1000.f, kAlt), // 2: top-right
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f,    0.f, kAlt), // 3: top-left
		makePositionItemFromOffset(kBaseLat, kBaseLon,    0.f,    0.f, kAlt), // 4: closes left side
	};
	TestProjection projection(mission);
	auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, 500.f, 100.f, kAlt));

	mission_route::RouteDistanceSummary distance_summary{};
	const mission_route::FailureReason status =
		projection.findProjectionCandidates(scanRequest(2000.f), batch, distance_summary);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	const mission_route::ProjectionCandidateBuffer &candidates = batch.items[0].candidate_buffer;
	ASSERT_EQ(candidates.count, mission_route::kMaxSegmentCandidates);
	EXPECT_EQ(candidates.candidates[0].segment.start.idx, 3);
	EXPECT_NE(findCandidate(candidates, 0, 1), nullptr);
	EXPECT_NE(findCandidate(candidates, 1, 2), nullptr);
	EXPECT_NE(findCandidate(candidates, 2, 3), nullptr);
	EXPECT_NE(findCandidate(candidates, 3, 4), nullptr);
}

// Duplicate corner waypoints must not hide the real branch-off minimum after the stack.
TEST_F(MissionRouteProjectionCandidateSelectionTest, DuplicateCornerWaypointsDoNotEvictValidCandidate)
{
	std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f,   0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f,   0.f, kAlt),
	};

	// Stack duplicate waypoints at the same corner position.
	for (int i = 0; i < 8; ++i) {
		mission.push_back(makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 200.f, kAlt));
	}

	mission.push_back(makePositionItemFromOffset(kBaseLat, kBaseLon, 400.f, 200.f, kAlt));

	TestProjection projection(mission);
	auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, 300.f, 250.f, kAlt));

	mission_route::RouteDistanceSummary distance_summary{};
	const mission_route::FailureReason status =
		projection.findProjectionCandidates(scanRequest(500.f), batch, distance_summary);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	const mission_route::RouteProjectionCandidate *candidate = findCandidate(batch.items[0].candidate_buffer, 9, 10);
	ASSERT_NE(candidate, nullptr);
	EXPECT_NEAR(candidate->dist.xtrack_m, 50.f, kDistanceTolerance);
}

// A far leg skipped by the cross-track bound still hands its corner state to the stacked waypoints
// after it. Each stacked step is within the corner tolerance, but together they move 3 m closer.
TEST_F(MissionRouteProjectionEdgeCaseTest, FarLegBeforeStackedWaypointsKeepsTheirEndCandidate)
{
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   97.5f, -300.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon,   97.5f,  300.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, -100.f,    0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon,    0.f,    0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon,    1.05f,  0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon,    2.1f,   0.f, kAlt),
		makeLandItemFromOffset(kBaseLat, kBaseLon,        3.15f,  0.f, kAlt),
	};
	TestProjection projection(mission);
	auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 0.f, kAlt));

	mission_route::RouteDistanceSummary distance_summary{};
	const mission_route::FailureReason status =
		projection.findProjectionCandidates(scanRequest(0.f), batch, distance_summary);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	const mission_route::ProjectionCandidateBuffer &candidates = batch.items[0].candidate_buffer;
	ASSERT_EQ(candidates.count, 1U);
	EXPECT_EQ(candidates.candidates[0].segment.start.idx, 5);
	EXPECT_EQ(candidates.candidates[0].segment.end.idx, 6);
}

// Zigzag route to have several local minimums.
TEST_F(MissionRouteProjectionEdgeCaseTest, ZigzagMissionStressesCandidateBuffer)
{
	std::vector<mission_item_s> mission;

	for (int i = 0; i < 8; ++i) {
		const float north = (i % 2 == 0) ? 0.f : 200.f;
		const float east = static_cast<float>(i * 150);
		mission.push_back(makePositionItemFromOffset(kBaseLat, kBaseLon, north, east, kAlt));
	}

	TestProjection projection(mission);
	// Above the central apex, [4->5] and [5->6] both project onto waypoint 5. Only the latter is
	// the V-corner minimum; rejecting the duplicate leaves room for the next genuine minimum.
	auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, 300.f, 680.f, kAlt));

	mission_route::RouteDistanceSummary distance_summary{};
	const mission_route::FailureReason status =
		projection.findProjectionCandidates(scanRequest(500.f), batch, distance_summary);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	ASSERT_EQ(batch.items[0].candidate_buffer.count, 4U);
	EXPECT_EQ(batch.items[0].candidate_buffer.candidates[0].segment.start.idx, 5);
	EXPECT_EQ(batch.items[0].candidate_buffer.candidates[0].segment.end.idx, 6);
	EXPECT_EQ(findCandidate(batch.items[0].candidate_buffer, 4, 5), nullptr);
	EXPECT_NE(findCandidate(batch.items[0].candidate_buffer, 3, 4), nullptr);
	EXPECT_NE(findCandidate(batch.items[0].candidate_buffer, 6, 7), nullptr);
	EXPECT_NE(findCandidate(batch.items[0].candidate_buffer, 1, 2), nullptr);
}

// All points in one batch share a single route walk instead of one mission pass per point.
TEST_F(MissionRouteProjectionCandidateSelectionTest, BatchedPointsShareMissionItemReads)
{
	static constexpr uint8_t kTwoPointBatchSize{2};
	static_assert(mission_route::kMaxSafePointBatch >= kTwoPointBatchSize,
		      "batching requires at least two point slots");

	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt),
	};
	// Independent read counters for the one-point and the two-point scan.
	const VectorProvider one_point_provider = makeRouteProvider(mission);
	const VectorProvider two_point_provider = makeRouteProvider(mission);
	mission_route::MissionRouteProjection one_point_projection(one_point_provider);
	mission_route::MissionRouteProjection two_point_projection(two_point_provider);

	// The two-point batch reuses the shared point and adds one near another segment.
	const mission_route::Position shared_point =
		makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 10.f, kAlt);
	auto one_point_batch = singleReferenceBatch(shared_point);
	mission_route::ProjectionReferenceBatch two_point_batch{};
	two_point_batch.count = kTwoPointBatchSize;
	two_point_batch.items[0].position = shared_point;
	two_point_batch.items[1].position = makePositionFromOffset(kBaseLat, kBaseLon, 150.f, -15.f, kAlt);

	mission_route::RouteDistanceSummary one_point_summary{};
	mission_route::RouteDistanceSummary two_point_summary{};
	const mission_route::FailureReason one_point_status =
		one_point_projection.findProjectionCandidates(scanRequest(60.f), one_point_batch,
				one_point_summary);
	const mission_route::FailureReason two_point_status =
		two_point_projection.findProjectionCandidates(scanRequest(60.f), two_point_batch,
				two_point_summary);

	ASSERT_EQ(one_point_status, mission_route::FailureReason::kNone)
			<< mission_route::failureReasonString(one_point_status);
	ASSERT_GT(one_point_batch.items[0].candidate_buffer.count, 0U);
	ASSERT_EQ(two_point_status, mission_route::FailureReason::kNone)
			<< mission_route::failureReasonString(two_point_status);

	// The points 50 m and 150 m north project onto segments [0->1] and [1->2], respectively.
	for (uint8_t i = 0; i < kTwoPointBatchSize; ++i) {
		SCOPED_TRACE(static_cast<int>(i));
		const auto &buffer = two_point_batch.items[i].candidate_buffer;
		ASSERT_GT(buffer.count, 0U);
		EXPECT_EQ(buffer.candidates[0].segment.start.idx, i);
		EXPECT_EQ(buffer.candidates[0].segment.end.idx, i + 1);
	}

	EXPECT_EQ(one_point_summary.route_end_index, 3);
	EXPECT_EQ(two_point_summary.route_end_index, 3);
	EXPECT_NEAR(one_point_summary.route_length, 300.f, kDistanceTolerance);
	EXPECT_NEAR(two_point_summary.route_length, 300.f, kDistanceTolerance);
	// The second point adds no mission reads, one route walk serves the whole batch.
	EXPECT_EQ(one_point_provider.missionLoadCount(), static_cast<int>(mission.size()));
	EXPECT_EQ(two_point_provider.missionLoadCount(), static_cast<int>(mission.size()));
}

// ---- Route segment cursor ----

// Relative mission altitudes need a finite home altitude to become AMSL.
TEST_F(MissionRouteProjectionLocalSegmentTest, RelativeAltitudeRequiresFiniteHomeAltitude)
{
	mission_item_s relative_item = makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, 50.f);
	relative_item.frame = navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT;
	const std::vector<mission_item_s> relative_mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		relative_item,
	};
	VectorProvider relative_provider = makeRouteProvider(relative_mission);
	mission_route::RouteSegmentCursor relative_cursor(relative_provider, NAN);
	mission_route::RouteSegmentView segment{};

	ASSERT_TRUE(relative_cursor.init()) << mission_route::failureReasonString(relative_cursor.failureReason());
	EXPECT_FALSE(relative_cursor.next(segment));
	EXPECT_TRUE(relative_cursor.failed());
	EXPECT_EQ(relative_cursor.failureReason(), mission_route::FailureReason::kPositionItemInvalid);

	// Absolute altitude missions do not depend on home altitude.
	const std::vector<mission_item_s> absolute_mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
	};
	VectorProvider absolute_provider = makeRouteProvider(absolute_mission);
	mission_route::RouteSegmentCursor absolute_cursor(absolute_provider, NAN);

	ASSERT_TRUE(absolute_cursor.init()) << mission_route::failureReasonString(absolute_cursor.failureReason());
	EXPECT_TRUE(absolute_cursor.next(segment));
	EXPECT_FALSE(absolute_cursor.failed());
}

// The route walk stops at the first landing command even if valid positions follow it.
TEST_F(RouteSegmentCursorTest, StopsAtFirstLandBeforePostLandPositions)
{
	for (const uint16_t landing_command : {
		     static_cast<uint16_t>(NAV_CMD_LAND),
		     static_cast<uint16_t>(NAV_CMD_VTOL_LAND)
	     }) {
		SCOPED_TRACE(::testing::Message() << "landing command " << landing_command);
		std::vector<mission_item_s> mission = {
			makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
			makeLandItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt - 50.f),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt),
		};
		mission[2].nav_cmd = landing_command;
		VectorProvider provider = makeRouteProvider(mission);
		mission_route::RouteSegmentCursor cursor(provider, config.home_altitude_amsl);
		std::vector<mission_route::RouteSegmentView> segments;
		mission_route::RouteSegmentView segment{};

		ASSERT_TRUE(cursor.init()) << mission_route::failureReasonString(cursor.failureReason());

		while (cursor.next(segment)) {
			segments.push_back(segment);
		}

		ASSERT_FALSE(cursor.failed()) << mission_route::failureReasonString(cursor.failureReason());
		ASSERT_EQ(segments.size(), 2U);
		EXPECT_EQ(segments[0].segment.start.idx, 0);
		EXPECT_EQ(segments[0].segment.end.idx, 1);
		EXPECT_FALSE(segments[0].last_segment);
		EXPECT_EQ(segments[1].segment.start.idx, 1);
		EXPECT_EQ(segments[1].segment.end.idx, 2);
		EXPECT_EQ(segments[1].segment.end.nav_cmd, landing_command);
		EXPECT_TRUE(segments[1].last_segment);
		EXPECT_NEAR(cursor.routeLength(), 200.f, kDistanceTolerance);
	}
}

// Invalid or unreadable items after LAND are outside the route and are never loaded.
TEST_F(RouteSegmentCursorTest, IgnoresInvalidAndUnreadableItemsAfterLand)
{
	for (const bool fail_tail_load : {false, true}) {
		SCOPED_TRACE(::testing::Message() << "fail tail load " << fail_tail_load);
		std::vector<mission_item_s> mission = {
			makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
			makeLandItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt - 50.f),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt),
		};

		if (!fail_tail_load) {
			mission[3].lat = static_cast<double>(NAN);
		}

		VectorProvider provider = makeRouteProvider(mission);

		if (fail_tail_load) {
			provider.setMissionLoadFailures({3});
		}

		mission_route::RouteSegmentCursor cursor(provider, config.home_altitude_amsl);
		mission_route::RouteSegmentView segment{};
		int segment_count = 0;

		ASSERT_TRUE(cursor.init()) << mission_route::failureReasonString(cursor.failureReason());

		while (cursor.next(segment)) {
			++segment_count;
		}

		EXPECT_FALSE(cursor.failed()) << mission_route::failureReasonString(cursor.failureReason());
		EXPECT_EQ(segment_count, 2);
		EXPECT_EQ(provider.missionLoadCount(), 3);
	}
}

// A jump with no position at or after its target, here back to a camera command after the last waypoint, adds no
// edge, and the walk goes on to a later loop. Every walk used to fail with kInternalError. Upload accepts such a jump
// without repeats.
TEST_F(RouteSegmentCursorTest, SkipsJumpWithoutPositionAfterTarget)
{
	mission_item_s camera{};
	camera.nav_cmd = NAV_CMD_DO_DIGICAM_CONTROL;

	for (const bool loop_after : {false, true}) {
		SCOPED_TRACE(::testing::Message() << "loop after " << loop_after);
		std::vector<mission_item_s> mission{
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
			camera,
			makeDoJump(2, 0, 0),
		};

		if (loop_after) {
			mission.push_back(makeDoJump(0, 2, 0));
		}

		VectorProvider provider = makeRouteProvider(mission);
		mission_route::RouteSegmentCursor cursor(provider, config.home_altitude_amsl);
		std::vector<mission_route::RouteSegmentView> segments;
		mission_route::RouteSegmentView segment{};

		ASSERT_TRUE(cursor.init()) << mission_route::failureReasonString(cursor.failureReason());

		while (cursor.next(segment)) {
			segments.push_back(segment);
		}

		ASSERT_FALSE(cursor.failed()) << mission_route::failureReasonString(cursor.failureReason());
		ASSERT_EQ(segments.size(), loop_after ? 2U : 1U);
		EXPECT_FALSE(segments[0].segment.isLoop());
		EXPECT_EQ(segments[0].segment.end.idx, 1);
		EXPECT_TRUE(segments[0].last_segment);
		EXPECT_NEAR(cursor.routeLength(), 100.f, kDistanceTolerance);
		EXPECT_EQ(cursor.nominalPositionIndex(), 1);

		if (loop_after) {
			EXPECT_TRUE(segments[1].segment.isLoop());
			EXPECT_EQ(segments[1].segment.jump_item_index, 4);
			EXPECT_EQ(segments[1].segment.end.idx, 0);
		}
	}
}

// A DO_JUMP with no position at or after its target adds no edge, so its anchor changes nothing.
TEST_F(MissionRouteProjectionEdgeCaseTest, AnchorOnJumpWithoutPositionAfterTargetIsIgnored)
{
	mission_item_s camera{};
	camera.nav_cmd = NAV_CMD_DO_DIGICAM_CONTROL;
	TestProjection projection({
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 1000.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 10.f, kAlt),
		camera,
		makeDoJump(3, 3, 1),
	});

	// The return leg 1 -> 2 is closer, but the flown leg 0 -> 1 wins, with or without the anchor.
	for (const int32_t anchor : {-1, 4}) {
		SCOPED_TRACE(anchor);
		auto batch = singleReferenceBatch({});
		config.active_jump_anchor = {anchor};
		mission_route::ProjectionContext projection_context{};
		const mission_route::FailureReason status = projection.collectVehicleProjection(
					makePositionFromOffset(kBaseLat, kBaseLon, 500.f, 20.f, kAlt), 1, config, batch, projection_context);

		ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
		EXPECT_FALSE(projection_context.route_projection.segment.isLoop());
		EXPECT_EQ(projection_context.route_projection.segment.end.idx, 1);
	}
}

struct DoJumpEdgeCase {
	const char *name;
	uint16_t current_count;
	bool expected_remaining_repeats;
};

class RouteSegmentCursorDoJumpTest : public MissionRouteProjectionTestBase,
	public ::testing::WithParamInterface<DoJumpEdgeCase> {};

// A DO_JUMP has no geometry of its own: the cursor emits a synthetic edge from the position
// before the jump back to the jump target, so the return leg is projectable like any segment.
// Active and exhausted jumps both emit it; only the repeat obligation differs.
TEST_P(RouteSegmentCursorDoJumpTest, EmitsSyntheticLoopEdge)
{
	const DoJumpEdgeCase &scenario = GetParam();
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makeDoJump(0, 3, scenario.current_count),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
	};
	VectorProvider provider = makeRouteProvider(mission);
	mission_route::RouteSegmentCursor cursor(provider, config.home_altitude_amsl);
	std::vector<mission_route::RouteSegmentView> segments;
	mission_route::RouteSegmentView segment{};

	ASSERT_TRUE(cursor.init()) << mission_route::failureReasonString(cursor.failureReason());

	while (cursor.next(segment)) {
		segments.push_back(segment);
	}

	ASSERT_FALSE(cursor.failed()) << mission_route::failureReasonString(cursor.failureReason());

	struct ExpectedSegment {
		int32_t start_idx;
		int32_t end_idx;
		bool is_loop;
		int32_t jump_item_index;
		bool has_remaining_repeats;
	};

	// Nominal [0-1], the synthetic [1->0] edge owned by the jump at idx 2, then the walk
	// resumes from the pre-jump position toward the next item: [1-3].
	const std::array<ExpectedSegment, 3> expected{{
			{0, 1, false, -1, false},
			{1, 0, true, 2, scenario.expected_remaining_repeats},
			{1, 3, false, -1, false},
		}};

	ASSERT_EQ(segments.size(), expected.size());

	for (size_t i = 0; i < expected.size(); ++i) {
		SCOPED_TRACE(::testing::Message() << "segment " << i);
		EXPECT_EQ(segments[i].segment.start.idx, expected[i].start_idx);
		EXPECT_EQ(segments[i].segment.end.idx, expected[i].end_idx);
		EXPECT_EQ(segments[i].segment.isLoop(), expected[i].is_loop);
		EXPECT_EQ(segments[i].segment.jump_item_index, expected[i].jump_item_index);
		EXPECT_EQ(segments[i].segment.has_remaining_repeats, expected[i].has_remaining_repeats);
	}

	EXPECT_TRUE(segments[1].segment.isLoop());
	EXPECT_FALSE(segments[0].last_segment);
	EXPECT_FALSE(segments[1].last_segment);
	EXPECT_TRUE(segments[2].last_segment);
	// The loop edge does not extend the route: length stays the nominal [0-1] plus [1-3].
	EXPECT_NEAR(cursor.routeLength(), 200.f, kDistanceTolerance);
	EXPECT_LE(provider.missionLoadCount(), 7); // No rescans: one pass plus the endpoint lookahead past the jump.
}

// Trailing jumps must preserve both the final nominal endpoint and every synthetic jump edge.
TEST_P(RouteSegmentCursorDoJumpTest, KeepsFinalNominalEndpointBeforeTerminalJumps)
{
	const DoJumpEdgeCase &scenario = GetParam();
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makeDoJump(0, 3, scenario.current_count),
		makeVtolTransitionItem(kVtolFw),
		makeDoJump(0, 3, scenario.current_count),
		makeVtolTransitionItem(kVtolMc),
	};
	VectorProvider provider = makeRouteProvider(mission);
	mission_route::RouteSegmentCursor cursor(provider, config.home_altitude_amsl);
	mission_route::RouteSegmentView segment{};

	ASSERT_TRUE(cursor.init()) << mission_route::failureReasonString(cursor.failureReason());
	ASSERT_TRUE(cursor.next(segment));
	EXPECT_FALSE(segment.segment.isLoop());
	EXPECT_EQ(segment.segment.start.idx, 0);
	EXPECT_EQ(segment.segment.end.idx, 1);
	EXPECT_TRUE(segment.last_segment);

	// Marking the nominal endpoint final must still leave every terminal jump available.
	for (const int32_t jump_index : {2, 4}) {
		ASSERT_TRUE(cursor.next(segment));
		EXPECT_TRUE(segment.segment.isLoop());
		EXPECT_EQ(segment.segment.start.idx, 1);
		EXPECT_EQ(segment.segment.end.idx, 0);
		EXPECT_EQ(segment.segment.jump_item_index, jump_index);
		EXPECT_EQ(segment.segment.has_remaining_repeats, scenario.expected_remaining_repeats);
		EXPECT_FALSE(segment.last_segment);
	}

	EXPECT_FALSE(cursor.next(segment));
	EXPECT_FALSE(cursor.failed()) << mission_route::failureReasonString(cursor.failureReason());
	EXPECT_NEAR(cursor.routeLength(), 100.f, kDistanceTolerance);
	EXPECT_EQ(cursor.nominalPositionIndex(), 1);
}

// Beyond B in A->B->DO_JUMP(A), B remains projectable and the active jump bounds remain available.
TEST_P(RouteSegmentCursorDoJumpTest, ProjectsBeyondTerminalJumpSourceOntoNominalEndpoint)
{
	const DoJumpEdgeCase &scenario = GetParam();
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makeDoJump(0, 3, scenario.current_count),
	};
	TestProjection projection(mission);
	auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, 150.f, 0.f, kAlt));
	mission_route::ProjectionScanRequest request = scanRequest(60.f);
	request.mission_index = 2;
	request.active_jump_anchor.jump_item_index = 2;
	mission_route::RouteDistanceSummary distance_summary{};
	const mission_route::FailureReason status =
		projection.findProjectionCandidates(request, batch, distance_summary);

	ASSERT_EQ(status, mission_route::FailureReason::kNone) << mission_route::failureReasonString(status);
	ASSERT_EQ(batch.items[0].candidate_buffer.count, 1U);
	const mission_route::RouteProjectionCandidate &candidate = batch.items[0].candidate_buffer.candidates[0];
	EXPECT_FALSE(candidate.segment.isLoop());
	EXPECT_EQ(candidate.segment.start.idx, 0);
	EXPECT_EQ(candidate.segment.end.idx, 1);
	EXPECT_NEAR(candidate.projection.lat, mission[1].lat, kLatLonToleranceDeg);
	EXPECT_NEAR(candidate.projection.lon, mission[1].lon, kLatLonToleranceDeg);
	EXPECT_NEAR(candidate.dist.xtrack_m, 50.f, kDistanceTolerance);
	EXPECT_NEAR(distance_summary.route_length, 100.f, kDistanceTolerance);
	EXPECT_EQ(distance_summary.route_end_index, 1);
	EXPECT_TRUE(distance_summary.current_segment_bounds.valid());
	EXPECT_NEAR(distance_summary.current_segment_bounds.start_dist_along_route_m, 100.f, kDistanceTolerance);
	EXPECT_NEAR(distance_summary.current_segment_bounds.end_dist_along_route_m, 0.f, kDistanceTolerance);
}

INSTANTIATE_TEST_SUITE_P(
	DoJumpState,
	RouteSegmentCursorDoJumpTest,
	::testing::Values(
		DoJumpEdgeCase{"Active", 1, true},
		DoJumpEdgeCase{"Exhausted", 3, false}
	),
	[](const ::testing::TestParamInfo<DoJumpEdgeCase> &param_info)
{
	return param_info.param.name;
}
);

// ---- Input validation and failures ----

class MissionRouteProjectionInvalidIndexTest : public MissionRouteProjectionTestBase,
	public ::testing::WithParamInterface<int32_t> {};

// Out-of-range mission indices are rejected.
TEST_P(MissionRouteProjectionInvalidIndexTest, RejectsOutOfRangeMissionIndex)
{
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f,   0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f,   0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt),
	};
	TestProjection projection(mission);
	auto batch = singleReferenceBatch({});
	const mission_route::Position vehicle = makePositionFromOffset(kBaseLat, kBaseLon, 100.f, 60.f, kAlt);

	mission_route::ProjectionContext projection_context{};
	EXPECT_EQ(projection.collectVehicleProjection(vehicle, GetParam(), config, batch, projection_context),
		  mission_route::FailureReason::kInvalidRequest);
}

INSTANTIATE_TEST_SUITE_P(
	InvalidIndices,
	MissionRouteProjectionInvalidIndexTest,
	::testing::Values(-1, 3) // one below the range, one at mission count
);

struct InvalidVehiclePositionCase {
	const char *name;
	double lat;
	double lon;
};

class MissionRouteProjectionInvalidVehiclePositionTest : public MissionRouteProjectionTestBase,
	public ::testing::WithParamInterface<InvalidVehiclePositionCase> {};

// Keep one representative for each validation rule.
TEST_P(MissionRouteProjectionInvalidVehiclePositionTest, RejectsInvalidVehiclePosition)
{
	const InvalidVehiclePositionCase &scenario = GetParam();
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f,   0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f,   0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 100.f, kAlt),
	};
	TestProjection projection(mission);
	auto batch = singleReferenceBatch({});
	const mission_route::Position vehicle{scenario.lat, scenario.lon, kAlt};

	mission_route::ProjectionContext projection_context{};
	const mission_route::FailureReason status =
		projection.collectVehicleProjection(vehicle, 1, config, batch, projection_context);

	EXPECT_EQ(status, mission_route::FailureReason::kNoValidGlobalPos);
}

INSTANTIATE_TEST_SUITE_P(
	InvalidVehiclePositions,
	MissionRouteProjectionInvalidVehiclePositionTest,
	::testing::Values(
		InvalidVehiclePositionCase{"NonFinite", static_cast<double>(NAN), kBaseLon},
		InvalidVehiclePositionCase{"NullIsland", 0.0, 0.0},
		InvalidVehiclePositionCase{"LatitudeOutOfRange", 91.0, kBaseLon},
		InvalidVehiclePositionCase{"LongitudeOutOfRange", kBaseLat, 181.0}
	),
	[](const ::testing::TestParamInfo<InvalidVehiclePositionCase> &param_info)
{
	return param_info.param.name;
}
);

// A single waypoint has no start/end segment pair.
TEST_F(MissionRouteProjectionEdgeCaseTest, SingleWaypointMissionHasNoSegments)
{
	const std::vector<mission_item_s> mission = {
		makePositionItem(kBaseLat, kBaseLon, kAlt),
	};
	TestProjection projection(mission);
	auto batch = singleReferenceBatch({});
	const mission_route::Position vehicle = makePositionAbsolute(kBaseLat, kBaseLon, kAlt);

	mission_route::ProjectionContext projection_context{};
	const mission_route::FailureReason status =
		projection.collectVehicleProjection(vehicle, 0, config, batch, projection_context);

	EXPECT_EQ(status, mission_route::FailureReason::kNoValidWaypoints);
}

// A mission read failure is fatal to the scan and remains distinguishable from missing geometry.
TEST_F(MissionRouteProjectionEdgeCaseTest, MissionLoadFailureIsFatal)
{
	const std::vector<mission_item_s> mission = {
		makePositionItemFromOffset(kBaseLat, kBaseLon,   0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
	};
	TestProjection projection(mission);
	projection.provider().setMissionLoadFailures({2});
	auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 10.f, kAlt));

	mission_route::RouteDistanceSummary distance_summary{};
	distance_summary.route_length = 42.f;  // preset garbage: the failure path must clear it
	distance_summary.route_end_index = 42;
	const mission_route::FailureReason status =
		projection.findProjectionCandidates(scanRequest(60.f), batch, distance_summary);

	EXPECT_EQ(status, mission_route::FailureReason::kLoadFailed);
	EXPECT_FLOAT_EQ(distance_summary.route_length, 0.f);
	EXPECT_EQ(distance_summary.route_end_index, -1);
}

// ---- VTOL segment state ----

static mission_route::Segment makeRouteSegment(int32_t start_idx, int32_t end_idx, int32_t jump_item_index = -1)
{
	mission_route::Segment segment{};
	segment.start.idx = start_idx;
	segment.start.nav_cmd = NAV_CMD_WAYPOINT;
	segment.end.idx = end_idx;
	segment.end.nav_cmd = NAV_CMD_WAYPOINT;
	segment.jump_item_index = jump_item_index;
	return segment;
}

// Mission with a front transition before wp 3 and a back transition before wp 5.
static std::vector<mission_item_s> missionWithTransitions()
{
	return {
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makeVtolTransitionItem(kVtolFw),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		makeVtolTransitionItem(kVtolMc),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt),
	};
}

// A preceding transition defines the mode; an undefined prefix uses the next transition.
TEST_F(MissionRouteProjectionTestBase, VtolStateForSegmentUsesLastTransitionBeforeSegment)
{
	VectorProvider provider = makeRouteProvider(missionWithTransitions(), {});

	EXPECT_EQ(mission_route::vtolStateForSegment(provider, makeRouteSegment(0, 1)), kVtolMc);
	EXPECT_EQ(mission_route::vtolStateForSegment(provider, makeRouteSegment(1, 3)), kVtolFw);
	EXPECT_EQ(mission_route::vtolStateForSegment(provider, makeRouteSegment(3, 5)), kVtolMc);
}

// A waypoint changes the mode only with a transition before the next one, also if other commands or a DO_JUMP are in between,
// or as VTOL_TAKEOFF. Backward, the mode of the leg before it in the mission is needed, if it is known.
TEST_F(MissionRouteProjectionTestBase, VtolStateAfterWaypointIsTheModeOfTheNextLeg)
{
	const auto item = [](float north_m, uint16_t nav_cmd = NAV_CMD_WAYPOINT) {
		return makePositionItemFromOffset(kBaseLat, kBaseLon, north_m, 0.f, kAlt, nav_cmd);
	};
	mission_item_s speed_change{};
	speed_change.nav_cmd = NAV_CMD_DO_CHANGE_SPEED;
	const mission_item_s to_fw = makeVtolTransitionItem(kVtolFw);
	const mission_item_s to_mc = makeVtolTransitionItem(kVtolMc);

	const VectorProvider hover_takeoff = makeRouteProvider({
		item(0.f, NAV_CMD_TAKEOFF), item(100.f), speed_change, to_fw, item(200.f), item(300.f), makeDoJump(4, 2), to_mc,
		speed_change, item(400.f), item(500.f, NAV_CMD_VTOL_LAND),
	}, {});
	const VectorProvider vtol_takeoff = makeRouteProvider({
		item(0.f, NAV_CMD_VTOL_TAKEOFF), item(100.f), to_mc, item(200.f), to_mc, item(300.f), to_mc, to_fw, item(400.f),
	}, {});
	// The first leg has no known mode: the next transition does not say how the vehicle flies before it.
	const VectorProvider unknown_start = makeRouteProvider({item(0.f), makeVtolTransitionItem(7), item(100.f), item(200.f)}, {});

	struct Row {
		const char *name;
		const VectorProvider &provider;
		int32_t waypoint_index;
		uint8_t state_forward;
		uint8_t state_backward;
	};

	const Row rows[] {
		{"hover takeoff", hover_takeoff, 0, kVtolUndefined, kVtolUndefined},
		{"start of the forward flight", hover_takeoff, 1, kVtolFw, kVtolMc},
		{"in the forward flight", hover_takeoff, 4, kVtolUndefined, kVtolUndefined},
		{"end of the forward flight, after a loop", hover_takeoff, 5, kVtolMc, kVtolFw},
		{"before the landing", hover_takeoff, 9, kVtolUndefined, kVtolUndefined},
		{"landing", hover_takeoff, 10, kVtolUndefined, kVtolUndefined},
		{"VTOL takeoff, no leg before it", vtol_takeoff, 0, kVtolFw, kVtolUndefined},
		{"after the VTOL takeoff", vtol_takeoff, 1, kVtolMc, kVtolFw},
		{"transition to the mode it flies already", vtol_takeoff, 3, kVtolMc, kVtolMc},
		{"the last of two transitions counts", vtol_takeoff, 5, kVtolFw, kVtolMc},
		{"invalid transition", unknown_start, 0, kVtolUndefined, kVtolUndefined},
		{"no item", vtol_takeoff, 9, kVtolUndefined, kVtolUndefined},
	};

	for (const Row &row : rows) {
		SCOPED_TRACE(row.name);
		EXPECT_EQ(mission_route::vtolStateAfterWaypoint(row.provider, row.waypoint_index, false), row.state_forward);
		EXPECT_EQ(mission_route::vtolStateAfterWaypoint(row.provider, row.waypoint_index, true), row.state_backward);
	}
}

// Invalid or out-of-range segments have no defined mode.
TEST_F(MissionRouteProjectionTestBase, VtolStateForSegmentIsUndefinedForInvalidSegments)
{
	VectorProvider provider = makeRouteProvider(missionWithTransitions(), {});

	EXPECT_EQ(mission_route::vtolStateForSegment(provider, mission_route::Segment{}), kVtolUndefined);
	EXPECT_EQ(mission_route::vtolStateForSegment(provider, makeRouteSegment(3, 99)), kVtolUndefined);
	EXPECT_EQ(mission_route::vtolStateForSegment(provider, makeRouteSegment(3, 1, 99)), kVtolUndefined);
}

// An unreadable item is skipped and the scan continues toward the route start.
TEST_F(MissionRouteProjectionTestBase, VtolStateForSegmentSkipsUnreadableItems)
{
	VectorProvider provider = makeRouteProvider(missionWithTransitions(), {});
	provider.setMissionLoadFailures({4});

	// The back transition at 4 is unreadable, so the front transition at 2 wins.
	EXPECT_EQ(mission_route::vtolStateForSegment(provider, makeRouteSegment(3, 5)), kVtolFw);
}

TEST_F(MissionRouteProjectionTestBase, InvalidTransitionTargetLeavesModeUndefined)
{
	for (const float target : {NAN, INFINITY, -INFINITY, -1.f, 0.f, 1.f, 2.f, 5.f, 255.f, 256.f, 1e30f}) {
		SCOPED_TRACE(target);
		mission_item_s invalid_transition = makeVtolTransitionItem(kVtolMc);
		invalid_transition.params[0] = target;
		const VectorProvider provider = makeRouteProvider({
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
			makeVtolTransitionItem(kVtolFw),
			invalid_transition,
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
			makeVtolTransitionItem(kVtolFw),
		});
		mission_route::Segment segment{};
		segment.start = {0, NAV_CMD_WAYPOINT};
		segment.end = {3, NAV_CMD_WAYPOINT};

		// A malformed last transition blocks both an older mode and inference from a later transition.
		EXPECT_EQ(mission_route::vtolStateForSegment(provider, segment), kVtolUndefined);
	}
}

TEST_F(MissionRouteProjectionTestBase, InvalidNextTransitionLeavesPrefixUndefined)
{
	for (const float target : {NAN, INFINITY, -INFINITY, -1.f, 0.f, 1.f, 2.f, 5.f, 255.f, 256.f, 1e30f}) {
		SCOPED_TRACE(target);
		mission_item_s invalid_transition = makeVtolTransitionItem(kVtolFw);
		invalid_transition.params[0] = target;
		const VectorProvider provider = makeRouteProvider({
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
			invalid_transition,
			makeVtolTransitionItem(kVtolFw),
		});
		mission_route::Segment segment{};
		segment.start = {0, NAV_CMD_WAYPOINT};
		segment.end = {1, NAV_CMD_WAYPOINT};

		EXPECT_EQ(mission_route::vtolStateForSegment(provider, segment), kVtolUndefined);
	}
}

TEST_F(MissionRouteProjectionTestBase, RepeatedTransitionsPreserveEstablishedMode)
{
	for (const uint8_t target_state : {kVtolMc, kVtolFw}) {
		SCOPED_TRACE(static_cast<int>(target_state));
		const VectorProvider provider = makeRouteProvider({
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
			makeVtolTransitionItem(target_state),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
			makeVtolTransitionItem(target_state),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		});
		mission_route::Segment segment{};
		segment.start = {0, NAV_CMD_WAYPOINT};
		segment.end = {2, NAV_CMD_WAYPOINT};

		EXPECT_EQ(mission_route::vtolStateForSegment(provider, segment), target_state);
	}
}

TEST_F(MissionRouteProjectionTestBase, LookaheadStopsAtExecutionBoundary)
{
	for (const uint16_t command : {NAV_CMD_TAKEOFF, NAV_CMD_VTOL_TAKEOFF, NAV_CMD_LAND, NAV_CMD_VTOL_LAND}) {
		SCOPED_TRACE(command);
		const mission_item_s boundary = makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt, command);

		const VectorProvider provider = makeRouteProvider({
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
			boundary,
			makeVtolTransitionItem(kVtolFw),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 300.f, 0.f, kAlt),
		});
		mission_route::Segment segment{};
		segment.start = {0, NAV_CMD_WAYPOINT};
		segment.end = {1, NAV_CMD_WAYPOINT};

		EXPECT_EQ(mission_route::vtolStateForSegment(provider, segment), kVtolUndefined);
	}
}

TEST_F(MissionRouteProjectionTestBase, LookaheadContinuesPastActiveAndExhaustedJumps)
{
	constexpr uint16_t kRepeatCount = 3;

	for (const uint16_t current_count : {uint16_t{0}, kRepeatCount}) {
		SCOPED_TRACE(current_count);

		for (const uint8_t target_state : {kVtolUndefined, kVtolMc, kVtolFw}) {
			SCOPED_TRACE(static_cast<int>(target_state));
			std::vector<mission_item_s> mission{
				makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
				makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
				makeDoJump(0, kRepeatCount, current_count),
			};

			if (target_state != kVtolUndefined) {
				mission.push_back(makeVtolTransitionItem(target_state));
			}

			mission.push_back(makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt));
			const VectorProvider provider = makeRouteProvider(mission);
			mission_route::Segment segment{};
			segment.start = {0, NAV_CMD_WAYPOINT};
			segment.end = {1, NAV_CMD_WAYPOINT};
			const uint8_t expected_state = target_state == kVtolUndefined ? kVtolUndefined
						       : (target_state == kVtolFw ? kVtolMc : kVtolFw);

			EXPECT_EQ(mission_route::vtolStateForSegment(provider, segment), expected_state);
		}
	}
}

TEST_F(MissionRouteProjectionTestBase, LookaheadStopsAtUnreadableItem)
{
	mission_item_s speed_change{};
	speed_change.nav_cmd = NAV_CMD_DO_CHANGE_SPEED;
	VectorProvider provider = makeRouteProvider({
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		speed_change,
		makeVtolTransitionItem(kVtolFw),
	});
	mission_route::Segment segment{};
	segment.start = {0, NAV_CMD_WAYPOINT};
	segment.end = {1, NAV_CMD_WAYPOINT};

	// Non-mode commands are transparent when their contents are available.
	EXPECT_EQ(mission_route::vtolStateForSegment(provider, segment), kVtolMc);

	// Index 0 sits before the segment end: an unreadable lookback also blocks lookahead.
	for (const int index : {0, 1, 2}) {
		SCOPED_TRACE(index);
		provider.setMissionLoadFailures({index});
		EXPECT_EQ(mission_route::vtolStateForSegment(provider, segment), kVtolUndefined);
	}
}

// VTOL_TAKEOFF implicitly enters FW; a later explicit transition still takes precedence.
TEST_F(MissionRouteProjectionTestBase, VtolTakeoffSetsFwUntilNextExplicitTransition)
{
	const VectorProvider provider = makeRouteProvider({
		makeVtolTransitionItem(kVtolMc),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt, NAV_CMD_VTOL_TAKEOFF),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makeVtolTransitionItem(kVtolMc),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
	});
	mission_route::Segment segment{};
	segment.start = {1, NAV_CMD_VTOL_TAKEOFF};
	segment.end = {2, NAV_CMD_WAYPOINT};

	EXPECT_EQ(mission_route::vtolStateForSegment(provider, segment), kVtolFw);

	segment.start = segment.end;
	segment.end = {4, NAV_CMD_WAYPOINT};
	EXPECT_EQ(mission_route::vtolStateForSegment(provider, segment), kVtolMc);
}

// Include transitions after the jump source, but exclude commands that follow DO_JUMP itself.
TEST_F(MissionRouteProjectionTestBase, JumpStateIncludesTransitionsAfterSourceWaypoint)
{
	for (const uint8_t target_state : {kVtolMc, kVtolFw}) {
		SCOPED_TRACE(static_cast<int>(target_state));
		const uint8_t previous_state = target_state == kVtolMc ? kVtolFw : kVtolMc;
		const VectorProvider provider = makeRouteProvider({
			makeVtolTransitionItem(previous_state),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
			makeVtolTransitionItem(previous_state),
			makeVtolTransitionItem(target_state),
			makeDoJump(1, 2),
			makeVtolTransitionItem(previous_state), // Runs only after the jump has finished.
			makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt),
		});
		mission_route::Segment segment{};
		segment.start = {2, NAV_CMD_WAYPOINT};
		segment.end = {1, NAV_CMD_WAYPOINT};
		segment.jump_item_index = 5;

		EXPECT_EQ(mission_route::vtolStateForSegment(provider, segment), target_state);
	}
}

// Commands at the jump target run after DO_JUMP and override the state at its source.
TEST_F(MissionRouteProjectionTestBase, JumpTargetTransitionOverridesSourceState)
{
	for (const uint8_t target_state : {kVtolMc, kVtolFw}) {
		SCOPED_TRACE(static_cast<int>(target_state));
		const uint8_t source_state = target_state == kVtolMc ? kVtolFw : kVtolMc;
		const VectorProvider provider = makeRouteProvider({
			makeVtolTransitionItem(target_state), // The jump returns to this command.
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
			makeVtolTransitionItem(source_state),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
			makeDoJump(0, 2),
		});
		mission_route::Segment segment{};
		segment.start = {3, NAV_CMD_WAYPOINT};
		segment.end = {1, NAV_CMD_WAYPOINT};
		segment.jump_item_index = 4;

		EXPECT_EQ(mission_route::vtolStateForSegment(provider, segment), target_state);
	}
}

// A transition before the jump's target is not replayed; unrelated target commands retain the source state.
TEST_F(MissionRouteProjectionTestBase, JumpTargetWithoutTransitionKeepsSourceState)
{
	mission_item_s speed_change{};
	speed_change.nav_cmd = NAV_CMD_DO_CHANGE_SPEED;
	const VectorProvider provider = makeRouteProvider({
		makeVtolTransitionItem(kVtolMc), // Not replayed when jumping to index 1.
		speed_change,
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makeVtolTransitionItem(kVtolFw),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makeDoJump(1, 2),
	});
	mission_route::Segment segment{};
	segment.start = {4, NAV_CMD_WAYPOINT};
	segment.end = {2, NAV_CMD_WAYPOINT};
	segment.jump_item_index = 5;

	EXPECT_EQ(mission_route::vtolStateForSegment(provider, segment), kVtolFw);
}

// Takeoff and items 1/2 share latitude/longitude. Item 2 starts the first horizontal leg,
// so that leg supplies both the start-corner projection and its altitude.
TEST_F(MissionRouteProjectionCandidateSelectionTest, LeadingStacksUseFirstHorizontalLeg)
{
	TestProjection projection({
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 75.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 100.f),
	});

	// References are before takeoff, abreast of it, and halfway along the leg, all 10 m off track.
	for (const float north_m : {-50.f, 0.f, 50.f}) {
		SCOPED_TRACE(north_m);
		auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, north_m, 10.f, kAlt));
		mission_route::RouteDistanceSummary summary{};
		ASSERT_EQ(projection.findProjectionCandidates(scanRequest(100.f), batch, summary), mission_route::FailureReason::kNone);
		ASSERT_EQ(batch.items[0].candidate_buffer.count, 1);
		const auto &candidate = batch.items[0].candidate_buffer.candidates[0];
		EXPECT_EQ(candidate.segment.start.idx, 2);
		EXPECT_EQ(candidate.segment.end.idx, 3);
		// The start uses +75 m; the midpoint interpolates between +75 m and +100 m.
		EXPECT_NEAR(candidate.projection.alt, north_m <= 0.f ? kAlt + 75.f : kAlt + 87.5f, 0.01f);
	}
}

// B, B' and LAND share latitude/longitude. Keep B' -> LAND only for references whose
// closest point on the incoming A -> B leg is B itself.
TEST_F(MissionRouteProjectionCandidateSelectionTest, TerminalStackRequiresIncomingEndpointMinimum)
{
	TestProjection projection({
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 75.f),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt - 100.f),
	});
	// All are 10 m off track: beside the leg's interior, abreast of LAND, and beyond LAND.
	// Scan together to verify that the endpoint decision stays independent for each reference.
	const std::array<float, 3> north_offsets{50.f, 100.f, 150.f};
	mission_route::ProjectionReferenceBatch batch{};
	batch.count = north_offsets.size();
	static_assert(mission_route::kMaxSafePointBatch >= north_offsets.size(), "test needs three references");

	for (uint8_t i = 0; i < batch.count; ++i) {
		batch.items[i].position = makePositionFromOffset(kBaseLat, kBaseLon, north_offsets[i], 10.f, kAlt);
	}

	mission_route::RouteDistanceSummary summary{};
	ASSERT_EQ(projection.findProjectionCandidates(scanRequest(100.f), batch, summary), mission_route::FailureReason::kNone);

	for (uint8_t i = 0; i < batch.count; ++i) {
		SCOPED_TRACE(north_offsets[i]);
		ASSERT_EQ(batch.items[i].candidate_buffer.count, 1);
		const auto &candidate = batch.items[i].candidate_buffer.candidates[0];
		// The first reference uses A -> B; the other two use B' -> LAND at B' altitude (+75 m).
		EXPECT_EQ(candidate.segment.start.idx, i == 0 ? 0 : 2);
		EXPECT_EQ(candidate.segment.end.idx, i == 0 ? 1 : 3);
		EXPECT_NEAR(candidate.projection.alt, i == 0 ? kAlt + 25.f : kAlt + 75.f, 0.01f);
	}
}

// Every waypoint has the same latitude/longitude. There is no incoming horizontal leg,
// but the initial corner state must still allow one projection on the final segment.
TEST_F(MissionRouteProjectionCandidateSelectionTest, AllZeroRouteKeepsFinalPointAndBounds)
{
	// Two items exercise one vertical segment; four also exercise skipping earlier vertical segments.
	for (const int waypoint_count : {2, 4}) {
		for (const bool ends_in_land : {false, true}) {
			SCOPED_TRACE(::testing::Message() << waypoint_count << " waypoints, LAND=" << ends_in_land);
			std::vector<mission_item_s> mission;

			for (int i = 0; i < waypoint_count; ++i) {
				mission.push_back(makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 25.f * i));
			}

			if (ends_in_land) {
				mission.back() = makeLandItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt - 100.f);
			}

			TestProjection projection(mission);
			auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, 50.f, 10.f, kAlt));
			auto request = scanRequest(100.f);
			request.mission_index = 0; // Pre-route index; with four items the bounds come from a skipped vertical segment.
			mission_route::RouteDistanceSummary summary{};
			ASSERT_EQ(projection.findProjectionCandidates(request, batch, summary), mission_route::FailureReason::kNone);
			ASSERT_EQ(batch.items[0].candidate_buffer.count, 1);
			const auto &candidate = batch.items[0].candidate_buffer.candidates[0];
			EXPECT_EQ(candidate.segment.start.idx, waypoint_count - 2);
			EXPECT_EQ(candidate.segment.end.idx, waypoint_count - 1);
			// An ordinary final waypoint uses its own altitude; LAND uses the preceding waypoint's altitude.
			EXPECT_FLOAT_EQ(candidate.projection.alt, mission[waypoint_count - (ends_in_land ? 2 : 1)].altitude);
			EXPECT_FLOAT_EQ(summary.route_length, 0.f);
			ASSERT_TRUE(summary.current_segment_bounds.valid());
			EXPECT_FLOAT_EQ(summary.current_segment_bounds.start_dist_along_route_m, 0.f);
			EXPECT_FLOAT_EQ(summary.current_segment_bounds.end_dist_along_route_m, 0.f);
		}
	}
}

struct FlyingVerticalSegmentCase {
	const char *name;
	std::vector<mission_item_s> mission;
	int32_t mission_index;
	int32_t vertical_start;
	int32_t vertical_end;
	float vehicle_north_m;
	float expected_alt;
};

class MissionRouteProjectionFlyingVerticalSegmentTest : public MissionRouteProjectionTestBase,
	public ::testing::WithParamInterface<FlyingVerticalSegmentCase> {};

// The active vertical segment or initial TAKEOFF stays a vehicle candidate after a small drift
// toward the adjacent horizontal leg.
// Safe point scans carry no mission index and keep the geometric rules.
TEST_P(MissionRouteProjectionFlyingVerticalSegmentTest, RemainsVehicleCandidate)
{
	const FlyingVerticalSegmentCase &scenario = GetParam();
	TestProjection projection(scenario.mission);
	const auto vehicle = makePositionFromOffset(kBaseLat, kBaseLon, scenario.vehicle_north_m, 0.5f, kAlt);
	mission_route::RouteDistanceSummary summary{};

	// Without a mission index the drifted position only projects onto the horizontal leg.
	auto batch = singleReferenceBatch(vehicle);
	ASSERT_EQ(projection.findProjectionCandidates(scanRequest(60.f), batch, summary), mission_route::FailureReason::kNone);
	EXPECT_EQ(findCandidate(batch.items[0].candidate_buffer, scenario.vertical_start, scenario.vertical_end), nullptr);

	// With the index, the vertical segment is a candidate and mission continuity selects it.
	batch = singleReferenceBatch(vehicle);
	auto request = scanRequest(60.f);
	request.mission_index = scenario.mission_index;
	ASSERT_EQ(projection.findProjectionCandidates(request, batch, summary), mission_route::FailureReason::kNone);
	const auto *candidate = findCandidate(batch.items[0].candidate_buffer, scenario.vertical_start,
					      scenario.vertical_end);
	ASSERT_NE(candidate, nullptr);
	EXPECT_NEAR(candidate->projection.alt, scenario.expected_alt, 0.01f);

	mission_route::ProjectionContext context{};
	ASSERT_EQ(projection.collectVehicleProjection(vehicle, scenario.mission_index, config, batch, context),
		  mission_route::FailureReason::kNone);
	EXPECT_EQ(context.route_projection.segment.start.idx, scenario.vertical_start);
	EXPECT_EQ(context.route_projection.segment.end.idx, scenario.vertical_end);
}

INSTANTIATE_TEST_SUITE_P(
	FlyingVerticalSegments,
	MissionRouteProjectionFlyingVerticalSegmentTest,
	::testing::Values(
FlyingVerticalSegmentCase{
	"LandingDescentDriftedTowardApproachLeg",
	{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 75.f),
		makeLandItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt - 100.f),
	},
	3, 2, 3, 98.f, kAlt + 75.f
},
FlyingVerticalSegmentCase{
	"InitialTakeoffDriftedTowardDepartureLeg",
	{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 75.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 75.f),
	},
	0, 0, 1, 2.f, kAlt + 50.f
},
FlyingVerticalSegmentCase{
	"TakeoffClimbDriftedTowardDepartureLeg",
	{
		makeTakeoffItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 75.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 75.f),
	},
	1, 0, 1, 2.f, kAlt + 50.f
},
FlyingVerticalSegmentCase{
	"MidRouteClimbOnStraightLine",
	{
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt + 50.f),
	},
	2, 1, 2, 98.f, kAlt + 50.f
}
	),
[](const ::testing::TestParamInfo<FlyingVerticalSegmentCase> &param_info)
{
	return param_info.param.name;
}
);

// An active jump identifies the flown edge even when its target index also belongs to a nominal stack.
TEST_F(MissionRouteProjectionLocalSegmentTest, ActiveJumpDoesNotForceNominalVerticalTarget)
{
	TestProjection projection({
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 50.f),
		makePositionItemFromOffset(kBaseLat, kBaseLon, -100.f, 0.f, kAlt + 50.f),
		makeDoJump(1, 2),
	});
	const auto vehicle = makePositionFromOffset(kBaseLat, kBaseLon, 20.f, 20.f, kAlt + 50.f);
	config.active_jump_anchor = {4};
	auto request = scanRequest(60.f);
	request.mission_index = 1;
	request.active_jump_anchor = config.active_jump_anchor;
	auto batch = singleReferenceBatch(vehicle);
	mission_route::RouteDistanceSummary summary{};

	ASSERT_EQ(projection.findProjectionCandidates(request, batch, summary), mission_route::FailureReason::kNone);
	EXPECT_EQ(findCandidate(batch.items[0].candidate_buffer, 0, 1), nullptr);
	EXPECT_NE(findCandidate(batch.items[0].candidate_buffer, 1, 2), nullptr);

	mission_route::ProjectionContext context{};
	ASSERT_EQ(projection.collectVehicleProjection(vehicle, request.mission_index, config, batch, context),
		  mission_route::FailureReason::kNone);
	EXPECT_EQ(context.route_projection.segment.start.idx, 1);
	EXPECT_EQ(context.route_projection.segment.end.idx, 2);

	// Negative control: without the jump, index 1 means the vehicle is flying the vertical segment 0 -> 1.
	request.active_jump_anchor = {};
	batch = singleReferenceBatch(vehicle);
	ASSERT_EQ(projection.findProjectionCandidates(request, batch, summary), mission_route::FailureReason::kNone);
	EXPECT_NE(findCandidate(batch.items[0].candidate_buffer, 0, 1), nullptr);
}

// Neither duplicate corner waypoints nor a backward jump may erase the incoming leg's corner state.
TEST_F(MissionRouteProjectionCandidateSelectionTest, StackedVCornerSurvivesInterveningJump)
{
	for (const bool include_jump : {false, true}) {
		SCOPED_TRACE(include_jump);
		std::vector<mission_item_s> mission{
			makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, -100.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 25.f),
			makePositionItemFromOffset(kBaseLat, kBaseLon, 100.f, 0.f, kAlt + 50.f),
		};

		if (include_jump) {
			mission.push_back(makeDoJump(0, 2));
		}

		mission.push_back(makePositionItemFromOffset(kBaseLat, kBaseLon, 0.f, 100.f, kAlt));
		TestProjection projection(mission);
		auto batch = singleReferenceBatch(makePositionFromOffset(kBaseLat, kBaseLon, 200.f, 0.f, kAlt));
		mission_route::RouteDistanceSummary summary{};
		ASSERT_EQ(projection.findProjectionCandidates(scanRequest(100.f), batch, summary), mission_route::FailureReason::kNone);
		ASSERT_EQ(batch.items[0].candidate_buffer.count, 1);
		const auto &candidate = batch.items[0].candidate_buffer.candidates[0];
		EXPECT_EQ(candidate.segment.start.idx, 3);
		EXPECT_EQ(candidate.segment.end.idx, include_jump ? 5 : 4);
		EXPECT_NEAR(candidate.dist.xtrack_m, 100.f, kDistanceTolerance);
		EXPECT_NEAR(candidate.projection.alt, kAlt + 50.f, 0.01f);
	}
}
