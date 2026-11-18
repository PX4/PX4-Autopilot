/****************************************************************************
 *
 *   Copyright (C) 2026 PX4 Development Team. All rights reserved.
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

#include <gtest/gtest.h>
#include "geofence_avoidance_planner.h"
#include <navigator/navigation.h>

class FakeGeofence : public GeofenceInterface
{
public:
	FakeGeofence(const matrix::Vector2<double> *vertices, int num_vertices, uint16_t fence_type, int num_polygons = 1)
		: _vertices(vertices), _num_vertices(num_vertices), _fence_type(fence_type), _num_polygons(num_polygons) {}

	PolygonInfo getPolygonInfoByIndex(int index) override
	{
		PolygonInfo info{};
		info.fence_type = _fence_type;
		info.vertex_count = _num_vertices;
		info.fence_level = index == 0 ? FenceLevel::Emergency : FenceLevel::Contingency;
		return info;
	}

	matrix::Vector2<double> getPolygonVertexByIndex(int poly_idx, int vertex_idx) override
	{
		return _vertices[poly_idx * _num_vertices + vertex_idx];
	}

	int getNumPolygons() const override { return _num_polygons; }

private:
	const matrix::Vector2<double> *_vertices;
	int _num_vertices;
	uint16_t _fence_type;
	int _num_polygons;
};

class GeofenceAvoidancePlannerTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		ASSERT_TRUE(_planner.init(geofence_utils::PlannerPolygons::kMaxNodesForAnyStorableFence));
	}

	GeofenceAvoidancePlanner _planner;
};

TEST_F(GeofenceAvoidancePlannerTest, StartEqualsDestination)
{
	using namespace matrix;
	Vector2<double> point(47.3977, 8.5456);

	FakeGeofence fake(nullptr, 0, NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION);
	_planner.updateGraphFromGeofence(fake, 0.f);
	_planner.updateDestination(point);

	const int num_waypoints = _planner.updateStartAndFillPath(point);

	ASSERT_EQ(num_waypoints, 0);
}

TEST_F(GeofenceAvoidancePlannerTest, DirectPathNoFence)
{
	using namespace matrix;
	Vector2<double> start(47.3977, 8.5456);
	Vector2<double> destination(47.3984, 8.5470);

	FakeGeofence fake(nullptr, 0, NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION);
	_planner.updateGraphFromGeofence(fake, 0.f);
	_planner.updateDestination(destination);

	const int num_waypoints = _planner.updateStartAndFillPath(start);

	ASSERT_EQ(num_waypoints, 0);
	EXPECT_FALSE(_planner.needsStraightLineFallback());
}

namespace
{
// Exclusion zone between start and destination, see PathAroundExclusionZone.
const matrix::Vector2<double> kExclusionStart(47.3559582, 8.5192064);
const matrix::Vector2<double> kExclusionDestination(47.3546153, 8.5193195);
const matrix::Vector2<double> kExclusionVertices[] = {
	{47.3552420, 8.5192293},
	{47.3555843, 8.5201174},
	{47.3551382, 8.5209143},
	{47.3550828, 8.5171901},
};

void fillMaximumVertexPolygons(matrix::Vector2d *vertices, const matrix::Vector2d &center)
{
	for (int polygon = 0; polygon < 2; ++polygon) {
		const double radius_degrees = polygon == 0 ? 0.0005 : 0.001;

		for (int i = 0; i < kMaxFencePointsPerLevel; ++i) {
			const double angle = 2.0 * M_PI * i / kMaxFencePointsPerLevel;
			vertices[polygon * kMaxFencePointsPerLevel + i] = center
					+ matrix::Vector2d{radius_degrees * cos(angle), radius_degrees * sin(angle)};
		}
	}
}
} // namespace

TEST(GeofenceAvoidancePlannerInitTest, ZeroNodesDisablesPlanner)
{
	GeofenceAvoidancePlanner planner;
	EXPECT_TRUE(planner.init(0));
	EXPECT_FALSE(planner.enabled());

	FakeGeofence fake(kExclusionVertices, 4, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION);
	planner.updateGraphFromGeofence(fake, 0.f);
	planner.updateDestination(kExclusionDestination);

	EXPECT_EQ(planner.updateStartAndFillPath(kExclusionStart), 0);
	EXPECT_EQ(planner.status(), GeofenceAvoidancePlanner::Status::Disabled);
	EXPECT_FALSE(planner.hasMore());
	// Disabled on purpose, flying directly is not a fallback
	EXPECT_FALSE(planner.needsStraightLineFallback());
}

TEST(GeofenceAvoidancePlannerInitTest, NodeBudgetTooSmallForFence)
{
	GeofenceAvoidancePlanner planner;
	ASSERT_TRUE(planner.init(4)); // 4 fence vertices + destination slot needed
	EXPECT_TRUE(planner.enabled());

	FakeGeofence fake(kExclusionVertices, 4, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION);
	planner.updateGraphFromGeofence(fake, 0.f);
	EXPECT_EQ(planner.status(), GeofenceAvoidancePlanner::Status::BudgetExceeded);
	EXPECT_EQ(planner.maxNodes(), 4);
	EXPECT_GT(planner.requiredNodes(), planner.maxNodes());

	planner.updateDestination(kExclusionDestination);
	EXPECT_EQ(planner.updateStartAndFillPath(kExclusionStart), 0);
	EXPECT_TRUE(planner.needsStraightLineFallback());
}

TEST(GeofenceAvoidancePlannerInitTest, NodeBudgetClampedAndReinit)
{
	GeofenceAvoidancePlanner planner;
	// Budgets above the node bound are clamped; the separate area limit still applies.
	EXPECT_TRUE(planner.init(geofence_utils::PlannerPolygons::kMaxNodesForAnyStorableFence + 1));
	EXPECT_TRUE(planner.enabled());

	// Re-init with a working budget plans around the zone
	ASSERT_TRUE(planner.init(16));

	FakeGeofence fake(kExclusionVertices, 4, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION);
	planner.updateGraphFromGeofence(fake, 0.f);
	planner.updateDestination(kExclusionDestination);
	EXPECT_EQ(planner.updateStartAndFillPath(kExclusionStart), 2);
}

TEST_F(GeofenceAvoidancePlannerTest, PathAroundExclusionZone)
{
	// in this test there is an exclusion zone between start and destination. The shortest path
	// is chosen to be via vertex nr 1 and vertex nr 2, so the path should have two waypoints
	using namespace matrix;
	Vector2<double> start(47.3559582, 8.5192064);
	Vector2<double> destination(47.3546153, 8.5193195);

	static const Vector2<double> vertices[] = {
		{47.3552420, 8.5192293},
		{47.3555843, 8.5201174},
		{47.3551382, 8.5209143},
		{47.3550828, 8.5171901},
	};

	FakeGeofence fake(vertices, 4, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION);
	_planner.updateGraphFromGeofence(fake, 0.f);
	_planner.updateDestination(destination);

	const int num_waypoints = _planner.updateStartAndFillPath(start);

	// start is the current vehicle position, so it is not part of the returned path.
	// path = vertex 1 + vertex 2 (2 points)
	ASSERT_EQ(num_waypoints, 2);

	// index 0 is the first waypoint after start
	const Vector2d first_wp = _planner.waypointAtIndex(0);
	EXPECT_NEAR(first_wp(0), vertices[1](0), 1e-3);
	EXPECT_NEAR(first_wp(1), vertices[1](1), 1e-3);

	// index num_waypoints - 1 is the last waypoint before destination
	const Vector2d last_wp = _planner.waypointAtIndex(num_waypoints - 1);
	EXPECT_NEAR(last_wp(0), vertices[2](0), 1e-3);
	EXPECT_NEAR(last_wp(1), vertices[2](1), 1e-3);
}

TEST_F(GeofenceAvoidancePlannerTest, PathAroundNotchWithItsSideOnOneLine)
{
	// Inclusion zone of about 330 m with a notch cut into its west side. The west side runs along the meridian
	// of the first vertex, the projection reference, so its two parts stay exactly on one line.
	// Top view, north up: the path from S to D (dots) goes around the notch.
	//
	// 3 --------------------- 2
	// |       S . . . . .     |
	// 4 ------------- 5 .     |
	//     notch       | .     |
	// 7 ------------- 6 .     |
	// |       D . . . . .     |
	// 0 --------------------- 1
	using namespace matrix;
	const double lat = 47.3977;
	const double lon = 8.5456;
	const double dlat = 0.001;  // about 111 m
	const double dlon = 0.0015; // about 113 m

	static const Vector2<double> vertices[] = {
		{lat, lon},
		{lat, lon + 3 * dlon},
		{lat + 3 * dlat, lon + 3 * dlon},
		{lat + 3 * dlat, lon},
		{lat + 2 * dlat, lon},
		{lat + 2 * dlat, lon + 2 * dlon},
		{lat + dlat, lon + 2 * dlon},
		{lat + dlat, lon},
	};

	FakeGeofence fake(vertices, 8, NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION);
	_planner.updateGraphFromGeofence(fake, 10.f);
	ASSERT_EQ(_planner.status(), GeofenceAvoidancePlanner::Status::Success);

	// North of the notch to south of it: around the notch, not straight through it.
	_planner.updateDestination(Vector2<double>(lat + 0.5 * dlat, lon + dlon));
	const int num_waypoints = _planner.updateStartAndFillPath(Vector2<double>(lat + 2.5 * dlat, lon + dlon));
	EXPECT_FALSE(_planner.needsStraightLineFallback());
	ASSERT_EQ(num_waypoints, 2);

	for (int i = 0; i < num_waypoints; ++i) {
		EXPECT_GT(_planner.waypointAtIndex(i)(1), lon + 2 * dlon);
	}
}

TEST_F(GeofenceAvoidancePlannerTest, RebuildingDifferentFenceRestoresOriginalPath)
{
	FakeGeofence original(kExclusionVertices, 4, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION);
	_planner.updateGraphFromGeofence(original, 0.f);
	_planner.updateDestination(kExclusionDestination);
	ASSERT_EQ(_planner.updateStartAndFillPath(kExclusionStart), 2);
	const matrix::Vector2d expected[] = {_planner.waypointAtIndex(0), _planner.waypointAtIndex(1)};

	// Rebuild with a different graph and projection reference, away from the flight path.
	matrix::Vector2d shifted[4];

	for (int i = 0; i < 4; ++i) {
		shifted[i] = kExclusionVertices[i] + matrix::Vector2d{0.01, 0.01};
	}

	FakeGeofence different(shifted, 4, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION);
	_planner.updateGraphFromGeofence(different, 0.f);
	_planner.updateDestination(kExclusionDestination);
	ASSERT_EQ(_planner.status(), GeofenceAvoidancePlanner::Status::Success);
	ASSERT_EQ(_planner.updateStartAndFillPath(kExclusionStart), 0);
	EXPECT_FALSE(_planner.needsStraightLineFallback());

	_planner.updateGraphFromGeofence(original, 0.f);
	_planner.updateDestination(kExclusionDestination);
	ASSERT_EQ(_planner.status(), GeofenceAvoidancePlanner::Status::Success);
	ASSERT_EQ(_planner.updateStartAndFillPath(kExclusionStart), 2);
	EXPECT_FALSE(_planner.needsStraightLineFallback());

	for (int i = 0; i < 2; ++i) {
		EXPECT_DOUBLE_EQ(_planner.waypointAtIndex(i)(0), expected[i](0));
		EXPECT_DOUBLE_EQ(_planner.waypointAtIndex(i)(1), expected[i](1));
	}
}

TEST_F(GeofenceAvoidancePlannerTest, RebuildingAfterRejectedFenceRestoresOriginalPath)
{
	FakeGeofence original(kExclusionVertices, 4, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION);
	_planner.updateGraphFromGeofence(original, 0.f);
	_planner.updateDestination(kExclusionDestination);
	ASSERT_EQ(_planner.updateStartAndFillPath(kExclusionStart), 2);
	const matrix::Vector2d expected[] = {_planner.waypointAtIndex(0), _planner.waypointAtIndex(1)};

	const matrix::Vector2d duplicate[] = {
		kExclusionVertices[0], kExclusionVertices[1], kExclusionVertices[1], kExclusionVertices[3]
	};
	FakeGeofence invalid(duplicate, 4, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION);
	_planner.updateGraphFromGeofence(invalid, 0.f);
	ASSERT_EQ(_planner.status(), GeofenceAvoidancePlanner::Status::Degenerate);
	_planner.updateDestination(kExclusionDestination);
	ASSERT_EQ(_planner.updateStartAndFillPath(kExclusionStart), 0);
	EXPECT_TRUE(_planner.needsStraightLineFallback());

	_planner.updateGraphFromGeofence(original, 0.f);
	_planner.updateDestination(kExclusionDestination);
	ASSERT_EQ(_planner.status(), GeofenceAvoidancePlanner::Status::Success);
	ASSERT_EQ(_planner.updateStartAndFillPath(kExclusionStart), 2);
	EXPECT_FALSE(_planner.needsStraightLineFallback());

	for (int i = 0; i < 2; ++i) {
		EXPECT_DOUBLE_EQ(_planner.waypointAtIndex(i)(0), expected[i](0));
		EXPECT_DOUBLE_EQ(_planner.waypointAtIndex(i)(1), expected[i](1));
	}
}

TEST_F(GeofenceAvoidancePlannerTest, PathAroundMaximumVertexPolygons)
{
	const matrix::Vector2d center{47.355, 8.519};
	matrix::Vector2d vertices[DM_KEY_FENCE_POINTS_MAX];
	fillMaximumVertexPolygons(vertices, center);
	FakeGeofence fence(vertices, kMaxFencePointsPerLevel, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION, 2);
	_planner.updateGraphFromGeofence(fence, 5.f);
	ASSERT_EQ(_planner.status(), GeofenceAvoidancePlanner::Status::Success);

	// The direct route crosses both exclusion polygons.
	const matrix::Vector2d start = center - matrix::Vector2d{0.002, 0.0};
	const matrix::Vector2d destination = center + matrix::Vector2d{0.002, 0.0};
	_planner.updateDestination(destination);
	ASSERT_EQ(_planner.status(), GeofenceAvoidancePlanner::Status::Success);
	EXPECT_GT(_planner.updateStartAndFillPath(start), 0);
	EXPECT_FALSE(_planner.needsStraightLineFallback());
}

TEST(GeofenceAvoidancePlannerInitTest, MaximumLevelPolygonsExceedMaximumParameterBudget)
{
	GeofenceAvoidancePlanner planner;
	ASSERT_TRUE(planner.init(200)); // GF_AVOID_NODES upper limit.
	const matrix::Vector2d center{47.355, 8.519};
	matrix::Vector2d vertices[DM_KEY_FENCE_POINTS_MAX];
	fillMaximumVertexPolygons(vertices, center);
	FakeGeofence fence(vertices, kMaxFencePointsPerLevel, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION, 2);
	planner.updateGraphFromGeofence(fence, 5.f);
	EXPECT_EQ(planner.requiredNodes(), 207); // Two 64-vertex splitting bounds plus the destination.
	EXPECT_EQ(planner.status(), GeofenceAvoidancePlanner::Status::BudgetExceeded);
	planner.updateDestination(center + matrix::Vector2d{0.002, 0.0});
	EXPECT_EQ(planner.updateStartAndFillPath(center - matrix::Vector2d{0.002, 0.0}), 0);
	EXPECT_FALSE(planner.hasMore());
	EXPECT_TRUE(planner.needsStraightLineFallback());
}

TEST_F(GeofenceAvoidancePlannerTest, OversizedPolygonRejectsPreviousPathAndAllowsRecovery)
{
	FakeGeofence original(kExclusionVertices, 4, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION);
	_planner.updateGraphFromGeofence(original, 0.f);
	_planner.updateDestination(kExclusionDestination);
	ASSERT_EQ(_planner.updateStartAndFillPath(kExclusionStart), 2);

	constexpr int num_vertices = kMaxFencePointsPerLevel + 1;
	const matrix::Vector2d center{47.355, 8.519};
	constexpr double radius_degrees = 0.001;
	matrix::Vector2d vertices[num_vertices];

	for (int i = 0; i < num_vertices; ++i) {
		const double angle = 2.0 * M_PI * i / num_vertices;
		vertices[i] = center + matrix::Vector2d{radius_degrees * cos(angle), radius_degrees * sin(angle)};
	}

	FakeGeofence oversized(vertices, num_vertices, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION);
	_planner.updateGraphFromGeofence(oversized, 0.f);
	// The graph budget fits; the input exceeds the maximum storable polygon size.
	ASSERT_LE(_planner.requiredNodes(), _planner.maxNodes());
	ASSERT_EQ(_planner.status(), GeofenceAvoidancePlanner::Status::BudgetExceeded);
	_planner.updateDestination(kExclusionDestination);
	EXPECT_EQ(_planner.updateStartAndFillPath(kExclusionStart), 0);
	EXPECT_TRUE(_planner.needsStraightLineFallback());

	_planner.updateGraphFromGeofence(original, 0.f);
	_planner.updateDestination(kExclusionDestination);
	ASSERT_EQ(_planner.status(), GeofenceAvoidancePlanner::Status::Success);
	EXPECT_EQ(_planner.updateStartAndFillPath(kExclusionStart), 2);
	EXPECT_FALSE(_planner.needsStraightLineFallback());
}

TEST_F(GeofenceAvoidancePlannerTest, PathInsideInclusionZone)
{
	using namespace matrix;
	Vector2<double> start(47.3560041, 8.5191872);
	Vector2<double> destination(47.3553241, 8.5177686);

	// inclusion geofence which forms an L, where start and end don't have a direct connection
	static const Vector2<double> vertices[] = {
		{47.3562241, 8.5186720},
		{47.3562479, 8.5195691},
		{47.3550948, 8.5196762},
		{47.3549660, 8.5171633},
		{47.3555168, 8.5171278},
		{47.3554507, 8.5187742}
	};

	FakeGeofence fake(vertices, 6, NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION);
	_planner.updateGraphFromGeofence(fake, 0.f);
	_planner.updateDestination(destination);

	const int num_waypoints = _planner.updateStartAndFillPath(start);

	// start is the current vehicle position, so it is not part of the returned path.
	// path = vertex 5 (1 point)
	ASSERT_EQ(num_waypoints, 1);

	const Vector2d only_wp = _planner.waypointAtIndex(0);
	EXPECT_NEAR(only_wp(0), vertices[5](0), 1e-3);
	EXPECT_NEAR(only_wp(1), vertices[5](1), 1e-3);
}

TEST_F(GeofenceAvoidancePlannerTest, DestinationOutsideInclusion)
{
	using namespace matrix;
	Vector2<double> start(47.3560041, 8.5191872);
	Vector2<double> destination(0, 0);

	// inclusion geofence which forms an L, where start and end don't have a direct connection
	static const Vector2<double> vertices[] = {
		{47.3562241, 8.5186720},
		{47.3562479, 8.5195691},
		{47.3550948, 8.5196762},
		{47.3549660, 8.5171633},
		{47.3555168, 8.5171278},
		{47.3554507, 8.5187742}
	};

	FakeGeofence fake(vertices, 6, NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION);
	_planner.updateGraphFromGeofence(fake, 0.f);
	_planner.updateDestination(destination);

	const int num_waypoints = _planner.updateStartAndFillPath(start);

	ASSERT_EQ(num_waypoints, 0);
}

TEST_F(GeofenceAvoidancePlannerTest, DestinationInsideExclusion)
{
	using namespace matrix;
	Vector2<double> start(47.3559582, 8.5192064);

	// DESTINATION is inside the exclusion zone
	Vector2<double> destination(47.3551506, 8.5193859);

	static const Vector2<double> vertices[] = {
		{47.3552420, 8.5192293},
		{47.3555843, 8.5201174},
		{47.3551382, 8.5209143},
		{47.3550828, 8.5171901},
	};

	FakeGeofence fake(vertices, 4, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION);
	_planner.updateGraphFromGeofence(fake, 0.f);
	_planner.updateDestination(destination);

	const int num_waypoints = _planner.updateStartAndFillPath(start);

	ASSERT_EQ(num_waypoints, 0);
}

TEST_F(GeofenceAvoidancePlannerTest, StartInsideExclusion)
{
	using namespace matrix;
	// START is inside the exclusion zone
	Vector2<double> start(47.3551506, 8.5193859);

	Vector2<double> destination(47.3559582, 8.5192064);

	static const Vector2<double> vertices[] = {
		{47.3552420, 8.5192293},
		{47.3555843, 8.5201174},
		{47.3551382, 8.5209143},
		{47.3550828, 8.5171901},
	};

	FakeGeofence fake(vertices, 4, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION);
	_planner.updateGraphFromGeofence(fake, 0.f);
	_planner.updateDestination(destination);

	const int num_waypoints = _planner.updateStartAndFillPath(start);

	ASSERT_EQ(num_waypoints, 0);
}

TEST_F(GeofenceAvoidancePlannerTest, FallsBackToSavedAnchorWhenStartViolatesFence)
{
	using namespace matrix;
	// `anchor` is in valid airspace (north of the exclusion polygon) and `destination`
	// sits just next to it so it's directly reachable from there. `inside_exclusion`
	// is inside the exclusion polygon, i.e. it violates the fence and cannot be used
	// as a planner start.
	Vector2<double> anchor(47.3559582, 8.5192064);
	Vector2<double> destination(47.3560100, 8.5192300);
	Vector2<double> inside_exclusion(47.3553000, 8.5197000);

	static const Vector2<double> vertices[] = {
		{47.3552420, 8.5192293},
		{47.3555843, 8.5201174},
		{47.3551382, 8.5209143},
		{47.3550828, 8.5171901},
	};

	FakeGeofence fake(vertices, 4, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION);
	_planner.updateGraphFromGeofence(fake, 0.f);
	_planner.updateDestination(destination);

	// Seed the planner with the anchor as a known-good fallback start by planning from it:
	// an in-fence start is latched internally as the fallback for future calls.
	_planner.updateStartAndFillPath(anchor);

	// Plan from a position that violates the fence. The planner should detect that the
	// provided start has no visible polygon node, fall back to the latched anchor, and
	// include the anchor as the first (and only) waypoint since the destination is
	// directly reachable from there.
	const int num_waypoints = _planner.updateStartAndFillPath(inside_exclusion);

	ASSERT_EQ(num_waypoints, 1);

	const Vector2d anchor_wp = _planner.waypointAtIndex(0);
	EXPECT_NEAR(anchor_wp(0), anchor(0), 1e-3);
	EXPECT_NEAR(anchor_wp(1), anchor(1), 1e-3);
}

TEST_F(GeofenceAvoidancePlannerTest, NanStartOrDestination)
{
	using namespace matrix;
	Vector2<double> valid(47.3977, 8.5456);
	Vector2<double> nan_lat(static_cast<double>(NAN), 8.5456);
	Vector2<double> nan_lon(47.3977, static_cast<double>(NAN));

	FakeGeofence fake(nullptr, 0, NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION);
	_planner.updateGraphFromGeofence(fake, 0.f);

	auto plan = [&](const Vector2<double> &s, const Vector2<double> &d) {
		_planner.updateDestination(d);
		return _planner.updateStartAndFillPath(s);
	};

	EXPECT_EQ(plan(nan_lat, valid), 0);
	EXPECT_EQ(plan(nan_lon, valid), 0);
	EXPECT_EQ(plan(valid, nan_lat), 0);
	EXPECT_EQ(plan(valid, nan_lon), 0);
}

TEST_F(GeofenceAvoidancePlannerTest, LatLonOutOfBounds)
{
	using namespace matrix;
	Vector2<double> valid(47.3977, 8.5456);
	Vector2<double> lat_too_high(91.0, 8.5456);
	Vector2<double> lat_too_low(-91.0, 8.5456);
	Vector2<double> lon_too_high(47.3977, 181.0);
	Vector2<double> lon_too_low(47.3977, -181.0);

	FakeGeofence fake(nullptr, 0, NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION);
	_planner.updateGraphFromGeofence(fake, 0.f);

	auto plan = [&](const Vector2<double> &s, const Vector2<double> &d) {
		_planner.updateDestination(d);
		return _planner.updateStartAndFillPath(s);
	};

	EXPECT_EQ(plan(lat_too_high, valid), 0);
	EXPECT_EQ(plan(lat_too_low, valid), 0);
	EXPECT_EQ(plan(lon_too_high, valid), 0);
	EXPECT_EQ(plan(lon_too_low, valid), 0);
	EXPECT_EQ(plan(valid, lat_too_high), 0);
	EXPECT_EQ(plan(valid, lat_too_low), 0);
	EXPECT_EQ(plan(valid, lon_too_high), 0);
	EXPECT_EQ(plan(valid, lon_too_low), 0);
}

TEST_F(GeofenceAvoidancePlannerTest, DuplicateNeighborVertex)
{
	using namespace matrix;

	// WE HAVE start end end inside the inclusion fence
	Vector2<double> start(47.3560041, 8.5191872);
	Vector2<double> destination(47.3553241, 8.5177686);

	// BUT we have a fence with a duplicate vertex
	static const Vector2<double> vertices[] = {
		{47.3562241, 8.5186720},
		{47.3562479, 8.5195691},
		{47.3550948, 8.5196762},
		{47.3549660, 8.5171633},
		{47.3555168, 8.5171278},
		{47.3554507, 8.5187742},
		{47.3554507, 8.5187742}, // last vertex is a duplicate of the previous one
	};

	FakeGeofence fake(vertices, 7, NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION);
	_planner.updateGraphFromGeofence(fake, 0.f);
	_planner.updateDestination(destination);

	const int num_waypoints = _planner.updateStartAndFillPath(start);

	// THEN the pathplanner should fail, printing:
	// WARN  [geofence_avoidance_planner] geofence avoidance: polygon 0 (7 vertices) rejected by planner
	ASSERT_EQ(num_waypoints, 0);
}

TEST_F(GeofenceAvoidancePlannerTest, CursorInterface)
{
	using namespace matrix;
	// Reuse the exclusion-zone scenario which produces a 2-waypoint path.
	Vector2<double> start(47.3559582, 8.5192064);
	Vector2<double> destination(47.3546153, 8.5193195);

	static const Vector2<double> vertices[] = {
		{47.3552420, 8.5192293},
		{47.3555843, 8.5201174},
		{47.3551382, 8.5209143},
		{47.3550828, 8.5171901},
	};

	FakeGeofence fake(vertices, 4, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION);
	_planner.updateGraphFromGeofence(fake, 0.f);
	_planner.updateDestination(destination);
	_planner.updateStartAndFillPath(start);

	ASSERT_EQ(_planner.get_num_waypoints(), 2);

	// --- cursor starts at 0 ---
	EXPECT_TRUE(_planner.hasMore());
	EXPECT_EQ(_planner.getPathCursor(), 0);

	// getCurrentWaypoint() and waypointAtIndex(0) agree
	const Vector2d cur0 = _planner.getCurrentWaypoint();
	const Vector2d idx0 = _planner.waypointAtIndex(0);
	EXPECT_NEAR(cur0(0), idx0(0), 1e-6);
	EXPECT_NEAR(cur0(1), idx0(1), 1e-6);

	// getNextWaypoint() matches waypointAtIndex(1)
	const Vector2d nxt0 = _planner.getNextWaypoint();
	const Vector2d idx1 = _planner.waypointAtIndex(1);
	EXPECT_NEAR(nxt0(0), idx1(0), 1e-6);
	EXPECT_NEAR(nxt0(1), idx1(1), 1e-6);

	// --- advance to cursor 1 ---
	_planner.advanceWaypoint();
	EXPECT_TRUE(_planner.hasMore());
	EXPECT_EQ(_planner.getPathCursor(), 1);

	// current is now the second waypoint
	const Vector2d cur1 = _planner.getCurrentWaypoint();
	EXPECT_NEAR(cur1(0), idx1(0), 1e-6);
	EXPECT_NEAR(cur1(1), idx1(1), 1e-6);

	// no next after the last waypoint
	EXPECT_FALSE(_planner.getNextWaypoint().isAllFinite());

	// --- advance past the end ---
	_planner.advanceWaypoint();
	EXPECT_FALSE(_planner.hasMore());
	EXPECT_FALSE(_planner.getCurrentWaypoint().isAllFinite());
	EXPECT_EQ(_planner.getPathCursor(), 2);
}
