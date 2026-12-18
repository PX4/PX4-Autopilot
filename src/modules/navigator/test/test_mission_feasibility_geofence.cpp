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

/* EVENT
 * @skip-file
 */

#include <gtest/gtest.h>

#include "mission_feasibility_checker.h"
#include "support/geofence_test_helpers.h"
#include "support/mission_route_test_helpers.h"

#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include <px4_platform_common/events.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/event.h>
#include <uORB/topics/home_position.h>
#include <uORB/topics/mavlink_log.h>
#include <uORB/topics/vehicle_status.h>

class MissionFeasibilityGeofenceTest : public navigator_test::GeofenceTestBase
{
protected:
	using navigator_test::GeofenceTestBase::GeofenceTestBase;

	static constexpr float kAltitude = 500.f;

	void SetUp() override
	{
		param_reset_all();
		_navigator.updateParams();
		ASSERT_TRUE(resetFence(kAltitude - 100.f));
		ASSERT_TRUE(_dataman_client.clearSync(DM_KEY_WAYPOINTS_OFFBOARD_0));
		_home_pub.publish(*_navigator.get_home_position());

		vehicle_status_s status{};
		status.timestamp = hrt_absolute_time();
		status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
		*_navigator.get_vstatus() = status;
		_status_pub.publish(status);
		ASSERT_TRUE(loadFence({}));
	}

	void TearDown() override { param_reset_all(); }

	// terrain-relative missions are only feasible on fixed-wing
	void useFixedWing()
	{
		vehicle_status_s status = *_navigator.get_vstatus();
		status.timestamp = hrt_absolute_time();
		status.vehicle_type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING;
		*_navigator.get_vstatus() = status;
		_status_pub.publish(status);
	}

	mission_item_s waypoint(const matrix::Vector2f &offset) const
	{
		return navigator_test::makePositionItemFromOffset(_reference(0), _reference(1), offset(0), offset(1), kAltitude);
	}

	static mission_item_s changeSpeed()
	{
		mission_item_s item{};
		item.nav_cmd = NAV_CMD_DO_CHANGE_SPEED;
		item.params[0] = 1.f;
		item.params[1] = 5.f;
		return item;
	}

	FencePoints inclusionSquare() const
	{
		return polygon(true, {{-1000.f, -1000.f}, {1000.f, -1000.f}, {1000.f, 1000.f}, {-1000.f, 1000.f}});
	}

	void drainReports()
	{
		mavlink_log_s report{};
		event_s event{};

		while (_log_sub.update(&report)) {}

		while (_event_sub.update(&event)) {}
	}

	bool missionFeasible(const std::vector<mission_item_s> &items)
	{
		drainReports();

		for (size_t i = 0; i < items.size(); ++i) {
			mission_item_s item = items[i];
			EXPECT_TRUE(_dataman_client.writeSync(DM_KEY_WAYPOINTS_OFFBOARD_0, static_cast<uint32_t>(i),
							      reinterpret_cast<uint8_t *>(&item), sizeof(item)));
		}

		mission_s mission{};
		mission.mission_dataman_id = DM_KEY_WAYPOINTS_OFFBOARD_0;
		mission.count = static_cast<uint16_t>(items.size());
		MissionFeasibilityChecker checker(&_navigator, _dataman_client);
		return checker.checkMissionFeasible(mission);
	}

	bool logContains(const char *text)
	{
		mavlink_log_s report{};
		bool found = false;

		while (_log_sub.update(&report)) {
			found |= strstr(reinterpret_cast<const char *>(report.text), text) != nullptr;
		}

		return found;
	}

	::testing::AssertionResult waypointEvent(uint32_t id, int16_t expected_waypoint)
	{
		event_s event{};

		while (_event_sub.update(&event)) {
			if (event.id == id) {
				int16_t waypoint_index;
				memcpy(&waypoint_index, event.arguments, sizeof(waypoint_index));

				if (waypoint_index != expected_waypoint) {
					return ::testing::AssertionFailure() << "reported waypoint " << waypoint_index
					       << ", expected " << expected_waypoint;
				}

				return ::testing::AssertionSuccess();
			}
		}

		return ::testing::AssertionFailure() << "expected waypoint event not published";
	}

	void expectPathViolation(int16_t waypoint_index)
	{
		const std::string message = "Geofence breach on path to waypoint " + std::to_string(waypoint_index);
		EXPECT_TRUE(logContains(message.c_str()));
		EXPECT_TRUE(waypointEvent(events::ID("navigator_mis_geofence_path_violation"), waypoint_index));
	}

	uORB::Publication<home_position_s> _home_pub{ORB_ID(home_position)};
	uORB::Publication<vehicle_status_s> _status_pub{ORB_ID(vehicle_status)};
	uORB::Subscription _log_sub{ORB_ID(mavlink_log)};
	uORB::Subscription _event_sub{ORB_ID(event)};
};

struct MissionLegCase {
	const char *name;
	matrix::Vector2f start;
	matrix::Vector2f end;
	bool feasible;
};

class MissionGeofenceLegTest : public MissionFeasibilityGeofenceTest,
	public ::testing::WithParamInterface<MissionLegCase> {};

TEST_P(MissionGeofenceLegTest, ChecksLegAcrossCommandItems)
{
	const MissionLegCase &test = GetParam();
	ASSERT_TRUE(loadFence(exclusionSquare()));
	EXPECT_EQ(missionFeasible({changeSpeed(), waypoint(test.start), changeSpeed(), waypoint(test.end)}), test.feasible);

	if (!test.feasible) {
		expectPathViolation(4);
	}
}

INSTANTIATE_TEST_SUITE_P(MissionLegs, MissionGeofenceLegTest, ::testing::Values(
				 MissionLegCase{"AcrossExclusionPolygon", {0.f, 100.f}, {0.f, 500.f}, false},
				 MissionLegCase{"ClearOfExclusionPolygon", {60.f, 100.f}, {60.f, 500.f}, true}),
			 [](const ::testing::TestParamInfo<MissionLegCase> &test_info)
{
	return test_info.param.name;
});

TEST_F(MissionFeasibilityGeofenceTest, FirstPositionMustPassEveryInclusion)
{
	FencePoints points = inclusionSquare();
	const FencePoints smaller = polygon(true, {{-100.f, -100.f}, {100.f, -100.f}, {100.f, 100.f}, {-100.f, 100.f}});
	points.insert(points.end(), smaller.begin(), smaller.end());
	ASSERT_TRUE(loadFence(points));
	EXPECT_FALSE(missionFeasible({changeSpeed(), waypoint({0.f, 200.f})}));
	EXPECT_TRUE(waypointEvent(events::ID("navigator_mis_geofence_violation"), 2));
	EXPECT_TRUE(missionFeasible({waypoint({0.f, 0.f}), waypoint({50.f, 50.f})}));
}

TEST_F(MissionFeasibilityGeofenceTest, SinglePositionOnBoundaryIsRejected)
{
	const FencePoints points = exclusionSquare();
	ASSERT_TRUE(loadFence(points));
	mission_item_s item = waypoint({0.f, 0.f});
	item.lat = points.front().lat;
	item.lon = points.front().lon;
	ASSERT_TRUE(_fence.checkPointAgainstAllGeofences(item.lat, item.lon, item.altitude));
	EXPECT_FALSE(missionFeasible({item}));
	expectPathViolation(1);
}

TEST_F(MissionFeasibilityGeofenceTest, EmptyFenceAcceptsPositionsAndCommandOnlyMission)
{
	EXPECT_TRUE(missionFeasible({waypoint({0.f, 100.f}), waypoint({0.f, 5000.f})}));
	EXPECT_TRUE(missionFeasible({changeSpeed()}));
}

// Home sits next to the antimeridian.
class AntimeridianMissionGeofenceTest : public MissionFeasibilityGeofenceTest
{
protected:
	AntimeridianMissionGeofenceTest() : MissionFeasibilityGeofenceTest(47.0, 179.999) {}
};

TEST_F(AntimeridianMissionGeofenceTest, ShortLegMayCrossTheAntimeridian)
{
	// About 150 m across the antimeridian.
	const mission_item_s west = navigator_test::makePositionItem(47.0, 179.999, kAltitude);
	const mission_item_s east = navigator_test::makePositionItem(47.0, -179.999, kAltitude);
	EXPECT_TRUE(missionFeasible({west, east}));
	EXPECT_FALSE(logContains("geofence path check unavailable"));
	// An exclusion zone between the waypoint and the antimeridian still blocks the leg.
	ASSERT_TRUE(loadFence(polygon(false, {{-20.f, 20.f}, {20.f, 20.f}, {20.f, 60.f}, {-20.f, 60.f}})));
	EXPECT_FALSE(missionFeasible({west, east}));
	expectPathViolation(2);
}

struct MissionBatchCase {
	const char *name;
	size_t safe_positions;
	bool final_leg_breaches;
};

class MissionGeofenceBatchTest : public MissionFeasibilityGeofenceTest,
	public ::testing::WithParamInterface<MissionBatchCase> {};

TEST_P(MissionGeofenceBatchTest, ChecksBatchesAndResetsForNextMission)
{
	const MissionBatchCase &test = GetParam();
	ASSERT_TRUE(loadFence(exclusionSquare()));
	std::vector<mission_item_s> items{changeSpeed()};

	for (size_t i = 0; i < test.safe_positions; ++i) {
		items.push_back(waypoint({0.f, 100.f}));
		items.push_back(changeSpeed());
	}

	items.push_back(waypoint({0.f, test.final_leg_breaches ? 500.f : 150.f}));
	EXPECT_EQ(missionFeasible(items), !test.final_leg_breaches);

	if (test.final_leg_breaches) {
		expectPathViolation(static_cast<int16_t>(items.size()));
	}

	// The next upload must not retain paths from the previous validation.
	EXPECT_TRUE(missionFeasible({waypoint({0.f, 150.f})}));
}

INSTANTIATE_TEST_SUITE_P(MissionBatches, MissionGeofenceBatchTest, ::testing::Values(
				 MissionBatchCase{"BreachAtFirstBatchEnd", Geofence::MAX_PATH_CHECKS - 1, true},
				 MissionBatchCase{"BreachAfterFirstBatch", Geofence::MAX_PATH_CHECKS, true},
				 MissionBatchCase{"ClearFullBatches", 2 * Geofence::MAX_PATH_CHECKS - 1, false},
				 MissionBatchCase{"ClearFinalRemainder", 2 * Geofence::MAX_PATH_CHECKS + 1, false}),
			 [](const ::testing::TestParamInfo<MissionBatchCase> &test_info)
{
	return test_info.param.name;
});

enum class MissionScalarLimit { Horizontal, Vertical, AltitudeBand };

struct MissionScalarCase {
	const char *name;
	MissionScalarLimit limit;
	float east;
	float altitude;
	bool relative;
	bool feasible;
};

class MissionGeofenceScalarTest : public MissionFeasibilityGeofenceTest,
	public ::testing::WithParamInterface<MissionScalarCase> {};

TEST_P(MissionGeofenceScalarTest, ChecksEveryPosition)
{
	const MissionScalarCase &test = GetParam();
	ASSERT_TRUE(loadFence(inclusionSquare()));

	if (test.limit == MissionScalarLimit::AltitudeBand) {
		GeofenceTestPeer::setAltitudeBand(_fence, 450.f, 550.f);

	} else {
		const float maximum = test.limit == MissionScalarLimit::Horizontal ? 300.f : 150.f;
		ASSERT_EQ(param_set(param_find(test.limit == MissionScalarLimit::Horizontal ? "GF_MAX_HOR_DIST" : "GF_MAX_VER_DIST"),
				    &maximum), PX4_OK);
		_navigator.updateParams();
	}

	mission_item_s second = waypoint({0.f, test.east});
	second.altitude = test.altitude;
	second.frame = test.relative ? navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT : navigator_mission_item_s::FRAME_GLOBAL;
	EXPECT_EQ(missionFeasible({waypoint({0.f, 100.f}), changeSpeed(), second}), test.feasible);

	if (!test.feasible) {
		EXPECT_TRUE(waypointEvent(events::ID("navigator_mis_geofence_violation"), 3));
	}
}

INSTANTIATE_TEST_SUITE_P(MissionScalarLimits, MissionGeofenceScalarTest, ::testing::Values(
				 MissionScalarCase{"WithinHomeDistance", MissionScalarLimit::Horizontal, 200.f, 500.f, false, true},
				 MissionScalarCase{"BeyondHomeDistance", MissionScalarLimit::Horizontal, 400.f, 500.f, false, false},
				 MissionScalarCase{"WithinRelativeAltitude", MissionScalarLimit::Vertical, 200.f, 100.f, true, true},
				 MissionScalarCase{"BeyondRelativeAltitude", MissionScalarLimit::Vertical, 200.f, 200.f, true, false},
				 MissionScalarCase{"BelowAltitudeBand", MissionScalarLimit::AltitudeBand, 200.f, 440.f, false, false},
				 MissionScalarCase{"AboveAltitudeBand", MissionScalarLimit::AltitudeBand, 200.f, 560.f, false, false},
				 MissionScalarCase{"AtAltitudeBandMinimum", MissionScalarLimit::AltitudeBand, 200.f, 450.f, false, true},
				 MissionScalarCase{"AtAltitudeBandMaximum", MissionScalarLimit::AltitudeBand, 200.f, 550.f, false, true}),
			 [](const ::testing::TestParamInfo<MissionScalarCase> &test_info)
{
	return test_info.param.name;
});

TEST_F(MissionFeasibilityGeofenceTest, EmptyFenceStillChecksHomeLimits)
{
	const float maximum = 300.f;
	ASSERT_EQ(param_set(param_find("GF_MAX_HOR_DIST"), &maximum), PX4_OK);
	_navigator.updateParams();
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 100.f}), waypoint({0.f, 400.f})}));
	EXPECT_TRUE(waypointEvent(events::ID("navigator_mis_geofence_violation"), 2));
}

// Every position keeps the contingency geofence margin to the maximum distance from Home.
TEST_F(MissionFeasibilityGeofenceTest, PositionsMustKeepTheMarginToTheHomeDistance)
{
	const float maximum = 400.f;
	const float margin = 100.f;
	ASSERT_EQ(param_set(param_find("GF_MAX_HOR_DIST"), &maximum), PX4_OK);
	_navigator.updateParams();
	EXPECT_TRUE(missionFeasible({waypoint({0.f, 200.f}), waypoint({0.f, 350.f})}));

	ASSERT_EQ(param_set(param_find("GF_CONT_H_MARGIN"), &margin), PX4_OK);
	_navigator.updateParams();
	EXPECT_TRUE(missionFeasible({waypoint({0.f, 200.f}), waypoint({0.f, 290.f})}));
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 350.f})}));
	EXPECT_TRUE(waypointEvent(events::ID("navigator_mis_geofence_violation"), 1));
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 200.f}), waypoint({0.f, 350.f})}));
	EXPECT_TRUE(waypointEvent(events::ID("navigator_mis_geofence_violation"), 2));

	// As with GF_ACTION, an action of None does not switch the mission check off.
	const int32_t none = geofence_result_s::GF_ACTION_NONE;
	ASSERT_EQ(param_set(param_find("GF_CONT_ACTION"), &none), PX4_OK);
	_navigator.updateParams();
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 350.f})}));
}

TEST_F(MissionFeasibilityGeofenceTest, EmptyFenceIgnoresStoredAltitudeBand)
{
	GeofenceTestPeer::setAltitudeBand(_fence, 450.f, 550.f);
	mission_item_s second = waypoint({0.f, 200.f});
	second.altitude = 600.f;
	EXPECT_TRUE(missionFeasible({waypoint({0.f, 100.f}), second}));
}

// The AMSL altitude of a terrain-relative item is not known before the flight, so the altitude limits do not apply.
TEST_F(MissionFeasibilityGeofenceTest, TerrainAltitudeSkipsAltitudeLimits)
{
	useFixedWing();
	ASSERT_TRUE(loadFence(inclusionSquare()));
	GeofenceTestPeer::setAltitudeBand(_fence, 450.f, 550.f);
	const float maximum = 150.f;
	ASSERT_EQ(param_set(param_find("GF_MAX_VER_DIST"), &maximum), PX4_OK);
	_navigator.updateParams();

	// Above GF_MAX_VER_DIST and outside the band if it were relative to Home, as first and as later position
	mission_item_s terrain = waypoint({0.f, 200.f});
	terrain.frame = navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT;
	terrain.altitude = 200.f;
	EXPECT_TRUE(missionFeasible({terrain}));
	EXPECT_TRUE(missionFeasible({waypoint({0.f, 100.f}), terrain}));
}

TEST_F(MissionFeasibilityGeofenceTest, TerrainAltitudeChecksHorizontalLimits)
{
	useFixedWing();
	ASSERT_TRUE(loadFence(inclusionSquare()));
	const float maximum = 300.f;
	ASSERT_EQ(param_set(param_find("GF_MAX_HOR_DIST"), &maximum), PX4_OK);
	_navigator.updateParams();

	mission_item_s beyond_home_distance = waypoint({0.f, 400.f});
	beyond_home_distance.frame = navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT;
	beyond_home_distance.altitude = 30.f;
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 100.f}), beyond_home_distance}));
	EXPECT_TRUE(waypointEvent(events::ID("navigator_mis_geofence_violation"), 2));

	mission_item_s outside_fence = waypoint({0.f, 1500.f});
	outside_fence.frame = navigator_mission_item_s::FRAME_GLOBAL_TERRAIN_ALT;
	outside_fence.altitude = 30.f;
	EXPECT_FALSE(missionFeasible({outside_fence}));
	EXPECT_TRUE(waypointEvent(events::ID("navigator_mis_geofence_violation"), 1));
}

enum class LaterMissionFailure { Altitude, NoHome };

class MissionGeofenceFailureOrderTest : public MissionFeasibilityGeofenceTest,
	public ::testing::WithParamInterface<LaterMissionFailure> {};

TEST_P(MissionGeofenceFailureOrderTest, EarlierPathBreachPrecedesLaterFailure)
{
	ASSERT_TRUE(loadFence(exclusionSquare()));
	mission_item_s invalid = waypoint({100.f, 500.f});

	if (GetParam() == LaterMissionFailure::NoHome) {
		_navigator.get_home_position()->valid_hpos = false;
		_home_pub.publish(*_navigator.get_home_position());
		invalid.frame = navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT;
		invalid.altitude = 100.f;

	} else {
		const float maximum = 150.f;
		ASSERT_EQ(param_set(param_find("GF_MAX_VER_DIST"), &maximum), PX4_OK);
		_navigator.updateParams();
		invalid.altitude = 600.f;
	}

	// The first leg crosses the exclusion, but is still buffered when the third item fails.
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 100.f}), waypoint({0.f, 500.f}), invalid}));
	expectPathViolation(2);
}

INSTANTIATE_TEST_SUITE_P(MissionFailureOrder, MissionGeofenceFailureOrderTest,
			 ::testing::Values(LaterMissionFailure::Altitude, LaterMissionFailure::NoHome),
			 [](const ::testing::TestParamInfo<LaterMissionFailure> &test_info)
{
	return test_info.param == LaterMissionFailure::NoHome ? "MissingHome" : "AltitudeLimit";
});

TEST_F(MissionFeasibilityGeofenceTest, RelativeAltitudeRequiresValidHome)
{
	_navigator.get_home_position()->valid_hpos = false;
	_home_pub.publish(*_navigator.get_home_position());
	mission_item_s relative = waypoint({0.f, 100.f});
	relative.frame = navigator_mission_item_s::FRAME_GLOBAL_RELATIVE_ALT;
	relative.altitude = 100.f;
	EXPECT_FALSE(missionFeasible({relative}));
	EXPECT_TRUE(logContains("Geofence requires valid home position"));
}

TEST_F(MissionFeasibilityGeofenceTest, MissingFenceCacheRejectsUpload)
{
	ASSERT_TRUE(loadFence(exclusionSquare()));
	GeofenceTestPeer::invalidateCache(_fence);
	EXPECT_FALSE(missionFeasible({waypoint({100.f, 100.f}), waypoint({100.f, 500.f})}));
	EXPECT_TRUE(logContains("geofence path check unavailable"));
}

TEST_F(MissionFeasibilityGeofenceTest, PendingFenceRefreshRejectsUpload)
{
	_fence.updateFence();
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 100.f})}));
	EXPECT_TRUE(logContains("geofence path check unavailable"));
}

TEST_F(MissionFeasibilityGeofenceTest, UnreadableMissionStorageRejectsUpload)
{
	drainReports();
	mission_s mission{};
	// This key cannot hold a mission_item_s, so readSync fails without a timeout.
	mission.mission_dataman_id = DM_KEY_FENCE_POINTS_STATE;
	mission.count = 1;
	MissionFeasibilityChecker checker(&_navigator, _dataman_client);
	EXPECT_FALSE(checker.checkMissionFeasible(mission));
	EXPECT_TRUE(logContains("dataman read failed at item 0"));
	EXPECT_TRUE(waypointEvent(events::ID("navigator_mis_dm_read_fail"), 0));
}

class MissionGeofenceJumpTest : public MissionFeasibilityGeofenceTest
{
protected:
	void expectJumpFailure(uint16_t item)
	{
		const std::string message = "Geofence breach on DO_JUMP " + std::to_string(item) + " path";
		EXPECT_TRUE(logContains(message.c_str()));
		EXPECT_TRUE(waypointEvent(events::ID("navigator_mis_geofence_jump_breach"), item));
	}
};

struct MissionJumpRepeatCase {
	const char *name;
	uint16_t repeats;
	uint16_t current;
	bool feasible;
	size_t preceding_positions{1};
};

class MissionGeofenceJumpRepeatTest : public MissionGeofenceJumpTest,
	public ::testing::WithParamInterface<MissionJumpRepeatCase> {};

TEST_P(MissionGeofenceJumpRepeatTest, ChecksRepeatableJumpsWithoutChangingCounters)
{
	const MissionJumpRepeatCase &test = GetParam();
	ASSERT_TRUE(loadFence(exclusionSquare()));
	// Sequential legs go around the square; the jump cuts diagonally across it.
	// Repeated safe positions place that jump on either side of a batch boundary.
	std::vector<mission_item_s> items(test.preceding_positions, waypoint({300.f, 500.f}));
	items.push_back(waypoint({300.f, 100.f}));
	items.push_back(waypoint({-300.f, 100.f}));
	const uint16_t jump_index = items.size();
	items.push_back(navigator_test::makeDoJump(0, test.repeats, test.current));
	EXPECT_EQ(missionFeasible(items), test.feasible);

	if (!test.feasible) {
		expectJumpFailure(jump_index + 1);
	}

	mission_item_s stored{};
	ASSERT_TRUE(_dataman_client.readSync(DM_KEY_WAYPOINTS_OFFBOARD_0, jump_index,
					     reinterpret_cast<uint8_t *>(&stored), sizeof(stored)));
	EXPECT_EQ(stored.do_jump_repeat_count, test.repeats);
	EXPECT_EQ(stored.do_jump_current_count, test.current);

	if (!test.feasible) {
		// The next upload must discard buffered jumps and report its ordinary leg.
		EXPECT_FALSE(missionFeasible({waypoint({0.f, 100.f}), waypoint({0.f, 500.f})}));
		expectPathViolation(2);
	}
}

INSTANTIATE_TEST_SUITE_P(MissionJumpRepeats, MissionGeofenceJumpRepeatTest, ::testing::Values(
				 MissionJumpRepeatCase{"ActiveAtBatchEnd", 1, 0, false, Geofence::MAX_PATH_CHECKS - 3},
				 MissionJumpRepeatCase{"ZeroRepeats", 0, 0, true},
				 MissionJumpRepeatCase{"SpentCounterIsIgnored", 1, 1, false},
				 MissionJumpRepeatCase{"LargeRepeatCountAfterBatchEnd", UINT16_MAX, 0, false, Geofence::MAX_PATH_CHECKS - 2}),
			 [](const ::testing::TestParamInfo<MissionJumpRepeatCase> &test_info)
{
	return test_info.param.name;
});

// The jump edge ends at the waypoint after a command at the jump target.
TEST_F(MissionGeofenceJumpTest, JumpEdgeEndsAtTheWaypointAfterTheTargetCommand)
{
	ASSERT_TRUE(loadFence(exclusionSquare()));
	EXPECT_FALSE(missionFeasible({
		changeSpeed(), waypoint({300.f, 500.f}), waypoint({300.f, 100.f}), waypoint({-300.f, 100.f}),
		navigator_test::makeDoJump(0, 1)
	}));
	expectJumpFailure(5);
}

TEST_F(MissionGeofenceJumpTest, FallthroughLegIsReportedWithItsWaypoint)
{
	ASSERT_TRUE(loadFence(exclusionSquare()));
	// The jump back to the same waypoint is clear; the leg flown once it is spent belongs to item 3.
	EXPECT_FALSE(missionFeasible({
		waypoint({0.f, 100.f}), navigator_test::makeDoJump(0, 1, 1), waypoint({0.f, 500.f})
	}));
	expectPathViolation(3);
}

// The DO_JUMP rule needs no fence: the mission check applies it on every board.
struct JumpTargetItem {
	char kind; // W: waypoint, C: command, J: DO_JUMP
	int16_t target;
	uint16_t repeats;
};

struct JumpTargetCase {
	const char *name;
	std::vector<JumpTargetItem> items;
	uint16_t rejected_jump; // mission item number, 0 when the mission is accepted
};

class MissionJumpTargetTest : public MissionFeasibilityGeofenceTest,
	public ::testing::WithParamInterface<JumpTargetCase> {};

TEST_P(MissionJumpTargetTest, RejectsTargetThatReachesAJumpBeforeAWaypoint)
{
	const JumpTargetCase &test = GetParam();
	std::vector<mission_item_s> items;

	for (const JumpTargetItem &item : test.items) {
		switch (item.kind) {
		case 'W':
			items.push_back(waypoint({100.f * items.size(), 0.f}));
			break;

		case 'C':
			items.push_back(changeSpeed());
			break;

		default:
			items.push_back(navigator_test::makeDoJump(item.target, item.repeats));
			break;
		}
	}

	EXPECT_EQ(missionFeasible(items), test.rejected_jump == 0);

	if (test.rejected_jump != 0) {
		const std::string message = "Mission rejected: DO_JUMP " + std::to_string(test.rejected_jump)
					    + " target reaches a DO_JUMP before a waypoint";
		EXPECT_TRUE(logContains(message.c_str()));
		EXPECT_TRUE(waypointEvent(events::ID("navigator_mis_jump_no_waypoint"), test.rejected_jump));
	}
}

static const JumpTargetCase kJumpTargetCases[] {
	// The lookahead follows the active jump back to the command forever, so Navigator hangs.
	{"CommandOnlyLoop", {{'W'}, {'C'}, {'J', 1, 5}, {'W'}}, 3},
	{"CommandOnlyLoopAtMissionEnd", {{'W'}, {'C'}, {'J', 1, 5}}, 3},
	// With only DO_JUMPs in between, the outer jump spins on the spent inner one and ends the mission early.
	{"JumpRightAfterItsTarget", {{'W'}, {'J', 0, 1}, {'J', 1, 4}, {'W'}}, 3},
	// A jump to a jump is rejected also when execution would continue, directly or through commands.
	{"TargetIsAJump", {{'W'}, {'J', 0, 1}, {'W'}, {'J', 1, 1}}, 4},
	{"CommandThenJump", {{'W'}, {'C'}, {'J', 0, 1}, {'W'}, {'J', 1, 1}}, 5},
	// Rejected although execution steps over a jump without repeats.
	{"JumpWithoutRepeatsOnTheWay", {{'W'}, {'C'}, {'J', 0, 0}, {'W'}, {'J', 1, 1}}, 5},
	// Like the earlier-target rule, the check ignores the repeat count of the checked jump.
	{"CheckedJumpWithoutRepeats", {{'W'}, {'C'}, {'J', 1, 0}, {'W'}}, 3},
	{"CommandsBeforeTheWaypoint", {{'W'}, {'C'}, {'W'}, {'J', 1, 2}, {'W'}}, 0},
	{"NestedLoops", {{'W'}, {'W'}, {'J', 1, 2}, {'W'}, {'J', 0, 1}}, 0},
};

INSTANTIATE_TEST_SUITE_P(JumpTargets, MissionJumpTargetTest, ::testing::ValuesIn(kJumpTargetCases),
			 [](const ::testing::TestParamInfo<JumpTargetCase> &test_info)
{
	return test_info.param.name;
});

class MissionGeofenceJumpOrderTest : public MissionGeofenceJumpTest,
	public ::testing::WithParamInterface<bool> {};

TEST_P(MissionGeofenceJumpOrderTest, BufferedJumpBreachPrecedesLaterFailure)
{
	ASSERT_TRUE(loadFence(exclusionSquare()));
	std::vector<mission_item_s> items{
		waypoint({300.f, 100.f}), waypoint({300.f, 500.f}), waypoint({-300.f, 500.f}),
		waypoint({-300.f, 100.f}), navigator_test::makeDoJump(1, 1)
	};

	if (GetParam()) {
		items.push_back(navigator_test::makeDoJump(99, 1));

	} else {
		const float maximum = 150.f;
		ASSERT_EQ(param_set(param_find("GF_MAX_VER_DIST"), &maximum), PX4_OK);
		_navigator.updateParams();
		mission_item_s invalid = waypoint({-300.f, 100.f});
		invalid.altitude = 600.f;
		items.push_back(invalid);
	}

	EXPECT_FALSE(missionFeasible(items));
	expectJumpFailure(5);
}

INSTANTIATE_TEST_SUITE_P(MissionJumpOrder, MissionGeofenceJumpOrderTest, ::testing::Bool(),
			 [](const ::testing::TestParamInfo<bool> &test_info)
{
	return test_info.param ? "BeforeInvalidJump" : "BeforeInvalidWaypoint";
});

class MissionGeofenceLoiterTest : public MissionFeasibilityGeofenceTest
{
protected:
	bool configureVehicle(uint8_t type = vehicle_status_s::VEHICLE_TYPE_FIXED_WING, bool is_vtol = false)
	{
		// These missions exercise fences without a takeoff or landing sequence.
		const int32_t takeoff_land_requirement = 0;

		if (param_set(param_find("MIS_TKO_LAND_REQ"), &takeoff_land_requirement) != PX4_OK) {
			return false;
		}

		vehicle_status_s status = *_navigator.get_vstatus();
		status.vehicle_type = type;
		status.is_vtol = is_vtol;
		*_navigator.get_vstatus() = status;
		_status_pub.publish(status);
		return true;
	}

	bool setMargin(float margin)
	{
		if (param_set(param_find("GF_CONT_H_MARGIN"), &margin) != PX4_OK) {
			return false;
		}

		_navigator.updateParams();
		return true;
	}

	mission_item_s loiter(float east, float radius, uint16_t command = NAV_CMD_LOITER_UNLIMITED) const
	{
		mission_item_s item = waypoint({0.f, east});
		item.nav_cmd = command;
		item.loiter_radius = radius;
		return item;
	}

	void expectLoiterViolation(int16_t waypoint_index)
	{
		const std::string message = "Geofence breach by loiter circle of waypoint " + std::to_string(waypoint_index);
		EXPECT_TRUE(logContains(message.c_str()));
		EXPECT_TRUE(waypointEvent(events::ID("navigator_mis_geofence_loiter_breach"), waypoint_index));
	}
};

struct MissionLoiterCase {
	const char *name;
	uint16_t command;
	float radius;
	bool feasible;
	uint8_t vehicle_type{vehicle_status_s::VEHICLE_TYPE_FIXED_WING};
	bool is_vtol{false};
	float default_radius{40.f};
	bool followed_by_waypoint{false};
};

class MissionGeofenceLoiterRadiusTest : public MissionGeofenceLoiterTest,
	public ::testing::WithParamInterface<MissionLoiterCase> {};

TEST_P(MissionGeofenceLoiterRadiusTest, ChecksRadiusForCirclingVehicles)
{
	const MissionLoiterCase &test = GetParam();
	ASSERT_TRUE(configureVehicle(test.vehicle_type, test.is_vtol));
	ASSERT_EQ(param_set(param_find("NAV_LOITER_RAD"), &test.default_radius), PX4_OK);
	_navigator.updateParams();
	ASSERT_TRUE(loadFence(inclusionSquare()));

	// The centre is 50 m inside the eastern edge: 40 m fits, 60 m crosses it.
	std::vector<mission_item_s> items{waypoint({0.f, 800.f}), changeSpeed(), loiter(950.f, test.radius, test.command)};

	if (test.followed_by_waypoint) {
		items.push_back(waypoint({0.f, 800.f}));
	}

	EXPECT_EQ(missionFeasible(items), test.feasible);

	if (!test.feasible) {
		expectLoiterViolation(3);
	}
}

INSTANTIATE_TEST_SUITE_P(MissionLoiterRadii, MissionGeofenceLoiterRadiusTest, ::testing::Values(
				 MissionLoiterCase{"CircleFits", NAV_CMD_LOITER_UNLIMITED, 40.f, true},
				 MissionLoiterCase{"UnlimitedLoiterCrosses", NAV_CMD_LOITER_UNLIMITED, 60.f, false},
				 MissionLoiterCase{"TimedLoiterNegativeRadius", NAV_CMD_LOITER_TIME_LIMIT, -60.f, false,
						 vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false, 40.f, true},
				 MissionLoiterCase{"LoiterToAltitudeCrosses", NAV_CMD_LOITER_TO_ALT, 60.f, false,
						 vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false, 40.f, true},
				 MissionLoiterCase{"ZeroUsesConfiguredDefault", NAV_CMD_LOITER_UNLIMITED, 0.f, true},
				 MissionLoiterCase{"ZeroDefaultCrosses", NAV_CMD_LOITER_UNLIMITED, 0.f, false,
						 vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false, 60.f},
				 MissionLoiterCase{"NaNUsesDefault", NAV_CMD_LOITER_UNLIMITED, NAN, false,
						 vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false, 60.f},
				 MissionLoiterCase{"InfiniteRadiusRejected", NAV_CMD_LOITER_UNLIMITED, INFINITY, false},
				 MissionLoiterCase{"MulticopterHovers", NAV_CMD_LOITER_UNLIMITED, 60.f, true,
						 vehicle_status_s::VEHICLE_TYPE_ROTARY_WING},
				 MissionLoiterCase{"VtolMayTransition", NAV_CMD_LOITER_UNLIMITED, 60.f, false,
						 vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, true},
				 MissionLoiterCase{"WaypointIgnoresRadius", NAV_CMD_WAYPOINT, 60.f, true,
						 vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false, 40.f, true}),
			 [](const ::testing::TestParamInfo<MissionLoiterCase> &test_info)
{
	return test_info.param.name;
});

TEST_F(MissionGeofenceLoiterTest, EmptyFenceStillChecksCircleDistanceFromHome)
{
	ASSERT_TRUE(configureVehicle());
	const float maximum = 300.f;
	ASSERT_EQ(param_set(param_find("GF_MAX_HOR_DIST"), &maximum), PX4_OK);
	_navigator.updateParams();

	// Both centres pass; only the 60 m circle reaches beyond the Home limit.
	EXPECT_TRUE(missionFeasible({loiter(250.f, 40.f)}));
	EXPECT_FALSE(missionFeasible({loiter(250.f, 60.f)}));
	expectLoiterViolation(1);
}

TEST_F(MissionGeofenceLoiterTest, CircleMustKeepTheMarginToTheHomeDistance)
{
	ASSERT_TRUE(configureVehicle());
	const float maximum = 400.f;
	ASSERT_EQ(param_set(param_find("GF_MAX_HOR_DIST"), &maximum), PX4_OK);
	_navigator.updateParams();

	// The 60 m circle fits the geofence limit, but with the margin only the 40 m circle does.
	EXPECT_TRUE(missionFeasible({loiter(250.f, 60.f)}));
	ASSERT_TRUE(setMargin(100.f));
	EXPECT_TRUE(missionFeasible({loiter(250.f, 40.f)}));
	EXPECT_FALSE(missionFeasible({loiter(250.f, 60.f)}));
	expectLoiterViolation(1);
}

TEST_F(MissionGeofenceLoiterTest, ContGeofenceMarginAppliesToPositionsAndPaths)
{
	ASSERT_TRUE(configureVehicle(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING));
	ASSERT_TRUE(loadFence(inclusionSquare()));

	// The middle waypoint is 50 m inside the eastern edge.
	const std::vector<mission_item_s> items{waypoint({0.f, 800.f}), waypoint({0.f, 950.f}), waypoint({0.f, 800.f})};
	EXPECT_TRUE(missionFeasible(items));

	ASSERT_TRUE(setMargin(40.f));
	EXPECT_TRUE(missionFeasible(items));

	ASSERT_TRUE(setMargin(60.f));
	EXPECT_FALSE(missionFeasible(items));
	expectPathViolation(2);

	// A first position within the margin fails its path without length.
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 950.f})}));
	expectPathViolation(1);
}

TEST_F(MissionGeofenceLoiterTest, ContGeofenceMarginAppliesToLoiterCircles)
{
	ASSERT_TRUE(configureVehicle());
	ASSERT_TRUE(setMargin(60.f));
	ASSERT_TRUE(loadFence(inclusionSquare()));

	// A 40 m loiter 100 m inside the edge: the vehicle on the circle keeps 60 m.
	EXPECT_TRUE(missionFeasible({waypoint({0.f, 800.f}), loiter(890.f, 40.f), waypoint({0.f, 800.f})}));
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 800.f}), loiter(910.f, 40.f), waypoint({0.f, 800.f})}));
	expectLoiterViolation(2);
}

TEST_F(MissionGeofenceLoiterTest, NaNDefaultRadiusRejectsTheEndLoiter)
{
	ASSERT_TRUE(configureVehicle());
	const float radius = NAN;
	ASSERT_EQ(param_set(param_find("NAV_LOITER_RAD"), &radius), PX4_OK);
	_navigator.updateParams();
	ASSERT_TRUE(loadFence(inclusionSquare()));

	// The mission ends in a loiter whose circle cannot be checked.
	EXPECT_FALSE(missionFeasible({waypoint({0.f, -500.f}), waypoint({0.f, 0.f})}));
	EXPECT_TRUE(logContains("geofence path check unavailable"));
}

class MissionGeofenceLoiterBatchTest : public MissionGeofenceLoiterTest,
	public ::testing::WithParamInterface<bool> {};

TEST_P(MissionGeofenceLoiterBatchTest, ChecksCircleAtBatchBoundaryAndResetsForNextMission)
{
	ASSERT_TRUE(configureVehicle());
	ASSERT_TRUE(loadFence(inclusionSquare()));
	// The circle either fills the first batch or follows an incoming leg that fills it.
	const size_t preceding_positions = Geofence::MAX_PATH_CHECKS - (GetParam() ? 1 : 2);
	std::vector<mission_item_s> items(preceding_positions, waypoint({0.f, 800.f}));
	items.push_back(loiter(950.f, 60.f));
	EXPECT_FALSE(missionFeasible(items));
	expectLoiterViolation(static_cast<int16_t>(items.size()));
	EXPECT_TRUE(missionFeasible({loiter(950.f, 40.f)}));
}

INSTANTIATE_TEST_SUITE_P(MissionLoiterBatches, MissionGeofenceLoiterBatchTest, ::testing::Bool(),
			 [](const ::testing::TestParamInfo<bool> &test_info)
{
	return test_info.param ? "CircleStartsNextBatch" : "CircleEndsFirstBatch";
});

class MissionGeofenceLoiterOrderTest : public MissionGeofenceLoiterTest,
	public ::testing::WithParamInterface<bool> {};

TEST_P(MissionGeofenceLoiterOrderTest, ReportsFirstBreachInMissionOrder)
{
	ASSERT_TRUE(configureVehicle());
	ASSERT_TRUE(loadFence(exclusionSquare()));

	// The leg crosses the exclusion. A circle on either end also overlaps it.
	if (GetParam()) {
		EXPECT_FALSE(missionFeasible({waypoint({0.f, 100.f}), loiter(500.f, 160.f)}));
		expectPathViolation(2);

	} else {
		EXPECT_FALSE(missionFeasible({loiter(100.f, 160.f), waypoint({0.f, 500.f})}));
		expectLoiterViolation(1);
	}
}

INSTANTIATE_TEST_SUITE_P(MissionLoiterOrder, MissionGeofenceLoiterOrderTest, ::testing::Bool(),
			 [](const ::testing::TestParamInfo<bool> &test_info)
{
	return test_info.param ? "IncomingPathBeforeCircle" : "CircleBeforeFollowingPath";
});

enum class MissionEnd { Waypoint, Land, Loiter };

struct MissionEndCase {
	const char *name;
	MissionEnd last_item;
	float default_radius;
	uint8_t vehicle_type;
	bool feasible;
};

class MissionGeofenceEndLoiterTest : public MissionGeofenceLoiterTest,
	public ::testing::WithParamInterface<MissionEndCase> {};

TEST_P(MissionGeofenceEndLoiterTest, ChecksTheLoiterAfterTheLastPosition)
{
	const MissionEndCase &test = GetParam();
	ASSERT_TRUE(configureVehicle(test.vehicle_type));
	ASSERT_EQ(param_set(param_find("NAV_LOITER_RAD"), &test.default_radius), PX4_OK);
	_navigator.updateParams();
	ASSERT_TRUE(loadFence(inclusionSquare()));

	// The mission ends 50 m inside the eastern edge, approached from far enough west for a landing.
	std::vector<mission_item_s> items{waypoint({0.f, -500.f})};
	mission_item_s last = waypoint({0.f, 950.f});

	switch (test.last_item) {
	case MissionEnd::Waypoint:
		break;

	case MissionEnd::Land:
		last.nav_cmd = NAV_CMD_LAND;
		last.altitude = kAltitude - 100.f;
		break;

	case MissionEnd::Loiter:
		last = loiter(950.f, 40.f);
		break;
	}

	items.push_back(last);
	// End-of-mission loiter belongs to the last position, even with trailing command items.
	items.push_back(changeSpeed());
	EXPECT_EQ(missionFeasible(items), test.feasible);

	if (!test.feasible) {
		expectLoiterViolation(2);
	}
}

INSTANTIATE_TEST_SUITE_P(MissionEnds, MissionGeofenceEndLoiterTest, ::testing::Values(
				 MissionEndCase{"WaypointCirclesAtDefaultRadius", MissionEnd::Waypoint, 60.f,
						 vehicle_status_s::VEHICLE_TYPE_FIXED_WING, false},
				 MissionEndCase{"WaypointFitsWithSmallerDefault", MissionEnd::Waypoint, 40.f,
						 vehicle_status_s::VEHICLE_TYPE_FIXED_WING, true},
				 MissionEndCase{"LandingDoesNotLoiter", MissionEnd::Land, 60.f,
						 vehicle_status_s::VEHICLE_TYPE_FIXED_WING, true},
				 MissionEndCase{"ExplicitLoiterUsesItsOwnRadius", MissionEnd::Loiter, 60.f,
						 vehicle_status_s::VEHICLE_TYPE_FIXED_WING, true},
				 MissionEndCase{"MulticopterHoversAtTheEnd", MissionEnd::Waypoint, 60.f,
						 vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, true}),
			 [](const ::testing::TestParamInfo<MissionEndCase> &test_info)
{
	return test_info.param.name;
});

// Areas of every FenceLevel use the existing waypoint, leg and loiter feasibility checks.
class MissionContGeofenceTest : public MissionGeofenceLoiterTest
{
protected:
	FencePoints bothFences() const
	{
		FencePoints points = inclusionSquare();
		const FencePoints contingency = polygon(true, {{-900.f, -900.f}, {900.f, -900.f}, {900.f, 900.f}, {-900.f, 900.f}},
		FenceLevel::Contingency);
		points.insert(points.end(), contingency.begin(), contingency.end());
		return points;
	}

	void setDefaultLoiterRadius(float radius)
	{
		ASSERT_EQ(param_set(param_find("NAV_LOITER_RAD"), &radius), PX4_OK);
		_navigator.updateParams();
	}
};

TEST_F(MissionContGeofenceTest, WaypointsMustSatisfyEveryFenceLevel)
{
	ASSERT_TRUE(loadFence(bothFences()));
	EXPECT_TRUE(missionFeasible({waypoint({0.f, 0.f}), waypoint({0.f, 850.f})}));
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 0.f}), waypoint({0.f, 950.f})}));
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 950.f}), waypoint({0.f, 0.f})}));
	// Between the two fences no boundary is crossed.
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 950.f}), waypoint({0.f, 960.f})}));
	ASSERT_TRUE(loadFence(inclusionSquare()));
	EXPECT_TRUE(missionFeasible({waypoint({0.f, 0.f}), waypoint({0.f, 950.f})}));
}

TEST_F(MissionContGeofenceTest, LoiterCircleMustSatisfyContGeofence)
{
	ASSERT_TRUE(configureVehicle());
	setDefaultLoiterRadius(40.f);
	ASSERT_TRUE(loadFence(bothFences()));
	EXPECT_TRUE(missionFeasible({waypoint({0.f, 0.f}), loiter(850.f, 40.f), waypoint({0.f, 0.f})}));
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 0.f}), loiter(870.f, 40.f), waypoint({0.f, 0.f})}));
}

TEST_F(MissionContGeofenceTest, EndOfMissionLoiterMustSatisfyContGeofence)
{
	ASSERT_TRUE(configureVehicle());
	setDefaultLoiterRadius(40.f);
	ASSERT_TRUE(loadFence(bothFences()));
	EXPECT_TRUE(missionFeasible({waypoint({0.f, 0.f}), waypoint({0.f, 850.f})}));
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 0.f}), waypoint({0.f, 870.f})}));
	ASSERT_TRUE(configureVehicle(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING));
	EXPECT_TRUE(missionFeasible({waypoint({0.f, 0.f}), waypoint({0.f, 870.f})}));
}

TEST_F(MissionContGeofenceTest, LegCrossingOnlyContGeofenceIsRejected)
{
	FencePoints points = exclusionSquare();
	const FencePoints contingency = polygon(false, {{-150.f, 150.f}, {150.f, 150.f}, {150.f, 450.f}, {-150.f, 450.f}}, FenceLevel::Contingency);
	points.insert(points.end(), contingency.begin(), contingency.end());
	ASSERT_TRUE(loadFence(points));
	// Both endpoints are valid and the leg clears the emergency geofence exclusion by 30 m.
	EXPECT_FALSE(missionFeasible({waypoint({80.f, 0.f}), waypoint({80.f, 600.f})}));
	expectPathViolation(2);
	ASSERT_TRUE(loadFence(exclusionSquare()));
	EXPECT_TRUE(missionFeasible({waypoint({80.f, 0.f}), waypoint({80.f, 600.f})}));
}

// Contingency geofence areas replace GF_CONT_H_MARGIN: a waypoint inside them may be closer to the geofence.
TEST_F(MissionContGeofenceTest, ContGeofenceAreasReplaceTheMargin)
{
	ASSERT_TRUE(configureVehicle(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING));
	ASSERT_TRUE(setMargin(200.f));
	const std::vector<mission_item_s> items{waypoint({0.f, 0.f}), waypoint({0.f, 850.f})};

	ASSERT_TRUE(loadFence(inclusionSquare()));
	EXPECT_FALSE(missionFeasible(items));
	ASSERT_TRUE(loadFence(bothFences()));
	EXPECT_TRUE(missionFeasible(items));
}

// GF_MAX_HOR_DIST keeps the margin next to contingency geofence areas, which only replace it for the plan.
TEST_F(MissionContGeofenceTest, HomeDistanceKeepsTheMarginWithContGeofenceAreas)
{
	ASSERT_TRUE(configureVehicle());
	ASSERT_TRUE(setMargin(100.f));
	const float maximum = 450.f;
	ASSERT_EQ(param_set(param_find("GF_MAX_HOR_DIST"), &maximum), PX4_OK);
	_navigator.updateParams();
	ASSERT_TRUE(loadFence(bothFences()));

	// Far inside both fences. The 40 m circle has to stay 100 m inside the 450 m limit.
	EXPECT_TRUE(missionFeasible({loiter(290.f, 40.f)}));
	EXPECT_FALSE(missionFeasible({loiter(330.f, 40.f)}));
	expectLoiterViolation(1);

	// So does a waypoint.
	ASSERT_TRUE(configureVehicle(vehicle_status_s::VEHICLE_TYPE_ROTARY_WING));
	EXPECT_TRUE(missionFeasible({waypoint({0.f, 340.f})}));
	EXPECT_FALSE(missionFeasible({waypoint({0.f, 360.f})}));
}
