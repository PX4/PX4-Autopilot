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
 * Tests how MavlinkMissionManager instances keep the shared active-mission
 * state in sync through the `mission` topic.
 *
 * All Mavlink instances share one static copy of the active mission, and each
 * instance adopts `mission` publications that differ from it in
 * check_active_mission(). If an instance can copy a publication that is older
 * than the shared state (e.g. while another instance has stored a new upload
 * but not yet published it), it rolls the new mission back to the previous one.
 *
 * MavlinkMissionFenceUploadTest checks the items of a geofence upload before they are stored.
 */

#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <thread>

#include <drivers/drv_hrt.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/mission.h>

#include "mavlink_main.h"
#include "mavlink_mission.h"

static constexpr uint32_t OLD_MISSION_ID = 0;
static constexpr uint32_t NEW_MISSION_ID = 3846942581;

class MavlinkMissionManagerTest : public ::testing::Test
{
protected:
	static void SetUpTestSuite()
	{
		// Skip the one-time dataman load in the constructor: no dataman runs here.
		MavlinkMissionManager::_dataman_init = true;

		// Normally created by Mavlink::start(); the Mavlink constructor needs it.
		if (!Mavlink::_event_buffer) {
			Mavlink::_event_buffer = new events::EventBuffer();
			ASSERT_EQ(Mavlink::_event_buffer->init(), 0);
		}

		_mavlink = new Mavlink();
	}

	static void TearDownTestSuite()
	{
		delete _mavlink;
		_mavlink = nullptr;
		delete Mavlink::_event_buffer;
		Mavlink::_event_buffer = nullptr;
	}

	void SetUp() override
	{
		_instance_a = new MavlinkMissionManager(*_mavlink);
		_instance_b = new MavlinkMissionManager(*_mavlink);

		// Start both instances from an agreed state: the old (empty) mission.
		storeMission(*_instance_a, OLD_MISSION_ID, 0);
		_instance_a->check_active_mission();
		_instance_b->check_active_mission();

		// Tests may leave the global transfer guard claimed.
		MavlinkMissionManager::_transfer_owner.store(nullptr);
	}

	void TearDown() override
	{
		_instance_a->release_transfer();
		_instance_b->release_transfer();
		delete _instance_a;
		delete _instance_b;
	}

	// Store a mission upload the way handle_mission_item() does once all items arrived.
	static void storeMission(MavlinkMissionManager &instance, uint32_t mission_id, uint16_t count)
	{
		instance.update_active_mission(DM_KEY_WAYPOINTS_OFFBOARD_0, count, 0, mission_id, false);
	}

	static bool tryClaim(MavlinkMissionManager &instance)
	{
		return instance.try_claim_transfer();
	}

	static void release(MavlinkMissionManager &instance)
	{
		instance.release_transfer();
	}

	static MavlinkMissionManager *transferOwner()
	{
		return MavlinkMissionManager::_transfer_owner.load();
	}

	static bool checkTimeout(MavlinkMissionManager &instance)
	{
		// send() calls this while holding _shared_state_mutex, so the helper must
		// not try to take it again.
		pthread_mutex_lock(&MavlinkMissionManager::_shared_state_mutex);
		const bool timed_out = instance.check_transfer_timeout();
		pthread_mutex_unlock(&MavlinkMissionManager::_shared_state_mutex);
		return timed_out;
	}

	static bool transferTimedOut(MAVLINK_WPM_STATES state, uint64_t time_last_recv, uint64_t timeout_us)
	{
		return MavlinkMissionManager::transfer_timed_out(state, time_last_recv, timeout_us);
	}

	static void markTimedOutInState(MavlinkMissionManager &instance, MAVLINK_WPM_STATES state)
	{
		instance._state = state;
		instance._time_last_recv = hrt_absolute_time() - (MAVLINK_MISSION_PROTOCOL_TIMEOUT_DEFAULT + 1);
	}

	static void markTimedOut(MavlinkMissionManager &instance)
	{
		markTimedOutInState(instance, MAVLINK_WPM_STATE_GETLIST);
	}

	static uint32_t sharedMissionId()
	{
		pthread_mutex_lock(&MavlinkMissionManager::_shared_state_mutex);
		const uint32_t mission_id = MavlinkMissionManager::_crc32[MAV_MISSION_TYPE_MISSION];
		pthread_mutex_unlock(&MavlinkMissionManager::_shared_state_mutex);
		return mission_id;
	}

	static uint16_t sharedMissionCount()
	{
		pthread_mutex_lock(&MavlinkMissionManager::_shared_state_mutex);
		const uint16_t count = MavlinkMissionManager::_count[MAV_MISSION_TYPE_MISSION];
		pthread_mutex_unlock(&MavlinkMissionManager::_shared_state_mutex);
		return count;
	}

	// A `mission` message matching the shared state, except for the mission itself.
	static mission_s missionMessage(uint32_t mission_id, uint16_t count)
	{
		mission_s mission{};
		mission.timestamp = hrt_absolute_time();
		mission.mission_dataman_id = MavlinkMissionManager::_mission_dataman_id;
		mission.fence_dataman_id = MavlinkMissionManager::_fence_dataman_id;
		mission.safepoint_dataman_id = MavlinkMissionManager::_safepoint_dataman_id;
		mission.geofence_id = MavlinkMissionManager::_crc32[MAV_MISSION_TYPE_FENCE];
		mission.safe_points_id = MavlinkMissionManager::_crc32[MAV_MISSION_TYPE_RALLY];
		mission.mission_id = mission_id;
		mission.count = count;
		return mission;
	}

	// Helpers for MavlinkMissionFenceUploadTest. They are here because only this class is a friend.

	// Start a fence upload of `count` items, as handle_mission_count() does.
	static void startFenceUpload(uint16_t count)
	{
		_fence_instance->_transfer_count = count;
		_fence_instance->_fence_polygon = {};
		_fence_instance->_fence_area_expected = false;
	}

	// Check item `seq` of the fence upload, as handle_mission_item() does before storing it. The item is at `lat`,
	// `lon` in degrees, and a circle has a radius of `circle_radius` meters.
	static uint8_t checkFenceItem(uint16_t nav_cmd, uint16_t seq, uint16_t vertex_count = 0, double lat = 0.0,
				      double lon = 0.0, float circle_radius = 10.f)
	{
		mission_item_s item{};
		item.nav_cmd = nav_cmd;
		item.vertex_count = vertex_count;
		item.lat = lat;
		item.lon = lon;
		item.circle_radius = circle_radius;
		return _fence_instance->check_fence_item(item, seq);
	}

	// Parse a polygon vertex whose param1 says the polygon has `vertex_count` vertices.
	static int parseFenceVertex(float vertex_count, mission_item_s &item)
	{
		mavlink_mission_item_int_t mavlink_item{};
		mavlink_item.frame = MAV_FRAME_GLOBAL;
		mavlink_item.command = MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION;
		mavlink_item.param1 = vertex_count;
		return _fence_instance->parse_mavlink_mission_item(&mavlink_item, &item);
	}

	// Parse a fence action item with the breach action `action` in param1 and the fallback action `fallback` in param2.
	static int parseFenceActionItem(float action, float fallback, mission_item_s &item)
	{
		mavlink_mission_item_int_t mavlink_item{};
		mavlink_item.frame = MAV_FRAME_MISSION;
		mavlink_item.command = NAV_CMD_SET_FENCE_ACTION;
		mavlink_item.param1 = action;
		mavlink_item.param2 = fallback;
		return _fence_instance->parse_mavlink_mission_item(&mavlink_item, &item);
	}

	static Mavlink *_mavlink;
	static MavlinkMissionManager *_fence_instance;
	MavlinkMissionManager *_instance_a{nullptr};
	MavlinkMissionManager *_instance_b{nullptr};
};

Mavlink *MavlinkMissionManagerTest::_mavlink = nullptr;
MavlinkMissionManager *MavlinkMissionManagerTest::_fence_instance = nullptr;

TEST_F(MavlinkMissionManagerTest, ConcurrentCheckDoesNotRollBackStoredMission)
{
	// GIVEN: instance B checks for mission changes continuously on its own
	// thread, like a second Mavlink receiver
	std::atomic<bool> done{false};
	std::thread instance_b_receiver([&]() {
		while (!done.load()) {
			_instance_b->check_active_mission();
		}
	});

	// WHEN: instance A stores a sequence of new uploads
	static constexpr uint32_t UPLOADS = 20000;
	uint32_t rollbacks = 0;

	for (uint32_t mission_id = 1; mission_id <= UPLOADS; mission_id++) {
		storeMission(*_instance_a, mission_id, 1);

		// THEN: instance B never rolls the shared state back to an older upload.
		// Only instance A stores missions, so anything but the latest upload is
		// an outdated value that B adopted.
		if (sharedMissionId() != mission_id) {
			rollbacks++;
		}
	}

	done.store(true);
	instance_b_receiver.join();

	EXPECT_EQ(rollbacks, 0u);
	EXPECT_EQ(sharedMissionId(), UPLOADS);
}

TEST_F(MavlinkMissionManagerTest, MissionPublishedByAnotherModuleIsAdopted)
{
	// GIVEN: the shared state holds the old mission
	ASSERT_EQ(sharedMissionId(), OLD_MISSION_ID);

	// WHEN: another module (e.g. navigator) publishes a different mission
	uORB::Publication<mission_s> mission_pub{ORB_ID(mission)};
	mission_pub.publish(missionMessage(NEW_MISSION_ID, 1));
	_instance_b->check_active_mission();

	// THEN: it is adopted
	EXPECT_EQ(sharedMissionId(), NEW_MISSION_ID);
	EXPECT_EQ(sharedMissionCount(), 1);
}

// The tests share one instance: a new one waits 1 s for dataman, which does not run here.
class MavlinkMissionFenceUploadTest : public MavlinkMissionManagerTest
{
protected:
	static void SetUpTestSuite()
	{
		MavlinkMissionManagerTest::SetUpTestSuite();
		_fence_instance = new MavlinkMissionManager(*_mavlink);
	}

	static void TearDownTestSuite()
	{
		delete _fence_instance;
		_fence_instance = nullptr;
		MavlinkMissionManagerTest::TearDownTestSuite();
	}

	// No per-test instances.
	void SetUp() override {}
	void TearDown() override {}
};

TEST_F(MavlinkMissionFenceUploadTest, AcceptsCirclesReturnPointAndPolygons)
{
	// GIVEN: an upload of two circles, a return point and two triangles, the second one ending the upload
	startFenceUpload(9);

	// THEN: every item is accepted
	EXPECT_EQ(checkFenceItem(NAV_CMD_FENCE_CIRCLE_INCLUSION, 0), MAV_MISSION_ACCEPTED);
	EXPECT_EQ(checkFenceItem(NAV_CMD_FENCE_CIRCLE_EXCLUSION, 1), MAV_MISSION_ACCEPTED);
	EXPECT_EQ(checkFenceItem(NAV_CMD_FENCE_RETURN_POINT, 2), MAV_MISSION_ACCEPTED);

	for (uint16_t seq = 3; seq < 6; seq++) {
		EXPECT_EQ(checkFenceItem(NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION, seq, 3), MAV_MISSION_ACCEPTED);
	}

	for (uint16_t seq = 6; seq < 9; seq++) {
		EXPECT_EQ(checkFenceItem(NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION, seq, 3), MAV_MISSION_ACCEPTED);
	}
}

TEST_F(MavlinkMissionFenceUploadTest, RejectsMissionItems)
{
	// GIVEN: an upload of one item
	startFenceUpload(1);

	// THEN: a waypoint is rejected
	EXPECT_EQ(checkFenceItem(NAV_CMD_WAYPOINT, 0), MAV_MISSION_UNSUPPORTED);
}

TEST_F(MavlinkMissionFenceUploadTest, RejectsVertexOfAnotherPolygonType)
{
	// GIVEN: an upload that starts with an inclusion triangle
	startFenceUpload(3);
	ASSERT_EQ(checkFenceItem(NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION, 0, 3), MAV_MISSION_ACCEPTED);

	// THEN: an exclusion vertex before the triangle ends is rejected
	EXPECT_EQ(checkFenceItem(NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION, 1, 3), MAV_MISSION_INVALID);
}

TEST_F(MavlinkMissionFenceUploadTest, RejectsCircleInsideAPolygon)
{
	// GIVEN: an upload that starts with a triangle
	startFenceUpload(3);
	ASSERT_EQ(checkFenceItem(NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION, 0, 3), MAV_MISSION_ACCEPTED);

	// THEN: a circle before the triangle ends is rejected
	EXPECT_EQ(checkFenceItem(NAV_CMD_FENCE_CIRCLE_INCLUSION, 1), MAV_MISSION_INVALID);
}

TEST_F(MavlinkMissionFenceUploadTest, RejectsVertexWithAnotherVertexCount)
{
	// GIVEN: an upload of 5 items that starts with a triangle
	startFenceUpload(5);
	ASSERT_EQ(checkFenceItem(NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION, 0, 3), MAV_MISSION_ACCEPTED);

	// THEN: a vertex that says 4 vertices before the triangle ends is rejected
	EXPECT_EQ(checkFenceItem(NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION, 1, 4), MAV_MISSION_INVALID_PARAM1);
}

TEST_F(MavlinkMissionFenceUploadTest, RejectsPolygonLongerThanTheRestOfTheUpload)
{
	// GIVEN: an upload of 3 items that starts with a circle
	startFenceUpload(3);
	ASSERT_EQ(checkFenceItem(NAV_CMD_FENCE_CIRCLE_INCLUSION, 0), MAV_MISSION_ACCEPTED);

	// THEN: a triangle that starts at the second item is rejected
	EXPECT_EQ(checkFenceItem(NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION, 1, 3), MAV_MISSION_INVALID_PARAM1);
}

TEST_F(MavlinkMissionFenceUploadTest, AcceptsActionItemBeforeItsArea)
{
	// GIVEN: an upload of an action item and a triangle, then an action item and a circle ending the upload
	startFenceUpload(6);

	// THEN: every item is accepted
	EXPECT_EQ(checkFenceItem(NAV_CMD_SET_FENCE_ACTION, 0), MAV_MISSION_ACCEPTED);

	for (uint16_t seq = 1; seq < 4; seq++) {
		EXPECT_EQ(checkFenceItem(NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION, seq, 3), MAV_MISSION_ACCEPTED);
	}

	EXPECT_EQ(checkFenceItem(NAV_CMD_SET_FENCE_ACTION, 4), MAV_MISSION_ACCEPTED);
	EXPECT_EQ(checkFenceItem(NAV_CMD_FENCE_CIRCLE_INCLUSION, 5), MAV_MISSION_ACCEPTED);
}

TEST_F(MavlinkMissionFenceUploadTest, RejectsActionItemFollowedByAnotherItem)
{
	const uint16_t next_commands[] = {NAV_CMD_FENCE_RETURN_POINT, NAV_CMD_SET_FENCE_ACTION};

	for (const uint16_t nav_cmd : next_commands) {
		// GIVEN: an upload that starts with an action item
		startFenceUpload(3);
		ASSERT_EQ(checkFenceItem(NAV_CMD_SET_FENCE_ACTION, 0), MAV_MISSION_ACCEPTED);

		// THEN: a return point or another action item after it is rejected
		EXPECT_EQ(checkFenceItem(nav_cmd, 1), MAV_MISSION_ERROR) << nav_cmd;
	}
}

TEST_F(MavlinkMissionFenceUploadTest, RejectsActionItemAtTheEnd)
{
	// GIVEN: an upload of a circle and one more item
	startFenceUpload(2);
	ASSERT_EQ(checkFenceItem(NAV_CMD_FENCE_CIRCLE_INCLUSION, 0), MAV_MISSION_ACCEPTED);

	// THEN: an action item as the last item is rejected
	EXPECT_EQ(checkFenceItem(NAV_CMD_SET_FENCE_ACTION, 1), MAV_MISSION_ERROR);
}

TEST_F(MavlinkMissionFenceUploadTest, RejectsActionItemInsideAPolygon)
{
	// GIVEN: an upload that starts with a triangle
	startFenceUpload(3);
	ASSERT_EQ(checkFenceItem(NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION, 0, 3), MAV_MISSION_ACCEPTED);

	// THEN: an action item before the triangle ends is rejected
	EXPECT_EQ(checkFenceItem(NAV_CMD_SET_FENCE_ACTION, 1), MAV_MISSION_INVALID);
}

TEST_F(MavlinkMissionFenceUploadTest, AcceptsActionItemOnlyInMavlinkDevBuilds)
{
	// GIVEN: fence action items for the contingency geofence, without and with a fallback action
	static constexpr float kContingencyAction = 9.f; // MAV_FENCE_ACTION_CONTINGENCY
	static constexpr float kNoFallback = 0.f; // MAV_FENCE_ACTION_DEFAULT
	static constexpr float kHoldFallback = 2.f; // MAV_FENCE_ACTION_HOLD
	mission_item_s item{};

	// THEN: only builds with the MAVLink development dialect accept it, as the command is WIP, and only with the
	// contingency geofence (navigator path checks)
#if PX4_MAVLINK_DEV && defined(CONFIG_NAVIGATOR_GEOFENCE_PATH_CHECKS)
	static constexpr bool kAccepted = true;
#else
	static constexpr bool kAccepted = false;
#endif
	EXPECT_EQ(parseFenceActionItem(kContingencyAction, kNoFallback, item),
		  kAccepted ? MAV_MISSION_ACCEPTED : MAV_MISSION_UNSUPPORTED);

	// AND: these builds reject a fallback action, while the others reject the command itself
	EXPECT_EQ(parseFenceActionItem(kContingencyAction, kHoldFallback, item),
		  kAccepted ? MAV_MISSION_INVALID_PARAM2 : MAV_MISSION_UNSUPPORTED);
}

TEST_F(MavlinkMissionFenceUploadTest, RejectsCircleWithoutRadiusAboveZero)
{
	const uint16_t circle_commands[] = {NAV_CMD_FENCE_CIRCLE_INCLUSION, NAV_CMD_FENCE_CIRCLE_EXCLUSION};

	for (const uint16_t nav_cmd : circle_commands) {
		// GIVEN: an upload of one circle
		startFenceUpload(1);

		// THEN: a radius of 0, below 0, NaN or infinite is rejected, and a small radius above 0 is accepted
		for (const float radius : {0.f, -1.f, NAN, INFINITY}) {
			EXPECT_EQ(checkFenceItem(nav_cmd, 0, 0, 0.0, 0.0, radius), MAV_MISSION_INVALID_PARAM1) << nav_cmd << " " << radius;
		}

		EXPECT_EQ(checkFenceItem(nav_cmd, 0, 0, 0.0, 0.0, 0.1f), MAV_MISSION_ACCEPTED) << nav_cmd;
	}
}

TEST_F(MavlinkMissionFenceUploadTest, RejectsVertexOrCircleCenterOutsideTheLatLonRange)
{
	const uint16_t area_commands[] = {
		NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION, NAV_CMD_FENCE_POLYGON_VERTEX_EXCLUSION,
		NAV_CMD_FENCE_CIRCLE_INCLUSION, NAV_CMD_FENCE_CIRCLE_EXCLUSION
	};

	for (const uint16_t nav_cmd : area_commands) {
		// GIVEN: an upload of a triangle or a circle, and its first item at `lat`, `lon`
		const auto check_first_item_at = [nav_cmd](double lat, double lon) {
			startFenceUpload(3);
			return checkFenceItem(nav_cmd, 0, 3, lat, lon);
		};

		// THEN: the limits of the range are accepted
		EXPECT_EQ(check_first_item_at(90.0, 180.0), MAV_MISSION_ACCEPTED) << nav_cmd;
		EXPECT_EQ(check_first_item_at(-90.0, -180.0), MAV_MISSION_ACCEPTED) << nav_cmd;

		// THEN: 1e-7 degrees past a limit is rejected
		EXPECT_EQ(check_first_item_at(90.0000001, 0.0), MAV_MISSION_INVALID_PARAM5_X) << nav_cmd;
		EXPECT_EQ(check_first_item_at(-90.0000001, 0.0), MAV_MISSION_INVALID_PARAM5_X) << nav_cmd;
		EXPECT_EQ(check_first_item_at(0.0, 180.0000001), MAV_MISSION_INVALID_PARAM6_Y) << nav_cmd;
		EXPECT_EQ(check_first_item_at(0.0, -180.0000001), MAV_MISSION_INVALID_PARAM6_Y) << nav_cmd;
	}
}

TEST_F(MavlinkMissionFenceUploadTest, RejectsLaterVertexOutsideTheLatLonRange)
{
	// GIVEN: an upload that starts with a vertex of a triangle
	startFenceUpload(3);
	ASSERT_EQ(checkFenceItem(NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION, 0, 3), MAV_MISSION_ACCEPTED);

	// THEN: its second vertex past the longitude range is rejected
	EXPECT_EQ(checkFenceItem(NAV_CMD_FENCE_POLYGON_VERTEX_INCLUSION, 1, 3, 0.0, 180.0000001), MAV_MISSION_INVALID_PARAM6_Y);
}

TEST_F(MavlinkMissionFenceUploadTest, VertexCountInRangeIsRounded)
{
	mission_item_s item{};

	// THEN: the smallest and the largest count are accepted: 3 vertices and the size of the fence storage
	ASSERT_EQ(parseFenceVertex(2.5f, item), MAV_MISSION_ACCEPTED);
	EXPECT_EQ(item.vertex_count, 3);

	ASSERT_EQ(parseFenceVertex(static_cast<float>(DM_KEY_FENCE_POINTS_MAX) + 0.4f, item), MAV_MISSION_ACCEPTED);
	EXPECT_EQ(item.vertex_count, DM_KEY_FENCE_POINTS_MAX);
}

TEST_F(MavlinkMissionFenceUploadTest, VertexCountOutOfRangeIsRejected)
{
	mission_item_s item{};

	// THEN: a count below 3 or above the size of the fence storage after rounding is rejected, and so is NaN
	for (const float vertex_count : {2.4f, static_cast<float>(DM_KEY_FENCE_POINTS_MAX) + 0.5f, NAN}) {
		EXPECT_EQ(parseFenceVertex(vertex_count, item), MAV_MISSION_INVALID_PARAM1) << vertex_count;
	}
}

TEST_F(MavlinkMissionManagerTest, TransferGuardHasSingleOwner)
{
	// GIVEN: instance A owns the transfer guard
	ASSERT_TRUE(tryClaim(*_instance_a));

	// THEN: instance B cannot claim it
	EXPECT_FALSE(tryClaim(*_instance_b));

	// AND: a release from the non-owner must not clear A's claim
	release(*_instance_b);
	EXPECT_EQ(transferOwner(), _instance_a);
	EXPECT_FALSE(tryClaim(*_instance_b));
}

TEST_F(MavlinkMissionManagerTest, TimeoutOnOtherInstanceDoesNotClearOwner)
{
	// GIVEN: instance A owns the transfer guard
	ASSERT_TRUE(tryClaim(*_instance_a));

	// AND: instance B has a timed-out transfer of its own
	markTimedOut(*_instance_b);

	// WHEN: B runs its timeout check
	EXPECT_TRUE(checkTimeout(*_instance_b));

	// THEN: B's timeout only clears B, never A's claim
	EXPECT_EQ(transferOwner(), _instance_a);
	EXPECT_FALSE(tryClaim(*_instance_b));
}

TEST_F(MavlinkMissionManagerTest, DownloadTimeoutOnOtherInstanceDoesNotClearOwner)
{
	// GIVEN: instance A owns the transfer guard (an upload in progress)
	ASSERT_TRUE(tryClaim(*_instance_a));

	// AND: instance B is in a download (SENDLIST), which is the reported trigger
	markTimedOutInState(*_instance_b, MAVLINK_WPM_STATE_SENDLIST);

	// WHEN: B's download times out
	EXPECT_TRUE(checkTimeout(*_instance_b));

	// THEN: B's timeout must not clear A's guard
	EXPECT_EQ(transferOwner(), _instance_a);
	EXPECT_FALSE(tryClaim(*_instance_b));
}

TEST_F(MavlinkMissionManagerTest, OwnerTimeoutReleasesGuard)
{
	// GIVEN: instance A owns the transfer guard
	ASSERT_TRUE(tryClaim(*_instance_a));

	// WHEN: A itself times out
	markTimedOut(*_instance_a);
	EXPECT_TRUE(checkTimeout(*_instance_a));

	// THEN: the guard is released and another instance can claim it
	EXPECT_EQ(transferOwner(), nullptr);
	EXPECT_TRUE(tryClaim(*_instance_b));
}

TEST_F(MavlinkMissionManagerTest, IridiumTimeoutToleratesSatcomRoundTrip)
{
	// Iridium SBD round trips are documented at 10-15 s, longer than the
	// default protocol timeout. A 20 s gap must not abort an Iridium upload.
	const uint64_t now = hrt_absolute_time();

	EXPECT_TRUE(transferTimedOut(MAVLINK_WPM_STATE_GETLIST, now - 20000000,
				     mission_protocol_timeout_us(false)));
	EXPECT_FALSE(transferTimedOut(MAVLINK_WPM_STATE_GETLIST, now - 20000000,
				      mission_protocol_timeout_us(true)));

	// Guard the Iridium bound itself: just inside must survive, just outside must abort.
	EXPECT_FALSE(transferTimedOut(MAVLINK_WPM_STATE_GETLIST, now - 179000000,
				      mission_protocol_timeout_us(true)));
	EXPECT_TRUE(transferTimedOut(MAVLINK_WPM_STATE_GETLIST, now - 181000000,
				     mission_protocol_timeout_us(true)));
}

TEST_F(MavlinkMissionManagerTest, GuardCanBeClaimedAfterOwnerCleanup)
{
	// GIVEN: instance A owns the transfer guard
	ASSERT_TRUE(tryClaim(*_instance_a));

	// WHEN: A's teardown cleanup releases it
	release(*_instance_a);

	// THEN: instance B can claim it
	EXPECT_EQ(transferOwner(), nullptr);
	EXPECT_TRUE(tryClaim(*_instance_b));
}
