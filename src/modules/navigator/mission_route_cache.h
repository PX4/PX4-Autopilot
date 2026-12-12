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
 * @file mission_route_cache.h
 *
 * Navigator-owned mission-route cache.
 *
 * @author Jonas Perolini <jonspero@me.com>
 */

#pragma once

#include <drivers/drv_hrt.h>
#include <dataman_client/DatamanClient.hpp>
#include <uORB/topics/mission.h>

#include "full_mission_cache.h"
#include "navigation.h"
#include "mission_route_provider.h"

class MissionRouteCache : public mission_route::Provider
{
public:
	// Planner/provider reads are cache-only and must not block on dataman.
	static constexpr hrt_abstime kCacheOnlyLoadWait{0};
	static constexpr int32_t kMaxFullMissionCacheSize{FullMissionCache::kMaxMissionCacheSize};
	static constexpr uint32_t kInitialSafePointCacheSize{0};
	static constexpr uint32_t kInitialLandItemCacheSize{1};

	// The optional mavlink log advert (Navigator's) reports a mission exceeding the cache.
	explicit MissionRouteCache(orb_advert_t *mavlink_log_pub = nullptr);
	~MissionRouteCache();
	MissionRouteCache(const MissionRouteCache &) = delete;
	MissionRouteCache &operator=(const MissionRouteCache &) = delete;

	/** @brief Advance the cache state machines for the published mission. */
	void update(const mission_s &mission);

	/** Full-mission Dataman response subscription while an async read is pending. */
	orb_sub_t fullMissionResponseSubscription() const
	{
		return _full_mission_cache.responseSubscription();
	}

	bool missionItemsReady(const mission_s &mission) const;
	bool safePointsReady() const { return _safe_point.ready; }
	uint32_t safePointsId() const { return _safe_point.source_id; }
	bool missionLandItemReady() const { return _mission_land.ready; }
	bool missionLandItemUpdatePending() const { return _mission_land.index >= 0 && !_mission_land.ready; }
	/** True after queuing, reading, or validating the current mission land item failed. */
	bool missionLandItemAttemptFailed() const { return _mission_land.retry.retry_count > 0; }

	/**
	 * Item count of the complete, validated mission. Zero both while a replacement is
	 * pending and for a ready empty mission. These reads carry no mission identity:
	 * check missionItemsReady() first.
	 */
	int missionCount() const override;
	/** Points into the cache: the item may change at the next update() or syncMissionItem(). */
	const mission_item_s *missionItem(int index) const override;

	/**
	 * Returns the item count of the complete, validated safe-point generation.
	 * Returns zero while a replacement is pending (check safePointsReady()) and for a ready empty set.
	 */
	int safePointCount() const override;
	bool loadSafePointItem(int index, mission_item_s &safe_point_item) const override;

#if CONFIG_NAVIGATOR_RALLY_PROJECTION_CACHE
	uint64_t rallyProjectionGeneration() const override { return _rally_projection_generation; }
#endif

	/**
	 * @brief Load the mission item referenced by the active mission's published land_index.
	 *
	 * This lookup is cache-only and never waits for Dataman. While the asynchronous load or a source replacement is
	 * pending, it returns false and leaves both output parameters unchanged.
	 */
	bool getMissionLandItem(int32_t &index, mission_item_s &land_item) const;

	bool loadMissionItem(const mission_s &mission, int32_t index, mission_item_s &mission_item) const;

	/**
	 * @brief Apply a successful Dataman write to the cached mission data.
	 *
	 * Call this from Navigator's serialized task after every successful active-mission write.
	 * Loaded items are not re-read.
	 * Each write invalidates cached rally projections, including changes to DO_JUMP counters.
	 * The landing item is unaffected by these counter updates.
	 */
	void syncMissionItem(const mission_s &mission, int32_t index, const mission_item_s &mission_item);

private:
	friend class MissionRouteCacheTestPeer;

	enum class SafePointDatamanState {
		kUpdateRequestWait,
		kRead,
		kReadWait,
		kLoad,
		kError
	};

	struct MissionLandState {
		uint32_t mission_id{0};
		uint8_t dataman_id{DM_KEY_WAYPOINTS_OFFBOARD_0};
		int32_t index{-1}; ///< Loads until ready, except while a retry is scheduled.
		int32_t count{0}; ///< Published mission.count the index was validated against.
		bool ready{false};
		mission_route::CacheRetryBackoff retry{};
	};

	struct SafePointState {
		SafePointDatamanState dataman_state{SafePointDatamanState::kUpdateRequestWait};
		mission_stats_entry_s read_stats{};   ///< Async DM_KEY_SAFE_POINTS_STATE read; describes the RAM cache while ready.
		uint32_t source_id{0};                ///< Active mission.safe_points_id being tracked.
		uint8_t source_dataman_id{DM_KEY_SAFE_POINTS_0}; ///< Active mission.safepoint_dataman_id being tracked.
		bool ready{false};
		mission_route::CacheRetryBackoff retry{};
	};

	void updateMissionLandItemCache(const mission_s &mission);
	bool missionLandMatchesCache(const mission_s &mission) const;
	bool queueMissionLandItem();
	void updateSafePointCache(const mission_s &mission);
	bool missionLandItemCacheFullyLoaded() const;
	bool safePointCacheFullyLoaded() const;
	void resetSafePointCacheState();

	// Navigator accesses MissionRouteCache from one serialized task loop.
	FullMissionCache _full_mission_cache;
	mutable DatamanCache _dataman_cache_safepoint {"navigator_dm_cache_route_safepoint", kInitialSafePointCacheSize};
	mutable DatamanCache _dataman_cache_land_item{"navigator_dm_cache_route_land", kInitialLandItemCacheSize};
	DatamanClient &_dataman_client_safepoint = _dataman_cache_safepoint.client();

	MissionLandState _mission_land {};
	SafePointState _safe_point{};
#if CONFIG_NAVIGATOR_RALLY_PROJECTION_CACHE
	uint64_t _rally_projection_generation {0};
#endif
};
