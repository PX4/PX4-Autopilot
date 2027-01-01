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

#pragma once

#include "navigator_mode.h"
#include <uORB/Subscription.hpp>
#include <uORB/topics/mission.h>

class RtlBase;
class RtlMissionSafePointFollow;

/** Follow the mission to Home or its landing, independently of the configured emergency Return. */
class MissionReturn : public NavigatorMode
{
public:
	explicit MissionReturn(Navigator *navigator);
	~MissionReturn() override;

	void initialize() override {}
	void on_inactive() override;
	void on_activation() override;
	void on_active() override;
	void on_inactivation() override;

	bool isLanding() const;

private:
	friend class MissionBaseTestNavigator;

	RtlBase *createExecutor(const mission_s &mission);
	void reportGoal() const;

	uORB::SubscriptionData<mission_s> _mission_sub{ORB_ID(mission)};
	RtlBase *_executor{nullptr};
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	RtlMissionSafePointFollow *_route_follower {nullptr}; ///< Alias of _executor when following a cached route
#endif
	// Without a route cache, resume from the item ahead on the outbound mission.
	int32_t _flown_mission_index{-1};
	bool _reverse{false};
};
