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

#include "mission_return.h"
#include "navigator.h"
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
#include "rtl_mission_safe_point_follow.h"
#endif

MissionReturn::MissionReturn(Navigator *navigator) :
	NavigatorMode(navigator, vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION_RETURN)
{
}

MissionReturn::~MissionReturn()
{
	delete _executor;
}

bool MissionReturn::isLanding() const
{
	return _executor && _executor->isLanding();
}

void MissionReturn::on_inactive()
{
	switch (_navigator->get_vstatus()->nav_state) {
	case vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION:
		_mission_sub.update();
		_flown_mission_index = _mission_sub.get().current_seq;
		break;

	case vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER:
	case vehicle_status_s::NAVIGATION_STATE_AUTO_LAND:
	case vehicle_status_s::NAVIGATION_STATE_DESCEND:
		// A pause or a short loss of position keeps the vehicle on the same leg.
		break;

	default:
		_flown_mission_index = -1;
		break;
	}
}

RtlBase *MissionReturn::createExecutor(const mission_s &mission)
{
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

	if (RtlMissionSafePointFollow::supportsVehicle(*_navigator->get_vstatus())) {
		_route_follower = new RtlMissionSafePointFollow(_navigator, getNavigatorStateId());
		return _route_follower;
	}

#endif

	_reverse = !(_navigator->missionReturnConsidersLanding() && mission.land_start_index >= 0 && mission.land_index >= 0
		     && RtlBase::landingIsCloser(mission));

	if (_reverse) {
		return new RtlMissionFastReverse(_navigator, mission, getNavigatorStateId());
	}

	return new RtlMissionFast(_navigator, mission, getNavigatorStateId());
}

void MissionReturn::on_activation()
{
	// A re-upload of the same mission keeps its checksum but changes the Dataman slot.
	const uint32_t flown_mission_id = _mission_sub.get().mission_id;
	const uint8_t flown_slot = _mission_sub.get().mission_dataman_id;
	_mission_sub.update();
	_navigator->reset_cruising_speed();
	_navigator->activate_set_gimbal_neutral_timer(hrt_absolute_time());

	_executor = createExecutor(_mission_sub.get());

	if (!_executor) {
		events::send(events::ID("mission_return_executor_failed"), {events::Log::Critical, events::LogInternal::Error},
			     "Mission Return: out of memory, holding");
		_navigator->abort_front_transition();
		_navigator->hold_current_position();
		return;
	}

	_executor->initialize();

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

	if (_route_follower) {
		_route_follower->planRoute(_mission_sub.get());

	} else
#endif
	{
		const bool same_slot = flown_slot == _mission_sub.get().mission_dataman_id;
		_executor->prepareWaypoints(same_slot ? _flown_mission_index : -1, flown_mission_id);
	}

	reportGoal();
	_executor->run(true);
}

void MissionReturn::on_active()
{
	_mission_sub.update();

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

	if (_route_follower && _route_follower->updateRoute(_mission_sub.get())) {
		reportGoal();
	}

#endif

	if (_executor) {
		_executor->run(true);
	}
}

void MissionReturn::on_inactivation()
{
	if (_executor) {
		// The target on a reverse leg is one item before the outbound target.
		_mission_sub.update();
		_flown_mission_index = _mission_sub.get().current_seq + (_reverse ? 1 : 0);

		_executor->run(false);
		delete _executor;
		_executor = nullptr;
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
		_route_follower = nullptr;
#endif
	}
}

void MissionReturn::reportGoal() const
{
	if (_navigator->get_land_detected()->landed) {
		return;
	}

	bool to_mission_landing = !_reverse;

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0

	if (_route_follower) {
		if (!_route_follower->plan().valid()) {
			// Reported once a route is found.
			return;
		}

		to_mission_landing = _route_follower->plan().goal_type == mission_route::GoalType::kMissionLand;
	}

#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	if (to_mission_landing) {
		mavlink_log_info(_navigator->get_mavlink_log_pub(), "Mission Return: flying to the mission landing\t");
		events::send(events::ID("rtl_mission_return_to_landing"), events::Log::Info,
			     "Mission Return: flying to the mission landing");

	} else {
		mavlink_log_info(_navigator->get_mavlink_log_pub(), "Mission Return: flying to Home\t");
		events::send(events::ID("rtl_mission_return_to_home"), events::Log::Info, "Mission Return: flying to Home");
	}
}
