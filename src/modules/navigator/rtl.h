/***************************************************************************
 *
 *   Copyright (c) 2013-2020 PX4 Development Team. All rights reserved.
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
 * @file rtl.h
 *
 * Helper class for Return
 *
 * @author Julian Oes <julian@oes.ch>
 * @author Anton Babushkin <anton.babushkin@me.com>
 */

#pragma once

#include <px4_platform_common/module_params.h>

#include "navigator_mode.h"
#include "navigation.h"
#include "rtl_base.h"
#include "rtl_direct.h"
#include "rtl_direct_mission_land.h"
#include "rtl_mission_fast.h"
#include "rtl_mission_fast_reverse.h"

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/SubscriptionMultiArray.hpp>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/home_position.h>
#include <uORB/topics/mission.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/rtl_status.h>
#include <uORB/topics/rtl_time_estimate.h>

class Navigator;
class MissionRouteCache;
class RTLTestPeer;
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
class RtlMissionSafePointFollow;
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

class RTL : public NavigatorMode, public ModuleParams
{
public:
	RTL(Navigator *navigator);

	~RTL() { delete _rtl_mission_type_handle; }

	enum class RtlType {
		NONE = rtl_status_s::RTL_STATUS_TYPE_NONE,
		RTL_DIRECT = rtl_status_s::RTL_STATUS_TYPE_DIRECT_SAFE_POINT,
		RTL_DIRECT_MISSION_LAND = rtl_status_s::RTL_STATUS_TYPE_DIRECT_MISSION_LAND,
		RTL_MISSION_FAST = rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION,
		RTL_MISSION_FAST_REVERSE = rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_REVERSE,
		RTL_MISSION_SAFE_POINT_FOLLOW = rtl_status_s::RTL_STATUS_TYPE_FOLLOW_MISSION_SAFE_POINT,
	};

	void on_inactive() override;
	void on_inactivation() override;
	void on_activation() override;
	void on_active() override;

	void initialize() override {};

	bool isLanding();

private:
	friend class RTLTestPeer;

	enum class DestinationType {
		DESTINATION_TYPE_HOME,
		DESTINATION_TYPE_MISSION_LAND,
		DESTINATION_TYPE_SAFE_POINT,
		DESTINATION_TYPE_CURRENT_POSITION
	};

	/**
	 * @brief Check mission landing validity
	 * @return true if mission has a land start, a land and is valid
	 */
	bool hasMissionLandStart() const;
	bool hasValidMission() const;

	/**
	 * @brief Check whether there are more waypoints between current waypoint
	 *        and the takeoff location than the end/land location.
	 * @return true if the reverse is more items away.
	 */
	bool reverseIsFurther() const;

	static constexpr hrt_abstime RTL_REPLAN_INTERVAL{2_s};

	/** rtl_status.safe_point_index if no rally point was chosen */
	static constexpr uint8_t RTL_STATUS_NO_SAFE_POINT{UINT8_MAX};
	static_assert(DM_KEY_SAFE_POINTS_MAX < RTL_STATUS_NO_SAFE_POINT,
		      "rtl_status.safe_point_index must represent every configured safe-point slot");

	/** Where Return goes and which executor flies there. */
	struct ReturnSelection {
		RtlType executor{RtlType::RTL_DIRECT};
		DestinationType destination_type{DestinationType::DESTINATION_TYPE_HOME};
		PositionYawSetpoint destination{};
		uint8_t safe_point_index{RTL_STATUS_NO_SAFE_POINT};
		bool home_has_land_approach{false}; ///< Home has a VTOL land approach, for the types that look
		bool rally_point_has_land_approach{false}; ///< A rally point searched for this selection has one
		float fallback_safe_time_estimate{NAN}; ///< [s] Safe return time to an available fallback, or NAN
	};

	/** Selects the destination of the current RTL_TYPE, then applies it. */
	void setRtlTypeAndDestination();

	/** Starts at Home, then lets the policy of Mission Return or of the current RTL_TYPE change the selection. */
	ReturnSelection selectReturn();
	/** Mission Return: along the mission path, whatever RTL_TYPE is. MIS_RTN_GOAL sets where it ends. */
	void selectMissionReturn(ReturnSelection &selection);
	/** RTL_TYPE 0, 1 and 3: the closest allowed of Home, the mission landing and the rally points. */
	void selectClosest(int32_t rtl_type, ReturnSelection &selection);
	/** RTL_TYPE 2 and 4: follow the mission, or go to Home without a valid mission. */
	void selectMissionPath(int32_t rtl_type, ReturnSelection &selection) const;
	/** RTL_TYPE 5: the closest rally point, or the current position. */
	void selectSafePoint(ReturnSelection &selection) const;

	/** Home altitude for items relative to it, or NaN without a Home altitude, which skips them. */
	float homeAltitudeForRelativeItems() const;
	/** RTL_TYPE 6: Home if the battery reaches it, else the closest rally point. */
	void selectHomeIfReachable(ReturnSelection &selection);

	/** Creates and configures the executor, updates the avoidance planner and publishes rtl_status. */
	void applyReturn(const ReturnSelection &selection);

	/** Publishes rtl_status, with the rally point state from the route cache. */
	void publishStatus(uint8_t rtl_type, uint8_t safe_point_index, bool has_vtol_approach);

	PositionYawSetpoint homeDestination() const;

	/** Estimates a direct Return to the destination */
	rtl_time_estimate_s estimateDirectReturn(const PositionYawSetpoint &destination, bool follow_avoidance_path = true);

	/** The VTOL land approach of the destination, or the destination itself. */
	loiter_point_s landingLoiter(const PositionYawSetpoint &destination) const;

	/**
	 * @brief Publish the remaining time estimate to go to the Return landing point.
	 *
	 * While inactive, RTL_TYPE 6 also reports the lower estimate of Home and its rally point.
	 */
	void publishRemainingTimeEstimate(float fallback_safe_time_estimate);

	/**
	 * @brief Find the closest rally point within min_dist
	 *
	 * @param[in] skip_near_home ignore rally points within 10 m of Home
	 * @param[out] has_land_approach a rally point looked at has a VTOL land approach
	 */
	PositionYawSetpoint findClosestSafePoint(float min_dist, bool skip_near_home, uint8_t &safe_point_index,
			bool &has_land_approach) const;

	/**
	 * @brief Smallest remaining time [s] of the connected batteries, NAN if none reports one.
	 */
	float worstBatteryTimeRemaining();

	/**
	 * @brief Set the position of the land start marker in the planned mission as destination.
	 *
	 */
	void setLandPosAsDestination(PositionYawSetpoint &rtl_position, mission_item_s &land_mission_item) const;

	/**
	 * @brief calculate return altitude from return altitude parameter, current altitude and cone angle
	 *
	 * @param[in] rtl_position landing position of the rtl
	 *
	 * @return return altitude
	 */
	float computeReturnAltitude(const PositionYawSetpoint &rtl_position) const;

	/**
	 * @brief initialize Return mission type
	 *
	 * @return false if the executor could not be allocated
	 */
	bool initRtlMissionType(RtlType new_rtl_type);

	/** Runs the selected executor active, then the other one inactive. */
	void runExecutors();

	/** Tells the operator where Mission Return ends. */
	void reportMissionReturnGoal();

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	/** RTL_TYPE 7 and Mission Return follow the route on a multicopter with the mission route cache. */
	bool canFollowRoute() const;
	void selectRoute(ReturnSelection &selection);

	/**
	 * RTL_TYPE 7, while Return flies: replan at once after a mission, rally point or fence upload or a new Home.
	 * Without a route, also retry every 2 s.
	 */
	void updateRoute();

	/** Publish rtl_status for the route: its rally point, or RTL_STATUS_TYPE_NONE without a route. */
	void publishRouteStatus();
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	/**
	 * @brief Update parameters
	 *
	 */
	void parameters_update();

	/**
	 * @brief Return the wind-selected VTOL approach for destination, or an invalid loiter if none exists.
	 */
	loiter_point_s selectLandingApproach(const PositionYawSetpoint &destination) const;

	hrt_abstime _destination_check_time{0};
	bool _mission_return{false}; ///< the active Return is a Mission Return
	int32_t _flown_mission_index{-1}; ///< the item ahead on the mission path, kept during a pause, or -1
	uint32_t _flown_mission_id{0}; ///< the mission of this item, an upload can replace it during the pause

	RtlBase *_rtl_mission_type_handle{nullptr};
	RtlType _rtl_type{RtlType::RTL_DIRECT};
	RtlType _init_failure_reported{RtlType::NONE}; ///< Logged failing executor type, reset by a successful init or activation.
	uint32_t _mission_land_failure_mission_id{0};
	uint16_t _mission_land_failure_count{0};
	int32_t _mission_land_failure_index{-1};
	uint8_t _mission_land_failure_dataman_id{DM_KEY_WAYPOINTS_OFFBOARD_0};
	bool _mission_land_failure_reported{false};

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	bool _route_hold_reported {false}; ///< the hold without a route was reported: report the route once it is found
	RtlMissionSafePointFollow *_route_follower{nullptr}; ///< _rtl_mission_type_handle as the route follower, null for other types
	hrt_abstime _route_retry_start{0}; ///< start of the 2 s retry interval while Return holds without a route
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	RtlDirect _rtl_direct;

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::RTL_TYPE>)          _param_rtl_type,
		(ParamInt<px4::params::RTL_CONE_ANG>)      _param_rtl_cone_ang,
		(ParamFloat<px4::params::RTL_RETURN_ALT>)  _param_rtl_return_alt,
		(ParamFloat<px4::params::RTL_MIN_DIST>)    _param_rtl_min_dist,
		(ParamFloat<px4::params::NAV_ACC_RAD>)     _param_nav_acc_rad,
		(ParamInt<px4::params::RTL_APPR_FORCE>)    _param_rtl_appr_force
	)

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};

	uORB::SubscriptionData<vehicle_global_position_s> _global_pos_sub{ORB_ID(vehicle_global_position)};	/**< global position subscription */
	uORB::SubscriptionData<vehicle_status_s> _vehicle_status_sub{ORB_ID(vehicle_status)};	/**< vehicle status subscription */
	uORB::SubscriptionData<mission_s> _mission_sub{ORB_ID(mission)};
	uORB::SubscriptionData<home_position_s> _home_pos_sub{ORB_ID(home_position)};
	uORB::SubscriptionData<wind_s>		_wind_sub{ORB_ID(wind)};
	uORB::SubscriptionMultiArray<battery_status_s, battery_status_s::MAX_INSTANCES> _battery_status_subs{ORB_ID::battery_status};

	uORB::Publication<rtl_time_estimate_s> _rtl_time_estimate_pub{ORB_ID(rtl_time_estimate)};
	uORB::Publication<rtl_status_s> _rtl_status_pub{ORB_ID(rtl_status)};
};
