/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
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
 * @file mission_base.h
 *
 * Mission base mode class that can be used for modes interacting with a mission.
 *
 */

#pragma once

#include <cstdint>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/module_params.h>
#include <dataman_client/DatamanClient.hpp>
#include <uORB/topics/geofence_status.h>
#include <uORB/topics/mission.h>
#include <uORB/topics/navigator_mission_item.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/position_setpoint.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/Publication.hpp>

#include "mission_block.h"
#include "mission_feasibility_checker.h"
#include "navigation.h"

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
#include "mission_route_types.h"
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

using namespace time_literals;

class Navigator;

class MissionBase : public MissionBlock, public ModuleParams
{
public:
	MissionBase(Navigator *navigator, int32_t dataman_cache_size_signed, uint8_t navigator_state_id);
	~MissionBase() override = default;

	virtual void on_inactive() override;
	virtual void on_inactivation() override;
	virtual void on_activation() override;
	virtual void on_active() override;

	virtual bool isLanding();

protected:

	/**
	 * @brief Maximum time to wait for dataman loading
	 *
	 */
	static constexpr hrt_abstime MAX_DATAMAN_LOAD_WAIT{500_ms};

	// Work Item corresponds to the sub-mode set on the "MAV_CMD_DO_SET_MODE" MAVLink message
	enum class WorkItemType {
		WORK_ITEM_TYPE_DEFAULT,		/**< default mission item */
		WORK_ITEM_TYPE_CLIMB,		/**< takeoff or climb before moving to waypoint, or the stop of a U-turn in hover */
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
		WORK_ITEM_TYPE_WAIT_FOR_ROUTE,	/**< hold until Mission can join the route */
		WORK_ITEM_TYPE_U_TURN,		/**< turn around on a circle, or change to hover for it, before flying to the branch-in point */
		WORK_ITEM_TYPE_JOIN_ROUTE,	/**< fly a virtual branch-in waypoint before resuming the route */
		WORK_ITEM_TYPE_ROUTE_TRANSITION,	/**< VTOL: change to the flight mode of the route leg */
		WORK_ITEM_TYPE_BRANCH_OFF,	/**< fly the virtual waypoint where Return leaves the route */
		WORK_ITEM_TYPE_MOVE_TO_LOITER,	/**< forward flight: fly to the circle above the Return destination */
		WORK_ITEM_TYPE_LAND_DELAY,	/**< wait above the Return destination before landing */
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE
		WORK_ITEM_TYPE_MOVE_TO_LAND,	/**< move to land waypoint before descent */
		WORK_ITEM_TYPE_ALIGN_TO_LAND,
		WORK_ITEM_TYPE_ALIGN_HEADING,		/**< align for next waypoint */
		WORK_ITEM_TYPE_TRANSITION_AFTER_TAKEOFF,
		WORK_ITEM_TYPE_MOVE_TO_LAND_AFTER_TRANSITION,
		WORK_ITEM_TYPE_PRECISION_LAND
	} _work_item_type{WorkItemType::WORK_ITEM_TYPE_DEFAULT};	/**< current type of work to do (sub mission item) */

	enum class MissionType {
		MISSION_TYPE_NONE,
		MISSION_TYPE_MISSION
	} _mission_type{MissionType::MISSION_TYPE_NONE};

	enum class MissionTraversalType : uint8_t {
		FollowMissionControlFlow = 0,
		IgnoreDoJump,
	};

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	/**
	 * Branch-in point of a pending route join, valid until the vehicle flies on from there or the join is cancelled.
	 * In MissionBase so that other mission modes, such as a Return along the route, can join the route too.
	 */
	mission_route::Position _route_join_position{};

	/** Transition of a VTOL at the branch-in point. Return uses the same steps at a waypoint where the planned mode changes. */
	mission_route::VtolTransitionAction _route_join_transition{mission_route::VtolTransitionAction::kNone};

	/** A VTOL stops within this radius before it turns for a front transition. */
	static constexpr float kStopRadiusM{2.f};

	/** U-turn before the branch-in point, valid until it is flown. */
	mission_route::UTurn _route_u_turn{};

	/** DO_JUMP edge being flown, so a rejoin stays on an active loop. */
	mission_route::ActiveJumpAnchor _active_jump_anchor{};

	/**
	 * Hold at the current altitude: a multicopter brakes and stops, a fixed-wing circles around its position.
	 * Sets only the current setpoint.
	 */
	void holdForRoute();

	bool waitingForRoute() const { return _work_item_type == WorkItemType::WORK_ITEM_TYPE_WAIT_FOR_ROUTE; }

	/** Holding for a join or flying to its branch-in point. */
	bool joiningRoute() const { return waitingForRoute() || _route_join_position.valid(); }

	/**
	 * True for a fixed-wing, and for a VTOL in forward flight, but not during a transition. Reads get_vstatus() of Navigator.
	 * _vehicle_status_sub of this class is updated at other times, so do not test both in one condition.
	 */
	bool isFixedWing() const;

	/** The planner inputs that Mission and Return share: where the vehicle is, how it flies and its leg search margin. */
	void fillRouteRequest(mission_route::MissionResumeRequest &request) const;
#else
	static constexpr bool waitingForRoute() { return false; }
	static constexpr bool joiningRoute() { return false; }
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	/** Read the subscriptions and the mission topic, and run a pending feasibility check. */
	void updateMissionInputs();

	/** Active and not holding for a join: an upload or a selection then updates the setpoints at once. */
	bool missionItemsActive() { return isActive() && !waitingForRoute(); }

	/** Handle a reached work item. Virtual so that the route Return can complete at touchdown instead. */
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	virtual void onMissionItemReached();
#else
	void onMissionItemReached();
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	/** After an aborted landing, the mission continues at the start of its landing sequence. */
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	// Virtual, because the route Return can also abort a landing at a rally point or Home.
	virtual bool abortRestartsMissionLanding() { return true; }
#else
	static constexpr bool abortRestartsMissionLanding() { return true; }
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	void finishReachedItem(bool report_reached);
	void set_mission_item_reached();
	void reportMissionFinishedLanded();

	/**
	 * @brief Get the previous mission position items using this mode's traversal policy.
	 *
	 * Convenience overload for callers that want the navigation mode default. Keep the
	 * explicit traversal overload below for cases that intentionally need different semantics.
	 *
	 * @param[in] start_index Index from which to start searching backward
	 * @param[out] items_index Array of the previous position item indices
	 * @param[out] num_found_items Number of position items found
	 * @param[in] max_num_items Maximum number of position items to collect
	 */
	void getPreviousPositionItems(int32_t start_index, int32_t items_index[], size_t &num_found_items,
				      uint8_t max_num_items);
	/**
	 * @brief Get the previous mission position items using an explicit traversal policy.
	 *
	 * @param[in] start_index Index from which to start searching backward
	 * @param[out] items_index Array of the previous position item indices
	 * @param[out] num_found_items Number of position items found
	 * @param[in] max_num_items Maximum number of position items to collect
	 * @param[in] traversal_type Whether to follow DO_JUMP mission control flow or ignore DO_JUMP items
	 */
	void getPreviousPositionItems(int32_t start_index, int32_t items_index[], size_t &num_found_items,
				      uint8_t max_num_items,
				      MissionTraversalType traversal_type);
	/**
	 * @brief Get the next mission item containing a position setpoint using this mode's traversal policy.
	 *
	 * @param[in] start_index Index from which to start searching forward
	 * @param[out] items_index Array of the next position item indices
	 * @param[out] num_found_items Number of position items found
	 * @param[in] max_num_items Maximum number of position items to collect
	 */
	void getNextPositionItems(int32_t start_index, int32_t items_index[], size_t &num_found_items,
				  uint8_t max_num_items);
	/**
	 * @brief Get the next mission item containing a position setpoint using an explicit traversal policy.
	 *
	 * @param[in] start_index Index from which to start searching forward
	 * @param[out] items_index Array of the next position item indices
	 * @param[out] num_found_items Number of position items found
	 * @param[in] max_num_items Maximum number of position items to collect
	 * @param[in] traversal_type Whether to follow DO_JUMP mission control flow or ignore DO_JUMP items
	 */
	void getNextPositionItems(int32_t start_index, int32_t items_index[], size_t &num_found_items,
				  uint8_t max_num_items,
				  MissionTraversalType traversal_type);
	/**
	 * @brief Mission has a land start, a land, and is valid
	 *
	 * @return true If mission has a land start and a land item and is valid
	 * @return false otherwise
	 */
	bool hasMissionLandStart() const { return _mission.land_start_index >= 0 && _mission.land_index >= 0 && isMissionValid();};
	/**
	 * @brief Go to next Mission Item using this mode's traversal policy.
	 * Go to next non jump mission item
	 *
	 * @return PX4_OK if next mission item exists, PX4_ERR otherwise
	 */
	int goToNextItem();
	/**
	 * @brief Go to next Mission Item using an explicit traversal policy.
	 * Go to next non jump mission item
	 *
	 * @param[in] traversal_type Whether to follow DO_JUMP mission control flow or ignore DO_JUMP items
	 * @return PX4_OK if next mission item exists, PX4_ERR otherwise
	 */
	int goToNextItem(MissionTraversalType traversal_type);
	/**
	 * @brief Go to previous Mission Item using this mode's traversal policy.
	 * Go to previous non jump mission item
	 *
	 * @return PX4_OK if previous mission item exists, PX4_ERR otherwise
	 */
	int goToPreviousItem();
	/**
	 * @brief Go to previous Mission Item using an explicit traversal policy.
	 * Go to previous non jump mission item
	 *
	 * @param[in] traversal_type Whether to follow DO_JUMP mission control flow or ignore DO_JUMP items
	 * @return PX4_OK if previous mission item exists, PX4_ERR otherwise
	 */
	int goToPreviousItem(MissionTraversalType traversal_type);
	/**
	 * @brief Go to Mission Item
	 *
	 * @param[in] index Index of the mission item to go to
	 * @param[in] traversal_type Whether to follow DO_JUMP mission control flow or ignore DO_JUMP items
	 * @param[in] mission_direction_backward Flag indicating if a mission is flown backward
	 * @return PX4_OK if the mission item exists, PX4_ERR otherwise
	 */
	int goToItem(int32_t index, MissionTraversalType traversal_type = MissionTraversalType::FollowMissionControlFlow,
		     bool mission_direction_backward = false);
	/**
	 * @brief Go To Previous Mission Position Item using this mode's traversal policy.
	 *
	 * @return PX4_OK if previous mission item exists, PX4_ERR otherwise
	 */
	int goToPreviousPositionItem();
	/**
	 * @brief Go To Previous Mission Position Item using an explicit traversal policy.
	 *
	 * @param[in] traversal_type Whether to follow DO_JUMP mission control flow or ignore DO_JUMP items
	 * @return PX4_OK if previous mission item exists, PX4_ERR otherwise
	 */
	int goToPreviousPositionItem(MissionTraversalType traversal_type);
	/**
	 * @brief Go To Next Mission Position Item using this mode's traversal policy.
	 *
	 * @return PX4_OK if next mission item exists, PX4_ERR otherwise
	 */
	int goToNextPositionItem();
	/**
	 * @brief Go To Next Mission Position Item using an explicit traversal policy.
	 *
	 * @param[in] traversal_type Whether to follow DO_JUMP mission control flow or ignore DO_JUMP items
	 * @return PX4_OK if next mission item exists, PX4_ERR otherwise
	 */
	int goToNextPositionItem(MissionTraversalType traversal_type);
	/**
	 * @brief Go to Mission Land Start Item
	 *
	 * @return PX4_OK if land start item exists and is loaded, PX4_ERR otherwise
	 */
	int goToMissionLandStart();
	/**
	 * @brief Set the Mission to closest mission position item from current position
	 *
	 * @param[in] lat latitude of the current position
	 * @param[in] lon longitude of the current position
	 * @param[in] alt altitude of the current position
	 * @param[in] home_alt altitude of the home position
	 * @param[in] vehicle_status vehicle status struct
	 * @return PX4_OK if closest item is found and loaded, PX4_ERR otherwise
	 */
	int setMissionToClosestItem(double lat, double lon, float alt, float home_alt, const vehicle_status_s &vehicle_status);
	/**
	 * @brief Initialize Mission
	 *
	 * @return PX4_OK if mission could be loaded, PX4_ERR otherwise
	 */
	int initMission();
	/**
	 * @brief Reset Mission Jump Counter of Mission Jump Items
	 *
	 */
	void resetMissionJumpCounter();
	/**
	 * @brief Get the Non Jump Mission Item
	 *
	 * @param[out] mission_index Index of the mission item
	 * @param[out] mission The return mission item
	 * @param traversal_type Whether to follow DO_JUMP mission control flow or ignore DO_JUMP items
	 * @param write_jumps Flag indicating if the jump counter should be updated
	 * @param mission_direction_backward Flag indicating if the mission is flown backwards
	 * @return PX4_OK if mission item could be loaded, PX4_ERR otherwise
	 */
	int getNonJumpItem(int32_t &mission_index, mission_item_s &mission, MissionTraversalType traversal_type,
			   bool write_jumps, bool mission_direction_backward = false);
	/**
	 * @brief Is Mission Valid
	 *
	 * @return true is mission is valid
	 * @return false otherwise
	 */
	bool isMissionValid() const;

	enum class MissionCheckState : uint8_t {
		Unchecked, ///< Inspect the inputs; a matching cached verdict may be reused.
		Deferred,  ///< Retry even if the inputs match the cached verdict.
		Complete   ///< The request was handled; the verdict may be valid or invalid.
	};

	/**
	 * Update the verdict in mission_result.valid and advance _mission_check_state.
	 * Checks wait for the mission's fence. Unless forced, they also wait for Home and position.
	 * @param[in] forced Check now even with unchanged inputs or without Home or position.
	 */
	void check_mission_valid(bool forced = false);

	/**
	 * Reset the mission to the start sequence if it was finished and the system disarmed meanwhile.
	 */
	void checkMissionRestart();

	/**
	 * Update mission topic
	 */
	void update_mission();

	/**
	 * @brief Check if a climb is necessary to align with mission altitude prior to starting the mission
	 *
	 * @param mission_item_index The index of the mission item to check if a climb is necessary
	 */
	void checkClimbRequired(int32_t mission_item_index);

	/**
	 * Whether update_mission() may start flying the mission items now
	 */
	virtual bool canStartMission() const { return true; }

	/**
	 * Move on to next mission item or switch to loiter
	 */
	void advance_mission();

	/**
	 * @brief Configures mission items in current setting
	 *
	 * Configure the mission items depending on current mission item index and settings such
	 * as terrain following, etc.
	 */
	void set_mission_items();

	/**
	 * @brief Load current mission item
	 *
	 * Load current mission item from dataman cache.
	 * @return true, if the mission item could be loaded, false otherwise
	 */
	bool loadCurrentMissionItem();

	/**
	 * Clear completion, update the current index, and mark the result for publication by Navigator.
	 */
	void set_mission_result();

	/**
	 * @brief Reset the item cache
	 */
	void resetItemCache();

	/**
	 * @brief Set the actions to be performed on Active Mission Item
	 *
	 */
	virtual void setActiveMissionItems() = 0;

	/**
	 * Update the previous setpoint before activating the next work item.
	 * joining_route: from the start of a route join up to its first route item. A fixed-wing then follows a line to the
	 * branch-in point.
	 */
	void updatePreviousSetpointIfChanged(const position_setpoint_s &old_current, bool joining_route = false);

	/** Start the prepared work item and publish its mission progress and setpoints. */
	void activateWorkItem(WorkItemType work_item_type);

	/**
	 * @brief Set the Next Mission Item after old mission item has been completed
	 *
	 * @return true if the next mission item could be set
	 * @return false otherwise
	 */
	virtual bool setNextMissionItem() = 0;
	/**
	 * @brief Set action at the end of the mission
	 *
	 */
	void setEndOfMissionItems(bool mark_mission_finished = true);
	/**
	 * @brief Publish navigator mission item
	 *
	 */
	void publish_navigator_mission_item();

	/**
	 * @brief Do need move to item
	 *
	 * @return true if the item is horizontally further away than the mission item
	 * @return false otherwise
	 */
	bool do_need_move_to_item();

	/**
	 * Returns true if we need to move to waypoint location after vtol takeoff
	 */
	bool do_need_move_to_takeoff();

	/**
	 * @brief Handle landing
	 *
	 * @param new_work_item_type new work item type state machine to be set
	 * @param next_mission_items the next mission items after the current mission item
	 * @param num_found_items number of found next mission items
	 */
	void handleLanding(WorkItemType &new_work_item_type, mission_item_s next_mission_items[],
			   size_t &num_found_items);

	/**
	 * @brief Handle a VTOL takeoff or transition item: before a front transition, turn towards the next waypoint
	 *
	 * @param new_work_item_type new work item type state machine to be set
	 * @param next_mission_items the next mission items after the current mission item
	 * @param num_found_items number of found next mission items
	 */
	void handleVtolTransition(WorkItemType &new_work_item_type, mission_item_s next_mission_items[],
				  size_t &num_found_items);

	/**
	 * @brief I position setpoint equal
	 *
	 * @param p1 First position setpoint to compare
	 * @param p2 Second position setpoint to compare
	 * @return true if both setpoints are equal
	 * @return false otherwise
	 */
	bool position_setpoint_equal(const position_setpoint_s *p1, const position_setpoint_s *p2) const;

#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	/** Cancel a pending route join and end its work item. */
	void resetJoinRouteState();

	/**
	 * @brief Handle a pending route join: before the loaded item, fly the branch-in waypoint and change the flight mode there
	 *
	 * @param new_work_item_type new work item type state machine to be set
	 * @param next_mission_items the next mission items after the current mission item
	 * @param num_found_items number of found next mission items
	 */
	void handleJoinRoute(WorkItemType &new_work_item_type, mission_item_s next_mission_items[],
			     size_t &num_found_items);

	/**
	 * @brief Set the next step of the U-turn: a circle, or stop, turn in hover and transition to forward flight
	 *
	 * @return false after the last step, when the vehicle can fly to the branch-in point
	 */
	bool handleUTurn(WorkItemType &new_work_item_type, mission_item_s next_mission_items[], size_t &num_found_items);

	/** Onboard waypoint at a route position. */
	void setWaypointMissionItem(mission_item_s &mission_item, const mission_route::Position &position) const;
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	/**
	 * @brief Traversal mode used by this navigation mode when walking position items.
	 *
	 * Mission mode follows active DO_JUMP control flow by default. Derived modes such as
	 * mission-based Return can override this to walk the geometric mission path instead.
	 * Traversal helpers use this policy unless the caller explicitly overrides it.
	 */
	virtual MissionTraversalType traversalType() const
	{
		return MissionTraversalType::FollowMissionControlFlow;
	}

	/**
	 * @brief Set the Mission Index
	 *
	 * @param[in] index Index of the mission item
	 */
	void setMissionIndex(int32_t index);

	/**
	 * @brief Load a single mission item from the dataman cache.
	 *
	 * @param[in] index Index of the mission item
	 * @param[out] mission_item The loaded mission item
	 * @return true if the item was loaded successfully
	 */
	virtual bool loadMissionItemFromCache(int32_t index, mission_item_s &mission_item);

	/**
	 * @brief Write a mission item to the dataman mission storage.
	 *
	 * @param[in] index Index of the mission item
	 * @param[in] mission_item The item to store
	 * @return true if the item was written successfully
	 */
	virtual bool writeMissionItemToCache(int32_t index, mission_item_s &mission_item);

	/**
	 * @brief Find the next position mission item.
	 *
	 * Walks forward through the mission starting at @p start_index.
	 *
	 * @param[in] start_index First index to check
	 * @param[out] next_index Index of the found position item
	 * @param[in] traversal_type Whether to follow DO_JUMP mission control flow or ignore DO_JUMP items
	 * @return true if a position item was found
	 */
	bool findNextPositionIndex(int32_t start_index, int32_t &next_index,
				   MissionTraversalType traversal_type);

	/**
	 * @brief Find the previous position mission item.
	 *
	 * Walks backward through the mission starting at @p start_index - 1.
	 *
	 * @param[in] start_index Search starts one before this index
	 * @param[out] previous_index Index of the found position item
	 * @param[in] traversal_type Whether to follow DO_JUMP mission control flow or ignore DO_JUMP items
	 * @return true if a position item was found
	 */
	bool findPreviousPositionIndex(int32_t start_index, int32_t &previous_index,
				       MissionTraversalType traversal_type);

	bool _is_current_planned_mission_item_valid{false};	/**< The current index has an item to fly, false once the mission finished. Feasibility is isMissionValid(). */
	bool _mission_has_been_activated{false};		/**< Flag indicating if the mission has been activated*/
	MissionCheckState _mission_check_state{MissionCheckState::Unchecked};
	bool _system_disarmed_while_inactive{false};		/**< Flag indicating if the system has been disarmed while mission is inactive*/
	mission_s _mission;					/**< Currently active mission*/
	float _mission_init_climb_altitude_amsl{NAN}; 		/**< altitude AMSL the vehicle will climb to when mission starts */
	int _inactivation_index{-1}; // index of mission item at which the mission was paused. Used to resume survey missions at previous waypoint to not lose images.
	int _mission_activation_index{-1};					/**< Index of the mission item that will bring the vehicle back to a mission waypoint */

	int32_t _load_mission_index{-1}; /**< Mission inted of loaded mission items in dataman cache*/
	int32_t _dataman_cache_size_signed; /**< Size of the dataman cache. A negativ value indicates that previous mission items should be loaded, a positiv value the next mission items*/

	DatamanCache _dataman_cache; /**< Dataman cache of mission items*/
	DatamanClient	&_dataman_client = _dataman_cache.client(); /**< Dataman client*/
	MissionFeasibilityChecker _mission_feasibility_checker{_navigator, _dataman_client};

	uORB::Subscription _mission_sub{ORB_ID(mission)};	/**< mission subscription*/
	uORB::SubscriptionData<vehicle_land_detected_s> _land_detected_sub{ORB_ID(vehicle_land_detected)};	/**< vehicle land detected subscription */
	uORB::SubscriptionData<vehicle_status_s> _vehicle_status_sub{ORB_ID(vehicle_status)};	/**< vehicle status subscription */
	uORB::SubscriptionData<vehicle_global_position_s> _global_pos_sub{ORB_ID(vehicle_global_position)};	/**< global position subscription */
	uORB::Publication<navigator_mission_item_s> _navigator_mission_item_pub{ORB_ID::navigator_mission_item}; /**< Navigator mission item publication*/
	uORB::Publication<mission_s> _mission_pub{ORB_ID(mission)}; /**< Mission publication*/

	/**
	 * @brief Update mission subscription
	 *
	 */
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	// A Return along the route flies the mission RTL planned it on, not the published one.
	virtual void updateMavlinkMission();
#else
	void updateMavlinkMission();
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

private:
	/**
	 * @brief Maximum number of jump mission items iterations
	 *
	 */
	static constexpr uint16_t MAX_JUMP_ITERATION{10u};
	/**
	 * @brief Update Dataman cache
	 *
	 */
	virtual void updateDatamanCache();
	/**
	 * @brief Load a mission item according to the requested mission traversal type.
	 */
	bool loadTraversalItem(int32_t &mission_index, mission_item_s &mission_item,
			       MissionTraversalType traversal_type, bool direction_backward);

	/**
	 * Updates the heading of the vehicle. Rotary wings only.
	 */
	void heading_sp_update();

	/**
	 * Abort landing
	 */
	void do_abort_landing();

	/**
	 * Inform about a changed mission item after a DO_JUMP
	 */
	void report_do_jump_mission_changed(int index, int do_jumps_remaining);

	/** Mirror an in-place mission item write into the route cache. */
	void syncMissionRouteCacheItem(int32_t index, const mission_item_s &mission_item);

	/**
	 * @brief Cache the mission items containing gimbal, camera mode and trigger commands
	 *
	 * @param mission_item The mission item to cache if applicable
	 */
	void cacheItem(const mission_item_s &mission_item);

	/**
	 * @brief Update the cached items up to the given index
	 *
	 * @param end_index The index to update up to
	 */
	void updateCachedItemsUpToIndex(int end_index);

	/**
	 * @brief Replay the cached gimbal items
	 */
	void replayCachedGimbalItems();

	/**
	 * @brief Replay the cached camera mode items
	 */
	void replayCachedCameraModeItems();

	/**
	 * @brief Replay the cached trigger items
	 *
	 */
	void replayCachedTriggerItems();

	/**
	 * @brief Replay the cached speed change items and delete them afterwards
	 *
	 */
	void replayCachedSpeedChangeItems();

	/**
	 * @brief Check if the camera was triggering
	 *
	 * @return true if there was a camera trigger command in the cached items that didn't disable triggering
	 */
	bool cameraWasTriggering();

	/**
	 * @brief Parameters update
	 *
	 * Check for parameter changes and update them if needed.
	 */
	void parameters_update();

	/**
	 * @brief update current mission altitude after the home position has changed.
	 */

	void updateMissionAltAfterHomeChanged();

	uint32_t _home_update_counter = 0; /**< Variable to store the previous value for home change detection.*/

	bool _align_heading_necessary{false}; // if true, heading of vehicle needs to be aligned with heading of next waypoint. Used to create new mission items for heading alignment.

	mission_item_s _last_gimbal_configure_item {};
	mission_item_s _last_gimbal_control_item {};
	mission_item_s _last_camera_mode_item {};
	mission_item_s _last_camera_trigger_item {};
	mission_item_s _last_speed_change_item {};

	DEFINE_PARAMETERS_CUSTOM_PARENT(
		ModuleParams,
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
		(ParamFloat<px4::params::MIS_MC_SEG_DIST>) _param_mis_mc_seg_dist,
		(ParamFloat<px4::params::MIS_FW_SEG_DIST>) _param_mis_fw_seg_dist,
		(ParamFloat<px4::params::MIS_FW_UTURN_PEN>) _param_mis_fw_uturn_pen,
		(ParamInt<px4::params::MIS_UTURN_TYPE>) _param_mis_uturn_type,
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE
		(ParamInt<px4::params::MIS_MNT_YAW_CTL>) _param_mis_mnt_yaw_ctl
	)

	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::SubscriptionData<geofence_status_s> _geofence_status_sub{ORB_ID(geofence_status)};
};
