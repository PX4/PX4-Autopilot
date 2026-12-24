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

#include "RoverActControlWorkItem.hpp"
#include "RoverControllerWorkItem.hpp"
#include "RoverModeInterfaces.hpp"

#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_status.h>

/**
 * @brief Module of a rover type: runs the active drive mode and enables the controllers of the cascade it needs.
 *
 * The rover types only differ in their controllers and drive modes, which they pass in as references.
 */
class RoverModule : public ModuleBase, public ModuleParams, public px4::ScheduledWorkItem
{
public:
	struct Controllers {
		RoverControllerWorkItem &pos;
		RoverControllerWorkItem &speed;
		RoverControllerWorkItem &att;
		RoverControllerWorkItem &rate;
		RoverActControlWorkItem &act;
	};

	struct Modes {
		RoverManualModeInterface &manual;
		RoverAutoModeInterface &auto_mode;
		RoverOffboardModeInterface &offboard;
	};

	bool init();

protected:
	/**
	 * The rover type module passes its own members, which are constructed after this base class. RoverModule only
	 * uses them once the module runs, never in its constructor or destructor.
	 *
	 * @param name Work item name, shown by work_queue status
	 * @param desc Descriptor of the rover type module, to exit it
	 */
	RoverModule(const char *name, Descriptor &desc, const Controllers &controllers, const Modes &modes);

	/**
	 * @brief Start a rover type module, for its task_spawn(). On failure the instance is deleted.
	 *
	 * @param instance the new module, nullptr if its allocation failed
	 */
	static int start(Descriptor &desc, RoverModule *instance);

private:
	void Run() override;

	/**
	 * @brief Update the parameters, the navigation state and the control mode, resetting what they changed.
	 */
	void updateSubscriptions();

	/**
	 * @brief Generate rover setpoints from supported PX4 internal modes
	 * @return false if the navigation state is not supported, the vehicle is then stopped
	 */
	bool generateSetpoints();

	/**
	 * @brief Enable the controllers the active control mode needs.
	 *
	 * Each controller runs on its own trigger topic, see the controller classes, and only the enabled ones are woken by it.
	 * They share this module's work queue, so enabling and resetting them here never overlaps with their Run().
	 * When not driving, only the actuator controller stays enabled, to publish the stop outputs.
	 *
	 * @param driving false disables all controllers but the actuator controller
	 */
	void enableControllers(bool driving);

	/**
	 * @brief Check proper parameter setup for the controllers
	 *
	 * Modifies:
	 *
	 *   - _sanity_checks_passed: true if checks for all active controllers pass
	 */
	void runSanityChecks();

	/**
	 * @brief Reset the controllers whose control mode flag toggled, or all of them on arming and disarming.
	 *
	 * A controller that was idle holds the state and pending setpoints of an earlier mode. One that stays enabled
	 * keeps its state, e.g. when an external mode changes its setpoint type, only its input changes.
	 *
	 * @return true if a controller was reset
	 */
	bool resetToggledControllers(const vehicle_control_mode_s &previous, const vehicle_control_mode_s &current);

	/**
	 * @brief Reset controllers and manual mode variables.
	 */
	void reset();

	// uORB subscriptions
	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Subscription _vehicle_command_sub{ORB_ID(vehicle_command)};
	uORB::Subscription _vehicle_control_mode_sub{ORB_ID(vehicle_control_mode)};
	vehicle_control_mode_s _vehicle_control_mode{};

	Descriptor &_desc;
	const Controllers _controllers;
	const Modes _modes;

	// The modes only turn sticks and navigation setpoints into controller setpoints, the controllers run on their own
	// trigger topics. 50 Hz is about the rate of stick input.
	static constexpr hrt_abstime SCHEDULE_INTERVAL_US{20000};

	// Variables
	bool _sanity_checks_passed{true}; // True if checks for all active controllers pass
	uint8_t _nav_state{vehicle_status_s::NAVIGATION_STATE_MAX}; // Active mode, to detect mode changes
	bool _unsupported_nav_state_logged{false}; // Warn once per entry into an unsupported mode
	bool _controller_registration_failed{false}; // True while a controller trigger callback is not registered
};
