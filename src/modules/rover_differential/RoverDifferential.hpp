/****************************************************************************
 *
 *   Copyright (c) 2025 PX4 Development Team. All rights reserved.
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

// PX4 includes
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>

// Library includes
#include <math.h>

// uORB includes
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_status.h>

// Local includes
#include "DifferentialActControl/DifferentialActControl.hpp"
#include "DifferentialRateControl/DifferentialRateControl.hpp"
#include "DifferentialAttControl/DifferentialAttControl.hpp"
#include "DifferentialSpeedControl/DifferentialSpeedControl.hpp"
#include "DifferentialPosControl/DifferentialPosControl.hpp"
#include "DifferentialDriveModes/DifferentialAutoMode/DifferentialAutoMode.hpp"
#include "DifferentialDriveModes/DifferentialManualMode/DifferentialManualMode.hpp"
#include "DifferentialDriveModes/DifferentialOffboardMode/DifferentialOffboardMode.hpp"

class RoverDifferential : public ModuleBase, public ModuleParams,
	public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;

	/**
	 * @brief Constructor for RoverDifferential
	 */
	RoverDifferential();
	~RoverDifferential() override = default;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);

	/** @see ModuleBase */
	static int custom_command(int argc, char *argv[]);

	/** @see ModuleBase */
	static int print_usage(const char *reason = nullptr);

	bool init();

protected:
	/**
	 * @brief Update the parameters of the module.
	 */
	void updateParams() override;

private:
	void Run() override;

	/**
	 * @brief Update the parameters, the navigation state and the control mode, resetting what they changed.
	 */
	void updateSubscriptions();

	/**
	 * @brief Generate rover setpoints from supported PX4 internal modes
	 * @param dt time since the last run [s]
	 * @return false if the navigation state is not supported, the vehicle is then stopped
	 */
	bool generateSetpoints(float dt);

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

	// Class instances
	DifferentialActControl   _differential_act_control{this};
	DifferentialRateControl  _differential_rate_control{this};
	DifferentialAttControl   _differential_att_control{this};
	DifferentialSpeedControl   _differential_speed_control{this};
	DifferentialPosControl   _differential_pos_control{this};
	DifferentialAutoMode	 _auto_mode{this};
	DifferentialManualMode 	 _manual_mode{this};
	DifferentialOffboardMode _offboard_mode{this};

	// The modes only turn sticks and navigation setpoints into controller setpoints, the controllers run on their own
	// trigger topics. 50 Hz is about the rate of stick input.
	static constexpr hrt_abstime SCHEDULE_INTERVAL_US{20000};
	// Bound the time step against scheduling jitter and the first run after a pause
	static constexpr hrt_abstime DT_MIN_US{1000};
	static constexpr hrt_abstime DT_MAX_US{50000};

	// Variables
	hrt_abstime _timestamp{0};
	bool _sanity_checks_passed{true}; // True if checks for all active controllers pass
	uint8_t _nav_state{vehicle_status_s::NAVIGATION_STATE_MAX}; // Active mode, to detect mode changes
	bool _unsupported_nav_state_logged{false}; // Warn once per entry into an unsupported mode
	bool _controller_registration_failed{false}; // True while a controller trigger callback is not registered
};
