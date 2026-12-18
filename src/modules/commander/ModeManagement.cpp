/****************************************************************************
 *
 *   Copyright (c) 2022 PX4 Development Team. All rights reserved.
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

#ifndef CONSTRAINED_FLASH

#include "ModeManagement.hpp"
#include "ModeUtil/conversions.hpp"
#include "ModeUtil/setpoint_types.hpp"

#include <px4_platform_common/events.h>

bool ModeExecutors::hasFreeExecutors() const
{
	for (int i = 0; i < MAX_NUM; ++i) {
		if (!_mode_executors[i].valid) {
			return true;
		}
	}

	return false;
}

int ModeExecutors::addExecutor(const ModeExecutors::ModeExecutor &executor)
{
	for (int i = 0; i < MAX_NUM; ++i) {
		if (!_mode_executors[i].valid) {
			_mode_executors[i] = executor;
			_mode_executors[i].valid = true;
			return i + FIRST_EXECUTOR_ID;
		}
	}

	PX4_ERR("logic error");
	return -1;
}

void ModeExecutors::removeExecutor(int id)
{
	if (valid(id)) {
		_mode_executors[id - FIRST_EXECUTOR_ID].valid = false;
	}
}

void ModeExecutors::printStatus(int executor_in_charge) const
{
	for (int i = 0; i < MAX_NUM; ++i) {
		if (_mode_executors[i].valid) {
			int executor_id = i + FIRST_EXECUTOR_ID;
			PX4_INFO("Mode Executor %i: owned nav_state: %i, in charge: %s", executor_id, _mode_executors[i].owned_nav_state,
				 executor_id == executor_in_charge ? "yes" : "no");

		}
	}
}

Modes::Modes()
{
	char hash_param_name[17];

	for (int i = 0; i < MAX_NUM; i++) {
		snprintf(hash_param_name, sizeof(hash_param_name), "COM_MODE%d_HASH", i);
		_mode_hash_handles[i] = param_find(hash_param_name);
	}
}

bool Modes::hasFreeExternalModes() const
{
	for (int i = 0; i < MAX_NUM; ++i) {
		if (!_modes[i].valid) {
			return true;
		}
	}

	return false;
}

uint8_t Modes::addExternalMode(const Modes::Mode &mode)
{
	int32_t mode_name_hash = (int32_t)events::util::hash_32_fnv1a_const(mode.name);

	if (mode_name_hash == 0) { // 0 is reserved for unused indexes
		mode_name_hash = 1;
	}

	// Try to find the index with matching hash (if mode was already registered before),
	// so that the same mode always gets the same index (required for RC switch mode assignment)
	int first_unused_idx = -1;
	int first_invalid_idx = -1;
	int matching_idx = -1;

	for (int i = 0; i < MAX_NUM; ++i) {
		const param_t handle = _mode_hash_handles[i];
		int32_t current_hash{};

		if (handle != PARAM_INVALID && param_get(handle, &current_hash) == 0) {
			if (!_modes[i].valid && current_hash == 0 && first_unused_idx == -1) {
				first_unused_idx = i;
			}

			if (current_hash == mode_name_hash) {
				matching_idx = i;
			}

			if (!_modes[i].valid && first_invalid_idx == -1) {
				first_invalid_idx = i;
			}
		}
	}

	bool need_to_update_param = false;
	int new_mode_idx = -1;

	if (matching_idx != -1) {
		// If we found a match, try to use it but check for hash collisions or duplicate mode name
		if (_modes[matching_idx].valid) {
			// This can happen when restarting modes while armed
			PX4_WARN("Mode '%s' already registered (as '%s')", mode.name, _modes[matching_idx].name);

			if (first_unused_idx != -1) {
				new_mode_idx = first_unused_idx;
				// Do not update the hash

			} else {
				// Need to overwrite a hash. Reset it as we can't store duplicate hashes anyway
				new_mode_idx = first_invalid_idx;
				need_to_update_param = true;
				mode_name_hash = 0;
			}

		} else {
			new_mode_idx = matching_idx;
		}

	} else if (first_unused_idx != -1) {
		// Mode registers the first time and there's still unused indexes
		need_to_update_param = true;
		new_mode_idx = first_unused_idx;

	} else {
		// Mode registers the first time but all indexes are used so we need to overwrite one
		need_to_update_param = true;
		new_mode_idx = first_invalid_idx;
	}

	if (new_mode_idx != -1 && !_modes[new_mode_idx].valid) {
		if (need_to_update_param) {
			const param_t handle = _mode_hash_handles[new_mode_idx];

			if (handle != PARAM_INVALID) {
				param_set_no_notification(handle, &mode_name_hash);
			}
		}

		_modes[new_mode_idx] = mode;
		_modes[new_mode_idx].valid = true;
		return new_mode_idx + FIRST_EXTERNAL_NAV_STATE;
	}

	PX4_ERR("logic error");
	return -1;
}

bool Modes::removeExternalMode(uint8_t nav_state, const char *name)
{
	if (valid(nav_state) && strncmp(name, _modes[nav_state - FIRST_EXTERNAL_NAV_STATE].name, sizeof(Mode::name)) == 0) {
		_modes[nav_state - FIRST_EXTERNAL_NAV_STATE].valid = false;
		return true;
	}

	PX4_ERR("trying to remove invalid mode %s", name);
	return false;
}

void Modes::printStatus() const
{
	for (int i = Modes::FIRST_EXTERNAL_NAV_STATE; i <= Modes::LAST_EXTERNAL_NAV_STATE; ++i) {
		if (valid(i)) {
			const Modes::Mode &cur_mode = mode(i);
			PX4_INFO("External Mode %i: nav_state: %i, name: %s", i - vehicle_status_s::NAVIGATION_STATE_EXTERNAL1 + 1, i,
				 cur_mode.name);

			if (cur_mode.replaces_nav_state != Mode::NAV_STATE_NONE
			    && cur_mode.replaces_nav_state < vehicle_status_s::NAVIGATION_STATE_MAX) {
				PX4_INFO("  Replaces mode: %s", mode_util::nav_state_names[cur_mode.replaces_nav_state]);
			}

			if (cur_mode.fallback_nav_state < vehicle_status_s::NAVIGATION_STATE_MAX) {
				PX4_INFO("  Fallback mode: %s", mode_util::nav_state_names[cur_mode.fallback_nav_state]);
			}
		}
	}
}

ModeManagement::ModeManagement(ExternalChecks &external_checks)
	: _external_checks(external_checks)
{
	_external_checks.setExternalNavStates(Modes::FIRST_EXTERNAL_NAV_STATE, Modes::LAST_EXTERNAL_NAV_STATE);
}

bool ModeManagement::resendIfCachedRequest(const register_ext_component_request_s &request)
{
	int8_t nav_mode_id = -1;
	int arming_check_id = _external_checks.findByRequestId(request.request_id, nav_mode_id);

	if (arming_check_id == -1) { return false; }

	register_ext_component_reply_s reply{};
	reply.timestamp = hrt_absolute_time();
	reply.request_id = request.request_id;
	reply.px4_ros2_api_version = register_ext_component_request_s::LATEST_PX4_ROS2_API_VERSION;
	static_assert(sizeof(request.name) == sizeof(reply.name), "size mismatch");
	memcpy(reply.name, request.name, sizeof(reply.name));
	reply.not_user_selectable = request.not_user_selectable;
	reply.success = true;
	reply.mode_id = nav_mode_id;
	reply.arming_check_id = arming_check_id;

	if (nav_mode_id != -1 && _modes.valid(nav_mode_id)) {
		reply.mode_executor_id = _modes.mode(nav_mode_id).mode_executor_registration_id;
	}

	_register_ext_component_reply_pub.publish(reply);
	PX4_DEBUG("resent reply for request_id %llu", request.request_id);
	return true;
}

void ModeManagement::checkNewRegistrations(UpdateRequest &update_request)
{
	register_ext_component_request_s request;
	int max_updates = 5;

	while (!update_request.change_user_intended_nav_state && _register_ext_component_request_sub.update(&request)
	       && --max_updates >= 0) {
		request.name[sizeof(request.name) - 1] = '\0';

		if (resendIfCachedRequest(request)) {
			continue;
		}

		PX4_DEBUG("got registration request: %s %llu, arming: %i mode: %i executor: %i", request.name, request.request_id,
			  request.register_arming_check, request.register_mode, request.register_mode_executor);
		register_ext_component_reply_s reply{};
		reply.mode_executor_id = -1;
		reply.mode_id = -1;
		reply.arming_check_id = -1;
		static_assert(sizeof(request.name) == sizeof(reply.name), "size mismatch");
		memcpy(reply.name, request.name, sizeof(request.name));
		reply.request_id = request.request_id;
		reply.not_user_selectable = request.not_user_selectable;
		reply.px4_ros2_api_version = register_ext_component_request_s::LATEST_PX4_ROS2_API_VERSION;

		// validate
		bool request_valid = true;

		if (request.register_mode_executor && !request.register_mode) {
			request_valid = false;
		}

		if (request.register_mode && !request.register_arming_check) {
			request_valid = false;
		}

		// A replacement mode already falls back to the mode it replaces
		if (request.enable_fallback_mode && request.enable_replace_internal_mode) {
			PX4_ERR("Fallback mode cannot be combined with replacing an internal mode");
			request_valid = false;
		}

		if (request.enable_fallback_mode && request.fallback_mode >= vehicle_status_s::NAVIGATION_STATE_MAX) {
			PX4_ERR("Invalid fallback mode %i", request.fallback_mode);
			request_valid = false;
		}

		reply.success = false;

		if (request_valid) {
			// check free space
			reply.success = true;

			if (request.register_arming_check && !_external_checks.hasFreeRegistrations()) {
				PX4_WARN("No free slots for arming checks");
				reply.success = false;
			}

			if (request.register_mode) {
				if (!_modes.hasFreeExternalModes()) {
					PX4_WARN("No free slots for modes");
					reply.success = false;

				} else if (request.enable_replace_internal_mode) {
					// The mode to replace is used as a shift amount when building the selectable
					// mode mask, so it has to be a real navigation state
					if (request.replace_internal_mode >= vehicle_status_s::NAVIGATION_STATE_MAX) {
						PX4_ERR("Invalid mode to replace (%i)", request.replace_internal_mode);
						reply.success = false;
					}

					// Check if another one already replaces the same mode
					for (int i = Modes::FIRST_EXTERNAL_NAV_STATE; i <= Modes::LAST_EXTERNAL_NAV_STATE; ++i) {
						if (_modes.valid(i)) {
							const Modes::Mode &cur_mode = _modes.mode(i);

							if (cur_mode.replaces_nav_state == request.replace_internal_mode) {
								// TODO: we could add priorities and allow the highest priority to do the replacement
								PX4_ERR("Trying to replace an already replaced mode (%i)", request.replace_internal_mode);
								reply.success = false;
							}
						}
					}
				}
			}

			if (request.register_mode_executor && !_mode_executors.hasFreeExecutors()) {
				PX4_WARN("No free slots for executors");
				reply.success = false;
			}

			// register component(s)
			if (reply.success) {
				int nav_mode_id = -1;

				if (request.register_mode) {
					Modes::Mode mode{};
					strncpy(mode.name, request.name, sizeof(mode.name));

					if (request.enable_replace_internal_mode) {
						mode.replaces_nav_state = request.replace_internal_mode;
					}

					mode.request_offboard_setpoints = request.request_offboard_setpoints;

					if (request.enable_fallback_mode) {
						mode.fallback_nav_state = request.fallback_mode;
					}

					nav_mode_id = _modes.addExternalMode(mode);
					reply.mode_id = nav_mode_id;
				}

				if (request.register_mode_executor) {
					ModeExecutors::ModeExecutor executor{};
					executor.owned_nav_state = nav_mode_id;
					int registration_id = _mode_executors.addExecutor(executor);

					if (nav_mode_id != -1) {
						_modes.mode(nav_mode_id).mode_executor_registration_id = registration_id;
					}

					reply.mode_executor_id = registration_id;
				}

				if (request.register_arming_check) {
					int8_t replace_nav_state = request.enable_replace_internal_mode ? request.replace_internal_mode : -1;
					int registration_id = _external_checks.addRegistration(nav_mode_id, replace_nav_state, request.request_id);

					if (nav_mode_id != -1) {
						_modes.mode(nav_mode_id).arming_check_registration_id = registration_id;
					}

					reply.arming_check_id = registration_id;
				}

				// Activate the mode?
				if (request.register_mode_executor && request.activate_mode_immediately && nav_mode_id != -1) {
					update_request.change_user_intended_nav_state = true;
					update_request.user_intended_nav_state = nav_mode_id;
					update_request.allow_change_while_armed = false;
				}
			}
		}

		reply.timestamp = hrt_absolute_time();
		_register_ext_component_reply_pub.publish(reply);
	}
}

void ModeManagement::checkUnregistrations(bool armed, uint8_t user_intended_nav_state, UpdateRequest &update_request)
{
	unregister_ext_component_s request;
	int max_updates = 5;

	while (!update_request.change_user_intended_nav_state && _unregister_ext_component_sub.update(&request)
	       && --max_updates >= 0) {
		request.name[sizeof(request.name) - 1] = '\0';
		PX4_DEBUG("got unregistration request: %s arming: %i mode: %i executor: %i", request.name,
			  (int)request.arming_check_id, (int)request.mode_id, (int)request.mode_executor_id);

		if (request.arming_check_id != -1) {
			_external_checks.removeRegistration(request.arming_check_id, request.mode_id);
		}

		if (request.mode_id != -1) {
			const uint8_t fallback_nav_state = _modes.valid(request.mode_id)
							   ? _modes.mode(request.mode_id).fallback_nav_state : Modes::Mode::NAV_STATE_NONE;

			if (_modes.removeExternalMode(request.mode_id, request.name)) {
				removeModeExecutor(request.mode_executor_id);
				// else: if the mode was already removed (due to a timeout), the executor was also removed already
			}

			// If the removed mode is selected:
			// - armed with a fallback mode and no failsafe action: switch to the fallback mode
			// - otherwise: request Hold. Commander only applies it while disarmed; while armed the failsafe reacts to
			//   the removed mode.
			if (user_intended_nav_state == request.mode_id) {
				update_request.change_user_intended_nav_state = true;

				if (armed && fallback_nav_state != Modes::Mode::NAV_STATE_NONE && !_failsafe_action_active) {
					/* EVENT
					 * @description
					 * The application running the mode shut it down while it was selected.
					 * The mode registered a fallback mode, which is used instead of the failsafe action.
					 */
					events::send(events::ID("commander_mode_fallback_unregistered"), events::Log::Warning,
						     "External mode unregistered, switching to its fallback mode");
					update_request.user_intended_nav_state = fallback_nav_state;
					update_request.allow_change_while_armed = true;

				} else {
					update_request.user_intended_nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER;
					update_request.allow_change_while_armed = false;
				}
			}
		}
	}
}

void ModeManagement::update(uint8_t vehicle_type, bool is_vtol, bool armed, bool landed, uint8_t user_intended_nav_state,
			    uint8_t nav_state, hrt_abstime now, UpdateRequest &update_request)
{
	_external_checks.update(now);

	update_request.control_setpoint_update = checkConfigControlSetpointUpdates(vehicle_type, is_vtol);
	checkSetpointTimeout(armed, landed, user_intended_nav_state, nav_state, now, update_request);

	// After the timeout check, so a timed out mode switches to its fallback before the failsafe triggers.
	// Before the registration handling, so the fallback switch postpones a registration's mode switch instead of
	// overwriting it.
	checkFallbackAndHandover(user_intended_nav_state, update_request);

	bool allow_update_while_armed = _external_checks.allowUpdateWhileArmed();

	if (armed && !allow_update_while_armed) {
		// Reject registration requests
		register_ext_component_request_s request;

		if (_register_ext_component_request_sub.update(&request)) {
			PX4_ERR("Not accepting registration requests while armed");
			register_ext_component_reply_s reply{};
			reply.success = false;
			static_assert(sizeof(request.name) == sizeof(reply.name), "size mismatch");
			memcpy(reply.name, request.name, sizeof(request.name));
			reply.request_id = request.request_id;
			reply.px4_ros2_api_version = register_ext_component_request_s::LATEST_PX4_ROS2_API_VERSION;
			reply.timestamp = hrt_absolute_time();
			_register_ext_component_reply_pub.publish(reply);
		}

	} else {
		// Check for unresponsive modes
		for (int i = Modes::FIRST_EXTERNAL_NAV_STATE; i <= Modes::LAST_EXTERNAL_NAV_STATE; ++i) {
			if (_modes.valid(i)) {
				const Modes::Mode &mode = _modes.mode(i);

				// Remove only if not currently selected
				if (user_intended_nav_state != i && _external_checks.isUnresponsive(mode.arming_check_registration_id)) {
					PX4_DEBUG("Removing unresponsive mode %i", i);
					_external_checks.removeRegistration(mode.arming_check_registration_id, i);
					removeModeExecutor(mode.mode_executor_registration_id);
					_modes.removeExternalMode(i, mode.name);
				}
			}
		}

		// As we're disarmed we can use the user intended mode, as no failsafe will be active.
		// Note that this might not be true if COM_MODE_ARM_CHK is set
		checkNewRegistrations(update_request);
		checkUnregistrations(armed, user_intended_nav_state, update_request);
	}

	checkConfigOverrides();
}

void ModeManagement::checkFallbackAndHandover(uint8_t user_intended_nav_state, UpdateRequest &update_request)
{
	uint8_t new_nav_state = Modes::Mode::NAV_STATE_NONE;

	// External Mode Fallback
	for (int i = Modes::FIRST_EXTERNAL_NAV_STATE; i <= Modes::LAST_EXTERNAL_NAV_STATE; ++i) {
		if (_modes.valid(i)) {
			Modes::Mode &mode = _modes.mode(i);
			const bool unresponsive = _external_checks.isUnresponsive(mode.arming_check_registration_id);
			const bool setpoint_timed_out = _external_checks.setpointTimedOut(mode.arming_check_registration_id);
			const bool unavailable = unresponsive || setpoint_timed_out;
			const bool became_unavailable = unavailable && !mode.was_unavailable;
			mode.was_unavailable = unavailable;

			// During a failsafe action the failsafe defines the mode, and a mode change would count as user takeover
			if (became_unavailable && i == user_intended_nav_state && !_failsafe_action_active
			    && mode.fallback_nav_state != Modes::Mode::NAV_STATE_NONE) {
				if (unresponsive) {
					/* EVENT
					 * @description
					 * The application running the mode might have crashed or the CPU load is too high.
					 * The mode registered a fallback mode, which is used instead of the failsafe action.
					 */
					events::send(events::ID("commander_mode_fallback_registered"), events::Log::Critical,
						     "External mode is unresponsive, switching to its fallback mode");

				} else {
					/* EVENT
					 * @description
					 * The mode did not send a setpoint within the timeout it configured.
					 * The mode registered a fallback mode, which is used instead of the failsafe action.
					 */
					events::send(events::ID("commander_mode_fallback_registered_setpoints"), events::Log::Critical,
						     "External mode stopped sending setpoints, switching to its fallback mode");
				}

				new_nav_state = mode.fallback_nav_state;
			}
		}
	}

	// External Mode Handover
	// An executor in charge decides itself what follows a completed mode
	// During a failsafe action the failsafe defines the mode. The message is still consumed,
	// so the handover does not happen late once the failsafe ends.
	mode_completed_s mode_completed;

	if (_mode_completed_sub.update(&mode_completed) && !_failsafe_action_active && mode_completed.enable_handover_mode
	    && mode_completed.nav_state == user_intended_nav_state && _modes.valid(user_intended_nav_state)
	    && _mode_executor_in_charge == ModeExecutors::AUTOPILOT_EXECUTOR_ID && new_nav_state == Modes::Mode::NAV_STATE_NONE) {
		if (mode_completed.handover_mode < vehicle_status_s::NAVIGATION_STATE_MAX) {
			events::send<events::px4::enums::navigation_mode_t, events::px4::enums::navigation_mode_t>(
				events::ID("commander_mode_handover"), events::Log::Info,
				"Mode {1} completed, switching to handover mode {2}",
				mode_util::navigation_mode(user_intended_nav_state),
				mode_util::navigation_mode(mode_completed.handover_mode));
			new_nav_state = mode_completed.handover_mode;

		} else {
			PX4_ERR("Invalid handover mode %i", mode_completed.handover_mode);
		}
	}

	const bool is_external = new_nav_state >= Modes::FIRST_EXTERNAL_NAV_STATE && new_nav_state <= Modes::LAST_EXTERNAL_NAV_STATE;

	if (new_nav_state == Modes::Mode::NAV_STATE_NONE || new_nav_state == user_intended_nav_state
	    || (is_external && !_modes.valid(new_nav_state))) {
		return;
	}

	update_request.change_user_intended_nav_state = true;
	update_request.user_intended_nav_state = new_nav_state;
	update_request.allow_change_while_armed = true;
}

void ModeManagement::onUserIntendedNavStateChange(ModeChangeSource source, uint8_t user_intended_nav_state)
{
	// Update mode executor in charge
	int mode_executor_for_intended_nav_state = -1;

	if (_modes.valid(user_intended_nav_state)) {
		mode_executor_for_intended_nav_state = _modes.mode(user_intended_nav_state).mode_executor_registration_id;
	}

	if (mode_executor_for_intended_nav_state == -1) {
		// Not an owned mode: check source
		if (source == ModeChangeSource::User) {
			// Give control to the pilot
			_mode_executor_in_charge = ModeExecutors::AUTOPILOT_EXECUTOR_ID;
		}

	} else {
		// Switched into an owned mode: put executor in charge
		_mode_executor_in_charge = mode_executor_for_intended_nav_state;
	}
}

uint8_t ModeManagement::getNavStateReplacementIfValid(uint8_t nav_state, bool report_error)
{
	for (int i = Modes::FIRST_EXTERNAL_NAV_STATE; i <= Modes::LAST_EXTERNAL_NAV_STATE; ++i) {
		if (_modes.valid(i)) {
			Modes::Mode &mode = _modes.mode(i);

			if (mode.replaces_nav_state == nav_state) {
				if (_external_checks.isUnresponsive(mode.arming_check_registration_id)) {
					if (!mode.unresponsive_reported && report_error) {
						mode.unresponsive_reported = true;
						events::send(events::ID("commander_mode_fallback_internal"), events::Log::Critical,
							     "External mode is unresponsive, falling back to internal");
					}

					return nav_state;

				} else if (_external_checks.setpointTimedOut(mode.arming_check_registration_id)) {
					if (!mode.setpoint_timeout_reported && report_error) {
						mode.setpoint_timeout_reported = true;
						/* EVENT
						 * @description
						 * The mode did not send a setpoint within the timeout it configured. The internal mode is used
						 * until another mode is selected or the vehicle disarms.
						 */
						events::send(events::ID("commander_mode_fallback_internal_setpoints"), events::Log::Critical,
							     "External mode stopped sending setpoints, falling back to internal");
					}

					return nav_state;

				} else {
					return i;
				}
			}
		}
	}

	return nav_state;
}

uint8_t ModeManagement::getReplacedModeIfAny(uint8_t nav_state)
{
	if (_modes.valid(nav_state)) {
		const Modes::Mode &mode = _modes.mode(nav_state);

		if (mode.replaces_nav_state != Modes::Mode::NAV_STATE_NONE) {
			return mode.replaces_nav_state;
		}
	}

	return nav_state;
}

uint8_t ModeManagement::onDisarm(uint8_t stored_nav_state)
{
	// Switch to the owned mode if an executor is active
	uint8_t returned_nav_state = stored_nav_state;

	if (_mode_executors.valid(_mode_executor_in_charge)) {
		returned_nav_state = _mode_executors.executor(_mode_executor_in_charge).owned_nav_state;
	}

	// Switch to Hold if the mode is unresponsive
	if (_modes.valid(returned_nav_state)) {
		if (_external_checks.isUnresponsive(_modes.mode(returned_nav_state).arming_check_registration_id)) {
			returned_nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER;
		}
	}

	// Update _mode_executor_in_charge if needed (in case stored_nav_state belongs to an executor
	// that is currently not active)
	onUserIntendedNavStateChange(ModeChangeSource::User, returned_nav_state);

	return returned_nav_state;
}

void ModeManagement::removeModeExecutor(int mode_executor_id)
{
	if (mode_executor_id == -1) {
		return;
	}

	if (_mode_executor_in_charge == mode_executor_id) {
		_mode_executor_in_charge = ModeExecutors::AUTOPILOT_EXECUTOR_ID;
	}

	_mode_executors.removeExecutor(mode_executor_id);
}

int ModeManagement::modeExecutorInCharge() const
{
	if (_failsafe_action_active) {
		return ModeExecutors::AUTOPILOT_EXECUTOR_ID;
	}

	return _mode_executor_in_charge;
}

int ModeManagement::findExternalModeByName(const char *name) const
{
	for (uint8_t nav_state = Modes::FIRST_EXTERNAL_NAV_STATE; nav_state <= Modes::LAST_EXTERNAL_NAV_STATE; ++nav_state) {
		if (_modes.valid(nav_state) && strncmp(_modes.mode(nav_state).name, name, sizeof(Modes::Mode::name)) == 0) {
			return nav_state;
		}
	}

	return -1;
}

uint8_t ModeManagement::getNavStateDisplay(uint8_t nav_state) const
{
	const int executor_in_charge = modeExecutorInCharge();

	if (_mode_executors.valid(executor_in_charge)) {
		return _mode_executors.executor(executor_in_charge).owned_nav_state;

	} else {
		return nav_state;
	}
}

mode_util::SetpointType ModeManagement::getSetpointType(uint8_t nav_state)
{
	mode_util::SetpointType ret = Modes::Mode::kDefaultSetpointType;

	const bool mode_change = (nav_state != _last_served_nav_state);

	if (mode_change) {
		if (_modes.valid(_last_served_nav_state)) {
			// Reset the setpoint type and timeout for the deactivated mode
			Modes::Mode &mode = _modes.mode(_last_served_nav_state);
			mode.current_setpoint_type = Modes::Mode::kDefaultSetpointType;
			mode.setpoint_timeout_ms = 0;
		}

		_last_served_nav_state = nav_state;
	}

	if (_modes.valid(nav_state)) {
		const Modes::Mode &mode = _modes.mode(nav_state);
		ret = mode.current_setpoint_type;
	}

	return ret;
}

void ModeManagement::printStatus() const
{
	_modes.printStatus();
	_mode_executors.printStatus(modeExecutorInCharge());
}

void ModeManagement::updateActiveConfigOverrides(uint8_t nav_state, config_overrides_s &overrides_in_out)
{
	config_overrides_s current_overrides;

	if (_modes.valid(nav_state)) {
		current_overrides = _modes.mode(nav_state).overrides;

	} else {
		current_overrides = {};
	}

	// Apply the overrides from executors on top (executors take precedence)
	const int executor_in_charge = modeExecutorInCharge();

	if (_mode_executors.valid(executor_in_charge)) {
		const config_overrides_s &executor_overrides = _mode_executors.executor(executor_in_charge).overrides;

		if (executor_overrides.disable_auto_disarm) {
			current_overrides.disable_auto_disarm = true;
		}

		if (executor_overrides.disable_auto_set_home) {
			current_overrides.disable_auto_set_home = true;
		}

		if (executor_overrides.defer_failsafes) {
			current_overrides.defer_failsafes = true;
			current_overrides.defer_failsafes_timeout_s = executor_overrides.defer_failsafes_timeout_s;
		}
	}

	// Publish if changed or at low rate
	current_overrides.timestamp = overrides_in_out.timestamp;

	if (memcmp(&overrides_in_out, &current_overrides, sizeof(current_overrides)) != 0
	    || hrt_elapsed_time(&current_overrides.timestamp) > 500_ms) {
		current_overrides.timestamp = hrt_absolute_time();
		_config_overrides_pub.publish(current_overrides);
		overrides_in_out = current_overrides;
	}
}

bool ModeManagement::checkConfigControlSetpointUpdates(uint8_t vehicle_type, bool is_vtol)
{
	bool had_update = false;
	setpoint_config_s setpoint_config;
	int max_updates = 5;

	while (_setpoint_config_sub.update(&setpoint_config) && --max_updates >= 0) {
		setpoint_config_reply_s reply{};
		reply.source_id = setpoint_config.source_id;
		reply.type = setpoint_config.type;

		if (_modes.valid(setpoint_config.source_id)) {
			Modes::Mode &mode = _modes.mode(setpoint_config.source_id);

			const auto setpoint_type = static_cast<mode_util::SetpointType>(setpoint_config.type);
			reply.result = static_cast<uint8_t>(mode_util::isSetpointTypeValid(setpoint_type, vehicle_type, is_vtol));

			if (reply.result == setpoint_config_reply_s::RESULT_SUCCESS) {
				// Get control mode
				vehicle_control_mode_s config_control_setpoint{};
				mode_util::getControlMode(setpoint_type, config_control_setpoint);

				// Set mode requirement flags
				reply.mode_req_angular_velocity = config_control_setpoint.flag_control_rates_enabled;
				reply.mode_req_attitude = config_control_setpoint.flag_control_attitude_enabled;
				reply.mode_req_local_alt = config_control_setpoint.flag_control_altitude_enabled
							   || config_control_setpoint.flag_control_climb_rate_enabled;
				reply.mode_req_local_position = config_control_setpoint.flag_control_position_enabled ||
								config_control_setpoint.flag_control_velocity_enabled;

				if (setpoint_config.should_apply) {
					mode.current_setpoint_type = setpoint_type;
					mode.setpoint_timeout_ms = setpoint_config.timeout_ms;
					_setpoint_configs_applied |= 1u << setpoint_config.source_id; // restarts the setpoint timeout
					had_update = true;
				}
			}

		} else {
			if (!_invalid_mode_printed) {
				PX4_ERR("Setpoint config request for invalid mode: %i", setpoint_config.source_id);
				_invalid_mode_printed = true;
			}

			reply.result = setpoint_config_reply_s::RESULT_FAILURE_OTHER;
		}

		// Return reply
		reply.timestamp = hrt_absolute_time();
		_setpoint_config_reply_pub.publish(reply);
	}

	return had_update;
}

void ModeManagement::checkSetpointTimeout(bool armed, bool landed, uint8_t user_intended_nav_state, uint8_t nav_state,
		hrt_abstime now, UpdateRequest &update_request)
{
	const uint32_t setpoint_configs_applied = _setpoint_configs_applied;
	_setpoint_configs_applied = 0;

	// A replacement mode is selected through the mode it replaces, which is also the user intention once it is flagged
	const uint8_t user_intention = getReplacedModeIfAny(user_intended_nav_state);

	// Keep timed out modes flagged until the user selects another mode or the vehicle disarms, also if a failsafe
	// selected the mode. Clearing the flag when the failsafe switches away would switch straight back into the mode,
	// which does not publish setpoints while inactive.
	if (_setpoint_timeout_user_intention != NAV_STATE_NONE
	    && (!armed || user_intention != _setpoint_timeout_user_intention)) {
		for (int i = Modes::FIRST_EXTERNAL_NAV_STATE; i <= Modes::LAST_EXTERNAL_NAV_STATE; ++i) {
			if (_modes.valid(i)) {
				_external_checks.setSetpointTimedOut(_modes.mode(i).arming_check_registration_id, false);
			}
		}

		_setpoint_timeout_user_intention = NAV_STATE_NONE;
		update_request.setpoint_timeout_changed = true;
	}

	// Follow the setpoints of the selected external mode if it configured a timeout, also while disarmed, so that a
	// setpoint the mode sends right after the arming counts, even if it arrives before the first armed update
	if (!_modes.valid(nav_state)) {
		_setpoint_watch_nav_state = NAV_STATE_NONE;
		return;
	}

	Modes::Mode &mode = _modes.mode(nav_state);

	if (mode.setpoint_timeout_ms == 0 || _external_checks.setpointTimedOut(mode.arming_check_registration_id)) {
		_setpoint_watch_nav_state = NAV_STATE_NONE;
		return;
	}

	const bool new_config = (setpoint_configs_applied & (1u << nav_state)) != 0;

	if (_setpoint_watch_nav_state != nav_state || new_config) {
		// Only samples published from now on count, also if the previous mode published on the same topics
		mode_util::SetpointTopics topics;
		mode_util::getSetpointTopics(mode.current_setpoint_type, topics);

		for (unsigned i = 0; i < mode_util::MAX_NUM_SETPOINT_TOPICS; ++i) {
			_setpoint_subs[i].setTopic(topics[i]);
		}

		_setpoint_watch_nav_state = nav_state;

		// A new configuration starts the timeout. If instead the mode got activated with a configuration from before,
		// the mode first has to react, so the timeout starts with its first setpoint.
		_last_setpoint_time = new_config ? now : 0;
	}

	// A sample on any of the topics counts (servos are optional, for example)
	bool got_setpoint = false;

	for (SetpointSubscription &setpoint_sub : _setpoint_subs) {
		if (setpoint_sub.consumeUpdates()) {
			got_setpoint = true;
		}
	}

	if (!armed) {
		// Nothing runs while disarmed. After the arming the timeout starts with the first setpoint, which can be one
		// that arrived between the arming and the first armed update.
		_last_setpoint_time = 0;
		return;
	}

	// The timeout only runs while the vehicle is not landed, so a mode that stops sending setpoints after landing is
	// left to the auto-disarm. While landed the time is held, so the timeout runs from the moment the vehicle is no
	// longer landed. A mode that did not send its first setpoint yet is still waited for.
	if (got_setpoint || (landed && _last_setpoint_time != 0)) {
		_last_setpoint_time = now;

	} else if (_last_setpoint_time != 0 && now > _last_setpoint_time + mode.setpoint_timeout_ms * 1_ms) {
		// The mode cannot run anymore, so the same fallback as for an unresponsive mode takes over
		_external_checks.setSetpointTimedOut(mode.arming_check_registration_id, true);
		_setpoint_timeout_user_intention = user_intention;
		mode.setpoint_timeout_reported = false;
		_setpoint_watch_nav_state = NAV_STATE_NONE;
		update_request.setpoint_timeout_changed = true;
	}
}

void ModeManagement::checkConfigOverrides()
{
	config_overrides_s override_request;
	int max_updates = config_overrides_s::ORB_QUEUE_LENGTH;

	while (_config_overrides_request_sub.update(&override_request) && --max_updates >= 0) {
		switch (override_request.source_type) {
		case config_overrides_s::SOURCE_TYPE_MODE_EXECUTOR:
			if (_mode_executors.valid(override_request.source_id)) {
				ModeExecutors::ModeExecutor &executor = _mode_executors.executor(override_request.source_id);
				memcpy(&executor.overrides, &override_request, sizeof(executor.overrides));
				static_assert(sizeof(executor.overrides) == sizeof(override_request), "size mismatch");
			}

			break;

		case config_overrides_s::SOURCE_TYPE_MODE:
			if (_modes.valid(override_request.source_id)) {
				Modes::Mode &mode = _modes.mode(override_request.source_id);
				memcpy(&mode.overrides, &override_request, sizeof(mode.overrides));
			}

			break;
		}

		// Publish confirmation
		override_request.timestamp = hrt_absolute_time();
		_config_overrides_confirm_pub.publish(override_request);
	}
}

void ModeManagement::getModeStatus(uint32_t &valid_nav_state_mask, uint32_t &can_set_nav_state_mask,
				   const failsafe_flags_s &failsafe_flags) const
{
	valid_nav_state_mask = mode_util::getValidNavStates(failsafe_flags.mode_not_supported);
	can_set_nav_state_mask = valid_nav_state_mask
				 & ~((1u << vehicle_status_s::NAVIGATION_STATE_TERMINATION)
				     | (1u << vehicle_status_s::NAVIGATION_STATE_DESCEND));

	// Add external modes
	for (int i = Modes::FIRST_EXTERNAL_NAV_STATE; i <= Modes::LAST_EXTERNAL_NAV_STATE; ++i) {
		if (_modes.valid(i)) {
			valid_nav_state_mask |= 1u << i;
			can_set_nav_state_mask |= 1u << i;
			const Modes::Mode &cur_mode = _modes.mode(i);

			if (cur_mode.replaces_nav_state != Modes::Mode::NAV_STATE_NONE) {
				// Hide the internal mode if it's replaced
				can_set_nav_state_mask &= ~(1u << cur_mode.replaces_nav_state);
			}

		} else {
			// Still set the mode as valid but not as selectable. This is because an external mode could still
			// be selected via RC when not yet running, so we make sure to display some mode label indicating it's not
			// available.
			valid_nav_state_mask |= 1u << i;
		}
	}
}

bool ModeManagement::currentModeAcceptsOffboardSetpoints(uint8_t nav_state) const
{
	// OFFBOARD mode always accepts offboard setpoints
	if (nav_state == vehicle_status_s::NAVIGATION_STATE_OFFBOARD) {
		return true;
	}

	// Check if it's an external mode that requests offboard setpoints
	if (_modes.valid(nav_state)) {
		return _modes.mode(nav_state).request_offboard_setpoints;
	}

	return false;
}

#endif /* CONSTRAINED_FLASH */
