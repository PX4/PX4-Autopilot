/****************************************************************************
 *
 *   Copyright (c) 2013-2017 PX4 Development Team. All rights reserved.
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
 * @file navigator_main.cpp
 *
 * Handles mission items, geo fencing and failsafe navigation behavior.
 * Published the position setpoint triplet for the position controller.
 *
 * @author Lorenz Meier <lorenz@px4.io>
 * @author Jean Cyr <jean.m.cyr@gmail.com>
 * @author Julian Oes <julian@oes.ch>
 * @author Anton Babushkin <anton.babushkin@me.com>
 * @author Thomas Gubler <thomasgubler@gmail.com>
 * and many more...
 */

#include "navigator.h"

#include <float.h>
#include <unistd.h>

#include <dataman_client/DatamanClient.hpp>
#include <drivers/drv_hrt.h>
#include <lib/geo/geo.h>
#include <lib/mathlib/mathlib.h>
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/events.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/tasks.h>
#include <systemlib/mavlink_log.h>

using namespace time_literals;

namespace navigator
{
Navigator *g_navigator;
}

namespace
{
constexpr uint8_t COMPONENT_ID_ALL = 0; // MAV_COMP_ID_ALL
constexpr uint8_t COMPONENT_ID_CAMERA = 100; // MAV_COMP_ID_CAMERA

/**
 * Target component for a camera command from the camera id param of a mission item.
 *
 * @param camera_id Camera id param (1 to 255)
 * @param fallback Component id used if the camera id is not set
 */
uint8_t camera_target_component(float camera_id, uint8_t fallback)
{
	if (PX4_ISFINITE(camera_id)) {
		const long id = lroundf(camera_id);

		if (id > 0 && id <= UINT8_MAX) {
			return static_cast<uint8_t>(id);
		}
	}

	return fallback;
}
} // namespace

#if CONFIG_NAVIGATOR_ADSB_FAKE_TRAFFIC
namespace
{
int print_fake_traffic_usage(const char *reason = nullptr)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PX4_INFO_RAW("Usage:\n");
	PX4_INFO_RAW("  navigator fake_traffic [mode]\n");
	PX4_INFO_RAW("  navigator fake_traffic stop\n");
	PX4_INFO_RAW("  navigator fake_traffic help\n");
	PX4_INFO_RAW("\n");
	PX4_INFO_RAW("Modes:\n");
	PX4_INFO_RAW("  unique_ids   identifier fallback checks\n");
	PX4_INFO_RAW("  escalation   one target getting closer\n");
	PX4_INFO_RAW("  spam_same    repeated updates for one target\n");
	PX4_INFO_RAW("  spam_new     many new targets\n");
	PX4_INFO_RAW("  flags        invalid velocity-flag case\n");
	PX4_INFO_RAW("  queue_fill   3 batches of ORB_QUEUE_LENGTH\n");
	PX4_INFO_RAW("\n");
	PX4_INFO_RAW("Warning: fake traffic runs through the normal DAA pipeline and can trigger configured actions.\n");
	return 0;
}

bool parse_fake_traffic_mode(const char *mode_name, DetectAndAvoid::FakeTraffMode &mode)
{
	if (!strcmp(mode_name, "unique_ids")) {
		mode = DetectAndAvoid::FakeTraffMode::kUniqueIds;
		return true;
	}

	if (!strcmp(mode_name, "escalation")) {
		mode = DetectAndAvoid::FakeTraffMode::kEscalation;
		return true;
	}

	if (!strcmp(mode_name, "spam_same")) {
		mode = DetectAndAvoid::FakeTraffMode::kSpamSame;
		return true;
	}

	if (!strcmp(mode_name, "spam_new")) {
		mode = DetectAndAvoid::FakeTraffMode::kSpamNew;
		return true;
	}

	if (!strcmp(mode_name, "flags")) {
		mode = DetectAndAvoid::FakeTraffMode::kFlags;
		return true;
	}

	if (!strcmp(mode_name, "queue_fill")) {
		mode = DetectAndAvoid::FakeTraffMode::kQueueFill;
		return true;
	}

	return false;
}
} // namespace
#endif // CONFIG_NAVIGATOR_ADSB_FAKE_TRAFFIC

Navigator::Navigator() :
	ModuleParams(nullptr),
	_loop_perf(perf_alloc(PC_ELAPSED, "navigator")),
	_geofence(this),
	_mission(this),
	_loiter(this),
	_goto(this),
	_takeoff(this),
#if CONFIG_MODE_NAVIGATOR_VTOL_TAKEOFF
	_vtol_takeoff(this),
#endif //CONFIG_MODE_NAVIGATOR_VTOL_TAKEOFF
	_land(this),
	_precland(this),
#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	_prec_takeoff(this),
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR
	_rtl(this),
	_course(this)
#if CONFIG_NAVIGATOR_ADSB
	, _detect_and_avoid(this)
#endif // CONFIG_NAVIGATOR_ADSB
{
	/* Create a list of our possible navigation types */
	_navigation_mode_array[0] = &_mission;
	_navigation_mode_array[1] = &_loiter;
	_navigation_mode_array[2] = &_rtl;
	_navigation_mode_array[3] = &_takeoff;
	_navigation_mode_array[4] = &_land;
	_navigation_mode_array[5] = &_precland;
#if CONFIG_MODE_NAVIGATOR_VTOL_TAKEOFF
	_navigation_mode_array[6] = &_vtol_takeoff;
#endif //CONFIG_MODE_NAVIGATOR_VTOL_TAKEOFF
	_navigation_mode_array[7] = &_course;
	_navigation_mode_array[8] = &_goto;

	/* iterate through navigation modes and initialize _mission_item for each */
	for (unsigned int i = 0; i < NAVIGATOR_MODE_ARRAY_SIZE; i++) {
		if (_navigation_mode_array[i]) {
			_navigation_mode_array[i]->initialize();
		}
	}

#if CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE
	// Node budget is fixed until reboot, as the planner buffers are allocated once here.
	int32_t gf_avoid_nodes = 0;
	param_get(param_find("GF_AVOID_NODES"), &gf_avoid_nodes);

	if (!_geofence_avoidance_planner.init(gf_avoid_nodes)) {
		PX4_ERR("geofence avoidance alloc failed (%" PRId32 " nodes), disabled", gf_avoid_nodes);
	}

#endif // CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE

	_handle_back_trans_dec_mss = param_find("VT_B_DEC_MSS");

	_handle_mpc_jerk_auto = param_find("MPC_JERK_AUTO");
	_handle_mpc_acc_hor = param_find("MPC_ACC_HOR");

	_local_pos_sub = orb_subscribe(ORB_ID(vehicle_local_position));
	_mission_sub = orb_subscribe(ORB_ID(mission));
	_vehicle_status_sub = orb_subscribe(ORB_ID(vehicle_status));

	_distance_sensor_mode_change_request_pub.advertise();
	_distance_sensor_mode_change_request_pub.get().timestamp = hrt_absolute_time();
	_distance_sensor_mode_change_request_pub.get().request_on_off = distance_sensor_mode_change_request_s::REQUEST_OFF;
	_distance_sensor_mode_change_request_pub.update();

#if CONFIG_NAVIGATOR_ADSB
	_detect_and_avoid.on_activation();
#endif // CONFIG_NAVIGATOR_ADSB

	reset_triplets();
}

Navigator::~Navigator()
{
	perf_free(_loop_perf);
	orb_unsubscribe(_local_pos_sub);
	orb_unsubscribe(_mission_sub);
	orb_unsubscribe(_vehicle_status_sub);
#if CONFIG_NAVIGATOR_ADSB
	_detect_and_avoid.on_inactivation();
#endif // CONFIG_NAVIGATOR_ADSB
}

void Navigator::params_update()
{
	updateParams();

	if (_handle_back_trans_dec_mss != PARAM_INVALID) {
		param_get(_handle_back_trans_dec_mss, &_param_back_trans_dec_mss);
	}

	if (_handle_mpc_jerk_auto != PARAM_INVALID) {
		param_get(_handle_mpc_jerk_auto, &_param_mpc_jerk_auto);
	}

	if (_handle_mpc_acc_hor != PARAM_INVALID) {
		param_get(_handle_mpc_acc_hor, &_param_mpc_acc_hor);
	}

	_mission.set_command_timeout(_param_mis_command_tout.get());
}

void Navigator::run()
{

	/* Try to load the geofence file if it exists. */
	if (access(GEOFENCE_FILENAME, F_OK) == 0) {
		PX4_INFO("Loading geofence from %s", GEOFENCE_FILENAME);
		_geofence.loadFromFile(GEOFENCE_FILENAME);
	}

	params_update();

	// the reposition triplet is only partially populated by reposition commands,
	// reset it so unset fields (yaw, course) are NaN instead of zero
	reset_position_setpoint(_reposition_triplet.previous);
	reset_position_setpoint(_reposition_triplet.current);
	reset_position_setpoint(_reposition_triplet.next);

	/* wakeup source(s) */
	px4_pollfd_struct_t fds[4] {};

	/* Setup of loop */
	fds[0].fd = _local_pos_sub;
	fds[0].events = POLLIN;
	fds[1].fd = _vehicle_status_sub;
	fds[1].events = POLLIN;
	fds[2].fd = _mission_sub;
	fds[2].events = POLLIN;
	fds[3].fd = ORB_SUB_INVALID;
	fds[3].events = POLLIN;

	uint32_t geofence_id{0};
	mission_s mission{};
	bool mission_received{false};
	hrt_abstime last_navigator_update{0};

	// Keep normal Navigator work at the existing 20 Hz local-position cadence.
	static constexpr hrt_abstime kNavigatorUpdatePeriod{50_ms};
	orb_set_interval(_local_pos_sub, static_cast<unsigned>(kNavigatorUpdatePeriod / 1_ms));

	while (!should_exit()) {

		// Poll Dataman only while the full-mission cache has a pending read.
		fds[3].fd = _mission_route_cache.fullMissionResponseSubscription();

		/* wait for up to 1000ms for data */
		int pret = px4_poll(&fds[0], (sizeof(fds) / sizeof(fds[0])), 1000);

		if (pret == 0) {
			/* Let the loop run anyway, don't do `continue` here. */

		} else if (pret < 0) {
			/* this is undesirable but not much we can do - might want to flag unhappy status */
			PX4_ERR("poll error %d, %d", pret, errno);
			px4_usleep(10000);
			continue;
		}

		perf_begin(_loop_perf);

		const bool navigator_input_updated = (fds[0].revents & POLLIN)
						     || (fds[1].revents & POLLIN)
						     || (fds[2].revents & POLLIN);
		const bool minimum_update_due = hrt_elapsed_time(&last_navigator_update) >= kNavigatorUpdatePeriod;
		const bool run_navigator_update = navigator_input_updated || minimum_update_due;

		if (run_navigator_update) {
			last_navigator_update = hrt_absolute_time();
			orb_copy(ORB_ID(vehicle_local_position), _local_pos_sub, &_local_pos);
			orb_copy(ORB_ID(vehicle_status), _vehicle_status_sub, &_vstatus);
		}

		if (fds[2].revents & POLLIN) {
			if (orb_copy(ORB_ID(mission), _mission_sub, &mission) == PX4_OK) {
				mission_received = true;

				if (mission.geofence_id != geofence_id) {
					geofence_id = mission.geofence_id;
					_geofence.updateFence();
				}
			}

		}

		if (mission_received) {
			_mission_route_cache.update(mission);
		}

		// Cache-only wakeups advance the load without running Navigator at Dataman rate.
		if (!run_navigator_update) {
			perf_end(_loop_perf);
			continue;
		}

		/* gps updated */
		if (_vehicle_gnss_sub.updated()) {
			_vehicle_gnss_sub.copy(&_vehicle_gnss);
		}

		/* global position updated */
		if (_global_pos_sub.updated()) {
			_global_pos_sub.copy(&_global_pos);
		}

		/* update last known position with GCS heartbeat */
		for (auto &telemetry_sub : _telemetry_status_subs) {
			telemetry_status_s telemetry;

			if (telemetry_sub.update(&telemetry) && telemetry.heartbeat_type_gcs) {
				_last_pos_with_gcs_heartbeat.lat = _global_pos.lat;
				_last_pos_with_gcs_heartbeat.lon = _global_pos.lon;
				_last_pos_with_gcs_heartbeat.alt = _global_pos.alt;
				_last_pos_with_gcs_heartbeat.yaw = _local_pos.heading;
				break;
			}
		}

		/* check for parameter updates */
		if (_parameter_update_sub.updated()) {
			// clear update
			parameter_update_s pupdate;
			_parameter_update_sub.copy(&pupdate);

			// update parameters from storage
			params_update();
		}

		_land_detected_sub.update(&_land_detected);
		_position_controller_status_sub.update();
		_fw_lateral_guidance_status_sub.update();
		_takeoff_status_sub.update();
		_home_pos_sub.update(&_home_pos);

		vtol_vehicle_status_s vtol_vehicle_status{};

		if (_vtol_vehicle_status_sub.update(&vtol_vehicle_status)) {
			_front_transition_inhibited = vtol_vehicle_status.fixed_wing_system_failure;
		}

		// Handle Vehicle commands
		int vehicle_command_updates = 0;

		while (_wait_for_vehicle_status_timestamp == 0 && _vehicle_command_sub.updated()
		       && (vehicle_command_updates < vehicle_command_s::ORB_QUEUE_LENGTH)) {
			vehicle_command_updates++;
			const unsigned last_generation = _vehicle_command_sub.get_last_generation();

			vehicle_command_s cmd{};
			_vehicle_command_sub.copy(&cmd);

			if (_vehicle_command_sub.get_last_generation() != last_generation + 1) {
				PX4_ERR("vehicle_command lost, generation %d -> %d", last_generation, _vehicle_command_sub.get_last_generation());
			}

			if (cmd.command == vehicle_command_s::VEHICLE_CMD_DO_GO_AROUND) {

				// DO_GO_AROUND is currently handled by the position controller (unacknowledged)
				// TODO: move DO_GO_AROUND handling to navigator
				publish_vehicle_command_ack(cmd, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);

			} else if (cmd.command == vehicle_command_s::VEHICLE_CMD_DO_REPOSITION
				   && _vstatus.arming_state == vehicle_status_s::ARMING_STATE_ARMED
				   && (((uint32_t)cmd.param2 & 1) != 0
				       || _vstatus.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER
				       || _vstatus.nav_state == vehicle_status_s::NAVIGATION_STATE_GOTO)) {
				// Only apply the reposition setpoint when armed and either a mode switch into Hold/Goto was
				// requested (CHANGE_MODE flag) or we're already in Hold/Goto. Otherwise a later switch into
				// Hold/Goto could execute a stale setpoint (loiter.cpp/goto_mode.cpp apply it within a 500ms window).

				// Wait for vehicle_status before handling the next command, otherwise the setpoint could be overwritten
				_wait_for_vehicle_status_timestamp = hrt_absolute_time();

				const bool has_position_target = PX4_ISFINITE(cmd.param5) && PX4_ISFINITE(cmd.param6);
				const bool has_alt_or_heading = PX4_ISFINITE(cmd.param7) || PX4_ISFINITE(cmd.param4);
				const bool change_mode_requested = ((uint32_t)cmd.param2 & 1) != 0;
				const bool in_goto_mode = _vstatus.nav_state == vehicle_status_s::NAVIGATION_STATE_GOTO;
				const bool targets_goto = change_mode_requested
							  ? ((has_position_target || (in_goto_mode && has_alt_or_heading))
							     && _vstatus.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
							     && !_vstatus.in_transition_mode)
							  : in_goto_mode;

				vehicle_global_position_s position_setpoint{};
				float goto_target_alt = NAN;
				float goto_target_heading = NAN;

				if (has_position_target) {
					position_setpoint.lat = cmd.param5;
					position_setpoint.lon = cmd.param6;

				} else if (!(targets_goto && _goto.getTarget(position_setpoint.lat, position_setpoint.lon, goto_target_alt,
						goto_target_heading))) {
					position_setpoint.lat = get_global_position()->lat;
					position_setpoint.lon = get_global_position()->lon;
				}

				if (PX4_ISFINITE(cmd.param7)) {
					position_setpoint.alt = cmd.param7;

				} else {
					// In-place Goto update without altitude: keep the target altitude
					position_setpoint.alt = PX4_ISFINITE(goto_target_alt) ? goto_target_alt : get_global_position()->alt;
				}

				const bool emergency_allows_position = geofence_emer_allows_position(position_setpoint);
				const bool geofence_allows = emergency_allows_position && geofence_cont_allows_position(position_setpoint);

				if (geofence_allows && targets_goto) {
					float cruising_speed = -1.f;

					if (PX4_ISFINITE(cmd.param1) && cmd.param1 > 0.f) {
						cruising_speed = cmd.param1;

					} else if (_navigation_mode == &_goto) {
						cruising_speed = get_cruising_speed();
					}

					// In-place Goto update without heading: keep the target heading
					const float heading = PX4_ISFINITE(cmd.param4) ? cmd.param4 : goto_target_heading;
					_goto.setTarget(position_setpoint.lat, position_setpoint.lon, position_setpoint.alt, heading, cruising_speed);

					_time_loitering_after_gf_breach = 0; // a manual reposition unlatches the post-breach loiter state

				} else if (geofence_allows) {
					position_setpoint_triplet_s *rep = get_reposition_triplet();
					position_setpoint_triplet_s *curr = get_position_setpoint_triplet();

					// store current position as previous position and goal as next
					rep->previous.yaw = get_local_position()->heading;
					rep->previous.lat = get_global_position()->lat;
					rep->previous.lon = get_global_position()->lon;
					rep->previous.alt = get_global_position()->alt;


					rep->current.type = position_setpoint_s::SETPOINT_TYPE_LOITER;

					bool only_alt_change_requested = false;

					// If no argument for ground speed, use default value.
					if (cmd.param1 <= 0 || !PX4_ISFINITE(cmd.param1)) {
						// on entering Loiter mode, reset speed setpoint to default
						if (_navigation_mode != &_loiter) {
							rep->current.cruising_speed = -1.f;

						} else {
							rep->current.cruising_speed = get_cruising_speed();
						}

					} else {
						rep->current.cruising_speed = cmd.param1;
					}

					rep->current.cruising_throttle = get_cruising_throttle();
					rep->current.acceptance_radius = get_acceptance_radius();

					// Go on and check which changes had been requested
					if (PX4_ISFINITE(cmd.param4)) {
						rep->current.yaw = cmd.param4;

					} else {
						rep->current.yaw = NAN;
					}

					if (PX4_ISFINITE(cmd.param5) && PX4_ISFINITE(cmd.param6)) {
						// Position change with optional altitude change
						rep->current.lat = cmd.param5;
						rep->current.lon = cmd.param6;

						if (PX4_ISFINITE(cmd.param7)) {
							rep->current.alt = cmd.param7;

						} else {
							rep->current.alt = get_global_position()->alt;
						}

					} else if (PX4_ISFINITE(cmd.param7) || PX4_ISFINITE(cmd.param4)) {
						// Position is not changing, thus we keep the setpoint
						rep->current.lat = PX4_ISFINITE(curr->current.lat) ? curr->current.lat : get_global_position()->lat;
						rep->current.lon = PX4_ISFINITE(curr->current.lon) ? curr->current.lon : get_global_position()->lon;

						if (PX4_ISFINITE(cmd.param7)) {
							rep->current.alt = cmd.param7;
							only_alt_change_requested = true;

						} else {
							rep->current.alt = get_global_position()->alt;
						}

					} else {
						// All three set to NaN - pause vehicle
						rep->current.alt = get_global_position()->alt;

						// If the vehicle is already established on a circular loiter (orbit), keep that
						// loiter's center and shape instead of re-centering the circle on the current
						// position. This lets a Hold/pause continue the existing orbit. Non-circular
						// patterns (e.g. figure-eight) are not continued: a Hold reverts to a plain
						// loiter circle so we never mix patterns.
						if (is_established_on_loiter(curr->current)) {
							rep->current.lat = curr->current.lat;
							rep->current.lon = curr->current.lon;
							rep->current.loiter_radius = curr->current.loiter_radius;
							rep->current.loiter_pattern = curr->current.loiter_pattern;
							rep->current.loiter_direction_counter_clockwise = curr->current.loiter_direction_counter_clockwise;

						} else if (_vstatus.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
							   && (get_position_setpoint_triplet()->current.type != position_setpoint_s::SETPOINT_TYPE_TAKEOFF)) {

							rep->current.loiter_pattern = position_setpoint_s::LOITER_TYPE_ORBIT;
							preproject_stop_point(rep->current.lat, rep->current.lon);

						} else {
							// For fixedwings we can use the current vehicle's position to define the loiter point
							rep->current.loiter_pattern = position_setpoint_s::LOITER_TYPE_ORBIT;
							rep->current.lat = get_global_position()->lat;
							rep->current.lon = get_global_position()->lon;
						}
					}

					if (only_alt_change_requested) {
						if (PX4_ISFINITE(curr->current.loiter_radius) && curr->current.loiter_radius > FLT_EPSILON) {
							rep->current.loiter_radius = curr->current.loiter_radius;


						} else {
							rep->current.loiter_radius = get_default_loiter_rad();
						}

						if (PX4_ISFINITE(curr->current.loiter_minor_radius) && fabsf(curr->current.loiter_minor_radius) > FLT_EPSILON) {
							rep->current.loiter_minor_radius = curr->current.loiter_minor_radius;

						} else {
							rep->current.loiter_minor_radius = NAN;
						}

						if (PX4_ISFINITE(curr->current.loiter_orientation) && fabsf(curr->current.loiter_minor_radius) > FLT_EPSILON) {
							rep->current.loiter_orientation = curr->current.loiter_orientation;

						} else {
							rep->current.loiter_orientation = 0.0f;
						}

						if (curr->current.loiter_pattern > 0) {
							rep->current.loiter_pattern = curr->current.loiter_pattern;

						} else {
							rep->current.loiter_pattern = position_setpoint_s::LOITER_TYPE_ORBIT;
						}

						rep->current.loiter_direction_counter_clockwise = curr->current.loiter_direction_counter_clockwise;
					}

					rep->previous.timestamp = hrt_absolute_time();

					rep->current.valid = true;
					rep->current.timestamp = hrt_absolute_time();

					rep->next.valid = false;

					_time_loitering_after_gf_breach = 0; // a manual reposition unlatches the post-breach loiter state

				} else if (!emergency_allows_position) {
					mavlink_log_critical(&_mavlink_log_pub, "Reposition is outside the emergency geofence\t");
					events::send(events::ID("navigator_reposition_outside_geofence"), {events::Log::Error, events::LogInternal::Info},
						     "Reposition is outside the emergency geofence");

				} else {
					mavlink_log_critical(&_mavlink_log_pub, "Reposition is outside the contingency geofence\t");
					events::send(events::ID("navigator_reposition_outside_cont_geofence"), {events::Log::Error, events::LogInternal::Info},
						     "Reposition is outside the contingency geofence");
				}

				// CMD_DO_REPOSITION is acknowledged by commander

			} else if (cmd.command == vehicle_command_s::VEHICLE_CMD_DO_CHANGE_ALTITUDE
				   && _vstatus.arming_state == vehicle_status_s::ARMING_STATE_ARMED
				   && (_navigation_mode == &_course
				       || _navigation_mode == &_goto
				       || _vstatus.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER)) {
				// Only update the setpoint if armed and already in a mode that consumes it. Otherwise a later
				// switch into Hold/Goto could execute a stale setpoint (loiter.cpp/goto_mode.cpp apply it within a 500ms window).

				if (_navigation_mode == &_course) {
					// In course mode, update altitude directly (after geofence check)
					float new_alt = PX4_ISFINITE(cmd.param1) ? cmd.param1 : get_global_position()->alt;

					vehicle_global_position_s position_setpoint{};
					position_setpoint.lat = get_global_position()->lat;
					position_setpoint.lon = get_global_position()->lon;
					position_setpoint.alt = new_alt;

					const bool emergency_allows_position = geofence_emer_allows_position(position_setpoint);

					if (emergency_allows_position && geofence_cont_allows_position(position_setpoint)) {
						_course.set_altitude(new_alt);

					} else if (!emergency_allows_position) {
						mavlink_log_critical(&_mavlink_log_pub, "Altitude change is outside the emergency geofence\t");
						events::send(events::ID("navigator_course_change_altitude_outside_geofence"), {events::Log::Error, events::LogInternal::Info},
							     "Altitude change is outside the emergency geofence");

					} else {
						mavlink_log_critical(&_mavlink_log_pub, "Altitude change is outside the contingency geofence\t");
						events::send(events::ID("navigator_course_change_altitude_outside_cont_geofence"), {events::Log::Error, events::LogInternal::Info},
							     "Altitude change is outside the contingency geofence");
					}

					// DO_CHANGE_ALTITUDE is acknowledged by commander

				} else if (_navigation_mode == &_goto) {
					vehicle_global_position_s position_setpoint{};
					float target_alt{NAN};
					float target_heading{NAN};

					if (_goto.getTarget(position_setpoint.lat, position_setpoint.lon, target_alt, target_heading)) {
						position_setpoint.alt = PX4_ISFINITE(cmd.param1) ? cmd.param1 : target_alt;

						const bool emergency_allows_position = geofence_emer_allows_position(position_setpoint);

						if (emergency_allows_position && geofence_cont_allows_position(position_setpoint)) {
							_goto.setAltitude(position_setpoint.alt);

						} else if (!emergency_allows_position) {
							mavlink_log_critical(&_mavlink_log_pub, "Altitude change is outside the emergency geofence\t");
							events::send(events::ID("navigator_goto_change_altitude_outside_geofence"), {events::Log::Error, events::LogInternal::Info},
								     "Altitude change is outside the emergency geofence");

						} else {
							mavlink_log_critical(&_mavlink_log_pub, "Altitude change is outside the contingency geofence\t");
							events::send(events::ID("navigator_goto_change_altitude_outside_cont_geofence"), {events::Log::Error, events::LogInternal::Info},
								     "Altitude change is outside the contingency geofence");
						}
					}

					// DO_CHANGE_ALTITUDE is acknowledged by commander

				} else {

					// A VEHICLE_CMD_DO_CHANGE_ALTITUDE has the exact same effect as a VEHICLE_CMD_DO_REPOSITION with only the altitude
					// field populated, this logic is copied from above.

					// only supports MAV_FRAME_GLOBAL and MAV_FRAMEs with absolute altitude amsl

					vehicle_global_position_s position_setpoint{};
					position_setpoint.lat = get_global_position()->lat;
					position_setpoint.lon = get_global_position()->lon;
					position_setpoint.alt = PX4_ISFINITE(cmd.param1) ? cmd.param1 : get_global_position()->alt;

					// Wait for vehicle_status before handling the next command, otherwise the setpoint could be overwritten
					_wait_for_vehicle_status_timestamp = hrt_absolute_time();

					const bool emergency_allows_position = geofence_emer_allows_position(position_setpoint);

					if (emergency_allows_position && geofence_cont_allows_position(position_setpoint)) {
						position_setpoint_triplet_s *rep = get_reposition_triplet();
						position_setpoint_triplet_s *curr = get_position_setpoint_triplet();

						// store current position as previous position and goal as next
						rep->previous.yaw = get_local_position()->heading;
						rep->previous.lat = get_global_position()->lat;
						rep->previous.lon = get_global_position()->lon;
						rep->previous.alt = get_global_position()->alt;

						rep->current.type = position_setpoint_s::SETPOINT_TYPE_LOITER;

						// on entering Loiter mode, reset speed setpoint to default
						if (_navigation_mode != &_loiter) {
							rep->current.cruising_speed = -1.f;

						} else {
							rep->current.cruising_speed = get_cruising_speed();
						}

						rep->current.cruising_throttle = get_cruising_throttle();
						rep->current.acceptance_radius = get_acceptance_radius();
						rep->current.yaw = NAN;

						// Position is not changing, thus we keep the setpoint
						rep->current.lat = PX4_ISFINITE(curr->current.lat) ? curr->current.lat : get_global_position()->lat;
						rep->current.lon = PX4_ISFINITE(curr->current.lon) ? curr->current.lon : get_global_position()->lon;

						// set the altitude corresponding to command
						rep->current.alt = PX4_ISFINITE(cmd.param1) ? cmd.param1 : get_global_position()->alt;

						if (PX4_ISFINITE(curr->current.loiter_radius) && curr->current.loiter_radius > FLT_EPSILON) {
							rep->current.loiter_radius = curr->current.loiter_radius;

						} else {
							rep->current.loiter_radius = get_default_loiter_rad();
						}

						rep->current.loiter_direction_counter_clockwise = curr->current.loiter_direction_counter_clockwise;

						rep->previous.timestamp = hrt_absolute_time();

						rep->current.valid = true;
						rep->current.timestamp = hrt_absolute_time();

						rep->next.valid = false;

						_time_loitering_after_gf_breach = 0; // a manual reposition unlatches the post-breach loiter state

					} else if (!emergency_allows_position) {
						mavlink_log_critical(&_mavlink_log_pub, "Altitude change is outside the emergency geofence\t");
						events::send(events::ID("navigator_change_altitude_outside_geofence"), {events::Log::Error, events::LogInternal::Info},
							     "Altitude change is outside the emergency geofence");

					} else {
						mavlink_log_critical(&_mavlink_log_pub, "Altitude change is outside the contingency geofence\t");
						events::send(events::ID("navigator_change_altitude_outside_cont_geofence"), {events::Log::Error, events::LogInternal::Info},
							     "Altitude change is outside the contingency geofence");
					}

					// DO_CHANGE_ALTITUDE is acknowledged by commander
				} // else (not course hold)

			} else if (cmd.command == vehicle_command_s::VEHICLE_CMD_GUIDED_CHANGE_HEADING
				   && _vstatus.arming_state == vehicle_status_s::ARMING_STATE_ARMED) {

				uint8_t result{vehicle_command_ack_s::VEHICLE_CMD_RESULT_DENIED};

				// param1: heading type (0 = HEADING_TYPE_COURSE_OVER_GROUND)
				// param2: target bearing [deg, 0=north]
				const bool control_course = (lroundf(cmd.param1) == 0);

				const bool course_supported = _vstatus.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING
							      || _vstatus.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROVER;

				if (course_supported && _navigation_mode == &_course && control_course && PX4_ISFINITE(cmd.param2)) {
					float course_rad = cmd.param2 * M_DEG_TO_RAD_F;

					if (_course.set_course(course_rad)) {
						result = vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED;
					}

					// DENIED if not FW or rover, not in course mode, not correct heading type, or no positioning available
				}

				publish_vehicle_command_ack(cmd, result);

			} else if (cmd.command == vehicle_command_s::VEHICLE_CMD_DO_ORBIT &&
				   get_vstatus()->vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) {

				// for multicopters the orbit command is directly executed by the orbit flighttask

				vehicle_global_position_s position_setpoint{};
				position_setpoint.lat = PX4_ISFINITE(cmd.param5) ? cmd.param5 : get_global_position()->lat;
				position_setpoint.lon = PX4_ISFINITE(cmd.param6) ? cmd.param6 : get_global_position()->lon;
				position_setpoint.alt = PX4_ISFINITE(cmd.param7) ? cmd.param7 : get_global_position()->alt;

				// Wait for vehicle_status before handling the next command, otherwise the setpoint could be overwritten
				_wait_for_vehicle_status_timestamp = hrt_absolute_time();

				const bool emergency_allows_position = geofence_emer_allows_position(position_setpoint);

				if (emergency_allows_position && geofence_cont_allows_position(position_setpoint)) {
					position_setpoint_triplet_s *rep = get_reposition_triplet();
					rep->current.type = position_setpoint_s::SETPOINT_TYPE_LOITER;
					rep->current.loiter_radius = get_default_loiter_rad();
					rep->current.loiter_direction_counter_clockwise = get_default_loiter_CCW();
					rep->current.loiter_orientation = 0.0f;
					rep->current.loiter_pattern = position_setpoint_s::LOITER_TYPE_ORBIT;
					rep->current.cruising_throttle = get_cruising_throttle();

					// on entering Loiter mode, reset speed setpoint to default
					if (_navigation_mode != &_loiter) {
						rep->current.cruising_speed = -1.f;

					} else {
						rep->current.cruising_speed = get_cruising_speed();
					}

					if (PX4_ISFINITE(cmd.param1)) {
						rep->current.loiter_radius = fabsf(cmd.param1);
						rep->current.loiter_direction_counter_clockwise = cmd.param1 < -FLT_EPSILON;
					}

					rep->current.lat = position_setpoint.lat;
					rep->current.lon = position_setpoint.lon;
					rep->current.alt = position_setpoint.alt;

					rep->current.valid = true;
					rep->current.timestamp = hrt_absolute_time();

					_time_loitering_after_gf_breach = 0; // a manual reposition unlatches the post-breach loiter state

				} else if (!emergency_allows_position) {
					mavlink_log_critical(&_mavlink_log_pub, "Orbit is outside the emergency geofence");

				} else {
					mavlink_log_critical(&_mavlink_log_pub, "Orbit is outside the contingency geofence");
				}

			} else if (cmd.command == vehicle_command_s::VEHICLE_CMD_DO_FIGUREEIGHT &&
				   get_vstatus()->vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) {
#ifdef CONFIG_FIGURE_OF_EIGHT
				// Only valid for fixed wing mode

				vehicle_global_position_s position_setpoint{};
				position_setpoint.lat = PX4_ISFINITE(cmd.param5) ? cmd.param5 : get_global_position()->lat;
				position_setpoint.lon = PX4_ISFINITE(cmd.param6) ? cmd.param6 : get_global_position()->lon;
				position_setpoint.alt = PX4_ISFINITE(cmd.param7) ? cmd.param7 : get_global_position()->alt;

				// Wait for vehicle_status before handling the next command, otherwise the setpoint could be overwritten
				_wait_for_vehicle_status_timestamp = hrt_absolute_time();

				const bool emergency_allows_position = geofence_emer_allows_position(position_setpoint);

				if (emergency_allows_position && geofence_cont_allows_position(position_setpoint)) {
					position_setpoint_triplet_s *rep = get_reposition_triplet();
					rep->current.type = position_setpoint_s::SETPOINT_TYPE_LOITER;
					rep->current.loiter_minor_radius = fabsf(get_default_loiter_rad());
					rep->current.loiter_direction_counter_clockwise = get_default_loiter_CCW();
					rep->current.loiter_orientation = 0.0f;
					rep->current.loiter_pattern = position_setpoint_s::LOITER_TYPE_FIGUREEIGHT;
					rep->current.cruising_speed = get_cruising_speed();

					if (PX4_ISFINITE(cmd.param2) && fabsf(cmd.param2) > FLT_EPSILON) {
						rep->current.loiter_minor_radius = fabsf(cmd.param2);
					}

					rep->current.loiter_radius = 2.5f * rep->current.loiter_minor_radius;

					if (PX4_ISFINITE(cmd.param1)) {
						rep->current.loiter_radius = fabsf(cmd.param1);
						rep->current.loiter_direction_counter_clockwise = cmd.param1 < -FLT_EPSILON;
					}

					rep->current.loiter_radius = math::max(rep->current.loiter_radius, 2.0f * rep->current.loiter_minor_radius);

					if (PX4_ISFINITE(cmd.param4)) {
						rep->current.loiter_orientation = cmd.param4;
					}

					rep->current.lat = position_setpoint.lat;
					rep->current.lon = position_setpoint.lon;
					rep->current.alt = position_setpoint.alt;

					rep->current.valid = true;
					rep->current.timestamp = hrt_absolute_time();

					_time_loitering_after_gf_breach = 0; // a manual reposition unlatches the post-breach loiter state

				} else if (!emergency_allows_position) {
					mavlink_log_critical(&_mavlink_log_pub, "Figure 8 is outside the emergency geofence");

				} else {
					mavlink_log_critical(&_mavlink_log_pub, "Figure 8 is outside the contingency geofence");
				}

#endif // CONFIG_FIGURE_OF_EIGHT

			} else if (cmd.command == vehicle_command_s::VEHICLE_CMD_NAV_TAKEOFF) {
				position_setpoint_triplet_s *rep = get_takeoff_triplet();

				// store current position as previous position and goal as next
				rep->previous.yaw = get_local_position()->heading;
				rep->previous.lat = get_global_position()->lat;
				rep->previous.lon = get_global_position()->lon;
				rep->previous.alt = get_global_position()->alt;

				rep->current.loiter_radius = get_default_loiter_rad();
				rep->current.loiter_direction_counter_clockwise = get_default_loiter_CCW();
				rep->current.type = position_setpoint_s::SETPOINT_TYPE_TAKEOFF;
				rep->current.cruising_speed = -1.f; // reset to default

				if (home_global_position_valid()) {

					rep->previous.valid = true;
					rep->previous.timestamp = hrt_absolute_time();

				} else {
					rep->previous.valid = false;
				}

				// Don't set a yaw setpoint for takeoff, as Navigator doesn't handle the yaw reset.
				// The yaw setpoint generation is handled by FlightTaskAuto.
				rep->current.yaw = NAN;

				const bool takeoff_position_valid = PX4_ISFINITE(cmd.param5) && PX4_ISFINITE(cmd.param6)
								    && (fabs(cmd.param5) > DBL_EPSILON || fabs(cmd.param6) > DBL_EPSILON);

				// Fixed-wing: without a takeoff position, a finite yaw field is the course to continue on after the climbout.
				// A takeoff position takes precedence, as many senders leave an unused yaw field at 0.
				const bool hold_course = PX4_ISFINITE(cmd.param4) && !takeoff_position_valid
							 && _vstatus.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING;

				if (takeoff_position_valid) {
					rep->current.lat = cmd.param5;
					rep->current.lon = cmd.param6;

				} else {
					// Use the current position for missing or zero-initialized coordinates
					rep->current.lat = get_global_position()->lat;
					rep->current.lon = get_global_position()->lon;

				}

				rep->current.alt = cmd.param7;

				rep->current.valid = true;
				rep->current.timestamp = hrt_absolute_time();

				rep->next.valid = false;

				// Fixed-wing: vehicle will takeoff towards these coordinates and establish on a loiter there
				_takeoff.setLoiterPosition(hold_course ? matrix::Vector2d(static_cast<double>(NAN), static_cast<double>(NAN))
							   : matrix::Vector2d(cmd.param5, cmd.param6));
				_takeoff.setLoiterAltitudeAmsl(cmd.param7);
				_takeoff.setHoldCourse(hold_course ? matrix::wrap_pi(math::radians(cmd.param4)) : NAN);

				// CMD_NAV_TAKEOFF is acknowledged by commander

#if CONFIG_MODE_NAVIGATOR_VTOL_TAKEOFF

			} else if (cmd.command == vehicle_command_s::VEHICLE_CMD_NAV_VTOL_TAKEOFF) {

				_vtol_takeoff.setTransitionAltitudeAbsolute(cmd.param7);

				// Specified transition direction, otherwise NAN to head for the loiter location
				_vtol_takeoff.setTransitionDirection(std::fabs(cmd.param2 - 3.0f) < FLT_EPSILON ? cmd.param4 : NAN);

				// after the transition the vehicle will establish on a loiter at this position
				_vtol_takeoff.setLoiterLocation(matrix::Vector2d(cmd.param5, cmd.param6));

				// loiter height is the height above takeoff altitude at which the vehicle will establish on a loiter circle
				_vtol_takeoff.setLoiterHeight(cmd.param1);
#endif //CONFIG_MODE_NAVIGATOR_VTOL_TAKEOFF

			} else if (cmd.command == vehicle_command_s::VEHICLE_CMD_DO_LAND_START) {

				// find NAV_CMD_DO_LAND_START in the mission, set it as the current item
				// and switch to Mission mode (this does not arm the vehicle)
				uint8_t result{vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED};

				if (_mission.get_land_start_available()
				    && _mission.set_current_mission_index(_mission.get_land_start_index())) {
					vehicle_command_s vehicle_command{};
					vehicle_command.command = vehicle_command_s::VEHICLE_CMD_SET_NAV_STATE;
					vehicle_command.param1 = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
					publish_vehicle_command(vehicle_command);

				} else {
					PX4_WARN("planned mission landing not available");
					result = vehicle_command_ack_s::VEHICLE_CMD_RESULT_FAILED;
				}

				publish_vehicle_command_ack(cmd, result);

			} else if (cmd.command == vehicle_command_s::VEHICLE_CMD_DO_SET_MISSION_CURRENT) {
				uint8_t result = vehicle_command_ack_s::VEHICLE_CMD_RESULT_DENIED;

				// param2 is a MAV_BOOL: only 0 or 1 are valid values.
				const bool param2_valid = PX4_ISFINITE(cmd.param2)
							  && ((fabsf(cmd.param2) < FLT_EPSILON) || (fabsf(cmd.param2 - 1.f) < FLT_EPSILON));

				// -1 is a valid param1: keep the current mission item unchanged (e.g. to only reset jump counters).
				if (PX4_ISFINITE(cmd.param1) && (cmd.param1 >= -1) && param2_valid) {
					const bool reset_jump_counters = cmd.param2 > 0.5f;

					if (_mission.set_current_mission_index(static_cast<int32_t>(cmd.param1), reset_jump_counters)) {
						result = vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED;

					} else {
						// Sequence number out of range, or no mission / no current mission item.
						result = vehicle_command_ack_s::VEHICLE_CMD_RESULT_FAILED;
					}
				}

				publish_vehicle_command_ack(cmd, result);

			} else if (cmd.command == vehicle_command_s::VEHICLE_CMD_DO_CHANGE_SPEED) {
				if (cmd.param2 > FLT_EPSILON) {
					// XXX not differentiating ground and airspeed yet
					set_cruising_speed(cmd.param2);

				} else {
					reset_cruising_speed();

					/* if no speed target was given try to set throttle */
					if (cmd.param3 > FLT_EPSILON) {
						set_cruising_throttle(cmd.param3 / 100);

					} else {
						set_cruising_throttle();
					}
				}

				// TODO: handle responses for supported DO_CHANGE_SPEED options?
				publish_vehicle_command_ack(cmd, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);

			} else if (cmd.command == vehicle_command_s::VEHICLE_CMD_DO_SET_ROI
				   || cmd.command == vehicle_command_s::VEHICLE_CMD_NAV_ROI
				   || cmd.command == vehicle_command_s::VEHICLE_CMD_DO_SET_ROI_LOCATION
				   || cmd.command == vehicle_command_s::VEHICLE_CMD_DO_SET_ROI_WPNEXT_OFFSET
				   || cmd.command == vehicle_command_s::VEHICLE_CMD_DO_SET_ROI_NONE) {
				_vroi = {};

				switch (cmd.command) {
				case vehicle_command_s::VEHICLE_CMD_DO_SET_ROI:
				case vehicle_command_s::VEHICLE_CMD_NAV_ROI:
					_vroi.mode = cmd.param1;
					break;

				case vehicle_command_s::VEHICLE_CMD_DO_SET_ROI_LOCATION:
					_vroi.mode = vehicle_command_s::VEHICLE_ROI_LOCATION;
					_vroi.lat = cmd.param5;
					_vroi.lon = cmd.param6;
					_vroi.alt = cmd.param7;
					break;

				case vehicle_command_s::VEHICLE_CMD_DO_SET_ROI_WPNEXT_OFFSET:
					_vroi.mode = vehicle_command_s::VEHICLE_ROI_WPNEXT;
					_vroi.pitch_offset = (float)cmd.param5 * M_DEG_TO_RAD_F;
					_vroi.roll_offset = (float)cmd.param6 * M_DEG_TO_RAD_F;
					_vroi.yaw_offset = (float)cmd.param7 * M_DEG_TO_RAD_F;
					break;

				case vehicle_command_s::VEHICLE_CMD_DO_SET_ROI_NONE:
					_vroi.mode = vehicle_command_s::VEHICLE_ROI_NONE;
					break;

				default:
					_vroi.mode = vehicle_command_s::VEHICLE_ROI_NONE;
					break;
				}

				_vroi.timestamp = hrt_absolute_time();

				_vehicle_roi_pub.publish(_vroi);

				publish_vehicle_command_ack(cmd, vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED);

			} else if (cmd.command == vehicle_command_s::VEHICLE_CMD_DO_VTOL_TRANSITION
				   && get_vstatus()->nav_state != vehicle_status_s::NAVIGATION_STATE_AUTO_VTOL_TAKEOFF) {
				// reset cruise speed and throttle to default when transitioning (VTOL Takeoff handles it separately)
				reset_cruising_speed();
				set_cruising_throttle();
			}

			else if (cmd.command == vehicle_command_s::VEHICLE_CMD_DO_AUTOTUNE_ENABLE) {


				if (fabsf(cmd.param1 - 1.f) > FLT_EPSILON) {
					// only support enabling autotune (consistent with autotune module)
					events::send(events::ID("navigator_autotune_unsupported_input"), {events::Log::Warning, events::LogInternal::Warning},
						     "Provided autotune command is not supported. To enable autotune in mission, set param1 to 1");

				} else if (fabsf(cmd.param2) > FLT_EPSILON) {
					// warn user about axis selection
					events::send(events::ID("navigator_autotune_unsupported_ax"), {events::Log::Warning, events::LogInternal::Info},
						     "Autotune axis selection not supported through Mission. Use FW_AT_AXES to set axes for fixed-wing vehicles");
				}
			}
		}

#if CONFIG_NAVIGATOR_ADSB
		/* Check for traffic */
		check_traffic();
#endif // CONFIG_NAVIGATOR_ADSB

		/* Check geofence violation */
		geofence_breach_check();

		/* Do stuff according to navigation state set by commander */
		NavigatorMode *navigation_mode_new{nullptr};

		switch (_vstatus.nav_state) {
		case vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION:
			_pos_sp_triplet_published_invalid_once = false;

			navigation_mode_new = &_mission;

			break;

		case vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER:
			_pos_sp_triplet_published_invalid_once = false;
			navigation_mode_new = &_loiter;
			break;

		case vehicle_status_s::NAVIGATION_STATE_GOTO:
			_pos_sp_triplet_published_invalid_once = false;
			navigation_mode_new = &_goto;
			break;

		case vehicle_status_s::NAVIGATION_STATE_GUIDED_COURSE:
			_pos_sp_triplet_published_invalid_once = false;
			navigation_mode_new = &_course;
			break;

		case vehicle_status_s::NAVIGATION_STATE_AUTO_RTL:

			// If we are already in mission landing, do not switch.
			if (_navigation_mode == &_mission && _mission.isLanding()) {
				navigation_mode_new = &_mission;
				break;

			} else {
				_pos_sp_triplet_published_invalid_once = false;
			}

			navigation_mode_new = &_rtl;

			break;

		case vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF:
			_pos_sp_triplet_published_invalid_once = false;
			navigation_mode_new = &_takeoff;
			break;

#if CONFIG_MODE_NAVIGATOR_VTOL_TAKEOFF

		case vehicle_status_s::NAVIGATION_STATE_AUTO_VTOL_TAKEOFF:
			_pos_sp_triplet_published_invalid_once = false;
			navigation_mode_new = &_vtol_takeoff;
			break;
#endif //CONFIG_MODE_NAVIGATOR_VTOL_TAKEOFF

		case vehicle_status_s::NAVIGATION_STATE_AUTO_LAND:
			_pos_sp_triplet_published_invalid_once = false;
			navigation_mode_new = &_land;
			break;

		case vehicle_status_s::NAVIGATION_STATE_AUTO_PRECLAND:
			_pos_sp_triplet_published_invalid_once = false;
			navigation_mode_new = &_precland;
			_precland.set_mode(PrecLandMode::Required);
			break;

		case vehicle_status_s::NAVIGATION_STATE_MANUAL:
		case vehicle_status_s::NAVIGATION_STATE_ACRO:
		case vehicle_status_s::NAVIGATION_STATE_ALTCTL:
		case vehicle_status_s::NAVIGATION_STATE_ALTITUDE_CRUISE:
		case vehicle_status_s::NAVIGATION_STATE_MANUAL_PARKING:
		case vehicle_status_s::NAVIGATION_STATE_POSCTL:
		case vehicle_status_s::NAVIGATION_STATE_DESCEND:
		case vehicle_status_s::NAVIGATION_STATE_TERMINATION:
		case vehicle_status_s::NAVIGATION_STATE_OFFBOARD:
		case vehicle_status_s::NAVIGATION_STATE_STAB:
		default:
			navigation_mode_new = nullptr;
			break;
		}

		// Do not execute any state machine while we are disarmed
		if (_vstatus.arming_state != vehicle_status_s::ARMING_STATE_ARMED) {
			navigation_mode_new = nullptr;
		}


		// VTOL: transition to hover in Descend mode if force_vtol() is true
		if (_vstatus.nav_state == vehicle_status_s::NAVIGATION_STATE_DESCEND &&
		    _vstatus.is_vtol && _vstatus.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING &&
		    force_vtol()) {
			vehicle_command_s vehicle_command{};
			vehicle_command.command = NAV_CMD_DO_VTOL_TRANSITION;
			vehicle_command.param1 = vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC;
			publish_vehicle_command(vehicle_command);
			mavlink_log_info(&_mavlink_log_pub, "Transition to hover mode and descend.\t");
			events::send(events::ID("navigator_transition_descend"), events::Log::Critical,
				     "Transition to hover mode and descend");
		}

		_navigation_mode = navigation_mode_new;

		if (_wait_for_vehicle_status_timestamp != 0 && _vstatus.timestamp > _wait_for_vehicle_status_timestamp) {
			_wait_for_vehicle_status_timestamp = 0;
		}

		/* iterate through navigation modes and set active/inactive for each */
		for (unsigned int i = 0; i < NAVIGATOR_MODE_ARRAY_SIZE; i++) {
			if (_navigation_mode_array[i]) {
				_navigation_mode_array[i]->run(_navigation_mode == _navigation_mode_array[i]);
			}
		}

		/* if nothing is running, set position setpoint triplet invalid once */
		if (_navigation_mode == nullptr && !_pos_sp_triplet_published_invalid_once) {
			_pos_sp_triplet_published_invalid_once = true;
			reset_triplets();
		}

		if (_pos_sp_triplet_updated) {
			publish_position_setpoint_triplet();
		}

#if defined(CONFIG_MODULES_VISION_TARGET_ESTIMATOR) && CONFIG_MODULES_VISION_TARGET_ESTIMATOR
		// Publish the triplet before the status that allows FlightTask to use it.
		_prec_takeoff.publish_status();
#endif // CONFIG_MODULES_VISION_TARGET_ESTIMATOR

		if (_mission_result_updated) {
			publish_mission_result();
		}

		neutralize_gimbal_if_control_activated();

		publish_navigator_status();

		publish_distance_sensor_mode_request();

		_geofence.run();

#if CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE

		const bool fence_updated = _geofence.consumeFenceUpdated();
		const float margin = geofence_avoidance_margin();

		// Margin is baked into polygons, so a margin change requires rebuilding them.
		const bool margin_changed = fabsf(margin - _last_geofence_avoidance_margin) > FLT_EPSILON;


		using PlannerStatus = GeofenceAvoidancePlanner::Status;

		if (fence_updated || margin_changed) {
			_geofence_avoidance_planner.updateGraphFromGeofence(_geofence, margin);
			const PlannerStatus planner_status = _geofence_avoidance_planner.status();
			_last_geofence_avoidance_margin = margin;

			// Add granularity with more status values / user messages if needed.

			switch (planner_status) {
			case PlannerStatus::BudgetExceeded:
				// Fence is valid, but larger than the node budget configured with GF_AVOID_NODES
				mavlink_log_warning(&_mavlink_log_pub, "Geofence too large for Return avoidance (needs %d of %d nodes), Return will fly directly\t",
						    _geofence_avoidance_planner.requiredNodes(), _geofence_avoidance_planner.maxNodes());
				/* EVENT
				 * @description
				 * The geofence needs more graph nodes than configured with <param>GF_AVOID_NODES</param>.
				 * Return will fly directly to its destination, ignoring the geofence.
				 * Increase <param>GF_AVOID_NODES</param> to at least the required count (reboot required),
				 * or set it to 0 to disable geofence avoidance in Return.
				 */
				events::send<uint16_t, uint16_t>(events::ID("rtl_avoidance_budget_exceeded"), {events::Log::Warning, events::LogInternal::Info},
								 "Geofence too large for Return avoidance (needs {1} of {2} nodes), Return will fly directly",
								 (uint16_t)_geofence_avoidance_planner.requiredNodes(), (uint16_t)_geofence_avoidance_planner.maxNodes());
				break;

			// Failure in building fence graph / path. Collapse to one generic user message. Add granularity if needed.
			case PlannerStatus::OutOfRange:
			case PlannerStatus::Degenerate:
			case PlannerStatus::DijkstraFailed:
				mavlink_log_warning(&_mavlink_log_pub, "Geofence data invalid (code %d), Return will fly directly\t",
						    (int) planner_status);
				events::send<uint8_t>(events::ID("rtl_avoidance_build_failed"), {events::Log::Warning, events::LogInternal::Info},
						      "Geofence data invalid (code {1}), Return will fly directly",
						      (uint8_t)planner_status);
				break;

			default:
				// Not an error, or reported elsewhere
				break;
			}

		} else {

			// Signal status values not related to updating geofence data. Reset status to not spam.
			const PlannerStatus planner_status = _geofence_avoidance_planner.status();

			if (planner_status == PlannerStatus::DestinationInvalid) {
				mavlink_log_warning(&_mavlink_log_pub, "Return destination invalid, not updating\t");
				events::send(
					events::ID("rtl_destination_invalid"),
					events::LogLevels(events::Log::Warning, events::LogInternal::Info),
					"Return destination invalid, not updating"
				);
				_geofence_avoidance_planner.resetStatus();
			}

			if (planner_status == PlannerStatus::DestinationBreachesGeofence) {
				mavlink_log_warning(&_mavlink_log_pub, "Return destination breaches geofence, will fly directly\t");
				events::send(
					events::ID("rtl_destination_breaches"),
					events::LogLevels(events::Log::Warning, events::LogInternal::Info),
					"Return destination breaches geofence, will fly directly"
				);
				_geofence_avoidance_planner.resetStatus();
			}
		}


#endif // CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE

		perf_end(_loop_perf);
	}
}

void Navigator::geofence_breach_check()
{
	static constexpr hrt_abstime GEOFENCE_CHECK_INTERVAL_US = 200_ms;

	// reset the post-breach loiter latch if we left AUTO_LOITER (and 100ms after it was triggered)
	if (_vstatus.nav_state != vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER
	    && hrt_elapsed_time(&_time_loitering_after_gf_breach) > 100_ms) {
		_time_loitering_after_gf_breach = 0;
	}

	if (hrt_elapsed_time(&_last_geofence_check) > GEOFENCE_CHECK_INTERVAL_US) {
		double current_latitude = _global_pos.lat;
		double current_longitude = _global_pos.lon;
		float current_altitude = _global_pos.alt;
		bool global_position_valid = _global_pos.timestamp > 0
					     && hrt_elapsed_time(&_global_pos.timestamp) < 1_s;
		bool have_valid_position_for_breach_check = global_position_valid;

		// relying on raw gps is questionable already, but at least check the basics
		const bool raw_gps_valid =
			hrt_elapsed_time(&_vehicle_gnss.timestamp) < 2_s && _vehicle_gnss.receiver.fix_type >= 2;

		if (_geofence.getSource() == Geofence::GF_SOURCE_GPS) {
			current_latitude = _vehicle_gnss.receiver.latitude;
			current_longitude = _vehicle_gnss.receiver.longitude;
			current_altitude = _vehicle_gnss.receiver.altitude_msl;

			have_valid_position_for_breach_check = raw_gps_valid;
		}

		if (!have_valid_position_for_breach_check) {
			return;
		}

		if (_time_loitering_after_gf_breach > 0) {
			// while loitering after a breach, only allow new triggers to be set, never cleared.
			// Prevents the reposition center from walking outward when the vehicle hovers at the fence boundary.
			_geofence_result.geofence_emer_max_dist_triggered |= !_geofence.isCloserThanMaxDistToHome(current_latitude,
					current_longitude, current_altitude);
			_geofence_result.geofence_emer_max_alt_triggered |= !_geofence.isBelowMaxAltitude(current_altitude);
			_geofence_result.geofence_emer_custom_fence_triggered |= !_geofence.isInsidePolygonOrCircle(current_latitude,
					current_longitude, current_altitude);
			_geofence_result.geofence_cont_max_dist_triggered |= !_geofence.isCloserThanContMaxDistToHome(current_latitude,
					current_longitude);
			_geofence_result.geofence_cont_custom_fence_triggered |= !_geofence.isInsideContGeofence(current_latitude,
					current_longitude);

		} else {
			_geofence_result.geofence_emer_max_dist_triggered = !_geofence.isCloserThanMaxDistToHome(current_latitude,
					current_longitude, current_altitude);
			_geofence_result.geofence_emer_max_alt_triggered = !_geofence.isBelowMaxAltitude(current_altitude);
			_geofence_result.geofence_emer_custom_fence_triggered = !_geofence.isInsidePolygonOrCircle(current_latitude,
					current_longitude, current_altitude);
			_geofence_result.geofence_cont_max_dist_triggered = !_geofence.isCloserThanContMaxDistToHome(current_latitude,
					current_longitude);
			_geofence_result.geofence_cont_custom_fence_triggered = !_geofence.isInsideContGeofence(current_latitude,
					current_longitude);
		}

		const auto now = hrt_absolute_time();

		_last_geofence_check = now;

		_geofence_result.timestamp = now;
		_geofence_result.geofence_emer_action = _geofence.getGeofenceAction();
		_geofence_result.geofence_cont_action = _geofence.getContGeofenceAction();

		const bool breach_emergency = _geofence_result.geofence_emer_max_dist_triggered
					      || _geofence_result.geofence_emer_max_alt_triggered
					      || _geofence_result.geofence_emer_custom_fence_triggered;
		const bool breach_contingency = _geofence_result.geofence_cont_max_dist_triggered
						|| _geofence_result.geofence_cont_custom_fence_triggered;

		// Tell when a breach that Commander reports (action not None) ends while armed. A breach stays set while
		// holding after it, so a loiter circle that crosses back inside sends nothing.
		const bool armed = _vstatus.arming_state == vehicle_status_s::ARMING_STATE_ARMED;
		const bool report_emergency = armed && _geofence_result.geofence_emer_action != geofence_result_s::GF_ACTION_NONE;
		const bool report_contingency = armed && _geofence_result.geofence_cont_action != geofence_result_s::GF_ACTION_NONE;

		if (report_emergency && _geofence_emer_breach_reported && !breach_emergency) {
			mavlink_log_info(&_mavlink_log_pub, "Emergency geofence breach ended\t");
			events::send(events::ID("navigator_gf_emer_breach_ended"), events::Log::Info, "Emergency geofence breach ended");
		}

		if (report_contingency && _geofence_cont_breach_reported && !breach_contingency) {
			mavlink_log_info(&_mavlink_log_pub, "Contingency geofence breach ended\t");
			events::send(events::ID("navigator_gf_cont_breach_ended"), events::Log::Info, "Contingency geofence breach ended");
		}

		_geofence_emer_breach_reported = report_emergency && breach_emergency;
		_geofence_cont_breach_reported = report_contingency && breach_contingency;

		// For the Hold action Navigator sets where to hold, once per breach. The emergency and the contingency
		// geofence each ask for their own breach: a pilot who takes over after the contingency geofence Hold
		// and flies on is held again at the emergency geofence.
		const bool can_hold = global_position_valid && _vstatus.arming_state == vehicle_status_s::ARMING_STATE_ARMED;
		const bool hold_emergency = breach_emergency && !_geofence_emer_reposition_sent && can_hold
					    && _geofence_result.geofence_emer_action == geofence_result_s::GF_ACTION_LOITER;
		const bool hold_contingency = breach_contingency && !_geofence_cont_reposition_sent && can_hold
					      && _geofence_result.geofence_cont_action == geofence_result_s::GF_ACTION_LOITER;

		if (hold_emergency || hold_contingency) {

			// A vehicle that already holds after the contingency geofence breach keeps that position.
			// Holding where it then breaches the emergency geofence would move it out, for example when
			// it overshoots while braking or turning.
			if (_time_loitering_after_gf_breach == 0) {

				const position_setpoint_s current = get_position_setpoint_triplet()->current;
				double loiter_center_lat = _global_pos.lat;
				double loiter_center_lon = _global_pos.lon;

				// if we are established on a loiter, continue loitering
				if (is_established_on_loiter(current)) {
					loiter_center_lat = current.lat;
					loiter_center_lon = current.lon;
				}

				// loiter at the current position; we no longer predict ahead of the vehicle
				position_setpoint_triplet_s *rep = get_reposition_triplet();
				rep->current.timestamp = now;
				rep->current.yaw = NAN;
				rep->current.lat = loiter_center_lat;
				rep->current.lon = loiter_center_lon;
				rep->current.alt = _global_pos.alt;
				rep->current.valid = true;
				rep->current.loiter_radius = get_default_loiter_rad();
				rep->current.type = position_setpoint_s::SETPOINT_TYPE_LOITER;
				rep->current.cruising_throttle = get_cruising_throttle();
				rep->current.acceptance_radius = get_acceptance_radius();
				rep->current.cruising_speed = get_cruising_speed();

				_time_loitering_after_gf_breach = now;
			}
		}

		// Remembered until the breach ends, so that the next breach holds again.
		_geofence_emer_reposition_sent = breach_emergency && (_geofence_emer_reposition_sent || hold_emergency);
		_geofence_cont_reposition_sent = breach_contingency && (_geofence_cont_reposition_sent || hold_contingency);

		_geofence_result_pub.publish(_geofence_result);
	}
}

int Navigator::run_trampoline(int argc, char *argv[])
{
	return ModuleBase::run_trampoline_impl(desc, [](int ac, char *av[]) -> ModuleBase * {
		return Navigator::instantiate(ac, av);
	}, argc, argv);
}

int Navigator::task_spawn(int argc, char *argv[])
{
#if CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE > 0
	// Route planning runs on this task.
	static constexpr int kStackSize = 6000;
#else
	static constexpr int kStackSize = 3584;
#endif // CONFIG_NAVIGATOR_FULL_MISSION_CACHE_SIZE

	desc.task_id = px4_task_spawn_cmd("navigator",
					  SCHED_DEFAULT,
					  SCHED_PRIORITY_NAVIGATION,
					  PX4_STACK_ADJUSTED(kStackSize),
					  (px4_main_t)&run_trampoline,
					  (char *const *)argv);

	if (desc.task_id < 0) {
		desc.task_id = -1;
		return -errno;
	}

	return 0;
}

Navigator *Navigator::instantiate(int argc, char *argv[])
{
	Navigator *instance = new Navigator();

	if (instance == nullptr) {
		PX4_ERR("alloc failed");
	}

	return instance;
}

int Navigator::print_status()
{
	PX4_INFO("Running");

	_geofence.printStatus();
#if CONFIG_NAVIGATOR_ADSB && !defined(CONSTRAINED_FLASH) && !defined(__PX4_NUTTX)
	_detect_and_avoid.print_status();
#endif // CONFIG_NAVIGATOR_ADSB && !CONSTRAINED_FLASH && !__PX4_NUTTX
	return 0;
}

void Navigator::publish_position_setpoint_triplet()
{
	_pos_sp_triplet.timestamp = hrt_absolute_time();
	_pos_sp_triplet_pub.publish(_pos_sp_triplet);
	_pos_sp_triplet_updated = false;
}

float Navigator::get_default_acceptance_radius() const
{
	return _param_nav_acc_rad.get();
}

float Navigator::get_altitude_acceptance_radius()
{
	if (get_vstatus()->vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) {

		const position_setpoint_s &curr_sp = get_position_setpoint_triplet()->current;
		const position_setpoint_s &next_sp = get_position_setpoint_triplet()->next;

		if ((PX4_ISFINITE(curr_sp.alt_acceptance_radius) && curr_sp.alt_acceptance_radius > FLT_EPSILON)) {
			return curr_sp.alt_acceptance_radius;

		} else if (!force_vtol() && next_sp.type == position_setpoint_s::SETPOINT_TYPE_LAND && next_sp.valid) {
			// Use separate (tighter) altitude acceptance for clean altitude starting point before FW landing
			return _param_nav_fw_altl_rad.get();

		} else {
			return _param_nav_fw_alt_rad.get();
		}

	} else if (get_vstatus()->vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROVER) {
		return INFINITY;

	} else {
		float alt_acceptance_radius = _param_nav_mc_alt_rad.get();
		const position_setpoint_s &curr_sp = get_position_setpoint_triplet()->current;

		if (PX4_ISFINITE(curr_sp.alt_acceptance_radius) && curr_sp.alt_acceptance_radius > FLT_EPSILON) {
			alt_acceptance_radius = curr_sp.alt_acceptance_radius;

		}

		return alt_acceptance_radius;
	}
}

void Navigator::reset_triplets()
{
	reset_position_setpoint(_pos_sp_triplet.previous);
	reset_position_setpoint(_pos_sp_triplet.current);
	reset_position_setpoint(_pos_sp_triplet.next);

	_pos_sp_triplet_updated = true;
}

void Navigator::reset_position_setpoint(position_setpoint_s &sp)
{
	sp = position_setpoint_s{};
	sp.timestamp = hrt_absolute_time();
	sp.lat = static_cast<double>(NAN);
	sp.lon = static_cast<double>(NAN);
	sp.yaw = NAN;
	sp.course = NAN;
	sp.loiter_radius = get_default_loiter_rad();
	sp.acceptance_radius = get_default_acceptance_radius();
	sp.cruising_speed = get_cruising_speed();
	sp.cruising_throttle = get_cruising_throttle();
	sp.valid = false;
	sp.type = position_setpoint_s::SETPOINT_TYPE_IDLE;
	sp.loiter_direction_counter_clockwise = false;
}

float Navigator::get_cruising_throttle()
{
	/* Return the mission-requested cruise speed, or default FW_THR_TRIM value */
	if (_mission_throttle > FLT_EPSILON) {
		return _mission_throttle;

	} else {
		return NAN;
	}
}

float Navigator::get_acceptance_radius() const
{
	float acceptance_radius = get_default_acceptance_radius(); // the value specified in the parameter NAV_ACC_RAD

	// for fixed-wing and rover, return the max of NAV_ACC_RAD and the controller acceptance radius (e.g. navigation switch distance)
	if (_vstatus.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) {

		const fixed_wing_lateral_guidance_status_s &fw_guidance_status = _fw_lateral_guidance_status_sub.get();

		if (PX4_ISFINITE(fw_guidance_status.switch_distance) && fw_guidance_status.timestamp != 0) {
			acceptance_radius = math::max(acceptance_radius, fw_guidance_status.switch_distance);
		}

	} else if (_vstatus.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROVER) {

		const position_controller_status_s &pos_ctrl_status = _position_controller_status_sub.get();

		if (PX4_ISFINITE(pos_ctrl_status.acceptance_radius) && pos_ctrl_status.timestamp != 0) {
			acceptance_radius = math::max(acceptance_radius, pos_ctrl_status.acceptance_radius);
		}
	}

	return acceptance_radius;
}

bool Navigator::is_established_on_loiter(const position_setpoint_s &sp) const
{
	if (!sp.valid
	    || sp.type != position_setpoint_s::SETPOINT_TYPE_LOITER
	    || sp.loiter_pattern != position_setpoint_s::LOITER_TYPE_ORBIT) {
		return false;
	}

	const float dist_to_center = get_distance_to_next_waypoint(sp.lat, sp.lon, _global_pos.lat, _global_pos.lon);

	return dist_to_center <= (get_acceptance_radius() + fabsf(sp.loiter_radius));
}

bool Navigator::get_yaw_to_be_accepted(float mission_item_yaw)
{
	float yaw = mission_item_yaw;

	return PX4_ISFINITE(yaw);
}

void Navigator::load_fence_from_file(const char *filename)
{
	_geofence.loadFromFile(filename);
}

#if CONFIG_NAVIGATOR_ADSB_FAKE_TRAFFIC
void Navigator::run_fake_traffic(DetectAndAvoid::FakeTraffMode mode)
{
	_detect_and_avoid.run_fake_traffic(mode, get_global_position()->lat, get_global_position()->lon,
					   get_global_position()->alt);
}

void Navigator::stop_fake_traffic()
{
	_detect_and_avoid.stop_fake_traffic();
}
#endif // CONFIG_NAVIGATOR_ADSB_FAKE_TRAFFIC

#if CONFIG_NAVIGATOR_ADSB
void Navigator::check_traffic()
{
	_detect_and_avoid.on_active();
}
#endif // CONFIG_NAVIGATOR_ADSB

bool Navigator::fw_climbout_completed(float fallback_altitude_amsl)
{
	if (_pos_sp_triplet.current.type != position_setpoint_s::SETPOINT_TYPE_TAKEOFF) {
		// no takeoff is being flown, for example because the mode was entered while already in air,
		// so the mode manager does not report anything and the altitude decides as it did before
		return _global_pos.alt >= fallback_altitude_amsl;
	}

	fixed_wing_takeoff_status_s fixed_wing_takeoff_status;

	if (_fw_takeoff_status_sub.copy(&fixed_wing_takeoff_status)) {
		// the report has to be newer than the setpoint, as it could otherwise still refer to a previous takeoff
		return fixed_wing_takeoff_status.climbout_completed
		       && fixed_wing_takeoff_status.timestamp > _pos_sp_triplet.timestamp;
	}

	return false;
}

bool Navigator::abort_landing()
{
	// only abort if currently landing and position controller status updated
	bool should_abort = false;

	if (_pos_sp_triplet.current.valid
	    && _pos_sp_triplet.current.type == position_setpoint_s::SETPOINT_TYPE_LAND) {

		if (_pos_ctrl_landing_status_sub.updated()) {
			position_controller_landing_status_s landing_status{};

			// landing status from position controller must be newer than navigator's last position setpoint
			if (_pos_ctrl_landing_status_sub.copy(&landing_status)) {
				if (landing_status.timestamp > _pos_sp_triplet.timestamp) {
					should_abort = (landing_status.abort_status > 0);
				}
			}
		}
	}

	return should_abort;
}

bool Navigator::force_vtol()
{
	return _vstatus.is_vtol &&
	       (_vstatus.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING || _vstatus.in_transition_to_fw)
	       && _param_nav_force_vt.get();
}

int Navigator::custom_command(int argc, char *argv[])
{
	if (!is_running(desc)) {
		print_usage("not running");
		return 1;
	}

	if (!strcmp(argv[0], "fencefile")) {
		get_instance<Navigator>(desc)->load_fence_from_file(GEOFENCE_FILENAME);
		return 0;
	}

#if CONFIG_NAVIGATOR_ADSB_FAKE_TRAFFIC

	if (!strcmp(argv[0], "fake_traffic")) {
		DetectAndAvoid::FakeTraffMode mode = DetectAndAvoid::FakeTraffMode::kUniqueIds;

		if (argc > 1) {
			const char *const argument = argv[1];

			if (!strcmp(argument, "help")) {
				return print_fake_traffic_usage();
			}

			if (!strcmp(argument, "stop")) {
				if (argc > 2) {
					return print_fake_traffic_usage("fake_traffic stop takes no extra arguments");
				}

				get_instance<Navigator>(desc)->stop_fake_traffic();
				PX4_INFO("DAA: fake traffic stopped");
				return 0;
			}

			if (!parse_fake_traffic_mode(argument, mode)) {
				return print_fake_traffic_usage("unknown fake_traffic mode");
			}
		}

		get_instance<Navigator>(desc)->run_fake_traffic(mode);

		return 0;
	}

#endif // CONFIG_NAVIGATOR_ADSB_FAKE_TRAFFIC

	return print_usage("unknown command");
}

void Navigator::publish_mission_result()
{
	_mission_result.timestamp = hrt_absolute_time();

	/* lazily publish the mission result only once available */
	_mission_result_pub.publish(_mission_result);

	/* reset some of the flags */
	_mission_result.item_do_jump_changed = false;
	_mission_result.item_changed_index = 0;
	_mission_result.item_do_jump_remaining = 0;

	_mission_result_updated = false;
}

void Navigator::set_mission_failure_heading_timeout()
{
	if (!_mission_result.failure) {
		_mission_result.failure = true;
		set_mission_result_updated();
		mavlink_log_critical(&_mavlink_log_pub, "unable to reach heading within timeout\t");
		events::send(events::ID("navigator_mission_failure_heading"), events::Log::Critical,
			     "Mission failure: unable to reach heading within timeout");
	}
}

void Navigator::trigger_hagl_failsafe(const uint8_t nav_state)
{
	if ((_navigator_status.failure != navigator_status_s::FAILURE_HAGL) || _navigator_status.nav_state != nav_state) {
		_navigator_status.failure = navigator_status_s::FAILURE_HAGL;
		_navigator_status.nav_state = nav_state;

		_navigator_status_updated = true;
	}
}

void Navigator::publish_navigator_status()
{
	uint8_t current_nav_state = _vstatus.nav_state;

	if (_navigation_mode != nullptr) {
		current_nav_state = _navigation_mode->getNavigatorStateId();
	}

	if (_navigator_status.nav_state != current_nav_state) {
		_navigator_status.nav_state = current_nav_state;
		_navigator_status.failure = navigator_status_s::FAILURE_NONE;
		_navigator_status_updated = true;
	}

	if (_navigator_status_updated
	    || (hrt_elapsed_time(&_last_navigator_status_publication) > 500_ms)) {
		_navigator_status.timestamp = hrt_absolute_time();
		_navigator_status_pub.publish(_navigator_status);

		_navigator_status_updated = false;
		_last_navigator_status_publication = hrt_absolute_time();
	}
}

void Navigator::publish_vehicle_command(vehicle_command_s &vehicle_command)
{
	vehicle_command.timestamp = hrt_absolute_time();
	vehicle_command.source_system = _vstatus.system_id;
	vehicle_command.source_component = _vstatus.component_id;
	vehicle_command.target_system = _vstatus.system_id;
	vehicle_command.confirmation = false;
	vehicle_command.from_external = false;

	// The camera commands are not processed on the autopilot but will be
	// sent to the mavlink links to other components.
	// The target component is the camera id set in the mission item, if any.
	switch (vehicle_command.command) {
	case NAV_CMD_IMAGE_START_CAPTURE:
		// Target id from param 1 (read before the params are overwritten below)
		vehicle_command.target_component = camera_target_component(vehicle_command.param1, COMPONENT_ID_CAMERA);

		if (static_cast<int>(vehicle_command.param3) == 1) {
			// When sending a single capture we need to include the sequence number, thus camera_trigger needs to handle this command
			vehicle_command.command = vehicle_command_s::VEHICLE_CMD_DO_DIGICAM_CONTROL;
			vehicle_command.param1 = 0.f; // Session control hide lens
			vehicle_command.param2 = 0.f; // Zoom absolute position
			vehicle_command.param3 = 0.f; // Zoom step
			vehicle_command.param4 = 0.f; // Focus lock
			vehicle_command.param5 = 1.; // Shoot command
			vehicle_command.param6 = 0.; // Command identity
			vehicle_command.param7 = 0.f; // Shot identifier

		} else {
			// We are only capturing multiple if param3 is 0 or > 1.
			// For multiple pictures the sequence number does not need to be included, thus there is no need to go through camera_trigger
			_is_capturing_images = true;
			_capturing_camera_component_id = vehicle_command.target_component;
		}

		break;

	case NAV_CMD_IMAGE_STOP_CAPTURE:
		_is_capturing_images = false;
		vehicle_command.target_component = camera_target_component(vehicle_command.param1, COMPONENT_ID_CAMERA);
		break;

	case NAV_CMD_SET_CAMERA_MODE:
	case NAV_CMD_SET_CAMERA_SOURCE:
		// Target id from param 1
		vehicle_command.target_component = camera_target_component(vehicle_command.param1, COMPONENT_ID_CAMERA);
		break;

	case NAV_CMD_VIDEO_STOP_CAPTURE:
		// Target id from param 2
		vehicle_command.target_component = camera_target_component(vehicle_command.param2, COMPONENT_ID_CAMERA);
		break;

	case NAV_CMD_VIDEO_START_CAPTURE:
	case NAV_CMD_SET_CAMERA_ZOOM:
	case NAV_CMD_SET_CAMERA_FOCUS:
		// Target id from param 3
		vehicle_command.target_component = camera_target_component(vehicle_command.param3, COMPONENT_ID_CAMERA);
		break;

	// The trigger commands are also handled by camera_trigger on the autopilot,
	// so they are broadcast unless a camera id is set.
	case NAV_CMD_DO_SET_CAM_TRIGG_INTERVAL:
		// Target id from param 3
		vehicle_command.target_component = camera_target_component(vehicle_command.param3, COMPONENT_ID_ALL);
		break;

	case NAV_CMD_DO_SET_CAM_TRIGG_DIST:
	case NAV_CMD_DO_TRIGGER_CONTROL:
		// Target id from param 4
		vehicle_command.target_component = camera_target_component(vehicle_command.param4, COMPONENT_ID_ALL);
		break;

	default:
		vehicle_command.target_component = COMPONENT_ID_ALL;
		break;
	}

	_vehicle_cmd_pub.publish(vehicle_command);
}

void Navigator::publish_distance_sensor_mode_request()
{
	// Send request to enable distance sensor when in the landing phase of a mission or Return
	if (((_navigation_mode == &_rtl) && _rtl.isLanding()) || ((_navigation_mode == &_mission) && _mission.isLanding())) {

		if (_distance_sensor_mode_change_request_pub.get().request_on_off !=
		    distance_sensor_mode_change_request_s::REQUEST_ON) {

			_distance_sensor_mode_change_request_pub.get().timestamp = hrt_absolute_time();
			_distance_sensor_mode_change_request_pub.get().request_on_off =
				distance_sensor_mode_change_request_s::REQUEST_ON;
			_distance_sensor_mode_change_request_pub.update();
		}

	} else if (_distance_sensor_mode_change_request_pub.get().request_on_off !=
		   distance_sensor_mode_change_request_s::REQUEST_OFF) {

		_distance_sensor_mode_change_request_pub.get().timestamp = hrt_absolute_time();
		_distance_sensor_mode_change_request_pub.get().request_on_off =
			distance_sensor_mode_change_request_s::REQUEST_OFF;
		_distance_sensor_mode_change_request_pub.update();
	}
}

void Navigator::publish_vehicle_command_ack(const vehicle_command_s &cmd, uint8_t result)
{
	vehicle_command_ack_s command_ack = {};

	command_ack.timestamp = hrt_absolute_time();
	command_ack.command = cmd.command;
	command_ack.target_system = cmd.source_system;
	command_ack.target_component = cmd.source_component;
	command_ack.from_external = false;

	command_ack.result = result;
	command_ack.result_param1 = 0;
	command_ack.result_param2 = 0;

	_vehicle_cmd_ack_pub.publish(command_ack);
}

void Navigator::acquire_gimbal_control()
{
	vehicle_command_s vehicle_command{};
	vehicle_command.command = vehicle_command_s::VEHICLE_CMD_DO_GIMBAL_MANAGER_CONFIGURE;
	vehicle_command.param1 = _vstatus.system_id; // Take primary control
	vehicle_command.param2 = _vstatus.component_id;
	vehicle_command.param3 = -1.f; // Leave secondary control unchanged
	vehicle_command.param4 = -1.f;
	publish_vehicle_command(vehicle_command);
}

void Navigator::release_gimbal_control()
{
	vehicle_command_s vehicle_command{};
	vehicle_command.command = vehicle_command_s::VEHICLE_CMD_DO_GIMBAL_MANAGER_CONFIGURE;
	vehicle_command.param1 = -3.f; // Remove primary control if it was taken
	vehicle_command.param2 = -3.f;
	vehicle_command.param3 = -1.f; // Leave secondary control unchanged
	vehicle_command.param4 = -1.f;
	publish_vehicle_command(vehicle_command);
}


void
Navigator::stop_capturing_images()
{
	if (_is_capturing_images) {
		vehicle_command_s vehicle_command{};
		vehicle_command.command = NAV_CMD_IMAGE_STOP_CAPTURE;
		vehicle_command.param1 = _capturing_camera_component_id; // Camera that was started
		publish_vehicle_command(vehicle_command);

		// _is_capturing_images is reset inside publish_vehicle_command.
	}
}

bool Navigator::geofence_emer_allows_position(const vehicle_global_position_s &pos)
{
	if ((_geofence.getGeofenceAction() != geofence_result_s::GF_ACTION_NONE) &&
	    (_geofence.getGeofenceAction() != geofence_result_s::GF_ACTION_WARN)) {

		if (PX4_ISFINITE(pos.lat) && PX4_ISFINITE(pos.lon) && PX4_ISFINITE(pos.alt)) {
			return _geofence.checkPointAgainstAllGeofences(pos.lat, pos.lon, pos.alt);
		}
	}

	return true;
}

bool Navigator::geofence_cont_allows_position(const vehicle_global_position_s &pos)
{
	if ((_geofence.getContGeofenceAction() != geofence_result_s::GF_ACTION_NONE) &&
	    (_geofence.getContGeofenceAction() != geofence_result_s::GF_ACTION_WARN)) {

		if (PX4_ISFINITE(pos.lat) && PX4_ISFINITE(pos.lon)) {
			return _geofence.isCloserThanContMaxDistToHome(pos.lat, pos.lon)
			       && _geofence.isInsideContGeofence(pos.lat, pos.lon);
		}
	}

	return true;
}

#if CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE
float Navigator::geofence_avoidance_margin() const
{
	// These margins should be above the horizontal tracking error that can be expected for each vehicle type.
	// If re-using the enlarged polygons for a predictive geofence failsafe feature, additionally ensure
	// that the margin is large enough to turn around / stop / carry out the desired failsafe action in time.

	// Return also keeps the contingency geofence margin, so its route does not trigger GF_CONT_ACTION.
	const float contingency_margin = _geofence.getContGeofencePlanMargin();

	if (_vstatus.is_vtol || _vstatus.vehicle_type == vehicle_status_s::VEHICLE_TYPE_FIXED_WING) {

		// Use FW loiter radius even for VTOL in MC -- changing the
		// margin on transition is confusing and RTLing in MC as a VTOL
		// is a very rare edge case
		return contingency_margin + get_default_loiter_rad();
	}

	// MC, rover, unspecified
	return contingency_margin + 2.0f * get_default_acceptance_radius();
}
#endif // CONFIG_NAVIGATOR_GEOFENCE_AVOIDANCE

void Navigator::preproject_stop_point(double &lat, double &lon)
{
	// For multirotors we need to account for the braking distance, otherwise the vehicle will overshoot and go back
	const float course_over_ground = atan2f(_local_pos.vy, _local_pos.vx);

	// predict braking distance

	const float velocity_hor_abs = sqrtf(_local_pos.vx * _local_pos.vx + _local_pos.vy * _local_pos.vy);

	const float multirotor_braking_distance = math::trajectory::computeBrakingDistanceFromVelocity(velocity_hor_abs,
			_param_mpc_jerk_auto, _param_mpc_acc_hor, 0.6f * _param_mpc_jerk_auto);

	waypoint_from_heading_and_distance(get_global_position()->lat, get_global_position()->lon, course_over_ground,
					   multirotor_braking_distance, &lat, &lon);
}

void Navigator::mode_completed(uint8_t nav_state, uint8_t result)
{
	mode_completed_s mode_completed{};
	mode_completed.timestamp = hrt_absolute_time();
	mode_completed.result = result;
	mode_completed.nav_state = nav_state;
	_mode_completed_pub.publish(mode_completed);
}


void Navigator::disable_camera_trigger()
{
	// Disable camera trigger
	vehicle_command_s vehicle_command{};
	vehicle_command.command = vehicle_command_s::VEHICLE_CMD_DO_TRIGGER_CONTROL;
	// Pause trigger
	vehicle_command.param1 = -1.f;
	vehicle_command.param3 = 1.f;
	publish_vehicle_command(vehicle_command);
}

void Navigator::set_gimbal_neutral()
{
	vehicle_command_s vehicle_command{};
	vehicle_command.command = vehicle_command_s::VEHICLE_CMD_DO_GIMBAL_MANAGER_PITCHYAW;
	vehicle_command.param1 = NAN; // Don't set any angles
	vehicle_command.param2 = NAN;
	vehicle_command.param3 = NAN; // Don't set any angular velocities
	vehicle_command.param4 = NAN;
	vehicle_command.param5 = gimbal_manager_set_attitude_s::GIMBAL_MANAGER_FLAGS_NEUTRAL;
	publish_vehicle_command(vehicle_command);
}

void Navigator::activate_set_gimbal_neutral_timer(const hrt_abstime timestamp)
{
	if (_gimbal_neutral_activation_time == UINT64_MAX) {
		_gimbal_neutral_activation_time = timestamp;
	}
}

void Navigator::neutralize_gimbal_if_control_activated()
{
	const hrt_abstime now{hrt_absolute_time()};

	// The time delay must be sufficiently long to allow flight tasks to complete its
	// destruction and release gimbal control before the navigator takes control of the gimbal.
	if (_gimbal_neutral_activation_time != UINT64_MAX && now > _gimbal_neutral_activation_time + 250_ms) {
		acquire_gimbal_control();
		set_gimbal_neutral();
		release_gimbal_control();
		_gimbal_neutral_activation_time = UINT64_MAX;
	}
}

void Navigator::sendWarningDescentStoppedDueToTerrain()
{
	mavlink_log_critical(&_mavlink_log_pub, "Terrain collision risk, descent is stopped\t");
	events::send(events::ID("navigator_terrain_collision_risk"), events::Log::Critical,
		     "Terrain collision risk, descent is stopped");
}

int Navigator::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Module that is responsible for autonomous flight modes. This includes missions (read from dataman),
takeoff and Return.
It is also responsible for geofence violation checking.

### Implementation
The different internal modes are implemented as separate classes that inherit from a common base class `NavigatorMode`.
The member `_navigation_mode` contains the current active mode.

Navigator publishes position setpoint triplets (`position_setpoint_triplet_s`), which are then used by the position
controller.

)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("navigator", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_COMMAND_DESCR("fencefile", "load a geofence file from SD card, stored at etc/geofence.txt");
#if CONFIG_NAVIGATOR_ADSB_FAKE_TRAFFIC
	PRINT_MODULE_USAGE_COMMAND_DESCR("fake_traffic", "run synthetic DAA traffic; use 'navigator fake_traffic help'");
#endif // CONFIG_NAVIGATOR_ADSB_FAKE_TRAFFIC
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

/**
 * navigator app start / stop handling function
 *
 * @ingroup apps
 */
extern "C" __EXPORT int navigator_main(int argc, char *argv[])
{
	return ModuleBase::main(Navigator::desc, argc, argv);
}
