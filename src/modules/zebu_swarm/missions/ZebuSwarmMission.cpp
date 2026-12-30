#include "ZebuSwarmMission.hpp"

#include <modules/commander/px4_custom_mode.h>
#include <px4_platform_common/log.h>

using Drone = zebu::Peer;
using Status = vehicle_status_s;
using Command = vehicle_command_s;
using matrix::Vector2f;
using zebu::PeerTimeout;
using zebu::MaxPositionError;

namespace
{
constexpr uint8_t SourceComponent = 192;
constexpr uint64_t LandTimeout = 2500000; // The land detector republishes once per second when unchanged.

bool position_valid(uint64_t now, const vehicle_global_position_s &global, const vehicle_local_position_s &local)
{
	return zebu::fresh(global.timestamp, now, PeerTimeout) && zebu::fresh(local.timestamp, now, PeerTimeout)
	       && global.lat_lon_valid && global.alt_valid && local.xy_valid && local.z_valid && local.xy_global && local.z_global
	       && local.v_xy_valid && local.v_z_valid && !local.dead_reckoning
	       && PX4_ISFINITE(global.lat) && PX4_ISFINITE(global.lon) && PX4_ISFINITE(global.alt)
	       && global.eph >= 0.f && global.eph <= MaxPositionError && PX4_ISFINITE(local.ref_lat)
	       && PX4_ISFINITE(local.ref_lon) && PX4_ISFINITE(local.ref_alt)
	       && PX4_ISFINITE(local.x) && PX4_ISFINITE(local.y) && PX4_ISFINITE(local.z)
	       && PX4_ISFINITE(local.vx) && PX4_ISFINITE(local.vy) && PX4_ISFINITE(local.vz);
}
}

void ZebuSwarmMission::enter(Phase phase, uint64_t now)
{
	_phase = phase;
	_since = now;
	PX4_INFO("mission %lu phase %u", (unsigned long)_mission_id, (unsigned)phase);
}

bool ZebuSwarmMission::prepare(const zebu_swarm_mission_command_s &goal, const Config &config,
			       const vehicle_global_position_s &global, const vehicle_local_position_s &local, const Status &status, uint64_t now)
{
	const float height = goal.target_height * 0.001f;

	if (!_peers.roster().valid() || !(config.max_agl >= 2.f && config.max_agl <= 120.f) || config.range < 5 || config.range > 500
	    || goal.target_height < 2000 || goal.target_height > lroundf(config.max_agl * 1000.f)
	    || !position_valid(now, global, local)
	    || !zebu::fresh(status.timestamp, now, PeerTimeout) || !status.pre_flight_checks_pass || status.failsafe
	    || status.vehicle_type != Status::VEHICLE_TYPE_ROTARY_WING || status.is_vtol
	    || status.arming_state != Status::ARMING_STATE_DISARMED || !zebu::fresh(_land.timestamp, now, LandTimeout)
	    || !_land.landed || status.nav_state == Status::NAVIGATION_STATE_OFFBOARD) {
		return false;
	}

	_projection.initReference(local.ref_lat, local.ref_lon);
	_projection.project(goal.target_lat * 1e-7, goal.target_lon * 1e-7, _target(0), _target(1));
	_coordinated = goal.target_system == 0;

	// An addressed goal can be range-checked before advertising Ready.
	if (!_coordinated && !_route.plan(Vector2f(local.x, local.y), _target, config.range)) {
		return false;
	}

	_range = config.range;
	_height = height;
	_launch_z = local.z;
	_takeoff_altitude = global.alt + height;
	_planned = !_coordinated;
	_mission_id = goal.mission_id;
	_ref_timestamp = local.ref_timestamp;
	_xy_reset = local.xy_reset_counter;
	_z_reset = local.z_reset_counter;
	_initial_mode = status.nav_state_user_intention;
	_takeoff_seen = false;
	_mode_requested = false;
	_post_landing_hold_requested = false;
	_last_command = 0;
	_drop_time = 0;
	_drop_acked = false;
	_yaw = NAN;
	enter(Phase::Ready, now);
	return true;
}

bool ZebuSwarmMission::send_command(uint64_t now, const Status &status, uint16_t id,
				    float param1, float param2, float param3, float altitude)
{
	Command command{};
	command.timestamp = now;
	command.command = id;
	command.param1 = param1;
	command.param2 = param2;
	command.param3 = param3;
	command.param4 = NAN;
	command.param5 = NAN;
	command.param6 = NAN;
	command.param7 = altitude;
	command.target_system = status.system_id;
	command.target_component = status.component_id;
	command.source_system = status.system_id;
	command.source_component = SourceComponent;
	command.from_external = true;
	_last_command = id;
	_command_time = now;
	return _commands.publish(command);
}

bool ZebuSwarmMission::command_rejected(const Status &status)
{
	vehicle_command_ack_s ack{};

	for (unsigned i = 0; i < vehicle_command_ack_s::ORB_QUEUE_LENGTH && _ack_sub.update(&ack); ++i) {
		if (_last_command && ack.command == _last_command && ack.timestamp >= _command_time
		    && ack.target_system == status.system_id && ack.target_component == SourceComponent) {
			if (ack.result != vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED
			    && ack.result != vehicle_command_ack_s::VEHICLE_CMD_RESULT_IN_PROGRESS) {
				return true;
			}

			if (ack.result == vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED) {
				_last_command = 0;
			}
		}
	}

	return false;
}

void ZebuSwarmMission::abort(uint64_t now, const Status &status, const char *reason, bool request_recovery)
{
	PX4_WARN("mission %lu aborted: %s", (unsigned long)_mission_id, reason);

	if (request_recovery && !status.failsafe && status.arming_state == Status::ARMING_STATE_ARMED) {
		if (status.nav_state == Status::NAVIGATION_STATE_OFFBOARD
		    && status.nav_state_user_intention == Status::NAVIGATION_STATE_OFFBOARD) {
			send_command(now, status, Command::VEHICLE_CMD_DO_SET_MODE, 1.f, PX4_CUSTOM_MAIN_MODE_AUTO,
				     PX4_CUSTOM_SUB_MODE_AUTO_LOITER);

		} else if (_phase == Phase::Takeoff && status.nav_state == Status::NAVIGATION_STATE_AUTO_TAKEOFF
			   && status.nav_state_user_intention == Status::NAVIGATION_STATE_AUTO_TAKEOFF) {
			send_command(now, status, Command::VEHICLE_CMD_NAV_LAND);

		} else if (_phase == Phase::Arming && status.nav_state_user_intention == _initial_mode && _land.landed
			   && zebu::fresh(_land.timestamp, now, LandTimeout)) {
			send_command(now, status, Command::VEHICLE_CMD_COMPONENT_ARM_DISARM, 0.f, 0.f);
		}
	}

	enter(Phase::Aborted, now);
}

void ZebuSwarmMission::update(bool enabled, const Config &config, const vehicle_global_position_s &global,
			      const vehicle_local_position_s &local, const Status &status)
{
	_land_sub.update(&_land);
	_home_sub.update(&_home);
	const zebu::Roster roster{config.first_system, config.count, status.system_id - config.first_system};
	_peers.update(roster, active());
	zebu_swarm_mission_command_s goal{};

	if (_command.read(status.system_id, _mission_id, goal) && enabled && !active()) {
		if (!prepare(goal, config, global, local, status, hrt_absolute_time())) {
			PX4_WARN("mission %lu rejected: launch checks", (unsigned long)goal.mission_id);
		}
	}

	const uint64_t now = hrt_absolute_time();

	if (!active()) {
		return;
	}

	const bool armed = status.arming_state == Status::ARMING_STATE_ARMED;
	const bool offboard = status.nav_state == Status::NAVIGATION_STATE_OFFBOARD;
	const bool feedback = zebu::fresh(status.timestamp, now, PeerTimeout);
	const bool land_feedback = zebu::fresh(_land.timestamp, now, LandTimeout);
	const bool landed = land_feedback && _land.landed;
	const uint64_t elapsed = now - _since;

	if (_phase == Phase::Recovery && feedback && !armed && landed) {
		// Commander can restore the previous Offboard intention after automatic disarm.
		// Leave the aircraft in a mode that can accept the next normal arming request.
		const uint8_t intention = status.nav_state_user_intention;
		const bool needs_hold = intention == Status::NAVIGATION_STATE_OFFBOARD
					|| intention == Status::NAVIGATION_STATE_AUTO_RTL
					|| intention == Status::NAVIGATION_STATE_AUTO_LAND;

		if (!status.failsafe && needs_hold && !_post_landing_hold_requested) {
			_post_landing_hold_requested = send_command(now, status, Command::VEHICLE_CMD_DO_SET_MODE, 1.f,
						       PX4_CUSTOM_MAIN_MODE_AUTO, PX4_CUSTOM_SUB_MODE_AUTO_LOITER);

			if (!_post_landing_hold_requested) {
				PX4_WARN("Post-landing Hold request could not be published");
			}
		}

		if (_post_landing_hold_requested && (needs_hold || !status.pre_flight_checks_pass)) {
			if (now - _command_time < 3000000) {
				return;
			}

			PX4_WARN("Post-landing preflight readiness was not confirmed");
		}

		enter(Phase::Complete, now);
		return;
	}

	if (feedback && status.failsafe) {
		// Commander owns this aircraft now. Peers still use its position for separation.
		abort(now, status, "PX4 local failsafe took control", false);
		return;
	}

	if (!enabled || !feedback || (!armed && _phase > Phase::Arming)) {
		abort(now, status, "disabled, lost vehicle status or disarmed", !enabled && feedback);
		return;
	}

	if (command_rejected(status)) {
		abort(now, status, "Commander rejected command", false);
		return;
	}

	if (_phase == Phase::Recovery) {
		const uint8_t mode = _rtl_requested ? Status::NAVIGATION_STATE_AUTO_RTL : Status::NAVIGATION_STATE_AUTO_LAND;

		if (elapsed > 3000000 && status.nav_state_user_intention != mode
		    && status.nav_state_user_intention != Status::NAVIGATION_STATE_AUTO_LAND) {
			abort(now, status, "recovery mode lost", false);
		}

		return;
	}

	if (_phase >= Phase::Staged && status.nav_state_user_intention != Status::NAVIGATION_STATE_OFFBOARD) {
		enter(Phase::Released, now);
		return;
	}

	if (!position_valid(now, global, local) || local.ref_timestamp != _ref_timestamp
	    || local.xy_reset_counter != _xy_reset || local.z_reset_counter != _z_reset) {
		abort(now, status, "position invalid or estimator reset", false);
		return;
	}

	const Vector2f position(local.x, local.y);
	const bool before_launch = _phase == Phase::Ready;
	const bool fleet_valid = _peers.ready(now, _mission_id, Drone::MISSION_READY, before_launch)
				 && _peers.separated(now, _projection, position, global, local);

	if (before_launch && fleet_valid && !_planned) {
		_planned = _formation.plan(_route, _peers, _projection, position, _target, global.eph, _range);

		if (!_planned) {
			abort(now, status, "invalid route, launch spacing or range", false);
			return;
		}
	}

	if (_phase != Phase::Ready && !fleet_valid) {
		abort(now, status, "fleet data or separation", true);
		return;
	}

	if (_phase >= Phase::Staged && !offboard) {
		abort(now, status, "Offboard lost", offboard);
		return;
	}

	if (_phase >= Phase::GoTo && elapsed > 60000000u + static_cast<uint64_t>(_range) * 3000000u) {
		abort(now, status, "transit or arrival timeout", true);
		return;
	}

	if (_phase == Phase::Prestream && (elapsed > 5000000
					   || (offboard && !_mode_requested)
					   || (!offboard && status.nav_state != Status::NAVIGATION_STATE_AUTO_TAKEOFF
					       && status.nav_state != Status::NAVIGATION_STATE_AUTO_LOITER))) {
		abort(now, status, "cannot enter Offboard", offboard && _mode_requested);
		return;
	}

	if (_phase >= Phase::Prestream) {
		if (!publish_offboard(now, local, offboard)) {
			abort(now, status, "setpoint publication failed", false);
			return;
		}
	}

	advance(now, status, local, fleet_valid, landed);
}

void ZebuSwarmMission::advance(uint64_t now, const Status &status, const vehicle_local_position_s &local,
			       bool fleet_valid, bool landed)
{
	const bool armed = status.arming_state == Status::ARMING_STATE_ARMED;
	const bool offboard = status.nav_state == Status::NAVIGATION_STATE_OFFBOARD;
	const uint64_t elapsed = now - _since;
	const Vector2f here(local.x, local.y);
	const bool height_reached = fabsf(height_above_launch(local) - _height) <= 0.6f;

	switch (_phase) {
	case Phase::Ready:
		if (armed || status.nav_state_user_intention != _initial_mode) {
			abort(now, status, "arming state or mode changed before launch", false);

		} else if (elapsed > 15000000) {
			_peers.print_status();
			abort(now, status, fleet_valid ? "preflight or land check timeout" : "peer readiness or separation timeout", false);

		} else if (fleet_valid && _planned && status.pre_flight_checks_pass && landed) {
			if (send_command(now, status, Command::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.f, 0.f)) {
				enter(Phase::Arming, now);
			}
		}

		break;

	case Phase::Arming:
		if (elapsed > 3000000 || status.nav_state_user_intention != _initial_mode) {
			abort(now, status, "arming timeout or mode changed", false);

		} else if (armed && landed
			   && send_command(now, status, Command::VEHICLE_CMD_NAV_TAKEOFF, NAN, NAN, NAN, _takeoff_altitude)) {
			enter(Phase::Takeoff, now);
		}

		break;

	case Phase::Takeoff:
		_takeoff_seen |= status.nav_state == Status::NAVIGATION_STATE_AUTO_TAKEOFF;

		if (elapsed > 45000000 || (elapsed > 3000000 && !_takeoff_seen)
		    || (_takeoff_seen && status.nav_state != Status::NAVIGATION_STATE_AUTO_TAKEOFF
			&& status.nav_state != Status::NAVIGATION_STATE_AUTO_LOITER)) {
			abort(now, status, "takeoff mode or height not reached", true);

		} else if (_takeoff_seen && zebu::fresh(_land.timestamp, now, LandTimeout) && !landed && height_reached) {
			enter(Phase::Prestream, now);
		}

		break;

	case Phase::Prestream:
		if (offboard && _mode_requested) {
			enter(Phase::Staged, now);

		} else if (!_mode_requested && elapsed > 1100000) {
			_mode_requested = send_command(now, status, Command::VEHICLE_CMD_DO_SET_MODE, 1.f, PX4_CUSTOM_MAIN_MODE_OFFBOARD);
		}

		break;

	case Phase::Staged:
		if (elapsed > 45000000) {
			abort(now, status, "fleet did not finish takeoff", true);

		} else if (height_reached && _peers.ready(now, _mission_id, Drone::MISSION_STAGED, false)) {
			enter(Phase::GoTo, now);
		}

		break;

	case Phase::GoTo:
		if ((here - _route.destination()).norm() < 0.7f && height_reached) {
			enter(Phase::Hold, now);
		}

		break;

	case Phase::Hold:
		if (_drop_time == 0) {
			// settle for 2 s over the target, then release
			if (elapsed > 2000000 && height_reached && (here - _route.destination()).norm() < 0.7f
			    && Vector2f(local.vx, local.vy).norm() < 0.5f
			    && send_command(now, status, Command::VEHICLE_CMD_DO_GRIPPER, 1.f, 0.f)) { // gripper 1, release
				_drop_time = now;
				_last_command = 0; // a gripper ack must not abort the flight
				PX4_INFO("payload release sent");
			}

		} else {
			vehicle_command_ack_s ack{};

			while (_gripper_ack_sub.update(&ack)) {
				if (!_drop_acked && ack.command == Command::VEHICLE_CMD_DO_GRIPPER && ack.timestamp >= _drop_time) {
					if (ack.result == vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED) {
						_drop_acked = true;
						PX4_INFO("Gripper status: released (acknowledged)");

					} else {
						PX4_WARN("Gripper ack result: %u", (unsigned)ack.result);
					}
				}
			}

			// leave after the ack and at least 3 s, or after 10 s with no ack
			const uint64_t waited = now - _drop_time;

			if (((_drop_acked && waited > 3000000) || waited > 10000000)
			    && (!_coordinated || _peers.ready(now, _mission_id, Drone::MISSION_HOLD, false))) {
				if (!_drop_acked) {
					PX4_WARN("Gripper status: unconfirmed, returning");
				}

				enter(Phase::Return, now);
			}
		}

		break;

	case Phase::Return:
		if ((here - _route.launch()).norm() < 0.65f && Vector2f(local.vx, local.vy).norm() < 0.5f) {
			_rtl_requested = _home.valid_hpos && _home.valid_alt && _home.valid_lpos
					 && (here - Vector2f(_home.x, _home.y)).norm() < 1.f;
			const uint16_t command = _rtl_requested ? Command::VEHICLE_CMD_NAV_RETURN_TO_LAUNCH : Command::VEHICLE_CMD_NAV_LAND;

			if (send_command(now, status, command)) {
				enter(Phase::Recovery, now);
			}
		}

		break;

	default:
		break;
	}
}

void ZebuSwarmMission::report(Drone &state) const
{
	static constexpr uint8_t wire_phase[] = {Drone::MISSION_IDLE, Drone::MISSION_READY, Drone::MISSION_TAKEOFF, Drone::MISSION_TAKEOFF,
						 Drone::MISSION_TAKEOFF, Drone::MISSION_STAGED, Drone::MISSION_TRANSIT, Drone::MISSION_HOLD,
						 Drone::MISSION_RETURN, Drone::MISSION_LANDING, Drone::MISSION_COMPLETE, Drone::MISSION_ABORTED,
						 Drone::MISSION_RELEASED
						};
	static_assert(sizeof(wire_phase) == static_cast<unsigned>(Phase::Released) + 1, "Missing mission phase mapping");
	state.mission_state = wire_phase[static_cast<unsigned>(_phase)];
	state.mission_id = _mission_id;
	state.mission_seq = active() ? 0 : UINT16_MAX; // V1 has one item per mission.
}

void ZebuSwarmMission::print_status() const
{
	Drone state{};
	report(state);
	PX4_INFO("mission=%lu mission_state=%u", (unsigned long)state.mission_id, (unsigned)state.mission_state);
	_peers.print_status();
}
