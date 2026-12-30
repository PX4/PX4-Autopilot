#pragma once

#include <lib/geo/geo.h>
#include <matrix/matrix/math.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/home_position.h>
#include <uORB/topics/offboard_control_mode.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_command_ack.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>
#include "../ZebuSwarmCommand.hpp"
#include "CoordinatedGoto.hpp"

class ZebuSwarmMission
{
public:
	struct Config {
		int first_system;
		int count;
		int range;
		float max_agl;
	};

	void update(bool enabled, const Config &config, const vehicle_global_position_s &global,
		    const vehicle_local_position_s &local, const vehicle_status_s &status);
	void report(zebu::Peer &state) const;
	void print_status() const;

private:
	enum class Phase : uint8_t {
		Idle, Ready, Arming, Takeoff, Prestream, Staged, GoTo, Hold, Return, Recovery, Complete, Aborted, Released
	};

	bool active() const { return _phase > Phase::Idle && _phase < Phase::Complete; }
	void enter(Phase phase, uint64_t now);
	bool prepare(const zebu_swarm_mission_command_s &goal, const Config &config, const vehicle_global_position_s &global,
		     const vehicle_local_position_s &local, const vehicle_status_s &status, uint64_t now);
	void advance(uint64_t now, const vehicle_status_s &status, const vehicle_local_position_s &local,
		     bool fleet_valid, bool landed);
	bool command_rejected(const vehicle_status_s &status);
	float height_above_launch(const vehicle_local_position_s &local) const { return _launch_z - local.z; }
	bool publish_offboard(uint64_t now, const vehicle_local_position_s &local, bool in_offboard);
	bool send_command(uint64_t now, const vehicle_status_s &status, uint16_t id,
			  float param1 = NAN, float param2 = NAN, float param3 = NAN, float altitude = NAN);
	void abort(uint64_t now, const vehicle_status_s &status, const char *reason, bool request_recovery);

	ZebuSwarmCommand _command;
	zebu::SwarmPeers _peers;
	zebu::IndividualGoto _route;
	zebu::CoordinatedGoto _formation;
	uORB::Subscription _land_sub{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _home_sub{ORB_ID(home_position)};
	uORB::Subscription _ack_sub{ORB_ID(vehicle_command_ack)};
	uORB::Subscription _gripper_ack_sub{ORB_ID(vehicle_command_ack)};
	uORB::Publication<vehicle_command_s> _commands{ORB_ID(vehicle_command)};
	uORB::Publication<offboard_control_mode_s> _offboard{ORB_ID(offboard_control_mode)};
	uORB::Publication<trajectory_setpoint_s> _setpoints{ORB_ID(trajectory_setpoint)};
	vehicle_land_detected_s _land{};
	home_position_s _home{};
	MapProjection _projection;
	matrix::Vector2f _target{};
	uint64_t _since{0};
	uint64_t _ref_timestamp{0};
	uint64_t _command_time{0};
	uint64_t _drop_time{0};
	uint32_t _mission_id{0};
	uint16_t _last_command{0};
	float _height{0.f};
	int _range{0};
	bool _coordinated{false};
	bool _planned{false};
	bool _drop_acked{false};
	float _yaw{NAN};
	float _takeoff_altitude{0.f};
	float _launch_z{0.f};
	uint8_t _initial_mode{0};
	uint8_t _xy_reset{0};
	uint8_t _z_reset{0};
	bool _takeoff_seen{false};
	bool _mode_requested{false};
	bool _rtl_requested{false};
	bool _post_landing_hold_requested{false};
	Phase _phase{Phase::Idle};
};
