/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file pilot.hpp
 *
 * Takes off, waits and lands, so that the other examples need nobody at a ground station. It is also the example for topics that
 * messages.hpp does not have: a program writes a struct with the fields that it needs, and describes it.
 */
#pragma once

#include <px4_sitl/messages.hpp>

#include <cstdio>

/** msg/HealthReport.msg: what is in the way of a takeoff. The numbers of the bits are those of health_component_t in PX4's
 * src/lib/events/enums.json */
struct HealthReport {
	uint64_t health_error_flags{}, arming_check_error_flags{};

	static constexpr char topic[] = "health_report";
	static constexpr char fields[] = "uint64_t health_error_flags;"
					 "uint64_t arming_check_error_flags;";
};

class Pilot
{
	using Command = px4_sitl::VehicleCommand;
	using Answer = px4_sitl::VehicleCommandAck;

public:
	explicit Pilot(px4_sitl::Vehicle &vehicle) :
		_vehicle(vehicle), _commands(vehicle.writer<Command>()), _answers(vehicle.reader<Answer>()),
		_status(vehicle.reader<px4_sitl::VehicleStatus>()), _health(vehicle.reader<HealthReport>()) {}

	/** After each step: take off as soon as PX4 agrees, land after some seconds in the air. @return true when that is done */
	bool fly(uint64_t in_the_air_us)
	{
		const bool is_armed = _status.latest().arming_state == px4_sitl::VehicleStatus::ARMED;
		const uint64_t now = _vehicle.time_us();

		for (const Answer &answer : _answers) {
			if (answer.command == Command::TAKE_OFF && answer.result == 0) { send(Command::ARM, 1.f); }
		}

		// A good answer is not enough: PX4 forgets a command to land that comes in the moment in which the takeoff ends
		if (_status.latest().nav_state == px4_sitl::VehicleStatus::AUTO_LAND) { _is_landing = true; }

		if (is_armed && _armed_at == 0) { _armed_at = now; }

		if (now % 1000000 == 0) { // not every step, an answer can take some of them
			if (_armed_at == 0) { send(Command::TAKE_OFF); }

			else if (!_is_landing && now > _armed_at + in_the_air_us) { send(Command::LAND); }
		}

		return _is_landing && !is_armed;
	}

	/** For programs without a ground station, which would say it in whole sentences */
	void print_why_it_stays_on_the_ground() const
	{
		static constexpr struct { int bit; const char *lack; } LACKS[] {{1, "barometer"}, {2, "airspeed"}, {12, "ground station (parameter NAV_DLL_ACT)"},
			{16, "attitude (accelerometer 250 times a second, in m/s^2, -9.8 on the ground?)"}, {17, "position (GNSS, magnetometer?)"}
		};
		const uint64_t errors = _health.latest().health_error_flags | _health.latest().arming_check_error_flags;

		for (const auto &lack : LACKS) {
			if ((errors >> lack.bit & 1) != 0) { std::printf("PX4 lacks: %s\n", lack.lack); }
		}
	}

private:
	void send(uint32_t number, float param1 = px4_sitl::UNKNOWN)
	{
		Command command;
		command.command = number;
		command.param1 = param1;
		_commands.write(command);
	}

	const px4_sitl::Vehicle &_vehicle;
	px4_sitl::Writer<Command> _commands;
	px4_sitl::Reader<Answer> _answers;
	px4_sitl::Reader<px4_sitl::VehicleStatus> _status;
	px4_sitl::Reader<HealthReport> _health;
	uint64_t _armed_at{0};
	bool _is_landing{false};
};
