/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/** A quadrotor with a model of its own takes off, hovers and lands, as fast as the computer can: one_vehicle PX4 FOLDER */

#include "pilot.hpp"
#include "quadrotor.hpp"

#include <algorithm>
#include <cstdio>

int main(int argc, char **argv)
{
	if (argc != 3) {
		std::printf("one_vehicle PX4 FOLDER, for example build/px4_sitl_sih/bin/px4 flight\n");
		return 1;
	}

	px4_sitl::Vehicle vehicle;
	Quadrotor quadrotor{vehicle};
	Pilot pilot{vehicle};

	px4_sitl::Options options;
	options.px4 = argv[1];
	options.folder = argv[2];
	options.ports = px4_sitl::Ports::Closed; // without this line QGroundControl can watch and fly it. Then the program has to run in real time
	px4_sitl::Result result = vehicle.start(options);
	float highest = 0.f;
	bool has_landed = false;

	for (uint64_t time = Quadrotor::STEP_US; result == px4_sitl::Result::Ok && !has_landed && time < 100000000; time += Quadrotor::STEP_US) {
		quadrotor.step();
		result = vehicle.step(time);
		has_landed = pilot.fly(10000000);
		highest = std::max(highest, quadrotor.height());
	}

	if (result != px4_sitl::Result::Ok) { std::printf("%s\n", vehicle.problem()); }

	if (highest <= 0.f) { pilot.print_why_it_stays_on_the_ground(); }

	std::printf("%s, %.1f m high, after %.1f s\n", has_landed ? "landed" : "not landed", static_cast<double>(highest),
		    static_cast<double>(vehicle.time_us()) * 1e-6);
	return has_landed && highest > 2.f ? 0 : 1;
}
