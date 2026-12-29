/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/** Four vehicles in one world. All of them compute at the same time: four_vehicles PX4 FOLDER */

#include "pilot.hpp"
#include "quadrotor.hpp"

#include <cstdio>
#include <deque>
#include <string>

struct Drone {
	px4_sitl::Vehicle vehicle;
	Quadrotor quadrotor{vehicle};
	Pilot pilot{vehicle};
	bool has_landed{false};
};

static int fail(const char *problem)
{
	std::printf("%s\n", problem);
	return 1;
}

int main(int argc, char **argv)
{
	if (argc != 3) { return fail("four_vehicles PX4 FOLDER, for example build/px4_sitl_sih/bin/px4 flight"); }

	std::deque<Drone> drones(4);
	px4_sitl::Options options;
	options.px4 = argv[1];
	options.ports = px4_sitl::Ports::Closed;

	for (Drone &drone : drones) {
		options.folder = argv[2] + ('/' + std::to_string(options.instance));

		if (drone.vehicle.start(options) != px4_sitl::Result::Ok) { return fail(drone.vehicle.problem()); }

		options.instance++;
	}

	int landed = 0;

	for (uint64_t time = Quadrotor::STEP_US; landed < 4 && time < 100000000; time += Quadrotor::STEP_US) {
		for (Drone &drone : drones) {
			drone.quadrotor.step();

			if (drone.vehicle.begin_step(time) != px4_sitl::Result::Ok) { return fail(drone.vehicle.problem()); }
		}

		for (Drone &drone : drones) {
			if (drone.vehicle.finish_step() != px4_sitl::Result::Ok) { return fail(drone.vehicle.problem()); }

			if (!drone.has_landed && drone.pilot.fly(5000000)) {
				drone.has_landed = true;
				landed++;
			}
		}
	}

	std::printf("%d of 4 have landed after %.1f s\n", landed, static_cast<double>(drones[0].vehicle.time_us()) * 1e-6);
	return landed == 4 ? 0 : 1;
}
