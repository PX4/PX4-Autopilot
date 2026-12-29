/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * A simulator and nothing else: a quadrotor in real time, or some times faster. QGroundControl, MAVSDK or ROS 2 fly it through the
 * ports of PX4: real_time PX4 FOLDER [SECONDS [SPEED]]
 */

#include "quadrotor.hpp"

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <thread>

int main(int argc, char **argv)
{
	if (argc < 3) {
		std::printf("real_time PX4 FOLDER [SECONDS [SPEED]], for example build/px4_sitl_sih/bin/px4 flight\n");
		return 1;
	}

	using Clock = std::chrono::steady_clock;
	const double seconds = (argc > 3) ? std::atof(argv[3]) : 86400.;
	px4_sitl::Vehicle vehicle;
	Quadrotor quadrotor{vehicle};
	auto status = vehicle.reader<px4_sitl::VehicleStatus>();

	px4_sitl::Options options;
	options.px4 = argv[1];
	options.folder = argv[2];
	options.speed_factor = (argc > 4) ? std::strtof(argv[4], nullptr) : 1.f;
	px4_sitl::Result result = vehicle.start(options);
	const std::chrono::duration<double, std::micro> period{static_cast<double>(Quadrotor::STEP_US) / static_cast<double>(options.speed_factor)};
	Clock::time_point next = Clock::now();
	int mode = -1, arming_state = -1;

	for (uint64_t time = Quadrotor::STEP_US; result == px4_sitl::Result::Ok
	     && static_cast<double>(time) <= seconds * 1e6; time += Quadrotor::STEP_US) {
		quadrotor.step();
		result = vehicle.step(time);

		if (status.latest().nav_state != mode || status.latest().arming_state != arming_state) {
			mode = status.latest().nav_state;
			arming_state = status.latest().arming_state;
			std::printf("%.1f s: nav_state %d, arming_state %d, %.1f m high\n", static_cast<double>(time) * 1e-6, mode, arming_state,
				    static_cast<double>(quadrotor.height()));
			std::fflush(stdout);
		}

		next += std::chrono::duration_cast<Clock::duration>(period);

		if (Clock::now() > next + std::chrono::seconds{1}) { next = Clock::now(); } // after a pause it goes on in real time, and does not catch up

		std::this_thread::sleep_until(next);
	}

	std::printf("%.1f s: %s\n", static_cast<double>(vehicle.time_us()) * 1e-6, result == px4_sitl::Result::Ok ? "the end" : vehicle.problem());
	return result == px4_sitl::Result::Ok ? 0 : 1;
}
