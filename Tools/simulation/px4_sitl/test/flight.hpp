/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file flight.hpp
 *
 * A vehicle with a real px4 and a quadrotor for it. If PX4 is a library, it flies in the program itself.
 */
#pragma once

#include "test_vehicle.hpp"

#include <pilot.hpp>
#include <quadrotor.hpp>

#include <thread>

class SimulationPrograms : public VehicleTest
{
protected:
	SimulationPrograms() : VehicleTest(PX4_PROGRAM)
	{
#if defined(PX4_IS_LIBRARY)
		options.place = px4_sitl::Place::ThisProcess;
		options.etc = PX4_ETC;
#endif
	}

	/** For somebody who has changed a topic of PX4 and does not know who uses it */
	std::string what_breaks(px4_sitl::Result result) const
	{
		if (result != px4_sitl::Result::Refused) { return vehicle.problem(); } // something else

		return "\nThis change of PX4 breaks programs of simulators, which use its topics by name:\n    " + std::string{vehicle.problem()}
		       + "\nIf it has to be, write the new name into Tools/simulation/px4_sitl/include/px4_sitl/messages.hpp (or examples/pilot.hpp) and"
		       "\ninto the release notes, because every simulator that uses it has to change as well.\n";
	}

	/** Its own thread opens the port for a ground station. On a very busy computer that can take longer than the rest of the boot */
	bool opens_its_ports() const
	{
		const auto end = std::chrono::steady_clock::now() + std::chrono::seconds{10};

		while (std::chrono::steady_clock::now() < end) {
			if (!px4_sitl::is_free(static_cast<uint16_t>(18570 + options.instance), true)) { return true; }

			std::this_thread::sleep_for(std::chrono::milliseconds{1});
		}

		return false;
	}

	/** Take off, hold the height, land */
	void fly()
	{
		Quadrotor quadrotor{vehicle};
		Pilot pilot{vehicle};
		ASSERT_EQ(vehicle.start(options), px4_sitl::Result::Ok) << vehicle.problem();
		float highest = 0.f;
		bool has_landed = false;

		for (uint64_t time = Quadrotor::STEP_US; !has_landed && time < 60000000; time += Quadrotor::STEP_US) {
			quadrotor.step();
			ASSERT_EQ(vehicle.step(time), px4_sitl::Result::Ok) << vehicle.problem();
			has_landed = pilot.fly(10000000);
			highest = std::max(highest, quadrotor.height());
		}

		EXPECT_TRUE(has_landed);
		EXPECT_GT(highest, 2.f);
	}
};
