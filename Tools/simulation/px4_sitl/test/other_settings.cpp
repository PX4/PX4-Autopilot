/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file other_settings.cpp
 *
 * A program that sees another std::string in Options than px4_sitl does.
 */

#include <px4_sitl/px4_sitl.hpp>

#include <cstdio>
#include <cstring>

int main()
{
	// GIVEN: options with a text in each place
	px4_sitl::Vehicle vehicle;
	px4_sitl::Options options;
	options.px4 = "a path that is longer than the room in a std::string itself";
	options.environment = {"PX4_HOME_LAT=47.4"};

	// WHEN: px4_sitl gets them
	const px4_sitl::Result result = vehicle.start(options);

	// THEN: it reads none of them
	std::puts(vehicle.problem());
	const bool is_told = std::strcmp(vehicle.problem(),
					 "this program and px4_sitl have been compiled with different settings. Compile them together") == 0;
	return (result == px4_sitl::Result::Refused && is_told) ? 0 : 1;
}
