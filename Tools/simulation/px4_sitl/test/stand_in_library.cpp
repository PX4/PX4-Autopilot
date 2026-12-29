/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file stand_in_library.cpp
 *
 * A library in the place of libpx4, with the functions of px4_library.h. PX4_SIM_MODEL says what it does wrong.
 */

#include "fake_px4.hpp"

#include <chrono>
#include <cstdio>
#include <filesystem>
#include <map>
#include <string>
#include <thread>

namespace
{

FakePx4 px4;
Bytes last_answer;
int turns = 0;
std::map<std::string, std::string> variables; ///< of PX4, the program has others

} // namespace

extern "C" int px4_sitl_start(int argc, char **argv, char **environment)
{
	for (; *environment != nullptr; environment++) {
		const std::string variable = *environment;
		const std::size_t end = variable.find('=', 1);
		variables[variable.substr(0, end)] = variable.substr(end + 1);
	}

	std::printf("PX4 in the folder of %s, home is %s%s\n", argv[0], variables["PX4_HOME_LAT"].c_str(), variables["PX4_HOME_LON"].c_str());

	if (argc != 7 || argv[argc] != nullptr) { return 1; } // px4 -d -i 0 -w folder etc

	std::filesystem::current_path(argv[5]); // as px4 does
	return (variables["PX4_SIM_MODEL"] == "unknown") ? 255 : 0;
}

extern "C" int px4_sitl_exchange(const uint8_t *turn, size_t size, const uint8_t **answer, size_t *answer_size)
{
	if (variables["PX4_SIM_MODEL"] == "ends" && ++turns == 5) { return -1; }

	last_answer = (size == 0) ? px4.greet() : px4.answer({turn, turn + size});
	*answer = last_answer.data();
	*answer_size = last_answer.size();
	return 0;
}

extern "C" int px4_sitl_stop(int timeout_ms)
{
	if (variables["PX4_SIM_MODEL"] != "goes_on") { return 0; }

	std::this_thread::sleep_for(std::chrono::milliseconds{timeout_ms}); // it still writes its log
	return -1;
}
