/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file test_vehicle.hpp
 *
 * A vehicle with a fresh folder, whose name has a space and letters of three alphabets.
 */
#pragma once

#include "sockets.hpp"

#include <process.hpp>
#include <px4_sitl/px4_sitl.hpp>

#include <gtest/gtest.h>

#include <cstdlib>
#include <fstream>

struct Accel {
	uint64_t timestamp{};
	float x{};
	uint8_t _padding0[4] {};

	static constexpr char topic[] = "sensor_accel";
	static constexpr px4_sitl::Access access = px4_sitl::Access::WriteInstance;
	static constexpr char fields[] = "uint64_t timestamp;float x;uint8_t[4] _padding0;";
};

struct ArmingState {
	uint64_t timestamp{};
	uint8_t arming_state{};
	uint8_t _padding0[7] {};

	static constexpr char topic[] = "vehicle_status";
	static constexpr char fields[] = "uint64_t timestamp;uint8_t arming_state;uint8_t[7] _padding0;";
};

/** In the environment of this program, as long as it lives */
class Variable
{
public:
	Variable(const char *name, const char *value) : _name(name) { set(value); }
	~Variable() { set(""); }

	Variable(const Variable &) = delete;
	Variable &operator=(const Variable &) = delete;

private:
	void set(const char *value) const
	{
#if defined(_WIN32)
		_putenv_s(_name, value);
#else
		(*value != '\0') ? setenv(_name, value, 1) : unsetenv(_name);
#endif
	}

	const char *const _name;
};

class VehicleTest : public testing::Test
{
protected:
	explicit VehicleTest(const char *px4 = STAND_IN)
	{
		std::filesystem::remove_all(folder);
		options.px4 = px4;
		options.folder = text_of(folder);
		options.start_timeout_ms = options.step_timeout_ms = 10000;
		options.ports = px4_sitl::Ports::Closed; // other tests run at the same time, and some of them have ports
	}

	~VehicleTest() override
	{
		vehicle.stop();
		std::error_code ignored;
		std::filesystem::remove_all(folder, ignored);
	}

	static std::string text_of(const std::filesystem::path &path) { return px4_sitl::to_text(path); }

	/** What a px4 has said, line by line */
	static std::vector<std::string> log_in(const std::filesystem::path &folder)
	{
		std::ifstream file{folder / "px4.log"};
		std::vector<std::string> lines;

		for (std::string line; std::getline(file, line);) {
			line.erase(line.find_last_not_of('\r') + 1);
			lines.push_back(line);
		}

		return lines;
	}

	bool log_has(const std::string &line) const
	{
		const std::vector<std::string> lines = log_in(folder);
		return std::count(lines.begin(), lines.end(), line) > 0;
	}

	static double seconds_of(const std::function<void()> &call)
	{
		const auto begin = std::chrono::steady_clock::now();
		call();
		return std::chrono::duration<double> {std::chrono::steady_clock::now() - begin} .count();
	}

	/** One for each test, because they run at the same time */
	const std::filesystem::path folder{std::filesystem::temp_directory_path() / px4_sitl::to_path("px4_sitl \xE9\xA3\x9B\xE8\xA1\x8C M\xC3\xBCller") / name()};
	px4_sitl::Options options{};
	px4_sitl::Vehicle vehicle{};

private:
	static std::string name()
	{
		const testing::TestInfo &test = *testing::UnitTest::GetInstance()->current_test_info();
		std::string name = std::string{test.test_suite_name()} + ' ' + test.name();
		std::replace(name.begin(), name.end(), '/', ' ');
		return name;
	}
};
