/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file process.hpp
 *
 * A px4 in a process of its own. Text is UTF-8 on every system.
 */
#pragma once

#include "connection.hpp"

#include <px4_sitl/px4_sitl.hpp>

#include <filesystem>
#include <string>
#include <vector>

namespace px4_sitl
{

class Process
{
public:
	Process() = default;
	~Process() { end(Deadline{}); }

	Process(const Process &) = delete;
	Process &operator=(const Process &) = delete;

	struct Command {
		std::filesystem::path program;
		std::vector<std::string> arguments; ///< the first one is the name of the program, px4 looks for its files next to it
		std::vector<std::string> variables; ///< NAME=value, all that it gets but for the one that tells it the connection
		std::filesystem::path output;       ///< a file, px4 writes behind what it has
	};

	/**
	 * Start px4 and connect to it. It gets nothing else of what this program has open.
	 * @return a closed socket if there is no connection: if `problem` is empty px4 has ended, or needs longer than that
	 */
	Socket start(const Command &command, Deadline deadline, std::string &problem);

	/** px4 has booted, and needs no higher priority any more. It has one only on Windows */
	void end_boot() const;

	int id() const { return _id; }
	ExitStatus status();

	/** Wait until it has ended by itself. It has to when the time is over */
	void end(Deadline deadline);

private:
	intptr_t _handle{0}; ///< by which the operating system knows it
	int _id{-1};
	ExitStatus _status{};
#if !defined(_WIN32)
	Socket _output {};   ///< locked for px4
#endif
};

std::filesystem::path to_path(const std::string &text);
std::string to_text(const std::filesystem::path &path);

/** The same as a path, but that px4 is px4.exe on Windows, as in every shell there */
std::filesystem::path to_program(const std::string &text);

/** @return whether a px4 that runs has this file for its output. It has it until it ends, however that happens */
bool is_taken(const std::filesystem::path &output);

/** @return the variables of this program, NAME=value */
std::vector<std::string> own_variables();

#if !defined(_WIN32)
/** @return the texts as a program gets its arguments and variables, with nullptr at the end. Valid as long as they are */
std::vector<char *> pointers_to(const std::vector<std::string> &texts);
#endif

} // namespace px4_sitl
