/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file utilities.h
 *
 * The commands that are part of the shell: built-in commands and the programs that PX4's scripts use.
 */

#pragma once

#include "interpreter.h"

namespace px4_shell
{

/** Runs a command. words[0] is its name. Returns its exit status. */
using Utility = int (*)(Interpreter &shell, const Words &words);

/** @return null if the shell has no such command */
Utility find_utility(const std::string &name);

/** The part of find_utility() for awk, basename, cat and so on. */
Utility find_program_utility(const std::string &name);

/** Whether this is a special built-in (XCU 2.15): its errors end the shell, and assignments in front of it stay. */
bool is_special_utility(const std::string &name);

/** Whether POSIX defines this command. Windows does not have it, but maybe another program with this name. */
bool is_standard_utility(const std::string &name);

/** The options and operands of a command (XBD 12.2). */
struct Options {
	/** @param known  the letters of the options, with a colon after those that have an argument. Others end the script */
	Options(Interpreter &shell, const Words &words, const std::string &known);

	bool has(char option) const { return arguments.find(option) != arguments.end(); }

	/** The last argument of an option, or the default one if the option was not given. */
	std::string argument(char option, const std::string &otherwise) const
	{
		return has(option) ? arguments.at(option).back() : otherwise;
	}

	bool valid{true};
	std::map<char, Words> arguments; ///< of all options that were given
	Words operands;
};

} // namespace px4_shell
