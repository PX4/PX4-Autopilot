/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file shell.cpp
 */

#include "interpreter.h"
#include "utilities.h"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <strings.h>
#include <sys/stat.h>
#include <unistd.h>

namespace px4_shell
{

namespace
{

/** The working directory of the process: with the name that PWD gives it, if that is right (XCU 2.5.3). */
std::string working_directory(const std::string &name)
{
	struct stat named {};
	struct stat current {};

	if (is_absolute(name) && stat(name.c_str(), &named) == 0 && stat(".", &current) == 0
	    && named.st_dev == current.st_dev && named.st_ino == current.st_ino) { return name; }

	std::vector<char> buffer(4096);
	return getcwd(buffer.data(), buffer.size()) != nullptr ? buffer.data() : ".";
}

} // namespace

Shell::Shell(Host host) : _host(std::move(host)) {}

Shell::~Shell() = default;

int Shell::run_script(const std::string &script, const Words &arguments, const Words &environment, const Streams &streams)
{
	_sessions.push_back(std::make_unique<Session>(_host, streams));
	Session &session = *_sessions.back();
	Interpreter shell(session, script);
	Environment &state = shell.environment;
	state.script = script;
	state.parameters = arguments;
	state.files = {
		{0, std::make_shared<File>(streams.input, false)},
		{1, std::make_shared<File>(streams.output, false)},
		{2, std::make_shared<File>(streams.error, false)},
	};

	for (const std::string &variable : environment) {
		const size_t equals = std::min(variable.find('='), variable.size());
		std::string name = variable.substr(0, equals);

		if (ON_WINDOWS && name.size() == 4 && strcasecmp(name.c_str(), "PATH") == 0) { name = "PATH"; }

		if (is_name(name) && equals < variable.size()) {
			state.variables[name] = {variable.substr(equals + 1), true, true};

		} else {
			session.other_variables.push_back(variable); // such as ProgramFiles(x86)
		}
	}

	state.directory = working_directory(state.variables["PWD"].value);
	state.variables["PWD"] = {state.directory, true, true};

	const std::pair<const char *, std::string> defaults[] {
		{"IFS", " \t\n"}, {"OPTIND", "1"}, {"PPID", std::to_string(getppid())}, {"PS1", "$ "}, {"PS2", "> "}, {"PS4", "+ "}
	};

	for (const auto &variable : defaults) { state.variables[variable.first] = {variable.second, true, false}; }

	std::string program;
	int status = 0;

	if (shell.get("PX4_SH", program) && !program.empty()) {
		program = shell.find_program(program);

		if (ON_WINDOWS && !program.empty()) {
			// The scripts put the working directory into PATH, where a colon separates two directories. The shells of
			// Git and MSYS2 have a name without one for it, /c/px4, unless they find C:/px4 here
			state.variables.erase("PWD");

			// ls and sed have to be the ones next to the shell. Git does not put them into PATH, and those of another
			// MSYS2, such as the toolchain, take the backslashes out of the arguments that this shell gives them
			Variable &path = state.variables["PATH"];
			path = {program.substr(0, program.find_last_of("/\\")) + ";" + path.value, true, true};

			// For programs of Windows, they make a path from an argument such as /world/default, unless these are set
			state.variables["MSYS_NO_PATHCONV"] = {"1", true, true};
			state.variables["MSYS2_ARG_CONV_EXCL"] = {"*", true, true};
		}

		Words words{"sh", script};
		words.insert(words.end(), arguments.begin(), arguments.end());
		status = shell.start_program(program, words);

	} else if (!shell.run_file(script, script, status)) {
		status = shell.error(std::string("cannot open the script: ") + strerror(errno));
	}

	return session.abandoned ? 2 : session.has_to_end() ? STOPPED : status & 0xff;
}

} // namespace px4_shell
