/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file startup_script.cpp
 *
 * Connects PX4's shell for startup scripts with the commands of px4.
 */

#include "startup_script.h"

#include "apps.h"
#include "px4_daemon/pxh.h"
#include "px4_daemon/server.h"
#include "startup_shell/shell.h"

#include <drivers/drv_hrt.h>

#include <stdio.h>
#include <unistd.h>

#ifdef __APPLE__
#include <TargetConditionals.h>
extern char **environ; // its headers leave this to the program
#endif

namespace
{

/** Runs px4-<command> --instance N ... in this process, in the way in which the server does it for a client. */
bool run_command(int instance, const px4_shell::Words &words, int output, int &status)
{
	static const std::string prefix(PX4_SHELL_COMMAND_PREFIX);
	static const apps_map_type commands = [] {
		apps_map_type map;
		init_app_map(map);
		return map;
	}();
	const bool has_instance = words.size() > 2 && words[1] == "--instance";

	if (words[0].compare(0, prefix.size(), prefix) != 0 || commands.count(words[0].substr(prefix.size())) == 0
	    || (has_instance ? words[2] : "0") != std::to_string(instance)) {
		return false; // another program, or a client for another instance, which the shell finds in PATH
	}

	std::string line = words[0].substr(prefix.size());

	for (size_t i = has_instance ? 3 : 1; i < words.size(); i++) {
		line += ' ' + words[i];
	}

	// If the output does not go to stdout, for example in $(...), the thread has a stream of its own, see get_stdout()
	FILE *const stream = output == STDOUT_FILENO ? nullptr : fdopen(dup(output), "w");
	px4_daemon::Server::CmdThreadSpecificData data{stream, isatty(output) == 1};

	if (stream != nullptr) {
		pthread_setspecific(px4_daemon::Server::get_pthread_key(), &data);
	}

	status = px4_daemon::Pxh::process_line(line, true) & 0xff;

	if (stream != nullptr) {
		pthread_setspecific(px4_daemon::Server::get_pthread_key(), nullptr);
		fclose(stream);

	} else {
		fflush(stdout); // The script writes past this buffer. In a file, its next line would come first
	}

	return true;
}

} // namespace

bool px4::uses_own_shell()
{
#if defined(__PX4_WINDOWS) || defined(__ANDROID__) || TARGET_OS_IPHONE
	return true;
#else
	return px4_lockstep_has_program();
#endif
}

int px4::run_startup_script(const std::string &script, int instance, const std::function<bool()> &stop)
{
	// It stays until the process ends, because commands in the background can run longer than the script
	static px4_shell::Shell &shell = *new px4_shell::Shell({
		[instance](const px4_shell::Words & words, int output, int &status) { return run_command(instance, words, output, status); },
		stop
	});

	px4_shell::Words environment;

	for (char **variable = environ; *variable != nullptr; variable++) {
		environment.emplace_back(*variable);
	}

	return shell.run_script(script, {std::to_string(instance)}, environment);
}
