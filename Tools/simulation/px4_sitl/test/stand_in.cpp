/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file stand_in.cpp
 *
 * A program in the place of px4. It writes down what it gets from the system, and PX4_SIM_MODEL says what it does wrong.
 */

#include "sockets.hpp"

#include <process.hpp>
#include <px4_sitl/px4_sitl.hpp>

#include <cstdio>
#include <cstdlib>
#include <thread>

#if defined(_WIN32)
#include <windows.h>
#include <shellapi.h>
constexpr int SHUT_RDWR = SD_BOTH;
#else
#include <csignal>
#include <fcntl.h>
#include <sys/resource.h>
#endif

using namespace std::chrono_literals;

namespace
{

std::string variable(const std::string &name)
{
	for (const std::string &variable : px4_sitl::own_variables()) {
		if (variable.compare(0, name.size() + 1, name + '=') == 0) { return variable.substr(name.size() + 1); }
	}

	return "";
}

std::vector<std::string> arguments_of(int argc, char **argv)
{
	std::vector<std::string> arguments{argv, argv + argc};
#if defined(_WIN32) // argv is not UTF-8 there
	wchar_t **const wide = CommandLineToArgvW(GetCommandLineW(), &argc);

	for (int i = 0; i < argc; i++) { arguments[static_cast<std::size_t>(i)] = px4_sitl::to_text(wide[i]); }

#endif
	return arguments;
}

/** Everything that a program can pass on without wanting to */
void tell_what_it_gets(const std::vector<std::string> &arguments)
{
	for (const std::string &argument : arguments) { std::printf("argument %s\n", argument.c_str()); }

	for (const std::string &variable : px4_sitl::own_variables()) { std::printf("variable %s\n", variable.c_str()); }

	const long long file = std::atoll(variable("TEST_FILE").c_str()); // that the program has open
	const char text[] = "px4 has it too";

#if defined(_WIN32)
	DWORD written = 0;

	if (file != 0) { WriteFile(reinterpret_cast<HANDLE>(file), text, sizeof(text), &written, nullptr); }

	if (GetPriorityClass(GetCurrentProcess()) == ABOVE_NORMAL_PRIORITY_CLASS) { std::printf("first in line\n"); }

#else

	if (file != 0 && write(static_cast<int>(file), text, sizeof(text)) > 0) { std::printf("has the file\n"); }

	for (int i = 3; i < 256; i++) {
		if (fcntl(i, F_GETFD) != -1) { std::printf("open %d\n", i); }
	}

	sigset_t blocked;
	sigprocmask(SIG_BLOCK, nullptr, &blocked);

	for (int i = 1; i < 32; i++) {
		struct sigaction action {};
		sigaction(i, nullptr, &action);

		if (action.sa_handler != SIG_DFL || sigismember(&blocked, i)) { std::printf("signal %d is not as usual\n", i); }
	}

	std::printf("group %s\n", getpgrp() == getpid() ? "of its own" : "of the program");
#endif
	std::fflush(stdout);
}

px4_sitl::Socket connect_to_program()
{
#if defined(_WIN32)
	WSADATA data;
	check(WSAStartup(MAKEWORD(2, 2), &data) == 0, "WSAStartup");
	px4_sitl::Socket socket{static_cast<intptr_t>(::socket(AF_INET, SOCK_STREAM, 0))};
	sockaddr_in address{};
	address.sin_family = AF_INET;
	address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
	address.sin_port = htons(static_cast<uint16_t>(std::stoi(variable("PX4_SIM_PORT"))));
	check(::connect(native(socket), reinterpret_cast<const sockaddr *>(&address), sizeof(address)) == 0, "connect()");
	return socket;
#else
	return px4_sitl::Socket {std::stoi(variable("PX4_SIM_FD"))};
#endif
}

[[noreturn]] void wait_forever()
{
#if !defined(_WIN32)
	signal(SIGTERM, SIG_IGN); // as a px4 in which something hangs
#endif

	while (true) { std::this_thread::sleep_for(1s); }
}

[[noreturn]] void crash()
{
#if defined(_WIN32)
	RaiseException(EXCEPTION_ACCESS_VIOLATION, 0, 0, nullptr);
#else
	const rlimit no_core {};
	setrlimit(RLIMIT_CORE, &no_core); // PX4's CI collects cores of px4, and this one is not
	raise(SIGSEGV);
#endif
	std::abort();
}

} // namespace

int main(int argc, char **argv)
{
	const std::string mistake = variable("PX4_SIM_MODEL");

	if (mistake == "ends_without_a_word") { std::printf("INFO  [init] found the airframe\n"); return 3; }

	tell_what_it_gets(arguments_of(argc, argv));

	if (mistake == "unknown") {
		std::printf("ERROR [init] Unknown model\nINFO  [init] searched everywhere\nERROR [px4] Startup script returned with return value: 256\n");
		return 255;
	}

	if (mistake == "ends") { std::printf("ERROR [param] Parameter FOO not found\n"); } // which has nothing to do with its end

	if (mistake == "never_connects") { wait_forever(); }

	const px4_sitl::Socket socket = connect_to_program();
	FakePx4 px4;
	px4_sitl::Vehicle others[4];

	if (mistake == "owns_vehicles") { // and gets killed while they fly
		for (int i = 0; i < 4; i++) {
			px4_sitl::Options options;
			options.px4 = variable("TEST_PX4");
			options.folder = variable("TEST_FOLDER") + "/" + std::to_string(i);
			options.ports = px4_sitl::Ports::Closed;
			check(others[i].start(options) == px4_sitl::Result::Ok, others[i].problem());
			std::printf("owns %d\n", others[i].process_id());
			std::fflush(stdout);
		}

		std::thread{[&] {
				for (uint64_t time = 4000; ; time += 4000)
				{
					for (px4_sitl::Vehicle &vehicle : others) { check(vehicle.step(time) == px4_sitl::Result::Ok, vehicle.problem()); }
				}
			}} .detach();
	}

	serve(socket, px4, [&](Bytes &, int number) {
		if (mistake == "is_mute" || (mistake == "has_no_topics" && number == 1) || (mistake == "hangs" && number == 5)) {
			return !receive_turn(socket).empty(); // the program has given up
		}

		if (mistake == "ends_in_boot" && number == 2) { std::printf("error: no space left\nINFO  [px4] Exiting NOW.\n"); return false; }

		if (mistake == "ends" && number == 5) { std::printf("INFO  [px4] Exiting NOW.\n"); return false; }

		if (mistake == "crashes" && number == 5) { crash(); }

		if (mistake == "leaves" && number == 5) { ::shutdown(native(socket), SHUT_RDWR); return false; }

		if (mistake == "is_slow" && number == 5) { std::this_thread::sleep_for(1s); }

		return true;
	});

	if (mistake == "never_ends" || mistake == "leaves") { wait_forever(); }

	return (mistake == "ends_in_boot") ? 1 : 0;
}
