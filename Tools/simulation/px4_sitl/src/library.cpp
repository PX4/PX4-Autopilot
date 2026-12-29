/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "library.hpp"

#include <atomic>

#if !defined(_WIN32)
#include <dlfcn.h>
#endif

namespace px4_sitl
{

#if defined(_WIN32)

std::string LibraryConnection::find_mistake()
{
	return "PX4 does not run inside of a program on Windows, where every program may start others: use Place::OwnProcess";
}

std::unique_ptr<Connection> LibraryConnection::start(const Process::Command &, Deadline, std::string &) { return nullptr; } // after that mistake nobody asks

#else

namespace
{

std::atomic<bool> is_started{false}; ///< of the process and not of a Vehicle, just as the PX4 in it

} // namespace

/** Nobody can take PX4 out of a program again, so there is no second time */
std::string LibraryConnection::find_mistake()
{
	return is_started ? "PX4 has been started inside of this program already, and it starts there only once" : "";
}

Connection::Event LibraryConnection::receive(Deadline, const uint8_t *&answer, std::size_t &size)
{
	return _exchange(_turn.data(), _turn.size(), &answer, &size) == 0 ? Event::Answer : Event::Closed;
}

/** PX4 closes its ports and finishes its files in the folder of the vehicle. The program goes back to its own directory only behind that */
void LibraryConnection::end(Deadline deadline, std::string &problem)
{
	std::error_code error;

	if (_stop(milliseconds_to(deadline)) != 0) {
		problem += ". It has not finished its files in time, so this program stays in " + to_text(std::filesystem::current_path(error))
			   + ", the folder of the vehicle";
		return;
	}

	std::filesystem::current_path(_directory, error); // if somebody has deleted it, the program stays where it is
}

std::unique_ptr<Connection> LibraryConnection::start(const Process::Command &command, Deadline deadline, std::string &problem)
{
	const bool is_linked = command.program.empty();
	void *const library = is_linked ? RTLD_DEFAULT : dlopen(command.program.c_str(), RTLD_NOW | RTLD_LOCAL);
	const bool is_loaded = library != nullptr || is_linked; // RTLD_DEFAULT is 0 on Linux
	void *const start = is_loaded ? dlsym(library, "px4_sitl_start") : nullptr;
	void *const exchange = (start != nullptr) ? dlsym(library, "px4_sitl_exchange") : nullptr;
	void *const stop = (exchange != nullptr) ? dlsym(library, "px4_sitl_stop") : nullptr;

	if (stop == nullptr) {
		problem = is_linked ? "no PX4 is linked to this program, or the linker has left it out because nothing refers to it: "
			  "set Options::px4 to the library, or link with -Wl,--no-as-needed" : std::string{"this is not PX4 as a library (Options::px4): "} +
			  dlerror();
		return nullptr;
	}

	if (is_started.exchange(true)) { // by another thread, since find_mistake() has looked
		problem = find_mistake();
		return nullptr;
	}

	std::error_code error;
	const std::filesystem::path directory = std::filesystem::current_path(error);
	std::unique_ptr<Connection> connection{new LibraryConnection{reinterpret_cast<Exchange>(exchange), reinterpret_cast<Stop>(stop), directory}};
	const int exit_code = reinterpret_cast<Start>(start)(static_cast<int>(command.arguments.size()), pointers_to(command.arguments).data(),
			      pointers_to(command.variables).data());

	if (exit_code != 0) {
		problem = "PX4 has ended in its boot with exit code " + std::to_string(exit_code) + ". The output of this program has the reason";
		connection->end(deadline, problem);
		return nullptr;
	}

	return connection;
}

#endif

} // namespace px4_sitl
