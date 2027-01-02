/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file library.hpp
 *
 * PX4 inside of this program, for systems that allow no second one.
 */
#pragma once

#include "connection.hpp"
#include "process.hpp"

#include <memory>

namespace px4_sitl
{

/** PX4 answers on the thread of the caller, so it is never late */
class LibraryConnection final : public Connection
{
public:
	/**
	 * Start PX4 in this program. It writes to the output of the program, and its folder becomes the working directory.
	 * @param command its program is the library, or empty if this program is linked with it
	 * @return nothing if that fails, and then `problem` says why
	 */
	static std::unique_ptr<Connection> start(const Process::Command &command, Deadline deadline, std::string &problem);

	/** @return why PX4 cannot be started in this program, empty if it can */
	static std::string find_mistake();

	void send(const std::vector<uint8_t> &turn) override { _turn.assign(turn.begin(), turn.end()); }
	Event receive(Deadline deadline, const uint8_t *&answer, std::size_t &size) override;
	void end(Deadline deadline, std::string &problem) override;

private:
	/** The functions of PX4's px4_library.h */
	using Start = int (*)(int argc, char **argv, char **environment);
	using Exchange = int (*)(const uint8_t *turn, std::size_t size, const uint8_t **answer, std::size_t *answer_size);
	using Stop = int (*)(int timeout_ms);

	LibraryConnection(Exchange exchange, Stop stop, std::filesystem::path directory) : _exchange(exchange), _stop(stop),
		_directory(std::move(directory)) {}

	const Exchange _exchange;
	const Stop _stop;
	const std::filesystem::path _directory; ///< of the program
	std::vector<uint8_t> _turn{}; ///< empty until PX4 has greeted
};

} // namespace px4_sitl
