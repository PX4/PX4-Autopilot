/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file link.hpp
 *
 * The conversation with one px4. It greets, the program names its topics, PX4 describes them and boots, and after that there is one
 * answer for each step.
 */
#pragma once

#include "connection.hpp"
#include "link_protocol.hpp"
#include "topics.hpp"

#include <map>
#include <memory>

namespace px4_sitl
{

class Link
{
public:
	Link(std::unique_ptr<Connection> connection, Topics &topics) : _connection(std::move(connection)), _topics(topics) {}

	/** From the greeting to the end of the boot. Ok: PX4 waits for the first step */
	Result open(Deadline deadline);

	/** The sample goes with the next step */
	void write(Topic &topic, const void *message);

	Result begin_step(uint64_t time_us);
	Result finish_step(Deadline deadline);
	void end(Deadline deadline, std::string &problem) { _connection->end(deadline, problem); }

	uint64_t time_us() const { return _time_us; } ///< of the last step that has ended, 0 before the first one
	const std::string &px4_version() const { return _px4_version; }
	const std::string &problem() const { return _problem; } ///< empty: PX4 has gone without a word

private:
	template<typename Message>
	void add(simulator_link::Type type, const Message &message, const void *rest = nullptr, std::size_t size = 0);
	void send(uint64_t time_us);

	Result receive(Deadline deadline);
	std::string what_is_late() const;
	void name_topics();
	Result check_topics();
	Result fail(Result result, std::string problem);

	/** The messages of a turn. Each function returns false if this cannot be PX4 */
	bool read(simulator_link::Reader message);
	bool read_info(const simulator_link::Reader &message);
	bool read_format(const simulator_link::Reader &message);
	bool read_topic(const simulator_link::Reader &message);
	bool read_samples(const simulator_link::Reader &message);
	bool read_end(const simulator_link::Reader &message);

	const std::unique_ptr<Connection> _connection;
	Topics &_topics;
	std::string _px4_version{};
	uint32_t _link_version{0};
	std::map<std::string, std::string> _formats{};
	std::vector<Topic *> _asked_for{}; ///< in this order. nullptr: PX4 has answered
	std::vector<Topic *> _by_number{};
	std::vector<std::string> _lacks{}; ///< what the program needs and this PX4 does not have
	std::string _said{};               ///< the texts of PX4 in the last turn

	std::vector<uint8_t> _turn{};      ///< the next one, as far as the program has written it
	uint32_t _sequence{0};
	uint64_t _time_us{0};
	uint64_t _clock_us{0};             ///< of PX4. It does not stand at 0 in the boot
	uint64_t _next_time_us{0};
	bool _is_waiting{false};           ///< for the answer to a turn
	bool _is_refused{false};
	std::string _problem{};
};

} // namespace px4_sitl
