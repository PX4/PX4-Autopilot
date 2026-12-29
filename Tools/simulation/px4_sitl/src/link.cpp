/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "link.hpp"

#include <algorithm>
#include <cstring>

namespace px4_sitl
{

namespace
{

constexpr uint64_t LONGEST_STEP_US = 1000000; ///< PX4 takes a longer one for a mistake in the time base, such as UTC
constexpr std::size_t MOST_SAMPLES = simulator_link::MAX_TURN_SIZE / 2; ///< [bytes] of a step, so that the turn has room for its end

template<typename Message>
std::string text_behind(const simulator_link::Reader &message)
{
	return {reinterpret_cast<const char *>(message.rest<Message>()), message.rest_size<Message>()};
}

std::string to_us(uint64_t time) { return " to " + std::to_string(time) + " us"; }

} // namespace

Result Link::open(Deadline deadline)
{
	_is_waiting = true; // for the greeting, the only turn that nobody has asked for
	Result result = receive(deadline);

	if (result == Result::Ok && _link_version != simulator_link::PROTOCOL_VERSION) {
		return fail(Result::Refused, "PX4 " + _px4_version + " speaks version " + std::to_string(_link_version) +
			    " of the link, and this program version "
			    + std::to_string(simulator_link::PROTOCOL_VERSION) + ": build it with the px4_sitl of that PX4");
	}

	if (result == Result::Ok) {
		name_topics();
		send(0);
		result = receive(deadline);
	}

	if (result == Result::Ok) { result = check_topics(); }

	if (result == Result::Ok) {
		send(0);
		result = receive(deadline);
	}

	for (Topic &topic : _topics) {
		if (result == Result::Ok && topic.kept() != nullptr) {
			write(topic, topic.kept());
			topic.drop_kept();
		}
	}

	return result;
}

/** PX4 counts the instances of a sensor in the order in which it gets the names */
void Link::name_topics()
{
	for (Topic &topic : _topics) { _asked_for.push_back(&topic); }

	std::stable_sort(_asked_for.begin(), _asked_for.end(), [](const Topic * a, const Topic * b) { return a->instance < b->instance; });

	for (const Topic *topic : _asked_for) {
		simulator_link::Want want{};
		want.access = static_cast<uint8_t>(topic->access);
		want.instance = static_cast<uint8_t>(topic->instance);
		add(simulator_link::Type::Want, want, topic->name.data(), topic->name.size());
	}
}

/** PX4 has described the topics that it has. Is that all that the program needs? */
Result Link::check_topics()
{
	for (const Topic *topic : _asked_for) {
		if (topic != nullptr) {
			const bool is_full = _said.find("no instance left of " + topic->name) != std::string::npos;
			_lacks.push_back(topic->name + ": PX4 " + _px4_version + (is_full ? " has no instance left" : " has no such topic"));
		}
	}

	std::string all;

	for (const std::string &lack : _lacks) { all += (all.empty() ? "" : "; ") + lack; }

	return all.empty() ? Result::Ok : fail(Result::Refused, all);
}

void Link::write(Topic &topic, const void *message)
{
	if (_turn.size() > MOST_SAMPLES) { return; } // begin_step() tells it. A program that never steps does not fill the memory

	simulator_link::Data data{};
	data.id = topic.number();
	const std::vector<uint8_t> &px4_message = topic.to_px4(message);
	add(simulator_link::Type::Data, data, px4_message.data(), px4_message.size());
}

Result Link::begin_step(uint64_t time_us)
{
	if (_is_waiting) { return fail(Result::Refused, "the step" + to_us(_next_time_us) + " is not finished, finish_step() comes first"); }

	const auto refuse = [this](const std::string & mistake) {
		_turn.clear(); // the samples of a step that is refused are lost, whoever refuses it
		return fail(Result::Refused, mistake);
	};

	if (time_us <= _clock_us) { return refuse("time has to move forward, not from " + std::to_string(_clock_us) + to_us(time_us)); }

	if (time_us - _clock_us > LONGEST_STEP_US) {
		return refuse("a step has at most a second, not from " + std::to_string(_clock_us) + to_us(time_us) +
			      ". Time counts from the start of PX4");
	}

	if (_turn.size() > MOST_SAMPLES) { return refuse("there are more samples than a step can carry"); }

	send(time_us);
	return Result::Ok;
}

Result Link::finish_step(Deadline deadline)
{
	return _is_waiting ? receive(deadline) : fail(Result::Refused, "there is no step to finish");
}

template<typename Message>
void Link::add(simulator_link::Type type, const Message &message, const void *rest, std::size_t size)
{
	simulator_link::Writer<std::vector<uint8_t>> writer{_turn};

	if (_turn.empty()) { writer.add(simulator_link::Type::Sync, simulator_link::Sync{}); }

	writer.add(type, message, rest, size);
}

/** @param time_us 0 if this turn is no step */
void Link::send(uint64_t time_us)
{
	simulator_link::EndOfTurn end{};
	end.time = time_us;
	end.sequence = ++_sequence;
	add(simulator_link::Type::EndOfTurn, end);
	_connection->send(_turn);
	_turn.clear();
	_next_time_us = time_us;
	_is_waiting = true;
}

std::string Link::what_is_late() const
{
	switch (_sequence) {
	case 0: return "greeted";

	case 1: return "described its topics";

	case 2: return "finished its startup script";

	default: return "finished the step" + to_us(_next_time_us);
	}
}

Result Link::receive(Deadline deadline)
{
	const uint8_t *answer = nullptr;
	std::size_t size = 0;
	const Connection::Event event = _connection->receive(deadline, answer, size);

	if (event == Connection::Event::Late) { return fail(Result::Late, "PX4 has not " + what_is_late()); }

	_is_waiting = false;

	if (event == Connection::Event::Closed) { return fail(Result::Ended, ""); }

	const std::size_t begin = (_sequence == 0) ? sizeof(simulator_link::FileHeader) : 0; // the greeting begins as a file does
	_said.clear();

	for (Topic &topic : _topics) {
		if (_next_time_us > 0) { topic.forget_samples(); } // those of the boot belong together
	}

	if (event == Connection::Event::Nonsense || !read({answer + begin, size - begin})) {
		return fail(Result::Ended, "this is not PX4, or it has answered something else than what it was asked");
	}

	return _is_refused ? fail(Result::Refused, (_next_time_us > 0 ? "PX4 refuses the step: " : "PX4 refuses to start: ") + _said) : Result::Ok;
}

bool Link::read(simulator_link::Reader message)
{
	using simulator_link::Type;
	bool is_px4 = true, has_ended = false;

	while (is_px4 && message.next()) {
		switch (message.type()) {
		case Type::Info: is_px4 = read_info(message); break;

		case Type::Format: is_px4 = read_format(message); break;

		case Type::AddTopic: is_px4 = read_topic(message); break;

		case Type::Data:
		case Type::Lost: is_px4 = read_samples(message); break;

		case Type::Text: _said += (_said.empty() ? "" : "; ") + text_behind<simulator_link::Text>(message); break;

		case Type::EndOfTurn: has_ended = is_px4 = read_end(message); break;

		default: break; // of a newer version
		}
	}

	return has_ended;
}

bool Link::read_info(const simulator_link::Reader &message)
{
	simulator_link::KeyValue info{};
	const auto is = [&](const char *key) { return info.key_length == std::strlen(key) && std::memcmp(message.rest<simulator_link::KeyValue>(), key, info.key_length) == 0; };
	uint32_t value = 0;

	if (!message.get(info) || message.rest_size<simulator_link::KeyValue>() < info.key_length) { return false; }

	if (message.rest_size<simulator_link::KeyValue>() == info.key_length + sizeof(value)) {
		std::memcpy(&value, message.rest<simulator_link::KeyValue>() + info.key_length, sizeof(value));
	}

	if (is("uint32_t link_version")) { _link_version = value; }

	if (is("uint32_t ver_sw_release")) {
		_px4_version = 'v' + std::to_string(value >> 24) + '.' + std::to_string(value >> 16 & 0xFF) + '.' + std::to_string(value >> 8 & 0xFF);
	}

	return true;
}

bool Link::read_format(const simulator_link::Reader &message)
{
	const std::string format = text_behind<simulator_link::Header>(message);
	const std::size_t colon = format.find(':');

	if (colon == std::string::npos) { return false; }

	_formats[format.substr(0, colon)] = format.substr(colon + 1);
	return true;
}

/** The answers have the order of the questions. Without an answer PX4 does not have the topic */
bool Link::read_topic(const simulator_link::Reader &message)
{
	simulator_link::AddTopic added{};

	if (!message.get(added)) { return false; }

	const std::string name = text_behind<simulator_link::AddTopic>(message);
	const auto topic = std::find_if(_asked_for.begin(), _asked_for.end(), [&](const Topic * asked) { return asked != nullptr && asked->name == name; });
	Layout layout;

	if (topic == _asked_for.end()) { return false; }

	Topic &known = **topic;
	*topic = nullptr;
	std::vector<std::string> problems;

	if (layout.read(_formats[name])) {
		known.meet_px4(added.id, layout, problems);

	} else {
		problems.emplace_back("other messages inside of it, and no program can use those");
	}

	_by_number.resize(std::max(_by_number.size(), added.id + std::size_t{1}));
	_by_number[added.id] = &known;

	if (known.access == Access::WriteInstance && known.instance != added.instance) {
		problems.emplace_back("made it instance " + std::to_string(added.instance) + " and not " + std::to_string(known.instance) +
				      ", because there is one already");
	}

	for (const std::string &problem : problems) { _lacks.push_back(name + ": PX4 " + _px4_version + " has " + problem); }

	return true;
}

bool Link::read_samples(const simulator_link::Reader &message)
{
	const bool is_data = message.type() == simulator_link::Type::Data;
	simulator_link::Data data{};
	simulator_link::Lost lost{};

	if (is_data ? !message.get(data) : !message.get(lost)) { return false; }

	const uint16_t number = is_data ? data.id : lost.id;

	if (number >= _by_number.size() || _by_number[number] == nullptr) { return false; }

	Topic &topic = *_by_number[number];

	if (is_data) { return topic.take_from_px4(message.rest<simulator_link::Data>(), message.rest_size<simulator_link::Data>()); }

	topic.count_lost(lost.count);
	return true;
}

bool Link::read_end(const simulator_link::Reader &message)
{
	simulator_link::EndOfTurn end{};

	if (!message.get(end) || end.sequence != _sequence) { return false; }

	_is_refused = end.status != static_cast<uint8_t>(simulator_link::Status::Ok);
	_clock_us = end.time;

	if (_is_refused || _next_time_us == 0) { return true; } // no step

	_time_us = end.time;
	return _time_us == _next_time_us;
}

Result Link::fail(Result result, std::string problem)
{
	_problem = std::move(problem);
	return result;
}

} // namespace px4_sitl
