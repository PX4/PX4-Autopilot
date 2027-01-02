/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file topics.hpp
 *
 * The topics that the program has named, and what the last step has brought.
 */
#pragma once

#include "conversion.hpp"

#include <px4_sitl/px4_sitl.hpp>

#include <deque>

namespace px4_sitl
{

class Topic
{
public:
	Topic(const char *topic, Access how, int which, const char *description, Layout layout) :
		name(topic), access(how), instance(which), fields(description), _layout(std::move(layout)), _latest(_layout.size) {}

	const std::string name;
	const Access access;
	const int instance;
	const std::string fields; ///< of the program's struct

	/*
	 * PX4 comes and goes, the topic stays
	 */

	void forget_px4();

	/** PX4 has a number and a layout for it. @param problems gets what the program wants and PX4 does not have */
	void meet_px4(uint16_t number, const Layout &layout, std::vector<std::string> &problems);

	/** Before PX4 runs: the last message is for its first step */
	void keep(const void *message) { _kept.assign(static_cast<const uint8_t *>(message), static_cast<const uint8_t *>(message) + _layout.size); }
	void drop_kept() { _kept.clear(); }
	const void *kept() const { return _kept.empty() ? nullptr : _kept.data(); }

	bool is_known_to_px4() const { return _number >= 0; }
	uint16_t number() const { return static_cast<uint16_t>(_number); }

	/** @return the message in PX4's layout, valid until the next call */
	const std::vector<uint8_t> &to_px4(const void *message);

	/** @return false if this is no message of this topic */
	bool take_from_px4(const uint8_t *data, std::size_t size);
	void count_lost(uint32_t samples) { _lost += samples; }

	/*
	 * For the program
	 */

	void forget_samples() { _samples.clear(); }
	int received() const { return static_cast<int>(_samples.size() / _latest.size()); }
	const void *samples() const { return _samples.data(); }
	const void *latest() const { return _latest.data(); }
	uint64_t lost() const { return _lost; }

private:
	Layout _layout; ///< of the program's struct
	int _number{-1};
	Conversion _conversion{};
	std::vector<uint8_t> _kept{};
	std::vector<uint8_t> _px4_message{};
	std::vector<uint8_t> _samples{};
	std::vector<uint8_t> _latest;
	uint64_t _lost{0};
};

/** In the order in which the program has named them */
class Topics
{
public:
	/**
	 * The same topic again is the one that is there already, so that a program can name its topics before each start.
	 * @return its number for the program, -1 if the description is wrong
	 */
	int add(const char *name, Access access, int instance, const char *fields, std::size_t size);

	/** @return nullptr if there is none with this number */
	Topic *find(int number);

	/** @return whether the program writes a topic with this name */
	bool is_written(const std::string &name) const;

	/** @return what is wrong with the names, empty if nothing is. PX4 would start, and never be ready to fly */
	std::string find_mistake() const;

	std::deque<Topic>::iterator begin() { return _topics.begin(); }
	std::deque<Topic>::iterator end() { return _topics.end(); }
	std::size_t size() const { return _topics.size(); }

private:
	std::deque<Topic> _topics{}; ///< they never move
	std::string _mistake{};      ///< the first one. It does not go away, as the topics don't
};

} // namespace px4_sitl
