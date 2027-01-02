/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "topics.hpp"

#include <algorithm>

namespace px4_sitl
{

void Topic::forget_px4()
{
	_number = -1;
	_samples.clear();
	std::fill(_latest.begin(), _latest.end(), uint8_t{0});
	_lost = 0;
}

void Topic::meet_px4(uint16_t number, const Layout &layout, std::vector<std::string> &problems)
{
	_number = number;
	_conversion = Conversion{_layout, layout, access != Access::Read, problems};
	_px4_message.assign(layout.size - layout.padding, 0); // the link leaves out the padding at the end. What the program does not have is 0
}

const std::vector<uint8_t> &Topic::to_px4(const void *message)
{
	_conversion.run(static_cast<const uint8_t *>(message), _px4_message.data());
	return _px4_message;
}

bool Topic::take_from_px4(const uint8_t *data, std::size_t size)
{
	if (access != Access::Read || size != _px4_message.size()) { return false; }

	_conversion.run(data, _latest.data());
	_samples.insert(_samples.end(), _latest.begin(), _latest.end());
	return true;
}

int Topics::add(const char *name, Access access, int instance, const char *fields, std::size_t size)
{
	const std::string which = std::string{name} + ", instance " + std::to_string(instance) + ": ";
	const bool reads = access == Access::Read;
	std::string mistake;
	Layout layout;

	for (std::size_t i = 0; i < _topics.size(); i++) {
		const Topic &known = _topics[i];

		if (known.name != name || known.instance != instance || (known.access == Access::Read) != reads) { continue; }

		if (known.access == access && known.fields == fields) { return static_cast<int>(i); }

		if (!reads) { mistake = "this program writes it with two different structs"; } // two that read it are fine
	}

	if (instance < 0 || instance > UINT8_MAX || (instance > 0 && access == Access::Write)) { mistake = "PX4 has no such instance"; }

	const bool is_described = layout.read(fields) && layout.is_natural() && layout.size == size && size > 0;

	if (!is_described) { mistake = '"' + std::string{fields} + "\" does not describe a struct of " + std::to_string(size) + " bytes"; }

	if (!mistake.empty() && _mistake.empty()) { _mistake = which + mistake; }

	if (!is_described) { return -1; }

	_topics.emplace_back(name, access, instance, fields, std::move(layout)); // with a mistake too, because the program goes on to use it
	return static_cast<int>(_topics.size()) - 1;
}

Topic *Topics::find(int number)
{
	return (number >= 0 && number < static_cast<int>(_topics.size())) ? &_topics[static_cast<std::size_t>(number)] : nullptr;
}

bool Topics::is_written(const std::string &name) const
{
	return std::any_of(_topics.begin(), _topics.end(), [&](const Topic & topic) { return topic.name == name && topic.access != Access::Read; });
}

std::string Topics::find_mistake() const
{
	if (!_mistake.empty()) { return _mistake; }

	for (const Topic &topic : _topics) {
		const auto comes_before = [&](const Topic & other) {
			return other.name == topic.name && other.access == topic.access && other.instance == topic.instance - 1;
		};

		if (topic.access == Access::WriteInstance && topic.instance > 0 && std::none_of(_topics.begin(), _topics.end(), comes_before)) {
			return topic.name + ": there is an instance " + std::to_string(topic.instance) + " and none before it. They count up from 0";
		}
	}

	return "";
}

} // namespace px4_sitl
