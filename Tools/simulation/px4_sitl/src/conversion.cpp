/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "conversion.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>

namespace px4_sitl
{

namespace
{

using Kind = Type::Kind;

constexpr Type TYPES[] {
	{"int8_t", 1, Kind::Signed}, {"int16_t", 2, Kind::Signed}, {"int32_t", 4, Kind::Signed}, {"int64_t", 8, Kind::Signed},
	{"uint8_t", 1, Kind::Unsigned}, {"uint16_t", 2, Kind::Unsigned}, {"uint32_t", 4, Kind::Unsigned}, {"uint64_t", 8, Kind::Unsigned},
	{"float", 4, Kind::Real}, {"double", 8, Kind::Real}, {"bool", 1, Kind::Bool}, {"char", 1, Kind::Text}
};

constexpr std::size_t LARGEST_MESSAGE = 65533; // the link has 16 bits for the size of this and a number

/** @return whether each number of the one type is one of the other, too */
bool holds(const Type &to, const Type &from)
{
	return (to.kind == from.kind && to.size >= from.size) || (to.kind == Kind::Signed && from.kind == Kind::Unsigned && to.size > from.size);
}

void widen(const Type &from_type, const uint8_t *from, const Type &to_type, uint8_t *to)
{
	if (from_type.kind == Kind::Real) {
		float number = 0.f;
		std::memcpy(&number, from, sizeof(number));
		const double wide = static_cast<double>(number);
		std::memcpy(to, &wide, sizeof(wide));

	} else {
		const bool is_negative = from_type.kind == Kind::Signed && (from[from_type.size - 1] & 0x80) != 0;
		std::memset(to, is_negative ? 0xFF : 0, to_type.size);
		std::memcpy(to, from, from_type.size);
	}
}

} // namespace

bool Layout::read(const std::string &description)
{
	*this = {};

	for (std::size_t begin = 0, end; begin < description.size(); begin = end + 1) {
		end = description.find(';', begin);
		const std::size_t space = description.find(' ', begin);

		if (end == std::string::npos || space > end) { return false; }

		// "type name" or "type[count] name"
		const std::size_t bracket = std::min(description.find('[', begin), space);
		const bool is_array = bracket < space;
		const std::string type_name = description.substr(begin, bracket - begin), name = description.substr(space + 1, end - space - 1);
		const auto *const type = std::find_if(std::begin(TYPES), std::end(TYPES), [&](const Type & known) { return type_name == known.name; });
		char *behind = nullptr;
		const std::size_t count = is_array ? std::strtoul(&description[bracket + 1], &behind, 10) : 1;

		const bool is_closed = !is_array || (behind == &description[space - 1] && *behind == ']');

		if (type == std::end(TYPES) || count == 0 || count > LARGEST_MESSAGE || !is_closed) { return false; }

		const bool is_padding = name.compare(0, 8, "_padding") == 0;

		if (!is_padding) { fields.push_back({name, type, size, count}); }

		padding = is_padding ? count * type->size : 0;
		size += count * type->size;

		if (size > LARGEST_MESSAGE) { return false; }
	}

	return true;
}

bool Layout::is_natural() const
{
	return std::all_of(fields.begin(), fields.end(), [](const Field & field) { return field.offset % field.type->size == 0; });
}

Conversion::Conversion(const Layout &program, const Layout &px4, bool to_px4, std::vector<std::string> &problems)
{
	for (const Field &field : program.fields) {
		const auto match = std::find_if(px4.fields.begin(), px4.fields.end(), [&](const Field & known) { return known.name == field.name; });

		if (match == px4.fields.end()) {
			problems.push_back("no field " + field.name);
			continue;
		}

		const Field &from = to_px4 ? field : *match, &to = to_px4 ? *match : field;

		if (!holds(*to.type, *from.type)) {
			problems.push_back(field.name + " as " + match->type->name + " and not as " + field.type->name);
			continue;
		}

		if (field.count > match->count && field.type->kind != Kind::Text) {
			problems.push_back(field.name + '[' + std::to_string(match->count) + "] and not " + field.name + '[' + std::to_string(field.count) + ']');
			continue;
		}

		const std::size_t count = std::min(from.count, to.count);
		_steps.push_back({from.type, to.type, from.offset, to.offset, count, to.type->kind == Kind::Text &&count < from.count});
	}
}

void Conversion::run(const uint8_t *from, uint8_t *to) const
{
	for (const Step &step : _steps) {
		const Type &from_type = *step.from_type, &to_type = *step.to_type;

		if (from_type.size == to_type.size) {
			std::memcpy(to + step.to, from + step.from, step.count * from_type.size);

		} else {
			for (std::size_t i = 0; i < step.count; i++) { widen(from_type, from + step.from + i * from_type.size, to_type, to + step.to + i * to_type.size); }
		}

		if (step.cuts_text) { to[step.to + step.count - 1] = '\0'; }
	}
}

} // namespace px4_sitl
