/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file conversion.hpp
 *
 * The program and PX4 have layouts of their own for a message. Fields are found by their names and copied.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace px4_sitl
{

/** Of a field in a message. Numbers are little endian, on every system that runs PX4's simulation */
struct Type {
	enum class Kind : uint8_t { Signed, Unsigned, Real, Bool, Text };

	const char *name;
	uint8_t size;
	Kind kind;
};

struct Field {
	std::string name;
	const Type *type;
	std::size_t offset;
	std::size_t count; ///< of an array
};

/** Where the fields of a message are */
struct Layout {
	std::vector<Field> fields{}; ///< without padding
	std::size_t size{0};
	std::size_t padding{0};      ///< of that at the end

	/**
	 * @param description in the words of a ULog file: "uint64_t timestamp;float[4] q;"
	 * @return false if there is a mistake in it, or a message inside of the message
	 */
	bool read(const std::string &description);

	/** @return whether a compiler puts the fields there, each at a multiple of its size */
	bool is_natural() const;
};

class Conversion
{
public:
	Conversion() = default;

	/**
	 * @param to_px4 the program writes this message, otherwise it reads it
	 * @param problems gets what is in the way, one for each field: "no field nav_state". An array of the program can be shorter than
	 * PX4's, but no longer one: PX4 would not have what is missing
	 */
	Conversion(const Layout &program, const Layout &px4, bool to_px4, std::vector<std::string> &problems);

	/** Fields that only `to` has stay as they are */
	void run(const uint8_t *from, uint8_t *to) const;

private:
	struct Step {
		const Type *from_type;
		const Type *to_type;
		std::size_t from;
		std::size_t to;
		std::size_t count;
		bool cuts_text;
	};

	std::vector<Step> _steps{};
};

} // namespace px4_sitl
