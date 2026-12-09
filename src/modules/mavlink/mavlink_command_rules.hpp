/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file mavlink_command_rules.hpp
 *
 * Rules for a MAV_CMD, declared by the module that acknowledges it, and the
 * one generic check that enforces them on every command and mission item.
 *
 * A command has exactly one module that acknowledges it, so it has one
 * declaration: two are a build error. Where that module leaves the command
 * to others, e.g. by switching to a mode, the rules cover what those read.
 * As a mission item, navigator executes it. A DO_* item navigator passes on
 * as a vehicle_command to the module that acknowledges it, so that module's
 * declaration covers both. A NAV_* item means something different in a
 * mission, so it has a second declaration, missionOnly(), from navigator.
 *
 * The rules only reject what PX4 would misread. What depends on the vehicle
 * or its state, e.g. the vehicle type, is checked where the command is applied,
 * or for a mission by the feasibility check.
 *
 * A module declares, for each command it acknowledges: where the command may
 * appear (command and/or mission item), whether it needs COMMAND_INT, which
 * frames it accepts, and a rule for each param it uses. Params without a
 * rule are unused and must be unset (NaN or 0).
 *
 * A module lists its commands in a header given as MAVLINK_COMMANDS to
 * px4_add_module(), in the namespace named like the module's MAIN, e.g.:
 *
 *	namespace mavlink_command_rules::navigator
 *	{
 *	inline constexpr CommandRules kCommands[] = {
 *		Command(MAV_CMD_DO_REPOSITION).commandOnly()
 *		.frames(MAV_FRAME_GLOBAL, MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_FRAME_GLOBAL_TERRAIN_ALT)
 *		.param(1, Number().optional().min(-1.f))
 *		.param(7, Number().optional().greaterThan(0.f, MAV_FRAME_GLOBAL_TERRAIN_ALT)),
 *	};
 *	}
 *
 * Only mavlink includes it, so the module does not depend on the MAVLink
 * headers. The build collects the headers of the modules in the build into
 * declaredRules(), that mavlink checks every command against.
 *
 * Checks that depend on the vehicle state (home set, terrain estimate, ...)
 * stay in the module that executes the command.
 */

#pragma once

#include "mavlink_bridge_header.h"

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace mavlink_command_rules
{

static constexpr int kParamCount = 7;
static constexpr float kInfinity = INFINITY;

/** A frame value that matches any frame, for rules that apply in every frame. */
static constexpr uint8_t kAnyFrame = UINT8_MAX;

/** How the command or mission item arrived. COMMAND_LONG has no frame field. */
enum class Transport : uint8_t {
	CommandLong,
	CommandInt,
	MissionItem,
};

/** Rule for the value of one param. Build it with Number() and the methods below. */
struct ParamRule {
	bool is_used{false};
	bool is_ignored{false};      ///< any value is accepted, and none is acted on
	bool is_optional{false};     ///< NaN is allowed, and means "default" or "unchanged"
	bool is_integer{false};
	float min_value{-kInfinity}; ///< inclusive
	float max_value{kInfinity};  ///< inclusive
	uint32_t allowed_bits{0};    ///< if not 0: an integer with only these bits set
	uint32_t allowed_values{0};  ///< if not 0: bit n set means the value n is allowed (n < 32)
	float greater_than_value{-kInfinity};      ///< exclusive lower bound, applied in greater_than_frame only
	uint8_t greater_than_frame{kAnyFrame};

	constexpr ParamRule optional() const { ParamRule r = *this; r.is_optional = true; return r; }
	constexpr ParamRule integer() const { ParamRule r = *this; r.is_integer = true; return r; }
	constexpr ParamRule min(float value) const { ParamRule r = *this; r.min_value = value; return r; }
	constexpr ParamRule max(float value) const { ParamRule r = *this; r.max_value = value; return r; }
	constexpr ParamRule range(float min_v, float max_v) const { return min(min_v).max(max_v); }

	constexpr ParamRule bitmask(uint32_t bits) const
	{
		ParamRule r = integer();
		r.allowed_bits = bits;
		return r;
	}

	/** One of the given values, each below 32, e.g. an enum. */
	template<typename... Values>
	constexpr ParamRule oneOf(Values... values) const
	{
		ParamRule r = integer();
		r.allowed_values |= ((1u << static_cast<uint32_t>(values)) | ...);
		return r;
	}

	/** The value must be strictly greater than value, in the given frame only (or in every frame). */
	constexpr ParamRule greaterThan(float value, uint8_t frame = kAnyFrame) const
	{
		ParamRule r = *this;
		r.greater_than_value = value;
		r.greater_than_frame = frame;
		return r;
	}
};

/** A used param that must be a finite number. */
constexpr ParamRule Number()
{
	ParamRule r{};
	r.is_used = true;
	return r;
}

/** A param PX4 does not act on, but accepts any value for, because clients set it. */
constexpr ParamRule Ignored()
{
	ParamRule r = Number();
	r.is_ignored = true;
	return r;
}

constexpr ParamRule Latitude() { return Number().range(-90.f, 90.f); }
constexpr ParamRule Longitude() { return Number().range(-180.f, 180.f); }

/** Rules for one MAV_CMD. Build it with Command() and the methods below. */
struct CommandRules {
	uint16_t command{0};
	bool as_command{true};
	bool as_mission_item{true};
	bool command_int_only{false};
	uint32_t frame_mask{0}; ///< bit n set: MAV_FRAME n is accepted. 0: the frame is not checked.
	ParamRule params[kParamCount] {};

	constexpr CommandRules commandOnly() const { CommandRules c = *this; c.as_mission_item = false; return c; }
	constexpr CommandRules missionOnly() const { CommandRules c = *this; c.as_command = false; return c; }
	constexpr CommandRules commandIntOnly() const { CommandRules c = *this; c.command_int_only = true; return c; }

	/** Accepted frames. Give the base frames: the deprecated _INT variants map to them. */
	template<typename... Frames>
	constexpr CommandRules frames(Frames... accepted) const
	{
		CommandRules c = *this;
		c.frame_mask |= ((1u << static_cast<uint8_t>(accepted)) | ...);
		return c;
	}

	/** Rule for param index (1-7). */
	constexpr CommandRules param(int index, ParamRule rule) const
	{
		CommandRules c = *this;
		c.params[index - 1] = rule;
		return c;
	}
};

constexpr CommandRules Command(uint16_t command)
{
	CommandRules c{};
	c.command = command;
	return c;
}

/** The deprecated _INT frames mean the same as their base frame. */
constexpr uint8_t baseFrame(uint8_t frame)
{
	switch (frame) {
	case MAV_FRAME_GLOBAL_INT: return MAV_FRAME_GLOBAL;

	case MAV_FRAME_GLOBAL_RELATIVE_ALT_INT: return MAV_FRAME_GLOBAL_RELATIVE_ALT;

	case MAV_FRAME_GLOBAL_TERRAIN_ALT_INT: return MAV_FRAME_GLOBAL_TERRAIN_ALT;

	default: return frame;
	}
}

/** A command or mission item to check, with its params decoded (x/y as degrees for global frames, NaN if unset). */
struct Input {
	Transport transport{Transport::CommandLong};
	uint8_t frame{MAV_FRAME_GLOBAL}; ///< ignored for COMMAND_LONG, which is taken as MAV_FRAME_GLOBAL
	double params[kParamCount] {};
};

enum class Outcome : uint8_t {
	Ok,
	NotAsCommand,     ///< a mission-only command sent as a command
	NotAsMissionItem, ///< a command-only command in a mission
	NeedsCommandInt,  ///< sent as COMMAND_LONG, but needs COMMAND_INT
	UnsupportedFrame,
	InvalidParam,     ///< see Result::param and Result::problem
};

enum class ParamProblem : uint8_t {
	None,
	NotUnused,     ///< an unused param is set
	Missing,       ///< a required param is NaN
	NotFinite,
	NotInteger,
	BelowMin,
	AboveMax,
	InvalidBits,
	NotAllowed,    ///< not one of the allowed values
	NotGreaterThan,
};

struct Result {
	Outcome outcome{Outcome::Ok};
	uint8_t param{0}; ///< 1-7 for Outcome::InvalidParam
	ParamProblem problem{ParamProblem::None};

	bool ok() const { return outcome == Outcome::Ok; }
};

// Only std::isnan and std::isfinite: NuttX has no double versions of the other <cmath> functions

/** Unset: NaN or ±0, the value ground stations send for unused params. */
inline bool isUnset(double value)
{
	return std::isnan(value) || (value <= 0.0 && value >= 0.0);
}

/** For a finite value. */
inline bool isWholeNumber(double value)
{
	// from 2^53 on, every double is a whole number, and an int64_t holds all below
	constexpr double kAllWhole = 9007199254740992.0;

	if (value >= kAllWhole || value <= -kAllWhole) {
		return true;
	}

	const double whole = static_cast<double>(static_cast<int64_t>(value));
	return value <= whole && value >= whole;
}

inline ParamProblem checkParam(const ParamRule &rule, double value, uint8_t frame)
{
	if (!rule.is_used) {
		return isUnset(value) ? ParamProblem::None : ParamProblem::NotUnused;
	}

	if (rule.is_ignored) {
		return ParamProblem::None;
	}

	if (std::isnan(value)) {
		return rule.is_optional ? ParamProblem::None : ParamProblem::Missing;
	}

	if (!std::isfinite(value)) {
		return ParamProblem::NotFinite;
	}

	if (rule.is_integer && !isWholeNumber(value)) {
		return ParamProblem::NotInteger;
	}

	if (value < static_cast<double>(rule.min_value)) {
		return ParamProblem::BelowMin;
	}

	if (value > static_cast<double>(rule.max_value)) {
		return ParamProblem::AboveMax;
	}

	if (rule.allowed_bits != 0) {
		if (value < 0.0 || value > static_cast<double>(UINT32_MAX)
		    || (static_cast<uint32_t>(value) & ~rule.allowed_bits) != 0) {
			return ParamProblem::InvalidBits;
		}
	}

	if (rule.allowed_values != 0) {
		if (value < 0.0 || value >= 32.0 || (rule.allowed_values & (1u << static_cast<uint32_t>(value))) == 0) {
			return ParamProblem::NotAllowed;
		}
	}

	if ((rule.greater_than_frame == kAnyFrame || rule.greater_than_frame == frame)
	    && !(value > static_cast<double>(rule.greater_than_value))) {
		return ParamProblem::NotGreaterThan;
	}

	return ParamProblem::None;
}

/** Check a command or mission item against the rules of its command. */
inline Result validate(const CommandRules &rules, const Input &input)
{
	Result result{};

	if (input.transport == Transport::MissionItem) {
		if (!rules.as_mission_item) {
			result.outcome = Outcome::NotAsMissionItem;
			return result;
		}

	} else if (!rules.as_command) {
		result.outcome = Outcome::NotAsCommand;
		return result;
	}

	if (input.transport == Transport::CommandLong && rules.command_int_only) {
		result.outcome = Outcome::NeedsCommandInt;
		return result;
	}

	const uint8_t frame = (input.transport == Transport::CommandLong) ? static_cast<uint8_t>(MAV_FRAME_GLOBAL)
			      : baseFrame(input.frame);

	if (rules.frame_mask != 0 && (frame >= 32 || (rules.frame_mask & (1u << frame)) == 0)) {
		result.outcome = Outcome::UnsupportedFrame;
		return result;
	}

	for (int i = 0; i < kParamCount; ++i) {
		const ParamProblem problem = checkParam(rules.params[i], input.params[i], frame);

		if (problem != ParamProblem::None) {
			result.outcome = Outcome::InvalidParam;
			result.param = static_cast<uint8_t>(i + 1);
			result.problem = problem;
			return result;
		}
	}

	return result;
}

/** The rules one module declares. */
struct DeclaredCommands {
	const CommandRules *rules;
	size_t count;
};

template<size_t N>
constexpr DeclaredCommands declared(const CommandRules(&rules)[N])
{
	return DeclaredCommands{rules, N};
}

constexpr bool appliesTo(const CommandRules &rules, Transport transport)
{
	return transport == Transport::MissionItem ? rules.as_mission_item : rules.as_command;
}

/** The rules of command that apply to how it arrived, or nullptr if there are none. */
template<size_t M>
const CommandRules *findRules(const DeclaredCommands(&modules)[M], uint16_t command, Transport transport)
{
	for (const DeclaredCommands &module : modules) {
		for (size_t i = 0; i < module.count; ++i) {
			if (module.rules[i].command == command && appliesTo(module.rules[i], transport)) {
				return &module.rules[i];
			}
		}
	}

	return nullptr;
}

template<size_t N>
const CommandRules *findRules(const CommandRules(&rules)[N], uint16_t command, Transport transport)
{
	const DeclaredCommands modules[] {declared(rules)};
	return findRules(modules, command, transport);
}

constexpr bool overlap(const CommandRules &a, const CommandRules &b)
{
	return a.command == b.command
	       && ((a.as_command && b.as_command) || (a.as_mission_item && b.as_mission_item));
}

/**
 * True if two declarations of a command both apply to commands, or both to mission items.
 * A command may have one declaration for each, e.g. from commander and navigator.
 */
template<size_t M>
constexpr bool hasDuplicates(const DeclaredCommands(&modules)[M])
{
	for (size_t m = 0; m < M; ++m) {
		for (size_t i = 0; i < modules[m].count; ++i) {
			// against the rest of this module and all later modules
			for (size_t n = m; n < M; ++n) {
				for (size_t j = (n == m) ? i + 1 : 0; j < modules[n].count; ++j) {
					if (overlap(modules[m].rules[i], modules[n].rules[j])) {
						return true;
					}
				}
			}
		}
	}

	return false;
}

template<size_t N>
constexpr bool hasDuplicates(const CommandRules(&rules)[N])
{
	const DeclaredCommands modules[] {declared(rules)};
	return hasDuplicates(modules);
}

/** Short text for a param problem, for the message to the user. */
inline const char *describe(ParamProblem problem)
{
	switch (problem) {
	case ParamProblem::None: return "ok";

	case ParamProblem::NotUnused: return "is not used and must be unset";

	case ParamProblem::Missing: return "is required";

	case ParamProblem::NotFinite: return "must be finite";

	case ParamProblem::NotInteger: return "must be a whole number";

	case ParamProblem::BelowMin: return "is too small";

	case ParamProblem::AboveMax: return "is too large";

	case ParamProblem::InvalidBits: return "has invalid flags";

	case ParamProblem::NotAllowed: return "has an unsupported value";

	case ParamProblem::NotGreaterThan: return "is too small for this frame";
	}

	return "is invalid";
}

} // namespace mavlink_command_rules
