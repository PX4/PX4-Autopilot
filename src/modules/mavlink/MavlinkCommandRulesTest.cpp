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

#include <gtest/gtest.h>

#include "mavlink_command_rules.hpp"

using namespace mavlink_command_rules;

namespace
{

// DO_REPOSITION as navigator would declare it
constexpr CommandRules kReposition =
	Command(MAV_CMD_DO_REPOSITION).commandOnly()
	.frames(MAV_FRAME_GLOBAL, MAV_FRAME_GLOBAL_RELATIVE_ALT, MAV_FRAME_GLOBAL_TERRAIN_ALT)
	.param(1, Number().optional().min(-1)) // ground speed, -1: default
	.param(2, Number().bitmask(MAV_DO_REPOSITION_FLAGS_CHANGE_MODE))
	.param(4, Number().optional()) // yaw, NaN: unchanged
	.param(5, Latitude().optional())
	.param(6, Longitude().optional())
	.param(7, Number().optional().greaterThan(0, MAV_FRAME_GLOBAL_TERRAIN_ALT));

// The rules are plain data, built at compile time
static_assert(kReposition.command == MAV_CMD_DO_REPOSITION, "");
static_assert(!kReposition.has(CommandRules::kAsMissionItem), "");
static_assert(kReposition.params[6].min_frame == MAV_FRAME_GLOBAL_TERRAIN_ALT, "");
static_assert(!kReposition.params[2].has(ParamRule::kUsed), "");

constexpr double kNan = static_cast<double>(NAN);

Input commandInt(uint8_t frame, double p1, double p2, double p3, double p4, double p5, double p6, double p7)
{
	Input input{};
	input.transport = Transport::CommandInt;
	input.frame = frame;
	const double params[kParamCount] {p1, p2, p3, p4, p5, p6, p7};

	for (int i = 0; i < kParamCount; ++i) {
		input.params[i] = params[i];
	}

	return input;
}

Input commandLong(double p1, double p2, double p3, double p4, double p5, double p6, double p7)
{
	Input input = commandInt(MAV_FRAME_GLOBAL, p1, p2, p3, p4, p5, p6, p7);
	input.transport = Transport::CommandLong;
	return input;
}

} // namespace

// What QGroundControl sends must pass (PX4FirmwarePlugin.cc)
TEST(MavlinkCommandRulesTest, QgcRepositionAccepted)
{
	// guidedModeGotoLocation(), COMMAND_INT: speed -1, change mode, reserved 0, yaw NaN, AMSL altitude
	EXPECT_TRUE(validate(kReposition, commandInt(MAV_FRAME_GLOBAL, -1., 1., 0., kNan, 47.39, 8.54, 488.f)).ok());
	// the same without COMMAND_INT support
	EXPECT_TRUE(validate(kReposition, commandLong(-1., 1., 0., kNan, 47.39, 8.54, 488.f)).ok());
	// sendRepositionKeepLatLon(): position unset, only altitude and yaw
	EXPECT_TRUE(validate(kReposition, commandInt(MAV_FRAME_GLOBAL, -1., 1., 0., 1.57, kNan, kNan, 500.f)).ok());
	EXPECT_TRUE(validate(kReposition, commandInt(MAV_FRAME_GLOBAL, -1., 1., 0., 1.57, kNan, kNan, kNan)).ok());
}

TEST(MavlinkCommandRulesTest, DeprecatedIntFramesMapToBaseFrame)
{
	EXPECT_TRUE(validate(kReposition, commandInt(MAV_FRAME_GLOBAL_INT, -1., 1., 0., kNan, 47.39, 8.54, 488.f)).ok());
	EXPECT_TRUE(validate(kReposition, commandInt(MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, -1., 1., 0., kNan, 47.39, 8.54,
			     20.f)).ok());
	EXPECT_TRUE(validate(kReposition, commandInt(MAV_FRAME_GLOBAL_TERRAIN_ALT_INT, -1., 1., 0., kNan, 47.39, 8.54,
			     20.f)).ok());
}

TEST(MavlinkCommandRulesTest, UnsupportedFrame)
{
	const Result result = validate(kReposition, commandInt(MAV_FRAME_LOCAL_NED, -1., 1., 0., kNan, 10., 20., -5.f));
	EXPECT_EQ(result.outcome, Outcome::UnsupportedFrame);
}

TEST(MavlinkCommandRulesTest, TerrainAltitudeMustBePositive)
{
	for (const uint8_t frame : {MAV_FRAME_GLOBAL_TERRAIN_ALT, MAV_FRAME_GLOBAL_TERRAIN_ALT_INT}) {
		for (const double altitude : {0., -5.}) {
			const Result result = validate(kReposition, commandInt(frame, -1., 1., 0., kNan, 47.39, 8.54, altitude));
			EXPECT_EQ(result.outcome, Outcome::InvalidParam);
			EXPECT_EQ(result.param, 7);
			EXPECT_EQ(result.problem, ParamProblem::NotGreaterThan);
		}

		EXPECT_TRUE(validate(kReposition, commandInt(frame, -1., 1., 0., kNan, 47.39, 8.54, 0.5)).ok());
		EXPECT_TRUE(validate(kReposition, commandInt(frame, -1., 1., 0., kNan, 47.39, 8.54, kNan)).ok());
	}

	// The rule applies in the terrain frame only: 0 m AMSL and 0 m above home are valid targets
	EXPECT_TRUE(validate(kReposition, commandInt(MAV_FRAME_GLOBAL, -1., 1., 0., kNan, 47.39, 8.54, 0.)).ok());
	EXPECT_TRUE(validate(kReposition, commandInt(MAV_FRAME_GLOBAL_RELATIVE_ALT, -1., 1., 0., kNan, 47.39, 8.54, 0.)).ok());
}

TEST(MavlinkCommandRulesTest, UnusedParamMustBeUnset)
{
	// param3 is reserved: NaN and 0 are fine, anything else is rejected
	EXPECT_TRUE(validate(kReposition, commandInt(MAV_FRAME_GLOBAL, -1., 1., kNan, kNan, 47.39, 8.54, 488.)).ok());

	const Result result = validate(kReposition, commandInt(MAV_FRAME_GLOBAL, -1., 1., 3., kNan, 47.39, 8.54, 488.));
	EXPECT_EQ(result.outcome, Outcome::InvalidParam);
	EXPECT_EQ(result.param, 3);
	EXPECT_EQ(result.problem, ParamProblem::NotUnused);
}

TEST(MavlinkCommandRulesTest, ParamValues)
{
	// speed below -1
	Result result = validate(kReposition, commandInt(MAV_FRAME_GLOBAL, -2., 1., 0., kNan, 47.39, 8.54, 488.));
	EXPECT_EQ(result.param, 1);
	EXPECT_EQ(result.problem, ParamProblem::BelowMin);

	// unknown flag
	result = validate(kReposition, commandInt(MAV_FRAME_GLOBAL, -1., 2., 0., kNan, 47.39, 8.54, 488.));
	EXPECT_EQ(result.param, 2);
	EXPECT_EQ(result.problem, ParamProblem::InvalidBits);

	// flags must be a whole number
	result = validate(kReposition, commandInt(MAV_FRAME_GLOBAL, -1., 0.5, 0., kNan, 47.39, 8.54, 488.));
	EXPECT_EQ(result.param, 2);
	EXPECT_EQ(result.problem, ParamProblem::NotInteger);

	// flags are required
	result = validate(kReposition, commandInt(MAV_FRAME_GLOBAL, -1., kNan, 0., kNan, 47.39, 8.54, 488.));
	EXPECT_EQ(result.param, 2);
	EXPECT_EQ(result.problem, ParamProblem::Missing);

	// latitude out of range
	result = validate(kReposition, commandInt(MAV_FRAME_GLOBAL, -1., 1., 0., kNan, 91., 8.54, 488.));
	EXPECT_EQ(result.param, 5);
	EXPECT_EQ(result.problem, ParamProblem::AboveMax);

	// infinite altitude
	result = validate(kReposition, commandInt(MAV_FRAME_GLOBAL, -1., 1., 0., kNan, 47.39, 8.54,
			  static_cast<double>(INFINITY)));
	EXPECT_EQ(result.param, 7);
	EXPECT_EQ(result.problem, ParamProblem::NotFinite);
}

TEST(MavlinkCommandRulesTest, CommandOrMissionItem)
{
	Input mission_item = commandInt(MAV_FRAME_GLOBAL, -1., 1., 0., kNan, 47.39, 8.54, 488.);
	mission_item.transport = Transport::MissionItem;
	EXPECT_EQ(validate(kReposition, mission_item).outcome, Outcome::NotAsMissionItem);

	constexpr CommandRules fence_vertex = Command(MAV_CMD_NAV_FENCE_POLYGON_VERTEX_INCLUSION).missionOnly()
					      .param(1, Number().integer().min(3));
	EXPECT_EQ(validate(fence_vertex, commandLong(4., 0., 0., 0., 0., 0., 0.)).outcome, Outcome::NotAsCommand);
}

TEST(MavlinkCommandRulesTest, CommandIntOnly)
{
	constexpr CommandRules vtol_takeoff = Command(MAV_CMD_NAV_VTOL_TAKEOFF).commandIntOnly()
					      .frames(MAV_FRAME_GLOBAL)
					      .param(5, Latitude()).param(6, Longitude()).param(7, Number());

	EXPECT_EQ(validate(vtol_takeoff, commandLong(0., 0., 0., 0., 47.39, 8.54, 20.)).outcome, Outcome::NeedsCommandInt);
	EXPECT_TRUE(validate(vtol_takeoff, commandInt(MAV_FRAME_GLOBAL, 0., 0., 0., 0., 47.39, 8.54, 20.)).ok());
}

TEST(MavlinkCommandRulesTest, IgnoredParam)
{
	constexpr CommandRules rules = Command(MAV_CMD_DO_REPOSITION).param(3, Ignored());

	for (const double value : {0., 80., -1., kNan, static_cast<double>(INFINITY)}) {
		EXPECT_TRUE(validate(rules, commandInt(MAV_FRAME_GLOBAL, 0., 0., value, 0., 0., 0., 0.)).ok());
	}
}

TEST(MavlinkCommandRulesTest, WholeNumbers)
{
	constexpr CommandRules rules = Command(MAV_CMD_DO_SET_MODE).param(1, Number().integer());

	for (const double value : {0., -3., 1e9, 1e300, -1e300}) {
		EXPECT_TRUE(validate(rules, commandLong(value, 0., 0., 0., 0., 0., 0.)).ok()) << value;
	}

	for (const double value : {0.5, -2.25, 1e9 + 0.5}) {
		EXPECT_EQ(validate(rules, commandLong(value, 0., 0., 0., 0., 0., 0.)).problem, ParamProblem::NotInteger) << value;
	}
}

TEST(MavlinkCommandRulesTest, FindRules)
{
	static constexpr CommandRules table[] = {kReposition, Command(MAV_CMD_DO_SET_MODE)};
	static_assert(!hasDuplicates(table), "");

	static constexpr CommandRules duplicates[] = {kReposition, Command(MAV_CMD_DO_SET_MODE), Command(MAV_CMD_DO_REPOSITION)};
	static_assert(hasDuplicates(duplicates), "");

	EXPECT_EQ(findRules(table, MAV_CMD_DO_REPOSITION, Transport::CommandInt), &table[0]);
	EXPECT_EQ(findRules(table, MAV_CMD_DO_REPOSITION, Transport::MissionItem), nullptr); // command only
	EXPECT_EQ(findRules(table, MAV_CMD_DO_SET_MODE, Transport::CommandLong), &table[1]);
	EXPECT_EQ(findRules(table, MAV_CMD_DO_SET_MODE, Transport::MissionItem), &table[1]);
	EXPECT_EQ(findRules(table, MAV_CMD_NAV_TAKEOFF, Transport::CommandLong), nullptr);

	// one declaration for commands and one for mission items is fine
	static constexpr CommandRules takeoff[] = {Command(MAV_CMD_NAV_TAKEOFF).commandOnly(),
						   Command(MAV_CMD_NAV_TAKEOFF).missionOnly()
						  };
	static_assert(!hasDuplicates(takeoff), "");
	EXPECT_EQ(findRules(takeoff, MAV_CMD_NAV_TAKEOFF, Transport::CommandInt), &takeoff[0]);
	EXPECT_EQ(findRules(takeoff, MAV_CMD_NAV_TAKEOFF, Transport::MissionItem), &takeoff[1]);

	// but not two that both apply to mission items
	static constexpr CommandRules takeoff_twice[] = {Command(MAV_CMD_NAV_TAKEOFF),
							 Command(MAV_CMD_NAV_TAKEOFF).missionOnly()
							};
	static_assert(hasDuplicates(takeoff_twice), "");
}

TEST(MavlinkCommandRulesTest, OneOf)
{
	constexpr CommandRules rules = Command(MAV_CMD_DO_CHANGE_ALTITUDE)
				       .param(2, Number().oneOf(MAV_FRAME_GLOBAL, MAV_FRAME_GLOBAL_INT));

	for (const double value : {0., 5.}) {
		EXPECT_TRUE(validate(rules, commandLong(0., value, 0., 0., 0., 0., 0.)).ok()) << value;
	}

	for (const double value : {3., 6., -1., 32., 1e9}) {
		EXPECT_EQ(validate(rules, commandLong(0., value, 0., 0., 0., 0., 0.)).problem, ParamProblem::NotAllowed) << value;
	}

	EXPECT_EQ(validate(rules, commandLong(0., 5.5, 0., 0., 0., 0., 0.)).problem, ParamProblem::NotInteger);
}

namespace
{
constexpr CommandRules kModuleA[] = {Command(MAV_CMD_DO_SET_MODE).commandOnly(), Command(MAV_CMD_NAV_TAKEOFF).commandOnly()};
constexpr CommandRules kModuleB[] = {Command(MAV_CMD_NAV_TAKEOFF).missionOnly()};
constexpr CommandRules kModuleC[] = {Command(MAV_CMD_DO_GRIPPER), Command(MAV_CMD_DO_SET_MODE)};
} // namespace

TEST(MavlinkCommandRulesTest, DeclaredByModules)
{
	static constexpr DeclaredCommands modules[] = {declared(kModuleA, "a"), declared(kModuleB, "b")};
	static_assert(!hasDuplicates(modules), "");

	// DO_SET_MODE for commands in two modules
	static constexpr DeclaredCommands clash[] = {declared(kModuleA), declared(kModuleB), declared(kModuleC)};
	static_assert(hasDuplicates(clash), "");

	EXPECT_EQ(findRules(modules, MAV_CMD_NAV_TAKEOFF, Transport::CommandLong), &kModuleA[1]);
	EXPECT_EQ(findRules(modules, MAV_CMD_NAV_TAKEOFF, Transport::MissionItem), &kModuleB[0]);
	EXPECT_EQ(findRules(modules, MAV_CMD_DO_GRIPPER, Transport::MissionItem), nullptr);

	// the module that acknowledges it, which differs for a NAV_* item in a mission
	EXPECT_STREQ(findModule(modules, MAV_CMD_NAV_TAKEOFF, Transport::CommandLong), "a");
	EXPECT_STREQ(findModule(modules, MAV_CMD_NAV_TAKEOFF, Transport::MissionItem), "b");
	EXPECT_EQ(findModule(modules, MAV_CMD_DO_GRIPPER, Transport::CommandLong), nullptr);
}
