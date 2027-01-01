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

#include <initializer_list>
#include <vector>

#include "Commander.hpp"

// Exit code of 'commander <arguments>'
static int command(std::initializer_list<const char *> arguments)
{
	std::vector<char *> argv;

	for (const char *argument : arguments) {
		argv.push_back(const_cast<char *>(argument));
	}

	argv.push_back(nullptr);
	return Commander::custom_command(arguments.size(), argv.data());
}

TEST(CommanderCommandTest, InvalidArguments)
{
	// GIVEN: a running commander
	Commander::desc.task_id = 1;

	// WHEN: a command has wrong or missing arguments
	// THEN: it fails
	EXPECT_NE(command({"mode", "bogus"}), 0);
	EXPECT_NE(command({"mode"}), 0);
	EXPECT_NE(command({"set_ekf_origin"}), 0);
	EXPECT_NE(command({"set_heading"}), 0);

	// WHEN: the arguments are valid
	// THEN: it succeeds
	EXPECT_EQ(command({"mode", "posctl"}), 0);
	EXPECT_EQ(command({"set_ekf_origin", "47.4", "8.5", "488"}), 0);
	EXPECT_EQ(command({"set_heading", "90"}), 0);

	Commander::desc.task_id = -1;
}
