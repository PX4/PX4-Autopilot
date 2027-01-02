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

#include <vector>

#include <px4_platform_common/getopt.h>

class GetoptTest : public ::testing::Test
{
public:
	int next(const char *options)
	{
		return px4_getopt(_argv.size() - 1, const_cast<char **>(_argv.data()), options, &_index, &_argument);
	}

	void expectArguments(const std::vector<const char *> &expected)
	{
		ASSERT_EQ(_argv.size(), expected.size());

		for (size_t i = 0; i < expected.size(); i++) {
			EXPECT_STREQ(_argv[i], expected[i]) << "argv[" << i << "]";
		}
	}

	std::vector<const char *> _argv;
	int _index{1};
	const char *_argument{nullptr};
};

TEST_F(GetoptTest, OptionsBetweenArguments)
{
	// GIVEN: options after and between other arguments
	_argv = {"module", "start", "-d", "/dev/ttyS1", "now", "-f", "-t", "-5", "here", nullptr};

	// WHEN: they are parsed
	// THEN: all options are found
	EXPECT_EQ(next("d:ft:"), 'd');
	EXPECT_STREQ(_argument, "/dev/ttyS1");
	EXPECT_EQ(next("d:ft:"), 'f');
	EXPECT_EQ(next("d:ft:"), 't');
	EXPECT_STREQ(_argument, "-5");
	EXPECT_EQ(next("d:ft:"), -1);

	// THEN: the other arguments follow in their order
	EXPECT_EQ(_index, 6);
	expectArguments({"module", "-d", "/dev/ttyS1", "-f", "-t", "-5", "start", "now", "here", nullptr});
}

TEST_F(GetoptTest, UnknownOption)
{
	// GIVEN: an option that the module does not have
	_argv = {"module", "start", "-f", "-x", nullptr};

	// WHEN: the options are parsed
	// THEN: it is reported and argv does not change
	EXPECT_EQ(next("d:f"), '?');
	expectArguments({"module", "start", "-f", "-x", nullptr});
}

TEST_F(GetoptTest, MissingOptionArgument)
{
	// GIVEN: an option without its argument
	_argv = {"module", "start", "-f", "-d", nullptr};

	// WHEN: the options are parsed
	// THEN: it is reported and argv does not change
	EXPECT_EQ(next("d:f"), '?');
	expectArguments({"module", "start", "-f", "-d", nullptr});
}
