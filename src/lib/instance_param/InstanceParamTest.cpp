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

#include <cstdio>

#include <lib/instance_param/InstanceParam.hpp>

// The families below are real module.yaml parameters (sensors module, 4 instances from 0; battery
// library, 3 instances from 1), because a Family only compiles against parameters that exist in the build. The failure cases (missing
// "${i}", undeclared instance, wrong type, instance count disagreeing with module.yaml) are compile
// errors by design and so cannot be expressed as tests here.

using instance_param::Family;
using instance_param::detail::findInstance;

static constexpr Family<int32_t, 4> CAL_ACC_PRIO{"CAL_ACC${i}_PRIO"};
static constexpr Family<float, 4> CAL_ACC_XOFF{"CAL_ACC${i}_XOFF"};
static constexpr Family<float, 3, 1> BAT_V_EMPTY{"BAT${i}_V_EMPTY"};

static constexpr bool nameIs(const char *name_template, int instance, const char *expected)
{
	char name[instance_param::NAME_MAX_LEN + 1] {};
	return instance_param::instanceName(name_template, instance, name)
	       && instance_param::compareNames(name, expected) == 0;
}

TEST(InstanceParamNameTest, substitutesEveryPlaceholder)
{
	static_assert(nameIs("VC20_THR_CH${i}", 1, "VC20_THR_CH1"));
	static_assert(nameIs("SENS_GPS${i}_OFFX", 1, "SENS_GPS1_OFFX"));
	static_assert(nameIs("${i}_LEADING", 2, "2_LEADING"));
	static_assert(nameIs("A${i}_B${i}", 12, "A12_B12"));
	static_assert(!nameIs("VC20_THR_CH${i}", 12, "VC20_THR_CH1"));
}

TEST(InstanceParamNameTest, rejectsNegativeInstanceAndNamesTooLong)
{
	char name[instance_param::NAME_MAX_LEN + 1] {};
	EXPECT_FALSE(instance_param::instanceName("VC20_THR_CH${i}", -1, name));
	EXPECT_TRUE(instance_param::instanceName("ABCDEFGHIJKLMN${i}", 99, name));   // 16 characters
	EXPECT_FALSE(instance_param::instanceName("ABCDEFGHIJKLMN${i}", 100, name)); // 17 characters
	EXPECT_FALSE(instance_param::instanceName("ABCDEFGHIJKLMNOPQ", 0, name));
}

TEST(InstanceParamNameTest, detectsPlaceholder)
{
	static_assert(!instance_param::hasPlaceholder("VC20_THR_CH"));
	static_assert(!instance_param::hasPlaceholder("VC20_THR_CH{i}"));
	static_assert(instance_param::hasPlaceholder("VC20_THR_CH${i}"));
}

TEST(InstanceParamFindTest, binarySearchFindsEveryParameter)
{
	// A name without placeholder is its own instance, so this searches for every table entry.
	const param_t count = sizeof(px4::parameters) / sizeof(px4::parameters[0]);

	for (param_t handle = 0; handle < count; handle++) {
		EXPECT_EQ(handle, findInstance(px4::parameters[handle].name, 0)) << px4::parameters[handle].name;
	}

	EXPECT_EQ(PARAM_INVALID, findInstance("NOT_A_PARAM", 0));
	EXPECT_EQ(PARAM_INVALID, findInstance("", 0));
}

TEST(InstanceParamFamilyTest, resolvesEveryInstanceAtCompileTime)
{
	static_assert(CAL_ACC_PRIO.count == 4 && CAL_ACC_PRIO.first == 0);

	for (int i = 0; i < 4; i++) {
		char name[17];
		snprintf(name, sizeof(name), "CAL_ACC%d_PRIO", i);
		EXPECT_EQ(param_find_no_notification(name), CAL_ACC_PRIO.handles[i]) << name;
	}
}

TEST(InstanceParamFamilyTest, resolvesFamilyStartingAtOne)
{
	static_assert(BAT_V_EMPTY.count == 3 && BAT_V_EMPTY.first == 1);
	static_assert(sizeof(BAT_V_EMPTY) == 3 * sizeof(param_t)); // only the handles take flash

	for (int i = 1; i <= 3; i++) {
		char name[17];
		snprintf(name, sizeof(name), "BAT%d_V_EMPTY", i);
		EXPECT_EQ(param_find_no_notification(name), BAT_V_EMPTY.handles[i - 1]) << name;
		EXPECT_EQ(BAT_V_EMPTY.handles[i - 1], BAT_V_EMPTY.find(i)) << name;
	}

	EXPECT_EQ(PARAM_INVALID, BAT_V_EMPTY.find(0));
	EXPECT_EQ(PARAM_INVALID, BAT_V_EMPTY.find(4));
}

TEST(InstanceParamFamilyTest, findMarksParameterUsed)
{
	// GIVEN: an instance never looked up by name, so nothing has marked it used yet. Nothing can
	// unmark it either, so this is checked on the first pass only (--gtest_repeat).
	const param_t handle = CAL_ACC_XOFF.handles[3];
	static const bool used_before_first_pass = param_used(handle);
	ASSERT_FALSE(used_before_first_pass);

	// WHEN: it is found through the family
	EXPECT_EQ(handle, CAL_ACC_XOFF.find(3));

	// THEN: it is marked used, so the GCS lists it and param_set() publishes parameter_update
	EXPECT_TRUE(param_used(handle));
}

TEST(InstanceParamFamilyTest, findOutsideFamilyIsInvalid)
{
	// A caller bug (instance range larger than the Family); logs a PX4_ERR by design.
	EXPECT_EQ(PARAM_INVALID, CAL_ACC_PRIO.find(4));
	EXPECT_EQ(PARAM_INVALID, CAL_ACC_PRIO.find(-1));
}
