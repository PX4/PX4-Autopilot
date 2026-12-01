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

#include <cmath>

#include <lib/instance_param/InstanceParam.hpp>

// The families below are real module.yaml parameters (sensors module, 4 instances each), because a
// Family only compiles against parameters that exist in the build. The failure cases (missing
// "${i}", undeclared instance, wrong type, instance count disagreeing with module.yaml) are compile
// errors by design and so cannot be expressed as tests here.

using instance_param::Family;
using instance_param::matchesInstance;

static constexpr Family<int32_t, 4> CAL_ACC_PRIO{"CAL_ACC${i}_PRIO"};
static constexpr Family<float, 4> CAL_ACC_XOFF{"CAL_ACC${i}_XOFF"};

class InstanceParamTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		// param_set() would otherwise schedule an autosave on a work queue this test does not run
		param_control_autosave(false);
	}

	void TearDown() override
	{
		for (int i = 0; i < 4; i++) {
			param_reset(CAL_ACC_PRIO.handles[i]);
			param_reset(CAL_ACC_XOFF.handles[i]);
		}
	}

	template <typename T>
	static void set(const char *name, T value)
	{
		ASSERT_EQ(PX4_OK, param_set(param_find(name), &value));
	}
};

TEST(InstanceParamMatchTest, substitutesTrailingPlaceholder)
{
	static_assert(matchesInstance("VC20_THR_CH1", "VC20_THR_CH${i}", 1), "");
	static_assert(!matchesInstance("VC20_THR_CH1", "VC20_THR_CH${i}", 0), "");
	static_assert(!matchesInstance("VC20_THR_CH12", "VC20_THR_CH${i}", 1), "");
	static_assert(!matchesInstance("VC20_THR_CH", "VC20_THR_CH${i}", 1), "");
}

TEST(InstanceParamMatchTest, substitutesPlaceholderInsideName)
{
	static_assert(matchesInstance("SENS_GPS1_OFFX", "SENS_GPS${i}_OFFX", 1), "");
	static_assert(!matchesInstance("SENS_GPS1_OFFY", "SENS_GPS${i}_OFFX", 1), "");
	static_assert(matchesInstance("2_LEADING", "${i}_LEADING", 2), "");
}

TEST(InstanceParamMatchTest, substitutesEveryOccurrenceAndMultiDigitIndex)
{
	static_assert(matchesInstance("A12_B12", "A${i}_B${i}", 12), "");
	static_assert(!matchesInstance("A12_B1", "A${i}_B${i}", 12), "");
}

TEST(InstanceParamMatchTest, rejectsNegativeInstanceAndMissingPlaceholder)
{
	static_assert(!matchesInstance("VC20_THR_CH-1", "VC20_THR_CH${i}", -1), "");
	static_assert(!instance_param::hasPlaceholder("VC20_THR_CH"), "");
	static_assert(!instance_param::hasPlaceholder("VC20_THR_CH{i}"), "");
	static_assert(instance_param::hasPlaceholder("VC20_THR_CH${i}"), "");
}

TEST(InstanceParamFamilyTest, resolvesEveryInstanceAtCompileTime)
{
	static_assert(CAL_ACC_PRIO.count == 4 && CAL_ACC_PRIO.first == 0, "");

	for (int i = 0; i < 4; i++) {
		char name[17];
		snprintf(name, sizeof(name), "CAL_ACC%d_PRIO", i);
		EXPECT_EQ(param_find(name), CAL_ACC_PRIO.handles[i]) << name;
	}
}

TEST_F(InstanceParamTest, eachInstanceReadsItsOwnParameter)
{
	set<int32_t>("CAL_ACC1_PRIO", 25);
	set<int32_t>("CAL_ACC2_PRIO", 75);

	InstanceParam<CAL_ACC_PRIO> one{1};
	InstanceParam<CAL_ACC_PRIO> two{2};

	EXPECT_EQ(25, one.get());
	EXPECT_EQ(75, static_cast<int32_t>(two));
}

TEST_F(InstanceParamTest, bindSwitchesInstance)
{
	set<int32_t>("CAL_ACC1_PRIO", 25);
	set<int32_t>("CAL_ACC2_PRIO", 75);

	InstanceParam<CAL_ACC_PRIO> p;  // unbound until bind()
	EXPECT_EQ(0, p.get());

	p.bind(1);
	EXPECT_EQ(25, p.get());
	p.bind(2);
	EXPECT_EQ(75, p.get());
}

TEST_F(InstanceParamTest, updateRereadsTheStore)
{
	set<int32_t>("CAL_ACC3_PRIO", 25);
	InstanceParam<CAL_ACC_PRIO> p{3};
	ASSERT_EQ(25, p.get());

	set<int32_t>("CAL_ACC3_PRIO", 50);
	EXPECT_EQ(25, p.get());  // cached until update()
	p.update();
	EXPECT_EQ(50, p.get());
}

TEST_F(InstanceParamTest, clampsToBoundsOnConstructionAndUpdate)
{
	set<int32_t>("CAL_ACC0_PRIO", 100);
	InstanceParam<CAL_ACC_PRIO> p{0, 0, 75};
	EXPECT_EQ(75, p.get());

	set<int32_t>("CAL_ACC0_PRIO", -1);
	p.update();
	EXPECT_EQ(0, p.get());
}

TEST_F(InstanceParamTest, floatFamilyReadsAndClamps)
{
	set<float>("CAL_ACC1_XOFF", 2.5f);
	InstanceParam<CAL_ACC_XOFF> p{1, -1.f, 1.f};
	EXPECT_FLOAT_EQ(1.f, p.get());

	set<float>("CAL_ACC1_XOFF", -0.5f);
	p.update();
	EXPECT_FLOAT_EQ(-0.5f, p.get());
}

TEST_F(InstanceParamTest, constructionMarksParameterUsed)
{
	// GIVEN: an instance never looked up by name, so nothing has marked it used yet
	const param_t handle = CAL_ACC_XOFF.handles[3];
	ASSERT_FALSE(param_used(handle));

	// WHEN: an InstanceParam binds to it
	InstanceParam<CAL_ACC_XOFF> p{3};

	// THEN: it is marked used, so the GCS lists it and param_set() publishes parameter_update
	EXPECT_TRUE(param_used(handle));
}

TEST_F(InstanceParamTest, nonFiniteFloatIsReplacedByMin)
{
	set<float>("CAL_ACC2_XOFF", NAN);
	InstanceParam<CAL_ACC_XOFF> p{2, -1.f, 1.f};
	EXPECT_FLOAT_EQ(-1.f, p.get());
}

TEST_F(InstanceParamTest, instanceOutsideFamilyFallsBackToClampedDefault)
{
	// A driver bug (instance range larger than the Family); logs a PX4_ERR by design.
	set<int32_t>("CAL_ACC0_PRIO", 50);
	InstanceParam<CAL_ACC_PRIO> p{4, 5, 10};
	EXPECT_EQ(5, p.get());
	p.update();
	EXPECT_EQ(5, p.get());
}

TEST(InstanceParamHelpersTest, nonFiniteFloatsAreDetected)
{
	EXPECT_TRUE(instance_param::isFinite(1.f));
	EXPECT_FALSE(instance_param::isFinite(NAN));
	EXPECT_FALSE(instance_param::isFinite(INFINITY));
	EXPECT_TRUE(instance_param::isFinite(static_cast<int32_t>(INT32_MAX)));
}
