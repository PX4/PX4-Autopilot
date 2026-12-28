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

#include "RotorWakeEffectivenessScale.hpp"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/param.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/esc_status.h>

// to run: make tests TESTFILTER=RotorWakeEffectivenessScale

class RotorWakeEffectivenessScaleTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		param_control_autosave(false);
		param_set_no_notification(param_find("MPC_THR_HOVER"), &kHoverThrust);
	}

	void TearDown() override
	{
		param_reset(param_find("MPC_THR_HOVER"));
		_esc_status_pub.publish(esc_status_s{}); // the topic outlives the test: leave no telemetry behind
	}

	struct Esc {
		uint8_t actuator_function;
		int32_t rpm;
	};

	template<size_t N>
	void publishEscs(const Esc(&escs)[N])
	{
		esc_status_s esc_status{};
		esc_status.timestamp = hrt_absolute_time();
		esc_status.esc_count = N;

		for (size_t i = 0; i < N; i++) {
			esc_status.esc_online_flags |= 1u << i;
			esc_status.esc[i].timestamp = esc_status.timestamp;
			esc_status.esc[i].actuator_function = escs[i].actuator_function;
			esc_status.esc[i].esc_rpm = escs[i].rpm;
		}

		_esc_status_pub.publish(esc_status);
	}

	static constexpr float kHoverThrust = 0.4f;
	static constexpr float kRotorSpeedTrim = 20000.f; // [rpm]
	static constexpr uint8_t kMotor1 = esc_report_s::ACTUATOR_FUNCTION_MOTOR1;

	uORB::Publication<esc_status_s> _esc_status_pub{ORB_ID(esc_status)};
};

TEST_F(RotorWakeEffectivenessScaleTest, FollowsThrustWithoutTelemetry)
{
	RotorWakeEffectivenessScale scale(nullptr, 0);

	EXPECT_FLOAT_EQ(scale.update(kRotorSpeedTrim, kHoverThrust), 1.f);
	EXPECT_FLOAT_EQ(scale.update(kRotorSpeedTrim, 1.5f * kHoverThrust), 1.5f);
}

TEST_F(RotorWakeEffectivenessScaleTest, FollowsSquaredRotorSpeed)
{
	RotorWakeEffectivenessScale scale(nullptr, 0);

	publishEscs({{kMotor1, 30000}});
	EXPECT_FLOAT_EQ(scale.update(kRotorSpeedTrim, kHoverThrust), 2.25f);

	// some ESCs report the speed signed by the spin direction
	publishEscs({{kMotor1, -30000}});
	EXPECT_FLOAT_EQ(scale.update(kRotorSpeedTrim, kHoverThrust), 2.25f);
}

TEST_F(RotorWakeEffectivenessScaleTest, FollowsThrustWithoutTrimRotorSpeed)
{
	RotorWakeEffectivenessScale scale(nullptr, 0);

	publishEscs({{kMotor1, 30000}});
	EXPECT_FLOAT_EQ(scale.update(0.f, 1.5f * kHoverThrust), 1.5f);
}

TEST_F(RotorWakeEffectivenessScaleTest, UsesTheEscOfItsRotor)
{
	RotorWakeEffectivenessScale scale_rotor_0(nullptr, 0);
	RotorWakeEffectivenessScale scale_rotor_2(nullptr, 2);

	publishEscs({{static_cast<uint8_t>(kMotor1 + 2), 10000}, {kMotor1, 40000}});
	EXPECT_FLOAT_EQ(scale_rotor_0.update(kRotorSpeedTrim, kHoverThrust), 4.f);
	EXPECT_FLOAT_EQ(scale_rotor_2.update(kRotorSpeedTrim, kHoverThrust), 0.25f);
}

TEST_F(RotorWakeEffectivenessScaleTest, EscsWithoutFunctionAreInRotorOrder)
{
	RotorWakeEffectivenessScale scale_rotor_1(nullptr, 1);

	publishEscs({{0, 10000}, {0, 40000}});
	EXPECT_FLOAT_EQ(scale_rotor_1.update(kRotorSpeedTrim, kHoverThrust), 4.f);
}

TEST_F(RotorWakeEffectivenessScaleTest, FollowsThrustWithoutTelemetryOfItsRotor)
{
	RotorWakeEffectivenessScale scale_rotor_1(nullptr, 1);

	publishEscs({{kMotor1, 40000}});
	EXPECT_FLOAT_EQ(scale_rotor_1.update(kRotorSpeedTrim, kHoverThrust), 1.f);
}

TEST_F(RotorWakeEffectivenessScaleTest, LimitsTheAmplificationAtLowAirflow)
{
	RotorWakeEffectivenessScale scale(nullptr, 0);

	EXPECT_FLOAT_EQ(scale.update(kRotorSpeedTrim, 0.f), 0.2f);

	publishEscs({{kMotor1, 1000}});
	EXPECT_FLOAT_EQ(scale.update(kRotorSpeedTrim, kHoverThrust), 0.2f);
}
