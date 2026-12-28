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

#include "RotorAngularMomentum.hpp"

#include <px4_platform_common/param.h>
#include <uORB/Publication.hpp>

// to run: make tests TESTFILTER=RotorAngularMomentum

class RotorAngularMomentumTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		param_control_autosave(false);
		param_set_no_notification(param_find("MC_PRECESS_GAIN"), &kGain);
		param_set_no_notification(param_find("CA_ROTOR0_KM"), &kCounterClockwise);
		param_set_no_notification(param_find("CA_ROTOR1_KM"), &kClockwise);
	}

	void TearDown() override
	{
		param_reset(param_find("MC_PRECESS_GAIN"));
		param_reset(param_find("CA_ROTOR0_KM"));
		param_reset(param_find("CA_ROTOR1_KM"));
		_esc_status_pub.publish(esc_status_s{}); // the topic outlives the test: leave no telemetry behind
	}

	struct Esc {
		uint8_t actuator_function;
		int32_t rpm;
	};

	template<size_t N>
	hrt_abstime publishEscs(const Esc(&escs)[N])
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
		return esc_status.timestamp;
	}

	static constexpr float kGain = 1e-5f;
	static constexpr float kCounterClockwise = 0.05f;
	static constexpr float kClockwise = -0.05f;
	static constexpr uint8_t kMotor1 = esc_report_s::ACTUATOR_FUNCTION_MOTOR1;
	static constexpr uint8_t kMotor2 = esc_report_s::ACTUATOR_FUNCTION_MOTOR1 + 1;

	uORB::Publication<esc_status_s> _esc_status_pub{ORB_ID(esc_status)};
};

TEST_F(RotorAngularMomentumTest, ZeroWithoutTelemetry)
{
	RotorAngularMomentum rotor_angular_momentum(nullptr);

	EXPECT_FLOAT_EQ(rotor_angular_momentum.update(hrt_absolute_time()), 0.f);
}

TEST_F(RotorAngularMomentumTest, PointsUpForACounterClockwiseRotor)
{
	RotorAngularMomentum rotor_angular_momentum(nullptr);

	const hrt_abstime now = publishEscs({{kMotor1, 20000}});
	EXPECT_FLOAT_EQ(rotor_angular_momentum.update(now), -0.2f);
}

TEST_F(RotorAngularMomentumTest, PointsDownForAClockwiseRotor)
{
	RotorAngularMomentum rotor_angular_momentum(nullptr);

	const hrt_abstime now = publishEscs({{kMotor2, 20000}});
	EXPECT_FLOAT_EQ(rotor_angular_momentum.update(now), 0.2f);
}

TEST_F(RotorAngularMomentumTest, SpinDirectionComesFromTheGeometry)
{
	RotorAngularMomentum rotor_angular_momentum(nullptr);

	// some ESCs report the speed signed by the spin direction
	const hrt_abstime now = publishEscs({{kMotor1, -20000}});
	EXPECT_FLOAT_EQ(rotor_angular_momentum.update(now), -0.2f);
}

TEST_F(RotorAngularMomentumTest, CounterRotatingRotorsCancel)
{
	RotorAngularMomentum rotor_angular_momentum(nullptr);

	hrt_abstime now = publishEscs({{kMotor1, 20000}, {kMotor2, 20000}});
	EXPECT_FLOAT_EQ(rotor_angular_momentum.update(now), 0.f);

	now = publishEscs({{kMotor1, 20000}, {kMotor2, 15000}});
	EXPECT_FLOAT_EQ(rotor_angular_momentum.update(now), -0.05f);
}

TEST_F(RotorAngularMomentumTest, UsesTheRotorOfTheEscFunction)
{
	RotorAngularMomentum rotor_angular_momentum(nullptr);

	const hrt_abstime now = publishEscs({{kMotor2, 20000}, {kMotor1, 15000}});
	EXPECT_FLOAT_EQ(rotor_angular_momentum.update(now), 0.05f);
}

TEST_F(RotorAngularMomentumTest, EscsWithoutFunctionAreInRotorOrder)
{
	RotorAngularMomentum rotor_angular_momentum(nullptr);

	const hrt_abstime now = publishEscs({{0, 20000}, {0, 15000}});
	EXPECT_FLOAT_EQ(rotor_angular_momentum.update(now), -0.05f);
}

TEST_F(RotorAngularMomentumTest, ZeroOnceTheTelemetryTimesOut)
{
	RotorAngularMomentum rotor_angular_momentum(nullptr);

	const hrt_abstime now = publishEscs({{kMotor1, 20000}});
	EXPECT_FLOAT_EQ(rotor_angular_momentum.update(now), -0.2f);
	EXPECT_FLOAT_EQ(rotor_angular_momentum.update(now + 2_s), 0.f);
}
