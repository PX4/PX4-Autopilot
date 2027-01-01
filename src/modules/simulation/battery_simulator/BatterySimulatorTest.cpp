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
#include <uORB/Publication.hpp>
#include <uORB/topics/actuator_test.h>
#include "BatterySimulator.hpp"

// to run: make tests TESTFILTER=BatterySimulator

class TestBatterySimulator : public BatterySimulator
{
public:
	using BatterySimulator::current;
	using BatterySimulator::updateParams;
};

class BatterySimulatorTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		param_control_autosave(false);
		param_reset_all();
		setParam("SIM_BAT_I_IDLE", 1.f);
		setParam("SIM_BAT_I_MOT", 4.f);
		setParam("BAT1_CAPACITY", 1000.f);
	}

	void setParam(const char *name, float value) { param_set(param_find(name), &value); }
	void setParam(const char *name, int32_t value) { param_set(param_find(name), &value); }

	void publishEscCurrents(std::initializer_list<float> currents, hrt_abstime timestamp)
	{
		esc_status_s esc_status{};

		for (float current : currents) {
			esc_status.esc[esc_status.esc_count].actuator_function = esc_report_s::ACTUATOR_FUNCTION_MOTOR1 + esc_status.esc_count;
			esc_status.esc[esc_status.esc_count++].esc_current = current;
		}

		esc_status.timestamp = timestamp;
		_esc_status_pub.publish(esc_status);
	}

	uORB::Publication<esc_status_s> _esc_status_pub{ORB_ID(esc_status)};
	TestBatterySimulator _simulator;
};

TEST_F(BatterySimulatorTest, CurrentIsIdlePlusEscCurrents)
{
	_simulator.updateParams();
	const hrt_abstime now = hrt_absolute_time();
	publishEscCurrents({2.f, 3.f, 0.5f, 0.5f}, now);

	EXPECT_FLOAT_EQ(_simulator.current(now), 7.f);

	// stale ESC status: idle current only
	EXPECT_FLOAT_EQ(_simulator.current(now + 1_s), 1.f);
}

TEST_F(BatterySimulatorTest, NonMotorOutputsAreInIdleCurrent)
{
	_simulator.updateParams();
	const hrt_abstime now = hrt_absolute_time();

	// a motor and a servo, as Gazebo Classic reports a current for every output
	esc_status_s esc_status{};
	esc_status.esc_count = 2;
	esc_status.esc[0].actuator_function = esc_report_s::ACTUATOR_FUNCTION_MOTOR1;
	esc_status.esc[0].esc_current = 2.f;
	esc_status.esc[1].actuator_function = actuator_test_s::FUNCTION_SERVO1;
	esc_status.esc[1].esc_current = 3.f;
	esc_status.timestamp = now;
	_esc_status_pub.publish(esc_status);

	// idle plus the motor current only
	EXPECT_FLOAT_EQ(_simulator.current(now), 3.f);
}

TEST_F(BatterySimulatorTest, EnabledBatteriesShareTheCurrent)
{
	setParam("BAT2_SOURCE", static_cast<int32_t>(battery_status_s::SOURCE_POWER_MODULE));
	setParam("BAT2_CAPACITY", 1000.f);
	_simulator.updateParams();
	const hrt_abstime now = hrt_absolute_time();
	publishEscCurrents({5.f, 5.f, 5.f, 5.f}, now);

	EXPECT_FLOAT_EQ(_simulator.current(now), 10.5f);
}

TEST_F(BatterySimulatorTest, NoCurrentMeasurement)
{
	// without motor current
	setParam("SIM_BAT_I_MOT", 0.f);
	_simulator.updateParams();
	EXPECT_FLOAT_EQ(_simulator.current(hrt_absolute_time()), -1.f);

	// without a battery capacity
	setParam("SIM_BAT_I_MOT", 4.f);
	setParam("BAT1_CAPACITY", -1.f);
	_simulator.updateParams();
	EXPECT_FLOAT_EQ(_simulator.current(hrt_absolute_time()), -1.f);
}
