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
#include "BatterySimulator.hpp"

// to run: make tests TESTFILTER=BatterySimulator

using namespace time_literals;

class TestBatterySimulator : public BatterySimulator
{
public:
	using BatterySimulator::current;
	using BatterySimulator::updateEscCurrent;
	using BatterySimulator::updateParams;
};

class BatterySimulatorTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		// Disable autosaving parameters to avoid busy loop in param_set()
		param_control_autosave(false);
		param_reset_all();
	}

	void setParam(const char *name, const float value) { param_set(param_find(name), &value); }
	void setParam(const char *name, const int32_t value) { param_set(param_find(name), &value); }

	// Publish the ESC currents the simulator reports
	void publishEscCurrents(std::initializer_list<float> currents, const hrt_abstime timestamp)
	{
		esc_status_s esc_status{};

		for (const float current : currents) {
			esc_status.esc[esc_status.esc_count++].esc_current = current;
		}

		esc_status.timestamp = timestamp;
		_esc_status_pub.publish(esc_status);
		_simulator.updateEscCurrent();
	}

	uORB::Publication<esc_status_s> _esc_status_pub{ORB_ID(esc_status)};
	TestBatterySimulator _simulator;
};

TEST_F(BatterySimulatorTest, CurrentIsIdlePlusEscCurrents)
{
	// GIVEN: 1 A idle current, a motor current model and a single battery
	setParam("SIM_BAT_I_IDLE", 1.f);
	setParam("SIM_BAT_I_MOT", 4.f);
	_simulator.updateParams();

	// WHEN: the simulator reports the current of 4 ESCs
	const hrt_abstime now = hrt_absolute_time();
	publishEscCurrents({2.f, 3.f, 0.5f, 0.5f}, now);

	// THEN: the battery draws their sum plus the idle current
	EXPECT_FLOAT_EQ(_simulator.current(now), 7.f);

	// WHEN: one ESC reports no current, e.g. a failed motor
	publishEscCurrents({2.f, 0.f, 0.5f, 0.5f}, now);

	// THEN: the battery current drops accordingly
	EXPECT_FLOAT_EQ(_simulator.current(now), 4.f);

	// WHEN: the motors are stopped
	publishEscCurrents({0.f, 0.f, 0.f, 0.f}, now);

	// THEN: only the idle current is drawn
	EXPECT_FLOAT_EQ(_simulator.current(now), 1.f);
}

TEST_F(BatterySimulatorTest, IdleCurrentWithoutEscStatus)
{
	// GIVEN: 1 A idle current
	setParam("SIM_BAT_I_IDLE", 1.f);
	setParam("SIM_BAT_I_MOT", 4.f);
	_simulator.updateParams();

	// WHEN: the simulator did not report any ESC status yet
	// THEN: only the idle current is drawn
	EXPECT_FLOAT_EQ(_simulator.current(hrt_absolute_time()), 1.f);

	// WHEN: the simulator reports 4 ESCs drawing 5 A each at a given time
	const hrt_abstime esc_time = hrt_absolute_time();
	publishEscCurrents({5.f, 5.f, 5.f, 5.f}, esc_time);

	// THEN: the ESC current is drawn while the status is recent
	EXPECT_FLOAT_EQ(_simulator.current(esc_time + 100_ms), 21.f);

	// AND: only the idle current once it is stale
	EXPECT_FLOAT_EQ(_simulator.current(esc_time + 1_s), 1.f);
}

TEST_F(BatterySimulatorTest, EnabledBatteriesShareTheCurrent)
{
	// GIVEN: 1 A idle current and two batteries enabled
	setParam("SIM_BAT_I_IDLE", 1.f);
	setParam("SIM_BAT_I_MOT", 4.f);
	setParam("BAT1_SOURCE", static_cast<int32_t>(battery_status_s::SOURCE_POWER_MODULE));
	setParam("BAT2_SOURCE", static_cast<int32_t>(battery_status_s::SOURCE_POWER_MODULE));
	_simulator.updateParams();

	// WHEN: the simulator reports 4 ESCs drawing 5 A each
	const hrt_abstime now = hrt_absolute_time();
	publishEscCurrents({5.f, 5.f, 5.f, 5.f}, now);

	// THEN: each battery draws half of the total current
	EXPECT_FLOAT_EQ(_simulator.current(now), 10.5f);

	// WHEN: the second battery is disabled
	setParam("BAT2_SOURCE", static_cast<int32_t>(-1));
	_simulator.updateParams();

	// THEN: the remaining battery draws all of it
	EXPECT_FLOAT_EQ(_simulator.current(now), 21.f);
}

TEST_F(BatterySimulatorTest, NoCurrentWithoutMotorCurrent)
{
	// GIVEN: 1 A idle current but no motor current (the default)
	setParam("SIM_BAT_I_IDLE", 1.f);
	_simulator.updateParams();

	// WHEN: the simulator reports ESC currents anyway
	const hrt_abstime now = hrt_absolute_time();
	publishEscCurrents({5.f, 5.f, 5.f, 5.f}, now);

	// THEN: the batteries report no current measurement, not even the idle current
	EXPECT_FLOAT_EQ(_simulator.current(now), -1.f);
}
