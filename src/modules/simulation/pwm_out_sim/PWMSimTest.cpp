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
 * @file PWMSimTest.cpp
 *
 * Flight termination turns off all controllers. The simulated outputs still have to change to
 * their failsafe values, otherwise the motors keep their last thrust.
 */

#include <gtest/gtest.h>

#include <drivers/drv_hrt.h>
#include <hrt_work.h>
#include <mixer_module/output_functions.hpp>
#include <parameters/param.h>
#include <px4_platform_common/px4_work_queue/WorkQueueManager.hpp>
#include <px4_platform_common/time.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/actuator_outputs.h>
#include <uORB/topics/actuator_servos.h>

using namespace time_literals;

extern "C" int pwm_out_sim_main(int argc, char *argv[]);

class PWMSimTest : public ::testing::Test
{
public:
	static constexpr float MOTOR_CONTROL = 0.6f;
	static constexpr float SERVO_CONTROL = 0.3f;
	static constexpr float TOLERANCE = 1e-3f;

	void SetUp() override
	{
		param_control_autosave(false);
		setFunction("PWM_MAIN_FUNC1", OutputFunction::Motor1);
		setFunction("PWM_MAIN_FUNC2", OutputFunction::Servo1);
		setFunction("PWM_MAIN_FUNC3", OutputFunction::Parachute);

		// The gtest harness starts no platform threads
		hrt_init();
		hrt_work_queue_init();
		ASSERT_EQ(px4::WorkQueueManagerStart(), 0);
		ASSERT_EQ(command("start"), 0);
	}

	void TearDown() override
	{
		EXPECT_EQ(command("stop"), 0);
		px4::WorkQueueManagerStop();
	}

	static void setFunction(const char *param, OutputFunction function)
	{
		const int32_t value = static_cast<int32_t>(function);
		ASSERT_EQ(param_set(param_find(param), &value), 0);
	}

	static int command(const char *name)
	{
		char *argv[] {const_cast<char *>("pwm_out_sim"), const_cast<char *>(name), nullptr};
		return pwm_out_sim_main(2, argv);
	}

	void publishArmed(bool armed, bool termination)
	{
		actuator_armed_s actuator_armed{};
		actuator_armed.armed = armed;
		actuator_armed.termination = termination;
		actuator_armed.timestamp = hrt_absolute_time();
		_actuator_armed_pub.publish(actuator_armed);
	}

	void publishControls()
	{
		actuator_servos_s actuator_servos{};
		actuator_servos.control[0] = SERVO_CONTROL;
		actuator_servos.timestamp = hrt_absolute_time();
		_actuator_servos_pub.publish(actuator_servos);

		actuator_motors_s actuator_motors{};
		actuator_motors.control[0] = MOTOR_CONTROL;
		actuator_motors.timestamp = hrt_absolute_time();
		_actuator_motors_pub.publish(actuator_motors);
	}

	bool waitForMotorOutput(float expected, bool controllers_running)
	{
		const hrt_abstime start = hrt_absolute_time();

		while (hrt_elapsed_time(&start) < 5_s) {
			if (controllers_running) {
				publishControls();
			}

			px4_usleep(10_ms);

			if (_actuator_outputs_sub.update(&_outputs) && fabsf(_outputs.output[0] - expected) < TOLERANCE) {
				return true;
			}
		}

		return false;
	}

	uORB::Publication<actuator_armed_s> _actuator_armed_pub{ORB_ID(actuator_armed)};
	uORB::Publication<actuator_motors_s> _actuator_motors_pub{ORB_ID(actuator_motors)};
	uORB::Publication<actuator_servos_s> _actuator_servos_pub{ORB_ID(actuator_servos)};
	uORB::Subscription _actuator_outputs_sub{ORB_ID(actuator_outputs_sim)};
	actuator_outputs_s _outputs{};
};

TEST_F(PWMSimTest, terminationSetsFailsafeValues)
{
	ASSERT_TRUE(waitForMotorOutput(0.f, true)) << "disarmed";

	publishArmed(true, false);
	ASSERT_TRUE(waitForMotorOutput(MOTOR_CONTROL, true)) << "flying";
	EXPECT_NEAR(_outputs.output[1], SERVO_CONTROL, TOLERANCE);

	publishArmed(true, true);
	EXPECT_TRUE(waitForMotorOutput(0.f, false)) << "the motor stops, last output " << _outputs.output[0];
	EXPECT_NEAR(_outputs.output[1], 0.f, TOLERANCE) << "the servo centers";
	EXPECT_NEAR(_outputs.output[2], 1.f, TOLERANCE) << "the parachute opens";
}
