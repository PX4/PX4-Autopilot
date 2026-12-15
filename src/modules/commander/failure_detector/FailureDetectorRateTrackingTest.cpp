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

#include "FailureDetector.hpp"

#include <memory>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vtol_vehicle_status.h>

// to run: make tests TESTFILTER=FailureDetectorRateTrackingTest

using namespace time_literals;
using matrix::Vector3f;

static const float E = math::radians(100.f); // above the threshold
static const float e = math::radians(30.f); // below the threshold
static constexpr hrt_abstime kSustained = 300_ms; // longer than the trigger time

class FailureDetectorRateTrackingTest : public ::testing::Test
{
public:
	void SetUp() override
	{
		param_control_autosave(false);
		configure(60.f, 0.1f);
	}

	// Set FD_RATE_ERR [deg/s] and FD_RATE_ERR_T [s], and create a detector that uses them
	void configure(float threshold, float ttri)
	{
		param_set(param_handle(px4::params::FD_RATE_ERR), &threshold);
		param_set(param_handle(px4::params::FD_RATE_ERR_T), &ttri);
		_fd = std::make_unique<FailureDetector>(nullptr);
	}

	// Advance the time by 10 ms, publish setpoint and measured rates [rad/s], run the detector, return the rate flag.
	bool update(const Vector3f &rates_sp, const Vector3f &rates,
		    uint8_t vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING,
		    bool publish_rates = true, bool publish_setpoint = true)
	{
		_timestamp += 10_ms;

		if (publish_setpoint) {
			vehicle_rates_setpoint_s sp{};
			sp.timestamp = _timestamp;
			sp.roll = rates_sp(0);
			sp.pitch = rates_sp(1);
			sp.yaw = rates_sp(2);
			_rates_sp_pub.publish(sp);
		}

		if (publish_rates) {
			vehicle_angular_velocity_s angular_velocity{};
			angular_velocity.timestamp = _timestamp;
			rates.copyTo(angular_velocity.xyz);
			_angular_velocity_pub.publish(angular_velocity);
		}

		vehicle_land_detected_s land_detected{};
		land_detected.landed = _landed;

		vehicle_status_s status{};
		status.vehicle_type = vehicle_type;
		status.in_transition_mode = _in_transition;
		status.is_vtol_tailsitter = _tailsitter;

		vehicle_control_mode_s control_mode{};
		control_mode.flag_control_attitude_enabled = _attitude_enabled;
		control_mode.flag_control_rates_enabled = _rates_enabled;

		_fd->update(status, control_mode, land_detected, _timestamp);

		_ever_triggered |= _fd->getStatus().flags.rate;

		return _fd->getStatus().flags.rate;
	}

	// Run update() for the given duration, return the last flag state.
	bool updateFor(hrt_abstime duration, const Vector3f &rates_sp, const Vector3f &rates,
		       uint8_t vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING,
		       bool publish_rates = true, bool publish_setpoint = true)
	{
		const hrt_abstime start = _timestamp;
		bool flag = false;

		do {
			flag = update(rates_sp, rates, vehicle_type, publish_rates, publish_setpoint);
		} while (_timestamp < start + duration);

		return flag;
	}

	// Publish the VTOL state and run the detector to see it
	void setVtolState(uint8_t vtol_state)
	{
		vtol_vehicle_status_s vtol_vehicle_status{};
		vtol_vehicle_status.timestamp = _timestamp + 10_ms; // the time of the following update
		vtol_vehicle_status.vehicle_vtol_state = vtol_state;
		_vtol_vehicle_status_pub.publish(vtol_vehicle_status);
		update({}, {});
	}

	// Publish the detector status and return the reported rate tracking error [rad/s]
	float publishedError()
	{
		_fd->publishStatus(false, 0);
		failure_detector_status_s status{};
		_status_sub.copy(&status);
		return status.rate_tracking_error;
	}

	bool _attitude_enabled{true};
	bool _rates_enabled{true};
	bool _landed{false};
	bool _in_transition{false};
	bool _tailsitter{false};
	bool _ever_triggered{false}; // the flag was set after any update

private:
	// Simulated time, kept increasing across tests so messages published by an earlier test are never newer
	static hrt_abstime _timestamp;

	std::unique_ptr<FailureDetector> _fd;

	uORB::Publication<vehicle_rates_setpoint_s> _rates_sp_pub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Publication<vehicle_angular_velocity_s> _angular_velocity_pub{ORB_ID(vehicle_angular_velocity)};
	uORB::Publication<vtol_vehicle_status_s> _vtol_vehicle_status_pub{ORB_ID(vtol_vehicle_status)};
	uORB::Subscription _status_sub{ORB_ID(failure_detector_status)};
};

hrt_abstime FailureDetectorRateTrackingTest::_timestamp{10_s};

TEST_F(FailureDetectorRateTrackingTest, NoTriggerWhenDisabled)
{
	configure(0.f, 0.1f);
	EXPECT_FALSE(updateFor(kSustained, {E, 0.f, 0.f}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, NoTriggerBelowThreshold)
{
	EXPECT_FALSE(updateFor(kSustained, {e, e, 0.f}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, NoTriggerOnShortSpike)
{
	EXPECT_FALSE(update({E, 0.f, 0.f}, {}));
	EXPECT_FALSE(updateFor(kSustained, {}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, TriggerOnSustainedRollError)
{
	EXPECT_TRUE(updateFor(kSustained, {E, 0.f, 0.f}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, TriggerOnSustainedPitchError)
{
	EXPECT_TRUE(updateFor(kSustained, {0.f, E, 0.f}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, TriggerOnMeasuredRateWithoutSetpointChange)
{
	// e.g. tumbling on the ground while the setpoint asks for no rotation
	EXPECT_TRUE(updateFor(kSustained, {}, {0.f, -E, 0.f}));
}

TEST_F(FailureDetectorRateTrackingTest, TriggerOnCombinedError)
{
	// 45 deg/s on each axis is below the threshold per axis, but 63.6 deg/s combined
	const float combined = math::radians(45.f);
	EXPECT_TRUE(updateFor(kSustained, {combined, combined, 0.f}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, YawErrorIgnored)
{
	EXPECT_FALSE(updateFor(kSustained, {0.f, 0.f, E}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, TriggerInFixedWing)
{
	EXPECT_TRUE(updateFor(kSustained, {E, 0.f, 0.f}, {}, vehicle_status_s::VEHICLE_TYPE_FIXED_WING));
}

TEST_F(FailureDetectorRateTrackingTest, ClearsWhenErrorGone)
{
	EXPECT_TRUE(updateFor(kSustained, {E, 0.f, 0.f}, {}));
	EXPECT_FALSE(updateFor(kSustained, {}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, ClearsWhenRateControlDisabled)
{
	EXPECT_TRUE(updateFor(kSustained, {E, 0.f, 0.f}, {}));
	_attitude_enabled = false;
	_rates_enabled = false;
	EXPECT_FALSE(update({E, 0.f, 0.f}, {}));
	// the trigger time starts over when rate control is enabled again
	_attitude_enabled = true;
	_rates_enabled = true;
	EXPECT_FALSE(update({E, 0.f, 0.f}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, TriggerInAcro)
{
	// Acro controls rates but not attitude
	_attitude_enabled = false;
	EXPECT_TRUE(updateFor(kSustained, {E, 0.f, 0.f}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, KeepsRunningOnSwitchToFixedWing)
{
	EXPECT_TRUE(updateFor(kSustained, {E, 0.f, 0.f}, {}));
	EXPECT_TRUE(update({E, 0.f, 0.f}, {}, vehicle_status_s::VEHICLE_TYPE_FIXED_WING));
}

TEST_F(FailureDetectorRateTrackingTest, SpikesDoNotAccumulate)
{
	for (int i = 0; i < 5; i++) {
		EXPECT_FALSE(updateFor(30_ms, {E, 0.f, 0.f}, {}));
		EXPECT_FALSE(updateFor(30_ms, {}, {}));
	}
}

TEST_F(FailureDetectorRateTrackingTest, NoTriggerWithNanSetpoint)
{
	EXPECT_FALSE(updateFor(kSustained, {NAN, NAN, NAN}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, NoTriggerWithoutAngularVelocity)
{
	EXPECT_FALSE(updateFor(kSustained, {E, 0.f, 0.f}, {}, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, false));
}

TEST_F(FailureDetectorRateTrackingTest, NoTriggerWithStaleSetpoint)
{
	// the setpoint is published once and then goes stale while the rates keep coming
	update({E, 0.f, 0.f}, {});
	updateFor(800_ms, {}, {}, vehicle_status_s::VEHICLE_TYPE_ROTARY_WING, true, false);
	EXPECT_FALSE(_ever_triggered);
}

TEST_F(FailureDetectorRateTrackingTest, NoTriggerWhenLanded)
{
	// e.g. stick input while armed on the ground: the vehicle is not expected to rotate
	_landed = true;
	updateFor(kSustained, {E, 0.f, 0.f}, {});
	EXPECT_FALSE(_ever_triggered);
}

TEST_F(FailureDetectorRateTrackingTest, ClearsWhenLanded)
{
	EXPECT_TRUE(updateFor(kSustained, {E, 0.f, 0.f}, {}));
	_landed = true;
	EXPECT_FALSE(update({E, 0.f, 0.f}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, TailsitterFixedWingChecksFixedWingRollAndPitch)
{
	// rates are in the multicopter frame: fixed-wing roll is multicopter yaw, fixed-wing yaw is multicopter roll
	_tailsitter = true;
	EXPECT_TRUE(updateFor(kSustained, {0.f, 0.f, E}, {}, vehicle_status_s::VEHICLE_TYPE_FIXED_WING));
	EXPECT_FALSE(updateFor(kSustained, {}, {}, vehicle_status_s::VEHICLE_TYPE_FIXED_WING));
	EXPECT_TRUE(updateFor(kSustained, {0.f, E, 0.f}, {}, vehicle_status_s::VEHICLE_TYPE_FIXED_WING));
	EXPECT_FALSE(updateFor(kSustained, {}, {}, vehicle_status_s::VEHICLE_TYPE_FIXED_WING));
	_ever_triggered = false;
	updateFor(kSustained, {E, 0.f, 0.f}, {}, vehicle_status_s::VEHICLE_TYPE_FIXED_WING);
	EXPECT_FALSE(_ever_triggered);
}

TEST_F(FailureDetectorRateTrackingTest, TailsitterHoverChecksMulticopterRollAndPitch)
{
	_tailsitter = true;
	EXPECT_TRUE(updateFor(kSustained, {E, 0.f, 0.f}, {}));
	EXPECT_FALSE(updateFor(kSustained, {}, {}));
	_ever_triggered = false;
	updateFor(kSustained, {0.f, 0.f, E}, {});
	EXPECT_FALSE(_ever_triggered);
}

TEST_F(FailureDetectorRateTrackingTest, PausedAfterSkippedBackTransition)
{
	// Quad-chute: the multicopter controller levels the vehicle against fixed-wing aerodynamics for 5 s
	setVtolState(vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW);
	setVtolState(vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC);
	updateFor(4800_ms, {E, 0.f, 0.f}, {});
	EXPECT_FALSE(_ever_triggered);
	// the trigger time starts after the pause
	EXPECT_TRUE(updateFor(500_ms, {E, 0.f, 0.f}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, NotPausedAfterBackTransition)
{
	setVtolState(vtol_vehicle_status_s::VEHICLE_VTOL_STATE_FW);
	setVtolState(vtol_vehicle_status_s::VEHICLE_VTOL_STATE_TRANSITION_TO_MC);
	setVtolState(vtol_vehicle_status_s::VEHICLE_VTOL_STATE_MC);
	EXPECT_TRUE(updateFor(kSustained, {E, 0.f, 0.f}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, NoTriggerInVtolTransition)
{
	// blended actuation at changing airspeed is not expected to track the rate setpoint well
	_in_transition = true;
	updateFor(kSustained, {E, 0.f, 0.f}, {});
	EXPECT_FALSE(_ever_triggered);
}

TEST_F(FailureDetectorRateTrackingTest, ClearsOnNanSetpoint)
{
	EXPECT_TRUE(updateFor(kSustained, {E, 0.f, 0.f}, {}));
	EXPECT_FALSE(update({NAN, 0.f, 0.f}, {}));
}

TEST_F(FailureDetectorRateTrackingTest, ReportsError)
{
	update({E, 0.f, 0.f}, {0.f, e, 0.f});
	EXPECT_NEAR(publishedError(), sqrtf(E * E + e * e), 1e-4f);

	// no error is reported while the check is inactive
	_landed = true;
	update({E, 0.f, 0.f}, {});
	EXPECT_FLOAT_EQ(publishedError(), 0.f);
}
