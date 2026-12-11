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
 * Precision Land behavior tests, limited to the behaviors that would be dangerous if they broke.
 *
 * Each test flies a simple simulated multicopter through a precision landing. Every tick the
 * landing target is published (when visible), PrecLand runs, and the vehicle moves towards the
 * position setpoint PrecLand left: horizontally at a limited speed, vertically towards the
 * setpoint altitude for a POSITION setpoint and down to the ground for a LAND setpoint. The
 * vehicle is landed once it reaches the ground.
 *
 * Time is real time, the tests sleep between ticks. Ground, home, EKF origin and landing target
 * are all at kGroundAmsl, the local origin is on the ground.
 */

#include <gtest/gtest.h>

#include <drivers/drv_hrt.h>
#include <lib/geo/geo.h>
#include <lib/mathlib/mathlib.h>
#include <parameters/param.h>
#include <px4_platform_common/time.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/landing_target_pose.h>
#include <uORB/topics/prec_land_status.h>
#include <uORB/topics/vehicle_status.h>

#include <memory>
#include <string>
#include <vector>

#include "navigator.h"
#include "precland.h"
#include "support/navigator_dataman_test.h"

using namespace time_literals;
using matrix::Vector2f;

namespace
{

constexpr double kRefLat = 47.397742;
constexpr double kRefLon = 8.545594;
constexpr float kGroundAmsl = 500.f;

constexpr hrt_abstime kTick = 20_ms;
constexpr float kTickS = 0.02f;
constexpr float kHorizontalSpeed = 10.f; // [m/s] simulated vehicle
constexpr float kVerticalSpeed = 5.f; // [m/s] simulated vehicle

// Test parameters, set in SetUp()
constexpr float kStartHeight = 8.f;
constexpr float kSearchAlt = 4.f;
constexpr float kAccRadius = 2.f; // NAV_ACC_RAD
constexpr float kHaccRad = 0.2f;
constexpr float kFapprAlt = 0.5f;

using Status = prec_land_status_s;

const char *stateName(uint8_t state)
{
	switch (state) {
	case Status::PREC_LAND_STATE_STOPPED: return "STOPPED";

	case Status::PREC_LAND_STATE_START: return "START";

	case Status::PREC_LAND_STATE_HORIZONTAL: return "HORIZONTAL";

	case Status::PREC_LAND_STATE_DESCEND: return "DESCEND";

	case Status::PREC_LAND_STATE_FINAL: return "FINAL";

	case Status::PREC_LAND_STATE_SEARCH: return "SEARCH";

	case Status::PREC_LAND_STATE_FALLBACK: return "FALLBACK";

	case Status::PREC_LAND_STATE_DONE: return "DONE";

	case Status::PREC_LAND_STATE_DESCEND_WO_TARGET: return "DESCEND_WO_TARGET";
	}

	return "UNKNOWN";
}

} // namespace

class PrecLandBehaviorTest : public NavigatorDatamanTestBase
{
protected:
	// What PrecLand commanded and where the vehicle was, after each tick
	struct Sample {
		uint8_t state;
		uint8_t sp_type;
		Vector2f sp_xy;
		float sp_alt;
		Vector2f vehicle_xy;
		float height;
	};

	void SetUp() override
	{
		param_control_autosave(false);
		param_reset_all();

		setParam("NAV_ACC_RAD", kAccRadius);
		setParam("PLD_BTOUT", 0.3f);
		setParam("PLD_HACC_RAD", kHaccRad);
		setParam("PLD_FAPPR_ALT", kFapprAlt);
		setParam("PLD_SRCH_ALT", kSearchAlt);
		setParam("PLD_SRCH_TOUT", 1.f);
		setParam("PLD_MAX_SRCH", 3);

		// Replace a target retained from a previous test with an invalid one
		_target_pub.publish(landing_target_pose_s{});
	}

	void TearDown() override
	{
		_navigator.reset();
		param_reset_all();
		param_control_autosave(true);
	}

	static void setParam(const char *name, float value)
	{
		const param_t handle = param_find(name);
		ASSERT_NE(handle, PARAM_INVALID) << name;
		ASSERT_EQ(param_set_no_notification(handle, &value), PX4_OK) << name;
	}

	static void setParam(const char *name, int32_t value)
	{
		const param_t handle = param_find(name);
		ASSERT_NE(handle, PARAM_INVALID) << name;
		ASSERT_EQ(param_set_no_notification(handle, &value), PX4_OK) << name;
	}

	// Precision landing started by a mission or Return land item at land_xy.
	// Parameters must be set before, the navigator reads them when it is created.
	void startFromMission(PrecLandMode mode, const Vector2f &land_xy)
	{
		_navigator = std::make_unique<Navigator>();
		writeVehicleState(hrt_absolute_time());

		double lat{0.};
		double lon{0.};
		_ref.reproject(land_xy(0), land_xy(1), lat, lon);

		precland().on_activation();
		precland().start(mode, lat, lon, kGroundAmsl);
	}

	PrecLand &precland() { return *_navigator->get_precland(); }

	const position_setpoint_s &current() { return _navigator->get_position_setpoint_triplet()->current; }

	void showTarget(const Vector2f &xy)
	{
		_target_visible = true;
		_target_xy = xy;
	}

	void hideTarget() { _target_visible = false; }

	// Runs one navigator cycle and moves the vehicle towards the resulting setpoint
	void tick()
	{
		const hrt_abstime now = hrt_absolute_time();

		if (_target_visible) {
			publishTarget(now);
		}

		writeVehicleState(now);
		precland().on_active();
		recordSample();
		moveVehicle();

		px4_usleep(kTick);
	}

	// Ticks until done() is true, returns false on timeout
	template<typename Predicate>
	bool runUntil(Predicate done, hrt_abstime timeout)
	{
		const hrt_abstime start = hrt_absolute_time();

		while (hrt_elapsed_time(&start) < timeout) {
			tick();

			if (done()) {
				return true;
			}
		}

		return false;
	}

	void runFor(hrt_abstime duration)
	{
		runUntil([] { return false; }, duration);
	}

	bool runUntilState(uint8_t state, hrt_abstime timeout)
	{
		return runUntil([&] { return last().state == state; }, timeout);
	}

	const Sample &last() const { return _samples.back(); }

	size_t now() const { return _samples.size(); }

	// The states published since sample index from, consecutive duplicates removed, e.g. "HORIZONTAL > DESCEND"
	std::string stateSequence(size_t from = 0) const
	{
		std::string sequence;
		uint8_t previous = UINT8_MAX;

		for (size_t i = from; i < _samples.size(); i++) {
			if (_samples[i].state != previous) {
				sequence += sequence.empty() ? "" : " > ";
				sequence += stateName(_samples[i].state);
				previous = _samples[i].state;
			}
		}

		return sequence;
	}

	// Largest climb between two consecutive ticks since sample index from
	float maxClimbSince(size_t from) const
	{
		float max_climb = 0.f;

		for (size_t i = math::max(from, (size_t)1); i < _samples.size(); i++) {
			max_climb = math::max(max_climb, _samples[i].height - _samples[i - 1].height);
		}

		return max_climb;
	}

	Vector2f _xy{0.f, 0.f}; // simulated vehicle position in the local frame [m]
	float _height{kStartHeight}; // simulated vehicle height above ground [m]
	bool _landed{false};

	std::vector<Sample> _samples;

private:
	void publishTarget(hrt_abstime now)
	{
		landing_target_pose_s target{};
		target.timestamp = now;
		target.is_static = true;
		target.rel_pos_valid = true;
		target.abs_pos_valid = true;
		target.x_abs = _target_xy(0);
		target.y_abs = _target_xy(1);
		target.z_abs = 0.f; // on the ground
		target.x_rel = target.x_abs - _xy(0);
		target.y_rel = target.y_abs - _xy(1);
		target.z_rel = _height;
		_target_pub.publish(target);
	}

	void writeVehicleState(hrt_abstime now)
	{
		vehicle_local_position_s &lpos = *_navigator->get_local_position();
		lpos.timestamp = now;
		lpos.ref_timestamp = 1;
		lpos.ref_lat = kRefLat;
		lpos.ref_lon = kRefLon;
		lpos.ref_alt = kGroundAmsl;
		lpos.xy_valid = true;
		lpos.z_valid = true;
		lpos.v_xy_valid = true;
		lpos.v_z_valid = true;
		lpos.xy_global = true;
		lpos.z_global = true;
		lpos.x = _xy(0);
		lpos.y = _xy(1);
		lpos.z = -_height;
		lpos.vx = 0.f;
		lpos.vy = 0.f;
		lpos.vz = 0.f;
		lpos.dist_bottom_valid = false;

		vehicle_global_position_s &gpos = *_navigator->get_global_position();
		gpos.timestamp = now;
		_ref.reproject(_xy(0), _xy(1), gpos.lat, gpos.lon);
		gpos.alt = kGroundAmsl + _height;

		home_position_s &home = *_navigator->get_home_position();
		home.timestamp = now;
		home.valid_alt = true;
		home.valid_hpos = true;
		home.lat = kRefLat;
		home.lon = kRefLon;
		home.alt = kGroundAmsl;
		home.x = 0.f;
		home.y = 0.f;
		home.z = 0.f;

		vehicle_land_detected_s &land_detected = *_navigator->get_land_detected();
		land_detected.timestamp = now;
		land_detected.landed = _landed;

		vehicle_status_s &vstatus = *_navigator->get_vstatus();
		vstatus.vehicle_type = vehicle_status_s::VEHICLE_TYPE_ROTARY_WING;
		vstatus.nav_state = vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION;
	}

	void recordSample()
	{
		prec_land_status_s status{};
		_status_sub.copy(&status);

		const position_setpoint_s &sp = current();
		_samples.push_back({status.state, sp.type, _ref.project(sp.lat, sp.lon), sp.alt, _xy, _height});
	}

	void moveVehicle()
	{
		const position_setpoint_s &sp = current();

		if (_landed || !sp.valid) {
			return;
		}

		Vector2f step = _ref.project(sp.lat, sp.lon) - _xy;
		const float max_step = kHorizontalSpeed * kTickS;

		if (step.norm() > max_step) {
			step = step.normalized() * max_step;
		}

		_xy += step;

		const float sp_height = (sp.type == position_setpoint_s::SETPOINT_TYPE_LAND) ? 0.f : sp.alt - kGroundAmsl;
		_height += math::constrain(sp_height - _height, -kVerticalSpeed * kTickS, kVerticalSpeed * kTickS);

		if (_height <= 0.f) {
			_height = 0.f;
			_landed = true;
		}
	}

	std::unique_ptr<Navigator> _navigator;
	MapProjection _ref{kRefLat, kRefLon};

	bool _target_visible{false};
	Vector2f _target_xy{0.f, 0.f};

	uORB::Publication<landing_target_pose_s> _target_pub{ORB_ID(landing_target_pose)};
	uORB::Subscription _status_sub{ORB_ID(prec_land_status)};
};

// Far from the land point, the vehicle first flies there at its start altitude: it does not
// descend on the way
TEST_F(PrecLandBehaviorTest, FliesToTheLandPointBeforeDescending)
{
	// GIVEN: A land point 15 m north, no target
	const Vector2f land_xy{15.f, 0.f};
	startFromMission(PrecLandMode::Required, land_xy);

	// WHEN: It runs until it starts descending
	ASSERT_TRUE(runUntil([&] { return last().sp_type == position_setpoint_s::SETPOINT_TYPE_LAND; }, 4_s))
			<< stateSequence();

	// THEN: It held its start altitude until it reached the land point
	for (const Sample &s : _samples) {
		if ((s.vehicle_xy - land_xy).norm() > kAccRadius + 0.05f) {
			EXPECT_EQ(s.sp_type, position_setpoint_s::SETPOINT_TYPE_POSITION);
			EXPECT_NEAR(s.sp_alt, kGroundAmsl + kStartHeight, 0.01f);
		}
	}

	EXPECT_LT((last().vehicle_xy - land_xy).norm(), kAccRadius);
}

// A visible target is approached right away, even above the search altitude, and landed on
TEST_F(PrecLandBehaviorTest, VisibleTargetIsLandedOn)
{
	// GIVEN: A target 1 m from the land point, visible all the time
	const Vector2f target_xy{1.f, 0.5f};
	showTarget(target_xy);
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});

	// WHEN: It runs until landed
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 10_s)) << stateSequence();

	// THEN: It centred without a blind descent first, and touched down on the target
	EXPECT_EQ(stateSequence(), "HORIZONTAL > DESCEND > FINAL > DONE");
	EXPECT_TRUE(_landed);
	EXPECT_LT((last().vehicle_xy - target_xy).norm(), kHaccRad);
}

// Without a target the vehicle does not hover forever: after PLD_SRCH_TOUT it lands at the
// land point
TEST_F(PrecLandBehaviorTest, WithoutTargetLandsAfterTheSearchTimeout)
{
	// GIVEN: Required mode, no target ever
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});

	// WHEN: It runs long enough to descend, search for 1 s and land
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 6_s)) << stateSequence();

	// THEN: It landed at the land point
	EXPECT_TRUE(_landed);
	EXPECT_NEAR(last().vehicle_xy.norm(), 0.f, 0.05f);
}

// The searches after losing the target are limited by PLD_MAX_SRCH: then the vehicle lands
// instead of searching forever
TEST_F(PrecLandBehaviorTest, TargetLostMoreOftenThanAllowedFallsBackAndLands)
{
	// GIVEN: One search allowed, centring above a visible target
	setParam("PLD_MAX_SRCH", 1);
	showTarget(Vector2f{0.f, 0.f});
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_HORIZONTAL, 2_s)) << stateSequence();

	// WHEN: The target is lost, seen again and lost a second time
	hideTarget();
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DESCEND_WO_TARGET, 1_s)) << stateSequence();
	showTarget(Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_HORIZONTAL, 200_ms)) << stateSequence();
	const size_t second_loss = now();
	hideTarget();

	// THEN: It falls back and lands
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 4_s)) << stateSequence();
	EXPECT_EQ(stateSequence(second_loss), "HORIZONTAL > FALLBACK > DONE");
	EXPECT_TRUE(_landed);
}

// Below the final approach altitude the target is often too close to be seen: losing it must
// not make the vehicle climb or search close to the ground, it lands where the target was
TEST_F(PrecLandBehaviorTest, TargetLostDuringFinalApproachKeepsLandingOnTheTarget)
{
	// GIVEN: A final approach long enough to time out the target, above a target 1 m away
	setParam("PLD_FAPPR_ALT", 3.f);
	const Vector2f target_xy{1.f, 0.f};
	showTarget(target_xy);
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_FINAL, 8_s)) << stateSequence();
	const size_t final_start = now() - 1;

	// WHEN: The target disappears
	hideTarget();

	// THEN: It keeps landing on the target, without climbing or searching
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 3_s)) << stateSequence();
	EXPECT_EQ(stateSequence(final_start), "FINAL > DONE");
	EXPECT_LT(maxClimbSince(final_start), 0.01f);
	EXPECT_LT((last().vehicle_xy - target_xy).norm(), kHaccRad);
}

// Once landed, precision landing is done whatever the state, and stops moving the setpoint
TEST_F(PrecLandBehaviorTest, LandDetectionEndsTheLandingInAnyState)
{
	// GIVEN: Centring above a visible target
	showTarget(Vector2f{0.5f, 0.f});
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_HORIZONTAL, 2_s)) << stateSequence();
	runFor(200_ms);

	// WHEN: The land detector reports landed
	_landed = true;
	tick();
	const Sample landed = last();
	runFor(300_ms);

	// THEN: Precision landing is done and the setpoint no longer changes
	EXPECT_EQ(landed.state, Status::PREC_LAND_STATE_DONE);
	EXPECT_EQ(last().state, Status::PREC_LAND_STATE_DONE);
	EXPECT_EQ(last().sp_type, landed.sp_type);
	EXPECT_FLOAT_EQ(last().sp_xy(0), landed.sp_xy(0));
	EXPECT_FLOAT_EQ(last().sp_xy(1), landed.sp_xy(1));
}
