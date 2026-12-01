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
 * Precision Land behavior tests.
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
#include <uORB/topics/vte_orientation.h>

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
		float sp_yaw;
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
		setParam("PLD_DRIFT_RAD", 0.f);
		setParam("PLD_FAPPR_ALT", kFapprAlt);
		setParam("PLD_SRCH_ALT", kSearchAlt);
		setParam("PLD_SRCH_TOUT", 1.f);
		setParam("PLD_MAX_SRCH", 3);
		setParam("PLD_YAW_EN", 0);

		// Replace a target and an orientation retained from a previous test with invalid ones
		_target_pub.publish(landing_target_pose_s{});
		_orientation_pub.publish(vte_orientation_s{});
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

	// Precision landing started by a mission or Return land item at land_xy, ground at land_alt_amsl.
	// Parameters must be set before, the navigator reads them when it is created.
	void startFromMission(PrecLandMode mode, const Vector2f &land_xy, float land_alt_amsl = kGroundAmsl)
	{
		createNavigator(vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION);
		restartFromMission(mode, land_xy, land_alt_amsl);
	}

	// A new mission or Return precision landing on the same navigator
	void restartFromMission(PrecLandMode mode, const Vector2f &land_xy, float land_alt_amsl = kGroundAmsl)
	{
		double lat{0.};
		double lon{0.};
		_ref.reproject(land_xy(0), land_xy(1), lat, lon);

		precland().on_activation();
		precland().start(mode, lat, lon, land_alt_amsl);
	}

	// Precision Land selected as a flight mode
	void startAsMode()
	{
		createNavigator(vehicle_status_s::NAVIGATION_STATE_AUTO_PRECLAND);
		precland().on_activation();
	}

	void createNavigator(uint8_t nav_state)
	{
		_nav_state = nav_state;
		_navigator = std::make_unique<Navigator>();
		writeVehicleState(hrt_absolute_time());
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

		if (PX4_ISFINITE(_target_yaw)) {
			publishOrientation(now);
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

	bool stateSeenSince(size_t from, uint8_t state) const
	{
		for (size_t i = from; i < _samples.size(); i++) {
			if (_samples[i].state == state) {
				return true;
			}
		}

		return false;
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
	Vector2f _tracking_error{0.f, 0.f}; // constant offset of the vehicle from its setpoint [m]
	float _target_yaw{NAN}; // published on vte_orientation when finite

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

	void publishOrientation(hrt_abstime now)
	{
		vte_orientation_s orientation{};
		orientation.timestamp = now;
		orientation.orientation_valid = true;
		orientation.yaw = _target_yaw;
		_orientation_pub.publish(orientation);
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
		vstatus.nav_state = _nav_state;
	}

	void recordSample()
	{
		prec_land_status_s status{};
		_status_sub.copy(&status);

		const position_setpoint_s &sp = current();
		_samples.push_back({status.state, sp.type, _ref.project(sp.lat, sp.lon), sp.alt, sp.yaw, _xy, _height});
	}

	void moveVehicle()
	{
		const position_setpoint_s &sp = current();

		if (_landed || !sp.valid) {
			return;
		}

		Vector2f step = _ref.project(sp.lat, sp.lon) + _tracking_error - _xy;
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
	uint8_t _nav_state{vehicle_status_s::NAVIGATION_STATE_AUTO_MISSION};
	MapProjection _ref{kRefLat, kRefLon};

	bool _target_visible{false};
	Vector2f _target_xy{0.f, 0.f};

	uORB::Publication<landing_target_pose_s> _target_pub{ORB_ID(landing_target_pose)};
	uORB::Publication<vte_orientation_s> _orientation_pub{ORB_ID(vte_orientation)};
	uORB::Subscription _status_sub{ORB_ID(prec_land_status)};
};

// ---------------------------------------------------------------------------------------------
// Landing without a visible target
// ---------------------------------------------------------------------------------------------

// Far from the land point, the vehicle first flies there at its start altitude, and only
// starts descending once within the acceptance radius
TEST_F(PrecLandBehaviorTest, FliesToTheLandPointAtTheStartAltitudeBeforeDescending)
{
	// GIVEN: A land point 15 m north, no target
	const Vector2f land_xy{15.f, 0.f};
	startFromMission(PrecLandMode::Required, land_xy);

	// WHEN: Precision landing runs until the vehicle starts descending
	ASSERT_TRUE(runUntil([&] { return last().sp_type == position_setpoint_s::SETPOINT_TYPE_LAND; }, 4_s));

	// THEN: Until it reached the land point it held the start altitude, aiming at the land point
	for (const Sample &s : _samples) {
		if ((s.vehicle_xy - land_xy).norm() > kAccRadius + 0.05f) {
			EXPECT_EQ(s.state, Status::PREC_LAND_STATE_START);
			EXPECT_EQ(s.sp_type, position_setpoint_s::SETPOINT_TYPE_POSITION);
			EXPECT_NEAR((s.sp_xy - land_xy).norm(), 0.f, 0.01f);
			EXPECT_NEAR(s.sp_alt, kGroundAmsl + kStartHeight, 0.01f);
		}
	}

	// THEN: The descent starts at the land point
	EXPECT_LT((last().vehicle_xy - land_xy).norm(), kAccRadius);
	EXPECT_NEAR((last().sp_xy - land_xy).norm(), 0.f, 0.01f);
	EXPECT_NEAR(last().height, kStartHeight, 0.01f);
}

// In required mode, without a target the vehicle descends to the search altitude and holds
// there to search, instead of landing blind
TEST_F(PrecLandBehaviorTest, RequiredModeWithoutTargetDescendsToTheSearchAltitudeAndHolds)
{
	// GIVEN: Required mode, vehicle above the land point, no target
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});

	// WHEN: It runs until it holds position to search
	ASSERT_TRUE(runUntil([&] {
		return last().state == Status::PREC_LAND_STATE_SEARCH
		&& last().sp_type == position_setpoint_s::SETPOINT_TYPE_POSITION;
	}, 3_s)) << stateSequence();

	runFor(500_ms);

	// THEN: It descended without target before searching
	EXPECT_EQ(stateSequence(), "DESCEND_WO_TARGET > SEARCH");

	// THEN: It holds at the search altitude above the land point
	EXPECT_EQ(last().state, Status::PREC_LAND_STATE_SEARCH);
	EXPECT_EQ(last().sp_type, position_setpoint_s::SETPOINT_TYPE_POSITION);
	EXPECT_NEAR(last().sp_alt, kGroundAmsl + kSearchAlt, 0.2f);
	EXPECT_NEAR(last().height, kSearchAlt, 0.2f);
	EXPECT_NEAR(last().sp_xy.norm(), 0.f, 0.01f);
}

// The search does not hover forever: after PLD_SRCH_TOUT the vehicle falls back and lands
TEST_F(PrecLandBehaviorTest, RequiredModeWithoutTargetLandsAfterTheSearchTimeout)
{
	// GIVEN: Required mode, no target ever
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});

	// WHEN: It runs long enough to descend, search for 1 s and land
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 6_s)) << stateSequence();

	// THEN: It descended, searched, fell back and landed at the land point
	EXPECT_EQ(stateSequence(), "DESCEND_WO_TARGET > SEARCH > FALLBACK > DONE");
	EXPECT_TRUE(_landed);
	EXPECT_NEAR(last().vehicle_xy.norm(), 0.f, 0.05f);
}

// A search timeout of 0 disables the search: without a target the vehicle descends to
// touchdown, it never holds, climbs back or falls back
TEST_F(PrecLandBehaviorTest, SearchTimeoutZeroDescendsToTouchdownWithoutSearching)
{
	// GIVEN: Required mode, PLD_SRCH_TOUT 0, no target
	setParam("PLD_SRCH_TOUT", 0.f);
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});

	// WHEN: It runs until landed
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 4_s)) << stateSequence();

	// THEN: It descended all the way without target, without ever climbing
	EXPECT_EQ(stateSequence(), "DESCEND_WO_TARGET > DONE");
	EXPECT_LT(maxClimbSince(0), 0.01f);
}

// With the search disabled, a target first seen below the search altitude is still landed on,
// as in opportunistic mode
TEST_F(PrecLandBehaviorTest, SearchTimeoutZeroStillLandsOnATargetSeenBelowTheSearchAltitude)
{
	// GIVEN: Required mode, PLD_SRCH_TOUT 0, descending without target below the search altitude
	setParam("PLD_SRCH_TOUT", 0.f);
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntil([&] { return last().height < kSearchAlt - 1.f; }, 2_s)) << stateSequence();
	EXPECT_EQ(last().state, Status::PREC_LAND_STATE_DESCEND_WO_TARGET);

	// WHEN: The target becomes visible
	const Vector2f target_xy{0.5f, 0.f};
	showTarget(target_xy);

	// THEN: It lands on the target, without searching or falling back
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 6_s)) << stateSequence();
	EXPECT_EQ(stateSequence(), "DESCEND_WO_TARGET > HORIZONTAL > DESCEND > FINAL > DONE");
	EXPECT_LT((last().vehicle_xy - target_xy).norm(), kHaccRad);
}

// Opportunistic mode never searches: without a target it lands at the land point, never climbing
TEST_F(PrecLandBehaviorTest, OpportunisticModeWithoutTargetLandsWithoutClimbing)
{
	// GIVEN: Opportunistic mode, no target
	startFromMission(PrecLandMode::Opportunistic, Vector2f{0.f, 0.f});

	// WHEN: It runs until landed
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 4_s)) << stateSequence();

	// THEN: It descended all the way down at the land point
	EXPECT_LT(maxClimbSince(0), 0.01f);
	EXPECT_EQ(stateSequence(), "DESCEND_WO_TARGET > DONE");
	EXPECT_NEAR(last().vehicle_xy.norm(), 0.f, 0.05f);

	for (const Sample &s : _samples) {
		if (s.height < kStartHeight - 0.5f) {
			EXPECT_EQ(s.sp_type, position_setpoint_s::SETPOINT_TYPE_LAND);
		}
	}
}

// Selected as a flight mode below the search altitude, precision land is required and the
// vehicle climbs back up to search above its current position
TEST_F(PrecLandBehaviorTest, EnteredAsModeBelowTheSearchAltitudeClimbsToSearch)
{
	// GIVEN: The vehicle 2 m above the ground, away from the local origin, no target
	_xy = Vector2f{3.f, -2.f};
	_height = 2.f;

	// WHEN: Precision Land is selected as a mode
	startAsMode();
	ASSERT_TRUE(runUntil([&] { return last().height > kSearchAlt - 0.05f; }, 2_s)) << stateSequence();

	// THEN: It searches in required mode, at the search altitude above its position
	EXPECT_EQ(precland().get_mode(), PrecLandMode::Required);
	EXPECT_EQ(last().state, Status::PREC_LAND_STATE_SEARCH);
	EXPECT_EQ(last().sp_type, position_setpoint_s::SETPOINT_TYPE_POSITION);
	EXPECT_NEAR(last().sp_alt, kGroundAmsl + kSearchAlt, 0.01f);
	EXPECT_NEAR((last().sp_xy - Vector2f(3.f, -2.f)).norm(), 0.f, 0.05f);
}

// Without any ground height source the vehicle cannot know when it is below the search
// altitude: it must keep landing rather than hover or search forever
TEST_F(PrecLandBehaviorTest, UnknownGroundHeightStillLands)
{
	// GIVEN: No ground height source enabled, required mode, no target
	setParam("MPC_LAND_GND_SRC", 0);
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});

	// WHEN: It runs until landed
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 4_s)) << stateSequence();

	// THEN: It landed at the land point without searching or ever climbing
	EXPECT_EQ(stateSequence(), "DESCEND_WO_TARGET > DONE");
	EXPECT_LT(maxClimbSince(0), 0.01f);
	EXPECT_NEAR(last().vehicle_xy.norm(), 0.f, 0.05f);
}

// The landing waypoint altitude is the ground: the LAND setpoint uses it, and the search
// altitude is measured from it when it is the selected ground source
TEST_F(PrecLandBehaviorTest, LandingWaypointAltitudeIsTheGroundForLandingAndSearching)
{
	// GIVEN: A land point on a 3 m high roof, the landing waypoint as only ground source
	constexpr float kRoofAmsl = kGroundAmsl + 3.f;
	setParam("MPC_LAND_GND_SRC", 4);
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f}, kRoofAmsl);

	// WHEN: It runs until it holds position to search
	ASSERT_TRUE(runUntil([&] {
		return last().state == Status::PREC_LAND_STATE_SEARCH
		&& last().sp_type == position_setpoint_s::SETPOINT_TYPE_POSITION;
	}, 3_s)) << stateSequence();

	runFor(300_ms);

	// THEN: The blind descent aimed at the roof
	for (const Sample &s : _samples) {
		if (s.sp_type == position_setpoint_s::SETPOINT_TYPE_LAND) {
			EXPECT_FLOAT_EQ(s.sp_alt, kRoofAmsl);
		}
	}

	// THEN: The search is at the search altitude above the roof
	EXPECT_NEAR(last().sp_alt, kRoofAmsl + kSearchAlt, 0.01f);
	EXPECT_NEAR(last().height, 3.f + kSearchAlt, 0.2f);
}

// ---------------------------------------------------------------------------------------------
// Landing on a visible target
// ---------------------------------------------------------------------------------------------

// Nominal landing: centre over the target at constant altitude, descend, final approach,
// touchdown on the target
TEST_F(PrecLandBehaviorTest, VisibleTargetIsCenteredThenLandedOn)
{
	// GIVEN: A target 1 m from the land point, visible all the time
	const Vector2f target_xy{1.f, 0.5f};
	showTarget(target_xy);
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});

	// WHEN: It runs until landed
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 10_s)) << stateSequence();

	// THEN: It went through every precision landing phase in order
	EXPECT_EQ(stateSequence(), "HORIZONTAL > DESCEND > FINAL > DONE");

	// THEN: It did not descend before being centered
	for (const Sample &s : _samples) {
		if (s.state == Status::PREC_LAND_STATE_HORIZONTAL) {
			EXPECT_NEAR(s.height, kStartHeight, 0.01f);
		}
	}

	// THEN: It touched down on the target, never climbing
	EXPECT_LT((last().vehicle_xy - target_xy).norm(), kHaccRad);
	EXPECT_LT(maxClimbSince(0), 0.01f);
}

// A target that shows up during the blind descent is used: the vehicle stops descending,
// centres and lands on it, also in opportunistic mode
TEST_F(PrecLandBehaviorTest, TargetSeenDuringTheBlindDescentIsLandedOn)
{
	// GIVEN: Opportunistic mode, descending without target
	startFromMission(PrecLandMode::Opportunistic, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntil([&] { return last().height < kStartHeight - 2.f; }, 2_s));
	EXPECT_EQ(last().state, Status::PREC_LAND_STATE_DESCEND_WO_TARGET);

	// WHEN: The target becomes visible
	const Vector2f target_xy{0.5f, 0.f};
	showTarget(target_xy);
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_HORIZONTAL, 200_ms)) << stateSequence();
	const size_t approach_start = now();
	const float approach_height = last().height;
	runFor(500_ms);

	// THEN: It stopped descending to centre over the target
	for (size_t i = approach_start; i < now(); i++) {
		EXPECT_EQ(_samples[i].state, Status::PREC_LAND_STATE_HORIZONTAL);
		EXPECT_NEAR(_samples[i].height, approach_height, 0.15f);
	}

	// THEN: It lands on the target
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 6_s)) << stateSequence();
	EXPECT_LT((last().vehicle_xy - target_xy).norm(), kHaccRad);
}

// A target first seen below PLD_FAPPR_ALT during the blind descent does not stop the descent to
// centre: the vehicle goes straight to the final approach and lands on it
TEST_F(PrecLandBehaviorTest, TargetSeenBelowTheFinalApproachAltitudeIsLandedOnWithoutCentering)
{
	// GIVEN: Opportunistic mode, descending without target below the final approach altitude
	startFromMission(PrecLandMode::Opportunistic, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntil([&] { return last().height < kFapprAlt - 0.15f; }, 3_s)) << stateSequence();
	ASSERT_EQ(last().state, Status::PREC_LAND_STATE_DESCEND_WO_TARGET);

	// WHEN: The target becomes visible
	const size_t seen = now();
	const Vector2f target_xy{0.2f, 0.f};
	showTarget(target_xy);

	// THEN: It lands aiming at the target, without centring, holding or climbing. The horizontal
	// approach only lasts the cycle that switches to the final approach, it never holds.
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 1_s)) << stateSequence();
	EXPECT_EQ(stateSequence(), "DESCEND_WO_TARGET > HORIZONTAL > FINAL > DONE");
	EXPECT_LT(maxClimbSince(0), 0.01f);
	EXPECT_NEAR((last().sp_xy - target_xy).norm(), 0.f, 0.01f);

	for (size_t i = seen; i < now(); i++) {
		EXPECT_EQ(_samples[i].sp_type, position_setpoint_s::SETPOINT_TYPE_LAND) << stateSequence(seen);
	}
}

// Precision Land selected as a mode just above a visible target lands on it right away, without
// spending the 2 s centring above it
TEST_F(PrecLandBehaviorTest, EnteredAsModeBelowTheFinalApproachAltitudeLandsWithoutCentering)
{
	// GIVEN: The vehicle below the final approach altitude, next to a visible target
	_height = kFapprAlt - 0.2f;
	const Vector2f target_xy{0.2f, 0.f};
	showTarget(target_xy);

	// WHEN: Precision Land is selected as a mode
	startAsMode();

	// THEN: It lands on the target well within the centring time, never climbing
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 1_s)) << stateSequence();
	EXPECT_EQ(stateSequence(), "HORIZONTAL > FINAL > DONE");
	EXPECT_LT(maxClimbSince(0), 0.01f);
	EXPECT_NEAR((last().sp_xy - target_xy).norm(), 0.f, 0.01f);
}

// A target found while searching ends the search
TEST_F(PrecLandBehaviorTest, TargetFoundWhileSearchingIsLandedOn)
{
	// GIVEN: Required mode, searching at the search altitude
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntil([&] {
		return last().state == Status::PREC_LAND_STATE_SEARCH
		&& last().sp_type == position_setpoint_s::SETPOINT_TYPE_POSITION;
	}, 3_s)) << stateSequence();

	// WHEN: The target becomes visible
	const Vector2f target_xy{0.5f, 0.5f};
	showTarget(target_xy);

	// THEN: It approaches it right away and lands on it, the search timeout does not interfere
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_HORIZONTAL, 200_ms)) << stateSequence();
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 6_s)) << stateSequence();
	EXPECT_FALSE(stateSeenSince(0, Status::PREC_LAND_STATE_FALLBACK)) << stateSequence();
	EXPECT_LT((last().vehicle_xy - target_xy).norm(), kHaccRad);
}

// ---------------------------------------------------------------------------------------------
// Losing the target
// ---------------------------------------------------------------------------------------------

// Losing the target while still flying to it does not leave the vehicle hovering: it goes on
// to the last known target position and starts a new descent without target from there
TEST_F(PrecLandBehaviorTest, TargetLostWhileApproachingContinuesToItsLastPositionThenDescends)
{
	// GIVEN: A target 3 m away, seen briefly
	const Vector2f target_xy{3.f, 0.f};
	showTarget(target_xy);
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_HORIZONTAL, 200_ms));

	// WHEN: The target disappears before the vehicle reached it
	hideTarget();
	ASSERT_GT((last().vehicle_xy - target_xy).norm(), 2.f);

	// THEN: It reaches the last target position at constant altitude, then descends from there
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DESCEND_WO_TARGET, 6_s)) << stateSequence();
	EXPECT_LT((last().vehicle_xy - target_xy).norm(), kHaccRad + 0.05f);
	EXPECT_NEAR(last().height, kStartHeight, 0.01f);
}

// Losing the target during the descent starts a new search where the vehicle is, not at the
// original land point
TEST_F(PrecLandBehaviorTest, TargetLostDuringDescentSearchesAboveTheCurrentPosition)
{
	// GIVEN: Descending above a target 1 m from the land point
	const Vector2f target_xy{1.f, 0.f};
	showTarget(target_xy);
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntil([&] {
		return last().state == Status::PREC_LAND_STATE_DESCEND && last().height < kStartHeight - 1.5f;
	}, 6_s)) << stateSequence();

	// WHEN: The target disappears
	const size_t lost = now();
	hideTarget();

	// THEN: It descends without target, then searches at the search altitude above where it lost the target
	ASSERT_TRUE(runUntil([&] {
		return last().state == Status::PREC_LAND_STATE_SEARCH
		&& last().sp_type == position_setpoint_s::SETPOINT_TYPE_POSITION;
	}, 3_s)) << stateSequence();
	EXPECT_EQ(stateSequence(lost), "DESCEND > DESCEND_WO_TARGET > SEARCH");
	EXPECT_NEAR(last().sp_alt, kGroundAmsl + kSearchAlt, 0.2f);
	EXPECT_LT((last().sp_xy - target_xy).norm(), 0.1f);
}

// The number of re-searches is limited by PLD_MAX_SRCH, after that the vehicle falls back and
// lands instead of searching forever
TEST_F(PrecLandBehaviorTest, TargetLostMoreOftenThanAllowedFallsBackAndLands)
{
	// GIVEN: One search allowed, centred above a visible target
	setParam("PLD_MAX_SRCH", 1);
	showTarget(Vector2f{0.f, 0.f});
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_HORIZONTAL, 200_ms));

	// WHEN: The target is lost a first time
	hideTarget();
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DESCEND_WO_TARGET, 1_s)) << stateSequence();

	// WHEN: It is seen again and lost a second time
	showTarget(Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_HORIZONTAL, 200_ms)) << stateSequence();
	hideTarget();

	// THEN: It falls back and lands
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 4_s)) << stateSequence();
	EXPECT_EQ(stateSequence(), "HORIZONTAL > DESCEND_WO_TARGET > HORIZONTAL > FALLBACK > DONE");
}

// With PLD_MAX_SRCH 0 the first loss falls back immediately
TEST_F(PrecLandBehaviorTest, NoSearchAllowedFallsBackOnTheFirstLoss)
{
	// GIVEN: No search allowed, centred above a visible target
	setParam("PLD_MAX_SRCH", 0);
	showTarget(Vector2f{0.f, 0.f});
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_HORIZONTAL, 200_ms));

	// WHEN: The target is lost
	hideTarget();

	// THEN: It falls back and lands where it is
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 4_s)) << stateSequence();
	EXPECT_EQ(stateSequence(), "HORIZONTAL > FALLBACK > DONE");
	EXPECT_NEAR(last().vehicle_xy.norm(), 0.f, 0.05f);
}

// A new landing gets the full number of searches again
TEST_F(PrecLandBehaviorTest, NewLandingResetsTheSearchCount)
{
	// GIVEN: One search allowed, used up by a first landing
	setParam("PLD_MAX_SRCH", 1);
	showTarget(Vector2f{0.f, 0.f});
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_HORIZONTAL, 200_ms));
	hideTarget();
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DESCEND_WO_TARGET, 1_s)) << stateSequence();
	precland().on_inactivation();

	// WHEN: A new landing starts and loses the target
	restartFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	showTarget(Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_HORIZONTAL, 200_ms));
	const size_t second_landing = now();
	hideTarget();

	// THEN: It descends to search again instead of falling back
	ASSERT_TRUE(runUntil([&] {
		return last().state == Status::PREC_LAND_STATE_DESCEND_WO_TARGET || last().state == Status::PREC_LAND_STATE_FALLBACK;
	}, 1_s)) << stateSequence(second_landing);
	EXPECT_EQ(last().state, Status::PREC_LAND_STATE_DESCEND_WO_TARGET) << stateSequence(second_landing);
}

// Below the final approach altitude the target is often too close to be seen: losing it must
// not interrupt the landing, the vehicle lands where the target was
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

// ---------------------------------------------------------------------------------------------
// Drift during the descent
// ---------------------------------------------------------------------------------------------

// Drifting farther than PLD_DRIFT_RAD from the target stops the descent and centres again
TEST_F(PrecLandBehaviorTest, DriftBeyondTheDriftRadiusStopsTheDescentAndRecenters)
{
	// GIVEN: A 0.5 m drift radius, descending above the target
	setParam("PLD_DRIFT_RAD", 0.5f);
	showTarget(Vector2f{0.f, 0.f});
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntil([&] {
		return last().state == Status::PREC_LAND_STATE_DESCEND && last().height < kStartHeight - 1.5f;
	}, 6_s)) << stateSequence();

	// WHEN: The target is now 1 m away
	const Vector2f target_xy{1.f, 0.f};
	showTarget(target_xy);

	// THEN: It stops descending to centre again
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_HORIZONTAL, 100_ms)) << stateSequence();
	const size_t recenter_start = now();
	const float recenter_height = last().height;
	runFor(500_ms);

	for (size_t i = recenter_start; i < now(); i++) {
		EXPECT_EQ(_samples[i].state, Status::PREC_LAND_STATE_HORIZONTAL);
		EXPECT_NEAR(_samples[i].height, recenter_height, 0.15f);
	}

	// THEN: It lands on the target
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 6_s)) << stateSequence();
	EXPECT_LT((last().vehicle_xy - target_xy).norm(), kHaccRad);
}

// With PLD_DRIFT_RAD 0 the descent is never interrupted, it follows the target down
TEST_F(PrecLandBehaviorTest, DisabledDriftRadiusKeepsDescendingWhileFollowingTheTarget)
{
	// GIVEN: Drift check disabled, descending above the target
	showTarget(Vector2f{0.f, 0.f});
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntil([&] {
		return last().state == Status::PREC_LAND_STATE_DESCEND && last().height < kStartHeight - 1.5f;
	}, 6_s)) << stateSequence();
	const size_t descent_start = now() - 1;

	// WHEN: The target is now 1 m away
	const Vector2f target_xy{1.f, 0.f};
	showTarget(target_xy);

	// THEN: It keeps descending and lands on the target
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 4_s)) << stateSequence();
	EXPECT_EQ(stateSequence(descent_start), "DESCEND > FINAL > DONE");
	EXPECT_LT((last().vehicle_xy - target_xy).norm(), kHaccRad);
}

// PLD_DRIFT_RAD: "Values below PLD_HACC_RAD act as PLD_HACC_RAD". A vehicle that was centred
// enough to start descending must not be considered drifted at the same offset, or it would
// alternate between centring and descending
TEST_F(PrecLandBehaviorTest, DriftRadiusBelowTheAcceptanceRadiusActsAsTheAcceptanceRadius)
{
	// GIVEN: Drift radius below the acceptance radius, the vehicle tracks 0.2 m off its setpoint
	setParam("PLD_HACC_RAD", 0.3f);
	setParam("PLD_DRIFT_RAD", 0.1f);
	_tracking_error = Vector2f{0.2f, 0.f};
	showTarget(Vector2f{0.f, 0.f});

	// WHEN: It lands on the target
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_DONE, 8_s)) << stateSequence();

	// THEN: The descent was never interrupted
	EXPECT_EQ(stateSequence(), "HORIZONTAL > DESCEND > FINAL > DONE");
}

// ---------------------------------------------------------------------------------------------
// End of the landing and yaw
// ---------------------------------------------------------------------------------------------

// Once landed, precision landing is done whatever the state, and stops changing the setpoint
TEST_F(PrecLandBehaviorTest, LandDetectionEndsTheLandingInAnyState)
{
	// GIVEN: Centring above a visible target
	showTarget(Vector2f{0.5f, 0.f});
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});
	ASSERT_TRUE(runUntilState(Status::PREC_LAND_STATE_HORIZONTAL, 200_ms));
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

// With PLD_YAW_EN the vehicle aligns with the target yaw, and stays aligned with it while
// descending above the target
TEST_F(PrecLandBehaviorTest, TargetYawIsFollowedWhileCenteringAndDescending)
{
	// GIVEN: Yaw control enabled, a visible target with a valid yaw
	setParam("PLD_YAW_EN", 1);
	_target_yaw = 1.2f;
	showTarget(Vector2f{0.f, 0.f});
	startFromMission(PrecLandMode::Required, Vector2f{0.f, 0.f});

	// WHEN: It centres, then descends above the target
	ASSERT_TRUE(runUntil([&] {
		return last().state == Status::PREC_LAND_STATE_DESCEND && last().height < kStartHeight - 1.f;
	}, 6_s)) << stateSequence();

	// THEN: The yaw setpoint is the target yaw at the end of the centring and during the descent
	const Sample *centering_end = nullptr;

	for (const Sample &s : _samples) {
		if (s.state == Status::PREC_LAND_STATE_HORIZONTAL) {
			centering_end = &s;
		}
	}

	ASSERT_NE(centering_end, nullptr) << stateSequence();
	EXPECT_NEAR(centering_end->sp_yaw, 1.2f, 1e-4f) << "while centring";
	EXPECT_NEAR(last().sp_yaw, 1.2f, 1e-4f) << "while descending";
}
