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

// Functional tests for the consumer-side failure_injection helpers: the Config
// lookup, the process<>() mechanics, and the real uORB publish -> Config::update()
// round-trip. Config owns a uORB subscription, so this needs the uORB runtime and
// runs as a functional gtest.

#include <gtest/gtest.h>

#include <lib/failure_injection/FailureInjection.hpp>
#include <parameters/param.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/sensor_gnss.h>

// FailureInjection.hpp transitively pulls in px4_platform_common/defines.h (via
// uORB Subscription), which defines an OK macro that would clash with the local
// OK constant below.
#undef OK

using namespace failure_injection;

namespace
{

// Minimal uORB-like message with the timestamp/timestamp_sample pair the
// generic process<>() maintains.
struct FakeMsg {
	uint64_t timestamp;
	uint64_t timestamp_sample;
	float value;
};

// Some messages carry no timestamp_sample (e.g. distance_sensor_s); process<>()
// detects that at compile time and only keeps the timestamp live.
struct FakeMsgNoSample {
	uint64_t timestamp;
	float value;
};

failure_injection_s make_config(uint8_t unit, uint16_t instance_mask, uint8_t failure_type)
{
	failure_injection_s cfg{};
	cfg.count = 1;
	cfg.unit[0] = unit;
	cfg.instance_mask[0] = instance_mask;
	cfg.failure_type[0] = failure_type;
	return cfg;
}

// Healthy 3D-fix sample, as a GNSS driver would publish it.
sensor_gnss_s clean_gnss()
{
	sensor_gnss_s gnss{};
	gnss.timestamp = 1000;
	gnss.timestamp_sample = 900;
	gnss.fix_type = sensor_gnss_s::FIX_TYPE_3D;
	gnss.latitude = 47.0;
	gnss.longitude = 8.0;
	gnss.altitude_msl = 500.0;
	gnss.altitude_ellipsoid = 500.0;
	gnss.eph = 0.9f;
	gnss.epv = 1.78f;
	gnss.satellites_used = 25;
	gnss.vel_north = 1.f;
	gnss.vel_east = 2.f;
	gnss.vel_down = 0.5f;
	gnss.ground_speed = 2.236f;
	gnss.vel_ned_valid = true;
	return gnss;
}

constexpr uint8_t GYRO  = failure_injection_s::FAILURE_UNIT_SENSOR_GYRO;
constexpr uint8_t GPS   = failure_injection_s::FAILURE_UNIT_SENSOR_GPS;
constexpr uint8_t AIRSPEED = failure_injection_s::FAILURE_UNIT_SENSOR_AIRSPEED;
constexpr uint8_t MOTOR = failure_injection_s::FAILURE_UNIT_SYSTEM_MOTOR;
constexpr uint8_t ESC   = failure_injection_s::FAILURE_UNIT_SYSTEM_ESC;
constexpr uint8_t BATTERY = failure_injection_s::FAILURE_UNIT_SYSTEM_BATTERY;
constexpr uint8_t TRAFFIC = failure_injection_s::FAILURE_UNIT_SYSTEM_TRAFFIC_AVOIDANCE;

constexpr uint8_t OK    = failure_injection_s::FAILURE_TYPE_OK;
constexpr uint8_t OFF   = failure_injection_s::FAILURE_TYPE_OFF;
constexpr uint8_t STUCK = failure_injection_s::FAILURE_TYPE_STUCK;
constexpr uint8_t WRONG = failure_injection_s::FAILURE_TYPE_WRONG;

} // namespace

// ===========================================================================
// Config lookup (set / mode)
// ===========================================================================

TEST(FailureInjectionConfig, EmptyConfigReturnsOk)
{
	Config config;
	EXPECT_FALSE(config.any_active());
	EXPECT_EQ(config.mode(GYRO, 1), Mode::Ok);
}

TEST(FailureInjectionConfig, SpecificInstanceMatch)
{
	Config config;
	// instance 2 -> bit (2 - 1) = 0x2
	config.set(make_config(GYRO, 0x2, OFF));

	EXPECT_TRUE(config.any_active());
	EXPECT_EQ(config.mode(GYRO, 2), Mode::Off);
	EXPECT_EQ(config.mode(GYRO, 1), Mode::Ok);
	EXPECT_EQ(config.mode(GYRO, 3), Mode::Ok);
	// Different unit, same instance -> no match.
	EXPECT_EQ(config.mode(failure_injection_s::FAILURE_UNIT_SENSOR_ACCEL, 2), Mode::Ok);
	// instance 0 matches any instance of the unit.
	EXPECT_EQ(config.mode(GYRO, 0), Mode::Off);
}

TEST(FailureInjectionConfig, AllInstancesMask)
{
	Config config;
	config.set(make_config(failure_injection_s::FAILURE_UNIT_SENSOR_MAG, 0xFFFF, STUCK));

	EXPECT_EQ(config.mode(failure_injection_s::FAILURE_UNIT_SENSOR_MAG, 1), Mode::Stuck);
	EXPECT_EQ(config.mode(failure_injection_s::FAILURE_UNIT_SENSOR_MAG, 8), Mode::Stuck);
	EXPECT_EQ(config.mode(failure_injection_s::FAILURE_UNIT_SENSOR_MAG, 16), Mode::Stuck);
}

TEST(FailureInjectionConfig, MultipleEntriesResolveIndependently)
{
	failure_injection_s cfg{};
	cfg.count = 2;
	cfg.unit[0] = MOTOR;
	cfg.instance_mask[0] = 0x5; // motors 1 and 3
	cfg.failure_type[0] = OFF;
	cfg.unit[1] = GPS;
	cfg.instance_mask[1] = 0xFFFF;
	cfg.failure_type[1] = WRONG;

	Config config;
	config.set(cfg);

	EXPECT_EQ(config.mode(MOTOR, 1), Mode::Off);
	EXPECT_EQ(config.mode(MOTOR, 2), Mode::Ok);
	EXPECT_EQ(config.mode(MOTOR, 3), Mode::Off);
	EXPECT_EQ(config.mode(GPS, 1), Mode::Wrong);
}

TEST(FailureInjectionConfig, CountIsClampedToMax)
{
	failure_injection_s cfg{};
	cfg.count = 200; // absurd, must be clamped to MAX_FAILURES without reading OOB

	for (int i = 0; i < failure_injection_s::MAX_FAILURES; i++) {
		cfg.unit[i] = failure_injection_s::FAILURE_UNIT_SENSOR_BARO;
		cfg.instance_mask[i] = 0xFFFF;
		cfg.failure_type[i] = OFF;
	}

	Config config;
	config.set(cfg);
	EXPECT_TRUE(config.any_active());
	EXPECT_EQ(config.mode(failure_injection_s::FAILURE_UNIT_SENSOR_BARO, 1), Mode::Off);
}

// ===========================================================================
// uORB round-trip: publish -> Config::update() -> mode()
// ===========================================================================

TEST(FailureInjectionConfig, UpdatePicksUpPublishedSample)
{
	uORB::Publication<failure_injection_s> pub{ORB_ID(failure_injection)};
	pub.advertise();

	Config config;
	// Subscribed against the freshly advertised (empty) topic: nothing new yet.
	EXPECT_FALSE(config.update());
	EXPECT_FALSE(config.any_active());

	failure_injection_s msg = make_config(GYRO, 0x2, OFF);
	msg.timestamp = 1;
	pub.publish(msg);

	EXPECT_TRUE(config.update());
	EXPECT_TRUE(config.any_active());
	EXPECT_EQ(config.mode(GYRO, 2), Mode::Off);

	// No new sample -> update() reports no change but the cache is retained.
	EXPECT_FALSE(config.update());
	EXPECT_EQ(config.mode(GYRO, 2), Mode::Off);
}

// ===========================================================================
// process<>() Off / Stuck mechanics (single-message helper)
// ===========================================================================

TEST(FailureInjectionConfig, ProcessOffSuppresses)
{
	FakeMsg msg{100, 90, 1.0f};
	Stuck<FakeMsg> stuck;
	EXPECT_FALSE(process(Mode::Off, msg, stuck));
}

TEST(FailureInjectionConfig, ProcessStuckReplaysValueButKeepsLiveTimestamps)
{
	Stuck<FakeMsg> stuck;

	// A good sample is recorded while no failure is active.
	FakeMsg good{100, 90, 1.0f};
	EXPECT_TRUE(process(Mode::Ok, good, stuck));
	ASSERT_TRUE(stuck.valid);

	// A later sample arrives while Stuck: the payload is frozen, but both time
	// fields stay live so consumers that require monotonic timestamps
	// (VehicleIMU, EKF2 buffers) keep consuming.
	FakeMsg later{200, 190, 2.0f};
	EXPECT_TRUE(process(Mode::Stuck, later, stuck));
	EXPECT_FLOAT_EQ(later.value, 1.0f);
	EXPECT_EQ(later.timestamp, 200u);
	EXPECT_EQ(later.timestamp_sample, 190u);
}

TEST(FailureInjectionConfig, ProcessStuckWithoutSnapshotLeavesMessageUnchanged)
{
	Stuck<FakeMsg> stuck; // never recorded a good sample
	FakeMsg msg{200, 190, 2.0f};
	EXPECT_TRUE(process(Mode::Stuck, msg, stuck));
	EXPECT_FLOAT_EQ(msg.value, 2.0f);
	EXPECT_EQ(msg.timestamp, 200u);
	EXPECT_EQ(msg.timestamp_sample, 190u);
}

TEST(FailureInjectionConfig, ProcessOkRecordsLastGood)
{
	Stuck<FakeMsg> stuck;
	FakeMsg msg{100, 90, 5.0f};
	EXPECT_TRUE(process(Mode::Ok, msg, stuck));
	EXPECT_TRUE(stuck.valid);
	EXPECT_FLOAT_EQ(stuck.value.value, 5.0f);
	// Message itself is untouched.
	EXPECT_FLOAT_EQ(msg.value, 5.0f);
}

TEST(FailureInjectionConfig, ProcessStuckWithoutTimestampSampleKeepsLiveTimestamp)
{
	Stuck<FakeMsgNoSample> stuck;

	FakeMsgNoSample good{100, 1.0f};
	EXPECT_TRUE(process(Mode::Ok, good, stuck));
	ASSERT_TRUE(stuck.valid);

	// Same replay mechanics for messages without a timestamp_sample field.
	FakeMsgNoSample later{200, 2.0f};
	EXPECT_TRUE(process(Mode::Stuck, later, stuck));
	EXPECT_FLOAT_EQ(later.value, 1.0f);
	EXPECT_EQ(later.timestamp, 200u);
}

TEST(FailureInjectionConfig, ProcessMessageLessSuppressesOnlyOff)
{
	// Message-less overload for payload-less producers (e.g. a heartbeat flag).
	EXPECT_FALSE(process(Mode::Off));
	EXPECT_TRUE(process(Mode::Ok));
	EXPECT_TRUE(process(Mode::Stuck));

	Config config;
	config.set(make_config(GYRO, 0x2, OFF));
	// Convenience overload maps the 0-based uORB instance to the 1-based failure instance.
	EXPECT_FALSE(process(config, GYRO, 1));
	EXPECT_TRUE(process(config, GYRO, 0));
}

// ===========================================================================
// process_gnss()
// ===========================================================================

TEST(FailureInjectionConfig, ProcessGnssWrongSetsConfiguredFixType)
{
	// The test runner has no work queue for the autosave param_set would schedule.
	param_control_autosave(false);

	Config config;
	config.set(make_config(GPS, 0x1, WRONG)); // uORB instance 0 -> failure instance 1

	const int32_t fix_types[] = {
		sensor_gnss_s::FIX_TYPE_2D,
		sensor_gnss_s::FIX_TYPE_NONE,
		sensor_gnss_s::FIX_TYPE_RTK_FLOAT,
		sensor_gnss_s::FIX_TYPE_RTK_FIXED,
	};

	for (const int32_t expected : fix_types) {
		ASSERT_EQ(param_set(param_find("SYS_FAIL_GPS_WRG"), &expected), 0);

		Stuck<sensor_gnss_s> stuck;
		sensor_gnss_s gnss = clean_gnss();

		EXPECT_TRUE(process_gnss(config, 0, gnss, stuck));
		EXPECT_EQ(gnss.fix_type, (uint8_t)expected);
	}

	const int32_t default_fix_type = sensor_gnss_s::FIX_TYPE_2D;
	param_set(param_find("SYS_FAIL_GPS_WRG"), &default_fix_type);
}

TEST(FailureInjectionConfig, ProcessGnssWrongLeavesPositionUntouched)
{
	param_control_autosave(false);

	const int32_t fix_type = sensor_gnss_s::FIX_TYPE_2D;
	ASSERT_EQ(param_set(param_find("SYS_FAIL_GPS_WRG"), &fix_type), 0);

	Config config;
	config.set(make_config(GPS, 0x1, WRONG));

	Stuck<sensor_gnss_s> stuck;
	const sensor_gnss_s truth = clean_gnss();
	sensor_gnss_s gnss = truth;

	EXPECT_TRUE(process_gnss(config, 0, gnss, stuck));

	// Only the fix type changes: the reported solution stays coherent with the truth.
	EXPECT_EQ(gnss.fix_type, (uint8_t)sensor_gnss_s::FIX_TYPE_2D);
	EXPECT_DOUBLE_EQ(gnss.latitude, truth.latitude);
	EXPECT_DOUBLE_EQ(gnss.longitude, truth.longitude);
	EXPECT_DOUBLE_EQ(gnss.altitude_msl, truth.altitude_msl);
	EXPECT_DOUBLE_EQ(gnss.altitude_ellipsoid, truth.altitude_ellipsoid);
	EXPECT_FLOAT_EQ(gnss.vel_north, truth.vel_north);
	EXPECT_FLOAT_EQ(gnss.vel_east, truth.vel_east);
	EXPECT_FLOAT_EQ(gnss.vel_down, truth.vel_down);
	EXPECT_FLOAT_EQ(gnss.ground_speed, truth.ground_speed);
	EXPECT_FLOAT_EQ(gnss.eph, truth.eph);
	EXPECT_EQ(gnss.satellites_used, truth.satellites_used);
}

TEST(FailureInjectionConfig, ProcessGnssWrongLeavesUnselectedInstanceUntouched)
{
	param_control_autosave(false);

	const int32_t fix_type = sensor_gnss_s::FIX_TYPE_2D;
	ASSERT_EQ(param_set(param_find("SYS_FAIL_GPS_WRG"), &fix_type), 0);

	Config config;
	config.set(make_config(GPS, 0x2, WRONG)); // failure instance 2 -> uORB instance 1

	Stuck<sensor_gnss_s> stuck;
	sensor_gnss_s gnss = clean_gnss();

	EXPECT_TRUE(process_gnss(config, 0, gnss, stuck));
	EXPECT_EQ(gnss.fix_type, (uint8_t)sensor_gnss_s::FIX_TYPE_3D);

	// The addressed instance is degraded.
	Stuck<sensor_gnss_s> stuck_1;
	sensor_gnss_s gnss_1 = clean_gnss();

	EXPECT_TRUE(process_gnss(config, 1, gnss_1, stuck_1));
	EXPECT_EQ(gnss_1.fix_type, (uint8_t)sensor_gnss_s::FIX_TYPE_2D);
}

TEST(FailureInjectionConfig, ProcessGnssOffSuppressesPublication)
{
	Config config;
	config.set(make_config(GPS, 0x1, OFF));

	Stuck<sensor_gnss_s> stuck;
	sensor_gnss_s gnss = clean_gnss();

	EXPECT_FALSE(process_gnss(config, 0, gnss, stuck));
	// Off suppresses instead of mutating.
	EXPECT_EQ(gnss.fix_type, (uint8_t)sensor_gnss_s::FIX_TYPE_3D);
}

TEST(FailureInjectionConfig, ProcessGnssStuckReplaysLastGoodSample)
{
	Config config;
	Stuck<sensor_gnss_s> stuck;

	// A healthy cycle records the last good sample.
	sensor_gnss_s good = clean_gnss();
	EXPECT_TRUE(process_gnss(config, 0, good, stuck));

	config.set(make_config(GPS, 0x1, STUCK));

	sensor_gnss_s moved = clean_gnss();
	moved.timestamp = 2000;
	moved.timestamp_sample = 1900;
	moved.latitude = 48.0;
	moved.longitude = 9.0;

	EXPECT_TRUE(process_gnss(config, 0, moved, stuck));

	// The frozen position comes back, with the live timestamps.
	EXPECT_DOUBLE_EQ(moved.latitude, good.latitude);
	EXPECT_DOUBLE_EQ(moved.longitude, good.longitude);
	EXPECT_EQ(moved.timestamp, 2000u);
	EXPECT_EQ(moved.timestamp_sample, 1900u);
}

TEST(FailureInjectionConfig, ProcessGnssRecoveryUsesLiveSample)
{
	Config config;
	Stuck<sensor_gnss_s> stuck;

	sensor_gnss_s initial = clean_gnss();
	EXPECT_TRUE(process_gnss(config, 0, initial, stuck));

	config.set(make_config(GPS, 0x1, STUCK));
	sensor_gnss_s frozen = clean_gnss();
	frozen.latitude = 48.0;
	EXPECT_TRUE(process_gnss(config, 0, frozen, stuck));
	EXPECT_DOUBLE_EQ(frozen.latitude, initial.latitude);

	config.set(make_config(GPS, 0x1, OFF));
	sensor_gnss_s suppressed = clean_gnss();
	EXPECT_FALSE(process_gnss(config, 0, suppressed, stuck));

	config.set(failure_injection_s{});
	sensor_gnss_s recovered = clean_gnss();
	recovered.latitude = 48.0;
	EXPECT_TRUE(process_gnss(config, 0, recovered, stuck));
	EXPECT_DOUBLE_EQ(recovered.latitude, 48.0);
}

// ===========================================================================
// process_airspeed(): Off / Stuck / Wrong (pitot blockage ramp)
// ===========================================================================

namespace
{

differential_pressure_s make_differential_pressure(uint64_t timestamp, float differential_pressure_pa)
{
	differential_pressure_s differential_pressure{};
	differential_pressure.timestamp = timestamp;
	differential_pressure.timestamp_sample = timestamp;
	differential_pressure.differential_pressure_pa = differential_pressure_pa;
	return differential_pressure;
}

} // namespace

TEST(FailureInjectionConfig, ProcessAirspeedWrongRampsDownToBlockageFloor)
{
	Config config;
	config.set(make_config(AIRSPEED, 0x1, WRONG));

	AirspeedState state;
	const uint64_t onset = 1'000'000;

	// The ramp starts at the first Wrong sample: no blockage yet.
	differential_pressure_s differential_pressure = make_differential_pressure(onset, 100.f);
	EXPECT_TRUE(process_airspeed(config, 0, differential_pressure, state));
	EXPECT_FLOAT_EQ(differential_pressure.differential_pressure_pa, 100.f);

	// Halfway through the 30 s ramp the pressure is linearly scaled.
	differential_pressure = make_differential_pressure(onset + 15'000'000, 100.f);
	EXPECT_TRUE(process_airspeed(config, 0, differential_pressure, state));
	EXPECT_NEAR(differential_pressure.differential_pressure_pa, 50.f, 1e-3f);

	// Past the ramp it holds at 30 % of the true value (70 % blockage).
	differential_pressure = make_differential_pressure(onset + 60'000'000, 100.f);
	EXPECT_TRUE(process_airspeed(config, 0, differential_pressure, state));
	EXPECT_NEAR(differential_pressure.differential_pressure_pa, 30.f, 1e-3f);
}

TEST(FailureInjectionConfig, ProcessAirspeedClearingWrongRestartsRamp)
{
	Config config;
	config.set(make_config(AIRSPEED, 0x1, WRONG));

	AirspeedState state;
	differential_pressure_s differential_pressure = make_differential_pressure(1'000'000, 100.f);
	EXPECT_TRUE(process_airspeed(config, 0, differential_pressure, state));

	config.set(failure_injection_s{});
	differential_pressure = make_differential_pressure(61'000'000, 100.f);
	EXPECT_TRUE(process_airspeed(config, 0, differential_pressure, state));
	EXPECT_FLOAT_EQ(differential_pressure.differential_pressure_pa, 100.f);

	// A new Wrong starts a fresh ramp from no blockage.
	config.set(make_config(AIRSPEED, 0x1, WRONG));
	differential_pressure = make_differential_pressure(62'000'000, 100.f);
	EXPECT_TRUE(process_airspeed(config, 0, differential_pressure, state));
	EXPECT_FLOAT_EQ(differential_pressure.differential_pressure_pa, 100.f);
}

TEST(FailureInjectionConfig, ProcessAirspeedWrongLeavesUnselectedInstanceUntouched)
{
	Config config;
	config.set(make_config(AIRSPEED, 0x2, WRONG)); // failure instance 2 -> uORB instance 1

	AirspeedState state;
	differential_pressure_s differential_pressure = make_differential_pressure(1'000'000, 100.f);
	EXPECT_TRUE(process_airspeed(config, 0, differential_pressure, state));

	differential_pressure = make_differential_pressure(61'000'000, 100.f);
	EXPECT_TRUE(process_airspeed(config, 0, differential_pressure, state));
	EXPECT_FLOAT_EQ(differential_pressure.differential_pressure_pa, 100.f);
}

TEST(FailureInjectionConfig, ProcessAirspeedOffSuppressesPublication)
{
	Config config;
	config.set(make_config(AIRSPEED, 0x1, OFF));

	AirspeedState state;
	differential_pressure_s differential_pressure = make_differential_pressure(1'000'000, 100.f);

	EXPECT_FALSE(process_airspeed(config, 0, differential_pressure, state));
	EXPECT_FLOAT_EQ(differential_pressure.differential_pressure_pa, 100.f);
}

TEST(FailureInjectionConfig, ProcessAirspeedStuckReplaysLastGoodSample)
{
	Config config;
	AirspeedState state;

	differential_pressure_s good = make_differential_pressure(1'000'000, 100.f);
	EXPECT_TRUE(process_airspeed(config, 0, good, state));

	config.set(make_config(AIRSPEED, 0x1, STUCK));

	differential_pressure_s moved = make_differential_pressure(2'000'000, 250.f);
	EXPECT_TRUE(process_airspeed(config, 0, moved, state));
	EXPECT_FLOAT_EQ(moved.differential_pressure_pa, 100.f);
	EXPECT_EQ(moved.timestamp, 2'000'000u);
	EXPECT_EQ(moved.timestamp_sample, 2'000'000u);
}

// ===========================================================================
// process_esc(): ESC Off / Wrong on the multi-instance esc_status
// ===========================================================================

namespace
{

esc_status_s make_esc_status(uint8_t num_motors)
{
	esc_status_s status{};
	status.esc_count = num_motors;
	status.esc_online_flags = (1u << num_motors) - 1; // all online

	for (uint8_t i = 0; i < num_motors; i++) {
		status.esc[i].actuator_function = esc_report_s::ACTUATOR_FUNCTION_MOTOR1 + i;
		status.esc[i].timestamp = 1000;
		status.esc[i].esc_voltage = 16.f;
		status.esc[i].esc_current = 5.f;
		status.esc[i].esc_rpm = 4000;
	}

	return status;
}

} // namespace

TEST(FailureInjectionConfig, ProcessEscOffReportsOffline)
{
	Config config;
	config.set(make_config(ESC, 0x1, OFF)); // ESC 1

	esc_status_s status = make_esc_status(4);
	status = process_esc(config, status);

	EXPECT_EQ(status.esc_online_flags & 0x1u, 0u);   // motor 1 reported offline
	EXPECT_EQ(status.esc_online_flags & 0xEu, 0xEu); // motors 2-4 untouched
}

TEST(FailureInjectionConfig, ProcessEscMapsByActuatorFunction)
{
	// Motor 3 sits on ESC slot 0; failing motor 3 must take slot 0 offline.
	Config config;
	config.set(make_config(ESC, 0x4, OFF)); // ESC 3 -> instance bit (3 - 1)

	esc_status_s status{};
	status.esc_count = 1;
	status.esc_online_flags = 0x1;
	status.esc[0].actuator_function = esc_report_s::ACTUATOR_FUNCTION_MOTOR1 + 2; // Motor 3

	status = process_esc(config, status);

	EXPECT_EQ(status.esc_online_flags & 0x1u, 0u);
}

TEST(FailureInjectionConfig, ProcessEscReachesEntriesAboveTheCount)
{
	// 4 ESCs on outputs 5-8, driving motors 1-4
	Config config;
	config.set(make_config(ESC, 0x8, OFF)); // ESC 4

	esc_status_s status{};
	status.esc_count = 4;
	status.esc_online_flags = 0xF0;
	status.esc_armed_flags = 0xF0;

	for (uint8_t i = 0; i < 4; i++) {
		status.esc[4 + i].actuator_function = esc_report_s::ACTUATOR_FUNCTION_MOTOR1 + i;
	}

	status = process_esc(config, status);

	EXPECT_EQ(status.esc_online_flags, 0x70u);
	EXPECT_EQ(status.esc_armed_flags, 0x70u);
}

TEST(FailureInjectionConfig, ProcessEscWrongScalesTelemetryButStaysOnline)
{
	Config config;
	config.set(make_config(ESC, 0x1, WRONG)); // ESC 1

	esc_status_s status = make_esc_status(4);
	status = process_esc(config, status);

	EXPECT_EQ(status.esc_online_flags & 0xFu, 0xFu);  // all still online
	EXPECT_FLOAT_EQ(status.esc[0].esc_voltage, 1.6f); // 16 * 0.1
	EXPECT_FLOAT_EQ(status.esc[0].esc_current, 0.5f); // 5 * 0.1
	EXPECT_EQ(status.esc[0].esc_rpm, 40000);          // 4000 * 10
	EXPECT_FLOAT_EQ(status.esc[1].esc_voltage, 16.f); // other ESCs untouched
}

// ===========================================================================
// Traffic avoidance (ADS-B): OFF-only, message-less consumers
// ===========================================================================

TEST(FailureInjectionConfig, TrafficOffSuppressesAtBothConsumers)
{
	Config config;
	config.set(make_config(TRAFFIC, 0xFFFF, OFF));

	// Both consumers (MavlinkReceiver ADS-B ingestion, DetectAndAvoid queue drain)
	// and the ADS-B/FLARM heartbeat check call the message-less overload with
	// uORB instance 0, which maps to failure instance 1.
	EXPECT_FALSE(process(config, TRAFFIC, 0));
	EXPECT_EQ(config.mode(TRAFFIC, 1), Mode::Off);
}

TEST(FailureInjectionConfig, TrafficOkLetsReportsThrough)
{
	Config config;
	EXPECT_TRUE(process(config, TRAFFIC, 0));

	config.set(make_config(TRAFFIC, 0xFFFF, OK));
	EXPECT_TRUE(process(config, TRAFFIC, 0));
	EXPECT_EQ(config.mode(TRAFFIC, 1), Mode::Ok);
}

TEST(FailureInjectionConfig, TrafficOffLeavesOtherUnitsUntouched)
{
	Config config;
	config.set(make_config(TRAFFIC, 0xFFFF, OFF));

	EXPECT_EQ(config.mode(GYRO, 1), Mode::Ok);
	EXPECT_TRUE(process(config, GYRO, 0));
}

// ===========================================================================
// process_battery(): SYS_FAIL_BAT_LVL severity mapping
// ===========================================================================

TEST(FailureInjectionConfig, ProcessBatteryWrongMapsSeverityToWarning)
{
	// The test runner has no work queue for the autosave param_set would schedule.
	param_control_autosave(false);

	Config config;
	config.set(make_config(BATTERY, 0x1, WRONG));

	const struct {
		int32_t level;
		uint8_t expected_warning;
		const char *threshold_param;
	} cases[] = {
		{1, battery_status_s::WARNING_LOW, "BAT_LOW_THR"},
		{2, battery_status_s::WARNING_CRITICAL, "BAT_CRIT_THR"},
		{3, battery_status_s::WARNING_EMERGENCY, "BAT_EMERGEN_THR"},
		{99, battery_status_s::WARNING_CRITICAL, "BAT_CRIT_THR"}, // out of range falls back to the default
	};

	for (const auto &c : cases) {
		ASSERT_EQ(param_set(param_find("SYS_FAIL_BAT_LVL"), &c.level), 0);

		float threshold{};
		ASSERT_EQ(param_get(param_find(c.threshold_param), &threshold), 0);

		battery_status_s status{};
		status.remaining = 0.8f;
		status.warning = battery_status_s::WARNING_NONE;

		EXPECT_TRUE(process_battery(config, 1, status));
		EXPECT_EQ(status.warning, c.expected_warning);
		EXPECT_FLOAT_EQ(status.remaining, (threshold > 0.01f) ? (threshold - 0.01f) : 0.f);
		EXPECT_LT(status.remaining, threshold);
	}

	const int32_t default_level = battery_status_s::WARNING_CRITICAL;
	param_set(param_find("SYS_FAIL_BAT_LVL"), &default_level);
}

TEST(FailureInjectionConfig, ProcessBatteryOffSuppressesPublication)
{
	Config config;
	config.set(make_config(BATTERY, 0x1, OFF));

	battery_status_s status{};
	status.remaining = 0.8f;
	status.warning = battery_status_s::WARNING_NONE;

	EXPECT_FALSE(process_battery(config, 1, status));
	// Off suppresses instead of mutating.
	EXPECT_FLOAT_EQ(status.remaining, 0.8f);
	EXPECT_EQ(status.warning, battery_status_s::WARNING_NONE);
}

TEST(FailureInjectionConfig, ProcessBatteryLeavesUnselectedInstanceUntouched)
{
	Config config;
	config.set(make_config(BATTERY, 0x2, WRONG)); // instance 2 only

	battery_status_s status{};
	status.remaining = 0.8f;
	status.warning = battery_status_s::WARNING_NONE;

	EXPECT_TRUE(process_battery(config, 1, status));
	EXPECT_FLOAT_EQ(status.remaining, 0.8f);
	EXPECT_EQ(status.warning, battery_status_s::WARNING_NONE);
}

// ===========================================================================
// process_motor(): motor off -> detected failure_mask, motor wrong -> undetected stop_mask
// ===========================================================================

TEST(FailureInjectionConfig, ProcessMotorOffYieldsDetectedFailureMask)
{
	Config config;
	config.set(make_config(MOTOR, 0x5, OFF)); // motors 1 and 3

	const MotorFailureMasks masks = process_motor(config);
	EXPECT_EQ(masks.failure_mask, 0x5u);
	EXPECT_EQ(masks.stop_mask, 0u);
}

TEST(FailureInjectionConfig, ProcessMotorWrongYieldsUndetectedStopMask)
{
	Config config;
	config.set(make_config(MOTOR, 0x5, WRONG)); // motors 1 and 3

	const MotorFailureMasks masks = process_motor(config);
	EXPECT_EQ(masks.stop_mask, 0x5u);
	EXPECT_EQ(masks.failure_mask, 0u);
}

TEST(FailureInjectionConfig, ProcessMotorMixedOffAndWrongSplitsMasks)
{
	failure_injection_s cfg{};
	cfg.count = 2;
	cfg.unit[0] = MOTOR;
	cfg.instance_mask[0] = 0x1; // motor 1 detected
	cfg.failure_type[0] = OFF;
	cfg.unit[1] = MOTOR;
	cfg.instance_mask[1] = 0x2; // motor 2 undetected
	cfg.failure_type[1] = WRONG;

	Config config;
	config.set(cfg);

	const MotorFailureMasks masks = process_motor(config);
	EXPECT_EQ(masks.failure_mask, 0x1u);
	EXPECT_EQ(masks.stop_mask, 0x2u);
}

TEST(FailureInjectionConfig, ProcessMotorNoFailureYieldsEmptyMasks)
{
	Config config;

	const MotorFailureMasks masks = process_motor(config);
	EXPECT_EQ(masks.failure_mask, 0u);
	EXPECT_EQ(masks.stop_mask, 0u);
}

TEST(FailureInjectionConfig, ProcessMotorIgnoresOtherUnitsAndTypes)
{
	Config config;
	config.set(make_config(ESC, 0x1, OFF)); // ESC unit, not MOTOR
	EXPECT_EQ(process_motor(config).failure_mask, 0u);
	EXPECT_EQ(process_motor(config).stop_mask, 0u);

	config.set(make_config(MOTOR, 0x1, STUCK)); // unsupported type for motors
	EXPECT_EQ(process_motor(config).failure_mask, 0u);
	EXPECT_EQ(process_motor(config).stop_mask, 0u);

	config.set(make_config(MOTOR, 0xFFFF, OFF)); // all instances
	EXPECT_EQ(process_motor(config).failure_mask, 0xFFFu); // clamped to CONNECTED_ESC_MAX (12)
}
