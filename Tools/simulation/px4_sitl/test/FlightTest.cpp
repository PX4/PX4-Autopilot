/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file FlightTest.cpp
 *
 * What programs of simulators rely on, with a real px4.
 */

#include "flight.hpp"

#include <random>

#if defined(PX4_IS_LIBRARY)
#include <signal.h>
#endif

using namespace px4_sitl;

namespace
{

std::string to_ms(std::chrono::steady_clock::duration time) { return std::to_string(std::chrono::duration<double, std::milli> {time} .count()) + " ms"; }

} // namespace

TEST_F(SimulationPrograms, StillFindTheTopicsAndFieldsThatTheyUse)
{
	// GIVEN: a program that uses all of messages.hpp and pilot.hpp but for the raw samples of an IMU, which are in place of others
	(void)vehicle.writer<SensorAccel>();
	(void)vehicle.writer<SensorGyro>();
	(void)vehicle.writer<SensorMag>();
	(void)vehicle.writer<SensorBaro>();
	(void)vehicle.writer<SensorGnss>();
	(void)vehicle.writer<DifferentialPressure>();
	(void)vehicle.writer<DistanceSensor>();
	(void)vehicle.writer<VehicleOdometry>();
	(void)vehicle.writer<ManualControl>();
	(void)vehicle.writer<VehicleAttitude>("vehicle_attitude_groundtruth");
	(void)vehicle.writer<VehicleAngularVelocity>("vehicle_angular_velocity_groundtruth");
	(void)vehicle.writer<VehicleLocalPosition>("vehicle_local_position_groundtruth");
	(void)vehicle.writer<VehicleGlobalPosition>("vehicle_global_position_groundtruth");
	(void)vehicle.writer<VehicleCommand>();
	(void)vehicle.reader<ActuatorOutputs>();
	(void)vehicle.reader<VehicleStatus>();
	(void)vehicle.reader<VehicleAttitude>();
	(void)vehicle.reader<VehicleAngularVelocity>();
	(void)vehicle.reader<VehicleLocalPosition>();
	(void)vehicle.reader<VehicleGlobalPosition>();
	(void)vehicle.reader<VehicleLandDetected>();
	(void)vehicle.reader<VtolVehicleStatus>();
	(void)vehicle.reader<LogMessage>();
	(void)vehicle.reader<VehicleCommandAck>();
	(void)vehicle.reader<HealthReport>();

	// WHEN: it starts the PX4 of this commit
	const Result result = vehicle.start(options);

	// THEN: that has every topic and field
	EXPECT_EQ(result, Result::Ok) << what_breaks(result);
}

TEST_F(SimulationPrograms, StillFindTheRawSamplesOfAnImu)
{
	// GIVEN: a program with an IMU that is faster than its steps
	(void)vehicle.writer<SensorAccelFifo>();
	(void)vehicle.writer<SensorGyroFifo>();

	// WHEN: it starts the PX4 of this commit
	const Result result = vehicle.start(options);

	// THEN: that has every topic and field
	EXPECT_EQ(result, Result::Ok) << what_breaks(result);
}

namespace
{

/** As PX4 v1.17 has it */
struct SensorGps {
	uint64_t timestamp{};
	double latitude_deg{};

	static constexpr char topic[] = "sensor_gps";
	static constexpr Access access = Access::WriteInstance;
	static constexpr char fields[] = "uint64_t timestamp;double latitude_deg;";
};

struct WrongStatus {
	uint64_t timestamp{};
	uint32_t failsafes{};
	uint8_t _padding0[4] {};

	static constexpr char topic[] = "vehicle_status";
	static constexpr char fields[] = "uint64_t timestamp;uint32_t failsafes;uint8_t[4] _padding0;";
};

} // namespace

TEST_F(SimulationPrograms, AreToldWhatThisPx4DoesNotHave)
{
	// GIVEN: a program for another version of PX4, which has one sensor of a kind more than PX4 has room for
	(void)vehicle.writer<SensorGps>();
	(void)vehicle.reader<WrongStatus>();

	for (int instance = 0; instance <= 10; instance++) { (void)vehicle.writer<DistanceSensor>(DistanceSensor::topic, instance); }

	// WHEN: it starts this one
	const Result result = vehicle.start(options);

	// THEN: it learns every name, and PX4 does not fly without a position
	const std::string problem = vehicle.problem();
	EXPECT_EQ(result, Result::Refused);
	EXPECT_NE(problem.find("vehicle_status: PX4 " + std::string{vehicle.px4_version()} + " has no field failsafes"),
		  std::string::npos) << problem;
	EXPECT_NE(problem.find("sensor_gps: PX4 " + std::string{vehicle.px4_version()} + " has no such topic"), std::string::npos) << problem;
	EXPECT_NE(problem.find("distance_sensor: PX4 " + std::string{vehicle.px4_version()} + " has no instance left"),
		  std::string::npos) << problem;
}

TEST_F(SimulationPrograms, FlyInAFolderWithAnyName)
{
	// GIVEN: a folder with a space and letters of three alphabets, that has nothing in it
	// WHEN: a vehicle flies there and the program stops PX4
	fly();
	vehicle.stop();

	// THEN: the log of the flight is there, up to its end
	EXPECT_TRUE(std::filesystem::exists(folder / "fs" / "log"));
#if defined(PX4_IS_LIBRARY)
	return; // what PX4 says is in the output of this program
#endif
	const std::vector<std::string> lines = log_in(folder);
	EXPECT_TRUE(std::any_of(lines.begin(), lines.end(), [](const std::string & line) { return line.find("closed logfile") != std::string::npos; }));
}

/** @return whether nobody has a port of px4-rc.mavlink any more. On a busy computer a thread of PX4 inside of a program needs a moment */
static bool closes_its_ports(int instance)
{
	const std::vector<int> ports{18570, 14580, 14280, 13030};
	const auto is_closed = [instance](int port) { return is_free(static_cast<uint16_t>(port + instance), true); };
	const Deadline end = std::chrono::steady_clock::now() + std::chrono::seconds{1};

	while (!std::all_of(ports.begin(), ports.end(), is_closed)) {
		if (std::chrono::steady_clock::now() > end) { return false; }

		std::this_thread::sleep_for(std::chrono::milliseconds{1});
	}

	return true;
}

TEST_F(SimulationPrograms, HaveThePortsBackWhenTheyStopPx4)
{
	// GIVEN: a flight that a ground station can join
	options.ports = Ports::Localhost;
	options.instance = 246;
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	ASSERT_EQ(vehicle.step(4000), Result::Ok) << vehicle.problem();
	ASSERT_TRUE(opens_its_ports());

	// WHEN: the program ends it
	vehicle.stop();

	// THEN: nobody listens there any more
	EXPECT_TRUE(closes_its_ports(options.instance));
	EXPECT_STREQ(vehicle.problem(), "PX4 has been stopped");
}

TEST_F(SimulationPrograms, HaveThePortsBackWhenSomebodyShutsPx4Down)
{
	// GIVEN: a flight that a ground station can join
	auto commands = vehicle.writer<VehicleCommand>();
	options.ports = Ports::Localhost;
	options.instance = 247;
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	ASSERT_EQ(vehicle.step(4000), Result::Ok) << vehicle.problem();
	ASSERT_TRUE(opens_its_ports());

	// WHEN: PX4 gets the command to shut down
	VehicleCommand shut_down;
	shut_down.command = 246;
	shut_down.param1 = 2.f;
	commands.write(shut_down);
	Result result = Result::Ok;

	for (uint64_t time = 8000; result == Result::Ok && time < 10000000; time += 4000) {
		result = vehicle.step(time);
		std::this_thread::sleep_for(std::chrono::milliseconds{1}); // without an IMU a step does not wait for commander, who shuts PX4 down
	}

	// THEN: the program learns that, and nobody listens there any more
	EXPECT_EQ(result, Result::Ended) << vehicle.problem();
	EXPECT_TRUE(closes_its_ports(options.instance));
}

#if defined(PX4_IS_LIBRARY)

/** @return the socket of PX4's client for ROS 2, as soon as its thread has opened it. No other one in this program has a partner */
static int connection_of_px4()
{
	for (int descriptor = 3; ; descriptor = (descriptor + 1) % 256) {
		sockaddr_in partner {};
		socklen_t size = sizeof(partner);

		if (getpeername(descriptor, reinterpret_cast<sockaddr *>(&partner), &size) == 0 && partner.sin_family == AF_INET) { return descriptor; }
	}
}

TEST_F(SimulationPrograms, LiveOnWhenAConnectionOfPx4Breaks)
{
	// GIVEN: a program that does not expect SIGPIPE, which ends all of it on macOS and iOS and not only the thread of PX4
	signal(SIGPIPE, SIG_DFL); // whoever has started the test can ignore it, as GitHub's runner does, and that is inherited
	options.ports = Ports::Localhost;
	options.instance = 248;
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();

	// WHEN: a connection breaks, on which PX4 sends once in each second of its time
	shutdown(connection_of_px4(), SHUT_RDWR);
	const Deadline end = std::chrono::steady_clock::now() + std::chrono::seconds{1}; // for the thread that sends

	// THEN: the flight goes on
	for (uint64_t time = 4000; std::chrono::steady_clock::now() < end; time += 4000) {
		ASSERT_EQ(vehicle.step(time), Result::Ok) << vehicle.problem();
	}
}

TEST_F(SimulationPrograms, LiveOnWhenAPipeOfPx4Breaks)
{
	// GIVEN: the same program with a startup script of its own, in which a command writes more than anybody reads
	signal(SIGPIPE, SIG_DFL);
	std::filesystem::create_directories(folder / "own" / "init.d-posix");
	std::ofstream{folder / "own" / "init.d-posix" / "rcS"}
			<< "px4-simulator_link start\npx4-param show -a | true\npx4-simulator_link boot_complete\n";
	options.etc = text_of(folder / "own");

	// WHEN: PX4 boots with it
	const Result result = vehicle.start(options);

	// THEN: the flight begins
	EXPECT_EQ(result, Result::Ok) << vehicle.problem();
	EXPECT_EQ(vehicle.step(4000), Result::Ok) << vehicle.problem();
}

#endif

TEST_F(SimulationPrograms, SeeNoTimeOfZeroInTheBoot)
{
	// GIVEN: a program that reads what commander says
	auto status = vehicle.reader<VehicleStatus>();

	// WHEN: PX4 has booted and waits for the first step
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	std::vector<uint64_t> times;

	for (const VehicleStatus &sample : status) { times.push_back(sample.timestamp); }

	// THEN: its clock has stood at 1 us. PX4 takes 0 for "never", and would not fly a mission that lies in the folder
	EXPECT_FALSE(times.empty());
	EXPECT_EQ(times, std::vector<uint64_t>(times.size(), 1));
}

TEST_F(SimulationPrograms, LeaveSensorsToPx4)
{
	// GIVEN: a program that has an accelerometer, a gyro and the true state of its vehicle, which only goes up and down
	auto accel = vehicle.writer<SensorAccel>();
	auto gyro = vehicle.writer<SensorGyro>();
	auto attitude = vehicle.writer<VehicleAttitude>("vehicle_attitude_groundtruth");
	auto position = vehicle.writer<VehicleLocalPosition>("vehicle_local_position_groundtruth");
	auto global_position = vehicle.writer<VehicleGlobalPosition>("vehicle_global_position_groundtruth");
	auto outputs = vehicle.reader<ActuatorOutputs>();
	Pilot pilot{vehicle};
	options.sensors_from_ground_truth = true;
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	std::minstd_rand random;
	std::normal_distribution<float> noise{0.f, .02f};
	float height = 0.f, speed = 0.f, highest = 0.f;
	bool has_landed = false;

	for (uint64_t time = 4000; !has_landed && time < 60000000; time += 4000) {
		const auto &output = outputs.latest().output;
		const float lift = 4.9f * (output[0] + output[1] + output[2] + output[3]); // [m/s^2] half throttle carries it
		const bool is_on_ground = height <= 0.f && lift < 9.8f;
		speed = is_on_ground ? 0.f : speed + (lift - 9.8f) * .004f;
		height = std::max(height + speed * .004f, 0.f);
		highest = std::max(highest, height);

		// WHEN: it writes them and steps
		accel.write({0, noise(random), noise(random), noise(random) - (is_on_ground ? 9.8f : lift)});
		gyro.write({0, .1f * noise(random), .1f * noise(random), .1f * noise(random)});
		attitude.write({0, {1.f, 0.f, 0.f, 0.f}});
		VehicleLocalPosition local;
		local.ref_lat = 47.397742;
		local.ref_lon = 8.545594;
		local.ref_alt = 488.f;
		local.z = -height;
		local.vz = -speed;
		local.xy_valid = local.z_valid = local.v_xy_valid = local.v_z_valid = local.xy_global = local.z_global = true;
		position.write(local);
		global_position.write({0, local.ref_lat, local.ref_lon, local.ref_alt + height, 0.f, 0.f, {}});
		ASSERT_EQ(vehicle.step(time), Result::Ok) << vehicle.problem();
		has_landed = pilot.fly(10000000);
	}

	// THEN: PX4 makes magnetometer, barometer and GNSS, and has all that it needs to take off and land
	EXPECT_TRUE(has_landed);
	EXPECT_GT(highest, 2.f);
}

TEST_F(SimulationPrograms, LearnWhyTheirVehicleStaysOnTheGround)
{
	// GIVEN: a program that has forgotten the barometer
	auto accel = vehicle.writer<SensorAccel>();
	auto gyro = vehicle.writer<SensorGyro>();
	auto mag = vehicle.writer<SensorMag>();
	auto gnss = vehicle.writer<SensorGnss>();
	auto status = vehicle.reader<VehicleStatus>();
	Pilot pilot{vehicle};
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	std::minstd_rand random;
	std::normal_distribution<float> noise{0.f, .01f};

	// WHEN: its vehicle stands there for 20 seconds
	for (uint64_t time = 4000; time < 20000000; time += 4000) {
		accel.write({0, noise(random), noise(random), noise(random) - 9.8f});
		gyro.write({0, noise(random), noise(random), noise(random)});

		if (time % 20000 == 0) { mag.write({0, .215f + .1f * noise(random), .008f + .1f * noise(random), .427f + .1f * noise(random)}); }

		if (time % 100000 == 0) { gnss.write({0, 47.397742, 8.545594, 488., 488.}); }

		ASSERT_EQ(vehicle.step(time), Result::Ok) << vehicle.problem();
	}

	testing::internal::CaptureStdout();
	pilot.print_why_it_stays_on_the_ground();

	// THEN: PX4 is not ready, and says what it lacks
	EXPECT_FALSE(status.latest().pre_flight_checks_pass);
	EXPECT_NE(testing::internal::GetCapturedStdout().find("PX4 lacks: barometer"), std::string::npos);
}

TEST_F(SimulationPrograms, AreToldThatAFrameHasTooManySamples)
{
	// GIVEN: a game with 60 frames a second and an IMU with 250 samples a second
	auto accel = vehicle.writer<SensorAccel>();
	auto gyro = vehicle.writer<SensorGyro>();
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();

	// WHEN: it hands over all samples of a frame at once
	for (uint64_t time = 4000; time <= 16000; time += 4000) {
		SensorAccel accel_sample;
		SensorGyro gyro_sample;
		accel_sample.timestamp_sample = gyro_sample.timestamp_sample = time;
		accel.write(accel_sample);
		gyro.write(gyro_sample);
	}

	const Result result = vehicle.step(16000);

	// THEN: PX4 refuses that and says what to do. It would integrate only a part of the rotation
	EXPECT_EQ(result, Result::Refused);
	EXPECT_NE(std::string{vehicle.problem()} .find("use one sensor_gyro_fifo or set IMU_INTEG_RATE to 62"),
		  std::string::npos) << vehicle.problem();

	// WHEN: it steps for each sample
	// THEN: that is fine
	for (uint64_t time = 4000; time <= 16000; time += 4000) {
		accel.write({});
		gyro.write({});
		EXPECT_EQ(vehicle.step(time), Result::Ok) << vehicle.problem();
	}
}

TEST_F(SimulationPrograms, GetOneAnswerForEachStep)
{
	// GIVEN: a vehicle whose outputs the program reads
	Quadrotor quadrotor{vehicle};
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();
	const auto begin = std::chrono::steady_clock::now();

	// WHEN: it makes 10,000 steps, a tenth of them without samples
	for (uint64_t step = 1; step <= 10000; step++) {
		if (step % 10 != 0) { quadrotor.step(); }

		ASSERT_EQ(vehicle.step(step * Quadrotor::STEP_US), Result::Ok) << vehicle.problem();

		// THEN: each one ends at its own time
		ASSERT_EQ(vehicle.time_us(), step * Quadrotor::STEP_US);
	}

	RecordProperty("step", to_ms((std::chrono::steady_clock::now() - begin) / 10000));
}

TEST_F(SimulationPrograms, StartAgainAtOnce)
{
#if defined(PX4_IS_LIBRARY)
	GTEST_SKIP() << "PX4 starts only once inside of a program";
#endif
	// GIVEN: a program that makes many short flights in one folder
	std::vector<std::chrono::steady_clock::duration> times;

	for (int flight = 0; flight < 40; flight++) {
		// WHEN: it starts the next one as soon as the one before has ended
		const auto begin = std::chrono::steady_clock::now();
		ASSERT_EQ(vehicle.start(options), Result::Ok) << "flight " << flight << ": " << vehicle.problem();
		times.push_back(std::chrono::steady_clock::now() - begin);

		// THEN: it begins at time 0
		ASSERT_EQ(vehicle.step(4000), Result::Ok) << vehicle.problem();
		vehicle.stop();
	}

	std::nth_element(times.begin(), times.begin() + 20, times.end());
	RecordProperty("start", to_ms(times[20]));
}

TEST_F(SimulationPrograms, LeaveTheAirspeedToPx4IfTheyAskForIt)
{
	// GIVEN: a program that has the true state of a plane and no airspeed sensor, which not every vehicle has
	auto attitude = vehicle.writer<VehicleAttitude>("vehicle_attitude_groundtruth");
	auto position = vehicle.writer<VehicleLocalPosition>("vehicle_local_position_groundtruth");
	auto global_position = vehicle.writer<VehicleGlobalPosition>("vehicle_global_position_groundtruth");
	const auto airspeed = vehicle.reader<DifferentialPressure>();
	options.sensors_from_ground_truth = true;
	options.repeatable = true; // without an IMU a step would not wait for the sensor, which a timer of PX4 starts
	options.environment = {"PX4_PARAM_SENS_EN_ARSPDSIM=1"};
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();

	// WHEN: the plane flies north at 20 m/s
	for (uint64_t time = 4000; time <= 1000000; time += 4000) {
		attitude.write({0, {1.f, 0.f, 0.f, 0.f}});
		VehicleLocalPosition local;
		local.vx = 20.f;
		position.write(local);
		global_position.write({0, 47.397742, 8.545594, 488.f, 0.f, 0.f, {}});
		ASSERT_EQ(vehicle.step(time), Result::Ok) << vehicle.problem();
	}

	// THEN: PX4 makes the pressure that belongs to it, 0.5 * 1.17 kg/m^3 * (20 m/s)^2
	EXPECT_NEAR(airspeed.latest().differential_pressure_pa, 234.f, 20.f);
}

TEST_F(SimulationPrograms, AreOnlyTheClockForSih)
{
	// GIVEN: a program without a vehicle of its own. PX4's simulator SIH is the vehicle, and makes the sensors
	options.airframe = "sihsim_quadx";
	const auto accel = vehicle.reader<SensorAccel>();
	ASSERT_EQ(vehicle.start(options), Result::Ok) << vehicle.problem();

	for (uint64_t time = 4000; time <= 2000000; time += 4000) {
		// WHEN: it moves the time
		ASSERT_EQ(vehicle.step(time), Result::Ok) << vehicle.problem();

		// THEN: SIH has worked in this step, and has not moved the time itself
		ASSERT_EQ(accel.latest().timestamp_sample, time);
	}
}
