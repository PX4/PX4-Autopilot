/*
 * Copyright (c) 2026 PX4 Development Team. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause
 */

/**
 * @file px4_sitl.hpp
 *
 * PX4 SITL as an object of a simulation program. C++17 and its standard library, nothing of PX4.
 *
 * This program is complete. Its vehicle only goes up and down: start it, open QGroundControl and press Takeoff.
 *
 *     #include <px4_sitl/messages.hpp>
 *     #include <algorithm>
 *     #include <chrono>
 *     #include <cstdio>
 *     #include <cstdlib>
 *     #include <thread>
 *
 *     using namespace px4_sitl;
 *
 *     float noise(float size)
 *     {
 *         return size * (float(std::rand()) / float(RAND_MAX) - .5f);
 *     }
 *
 *     int main()
 *     {
 *         Vehicle vehicle;
 *         auto accel = vehicle.writer<SensorAccel>();
 *         auto gyro = vehicle.writer<SensorGyro>();
 *         auto mag = vehicle.writer<SensorMag>();
 *         auto baro = vehicle.writer<SensorBaro>();
 *         auto gnss = vehicle.writer<SensorGnss>();
 *         auto outputs = vehicle.reader<ActuatorOutputs>();
 *
 *         Options options;
 *         options.px4 = "build/px4_sitl_sih/bin/px4";
 *         options.folder = "flight"; // parameters and logs of this vehicle
 *         Result result = vehicle.start(options);
 *
 *         const auto begin = std::chrono::steady_clock::now();
 *         float height = 0.f; // [m]
 *         float speed = 0.f;  // [m/s]
 *
 *         for (uint64_t time = 4000; result == Result::Ok; time += 4000) {
 *             // The vehicle: four motors at half throttle carry it
 *             float lift = 0.f; // [m/s^2]
 *
 *             for (int i = 0; i < 4; i++) {
 *                 lift += 4.9f * outputs.latest().output[i];
 *             }
 *
 *             const bool on_ground = height <= 0.f && lift < 9.8f;
 *             speed = on_ground ? 0.f : speed + (lift - 9.8f) * .004f;
 *             height = std::max(height + speed * .004f, 0.f);
 *
 *             // The sensors. An accelerometer measures what holds the
 *             // vehicle up, and z points down, so z is -9.8 on the ground
 *             const float force = on_ground ? 9.8f : lift;
 *             accel.write({0, noise(.1f), noise(.1f), noise(.1f) - force});
 *             gyro.write({0, noise(.01f), noise(.01f), noise(.01f)});
 *
 *             if (time % 20000 == 0) { // 50 times a second
 *                 mag.write({0, .215f + noise(.002f), .008f + noise(.002f),
 *                            .427f + noise(.002f)});
 *                 baro.write({0, 95600.f - 11.4f * height + noise(2.f)});
 *             }
 *
 *             if (time % 100000 == 0) { // 10 times a second
 *                 const double altitude = 488. + double(height);
 *                 gnss.write({0, 47.397742, 8.545594, altitude, altitude,
 *                             0.f, 0.f, 0.f, -speed});
 *             }
 *
 *             // PX4 calculates the motor outputs for this time
 *             result = vehicle.step(time);
 *
 *             // Real time is only for the ground control station
 *             std::this_thread::sleep_until(begin + std::chrono::microseconds{time});
 *         }
 *
 *         std::printf("%s\n", vehicle.problem());
 *     }
 *
 * What the program and PX4 exchange are PX4's own topics. The program names the fields that it uses, PX4 describes its own
 * when the program connects, and fields are matched by name. start() says which topic or field this PX4 does not have.
 *
 * The program is the simulator and nothing else. Missions, modes, parameters and maps belong to a ground station, which
 * connects to PX4 itself as always: QGroundControl and MAVSDK over MAVLink, ROS 2 over uXRCE-DDS.
 *
 * Sensors  PX4 does not take off without the first five. Give each of them noise, and so many samples a second:
 *          SensorAccel, SensorGyro           250, one in each step, or SensorAccelFifo and SensorGyroFifo with up to 32. They
 *                                            saturate at 16 g and 2000 deg/s, as real ones do
 *          SensorMag, SensorBaro             50
 *          SensorGnss                        10
 *          DifferentialPressure              10, for planes and VTOLs
 *          DistanceSensor                    10 or more, if the vehicle has one
 *          VehicleOdometry                   30 to 50, if cameras or motion capture follow the vehicle
 *          With Options::sensors_from_ground_truth the first two are enough, together with the ground truth:
 *          writer<VehicleAttitude>("vehicle_attitude_groundtruth"), the same with VehicleLocalPosition and VehicleGlobalPosition.
 *          With an airframe sihsim_* none, because PX4's own simulator SIH is the vehicle.
 *          If the vehicle does not arm, a ground station says why. HealthReport in examples/pilot.hpp is for programs without one.
 * Time     Simulated time in microseconds since PX4 has started. Only a step moves it. Time limits are milliseconds of the wall
 *          clock and say so in their names.
 * Units    SI, or the unit behind the field. Frames: the body is FRD (x forward, y right, z down), the world is NED.
 * Text     UTF-8 on every system, paths too. On Windows the arguments of main() are something else.
 * Threads  One thread at a time for each vehicle, any thread. Nothing of the program is called back. On Linux px4 may only use the
 *          cores of the thread that calls start().
 * Errors   A Result, and a text in problem(). This library throws nothing itself, new and std::string can.
 * Build    Together with the program, with the same compiler and settings. The interface has classes of the standard library, so a
 *          library that somebody else has built does not fit. For other languages put C functions around Vehicle in the program.
 *          If all this lies in a plugin, destroy every Vehicle before the program unloads it.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace px4_sitl
{

enum class [[nodiscard]] Result : uint8_t {
	Ok = 0,
	Late = 1,    ///< of a step: not finished within the time limit. Nothing is lost, finish_step() goes on waiting
	Refused = 2, ///< a mistake in the call, or in what the program has written. Nothing of it has happened, the samples of a step are lost
	Ended = 3,   ///< PX4 has not started, has ended, or has crashed. start() is possible again
	InUse = 4,   ///< of start(): another PX4 on this computer has the folder, or the ports of this instance. Nothing has happened, take the
	///< next one. A px4 whose program has just been killed has them for a moment longer
};

/** How the program takes part in a topic */
enum class Access : uint8_t {
	Read = 'r',
	Write = 'w',         ///< as one more publisher: ground truth, odometry
	WriteInstance = 'i', ///< as an instance of its own: sensors
};

/** Where PX4 runs. Everything else is the same */
enum class Place : uint8_t {
	OwnProcess = 0,  ///< a px4 for each vehicle. If it crashes, a step returns Ended
	Connection = 1,  ///< something else starts px4, for example a service of an Android app, and gives it PX4_SIM_FD and all the rest. Of
	///< these options only the connection and the time limits count then
	ThisProcess = 2, ///< a library in this program, for systems that allow no second one. One vehicle, and it starts once: on an iPhone
	///< a restart of the flight is a restart of the app. PX4 writes to the output of the program. From
	///< start() to stop() Options::folder is the working directory of the whole program: use absolute paths, or open
	///< files before. A call takes as long as PX4 does, no time limit ends it. If PX4 makes sensors, it shares rand()
	///< with the program, and start() seeds it: use <random>
};

/** Who can connect to PX4 over MAVLink. The ports are those of every SITL, counted up from Options::instance */
enum class Ports : uint8_t {
	Closed = 0,    ///< nobody, and PX4 does not look for ROS 2 either: for batches
	Localhost = 1, ///< programs on this computer, such as QGroundControl and MAVSDK
	Network = 2,   ///< other computers too. Whoever reaches the ports controls PX4 and its files
};

struct Options {
	Place place{Place::OwnProcess};

	/** The program .../bin/px4 or px4.exe, for ThisProcess the library. Empty: it is linked to this program, on Linux with -Wl,--no-as-needed */
	std::string px4;
	std::string etc;                   ///< PX4's folder with startup scripts and airframes, next to bin. Empty: the one that belongs to px4
	std::string folder;                ///< parameters, logs and missions of this vehicle. Created if missing. One vehicle at a time
	int connection{-1};                ///< for Connection: this side of a pair of connected sockets. start() takes it over and closes it

	std::string airframe{"none_iris"}; ///< as PX4_SIM_MODEL. With sihsim_* PX4's simulator SIH is the vehicle: no sensors are needed
	bool sensors_from_ground_truth{false}; ///< PX4 makes barometer, GNSS and magnetometer, except those that the program writes itself
	int instance{0};                   ///< as px4 -i. With open ports 0 to 249, and another one for each PX4 on this computer. With closed ports all
	///< can have the same
	Ports ports{Ports::Localhost};
	float speed_factor{1.f};           ///< 0.1 to 1000: how much faster than real time the program will run, at most. PX4 waits longer for a ground
	///< station by it
	bool repeatable{false};            ///< the same input gives the same flight, bit for bit, because a step waits for all of PX4. It takes longer. Only
	///< with Ports::Closed

	/** For the startup script: "PX4_HOME_LAT=47.4", "PX4_PARAM_MIS_TAKEOFF_ALT=10". Parameters are saved in the folder, so later flights
	 * have them too. Of the PX4_ variables that the program itself has, PX4 gets none */
	std::vector<std::string> environment{};
	int start_timeout_ms{30000};       ///< of the wall clock. A start that takes longer is ended. -1: no limit, for a debugger
	int step_timeout_ms{30000};        ///< of the wall clock. A step that takes longer is Late, and can be finished later. -1: no limit
	int stop_timeout_ms{10000};        ///< of the wall clock. PX4 closes its log when it ends. If that takes longer it is killed. -1: no limit
};

struct ExitStatus {
	bool running{false};
	int code{0};         ///< of a px4 that has ended by itself. -1: nobody can tell, because the program ignores SIGCHLD
	int signal{0};       ///< that has ended it, or the exception code on Windows
};

namespace detail
{
/** @return bytes of "uint64_t timestamp;float[3] position;", 0 if there is a mistake in it. A field that does not lie at a multiple of
 * its size is one: the compiler has put padding before it that the text does not name */
constexpr std::size_t size_of(const char *text)
{
	constexpr struct { const char *name; std::size_t size; } types[] {{"uint8_t", 1}, {"int8_t", 1}, {"bool", 1}, {"char", 1}, {"uint16_t", 2},
		{"int16_t", 2}, {"uint32_t", 4}, {"int32_t", 4}, {"float", 4}, {"uint64_t", 8}, {"int64_t", 8}, {"double", 8}
	};
	std::size_t total = 0;

	while (*text != '\0') {
		std::size_t size = 0, length = 0, count = 0;

		for (const auto &type : types) {
			std::size_t i = 0;

			while (type.name[i] != '\0' && type.name[i] == text[i]) { i++; }

			if (type.name[i] == '\0' && (text[i] == ' ' || text[i] == '[')) { size = type.size; length = i; }
		}

		if (size == 0 || total % size != 0) { return 0; }

		text += length;

		if (*text == '[') {
			for (text++; *text >= '0' && *text <= '9'; text++) { count = count * 10 + static_cast<std::size_t>(*text - '0'); }

			if (*text++ != ']') { return 0; }

		} else { count = 1; }

		if (*text != ' ') { return 0; }

		while (*text != ';') { if (*text++ == '\0') { return 0; } }

		text++;
		total += size * count;
	}

	return total;
}

/** If the two sizes differ, the compiler shows them in its message */
template<typename Message, std::size_t Described = size_of(Message::fields), std::size_t Actual = sizeof(Message)>
constexpr bool check_fields()
{
	static_assert(Described == Actual,
		      "fields has to describe the struct, padding included. Compare the two sizes, Described is 0 if there is a mistake in the text");
	return true;
}
} // namespace detail

class Vehicle;

/** Writes a topic. A sample goes to PX4 with the next step. If the message has no time stamp, or 0, it gets the time of that step.
 * Before start() the last sample is kept for the first step. stop() and the end of PX4 throw away what has not gone */
template<typename Message>
class Writer
{
public:
	void write(const Message &message) const;

private:
	friend class Vehicle;
	Writer(Vehicle &vehicle, int topic) : _vehicle(&vehicle), _topic(topic) {}
	Vehicle *_vehicle;
	int _topic;
};

/** Reads a topic. The end of a step brings the samples that PX4 has published since the step before */
template<typename Message>
class Reader
{
public:
	const Message &latest() const;                    ///< all zero until PX4 has published the topic
	bool updated() const { return begin() != end(); } ///< true if the last step has brought a sample

	/** All samples of the last step, the oldest first: for (const auto &message : log) { ... } */
	const Message *begin() const;
	const Message *end() const;

	uint64_t lost() const;                            ///< samples that PX4 has overwritten before the end of a step, since start()

private:
	friend class Vehicle;
	Reader(const Vehicle &vehicle, int topic) : _vehicle(&vehicle), _topic(topic) {}
	const Vehicle *_vehicle;
	int _topic;
};

/** One PX4. Topics are named before start(), and stay for every further start(). It has a fixed place: keep it in a std::deque.
 * Writers and readers are only valid as long as it lives */
class Vehicle
{
public:
	Vehicle();
	~Vehicle(); ///< stop()
	Vehicle(const Vehicle &) = delete;
	Vehicle &operator=(const Vehicle &) = delete;

	/** @param instance 1 for a second sensor of the kind. The same topic and instance again is the same writer, so a program can name
	 * its topics before each start() */
	template<typename Message>
	Writer<Message> writer(const char *topic = Message::topic, int instance = 0)
	{
		static_assert(detail::check_fields<Message>());
		return Writer<Message> {*this, add_topic(topic, Message::access, instance, Message::fields, sizeof(Message))};
	}

	template<typename Message>
	Reader<Message> reader(const char *topic = Message::topic, int instance = 0)
	{
		static_assert(detail::check_fields<Message>());
		return Reader<Message> {*this, add_topic(topic, Access::Read, instance, Message::fields, sizeof(Message))};
	}

	/** Boot PX4. Returns when it waits for the first step. Refused: PX4 is running already, or lacks a topic or a field that problem() names.
	 * On Windows px4 boots with a higher priority if this program has the normal one: beside busy programs it would take many times as long */
	Result start(const Options &options) { return start(options, sizeof(Options)); }

	/** One step: go to this simulated time, and return when PX4's estimators, controllers and outputs have finished it. It does not wait
	 * for the sensors that PX4 makes itself: a program that steps without an IMU can be faster, and they lose samples. Commander,
	 * navigator and MAVLink have threads of their own: on a busy computer some of their samples come a few steps later, and their
	 * time stamps show it. Options::repeatable waits for them as well.
	 * @param time_us later than in the step before, by at most a second. PX4 expects steps of 4000 us, see IMU_INTEG_RATE */
	Result step(uint64_t time_us);

	/** The two halves of a step. Several vehicles compute at the same time if all begin before the first one finishes */
	Result begin_step(uint64_t time_us);
	Result finish_step();

	/** End PX4. Nothing of it is left, and start() can begin again at time 0. ThisProcess: PX4 stands still until the program ends */
	void stop();

	uint64_t time_us() const;      ///< of the last step that has ended, 0 before the first one
	ExitStatus exit_status() const;
	int process_id() const;        ///< for a debugger or a profiler, -1 if there is none
	const char *problem() const;   ///< of the last call that has not returned Ok, for people. Valid until the next call
	const char *px4_version() const;

	/** What writer() and reader() stand on, for languages without templates.
	 * @param fields the struct in the words of a ULog file: "uint64_t timestamp;float[3] xyz;uint8_t[4] _padding0;"
	 * @return the number of the topic, -1 if the description is wrong. start() says what is wrong */
	int add_topic(const char *topic, Access access, int instance, const char *fields, std::size_t size);
	void write(int topic, const void *message);
	int received(int topic) const;           ///< samples in the last step
	const void *samples(int topic) const;    ///< one after the other, the oldest first. Valid until the next step
	const void *latest(int topic) const;     ///< valid until the next step
	uint64_t lost(int topic) const;

private:
	/** @param size of the options as the program sees them. With other settings of the compiler it is another one */
	Result start(const Options &options, std::size_t size);

	struct Implementation;
	std::unique_ptr<Implementation> _implementation;
};

template<typename Message> void Writer<Message>::write(const Message &message) const { _vehicle->write(_topic, &message); }
template<typename Message> const Message &Reader<Message>::latest() const { return *static_cast<const Message *>(_vehicle->latest(_topic)); }
template<typename Message> const Message *Reader<Message>::begin() const { return static_cast<const Message *>(_vehicle->samples(_topic)); }
template<typename Message> const Message *Reader<Message>::end() const { return begin() + _vehicle->received(_topic); }
template<typename Message> uint64_t Reader<Message>::lost() const { return _vehicle->lost(_topic); }

} // namespace px4_sitl
